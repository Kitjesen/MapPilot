#![forbid(unsafe_code)]

use lingtu_map_io::common::{
    fast_floor_i32, fast_map_with_capacity, CloudSlice, FastHashMap, MapError, MapResult,
    LT_MAP_CLOUD_XYZI_F32_INTERLEAVED, LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
    LT_MAP_CLOUD_XYZI_F32_SOA, LT_MAP_CLOUD_XYZ_F32_SOA,
};
use crate::rolling_occupancy::RollingOccupancyGrid;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapVoxelConfig {
    pub voxel_size_m: f32,
    pub max_range_m: f32,
    pub min_z_m: f32,
    pub max_z_m: f32,
    pub decay_rate: f32,
    pub prune_below_count: f32,
    pub max_voxels: usize,
    pub column_carving: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapVoxelUpdateStats {
    pub input_points: usize,
    pub accepted_points: usize,
    pub input_voxels: usize,
    pub input_columns: usize,
    pub carved_columns: usize,
    pub carved_voxels: usize,
    pub capacity_rejected_voxels: usize,
    pub total_voxels: usize,
    pub column_carving: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapVoxelSnapshotRequest {
    pub center_x_m: f32,
    pub center_y_m: f32,
    pub radius_m: f32,
    pub min_z_m: f32,
    pub max_z_m: f32,
    pub _pad: u32,
    pub max_points: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapVoxelSnapshotStats {
    pub total_voxels: usize,
    pub eligible_voxels: usize,
    pub published_points: usize,
    pub omitted_voxels: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapVoxelFrameParams {
    pub stamp_ns: i64,
    pub sensor_origin_x_m: f64,
    pub sensor_origin_y_m: f64,
    pub sensor_origin_z_m: f64,
    pub column_carving_min_z_m: f32,
    pub column_carving_max_z_m: f32,
    pub column_carving_z_range_enabled: u8,
    pub _pad: [u8; 7],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct VoxelKey {
    x: i32,
    y: i32,
    z: i32,
}

#[inline(always)]
fn pack_col_key(x: i32, y: i32) -> u64 {
    ((x as u32 as u64) << 32) | (y as u32 as u64)
}

#[derive(Clone, Debug)]
pub struct VoxelCloudSnapshot {
    pub frame_id: String,
    pub stamp_ns: i64,
    pub x: Vec<f32>,
    pub y: Vec<f32>,
    pub z: Vec<f32>,
    pub stats: LtMapVoxelSnapshotStats,
}

const LOCAL_DIM: usize = 256;
const LOCAL_DIM_I32: i32 = LOCAL_DIM as i32;
const LOCAL_SLOTS: usize = LOCAL_DIM * LOCAL_DIM; // 65,536 * 4 B = 256 KiB (L2-resident)
const INLINE_Z_CAP: usize = 3;

#[derive(Clone, Copy, Debug, Default)]
struct ZEntry {
    z: i32,
    count: f32,
    seen_gen: u32,
}

/// Compact column entry: stores up to 3 `(z, count, seen_gen)` voxels inline inside one
/// cache line and spills to `VoxelLayer::spills` only for taller vertical stacks.
#[derive(Clone, Copy, Debug)]
struct Column {
    kx: i32,
    ky: i32,
    last_gen: u32,
    spill_idx: u32,
    inline_len: u8,
    alive: bool,
    inline: [ZEntry; INLINE_Z_CAP],
}

impl Column {
    #[inline(always)]
    fn new(kx: i32, ky: i32, gen: u32) -> Self {
        Self {
            kx,
            ky,
            last_gen: gen,
            spill_idx: u32::MAX,
            inline_len: 0,
            alive: true,
            inline: [ZEntry::default(); INLINE_Z_CAP],
        }
    }

    #[inline(always)]
    fn len(&self, spills: &[Vec<ZEntry>]) -> usize {
        let base = self.inline_len as usize;
        if self.spill_idx == u32::MAX {
            base
        } else {
            base + spills[self.spill_idx as usize].len()
        }
    }

    #[inline(always)]
    fn is_empty(&self, spills: &[Vec<ZEntry>]) -> bool {
        self.inline_len == 0
            && (self.spill_idx == u32::MAX || spills[self.spill_idx as usize].is_empty())
    }

    #[inline(always)]
    fn clear_entries(&mut self, spills: &mut [Vec<ZEntry>]) -> usize {
        let mut removed = self.inline_len as usize;
        self.inline_len = 0;
        if self.spill_idx != u32::MAX {
            let s = &mut spills[self.spill_idx as usize];
            removed += s.len();
            s.clear();
        }
        removed
    }

    #[inline(always)]
    fn carve_range(&mut self, spills: &mut [Vec<ZEntry>], min_z: i32, max_z: i32) -> usize {
        if min_z == i32::MIN && max_z == i32::MAX {
            return self.clear_entries(spills);
        }
        let mut removed = 0usize;
        let mut w = 0usize;
        let ilen = self.inline_len as usize;
        for r in 0..ilen {
            let e = self.inline[r];
            if e.z >= min_z && e.z <= max_z {
                removed += 1;
            } else {
                self.inline[w] = e;
                w += 1;
            }
        }
        self.inline_len = w as u8;
        if self.spill_idx != u32::MAX {
            let s = &mut spills[self.spill_idx as usize];
            let before = s.len();
            s.retain(|e| e.z < min_z || e.z > max_z);
            removed += before - s.len();
        }
        removed
    }

    /// Increment `kz` by `inc`, returning `(is_new_voxel, is_new_in_gen)`.
    #[inline(always)]
    fn add_entry(
        &mut self,
        spills: &mut Vec<Vec<ZEntry>>,
        kz: i32,
        inc: f32,
        gen: u32,
    ) -> (bool, bool) {
        let ilen = self.inline_len as usize;
        for i in 0..ilen {
            if self.inline[i].z == kz {
                self.inline[i].count += inc;
                let new_gen = self.inline[i].seen_gen != gen;
                if new_gen {
                    self.inline[i].seen_gen = gen;
                }
                return (false, new_gen);
            }
        }
        if self.spill_idx != u32::MAX {
            let s = &mut spills[self.spill_idx as usize];
            for e in s.iter_mut() {
                if e.z == kz {
                    e.count += inc;
                    let new_gen = e.seen_gen != gen;
                    if new_gen {
                        e.seen_gen = gen;
                    }
                    return (false, new_gen);
                }
            }
            if ilen < INLINE_Z_CAP {
                self.inline[ilen] = ZEntry {
                    z: kz,
                    count: inc,
                    seen_gen: gen,
                };
                self.inline_len = (ilen + 1) as u8;
            } else {
                s.push(ZEntry {
                    z: kz,
                    count: inc,
                    seen_gen: gen,
                });
            }
            return (true, true);
        }
        if ilen < INLINE_Z_CAP {
            self.inline[ilen] = ZEntry {
                z: kz,
                count: inc,
                seen_gen: gen,
            };
            self.inline_len = (ilen + 1) as u8;
        } else {
            let sidx = spills.len() as u32;
            spills.push(vec![ZEntry {
                z: kz,
                count: inc,
                seen_gen: gen,
            }]);
            self.spill_idx = sidx;
        }
        (true, true)
    }

    #[inline(always)]
    fn find_count(&self, spills: &[Vec<ZEntry>], kz: i32) -> f32 {
        let ilen = self.inline_len as usize;
        for i in 0..ilen {
            if self.inline[i].z == kz {
                return self.inline[i].count;
            }
        }
        if self.spill_idx != u32::MAX {
            for e in &spills[self.spill_idx as usize] {
                if e.z == kz {
                    return e.count;
                }
            }
        }
        0.0
    }

    #[inline(always)]
    fn for_each<F: FnMut(ZEntry)>(&self, spills: &[Vec<ZEntry>], mut f: F) {
        let ilen = self.inline_len as usize;
        for i in 0..ilen {
            f(self.inline[i]);
        }
        if self.spill_idx != u32::MAX {
            for &e in &spills[self.spill_idx as usize] {
                f(e);
            }
        }
    }

    #[inline(always)]
    fn retain<F: FnMut(&mut ZEntry) -> bool>(&mut self, spills: &mut [Vec<ZEntry>], mut f: F) {
        let mut w = 0usize;
        let ilen = self.inline_len as usize;
        for r in 0..ilen {
            let mut e = self.inline[r];
            if f(&mut e) {
                self.inline[w] = e;
                w += 1;
            }
        }
        self.inline_len = w as u8;
        if self.spill_idx != u32::MAX {
            spills[self.spill_idx as usize].retain_mut(|e| f(e));
        }
    }
}

/// Generation-stamped flat column-grouped voxel map with a 256x256 direct-indexed
/// local column window (zero hashing inside +/-128 cells of origin) and hash overflow.
pub struct VoxelLayer {
    config: LtMapVoxelConfig,
    local_ox: i32,
    local_oy: i32,
    local_slots: Vec<u32>,
    far_map: FastHashMap<u64, u32>,
    columns: Vec<Column>,
    free_cols: Vec<u32>,
    spills: Vec<Vec<ZEntry>>,
    total_voxels: usize,
    frame_gen: u32,
    last_stats: LtMapVoxelUpdateStats,
    last_stats_frame_id: String,
    last_frame_id: String,
    last_stamp_ns: i64,
}

impl VoxelLayer {
    pub fn validate_config(config: &LtMapVoxelConfig) -> MapResult<()> {
        if !(config.voxel_size_m > 0.0) || !config.voxel_size_m.is_finite() {
            return Err(MapError::invalid_arg(
                "VoxelLayerConfig.voxel_size_m must be finite and > 0",
            ));
        }
        if config.max_range_m < 0.0 || !config.max_range_m.is_finite() {
            return Err(MapError::invalid_arg(
                "VoxelLayerConfig.max_range_m must be finite and >= 0",
            ));
        }
        if !config.min_z_m.is_finite()
            || !config.max_z_m.is_finite()
            || config.min_z_m > config.max_z_m
        {
            return Err(MapError::invalid_arg("VoxelLayerConfig z range is invalid"));
        }
        if config.decay_rate < 0.0 || config.decay_rate >= 1.0 || !config.decay_rate.is_finite() {
            return Err(MapError::invalid_arg(
                "VoxelLayerConfig.decay_rate must be in [0, 1)",
            ));
        }
        if config.prune_below_count < 0.0 || !config.prune_below_count.is_finite() {
            return Err(MapError::invalid_arg(
                "VoxelLayerConfig.prune_below_count must be finite and >= 0",
            ));
        }
        if config.max_voxels == 0 {
            return Err(MapError::invalid_arg(
                "VoxelLayerConfig.max_voxels must be non-zero",
            ));
        }
        Ok(())
    }

    pub fn new(config: LtMapVoxelConfig) -> MapResult<Self> {
        Self::validate_config(&config)?;
        let last_stats = LtMapVoxelUpdateStats {
            column_carving: config.column_carving,
            ..Default::default()
        };
        Ok(Self {
            config,
            local_ox: 0,
            local_oy: 0,
            local_slots: Vec::new(),
            far_map: fast_map_with_capacity(0),
            columns: Vec::new(),
            free_cols: Vec::new(),
            spills: Vec::new(),
            total_voxels: 0,
            frame_gen: 0,
            last_stats,
            last_stats_frame_id: "map".to_string(),
            last_frame_id: "map".to_string(),
            last_stamp_ns: 0,
        })
    }

    pub fn reset(&mut self) {
        if !self.local_slots.is_empty() {
            for col in &self.columns {
                if col.alive {
                    let dx = col.kx.wrapping_sub(self.local_ox) as u32;
                    let dy = col.ky.wrapping_sub(self.local_oy) as u32;
                    if (dx | dy) < LOCAL_DIM as u32 {
                        self.local_slots[((dy << 8) | dx) as usize] = u32::MAX;
                    }
                }
            }
        }
        self.far_map.clear();
        self.columns.clear();
        self.free_cols.clear();
        self.spills.clear();
        self.total_voxels = 0;
        self.frame_gen = 0;
        self.last_stats = LtMapVoxelUpdateStats {
            column_carving: self.config.column_carving,
            ..Default::default()
        };
        self.last_stats_frame_id = self.last_frame_id.clone();
    }

    #[inline(always)]
    fn to_key_coords(x_m: f32, y_m: f32, z_m: f32, voxel_size_m: f32) -> (i32, i32, i32) {
        (
            fast_floor_i32(x_m / voxel_size_m),
            fast_floor_i32(y_m / voxel_size_m),
            fast_floor_i32(z_m / voxel_size_m),
        )
    }

    #[inline(always)]
    fn inside_window_xy(
        kx: i32,
        ky: i32,
        voxel_size_m: f32,
        window: &LtMapVoxelSnapshotRequest,
    ) -> bool {
        let x = (kx as f32 + 0.5) * voxel_size_m;
        let y = (ky as f32 + 0.5) * voxel_size_m;
        let dx = x - window.center_x_m;
        let dy = y - window.center_y_m;
        dx * dx + dy * dy <= window.radius_m * window.radius_m
    }

    #[inline(always)]
    fn inside_window_z(kz: i32, voxel_size_m: f32, window: &LtMapVoxelSnapshotRequest) -> bool {
        let z = (kz as f32 + 0.5) * voxel_size_m;
        z >= window.min_z_m && z <= window.max_z_m
    }

    fn ensure_local_window(&mut self, ox_m: f64, oy_m: f64) {
        if !self.local_slots.is_empty() {
            return;
        }
        let vs = self.config.voxel_size_m as f64;
        let cx = if ox_m.is_finite() {
            (ox_m / vs).floor().clamp(-1e9, 1e9) as i32
        } else {
            0
        };
        let cy = if oy_m.is_finite() {
            (oy_m / vs).floor().clamp(-1e9, 1e9) as i32
        } else {
            0
        };
        self.local_ox = cx.wrapping_sub(LOCAL_DIM_I32 / 2);
        self.local_oy = cy.wrapping_sub(LOCAL_DIM_I32 / 2);
        self.local_slots = vec![u32::MAX; LOCAL_SLOTS];
    }

    #[inline(always)]
    fn lookup_col_id(&self, kx: i32, ky: i32) -> Option<u32> {
        if !self.local_slots.is_empty() {
            let dx = kx.wrapping_sub(self.local_ox) as u32;
            let dy = ky.wrapping_sub(self.local_oy) as u32;
            if (dx | dy) < LOCAL_DIM as u32 {
                let id = self.local_slots[((dy << 8) | dx) as usize];
                return (id != u32::MAX).then_some(id);
            }
        }
        self.far_map.get(&pack_col_key(kx, ky)).copied()
    }

    #[inline(always)]
    fn remove_col_index(&mut self, kx: i32, ky: i32) {
        if !self.local_slots.is_empty() {
            let dx = kx.wrapping_sub(self.local_ox) as u32;
            let dy = ky.wrapping_sub(self.local_oy) as u32;
            if (dx | dy) < LOCAL_DIM as u32 {
                self.local_slots[((dy << 8) | dx) as usize] = u32::MAX;
                return;
            }
        }
        self.far_map.remove(&pack_col_key(kx, ky));
    }

    fn next_gen(&mut self) -> u32 {
        if self.frame_gen == u32::MAX {
            for col in &mut self.columns {
                col.last_gen = 0;
                for i in 0..col.inline_len as usize {
                    col.inline[i].seen_gen = 0;
                }
            }
            for s in &mut self.spills {
                for e in s.iter_mut() {
                    e.seen_gen = 0;
                }
            }
            self.frame_gen = 1;
        } else {
            self.frame_gen += 1;
        }
        self.frame_gen
    }

    fn prune_to_window(&mut self, w: &LtMapVoxelSnapshotRequest) {
        let voxel_size = self.config.voxel_size_m;
        let mut total = 0usize;
        let local_ox = self.local_ox;
        let local_oy = self.local_oy;
        let has_local = !self.local_slots.is_empty();
        for cid in 0..self.columns.len() {
            let col = &mut self.columns[cid];
            if !col.alive {
                continue;
            }
            let (kx, ky) = (col.kx, col.ky);
            let keep = if !Self::inside_window_xy(kx, ky, voxel_size, w) {
                col.clear_entries(&mut self.spills);
                false
            } else {
                col.retain(&mut self.spills, |e| {
                    Self::inside_window_z(e.z, voxel_size, w)
                });
                let len = col.len(&self.spills);
                total += len;
                len > 0
            };
            if !keep {
                col.alive = false;
                self.free_cols.push(cid as u32);
                if has_local {
                    let dx = kx.wrapping_sub(local_ox) as u32;
                    let dy = ky.wrapping_sub(local_oy) as u32;
                    if (dx | dy) < LOCAL_DIM as u32 {
                        self.local_slots[((dy << 8) | dx) as usize] = u32::MAX;
                        continue;
                    }
                }
                self.far_map.remove(&pack_col_key(kx, ky));
            }
        }
        self.total_voxels = total;
    }

    pub fn update(
        &mut self,
        cloud: &CloudSlice<'_>,
        frame_id: &str,
        params: &LtMapVoxelFrameParams,
        window: Option<&LtMapVoxelSnapshotRequest>,
    ) -> MapResult<LtMapVoxelUpdateStats> {
        if let Some(w) = window {
            if !w.center_x_m.is_finite()
                || !w.center_y_m.is_finite()
                || !w.radius_m.is_finite()
                || w.radius_m <= 0.0
                || !w.min_z_m.is_finite()
                || !w.max_z_m.is_finite()
                || w.min_z_m > w.max_z_m
            {
                return Err(MapError::invalid_arg("voxel retention window is invalid"));
            }
        }
        if params.column_carving_z_range_enabled != 0
            && (!params.column_carving_min_z_m.is_finite()
                || !params.column_carving_max_z_m.is_finite()
                || params.column_carving_min_z_m > params.column_carving_max_z_m)
        {
            return Err(MapError::invalid_arg(
                "MapCloudFrame column carving z range is invalid",
            ));
        }

        let resolved_frame_id = if frame_id.is_empty() {
            self.last_frame_id.clone()
        } else {
            frame_id.to_string()
        };
        let mut stats = LtMapVoxelUpdateStats {
            input_points: cloud.point_count,
            column_carving: self.config.column_carving,
            ..Default::default()
        };

        if let Some(w) = window {
            self.prune_to_window(w);
        }

        let voxel_size = self.config.voxel_size_m;
        let max_range_sq = self.config.max_range_m * self.config.max_range_m;
        let check_range = self.config.max_range_m > 0.0;
        let min_z = self.config.min_z_m;
        let max_z = self.config.max_z_m;
        let ox = params.sensor_origin_x_m;
        let oy = params.sensor_origin_y_m;
        let oz = params.sensor_origin_z_m;
        let do_carve = self.config.column_carving != 0;
        let (carve_min_z, carve_max_z) = if do_carve && params.column_carving_z_range_enabled != 0 {
            (
                fast_floor_i32(params.column_carving_min_z_m / voxel_size),
                fast_floor_i32(params.column_carving_max_z_m / voxel_size),
            )
        } else {
            (i32::MIN, i32::MAX)
        };

        let max_voxels = self.config.max_voxels;
        let single_pass_safe = self.total_voxels.saturating_add(cloud.point_count) <= max_voxels;

        if single_pass_safe {
            self.ensure_local_window(ox, oy);
            let gen = self.next_gen();
            let local_ox = self.local_ox;
            let local_oy = self.local_oy;
            let local_slots = self.local_slots.as_mut_slice();
            let far_map = &mut self.far_map;
            let columns = &mut self.columns;
            let free_cols = &mut self.free_cols;
            let spills = &mut self.spills;
            let total_voxels = &mut self.total_voxels;

            let mut ingest_pt = |x_m: f32, y_m: f32, z_m: f32| {
                if !(x_m.is_finite() & y_m.is_finite() & z_m.is_finite()) {
                    return;
                }
                if z_m < min_z || z_m > max_z {
                    return;
                }
                if check_range {
                    let dx = (x_m as f64 - ox) as f32;
                    let dy = (y_m as f64 - oy) as f32;
                    let dz = (z_m as f64 - oz) as f32;
                    if dx * dx + dy * dy + dz * dz > max_range_sq {
                        return;
                    }
                }
                let (kx, ky, kz) = Self::to_key_coords(x_m, y_m, z_m, voxel_size);
                if let Some(w) = window {
                    if !Self::inside_window_xy(kx, ky, voxel_size, w)
                        || !Self::inside_window_z(kz, voxel_size, w)
                    {
                        return;
                    }
                }
                let dx_l = kx.wrapping_sub(local_ox) as u32;
                let dy_l = ky.wrapping_sub(local_oy) as u32;
                let cid = if (dx_l | dy_l) < LOCAL_DIM as u32 {
                    let slot = ((dy_l << 8) | dx_l) as usize;
                    let existing = local_slots[slot];
                    if existing != u32::MAX {
                        existing as usize
                    } else {
                        let id = if let Some(reused) = free_cols.pop() {
                            let c = &mut columns[reused as usize];
                            c.kx = kx;
                            c.ky = ky;
                            c.last_gen = 0;
                            c.alive = true;
                            reused
                        } else {
                            let id = columns.len() as u32;
                            columns.push(Column::new(kx, ky, 0));
                            id
                        };
                        local_slots[slot] = id;
                        id as usize
                    }
                } else {
                    let ckey = pack_col_key(kx, ky);
                    match far_map.get(&ckey) {
                        Some(&id) => id as usize,
                        None => {
                            let id = if let Some(reused) = free_cols.pop() {
                                let c = &mut columns[reused as usize];
                                c.kx = kx;
                                c.ky = ky;
                                c.last_gen = 0;
                                c.alive = true;
                                reused
                            } else {
                                let id = columns.len() as u32;
                                columns.push(Column::new(kx, ky, 0));
                                id
                            };
                            far_map.insert(ckey, id);
                            id as usize
                        }
                    }
                };
                let col = &mut columns[cid];
                if col.last_gen != gen {
                    col.last_gen = gen;
                    stats.input_columns += 1;
                    if do_carve {
                        stats.carved_columns += 1;
                        let carved = col.carve_range(spills, carve_min_z, carve_max_z);
                        stats.carved_voxels += carved;
                        *total_voxels -= carved;
                    }
                }
                let (is_new_vox, is_new_in_gen) = col.add_entry(spills, kz, 1.0, gen);
                if is_new_vox {
                    *total_voxels += 1;
                }
                if is_new_in_gen {
                    stats.input_voxels += 1;
                }
                stats.accepted_points += 1;
            };

            let n = cloud.point_count;
            if cloud.layout == LT_MAP_CLOUD_XYZ_F32_INTERLEAVED
                && cloud.interleaved.len() >= n.saturating_mul(3)
            {
                for chunk in cloud.interleaved[..n * 3].chunks_exact(3) {
                    ingest_pt(chunk[0], chunk[1], chunk[2]);
                }
            } else if cloud.layout == LT_MAP_CLOUD_XYZI_F32_INTERLEAVED
                && cloud.interleaved.len() >= n.saturating_mul(4)
            {
                for chunk in cloud.interleaved[..n * 4].chunks_exact(4) {
                    ingest_pt(chunk[0], chunk[1], chunk[2]);
                }
            } else if (cloud.layout == LT_MAP_CLOUD_XYZ_F32_SOA
                || cloud.layout == LT_MAP_CLOUD_XYZI_F32_SOA)
                && cloud.x.len() >= n
                && cloud.y.len() >= n
                && cloud.z.len() >= n
            {
                for i in 0..n {
                    ingest_pt(cloud.x[i], cloud.y[i], cloud.z[i]);
                }
            } else {
                for i in 0..n {
                    if let Some((x_m, y_m, z_m)) = cloud.read_f32(i) {
                        ingest_pt(x_m, y_m, z_m);
                    }
                }
            }

            if stats.input_voxels == 0 && window.is_none() {
                stats.total_voxels = self.total_voxels;
                self.last_stats = stats;
                self.last_stats_frame_id = resolved_frame_id;
                return Ok(stats);
            }
            self.last_frame_id = resolved_frame_id.clone();
            self.last_stamp_ns = params.stamp_ns;
            stats.total_voxels = self.total_voxels;
            self.last_stats = stats;
            self.last_stats_frame_id = resolved_frame_id;
            return Ok(stats);
        }

        // Capacity-bounded exact 2-pass fallback.
        self.ensure_local_window(ox, oy);
        let mut frame_cols: FastHashMap<(i32, i32), Vec<(i32, f32)>> =
            fast_map_with_capacity((cloud.point_count / 4).clamp(64, 16_384));
        let mut input_voxels = 0usize;
        let mut push_frame_pt = |x_m: f32, y_m: f32, z_m: f32| {
            if !(x_m.is_finite() & y_m.is_finite() & z_m.is_finite()) {
                return;
            }
            if z_m < min_z || z_m > max_z {
                return;
            }
            if check_range {
                let dx = (x_m as f64 - ox) as f32;
                let dy = (y_m as f64 - oy) as f32;
                let dz = (z_m as f64 - oz) as f32;
                if dx * dx + dy * dy + dz * dz > max_range_sq {
                    return;
                }
            }
            let (kx, ky, kz) = Self::to_key_coords(x_m, y_m, z_m, voxel_size);
            if let Some(w) = window {
                if !Self::inside_window_xy(kx, ky, voxel_size, w)
                    || !Self::inside_window_z(kz, voxel_size, w)
                {
                    return;
                }
            }
            let zs = frame_cols.entry((kx, ky)).or_default();
            if let Some(slot) = zs.iter_mut().find(|e| e.0 == kz) {
                slot.1 += 1.0;
            } else {
                zs.push((kz, 1.0));
                input_voxels += 1;
            }
            stats.accepted_points += 1;
        };

        let n = cloud.point_count;
        for i in 0..n {
            if let Some((x_m, y_m, z_m)) = cloud.read_f32(i) {
                push_frame_pt(x_m, y_m, z_m);
            }
        }
        stats.input_voxels = input_voxels;
        stats.input_columns = frame_cols.len();
        if input_voxels == 0 && window.is_none() {
            stats.total_voxels = self.total_voxels;
            self.last_stats = stats;
            self.last_stats_frame_id = resolved_frame_id;
            return Ok(stats);
        }

        self.last_frame_id = resolved_frame_id.clone();
        self.last_stamp_ns = params.stamp_ns;
        if do_carve && !frame_cols.is_empty() {
            stats.carved_columns = frame_cols.len();
            for &(kx, ky) in frame_cols.keys() {
                if let Some(cid) = self.lookup_col_id(kx, ky) {
                    let col = &mut self.columns[cid as usize];
                    let removed = col.carve_range(&mut self.spills, carve_min_z, carve_max_z);
                    stats.carved_voxels += removed;
                    self.total_voxels -= removed;
                    if col.is_empty(&self.spills) {
                        col.alive = false;
                        self.free_cols.push(cid);
                        self.remove_col_index(kx, ky);
                    }
                }
            }
        }

        let gen = self.next_gen();
        for ((kx, ky), zs) in frame_cols {
            for (kz, cnt) in zs {
                if let Some(cid) = self.lookup_col_id(kx, ky) {
                    let col = &mut self.columns[cid as usize];
                    let exists = col.find_count(&self.spills, kz) > 0.0;
                    if !exists && self.total_voxels >= max_voxels {
                        stats.capacity_rejected_voxels += 1;
                        continue;
                    }
                    let (is_new, _) = col.add_entry(&mut self.spills, kz, cnt, gen);
                    if is_new {
                        self.total_voxels += 1;
                    }
                } else {
                    if self.total_voxels >= max_voxels {
                        stats.capacity_rejected_voxels += 1;
                        continue;
                    }
                    let cid = if let Some(reused) = self.free_cols.pop() {
                        let c = &mut self.columns[reused as usize];
                        c.kx = kx;
                        c.ky = ky;
                        c.last_gen = gen;
                        c.alive = true;
                        reused
                    } else {
                        let id = self.columns.len() as u32;
                        self.columns.push(Column::new(kx, ky, gen));
                        id
                    };
                    let dx = kx.wrapping_sub(self.local_ox) as u32;
                    let dy = ky.wrapping_sub(self.local_oy) as u32;
                    if (dx | dy) < LOCAL_DIM as u32 {
                        self.local_slots[((dy << 8) | dx) as usize] = cid;
                    } else {
                        self.far_map.insert(pack_col_key(kx, ky), cid);
                    }
                    self.columns[cid as usize].add_entry(&mut self.spills, kz, cnt, gen);
                    self.total_voxels += 1;
                }
            }
        }

        stats.total_voxels = self.total_voxels;
        self.last_stats = stats;
        self.last_stats_frame_id = resolved_frame_id;
        Ok(stats)
    }

    pub fn snapshot_cloud_all(&self) -> VoxelCloudSnapshot {
        let n = self.total_voxels;
        let vs = self.config.voxel_size_m;
        let mut x = Vec::with_capacity(n);
        let mut y = Vec::with_capacity(n);
        let mut z = Vec::with_capacity(n);
        for col in &self.columns {
            if !col.alive {
                continue;
            }
            let cx = (col.kx as f32 + 0.5) * vs;
            let cy = (col.ky as f32 + 0.5) * vs;
            col.for_each(&self.spills, |e| {
                x.push(cx);
                y.push(cy);
                z.push((e.z as f32 + 0.5) * vs);
            });
        }
        VoxelCloudSnapshot {
            frame_id: self.last_frame_id.clone(),
            stamp_ns: self.last_stamp_ns,
            x,
            y,
            z,
            stats: LtMapVoxelSnapshotStats {
                total_voxels: n,
                eligible_voxels: n,
                published_points: n,
                omitted_voxels: 0,
            },
        }
    }

    pub fn snapshot_cloud_roi(
        &self,
        request: &LtMapVoxelSnapshotRequest,
    ) -> MapResult<VoxelCloudSnapshot> {
        if !request.center_x_m.is_finite()
            || !request.center_y_m.is_finite()
            || !request.radius_m.is_finite()
            || request.radius_m <= 0.0
            || !request.min_z_m.is_finite()
            || !request.max_z_m.is_finite()
            || request.min_z_m > request.max_z_m
            || request.max_points == 0
        {
            return Err(MapError::invalid_arg("voxel snapshot request is invalid"));
        }

        let vs = self.config.voxel_size_m;
        let radius_sq = request.radius_m * request.radius_m;
        let mut candidates: Vec<(f32, VoxelKey)> =
            Vec::with_capacity(self.total_voxels.min(request.max_points));

        for col in &self.columns {
            if !col.alive {
                continue;
            }
            let (kx, ky) = (col.kx, col.ky);
            let x = (kx as f32 + 0.5) * vs;
            let y = (ky as f32 + 0.5) * vs;
            let dx = x - request.center_x_m;
            let dy = y - request.center_y_m;
            let dist_sq = dx * dx + dy * dy;
            if dist_sq > radius_sq {
                continue;
            }
            col.for_each(&self.spills, |e| {
                let z = (e.z as f32 + 0.5) * vs;
                if z >= request.min_z_m && z <= request.max_z_m {
                    candidates.push((dist_sq, VoxelKey { x: kx, y: ky, z: e.z }));
                }
            });
        }

        let eligible = candidates.len();
        if candidates.len() > request.max_points {
            let k = request.max_points;
            candidates.select_nth_unstable_by(k, |a, b| {
                a.0.total_cmp(&b.0)
                    .then_with(|| a.1.x.cmp(&b.1.x))
                    .then_with(|| a.1.y.cmp(&b.1.y))
                    .then_with(|| a.1.z.cmp(&b.1.z))
            });
            candidates.truncate(k);
        }

        let count = candidates.len();
        let mut x = Vec::with_capacity(count);
        let mut y = Vec::with_capacity(count);
        let mut z = Vec::with_capacity(count);
        for (_, key) in candidates {
            x.push((key.x as f32 + 0.5) * vs);
            y.push((key.y as f32 + 0.5) * vs);
            z.push((key.z as f32 + 0.5) * vs);
        }
        let total = self.total_voxels;
        Ok(VoxelCloudSnapshot {
            frame_id: self.last_frame_id.clone(),
            stamp_ns: self.last_stamp_ns,
            x,
            y,
            z,
            stats: LtMapVoxelSnapshotStats {
                total_voxels: total,
                eligible_voxels: eligible,
                published_points: count,
                omitted_voxels: total - count,
            },
        })
    }

    pub fn snapshot_xyz_window(
        &self,
        origin_x: f64,
        origin_y: f64,
        resolution: f64,
        rows: i32,
        cols: i32,
    ) -> MapResult<Vec<f32>> {
        if rows < 0 || cols < 0 {
            return Err(MapError::invalid_arg(
                "voxel modeling window: rows/cols must be non-negative",
            ));
        }
        if rows == 0 || cols == 0 {
            return Ok(Vec::new());
        }
        if !(resolution > 0.0) || !resolution.is_finite() {
            return Err(MapError::invalid_arg(
                "voxel modeling window: resolution must be finite and positive",
            ));
        }
        let max_x = origin_x + (cols as f64) * resolution;
        let max_y = origin_y + (rows as f64) * resolution;
        let vs = self.config.voxel_size_m;
        let mut xyz = Vec::with_capacity(self.total_voxels * 3);
        for col in &self.columns {
            if !col.alive {
                continue;
            }
            let x = (col.kx as f32 + 0.5) * vs;
            let y = (col.ky as f32 + 0.5) * vs;
            if (x as f64) < origin_x
                || (x as f64) >= max_x
                || (y as f64) < origin_y
                || (y as f64) >= max_y
            {
                continue;
            }
            col.for_each(&self.spills, |e| {
                xyz.push(x);
                xyz.push(y);
                xyz.push((e.z as f32 + 0.5) * vs);
            });
        }
        Ok(xyz)
    }

    pub fn clear_observed_free(&mut self, occupancy: &RollingOccupancyGrid) -> MapResult<usize> {
        if self.total_voxels == 0 {
            return Ok(0);
        }
        let vs = self.config.voxel_size_m;
        let query = occupancy.observed_free_params(vs)?;
        let before = self.total_voxels;
        let mut remaining = 0usize;
        let local_ox = self.local_ox;
        let local_oy = self.local_oy;
        let has_local = !self.local_slots.is_empty();
        for cid in 0..self.columns.len() {
            let col = &mut self.columns[cid];
            if !col.alive {
                continue;
            }
            let (kx, ky) = (col.kx, col.ky);
            if kx >= query.min_key_x
                && kx <= query.max_key_x
                && ky >= query.min_key_y
                && ky <= query.max_key_y
            {
                let cx = ((kx as f32 + 0.5) * vs) as f64;
                let cy = ((ky as f32 + 0.5) * vs) as f64;
                col.retain(&mut self.spills, |e| {
                    if e.z >= query.min_key_z && e.z <= query.max_key_z {
                        let cz = ((e.z as f32 + 0.5) * vs) as f64;
                        !occupancy.is_center_free_with_params(&query, cx, cy, cz)
                    } else {
                        true
                    }
                });
            }
            let len = col.len(&self.spills);
            if len == 0 {
                col.alive = false;
                self.free_cols.push(cid as u32);
                if has_local {
                    let dx = kx.wrapping_sub(local_ox) as u32;
                    let dy = ky.wrapping_sub(local_oy) as u32;
                    if (dx | dy) < LOCAL_DIM as u32 {
                        self.local_slots[((dy << 8) | dx) as usize] = u32::MAX;
                        continue;
                    }
                }
                self.far_map.remove(&pack_col_key(kx, ky));
            } else {
                remaining += len;
            }
        }
        self.total_voxels = remaining;
        self.last_stats.total_voxels = remaining;
        Ok(before - remaining)
    }

    pub fn decay(&mut self) {
        if self.total_voxels == 0 || self.config.decay_rate == 0.0 {
            return;
        }
        let factor = 1.0_f32 - self.config.decay_rate;
        let prune_below = self.config.prune_below_count;
        let mut remaining = 0usize;
        let local_ox = self.local_ox;
        let local_oy = self.local_oy;
        let has_local = !self.local_slots.is_empty();
        for cid in 0..self.columns.len() {
            let col = &mut self.columns[cid];
            if !col.alive {
                continue;
            }
            col.retain(&mut self.spills, |e| {
                e.count *= factor;
                e.count >= prune_below
            });
            let len = col.len(&self.spills);
            if len == 0 {
                let (kx, ky) = (col.kx, col.ky);
                col.alive = false;
                self.free_cols.push(cid as u32);
                if has_local {
                    let dx = kx.wrapping_sub(local_ox) as u32;
                    let dy = ky.wrapping_sub(local_oy) as u32;
                    if (dx | dy) < LOCAL_DIM as u32 {
                        self.local_slots[((dy << 8) | dx) as usize] = u32::MAX;
                        continue;
                    }
                }
                self.far_map.remove(&pack_col_key(kx, ky));
            } else {
                remaining += len;
            }
        }
        self.total_voxels = remaining;
        self.last_stats.total_voxels = remaining;
    }

    #[inline]
    pub fn count_at(&self, x_m: f32, y_m: f32, z_m: f32) -> f32 {
        let (kx, ky, kz) = Self::to_key_coords(x_m, y_m, z_m, self.config.voxel_size_m);
        let Some(cid) = self.lookup_col_id(kx, ky) else {
            return 0.0;
        };
        self.columns[cid as usize].find_count(&self.spills, kz)
    }

    #[inline]
    pub fn contains(&self, x_m: f32, y_m: f32, z_m: f32) -> bool {
        self.count_at(x_m, y_m, z_m) >= 1.0
    }

    #[inline]
    pub fn voxel_count(&self) -> usize {
        self.total_voxels
    }

    #[inline]
    pub fn last_stats(&self) -> (LtMapVoxelUpdateStats, &str) {
        (self.last_stats, &self.last_stats_frame_id)
    }
}
