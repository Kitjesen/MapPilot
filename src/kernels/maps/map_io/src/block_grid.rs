#![forbid(unsafe_code)]

use crate::common::{
    fast_map_with_capacity, fast_set_with_capacity, FastHashMap, FastHashSet, MapError, MapResult,
};

const MAGIC: [u8; 8] = *b"LTBGRID\0";
const SCHEMA_VERSION: u32 = 1;
const ENDIAN_MARKER: u32 = 0x0102_0304;
const HEADER_SIZE: u32 = 96;
const PERSISTED_CELL_SIZE: usize = 20;
const FNV_OFFSET: u64 = 14_695_981_039_346_656_037;
const FNV_PRIME: u64 = 1_099_511_628_211;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapBlockGridConfig {
    pub cell_size_m: f32,
    pub block_size: i32,
    pub hit_log_odds: f32,
    pub miss_log_odds: f32,
    pub min_log_odds: f32,
    pub max_log_odds: f32,
    pub occupied_threshold: f32,
    pub prune_abs_log_odds_below: f32,
    pub max_runtime_cells: u64,
    pub max_runtime_blocks: u64,
    pub max_persisted_cells: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapBlockGridStats {
    pub rays: usize,
    pub free_updates: usize,
    pub hit_updates: usize,
    pub cleared_cells: usize,
    pub pruned_cells: usize,
    pub capacity_rejections: usize,
    pub total_cells: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapBlockGridRoi {
    pub min_x_m: f32,
    pub min_y_m: f32,
    pub min_z_m: f32,
    pub max_x_m: f32,
    pub max_y_m: f32,
    pub max_z_m: f32,
    pub max_cells: usize,
    pub enabled: u8,
    pub _pad: [u8; 7],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct CellKey {
    x: i32,
    y: i32,
    z: i32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct BlockKey {
    x: i32,
    y: i32,
    z: i32,
}

#[derive(Clone, Copy, Debug, Default)]
struct Cell {
    log_odds: f32,
    hits: u16,
    misses: u16,
}

struct Block {
    key: BlockKey,
    cells: Vec<Cell>,
    occupied: Vec<u8>,
    live_count: usize,
}

#[derive(Clone, Debug)]
pub struct BlockGridSnapshot {
    pub frame_id: String,
    pub stamp_ns: i64,
    pub cell_size_m: f32,
    pub generation: u64,
    pub ix: Vec<i32>,
    pub iy: Vec<i32>,
    pub iz: Vec<i32>,
    pub center_x_m: Vec<f32>,
    pub center_y_m: Vec<f32>,
    pub center_z_m: Vec<f32>,
    pub occupancy_probability: Vec<f32>,
    pub hit_count: Vec<u16>,
    pub miss_count: Vec<u16>,
}

pub struct PersistentBlockGrid {
    config: LtMapBlockGridConfig,
    blocks: Vec<Block>,
    block_index: FastHashMap<BlockKey, usize>,
    // Secondary (bx, by) -> block indices map for O(touched_blocks) column clears.
    xy_blocks: FastHashMap<(i32, i32), Vec<usize>>,
    scratch_free_keys: Vec<CellKey>,
    scratch_new_blocks: FastHashSet<BlockKey>,
    frame_id: String,
    stamp_ns: i64,
    generation: u64,
    live_cell_count: usize,
    last_stats: LtMapBlockGridStats,
}

#[inline]
fn fnv1a(bytes: &[u8]) -> u64 {
    let mut hash = FNV_OFFSET;
    for &b in bytes {
        hash ^= b as u64;
        hash = hash.wrapping_mul(FNV_PRIME);
    }
    hash
}

#[inline]
fn prob_from_log_odds(log_odds: f32) -> f32 {
    1.0_f32 / (1.0_f32 + (-log_odds).exp())
}

#[inline]
fn to_cell_key(x_m: f32, y_m: f32, z_m: f32, cell_size_m: f32) -> CellKey {
    CellKey {
        x: (x_m / cell_size_m).floor() as i32,
        y: (y_m / cell_size_m).floor() as i32,
        z: (z_m / cell_size_m).floor() as i32,
    }
}

#[inline]
fn to_block_key(cell: CellKey, block_size: i32) -> BlockKey {
    BlockKey {
        x: cell.x.div_euclid(block_size),
        y: cell.y.div_euclid(block_size),
        z: cell.z.div_euclid(block_size),
    }
}

#[inline]
fn cell_offset(cell: CellKey, block_key: BlockKey, block_size: i32) -> usize {
    let lx = (cell.x - block_key.x * block_size) as usize;
    let ly = (cell.y - block_key.y * block_size) as usize;
    let lz = (cell.z - block_key.z * block_size) as usize;
    let bs = block_size as usize;
    lx + ly * bs + lz * bs * bs
}

#[inline]
fn trace_free_cells<F>(
    ox: f32,
    oy: f32,
    oz: f32,
    hx: f32,
    hy: f32,
    hz: f32,
    cell_size_d: f64,
    start_key: CellKey,
    hit_key: CellKey,
    max_steps: usize,
    mut visitor: F,
) -> bool
where
    F: FnMut(CellKey) -> bool,
{
    if start_key == hit_key {
        return true;
    }
    let sx = (ox as f64) / cell_size_d;
    let sy = (oy as f64) / cell_size_d;
    let sz = (oz as f64) / cell_size_d;
    let rdx = (hx as f64) / cell_size_d - sx;
    let rdy = (hy as f64) / cell_size_d - sy;
    let rdz = (hz as f64) / cell_size_d - sz;

    let init_axis = |start_c: i32, hit_c: i32, s_coord: f64, delta: f64| -> (i32, f64, f64) {
        if hit_c == start_c {
            return (0, f64::INFINITY, f64::INFINITY);
        }
        if hit_c > start_c {
            if delta > 0.0 {
                (1, (((start_c + 1) as f64 - s_coord) / delta).max(0.0), 1.0 / delta)
            } else {
                (1, 0.0, 0.0)
            }
        } else if delta < 0.0 {
            (-1, ((start_c as f64 - s_coord) / delta).max(0.0), -1.0 / delta)
        } else {
            (-1, 0.0, 0.0)
        }
    };

    let (step_x, mut t_max_x, t_delta_x) = init_axis(start_key.x, hit_key.x, sx, rdx);
    let (step_y, mut t_max_y, t_delta_y) = init_axis(start_key.y, hit_key.y, sy, rdy);
    let (step_z, mut t_max_z, t_delta_z) = init_axis(start_key.z, hit_key.z, sz, rdz);

    let mut current = start_key;
    for _ in 0..max_steps {
        if current == hit_key {
            break;
        }
        if !visitor(current) {
            return false;
        }
        if current.x == hit_key.x {
            t_max_x = f64::INFINITY;
        }
        if current.y == hit_key.y {
            t_max_y = f64::INFINITY;
        }
        if current.z == hit_key.z {
            t_max_z = f64::INFINITY;
        }
        let crossing = t_max_x.min(t_max_y).min(t_max_z);
        if !crossing.is_finite() {
            break;
        }
        let tolerance = 4.0 * f64::EPSILON * crossing.abs().max(1.0);
        if t_max_x - crossing <= tolerance {
            current.x += step_x;
            t_max_x += t_delta_x;
        }
        if t_max_y - crossing <= tolerance {
            current.y += step_y;
            t_max_y += t_delta_y;
        }
        if t_max_z - crossing <= tolerance {
            current.z += step_z;
            t_max_z += t_delta_z;
        }
    }
    true
}

impl PersistentBlockGrid {
    pub fn validate_config(config: &LtMapBlockGridConfig) -> MapResult<()> {
        if !(config.cell_size_m > 0.0) || !config.cell_size_m.is_finite() {
            return Err(MapError::invalid_arg(
                "BlockGridConfig.cell_size_m must be finite and > 0",
            ));
        }
        if config.block_size <= 0 || config.block_size > 128 {
            return Err(MapError::invalid_arg(
                "BlockGridConfig.block_size must be in [1, 128]",
            ));
        }
        if !config.hit_log_odds.is_finite()
            || !(config.hit_log_odds > 0.0)
            || !config.miss_log_odds.is_finite()
            || !(config.miss_log_odds > 0.0)
        {
            return Err(MapError::invalid_arg(
                "BlockGridConfig hit/miss log odds must be finite and > 0",
            ));
        }
        if !config.min_log_odds.is_finite()
            || !config.max_log_odds.is_finite()
            || !(config.min_log_odds < config.max_log_odds)
        {
            return Err(MapError::invalid_arg(
                "BlockGridConfig log odds clamp is invalid",
            ));
        }
        if !config.occupied_threshold.is_finite()
            || config.occupied_threshold <= 0.0
            || config.occupied_threshold >= 1.0
        {
            return Err(MapError::invalid_arg(
                "BlockGridConfig.occupied_threshold must be in (0, 1)",
            ));
        }
        if !config.prune_abs_log_odds_below.is_finite() || config.prune_abs_log_odds_below < 0.0 {
            return Err(MapError::invalid_arg(
                "BlockGridConfig.prune_abs_log_odds_below is invalid",
            ));
        }
        if config.max_runtime_cells == 0
            || config.max_runtime_blocks == 0
            || config.max_persisted_cells == 0
        {
            return Err(MapError::invalid_arg(
                "BlockGridConfig capacity limits must be non-zero",
            ));
        }
        Ok(())
    }

    pub fn new(config: LtMapBlockGridConfig) -> MapResult<Self> {
        Self::validate_config(&config)?;
        Ok(Self {
            config,
            blocks: Vec::new(),
            block_index: fast_map_with_capacity(64),
            xy_blocks: fast_map_with_capacity(64),
            scratch_free_keys: Vec::new(),
            scratch_new_blocks: fast_set_with_capacity(16),
            frame_id: "map".to_string(),
            stamp_ns: 0,
            generation: 0,
            live_cell_count: 0,
            last_stats: LtMapBlockGridStats::default(),
        })
    }

    pub fn reset(&mut self) {
        self.blocks.clear();
        self.block_index.clear();
        self.xy_blocks.clear();
        self.live_cell_count = 0;
        self.generation += 1;
        self.last_stats = LtMapBlockGridStats::default();
    }

    pub fn set_frame(&mut self, frame_id: &str) {
        self.frame_id = if frame_id.is_empty() {
            "map".to_string()
        } else {
            frame_id.to_string()
        };
    }

    pub fn set_stamp_ns(&mut self, stamp_ns: i64) {
        self.stamp_ns = stamp_ns;
    }

    #[inline]
    fn block_cell_count(&self) -> usize {
        let bs = self.config.block_size as usize;
        bs * bs * bs
    }

    #[inline]
    fn find_cell(&self, key: CellKey) -> Option<&Cell> {
        let block_key = to_block_key(key, self.config.block_size);
        let &idx = self.block_index.get(&block_key)?;
        let block = &self.blocks[idx];
        let offset = cell_offset(key, block_key, self.config.block_size);
        if block.occupied[offset] == 0 {
            return None;
        }
        Some(&block.cells[offset])
    }

    #[inline]
    fn ensure_cell_with_cache(
        &mut self,
        key: CellKey,
        cache: &mut Option<(usize, i64, i64, i64, i64, i64, i64)>,
    ) -> Option<(usize, usize)> {
        let block_size = self.config.block_size;
        let block_size_i64 = block_size as i64;
        let block_plane = (block_size as usize) * (block_size as usize);

        let (b_idx, offset) = if let Some((idx, min_x, max_x, min_y, max_y, min_z, max_z)) = *cache
        {
            let kx = key.x as i64;
            let ky = key.y as i64;
            let kz = key.z as i64;
            if kx >= min_x && kx < max_x && ky >= min_y && ky < max_y && kz >= min_z && kz < max_z {
                let off = ((kx - min_x)
                    + (ky - min_y) * block_size_i64
                    + (kz - min_z) * (block_plane as i64)) as usize;
                (idx, off)
            } else {
                self.lookup_or_create_block(key, cache)?
            }
        } else {
            self.lookup_or_create_block(key, cache)?
        };

        let block = &mut self.blocks[b_idx];
        if block.occupied[offset] == 0 {
            if (self.live_cell_count as u64) >= self.config.max_runtime_cells {
                return None;
            }
            block.occupied[offset] = 1;
            block.live_count += 1;
            self.live_cell_count += 1;
        }
        Some((b_idx, offset))
    }

    #[inline]
    fn lookup_or_create_block(
        &mut self,
        key: CellKey,
        cache: &mut Option<(usize, i64, i64, i64, i64, i64, i64)>,
    ) -> Option<(usize, usize)> {
        let block_size = self.config.block_size;
        let block_key = to_block_key(key, block_size);
        let b_idx = if let Some(&idx) = self.block_index.get(&block_key) {
            idx
        } else {
            if (self.blocks.len() as u64) >= self.config.max_runtime_blocks
                || (self.live_cell_count as u64) >= self.config.max_runtime_cells
            {
                return None;
            }
            let count = self.block_cell_count();
            let idx = self.blocks.len();
            self.blocks.push(Block {
                key: block_key,
                cells: vec![Cell::default(); count],
                occupied: vec![0u8; count],
                live_count: 0,
            });
            self.block_index.insert(block_key, idx);
            self.xy_blocks
                .entry((block_key.x, block_key.y))
                .or_default()
                .push(idx);
            idx
        };
        let bs64 = block_size as i64;
        let min_x = (block_key.x as i64) * bs64;
        let min_y = (block_key.y as i64) * bs64;
        let min_z = (block_key.z as i64) * bs64;
        *cache = Some((
            b_idx,
            min_x,
            min_x + bs64,
            min_y,
            min_y + bs64,
            min_z,
            min_z + bs64,
        ));
        let off = cell_offset(key, block_key, block_size);
        Some((b_idx, off))
    }

    #[inline]
    fn apply_hit_cached(
        &mut self,
        key: CellKey,
        cache: &mut Option<(usize, i64, i64, i64, i64, i64, i64)>,
    ) -> bool {
        let Some((b_idx, off)) = self.ensure_cell_with_cache(key, cache) else {
            return false;
        };
        let cell = &mut self.blocks[b_idx].cells[off];
        cell.log_odds = self
            .config
            .max_log_odds
            .min(cell.log_odds + self.config.hit_log_odds);
        cell.hits = cell.hits.saturating_add(1);
        true
    }

    #[inline]
    fn apply_miss_cached(
        &mut self,
        key: CellKey,
        cache: &mut Option<(usize, i64, i64, i64, i64, i64, i64)>,
    ) -> bool {
        let Some((b_idx, off)) = self.ensure_cell_with_cache(key, cache) else {
            return false;
        };
        let cell = &mut self.blocks[b_idx].cells[off];
        cell.log_odds = self
            .config
            .min_log_odds
            .max(cell.log_odds - self.config.miss_log_odds);
        cell.misses = cell.misses.saturating_add(1);
        true
    }

    pub fn insert_hit(&mut self, x_m: f32, y_m: f32, z_m: f32) {
        if !x_m.is_finite() || !y_m.is_finite() || !z_m.is_finite() {
            return;
        }
        let mut cache = None;
        let applied = self.apply_hit_cached(
            to_cell_key(x_m, y_m, z_m, self.config.cell_size_m),
            &mut cache,
        );
        if applied {
            self.generation += 1;
        }
        self.last_stats = LtMapBlockGridStats {
            hit_updates: usize::from(applied),
            capacity_rejections: usize::from(!applied),
            total_cells: self.live_cell_count,
            ..Default::default()
        };
    }

    pub fn insert_rays(
        &mut self,
        origins_xyz: Option<&[f32]>,
        single_origin: Option<[f32; 3]>,
        hits_xyz: &[f32],
        ray_count: usize,
        max_range_m: f32,
    ) -> MapResult<LtMapBlockGridStats> {
        let mut stats = LtMapBlockGridStats::default();
        if ray_count == 0 {
            self.last_stats = stats;
            return Ok(stats);
        }
        if max_range_m < 0.0 || !max_range_m.is_finite() {
            return Err(MapError::invalid_arg(
                "InsertRays max_range_m must be finite and >= 0",
            ));
        }
        if hits_xyz.len() < ray_count * 3 {
            return Err(MapError::invalid_arg("InsertRays hit buffer is truncated"));
        }
        if let Some(orig) = origins_xyz {
            if orig.len() < ray_count * 3 {
                return Err(MapError::invalid_arg(
                    "InsertRays origin buffer is truncated",
                ));
            }
        }
        if let Some(so) = single_origin {
            if !so[0].is_finite() || !so[1].is_finite() || !so[2].is_finite() {
                stats.total_cells = self.live_cell_count;
                self.last_stats = stats;
                return Ok(stats);
            }
        }

        let cell_size = self.config.cell_size_m;
        let cell_size_d = cell_size as f64;
        let block_size = self.config.block_size;
        let single_start_key = single_origin
            .map(|o| to_cell_key(o[0], o[1], o[2], cell_size))
            .unwrap_or(CellKey { x: 0, y: 0, z: 0 });
        let mut cache = None;

        for ray in 0..ray_count {
            let (ox, oy, oz) = if let Some(so) = single_origin {
                (so[0], so[1], so[2])
            } else {
                let o = origins_xyz.unwrap();
                (o[ray * 3], o[ray * 3 + 1], o[ray * 3 + 2])
            };
            let mut hx = hits_xyz[ray * 3];
            let mut hy = hits_xyz[ray * 3 + 1];
            let mut hz = hits_xyz[ray * 3 + 2];
            if !ox.is_finite()
                || !oy.is_finite()
                || !oz.is_finite()
                || !hx.is_finite()
                || !hy.is_finite()
                || !hz.is_finite()
            {
                continue;
            }
            let dx = hx - ox;
            let dy = hy - oy;
            let dz = hz - oz;
            let length = (dx * dx + dy * dy + dz * dz).sqrt();
            if !(length > 0.0) {
                continue;
            }
            let clamped = max_range_m > 0.0 && length > max_range_m;
            if clamped {
                let scale = max_range_m / length;
                hx = ox + dx * scale;
                hy = oy + dy * scale;
                hz = oz + dz * scale;
            }

            let start_key = if single_origin.is_some() {
                single_start_key
            } else {
                to_cell_key(ox, oy, oz, cell_size)
            };
            let hit_key = to_cell_key(hx, hy, hz, cell_size);
            let max_steps_u64 = (hit_key.x as i64 - start_key.x as i64).unsigned_abs()
                + (hit_key.y as i64 - start_key.y as i64).unsigned_abs()
                + (hit_key.z as i64 - start_key.z as i64).unsigned_abs();
            let max_steps = max_steps_u64.min((usize::MAX - 1) as u64) as usize;
            let max_ray_cells = max_steps_u64.saturating_add(1);
            let available_cells = self.config.max_runtime_cells - (self.live_cell_count as u64);
            let available_blocks = self.config.max_runtime_blocks - (self.blocks.len() as u64);

            if available_cells >= max_ray_cells && available_blocks >= max_ray_cells {
                let mut fast_ok = true;
                trace_free_cells(
                    ox,
                    oy,
                    oz,
                    hx,
                    hy,
                    hz,
                    cell_size_d,
                    start_key,
                    hit_key,
                    max_steps,
                    |free_key| {
                        if !self.apply_miss_cached(free_key, &mut cache) {
                            fast_ok = false;
                            return false;
                        }
                        stats.free_updates += 1;
                        true
                    },
                );
                let endpoint_ok = if clamped {
                    // Range-clamped rays observe free space up to max_range_m, not a surface hit.
                    self.apply_miss_cached(hit_key, &mut cache)
                } else {
                    self.apply_hit_cached(hit_key, &mut cache)
                };
                if !fast_ok || !endpoint_ok {
                    return Err(MapError::capacity(
                        "block grid ray fast-path capacity invariant failed",
                    ));
                }
                if clamped {
                    stats.free_updates += 1;
                } else {
                    stats.hit_updates += 1;
                }
                stats.rays += 1;
                continue;
            }

            // Preflight atomic capacity check
            let mut free_keys = std::mem::take(&mut self.scratch_free_keys);
            let mut new_blocks = std::mem::take(&mut self.scratch_new_blocks);
            free_keys.clear();
            new_blocks.clear();
            let mut new_cells: u64 = 0;

            let mut register_new = |key: CellKey| -> bool {
                if self.find_cell(key).is_some() {
                    return true;
                }
                new_cells += 1;
                let bk = to_block_key(key, block_size);
                if !self.block_index.contains_key(&bk) {
                    new_blocks.insert(bk);
                }
                new_cells <= available_cells && (new_blocks.len() as u64) <= available_blocks
            };

            let mut capacity_rejected = !trace_free_cells(
                ox,
                oy,
                oz,
                hx,
                hy,
                hz,
                cell_size_d,
                start_key,
                hit_key,
                max_steps,
                |free_key| {
                    free_keys.push(free_key);
                    register_new(free_key)
                },
            );
            if !capacity_rejected && !register_new(hit_key) {
                capacity_rejected = true;
            }
            if capacity_rejected {
                stats.capacity_rejections += (new_cells as usize).max(1);
                stats.rays += 1;
                self.scratch_free_keys = free_keys;
                self.scratch_new_blocks = new_blocks;
                continue;
            }

            for &free_key in &free_keys {
                if !self.apply_miss_cached(free_key, &mut cache) {
                    self.scratch_free_keys = free_keys;
                    self.scratch_new_blocks = new_blocks;
                    return Err(MapError::capacity(
                        "block grid ray capacity preflight invariant failed",
                    ));
                }
                stats.free_updates += 1;
            }
            self.scratch_free_keys = free_keys;
            self.scratch_new_blocks = new_blocks;
            let endpoint_ok = if clamped {
                self.apply_miss_cached(hit_key, &mut cache)
            } else {
                self.apply_hit_cached(hit_key, &mut cache)
            };
            if !endpoint_ok {
                return Err(MapError::capacity(
                    "block grid ray hit capacity preflight invariant failed",
                ));
            }
            if clamped {
                stats.free_updates += 1;
            } else {
                stats.hit_updates += 1;
            }
            stats.rays += 1;
        }

        if stats.free_updates > 0 || stats.hit_updates > 0 {
            self.generation += 1;
        }
        stats.total_cells = self.live_cell_count;
        self.last_stats = stats;
        Ok(stats)
    }

    pub fn clear_columns(
        &mut self,
        columns_xy: &[f32],
        column_count: usize,
        min_z_m: f32,
        max_z_m: f32,
    ) -> MapResult<usize> {
        if column_count == 0 {
            return Ok(0);
        }
        if columns_xy.len() < column_count * 2
            || !min_z_m.is_finite()
            || !max_z_m.is_finite()
            || min_z_m > max_z_m
        {
            return Err(MapError::invalid_arg("ClearColumns arguments are invalid"));
        }
        let bs = self.config.block_size;
        let bsu = bs as usize;
        let plane = bsu * bsu;
        let cell_size = self.config.cell_size_m;

        // Group unique requested (gx, gy) columns by (bx, by) so only matching block stacks are visited.
        let mut seen_cols: FastHashSet<u64> = fast_set_with_capacity(column_count);
        let mut by_block_xy: FastHashMap<(i32, i32), Vec<(usize, usize)>> =
            fast_map_with_capacity(column_count.min(64));
        for i in 0..column_count {
            let x_m = columns_xy[i * 2];
            let y_m = columns_xy[i * 2 + 1];
            if !x_m.is_finite() || !y_m.is_finite() {
                continue;
            }
            let key = to_cell_key(x_m, y_m, 0.0, cell_size);
            let col_key = ((key.x as u32 as u64) << 32) | (key.y as u32 as u64);
            if !seen_cols.insert(col_key) {
                continue;
            }
            let bx = key.x.div_euclid(bs);
            let by = key.y.div_euclid(bs);
            let lx = (key.x - bx * bs) as usize;
            let ly = (key.y - by * bs) as usize;
            by_block_xy.entry((bx, by)).or_default().push((lx, ly));
        }
        if by_block_xy.is_empty() {
            return Ok(0);
        }

        let gz_lo = ((min_z_m / cell_size).floor() as i64).saturating_sub(1);
        let gz_hi = ((max_z_m / cell_size).ceil() as i64).saturating_add(1);
        let mut cleared = 0usize;

        for ((bx, by), local_cols) in by_block_xy {
            let Some(block_indices) = self.xy_blocks.get(&(bx, by)) else {
                continue;
            };
            for &b_idx in block_indices {
                let block = &mut self.blocks[b_idx];
                if block.live_count == 0 {
                    continue;
                }
                let base_z = block.key.z as i64 * (bs as i64);
                let top_z = base_z + (bs as i64) - 1;
                if top_z < gz_lo || base_z > gz_hi {
                    continue;
                }
                let lz_start = (gz_lo.max(base_z) - base_z) as usize;
                let lz_end = (gz_hi.min(top_z) - base_z) as usize;
                for lz in lz_start..=lz_end {
                    let gz = (base_z as i32) + (lz as i32);
                    let center_z = (gz as f32 + 0.5) * cell_size;
                    if center_z < min_z_m || center_z > max_z_m {
                        continue;
                    }
                    let z_off = lz * plane;
                    for &(lx, ly) in &local_cols {
                        let offset = z_off + ly * bsu + lx;
                        if block.occupied[offset] != 0 {
                            block.occupied[offset] = 0;
                            block.cells[offset] = Cell::default();
                            block.live_count -= 1;
                            self.live_cell_count -= 1;
                            cleared += 1;
                        }
                    }
                }
            }
        }
        if cleared > 0 {
            self.prune_empty_blocks();
            self.generation += 1;
        }
        self.last_stats = LtMapBlockGridStats {
            cleared_cells: cleared,
            total_cells: self.live_cell_count,
            ..Default::default()
        };
        Ok(cleared)
    }

    pub fn decay(&mut self, factor: f32) -> MapResult<usize> {
        if !factor.is_finite() || !(0.0..=1.0).contains(&factor) {
            return Err(MapError::invalid_arg("Decay factor must be in [0, 1]"));
        }
        let prune_below = self.config.prune_abs_log_odds_below;
        let mut pruned = 0usize;
        let mut changed = false;

        for block in &mut self.blocks {
            if block.live_count == 0 {
                continue;
            }
            for i in 0..block.occupied.len() {
                if block.occupied[i] == 0 {
                    continue;
                }
                let prev = block.cells[i].log_odds;
                block.cells[i].log_odds *= factor;
                changed = changed || block.cells[i].log_odds != prev;
                if block.cells[i].log_odds.abs() < prune_below {
                    block.occupied[i] = 0;
                    block.cells[i] = Cell::default();
                    block.live_count -= 1;
                    self.live_cell_count -= 1;
                    pruned += 1;
                }
            }
        }
        if pruned > 0 {
            self.prune_empty_blocks();
        }
        if changed {
            self.generation += 1;
        }
        self.last_stats = LtMapBlockGridStats {
            pruned_cells: pruned,
            total_cells: self.live_cell_count,
            ..Default::default()
        };
        Ok(pruned)
    }

    fn prune_empty_blocks(&mut self) {
        let mut i = 0;
        while i < self.blocks.len() {
            if self.blocks[i].live_count == 0 {
                let removed_key = self.blocks[i].key;
                self.block_index.remove(&removed_key);
                if let Some(col_vec) = self.xy_blocks.get_mut(&(removed_key.x, removed_key.y)) {
                    if let Some(pos) = col_vec.iter().position(|&idx| idx == i) {
                        col_vec.swap_remove(pos);
                    }
                    if col_vec.is_empty() {
                        self.xy_blocks.remove(&(removed_key.x, removed_key.y));
                    }
                }
                let last_idx = self.blocks.len() - 1;
                if i != last_idx {
                    self.blocks.swap(i, last_idx);
                    let moved_key = self.blocks[i].key;
                    self.block_index.insert(moved_key, i);
                    if let Some(col_vec) = self.xy_blocks.get_mut(&(moved_key.x, moved_key.y)) {
                        if let Some(slot) = col_vec.iter_mut().find(|&&mut idx| idx == last_idx) {
                            *slot = i;
                        }
                    }
                }
                self.blocks.pop();
            } else {
                i += 1;
            }
        }
    }

    #[inline]
    pub fn occupancy_probability(&self, x_m: f32, y_m: f32, z_m: f32) -> f32 {
        if !x_m.is_finite() || !y_m.is_finite() || !z_m.is_finite() {
            return 0.5;
        }
        match self.find_cell(to_cell_key(x_m, y_m, z_m, self.config.cell_size_m)) {
            Some(c) => prob_from_log_odds(c.log_odds),
            None => 0.5,
        }
    }

    #[inline]
    pub fn contains(&self, x_m: f32, y_m: f32, z_m: f32) -> bool {
        self.occupancy_probability(x_m, y_m, z_m) >= self.config.occupied_threshold
    }

    #[inline]
    pub fn cell_count(&self) -> usize {
        self.live_cell_count
    }

    #[inline]
    pub fn generation(&self) -> u64 {
        self.generation
    }

    #[inline]
    pub fn last_stats(&self) -> LtMapBlockGridStats {
        self.last_stats
    }

    pub fn snapshot(&self, roi: &LtMapBlockGridRoi) -> MapResult<BlockGridSnapshot> {
        let roi_enabled = roi.enabled != 0;
        if roi_enabled
            && (!roi.min_x_m.is_finite()
                || !roi.min_y_m.is_finite()
                || !roi.min_z_m.is_finite()
                || !roi.max_x_m.is_finite()
                || !roi.max_y_m.is_finite()
                || !roi.max_z_m.is_finite()
                || roi.min_x_m > roi.max_x_m
                || roi.min_y_m > roi.max_y_m
                || roi.min_z_m > roi.max_z_m)
        {
            return Err(MapError::invalid_arg("block grid snapshot ROI is invalid"));
        }

        struct Entry {
            dist2: f64,
            x: i32,
            y: i32,
            z: i32,
            log_odds: f32,
            hits: u16,
            misses: u16,
        }

        let cap = if roi.max_cells > 0 {
            self.live_cell_count.min(roi.max_cells)
        } else {
            self.live_cell_count
        };
        let mut entries = Vec::with_capacity(cap);
        let center_x = if roi_enabled {
            0.5 * (roi.min_x_m as f64 + roi.max_x_m as f64)
        } else {
            0.0
        };
        let center_y = if roi_enabled {
            0.5 * (roi.min_y_m as f64 + roi.max_y_m as f64)
        } else {
            0.0
        };
        let center_z = if roi_enabled {
            0.5 * (roi.min_z_m as f64 + roi.max_z_m as f64)
        } else {
            0.0
        };

        let bs = self.config.block_size;
        let bsu = bs as usize;
        let plane = bsu * bsu;
        let cell_size = self.config.cell_size_m;

        for block in &self.blocks {
            if block.live_count == 0 {
                continue;
            }
            let base_x = block.key.x * bs;
            let base_y = block.key.y * bs;
            let base_z = block.key.z * bs;
            if roi_enabled {
                let min_cx = (base_x as f32 + 0.5) * cell_size;
                let max_cx = ((base_x + bs - 1) as f32 + 0.5) * cell_size;
                let min_cy = (base_y as f32 + 0.5) * cell_size;
                let max_cy = ((base_y + bs - 1) as f32 + 0.5) * cell_size;
                let min_cz = (base_z as f32 + 0.5) * cell_size;
                let max_cz = ((base_z + bs - 1) as f32 + 0.5) * cell_size;
                if max_cx < roi.min_x_m
                    || min_cx > roi.max_x_m
                    || max_cy < roi.min_y_m
                    || min_cy > roi.max_y_m
                    || max_cz < roi.min_z_m
                    || min_cz > roi.max_z_m
                {
                    continue;
                }
            }
            for lz in 0..bs {
                let gz = base_z + lz;
                let cz = (gz as f32 + 0.5) * cell_size;
                if roi_enabled && (cz < roi.min_z_m || cz > roi.max_z_m) {
                    continue;
                }
                let z_off = (lz as usize) * plane;
                for ly in 0..bs {
                    let gy = base_y + ly;
                    let cy = (gy as f32 + 0.5) * cell_size;
                    if roi_enabled && (cy < roi.min_y_m || cy > roi.max_y_m) {
                        continue;
                    }
                    let row_off = z_off + (ly as usize) * bsu;
                    for lx in 0..bs {
                        let offset = row_off + (lx as usize);
                        if block.occupied[offset] == 0 {
                            continue;
                        }
                        let gx = base_x + lx;
                        let cx = (gx as f32 + 0.5) * cell_size;
                        if roi_enabled && (cx < roi.min_x_m || cx > roi.max_x_m) {
                            continue;
                        }
                        let cell = block.cells[offset];
                        let dist2 = if roi.max_cells > 0 {
                            let dx = cx as f64 - center_x;
                            let dy = cy as f64 - center_y;
                            let dz = cz as f64 - center_z;
                            dx * dx + dy * dy + dz * dz
                        } else {
                            0.0
                        };
                        entries.push(Entry {
                            dist2,
                            x: gx,
                            y: gy,
                            z: gz,
                            log_odds: cell.log_odds,
                            hits: cell.hits,
                            misses: cell.misses,
                        });
                    }
                }
            }
        }

        if roi.max_cells > 0 && entries.len() > roi.max_cells {
            let k = roi.max_cells;
            entries.select_nth_unstable_by(k, |a, b| {
                a.dist2
                    .total_cmp(&b.dist2)
                    .then_with(|| a.x.cmp(&b.x))
                    .then_with(|| a.y.cmp(&b.y))
                    .then_with(|| a.z.cmp(&b.z))
            });
            entries.truncate(k);
        }
        entries.sort_unstable_by(|a, b| (a.x, a.y, a.z).cmp(&(b.x, b.y, b.z)));

        let count = entries.len();
        let mut ix = Vec::with_capacity(count);
        let mut iy = Vec::with_capacity(count);
        let mut iz = Vec::with_capacity(count);
        let mut center_x_m = Vec::with_capacity(count);
        let mut center_y_m = Vec::with_capacity(count);
        let mut center_z_m = Vec::with_capacity(count);
        let mut occupancy_probability = Vec::with_capacity(count);
        let mut hit_count = Vec::with_capacity(count);
        let mut miss_count = Vec::with_capacity(count);

        for e in entries {
            ix.push(e.x);
            iy.push(e.y);
            iz.push(e.z);
            center_x_m.push((e.x as f32 + 0.5) * cell_size);
            center_y_m.push((e.y as f32 + 0.5) * cell_size);
            center_z_m.push((e.z as f32 + 0.5) * cell_size);
            occupancy_probability.push(prob_from_log_odds(e.log_odds));
            hit_count.push(e.hits);
            miss_count.push(e.misses);
        }

        Ok(BlockGridSnapshot {
            frame_id: self.frame_id.clone(),
            stamp_ns: self.stamp_ns,
            cell_size_m: cell_size,
            generation: self.generation,
            ix,
            iy,
            iz,
            center_x_m,
            center_y_m,
            center_z_m,
            occupancy_probability,
            hit_count,
            miss_count,
        })
    }

    pub fn encode_binary(&self) -> MapResult<Vec<u8>> {
        if (self.live_cell_count as u64) > self.config.max_persisted_cells {
            return Err(MapError::capacity(
                "block grid cell count exceeds persisted artifact limit",
            ));
        }

        let mut sorted: Vec<(i32, i32, i32, Cell)> = Vec::with_capacity(self.live_cell_count);
        let bs = self.config.block_size;
        let bsu = bs as usize;
        let plane = bsu * bsu;
        for block in &self.blocks {
            if block.live_count == 0 {
                continue;
            }
            let base_x = block.key.x * bs;
            let base_y = block.key.y * bs;
            let base_z = block.key.z * bs;
            for offset in 0..block.occupied.len() {
                if block.occupied[offset] == 0 {
                    continue;
                }
                let lx = (offset % bsu) as i32;
                let ly = ((offset / bsu) % bsu) as i32;
                let lz = (offset / plane) as i32;
                sorted.push((base_x + lx, base_y + ly, base_z + lz, block.cells[offset]));
            }
        }
        sorted.sort_unstable_by(|a, b| (a.0, a.1, a.2).cmp(&(b.0, b.1, b.2)));

        let frame_bytes = self.frame_id.as_bytes();
        let body_len = frame_bytes.len() + sorted.len() * PERSISTED_CELL_SIZE;
        let mut body = Vec::with_capacity(body_len);
        body.extend_from_slice(frame_bytes);
        for (ix, iy, iz, cell) in &sorted {
            body.extend_from_slice(&ix.to_le_bytes());
            body.extend_from_slice(&iy.to_le_bytes());
            body.extend_from_slice(&iz.to_le_bytes());
            body.extend_from_slice(&cell.log_odds.to_le_bytes());
            body.extend_from_slice(&cell.hits.to_le_bytes());
            body.extend_from_slice(&cell.misses.to_le_bytes());
        }
        let checksum = fnv1a(&body);

        let mut out = Vec::with_capacity((HEADER_SIZE as usize) + body.len());
        out.extend_from_slice(&MAGIC);
        out.extend_from_slice(&SCHEMA_VERSION.to_le_bytes());
        out.extend_from_slice(&ENDIAN_MARKER.to_le_bytes());
        out.extend_from_slice(&HEADER_SIZE.to_le_bytes());
        out.extend_from_slice(&(frame_bytes.len() as u32).to_le_bytes());
        out.extend_from_slice(&self.config.cell_size_m.to_le_bytes());
        out.extend_from_slice(&self.config.block_size.to_le_bytes());
        out.extend_from_slice(&self.config.hit_log_odds.to_le_bytes());
        out.extend_from_slice(&self.config.miss_log_odds.to_le_bytes());
        out.extend_from_slice(&self.config.min_log_odds.to_le_bytes());
        out.extend_from_slice(&self.config.max_log_odds.to_le_bytes());
        out.extend_from_slice(&self.config.occupied_threshold.to_le_bytes());
        out.extend_from_slice(&self.config.prune_abs_log_odds_below.to_le_bytes());
        out.extend_from_slice(&self.generation.to_le_bytes());
        out.extend_from_slice(&self.stamp_ns.to_le_bytes());
        out.extend_from_slice(&(sorted.len() as u64).to_le_bytes());
        out.extend_from_slice(&(body.len() as u64).to_le_bytes());
        out.extend_from_slice(&checksum.to_le_bytes());
        debug_assert_eq!(out.len(), HEADER_SIZE as usize);
        out.extend_from_slice(&body);
        Ok(out)
    }

    pub fn decode_binary(bytes: &[u8], limits: &LtMapBlockGridConfig) -> MapResult<Self> {
        if bytes.len() < HEADER_SIZE as usize {
            return Err(MapError::format(
                "block grid binary is smaller than its header",
            ));
        }
        let r_u32 = |off: usize| -> u32 {
            u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
        };
        let r_i32 = |off: usize| -> i32 {
            i32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
        };
        let r_f32 = |off: usize| -> f32 { f32::from_bits(r_u32(off)) };
        let r_u64 = |off: usize| -> u64 {
            u64::from_le_bytes([
                bytes[off],
                bytes[off + 1],
                bytes[off + 2],
                bytes[off + 3],
                bytes[off + 4],
                bytes[off + 5],
                bytes[off + 6],
                bytes[off + 7],
            ])
        };
        let r_i64 = |off: usize| -> i64 { r_u64(off) as i64 };

        if bytes[0..8] != MAGIC {
            return Err(MapError::format("block grid binary magic mismatch"));
        }
        let schema_version = r_u32(8);
        if schema_version != SCHEMA_VERSION {
            return Err(MapError::format(
                "unsupported block grid binary schema version",
            ));
        }
        let endian_marker = r_u32(12);
        let header_size = r_u32(16);
        if endian_marker != ENDIAN_MARKER || header_size != HEADER_SIZE {
            return Err(MapError::format("unsupported block grid binary layout"));
        }
        let frame_id_size = r_u32(20) as u64;
        let cell_size_m = r_f32(24);
        let block_size = r_i32(28);
        let hit_log_odds = r_f32(32);
        let miss_log_odds = r_f32(36);
        let min_log_odds = r_f32(40);
        let max_log_odds = r_f32(44);
        let occupied_threshold = r_f32(48);
        let prune_abs_log_odds_below = r_f32(52);
        let generation = r_u64(56);
        let stamp_ns = r_i64(64);
        let cell_count = r_u64(72);
        let body_size = r_u64(80);
        let checksum = r_u64(88);

        if cell_count > limits.max_persisted_cells {
            return Err(MapError::format("block grid binary cell count exceeds limit"));
        }
        if cell_count > limits.max_runtime_cells {
            return Err(MapError::format(
                "block grid binary exceeds runtime cell capacity",
            ));
        }
        let expected_body = cell_count
            .checked_mul(PERSISTED_CELL_SIZE as u64)
            .and_then(|v| v.checked_add(frame_id_size))
            .ok_or_else(|| MapError::format("block grid binary body size overflow"))?;
        if body_size != expected_body {
            return Err(MapError::format(
                "block grid binary body size does not match header fields",
            ));
        }
        let total_expected = (header_size as u64)
            .checked_add(body_size)
            .ok_or_else(|| MapError::format("block grid binary file size overflow"))?;
        if (bytes.len() as u64) != total_expected {
            return Err(MapError::format(
                "block grid binary file size does not match header",
            ));
        }

        let body = &bytes[HEADER_SIZE as usize..];
        if fnv1a(body) != checksum {
            return Err(MapError::format("block grid binary checksum mismatch"));
        }

        let mut config = *limits;
        config.cell_size_m = cell_size_m;
        config.block_size = block_size;
        config.hit_log_odds = hit_log_odds;
        config.miss_log_odds = miss_log_odds;
        config.min_log_odds = min_log_odds;
        config.max_log_odds = max_log_odds;
        config.occupied_threshold = occupied_threshold;
        config.prune_abs_log_odds_below = prune_abs_log_odds_below;
        Self::validate_config(&config)?;

        let mut grid = Self::new(config)?;
        let fid_len = frame_id_size as usize;
        grid.frame_id = String::from_utf8_lossy(&body[..fid_len]).into_owned();
        grid.stamp_ns = stamp_ns;
        grid.generation = generation;

        let mut cursor = fid_len;
        let mut cache = None;
        for _ in 0..cell_count {
            if cursor + PERSISTED_CELL_SIZE > body.len() {
                return Err(MapError::format("block grid binary payload is truncated"));
            }
            let c = &body[cursor..cursor + PERSISTED_CELL_SIZE];
            let ix = i32::from_le_bytes([c[0], c[1], c[2], c[3]]);
            let iy = i32::from_le_bytes([c[4], c[5], c[6], c[7]]);
            let iz = i32::from_le_bytes([c[8], c[9], c[10], c[11]]);
            let lo = f32::from_le_bytes([c[12], c[13], c[14], c[15]]);
            let hits = u16::from_le_bytes([c[16], c[17]]);
            let misses = u16::from_le_bytes([c[18], c[19]]);
            cursor += PERSISTED_CELL_SIZE;

            if !lo.is_finite() {
                return Err(MapError::format(
                    "block grid binary contains non-finite log odds",
                ));
            }
            let Some((b_idx, off)) =
                grid.ensure_cell_with_cache(CellKey { x: ix, y: iy, z: iz }, &mut cache)
            else {
                return Err(MapError::format(
                    "block grid binary exceeds runtime block capacity",
                ));
            };
            let cell = &mut grid.blocks[b_idx].cells[off];
            cell.log_odds = lo.clamp(config.min_log_odds, config.max_log_odds);
            cell.hits = hits;
            cell.misses = misses;
        }
        if cursor != body.len() {
            return Err(MapError::format(
                "block grid binary has trailing payload bytes",
            ));
        }
        grid.last_stats.total_cells = grid.live_cell_count;
        Ok(grid)
    }
}
