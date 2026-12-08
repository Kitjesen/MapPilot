#![forbid(unsafe_code)]

mod raycast;
mod roll;
mod snapshot;
mod types;

use lingtu_map_io::common::{
    fast_map_with_capacity, CloudSlice, FastHashMap, MapError, MapResult,
    LT_MAP_CLOUD_XYZI_F32_INTERLEAVED, LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
};

use self::raycast::{flush_ray_word_main, OccRayBatch, OccRayPool, RayJob};
use self::types::*;

pub use self::types::{
    LtMapCollisionHitBounds, LtMapObservedFreeParams, LtMapRollingOccConfig,
    LtMapRollingOccFrameParams, LtMapRollingOccUpdateStats, RollingInflatedSnapshot,
    RollingOccupancyCellChunk, RollingOccupancySnapshot, RollingProject2DResult,
    OCCUPANCY_FREE, OCCUPANCY_OCCUPIED, OCCUPANCY_UNKNOWN,
};

pub struct RollingOccupancyGrid {
    config: LtMapRollingOccConfig,
    occupied_log_odds_threshold: f64,
    cells: Vec<Cell>,
    last_observed_ns: Vec<i64>,
    earliest_obs_ns: i64,
    hit_bounds: FastHashMap<usize, LtMapCollisionHitBounds>,
    ray_total_counts: Vec<u32>,
    ray_hit_counts: Vec<u32>,
    touched_indices: Vec<usize>,
    /// Split endpoint and free bitsets so Pass 2 workers read immutable `ray_ep_bits`
    /// and write private free bitsets with zero atomics or false sharing.
    ray_ep_bits: Vec<u64>,
    /// L1-hot 1-bit-per-word summary (`ray_ep_bits[wi] != 0`) skipping `ray_ep_bits` reads on ~97% of words.
    ray_ep_summary: Vec<u64>,
    ray_free_bits: Vec<u64>,
    ray_pool: Option<OccRayPool>,
    ray_jobs: Vec<RayJob>,
    observed_bits: Vec<u64>,
    measured_occupied_bits: Vec<u64>,
    known_free_bits: Vec<u64>,
    /// Bit = 1 iff the cell is already at saturated `min_log_odds` free with no hit bounds,
    /// letting Pass 3b skip stable-free words 64 voxels at a time without touching `cells`.
    stable_free_bits: Vec<u64>,
    occupied_bits: Vec<u64>,
    inflation_counts: Vec<u16>,
    inflated_bits: Vec<u64>,
    inflation_spans: Vec<InflationSpan>,
    inflation_z_down: i32,
    inflation_z_up: i32,
    collision_dirty: bool,
    ring_x: i32,
    ring_y: i32,
    ring_z: i32,
    origin_x_m: f64,
    origin_y_m: f64,
    origin_z_m: f64,
    frame_id: String,
    stamp_ns: i64,
    generation: u64,
    last_rolled_out: RollingOccupancyCellChunk,
    last_stats: LtMapRollingOccUpdateStats,
}

impl RollingOccupancyGrid {
    pub fn validate_config(config: &LtMapRollingOccConfig) -> MapResult<usize> {
        if config.size_x <= 0 || config.size_y <= 0 || config.size_z <= 0 {
            return Err(MapError::invalid_arg(
                "rolling occupancy dimensions must be positive",
            ));
        }
        let count = checked_cell_count(config)?;
        if !(config.resolution_m > 0.0) || !config.resolution_m.is_finite() {
            return Err(MapError::invalid_arg(
                "rolling occupancy resolution must be finite and positive",
            ));
        }
        if config.max_ray_range_m < 0.0 || !config.max_ray_range_m.is_finite() {
            return Err(MapError::invalid_arg(
                "rolling occupancy max ray range must be finite and non-negative",
            ));
        }
        if !(config.hit_log_odds > 0.0)
            || !(config.miss_log_odds > 0.0)
            || !config.hit_log_odds.is_finite()
            || !config.miss_log_odds.is_finite()
            || !config.min_log_odds.is_finite()
            || !config.max_log_odds.is_finite()
            || !(config.min_log_odds < 0.0)
            || !(config.max_log_odds > 0.0)
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy log-odds configuration is invalid",
            ));
        }
        if !(config.occupied_probability > 0.5) || !(config.occupied_probability < 1.0) {
            return Err(MapError::invalid_arg(
                "rolling occupancy probability thresholds are invalid",
            ));
        }
        if !config.inflation_radius_m.is_finite()
            || config.inflation_radius_m < 0.0
            || !config.inflation_z_up_m.is_finite()
            || config.inflation_z_up_m < 0.0
            || !config.inflation_z_down_m.is_finite()
            || config.inflation_z_down_m < 0.0
            || !config.ground_height_m.is_finite()
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy inflation configuration is invalid",
            ));
        }
        if !config.local_update_range_x_m.is_finite()
            || !config.local_update_range_y_m.is_finite()
            || !config.local_update_range_z_m.is_finite()
            || config.local_update_range_x_m < 0.0
            || config.local_update_range_y_m < 0.0
            || config.local_update_range_z_m < 0.0
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy local update ranges must be finite and non-negative",
            ));
        }
        let valid_margin = |margin: i32, size: i32| margin >= 0 && (margin as i64) * 2 < size as i64;
        if !valid_margin(config.roll_margin_x, config.size_x)
            || !valid_margin(config.roll_margin_y, config.size_y)
            || !valid_margin(config.roll_margin_z, config.size_z)
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy margins must leave a non-empty inner window",
            ));
        }
        if config.decay_after_ns < 0
            || !config.decay_factor.is_finite()
            || config.decay_factor < 0.0
            || config.decay_factor > 1.0
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy decay configuration is invalid",
            ));
        }
        Ok(count)
    }

    pub fn new(config: LtMapRollingOccConfig) -> MapResult<Self> {
        let count = Self::validate_config(&config)?;
        let occupied_log_odds_threshold =
            (config.occupied_probability / (1.0 - config.occupied_probability)).ln();
        let xy_cells = ((config.inflation_radius_m / config.resolution_m - 1e-9).ceil()).max(0.0)
            as i32;
        let inflation_z_up =
            ((config.inflation_z_up_m / config.resolution_m - 1e-9).ceil()).max(0.0) as i32;
        let inflation_z_down =
            ((config.inflation_z_down_m / config.resolution_m - 1e-9).ceil()).max(0.0) as i32;

        let radius_sq = config.inflation_radius_m * config.inflation_radius_m;
        let z_span = (inflation_z_down as usize) + (inflation_z_up as usize) + 1;
        let mut inflation_spans = Vec::new();
        let mut footprint_cells = 0usize;
        for y in -xy_cells..=xy_cells {
            let mut found = false;
            let mut x_min = 0;
            let mut x_max = -1;
            let dy = (y as f64) * config.resolution_m;
            let dy_sq = dy * dy;
            for x in -xy_cells..=xy_cells {
                let dx = (x as f64) * config.resolution_m;
                if dx * dx + dy_sq < radius_sq {
                    if !found {
                        x_min = x;
                        found = true;
                    }
                    x_max = x;
                }
            }
            if found {
                inflation_spans.push(InflationSpan { dy: y, x_min, x_max });
                footprint_cells += ((x_max - x_min + 1) as usize) * z_span;
            }
        }
        if footprint_cells > u16::MAX as usize {
            return Err(MapError::capacity(
                "rolling occupancy inflation footprint is too large",
            ));
        }

        let words = bit_word_count(count);
        let mut grid = Self {
            config,
            occupied_log_odds_threshold,
            cells: vec![Cell::unknown(config.min_log_odds); count],
            last_observed_ns: if config.decay_after_ns > 0 {
                vec![0i64; count]
            } else {
                Vec::new()
            },
            earliest_obs_ns: i64::MAX,
            hit_bounds: fast_map_with_capacity(256),
            ray_total_counts: vec![0u32; count],
            ray_hit_counts: vec![0u32; count],
            touched_indices: Vec::new(),
            ray_ep_bits: vec![0u64; words],
            ray_ep_summary: vec![0u64; words.div_ceil(BITS_PER_WORD)],
            ray_free_bits: vec![0u64; words],
            ray_pool: None,
            ray_jobs: Vec::new(),
            observed_bits: vec![0u64; words],
            measured_occupied_bits: vec![0u64; words],
            known_free_bits: vec![0u64; words],
            stable_free_bits: vec![0u64; words],
            occupied_bits: vec![0u64; words],
            inflation_counts: vec![0u16; count],
            inflated_bits: vec![0u64; words],
            inflation_spans,
            inflation_z_down,
            inflation_z_up,
            collision_dirty: false,
            ring_x: 0,
            ring_y: 0,
            ring_z: 0,
            origin_x_m: 0.0,
            origin_y_m: 0.0,
            origin_z_m: 0.0,
            frame_id: "map".to_string(),
            stamp_ns: 0,
            generation: 1,
            last_rolled_out: RollingOccupancyCellChunk {
                frame_id: "map".to_string(),
                resolution_m: config.resolution_m as f32,
                ..Default::default()
            },
            last_stats: LtMapRollingOccUpdateStats::default(),
        };
        grid.initialize_origin(0.0, 0.0, 0.0);
        Ok(grid)
    }

    fn initialize_origin(&mut self, center_x_m: f64, center_y_m: f64, center_z_m: f64) {
        let res = self.config.resolution_m;
        let minimum = |center: f64, size: i32| {
            ((center - 0.5 * (size as f64) * res) / res).floor() * res
        };
        self.origin_x_m = minimum(center_x_m, self.config.size_x);
        self.origin_y_m = minimum(center_y_m, self.config.size_y);
        self.origin_z_m = minimum(center_z_m, self.config.size_z);
    }

    pub fn reset(
        &mut self,
        frame_id: &str,
        center_x_m: f64,
        center_y_m: f64,
        center_z_m: f64,
        stamp_ns: i64,
    ) -> MapResult<()> {
        if frame_id.is_empty()
            || !center_x_m.is_finite()
            || !center_y_m.is_finite()
            || !center_z_m.is_finite()
            || stamp_ns < 0
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy reset arguments are invalid",
            ));
        }
        let unknown = Cell::unknown(self.config.min_log_odds);
        self.cells.fill(unknown);
        if !self.last_observed_ns.is_empty() {
            self.last_observed_ns.fill(0);
        }
        self.earliest_obs_ns = i64::MAX;
        self.hit_bounds.clear();
        self.ray_total_counts.fill(0);
        self.ray_hit_counts.fill(0);
        self.touched_indices.clear();
        self.ray_ep_bits.fill(0);
        self.ray_ep_summary.fill(0);
        self.ray_free_bits.fill(0);
        self.ray_jobs.clear();
        self.observed_bits.fill(0);
        self.measured_occupied_bits.fill(0);
        self.known_free_bits.fill(0);
        self.stable_free_bits.fill(0);
        self.occupied_bits.fill(0);
        self.inflation_counts.fill(0);
        self.inflated_bits.fill(0);
        self.collision_dirty = false;
        self.ring_x = 0;
        self.ring_y = 0;
        self.ring_z = 0;
        self.initialize_origin(center_x_m, center_y_m, center_z_m);
        self.frame_id = frame_id.to_string();
        self.stamp_ns = stamp_ns;
        self.generation += 1;
        self.last_rolled_out = RollingOccupancyCellChunk {
            frame_id: self.frame_id.clone(),
            stamp_ns: 0,
            generation: self.generation,
            resolution_m: self.config.resolution_m as f32,
            ..Default::default()
        };
        self.last_stats = LtMapRollingOccUpdateStats {
            generation: self.generation,
            ..Default::default()
        };
        Ok(())
    }

    #[inline]
    fn world_to_cell(&self, x_m: f64, y_m: f64, z_m: f64) -> Option<CellCoord> {
        if !x_m.is_finite() || !y_m.is_finite() || !z_m.is_finite() {
            return None;
        }
        let res = self.config.resolution_m;
        let max_x_m = self.origin_x_m + (self.config.size_x as f64) * res;
        let max_y_m = self.origin_y_m + (self.config.size_y as f64) * res;
        let max_z_m = self.origin_z_m + (self.config.size_z as f64) * res;
        if x_m < self.origin_x_m + MAP_BOUNDARY_EPSILON
            || y_m < self.origin_y_m + MAP_BOUNDARY_EPSILON
            || z_m < self.origin_z_m + MAP_BOUNDARY_EPSILON
            || x_m > max_x_m - MAP_BOUNDARY_EPSILON
            || y_m > max_y_m - MAP_BOUNDARY_EPSILON
            || z_m > max_z_m - MAP_BOUNDARY_EPSILON
        {
            return None;
        }
        let logical = |val: f64, origin: f64| -> i64 {
            ((val / res).floor() as i64) - ((origin / res).round() as i64)
        };
        let x = logical(x_m, self.origin_x_m);
        let y = logical(y_m, self.origin_y_m);
        let z = logical(z_m, self.origin_z_m);
        if x < 0
            || x >= self.config.size_x as i64
            || y < 0
            || y >= self.config.size_y as i64
            || z < 0
            || z >= self.config.size_z as i64
        {
            return None;
        }
        Some(CellCoord {
            x: x as i32,
            y: y as i32,
            z: z as i32,
        })
    }

    #[inline]
    fn physical_index(&self, logical: CellCoord) -> usize {
        let mut px = logical.x + self.ring_x;
        if px >= self.config.size_x {
            px -= self.config.size_x;
        }
        let mut py = logical.y + self.ring_y;
        if py >= self.config.size_y {
            py -= self.config.size_y;
        }
        let mut pz = logical.z + self.ring_z;
        if pz >= self.config.size_z {
            pz -= self.config.size_z;
        }
        ((pz as usize) * (self.config.size_y as usize) + (py as usize))
            * (self.config.size_x as usize)
            + (px as usize)
    }

    #[inline(always)]
    fn physical_to_logical(&self, physical: usize) -> CellCoord {
        let sx = self.config.size_x as usize;
        let sy = self.config.size_y as usize;
        let plane = sx * sy;
        let pz = (physical / plane) as i32;
        let rem = physical - (pz as usize) * plane;
        let py = (rem / sx) as i32;
        let px = (rem - (py as usize) * sx) as i32;
        let lx = if px >= self.ring_x {
            px - self.ring_x
        } else {
            px + self.config.size_x - self.ring_x
        };
        let ly = if py >= self.ring_y {
            py - self.ring_y
        } else {
            py + self.config.size_y - self.ring_y
        };
        let lz = if pz >= self.ring_z {
            pz - self.ring_z
        } else {
            pz + self.config.size_z - self.ring_z
        };
        CellCoord { x: lx, y: ly, z: lz }
    }

    #[inline]
    fn state_for(&self, cell: &Cell) -> u8 {
        if !cell.observed {
            return OCCUPANCY_UNKNOWN;
        }
        if cell.unresolved_hit || cell.log_odds > self.occupied_log_odds_threshold {
            return OCCUPANCY_OCCUPIED;
        }
        if cell.ray_free {
            OCCUPANCY_FREE
        } else {
            OCCUPANCY_UNKNOWN
        }
    }

    fn cleanup_touched(&mut self) {
        for &physical in &self.touched_indices {
            self.ray_total_counts[physical] = 0;
            self.ray_hit_counts[physical] = 0;
            let ep_wi = physical / BITS_PER_WORD;
            self.ray_ep_bits[ep_wi] = 0;
            self.ray_ep_summary[ep_wi >> 6] = 0;
        }
        self.touched_indices.clear();
        self.ray_jobs.clear();
    }

    pub fn update(
        &mut self,
        cloud: &CloudSlice<'_>,
        frame_id: &str,
        params: &LtMapRollingOccFrameParams,
    ) -> MapResult<LtMapRollingOccUpdateStats> {
        let incoming_frame = if frame_id.is_empty() { "map" } else { frame_id };
        if params.stamp_ns < 0
            || params.decay_stamp_ns < 0
            || !params.sensor_origin_x_m.is_finite()
            || !params.sensor_origin_y_m.is_finite()
            || !params.sensor_origin_z_m.is_finite()
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy observation metadata is invalid",
            ));
        }
        if incoming_frame != self.frame_id {
            return Err(MapError::invalid_arg(format!(
                "rolling occupancy frame mismatch: expected '{}', received '{}'",
                self.frame_id, incoming_frame
            )));
        }
        if self.config.reject_out_of_order != 0
            && params.stamp_ns > 0
            && self.stamp_ns > 0
            && params.stamp_ns < self.stamp_ns
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy rejected an out-of-order observation",
            ));
        }
        let decay_stamp_ns = if params.decay_stamp_ns > 0 {
            params.decay_stamp_ns
        } else {
            params.stamp_ns
        };

        let mut stats = LtMapRollingOccUpdateStats {
            input_points: cloud.point_count,
            ..Default::default()
        };
        self.collision_dirty = false;

        if self.config.auto_roll != 0 {
            let (chunk, rolled) = self.roll_to_center_impl(
                params.sensor_origin_x_m,
                params.sensor_origin_y_m,
                params.sensor_origin_z_m,
                params.stamp_ns,
                false,
            )?;
            stats.rolled = u8::from(rolled);
            stats.rolled_out_cells = chunk.state.len();
        }
        stats.decayed_cells = self.decay_internal(decay_stamp_ns)?;

        self.touched_indices.clear();
        let wanted = cloud.point_count.saturating_mul(8);
        if self.touched_indices.capacity() < wanted {
            self.touched_indices
                .reserve(wanted - self.touched_indices.len());
        }

        let size_x = self.config.size_x;
        let size_y = self.config.size_y;
        let size_z = self.config.size_z;
        let res = self.config.resolution_m;
        let origin_x = self.origin_x_m;
        let origin_y = self.origin_y_m;
        let origin_z = self.origin_z_m;
        let max_x_m = origin_x + (size_x as f64) * res;
        let max_y_m = origin_y + (size_y as f64) * res;
        let max_z_m = origin_z + (size_z as f64) * res;
        let min_bound_x = origin_x + MAP_BOUNDARY_EPSILON;
        let min_bound_y = origin_y + MAP_BOUNDARY_EPSILON;
        let min_bound_z = origin_z + MAP_BOUNDARY_EPSILON;
        let max_bound_x = max_x_m - MAP_BOUNDARY_EPSILON;
        let max_bound_y = max_y_m - MAP_BOUNDARY_EPSILON;
        let max_bound_z = max_z_m - MAP_BOUNDARY_EPSILON;
        let map_min_x = (origin_x / res).round() as i64;
        let map_min_y = (origin_y / res).round() as i64;
        let map_min_z = (origin_z / res).round() as i64;
        let sensor_x = params.sensor_origin_x_m;
        let sensor_y = params.sensor_origin_y_m;
        let sensor_z = params.sensor_origin_z_m;

        let world_to_cell_with_scaled = |x_m: f64, y_m: f64, z_m: f64| -> Option<(CellCoord, f64, f64, f64)> {
            if !(x_m >= min_bound_x
                && x_m <= max_bound_x
                && y_m >= min_bound_y
                && y_m <= max_bound_y
                && z_m >= min_bound_z
                && z_m <= max_bound_z)
            {
                return None;
            }
            let sx_f = x_m / res;
            let sy_f = y_m / res;
            let sz_f = z_m / res;
            let cx = sx_f.floor() as i64 - map_min_x;
            let cy = sy_f.floor() as i64 - map_min_y;
            let cz = sz_f.floor() as i64 - map_min_z;
            if cx < 0
                || cx >= size_x as i64
                || cy < 0
                || cy >= size_y as i64
                || cz < 0
                || cz >= size_z as i64
            {
                return None;
            }
            Some((
                CellCoord {
                    x: cx as i32,
                    y: cy as i32,
                    z: cz as i32,
                },
                sx_f,
                sy_f,
                sz_f,
            ))
        };

        let sensor_coord = world_to_cell_with_scaled(sensor_x, sensor_y, sensor_z).map(|v| v.0);
        let local_range_x = if self.config.local_update_range_x_m > 0.0 {
            self.config.local_update_range_x_m
        } else {
            0.5 * (size_x as f64) * res
        };
        let local_range_y = if self.config.local_update_range_y_m > 0.0 {
            self.config.local_update_range_y_m
        } else {
            0.5 * (size_y as f64) * res
        };
        let local_range_z = if self.config.local_update_range_z_m > 0.0 {
            self.config.local_update_range_z_m
        } else {
            0.5 * (size_z as f64) * res
        };

        let origins = [sensor_x, sensor_y, sensor_z];
        let minimum = [origin_x, origin_y, origin_z];
        let maximum = [max_x_m, max_y_m, max_z_m];
        let ring_x = self.ring_x;
        let ring_y = self.ring_y;
        let ring_z = self.ring_z;
        let max_steps = self.cells.len();
        self.ray_jobs.clear();
        if sensor_coord.is_some() {
            self.ray_jobs.reserve(cloud.point_count);
        }

        // Fast stride-verified slice for standard interleaved f32 clouds (zero per-point match).
        let fast_interleaved_stride: usize = if cloud.precise_xyz.is_none()
            && cloud.layout == LT_MAP_CLOUD_XYZ_F32_INTERLEAVED
            && cloud.interleaved.len() >= cloud.point_count.saturating_mul(3)
        {
            3
        } else if cloud.precise_xyz.is_none()
            && cloud.layout == LT_MAP_CLOUD_XYZI_F32_INTERLEAVED
            && cloud.interleaved.len() >= cloud.point_count.saturating_mul(4)
        {
            4
        } else {
            0
        };
        let max_r = self.config.max_ray_range_m;
        let max_r_sq = max_r * max_r;
        let mut prev_hit_ep = usize::MAX;
        let mut prev_hb = [0.0f64; 6];
        let mut prev_hb_dirty = false;

        // Pass 1: ingest endpoints, record hit bounds + ray_endpoint_bits, and queue ray jobs.
        for point in 0..cloud.point_count {
            let (mut hit_x, mut hit_y, mut hit_z) = if fast_interleaved_stride != 0 {
                let base = point * fast_interleaved_stride;
                (
                    cloud.interleaved[base] as f64,
                    cloud.interleaved[base + 1] as f64,
                    cloud.interleaved[base + 2] as f64,
                )
            } else {
                match cloud.read_f64_checked(point) {
                    Ok(p) => p,
                    Err(err) => {
                        self.cleanup_touched();
                        return Err(err);
                    }
                }
            };
            if !hit_x.is_finite() || !hit_y.is_finite() || !hit_z.is_finite() {
                stats.rejected_points += 1;
                continue;
            }
            let dx = hit_x - sensor_x;
            let dy = hit_y - sensor_y;
            let dz = hit_z - sensor_z;
            let len_sq = dx * dx + dy * dy + dz * dz;
            let in_local_range =
                dx.abs() <= local_range_x && dy.abs() <= local_range_y && dz.abs() <= local_range_z;
            if !in_local_range && len_sq <= max_r_sq {
                stats.rejected_points += 1;
                continue;
            }

            let hit_coord_opt = world_to_cell_with_scaled(hit_x, hit_y, hit_z);
            let (endpoint_coord, start_x, start_y, start_z, has_hit, hit_coord) =
                if let Some((hc, hsx, hsy, hsz)) = hit_coord_opt {
                    if len_sq > max_r_sq {
                        let scale = max_r / len_sq.sqrt();
                        hit_x = sensor_x + dx * scale;
                        hit_y = sensor_y + dy * scale;
                        hit_z = sensor_z + dz * scale;
                        let Some((ec, esx, esy, esz)) =
                            world_to_cell_with_scaled(hit_x, hit_y, hit_z)
                        else {
                            stats.rejected_points += 1;
                            continue;
                        };
                        (ec, esx, esy, esz, false, hc)
                    } else {
                        (hc, hsx, hsy, hsz, true, hc)
                    }
                } else {
                    if sensor_coord.is_none() {
                        stats.rejected_points += 1;
                        continue;
                    }
                    let direction = [dx, dy, dz];
                    let mut exit_t = f64::MAX;
                    for axis in 0..3 {
                        if direction[axis].abs() > 0.0 {
                            let max_t = (maximum[axis] - origins[axis]) / direction[axis];
                            let min_t = (minimum[axis] - origins[axis]) / direction[axis];
                            if max_t > 0.0 {
                                exit_t = exit_t.min(max_t);
                            }
                            if min_t > 0.0 {
                                exit_t = exit_t.min(min_t);
                            }
                        }
                    }
                    if !exit_t.is_finite() || exit_t == f64::MAX {
                        stats.rejected_points += 1;
                        continue;
                    }
                    let clipped_t = exit_t - 1.0e-3;
                    hit_x = sensor_x + dx * clipped_t;
                    hit_y = sensor_y + dy * clipped_t;
                    hit_z = sensor_z + dz * clipped_t;
                    let Some((mut ec, mut esx, mut esy, mut esz)) =
                        world_to_cell_with_scaled(hit_x, hit_y, hit_z)
                    else {
                        stats.rejected_points += 1;
                        continue;
                    };
                    let cdx = hit_x - sensor_x;
                    let cdy = hit_y - sensor_y;
                    let cdz = hit_z - sensor_z;
                    let clen_sq = cdx * cdx + cdy * cdy + cdz * cdz;
                    if clen_sq > max_r_sq {
                        let scale = max_r / clen_sq.sqrt();
                        hit_x = sensor_x + cdx * scale;
                        hit_y = sensor_y + cdy * scale;
                        hit_z = sensor_z + cdz * scale;
                        let Some((ec2, esx2, esy2, esz2)) =
                            world_to_cell_with_scaled(hit_x, hit_y, hit_z)
                        else {
                            stats.rejected_points += 1;
                            continue;
                        };
                        ec = ec2;
                        esx = esx2;
                        esy = esy2;
                        esz = esz2;
                    }
                    (ec, esx, esy, esz, false, ec)
                };

            stats.accepted_points += 1;
            let reached_hit = has_hit && endpoint_coord == hit_coord;
            let endpoint = self.physical_index(endpoint_coord);
            if reached_hit {
                if endpoint == prev_hit_ep {
                    if hit_x < prev_hb[0] { prev_hb[0] = hit_x; }
                    if hit_y < prev_hb[1] { prev_hb[1] = hit_y; }
                    if hit_z < prev_hb[2] { prev_hb[2] = hit_z; }
                    if hit_x > prev_hb[3] { prev_hb[3] = hit_x; }
                    if hit_y > prev_hb[4] { prev_hb[4] = hit_y; }
                    if hit_z > prev_hb[5] { prev_hb[5] = hit_z; }
                    prev_hb_dirty = true;
                } else {
                    if prev_hb_dirty {
                        if let Some(b) = self.hit_bounds.get_mut(&prev_hit_ep) {
                            if prev_hb[0] < b.min_x
                                || prev_hb[1] < b.min_y
                                || prev_hb[2] < b.min_z
                                || prev_hb[3] > b.max_x
                                || prev_hb[4] > b.max_y
                                || prev_hb[5] > b.max_z
                            {
                                b.min_x = b.min_x.min(prev_hb[0]);
                                b.min_y = b.min_y.min(prev_hb[1]);
                                b.min_z = b.min_z.min(prev_hb[2]);
                                b.max_x = b.max_x.max(prev_hb[3]);
                                b.max_y = b.max_y.max(prev_hb[4]);
                                b.max_z = b.max_z.max(prev_hb[5]);
                                self.collision_dirty = true;
                            }
                        }
                        prev_hb_dirty = false;
                    }
                    prev_hit_ep = endpoint;
                    prev_hb = [hit_x, hit_y, hit_z, hit_x, hit_y, hit_z];
                    use std::collections::hash_map::Entry;
                    match self.hit_bounds.entry(endpoint) {
                        Entry::Vacant(v) => {
                            v.insert(LtMapCollisionHitBounds {
                                cell_index: 0,
                                _pad: 0,
                                min_x: hit_x,
                                min_y: hit_y,
                                min_z: hit_z,
                                max_x: hit_x,
                                max_y: hit_y,
                                max_z: hit_z,
                            });
                            self.cells[endpoint].has_hit_bounds = true;
                            set_bit(&mut self.stable_free_bits, endpoint, false);
                            self.collision_dirty = true;
                        }
                        Entry::Occupied(mut o) => {
                            let b = o.get_mut();
                            if hit_x < b.min_x
                                || hit_y < b.min_y
                                || hit_z < b.min_z
                                || hit_x > b.max_x
                                || hit_y > b.max_y
                                || hit_z > b.max_z
                            {
                                b.min_x = b.min_x.min(hit_x);
                                b.min_y = b.min_y.min(hit_y);
                                b.min_z = b.min_z.min(hit_z);
                                b.max_x = b.max_x.max(hit_x);
                                b.max_y = b.max_y.max(hit_y);
                                b.max_z = b.max_z.max(hit_z);
                                self.collision_dirty = true;
                            }
                        }
                    }
                }
            }

            if self.ray_total_counts[endpoint] == 0 {
                self.touched_indices.push(endpoint);
            }
            self.ray_total_counts[endpoint] += 1;
            if reached_hit {
                self.ray_hit_counts[endpoint] += 1;
            }
            let ep_wi = endpoint >> 6;
            let ep_bit = 1u64 << (endpoint & 63);
            if (self.ray_ep_bits[ep_wi] & ep_bit) == 0 {
                self.ray_ep_bits[ep_wi] |= ep_bit;
                self.ray_ep_summary[ep_wi >> 6] |= 1u64 << (ep_wi & 63);
                stats.unique_rays += 1;
            }
            if let Some(sc) = sensor_coord {
                if endpoint_coord != sc {
                    self.ray_jobs.push(RayJob {
                        hit_x,
                        hit_y,
                        hit_z,
                        start_x,
                        start_y,
                        start_z,
                        endpoint: endpoint_coord,
                    });
                }
            }
        }
        if prev_hb_dirty {
            if let Some(b) = self.hit_bounds.get_mut(&prev_hit_ep) {
                if prev_hb[0] < b.min_x
                    || prev_hb[1] < b.min_y
                    || prev_hb[2] < b.min_z
                    || prev_hb[3] > b.max_x
                    || prev_hb[4] > b.max_y
                    || prev_hb[5] > b.max_z
                {
                    b.min_x = b.min_x.min(prev_hb[0]);
                    b.min_y = b.min_y.min(prev_hb[1]);
                    b.min_z = b.min_z.min(prev_hb[2]);
                    b.max_x = b.max_x.max(prev_hb[3]);
                    b.max_y = b.max_y.max(prev_hb[4]);
                    b.max_z = b.max_z.max(prev_hb[5]);
                    self.collision_dirty = true;
                }
            }
        }

        // Pass 2: exact f64 ray tracing against immutable `ray_ep_bits`. Large frames split
        // across up to half the host cores into private free bitsets + endpoint-hit lists.
        let mut traced_free_rays = false;
        if let Some(sc) = sensor_coord {
            if !self.ray_jobs.is_empty() {
                traced_free_rays = true;
                let sensor_p = self.physical_index(sc);
                let jobs = &self.ray_jobs;
                let ep_bits = self.ray_ep_bits.as_slice();
                let n_words = self.ray_free_bits.len();
                let n_threads = if jobs.len() >= 2048 {
                    let cores = std::thread::available_parallelism()
                        .map(|n| n.get())
                        .unwrap_or(1);
                    (cores / 2).clamp(1, 8).min(jobs.len() / 1024).max(1)
                } else {
                    1
                };
                if n_threads <= 1 {
                    let free_bits = self.ray_free_bits.as_mut_slice();
                    let ray_total = self.ray_total_counts.as_mut_slice();
                    let ep_summary = self.ray_ep_summary.as_slice();
                    for job in jobs {
                        let mut cur_wi = usize::MAX;
                        let mut cur_bits = 0u64;
                        Self::trace_ray_free(
                            size_x, size_y, size_z, ring_x, ring_y, ring_z, map_min_x, map_min_y,
                            map_min_z, res, max_steps, sensor_x, sensor_y, sensor_z, sc, sensor_p,
                            job.hit_x, job.hit_y, job.hit_z, job.start_x, job.start_y, job.start_z,
                            job.endpoint,
                            |physical| {
                                let wi = physical >> 6;
                                let bit = 1u64 << (physical & 63);
                                if wi != cur_wi {
                                    if cur_wi != usize::MAX {
                                        flush_ray_word_main(
                                            cur_wi, cur_bits, ep_summary, ep_bits, free_bits,
                                            ray_total,
                                        );
                                    }
                                    cur_wi = wi;
                                    cur_bits = bit;
                                } else {
                                    cur_bits |= bit;
                                }
                            },
                        );
                        if cur_wi != usize::MAX {
                            flush_ray_word_main(
                                cur_wi, cur_bits, ep_summary, ep_bits, free_bits, ray_total,
                            );
                        }
                    }
                } else {
                    let extra = n_threads - 1;
                    let pool = self.ray_pool.get_or_insert_with(|| {
                        let cores = std::thread::available_parallelism()
                            .map(|n| n.get())
                            .unwrap_or(1);
                        let max_extra = (cores / 2).clamp(1, 8).saturating_sub(1).max(1);
                        OccRayPool::new(max_extra)
                    });
                    let active_extra = extra.min(pool.num_workers);
                    let active_total = active_extra + 1;
                    let chunk_size = self.ray_jobs.len().div_ceil(active_total);
                    let taken_jobs = std::mem::take(&mut self.ray_jobs);
                    let taken_ep = std::mem::take(&mut self.ray_ep_bits);
                    let taken_ep_sum = std::mem::take(&mut self.ray_ep_summary);
                    let batch = OccRayBatch {
                        jobs: taken_jobs,
                        ep_bits: taken_ep,
                        ep_summary: taken_ep_sum,
                        chunk_size,
                        n_words,
                        size_x,
                        size_y,
                        size_z,
                        ring_x,
                        ring_y,
                        ring_z,
                        map_min_x,
                        map_min_y,
                        map_min_z,
                        res,
                        max_steps,
                        sensor_x,
                        sensor_y,
                        sensor_z,
                        sc,
                        sensor_p,
                    };
                    let (jobs_back, ep_back, ep_sum_back) = pool.run(
                        batch,
                        active_extra,
                        self.ray_free_bits.as_mut_slice(),
                        self.ray_total_counts.as_mut_slice(),
                    );
                    self.ray_jobs = jobs_back;
                    self.ray_ep_bits = ep_back;
                    self.ray_ep_summary = ep_sum_back;
                }
            }
        }
        self.ray_jobs.clear();

        let global_cell = |val: f64| -> i64 { (val / res).floor() as i64 };
        let local_min_x = map_min_x.max(global_cell(sensor_x - local_range_x));
        let local_min_y = map_min_y.max(global_cell(sensor_y - local_range_y));
        let local_min_z = map_min_z.max(global_cell(sensor_z - local_range_z));
        let local_max_x =
            (map_min_x + size_x as i64 - 1).min(global_cell(sensor_x + local_range_x));
        let local_max_y =
            (map_min_y + size_y as i64 - 1).min(global_cell(sensor_y + local_range_y));
        let local_max_z =
            (map_min_z + size_z as i64 - 1).min(global_cell(sensor_z + local_range_z));
        let full_window_local = local_min_x == map_min_x
            && local_max_x == map_min_x + size_x as i64 - 1
            && local_min_y == map_min_y
            && local_max_y == map_min_y + size_y as i64 - 1
            && local_min_z == map_min_z
            && local_max_z == map_min_z + size_z as i64 - 1;
        let track_decay = !self.last_observed_ns.is_empty();
        let min_lo = self.config.min_log_odds;
        let max_lo = self.config.max_log_odds;
        let hit_lo = self.config.hit_log_odds;
        let miss_lo = self.config.miss_log_odds;
        let mut wrote_decay_ts = false;

        // Pass 3a: resolve all endpoints (exact majority vote hits >= total - hits).
        let touched = std::mem::take(&mut self.touched_indices);
        for &physical in &touched {
            let hits = self.ray_hit_counts[physical];
            let total = self.ray_total_counts[physical];
            let hit = hits >= total - hits;
            let (was_stable_occ, was_occ_at_min, was_stable_free, cur_lo) = {
                let cell = &mut self.cells[physical];
                let stable_occ =
                    cell.observed && cell.unresolved_hit && !cell.ray_free && cell.log_odds == max_lo;
                let occ_at_min =
                    cell.observed && cell.unresolved_hit && !cell.ray_free && cell.log_odds == min_lo;
                let stable_free = cell.observed
                    && !cell.unresolved_hit
                    && cell.ray_free
                    && !cell.has_hit_bounds
                    && cell.log_odds == min_lo;
                cell.unresolved_hit = hits > 0;
                cell.ray_free = hits == 0;
                cell.observed = true;
                (stable_occ, occ_at_min, stable_free, cell.log_odds)
            };
            let update = if hit { hit_lo } else { -miss_lo };
            if update >= 0.0 && cur_lo >= max_lo {
                if track_decay {
                    self.last_observed_ns[physical] = decay_stamp_ns;
                    wrote_decay_ts = true;
                }
                if !(hits > 0
                    && was_stable_occ
                    && bit_set(&self.occupied_bits, physical)
                    && bit_set(&self.measured_occupied_bits, physical)
                    && !bit_set(&self.known_free_bits, physical))
                {
                    if let Err(err) = self.refresh_membership(physical) {
                        self.touched_indices = touched;
                        self.cleanup_touched();
                        if traced_free_rays {
                            self.ray_free_bits.fill(0);
                        }
                        return Err(err);
                    }
                }
                self.ray_total_counts[physical] = 0;
                self.ray_hit_counts[physical] = 0;
                let ep_wi = physical / BITS_PER_WORD;
                self.ray_ep_bits[ep_wi] = 0;
                self.ray_ep_summary[ep_wi >> 6] = 0;
                continue;
            }
            if update <= 0.0 && cur_lo <= min_lo {
                self.cells[physical].log_odds = min_lo;
                if track_decay {
                    self.last_observed_ns[physical] = decay_stamp_ns;
                    wrote_decay_ts = true;
                }
                let unchanged_free = hits == 0
                    && was_stable_free
                    && bit_set(&self.known_free_bits, physical)
                    && !bit_set(&self.occupied_bits, physical);
                let unchanged_occ = hits > 0
                    && was_occ_at_min
                    && bit_set(&self.occupied_bits, physical)
                    && bit_set(&self.measured_occupied_bits, physical)
                    && !bit_set(&self.known_free_bits, physical)
                    && !bit_set(&self.stable_free_bits, physical);
                if !(unchanged_free || unchanged_occ) {
                    if let Err(err) = self.refresh_membership(physical) {
                        self.touched_indices = touched;
                        self.cleanup_touched();
                        if traced_free_rays {
                            self.ray_free_bits.fill(0);
                        }
                        return Err(err);
                    }
                }
                self.ray_total_counts[physical] = 0;
                self.ray_hit_counts[physical] = 0;
                let ep_wi = physical / BITS_PER_WORD;
                self.ray_ep_bits[ep_wi] = 0;
                self.ray_ep_summary[ep_wi >> 6] = 0;
                stats.free_updates += 1;
                continue;
            }

            if !full_window_local {
                let logical = self.physical_to_logical(physical);
                let gx = map_min_x + logical.x as i64;
                let gy = map_min_y + logical.y as i64;
                let gz = map_min_z + logical.z as i64;
                let in_local = gx >= local_min_x
                    && gx <= local_max_x
                    && gy >= local_min_y
                    && gy <= local_max_y
                    && gz >= local_min_z
                    && gz <= local_max_z;
                if !in_local {
                    self.cells[physical].log_odds = min_lo;
                    if let Err(err) = self.refresh_membership(physical) {
                        self.touched_indices = touched;
                        self.cleanup_touched();
                        if traced_free_rays {
                            self.ray_free_bits.fill(0);
                        }
                        return Err(err);
                    }
                }
            }

            {
                let cell = &mut self.cells[physical];
                cell.log_odds = (cell.log_odds + update).clamp(min_lo, max_lo);
                if hit {
                    cell.hits = cell.hits.saturating_add(1);
                    stats.hit_updates += 1;
                } else {
                    cell.misses = cell.misses.saturating_add(1);
                    stats.free_updates += 1;
                }
            }
            if track_decay {
                self.last_observed_ns[physical] = decay_stamp_ns;
                wrote_decay_ts = true;
            }
            if let Err(err) = self.refresh_membership(physical) {
                self.touched_indices = touched;
                self.cleanup_touched();
                if traced_free_rays {
                    self.ray_free_bits.fill(0);
                }
                return Err(err);
            }
            self.ray_total_counts[physical] = 0;
            self.ray_hit_counts[physical] = 0;
            let ep_wi = physical / BITS_PER_WORD;
            self.ray_ep_bits[ep_wi] = 0;
            self.ray_ep_summary[ep_wi >> 6] = 0;
        }
        self.touched_indices = touched;
        self.touched_indices.clear();

        // Pass 3b: strictly ascending sequential sweep over pure ray-free cells (`hits == 0`).
        // Always skips already-stable-free cells 64 voxels at a time via `stable_free_bits`
        // without touching the 24+ MB `cells` array (stamping `last_observed_ns` only if decay is on).
        if traced_free_rays {
            let n_words = self.ray_free_bits.len();
            for wi in 0..n_words {
                let mut w = self.ray_free_bits[wi];
                if w == 0 {
                    continue;
                }
                self.ray_free_bits[wi] = 0;
                let base = wi << 6;
                let stable_hits = w & self.stable_free_bits[wi];
                if stable_hits != 0 {
                    stats.free_updates += stable_hits.count_ones() as usize;
                    if track_decay {
                        let mut sh = stable_hits;
                        while sh != 0 {
                            self.last_observed_ns[base + sh.trailing_zeros() as usize] =
                                decay_stamp_ns;
                            sh &= sh - 1;
                        }
                        wrote_decay_ts = true;
                    }
                    w &= !stable_hits;
                    if w == 0 {
                        continue;
                    }
                }
                while w != 0 {
                    let tz = w.trailing_zeros() as usize;
                    w &= w - 1;
                    let physical = base + tz;
                    let (was_stable_free, cur_lo) = {
                        let cell = &mut self.cells[physical];
                        let stable_free = cell.observed
                            && !cell.unresolved_hit
                            && cell.ray_free
                            && !cell.has_hit_bounds
                            && cell.log_odds == min_lo;
                        cell.unresolved_hit = false;
                        cell.ray_free = true;
                        cell.observed = true;
                        (stable_free, cell.log_odds)
                    };
                    if cur_lo <= min_lo {
                        self.cells[physical].log_odds = min_lo;
                        if track_decay {
                            self.last_observed_ns[physical] = decay_stamp_ns;
                            wrote_decay_ts = true;
                        }
                        if !(was_stable_free
                            && bit_set(&self.known_free_bits, physical)
                            && !bit_set(&self.occupied_bits, physical))
                        {
                            if let Err(err) = self.refresh_membership(physical) {
                                self.ray_free_bits[wi + 1..].fill(0);
                                return Err(err);
                            }
                        }
                        stats.free_updates += 1;
                        continue;
                    }

                    if !full_window_local {
                        let logical = self.physical_to_logical(physical);
                        let gx = map_min_x + logical.x as i64;
                        let gy = map_min_y + logical.y as i64;
                        let gz = map_min_z + logical.z as i64;
                        let in_local = gx >= local_min_x
                            && gx <= local_max_x
                            && gy >= local_min_y
                            && gy <= local_max_y
                            && gz >= local_min_z
                            && gz <= local_max_z;
                        if !in_local {
                            self.cells[physical].log_odds = min_lo;
                            if let Err(err) = self.refresh_membership(physical) {
                                self.ray_free_bits[wi + 1..].fill(0);
                                return Err(err);
                            }
                        }
                    }

                    {
                        let cell = &mut self.cells[physical];
                        cell.log_odds = (cell.log_odds - miss_lo).clamp(min_lo, max_lo);
                        cell.misses = cell.misses.saturating_add(1);
                        stats.free_updates += 1;
                    }
                    if track_decay {
                        self.last_observed_ns[physical] = decay_stamp_ns;
                        wrote_decay_ts = true;
                    }
                    if let Err(err) = self.refresh_membership(physical) {
                        self.ray_free_bits[wi + 1..].fill(0);
                        return Err(err);
                    }
                }
            }
        }
        if wrote_decay_ts && decay_stamp_ns > 0 && decay_stamp_ns < self.earliest_obs_ns {
            self.earliest_obs_ns = decay_stamp_ns;
        }

        if stats.rolled != 0 || self.collision_dirty {
            self.generation += 1;
        }
        self.collision_dirty = false;
        self.stamp_ns = self.stamp_ns.max(params.stamp_ns);
        stats.generation = self.generation;
        self.last_stats = stats;
        Ok(stats)
    }
}
