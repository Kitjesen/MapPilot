//! Pure-Rust `LiveMapEngine` driving `lingtu_map_core_rs` spatial layers directly
//! (zero C++ FFI):
//! - `VoxelLayer`           -> `rt/maps/voxel_cloud`
//! - `RollingOccupancyGrid` -> `rt/maps/local_collision`, `rt/maps/occupancy`, `rt/maps/elevation`
//! - `PersistentBlockGrid`  -> `rt/maps/accumulated_cloud`
//! - `grids::compute_esdf_2d` -> `rt/maps/esdf`
//! - Coherent `MapScene`    -> `rt/maps/scene`

use lingtu_map_core_rs::block_grid::{
    LtMapBlockGridConfig, LtMapBlockGridRoi, PersistentBlockGrid,
};
use lingtu_map_core_rs::common::{CloudSlice, LT_MAP_CLOUD_XYZ_F32_SOA};
use lingtu_map_core_rs::grids::compute_esdf_2d;
use lingtu_map_core_rs::rolling_occupancy::{
    LtMapRollingOccConfig, LtMapRollingOccFrameParams, RollingOccupancyGrid,
};
use lingtu_map_core_rs::terrain_semantics::{
    decode_observation, decode_reset, encode_snapshot, TerrainSemanticsGrid, DEFAULT_RESOLUTION_M,
};
use lingtu_map_core_rs::voxel::{
    LtMapVoxelConfig, LtMapVoxelFrameParams, LtMapVoxelSnapshotRequest, VoxelLayer,
};
use lingtu_zenoh_bus::generated::messages as msg;

const POINT_FIELD_FLOAT32: u8 = 7;
const COLLISION_TERRAIN_RADIUS_M: f64 = 12.0;

#[derive(Clone, Debug)]
pub struct LiveEngineConfig {
    pub voxel_size_m: f32,
    pub max_voxels: usize,
    pub voxel_snapshot_radius_m: f32,
    pub max_voxel_snapshot_points: usize,
    pub occ_resolution_m: f64,
    pub occ_size_x: i32,
    pub occ_size_y: i32,
    pub occ_size_z: i32,
    pub occ_max_ray_range_m: f64,
    pub occ_inflation_radius_m: f64,
    pub occ_inflation_z_up_m: f64,
    pub occ_inflation_z_down_m: f64,
    pub occ_p_hit: f64,
    pub occ_p_miss: f64,
    pub occ_p_min: f64,
    pub occ_p_max: f64,
    pub occ_p_occ: f64,
    pub occ_decay_after_s: f64,
    pub max_accumulated_cells: u64,
    pub max_accumulated_blocks: u64,
    pub accumulated_snapshot_radius_m: f32,
    pub max_accumulated_snapshot_cells: usize,
}

impl Default for LiveEngineConfig {
    fn default() -> Self {
        Self {
            voxel_size_m: 0.10,
            max_voxels: 500_000,
            voxel_snapshot_radius_m: 15.0,
            max_voxel_snapshot_points: 120_000,
            occ_resolution_m: 0.15,
            occ_size_x: 128,
            occ_size_y: 128,
            occ_size_z: 32,
            occ_max_ray_range_m: 12.0,
            occ_inflation_radius_m: 0.30,
            occ_inflation_z_up_m: 0.35,
            occ_inflation_z_down_m: 0.15,
            occ_p_hit: 0.70,
            occ_p_miss: 0.40,
            occ_p_min: 0.12,
            occ_p_max: 0.97,
            occ_p_occ: 0.65,
            occ_decay_after_s: 0.0,
            max_accumulated_cells: 600_000,
            max_accumulated_blocks: 37_500,
            accumulated_snapshot_radius_m: 30.0,
            max_accumulated_snapshot_cells: 200_000,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct LiveEngineStats {
    pub live: bool,
    pub reset_epoch: u64,
    pub observation_sequence: u64,
    pub generation: u64,
    pub accepted_observations: u64,
    pub processed_observations: u64,
    pub epoch_resets: u64,
    pub last_reset_was_loop_closure: bool,
    pub live_points: u64,
    pub voxel_cells: u64,
    pub accumulated_cells: u64,
    pub capacity_rejections: u64,
    pub last_capacity_rejections: u64,
    pub capacity_limited: bool,
    pub pose_quality: f32,
    pub pose_state: String,
    pub pose_reason: String,
    pub last_error: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LiveIngestMask {
    pub decode_points: bool,
    pub voxel: bool,
    pub occupancy: bool,
    pub accumulated: bool,
}

impl LiveIngestMask {
    pub const ALL: Self = Self {
        decode_points: true,
        voxel: true,
        occupancy: true,
        accumulated: true,
    };

    #[inline]
    pub fn needs_points(self) -> bool {
        self.decode_points || self.voxel || self.occupancy || self.accumulated
    }
}

pub struct LiveMapEngine {
    cfg: LiveEngineConfig,
    occ_cfg: LtMapRollingOccConfig,
    voxel: VoxelLayer,
    // Lazily allocated on the first scan with `mask.occupancy` so idle `mapd` boots
    // without allocating the multi-million-cell (~76 MB) rolling 3D grid.
    occupancy: Option<RollingOccupancyGrid>,
    accumulated: PersistentBlockGrid,
    terrain_live: TerrainSemanticsGrid,
    terrain_persistent: TerrainSemanticsGrid,
    last_terrain_prune_xy: [f64; 2],
    last_terrain_stamp_ns: i64,
    stats: LiveEngineStats,
    frame_id: String,
    last_stamp_ns: i64,
    last_sensor_origin: [f64; 3],
    last_pose: msg::Pose,
    last_x: Vec<f32>,
    last_y: Vec<f32>,
    last_z: Vec<f32>,
    scratch_hits: Vec<f32>,
}

impl LiveMapEngine {
    pub fn new(cfg: LiveEngineConfig) -> Result<Self, String> {
        let voxel = VoxelLayer::new(LtMapVoxelConfig {
            voxel_size_m: cfg.voxel_size_m,
            max_range_m: 0.0,
            min_z_m: -10_000.0,
            max_z_m: 10_000.0,
            decay_rate: 0.0,
            prune_below_count: 0.0,
            max_voxels: cfg.max_voxels,
            column_carving: 0,
            _pad: [0; 7],
        })
        .map_err(|e| e.message)?;

        if cfg.occ_size_x < 4 || cfg.occ_size_y < 4 || cfg.occ_size_z < 4 {
            return Err("rolling occupancy grid dimensions must be >= 4".into());
        }
        if !cfg.occ_resolution_m.is_finite() || cfg.occ_resolution_m <= 0.0 {
            return Err("rolling occupancy resolution must be finite and positive".into());
        }
        if !cfg.occ_max_ray_range_m.is_finite() || cfg.occ_max_ray_range_m <= 0.0 {
            return Err("rolling occupancy max ray range must be finite and positive".into());
        }

        let p_hit = cfg.occ_p_hit.clamp(0.51, 0.99);
        let p_miss = cfg.occ_p_miss.clamp(0.01, 0.49);
        let p_min = cfg.occ_p_min.clamp(0.01, 0.49);
        let p_max = cfg.occ_p_max.clamp(0.51, 0.999);
        let p_occ = cfg.occ_p_occ.clamp(0.05, 0.99);
        let decay_after_ns = if cfg.occ_decay_after_s.is_finite() && cfg.occ_decay_after_s > 0.0 {
            (cfg.occ_decay_after_s * 1e9) as i64
        } else {
            0
        };
        let log_odds = |p: f64| (p / (1.0 - p)).ln();
        let roll_margin = |size: i32| ((size / 4).max(1)).min((size - 1) / 2);

        let occ_cfg = LtMapRollingOccConfig {
            size_x: cfg.occ_size_x,
            size_y: cfg.occ_size_y,
            size_z: cfg.occ_size_z,
            roll_margin_x: roll_margin(cfg.occ_size_x),
            roll_margin_y: roll_margin(cfg.occ_size_y),
            roll_margin_z: roll_margin(cfg.occ_size_z),
            resolution_m: cfg.occ_resolution_m,
            max_ray_range_m: cfg.occ_max_ray_range_m,
            hit_log_odds: log_odds(p_hit),
            miss_log_odds: -log_odds(p_miss),
            min_log_odds: log_odds(p_min),
            max_log_odds: log_odds(p_max),
            occupied_probability: p_occ,
            inflation_radius_m: cfg.occ_inflation_radius_m,
            inflation_z_up_m: cfg.occ_inflation_z_up_m,
            inflation_z_down_m: cfg.occ_inflation_z_down_m,
            ground_height_m: 0.0,
            local_update_range_x_m: 0.5 * (cfg.occ_size_x as f64) * cfg.occ_resolution_m,
            local_update_range_y_m: 0.5 * (cfg.occ_size_y as f64) * cfg.occ_resolution_m,
            local_update_range_z_m: 0.5 * (cfg.occ_size_z as f64) * cfg.occ_resolution_m,
            decay_after_ns,
            decay_factor: if decay_after_ns > 0 { 0.9 } else { 1.0 },
            auto_roll: 1,
            reject_out_of_order: 0,
            _pad: [0; 6],
        };

        let max_blocks = if cfg.max_accumulated_blocks > 0 {
            cfg.max_accumulated_blocks
        } else {
            (cfg.max_accumulated_cells / 16).max(256)
        };
        let accumulated = PersistentBlockGrid::new(LtMapBlockGridConfig {
            cell_size_m: cfg.voxel_size_m.max(0.10),
            block_size: 16,
            hit_log_odds: 0.85,
            miss_log_odds: 0.40,
            min_log_odds: -2.0,
            max_log_odds: 3.5,
            occupied_threshold: 0.55,
            prune_abs_log_odds_below: 0.05,
            max_runtime_cells: cfg.max_accumulated_cells,
            max_runtime_blocks: max_blocks,
            max_persisted_cells: cfg.max_accumulated_cells,
        })
        .map_err(|e| e.message)?;

        Ok(Self {
            cfg,
            occ_cfg,
            voxel,
            occupancy: None,
            accumulated,
            terrain_live: TerrainSemanticsGrid::new(DEFAULT_RESOLUTION_M, 0.35, 250_000),
            terrain_persistent: TerrainSemanticsGrid::new(DEFAULT_RESOLUTION_M, 0.35, 1_500_000),
            last_terrain_prune_xy: [0.0, 0.0],
            last_terrain_stamp_ns: 0,
            stats: LiveEngineStats::default(),
            frame_id: "map".into(),
            last_stamp_ns: 0,
            last_sensor_origin: [0.0, 0.0, 0.0],
            last_pose: msg::Pose::default(),
            last_x: Vec::new(),
            last_y: Vec::new(),
            last_z: Vec::new(),
            scratch_hits: Vec::new(),
        })
    }

    pub fn stats(&self) -> &LiveEngineStats {
        &self.stats
    }

    pub fn is_occupancy_allocated(&self) -> bool {
        self.occupancy.is_some()
    }

    pub fn ingest_observation(&mut self, obs: &msg::MapObservation) {
        self.ingest_observation_masked(obs, LiveIngestMask::ALL);
    }

    /// Ingest a SLAM observation while updating only spatial layers that have
    /// active subscribers (`LiveIngestMask`). Avoids running redundant 3D raycasts
    /// when downstream consumers (e.g. `navd` / `traversability`) maintain their own grids.
    pub fn ingest_observation_masked(&mut self, obs: &msg::MapObservation, mask: LiveIngestMask) {
        self.stats.accepted_observations += 1;
        if !(obs.sensor_origin.x.is_finite()
            && obs.sensor_origin.y.is_finite()
            && obs.sensor_origin.z.is_finite()
            && obs.map_sensor.translation.x.is_finite()
            && obs.map_sensor.translation.y.is_finite()
            && obs.map_sensor.translation.z.is_finite()
            && obs.map_sensor.rotation.x.is_finite()
            && obs.map_sensor.rotation.y.is_finite()
            && obs.map_sensor.rotation.z.is_finite()
            && obs.map_sensor.rotation.w.is_finite())
        {
            self.stats.last_error =
                "observation pose or sensor_origin contains non-finite values".to_owned();
            return;
        }
        let frame = if obs.header.frame_id.is_empty() {
            "map"
        } else {
            obs.header.frame_id.as_str()
        };
        let stamp_ns = (obs.header.stamp.sec as i64)
            .saturating_mul(1_000_000_000)
            .saturating_add(obs.header.stamp.nanosec as i64);

        // Reset transient spatial layers when SLAM starts a new reset epoch.
        // Online loop closures tag `pose_reason == "online_loop_closure"` so transient live
        // grids refresh without wiping persistent terrain semantics or SaveMap capture assets.
        if self.stats.live && obs.reset_epoch != self.stats.reset_epoch {
            let is_loop_closure = obs.pose_reason == "online_loop_closure";
            self.voxel.reset();
            if let Some(ref mut occ) = self.occupancy {
                let _ = occ.reset(
                    frame,
                    obs.sensor_origin.x,
                    obs.sensor_origin.y,
                    obs.sensor_origin.z,
                    stamp_ns.max(0),
                );
            }
            self.accumulated.reset();
            self.terrain_live.clear();
            if !is_loop_closure {
                self.terrain_persistent.clear();
            }
            self.stats.last_reset_was_loop_closure = is_loop_closure;
            self.stats.epoch_resets += 1;
            self.stats.capacity_limited = false;
        }

        self.stats.last_capacity_rejections = 0;

        self.frame_id = frame.to_owned();
        self.last_stamp_ns = stamp_ns.max(0);
        self.last_sensor_origin = [
            obs.sensor_origin.x,
            obs.sensor_origin.y,
            obs.sensor_origin.z,
        ];
        self.last_pose = msg::Pose {
            position: msg::Point {
                x: obs.map_sensor.translation.x,
                y: obs.map_sensor.translation.y,
                z: obs.map_sensor.translation.z,
            },
            orientation: obs.map_sensor.rotation.clone(),
        };

        let point_count: usize;
        if mask.needs_points() {
            let scan_in_map_frame = !obs.scan.header.frame_id.is_empty()
                && obs.scan.header.frame_id == frame;
            if let Err(err) = decode_transformed_xyz_soa(
                &obs.scan,
                if scan_in_map_frame {
                    None
                } else {
                    Some(&obs.map_sensor)
                },
                &mut self.last_x,
                &mut self.last_y,
                &mut self.last_z,
            ) {
                self.stats.last_error = err;
                return;
            }
            point_count = self.last_x.len();

            let slice = CloudSlice {
                point_count,
                layout: LT_MAP_CLOUD_XYZ_F32_SOA,
                interleaved: &[],
                x: &self.last_x,
                y: &self.last_y,
                z: &self.last_z,
                precise_xyz: None,
            };

            if mask.voxel {
                let vox_params = LtMapVoxelFrameParams {
                    stamp_ns: self.last_stamp_ns,
                    sensor_origin_x_m: self.last_sensor_origin[0],
                    sensor_origin_y_m: self.last_sensor_origin[1],
                    sensor_origin_z_m: self.last_sensor_origin[2],
                    column_carving_min_z_m: -0.7,
                    column_carving_max_z_m: 1.8,
                    column_carving_z_range_enabled: 0,
                    _pad: [0; 7],
                };
                // Keep live preview voxels in a rolling window around the robot so outdoor
                // loops beyond 40 m never saturate max_voxels and blank out the preview.
                let vox_window = LtMapVoxelSnapshotRequest {
                    center_x_m: self.last_sensor_origin[0] as f32,
                    center_y_m: self.last_sensor_origin[1] as f32,
                    radius_m: (self.cfg.voxel_snapshot_radius_m + 5.0).max(40.0),
                    min_z_m: -10_000.0,
                    max_z_m: 10_000.0,
                    _pad: 0,
                    max_points: 0,
                };
                match self.voxel.update(&slice, frame, &vox_params, Some(&vox_window)) {
                    Ok(vstats) => self.stats.voxel_cells = vstats.total_voxels as u64,
                    Err(e) => self.stats.last_error = e.message,
                }
            }

            if mask.occupancy {
                let occ_params = LtMapRollingOccFrameParams {
                    stamp_ns: self.last_stamp_ns,
                    decay_stamp_ns: self.last_stamp_ns,
                    sensor_origin_x_m: self.last_sensor_origin[0],
                    sensor_origin_y_m: self.last_sensor_origin[1],
                    sensor_origin_z_m: self.last_sensor_origin[2],
                };
                match ensure_occupancy_grid(&mut self.occupancy, self.occ_cfg) {
                    Ok(occ) => {
                        if let Err(e) = occ.update(&slice, frame, &occ_params) {
                            self.stats.last_error = e.message;
                        } else if mask.voxel && self.voxel.voxel_count() > 0 {
                            // Prune departed dynamic ghosts from the live preview voxel cloud
                            // using 3D ray-cleared free cells without touching SLAM keyframes.
                            if self.voxel.clear_observed_free(occ).is_ok() {
                                self.stats.voxel_cells = self.voxel.voxel_count() as u64;
                            }
                        }
                    }
                    Err(e) => self.stats.last_error = e,
                }
            }

            // Feed accumulated persistent block grid with sparse ray updates.
            if mask.accumulated && point_count > 0 {
                self.scratch_hits.clear();
                self.scratch_hits.reserve(point_count * 3);
                for i in 0..point_count {
                    self.scratch_hits.push(self.last_x[i]);
                    self.scratch_hits.push(self.last_y[i]);
                    self.scratch_hits.push(self.last_z[i]);
                }
                self.accumulated.set_frame(frame);
                self.accumulated.set_stamp_ns(self.last_stamp_ns);
                let origin = [
                    self.last_sensor_origin[0] as f32,
                    self.last_sensor_origin[1] as f32,
                    self.last_sensor_origin[2] as f32,
                ];
                match self.accumulated.insert_rays(
                    None,
                    Some(origin),
                    &self.scratch_hits,
                    point_count,
                    self.cfg.occ_max_ray_range_m as f32,
                ) {
                    Ok(bstats) => {
                        let rejected = bstats.capacity_rejections as u64;
                        self.stats.last_capacity_rejections = rejected;
                        if rejected > 0 {
                            self.stats.capacity_rejections =
                                self.stats.capacity_rejections.saturating_add(rejected);
                            self.stats.capacity_limited = true;
                        }
                    }
                    Err(e) => self.stats.last_error = e.message,
                }
                self.stats.accumulated_cells = self.accumulated.cell_count() as u64;
            }
        } else {
            self.last_x.clear();
            self.last_y.clear();
            self.last_z.clear();
            point_count = (obs.scan.width as usize).saturating_mul(obs.scan.height.max(1) as usize);
        }

        self.stats.live = true;
        self.stats.reset_epoch = obs.reset_epoch;
        self.stats.observation_sequence = obs.observation_sequence;
        self.stats.generation += 1;
        self.stats.processed_observations += 1;
        self.stats.live_points = point_count as u64;
        self.stats.pose_quality = obs.pose_confidence.min(obs.localization_quality);
        self.stats.pose_state = obs.pose_state.clone();
        self.stats.pose_reason = obs.pose_reason.clone();
    }

    pub fn ingest_terrain_observation(&mut self, bytes: &[u8]) -> Result<usize, String> {
        if let Some(stamp_ns) = decode_reset(bytes) {
            self.terrain_live.clear();
            if stamp_ns > self.last_terrain_stamp_ns {
                self.last_terrain_stamp_ns = stamp_ns;
            }
            return Ok(0);
        }
        let (stamp_ns, voxel_size_m, samples) = decode_observation(bytes)?;
        if self.terrain_live.is_empty() && (voxel_size_m - self.terrain_live.resolution_m()).abs() > 1e-4 {
            self.terrain_live = TerrainSemanticsGrid::new(voxel_size_m, 0.35, 250_000);
        }
        if self.terrain_persistent.is_empty()
            && (voxel_size_m - self.terrain_persistent.resolution_m()).abs() > 1e-4
        {
            self.terrain_persistent = TerrainSemanticsGrid::new(voxel_size_m, 0.35, 1_500_000);
        }
        let n = self.terrain_live.ingest_samples(&samples);
        self.terrain_persistent.ingest_samples(&samples);
        if stamp_ns > self.last_terrain_stamp_ns {
            self.last_terrain_stamp_ns = stamp_ns;
        }
        let center = if self.stats.live {
            self.last_sensor_origin
        } else if let Some(first) = samples.first() {
            [first.x as f64, first.y as f64, first.z as f64]
        } else {
            self.last_sensor_origin
        };
        let moved_m = (center[0] - self.last_terrain_prune_xy[0])
            .hypot(center[1] - self.last_terrain_prune_xy[1]);
        if moved_m > 1.5 {
            self.terrain_live.prune_outside_radius(center, 12.0);
            self.last_terrain_prune_xy = [center[0], center[1]];
        }
        Ok(n)
    }

    pub fn terrain_live_generation(&self) -> u64 {
        self.terrain_live.generation()
    }

    pub fn decay_terrain_live(&mut self, factor: f32, min_keep: u8) -> usize {
        self.terrain_live.decay_observed(factor, min_keep)
    }

    pub fn terrain_live_len(&self) -> usize {
        self.terrain_live.len()
    }

    pub fn terrain_persistent_len(&self) -> usize {
        self.terrain_persistent.len()
    }

    pub fn encode_terrain_live_snapshot(&self) -> Vec<u8> {
        encode_snapshot(
            &self.terrain_live,
            self.terrain_live.generation(),
            self.last_terrain_stamp_ns.max(self.last_stamp_ns),
        )
    }

    pub fn snapshot_terrain_persistent(&self) -> Option<TerrainSemanticsGrid> {
        if self.terrain_persistent.is_empty() {
            None
        } else {
            Some(self.terrain_persistent.clone())
        }
    }

    fn header(&self) -> msg::Header {
        let secs = (self.last_stamp_ns / 1_000_000_000) as i32;
        let nanos = (self.last_stamp_ns % 1_000_000_000).max(0) as u32;
        msg::Header {
            stamp: msg::Time {
                sec: secs,
                nanosec: nanos,
            },
            frame_id: self.frame_id.clone(),
        }
    }

    pub fn build_live_cloud(&self) -> msg::MapCloudLayer {
        build_xyz_cloud_layer(
            "live",
            self.header(),
            self.stats.reset_epoch,
            self.stats.observation_sequence,
            self.stats.generation,
            self.stats.live,
            &self.last_x,
            &self.last_y,
            &self.last_z,
        )
    }

    pub fn build_voxel_cloud(&self) -> msg::MapCloudLayer {
        let req = LtMapVoxelSnapshotRequest {
            center_x_m: self.last_sensor_origin[0] as f32,
            center_y_m: self.last_sensor_origin[1] as f32,
            radius_m: self.cfg.voxel_snapshot_radius_m,
            min_z_m: self.last_sensor_origin[2] as f32 - 3.0,
            max_z_m: self.last_sensor_origin[2] as f32 + 5.0,
            _pad: 0,
            max_points: self.cfg.max_voxel_snapshot_points,
        };
        let snap = self
            .voxel
            .snapshot_cloud_roi(&req)
            .unwrap_or_else(|_| self.voxel.snapshot_cloud_all());
        build_xyz_cloud_layer(
            "voxel",
            self.header(),
            self.stats.reset_epoch,
            self.stats.observation_sequence,
            self.stats.generation,
            self.stats.live,
            &snap.x,
            &snap.y,
            &snap.z,
        )
    }

    pub fn build_local_collision(&self) -> msg::MapCollisionLayer {
        let Some(ref occupancy) = self.occupancy else {
            return msg::MapCollisionLayer {
                header: self.header(),
                reset_epoch: self.stats.reset_epoch,
                observation_sequence: self.stats.observation_sequence,
                generation: 0,
                live: self.stats.live,
                resolution: self.cfg.occ_resolution_m,
                size_x: 0,
                size_y: 0,
                size_z: 0,
                aabb_min: msg::Point {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                aabb_max: msg::Point {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                },
                complete: false,
                inflated_occupied_bits: Vec::new(),
                measured_occupied_bits: Vec::new(),
                known_free_bits: Vec::new(),
                hit_bounds: Vec::new(),
            };
        };
        let snap = occupancy.inflated_snapshot_within_xy(
            self.last_pose.position.x,
            self.last_pose.position.y,
            COLLISION_TERRAIN_RADIUS_M,
        );
        let max_x = snap.origin_x_m + (snap.size_x as f64) * snap.resolution_m;
        let max_y = snap.origin_y_m + (snap.size_y as f64) * snap.resolution_m;
        let max_z = snap.origin_z_m + (snap.size_z as f64) * snap.resolution_m;
        let hit_bounds = snap
            .hit_bounds
            .into_iter()
            .map(|hb| msg::MapCollisionHitBounds {
                cell_index: hb.cell_index,
                minimum: msg::Point {
                    x: hb.min_x,
                    y: hb.min_y,
                    z: hb.min_z,
                },
                maximum: msg::Point {
                    x: hb.max_x,
                    y: hb.max_y,
                    z: hb.max_z,
                },
            })
            .collect();
        msg::MapCollisionLayer {
            header: self.header(),
            reset_epoch: self.stats.reset_epoch,
            observation_sequence: self.stats.observation_sequence,
            generation: snap.generation,
            live: self.stats.live,
            resolution: snap.resolution_m,
            size_x: snap.size_x.max(0) as u32,
            size_y: snap.size_y.max(0) as u32,
            size_z: snap.size_z.max(0) as u32,
            aabb_min: msg::Point {
                x: snap.origin_x_m,
                y: snap.origin_y_m,
                z: snap.origin_z_m,
            },
            aabb_max: msg::Point {
                x: max_x,
                y: max_y,
                z: max_z,
            },
            complete: true,
            inflated_occupied_bits: snap.occupied_bits,
            measured_occupied_bits: snap.measured_occupied_bits,
            known_free_bits: snap.known_free_bits,
            hit_bounds,
        }
    }

    pub fn build_accumulated_cloud(&self) -> msg::MapCloudLayer {
        let r = self.cfg.accumulated_snapshot_radius_m;
        let roi = LtMapBlockGridRoi {
            min_x_m: self.last_sensor_origin[0] as f32 - r,
            min_y_m: self.last_sensor_origin[1] as f32 - r,
            min_z_m: self.last_sensor_origin[2] as f32 - 3.0,
            max_x_m: self.last_sensor_origin[0] as f32 + r,
            max_y_m: self.last_sensor_origin[1] as f32 + r,
            max_z_m: self.last_sensor_origin[2] as f32 + 5.0,
            max_cells: self.cfg.max_accumulated_snapshot_cells,
            enabled: 1,
            _pad: [0; 7],
        };
        let Ok(snap) = self.accumulated.snapshot(&roi) else {
            return build_xyz_cloud_layer(
                "accumulated",
                self.header(),
                self.stats.reset_epoch,
                self.stats.observation_sequence,
                self.stats.generation,
                self.stats.live,
                &[],
                &[],
                &[],
            );
        };
        let mut data = Vec::with_capacity(snap.center_x_m.len() * 16);
        let mut count = 0u32;
        for i in 0..snap.center_x_m.len() {
            let prob = snap.occupancy_probability[i];
            if prob < 0.55 {
                continue;
            }
            let (x, y, z) = (snap.center_x_m[i], snap.center_y_m[i], snap.center_z_m[i]);
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                continue;
            }
            let mut rec = [0u8; 16];
            rec[0..4].copy_from_slice(&x.to_le_bytes());
            rec[4..8].copy_from_slice(&y.to_le_bytes());
            rec[8..12].copy_from_slice(&z.to_le_bytes());
            rec[12..16].copy_from_slice(&prob.to_le_bytes());
            data.extend_from_slice(&rec);
            count += 1;
        }
        let header = self.header();
        msg::MapCloudLayer {
            header: header.clone(),
            layer: "accumulated".into(),
            reset_epoch: self.stats.reset_epoch,
            observation_sequence: self.stats.observation_sequence,
            generation: self.stats.generation,
            live: self.stats.live,
            cloud: msg::PointCloud2 {
                header,
                height: 1,
                width: count,
                fields: vec![
                    point_field("x", 0),
                    point_field("y", 4),
                    point_field("z", 8),
                    point_field("intensity", 12),
                ],
                is_bigendian: false,
                point_step: 16,
                row_step: count * 16,
                data,
                is_dense: false,
            },
        }
    }

    pub fn build_map_grids_selective(
        &self,
        need_occ: bool,
        need_elev: bool,
        need_esdf: bool,
    ) -> (Option<msg::MapGrid>, Option<msg::MapGrid>, Option<msg::MapGrid>) {
        if !(need_occ || need_elev || need_esdf) {
            return (None, None, None);
        }
        // RollingOccupancyGrid does not produce elevation; return a zero-cell
        // grid instead of allocating an all-NaN buffer (and skip project_2d if
        // only elevation was requested).
        let elev_msg = need_elev.then(|| self.empty_grid("elevation"));
        if !need_occ && !need_esdf {
            return (None, elev_msg, None);
        }
        let Some(ref occupancy) = self.occupancy else {
            return (
                need_occ.then(|| self.empty_grid("occupancy")),
                elev_msg,
                need_esdf.then(|| self.empty_grid("esdf")),
            );
        };
        let min_z = self.last_sensor_origin[2] - 1.0;
        let max_z = self.last_sensor_origin[2] + 2.0;
        let proj = match occupancy.project_2d(min_z, max_z) {
            Ok(p) => p,
            Err(_) => {
                return (
                    need_occ.then(|| self.empty_grid("occupancy")),
                    elev_msg,
                    need_esdf.then(|| self.empty_grid("esdf")),
                );
            }
        };
        let esdf_msg = need_esdf.then(|| {
            // Map unknown cells (< 0) to obstacle (100.0), matching occupancy_to_cost_2d,
            // so unobserved space behind walls never receives positive safe clearance.
            let cost: Vec<f32> = proj
                .data
                .iter()
                .map(|&v| {
                    if v < 0.0 || !v.is_finite() {
                        100.0
                    } else {
                        v.clamp(0.0, 100.0)
                    }
                })
                .collect();
            let esdf_data = compute_esdf_2d(&cost, proj.rows, proj.cols, proj.resolution, 50.0)
                .map(|(dist, _, _)| dist)
                .unwrap_or_else(|_| vec![0.0; proj.data.len()]);
            self.make_grid(
                "esdf",
                proj.resolution,
                proj.cols,
                proj.rows,
                proj.origin_x,
                proj.origin_y,
                esdf_data,
            )
        });
        let occ_msg = need_occ.then(|| {
            self.make_grid(
                "occupancy",
                proj.resolution,
                proj.cols,
                proj.rows,
                proj.origin_x,
                proj.origin_y,
                proj.data,
            )
        });
        (occ_msg, elev_msg, esdf_msg)
    }

    pub fn build_map_grids(&self) -> (msg::MapGrid, msg::MapGrid, msg::MapGrid) {
        let (occ, elev, esdf) = self.build_map_grids_selective(true, true, true);
        (occ.unwrap(), elev.unwrap(), esdf.unwrap())
    }

    pub fn build_scene(&self, boot_id: &str) -> msg::MapScene {
        let (occupancy, _elevation, esdf) = self.build_map_grids_selective(true, false, true);
        msg::MapScene {
            header: self.header(),
            producer_boot_id: boot_id.to_owned(),
            reset_epoch: self.stats.reset_epoch,
            observation_sequence: self.stats.observation_sequence,
            generation: self.stats.generation,
            live: self.stats.live,
            map_sensor: self.last_pose.clone(),
            live_cloud: self.build_live_cloud(),
            voxel_cloud: self.build_voxel_cloud(),
            accumulated_cloud: self.build_accumulated_cloud(),
            occupancy: occupancy.unwrap_or_else(|| self.empty_grid("occupancy")),
            elevation: self.empty_grid("elevation"),
            esdf: esdf.unwrap_or_else(|| self.empty_grid("esdf")),
            surface_projection: self.empty_grid("surface_projection"),
            ground_height: self.empty_grid("ground_height"),
            ground_roughness: self.empty_grid("ground_roughness"),
            ground_support: self.empty_grid("ground_support"),
        }
    }

    fn empty_grid(&self, layer: &str) -> msg::MapGrid {
        self.make_grid(layer, self.cfg.occ_resolution_m, 0, 0, 0.0, 0.0, Vec::new())
    }

    fn make_grid(
        &self,
        layer: &str,
        resolution: f64,
        cols: i32,
        rows: i32,
        origin_x: f64,
        origin_y: f64,
        data: Vec<f32>,
    ) -> msg::MapGrid {
        let header = self.header();
        msg::MapGrid {
            header: header.clone(),
            layer: layer.to_owned(),
            info: msg::MapMetaData {
                map_load_time: header.stamp,
                resolution: resolution as f32,
                width: cols.max(0) as u32,
                height: rows.max(0) as u32,
                origin: msg::Pose {
                    position: msg::Point {
                        x: origin_x,
                        y: origin_y,
                        z: 0.0,
                    },
                    orientation: msg::Quaternion {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                        w: 1.0,
                    },
                },
            },
            data,
            reset_epoch: self.stats.reset_epoch,
            observation_sequence: self.stats.observation_sequence,
            generation: self.stats.generation,
            live: self.stats.live,
        }
    }
}

fn ensure_occupancy_grid(
    slot: &mut Option<RollingOccupancyGrid>,
    cfg: LtMapRollingOccConfig,
) -> Result<&mut RollingOccupancyGrid, String> {
    if slot.is_none() {
        let grid = RollingOccupancyGrid::new(cfg).map_err(|e| e.message)?;
        *slot = Some(grid);
    }
    Ok(slot.as_mut().expect("occupancy initialized"))
}

fn point_field(name: &str, offset: u32) -> msg::PointField {
    msg::PointField {
        name: name.to_owned(),
        offset,
        datatype: POINT_FIELD_FLOAT32,
        count: 1,
    }
}

#[allow(clippy::too_many_arguments)]
fn build_xyz_cloud_layer(
    layer: &str,
    header: msg::Header,
    reset_epoch: u64,
    observation_sequence: u64,
    generation: u64,
    live: bool,
    xs: &[f32],
    ys: &[f32],
    zs: &[f32],
) -> msg::MapCloudLayer {
    let n = xs.len().min(ys.len()).min(zs.len());
    let mut data = Vec::with_capacity(n * 12);
    let mut count = 0u32;
    for i in 0..n {
        let (x, y, z) = (xs[i], ys[i], zs[i]);
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            continue;
        }
        let mut rec = [0u8; 12];
        rec[0..4].copy_from_slice(&x.to_le_bytes());
        rec[4..8].copy_from_slice(&y.to_le_bytes());
        rec[8..12].copy_from_slice(&z.to_le_bytes());
        data.extend_from_slice(&rec);
        count += 1;
    }
    msg::MapCloudLayer {
        header: header.clone(),
        layer: layer.to_owned(),
        reset_epoch,
        observation_sequence,
        generation,
        live,
        cloud: msg::PointCloud2 {
            header,
            height: 1,
            width: count,
            fields: vec![
                point_field("x", 0),
                point_field("y", 4),
                point_field("z", 8),
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: count * 12,
            data,
            is_dense: false,
        },
    }
}

fn rigid_transform_matrix(tf: &msg::Transform) -> Result<([[f64; 3]; 3], [f64; 3]), String> {
    let tx = tf.translation.x;
    let ty = tf.translation.y;
    let tz = tf.translation.z;
    let qx = tf.rotation.x;
    let qy = tf.rotation.y;
    let qz = tf.rotation.z;
    let qw = tf.rotation.w;
    if !(tx.is_finite()
        && ty.is_finite()
        && tz.is_finite()
        && qx.is_finite()
        && qy.is_finite()
        && qz.is_finite()
        && qw.is_finite())
    {
        return Err("map_sensor transform contains non-finite values".to_owned());
    }
    let norm = (qx * qx + qy * qy + qz * qz + qw * qw).sqrt();
    // Treat an uninitialized zero quaternion as identity (matches slam frames.rs).
    let (qx, qy, qz, qw) = if norm <= 1.0e-12 {
        (0.0, 0.0, 0.0, 1.0)
    } else {
        (qx / norm, qy / norm, qz / norm, qw / norm)
    };
    let rot = [
        [
            1.0 - 2.0 * (qy * qy + qz * qz),
            2.0 * (qx * qy - qz * qw),
            2.0 * (qx * qz + qy * qw),
        ],
        [
            2.0 * (qx * qy + qz * qw),
            1.0 - 2.0 * (qx * qx + qz * qz),
            2.0 * (qy * qz - qx * qw),
        ],
        [
            2.0 * (qx * qz - qy * qw),
            2.0 * (qy * qz + qx * qw),
            1.0 - 2.0 * (qx * qx + qy * qy),
        ],
    ];
    Ok((rot, [tx, ty, tz]))
}

fn decode_transformed_xyz_soa(
    cloud: &msg::PointCloud2,
    transform: Option<&msg::Transform>,
    out_x: &mut Vec<f32>,
    out_y: &mut Vec<f32>,
    out_z: &mut Vec<f32>,
) -> Result<(), String> {
    let rigid = match transform {
        Some(tf) => Some(rigid_transform_matrix(tf)?),
        None => None,
    };
    out_x.clear();
    out_y.clear();
    out_z.clear();
    let Some(layout) = cloud.xyz_layout(true, false) else {
        return Ok(());
    };
    let (ox, oy, oz, step) = (layout.ox, layout.oy, layout.oz, layout.step);
    let total_points = ((cloud.width as usize) * (cloud.height as usize))
        .min(cloud.data.len() / step);
    out_x.reserve(total_points);
    out_y.reserve(total_points);
    out_z.reserve(total_points);
    for i in 0..total_points {
        let base = i * step;
        let sx = f32::from_le_bytes(cloud.data[base + ox..base + ox + 4].try_into().unwrap());
        let sy = f32::from_le_bytes(cloud.data[base + oy..base + oy + 4].try_into().unwrap());
        let sz = f32::from_le_bytes(cloud.data[base + oz..base + oz + 4].try_into().unwrap());
        if !(sx.is_finite() && sy.is_finite() && sz.is_finite()) {
            continue;
        }
        let (x, y, z) = if let Some((rot, trans)) = rigid {
            let px = sx as f64;
            let py = sy as f64;
            let pz = sz as f64;
            let mx = (rot[0][0] * px + rot[0][1] * py + rot[0][2] * pz + trans[0]) as f32;
            let my = (rot[1][0] * px + rot[1][1] * py + rot[1][2] * pz + trans[1]) as f32;
            let mz = (rot[2][0] * px + rot[2][1] * py + rot[2][2] * pz + trans[2]) as f32;
            if !(mx.is_finite() && my.is_finite() && mz.is_finite()) {
                continue;
            }
            (mx, my, mz)
        } else {
            (sx, sy, sz)
        };
        out_x.push(x);
        out_y.push(y);
        out_z.push(z);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pack_xyz_cloud(frame_id: &str, pts: &[[f32; 3]]) -> msg::PointCloud2 {
        let mut data = Vec::with_capacity(pts.len() * 12);
        for p in pts {
            data.extend_from_slice(&p[0].to_le_bytes());
            data.extend_from_slice(&p[1].to_le_bytes());
            data.extend_from_slice(&p[2].to_le_bytes());
        }
        msg::PointCloud2 {
            header: msg::Header {
                stamp: msg::Time { sec: 10, nanosec: 0 },
                frame_id: frame_id.to_owned(),
            },
            height: 1,
            width: pts.len() as u32,
            fields: vec![point_field("x", 0), point_field("y", 4), point_field("z", 8)],
            is_bigendian: false,
            point_step: 12,
            row_step: (pts.len() * 12) as u32,
            data,
            is_dense: true,
        }
    }

    // Body-frame scans must be rotated and translated by map_sensor into map frame.
    #[test]
    fn transforms_body_scan_into_map_frame() {
        let mut engine = LiveMapEngine::new(LiveEngineConfig::default()).expect("engine");
        let half_sqrt2 = std::f64::consts::FRAC_1_SQRT_2;
        // +90 deg yaw around Z, translated to (2.0, -1.0, 0.41).
        let obs = msg::MapObservation {
            header: msg::Header {
                stamp: msg::Time { sec: 10, nanosec: 0 },
                frame_id: "map".into(),
            },
            observation_sequence: 1,
            reset_epoch: 1,
            sensor_frame: "body".into(),
            map_sensor: msg::Transform {
                translation: msg::Vector3 { x: 2.0, y: -1.0, z: 0.41 },
                rotation: msg::Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: half_sqrt2,
                    w: half_sqrt2,
                },
            },
            sensor_origin: msg::Vector3 { x: 2.0, y: -0.6, z: 0.47 },
            scan: pack_xyz_cloud("body", &[[1.0, 0.0, -0.40]]),
            pose_confidence: 0.95,
            localization_quality: 0.95,
            pose_state: "TRACKING".into(),
            ..Default::default()
        };

        engine.ingest_observation(&obs);
        let live = engine.build_live_cloud();
        assert_eq!(live.cloud.header.frame_id, "map");
        assert_eq!(live.cloud.width, 1);
        let mut xs = Vec::new();
        let mut ys = Vec::new();
        let mut zs = Vec::new();
        decode_transformed_xyz_soa(&live.cloud, None, &mut xs, &mut ys, &mut zs).unwrap();
        // R(+90 deg) * (1, 0, -0.40) + (2, -1, 0.41) = (2.0, 0.0, 0.01).
        assert!((xs[0] - 2.0).abs() < 1e-4, "expected x~2.0, got {}", xs[0]);
        assert!((ys[0] - 0.0).abs() < 1e-4, "expected y~0.0, got {}", ys[0]);
        assert!((zs[0] - 0.01).abs() < 1e-4, "expected z~0.01, got {}", zs[0]);

        let voxel = engine.build_voxel_cloud();
        assert_eq!(voxel.cloud.width, 1);
        decode_transformed_xyz_soa(&voxel.cloud, None, &mut xs, &mut ys, &mut zs).unwrap();
        assert!((xs[0] - 2.0).abs() < 0.15, "voxel x={}", xs[0]);
        assert!((ys[0] - 0.0).abs() < 0.15, "voxel y={}", ys[0]);
        assert!((zs[0] - 0.01).abs() < 0.15, "voxel z={}", zs[0]);
    }

    // Scans already stamped with the map frame must not be double-transformed.
    #[test]
    fn preserves_scan_already_in_map_frame() {
        let mut engine = LiveMapEngine::new(LiveEngineConfig::default()).expect("engine");
        let obs = msg::MapObservation {
            header: msg::Header {
                stamp: msg::Time { sec: 10, nanosec: 0 },
                frame_id: "map".into(),
            },
            observation_sequence: 1,
            reset_epoch: 1,
            sensor_frame: "map".into(),
            map_sensor: msg::Transform {
                translation: msg::Vector3 { x: 5.0, y: 5.0, z: 1.0 },
                rotation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
            sensor_origin: msg::Vector3 { x: 5.0, y: 5.0, z: 1.0 },
            scan: pack_xyz_cloud("map", &[[1.25, -0.5, 0.25]]),
            pose_confidence: 0.95,
            localization_quality: 0.95,
            pose_state: "TRACKING".into(),
            ..Default::default()
        };

        engine.ingest_observation(&obs);
        let live = engine.build_live_cloud();
        let mut xs = Vec::new();
        let mut ys = Vec::new();
        let mut zs = Vec::new();
        decode_transformed_xyz_soa(&live.cloud, None, &mut xs, &mut ys, &mut zs).unwrap();
        assert!((xs[0] - 1.25).abs() < 1e-4);
        assert!((ys[0] + 0.5).abs() < 1e-4);
        assert!((zs[0] - 0.25).abs() < 1e-4);
    }

    // Idle mask must skip heavy spatial updates while preserving observation metadata.
    #[test]
    fn masked_ingest_skips_unsubscribed_layers() {
        let mut engine = LiveMapEngine::new(LiveEngineConfig::default()).expect("engine");
        let obs = msg::MapObservation {
            header: msg::Header {
                stamp: msg::Time { sec: 10, nanosec: 0 },
                frame_id: "map".into(),
            },
            observation_sequence: 4,
            reset_epoch: 1,
            sensor_frame: "map".into(),
            map_sensor: msg::Transform {
                translation: msg::Vector3 { x: 0.0, y: 0.0, z: 0.35 },
                rotation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
            sensor_origin: msg::Vector3 { x: 0.0, y: 0.0, z: 0.35 },
            scan: pack_xyz_cloud("map", &[[2.0, 0.0, 0.5], [2.5, 0.5, 0.6]]),
            pose_confidence: 0.9,
            localization_quality: 0.9,
            pose_state: "TRACKING".into(),
            ..Default::default()
        };

        let idle = LiveIngestMask {
            decode_points: false,
            voxel: false,
            occupancy: false,
            accumulated: false,
        };
        engine.ingest_observation_masked(&obs, idle);
        assert!(engine.stats().live);
        assert_eq!(engine.stats().generation, 1);
        assert_eq!(engine.stats().live_points, 2);
        assert_eq!(engine.stats().voxel_cells, 0);
        assert_eq!(engine.stats().accumulated_cells, 0);

        let voxel_only = LiveIngestMask {
            decode_points: true,
            voxel: true,
            occupancy: false,
            accumulated: false,
        };
        engine.ingest_observation_masked(&obs, voxel_only);
        assert_eq!(engine.stats().generation, 2);
        assert!(engine.stats().voxel_cells > 0);
        assert_eq!(engine.stats().accumulated_cells, 0);
    }

    #[test]
    fn terrain_observation_updates_live_and_persistent_grids() {
        use lingtu_map_core_rs::terrain_semantics::{
            decode_snapshot, encode_observation, encode_reset, TerrainSample,
        };
        let mut engine = LiveMapEngine::new(LiveEngineConfig::default()).expect("engine");
        let obs_bytes = encode_observation(
            &[TerrainSample {
                x: 2.1,
                y: 0.4,
                z: 0.0,
                risk: 240,
                steppable: 10,
                preferred: 0,
                weight: 100,
            }],
            5_000_000,
            0.15,
        );
        let n = engine.ingest_terrain_observation(&obs_bytes).unwrap();
        assert_eq!(n, 1);
        assert_eq!(engine.terrain_live_len(), 1);
        assert_eq!(engine.terrain_persistent_len(), 1);

        let snap = engine.encode_terrain_live_snapshot();
        let (_gen, ts, grid) = decode_snapshot(&snap).unwrap();
        assert_eq!(ts, 5_000_000);
        let cell = grid.query_ground(2.1, 0.4, 0.0, 0.2, 32).unwrap();
        assert_eq!(cell.risk, 240);
        assert!(engine.snapshot_terrain_persistent().is_some());

        let prev_gen = engine.terrain_live_generation();
        assert_eq!(engine.ingest_terrain_observation(&encode_reset(6_000_000)).unwrap(), 0);
        assert_eq!(engine.terrain_live_len(), 0);
        assert!(engine.terrain_live_generation() > prev_gen);

        let obs2 = encode_observation(
            &[TerrainSample {
                x: 1.0,
                y: 0.0,
                z: 0.0,
                risk: 100,
                steppable: 200,
                preferred: 0,
                weight: 40,
            }],
            7_000_000,
            0.15,
        );
        engine.ingest_terrain_observation(&obs2).unwrap();
        assert_eq!(engine.terrain_live_len(), 1);
        assert_eq!(engine.decay_terrain_live(0.2, 30), 1);
        assert_eq!(engine.terrain_live_len(), 0);
    }

    // Persistent block-grid overflow must record cumulative and per-frame rejections,
    // keep capacity_limited sticky within an epoch, and clear it on epoch reset.
    #[test]
    fn tracks_capacity_rejections() {
        let mut cfg = LiveEngineConfig::default();
        cfg.max_accumulated_cells = 4;
        cfg.max_accumulated_blocks = 2;
        let mut engine = LiveMapEngine::new(cfg).expect("engine");
        let make_obs = |seq: u64, epoch: u64, pts: &[[f32; 3]]| msg::MapObservation {
            header: msg::Header {
                stamp: msg::Time { sec: 10 + seq as i32, nanosec: 0 },
                frame_id: "map".into(),
            },
            observation_sequence: seq,
            reset_epoch: epoch,
            sensor_frame: "map".into(),
            map_sensor: msg::Transform {
                translation: msg::Vector3 { x: 0.0, y: 0.0, z: 0.0 },
                rotation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
            sensor_origin: msg::Vector3 { x: 0.0, y: 0.0, z: 0.0 },
            scan: pack_xyz_cloud("map", pts),
            pose_confidence: 0.95,
            localization_quality: 0.95,
            pose_state: "TRACKING".into(),
            ..Default::default()
        };

        // Short ray fits within the 4-cell cap.
        engine.ingest_observation(&make_obs(1, 1, &[[0.2, 0.0, 0.0]]));
        assert_eq!(engine.stats().capacity_rejections, 0);
        assert_eq!(engine.stats().last_capacity_rejections, 0);
        assert!(!engine.stats().capacity_limited);

        // Long ray exceeds the 4-cell cap and must surface rejections.
        engine.ingest_observation(&make_obs(2, 1, &[[1.2, 0.0, 0.0]]));
        let first_rejected = engine.stats().last_capacity_rejections;
        assert!(first_rejected > 0);
        assert_eq!(engine.stats().capacity_rejections, first_rejected);
        assert!(engine.stats().capacity_limited);

        // Revisiting allocated cells clears last count while preserving sticky flag and total.
        engine.ingest_observation(&make_obs(3, 1, &[[0.2, 0.0, 0.0]]));
        assert_eq!(engine.stats().last_capacity_rejections, 0);
        assert_eq!(engine.stats().capacity_rejections, first_rejected);
        assert!(engine.stats().capacity_limited);

        // Epoch reset clears the persistent grid and capacity_limited flag.
        engine.ingest_observation(&make_obs(4, 2, &[[0.2, 0.0, 0.0]]));
        assert_eq!(engine.stats().last_capacity_rejections, 0);
        assert_eq!(engine.stats().capacity_rejections, first_rejected);
        assert!(!engine.stats().capacity_limited);
    }

    // Unknown cells behind a wall must map to obstacle (negative ESDF), never safe clearance.
    #[test]
    fn esdf_treats_unknown_as_obstacle() {
        let mut engine = LiveMapEngine::new(LiveEngineConfig::default()).expect("engine");
        // Dense fan of rays hitting a solid wall at x = 2.0 m so cells near (1.0, 0.0) are
        // observed free, cells at x = 2.0 are occupied, and cells at x = 3.5 remain unknown.
        let mut wall_pts = Vec::new();
        for iy in -12..=12 {
            wall_pts.push([2.0_f32, iy as f32 * 0.1, 0.5]);
        }
        let obs = msg::MapObservation {
            header: msg::Header {
                stamp: msg::Time { sec: 10, nanosec: 0 },
                frame_id: "map".into(),
            },
            observation_sequence: 1,
            reset_epoch: 1,
            sensor_frame: "map".into(),
            map_sensor: msg::Transform {
                translation: msg::Vector3 { x: 0.0, y: 0.0, z: 0.5 },
                rotation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
            sensor_origin: msg::Vector3 { x: 0.0, y: 0.0, z: 0.5 },
            scan: pack_xyz_cloud("map", &wall_pts),
            pose_confidence: 0.95,
            localization_quality: 0.95,
            pose_state: "TRACKING".into(),
            ..Default::default()
        };
        engine.ingest_observation(&obs);
        let (occ, _elev, esdf) = engine.build_map_grids();
        let idx_at = |grid: &msg::MapGrid, x: f64, y: f64| -> usize {
            let res = grid.info.resolution as f64;
            let col = ((x - grid.info.origin.position.x) / res).floor() as usize;
            let row = ((y - grid.info.origin.position.y) / res).floor() as usize;
            row * (grid.info.width as usize) + col
        };
        let free_i = idx_at(&occ, 1.0, 0.0);
        let wall_i = idx_at(&occ, 2.0, 0.0);
        let behind_i = idx_at(&occ, 3.5, 0.0);
        assert_eq!(occ.data[free_i], 0.0, "observed corridor cell should be free");
        assert_eq!(occ.data[wall_i], 100.0, "wall cell should be occupied");
        assert!(occ.data[behind_i] < 0.0, "cell behind wall should be unknown");
        assert!(esdf.data[free_i] > 0.0, "free corridor must have positive clearance");
        assert!(esdf.data[wall_i] < 0.0, "wall must have negative ESDF");
        assert!(
            esdf.data[behind_i] < 0.0,
            "unknown cell behind wall must not get positive clearance, got {}",
            esdf.data[behind_i]
        );
    }

    // RollingOccupancyGrid must allocate lazily only when mask.occupancy is active,
    // and elevation must never allocate all-NaN buffers.
    #[test]
    fn lazy_occupancy_and_empty_elevation() {
        let mut engine = LiveMapEngine::new(LiveEngineConfig::default()).expect("engine");
        assert!(!engine.is_occupancy_allocated());

        let obs = msg::MapObservation {
            header: msg::Header {
                stamp: msg::Time { sec: 10, nanosec: 0 },
                frame_id: "map".into(),
            },
            observation_sequence: 1,
            reset_epoch: 1,
            sensor_frame: "map".into(),
            map_sensor: msg::Transform {
                translation: msg::Vector3 { x: 0.0, y: 0.0, z: 0.5 },
                rotation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
            sensor_origin: msg::Vector3 { x: 0.0, y: 0.0, z: 0.5 },
            scan: pack_xyz_cloud("map", &[[2.0, 0.0, 0.5]]),
            pose_confidence: 0.95,
            localization_quality: 0.95,
            pose_state: "TRACKING".into(),
            ..Default::default()
        };

        let voxel_only = LiveIngestMask {
            decode_points: true,
            voxel: true,
            occupancy: false,
            accumulated: false,
        };
        engine.ingest_observation_masked(&obs, voxel_only);
        assert!(!engine.is_occupancy_allocated());
        let empty_col = engine.build_local_collision();
        assert!(!empty_col.complete && empty_col.size_x == 0);
        let (occ0, elev0, esdf0) = engine.build_map_grids_selective(true, true, true);
        assert!(occ0.unwrap().data.is_empty());
        assert!(elev0.unwrap().data.is_empty());
        assert!(esdf0.unwrap().data.is_empty());

        let with_occ = LiveIngestMask {
            decode_points: true,
            voxel: false,
            occupancy: true,
            accumulated: false,
        };
        engine.ingest_observation_masked(&obs, with_occ);
        assert!(engine.is_occupancy_allocated());
        let col = engine.build_local_collision();
        assert!(col.complete && col.size_x > 0);
        let (occ, elev, esdf) = engine.build_map_grids();
        assert!(!occ.data.is_empty());
        assert!(!esdf.data.is_empty());
        assert!(elev.data.is_empty(), "elevation must not allocate all-NaN buffer");
        let scene = engine.build_scene("boot-test");
        assert!(scene.elevation.data.is_empty());
    }

    // Corrupt observations with NaN/Inf sensor_origin or map_sensor (even with a new
    // reset_epoch or map-frame scan) must be rejected without wiping maps or poisoning state.
    #[test]
    fn stress_live_engine_rejects_nan_pose_and_origin() {
        let mut engine = LiveMapEngine::new(LiveEngineConfig::default()).expect("engine");
        let good = msg::MapObservation {
            header: msg::Header {
                stamp: msg::Time { sec: 10, nanosec: 0 },
                frame_id: "map".into(),
            },
            observation_sequence: 1,
            reset_epoch: 1,
            sensor_frame: "map".into(),
            map_sensor: msg::Transform {
                translation: msg::Vector3 { x: 1.0, y: 2.0, z: 0.5 },
                rotation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
            sensor_origin: msg::Vector3 { x: 1.0, y: 2.0, z: 0.5 },
            scan: pack_xyz_cloud(
                "map",
                &[
                    [3.0, 2.0, 0.5],
                    [3.0, 2.2, 0.5],
                    [f32::NAN, 0.0, 0.0],
                    [f32::INFINITY, 1.0, 0.5],
                ],
            ),
            pose_confidence: 0.95,
            localization_quality: 0.95,
            pose_state: "TRACKING".into(),
            ..Default::default()
        };
        engine.ingest_observation(&good);
        let gen_good = engine.stats().generation;
        let vox_good = engine.stats().voxel_cells;
        assert!(vox_good >= 2, "finite scan points should populate voxel layer");

        // 1. Corrupt sensor_origin with changed reset_epoch on a map-frame scan.
        let mut bad_origin = good.clone();
        bad_origin.reset_epoch = 2;
        bad_origin.sensor_origin.x = f64::NAN;
        engine.ingest_observation(&bad_origin);
        assert_eq!(engine.stats().generation, gen_good);
        assert_eq!(engine.stats().reset_epoch, 1, "corrupt frame must not trigger epoch reset");
        assert_eq!(engine.stats().epoch_resets, 0);
        assert_eq!(engine.stats().voxel_cells, vox_good);
        assert!(engine.build_voxel_cloud().cloud.width >= 2);
        assert!(engine.build_accumulated_cloud().cloud.width > 0);

        // 2. Corrupt map_sensor on a map-frame scan (bypassed rigid_transform_matrix before fix).
        let mut bad_pose = good.clone();
        bad_pose.reset_epoch = 3;
        bad_pose.map_sensor.translation.z = f64::INFINITY;
        engine.ingest_observation(&bad_pose);
        assert_eq!(engine.stats().generation, gen_good);
        assert_eq!(engine.stats().reset_epoch, 1);
        let scene = engine.build_scene("boot-chaos");
        assert!(scene.map_sensor.position.z.is_finite());
        assert!(scene.voxel_cloud.cloud.width >= 2);
        assert!(!scene.occupancy.data.is_empty());
        assert!(!scene.esdf.data.is_empty());
    }

    // Departed dynamic ghosts in the live voxel preview must be erased once subsequent
    // scans confirm free space along the ray while static background walls remain intact.
    #[test]
    fn clears_departed_dynamic_voxels_from_live_preview() {
        let mut engine = LiveMapEngine::new(LiveEngineConfig::default()).expect("engine");
        let make_obs = |seq: u64, pts: &[[f32; 3]]| msg::MapObservation {
            header: msg::Header {
                stamp: msg::Time {
                    sec: 10 + seq as i32,
                    nanosec: 0,
                },
                frame_id: "map".into(),
            },
            observation_sequence: seq,
            reset_epoch: 1,
            sensor_frame: "map".into(),
            map_sensor: msg::Transform {
                translation: msg::Vector3 {
                    x: 0.0,
                    y: 0.0,
                    z: 0.5,
                },
                rotation: msg::Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    w: 1.0,
                },
            },
            sensor_origin: msg::Vector3 {
                x: 0.0,
                y: 0.0,
                z: 0.5,
            },
            scan: pack_xyz_cloud("map", pts),
            pose_confidence: 0.95,
            localization_quality: 0.95,
            pose_state: "TRACKING".into(),
            ..Default::default()
        };

        let mut wall = Vec::new();
        for iy in -10..=10 {
            for iz in 2..=8 {
                wall.push([4.0_f32, iy as f32 * 0.12, iz as f32 * 0.12]);
            }
        }
        let mut with_person = wall.clone();
        for dy in [-0.1_f32, 0.0, 0.1] {
            for dz in [0.4_f32, 0.5, 0.6] {
                with_person.push([2.0, dy, dz]);
            }
        }

        // Frame 1: person stands at x = 2.0 in front of static wall at x = 4.0.
        engine.ingest_observation(&make_obs(1, &with_person));
        let v1 = engine.build_voxel_cloud();
        let mut xs = Vec::new();
        let mut ys = Vec::new();
        let mut zs = Vec::new();
        decode_transformed_xyz_soa(&v1.cloud, None, &mut xs, &mut ys, &mut zs).unwrap();
        let has_person_1 = xs
            .iter()
            .zip(ys.iter())
            .any(|(&x, &y)| (x - 2.0).abs() < 0.25 && y.abs() < 0.25);
        assert!(has_person_1, "person voxels must appear while present");

        // Frames 2..=6: person departs and rays hit the static wall at x = 4.0.
        for seq in 2..=6 {
            engine.ingest_observation(&make_obs(seq, &wall));
        }
        let v2 = engine.build_voxel_cloud();
        decode_transformed_xyz_soa(&v2.cloud, None, &mut xs, &mut ys, &mut zs).unwrap();
        let has_person_2 = xs
            .iter()
            .zip(ys.iter())
            .any(|(&x, &y)| (x - 2.0).abs() < 0.25 && y.abs() < 0.25);
        let wall_pts = xs.iter().filter(|&&x| (x - 4.0).abs() < 0.25).count();
        assert!(!has_person_2, "departed person ghost must be cleared from live voxel preview");
        assert!(wall_pts >= 20, "static background wall must remain intact (got {wall_pts})");
    }

    // Online loop-closure epoch shifts must refresh transient live grids while preserving
    // persistent terrain semantics; hard resets must still wipe everything.
    #[test]
    fn loop_closure_keeps_persistent_terrain() {
        use lingtu_map_core_rs::terrain_semantics::{encode_observation, TerrainSample};

        let mut engine = LiveMapEngine::new(LiveEngineConfig::default()).unwrap();
        let make_obs = |epoch: u64, seq: u64, reason: &str| msg::MapObservation {
            header: msg::Header {
                stamp: msg::Time {
                    sec: seq as i32,
                    nanosec: 0,
                },
                frame_id: "map".into(),
            },
            observation_sequence: seq,
            reset_epoch: epoch,
            sensor_frame: "map".into(),
            map_sensor: msg::Transform {
                translation: msg::Vector3 { x: 0.0, y: 0.0, z: 0.5 },
                rotation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
            sensor_origin: msg::Vector3 { x: 0.0, y: 0.0, z: 0.5 },
            scan: pack_xyz_cloud("map", &[[2.0, 0.0, 0.5], [2.2, 0.1, 0.5]]),
            pose_confidence: 0.95,
            localization_quality: 0.95,
            pose_state: "MAPPING".into(),
            pose_reason: reason.into(),
            ..Default::default()
        };

        engine.ingest_observation(&make_obs(1, 1, "mapping"));
        let sample_bytes = encode_observation(
            &[TerrainSample {
                x: 2.0,
                y: 0.0,
                z: 0.0,
                risk: 10,
                steppable: 255,
                preferred: 200,
                weight: 4,
            }],
            1_000_000_000,
            0.20,
        );
        assert_eq!(engine.ingest_terrain_observation(&sample_bytes).unwrap(), 1);
        assert_eq!(engine.terrain_live_len(), 1);
        assert_eq!(engine.terrain_persistent_len(), 1);

        // Soft online loop closure: refreshes transient layers but preserves terrain_persistent.
        engine.ingest_observation(&make_obs(2, 2, "online_loop_closure"));
        assert!(engine.stats().last_reset_was_loop_closure);
        assert_eq!(engine.terrain_live_len(), 0);
        assert_eq!(
            engine.terrain_persistent_len(),
            1,
            "soft loop closure must preserve persistent terrain semantics"
        );

        // Hard session reset: clears terrain_persistent and marks last_reset_was_loop_closure=false.
        engine.ingest_observation(&make_obs(3, 3, "session_reset"));
        assert!(!engine.stats().last_reset_was_loop_closure);
        assert_eq!(
            engine.terrain_persistent_len(),
            0,
            "hard session reset must clear persistent terrain semantics"
        );
    }
}
