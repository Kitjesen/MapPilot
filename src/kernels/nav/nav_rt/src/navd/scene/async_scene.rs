//! Asynchronous live obstacle scene worker decoupling LiDAR ingest from the control tick.

use super::*;

struct CloudIngestJob {
    sensor_origin: [f64; 3],
    cloud: msg::PointCloud2,
    map_body: Option<RigidTransform>,
    map_odom: Option<RigidTransform>,
    now_s: f64,
    sensor_now_s: Option<f64>,
    mono_s: f64,
    refine_hits: bool,
}

struct GlassObsJob {
    payload: Vec<u8>,
    fallback_intr: Option<DepthIntrinsics>,
    map_body: RigidTransform,
    mono_s: f64,
}

struct SyncPlanColumnsRequest {
    sensor_origin: [f64; 3],
    ground_z: f64,
    want_clear: bool,
    want_live: bool,
    reply: SyncSender<(Vec<[f64; 4]>, Vec<ObservedClearColumn>)>,
}

struct DepthIngestJob {
    frame: DepthFrame,
    intr: Option<DepthIntrinsics>,
    map_body: Option<RigidTransform>,
    feed_occupancy: bool,
    mono_s: f64,
}

struct SceneWorkerInput {
    shutdown: bool,
    clear_epoch: u64,
    init_pos: Option<[f64; 3]>,
    latest_cloud: Option<CloudIngestJob>,
    latest_depth: Option<DepthIngestJob>,
    latest_glass: Option<GlassObsJob>,
    pending_map_doors: Option<Vec<([f64; 2], [f64; 2], f64, f64)>>,
    prune_depth_mono_s: Option<f64>,
    want_clear_columns: bool,
    clear_sensor_origin: [f64; 3],
    clear_ground_z: f64,
    sync_plan_req: Option<SyncPlanColumnsRequest>,
}

struct LiveSceneSnapshot {
    reset_epoch: u64,
    geom_gen: u64,
    hit_bounds: Option<Arc<NavTerrain>>,
    recovery_hit_bounds_ready: bool,
    meta: LocalMapMeta,
    cloud_count: u64,
    last_cloud_mono_s: Option<f64>,
    dynamic_cluster_count: usize,
    glass_segments: usize,
    glass_sources: (usize, usize, usize),
    glass_rev: u64,
    glass_confirmed_segments: Vec<([f64; 2], [f64; 2], f64)>,
    glass_confirmed_planes: Vec<([f64; 2], [f64; 2], f64, f64, bool)>,
    glass_map_doors: (usize, usize),
    nearest_glass_door_m: Option<f64>,
    predictions: Vec<LtScanPrediction>,
    last_prediction_mono_s: f64,
    inflated_bits: Arc<Vec<u8>>,
    measured_bits: Arc<Vec<u8>>,
    support_bits: Arc<Vec<u8>>,
    obstacle_bits: Arc<Vec<u8>>,
    known_free_bits: Arc<Vec<u8>>,
    support_z_cols: Arc<Vec<u128>>,
    obstacle_z_cols: Arc<Vec<u128>>,
    support_cache: Arc<SupportSurfaceCache>,
    debug_points: Option<Vec<[f32; 4]>>,
}

struct SceneWorkerOutput {
    latest_snap: Option<LiveSceneSnapshot>,
    latest_depth_stats: Option<(u64, DepthStats)>,
    pending_clear_cols: Option<(u64, Vec<ObservedClearColumn>)>,
    recycle_bins: Vec<Vec<u8>>,
    recycle_col_bins: Vec<Vec<u128>>,
    recycle_support_caches: Vec<SupportSurfaceCache>,
}

/// Asynchronous wrapper around `ObstacleScene3D` that keeps 3D LiDAR ingestion,
/// `MotionLayer` clustering, and bitmap packing off the control loop.
pub struct AsyncObstacleScene {
    request_hit_bounds: bool,
    hit_bounds: Option<Arc<NavTerrain>>,
    input: Arc<(Mutex<SceneWorkerInput>, Condvar)>,
    output: Arc<Mutex<SceneWorkerOutput>>,
    join: Option<JoinHandle<()>>,
    reset_epoch: u64,
    snapshot_gen: u64,
    last_snap_geom_gen: u64,
    initialized: bool,
    meta: LocalMapMeta,
    cloud_count: u64,
    last_cloud_mono_s: Option<f64>,
    dynamic_cluster_count: usize,
    glass_segments: usize,
    glass_sources: (usize, usize, usize),
    glass_rev: u64,
    glass_confirmed_segments: Vec<([f64; 2], [f64; 2], f64)>,
    glass_confirmed_planes: Vec<([f64; 2], [f64; 2], f64, f64, bool)>,
    glass_map_doors: (usize, usize),
    nearest_glass_door_m: Option<f64>,
    live_obstacle_cols: Vec<[f64; 4]>,
    pending_clear_cols: Vec<ObservedClearColumn>,
    debug_points: Vec<[f32; 4]>,
    depth_stats: DepthStats,
    depth_ttl_s: f64,
    pub(super) grid: SceneGridCache,
}

fn run_scene_worker(
    mut worker_scene: ObstacleScene3D,
    input_bg: Arc<(Mutex<SceneWorkerInput>, Condvar)>,
    output_bg: Arc<Mutex<SceneWorkerOutput>>,
    debug_points_limit: usize,
) {
    let mut worker_clear_epoch = 0u64;
    let mut last_debug_sample_at: Option<std::time::Instant> = None;
    let mut last_obs_bits: Option<Arc<Vec<u8>>> = None;
    loop {
        let (
            clear_ep,
            init_pos,
            cloud_job,
            depth_job,
            glass_job,
            map_doors_update,
            prune_depth_mono_s,
            want_clear,
            clear_origin,
            clear_ground_z,
            sync_req,
        ) = {
            let (lock, cvar) = &*input_bg;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            while !slot.shutdown
                && slot.clear_epoch == worker_clear_epoch
                && slot.init_pos.is_none()
                && slot.latest_cloud.is_none()
                && slot.latest_depth.is_none()
                && slot.latest_glass.is_none()
                && slot.pending_map_doors.is_none()
                && slot.prune_depth_mono_s.is_none()
                && !slot.want_clear_columns
                && slot.sync_plan_req.is_none()
            {
                slot = cvar.wait(slot).unwrap_or_else(|e| e.into_inner());
            }
            if slot.shutdown {
                break;
            }
            let wc = std::mem::replace(&mut slot.want_clear_columns, false);
            (
                slot.clear_epoch,
                slot.init_pos.take(),
                slot.latest_cloud.take(),
                slot.latest_depth.take(),
                slot.latest_glass.take(),
                slot.pending_map_doors.take(),
                slot.prune_depth_mono_s.take(),
                wc,
                slot.clear_sensor_origin,
                slot.clear_ground_z,
                slot.sync_plan_req.take(),
            )
        };

        if clear_ep > worker_clear_epoch {
            worker_scene.clear();
            worker_clear_epoch = clear_ep;
            last_debug_sample_at = None;
            last_obs_bits = None;
        }
        if let Some(pos) = init_pos {
            worker_scene.ensure_initialized(pos);
        }
        let cloud_updated = cloud_job.is_some();
        let refine_hits = cloud_job.as_ref().is_some_and(|job| job.refine_hits);
        if let Some(job) = cloud_job {
            worker_scene.ingest_cloud_transformed_with_sensor_clock(
                job.sensor_origin,
                &job.cloud,
                job.map_body.as_ref(),
                job.map_odom.as_ref(),
                job.now_s,
                job.sensor_now_s,
                job.mono_s,
            );
        }
        let mut glass_changed = false;
        if let Some(doors) = map_doors_update {
            worker_scene.set_map_glass_doors(&doors);
            glass_changed = true;
        }
        if let Some(job) = glass_job {
            glass_changed = worker_scene.ingest_glass_observation_json(
                &job.payload,
                job.fallback_intr,
                job.map_body,
                job.mono_s,
            );
        }
        let mut depth_touched = false;
        let mut depth_changed = false;
        if let Some(job) = depth_job {
            depth_touched |= job.feed_occupancy;
            depth_changed |= worker_scene.ingest_depth_frame_ex(
                &job.frame,
                job.intr.as_ref(),
                job.map_body.as_ref(),
                job.feed_occupancy,
                job.mono_s,
            );
        }
        if let Some(p_mono) = prune_depth_mono_s {
            depth_touched = true;
            depth_changed |= worker_scene.prune_depth(p_mono);
        }

        let want_snap = (cloud_updated
            || depth_changed
            || glass_changed
            || init_pos.is_some())
            && worker_scene.initialized;
        let epoch_current = !want_snap
            || input_bg.0.lock().unwrap_or_else(|e| e.into_inner()).clear_epoch
                == worker_clear_epoch;
        let snap = if want_snap && epoch_current {
            let meta = worker_scene.local_map.meta();
            let (
                mut inf,
                mut meas,
                mut sup,
                mut obs,
                mut kf,
                mut sup_cols,
                mut obs_cols,
                mut support_cache,
            ) = {
                let mut out = output_bg.lock().unwrap_or_else(|e| e.into_inner());
                let inf = Vec::new();
                let mut meas = out.recycle_bins.pop().unwrap_or_default();
                meas.resize(meta.bitmap_bytes, 0);
                let sup = out.recycle_bins.pop().unwrap_or_default();
                let obs = out.recycle_bins.pop().unwrap_or_default();
                let kf = out.recycle_bins.pop().unwrap_or_default();
                let sup_cols = out.recycle_col_bins.pop().unwrap_or_default();
                let obs_cols = out.recycle_col_bins.pop().unwrap_or_default();
                let support_cache = out.recycle_support_caches.pop().unwrap_or_default();
                (inf, meas, sup, obs, kf, sup_cols, obs_cols, support_cache)
            };
            let robot_pos = [
                worker_scene.last_robot_xy[0],
                worker_scene.last_robot_xy[1],
                worker_scene.last_robot_z,
            ];
            let glass_pts = worker_scene.glass.overlay_points(meta.resolution_m);
            let _has_overlay = pack_local_map_with_overlays(
                &mut worker_scene.local_map,
                &mut worker_scene.classifier,
                &mut worker_scene.scratch_raw_meas,
                &mut worker_scene.scratch_meas_cols,
                &mut worker_scene.scratch_kf_cols,
                &mut worker_scene.scratch_rf_cols,
                worker_scene.surface_cfg,
                robot_pos,
                worker_scene.depth_filter.confirmed_points(),
                glass_pts,
                &mut inf,
                &mut meas,
                &mut sup,
                &mut obs,
                &mut kf,
                &mut sup_cols,
                &mut obs_cols,
            );
            let hit_bounds = worker_scene
                .local_map
                .build_terrain_with_overlays(
                    worker_scene.depth_filter.confirmed_points(),
                    glass_pts,
                )
                .map(Arc::new);
            if !sup.is_empty() && !obs.is_empty() {
                let cache_cfg = make_scan_grid_cfg(
                    worker_scene.grid.check_obstacle,
                    false,
                    meta.resolution_m,
                    worker_scene.grid.cylinder_offset_m,
                    worker_scene.grid.cylinder_radius_m,
                    worker_scene.grid.clearance_below_m,
                    worker_scene.grid.clearance_above_m,
                    worker_scene.grid.heading_align_rad,
                    worker_scene.grid.max_yaw_rate_rad_s,
                    robot_pos,
                    0.0,
                    0.0,
                    0.0,
                    meta.size_x,
                    meta.size_y,
                    meta.size_z,
                    meta.min_xyz,
                    meta.max_xyz,
                );
                let mut cache_grid = ScanGrid::from_parts(&cache_cfg, Vec::new(), Vec::new())
                    .with_body_profile(worker_scene.grid.body_profile);
                if let Some(hb) = hit_bounds.as_ref() {
                    cache_grid = cache_grid.with_hit_bounds(Arc::clone(hb));
                }
                support_cache.rebuild_into_with_kf_cols(
                    &cache_grid,
                    &sup_cols,
                    &obs_cols,
                    worker_scene.classifier.kf_cols(),
                );
            } else {
                invalidate_support_cache(&mut support_cache);
            }
            let debug_points = if debug_points_limit > 0
                && last_debug_sample_at
                    .is_none_or(|t| t.elapsed() >= Duration::from_millis(500))
            {
                last_debug_sample_at = Some(std::time::Instant::now());
                Some(worker_scene.sample_debug_obstacle_points(
                    worker_scene.last_sensor_origin,
                    debug_points_limit,
                ))
            } else {
                None
            };
            let obs_arc = Arc::new(obs);
            last_obs_bits = (!obs_arc.is_empty()).then(|| Arc::clone(&obs_arc));
            Some(LiveSceneSnapshot {
                reset_epoch: worker_clear_epoch,
                geom_gen: worker_scene.map_generation(),
                // Build sub-voxel hit bounds unconditionally for MPPI planning (with full-voxel
                // boxes for virtual overlays) while preserving on-demand recovery gating.
                hit_bounds,
                recovery_hit_bounds_ready: refine_hits,
                meta,
                cloud_count: worker_scene.cloud_count,
                last_cloud_mono_s: worker_scene.last_cloud_mono_s,
                dynamic_cluster_count: worker_scene.dynamic_cluster_count,
                glass_segments: worker_scene.glass.confirmed_count(),
                glass_sources: worker_scene.glass.confirmed_source_counts(),
                glass_rev: worker_scene.glass.revision(),
                glass_confirmed_segments: worker_scene.glass.confirmed_blocking_spans(
                    (worker_scene.support_height_m + worker_scene.grid.clearance_above_m).max(0.55),
                ),
                glass_confirmed_planes: worker_scene.glass.confirmed_plane_specs(),
                glass_map_doors: worker_scene.glass.map_door_stats(),
                nearest_glass_door_m: worker_scene
                    .glass
                    .nearest_map_door_dist(worker_scene.last_robot_xy),
                predictions: worker_scene.grid.predictions.clone(),
                last_prediction_mono_s: worker_scene.grid.last_prediction_mono_s,
                inflated_bits: Arc::new(inf),
                measured_bits: Arc::new(meas),
                support_bits: Arc::new(sup),
                obstacle_bits: obs_arc,
                known_free_bits: Arc::new(kf),
                support_z_cols: Arc::new(sup_cols),
                obstacle_z_cols: Arc::new(obs_cols),
                support_cache: Arc::new(support_cache),
                debug_points,
            })
        } else {
            None
        };

        if let Some(req) = sync_req {
            let live = if req.want_live && worker_scene.cloud_count > 0 {
                worker_scene
                    .live_obstacle_columns_with_mask(last_obs_bits.as_deref().map(Vec::as_slice))
            } else {
                Vec::new()
            };
            let clear = if req.want_clear && worker_scene.cloud_count > 0 {
                worker_scene.extract_observed_clear_columns(req.sensor_origin, req.ground_z)
            } else {
                Vec::new()
            };
            let _ = req.reply.try_send((live, clear));
        }

        let depth_stats_out = (depth_touched || cloud_updated).then(|| worker_scene.depth_stats());
        let clear_cols = if want_clear && worker_scene.cloud_count > 0 {
            let cols = worker_scene.extract_observed_clear_columns(clear_origin, clear_ground_z);
            (!cols.is_empty()).then_some(cols)
        } else {
            None
        };

        if snap.is_some() || depth_stats_out.is_some() || clear_cols.is_some() {
            let latest_clear_epoch =
                input_bg.0.lock().unwrap_or_else(|e| e.into_inner()).clear_epoch;
            if latest_clear_epoch == worker_clear_epoch {
                let mut out = output_bg.lock().unwrap_or_else(|e| e.into_inner());
                if let Some(s) = snap {
                    if let Some(old) = out.latest_snap.replace(s) {
                        for bits in [
                            old.inflated_bits,
                            old.measured_bits,
                            old.support_bits,
                            old.obstacle_bits,
                            old.known_free_bits,
                        ] {
                            if let Ok(v) = Arc::try_unwrap(bits) {
                                if v.capacity() > 0 && out.recycle_bins.len() < 10 {
                                    out.recycle_bins.push(v);
                                }
                            }
                        }
                        for cols in [old.support_z_cols, old.obstacle_z_cols] {
                            if let Ok(v) = Arc::try_unwrap(cols) {
                                if out.recycle_col_bins.len() < 6 {
                                    out.recycle_col_bins.push(v);
                                }
                            }
                        }
                        if let Ok(sc) = Arc::try_unwrap(old.support_cache) {
                            if out.recycle_support_caches.len() < 3 {
                                out.recycle_support_caches.push(sc);
                            }
                        }
                    }
                }
                if let Some(ds) = depth_stats_out {
                    out.latest_depth_stats = Some((worker_clear_epoch, ds));
                }
                if let Some(cols) = clear_cols {
                    out.pending_clear_cols = Some((worker_clear_epoch, cols));
                }
            }
        }
    }
}

fn take_for_epoch<T>(slot: &mut Option<(u64, T)>, epoch: u64) -> Option<T> {
    if slot.as_ref().is_some_and(|(ep, _)| *ep == epoch) {
        slot.take().map(|(_, v)| v)
    } else {
        *slot = None;
        None
    }
}

impl AsyncObstacleScene {
    pub fn new(cfg: &NavdConfig) -> Self {
        let worker_scene = ObstacleScene3D::new(cfg);
        let init_meta = worker_scene.local_map.meta();
        let init_depth_stats = worker_scene.depth_stats();
        let depth_ttl_s = cfg.depth_supplement.ttl_s;
        let debug_points_limit = cfg.local_map_debug_points;
        let input = Arc::new((
            Mutex::new(SceneWorkerInput {
                shutdown: false,
                clear_epoch: 0,
                init_pos: None,
                latest_cloud: None,
                latest_depth: None,
                latest_glass: None,
                pending_map_doors: None,
                prune_depth_mono_s: None,
                want_clear_columns: false,
                clear_sensor_origin: [0.0, 0.0, cfg.sensor_offset_z_m],
                clear_ground_z: 0.0,
                sync_plan_req: None,
            }),
            Condvar::new(),
        ));
        let output = Arc::new(Mutex::new(SceneWorkerOutput {
            latest_snap: None,
            latest_depth_stats: None,
            pending_clear_cols: None,
            recycle_bins: Vec::with_capacity(10),
            recycle_col_bins: Vec::with_capacity(6),
            recycle_support_caches: Vec::with_capacity(3),
        }));
        let input_bg = Arc::clone(&input);
        let output_bg = Arc::clone(&output);
        let join = thread::spawn(move || {
            run_scene_worker(worker_scene, input_bg, output_bg, debug_points_limit);
        });

        let mut init_meta_gen = init_meta;
        init_meta_gen.generation = 1;
        Self {
            request_hit_bounds: false,
            hit_bounds: None,
            input,
            output,
            join: Some(join),
            reset_epoch: 0,
            snapshot_gen: 1,
            last_snap_geom_gen: u64::MAX,
            initialized: false,
            meta: init_meta_gen,
            cloud_count: 0,
            last_cloud_mono_s: None,
            dynamic_cluster_count: 0,
            glass_segments: 0,
            glass_sources: (0, 0, 0),
            glass_rev: 0,
            glass_confirmed_segments: Vec::new(),
            glass_confirmed_planes: Vec::new(),
            glass_map_doors: (0, 0),
            nearest_glass_door_m: None,
            live_obstacle_cols: Vec::new(),
            pending_clear_cols: Vec::new(),
            debug_points: Vec::new(),
            depth_stats: init_depth_stats,
            depth_ttl_s,
            grid: SceneGridCache::new(cfg, init_meta.bitmap_bytes),
        }
    }

    fn notify_input(&self, f: impl FnOnce(&mut SceneWorkerInput)) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        f(&mut slot);
        cvar.notify_one();
    }

    pub fn ensure_initialized(&mut self, robot_pos: [f64; 3]) {
        if self.initialized {
            return;
        }
        let res = self.meta.resolution_m.max(1e-3);
        let ox = (robot_pos[0] / res).floor() as i32 - (self.meta.size_x as i32 / 2);
        let oy = (robot_pos[1] / res).floor() as i32 - (self.meta.size_y as i32 / 2);
        let oz = (robot_pos[2] / res).floor() as i32 - (self.meta.size_z as i32 / 2);
        self.meta.min_xyz = [ox as f64 * res, oy as f64 * res, oz as f64 * res];
        self.meta.max_xyz = [
            (ox + self.meta.size_x as i32) as f64 * res,
            (oy + self.meta.size_y as i32) as f64 * res,
            (oz + self.meta.size_z as i32) as f64 * res,
        ];
        self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        self.last_snap_geom_gen = u64::MAX;
        self.meta.generation = self.snapshot_gen;
        self.initialized = true;
        self.grid.last_map_gen = u64::MAX;
        self.notify_input(|slot| slot.init_pos = Some(robot_pos));
    }

    pub fn clear(&mut self) {
        self.reset_epoch = self.reset_epoch.wrapping_add(1).max(1);
        self.request_hit_bounds = false;
        self.hit_bounds = None;
        self.initialized = false;
        self.cloud_count = 0;
        self.last_cloud_mono_s = None;
        self.dynamic_cluster_count = 0;
        self.glass_segments = 0;
        self.glass_sources = (0, 0, 0);
        self.glass_rev = 0;
        self.glass_confirmed_segments.clear();
        self.glass_confirmed_planes.clear();
        self.glass_map_doors = (self.glass_map_doors.0, 0);
        self.meta.occupied_cells = 0;
        self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        self.last_snap_geom_gen = u64::MAX;
        self.meta.generation = self.snapshot_gen;
        self.live_obstacle_cols.clear();
        self.pending_clear_cols.clear();
        self.debug_points.clear();
        self.depth_stats = DepthStats {
            enabled: self.depth_stats.enabled,
            ..DepthStats::default()
        };
        self.grid.clear_buffers(self.meta.bitmap_bytes);
        let reset_epoch = self.reset_epoch;
        self.notify_input(|slot| {
            slot.clear_epoch = reset_epoch;
            slot.init_pos = None;
            slot.latest_cloud = None;
            slot.latest_depth = None;
            slot.latest_glass = None;
            slot.prune_depth_mono_s = None;
            slot.want_clear_columns = false;
        });
        let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
        out.latest_snap = None;
        out.latest_depth_stats = None;
        out.pending_clear_cols = None;
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_cloud_transformed(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: msg::PointCloud2,
        map_body: Option<RigidTransform>,
        map_odom: Option<RigidTransform>,
        now_s: f64,
        mono_s: f64,
    ) {
        self.submit_cloud_transformed_opts(
            sensor_origin,
            cloud,
            map_body,
            map_odom,
            now_s,
            None,
            mono_s,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_cloud_transformed_opts(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: msg::PointCloud2,
        map_body: Option<RigidTransform>,
        map_odom: Option<RigidTransform>,
        now_s: f64,
        sensor_now_s: Option<f64>,
        mono_s: f64,
    ) {
        let refine_hits = std::mem::take(&mut self.request_hit_bounds);
        self.notify_input(|slot| {
            slot.latest_cloud = Some(CloudIngestJob {
                sensor_origin,
                cloud,
                map_body,
                map_odom,
                now_s,
                sensor_now_s,
                mono_s,
                refine_hits,
            });
        });
    }

    pub fn set_map_glass_doors(&self, doors: Vec<([f64; 2], [f64; 2], f64, f64)>) {
        self.notify_input(|slot| {
            slot.pending_map_doors = Some(doors);
        });
    }

    pub fn submit_glass_observation(
        &mut self,
        payload: Vec<u8>,
        fallback_intr: Option<DepthIntrinsics>,
        map_body: RigidTransform,
        mono_s: f64,
    ) {
        self.notify_input(|slot| {
            slot.latest_glass = Some(GlassObsJob {
                payload,
                fallback_intr,
                map_body,
                mono_s,
            });
        });
    }

    pub fn glass_segment_count(&self) -> usize {
        self.glass_segments
    }

    pub fn submit_depth_frame_ex(
        &mut self,
        frame: DepthFrame,
        intr: Option<DepthIntrinsics>,
        map_body: Option<RigidTransform>,
        feed_occupancy: bool,
        mono_s: f64,
    ) {
        self.notify_input(|slot| {
            slot.latest_depth = Some(DepthIngestJob {
                frame,
                intr,
                map_body,
                feed_occupancy,
                mono_s,
            });
        });
    }

    pub fn maybe_prune_depth(&mut self, mono_s: f64) {
        if self.depth_stats.enabled
            && self.depth_stats.confirmed_voxels > 0
            && self
                .depth_stats
                .last_mono_s
                .is_some_and(|t| mono_s >= t && (mono_s - t) > self.depth_ttl_s)
        {
            self.notify_input(|slot| slot.prune_depth_mono_s = Some(mono_s));
        }
    }

    pub fn depth_stats(&self) -> &DepthStats {
        &self.depth_stats
    }

    pub fn request_clear_columns(&mut self, sensor_origin: [f64; 3], ground_z: f64) {
        self.notify_input(|slot| {
            slot.clear_sensor_origin = sensor_origin;
            slot.clear_ground_z = ground_z;
            slot.want_clear_columns = true;
        });
    }

    /// Synchronously extract fresh live obstacle columns and/or observed clear columns from the
    /// worker before enqueuing global planning jobs (bounded wait so control loop cannot stall).
    pub fn flush_plan_columns(
        &mut self,
        sensor_origin: [f64; 3],
        ground_z: f64,
        want_live: bool,
        want_clear: bool,
    ) -> (Vec<[f64; 4]>, Vec<ObservedClearColumn>) {
        if self.cloud_count == 0 || (!want_live && !want_clear) {
            return (Vec::new(), Vec::new());
        }
        let (tx, rx) = mpsc::sync_channel(1);
        self.notify_input(|slot| {
            slot.sync_plan_req = Some(SyncPlanColumnsRequest {
                sensor_origin,
                ground_z,
                want_clear,
                want_live,
                reply: tx,
            });
        });
        match rx.recv_timeout(Duration::from_millis(25)) {
            Ok((live, clear)) => {
                if want_live {
                    self.live_obstacle_cols = live.clone();
                }
                (live, clear)
            }
            Err(_) => (
                if want_live {
                    self.live_obstacle_cols.clone()
                } else {
                    Vec::new()
                },
                Vec::new(),
            ),
        }
    }

    pub fn poll_snapshot(&mut self) -> bool {
        let (snap, depth_stats, clear_cols) = {
            let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
            let snap = out
                .latest_snap
                .take()
                .filter(|s| s.reset_epoch == self.reset_epoch);
            let ds = take_for_epoch(&mut out.latest_depth_stats, self.reset_epoch);
            let cols = take_for_epoch(&mut out.pending_clear_cols, self.reset_epoch);
            (snap, ds, cols)
        };
        if let Some(ds) = depth_stats {
            self.depth_stats = ds;
        }
        if let Some(cols) = clear_cols {
            self.pending_clear_cols = cols;
        }
        let Some(snap) = snap else {
            return false;
        };
        let geom_changed = snap.geom_gen != self.last_snap_geom_gen;
        if geom_changed {
            self.last_snap_geom_gen = snap.geom_gen;
            self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        }
        self.meta = snap.meta;
        self.hit_bounds = if snap.recovery_hit_bounds_ready {
            snap.hit_bounds.clone()
        } else {
            None
        };
        self.grid.hit_bounds = snap.hit_bounds;
        self.meta.generation = self.snapshot_gen;
        self.initialized = true;
        self.cloud_count = snap.cloud_count;
        self.last_cloud_mono_s = snap.last_cloud_mono_s;
        self.dynamic_cluster_count = snap.dynamic_cluster_count;
        let old_inf = std::mem::replace(&mut self.grid.inflated_bits, snap.inflated_bits);
        let old_meas = std::mem::replace(&mut self.grid.measured_bits, snap.measured_bits);
        let old_sup = std::mem::replace(&mut self.grid.support_bits, snap.support_bits);
        let old_obs = std::mem::replace(&mut self.grid.obstacle_bits, snap.obstacle_bits);
        let old_kf = std::mem::replace(&mut self.grid.known_free_bits, snap.known_free_bits);
        let old_sup_cols =
            std::mem::replace(&mut self.grid.support_z_cols, snap.support_z_cols);
        let old_obs_cols =
            std::mem::replace(&mut self.grid.obstacle_z_cols, snap.obstacle_z_cols);
        let old_support_cache =
            std::mem::replace(&mut self.grid.support_cache, snap.support_cache);
        let recycled: [Option<Vec<u8>>; 5] = [
            Arc::try_unwrap(old_inf).ok().filter(|v| v.capacity() > 0),
            Arc::try_unwrap(old_meas).ok(),
            Arc::try_unwrap(old_sup).ok(),
            Arc::try_unwrap(old_obs).ok(),
            Arc::try_unwrap(old_kf).ok(),
        ];
        let recycled_cols: [Option<Vec<u128>>; 2] = [
            Arc::try_unwrap(old_sup_cols).ok(),
            Arc::try_unwrap(old_obs_cols).ok(),
        ];
        let recycled_cache = Arc::try_unwrap(old_support_cache).ok();
        if recycled.iter().any(Option::is_some)
            || recycled_cols.iter().any(Option::is_some)
            || recycled_cache.is_some()
        {
            let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
            for v in recycled.into_iter().flatten() {
                if out.recycle_bins.len() < 10 {
                    out.recycle_bins.push(v);
                }
            }
            for v in recycled_cols.into_iter().flatten() {
                if out.recycle_col_bins.len() < 6 {
                    out.recycle_col_bins.push(v);
                }
            }
            if let Some(sc) = recycled_cache {
                if out.recycle_support_caches.len() < 3 {
                    out.recycle_support_caches.push(sc);
                }
            }
        }
        self.glass_segments = snap.glass_segments;
        self.glass_sources = snap.glass_sources;
        self.glass_rev = snap.glass_rev;
        self.glass_confirmed_segments = snap.glass_confirmed_segments;
        self.glass_confirmed_planes = snap.glass_confirmed_planes;
        self.glass_map_doors = snap.glass_map_doors;
        self.nearest_glass_door_m = snap.nearest_glass_door_m;
        self.grid.predictions = snap.predictions;
        self.grid.last_prediction_mono_s = snap.last_prediction_mono_s;
        self.live_obstacle_cols.clear();
        if let Some(pts) = snap.debug_points {
            self.debug_points = pts;
        }
        if geom_changed {
            self.grid.last_map_gen = u64::MAX;
        }
        true
    }

    pub fn take_observed_clear_columns(&mut self) -> Vec<ObservedClearColumn> {
        std::mem::take(&mut self.pending_clear_cols)
    }

    pub fn live_obstacle_columns(&self) -> Vec<[f64; 4]> {
        if self.cloud_count == 0 {
            return Vec::new();
        }
        if !self.live_obstacle_cols.is_empty() {
            return self.live_obstacle_cols.clone();
        }
        let (tx, rx) = mpsc::sync_channel(1);
        self.notify_input(|slot| {
            slot.sync_plan_req = Some(SyncPlanColumnsRequest {
                sensor_origin: [0.0; 3],
                ground_z: 0.0,
                want_clear: false,
                want_live: true,
                reply: tx,
            });
        });
        rx.recv_timeout(Duration::from_millis(25))
            .map(|(live, _)| live)
            .unwrap_or_default()
    }

    pub fn debug_obstacle_points(&self) -> Vec<[f32; 4]> {
        self.debug_points.clone()
    }

    pub fn cloud_count(&self) -> u64 {
        self.cloud_count
    }

    pub fn last_cloud_mono_s(&self) -> Option<f64> {
        self.last_cloud_mono_s
    }

    pub fn cloud_fresh(&self, mono_s: f64, max_age_s: f64) -> bool {
        self.cloud_count > 0 && self.last_cloud_mono_s.is_some_and(|t| (mono_s - t) <= max_age_s)
    }

    pub fn occupied_cells(&self) -> usize {
        self.meta.occupied_cells
    }

    pub fn generation(&self) -> u64 {
        self.meta.generation
    }

    pub fn voxel_resolution(&self) -> f64 {
        self.meta.resolution_m
    }

    pub fn dynamic_cluster_count(&self) -> usize {
        self.dynamic_cluster_count
    }

    pub fn glass_rev(&self) -> u64 {
        self.glass_rev
    }

    pub fn glass_source_counts(&self) -> (usize, usize, usize) {
        self.glass_sources
    }

    pub fn glass_confirmed_segments(&self) -> &[([f64; 2], [f64; 2], f64)] {
        &self.glass_confirmed_segments
    }

    pub fn glass_confirmed_planes(&self) -> &[([f64; 2], [f64; 2], f64, f64, bool)] {
        &self.glass_confirmed_planes
    }

    pub fn glass_map_door_stats(&self) -> (usize, usize) {
        self.glass_map_doors
    }

    pub fn nearest_glass_door_m(&self) -> Option<f64> {
        self.nearest_glass_door_m
    }

    pub fn predicted_volume_count(&self) -> usize {
        self.grid.predictions.len()
    }

    fn grid_ctx(
        &mut self,
        robot_pos: [f64; 3],
    ) -> (&mut SceneGridCache, LocalMapMeta, Option<LocalMapPackSource<'_>>) {
        self.ensure_initialized(robot_pos);
        (&mut self.grid, self.meta, None)
    }

    fn safety_pack_pos(&self, input: &LtNavFinalEvalInput) -> [f64; 3] {
        input.pose_pos
    }

    pub fn with_recovery_view<R>(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        geofence: &GeofenceStore,
        refine: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.request_hit_bounds = refine;
        let bounds = self.hit_bounds.clone().filter(|_| refine);
        self.ensure_initialized(pos);
        let meta = self.meta;
        self.grid.with_grid_view_opts(
            meta,
            None,
            pos,
            yaw,
            geofence,
            true,
            true,
            false,
            mono_s,
            |view| {
                let next = match (view, bounds.as_deref()) {
                    (Some(v), Some(hb)) => Some(v.with_hit_bounds(hb)),
                    (v, _) => v,
                };
                f(next)
            },
        )
    }
}

impl_scene_grid_methods!(AsyncObstacleScene);
impl_nav_scene_forwarding!(AsyncObstacleScene, |s| Self::generation(s));

impl Drop for AsyncObstacleScene {
    fn drop(&mut self) {
        self.notify_input(|slot| slot.shutdown = true);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}
