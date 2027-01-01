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

#[derive(Default)]
struct PendingWork {
    init_pos: Option<[f64; 3]>,
    latest_cloud: Option<CloudIngestJob>,
    latest_depth: Option<DepthIngestJob>,
    latest_glass: Option<GlassObsJob>,
    pending_map_doors: Option<Vec<([f64; 2], [f64; 2], f64, f64)>>,
    prune_depth_mono_s: Option<f64>,
    clear_req: Option<([f64; 3], f64)>,
    sync_plan_req: Option<SyncPlanColumnsRequest>,
}

impl PendingWork {
    fn any(&self) -> bool {
        self.init_pos.is_some()
            || self.latest_cloud.is_some()
            || self.latest_depth.is_some()
            || self.latest_glass.is_some()
            || self.pending_map_doors.is_some()
            || self.prune_depth_mono_s.is_some()
            || self.clear_req.is_some()
            || self.sync_plan_req.is_some()
    }
}

#[derive(Default)]
struct SceneWorkerInput {
    shutdown: bool,
    clear_epoch: u64,
    work: PendingWork,
}

struct LiveSceneSnapshot {
    reset_epoch: u64,
    geom_gen: u64,
    hit_bounds: Option<Arc<NavTerrain>>,
    meta: LocalMapMeta,
    telemetry: SceneTelemetry,
    predictions: Vec<LtScanPrediction>,
    last_prediction_mono_s: f64,
    bits: [Arc<Vec<u8>>; 5],
    cols: [Arc<Vec<u128>>; 2],
    support_cache: Arc<SupportSurfaceCache>,
    debug_points: Option<Vec<[f32; 4]>>,
}

#[derive(Default)]
struct SceneWorkerOutput {
    latest_snap: Option<LiveSceneSnapshot>,
    latest_depth_stats: Option<(u64, DepthStats)>,
    pending_clear_cols: Option<(u64, Vec<ObservedClearColumn>)>,
    recycle_bins: Vec<Vec<u8>>,
    recycle_col_bins: Vec<Vec<u128>>,
    recycle_support_caches: Vec<SupportSurfaceCache>,
}

fn recycle_buffers(
    out: &mut SceneWorkerOutput,
    bits: [Arc<Vec<u8>>; 5],
    cols: [Arc<Vec<u128>>; 2],
    support_cache: Arc<SupportSurfaceCache>,
) {
    for b in bits {
        if let Ok(v) = Arc::try_unwrap(b) {
            if v.capacity() > 0 && out.recycle_bins.len() < 10 {
                out.recycle_bins.push(v);
            }
        }
    }
    for c in cols {
        if let Ok(v) = Arc::try_unwrap(c) {
            if out.recycle_col_bins.len() < 6 {
                out.recycle_col_bins.push(v);
            }
        }
    }
    if let Ok(sc) = Arc::try_unwrap(support_cache) {
        if out.recycle_support_caches.len() < 3 {
            out.recycle_support_caches.push(sc);
        }
    }
}

/// Asynchronous wrapper around `ObstacleScene3D` that keeps 3D LiDAR ingestion,
/// `MotionLayer` clustering, and bitmap packing off the control loop.
pub struct AsyncObstacleScene {
    input: Arc<(Mutex<SceneWorkerInput>, Condvar)>,
    output: Arc<Mutex<SceneWorkerOutput>>,
    join: Option<JoinHandle<()>>,
    reset_epoch: u64,
    snapshot_gen: u64,
    last_snap_geom_gen: u64,
    initialized: bool,
    meta: LocalMapMeta,
    telemetry: SceneTelemetry,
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
        let (clear_ep, work) = {
            let (lock, cvar) = &*input_bg;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            while !slot.shutdown && slot.clear_epoch == worker_clear_epoch && !slot.work.any() {
                slot = cvar.wait(slot).unwrap_or_else(|e| e.into_inner());
            }
            if slot.shutdown {
                break;
            }
            (slot.clear_epoch, std::mem::take(&mut slot.work))
        };

        if clear_ep > worker_clear_epoch {
            worker_scene.clear();
            worker_clear_epoch = clear_ep;
            last_debug_sample_at = None;
            last_obs_bits = None;
        }
        if let Some(pos) = work.init_pos {
            worker_scene.ensure_initialized(pos);
        }
        let cloud_updated = work.latest_cloud.is_some();
        if let Some(job) = work.latest_cloud {
            worker_scene.ingest_cloud_transformed_with_sensor_clock(
                job.sensor_origin, &job.cloud, job.map_body.as_ref(), job.map_odom.as_ref(),
                job.now_s, job.sensor_now_s, job.mono_s,
            );
        }
        let mut glass_changed = false;
        if let Some(doors) = work.pending_map_doors {
            worker_scene.set_map_glass_doors(&doors);
            glass_changed = true;
        }
        if let Some(job) = work.latest_glass {
            glass_changed = worker_scene.ingest_glass_observation_json(
                &job.payload, job.fallback_intr, job.map_body, job.mono_s,
            );
        }
        let (mut depth_touched, mut depth_changed) = (false, false);
        if let Some(job) = work.latest_depth {
            depth_touched |= job.feed_occupancy;
            depth_changed |= worker_scene.ingest_depth_frame_ex(
                &job.frame, job.intr.as_ref(), job.map_body.as_ref(), job.feed_occupancy, job.mono_s,
            );
        }
        if let Some(p_mono) = work.prune_depth_mono_s {
            depth_touched = true;
            depth_changed |= worker_scene.prune_depth(p_mono);
        }

        let want_snap = (cloud_updated || depth_changed || glass_changed || work.init_pos.is_some())
            && worker_scene.initialized;
        let epoch_current = !want_snap
            || input_bg.0.lock().unwrap_or_else(|e| e.into_inner()).clear_epoch == worker_clear_epoch;
        let snap = if want_snap && epoch_current {
            let (mut bits, mut cols, mut support_cache) = {
                let mut out = output_bg.lock().unwrap_or_else(|e| e.into_inner());
                (
                    std::array::from_fn(|i| {
                        if i == 0 { Vec::new() } else { out.recycle_bins.pop().unwrap_or_default() }
                    }),
                    std::array::from_fn(|_| out.recycle_col_bins.pop().unwrap_or_default()),
                    out.recycle_support_caches.pop().unwrap_or_default(),
                )
            };
            let robot_pos = [
                worker_scene.last_robot_xy[0],
                worker_scene.last_robot_xy[1],
                worker_scene.last_robot_z,
            ];
            let [b0, b1, b2, b3, b4] = &mut bits;
            let [c0, c1] = &mut cols;
            let (meta, hit_bounds) = worker_scene.pack_into_buffers(
                robot_pos, [b0, b1, b2, b3, b4], [c0, c1], &mut support_cache,
            );
            let debug_points = if debug_points_limit > 0
                && last_debug_sample_at.is_none_or(|t| t.elapsed() >= Duration::from_millis(500))
            {
                last_debug_sample_at = Some(std::time::Instant::now());
                Some(worker_scene.sample_debug_obstacle_points(
                    worker_scene.last_sensor_origin, debug_points_limit,
                ))
            } else {
                None
            };
            let bits_arc = bits.map(Arc::new);
            last_obs_bits = (!bits_arc[3].is_empty()).then(|| Arc::clone(&bits_arc[3]));
            Some(LiveSceneSnapshot {
                reset_epoch: worker_clear_epoch,
                geom_gen: worker_scene.map_generation(),
                hit_bounds,
                meta,
                telemetry: worker_scene.telemetry(),
                predictions: worker_scene.predictions.clone(),
                last_prediction_mono_s: worker_scene.last_prediction_mono_s,
                bits: bits_arc,
                cols: cols.map(Arc::new),
                support_cache: Arc::new(support_cache),
                debug_points,
            })
        } else {
            None
        };

        if let Some(req) = work.sync_plan_req {
            let live = if req.want_live && worker_scene.cloud_count > 0 {
                worker_scene.live_obstacle_columns_with_mask(last_obs_bits.as_deref().map(Vec::as_slice))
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
        let clear_cols = work
            .clear_req
            .filter(|_| worker_scene.cloud_count > 0)
            .map(|(origin, gz)| worker_scene.extract_observed_clear_columns(origin, gz))
            .filter(|cols| !cols.is_empty());

        if snap.is_some() || depth_stats_out.is_some() || clear_cols.is_some() {
            let latest_ep = input_bg.0.lock().unwrap_or_else(|e| e.into_inner()).clear_epoch;
            if latest_ep == worker_clear_epoch {
                let mut out = output_bg.lock().unwrap_or_else(|e| e.into_inner());
                if let Some(s) = snap {
                    if let Some(old) = out.latest_snap.replace(s) {
                        recycle_buffers(&mut out, old.bits, old.cols, old.support_cache);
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
        let mut init_meta = worker_scene.local_map.meta();
        let init_depth_stats = worker_scene.depth_stats();
        let debug_points_limit = cfg.local_map_debug_points;
        let input = Arc::new((Mutex::new(SceneWorkerInput::default()), Condvar::new()));
        let output = Arc::new(Mutex::new(SceneWorkerOutput::default()));
        let (input_bg, output_bg) = (Arc::clone(&input), Arc::clone(&output));
        let join = thread::spawn(move || {
            run_scene_worker(worker_scene, input_bg, output_bg, debug_points_limit);
        });
        init_meta.generation = 1;
        Self {
            input,
            output,
            join: Some(join),
            reset_epoch: 0,
            snapshot_gen: 1,
            last_snap_geom_gen: u64::MAX,
            initialized: false,
            meta: init_meta,
            telemetry: SceneTelemetry::default(),
            live_obstacle_cols: Vec::new(),
            pending_clear_cols: Vec::new(),
            debug_points: Vec::new(),
            depth_stats: init_depth_stats,
            depth_ttl_s: cfg.depth_supplement.ttl_s,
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
        self.notify_input(|slot| slot.work.init_pos = Some(robot_pos));
    }

    pub fn clear(&mut self) {
        self.reset_epoch = self.reset_epoch.wrapping_add(1).max(1);
        self.initialized = false;
        let map_doors = self.telemetry.glass_map_doors.0;
        self.telemetry = SceneTelemetry {
            glass_map_doors: (map_doors, 0),
            ..SceneTelemetry::default()
        };
        self.meta.occupied_cells = 0;
        self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        self.last_snap_geom_gen = u64::MAX;
        self.meta.generation = self.snapshot_gen;
        self.live_obstacle_cols.clear();
        self.pending_clear_cols.clear();
        self.debug_points.clear();
        self.depth_stats = DepthStats { enabled: self.depth_stats.enabled, ..DepthStats::default() };
        self.grid.clear_buffers(self.meta.bitmap_bytes);
        let reset_epoch = self.reset_epoch;
        self.notify_input(|slot| {
            slot.clear_epoch = reset_epoch;
            let doors = slot.work.pending_map_doors.take();
            let sync_req = slot.work.sync_plan_req.take();
            slot.work = PendingWork { pending_map_doors: doors, sync_plan_req: sync_req, ..Default::default() };
        });
        let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
        out.latest_snap = None;
        out.latest_depth_stats = None;
        out.pending_clear_cols = None;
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
        self.notify_input(|slot| {
            slot.work.latest_cloud = Some(CloudIngestJob {
                sensor_origin, cloud, map_body, map_odom, now_s, sensor_now_s, mono_s,
            });
        });
    }

    pub fn set_map_glass_doors(&self, doors: Vec<([f64; 2], [f64; 2], f64, f64)>) {
        self.notify_input(|slot| slot.work.pending_map_doors = Some(doors));
    }

    pub fn submit_glass_observation(
        &mut self,
        payload: Vec<u8>,
        fallback_intr: Option<DepthIntrinsics>,
        map_body: RigidTransform,
        mono_s: f64,
    ) {
        self.notify_input(|slot| {
            slot.work.latest_glass = Some(GlassObsJob { payload, fallback_intr, map_body, mono_s });
        });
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
            slot.work.latest_depth = Some(DepthIngestJob { frame, intr, map_body, feed_occupancy, mono_s });
        });
    }

    pub fn maybe_prune_depth(&mut self, mono_s: f64) {
        if self.depth_stats.enabled
            && self.depth_stats.confirmed_voxels > 0
            && self.depth_stats.last_mono_s.is_some_and(|t| mono_s >= t && (mono_s - t) > self.depth_ttl_s)
        {
            self.notify_input(|slot| slot.work.prune_depth_mono_s = Some(mono_s));
        }
    }

    pub fn request_clear_columns(&mut self, sensor_origin: [f64; 3], ground_z: f64) {
        self.notify_input(|slot| slot.work.clear_req = Some((sensor_origin, ground_z)));
    }

    fn request_plan_columns(
        &self,
        sensor_origin: [f64; 3],
        ground_z: f64,
        want_live: bool,
        want_clear: bool,
    ) -> Option<(Vec<[f64; 4]>, Vec<ObservedClearColumn>)> {
        let (tx, rx) = mpsc::sync_channel(1);
        self.notify_input(|slot| {
            slot.work.sync_plan_req = Some(SyncPlanColumnsRequest {
                sensor_origin, ground_z, want_clear, want_live, reply: tx,
            });
        });
        rx.recv_timeout(Duration::from_millis(25)).ok()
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
        if self.telemetry.cloud_count == 0 || (!want_live && !want_clear) {
            return (Vec::new(), Vec::new());
        }
        match self.request_plan_columns(sensor_origin, ground_z, want_live, want_clear) {
            Some((live, clear)) => {
                if want_live {
                    self.live_obstacle_cols = live.clone();
                }
                (live, clear)
            }
            None => (
                if want_live { self.live_obstacle_cols.clone() } else { Vec::new() },
                Vec::new(),
            ),
        }
    }

    pub fn poll_snapshot(&mut self) -> bool {
        let (snap, depth_stats, clear_cols) = {
            let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
            let snap = out.latest_snap.take().filter(|s| s.reset_epoch == self.reset_epoch);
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
        self.meta.generation = self.snapshot_gen;
        self.initialized = true;
        self.telemetry = snap.telemetry;
        let (old_bits, old_cols, old_sc) =
            self.grid.swap_buffers(snap.bits, snap.cols, snap.support_cache, snap.hit_bounds);
        {
            let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
            recycle_buffers(&mut out, old_bits, old_cols, old_sc);
        }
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
        if self.telemetry.cloud_count == 0 {
            return Vec::new();
        }
        if !self.live_obstacle_cols.is_empty() {
            return self.live_obstacle_cols.clone();
        }
        self.request_plan_columns([0.0; 3], 0.0, true, false)
            .map(|(live, _)| live)
            .unwrap_or_default()
    }

    pub fn telemetry(&self) -> &SceneTelemetry { &self.telemetry }
    pub fn depth_stats(&self) -> &DepthStats { &self.depth_stats }
    pub fn debug_obstacle_points(&self) -> Vec<[f32; 4]> { self.debug_points.clone() }
    pub fn cloud_count(&self) -> u64 { self.telemetry.cloud_count }
    pub fn last_cloud_mono_s(&self) -> Option<f64> { self.telemetry.last_cloud_mono_s }
    pub fn cloud_fresh(&self, mono_s: f64, max_age_s: f64) -> bool {
        self.telemetry.cloud_count > 0
            && self.telemetry.last_cloud_mono_s.is_some_and(|t| (mono_s - t) <= max_age_s)
    }
    pub fn occupied_cells(&self) -> usize { self.meta.occupied_cells }
    pub fn generation(&self) -> u64 { self.meta.generation }
    pub fn voxel_resolution(&self) -> f64 { self.meta.resolution_m }
    pub fn predicted_volume_count(&self) -> usize { self.grid.predictions.len() }

    fn sync_grid(&mut self, robot_pos: [f64; 3]) -> (&mut SceneGridCache, LocalMapMeta) {
        self.ensure_initialized(robot_pos);
        (&mut self.grid, self.meta)
    }

    fn eval_pack_pos(&self, input: &LtNavFinalEvalInput) -> [f64; 3] {
        input.pose_pos
    }
}

delegate_scene_grid_queries!(AsyncObstacleScene, |s: &AsyncObstacleScene| s.generation());

impl Drop for AsyncObstacleScene {
    fn drop(&mut self) {
        self.notify_input(|slot| slot.shutdown = true);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}
