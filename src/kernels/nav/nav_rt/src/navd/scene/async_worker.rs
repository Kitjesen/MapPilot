//! Asynchronous 3D LiDAR/depth ingestion worker decoupling map updates from the 100 Hz control loop.

use super::super::*;
use super::grid_cache::{pack_local_map_with_negatives, NavScene, SceneGridCache};
use super::{ObstacleScene3D, ScanGridSnapshot};

struct CloudIngestJob {
    sensor_origin: [f64; 3],
    cloud: msg::PointCloud2,
    map_body: Option<RigidTransform>,
    map_odom: Option<RigidTransform>,
    now_s: f64,
    mono_s: f64,
}

struct DepthIngestJob {
    frame: DepthFrame,
    intr: DepthIntrinsics,
    map_body: RigidTransform,
    mono_s: f64,
}

struct SceneWorkerInput {
    shutdown: bool,
    clear_epoch: u64,
    init_pos: Option<[f64; 3]>,
    latest_cloud: Option<CloudIngestJob>,
    latest_depth: Option<DepthIngestJob>,
    prune_depth_mono_s: Option<f64>,
    mapped_support_path: Option<Arc<Vec<[f64; 3]>>>,
    want_clear_columns: bool,
    clear_sensor_origin: [f64; 3],
    clear_ground_z: f64,
}

struct LiveSceneSnapshot {
    reset_epoch: u64,
    meta: LocalMapMeta,
    cloud_count: u64,
    last_cloud_mono_s: Option<f64>,
    dynamic_cluster_count: usize,
    predictions: Vec<LtScanPrediction>,
    last_prediction_mono_s: f64,
    inflated_bits: Arc<Vec<u8>>,
    measured_bits: Arc<Vec<u8>>,
    live_obstacle_cols: Vec<[f64; 4]>,
    debug_points: Vec<[f32; 4]>,
}

struct SceneWorkerOutput {
    latest_snap: Option<LiveSceneSnapshot>,
    latest_depth_stats: Option<(u64, DepthStats)>,
    pending_clear_cols: Option<(u64, Vec<ObservedClearColumn>)>,
}

/// Asynchronous wrapper around `ObstacleScene3D` that keeps 3D LiDAR ingestion,
/// `MotionLayer` clustering, and bitmap packing off the 100 Hz control loop.
pub struct AsyncObstacleScene {
    input: Arc<(Mutex<SceneWorkerInput>, Condvar)>,
    output: Arc<Mutex<SceneWorkerOutput>>,
    join: Option<JoinHandle<()>>,
    reset_epoch: u64,
    initialized: bool,
    meta: LocalMapMeta,
    cloud_count: u64,
    last_cloud_mono_s: Option<f64>,
    dynamic_cluster_count: usize,
    live_obstacle_cols: Vec<[f64; 4]>,
    pending_clear_cols: Vec<ObservedClearColumn>,
    debug_points: Vec<[f32; 4]>,
    last_submitted_path: Vec<[f64; 3]>,
    depth_stats: DepthStats,
    depth_ttl_s: f64,
    pub(crate) grid: SceneGridCache,
}

impl AsyncObstacleScene {
    pub fn new(cfg: &NavdConfig) -> Self {
        let mut worker_scene = ObstacleScene3D::new(cfg);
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
                prune_depth_mono_s: None,
                mapped_support_path: None,
                want_clear_columns: false,
                clear_sensor_origin: [0.0, 0.0, cfg.sensor_offset_z_m],
                clear_ground_z: 0.0,
            }),
            Condvar::new(),
        ));
        let output = Arc::new(Mutex::new(SceneWorkerOutput {
            latest_snap: None,
            latest_depth_stats: None,
            pending_clear_cols: None,
        }));
        let input_bg = Arc::clone(&input);
        let output_bg = Arc::clone(&output);

        let join = thread::spawn(move || {
            let mut worker_clear_epoch = 0u64;
            loop {
                let (
                    clear_ep,
                    init_pos,
                    cloud_job,
                    depth_job,
                    prune_depth_mono_s,
                    mapped_path,
                    want_clear,
                    clear_origin,
                    clear_ground_z,
                ) = {
                    let (lock, cvar) = &*input_bg;
                    let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
                    while !slot.shutdown
                        && slot.clear_epoch == worker_clear_epoch
                        && slot.init_pos.is_none()
                        && slot.latest_cloud.is_none()
                        && slot.latest_depth.is_none()
                        && slot.prune_depth_mono_s.is_none()
                        && slot.mapped_support_path.is_none()
                        && !slot.want_clear_columns
                    {
                        slot = cvar.wait(slot).unwrap_or_else(|e| e.into_inner());
                    }
                    if slot.shutdown {
                        break;
                    }
                    let ce = slot.clear_epoch;
                    let ip = slot.init_pos.take();
                    let cj = slot.latest_cloud.take();
                    let dj = slot.latest_depth.take();
                    let pd = slot.prune_depth_mono_s.take();
                    let mp = slot.mapped_support_path.take();
                    let wc = slot.want_clear_columns;
                    slot.want_clear_columns = false;
                    let co = slot.clear_sensor_origin;
                    let cg = slot.clear_ground_z;
                    (ce, ip, cj, dj, pd, mp, wc, co, cg)
                };

                if clear_ep > worker_clear_epoch {
                    worker_scene.clear();
                    worker_clear_epoch = clear_ep;
                }
                if let Some(pos) = init_pos {
                    worker_scene.ensure_initialized(pos);
                }
                let mut path_updated = false;
                if let Some(mp) = mapped_path {
                    worker_scene.set_mapped_support_path(&mp);
                    path_updated = true;
                }
                let cloud_updated = cloud_job.is_some();
                if let Some(job) = cloud_job {
                    worker_scene.ingest_cloud_transformed(
                        job.sensor_origin,
                        &job.cloud,
                        job.map_body.as_ref(),
                        job.map_odom.as_ref(),
                        job.now_s,
                        job.mono_s,
                    );
                }
                let mut depth_touched = false;
                let mut depth_changed = false;
                if let Some(job) = depth_job {
                    depth_touched = true;
                    depth_changed |= worker_scene.ingest_depth_frame(
                        &job.frame,
                        &job.intr,
                        &job.map_body,
                        job.mono_s,
                    );
                }
                if let Some(p_mono) = prune_depth_mono_s {
                    depth_touched = true;
                    depth_changed |= worker_scene.prune_depth(p_mono);
                }

                let snap = if (cloud_updated || depth_changed || init_pos.is_some() || path_updated)
                    && worker_scene.initialized
                {
                    let meta = worker_scene.local_map.meta();
                    let mut inf = vec![0u8; meta.bitmap_bytes];
                    let mut meas = vec![0u8; meta.bitmap_bytes];
                    pack_local_map_with_negatives(
                        &mut worker_scene.local_map,
                        worker_scene.cloud_count,
                        worker_scene.last_ground_z,
                        worker_scene.last_robot_xy,
                        &worker_scene.mapped_support_path,
                        worker_scene.support_height_m,
                        worker_scene.depth_filter.confirmed_points(),
                        &mut inf,
                        &mut meas,
                    );
                    let live_obstacle_cols = worker_scene.live_obstacle_columns();
                    let debug_points = if debug_points_limit > 0 {
                        worker_scene.sample_debug_obstacle_points(
                            worker_scene.last_sensor_origin,
                            debug_points_limit,
                        )
                    } else {
                        Vec::new()
                    };
                    Some(LiveSceneSnapshot {
                        reset_epoch: worker_clear_epoch,
                        meta,
                        cloud_count: worker_scene.cloud_count,
                        last_cloud_mono_s: worker_scene.last_cloud_mono_s,
                        dynamic_cluster_count: worker_scene.dynamic_cluster_count,
                        predictions: worker_scene.grid.predictions.clone(),
                        last_prediction_mono_s: worker_scene.grid.last_prediction_mono_s,
                        inflated_bits: Arc::new(inf),
                        measured_bits: Arc::new(meas),
                        live_obstacle_cols,
                        debug_points,
                    })
                } else {
                    None
                };
                let depth_stats_out = (depth_touched || cloud_updated)
                    .then(|| worker_scene.depth_stats());

                let clear_cols = if want_clear && worker_scene.cloud_count > 0 {
                    let cols =
                        worker_scene.extract_observed_clear_columns(clear_origin, clear_ground_z);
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
                            out.latest_snap = Some(s);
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
        });

        Self {
            input,
            output,
            join: Some(join),
            reset_epoch: 0,
            initialized: false,
            meta: init_meta,
            cloud_count: 0,
            last_cloud_mono_s: None,
            dynamic_cluster_count: 0,
            live_obstacle_cols: Vec::new(),
            pending_clear_cols: Vec::new(),
            debug_points: Vec::new(),
            last_submitted_path: Vec::new(),
            depth_stats: init_depth_stats,
            depth_ttl_s,
            grid: SceneGridCache::new(cfg, init_meta.bitmap_bytes),
        }
    }

    pub fn set_mapped_support_path(&mut self, path: &[[f64; 3]]) {
        if self.last_submitted_path.as_slice() == path {
            return;
        }
        self.last_submitted_path.clear();
        self.last_submitted_path.extend_from_slice(path);
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.mapped_support_path = Some(Arc::new(path.to_vec()));
        if self.initialized {
            cvar.notify_one();
        }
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
        self.meta.generation = self.meta.generation.wrapping_add(1);
        self.initialized = true;
        self.grid.last_map_gen = u64::MAX;
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.init_pos = Some(robot_pos);
        cvar.notify_one();
    }

    pub fn clear(&mut self) {
        self.reset_epoch = self.reset_epoch.wrapping_add(1).max(1);
        self.initialized = false;
        self.cloud_count = 0;
        self.last_cloud_mono_s = None;
        self.dynamic_cluster_count = 0;
        self.meta.occupied_cells = 0;
        self.meta.generation = self.meta.generation.wrapping_add(1);
        self.live_obstacle_cols.clear();
        self.pending_clear_cols.clear();
        self.debug_points.clear();
        self.last_submitted_path.clear();
        self.depth_stats = DepthStats {
            enabled: self.depth_stats.enabled,
            ..DepthStats::default()
        };
        self.grid.clear_buffers(self.meta.bitmap_bytes);
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.clear_epoch = self.reset_epoch;
            slot.init_pos = None;
            slot.latest_cloud = None;
            slot.latest_depth = None;
            slot.prune_depth_mono_s = None;
            slot.mapped_support_path = None;
            slot.want_clear_columns = false;
            cvar.notify_one();
        }
        let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
        out.latest_snap = None;
        out.latest_depth_stats = None;
        out.pending_clear_cols = None;
    }

    pub fn submit_cloud_transformed(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: msg::PointCloud2,
        map_body: Option<RigidTransform>,
        map_odom: Option<RigidTransform>,
        now_s: f64,
        mono_s: f64,
    ) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.latest_cloud = Some(CloudIngestJob {
            sensor_origin,
            cloud,
            map_body,
            map_odom,
            now_s,
            mono_s,
        });
        cvar.notify_one();
    }

    pub fn submit_depth_frame(
        &mut self,
        frame: DepthFrame,
        intr: DepthIntrinsics,
        map_body: RigidTransform,
        mono_s: f64,
    ) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.latest_depth = Some(DepthIngestJob {
            frame,
            intr,
            map_body,
            mono_s,
        });
        cvar.notify_one();
    }

    pub fn maybe_prune_depth(&mut self, mono_s: f64) {
        if self.depth_stats.enabled
            && self.depth_stats.confirmed_voxels > 0
            && self
                .depth_stats
                .last_mono_s
                .is_some_and(|t| mono_s >= t && (mono_s - t) > self.depth_ttl_s)
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.prune_depth_mono_s = Some(mono_s);
            cvar.notify_one();
        }
    }

    pub fn depth_stats(&self) -> &DepthStats {
        &self.depth_stats
    }

    pub fn request_clear_columns(&mut self, sensor_origin: [f64; 3], ground_z: f64) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.clear_sensor_origin = sensor_origin;
        slot.clear_ground_z = ground_z;
        slot.want_clear_columns = true;
        cvar.notify_one();
    }

    pub fn poll_snapshot(&mut self) -> bool {
        let (snap, depth_stats, clear_cols) = {
            let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
            let snap = out
                .latest_snap
                .take()
                .filter(|s| s.reset_epoch == self.reset_epoch);
            let ds = if out
                .latest_depth_stats
                .as_ref()
                .is_some_and(|(ep, _)| *ep == self.reset_epoch)
            {
                out.latest_depth_stats.take().map(|(_, ds)| ds)
            } else {
                out.latest_depth_stats = None;
                None
            };
            let cols = if out
                .pending_clear_cols
                .as_ref()
                .is_some_and(|(ep, _)| *ep == self.reset_epoch)
            {
                out.pending_clear_cols.take().map(|(_, c)| c)
            } else {
                out.pending_clear_cols = None;
                None
            };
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
        self.meta = snap.meta;
        self.initialized = true;
        self.cloud_count = snap.cloud_count;
        self.last_cloud_mono_s = snap.last_cloud_mono_s;
        self.dynamic_cluster_count = snap.dynamic_cluster_count;
        self.grid.inflated_bits = snap.inflated_bits;
        self.grid.measured_bits = snap.measured_bits;
        self.grid.predictions = snap.predictions;
        self.grid.last_prediction_mono_s = snap.last_prediction_mono_s;
        self.live_obstacle_cols = snap.live_obstacle_cols;
        self.debug_points = snap.debug_points;
        self.grid.last_map_gen = u64::MAX;
        true
    }

    pub fn take_observed_clear_columns(&mut self) -> Vec<ObservedClearColumn> {
        std::mem::take(&mut self.pending_clear_cols)
    }

    pub fn live_obstacle_columns(&self) -> Vec<[f64; 4]> {
        self.live_obstacle_cols.clone()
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

    pub fn predicted_volume_count(&self) -> usize {
        self.grid.predictions.len()
    }

    pub fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.ensure_initialized(robot_pos);
        self.grid.with_grid_view(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            false,
            0.0,
            f,
        )
    }

    pub fn with_predicted_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.ensure_initialized(robot_pos);
        self.grid.with_grid_view(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            true,
            mono_s,
            f,
        )
    }

    pub fn path_segment_blocked(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
    ) -> bool {
        self.ensure_initialized(robot_pos);
        self.grid.path_segment_blocked(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            false,
            0.0,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn path_segment_blocked_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool {
        self.ensure_initialized(robot_pos);
        self.grid.path_segment_blocked(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            true,
            mono_s,
        )
    }

    pub fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>> {
        self.ensure_initialized(robot_pos);
        self.grid.plan_local_detour(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            target,
            geofence,
            false,
            0.0,
        )
    }

    pub fn plan_local_detour_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        self.ensure_initialized(robot_pos);
        self.grid.plan_local_detour(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            target,
            geofence,
            true,
            mono_s,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn plan_scan_spline(
        &mut self,
        planner: &mut ScanLocalPlanner,
        pos: [f64; 3],
        yaw: f64,
        measured_body_vel: LtNavTwist,
        reference_path: &[[f64; 3]],
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        acceptance_radius_m: f64,
        height_tolerance_m: f64,
        max_vel: f64,
        max_acc: f64,
        now_s: f64,
        geofence: &GeofenceStore,
    ) -> ScanPlanOutcome {
        self.ensure_initialized(pos);
        self.grid.plan_scan_spline(
            self.meta,
            None,
            planner,
            pos,
            yaw,
            measured_body_vel,
            reference_path,
            goal_xyz,
            goal_yaw,
            align_terminal_yaw,
            acceptance_radius_m,
            height_tolerance_m,
            max_vel,
            max_acc,
            now_s,
            geofence,
        )
    }

    pub fn snapshot_scan_grid(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        geofence: &GeofenceStore,
        now_s: f64,
    ) -> ScanGridSnapshot {
        self.ensure_initialized(pos);
        self.grid
            .snapshot_scan_grid(self.meta, None, pos, yaw, geofence, now_s)
    }

    pub fn check_scan_spline_collision(
        &mut self,
        planner: &mut ScanLocalPlanner,
        pos: [f64; 3],
        yaw: f64,
        now_s: f64,
        geofence: &GeofenceStore,
    ) -> Option<f64> {
        self.ensure_initialized(pos);
        self.grid
            .check_scan_spline_collision(self.meta, None, planner, pos, yaw, now_s, geofence)
    }

    pub fn evaluate_safety(
        &mut self,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
    ) -> LtNavCmdSafetyDecision {
        self.ensure_initialized(input.pose_pos);
        self.grid.evaluate_safety(
            self.meta,
            None,
            input,
            geofence,
            enforce_autonomy_braking,
            mono_s,
        )
    }
}

impl NavScene for AsyncObstacleScene {
    fn map_generation(&self) -> u64 {
        Self::generation(self)
    }

    fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        Self::with_grid_view(self, robot_pos, robot_yaw, geofence, allow_boundary_departure, f)
    }

    fn with_predicted_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        Self::with_predicted_grid_view(
            self,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            mono_s,
            f,
        )
    }

    fn path_segment_blocked(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
    ) -> bool {
        Self::path_segment_blocked(
            self,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
        )
    }

    fn path_segment_blocked_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool {
        Self::path_segment_blocked_at(
            self,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            mono_s,
        )
    }

    fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>> {
        Self::plan_local_detour(self, robot_pos, robot_yaw, target, geofence)
    }

    fn plan_local_detour_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        Self::plan_local_detour_at(self, robot_pos, robot_yaw, target, geofence, mono_s)
    }
}

impl Drop for AsyncObstacleScene {
    fn drop(&mut self) {
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.shutdown = true;
            cvar.notify_one();
        }
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}
