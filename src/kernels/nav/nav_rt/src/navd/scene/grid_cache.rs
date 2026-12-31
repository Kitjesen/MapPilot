//! Shared ScanGrid cache, 3D surface-layer packing, and local 3D detour/safety queries.

use super::*;

pub(crate) struct LocalMapPackSource<'a> {
    pub(crate) local_map: &'a mut LocalObstacleMap,
    pub(crate) robot_pos: [f64; 3],
    pub(crate) surface_cfg: LocalSurfaceConfig,
    pub(crate) classifier: &'a mut LocalSurfaceClassifier,
    pub(crate) scratch_raw_meas: &'a mut Vec<u8>,
    pub(crate) scratch_meas_cols: &'a mut Vec<u128>,
    pub(crate) scratch_kf_cols: &'a mut Vec<u128>,
    pub(crate) scratch_rf_cols: &'a mut Vec<u128>,
    pub(crate) depth_points: &'a [[f64; 3]],
    pub(crate) glass_points: &'a [[f64; 3]],
    pub(crate) overlay_rev: u64,
}

pub(super) fn invalidate_support_cache(cache: &mut SupportSurfaceCache) {
    cache.sx = 0;
    cache.sy = 0;
    cache.sz = 0;
    cache.primary.clear();
    cache.extra_layers.clear();
    cache.extra_spans.clear();
    cache.kf_z_cols.clear();
    cache.obs_block4_z.clear();
    cache.has_kf = false;
}

// Check whether any occupied voxel or known-free ray exists strictly below `drop_z_max`
// (sub-ground void/cliff evidence distinguishing real 3D terrain drops from floating-wall clouds).
pub(super) fn has_subground_void_evidence_cols(
    meta: LocalMapMeta,
    meas_cols: &[u128],
    kf_cols: &[u128],
    drop_z_max: f64,
) -> bool {
    if !drop_z_max.is_finite() || meta.resolution_m <= 0.0 || meta.size_z == 0 {
        return false;
    }
    let iz_raw = ((drop_z_max - meta.min_xyz[2]) / meta.resolution_m - 0.5).floor() as isize;
    if iz_raw < 0 {
        return false;
    }
    let max_iz = (iz_raw as usize).min(meta.size_z - 1).min(127);
    let z_mask = u128::MAX >> (127 - max_iz);
    let plane = meta.size_x.saturating_mul(meta.size_y);
    meas_cols.iter().take(plane).any(|&c| (c & z_mask) != 0)
        || kf_cols.iter().take(plane).any(|&c| (c & z_mask) != 0)
}

// Return whether the bitmaps include virtual overlays absent from LiDAR hit bounds.
// Skips legacy 3D morphological inflation on all classified 3D surface scenes, subground-void
// scenes, and empty scenes; only lazily packs `inf` when a non-empty scan has neither floor
// support nor subground void (e.g. dark floorless surfaces or floating-obstacle-only scans).
#[allow(clippy::too_many_arguments)]
pub(super) fn pack_local_map_with_overlays(
    local_map: &mut LocalObstacleMap,
    classifier: &mut LocalSurfaceClassifier,
    scratch_raw_meas: &mut Vec<u8>,
    scratch_meas_cols: &mut Vec<u128>,
    scratch_kf_cols: &mut Vec<u128>,
    scratch_rf_cols: &mut Vec<u128>,
    surface_cfg: LocalSurfaceConfig,
    robot_pos: [f64; 3],
    depth_points: &[[f64; 3]],
    glass_points: &[[f64; 3]],
    inf: &mut Vec<u8>,
    meas: &mut [u8],
    sup: &mut Vec<u8>,
    obs: &mut Vec<u8>,
    kf: &mut Vec<u8>,
    sup_cols: &mut Vec<u128>,
    obs_cols: &mut Vec<u128>,
) -> bool {
    let meta = local_map.meta();
    local_map.pack_measured(meas);
    let has_overlay = !depth_points.is_empty() || !glass_points.is_empty();
    let plane = meta.size_x.saturating_mul(meta.size_y);
    let req_bytes = plane.saturating_mul(meta.size_z).div_ceil(8);
    let can_classify = meta.size_x > 0
        && meta.size_y > 0
        && meta.size_z > 0
        && meta.size_z <= 128
        && meta.resolution_m.is_finite()
        && meta.resolution_m > 0.0
        && req_bytes > 0
        && meta.bitmap_bytes >= req_bytes
        && meas.len() >= meta.bitmap_bytes;

    if meta.occupied_cells == 0 && !has_overlay {
        inf.clear();
        if can_classify {
            sup.resize(meta.bitmap_bytes, 0);
            sup.fill(0);
            obs.resize(meta.bitmap_bytes, 0);
            obs.fill(0);
            kf.resize(meta.bitmap_bytes, 0);
            kf.fill(0);
            sup_cols.resize(plane, 0);
            sup_cols.fill(0);
            obs_cols.resize(plane, 0);
            obs_cols.fill(0);
        } else {
            sup.clear();
            obs.clear();
            kf.clear();
            sup_cols.clear();
            obs_cols.clear();
        }
        return false;
    }

    let has_layers = if !can_classify {
        sup.clear();
        obs.clear();
        kf.clear();
        sup_cols.clear();
        obs_cols.clear();
        false
    } else {
        sup.resize(meta.bitmap_bytes, 0);
        obs.resize(meta.bitmap_bytes, 0);
        local_map.pack_z_cols_u128(scratch_meas_cols, scratch_kf_cols);
        if !depth_points.is_empty() {
            let _ = local_map.overlay_points_measured(
                depth_points,
                meas,
                Some(scratch_meas_cols.as_mut_slice()),
            );
        }
        local_map.pack_ray_free_z_cols_u128(scratch_rf_cols);
        let ok = classifier.classify_with_prior_cols_z_rf(
            meta.size_x,
            meta.size_y,
            meta.size_z,
            meta.resolution_m,
            meta.min_xyz,
            scratch_meas_cols,
            scratch_kf_cols,
            scratch_rf_cols,
            robot_pos,
            surface_cfg,
            None,
            |lx, ly, lz| local_map.hit_z_bounds_m(lx, ly, lz),
            sup,
            obs,
        );
        if ok {
            kf.resize(meta.bitmap_bytes, 0);
            local_map.pack_known_free(kf);
            sup_cols.resize(plane, 0);
            sup_cols.copy_from_slice(&classifier.sup_cols()[..plane]);
            obs_cols.resize(plane, 0);
            obs_cols.copy_from_slice(&classifier.obs_cols()[..plane]);
            true
        } else if has_subground_void_evidence_cols(
            meta,
            scratch_meas_cols,
            scratch_kf_cols,
            robot_pos[2] - surface_cfg.support_height_m - 0.15,
        ) {
            kf.resize(meta.bitmap_bytes, 0);
            local_map.pack_known_free(kf);
            sup.fill(0);
            obs.copy_from_slice(&meas[..meta.bitmap_bytes]);
            sup_cols.resize(plane, 0);
            sup_cols.fill(0);
            obs_cols.resize(plane, 0);
            obs_cols.copy_from_slice(&scratch_meas_cols[..plane]);
            true
        } else {
            sup.clear();
            obs.clear();
            kf.clear();
            sup_cols.clear();
            obs_cols.clear();
            false
        }
    };

    if has_layers {
        inf.clear();
        if !glass_points.is_empty() {
            scratch_raw_meas.resize(meas.len(), 0);
            scratch_raw_meas.fill(0);
            let _ = local_map.overlay_points_measured(glass_points, scratch_raw_meas, None);
            let n_bytes = meas.len().min(obs.len()).min(sup.len());
            for i in 0..n_bytes {
                let g = scratch_raw_meas[i];
                if g == 0 {
                    continue;
                }
                meas[i] |= g;
                obs[i] |= g;
                sup[i] &= !g;
                let mut bits = g;
                while bits != 0 {
                    let b = bits.trailing_zeros() as usize;
                    bits &= bits - 1;
                    let lin = (i << 3) + b;
                    let iz = lin / plane;
                    let col = lin - iz * plane;
                    if iz < meta.size_z && col < plane {
                        let zbit = 1u128 << iz;
                        obs_cols[col] |= zbit;
                        sup_cols[col] &= !zbit;
                    }
                }
            }
        }
    } else {
        inf.resize(meta.bitmap_bytes, 0);
        local_map.pack_inflated(inf);
        if !depth_points.is_empty() {
            let _ = local_map.overlay_points(depth_points, inf, meas);
        }
        if !glass_points.is_empty() {
            let _ = local_map.overlay_points(glass_points, inf, meas);
        }
    }
    has_overlay
}

pub(crate) struct SceneGridCache {
    pub(crate) check_obstacle: bool,
    pub(crate) cylinder_radius_m: f64,
    pub(crate) cylinder_offset_m: f64,
    pub(super) turn_half_extents_m: Option<[f64; 2]>,
    pub(super) body_profile: BodyProfile3d,
    pub(crate) clearance_below_m: f64,
    pub(crate) clearance_above_m: f64,
    pub(crate) heading_align_rad: f64,
    pub(crate) max_yaw_rate_rad_s: f64,
    pub(crate) inflated_bits: Arc<Vec<u8>>,
    pub(crate) measured_bits: Arc<Vec<u8>>,
    pub(crate) support_bits: Arc<Vec<u8>>,
    pub(crate) obstacle_bits: Arc<Vec<u8>>,
    pub(crate) known_free_bits: Arc<Vec<u8>>,
    pub(crate) support_z_cols: Arc<Vec<u128>>,
    pub(crate) obstacle_z_cols: Arc<Vec<u128>>,
    pub(crate) support_cache: Arc<SupportSurfaceCache>,
    pub(crate) hit_bounds: Option<Arc<NavTerrain>>,
    pub(crate) predictions: Vec<LtScanPrediction>,
    pub(crate) last_motion_stamp_s: f64,
    pub(crate) last_prediction_mono_s: f64,
    pub(crate) cached_grid: Option<ScanGrid>,
    pub(crate) dyn_astar: Option<DynAStar>,
    pub(super) dyn_astar_pool_res: f64,
    pub(crate) last_map_gen: u64,
    pub(crate) last_geofence_rev: u64,
    pub(crate) last_overlay_rev: u64,
}

impl SceneGridCache {
    pub(crate) fn new(cfg: &NavdConfig, init_bitmap_bytes: usize) -> Self {
        let res = cfg.obstacle_voxel_size_m.clamp(0.04, 0.20);
        Self {
            check_obstacle: cfg.check_obstacle,
            cylinder_radius_m: cfg.collision_cylinder_radius_m,
            cylinder_offset_m: cfg.collision_cylinder_offset_m,
            turn_half_extents_m: cfg.turn_half_extents_m,
            body_profile: cfg.body_profile_3d(),
            clearance_below_m: cfg.collision_clearance_below_m,
            clearance_above_m: cfg.collision_clearance_above_m,
            heading_align_rad: cfg.heading_align_enter_rad,
            max_yaw_rate_rad_s: cfg.max_yaw_rate_rad_s,
            inflated_bits: Arc::new(Vec::new()),
            measured_bits: Arc::new(vec![0u8; init_bitmap_bytes]),
            support_bits: Arc::new(Vec::new()),
            obstacle_bits: Arc::new(Vec::new()),
            known_free_bits: Arc::new(Vec::new()),
            support_z_cols: Arc::new(Vec::new()),
            obstacle_z_cols: Arc::new(Vec::new()),
            support_cache: Arc::new(SupportSurfaceCache::new()),
            hit_bounds: None,
            predictions: Vec::new(),
            last_motion_stamp_s: -1.0,
            last_prediction_mono_s: -10.0,
            cached_grid: None,
            dyn_astar: None,
            dyn_astar_pool_res: res,
            last_map_gen: u64::MAX,
            last_geofence_rev: u64::MAX,
            last_overlay_rev: u64::MAX,
        }
    }

    pub(crate) fn clear_buffers(&mut self, bitmap_bytes: usize) {
        self.predictions.clear();
        self.last_prediction_mono_s = -10.0;
        Arc::make_mut(&mut self.inflated_bits).clear();
        let meas_buf = Arc::make_mut(&mut self.measured_bits);
        meas_buf.clear();
        meas_buf.resize(bitmap_bytes, 0);
        for bits in [
            &mut self.support_bits,
            &mut self.obstacle_bits,
            &mut self.known_free_bits,
        ] {
            Arc::make_mut(bits).clear();
        }
        Arc::make_mut(&mut self.support_z_cols).clear();
        Arc::make_mut(&mut self.obstacle_z_cols).clear();
        invalidate_support_cache(Arc::make_mut(&mut self.support_cache));
        self.hit_bounds = None;
        self.cached_grid = None;
        self.last_map_gen = u64::MAX;
        self.last_geofence_rev = u64::MAX;
        self.last_overlay_rev = u64::MAX;
    }

    pub(crate) fn view_grid<'a>(&'a self, grid: &'a ScanGrid) -> ScanGridView<'a> {
        let view = grid.view(ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        });
        if self.support_bits.is_empty() || self.obstacle_bits.is_empty() {
            view
        } else {
            let v = view
                .with_surface_layers(
                    self.support_bits.as_slice(),
                    self.obstacle_bits.as_slice(),
                    self.known_free_bits.as_slice(),
                )
                .with_surface_layer_cols(
                    self.support_z_cols.as_slice(),
                    self.obstacle_z_cols.as_slice(),
                );
            if self.support_cache.is_valid_for(grid)
                && (self.support_cache.aabb_min_z - grid.aabb_min()[2]).abs() <= 1e-9
            {
                v.with_support_cache(&self.support_cache)
            } else {
                v
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn refresh_grid(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        include_predictions: bool,
        mono_s: f64,
    ) {
        let gf_rev = geofence.no_go_revision();
        let overlay_rev = pack_source.as_ref().map_or(self.last_overlay_rev, |s| s.overlay_rev);
        let pred_age = if include_predictions && !self.predictions.is_empty() {
            (mono_s - self.last_prediction_mono_s).max(0.0)
        } else {
            0.0
        };
        let pred_horizon = if include_predictions
            && !self.predictions.is_empty()
            && pred_age <= DYNAMIC_PREDICTION_HORIZON_S
        {
            DYNAMIC_PREDICTION_HORIZON_S
        } else {
            0.0
        };
        let active_preds: &[LtScanPrediction] = if pred_horizon > 0.0 {
            &self.predictions
        } else {
            &[]
        };

        if self.cached_grid.is_some()
            && self.last_map_gen == meta.generation
            && self.last_geofence_rev == gf_rev
            && self.last_overlay_rev == overlay_rev
        {
            if let Some(grid) = self.cached_grid.as_mut() {
                grid.update_dynamic_state(
                    robot_pos,
                    robot_yaw,
                    allow_boundary_departure,
                    pred_age,
                    pred_horizon,
                    active_preds,
                );
            }
            return;
        }

        let mut pack_source = pack_source;
        let mut repacked = false;
        if let Some(src) = pack_source.as_mut() {
            let inf = Arc::make_mut(&mut self.inflated_bits);
            let meas = Arc::make_mut(&mut self.measured_bits);
            let sup = Arc::make_mut(&mut self.support_bits);
            let obs = Arc::make_mut(&mut self.obstacle_bits);
            let kf = Arc::make_mut(&mut self.known_free_bits);
            let sup_cols = Arc::make_mut(&mut self.support_z_cols);
            let obs_cols = Arc::make_mut(&mut self.obstacle_z_cols);
            meas.resize(meta.bitmap_bytes, 0);
            let _ = pack_local_map_with_overlays(
                src.local_map,
                src.classifier,
                src.scratch_raw_meas,
                src.scratch_meas_cols,
                src.scratch_kf_cols,
                src.scratch_rf_cols,
                src.surface_cfg,
                src.robot_pos,
                src.depth_points,
                src.glass_points,
                inf,
                meas,
                sup,
                obs,
                kf,
                sup_cols,
                obs_cols,
            );
            self.hit_bounds = src
                .local_map
                .build_terrain_with_overlays(src.depth_points, src.glass_points)
                .map(Arc::new);
            repacked = true;
        }

        let scan_cfg = make_scan_grid_cfg(
            self.check_obstacle,
            allow_boundary_departure,
            meta.resolution_m,
            self.cylinder_offset_m,
            self.cylinder_radius_m,
            self.clearance_below_m,
            self.clearance_above_m,
            self.heading_align_rad,
            self.max_yaw_rate_rad_s,
            robot_pos,
            robot_yaw,
            pred_age,
            pred_horizon,
            meta.size_x,
            meta.size_y,
            meta.size_z,
            meta.min_xyz,
            meta.max_xyz,
        );
        let grid = ScanGrid::from_parts(
            &scan_cfg,
            geofence.scan_no_go_boxes(),
            active_preds.to_vec(),
        )
        .with_turn_box(self.turn_half_extents_m)
        .with_body_profile(self.body_profile);
        if repacked {
            let sc = Arc::make_mut(&mut self.support_cache);
            if !self.support_bits.is_empty() && !self.obstacle_bits.is_empty() {
                let kf_cols = pack_source
                    .as_ref()
                    .map_or(&[][..], |src| src.classifier.kf_cols());
                sc.rebuild_into_with_kf_cols(
                    &grid,
                    self.support_z_cols.as_slice(),
                    self.obstacle_z_cols.as_slice(),
                    kf_cols,
                );
                if let Some(hb) = self.hit_bounds.as_deref() {
                    sc.refine_with_hit_bounds(&grid, hb);
                }
            } else {
                invalidate_support_cache(sc);
            }
        }
        self.cached_grid = Some(grid);
        self.last_map_gen = meta.generation;
        self.last_geofence_rev = gf_rev;
        self.last_overlay_rev = overlay_rev;
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn with_grid_view<R>(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        include_predictions: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.with_grid_view_opts(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            include_predictions,
            false,
            mono_s,
            f,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn with_grid_view_opts<R>(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        include_predictions: bool,
        use_hit_bounds: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.refresh_grid(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            include_predictions,
            mono_s,
        );
        let view = self.cached_grid.as_ref().map(|g| {
            let v = self.view_grid(g);
            match self.hit_bounds.as_deref().filter(|_| use_hit_bounds) {
                Some(hb) => v.with_hit_bounds(hb),
                None => v,
            }
        });
        f(view)
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn path_segment_blocked(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        include_predictions: bool,
        mono_s: f64,
    ) -> bool {
        if !self.check_obstacle || waypoints.is_empty() || cursor >= waypoints.len() {
            return false;
        }
        let support_height_m = self.body_profile.support_height_m;
        self.with_grid_view(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            geofence,
            false,
            include_predictions,
            mono_s,
            |view| {
                let Some(g) = view else {
                    return false;
                };
                let mut prev = robot_pos;
                let mut accum = 0.0;
                for &wp in &waypoints[cursor..] {
                    let seg_xy = (wp[0] - prev[0]).hypot(wp[1] - prev[1]);
                    let seg_z = (wp[2] - prev[2]).abs();
                    if seg_z > seg_xy + 0.25 {
                        return true;
                    }
                    let seg_3d = seg_xy.hypot(seg_z);
                    if seg_3d > 1e-4 {
                        let yaw = if seg_xy > 1e-4 {
                            (wp[1] - prev[1]).atan2(wp[0] - prev[0])
                        } else {
                            robot_yaw
                        };
                        let end = if accum + seg_3d > lookahead_m {
                            let frac = ((lookahead_m - accum) / seg_3d).clamp(0.0, 1.0);
                            [
                                prev[0] + frac * (wp[0] - prev[0]),
                                prev[1] + frac * (wp[1] - prev[1]),
                                prev[2] + frac * (wp[2] - prev[2]),
                            ]
                        } else {
                            wp
                        };
                        let end_xy = (end[0] - prev[0]).hypot(end[1] - prev[1]);
                        let seg_pitch = if end_xy > 1e-4 {
                            (end[2] - prev[2]).atan2(end_xy)
                        } else {
                            0.0
                        };
                        let has_layers =
                            g.has_surface_layers() && g.grid.body_profile().is_some();
                        let mut seg_blocked = false;
                        let mut left_grid = false;
                        let is_sloped = end_xy > 1e-4 && (end[2] - prev[2]).abs() > 0.04;
                        if has_layers {
                            let samples = (end_xy / 0.10).ceil().max(1.0) as usize;
                            for i in 0..=samples {
                                let t = i as f64 / samples as f64;
                                let p = [
                                    prev[0] + t * (end[0] - prev[0]),
                                    prev[1] + t * (end[1] - prev[1]),
                                    prev[2] + t * (end[2] - prev[2]),
                                ];
                                let sup_q = g.query_4wheel_support_pitched(
                                    [p[0], p[1]],
                                    yaw,
                                    p[2],
                                    seg_pitch,
                                );
                                let (pz, pp, pr) = match sup_q {
                                    SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
                                    _ => (p[2], seg_pitch, 0.0),
                                };
                                let occ =
                                    g.full_body_occupancy_3d([p[0], p[1], pz], yaw, pp, pr);
                                if occ < 0 {
                                    left_grid = true;
                                    break;
                                }
                                // Synthetic sloped straight-line previews interpolate Z above flat
                                // approach floor; check classified obstacle_bits on sloped spans
                                // while keeping strict drop-off veto on flat spans.
                                if occ > 0 || (!is_sloped && matches!(sup_q, SupportQuery::Blocked))
                                {
                                    seg_blocked = true;
                                    break;
                                }
                            }
                        } else if !g.bits.inflated.is_empty() {
                            let occ = g.inflate_occupancy_segment(prev, yaw, end, yaw);
                            if occ > 0 {
                                seg_blocked = true;
                            } else if occ < 0 {
                                left_grid = true;
                            }
                        } else if g.grid.no_go_sweep(prev, yaw, end, yaw) {
                            seg_blocked = true;
                        }
                        if seg_blocked
                            || (include_predictions
                                && g.prediction_intersects_surface(
                                    prev,
                                    yaw,
                                    end,
                                    yaw,
                                    seg_pitch,
                                    support_height_m,
                                ))
                        {
                            return true;
                        }
                        if left_grid {
                            break;
                        }
                        accum += seg_3d;
                        if accum >= lookahead_m {
                            break;
                        }
                    }
                    prev = wp;
                }
                false
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn plan_local_detour_with_budget(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        include_predictions: bool,
        mono_s: f64,
        max_expansions: i32,
        timeout_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        let dist = (target[0] - robot_pos[0]).hypot(target[1] - robot_pos[1]);
        if !dist.is_finite() || dist < 0.25 {
            return None;
        }
        self.refresh_grid(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            geofence,
            true,
            include_predictions,
            mono_s,
        );
        let use_predictions = include_predictions
            && !self.predictions.is_empty()
            && (mono_s - self.last_prediction_mono_s).max(0.0) <= DYNAMIC_PREDICTION_HORIZON_S;
        let step_size = if use_predictions {
            (meta.resolution_m * 2.0).max(0.10)
        } else {
            (meta.resolution_m * 3.0).clamp(0.15, 0.20)
        };
        let mut dyn_astar = self.dyn_astar.take();
        let pool_res = self.dyn_astar_pool_res;
        let out = self.cached_grid.as_ref().and_then(|grid_ref| {
            let view = self.view_grid(grid_ref);
            let support_h = self.body_profile.support_height_m;
            let line_yaw = (target[1] - robot_pos[1]).atan2(target[0] - robot_pos[0]);
            let detected_pitch = if support_h > 0.05 {
                view.estimate_forward_pitch(robot_pos, line_yaw, support_h)
            } else {
                0.0
            };
            let stair_slope = support_h > 0.05
                && ((target[2] - robot_pos[2]).abs() > 0.10 || detected_pitch.abs() > 0.08);
            let slope_pitch = if (target[2] - robot_pos[2]).abs() > 0.10 && support_h > 0.05 {
                (target[2] - robot_pos[2]).atan2(dist.max(1e-4))
            } else if detected_pitch.abs() > 0.08 {
                detected_pitch
            } else {
                0.0
            };
            let has_layers = view.has_surface_layers() && view.grid.body_profile().is_some();
            let pose_occ = |p: [f64; 3], yaw: f64| -> i32 {
                let occ = if has_layers {
                    match view.query_4wheel_support_pitched([p[0], p[1]], yaw, p[2], slope_pitch) {
                        SupportQuery::Supported(sp) => view.full_body_occupancy_3d(
                            [p[0], p[1], sp.base_z],
                            yaw,
                            sp.pitch,
                            sp.roll,
                        ),
                        SupportQuery::Unobserved => {
                            view.full_body_occupancy_3d(p, yaw, slope_pitch, 0.0)
                        }
                        SupportQuery::Blocked => 1,
                    }
                } else if !view.bits.inflated.is_empty() {
                    view.cylinder_occupancy(p, yaw)
                } else {
                    i32::from(view.grid.no_go_pose(p, yaw, 0.0))
                };
                if occ != 0 {
                    occ
                } else if use_predictions
                    && if stair_slope {
                        view.prediction_intersects_surface(p, yaw, p, yaw, slope_pitch, support_h)
                    } else {
                        view.prediction_intersects(p, yaw, p, yaw)
                    }
                {
                    1
                } else {
                    0
                }
            };
            let soft_cost = |p: [f64; 3]| -> f64 {
                if !has_layers || stair_slope {
                    return 1.0;
                }
                match view.query_4wheel_support_pitched([p[0], p[1]], robot_yaw, p[2], slope_pitch)
                {
                    SupportQuery::Supported(sp) => {
                        if view.has_step_deviation([p[0], p[1]], robot_yaw, sp, p[2]) {
                            5.0
                        } else {
                            1.0
                        }
                    }
                    SupportQuery::Unobserved | SupportQuery::Blocked => 5.0,
                }
            };
            // Direct unobstructed corridor fast-path avoids allocating the ~1.6 MB DynAStar pool.
            let steps = (dist / step_size).ceil().max(1.0) as usize;
            let mut direct_clear = true;
            for k in 1..=steps {
                let t = (k as f64) / (steps as f64);
                let p = [
                    robot_pos[0] + t * (target[0] - robot_pos[0]),
                    robot_pos[1] + t * (target[1] - robot_pos[1]),
                    robot_pos[2] + t * (target[2] - robot_pos[2]),
                ];
                if pose_occ(p, line_yaw) != 0 || (has_layers && soft_cost(p) > 1.0) {
                    direct_clear = false;
                    break;
                }
            }
            if direct_clear {
                let n_wp = (dist / 0.35).ceil().max(1.0) as usize;
                let mut out = Vec::with_capacity(n_wp + 1);
                for k in 0..=n_wp {
                    let t = (k as f64) / (n_wp as f64);
                    out.push([
                        robot_pos[0] + t * (target[0] - robot_pos[0]),
                        robot_pos[1] + t * (target[1] - robot_pos[1]),
                        robot_pos[2] + t * (target[2] - robot_pos[2]),
                    ]);
                }
                return Some(out);
            }
            let astar = dyn_astar.get_or_insert_with(|| {
                let mut d = DynAStar::new();
                d.init_pool(search_pool_size(pool_res));
                d
            });
            let status = if use_predictions || stair_slope || has_layers {
                astar.search_fn_with_budget_and_cost(
                    step_size,
                    robot_pos,
                    target,
                    max_expansions,
                    timeout_s,
                    &pose_occ,
                    None,
                    has_layers.then_some(&soft_cost as &dyn Fn([f64; 3]) -> f64),
                )
            } else {
                astar.search_with_grid_budget(
                    step_size,
                    robot_pos,
                    target,
                    max_expansions,
                    timeout_s,
                    view,
                )
            };
            if status != LT_SCAN_ASTAR_SUCCESS {
                return None;
            }
            let raw = astar.path();
            if raw.len() < 2 {
                return None;
            }
            let mut out = Vec::with_capacity(raw.len().min(64));
            out.push(robot_pos);
            let mut last = robot_pos;
            for &pt in raw.iter().skip(1) {
                if (pt[0] - last[0]).hypot(pt[1] - last[1]) >= 0.25 {
                    out.push(pt);
                    last = pt;
                }
            }
            let raw_end = *raw.last().unwrap();
            let prev_pt = if (target[0] - raw_end[0]).hypot(target[1] - raw_end[1]) > 1e-3 {
                raw_end
            } else {
                raw[raw.len() - 2]
            };
            let (tdx, tdy) = (target[0] - prev_pt[0], target[1] - prev_pt[1]);
            let target_yaw = if tdx * tdx + tdy * tdy > 1e-6 {
                tdy.atan2(tdx)
            } else {
                robot_yaw
            };
            let final_pt = if pose_occ(target, target_yaw) == 0 {
                target
            } else {
                raw_end
            };
            if out
                .last()
                .is_none_or(|p| (p[0] - final_pt[0]).hypot(p[1] - final_pt[1]) > 0.08)
            {
                out.push(final_pt);
            }
            Some(out)
        });
        self.dyn_astar = dyn_astar;
        out
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn evaluate_safety_pitched(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> LtNavCmdSafetyDecision {
        // Dynamic obstacle predictions belong to final braking/safety evaluation (scan/README.md).
        self.refresh_grid(
            meta,
            pack_source,
            input.pose_pos,
            input.pose_yaw,
            geofence,
            input.recovery_escaping != 0,
            true,
            mono_s,
        );
        let use_hb = input.params.is_autonomy != 0 && input.params.operator_takeover == 0;
        let hb_opt = if use_hb { self.hit_bounds.as_deref() } else { None };
        let view = self.cached_grid.as_ref().map(|g| {
            let v = self.view_grid(g);
            if let Some(hb) = hb_opt {
                v.with_hit_bounds(hb)
            } else {
                v
            }
        });
        let eff_pitch = if input.has_pose != 0 {
            view.as_ref().map_or(pose_pitch, |g| {
                estimate_cmd_stair_pitch(
                    g,
                    input.pose_pos,
                    input.pose_yaw,
                    input.command,
                    input.measured,
                    pose_pitch,
                    support_height_m,
                )
            })
        } else {
            pose_pitch
        };
        let mut eval_in = *input;
        eval_in.params.enforce_autonomy_braking = u8::from(enforce_autonomy_braking);
        evaluate_final_safety_with_grid_pitched(
            &eval_in,
            view.as_ref(),
            eff_pitch,
            support_height_m,
        )
    }
}
