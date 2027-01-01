//! Shared ScanGrid cache, 3D surface-layer packing, and local 3D detour/safety queries.

use super::*;

pub(crate) const BIT_INF: usize = 0;
pub(crate) const BIT_MEAS: usize = 1;
pub(crate) const BIT_SUP: usize = 2;
pub(crate) const BIT_OBS: usize = 3;
pub(crate) const BIT_KF: usize = 4;
pub(crate) const COL_SUP: usize = 0;
pub(crate) const COL_OBS: usize = 1;

#[derive(Clone, Copy)]
pub(super) struct ScanGridParams {
    pub(super) check_obstacle: bool,
    pub(super) cylinder_radius_m: f64,
    pub(super) cylinder_offset_m: f64,
    pub(super) body_profile: BodyProfile3d,
    pub(super) clearance_below_m: f64,
    pub(super) clearance_above_m: f64,
    pub(super) dyn_astar_pool_res: f64,
}

impl ScanGridParams {
    pub(super) fn from_cfg(cfg: &NavdConfig) -> Self {
        Self {
            check_obstacle: cfg.check_obstacle,
            cylinder_radius_m: cfg.collision_cylinder_radius_m,
            cylinder_offset_m: cfg.collision_cylinder_offset_m,
            body_profile: cfg.body_profile_3d(),
            clearance_below_m: cfg.collision_clearance_below_m,
            clearance_above_m: cfg.collision_clearance_above_m,
            dyn_astar_pool_res: cfg.obstacle_voxel_size_m.clamp(0.04, 0.20),
        }
    }

    pub(super) fn scan_grid_cfg(
        &self,
        meta: LocalMapMeta,
        allow_boundary_departure: bool,
        pred_age: f64,
        pred_horizon: f64,
    ) -> LtScanGridConfig {
        LtScanGridConfig {
            valid: 1,
            check_obstacle: u8::from(self.check_obstacle),
            collision_valid: 1,
            allow_boundary_departure: u8::from(allow_boundary_departure),
            cylinder_offset: self.cylinder_offset_m,
            cylinder_radius: self.cylinder_radius_m,
            clearance_below: self.clearance_below_m,
            clearance_above: self.clearance_above_m,
            prediction_age_s: pred_age,
            prediction_horizon_s: pred_horizon,
            size_x: meta.size_x as i32,
            size_y: meta.size_y as i32,
            size_z: meta.size_z as i32,
            resolution: meta.resolution_m,
            aabb_min: meta.min_xyz,
            aabb_max: meta.max_xyz,
        }
    }
}

fn pose_3d_occupancy(
    view: &ScanGridView<'_>,
    p: [f64; 3],
    yaw: f64,
    pitch: f64,
    has_layers: bool,
    reject_dropoff: bool,
) -> i32 {
    if has_layers {
        let sup_q = view.query_4wheel_support_pitched([p[0], p[1]], yaw, p[2], pitch);
        let (pz, pp, pr) = match sup_q {
            SupportQuery::Supported(sp) => (sp.base_z, sp.pitch, sp.roll),
            _ => (p[2], pitch, 0.0),
        };
        let occ = view.full_body_occupancy_3d([p[0], p[1], pz], yaw, pp, pr);
        if occ < 0 {
            occ
        } else {
            i32::from(occ > 0 || (reject_dropoff && matches!(sup_q, SupportQuery::Blocked)))
        }
    } else if !view.bits.inflated.is_empty() {
        view.cylinder_occupancy(p, yaw)
    } else {
        i32::from(view.grid.no_go_pose(p, yaw, 0.0))
    }
}

// Return whether the bitmaps include virtual overlays absent from LiDAR hit bounds.
// Always emits classified 3D surface layers on any valid 3D grid (sz <= 128); when a
// floorless scan has no classified ground support, emits `sup = 0, obs = meas` so
// full-body 3D OBB collision and known-free drop-off checks stay authoritative everywhere.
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
    bits: [&mut Vec<u8>; 5],
    cols: [&mut Vec<u128>; 2],
) -> bool {
    let [inf, meas, sup, obs, kf] = bits;
    let [sup_cols, obs_cols] = cols;
    let meta = local_map.meta();
    local_map.pack_measured(meas);
    let has_overlay = !depth_points.is_empty() || !glass_points.is_empty();
    let plane = meta.size_x.saturating_mul(meta.size_y);
    let req_bytes = plane.saturating_mul(meta.size_z).div_ceil(8);
    let can_classify = meta.size_x > 0
        && meta.size_y > 0
        && (1..=128).contains(&meta.size_z)
        && meta.resolution_m.is_finite()
        && meta.resolution_m > 0.0
        && req_bytes > 0
        && meta.bitmap_bytes >= req_bytes
        && meas.len() >= meta.bitmap_bytes;

    if !can_classify {
        for b in [&mut *sup, &mut *obs, &mut *kf] {
            b.clear();
        }
        sup_cols.clear();
        obs_cols.clear();
        if meta.occupied_cells == 0 && !has_overlay {
            inf.clear();
            scratch_kf_cols.clear();
            return false;
        }
        inf.resize(meta.bitmap_bytes, 0);
        local_map.pack_inflated(inf);
        for pts in [depth_points, glass_points] {
            if !pts.is_empty() {
                let _ = local_map.overlay_points(pts, inf, meas);
            }
        }
        return has_overlay;
    }

    inf.clear();
    if meta.occupied_cells == 0 && !has_overlay {
        for b in [&mut *sup, &mut *obs, &mut *kf] {
            b.resize(meta.bitmap_bytes, 0);
            b.fill(0);
        }
        for c in [&mut *sup_cols, &mut *obs_cols, &mut *scratch_kf_cols] {
            c.resize(plane, 0);
            c.fill(0);
        }
        return false;
    }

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
        meta.size_x, meta.size_y, meta.size_z, meta.resolution_m, meta.min_xyz,
        scratch_meas_cols, scratch_kf_cols, scratch_rf_cols, robot_pos, surface_cfg, None,
        |lx, ly, lz| local_map.hit_z_bounds_m(lx, ly, lz),
        sup, obs,
    );
    kf.resize(meta.bitmap_bytes, 0);
    local_map.pack_known_free(kf);
    sup_cols.resize(plane, 0);
    obs_cols.resize(plane, 0);
    if ok {
        sup_cols.copy_from_slice(&classifier.sup_cols()[..plane]);
        obs_cols.copy_from_slice(&classifier.obs_cols()[..plane]);
    } else {
        sup.fill(0);
        obs.copy_from_slice(&meas[..meta.bitmap_bytes]);
        sup_cols.fill(0);
        obs_cols.copy_from_slice(&scratch_meas_cols[..plane]);
    }
    if !glass_points.is_empty() {
        scratch_raw_meas.resize(meas.len(), 0);
        scratch_raw_meas.fill(0);
        let _ = local_map.overlay_points_measured(glass_points, scratch_raw_meas, None);
        let n_bytes = meas.len().min(obs.len()).min(sup.len());
        for i in 0..n_bytes {
            let mut m = scratch_raw_meas[i];
            if m == 0 {
                continue;
            }
            meas[i] |= m;
            obs[i] |= m;
            sup[i] &= !m;
            while m != 0 {
                let b = m.trailing_zeros() as usize;
                m &= m - 1;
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
    has_overlay
}

pub(crate) struct SceneGridCache {
    pub(super) params: ScanGridParams,
    pub(crate) bits: [Arc<Vec<u8>>; 5],
    pub(crate) cols: [Arc<Vec<u128>>; 2],
    pub(crate) support_cache: Arc<SupportSurfaceCache>,
    pub(crate) hit_bounds: Option<Arc<NavTerrain>>,
    pub(crate) predictions: Vec<LtScanPrediction>,
    pub(crate) last_prediction_mono_s: f64,
    pub(crate) cached_grid: Option<ScanGrid>,
    pub(crate) dyn_astar: Option<DynAStar>,
    pub(crate) last_map_gen: u64,
    pub(crate) last_geofence_rev: u64,
    pub(super) packed_gen: u64,
    pub(super) packed_overlay_rev: u64,
}

impl SceneGridCache {
    pub(crate) fn new(cfg: &NavdConfig, init_bitmap_bytes: usize) -> Self {
        Self::from_params(ScanGridParams::from_cfg(cfg), init_bitmap_bytes)
    }

    pub(super) fn from_params(params: ScanGridParams, init_bitmap_bytes: usize) -> Self {
        Self {
            params,
            bits: std::array::from_fn(|i| {
                Arc::new(if i == BIT_MEAS { vec![0u8; init_bitmap_bytes] } else { Vec::new() })
            }),
            cols: std::array::from_fn(|_| Arc::new(Vec::new())),
            support_cache: Arc::new(SupportSurfaceCache::new()),
            hit_bounds: None,
            predictions: Vec::new(),
            last_prediction_mono_s: -10.0,
            cached_grid: None,
            dyn_astar: None,
            last_map_gen: u64::MAX,
            last_geofence_rev: u64::MAX,
            packed_gen: u64::MAX,
            packed_overlay_rev: u64::MAX,
        }
    }

    pub(super) fn swap_buffers(
        &mut self,
        bits: [Arc<Vec<u8>>; 5],
        cols: [Arc<Vec<u128>>; 2],
        support_cache: Arc<SupportSurfaceCache>,
        hit_bounds: Option<Arc<NavTerrain>>,
    ) -> ([Arc<Vec<u8>>; 5], [Arc<Vec<u128>>; 2], Arc<SupportSurfaceCache>) {
        self.hit_bounds = hit_bounds;
        (
            std::mem::replace(&mut self.bits, bits),
            std::mem::replace(&mut self.cols, cols),
            std::mem::replace(&mut self.support_cache, support_cache),
        )
    }

    pub(crate) fn clear_buffers(&mut self, bitmap_bytes: usize) {
        self.predictions.clear();
        self.last_prediction_mono_s = -10.0;
        for (i, b) in self.bits.iter_mut().enumerate() {
            let v = Arc::make_mut(b);
            v.clear();
            if i == BIT_MEAS {
                v.resize(bitmap_bytes, 0);
            }
        }
        for c in &mut self.cols {
            Arc::make_mut(c).clear();
        }
        Arc::make_mut(&mut self.support_cache).clear();
        self.hit_bounds = None;
        self.cached_grid = None;
        self.last_map_gen = u64::MAX;
        self.last_geofence_rev = u64::MAX;
        self.packed_gen = u64::MAX;
        self.packed_overlay_rev = u64::MAX;
    }

    pub(crate) fn view_grid<'a>(&'a self, grid: &'a ScanGrid) -> ScanGridView<'a> {
        let view = grid.view(ScanBitmaps {
            inflated: self.bits[BIT_INF].as_slice(),
            measured: self.bits[BIT_MEAS].as_slice(),
        });
        if self.bits[BIT_SUP].is_empty() || self.bits[BIT_OBS].is_empty() {
            return view;
        }
        let v = view
            .with_surface_layers(
                self.bits[BIT_SUP].as_slice(),
                self.bits[BIT_OBS].as_slice(),
                self.bits[BIT_KF].as_slice(),
            )
            .with_surface_layer_cols(self.cols[COL_SUP].as_slice(), self.cols[COL_OBS].as_slice());
        if self.support_cache.is_valid_for(grid)
            && (self.support_cache.aabb_min_z - grid.aabb_min()[2]).abs() <= 1e-9
        {
            v.with_support_cache(&self.support_cache)
        } else {
            v
        }
    }

    pub(crate) fn refresh_grid(
        &mut self,
        meta: LocalMapMeta,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        include_predictions: bool,
        mono_s: f64,
    ) {
        let gf_rev = geofence.no_go_revision();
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
        let active_preds: &[LtScanPrediction] =
            if pred_horizon > 0.0 { &self.predictions } else { &[] };

        if self.cached_grid.is_some()
            && self.last_map_gen == meta.generation
            && self.last_geofence_rev == gf_rev
        {
            if let Some(grid) = self.cached_grid.as_mut() {
                grid.update_dynamic_state(
                    allow_boundary_departure,
                    pred_age,
                    pred_horizon,
                    active_preds,
                );
            }
            return;
        }
        let scan_cfg =
            self.params.scan_grid_cfg(meta, allow_boundary_departure, pred_age, pred_horizon);
        self.cached_grid = Some(
            ScanGrid::from_parts(&scan_cfg, geofence.scan_no_go_boxes(), active_preds.to_vec())
                .with_body_profile(self.params.body_profile),
        );
        self.last_map_gen = meta.generation;
        self.last_geofence_rev = gf_rev;
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn with_grid_view<R>(
        &mut self,
        meta: LocalMapMeta,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        include_predictions: bool,
        use_hit_bounds: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.refresh_grid(meta, geofence, allow_boundary_departure, include_predictions, mono_s);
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
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        include_predictions: bool,
        mono_s: f64,
    ) -> bool {
        if !self.params.check_obstacle || waypoints.is_empty() || cursor >= waypoints.len() {
            return false;
        }
        self.with_grid_view(meta, geofence, false, include_predictions, false, mono_s, |view| {
            let Some(g) = view else { return false };
            let has_layers = g.has_surface_layers() && g.grid.body_profile().is_some();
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
                        let f = ((lookahead_m - accum) / seg_3d).clamp(0.0, 1.0);
                        [
                            prev[0] + f * (wp[0] - prev[0]),
                            prev[1] + f * (wp[1] - prev[1]),
                            prev[2] + f * (wp[2] - prev[2]),
                        ]
                    } else {
                        wp
                    };
                    let end_xy = (end[0] - prev[0]).hypot(end[1] - prev[1]);
                    let seg_pitch = if end_xy > 1e-4 { (end[2] - prev[2]).atan2(end_xy) } else { 0.0 };
                    let is_sloped = end_xy > 1e-4 && (end[2] - prev[2]).abs() > 0.04;
                    let (mut seg_blocked, mut left_grid) = (false, false);
                    if has_layers || !g.bits.inflated.is_empty() {
                        let step = if has_layers { 0.10 } else { g.grid.resolution().max(0.05) };
                        let samples = (end_xy / step).ceil().max(1.0) as usize;
                        for i in 0..=samples {
                            let t = i as f64 / samples as f64;
                            let p = [
                                prev[0] + t * (end[0] - prev[0]),
                                prev[1] + t * (end[1] - prev[1]),
                                prev[2] + t * (end[2] - prev[2]),
                            ];
                            // Synthetic sloped straight-line previews interpolate Z above flat
                            // approach floor; keep strict drop-off veto on flat spans.
                            let occ = pose_3d_occupancy(&g, p, yaw, seg_pitch, has_layers, !is_sloped);
                            if occ < 0 {
                                left_grid = true;
                                break;
                            }
                            if occ > 0 {
                                seg_blocked = true;
                                break;
                            }
                        }
                    } else if g.grid.no_go_sweep(prev, yaw, end, yaw) {
                        seg_blocked = true;
                    }
                    let dz_p = g.cylinder_offset() * seg_pitch.sin();
                    if seg_blocked
                        || (include_predictions
                            && g.grid.prediction_intersects_pitched(
                                prev, yaw, [prev[2] - dz_p, prev[2] + dz_p],
                                end, yaw, [end[2] - dz_p, end[2] + dz_p],
                            ))
                    {
                        return true;
                    }
                    if left_grid || accum + seg_3d >= lookahead_m {
                        break;
                    }
                    accum += seg_3d;
                }
                prev = wp;
            }
            false
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn plan_local_detour_with_budget(
        &mut self,
        meta: LocalMapMeta,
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
        self.refresh_grid(meta, geofence, true, include_predictions, mono_s);
        let use_predictions = include_predictions
            && !self.predictions.is_empty()
            && (mono_s - self.last_prediction_mono_s).max(0.0) <= DYNAMIC_PREDICTION_HORIZON_S;
        let step_size = if use_predictions {
            (meta.resolution_m * 2.0).max(0.10)
        } else {
            (meta.resolution_m * 3.0).clamp(0.15, 0.20)
        };
        let mut dyn_astar = self.dyn_astar.take();
        let pool_res = self.params.dyn_astar_pool_res;
        let out = self.cached_grid.as_ref().and_then(|grid_ref| {
            let view = self.view_grid(grid_ref);
            let support_h = self.params.body_profile.support_height_m;
            let line_yaw = (target[1] - robot_pos[1]).atan2(target[0] - robot_pos[0]);
            let detected_pitch = if support_h > 0.05 {
                view.estimate_forward_pitch(robot_pos, line_yaw, support_h)
            } else {
                0.0
            };
            let dz = target[2] - robot_pos[2];
            let stair_slope = support_h > 0.05 && (dz.abs() > 0.10 || detected_pitch.abs() > 0.08);
            let slope_pitch = if dz.abs() > 0.10 && support_h > 0.05 {
                dz.atan2(dist.max(1e-4))
            } else if detected_pitch.abs() > 0.08 {
                detected_pitch
            } else {
                0.0
            };
            let has_layers = view.has_surface_layers() && view.grid.body_profile().is_some();
            let use_soft_cost =
                has_layers && !stair_slope && view.has_ground_or_void(robot_pos[2], support_h);
            let pose_occ = |p: [f64; 3], yaw: f64| -> i32 {
                let occ = pose_3d_occupancy(&view, p, yaw, slope_pitch, has_layers, true);
                if occ != 0 {
                    occ
                } else if use_predictions {
                    let dz_p = if stair_slope { view.cylinder_offset() * slope_pitch.sin() } else { 0.0 };
                    i32::from(view.grid.prediction_intersects_pitched(
                        p, yaw, [p[2] - dz_p, p[2] + dz_p],
                        p, yaw, [p[2] - dz_p, p[2] + dz_p],
                    ))
                } else {
                    0
                }
            };
            let soft_cost = |p: [f64; 3]| -> f64 {
                if !use_soft_cost {
                    return 1.0;
                }
                match view.query_4wheel_support_pitched([p[0], p[1]], robot_yaw, p[2], slope_pitch) {
                    SupportQuery::Supported(sp)
                        if !view.has_step_deviation([p[0], p[1]], robot_yaw, sp, p[2]) => 1.0,
                    _ => 5.0,
                }
            };
            let lerp = |t: f64| [
                robot_pos[0] + t * (target[0] - robot_pos[0]),
                robot_pos[1] + t * (target[1] - robot_pos[1]),
                robot_pos[2] + t * dz,
            ];
            // Direct unobstructed corridor fast-path avoids allocating the ~1.6 MB DynAStar pool.
            let steps = (dist / step_size).ceil().max(1.0) as usize;
            if (1..=steps).all(|k| {
                let p = lerp(k as f64 / steps as f64);
                pose_occ(p, line_yaw) == 0 && (!use_soft_cost || soft_cost(p) <= 1.0)
            }) {
                let n_wp = (dist / 0.35).ceil().max(1.0) as usize;
                return Some((0..=n_wp).map(|k| lerp(k as f64 / n_wp as f64)).collect());
            }
            let astar = dyn_astar.get_or_insert_with(|| {
                let mut d = DynAStar::new();
                d.init_pool(search_pool_size(pool_res));
                d
            });
            let status = if use_predictions || stair_slope || has_layers {
                astar.search_fn_with_budget_and_cost(
                    step_size, robot_pos, target, max_expansions, timeout_s,
                    &pose_occ, None, use_soft_cost.then_some(&soft_cost as &dyn Fn([f64; 3]) -> f64),
                )
            } else {
                astar.search_with_grid_budget(step_size, robot_pos, target, max_expansions, timeout_s, view)
            };
            let raw = (status == LT_SCAN_ASTAR_SUCCESS).then(|| astar.path())?;
            if raw.len() < 2 {
                return None;
            }
            let mut out = Vec::with_capacity(raw.len().min(64));
            out.push(robot_pos);
            let mut last = robot_pos;
            for &pt in &raw[1..] {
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
            let target_yaw = if tdx * tdx + tdy * tdy > 1e-6 { tdy.atan2(tdx) } else { robot_yaw };
            let final_pt = if pose_occ(target, target_yaw) == 0 { target } else { raw_end };
            if out.last().is_none_or(|p| (p[0] - final_pt[0]).hypot(p[1] - final_pt[1]) > 0.08) {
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
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> LtNavCmdSafetyDecision {
        // Dynamic obstacle predictions belong to final braking/safety evaluation (scan/README.md).
        let use_hb = input.params.is_autonomy != 0 && input.params.operator_takeover == 0;
        let mut eval_in = *input;
        eval_in.params.enforce_autonomy_braking = u8::from(enforce_autonomy_braking);
        self.with_grid_view(
            meta, geofence, input.recovery_escaping != 0, true, use_hb, mono_s,
            |view| {
                let eff_pitch = if input.has_pose != 0 {
                    view.as_ref().map_or(pose_pitch, |g| {
                        estimate_cmd_stair_pitch(
                            g, input.pose_pos, input.pose_yaw, input.command, input.measured,
                            pose_pitch, support_height_m,
                        )
                    })
                } else {
                    pose_pitch
                };
                evaluate_final_safety_with_grid_pitched(
                    &eval_in, view.as_ref(), eff_pitch, support_height_m,
                )
            },
        )
    }
}
