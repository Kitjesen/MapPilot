use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::Instant;

use crate::cache::{self, CacheMeta};
use crate::planner::{self, LtMlsExternalBlockedRegion, LtMlsPlannerConfig};
use crate::{LtMlsMetricRegion, LtMlsPoint};

use super::config::*;
use super::*;

pub(super) struct PreparedState {
    pub(super) state: PlannerState,
    pub(super) resolution: f64,
    pub(super) bounds: Option<LtMlsMetricRegion>,
    pub(super) profile: [f64; PREPARATION_PROFILE_LEN],
}

pub(super) struct SessionInner {
    pub(super) cache_dir: Option<PathBuf>,
    pub(super) map_loaded: bool,
    pub(super) map_identity: MapIdentity,
    pub(super) map_path: PathBuf,
    pub(super) prepared: Option<PreparedState>,
    pub(super) map_load_count: u64,
    pub(super) prepare_count: u64,
    pub(super) cache_load_count: u64,
}

impl SessionInner {
    pub(super) fn load_map(&mut self, map_path: &Path, identity: &MapIdentity) -> Result<(), SessionError> {
        if self.map_loaded && self.map_identity.same_map(identity) {
            return Ok(());
        }
        require_pcd_map_path(map_path)?;
        self.map_loaded = true;
        self.map_identity = identity.clone();
        self.map_path = map_path.to_path_buf();
        self.prepared = None;
        Ok(())
    }

    pub(super) fn prepare_state(
        &mut self,
        sanitized_cfg: &LtMlsPlannerConfig,
        mut cancel: impl FnMut() -> bool,
    ) -> Result<bool, SessionError> {
        let profile = preparation_profile(sanitized_cfg);
        if let Some(ref prep) = self.prepared {
            if prep.profile == profile {
                return Ok(true);
            }
        }
        if cancel() {
            return Ok(false);
        }

        let resolution = pcd_voxel_resolution(sanitized_cfg);
        let cache_stamp = self
            .cache_dir
            .as_ref()
            .and_then(|_| file_cache_stamp(&self.map_path));
        let cache_slot = self
            .cache_dir
            .as_ref()
            .map(|dir| profile_slot_path(dir, &self.map_identity, &profile));

        let mut loaded_state: Option<PlannerState> = None;
        if let (Some(slot), Some((source_file_size, source_mtime_ns))) =
            (cache_slot.as_ref(), cache_stamp)
        {
            let meta = CacheMeta {
                map_id: &self.map_identity.map_id,
                content_epoch: self.map_identity.content_epoch,
                frame_id: &self.map_identity.frame_id,
                source_file_size,
                source_mtime_ns,
                profile: &profile,
            };
            if let Ok((state, _rev)) = cache::load_from_file(slot, &meta) {
                self.cache_load_count += 1;
                loaded_state = Some(state);
            }
        }

        let state = match loaded_state {
            Some(s) => s,
            None => {
                if cancel() {
                    return Ok(false);
                }
                let built = build_state_from_pcd(&self.map_path, sanitized_cfg, resolution)?;
                if cancel() {
                    return Ok(false);
                }
                self.map_load_count += 1;
                if let (Some(slot), Some((source_file_size, source_mtime_ns))) =
                    (cache_slot.as_ref(), cache_stamp)
                {
                    let meta = CacheMeta {
                        map_id: &self.map_identity.map_id,
                        content_epoch: self.map_identity.content_epoch,
                        frame_id: &self.map_identity.frame_id,
                        source_file_size,
                        source_mtime_ns,
                        profile: &profile,
                    };
                    let _ = cache::save_to_file(&built, 1, slot, &meta);
                }
                built
            }
        };

        let bounds = planner::compute_metric_bounds(&state, sanitized_cfg, resolution);
        self.prepared = Some(PreparedState {
            state,
            resolution,
            bounds,
            profile,
        });
        self.prepare_count += 1;
        Ok(true)
    }
}

/// Thread-safe planning session that reuses the prepared MLS state while the
/// map identity and effective preparation profile remain unchanged.
///
/// Cancellation callbacks are strictly per-call and never stored on the session.
pub struct PlannerSession {
    pub(super) inner: Mutex<SessionInner>,
}

impl PlannerSession {
    pub fn new(cache_dir: Option<PathBuf>) -> Self {
        let cache_dir = cache_dir.filter(|p| !p.as_os_str().is_empty());
        Self {
            inner: Mutex::new(SessionInner {
                cache_dir,
                map_loaded: false,
                map_identity: MapIdentity::default(),
                map_path: PathBuf::new(),
                prepared: None,
                map_load_count: 0,
                prepare_count: 0,
                cache_load_count: 0,
            }),
        }
    }

    /// Update the persistent `.nav/` cache directory used for subsequent preparations.
    pub fn set_cache_dir(&self, cache_dir: Option<PathBuf>) {
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        inner.cache_dir = cache_dir.filter(|p| !p.as_os_str().is_empty());
    }

    /// Prepare map-derived state at activation without running a route query.
    /// Returns `Ok(true)` if prepared or `Ok(false)` if cancelled.
    pub fn prepare(
        &self,
        map_path: impl AsRef<Path>,
        identity: &MapIdentity,
        options: &LtMlsPlannerConfig,
        cancel: impl FnMut() -> bool,
    ) -> Result<bool, SessionError> {
        let map_path = map_path.as_ref();
        if map_path.as_os_str().is_empty() || !identity.is_valid() {
            return Err(SessionError(
                "planner preparation requires an active map identity".to_string(),
            ));
        }
        let sanitized = sanitize_planner_config(options);
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        inner.load_map(map_path, identity)?;
        inner.prepare_state(&sanitized, cancel)
    }

    /// Execute a global route query, reusing the prepared artifact when the map
    /// identity and effective preparation profile match.
    pub fn run(
        &self,
        map_path: impl AsRef<Path>,
        identity: &MapIdentity,
        req: &PlanRequest,
        no_go: &[LtMlsMetricRegion],
        mut cancel: impl FnMut() -> bool,
    ) -> Result<PlanResult, SessionError> {
        let map_path = map_path.as_ref();
        if map_path.as_os_str().is_empty() {
            return Err(SessionError("map_path must not be empty".to_string()));
        }
        if !identity.is_valid() {
            return Err(SessionError("map_identity must be complete".to_string()));
        }
        let started = Instant::now();
        if cancel() {
            return Ok(cancelled_result(req, started));
        }
        if let Some(reason) = validate_temporary_overlay(&req.temporary_overlay) {
            return Ok(invalid_overlay_result(req, reason, started));
        }

        let sanitized = sanitize_planner_config(&req.options);
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        inner.load_map(map_path, identity)?;
        if !inner.prepare_state(&sanitized, &mut cancel)? {
            return Ok(cancelled_result(req, started));
        }
        let prep = inner
            .prepared
            .as_ref()
            .expect("prepare_state succeeded without populating prepared state");
        if let Some(bounds) = prep.bounds {
            if let Some(reason) = validate_temporary_overlay_for_bounds(
                prep.resolution,
                bounds,
                &req.temporary_overlay,
            ) {
                return Ok(invalid_overlay_result(req, reason, started));
            }
        }
        execute_prepared_plan(
            &prep.state,
            prep.resolution,
            prep.bounds,
            &sanitized,
            req,
            no_go,
            cancel,
            started,
        )
    }

    /// Project a 2D height slice at `reference_z` over the prepared map.
    #[allow(clippy::too_many_arguments)]
    pub fn project(
        &self,
        map_path: impl AsRef<Path>,
        identity: &MapIdentity,
        options: &LtMlsPlannerConfig,
        reference_z: f64,
        max_cells: u64,
        no_go: &[LtMlsMetricRegion],
        mut cancel: impl FnMut() -> bool,
    ) -> Result<ProjectionResult, SessionError> {
        let map_path = map_path.as_ref();
        if map_path.as_os_str().is_empty() || !identity.is_valid() {
            return Err(SessionError(
                "planning projection requires an active map identity".to_string(),
            ));
        }
        let sanitized = sanitize_planner_config(options);
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        inner.load_map(map_path, identity)?;
        if !inner.prepare_state(&sanitized, &mut cancel)? {
            return Ok(ProjectionResult {
                available: false,
                reason: "cancelled".to_string(),
                resolution: 0.0,
                rows: 0,
                cols: 0,
                origin: LtMlsPoint::default(),
                reference_z,
                cells: Vec::new(),
            });
        }
        let prep = inner
            .prepared
            .as_ref()
            .expect("prepare_state succeeded without populating prepared state");
        let cell_limit = if max_cells == 0 {
            DEFAULT_SLICE_MAX_CELLS
        } else {
            max_cells
        };
        let slice = planner::project_planning_slice(
            &prep.state,
            &sanitized,
            prep.resolution,
            prep.bounds,
            reference_z,
            cell_limit,
            no_go,
            &[],
            cancel,
        );
        match slice {
            Err(_) => Ok(ProjectionResult {
                available: false,
                reason: "planning_map_not_ready".to_string(),
                resolution: 0.0,
                rows: 0,
                cols: 0,
                origin: LtMlsPoint::default(),
                reference_z,
                cells: Vec::new(),
            }),
            Ok((cells, origin, rows, cols, status)) => match status {
                LT_MLS_SLICE_OK => Ok(ProjectionResult {
                    available: true,
                    reason: String::new(),
                    resolution: prep.resolution,
                    rows,
                    cols,
                    origin,
                    reference_z,
                    cells,
                }),
                LT_MLS_SLICE_GRID_LIMIT => Ok(ProjectionResult {
                    available: false,
                    reason: "planning_map_grid_limit".to_string(),
                    resolution: prep.resolution,
                    rows: 0,
                    cols: 0,
                    origin: LtMlsPoint::default(),
                    reference_z,
                    cells: Vec::new(),
                }),
                LT_MLS_SLICE_CANCELLED => Ok(ProjectionResult {
                    available: false,
                    reason: "planning_map_cancelled".to_string(),
                    resolution: prep.resolution,
                    rows: 0,
                    cols: 0,
                    origin: LtMlsPoint::default(),
                    reference_z,
                    cells: Vec::new(),
                }),
                _ => Ok(ProjectionResult {
                    available: false,
                    reason: "planning_map_not_ready".to_string(),
                    resolution: 0.0,
                    rows: 0,
                    cols: 0,
                    origin: LtMlsPoint::default(),
                    reference_z,
                    cells: Vec::new(),
                }),
            },
        }
    }

    /// Non-blocking in-memory clearing of static obstacles confirmed absent by
    /// live LiDAR rays. Never modifies disk `map.pcd` or `.nav/` cache files.
    pub fn clear_observed(
        &self,
        map_id: &str,
        content_epoch: i64,
        columns: &[ObservedClearColumn],
    ) -> LiveClearResult {
        if map_id.is_empty() || content_epoch <= 0 || columns.is_empty() {
            return LiveClearResult::default();
        }
        let Ok(mut inner) = self.inner.try_lock() else {
            return LiveClearResult::default();
        };
        if !inner.map_loaded
            || inner.map_identity.map_id != map_id
            || inner.map_identity.content_epoch != content_epoch
        {
            return LiveClearResult::default();
        }
        let Some(ref mut prep) = inner.prepared else {
            return LiveClearResult::default();
        };
        let r = prep.resolution;
        if !r.is_finite() || r <= 0.0 {
            return LiveClearResult::default();
        }
        let mut cells = Vec::with_capacity(columns.len());
        for c in columns {
            if !c.x.is_finite()
                || !c.y.is_finite()
                || !c.clear_min_z.is_finite()
                || !c.clear_max_z.is_finite()
                || c.clear_min_z > c.clear_max_z
            {
                continue;
            }
            // Match pcd.rs voxelization: floor(x/r), floor(y/r), floor(z/r - 0.5).
            let gx = (c.x / r).floor() as i32;
            let gy = (c.y / r).floor() as i32;
            let has_live_floor = c.floor_z.is_finite();
            let floor_gz = if has_live_floor {
                (c.floor_z / r - 0.5).floor() as i32
            } else {
                i32::MIN
            };
            let raw_min_gz = (c.clear_min_z / r - 0.5).floor() as i32;
            let min_gz = if has_live_floor {
                (floor_gz + 1).max(raw_min_gz)
            } else {
                raw_min_gz
            };
            let max_gz = (c.clear_max_z / r - 0.5).floor() as i32;
            if min_gz > max_gz {
                continue;
            }
            cells.push((gx, gy, floor_gz, min_gz, max_gz));
        }
        let cleared_cells = if cells.is_empty() {
            0
        } else {
            prep.state
                .clear_observed_columns(&cells)
                .map(|(cleared, _)| cleared as u64)
                .unwrap_or(0)
        };
        LiveClearResult {
            applied: cleared_cells > 0,
            cleared_cells,
            resolution_m: r,
        }
    }

    pub fn filter_live_obstacles_to_regions(
        &self,
        map_id: &str,
        content_epoch: i64,
        start: LtMlsPoint,
        options: &LtMlsPlannerConfig,
        live_cols: &[[f64; 4]],
        max_regions: usize,
    ) -> Vec<LtMlsExternalBlockedRegion> {
        if map_id.is_empty()
            || content_epoch <= 0
            || live_cols.is_empty()
            || max_regions == 0
            || !start.finite()
        {
            return Vec::new();
        }
        let inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if !inner.map_loaded
            || inner.map_identity.map_id != map_id
            || inner.map_identity.content_epoch != content_epoch
        {
            return Vec::new();
        }
        let Some(ref prep) = inner.prepared else {
            return Vec::new();
        };
        let res = prep.resolution;
        if !res.is_finite() || res <= 0.0 {
            return Vec::new();
        }
        let sanitized = sanitize_planner_config(options);
        let reach = sanitized.robot_radius;
        // Include half-voxel snap offset so cell_ground_point(start) stays clear of AABBs.
        let start_margin = 0.5 * res + 0.05;
        let index = prep
            .state
            .geometry_index
            .get_or_init(|| crate::route_check::Index::new(&prep.state));
        let clearance_cells = prep.state.surface_config.clearance_cells.max(1);

        let mut filtered: std::collections::HashMap<(i32, i32), (f64, f64, f64, f64)> =
            std::collections::HashMap::new();
        for &[wx, wy, min_z, max_z] in live_cols {
            if !wx.is_finite()
                || !wy.is_finite()
                || !min_z.is_finite()
                || !max_z.is_finite()
                || min_z > max_z
            {
                continue;
            }
            let cheb = (wx - start.x).abs().max((wy - start.y).abs());
            let box_clearance = cheb - reach - start_margin;
            if !box_clearance.is_finite() || box_clearance < 0.08 {
                continue;
            }
            let cx = (wx / res).floor() as i32;
            let cy = (wy / res).floor() as i32;
            // Match pcd.rs voxelization `floor(z/res - 0.5)`: for 0.20 m voxels and live
            // obstacles >= ground_z + 0.22 m, z_lo_cell stays strictly above the static floor.
            let z_lo_cell = (min_z / res - 0.5).floor() as i32;
            let z_hi_cell = ((max_z / res - 0.5).floor() as i32).max(z_lo_cell + clearance_cells);
            let mut in_static_map = false;
            'static_nb: for dx in -1..=1 {
                for dy in -1..=1 {
                    if let Some(levels) = index.occupied_levels(cx + dx, cy + dy) {
                        if levels.iter().any(|&oz| oz >= z_lo_cell && oz <= z_hi_cell) {
                            in_static_map = true;
                            break 'static_nb;
                        }
                    }
                }
            }
            if in_static_map {
                continue;
            }
            filtered
                .entry((cx, cy))
                .and_modify(|e| {
                    e.2 = e.2.min(min_z);
                    e.3 = e.3.max(max_z);
                })
                .or_insert((wx, wy, min_z, max_z));
        }

        if filtered.is_empty() {
            return Vec::new();
        }

        let mut unvisited: Vec<(i32, i32)> = filtered.keys().copied().collect();
        unvisited.sort_unstable();
        let mut seen = std::collections::HashSet::with_capacity(filtered.len());
        let mut queue = std::collections::VecDeque::new();
        let mut clusters: Vec<(f64, LtMlsExternalBlockedRegion)> = Vec::new();
        // Cap clusters at <= 2x2 cells (0.40 m) so thin live edges do not bloat into large squares.
        const MAX_CLUSTER_RADIUS_M: f64 = 0.29;

        for seed in unvisited {
            if !seen.insert(seed) {
                continue;
            }
            let (_, _, s_min_z, s_max_z) = filtered[&seed];
            let (mut min_cx, mut max_cx) = (seed.0, seed.0);
            let (mut min_cy, mut max_cy) = (seed.1, seed.1);
            let (mut min_z, mut max_z) = (s_min_z, s_max_z);
            queue.clear();
            queue.push_back(seed);
            while let Some((cx, cy)) = queue.pop_front() {
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nb = (cx + dx, cy + dy);
                        let Some(&(_, _, nb_min_z, nb_max_z)) = filtered.get(&nb) else {
                            continue;
                        };
                        if seen.contains(&nb) {
                            continue;
                        }
                        let cand_dx = (max_cx.max(nb.0) - min_cx.min(nb.0) + 1) as f64 * res * 0.5;
                        let cand_dy = (max_cy.max(nb.1) - min_cy.min(nb.1) + 1) as f64 * res * 0.5;
                        if cand_dx.hypot(cand_dy) > MAX_CLUSTER_RADIUS_M {
                            continue;
                        }
                        seen.insert(nb);
                        min_cx = min_cx.min(nb.0);
                        max_cx = max_cx.max(nb.0);
                        min_cy = min_cy.min(nb.1);
                        max_cy = max_cy.max(nb.1);
                        min_z = min_z.min(nb_min_z);
                        max_z = max_z.max(nb_max_z);
                        queue.push_back(nb);
                    }
                }
            }
            let min_x = min_cx as f64 * res;
            let max_x = (max_cx + 1) as f64 * res;
            let min_y = min_cy as f64 * res;
            let max_y = (max_cy + 1) as f64 * res;
            let center_x = 0.5 * (min_x + max_x);
            let center_y = 0.5 * (min_y + max_y);
            let half_span = (0.5 * (max_x - min_x)).max(0.5 * (max_y - min_y));
            let cheb = (center_x - start.x).abs().max((center_y - start.y).abs());
            let box_clearance = cheb - reach - start_margin;
            let radius = half_span.max(0.5 * res).min(box_clearance);
            if !radius.is_finite() || radius < 0.08 {
                continue;
            }
            let dist_sq = (center_x - start.x).powi(2) + (center_y - start.y).powi(2);
            clusters.push((
                dist_sq,
                LtMlsExternalBlockedRegion {
                    center: LtMlsPoint {
                        x: center_x,
                        y: center_y,
                        z: 0.5 * (min_z + max_z),
                    },
                    radius_xy_m: radius,
                    min_z: min_z - 0.05,
                    max_z: max_z + 0.05,
                },
            ));
        }

        clusters.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        clusters
            .into_iter()
            .take(max_regions)
            .map(|(_, r)| r)
            .collect()
    }

    pub fn stats(&self) -> SessionStats {
        let inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        SessionStats {
            map_load_count: inner.map_load_count,
            prepare_count: inner.prepare_count,
            cache_load_count: inner.cache_load_count,
        }
    }
}

/// Stateless one-shot global route query for a `.pcd` map.
pub fn run_plan_once(
    map_path: impl AsRef<Path>,
    req: &PlanRequest,
    no_go: &[LtMlsMetricRegion],
    mut cancel: impl FnMut() -> bool,
) -> Result<PlanResult, SessionError> {
    let map_path = map_path.as_ref();
    if map_path.as_os_str().is_empty() {
        return Err(SessionError("map_path must not be empty".to_string()));
    }
    let started = Instant::now();
    if cancel() {
        return Ok(cancelled_result(req, started));
    }
    if let Some(reason) = validate_temporary_overlay(&req.temporary_overlay) {
        return Ok(invalid_overlay_result(req, reason, started));
    }
    require_pcd_map_path(map_path)?;
    let sanitized = sanitize_planner_config(&req.options);
    let resolution = pcd_voxel_resolution(&sanitized);
    if cancel() {
        return Ok(cancelled_result(req, started));
    }
    let state = build_state_from_pcd(map_path, &sanitized, resolution)?;
    if cancel() {
        return Ok(cancelled_result(req, started));
    }
    let bounds = planner::compute_metric_bounds(&state, &sanitized, resolution);
    if let Some(b) = bounds {
        if let Some(reason) =
            validate_temporary_overlay_for_bounds(resolution, b, &req.temporary_overlay)
        {
            return Ok(invalid_overlay_result(req, reason, started));
        }
    }
    execute_prepared_plan(
        &state,
        resolution,
        bounds,
        &sanitized,
        req,
        no_go,
        cancel,
        started,
    )
}

