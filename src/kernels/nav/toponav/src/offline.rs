//! Offline TopoNav3D map compiler: `.pcd` (+ optional sibling `poses.txt` /
//! `trajectory.txt`) -> prepared multi-level surface graph & `.nav/` cache file.

use std::path::{Path, PathBuf};
use std::time::{Instant, UNIX_EPOCH};

use crate::cache::{self, CacheMeta};
use crate::planner::{self, LtTopoPlannerConfig};
use crate::session::{
    preparation_profile, require_pcd_map_path, sanitize_planner_config, MapIdentity, SessionError,
    PREPARATION_PROFILE_LEN,
};
use crate::PlannerState;

/// Summary returned by [`compile_map_to_cache`].
#[derive(Clone, Debug)]
pub struct OfflineBuildReport {
    pub map_path: PathBuf,
    pub cache_path: PathBuf,
    pub resolution_m: f64,
    pub occupied_cells: usize,
    pub observed_surfaces: usize,
    pub inferred_surfaces: usize,
    pub nodes: usize,
    pub edges: usize,
    pub trajectory_poses: usize,
    pub cache_hit: bool,
    pub elapsed_ms: f64,
}

impl OfflineBuildReport {
    fn from_state(
        map_path: &Path,
        cache_path: PathBuf,
        state: &PlannerState,
        resolution_m: f64,
        cache_hit: bool,
        started: Instant,
    ) -> Self {
        Self {
            map_path: map_path.to_path_buf(),
            cache_path,
            resolution_m,
            occupied_cells: state.occupied().len(),
            observed_surfaces: state.artifact().surface.observed.len(),
            inferred_surfaces: state.artifact().surface.inferred.len(),
            nodes: state.artifact().graph.nodes.len(),
            edges: state.artifact().graph.edges.len(),
            trajectory_poses: state.trajectory.len(),
            cache_hit,
            elapsed_ms: started.elapsed().as_secs_f64() * 1000.0,
        }
    }
}

pub(crate) fn file_cache_stamp(map_path: &Path) -> Option<(u64, i64)> {
    let meta = std::fs::metadata(map_path).ok()?;
    let modified = meta.modified().ok()?;
    let mtime_ns = match modified.duration_since(UNIX_EPOCH) {
        Ok(d) => i64::try_from(d.as_nanos()).unwrap_or(i64::MAX),
        Err(e) => -(i64::try_from(e.duration().as_nanos()).unwrap_or(i64::MAX)),
    };
    Some((meta.len(), mtime_ns))
}

fn profile_slot_path(
    cache_dir: &Path,
    identity: &MapIdentity,
    profile: &[f64; PREPARATION_PROFILE_LEN],
    traj_stamp: (u8, u64, i64, bool),
    voxel_resolution_override_m: f64,
) -> PathBuf {
    let (traj_present_tag, traj_file_size, traj_mtime_ns, traj_prior_enabled) = traj_stamp;
    let mut h: u64 = 14_695_981_039_346_656_037;
    let mut mix = |bytes: &[u8]| {
        for &b in bytes {
            h = (h ^ u64::from(b)).wrapping_mul(1_099_511_628_211);
        }
    };
    let norm = |v: f64| (if v == 0.0 { 0.0 } else { v }).to_bits().to_le_bytes();
    for s in [&identity.map_id, &identity.frame_id] {
        mix(&(s.len() as u64).to_le_bytes());
        mix(s.as_bytes());
    }
    for &v in profile {
        mix(&norm(v));
    }
    mix(&[traj_present_tag, u8::from(traj_prior_enabled)]);
    mix(&traj_file_size.to_le_bytes());
    mix(&traj_mtime_ns.to_le_bytes());
    mix(&norm(voxel_resolution_override_m));
    cache_dir.join(format!("profile-{h:016x}.bin"))
}

/// Bound `.nav/profile-<hash>.bin` cache slot and header metadata for a map + profile.
pub(crate) struct CacheSlot {
    pub(crate) path: PathBuf,
    profile: [f64; PREPARATION_PROFILE_LEN],
    source_file_size: u64,
    source_mtime_ns: i64,
    traj_stamp: (u8, u64, i64, bool),
    res_override_m: f64,
}

impl CacheSlot {
    pub(crate) fn new(
        cache_dir: &Path,
        map_path: &Path,
        identity: &MapIdentity,
        profile: [f64; PREPARATION_PROFILE_LEN],
        traj_stamp: (u8, u64, i64, bool),
        res_override_m: f64,
    ) -> Option<Self> {
        let (source_file_size, source_mtime_ns) = file_cache_stamp(map_path)?;
        let path = profile_slot_path(cache_dir, identity, &profile, traj_stamp, res_override_m);
        Some(Self {
            path,
            profile,
            source_file_size,
            source_mtime_ns,
            traj_stamp,
            res_override_m,
        })
    }

    fn meta<'a>(&'a self, identity: &'a MapIdentity) -> CacheMeta<'a> {
        let (traj_present_tag, traj_file_size, traj_mtime_ns, traj_prior_enabled) = self.traj_stamp;
        CacheMeta {
            map_id: &identity.map_id,
            content_epoch: 0,
            frame_id: &identity.frame_id,
            source_file_size: self.source_file_size,
            source_mtime_ns: self.source_mtime_ns,
            profile: &self.profile,
            traj_present_tag,
            traj_file_size,
            traj_mtime_ns,
            traj_prior_enabled,
            voxel_resolution_override_m: self.res_override_m,
        }
    }

    pub(crate) fn load(&self, identity: &MapIdentity) -> Result<(PlannerState, u64), cache::CacheError> {
        cache::load_from_file(&self.path, &self.meta(identity))
    }

    pub(crate) fn save(
        &self,
        state: &PlannerState,
        revision: u64,
        identity: &MapIdentity,
    ) -> Result<(), cache::CacheError> {
        cache::save_to_file(state, revision, &self.path, &self.meta(identity))
    }
}

/// Compile a `.pcd` map (plus sibling `poses.txt` / `trajectory.txt` if present)
/// into an in-memory [`PlannerState`] and selected voxel resolution.
pub fn build_state_from_pcd(
    map_path: &Path,
    sanitized_cfg: &LtTopoPlannerConfig,
) -> Result<(PlannerState, f64), SessionError> {
    let points =
        crate::pcd::load_pcd_points_from_path(map_path).map_err(|e| SessionError(e.0))?;
    let resolution = crate::pcd::select_adaptive_voxel_resolution(&points);
    let trajectory = crate::pcd::load_sibling_trajectory(map_path);
    let voxel_map = crate::pcd::voxelize_loaded_points(
        &points,
        resolution,
        &trajectory,
        sanitized_cfg.support_height_m,
    )
    .map_err(|e| SessionError(e.0))?;
    let (sc, gc, step_limit_m, clearance_m, wall_clearance_cells) =
        planner::derive_pcd_surface_and_graph_config(sanitized_cfg, resolution)
            .map_err(|code| SessionError(format!("invalid TopoNav3D surface/graph config: {code}")))?;
    let state = PlannerState::from_voxel_map_with_metric_and_traj(
        voxel_map,
        resolution,
        sc,
        gc,
        step_limit_m,
        clearance_m,
        wall_clearance_cells,
        &trajectory,
        sanitized_cfg.support_height_m,
    );
    Ok((state, resolution))
}

/// Compile a saved `.pcd` (+ optional sibling `poses.txt`) offline into its
/// `.nav/profile-<hash>.bin` cache slot so online `navd` / `PlannerSession`
/// starts with a warm cache hit and zero build latency.
pub fn compile_map_to_cache(
    map_path: impl AsRef<Path>,
    identity: &MapIdentity,
    options: &LtTopoPlannerConfig,
    cache_dir: Option<&Path>,
    force_rebuild: bool,
) -> Result<OfflineBuildReport, SessionError> {
    let started = Instant::now();
    let map_path = map_path.as_ref();
    require_pcd_map_path(map_path)?;
    let sanitized = sanitize_planner_config(options);
    let target_dir = cache_dir
        .map(Path::to_path_buf)
        .or_else(|| map_path.parent().map(|p| p.join(".nav")))
        .ok_or_else(|| SessionError("cannot determine .nav cache directory".to_string()))?;
    let slot = CacheSlot::new(
        &target_dir,
        map_path,
        identity,
        preparation_profile(&sanitized),
        crate::pcd::sibling_trajectory_stamp(map_path),
        crate::pcd::env_voxel_resolution_override().unwrap_or(0.0),
    )
    .ok_or_else(|| SessionError(format!("failed to stat map_path: {}", map_path.display())))?;

    if !force_rebuild {
        if let Ok((state, _)) = slot.load(identity) {
            let res = state.resolution().unwrap_or(0.20);
            return Ok(OfflineBuildReport::from_state(
                map_path, slot.path, &state, res, true, started,
            ));
        }
    }

    let (state, resolution_m) = build_state_from_pcd(map_path, &sanitized)?;
    slot.save(&state, 1, identity)
        .map_err(|e| SessionError(format!("failed to write TopoNav3D cache: {e:?}")))?;
    Ok(OfflineBuildReport::from_state(
        map_path, slot.path, &state, resolution_m, false, started,
    ))
}
