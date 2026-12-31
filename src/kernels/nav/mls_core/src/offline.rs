//! Offline 3D MLS map compiler: `.pcd` (+ optional sibling `poses.txt` /
//! `trajectory.txt`) -> prepared multi-level surface graph & `.nav/` cache file.
//!
//! Keeps map voxelization, ghost carving, trajectory-guided surface extraction,
//! sparse graph generation, and disk cache writing cleanly separated from online
//! A* / ALT routing (`crate::online`).

use std::path::{Path, PathBuf};
use std::time::{Instant, UNIX_EPOCH};

use crate::cache::{self, CacheMeta};
use crate::planner::{self, LtMlsPlannerConfig};
use crate::session::{
    preparation_profile, require_pcd_map_path, sanitize_planner_config, MapIdentity, SessionError,
    PREPARATION_PROFILE_LEN,
};
use crate::{GraphConfig, PlannerState, SurfaceConfig};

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

pub(crate) fn file_cache_stamp(map_path: &Path) -> Option<(u64, i64)> {
    let meta = std::fs::metadata(map_path).ok()?;
    let size = meta.len();
    let modified = meta.modified().ok()?;
    let mtime_ns = match modified.duration_since(UNIX_EPOCH) {
        Ok(d) => i64::try_from(d.as_nanos()).unwrap_or(i64::MAX),
        Err(e) => -(i64::try_from(e.duration().as_nanos()).unwrap_or(i64::MAX)),
    };
    Some((size, mtime_ns))
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn profile_slot_path_for_map(
    cache_dir: &Path,
    identity: &MapIdentity,
    profile: &[f64; PREPARATION_PROFILE_LEN],
    traj_present_tag: u8,
    traj_file_size: u64,
    traj_mtime_ns: i64,
    traj_prior_enabled: bool,
    voxel_resolution_override_m: f64,
) -> PathBuf {
    let mut h: u64 = 14_695_981_039_346_656_037;
    let mut mix_bytes = |bytes: &[u8]| {
        for &b in bytes {
            h ^= u64::from(b);
            h = h.wrapping_mul(1_099_511_628_211);
        }
    };
    let mut mix_str = |s: &str| {
        mix_bytes(&(s.len() as u64).to_le_bytes());
        mix_bytes(s.as_bytes());
    };
    mix_str(&identity.map_id);
    mix_str(&identity.frame_id);
    for &v in profile {
        let normalized = if v == 0.0 { 0.0 } else { v };
        mix_bytes(&normalized.to_bits().to_le_bytes());
    }
    mix_bytes(&[traj_present_tag, u8::from(traj_prior_enabled)]);
    mix_bytes(&traj_file_size.to_le_bytes());
    mix_bytes(&traj_mtime_ns.to_le_bytes());
    let norm_res = if voxel_resolution_override_m == 0.0 {
        0.0
    } else {
        voxel_resolution_override_m
    };
    mix_bytes(&norm_res.to_bits().to_le_bytes());
    cache_dir.join(format!("profile-{h:016x}.bin"))
}

/// Compile a `.pcd` map (plus sibling `poses.txt` / `trajectory.txt` if present)
/// into an in-memory [`PlannerState`] and selected voxel resolution.
pub fn build_state_from_pcd(
    map_path: &Path,
    sanitized_cfg: &LtMlsPlannerConfig,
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
            .map_err(|code| SessionError(format!("invalid MLS surface/graph config: {code}")))?;
    let state = PlannerState::from_voxel_map_with_metric_and_traj(
        voxel_map,
        resolution,
        SurfaceConfig {
            clearance_cells: sc.clearance_cells,
            closing_passes: sc.closing_passes,
            closing_radius_cells: sc.closing_radius_cells,
        },
        GraphConfig {
            node_spacing_cells: gc.node_spacing_cells,
            max_link_cells: gc.max_link_cells,
            wall_clearance_cells: gc.wall_clearance_cells,
            wall_buffer_cells: gc.wall_buffer_cells,
            wall_buffer_weight: gc.wall_buffer_weight,
            step_penalty_weight: gc.step_penalty_weight,
            max_slope: gc.max_slope,
            max_step_cells: gc.max_step_cells,
            horizontal_hop_cells: gc.horizontal_hop_cells,
        },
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
    options: &LtMlsPlannerConfig,
    cache_dir: Option<&Path>,
    force_rebuild: bool,
) -> Result<OfflineBuildReport, SessionError> {
    let started = Instant::now();
    let map_path = map_path.as_ref();
    require_pcd_map_path(map_path)?;
    let sanitized = sanitize_planner_config(options);
    let profile = preparation_profile(&sanitized);
    let traj_stamp = crate::pcd::sibling_trajectory_stamp(map_path);
    let res_override_m = crate::pcd::env_voxel_resolution_override().unwrap_or(0.0);
    let (traj_present_tag, traj_file_size, traj_mtime_ns, traj_prior_enabled) = traj_stamp;
    let (source_file_size, source_mtime_ns) = file_cache_stamp(map_path)
        .ok_or_else(|| SessionError(format!("failed to stat map_path: {}", map_path.display())))?;

    let target_dir = cache_dir
        .map(Path::to_path_buf)
        .or_else(|| map_path.parent().map(|p| p.join(".nav")))
        .ok_or_else(|| SessionError("cannot determine .nav cache directory".to_string()))?;
    let slot = profile_slot_path_for_map(
        &target_dir,
        identity,
        &profile,
        traj_present_tag,
        traj_file_size,
        traj_mtime_ns,
        traj_prior_enabled,
        res_override_m,
    );
    let meta = CacheMeta {
        map_id: &identity.map_id,
        content_epoch: 0,
        frame_id: &identity.frame_id,
        source_file_size,
        source_mtime_ns,
        profile: &profile,
        traj_present_tag,
        traj_file_size,
        traj_mtime_ns,
        traj_prior_enabled,
        voxel_resolution_override_m: res_override_m,
    };

    if !force_rebuild {
        if let Ok((state, _)) = cache::load_from_file(&slot, &meta) {
            return Ok(OfflineBuildReport {
                map_path: map_path.to_path_buf(),
                cache_path: slot,
                resolution_m: state.resolution().unwrap_or(0.20),
                occupied_cells: state.occupied().len(),
                observed_surfaces: state.artifact().surface.observed.len(),
                inferred_surfaces: state.artifact().surface.inferred.len(),
                nodes: state.artifact().graph.nodes.len(),
                edges: state.artifact().graph.edges.len(),
                trajectory_poses: state.trajectory.len(),
                cache_hit: true,
                elapsed_ms: started.elapsed().as_secs_f64() * 1000.0,
            });
        }
    }

    let (state, resolution_m) = build_state_from_pcd(map_path, &sanitized)?;
    cache::save_to_file(&state, 1, &slot, &meta)
        .map_err(|e| SessionError(format!("failed to write MLS cache: {e:?}")))?;
    Ok(OfflineBuildReport {
        map_path: map_path.to_path_buf(),
        cache_path: slot,
        resolution_m,
        occupied_cells: state.occupied().len(),
        observed_surfaces: state.artifact().surface.observed.len(),
        inferred_surfaces: state.artifact().surface.inferred.len(),
        nodes: state.artifact().graph.nodes.len(),
        edges: state.artifact().graph.edges.len(),
        trajectory_poses: state.trajectory.len(),
        cache_hit: false,
        elapsed_ms: started.elapsed().as_secs_f64() * 1000.0,
    })
}
