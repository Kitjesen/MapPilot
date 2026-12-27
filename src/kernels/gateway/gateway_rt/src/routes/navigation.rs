//! Navigation goal/cancel/status and autonomous exploration control routes.

use std::collections::{HashMap, VecDeque};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant, UNIX_EPOCH};

use axum::extract::{Path as AxumPath, State};
use axum::response::Response;
use http::{HeaderMap, StatusCode};
use lingtu_map_core_rs::common::LtMapPointXyz;
use lingtu_map_core_rs::pcd::load_pcd_sampled_file;
use lingtu_zenoh_bus::generated::enums;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::http_util::{
    caller_client_id, error_response, is_safe_id, json_response, unix_now_s,
    JsonBody, OptionalJsonBody,
};
use crate::mode_controller::{is_safe_map_name, ModeStatus};
use crate::routes::maps::read_active_map_file;
use crate::state::{
    CommandOutcome, ExplorationSnapshot, GatewayState, GoalDispatch, NavTaskRecord,
    DEFAULT_FRESHNESS_SECS,
};
use crate::zenoh_bridge::{
    explore_snapshot_active, explore_status_file, nav_status_file, read_fresh_status_file,
    traversability_status_file,
};

#[derive(Debug, Deserialize)]
pub struct GoalRequest {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: Option<f64>,
    #[serde(default)]
    pub yaw: Option<f64>,
    #[serde(default)]
    pub task_id: Option<String>,
    #[serde(default)]
    pub acceptance_radius_m: Option<f64>,
    #[serde(default)]
    pub max_speed_mps: Option<f64>,
    #[serde(default)]
    pub continue_motion: bool,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct CancelRequest {
    #[serde(default)]
    pub task_id: Option<String>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Default, Deserialize)]
pub struct ExplorationRequest {
    #[serde(default)]
    pub route: Option<String>,
    #[serde(default, alias = "map_name")]
    pub map_id: Option<String>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

const GOAL_Z_QUERY_RADIUS_M: f64 = 0.50;
const GOAL_Z_INNER_RADIUS_M: f64 = 0.20;
const GOAL_Z_GRID_CELL_M: f64 = 0.50;
const GOAL_Z_SUBCOL_M: f64 = 0.15;
const GOAL_Z_SPAN_MERGE_GAP_M: f64 = 0.35;
const GOAL_Z_MAX_SURFACE_THICKNESS_M: f64 = 0.40;
const GOAL_Z_MIN_HEADROOM_M: f64 = 0.60;
const GOAL_Z_FLOOR_SEPARATION_M: f64 = 1.20;
const GOAL_Z_TRAJ_GROUND_MARGIN_M: f64 = 1.20;
const GOAL_Z_LOWER_PERCENTILE: f64 = 0.15;
const GOAL_Z_MAX_INDEX_POINTS: u64 = 500_000;
const GOAL_Z_CACHE_CAPACITY: usize = 2;

#[derive(Debug, Clone, PartialEq, Serialize)]
pub(crate) struct FloorCandidate {
    pub ground_z: f64,
    pub goal_z: f64,
}

#[derive(Debug, Clone)]
pub(crate) enum GoalZError {
    AmbiguousFloor {
        x: f64,
        y: f64,
        map_id: String,
        support_height_m: f64,
        floors: Vec<FloorCandidate>,
    },
}

impl GoalZError {
    pub(crate) fn code(&self) -> &'static str {
        match self {
            Self::AmbiguousFloor { .. } => "ambiguous_goal_floor",
        }
    }

    pub(crate) fn message(&self) -> String {
        match self {
            Self::AmbiguousFloor { x, y, floors, .. } => {
                let ground_list: Vec<String> =
                    floors.iter().map(|f| format!("{:.2}", f.ground_z)).collect();
                let goal_list: Vec<String> =
                    floors.iter().map(|f| format!("{:.2}", f.goal_z)).collect();
                format!(
                    "Ambiguous 2D goal at ({x:.2}, {y:.2}): {} distinct floor layers (ground_z=[{}], goal_z=[{}]); specify z explicitly",
                    floors.len(),
                    ground_list.join(", "),
                    goal_list.join(", "),
                )
            }
        }
    }

    pub(crate) fn into_response(&self) -> Response {
        match self {
            Self::AmbiguousFloor {
                x,
                y,
                map_id,
                support_height_m,
                floors,
            } => {
                let msg = self.message();
                let code = self.code();
                let ground_zs: Vec<f64> = floors.iter().map(|f| f.ground_z).collect();
                let goal_zs: Vec<f64> = floors.iter().map(|f| f.goal_z).collect();
                json_response(
                    StatusCode::CONFLICT,
                    json!({
                        "ok": false,
                        "error": code,
                        "code": code,
                        "detail": msg,
                        "message": msg,
                        "floors": floors,
                        "details": {
                            "x": x,
                            "y": y,
                            "map_id": map_id,
                            "support_height_m": support_height_m,
                            "floors": floors,
                            "ground_z": ground_zs,
                            "goal_z": goal_zs,
                        },
                    }),
                )
            }
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct MapGroundCacheKey {
    map_id: String,
    pcd_path: PathBuf,
    content_epoch: i64,
    file_len: u64,
    mtime_ns: u128,
    traj_path: Option<PathBuf>,
    traj_len: u64,
    traj_mtime_ns: u128,
}

#[derive(Debug, Default)]
pub(crate) struct MapGroundIndex {
    cells: HashMap<u64, (u32, u32)>,
    points: Vec<[f32; 3]>,
    // Sorted unique 0.05 m quantized robot pose Z elevations from poses.txt / trajectory.txt.
    trajectory_pose_zs: Vec<f64>,
}

#[derive(Debug)]
pub(crate) struct MapGroundCache {
    entries: VecDeque<(MapGroundCacheKey, Arc<MapGroundIndex>)>,
    max_entries: usize,
}

impl Default for MapGroundCache {
    fn default() -> Self {
        Self {
            entries: VecDeque::with_capacity(GOAL_Z_CACHE_CAPACITY),
            max_entries: GOAL_Z_CACHE_CAPACITY,
        }
    }
}

impl MapGroundCache {
    fn get(&mut self, key: &MapGroundCacheKey) -> Option<Arc<MapGroundIndex>> {
        let pos = self.entries.iter().position(|(k, _)| k == key)?;
        let item = self.entries.remove(pos)?;
        let idx = Arc::clone(&item.1);
        self.entries.push_back(item);
        Some(idx)
    }

    fn insert(&mut self, key: MapGroundCacheKey, index: Arc<MapGroundIndex>) {
        if let Some(pos) = self.entries.iter().position(|(k, _)| k == &key) {
            self.entries.remove(pos);
        }
        while self.entries.len() >= self.max_entries {
            self.entries.pop_front();
        }
        self.entries.push_back((key, index));
    }
}

#[inline]
fn ground_cell_coord(v: f64) -> i32 {
    (v / GOAL_Z_GRID_CELL_M).floor() as i32
}

#[inline]
fn pack_ground_cell(cx: i32, cy: i32) -> u64 {
    ((cx as u32 as u64) << 32) | (cy as u32 as u64)
}

#[inline]
fn lower_percentile_sorted(zs: &[f64], frac: f64) -> f64 {
    let n = zs.len();
    if n == 1 {
        return zs[0];
    }
    let pos = frac.clamp(0.0, 1.0) * (n - 1) as f64;
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    let t = pos - lo as f64;
    zs[lo] * (1.0 - t) + zs[hi] * t
}

#[derive(Clone, Copy)]
struct LocalPoint {
    sub_x: i32,
    sub_y: i32,
    z: f64,
    dist_sq: f64,
}

#[derive(Clone, Copy)]
struct SurfacePatch {
    z: f64,
    dist_sq: f64,
}

impl MapGroundIndex {
    fn from_points_and_trajectory(src: &[LtMapPointXyz], trajectory_pose_zs: Vec<f64>) -> Self {
        let mut counts: HashMap<u64, u32> = HashMap::new();
        let mut total: usize = 0;
        for p in src {
            let (px, py, pz) = (p.x as f64, p.y as f64, p.z as f64);
            if !(px.is_finite()
                && py.is_finite()
                && pz.is_finite()
                && px.abs() <= 1.0e8
                && py.abs() <= 1.0e8)
            {
                continue;
            }
            let key = pack_ground_cell(ground_cell_coord(px), ground_cell_coord(py));
            *counts.entry(key).or_insert(0) += 1;
            total += 1;
        }
        if total == 0 {
            return Self::default();
        }
        let mut cells: HashMap<u64, (u32, u32)> = HashMap::with_capacity(counts.len());
        let mut offset = 0u32;
        for (key, len) in counts {
            cells.insert(key, (offset, 0));
            offset = offset.saturating_add(len);
        }
        let mut points = vec![[0.0_f32; 3]; offset as usize];
        for p in src {
            let (px, py, pz) = (p.x as f64, p.y as f64, p.z as f64);
            if !(px.is_finite()
                && py.is_finite()
                && pz.is_finite()
                && px.abs() <= 1.0e8
                && py.abs() <= 1.0e8)
            {
                continue;
            }
            let key = pack_ground_cell(ground_cell_coord(px), ground_cell_coord(py));
            if let Some(&mut (base, ref mut len)) = cells.get_mut(&key) {
                let idx = (base + *len) as usize;
                if idx < points.len() {
                    points[idx] = [p.x, p.y, p.z];
                    *len += 1;
                }
            }
        }
        Self {
            cells,
            points,
            trajectory_pose_zs,
        }
    }

    // Filter unvisited ceiling slabs against visited trajectory Z bands when poses exist,
    // retaining all layers if filtering would otherwise discard every candidate.
    fn filter_layers_by_trajectory(&self, layers: Vec<f64>, support_height_m: f64) -> Vec<f64> {
        if self.trajectory_pose_zs.is_empty() || layers.len() <= 1 {
            return layers;
        }
        let kept: Vec<f64> = layers
            .iter()
            .copied()
            .filter(|&gz| {
                self.trajectory_pose_zs.iter().any(|&pz| {
                    let visited_ground_z = pz - support_height_m;
                    (gz - visited_ground_z).abs() <= GOAL_Z_TRAJ_GROUND_MARGIN_M
                })
            })
            .collect();
        if kept.is_empty() {
            layers
        } else {
            kept
        }
    }

    /// Returns ascending representative ground Z elevations for distinct floor layers near `(x, y)`.
    fn query_ground_layers(&self, x: f64, y: f64) -> Vec<f64> {
        if self.points.is_empty()
            || !x.is_finite()
            || !y.is_finite()
            || x.abs() > 1.0e8
            || y.abs() > 1.0e8
        {
            return Vec::new();
        }
        let cx = ground_cell_coord(x);
        let cy = ground_cell_coord(y);
        let r_sq = GOAL_Z_QUERY_RADIUS_M * GOAL_Z_QUERY_RADIUS_M;
        let mut local: Vec<LocalPoint> = Vec::new();

        for dx in -1..=1 {
            for dy in -1..=1 {
                let Some(&(base, len)) = self.cells.get(&pack_ground_cell(cx + dx, cy + dy)) else {
                    continue;
                };
                let start = base as usize;
                let end = start.saturating_add(len as usize).min(self.points.len());
                for &[px, py, pz] in &self.points[start..end] {
                    let ddx = px as f64 - x;
                    let ddy = py as f64 - y;
                    let dist_sq = ddx * ddx + ddy * ddy;
                    if dist_sq <= r_sq {
                        local.push(LocalPoint {
                            sub_x: (ddx / GOAL_Z_SUBCOL_M).floor() as i32,
                            sub_y: (ddy / GOAL_Z_SUBCOL_M).floor() as i32,
                            z: pz as f64,
                            dist_sq,
                        });
                    }
                }
            }
        }
        if local.is_empty() {
            return Vec::new();
        }

        // Filter vertical walls/trunks per 0.15 m sub-column so adjacent walls cannot
        // bridge stacked floor slabs into a single cluster.
        local.sort_by(|a, b| {
            a.sub_x
                .cmp(&b.sub_x)
                .then_with(|| a.sub_y.cmp(&b.sub_y))
                .then_with(|| a.z.total_cmp(&b.z))
        });
        let mut patches: Vec<SurfacePatch> = Vec::new();
        let mut spans: Vec<(usize, usize)> = Vec::new();
        let mut g_start = 0usize;
        while g_start < local.len() {
            let (sx, sy) = (local[g_start].sub_x, local[g_start].sub_y);
            let mut g_end = g_start + 1;
            while g_end < local.len()
                && local[g_end].sub_x == sx
                && local[g_end].sub_y == sy
            {
                g_end += 1;
            }
            let group = &local[g_start..g_end];
            spans.clear();
            let mut sp_start = 0usize;
            for i in 1..group.len() {
                if group[i].z - group[i - 1].z > GOAL_Z_SPAN_MERGE_GAP_M {
                    spans.push((sp_start, i));
                    sp_start = i;
                }
            }
            spans.push((sp_start, group.len()));

            for (si, &(s0, s1)) in spans.iter().enumerate() {
                let span = &group[s0..s1];
                let min_z = span[0].z;
                let max_z = span[span.len() - 1].z;
                if max_z - min_z > GOAL_Z_MAX_SURFACE_THICKNESS_M {
                    continue;
                }
                let has_headroom = match spans.get(si + 1) {
                    None => true,
                    Some(&(next_start, _)) => group[next_start].z - max_z >= GOAL_Z_MIN_HEADROOM_M,
                };
                if has_headroom {
                    let span_zs: Vec<f64> = span.iter().map(|p| p.z).collect();
                    let min_dist_sq = span
                        .iter()
                        .map(|p| p.dist_sq)
                        .fold(f64::INFINITY, f64::min);
                    patches.push(SurfacePatch {
                        z: lower_percentile_sorted(&span_zs, GOAL_Z_LOWER_PERCENTILE),
                        dist_sq: min_dist_sq,
                    });
                }
            }
            g_start = g_end;
        }

        if patches.is_empty() {
            patches.extend(
                local
                    .iter()
                    .map(|p| SurfacePatch {
                        z: p.z,
                        dist_sq: p.dist_sq,
                    }),
            );
        }
        patches.sort_by(|a, b| a.z.total_cmp(&b.z));

        let mut clusters: Vec<&[SurfacePatch]> = Vec::new();
        let mut c_start = 0usize;
        for i in 1..patches.len() {
            if patches[i].z - patches[i - 1].z >= GOAL_Z_FLOOR_SEPARATION_M {
                clusters.push(&patches[c_start..i]);
                c_start = i;
            }
        }
        clusters.push(&patches[c_start..]);

        // Drop isolated stray sky/foliage returns when a dense ground cluster dominates.
        let max_len = clusters.iter().map(|c| c.len()).max().unwrap_or(0);
        if clusters.len() > 1 && max_len >= 6 {
            clusters.retain(|c| c.len() >= 3 || (c.len() >= 2 && c.len() * 10 >= max_len));
        }

        let inner_r_sq = GOAL_Z_INNER_RADIUS_M * GOAL_Z_INNER_RADIUS_M;
        let mut layers = Vec::with_capacity(clusters.len());
        for cluster in clusters {
            let inner: Vec<f64> = cluster
                .iter()
                .filter(|p| p.dist_sq <= inner_r_sq)
                .map(|p| p.z)
                .collect();
            let ground_z = if inner.len() >= 3 {
                lower_percentile_sorted(&inner, GOAL_Z_LOWER_PERCENTILE)
            } else {
                let all_zs: Vec<f64> = cluster.iter().map(|p| p.z).collect();
                lower_percentile_sorted(&all_zs, GOAL_Z_LOWER_PERCENTILE)
            };
            layers.push(ground_z);
        }
        layers
    }
}

fn active_map_id_for_goal_z(state: &GatewayState) -> Option<String> {
    {
        let tel = state.telemetry.read();
        let nav_map = tel.nav.map_id.trim();
        if !nav_map.is_empty() && is_safe_map_name(nav_map) {
            return Some(nav_map.to_owned());
        }
        if let Some(ref m) = tel.map_runtime.active_map_id {
            let trimmed = m.trim();
            if !trimmed.is_empty() && is_safe_map_name(trimmed) {
                return Some(trimmed.to_owned());
            }
        }
    }
    let mode = state.mode_controller.current_status();
    if let Some(ref m) = mode.map_name {
        let trimmed = m.trim();
        if !trimmed.is_empty() && is_safe_map_name(trimmed) {
            return Some(trimmed.to_owned());
        }
    }
    // Avoid snapping to a stale active_map.txt after an explicit mapless switch.
    if mode.last_switched_at.is_some() {
        return None;
    }
    read_active_map_file(&state.config.maps_dir)
}

fn resolve_map_pcd_for_ground(maps_dir: &Path, map_id: &str) -> Option<PathBuf> {
    if !is_safe_map_name(map_id) || map_id == "operations" {
        return None;
    }
    let map_dir = maps_dir.join(map_id);
    for file in ["map.pcd", "preview.pcd"] {
        let candidate = map_dir.join(file);
        if fs::metadata(&candidate).is_ok_and(|m| m.is_file() && m.len() > 0) {
            return Some(candidate);
        }
    }
    None
}

fn resolve_map_trajectory_file(map_dir: &Path) -> Option<(PathBuf, u64, u128)> {
    for file in ["poses.txt", "trajectory.txt"] {
        let candidate = map_dir.join(file);
        if let Ok(meta) = fs::metadata(&candidate) {
            if meta.is_file() && meta.len() > 0 {
                let mtime_ns = meta
                    .modified()
                    .ok()
                    .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
                    .map(|d| d.as_nanos())
                    .unwrap_or(0);
                return Some((candidate, meta.len(), mtime_ns));
            }
        }
    }
    None
}

// Parse quantized visited pose Z bands from canonical poses.txt (`name x y z ...`) or
// trajectory.txt (`ts x y z ...`).
fn load_trajectory_pose_zs(path: &Path) -> Vec<f64> {
    let Ok(raw) = fs::read_to_string(path) else {
        return Vec::new();
    };
    let mut bins: Vec<i32> = Vec::new();
    for line in raw.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let mut parts = trimmed.split_ascii_whitespace();
        let _id_or_ts = parts.next();
        let (Some(xs), Some(ys), Some(zs)) = (parts.next(), parts.next(), parts.next()) else {
            continue;
        };
        let (Ok(x), Ok(y), Ok(z)) = (xs.parse::<f64>(), ys.parse::<f64>(), zs.parse::<f64>())
        else {
            continue;
        };
        if x.is_finite() && y.is_finite() && z.is_finite() && z.abs() <= 1.0e4 {
            bins.push((z * 20.0).round() as i32);
        }
    }
    bins.sort_unstable();
    bins.dedup();
    bins.into_iter().map(|b| b as f64 * 0.05).collect()
}

fn load_or_get_ground_index(state: &GatewayState, map_id: &str) -> Option<Arc<MapGroundIndex>> {
    let pcd_path = resolve_map_pcd_for_ground(&state.config.maps_dir, map_id)?;
    let meta = fs::metadata(&pcd_path).ok()?;
    let file_len = meta.len();
    let mtime_ns = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let traj_meta = pcd_path.parent().and_then(resolve_map_trajectory_file);
    let (traj_path, traj_len, traj_mtime_ns) = match traj_meta {
        Some((p, len, mt)) => (Some(p), len, mt),
        None => (None, 0, 0),
    };
    let content_epoch = {
        let tel = state.telemetry.read();
        if tel.map_runtime.active_map_id.as_deref() == Some(map_id) {
            tel.map_runtime.active_map_epoch
        } else {
            0
        }
    };
    let key = MapGroundCacheKey {
        map_id: map_id.to_owned(),
        pcd_path: pcd_path.clone(),
        content_epoch,
        file_len,
        mtime_ns,
        traj_path: traj_path.clone(),
        traj_len,
        traj_mtime_ns,
    };
    if let Some(hit) = state.map_ground_cache.lock().get(&key) {
        return Some(hit);
    }
    let sampled = match load_pcd_sampled_file(&pcd_path, GOAL_Z_MAX_INDEX_POINTS) {
        Ok(s) => s,
        Err(err) => {
            tracing::debug!(
                map_id = %map_id,
                path = %pcd_path.display(),
                error = %err,
                "ground Z index skipped unreadable map PCD"
            );
            return None;
        }
    };
    if sampled.points.is_empty() {
        return None;
    }
    let trajectory_pose_zs = traj_path
        .as_deref()
        .map(load_trajectory_pose_zs)
        .unwrap_or_default();
    let index = Arc::new(MapGroundIndex::from_points_and_trajectory(
        &sampled.points,
        trajectory_pose_zs,
    ));
    state.map_ground_cache.lock().insert(key, Arc::clone(&index));
    Some(index)
}

fn fallback_odom_z(state: &GatewayState) -> f64 {
    let tel = state.telemetry.read();
    if tel.odom.updated_at.is_none() {
        return 0.0;
    }
    let (_, _, mz, _, _, _) = GatewayState::resolved_odom_pose(&tel);
    if mz.is_finite() {
        mz
    } else {
        0.0
    }
}

// Resolve omitted 2D goal/preview/waypoint Z from the active map's ground elevation at (x, y)
// plus robot support_height_m; reject overlapping multi-floor ambiguity with 409; fall back to
// resolved odometry Z or 0.0 when no map or local surface points are present.
pub(crate) fn resolve_goal_z(
    state: &GatewayState,
    x: f64,
    y: f64,
    z: Option<f64>,
) -> Result<f64, GoalZError> {
    resolve_goal_z_for_map(state, None, x, y, z)
}

pub(crate) fn resolve_goal_z_for_map(
    state: &GatewayState,
    explicit_map: Option<&str>,
    x: f64,
    y: f64,
    z: Option<f64>,
) -> Result<f64, GoalZError> {
    if let Some(v) = z {
        return Ok(v);
    }
    let target_map = explicit_map
        .map(str::trim)
        .filter(|m| !m.is_empty() && is_safe_map_name(m))
        .map(str::to_owned)
        .or_else(|| active_map_id_for_goal_z(state));

    if let Some(map_id) = target_map {
        if let Some(index) = load_or_get_ground_index(state, &map_id) {
            let support_h = state.support_height_m();
            let layers = index.filter_layers_by_trajectory(index.query_ground_layers(x, y), support_h);
            if !layers.is_empty() {
                if layers.len() == 1 {
                    return Ok(layers[0] + support_h);
                }
                let floors = layers
                    .into_iter()
                    .map(|ground_z| FloorCandidate {
                        ground_z,
                        goal_z: ground_z + support_h,
                    })
                    .collect();
                return Err(GoalZError::AmbiguousFloor {
                    x,
                    y,
                    map_id,
                    support_height_m: support_h,
                    floors,
                });
            }
        }
    }
    Ok(fallback_odom_z(state))
}

pub(crate) async fn resolve_goal_z_async(
    state: &Arc<GatewayState>,
    x: f64,
    y: f64,
    z: Option<f64>,
) -> Result<f64, GoalZError> {
    if let Some(v) = z {
        return Ok(v);
    }
    let st = Arc::clone(state);
    tokio::task::spawn_blocking(move || resolve_goal_z(&st, x, y, None))
        .await
        .unwrap_or_else(|_| Ok(fallback_odom_z(state)))
}

pub(crate) async fn resolve_goal_z_for_map_async(
    state: &Arc<GatewayState>,
    explicit_map: Option<&str>,
    x: f64,
    y: f64,
    z: Option<f64>,
) -> Result<f64, GoalZError> {
    if let Some(v) = z {
        return Ok(v);
    }
    let st = Arc::clone(state);
    let map_owned = explicit_map.map(str::to_owned);
    tokio::task::spawn_blocking(move || {
        resolve_goal_z_for_map(&st, map_owned.as_deref(), x, y, None)
    })
    .await
    .unwrap_or_else(|_| Ok(fallback_odom_z(state)))
}

pub(crate) async fn dispatch_command_outcome<F>(
    rej_code: &'static str,
    fail_code: &'static str,
    err_code: &'static str,
    err_label: &str,
    f: F,
) -> Result<CommandOutcome, Response>
where
    F: FnOnce() -> Result<CommandOutcome, String> + Send + 'static,
{
    match tokio::task::spawn_blocking(f).await {
        Ok(Ok(outcome)) if outcome.accepted => Ok(outcome),
        Ok(Ok(outcome)) => Err(error_response(StatusCode::CONFLICT, rej_code, outcome.reason)),
        Ok(Err(err)) => Err(error_response(StatusCode::SERVICE_UNAVAILABLE, fail_code, err)),
        Err(err) => Err(error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            err_code,
            format!("{err_label} failed: {err}"),
        )),
    }
}

pub async fn post_nav_goal(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<GoalRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if !req.x.is_finite()
        || !req.y.is_finite()
        || req.z.is_some_and(|v| !v.is_finite())
        || req.yaw.is_some_and(|y| !y.is_finite())
    {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_goal",
            "goal coordinates must be finite",
        );
    }
    let goal_z = match resolve_goal_z_async(&state, req.x, req.y, req.z).await {
        Ok(v) => v,
        Err(err) => return err.into_response(),
    };
    if let Err(resp) = state.check_estop_clear("dispatch goal") {
        return resp;
    }

    let task_id = match req.task_id.filter(|s| !s.trim().is_empty()) {
        Some(raw) => {
            let trimmed = raw.trim().to_owned();
            if !is_safe_id(&trimmed) {
                return error_response(
                    StatusCode::BAD_REQUEST,
                    "invalid_task_id",
                    "task_id must start with an ASCII alphanumeric character",
                );
            }
            trimmed
        }
        None => format!("goal-{}", uuid::Uuid::new_v4()),
    };
    let dispatch = GoalDispatch {
        x: req.x,
        y: req.y,
        z: goal_z,
        yaw: req.yaw,
        task_id,
        acceptance_radius_m: req.acceptance_radius_m.unwrap_or(0.0),
        max_speed_mps: req.max_speed_mps.unwrap_or(0.0),
        continue_motion: req.continue_motion,
    };

    let backend = Arc::clone(&state.backend);
    let dispatch_clone = dispatch.clone();
    let outcome = match dispatch_command_outcome(
        "goal_rejected",
        "goal_failed",
        "goal_error",
        "goal dispatch",
        move || backend.send_nav_goal(&dispatch_clone),
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };

    let now = unix_now_s();
    {
        let mut tel = state.telemetry.write();
        tel.nav.lifecycle_state = enums::NavigationLifecycle::PLANNING;
        tel.nav.active_task_id = outcome.task_id.clone();
        tel.nav.active_request_id = outcome.request_id.clone();
        tel.nav.progress = 0.0;
        tel.nav.failure_code.clear();
        tel.nav.physical_settled = false;
        tel.nav.goal = Some([req.x, req.y, goal_z, req.yaw.unwrap_or(0.0)]);
        tel.nav.updated_at = Some(Instant::now());
    }
    record_nav_task(
        &state,
        NavTaskRecord {
            task_id: outcome.task_id.clone(),
            request_id: outcome.request_id.clone(),
            state: "PLANNING".to_owned(),
            goal: [req.x, req.y, goal_z, req.yaw.unwrap_or(0.0)],
            acceptance_radius_m: dispatch.acceptance_radius_m,
            max_speed_mps: dispatch.max_speed_mps,
            created_at: now,
            updated_at: now,
            reason: outcome.reason.clone(),
        },
    );
    state.runtime_logs.record(
        &format!("Navigation goal dispatched: {}", outcome.task_id),
        "ok",
        "nav",
        &format!("({:.2}, {:.2}, {:.2})", req.x, req.y, goal_z),
        "navigation",
    );
    let nav_status = {
        let tel = state.telemetry.read();
        state.navigation_status_json_locked(&tel, now)
    };
    state.emit_event("navigation_status", nav_status);
    let payload = json!({
        "ok": true,
        "accepted": true,
        "task_id": outcome.task_id,
        "request_id": outcome.request_id,
        "command": {
            "accepted": true,
            "task_id": outcome.task_id,
            "request_id": outcome.request_id,
            "reason": outcome.reason,
        },
        "goal": {"x": req.x, "y": req.y, "z": goal_z, "yaw": req.yaw.unwrap_or(0.0)},
        "reason": outcome.reason,
    });
    state.emit_event("goal", payload.clone());
    json_response(StatusCode::OK, payload)
}

pub async fn post_nav_cancel(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<CancelRequest>,
) -> Response {
    let task_id = req.task_id.unwrap_or_default();
    let reason = req.reason.unwrap_or_else(|| "operator cancel".to_owned());
    let backend = Arc::clone(&state.backend);
    let outcome = match dispatch_command_outcome(
        "cancel_rejected",
        "cancel_failed",
        "cancel_error",
        "cancel dispatch",
        move || backend.send_nav_simple(enums::NavigationCommandKind::TASK_CANCEL, &task_id, &reason),
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };
    {
        let mut tel = state.telemetry.write();
        tel.nav.lifecycle_state = enums::NavigationLifecycle::CANCELLED;
        tel.nav.goal = None;
        tel.nav.updated_at = Some(Instant::now());
    }
    let payload = json!({
        "ok": true,
        "accepted": outcome.accepted,
        "request_id": outcome.request_id,
        "task_id": outcome.task_id,
        "reason": outcome.reason,
    });
    state.emit_event("navigation_cancelled", payload.clone());
    json_response(StatusCode::OK, payload)
}

pub async fn post_nav_resume(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<CancelRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_motion_gate(caller, "resume navigation") {
        return resp;
    }
    let task_id = req.task_id.unwrap_or_default();
    let reason = req.reason.unwrap_or_else(|| "operator resume".to_owned());
    let backend = Arc::clone(&state.backend);
    let outcome = match dispatch_command_outcome(
        "resume_rejected",
        "resume_failed",
        "resume_error",
        "resume dispatch",
        move || {
            backend.send_nav_simple(
                enums::NavigationCommandKind::RESUME_AUTONOMY,
                &task_id,
                &reason,
            )
        },
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };
    state.invalidate_teleop_claims();
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "accepted": true,
            "request_id": outcome.request_id,
            "reason": outcome.reason,
        }),
    )
}

pub async fn get_nav_status(State(state): State<Arc<GatewayState>>) -> Response {
    let tel = state.telemetry.read();
    json_response(
        StatusCode::OK,
        state.navigation_status_json_locked(&tel, unix_now_s()),
    )
}

fn resolve_explore_target(
    mode: &ModeStatus,
    tel_exp: &ExplorationSnapshot,
    req_route: Option<&str>,
    req_map_id: Option<&str>,
) -> Result<(String, String), String> {
    let cfg_route = GatewayState::resolved_explore_route(mode, tel_exp)
        .map(str::to_owned)
        .or_else(|| {
            let r = tel_exp.route.trim();
            let m = tel_exp.map_id.trim();
            // Treat non-default route/map_id or prior daemon/start update as configured.
            let configured =
                tel_exp.updated_at.is_some() || !m.is_empty() || (!r.is_empty() && r != "live");
            configured.then(|| {
                if !r.is_empty() {
                    r.to_ascii_lowercase()
                } else if !m.is_empty() {
                    "map".to_owned()
                } else {
                    "live".to_owned()
                }
            })
        });
    let cfg_map_id = if !tel_exp.map_id.trim().is_empty() {
        tel_exp.map_id.trim().to_owned()
    } else if mode.mode == "explore" {
        mode.map_name.as_deref().unwrap_or("").trim().to_owned()
    } else {
        String::new()
    };

    let explicit_route = req_route
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_ascii_lowercase);
    let explicit_map_id = req_map_id
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned);

    if let Some(ref active_route) = cfg_route {
        if let Some(ref r) = explicit_route {
            if r != active_route {
                return Err(format!(
                    "Configured exploration route is '{active_route}', requested '{r}'; use /api/v1/mode/switch to change route or map"
                ));
            }
        }
        if let Some(ref m) = explicit_map_id {
            if m != &cfg_map_id {
                return Err(format!(
                    "Configured exploration map_id is '{cfg_map_id}', requested '{m}'; use /api/v1/mode/switch to change route or map"
                ));
            }
        }
        return Ok((active_route.clone(), cfg_map_id));
    }

    Ok((
        explicit_route.unwrap_or_else(|| "live".to_owned()),
        explicit_map_id.unwrap_or_default(),
    ))
}

pub async fn post_exploration_start(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<ExplorationRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_motion_gate(caller, "start exploration") {
        return resp;
    }
    let mode = state.mode_controller.current_status();
    let (route, map_id) = {
        let tel = state.telemetry.read();
        match resolve_explore_target(
            &mode,
            &tel.exploration,
            req.route.as_deref(),
            req.map_id.as_deref(),
        ) {
            Ok(pair) => pair,
            Err(msg) => {
                return error_response(StatusCode::CONFLICT, "explore_route_mismatch", msg);
            }
        }
    };
    let reason = req
        .reason
        .unwrap_or_else(|| "operator start exploration".to_owned());
    let run_id = format!("exp-run-{}", uuid::Uuid::new_v4().simple());
    let product_session_id = state.product_session_id.clone();
    let backend = Arc::clone(&state.backend);
    let (route_c, map_c, run_c, sess_c) = (
        route.clone(),
        map_id.clone(),
        run_id.clone(),
        product_session_id.clone(),
    );
    let outcome = match dispatch_command_outcome(
        "exploration_rejected",
        "exploration_failed",
        "exploration_error",
        "exploration start",
        move || backend.send_explore_start(&run_c, &sess_c, &route_c, &map_c, &reason),
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };

    let effective_run_id = if outcome.task_id.is_empty() {
        run_id
    } else {
        outcome.task_id
    };
    {
        let mut tel = state.telemetry.write();
        tel.exploration.active = true;
        tel.exploration.run_id = effective_run_id.clone();
        tel.exploration.product_session_id = product_session_id.clone();
        tel.exploration.state = "running".to_owned();
        tel.exploration.route = route.clone();
        tel.exploration.map_id = map_id.clone();
        tel.exploration.reason = outcome.reason.clone();
        tel.exploration.updated_at = Some(Instant::now());
    }
    let payload = json!({
        "ok": true,
        "accepted": true,
        "active": true,
        "run_id": effective_run_id,
        "product_session_id": product_session_id,
        "state": "running",
        "route": route,
        "map_id": map_id,
        "request_id": outcome.request_id,
    });
    state.emit_event("exploration", payload.clone());
    json_response(StatusCode::OK, payload)
}

async fn set_exploration_paused(
    state: Arc<GatewayState>,
    headers: HeaderMap,
    req: ExplorationRequest,
    pause: bool,
) -> Response {
    if !pause {
        let caller = caller_client_id(req.client_id.as_deref(), &headers);
        if let Err(resp) = state.check_motion_gate(caller, "resume exploration") {
            return resp;
        }
    }
    let (action, kind, next_state, default_reason, rej_code, fail_code, err_code) = if pause {
        (
            "pause",
            enums::ExplorationCommandKind::PAUSE,
            "paused",
            "operator pause exploration",
            "exploration_pause_rejected",
            "exploration_pause_failed",
            "exploration_pause_error",
        )
    } else {
        (
            "resume",
            enums::ExplorationCommandKind::RESUME,
            "running",
            "operator resume exploration",
            "exploration_resume_rejected",
            "exploration_resume_failed",
            "exploration_resume_error",
        )
    };
    let Some((run_id, product_session_id)) = state.active_explore_identity() else {
        return error_response(
            StatusCode::CONFLICT,
            "exploration_not_active",
            format!("No active exploration run to {action}"),
        );
    };
    let reason = req.reason.unwrap_or_else(|| default_reason.to_owned());
    let backend = Arc::clone(&state.backend);
    let (run_c, sess_c) = (run_id.clone(), product_session_id.clone());
    let err_label = format!("exploration {action}");
    let outcome = match dispatch_command_outcome(
        rej_code,
        fail_code,
        err_code,
        &err_label,
        move || backend.send_explore_command(kind, &run_c, &sess_c, "", "", &reason),
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };

    let (route, map_id) = {
        let mut tel = state.telemetry.write();
        tel.exploration.active = true;
        tel.exploration.run_id = run_id.clone();
        tel.exploration.product_session_id = product_session_id.clone();
        tel.exploration.state = next_state.to_owned();
        tel.exploration.reason = outcome.reason.clone();
        tel.exploration.updated_at = Some(Instant::now());
        (tel.exploration.route.clone(), tel.exploration.map_id.clone())
    };
    let payload = json!({
        "ok": true,
        "accepted": true,
        "active": true,
        "exploring": true,
        "paused": pause,
        "run_id": run_id,
        "product_session_id": product_session_id,
        "state": next_state,
        "route": route,
        "map_id": map_id,
        "request_id": outcome.request_id,
        "reason": outcome.reason,
    });
    state.emit_event("exploration", payload.clone());
    json_response(StatusCode::OK, payload)
}

pub async fn post_exploration_pause(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<ExplorationRequest>,
) -> Response {
    set_exploration_paused(state, headers, req, true).await
}

pub async fn post_exploration_resume(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    OptionalJsonBody(req): OptionalJsonBody<ExplorationRequest>,
) -> Response {
    set_exploration_paused(state, headers, req, false).await
}

pub async fn post_exploration_stop(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<ExplorationRequest>,
) -> Response {
    let reason = req
        .reason
        .unwrap_or_else(|| "operator stop exploration".to_owned());
    let Some((run_id, product_session_id)) = state.active_explore_identity() else {
        {
            let mut tel = state.telemetry.write();
            tel.exploration.active = false;
            tel.exploration.state = "idle".to_owned();
            tel.exploration.updated_at = Some(Instant::now());
        }
        return json_response(
            StatusCode::OK,
            json!({
                "ok": true,
                "accepted": true,
                "active": false,
                "state": "idle",
                "reason": "exploration_already_stopped",
            }),
        );
    };
    let backend = Arc::clone(&state.backend);
    let (run_c, sess_c) = (run_id.clone(), product_session_id.clone());
    let outcome = match dispatch_command_outcome(
        "exploration_stop_rejected",
        "exploration_stop_failed",
        "exploration_stop_error",
        "exploration stop",
        move || backend.send_explore_stop(&run_c, &sess_c, &reason),
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };
    {
        let mut tel = state.telemetry.write();
        tel.exploration.active = false;
        tel.exploration.state = "cancelled".to_owned();
        tel.exploration.reason = outcome.reason.clone();
        tel.exploration.updated_at = Some(Instant::now());
    }
    let payload = json!({
        "ok": true,
        "accepted": true,
        "active": false,
        "run_id": run_id,
        "product_session_id": product_session_id,
        "state": "cancelled",
        "request_id": outcome.request_id,
        "reason": outcome.reason,
    });
    state.emit_event("exploration", payload.clone());
    json_response(StatusCode::OK, payload)
}

// Project GET /api/v1/explore/status with parity to Python `explore_status_payload`,
// preferring fresh `explore_status.json` from `lingtu_explore_dds` when available.
pub(crate) fn build_explore_status_payload(
    snapshot: Option<&Value>,
    tel_exp: &ExplorationSnapshot,
    mode: &ModeStatus,
) -> Value {
    let mode_route = GatewayState::resolved_explore_route(mode, tel_exp);
    if let Some(snap) = snapshot {
        let active = explore_snapshot_active(snap);
        let map_obj = snap
            .get("map")
            .filter(|v| v.is_object())
            .cloned()
            .unwrap_or_else(|| json!({}));
        let map_id = map_obj
            .get("map_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let run_id = snap
            .get("exploration_run_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let route = snap
            .get("route")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .or(mode_route)
            .unwrap_or("live");
        let state_name = snap
            .get("state")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or(if active { "running" } else { "idle" });
        let reason = snap.get("reason").and_then(Value::as_str).unwrap_or("");
        return json!({
            "available": true,
            "backend": "tare",
            "exploring": active,
            "active": active,
            "paused": snap.get("paused").and_then(Value::as_bool).unwrap_or(false),
            "ready": snap.get("ready").and_then(Value::as_bool).unwrap_or(false),
            "run_id": run_id,
            "exploration_run_id": run_id,
            "state": state_name,
            "route": route,
            "map_id": map_id,
            "map": map_obj,
            "reason": reason,
            "pending_goal": snap.get("pending_goal").cloned().unwrap_or(Value::Null),
            "pending_segment": snap.get("pending_segment").cloned().unwrap_or(Value::Null),
            "planner": snap.get("planner").cloned().unwrap_or(Value::Null),
            "counters": snap.get("counters").cloned().unwrap_or(Value::Null),
            "run_event_outbox": snap.get("run_event_outbox").cloned().unwrap_or(Value::Null),
            "tare": {
                "runtime": "native_dds",
                "active": active,
            },
        });
    }

    let route = if !tel_exp.route.trim().is_empty() {
        tel_exp.route.as_str()
    } else if let Some(r) = mode_route {
        r
    } else if mode.map_name.as_deref().is_some_and(|s| !s.is_empty()) {
        "map"
    } else {
        "live"
    };
    let map_id = if !tel_exp.map_id.trim().is_empty() {
        tel_exp.map_id.as_str()
    } else {
        mode.map_name.as_deref().unwrap_or("")
    };
    json!({
        "available": true,
        "backend": "tare",
        "exploring": tel_exp.active,
        "active": tel_exp.active,
        "paused": tel_exp.state == "paused",
        "ready": false,
        "run_id": tel_exp.run_id,
        "exploration_run_id": tel_exp.run_id,
        "state": tel_exp.state,
        "route": route,
        "map_id": map_id,
        "map": Value::Null,
        "reason": tel_exp.reason,
        "pending_goal": Value::Null,
        "pending_segment": Value::Null,
        "planner": Value::Null,
        "counters": Value::Null,
        "run_event_outbox": Value::Null,
        "tare": {
            "runtime": "native_dds",
            "active": tel_exp.active,
        },
    })
}

pub async fn get_exploration_status(State(state): State<Arc<GatewayState>>) -> Response {
    let explicit_file = std::env::var("LINGTU_EXPLORE_STATUS_FILE")
        .ok()
        .is_some_and(|v| !v.trim().is_empty());
    let live_snap = if state.backend.is_live_zenoh() || explicit_file {
        let max_age_s = std::env::var("LINGTU_EXPLORE_STATUS_MAX_AGE_S")
            .ok()
            .and_then(|raw| raw.trim().parse::<f64>().ok())
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(6.0);
        tokio::task::spawn_blocking(move || {
            read_fresh_status_file(&explore_status_file(), "stamp_s", max_age_s)
        })
        .await
        .ok()
        .flatten()
    } else {
        None
    };
    let mode = state.mode_controller.current_status();
    let estop_latched = state.is_estop_latched();
    let tel = state.telemetry.read();

    let snap_u64 = |k1: &str, ptr: &str| {
        live_snap.as_ref().and_then(|s| {
            s.get(k1)
                .and_then(Value::as_u64)
                .or_else(|| s.pointer(ptr).and_then(Value::as_u64))
        })
    };
    let frontier_count = snap_u64("frontier_count", "/planner/frontier_clusters")
        .or(tel.exploration.frontier_count)
        .unwrap_or(0);
    let frontier_cells = snap_u64("frontier_cells", "/planner/frontier_cells")
        .or(tel.exploration.frontier_cells)
        .unwrap_or(0);

    let mut payload = build_explore_status_payload(live_snap.as_ref(), &tel.exploration, &mode);
    let active = tel.exploration.active
        || payload.get("active").and_then(Value::as_bool).unwrap_or(false);
    let snap_ready = live_snap
        .as_ref()
        .and_then(|s| s.get("ready").and_then(Value::as_bool));
    let snap_reason = payload
        .get("reason")
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned);

    let mut blockers = tel.exploration.blockers.clone();
    if estop_latched && !blockers.iter().any(|b| b == "estop_latched") {
        blockers.push("estop_latched".to_owned());
    }
    if snap_ready == Some(false) {
        let b = snap_reason
            .clone()
            .unwrap_or_else(|| "exploration_not_ready".to_owned());
        if !blockers.iter().any(|x| x == &b) {
            blockers.push(b);
        }
    }
    let can_start = tel
        .exploration
        .can_start
        .unwrap_or(!active && blockers.is_empty());

    if let Some(obj) = payload.as_object_mut() {
        obj.insert("frontier_count".to_owned(), json!(frontier_count));
        obj.insert("frontier_cells".to_owned(), json!(frontier_cells));
        obj.insert("can_start".to_owned(), json!(can_start));
        obj.insert("blockers".to_owned(), json!(blockers));
        if active {
            obj.insert("exploring".to_owned(), json!(true));
            obj.insert("active".to_owned(), json!(true));
        }
        if (tel.exploration.active || tel.exploration.state != "idle")
            && obj.get("state").and_then(Value::as_str).unwrap_or("") == "idle"
        {
            obj.insert("state".to_owned(), json!(tel.exploration.state));
        }
        if !tel.exploration.reason.is_empty()
            && obj.get("reason").and_then(Value::as_str).unwrap_or("").is_empty()
        {
            obj.insert("reason".to_owned(), json!(tel.exploration.reason));
        }
        if let Some(tare) = obj.get_mut("tare").and_then(Value::as_object_mut) {
            tare.insert("frontier_count".to_owned(), json!(frontier_count));
            tare.insert("frontier_cells".to_owned(), json!(frontier_cells));
        }
    }
    json_response(StatusCode::OK, payload)
}

fn record_nav_task(state: &GatewayState, record: NavTaskRecord) {
    let mut tasks = state.nav_tasks.write();
    tasks.retain(|t| t.task_id != record.task_id);
    tasks.push(record);
    if tasks.len() > 200 {
        let excess = tasks.len() - 200;
        tasks.drain(0..excess);
    }
}

fn update_nav_task_state(state: &GatewayState, task_id: &str, new_state: &str, reason: &str) {
    let mut tasks = state.nav_tasks.write();
    if let Some(t) = tasks.iter_mut().find(|t| t.task_id == task_id) {
        t.state = new_state.to_owned();
        t.updated_at = unix_now_s();
        if !reason.is_empty() {
            t.reason = reason.to_owned();
        }
    }
}

#[derive(Debug, Deserialize)]
pub struct PlanPreviewRequest {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: Option<f64>,
    #[serde(default)]
    pub acceptance_radius_m: Option<f64>,
    #[serde(default)]
    pub timeout_s: Option<f64>,
}

#[derive(Debug, Deserialize)]
pub struct GoalCandidateRequest {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: Option<f64>,
    #[serde(default)]
    pub yaw: Option<f64>,
    #[serde(default)]
    pub label: Option<String>,
    #[serde(default)]
    pub preview: bool,
    #[serde(default)]
    pub acceptance_radius_m: Option<f64>,
}

#[derive(Debug, Default, Deserialize)]
pub struct TaskControlRequest {
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

#[derive(Debug, Deserialize)]
pub struct DirectedExploreRequest {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: f64,
    #[serde(default)]
    pub ttl_s: Option<f64>,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

fn read_json_shm(path: &Path) -> Option<Value> {
    if !path.is_file() {
        return None;
    }
    fs::read_to_string(path)
        .ok()
        .and_then(|s| serde_json::from_str::<Value>(&s).ok())
}

pub async fn get_nav_dds_snapshot(State(state): State<Arc<GatewayState>>) -> Response {
    let nav_path = nav_status_file();
    let trav_path = traversability_status_file();
    let (mut nav_endpoint, trav_endpoint) = tokio::task::spawn_blocking(move || {
        (read_json_shm(&nav_path), read_json_shm(&trav_path))
    })
    .await
    .unwrap_or((None, None));
    if let Some(Value::Object(ref mut ep)) = nav_endpoint {
        ep.entry("planning_frame_id".to_owned())
            .or_insert_with(|| json!("map"));
        let active_local = ep
            .get("local_path_points")
            .and_then(Value::as_u64)
            .unwrap_or(0)
            >= 2;
        if let Some(Value::Object(ref mut ll)) = ep.get_mut("last_local") {
            ll.entry("tracking".to_owned())
                .or_insert_with(|| json!({"active": active_local}));
        }
    }

    let tel = state.telemetry.read();
    let map_pts = |pts: &[[f64; 3]]| -> Value {
        let points: Vec<Value> = pts
            .iter()
            .map(|p| json!({"x": p[0], "y": p[1], "z": p[2], "frame_id": "map"}))
            .collect();
        json!({"count": points.len(), "points": points, "frame_id": "map"})
    };
    let global_path = map_pts(&tel.nav.global_path);
    let local_path = map_pts(&tel.nav.local_path);
    let freshness = Duration::from_secs(DEFAULT_FRESHNESS_SECS);
    let nav_fresh = tel
        .nav
        .nav_state_updated_at
        .is_some_and(|t| t.elapsed() <= freshness);
    let nav_state = json!({
        "state": GatewayState::nav_lifecycle_name(tel.nav.lifecycle_state),
        "lifecycle_state": tel.nav.lifecycle_state,
        "control_mode": GatewayState::control_mode_name(tel.nav.control_mode),
        "active_task_id": tel.nav.active_task_id,
        "active_request_id": tel.nav.active_request_id,
        "map_id": tel.nav.map_id,
        "progress": tel.nav.progress,
        "authority": tel.nav.authority,
        "hold_reason": tel.nav.hold_reason,
        "failure_code": tel.nav.failure_code,
        "physical_settled": nav_fresh && tel.nav.physical_settled,
    });
    let cmd_vel = nav_endpoint
        .as_ref()
        .and_then(|ep| ep.get("final_cmd_vel"))
        .and_then(Value::as_object)
        .map(|c| {
            json!({
                "frame_id": "base_link",
                "linear": {
                    "x": c.get("vx").and_then(Value::as_f64).unwrap_or(0.0),
                    "y": c.get("vy").and_then(Value::as_f64).unwrap_or(0.0),
                    "z": 0.0,
                },
                "angular": {
                    "x": 0.0,
                    "y": 0.0,
                    "z": c.get("wz").and_then(Value::as_f64).unwrap_or(0.0),
                },
                "active_source": "native_nav_endpoint",
                "final_output_confirmed": nav_endpoint
                    .as_ref()
                    .and_then(|e| e.get("publish_cmd_vel"))
                    .and_then(Value::as_bool)
                    .unwrap_or(false),
            })
        });

    json_response(
        StatusCode::OK,
        json!({
            "schema_version": "lingtu.navigation.dds_snapshot.v1",
            "global_path": global_path,
            "local_path": local_path,
            "cmd_vel": cmd_vel,
            "nav_endpoint": nav_endpoint,
            "traversability_endpoint": trav_endpoint,
            "navigation_state": nav_state,
            "ts": unix_now_s(),
        }),
    )
}

fn plan_preview_json(
    plan: &crate::state::PlanPreviewOutcome,
    requested_goal: [f64; 3],
    ts: f64,
) -> Value {
    let distance_m: f64 = plan
        .path
        .windows(2)
        .map(|seg| {
            let dx = seg[1][0] - seg[0][0];
            let dy = seg[1][1] - seg[0][1];
            let dz = seg[1][2] - seg[0][2];
            (dx * dx + dy * dy + dz * dz).sqrt()
        })
        .sum();
    let path: Vec<Value> = plan
        .path
        .iter()
        .map(|p| json!({"x": p[0], "y": p[1], "z": p[2]}))
        .collect();
    let reasons = if plan.reason.is_empty() {
        json!([])
    } else {
        json!([plan.reason])
    };
    json!({
        "schema_version": 1,
        "ok": true,
        "read_only": true,
        "motion_published": false,
        "frame_id": "map",
        "feasible": plan.feasible,
        "start_valid": plan.start_valid,
        "reason": plan.reason,
        "reasons": reasons,
        "elapsed_ms": plan.elapsed_ms,
        "planner": plan.planner,
        "start": {"x": plan.start[0], "y": plan.start[1], "z": plan.start[2]},
        "goal": {"x": requested_goal[0], "y": requested_goal[1], "z": requested_goal[2]},
        "path": path,
        "path_points": plan.path.len(),
        "count": plan.path.len(),
        "distance_m": distance_m,
        "ts": ts,
    })
}

pub async fn post_nav_plan(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<PlanPreviewRequest>,
) -> Response {
    if !req.x.is_finite()
        || !req.y.is_finite()
        || req.z.is_some_and(|v| !v.is_finite())
        || req.acceptance_radius_m.is_some_and(|v| !v.is_finite() || v < 0.0)
        || req.timeout_s.is_some_and(|v| !v.is_finite() || v <= 0.0)
    {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_plan_request",
            "Plan preview coordinates must be finite",
        );
    }
    let backend = Arc::clone(&state.backend);
    let radius = req.acceptance_radius_m.unwrap_or(0.5);
    let timeout_s = req.timeout_s.unwrap_or(3.0).clamp(0.2, 15.0);
    let z = match resolve_goal_z_async(&state, req.x, req.y, req.z).await {
        Ok(v) => v,
        Err(err) => return err.into_response(),
    };
    let (x, y, z) = (req.x, req.y, z);
    let res = tokio::task::spawn_blocking(move || {
        backend.send_plan_preview(x, y, z, radius, timeout_s)
    })
    .await;

    match res {
        Ok(Ok(plan)) => json_response(
            StatusCode::OK,
            plan_preview_json(&plan, [x, y, z], unix_now_s()),
        ),
        Ok(Err(err)) => error_response(StatusCode::SERVICE_UNAVAILABLE, "plan_preview_failed", err),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "plan_preview_error",
            format!("plan preview task failed: {err}"),
        ),
    }
}

fn goal_candidate_response(
    ok: bool,
    status: &str,
    target: Value,
    preview: Value,
    reasons: Vec<String>,
    error: Option<String>,
    ts: f64,
) -> Response {
    json_response(
        StatusCode::OK,
        json!({
            "schema_version": 1,
            "ok": ok,
            "status": status,
            "motion_published": false,
            "target": target,
            "preview": preview,
            "reasons": reasons,
            "error": error,
            "ts": ts,
        }),
    )
}

pub async fn post_nav_goal_candidate(
    State(state): State<Arc<GatewayState>>,
    JsonBody(req): JsonBody<GoalCandidateRequest>,
) -> Response {
    let ts = unix_now_s();
    if !req.x.is_finite()
        || !req.y.is_finite()
        || req.z.is_some_and(|v| !v.is_finite())
        || req.yaw.is_some_and(|y| !y.is_finite())
    {
        let msg = "goal candidate coordinates must be finite".to_owned();
        return goal_candidate_response(
            false,
            "invalid",
            Value::Null,
            Value::Null,
            vec![msg.clone()],
            Some(msg),
            ts,
        );
    }
    let goal_z = match resolve_goal_z_async(&state, req.x, req.y, req.z).await {
        Ok(v) => v,
        Err(err) => return err.into_response(),
    };

    let target = json!({
        "x": req.x,
        "y": req.y,
        "z": goal_z,
        "yaw": req.yaw.unwrap_or(0.0),
        "label": req.label,
        "frame_id": "map",
        "ts": ts,
    });

    if !req.preview {
        return goal_candidate_response(true, "constructed", target, Value::Null, Vec::new(), None, ts);
    }

    let backend = Arc::clone(&state.backend);
    let radius = req.acceptance_radius_m.unwrap_or(0.5);
    let (x, y, z) = (req.x, req.y, goal_z);
    let res =
        tokio::task::spawn_blocking(move || backend.send_plan_preview(x, y, z, radius, 3.0)).await;
    match res {
        Ok(Ok(plan)) => {
            let status = if plan.feasible {
                "preview_feasible"
            } else {
                "preview_infeasible"
            };
            let reasons = if plan.reason.is_empty() {
                Vec::new()
            } else {
                vec![plan.reason.clone()]
            };
            goal_candidate_response(
                true,
                status,
                target,
                plan_preview_json(&plan, [x, y, z], ts),
                reasons,
                None,
                ts,
            )
        }
        Ok(Err(err)) => goal_candidate_response(
            false,
            "preview_unavailable",
            target,
            Value::Null,
            vec![err.clone()],
            Some(err),
            ts,
        ),
        Err(err) => error_response(
            StatusCode::INTERNAL_SERVER_ERROR,
            "goal_candidate_error",
            format!("goal candidate preview failed: {err}"),
        ),
    }
}

pub async fn get_nav_tasks(State(state): State<Arc<GatewayState>>) -> Response {
    let tasks: Vec<NavTaskRecord> = state.nav_tasks.read().iter().rev().cloned().collect();
    let active_task_id = state.telemetry.read().nav.active_task_id.clone();
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "active_task_id": if active_task_id.is_empty() { Value::Null } else { Value::String(active_task_id) },
            "count": tasks.len(),
            "tasks": tasks,
            "ts": unix_now_s(),
        }),
    )
}

pub async fn post_nav_tasks(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<GoalRequest>,
) -> Response {
    post_nav_goal(State(state), headers, JsonBody(req)).await
}

fn task_status_object(
    task_id: &str,
    request_id: &str,
    state_name: &str,
    reason: &str,
) -> Value {
    let code = match state_name {
        "PLANNING" => enums::NavigationLifecycle::PLANNING,
        "EXECUTING" => enums::NavigationLifecycle::EXECUTING,
        "PAUSED" => enums::NavigationLifecycle::PAUSED,
        "RECOVERING" => enums::NavigationLifecycle::RECOVERING,
        "SUCCESS" => enums::NavigationLifecycle::SUCCESS,
        "FAILED" => enums::NavigationLifecycle::FAILED,
        "CANCELLED" => enums::NavigationLifecycle::CANCELLED,
        _ => enums::NavigationLifecycle::IDLE,
    };
    json!({
        "task_id": task_id,
        "request_id": request_id,
        "lifecycle_state": code,
        "lifecycle_state_name": state_name,
        "state_name": state_name,
        "reason": reason,
    })
}

fn nav_task_lookup_response(state: &GatewayState, by_request: bool, key: &str) -> Response {
    let record = {
        let tasks = state.nav_tasks.read();
        if by_request {
            tasks.iter().rev().find(|t| t.request_id == key).cloned()
        } else {
            tasks.iter().find(|t| t.task_id == key).cloned()
        }
    };
    if let Some(rec) = record {
        let status = task_status_object(&rec.task_id, &rec.request_id, &rec.state, &rec.reason);
        let mut obj = json!({
            "ok": true,
            "found": true,
            "task_id": rec.task_id,
            "request_id": rec.request_id,
            "state": rec.state,
            "status": status,
            "task": rec,
        });
        if !by_request {
            if let Some(m) = obj.as_object_mut() {
                m.insert("goal".to_owned(), json!({"x": rec.goal[0], "y": rec.goal[1], "z": rec.goal[2], "yaw": rec.goal[3]}));
                m.insert("acceptance_radius_m".to_owned(), json!(rec.acceptance_radius_m));
                m.insert("max_speed_mps".to_owned(), json!(rec.max_speed_mps));
                m.insert("created_at".to_owned(), json!(rec.created_at));
                m.insert("updated_at".to_owned(), json!(rec.updated_at));
                m.insert("reason".to_owned(), json!(rec.reason));
            }
        }
        return json_response(StatusCode::OK, obj);
    }
    let tel = state.telemetry.read();
    let active_match = if by_request {
        !tel.nav.active_request_id.is_empty() && tel.nav.active_request_id == key
    } else {
        !tel.nav.active_task_id.is_empty() && tel.nav.active_task_id == key
    };
    if active_match {
        let state_name = GatewayState::nav_lifecycle_name(tel.nav.lifecycle_state);
        let status = task_status_object(
            &tel.nav.active_task_id,
            &tel.nav.active_request_id,
            state_name,
            &tel.nav.hold_reason,
        );
        let mut obj = json!({
            "ok": true,
            "found": true,
            "task_id": tel.nav.active_task_id,
            "request_id": tel.nav.active_request_id,
            "state": state_name,
            "status": status,
        });
        if !by_request {
            if let Some(m) = obj.as_object_mut() {
                m.insert("progress".to_owned(), json!(tel.nav.progress));
                m.insert("goal".to_owned(), json!(tel.nav.goal.map(|g| json!({"x": g[0], "y": g[1], "z": g[2], "yaw": g[3]}))));
                m.insert("reason".to_owned(), json!(tel.nav.hold_reason));
            }
        }
        return json_response(StatusCode::OK, obj);
    }
    let id_field = if by_request { "request_id" } else { "task_id" };
    json_response(StatusCode::OK, json!({"ok": true, "found": false, id_field: key, "status": Value::Null}))
}

pub async fn get_nav_task(
    State(state): State<Arc<GatewayState>>,
    AxumPath(task_id): AxumPath<String>,
) -> Response {
    if !is_safe_id(&task_id) {
        return error_response(StatusCode::BAD_REQUEST, "invalid_task_id", "Invalid navigation task_id");
    }
    nav_task_lookup_response(&state, false, &task_id)
}

pub async fn get_nav_goal_status(
    State(state): State<Arc<GatewayState>>,
    AxumPath(request_id): AxumPath<String>,
) -> Response {
    let clean = request_id.trim();
    if clean.is_empty() || clean.len() > 128 {
        return error_response(StatusCode::BAD_REQUEST, "invalid_request_id", "Invalid navigation request_id");
    }
    nav_task_lookup_response(&state, true, clean)
}

#[derive(Debug, Deserialize)]
pub struct TaskSpeedLimitRequest {
    #[serde(alias = "speed", alias = "max_speed")]
    pub max_speed_mps: f64,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default, alias = "client")]
    pub client_id: Option<String>,
}

pub async fn post_nav_task_speed_limit(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    AxumPath(task_id): AxumPath<String>,
    JsonBody(req): JsonBody<TaskSpeedLimitRequest>,
) -> Response {
    if !is_safe_id(&task_id) {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_task_id",
            "Invalid navigation task_id",
        );
    }
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if !req.max_speed_mps.is_finite() || req.max_speed_mps <= 0.0 || req.max_speed_mps > 5.0 {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_speed",
            "max_speed_mps must be finite and within (0.0, 5.0]",
        );
    }
    let reason = req
        .reason
        .unwrap_or_else(|| format!("task {task_id} speed limit {:.2}", req.max_speed_mps));
    let backend = Arc::clone(&state.backend);
    let speed = req.max_speed_mps;
    let task_id_owned = task_id.clone();
    let outcome = match dispatch_command_outcome(
        "speed_limit_rejected",
        "speed_limit_failed",
        "speed_limit_error",
        "task speed limit",
        move || backend.set_task_speed_limit(&task_id_owned, speed, &reason),
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };
    {
        let mut tasks = state.nav_tasks.write();
        if let Some(t) = tasks.iter_mut().find(|t| t.task_id == task_id) {
            t.max_speed_mps = speed;
            t.updated_at = unix_now_s();
        }
    }
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "accepted": true,
            "task_id": task_id,
            "max_speed_mps": speed,
            "request_id": outcome.request_id,
            "reason": outcome.reason,
        }),
    )
}

async fn handle_nav_task_control(
    state: Arc<GatewayState>,
    headers: Option<&HeaderMap>,
    task_id: String,
    req: TaskControlRequest,
    kind: i32,
) -> Response {
    if !is_safe_id(&task_id) {
        return error_response(StatusCode::BAD_REQUEST, "invalid_task_id", "Invalid navigation task_id");
    }
    let (
        default_reason,
        next_state,
        next_lifecycle,
        status_label,
        event_name,
        ok_status,
        rej,
        fail,
        err_code,
        err_label,
    ) = match kind {
        enums::NavigationCommandKind::TASK_CANCEL => (
            "operator task cancel", "CANCELLED", enums::NavigationLifecycle::CANCELLED,
            "cancel_requested", "navigation_cancelled", StatusCode::OK,
            "cancel_rejected", "cancel_failed", "cancel_error", "task cancel",
        ),
        enums::NavigationCommandKind::PAUSE_TASK => (
            "operator task pause", "PAUSED", enums::NavigationLifecycle::PAUSED,
            "pause_requested", "navigation_paused", StatusCode::ACCEPTED,
            "pause_rejected", "pause_failed", "pause_error", "task pause",
        ),
        _ => (
            "operator task resume", "EXECUTING", enums::NavigationLifecycle::EXECUTING,
            "resume_requested", "navigation_resumed", StatusCode::ACCEPTED,
            "resume_rejected", "resume_failed", "resume_error", "task resume",
        ),
    };
    if kind == enums::NavigationCommandKind::RESUME_TASK {
        let caller = headers.and_then(|h| caller_client_id(req.client_id.as_deref(), h));
        if let Err(resp) = state.check_motion_gate(caller, "resume navigation task") {
            return resp;
        }
    }
    let reason = req.reason.unwrap_or_else(|| default_reason.to_owned());
    let backend = Arc::clone(&state.backend);
    let (tid_c, reason_c) = (task_id.clone(), reason.clone());
    let outcome = match dispatch_command_outcome(rej, fail, err_code, err_label, move || {
        backend.send_nav_simple(kind, &tid_c, &reason_c)
    })
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };

    update_nav_task_state(&state, &task_id, next_state, &reason);
    {
        let mut tel = state.telemetry.write();
        if tel.nav.active_task_id == task_id {
            tel.nav.lifecycle_state = next_lifecycle;
            if kind == enums::NavigationCommandKind::TASK_CANCEL {
                tel.nav.goal = None;
            } else if kind == enums::NavigationCommandKind::RESUME_TASK {
                tel.nav.physical_settled = false;
            }
            tel.nav.updated_at = Some(Instant::now());
        }
    }
    let payload = json!({
        "ok": true,
        "accepted": outcome.accepted,
        "status": status_label,
        "task_id": task_id,
        "request_id": outcome.request_id,
        "state": next_state,
        "reason": outcome.reason,
    });
    state.emit_event(event_name, payload.clone());
    json_response(ok_status, payload)
}

pub async fn post_nav_task_cancel(
    State(state): State<Arc<GatewayState>>,
    AxumPath(task_id): AxumPath<String>,
    OptionalJsonBody(req): OptionalJsonBody<TaskControlRequest>,
) -> Response {
    handle_nav_task_control(state, None, task_id, req, enums::NavigationCommandKind::TASK_CANCEL).await
}

pub async fn post_nav_task_pause(
    State(state): State<Arc<GatewayState>>,
    AxumPath(task_id): AxumPath<String>,
    OptionalJsonBody(req): OptionalJsonBody<TaskControlRequest>,
) -> Response {
    handle_nav_task_control(state, None, task_id, req, enums::NavigationCommandKind::PAUSE_TASK).await
}

pub async fn post_nav_task_resume(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    AxumPath(task_id): AxumPath<String>,
    OptionalJsonBody(req): OptionalJsonBody<TaskControlRequest>,
) -> Response {
    handle_nav_task_control(state, Some(&headers), task_id, req, enums::NavigationCommandKind::RESUME_TASK).await
}

pub async fn post_explore_directed(
    State(state): State<Arc<GatewayState>>,
    headers: HeaderMap,
    JsonBody(req): JsonBody<DirectedExploreRequest>,
) -> Response {
    let caller = caller_client_id(req.client_id.as_deref(), &headers);
    if let Err(resp) = state.check_control_lease(caller) {
        return resp;
    }
    if !req.x.is_finite()
        || !req.y.is_finite()
        || !req.z.is_finite()
        || req.ttl_s.is_some_and(|t| !t.is_finite() || t <= 0.0)
    {
        return error_response(
            StatusCode::BAD_REQUEST,
            "invalid_directed_target",
            "Directed exploration coordinates and ttl_s must be finite",
        );
    }
    if let Err(resp) = state.check_estop_clear("dispatch directed exploration") {
        return resp;
    }
    let Some((run_id, product_session_id)) = state.active_explore_identity() else {
        return error_response(
            StatusCode::CONFLICT,
            "exploration_not_active",
            "No active exploration run for directed target",
        );
    };
    let ttl_s = req.ttl_s.unwrap_or(30.0).clamp(1.0, 600.0);
    let reason = req
        .reason
        .unwrap_or_else(|| "operator directed exploration".to_owned());
    let backend = Arc::clone(&state.backend);
    let (x, y) = (req.x, req.y);
    let outcome = match dispatch_command_outcome(
        "directed_rejected",
        "directed_failed",
        "directed_error",
        "directed exploration",
        move || {
            backend.send_directed_exploration(
                &run_id,
                &product_session_id,
                Some((x, y, ttl_s)),
                &reason,
            )
        },
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };
    let payload = json!({
        "ok": true,
        "accepted": true,
        "request_id": outcome.request_id,
        "target": {"x": req.x, "y": req.y, "z": req.z, "ttl_s": ttl_s},
        "reason": outcome.reason,
        "ts": unix_now_s(),
    });
    state.emit_event("exploration_directed", payload.clone());
    json_response(StatusCode::OK, payload)
}

pub async fn post_explore_directed_clear(
    State(state): State<Arc<GatewayState>>,
    OptionalJsonBody(req): OptionalJsonBody<TaskControlRequest>,
) -> Response {
    let Some((run_id, product_session_id)) = state.active_explore_identity() else {
        return error_response(
            StatusCode::CONFLICT,
            "exploration_not_active",
            "No active exploration run to clear directed target",
        );
    };
    let reason = req
        .reason
        .unwrap_or_else(|| "operator clear directed exploration".to_owned());
    let backend = Arc::clone(&state.backend);
    let outcome = match dispatch_command_outcome(
        "directed_clear_rejected",
        "directed_clear_failed",
        "directed_clear_error",
        "directed clear",
        move || backend.send_directed_exploration(&run_id, &product_session_id, None, &reason),
    )
    .await
    {
        Ok(o) => o,
        Err(resp) => return resp,
    };
    json_response(
        StatusCode::OK,
        json!({
            "ok": true,
            "accepted": true,
            "cleared": true,
            "request_id": outcome.request_id,
            "reason": outcome.reason,
            "ts": unix_now_s(),
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::PlanPreviewOutcome;

    #[test]
    fn plan_preview_includes_map_frame_and_endpoints() {
        let plan = PlanPreviewOutcome {
            feasible: true,
            start_valid: true,
            reason: "ok".to_owned(),
            elapsed_ms: 1.25,
            planner: "octoplanner3d_rs".to_owned(),
            start: [1.0, 2.0, 0.45],
            goal: [4.0, 6.0, 0.45],
            path: vec![[1.0, 2.0, 0.45], [4.0, 6.0, 0.45]],
        };
        let out = plan_preview_json(&plan, [4.0, 6.0, 0.45], 100.0);
        assert_eq!(out["frame_id"], "map");
        assert_eq!(out["feasible"], true);
        assert_eq!(out["start"]["x"], 1.0);
        assert_eq!(out["goal"]["y"], 6.0);
        assert_eq!(out["path"].as_array().map(Vec::len), Some(2));
        assert_eq!(out["count"], 2);
        assert!((out["distance_m"].as_f64().unwrap() - 5.0).abs() < 1e-6);
    }

    // Verify /api/v1/explore/status projects live daemon snapshot fields and falls back cleanly.
    #[test]
    fn explore_status_snapshot_parity() {
        let ctrl = crate::mode_controller::RuntimeModeController::load(Path::new("no-modes"));
        let mode = ctrl.current_status();
        let mut tel_exp = ExplorationSnapshot::default();
        tel_exp.active = true;
        tel_exp.run_id = "run-fallback".to_owned();
        tel_exp.state = "running".to_owned();

        let fallback = build_explore_status_payload(None, &tel_exp, &mode);
        assert_eq!(fallback["active"], true);
        assert_eq!(fallback["exploring"], true);
        assert_eq!(fallback["paused"], false);
        assert_eq!(fallback["ready"], false);
        assert_eq!(fallback["run_id"], "run-fallback");
        assert_eq!(fallback["exploration_run_id"], "run-fallback");
        assert_eq!(fallback["state"], "running");
        assert_eq!(fallback["pending_segment"], Value::Null);

        let snap = json!({
            "active": true,
            "paused": false,
            "ready": true,
            "state": "running",
            "route": "map",
            "exploration_run_id": "run-live-7",
            "map": {"map_id": "office", "content_epoch": 3},
            "reason": "tracking_segment",
            "pending_goal": null,
            "pending_segment": {"request_id": "seg-4", "distance_m": 4.2},
            "planner": {"frontier_count": 9},
            "counters": {"segments_dispatched": 4},
            "run_event_outbox": {"pending": 0}
        });
        let live = build_explore_status_payload(Some(&snap), &tel_exp, &mode);
        assert_eq!(live["available"], true);
        assert_eq!(live["active"], true);
        assert_eq!(live["exploring"], true);
        assert_eq!(live["paused"], false);
        assert_eq!(live["ready"], true);
        assert_eq!(live["run_id"], "run-live-7");
        assert_eq!(live["exploration_run_id"], "run-live-7");
        assert_eq!(live["route"], "map");
        assert_eq!(live["map_id"], "office");
        assert_eq!(live["map"]["content_epoch"], 3);
        assert_eq!(live["pending_segment"]["request_id"], "seg-4");
        assert_eq!(live["planner"]["frontier_count"], 9);
        assert_eq!(live["counters"]["segments_dispatched"], 4);
        assert_eq!(live["run_event_outbox"]["pending"], 0);
        assert_eq!(live["tare"]["active"], true);
    }

    fn write_test_map_pcd(maps_dir: &Path, map_id: &str, points: &[LtMapPointXyz]) {
        let dir = maps_dir.join(map_id);
        fs::create_dir_all(&dir).unwrap();
        lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file(&dir.join("map.pcd"), points).unwrap();
        fs::write(maps_dir.join("active_map.txt"), format!("{map_id}\n")).unwrap();
    }

    fn write_test_robot_yaml(robots_dir: &Path, vendor: &str, model: &str, support_height: f64) {
        let dir = robots_dir.join(vendor).join(model);
        fs::create_dir_all(&dir).unwrap();
        fs::write(
            dir.join("robot.yaml"),
            format!("geometry:\n  support_height: {support_height}\n"),
        )
        .unwrap();
    }

    fn make_slab_points(cx: f64, cy: f64, half_span: f64, step: f64, z_fn: impl Fn(f64, f64) -> f64) -> Vec<LtMapPointXyz> {
        let mut pts = Vec::new();
        let steps = (half_span / step).round() as i32;
        for ix in -steps..=steps {
            for iy in -steps..=steps {
                let x = cx + ix as f64 * step;
                let y = cy + iy as f64 * step;
                pts.push(LtMapPointXyz {
                    x: x as f32,
                    y: y as f32,
                    z: z_fn(x, y) as f32,
                });
            }
        }
        pts
    }

    fn make_test_state(
        root: &Path,
        robot_model: &str,
        odom_z: Option<f64>,
    ) -> Arc<GatewayState> {
        let mut cfg = crate::state::GatewayConfig::default();
        cfg.no_zenoh = true;
        cfg.maps_dir = root.join("maps");
        cfg.robots_dir = root.join("robots");
        cfg.robot_model = robot_model.to_owned();
        let state = GatewayState::new(cfg, crate::zenoh_bridge::OfflineMockBackend::new());
        if let Some(z) = odom_z {
            let mut tel = state.telemetry.write();
            tel.odom.z = z;
            tel.odom.updated_at = Some(Instant::now());
        }
        state
    }

    async fn response_json(resp: Response) -> (StatusCode, Value) {
        use http_body_util::BodyExt as _;
        let status = resp.status();
        let bytes = resp.into_body().collect().await.unwrap().to_bytes();
        let body: Value = serde_json::from_slice(&bytes).unwrap();
        (status, body)
    }

    // Explicit z: Some(v) passes through untouched even when a two-floor map is active.
    #[test]
    fn goal_z_explicit_passthrough() {
        let root = std::env::temp_dir().join(format!("lt_gz_exp_{}", uuid::Uuid::new_v4().simple()));
        let mut pts = make_slab_points(5.0, 2.0, 1.0, 0.10, |_, _| 0.0);
        pts.extend(make_slab_points(5.0, 2.0, 1.0, 0.10, |_, _| 3.8));
        write_test_map_pcd(&root.join("maps"), "two_floor", &pts);
        write_test_robot_yaml(&root.join("robots"), "doso", "thunder_v4", 0.39);

        let state = make_test_state(&root, "doso/thunder_v4", Some(0.39));
        let resolved = resolve_goal_z(&state, 5.0, 2.0, Some(4.19)).unwrap();
        assert!((resolved - 4.19).abs() < 1e-9);
        let _ = fs::remove_dir_all(&root);
    }

    // Omitted z on a sloped single-layer hill resolves to hill surface Z + configured
    // robot support_height_m instead of snapping to the robot's lower start odom Z.
    #[tokio::test]
    async fn goal_z_sloped_hill() {
        let root = std::env::temp_dir().join(format!("lt_gz_hill_{}", uuid::Uuid::new_v4().simple()));
        // Ramp rising linearly from z=0.0 at x=0 to z=2.50 at x=10 (25% grade).
        let mut pts = make_slab_points(0.0, 0.0, 1.0, 0.10, |x, _| (0.25 * x).max(0.0));
        pts.extend(make_slab_points(10.0, 0.0, 1.0, 0.10, |x, _| 2.50 + 0.10 * (x - 10.0)));
        write_test_map_pcd(&root.join("maps"), "hill_map", &pts);
        write_test_robot_yaml(&root.join("robots"), "doso", "thunder_v4", 0.39);
        write_test_robot_yaml(&root.join("robots"), "unitree", "go2", 0.35);

        let thunder = make_test_state(&root, "doso/thunder_v4", Some(0.39));
        let expected_thunder = 2.50 + thunder.support_height_m();
        assert!((thunder.support_height_m() - 0.39).abs() < 1e-9);
        let z_thunder = resolve_goal_z(&thunder, 10.0, 0.0, None).unwrap();
        assert!(
            (z_thunder - expected_thunder).abs() < 0.05,
            "expected ~{expected_thunder:.3}, got {z_thunder:.3}"
        );

        // Verify POST /api/v1/navigation/goal dispatches the resolved hill elevation.
        let req: GoalRequest =
            serde_json::from_value(json!({"x": 10.0, "y": 0.0})).unwrap();
        let (status, body) = response_json(
            post_nav_goal(State(Arc::clone(&thunder)), HeaderMap::new(), JsonBody(req)).await,
        )
        .await;
        assert_eq!(status, StatusCode::OK, "body={body}");
        assert!((body["goal"]["z"].as_f64().unwrap() - z_thunder).abs() < 1e-6);

        // Switching robot model changes support_height_m from 0.39 (Thunder) to 0.35 (Go2).
        let go2 = make_test_state(&root, "unitree/go2", Some(0.35));
        assert!((go2.support_height_m() - 0.35).abs() < 1e-9);
        let z_go2 = resolve_goal_z(&go2, 10.0, 0.0, None).unwrap();
        assert!(
            (z_thunder - z_go2 - 0.04).abs() < 1e-6,
            "thunder={z_thunder:.4}, go2={z_go2:.4}"
        );
        let _ = fs::remove_dir_all(&root);
    }

    // Omitted z on an overlapping two-floor map (0.0 m & 3.8 m, even near a vertical wall)
    // returns 409 ambiguous_goal_floor listing both floor Z levels instead of odom Z.
    #[tokio::test]
    async fn goal_z_two_floor_ambiguous() {
        let root = std::env::temp_dir().join(format!("lt_gz_2fl_{}", uuid::Uuid::new_v4().simple()));
        let mut pts = make_slab_points(3.0, 4.0, 1.0, 0.10, |_, _| 0.0);
        pts.extend(make_slab_points(3.0, 4.0, 1.0, 0.10, |_, _| 3.8));
        // Add a vertical wall at x=3.35 spanning 0.0..3.8 to prove walls do not bridge floors.
        for iz in 0..=38 {
            for iy in -4..=4 {
                pts.push(LtMapPointXyz {
                    x: 3.35,
                    y: (4.0 + iy as f64 * 0.10) as f32,
                    z: (iz as f64 * 0.10) as f32,
                });
            }
        }
        write_test_map_pcd(&root.join("maps"), "indoor_two_floor", &pts);
        write_test_robot_yaml(&root.join("robots"), "doso", "thunder_v4", 0.39);

        let state = make_test_state(&root, "doso/thunder_v4", Some(0.39));
        let err = resolve_goal_z(&state, 3.0, 4.0, None).unwrap_err();
        assert_eq!(err.code(), "ambiguous_goal_floor");
        let GoalZError::AmbiguousFloor { floors, .. } = &err;
        assert_eq!(floors.len(), 2);
        assert!((floors[0].ground_z - 0.0).abs() < 0.02);
        assert!((floors[0].goal_z - 0.39).abs() < 0.02);
        assert!((floors[1].ground_z - 3.8).abs() < 0.02);
        assert!((floors[1].goal_z - 4.19).abs() < 0.02);

        // Verify HTTP 409 structured payload on post_nav_goal, post_nav_plan, and goal_candidate.
        let req_goal: GoalRequest =
            serde_json::from_value(json!({"x": 3.0, "y": 4.0})).unwrap();
        let (st, body) = response_json(
            post_nav_goal(State(Arc::clone(&state)), HeaderMap::new(), JsonBody(req_goal)).await,
        )
        .await;
        assert_eq!(st, StatusCode::CONFLICT, "body={body}");
        assert_eq!(body["error"], "ambiguous_goal_floor");
        assert_eq!(body["code"], "ambiguous_goal_floor");
        assert_eq!(body["floors"].as_array().map(Vec::len), Some(2));
        assert_eq!(body["details"]["ground_z"].as_array().map(Vec::len), Some(2));
        assert!((body["floors"][0]["ground_z"].as_f64().unwrap() - 0.0).abs() < 0.02);
        assert!((body["floors"][1]["ground_z"].as_f64().unwrap() - 3.8).abs() < 0.02);
        assert!((body["floors"][0]["goal_z"].as_f64().unwrap() - 0.39).abs() < 0.02);
        assert!((body["floors"][1]["goal_z"].as_f64().unwrap() - 4.19).abs() < 0.02);

        let req_plan: PlanPreviewRequest =
            serde_json::from_value(json!({"x": 3.0, "y": 4.0})).unwrap();
        let (st_plan, body_plan) =
            response_json(post_nav_plan(State(Arc::clone(&state)), JsonBody(req_plan)).await).await;
        assert_eq!(st_plan, StatusCode::CONFLICT, "body={body_plan}");
        assert_eq!(body_plan["code"], "ambiguous_goal_floor");

        let req_cand: GoalCandidateRequest =
            serde_json::from_value(json!({"x": 3.0, "y": 4.0, "preview": false})).unwrap();
        let (st_cand, body_cand) = response_json(
            post_nav_goal_candidate(State(Arc::clone(&state)), JsonBody(req_cand)).await,
        )
        .await;
        assert_eq!(st_cand, StatusCode::CONFLICT, "body={body_cand}");
        assert_eq!(body_cand["code"], "ambiguous_goal_floor");

        let _ = fs::remove_dir_all(&root);
    }

    // Omitted z with no active map (or outside mapped points) falls back to odom Z or 0.0.
    #[test]
    fn goal_z_mapless_fallback() {
        let root = std::env::temp_dir().join(format!("lt_gz_none_{}", uuid::Uuid::new_v4().simple()));
        let state_no_odom = make_test_state(&root, "", None);
        assert_eq!(resolve_goal_z(&state_no_odom, 4.0, 5.0, None).unwrap(), 0.0);

        let state_odom = make_test_state(&root, "", Some(1.23));
        assert!((resolve_goal_z(&state_odom, 4.0, 5.0, None).unwrap() - 1.23).abs() < 1e-9);

        // Even with an active map, querying outside the mapped area falls back to odom Z.
        let pts = make_slab_points(0.0, 0.0, 1.0, 0.10, |_, _| 2.0);
        write_test_map_pcd(&root.join("maps"), "small_map", &pts);
        assert!((resolve_goal_z(&state_odom, 50.0, 50.0, None).unwrap() - 1.23).abs() < 1e-9);
        let _ = fs::remove_dir_all(&root);
    }

    // Stray sky/foliage noise above a dense ground layer does not trigger false ambiguity,
    // and repeated lookups reuse the cached MapGroundIndex.
    #[test]
    fn goal_z_noise_and_cache() {
        let root = std::env::temp_dir().join(format!("lt_gz_noise_{}", uuid::Uuid::new_v4().simple()));
        let mut pts = make_slab_points(2.0, 2.0, 1.0, 0.10, |_, _| 1.20);
        pts.push(LtMapPointXyz {
            x: 2.05,
            y: 2.05,
            z: 4.50,
        });
        write_test_map_pcd(&root.join("maps"), "street_map", &pts);
        write_test_robot_yaml(&root.join("robots"), "doso", "thunder_v4", 0.39);

        let state = make_test_state(&root, "doso/thunder_v4", Some(0.39));
        let z1 = resolve_goal_z(&state, 2.0, 2.0, None).unwrap();
        assert!((z1 - 1.59).abs() < 0.02, "got {z1:.4}");
        assert_eq!(state.map_ground_cache.lock().entries.len(), 1);
        let ptr1 = Arc::as_ptr(&state.map_ground_cache.lock().entries[0].1);

        let z2 = resolve_goal_z(&state, 2.2, 1.9, None).unwrap();
        assert!((z2 - 1.59).abs() < 0.02, "got {z2:.4}");
        let ptr2 = Arc::as_ptr(&state.map_ground_cache.lock().entries[0].1);
        assert_eq!(ptr1, ptr2, "second lookup must reuse cached MapGroundIndex");
        let _ = fs::remove_dir_all(&root);
    }

    // Single-floor indoor room with a dense 2.8 m ceiling slab and visited poses on Floor 1
    // must resolve cleanly to Floor 1 (no false 409 ambiguous_goal_floor).
    #[tokio::test]
    async fn goal_z_indoor_ceiling_filtered() {
        let root = std::env::temp_dir().join(format!("lt_gz_ceil_{}", uuid::Uuid::new_v4().simple()));
        let mut pts = make_slab_points(3.0, 4.0, 1.0, 0.10, |_, _| 0.0);
        pts.extend(make_slab_points(3.0, 4.0, 1.0, 0.10, |_, _| 2.8));
        write_test_map_pcd(&root.join("maps"), "office_1f", &pts);
        fs::write(
            root.join("maps/office_1f/poses.txt"),
            "0.pcd 0.0 0.0 0.39 1 0 0 0\n1.pcd 3.0 4.0 0.41 1 0 0 0\n",
        )
        .unwrap();
        write_test_robot_yaml(&root.join("robots"), "doso", "thunder_v4", 0.39);

        let state = make_test_state(&root, "doso/thunder_v4", Some(0.39));
        let resolved = resolve_goal_z(&state, 3.0, 4.0, None).unwrap();
        assert!((resolved - 0.39).abs() < 0.02, "expected Floor 1 ~0.39, got {resolved:.4}");

        let req: GoalRequest = serde_json::from_value(json!({"x": 3.0, "y": 4.0})).unwrap();
        let (st, body) = response_json(
            post_nav_goal(State(Arc::clone(&state)), HeaderMap::new(), JsonBody(req)).await,
        )
        .await;
        assert_eq!(st, StatusCode::OK, "ceiling must not trigger 409: {body}");
        assert!((body["goal"]["z"].as_f64().unwrap() - 0.39).abs() < 0.02);

        // Also verify trajectory.txt fallback with origin-at-sensor poses (floor=-0.39, ceiling=2.41).
        let mut pts_t = make_slab_points(2.0, 2.0, 1.0, 0.10, |_, _| -0.39);
        pts_t.extend(make_slab_points(2.0, 2.0, 1.0, 0.10, |_, _| 2.41));
        write_test_map_pcd(&root.join("maps"), "lab_traj", &pts_t);
        fs::write(
            root.join("maps/lab_traj/trajectory.txt"),
            "1700000000.0 0.0 0.0 0.00 0 0 0 1\n1700000001.0 2.0 2.0 0.02 0 0 0 1\n",
        )
        .unwrap();
        let z_traj = resolve_goal_z_for_map(&state, Some("lab_traj"), 2.0, 2.0, None).unwrap();
        assert!((z_traj - 0.0).abs() < 0.02, "expected ~0.0, got {z_traj:.4}");

        let _ = fs::remove_dir_all(&root);
    }

    // Genuine 2-floor building with visited poses on Floor 1 & Floor 2 must still return
    // 409 ambiguous_goal_floor for omitted Z while filtering out Floor 2's 6.6 m ceiling.
    #[tokio::test]
    async fn goal_z_two_floor_poses_still_409() {
        let root = std::env::temp_dir().join(format!("lt_gz_2f_pos_{}", uuid::Uuid::new_v4().simple()));
        let mut pts = make_slab_points(3.0, 4.0, 1.0, 0.10, |_, _| 0.0);
        pts.extend(make_slab_points(3.0, 4.0, 1.0, 0.10, |_, _| 3.8));
        pts.extend(make_slab_points(3.0, 4.0, 1.0, 0.10, |_, _| 6.6));
        write_test_map_pcd(&root.join("maps"), "bldg_2f", &pts);
        fs::write(
            root.join("maps/bldg_2f/poses.txt"),
            "0.pcd 0.0 0.0 0.39 1 0 0 0\n1.pcd 3.0 4.0 0.40 1 0 0 0\n2.pcd 3.0 4.0 4.19 1 0 0 0\n",
        )
        .unwrap();
        write_test_robot_yaml(&root.join("robots"), "doso", "thunder_v4", 0.39);

        let state = make_test_state(&root, "doso/thunder_v4", Some(0.39));
        let req: GoalRequest = serde_json::from_value(json!({"x": 3.0, "y": 4.0})).unwrap();
        let (st, body) = response_json(
            post_nav_goal(State(Arc::clone(&state)), HeaderMap::new(), JsonBody(req)).await,
        )
        .await;
        assert_eq!(st, StatusCode::CONFLICT, "body={body}");
        assert_eq!(body["code"], "ambiguous_goal_floor");
        let floors = body["floors"].as_array().unwrap();
        assert_eq!(floors.len(), 2, "must list only 2 true floors (not 6.6 m roof): {body}");
        assert!((floors[0]["ground_z"].as_f64().unwrap() - 0.0).abs() < 0.02);
        assert!((floors[1]["ground_z"].as_f64().unwrap() - 3.8).abs() < 0.02);

        let _ = fs::remove_dir_all(&root);
    }
}
