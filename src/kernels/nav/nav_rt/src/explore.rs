//! Pure-Rust exploration control, run lifecycle, goal/segment state machines,
//! input validation, and saved occupancy grid loading for `lingtu_explore_dds`.

use std::collections::{HashMap, HashSet, VecDeque};
use std::fs;
use std::path::Path;

use lingtu_explore_core_rs::{
    ExploreMapIdentity, GridView, LtExplorePose2D, SurfaceNode3D, CELL_FREE, CELL_OCCUPIED,
    CELL_UNKNOWN,
};
use lingtu_map_core_rs::grids::decode_occupancy_npz;
use lingtu_zenoh_bus::generated::{enums, messages as msg};

pub const MAX_DIRECTED_TTL_S: f64 = 3600.0;
pub const MAX_COORD_M: f64 = 1_000_000.0;
pub const MOTION_STOP_RESERVE: usize = 4;
pub const SEGMENT_CMD_EXECUTE: i32 = 1;
pub const SEGMENT_CMD_CANCEL: i32 = 2;
pub const SEGMENT_STATE_ACCEPTED: i32 = 1;
pub const SEGMENT_STATE_EXECUTING: i32 = 2;
pub const SEGMENT_STATE_REACHED: i32 = 3;
pub const SEGMENT_STATE_FAILED: i32 = 4;
pub const SEGMENT_STATE_CANCELLED: i32 = 5;
pub const SEGMENT_STATE_STALE_BINDING: i32 = 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Route {
    Map,
    Live,
}

impl Route {
    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "map" => Some(Self::Map),
            "live" => Some(Self::Live),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Map => "map",
            Self::Live => "live",
        }
    }

    pub fn uses_live_segment(self) -> bool {
        self == Self::Live
    }
}

pub fn valid_run_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= 128
        && id.bytes().all(|b| b.is_ascii_graphic())
}

pub fn canonical_route_map_id(route: Route, map_id: &str, content_epoch: i64) -> bool {
    match route {
        Route::Live => map_id.is_empty() && content_epoch == 0,
        Route::Map => !map_id.is_empty() && content_epoch > 0,
    }
}

#[allow(clippy::too_many_arguments)]
pub fn canonical_snapshot_binding(
    route: Route,
    expected_session: &str,
    expected_map_id: &str,
    expected_epoch: i64,
    snap_session: &str,
    snap_live: bool,
    snap_map_id: &str,
    snap_epoch: i64,
) -> bool {
    !expected_session.is_empty()
        && snap_session == expected_session
        && snap_live == route.uses_live_segment()
        && canonical_route_map_id(route, expected_map_id, expected_epoch)
        && canonical_route_map_id(route, snap_map_id, snap_epoch)
        && snap_map_id == expected_map_id
        && snap_epoch == expected_epoch
}

pub fn same_map_epoch(a: &ExploreMapIdentity, b: &ExploreMapIdentity) -> bool {
    a.same_source(b) && a.reset_epoch == b.reset_epoch
}

pub fn is_terminal_run_state(state: i32) -> bool {
    matches!(
        state,
        enums::ExplorationRunState::COMPLETED
            | enums::ExplorationRunState::CANCELLED
            | enums::ExplorationRunState::FAILED
    )
}

pub fn is_known_goal_state(state: i32) -> bool {
    matches!(
        state,
        enums::NavigationGoalState::PLANNING
            | enums::NavigationGoalState::PATH_ACTIVE
            | enums::NavigationGoalState::FAILED
            | enums::NavigationGoalState::REACHED
            | enums::NavigationGoalState::CANCELLED
            | enums::NavigationGoalState::PAUSED
    )
}

pub fn goal_state_name(state: i32) -> &'static str {
    match state {
        enums::NavigationGoalState::PLANNING => "planning",
        enums::NavigationGoalState::PATH_ACTIVE => "path_active",
        enums::NavigationGoalState::FAILED => "failed",
        enums::NavigationGoalState::REACHED => "reached",
        enums::NavigationGoalState::CANCELLED => "cancelled",
        enums::NavigationGoalState::PAUSED => "paused",
        _ => "unknown",
    }
}

pub fn is_terminal_segment_state(state: i32) -> bool {
    matches!(
        state,
        SEGMENT_STATE_REACHED
            | SEGMENT_STATE_FAILED
            | SEGMENT_STATE_CANCELLED
            | SEGMENT_STATE_STALE_BINDING
    )
}

// ============================================================================
// Owned Grid & Input Gate (TF / Odometry / ExplorationGrid / Saved Occupancy)
// ============================================================================

#[derive(Clone, Debug)]
pub struct OwnedGrid2D {
    pub width: i32,
    pub height: i32,
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub cells: Vec<i8>,
}

impl OwnedGrid2D {
    pub fn view(&self) -> GridView<'_> {
        GridView {
            width: self.width,
            height: self.height,
            resolution: self.resolution,
            origin_x: self.origin_x,
            origin_y: self.origin_y,
            cells: &self.cells,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Rigid2D {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub stamp_s: f64,
}

#[derive(Clone, Debug)]
pub struct ExplorationSnapshot {
    pub grid: OwnedGrid2D,
    pub surfaces: Vec<SurfaceNode3D>,
    pub identity: ExploreMapIdentity,
    pub stamp_s: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct InputGateConfig {
    pub odometry_max_age_s: f64,
    pub snapshot_max_age_s: f64,
    pub transform_max_age_s: f64,
    pub future_tolerance_s: f64,
    pub max_grid_cells: usize,
}

impl Default for InputGateConfig {
    fn default() -> Self {
        Self {
            odometry_max_age_s: 1.5,
            snapshot_max_age_s: 5.0,
            transform_max_age_s: 2.0,
            future_tolerance_s: 0.5,
            max_grid_cells: 1_000_000,
        }
    }
}

pub fn stamp_seconds(stamp: &msg::Time) -> f64 {
    (stamp.sec as f64) + (stamp.nanosec as f64) * 1e-9
}

pub fn stamp_fresh(stamp_s: f64, now_s: f64, max_age_s: f64, future_tol_s: f64) -> bool {
    if !stamp_s.is_finite()
        || stamp_s <= 0.0
        || !now_s.is_finite()
        || now_s <= 0.0
        || !max_age_s.is_finite()
        || max_age_s < 0.0
        || !future_tol_s.is_finite()
        || future_tol_s < 0.0
    {
        return false;
    }
    let age = now_s - stamp_s;
    age >= -future_tol_s && age <= max_age_s
}

fn quat_yaw(q: &msg::Quaternion) -> Option<f64> {
    if !q.x.is_finite() || !q.y.is_finite() || !q.z.is_finite() || !q.w.is_finite() {
        return None;
    }
    let norm = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
    if !(norm > 1e-9) {
        return None;
    }
    let (x, y, z, w) = (q.x / norm, q.y / norm, q.z / norm, q.w / norm);
    Some((2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z)))
}

fn identity_quat(q: &msg::Quaternion) -> bool {
    if !q.x.is_finite() || !q.y.is_finite() || !q.z.is_finite() || !q.w.is_finite() {
        return false;
    }
    let norm = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
    if !(norm > 1e-9) {
        return false;
    }
    let (x, y, z, w) = (q.x / norm, q.y / norm, q.z / norm, q.w / norm);
    x.abs() <= 1e-6 && y.abs() <= 1e-6 && z.abs() <= 1e-6 && (w.abs() - 1.0).abs() <= 1e-6
}

pub fn extract_map_odom_tf(tf: &msg::TFMessage) -> Option<Rigid2D> {
    for t in &tf.transforms {
        if t.header.frame_id == "map" && t.child_frame_id == "odom" {
            let yaw = quat_yaw(&t.transform.rotation)?;
            let tx = t.transform.translation.x;
            let ty = t.transform.translation.y;
            if tx.is_finite() && ty.is_finite() {
                return Some(Rigid2D {
                    x: tx,
                    y: ty,
                    yaw,
                    stamp_s: stamp_seconds(&t.header.stamp),
                });
            }
        }
    }
    None
}

// Freshness uses local monotonic receipt time (matching navd) so NTP wall-clock steps
// against LiDAR FallbackTimestampClock do not permanently reject live odometry or TF.
pub fn map_pose_from_odometry(
    odom: &msg::Odometry,
    odom_recv_s: f64,
    map_odom: Option<Rigid2D>,
    map_odom_recv_s: f64,
    now_mono_s: f64,
    cfg: &InputGateConfig,
) -> Result<(LtExplorePose2D, f64), &'static str> {
    let frame = odom.header.frame_id.as_str();
    if frame != "map" && frame != "odom" {
        return Err("odometry_frame_unsupported");
    }
    let pos = &odom.pose.pose.position;
    if !pos.x.is_finite() || !pos.y.is_finite() || !pos.z.is_finite() {
        return Err("odometry_pose_invalid");
    }
    let yaw = quat_yaw(&odom.pose.pose.orientation).ok_or("odometry_pose_invalid")?;
    let stamp_s = stamp_seconds(&odom.header.stamp);
    if !stamp_s.is_finite() || stamp_s <= 0.0 {
        return Err("odometry_stale");
    }
    if !stamp_fresh(odom_recv_s, now_mono_s, cfg.odometry_max_age_s, cfg.future_tolerance_s) {
        return Err("odometry_stale");
    }
    if frame == "map" {
        return Ok((LtExplorePose2D { x: pos.x, y: pos.y, yaw }, odom_recv_s));
    }
    let tf = map_odom.ok_or("map_odom_transform_missing")?;
    if !tf.stamp_s.is_finite()
        || tf.stamp_s <= 0.0
        || !stamp_fresh(map_odom_recv_s, now_mono_s, cfg.transform_max_age_s, cfg.future_tolerance_s)
    {
        return Err("map_odom_transform_stale");
    }
    let (s, c) = tf.yaw.sin_cos();
    let mx = tf.x + c * pos.x - s * pos.y;
    let my = tf.y + s * pos.x + c * pos.y;
    Ok((
        LtExplorePose2D {
            x: mx,
            y: my,
            yaw: tf.yaw + yaw,
        },
        odom_recv_s,
    ))
}

pub fn parse_exploration_snapshot(
    raw: &msg::ExplorationGrid,
    cfg: &InputGateConfig,
) -> Result<ExplorationSnapshot, &'static str> {
    let stamp_s = stamp_seconds(&raw.header.stamp);
    let identity = ExploreMapIdentity {
        frame_id: raw.header.frame_id.clone(),
        session_id: raw.session_id.clone(),
        map_id: raw.map_id.clone(),
        map_content_epoch: raw.map_content_epoch,
        reset_epoch: raw.reset_epoch,
        generation: raw.generation,
        live: raw.live,
    };
    if identity.frame_id != "map" {
        return Err("snapshot_frame_not_map");
    }
    if !identity.valid() {
        return Err("snapshot_identity_invalid");
    }
    let route = if identity.live { Route::Live } else { Route::Map };
    if !canonical_route_map_id(route, &identity.map_id, identity.map_content_epoch) {
        return Err("snapshot_route_map_identity_invalid");
    }
    if !stamp_s.is_finite() || stamp_s <= 0.0 {
        return Err("snapshot_stamp_invalid");
    }
    if !raw.info.resolution.is_finite()
        || raw.info.resolution <= 0.0
        || raw.info.width == 0
        || raw.info.height == 0
    {
        return Err("snapshot_geometry_invalid");
    }
    if !raw.info.origin.position.x.is_finite()
        || !raw.info.origin.position.y.is_finite()
        || !identity_quat(&raw.info.origin.orientation)
    {
        return Err("snapshot_origin_unsupported");
    }
    let w = raw.info.width as usize;
    let h = raw.info.height as usize;
    if cfg.max_grid_cells == 0 || w > cfg.max_grid_cells / h {
        return Err("snapshot_grid_resource_limit");
    }
    let cells_len = w * h;
    if cells_len > cfg.max_grid_cells {
        return Err("snapshot_grid_resource_limit");
    }
    if raw.data.len() != cells_len {
        return Err("snapshot_data_size_mismatch");
    }
    let mut cells = Vec::with_capacity(cells_len);
    for &b in &raw.data {
        match b {
            0 => cells.push(CELL_FREE),
            100 => cells.push(CELL_OCCUPIED),
            255 => cells.push(CELL_UNKNOWN),
            _ => return Err("snapshot_not_trinary"),
        }
    }
    let max_surfaces = cfg.max_grid_cells.min(raw.surfaces.len());
    let mut surfaces = Vec::with_capacity(max_surfaces);
    let wi = raw.info.width as i32;
    let hi = raw.info.height as i32;
    for s in raw.surfaces.iter().take(max_surfaces) {
        if s.row >= 0 && s.row < hi && s.col >= 0 && s.col < wi && s.z_m.is_finite() {
            surfaces.push(SurfaceNode3D {
                row: s.row,
                col: s.col,
                z_m: s.z_m,
                terrain_cost: s.terrain_cost,
                flags: s.flags,
            });
        }
    }
    Ok(ExplorationSnapshot {
        grid: OwnedGrid2D {
            width: wi,
            height: hi,
            resolution: raw.info.resolution as f64,
            origin_x: raw.info.origin.position.x,
            origin_y: raw.info.origin.position.y,
            cells,
        },
        surfaces,
        identity,
        stamp_s,
    })
}

pub fn load_saved_coverage_grid(
    occupancy_path: &Path,
    max_grid_cells: usize,
) -> Result<OwnedGrid2D, String> {
    let bytes = fs::read(occupancy_path)
        .map_err(|e| format!("failed to read {}: {e}", occupancy_path.display()))?;
    let artifact = decode_occupancy_npz(&bytes).map_err(|e| e.message)?;
    if artifact.grid.len() > max_grid_cells {
        return Err("saved_map_occupancy_exceeds_max_grid_cells".into());
    }
    // Map arbitrary occupancy probabilities [0..100] to trinary contract expected by TarePolicy.
    let mut cells = Vec::with_capacity(artifact.grid.len());
    for &v in &artifact.grid {
        if v < 0 {
            cells.push(CELL_UNKNOWN);
        } else if v >= 50 {
            cells.push(CELL_OCCUPIED);
        } else {
            cells.push(CELL_FREE);
        }
    }
    Ok(OwnedGrid2D {
        width: artifact.meta.cols,
        height: artifact.meta.rows,
        resolution: artifact.meta.resolution,
        origin_x: artifact.meta.origin_x,
        origin_y: artifact.meta.origin_y,
        cells,
    })
}

// ============================================================================
// Directed Exploration Intent Store
// ============================================================================

#[derive(Clone, Debug)]
pub struct DirectedIntent {
    pub x: f64,
    pub y: f64,
    pub map: ExploreMapIdentity,
    pub product_session_id: String,
    pub revision: u64,
    pub expires_at_s: f64,
}

#[derive(Default)]
pub struct DirectedIntentStore {
    current: Option<DirectedIntent>,
    revision: u64,
}

impl DirectedIntentStore {
    pub fn revision(&self) -> u64 {
        self.revision
    }

    fn advance_rev(&mut self) -> u64 {
        self.revision = self.revision.wrapping_add(1).max(1);
        self.revision
    }

    pub fn set(
        &mut self,
        session_id: &str,
        map: &ExploreMapIdentity,
        x: f64,
        y: f64,
        ttl_s: f64,
        now_s: f64,
    ) -> Result<u64, &'static str> {
        if session_id.is_empty() {
            return Err("directed_target_product_session_empty");
        }
        if !map.valid() {
            return Err("directed_target_map_identity_invalid");
        }
        if !x.is_finite() || !y.is_finite() || x.abs() > MAX_COORD_M || y.abs() > MAX_COORD_M {
            return Err("directed_target_coordinate_invalid");
        }
        if !ttl_s.is_finite() || ttl_s <= 0.0 || ttl_s > MAX_DIRECTED_TTL_S {
            return Err("directed_target_ttl_invalid");
        }
        if !now_s.is_finite() {
            return Err("directed_target_clock_invalid");
        }
        let rev = self.advance_rev();
        self.current = Some(DirectedIntent {
            x,
            y,
            map: map.clone(),
            product_session_id: session_id.to_owned(),
            revision: rev,
            expires_at_s: now_s + ttl_s,
        });
        Ok(rev)
    }

    pub fn clear(&mut self) -> (bool, u64, &'static str) {
        if self.current.is_none() {
            return (false, self.revision, "directed_exploration_target_already_clear");
        }
        self.current = None;
        let rev = self.advance_rev();
        (true, rev, "directed_exploration_target_cleared")
    }

    pub fn expire(&mut self, now_s: f64) -> bool {
        let Some(ref cur) = self.current else {
            return false;
        };
        if !now_s.is_finite() || now_s < cur.expires_at_s {
            return false;
        }
        self.current = None;
        self.advance_rev();
        true
    }

    pub fn reset(&mut self) {
        self.current = None;
        self.revision = 0;
    }

    pub fn current(
        &self,
        session_id: &str,
        map: &ExploreMapIdentity,
        now_s: f64,
    ) -> Option<&DirectedIntent> {
        let cur = self.current.as_ref()?;
        if !now_s.is_finite()
            || now_s >= cur.expires_at_s
            || cur.product_session_id != session_id
            || !same_map_epoch(&cur.map, map)
        {
            return None;
        }
        Some(cur)
    }
}

// ============================================================================
// ExploreControl (Idempotent Command State Machine)
// ============================================================================

#[derive(Clone, Debug)]
pub struct ControlInput {
    pub request_id: String,
    pub exploration_run_id: String,
    pub kind: i32,
    pub product_session_id: String,
    pub expected_product_session_id: String,
    pub reason: String,
    pub frame_id: String,
    pub stamp_s: f64,
    pub now_s: f64,
    pub max_age_s: f64,
    pub future_tolerance_s: f64,
    pub inputs_ready: bool,
    pub snapshot_ready: bool,
    pub goal_pending: bool,
    pub cancellation_pending: bool,
    pub event_capacity_ready: bool,
    pub has_directed_target: bool,
    pub directed_target_x: f64,
    pub directed_target_y: f64,
    pub directed_target_ttl_s: f64,
    pub max_directed_target_ttl_s: f64,
}

#[derive(Clone, Debug, Default)]
pub struct ControlOutcome {
    pub accepted: bool,
    pub duplicate: bool,
    pub reason: String,
    pub exploration_run_id: String,
    pub product_session_id: String,
    pub intent_revision: u64,
    pub reset_planner: bool,
    pub clear_queue: bool,
    pub clear_history: bool,
    pub request_cancel: bool,
    pub cancel_reason: String,
    pub set_directed_target: bool,
    pub clear_directed_target: bool,
}

#[derive(Clone, Debug)]
struct CachedAck {
    kind: i32,
    run_id: String,
    session_id: String,
    has_target: bool,
    target_x: f64,
    target_y: f64,
    target_ttl: f64,
    accepted: bool,
    reason: String,
    intent_revision: u64,
}

fn same_f64(a: f64, b: f64) -> bool {
    a == b || (a.is_nan() && b.is_nan())
}

pub struct ExploreControl {
    cache_limit: usize,
    ack_cache: HashMap<String, CachedAck>,
    ack_order: VecDeque<String>,
    used_run_ids: HashSet<String>,
    active: bool,
    paused: bool,
    run_id: String,
    session_id: String,
    last_start_req: String,
    last_start_run: String,
    last_start_session: String,
}

impl ExploreControl {
    pub fn new(cache_limit: usize) -> Self {
        Self {
            cache_limit: cache_limit.max(1),
            ack_cache: HashMap::new(),
            ack_order: VecDeque::new(),
            used_run_ids: HashSet::new(),
            active: false,
            paused: false,
            run_id: String::new(),
            session_id: String::new(),
            last_start_req: String::new(),
            last_start_run: String::new(),
            last_start_session: String::new(),
        }
    }

    pub fn active(&self) -> bool {
        self.active
    }
    pub fn paused(&self) -> bool {
        self.paused
    }
    pub fn running(&self) -> bool {
        self.active && !self.paused
    }
    pub fn run_id(&self) -> &str {
        &self.run_id
    }
    pub fn session_id(&self) -> &str {
        &self.session_id
    }

    pub fn complete(&mut self) -> bool {
        if !self.active {
            return false;
        }
        self.active = false;
        self.paused = false;
        true
    }

    pub fn record_intent_outcome(&mut self, req_id: &str, accepted: bool, reason: &str, rev: u64) {
        if let Some(rec) = self.ack_cache.get_mut(req_id) {
            rec.accepted = accepted;
            rec.reason = reason.to_owned();
            rec.intent_revision = rev;
        }
    }

    pub fn record_intent_revision(&mut self, req_id: &str, rev: u64) {
        if let Some(rec) = self.ack_cache.get_mut(req_id) {
            rec.intent_revision = rev;
        }
    }

    fn finish(&mut self, req: &ControlInput, accepted: bool, reason: &str, mut out: ControlOutcome) -> ControlOutcome {
        out.accepted = accepted;
        out.reason = reason.to_owned();
        out.exploration_run_id = req.exploration_run_id.clone();
        out.product_session_id = req.product_session_id.clone();
        if !req.request_id.is_empty() {
            if !self.ack_cache.contains_key(&req.request_id) {
                self.ack_order.push_back(req.request_id.clone());
            }
            self.ack_cache.insert(
                req.request_id.clone(),
                CachedAck {
                    kind: req.kind,
                    run_id: req.exploration_run_id.clone(),
                    session_id: req.product_session_id.clone(),
                    has_target: req.has_directed_target,
                    target_x: req.directed_target_x,
                    target_y: req.directed_target_y,
                    target_ttl: req.directed_target_ttl_s,
                    accepted,
                    reason: out.reason.clone(),
                    intent_revision: out.intent_revision,
                },
            );
            while self.ack_order.len() > self.cache_limit {
                if let Some(old) = self.ack_order.pop_front() {
                    self.ack_cache.remove(&old);
                }
            }
        }
        out
    }

    fn start_session_err(req: &ControlInput) -> Option<&'static str> {
        if req.product_session_id.is_empty() {
            Some("exploration_product_session_id_empty")
        } else if req.expected_product_session_id.is_empty() {
            Some("exploration_product_session_unverified")
        } else if req.product_session_id != req.expected_product_session_id {
            Some("exploration_product_session_mismatch")
        } else {
            None
        }
    }

    fn active_session_err(&self, req: &ControlInput) -> Option<&'static str> {
        if req.exploration_run_id != self.run_id {
            Some("exploration_run_mismatch")
        } else if req.product_session_id.is_empty() {
            Some("exploration_product_session_id_empty")
        } else if req.product_session_id != self.session_id {
            Some("exploration_product_session_mismatch")
        } else {
            None
        }
    }

    pub fn apply(&mut self, req: &ControlInput) -> ControlOutcome {
        if req.request_id.is_empty() {
            return self.finish(req, false, "exploration_request_id_empty", ControlOutcome::default());
        }
        if let Some(cached) = self.ack_cache.get(&req.request_id) {
            let mut dup = ControlOutcome {
                duplicate: true,
                exploration_run_id: req.exploration_run_id.clone(),
                product_session_id: req.product_session_id.clone(),
                intent_revision: cached.intent_revision,
                ..Default::default()
            };
            if cached.kind != req.kind {
                dup.reason = "duplicate_request_id_kind_mismatch".into();
            } else if req.exploration_run_id != cached.run_id {
                dup.reason = "duplicate_request_id_run_mismatch".into();
            } else if req.kind == enums::ExplorationCommandKind::START {
                if let Some(err) = Self::start_session_err(req) {
                    dup.reason = err.into();
                } else if req.product_session_id != cached.session_id {
                    dup.reason = "duplicate_request_id_product_session_mismatch".into();
                } else {
                    dup.accepted = cached.accepted;
                    dup.reason = cached.reason.clone();
                }
            } else if req.product_session_id != cached.session_id {
                dup.reason = "duplicate_request_id_product_session_mismatch".into();
            } else if req.kind == enums::ExplorationCommandKind::SET_DIRECTED_TARGET
                && (req.has_directed_target != cached.has_target
                    || !same_f64(req.directed_target_x, cached.target_x)
                    || !same_f64(req.directed_target_y, cached.target_y)
                    || !same_f64(req.directed_target_ttl_s, cached.target_ttl))
            {
                dup.reason = "duplicate_request_id_directed_target_mismatch".into();
            } else {
                dup.accepted = cached.accepted;
                dup.reason = cached.reason.clone();
            }
            return dup;
        }
        if req.kind == enums::ExplorationCommandKind::START
            && !self.last_start_req.is_empty()
            && req.request_id == self.last_start_req
        {
            let mut dup = ControlOutcome {
                duplicate: true,
                exploration_run_id: req.exploration_run_id.clone(),
                product_session_id: req.product_session_id.clone(),
                ..Default::default()
            };
            if let Some(err) = Self::start_session_err(req) {
                dup.reason = err.into();
            } else if req.exploration_run_id != self.last_start_run {
                dup.reason = "duplicate_request_id_run_mismatch".into();
            } else if req.product_session_id != self.last_start_session {
                dup.reason = "duplicate_request_id_product_session_mismatch".into();
            } else {
                dup.accepted = true;
                dup.reason = "exploration_start_admitted".into();
            }
            return dup;
        }

        if !(enums::ExplorationCommandKind::START..=enums::ExplorationCommandKind::CONFIGURE_ROUTE)
            .contains(&req.kind)
        {
            return self.finish(req, false, "unknown_exploration_command", ControlOutcome::default());
        }
        if req.frame_id != "map" {
            return self.finish(req, false, "exploration_command_frame_must_be_map", ControlOutcome::default());
        }
        if !stamp_fresh(req.stamp_s, req.now_s, req.max_age_s, req.future_tolerance_s) {
            return self.finish(req, false, "exploration_command_stamp_stale", ControlOutcome::default());
        }
        if !valid_run_id(&req.exploration_run_id) {
            return self.finish(req, false, "exploration_run_id_invalid", ControlOutcome::default());
        }
        if req.exploration_run_id == req.request_id {
            return self.finish(req, false, "exploration_run_id_matches_request_id", ControlOutcome::default());
        }
        if req.request_id.len() > 128
            || req.product_session_id.len() > 128
            || req.expected_product_session_id.len() > 128
            || req.reason.len() > 256
        {
            return self.finish(req, false, "exploration_command_field_too_long", ControlOutcome::default());
        }

        let is_lifecycle = matches!(
            req.kind,
            enums::ExplorationCommandKind::START
                | enums::ExplorationCommandKind::PAUSE
                | enums::ExplorationCommandKind::RESUME
                | enums::ExplorationCommandKind::STOP
        );
        if is_lifecycle && !req.event_capacity_ready {
            return ControlOutcome {
                reason: "exploration_event_outbox_backpressure".into(),
                exploration_run_id: req.exploration_run_id.clone(),
                product_session_id: req.product_session_id.clone(),
                ..Default::default()
            };
        }

        match req.kind {
            enums::ExplorationCommandKind::START => {
                if let Some(err) = Self::start_session_err(req) {
                    return self.finish(req, false, err, ControlOutcome::default());
                }
                if self.active {
                    let msg = if req.product_session_id != self.session_id {
                        "exploration_product_session_conflict"
                    } else {
                        "exploration_start_conflict"
                    };
                    return self.finish(req, false, msg, ControlOutcome::default());
                }
                if self.used_run_ids.contains(&req.exploration_run_id) {
                    return self.finish(req, false, "exploration_run_id_reuse", ControlOutcome::default());
                }
                if req.goal_pending || req.cancellation_pending {
                    return self.finish(req, false, "exploration_stop_in_progress", ControlOutcome::default());
                }
                if !req.inputs_ready {
                    return self.finish(req, false, "exploration_inputs_not_ready", ControlOutcome::default());
                }
                self.active = true;
                self.paused = false;
                self.session_id = req.product_session_id.clone();
                self.run_id = req.exploration_run_id.clone();
                self.last_start_req = req.request_id.clone();
                self.last_start_session = req.product_session_id.clone();
                self.last_start_run = req.exploration_run_id.clone();
                self.used_run_ids.insert(req.exploration_run_id.clone());
                self.finish(
                    req,
                    true,
                    "exploration_start_admitted",
                    ControlOutcome {
                        reset_planner: true,
                        clear_queue: true,
                        clear_history: true,
                        clear_directed_target: true,
                        ..Default::default()
                    },
                )
            }
            enums::ExplorationCommandKind::PAUSE => {
                if !self.active {
                    return self.finish(req, false, "exploration_not_active", ControlOutcome::default());
                }
                if let Some(err) = self.active_session_err(req) {
                    return self.finish(req, false, err, ControlOutcome::default());
                }
                if self.paused {
                    return self.finish(req, true, "exploration_already_paused", ControlOutcome::default());
                }
                self.paused = true;
                self.finish(
                    req,
                    true,
                    "exploration_pause_admitted",
                    ControlOutcome {
                        clear_queue: true,
                        request_cancel: req.goal_pending,
                        cancel_reason: "exploration_paused".into(),
                        ..Default::default()
                    },
                )
            }
            enums::ExplorationCommandKind::RESUME => {
                if !self.active {
                    return self.finish(req, false, "exploration_not_active", ControlOutcome::default());
                }
                if let Some(err) = self.active_session_err(req) {
                    return self.finish(req, false, err, ControlOutcome::default());
                }
                if !self.paused {
                    return self.finish(req, true, "exploration_already_running", ControlOutcome::default());
                }
                if req.goal_pending || req.cancellation_pending {
                    return self.finish(req, false, "exploration_pause_in_progress", ControlOutcome::default());
                }
                if !req.inputs_ready {
                    return self.finish(req, false, "exploration_inputs_not_ready", ControlOutcome::default());
                }
                self.paused = false;
                self.finish(req, true, "exploration_resume_admitted", ControlOutcome::default())
            }
            enums::ExplorationCommandKind::STOP => {
                if self.active || req.goal_pending || req.cancellation_pending || !self.session_id.is_empty() {
                    if let Some(err) = self.active_session_err(req) {
                        return self.finish(req, false, err, ControlOutcome::default());
                    }
                }
                if !self.active && (req.goal_pending || req.cancellation_pending) {
                    return self.finish(req, true, "exploration_stop_in_progress", ControlOutcome::default());
                }
                if !self.active && !self.paused && !req.goal_pending && !req.cancellation_pending {
                    return self.finish(req, true, "exploration_already_stopped", ControlOutcome::default());
                }
                self.active = false;
                self.paused = false;
                let cancel_reason = if req.reason.is_empty() {
                    "exploration_stopped".to_owned()
                } else {
                    req.reason.clone()
                };
                self.finish(
                    req,
                    true,
                    "exploration_stop_admitted",
                    ControlOutcome {
                        reset_planner: true,
                        clear_queue: true,
                        clear_history: true,
                        clear_directed_target: true,
                        request_cancel: req.goal_pending,
                        cancel_reason,
                        ..Default::default()
                    },
                )
            }
            enums::ExplorationCommandKind::SET_DIRECTED_TARGET => {
                if !self.active {
                    return self.finish(req, false, "exploration_not_active", ControlOutcome::default());
                }
                if req.exploration_run_id != self.run_id {
                    return self.finish(req, false, "directed_target_run_mismatch", ControlOutcome::default());
                }
                if req.product_session_id.is_empty() || req.product_session_id != self.session_id {
                    return self.finish(
                        req,
                        false,
                        "directed_target_product_session_mismatch",
                        ControlOutcome::default(),
                    );
                }
                if !req.snapshot_ready {
                    return self.finish(req, false, "exploration_snapshot_not_ready", ControlOutcome::default());
                }
                if !req.has_directed_target
                    || !req.directed_target_x.is_finite()
                    || !req.directed_target_y.is_finite()
                    || req.directed_target_x.abs() > MAX_COORD_M
                    || req.directed_target_y.abs() > MAX_COORD_M
                    || !req.directed_target_ttl_s.is_finite()
                    || !req.max_directed_target_ttl_s.is_finite()
                    || req.directed_target_ttl_s <= 0.0
                    || req.max_directed_target_ttl_s <= 0.0
                    || req.directed_target_ttl_s > req.max_directed_target_ttl_s
                {
                    return self.finish(req, false, "directed_target_invalid", ControlOutcome::default());
                }
                self.finish(
                    req,
                    true,
                    "directed_exploration_target_set",
                    ControlOutcome {
                        set_directed_target: true,
                        clear_queue: true,
                        request_cancel: req.goal_pending,
                        cancel_reason: "directed_exploration_retarget".into(),
                        ..Default::default()
                    },
                )
            }
            enums::ExplorationCommandKind::CLEAR_DIRECTED_TARGET => {
                if !self.active {
                    return self.finish(req, false, "exploration_not_active", ControlOutcome::default());
                }
                if req.exploration_run_id != self.run_id {
                    return self.finish(req, false, "directed_target_run_mismatch", ControlOutcome::default());
                }
                if req.product_session_id.is_empty() || req.product_session_id != self.session_id {
                    return self.finish(
                        req,
                        false,
                        "directed_target_product_session_mismatch",
                        ControlOutcome::default(),
                    );
                }
                self.finish(
                    req,
                    true,
                    "directed_exploration_target_cleared",
                    ControlOutcome {
                        clear_directed_target: true,
                        clear_queue: true,
                        request_cancel: req.goal_pending,
                        cancel_reason: "directed_exploration_target_cleared".into(),
                        ..Default::default()
                    },
                )
            }
            _ => self.finish(req, false, "unknown_exploration_command", ControlOutcome::default()),
        }
    }
}

// ============================================================================
// Run Event Outbox & Lifecycle
// ============================================================================

#[derive(Clone, Debug, Default)]
pub struct OutboxStats {
    pub accepted: u64,
    pub rejected_invalid: u64,
    pub rejected_backpressure: u64,
    pub delivered: u64,
    pub delivery_failures: u64,
    pub pending: usize,
}

pub struct RunEventOutbox {
    boot_id: String,
    capacity: usize,
    next_seq: u64,
    pending: VecDeque<msg::ExplorationRunEvent>,
    stats: OutboxStats,
}

impl RunEventOutbox {
    pub fn new(boot_id: String, capacity: usize) -> Self {
        Self {
            boot_id,
            capacity: capacity.max(1),
            next_seq: 1,
            pending: VecDeque::new(),
            stats: OutboxStats::default(),
        }
    }

    pub fn boot_id(&self) -> &str {
        &self.boot_id
    }

    pub fn stats(&self) -> &OutboxStats {
        &self.stats
    }

    pub fn can_record(&self, count: usize) -> bool {
        self.pending.len() <= self.capacity && count <= self.capacity - self.pending.len()
    }

    pub fn can_record_motion_stop(&self, count: usize) -> bool {
        let normal_rem = self.capacity.saturating_sub(self.pending.len());
        let reserve_used = self.pending.len().saturating_sub(self.capacity);
        let reserve_rem = MOTION_STOP_RESERVE.saturating_sub(reserve_used);
        count <= normal_rem + reserve_rem
    }

    pub fn push(&mut self, mut ev: msg::ExplorationRunEvent, motion_stop: bool) -> bool {
        if !ev.timestamp_s.is_finite()
            || ev.timestamp_s <= 0.0
            || ev.frame_id != "map"
            || !valid_run_id(&ev.exploration_run_id)
            || ev.start_request_id.is_empty()
            || ev.command_request_id.is_empty()
            || ev.product_session_id.is_empty()
            || ev.reason.is_empty()
            || self.next_seq == 0
        {
            self.stats.rejected_invalid += 1;
            return false;
        }
        let ok_cap = if motion_stop {
            self.can_record_motion_stop(1)
        } else {
            self.can_record(1)
        };
        if !ok_cap {
            self.stats.rejected_backpressure += 1;
            return false;
        }
        ev.boot_id = self.boot_id.clone();
        ev.event_sequence = self.next_seq;
        self.next_seq = self.next_seq.checked_add(1).unwrap_or(0);
        self.pending.push_back(ev);
        self.stats.accepted += 1;
        self.stats.pending = self.pending.len();
        true
    }

    pub fn flush<F>(&mut self, max_events: usize, mut send: F) -> usize
    where
        F: FnMut(&msg::ExplorationRunEvent) -> bool,
    {
        let mut delivered = 0usize;
        while delivered < max_events {
            let Some(front) = self.pending.front() else {
                break;
            };
            if !send(front) {
                self.stats.delivery_failures += 1;
                break;
            }
            self.pending.pop_front();
            delivered += 1;
            self.stats.delivered += 1;
        }
        self.stats.pending = self.pending.len();
        delivered
    }
}

#[derive(Clone, Debug, Default)]
pub struct RunBinding {
    pub exploration_run_id: String,
    pub start_request_id: String,
    pub product_session_id: String,
    pub route: String,
    pub map_id: String,
    pub map_content_epoch: i64,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PendingTerminal {
    None,
    Paused,
    Cancelled,
    Failed,
}

pub struct RunLifecycle {
    binding: RunBinding,
    active: bool,
    state: i32,
    pending_terminal: PendingTerminal,
    pending_cmd_req_id: String,
    pending_reason: String,
    stop_failure_recorded: bool,
}

impl Default for RunLifecycle {
    fn default() -> Self {
        Self {
            binding: RunBinding::default(),
            active: false,
            state: 0,
            pending_terminal: PendingTerminal::None,
            pending_cmd_req_id: String::new(),
            pending_reason: String::new(),
            stop_failure_recorded: false,
        }
    }
}

impl RunLifecycle {
    pub fn active(&self) -> bool {
        self.active
    }
    pub fn stop_confirmation_pending(&self) -> bool {
        self.active && self.pending_terminal != PendingTerminal::None
    }

    fn make_event(
        &self,
        kind: i32,
        state: i32,
        cmd_req_id: &str,
        timestamp_s: f64,
        reason: &str,
        stop_confirmed: bool,
        stop_reason: &str,
    ) -> msg::ExplorationRunEvent {
        msg::ExplorationRunEvent {
            timestamp_s,
            frame_id: "map".into(),
            boot_id: String::new(),
            event_sequence: 0,
            kind,
            exploration_run_id: self.binding.exploration_run_id.clone(),
            start_request_id: self.binding.start_request_id.clone(),
            command_request_id: cmd_req_id.to_owned(),
            product_session_id: self.binding.product_session_id.clone(),
            state,
            route: self.binding.route.clone(),
            map_id: self.binding.map_id.clone(),
            map_content_epoch: self.binding.map_content_epoch,
            reason: reason.to_owned(),
            motion_stop_confirmed: stop_confirmed,
            motion_stop_reason: stop_reason.to_owned(),
        }
    }

    pub fn start(&mut self, outbox: &mut RunEventOutbox, binding: RunBinding, now_s: f64, reason: &str) -> bool {
        let Some(route) = Route::parse(&binding.route) else {
            return false;
        };
        if self.active
            || !valid_run_id(&binding.exploration_run_id)
            || binding.start_request_id.is_empty()
            || binding.product_session_id.is_empty()
            || !canonical_route_map_id(route, &binding.map_id, binding.map_content_epoch)
            || !outbox.can_record(2)
        {
            return false;
        }
        self.binding = binding;
        let e1 = self.make_event(
            enums::ExplorationRunEventKind::ADMITTED,
            enums::ExplorationRunState::ADMITTED,
            &self.binding.start_request_id,
            now_s,
            reason,
            false,
            "",
        );
        let e2 = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            enums::ExplorationRunState::RUNNING,
            &self.binding.start_request_id,
            now_s,
            "exploration_running",
            false,
            "",
        );
        if !outbox.push(e1, false) || !outbox.push(e2, false) {
            return false;
        }
        self.active = true;
        self.state = enums::ExplorationRunState::RUNNING;
        self.pending_terminal = PendingTerminal::None;
        self.pending_cmd_req_id.clear();
        self.pending_reason.clear();
        self.stop_failure_recorded = false;
        true
    }

    fn finish_without_motion(
        &mut self,
        outbox: &mut RunEventOutbox,
        state: i32,
        cmd_req_id: &str,
        now_s: f64,
        reason: &str,
        motion_stop: bool,
    ) -> bool {
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            state,
            cmd_req_id,
            now_s,
            reason,
            true,
            "no_pending_motion",
        );
        if !outbox.push(ev, motion_stop) {
            return false;
        }
        self.state = state;
        self.pending_terminal = PendingTerminal::None;
        self.pending_cmd_req_id.clear();
        self.pending_reason.clear();
        self.stop_failure_recorded = false;
        if is_terminal_run_state(state) {
            self.active = false;
        }
        true
    }

    pub fn pause(
        &mut self,
        outbox: &mut RunEventOutbox,
        cmd_req_id: &str,
        now_s: f64,
        reason: &str,
        motion_pending: bool,
    ) -> bool {
        if !self.active || self.state != enums::ExplorationRunState::RUNNING || cmd_req_id.is_empty() {
            return false;
        }
        if !motion_pending {
            return self.finish_without_motion(
                outbox,
                enums::ExplorationRunState::PAUSED,
                cmd_req_id,
                now_s,
                reason,
                true,
            );
        }
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            enums::ExplorationRunState::PAUSING,
            cmd_req_id,
            now_s,
            reason,
            false,
            "",
        );
        if !outbox.push(ev, true) {
            return false;
        }
        self.state = enums::ExplorationRunState::PAUSING;
        self.pending_terminal = PendingTerminal::Paused;
        self.pending_cmd_req_id = cmd_req_id.to_owned();
        self.pending_reason = reason.to_owned();
        self.stop_failure_recorded = false;
        true
    }

    pub fn resume(&mut self, outbox: &mut RunEventOutbox, cmd_req_id: &str, now_s: f64, reason: &str) -> bool {
        if !self.active
            || self.state != enums::ExplorationRunState::PAUSED
            || self.stop_confirmation_pending()
            || cmd_req_id.is_empty()
        {
            return false;
        }
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            enums::ExplorationRunState::RUNNING,
            cmd_req_id,
            now_s,
            reason,
            false,
            "",
        );
        if !outbox.push(ev, false) {
            return false;
        }
        self.state = enums::ExplorationRunState::RUNNING;
        true
    }

    pub fn cancel(
        &mut self,
        outbox: &mut RunEventOutbox,
        cmd_req_id: &str,
        now_s: f64,
        reason: &str,
        motion_pending: bool,
    ) -> bool {
        if !self.active || cmd_req_id.is_empty() {
            return false;
        }
        if self.stop_confirmation_pending() {
            self.pending_terminal = PendingTerminal::Cancelled;
            self.pending_cmd_req_id = cmd_req_id.to_owned();
            self.pending_reason = reason.to_owned();
            return true;
        }
        if !motion_pending {
            return self.finish_without_motion(
                outbox,
                enums::ExplorationRunState::CANCELLED,
                cmd_req_id,
                now_s,
                reason,
                true,
            );
        }
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            enums::ExplorationRunState::CANCELLING,
            cmd_req_id,
            now_s,
            reason,
            false,
            "",
        );
        if !outbox.push(ev, true) {
            return false;
        }
        self.state = enums::ExplorationRunState::CANCELLING;
        self.pending_terminal = PendingTerminal::Cancelled;
        self.pending_cmd_req_id = cmd_req_id.to_owned();
        self.pending_reason = reason.to_owned();
        self.stop_failure_recorded = false;
        true
    }

    pub fn complete(&mut self, outbox: &mut RunEventOutbox, now_s: f64, reason: &str) -> bool {
        if !self.active
            || self.state != enums::ExplorationRunState::RUNNING
            || self.stop_confirmation_pending()
        {
            return false;
        }
        let start_req = self.binding.start_request_id.clone();
        self.finish_without_motion(
            outbox,
            enums::ExplorationRunState::COMPLETED,
            &start_req,
            now_s,
            reason,
            false,
        )
    }

    pub fn fail(&mut self, outbox: &mut RunEventOutbox, now_s: f64, reason: &str, motion_pending: bool) -> bool {
        if !self.active {
            return false;
        }
        let start_req = self.binding.start_request_id.clone();
        if !motion_pending {
            return self.finish_without_motion(
                outbox,
                enums::ExplorationRunState::FAILED,
                &start_req,
                now_s,
                reason,
                true,
            );
        }
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            enums::ExplorationRunState::CANCELLING,
            &start_req,
            now_s,
            reason,
            false,
            "",
        );
        if !outbox.push(ev, true) {
            return false;
        }
        self.state = enums::ExplorationRunState::CANCELLING;
        self.pending_terminal = PendingTerminal::Failed;
        self.pending_cmd_req_id = start_req;
        self.pending_reason = reason.to_owned();
        self.stop_failure_recorded = false;
        true
    }

    pub fn confirm_motion_stop(
        &mut self,
        outbox: &mut RunEventOutbox,
        now_s: f64,
        stop_reason: &str,
    ) -> bool {
        if !self.active || self.pending_terminal == PendingTerminal::None || stop_reason.is_empty() {
            return false;
        }
        let target = match self.pending_terminal {
            PendingTerminal::Paused => enums::ExplorationRunState::PAUSED,
            PendingTerminal::Cancelled => enums::ExplorationRunState::CANCELLED,
            PendingTerminal::Failed => enums::ExplorationRunState::FAILED,
            PendingTerminal::None => return false,
        };
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            target,
            &self.pending_cmd_req_id,
            now_s,
            &self.pending_reason,
            true,
            stop_reason,
        );
        if !outbox.push(ev, true) {
            return false;
        }
        self.state = target;
        self.pending_terminal = PendingTerminal::None;
        self.pending_cmd_req_id.clear();
        self.pending_reason.clear();
        self.stop_failure_recorded = false;
        if is_terminal_run_state(target) {
            self.active = false;
        }
        true
    }

    pub fn record_stop_failure(&mut self, outbox: &mut RunEventOutbox, now_s: f64, reason: &str) -> bool {
        if !self.active || self.pending_terminal == PendingTerminal::None || reason.is_empty() {
            return false;
        }
        if self.stop_failure_recorded {
            return true;
        }
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STOP_CONFIRMATION_FAILED,
            self.state,
            &self.pending_cmd_req_id,
            now_s,
            reason,
            false,
            reason,
        );
        if !outbox.push(ev, true) {
            return false;
        }
        self.stop_failure_recorded = true;
        true
    }
}

// ============================================================================
// Goal Command Lane (Route::Map) & Segment Correlation (Route::Live)
// ============================================================================

#[derive(Clone, Debug)]
pub struct GoalCommandWrite {
    pub task_id: String,
    pub request_id: String,
    pub kind: i32,
    pub target: LtExplorePose2D,
    pub reason: String,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum GoalCommandDeadline {
    StartAck,
    CancelTerminal,
}

pub struct GoalCommandLane {
    retry_s: f64,
    timeout_s: f64,
    task_id: String,
    start_req_id: String,
    target: LtExplorePose2D,
    active: bool,
    cancel_req_id: String,
    cancel_reason: String,
    last_start_write_s: Option<f64>,
    last_cancel_write_s: Option<f64>,
    phase_started_s: f64,
    pending_deadline: Option<GoalCommandDeadline>,
    start_written: bool,
    start_acked: bool,
    cancel_acked: bool,
    deadline_expired: bool,
}

impl GoalCommandLane {
    pub fn new(retry_s: f64, timeout_s: f64) -> Self {
        Self {
            retry_s: retry_s.max(0.05),
            timeout_s: timeout_s.max(0.1),
            task_id: String::new(),
            start_req_id: String::new(),
            target: LtExplorePose2D::default(),
            active: false,
            cancel_req_id: String::new(),
            cancel_reason: String::new(),
            last_start_write_s: None,
            last_cancel_write_s: None,
            phase_started_s: 0.0,
            pending_deadline: None,
            start_written: false,
            start_acked: false,
            cancel_acked: false,
            deadline_expired: false,
        }
    }

    pub fn begin_goal(&mut self, task_id: String, start_req_id: String, target: LtExplorePose2D, now_s: f64) {
        self.task_id = task_id;
        self.start_req_id = start_req_id;
        self.target = target;
        self.active = true;
        self.cancel_req_id.clear();
        self.cancel_reason.clear();
        self.last_start_write_s = None;
        self.last_cancel_write_s = None;
        self.phase_started_s = now_s;
        self.pending_deadline = None;
        self.start_written = false;
        self.start_acked = false;
        self.cancel_acked = false;
        self.deadline_expired = false;
    }

    pub fn request_cancel(&mut self, reason: &str, now_s: f64) -> bool {
        if !self.active {
            return false;
        }
        if !self.cancel_req_id.is_empty() {
            return true;
        }
        if !self.start_written {
            self.finish_goal();
            return false;
        }
        self.cancel_req_id = format!("{}-cancel", self.start_req_id);
        self.cancel_reason = if reason.is_empty() { "cancel".into() } else { reason.to_owned() };
        self.phase_started_s = now_s;
        self.pending_deadline = None;
        self.deadline_expired = false;
        true
    }

    pub fn cancel_req_id(&self) -> &str {
        &self.cancel_req_id
    }

    pub fn finish_goal(&mut self) {
        self.active = false;
        self.task_id.clear();
        self.start_req_id.clear();
        self.cancel_req_id.clear();
        self.cancel_reason.clear();
        self.last_start_write_s = None;
        self.last_cancel_write_s = None;
        self.pending_deadline = None;
        self.start_written = false;
        self.start_acked = false;
        self.cancel_acked = false;
        self.deadline_expired = false;
    }

    pub fn advance(
        &mut self,
        now_s: f64,
        transport_ready: bool,
        acks: &[msg::NavigationCommandAck],
    ) -> Vec<GoalCommandWrite> {
        let mut writes = Vec::new();
        if !self.active {
            return writes;
        }
        for ack in acks {
            if ack.kind == enums::NavigationCommandKind::GOAL
                && ack.task_id == self.task_id
                && ack.request_id == self.start_req_id
            {
                self.start_acked = true;
            } else if ack.kind == enums::NavigationCommandKind::TASK_CANCEL
                && ack.task_id == self.task_id
                && ack.request_id == self.cancel_req_id
            {
                self.cancel_acked = ack.accepted;
            }
        }
        let due = now_s - self.phase_started_s >= self.timeout_s;
        if !self.deadline_expired
            && ((self.cancel_req_id.is_empty() && !self.start_acked && due)
                || (!self.cancel_req_id.is_empty() && due))
        {
            self.deadline_expired = true;
            self.pending_deadline = Some(if self.cancel_req_id.is_empty() {
                GoalCommandDeadline::StartAck
            } else {
                GoalCommandDeadline::CancelTerminal
            });
        }
        if self.deadline_expired || !transport_ready {
            return writes;
        }
        if self.cancel_req_id.is_empty() {
            let start_due = !self.start_acked
                && self.last_start_write_s.is_none_or(|t| now_s - t >= self.retry_s);
            if start_due {
                writes.push(GoalCommandWrite {
                    task_id: self.task_id.clone(),
                    request_id: self.start_req_id.clone(),
                    kind: enums::NavigationCommandKind::GOAL,
                    target: self.target,
                    reason: String::new(),
                });
                self.last_start_write_s = Some(now_s);
            }
        } else {
            let cancel_due = !self.cancel_acked
                && self.last_cancel_write_s.is_none_or(|t| now_s - t >= self.retry_s);
            if cancel_due {
                writes.push(GoalCommandWrite {
                    task_id: self.task_id.clone(),
                    request_id: self.cancel_req_id.clone(),
                    kind: enums::NavigationCommandKind::TASK_CANCEL,
                    target: LtExplorePose2D::default(),
                    reason: self.cancel_reason.clone(),
                });
                self.last_cancel_write_s = Some(now_s);
            }
        }
        writes
    }

    pub fn take_deadline(&mut self) -> Option<GoalCommandDeadline> {
        self.pending_deadline.take()
    }

    pub fn record_write_result(&mut self, request_id: &str, ok: bool) {
        if !self.active {
            return;
        }
        if request_id == self.start_req_id {
            if ok {
                self.start_written = true;
            } else {
                self.last_start_write_s = None;
            }
        } else if !self.cancel_req_id.is_empty() && request_id == self.cancel_req_id && !ok {
            self.last_cancel_write_s = None;
        }
    }
}

#[derive(Clone, Debug)]
pub struct SegmentBinding {
    pub request_id: String,
    pub session_id: String,
    pub reset_epoch: u64,
    pub minimum_generation: u64,
}

impl SegmentBinding {
    pub fn matches(
        &self,
        req_id: &str,
        frame_id: &str,
        session_id: &str,
        reset_epoch: u64,
        generation: u64,
        live: bool,
        expected_exec_gen: u64,
    ) -> bool {
        !self.request_id.is_empty()
            && frame_id == "map"
            && live
            && self.request_id == req_id
            && self.session_id == session_id
            && self.reset_epoch == reset_epoch
            && generation >= self.minimum_generation
            && (expected_exec_gen == 0 || generation == expected_exec_gen)
    }
}

#[derive(Clone, Debug)]
pub struct SegmentReplanBarrier {
    pub map: ExploreMapIdentity,
    pub terminal_generation: u64,
}

impl SegmentReplanBarrier {
    pub fn satisfied(&self, snap: &ExploreMapIdentity) -> bool {
        snap.valid()
            && snap.live
            && same_map_epoch(&self.map, snap)
            && snap.generation > self.terminal_generation
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_odom(frame: &str, stamp_sec: i32, x: f64, y: f64) -> msg::Odometry {
        msg::Odometry {
            header: msg::Header {
                stamp: msg::Time { sec: stamp_sec, nanosec: 0 },
                frame_id: frame.into(),
            },
            child_frame_id: "body".into(),
            pose: msg::PoseWithCovariance {
                pose: msg::Pose {
                    position: msg::Point { x, y, z: 0.0 },
                    orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
                covariance: [0.0; 36],
            },
            twist: msg::TwistWithCovariance::default(),
        }
    }

    // Live odometry and TF with NTP-skewed header stamps stay accepted via monotonic receipt time.
    #[test]
    fn odom_freshness_tolerates_ntp_header_skew() {
        let cfg = InputGateConfig {
            odometry_max_age_s: 0.5,
            transform_max_age_s: 1.0,
            ..InputGateConfig::default()
        };
        let odom = sample_odom("odom", 1_700_000_000, 1.5, -0.5);
        let tf = Rigid2D { x: 2.0, y: 1.0, yaw: 0.0, stamp_s: 1_700_000_000.0 };

        let (pose, recv_s) = map_pose_from_odometry(&odom, 10.0, Some(tf), 9.8, 10.1, &cfg)
            .expect("fresh monotonic receipt must pass despite wall-clock offset");
        assert!((pose.x - 3.5).abs() < 1e-9);
        assert!((pose.y - 0.5).abs() < 1e-9);
        assert!((recv_s - 10.0).abs() < 1e-9);

        // Stale monotonic odometry receipt fails closed.
        assert_eq!(
            map_pose_from_odometry(&odom, 9.0, Some(tf), 10.0, 10.1, &cfg),
            Err("odometry_stale")
        );
        // Stale monotonic TF receipt fails closed.
        assert_eq!(
            map_pose_from_odometry(&odom, 10.0, Some(tf), 8.5, 10.1, &cfg),
            Err("map_odom_transform_stale")
        );
        // Non-positive header stamp is still rejected.
        let zero_odom = sample_odom("map", 0, 1.0, 2.0);
        assert_eq!(
            map_pose_from_odometry(&zero_odom, 10.0, None, 0.0, 10.1, &cfg),
            Err("odometry_stale")
        );
    }
}
