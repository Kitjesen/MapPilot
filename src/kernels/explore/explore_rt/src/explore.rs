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
        match s { "map" => Some(Self::Map), "live" => Some(Self::Live), _ => None }
    }
    pub fn as_str(self) -> &'static str {
        match self { Self::Map => "map", Self::Live => "live" }
    }
    pub fn uses_live_segment(self) -> bool { self == Self::Live }
}

pub fn valid_run_id(id: &str) -> bool {
    !id.is_empty() && id.len() <= 128 && id.bytes().all(|b| b.is_ascii_graphic())
}

fn valid_xy(x: f64, y: f64) -> bool {
    x.is_finite() && y.is_finite() && x.abs() <= MAX_COORD_M && y.abs() <= MAX_COORD_M
}

pub fn canonical_route_map_id(route: Route, map_id: &str, content_epoch: i64) -> bool {
    match route {
        Route::Live => map_id.is_empty() && content_epoch == 0,
        Route::Map => !map_id.is_empty() && content_epoch > 0,
    }
}

#[allow(clippy::too_many_arguments)]
pub fn canonical_snapshot_binding(
    route: Route, expected_session: &str, expected_map_id: &str, expected_epoch: i64,
    snap_session: &str, snap_live: bool, snap_map_id: &str, snap_epoch: i64,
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
    use enums::ExplorationRunState as S;
    matches!(state, S::COMPLETED | S::CANCELLED | S::FAILED)
}

pub fn goal_state_name(state: i32) -> &'static str {
    use enums::NavigationGoalState as S;
    match state {
        S::PLANNING => "planning",
        S::PATH_ACTIVE => "path_active",
        S::FAILED => "failed",
        S::REACHED => "reached",
        S::CANCELLED => "cancelled",
        S::PAUSED => "paused",
        _ => "unknown",
    }
}

pub fn is_known_goal_state(state: i32) -> bool {
    goal_state_name(state) != "unknown"
}

pub fn is_terminal_segment_state(state: i32) -> bool {
    matches!(
        state,
        SEGMENT_STATE_REACHED | SEGMENT_STATE_FAILED | SEGMENT_STATE_CANCELLED | SEGMENT_STATE_STALE_BINDING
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
            width: self.width, height: self.height, resolution: self.resolution,
            origin_x: self.origin_x, origin_y: self.origin_y, cells: &self.cells,
        }
    }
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
            odometry_max_age_s: 1.5, snapshot_max_age_s: 5.0,
            transform_max_age_s: 2.0, future_tolerance_s: 0.5, max_grid_cells: 1_000_000,
        }
    }
}

pub fn stamp_seconds(stamp: &msg::Time) -> f64 {
    (stamp.sec as f64) + (stamp.nanosec as f64) * 1e-9
}

pub fn stamp_fresh(stamp_s: f64, now_s: f64, max_age_s: f64, future_tol_s: f64) -> bool {
    stamp_s.is_finite() && stamp_s > 0.0
        && now_s.is_finite() && now_s > 0.0
        && max_age_s.is_finite() && max_age_s >= 0.0
        && future_tol_s.is_finite() && future_tol_s >= 0.0
        && (-future_tol_s..=max_age_s).contains(&(now_s - stamp_s))
}

fn identity_quat(q: &msg::Quaternion) -> bool {
    let norm = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
    norm.is_finite() && norm > 1e-9
        && [q.x, q.y, q.z].iter().all(|v| (v / norm).abs() <= 1e-6)
        && ((q.w / norm).abs() - 1.0).abs() <= 1e-6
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
    let route = if identity.live { Route::Live } else { Route::Map };
    if identity.frame_id != "map" { return Err("snapshot_frame_not_map"); }
    if !identity.valid() { return Err("snapshot_identity_invalid"); }
    if !canonical_route_map_id(route, &identity.map_id, identity.map_content_epoch) {
        return Err("snapshot_route_map_identity_invalid");
    }
    if !stamp_s.is_finite() || stamp_s <= 0.0 { return Err("snapshot_stamp_invalid"); }
    if !raw.info.resolution.is_finite() || raw.info.resolution <= 0.0 || raw.info.width == 0 || raw.info.height == 0 {
        return Err("snapshot_geometry_invalid");
    }
    if !raw.info.origin.position.x.is_finite() || !raw.info.origin.position.y.is_finite() || !identity_quat(&raw.info.origin.orientation) {
        return Err("snapshot_origin_unsupported");
    }
    let cells_len = (raw.info.width as usize)
        .checked_mul(raw.info.height as usize)
        .filter(|&n| n <= cfg.max_grid_cells)
        .ok_or("snapshot_grid_resource_limit")?;
    if raw.data.len() != cells_len { return Err("snapshot_data_size_mismatch"); }
    let cells = raw.data.iter().map(|&b| match b {
        0 => Ok(CELL_FREE), 100 => Ok(CELL_OCCUPIED), 255 => Ok(CELL_UNKNOWN),
        _ => Err("snapshot_not_trinary"),
    }).collect::<Result<Vec<_>, _>>()?;
    let (wi, hi) = (raw.info.width as i32, raw.info.height as i32);
    let surfaces = raw.surfaces.iter().take(cfg.max_grid_cells).filter_map(|s| {
        ((0..hi).contains(&s.row) && (0..wi).contains(&s.col) && s.z_m.is_finite())
            .then_some(SurfaceNode3D { row: s.row, col: s.col, z_m: s.z_m, terrain_cost: s.terrain_cost, flags: s.flags })
    }).collect();
    Ok(ExplorationSnapshot {
        grid: OwnedGrid2D {
            width: wi, height: hi, resolution: raw.info.resolution as f64,
            origin_x: raw.info.origin.position.x, origin_y: raw.info.origin.position.y, cells,
        },
        surfaces, identity, stamp_s,
    })
}

pub fn load_saved_coverage_grid(occupancy_path: &Path, max_grid_cells: usize) -> Result<OwnedGrid2D, String> {
    let bytes = fs::read(occupancy_path).map_err(|e| format!("failed to read {}: {e}", occupancy_path.display()))?;
    let artifact = decode_occupancy_npz(&bytes).map_err(|e| e.message)?;
    if artifact.grid.len() > max_grid_cells {
        return Err("saved_map_occupancy_exceeds_max_grid_cells".into());
    }
    // Map arbitrary occupancy probabilities [0..100] to trinary contract expected by TarePolicy.
    let cells = artifact.grid.iter()
        .map(|&v| if v < 0 { CELL_UNKNOWN } else if v >= 50 { CELL_OCCUPIED } else { CELL_FREE })
        .collect();
    Ok(OwnedGrid2D {
        width: artifact.meta.cols, height: artifact.meta.rows, resolution: artifact.meta.resolution,
        origin_x: artifact.meta.origin_x, origin_y: artifact.meta.origin_y, cells,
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
    pub fn revision(&self) -> u64 { self.revision }

    fn advance_rev(&mut self) -> u64 {
        self.revision = self.revision.wrapping_add(1).max(1);
        self.revision
    }

    pub fn set(
        &mut self, session_id: &str, map: &ExploreMapIdentity,
        x: f64, y: f64, ttl_s: f64, now_s: f64,
    ) -> Result<u64, &'static str> {
        if session_id.is_empty() { return Err("directed_target_product_session_empty"); }
        if !map.valid() { return Err("directed_target_map_identity_invalid"); }
        if !valid_xy(x, y) { return Err("directed_target_coordinate_invalid"); }
        if !ttl_s.is_finite() || ttl_s <= 0.0 || ttl_s > MAX_DIRECTED_TTL_S { return Err("directed_target_ttl_invalid"); }
        if !now_s.is_finite() { return Err("directed_target_clock_invalid"); }
        let rev = self.advance_rev();
        self.current = Some(DirectedIntent {
            x, y, map: map.clone(), product_session_id: session_id.to_owned(),
            revision: rev, expires_at_s: now_s + ttl_s,
        });
        Ok(rev)
    }

    pub fn clear(&mut self) -> (bool, u64, &'static str) {
        if self.current.take().is_none() {
            return (false, self.revision, "directed_exploration_target_already_clear");
        }
        (true, self.advance_rev(), "directed_exploration_target_cleared")
    }

    pub fn expire(&mut self, now_s: f64) -> bool {
        if !self.current.as_ref().is_some_and(|c| now_s.is_finite() && now_s >= c.expires_at_s) {
            return false;
        }
        self.current = None;
        self.advance_rev();
        true
    }

    pub fn reset(&mut self) { self.current = None; self.revision = 0; }

    pub fn current(&self, session_id: &str, map: &ExploreMapIdentity, now_s: f64) -> Option<&DirectedIntent> {
        self.current.as_ref().filter(|c| {
            now_s.is_finite() && now_s < c.expires_at_s
                && c.product_session_id == session_id && same_map_epoch(&c.map, map)
        })
    }
}

// ============================================================================
// ExploreControl (Idempotent Command State Machine)
// ============================================================================

#[derive(Clone, Copy, Debug)]
pub struct ControlInput<'a> {
    pub cmd: &'a msg::ExplorationCommandRequest,
    pub expected_session_id: &'a str,
    pub now_s: f64,
    pub max_age_s: f64,
    pub future_tolerance_s: f64,
    pub max_directed_target_ttl_s: f64,
    pub inputs_ready: bool,
    pub snapshot_ready: bool,
    pub goal_pending: bool,
    pub cancellation_pending: bool,
    pub event_capacity_ready: bool,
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

fn same_f64(a: f64, b: f64) -> bool { a == b || (a.is_nan() && b.is_nan()) }

#[derive(Default)]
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
        Self { cache_limit: cache_limit.max(1), ..Self::default() }
    }

    pub fn active(&self) -> bool { self.active }
    pub fn paused(&self) -> bool { self.paused }
    pub fn running(&self) -> bool { self.active && !self.paused }
    pub fn run_id(&self) -> &str { &self.run_id }
    pub fn session_id(&self) -> &str { &self.session_id }

    pub fn complete(&mut self) -> bool {
        if !self.active { return false; }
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
        if let Some(rec) = self.ack_cache.get_mut(req_id) { rec.intent_revision = rev; }
    }

    fn dup_outcome(cmd: &msg::ExplorationCommandRequest, accepted: bool, reason: String, rev: u64) -> ControlOutcome {
        ControlOutcome {
            accepted, duplicate: true, reason, intent_revision: rev,
            exploration_run_id: cmd.exploration_run_id.clone(),
            product_session_id: cmd.product_session_id.clone(),
            ..Default::default()
        }
    }

    fn finish(
        &mut self, cmd: &msg::ExplorationCommandRequest, accepted: bool, reason: &str, mut out: ControlOutcome,
    ) -> ControlOutcome {
        out.accepted = accepted;
        out.reason = reason.to_owned();
        out.exploration_run_id = cmd.exploration_run_id.clone();
        out.product_session_id = cmd.product_session_id.clone();
        if !cmd.request_id.is_empty() {
            if !self.ack_cache.contains_key(&cmd.request_id) {
                self.ack_order.push_back(cmd.request_id.clone());
            }
            self.ack_cache.insert(cmd.request_id.clone(), CachedAck {
                kind: cmd.kind, run_id: cmd.exploration_run_id.clone(),
                session_id: cmd.product_session_id.clone(), has_target: cmd.has_directed_target,
                target_x: cmd.directed_target_x, target_y: cmd.directed_target_y,
                target_ttl: cmd.directed_target_ttl_s, accepted,
                reason: out.reason.clone(), intent_revision: out.intent_revision,
            });
            while self.ack_order.len() > self.cache_limit {
                if let Some(old) = self.ack_order.pop_front() { self.ack_cache.remove(&old); }
            }
        }
        out
    }

    fn reject(&mut self, cmd: &msg::ExplorationCommandRequest, reason: &str) -> ControlOutcome {
        self.finish(cmd, false, reason, ControlOutcome::default())
    }

    fn start_session_err(req: &ControlInput<'_>) -> Option<&'static str> {
        if req.cmd.product_session_id.is_empty() { Some("exploration_product_session_id_empty") }
        else if req.expected_session_id.is_empty() { Some("exploration_product_session_unverified") }
        else if req.cmd.product_session_id != req.expected_session_id { Some("exploration_product_session_mismatch") }
        else { None }
    }

    fn session_binding_err(&self, cmd: &msg::ExplorationCommandRequest, directed: bool) -> Option<&'static str> {
        if cmd.exploration_run_id != self.run_id {
            Some(if directed { "directed_target_run_mismatch" } else { "exploration_run_mismatch" })
        } else if cmd.product_session_id.is_empty() {
            Some(if directed { "directed_target_product_session_mismatch" } else { "exploration_product_session_id_empty" })
        } else if cmd.product_session_id != self.session_id {
            Some(if directed { "directed_target_product_session_mismatch" } else { "exploration_product_session_mismatch" })
        } else {
            None
        }
    }

    fn active_binding_err(&self, cmd: &msg::ExplorationCommandRequest, directed: bool) -> Option<&'static str> {
        if !self.active { Some("exploration_not_active") } else { self.session_binding_err(cmd, directed) }
    }

    pub fn apply(&mut self, req: &ControlInput<'_>) -> ControlOutcome {
        use enums::ExplorationCommandKind as K;
        let cmd = req.cmd;
        if cmd.request_id.is_empty() { return self.reject(cmd, "exploration_request_id_empty"); }
        if let Some(c) = self.ack_cache.get(&cmd.request_id) {
            let err = if c.kind != cmd.kind { Some("duplicate_request_id_kind_mismatch") }
                else if cmd.exploration_run_id != c.run_id { Some("duplicate_request_id_run_mismatch") }
                else if cmd.kind == K::START {
                    Self::start_session_err(req).or_else(|| (cmd.product_session_id != c.session_id).then_some("duplicate_request_id_product_session_mismatch"))
                } else if cmd.product_session_id != c.session_id { Some("duplicate_request_id_product_session_mismatch") }
                else if cmd.kind == K::SET_DIRECTED_TARGET
                    && (cmd.has_directed_target != c.has_target
                        || !same_f64(cmd.directed_target_x, c.target_x)
                        || !same_f64(cmd.directed_target_y, c.target_y)
                        || !same_f64(cmd.directed_target_ttl_s, c.target_ttl))
                { Some("duplicate_request_id_directed_target_mismatch") }
                else { None };
            let (acc, rsn) = err.map_or_else(|| (c.accepted, c.reason.clone()), |e| (false, e.into()));
            return Self::dup_outcome(cmd, acc, rsn, c.intent_revision);
        }
        if cmd.kind == K::START && !self.last_start_req.is_empty() && cmd.request_id == self.last_start_req {
            let err = Self::start_session_err(req)
                .or_else(|| (cmd.exploration_run_id != self.last_start_run).then_some("duplicate_request_id_run_mismatch"))
                .or_else(|| (cmd.product_session_id != self.last_start_session).then_some("duplicate_request_id_product_session_mismatch"));
            let (acc, rsn) = err.map_or((true, "exploration_start_admitted"), |e| (false, e));
            return Self::dup_outcome(cmd, acc, rsn.into(), 0);
        }

        let envelope_err = if !(K::START..=K::CONFIGURE_ROUTE).contains(&cmd.kind) { Some("unknown_exploration_command") }
            else if cmd.header.frame_id != "map" { Some("exploration_command_frame_must_be_map") }
            else if !stamp_fresh(stamp_seconds(&cmd.header.stamp), req.now_s, req.max_age_s, req.future_tolerance_s) {
                Some("exploration_command_stamp_stale")
            } else if !valid_run_id(&cmd.exploration_run_id) { Some("exploration_run_id_invalid") }
            else if cmd.exploration_run_id == cmd.request_id { Some("exploration_run_id_matches_request_id") }
            else if cmd.request_id.len() > 128 || cmd.product_session_id.len() > 128
                || req.expected_session_id.len() > 128 || cmd.reason.len() > 256
            { Some("exploration_command_field_too_long") }
            else { None };
        if let Some(err) = envelope_err { return self.reject(cmd, err); }

        if matches!(cmd.kind, K::START | K::PAUSE | K::RESUME | K::STOP) && !req.event_capacity_ready {
            return ControlOutcome {
                reason: "exploration_event_outbox_backpressure".into(),
                exploration_run_id: cmd.exploration_run_id.clone(),
                product_session_id: cmd.product_session_id.clone(),
                ..Default::default()
            };
        }

        match cmd.kind {
            K::START => {
                if let Some(err) = Self::start_session_err(req) { return self.reject(cmd, err); }
                if self.active {
                    let msg = if cmd.product_session_id != self.session_id { "exploration_product_session_conflict" } else { "exploration_start_conflict" };
                    return self.reject(cmd, msg);
                }
                if self.used_run_ids.contains(&cmd.exploration_run_id) { return self.reject(cmd, "exploration_run_id_reuse"); }
                if req.goal_pending || req.cancellation_pending { return self.reject(cmd, "exploration_stop_in_progress"); }
                if !req.inputs_ready { return self.reject(cmd, "exploration_inputs_not_ready"); }
                self.active = true;
                self.paused = false;
                self.session_id = cmd.product_session_id.clone();
                self.run_id = cmd.exploration_run_id.clone();
                self.last_start_req = cmd.request_id.clone();
                self.last_start_session = cmd.product_session_id.clone();
                self.last_start_run = cmd.exploration_run_id.clone();
                self.used_run_ids.insert(cmd.exploration_run_id.clone());
                self.finish(cmd, true, "exploration_start_admitted", ControlOutcome {
                    reset_planner: true, clear_queue: true, clear_history: true, clear_directed_target: true, ..Default::default()
                })
            }
            K::PAUSE => {
                if let Some(err) = self.active_binding_err(cmd, false) { return self.reject(cmd, err); }
                if self.paused { return self.finish(cmd, true, "exploration_already_paused", ControlOutcome::default()); }
                self.paused = true;
                self.finish(cmd, true, "exploration_pause_admitted", ControlOutcome {
                    clear_queue: true, request_cancel: req.goal_pending, cancel_reason: "exploration_paused".into(), ..Default::default()
                })
            }
            K::RESUME => {
                if let Some(err) = self.active_binding_err(cmd, false) { return self.reject(cmd, err); }
                if !self.paused { return self.finish(cmd, true, "exploration_already_running", ControlOutcome::default()); }
                if req.goal_pending || req.cancellation_pending { return self.reject(cmd, "exploration_pause_in_progress"); }
                if !req.inputs_ready { return self.reject(cmd, "exploration_inputs_not_ready"); }
                self.paused = false;
                self.finish(cmd, true, "exploration_resume_admitted", ControlOutcome::default())
            }
            K::STOP => {
                if self.active || req.goal_pending || req.cancellation_pending || !self.session_id.is_empty() {
                    if let Some(err) = self.session_binding_err(cmd, false) { return self.reject(cmd, err); }
                }
                if !self.active && (req.goal_pending || req.cancellation_pending) {
                    return self.finish(cmd, true, "exploration_stop_in_progress", ControlOutcome::default());
                }
                if !self.active && !self.paused && !req.goal_pending && !req.cancellation_pending {
                    return self.finish(cmd, true, "exploration_already_stopped", ControlOutcome::default());
                }
                self.active = false;
                self.paused = false;
                let cancel_reason = if cmd.reason.is_empty() { "exploration_stopped".to_owned() } else { cmd.reason.clone() };
                self.finish(cmd, true, "exploration_stop_admitted", ControlOutcome {
                    reset_planner: true, clear_queue: true, clear_history: true,
                    clear_directed_target: true, request_cancel: req.goal_pending, cancel_reason, ..Default::default()
                })
            }
            K::SET_DIRECTED_TARGET | K::CLEAR_DIRECTED_TARGET => {
                if let Some(err) = self.active_binding_err(cmd, true) { return self.reject(cmd, err); }
                let is_set = cmd.kind == K::SET_DIRECTED_TARGET;
                if is_set {
                    if !req.snapshot_ready { return self.reject(cmd, "exploration_snapshot_not_ready"); }
                    if !cmd.has_directed_target || !valid_xy(cmd.directed_target_x, cmd.directed_target_y)
                        || !cmd.directed_target_ttl_s.is_finite() || !req.max_directed_target_ttl_s.is_finite()
                        || cmd.directed_target_ttl_s <= 0.0 || req.max_directed_target_ttl_s <= 0.0
                        || cmd.directed_target_ttl_s > req.max_directed_target_ttl_s
                    { return self.reject(cmd, "directed_target_invalid"); }
                }
                let (reason, cancel_reason) = if is_set {
                    ("directed_exploration_target_set", "directed_exploration_retarget")
                } else {
                    ("directed_exploration_target_cleared", "directed_exploration_target_cleared")
                };
                self.finish(cmd, true, reason, ControlOutcome {
                    set_directed_target: is_set, clear_directed_target: !is_set,
                    clear_queue: true, request_cancel: req.goal_pending, cancel_reason: cancel_reason.into(), ..Default::default()
                })
            }
            _ => self.reject(cmd, "unknown_exploration_command"),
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
        Self { boot_id, capacity: capacity.max(1), next_seq: 1, pending: VecDeque::new(), stats: OutboxStats::default() }
    }

    pub fn boot_id(&self) -> &str { &self.boot_id }
    pub fn stats(&self) -> &OutboxStats { &self.stats }

    pub fn can_record(&self, count: usize) -> bool {
        self.pending.len() <= self.capacity && count <= self.capacity - self.pending.len()
    }

    pub fn can_record_motion_stop(&self, count: usize) -> bool {
        count <= self.capacity.saturating_add(MOTION_STOP_RESERVE).saturating_sub(self.pending.len())
    }

    pub fn push(&mut self, mut ev: msg::ExplorationRunEvent, motion_stop: bool) -> bool {
        if !ev.timestamp_s.is_finite() || ev.timestamp_s <= 0.0 || ev.frame_id != "map"
            || !valid_run_id(&ev.exploration_run_id) || ev.start_request_id.is_empty()
            || ev.command_request_id.is_empty() || ev.product_session_id.is_empty()
            || ev.reason.is_empty() || self.next_seq == 0
        {
            self.stats.rejected_invalid += 1;
            return false;
        }
        let ok_cap = if motion_stop { self.can_record_motion_stop(1) } else { self.can_record(1) };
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
            let Some(front) = self.pending.front() else { break };
            if !send(front) { self.stats.delivery_failures += 1; break; }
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

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum PendingTerminal { #[default] None, Paused, Cancelled, Failed }

impl PendingTerminal {
    fn states(self) -> Option<(i32, i32)> {
        use enums::ExplorationRunState as S;
        match self {
            Self::Paused => Some((S::PAUSED, S::PAUSING)),
            Self::Cancelled => Some((S::CANCELLED, S::CANCELLING)),
            Self::Failed => Some((S::FAILED, S::CANCELLING)),
            Self::None => None,
        }
    }
}

#[derive(Default)]
pub struct RunLifecycle {
    binding: RunBinding,
    active: bool,
    state: i32,
    pending_terminal: PendingTerminal,
    pending_cmd_req_id: String,
    pending_reason: String,
    stop_failure_recorded: bool,
}

impl RunLifecycle {
    pub fn active(&self) -> bool { self.active }
    pub fn stop_confirmation_pending(&self) -> bool { self.active && self.pending_terminal != PendingTerminal::None }

    fn make_event(
        &self, kind: i32, state: i32, cmd_req_id: &str, timestamp_s: f64,
        reason: &str, stop_confirmed: bool, stop_reason: &str,
    ) -> msg::ExplorationRunEvent {
        msg::ExplorationRunEvent {
            timestamp_s, frame_id: "map".into(), boot_id: String::new(), event_sequence: 0, kind,
            exploration_run_id: self.binding.exploration_run_id.clone(),
            start_request_id: self.binding.start_request_id.clone(),
            command_request_id: cmd_req_id.to_owned(),
            product_session_id: self.binding.product_session_id.clone(),
            state, route: self.binding.route.clone(), map_id: self.binding.map_id.clone(),
            map_content_epoch: self.binding.map_content_epoch, reason: reason.to_owned(),
            motion_stop_confirmed: stop_confirmed, motion_stop_reason: stop_reason.to_owned(),
        }
    }

    fn commit_transition(
        &mut self, outbox: &mut RunEventOutbox, state: i32, cmd_req_id: &str, now_s: f64,
        reason: &str, stop_confirmed: bool, stop_reason: &str, motion_stop: bool,
    ) -> bool {
        let ev = self.make_event(enums::ExplorationRunEventKind::STATE_CHANGED, state, cmd_req_id, now_s, reason, stop_confirmed, stop_reason);
        if !outbox.push(ev, motion_stop) { return false; }
        self.state = state;
        self.pending_terminal = PendingTerminal::None;
        self.pending_cmd_req_id.clear();
        self.pending_reason.clear();
        self.stop_failure_recorded = false;
        if is_terminal_run_state(state) { self.active = false; }
        true
    }

    fn begin_pending_stop(
        &mut self, outbox: &mut RunEventOutbox, terminal: PendingTerminal, cmd_req_id: &str,
        now_s: f64, reason: &str, motion_pending: bool,
    ) -> bool {
        let Some((immediate, transit)) = terminal.states() else { return false };
        if !motion_pending {
            return self.commit_transition(outbox, immediate, cmd_req_id, now_s, reason, true, "no_pending_motion", true);
        }
        let ev = self.make_event(enums::ExplorationRunEventKind::STATE_CHANGED, transit, cmd_req_id, now_s, reason, false, "");
        if !outbox.push(ev, true) { return false; }
        self.state = transit;
        self.pending_terminal = terminal;
        self.pending_cmd_req_id = cmd_req_id.to_owned();
        self.pending_reason = reason.to_owned();
        self.stop_failure_recorded = false;
        true
    }

    pub fn start(&mut self, outbox: &mut RunEventOutbox, binding: RunBinding, now_s: f64, reason: &str) -> bool {
        let Some(route) = Route::parse(&binding.route) else { return false };
        if self.active || !valid_run_id(&binding.exploration_run_id) || binding.start_request_id.is_empty()
            || binding.product_session_id.is_empty()
            || !canonical_route_map_id(route, &binding.map_id, binding.map_content_epoch)
            || !outbox.can_record(2)
        { return false; }
        self.binding = binding;
        let req = self.binding.start_request_id.clone();
        let e1 = self.make_event(enums::ExplorationRunEventKind::ADMITTED, enums::ExplorationRunState::ADMITTED, &req, now_s, reason, false, "");
        if !outbox.push(e1, false)
            || !self.commit_transition(outbox, enums::ExplorationRunState::RUNNING, &req, now_s, "exploration_running", false, "", false)
        { return false; }
        self.active = true;
        true
    }

    pub fn pause(&mut self, outbox: &mut RunEventOutbox, cmd_req_id: &str, now_s: f64, reason: &str, motion_pending: bool) -> bool {
        if !self.active || self.state != enums::ExplorationRunState::RUNNING || cmd_req_id.is_empty() { return false; }
        self.begin_pending_stop(outbox, PendingTerminal::Paused, cmd_req_id, now_s, reason, motion_pending)
    }

    pub fn resume(&mut self, outbox: &mut RunEventOutbox, cmd_req_id: &str, now_s: f64, reason: &str) -> bool {
        if !self.active || self.state != enums::ExplorationRunState::PAUSED || self.stop_confirmation_pending() || cmd_req_id.is_empty() {
            return false;
        }
        self.commit_transition(outbox, enums::ExplorationRunState::RUNNING, cmd_req_id, now_s, reason, false, "", false)
    }

    pub fn cancel(&mut self, outbox: &mut RunEventOutbox, cmd_req_id: &str, now_s: f64, reason: &str, motion_pending: bool) -> bool {
        if !self.active || cmd_req_id.is_empty() { return false; }
        if self.stop_confirmation_pending() {
            self.pending_terminal = PendingTerminal::Cancelled;
            self.pending_cmd_req_id = cmd_req_id.to_owned();
            self.pending_reason = reason.to_owned();
            return true;
        }
        self.begin_pending_stop(outbox, PendingTerminal::Cancelled, cmd_req_id, now_s, reason, motion_pending)
    }

    pub fn complete(&mut self, outbox: &mut RunEventOutbox, now_s: f64, reason: &str) -> bool {
        if !self.active || self.state != enums::ExplorationRunState::RUNNING || self.stop_confirmation_pending() {
            return false;
        }
        let req = self.binding.start_request_id.clone();
        self.commit_transition(outbox, enums::ExplorationRunState::COMPLETED, &req, now_s, reason, true, "no_pending_motion", false)
    }

    pub fn fail(&mut self, outbox: &mut RunEventOutbox, now_s: f64, reason: &str, motion_pending: bool) -> bool {
        if !self.active { return false; }
        let req = self.binding.start_request_id.clone();
        self.begin_pending_stop(outbox, PendingTerminal::Failed, &req, now_s, reason, motion_pending)
    }

    pub fn confirm_motion_stop(&mut self, outbox: &mut RunEventOutbox, now_s: f64, stop_reason: &str) -> bool {
        if !self.active || stop_reason.is_empty() { return false; }
        let Some((target, _)) = self.pending_terminal.states() else { return false };
        let (cmd_req, reason) = (self.pending_cmd_req_id.clone(), self.pending_reason.clone());
        self.commit_transition(outbox, target, &cmd_req, now_s, &reason, true, stop_reason, true)
    }

    pub fn record_stop_failure(&mut self, outbox: &mut RunEventOutbox, now_s: f64, reason: &str) -> bool {
        if !self.active || self.pending_terminal == PendingTerminal::None || reason.is_empty() { return false; }
        if self.stop_failure_recorded { return true; }
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STOP_CONFIRMATION_FAILED, self.state,
            &self.pending_cmd_req_id, now_s, reason, false, reason,
        );
        if !outbox.push(ev, true) { return false; }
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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GoalCommandDeadline { StartAck, CancelTerminal }

#[derive(Clone, Debug, Default)]
pub struct ActiveGoalLane {
    pub task_id: String,
    pub start_req_id: String,
    pub target: LtExplorePose2D,
    pub map: ExploreMapIdentity,
    pub accepted_s: f64,
    pub cancel_req_id: String,
    cancel_reason: String,
    last_start_write_s: Option<f64>,
    last_cancel_write_s: Option<f64>,
    phase_started_s: f64,
    pending_deadline: Option<GoalCommandDeadline>,
    start_written: bool,
    pub start_acked: bool,
    pub cancel_acked: bool,
    deadline_expired: bool,
}

impl ActiveGoalLane {
    pub fn matches_goal_status(&self, gs: &msg::NavigationGoalStatus) -> bool {
        gs.task_id == self.task_id
            && (gs.request_id == self.start_req_id
                || (!self.cancel_req_id.is_empty() && gs.request_id == self.cancel_req_id))
    }
}

pub struct GoalCommandLane {
    retry_s: f64,
    timeout_s: f64,
    active: Option<ActiveGoalLane>,
}

impl GoalCommandLane {
    pub fn new(retry_s: f64, timeout_s: f64) -> Self {
        Self { retry_s: retry_s.max(0.05), timeout_s: timeout_s.max(0.1), active: None }
    }

    pub fn active(&self) -> Option<&ActiveGoalLane> { self.active.as_ref() }
    pub fn active_mut(&mut self) -> Option<&mut ActiveGoalLane> { self.active.as_mut() }
    pub fn finish_goal(&mut self) { self.active = None; }

    pub fn begin_goal(
        &mut self, task_id: String, start_req_id: String, target: LtExplorePose2D,
        map: ExploreMapIdentity, accepted_s: f64, now_s: f64,
    ) {
        self.active = Some(ActiveGoalLane {
            task_id, start_req_id, target, map, accepted_s, phase_started_s: now_s, ..Default::default()
        });
    }

    pub fn request_cancel(&mut self, reason: &str, now_s: f64) -> bool {
        let Some(g) = self.active.as_mut() else { return false };
        if !g.cancel_req_id.is_empty() { return true; }
        if !g.start_written { self.active = None; return false; }
        g.cancel_req_id = format!("{}-cancel", g.start_req_id);
        g.cancel_reason = if reason.is_empty() { "cancel".into() } else { reason.to_owned() };
        g.phase_started_s = now_s;
        g.pending_deadline = None;
        g.deadline_expired = false;
        true
    }

    pub fn advance(&mut self, now_s: f64, transport_ready: bool, acks: &[msg::NavigationCommandAck]) -> Vec<GoalCommandWrite> {
        let mut writes = Vec::new();
        let Some(g) = self.active.as_mut() else { return writes };
        for ack in acks.iter().filter(|a| a.task_id == g.task_id) {
            if ack.kind == enums::NavigationCommandKind::GOAL && ack.request_id == g.start_req_id {
                g.start_acked = true;
            } else if ack.kind == enums::NavigationCommandKind::TASK_CANCEL && ack.request_id == g.cancel_req_id {
                g.cancel_acked = ack.accepted;
            }
        }
        let cancelling = !g.cancel_req_id.is_empty();
        if !g.deadline_expired && now_s - g.phase_started_s >= self.timeout_s && (cancelling || !g.start_acked) {
            g.deadline_expired = true;
            g.pending_deadline = Some(if cancelling { GoalCommandDeadline::CancelTerminal } else { GoalCommandDeadline::StartAck });
        }
        if g.deadline_expired || !transport_ready { return writes; }
        let (acked, last_write, kind, req_id, target, reason) = if !cancelling {
            (g.start_acked, &mut g.last_start_write_s, enums::NavigationCommandKind::GOAL, g.start_req_id.clone(), g.target, String::new())
        } else {
            (g.cancel_acked, &mut g.last_cancel_write_s, enums::NavigationCommandKind::TASK_CANCEL, g.cancel_req_id.clone(), LtExplorePose2D::default(), g.cancel_reason.clone())
        };
        if !acked && last_write.is_none_or(|t| now_s - t >= self.retry_s) {
            writes.push(GoalCommandWrite { task_id: g.task_id.clone(), request_id: req_id, kind, target, reason });
            *last_write = Some(now_s);
        }
        writes
    }

    pub fn take_deadline(&mut self) -> Option<GoalCommandDeadline> {
        self.active.as_mut().and_then(|g| g.pending_deadline.take())
    }

    pub fn record_write_result(&mut self, request_id: &str, ok: bool) {
        let Some(g) = self.active.as_mut() else { return };
        if request_id == g.start_req_id {
            if ok { g.start_written = true; } else { g.last_start_write_s = None; }
        } else if !g.cancel_req_id.is_empty() && request_id == g.cancel_req_id && !ok {
            g.last_cancel_write_s = None;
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
    #[allow(clippy::too_many_arguments)]
    pub fn matches(
        &self, req_id: &str, frame_id: &str, session_id: &str,
        reset_epoch: u64, generation: u64, live: bool, expected_exec_gen: u64,
    ) -> bool {
        !self.request_id.is_empty() && frame_id == "map" && live
            && self.request_id == req_id && self.session_id == session_id
            && self.reset_epoch == reset_epoch && generation >= self.minimum_generation
            && (expected_exec_gen == 0 || generation == expected_exec_gen)
    }

    pub fn matches_execute_ack(&self, ack: &msg::ExplorationSegmentAck) -> bool {
        ack.kind == SEGMENT_CMD_EXECUTE && ack.request_id == self.request_id
            && ack.header.frame_id == "map" && ack.session_id == self.session_id
            && ack.reset_epoch == self.reset_epoch
            && (ack.generation == 0 || ack.generation >= self.minimum_generation)
    }

    pub fn matches_ack(&self, ack: &msg::ExplorationSegmentAck, exec_gen: u64) -> bool {
        self.matches(&ack.request_id, &ack.header.frame_id, &ack.session_id, ack.reset_epoch, ack.generation, ack.live, exec_gen)
    }

    pub fn matches_status(&self, st: &msg::ExplorationSegmentStatus, exec_gen: u64) -> bool {
        self.matches(&st.request_id, &st.header.frame_id, &st.session_id, st.reset_epoch, st.generation, st.live, exec_gen)
    }
}

#[derive(Clone, Debug)]
pub struct SegmentReplanBarrier {
    pub map: ExploreMapIdentity,
    pub terminal_generation: u64,
}

impl SegmentReplanBarrier {
    pub fn satisfied(&self, snap: &ExploreMapIdentity) -> bool {
        snap.valid() && snap.live && same_map_epoch(&self.map, snap) && snap.generation > self.terminal_generation
    }
}
