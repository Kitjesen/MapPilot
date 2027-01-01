use std::collections::HashSet;

pub const MAX_POINTS_PER_ROUTE: usize = 256;
pub const MAX_POSITION_TOLERANCE_M: f64 = 5.0;
pub const MAX_YAW_TOLERANCE_RAD: f64 = std::f64::consts::PI;
pub const MAX_DWELL_S: f64 = 3600.0;
pub const MAX_DEFAULT_SPEED_MPS: f64 = 5.0;

pub fn normalize_loop_mode(value: &[u8]) -> Option<&'static [u8]> {
    const GROUPS: &[(&[u8], &[&[u8]])] = &[
        (b"once", &[b"", b"once"]),
        (b"loop", &[b"loop", b"repeat", b"patrol"]),
        (b"ping_pong", &[b"ping_pong", b"pingpong", b"shuttle", b"round_trip"]),
        (b"return_home", &[b"return_home", b"return", b"home"]),
    ];
    GROUPS
        .iter()
        .find(|(_, aliases)| aliases.iter().any(|a| value.eq_ignore_ascii_case(a)))
        .map(|(canonical, _)| *canonical)
}

macro_rules! c_enum {
    (
        $(#[$meta:meta])*
        $vis:vis enum $name:ident : $repr:ty, $from_fn:ident, $name_from_fn:ident {
            $( $(#[$vmeta:meta])* $var:ident = $val:literal => $label:literal ),+ $(,)?
        }
    ) => {
        #[repr($repr)]
        $(#[$meta])*
        $vis enum $name {
            $( $(#[$vmeta])* $var = $val ),+
        }

        impl $name {
            pub fn $from_fn(value: $repr) -> Option<Self> {
                match value {
                    $( $val => Some(Self::$var), )+
                    _ => None,
                }
            }

            pub fn name(self) -> &'static str {
                match self {
                    $( Self::$var => $label, )+
                }
            }

            pub fn $name_from_fn(value: $repr) -> &'static str {
                Self::$from_fn(value).map_or("unknown", Self::name)
            }
        }
    };
}

c_enum! {
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum CommandKind : i32, from_i32, name_from_i32 {
        Start = 1 => "start",
        Pause = 2 => "pause",
        Resume = 3 => "resume",
        Cancel = 4 => "cancel",
    }
}

pub fn is_known_command_kind(value: i32) -> bool {
    CommandKind::from_i32(value).is_some()
}

c_enum! {
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub enum FailurePolicy : i32, from_i32, name_from_i32 {
        #[default]
        Stop = 0 => "stop",
        Retry = 1 => "retry",
        Skip = 2 => "skip",
    }
}

impl FailurePolicy {
    pub fn parse_name(value: &[u8]) -> Self {
        match value {
            b"retry" => Self::Retry,
            b"skip" => Self::Skip,
            _ => Self::Stop,
        }
    }
}

c_enum! {
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub enum RunState : i32, from_i32, name_from_i32 {
        #[default]
        Idle = 0 => "idle",
        Validating = 1 => "validating",
        Planning = 2 => "planning",
        Navigating = 3 => "navigating",
        Dwelling = 4 => "dwelling",
        Paused = 5 => "paused",
        Recovering = 6 => "recovering",
        Succeeded = 7 => "succeeded",
        Failed = 8 => "failed",
        Cancelled = 9 => "cancelled",
        Settling = 10 => "settling",
        ActionPending = 11 => "action_pending",
        Pausing = 12 => "pausing",
        Cancelling = 13 => "cancelling",
        WaitingNextLoop = 14 => "waiting_next_loop",
    }
}

impl RunState {
    pub fn is_active(self) -> bool {
        self != Self::Idle && !self.is_terminal()
    }

    pub fn is_terminal(self) -> bool {
        matches!(self, Self::Succeeded | Self::Failed | Self::Cancelled)
    }
}

pub fn is_active_run_state(value: i32) -> bool {
    RunState::from_i32(value).is_some_and(RunState::is_active)
}

pub fn is_terminal_run_state(value: i32) -> bool {
    RunState::from_i32(value).is_some_and(RunState::is_terminal)
}

c_enum! {
    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
    pub enum TaskEventKind : i32, from_i32, name_from_i32 {
        #[default]
        TaskAccepted = 1 => "task_accepted",
        StateChanged = 2 => "state_changed",
        Milestone = 3 => "milestone",
        StopConfirmationFailed = 4 => "stop_confirmation_failed",
        EvidenceRecorded = 5 => "evidence_recorded",
    }
}

c_enum! {
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum OutboxRecordResult : u8, from_u8, name_from_u8 {
        Accepted = 0 => "accepted",
        Invalid = 1 => "invalid",
        OutOfOrder = 2 => "out_of_order",
        Backpressure = 3 => "backpressure",
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Point {
    pub id: Vec<u8>,
    pub frame_id: Vec<u8>,
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub yaw_rad: f64,
    pub has_yaw: bool,
    pub position_tolerance_m: f64,
    pub yaw_tolerance_rad: f64,
    pub dwell_s: f64,
    pub action: Vec<u8>,
    pub enabled: bool,
    pub pass_through: bool,
}

impl Default for Point {
    fn default() -> Self {
        Self {
            id: Vec::new(),
            frame_id: b"map".to_vec(),
            x_m: 0.0,
            y_m: 0.0,
            z_m: 0.0,
            yaw_rad: 0.0,
            has_yaw: false,
            position_tolerance_m: 0.35,
            yaw_tolerance_rad: 0.35,
            dwell_s: 0.0,
            action: Vec::new(),
            enabled: true,
            pass_through: false,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Route {
    pub id: Vec<u8>,
    pub name: Vec<u8>,
    pub map_id: Vec<u8>,
    pub map_content_epoch: i64,
    pub revision: u64,
    pub loop_mode: Vec<u8>,
    pub loop_count: u32,
    pub loop_interval_s: f64,
    pub default_speed_mps: f64,
    pub failure_policy: i32,
    pub max_retries: u32,
    pub points: Vec<Point>,
}

impl Default for Route {
    fn default() -> Self {
        Self {
            id: Vec::new(),
            name: Vec::new(),
            map_id: Vec::new(),
            map_content_epoch: 0,
            revision: 1,
            loop_mode: b"once".to_vec(),
            loop_count: 1,
            loop_interval_s: 0.0,
            default_speed_mps: 0.0,
            failure_policy: FailurePolicy::Stop as i32,
            max_retries: 0,
            points: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ValidationResult {
    pub ok: bool,
    pub reason: &'static str,
    pub enabled_points: usize,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ArrivalSample {
    pub sample_time_s: f64,
    pub linear_speed_mps: f64,
    pub angular_speed_radps: f64,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ActionRequest {
    pub request_id: Vec<u8>,
    pub task_id: Vec<u8>,
    pub route_id: Vec<u8>,
    pub route_revision: u64,
    pub point_index: usize,
    pub action: Vec<u8>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct RunStatus {
    pub state: i32,
    pub task_id: Vec<u8>,
    pub request_id: Vec<u8>,
    pub map_id: Vec<u8>,
    pub map_content_epoch: i64,
    pub route_id: Vec<u8>,
    pub route_revision: u64,
    pub point_index: usize,
    pub point_count: usize,
    pub loop_index: u32,
    pub retry_count: u32,
    pub action: Vec<u8>,
    pub action_request_id: Vec<u8>,
    pub evidence_id: Vec<u8>,
    pub phase_started_at_s: f64,
    pub stable_since_s: f64,
    pub deadline_s: f64,
    pub reason: Vec<u8>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct TaskEvent {
    pub sequence: u64,
    pub timestamp_s: f64,
    pub kind: i32,
    pub request_id: Vec<u8>,
    pub status: RunStatus,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TaskEventValidationResult {
    pub ok: bool,
    pub reason: &'static str,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct RestartTaskEventResult {
    pub ok: bool,
    pub replayed_terminal: bool,
    pub synthesized_transition: bool,
    pub event: TaskEvent,
    pub reason: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TaskEventEnvelope {
    pub boot_id: Vec<u8>,
    pub sequence: u64,
    pub event: TaskEvent,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OutboxDiagnostics {
    pub accepted: u64,
    pub rejected_invalid: u64,
    pub rejected_out_of_order: u64,
    pub rejected_backpressure: u64,
    pub delivered: u64,
    pub delivery_failures: u64,
    pub pending: usize,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RouteSummary {
    pub id: Vec<u8>,
    pub name: Vec<u8>,
    pub map_id: Vec<u8>,
    pub map_content_epoch: i64,
    pub revision: u64,
    pub point_count: usize,
}

fn valid_token(value: &[u8], allow_colon: bool) -> bool {
    !value.is_empty()
        && value.len() <= 128
        && !matches!(value[0], b'.' | b'-')
        && !value.windows(2).any(|w| w == b"..")
        && value.iter().all(|&b| {
            b.is_ascii_alphanumeric()
                || matches!(b, b'-' | b'_' | b'.')
                || (allow_colon && b == b':')
        })
}

pub fn safe_id(value: &[u8]) -> bool {
    valid_token(value, false)
}

pub fn safe_task_id(value: &[u8]) -> bool {
    valid_token(value, true)
}

pub fn safe_action_token(value: &[u8]) -> bool {
    value.is_empty() || valid_token(value, true)
}

pub fn safe_text(value: &[u8], max_size: usize) -> bool {
    value.len() <= max_size && !value.contains(&0u8)
}

pub fn safe_field(value: &[u8]) -> bool {
    !value
        .iter()
        .any(|&b| matches!(b, b'\t' | b'\r' | b'\n' | 0u8))
}

fn finite_non_neg(v: f64) -> bool {
    v.is_finite() && v >= 0.0
}

fn finite_in_pos(v: f64, max: f64) -> bool {
    v.is_finite() && v > 0.0 && v <= max
}

pub fn validate_route(route: &Route) -> ValidationResult {
    let fail = |reason: &'static str, enabled_points: usize| ValidationResult {
        ok: false,
        reason,
        enabled_points,
    };

    if !safe_id(&route.id) {
        return fail("invalid_route_id", 0);
    }
    if !safe_id(&route.map_id) {
        return fail("invalid_map_id", 0);
    }
    if route.revision == 0 {
        return fail("route_revision_zero", 0);
    }
    if route.points.is_empty() {
        return fail("route_has_no_points", 0);
    }
    if route.points.len() > MAX_POINTS_PER_ROUTE {
        return fail("route_point_limit_exceeded", 0);
    }
    if normalize_loop_mode(&route.loop_mode).is_none() {
        return fail("invalid_loop_mode", 0);
    }
    if !finite_non_neg(route.loop_interval_s) {
        return fail("invalid_loop_interval", 0);
    }
    if !finite_non_neg(route.default_speed_mps) || route.default_speed_mps > MAX_DEFAULT_SPEED_MPS {
        return fail("invalid_default_speed", 0);
    }

    let mut ids: HashSet<&[u8]> = HashSet::with_capacity(route.points.len());
    let mut enabled = 0usize;
    for point in &route.points {
        if !safe_id(&point.id) {
            return fail("invalid_point_id", enabled);
        }
        if !ids.insert(point.id.as_slice()) {
            return fail("duplicate_point_id", enabled);
        }
        if point.frame_id != b"map" {
            return fail("point_frame_must_be_map", enabled);
        }
        if ![point.x_m, point.y_m, point.z_m, point.yaw_rad]
            .iter()
            .all(|v| v.is_finite())
        {
            return fail("point_pose_not_finite", enabled);
        }
        if !finite_in_pos(point.position_tolerance_m, MAX_POSITION_TOLERANCE_M) {
            return fail("invalid_position_tolerance", enabled);
        }
        if !finite_in_pos(point.yaw_tolerance_rad, MAX_YAW_TOLERANCE_RAD) {
            return fail("invalid_yaw_tolerance", enabled);
        }
        if !finite_non_neg(point.dwell_s) || point.dwell_s > MAX_DWELL_S {
            return fail("invalid_dwell_time", enabled);
        }
        if !safe_action_token(&point.action) {
            return fail("invalid_point_action", enabled);
        }
        if point.enabled {
            enabled += 1;
        }
    }
    if enabled == 0 {
        return fail("route_has_no_enabled_points", 0);
    }
    ValidationResult {
        ok: true,
        reason: "ok",
        enabled_points: enabled,
    }
}

pub fn validate_task_event(event: &TaskEvent) -> TaskEventValidationResult {
    let fail = |reason: &'static str| TaskEventValidationResult { ok: false, reason };
    let status = &event.status;

    if event.sequence == 0 {
        return fail("event_sequence_zero");
    }
    if !finite_non_neg(event.timestamp_s) {
        return fail("event_timestamp_invalid");
    }
    let Some(kind) = TaskEventKind::from_i32(event.kind) else {
        return fail("event_kind_unknown");
    };
    if !is_active_run_state(status.state) && !is_terminal_run_state(status.state) {
        return fail("event_state_not_recoverable");
    }
    if !safe_task_id(&status.task_id) || status.task_id.len() > 96 {
        return fail("event_task_id_invalid");
    }
    if !safe_task_id(&status.request_id) || status.request_id.len() > 96 {
        return fail("event_command_request_id_invalid");
    }
    if !safe_task_id(&event.request_id) || event.request_id.len() > 128 {
        return fail("event_request_id_invalid");
    }
    if !safe_id(&status.map_id) {
        return fail("event_map_id_invalid");
    }
    if status.map_content_epoch < 0 {
        return fail("event_map_content_epoch_invalid");
    }
    if !safe_id(&status.route_id) {
        return fail("event_route_id_invalid");
    }
    if status.route_revision == 0 {
        return fail("event_route_revision_zero");
    }
    if status.point_index > MAX_POINTS_PER_ROUTE || status.point_count > MAX_POINTS_PER_ROUTE {
        return fail("event_point_index_invalid");
    }
    if !safe_action_token(&status.action) {
        return fail("event_action_invalid");
    }
    if !status.action_request_id.is_empty()
        && (!safe_task_id(&status.action_request_id) || status.action_request_id.len() > 128)
    {
        return fail("event_action_request_id_invalid");
    }
    if !status.evidence_id.is_empty() && !safe_id(&status.evidence_id) {
        return fail("event_evidence_id_invalid");
    }
    if ![status.phase_started_at_s, status.stable_since_s, status.deadline_s]
        .iter()
        .all(|&v| finite_non_neg(v))
    {
        return fail("event_status_time_invalid");
    }
    if !safe_text(&status.reason, 1024) {
        return fail("event_reason_invalid");
    }
    if kind == TaskEventKind::TaskAccepted && status.state != RunState::Validating as i32 {
        return fail("task_accepted_state_invalid");
    }
    if kind == TaskEventKind::StopConfirmationFailed
        && status.state != RunState::Pausing as i32
        && status.state != RunState::Cancelling as i32
    {
        return fail("stop_confirmation_state_invalid");
    }
    if kind == TaskEventKind::EvidenceRecorded && status.evidence_id.is_empty() {
        return fail("evidence_event_missing_evidence_id");
    }
    TaskEventValidationResult {
        ok: true,
        reason: "ok",
    }
}
