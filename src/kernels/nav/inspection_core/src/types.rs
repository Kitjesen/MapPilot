use std::collections::HashSet;

pub const MAX_POINTS_PER_ROUTE: usize = 256;
pub const MAX_POSITION_TOLERANCE_M: f64 = 5.0;
pub const MAX_YAW_TOLERANCE_RAD: f64 = std::f64::consts::PI;
pub const MAX_DWELL_S: f64 = 3600.0;
pub const MAX_DEFAULT_SPEED_MPS: f64 = 5.0;

pub fn normalize_loop_mode(value: &[u8]) -> Option<&'static [u8]> {
    if value.is_empty() || value.eq_ignore_ascii_case(b"once") {
        Some(b"once")
    } else if value.eq_ignore_ascii_case(b"loop")
        || value.eq_ignore_ascii_case(b"repeat")
        || value.eq_ignore_ascii_case(b"patrol")
    {
        Some(b"loop")
    } else if value.eq_ignore_ascii_case(b"ping_pong")
        || value.eq_ignore_ascii_case(b"pingpong")
        || value.eq_ignore_ascii_case(b"shuttle")
        || value.eq_ignore_ascii_case(b"round_trip")
    {
        Some(b"ping_pong")
    } else if value.eq_ignore_ascii_case(b"return_home")
        || value.eq_ignore_ascii_case(b"return")
        || value.eq_ignore_ascii_case(b"home")
    {
        Some(b"return_home")
    } else {
        None
    }
}

#[repr(i32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandKind {
    Start = 1,
    Pause = 2,
    Resume = 3,
    Cancel = 4,
}

impl CommandKind {
    pub fn from_i32(value: i32) -> Option<Self> {
        match value {
            1 => Some(Self::Start),
            2 => Some(Self::Pause),
            3 => Some(Self::Resume),
            4 => Some(Self::Cancel),
            _ => None,
        }
    }

    pub fn name_from_i32(value: i32) -> &'static str {
        match Self::from_i32(value) {
            Some(Self::Start) => "start",
            Some(Self::Pause) => "pause",
            Some(Self::Resume) => "resume",
            Some(Self::Cancel) => "cancel",
            None => "unknown",
        }
    }
}

pub fn is_known_command_kind(value: i32) -> bool {
    CommandKind::from_i32(value).is_some()
}

#[repr(i32)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FailurePolicy {
    #[default]
    Stop = 0,
    Retry = 1,
    Skip = 2,
}

impl FailurePolicy {
    pub fn from_i32(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Stop),
            1 => Some(Self::Retry),
            2 => Some(Self::Skip),
            _ => None,
        }
    }

    pub fn parse_name(value: &[u8]) -> Self {
        match value {
            b"retry" => Self::Retry,
            b"skip" => Self::Skip,
            _ => Self::Stop,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Stop => "stop",
            Self::Retry => "retry",
            Self::Skip => "skip",
        }
    }

    pub fn name_from_i32(value: i32) -> &'static str {
        match Self::from_i32(value) {
            Some(p) => p.name(),
            None => "unknown",
        }
    }
}

#[repr(i32)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RunState {
    #[default]
    Idle = 0,
    Validating = 1,
    Planning = 2,
    Navigating = 3,
    Dwelling = 4,
    Paused = 5,
    Recovering = 6,
    Succeeded = 7,
    Failed = 8,
    Cancelled = 9,
    Settling = 10,
    ActionPending = 11,
    Pausing = 12,
    Cancelling = 13,
    WaitingNextLoop = 14,
}

impl RunState {
    pub fn from_i32(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Idle),
            1 => Some(Self::Validating),
            2 => Some(Self::Planning),
            3 => Some(Self::Navigating),
            4 => Some(Self::Dwelling),
            5 => Some(Self::Paused),
            6 => Some(Self::Recovering),
            7 => Some(Self::Succeeded),
            8 => Some(Self::Failed),
            9 => Some(Self::Cancelled),
            10 => Some(Self::Settling),
            11 => Some(Self::ActionPending),
            12 => Some(Self::Pausing),
            13 => Some(Self::Cancelling),
            14 => Some(Self::WaitingNextLoop),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Validating => "validating",
            Self::Planning => "planning",
            Self::Navigating => "navigating",
            Self::Dwelling => "dwelling",
            Self::Paused => "paused",
            Self::Recovering => "recovering",
            Self::Succeeded => "succeeded",
            Self::Failed => "failed",
            Self::Cancelled => "cancelled",
            Self::Settling => "settling",
            Self::ActionPending => "action_pending",
            Self::Pausing => "pausing",
            Self::Cancelling => "cancelling",
            Self::WaitingNextLoop => "waiting_next_loop",
        }
    }

    pub fn name_from_i32(value: i32) -> &'static str {
        match Self::from_i32(value) {
            Some(s) => s.name(),
            None => "unknown",
        }
    }

    pub fn is_active(self) -> bool {
        matches!(
            self,
            Self::Validating
                | Self::Planning
                | Self::Navigating
                | Self::Dwelling
                | Self::Paused
                | Self::Recovering
                | Self::Settling
                | Self::ActionPending
                | Self::Pausing
                | Self::Cancelling
                | Self::WaitingNextLoop
        )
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

#[repr(i32)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TaskEventKind {
    #[default]
    TaskAccepted = 1,
    StateChanged = 2,
    Milestone = 3,
    StopConfirmationFailed = 4,
    EvidenceRecorded = 5,
}

impl TaskEventKind {
    pub fn from_i32(value: i32) -> Option<Self> {
        match value {
            1 => Some(Self::TaskAccepted),
            2 => Some(Self::StateChanged),
            3 => Some(Self::Milestone),
            4 => Some(Self::StopConfirmationFailed),
            5 => Some(Self::EvidenceRecorded),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::TaskAccepted => "task_accepted",
            Self::StateChanged => "state_changed",
            Self::Milestone => "milestone",
            Self::StopConfirmationFailed => "stop_confirmation_failed",
            Self::EvidenceRecorded => "evidence_recorded",
        }
    }

    pub fn name_from_i32(value: i32) -> &'static str {
        match Self::from_i32(value) {
            Some(k) => k.name(),
            None => "unknown",
        }
    }
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutboxRecordResult {
    Accepted = 0,
    Invalid = 1,
    OutOfOrder = 2,
    Backpressure = 3,
}

impl OutboxRecordResult {
    pub fn name_from_u8(value: u8) -> &'static str {
        match value {
            0 => "accepted",
            1 => "invalid",
            2 => "out_of_order",
            3 => "backpressure",
            _ => "unknown",
        }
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

#[derive(Clone, Debug, PartialEq)]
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

impl Default for RunStatus {
    fn default() -> Self {
        Self {
            state: RunState::Idle as i32,
            task_id: Vec::new(),
            request_id: Vec::new(),
            map_id: Vec::new(),
            map_content_epoch: 0,
            route_id: Vec::new(),
            route_revision: 0,
            point_index: 0,
            point_count: 0,
            loop_index: 0,
            retry_count: 0,
            action: Vec::new(),
            action_request_id: Vec::new(),
            evidence_id: Vec::new(),
            phase_started_at_s: 0.0,
            stable_since_s: 0.0,
            deadline_s: 0.0,
            reason: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct TaskEvent {
    pub sequence: u64,
    pub timestamp_s: f64,
    pub kind: i32,
    pub request_id: Vec<u8>,
    pub status: RunStatus,
}

impl Default for TaskEvent {
    fn default() -> Self {
        Self {
            sequence: 0,
            timestamp_s: 0.0,
            kind: TaskEventKind::TaskAccepted as i32,
            request_id: Vec::new(),
            status: RunStatus::default(),
        }
    }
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

fn contains_double_dot(bytes: &[u8]) -> bool {
    bytes.windows(2).any(|w| w == b"..")
}

pub fn safe_id(value: &[u8]) -> bool {
    if value.is_empty() || value.len() > 128 {
        return false;
    }
    if value[0] == b'.' || value[0] == b'-' || contains_double_dot(value) {
        return false;
    }
    value
        .iter()
        .all(|&b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.'))
}

pub fn safe_task_id(value: &[u8]) -> bool {
    if value.is_empty() || value.len() > 128 {
        return false;
    }
    if value[0] == b'.' || value[0] == b'-' || contains_double_dot(value) {
        return false;
    }
    value
        .iter()
        .all(|&b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b':'))
}

pub fn safe_action_token(value: &[u8]) -> bool {
    if value.is_empty() {
        return true;
    }
    if value.len() > 128 || value[0] == b'.' || value[0] == b'-' || contains_double_dot(value) {
        return false;
    }
    value
        .iter()
        .all(|&b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b':'))
}

pub fn safe_text(value: &[u8], max_size: usize) -> bool {
    value.len() <= max_size && !value.contains(&0u8)
}

pub fn safe_field(value: &[u8]) -> bool {
    !value
        .iter()
        .any(|&b| matches!(b, b'\t' | b'\r' | b'\n' | 0u8))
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
    if !route.loop_interval_s.is_finite() || route.loop_interval_s < 0.0 {
        return fail("invalid_loop_interval", 0);
    }
    if !route.default_speed_mps.is_finite()
        || route.default_speed_mps < 0.0
        || route.default_speed_mps > MAX_DEFAULT_SPEED_MPS
    {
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
        if !point.x_m.is_finite()
            || !point.y_m.is_finite()
            || !point.z_m.is_finite()
            || !point.yaw_rad.is_finite()
        {
            return fail("point_pose_not_finite", enabled);
        }
        if !point.position_tolerance_m.is_finite()
            || point.position_tolerance_m <= 0.0
            || point.position_tolerance_m > MAX_POSITION_TOLERANCE_M
        {
            return fail("invalid_position_tolerance", enabled);
        }
        if !point.yaw_tolerance_rad.is_finite()
            || point.yaw_tolerance_rad <= 0.0
            || point.yaw_tolerance_rad > MAX_YAW_TOLERANCE_RAD
        {
            return fail("invalid_yaw_tolerance", enabled);
        }
        if !point.dwell_s.is_finite() || point.dwell_s < 0.0 || point.dwell_s > MAX_DWELL_S {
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
    if !event.timestamp_s.is_finite() || event.timestamp_s < 0.0 {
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
    if !status.phase_started_at_s.is_finite()
        || status.phase_started_at_s < 0.0
        || !status.stable_since_s.is_finite()
        || status.stable_since_s < 0.0
        || !status.deadline_s.is_finite()
        || status.deadline_s < 0.0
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
