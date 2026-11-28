//! Offline inspection task timeline verification against recorded native facts.

use std::collections::HashSet;

// Mirrors `lingtu::message::InspectionTaskEventKind` and `InspectionTaskState`.
const KIND_TASK_ACCEPTED: i32 = 1;
const KIND_STATE_CHANGED: i32 = 2;
const KIND_MILESTONE: i32 = 3;
const KIND_EVIDENCE_RECORDED: i32 = 5;

const STATE_PLANNING: i32 = 2;
const STATE_PAUSED: i32 = 5;
const STATE_SUCCEEDED: i32 = 7;
const STATE_FAILED: i32 = 8;
const STATE_CANCELLED: i32 = 9;
const STATE_CANCELLING: i32 = 13;
const STATE_WAITING_NEXT_LOOP: i32 = 14;

const ZERO_VELOCITY_TOLERANCE: f64 = 1e-6;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct InspectionTaskEventFact {
    pub observed_time_ns: u64,
    pub boot_id: String,
    pub event_sequence: u64,
    pub kind: i32,
    pub task_id: String,
    pub request_id: String,
    pub map_id: String,
    pub map_content_epoch: i64,
    pub route_id: String,
    pub route_revision: u64,
    pub state: i32,
    pub point_index: u32,
    pub point_count: u32,
    pub loop_index: u32,
    pub retry_count: u32,
    pub action: String,
    pub action_request_id: String,
    pub evidence_id: String,
    pub reason: String,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct FinalOutputFact {
    pub observed_time_ns: u64,
    pub output_sequence: u64,
    pub linear_x: f64,
    pub linear_y: f64,
    pub linear_z: f64,
    pub angular_x: f64,
    pub angular_y: f64,
    pub angular_z: f64,
    pub producer_boot_id: String,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DriverControlFact {
    pub observed_time_ns: u64,
    pub zero_output: bool,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct InspectionTimelineReport {
    pub ok: bool,
    pub event_count: usize,
    pub terminal_state: i32,
    pub final_output_sequence: u64,
    pub errors: Vec<String>,
}

impl Default for InspectionTimelineReport {
    fn default() -> Self {
        Self {
            ok: false,
            event_count: 0,
            terminal_state: -1,
            final_output_sequence: 0,
            errors: Vec::new(),
        }
    }
}

impl InspectionTimelineReport {
    pub fn summary(&self) -> String {
        if self.ok {
            "inspection task timeline verified".to_string()
        } else {
            self.errors.join("; ")
        }
    }
}

fn is_terminal_state(state: i32) -> bool {
    matches!(state, STATE_SUCCEEDED | STATE_FAILED | STATE_CANCELLED)
}

fn same_identity(first: &InspectionTaskEventFact, event: &InspectionTaskEventFact) -> bool {
    event.task_id == first.task_id
        && event.map_id == first.map_id
        && event.map_content_epoch == first.map_content_epoch
        && event.route_id == first.route_id
        && event.route_revision == first.route_revision
}

fn is_checkpoint_restart(
    previous: &InspectionTaskEventFact,
    event: &InspectionTaskEventFact,
) -> bool {
    if is_terminal_state(previous.state)
        || event.kind != KIND_STATE_CHANGED
        || !same_identity(previous, event)
        || event.event_sequence != previous.event_sequence.wrapping_add(1)
    {
        return false;
    }
    if event.state == STATE_PAUSED {
        return event.reason == "restart_resume_required"
            || event.reason == "restart_loop_wait_resume_required";
    }
    if event.state == STATE_CANCELLED {
        return previous.state == STATE_CANCELLING && event.reason == "cancelled_after_restart";
    }
    event.state == STATE_SUCCEEDED
        && event.reason == "route_complete"
        && event.point_count == previous.point_count
        && event.point_index == event.point_count
        && event.loop_index == previous.loop_index
        && (previous.kind == KIND_EVIDENCE_RECORDED
            || (previous.kind == KIND_MILESTONE
                && (previous.reason == "point_completed"
                    || previous.reason.starts_with("point_skipped:"))))
}

fn same_terminal_fact(first: &InspectionTaskEventFact, event: &InspectionTaskEventFact) -> bool {
    is_terminal_state(first.state)
        && same_identity(first, event)
        && first.event_sequence == event.event_sequence
        && first.kind == event.kind
        && first.state == event.state
        && first.request_id == event.request_id
        && first.point_index == event.point_index
        && first.point_count == event.point_count
        && first.loop_index == event.loop_index
        && first.retry_count == event.retry_count
        && first.action == event.action
        && first.action_request_id == event.action_request_id
        && first.evidence_id == event.evidence_id
        && first.reason == event.reason
}

fn is_zero_output(output: &FinalOutputFact) -> bool {
    output.linear_x.is_finite()
        && output.linear_y.is_finite()
        && output.linear_z.is_finite()
        && output.angular_x.is_finite()
        && output.angular_y.is_finite()
        && output.angular_z.is_finite()
        && output.linear_x.abs() <= ZERO_VELOCITY_TOLERANCE
        && output.linear_y.abs() <= ZERO_VELOCITY_TOLERANCE
        && output.linear_z.abs() <= ZERO_VELOCITY_TOLERANCE
        && output.angular_x.abs() <= ZERO_VELOCITY_TOLERANCE
        && output.angular_y.abs() <= ZERO_VELOCITY_TOLERANCE
        && output.angular_z.abs() <= ZERO_VELOCITY_TOLERANCE
}

pub fn verify_inspection_task_timeline(
    task_id: &str,
    events: &[InspectionTaskEventFact],
    outputs: &[FinalOutputFact],
    driver_states: &[DriverControlFact],
) -> InspectionTimelineReport {
    let mut report = InspectionTimelineReport::default();
    if task_id.is_empty() {
        report
            .errors
            .push("inspection task_id is required".to_string());
        return report;
    }

    let task_events: Vec<&InspectionTaskEventFact> =
        events.iter().filter(|e| e.task_id == task_id).collect();
    report.event_count = task_events.len();
    let Some(&identity) = task_events.first() else {
        report.errors.push(format!(
            "no inspection task events were captured for task_id {task_id}"
        ));
        return report;
    };

    if identity.kind != KIND_TASK_ACCEPTED {
        report
            .errors
            .push("inspection timeline does not start with TASK_ACCEPTED".to_string());
    }
    if identity.boot_id.is_empty()
        || identity.request_id.is_empty()
        || identity.map_id.is_empty()
        || identity.route_id.is_empty()
        || identity.route_revision == 0
    {
        report
            .errors
            .push("inspection TASK_ACCEPTED is missing immutable task identity".to_string());
    }

    let mut terminal: Option<&InspectionTaskEventFact> = None;
    let mut previous: Option<&InspectionTaskEventFact> = None;
    let mut current_boot = String::new();
    let mut observed_boots: HashSet<String> = HashSet::new();
    let mut last_sequence: u64 = 0;
    let mut resume_required = false;
    let mut restart_request_id = String::new();
    let mut previous_time_ns: u64 = 0;

    for event in events {
        if event.task_id != task_id {
            if previous.is_some()
                && terminal.is_none()
                && event.boot_id == current_boot
                && event.event_sequence != 0
            {
                if event.event_sequence != last_sequence.wrapping_add(1) {
                    report.errors.push(format!(
                        "inspection event sequence is not contiguous for boot {current_boot}"
                    ));
                }
                last_sequence = event.event_sequence;
            }
            continue;
        }
        if event.boot_id.is_empty() || event.event_sequence == 0 {
            report
                .errors
                .push("inspection event has an invalid boot cursor".to_string());
        }
        if event.request_id.is_empty() {
            report
                .errors
                .push("inspection task event is missing request_id".to_string());
        }
        if !same_identity(identity, event) {
            report
                .errors
                .push("inspection task identity changed during the timeline".to_string());
        }
        if event.observed_time_ns < previous_time_ns {
            report
                .errors
                .push("inspection task event timestamps moved backwards".to_string());
        }
        previous_time_ns = event.observed_time_ns;

        let mut restarted = false;
        if let Some(prev) = previous {
            if event.boot_id != current_boot {
                if let Some(term) = terminal {
                    if same_terminal_fact(term, event) {
                        continue;
                    }
                }
                if !is_checkpoint_restart(prev, event) || observed_boots.contains(&event.boot_id) {
                    report.errors.push(
                        "inspection task crossed a native boot without checkpoint recovery"
                            .to_string(),
                    );
                }
                current_boot = event.boot_id.clone();
                observed_boots.insert(current_boot.clone());
                last_sequence = event.event_sequence;
                restarted = true;
                resume_required = event.state == STATE_PAUSED;
                restart_request_id = event.request_id.clone();
            } else {
                if event.event_sequence != last_sequence.wrapping_add(1) {
                    report.errors.push(format!(
                        "inspection event sequence is not contiguous for boot {current_boot}"
                    ));
                }
                last_sequence = event.event_sequence;
            }
        } else {
            current_boot = event.boot_id.clone();
            observed_boots.insert(current_boot.clone());
            last_sequence = event.event_sequence;
        }

        if resume_required && !restarted && event.state != STATE_PAUSED {
            let resumed = event.kind == KIND_STATE_CHANGED
                && event.request_id != restart_request_id
                && ((event.state == STATE_PLANNING
                    && event.reason == "resumed_replan_current_leg")
                    || (event.state == STATE_WAITING_NEXT_LOOP
                        && event.reason == "waiting_next_loop")
                    || event.state == STATE_CANCELLING);
            if !resumed {
                report.errors.push(
                    "restarted inspection advanced without an explicit resume or cancel"
                        .to_string(),
                );
            } else {
                resume_required = false;
            }
        }
        if terminal.is_some() {
            report
                .errors
                .push("inspection task emitted an event after its terminal fact".to_string());
        }
        if is_terminal_state(event.state) {
            if terminal.is_some() {
                report
                    .errors
                    .push("inspection task emitted more than one terminal fact".to_string());
            } else {
                terminal = Some(event);
                report.terminal_state = event.state;
            }
        }
        previous = Some(event);
    }

    let Some(term) = terminal else {
        report
            .errors
            .push("inspection task has no captured terminal fact".to_string());
        report.ok = false;
        return report;
    };

    let mut last_output: Option<&FinalOutputFact> = None;
    for output in outputs {
        if output.observed_time_ns >= identity.observed_time_ns
            && output.observed_time_ns <= term.observed_time_ns
        {
            let newer = match last_output {
                None => true,
                Some(cur) => {
                    output.observed_time_ns > cur.observed_time_ns
                        || (output.observed_time_ns == cur.observed_time_ns
                            && output.output_sequence > cur.output_sequence)
                }
            };
            if newer {
                last_output = Some(output);
            }
        }
    }

    match last_output {
        None => {
            report
                .errors
                .push("terminal task has no preceding final cmd_vel evidence".to_string());
        }
        Some(last) if !is_zero_output(last) => {
            report
                .errors
                .push("last final cmd_vel before terminal is not zero".to_string());
        }
        Some(last) if last.producer_boot_id.is_empty() || last.producer_boot_id != term.boot_id => {
            report
                .errors
                .push("final zero-output evidence belongs to a different native boot".to_string());
        }
        Some(last) => {
            let mut last_motion_ns = identity.observed_time_ns;
            for output in outputs {
                if output.observed_time_ns <= term.observed_time_ns && !is_zero_output(output) {
                    last_motion_ns = last_motion_ns.max(output.observed_time_ns);
                }
            }
            let mut zero_started_ns = last.observed_time_ns;
            for output in outputs {
                if output.observed_time_ns > last_motion_ns
                    && is_zero_output(output)
                    && output.producer_boot_id == term.boot_id
                {
                    zero_started_ns = zero_started_ns.min(output.observed_time_ns);
                }
            }
            let mut confirmation: Option<&DriverControlFact> = None;
            for state in driver_states {
                if state.observed_time_ns <= zero_started_ns
                    || state.observed_time_ns > term.observed_time_ns
                {
                    continue;
                }
                if confirmation
                    .map(|c| state.observed_time_ns > c.observed_time_ns)
                    .unwrap_or(true)
                {
                    confirmation = Some(state);
                }
            }
            if confirmation.map(|c| c.zero_output).unwrap_or(false) {
                report.final_output_sequence = last.output_sequence;
            } else {
                report
                    .errors
                    .push("driver zero-output state was not observed before terminal".to_string());
            }
        }
    }

    report.ok = report.errors.is_empty();
    report
}
