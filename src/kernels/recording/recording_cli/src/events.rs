//! Navigation and driver facts detected while recording, stored as JSON lines
//! beside the MCAP so a timeline can jump to them and the always-on recorder
//! can turn incident-level facts into saved windows.

use lingtu_zenoh_bus::cdr::CdrDecode;
use lingtu_zenoh_bus::generated::enums::{
    NavigationCommandKind, NavigationExecutionState, NavigationGoalState, NavigationRecoveryState,
};
use lingtu_zenoh_bus::generated::messages::{
    DriverControlState, NavigationCommandRequest, NavigationGoalStatus, NavigationState,
};

use crate::json_escape;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EventLevel {
    Info,
    Warn,
    Incident,
}

impl EventLevel {
    pub fn name(self) -> &'static str {
        match self {
            EventLevel::Info => "info",
            EventLevel::Warn => "warn",
            EventLevel::Incident => "incident",
        }
    }

    fn parse(name: &str) -> Option<Self> {
        match name {
            "info" => Some(EventLevel::Info),
            "warn" => Some(EventLevel::Warn),
            "incident" => Some(EventLevel::Incident),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecordingEvent {
    pub t_ns: u64,
    pub kind: String,
    pub level: EventLevel,
    pub topic: String,
    pub detail: String,
    /// Saved-window override in seconds; zero keeps the recorder default.
    pub before_s: u32,
    pub after_s: u32,
}

impl RecordingEvent {
    fn new(t_ns: u64, kind: &str, level: EventLevel, topic: &str, detail: &str) -> Self {
        Self {
            t_ns,
            kind: kind.to_owned(),
            level,
            topic: topic.to_owned(),
            detail: detail.to_owned(),
            before_s: 0,
            after_s: 0,
        }
    }

    pub fn to_json_line(&self) -> String {
        format!(
            "{{\"t_ns\":{},\"kind\":{},\"level\":\"{}\",\"topic\":{},\"detail\":{},\"before_s\":{},\"after_s\":{}}}\n",
            self.t_ns,
            json_escape(&self.kind),
            self.level.name(),
            json_escape(&self.topic),
            json_escape(&self.detail),
            self.before_s,
            self.after_s,
        )
    }

    /// Parses lines produced by `to_json_line`; other shapes are ignored.
    pub fn parse_line(line: &str) -> Option<Self> {
        Some(Self {
            t_ns: json_number(line, "t_ns")?,
            kind: json_string(line, "kind")?,
            level: EventLevel::parse(&json_string(line, "level")?)?,
            topic: json_string(line, "topic").unwrap_or_default(),
            detail: json_string(line, "detail").unwrap_or_default(),
            before_s: json_number(line, "before_s").unwrap_or(0) as u32,
            after_s: json_number(line, "after_s").unwrap_or(0) as u32,
        })
    }
}

fn value_start<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let needle = format!("\"{key}\":");
    let at = line.find(&needle)? + needle.len();
    Some(line[at..].trim_start())
}

fn json_number(line: &str, key: &str) -> Option<u64> {
    let rest = value_start(line, key)?;
    let end = rest.find(|c: char| !c.is_ascii_digit()).unwrap_or(rest.len());
    rest[..end].parse().ok()
}

fn json_string(line: &str, key: &str) -> Option<String> {
    let mut chars = value_start(line, key)?.strip_prefix('"')?.chars();
    let mut out = String::new();
    while let Some(c) = chars.next() {
        match c {
            '"' => return Some(out),
            '\\' => match chars.next()? {
                'n' => out.push('\n'),
                'r' => out.push('\r'),
                't' => out.push('\t'),
                'u' => {
                    let hex: String = chars.by_ref().take(4).collect();
                    out.push(char::from_u32(u32::from_str_radix(&hex, 16).ok()?)?);
                }
                other => out.push(other),
            },
            c => out.push(c),
        }
    }
    None
}

#[derive(Clone, PartialEq, Eq)]
struct NavFacts {
    failure_code: String,
    hold_reason: String,
    execution_state: i32,
    recovery_state: i32,
}

/// Turns state transitions into events. The first sample of each state topic
/// is a baseline: latched state seen at recorder start is not a new fact.
#[derive(Default)]
pub struct EventDetector {
    nav: Option<NavFacts>,
    goal: Option<(String, i32)>,
    driver: Option<(bool, bool)>,
}

impl EventDetector {
    pub fn observe(&mut self, wire_topic: &str, t_ns: u64, payload: &[u8]) -> Vec<RecordingEvent> {
        let topic = format!("/{}", wire_topic.strip_prefix("rt/").unwrap_or(wire_topic));
        let mut events = Vec::new();
        match topic.as_str() {
            "/nav/state" => {
                let Ok(s) = NavigationState::decode_cdr(payload) else { return events };
                let next = NavFacts {
                    failure_code: s.failure_code,
                    hold_reason: s.hold_reason,
                    execution_state: s.execution_state,
                    recovery_state: s.recovery_state,
                };
                if let Some(prev) = self.nav.replace(next.clone()) {
                    let mut push = |kind, level, detail: &str| {
                        events.push(RecordingEvent::new(t_ns, kind, level, &topic, detail));
                    };
                    if next.failure_code != prev.failure_code && !next.failure_code.is_empty() {
                        push("nav_failure", EventLevel::Incident, &next.failure_code);
                    }
                    if next.hold_reason != prev.hold_reason && !next.hold_reason.is_empty() {
                        push("nav_hold", EventLevel::Warn, &next.hold_reason);
                    }
                    if next.execution_state != prev.execution_state
                        && next.execution_state == NavigationExecutionState::BLOCKED
                    {
                        push("nav_blocked", EventLevel::Warn, &next.hold_reason);
                    }
                    if next.recovery_state != prev.recovery_state {
                        match next.recovery_state {
                            NavigationRecoveryState::ACTIVE => push("nav_recovery", EventLevel::Warn, ""),
                            NavigationRecoveryState::FAILED => {
                                push("recovery_failed", EventLevel::Incident, &next.failure_code)
                            }
                            _ => {}
                        }
                    }
                }
            }
            "/nav/goal/status" => {
                let Ok(g) = NavigationGoalStatus::decode_cdr(payload) else { return events };
                let key = (g.task_id.clone(), g.state);
                if self.goal.replace(key.clone()).is_some_and(|prev| prev != key) {
                    let fact = match g.state {
                        NavigationGoalState::FAILED => Some(("goal_failed", EventLevel::Incident)),
                        NavigationGoalState::REACHED => Some(("goal_reached", EventLevel::Info)),
                        NavigationGoalState::CANCELLED => Some(("goal_cancelled", EventLevel::Info)),
                        _ => None,
                    };
                    if let Some((kind, level)) = fact {
                        events.push(RecordingEvent::new(t_ns, kind, level, &topic, &g.reason));
                    }
                }
            }
            "/driver/control_state" => {
                let Ok(d) = DriverControlState::decode_cdr(payload) else { return events };
                if let Some((connected, fault)) = self.driver.replace((d.connected, d.critical_fault)) {
                    if d.critical_fault && !fault {
                        events.push(RecordingEvent::new(t_ns, "driver_fault", EventLevel::Incident, &topic, &d.reason));
                    }
                    if connected && !d.connected {
                        events.push(RecordingEvent::new(t_ns, "driver_lost", EventLevel::Incident, &topic, &d.reason));
                    }
                }
            }
            "/nav/command/request" => {
                let Ok(c) = NavigationCommandRequest::decode_cdr(payload) else { return events };
                if c.kind == NavigationCommandKind::ESTOP {
                    let detail = if c.reason.is_empty() { c.client_id } else { c.reason };
                    events.push(RecordingEvent::new(t_ns, "estop", EventLevel::Incident, &topic, &detail));
                }
            }
            _ => {}
        }
        events
    }
}

/// Topics the detector decodes; others are skipped without allocation.
pub fn is_event_topic(wire_topic: &str) -> bool {
    matches!(
        wire_topic,
        "rt/nav/state" | "rt/nav/goal/status" | "rt/driver/control_state" | "rt/nav/command/request"
    )
}
