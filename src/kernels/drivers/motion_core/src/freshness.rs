#![forbid(unsafe_code)]

//! Command freshness and boot-identity gate (same-host and cross-board clock modes).

use crate::common::MotionError;

/// Maximum tolerated clock lead between two boards before rejecting as future (50 ms).
pub const ALLOWED_CLOCK_LEAD_NS: i64 = 50_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum CommandFreshnessReason {
    Accepted = 0,
    BootMismatch = 1,
    ProducerBootMissing = 2,
    Future = 3,
    Expired = 4,
}

impl CommandFreshnessReason {
    pub fn from_u32(v: u32) -> Option<Self> {
        match v {
            0 => Some(Self::Accepted),
            1 => Some(Self::BootMismatch),
            2 => Some(Self::ProducerBootMissing),
            3 => Some(Self::Future),
            4 => Some(Self::Expired),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Accepted => "accepted",
            Self::BootMismatch => "boot_mismatch",
            Self::ProducerBootMissing => "producer_boot_missing",
            Self::Future => "future",
            Self::Expired => "expired",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CommandFreshnessDecision {
    pub accepted: bool,
    pub reason: CommandFreshnessReason,
}

impl Default for CommandFreshnessDecision {
    fn default() -> Self {
        Self {
            accepted: false,
            reason: CommandFreshnessReason::BootMismatch,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CommandFreshnessInput<'a> {
    pub host_boot_id: &'a str,
    pub producer_boot_id: &'a str,
    pub source_boottime_ns: i64,
    pub receive_boottime_ns: i64,
}

pub fn validate_freshness_config(
    max_age_ns: i64,
    expected_host_boot_id: &str,
) -> Result<(), MotionError> {
    if max_age_ns <= 0 {
        return Err(MotionError::invalid_arg(
            "command freshness max age must be positive",
        ));
    }
    if expected_host_boot_id.is_empty() {
        return Err(MotionError::invalid_arg(
            "command freshness expected host boot id must not be empty",
        ));
    }
    Ok(())
}

#[derive(Clone, Debug)]
pub struct CommandFreshnessGate {
    max_age_ns: i64,
    expected_host_boot_id: String,
    cross_board_clock: bool,
    anchored_producer_boot_id: String,
    has_offset: bool,
    min_offset_ns: i64,
    last_source_boottime_ns: i64,
}

/// Result of stateless projection evaluation used by the C++ value wrapper.
#[derive(Clone, Copy, Debug)]
pub struct ProjectedFreshnessOutcome {
    pub decision: CommandFreshnessDecision,
    pub has_offset: bool,
    pub update_anchored_producer: bool,
    pub min_offset_ns: i64,
    pub last_source_boottime_ns: i64,
}

impl CommandFreshnessGate {
    pub fn new(
        max_age_ns: i64,
        expected_host_boot_id: impl Into<String>,
        cross_board_clock: bool,
    ) -> Result<Self, MotionError> {
        let expected_host_boot_id = expected_host_boot_id.into();
        validate_freshness_config(max_age_ns, &expected_host_boot_id)?;
        Ok(Self {
            max_age_ns,
            expected_host_boot_id,
            cross_board_clock,
            anchored_producer_boot_id: String::new(),
            has_offset: false,
            min_offset_ns: 0,
            last_source_boottime_ns: 0,
        })
    }

    pub fn reset(&mut self) {
        self.anchored_producer_boot_id.clear();
        self.has_offset = false;
        self.min_offset_ns = 0;
        self.last_source_boottime_ns = 0;
    }

    pub fn evaluate(&mut self, input: &CommandFreshnessInput<'_>) -> CommandFreshnessDecision {
        let out = evaluate_projected(
            self.max_age_ns,
            &self.expected_host_boot_id,
            self.cross_board_clock,
            &self.anchored_producer_boot_id,
            self.has_offset,
            self.min_offset_ns,
            self.last_source_boottime_ns,
            input,
        );
        if out.update_anchored_producer {
            self.anchored_producer_boot_id.clear();
            self.anchored_producer_boot_id.push_str(input.producer_boot_id);
        }
        self.has_offset = out.has_offset;
        self.min_offset_ns = out.min_offset_ns;
        self.last_source_boottime_ns = out.last_source_boottime_ns;
        out.decision
    }
}

/// Evaluates freshness against explicit state fields so value-typed C++ wrappers
/// can delegate 100% of logic to Rust without changing header layouts.
#[allow(clippy::too_many_arguments)]
pub fn evaluate_projected(
    max_age_ns: i64,
    expected_host_boot_id: &str,
    cross_board_clock: bool,
    anchored_producer_boot_id: &str,
    has_offset: bool,
    min_offset_ns: i64,
    last_source_boottime_ns: i64,
    input: &CommandFreshnessInput<'_>,
) -> ProjectedFreshnessOutcome {
    let unchanged = |accepted: bool, reason: CommandFreshnessReason| ProjectedFreshnessOutcome {
        decision: CommandFreshnessDecision { accepted, reason },
        has_offset,
        update_anchored_producer: false,
        min_offset_ns,
        last_source_boottime_ns,
    };

    let wildcard_host = cross_board_clock && expected_host_boot_id == "*";
    if !wildcard_host
        && (input.host_boot_id.is_empty() || input.host_boot_id != expected_host_boot_id)
    {
        return unchanged(false, CommandFreshnessReason::BootMismatch);
    }
    if input.producer_boot_id.is_empty() {
        return unchanged(false, CommandFreshnessReason::ProducerBootMissing);
    }
    if !cross_board_clock {
        if input.source_boottime_ns > input.receive_boottime_ns {
            return unchanged(false, CommandFreshnessReason::Future);
        }
        let age = (input.receive_boottime_ns as i128) - (input.source_boottime_ns as i128);
        if age >= (max_age_ns as i128) {
            return unchanged(false, CommandFreshnessReason::Expired);
        }
        return unchanged(true, CommandFreshnessReason::Accepted);
    }

    let offset_i128 = (input.receive_boottime_ns as i128) - (input.source_boottime_ns as i128);
    let offset = offset_i128.clamp(i64::MIN as i128, i64::MAX as i128) as i64;
    if !has_offset || anchored_producer_boot_id != input.producer_boot_id {
        return ProjectedFreshnessOutcome {
            decision: CommandFreshnessDecision {
                accepted: true,
                reason: CommandFreshnessReason::Accepted,
            },
            has_offset: true,
            update_anchored_producer: true,
            min_offset_ns: offset,
            last_source_boottime_ns: input.source_boottime_ns,
        };
    }

    if input.source_boottime_ns < last_source_boottime_ns {
        return unchanged(false, CommandFreshnessReason::Expired);
    }
    let mut new_min_offset = min_offset_ns;
    if offset < new_min_offset {
        let lead = (new_min_offset as i128) - (offset as i128);
        if lead > (ALLOWED_CLOCK_LEAD_NS as i128) {
            return unchanged(false, CommandFreshnessReason::Future);
        }
        new_min_offset = offset;
    }
    let estimated_age = ((input.receive_boottime_ns as i128) - (new_min_offset as i128))
        - (input.source_boottime_ns as i128);
    if estimated_age >= (max_age_ns as i128) {
        return ProjectedFreshnessOutcome {
            decision: CommandFreshnessDecision {
                accepted: false,
                reason: CommandFreshnessReason::Expired,
            },
            has_offset: true,
            update_anchored_producer: false,
            min_offset_ns: new_min_offset,
            last_source_boottime_ns,
        };
    }
    ProjectedFreshnessOutcome {
        decision: CommandFreshnessDecision {
            accepted: true,
            reason: CommandFreshnessReason::Accepted,
        },
        has_offset: true,
        update_anchored_producer: false,
        min_offset_ns: new_min_offset,
        last_source_boottime_ns: input.source_boottime_ns,
    }
}
