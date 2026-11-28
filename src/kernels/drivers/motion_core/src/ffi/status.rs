use std::ffi::c_char;

use crate::common::{
    AdapterDiagnostics, BodyState, HealthState, MotionError, Velocity, LT_MOTION_ERR_NULL_PTR,
    LT_MOTION_OK,
};
use crate::freshness::{CommandFreshnessDecision, CommandFreshnessReason};
use crate::status::{
    format_status_json, record_freshness_decision, record_motion_output, record_velocity_tracking,
    write_status_file, MotionRunEvidence, RuntimeStats, StatusSnapshot,
};

use super::gates::lt_motion_freshness_reason_name;
use super::{
    clear_last_error, ffi_guard, ffi_ptr_guard, record_err, set_last_error, string_lossy_from_c,
    LtMotionBodyState, LtMotionBytesHandle, LtMotionCapabilities, LtMotionControlStateView,
    LtMotionCounters, LtMotionLimits, LtMotionStr, LtMotionVelocity,
};

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionFreshnessStats {
    pub accepted: u64,
    pub rejected: u64,
    pub boot_mismatch: u64,
    pub producer_boot_missing: u64,
    pub future: u64,
    pub expired: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionVelocityTracking {
    pub last_motion_command: LtMotionVelocity,
    pub last_observed_velocity: LtMotionVelocity,
    pub last_observed_velocity_available: u8,
    pub _pad: [u8; 7],
    pub velocity_tracking_samples: u64,
    pub commanded_linear_speed_sum: f64,
    pub observed_linear_speed_sum: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionRunPod {
    pub available: u8,
    pub active: u8,
    pub start_position_available: u8,
    pub end_position_available: u8,
    pub last_observed_velocity_available: u8,
    pub _pad: [u8; 3],
    pub id: u64,
    pub start_s: f64,
    pub end_s: f64,
    pub start_position_m: [f64; 3],
    pub end_position_m: [f64; 3],
    pub command_samples: u64,
    pub observed_samples: u64,
    pub commanded_distance_m: f64,
    pub observed_velocity_distance_m: f64,
    pub last_commanded_linear_mps: f64,
    pub last_observed_linear_mps: f64,
}

impl LtMotionRunPod {
    fn to_run(self, end_output_kind: String) -> MotionRunEvidence {
        MotionRunEvidence {
            available: self.available != 0,
            active: self.active != 0,
            id: self.id,
            start_s: self.start_s,
            end_s: self.end_s,
            start_position_m: self.start_position_m,
            end_position_m: self.end_position_m,
            start_position_available: self.start_position_available != 0,
            end_position_available: self.end_position_available != 0,
            command_samples: self.command_samples,
            observed_samples: self.observed_samples,
            commanded_distance_m: self.commanded_distance_m,
            observed_velocity_distance_m: self.observed_velocity_distance_m,
            last_commanded_linear_mps: self.last_commanded_linear_mps,
            last_observed_linear_mps: self.last_observed_linear_mps,
            last_observed_velocity_available: self.last_observed_velocity_available != 0,
            end_output_kind,
        }
    }

    fn from_run(run: &MotionRunEvidence) -> Self {
        Self {
            available: u8::from(run.available),
            active: u8::from(run.active),
            start_position_available: u8::from(run.start_position_available),
            end_position_available: u8::from(run.end_position_available),
            last_observed_velocity_available: u8::from(run.last_observed_velocity_available),
            _pad: [0; 3],
            id: run.id,
            start_s: run.start_s,
            end_s: run.end_s,
            start_position_m: run.start_position_m,
            end_position_m: run.end_position_m,
            command_samples: run.command_samples,
            observed_samples: run.observed_samples,
            commanded_distance_m: run.commanded_distance_m,
            observed_velocity_distance_m: run.observed_velocity_distance_m,
            last_commanded_linear_mps: run.last_commanded_linear_mps,
            last_observed_linear_mps: run.last_observed_linear_mps,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMotionOutputState {
    pub tracking: LtMotionVelocityTracking,
    pub motion_run_count: u64,
    pub current_run: LtMotionRunPod,
    pub last_completed_run: LtMotionRunPod,
    pub run_completed: u8,
    pub run_started: u8,
    pub _pad: [u8; 6],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionHealthView {
    pub fresh: u8,
    pub healthy: u8,
    pub _pad: [u8; 2],
    pub fault_code: u32,
    pub reason: LtMotionStr,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionAdapterView {
    pub name: LtMotionStr,
    pub protocol: LtMotionStr,
    pub target: LtMotionStr,
    pub control_owner: LtMotionStr,
    pub control_owner_id: LtMotionStr,
    pub state_code_available: u8,
    pub _pad: [u8; 3],
    pub state_code: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionStatusInput {
    pub dds_topic: LtMotionStr,
    pub dds_wire_topic: LtMotionStr,
    pub domain_id: i32,
    pub matched_cmd_vel_writers: u32,
    pub rpc_timeout_ms: i64,
    pub limits: LtMotionLimits,
    pub core_active: u8,
    pub connected: u8,
    pub ready: u8,
    pub cmd_vel_writer_ready: u8,
    pub zero_output: u8,
    pub _pad: [u8; 3],
    pub stamp_s: f64,
    pub core_counters: LtMotionCounters,
    pub core_last_velocity: LtMotionVelocity,
    pub capabilities: LtMotionCapabilities,
    pub control: LtMotionControlStateView,
    pub body: LtMotionBodyState,
    pub health: LtMotionHealthView,
    pub adapter: LtMotionAdapterView,
    pub dds_samples: u64,
    pub backend_calls: u64,
    pub backend_errors: u64,
    pub commands_sent: u64,
    pub zeros_sent: u64,
    pub command_rejections: u64,
    pub lease_refreshes: u64,
    pub lease_rejections: u64,
    pub cmd_vel_writer_faults: u64,
    pub freshness_stats: LtMotionFreshnessStats,
    pub last_receive_s: f64,
    pub last_send_s: f64,
    pub last_reason: LtMotionStr,
    pub last_output_kind: LtMotionStr,
    pub cmd_vel_writer_reason: LtMotionStr,
    pub last_freshness_reason: LtMotionStr,
    pub last_error: LtMotionStr,
    pub velocity_tracking: LtMotionVelocityTracking,
    pub current_run: LtMotionRunPod,
    pub current_run_end_output_kind: LtMotionStr,
    pub last_completed_run: LtMotionRunPod,
    pub last_completed_run_end_output_kind: LtMotionStr,
}

#[no_mangle]
pub extern "C" fn lt_motion_record_freshness(
    stats: *mut LtMotionFreshnessStats,
    accepted: u8,
    reason: u32,
    reason_name_out: *mut *const c_char,
) -> i32 {
    ffi_guard(|| {
        if stats.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in record_freshness");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let s = &mut *stats;
            let mut rt = RuntimeStats {
                freshness_accepted: s.accepted,
                freshness_rejected: s.rejected,
                freshness_boot_mismatch: s.boot_mismatch,
                freshness_producer_boot_missing: s.producer_boot_missing,
                freshness_future: s.future,
                freshness_expired: s.expired,
                ..RuntimeStats::default()
            };
            let decision = CommandFreshnessDecision {
                accepted: accepted != 0,
                reason: CommandFreshnessReason::from_u32(reason)
                    .unwrap_or(CommandFreshnessReason::BootMismatch),
            };
            record_freshness_decision(&mut rt, decision);
            s.accepted = rt.freshness_accepted;
            s.rejected = rt.freshness_rejected;
            s.boot_mismatch = rt.freshness_boot_mismatch;
            s.producer_boot_missing = rt.freshness_producer_boot_missing;
            s.future = rt.freshness_future;
            s.expired = rt.freshness_expired;
            if !reason_name_out.is_null() {
                *reason_name_out = lt_motion_freshness_reason_name(reason);
            }
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_record_velocity_tracking(
    tracking: *mut LtMotionVelocityTracking,
    command: *const LtMotionVelocity,
    body_vel: *const LtMotionVelocity,
    body_vel_available: u8,
) -> i32 {
    ffi_guard(|| {
        if tracking.is_null() || command.is_null() || body_vel.is_null() {
            set_last_error(
                LT_MOTION_ERR_NULL_PTR,
                "null pointer in record_velocity_tracking",
            );
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let t = &mut *tracking;
            let mut rt = RuntimeStats {
                last_motion_command: t.last_motion_command.into(),
                last_observed_velocity: t.last_observed_velocity.into(),
                last_observed_velocity_available: t.last_observed_velocity_available != 0,
                velocity_tracking_samples: t.velocity_tracking_samples,
                commanded_linear_speed_sum: t.commanded_linear_speed_sum,
                observed_linear_speed_sum: t.observed_linear_speed_sum,
                ..RuntimeStats::default()
            };
            let body = BodyState {
                velocity: (*body_vel).into(),
                velocity_available: body_vel_available != 0,
                ..BodyState::default()
            };
            record_velocity_tracking(&mut rt, (*command).into(), &body);
            t.last_motion_command = rt.last_motion_command.into();
            t.last_observed_velocity = rt.last_observed_velocity.into();
            t.last_observed_velocity_available = u8::from(rt.last_observed_velocity_available);
            t.velocity_tracking_samples = rt.velocity_tracking_samples;
            t.commanded_linear_speed_sum = rt.commanded_linear_speed_sum;
            t.observed_linear_speed_sum = rt.observed_linear_speed_sum;
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_record_motion_output(
    state: *mut LtMotionOutputState,
    command: *const LtMotionVelocity,
    body: *const LtMotionBodyState,
    stamp_s: f64,
) -> i32 {
    ffi_guard(|| {
        if state.is_null() || command.is_null() || body.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null pointer in record_motion_output");
            return LT_MOTION_ERR_NULL_PTR;
        }
        unsafe {
            let st = &mut *state;
            let was_active = st.current_run.active != 0;
            let mut rt = RuntimeStats {
                last_motion_command: st.tracking.last_motion_command.into(),
                last_observed_velocity: st.tracking.last_observed_velocity.into(),
                last_observed_velocity_available: st.tracking.last_observed_velocity_available != 0,
                velocity_tracking_samples: st.tracking.velocity_tracking_samples,
                commanded_linear_speed_sum: st.tracking.commanded_linear_speed_sum,
                observed_linear_speed_sum: st.tracking.observed_linear_speed_sum,
                motion_run_count: st.motion_run_count,
                current_motion_run: st.current_run.to_run("none".to_string()),
                last_completed_motion_run: st.last_completed_run.to_run("none".to_string()),
                ..RuntimeStats::default()
            };
            let cmd: Velocity = (*command).into();
            let b: BodyState = (*body).into();
            record_motion_output(&mut rt, cmd, &b, "", stamp_s);
            let now_active = rt.current_motion_run.active;
            st.tracking.last_motion_command = rt.last_motion_command.into();
            st.tracking.last_observed_velocity = rt.last_observed_velocity.into();
            st.tracking.last_observed_velocity_available =
                u8::from(rt.last_observed_velocity_available);
            st.tracking.velocity_tracking_samples = rt.velocity_tracking_samples;
            st.tracking.commanded_linear_speed_sum = rt.commanded_linear_speed_sum;
            st.tracking.observed_linear_speed_sum = rt.observed_linear_speed_sum;
            st.motion_run_count = rt.motion_run_count;
            st.current_run = LtMotionRunPod::from_run(&rt.current_motion_run);
            st.last_completed_run = LtMotionRunPod::from_run(&rt.last_completed_motion_run);
            st.run_started = u8::from(!was_active && now_active);
            st.run_completed = u8::from(was_active && !now_active);
        }
        clear_last_error();
        LT_MOTION_OK
    })
}

unsafe fn build_owned_status_parts(
    inp: &LtMotionStatusInput,
) -> (String, String, RuntimeStats, AdapterDiagnostics) {
    let dds_topic = string_lossy_from_c(inp.dds_topic);
    let dds_wire_topic = string_lossy_from_c(inp.dds_wire_topic);
    let stats = RuntimeStats {
        connected: inp.connected != 0,
        ready: inp.ready != 0,
        cmd_vel_writer_ready: inp.cmd_vel_writer_ready != 0,
        zero_output: inp.zero_output != 0,
        matched_cmd_vel_writers: inp.matched_cmd_vel_writers,
        capabilities: inp.capabilities.into(),
        control: inp.control.to_owned_state(),
        body: inp.body.into(),
        health: HealthState {
            fresh: inp.health.fresh != 0,
            healthy: inp.health.healthy != 0,
            fault_code: inp.health.fault_code,
            reason: string_lossy_from_c(inp.health.reason),
        },
        dds_samples: inp.dds_samples,
        backend_calls: inp.backend_calls,
        backend_errors: inp.backend_errors,
        commands_sent: inp.commands_sent,
        zeros_sent: inp.zeros_sent,
        command_rejections: inp.command_rejections,
        lease_refreshes: inp.lease_refreshes,
        lease_rejections: inp.lease_rejections,
        cmd_vel_writer_faults: inp.cmd_vel_writer_faults,
        freshness_accepted: inp.freshness_stats.accepted,
        freshness_rejected: inp.freshness_stats.rejected,
        freshness_boot_mismatch: inp.freshness_stats.boot_mismatch,
        freshness_producer_boot_missing: inp.freshness_stats.producer_boot_missing,
        freshness_future: inp.freshness_stats.future,
        freshness_expired: inp.freshness_stats.expired,
        last_receive_s: inp.last_receive_s,
        last_send_s: inp.last_send_s,
        last_reason: string_lossy_from_c(inp.last_reason),
        last_output_kind: string_lossy_from_c(inp.last_output_kind),
        cmd_vel_writer_reason: string_lossy_from_c(inp.cmd_vel_writer_reason),
        last_freshness_reason: string_lossy_from_c(inp.last_freshness_reason),
        last_error: string_lossy_from_c(inp.last_error),
        last_motion_command: inp.velocity_tracking.last_motion_command.into(),
        last_observed_velocity: inp.velocity_tracking.last_observed_velocity.into(),
        last_observed_velocity_available: inp.velocity_tracking.last_observed_velocity_available
            != 0,
        velocity_tracking_samples: inp.velocity_tracking.velocity_tracking_samples,
        commanded_linear_speed_sum: inp.velocity_tracking.commanded_linear_speed_sum,
        observed_linear_speed_sum: inp.velocity_tracking.observed_linear_speed_sum,
        motion_run_count: 0,
        current_motion_run: inp
            .current_run
            .to_run(string_lossy_from_c(inp.current_run_end_output_kind)),
        last_completed_motion_run: inp
            .last_completed_run
            .to_run(string_lossy_from_c(inp.last_completed_run_end_output_kind)),
    };
    let adapter = AdapterDiagnostics {
        name: string_lossy_from_c(inp.adapter.name),
        protocol: string_lossy_from_c(inp.adapter.protocol),
        target: string_lossy_from_c(inp.adapter.target),
        control_owner: string_lossy_from_c(inp.adapter.control_owner),
        control_owner_id: string_lossy_from_c(inp.adapter.control_owner_id),
        state_code_available: inp.adapter.state_code_available != 0,
        state_code: inp.adapter.state_code,
    };
    (dds_topic, dds_wire_topic, stats, adapter)
}

#[no_mangle]
pub extern "C" fn lt_motion_format_status_json(
    input: *const LtMotionStatusInput,
) -> *mut LtMotionBytesHandle {
    ffi_ptr_guard(|| {
        if input.is_null() {
            return Err(MotionError {
                code: LT_MOTION_ERR_NULL_PTR,
                message: "null status input".to_string(),
            });
        }
        let inp = unsafe { &*input };
        let (topic, wire, stats, adapter) = unsafe { build_owned_status_parts(inp) };
        let snap = StatusSnapshot {
            dds_topic: &topic,
            dds_wire_topic: &wire,
            domain_id: inp.domain_id,
            rpc_timeout_ms: inp.rpc_timeout_ms,
            limits: inp.limits.into(),
            core_active: inp.core_active != 0,
            core_counters: inp.core_counters.into(),
            core_last_velocity: inp.core_last_velocity.into(),
            stats: &stats,
            adapter: &adapter,
            stamp_s: inp.stamp_s,
        };
        let json = format_status_json(&snap);
        Ok(Box::into_raw(Box::new(LtMotionBytesHandle {
            data: json.into_bytes(),
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_motion_write_status_file(
    path: LtMotionStr,
    input: *const LtMotionStatusInput,
) -> i32 {
    ffi_guard(|| {
        if input.is_null() {
            set_last_error(LT_MOTION_ERR_NULL_PTR, "null status input");
            return LT_MOTION_ERR_NULL_PTR;
        }
        let path_str = unsafe { string_lossy_from_c(path) };
        let inp = unsafe { &*input };
        let (topic, wire, stats, adapter) = unsafe { build_owned_status_parts(inp) };
        let snap = StatusSnapshot {
            dds_topic: &topic,
            dds_wire_topic: &wire,
            domain_id: inp.domain_id,
            rpc_timeout_ms: inp.rpc_timeout_ms,
            limits: inp.limits.into(),
            core_active: inp.core_active != 0,
            core_counters: inp.core_counters.into(),
            core_last_velocity: inp.core_last_velocity.into(),
            stats: &stats,
            adapter: &adapter,
            stamp_s: inp.stamp_s,
        };
        match write_status_file(&path_str, &snap) {
            Ok(()) => {
                clear_last_error();
                LT_MOTION_OK
            }
            Err(e) => record_err(e),
        }
    })
}
