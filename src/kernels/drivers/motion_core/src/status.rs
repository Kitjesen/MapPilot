#![forbid(unsafe_code)]

//! Runtime status telemetry accumulation, motion-run evidence, and atomic JSON publication.

use std::fmt::Write;
use std::fs;
use std::path::Path;

use crate::common::{
    AdapterDiagnostics, BodyState, Capabilities, ControlState, HealthState, MotionError, Velocity,
};
use crate::core::{Counters, Limits};
use crate::freshness::{CommandFreshnessDecision, CommandFreshnessReason};

#[derive(Clone, Debug, PartialEq)]
pub struct MotionRunEvidence {
    pub available: bool,
    pub active: bool,
    pub id: u64,
    pub start_s: f64,
    pub end_s: f64,
    pub start_position_m: [f64; 3],
    pub end_position_m: [f64; 3],
    pub start_position_available: bool,
    pub end_position_available: bool,
    pub command_samples: u64,
    pub observed_samples: u64,
    pub commanded_distance_m: f64,
    pub observed_velocity_distance_m: f64,
    pub last_commanded_linear_mps: f64,
    pub last_observed_linear_mps: f64,
    pub last_observed_velocity_available: bool,
    pub end_output_kind: String,
}

impl Default for MotionRunEvidence {
    fn default() -> Self {
        Self {
            available: false,
            active: false,
            id: 0,
            start_s: 0.0,
            end_s: 0.0,
            start_position_m: [0.0; 3],
            end_position_m: [0.0; 3],
            start_position_available: false,
            end_position_available: false,
            command_samples: 0,
            observed_samples: 0,
            commanded_distance_m: 0.0,
            observed_velocity_distance_m: 0.0,
            last_commanded_linear_mps: 0.0,
            last_observed_linear_mps: 0.0,
            last_observed_velocity_available: false,
            end_output_kind: "none".to_string(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct RuntimeStats {
    pub connected: bool,
    pub ready: bool,
    pub cmd_vel_writer_ready: bool,
    pub zero_output: bool,
    pub matched_cmd_vel_writers: u32,
    pub capabilities: Capabilities,
    pub control: ControlState,
    pub body: BodyState,
    pub health: HealthState,
    pub dds_samples: u64,
    pub backend_calls: u64,
    pub backend_errors: u64,
    pub commands_sent: u64,
    pub zeros_sent: u64,
    pub command_rejections: u64,
    pub lease_refreshes: u64,
    pub lease_rejections: u64,
    pub cmd_vel_writer_faults: u64,
    pub freshness_accepted: u64,
    pub freshness_rejected: u64,
    pub freshness_boot_mismatch: u64,
    pub freshness_producer_boot_missing: u64,
    pub freshness_future: u64,
    pub freshness_expired: u64,
    pub last_receive_s: f64,
    pub last_send_s: f64,
    pub last_reason: String,
    pub last_output_kind: String,
    pub cmd_vel_writer_reason: String,
    pub last_freshness_reason: String,
    pub last_error: String,
    pub last_motion_command: Velocity,
    pub last_observed_velocity: Velocity,
    pub last_observed_velocity_available: bool,
    pub velocity_tracking_samples: u64,
    pub commanded_linear_speed_sum: f64,
    pub observed_linear_speed_sum: f64,
    pub motion_run_count: u64,
    pub current_motion_run: MotionRunEvidence,
    pub last_completed_motion_run: MotionRunEvidence,
}

impl Default for RuntimeStats {
    fn default() -> Self {
        Self {
            connected: false,
            ready: false,
            cmd_vel_writer_ready: false,
            zero_output: false,
            matched_cmd_vel_writers: 0,
            capabilities: Capabilities::default(),
            control: ControlState::default(),
            body: BodyState::default(),
            health: HealthState::default(),
            dds_samples: 0,
            backend_calls: 0,
            backend_errors: 0,
            commands_sent: 0,
            zeros_sent: 0,
            command_rejections: 0,
            lease_refreshes: 0,
            lease_rejections: 0,
            cmd_vel_writer_faults: 0,
            freshness_accepted: 0,
            freshness_rejected: 0,
            freshness_boot_mismatch: 0,
            freshness_producer_boot_missing: 0,
            freshness_future: 0,
            freshness_expired: 0,
            last_receive_s: 0.0,
            last_send_s: 0.0,
            last_reason: String::new(),
            last_output_kind: "none".to_string(),
            cmd_vel_writer_reason: "missing_cmd_vel_writer".to_string(),
            last_freshness_reason: String::new(),
            last_error: String::new(),
            last_motion_command: Velocity::default(),
            last_observed_velocity: Velocity::default(),
            last_observed_velocity_available: false,
            velocity_tracking_samples: 0,
            commanded_linear_speed_sum: 0.0,
            observed_linear_speed_sum: 0.0,
            motion_run_count: 0,
            current_motion_run: MotionRunEvidence::default(),
            last_completed_motion_run: MotionRunEvidence::default(),
        }
    }
}

pub struct StatusSnapshot<'a> {
    pub dds_topic: &'a str,
    pub dds_wire_topic: &'a str,
    pub domain_id: i32,
    pub rpc_timeout_ms: i64,
    pub limits: Limits,
    pub core_active: bool,
    pub core_counters: Counters,
    pub core_last_velocity: Velocity,
    pub stats: &'a RuntimeStats,
    pub adapter: &'a AdapterDiagnostics,
    pub stamp_s: f64,
    pub boottime_ns: u64,
}

pub fn json_escape(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    for ch in value.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) >= 0x20 => out.push(c),
            _ => {}
        }
    }
    out
}

pub fn record_freshness_decision(stats: &mut RuntimeStats, decision: CommandFreshnessDecision) {
    stats.last_freshness_reason = decision.reason.name().to_string();
    if decision.accepted {
        stats.freshness_accepted += 1;
        return;
    }
    stats.freshness_rejected += 1;
    match decision.reason {
        CommandFreshnessReason::Accepted => {}
        CommandFreshnessReason::BootMismatch => stats.freshness_boot_mismatch += 1,
        CommandFreshnessReason::ProducerBootMissing => stats.freshness_producer_boot_missing += 1,
        CommandFreshnessReason::Future => stats.freshness_future += 1,
        CommandFreshnessReason::Expired => stats.freshness_expired += 1,
    }
}

pub fn record_velocity_tracking(stats: &mut RuntimeStats, command: Velocity, body: &BodyState) {
    let commanded_linear = command.vx_mps.hypot(command.vy_mps);
    if commanded_linear <= 1e-9 && command.yaw_rps.abs() <= 1e-9 {
        return;
    }
    stats.last_motion_command = command;
    if !body.velocity_available {
        stats.last_observed_velocity_available = false;
        return;
    }
    stats.last_observed_velocity = body.velocity;
    stats.last_observed_velocity_available = true;
    stats.velocity_tracking_samples += 1;
    stats.commanded_linear_speed_sum += commanded_linear;
    stats.observed_linear_speed_sum += body.velocity.vx_mps.hypot(body.velocity.vy_mps);
}

fn advance_motion_run(run: &mut MotionRunEvidence, stamp_s: f64) {
    if !run.active || !stamp_s.is_finite() || stamp_s <= run.end_s {
        return;
    }
    let elapsed_s = stamp_s - run.end_s;
    run.commanded_distance_m += run.last_commanded_linear_mps * elapsed_s;
    if run.last_observed_velocity_available {
        run.observed_velocity_distance_m += run.last_observed_linear_mps * elapsed_s;
    }
    run.end_s = stamp_s;
}

pub fn record_motion_output(
    stats: &mut RuntimeStats,
    command: Velocity,
    body: &BodyState,
    output_kind: &str,
    stamp_s: f64,
) {
    let commanded_linear = command.vx_mps.hypot(command.vy_mps);
    let moving = commanded_linear > 1e-9 || command.yaw_rps.abs() > 1e-9;
    if moving {
        record_velocity_tracking(stats, command, body);
        if !stats.current_motion_run.active {
            stats.motion_run_count += 1;
            let mut run = MotionRunEvidence::default();
            run.available = true;
            run.active = true;
            run.id = stats.motion_run_count;
            run.start_s = stamp_s;
            run.end_s = stamp_s;
            stats.current_motion_run = run;
        } else {
            advance_motion_run(&mut stats.current_motion_run, stamp_s);
        }
        let run = &mut stats.current_motion_run;
        if !run.start_position_available && body.odometry_position_available {
            run.start_position_m = body.odometry_position_m;
            run.start_position_available = true;
        }
        if body.odometry_position_available {
            run.end_position_m = body.odometry_position_m;
            run.end_position_available = true;
        }
        run.command_samples += 1;
        run.last_commanded_linear_mps = commanded_linear;
        run.last_observed_velocity_available = body.velocity_available;
        if body.velocity_available {
            run.observed_samples += 1;
            run.last_observed_linear_mps = body.velocity.vx_mps.hypot(body.velocity.vy_mps);
        }
        return;
    }
    if !stats.current_motion_run.active {
        return;
    }
    advance_motion_run(&mut stats.current_motion_run, stamp_s);
    if body.odometry_position_available {
        stats.current_motion_run.end_position_m = body.odometry_position_m;
        stats.current_motion_run.end_position_available = true;
    }
    stats.current_motion_run.active = false;
    stats.current_motion_run.end_output_kind = output_kind.to_string();
    stats.last_completed_motion_run = stats.current_motion_run.clone();
    stats.current_motion_run = MotionRunEvidence::default();
}

fn planar_displacement(run: &MotionRunEvidence) -> f64 {
    if !run.start_position_available || !run.end_position_available {
        return 0.0;
    }
    (run.end_position_m[0] - run.start_position_m[0])
        .hypot(run.end_position_m[1] - run.start_position_m[1])
}

fn bstr(v: bool) -> &'static str {
    if v {
        "true"
    } else {
        "false"
    }
}

fn write_opt_f64(out: &mut String, val: Option<f64>) {
    match val {
        Some(v) if v.is_finite() => {
            let _ = write!(out, "{v:.3}");
        }
        _ => out.push_str("null"),
    }
}

fn write_opt_bool(out: &mut String, val: Option<bool>) {
    match val {
        Some(v) => out.push_str(bstr(v)),
        None => out.push_str("null"),
    }
}

fn write_motion_run(out: &mut String, label: &str, run: &MotionRunEvidence) {
    let duration_s = if run.available {
        (run.end_s - run.start_s).max(0.0)
    } else {
        0.0
    };
    let odometry_available = run.start_position_available && run.end_position_available;
    let odometry_displacement_m = planar_displacement(run);
    let _ = write!(
        out,
        "  \"{label}\": {{\"available\": {}, \"active\": {}, \"id\": {}, \"start_s\": {:.6}, \"end_s\": {:.6}, \"duration_s\": {:.6}, \"command_samples\": {}, \"observed_samples\": {}, \"commanded_distance_m\": {:.6}, \"observed_velocity_distance_m\": {:.6}, \"odometry_available\": {}, \"start_position_m\": {{\"x_m\": {:.6}, \"y_m\": {:.6}, \"z_m\": {:.6}}}, \"end_position_m\": {{\"x_m\": {:.6}, \"y_m\": {:.6}, \"z_m\": {:.6}}}, \"odometry_displacement_m\": {:.6}, \"odometry_to_command_ratio\": ",
        bstr(run.available),
        bstr(run.active),
        run.id,
        run.start_s,
        run.end_s,
        duration_s,
        run.command_samples,
        run.observed_samples,
        run.commanded_distance_m,
        run.observed_velocity_distance_m,
        bstr(odometry_available),
        run.start_position_m[0],
        run.start_position_m[1],
        run.start_position_m[2],
        run.end_position_m[0],
        run.end_position_m[1],
        run.end_position_m[2],
        odometry_displacement_m,
    );
    if !odometry_available || run.commanded_distance_m <= 1e-9 {
        out.push_str("null");
    } else {
        let _ = write!(
            out,
            "{:.6}",
            odometry_displacement_m / run.commanded_distance_m
        );
    }
    let _ = write!(
        out,
        ", \"end_output_kind\": \"{}\"}}",
        json_escape(&run.end_output_kind)
    );
}

pub fn format_status_json(snap: &StatusSnapshot<'_>) -> String {
    let stats = snap.stats;
    let adapter = snap.adapter;
    let counts = &snap.core_counters;
    let velocity = &snap.core_last_velocity;
    let mean_commanded_linear = if stats.velocity_tracking_samples == 0 {
        0.0
    } else {
        stats.commanded_linear_speed_sum / (stats.velocity_tracking_samples as f64)
    };
    let mean_observed_linear = if stats.velocity_tracking_samples == 0 {
        0.0
    } else {
        stats.observed_linear_speed_sum / (stats.velocity_tracking_samples as f64)
    };
    let timeout_ms = snap.limits.command_timeout_ns / 1_000_000;

    let mut out = String::with_capacity(2048);
    let _ = write!(
        out,
        "{{\n  \"schema_version\": \"lingtu.driver.status.v2\",\n  \"role\": \"driver\",\n  \"backend\": \"{}\",\n  \"ready\": {},\n  \"connected\": {},\n  \"active\": {},\n  \"stamp_s\": {:.6},\n  \"boottime_ns\": {},\n  \"dds\": {{\"topic\": \"{}\", \"wire_topic\": \"{}\", \"domain_id\": {}, \"matched_cmd_vel_writers\": {}, \"cmd_vel_writer_ready\": {}, \"cmd_vel_writer_reason\": \"{}\"}},\n",
        json_escape(&adapter.name),
        bstr(stats.ready),
        bstr(stats.connected),
        bstr(snap.core_active),
        snap.stamp_s,
        snap.boottime_ns,
        snap.dds_topic,
        snap.dds_wire_topic,
        snap.domain_id,
        stats.matched_cmd_vel_writers,
        bstr(stats.cmd_vel_writer_ready),
        json_escape(&stats.cmd_vel_writer_reason),
    );
    let _ = write!(
        out,
        "  \"adapter\": {{\"protocol\": \"{}\", \"target\": \"{}\", \"control_owner\": \"{}\", \"control_owner_id\": \"{}\", \"state_code\": ",
        json_escape(&adapter.protocol),
        json_escape(&adapter.target),
        json_escape(&adapter.control_owner),
        json_escape(&adapter.control_owner_id),
    );
    if adapter.state_code_available {
        let _ = write!(out, "{}", adapter.state_code);
    } else {
        out.push_str("null");
    }
    let _ = write!(
        out,
        ", \"timeout_ms\": {}}},\n  \"control\": {{\"fsm\": \"{}\", \"motors_enabled\": {}, \"critical_fault\": {}, \"control_assured\": {}, \"lease_valid\": {}, \"initial_zero_acknowledged\": {}, \"lease_remaining_ms\": {}, \"decision\": \"{}\"}},\n",
        snap.rpc_timeout_ms,
        json_escape(&stats.control.fsm),
        bstr(stats.control.motors_enabled),
        bstr(stats.control.critical_fault),
        bstr(stats.control.control_assured),
        bstr(stats.control.lease_valid),
        bstr(stats.control.initial_zero_acknowledged),
        stats.control.lease_remaining_ms,
        json_escape(&stats.control.reason),
    );
    let _ = write!(
        out,
        "  \"capabilities\": {{\"stand\": {}, \"sit\": {}, \"recover\": {}, \"damp\": {}}},\n  \"body\": {{\"fresh\": {}, \"posture\": \"{}\", \"velocity_available\": {}, \"velocity\": {{\"vx_mps\": {:.6}, \"vy_mps\": {:.6}, \"yaw_rps\": {:.6}}}, \"odometry_position_available\": {}, \"odometry_position_m\": {{\"x_m\": {:.6}, \"y_m\": {:.6}, \"z_m\": {:.6}}}, \"height_available\": {}, \"height_m\": {:.6}}},\n  \"health\": {{\"fresh\": {}, \"healthy\": {}, \"fault_code\": {}, \"reason\": \"{}\"}},\n  \"watchdog\": {{\"timeout_ms\": {}}},\n  \"limits\": {{\"linear_mps\": {:.6}, \"angular_rps\": {:.6}}},\n  \"last_velocity\": {{\"vx_mps\": {:.6}, \"vy_mps\": {:.6}, \"yaw_rps\": {:.6}}},\n  \"velocity_tracking\": {{\"last_commanded\": {{\"vx_mps\": {:.6}, \"vy_mps\": {:.6}, \"yaw_rps\": {:.6}}}, \"last_observed_available\": {}, \"last_observed\": {{\"vx_mps\": {:.6}, \"vy_mps\": {:.6}, \"yaw_rps\": {:.6}}}, \"tracking_samples\": {}, \"mean_commanded_linear_mps\": {:.6}, \"mean_observed_linear_mps\": {:.6}, \"observed_to_command_ratio\": ",
        bstr(stats.capabilities.stand),
        bstr(stats.capabilities.sit),
        bstr(stats.capabilities.recover),
        bstr(stats.capabilities.damp),
        bstr(stats.body.fresh),
        stats.body.posture.name(),
        bstr(stats.body.velocity_available),
        stats.body.velocity.vx_mps,
        stats.body.velocity.vy_mps,
        stats.body.velocity.yaw_rps,
        bstr(stats.body.odometry_position_available),
        stats.body.odometry_position_m[0],
        stats.body.odometry_position_m[1],
        stats.body.odometry_position_m[2],
        bstr(stats.body.height_available),
        stats.body.height_m,
        bstr(stats.health.fresh),
        bstr(stats.health.healthy),
        stats.health.fault_code,
        json_escape(&stats.health.reason),
        timeout_ms,
        snap.limits.max_linear_mps,
        snap.limits.max_angular_rps,
        velocity.vx_mps,
        velocity.vy_mps,
        velocity.yaw_rps,
        stats.last_motion_command.vx_mps,
        stats.last_motion_command.vy_mps,
        stats.last_motion_command.yaw_rps,
        bstr(stats.last_observed_velocity_available),
        stats.last_observed_velocity.vx_mps,
        stats.last_observed_velocity.vy_mps,
        stats.last_observed_velocity.yaw_rps,
        stats.velocity_tracking_samples,
        mean_commanded_linear,
        mean_observed_linear,
    );
    if stats.velocity_tracking_samples == 0 || mean_commanded_linear <= 1e-9 {
        out.push_str("null");
    } else {
        let _ = write!(out, "{:.6}", mean_observed_linear / mean_commanded_linear);
    }
    out.push_str("},\n  \"telemetry\": {\"roll_deg\": ");
    write_opt_f64(&mut out, stats.body.telemetry.roll_deg);
    out.push_str(", \"pitch_deg\": ");
    write_opt_f64(&mut out, stats.body.telemetry.pitch_deg);
    out.push_str(", \"battery_soc_pct\": ");
    write_opt_f64(&mut out, stats.body.telemetry.battery_soc_pct);
    out.push_str(", \"battery_voltage_v\": ");
    write_opt_f64(&mut out, stats.body.telemetry.battery_voltage_v);
    out.push_str(", \"battery_current_a\": ");
    write_opt_f64(&mut out, stats.body.telemetry.battery_current_a);
    out.push_str(", \"max_motor_temp_c\": ");
    write_opt_f64(&mut out, stats.body.telemetry.max_motor_temp_c);
    out.push_str(", \"hw_estop_active\": ");
    write_opt_bool(&mut out, stats.body.telemetry.hw_estop_active);
    out.push_str(", \"fault_recoverable\": ");
    write_opt_bool(&mut out, stats.body.telemetry.fault_recoverable);
    out.push_str("},\n");
    write_motion_run(&mut out, "active_motion_run", &stats.current_motion_run);
    out.push_str(",\n");
    write_motion_run(
        &mut out,
        "last_completed_motion_run",
        &stats.last_completed_motion_run,
    );
    let _ = write!(
        out,
        ",\n  \"last_reason\": \"{}\",\n  \"last_output_kind\": \"{}\",\n  \"last_freshness_reason\": \"{}\",\n  \"last_error\": \"{}\",\n  \"last_receive_s\": {:.6},\n  \"last_send_s\": {:.6},\n  \"zero_output\": {},\n  \"counters\": {{\n    \"dds_samples\": {},\n    \"received\": {},\n    \"accepted\": {},\n    \"rejected_frame\": {},\n    \"rejected_nonfinite\": {},\n    \"watchdog_stops\": {},\n    \"invalid_stops\": {},\n    \"backend_calls\": {},\n    \"backend_errors\": {},\n    \"commands_sent\": {},\n    \"zeros_sent\": {},\n    \"command_rejections\": {},\n    \"lease_refreshes\": {},\n    \"lease_rejections\": {},\n    \"cmd_vel_writer_faults\": {},\n    \"freshness_accepted\": {},\n    \"freshness_rejected\": {},\n    \"freshness_boot_mismatch\": {},\n    \"freshness_producer_boot_missing\": {},\n    \"freshness_future\": {},\n    \"freshness_expired\": {}\n  }}\n}}\n",
        json_escape(&stats.last_reason),
        json_escape(&stats.last_output_kind),
        json_escape(&stats.last_freshness_reason),
        json_escape(&stats.last_error),
        stats.last_receive_s,
        stats.last_send_s,
        bstr(stats.zero_output),
        stats.dds_samples,
        counts.received,
        counts.accepted,
        counts.rejected_frame,
        counts.rejected_nonfinite,
        counts.watchdog_stops,
        counts.invalid_stops,
        stats.backend_calls,
        stats.backend_errors,
        stats.commands_sent,
        stats.zeros_sent,
        stats.command_rejections,
        stats.lease_refreshes,
        stats.lease_rejections,
        stats.cmd_vel_writer_faults,
        stats.freshness_accepted,
        stats.freshness_rejected,
        stats.freshness_boot_mismatch,
        stats.freshness_producer_boot_missing,
        stats.freshness_future,
        stats.freshness_expired,
    );
    out
}

pub fn write_status_file(status_file: &str, snap: &StatusSnapshot<'_>) -> Result<(), MotionError> {
    if status_file.is_empty() {
        return Ok(());
    }
    let path = Path::new(status_file);
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| {
                MotionError::io(format!(
                    "lingtu_driver: cannot create status directory {}: {e}",
                    parent.display()
                ))
            })?;
        }
    }
    let tmp = format!("{status_file}.tmp");
    let json = format_status_json(snap);
    fs::write(&tmp, json.as_bytes()).map_err(|_| {
        MotionError::io(format!("lingtu_driver: cannot open status file {tmp}"))
    })?;
    if fs::rename(&tmp, path).is_err() {
        let _ = fs::remove_file(path);
        fs::rename(&tmp, path).map_err(|e| {
            MotionError::io(format!(
                "lingtu_driver: cannot publish status file {}: {e}",
                path.display()
            ))
        })?;
    }
    Ok(())
}
