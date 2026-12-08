use lingtu_nav_geom::scan_grid::ScanGridView;

use super::{linear_speed, LtNavTwist, DIRECT_YAW_MAX_GAP_S};

pub const LT_SAFETY_REASON_IDLE: i32 = 0;
pub const LT_SAFETY_REASON_ACCEPTED: i32 = 1;
pub const LT_SAFETY_REASON_LIMITED: i32 = 2;
pub const LT_SAFETY_REASON_BELOW_MIN_MOTION: i32 = 3;
pub const LT_SAFETY_REASON_BRAKE_BLOCKED: i32 = 4;
pub const LT_SAFETY_REASON_CMD_BLOCKED: i32 = 5;
pub const LT_SAFETY_REASON_CMD_LIMITED: i32 = 6;
pub const LT_SAFETY_REASON_ZERO: i32 = 7;
pub const LT_SAFETY_REASON_RECOVERY_MARGIN_ESCAPE: i32 = 8;

pub fn cmd_safety_reason_cstr(code: i32) -> &'static [u8] {
    match code {
        LT_SAFETY_REASON_IDLE => b"idle\0",
        LT_SAFETY_REASON_ACCEPTED => b"accepted\0",
        LT_SAFETY_REASON_LIMITED => b"limited\0",
        LT_SAFETY_REASON_BELOW_MIN_MOTION => b"below_min_motion\0",
        LT_SAFETY_REASON_BRAKE_BLOCKED => b"brake_blocked\0",
        LT_SAFETY_REASON_CMD_BLOCKED => b"cmd_blocked\0",
        LT_SAFETY_REASON_CMD_LIMITED => b"cmd_limited\0",
        LT_SAFETY_REASON_ZERO => b"zero\0",
        LT_SAFETY_REASON_RECOVERY_MARGIN_ESCAPE => b"recovery_margin_escape\0",
        _ => b"unknown\0",
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtNavCmdSafetyConfig {
    pub max_speed_mps: f64,
    pub max_yaw_rate: f64,
    pub min_motion_speed_mps: f64,
    pub max_vx_mps: f64,
    pub max_vy_mps: f64,
}

impl Default for LtNavCmdSafetyConfig {
    fn default() -> Self {
        Self {
            max_speed_mps: 1.0,
            max_yaw_rate: 1.0,
            min_motion_speed_mps: 0.03,
            max_vx_mps: f64::INFINITY,
            max_vy_mps: f64::INFINITY,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtNavCmdSafetyDecision {
    pub cmd: LtNavTwist,
    pub obstacle_distance_m: f64,
    pub traversability_cost: f64,
    pub reason_code: i32,
    pub should_publish: u8,
    pub stopped: u8,
    pub slowed: u8,
    pub limited: u8,
}

impl Default for LtNavCmdSafetyDecision {
    fn default() -> Self {
        Self {
            cmd: LtNavTwist::default(),
            obstacle_distance_m: -1.0,
            traversability_cost: -1.0,
            reason_code: LT_SAFETY_REASON_IDLE,
            should_publish: 0,
            stopped: 0,
            slowed: 0,
            limited: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFinalSafetyParams {
    pub active_max_speed_mps: f64,
    pub teleop_cmd_max_age_s: f64,
    pub tick_hz: f64,
    pub smoother_x_decel: f64,
    pub smoother_y_decel: f64,
    pub is_autonomy: u8,
    pub has_route: u8,
    pub operator_takeover: u8,
    pub is_scan_backend: u8,
    pub check_obstacle: u8,
    pub has_no_go_regions: u8,
    pub manual_mode: u8,
    pub teleop_local_planner: u8,
}

#[inline(always)]
fn clamp_symmetric(val: f64, limit: f64) -> f64 {
    if limit.is_finite() {
        if limit >= 0.0 {
            val.clamp(-limit, limit)
        } else {
            0.0
        }
    } else if limit.is_sign_positive() {
        val
    } else {
        0.0
    }
}

pub fn evaluate_command_safety(
    cfg: &LtNavCmdSafetyConfig,
    raw_request: LtNavTwist,
) -> LtNavCmdSafetyDecision {
    if !raw_request.vx.is_finite()
        || !raw_request.vy.is_finite()
        || !raw_request.wz.is_finite()
    {
        return LtNavCmdSafetyDecision {
            should_publish: 1,
            limited: 1,
            stopped: 1,
            reason_code: LT_SAFETY_REASON_CMD_BLOCKED,
            cmd: LtNavTwist::default(),
            ..LtNavCmdSafetyDecision::default()
        };
    }
    let mut decision = LtNavCmdSafetyDecision {
        should_publish: 1,
        cmd: raw_request,
        ..LtNavCmdSafetyDecision::default()
    };
    decision.cmd.vx = clamp_symmetric(decision.cmd.vx, cfg.max_vx_mps);
    decision.cmd.vy = clamp_symmetric(decision.cmd.vy, cfg.max_vy_mps);
    let mut limited = decision.cmd.vx != raw_request.vx || decision.cmd.vy != raw_request.vy;

    let speed = linear_speed(decision.cmd);
    if speed > cfg.max_speed_mps && speed > 1e-6 {
        let s = cfg.max_speed_mps / speed;
        decision.cmd.vx *= s;
        decision.cmd.vy *= s;
        limited = true;
    }
    let clamped_wz = clamp_symmetric(decision.cmd.wz, cfg.max_yaw_rate);
    if clamped_wz != decision.cmd.wz {
        decision.cmd.wz = clamped_wz;
        limited = true;
    }

    let limited_speed = linear_speed(decision.cmd);
    let single_axis_budget = cfg.max_speed_mps.min(cfg.max_vx_mps).min(cfg.max_vy_mps);
    if cfg.min_motion_speed_mps <= single_axis_budget
        && limited_speed > 1e-9
        && limited_speed < cfg.min_motion_speed_mps
    {
        decision.cmd.vx = 0.0;
        decision.cmd.vy = 0.0;
        let stopped = decision.cmd.wz.abs() < 1e-4;
        decision.stopped = u8::from(stopped);
        decision.limited = 1;
        decision.reason_code = if stopped {
            LT_SAFETY_REASON_BELOW_MIN_MOTION
        } else {
            LT_SAFETY_REASON_LIMITED
        };
        return decision;
    }

    decision.limited = u8::from(limited);
    decision.reason_code = if limited {
        LT_SAFETY_REASON_LIMITED
    } else {
        LT_SAFETY_REASON_ACCEPTED
    };
    decision
}

pub fn prepare_final_safety(
    params: &LtNavFinalSafetyParams,
    base_safety: &LtNavCmdSafetyConfig,
    command: LtNavTwist,
) -> (LtNavCmdSafetyDecision, bool, f64, f64) {
    let mut safety = *base_safety;
    if params.is_autonomy != 0 && params.has_route != 0 && params.operator_takeover == 0 {
        safety.max_speed_mps = safety.max_speed_mps.min(params.active_max_speed_mps);
    }
    let decision = evaluate_command_safety(&safety, command);
    let skip_braking = decision.stopped != 0
        || (params.is_autonomy != 0 && params.operator_takeover == 0)
        || params.is_scan_backend == 0
        || (params.check_obstacle == 0 && params.has_no_go_regions == 0)
        || params.manual_mode != 0
        || (params.is_autonomy == 0 && params.teleop_local_planner == 0);
    let linear_decel = params.smoother_x_decel.min(params.smoother_y_decel);
    let tick_dt = if params.tick_hz > 0.0 {
        1.0 / params.tick_hz
    } else {
        0.0
    };
    let reaction_s = params.teleop_cmd_max_age_s.max(tick_dt);
    (decision, !skip_braking, reaction_s, linear_decel)
}

pub fn apply_braking_scale(
    decision: &mut LtNavCmdSafetyDecision,
    measured_blocked: bool,
    braking_scale: f64,
) {
    let effective_scale = if measured_blocked { 0.0 } else { braking_scale };
    if effective_scale <= 0.0 {
        decision.cmd = LtNavTwist::default();
        decision.stopped = 1;
        decision.limited = 1;
        decision.reason_code = if measured_blocked {
            LT_SAFETY_REASON_BRAKE_BLOCKED
        } else {
            LT_SAFETY_REASON_CMD_BLOCKED
        };
    } else if effective_scale < 1.0 {
        decision.cmd.vx *= effective_scale;
        decision.cmd.vy *= effective_scale;
        decision.cmd.wz *= effective_scale;
        decision.slowed = 1;
        decision.limited = 1;
        decision.reason_code = LT_SAFETY_REASON_CMD_LIMITED;
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFinalEvalInput {
    pub params: LtNavFinalSafetyParams,
    pub base_safety: LtNavCmdSafetyConfig,
    pub command: LtNavTwist,
    pub measured: LtNavTwist,
    pub pose_pos: [f64; 3],
    pub pose_yaw: f64,
    pub yaw_decel: f64,
    pub recovery_translation_speed_mps: f64,
    pub has_pose: u8,
    pub measured_velocity_valid: u8,
    pub recovery_escaping: u8,
    pub _pad: [u8; 5],
}

fn try_recovery_margin_escape(
    input: &LtNavFinalEvalInput,
    grid: &ScanGridView<'_>,
    raw_decision: &LtNavCmdSafetyDecision,
    reaction: f64,
    deceleration: f64,
) -> Option<LtNavCmdSafetyDecision> {
    if input.has_pose == 0 || !grid.grid.valid() {
        return None;
    }
    let mut escape_cmd = raw_decision.cmd;
    let raw_speed = linear_speed(escape_cmd);
    if raw_speed <= 1e-6 || escape_cmd.wz.abs() > 1e-6 {
        return None;
    }
    let max_escape_speed = input.recovery_translation_speed_mps;
    if !max_escape_speed.is_finite() || max_escape_speed <= 0.0 {
        return None;
    }
    let mut escape_slowed = false;
    let mut escape_speed = raw_speed;
    if raw_speed > max_escape_speed {
        let scale = max_escape_speed / raw_speed;
        escape_cmd.vx *= scale;
        escape_cmd.vy *= scale;
        escape_speed = max_escape_speed;
        escape_slowed = true;
    }
    let measured_speed = if input.measured_velocity_valid != 0 {
        linear_speed(input.measured)
    } else {
        0.0
    };
    let near_stationary = input.measured_velocity_valid == 0
        || (measured_speed <= 0.10 && input.measured.wz.abs() <= 0.15);
    let aligned_dot = if measured_speed > 1e-6 && escape_speed > 1e-6 {
        (input.measured.vx * escape_cmd.vx + input.measured.vy * escape_cmd.vy)
            / (measured_speed * escape_speed)
    } else {
        0.0
    };
    let aligned_escape = input.measured_velocity_valid != 0
        && measured_speed <= max_escape_speed + 0.10
        && input.measured.wz.abs() <= 0.15
        && aligned_dot >= 0.85;
    if !near_stationary && !aligned_escape {
        return None;
    }
    let check_speed = escape_speed.max(measured_speed);
    let stop_time = if deceleration.is_finite() && deceleration > 0.0 {
        check_speed / deceleration
    } else {
        0.0
    };
    if check_speed * (reaction + 0.5 * stop_time) > 0.48 {
        return None;
    }
    let proj_dist = (check_speed * (reaction + stop_time)).clamp(0.20, 0.48);
    let c = input.pose_yaw.cos();
    let s = input.pose_yaw.sin();
    let world_vx = c * escape_cmd.vx - s * escape_cmd.vy;
    let world_vy = s * escape_cmd.vx + c * escape_cmd.vy;
    let step_scale = proj_dist / escape_speed;
    let projected_end = [
        input.pose_pos[0] + world_vx * step_scale,
        input.pose_pos[1] + world_vy * step_scale,
        input.pose_pos[2],
    ];
    if !grid.boundary_departure_free(input.pose_pos, input.pose_yaw, projected_end)
        || grid.cylinder_occupancy(projected_end, input.pose_yaw) != 0
    {
        return None;
    }
    let mut allowed = *raw_decision;
    allowed.cmd = escape_cmd;
    allowed.stopped = 0;
    allowed.slowed = u8::from(allowed.slowed != 0 || escape_slowed);
    allowed.limited = u8::from(allowed.limited != 0 || escape_slowed);
    allowed.reason_code = LT_SAFETY_REASON_RECOVERY_MARGIN_ESCAPE;
    Some(allowed)
}

/// Complete final-control safety evaluation including recovery translation
/// 3D braking and strict margin-departure escape validation.
pub fn evaluate_final_safety_with_grid(
    input: &LtNavFinalEvalInput,
    grid: Option<&ScanGridView<'_>>,
) -> LtNavCmdSafetyDecision {
    let (mut decision, mut needs_braking, reaction, deceleration) =
        prepare_final_safety(&input.params, &input.base_safety, input.command);
    if input.recovery_escaping != 0
        && decision.stopped == 0
        && input.params.manual_mode == 0
        && input.params.is_scan_backend != 0
        && (input.params.check_obstacle != 0 || input.params.has_no_go_regions != 0)
        && (linear_speed(decision.cmd) > 1e-6 || decision.cmd.wz.abs() > 1e-6)
    {
        needs_braking = true;
    }
    if !needs_braking {
        return decision;
    }
    let Some(g) = grid else {
        apply_braking_scale(&mut decision, true, 0.0);
        return decision;
    };
    const MEASURED_SWAY_LINEAR_MPS: f64 = 0.06;
    const MEASURED_SWAY_YAW_RPS: f64 = 0.12;
    let measured_moving = linear_speed(input.measured) > MEASURED_SWAY_LINEAR_MPS
        || input.measured.wz.abs() > MEASURED_SWAY_YAW_RPS;
    let measured_blocked = input.has_pose == 0
        || g.cylinder_occupancy(input.pose_pos, input.pose_yaw) != 0
        || (input.measured_velocity_valid != 0
            && measured_moving
            && g.braking_occupancy(
                input.pose_pos,
                input.pose_yaw,
                input.measured.vx,
                input.measured.vy,
                input.measured.wz,
                reaction,
                deceleration,
                input.yaw_decel,
            ) != 0);
    let braking_scale = if measured_blocked {
        0.0
    } else {
        g.braking_scale(
            input.pose_pos,
            input.pose_yaw,
            decision.cmd.vx,
            decision.cmd.vy,
            decision.cmd.wz,
            reaction,
            deceleration,
            input.yaw_decel,
        )
    };
    if input.recovery_escaping != 0 && (measured_blocked || braking_scale <= 0.0) {
        if let Some(escaped) =
            try_recovery_margin_escape(input, g, &decision, reaction, deceleration)
        {
            return escaped;
        }
    }
    let cmd_linear = linear_speed(decision.cmd);
    let min_lin = input.base_safety.min_motion_speed_mps.max(0.03);
    if !measured_blocked
        && cmd_linear > 1e-6
        && braking_scale < 1.0
        && (braking_scale <= 0.0 || cmd_linear * braking_scale < min_lin)
    {
        if decision.cmd.wz.abs() > 0.05 {
            let turn_scale = g.braking_scale(
                input.pose_pos,
                input.pose_yaw,
                0.0,
                0.0,
                decision.cmd.wz,
                reaction,
                deceleration,
                input.yaw_decel,
            );
            if turn_scale > 0.0 {
                decision.cmd.vx = 0.0;
                decision.cmd.vy = 0.0;
                decision.cmd.wz *= turn_scale;
                decision.stopped = 0;
                decision.slowed = 1;
                decision.limited = 1;
                decision.reason_code = LT_SAFETY_REASON_CMD_LIMITED;
                return decision;
            }
        }
        apply_braking_scale(&mut decision, false, 0.0);
        return decision;
    }
    apply_braking_scale(&mut decision, measured_blocked, braking_scale);
    decision
}

pub fn clamp_direct_yaw(
    shaped_wz: f64,
    candidate_raw: LtNavTwist,
    direct_yaw_accel_rad_s2: f64,
    applied_yaw_rate: f64,
    has_applied_stamp: bool,
    applied_yaw_stamp_s: f64,
    now_s: f64,
    nominal_dt_s: f64,
) -> (f64, bool) {
    if direct_yaw_accel_rad_s2 <= 0.0
        || linear_speed(candidate_raw) > 1e-6
        || candidate_raw.wz.abs() <= 1e-6
    {
        return (shaped_wz, false);
    }
    let mut dt = if has_applied_stamp {
        now_s - applied_yaw_stamp_s
    } else {
        nominal_dt_s
    };
    if !dt.is_finite() || !(0.0..=DIRECT_YAW_MAX_GAP_S).contains(&dt) {
        dt = 0.0;
    }
    let step = direct_yaw_accel_rad_s2 * dt;
    let clamped = shaped_wz.clamp(applied_yaw_rate - step, applied_yaw_rate + step);
    (clamped, clamped != shaped_wz)
}

