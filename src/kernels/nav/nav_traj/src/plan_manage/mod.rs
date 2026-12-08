//! Pure-Rust SCAN plan-management, seeding, exact-boundary retiming, closed-loop
//! reference tracking, and deceleration/rebound helpers.
//!
//! Pure safe Rust (`#![forbid(unsafe_code)]`, `std`-only). Preserves 100% of C++
//! `seed.cpp`, `retiming.cpp`, `closed_loop_controller.cpp`, and `planner_manager.cpp`
//! semantics (including chord-clear bend selection, dead-end retreat guard, and
//! 16-pass exact-boundary retiming).

use lingtu_nav_geom::bspline::{self, LtScanDynamicViolation};
use crate::bspline_opt::LtScanOptSolveOutput;

mod controller;
mod rebound;
mod retime;
mod seeds;
#[cfg(test)]
mod tests;

pub use controller::ClosedLoopControllerCore;
pub use rebound::{
    build_decelerate_bspline, check_deadend_retreat, check_motion_intent_reverses,
    rebound_cont_seed, rebound_poly_seed, search_pool_size, subdivide_waypoints,
    ReboundContSeedOutcome,
};
pub use retime::{reparam_bspline_3d, retime_trajectory};
pub use seeds::{
    apply_linear_z_reference, apply_reference_seed, bounded_velocity_seed, reference_durations,
    ReferenceSeedOutcome,
};

pub const LT_SCAN_RETIME_STAGE_NONE: i32 = 0;
pub const LT_SCAN_RETIME_STAGE_REFINE_OPT: i32 = 1;
pub const LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY: i32 = 2;
pub const LT_SCAN_RETIME_STAGE_RETIMED_COLLISION: i32 = 3;

pub const LT_SCAN_RETIME_REASON_NONE: i32 = 0;
pub const LT_SCAN_RETIME_REASON_DYNAMIC_LIMITS_AFTER_RETIMING: i32 = 1;
pub const LT_SCAN_RETIME_REASON_SPEED_LIMIT_EXCEEDED: i32 = 2;
pub const LT_SCAN_RETIME_REASON_ACC_LIMIT_EXCEEDED: i32 = 3;

const CONTROLLER_MAX_YAW_RATE_LIMIT: f64 = 1.0;

pub fn retime_stage_cstr(code: i32) -> &'static [u8] {
    match code {
        LT_SCAN_RETIME_STAGE_REFINE_OPT => b"refine_optimization\0",
        LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY => b"dynamic_feasibility\0",
        LT_SCAN_RETIME_STAGE_RETIMED_COLLISION => b"retimed_collision_validation\0",
        _ => b"\0",
    }
}

pub fn retime_reason_cstr(code: i32) -> &'static [u8] {
    match code {
        LT_SCAN_RETIME_REASON_DYNAMIC_LIMITS_AFTER_RETIMING => b"dynamic_limits_after_retiming\0",
        LT_SCAN_RETIME_REASON_SPEED_LIMIT_EXCEEDED => b"speed_limit_exceeded\0",
        LT_SCAN_RETIME_REASON_ACC_LIMIT_EXCEEDED => b"acceleration_limit_exceeded\0",
        _ => b"\0",
    }
}

#[inline(always)]
fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline(always)]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline(always)]
fn scale3(v: [f64; 3], s: f64) -> [f64; 3] {
    [v[0] * s, v[1] * s, v[2] * s]
}

#[inline(always)]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline(always)]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline(always)]
fn sq_norm3(v: [f64; 3]) -> f64 {
    v[0] * v[0] + v[1] * v[1] + v[2] * v[2]
}

#[inline(always)]
fn norm3(v: [f64; 3]) -> f64 {
    sq_norm3(v).sqrt()
}

#[inline(always)]
fn normalize3(v: [f64; 3]) -> [f64; 3] {
    let n = norm3(v);
    if n > 0.0 {
        [v[0] / n, v[1] / n, v[2] / n]
    } else {
        [0.0; 3]
    }
}

#[inline(always)]
fn norm2(x: f64, y: f64) -> f64 {
    (x * x + y * y).sqrt()
}

#[inline(always)]
fn finite3(v: [f64; 3]) -> bool {
    v[0].is_finite() && v[1].is_finite() && v[2].is_finite()
}

#[inline]
fn speed_ratio_3d(
    vel: [f64; 3],
    max_vel: f64,
    max_body_vx: f64,
    max_body_vy: f64,
    body_yaw: Option<f64>,
) -> f64 {
    let mut ratio = norm3(vel) / max_vel;
    if let Some(yaw) = body_yaw {
        if max_body_vx > 0.0 && max_body_vy > 0.0 {
            let c = yaw.cos();
            let s = yaw.sin();
            let body_vx = c * vel[0] + s * vel[1];
            let body_vy = -s * vel[0] + c * vel[1];
            ratio = ratio
                .max(body_vx.abs() / max_body_vx)
                .max(body_vy.abs() / max_body_vy);
        }
    }
    ratio
}

#[inline]
fn build_uniform_cubic_knots(cols: usize, interval: f64) -> Vec<f64> {
    let n = cols + 4;
    let mut knots = Vec::with_capacity(n);
    for i in 0..n {
        knots.push(((i as isize) - 3) as f64 * interval);
    }
    knots
}

// ============================================================================
// C ABI Structs (ABI v6)
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtScanBoundedSeedInput {
    pub max_vel: f64,
    pub max_acc: f64,
    pub max_jerk: f64,
    pub start: [f64; 3],
    pub start_vel: [f64; 3],
    pub start_acc: [f64; 3],
    pub target: [f64; 3],
    pub target_vel: [f64; 3],
    pub interval_in: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtScanBoundedSeedOutput {
    pub segment_count: u32,
    pub segment_times: [f64; 3],
    pub segment_coeffs: [f64; 54],
    pub duration: f64,
    pub interval: f64,
}

impl Default for LtScanBoundedSeedOutput {
    fn default() -> Self {
        Self {
            segment_count: 0,
            segment_times: [0.0; 3],
            segment_coeffs: [0.0; 54],
            duration: 0.0,
            interval: 0.0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanRefSeedInput {
    pub seed_points_xyz: *const f64,
    pub seed_point_count: usize,
    pub planar_ref_xyz: *const f64,
    pub planar_ref_count: usize,
    pub guide_samples_xyz: *const f64,
    pub guide_sample_count: usize,
    pub start: [f64; 3],
    pub start_vel: [f64; 3],
    pub target: [f64; 3],
    pub spacing: f64,
    pub has_planar_ref: u8,
    pub random_retry: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanRetimeInput {
    pub start_pt: [f64; 3],
    pub target_pt: [f64; 3],
    pub start_end_derivs: [f64; 12],
    pub max_vel: f64,
    pub max_acc: f64,
    pub vel_tolerance: f64,
    pub acc_tolerance: f64,
    pub feasibility_tolerance: f64,
    pub max_body_vx: f64,
    pub max_body_vy: f64,
    pub body_yaw: f64,
    pub has_body_yaw: u8,
    pub preserve_boundary: u8,
    pub opt_order: i32,
    pub opt_max_vel: f64,
    pub opt_max_acc: f64,
    pub opt_lambda1: f64,
    pub opt_lambda3: f64,
    pub opt_lambda4: f64,
    pub opt_heading_preview_time_s: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanRetimeOutput {
    pub success: u8,
    pub out_cols: usize,
    pub out_interval: f64,
    pub stage_code: i32,
    pub retime_reason_code: i32,
    pub has_opt_output: u8,
    pub opt_output: LtScanOptSolveOutput,
    pub has_candidate: u8,
    pub candidate_interval_s: f64,
    pub dynamic_violation: LtScanDynamicViolation,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtScanControllerParams {
    pub time_forward: f64,
    pub heading_error_threshold: f64,
    pub position_gain: f64,
    pub yaw_gain: f64,
    pub max_linear_speed: f64,
    pub max_vx: f64,
    pub max_vy: f64,
    pub max_yaw_rate: f64,
    pub finish_distance: f64,
}

impl Default for LtScanControllerParams {
    fn default() -> Self {
        Self {
            time_forward: 0.8,
            heading_error_threshold: 0.8,
            position_gain: 0.8,
            yaw_gain: 1.5,
            max_linear_speed: 1.0,
            max_vx: 1.0,
            max_vy: 1.0,
            max_yaw_rate: 0.8,
            finish_distance: 0.15,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanControllerState {
    pub position: [f64; 3],
    pub yaw: f64,
    pub now_s: f64,
    pub desired_heading: f64,
    pub desired_yaw_rate: f64,
    pub has_desired_heading: u8,
    pub has_desired_yaw_rate: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanControllerOutput {
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
    pub yaw_error: f64,
    pub end_distance: f64,
    pub execution_time_s: f64,
    pub duration_s: f64,
    pub position_error_m: f64,
    pub execution_frozen: u8,
    pub finished: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtScanReboundPolySeedInput {
    pub start_pt: [f64; 3],
    pub start_vel: [f64; 3],
    pub start_acc: [f64; 3],
    pub target_pt: [f64; 3],
    pub target_vel: [f64; 3],
    pub max_vel: f64,
    pub max_acc: f64,
    pub max_jerk: f64,
    pub ctrl_pt_dist: f64,
    pub initial_ts: f64,
    pub rand_h: f64,
    pub rand_v: f64,
    pub continuous_failures_count: i32,
    pub preserve_boundary: u8,
    pub random_poly_traj: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanReboundContSeedInput {
    pub pos_view: bspline::LtScanBsplineView,
    pub vel_view: bspline::LtScanBsplineView,
    pub acc_view: bspline::LtScanBsplineView,
    pub t_cur: f64,
    pub duration: f64,
    pub ts: f64,
    pub target_pt: [f64; 3],
    pub target_vel: [f64; 3],
    pub max_vel: f64,
    pub ctrl_pt_dist: f64,
    pub planning_horizon: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanDecelerateInput {
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    pub acceleration: [f64; 3],
    pub cruise_time_s: f64,
    pub max_vel: f64,
    pub max_acc: f64,
    pub max_jerk: f64,
    pub max_body_vx: f64,
    pub max_body_vy: f64,
    pub body_yaw: f64,
    pub has_body_yaw: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanDecelerateOutput {
    pub cols: usize,
    pub interval: f64,
    pub transition_end_s: f64,
}

