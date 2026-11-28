#![forbid(unsafe_code)]
//! Pure-Rust SCAN plan-management, seeding, exact-boundary retiming, closed-loop
//! reference tracking, and deceleration/rebound helpers.
//!
//! Pure safe Rust (`#![forbid(unsafe_code)]`, `std`-only). Preserves 100% of C++
//! `seed.cpp`, `retiming.cpp`, `closed_loop_controller.cpp`, and `planner_manager.cpp`
//! semantics (including chord-clear bend selection, dead-end retreat guard, and
//! 16-pass exact-boundary retiming).

use std::f64::consts::PI;

use crate::bspline::{self, LtScanDynamicViolation};
use crate::bspline_opt::{
    self, LtScanOptSolveOutput, OptWorkspace, LT_SCAN_OPT_REASON_COLLISION_AFTER_REFINE,
};
use crate::poly_traj::{self, QuinticPolyTraj};
use crate::scan_grid::ScanGridView;
use crate::LtScanGridHandle;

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
    pub grid_handle: *const LtScanGridHandle,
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
    pub grid_handle: *const LtScanGridHandle,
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
    pub grid_handle: *const LtScanGridHandle,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanDecelerateOutput {
    pub cols: usize,
    pub interval: f64,
    pub transition_end_s: f64,
}

// ============================================================================
// Seed Construction (`seed.cpp`)
// ============================================================================

/// Trapezoidal velocity-profile segment durations along a 3D polyline.
pub fn reference_durations(
    points: &[[f64; 3]],
    start_vel: [f64; 3],
    end_vel: [f64; 3],
    max_vel: f64,
    max_acc: f64,
    times_out: &mut [f64],
) -> bool {
    let count = points.len();
    if count < 2 || times_out.len() < count - 1 {
        return false;
    }
    let segs = count - 1;
    let mut distance = vec![0.0_f64; segs];
    for i in 0..segs {
        distance[i] = norm3(sub3(points[i + 1], points[i]));
    }
    let mut speed = vec![max_vel; count];
    speed[0] = max_vel.min(norm3(start_vel));
    speed[count - 1] = max_vel.min(norm3(end_vel));

    for i in 1..count {
        let reachable = (speed[i - 1] * speed[i - 1] + 2.0 * max_acc * distance[i - 1]).sqrt();
        speed[i] = speed[i].min(reachable);
    }
    for i in (1..count).rev() {
        let reachable = (speed[i] * speed[i] + 2.0 * max_acc * distance[i - 1]).sqrt();
        speed[i - 1] = speed[i - 1].min(reachable);
    }

    for i in 0..segs {
        let peak = max_vel.min(
            (max_acc * distance[i] + 0.5 * (speed[i] * speed[i] + speed[i + 1] * speed[i + 1]))
                .sqrt(),
        );
        let ramps =
            (2.0 * peak * peak - speed[i] * speed[i] - speed[i + 1] * speed[i + 1]) / (2.0 * max_acc);
        let mut t = (2.0 * peak - speed[i] - speed[i + 1]) / max_acc
            + (distance[i] - ramps).max(0.0) / max_vel;
        let nominal = distance[i] / max_vel
            * (if i == 0 { 2.0 } else { 1.0 })
            * (if i + 2 == count { 2.0 } else { 1.0 });
        t = t.max(nominal);
        times_out[i] = t;
    }
    true
}

/// 64-iteration fixed-point ramp + cruise bounded-velocity quintic seed.
pub fn bounded_velocity_seed(
    input: &LtScanBoundedSeedInput,
) -> Option<(LtScanBoundedSeedOutput, QuinticPolyTraj)> {
    let speed = input.max_vel;
    if sq_norm3(input.start_acc) != 0.0
        || norm3(input.start_vel) > speed + 1e-9
        || norm3(input.target_vel) > speed + 1e-9
    {
        return None;
    }

    let ramp_time = |velocity: [f64; 3], cruise_velocity: [f64; 3]| -> f64 {
        let delta = norm3(sub3(cruise_velocity, velocity));
        if delta <= 1e-9 {
            return 0.0;
        }
        (1.5 * delta / input.max_acc).max((6.0 * delta / input.max_jerk).sqrt())
    };

    let mut cruise_velocity = scale3(normalize3(sub3(input.target, input.start)), speed);
    let mut accelerate_time = 0.0_f64;
    let mut brake_time = 0.0_f64;
    let mut cruise_displacement = [0.0_f64; 3];
    let mut converged = false;

    for _ in 0..64 {
        accelerate_time = ramp_time(input.start_vel, cruise_velocity);
        brake_time = ramp_time(input.target_vel, cruise_velocity);
        cruise_displacement = sub3(
            sub3(
                sub3(input.target, input.start),
                scale3(input.start_vel, 0.5 * accelerate_time),
            ),
            scale3(input.target_vel, 0.5 * brake_time),
        );
        if norm3(cruise_displacement) <= 0.5 * speed * (accelerate_time + brake_time) {
            return None;
        }
        let next_velocity = scale3(normalize3(cruise_displacement), speed);
        if norm3(sub3(next_velocity, cruise_velocity)) <= 1e-9 {
            cruise_velocity = next_velocity;
            converged = true;
            break;
        }
        cruise_velocity = scale3(normalize3(add3(cruise_velocity, next_velocity)), speed);
    }
    if !converged {
        return None;
    }

    let cruise_equivalent_time = norm3(cruise_displacement) / speed;
    let cruise_time = cruise_equivalent_time - 0.5 * (accelerate_time + brake_time);
    if cruise_time <= 0.0 {
        return None;
    }

    let cruise_start = add3(
        input.start,
        scale3(add3(input.start_vel, cruise_velocity), 0.5 * accelerate_time),
    );
    let cruise_end = sub3(
        input.target,
        scale3(add3(cruise_velocity, input.target_vel), 0.5 * brake_time),
    );

    let mut out = LtScanBoundedSeedOutput::default();
    let mut traj = QuinticPolyTraj::default();

    let mut append = |p0: [f64; 3], v0: [f64; 3], p1: [f64; 3], v1: [f64; 3], time: f64| {
        if time == 0.0 {
            return;
        }
        let c = poly_traj::compute_quintic_coeffs(p0, v0, [0.0; 3], p1, v1, [0.0; 3], time);
        let idx = out.segment_count as usize;
        if idx < 3 {
            out.segment_times[idx] = time;
            let base = idx * 18;
            for axis in 0..3 {
                out.segment_coeffs[base + axis * 6..base + (axis + 1) * 6]
                    .copy_from_slice(&c[axis]);
            }
            out.segment_count += 1;
        }
        traj.push_segment(c, time);
    };

    append(
        input.start,
        input.start_vel,
        cruise_start,
        cruise_velocity,
        accelerate_time,
    );
    append(
        cruise_start,
        cruise_velocity,
        cruise_end,
        cruise_velocity,
        cruise_time,
    );
    append(
        cruise_end,
        cruise_velocity,
        input.target,
        input.target_vel,
        brake_time,
    );

    let full_ramp_time =
        (1.5 * speed / input.max_acc).max((6.0 * speed / input.max_jerk).sqrt());
    out.duration = accelerate_time + cruise_time + brake_time;
    out.interval = input.interval_in.min(full_ramp_time / 3.0);
    Some((out, traj))
}

/// Interpolate Z linearly along accumulated XY arc length, pinning endpoints.
pub fn apply_linear_z_reference(points: &mut [[f64; 3]], start_z: f64, target_z: f64) {
    let n = points.len();
    if n == 0 {
        return;
    }
    if n == 1 {
        points[0][2] = start_z;
        return;
    }

    let mut acc_xy = vec![0.0_f64; n];
    for i in 1..n {
        acc_xy[i] = acc_xy[i - 1] + norm2(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1]);
    }
    let total_xy = acc_xy[n - 1];
    let denom = (n - 1) as f64;
    for i in 0..n {
        let ratio = if total_xy > 1e-6 {
            acc_xy[i] / total_xy
        } else {
            (i as f64) / denom
        };
        points[i][2] = start_z + ratio * (target_z - start_z);
    }
    points[0][2] = start_z;
    points[n - 1][2] = target_z;
}

/// Output of `apply_reference_seed`.
pub struct ReferenceSeedOutcome {
    pub applied: bool,
    pub reference_progress: f64,
    pub interval: f64,
    pub points: Vec<[f64; 3]>,
}

/// Exact port of `seed::applyReferenceSeed`, preserving collinear pruning,
/// curvature gating, blocked planar detour rejection, chord-clear bend
/// selection, and 3D progress resampling.
#[allow(clippy::too_many_arguments)]
pub fn apply_reference_seed(
    seed_points: &[[f64; 3]],
    interval_in: f64,
    planar_ref: Option<&[[f64; 3]]>,
    has_planar_ref_ptr: bool,
    guide_samples: &[[f64; 3]],
    start: [f64; 3],
    start_vel: [f64; 3],
    target: [f64; 3],
    spacing: f64,
    grid: Option<&ScanGridView<'_>>,
    random_retry: bool,
    reference_progress_in: f64,
) -> ReferenceSeedOutcome {
    let mut ref_prog = reference_progress_in;
    let reject = |prog: f64| ReferenceSeedOutcome {
        applied: false,
        reference_progress: prog,
        interval: interval_in,
        points: Vec::new(),
    };
    if seed_points.len() < 2 {
        return reject(ref_prog);
    }

    let mut guide: Vec<[f64; 3]> = Vec::new();
    if let Some(pref) = planar_ref.filter(|s| s.len() > 1) {
        let mut progress = vec![0.0_f64; pref.len()];
        for i in 1..progress.len() {
            progress[i] = progress[i - 1] + norm3(sub3(pref[i], pref[i - 1]));
        }
        let project = |point: [f64; 3], minimum: f64| -> (f64, [f64; 3]) {
            let mut result = (minimum, *pref.last().unwrap());
            let mut best = f64::INFINITY;
            for i in 1..progress.len() {
                let span = progress[i] - progress[i - 1];
                if span <= 1e-12 || progress[i] < minimum {
                    continue;
                }
                let direction = sub3(pref[i], pref[i - 1]);
                let lower = ((minimum - progress[i - 1]) / span).clamp(0.0, 1.0);
                let fraction =
                    (dot3(sub3(point, pref[i - 1]), direction) / (span * span)).clamp(lower, 1.0);
                let candidate = add3(pref[i - 1], scale3(direction, fraction));
                let dist_sq = sq_norm3(sub3(candidate, point));
                if dist_sq < best - 1e-12 {
                    best = dist_sq;
                    result = (progress[i - 1] + fraction * span, candidate);
                }
            }
            result
        };
        let first = project(start, ref_prog);
        let last = project(target, first.0);
        if last.0 - first.0 <= 1e-9 {
            return reject(ref_prog);
        }
        ref_prog = first.0;
        guide.push(first.1);
        for i in 1..progress.len() {
            if progress[i] > first.0 + 1e-9 && progress[i] < last.0 - 1e-9 {
                guide.push(pref[i]);
            }
        }
        guide.push(last.1);
    } else {
        if guide_samples.len() < 2 {
            return reject(ref_prog);
        }
        guide.extend_from_slice(guide_samples);
    }

    // Prune collinear interior guide samples.
    let mut count = 0usize;
    for i in 0..guide.len() {
        let point = guide[i];
        if count >= 2 {
            let incoming = sub3(guide[count - 1], guide[count - 2]);
            let outgoing = sub3(point, guide[count - 1]);
            if dot3(incoming, outgoing) > 0.0
                && norm3(cross3(incoming, outgoing)) <= 1e-6 * norm3(incoming) * norm3(outgoing)
            {
                guide[count - 1] = point;
                continue;
            }
        }
        guide[count] = point;
        count += 1;
    }
    guide.truncate(count);
    if guide.len() < 2 {
        return reject(ref_prog);
    }

    let mut guide_length = Vec::with_capacity(guide.len());
    guide_length.push(0.0_f64);
    for i in 1..guide.len() {
        let prev = *guide_length.last().unwrap();
        guide_length.push(prev + norm3(sub3(guide[i], guide[i - 1])));
    }
    let mut length = *guide_length.last().unwrap();
    if length <= 1e-9 {
        return reject(ref_prog);
    }

    let mut curved_z = false;
    let mut curved_xy = false;
    let g_front = guide[0];
    let g_back = guide[guide.len() - 1];
    for i in 1..(guide.len() - 1) {
        let ratio = guide_length[i] / length;
        let interp = add3(scale3(g_front, 1.0 - ratio), scale3(g_back, ratio));
        let dev = sub3(guide[i], interp);
        curved_z = curved_z || dev[2].abs() > 1e-5;
        curved_xy = curved_xy || (has_planar_ref_ptr && norm2(dev[0], dev[1]) > 1e-5);
    }
    if !curved_z && !curved_xy {
        return reject(ref_prog);
    }
    if !curved_z && random_retry {
        return reject(ref_prog);
    }

    // Replace endpoints with exact physical start/target after curvature check.
    let start_proj = guide[0];
    guide[0] = start;
    *guide.last_mut().unwrap() = target;

    // Do not pull an active lateral detour back into a blocked planar reference,
    // or snap sideways into a passed bend when the direct chord is already clear.
    if !curved_z && norm2(start[0] - start_proj[0], start[1] - start_proj[1]) > spacing {
        if let Some(g) = grid {
            for i in 0..(guide.len() - 1) {
                let sx = guide[i + 1][0] - guide[i][0];
                let sy = guide[i + 1][1] - guide[i][1];
                if sx * sx + sy * sy <= 1e-12 {
                    continue;
                }
                let yaw = sy.atan2(sx);
                if g.inflate_occupancy_segment(guide[i], yaw, guide[i + 1], yaw) != 0 {
                    return reject(ref_prog);
                }
            }
        }
        let vel_xy_norm = norm2(start_vel[0], start_vel[1]);
        if vel_xy_norm >= 0.1 && guide.len() >= 3 {
            let vdx = start_vel[0] / vel_xy_norm;
            let vdy = start_vel[1] / vel_xy_norm;
            let rjx = guide[1][0] - start[0];
            let rjy = guide[1][1] - start[1];
            let chx = target[0] - start[0];
            let chy = target[1] - start[1];
            let rjn = norm2(rjx, rjy);
            let chn = norm2(chx, chy);
            if rjn > 1e-6 && chn > 1e-6 {
                let rejoin_cos = (vdx * rjx + vdy * rjy) / rjn;
                let chord_cos = (vdx * chx + vdy * chy) / chn;
                let chord_yaw = chy.atan2(chx);
                if rejoin_cos < 0.8660254
                    && rejoin_cos + 0.05 < chord_cos
                    && grid.map_or(true, |g| {
                        g.inflate_occupancy_segment(start, chord_yaw, target, chord_yaw) == 0
                    })
                {
                    return reject(ref_prog);
                }
            }
        }
    }

    for i in 1..guide.len() {
        guide_length[i] = guide_length[i - 1] + norm3(sub3(guide[i], guide[i - 1]));
    }
    length = *guide_length.last().unwrap();

    let mut seed_length = vec![0.0_f64; seed_points.len()];
    for i in 1..seed_points.len() {
        seed_length[i] = seed_length[i - 1] + norm3(sub3(seed_points[i], seed_points[i - 1]));
    }
    let old_intervals = (seed_points.len() - 1) as i32;
    let intervals = old_intervals.max((length / spacing).ceil() as i32);
    let seed_total = *seed_length.last().unwrap();
    let mut result = Vec::with_capacity((intervals + 1) as usize);
    let mut segment = 0usize;
    for sample in 0..=intervals {
        let phase = (sample as f64) * (old_intervals as f64) / (intervals as f64);
        let seed_idx = ((old_intervals - 1).min(phase as i32)).max(0) as usize;
        let fraction = phase - (seed_idx as f64);
        let progress = if seed_total > 1e-9 {
            ((1.0 - fraction) * seed_length[seed_idx] + fraction * seed_length[seed_idx + 1])
                / seed_total
        } else {
            (sample as f64) / (intervals as f64)
        };
        let distance = progress * length;
        while segment + 2 < guide.len() && guide_length[segment + 1] <= distance {
            segment += 1;
        }
        let span = guide_length[segment + 1] - guide_length[segment];
        let along = if span > 1e-12 {
            (distance - guide_length[segment]) / span
        } else {
            0.0
        };
        let pt = add3(
            scale3(guide[segment], 1.0 - along),
            scale3(guide[segment + 1], along),
        );
        result.push(pt);
    }

    ReferenceSeedOutcome {
        applied: true,
        reference_progress: ref_prog,
        interval: interval_in * (old_intervals as f64) / (intervals as f64),
        points: result,
    }
}

// ============================================================================
// Retiming & Reparameterization (`retiming.cpp`)
// ============================================================================

/// Exact port of `SCANPlannerManager::reparamBspline`.
pub fn reparam_bspline_3d(
    controls: &[f64],
    cols: usize,
    degree: usize,
    knots_in: &[f64],
    start_end_deriv: &[[f64; 3]; 4],
    ratio: f64,
) -> Option<(Vec<f64>, usize, f64)> {
    if cols < 4 || knots_in.len() != cols + degree + 1 {
        return None;
    }
    let seg_num = cols - 3;
    let mut knots = knots_in.to_vec();
    bspline::lengthen_time(&mut knots, ratio);

    let last_knot = cols + degree;
    let (uniform_knots, uniform_step) = bspline::is_uniform_knots(&knots, degree, last_knot);
    let t0 = knots[degree];
    let duration = knots[last_knot - degree] - t0;
    let dt = duration / (seg_num as f64);
    if !duration.is_finite() || !dt.is_finite() || dt <= 0.0 {
        return None;
    }

    let mut point_set = Vec::with_capacity(seg_num + 2);
    let mut time = 0.0_f64;
    let max_samples = seg_num + 64;
    while time <= duration + 1e-4 && point_set.len() < max_samples {
        point_set.push(bspline::evaluate_de_boor_3d(
            controls,
            cols,
            degree,
            last_knot,
            &knots,
            uniform_knots,
            uniform_step,
            time + t0,
        ));
        time += dt;
    }

    let out_cols = point_set.len() + 2;
    let mut ctrl_out = vec![0.0_f64; 3 * out_cols];
    if !bspline::parameterize_to_bspline_3d(dt, &point_set, start_end_deriv, &mut ctrl_out) {
        return None;
    }
    Some((ctrl_out, out_cols, dt))
}

#[allow(clippy::too_many_arguments)]
fn refine_traj_algo(
    controls: &[f64],
    cols: usize,
    knots: &[f64],
    derivs: &[[f64; 3]; 4],
    ratio: f64,
    input: &LtScanRetimeInput,
    grid: Option<&ScanGridView<'_>>,
    ws: &mut OptWorkspace,
) -> Option<(Vec<f64>, usize, f64, LtScanOptSolveOutput)> {
    let (mut ctrl_pts, new_cols, dt) = reparam_bspline_3d(controls, cols, 3, knots, derivs, ratio)?;
    let new_knots = build_uniform_cubic_knots(new_cols, dt);
    let t0 = new_knots[3];
    let duration = new_knots[new_cols] - t0;
    let segs = new_cols.saturating_sub(3);
    if segs == 0 || !duration.is_finite() || duration <= 0.0 {
        return None;
    }
    let t_step = duration / (segs as f64);
    let mut ref_pts = Vec::with_capacity((segs + 2) * 3);
    let mut t = 0.0_f64;
    let max_samples = segs + 64;
    let mut n = 0usize;
    while t < duration + 1e-4 && n < max_samples {
        let p = bspline::evaluate_de_boor_3d(
            &ctrl_pts,
            new_cols,
            3,
            new_cols + 3,
            &new_knots,
            true,
            dt,
            t + t0,
        );
        ref_pts.extend_from_slice(&p);
        t += t_step;
        n += 1;
    }

    let opt_out = bspline_opt::solve_refine(
        &mut ctrl_pts,
        new_cols,
        input.opt_order.max(0) as usize,
        dt,
        input.opt_max_vel,
        input.opt_max_acc,
        input.opt_lambda1,
        input.opt_lambda3,
        input.opt_lambda4,
        input.opt_heading_preview_time_s,
        &ref_pts,
        grid,
        false,
        ws,
    );
    Some((ctrl_pts, new_cols, dt, opt_out))
}

/// Exact port of `SCANPlannerManager::retime` including the 16-pass exact-boundary
/// retiming loop, vertical derivative gate, constrained refinement, and final
/// dynamic/collision verification.
pub fn retime_trajectory(
    input: &LtScanRetimeInput,
    controls_in: &[f64],
    cols_in: usize,
    knots_in: &[f64],
    interval_in: f64,
    grid: Option<&ScanGridView<'_>>,
    ws: &mut OptWorkspace,
) -> (Vec<f64>, LtScanRetimeOutput) {
    let mut pos_controls = controls_in.to_vec();
    let mut pos_cols = cols_in;
    let mut pos_knots = knots_in.to_vec();
    let mut ts = interval_in;
    let mut out = LtScanRetimeOutput {
        out_cols: pos_cols,
        out_interval: ts,
        ..LtScanRetimeOutput::default()
    };

    if pos_cols < 4 || pos_controls.len() != 3 * pos_cols || pos_knots.len() != pos_cols + 4 {
        return (pos_controls, out);
    }

    let derivs = [
        [
            input.start_end_derivs[0],
            input.start_end_derivs[1],
            input.start_end_derivs[2],
        ],
        [
            input.start_end_derivs[3],
            input.start_end_derivs[4],
            input.start_end_derivs[5],
        ],
        [
            input.start_end_derivs[6],
            input.start_end_derivs[7],
            input.start_end_derivs[8],
        ],
        [
            input.start_end_derivs[9],
            input.start_end_derivs[10],
            input.start_end_derivs[11],
        ],
    ];
    let body_yaw = if input.has_body_yaw != 0 {
        Some(input.body_yaw)
    } else {
        None
    };

    let dyn_ratio = |ctrl: &[f64], cols: usize, knots: &[f64], interval: f64| -> f64 {
        bspline::dynamic_time_ratio_3d(
            ctrl,
            cols,
            3,
            cols + 3,
            knots,
            interval,
            input.max_vel,
            input.max_acc,
            input.max_body_vx,
            input.max_body_vy,
            body_yaw,
        )
    };

    let check_dyn = |ctrl: &[f64], cols: usize, knots: &[f64]| -> LtScanDynamicViolation {
        bspline::check_dynamic_feasibility_3d(
            ctrl,
            cols,
            3,
            cols + 3,
            knots,
            input.max_vel + input.vel_tolerance,
            input.max_acc + input.acc_tolerance,
        )
    };

    let mut feasible = true;
    let mut vel_scratch = Vec::new();
    let mut acc_scratch = Vec::new();

    if input.preserve_boundary != 0 {
        if sq_norm3(derivs[2]) == 0.0
            && sq_norm3(derivs[3]) == 0.0
            && sq_norm3(derivs[0]) == 0.0
            && sq_norm3(derivs[1]) == 0.0
        {
            ts *= dyn_ratio(&pos_controls, pos_cols, &pos_knots, ts);
            pos_knots = build_uniform_cubic_knots(pos_cols, ts);
        } else {
            feasible = speed_ratio_3d(
                derivs[0],
                input.max_vel,
                input.max_body_vx,
                input.max_body_vy,
                body_yaw,
            ) <= 1.0 + 1e-9
                && speed_ratio_3d(
                    derivs[1],
                    input.max_vel,
                    input.max_body_vx,
                    input.max_body_vy,
                    body_yaw,
                ) <= 1.0 + 1e-9
                && norm3(derivs[2]) <= input.max_acc + 1e-9
                && norm3(derivs[3]) <= input.max_acc + 1e-9;

            let mut time_ratio = dyn_ratio(&pos_controls, pos_cols, &pos_knots, ts);
            if feasible && time_ratio > 1.0 + 1e-9 {
                let original_controls = pos_controls.clone();
                let original_cols = pos_cols;
                let original_knots = pos_knots.clone();
                let original_duration = original_knots[original_cols] - original_knots[3];
                let original_interval = ts;
                feasible = false;

                for _pass in 0..16 {
                    if !(time_ratio * original_duration).is_finite() {
                        break;
                    }
                    let interior_ratio = 1.0
                        + (time_ratio - 1.0) * original_duration
                            / (original_duration - 4.0 * original_interval);
                    let Some((mut controls, c_cols, new_ts)) = reparam_bspline_3d(
                        &original_controls,
                        original_cols,
                        3,
                        &original_knots,
                        &derivs,
                        interior_ratio,
                    ) else {
                        break;
                    };
                    ts = new_ts;
                    bspline::set_spline_boundary_3d(
                        &mut controls,
                        c_cols,
                        ts,
                        input.start_pt,
                        input.target_pt,
                        &derivs,
                    );
                    if !controls.iter().all(|v| v.is_finite()) {
                        break;
                    }
                    pos_controls = controls;
                    pos_cols = c_cols;
                    pos_knots = build_uniform_cubic_knots(pos_cols, ts);
                    if dyn_ratio(&pos_controls, pos_cols, &pos_knots, ts) <= 1.0 + 1e-9 {
                        feasible = true;
                        break;
                    }

                    // XY refinement cannot repair a fixed vertical derivative violation.
                    let v_cols = pos_cols - 1;
                    let a_cols = pos_cols - 2;
                    vel_scratch.resize(3 * v_cols, 0.0);
                    acc_scratch.resize(3 * a_cols, 0.0);
                    bspline::derivative_control_points(
                        &pos_controls,
                        3,
                        pos_cols,
                        3,
                        &pos_knots,
                        &mut vel_scratch[..3 * v_cols],
                    );
                    let v_knots = &pos_knots[1..pos_knots.len() - 1];
                    bspline::derivative_control_points(
                        &vel_scratch[..3 * v_cols],
                        3,
                        v_cols,
                        2,
                        v_knots,
                        &mut acc_scratch[..3 * a_cols],
                    );
                    let mut vertical_speed = f64::NEG_INFINITY;
                    for i in 1..v_cols.saturating_sub(1) {
                        vertical_speed = vertical_speed.max(vel_scratch[3 * i + 2].abs());
                    }
                    let mut vertical_acc = f64::NEG_INFINITY;
                    for i in 0..a_cols {
                        vertical_acc = vertical_acc.max(acc_scratch[3 * i + 2].abs());
                    }
                    if vertical_speed <= input.max_vel + 1e-9
                        && vertical_acc <= input.max_acc + 1e-9
                    {
                        let segments = pos_cols - 3;
                        let mut ref_pts = Vec::with_capacity((segments + 1) * 3);
                        let t0 = pos_knots[3];
                        for seg in 0..=segments {
                            let p = bspline::evaluate_de_boor_3d(
                                &pos_controls,
                                pos_cols,
                                3,
                                pos_cols + 3,
                                &pos_knots,
                                true,
                                ts,
                                ts * (seg as f64) + t0,
                            );
                            ref_pts.extend_from_slice(&p);
                        }
                        let opt_out = bspline_opt::solve_constrained(
                            &mut pos_controls,
                            pos_cols,
                            input.opt_order.max(0) as usize,
                            ts,
                            input.opt_max_vel,
                            input.opt_max_acc,
                            input.opt_lambda1,
                            input.opt_lambda3,
                            input.opt_lambda4,
                            input.opt_heading_preview_time_s,
                            &ref_pts,
                            input.has_body_yaw != 0,
                            input.body_yaw,
                            input.max_body_vx,
                            input.max_body_vy,
                            grid,
                            ws,
                        );
                        out.has_opt_output = 1;
                        out.opt_output = opt_out;
                        out.stage_code = LT_SCAN_RETIME_STAGE_REFINE_OPT;
                        feasible = opt_out.success != 0;
                        pos_knots = build_uniform_cubic_knots(pos_cols, ts);
                    }
                    let remaining_ratio = dyn_ratio(&pos_controls, pos_cols, &pos_knots, ts);
                    if feasible || remaining_ratio <= 1.0 + 1e-9 {
                        break;
                    }
                    time_ratio *= remaining_ratio.max(1.01);
                }
            }
        }

        if !feasible || dyn_ratio(&pos_controls, pos_cols, &pos_knots, ts) > 1.0 + 1e-9 {
            feasible = false;
            out.stage_code = LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY;
            out.retime_reason_code = LT_SCAN_RETIME_REASON_DYNAMIC_LIMITS_AFTER_RETIMING;
            out.has_candidate = 1;
            out.candidate_interval_s = ts;
            let violation = check_dyn(&pos_controls, pos_cols, &pos_knots);
            if violation.kind != 0 {
                out.retime_reason_code = if violation.kind == 1 {
                    LT_SCAN_RETIME_REASON_SPEED_LIMIT_EXCEEDED
                } else {
                    LT_SCAN_RETIME_REASON_ACC_LIMIT_EXCEEDED
                };
                out.dynamic_violation = violation;
            }
        }
        if feasible {
            let mut col_out = LtScanOptSolveOutput::default();
            let col_ok = if let Some(grid_view) = grid {
                let (uni, step) = bspline::is_uniform_knots(&pos_knots, 3, pos_cols + 3);
                bspline_opt::check_trajectory_collision_free(
                    &pos_controls,
                    pos_cols,
                    3,
                    pos_cols + 3,
                    &pos_knots,
                    uni,
                    step,
                    input.opt_heading_preview_time_s,
                    false,
                    grid_view,
                    ws.vel_scratch(),
                    &mut col_out,
                )
            } else {
                col_out.reason_code = LT_SCAN_OPT_REASON_COLLISION_AFTER_REFINE;
                col_out.collision_valid = 1;
                col_out.collision_state = -1;
                false
            };
            if !col_ok {
                feasible = false;
                out.has_opt_output = 1;
                out.opt_output = col_out;
                out.stage_code = LT_SCAN_RETIME_STAGE_RETIMED_COLLISION;
                out.retime_reason_code = LT_SCAN_RETIME_REASON_NONE;
                out.has_candidate = 1;
                out.candidate_interval_s = ts;
            }
        }
    } else {
        let (is_feas, ratio) = bspline::check_feasibility(
            &pos_controls,
            3,
            pos_cols,
            3,
            &pos_knots,
            input.max_vel,
            input.max_acc,
            input.feasibility_tolerance,
        );
        if !is_feas {
            if let Some((opt_controls, opt_cols, new_ts, opt_out)) =
                refine_traj_algo(&pos_controls, pos_cols, &pos_knots, &derivs, ratio, input, grid, ws)
            {
                ts = new_ts;
                out.has_opt_output = 1;
                out.opt_output = opt_out;
                out.stage_code = LT_SCAN_RETIME_STAGE_REFINE_OPT;
                pos_controls = opt_controls;
                pos_cols = opt_cols;
                pos_knots = build_uniform_cubic_knots(pos_cols, ts);
                feasible = opt_out.success != 0;
                if !feasible {
                    out.has_candidate = 1;
                    out.candidate_interval_s = ts;
                }
            } else {
                feasible = false;
            }
        }
    }

    out.out_cols = pos_cols;
    out.out_interval = ts;

    if !feasible {
        out.success = 0;
        return (pos_controls, out);
    }

    let final_violation = check_dyn(&pos_controls, pos_cols, &pos_knots);
    if final_violation.kind != 0 {
        out.stage_code = LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY;
        out.retime_reason_code = if final_violation.kind == 1 {
            LT_SCAN_RETIME_REASON_SPEED_LIMIT_EXCEEDED
        } else {
            LT_SCAN_RETIME_REASON_ACC_LIMIT_EXCEEDED
        };
        out.dynamic_violation = final_violation;
        out.has_candidate = 1;
        out.candidate_interval_s = ts;
        out.success = 0;
        return (pos_controls, out);
    }

    out.success = 1;
    (pos_controls, out)
}

// ============================================================================
// Closed-Loop Reference Tracking Law (`closed_loop_controller.cpp`)
// ============================================================================

#[derive(Clone, Debug, Default)]
struct OwnedBspline3D {
    controls: Vec<f64>,
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: Vec<f64>,
    uniform_step: f64,
    uniform_knots: bool,
}

impl OwnedBspline3D {
    fn new(controls: Vec<f64>, cols: usize, degree: usize, knots: Vec<f64>) -> Self {
        let last_knot = cols + degree;
        let (uniform_knots, uniform_step) = bspline::is_uniform_knots(&knots, degree, last_knot);
        Self {
            controls,
            cols,
            degree,
            last_knot,
            knots,
            uniform_step,
            uniform_knots,
        }
    }

    #[inline]
    fn eval_t(&self, time: f64) -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            &self.controls,
            self.cols,
            self.degree,
            self.last_knot,
            &self.knots,
            self.uniform_knots,
            self.uniform_step,
            time + self.knots[self.degree],
        )
    }

    fn derivative(&self) -> Self {
        let out_cols = self.cols - 1;
        let mut deriv_ctrl = vec![0.0_f64; 3 * out_cols];
        bspline::derivative_control_points(
            &self.controls,
            3,
            self.cols,
            self.degree,
            &self.knots,
            &mut deriv_ctrl,
        );
        let deriv_knots = self.knots[1..self.knots.len() - 1].to_vec();
        Self::new(deriv_ctrl, out_cols, self.degree - 1, deriv_knots)
    }
}

#[inline]
fn normalize_angle(mut angle: f64) -> f64 {
    while angle > PI {
        angle -= 2.0 * PI;
    }
    while angle < -PI {
        angle += 2.0 * PI;
    }
    angle
}

#[inline]
fn clamp_norm_2d(vx: f64, vy: f64, max_norm: f64) -> (f64, f64) {
    let n = norm2(vx, vy);
    if n <= max_norm || n < 1e-6 {
        (vx, vy)
    } else {
        (vx / n * max_norm, vy / n * max_norm)
    }
}

#[derive(Clone, Default)]
pub struct ClosedLoopControllerCore {
    receive_trajectory: bool,
    trajectory_id: i64,
    pos_traj: OwnedBspline3D,
    vel_traj: OwnedBspline3D,
    acc_traj: OwnedBspline3D,
    has_acceleration: bool,
    duration_s: f64,
    execution_time_s: f64,
    last_update_time_s: f64,
}

impl ClosedLoopControllerCore {
    pub fn reset(&mut self) {
        self.receive_trajectory = false;
        self.trajectory_id = 0;
        self.pos_traj = OwnedBspline3D::default();
        self.vel_traj = OwnedBspline3D::default();
        self.acc_traj = OwnedBspline3D::default();
        self.has_acceleration = false;
        self.duration_s = 0.0;
        self.execution_time_s = 0.0;
        self.last_update_time_s = 0.0;
    }

    #[inline]
    pub fn has_trajectory(&self) -> bool {
        self.receive_trajectory
    }

    #[inline]
    pub fn trajectory_id(&self) -> i64 {
        self.trajectory_id
    }

    #[allow(clippy::too_many_arguments)]
    pub fn set_trajectory(
        &mut self,
        controls_xyz: &[f64],
        cols: usize,
        knots: &[f64],
        order: i32,
        trajectory_id: i64,
        start_time_s: f64,
        now_s: f64,
    ) -> bool {
        if order < 1 {
            self.reset();
            return false;
        }
        let degree = order as usize;
        if cols <= degree
            || controls_xyz.len() != 3 * cols
            || knots.len() != cols + degree + 1
            || !controls_xyz.iter().all(|v| v.is_finite())
            || !knots.iter().all(|v| v.is_finite())
            || !now_s.is_finite()
            || !start_time_s.is_finite()
        {
            self.reset();
            return false;
        }

        let pos = OwnedBspline3D::new(controls_xyz.to_vec(), cols, degree, knots.to_vec());
        let duration = pos.knots[pos.last_knot - pos.degree] - pos.knots[pos.degree];
        if !duration.is_finite() || duration <= 0.0 {
            self.reset();
            return false;
        }
        let vel = pos.derivative();
        let has_acc = degree >= 2;
        let acc = if has_acc {
            vel.derivative()
        } else {
            OwnedBspline3D::default()
        };

        self.pos_traj = pos;
        self.vel_traj = vel;
        self.acc_traj = acc;
        self.has_acceleration = has_acc;
        self.duration_s = duration;
        self.trajectory_id = trajectory_id;
        self.execution_time_s = (now_s - start_time_s).clamp(0.0, duration);
        self.last_update_time_s = now_s;
        self.receive_trajectory = true;
        true
    }

    fn desired_yaw(&self, time: f64, current_yaw: f64, time_forward: f64) -> f64 {
        let dir = bspline::heading_direction_3d(
            &self.pos_traj.controls,
            self.pos_traj.cols,
            self.pos_traj.degree,
            self.pos_traj.last_knot,
            &self.pos_traj.knots,
            self.pos_traj.uniform_knots,
            self.pos_traj.uniform_step,
            &self.vel_traj.controls,
            self.vel_traj.cols,
            self.vel_traj.degree,
            self.vel_traj.last_knot,
            &self.vel_traj.knots,
            self.vel_traj.uniform_knots,
            self.vel_traj.uniform_step,
            time,
            time_forward,
        );
        if dir[0] * dir[0] + dir[1] * dir[1] == 0.0 {
            current_yaw
        } else {
            dir[1].atan2(dir[0])
        }
    }

    pub fn step(
        &mut self,
        state: &LtScanControllerState,
        params: &LtScanControllerParams,
    ) -> LtScanControllerOutput {
        let mut out = LtScanControllerOutput::default();
        if !self.receive_trajectory
            || !finite3(state.position)
            || !state.yaw.is_finite()
            || !state.now_s.is_finite()
            || (state.has_desired_heading != 0 && !state.desired_heading.is_finite())
            || (state.has_desired_yaw_rate != 0 && !state.desired_yaw_rate.is_finite())
        {
            return out;
        }

        let dt = (state.now_s - self.last_update_time_s).max(0.0);
        let eval_t = self.execution_time_s.min(self.duration_s);
        let mut desired_pos = self.pos_traj.eval_t(eval_t);
        let mut desired_vel = self.vel_traj.eval_t(eval_t);

        let desired_heading = if state.has_desired_heading != 0 {
            state.desired_heading
        } else {
            self.desired_yaw(eval_t, state.yaw, params.time_forward.max(0.0))
        };
        let yaw_error = if state.has_desired_yaw_rate != 0 {
            0.0
        } else {
            normalize_angle(desired_heading - state.yaw)
        };
        let yaw_limit = CONTROLLER_MAX_YAW_RATE_LIMIT.min(params.max_yaw_rate.max(0.0));
        let aligning = state.has_desired_yaw_rate == 0
            && yaw_error.abs() > params.heading_error_threshold.max(0.0);

        let mut yaw_ff = 0.0_f64;
        if self.has_acceleration
            && params.time_forward <= 0.0
            && state.has_desired_heading == 0
            && state.has_desired_yaw_rate == 0
            && !aligning
            && norm2(desired_vel[0], desired_vel[1]) > 0.03
        {
            let acc = self.acc_traj.eval_t(eval_t);
            let v_sq = desired_vel[0] * desired_vel[0] + desired_vel[1] * desired_vel[1];
            yaw_ff = (desired_vel[0] * acc[1] - desired_vel[1] * acc[0]) / v_sq;
        }
        let raw_wz = if state.has_desired_yaw_rate != 0 {
            state.desired_yaw_rate
        } else {
            params.yaw_gain.max(0.0) * yaw_error + yaw_ff
        };
        let yaw_cmd = raw_wz.clamp(-yaw_limit, yaw_limit);

        out.yaw_error = yaw_error;
        out.duration_s = self.duration_s;
        out.position_error_m = norm2(
            desired_pos[0] - state.position[0],
            desired_pos[1] - state.position[1],
        );
        out.execution_time_s = self.execution_time_s;
        let endpoint = self.pos_traj.eval_t(self.duration_s);
        out.end_distance = norm2(
            endpoint[0] - state.position[0],
            endpoint[1] - state.position[1],
        );

        if aligning {
            out.wz = yaw_cmd;
            out.execution_frozen = 1;
            self.last_update_time_s = state.now_s;
            return out;
        }

        self.execution_time_s = self.duration_s.min(self.execution_time_s + dt);
        self.last_update_time_s = state.now_s;

        desired_pos = self.pos_traj.eval_t(self.execution_time_s);
        desired_vel = self.vel_traj.eval_t(self.execution_time_s);

        let err_x = desired_pos[0] - state.position[0];
        let err_y = desired_pos[1] - state.position[1];
        let err_norm = norm2(err_x, err_y);
        out.position_error_m = err_norm;

        let pg = params.position_gain.max(0.0);
        let (wx, wy) = clamp_norm_2d(
            desired_vel[0] + pg * err_x,
            desired_vel[1] + pg * err_y,
            params.max_linear_speed.max(0.0),
        );
        let c = state.yaw.cos();
        let s = state.yaw.sin();
        let body_vx = c * wx + s * wy;
        let body_vy = -s * wx + c * wy;
        let max_vx = params.max_vx.max(0.0);
        let max_vy = params.max_vy.max(0.0);
        out.vx = body_vx.clamp(-max_vx, max_vx);
        out.vy = body_vy.clamp(-max_vy, max_vy);
        out.wz = yaw_cmd;
        out.execution_time_s = self.execution_time_s;

        if self.execution_time_s >= self.duration_s && err_norm < params.finish_distance.max(0.0) {
            out.vx = 0.0;
            out.vy = 0.0;
            out.wz = 0.0;
            out.finished = 1;
        }
        out
    }
}

// ============================================================================
// PlannerManager Rebound / Decelerate / Waypoint Helpers (`planner_manager.cpp`)
// ============================================================================

/// Upstream SCAN search pool sizing keeping a 10 m XY physical span on finer grids.
pub fn search_pool_size(resolution: f64) -> [i32; 3] {
    const POOL_SPAN_M: f64 = 10.0;
    const MIN_CELLS: i32 = 100;
    const MAX_CELLS: i32 = 256;
    let xy = if resolution > 1e-6 {
        ((POOL_SPAN_M / resolution).ceil() as i32).clamp(MIN_CELLS, MAX_CELLS)
    } else {
        MIN_CELLS
    };
    [xy, xy, MIN_CELLS]
}

/// Polynomial initialization + adaptive sampling for `SCANPlannerManager::reboundReplan`.
pub fn rebound_poly_seed(
    input: &LtScanReboundPolySeedInput,
) -> (Vec<[f64; 3]>, [[f64; 3]; 4], f64) {
    let diff = sub3(input.start_pt, input.target_pt);
    let dist = norm3(diff);
    let v2_over_a = (input.max_vel * input.max_vel) / input.max_acc;
    let mut time = if v2_over_a > dist {
        (dist / input.max_acc).sqrt()
    } else {
        (dist - v2_over_a) / input.max_vel + 2.0 * input.max_vel / input.max_acc
    };

    let stop_to_stop_time = time;
    if input.preserve_boundary != 0 && dist > v2_over_a {
        let direction = scale3(sub3(input.target_pt, input.start_pt), 1.0 / dist);
        let initial = dot3(input.start_vel, direction).clamp(0.0, input.max_vel);
        let terminal = dot3(input.target_vel, direction).clamp(0.0, input.max_vel);
        let initial_deficit = input.max_vel - initial;
        let terminal_deficit = input.max_vel - terminal;
        let moving_time = dist / input.max_vel
            + (initial_deficit * initial_deficit + terminal_deficit * terminal_deficit)
                / (2.0 * input.max_acc * input.max_vel);
        time = stop_to_stop_time.min(moving_time);
    }

    let mut ts = input.initial_ts;
    let gl_traj = if input.random_poly_traj == 0 {
        let seed_in = LtScanBoundedSeedInput {
            max_vel: input.max_vel,
            max_acc: input.max_acc,
            max_jerk: input.max_jerk,
            start: input.start_pt,
            start_vel: input.start_vel,
            start_acc: input.start_acc,
            target: input.target_pt,
            target_vel: input.target_vel,
            interval_in: ts,
        };
        if let Some((out, traj)) = bounded_velocity_seed(&seed_in) {
            time = out.duration;
            ts = out.interval;
            traj
        } else {
            if sq_norm3(input.start_vel) == 0.0
                && sq_norm3(input.start_acc) == 0.0
                && sq_norm3(input.target_vel) == 0.0
            {
                let v_lb = 1.875 * dist / input.max_vel;
                let a_lb = ((10.0 * 3.0_f64.sqrt() / 3.0) * dist / input.max_acc).sqrt();
                let j_lb = (60.0 * dist / input.max_jerk).cbrt();
                time = time.max(v_lb).max(a_lb).max(j_lb);
            }
            poly_traj::one_segment_traj_gen(
                input.start_pt,
                input.start_vel,
                input.start_acc,
                input.target_pt,
                input.target_vel,
                [0.0; 3],
                time,
            )
        }
    } else {
        let horizon_dir = normalize3(cross3(diff, [0.0, 0.0, 1.0]));
        let vertical_dir = normalize3(cross3(diff, horizon_dir));
        let scale_fail = -0.978 / ((input.continuous_failures_count as f64) + 0.989) + 0.989;
        let mid = scale3(add3(input.start_pt, input.target_pt), 0.5);
        let h_off = scale3(horizon_dir, (input.rand_h - 0.5) * dist * 0.8 * scale_fail);
        let v_off = scale3(vertical_dir, (input.rand_v - 0.5) * dist * 0.4 * scale_fail);
        let inserted = add3(add3(mid, h_off), v_off);
        let pos = [input.start_pt, inserted, input.target_pt];
        let seg_time = [time * 0.5, time * 0.5];
        poly_traj::min_snap_traj(
            &pos,
            input.start_vel,
            input.target_vel,
            input.start_acc,
            [0.0; 3],
            &seg_time,
        )
        .unwrap_or_default()
    };

    let mut point_set = Vec::new();
    let mut last_t = 0.0_f64;
    let max_step_dist = input.ctrl_pt_dist * 1.5;
    for _ in 0..64 {
        let intervals = 6i32.max((time / ts).ceil() as i32);
        ts = time / (intervals as f64);
        point_set.clear();
        let mut too_far = false;
        let mut last_pt = gl_traj.evaluate(0.0);
        for i in 0..=intervals {
            last_t = if i == intervals {
                time
            } else {
                (i as f64) * ts
            };
            let pt = gl_traj.evaluate(last_t);
            if norm3(sub3(last_pt, pt)) > max_step_dist {
                too_far = true;
                break;
            }
            last_pt = pt;
            point_set.push(pt);
        }
        if too_far {
            ts /= 1.5;
        }
        if !too_far && point_set.len() >= 7 {
            break;
        }
    }

    let derivs = [
        gl_traj.evaluate_vel(0.0),
        input.target_vel,
        gl_traj.evaluate_acc(0.0),
        if input.preserve_boundary != 0 {
            [0.0; 3]
        } else {
            gl_traj.evaluate_acc(last_t)
        },
    ];
    (point_set, derivs, ts)
}

/// Result of `rebound_cont_seed`.
pub struct ReboundContSeedOutcome {
    pub continuation_empty: bool,
    pub force_polynomial: bool,
    pub points: Vec<[f64; 3]>,
    pub derivs: [[f64; 3]; 4],
}

/// Continuation trajectory sampling from active `local_data_` B-spline for `reboundReplan`.
#[allow(clippy::too_many_arguments)]
pub fn rebound_cont_seed(
    pos_ctrl: &[f64],
    pos_cols: usize,
    pos_deg: usize,
    pos_last_knot: usize,
    pos_knots: &[f64],
    pos_uni: bool,
    pos_step: f64,
    vel_ctrl: &[f64],
    vel_cols: usize,
    vel_deg: usize,
    vel_last_knot: usize,
    vel_knots: &[f64],
    vel_uni: bool,
    vel_step: f64,
    acc_ctrl: &[f64],
    acc_cols: usize,
    acc_deg: usize,
    acc_last_knot: usize,
    acc_knots: &[f64],
    acc_uni: bool,
    acc_step: f64,
    t_cur: f64,
    duration: f64,
    ts: f64,
    target_pt: [f64; 3],
    target_vel: [f64; 3],
    max_vel: f64,
    ctrl_pt_dist: f64,
    planning_horizon: f64,
) -> ReboundContSeedOutcome {
    let eval_pos = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            pos_ctrl,
            pos_cols,
            pos_deg,
            pos_last_knot,
            pos_knots,
            pos_uni,
            pos_step,
            t + pos_knots[pos_deg],
        )
    };
    let eval_vel = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            vel_ctrl,
            vel_cols,
            vel_deg,
            vel_last_knot,
            vel_knots,
            vel_uni,
            vel_step,
            t + vel_knots[vel_deg],
        )
    };
    let eval_acc = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            acc_ctrl,
            acc_cols,
            acc_deg,
            acc_last_knot,
            acc_knots,
            acc_uni,
            acc_step,
            t + acc_knots[acc_deg],
        )
    };

    let mut pseudo_arc_length: Vec<f64> = Vec::new();
    let mut segment_point: Vec<[f64; 3]> = Vec::new();
    pseudo_arc_length.push(0.0);

    let mut t = t_cur;
    while t < duration + 1e-3 && ts > 0.0 {
        let p = eval_pos(t);
        segment_point.push(p);
        if t > t_cur && segment_point.len() >= 2 {
            let prev = segment_point[segment_point.len() - 2];
            let last_arc = *pseudo_arc_length.last().unwrap();
            pseudo_arc_length.push(norm3(sub3(p, prev)) + last_arc);
        }
        t += ts;
    }
    t -= ts;

    let end_pt = eval_pos(t);
    let poly_time = norm3(sub3(end_pt, target_pt)) / max_vel * 2.0;
    if poly_time > ts && ts > 0.0 {
        let gl_traj = poly_traj::one_segment_traj_gen(
            end_pt,
            eval_vel(t),
            eval_acc(t),
            target_pt,
            target_vel,
            [0.0; 3],
            poly_time,
        );
        let mut tp = ts;
        while tp < poly_time {
            if pseudo_arc_length.is_empty() || segment_point.is_empty() {
                return ReboundContSeedOutcome {
                    continuation_empty: true,
                    force_polynomial: false,
                    points: Vec::new(),
                    derivs: [[0.0; 3]; 4],
                };
            }
            let p = gl_traj.evaluate(tp);
            let prev = *segment_point.last().unwrap();
            segment_point.push(p);
            let last_arc = *pseudo_arc_length.last().unwrap();
            pseudo_arc_length.push(norm3(sub3(p, prev)) + last_arc);
            tp += ts;
        }
    }

    let mut point_set: Vec<[f64; 3]> = Vec::new();
    let mut cps_dist = ctrl_pt_dist * 1.5;
    let total_arc = *pseudo_arc_length.last().unwrap_or(&0.0);
    for _ in 0..64 {
        cps_dist /= 1.5;
        point_set.clear();
        let mut sample_length = 0.0_f64;
        let mut id = 0usize;
        while id + 1 < pseudo_arc_length.len() && sample_length <= total_arc {
            if sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1] {
                let span = pseudo_arc_length[id + 1] - pseudo_arc_length[id];
                let w1 = (sample_length - pseudo_arc_length[id]) / span;
                let w0 = (pseudo_arc_length[id + 1] - sample_length) / span;
                point_set.push(add3(
                    scale3(segment_point[id + 1], w1),
                    scale3(segment_point[id], w0),
                ));
                sample_length += cps_dist;
            } else {
                id += 1;
            }
        }
        point_set.push(target_pt);
        if point_set.len() >= 7 {
            break;
        }
    }

    let derivs = [eval_vel(t_cur), target_vel, eval_acc(t_cur), [0.0; 3]];
    let force_polynomial = (point_set.len() as f64) > (planning_horizon / ctrl_pt_dist * 3.0);
    ReboundContSeedOutcome {
        continuation_empty: false,
        force_polynomial,
        points: point_set,
        derivs,
    }
}

/// Rejects local trajectories that retreat > 0.30 m opposite the active global
/// segment into unreferenced space (> 0.45 m from reference polyline).
#[allow(clippy::too_many_arguments)]
pub fn check_deadend_retreat(
    controls: &[f64],
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: &[f64],
    uniform_knots: bool,
    uniform_step: f64,
    start_pt: [f64; 3],
    target_pt: [f64; 3],
    ref_waypoints: &[[f64; 3]],
) -> bool {
    if ref_waypoints.len() < 2 || knots.len() <= last_knot || last_knot < degree {
        return false;
    }
    let mut best_seg_sq = f64::INFINITY;
    let mut ref_dir_x = target_pt[0] - start_pt[0];
    let mut ref_dir_y = target_pt[1] - start_pt[1];
    for i in 0..(ref_waypoints.len() - 1) {
        let ax = ref_waypoints[i][0];
        let ay = ref_waypoints[i][1];
        let abx = ref_waypoints[i + 1][0] - ax;
        let aby = ref_waypoints[i + 1][1] - ay;
        let len_sq = abx * abx + aby * aby;
        if len_sq <= 1e-12 {
            continue;
        }
        let u = (((start_pt[0] - ax) * abx + (start_pt[1] - ay) * aby) / len_sq).clamp(0.0, 1.0);
        let dx = start_pt[0] - (ax + u * abx);
        let dy = start_pt[1] - (ay + u * aby);
        let d_sq = dx * dx + dy * dy;
        if d_sq < best_seg_sq {
            best_seg_sq = d_sq;
            let len = len_sq.sqrt();
            ref_dir_x = abx / len;
            ref_dir_y = aby / len;
        }
    }
    let dir_sq = ref_dir_x * ref_dir_x + ref_dir_y * ref_dir_y;
    if dir_sq <= 0.5 {
        return false;
    }
    let dir_len = dir_sq.sqrt();
    ref_dir_x /= dir_len;
    ref_dir_y /= dir_len;

    let t0 = knots[degree];
    let raw_dur = knots[last_knot - degree] - t0;
    let mut t = 0.0_f64;
    while t < raw_dur {
        let sample_t = (t + 0.05).min(raw_dur);
        let pt = bspline::evaluate_de_boor_3d(
            controls,
            cols,
            degree,
            last_knot,
            knots,
            uniform_knots,
            uniform_step,
            sample_t + t0,
        );
        let proj = (pt[0] - start_pt[0]) * ref_dir_x + (pt[1] - start_pt[1]) * ref_dir_y;
        if proj < -0.30 {
            let mut ref_dist_sq = f64::INFINITY;
            for i in 0..(ref_waypoints.len() - 1) {
                let ax = ref_waypoints[i][0];
                let ay = ref_waypoints[i][1];
                let abx = ref_waypoints[i + 1][0] - ax;
                let aby = ref_waypoints[i + 1][1] - ay;
                let len_sq = abx * abx + aby * aby;
                let u = if len_sq > 1e-12 {
                    (((pt[0] - ax) * abx + (pt[1] - ay) * aby) / len_sq).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let dx = pt[0] - (ax + u * abx);
                let dy = pt[1] - (ay + u * aby);
                ref_dist_sq = ref_dist_sq.min(dx * dx + dy * dy);
            }
            if ref_dist_sq > 0.45 * 0.45 {
                return true;
            }
        }
        t += 0.05;
    }
    false
}

/// Rejects motion-intent trajectories that reverse past `tolerance` along `heading`.
#[allow(clippy::too_many_arguments)]
pub fn check_motion_intent_reverses(
    controls: &[f64],
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: &[f64],
    uniform_knots: bool,
    uniform_step: f64,
    start_pt: [f64; 3],
    heading: f64,
    tolerance: f64,
) -> bool {
    if knots.len() <= last_knot || last_knot < degree {
        return false;
    }
    let dx = heading.cos();
    let dy = heading.sin();
    let t0 = knots[degree];
    let duration = knots[last_knot - degree] - t0;
    let mut furthest = 0.0_f64;
    let mut time = 0.0_f64;
    while time < duration {
        let sample_t = (time + 0.01).min(duration);
        let pt = bspline::evaluate_de_boor_3d(
            controls,
            cols,
            degree,
            last_knot,
            knots,
            uniform_knots,
            uniform_step,
            sample_t + t0,
        );
        let progress = (pt[0] - start_pt[0]) * dx + (pt[1] - start_pt[1]) * dy;
        if progress < furthest - tolerance {
            return true;
        }
        furthest = furthest.max(progress);
        time += 0.01;
    }
    false
}

/// Explicit cubic deceleration + constant-speed handoff tail validated over its
/// entire timed 3D swept path directly against `ScanGridView`.
pub fn build_decelerate_bspline(
    input: &LtScanDecelerateInput,
    grid: &ScanGridView<'_>,
) -> Option<(Vec<f64>, LtScanDecelerateOutput)> {
    let initial_speed = norm2(input.velocity[0], input.velocity[1]);
    if !finite3(input.position)
        || !finite3(input.velocity)
        || !finite3(input.acceleration)
        || initial_speed <= 1e-6
        || norm3(input.acceleration) > input.max_acc + 1e-9
    {
        return None;
    }

    let xy_scale = 1.0_f64.min(input.max_vel / initial_speed);
    let mut target = [
        input.velocity[0] * xy_scale,
        input.velocity[1] * xy_scale,
        0.0,
    ];
    let body_yaw = if input.has_body_yaw != 0 {
        Some(input.body_yaw)
    } else {
        None
    };
    let ratio = 1.0_f64.max(speed_ratio_3d(
        target,
        input.max_vel,
        input.max_body_vx,
        input.max_body_vy,
        body_yaw,
    ));
    target = scale3(target, 1.0 / ratio);

    let delta = sub3(target, input.velocity);
    let delta_norm = norm3(delta);
    let acc_norm = norm3(input.acceleration);
    let acc_sq = sq_norm3(input.acceleration);
    let interval = 0.05_f64
        .max(delta_norm / (input.max_acc - 0.5 * acc_norm))
        .max(
            (1.5 * acc_norm + (2.25 * acc_sq + 4.0 * input.max_jerk * delta_norm).sqrt())
                / (2.0 * input.max_jerk),
        );
    let middle_acc = sub3(scale3(delta, 1.0 / interval), scale3(input.acceleration, 0.5));
    let cruise_spans = 1usize.max((input.cruise_time_s / interval).ceil() as usize);
    let cols = 5 + cruise_spans;
    let sq_interval = interval * interval;

    let mut controls = vec![0.0_f64; 3 * cols];
    let set_col = |buf: &mut [f64], col: usize, v: [f64; 3]| {
        buf[3 * col] = v[0];
        buf[3 * col + 1] = v[1];
        buf[3 * col + 2] = v[2];
    };
    let get_col = |buf: &[f64], col: usize| -> [f64; 3] {
        [buf[3 * col], buf[3 * col + 1], buf[3 * col + 2]]
    };

    set_col(
        &mut controls,
        0,
        add3(
            sub3(input.position, scale3(input.velocity, interval)),
            scale3(input.acceleration, sq_interval / 3.0),
        ),
    );
    set_col(
        &mut controls,
        1,
        sub3(input.position, scale3(input.acceleration, sq_interval / 6.0)),
    );
    set_col(
        &mut controls,
        2,
        add3(
            add3(input.position, scale3(input.velocity, interval)),
            scale3(input.acceleration, sq_interval / 3.0),
        ),
    );
    for index in 1..(cols - 2) {
        let a = if index == 1 { middle_acc } else { [0.0; 3] };
        let c_next = get_col(&controls, index + 1);
        let c_cur = get_col(&controls, index);
        let c_out = sub3(add3(scale3(a, sq_interval), scale3(c_next, 2.0)), c_cur);
        set_col(&mut controls, index + 2, c_out);
    }

    let knots = build_uniform_cubic_knots(cols, interval);
    let v_cols = cols - 1;
    let mut vel_ctrl = vec![0.0_f64; 3 * v_cols];
    bspline::derivative_control_points(&controls, 3, cols, 3, &knots, &mut vel_ctrl);
    let v_knots = &knots[1..knots.len() - 1];
    let v_last_knot = v_cols + 2;

    let t0 = knots[3];
    let duration = knots[cols] - t0;
    let eval_pos = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(&controls, cols, 3, cols + 3, &knots, true, interval, t + t0)
    };
    let eval_vel = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            &vel_ctrl,
            v_cols,
            2,
            v_last_knot,
            v_knots,
            true,
            interval,
            t + v_knots[2],
        )
    };

    let mut heading: Option<f64> = None;
    let mut time = 0.0_f64;
    while time < duration {
        let next = (time + 0.01).min(duration);
        if grid.upstream_trajectory_occupancy(
            eval_pos(time),
            eval_vel(time),
            eval_pos(next),
            eval_vel(next),
            time,
            next,
            Some(&mut heading),
            None,
        ) != 0
        {
            return None;
        }
        time += 0.01;
    }

    Some((
        controls,
        LtScanDecelerateOutput {
            cols,
            interval,
            transition_end_s: 2.0 * interval,
        },
    ))
}

/// Subdivide polyline segments longer than `dist_thresh` uniformly.
pub fn subdivide_waypoints(points: &[[f64; 3]], dist_thresh: f64) -> Vec<[f64; 3]> {
    if points.is_empty() {
        return Vec::new();
    }
    if points.len() == 1 || !(dist_thresh > 0.0) || !dist_thresh.is_finite() {
        return points.to_vec();
    }
    let mut out = Vec::with_capacity(points.len());
    for i in 0..(points.len() - 1) {
        out.push(points[i]);
        let dist = norm3(sub3(points[i + 1], points[i]));
        if dist > dist_thresh {
            let id_num = (dist / dist_thresh).floor() as usize + 1;
            let denom = id_num as f64;
            for j in 1..id_num {
                let frac = (j as f64) / denom;
                out.push(add3(
                    scale3(points[i], 1.0 - frac),
                    scale3(points[i + 1], frac),
                ));
            }
        }
    }
    out.push(*points.last().unwrap());
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reference_durations_respect_trapezoidal_bounds() {
        let pts = [[0.0, 0.0, 0.0], [0.001, 0.0, 0.0], [2.0, 0.0, 0.0], [4.0, 0.0, 0.0]];
        let mut times = [0.0_f64; 3];
        assert!(reference_durations(&pts, [0.0; 3], [0.0; 3], 1.0, 2.0, &mut times));
        // Tiny first segment gets non-vanishing ramp time from rest rather than dist/v
        assert!(times[0] > 0.02);
        assert!(times[1] >= 2.0);
        assert!(times[2] >= 4.0); // final nominal factor 2x
    }

    #[test]
    fn bounded_velocity_seed_converges_and_hits_boundaries() {
        let inp = LtScanBoundedSeedInput {
            max_vel: 1.0,
            max_acc: 2.0,
            max_jerk: 4.0,
            start: [0.0, 0.0, 0.5],
            start_vel: [0.2, 0.1, 0.0],
            start_acc: [0.0; 3],
            target: [6.0, 0.5, 0.5],
            target_vel: [0.0; 3],
            interval_in: 0.5,
        };
        let (out, traj) = bounded_velocity_seed(&inp).expect("should converge");
        assert_eq!(out.segment_count, 3);
        assert!(out.duration > 5.0);
        assert!(out.interval <= 0.5);
        assert!(norm3(sub3(traj.evaluate(0.0), inp.start)) < 1e-12);
        assert!(norm3(sub3(traj.evaluate(out.duration), inp.target)) < 1e-10);
        assert!(norm3(sub3(traj.evaluate_vel(0.0), inp.start_vel)) < 1e-12);
        assert!(norm3(sub3(traj.evaluate_vel(out.duration), inp.target_vel)) < 1e-10);
    }

    #[test]
    fn apply_reference_seed_chord_clear_bend_selection() {
        // L-shaped planar reference where start is offset laterally past the bend
        // and heading toward the target: chord-clear rule yields (returns false).
        let planar_ref = [[0.0, 0.0, 0.5], [1.0, 0.0, 0.5], [1.0, 2.0, 0.5]];
        let seed_pts = [
            [0.4, 0.6, 0.5],
            [0.6, 1.0, 0.5],
            [0.8, 1.5, 0.5],
            [1.0, 2.0, 0.5],
        ];
        let outcome = apply_reference_seed(
            &seed_pts,
            0.2,
            Some(&planar_ref),
            true,
            &[],
            [0.4, 0.6, 0.5],
            [0.3, 0.9, 0.0], // moving directly toward target (1.0, 2.0), not back to bend (1.0, 0.0)
            [1.0, 2.0, 0.5],
            0.2,
            None,
            false,
            0.0,
        );
        assert!(!outcome.applied);
    }

    #[test]
    fn closed_loop_controller_tracks_and_finishes() {
        let mut ctrl = ClosedLoopControllerCore::default();
        let pts = [
            0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 1.0, 0.0, 0.0, 1.5, 0.0, 0.0, 2.0, 0.0, 0.0, 2.5, 0.0,
            0.0,
        ];
        let knots = build_uniform_cubic_knots(6, 0.5);
        assert!(ctrl.set_trajectory(&pts, 6, &knots, 3, 42, 10.0, 10.0));
        assert!(ctrl.has_trajectory());
        assert_eq!(ctrl.trajectory_id(), 42);

        let params = LtScanControllerParams::default();
        let st = LtScanControllerState {
            position: [0.5, 0.0, 0.0],
            yaw: 0.0,
            now_s: 10.1,
            desired_heading: 0.0,
            desired_yaw_rate: 0.0,
            has_desired_heading: 1,
            has_desired_yaw_rate: 0,
        };
        let out = ctrl.step(&st, &params);
        assert_eq!(out.execution_frozen, 0);
        assert!(out.vx > 0.0);
        assert!((out.execution_time_s - 0.1).abs() < 1e-12);

        // Advance past end at final point -> finished
        let end_st = LtScanControllerState {
            position: [2.0, 0.0, 0.0],
            yaw: 0.0,
            now_s: 20.0,
            desired_heading: 0.0,
            desired_yaw_rate: 0.0,
            has_desired_heading: 1,
            has_desired_yaw_rate: 0,
        };
        let fin = ctrl.step(&end_st, &params);
        assert_eq!(fin.finished, 1);
        assert_eq!(fin.vx, 0.0);
    }

    #[test]
    fn linear_z_and_subdivide_waypoints_match_spec() {
        let mut pts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [3.0, 0.0, 0.0]];
        apply_linear_z_reference(&mut pts, 0.2, 0.8);
        assert!((pts[0][2] - 0.2).abs() < 1e-12);
        assert!((pts[1][2] - 0.4).abs() < 1e-12);
        assert!((pts[2][2] - 0.8).abs() < 1e-12);

        let sub = subdivide_waypoints(&[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]], 4.0);
        assert_eq!(sub.len(), 4); // 3 sub-intervals -> 4 points
        assert!((sub[1][0] - (10.0 / 3.0)).abs() < 1e-12);
        assert!((sub[3][0] - 10.0).abs() < 1e-12);
    }

    #[test]
    fn deadend_retreat_and_motion_intent_reversal_detection() {
        // Straight backward spline from (0,0) to (-1,0) while reference goes forward (+x)
        let ref_wp = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        let ctrl = [
            0.0, 0.0, 0.0, -0.2, 0.0, 0.0, -0.4, 0.0, 0.0, -0.6, 0.0, 0.0, -0.8, 0.0, 0.0, -1.0,
            0.0, 0.0,
        ];
        let knots = build_uniform_cubic_knots(6, 0.2);
        assert!(check_deadend_retreat(
            &ctrl,
            6,
            3,
            9,
            &knots,
            true,
            0.2,
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            &ref_wp,
        ));
        assert!(check_motion_intent_reverses(
            &ctrl,
            6,
            3,
            9,
            &knots,
            true,
            0.2,
            [0.0, 0.0, 0.0],
            0.0,
            0.05,
        ));
    }
}
