#![forbid(unsafe_code)]
//! Zero-allocation inner L-BFGS objective/gradient kernels AND outer
//! More-Thuente / Augmented-Lagrangian / Elastic-Band rebound solvers for
//! `SCAN` `BsplineOptimizer` (`bspline_optimizer.cpp`).
//!
//! Pure safe Rust (`#![forbid(unsafe_code)]`, `std`-only).

use std::cell::Cell;
use std::ffi::c_void;

use crate::bspline;
use crate::dyn_astar::{DynAStar, LT_SCAN_ASTAR_SEARCH_ERROR, LT_SCAN_ASTAR_SUCCESS};
use crate::lbfgs::{
    lbfgs_optimize, LbfgsWorkspace, LtScanLbfgsParams, LBFGSERR_CANCELED,
    LBFGSERR_MAXIMUMITERATION, LBFGS_ALREADY_MINIMIZED, LBFGS_CONVERGENCE, LBFGS_STOP,
};
use crate::scan_grid::{LtScanClearanceDeparture, LtScanClearanceSample, ScanGridView};
use crate::{LtScanAStarHandle, LtScanGridHandle};

const MEASURED_CLEARANCE_WEIGHT: f64 = 2.0;

pub const LT_SCAN_OPT_REASON_NOT_RUN: i32 = 0;
pub const LT_SCAN_OPT_REASON_ACCEPTED: i32 = 1;
pub const LT_SCAN_OPT_REASON_OPTIMIZER_ERROR: i32 = 2;
pub const LT_SCAN_OPT_REASON_COLLISION_AFTER_REFINE: i32 = 3;
pub const LT_SCAN_OPT_REASON_DYNAMIC_CONSTRAINT: i32 = 4;
pub const LT_SCAN_OPT_REASON_COLLISION_AT_START: i32 = 5;
pub const LT_SCAN_OPT_REASON_COLLISION_RESTART_LIMIT: i32 = 6;
pub const LT_SCAN_OPT_REASON_REBOUND_RESTART_LIMIT: i32 = 7;
pub const LT_SCAN_OPT_REASON_COLLISION_NO_FREE_EXIT: i32 = 8;
pub const LT_SCAN_OPT_REASON_ASTAR_SEARCH_FAILED: i32 = 9;

const FORCE_STOP_NONE: u8 = 0;
const FORCE_STOP_REBOUND: u8 = 1;
const FORCE_STOP_ERROR: u8 = 2;

pub fn opt_reason_cstr(code: i32) -> &'static [u8] {
    match code {
        LT_SCAN_OPT_REASON_ACCEPTED => b"accepted\0",
        LT_SCAN_OPT_REASON_OPTIMIZER_ERROR => b"optimizer_error\0",
        LT_SCAN_OPT_REASON_COLLISION_AFTER_REFINE => b"collision_after_refine\0",
        LT_SCAN_OPT_REASON_DYNAMIC_CONSTRAINT => b"dynamic_constraint\0",
        LT_SCAN_OPT_REASON_COLLISION_AT_START => b"collision_at_trajectory_start\0",
        LT_SCAN_OPT_REASON_COLLISION_RESTART_LIMIT => b"collision_restart_limit\0",
        LT_SCAN_OPT_REASON_REBOUND_RESTART_LIMIT => b"rebound_restart_limit\0",
        LT_SCAN_OPT_REASON_COLLISION_NO_FREE_EXIT => b"collision_no_free_exit\0",
        LT_SCAN_OPT_REASON_ASTAR_SEARCH_FAILED => b"a_star_search_failed\0",
        _ => b"not_run\0",
    }
}

pub type LtScanClearanceCallback = unsafe extern "C" fn(
    ctx: *const c_void,
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    clearance_m: f64,
    hits_out: *mut LtScanClearanceSample,
) -> i32;

/// Optional A* bridge for `lt_scan_opt_solve_rebound` when caller owns a
/// custom-pool or custom-clock `AStar` instance. Returns 0 = Success,
/// 1 = InitError, 2 = SearchError.
pub type LtScanAStarSearchCallback = unsafe extern "C" fn(
    ctx: *mut c_void,
    step_size: f64,
    start_xyz: *const f64,
    end_xyz: *const f64,
    path_xyz_out: *mut f64,
    path_cap: usize,
    path_len_out: *mut usize,
) -> i32;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanOptReboundInput {
    pub points: *const f64,
    pub cols: i32,
    pub order: i32,
    pub bspline_interval: f64,
    pub clearance: f64,
    pub max_vel: f64,
    pub max_acc: f64,
    pub lambda1: f64,
    pub lambda2: f64,
    pub new_lambda2: f64,
    pub lambda3: f64,
    pub pair_offsets: *const i32,
    pub base_dirs: *const f64,
    pub base_dirs_len: usize,
    pub rebound_yaws: *const f64,
    pub rebound_preview_yaws: *const f64,
    pub rebound_measured: *const u8,
    pub grid_handle: *const LtScanGridHandle,
    pub clearance_cb: Option<LtScanClearanceCallback>,
    pub clearance_ctx: *const c_void,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanOptRefineInput {
    pub points: *const f64,
    pub cols: i32,
    pub order: i32,
    pub bspline_interval: f64,
    pub max_vel: f64,
    pub max_acc: f64,
    pub lambda1: f64,
    pub lambda3: f64,
    pub lambda4: f64,
    pub ref_pts: *const f64,
    pub ref_pts_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanOptConstrainedInput {
    pub refine: LtScanOptRefineInput,
    pub rho: f64,
    pub use_body_limits: u8,
    pub body_cos_yaw: f64,
    pub body_sin_yaw: f64,
    pub max_body_vx: f64,
    pub max_body_vy: f64,
    pub multipliers: *const f64,
    pub constraint_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanOptMovingObj {
    pub start_x: f64,
    pub start_y: f64,
    pub vel_x: f64,
    pub vel_y: f64,
    pub radius: f64,
    pub min_z: f64,
    pub max_z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtScanOptSolveOutput {
    pub success: u8,
    pub reason_code: i32,
    pub optimizer_return_code_valid: u8,
    pub optimizer_return_code: i32,
    pub collision_valid: u8,
    pub collision_position: [f64; 3],
    pub collision_time_s: f64,
    pub collision_state: i32,
    pub final_cost: f64,
    pub iterations: i32,
}

impl Default for LtScanOptSolveOutput {
    fn default() -> Self {
        Self {
            success: 0,
            reason_code: LT_SCAN_OPT_REASON_NOT_RUN,
            optimizer_return_code_valid: 0,
            optimizer_return_code: 0,
            collision_valid: 0,
            collision_position: [0.0; 3],
            collision_time_s: -1.0,
            collision_state: 0,
            final_cost: 0.0,
            iterations: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanOptSolveRefineInput {
    pub cols: i32,
    pub order: i32,
    pub bspline_interval: f64,
    pub max_vel: f64,
    pub max_acc: f64,
    pub lambda1: f64,
    pub lambda3: f64,
    pub lambda4: f64,
    pub heading_preview_time_s: f64,
    pub ref_pts: *const f64,
    pub ref_pts_count: usize,
    pub grid_handle: *const LtScanGridHandle,
    pub check_full_span: u8,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanOptSolveConstrainedInput {
    pub refine: LtScanOptSolveRefineInput,
    pub use_body_limits: u8,
    pub body_yaw: f64,
    pub max_body_vx: f64,
    pub max_body_vy: f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanOptSolveReboundInput {
    pub cols: i32,
    pub order: i32,
    pub bspline_interval: f64,
    pub clearance: f64,
    pub max_vel: f64,
    pub max_acc: f64,
    pub lambda1: f64,
    pub lambda2: f64,
    pub lambda3: f64,
    pub heading_preview_time_s: f64,
    pub pair_offsets: *const i32,
    pub base_dirs: *const f64,
    pub base_dirs_len: usize,
    pub grid_handle: *const LtScanGridHandle,
    pub astar_cb: Option<LtScanAStarSearchCallback>,
    pub astar_ctx: *mut c_void,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanOptInitInput {
    pub init_points: *const f64,
    pub cps_points: *const f64,
    pub cols: i32,
    pub order: i32,
    pub flag_first_init: u8,
    pub existing_pair_offsets: *const i32,
    pub existing_base_dirs: *const f64,
    pub existing_base_dirs_len: usize,
    pub grid_handle: *const LtScanGridHandle,
    pub astar_handle: *mut LtScanAStarHandle,
    pub astar_cb: Option<LtScanAStarSearchCallback>,
    pub astar_ctx: *mut c_void,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtScanOptInitOutput {
    pub pair_offsets: *const i32,
    pub base_dirs: *const f64,
    pub base_dirs_len: usize,
    pub flag_temp: *const u8,
    pub path_count: usize,
    pub path_offsets: *const usize,
    pub path_points_xyz: *const f64,
}

impl Default for LtScanOptInitOutput {
    fn default() -> Self {
        Self {
            pair_offsets: std::ptr::null(),
            base_dirs: std::ptr::null(),
            base_dirs_len: 0,
            flag_temp: std::ptr::null(),
            path_count: 0,
            path_offsets: std::ptr::null(),
            path_points_xyz: std::ptr::null(),
        }
    }
}

pub enum AStarBackend<'a> {
    Workspace,
    Direct(&'a mut DynAStar),
    Callback(&'a mut dyn FnMut(f64, [f64; 3], [f64; 3], &mut Vec<[f64; 3]>) -> i32),
}

pub enum ClearanceSource<'a> {
    None,
    Grid(ScanGridView<'a>),
    Fn(&'a dyn Fn([f64; 3], f64, f64, &mut [LtScanClearanceSample; 4]) -> i32),
}

impl<'a> ClearanceSource<'a> {
    #[inline]
    pub fn is_present(&self) -> bool {
        !matches!(self, ClearanceSource::None)
    }

    #[inline]
    pub fn measured_clearance_hits(
        &self,
        pt: [f64; 3],
        yaw: f64,
        clearance_m: f64,
        hits_out: &mut [LtScanClearanceSample; 4],
    ) -> i32 {
        match self {
            ClearanceSource::None => 0,
            ClearanceSource::Grid(grid) => {
                grid.measured_clearance_hits(pt, yaw, clearance_m, hits_out)
            }
            ClearanceSource::Fn(func) => func(pt, yaw, clearance_m, hits_out),
        }
    }
}

#[inline]
pub fn calc_smoothness_cost(
    q: &[f64],
    cols: usize,
    use_jerk: bool,
    grad_inout: &mut [f64],
) -> f64 {
    let mut cost = 0.0_f64;
    if use_jerk {
        if cols < 4 {
            return 0.0;
        }
        for i in 0..(cols - 3) {
            let b0 = 3 * i;
            let b1 = b0 + 3;
            let b2 = b0 + 6;
            let b3 = b0 + 9;
            let jx = q[b3] - 3.0 * q[b2] + 3.0 * q[b1] - q[b0];
            let jy = q[b3 + 1] - 3.0 * q[b2 + 1] + 3.0 * q[b1 + 1] - q[b0 + 1];
            let jz = q[b3 + 2] - 3.0 * q[b2 + 2] + 3.0 * q[b1 + 2] - q[b0 + 2];
            cost += jx * jx + jy * jy + jz * jz;

            let tjx = 2.0 * jx;
            let tjy = 2.0 * jy;
            let tjz = 2.0 * jz;

            grad_inout[b0] += -tjx;
            grad_inout[b0 + 1] += -tjy;
            grad_inout[b0 + 2] += -tjz;

            grad_inout[b1] += 3.0 * tjx;
            grad_inout[b1 + 1] += 3.0 * tjy;
            grad_inout[b1 + 2] += 3.0 * tjz;

            grad_inout[b2] += -3.0 * tjx;
            grad_inout[b2 + 1] += -3.0 * tjy;
            grad_inout[b2 + 2] += -3.0 * tjz;

            grad_inout[b3] += tjx;
            grad_inout[b3 + 1] += tjy;
            grad_inout[b3 + 2] += tjz;
        }
    } else {
        if cols < 3 {
            return 0.0;
        }
        for i in 0..(cols - 2) {
            let b0 = 3 * i;
            let b1 = b0 + 3;
            let b2 = b0 + 6;
            let ax = q[b2] - 2.0 * q[b1] + q[b0];
            let ay = q[b2 + 1] - 2.0 * q[b1 + 1] + q[b0 + 1];
            let az = q[b2 + 2] - 2.0 * q[b1 + 2] + q[b0 + 2];
            cost += ax * ax + ay * ay + az * az;

            let tax = 2.0 * ax;
            let tay = 2.0 * ay;
            let taz = 2.0 * az;

            grad_inout[b0] += tax;
            grad_inout[b0 + 1] += tay;
            grad_inout[b0 + 2] += taz;

            grad_inout[b1] += -2.0 * tax;
            grad_inout[b1 + 1] += -2.0 * tay;
            grad_inout[b1 + 2] += -2.0 * taz;

            grad_inout[b2] += tax;
            grad_inout[b2 + 1] += tay;
            grad_inout[b2 + 2] += taz;
        }
    }
    cost
}

#[inline]
pub fn calc_feasibility_cost(
    q: &[f64],
    cols: usize,
    ts: f64,
    max_vel: f64,
    max_acc: f64,
    grad_inout: &mut [f64],
) -> f64 {
    let mut cost = 0.0_f64;
    if cols < 2 || ts == 0.0 {
        return 0.0;
    }
    let ts_inv2 = 1.0 / ts / ts;

    // Velocity feasibility
    for i in 0..(cols - 1) {
        let b0 = 3 * i;
        let b1 = b0 + 3;
        for j in 0..3 {
            let vi = (q[b1 + j] - q[b0 + j]) / ts;
            if vi > max_vel {
                let diff = vi - max_vel;
                cost += diff * diff * ts_inv2;
                grad_inout[b0 + j] += -2.0 * diff / ts * ts_inv2;
                grad_inout[b1 + j] += 2.0 * diff / ts * ts_inv2;
            } else if vi < -max_vel {
                let diff = vi + max_vel;
                cost += diff * diff * ts_inv2;
                grad_inout[b0 + j] += -2.0 * diff / ts * ts_inv2;
                grad_inout[b1 + j] += 2.0 * diff / ts * ts_inv2;
            }
        }
    }

    // Acceleration feasibility
    if cols >= 3 {
        for i in 0..(cols - 2) {
            let b0 = 3 * i;
            let b1 = b0 + 3;
            let b2 = b0 + 6;
            for j in 0..3 {
                let ai = (q[b2 + j] - 2.0 * q[b1 + j] + q[b0 + j]) * ts_inv2;
                if ai > max_acc {
                    let diff = ai - max_acc;
                    cost += diff * diff;
                    grad_inout[b0 + j] += 2.0 * diff * ts_inv2;
                    grad_inout[b1 + j] += -4.0 * diff * ts_inv2;
                    grad_inout[b2 + j] += 2.0 * diff * ts_inv2;
                } else if ai < -max_acc {
                    let diff = ai + max_acc;
                    cost += diff * diff;
                    grad_inout[b0 + j] += 2.0 * diff * ts_inv2;
                    grad_inout[b1 + j] += -4.0 * diff * ts_inv2;
                    grad_inout[b2 + j] += 2.0 * diff * ts_inv2;
                }
            }
        }
    }

    cost
}

#[allow(clippy::too_many_arguments)]
#[inline]
pub fn calc_distance_cost_rebound(
    q: &[f64],
    cols: usize,
    order: usize,
    clearance: f64,
    lambda2: f64,
    new_lambda2: f64,
    pair_offsets: &[i32],
    base_dirs: &[f64],
    rebound_yaws: Option<&[f64]>,
    rebound_preview_yaws: Option<&[f64]>,
    rebound_measured: Option<&[u8]>,
    clearance_src: &ClearanceSource<'_>,
    grad_inout: &mut [f64],
) -> f64 {
    let mut cost = 0.0_f64;
    if cols <= 2 * order {
        return 0.0;
    }
    let end_idx = cols - order;
    let demarcation = clearance;
    let a = 3.0 * demarcation;
    let b = -3.0 * demarcation * demarcation;
    let c = demarcation * demarcation * demarcation;

    let measured_scale = if new_lambda2 > 0.0 {
        lambda2 / new_lambda2
    } else {
        0.0
    };
    let measured_arrays = match (rebound_yaws, rebound_preview_yaws, rebound_measured) {
        (Some(ry), Some(rpy), Some(rm))
            if measured_scale > 0.0
                && clearance > 0.0
                && clearance_src.is_present()
                && ry.len() == cols
                && rpy.len() == cols
                && rm.len() == cols =>
        {
            Some((ry, rpy, rm))
        }
        _ => None,
    };

    for i in order..end_idx {
        let qi = 3 * i;
        let qx = q[qi];
        let qy = q[qi + 1];
        let qz = q[qi + 2];

        if i + 1 < pair_offsets.len() {
            let p_start = pair_offsets[i].max(0) as usize;
            let p_end = pair_offsets[i + 1].max(0) as usize;
            for p in p_start..p_end {
                let off = 6 * p;
                if off + 6 > base_dirs.len() {
                    break;
                }
                let bx = base_dirs[off];
                let by = base_dirs[off + 1];
                let bz = base_dirs[off + 2];
                let dx = base_dirs[off + 3];
                let dy = base_dirs[off + 4];
                let dz = base_dirs[off + 5];

                let dist = (qx - bx) * dx + (qy - by) * dy + (qz - bz) * dz;
                let dist_err = clearance - dist;
                if dist_err < 0.0 {
                    // free outside clearance
                } else if dist_err < demarcation {
                    cost += dist_err * dist_err * dist_err;
                    let scale = -3.0 * dist_err * dist_err;
                    grad_inout[qi] += scale * dx;
                    grad_inout[qi + 1] += scale * dy;
                    grad_inout[qi + 2] += scale * dz;
                } else {
                    cost += a * dist_err * dist_err + b * dist_err + c;
                    let scale = -(2.0 * a * dist_err + b);
                    grad_inout[qi] += scale * dx;
                    grad_inout[qi + 1] += scale * dy;
                    grad_inout[qi + 2] += scale * dz;
                }
            }
        }

        if let Some((ry, rpy, rm)) = measured_arrays {
            if rm[i] != 0 {
                let yaw_tangent = ry[i];
                let yaw_preview = rpy[i];
                let yaw_diff =
                    (yaw_preview - yaw_tangent).sin().atan2((yaw_preview - yaw_tangent).cos());
                let yaw_count = if yaw_diff.abs() > 1e-4 { 2usize } else { 1usize };
                let yaws = [yaw_tangent, yaw_preview];
                let yaw_weight = MEASURED_CLEARANCE_WEIGHT * measured_scale / (yaw_count as f64);
                let pt = [qx, qy, qz];
                for &yaw in &yaws[..yaw_count] {
                    let mut hits = [LtScanClearanceSample::default(); 4];
                    let hit_count =
                        clearance_src.measured_clearance_hits(pt, yaw, clearance, &mut hits);
                    let n_hits = hit_count.clamp(0, 4) as usize;
                    for hit in &hits[..n_hits] {
                        if hit.distance_m >= clearance {
                            continue;
                        }
                        if hit.distance_m >= 0.0 {
                            let err = clearance - hit.distance_m;
                            cost += yaw_weight * 0.5 * err * err;
                            grad_inout[qi] += yaw_weight * (-err) * hit.normal_x;
                            grad_inout[qi + 1] += yaw_weight * (-err) * hit.normal_y;
                        } else {
                            cost += yaw_weight
                                * (0.5 * clearance * clearance + clearance * (-hit.distance_m));
                            grad_inout[qi] += yaw_weight * (-clearance) * hit.normal_x;
                            grad_inout[qi + 1] += yaw_weight * (-clearance) * hit.normal_y;
                        }
                    }
                }
            }
        }
    }

    cost
}

#[inline]
pub fn calc_fitness_cost(
    q: &[f64],
    cols: usize,
    order: usize,
    ref_pts: &[f64],
    grad_inout: &mut [f64],
) -> f64 {
    let mut cost = 0.0_f64;
    if order < 2 || cols <= order {
        return 0.0;
    }
    let end_idx = cols - order;
    let ref_count = ref_pts.len() / 3;
    if ref_count <= end_idx {
        return 0.0;
    }
    let a2 = 25.0_f64;
    let b2 = 1.0_f64;

    for i in (order - 1)..(end_idx + 1) {
        let b_prev = 3 * (i - 1);
        let b_cur = 3 * i;
        let b_next = 3 * (i + 1);
        let r_prev = 3 * (i - 1);
        let r_cur = 3 * i;
        let r_prev2 = 3 * (i - 2);

        let xx = (q[b_prev] + 4.0 * q[b_cur] + q[b_next]) / 6.0 - ref_pts[r_prev];
        let xy = (q[b_prev + 1] + 4.0 * q[b_cur + 1] + q[b_next + 1]) / 6.0 - ref_pts[r_prev + 1];
        let xz = (q[b_prev + 2] + 4.0 * q[b_cur + 2] + q[b_next + 2]) / 6.0 - ref_pts[r_prev + 2];

        let drx = ref_pts[r_cur] - ref_pts[r_prev2];
        let dry = ref_pts[r_cur + 1] - ref_pts[r_prev2 + 1];
        let drz = ref_pts[r_cur + 2] - ref_pts[r_prev2 + 2];
        let v_norm = (drx * drx + dry * dry + drz * drz).sqrt();
        let (vx, vy, vz) = if v_norm > 0.0 {
            (drx / v_norm, dry / v_norm, drz / v_norm)
        } else {
            (0.0, 0.0, 0.0)
        };

        let xdotv = xx * vx + xy * vy + xz * vz;
        let cx = xy * vz - xz * vy;
        let cy = xz * vx - xx * vz;
        let cz = xx * vy - xy * vx;

        cost += (xdotv * xdotv) / a2 + (cx * cx + cy * cy + cz * cz) / b2;

        let mwx = -vz * cy + vy * cz;
        let mwy = vz * cx - vx * cz;
        let mwz = -vy * cx + vx * cy;

        let s_lon = 2.0 * xdotv / a2;
        let s_lat = 2.0 / b2;
        let dfx = s_lon * vx + s_lat * mwx;
        let dfy = s_lon * vy + s_lat * mwy;
        let dfz = s_lon * vz + s_lat * mwz;

        grad_inout[b_prev] += dfx / 6.0;
        grad_inout[b_prev + 1] += dfy / 6.0;
        grad_inout[b_prev + 2] += dfz / 6.0;

        grad_inout[b_cur] += 4.0 * dfx / 6.0;
        grad_inout[b_cur + 1] += 4.0 * dfy / 6.0;
        grad_inout[b_cur + 2] += 4.0 * dfz / 6.0;

        grad_inout[b_next] += dfx / 6.0;
        grad_inout[b_next + 1] += dfy / 6.0;
        grad_inout[b_next + 2] += dfz / 6.0;
    }

    cost
}

#[allow(clippy::too_many_arguments)]
#[inline]
pub fn calc_moving_obj_cost(
    q: &[f64],
    cols: usize,
    order: usize,
    ts: f64,
    start_time_s: f64,
    clearance: f64,
    objs: &[LtScanOptMovingObj],
    grad_inout: &mut [f64],
) -> f64 {
    if cols <= 2 * order || objs.is_empty() || clearance <= 0.0 {
        return 0.0;
    }
    let mut cost = 0.0_f64;
    let end_idx = cols - order;
    for i in order..end_idx {
        let time = start_time_s + ((i - order) as f64 + (order as f64) * 0.5) * ts;
        let qi = 3 * i;
        let qx = q[qi];
        let qy = q[qi + 1];
        let qz = q[qi + 2];
        for obj in objs {
            if qz < obj.min_z || qz > obj.max_z {
                continue;
            }
            let ox = obj.start_x + obj.vel_x * time;
            let oy = obj.start_y + obj.vel_y * time;
            let dx = qx - ox;
            let dy = qy - oy;
            let center_dist = dx.hypot(dy);
            let safe_dist = clearance + obj.radius.max(0.0);
            let dist_err = safe_dist - center_dist;
            if dist_err > 0.0 {
                cost += dist_err * dist_err * dist_err;
                if center_dist > 1e-6 {
                    let scale = -3.0 * dist_err * dist_err / center_dist;
                    grad_inout[qi] += scale * dx;
                    grad_inout[qi + 1] += scale * dy;
                } else {
                    grad_inout[qi] += -3.0 * dist_err * dist_err;
                }
            }
        }
    }
    cost
}

#[allow(clippy::too_many_arguments)]
#[inline]
pub fn combine_rebound_after_smoothness(
    q: &[f64],
    cols: usize,
    order: usize,
    ts: f64,
    clearance: f64,
    max_vel: f64,
    max_acc: f64,
    lambda1: f64,
    lambda2: f64,
    new_lambda2: f64,
    lambda3: f64,
    pair_offsets: &[i32],
    base_dirs: &[f64],
    rebound_yaws: Option<&[f64]>,
    rebound_preview_yaws: Option<&[f64]>,
    rebound_measured: Option<&[u8]>,
    clearance_src: &ClearanceSource<'_>,
    f_smoothness: f64,
    g_smoothness: &[f64],
    g_distance_scratch: &mut [f64],
    g_feasibility_scratch: &mut [f64],
    grad_vars_out: &mut [f64],
) -> f64 {
    combine_rebound_after_smoothness_with_semantics(
        q,
        cols,
        order,
        ts,
        clearance,
        max_vel,
        max_acc,
        lambda1,
        lambda2,
        new_lambda2,
        lambda3,
        pair_offsets,
        base_dirs,
        rebound_yaws,
        rebound_preview_yaws,
        rebound_measured,
        clearance_src,
        f_smoothness,
        g_smoothness,
        g_distance_scratch,
        g_feasibility_scratch,
        None,
        grad_vars_out,
    )
}

#[allow(clippy::too_many_arguments)]
#[inline]
pub fn combine_rebound_after_smoothness_with_semantics(
    q: &[f64],
    cols: usize,
    order: usize,
    ts: f64,
    clearance: f64,
    max_vel: f64,
    max_acc: f64,
    lambda1: f64,
    lambda2: f64,
    new_lambda2: f64,
    lambda3: f64,
    pair_offsets: &[i32],
    base_dirs: &[f64],
    rebound_yaws: Option<&[f64]>,
    rebound_preview_yaws: Option<&[f64]>,
    rebound_measured: Option<&[u8]>,
    clearance_src: &ClearanceSource<'_>,
    f_smoothness: f64,
    g_smoothness: &[f64],
    g_distance_scratch: &mut [f64],
    g_feasibility_scratch: &mut [f64],
    sem_cost: Option<(&dyn Fn([f64; 3]) -> (f64, [f64; 2]), f64)>,
    grad_vars_out: &mut [f64],
) -> f64 {
    let total_elems = 3 * cols;
    g_distance_scratch[..total_elems].fill(0.0);
    g_feasibility_scratch[..total_elems].fill(0.0);

    let f_distance = calc_distance_cost_rebound(
        q,
        cols,
        order,
        clearance,
        lambda2,
        new_lambda2,
        pair_offsets,
        base_dirs,
        rebound_yaws,
        rebound_preview_yaws,
        rebound_measured,
        clearance_src,
        &mut g_distance_scratch[..total_elems],
    );
    let f_feasibility = calc_feasibility_cost(
        q,
        cols,
        ts,
        max_vel,
        max_acc,
        &mut g_feasibility_scratch[..total_elems],
    );

    let mut f_combine = lambda1 * f_smoothness + new_lambda2 * f_distance + lambda3 * f_feasibility;

    let var_offset = 3 * order;
    let end_id = cols.saturating_sub(order);
    let n_vars = grad_vars_out.len().min(total_elems.saturating_sub(var_offset));
    for k in 0..n_vars {
        let idx = var_offset + k;
        if idx % 3 == 2 {
            grad_vars_out[k] = 0.0;
        } else {
            grad_vars_out[k] = lambda1 * g_smoothness[idx]
                + new_lambda2 * g_distance_scratch[idx]
                + lambda3 * g_feasibility_scratch[idx];
        }
    }
    if let Some((sem_fn, lambda_sem)) = sem_cost {
        let eff_lambda = if new_lambda2 > 0.0 {
            lambda_sem.clamp(0.0, new_lambda2 * 0.9)
        } else {
            lambda_sem.max(0.0)
        };
        if eff_lambda > 0.0 && end_id > order {
            for i in order..end_id {
                let p = [q[3 * i], q[3 * i + 1], q[3 * i + 2]];
                let (pen, grad_xy) = sem_fn(p);
                if pen > 0.0 && pen.is_finite() {
                    f_combine += eff_lambda * pen;
                }
                let base_k = 3 * (i - order);
                if base_k + 1 < n_vars {
                    if grad_xy[0].is_finite() {
                        grad_vars_out[base_k] += eff_lambda * grad_xy[0];
                    }
                    if grad_xy[1].is_finite() {
                        grad_vars_out[base_k + 1] += eff_lambda * grad_xy[1];
                    }
                }
            }
        }
    }
    f_combine
}

#[allow(clippy::too_many_arguments)]
#[inline]
pub fn combine_cost_refine(
    q: &[f64],
    cols: usize,
    order: usize,
    ts: f64,
    max_vel: f64,
    max_acc: f64,
    lambda1: f64,
    lambda3: f64,
    lambda4: f64,
    ref_pts: &[f64],
    g_smooth_scratch: &mut [f64],
    g_fitness_scratch: &mut [f64],
    g_feasibility_scratch: &mut [f64],
    grad_vars_out: &mut [f64],
) -> f64 {
    let total_elems = 3 * cols;
    g_smooth_scratch[..total_elems].fill(0.0);
    g_fitness_scratch[..total_elems].fill(0.0);
    g_feasibility_scratch[..total_elems].fill(0.0);

    let f_smoothness =
        calc_smoothness_cost(q, cols, true, &mut g_smooth_scratch[..total_elems]);
    let f_fitness =
        calc_fitness_cost(q, cols, order, ref_pts, &mut g_fitness_scratch[..total_elems]);
    let f_feasibility = calc_feasibility_cost(
        q,
        cols,
        ts,
        max_vel,
        max_acc,
        &mut g_feasibility_scratch[..total_elems],
    );

    let f_combine = lambda1 * f_smoothness + lambda4 * f_fitness + lambda3 * f_feasibility;

    let var_offset = 3 * order;
    let n_vars = grad_vars_out.len().min(total_elems.saturating_sub(var_offset));
    for k in 0..n_vars {
        let idx = var_offset + k;
        if idx % 3 == 2 {
            grad_vars_out[k] = 0.0;
        } else {
            grad_vars_out[k] = lambda1 * g_smooth_scratch[idx]
                + lambda4 * g_fitness_scratch[idx]
                + lambda3 * g_feasibility_scratch[idx];
        }
    }
    f_combine
}

#[allow(clippy::too_many_arguments)]
#[inline]
pub fn eval_constrained_augmented(
    q: &[f64],
    cols: usize,
    order: usize,
    h: f64,
    max_vel: f64,
    max_acc: f64,
    lambda1: f64,
    lambda3: f64,
    lambda4: f64,
    ref_pts: &[f64],
    rho: f64,
    use_body_limits: bool,
    body_cos_yaw: f64,
    body_sin_yaw: f64,
    max_body_vx: f64,
    max_body_vy: f64,
    multipliers: &[f64],
    g_smooth_scratch: &mut [f64],
    g_fitness_scratch: &mut [f64],
    g_feasibility_scratch: &mut [f64],
    additional_scratch: &mut [f64],
    constraints_out: &mut [f64],
    grad_vars_out: &mut [f64],
) -> f64 {
    let mut cost = combine_cost_refine(
        q,
        cols,
        order,
        h,
        max_vel,
        max_acc,
        lambda1,
        lambda3,
        lambda4,
        ref_pts,
        g_smooth_scratch,
        g_fitness_scratch,
        g_feasibility_scratch,
        grad_vars_out,
    );

    let total_elems = 3 * cols;
    additional_scratch[..total_elems].fill(0.0);
    let acc_limit_sq = max_acc * max_acc;
    let vel_limit_sq = max_vel * max_vel;
    let inv_h2 = 1.0 / (h * h);
    let mut constraint = 0usize;

    let mut apply_penalty = |value: f64| -> f64 {
        constraints_out[constraint] = value;
        let multiplier = multipliers[constraint];
        constraint += 1;
        let shifted = (multiplier + rho * value).max(0.0);
        cost += (shifted * shifted - multiplier * multiplier) / (2.0 * rho);
        shifted
    };

    for i in 0..cols.saturating_sub(2) {
        let b0 = 3 * i;
        let b1 = b0 + 3;
        let b2 = b0 + 6;
        let ax = (q[b0] - 2.0 * q[b1] + q[b2]) * inv_h2;
        let ay = (q[b0 + 1] - 2.0 * q[b1 + 1] + q[b2 + 1]) * inv_h2;
        let az = (q[b0 + 2] - 2.0 * q[b1 + 2] + q[b2 + 2]) * inv_h2;
        let adjustable = (i + 2 >= order) && (i < cols - order);
        let margin = if adjustable {
            1e-6 * (1.0 - az * az / acc_limit_sq).max(0.0)
        } else {
            0.0
        };
        let weight = apply_penalty((ax * ax + ay * ay + az * az) / acc_limit_sq - 1.0 + margin);
        let scale = 2.0 * weight / (acc_limit_sq * h * h);
        let dx = scale * ax;
        let dy = scale * ay;
        let dz = scale * az;
        additional_scratch[b0] += dx;
        additional_scratch[b0 + 1] += dy;
        additional_scratch[b0 + 2] += dz;
        additional_scratch[b1] -= 2.0 * dx;
        additional_scratch[b1 + 1] -= 2.0 * dy;
        additional_scratch[b1 + 2] -= 2.0 * dz;
        additional_scratch[b2] += dx;
        additional_scratch[b2 + 1] += dy;
        additional_scratch[b2 + 2] += dz;
    }

    let body_axes = [
        [body_cos_yaw, body_sin_yaw, 0.0],
        [-body_sin_yaw, body_cos_yaw, 0.0],
    ];
    let body_limits = [max_body_vx, max_body_vy];

    for i in 1..cols.saturating_sub(2) {
        let b0 = 3 * i;
        let b1 = b0 + 3;
        let vx = (q[b1] - q[b0]) / h;
        let vy = (q[b1 + 1] - q[b0 + 1]) / h;
        let vz = (q[b1 + 2] - q[b0 + 2]) / h;
        let adjustable = (i + 1 >= order) && (i < cols - order);
        let margin = if adjustable {
            1e-6 * (1.0 - vz * vz / vel_limit_sq).max(0.0)
        } else {
            0.0
        };
        let weight = apply_penalty((vx * vx + vy * vy + vz * vz) / vel_limit_sq - 1.0 + margin);
        let scale = 2.0 * weight / (vel_limit_sq * h);
        let mut dx = scale * vx;
        let mut dy = scale * vy;
        let mut dz = scale * vz;

        if use_body_limits {
            for axis in 0..2 {
                let ax_vec = body_axes[axis];
                let body_vel = ax_vec[0] * vx + ax_vec[1] * vy + ax_vec[2] * vz;
                let lim_sq = body_limits[axis] * body_limits[axis];
                let axis_margin = if adjustable { 1e-6 } else { 0.0 };
                let axis_weight = apply_penalty(body_vel * body_vel / lim_sq - 1.0 + axis_margin);
                let axis_scale = 2.0 * axis_weight * body_vel / (lim_sq * h);
                dx += axis_scale * ax_vec[0];
                dy += axis_scale * ax_vec[1];
                dz += axis_scale * ax_vec[2];
            }
        }

        additional_scratch[b0] -= dx;
        additional_scratch[b0 + 1] -= dy;
        additional_scratch[b0 + 2] -= dz;
        additional_scratch[b1] += dx;
        additional_scratch[b1 + 1] += dy;
        additional_scratch[b1 + 2] += dz;
    }

    let var_offset = 3 * order;
    let n_vars = grad_vars_out.len().min(total_elems.saturating_sub(var_offset));
    for k in 0..n_vars {
        let idx = var_offset + k;
        if idx % 3 != 2 {
            grad_vars_out[k] += additional_scratch[idx];
        }
    }

    cost
}

// ============================================================================
// Outer L-BFGS / Augmented-Lagrangian / Rebound Solvers (ABI v5)
// ============================================================================

#[derive(Default)]
struct OptScratch {
    opt_vars: Vec<f64>,
    grad_eval: Vec<f64>,
    g_smooth: Vec<f64>,
    g_dist: Vec<f64>,
    g_fit: Vec<f64>,
    g_feas: Vec<f64>,
    g_add: Vec<f64>,
    multipliers: Vec<f64>,
    constraints: Vec<f64>,
    vel_ctrl: Vec<f64>,
    acc_ctrl: Vec<f64>,
    knots: Vec<f64>,
    rebound_yaws: Vec<f64>,
    rebound_preview_yaws: Vec<f64>,
    rebound_measured: Vec<u8>,
    base_points: Vec<Vec<[f64; 3]>>,
    directions: Vec<Vec<[f64; 3]>>,
    flag_temp: Vec<bool>,
    flag_temp_u8: Vec<u8>,
    flat_pair_offsets: Vec<i32>,
    flat_base_dirs: Vec<f64>,
    init_path_offsets: Vec<usize>,
    init_path_pts: Vec<[f64; 3]>,
    rebound_path_offsets: Vec<usize>,
    rebound_path_pts: Vec<[f64; 3]>,
    astar_cb_path: Vec<[f64; 3]>,
    safe_points: Vec<f64>,
    astar: DynAStar,
    astar_inited: bool,
}

/// Reusable workspace owned by `BsplineOptimizer` (or Rust callers) so outer
/// L-BFGS / Augmented-Lagrangian / rebound solves perform zero heap churn.
#[derive(Default)]
pub struct OptWorkspace {
    lbfgs: LbfgsWorkspace,
    scratch: OptScratch,
}

impl OptWorkspace {
    pub fn new() -> Self {
        Self::default()
    }

    #[inline]
    pub fn vel_scratch(&mut self) -> &mut Vec<f64> {
        &mut self.scratch.vel_ctrl
    }

    #[inline]
    pub fn init_pair_offsets(&self) -> &[i32] {
        &self.scratch.flat_pair_offsets
    }

    #[inline]
    pub fn init_base_dirs(&self) -> &[f64] {
        &self.scratch.flat_base_dirs
    }

    #[inline]
    pub fn init_flag_temp(&self) -> &[u8] {
        &self.scratch.flag_temp_u8
    }

    #[inline]
    pub fn init_path_offsets(&self) -> &[usize] {
        &self.scratch.init_path_offsets
    }

    #[inline]
    pub fn init_path_points(&self) -> &[[f64; 3]] {
        &self.scratch.init_path_pts
    }
}

#[inline(always)]
fn ok_lbfgs_code(result: i32) -> bool {
    matches!(
        result,
        LBFGS_CONVERGENCE | LBFGSERR_MAXIMUMITERATION | LBFGS_ALREADY_MINIMIZED | LBFGS_STOP
    )
}

#[inline(always)]
fn pt3(q: &[f64], col: usize) -> [f64; 3] {
    let b = 3 * col;
    [q[b], q[b + 1], q[b + 2]]
}

#[inline(always)]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline(always)]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline(always)]
fn norm3(v: [f64; 3]) -> f64 {
    dot3(v, v).sqrt()
}

#[inline(always)]
fn normalize3(v: [f64; 3]) -> [f64; 3] {
    let n = norm3(v);
    if n > 0.0 {
        [v[0] / n, v[1] / n, v[2] / n]
    } else {
        [0.0, 0.0, 0.0]
    }
}

#[inline(always)]
fn angle_diff(a: f64, b: f64) -> f64 {
    (a - b).sin().atan2((a - b).cos())
}

#[inline(always)]
fn estimate_segment_yaw(from: [f64; 3], to: [f64; 3]) -> f64 {
    (to[1] - from[1]).atan2(to[0] - from[0])
}

#[inline(always)]
fn estimate_control_point_yaw(q: &[f64], cols: usize, id: usize) -> f64 {
    if cols <= 1 {
        return 0.0;
    }
    let prev = id.saturating_sub(1);
    let next = (id + 1).min(cols - 1);
    estimate_segment_yaw(pt3(q, prev), pt3(q, next))
}

#[inline]
fn preview_col_step(preview_time_s: f64, interval_s: f64, col_count: usize) -> usize {
    if preview_time_s <= 0.0 || interval_s <= 1e-3 {
        return 0;
    }
    let max_step = (col_count as isize - 1).max(1);
    ((preview_time_s / interval_s).round() as isize).clamp(1, max_step) as usize
}

#[inline]
fn preview_col_yaw(
    q: &[f64],
    cols: usize,
    col: usize,
    lookahead_cols: usize,
    yaw_tangent: f64,
) -> f64 {
    if lookahead_cols == 0 {
        return yaw_tangent;
    }
    let preview_idx = (col + lookahead_cols).min(cols - 1);
    let dx = q[3 * preview_idx] - q[3 * col];
    let dy = q[3 * preview_idx + 1] - q[3 * col + 1];
    if dx * dx + dy * dy > 0.03 * 0.03 {
        dy.atan2(dx)
    } else {
        yaw_tangent
    }
}

#[inline]
fn build_uniform_cubic_knots(cols: usize, ts: f64, knots: &mut Vec<f64>) {
    let last_knot = cols + 3;
    knots.resize(last_knot + 1, 0.0);
    for (idx, k) in knots.iter_mut().enumerate().take(4) {
        *k = ((idx as isize) - 3) as f64 * ts;
    }
    for idx in 4..=last_knot {
        knots[idx] = knots[idx - 1] + ts;
    }
}

/// Exact port of `BsplineOptimizer::checkTrajectoryCollisionFree` against a
/// live `ScanGridView`.
#[allow(clippy::too_many_arguments)]
pub fn check_trajectory_collision_free(
    controls: &[f64],
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: &[f64],
    uniform_knots: bool,
    uniform_step: f64,
    heading_preview_time_s: f64,
    check_full_span: bool,
    grid: &ScanGridView<'_>,
    vel_ctrl_scratch: &mut Vec<f64>,
    out: &mut LtScanOptSolveOutput,
) -> bool {
    if cols <= degree
        || degree == 0
        || degree >= knots.len()
        || last_knot < 2 * degree
        || last_knot >= knots.len()
    {
        out.reason_code = LT_SCAN_OPT_REASON_COLLISION_AFTER_REFINE;
        out.collision_valid = 1;
        out.collision_state = -1;
        return false;
    }

    let tm = knots[degree];
    let tmp = knots[last_knot - degree];

    let vel_cols = cols - 1;
    let vel_degree = degree - 1;
    let vel_knots = &knots[1..knots.len() - 1];
    let vel_last_knot = last_knot - 2;
    vel_ctrl_scratch.resize(3 * vel_cols, 0.0);
    bspline::derivative_control_points(
        controls,
        3,
        cols,
        degree,
        knots,
        &mut vel_ctrl_scratch[..3 * vel_cols],
    );

    let eval_pos_t = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            controls,
            cols,
            degree,
            last_knot,
            knots,
            uniform_knots,
            uniform_step,
            t + knots[degree],
        )
    };
    let eval_vel_t = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            &vel_ctrl_scratch[..3 * vel_cols],
            vel_cols,
            vel_degree,
            vel_last_knot,
            vel_knots,
            uniform_knots,
            uniform_step,
            t + vel_knots[vel_degree],
        )
    };

    let mut heading: Option<f64> = None;
    let mut departure = LtScanClearanceDeparture {
        can_start: 1,
        ..LtScanClearanceDeparture::default()
    };
    let preview_dir = bspline::heading_direction_3d(
        controls,
        cols,
        degree,
        last_knot,
        knots,
        uniform_knots,
        uniform_step,
        &vel_ctrl_scratch[..3 * vel_cols],
        vel_cols,
        vel_degree,
        vel_last_knot,
        vel_knots,
        uniform_knots,
        uniform_step,
        0.0,
        heading_preview_time_s,
    );
    if preview_dir[0] * preview_dir[0] + preview_dir[1] * preview_dir[1] > 0.0 {
        departure.has_preview_yaw = 1;
        departure.preview_yaw = preview_dir[1].atan2(preview_dir[0]);
    }

    let start_pos = eval_pos_t(tm);
    let end_pos = eval_pos_t(tmp);
    let chord_norm = norm3(sub3(end_pos, start_pos));
    let resolution = grid.effective_resolution();
    let raw_step = (tmp - tm) / (chord_norm / resolution);
    let t_step = if raw_step.is_finite() && raw_step > 0.0 {
        0.01_f64.min(raw_step)
    } else {
        0.01_f64
    };
    let check_end = if check_full_span { tmp } else { tmp * 2.0 / 3.0 };

    let mut pos = start_pos;
    let mut vel = eval_vel_t(tm);
    let mut t = tm;
    while t < check_end || (departure.active != 0 && t < tmp) {
        let next_t = (t + t_step).min(tmp);
        let pos_next = eval_pos_t(next_t);
        let vel_next = eval_vel_t(next_t);
        let collision_state = grid.upstream_trajectory_occupancy(
            pos,
            vel,
            pos_next,
            vel_next,
            t - tm,
            next_t - tm,
            Some(&mut heading),
            Some(&mut departure),
        );
        if collision_state != 0 {
            out.reason_code = LT_SCAN_OPT_REASON_COLLISION_AFTER_REFINE;
            out.collision_valid = 1;
            out.collision_position = pos;
            out.collision_time_s = t;
            out.collision_state = collision_state;
            return false;
        }
        pos = pos_next;
        vel = vel_next;
        t += t_step;
    }

    if departure.active != 0 {
        out.reason_code = LT_SCAN_OPT_REASON_COLLISION_AFTER_REFINE;
        out.collision_valid = 1;
        out.collision_position = start_pos;
        out.collision_time_s = tm;
        out.collision_state = 1;
        return false;
    }

    out.reason_code = LT_SCAN_OPT_REASON_ACCEPTED;
    out.collision_valid = 0;
    true
}

/// Exact port of `BsplineOptimizer::refine_optimize()`.
#[allow(clippy::too_many_arguments)]
pub fn solve_refine(
    points_inout: &mut [f64],
    cols: usize,
    order: usize,
    bspline_interval: f64,
    max_vel: f64,
    max_acc: f64,
    lambda1: f64,
    lambda3: f64,
    lambda4: f64,
    heading_preview_time_s: f64,
    ref_pts: &[f64],
    grid: Option<&ScanGridView<'_>>,
    check_full_span: bool,
    ws: &mut OptWorkspace,
) -> LtScanOptSolveOutput {
    let mut out = LtScanOptSolveOutput::default();
    let total_elems = 3 * cols;
    let start_id = order;
    let end_id = cols.saturating_sub(order);
    let var_num = 3 * end_id.saturating_sub(start_id);

    let sc = &mut ws.scratch;
    sc.g_smooth.resize(total_elems, 0.0);
    sc.g_fit.resize(total_elems, 0.0);
    sc.g_feas.resize(total_elems, 0.0);
    sc.opt_vars.resize(var_num, 0.0);
    if var_num > 0 {
        sc.opt_vars[..var_num].copy_from_slice(&points_inout[3 * start_id..3 * start_id + var_num]);
    }

    let mut params = LtScanLbfgsParams::default();
    params.mem_size = 16;
    params.max_iterations = 200;
    params.g_epsilon = 0.001;

    let mut iter_num = 0i32;
    let (result, final_cost) = {
        let g_smooth = &mut sc.g_smooth[..total_elems];
        let g_fit = &mut sc.g_fit[..total_elems];
        let g_feas = &mut sc.g_feas[..total_elems];
        let mut eval = |x: &[f64], grad: &mut [f64]| -> f64 {
            points_inout[3 * start_id..3 * start_id + x.len()].copy_from_slice(x);
            let cost = combine_cost_refine(
                points_inout,
                cols,
                order,
                bspline_interval,
                max_vel,
                max_acc,
                lambda1,
                lambda3,
                lambda4,
                ref_pts,
                g_smooth,
                g_fit,
                g_feas,
                grad,
            );
            iter_num += 1;
            cost
        };
        lbfgs_optimize::<
            _,
            fn(&[f64], &[f64]) -> f64,
            fn(&[f64], &[f64], f64, f64, f64, f64, i32, i32, i32) -> i32,
        >(&mut sc.opt_vars[..var_num], &params, &mut ws.lbfgs, &mut eval, None, None)
    };

    out.optimizer_return_code_valid = 1;
    out.optimizer_return_code = result;
    out.final_cost = final_cost;
    out.iterations = iter_num;

    // Always expose solver's accepted variables even after line-search rollback.
    if var_num > 0 {
        points_inout[3 * start_id..3 * start_id + var_num].copy_from_slice(&sc.opt_vars[..var_num]);
    }

    if !ok_lbfgs_code(result) {
        out.reason_code = LT_SCAN_OPT_REASON_OPTIMIZER_ERROR;
        out.success = 0;
        return out;
    }

    if let Some(grid_view) = grid {
        build_uniform_cubic_knots(cols, bspline_interval, &mut sc.knots);
        let ok = check_trajectory_collision_free(
            points_inout,
            cols,
            3,
            cols + 3,
            &sc.knots,
            true,
            bspline_interval,
            heading_preview_time_s,
            check_full_span,
            grid_view,
            &mut sc.vel_ctrl,
            &mut out,
        );
        out.success = u8::from(ok);
    } else {
        out.reason_code = LT_SCAN_OPT_REASON_ACCEPTED;
        out.collision_valid = 0;
        out.success = 1;
    }
    out
}

/// Exact port of `BsplineOptimizer::refineConstrained()` (16-outer-iteration
/// Augmented Lagrangian with exact B-spline physical velocity/acceleration gate).
#[allow(clippy::too_many_arguments)]
pub fn solve_constrained(
    points_inout: &mut [f64],
    cols: usize,
    order: usize,
    ts: f64,
    max_vel: f64,
    max_acc: f64,
    lambda1: f64,
    lambda3: f64,
    lambda4: f64,
    heading_preview_time_s: f64,
    ref_pts: &[f64],
    use_body_limits_flag: bool,
    body_yaw: f64,
    max_body_vx: f64,
    max_body_vy: f64,
    grid: Option<&ScanGridView<'_>>,
    ws: &mut OptWorkspace,
) -> LtScanOptSolveOutput {
    let mut out = LtScanOptSolveOutput::default();
    let total_elems = 3 * cols;
    let start_id = order;
    let end_id = cols.saturating_sub(order);
    let var_num = 3 * end_id.saturating_sub(start_id);

    let use_body_limits = use_body_limits_flag && max_body_vx > 0.0 && max_body_vy > 0.0;
    let cos_yaw = body_yaw.cos();
    let sin_yaw = body_yaw.sin();
    let vel_constraints = if use_body_limits { 3usize } else { 1usize };
    let n_constraints = cols.saturating_sub(2) + vel_constraints * cols.saturating_sub(3);

    let sc = &mut ws.scratch;
    sc.g_smooth.resize(total_elems, 0.0);
    sc.g_fit.resize(total_elems, 0.0);
    sc.g_feas.resize(total_elems, 0.0);
    sc.g_add.resize(total_elems, 0.0);
    sc.opt_vars.resize(var_num, 0.0);
    sc.grad_eval.resize(var_num, 0.0);
    sc.multipliers.resize(n_constraints, 0.0);
    sc.multipliers[..n_constraints].fill(0.0);
    sc.constraints.resize(n_constraints, 0.0);
    sc.constraints[..n_constraints].fill(0.0);

    if var_num > 0 {
        sc.opt_vars[..var_num].copy_from_slice(&points_inout[3 * start_id..3 * start_id + var_num]);
    }

    let mut params = LtScanLbfgsParams::default();
    params.mem_size = 16;
    params.max_iterations = 200;
    params.past = 3;
    params.delta = 1e-8;

    let mut rho = 1.0_f64;
    let mut prev_violation = f64::INFINITY;
    let mut total_iters = 0i32;

    build_uniform_cubic_knots(cols, ts, &mut sc.knots);

    for _outer in 0..16 {
        params.g_epsilon = (prev_violation * 0.01).clamp(1e-8, 1e-4);

        let (result, final_cost) = {
            let g_smooth = &mut sc.g_smooth[..total_elems];
            let g_fit = &mut sc.g_fit[..total_elems];
            let g_feas = &mut sc.g_feas[..total_elems];
            let g_add = &mut sc.g_add[..total_elems];
            let mults = &sc.multipliers[..n_constraints];
            let cons = &mut sc.constraints[..n_constraints];
            let mut eval = |x: &[f64], grad: &mut [f64]| -> f64 {
                points_inout[3 * start_id..3 * start_id + x.len()].copy_from_slice(x);
                total_iters += 1;
                eval_constrained_augmented(
                    points_inout,
                    cols,
                    order,
                    ts,
                    max_vel,
                    max_acc,
                    lambda1,
                    lambda3,
                    lambda4,
                    ref_pts,
                    rho,
                    use_body_limits,
                    cos_yaw,
                    sin_yaw,
                    max_body_vx,
                    max_body_vy,
                    mults,
                    g_smooth,
                    g_fit,
                    g_feas,
                    g_add,
                    cons,
                    grad,
                )
            };
            lbfgs_optimize::<
                _,
                fn(&[f64], &[f64]) -> f64,
                fn(&[f64], &[f64], f64, f64, f64, f64, i32, i32, i32) -> i32,
            >(&mut sc.opt_vars[..var_num], &params, &mut ws.lbfgs, &mut eval, None, None)
        };

        // Re-evaluate solver's accepted variables to sync points_inout and constraints.
        if var_num > 0 {
            points_inout[3 * start_id..3 * start_id + var_num]
                .copy_from_slice(&sc.opt_vars[..var_num]);
        }
        let _ = eval_constrained_augmented(
            points_inout,
            cols,
            order,
            ts,
            max_vel,
            max_acc,
            lambda1,
            lambda3,
            lambda4,
            ref_pts,
            rho,
            use_body_limits,
            cos_yaw,
            sin_yaw,
            max_body_vx,
            max_body_vy,
            &sc.multipliers[..n_constraints],
            &mut sc.g_smooth[..total_elems],
            &mut sc.g_fit[..total_elems],
            &mut sc.g_feas[..total_elems],
            &mut sc.g_add[..total_elems],
            &mut sc.constraints[..n_constraints],
            &mut sc.grad_eval[..var_num],
        );

        out.optimizer_return_code_valid = 1;
        out.optimizer_return_code = result;
        out.final_cost = final_cost;
        out.iterations = total_iters;

        if !ok_lbfgs_code(result) {
            out.reason_code = LT_SCAN_OPT_REASON_OPTIMIZER_ERROR;
            out.success = 0;
            return out;
        }

        // Physical velocity & acceleration check matching refineConstrained() L894-915.
        let speed_ratio = |vel: [f64; 3]| -> f64 {
            let mut ratio = norm3(vel) / max_vel;
            if use_body_limits {
                let bvx = cos_yaw * vel[0] + sin_yaw * vel[1];
                let bvy = -sin_yaw * vel[0] + cos_yaw * vel[1];
                ratio = ratio
                    .max(bvx.abs() / max_body_vx)
                    .max(bvy.abs() / max_body_vy);
            }
            ratio
        };

        let vel_cols = cols - 1;
        let acc_cols = cols - 2;
        sc.vel_ctrl.resize(3 * vel_cols, 0.0);
        sc.acc_ctrl.resize(3 * acc_cols, 0.0);
        bspline::derivative_control_points(
            points_inout,
            3,
            cols,
            3,
            &sc.knots,
            &mut sc.vel_ctrl[..3 * vel_cols],
        );
        let vel_knots = &sc.knots[1..sc.knots.len() - 1];
        bspline::derivative_control_points(
            &sc.vel_ctrl[..3 * vel_cols],
            3,
            vel_cols,
            2,
            vel_knots,
            &mut sc.acc_ctrl[..3 * acc_cols],
        );

        let time_sum = sc.knots[cols] - sc.knots[3];
        let vel_last_knot = cols + 1;
        let v_start = bspline::evaluate_de_boor_3d(
            &sc.vel_ctrl[..3 * vel_cols],
            vel_cols,
            2,
            vel_last_knot,
            vel_knots,
            true,
            ts,
            vel_knots[2],
        );
        let v_end = bspline::evaluate_de_boor_3d(
            &sc.vel_ctrl[..3 * vel_cols],
            vel_cols,
            2,
            vel_last_knot,
            vel_knots,
            true,
            ts,
            time_sum + vel_knots[2],
        );
        let mut max_acc_norm = 0.0_f64;
        for i in 0..acc_cols {
            max_acc_norm = max_acc_norm.max(norm3(pt3(&sc.acc_ctrl, i)));
        }
        let mut physical_ratio = 1.0_f64
            .max(speed_ratio(v_start))
            .max(speed_ratio(v_end))
            .max((max_acc_norm / max_acc).sqrt());
        for i in 1..vel_cols.saturating_sub(1) {
            physical_ratio = physical_ratio.max(speed_ratio(pt3(&sc.vel_ctrl, i)));
        }

        if physical_ratio <= 1.0 + 1e-9 {
            if let Some(grid_view) = grid {
                let ok = check_trajectory_collision_free(
                    points_inout,
                    cols,
                    3,
                    cols + 3,
                    &sc.knots,
                    true,
                    ts,
                    heading_preview_time_s,
                    false,
                    grid_view,
                    &mut sc.vel_ctrl,
                    &mut out,
                );
                out.success = u8::from(ok);
            } else {
                out.reason_code = LT_SCAN_OPT_REASON_ACCEPTED;
                out.collision_valid = 0;
                out.success = 1;
            }
            return out;
        }

        let mut max_c = f64::NEG_INFINITY;
        for &c in &sc.constraints[..n_constraints] {
            if c > max_c {
                max_c = c;
            }
        }
        let violation = max_c.max(0.0);
        for i in 0..n_constraints {
            sc.multipliers[i] = (sc.multipliers[i] + rho * sc.constraints[i]).max(0.0);
        }
        if violation > prev_violation * 0.5 {
            rho *= 10.0;
        }
        prev_violation = violation;
    }

    out.reason_code = LT_SCAN_OPT_REASON_DYNAMIC_CONSTRAINT;
    out.success = 0;
    out
}

fn load_guides_into_scratch(
    sc: &mut OptScratch,
    cols: usize,
    pair_offsets: &[i32],
    base_dirs: &[f64],
) {
    sc.base_points.resize_with(cols, Vec::new);
    sc.directions.resize_with(cols, Vec::new);
    sc.flag_temp.resize(cols, false);
    for i in 0..cols {
        sc.base_points[i].clear();
        sc.directions[i].clear();
        sc.flag_temp[i] = false;
        if i + 1 < pair_offsets.len() {
            let p_start = pair_offsets[i].max(0) as usize;
            let p_end = pair_offsets[i + 1].max(0) as usize;
            for p in p_start..p_end {
                let off = 6 * p;
                if off + 6 > base_dirs.len() {
                    break;
                }
                sc.base_points[i].push([base_dirs[off], base_dirs[off + 1], base_dirs[off + 2]]);
                sc.directions[i].push([
                    base_dirs[off + 3],
                    base_dirs[off + 4],
                    base_dirs[off + 5],
                ]);
            }
        }
    }
    sync_flat_guides(sc, cols);
}

fn sync_flat_guides(sc: &mut OptScratch, cols: usize) {
    sc.flat_pair_offsets.resize(cols + 1, 0);
    sc.flat_base_dirs.clear();
    for i in 0..cols {
        sc.flat_pair_offsets[i] = (sc.flat_base_dirs.len() / 6) as i32;
        let pairs = sc.directions[i].len().min(sc.base_points[i].len());
        for j in 0..pairs {
            let bp = sc.base_points[i][j];
            let dir = sc.directions[i][j];
            sc.flat_base_dirs
                .extend_from_slice(&[bp[0], bp[1], bp[2], dir[0], dir[1], dir[2]]);
        }
    }
    sc.flat_pair_offsets[cols] = (sc.flat_base_dirs.len() / 6) as i32;
}

fn sync_flag_temp_u8(sc: &mut OptScratch, cols: usize) {
    sc.flag_temp_u8.resize(cols, 0);
    for i in 0..cols {
        sc.flag_temp_u8[i] = u8::from(sc.flag_temp.get(i).copied().unwrap_or(false));
    }
}

fn capture_rebound_yaws(
    sc: &mut OptScratch,
    points: &[f64],
    cols: usize,
    interval: f64,
    heading_preview_time_s: f64,
    grid: Option<&ScanGridView<'_>>,
    allow_guided: bool,
) {
    sc.rebound_yaws.resize(cols, 0.0);
    sc.rebound_preview_yaws.resize(cols, 0.0);
    sc.rebound_measured.resize(cols, 0);
    let fixed_heading = grid.map_or(false, |g| g.has_fixed_body_heading());
    let lookahead_cols = if fixed_heading {
        0
    } else {
        preview_col_step(heading_preview_time_s, interval, cols)
    };
    for i in 0..cols {
        let yaw_tangent = estimate_control_point_yaw(points, cols, i);
        sc.rebound_yaws[i] = yaw_tangent;
        sc.rebound_preview_yaws[i] = preview_col_yaw(points, cols, i, lookahead_cols, yaw_tangent);
        let enabled = sc.directions[i].is_empty()
            || (allow_guided
                && grid.map_or(false, |g| g.cylinder_occupancy(pt3(points, i), yaw_tangent) == 0));
        sc.rebound_measured[i] = u8::from(enabled);
    }
}

#[allow(clippy::too_many_arguments)]
fn run_astar_append(
    astar_internal: &mut DynAStar,
    astar_inited: &mut bool,
    cb_path: &mut Vec<[f64; 3]>,
    grid: &ScanGridView<'_>,
    astar: &mut AStarBackend<'_>,
    step_size: f64,
    start: [f64; 3],
    end: [f64; 3],
    pts_out: &mut Vec<[f64; 3]>,
    offsets_out: &mut Vec<usize>,
) -> (i32, usize) {
    match astar {
        AStarBackend::Direct(engine) => {
            let ret = engine.search_with_grid(step_size, start, end, *grid, None);
            if ret != LT_SCAN_ASTAR_SUCCESS {
                return (ret, 0);
            }
            let path = engine.path();
            if path.len() < 2 {
                return (ret, path.len());
            }
            pts_out.extend_from_slice(path);
            offsets_out.push(pts_out.len());
            (ret, path.len())
        }
        AStarBackend::Callback(cb) => {
            cb_path.clear();
            let ret = cb(step_size, start, end, cb_path);
            if ret != LT_SCAN_ASTAR_SUCCESS {
                return (ret, 0);
            }
            if cb_path.len() < 2 {
                return (ret, cb_path.len());
            }
            pts_out.extend_from_slice(cb_path);
            offsets_out.push(pts_out.len());
            (ret, cb_path.len())
        }
        AStarBackend::Workspace => {
            if !*astar_inited {
                astar_internal.init_pool([100, 100, 100]);
                *astar_inited = true;
            }
            let ret = astar_internal.search_with_grid(step_size, start, end, *grid, None);
            if ret != LT_SCAN_ASTAR_SUCCESS {
                return (ret, 0);
            }
            let path = astar_internal.path();
            if path.len() < 2 {
                return (ret, path.len());
            }
            pts_out.extend_from_slice(path);
            offsets_out.push(pts_out.len());
            (ret, path.len())
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn check_collision_and_rebound(
    sc: &mut OptScratch,
    points: &[f64],
    cols: usize,
    order: usize,
    grid: &ScanGridView<'_>,
    astar: &mut AStarBackend<'_>,
    force_stop_type: &Cell<u8>,
    out: &mut LtScanOptSolveOutput,
) -> bool {
    let end_idx = cols - order;
    let resolution = grid.effective_resolution();
    let mut segment_ids: Vec<(usize, usize)> = Vec::new();
    let mut flag_new_obs_valid = false;
    let mut first_occ_pos = [0.0_f64; 3];
    let mut first_occ_state = 0i32;

    let i_end = end_idx - (end_idx - order) / 3;
    let mut i = order.saturating_sub(1);
    while i <= i_end {
        let p_i = pt3(points, i);
        let collision_state = grid.cylinder_occupancy(p_i, estimate_control_point_yaw(points, cols, i));
        let mut occ = collision_state != 0;

        if occ {
            for k in 0..sc.directions[i].len() {
                let diff = sub3(p_i, sc.base_points[i][k]);
                if dot3(diff, sc.directions[i][k]) < resolution {
                    occ = false;
                    break;
                }
            }
        }

        if occ {
            if !flag_new_obs_valid {
                first_occ_pos = p_i;
                first_occ_state = collision_state;
            }
            flag_new_obs_valid = true;

            let mut in_id = 0usize;
            let mut j_back = i as isize - 1;
            while j_back >= 0 {
                let jb = j_back as usize;
                let b_occ = grid.cylinder_occupancy(
                    pt3(points, jb),
                    estimate_control_point_yaw(points, cols, jb),
                ) != 0;
                if !b_occ {
                    in_id = jb;
                    break;
                }
                j_back -= 1;
            }

            let mut out_id = cols;
            let mut j_fwd = i + 1;
            while j_fwd < cols {
                let f_occ = grid.cylinder_occupancy(
                    pt3(points, j_fwd),
                    estimate_control_point_yaw(points, cols, j_fwd),
                ) != 0;
                if !f_occ {
                    out_id = j_fwd;
                    break;
                }
                j_fwd += 1;
            }
            if j_fwd >= cols {
                out.reason_code = LT_SCAN_OPT_REASON_COLLISION_NO_FREE_EXIT;
                out.collision_valid = 1;
                out.collision_position = p_i;
                out.collision_time_s = -1.0;
                out.collision_state = collision_state;
                force_stop_type.set(FORCE_STOP_ERROR);
                return false;
            }

            segment_ids.push((in_id, out_id));
            // Match C++ `i = j + 1;` followed by `for (...; ++i)` increment.
            i = j_fwd + 2;
            continue;
        }
        i += 1;
    }

    if !flag_new_obs_valid {
        return false;
    }

    sc.rebound_path_offsets.clear();
    sc.rebound_path_offsets.push(0);
    sc.rebound_path_pts.clear();
    let mut seg_idx = 0usize;
    while seg_idx < segment_ids.len() {
        let in_pt = pt3(points, segment_ids[seg_idx].0);
        let out_pt = pt3(points, segment_ids[seg_idx].1);
        let (ret, path_len) = run_astar_append(
            &mut sc.astar,
            &mut sc.astar_inited,
            &mut sc.astar_cb_path,
            grid,
            astar,
            resolution,
            in_pt,
            out_pt,
            &mut sc.rebound_path_pts,
            &mut sc.rebound_path_offsets,
        );
        if ret == LT_SCAN_ASTAR_SUCCESS {
            if path_len < 2 {
                segment_ids.remove(seg_idx);
                continue;
            }
            seg_idx += 1;
        } else if ret == LT_SCAN_ASTAR_SEARCH_ERROR && seg_idx + 1 < segment_ids.len() {
            segment_ids[seg_idx].1 = segment_ids[seg_idx + 1].1;
            segment_ids.remove(seg_idx + 1);
        } else {
            segment_ids.remove(seg_idx);
        }
    }

    let mut added_guide = false;
    let path_count = sc.rebound_path_offsets.len().saturating_sub(1);
    for (idx, &(seg_first, seg_second)) in segment_ids.iter().enumerate() {
        if idx >= path_count {
            continue;
        }
        let p_start = sc.rebound_path_offsets[idx];
        let p_end = sc.rebound_path_offsets[idx + 1];
        if p_end < p_start + 2 {
            continue;
        }
        let path = &sc.rebound_path_pts[p_start..p_end];

        // Step 1
        for j in seg_first..=seg_second {
            sc.flag_temp[j] = false;
        }

        // Step 2
        let mut got_intersection_id: isize = -1;
        for j in (seg_first + 1)..seg_second {
            let mut intersection_found = false;
            let ctrl_pts_law = sub3(pt3(points, j + 1), pt3(points, j - 1));
            let mut intersection_point = [0.0_f64; 3];
            let mut astar_id: isize = (path.len() / 2) as isize;
            let p_j = pt3(points, j);
            let mut val = dot3(sub3(path[astar_id as usize], p_j), ctrl_pts_law);
            let last_val = val;

            while astar_id >= 0 && (astar_id as usize) < path.len() {
                let last_astar_id = astar_id as usize;
                if val >= 0.0 {
                    astar_id -= 1;
                } else {
                    astar_id += 1;
                }
                if astar_id < 0 || (astar_id as usize) >= path.len() {
                    break;
                }
                let cur_id = astar_id as usize;
                val = dot3(sub3(path[cur_id], p_j), ctrl_pts_law);

                if val * last_val <= 0.0 && (val.abs() > 0.0 || last_val.abs() > 0.0) {
                    let seg_vec = sub3(path[cur_id], path[last_astar_id]);
                    let denom = dot3(ctrl_pts_law, seg_vec);
                    if denom.abs() < 1e-8 {
                        break;
                    }
                    let t = dot3(ctrl_pts_law, sub3(p_j, path[cur_id])) / denom;
                    intersection_point = [
                        path[cur_id][0] + seg_vec[0] * t,
                        path[cur_id][1] + seg_vec[1] * t,
                        path[cur_id][2] + seg_vec[2] * t,
                    ];
                    intersection_found = true;
                    break;
                }
            }

            if intersection_found {
                let diff = sub3(intersection_point, p_j);
                let length = norm3(diff);
                if length > 1e-5 {
                    let yaw_j = estimate_control_point_yaw(points, cols, j);
                    let mut a = length;
                    while a >= 0.0 {
                        let frac = a / length;
                        let sample_pt = [
                            frac * intersection_point[0] + (1.0 - frac) * p_j[0],
                            frac * intersection_point[1] + (1.0 - frac) * p_j[1],
                            frac * intersection_point[2] + (1.0 - frac) * p_j[2],
                        ];
                        let occ = grid.cylinder_occupancy(sample_pt, yaw_j) != 0;
                        if occ || a < resolution {
                            if occ {
                                a += resolution;
                            }
                            let f2 = a / length;
                            let bp = [
                                f2 * intersection_point[0] + (1.0 - f2) * p_j[0],
                                f2 * intersection_point[1] + (1.0 - f2) * p_j[1],
                                f2 * intersection_point[2] + (1.0 - f2) * p_j[2],
                            ];
                            sc.base_points[j].push(bp);
                            sc.directions[j].push(normalize3(diff));
                            sc.flag_temp[j] = true;
                            got_intersection_id = j as isize;
                            break;
                        }
                        a -= resolution;
                    }
                }
            }
        }

        // Step 3
        if got_intersection_id >= 0 {
            added_guide = true;
            let gid = got_intersection_id as usize;
            for j in (gid + 1)..=seg_second {
                if !sc.flag_temp[j] {
                    if let (Some(&bp), Some(&dir)) =
                        (sc.base_points[j - 1].last(), sc.directions[j - 1].last())
                    {
                        sc.base_points[j].push(bp);
                        sc.directions[j].push(dir);
                    }
                }
            }
            for j in (seg_first..gid).rev() {
                if !sc.flag_temp[j] {
                    if let (Some(&bp), Some(&dir)) =
                        (sc.base_points[j + 1].last(), sc.directions[j + 1].last())
                    {
                        sc.base_points[j].push(bp);
                        sc.directions[j].push(dir);
                    }
                }
            }
        }
    }

    sync_flat_guides(sc, cols);
    if !added_guide {
        let has_any_guide = (order..end_idx).any(|idx| !sc.directions[idx].is_empty());
        if !has_any_guide {
            out.reason_code = LT_SCAN_OPT_REASON_ASTAR_SEARCH_FAILED;
            out.collision_valid = 1;
            out.collision_position = first_occ_pos;
            out.collision_time_s = -1.0;
            out.collision_state = first_occ_state;
            force_stop_type.set(FORCE_STOP_ERROR);
            return false;
        }
    }

    force_stop_type.set(FORCE_STOP_REBOUND);
    true
}

/// Exact port of `BsplineOptimizer::initControlPoints` running chord sampling,
/// segment detection, A* search, obstacle surface back-trace, guide propagation,
/// and guide flattening in one pass inside `OptScratch`.
#[allow(clippy::too_many_arguments)]
fn init_control_points_in_scratch(
    sc: &mut OptScratch,
    init_points: &[f64],
    cps_points: &[f64],
    cols: usize,
    order: usize,
    flag_first_init: bool,
    grid: &ScanGridView<'_>,
    astar: &mut AStarBackend<'_>,
) {
    sc.init_path_offsets.clear();
    sc.init_path_offsets.push(0);
    sc.init_path_pts.clear();

    if flag_first_init {
        sc.base_points.resize_with(cols, Vec::new);
        sc.directions.resize_with(cols, Vec::new);
        sc.flag_temp.resize(cols, false);
        for i in 0..cols {
            sc.base_points[i].clear();
            sc.directions[i].clear();
            sc.flag_temp[i] = false;
        }
    } else {
        if sc.base_points.len() < cols {
            sc.base_points.resize_with(cols, Vec::new);
        }
        if sc.directions.len() < cols {
            sc.directions.resize_with(cols, Vec::new);
        }
        if sc.flag_temp.len() < cols {
            sc.flag_temp.resize(cols, false);
        }
    }

    const ENOUGH_INTERVAL: i32 = 2;
    let resolution = grid.effective_resolution();
    if !resolution.is_finite()
        || resolution <= 0.0
        || cols == 0
        || init_points.len() < 3 * cols
        || cps_points.len() < 3 * cols
    {
        sync_flat_guides(sc, cols);
        sync_flag_temp_u8(sc, cols);
        return;
    }

    let mut in_id: isize = -1;
    let mut out_id: isize = -1;
    let mut segment_ids: Vec<(usize, usize)> = Vec::new();
    let mut same_occ_state_times = ENOUGH_INTERVAL + 1;
    let mut last_occ = false;
    let mut flag_got_start = false;
    let mut flag_got_end = false;
    let mut flag_got_end_maybe = false;

    let cols_i = cols as isize;
    let order_i = order as isize;
    let i_end = cols_i - order_i - (cols_i - 2 * order_i) / 3;
    if order >= 1 && i_end >= order_i && (i_end as usize) < cols {
        for i in order..=(i_end as usize) {
            // Sample each control-point chord at <= resolution/2; global endpoint chord
            // collapses on U-turns or closed loops and can skip interior obstacles.
            let p_prev = pt3(init_points, i - 1);
            let p_cur = pt3(init_points, i);
            let seg_len = norm3(sub3(p_cur, p_prev));
            let steps = ((2.0 * seg_len / resolution).ceil() as usize).max(1);
            let sample_yaw = estimate_segment_yaw(p_prev, p_cur);
            for k in 0..=steps {
                let a = 1.0 - (k as f64) / (steps as f64);
                let sample_pt = [
                    a * p_prev[0] + (1.0 - a) * p_cur[0],
                    a * p_prev[1] + (1.0 - a) * p_cur[1],
                    a * p_prev[2] + (1.0 - a) * p_cur[2],
                ];
                let occ = grid.cylinder_occupancy(sample_pt, sample_yaw) != 0;

                if occ && !last_occ {
                    if same_occ_state_times > ENOUGH_INTERVAL || i == order {
                        in_id = (i as isize) - 1;
                        flag_got_start = true;
                    }
                    same_occ_state_times = 0;
                    flag_got_end_maybe = false;
                } else if !occ && last_occ {
                    out_id = i as isize;
                    flag_got_end_maybe = true;
                    same_occ_state_times = 0;
                } else {
                    same_occ_state_times += 1;
                }

                if flag_got_end_maybe
                    && (same_occ_state_times > ENOUGH_INTERVAL || i == cols - order)
                {
                    flag_got_end_maybe = false;
                    flag_got_end = true;
                }

                last_occ = occ;

                if flag_got_start && flag_got_end {
                    flag_got_start = false;
                    flag_got_end = false;
                    if in_id >= 0 && out_id >= in_id && (out_id as usize) < cols {
                        segment_ids.push((in_id as usize, out_id as usize));
                    }
                }
            }
        }
    }

    for &(seg_in, seg_out) in &segment_ids {
        let (ret, path_len) = run_astar_append(
            &mut sc.astar,
            &mut sc.astar_inited,
            &mut sc.astar_cb_path,
            grid,
            astar,
            resolution,
            pt3(init_points, seg_in),
            pt3(init_points, seg_out),
            &mut sc.init_path_pts,
            &mut sc.init_path_offsets,
        );
        if ret != LT_SCAN_ASTAR_SUCCESS || path_len < 2 {
            sync_flat_guides(sc, cols);
            sync_flag_temp_u8(sc, cols);
            return;
        }
    }

    let path_count = sc.init_path_offsets.len().saturating_sub(1);
    for (idx, &(seg_first, seg_second)) in segment_ids.iter().enumerate() {
        if idx >= path_count {
            continue;
        }
        let p_start = sc.init_path_offsets[idx];
        let p_end = sc.init_path_offsets[idx + 1];
        if p_end < p_start + 2 {
            continue;
        }
        let path = &sc.init_path_pts[p_start..p_end];

        for j in seg_first..=seg_second {
            sc.flag_temp[j] = false;
        }

        let mut got_intersection_id: isize = -1;
        for j in (seg_first + 1)..seg_second {
            let mut intersection_found = false;
            let ctrl_pts_law = sub3(pt3(cps_points, j + 1), pt3(cps_points, j - 1));
            let mut intersection_point = [0.0_f64; 3];
            let mut astar_id: isize = (path.len() / 2) as isize;
            let p_j = pt3(cps_points, j);
            let mut val = dot3(sub3(path[astar_id as usize], p_j), ctrl_pts_law);
            let last_val = val;

            while astar_id >= 0 && (astar_id as usize) < path.len() {
                let last_astar_id = astar_id as usize;
                if val >= 0.0 {
                    astar_id -= 1;
                } else {
                    astar_id += 1;
                }
                if astar_id < 0 || (astar_id as usize) >= path.len() {
                    break;
                }
                let cur_id = astar_id as usize;
                val = dot3(sub3(path[cur_id], p_j), ctrl_pts_law);

                if val * last_val <= 0.0 && (val.abs() > 0.0 || last_val.abs() > 0.0) {
                    let seg_vec = sub3(path[cur_id], path[last_astar_id]);
                    let denom = dot3(ctrl_pts_law, seg_vec);
                    if denom.abs() < 1e-8 {
                        break;
                    }
                    let t = dot3(ctrl_pts_law, sub3(p_j, path[cur_id])) / denom;
                    intersection_point = [
                        path[cur_id][0] + seg_vec[0] * t,
                        path[cur_id][1] + seg_vec[1] * t,
                        path[cur_id][2] + seg_vec[2] * t,
                    ];
                    intersection_found = true;
                    break;
                }
            }

            if intersection_found {
                let diff = sub3(intersection_point, p_j);
                let length = norm3(diff);
                if length > 1e-5 {
                    let yaw_j = estimate_control_point_yaw(cps_points, cols, j);
                    let mut a = length;
                    while a >= 0.0 {
                        let frac = a / length;
                        let sample_pt = [
                            frac * intersection_point[0] + (1.0 - frac) * p_j[0],
                            frac * intersection_point[1] + (1.0 - frac) * p_j[1],
                            frac * intersection_point[2] + (1.0 - frac) * p_j[2],
                        ];
                        let occ = grid.cylinder_occupancy(sample_pt, yaw_j) != 0;
                        if occ || a < resolution {
                            if occ {
                                a += resolution;
                            }
                            let f2 = a / length;
                            let bp = [
                                f2 * intersection_point[0] + (1.0 - f2) * p_j[0],
                                f2 * intersection_point[1] + (1.0 - f2) * p_j[1],
                                f2 * intersection_point[2] + (1.0 - f2) * p_j[2],
                            ];
                            sc.base_points[j].push(bp);
                            sc.directions[j].push(normalize3(diff));
                            sc.flag_temp[j] = true;
                            got_intersection_id = j as isize;
                            break;
                        }
                        a -= resolution;
                    }
                }
            }
        }

        // Corner case: short segment (length == 1)
        if seg_second == seg_first + 1 {
            let p_first = pt3(cps_points, seg_first);
            let p_second = pt3(cps_points, seg_second);
            let ctrl_pts_law = sub3(p_second, p_first);
            let middle_point = [
                0.5 * (p_second[0] + p_first[0]),
                0.5 * (p_second[1] + p_first[1]),
                0.5 * (p_second[2] + p_first[2]),
            ];
            let mut astar_id: isize = (path.len() / 2) as isize;
            let mut val = dot3(sub3(path[astar_id as usize], middle_point), ctrl_pts_law);
            let last_val = val;

            while astar_id >= 0 && (astar_id as usize) < path.len() {
                let last_astar_id = astar_id as usize;
                if val >= 0.0 {
                    astar_id -= 1;
                } else {
                    astar_id += 1;
                }
                if astar_id < 0 || (astar_id as usize) >= path.len() {
                    break;
                }
                let cur_id = astar_id as usize;
                val = dot3(sub3(path[cur_id], middle_point), ctrl_pts_law);

                if val * last_val <= 0.0 && (val.abs() > 0.0 || last_val.abs() > 0.0) {
                    let seg_vec = sub3(path[cur_id], path[last_astar_id]);
                    let denom = dot3(ctrl_pts_law, seg_vec);
                    if denom.abs() < 1e-8 {
                        break;
                    }
                    let t = dot3(ctrl_pts_law, sub3(middle_point, path[cur_id])) / denom;
                    let intersection_point = [
                        path[cur_id][0] + seg_vec[0] * t,
                        path[cur_id][1] + seg_vec[1] * t,
                        path[cur_id][2] + seg_vec[2] * t,
                    ];
                    let diff = sub3(intersection_point, middle_point);
                    if norm3(diff) > 0.01 {
                        sc.flag_temp[seg_first] = true;
                        sc.base_points[seg_first].push(p_first);
                        sc.directions[seg_first].push(normalize3(diff));
                        got_intersection_id = seg_first as isize;
                    }
                    break;
                }
            }
        }

        if got_intersection_id >= 0 {
            let gid = got_intersection_id as usize;
            for j in (gid + 1)..=seg_second {
                if !sc.flag_temp[j] {
                    if let (Some(&bp), Some(&dir)) =
                        (sc.base_points[j - 1].last(), sc.directions[j - 1].last())
                    {
                        sc.base_points[j].push(bp);
                        sc.directions[j].push(dir);
                    }
                }
            }
            for j in (seg_first..gid).rev() {
                if !sc.flag_temp[j] {
                    if let (Some(&bp), Some(&dir)) =
                        (sc.base_points[j + 1].last(), sc.directions[j + 1].last())
                    {
                        sc.base_points[j].push(bp);
                        sc.directions[j].push(dir);
                    }
                }
            }
        }
    }

    sync_flat_guides(sc, cols);
    sync_flag_temp_u8(sc, cols);
}

/// Public entry for `BsplineOptimizer::initControlPoints`, populating `ws`
/// with flattened guides, `flag_temp`, and A* segment paths.
#[allow(clippy::too_many_arguments)]
pub fn init_control_points(
    init_points: &[f64],
    cps_points: &[f64],
    cols: usize,
    order: usize,
    flag_first_init: bool,
    existing_pair_offsets: &[i32],
    existing_base_dirs: &[f64],
    grid: &ScanGridView<'_>,
    mut astar: AStarBackend<'_>,
    ws: &mut OptWorkspace,
) {
    if !flag_first_init {
        load_guides_into_scratch(&mut ws.scratch, cols, existing_pair_offsets, existing_base_dirs);
    }
    init_control_points_in_scratch(
        &mut ws.scratch,
        init_points,
        cps_points,
        cols,
        order,
        flag_first_init,
        grid,
        &mut astar,
    );
}

#[allow(clippy::too_many_arguments)]
#[allow(clippy::too_many_arguments)]
fn polish_clearance(
    points_inout: &mut [f64],
    cols: usize,
    order: usize,
    bspline_interval: f64,
    clearance: f64,
    max_vel: f64,
    max_acc: f64,
    lambda1: f64,
    lambda2: f64,
    new_lambda2: f64,
    lambda3: f64,
    heading_preview_time_s: f64,
    grid: &ScanGridView<'_>,
    sem_cost: Option<(&dyn Fn([f64; 3]) -> (f64, [f64; 2]), f64)>,
    ws: &mut OptWorkspace,
    out: &mut LtScanOptSolveOutput,
) {
    if clearance <= 0.0 || lambda2 <= 0.0 || cols <= 2 * order {
        return;
    }

    let sc = &mut ws.scratch;
    let fixed_heading = grid.has_fixed_body_heading();
    let lookahead_cols = if fixed_heading {
        0
    } else {
        preview_col_step(heading_preview_time_s, bspline_interval, cols)
    };

    let mut needs_polish = false;
    for i in order..(cols - order) {
        if needs_polish {
            break;
        }
        let yaw_tangent = estimate_control_point_yaw(points_inout, cols, i);
        if grid.cylinder_occupancy(pt3(points_inout, i), yaw_tangent) != 0 {
            continue;
        }
        let yaw_preview = preview_col_yaw(points_inout, cols, i, lookahead_cols, yaw_tangent);
        let stale = i >= sc.rebound_measured.len()
            || sc.rebound_measured[i] == 0
            || i >= sc.rebound_yaws.len()
            || angle_diff(yaw_tangent, sc.rebound_yaws[i]).abs() > 0.15
            || i >= sc.rebound_preview_yaws.len()
            || angle_diff(yaw_preview, sc.rebound_preview_yaws[i]).abs() > 0.15;
        if !stale {
            continue;
        }
        let yaw_count = if angle_diff(yaw_preview, yaw_tangent).abs() > 1e-4 {
            2usize
        } else {
            1usize
        };
        let yaws = [yaw_tangent, yaw_preview];
        for &yaw in &yaws[..yaw_count] {
            let mut hits = [LtScanClearanceSample::default(); 4];
            let hit_count =
                grid.measured_clearance_hits(pt3(points_inout, i), yaw, clearance, &mut hits);
            let n_hits = hit_count.clamp(0, 4) as usize;
            if hits[..n_hits].iter().any(|h| h.distance_m < clearance) {
                needs_polish = true;
                break;
            }
        }
    }
    if !needs_polish {
        return;
    }

    let mut dyn_scale = 1.0_f64;
    if max_vel > 1e-6 && max_acc > 1e-6 && bspline_interval > 1e-6 {
        for i in 0..cols.saturating_sub(1) {
            let v = norm3(sub3(pt3(points_inout, i + 1), pt3(points_inout, i))) / bspline_interval;
            dyn_scale = dyn_scale.max(v / max_vel);
        }
        for i in 0..cols.saturating_sub(2) {
            let p0 = pt3(points_inout, i);
            let p1 = pt3(points_inout, i + 1);
            let p2 = pt3(points_inout, i + 2);
            let acc = [
                p2[0] - 2.0 * p1[0] + p0[0],
                p2[1] - 2.0 * p1[1] + p0[1],
                p2[2] - 2.0 * p1[2] + p0[2],
            ];
            let a = norm3(acc) / (bspline_interval * bspline_interval);
            dyn_scale = dyn_scale.max((a / max_acc).sqrt());
        }
    }
    let polish_interval = bspline_interval * (dyn_scale * 1.15).max(1.0);

    let total_elems = 3 * cols;
    let start_id = order;
    let var_num = 3 * (cols - 2 * order);

    sc.safe_points.resize(total_elems, 0.0);
    sc.safe_points[..total_elems].copy_from_slice(&points_inout[..total_elems]);
    let safe_out = *out;

    capture_rebound_yaws(
        sc,
        points_inout,
        cols,
        polish_interval,
        heading_preview_time_s,
        Some(grid),
        true,
    );

    sc.opt_vars.resize(var_num, 0.0);
    sc.opt_vars[..var_num].copy_from_slice(&points_inout[3 * start_id..3 * start_id + var_num]);

    let mut params = LtScanLbfgsParams::default();
    params.mem_size = 16;
    params.max_iterations = 80;
    params.g_epsilon = 0.01;

    let clearance_src = ClearanceSource::Grid(*grid);
    let (result, _final_cost) = {
        let g_smooth = &mut sc.g_smooth[..total_elems];
        let g_dist = &mut sc.g_dist[..total_elems];
        let g_feas = &mut sc.g_feas[..total_elems];
        let pair_offsets = &sc.flat_pair_offsets;
        let base_dirs = &sc.flat_base_dirs;
        let ry = &sc.rebound_yaws[..cols];
        let rpy = &sc.rebound_preview_yaws[..cols];
        let rm = &sc.rebound_measured[..cols];

        let mut eval = |x: &[f64], grad: &mut [f64]| -> f64 {
            points_inout[3 * start_id..3 * start_id + x.len()].copy_from_slice(x);
            g_smooth.fill(0.0);
            let f_smooth = calc_smoothness_cost(points_inout, cols, true, g_smooth);
            combine_rebound_after_smoothness_with_semantics(
                points_inout,
                cols,
                order,
                polish_interval,
                clearance,
                max_vel,
                max_acc,
                lambda1,
                lambda2,
                new_lambda2,
                lambda3,
                pair_offsets,
                base_dirs,
                Some(ry),
                Some(rpy),
                Some(rm),
                &clearance_src,
                f_smooth,
                g_smooth,
                g_dist,
                g_feas,
                sem_cost,
                grad,
            )
        };
        lbfgs_optimize::<
            _,
            fn(&[f64], &[f64]) -> f64,
            fn(&[f64], &[f64], f64, f64, f64, f64, i32, i32, i32) -> i32,
        >(&mut sc.opt_vars[..var_num], &params, &mut ws.lbfgs, &mut eval, None, None)
    };

    points_inout[3 * start_id..3 * start_id + var_num].copy_from_slice(&sc.opt_vars[..var_num]);

    build_uniform_cubic_knots(cols, bspline_interval, &mut sc.knots);
    let collision_ok = ok_lbfgs_code(result)
        && check_trajectory_collision_free(
            points_inout,
            cols,
            3,
            cols + 3,
            &sc.knots,
            true,
            bspline_interval,
            heading_preview_time_s,
            false,
            grid,
            &mut sc.vel_ctrl,
            out,
        );
    if !collision_ok {
        points_inout[..total_elems].copy_from_slice(&sc.safe_points[..total_elems]);
        *out = safe_out;
    } else {
        out.optimizer_return_code_valid = 1;
        out.optimizer_return_code = result;
        out.reason_code = LT_SCAN_OPT_REASON_ACCEPTED;
        out.collision_valid = 0;
    }
}

/// Exact port of `BsplineOptimizer::rebound_optimize()` running all outer
/// rebound/restart passes, inline collision rebound checks, A* guide generation,
/// More-Thuente L-BFGS iterations, and soft-clearance polish inside Rust.
#[allow(clippy::too_many_arguments)]
pub fn solve_rebound(
    points_inout: &mut [f64],
    cols: usize,
    order: usize,
    bspline_interval: f64,
    clearance: f64,
    max_vel: f64,
    max_acc: f64,
    lambda1: f64,
    lambda2: f64,
    lambda3: f64,
    heading_preview_time_s: f64,
    init_pair_offsets: &[i32],
    init_base_dirs: &[f64],
    grid: &ScanGridView<'_>,
    astar: AStarBackend<'_>,
    ws: &mut OptWorkspace,
) -> LtScanOptSolveOutput {
    solve_rebound_with_semantics(
        points_inout,
        cols,
        order,
        bspline_interval,
        clearance,
        max_vel,
        max_acc,
        lambda1,
        lambda2,
        lambda3,
        heading_preview_time_s,
        init_pair_offsets,
        init_base_dirs,
        grid,
        astar,
        None,
        ws,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn solve_rebound_with_semantics(
    points_inout: &mut [f64],
    cols: usize,
    order: usize,
    bspline_interval: f64,
    clearance: f64,
    max_vel: f64,
    max_acc: f64,
    lambda1: f64,
    lambda2: f64,
    lambda3: f64,
    heading_preview_time_s: f64,
    init_pair_offsets: &[i32],
    init_base_dirs: &[f64],
    grid: &ScanGridView<'_>,
    mut astar: AStarBackend<'_>,
    sem_cost: Option<(&dyn Fn([f64; 3]) -> (f64, [f64; 2]), f64)>,
    ws: &mut OptWorkspace,
) -> LtScanOptSolveOutput {
    const MAX_RESTART_NUMS_SET: i32 = 4;

    let mut out: LtScanOptSolveOutput;
    let total_elems = 3 * cols;
    let start_id = order;
    let end_id = cols.saturating_sub(order);
    let var_num = 3 * end_id.saturating_sub(start_id);

    ws.scratch.g_smooth.resize(total_elems, 0.0);
    ws.scratch.g_dist.resize(total_elems, 0.0);
    ws.scratch.g_feas.resize(total_elems, 0.0);
    load_guides_into_scratch(&mut ws.scratch, cols, init_pair_offsets, init_base_dirs);

    let mut restart_nums = 0i32;
    let mut rebound_times = 0i32;
    let mut new_lambda2 = lambda2;
    let force_stop_type = Cell::new(FORCE_STOP_NONE);
    let mut total_iters = 0i32;

    loop {
        let mut iter_num = 0i32;
        let mut flag_force_return = false;
        let mut flag_occ = false;
        let mut success = false;

        ws.scratch.opt_vars.resize(var_num, 0.0);
        if var_num > 0 {
            ws.scratch.opt_vars[..var_num]
                .copy_from_slice(&points_inout[3 * start_id..3 * start_id + var_num]);
        }

        capture_rebound_yaws(
            &mut ws.scratch,
            points_inout,
            cols,
            bspline_interval,
            heading_preview_time_s,
            Some(grid),
            false,
        );

        let mut params = LtScanLbfgsParams::default();
        params.mem_size = 16;
        params.max_iterations = 200;
        params.g_epsilon = 0.01;

        out = LtScanOptSolveOutput::default();
        let clearance_src = ClearanceSource::Grid(*grid);

        let (result, final_cost) = {
            let sc = &mut ws.scratch;
            let opt_vars_slice = &mut sc.opt_vars;
            // Disjoint borrow: extract opt_vars temporarily so `eval` can access `sc`
            // cleanly when `check_collision_and_rebound` updates guides.
            let mut local_vars = std::mem::take(opt_vars_slice);
            let res = {
                let mut eval = |x: &[f64], grad: &mut [f64]| -> f64 {
                    points_inout[3 * start_id..3 * start_id + x.len()].copy_from_slice(x);
                    force_stop_type.set(FORCE_STOP_NONE);

                    sc.g_smooth[..total_elems].fill(0.0);
                    let f_smoothness = calc_smoothness_cost(
                        points_inout,
                        cols,
                        true,
                        &mut sc.g_smooth[..total_elems],
                    );
                    if iter_num > 3
                        && cols > 2 * order
                        && f_smoothness / ((cols - 2 * order) as f64) < 0.1
                    {
                        let _ = check_collision_and_rebound(
                            sc,
                            points_inout,
                            cols,
                            order,
                            grid,
                            &mut astar,
                            &force_stop_type,
                            &mut out,
                        );
                    }

                    let cost = combine_rebound_after_smoothness_with_semantics(
                        points_inout,
                        cols,
                        order,
                        bspline_interval,
                        clearance,
                        max_vel,
                        max_acc,
                        lambda1,
                        lambda2,
                        new_lambda2,
                        lambda3,
                        &sc.flat_pair_offsets,
                        &sc.flat_base_dirs,
                        Some(&sc.rebound_yaws[..cols]),
                        Some(&sc.rebound_preview_yaws[..cols]),
                        Some(&sc.rebound_measured[..cols]),
                        &clearance_src,
                        f_smoothness,
                        &sc.g_smooth[..total_elems],
                        &mut sc.g_dist[..total_elems],
                        &mut sc.g_feas[..total_elems],
                        sem_cost,
                        grad,
                    );
                    iter_num += 1;
                    total_iters += 1;
                    cost
                };
                let mut progress = |_x: &[f64],
                                    _g: &[f64],
                                    _fx: f64,
                                    _xnorm: f64,
                                    _gnorm: f64,
                                    _step: f64,
                                    _n: i32,
                                    _k: i32,
                                    _ls: i32|
                 -> i32 {
                    let st = force_stop_type.get();
                    i32::from(st == FORCE_STOP_ERROR || st == FORCE_STOP_REBOUND)
                };
                lbfgs_optimize::<_, fn(&[f64], &[f64]) -> f64, _>(
                    &mut local_vars[..var_num],
                    &params,
                    &mut ws.lbfgs,
                    &mut eval,
                    None,
                    Some(&mut progress),
                )
            };
            sc.opt_vars = local_vars;
            res
        };

        out.optimizer_return_code_valid = 1;
        out.optimizer_return_code = result;
        out.final_cost = final_cost;
        out.iterations = total_iters;

        if ok_lbfgs_code(result) {
            if var_num > 0 {
                points_inout[3 * start_id..3 * start_id + var_num]
                    .copy_from_slice(&ws.scratch.opt_vars[..var_num]);
            }

            build_uniform_cubic_knots(cols, bspline_interval, &mut ws.scratch.knots);
            flag_occ = !check_trajectory_collision_free(
                points_inout,
                cols,
                3,
                cols + 3,
                &ws.scratch.knots,
                true,
                bspline_interval,
                heading_preview_time_s,
                false,
                grid,
                &mut ws.scratch.vel_ctrl,
                &mut out,
            );
            if !flag_occ {
                polish_clearance(
                    points_inout,
                    cols,
                    order,
                    bspline_interval,
                    clearance,
                    max_vel,
                    max_acc,
                    lambda1,
                    lambda2,
                    new_lambda2,
                    lambda3,
                    heading_preview_time_s,
                    grid,
                    sem_cost,
                    ws,
                    &mut out,
                );
            } else if restart_nums + 1 >= MAX_RESTART_NUMS_SET
                && out.collision_time_s > bspline_interval
            {
                polish_clearance(
                    points_inout,
                    cols,
                    order,
                    bspline_interval,
                    clearance,
                    max_vel,
                    max_acc,
                    lambda1,
                    lambda2,
                    new_lambda2,
                    lambda3,
                    heading_preview_time_s,
                    grid,
                    sem_cost,
                    ws,
                    &mut out,
                );
                flag_occ = out.collision_valid != 0;
            }

            if flag_occ {
                out.reason_code = if out.collision_time_s <= bspline_interval {
                    LT_SCAN_OPT_REASON_COLLISION_AT_START
                } else {
                    LT_SCAN_OPT_REASON_COLLISION_RESTART_LIMIT
                };
            }

            if !flag_occ {
                success = true;
                out.reason_code = LT_SCAN_OPT_REASON_ACCEPTED;
                out.collision_valid = 0;
            } else {
                restart_nums += 1;
                init_control_points_in_scratch(
                    &mut ws.scratch,
                    points_inout,
                    points_inout,
                    cols,
                    order,
                    false,
                    grid,
                    &mut astar,
                );
                new_lambda2 *= 2.0;
            }
        } else if result == LBFGSERR_CANCELED {
            if out.reason_code == LT_SCAN_OPT_REASON_NOT_RUN {
                out.reason_code = LT_SCAN_OPT_REASON_REBOUND_RESTART_LIMIT;
            }
            flag_force_return = true;
            rebound_times += 1;
        } else {
            out.reason_code = LT_SCAN_OPT_REASON_OPTIMIZER_ERROR;
        }

        out.success = u8::from(success);
        let should_continue = (flag_occ && restart_nums < MAX_RESTART_NUMS_SET)
            || (flag_force_return
                && force_stop_type.get() == FORCE_STOP_REBOUND
                && rebound_times <= 20);
        if !should_continue {
            break;
        }
    }

    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{LtNavBodyPart, LtNavVec3, LT_NAV_SHAPE_BOX};
    use crate::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanBody, ScanGrid};
    use std::time::Instant;

    #[test]
    fn finite_difference_gradient_parity_all_terms() {
        let cols = 12usize;
        let order = 3usize;
        let mut q = vec![0.0_f64; 3 * cols];
        for i in 0..cols {
            let s = (i as f64) * 0.25;
            q[3 * i] = s;
            q[3 * i + 1] = 0.35 * (s * 1.3).sin();
            q[3 * i + 2] = 0.4 + 0.05 * (s * 0.9).cos();
        }
        let mut ref_pts = vec![0.0_f64; 3 * cols];
        for i in 0..cols {
            let s = (i as f64) * 0.25;
            ref_pts[3 * i] = s + 0.03;
            ref_pts[3 * i + 1] = 0.30 * (s * 1.2).sin();
            ref_pts[3 * i + 2] = 0.4;
        }

        let mut pair_offsets = vec![0i32; cols + 1];
        let mut base_dirs = Vec::new();
        for i in 0..cols {
            pair_offsets[i] = (base_dirs.len() / 6) as i32;
            if (3..9).contains(&i) {
                base_dirs.extend_from_slice(&[
                    q[3 * i],
                    q[3 * i + 1] - 0.15,
                    q[3 * i + 2],
                    0.0,
                    1.0,
                    0.0,
                ]);
            }
        }
        pair_offsets[cols] = (base_dirs.len() / 6) as i32;

        let eps = 1e-6;
        let mut g_smooth = vec![0.0; 3 * cols];
        let _ = calc_smoothness_cost(&q, cols, true, &mut g_smooth);
        for k in 0..(3 * cols) {
            let mut qp = q.clone();
            let mut qm = q.clone();
            qp[k] += eps;
            qm[k] -= eps;
            let mut dummy = vec![0.0; 3 * cols];
            let cp = calc_smoothness_cost(&qp, cols, true, &mut dummy);
            let cm = calc_smoothness_cost(&qm, cols, true, &mut dummy);
            let fd = (cp - cm) / (2.0 * eps);
            assert!((g_smooth[k] - fd).abs() < 1e-4);
        }

        let mut g_feas = vec![0.0; 3 * cols];
        let _ = calc_feasibility_cost(&q, cols, 0.15, 1.0, 1.2, &mut g_feas);
        for k in 0..(3 * cols) {
            let mut qp = q.clone();
            let mut qm = q.clone();
            qp[k] += eps;
            qm[k] -= eps;
            let mut dummy = vec![0.0; 3 * cols];
            let cp = calc_feasibility_cost(&qp, cols, 0.15, 1.0, 1.2, &mut dummy);
            let cm = calc_feasibility_cost(&qm, cols, 0.15, 1.0, 1.2, &mut dummy);
            let fd = (cp - cm) / (2.0 * eps);
            assert!((g_feas[k] - fd).abs() < 1e-3);
        }

        let mut g_dist = vec![0.0; 3 * cols];
        let _ = calc_distance_cost_rebound(
            &q,
            cols,
            order,
            0.5,
            5.0,
            5.0,
            &pair_offsets,
            &base_dirs,
            None,
            None,
            None,
            &ClearanceSource::None,
            &mut g_dist,
        );
        for k in (3 * order)..(3 * (cols - order)) {
            let mut qp = q.clone();
            let mut qm = q.clone();
            qp[k] += eps;
            qm[k] -= eps;
            let mut dummy = vec![0.0; 3 * cols];
            let cp = calc_distance_cost_rebound(
                &qp,
                cols,
                order,
                0.5,
                5.0,
                5.0,
                &pair_offsets,
                &base_dirs,
                None,
                None,
                None,
                &ClearanceSource::None,
                &mut dummy,
            );
            let cm = calc_distance_cost_rebound(
                &qm,
                cols,
                order,
                0.5,
                5.0,
                5.0,
                &pair_offsets,
                &base_dirs,
                None,
                None,
                None,
                &ClearanceSource::None,
                &mut dummy,
            );
            let fd = (cp - cm) / (2.0 * eps);
            assert!((g_dist[k] - fd).abs() < 1e-4);
        }

        let mut g_fit = vec![0.0; 3 * cols];
        let _ = calc_fitness_cost(&q, cols, order, &ref_pts, &mut g_fit);
        for k in 0..(3 * cols) {
            let mut qp = q.clone();
            let mut qm = q.clone();
            qp[k] += eps;
            qm[k] -= eps;
            let mut dummy = vec![0.0; 3 * cols];
            let cp = calc_fitness_cost(&qp, cols, order, &ref_pts, &mut dummy);
            let cm = calc_fitness_cost(&qm, cols, order, &ref_pts, &mut dummy);
            let fd = (cp - cm) / (2.0 * eps);
            assert!((g_fit[k] - fd).abs() < 1e-4);
        }

        let objs = [LtScanOptMovingObj {
            start_x: 1.0,
            start_y: 0.1,
            vel_x: 0.2,
            vel_y: -0.1,
            radius: 0.35,
            min_z: 0.0,
            max_z: 1.5,
        }];
        let mut g_mov = vec![0.0; 3 * cols];
        let _ = calc_moving_obj_cost(&q, cols, order, 0.15, 0.0, 0.5, &objs, &mut g_mov);
        for k in (3 * order)..(3 * (cols - order)) {
            let mut qp = q.clone();
            let mut qm = q.clone();
            qp[k] += eps;
            qm[k] -= eps;
            let mut dummy = vec![0.0; 3 * cols];
            let cp = calc_moving_obj_cost(&qp, cols, order, 0.15, 0.0, 0.5, &objs, &mut dummy);
            let cm = calc_moving_obj_cost(&qm, cols, order, 0.15, 0.0, 0.5, &objs, &mut dummy);
            let fd = (cp - cm) / (2.0 * eps);
            assert!((g_mov[k] - fd).abs() < 1e-4);
        }
    }

    #[test]
    fn bench_outer_lbfgs_rebound_refine_constrained_with_body_grid() {
        // Realistic 160x160x40 (8m x 8m x 2m @ 0.05m) body-mode ScanGrid + pillar obstacle.
        let (sx, sy, sz) = (160i32, 160i32, 40i32);
        let res = 0.05_f64;
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let set_bit = |buf: &mut [u8], x: i32, y: i32, z: i32| {
            let idx = ((z as usize) * (sy as usize) + (y as usize)) * (sx as usize) + (x as usize);
            buf[idx >> 3] |= 1u8 << (idx & 7);
        };
        for z in 4..24 {
            for y in 76..84 {
                for x in 78..82 {
                    set_bit(&mut meas, x, y, z);
                }
            }
            for y in 70..90 {
                for x in 72..88 {
                    set_bit(&mut inf, x, y, z);
                }
            }
        }

        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            configured_resolution: res,
            cylinder_offset: 0.18,
            cylinder_radius: 0.30,
            clearance_below: 0.25,
            clearance_above: 0.35,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [-2.0, 0.0, 0.5],
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution: res,
            aabb_min: [-4.0, -4.0, 0.0],
            aabb_max: [4.0, 4.0, 2.0],
            grid_from_planning_translation: [0.0, 0.0, 0.0],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };
        let parts = [LtNavBodyPart {
            center: LtNavVec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            half_size: LtNavVec3 {
                x: 0.30,
                y: 0.18,
                z: 0.12,
            },
            radius_m: 0.0,
            half_length_m: 0.0,
            shape: LT_NAV_SHAPE_BOX,
            support_contact: 0,
        }];
        let scan_body = ScanBody::new(parts.to_vec(), 0.02, 0.05).expect("valid body");
        let grid = ScanGrid::from_parts(
            &cfg,
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Some(scan_body),
            None,
        );
        let bitmaps = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let view = grid.view(bitmaps);

        let cols = 20usize;
        let order = 3usize;
        let mut init_pts = vec![0.0_f64; 3 * cols];
        for i in 0..cols {
            let s = (i as f64) / ((cols - 1) as f64);
            init_pts[3 * i] = -2.0 + 4.0 * s;
            init_pts[3 * i + 1] = 0.0;
            init_pts[3 * i + 2] = 0.5;
        }
        let empty_offsets = vec![0i32; cols + 1];
        let mut ws = OptWorkspace::new();

        // Benchmark full outer solve_rebound (includes inline DynAStar + L-BFGS + collision check)
        let mut rebound_pts = init_pts.clone();
        let rebound_out = solve_rebound(
            &mut rebound_pts,
            cols,
            order,
            0.2,
            0.4,
            1.5,
            2.5,
            1.0,
            5.0,
            0.1,
            0.8,
            &empty_offsets,
            &[],
            &view,
            AStarBackend::Workspace,
            &mut ws,
        );
        assert_eq!(rebound_out.success, 1, "rebound_out={rebound_out:?}");

        let runs = 50usize;
        let t0 = Instant::now();
        for _ in 0..runs {
            let mut pts = init_pts.clone();
            let o = solve_rebound(
                &mut pts,
                cols,
                order,
                0.2,
                0.4,
                1.5,
                2.5,
                1.0,
                5.0,
                0.1,
                0.8,
                &empty_offsets,
                &[],
                &view,
                AStarBackend::Workspace,
                &mut ws,
            );
            assert_eq!(o.success, 1);
        }
        let rebound_us = t0.elapsed().as_secs_f64() * 1e6 / (runs as f64);

        // Benchmark full outer solve_refine on the collision-free detour
        let t1 = Instant::now();
        for _ in 0..runs {
            let mut pts = rebound_pts.clone();
            let o = solve_refine(
                &mut pts,
                cols,
                order,
                0.2,
                1.5,
                2.5,
                1.0,
                0.1,
                1.0,
                0.8,
                &rebound_pts,
                Some(&view),
                false,
                &mut ws,
            );
            assert_eq!(o.success, 1, "refine_out={o:?}");
        }
        let refine_us = t1.elapsed().as_secs_f64() * 1e6 / (runs as f64);

        // Benchmark full outer solve_constrained (Augmented Lagrangian + physical limits)
        let t2 = Instant::now();
        for _ in 0..runs {
            let mut pts = rebound_pts.clone();
            let o = solve_constrained(
                &mut pts,
                cols,
                order,
                0.35,
                1.5,
                2.5,
                1.0,
                0.1,
                1.0,
                0.8,
                &rebound_pts,
                true,
                0.0,
                1.2,
                0.8,
                Some(&view),
                &mut ws,
            );
            assert_eq!(o.success, 1, "constrained_out={o:?}");
        }
        let constrained_us = t2.elapsed().as_secs_f64() * 1e6 / (runs as f64);

        println!(
            "[bspline_opt full L-BFGS bench] 20-ctrl-pt body-mode: \
             solve_rebound={rebound_us:.1}us, solve_refine={refine_us:.1}us, \
             solve_constrained={constrained_us:.1}us"
        );
    }

    fn make_init_test_grid(pillars: &[(i32, i32, i32, i32)]) -> (ScanGrid, Vec<u8>, Vec<u8>) {
        let (sx, sy, sz) = (120i32, 80i32, 20i32);
        let res = 0.10_f64;
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let set_bit = |buf: &mut [u8], x: i32, y: i32, z: i32| {
            let idx = ((z as usize) * (sy as usize) + (y as usize)) * (sx as usize) + (x as usize);
            buf[idx >> 3] |= 1u8 << (idx & 7);
        };
        for &(x0, x1, y0, y1) in pillars {
            for z in 2..=8 {
                for y in y0..=y1 {
                    for x in x0..=x1 {
                        set_bit(&mut inf, x, y, z);
                        set_bit(&mut meas, x, y, z);
                    }
                }
            }
        }
        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 0,
            configured_resolution: res,
            cylinder_offset: 0.0,
            cylinder_radius: 0.05,
            clearance_below: 0.1,
            clearance_above: 0.1,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [-1.0, 0.0, 0.5],
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution: res,
            aabb_min: [-2.0, -4.0, 0.0],
            aabb_max: [10.0, 4.0, 2.0],
            grid_from_planning_translation: [0.0, 0.0, 0.0],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), Vec::new(), None, None);
        (grid, inf, meas)
    }

    #[test]
    fn init_control_points_free_single_multi_and_append() {
        let make_line = |cols: usize, step: f64| -> Vec<f64> {
            let mut pts = vec![0.0_f64; 3 * cols];
            for i in 0..cols {
                pts[3 * i] = -1.0 + step * (i as f64);
                pts[3 * i + 1] = 0.0;
                pts[3 * i + 2] = 0.5;
            }
            pts
        };

        // 1. Free chord: zero paths, zero guides.
        {
            let (grid, inf, meas) = make_init_test_grid(&[]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            let cols = 20usize;
            let pts = make_line(cols, 0.35);
            let mut astar = DynAStar::new();
            astar.init_pool([100, 100, 10]);
            let mut ws = OptWorkspace::new();
            init_control_points(
                &pts,
                &pts,
                cols,
                3,
                true,
                &[],
                &[],
                &view,
                AStarBackend::Direct(&mut astar),
                &mut ws,
            );
            assert_eq!(ws.init_path_offsets(), &[0]);
            assert!(ws.init_path_points().is_empty());
            assert!(ws.init_base_dirs().is_empty());
            assert_eq!(ws.init_pair_offsets(), &vec![0i32; cols + 1]);
            assert_eq!(ws.init_flag_temp(), &vec![0u8; cols]);
        }

        // 2. Single obstacle chord: Direct vs Callback parity + guide validity + flag_first_init=false append.
        {
            let (grid, inf, meas) = make_init_test_grid(&[(30, 36, 37, 42)]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            let cols = 20usize;
            let pts = make_line(cols, 0.35);

            let mut astar_direct = DynAStar::new();
            astar_direct.init_pool([100, 100, 10]);
            let mut ws_direct = OptWorkspace::new();
            init_control_points(
                &pts,
                &pts,
                cols,
                3,
                true,
                &[],
                &[],
                &view,
                AStarBackend::Direct(&mut astar_direct),
                &mut ws_direct,
            );

            let mut astar_cb_engine = DynAStar::new();
            astar_cb_engine.init_pool([100, 100, 10]);
            let mut cb = |step: f64, s: [f64; 3], e: [f64; 3], out: &mut Vec<[f64; 3]>| -> i32 {
                let rc = astar_cb_engine.search_with_grid(step, s, e, view, None);
                if rc == LT_SCAN_ASTAR_SUCCESS {
                    out.extend_from_slice(astar_cb_engine.path());
                }
                rc
            };
            let mut ws_cb = OptWorkspace::new();
            init_control_points(
                &pts,
                &pts,
                cols,
                3,
                true,
                &[],
                &[],
                &view,
                AStarBackend::Callback(&mut cb),
                &mut ws_cb,
            );

            assert_eq!(ws_direct.init_pair_offsets(), ws_cb.init_pair_offsets());
            assert_eq!(ws_direct.init_base_dirs(), ws_cb.init_base_dirs());
            assert_eq!(ws_direct.init_flag_temp(), ws_cb.init_flag_temp());
            assert_eq!(ws_direct.init_path_offsets(), ws_cb.init_path_offsets());
            assert_eq!(ws_direct.init_path_points(), ws_cb.init_path_points());

            assert_eq!(ws_direct.init_path_offsets().len(), 2);
            assert!(ws_direct.init_path_points().len() >= 2);
            for &pt in ws_direct.init_path_points() {
                assert_eq!(view.cylinder_occupancy(pt, 0.0), 0);
            }
            let first_offsets = ws_direct.init_pair_offsets().to_vec();
            let first_dirs = ws_direct.init_base_dirs().to_vec();
            assert!(!first_dirs.is_empty());
            for col in 0..cols {
                let p0 = first_offsets[col] as usize;
                let p1 = first_offsets[col + 1] as usize;
                for p in p0..p1 {
                    let bp = [first_dirs[6 * p], first_dirs[6 * p + 1], first_dirs[6 * p + 2]];
                    let dir = [
                        first_dirs[6 * p + 3],
                        first_dirs[6 * p + 4],
                        first_dirs[6 * p + 5],
                    ];
                    assert!((norm3(dir) - 1.0).abs() < 1e-12);
                    if ws_direct.init_flag_temp()[col] != 0 {
                        assert_eq!(view.cylinder_occupancy(bp, 0.0), 0);
                    }
                }
            }

            // 3. flag_first_init = false preserves existing guides and appends new guides.
            init_control_points(
                &pts,
                &pts,
                cols,
                3,
                false,
                &first_offsets,
                &first_dirs,
                &view,
                AStarBackend::Direct(&mut astar_direct),
                &mut ws_direct,
            );
            let appended_offsets = ws_direct.init_pair_offsets();
            let appended_dirs = ws_direct.init_base_dirs();
            assert_eq!(appended_dirs.len(), first_dirs.len() * 2);
            for col in 0..cols {
                let old_s = first_offsets[col] as usize;
                let old_e = first_offsets[col + 1] as usize;
                let new_s = appended_offsets[col] as usize;
                let new_e = appended_offsets[col + 1] as usize;
                let old_n = old_e - old_s;
                assert_eq!(new_e - new_s, 2 * old_n);
                if old_n > 0 {
                    assert_eq!(
                        &appended_dirs[6 * new_s..6 * (new_s + old_n)],
                        &first_dirs[6 * old_s..6 * old_e]
                    );
                    assert_eq!(
                        &appended_dirs[6 * (new_s + old_n)..6 * new_e],
                        &first_dirs[6 * old_s..6 * old_e]
                    );
                }
            }
        }

        // 4. Multi-obstacle chord: two separate pillars yield two A* paths and guides at both.
        {
            let (grid, inf, meas) =
                make_init_test_grid(&[(25, 29, 38, 41), (42, 46, 38, 41)]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            let cols = 24usize;
            let pts = make_line(cols, 0.30);
            let mut astar = DynAStar::new();
            astar.init_pool([100, 100, 10]);
            let mut ws = OptWorkspace::new();
            init_control_points(
                &pts,
                &pts,
                cols,
                3,
                true,
                &[],
                &[],
                &view,
                AStarBackend::Direct(&mut astar),
                &mut ws,
            );
            assert_eq!(ws.init_path_offsets().len(), 3);
            let po = ws.init_pair_offsets();
            assert!((4..=7).any(|c| po[c + 1] > po[c]));
            assert!((10..=13).any(|c| po[c + 1] > po[c]));
        }
    }

    #[test]
    fn init_short_segment_and_rebound_direct_astar_parity() {
        // 1. Short 1-interval obstacle strictly between two free adjacent control points.
        {
            let (grid, inf, meas) = make_init_test_grid(&[(29, 29, 38, 41)]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            let cols = 20usize;
            let mut pts = vec![0.0_f64; 3 * cols];
            for i in 0..cols {
                pts[3 * i] = -1.0 + 0.35 * (i as f64);
                pts[3 * i + 2] = 0.5;
            }
            assert_eq!(view.cylinder_occupancy(pt3(&pts, 5), 0.0), 0);
            assert_eq!(view.cylinder_occupancy(pt3(&pts, 6), 0.0), 0);

            let mut astar = DynAStar::new();
            astar.init_pool([100, 100, 10]);
            let mut ws = OptWorkspace::new();
            init_control_points(
                &pts,
                &pts,
                cols,
                3,
                true,
                &[],
                &[],
                &view,
                AStarBackend::Direct(&mut astar),
                &mut ws,
            );
            assert_eq!(ws.init_path_offsets().len(), 2);
            assert_eq!(ws.init_flag_temp()[5], 1);
            let po = ws.init_pair_offsets();
            assert_eq!(po[6] - po[5], 1);
            assert_eq!(po[7] - po[6], 1);
        }

        // 2. solve_rebound with Direct DynAStar matches Callback bit-for-bit.
        {
            let (grid, inf, meas) = make_init_test_grid(&[(30, 36, 37, 42)]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            let cols = 20usize;
            let mut init_pts = vec![0.0_f64; 3 * cols];
            for i in 0..cols {
                init_pts[3 * i] = -1.0 + 0.35 * (i as f64);
                init_pts[3 * i + 2] = 0.5;
            }
            let empty_offsets = vec![0i32; cols + 1];

            let mut astar_direct = DynAStar::new();
            astar_direct.init_pool([100, 100, 10]);
            let mut ws_direct = OptWorkspace::new();
            let mut pts_direct = init_pts.clone();
            let out_direct = solve_rebound(
                &mut pts_direct,
                cols,
                3,
                0.25,
                0.35,
                1.5,
                2.5,
                1.0,
                5.0,
                0.1,
                0.8,
                &empty_offsets,
                &[],
                &view,
                AStarBackend::Direct(&mut astar_direct),
                &mut ws_direct,
            );

            let mut astar_cb_engine = DynAStar::new();
            astar_cb_engine.init_pool([100, 100, 10]);
            let mut cb = |step: f64, s: [f64; 3], e: [f64; 3], out: &mut Vec<[f64; 3]>| -> i32 {
                let rc = astar_cb_engine.search_with_grid(step, s, e, view, None);
                if rc == LT_SCAN_ASTAR_SUCCESS {
                    out.extend_from_slice(astar_cb_engine.path());
                }
                rc
            };
            let mut ws_cb = OptWorkspace::new();
            let mut pts_cb = init_pts;
            let out_cb = solve_rebound(
                &mut pts_cb,
                cols,
                3,
                0.25,
                0.35,
                1.5,
                2.5,
                1.0,
                5.0,
                0.1,
                0.8,
                &empty_offsets,
                &[],
                &view,
                AStarBackend::Callback(&mut cb),
                &mut ws_cb,
            );

            assert_eq!(out_direct.success, 1, "direct={out_direct:?}");
            assert_eq!(out_cb.success, 1, "cb={out_cb:?}");
            assert_eq!(out_direct.iterations, out_cb.iterations);
            assert!((out_direct.final_cost - out_cb.final_cost).abs() < 1e-12);
            for (a, b) in pts_direct.iter().zip(pts_cb.iter()) {
                assert!((a - b).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn solve_rebound_with_semantics_preserves_detour_and_hard_safety() {
        // Soft high-risk Gaussian mound around (2.5, 0.0) with flat empty 3D grid:
        // initial bent control points seeded around y = 1.0 must stay clear of y = 0.0
        // instead of being pulled straight back by smoothness.
        let (empty_grid, empty_inf, empty_meas) = make_init_test_grid(&[]);
        let empty_view = empty_grid.view(ScanBitmaps {
            inflated: &empty_inf,
            measured: &empty_meas,
        });
        let cols = 16usize;
        let mut seeded_pts = vec![0.0_f64; 3 * cols];
        for i in 0..cols {
            let t = (i as f64) / ((cols - 1) as f64);
            let x = t * 5.0;
            let bump = if t > 0.2 && t < 0.8 {
                let s = ((t - 0.5) / 0.3).abs();
                0.9 * (1.0 - s * s)
            } else {
                0.0
            };
            seeded_pts[3 * i] = x;
            seeded_pts[3 * i + 1] = bump;
            seeded_pts[3 * i + 2] = 0.5;
        }
        let empty_offsets = vec![0i32; cols + 1];

        let mut base_pts = seeded_pts.clone();
        let mut base_astar = DynAStar::new();
        base_astar.init_pool([100, 100, 10]);
        let mut base_ws = OptWorkspace::new();
        let out_base = solve_rebound_with_semantics(
            &mut base_pts,
            cols,
            3,
            0.25,
            0.35,
            1.5,
            2.5,
            1.0,
            5.0,
            0.1,
            0.8,
            &empty_offsets,
            &[],
            &empty_view,
            AStarBackend::Direct(&mut base_astar),
            None,
            &mut base_ws,
        );
        assert_eq!(out_base.success, 1);
        let base_mid_y = base_pts[3 * (cols / 2) + 1];
        assert!(base_mid_y < 0.15, "without semantics, smoothness pulls straight: {base_mid_y}");

        let sem_mound = |p: [f64; 3]| -> (f64, [f64; 2]) {
            let dx = p[0] - 2.5;
            let dy = p[1] - 0.0;
            let d2 = dx * dx + dy * dy;
            let val = 8.0 * (-d2 / 0.7).exp();
            let factor = -2.0 * val / 0.7;
            (val, [factor * dx, factor * dy])
        };

        let mut sem_pts = seeded_pts;
        let mut sem_astar = DynAStar::new();
        sem_astar.init_pool([100, 100, 10]);
        let mut sem_ws = OptWorkspace::new();
        let out_sem = solve_rebound_with_semantics(
            &mut sem_pts,
            cols,
            3,
            0.25,
            0.35,
            1.5,
            2.5,
            1.0,
            5.0,
            0.1,
            0.8,
            &empty_offsets,
            &[],
            &empty_view,
            AStarBackend::Direct(&mut sem_astar),
            Some((&sem_mound, 2.0)),
            &mut sem_ws,
        );
        assert_eq!(out_sem.success, 1);
        let sem_mid_y = sem_pts[3 * (cols / 2) + 1];
        assert!(
            sem_mid_y > 0.65,
            "semantic repulsion must preserve detour without smoothing pullback: {sem_mid_y}"
        );

        // Hard safety check: even with false zero ("safe") semantics at a real wall,
        // geometry collision & rebound still reject/avoid the obstacle.
        let (wall_grid, wall_inf, wall_meas) = make_init_test_grid(&[(30, 36, 37, 42)]);
        let wall_view = wall_grid.view(ScanBitmaps {
            inflated: &wall_inf,
            measured: &wall_meas,
        });
        let wcols = 20usize;
        let mut wall_pts = vec![0.0_f64; 3 * wcols];
        for i in 0..wcols {
            wall_pts[3 * i] = -1.0 + 0.35 * (i as f64);
            wall_pts[3 * i + 2] = 0.5;
        }
        let w_offsets = vec![0i32; wcols + 1];
        let zero_sem = |_p: [f64; 3]| -> (f64, [f64; 2]) { (0.0, [0.0, 0.0]) };
        let mut wall_astar = DynAStar::new();
        wall_astar.init_pool([100, 100, 10]);
        let mut wall_ws = OptWorkspace::new();
        let out_wall = solve_rebound_with_semantics(
            &mut wall_pts,
            wcols,
            3,
            0.25,
            0.35,
            1.5,
            2.5,
            1.0,
            5.0,
            0.1,
            0.8,
            &w_offsets,
            &[],
            &wall_view,
            AStarBackend::Direct(&mut wall_astar),
            Some((&zero_sem, 2.0)),
            &mut wall_ws,
        );
        assert_eq!(out_wall.success, 1);
        assert_eq!(out_wall.collision_valid, 0);
        let wall_max_y = wall_pts
            .chunks_exact(3)
            .map(|c| c[1].abs())
            .fold(0.0_f64, f64::max);
        assert!(
            wall_max_y > 0.35,
            "hard wall must still force detour even with false safe semantics: {wall_max_y}"
        );
    }
}
