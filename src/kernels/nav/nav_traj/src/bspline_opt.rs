//! Zero-allocation inner L-BFGS objective/gradient kernels AND outer
//! More-Thuente / Augmented-Lagrangian / Elastic-Band rebound solvers for
//! `SCAN` `BsplineOptimizer` (`bspline_optimizer.cpp`).
//!
//! Pure safe Rust (`#![forbid(unsafe_code)]`, `std`-only).

use std::cell::Cell;

use lingtu_nav_geom::bspline;
use crate::dyn_astar::{DynAStar, LT_SCAN_ASTAR_SEARCH_ERROR, LT_SCAN_ASTAR_SUCCESS};
use crate::lbfgs::{
    lbfgs_optimize, LbfgsWorkspace, LtScanLbfgsParams, LBFGSERR_CANCELED,
    LBFGSERR_MAXIMUMITERATION, LBFGS_ALREADY_MINIMIZED, LBFGS_CONVERGENCE, LBFGS_STOP,
};
use lingtu_nav_geom::scan_grid::{LtScanClearanceDeparture, LtScanClearanceSample, ScanGridView};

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

    let f_combine = lambda1 * f_smoothness + new_lambda2 * f_distance + lambda3 * f_feasibility;

    let var_offset = 3 * order;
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


mod rebound;
pub use rebound::{init_control_points, solve_rebound};

#[cfg(test)]
mod tests;
