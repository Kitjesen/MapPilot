//! 3D full-body / twin-cylinder rollout evaluator, timed dynamic prediction cache,
//! and 5-point Savitzky-Golay filter.
//!
//! Aligned with ROS2 Nav2 MPPI + DimOS 3D surface safety:
//! - Unified exact 3D collision predicate across search and verification (no fast/exact split).
//! - Continuous rollout kinematics (no deadband zero-plateau hiding gradients).
//! - Single continuous clearance critic (no 4-layer wall repulsion or redundant d_stop query).

use super::*;

const DT: f64 = HORIZON_DT_S;
const UNOBS_SAFE_V: f64 = 0.24;
const UNSEEN_EXTRA_COST_PER_M: f64 = 8.5;
const UNSEEN_BYPASS_COST_PER_M: f64 = 4.0;
const UNSEEN_STAIR_COST_PER_M: f64 = 2.0;
const STEP_EXTRA_COST_PER_M: f64 = 4.0;
const STEP_STAIR_COST_PER_M: f64 = 2.0;
const STEP_SAFE_V: f64 = 0.38;

#[inline(always)]
fn unobs_step_parts(step_xy: f64, speed: f64, on_slope: bool, bypass_active: bool) -> (f64, f64) {
    let per_m = if on_slope {
        UNSEEN_STAIR_COST_PER_M
    } else if bypass_active {
        UNSEEN_BYPASS_COST_PER_M
    } else {
        UNSEEN_EXTRA_COST_PER_M
    };
    let dist_c = per_m * step_xy;
    let safe_v = if on_slope { 0.45 } else { UNOBS_SAFE_V };
    let spd_c = if speed > safe_v {
        let excess = speed - safe_v;
        (if on_slope { 15.0 } else { 75.0 }) * excess * excess * DT
    } else {
        0.0
    };
    (dist_c, spd_c)
}

#[inline(always)]
fn soft_step_cost(step_xy: f64, speed: f64, on_slope: bool) -> f64 {
    let per_m = if on_slope {
        STEP_STAIR_COST_PER_M
    } else {
        STEP_EXTRA_COST_PER_M
    };
    let mut c = per_m * step_xy;
    let safe_v = if on_slope { 0.45 } else { STEP_SAFE_V };
    if speed > safe_v {
        let excess = speed - safe_v;
        c += (if on_slope { 12.0 } else { 45.0 }) * excess * excess * DT;
    }
    c
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn full_body_step_occ_sc(
    grid: &ScanGridView<'_>,
    x: f64,
    y: f64,
    z: f64,
    cy: f64,
    sy: f64,
    ref_pitch_sin: f64,
    step_fwd: f64,
    has_3d_ref: bool,
) -> Option<(i32, Option<SupportPose3d>, f64, f64)> {
    let sp_in = ref_pitch_sin.clamp(-0.78, 0.78);
    match grid.query_4wheel_support_fast([x, y], cy, sy, z, sp_in) {
        SupportQueryFast::Supported(sf) => {
            let occ = grid.full_body_occupancy_3d_sc(
                [x, y, sf.pose.base_z],
                cy,
                sy,
                sf.pitch_sin,
                sf.pitch_cos,
                sf.roll_sin,
                sf.roll_cos,
            );
            Some((occ, Some(sf.pose), sf.pose.base_z, sf.pitch_sin))
        }
        SupportQueryFast::Unobserved => {
            let cp_in = (1.0 - sp_in * sp_in).max(0.0).sqrt();
            let z_unobs = if has_3d_ref || sp_in.abs() <= 0.04 {
                z
            } else {
                let tan_p = (sp_in / cp_in.max(1e-6)).clamp(-0.85, 0.85);
                z + (step_fwd * tan_p).clamp(-0.10, 0.10)
            };
            let occ = grid.full_body_occupancy_3d_sc(
                [x, y, z_unobs],
                cy,
                sy,
                sp_in,
                cp_in,
                0.0,
                1.0,
            );
            Some((occ, None, z_unobs, ref_pitch_sin))
        }
        SupportQueryFast::Blocked => None,
    }
}

/// Exact 3D full-body support + obstacle step verifier shared identically by search & verification.
/// `STRICT_MID = true` checks midpoints at `0.75 * res` (final command verification);
/// search rollouts skip redundant sub-chassis midpoint re-queries when `step_xy <= 1.5 * res`.
#[inline]
#[allow(clippy::too_many_arguments)]
fn eval_full_body_step<const STRICT_MID: bool>(
    ctx: &RolloutCtx<'_>,
    t: usize,
    x: f64,
    y: f64,
    z: &mut f64,
    prev_pos: [f64; 3],
    cy: f64,
    sy: f64,
    mc: f64,
    ms: f64,
    pitch_sin: &mut f64,
    step_fwd: f64,
    step_xy: f64,
    speed_sq: f64,
    abs_wz: f64,
    has_3d_ref: bool,
    departed_to_free: bool,
    last_supported: &mut bool,
    gap_dist_m: &mut f64,
    total_gap_dist_m: &mut f64,
    gap_steps: &mut u8,
    gap_start_t: &mut u8,
) -> (i32, bool, Option<SupportPose3d>, bool) {
    let sp_in = (*pitch_sin).clamp(-0.78, 0.78);
    let res = ctx.grid.grid.resolution().max(0.01);
    let max_gap_m = (4.0 * res).max(0.32);
    let max_total_gap_m = if ctx.on_slope { 0.60 } else { 0.56 };
    let mid_step_moved = if STRICT_MID {
        step_xy > 0.75 * res || abs_wz * DT > 0.08
    } else {
        step_xy > (1.5 * res).max(0.14) || abs_wz * DT > 0.16
    };
    match ctx.grid.query_4wheel_support_fast([x, y], cy, sy, *z, sp_in) {
        SupportQueryFast::Supported(sf) => {
            let sp = sf.pose;
            *gap_dist_m = 0.0;
            *gap_steps = 0;
            *gap_start_t = u8::MAX;
            *last_supported = true;
            let o = ctx.grid.full_body_occupancy_3d_sc(
                [x, y, sp.base_z],
                cy,
                sy,
                sf.pitch_sin,
                sf.pitch_cos,
                sf.roll_sin,
                sf.roll_cos,
            );
            // Local grid boundary (`o < 0`) beyond near-field `t >= 4` is unobserved outside
            // the sliding local map window, not a wall hit.
            if o < 0 && t >= 4 {
                *last_supported = false;
                return (0, false, None, true);
            }
            if o != 0 {
                return (o, false, Some(sp), false);
            }
            *z = sp.base_z;
            *pitch_sin = sf.pitch_sin;
            let mid_blk = departed_to_free
                && t < 10
                && mid_step_moved
                && (speed_sq > 0.16 || abs_wz > 0.35)
                && {
                    let mid = [
                        0.5 * (prev_pos[0] + x),
                        0.5 * (prev_pos[1] + y),
                        0.5 * (prev_pos[2] + *z),
                    ];
                    match full_body_step_occ_sc(
                        ctx.grid, mid[0], mid[1], mid[2], mc, ms, *pitch_sin, 0.5 * step_fwd, true,
                    ) {
                        Some((mo, _, _, _)) => mo > 0,
                        None => {
                            let sp_m = (*pitch_sin).clamp(-0.78, 0.78);
                            let cp_m = (1.0 - sp_m * sp_m).max(0.0).sqrt();
                            ctx.grid.full_body_occupancy_3d_sc(mid, mc, ms, sp_m, cp_m, 0.0, 1.0) > 0
                        }
                    }
                };
            (0, mid_blk, Some(sp), false)
        }
        SupportQueryFast::Unobserved => {
            // If we already stepped onto a Blocked cliff cell, do not bridge through void.
            if *gap_dist_m > 0.0 {
                let step_d = step_xy.max(1e-4);
                if *gap_dist_m + step_d > max_gap_m
                    || *total_gap_dist_m + step_d > max_total_gap_m
                    || *gap_steps >= 8
                {
                    return (1, true, None, true);
                }
                *gap_dist_m += step_d;
                *total_gap_dist_m += step_d;
                *gap_steps += 1;
            }
            *last_supported = false;
            let cp_in = (1.0 - sp_in * sp_in).max(0.0).sqrt();
            let z_unobs = if has_3d_ref || sp_in.abs() <= 0.04 {
                *z
            } else {
                let tan_p = (sp_in / cp_in.max(1e-6)).clamp(-0.85, 0.85);
                *z + (step_fwd * tan_p).clamp(-0.10, 0.10)
            };
            let o = ctx.grid.full_body_occupancy_3d_sc(
                [x, y, z_unobs],
                cy,
                sy,
                sp_in,
                cp_in,
                0.0,
                1.0,
            );
            if o < 0 && t >= 4 {
                *z = z_unobs;
                return (0, false, None, true);
            }
            if o != 0 {
                return (o, false, None, true);
            }
            *z = z_unobs;
            let mid_blk = departed_to_free
                && t < 10
                && mid_step_moved
                && (speed_sq > 0.16 || abs_wz > 0.35)
                && {
                    let mid = [
                        0.5 * (prev_pos[0] + x),
                        0.5 * (prev_pos[1] + y),
                        0.5 * (prev_pos[2] + *z),
                    ];
                    let sp_m = (*pitch_sin).clamp(-0.78, 0.78);
                    let cp_m = (1.0 - sp_m * sp_m).max(0.0).sqrt();
                    ctx.grid.full_body_occupancy_3d_sc(mid, mc, ms, sp_m, cp_m, 0.0, 1.0) > 0
                };
            (0, mid_blk, None, true)
        }
        SupportQueryFast::Blocked => {
            let cp_in = (1.0 - sp_in * sp_in).max(0.0).sqrt();
            let o_fb = ctx.grid.full_body_occupancy_3d_sc([x, y, *z], cy, sy, sp_in, cp_in, 0.0, 1.0);
            if o_fb < 0 && t >= 4 && *gap_dist_m == 0.0 {
                *last_supported = false;
                return (0, false, None, true);
            }
            // Bridge isolated sparse-PCD pinholes (<= max_gap_m) when 3D body is clear;
            // confirmed cliffs fail `terminal_gap_blocked` when unrecovered.
            let step_d = step_xy.max(1e-4);
            if o_fb == 0
                && *gap_dist_m + step_d <= max_gap_m
                && *total_gap_dist_m + step_d <= max_total_gap_m
                && *gap_steps < 8
            {
                if *gap_dist_m == 0.0 {
                    *gap_start_t = t as u8;
                }
                *gap_dist_m += step_d;
                *total_gap_dist_m += step_d;
                *gap_steps += 1;
                *last_supported = false;
                return (0, false, None, true);
            }
            (1, true, None, false)
        }
    }
}

/// Running best-rollout tracker shared across MPPI evaluation stages.
#[derive(Clone, Copy)]
pub(super) struct EvalBest {
    pub(super) min_cost: f64,
    pub(super) best_k: Option<usize>,
    pub(super) feasible_count: usize,
    pub(super) best_eval: RolloutEval,
}

impl EvalBest {
    #[inline(always)]
    pub(super) fn new() -> Self {
        Self {
            min_cost: INFEASIBLE_COST,
            best_k: None,
            feasible_count: 0,
            best_eval: RolloutEval::infeasible(),
        }
    }

    #[inline(always)]
    pub(super) fn record(&mut self, idx: usize, eval: RolloutEval) {
        if eval.feasible {
            self.feasible_count += 1;
            if eval.cost < self.min_cost {
                self.min_cost = eval.cost;
                self.best_k = Some(idx);
                self.best_eval = eval;
            }
        }
    }
}

impl RolloutEval {
    #[inline(always)]
    pub(super) fn infeasible() -> Self {
        Self {
            feasible: false,
            cost: INFEASIBLE_COST,
            end_s: 0.0,
            end_cross: 0.0,
            min_clearance_m: 0.0,
            lateral_bias: 0.0,
            escaped_margin: false,
        }
    }
}

/// Exact midpoint SE(2) kinematics step over `HORIZON_DT_S`.
#[inline(always)]
pub(super) fn step_se2(
    x: &mut f64,
    y: &mut f64,
    cy: &mut f64,
    sy: &mut f64,
    vx: f64,
    vy: f64,
    wz: f64,
) -> (f64, f64) {
    let half_d = 0.5 * wz * DT;
    let h2 = half_d * half_d;
    let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
    let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
    let mc = *cy * ch - *sy * sh;
    let ms = *sy * ch + *cy * sh;
    *x += (vx * mc - vy * ms) * DT;
    *y += (vx * ms + vy * mc) * DT;
    *cy = mc * ch - ms * sh;
    *sy = ms * ch + mc * sh;
    (mc, ms)
}

#[inline(always)]
fn goal_tangent(
    s_cur: f64,
    end_goal_s_thr: f64,
    x: f64,
    y: f64,
    goal_xyz: [f64; 3],
    raw_tc: f64,
    raw_ts: f64,
) -> (f64, f64) {
    if s_cur >= end_goal_s_thr {
        let gx = goal_xyz[0] - x;
        let gy = goal_xyz[1] - y;
        let g2 = gx * gx + gy * gy;
        if g2 > 0.0036 {
            let inv_g = 1.0 / g2.sqrt();
            return (gx * inv_g, gy * inv_g);
        }
    }
    (raw_tc, raw_ts)
}

#[inline(always)]
fn rect_corners_3d(
    pos: [f64; 3],
    cy: f64,
    sy: f64,
    pitch_sin: f64,
    hl: f64,
    hw: f64,
) -> [[f64; 3]; 8] {
    let (lx, ly) = (hl * cy, hl * sy);
    let (wx, wy) = (-hw * sy, hw * cy);
    let dz = hl * pitch_sin;
    let z0 = pos[2];
    let (zf, zr) = (z0 + dz, z0 - dz);
    [
        [pos[0] + lx + wx, pos[1] + ly + wy, zf],
        [pos[0] + lx - wx, pos[1] + ly - wy, zf],
        [pos[0] - lx + wx, pos[1] - ly + wy, zr],
        [pos[0] - lx - wx, pos[1] - ly - wy, zr],
        [pos[0] + wx, pos[1] + wy, z0],
        [pos[0] - wx, pos[1] - wy, z0],
        [pos[0] + lx, pos[1] + ly, zf],
        [pos[0] - lx, pos[1] - ly, zr],
    ]
}

#[inline(always)]
pub(super) fn rect_corners_min_dist(
    flat_plane: Option<EsdfFlatPlane<'_>>,
    esdf: &LocalEsdf3d,
    pos: [f64; 3],
    cy: f64,
    sy: f64,
    pitch_sin: f64,
    hl: f64,
    hw: f64,
) -> f32 {
    if let Some(fp) = flat_plane {
        let (lx, ly) = ((hl * cy) as f32, (hl * sy) as f32);
        let (wx, wy) = ((-hw * sy) as f32, (hw * cy) as f32);
        let d1 = fp.distance_local_4(
            [lx + wx, lx - wx, -lx + wx, -lx - wx],
            [ly + wy, ly - wy, -ly + wy, -ly - wy],
        );
        let d2 = fp.distance_local_4([wx, -wx, lx, -lx], [wy, -wy, ly, -ly]);
        d1.into_iter().chain(d2).fold(f32::INFINITY, f32::min)
    } else {
        rect_corners_3d(pos, cy, sy, pitch_sin, hl, hw)
            .into_iter()
            .fold(f32::INFINITY, |m, p| m.min(esdf.distance_m(p)))
    }
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn rect_guard_blocked(
    fp_opt: Option<EsdfFlatPlane<'_>>,
    esdf: &LocalEsdf3d,
    ctx: &RolloutCtx<'_>,
    pos: [f64; 3],
    rx_loc: f32,
    ry_loc: f32,
    cy: f64,
    sy: f64,
    pitch_sin: f64,
    step_esdf: f64,
) -> bool {
    let Some((rcx, rcy, rmin, rshell)) = ctx.rect_corner_guard else {
        return false;
    };
    if !ctx.esdf_valid || step_esdf > rshell {
        return false;
    }
    let rmin_f = rmin as f32;
    if let Some(fp) = fp_opt {
        let (lx, ly) = ((rcx * cy) as f32, (rcx * sy) as f32);
        let (wx, wy) = ((-rcy * sy) as f32, (rcy * cy) as f32);
        let d1 = fp.distance_local_4(
            [rx_loc + lx + wx, rx_loc + lx - wx, rx_loc - lx + wx, rx_loc - lx - wx],
            [ry_loc + ly + wy, ry_loc + ly - wy, ry_loc - ly + wy, ry_loc - ly - wy],
        );
        if d1.iter().any(|&d| d < rmin_f) {
            return true;
        }
        let d2 = fp.distance_local_4(
            [rx_loc + wx, rx_loc - wx, rx_loc + lx, rx_loc - lx],
            [ry_loc + wy, ry_loc - wy, ry_loc + ly, ry_loc - ly],
        );
        d2.iter().any(|&d| d < rmin_f)
    } else {
        rect_corners_3d(pos, cy, sy, pitch_sin, rcx, rcy)
            .into_iter()
            .any(|p| esdf.distance_m(p) < rmin_f)
    }
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn cyl_min_sq(
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    qx: f64,
    qy: f64,
    a_ok: bool,
    b_ok: bool,
) -> f64 {
    let da = if a_ok {
        (ax - qx) * (ax - qx) + (ay - qy) * (ay - qy)
    } else {
        f64::INFINITY
    };
    let db = if b_ok {
        (bx - qx) * (bx - qx) + (by - qy) * (by - qy)
    } else {
        f64::INFINITY
    };
    da.min(db)
}

/// Evaluate one cached timed 3D dynamic prediction against twin-cylinder midpoint + endpoint.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
pub(super) fn eval_cached_pred(
    pred: &PrecompPred,
    t: usize,
    x: f64,
    y: f64,
    fx: f64,
    fy: f64,
    rx: f64,
    ry: f64,
    mfx: f64,
    mfy: f64,
    mrx: f64,
    mry: f64,
    f_end_z: bool,
    r_end_z: bool,
    f_mid_z: bool,
    r_mid_z: bool,
    soft_dyn: bool,
    cyl_off: f64,
    brake_pos: &[[f64; 2]; 2],
    brake_cs: &[[f64; 2]; 2],
    init_cyl: Option<(f64, f64, f64, f64)>,
    max_relaxed_pen: &mut f64,
) -> Option<f64> {
    let [px, py] = pred.end_xy[t];
    let [px_m, py_m] = pred.mid_xy[t];
    let d_mid_sq = cyl_min_sq(mfx, mfy, mrx, mry, px_m, py_m, f_mid_z, r_mid_z);
    let d_end_sq = cyl_min_sq(fx, fy, rx, ry, px, py, f_end_z, r_end_z);
    let d_dyn_sq = d_mid_sq.min(d_end_sq);
    let mut delta = 0.0;

    if d_dyn_sq <= pred.hard_r_sq {
        if !soft_dyn && t < 11 {
            return None;
        }
        if soft_dyn && t < 2 {
            if t == 0 {
                if let Some((ifx, ify, irx, iry)) = init_cyl {
                    let [cx0, cy0] = pred.curr_xy;
                    let init_sep_sq = cyl_min_sq(ifx, ify, irx, iry, cx0, cy0, f_end_z, r_end_z);
                    let d_curr_sq = cyl_min_sq(fx, fy, rx, ry, cx0, cy0, f_end_z, r_end_z);
                    if d_curr_sq < init_sep_sq - 0.004 {
                        return None;
                    }
                }
            }
            let core_r = 0.85 * pred.hard_r;
            if d_dyn_sq <= core_r * core_r {
                let [bpx, bpy] = brake_pos[t];
                let [bcy, bsy] = brake_cs[t];
                let start_to_end_sq = cyl_min_sq(
                    bpx + cyl_off * bcy,
                    bpy + cyl_off * bsy,
                    bpx - cyl_off * bcy,
                    bpy - cyl_off * bsy,
                    px,
                    py,
                    f_end_z,
                    r_end_z,
                );
                if d_end_sq < start_to_end_sq - 0.004 {
                    return None;
                }
            }
        }
        let pen = (pred.hard_r - d_dyn_sq.sqrt()) * (1.0 / 0.25);
        if soft_dyn {
            let time_decay = (1.0 - (t as f64) * 0.05).clamp(0.50, 1.0);
            let base_w = 260.0 + 260.0 * time_decay;
            *max_relaxed_pen = max_relaxed_pen.max(pen * (1.0 + 0.15 * time_decay));
            delta += (base_w + 900.0 * pen * pen) * DT;
        } else {
            delta += (140.0 + 360.0 * pen * pen) * DT;
        }
    } else if d_dyn_sq < pred.dyn_buf_sq {
        let d_dyn = d_dyn_sq.sqrt();
        let d_pen = pred.dyn_buf - d_dyn;
        delta += pred.dyn_soft_scale * d_pen * d_pen * DT;
        if d_dyn < pred.near_r {
            let npen = (pred.near_r - d_dyn) * pred.inv_near_span;
            delta += pred.near_weight * npen * npen * DT;
        }
    }
    if pred.has_tube && d_end_sq < pred.tube_cull_r_sq {
        let u_proj = (((x - px) * pred.rdx + (y - py) * pred.rdy) * pred.inv_rlen_sq).clamp(0.0, 1.0);
        let qx = px + u_proj * pred.rdx;
        let qy = py + u_proj * pred.rdy;
        let d_tube_sq = cyl_min_sq(fx, fy, rx, ry, qx, qy, f_end_z, r_end_z);
        if d_tube_sq < pred.tube_r_sq {
            let tpen = (pred.tube_r - d_tube_sq.sqrt()) * pred.inv_tube_r;
            delta += 28.0 * tpen * tpen * DT;
        }
    }
    // Guard measured pedestrian footprint over t < 0.4 s against sudden stops & velocity noise.
    if t < 4 {
        let [sx0, sy0] = pred.start_xy;
        let d_stop_sq = cyl_min_sq(fx, fy, rx, ry, sx0, sy0, f_end_z, r_end_z);
        if d_stop_sq < pred.stop_r_sq {
            let spen = (pred.stop_r - d_stop_sq.sqrt()) * (1.0 / 0.16);
            delta += 45.0 * spen * spen * DT;
        }
    }
    Some(delta)
}

/// Clean Nav2-style MPPI stage critics: single clearance critic + path follow + path angle +
/// prefer forward + control smoothness (zero modal flags, zero 4-layer wall crushing).
#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn stage_cost<const HAS_PREDS: bool>(
    ctx: &RolloutCtx<'_>,
    t: usize,
    u: [f64; 3],
    prev_u: [f64; 3],
    clr: f64,
    cross_sq: f64,
    signed_cross: f64,
    cos_yaw_diff: f64,
    step_on_slope: bool,
    cost: &mut f64,
) {
    let mut c = *cost;

    // 1. ObstaclesCritic (Nav2-aligned): gentle wall-centering repulsion (max 6.48 < 8.37 at 0.3 m/s)
    //    keeps tight legal doorways open instead of letting [0,0,0] win by cost inversion;
    //    dynamic cushion prevents actuator-slew wall brushes, and scales up on icy slip.
    if clr < ctx.eff_esdf_margin {
        let slip_boost = 1.0 + 30.0 * ctx.lat_slip_vy.abs();
        let (w_soft, w_crit) = if HAS_PREDS {
            if ctx.reverse_yield { (5.5, 18.0) } else { (1.8, 4.5) }
        } else {
            (1.2, 2.4)
        };
        let pen = (ctx.eff_esdf_margin - clr) * ctx.inv_margin;
        c += w_soft * slip_boost * pen * pen * DT;
        if clr < ctx.crit_margin {
            let cpen = (ctx.crit_margin - clr) * ctx.inv_crit;
            c += w_crit * slip_boost * cpen * cpen * DT;
        }
        if HAS_PREDS && clr < 0.02 {
            let spen = (0.02 - clr) * (1.0 / 0.02);
            c += 18.0 * spen * spen * DT;
        }
    }

    // 2. PathFollowCritic + static bypass side tie-breaker.
    let eff_cross_w = if ctx.reverse_yield {
        if HAS_PREDS && !ctx.on_slope { 0.0 } else { 0.35 }
    } else {
        ctx.cross_w
    };
    c += eff_cross_w * cross_sq * DT;
    if ctx.detour_side != 0
        && signed_cross.abs() > 0.06
        && signed_cross * (ctx.detour_side as f64) < 0.0
    {
        let side_w = if HAS_PREDS {
            if ctx.reverse_yield { 14.0 } else { 5.5 }
        } else {
            1.8
        };
        c += side_w * signed_cross.abs() * DT;
    }

    // 3. PathAngleCritic / PathAlignCritic: continuous heading alignment without binary vx freeze.
    let yaw_w = if ctx.bypass_active {
        1.0
    } else if ctx.reverse_yield && HAS_PREDS && !step_on_slope {
        0.4
    } else if step_on_slope {
        if HAS_PREDS { 6.5 } else { 3.2 }
    } else {
        2.2
    };
    c += yaw_w * (1.0 - cos_yaw_diff) * DT;
    if !HAS_PREDS && !ctx.bypass_active && cos_yaw_diff < COS_MISALIGN_THR && u[0] > 0.05 {
        let excess = cos_yaw_diff.acos() - 1.02;
        c += 14.0 * excess * u[0] * DT;
    }

    // 4. PreferForwardCritic: prefer forward LiDAR orientation unless escaping, yielding, or
    //    boxed in a tight bay where in-place turning is physically blocked by walls.
    if !ctx.reverse_yield && !ctx.in_start_margin && u[0] < -0.01 {
        let rev_w = if HAS_PREDS {
            140.0
        } else if ctx.on_slope {
            50.0
        } else if ctx.turn_blocked {
            1.0
        } else {
            32.0
        };
        c += rev_w * (-u[0]) * DT;
    }

    // 5. Effort & smoothness regularization (keep axial alignment when retreating on stairs,
    //    unlock snappy lateral/yaw pullouts during dynamic yield).
    let effort_scale = if ctx.reverse_yield && HAS_PREDS && !step_on_slope { 0.15 } else { 1.0 };
    let wz_w = if step_on_slope && HAS_PREDS {
        4.0
    } else if HAS_PREDS && !ctx.reverse_yield && u[0] < 0.08 {
        3.2
    } else {
        0.35
    };
    c += effort_scale * (2.5 * (u[1] * u[1]) + wz_w * (u[2] * u[2])) * DT;
    let dvx = u[0] - prev_u[0];
    let dvy = u[1] - prev_u[1];
    let dwz = u[2] - prev_u[2];
    let step_w = if ctx.reverse_yield && HAS_PREDS && !step_on_slope {
        0.40
    } else if HAS_PREDS {
        if t == 0 { 0.85 } else { 0.45 }
    } else if t == 0 {
        1.6
    } else {
        0.65
    };
    c += step_w * (dvx * dvx + dvy * dvy + 1.2 * dwz * dwz);
    if HAS_PREDS && !ctx.reverse_yield {
        if prev_u[2].abs() > 0.10 && u[2] * prev_u[2] < -0.01 {
            c += if t == 0 && u[0] < 0.10 { 1.35 } else { 0.45 };
        }
        if prev_u[0].abs() > 0.12 && u[0] * prev_u[0] < -0.02 {
            c += 1.4;
        }
    }

    *cost = c;
}

impl Mppi3dController {
    #[inline(always)]
    fn record_eval(&mut self, idx: usize, eval: RolloutEval, best: &mut EvalBest) {
        self.feasible[idx] = eval.feasible;
        self.costs[idx] = eval.cost;
        self.lateral_bias[idx] = eval.lateral_bias;
        best.record(idx, eval);
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn prepare_pred_cache(
        &mut self,
        grid: &ScanGridView<'_>,
        cyl_off: f64,
        max_step_disp: f64,
        loc_uncertainty_m: f64,
        cp_pad_m: f64,
    ) {
        let preds = grid.grid.predictions();
        let (pred_age, pred_horizon) = grid.grid.prediction_timing();
        if preds.is_empty() || pred_horizon <= 0.0 {
            self.pred_cache_len = 0;
            return;
        }
        let inv_h = 1.0 / pred_horizon;
        let ray_scale = (0.75 * inv_h).clamp(0.4, 1.0);
        let age_hard_pad = (pred_age.max(0.0) * 0.30).min(0.08);
        let age_pad = (pred_age.max(0.0) * 0.20).min(0.10);
        let loc_pad = finite_clamp(loc_uncertainty_m, 0.0, 0.25, 0.0);
        let cp_pad = finite_clamp(cp_pad_m, 0.0, 0.35, 0.0);
        let n = preds.len().min(MAX_FAST_PREDS);
        self.pred_cache_len = n;
        let use_filtered = self.prev_pred_len == n;
        for (i, (slot, pred)) in self.pred_cache[..n].iter_mut().zip(preds.iter()).enumerate() {
            let (pdx, pdy) = if use_filtered {
                let (_, _, fvx, fvy) = self.prev_preds[i];
                (fvx * pred_horizon, fvy * pred_horizon)
            } else {
                (pred.end_x - pred.start_x, pred.end_y - pred.start_y)
            };
            let plen_sq = pdx * pdx + pdy * pdy;
            let hard_r = pred.radius + age_hard_pad;
            let dyn_buf = hard_r + 0.42 + age_pad + loc_pad + 1.15 * cp_pad;
            let stop_r = hard_r + 0.10 + 0.70 * cp_pad;
            let tube_r = hard_r + 0.10 + 0.5 * age_pad + 0.75 * loc_pad + 0.25 * cp_pad;
            let (has_tube, rdx, rdy, inv_rlen_sq, rlen, inv_rlen) = if plen_sq > 0.04 {
                let rdx = pdx * ray_scale;
                let rdy = pdy * ray_scale;
                let rlen_sq = rdx * rdx + rdy * rdy;
                let rlen = rlen_sq.sqrt();
                (true, rdx, rdy, 1.0 / rlen_sq, rlen, 1.0 / rlen.max(1e-6))
            } else {
                (false, 0.0, 0.0, 0.0, 0.0, 0.0)
            };
            let plen = plen_sq.sqrt();
            let pred_half_step = 0.5 * DT * inv_h * plen;
            let tube_reach = if has_tube { tube_r + rlen } else { 0.0 };
            let max_f = (2.02 * inv_h).min(1.35);
            let f4 = ((pred_age + 4.0 * DT) * inv_h).clamp(0.0, max_f);
            let broad_r = (dyn_buf + 0.5 * max_step_disp + pred_half_step)
                .max(tube_reach)
                .max(stop_r + f4 * plen)
                + cyl_off
                + 1e-3;
            let f0 = (pred_age * inv_h).clamp(0.0, max_f);
            let dyn_span = (dyn_buf - hard_r).max(0.05);
            let dyn_w = (22.0 * (dyn_span / 0.42) * (dyn_span / 0.42)).min(30.0);
            let near_span = 0.08 + 0.5 * age_pad + 0.88 * cp_pad;

            slot.min_z = pred.min_z;
            slot.max_z = pred.max_z;
            slot.hard_r = hard_r;
            slot.hard_r_sq = hard_r * hard_r;
            slot.dyn_buf = dyn_buf;
            slot.dyn_buf_sq = dyn_buf * dyn_buf;
            slot.dyn_soft_scale = dyn_w / (dyn_span * dyn_span);
            slot.near_r = hard_r + near_span;
            slot.inv_near_span = 1.0 / near_span;
            slot.near_weight = (78.0 + 30.0 * (cp_pad * (1.0 / 0.35))).min(108.0);
            slot.stop_r = stop_r;
            slot.stop_r_sq = stop_r * stop_r;
            slot.start_xy = [pred.start_x, pred.start_y];
            slot.curr_xy = [pred.start_x + f0 * pdx, pred.start_y + f0 * pdy];
            slot.tube_r = tube_r;
            slot.tube_r_sq = tube_r * tube_r;
            slot.tube_cull_r_sq = if has_tube {
                let tr = tube_r + rlen + 1e-4;
                tr * tr
            } else {
                0.0
            };
            slot.inv_tube_r = 1.0 / tube_r.max(0.20);
            slot.broad_cull_sq = broad_r * broad_r;
            slot.rdx = rdx;
            slot.rdy = rdy;
            slot.inv_rlen = inv_rlen;
            slot.inv_rlen_sq = inv_rlen_sq;
            slot.has_tube = has_tube;
            for t in 0..HORIZON_STEPS {
                let f_mid = ((pred_age + (t as f64 + 0.5) * DT) * inv_h).clamp(0.0, max_f);
                let f_end = ((pred_age + (t as f64 + 1.0) * DT) * inv_h).clamp(0.0, max_f);
                slot.mid_xy[t] = [pred.start_x + f_mid * pdx, pred.start_y + f_mid * pdy];
                slot.end_xy[t] = [pred.start_x + f_end * pdx, pred.start_y + f_end * pdy];
            }
        }
    }

    pub(super) fn eval_feasible_then_range(
        &mut self,
        prev_end: usize,
        new_end: usize,
        ctx: &RolloutCtx<'_>,
        has_preds: bool,
        best: &mut EvalBest,
    ) {
        self.eval_batch(0..new_end, prev_end, ctx, has_preds, best);
    }

    pub(super) fn eval_range(
        &mut self,
        range: std::ops::Range<usize>,
        ctx: &RolloutCtx<'_>,
        has_preds: bool,
        best: &mut EvalBest,
    ) {
        self.eval_batch(range, 0, ctx, has_preds, best);
    }

    fn eval_batch(
        &mut self,
        range: std::ops::Range<usize>,
        skip_infeasible_before: usize,
        ctx: &RolloutCtx<'_>,
        has_preds: bool,
        best: &mut EvalBest,
    ) {
        let margin = if has_preds {
            (16.0 * ctx.temp + 3.0).max(80.0)
        } else {
            16.0 * ctx.temp + 3.0
        };
        let start = range.start;
        let end = range.end;
        let has_full_body =
            ctx.grid.has_surface_layers() && ctx.grid.grid.body_profile().is_some();
        let active_n = if skip_infeasible_before > start {
            let filt_end = skip_infeasible_before.min(end);
            (start..filt_end).filter(|&i| self.feasible[i]).count()
                + end.saturating_sub(filt_end)
        } else {
            end.saturating_sub(start)
        };
        if has_full_body
            && active_n >= 48
            && lingtu_nav_local::worker_pool::is_uncontended()
            && lingtu_nav_local::worker_pool::worker_threads() > 1
        {
            let init_bound = if !ctx.reverse_yield && best.best_k.is_some() {
                best.min_cost + margin
            } else {
                f64::INFINITY
            };
            let mut scratch = std::mem::take(&mut self.eval_scratch);
            if scratch.len() < end {
                scratch.resize(K_MAX_TOTAL.max(end), RolloutEval::infeasible());
            }
            {
                let ctrl: &Mppi3dController = self;
                lingtu_nav_local::worker_pool::parallel_for_chunks_mut(
                    &mut scratch[start..end],
                    1,
                    4,
                    |rel_start, out| {
                        for (off, slot) in out.iter_mut().enumerate() {
                            let idx = start + rel_start + off;
                            if idx < skip_infeasible_before && !ctrl.feasible[idx] {
                                *slot = RolloutEval::infeasible();
                                continue;
                            }
                            *slot = if has_preds {
                                ctrl.evaluate_rollout_core::<true, false>(
                                    &ctrl.candidates[idx],
                                    ctx,
                                    init_bound,
                                )
                            } else {
                                ctrl.evaluate_rollout_core::<false, false>(
                                    &ctrl.candidates[idx],
                                    ctx,
                                    init_bound,
                                )
                            };
                        }
                    },
                );
            }
            self.eval_scratch = scratch;
            for idx in start..end {
                if idx < skip_infeasible_before && !self.feasible[idx] {
                    continue;
                }
                let eval = self.eval_scratch[idx];
                self.record_eval(idx, eval, best);
            }
            return;
        }
        for idx in start..end {
            if idx < skip_infeasible_before && !self.feasible[idx] {
                continue;
            }
            let cost_bound = if !ctx.reverse_yield && best.best_k.is_some() {
                best.min_cost + margin
            } else {
                f64::INFINITY
            };
            let eval = if has_preds {
                self.evaluate_rollout_core::<true, false>(&self.candidates[idx], ctx, cost_bound)
            } else {
                self.evaluate_rollout_core::<false, false>(&self.candidates[idx], ctx, cost_bound)
            };
            self.record_eval(idx, eval, best);
        }
    }

    #[inline]
    pub(super) fn eval_exact(
        &self,
        seq: &[[f64; 3]; HORIZON_STEPS],
        ctx: &RolloutCtx<'_>,
        has_preds: bool,
    ) -> RolloutEval {
        if has_preds {
            self.evaluate_rollout_core::<true, true>(seq, ctx, f64::INFINITY)
        } else {
            self.evaluate_rollout_core::<false, true>(seq, ctx, f64::INFINITY)
        }
    }

    #[cfg(test)]
    #[inline]
    pub(super) fn evaluate_rollout_impl<const HAS_PREDS: bool>(
        &self,
        seq: &[[f64; 3]; HORIZON_STEPS],
        ctx: &RolloutCtx<'_>,
        cost_bound: f64,
    ) -> RolloutEval {
        self.evaluate_rollout_core::<HAS_PREDS, true>(seq, ctx, cost_bound)
    }

    #[inline]
    fn evaluate_rollout_core<const HAS_PREDS: bool, const STRICT_MID: bool>(
        &self,
        seq: &[[f64; 3]; HORIZON_STEPS],
        ctx: &RolloutCtx<'_>,
        cost_bound: f64,
    ) -> RolloutEval {
        let mut x = ctx.start_pos[0];
        let mut y = ctx.start_pos[1];
        let mut z = ctx.start_pos[2];
        let mut yaw = ctx.start_yaw;
        let mut cy = ctx.start_cy;
        let mut sy = ctx.start_sy;
        let mut hint = 0usize;

        let mut cost = 0.0;
        let mut min_clr = f64::INFINITY;
        let mut lat_sum = 0.0;
        let mut departed_to_free = !ctx.in_start_margin;
        let mut prev_u = [self.last_cmd.vx, self.last_cmd.vy, self.last_cmd.wz];
        let mut exec_u = ctx.init_exec_u;

        let lag_alpha = ctx.lag_alpha;
        let vy_gain = ctx.vy_gain;
        let fp_opt = ctx.flat_plane;
        let has_full_body = ctx.grid.has_surface_layers() && ctx.grid.grid.body_profile().is_some();
        let has_3d_ref = fp_opt.is_none() && ctx.flat_z_slice.is_none();
        let cached_preds = &self.pred_cache[..self.pred_cache_len];

        let mut last_s = ctx.start_s;
        let mut last_signed_cross = 0.0_f64;
        let mut last_clr = f64::INFINITY;
        let mut last_tc = ctx.start_cy;
        let mut last_ts = ctx.start_sy;
        let mut pitch_sin = if has_full_body { ctx.start_pitch_sin } else { 0.0_f64 };
        let mut last_supported = has_full_body && ctx.start_supported;
        let mut gap_dist_m = 0.0_f64;
        let mut total_gap_dist_m = 0.0_f64;
        let mut gap_steps = 0u8;
        let mut gap_start_t = u8::MAX;
        let mut supported_ahead = 0u8;
        let mut supported_prefix = 0u8;
        let mut in_prefix = has_full_body && ctx.start_supported;
        let mut unobs_spd_pen = 0.0_f64;
        let mut max_relaxed_pen = 0.0_f64;
        let mut brake_pos = [[ctx.start_pos[0], ctx.start_pos[1]]; 2];
        let mut brake_cs = [[ctx.start_cy, ctx.start_sy]; 2];
        if HAS_PREDS && ctx.soft_dyn {
            let (mut bx, mut by) = (ctx.start_pos[0], ctx.start_pos[1]);
            let (mut bcy, mut bsy) = (ctx.start_cy, ctx.start_sy);
            let mut bu = ctx.init_exec_u;
            for bt in 0..2 {
                let act_vx = if bt == 0 && ctx.delay_frac > 0.0 && ctx.inflight_u[0] > 0.10 {
                    ctx.delay_frac * ctx.inflight_u[0]
                } else {
                    0.0
                };
                let target_bu = [act_vx, 0.0, 0.0];
                for ax in 0..3 {
                    bu[ax] += lag_alpha * (target_bu[ax] - bu[ax]);
                }
                step_se2(&mut bx, &mut by, &mut bcy, &mut bsy, bu[0], bu[1], bu[2]);
                brake_pos[bt] = [bx, by];
                brake_cs[bt] = [bcy, bsy];
            }
        }
        let init_cyl = if HAS_PREDS && ctx.soft_dyn {
            let (iox, ioy) = (ctx.cyl_off * ctx.start_cy, ctx.cyl_off * ctx.start_sy);
            Some((ctx.start_pos[0] + iox, ctx.start_pos[1] + ioy, ctx.start_pos[0] - iox, ctx.start_pos[1] - ioy))
        } else {
            None
        };

        for (t, &u) in seq.iter().enumerate() {
            // Continuous first-order actuator response with in-flight braking lag under dynamic actors.
            let act_vx = if HAS_PREDS && t == 0 && ctx.delay_frac > 0.0 && ctx.inflight_u[0] > u[0] + 0.10 {
                ctx.delay_frac * ctx.inflight_u[0] + (1.0 - ctx.delay_frac) * u[0]
            } else {
                u[0]
            };
            let target_u = [act_vx, u[1] * vy_gain, u[2]];
            for ax in 0..3 {
                exec_u[ax] += lag_alpha * (target_u[ax] - exec_u[ax]);
            }

            let prev_pos = [x, y, z];
            let dtheta = exec_u[2] * DT;
            let (mc, ms) = step_se2(
                &mut x,
                &mut y,
                &mut cy,
                &mut sy,
                exec_u[0],
                exec_u[1] + ctx.lat_slip_vy,
                exec_u[2],
            );
            yaw += dtheta;

            let (s_cur, cross_sq, signed_cross, raw_tc, raw_ts, z_ref, slope_sin, ref_stair_ahead, next_hint) =
                self.project_local(x, y, hint);
            let eff_slope = if !self.ref_is_flat && ctx.cyl_off > 0.05 {
                let wb = self.wheelbase_slope_sin(s_cur, ctx.cyl_off);
                if wb.abs() > slope_sin.abs() { wb } else { slope_sin }
            } else {
                slope_sin
            };
            let z_ref_step = if fp_opt.is_some() || ctx.flat_z_slice.is_some() {
                if !has_full_body {
                    pitch_sin = 0.0;
                } else if last_supported && pitch_sin.abs() > 0.04 {
                    let step_fwd = (x - prev_pos[0]) * cy + (y - prev_pos[1]) * sy;
                    let sp_c = pitch_sin.clamp(-0.78, 0.78);
                    let tan_c = (sp_c / (1.0 - sp_c * sp_c).sqrt()).clamp(-0.85, 0.85);
                    z += (step_fwd * tan_c).clamp(-0.12, 0.12);
                }
                ctx.start_pos[2] + ctx.step_z_bias
            } else {
                let z_decay = (1.0 - (s_cur - ctx.start_s).abs() * (1.0 / 1.2)).clamp(0.0, 1.0);
                let z_ref_target = z_ref + ctx.z_ref_offset * z_decay;
                if has_full_body && last_supported {
                    let step_fwd = (x - prev_pos[0]) * cy + (y - prev_pos[1]) * sy;
                    let sp_c = pitch_sin.clamp(-0.78, 0.78);
                    let tan_c = (sp_c / (1.0 - sp_c * sp_c).sqrt()).clamp(-0.85, 0.85);
                    z += (step_fwd * tan_c).clamp(-0.12, 0.12);
                } else {
                    let step_xy = (x - prev_pos[0]).hypot(y - prev_pos[1]);
                    let max_dz = (step_xy * 1.10).clamp(0.015, 0.14);
                    z += (z_ref_target - z).clamp(-max_dz, max_dz);
                    pitch_sin = if eff_slope.abs() > 0.02 {
                        (eff_slope * (cy * raw_tc + sy * raw_ts)).clamp(-0.78, 0.78)
                    } else {
                        0.0
                    };
                }
                z_ref_target
            };

            let (ox, oy) = (ctx.cyl_off * cy, ctx.cyl_off * sy);
            let rx_loc = (x - ctx.start_pos[0]) as f32;
            let ry_loc = (y - ctx.start_pos[1]) as f32;
            let z_esdf = z;
            let pitch_esdf = pitch_sin;
            let stay_on_flat = !has_full_body
                || ((z_esdf - ctx.start_pos[2]).abs() <= 0.04 && pitch_esdf.abs() <= 0.04);

            let mut step_unobs = false;
            let mut step_sp: Option<SupportPose3d> = None;
            let speed_sq = exec_u[0] * exec_u[0] + exec_u[1] * exec_u[1];
            let step_xy = (x - prev_pos[0]).hypot(y - prev_pos[1]);
            let (occ, fb_mid_blocked) = if has_full_body {
                let step_fwd = (x - prev_pos[0]) * cy + (y - prev_pos[1]) * sy;
                let (o, mblk, sp_opt, unobs) = eval_full_body_step::<STRICT_MID>(
                    ctx,
                    t,
                    x,
                    y,
                    &mut z,
                    prev_pos,
                    cy,
                    sy,
                    mc,
                    ms,
                    &mut pitch_sin,
                    step_fwd,
                    step_xy,
                    speed_sq,
                    exec_u[2].abs(),
                    has_3d_ref,
                    departed_to_free,
                    &mut last_supported,
                    &mut gap_dist_m,
                    &mut total_gap_dist_m,
                    &mut gap_steps,
                    &mut gap_start_t,
                );
                step_sp = sp_opt;
                step_unobs = unobs;
                (o, mblk)
            } else {
                let o = if let Some(z_plane_off) = ctx.flat_occ_z {
                    ctx.grid.cylinder_occupancy_flat(x, y, ox, oy, z_plane_off)
                } else {
                    ctx.grid.cylinder_occupancy_pitched([x, y, z], yaw, cy, sy, ctx.cyl_off * pitch_sin)
                };
                let o = if o < 0 && t >= 4 {
                    step_unobs = true;
                    0
                } else {
                    o
                };
                (o, false)
            };
            if (occ != 0 || fb_mid_blocked) && departed_to_free {
                return RolloutEval::infeasible();
            }
            if !has_full_body && t < 10 && departed_to_free && speed_sq > 0.16 {
                let (mx, my, mz) = (0.5 * (prev_pos[0] + x), 0.5 * (prev_pos[1] + y), 0.5 * (prev_pos[2] + z));
                let (mox, moy) = (ctx.cyl_off * mc, ctx.cyl_off * ms);
                let mid_occ = if let Some(z_plane_off) = ctx.flat_occ_z {
                    ctx.grid.cylinder_occupancy_flat(mx, my, mox, moy, z_plane_off)
                } else {
                    ctx.grid.cylinder_occupancy_pitched([mx, my, mz], yaw - 0.5 * dtheta, mc, ms, ctx.cyl_off * pitch_sin)
                };
                if mid_occ > 0 {
                    return RolloutEval::infeasible();
                }
            }
            let step_esdf = if let Some(fp) = fp_opt.filter(|_| stay_on_flat) {
                fp.twin_cylinder_local(rx_loc, ry_loc, ox as f32, oy as f32) as f64
            } else if let Some(zs) = ctx.flat_z_slice.filter(|_| stay_on_flat) {
                ctx.esdf.twin_cylinder_distance_flat(x, y, ox, oy, zs) as f64
            } else if ctx.esdf_valid {
                ctx.esdf.twin_cylinder_distance_pitched(
                    [x, y, z_esdf],
                    cy,
                    sy,
                    ctx.cyl_off,
                    ctx.cyl_off * pitch_esdf,
                ) as f64
            } else {
                ctx.esdf.max_dist_m() as f64
            };
            let rect_blocked = !has_full_body
                && (departed_to_free || occ == 0)
                && rect_guard_blocked(
                    if stay_on_flat { fp_opt } else { None },
                    ctx.esdf,
                    ctx,
                    [x, y, z],
                    rx_loc,
                    ry_loc,
                    cy,
                    sy,
                    pitch_sin,
                    step_esdf,
                );
            if departed_to_free && rect_blocked {
                return RolloutEval::infeasible();
            }

            let clr = (step_esdf - ctx.cyl_rad).max(0.0);
            if clr < min_clr {
                min_clr = clr;
            }
            // Start-margin soft departure (Nav2 CostCritic style): hard-reject only no-go
            // or deeper physical intrusion below `departure_floor`, never 1 cm voxel ripples.
            if occ != 0 || rect_blocked {
                if ctx.grid.grid.no_go_pose([x, y, z], yaw, 0.0) || step_esdf < ctx.departure_floor {
                    return RolloutEval::infeasible();
                }
                cost += 14.0 * (ctx.cyl_rad + 0.08 - step_esdf).max(0.0);
            } else {
                departed_to_free = true;
            }

            hint = next_hint;
            last_s = s_cur;
            last_signed_cross = signed_cross;
            last_clr = clr;
            let (tc, ts) = goal_tangent(s_cur, ctx.end_goal_s_thr, x, y, ctx.goal_xyz, raw_tc, raw_ts);
            last_tc = tc;
            last_ts = ts;
            lat_sum += signed_cross;

            // Timed 3D dynamic predictions (compiled out when HAS_PREDS = false).
            if HAS_PREDS {
                let (fx, fy, rx, ry) = (x + ox, y + oy, x - ox, y - oy);
                let z_half = ctx.cyl_off * pitch_sin;
                let (z_front, z_rear) = (z + z_half, z - z_half);
                let mz = 0.5 * (prev_pos[2] + z);
                let (mz_front, mz_rear) = (mz + z_half, mz - z_half);
                let cyl_z_min = z_front.min(z_rear).min(mz_front).min(mz_rear);
                let cyl_z_max = z_front.max(z_rear).max(mz_front).max(mz_rear);
                let (mx, my) = (0.5 * (prev_pos[0] + x), 0.5 * (prev_pos[1] + y));
                let (mox, moy) = (ctx.cyl_off * mc, ctx.cyl_off * ms);
                let (mfx, mfy, mrx, mry) = (mx + mox, my + moy, mx - mox, my - moy);
                for pred in cached_preds {
                    if cyl_z_max < pred.min_z || cyl_z_min > pred.max_z {
                        continue;
                    }
                    let [px, py] = pred.end_xy[t];
                    if (x - px) * (x - px) + (y - py) * (y - py) >= pred.broad_cull_sq {
                        continue;
                    }
                    let f_end_z = z_front >= pred.min_z && z_front <= pred.max_z;
                    let r_end_z = z_rear >= pred.min_z && z_rear <= pred.max_z;
                    let f_mid_z = mz_front >= pred.min_z && mz_front <= pred.max_z;
                    let r_mid_z = mz_rear >= pred.min_z && mz_rear <= pred.max_z;
                    if !(f_end_z || r_end_z || f_mid_z || r_mid_z) {
                        continue;
                    }
                    let Some(delta) = eval_cached_pred(
                        pred, t, x, y, fx, fy, rx, ry, mfx, mfy, mrx, mry,
                        f_end_z, r_end_z, f_mid_z, r_mid_z, ctx.soft_dyn,
                        ctx.cyl_off, &brake_pos, &brake_cs, init_cyl, &mut max_relaxed_pen,
                    ) else {
                        return RolloutEval::infeasible();
                    };
                    cost += delta;
                }
            }

            let cos_yaw_diff = (cy * tc + sy * ts).clamp(-1.0, 1.0);
            let step_on_slope = ctx.on_slope || eff_slope.abs() >= 0.20;
            stage_cost::<HAS_PREDS>(ctx, t, u, prev_u, clr, cross_sq, signed_cross, cos_yaw_diff, step_on_slope, &mut cost);

            let speed = speed_sq.sqrt();
            let tilted_terrain =
                step_on_slope || ctx.start_roll_abs >= 0.18 || ctx.start_pitch_sin.abs() >= 0.14;
            if step_unobs {
                in_prefix = false;
                let (mut dist_c, spd_c) =
                    unobs_step_parts(step_xy, speed, tilted_terrain, ctx.bypass_active);
                if supported_prefix >= 3 && gap_dist_m == 0.0 && cross_sq <= 0.16 {
                    dist_c = dist_c.min(1.5 * step_xy);
                }
                cost += dist_c;
                if tilted_terrain {
                    cost += spd_c;
                } else {
                    unobs_spd_pen += spd_c;
                }
            } else if let Some(sp) = step_sp {
                if in_prefix {
                    supported_prefix = supported_prefix.saturating_add(1);
                }
                if t >= 3 {
                    supported_ahead = supported_ahead.saturating_add(1);
                }
                let stair_ahead =
                    !self.ref_is_flat && (eff_slope.abs() >= 0.14 || ref_stair_ahead);
                if !(tilted_terrain || stair_ahead) {
                    if ctx.grid.has_step_deviation_sc(
                        [x, y],
                        cy,
                        sy,
                        sp,
                        z_ref_step,
                    ) {
                        cost += soft_step_cost(step_xy, speed, false);
                    }
                } else if (sp.base_z - z_ref_step).abs() >= 0.12
                    || (sp.roll.abs() >= 0.18 && (sp.roll.abs() - ctx.start_roll_abs).abs() >= 0.12)
                {
                    cost += soft_step_cost(step_xy, speed, true);
                }
            }
            if cost > cost_bound {
                return RolloutEval::infeasible();
            }
            prev_u = u;
        }

        // Only apply flat-floor blind-entry speed throttling when the horizon does NOT re-ground
        // onto confirmed observed floor ahead (preserves full cruise through Mid-360 blind cones
        // and sparse floor rings while keeping 0.24 m/s caution into real unobserved voids).
        let confirmed_near_floor =
            has_full_body && !ctx.on_slope && ctx.start_supported && gap_dist_m == 0.0 && supported_prefix >= 3;
        let regrounded_floor = has_full_body
            && !ctx.on_slope
            && gap_dist_m == 0.0
            && ((supported_ahead >= 4 && (last_supported || supported_ahead >= 6))
                || (ctx.bypass_active && supported_ahead >= 1));
        if unobs_spd_pen > 0.0 && !(regrounded_floor || confirmed_near_floor) {
            cost += unobs_spd_pen;
        }

        if ctx.soft_dyn && max_relaxed_pen > 0.0 {
            cost += 1400.0 * max_relaxed_pen * max_relaxed_pen;
        }
        // Penalize staying inside a blind cone when starting unobserved so `[0, 0, 0]` never gets
        // a free discount over stepping out, without creating a discontinuous barrier when
        // creeping from observed ground onto an unobserved sparse landing.
        if has_full_body && !ctx.start_supported && !last_supported && !ctx.on_slope {
            cost += 2.0;
        }

        // Only hard-block an unrecovered Blocked-cliff gap or pinned start-margin trajectory.
        let terminal_gap_blocked =
            gap_dist_m > 0.0 && !(gap_start_t >= 14 && gap_dist_m <= 0.16);
        if terminal_gap_blocked || (ctx.in_start_margin && !departed_to_free) {
            return RolloutEval::infeasible();
        }
        let escaped_margin = ctx.in_start_margin && departed_to_free;

        let s_remaining = (ctx.target_s - last_s).max(0.0);
        let d_target = (ctx.target_pt[0] - x).hypot(ctx.target_pt[1] - y);
        let d_goal_end = ((ctx.goal_xyz[0] - x).powi(2)
            + (ctx.goal_xyz[1] - y).powi(2)
            + (ctx.goal_xyz[2] - z).powi(2))
        .sqrt();
        if ctx.reverse_yield {
            let back_m = if self.ref_len > 0 {
                let r0 = self.ref_local[0];
                -((x - ctx.start_pos[0]) * r0.tan_cos + (y - ctx.start_pos[1]) * r0.tan_sin)
            } else {
                0.0
            };
            let mut lane_pen = 0.0_f64;
            for pred in cached_preds {
                if !pred.has_tube {
                    continue;
                }
                let (rx_p, ry_p) = (x - pred.curr_xy[0], y - pred.curr_xy[1]);
                if (rx_p * pred.rdx + ry_p * pred.rdy) * pred.inv_rlen_sq > -0.15 {
                    let d_lane = (rx_p * pred.rdy - ry_p * pred.rdx).abs() * pred.inv_rlen;
                    let shortfall = (0.95 - d_lane).max(0.0);
                    lane_pen += 6.5 * shortfall * shortfall;
                }
            }
            let retreat_term = if !ctx.on_slope
                && lane_pen < 0.25
                && last_signed_cross.abs() >= 0.40
                && last_clr >= 0.04
            {
                2.0 * back_m.clamp(0.0, 0.35)
            } else {
                8.0 * back_m.clamp(0.0, 1.2)
            };
            let avg_abs_cross = (lat_sum / (HORIZON_STEPS as f64)).abs();
            // Taper shoulder pullout smoothly to zero near walls so actuator slew never grazes walls.
            let wall_ok = ((min_clr - 0.04) * (1.0 / 0.06)).clamp(0.0, 1.0);
            let bay_pullout = if !ctx.on_slope && wall_ok > 0.0 {
                wall_ok
                    * (10.0 * (last_signed_cross.abs() - 0.10).clamp(0.0, 0.70)
                        + 5.0 * (avg_abs_cross - 0.04).clamp(0.0, 0.50))
            } else {
                0.0
            };
            let clr_bonus = if ctx.on_slope { 3.0 * min_clr.min(0.40) } else { 4.0 * min_clr.min(0.25) };
            cost += lane_pen - retreat_term - bay_pullout - clr_bonus;
        } else {
            let target_w = if ctx.bypass_active { 12.0 } else if HAS_PREDS { 6.5 } else { 5.5 };
            cost += 10.0 * s_remaining + target_w * d_target;
            if d_goal_end < 1.2 {
                cost += 5.0 * d_goal_end;
            }
            if !ctx.turn_blocked && last_s < ctx.start_s - 0.05 {
                cost += 12.0 * (ctx.start_s - last_s);
            }
        }
        let (ty_sin, ty_cos) = if ctx.align_terminal_yaw && d_goal_end <= 0.5 * ctx.acc_rad {
            ctx.goal_yaw_sc.unwrap_or((last_ts, last_tc))
        } else {
            (last_ts, last_tc)
        };
        cost += 1.6 * (1.0 - (ty_cos * cy + ty_sin * sy).clamp(-1.0, 1.0));
        if escaped_margin {
            cost -= 2.0;
        }
        let lateral_bias = lat_sum / (HORIZON_STEPS as f64);
        RolloutEval {
            feasible: true,
            cost,
            end_s: last_s,
            end_cross: last_signed_cross,
            min_clearance_m: if min_clr.is_finite() { min_clr } else { 0.0 },
            lateral_bias,
            escaped_margin,
        }
    }

    pub(super) fn trace_local_path(
        &self,
        u_star: &[[f64; 3]; HORIZON_STEPS],
        ctx: &RolloutCtx<'_>,
    ) -> Vec<[f64; 3]> {
        let mut out = Vec::with_capacity(HORIZON_STEPS + 1);
        let (mut x, mut y, mut z) = (ctx.start_pos[0], ctx.start_pos[1], ctx.start_pos[2]);
        let (mut cy, mut sy) = (ctx.start_cy, ctx.start_sy);
        let mut hint = 0usize;
        let g = ctx.grid;
        let body_profile = g.grid.body_profile();
        let use_support = g.has_surface_layers() && body_profile.is_some();
        let bridge_m = body_profile.map_or(0.35, |bp| bp.wheelbase_half_m.clamp(0.25, 0.42));
        let mut unobs_dist = 0.0_f64;
        let mut unobs_dz = 0.0_f64;
        let mut cur_pitch_sin = 0.0_f64;
        let mut cur_pitch_cos = 1.0_f64;
        if use_support {
            if let SupportQueryFast::Supported(sf) =
                g.query_4wheel_support_fast([x, y], cy, sy, z, 0.0)
            {
                if sf.pose.wheels_observed >= 3 {
                    cur_pitch_sin = sf.pitch_sin;
                    cur_pitch_cos = sf.pitch_cos;
                }
            }
        }
        let mut exec_u = ctx.init_exec_u;
        out.push(ctx.start_pos);
        for (t, &u) in u_star.iter().enumerate() {
            let act_vx = if self.pred_cache_len > 0 && t == 0 && ctx.delay_frac > 0.0 && ctx.inflight_u[0] > u[0] + 0.10 {
                ctx.delay_frac * ctx.inflight_u[0] + (1.0 - ctx.delay_frac) * u[0]
            } else {
                u[0]
            };
            let target_u = [act_vx, u[1] * ctx.vy_gain, u[2]];
            for ax in 0..3 {
                exec_u[ax] += ctx.lag_alpha * (target_u[ax] - exec_u[ax]);
            }
            let (prev_x, prev_y) = (x, y);
            step_se2(
                &mut x,
                &mut y,
                &mut cy,
                &mut sy,
                exec_u[0],
                exec_u[1] + ctx.lat_slip_vy,
                exec_u[2],
            );
            let step_d = (x - prev_x).hypot(y - prev_y);
            if use_support {
                match g.query_4wheel_support_fast([x, y], cy, sy, z, cur_pitch_sin) {
                    SupportQueryFast::Supported(sf) if sf.pose.wheels_observed >= 3 => {
                        unobs_dist = 0.0;
                        unobs_dz = 0.0;
                        z += (sf.pose.base_z - z).clamp(-0.10, 0.10);
                        cur_pitch_sin = sf.pitch_sin;
                        cur_pitch_cos = sf.pitch_cos;
                    }
                    SupportQueryFast::Supported(_) | SupportQueryFast::Unobserved => {
                        if step_d > 1e-4 && unobs_dist < bridge_m {
                            let ds = step_d.min(bridge_m - unobs_dist);
                            let tan_p = cur_pitch_sin / cur_pitch_cos.max(1e-6);
                            let dz = (ds * tan_p).clamp(-0.10, 0.10);
                            let next_unobs_dz = (unobs_dz + dz).clamp(-0.26, 0.26);
                            z += next_unobs_dz - unobs_dz;
                            unobs_dz = next_unobs_dz;
                        }
                        unobs_dist += step_d;
                        if unobs_dist >= bridge_m {
                            cur_pitch_sin = 0.0;
                            cur_pitch_cos = 1.0;
                        }
                    }
                    SupportQueryFast::Blocked => {
                        cur_pitch_sin = 0.0;
                        cur_pitch_cos = 1.0;
                    }
                }
            } else if !self.ref_is_flat {
                let (_, _, _, _, _, z_ref, _, _, next_hint) = self.project_local(x, y, hint);
                hint = next_hint;
                z += (z_ref - z).clamp(-0.10, 0.10);
            }
            out.push([x, y, z]);
        }
        out
    }
}

/// 5-point Savitzky-Golay cubic smoothing filter `[-3, 12, 17, 12, -3] / 35`.
pub(super) fn savitzky_golay_smooth(
    seq: &[[f64; 3]; HORIZON_STEPS],
    last_cmd: LtNavTwist,
    v_lo: f64,
    v_max: f64,
    vy_max: f64,
    w_max: f64,
) -> [[f64; 3]; HORIZON_STEPS] {
    let mut out = [[0.0; 3]; HORIZON_STEPS];
    let prev = [last_cmd.vx, last_cmd.vy, last_cmd.wz];
    let get = |idx: isize| -> [f64; 3] {
        if idx < 0 {
            prev
        } else if idx as usize >= HORIZON_STEPS {
            seq[HORIZON_STEPS - 1]
        } else {
            seq[idx as usize]
        }
    };
    const INV_35: f64 = 1.0 / 35.0;
    for t in 0..HORIZON_STEPS {
        let ti = t as isize;
        let (p2, p1, p0, n1, n2) = (get(ti - 2), get(ti - 1), get(ti), get(ti + 1), get(ti + 2));
        let mut v = [0.0; 3];
        for ax in 0..3 {
            v[ax] = (-3.0 * p2[ax] + 12.0 * p1[ax] + 17.0 * p0[ax] + 12.0 * n1[ax] - 3.0 * n2[ax]) * INV_35;
        }
        out[t] = [
            v[0].clamp(v_lo, v_max),
            v[1].clamp(-vy_max, vy_max),
            v[2].clamp(-w_max, w_max),
        ];
    }
    out
}
