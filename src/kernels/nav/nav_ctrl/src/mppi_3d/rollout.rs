//! 3D twin-cylinder rollout evaluator, dynamic prediction cache, and Savitzky-Golay filter.

use super::*;

const DT: f64 = HORIZON_DT_S;
const PROX_DIST: f64 = 0.28;
// DimOS-aligned soft costs scaled well below MPPI progress gain (s_w + target_w = 14.5..16.0/m):
// strongly prefers observed flat detours around boxes/voids while guaranteeing positive forward
// progress over stationary [0,0,0] on sparse 8 cm outdoor patches, uneven slopes, and full curbs.
const UNOBS_SAFE_V: f64 = 0.45;
// Strictly below MPPI progress gain (14.5..16.0/m) so stationary [0,0,0] never beats advancing
// across sparse outdoor patches, yet above lateral detour cost (~4.0) so observed flat ground wins.
const UNSEEN_EXTRA_COST_PER_M: f64 = 8.5;
const UNSEEN_STAIR_COST_PER_M: f64 = 2.0;
const STEP_EXTRA_COST_PER_M: f64 = 4.0;
const STEP_STAIR_COST_PER_M: f64 = 2.0;
const STEP_SAFE_V: f64 = 0.38;

#[inline(always)]
fn apply_disturbance(ctx: &RolloutCtx<'_>, mut tgt: [f64; 3]) -> [f64; 3] {
    if ctx.act_gain_vx < 0.999 || ctx.act_gain_wz < 0.999 || ctx.act_bias_vy.abs() > 1e-4 {
        let slip_scale = (tgt[0].abs() / ctx.act_bias_vref.max(0.15)).clamp(0.0, 1.25);
        tgt[0] *= ctx.act_gain_vx;
        tgt[1] += ctx.act_bias_vy * slip_scale;
        tgt[2] *= ctx.act_gain_wz;
    }
    tgt
}

#[inline(always)]
fn unobs_step_cost(step_xy: f64, speed: f64, on_slope: bool, ref_blocked_ahead: bool) -> f64 {
    let per_m = if on_slope {
        UNSEEN_STAIR_COST_PER_M
    } else if ref_blocked_ahead {
        5.5
    } else {
        UNSEEN_EXTRA_COST_PER_M
    };
    let mut c = per_m * step_xy;
    let safe_v = if on_slope { 0.45 } else { UNOBS_SAFE_V };
    if speed > safe_v {
        let excess = speed - safe_v;
        // Zero penalty at v <= UNOBS_SAFE_V (0.45 m/s) so sparse outdoor patches cruise cleanly,
        // while strongly curbing blind >0.55 m/s sprints so observed flat detours win.
        c += (if on_slope { 15.0 } else { 55.0 }) * excess * excess * DT;
    }
    c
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
        c += (if on_slope { 15.0 } else { 45.0 }) * excess * excess * DT;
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

/// Shared 3D full-body support + obstacle step verifier used identically by SIMD and scalar paths.
/// Returns `(occ, mid_blocked, step_sp, step_unobs)`.
#[inline]
#[allow(clippy::too_many_arguments)]
fn eval_full_body_step<const EXACT_OCC: bool>(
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
    step_esdf: f64,
    speed_sq: f64,
    abs_wz: f64,
    has_3d_ref: bool,
    check_occ: bool,
    departed_to_free: bool,
    last_supported: &mut bool,
    gap_dist_m: &mut f64,
    total_gap_dist_m: &mut f64,
    gap_steps: &mut u8,
    gap_start_t: &mut u8,
) -> (i32, bool, Option<SupportPose3d>, bool) {
    let sp_in = (*pitch_sin).clamp(-0.78, 0.78);
    let res = ctx.grid.grid.resolution().max(0.01);
    let body_hw = ctx.grid.grid.body_profile().map_or(ctx.cyl_rad, |bp| {
        bp.upper_half_width_m.max(bp.lower_half_width_m)
    });
    let bridge_esdf_min = body_hw + 0.04;
    let max_gap_m = (3.5 * res).max(0.28);
    let max_total_gap_m = if ctx.on_slope { 0.55 } else { 0.48 };
    let mid_step_moved = step_xy > 0.75 * res || abs_wz * DT > 0.08;
    match ctx.grid.query_4wheel_support_fast([x, y], cy, sy, *z, sp_in) {
        SupportQueryFast::Supported(sf) => {
            let sp = sf.pose;
            *gap_dist_m = 0.0;
            *gap_steps = 0;
            *gap_start_t = u8::MAX;
            *last_supported = true;
            // Re-check 3D OBB whenever support Z shifts slices or chassis tilts into adjacent Z bands,
            // except when open-space 3D ESDF certifies exact clearance at the tilted pose.
            let tilted = (sp.base_z - *z).abs() > 0.04
                || sp.pitch.abs() > 0.15
                || sp.roll.abs() > 0.15;
            let tilt_esdf_safe = tilted
                && !EXACT_OCC
                && ctx.esdf_valid
                && {
                    let tilt_esdf_pad = ctx.esdf_safe_shell + (sp.base_z - *z).abs() + 0.12;
                    step_esdf > tilt_esdf_pad
                        && ctx.esdf.inside_safe_xy([x, y, sp.base_z], ctx.cyl_off + tilt_esdf_pad)
                        && ctx.esdf.contains_z(sp.base_z)
                        && (ctx.esdf.twin_cylinder_distance_pitched(
                            [x, y, sp.base_z],
                            cy,
                            sy,
                            ctx.cyl_off,
                            ctx.cyl_off * sf.pitch_sin,
                        ) as f64)
                            > tilt_esdf_pad
                };
            let must_check = check_occ || (tilted && !tilt_esdf_safe);
            let o = if must_check {
                ctx.grid.full_body_occupancy_3d_sc(
                    [x, y, sp.base_z],
                    cy,
                    sy,
                    sf.pitch_sin,
                    sf.pitch_cos,
                    sf.roll_sin,
                    sf.roll_cos,
                )
            } else {
                0
            };
            if o < 0 && t >= 4 && ctx.esdf_valid && step_esdf > ctx.cyl_rad + 0.50 {
                *last_supported = false;
                return (0, false, None, true);
            }
            if o != 0 {
                return (o, false, Some(sp), false);
            }
            *z = sp.base_z;
            *pitch_sin = sf.pitch_sin;
            let mid_blk = must_check
                && departed_to_free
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
                        Some((mo, _, _, _)) => mo != 0,
                        None => !(ctx.esdf_valid && step_esdf > bridge_esdf_min && {
                            let sp_m = (*pitch_sin).clamp(-0.78, 0.78);
                            let cp_m = (1.0 - sp_m * sp_m).max(0.0).sqrt();
                            ctx.grid.full_body_occupancy_3d_sc(mid, mc, ms, sp_m, cp_m, 0.0, 1.0)
                                == 0
                        }),
                    }
                };
            (0, mid_blk, Some(sp), false)
        }
        SupportQueryFast::Unobserved => {
            if *gap_dist_m > 0.0 {
                let step_d = step_xy.max(1e-4);
                if *gap_dist_m + step_d > max_gap_m
                    || *total_gap_dist_m + step_d > max_total_gap_m
                    || *gap_steps >= 8
                    || !(ctx.esdf_valid && step_esdf > bridge_esdf_min)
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
            if o < 0 && t >= 4 && ctx.esdf_valid && step_esdf > ctx.cyl_rad + 0.50 {
                *z = z_unobs;
                return (0, false, None, true);
            }
            if o != 0 {
                return (o, false, None, true);
            }
            *z = z_unobs;
            let mid_blk = check_occ
                && departed_to_free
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
                        Some((mo, _, _, _)) => mo != 0,
                        None => !(ctx.esdf_valid && step_esdf > bridge_esdf_min && {
                            let sp_m = (*pitch_sin).clamp(-0.78, 0.78);
                            let cp_m = (1.0 - sp_m * sp_m).max(0.0).sqrt();
                            ctx.grid.full_body_occupancy_3d_sc(mid, mc, ms, sp_m, cp_m, 0.0, 1.0)
                                == 0
                        }),
                    }
                };
            (0, mid_blk, None, true)
        }
        SupportQueryFast::Blocked => {
            let cp_in = (1.0 - sp_in * sp_in).max(0.0).sqrt();
            let o_fb = ctx.grid.full_body_occupancy_3d_sc([x, y, *z], cy, sy, sp_in, cp_in, 0.0, 1.0);
            if o_fb < 0
                && t >= 4
                && *gap_dist_m == 0.0
                && ctx.esdf_valid
                && step_esdf > ctx.cyl_rad + 0.50
            {
                *last_supported = false;
                return (0, false, None, true);
            }
            // Bridge isolated sparse-PCD / noisy-ground gaps by physical distance (<= max_gap_m)
            // when exact 3D body is clear; rollout still rejects near-field unrecovered gaps.
            let step_d = step_xy.max(1e-4);
            if o_fb == 0
                && *gap_dist_m + step_d <= max_gap_m
                && *total_gap_dist_m + step_d <= max_total_gap_m
                && *gap_steps < 8
                && ctx.esdf_valid
                && step_esdf > bridge_esdf_min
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

/// Running best-rollout tracker shared across all MPPI evaluation stages.
#[derive(Clone, Copy)]
pub(super) struct EvalBest {
    pub(super) min_cost: f64,
    pub(super) best_k: Option<usize>,
    pub(super) feasible_count: usize,
    pub(super) best_eval: RolloutEval,
}

impl EvalBest {
    #[inline(always)]
    pub(super) fn new(start_s: f64, end_goal_dist: f64) -> Self {
        Self {
            min_cost: INFEASIBLE_COST,
            best_k: None,
            feasible_count: 0,
            best_eval: RolloutEval {
                end_goal_dist,
                ..RolloutEval::infeasible(start_s)
            },
        }
    }

    #[inline(always)]
    pub(super) fn reset(&mut self) {
        self.min_cost = INFEASIBLE_COST;
        self.best_k = None;
        self.feasible_count = 0;
    }

    #[inline(always)]
    pub(super) fn cutoff(&self, prune_margin: f64) -> f64 {
        if self.min_cost < INFEASIBLE_COST * 0.5 {
            self.min_cost + prune_margin
        } else {
            INFEASIBLE_COST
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
    pub(super) fn infeasible(end_s: f64) -> Self {
        Self {
            feasible: false,
            cost: INFEASIBLE_COST,
            unobs_cost: 0.0,
            pruned_by_cost: false,
            end_s,
            end_goal_dist: 0.0,
            min_clearance_m: 0.0,
            lateral_bias: 0.0,
            escaped_margin: false,
        }
    }

    #[inline(always)]
    pub(super) fn pruned(end_s: f64) -> Self {
        Self {
            pruned_by_cost: true,
            ..Self::infeasible(end_s)
        }
    }
}

#[inline(always)]
fn prox_speed_cap(v_max: f64, clr: f64) -> f64 {
    let v_floor = (0.30 * v_max).max(0.24).min(v_max);
    v_floor + (v_max - v_floor) * (clr * (1.0 / 0.28)).clamp(0.0, 1.0)
}

#[inline(always)]
fn push_top3(top: &mut [f64; 3], v: f64) {
    if v > top[2] {
        if v > top[0] {
            top[2] = top[1];
            top[1] = top[0];
            top[0] = v;
        } else if v > top[1] {
            top[2] = top[1];
            top[1] = v;
        } else {
            top[2] = v;
        }
    }
}

/// Exact midpoint SE(2) kinematics step over `HORIZON_DT_S` using 5th-order Taylor sin/cos.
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
fn rect_perimeter_3d(
    pos: [f64; 3],
    cy: f64,
    sy: f64,
    pitch_sin: f64,
    hl: f64,
    hw: f64,
) -> [[f64; 3]; 20] {
    let (lx, ly) = (hl * cy, hl * sy);
    let (wx, wy) = (-hw * sy, hw * cy);
    let dz = hl * pitch_sin;
    let z0 = pos[2];
    let (zf, zr) = (z0 + dz, z0 - dz);
    let (zhf, zhr) = (z0 + 0.5 * dz, z0 - 0.5 * dz);
    let (z3f, z3r) = (z0 + 0.75 * dz, z0 - 0.75 * dz);
    [
        [pos[0] + lx + wx, pos[1] + ly + wy, zf],
        [pos[0] + lx - wx, pos[1] + ly - wy, zf],
        [pos[0] - lx + wx, pos[1] - ly + wy, zr],
        [pos[0] - lx - wx, pos[1] - ly - wy, zr],
        [pos[0] + 0.75 * lx + wx, pos[1] + 0.75 * ly + wy, z3f],
        [pos[0] + 0.75 * lx - wx, pos[1] + 0.75 * ly - wy, z3f],
        [pos[0] - 0.75 * lx + wx, pos[1] - 0.75 * ly + wy, z3r],
        [pos[0] - 0.75 * lx - wx, pos[1] - 0.75 * ly - wy, z3r],
        [pos[0] + 0.5 * lx + wx, pos[1] + 0.5 * ly + wy, zhf],
        [pos[0] + 0.5 * lx - wx, pos[1] + 0.5 * ly - wy, zhf],
        [pos[0] - 0.5 * lx + wx, pos[1] - 0.5 * ly + wy, zhr],
        [pos[0] - 0.5 * lx - wx, pos[1] - 0.5 * ly - wy, zhr],
        [pos[0] + wx, pos[1] + wy, z0],
        [pos[0] - wx, pos[1] - wy, z0],
        [pos[0] + lx + 0.5 * wx, pos[1] + ly + 0.5 * wy, zf],
        [pos[0] + lx - 0.5 * wx, pos[1] + ly - 0.5 * wy, zf],
        [pos[0] - lx + 0.5 * wx, pos[1] - ly + 0.5 * wy, zr],
        [pos[0] - lx - 0.5 * wx, pos[1] - ly - 0.5 * wy, zr],
        [pos[0] + lx, pos[1] + ly, zf],
        [pos[0] - lx, pos[1] - ly, zr],
    ]
}

#[inline(always)]
fn any_lt4(d: [f32; 4], min_d: f32) -> bool {
    d[0] < min_d || d[1] < min_d || d[2] < min_d || d[3] < min_d
}

#[inline(always)]
fn min4(d: [f32; 4]) -> f32 {
    d[0].min(d[1]).min(d[2]).min(d[3])
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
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
        let (hlx, hly) = (0.5 * lx, 0.5 * ly);
        let (q3x, q3y) = (0.75 * lx, 0.75 * ly);
        let (hwx, hwy) = (0.5 * wx, 0.5 * wy);
        // 20 perimeter samples across all 4 corners and all 4 edges (<= 6.4 mm max sagitta).
        let batches = [
            ([lx + wx, lx - wx, -lx + wx, -lx - wx], [ly + wy, ly - wy, -ly + wy, -ly - wy]),
            ([q3x + wx, q3x - wx, -q3x + wx, -q3x - wx], [q3y + wy, q3y - wy, -q3y + wy, -q3y - wy]),
            ([hlx + wx, hlx - wx, -hlx + wx, -hlx - wx], [hly + wy, hly - wy, -hly + wy, -hly - wy]),
            ([wx, -wx, lx + hwx, lx - hwx], [wy, -wy, ly + hwy, ly - hwy]),
            ([-lx + hwx, -lx - hwx, lx, -lx], [-ly + hwy, -ly - hwy, ly, -ly]),
        ];
        batches
            .into_iter()
            .fold(f32::INFINITY, |m, (xs, ys)| m.min(min4(fp.distance_local_4(xs, ys))))
    } else {
        rect_perimeter_3d(pos, cy, sy, pitch_sin, hl, hw)
            .into_iter()
            .fold(f32::INFINITY, |m, p| m.min(esdf.distance_m(p)))
    }
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
pub(super) fn rect_corners_blocked_flat(
    fp: EsdfFlatPlane<'_>,
    rx: f32,
    ry: f32,
    cy: f64,
    sy: f64,
    hl: f64,
    hw: f64,
    min_d: f32,
    step_esdf: f32,
) -> bool {
    let (lx, ly) = ((hl * cy) as f32, (hl * sy) as f32);
    let (wx, wy) = ((-hw * sy) as f32, (hw * cy) as f32);
    // Batch 1: 4 exact corners (most frequent hit -> early exit).
    if any_lt4(
        fp.distance_local_4(
            [rx + lx + wx, rx + lx - wx, rx - lx + wx, rx - lx - wx],
            [ry + ly + wy, ry + ly - wy, ry - ly + wy, ry - ly - wy],
        ),
        min_d,
    ) {
        return true;
    }
    // Triangle-inequality inner shell for edge samples (strictly closer than corners).
    let edge_shell = min_d + (0.75 * hl).hypot(hw).max(hl.hypot(0.5 * hw)) as f32 + 0.08;
    if step_esdf > edge_shell {
        return false;
    }
    let (q3x, q3y) = (0.75 * lx, 0.75 * ly);
    let (hlx, hly) = (0.5 * lx, 0.5 * ly);
    let (hwx, hwy) = (0.5 * wx, 0.5 * wy);
    // Remaining 16 edge samples in 4-wide SIMD batches (exact 20-point parity with 3D scalar path).
    let edge_batches = [
        ([rx + q3x + wx, rx + q3x - wx, rx - q3x + wx, rx - q3x - wx],
         [ry + q3y + wy, ry + q3y - wy, ry - q3y + wy, ry - q3y - wy]),
        ([rx + hlx + wx, rx + hlx - wx, rx - hlx + wx, rx - hlx - wx],
         [ry + hly + wy, ry + hly - wy, ry - hly + wy, ry - hly - wy]),
        ([rx + lx + hwx, rx + lx - hwx, rx - lx + hwx, rx - lx - hwx],
         [ry + ly + hwy, ry + ly - hwy, ry - ly + hwy, ry - ly - hwy]),
        ([rx + wx, rx - wx, rx + lx, rx - lx],
         [ry + wy, ry - wy, ry + ly, ry - ly]),
    ];
    edge_batches
        .into_iter()
        .any(|(xs, ys)| any_lt4(fp.distance_local_4(xs, ys), min_d))
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
pub(super) fn rect_corners_blocked_3d(
    esdf: &LocalEsdf3d,
    pos: [f64; 3],
    cy: f64,
    sy: f64,
    pitch_sin: f64,
    hl: f64,
    hw: f64,
    min_d: f32,
) -> bool {
    rect_perimeter_3d(pos, cy, sy, pitch_sin, hl, hw)
        .into_iter()
        .any(|p| esdf.distance_m(p) < min_d)
}

/// Oriented-rectangle perimeter + half-step midpoint check shared across SIMD and scalar rollouts.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn rect_guard_blocked(
    fp_opt: Option<EsdfFlatPlane<'_>>,
    esdf: &LocalEsdf3d,
    ctx: &RolloutCtx<'_>,
    t: usize,
    pos: [f64; 3],
    prev_pos: [f64; 3],
    rx_loc: f32,
    ry_loc: f32,
    cy: f64,
    sy: f64,
    mc: f64,
    ms: f64,
    pitch_sin: f64,
    step_esdf: f64,
    speed_sq: f64,
    abs_wz: f64,
) -> bool {
    let Some((rcx, rcy, rmin, rshell)) = ctx.rect_corner_guard else {
        return false;
    };
    if !ctx.esdf_valid || step_esdf > rshell {
        return false;
    }
    // Speed-scaled dynamic corner-whip pad: zero bloat while threading tight doorways
    // (`v_corner <= 0.65 m/s`), up to +25 mm standoff when whipping corners around isolated pillars.
    let v_corner = speed_sq.sqrt() + abs_wz * 0.30;
    let rmin_f = (rmin + (0.028 * (v_corner - 0.65).max(0.0)).min(0.025)) as f32;
    let blocked_now = if let Some(fp) = fp_opt {
        rect_corners_blocked_flat(fp, rx_loc, ry_loc, cy, sy, rcx, rcy, rmin_f, step_esdf as f32)
    } else {
        rect_corners_blocked_3d(esdf, pos, cy, sy, pitch_sin, rcx, rcy, rmin_f)
    };
    if blocked_now {
        return true;
    }
    if t < 10 && (speed_sq > 0.09 || abs_wz > 0.22) {
        if let Some(fp) = fp_opt {
            let mrx = (0.5 * (prev_pos[0] + pos[0]) - ctx.start_pos[0]) as f32;
            let mry = (0.5 * (prev_pos[1] + pos[1]) - ctx.start_pos[1]) as f32;
            return rect_corners_blocked_flat(fp, mrx, mry, mc, ms, rcx, rcy, rmin_f, 0.0);
        }
        let mid_pos = [
            0.5 * (prev_pos[0] + pos[0]),
            0.5 * (prev_pos[1] + pos[1]),
            0.5 * (prev_pos[2] + pos[2]),
        ];
        return rect_corners_blocked_3d(esdf, mid_pos, mc, ms, pitch_sin, rcx, rcy, rmin_f);
    }
    false
}

/// Precomputed branchless actuator deadband-ramp model.
#[derive(Clone, Copy)]
struct ActuatorFast {
    vx_lo: f64,
    vx_inv: f64,
    vy_lo: f64,
    vy_inv: f64,
    wz_lo: f64,
    wz_inv: f64,
    vy_gain: f64,
}

impl ActuatorFast {
    #[inline(always)]
    fn from_model(m: ActuatorModel) -> Self {
        let ramp = |db: f64| -> (f64, f64) {
            if !db.is_finite() || db <= 1e-9 {
                (-1.0, 1.0)
            } else {
                let lo = 0.92 * db;
                (lo, 1.0 / (1.16 * db - lo))
            }
        };
        let (vx_lo, vx_inv) = ramp(m.vx_deadband);
        let (vy_lo, vy_inv) = ramp(m.vy_deadband);
        let (wz_lo, wz_inv) = ramp(m.wz_deadband);
        let vy_gain = if m.vy_gain.is_finite() { m.vy_gain.max(0.0) } else { 0.0 };
        Self { vx_lo, vx_inv, vy_lo, vy_inv, wz_lo, wz_inv, vy_gain }
    }

    #[inline(always)]
    fn effective_twist(&self, cmd: [f64; 3]) -> [f64; 3] {
        let ux = ((cmd[0].abs() - self.vx_lo) * self.vx_inv).clamp(0.0, 1.0);
        let vx_g = ux * ux * (3.0 - 2.0 * ux);
        let uy = ((cmd[1].abs() - self.vy_lo) * self.vy_inv).clamp(0.0, 1.0);
        let vy_g = uy * uy * (3.0 - 2.0 * uy);
        let uw = ((cmd[2].abs() - self.wz_lo) * self.wz_inv).clamp(0.0, 1.0);
        let wz_g = uw * uw * (3.0 - 2.0 * uw);
        let eff_wz_g = wz_g + vx_g.max(vy_g) * (1.0 - wz_g);
        [cmd[0] * vx_g, cmd[1] * vy_g * self.vy_gain, cmd[2] * eff_wz_g]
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

/// Evaluate one cached dynamic prediction against twin-cylinder midpoint + endpoint poses.
/// Returns `None` on hard rejection, or `Some(stage_cost_delta)` otherwise.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
pub(super) fn eval_cached_pred<const RELAXED_DYN: bool>(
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
    cyl_off: f64,
    brake_pos: &[[f64; 2]; 2],
    brake_cs: &[[f64; 2]; 2],
    max_relaxed_pen: &mut f64,
) -> Option<f64> {
    let [px, py] = pred.end_xy[t];
    let [px_m, py_m] = pred.mid_xy[t];
    let d_mid_sq = cyl_min_sq(mfx, mfy, mrx, mry, px_m, py_m, f_mid_z, r_mid_z);
    let d_end_sq = cyl_min_sq(fx, fy, rx, ry, px, py, f_end_z, r_end_z);
    let d_dyn_sq = d_mid_sq.min(d_end_sq);
    let mut delta = 0.0;

    if d_dyn_sq <= pred.hard_r_sq {
        if !RELAXED_DYN && t < 11 {
            return None;
        }
        if RELAXED_DYN && t < 2 {
            if t == 0 {
                let [cx0, cy0] = pred.curr_xy;
                let d_curr_sq = cyl_min_sq(fx, fy, rx, ry, cx0, cy0, f_end_z, r_end_z);
                if d_curr_sq < pred.init_sep_sq - 0.004 {
                    return None;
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
        let d_dyn = d_dyn_sq.sqrt();
        let pen = (pred.hard_r - d_dyn) * (1.0 / 0.25);
        if RELAXED_DYN {
            let time_decay = (1.0 - (t as f64) * 0.05).clamp(0.50, 1.0);
            let base_w = 260.0 + 260.0 * time_decay;
            let near_scale = 1.0 + 0.15 * time_decay;
            *max_relaxed_pen = max_relaxed_pen.max(pen * near_scale);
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
    if t < 4 {
        let [sx0, sy0] = pred.start_xy;
        let d_stop0_sq = cyl_min_sq(fx, fy, rx, ry, sx0, sy0, f_end_z, r_end_z);
        if d_stop0_sq < pred.stop_r_sq {
            let spen = (pred.stop_r - d_stop0_sq.sqrt()) * (1.0 / 0.16);
            delta += 45.0 * spen * spen * DT;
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
    Some(delta)
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn query_esdf_ahead<const FLAT: bool>(
    ctx: &RolloutCtx<'_>,
    x: f64,
    y: f64,
    z: f64,
    rx_loc: f32,
    ry_loc: f32,
    cy: f64,
    sy: f64,
    pitch_sin: f64,
    ahead: f64,
) -> f64 {
    if FLAT {
        ctx.flat_plane
            .unwrap()
            .distance_local(rx_loc + (ahead * cy) as f32, ry_loc + (ahead * sy) as f32) as f64
    } else if let Some(fp) = ctx.flat_plane {
        fp.distance_local(rx_loc + (ahead * cy) as f32, ry_loc + (ahead * sy) as f32) as f64
    } else if let Some(zs) = ctx.flat_z_slice {
        ctx.esdf.distance_flat(x + ahead * cy, y + ahead * sy, zs) as f64
    } else {
        ctx.esdf
            .distance_m([x + ahead * cy, y + ahead * sy, z + ahead * pitch_sin]) as f64
    }
}

/// Shared per-step stage critics (identical arithmetic order across 4-wide SIMD and scalar paths).
#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn stage_cost_common<const FLAT: bool, const HAS_PREDS: bool, const REVERSE_ALLOWED: bool>(
    ctx: &RolloutCtx<'_>,
    t: usize,
    u: [f64; 3],
    prev_u: [f64; 3],
    x: f64,
    y: f64,
    z: f64,
    rx_loc: f32,
    ry_loc: f32,
    cy: f64,
    sy: f64,
    pitch_sin: f64,
    clr: f64,
    speed_sq: f64,
    cross_sq: f64,
    signed_cross: f64,
    cos_yaw_diff: f64,
    step_on_slope: bool,
    aligning: bool,
    detour_side: i8,
    align_turn_dir: i8,
    risk_top: &mut [f64; 3],
    cost: &mut f64,
) {
    let mut c = *cost;
    if clr < ctx.eff_esdf_margin {
        let pen = (ctx.eff_esdf_margin - clr) * ctx.inv_margin;
        c += ctx.esdf_soft_scale * 6.5 * pen * pen * DT;
        if clr < ctx.crit_margin {
            let cpen = (ctx.crit_margin - clr) * ctx.inv_crit;
            let r_crit = cpen * cpen;
            push_top3(risk_top, r_crit);
            c += ctx.esdf_soft_scale * 22.0 * r_crit * DT;
        }
    }
    let prox_w = if HAS_PREDS { 6.5 } else { 12.0 };
    if t < 5 && speed_sq > 0.0225 {
        let speed = speed_sq.sqrt();
        let d_stop = (speed * 0.22 + speed_sq * ctx.inv_two_acc).min(1.15);
        if clr <= d_stop + 0.08 {
            let ahead = ctx.cyl_off + d_stop;
            let d_stop_esdf = query_esdf_ahead::<FLAT>(
                ctx, x, y, z, rx_loc, ry_loc, cy, sy, pitch_sin, ahead,
            );
            let d_stop_clear = d_stop_esdf - ctx.cyl_rad;
            if d_stop_clear < 0.08 && (d_stop_clear <= 0.02 || d_stop_clear < clr - 0.03) {
                let bpen = (0.08 - d_stop_clear) * (1.0 / 0.16);
                c += ctx.esdf_soft_scale * 18.0 * bpen * bpen * DT;
            }
        }
        if clr < PROX_DIST {
            let v_allow = prox_speed_cap(ctx.v_max, clr);
            if speed > v_allow {
                let excess = speed - v_allow;
                c += prox_w * excess * excess * DT;
            }
        }
    } else if clr < PROX_DIST && speed_sq > 0.0 {
        let v_allow = prox_speed_cap(ctx.v_max, clr);
        if speed_sq > v_allow * v_allow {
            let excess = speed_sq.sqrt() - v_allow;
            c += prox_w * excess * excess * DT;
        }
    }

    let rev_yield = REVERSE_ALLOWED && ctx.reverse_yield;
    let eff_cross_w = if rev_yield {
        if HAS_PREDS && !ctx.on_slope { 0.0 } else { 0.35 }
    } else {
        ctx.cross_w
    };
    c += eff_cross_w * cross_sq * DT;

    let yaw_w = if rev_yield && HAS_PREDS {
        0.4
    } else if !FLAT && step_on_slope {
        3.2
    } else {
        2.2
    };
    c += yaw_w * (1.0 - cos_yaw_diff) * DT;
    if !FLAT && step_on_slope && cos_yaw_diff < 0.72 {
        c += 40.0 * (0.72 - cos_yaw_diff).powi(2) * (u[0].abs() + u[1].abs()) * DT;
    }
    if !HAS_PREDS && !ctx.ref_blocked_ahead && cos_yaw_diff < COS_MISALIGN_THR && u[0] > 0.01 {
        let excess = cos_yaw_diff.acos() - 1.02;
        c += 18.0 * excess * u[0] * DT;
    }

    let effort_scale = if rev_yield && HAS_PREDS { 0.15 } else { 1.0 };
    let wz_effort_w = if HAS_PREDS && !ctx.threat_hits_pos && !rev_yield && !aligning && u[0] < 0.08 {
        3.2
    } else {
        0.45
    };
    c += effort_scale * (3.5 * (u[1] * u[1]) + wz_effort_w * (u[2] * u[2])) * DT;
    let dvx = u[0] - prev_u[0];
    let dvy = u[1] - prev_u[1];
    let dwz = u[2] - prev_u[2];
    let step_w = if rev_yield && HAS_PREDS {
        0.40
    } else if HAS_PREDS {
        if t == 0 { 0.85 } else { 0.45 }
    } else if loose_target_weights::<HAS_PREDS>(ctx) || aligning {
        if t == 0 { 1.15 } else { 0.65 }
    } else if t == 0 {
        2.8
    } else {
        0.85
    };
    c += step_w * (1.2 * (dvx * dvx + dvy * dvy) + 1.4 * (dwz * dwz));
    let exiting_backout = t == 0
        && !rev_yield
        && prev_u[0] < -0.05
        && align_turn_dir != 0
        && u[2] * (align_turn_dir as f64) > 0.0;
    if !exiting_backout && prev_u[2].abs() > 0.10 && u[2] * prev_u[2] < -0.01 {
        c += if t == 0 && (!HAS_PREDS || u[0] < 0.10) {
            1.35
        } else {
            0.45
        };
    }
    if prev_u[0].abs() > 0.12 && u[0] * prev_u[0] < -0.02 {
        c += 1.4;
    }

    if detour_side != 0
        && signed_cross.abs() > 0.06
        && signed_cross * (detour_side as f64) < 0.0
    {
        let side_w = if rev_yield && HAS_PREDS {
            14.0
        } else if HAS_PREDS {
            5.5
        } else {
            1.8
        };
        c += side_w * signed_cross.abs() * DT;
    }
    if align_turn_dir != 0 && u[2] * (align_turn_dir as f64) < -0.05 {
        c += 2.8 * u[2].abs() * DT;
    }
    *cost = c;
}

/// Lossless sqrt-free Euclidean branch-and-bound pruning test.
#[inline(always)]
fn pruned_by_bound(
    cost: f64,
    cost_cutoff: f64,
    x: f64,
    y: f64,
    target_pt: [f64; 3],
    rem_dist: f64,
    inv_target_w: f64,
) -> bool {
    let gap = cost_cutoff - cost;
    if gap < 0.0 {
        return true;
    }
    let dx_t = target_pt[0] - x;
    let dy_t = target_pt[1] - y;
    let max_d = rem_dist + gap * inv_target_w;
    dx_t * dx_t + dy_t * dy_t > max_d * max_d
}

#[inline(always)]
fn loose_target_weights<const HAS_PREDS: bool>(ctx: &RolloutCtx<'_>) -> bool {
    ctx.ref_blocked_ahead || (!HAS_PREDS && !ctx.on_slope && ctx.cross_w <= 1.85)
}

/// Shared terminal cost evaluation for normal (non-`reverse_yield`) rollouts.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn terminal_normal_eval<const HAS_PREDS: bool>(
    ctx: &RolloutCtx<'_>,
    stage_cost: f64,
    unobs_cost: f64,
    x: f64,
    y: f64,
    cy: f64,
    sy: f64,
    last_s: f64,
    last_tc: f64,
    last_ts: f64,
    min_clr: f64,
    lat_sum: f64,
    risk_top: [f64; 3],
    escaped_margin: bool,
) -> RolloutEval {
    let loose_target = loose_target_weights::<HAS_PREDS>(ctx);
    let target_w = if loose_target { 3.5 } else { 6.5 };
    let s_w = if loose_target { 11.0 } else { 9.5 };
    let s_remaining = (ctx.target_s - last_s).max(0.0);
    let dtx = ctx.target_pt[0] - x;
    let dty = ctx.target_pt[1] - y;
    let d_target = (dtx * dtx + dty * dty).sqrt();
    let dgx = ctx.goal_xyz[0] - x;
    let dgy = ctx.goal_xyz[1] - y;
    let d_goal_end = (dgx * dgx + dgy * dgy).sqrt();
    let mut c = stage_cost + s_w * s_remaining + target_w * d_target;
    if d_goal_end < 1.2 {
        c += 5.0 * d_goal_end;
    }
    let (ty_sin, ty_cos) = if ctx.align_terminal_yaw && d_goal_end <= 0.5 * ctx.acc_rad {
        ctx.goal_yaw_sc.unwrap_or((last_ts, last_tc))
    } else {
        (last_ts, last_tc)
    };
    let cos_end_err = (ty_cos * cy + ty_sin * sy).clamp(-1.0, 1.0);
    c += 1.6 * (1.0 - cos_end_err);
    if last_s < ctx.start_s - 0.05 {
        c += 15.0 * (ctx.start_s - last_s);
    }
    let cvar_cost = if risk_top[0] > 0.0 {
        let cvar_mean = (risk_top[0] + risk_top[1] + risk_top[2]) * (1.0 / 3.0);
        cvar_mean + ctx.wasserstein_eps * risk_top[0]
    } else {
        0.0
    };
    if ctx.cvar_w > 0.0 && cvar_cost > 0.0 {
        c += ctx.cvar_w * ctx.esdf_soft_scale * cvar_cost;
    }
    if escaped_margin {
        c -= 1.2;
    }
    RolloutEval {
        feasible: true,
        cost: c,
        unobs_cost,
        pruned_by_cost: false,
        end_s: last_s,
        end_goal_dist: d_goal_end,
        min_clearance_m: if min_clr.is_finite() { min_clr } else { 0.0 },
        lateral_bias: lat_sum / (HORIZON_STEPS as f64),
        escaped_margin,
    }
}

impl Mppi3dController {
    #[inline(always)]
    fn record_eval(&mut self, idx: usize, eval: RolloutEval, best: &mut EvalBest) {
        self.feasible[idx] = eval.feasible;
        self.costs[idx] = eval.cost;
        self.lateral_bias[idx] = eval.lateral_bias;
        best.record(idx, eval);
    }

    #[cfg(test)]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn prepare_pred_cache(
        &mut self,
        grid: &ScanGridView<'_>,
        start_pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        cyl_off: f64,
        max_step_disp: f64,
        loc_uncertainty_m: f64,
    ) {
        self.prepare_pred_cache_with_cp(
            grid, start_pos, start_cy, start_sy, cyl_off, max_step_disp, loc_uncertainty_m, 0.0,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn prepare_pred_cache_with_cp(
        &mut self,
        grid: &ScanGridView<'_>,
        start_pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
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
        let fx0 = start_pos[0] + cyl_off * start_cy;
        let fy0 = start_pos[1] + cyl_off * start_sy;
        let rx0 = start_pos[0] - cyl_off * start_cy;
        let ry0 = start_pos[1] - cyl_off * start_sy;
        let n = preds.len().min(MAX_FAST_PREDS);
        self.pred_cache_len = n;
        for (slot, pred) in self.pred_cache[..n].iter_mut().zip(preds.iter()) {
            let pdx = pred.end_x - pred.start_x;
            let pdy = pred.end_y - pred.start_y;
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
            let broad_r = (dyn_buf + 0.5 * max_step_disp + pred_half_step).max(tube_reach) + cyl_off + 1e-3;
            let max_f = (2.02 * inv_h).min(1.35);
            let f4 = ((pred_age + 4.0 * DT) * inv_h).clamp(0.0, max_f);
            let broad_early_r = broad_r.max(stop_r + f4 * plen + cyl_off + 1e-3);
            let f0 = (pred_age * inv_h).clamp(0.0, max_f);
            let px0 = pred.start_x + f0 * pdx;
            let py0 = pred.start_y + f0 * pdy;
            let init_sep_sq = ((fx0 - px0) * (fx0 - px0) + (fy0 - py0) * (fy0 - py0))
                .min((rx0 - px0) * (rx0 - px0) + (ry0 - py0) * (ry0 - py0));
            slot.min_z = pred.min_z;
            slot.max_z = pred.max_z;
            slot.hard_r = hard_r;
            slot.hard_r_sq = hard_r * hard_r;
            slot.dyn_buf = dyn_buf;
            slot.dyn_buf_sq = dyn_buf * dyn_buf;
            // Preserve stale-age outer repulsion slope while capping max soft rate at 30.0 so
            // max outer soft rate (30 + 108 = 138) stays strictly below inside-hard_r (140).
            let dyn_span = (dyn_buf - hard_r).max(0.05);
            let dyn_w = (22.0 * (dyn_span / 0.42) * (dyn_span / 0.42)).min(30.0);
            slot.dyn_soft_scale = dyn_w / (dyn_span * dyn_span);
            let near_span = 0.08 + 0.5 * age_pad + 0.88 * cp_pad;
            slot.near_r = hard_r + near_span;
            slot.inv_near_span = 1.0 / near_span;
            slot.near_weight = (60.0 + 48.0 * (cp_pad * (1.0 / 0.35))).min(108.0);
            slot.stop_r = stop_r;
            slot.stop_r_sq = stop_r * stop_r;
            slot.tube_r = tube_r;
            slot.tube_r_sq = tube_r * tube_r;
            slot.tube_cull_r_sq = if has_tube {
                let tr = tube_r + rlen + 1e-4;
                tr * tr
            } else {
                0.0
            };
            slot.inv_tube_r = 1.0 / tube_r.max(0.20);
            slot.inv_rlen = inv_rlen;
            slot.broad_cull_sq = broad_r * broad_r;
            slot.broad_cull_early_sq = broad_early_r * broad_early_r;
            slot.rdx = rdx;
            slot.rdy = rdy;
            slot.inv_rlen_sq = inv_rlen_sq;
            slot.has_tube = has_tube;
            slot.init_sep_sq = init_sep_sq;
            slot.curr_xy = [px0, py0];
            slot.start_xy = [pred.start_x, pred.start_y];
            for t in 0..HORIZON_STEPS {
                let f_mid = ((pred_age + (t as f64 + 0.5) * DT) * inv_h).clamp(0.0, max_f);
                let f_end = ((pred_age + (t as f64 + 1.0) * DT) * inv_h).clamp(0.0, max_f);
                slot.mid_xy[t] = [pred.start_x + f_mid * pdx, pred.start_y + f_mid * pdy];
                slot.end_xy[t] = [pred.start_x + f_end * pdx, pred.start_y + f_end * pdy];
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn eval_range(
        &mut self,
        range: std::ops::Range<usize>,
        ctx: &RolloutCtx<'_>,
        flat_fast: bool,
        has_preds: bool,
        relaxed_dyn: bool,
        prune_margin: f64,
        best: &mut EvalBest,
    ) {
        match (flat_fast, has_preds, relaxed_dyn) {
            (true, false, _) => self.eval_range_spec::<true, false, false>(range, ctx, prune_margin, best),
            (true, true, false) => self.eval_range_spec::<true, true, false>(range, ctx, prune_margin, best),
            (true, true, true) => self.eval_range_spec::<true, true, true>(range, ctx, prune_margin, best),
            (false, false, _) => self.eval_range_spec::<false, false, false>(range, ctx, prune_margin, best),
            (false, true, false) => self.eval_range_spec::<false, true, false>(range, ctx, prune_margin, best),
            (false, true, true) => self.eval_range_spec::<false, true, true>(range, ctx, prune_margin, best),
        }
    }

    pub(super) fn eval_range_spec<const FLAT_FAST: bool, const HAS_PREDS: bool, const RELAXED_DYN: bool>(
        &mut self,
        range: std::ops::Range<usize>,
        ctx: &RolloutCtx<'_>,
        prune_margin: f64,
        best: &mut EvalBest,
    ) {
        let mut k = range.start;
        let end = range.end;
        let use_batch4_flat = FLAT_FAST
            && !RELAXED_DYN
            && !ctx.in_start_margin
            && !ctx.on_slope
            && !ctx.reverse_yield
            && (!HAS_PREDS || ctx.grid.grid.predictions().len() <= MAX_FAST_PREDS);
        let use_batch4_3d = !FLAT_FAST
            && !HAS_PREDS
            && !RELAXED_DYN
            && !ctx.in_start_margin
            && !ctx.reverse_yield
            && ctx.flat_z_slice.is_none()
            && ctx.flat_occ_z.is_none()
            && ctx.esdf_valid;

        if use_batch4_flat || use_batch4_3d {
            while k + 4 <= end {
                let cutoff = best.cutoff(prune_margin);
                let seqs = [
                    &self.candidates[k],
                    &self.candidates[k + 1],
                    &self.candidates[k + 2],
                    &self.candidates[k + 3],
                ];
                let evals = if use_batch4_flat {
                    self.eval_batch4::<true, HAS_PREDS>(seqs, ctx, cutoff)
                } else {
                    self.eval_batch4::<false, false>(seqs, ctx, cutoff)
                };
                for (l, eval) in evals.into_iter().enumerate() {
                    self.record_eval(k + l, eval, best);
                }
                k += 4;
            }
        }
        for idx in k..end {
            let eval = self.evaluate_rollout_impl::<FLAT_FAST, HAS_PREDS, false, RELAXED_DYN>(
                &self.candidates[idx],
                ctx,
                best.cutoff(prune_margin),
            );
            self.record_eval(idx, eval, best);
        }
    }

    /// 4-wide SoA SIMD-vectorized flat-floor rollout evaluator (static and dynamic).
    #[cfg(test)]
    pub(super) fn eval_batch4_flat<const HAS_PREDS: bool>(
        &self,
        seqs: [&[[f64; 3]; HORIZON_STEPS]; 4],
        ctx: &RolloutCtx<'_>,
        cost_cutoff: f64,
    ) -> [RolloutEval; 4] {
        self.eval_batch4::<true, HAS_PREDS>(seqs, ctx, cost_cutoff)
    }

    /// 4-wide SoA SIMD-vectorized 3D sloped/stair rollout evaluator.
    #[cfg(test)]
    pub(super) fn eval_batch4_3d(
        &self,
        seqs: [&[[f64; 3]; HORIZON_STEPS]; 4],
        ctx: &RolloutCtx<'_>,
        cost_cutoff: f64,
    ) -> [RolloutEval; 4] {
        self.eval_batch4::<false, false>(seqs, ctx, cost_cutoff)
    }

    /// Unified monomorphized 4-wide SoA SIMD evaluator (`FLAT=true` flat-plane, `FLAT=false` 3D).
    fn eval_batch4<const FLAT: bool, const HAS_PREDS: bool>(
        &self,
        seqs: [&[[f64; 3]; HORIZON_STEPS]; 4],
        ctx: &RolloutCtx<'_>,
        cost_cutoff: f64,
    ) -> [RolloutEval; 4] {
        let fp_opt = ctx.flat_plane;
        let focc_opt = if FLAT { ctx.flat_occ_plane } else { None };
        let act = ActuatorFast::from_model(ctx.actuator);
        let lag_alpha = ctx.actuator.lag_alpha(DT);
        let cached_preds = &self.pred_cache[..self.pred_cache_len];
        let start_x = ctx.start_pos[0];
        let start_y = ctx.start_pos[1];
        let start_z = ctx.start_pos[2];
        let target_w = if loose_target_weights::<HAS_PREDS>(ctx) { 3.5 } else { 6.5 };
        let inv_target_w = 1.0 / target_w;
        let ref_straight = FLAT && self.ref_is_straight && self.ref_len >= 2;
        let (st_x0, st_y0, st_tc, st_ts, st_s0, st_len) = if ref_straight {
            let p0 = self.ref_local[0];
            (p0.pos[0], p0.pos[1], p0.tan_cos, p0.tan_sin, p0.s, self.ref_local[self.ref_len - 1].s - p0.s)
        } else {
            (0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        };
        let esdf_xy_pad = (ctx.cyl_off + ctx.esdf_safe_shell) as f32;
        let has_full_body =
            !FLAT && ctx.grid.has_surface_layers() && ctx.grid.grid.body_profile().is_some();
        let has_3d_ref = !FLAT && fp_opt.is_none() && ctx.flat_z_slice.is_none();
        let (rect_in_r, rect_xy_pad) = if let Some((hl, hw, rmin, _)) = ctx.rect_corner_guard {
            (hw + rmin, (hl.hypot(hw) + rmin + 0.06) as f32)
        } else {
            (0.0, esdf_xy_pad)
        };

        let mut x = [start_x; 4];
        let mut y = [start_y; 4];
        let mut z = [start_z; 4];
        let mut yaw = [ctx.start_yaw; 4];
        let mut cy = [ctx.start_cy; 4];
        let mut sy = [ctx.start_sy; 4];
        let mut ex_u = [ctx.init_exec_u; 4];
        let mut prev_u = [[self.last_cmd.vx, self.last_cmd.vy, self.last_cmd.wz]; 4];
        let mut cost = [0.0_f64; 4];
        let mut unobs_cost = [0.0_f64; 4];
        let mut pruned = [false; 4];
        let mut min_clr = [f64::INFINITY; 4];
        let mut risk_top = [[0.0_f64; 3]; 4];
        let mut lat_sum = [0.0_f64; 4];
        let mut last_s = [ctx.start_s; 4];
        let mut last_tc = [ctx.start_cy; 4];
        let mut last_ts = [ctx.start_sy; 4];
        let mut hint = [0usize; 4];
        let mut alive = [true; 4];
        let mut alive_count = 4usize;
        let mut pitch_sin = [if has_full_body { ctx.start_pitch_sin } else { 0.0 }; 4];
        let mut last_supported = [has_full_body && ctx.start_supported; 4];
        let mut gap_dist_m = [0.0_f64; 4];
        let mut total_gap_dist_m = [0.0_f64; 4];
        let mut gap_steps = [0u8; 4];
        let mut gap_start_t = [u8::MAX; 4];
        let dummy_brake = [[0.0_f64; 2]; 2];

        for t in 0..HORIZON_STEPS {
            let mut prev_x = [0.0_f64; 4];
            let mut prev_y = [0.0_f64; 4];
            let mut prev_z = [0.0_f64; 4];
            let mut dtheta = [0.0_f64; 4];
            let mut mc = [0.0_f64; 4];
            let mut ms = [0.0_f64; 4];
            let mut rx_loc = [0.0_f32; 4];
            let mut ry_loc = [0.0_f32; 4];
            let mut ox_f32 = [0.0_f32; 4];
            let mut oy_f32 = [0.0_f32; 4];
            let mut ox_f64 = [0.0_f64; 4];
            let mut oy_f64 = [0.0_f64; 4];
            let mut z_half = [0.0_f64; 4];
            let mut s_cur = [0.0_f64; 4];
            let mut cross_sq = [0.0_f64; 4];
            let mut signed_cross = [0.0_f64; 4];
            let mut raw_tc = [0.0_f64; 4];
            let mut raw_ts = [0.0_f64; 4];
            let mut eff_slope = [0.0_f64; 4];
            let mut ref_stair_ahead = [false; 4];
            let mut z_ref_step = [start_z; 4];

            // 1. Actuator lag + exact midpoint SE(2) kinematics (+ 3D elevation/pitch when !FLAT).
            for l in 0..4 {
                if alive_count < 4 && !alive[l] {
                    continue;
                }
                let u = seqs[l][t];
                let act_vx = if HAS_PREDS
                    && t == 0
                    && ctx.delay_frac > 0.0
                    && ctx.inflight_u[0] > u[0] + 0.10
                {
                    ctx.delay_frac * ctx.inflight_u[0] + (1.0 - ctx.delay_frac) * u[0]
                } else {
                    u[0]
                };
                let raw_tgt = if !FLAT && ctx.on_slope {
                    [act_vx, u[1] * act.vy_gain, u[2]]
                } else {
                    act.effective_twist([act_vx, u[1], u[2]])
                };
                let tgt = apply_disturbance(ctx, raw_tgt);
                for ax in 0..3 {
                    ex_u[l][ax] += lag_alpha * (tgt[ax] - ex_u[l][ax]);
                }
                prev_x[l] = x[l];
                prev_y[l] = y[l];
                prev_z[l] = z[l];
                let (mcl, msl) = step_se2(
                    &mut x[l], &mut y[l], &mut cy[l], &mut sy[l],
                    ex_u[l][0], ex_u[l][1], ex_u[l][2],
                );
                mc[l] = mcl;
                ms[l] = msl;
                if FLAT {
                    rx_loc[l] = (x[l] - start_x) as f32;
                    ry_loc[l] = (y[l] - start_y) as f32;
                    ox_f32[l] = (ctx.cyl_off * cy[l]) as f32;
                    oy_f32[l] = (ctx.cyl_off * sy[l]) as f32;
                } else {
                    dtheta[l] = ex_u[l][2] * DT;
                    yaw[l] += dtheta[l];
                    let (sc, csq, sgn, tc, ts, z_ref, slope_s, st_ahead, nh) =
                        self.project_local(x[l], y[l], hint[l]);
                    hint[l] = nh;
                    s_cur[l] = sc;
                    cross_sq[l] = csq;
                    signed_cross[l] = sgn;
                    raw_tc[l] = tc;
                    raw_ts[l] = ts;
                    eff_slope[l] = slope_s;
                    ref_stair_ahead[l] = st_ahead;
                    if fp_opt.is_some() || ctx.flat_z_slice.is_some() {
                        z_ref_step[l] = start_z;
                        rx_loc[l] = (x[l] - start_x) as f32;
                        ry_loc[l] = (y[l] - start_y) as f32;
                        ox_f32[l] = (ctx.cyl_off * cy[l]) as f32;
                        oy_f32[l] = (ctx.cyl_off * sy[l]) as f32;
                        ox_f64[l] = ctx.cyl_off * cy[l];
                        oy_f64[l] = ctx.cyl_off * sy[l];
                        if !has_full_body {
                            pitch_sin[l] = 0.0;
                        } else if last_supported[l] && pitch_sin[l].abs() > 0.04 {
                            let step_fwd = (x[l] - prev_x[l]) * cy[l] + (y[l] - prev_y[l]) * sy[l];
                            let sp_c = pitch_sin[l].clamp(-0.78, 0.78);
                            let tan_c = (sp_c / (1.0 - sp_c * sp_c).sqrt()).clamp(-0.85, 0.85);
                            z[l] += (step_fwd * tan_c).clamp(-0.12, 0.12);
                        }
                        z_half[l] = ctx.cyl_off * pitch_sin[l];
                    } else {
                        let z_decay = (1.0 - (sc - ctx.start_s).abs() * (1.0 / 1.2)).clamp(0.0, 1.0);
                        let z_target = z_ref + ctx.z_ref_offset * z_decay;
                        z_ref_step[l] = z_target;
                        if has_full_body && last_supported[l] {
                            let step_fwd = (x[l] - prev_x[l]) * cy[l] + (y[l] - prev_y[l]) * sy[l];
                            let sp_c = pitch_sin[l].clamp(-0.78, 0.78);
                            let tan_c = (sp_c / (1.0 - sp_c * sp_c).sqrt()).clamp(-0.85, 0.85);
                            z[l] += (step_fwd * tan_c).clamp(-0.12, 0.12);
                        } else {
                            let step_xy = (x[l] - prev_x[l]).hypot(y[l] - prev_y[l]);
                            let max_dz = (step_xy * 1.10).clamp(0.015, 0.14);
                            z[l] += (z_target - z[l]).clamp(-max_dz, max_dz);
                            let bp = if slope_s.abs() > 0.02 {
                                (slope_s * (cy[l] * tc + sy[l] * ts)).clamp(-0.78, 0.78)
                            } else {
                                0.0
                            };
                            pitch_sin[l] = bp;
                        }
                        ox_f64[l] = ctx.cyl_off * cy[l];
                        oy_f64[l] = ctx.cyl_off * sy[l];
                        z_half[l] = ctx.cyl_off * pitch_sin[l];
                    }
                }
            }

            // 2. 4-wide ESDF twin-cylinder screening + exact 3D voxel occupancy + rect guard.
            // Dispatch flat vs 3D ESDF independently per lane so sibling lanes never change results.
            let (all_flat, any_flat, lane_flat) =
                if fp_opt.is_some() || ctx.flat_z_slice.is_some() {
                    if !has_full_body {
                        (true, true, [true; 4])
                    } else {
                        let mut lf = [false; 4];
                        let mut all_f = true;
                        let mut any_f = false;
                        for l in 0..4 {
                            if alive[l] {
                                let f =
                                    (z[l] - start_z).abs() <= 0.04 && pitch_sin[l].abs() <= 0.04;
                                lf[l] = f;
                                all_f &= f;
                                any_f |= f;
                            }
                        }
                        (all_f, any_f, lf)
                    }
                } else {
                    (false, false, [false; 4])
                };
            let step_esdf_f32 = if let Some(fp) = fp_opt.filter(|_| all_flat) {
                if alive_count == 4 {
                    fp.twin_cylinder_local_4(rx_loc, ry_loc, ox_f32, oy_f32)
                } else {
                    let mut d4 = [0.0_f32; 4];
                    for l in 0..4 {
                        if alive[l] {
                            d4[l] = fp.twin_cylinder_local(rx_loc[l], ry_loc[l], ox_f32[l], oy_f32[l]);
                        }
                    }
                    d4
                }
            } else if !any_flat && alive_count == 4 {
                ctx.esdf.twin_cylinder_distance_pitched_4(x, y, z, ox_f64, oy_f64, z_half)
            } else {
                let mut d4 = [0.0_f32; 4];
                for l in 0..4 {
                    if alive[l] {
                        d4[l] = if lane_flat[l] {
                            if let Some(fp) = fp_opt {
                                fp.twin_cylinder_local(rx_loc[l], ry_loc[l], ox_f32[l], oy_f32[l])
                            } else {
                                ctx.esdf.twin_cylinder_distance_flat(
                                    x[l],
                                    y[l],
                                    ox_f64[l],
                                    oy_f64[l],
                                    ctx.flat_z_slice.unwrap(),
                                )
                            }
                        } else {
                            ctx.esdf.twin_cylinder_distance_pitched(
                                [x[l], y[l], z[l]], cy[l], sy[l], ctx.cyl_off, z_half[l],
                            )
                        };
                    }
                }
                d4
            };

            let mut step_esdf = [0.0_f64; 4];
            let mut speed_sq = [0.0_f64; 4];
            let mut step_unobs = [false; 4];
            let mut step_sp = [None::<SupportPose3d>; 4];
            for l in 0..4 {
                step_esdf[l] = step_esdf_f32[l] as f64;
                speed_sq[l] = ex_u[l][0] * ex_u[l][0] + ex_u[l][1] * ex_u[l][1];
                if !alive[l] {
                    continue;
                }
                if !has_full_body && ctx.esdf_valid && step_esdf[l] < ctx.esdf_hard_reject {
                    alive[l] = false;
                    alive_count -= 1;
                    continue;
                }
                let in_rect_esdf = ctx.esdf_exact_rect
                    && if FLAT {
                        fp_opt.unwrap().inside_safe_xy(rx_loc[l], ry_loc[l], rect_xy_pad)
                    } else {
                        ctx.esdf.inside_safe_xy([x[l], y[l], z[l]], rect_xy_pad as f64)
                    };
                let blocked_occ = if has_full_body {
                    let step_fwd = (x[l] - prev_x[l]) * cy[l] + (y[l] - prev_y[l]) * sy[l];
                    let step_xy_fb = (x[l] - prev_x[l]).hypot(y[l] - prev_y[l]);
                    let need_occ = step_esdf[l] <= ctx.esdf_safe_shell
                        || !ctx.esdf.inside_safe_xy([x[l], y[l], z[l]], ctx.cyl_off + ctx.esdf_safe_shell);
                    let (occ, mid_blk, sp_opt, unobs) = eval_full_body_step::<false>(
                        ctx,
                        t,
                        x[l],
                        y[l],
                        &mut z[l],
                        [prev_x[l], prev_y[l], prev_z[l]],
                        cy[l],
                        sy[l],
                        mc[l],
                        ms[l],
                        &mut pitch_sin[l],
                        step_fwd,
                        step_xy_fb,
                        step_esdf[l],
                        speed_sq[l],
                        ex_u[l][2].abs(),
                        has_3d_ref,
                        need_occ,
                        true,
                        &mut last_supported[l],
                        &mut gap_dist_m[l],
                        &mut total_gap_dist_m[l],
                        &mut gap_steps[l],
                        &mut gap_start_t[l],
                    );
                    step_sp[l] = sp_opt;
                    step_unobs[l] = unobs;
                    z_half[l] = ctx.cyl_off * pitch_sin[l];
                    occ != 0 || mid_blk
                } else if in_rect_esdf {
                    step_esdf[l] < rect_in_r
                        || (t < 10
                            && (speed_sq[l] > 0.16 || ex_u[l][2].abs() > 0.35)
                            && step_esdf[l] <= ctx.esdf_safe_shell
                            && if FLAT {
                                let mrx = (0.5 * (prev_x[l] + x[l]) - start_x) as f32;
                                let mry = (0.5 * (prev_y[l] + y[l]) - start_y) as f32;
                                (fp_opt.unwrap().twin_cylinder_local(
                                    mrx, mry, (ctx.cyl_off * mc[l]) as f32, (ctx.cyl_off * ms[l]) as f32,
                                ) as f64) < rect_in_r
                            } else {
                                (ctx.esdf.twin_cylinder_distance_pitched(
                                    [0.5 * (prev_x[l] + x[l]), 0.5 * (prev_y[l] + y[l]), 0.5 * (prev_z[l] + z[l])],
                                    mc[l], ms[l], ctx.cyl_off, z_half[l],
                                ) as f64) < rect_in_r
                            })
                } else {
                    let need_occ = step_esdf[l] <= ctx.esdf_safe_shell
                        || if FLAT {
                            !fp_opt.unwrap().inside_safe_xy(rx_loc[l], ry_loc[l], esdf_xy_pad)
                        } else {
                            !ctx.esdf.inside_safe_xy([x[l], y[l], z[l]], esdf_xy_pad as f64)
                        };
                    need_occ
                        && if FLAT {
                            let focc = focc_opt.unwrap();
                            focc.twin_cylinder_local(rx_loc[l], ry_loc[l], ox_f32[l], oy_f32[l]) != 0
                                || (!HAS_PREDS && t < 10 && speed_sq[l] > 0.16 && {
                                    let mrx = (0.5 * (prev_x[l] + x[l]) - start_x) as f32;
                                    let mry = (0.5 * (prev_y[l] + y[l]) - start_y) as f32;
                                    focc.twin_cylinder_local(
                                        mrx, mry, (ctx.cyl_off * mc[l]) as f32, (ctx.cyl_off * ms[l]) as f32,
                                    ) != 0
                                })
                        } else {
                            ctx.grid.cylinder_occupancy_pitched(
                                [x[l], y[l], z[l]], yaw[l], cy[l], sy[l], z_half[l],
                            ) != 0
                                || (!HAS_PREDS
                                    && t < 10
                                    && speed_sq[l] > 0.16
                                    && ctx.grid.cylinder_occupancy_pitched(
                                        [0.5 * (prev_x[l] + x[l]), 0.5 * (prev_y[l] + y[l]), 0.5 * (prev_z[l] + z[l])],
                                        yaw[l] - 0.5 * dtheta[l], mc[l], ms[l], z_half[l],
                                    ) != 0)
                        }
                };
                if blocked_occ
                    || rect_guard_blocked(
                        if lane_flat[l] { fp_opt } else { None }, ctx.esdf, ctx, t,
                        [x[l], y[l], z[l]], [prev_x[l], prev_y[l], prev_z[l]],
                        rx_loc[l], ry_loc[l], cy[l], sy[l], mc[l], ms[l],
                        pitch_sin[l], step_esdf[l], speed_sq[l], ex_u[l][2].abs(),
                    )
                {
                    alive[l] = false;
                    alive_count -= 1;
                }
            }
            if alive_count == 0 {
                break;
            }

            // 3. Flat reference projection (deferred past collision gate so dead lanes skip it).
            if FLAT {
                if ref_straight {
                    for l in 0..4 {
                        let rx = x[l] - st_x0;
                        let ry = y[l] - st_y0;
                        let proj = (rx * st_tc + ry * st_ts).clamp(0.0, st_len);
                        let ex = rx - proj * st_tc;
                        let ey = ry - proj * st_ts;
                        s_cur[l] = st_s0 + proj;
                        cross_sq[l] = ex * ex + ey * ey;
                        signed_cross[l] = st_tc * ey - st_ts * ex;
                        raw_tc[l] = st_tc;
                        raw_ts[l] = st_ts;
                    }
                } else {
                    for l in 0..4 {
                        if alive[l] {
                            let (sc, csq, sgn, tc, ts, nh) = self.project_local_flat(x[l], y[l], hint[l]);
                            s_cur[l] = sc;
                            cross_sq[l] = csq;
                            signed_cross[l] = sgn;
                            raw_tc[l] = tc;
                            raw_ts[l] = ts;
                            hint[l] = nh;
                        }
                    }
                }
            }

            // 3b. 4-wide shared-prediction dynamic obstacle gate (compiled out when HAS_PREDS=false).
            if HAS_PREDS {
                let mut fx = [0.0_f64; 4];
                let mut fy = [0.0_f64; 4];
                let mut rx = [0.0_f64; 4];
                let mut ry = [0.0_f64; 4];
                for l in 0..4 {
                    let ox = ctx.cyl_off * cy[l];
                    let oy = ctx.cyl_off * sy[l];
                    fx[l] = x[l] + ox;
                    fy[l] = y[l] + oy;
                    rx[l] = x[l] - ox;
                    ry[l] = y[l] - oy;
                }
                let mut mid_ready = false;
                let (mut mfx, mut mfy, mut mrx, mut mry) = ([0.0; 4], [0.0; 4], [0.0; 4], [0.0; 4]);
                for pred in cached_preds {
                    if start_z < pred.min_z || start_z > pred.max_z {
                        continue;
                    }
                    let [px, py] = pred.end_xy[t];
                    let cull_sq = if t < 4 { pred.broad_cull_early_sq } else { pred.broad_cull_sq };
                    let mut hit_mask = 0u8;
                    for l in 0..4 {
                        if alive[l] && (x[l] - px) * (x[l] - px) + (y[l] - py) * (y[l] - py) < cull_sq {
                            hit_mask |= 1u8 << l;
                        }
                    }
                    if hit_mask == 0 {
                        continue;
                    }
                    if !mid_ready {
                        for l in 0..4 {
                            let mx = 0.5 * (prev_x[l] + x[l]);
                            let my = 0.5 * (prev_y[l] + y[l]);
                            let mox = ctx.cyl_off * mc[l];
                            let moy = ctx.cyl_off * ms[l];
                            mfx[l] = mx + mox;
                            mfy[l] = my + moy;
                            mrx[l] = mx - mox;
                            mry[l] = my - moy;
                        }
                        mid_ready = true;
                    }
                    for l in 0..4 {
                        if (hit_mask & (1u8 << l)) == 0 {
                            continue;
                        }
                        let mut dummy_pen = 0.0_f64;
                        if let Some(delta) = eval_cached_pred::<false>(
                            pred, t, x[l], y[l],
                            fx[l], fy[l], rx[l], ry[l],
                            mfx[l], mfy[l], mrx[l], mry[l],
                            true, true, true, true,
                            ctx.cyl_off, &dummy_brake, &dummy_brake, &mut dummy_pen,
                        ) {
                            cost[l] += delta;
                        } else {
                            alive[l] = false;
                            alive_count -= 1;
                        }
                    }
                    if alive_count == 0 {
                        break;
                    }
                }
                if alive_count == 0 {
                    break;
                }
            }

            // 4. Shared stage critics + lossless Euclidean branch-and-bound pruning.
            let rem_dist = ((HORIZON_STEPS - 1 - t) as f64) * ctx.v_bound_dt;
            for l in 0..4 {
                if !alive[l] {
                    continue;
                }
                let clr = (step_esdf[l] - ctx.cyl_rad).max(0.0);
                if clr < min_clr[l] {
                    min_clr[l] = clr;
                }
                last_s[l] = s_cur[l];
                let (tc, ts) = goal_tangent(
                    s_cur[l], ctx.end_goal_s_thr, x[l], y[l], ctx.goal_xyz, raw_tc[l], raw_ts[l],
                );
                last_tc[l] = tc;
                last_ts[l] = ts;
                lat_sum[l] += signed_cross[l];

                let u = seqs[l][t];
                let cos_yaw_diff = (cy[l] * tc + sy[l] * ts).clamp(-1.0, 1.0);
                let step_on_slope = ctx.on_slope || eff_slope[l].abs() >= 0.20;
                stage_cost_common::<FLAT, HAS_PREDS, false>(
                    ctx, t, u, prev_u[l], x[l], y[l], z[l], rx_loc[l], ry_loc[l],
                    cy[l], sy[l], pitch_sin[l], clr, speed_sq[l], cross_sq[l], signed_cross[l],
                    cos_yaw_diff, step_on_slope, self.aligning_heading, self.detour_side, self.align_turn_dir,
                    &mut risk_top[l], &mut cost[l],
                );
                let step_xy = (x[l] - prev_x[l]).hypot(y[l] - prev_y[l]);
                let speed = speed_sq[l].sqrt();
                let tilted_terrain =
                    step_on_slope || ctx.start_roll_abs >= 0.18 || ctx.start_pitch_sin.abs() >= 0.14;
                if step_unobs[l] {
                    let uc = unobs_step_cost(step_xy, speed, tilted_terrain, ctx.ref_blocked_ahead);
                    cost[l] += uc;
                    unobs_cost[l] += uc;
                } else if let Some(sp) = step_sp[l] {
                    let stair_ahead =
                        !self.ref_is_flat && (eff_slope[l].abs() >= 0.14 || ref_stair_ahead[l]);
                    if !(tilted_terrain || stair_ahead) {
                        if ctx.grid.has_step_deviation_sc(
                            [x[l], y[l]],
                            cy[l],
                            sy[l],
                            sp,
                            z_ref_step[l] + ctx.step_z_bias,
                        ) {
                            let sc = soft_step_cost(step_xy, speed, false);
                            cost[l] += sc;
                            unobs_cost[l] += sc;
                        }
                    } else if (sp.base_z - (z_ref_step[l] + ctx.step_z_bias)).abs() >= 0.12
                        || (sp.roll.abs() >= 0.18 && (sp.roll.abs() - ctx.start_roll_abs).abs() >= 0.12)
                    {
                        cost[l] += soft_step_cost(step_xy, speed, true);
                    }
                }
                prev_u[l] = u;
                if pruned_by_bound(cost[l], cost_cutoff, x[l], y[l], ctx.target_pt, rem_dist, inv_target_w) {
                    alive[l] = false;
                    pruned[l] = true;
                    alive_count -= 1;
                }
            }
            if alive_count == 0 {
                break;
            }
        }

        let mut out = [RolloutEval::infeasible(ctx.start_s); 4];
        for l in 0..4 {
            let terminal_gap_blocked =
                gap_dist_m[l] > 0.0 && !(gap_start_t[l] >= 14 && gap_dist_m[l] <= 0.16);
            if !alive[l] || terminal_gap_blocked {
                out[l].end_s = last_s[l];
                out[l].pruned_by_cost = pruned[l];
            } else {
                out[l] = terminal_normal_eval::<HAS_PREDS>(
                    ctx, cost[l], unobs_cost[l], x[l], y[l], cy[l], sy[l],
                    last_s[l], last_tc[l], last_ts[l],
                    min_clr[l], lat_sum[l], risk_top[l], false,
                );
            }
        }
        out
    }

    #[inline]
    pub(super) fn eval_exact(
        &self,
        seq: &[[f64; 3]; HORIZON_STEPS],
        ctx: &RolloutCtx<'_>,
        has_preds: bool,
        relaxed_dyn: bool,
    ) -> RolloutEval {
        match (has_preds, relaxed_dyn) {
            (false, _) => self.evaluate_rollout_impl::<false, false, true, false>(
                seq, ctx, INFEASIBLE_COST,
            ),
            (true, false) => self.evaluate_rollout_impl::<false, true, true, false>(
                seq, ctx, INFEASIBLE_COST,
            ),
            (true, true) => self.evaluate_rollout_impl::<false, true, true, true>(
                seq, ctx, INFEASIBLE_COST,
            ),
        }
    }

    #[inline]
    pub(super) fn evaluate_rollout_impl<
        const FLAT_FAST: bool,
        const HAS_PREDS: bool,
        const EXACT_OCC: bool,
        const RELAXED_DYN: bool,
    >(
        &self,
        seq: &[[f64; 3]; HORIZON_STEPS],
        ctx: &RolloutCtx<'_>,
        cost_cutoff: f64,
    ) -> RolloutEval {
        let mut x = ctx.start_pos[0];
        let mut y = ctx.start_pos[1];
        let mut z = ctx.start_pos[2];
        let mut yaw = ctx.start_yaw;
        let mut cy = ctx.start_cy;
        let mut sy = ctx.start_sy;
        let mut hint = 0usize;

        let mut cost = 0.0;
        let mut unobs_cost = 0.0;
        let mut max_relaxed_pen = 0.0_f64;
        let mut min_clr = f64::INFINITY;
        let mut risk_top = [0.0_f64; 3];
        let mut lat_sum = 0.0;
        let mut departed_to_free = !ctx.in_start_margin;
        let mut prev_u = [self.last_cmd.vx, self.last_cmd.vy, self.last_cmd.wz];
        let mut exec_u = ctx.init_exec_u;

        let act = ActuatorFast::from_model(ctx.actuator);
        let lag_alpha = ctx.actuator.lag_alpha(DT);
        let mut brake_pos = [[ctx.start_pos[0], ctx.start_pos[1]]; 2];
        let mut brake_cs = [[ctx.start_cy, ctx.start_sy]; 2];
        if HAS_PREDS && RELAXED_DYN {
            let (mut bx, mut by) = (ctx.start_pos[0], ctx.start_pos[1]);
            let (mut bcy, mut bsy) = (ctx.start_cy, ctx.start_sy);
            let mut bu = ctx.init_exec_u;
            for bt in 0..2 {
                let act_vx = if bt == 0 && ctx.delay_frac > 0.0 && ctx.inflight_u[0] > 0.10 {
                    ctx.delay_frac * ctx.inflight_u[0]
                } else {
                    0.0
                };
                let target_bu = if ctx.in_start_margin || ctx.on_slope {
                    [act_vx, 0.0, 0.0]
                } else {
                    ctx.actuator.effective_twist([act_vx, 0.0, 0.0])
                };
                for ax in 0..3 {
                    bu[ax] += lag_alpha * (target_bu[ax] - bu[ax]);
                }
                step_se2(&mut bx, &mut by, &mut bcy, &mut bsy, bu[0], bu[1], bu[2]);
                brake_pos[bt] = [bx, by];
                brake_cs[bt] = [bcy, bsy];
            }
        }
        let fp_opt = ctx.flat_plane;
        let focc_fast = if FLAT_FAST { ctx.flat_occ_plane } else { None };
        let has_full_body =
            !FLAT_FAST && ctx.grid.has_surface_layers() && ctx.grid.grid.body_profile().is_some();
        let has_3d_ref = !FLAT_FAST && fp_opt.is_none() && ctx.flat_z_slice.is_none();
        let preds = ctx.grid.grid.predictions();
        let (pred_age, pred_horizon) = ctx.grid.grid.prediction_timing();
        let cached_preds = &self.pred_cache[..self.pred_cache_len];
        let extra_preds = if HAS_PREDS && preds.len() > MAX_FAST_PREDS {
            &preds[MAX_FAST_PREDS..]
        } else {
            &[]
        };

        let mut last_s = ctx.start_s;
        let mut last_tc = ctx.start_cy;
        let mut last_ts = ctx.start_sy;
        let mut last_clr = 0.0;
        let mut last_signed_cross = 0.0;
        let mut last_slope_sin = 0.0;
        let mut pitch_sin = if has_full_body { ctx.start_pitch_sin } else { 0.0_f64 };
        let mut last_supported = has_full_body && ctx.start_supported;
        let mut gap_dist_m = 0.0_f64;
        let mut total_gap_dist_m = 0.0_f64;
        let mut gap_steps = 0u8;
        let mut gap_start_t = u8::MAX;
        let inv_target_w = 1.0 / if loose_target_weights::<HAS_PREDS>(ctx) { 3.5 } else { 6.5 };

        for (t, &u) in seq.iter().enumerate() {
            let [vx, vy, wz] = u;
            let act_vx = if HAS_PREDS && t == 0 && ctx.delay_frac > 0.0 && ctx.inflight_u[0] > vx + 0.10 {
                ctx.delay_frac * ctx.inflight_u[0] + (1.0 - ctx.delay_frac) * vx
            } else {
                vx
            };
            let raw_target_u = if ctx.in_start_margin || ctx.on_slope {
                [act_vx, vy * act.vy_gain, wz]
            } else {
                act.effective_twist([act_vx, vy, wz])
            };
            let target_u = apply_disturbance(ctx, raw_target_u);
            for ax in 0..3 {
                exec_u[ax] += lag_alpha * (target_u[ax] - exec_u[ax]);
            }

            let prev_pos = [x, y, z];
            let dtheta = exec_u[2] * DT;
            let (mc, ms) = step_se2(&mut x, &mut y, &mut cy, &mut sy, exec_u[0], exec_u[1], exec_u[2]);
            yaw += dtheta;

            let (s_cur, cross_sq, signed_cross, raw_tc, raw_ts, z_ref, slope_sin, ref_stair_ahead, next_hint) =
                self.project_local(x, y, hint);
            let mut eff_slope = slope_sin;
            let z_ref_step = if FLAT_FAST || ctx.flat_plane.is_some() || ctx.flat_z_slice.is_some() {
                if !has_full_body {
                    pitch_sin = 0.0;
                } else if last_supported && pitch_sin.abs() > 0.04 {
                    let step_fwd = (x - prev_pos[0]) * cy + (y - prev_pos[1]) * sy;
                    let sp_c = pitch_sin.clamp(-0.78, 0.78);
                    let tan_c = (sp_c / (1.0 - sp_c * sp_c).sqrt()).clamp(-0.85, 0.85);
                    z += (step_fwd * tan_c).clamp(-0.12, 0.12);
                }
                ctx.start_pos[2]
            } else {
                let z_target = if ctx.reverse_yield && self.ref_len > 0 {
                    let r0 = self.ref_local[0];
                    let back_proj = (x - r0.pos[0]) * r0.tan_cos + (y - r0.pos[1]) * r0.tan_sin;
                    if back_proj < 0.0 {
                        let d_back = -back_proj;
                        if let Some(bz) = self.sample_ref_back_z(d_back) {
                            let d_hi = (d_back - REF_SAMPLE_STEP_M).max(0.0);
                            let d_lo = d_back + REF_SAMPLE_STEP_M;
                            let span = (d_lo.min(self.ref_back_max_d) - d_hi).max(1e-4);
                            let dz = self.sample_ref_back_z(d_hi).unwrap_or(bz)
                                - self.sample_ref_back_z(d_lo).unwrap_or(bz);
                            eff_slope = if dz.abs() > 1e-4 {
                                (dz / span.hypot(dz)).clamp(-0.78, 0.78)
                            } else {
                                0.0
                            };
                            bz
                        } else if r0.slope_sin.abs() > 0.02 {
                            let cos_s = (1.0 - r0.slope_sin * r0.slope_sin).max(0.25).sqrt();
                            r0.pos[2] + back_proj * (r0.slope_sin / cos_s)
                        } else {
                            z_ref
                        }
                    } else {
                        z_ref
                    }
                } else {
                    z_ref
                };
                let z_decay = (1.0 - (s_cur - ctx.start_s).abs() * (1.0 / 1.2)).clamp(0.0, 1.0);
                let z_off = if ctx.reverse_yield {
                    ctx.z_ref_offset.max(0.0) * z_decay
                } else {
                    ctx.z_ref_offset * z_decay
                };
                let z_ref_target = z_target + z_off;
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

            // 1. ESDF twin-cylinder screening + exact 3D voxel occupancy + rect guard.
            let stay_on_flat = !has_full_body
                || ((z - ctx.start_pos[2]).abs() <= 0.04 && pitch_sin.abs() <= 0.04);
            let step_esdf = if let Some(fp) = fp_opt.filter(|_| stay_on_flat) {
                fp.twin_cylinder_local(rx_loc, ry_loc, ox as f32, oy as f32) as f64
            } else if let Some(zs) = ctx.flat_z_slice.filter(|_| stay_on_flat) {
                ctx.esdf.twin_cylinder_distance_flat(x, y, ox, oy, zs) as f64
            } else if ctx.esdf_valid {
                ctx.esdf.twin_cylinder_distance_pitched([x, y, z], cy, sy, ctx.cyl_off, ctx.cyl_off * pitch_sin) as f64
            } else {
                ctx.esdf.max_dist_m() as f64
            };
            if !has_full_body && !EXACT_OCC && ctx.esdf_valid && departed_to_free && step_esdf < ctx.esdf_hard_reject {
                return RolloutEval::infeasible(last_s);
            }
            let in_rect_esdf = ctx.esdf_exact_rect
                && ctx.rect_corner_guard.is_some_and(|(hl, hw, rmin, _)| {
                    let pad = hl.hypot(hw) + rmin + 0.06;
                    if let Some(fp) = fp_opt {
                        fp.inside_safe_xy(rx_loc, ry_loc, pad as f32)
                    } else {
                        ctx.esdf.inside_safe_xy([x, y, z], pad)
                    }
                });
            let near_or_oob = step_esdf <= ctx.esdf_safe_shell
                || if FLAT_FAST {
                    !fp_opt.unwrap().inside_safe_xy(rx_loc, ry_loc, (ctx.cyl_off + ctx.esdf_safe_shell) as f32)
                } else {
                    !ctx.esdf.inside_safe_xy([x, y, z], ctx.cyl_off + ctx.esdf_safe_shell)
                };
            let mut step_unobs = false;
            let mut step_sp: Option<SupportPose3d> = None;
            let speed_sq_fb = exec_u[0] * exec_u[0] + exec_u[1] * exec_u[1];
            let (occ, fb_mid_blocked) = if has_full_body {
                let step_fwd = (x - prev_pos[0]) * cy + (y - prev_pos[1]) * sy;
                let step_xy_fb = (x - prev_pos[0]).hypot(y - prev_pos[1]);
                let check_occ = EXACT_OCC || !ctx.esdf_valid || !departed_to_free || near_or_oob;
                let (o, mblk, sp_opt, unobs) = eval_full_body_step::<EXACT_OCC>(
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
                    step_xy_fb,
                    step_esdf,
                    speed_sq_fb,
                    exec_u[2].abs(),
                    has_3d_ref,
                    check_occ,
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
            } else if in_rect_esdf {
                let (_, hw, rmin, _) = ctx.rect_corner_guard.unwrap();
                (i32::from(step_esdf < hw + rmin), false)
            } else if FLAT_FAST {
                if !departed_to_free || near_or_oob {
                    (focc_fast.unwrap().twin_cylinder_local(rx_loc, ry_loc, ox as f32, oy as f32), false)
                } else {
                    (0, false)
                }
            } else if EXACT_OCC || !ctx.esdf_valid || !departed_to_free || near_or_oob {
                let o = if let Some(z_plane_off) = ctx.flat_occ_z {
                    ctx.grid.cylinder_occupancy_flat(x, y, ox, oy, z_plane_off)
                } else {
                    ctx.grid.cylinder_occupancy_pitched([x, y, z], yaw, cy, sy, ctx.cyl_off * pitch_sin)
                };
                (o, false)
            } else {
                (0, false)
            };
            if (occ != 0 || fb_mid_blocked) && departed_to_free {
                return RolloutEval::infeasible(last_s);
            }
            let speed_sq = exec_u[0] * exec_u[0] + exec_u[1] * exec_u[1];
            if !has_full_body
                && (!HAS_PREDS || in_rect_esdf)
                && t < 10
                && departed_to_free
                && near_or_oob
                && (speed_sq > 0.16 || (in_rect_esdf && exec_u[2].abs() > 0.35))
            {
                let (mx, my, mz) = (0.5 * (prev_pos[0] + x), 0.5 * (prev_pos[1] + y), 0.5 * (prev_pos[2] + z));
                let (mrx_loc, mry_loc) = ((mx - ctx.start_pos[0]) as f32, (my - ctx.start_pos[1]) as f32);
                let (mox, moy) = (ctx.cyl_off * mc, ctx.cyl_off * ms);
                let mid_occ = if in_rect_esdf {
                    let (_, hw, rmin, _) = ctx.rect_corner_guard.unwrap();
                    let md = if let Some(fp) = fp_opt {
                        fp.twin_cylinder_local(mrx_loc, mry_loc, mox as f32, moy as f32) as f64
                    } else {
                        ctx.esdf.twin_cylinder_distance_pitched([mx, my, mz], mc, ms, ctx.cyl_off, ctx.cyl_off * pitch_sin) as f64
                    };
                    i32::from(md < hw + rmin)
                } else if FLAT_FAST {
                    focc_fast.unwrap().twin_cylinder_local(mrx_loc, mry_loc, mox as f32, moy as f32)
                } else if let Some(z_plane_off) = ctx.flat_occ_z {
                    ctx.grid.cylinder_occupancy_flat(mx, my, mox, moy, z_plane_off)
                } else {
                    ctx.grid.cylinder_occupancy_pitched([mx, my, mz], yaw - 0.5 * dtheta, mc, ms, ctx.cyl_off * pitch_sin)
                };
                if mid_occ != 0 {
                    return RolloutEval::infeasible(last_s);
                }
            }
            if rect_guard_blocked(
                if stay_on_flat { fp_opt } else { None }, ctx.esdf, ctx, t, [x, y, z], prev_pos,
                rx_loc, ry_loc, cy, sy, mc, ms, pitch_sin, step_esdf, speed_sq, exec_u[2].abs(),
            ) {
                return RolloutEval::infeasible(last_s);
            }

            let clr = (step_esdf - ctx.cyl_rad).max(0.0);
            last_clr = clr;
            if clr < min_clr {
                min_clr = clr;
            }
            if occ != 0 {
                let step_floor = if t == 0 { ctx.departure_floor } else { ctx.start_esdf };
                if ctx.grid.grid.no_go_pose([x, y, z], yaw, 0.0) || step_esdf < step_floor {
                    return RolloutEval::infeasible(last_s);
                }
                cost += 12.0 * (ctx.cyl_rad + 0.06 - step_esdf).max(0.0);
            } else {
                departed_to_free = true;
            }

            hint = next_hint;
            last_s = s_cur;
            let (tc, ts) = goal_tangent(s_cur, ctx.end_goal_s_thr, x, y, ctx.goal_xyz, raw_tc, raw_ts);
            last_tc = tc;
            last_ts = ts;
            last_signed_cross = signed_cross;
            last_slope_sin = eff_slope;
            lat_sum += signed_cross;

            // 2. 3D timed dynamic obstacle predictions (compiled out when HAS_PREDS=false).
            if HAS_PREDS {
                let (fx, fy, rx, ry) = (x + ox, y + oy, x - ox, y - oy);
                let z_half = ctx.cyl_off * pitch_sin;
                let (z_front, z_rear) = (z + z_half, z - z_half);
                let mz = 0.5 * (prev_pos[2] + z);
                let (mz_front, mz_rear) = (mz + z_half, mz - z_half);
                let cyl_z_min = z_front.min(z_rear).min(mz_front).min(mz_rear);
                let cyl_z_max = z_front.max(z_rear).max(mz_front).max(mz_rear);
                let mut mid_ready = false;
                let (mut mfx, mut mfy, mut mrx, mut mry) = (0.0, 0.0, 0.0, 0.0);
                let ensure_mid = |ready: &mut bool, mfx: &mut f64, mfy: &mut f64, mrx: &mut f64, mry: &mut f64| {
                    if !*ready {
                        let (mx, my) = (0.5 * (prev_pos[0] + x), 0.5 * (prev_pos[1] + y));
                        let (mox, moy) = (ctx.cyl_off * mc, ctx.cyl_off * ms);
                        *mfx = mx + mox;
                        *mfy = my + moy;
                        *mrx = mx - mox;
                        *mry = my - moy;
                        *ready = true;
                    }
                };
                for pred in cached_preds {
                    if cyl_z_max < pred.min_z || cyl_z_min > pred.max_z {
                        continue;
                    }
                    let [px, py] = pred.end_xy[t];
                    let cull_sq = if t < 4 { pred.broad_cull_early_sq } else { pred.broad_cull_sq };
                    if (x - px) * (x - px) + (y - py) * (y - py) >= cull_sq {
                        continue;
                    }
                    let f_end_z = z_front >= pred.min_z && z_front <= pred.max_z;
                    let r_end_z = z_rear >= pred.min_z && z_rear <= pred.max_z;
                    let f_mid_z = mz_front >= pred.min_z && mz_front <= pred.max_z;
                    let r_mid_z = mz_rear >= pred.min_z && mz_rear <= pred.max_z;
                    if !(f_end_z || r_end_z || f_mid_z || r_mid_z) {
                        continue;
                    }
                    ensure_mid(&mut mid_ready, &mut mfx, &mut mfy, &mut mrx, &mut mry);
                    let Some(delta) = eval_cached_pred::<RELAXED_DYN>(
                        pred, t, x, y, fx, fy, rx, ry, mfx, mfy, mrx, mry,
                        f_end_z, r_end_z, f_mid_z, r_mid_z,
                        ctx.cyl_off, &brake_pos, &brake_cs, &mut max_relaxed_pen,
                    ) else {
                        return RolloutEval::infeasible(last_s);
                    };
                    cost += delta;
                }
                if !extra_preds.is_empty() {
                    ensure_mid(&mut mid_ready, &mut mfx, &mut mfy, &mut mrx, &mut mry);
                    let inv_h = 1.0 / pred_horizon;
                    let age_hard_pad = (pred_age.max(0.0) * 0.30).min(0.08);
                    let age_pad = (pred_age.max(0.0) * 0.20).min(0.10);
                    let max_f = (2.02 * inv_h).min(1.35);
                    let f_mid = ((pred_age + (t as f64 + 0.5) * DT) * inv_h).clamp(0.0, max_f);
                    let f_end = ((pred_age + (t as f64 + 1.0) * DT) * inv_h).clamp(0.0, max_f);
                    for pred in extra_preds {
                        if cyl_z_max < pred.min_z || cyl_z_min > pred.max_z {
                            continue;
                        }
                        let f_end_z = z_front >= pred.min_z && z_front <= pred.max_z;
                        let r_end_z = z_rear >= pred.min_z && z_rear <= pred.max_z;
                        let f_mid_z = mz_front >= pred.min_z && mz_front <= pred.max_z;
                        let r_mid_z = mz_rear >= pred.min_z && mz_rear <= pred.max_z;
                        if !(f_end_z || r_end_z || f_mid_z || r_mid_z) {
                            continue;
                        }
                        let (pdx, pdy) = (pred.end_x - pred.start_x, pred.end_y - pred.start_y);
                        let (px_m, py_m) = (pred.start_x + f_mid * pdx, pred.start_y + f_mid * pdy);
                        let (px, py) = (pred.start_x + f_end * pdx, pred.start_y + f_end * pdy);
                        let d_mid_sq = cyl_min_sq(mfx, mfy, mrx, mry, px_m, py_m, f_mid_z, r_mid_z);
                        let d_end_sq = cyl_min_sq(fx, fy, rx, ry, px, py, f_end_z, r_end_z);
                        let d_dyn_sq = d_mid_sq.min(d_end_sq);
                        let hard_r = pred.radius + age_hard_pad;
                        if d_dyn_sq <= hard_r * hard_r {
                            if !RELAXED_DYN && t < 11 {
                                return RolloutEval::infeasible(last_s);
                            }
                            if RELAXED_DYN && t < 2 {
                                if t == 0 {
                                    let f_now = (pred_age * inv_h).clamp(0.0, max_f);
                                    let (cx0, cy0) = (pred.start_x + f_now * pdx, pred.start_y + f_now * pdy);
                                    let (ifx, ify) = (ctx.start_pos[0] + ctx.cyl_off * ctx.start_cy, ctx.start_pos[1] + ctx.cyl_off * ctx.start_sy);
                                    let (irx, iry) = (ctx.start_pos[0] - ctx.cyl_off * ctx.start_cy, ctx.start_pos[1] - ctx.cyl_off * ctx.start_sy);
                                    let init_sep_sq = cyl_min_sq(ifx, ify, irx, iry, cx0, cy0, f_end_z, r_end_z);
                                    let d_curr_sq = cyl_min_sq(fx, fy, rx, ry, cx0, cy0, f_end_z, r_end_z);
                                    if d_curr_sq < init_sep_sq - 0.004 {
                                        return RolloutEval::infeasible(last_s);
                                    }
                                }
                                let core_r = 0.85 * hard_r;
                                if d_dyn_sq <= core_r * core_r {
                                    let [bpx, bpy] = brake_pos[t];
                                    let [bcy, bsy] = brake_cs[t];
                                    let start_to_end_sq = cyl_min_sq(
                                        bpx + ctx.cyl_off * bcy,
                                        bpy + ctx.cyl_off * bsy,
                                        bpx - ctx.cyl_off * bcy,
                                        bpy - ctx.cyl_off * bsy,
                                        px,
                                        py,
                                        f_end_z,
                                        r_end_z,
                                    );
                                    if d_end_sq < start_to_end_sq - 0.004 {
                                        return RolloutEval::infeasible(last_s);
                                    }
                                }
                            }
                            let pen = (hard_r - d_dyn_sq.sqrt()) * (1.0 / 0.25);
                            if RELAXED_DYN {
                                let time_decay = (1.0 - (t as f64) * 0.05).clamp(0.50, 1.0);
                                let base_w = 260.0 + 260.0 * time_decay;
                                let near_scale = 1.0 + 0.15 * time_decay;
                                max_relaxed_pen = max_relaxed_pen.max(pen * near_scale);
                                cost += (base_w + 900.0 * pen * pen) * DT;
                            } else {
                                cost += (140.0 + 360.0 * pen * pen) * DT;
                            }
                        } else {
                            let dyn_buf = hard_r + 0.42 + age_pad;
                            if d_dyn_sq < dyn_buf * dyn_buf {
                                let pen = (dyn_buf - d_dyn_sq.sqrt()) / (dyn_buf - hard_r).max(0.05);
                                cost += 22.0 * pen * pen * DT;
                            }
                        }
                    }
                }
            }

            let cos_yaw_diff = (cy * tc + sy * ts).clamp(-1.0, 1.0);
            let step_on_slope = ctx.on_slope || eff_slope.abs() >= 0.20;

            // 3-6. Shared stage critics + lossless branch-and-bound pruning.
            stage_cost_common::<FLAT_FAST, HAS_PREDS, true>(
                ctx, t, u, prev_u, x, y, z, rx_loc, ry_loc,
                cy, sy, pitch_sin, clr, speed_sq, cross_sq, signed_cross,
                cos_yaw_diff, step_on_slope, self.aligning_heading, self.detour_side, self.align_turn_dir,
                &mut risk_top, &mut cost,
            );
            let step_xy = (x - prev_pos[0]).hypot(y - prev_pos[1]);
            let speed = speed_sq.sqrt();
            let tilted_terrain =
                step_on_slope || ctx.start_roll_abs >= 0.18 || ctx.start_pitch_sin.abs() >= 0.14;
            if step_unobs {
                let uc = unobs_step_cost(step_xy, speed, tilted_terrain, ctx.ref_blocked_ahead);
                cost += uc;
                unobs_cost += uc;
            } else if let Some(sp) = step_sp {
                let stair_ahead =
                    !self.ref_is_flat && (eff_slope.abs() >= 0.14 || ref_stair_ahead);
                if !(tilted_terrain || stair_ahead) {
                    if ctx.grid.has_step_deviation_sc(
                        [x, y],
                        cy,
                        sy,
                        sp,
                        z_ref_step + ctx.step_z_bias,
                    ) {
                        let sc = soft_step_cost(step_xy, speed, false);
                        cost += sc;
                        unobs_cost += sc;
                    }
                } else if (sp.base_z - (z_ref_step + ctx.step_z_bias)).abs() >= 0.12
                    || (sp.roll.abs() >= 0.18 && (sp.roll.abs() - ctx.start_roll_abs).abs() >= 0.12)
                {
                    cost += soft_step_cost(step_xy, speed, true);
                }
            }
            prev_u = u;

            if !EXACT_OCC && !ctx.reverse_yield {
                let rem_dist = ((HORIZON_STEPS - 1 - t) as f64) * ctx.v_bound_dt;
                if pruned_by_bound(cost, cost_cutoff, x, y, ctx.target_pt, rem_dist, inv_target_w) {
                    return RolloutEval::pruned(last_s);
                }
            }
        }

        if RELAXED_DYN && max_relaxed_pen > 0.0 {
            cost += 1400.0 * max_relaxed_pen * max_relaxed_pen;
        }

        let terminal_gap_blocked =
            gap_dist_m > 0.0 && !(gap_start_t >= 14 && gap_dist_m <= 0.16);
        if terminal_gap_blocked || (ctx.in_start_margin && !departed_to_free) {
            return RolloutEval::infeasible(last_s);
        }
        let escaped_margin = ctx.in_start_margin && departed_to_free;

        if !ctx.reverse_yield {
            return terminal_normal_eval::<HAS_PREDS>(
                ctx, cost, unobs_cost, x, y, cy, sy, last_s, last_tc, last_ts,
                min_clr, lat_sum, risk_top, escaped_margin,
            );
        }

        // Reverse-yield terminal objective (impassable choke or blocked steep stair).
        let d_goal_end = (ctx.goal_xyz[0] - x).hypot(ctx.goal_xyz[1] - y);
        let back_m = if self.ref_len > 0 {
            let r0 = self.ref_local[0];
            -((x - ctx.start_pos[0]) * r0.tan_cos + (y - ctx.start_pos[1]) * r0.tan_sin)
        } else {
            0.0
        };
        let retreat_m = (ctx.start_s - last_s).max(back_m).max(0.0);
        if HAS_PREDS {
            let on_slope = ctx.on_slope || last_slope_sin.abs() > 0.20;
            let avg_abs_cross = (lat_sum / (HORIZON_STEPS as f64)).abs();
            let bay_pullout = if !on_slope && last_clr >= 0.02 {
                12.0 * (last_signed_cross.abs() - 0.10).clamp(0.0, 0.75)
                    + 6.0 * (avg_abs_cross - 0.04).clamp(0.0, 0.55)
            } else {
                0.0
            };
            let mut lane_pen = 0.0;
            for pred in &self.pred_cache[..self.pred_cache_len] {
                if !pred.has_tube {
                    continue;
                }
                let rx_p = x - pred.curr_xy[0];
                let ry_p = y - pred.curr_xy[1];
                if (rx_p * pred.rdx + ry_p * pred.rdy) * pred.inv_rlen_sq > -0.15 {
                    let d_lane = (rx_p * pred.rdy - ry_p * pred.rdx).abs() * pred.inv_rlen;
                    let shortfall = (0.95 - d_lane).max(0.0);
                    lane_pen += 6.5 * shortfall * shortfall;
                }
            }
            // Once safely tucked clear of the oncoming actor's lane on a shoulder, moderate
            // further reverse reward so the robot holds cleanly instead of over-reversing.
            let retreat_term = if !on_slope && lane_pen < 0.25 && last_signed_cross.abs() >= 0.40 && last_clr >= 0.04 {
                2.0 * retreat_m.min(0.35)
            } else {
                5.0 * retreat_m.min(0.95)
            };
            cost += lane_pen - (retreat_term + 3.5 * last_clr.min(0.28) + bay_pullout);
        } else {
            cost -= 6.0 * retreat_m + 5.0 * last_clr.min(0.65);
        }
        let (ty_sin, ty_cos) = if ctx.align_terminal_yaw && d_goal_end <= 0.5 * ctx.acc_rad {
            ctx.goal_yaw_sc.unwrap_or((last_ts, last_tc))
        } else {
            (last_ts, last_tc)
        };
        cost += 1.6 * (1.0 - (ty_cos * cy + ty_sin * sy).clamp(-1.0, 1.0));
        if escaped_margin {
            cost -= 1.2;
        }
        RolloutEval {
            feasible: true,
            cost,
            unobs_cost,
            pruned_by_cost: false,
            end_s: last_s,
            end_goal_dist: d_goal_end,
            min_clearance_m: if min_clr.is_finite() { min_clr } else { 0.0 },
            lateral_bias: lat_sum / (HORIZON_STEPS as f64),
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
        out.push(ctx.start_pos);
        for &u in u_star {
            let (prev_x, prev_y) = (x, y);
            step_se2(&mut x, &mut y, &mut cy, &mut sy, u[0], u[1], u[2]);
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
                let z_target = if self.ref_len > 0 {
                    let r0 = self.ref_local[0];
                    let back_proj = (x - r0.pos[0]) * r0.tan_cos + (y - r0.pos[1]) * r0.tan_sin;
                    if back_proj < 0.0 {
                        self.sample_ref_back_z(-back_proj).unwrap_or(z_ref)
                    } else {
                        z_ref
                    }
                } else {
                    z_ref
                };
                z += (z_target - z).clamp(-0.10, 0.10);
            }
            out.push([x, y, z]);
        }
        out
    }
}

/// 5-point Savitzky-Golay cubic smoothing filter `[-3, 12, 17, 12, -3] / 35`
/// anchored to `last_cmd` for `t < 0` so consecutive 50 Hz ticks stay C1-smooth.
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
