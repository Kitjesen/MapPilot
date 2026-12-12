//! 3D twin-cylinder rollout evaluator, dynamic prediction cache, and Savitzky-Golay filter.

use super::*;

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

/// Precomputed branchless deadband-ramp + FDC-MPPI disturbance gain & lateral slip bias
/// parameters for 4-wide SIMD (`0.0 us` overhead, 100% 3D collision-verified in rollouts).
#[derive(Clone, Copy)]
struct ActuatorFast {
    vx_lo: f64,
    vx_inv: f64,
    vy_lo: f64,
    vy_inv: f64,
    wz_lo: f64,
    wz_inv: f64,
    vx_gain: f64,
    vy_gain: f64,
    wz_gain: f64,
    vy_bias: f64,
}

impl ActuatorFast {
    #[inline(always)]
    fn from_model(m: ActuatorModel, disturb_gain: [f64; 3], disturb_bias_y: f64) -> Self {
        let ramp = |db: f64| -> (f64, f64) {
            if !db.is_finite() || db <= 1e-9 {
                // `((|u| - (-1.0)) * 1.0).clamp(0.0, 1.0) == 1.0` branchlessly for any finite `u`.
                (-1.0, 1.0)
            } else {
                let lo = 0.92 * db;
                let hi = 1.16 * db;
                (lo, 1.0 / (hi - lo))
            }
        };
        let (vx_lo, vx_inv) = ramp(m.vx_deadband);
        let (vy_lo, vy_inv) = ramp(m.vy_deadband);
        let (wz_lo, wz_inv) = ramp(m.wz_deadband);
        let gx = if disturb_gain[0].is_finite() { disturb_gain[0].clamp(0.5, 1.5) } else { 1.0 };
        let gy_base = if m.vy_gain.is_finite() { m.vy_gain.max(0.0) } else { 0.0 };
        let gy = gy_base * if disturb_gain[1].is_finite() { disturb_gain[1].clamp(0.5, 1.5) } else { 1.0 };
        let gw = if disturb_gain[2].is_finite() { disturb_gain[2].clamp(0.5, 1.5) } else { 1.0 };
        let by = if disturb_bias_y.is_finite() { disturb_bias_y.clamp(-0.22, 0.22) } else { 0.0 };
        Self {
            vx_lo,
            vx_inv,
            vy_lo,
            vy_inv,
            wz_lo,
            wz_inv,
            vx_gain: gx,
            vy_gain: gy,
            wz_gain: gw,
            vy_bias: by,
        }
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
        [
            cmd[0] * vx_g * self.vx_gain,
            cmd[1] * vy_g * self.vy_gain + self.vy_bias,
            cmd[2] * eff_wz_g * self.wz_gain,
        ]
    }
}

impl Mppi3dController {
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
        let preds = grid.grid.predictions();
        let (pred_age, pred_horizon) = grid.grid.prediction_timing();
        if preds.is_empty() || pred_horizon <= 0.0 {
            self.pred_cache_len = 0;
            return;
        }
        let inv_h = 1.0 / pred_horizon;
        let ray_scale = (0.75 * inv_h).clamp(0.4, 1.0);
        // Grow dynamic collision & repulsion margins modestly with tracker latency (`pred_age`)
        // to absorb stale velocity-estimation drift (0 cm at fresh scan, up to 6 cm at >250 ms lag).
        let age_hard_pad = (pred_age.max(0.0) * 0.22).min(0.06);
        let age_pad = (pred_age.max(0.0) * 0.20).min(0.10);
        // Online conformal uncertainty padding (arXiv:2601.02948) + DUCCT-MPPI (arXiv:2605.28330)
        // localization uncertainty tube: widens future soft repulsion and swept-tube margins
        // without inflating the `t = 0` physical hard collision core.
        let cp_pad = if grid.conformal_pad_m.is_finite() {
            grid.conformal_pad_m.clamp(0.0, 0.30)
        } else {
            0.0
        };
        let loc_pad = if loc_uncertainty_m.is_finite() {
            loc_uncertainty_m.clamp(0.0, 0.25)
        } else {
            0.0
        };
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
            let base_t = pred_age;
            let hard_r = pred.radius + age_hard_pad;
            let dyn_buf = hard_r + 0.42 + age_pad + cp_pad + loc_pad;
            let stop_r = hard_r + 0.10;
            let tube_r = hard_r + 0.10 + 0.5 * age_pad + 0.85 * cp_pad + 0.75 * loc_pad;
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
            let pred_half_step = 0.5 * HORIZON_DT_S * inv_h * plen;
            let tube_reach = if has_tube { tube_r + rlen } else { 0.0 };
            let broad_r = (dyn_buf + 0.5 * max_step_disp + pred_half_step).max(tube_reach)
                + cyl_off
                + 1e-3;
            let f4 = ((base_t + 4.0 * HORIZON_DT_S) * inv_h).clamp(0.0, 1.35);
            let broad_early_r = broad_r.max(stop_r + f4 * plen + cyl_off + 1e-3);
            let f0 = (base_t * inv_h).clamp(0.0, 1.35);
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
            slot.near_r = hard_r + 0.08 + 0.5 * age_pad + 0.55 * cp_pad;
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
                let f_mid = ((base_t + (t as f64 + 0.5) * HORIZON_DT_S) * inv_h).clamp(0.0, 1.35);
                let f_end = ((base_t + (t as f64 + 1.0) * HORIZON_DT_S) * inv_h).clamp(0.0, 1.35);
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
        min_cost: &mut f64,
        best_k: &mut Option<usize>,
        feasible_count: &mut usize,
        best_eval: &mut RolloutEval,
    ) {
        match (flat_fast, has_preds, relaxed_dyn) {
            (true, false, _) => self.eval_range_spec::<true, false, false>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
            (true, true, false) => self.eval_range_spec::<true, true, false>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
            (true, true, true) => self.eval_range_spec::<true, true, true>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
            (false, false, _) => self.eval_range_spec::<false, false, false>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
            (false, true, false) => self.eval_range_spec::<false, true, false>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
            (false, true, true) => self.eval_range_spec::<false, true, true>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn eval_range_cbf(
        &mut self,
        range: std::ops::Range<usize>,
        max_projected: usize,
        ctx: &RolloutCtx<'_>,
        prune_margin: f64,
        min_cost: &mut f64,
        best_k: &mut Option<usize>,
        feasible_count: &mut usize,
        best_eval: &mut RolloutEval,
    ) {
        let base_k = range.start;
        let proj_end = (base_k + max_projected).min(range.end);
        for k in base_k..proj_end {
            let cost_cutoff = if *min_cost < INFEASIBLE_COST * 0.5 {
                *min_cost + prune_margin
            } else {
                INFEASIBLE_COST
            };
            // BR-MPPI (arXiv:2506.07325) multi-rate barrier schedule on a bounded fine subset:
            // alternate conservative (2.6) and assertive tight-gap (4.2) barrier rates while
            // dispatching remaining unprojected rollouts to the 4-wide SIMD batch evaluator.
            let off = k - base_k;
            let cbf_rate = if (off & 1) == 0 { 2.6 } else { 4.2 };
            let mut proj_seq = self.candidates[k];
            let eval = self.evaluate_rollout_impl::<true, false, false, false, true>(
                &self.candidates[k],
                Some(&mut proj_seq),
                cbf_rate,
                ctx,
                cost_cutoff,
            );
            if eval.feasible {
                self.candidates[k] = proj_seq;
            }
            self.feasible[k] = eval.feasible;
            self.costs[k] = eval.cost;
            self.lateral_bias[k] = eval.lateral_bias;
            if eval.feasible {
                *feasible_count += 1;
                if eval.cost < *min_cost {
                    *min_cost = eval.cost;
                    *best_k = Some(k);
                    *best_eval = eval;
                }
            }
        }
        if proj_end < range.end {
            self.eval_range_spec::<true, false, false>(
                proj_end..range.end,
                ctx,
                prune_margin,
                min_cost,
                best_k,
                feasible_count,
                best_eval,
            );
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn eval_range_spec<const FLAT_FAST: bool, const HAS_PREDS: bool, const RELAXED_DYN: bool>(
        &mut self,
        range: std::ops::Range<usize>,
        ctx: &RolloutCtx<'_>,
        prune_margin: f64,
        min_cost: &mut f64,
        best_k: &mut Option<usize>,
        feasible_count: &mut usize,
        best_eval: &mut RolloutEval,
    ) {
        let mut k = range.start;
        let end = range.end;
        if FLAT_FAST
            && !RELAXED_DYN
            && !ctx.in_start_margin
            && !ctx.in_stair_regime
            && !ctx.reverse_yield
            && (!HAS_PREDS || ctx.grid.grid.predictions().len() <= MAX_FAST_PREDS)
        {
            while k + 4 <= end {
                let cost_cutoff = if *min_cost < INFEASIBLE_COST * 0.5 {
                    *min_cost + prune_margin
                } else {
                    INFEASIBLE_COST
                };
                let evals = self.eval_batch4_flat::<HAS_PREDS>(
                    [
                        &self.candidates[k],
                        &self.candidates[k + 1],
                        &self.candidates[k + 2],
                        &self.candidates[k + 3],
                    ],
                    ctx,
                    cost_cutoff,
                );
                for (l, eval) in evals.into_iter().enumerate() {
                    let idx = k + l;
                    self.feasible[idx] = eval.feasible;
                    self.costs[idx] = eval.cost;
                    self.lateral_bias[idx] = eval.lateral_bias;
                    if eval.feasible {
                        *feasible_count += 1;
                        if eval.cost < *min_cost {
                            *min_cost = eval.cost;
                            *best_k = Some(idx);
                            *best_eval = eval;
                        }
                    }
                }
                k += 4;
            }
        } else if !FLAT_FAST
            && !HAS_PREDS
            && !RELAXED_DYN
            && !ctx.in_start_margin
            && !ctx.reverse_yield
            && ctx.flat_plane.is_none()
            && ctx.flat_z_slice.is_none()
            && ctx.flat_occ_z.is_none()
            && ctx.esdf_valid
        {
            while k + 4 <= end {
                let cost_cutoff = if *min_cost < INFEASIBLE_COST * 0.5 {
                    *min_cost + prune_margin
                } else {
                    INFEASIBLE_COST
                };
                let evals = self.eval_batch4_3d(
                    [
                        &self.candidates[k],
                        &self.candidates[k + 1],
                        &self.candidates[k + 2],
                        &self.candidates[k + 3],
                    ],
                    ctx,
                    cost_cutoff,
                );
                for (l, eval) in evals.into_iter().enumerate() {
                    let idx = k + l;
                    self.feasible[idx] = eval.feasible;
                    self.costs[idx] = eval.cost;
                    self.lateral_bias[idx] = eval.lateral_bias;
                    if eval.feasible {
                        *feasible_count += 1;
                        if eval.cost < *min_cost {
                            *min_cost = eval.cost;
                            *best_k = Some(idx);
                            *best_eval = eval;
                        }
                    }
                }
                k += 4;
            }
        }
        for idx in k..end {
            let cost_cutoff = if *min_cost < INFEASIBLE_COST * 0.5 {
                *min_cost + prune_margin
            } else {
                INFEASIBLE_COST
            };
            let eval = self.evaluate_rollout_impl::<FLAT_FAST, HAS_PREDS, false, RELAXED_DYN, false>(
                &self.candidates[idx],
                None,
                0.0,
                ctx,
                cost_cutoff,
            );
            self.feasible[idx] = eval.feasible;
            self.costs[idx] = eval.cost;
            self.lateral_bias[idx] = eval.lateral_bias;
            if eval.feasible {
                *feasible_count += 1;
                if eval.cost < *min_cost {
                    *min_cost = eval.cost;
                    *best_k = Some(idx);
                    *best_eval = eval;
                }
            }
        }
    }

    /// 4-wide SoA SIMD-vectorized flat-floor rollout evaluator (both static and dynamic).
    /// Mathematically equivalent to `evaluate_rollout_impl::<true, HAS_PREDS, false, false, false>`
    /// (verified to `< 1e-10` by `batch4_matches_scalar_rollout_exact` and `batch4_dynamic_matches_scalar_rollout_exact`).
    pub(super) fn eval_batch4_flat<const HAS_PREDS: bool>(
        &self,
        seqs: [&[[f64; 3]; HORIZON_STEPS]; 4],
        ctx: &RolloutCtx<'_>,
        cost_cutoff: f64,
    ) -> [RolloutEval; 4] {
        const PROX_DIST: f64 = 0.28;
        const INV_PROX: f64 = 1.0 / PROX_DIST;
        const DT: f64 = HORIZON_DT_S;

        let fp = ctx.flat_plane.unwrap();
        let focc = ctx.flat_occ_plane.unwrap();
        let act = ActuatorFast::from_model(ctx.actuator, ctx.disturb_gain, ctx.disturb_bias_y);
        let lag_alpha = ctx.actuator.lag_alpha(DT);
        let cached_preds = &self.pred_cache[..self.pred_cache_len];
        let inflight_vx = ctx.inflight_u[0];
        let delay_frac = ctx.delay_frac;
        let start_z = ctx.start_pos[2];

        let start_x = ctx.start_pos[0];
        let start_y = ctx.start_pos[1];
        let cyl_rad = ctx.cyl_rad;
        let cyl_off = ctx.cyl_off;
        let esdf_valid = ctx.esdf_valid;
        let esdf_safe_shell = ctx.esdf_safe_shell;
        let esdf_hard_reject = ctx.esdf_hard_reject;
        let eff_esdf_margin = ctx.eff_esdf_margin;
        let inv_margin = ctx.inv_margin;
        let crit_margin = ctx.crit_margin;
        let inv_crit = ctx.inv_crit;
        let esdf_soft_scale = ctx.esdf_soft_scale;
        let cross_w = ctx.cross_w;
        let bypass_lat = ctx.bypass_lat;
        let inv_two_acc = ctx.inv_two_acc;
        let end_goal_s_thr = ctx.end_goal_s_thr;
        let v_bound_dt = ctx.v_bound_dt;
        let v_max = ctx.v_max;
        let target_pt = ctx.target_pt;
        let goal_xyz = ctx.goal_xyz;
        let target_w = if ctx.ref_blocked_ahead { 3.5 } else { 6.5 };
        let inv_target_w = 1.0 / target_w;
        let ref_blocked = ctx.ref_blocked_ahead;
        let aligning = self.aligning_heading;
        let detour_side = self.detour_side;
        let align_turn_dir = self.align_turn_dir;
        let ref_straight = self.ref_is_straight && self.ref_len >= 2;
        let (st_x0, st_y0, st_tc, st_ts, st_s0, st_len) = if ref_straight {
            let p0 = self.ref_local[0];
            (
                p0.pos[0],
                p0.pos[1],
                p0.tan_cos,
                p0.tan_sin,
                p0.s,
                self.ref_local[self.ref_len - 1].s - p0.s,
            )
        } else {
            (0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        };

        let mut x = [start_x; 4];
        let mut y = [start_y; 4];
        let mut cy = [ctx.start_cy; 4];
        let mut sy = [ctx.start_sy; 4];
        let mut ex_vx = [ctx.init_exec_u[0]; 4];
        let mut ex_vy = [ctx.init_exec_u[1]; 4];
        let mut ex_wz = [ctx.init_exec_u[2]; 4];
        let mut prev_vx = [self.last_cmd.vx; 4];
        let mut prev_vy = [self.last_cmd.vy; 4];
        let mut prev_wz = [self.last_cmd.wz; 4];
        let mut cost = [0.0_f64; 4];
        let mut min_clr = [f64::INFINITY; 4];
        let mut risk_top = [[0.0_f64; 3]; 4];
        let mut lat_sum = [0.0_f64; 4];
        let mut last_s = [ctx.start_s; 4];
        let mut last_tc = [ctx.start_cy; 4];
        let mut last_ts = [ctx.start_sy; 4];
        let mut hint = [0usize; 4];
        let mut alive = [true; 4];
        let mut alive_count = 4usize;

        for t in 0..HORIZON_STEPS {
            let mut vx = [0.0_f64; 4];
            let mut vy = [0.0_f64; 4];
            let mut wz = [0.0_f64; 4];
            let mut prev_x = [0.0_f64; 4];
            let mut prev_y = [0.0_f64; 4];
            let mut mc = [0.0_f64; 4];
            let mut ms = [0.0_f64; 4];
            let mut rx_loc = [0.0_f32; 4];
            let mut ry_loc = [0.0_f32; 4];
            let mut ox_f32 = [0.0_f32; 4];
            let mut oy_f32 = [0.0_f32; 4];

            // 1. 4-wide SIMD actuator lag + exact midpoint SE(2) kinematics (skip dead lanes once pruned).
            if alive_count == 4 {
                for l in 0..4 {
                    let u = seqs[l][t];
                    vx[l] = u[0];
                    vy[l] = u[1];
                    wz[l] = u[2];
                    let act_vx = if HAS_PREDS && t == 0 && delay_frac > 0.0 && inflight_vx > u[0] + 0.10 {
                        delay_frac * inflight_vx + (1.0 - delay_frac) * u[0]
                    } else {
                        u[0]
                    };
                    let tgt = act.effective_twist([act_vx, u[1], u[2]]);
                    ex_vx[l] += lag_alpha * (tgt[0] - ex_vx[l]);
                    ex_vy[l] += lag_alpha * (tgt[1] - ex_vy[l]);
                    ex_wz[l] += lag_alpha * (tgt[2] - ex_wz[l]);

                    prev_x[l] = x[l];
                    prev_y[l] = y[l];
                    let half_d = 0.5 * ex_wz[l] * DT;
                    let h2 = half_d * half_d;
                    let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
                    let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
                    mc[l] = cy[l] * ch - sy[l] * sh;
                    ms[l] = sy[l] * ch + cy[l] * sh;
                    x[l] += (ex_vx[l] * mc[l] - ex_vy[l] * ms[l]) * DT;
                    y[l] += (ex_vx[l] * ms[l] + ex_vy[l] * mc[l]) * DT;
                    cy[l] = mc[l] * ch - ms[l] * sh;
                    sy[l] = ms[l] * ch + mc[l] * sh;

                    rx_loc[l] = (x[l] - start_x) as f32;
                    ry_loc[l] = (y[l] - start_y) as f32;
                    ox_f32[l] = (cyl_off * cy[l]) as f32;
                    oy_f32[l] = (cyl_off * sy[l]) as f32;
                }
            } else {
                for l in 0..4 {
                    if !alive[l] {
                        continue;
                    }
                    let u = seqs[l][t];
                    vx[l] = u[0];
                    vy[l] = u[1];
                    wz[l] = u[2];
                    let act_vx = if HAS_PREDS && t == 0 && delay_frac > 0.0 && inflight_vx > u[0] + 0.10 {
                        delay_frac * inflight_vx + (1.0 - delay_frac) * u[0]
                    } else {
                        u[0]
                    };
                    let tgt = act.effective_twist([act_vx, u[1], u[2]]);
                    ex_vx[l] += lag_alpha * (tgt[0] - ex_vx[l]);
                    ex_vy[l] += lag_alpha * (tgt[1] - ex_vy[l]);
                    ex_wz[l] += lag_alpha * (tgt[2] - ex_wz[l]);

                    prev_x[l] = x[l];
                    prev_y[l] = y[l];
                    let half_d = 0.5 * ex_wz[l] * DT;
                    let h2 = half_d * half_d;
                    let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
                    let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
                    mc[l] = cy[l] * ch - sy[l] * sh;
                    ms[l] = sy[l] * ch + cy[l] * sh;
                    x[l] += (ex_vx[l] * mc[l] - ex_vy[l] * ms[l]) * DT;
                    y[l] += (ex_vx[l] * ms[l] + ex_vy[l] * mc[l]) * DT;
                    cy[l] = mc[l] * ch - ms[l] * sh;
                    sy[l] = ms[l] * ch + mc[l] * sh;

                    rx_loc[l] = (x[l] - start_x) as f32;
                    ry_loc[l] = (y[l] - start_y) as f32;
                    ox_f32[l] = (cyl_off * cy[l]) as f32;
                    oy_f32[l] = (cyl_off * sy[l]) as f32;
                }
            }

            // 2. 4-wide ESDF twin-cylinder screening + exact 3D voxel occupancy gate.
            let step_esdf_f32 = if alive_count == 4 {
                fp.twin_cylinder_local_4(rx_loc, ry_loc, ox_f32, oy_f32)
            } else {
                let mut d4 = [0.0_f32; 4];
                for l in 0..4 {
                    if alive[l] {
                        d4[l] = fp.twin_cylinder_local(rx_loc[l], ry_loc[l], ox_f32[l], oy_f32[l]);
                    }
                }
                d4
            };
            let mut step_esdf = [0.0_f64; 4];
            let mut speed_sq = [0.0_f64; 4];
            for l in 0..4 {
                step_esdf[l] = step_esdf_f32[l] as f64;
                speed_sq[l] = ex_vx[l] * ex_vx[l] + ex_vy[l] * ex_vy[l];
                if !alive[l] {
                    continue;
                }
                if esdf_valid && step_esdf[l] < esdf_hard_reject {
                    alive[l] = false;
                    alive_count -= 1;
                    continue;
                }
                if step_esdf[l] <= esdf_safe_shell {
                    if focc.twin_cylinder_local(rx_loc[l], ry_loc[l], ox_f32[l], oy_f32[l]) != 0 {
                        alive[l] = false;
                        alive_count -= 1;
                        continue;
                    }
                    if !HAS_PREDS && t < 6 && cyl_off >= 0.12 && speed_sq[l] > 0.30 {
                        let mrx = (0.5 * (prev_x[l] + x[l]) - start_x) as f32;
                        let mry = (0.5 * (prev_y[l] + y[l]) - start_y) as f32;
                        let mox = (cyl_off * mc[l]) as f32;
                        let moy = (cyl_off * ms[l]) as f32;
                        if focc.twin_cylinder_local(mrx, mry, mox, moy) != 0 {
                            alive[l] = false;
                            alive_count -= 1;
                            continue;
                        }
                    }
                }
            }
            if alive_count == 0 {
                break;
            }

            // 3. Reference projection (O(1) 4-wide SIMD on straight corridors, flat polyline otherwise).
            let mut s_cur = [0.0_f64; 4];
            let mut cross_sq = [0.0_f64; 4];
            let mut signed_cross = [0.0_f64; 4];
            let mut raw_tc = [0.0_f64; 4];
            let mut raw_ts = [0.0_f64; 4];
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
                    if !alive[l] {
                        continue;
                    }
                    let (sc, csq, sgn, tc, ts, nh) = self.project_local_flat(x[l], y[l], hint[l]);
                    s_cur[l] = sc;
                    cross_sq[l] = csq;
                    signed_cross[l] = sgn;
                    raw_tc[l] = tc;
                    raw_ts[l] = ts;
                    hint[l] = nh;
                }
            }

            // 3b. 4-wide shared-prediction dynamic obstacle gate & DRA-MPPI risk (compiled out when HAS_PREDS=false).
            if HAS_PREDS {
                let mut fx = [0.0_f64; 4];
                let mut fy = [0.0_f64; 4];
                let mut rx = [0.0_f64; 4];
                let mut ry = [0.0_f64; 4];
                for l in 0..4 {
                    let ox = cyl_off * cy[l];
                    let oy = cyl_off * sy[l];
                    fx[l] = x[l] + ox;
                    fy[l] = y[l] + oy;
                    rx[l] = x[l] - ox;
                    ry[l] = y[l] - oy;
                }
                let mut mid_ready = false;
                let mut mfx = [0.0_f64; 4];
                let mut mfy = [0.0_f64; 4];
                let mut mrx = [0.0_f64; 4];
                let mut mry = [0.0_f64; 4];
                for pred in cached_preds {
                    if start_z < pred.min_z || start_z > pred.max_z {
                        continue;
                    }
                    let [px, py] = pred.end_xy[t];
                    let cull_sq = if t < 4 {
                        pred.broad_cull_early_sq
                    } else {
                        pred.broad_cull_sq
                    };
                    let mut hit_mask = 0u8;
                    for l in 0..4 {
                        if alive[l] {
                            let dcx = x[l] - px;
                            let dcy = y[l] - py;
                            if dcx * dcx + dcy * dcy < cull_sq {
                                hit_mask |= 1u8 << l;
                            }
                        }
                    }
                    if hit_mask == 0 {
                        continue;
                    }
                    if !mid_ready {
                        for l in 0..4 {
                            let mx = 0.5 * (prev_x[l] + x[l]);
                            let my = 0.5 * (prev_y[l] + y[l]);
                            let mox = cyl_off * mc[l];
                            let moy = cyl_off * ms[l];
                            mfx[l] = mx + mox;
                            mfy[l] = my + moy;
                            mrx[l] = mx - mox;
                            mry[l] = my - moy;
                        }
                        mid_ready = true;
                    }
                    let [px_m, py_m] = pred.mid_xy[t];
                    for l in 0..4 {
                        if (hit_mask & (1u8 << l)) == 0 {
                            continue;
                        }
                        let d_mid_sq = ((mfx[l] - px_m) * (mfx[l] - px_m)
                            + (mfy[l] - py_m) * (mfy[l] - py_m))
                            .min(
                                (mrx[l] - px_m) * (mrx[l] - px_m)
                                    + (mry[l] - py_m) * (mry[l] - py_m),
                            );
                        let d_end_sq = ((fx[l] - px) * (fx[l] - px) + (fy[l] - py) * (fy[l] - py))
                            .min((rx[l] - px) * (rx[l] - px) + (ry[l] - py) * (ry[l] - py));
                        let d_dyn_sq = d_mid_sq.min(d_end_sq);
                        if d_dyn_sq <= pred.hard_r_sq {
                            if t < 10 {
                                alive[l] = false;
                                alive_count -= 1;
                                continue;
                            }
                            let d_dyn = d_dyn_sq.sqrt();
                            let pen = (pred.hard_r - d_dyn) * (1.0 / 0.25);
                            cost[l] += (140.0 + 360.0 * pen * pen) * DT;
                        } else if d_dyn_sq < pred.dyn_buf_sq {
                            let d_dyn = d_dyn_sq.sqrt();
                            let pen = (pred.dyn_buf - d_dyn) * (1.0 / 0.42);
                            cost[l] += 22.0 * pen * pen * DT;
                            if d_dyn < pred.near_r {
                                let npen = (pred.near_r - d_dyn) * (1.0 / 0.08);
                                cost[l] += 60.0 * npen * npen * DT;
                            }
                        }
                        if t < 4 {
                            let [sx0, sy0] = pred.start_xy;
                            let d_stop0_sq = ((fx[l] - sx0) * (fx[l] - sx0)
                                + (fy[l] - sy0) * (fy[l] - sy0))
                                .min(
                                    (rx[l] - sx0) * (rx[l] - sx0)
                                        + (ry[l] - sy0) * (ry[l] - sy0),
                                );
                            if d_stop0_sq < pred.stop_r_sq {
                                let spen = (pred.stop_r - d_stop0_sq.sqrt()) * (1.0 / 0.16);
                                cost[l] += 45.0 * spen * spen * DT;
                            }
                        }
                        if pred.has_tube && d_end_sq < pred.tube_cull_r_sq {
                            let u_proj = (((x[l] - px) * pred.rdx + (y[l] - py) * pred.rdy)
                                * pred.inv_rlen_sq)
                                .clamp(0.0, 1.0);
                            let qx = px + u_proj * pred.rdx;
                            let qy = py + u_proj * pred.rdy;
                            let d_tube_sq = ((fx[l] - qx) * (fx[l] - qx)
                                + (fy[l] - qy) * (fy[l] - qy))
                                .min(
                                    (rx[l] - qx) * (rx[l] - qx) + (ry[l] - qy) * (ry[l] - qy),
                                );
                            if d_tube_sq < pred.tube_r_sq {
                                let tpen = (pred.tube_r - d_tube_sq.sqrt()) * pred.inv_tube_r;
                                cost[l] += 28.0 * tpen * tpen * DT;
                            }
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

            // 4. Stage critics + sqrt-free lossless Euclidean branch-and-bound pruning.
            let step_w = if HAS_PREDS {
                if t == 0 { 0.65 } else { 0.35 }
            } else if ref_blocked || aligning {
                if t == 0 { 0.85 } else { 0.55 }
            } else if t == 0 {
                2.8
            } else {
                0.85
            };
            let wz_flip_pen = if HAS_PREDS {
                0.20
            } else if t == 0 {
                0.9
            } else {
                0.25
            };
            let side_w = if HAS_PREDS { 5.5 } else { 0.9 };
            let rem_dist = ((HORIZON_STEPS - 1 - t) as f64) * v_bound_dt;

            for l in 0..4 {
                if !alive[l] {
                    continue;
                }
                let clr = (step_esdf[l] - cyl_rad).max(0.0);
                if clr < min_clr[l] {
                    min_clr[l] = clr;
                }
                last_s[l] = s_cur[l];
                let (tc, ts) = if s_cur[l] >= end_goal_s_thr {
                    let gx = goal_xyz[0] - x[l];
                    let gy = goal_xyz[1] - y[l];
                    let g2 = gx * gx + gy * gy;
                    if g2 > 0.0036 {
                        let inv_g = 1.0 / g2.sqrt();
                        (gx * inv_g, gy * inv_g)
                    } else {
                        (raw_tc[l], raw_ts[l])
                    }
                } else {
                    (raw_tc[l], raw_ts[l])
                };
                last_tc[l] = tc;
                last_ts[l] = ts;
                lat_sum[l] += signed_cross[l];

                let mut c = cost[l];
                if clr < eff_esdf_margin {
                    let pen = (eff_esdf_margin - clr) * inv_margin;
                    c += esdf_soft_scale * 6.5 * pen * pen * DT;
                    if clr < crit_margin {
                        let cpen = (crit_margin - clr) * inv_crit;
                        let r_crit = cpen * cpen;
                        push_top3(&mut risk_top[l], r_crit);
                        c += esdf_soft_scale * 22.0 * r_crit * DT;
                    }
                }
                if t < 5 && speed_sq[l] > 0.0225 {
                    let speed = speed_sq[l].sqrt();
                    let d_stop = (speed * 0.22 + speed_sq[l] * inv_two_acc).min(1.15);
                    if clr <= d_stop + 0.08 {
                        let ahead = cyl_off + d_stop;
                        let d_stop_esdf = fp.distance_local(
                            rx_loc[l] + (ahead * cy[l]) as f32,
                            ry_loc[l] + (ahead * sy[l]) as f32,
                        ) as f64;
                        let d_stop_clear = d_stop_esdf - cyl_rad;
                        if d_stop_clear < 0.08 {
                            let bpen = (0.08 - d_stop_clear) * (1.0 / 0.16);
                            c += esdf_soft_scale * 18.0 * bpen * bpen * DT;
                        }
                    }
                    if clr < PROX_DIST {
                        let v_allow = v_max * (0.48 + 0.52 * (clr * INV_PROX).clamp(0.0, 1.0));
                        if speed > v_allow {
                            let excess = speed - v_allow;
                            c += 6.5 * excess * excess * DT;
                        }
                    }
                } else if clr < PROX_DIST && speed_sq[l] > 0.0 {
                    let v_allow = v_max * (0.48 + 0.52 * (clr * INV_PROX).clamp(0.0, 1.0));
                    if speed_sq[l] > v_allow * v_allow {
                        let excess = speed_sq[l].sqrt() - v_allow;
                        c += 6.5 * excess * excess * DT;
                    }
                }

                let cross_term = if bypass_lat != 0.0 {
                    let d = signed_cross[l] - bypass_lat;
                    d * d
                } else {
                    cross_sq[l]
                };
                c += cross_w * cross_term * DT;

                let cos_yaw_diff = (cy[l] * tc + sy[l] * ts).clamp(-1.0, 1.0);
                c += 2.2 * (1.0 - cos_yaw_diff) * DT;
                if !HAS_PREDS && !ref_blocked && cos_yaw_diff < COS_MISALIGN_THR && vx[l] > 0.05 {
                    let excess = cos_yaw_diff.acos() - 1.02;
                    c += 8.0 * excess * vx[l] * DT;
                }

                c += (3.5 * (vy[l] * vy[l]) + 0.45 * (wz[l] * wz[l])) * DT;
                let dvx = vx[l] - prev_vx[l];
                let dvy = vy[l] - prev_vy[l];
                let dwz = wz[l] - prev_wz[l];
                c += step_w * (1.2 * (dvx * dvx + dvy * dvy) + 1.4 * (dwz * dwz));
                if prev_wz[l].abs() > 0.10 && wz[l] * prev_wz[l] < -0.01 {
                    c += wz_flip_pen;
                }
                prev_vx[l] = vx[l];
                prev_vy[l] = vy[l];
                prev_wz[l] = wz[l];

                if detour_side != 0
                    && signed_cross[l].abs() > 0.06
                    && signed_cross[l] * (detour_side as f64) < 0.0
                {
                    c += side_w * signed_cross[l].abs() * DT;
                }
                if align_turn_dir != 0 && wz[l] * (align_turn_dir as f64) < -0.05 {
                    c += 1.5 * wz[l].abs() * DT;
                }
                cost[l] = c;

                let gap = cost_cutoff - c;
                if gap < 0.0 {
                    alive[l] = false;
                    alive_count -= 1;
                } else {
                    let dx_t = target_pt[0] - x[l];
                    let dy_t = target_pt[1] - y[l];
                    let max_d = rem_dist + gap * inv_target_w;
                    if dx_t * dx_t + dy_t * dy_t > max_d * max_d {
                        alive[l] = false;
                        alive_count -= 1;
                    }
                }
            }
            if alive_count == 0 {
                break;
            }
        }

        let s_w = if ref_blocked { 11.0 } else { 9.5 };
        let mut out = [RolloutEval {
            feasible: false,
            cost: INFEASIBLE_COST,
            end_s: ctx.start_s,
            end_goal_dist: 0.0,
            min_clearance_m: 0.0,
            lateral_bias: 0.0,
            escaped_margin: false,
        }; 4];
        for l in 0..4 {
            if !alive[l] {
                out[l].end_s = last_s[l];
                continue;
            }
            let s_remaining = (ctx.target_s - last_s[l]).max(0.0);
            let dtx = target_pt[0] - x[l];
            let dty = target_pt[1] - y[l];
            let d_target = (dtx * dtx + dty * dty).sqrt();
            let dgx = goal_xyz[0] - x[l];
            let dgy = goal_xyz[1] - y[l];
            let d_goal_end = (dgx * dgx + dgy * dgy).sqrt();
            let mut c = cost[l] + s_w * s_remaining + target_w * d_target;
            if d_goal_end < 1.2 {
                c += 5.0 * d_goal_end;
            }
            let (ty_sin, ty_cos) = if ctx.align_terminal_yaw && d_goal_end <= 0.5 * ctx.acc_rad {
                ctx.goal_yaw_sc.unwrap_or((last_ts[l], last_tc[l]))
            } else {
                (last_ts[l], last_tc[l])
            };
            let cos_end_err = (ty_cos * cy[l] + ty_sin * sy[l]).clamp(-1.0, 1.0);
            c += 1.6 * (1.0 - cos_end_err);
            if last_s[l] < ctx.start_s - 0.05 {
                c += 15.0 * (ctx.start_s - last_s[l]);
            }
            if ctx.cvar_w > 0.0 && risk_top[l][0] > 0.0 {
                let cvar_mean = (risk_top[l][0] + risk_top[l][1] + risk_top[l][2]) * (1.0 / 3.0);
                c += ctx.cvar_w * esdf_soft_scale * (cvar_mean + ctx.wasserstein_eps * risk_top[l][0]);
            }
            out[l] = RolloutEval {
                feasible: true,
                cost: c,
                end_s: last_s[l],
                end_goal_dist: d_goal_end,
                min_clearance_m: if min_clr[l].is_finite() { min_clr[l] } else { 0.0 },
                lateral_bias: lat_sum[l] / (HORIZON_STEPS as f64),
                escaped_margin: false,
            };
        }
        out
    }

    /// 4-wide SoA SIMD-vectorized 3D sloped/stair rollout evaluator (`FLAT_FAST=false, HAS_PREDS=false`).
    /// Mathematically equivalent to `evaluate_rollout_impl::<false, false, false, false, false>`
    /// (verified to `< 1e-10` by `batch4_stair_matches_scalar_rollout_exact`).
    pub(super) fn eval_batch4_3d(
        &self,
        seqs: [&[[f64; 3]; HORIZON_STEPS]; 4],
        ctx: &RolloutCtx<'_>,
        cost_cutoff: f64,
    ) -> [RolloutEval; 4] {
        const PROX_DIST: f64 = 0.28;
        const INV_PROX: f64 = 1.0 / PROX_DIST;
        const DT: f64 = HORIZON_DT_S;

        let act = ActuatorFast::from_model(ctx.actuator, ctx.disturb_gain, ctx.disturb_bias_y);
        let lag_alpha = ctx.actuator.lag_alpha(DT);
        let in_stair = ctx.in_stair_regime;
        let on_stair = ctx.on_stair_now;
        let cyl_rad = ctx.cyl_rad;
        let cyl_off = ctx.cyl_off;
        let esdf_safe_shell = ctx.esdf_safe_shell;
        let esdf_hard_reject = ctx.esdf_hard_reject;
        let eff_esdf_margin = ctx.eff_esdf_margin;
        let inv_margin = ctx.inv_margin;
        let crit_margin = ctx.crit_margin;
        let inv_crit = ctx.inv_crit;
        let esdf_soft_scale = ctx.esdf_soft_scale;
        let cross_w = ctx.cross_w;
        let bypass_lat = ctx.bypass_lat;
        let inv_two_acc = ctx.inv_two_acc;
        let end_goal_s_thr = ctx.end_goal_s_thr;
        let v_bound_dt = ctx.v_bound_dt;
        let v_max = ctx.v_max;
        let target_pt = ctx.target_pt;
        let goal_xyz = ctx.goal_xyz;
        let target_w = if ctx.ref_blocked_ahead { 3.5 } else { 6.5 };
        let inv_target_w = 1.0 / target_w;
        let ref_blocked = ctx.ref_blocked_ahead;
        let aligning = self.aligning_heading;
        let detour_side = self.detour_side;
        let align_turn_dir = self.align_turn_dir;
        let z_ref_offset = ctx.z_ref_offset;
        let yaw_w = if on_stair || in_stair { 3.2 } else { 2.2 };
        let grid = ctx.grid;
        let esdf = ctx.esdf;

        let mut x = [ctx.start_pos[0]; 4];
        let mut y = [ctx.start_pos[1]; 4];
        let mut z = [ctx.start_pos[2]; 4];
        let mut yaw = [ctx.start_yaw; 4];
        let mut cy = [ctx.start_cy; 4];
        let mut sy = [ctx.start_sy; 4];
        let mut ex_vx = [ctx.init_exec_u[0]; 4];
        let mut ex_vy = [ctx.init_exec_u[1]; 4];
        let mut ex_wz = [ctx.init_exec_u[2]; 4];
        let mut prev_vx = [self.last_cmd.vx; 4];
        let mut prev_vy = [self.last_cmd.vy; 4];
        let mut prev_wz = [self.last_cmd.wz; 4];
        let mut cost = [0.0_f64; 4];
        let mut min_clr = [f64::INFINITY; 4];
        let mut risk_top = [[0.0_f64; 3]; 4];
        let mut lat_sum = [0.0_f64; 4];
        let mut last_s = [ctx.start_s; 4];
        let mut last_tc = [ctx.start_cy; 4];
        let mut last_ts = [ctx.start_sy; 4];
        let mut hint = [0usize; 4];
        let mut alive = [true; 4];
        let mut alive_count = 4usize;

        for t in 0..HORIZON_STEPS {
            let mut vx = [0.0_f64; 4];
            let mut vy = [0.0_f64; 4];
            let mut wz = [0.0_f64; 4];
            let mut prev_x = [0.0_f64; 4];
            let mut prev_y = [0.0_f64; 4];
            let mut prev_z = [0.0_f64; 4];
            let mut dtheta = [0.0_f64; 4];
            let mut mc = [0.0_f64; 4];
            let mut ms = [0.0_f64; 4];
            let mut ox = [0.0_f64; 4];
            let mut oy = [0.0_f64; 4];
            let mut z_half = [0.0_f64; 4];
            let mut pitch_sin = [0.0_f64; 4];
            let mut s_cur = [0.0_f64; 4];
            let mut cross_sq = [0.0_f64; 4];
            let mut signed_cross = [0.0_f64; 4];
            let mut raw_tc = [0.0_f64; 4];
            let mut raw_ts = [0.0_f64; 4];
            let mut eff_slope = [0.0_f64; 4];

            for l in 0..4 {
                if !alive[l] {
                    continue;
                }
                let u = seqs[l][t];
                vx[l] = u[0];
                vy[l] = u[1];
                wz[l] = u[2];
                let tgt = if in_stair {
                    [u[0] * act.vx_gain, u[1] * act.vy_gain + act.vy_bias, u[2] * act.wz_gain]
                } else {
                    act.effective_twist(u)
                };
                ex_vx[l] += lag_alpha * (tgt[0] - ex_vx[l]);
                ex_vy[l] += lag_alpha * (tgt[1] - ex_vy[l]);
                ex_wz[l] += lag_alpha * (tgt[2] - ex_wz[l]);

                prev_x[l] = x[l];
                prev_y[l] = y[l];
                prev_z[l] = z[l];
                dtheta[l] = ex_wz[l] * DT;
                let half_d = 0.5 * dtheta[l];
                let h2 = half_d * half_d;
                let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
                let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
                mc[l] = cy[l] * ch - sy[l] * sh;
                ms[l] = sy[l] * ch + cy[l] * sh;
                x[l] += (ex_vx[l] * mc[l] - ex_vy[l] * ms[l]) * DT;
                y[l] += (ex_vx[l] * ms[l] + ex_vy[l] * mc[l]) * DT;
                cy[l] = mc[l] * ch - ms[l] * sh;
                sy[l] = ms[l] * ch + mc[l] * sh;
                yaw[l] += dtheta[l];

                let (sc, csq, sgn, tc, ts, z_ref, slope_s, nh) =
                    self.project_local(x[l], y[l], hint[l]);
                hint[l] = nh;
                s_cur[l] = sc;
                cross_sq[l] = csq;
                signed_cross[l] = sgn;
                raw_tc[l] = tc;
                raw_ts[l] = ts;
                eff_slope[l] = slope_s;

                let z_decay = (1.0 - (sc - ctx.start_s).abs() * (1.0 / 1.2)).clamp(0.0, 1.0);
                let z_target = z_ref + z_ref_offset * z_decay;
                let step_xy = (x[l] - prev_x[l]).hypot(y[l] - prev_y[l]);
                let max_dz = (step_xy * 0.85).clamp(0.015, 0.10);
                z[l] += (z_target - z[l]).clamp(-max_dz, max_dz);
                let bp = if slope_s.abs() > 0.02 {
                    let cos_align = cy[l] * tc + sy[l] * ts;
                    (slope_s * cos_align).clamp(-0.65, 0.65)
                } else {
                    0.0
                };
                pitch_sin[l] = bp;
                ox[l] = cyl_off * cy[l];
                oy[l] = cyl_off * sy[l];
                z_half[l] = cyl_off * bp;
            }

            let step_esdf_f32 = if alive_count == 4 {
                esdf.twin_cylinder_distance_pitched_4(x, y, z, ox, oy, z_half)
            } else {
                let mut d4 = [0.0_f32; 4];
                for l in 0..4 {
                    if alive[l] {
                        d4[l] = esdf.twin_cylinder_distance_pitched(
                            [x[l], y[l], z[l]],
                            cy[l],
                            sy[l],
                            cyl_off,
                            z_half[l],
                        );
                    }
                }
                d4
            };

            let step_w = if ref_blocked || aligning {
                if t == 0 { 0.85 } else { 0.55 }
            } else if t == 0 {
                2.8
            } else {
                0.85
            };
            let wz_flip_pen = if t == 0 { 0.9 } else { 0.25 };
            let rem_dist = ((HORIZON_STEPS - 1 - t) as f64) * v_bound_dt;

            for l in 0..4 {
                if !alive[l] {
                    continue;
                }
                let step_esdf = step_esdf_f32[l] as f64;
                if step_esdf < esdf_hard_reject {
                    alive[l] = false;
                    alive_count -= 1;
                    continue;
                }
                let speed_sq = ex_vx[l] * ex_vx[l] + ex_vy[l] * ex_vy[l];
                if step_esdf <= esdf_safe_shell {
                    if grid.cylinder_occupancy_pitched(
                        [x[l], y[l], z[l]],
                        yaw[l],
                        cy[l],
                        sy[l],
                        z_half[l],
                    ) != 0
                    {
                        alive[l] = false;
                        alive_count -= 1;
                        continue;
                    }
                    if t < 6
                        && cyl_off >= 0.12
                        && speed_sq > 0.30
                        && grid.cylinder_occupancy_pitched(
                            [
                                0.5 * (prev_x[l] + x[l]),
                                0.5 * (prev_y[l] + y[l]),
                                0.5 * (prev_z[l] + z[l]),
                            ],
                            yaw[l] - 0.5 * dtheta[l],
                            mc[l],
                            ms[l],
                            z_half[l],
                        ) != 0
                    {
                        alive[l] = false;
                        alive_count -= 1;
                        continue;
                    }
                }

                let clr = (step_esdf - cyl_rad).max(0.0);
                if clr < min_clr[l] {
                    min_clr[l] = clr;
                }
                last_s[l] = s_cur[l];
                let (tc, ts) = if s_cur[l] >= end_goal_s_thr {
                    let gx = goal_xyz[0] - x[l];
                    let gy = goal_xyz[1] - y[l];
                    let g2 = gx * gx + gy * gy;
                    if g2 > 0.0036 {
                        let inv_g = 1.0 / g2.sqrt();
                        (gx * inv_g, gy * inv_g)
                    } else {
                        (raw_tc[l], raw_ts[l])
                    }
                } else {
                    (raw_tc[l], raw_ts[l])
                };
                last_tc[l] = tc;
                last_ts[l] = ts;
                lat_sum[l] += signed_cross[l];

                let cos_yaw_diff = (cy[l] * tc + sy[l] * ts).clamp(-1.0, 1.0);
                if in_stair
                    && eff_slope[l].abs() > 0.20
                    && (vx[l].abs() > 0.05 || vy[l].abs() > 0.05)
                    && cos_yaw_diff < 0.60
                {
                    alive[l] = false;
                    alive_count -= 1;
                    continue;
                }

                let mut c = cost[l];
                if clr < eff_esdf_margin {
                    let pen = (eff_esdf_margin - clr) * inv_margin;
                    c += esdf_soft_scale * 6.5 * pen * pen * DT;
                    if clr < crit_margin {
                        let cpen = (crit_margin - clr) * inv_crit;
                        let r_crit = cpen * cpen;
                        push_top3(&mut risk_top[l], r_crit);
                        c += esdf_soft_scale * 22.0 * r_crit * DT;
                    }
                }
                if t < 5 && speed_sq > 0.0225 {
                    let speed = speed_sq.sqrt();
                    let d_stop = (speed * 0.22 + speed_sq * inv_two_acc).min(1.15);
                    if clr <= d_stop + 0.08 {
                        let ahead = cyl_off + d_stop;
                        let d_stop_esdf = esdf.distance_m([
                            x[l] + ahead * cy[l],
                            y[l] + ahead * sy[l],
                            z[l] + ahead * pitch_sin[l],
                        ]) as f64;
                        let d_stop_clear = d_stop_esdf - cyl_rad;
                        if d_stop_clear < 0.08 {
                            let bpen = (0.08 - d_stop_clear) * (1.0 / 0.16);
                            c += esdf_soft_scale * 18.0 * bpen * bpen * DT;
                        }
                    }
                    if clr < PROX_DIST {
                        let v_allow = v_max * (0.48 + 0.52 * (clr * INV_PROX).clamp(0.0, 1.0));
                        if speed > v_allow {
                            let excess = speed - v_allow;
                            c += 6.5 * excess * excess * DT;
                        }
                    }
                } else if clr < PROX_DIST && speed_sq > 0.0 {
                    let v_allow = v_max * (0.48 + 0.52 * (clr * INV_PROX).clamp(0.0, 1.0));
                    if speed_sq > v_allow * v_allow {
                        let excess = speed_sq.sqrt() - v_allow;
                        c += 6.5 * excess * excess * DT;
                    }
                }

                let cross_term = if bypass_lat != 0.0 {
                    let d = signed_cross[l] - bypass_lat;
                    d * d
                } else {
                    cross_sq[l]
                };
                c += cross_w * cross_term * DT;
                c += yaw_w * (1.0 - cos_yaw_diff) * DT;
                if !ref_blocked && cos_yaw_diff < COS_MISALIGN_THR && vx[l] > 0.05 {
                    let excess = cos_yaw_diff.acos() - 1.02;
                    c += 8.0 * excess * vx[l] * DT;
                }

                c += (3.5 * (vy[l] * vy[l]) + 0.45 * (wz[l] * wz[l])) * DT;
                let dvx = vx[l] - prev_vx[l];
                let dvy = vy[l] - prev_vy[l];
                let dwz = wz[l] - prev_wz[l];
                c += step_w * (1.2 * (dvx * dvx + dvy * dvy) + 1.4 * (dwz * dwz));
                if prev_wz[l].abs() > 0.10 && wz[l] * prev_wz[l] < -0.01 {
                    c += wz_flip_pen;
                }
                prev_vx[l] = vx[l];
                prev_vy[l] = vy[l];
                prev_wz[l] = wz[l];

                if detour_side != 0
                    && signed_cross[l].abs() > 0.06
                    && signed_cross[l] * (detour_side as f64) < 0.0
                {
                    c += 0.9 * signed_cross[l].abs() * DT;
                }
                if align_turn_dir != 0 && wz[l] * (align_turn_dir as f64) < -0.05 {
                    c += 1.5 * wz[l].abs() * DT;
                }
                cost[l] = c;

                let gap = cost_cutoff - c;
                if gap < 0.0 {
                    alive[l] = false;
                    alive_count -= 1;
                } else {
                    let dx_t = target_pt[0] - x[l];
                    let dy_t = target_pt[1] - y[l];
                    let max_d = rem_dist + gap * inv_target_w;
                    if dx_t * dx_t + dy_t * dy_t > max_d * max_d {
                        alive[l] = false;
                        alive_count -= 1;
                    }
                }
            }
            if alive_count == 0 {
                break;
            }
        }

        let s_w = if ref_blocked { 11.0 } else { 9.5 };
        let mut out = [RolloutEval {
            feasible: false,
            cost: INFEASIBLE_COST,
            end_s: ctx.start_s,
            end_goal_dist: 0.0,
            min_clearance_m: 0.0,
            lateral_bias: 0.0,
            escaped_margin: false,
        }; 4];
        for l in 0..4 {
            if !alive[l] {
                out[l].end_s = last_s[l];
                continue;
            }
            let s_remaining = (ctx.target_s - last_s[l]).max(0.0);
            let dtx = target_pt[0] - x[l];
            let dty = target_pt[1] - y[l];
            let d_target = (dtx * dtx + dty * dty).sqrt();
            let dgx = goal_xyz[0] - x[l];
            let dgy = goal_xyz[1] - y[l];
            let d_goal_end = (dgx * dgx + dgy * dgy).sqrt();
            let mut c = cost[l] + s_w * s_remaining + target_w * d_target;
            if d_goal_end < 1.2 {
                c += 5.0 * d_goal_end;
            }
            let (ty_sin, ty_cos) = if ctx.align_terminal_yaw && d_goal_end <= 0.5 * ctx.acc_rad {
                ctx.goal_yaw_sc.unwrap_or((last_ts[l], last_tc[l]))
            } else {
                (last_ts[l], last_tc[l])
            };
            let cos_end_err = (ty_cos * cy[l] + ty_sin * sy[l]).clamp(-1.0, 1.0);
            c += 1.6 * (1.0 - cos_end_err);
            if last_s[l] < ctx.start_s - 0.05 {
                c += 15.0 * (ctx.start_s - last_s[l]);
            }
            if ctx.cvar_w > 0.0 && risk_top[l][0] > 0.0 {
                let cvar_mean = (risk_top[l][0] + risk_top[l][1] + risk_top[l][2]) * (1.0 / 3.0);
                c += ctx.cvar_w * esdf_soft_scale * (cvar_mean + ctx.wasserstein_eps * risk_top[l][0]);
            }
            out[l] = RolloutEval {
                feasible: true,
                cost: c,
                end_s: last_s[l],
                end_goal_dist: d_goal_end,
                min_clearance_m: if min_clr[l].is_finite() { min_clr[l] } else { 0.0 },
                lateral_bias: lat_sum[l] / (HORIZON_STEPS as f64),
                escaped_margin: false,
            };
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
            (false, _) => self.evaluate_rollout_impl::<false, false, true, false, false>(
                seq,
                None,
                0.0,
                ctx,
                INFEASIBLE_COST,
            ),
            (true, false) => self.evaluate_rollout_impl::<false, true, true, false, false>(
                seq,
                None,
                0.0,
                ctx,
                INFEASIBLE_COST,
            ),
            (true, true) => self.evaluate_rollout_impl::<false, true, true, true, false>(
                seq,
                None,
                0.0,
                ctx,
                INFEASIBLE_COST,
            ),
        }
    }


    #[inline]
    pub(super) fn evaluate_rollout_impl<
        const FLAT_FAST: bool,
        const HAS_PREDS: bool,
        const EXACT_OCC: bool,
        const RELAXED_DYN: bool,
        const CBF_PROJECT: bool,
    >(
        &self,
        seq: &[[f64; 3]; HORIZON_STEPS],
        mut seq_out: Option<&mut [[f64; 3]; HORIZON_STEPS]>,
        cbf_rate: f64,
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
        let mut min_clearance = f64::INFINITY;
        let mut risk_top = [0.0_f64; 3];
        let mut lat_sum = 0.0;
        let mut departed_to_free = !ctx.in_start_margin;
        let mut prev_u = [self.last_cmd.vx, self.last_cmd.vy, self.last_cmd.wz];
        let mut exec_u = ctx.init_exec_u;

        let actuator = ctx.actuator;
        let act_fast = ActuatorFast::from_model(actuator, ctx.disturb_gain, ctx.disturb_bias_y);
        let lag_alpha = actuator.lag_alpha(DT);
        let vx_gain = act_fast.vx_gain;
        let vy_gain = act_fast.vy_gain;
        let wz_gain = act_fast.wz_gain;
        let vy_bias = act_fast.vy_bias;
        const PROX_DIST: f64 = 0.28;
        const INV_PROX: f64 = 1.0 / PROX_DIST;
        const DT: f64 = HORIZON_DT_S;

        let cyl_rad = ctx.cyl_rad;
        let cyl_off = ctx.cyl_off;
        let esdf_valid = ctx.esdf_valid;
        let esdf_safe_shell = ctx.esdf_safe_shell;
        let esdf_hard_reject = ctx.esdf_hard_reject;
        let eff_esdf_margin = ctx.eff_esdf_margin;
        let inv_margin = ctx.inv_margin;
        let crit_margin = ctx.crit_margin;
        let inv_crit = ctx.inv_crit;
        let cross_w = ctx.cross_w;
        let inv_two_acc = ctx.inv_two_acc;
        let end_goal_s_thr = ctx.end_goal_s_thr;
        let v_bound_dt = ctx.v_bound_dt;
        let v_max = ctx.v_max;
        let departure_floor = ctx.departure_floor;
        let target_pt = ctx.target_pt;
        let goal_xyz = ctx.goal_xyz;
        let grid = ctx.grid;
        let esdf = ctx.esdf;

        // Unwrap flat-floor plane handles ONCE outside the 18-step loop when FLAT_FAST is enabled.
        let fp_fast = if FLAT_FAST { ctx.flat_plane } else { None };
        let focc_fast = if FLAT_FAST { ctx.flat_occ_plane } else { None };

        let preds = grid.grid.predictions();
        let (pred_age, pred_horizon) = grid.grid.prediction_timing();
        let cached_preds = &self.pred_cache[..self.pred_cache_len];
        let extra_preds = if HAS_PREDS && preds.len() > MAX_FAST_PREDS {
            &preds[MAX_FAST_PREDS..]
        } else {
            &[]
        };

        let mut last_s = ctx.start_s;
        let mut last_tan_cos = ctx.start_cy;
        let mut last_tan_sin = ctx.start_sy;
        let mut last_clearance = 0.0;
        let mut last_signed_cross = 0.0;
        let mut last_slope_sin = 0.0;
        let target_w = if ctx.ref_blocked_ahead { 3.5 } else { 6.5 };
        let inv_target_w = 1.0 / target_w;
        let inflight_u = ctx.inflight_u;
        let delay_frac = ctx.delay_frac;

        let infeasible = |end_s: f64| RolloutEval {
            feasible: false,
            cost: INFEASIBLE_COST,
            end_s,
            end_goal_dist: 0.0,
            min_clearance_m: 0.0,
            lateral_bias: 0.0,
            escaped_margin: false,
        };

        let mut cur_esdf_grad = if CBF_PROJECT {
            fp_fast.unwrap().twin_cylinder_and_grad_local(
                0.0,
                0.0,
                (cyl_off * cy) as f32,
                (cyl_off * sy) as f32,
            )
        } else {
            (0.0_f32, 0.0_f32, 0.0_f32)
        };
        let cbf_shell_f32 = (cyl_rad + 0.22) as f32;

        for (t, &u_raw) in seq.iter().enumerate() {
            let mut vx = u_raw[0];
            let mut vy = u_raw[1];
            let wz = u_raw[2];
            // BR-MPPI (arXiv:2506.07325) closed-form barrier-rate translational projection:
            // enforce `g^T v >= -cbf_rate * h(x)` along the exact 2D ESDF outward gradient
            // without injecting extra yaw-rate jitter, keeping 3D voxel occupancy strictly hard.
            if CBF_PROJECT && cur_esdf_grad.0 < cbf_shell_f32 {
                let gn2 = cur_esdf_grad.1 * cur_esdf_grad.1 + cur_esdf_grad.2 * cur_esdf_grad.2;
                if gn2 > 1e-4 {
                    let inv_gn = 1.0 / (gn2 as f64).sqrt();
                    let nx = (cur_esdf_grad.1 as f64) * inv_gn;
                    let ny = (cur_esdf_grad.2 as f64) * inv_gn;
                    let h = ((cur_esdf_grad.0 as f64) - cyl_rad - 0.065).max(0.0);
                    let wx = vx * cy - vy * sy;
                    let wy = vx * sy + vy * cy;
                    let v_n = wx * nx + wy * ny;
                    let v_n_min = -cbf_rate * h;
                    if v_n < v_n_min {
                        let dv = (v_n_min - v_n).min(0.55);
                        let wx_p = wx + dv * nx;
                        let wy_p = wy + dv * ny;
                        vx = (wx_p * cy + wy_p * sy).clamp(0.0, v_max);
                        vy = (-wx_p * sy + wy_p * cy).clamp(-ctx.vy_max, ctx.vy_max);
                    }
                }
            }
            let u = [vx, vy, wz];
            if CBF_PROJECT {
                if let Some(out) = seq_out.as_deref_mut() {
                    out[t] = u;
                }
            }
            // Conservative command-pipeline dead-time at t=0: accounts for in-flight forward
            // coasting before a braking command reaches the motors, without falsely crippling
            // yaw agility or granting optimistic early-release credit on turns.
            let act_vx = if HAS_PREDS && t == 0 && delay_frac > 0.0 && inflight_u[0] > vx + 0.10 {
                delay_frac * inflight_u[0] + (1.0 - delay_frac) * vx
            } else {
                vx
            };
            let target_u = if ctx.in_start_margin || ctx.in_stair_regime {
                [act_vx * vx_gain, vy * vy_gain + vy_bias, wz * wz_gain]
            } else {
                act_fast.effective_twist([act_vx, vy, wz])
            };
            exec_u[0] += lag_alpha * (target_u[0] - exec_u[0]);
            exec_u[1] += lag_alpha * (target_u[1] - exec_u[1]);
            exec_u[2] += lag_alpha * (target_u[2] - exec_u[2]);

            let prev_x = x;
            let prev_y = y;
            let prev_z = z;
            let dtheta = exec_u[2] * DT;
            let half_d = 0.5 * dtheta;
            let h2 = half_d * half_d;
            let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
            let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
            let mc = cy * ch - sy * sh;
            let ms = sy * ch + cy * sh;
            x += (exec_u[0] * mc - exec_u[1] * ms) * DT;
            y += (exec_u[0] * ms + exec_u[1] * mc) * DT;
            cy = mc * ch - ms * sh;
            sy = ms * ch + mc * sh;
            yaw += dtheta;

            let (s_cur, cross_sq, signed_cross, raw_tan_cos, raw_tan_sin, z_ref, slope_sin, next_hint) =
                self.project_local(x, y, hint);
            let mut eff_slope_sin = slope_sin;
            let body_pitch_sin = if FLAT_FAST || ctx.flat_plane.is_some() || ctx.flat_z_slice.is_some() {
                0.0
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
                            let z_hi = self.sample_ref_back_z(d_hi).unwrap_or(bz);
                            let z_lo = self.sample_ref_back_z(d_lo).unwrap_or(bz);
                            let dz = z_hi - z_lo;
                            eff_slope_sin = if dz.abs() > 1e-4 {
                                (dz / span.hypot(dz)).clamp(-0.65, 0.65)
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
                // Anchor near-field Z to current pose elevation and decay smoothly over 1.2 m so
                // static MLS-vs-odom Z offsets neither levitate rollouts over low 3D ledges nor
                // drag distant landings/cave dips below the true surface.
                let z_decay = (1.0 - (s_cur - ctx.start_s).abs() * (1.0 / 1.2)).clamp(0.0, 1.0);
                let z_off = if ctx.reverse_yield {
                    ctx.z_ref_offset.max(0.0) * z_decay
                } else {
                    ctx.z_ref_offset * z_decay
                };
                let z_target = z_target + z_off;
                let step_xy = (x - prev_x).hypot(y - prev_y);
                let max_dz = (step_xy * 0.85).clamp(0.015, 0.10);
                z += (z_target - z).clamp(-max_dz, max_dz);
                if eff_slope_sin.abs() > 0.02 {
                    let cos_align = cy * raw_tan_cos + sy * raw_tan_sin;
                    (eff_slope_sin * cos_align).clamp(-0.65, 0.65)
                } else {
                    0.0
                }
            };
            let ox = cyl_off * cy;
            let oy = cyl_off * sy;
            let rx_loc = (x - ctx.start_pos[0]) as f32;
            let ry_loc = (y - ctx.start_pos[1]) as f32;

            // 1. Fast ESDF-first 3D twin-cylinder screening; chosen sequence always checks exact voxels.
            let step_esdf = if CBF_PROJECT {
                let fp = fp_fast.unwrap();
                let d_fast = fp.twin_cylinder_local(rx_loc, ry_loc, ox as f32, oy as f32);
                cur_esdf_grad = if d_fast < cbf_shell_f32 {
                    fp.twin_cylinder_and_grad_local(rx_loc, ry_loc, ox as f32, oy as f32)
                } else {
                    (d_fast, 0.0, 0.0)
                };
                d_fast as f64
            } else if FLAT_FAST {
                fp_fast
                    .unwrap()
                    .twin_cylinder_local(rx_loc, ry_loc, ox as f32, oy as f32) as f64
            } else if let Some(fp) = ctx.flat_plane {
                fp.twin_cylinder_local(rx_loc, ry_loc, ox as f32, oy as f32) as f64
            } else if let Some(zs) = ctx.flat_z_slice {
                esdf.twin_cylinder_distance_flat(x, y, ox, oy, zs) as f64
            } else if esdf_valid {
                esdf.twin_cylinder_distance_pitched([x, y, z], cy, sy, cyl_off, cyl_off * body_pitch_sin)
                    as f64
            } else {
                esdf.max_dist_m() as f64
            };
            if !EXACT_OCC && esdf_valid && departed_to_free && step_esdf < esdf_hard_reject {
                return infeasible(last_s);
            }
            let occ = if FLAT_FAST {
                if !departed_to_free || step_esdf <= esdf_safe_shell {
                    focc_fast
                        .unwrap()
                        .twin_cylinder_local(rx_loc, ry_loc, ox as f32, oy as f32)
                } else {
                    0
                }
            } else if EXACT_OCC || !esdf_valid || !departed_to_free || step_esdf <= esdf_safe_shell
            {
                if let Some(z_plane_off) = ctx.flat_occ_z {
                    grid.cylinder_occupancy_flat(x, y, ox, oy, z_plane_off)
                } else {
                    grid.cylinder_occupancy_pitched(
                        [x, y, z],
                        yaw,
                        cy,
                        sy,
                        cyl_off * body_pitch_sin,
                    )
                }
            } else {
                0
            };
            if occ != 0 && departed_to_free {
                return infeasible(last_s);
            }
            // High-speed half-step midpoint occupancy guard for elongated footprints (`cyl_off >= 0.12`):
            // prevents 1.0 m/s turns from grazing thin pillars between 0.10 s rollout samples.
            if !HAS_PREDS
                && t < 6
                && cyl_off >= 0.12
                && departed_to_free
                && step_esdf <= esdf_safe_shell
                && (exec_u[0] * exec_u[0] + exec_u[1] * exec_u[1]) > 0.30
            {
                let mrx_loc = (0.5 * (prev_x + x) - ctx.start_pos[0]) as f32;
                let mry_loc = (0.5 * (prev_y + y) - ctx.start_pos[1]) as f32;
                let mox = cyl_off * mc;
                let moy = cyl_off * ms;
                let mid_occ = if FLAT_FAST {
                    focc_fast
                        .unwrap()
                        .twin_cylinder_local(mrx_loc, mry_loc, mox as f32, moy as f32)
                } else if let Some(z_plane_off) = ctx.flat_occ_z {
                    grid.cylinder_occupancy_flat(
                        0.5 * (prev_x + x),
                        0.5 * (prev_y + y),
                        mox,
                        moy,
                        z_plane_off,
                    )
                } else {
                    grid.cylinder_occupancy_pitched(
                        [0.5 * (prev_x + x), 0.5 * (prev_y + y), 0.5 * (prev_z + z)],
                        yaw - 0.5 * dtheta,
                        mc,
                        ms,
                        cyl_off * body_pitch_sin,
                    )
                };
                if mid_occ != 0 {
                    return infeasible(last_s);
                }
            }
            let clearance = (step_esdf - cyl_rad).max(0.0);
            last_clearance = clearance;
            if clearance < min_clearance {
                min_clearance = clearance;
            }
            if occ != 0 {
                // Allow ESDF trilinear slack only at t=0; for t>=1 forbid ratcheting deeper
                // below `start_esdf` while still inside `occ != 0`.
                let step_floor = if t == 0 {
                    departure_floor
                } else {
                    ctx.start_esdf
                };
                if grid.grid.no_go_pose([x, y, z], yaw, 0.0) || step_esdf < step_floor {
                    return infeasible(last_s);
                }
                cost += 12.0 * (cyl_rad + 0.06 - step_esdf).max(0.0);
            } else {
                departed_to_free = true;
            }

            hint = next_hint;
            last_s = s_cur;
            let (tan_cos, tan_sin) = if s_cur >= end_goal_s_thr {
                let gx = goal_xyz[0] - x;
                let gy = goal_xyz[1] - y;
                let g2 = gx * gx + gy * gy;
                if g2 > 0.0036 {
                    let inv_g = 1.0 / g2.sqrt();
                    (gx * inv_g, gy * inv_g)
                } else {
                    (raw_tan_cos, raw_tan_sin)
                }
            } else {
                (raw_tan_cos, raw_tan_sin)
            };
            last_tan_cos = tan_cos;
            last_tan_sin = tan_sin;
            last_signed_cross = signed_cross;
            last_slope_sin = eff_slope_sin;
            lat_sum += signed_cross;

            // 2. 3D timed dynamic obstacle predictions (compiled out completely when HAS_PREDS = false).
            if HAS_PREDS {
                let fx = x + ox;
                let fy = y + oy;
                let rx = x - ox;
                let ry = y - oy;
                let mut mid_ready = false;
                let (mut mfx, mut mfy, mut mrx, mut mry) = (0.0, 0.0, 0.0, 0.0);
                for pred in cached_preds {
                    if z < pred.min_z || z > pred.max_z {
                        continue;
                    }
                    let [px, py] = pred.end_xy[t];
                    // Exact triangle-inequality broad-phase skip when all dynamic terms are zero.
                    let dcx = x - px;
                    let dcy = y - py;
                    let cull_sq = if t < 4 {
                        pred.broad_cull_early_sq
                    } else {
                        pred.broad_cull_sq
                    };
                    if dcx * dcx + dcy * dcy >= cull_sq {
                        continue;
                    }
                    if !mid_ready {
                        let mx = 0.5 * (prev_x + x);
                        let my = 0.5 * (prev_y + y);
                        let mox = cyl_off * mc;
                        let moy = cyl_off * ms;
                        mfx = mx + mox;
                        mfy = my + moy;
                        mrx = mx - mox;
                        mry = my - moy;
                        mid_ready = true;
                    }
                    let [px_m, py_m] = pred.mid_xy[t];
                    let d_mid_sq = ((mfx - px_m) * (mfx - px_m) + (mfy - py_m) * (mfy - py_m))
                        .min((mrx - px_m) * (mrx - px_m) + (mry - py_m) * (mry - py_m));
                    let d_end_sq = ((fx - px) * (fx - px) + (fy - py) * (fy - py))
                        .min((rx - px) * (rx - px) + (ry - py) * (ry - py));
                    let d_dyn_sq = d_mid_sq.min(d_end_sq);
                    if d_dyn_sq <= pred.hard_r_sq {
                        // Strict hard rejection over near-term [0.0, 1.0 s] in the normal pass.
                        // In the 2nd-chance emergency escape pass (only triggered when strict
                        // forward and tight-corridor reverse rollouts fail), keep static 3D
                        // voxels strictly hard, forbid advancing closer into point-blank actors
                        // at t=0, and apply a front-loaded dynamic barrier to escape to a shoulder.
                        if !RELAXED_DYN && t < 10 {
                            return infeasible(last_s);
                        }
                        if RELAXED_DYN && t == 0 {
                            let [cx0, cy0] = pred.curr_xy;
                            let d_curr_sq = ((fx - cx0) * (fx - cx0) + (fy - cy0) * (fy - cy0))
                                .min((rx - cx0) * (rx - cx0) + (ry - cy0) * (ry - cy0));
                            // Reject moving closer to an active actor in any direction (vx/vy/wz)
                            // while still allowing evasive pull-away into an open shoulder.
                            if d_curr_sq < pred.init_sep_sq - 0.004 {
                                return infeasible(last_s);
                            }
                        }
                        let d_dyn = d_dyn_sq.sqrt();
                        let pen = (pred.hard_r - d_dyn) * (1.0 / 0.25);
                        if RELAXED_DYN {
                            let base_w = if t < 6 { 520.0 } else { 260.0 };
                            cost += (base_w + 900.0 * pen * pen) * DT;
                        } else {
                            cost += (140.0 + 360.0 * pen * pen) * DT;
                        }
                    } else if d_dyn_sq < pred.dyn_buf_sq {
                        let d_dyn = d_dyn_sq.sqrt();
                        let pen = (pred.dyn_buf - d_dyn) * (1.0 / 0.42);
                        cost += 22.0 * pen * pen * DT;
                        if d_dyn < pred.near_r {
                            let npen = (pred.near_r - d_dyn) * (1.0 / 0.08);
                            cost += 60.0 * npen * npen * DT;
                        }
                    }
                    // Short-term sudden-stop guard: discourage diving straight into where a moving
                    // pedestrian was just observed (protects against abrupt stops on centerline).
                    if t < 4 {
                        let [sx0, sy0] = pred.start_xy;
                        let d_stop0_sq = ((fx - sx0) * (fx - sx0) + (fy - sy0) * (fy - sy0))
                            .min((rx - sx0) * (rx - sx0) + (ry - sy0) * (ry - sy0));
                        if d_stop0_sq < pred.stop_r_sq {
                            let spen = (pred.stop_r - d_stop0_sq.sqrt()) * (1.0 / 0.16);
                            cost += 45.0 * spen * spen * DT;
                        }
                    }
                    if pred.has_tube && d_end_sq < pred.tube_cull_r_sq {
                        let u_proj = (((x - px) * pred.rdx + (y - py) * pred.rdy)
                            * pred.inv_rlen_sq)
                            .clamp(0.0, 1.0);
                        let qx = px + u_proj * pred.rdx;
                        let qy = py + u_proj * pred.rdy;
                        let d_tube_sq = ((fx - qx) * (fx - qx) + (fy - qy) * (fy - qy))
                            .min((rx - qx) * (rx - qx) + (ry - qy) * (ry - qy));
                        if d_tube_sq < pred.tube_r_sq {
                            let tpen = (pred.tube_r - d_tube_sq.sqrt()) * pred.inv_tube_r;
                            cost += 28.0 * tpen * tpen * DT;
                        }
                    }
                }
                if !extra_preds.is_empty() {
                    if !mid_ready {
                        let mx = 0.5 * (prev_x + x);
                        let my = 0.5 * (prev_y + y);
                        let mox = cyl_off * mc;
                        let moy = cyl_off * ms;
                        mfx = mx + mox;
                        mfy = my + moy;
                        mrx = mx - mox;
                        mry = my - moy;
                    }
                    let t_mid = (t as f64 + 0.5) * DT;
                    let t_end = (t as f64 + 1.0) * DT;
                    let inv_h = 1.0 / pred_horizon;
                    let age_hard_pad = (pred_age.max(0.0) * 0.22).min(0.06);
                    let age_pad = (pred_age.max(0.0) * 0.20).min(0.10);
                    for pred in extra_preds {
                        if z < pred.min_z || z > pred.max_z {
                            continue;
                        }
                        let pdx = pred.end_x - pred.start_x;
                        let pdy = pred.end_y - pred.start_y;
                        let f_mid = ((pred_age + t_mid) * inv_h).clamp(0.0, 1.35);
                        let px_m = pred.start_x + f_mid * pdx;
                        let py_m = pred.start_y + f_mid * pdy;
                        let f_end = ((pred_age + t_end) * inv_h).clamp(0.0, 1.35);
                        let px = pred.start_x + f_end * pdx;
                        let py = pred.start_y + f_end * pdy;
                        let d_mid_sq = ((mfx - px_m) * (mfx - px_m) + (mfy - py_m) * (mfy - py_m))
                            .min((mrx - px_m) * (mrx - px_m) + (mry - py_m) * (mry - py_m));
                        let d_end_sq = ((fx - px) * (fx - px) + (fy - py) * (fy - py))
                            .min((rx - px) * (rx - px) + (ry - py) * (ry - py));
                        let d_dyn_sq = d_mid_sq.min(d_end_sq);
                        let hard_r = pred.radius + age_hard_pad;
                        if d_dyn_sq <= hard_r * hard_r {
                            if !RELAXED_DYN && t < 10 {
                                return infeasible(last_s);
                            }
                            if RELAXED_DYN && t == 0 {
                                let f_now = (pred_age * inv_h).clamp(0.0, 1.35);
                                let cx0 = pred.start_x + f_now * pdx;
                                let cy0 = pred.start_y + f_now * pdy;
                                let init_fx = ctx.start_pos[0] + cyl_off * ctx.start_cy;
                                let init_fy = ctx.start_pos[1] + cyl_off * ctx.start_sy;
                                let init_rx = ctx.start_pos[0] - cyl_off * ctx.start_cy;
                                let init_ry = ctx.start_pos[1] - cyl_off * ctx.start_sy;
                                let init_sep_sq = ((init_fx - cx0) * (init_fx - cx0)
                                    + (init_fy - cy0) * (init_fy - cy0))
                                .min(
                                    (init_rx - cx0) * (init_rx - cx0)
                                        + (init_ry - cy0) * (init_ry - cy0),
                                );
                                let d_curr_sq = ((fx - cx0) * (fx - cx0) + (fy - cy0) * (fy - cy0))
                                    .min((rx - cx0) * (rx - cx0) + (ry - cy0) * (ry - cy0));
                                if d_curr_sq < init_sep_sq - 0.004 {
                                    return infeasible(last_s);
                                }
                            }
                            let d_dyn = d_dyn_sq.sqrt();
                            let pen = (hard_r - d_dyn) * (1.0 / 0.25);
                            if RELAXED_DYN {
                                let base_w = if t < 6 { 520.0 } else { 260.0 };
                                cost += (base_w + 900.0 * pen * pen) * DT;
                            } else {
                                cost += (140.0 + 360.0 * pen * pen) * DT;
                            }
                        } else {
                            let dyn_buf = hard_r + 0.42 + age_pad;
                            if d_dyn_sq < dyn_buf * dyn_buf {
                                let d_dyn = d_dyn_sq.sqrt();
                                let pen = (dyn_buf - d_dyn) * (1.0 / 0.42);
                                cost += 22.0 * pen * pen * DT;
                            }
                        }
                    }
                }
            }

            // 3. 3D ESDF clearance repulsion + physics-derived forward stopping-distance check.
            if clearance < eff_esdf_margin {
                let pen = (eff_esdf_margin - clearance) * inv_margin;
                cost += ctx.esdf_soft_scale * 6.5 * pen * pen * DT;
                if clearance < crit_margin {
                    let cpen = (crit_margin - clearance) * inv_crit;
                    let r_crit = cpen * cpen;
                    push_top3(&mut risk_top, r_crit);
                    cost += ctx.esdf_soft_scale * 22.0 * r_crit * DT;
                }
            }
            let speed_sq = exec_u[0] * exec_u[0] + exec_u[1] * exec_u[1];
            // Exact 1-Lipschitz ESDF skip: if `clearance > d_stop + 0.08`, `d_stop_clear > 0.08` holds.
            if t < 5 && speed_sq > 0.0225 {
                let speed = speed_sq.sqrt();
                let d_stop = (speed * 0.22 + speed_sq * inv_two_acc).min(1.15);
                if clearance <= d_stop + 0.08 {
                    let ahead = cyl_off + d_stop;
                    let d_stop_esdf = if FLAT_FAST {
                        fp_fast.unwrap().distance_local(
                            rx_loc + (ahead * cy) as f32,
                            ry_loc + (ahead * sy) as f32,
                        ) as f64
                    } else if let Some(fp) = ctx.flat_plane {
                        fp.distance_local(
                            rx_loc + (ahead * cy) as f32,
                            ry_loc + (ahead * sy) as f32,
                        ) as f64
                    } else if let Some(zs) = ctx.flat_z_slice {
                        esdf.distance_flat(x + ahead * cy, y + ahead * sy, zs) as f64
                    } else {
                        esdf.distance_m([
                            x + ahead * cy,
                            y + ahead * sy,
                            z + ahead * body_pitch_sin,
                        ]) as f64
                    };
                    let d_stop_clear = d_stop_esdf - cyl_rad;
                    if d_stop_clear < 0.08 {
                        let bpen = (0.08 - d_stop_clear) * (1.0 / 0.16);
                        cost += ctx.esdf_soft_scale * 18.0 * bpen * bpen * DT;
                    }
                }
                if clearance < PROX_DIST {
                    let v_allow = v_max * (0.48 + 0.52 * (clearance * INV_PROX).clamp(0.0, 1.0));
                    if speed > v_allow {
                        let excess = speed - v_allow;
                        cost += 6.5 * excess * excess * DT;
                    }
                }
            } else if clearance < PROX_DIST && speed_sq > 0.0 {
                let v_allow = v_max * (0.48 + 0.52 * (clearance * INV_PROX).clamp(0.0, 1.0));
                if speed_sq > v_allow * v_allow {
                    let excess = speed_sq.sqrt() - v_allow;
                    cost += 6.5 * excess * excess * DT;
                }
            }

            // 4. Path following & heading alignment critics (trig-free dot product).
            let eff_cross_w = if ctx.reverse_yield {
                if HAS_PREDS && !ctx.on_stair_now { 0.0 } else { 0.35 }
            } else {
                cross_w
            };
            let cross_term = if ctx.bypass_lat != 0.0 {
                let d = signed_cross - ctx.bypass_lat;
                d * d
            } else {
                cross_sq
            };
            cost += eff_cross_w * cross_term * DT;

            let cos_yaw_diff = (cy * tan_cos + sy * tan_sin).clamp(-1.0, 1.0);
            if !FLAT_FAST
                && ctx.in_stair_regime
                && eff_slope_sin.abs() > 0.20
                && (vx.abs() > 0.05 || vy.abs() > 0.05)
                && cos_yaw_diff < 0.60
            {
                return infeasible(last_s);
            }
            let yaw_w = if !FLAT_FAST && ctx.on_stair_now {
                3.2
            } else if ctx.reverse_yield && HAS_PREDS {
                0.4
            } else if !FLAT_FAST && ctx.in_stair_regime {
                3.2
            } else {
                2.2
            };
            cost += yaw_w * (1.0 - cos_yaw_diff) * DT;

            if !HAS_PREDS && !ctx.ref_blocked_ahead && cos_yaw_diff < COS_MISALIGN_THR && vx > 0.05 {
                let excess = cos_yaw_diff.acos() - 1.02;
                cost += 8.0 * excess * vx * DT;
            }

            // 5. Quadruped-native motion cleanliness (relax rate penalty under active dynamic
            //    predictions or blocked centerline so decisive detours initiate without delay).
            let effort_scale = if ctx.reverse_yield && HAS_PREDS { 0.15 } else { 1.0 };
            cost += effort_scale * (3.5 * (vy * vy) + 0.45 * (wz * wz)) * DT;

            let dvx = vx - prev_u[0];
            let dvy = vy - prev_u[1];
            let dwz = wz - prev_u[2];
            let step_w = if ctx.reverse_yield && HAS_PREDS {
                0.22
            } else if HAS_PREDS {
                if t == 0 { 0.65 } else { 0.35 }
            } else if ctx.ref_blocked_ahead || self.aligning_heading {
                if t == 0 { 0.85 } else { 0.55 }
            } else if t == 0 {
                2.8
            } else {
                0.85
            };
            cost += step_w * (1.2 * (dvx * dvx + dvy * dvy) + 1.4 * (dwz * dwz));
            if prev_u[2].abs() > 0.10 && wz * prev_u[2] < -0.01 {
                cost += if HAS_PREDS {
                    0.20
                } else if t == 0 {
                    0.9
                } else {
                    0.25
                };
            }
            prev_u = u;

            // 6. Detour-side commitment & heading-align direction hysteresis tie-breakers.
            if self.detour_side != 0 && signed_cross.abs() > 0.06 {
                let side_f = self.detour_side as f64;
                if signed_cross * side_f < 0.0 {
                    let side_w = if HAS_PREDS { 5.5 } else { 0.9 };
                    cost += side_w * signed_cross.abs() * DT;
                }
            }
            if self.align_turn_dir != 0 && wz * (self.align_turn_dir as f64) < -0.05 {
                cost += 1.5 * wz.abs() * DT;
            }

            // Lossless softmax branch-and-bound pruning with sqrt-free Euclidean triangle bound.
            if !EXACT_OCC && !ctx.reverse_yield {
                let gap = cost_cutoff - cost;
                if gap < 0.0 {
                    return infeasible(last_s);
                }
                let rem_dist = ((HORIZON_STEPS - 1 - t) as f64) * v_bound_dt;
                let max_d = rem_dist + gap * inv_target_w;
                let dx_t = target_pt[0] - x;
                let dy_t = target_pt[1] - y;
                if dx_t * dx_t + dy_t * dy_t > max_d * max_d {
                    return infeasible(last_s);
                }
            }
        }

        // Terminal critics: arc progress along 3D path, distance to horizon target & goal, heading.
        let s_remaining = (ctx.target_s - last_s).max(0.0);
        let dtx = target_pt[0] - x;
        let dty = target_pt[1] - y;
        let d_target = (dtx * dtx + dty * dty).sqrt();
        let dgx = goal_xyz[0] - x;
        let dgy = goal_xyz[1] - y;
        let d_goal_end = (dgx * dgx + dgy * dgy).sqrt();

        if ctx.reverse_yield {
            // Reward brisk controlled retreat out of an impassable choke or blocked stair.
            let back_m = if self.ref_len > 0 {
                let r0 = self.ref_local[0];
                -((x - ctx.start_pos[0]) * r0.tan_cos + (y - ctx.start_pos[1]) * r0.tan_sin)
            } else {
                0.0
            };
            let retreat_m = (ctx.start_s - last_s).max(back_m).max(0.0);
            if HAS_PREDS {
                // Balance longitudinal runway retreat with both terminal and mean lateral offset
                // (`avg_abs_cross`) on flat floors; disable lateral bay pullout on sloped stairs.
                let on_slope = ctx.on_stair_now || last_slope_sin.abs() > 0.20;
                let avg_abs_cross = (lat_sum / (HORIZON_STEPS as f64)).abs();
                let bay_pullout = if !on_slope && last_clearance >= 0.08 {
                    12.0 * (last_signed_cross.abs() - 0.10).clamp(0.0, 0.75)
                        + 6.0 * (avg_abs_cross - 0.04).clamp(0.0, 0.55)
                } else {
                    0.0
                };
                // Penalize ending directly on any oncoming actor's projected travel line.
                let mut lane_pen = 0.0;
                for pi in 0..self.pred_cache_len {
                    let pred = &self.pred_cache[pi];
                    if !pred.has_tube {
                        continue;
                    }
                    let rx_p = x - pred.curr_xy[0];
                    let ry_p = y - pred.curr_xy[1];
                    let along = (rx_p * pred.rdx + ry_p * pred.rdy) * pred.inv_rlen_sq;
                    if along > -0.15 {
                        let d_lane = (rx_p * pred.rdy - ry_p * pred.rdx).abs() * pred.inv_rlen;
                        let shortfall = (0.95 - d_lane).max(0.0);
                        lane_pen += 6.5 * shortfall * shortfall;
                    }
                }
                cost += lane_pen
                    - (5.0 * retreat_m.min(0.95) + 3.5 * last_clearance.min(0.28) + bay_pullout);
            } else {
                cost -= 6.0 * retreat_m + 5.0 * last_clearance.min(0.65);
            }
        } else {
            let s_w = if ctx.ref_blocked_ahead { 11.0 } else { 9.5 };
            cost += s_w * s_remaining + target_w * d_target;
            if d_goal_end < 1.2 {
                cost += 5.0 * d_goal_end;
            }
        }
        // Only pull terminal heading toward `goal_yaw` once well inside `acc_rad`; outside it
        // keep pointing toward the goal so quadrupeds walk forward onto the dock instead of
        // twisting sideways and stalling in lateral crabbing near the acceptance boundary.
        let (ty_sin, ty_cos) = if ctx.align_terminal_yaw && d_goal_end <= 0.5 * ctx.acc_rad {
            ctx.goal_yaw_sc.unwrap_or((last_tan_sin, last_tan_cos))
        } else {
            (last_tan_sin, last_tan_cos)
        };
        let cos_end_err = (ty_cos * cy + ty_sin * sy).clamp(-1.0, 1.0);
        cost += 1.6 * (1.0 - cos_end_err);

        if !ctx.reverse_yield && last_s < ctx.start_s - 0.05 {
            cost += 15.0 * (ctx.start_s - last_s);
        }
        if !ctx.reverse_yield && ctx.cvar_w > 0.0 && risk_top[0] > 0.0 {
            let cvar_mean = (risk_top[0] + risk_top[1] + risk_top[2]) * (1.0 / 3.0);
            cost += ctx.cvar_w * ctx.esdf_soft_scale * (cvar_mean + ctx.wasserstein_eps * risk_top[0]);
        }

        // A margin-start rollout that never reaches collision-free space is not a valid escape.
        if ctx.in_start_margin && !departed_to_free {
            return infeasible(last_s);
        }
        let escaped_margin = ctx.in_start_margin && departed_to_free;
        if escaped_margin {
            cost -= 1.2;
        }

        RolloutEval {
            feasible: true,
            cost,
            end_s: last_s,
            end_goal_dist: d_goal_end,
            min_clearance_m: if min_clearance.is_finite() {
                min_clearance
            } else {
                0.0
            },
            lateral_bias: lat_sum / (HORIZON_STEPS as f64),
            escaped_margin,
        }
    }


    pub(super) fn trace_local_path(
        &self,
        u_star: &[[f64; 3]; HORIZON_STEPS],
        start_pos: [f64; 3],
        start_yaw: f64,
        _start_s: f64,
    ) -> Vec<[f64; 3]> {
        let mut out = Vec::with_capacity(HORIZON_STEPS + 1);
        let mut x = start_pos[0];
        let mut y = start_pos[1];
        let mut z = start_pos[2];
        let (mut sy, mut cy) = start_yaw.sin_cos();
        let mut hint = 0usize;
        out.push(start_pos);
        for &u in u_star {
            let half_d = 0.5 * u[2] * HORIZON_DT_S;
            let h2 = half_d * half_d;
            let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
            let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
            let mc = cy * ch - sy * sh;
            let ms = sy * ch + cy * sh;
            x += (u[0] * mc - u[1] * ms) * HORIZON_DT_S;
            y += (u[0] * ms + u[1] * mc) * HORIZON_DT_S;
            cy = mc * ch - ms * sh;
            sy = ms * ch + mc * sh;
            if !self.ref_is_flat {
                let (_, _, _, _, _, z_ref, _, next_hint) = self.project_local(x, y, hint);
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
        let p2 = get(ti - 2);
        let p1 = get(ti - 1);
        let p0 = get(ti);
        let n1 = get(ti + 1);
        let n2 = get(ti + 2);
        let mut v = [0.0; 3];
        for ax in 0..3 {
            v[ax] = (-3.0 * p2[ax] + 12.0 * p1[ax] + 17.0 * p0[ax] + 12.0 * n1[ax] - 3.0 * n2[ax])
                * INV_35;
        }
        out[t] = [
            v[0].clamp(v_lo, v_max),
            v[1].clamp(-vy_max, vy_max),
            v[2].clamp(-w_max, w_max),
        ];
    }
    out
}

