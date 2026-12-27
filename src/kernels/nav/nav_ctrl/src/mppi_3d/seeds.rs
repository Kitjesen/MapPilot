//! Compact geometric anchor seeds and per-tick deterministic AR(1) Gaussian MPPI sampler.

use super::rollout::step_se2;
use super::*;

#[inline(always)]
fn align_ramp(ay: f64, lo: f64, hi: f64, floor: f64) -> f64 {
    if ay >= hi {
        floor
    } else if ay <= lo {
        1.0
    } else {
        1.0 - (1.0 - floor) * (ay - lo) / (hi - lo)
    }
}

#[inline(always)]
fn yaw_to_dir(cy: f64, sy: f64, tx: f64, ty: f64) -> f64 {
    (cy * ty - sy * tx).atan2(cy * tx + sy * ty)
}

#[inline(always)]
fn scurve_seq(vx: f64, w1: f64, w2: f64, w_max: f64) -> [[f64; 3]; HORIZON_STEPS] {
    let mut seq = [[0.0; 3]; HORIZON_STEPS];
    for (t, u) in seq.iter_mut().enumerate() {
        let wf = if t < 4 { w1 } else if t < 9 { w2 } else { 0.0 };
        *u = [vx, 0.0, (wf * w_max).clamp(-w_max, w_max)];
    }
    seq
}

#[inline(always)]
pub(super) fn bounded_reverse_limit(v_max: f64) -> f64 {
    (0.35 * v_max).min(0.30).max(0.0)
}

impl Mppi3dController {
    #[inline(always)]
    fn push_cand(&mut self, idx: &mut usize, cap: usize, seq: [[f64; 3]; HORIZON_STEPS]) -> bool {
        if *idx >= cap {
            return false;
        }
        self.candidates[*idx] = seq;
        *idx += 1;
        true
    }

    /// Generate fresh temporally-correlated AR(1) Gaussian trajectories per tick
    /// using deterministic `Xorshift64` state (zero heap allocations).
    pub(super) fn append_noise_candidates(
        &mut self,
        start_idx: usize,
        noise_count: usize,
        center: &[[f64; 3]; HORIZON_STEPS],
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        const ALPHA: f64 = 0.78;
        const BETA: f64 = 0.6257795; // sqrt(1 - 0.78^2)
        let v_rev_lim = bounded_reverse_limit(v_max);
        let mut rng = Xorshift64(self.rng_state);
        let mut idx = start_idx;
        for k in 0..noise_count.min(K_NOISE_TOTAL) {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let (sx, sy, sw) = if k < 64 {
                (0.05, 0.08, 0.08)
            } else if k < K_FINE_NOISE {
                (0.22, 0.25, 0.28)
            } else {
                (0.45, 0.55, 0.65)
            };
            let (n0, n1) = rng.normal_pair();
            let (n2, mut spare) = rng.normal_pair();
            let mut has_spare = true;
            let mut state = [n0, n1, n2];
            let dst = &mut self.candidates[idx];
            for t in 0..HORIZON_STEPS {
                for s in &mut state {
                    let z = if has_spare {
                        has_spare = false;
                        spare
                    } else {
                        let (a, b) = rng.normal_pair();
                        spare = b;
                        has_spare = true;
                        a
                    };
                    *s = ALPHA * *s + BETA * z;
                }
                dst[t] = [
                    (center[t][0] + (state[0] * sx).clamp(-1.0, 1.0) * v_max)
                        .clamp(-v_rev_lim, v_max),
                    (center[t][1] + (state[1] * sy).clamp(-1.0, 1.0) * vy_max)
                        .clamp(-vy_max, vy_max),
                    (center[t][2] + (state[2] * sw).clamp(-1.0, 1.0) * w_max)
                        .clamp(-w_max, w_max),
                ];
            }
            idx += 1;
        }
        self.rng_state = rng.0;
        idx
    }

    /// Build compact geometric anchors (warm-start, pursuit, stop, ±yaw, bounded reverse, ±vy).
    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_core_seeds(
        &mut self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        start_s: f64,
        d_goal_xy: f64,
        v_max: f64,
        vy_max: f64,
        vy_clear: f64,
        w_max: f64,
    ) -> usize {
        let mut idx = 0usize;
        let v_rev_lim = bounded_reverse_limit(v_max);

        // Seed 0: clamped warm-start anchor (preserving bounded reverse continuity).
        let mut warm = self.u_seq;
        for u in &mut warm {
            *u = [
                u[0].clamp(-v_rev_lim, v_max),
                u[1].clamp(-vy_max, vy_max),
                u[2].clamp(-w_max, w_max),
            ];
        }
        self.push_cand(&mut idx, K_MAX_SEEDS, warm);

        // Seeds 1..=2: agile pursuit (1.0x) + curvature-pre-shaped entry (0.55x).
        for &(v_scale, curv_shape) in &[(1.0_f64, false), (0.55, true)] {
            let seq = self.build_pursuit_seed(
                pos, start_cy, start_sy, start_s, d_goal_xy, v_max * v_scale, vy_max, vy_clear,
                w_max, curv_shape,
            );
            self.push_cand(&mut idx, K_MAX_SEEDS, seq);
        }

        // Stop, in-place ±yaw, and bounded slow-reverse anchors.
        self.push_cand(&mut idx, K_MAX_SEEDS, [[0.0; 3]; HORIZON_STEPS]);
        let yaw_signs: [f64; 2] = if self.align_turn_dir < 0 { [-1.0, 1.0] } else { [1.0, -1.0] };
        for s in yaw_signs {
            self.push_cand(
                &mut idx,
                K_MAX_SEEDS,
                [[0.0, 0.0, (s * 0.85 * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS],
            );
        }
        if v_rev_lim > 1e-4 {
            self.push_cand(&mut idx, K_MAX_SEEDS, [[-0.85 * v_rev_lim, 0.0, 0.0]; HORIZON_STEPS]);
        }

        // Fast forward straight + gentle/sharp arcs, S-dodge pair, and gentle ±vy sidestep.
        for &wf in &[0.0, 0.14, -0.14, 0.36, -0.36, 0.72, -0.72] {
            self.push_cand(
                &mut idx,
                K_MAX_SEEDS,
                [[v_max, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS],
            );
        }
        let vx_s = (0.60 * v_max).clamp(0.0, v_max);
        for &w1 in &[0.70_f64, -0.70] {
            self.push_cand(
                &mut idx,
                K_MAX_SEEDS,
                scurve_seq(vx_s, w1, -0.45 * w1.signum(), w_max),
            );
        }
        if vy_max > 0.0 {
            let vx_lat = (0.45 * v_max).clamp(0.0, v_max);
            for &sy in &[0.85_f64, -0.85] {
                self.push_cand(
                    &mut idx,
                    K_MAX_SEEDS,
                    [[vx_lat, (sy * vy_max).clamp(-vy_max, vy_max), 0.0]; HORIZON_STEPS],
                );
            }
        }
        idx
    }

    /// Append minimal tight-space, dynamic shoulder, and threat-escape anchors for Phase 2.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn append_extra_seeds(
        &mut self,
        start_idx: usize,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        on_slope: bool,
        start_yaw_err: f64,
        start_esdf: f64,
        ref_here_esdf: f64,
        cyl_rad: f64,
        threat_hits_pos: bool,
        fwd_shoulder_lat: f64,
    ) -> usize {
        let mut idx = start_idx;
        let cap = K_MAX_SEEDS;
        let v_rev_lim = bounded_reverse_limit(v_max);

        // Slow-arc fan (<= UNOBS_SAFE_V) so unobserved-void steering and tight corners have crisp seeds.
        let vx_slow = (0.48 * v_max).clamp(0.0, v_max);
        for &wf in &[0.0, 0.36, -0.36, 0.72, -0.72] {
            self.push_cand(
                &mut idx,
                cap,
                [[vx_slow, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS],
            );
        }
        // S-curve lateral dodge & yaw-aligned stair/corridor lane-shift seeds.
        let scurve_specs: &[(f64, f64)] = if on_slope {
            &[(0.78, -0.52), (-0.78, 0.52)]
        } else {
            &[(0.95, -0.65), (-0.95, 0.65)]
        };
        let vx_sc = (0.45 * v_max).clamp(0.0, v_max);
        for &(w1, w2) in scurve_specs {
            self.push_cand(&mut idx, cap, scurve_seq(vx_sc, w1, w2, w_max));
        }
        if on_slope && vy_max > 0.0 {
            for &vy_sign in &[1.0_f64, -1.0] {
                let seq = self.build_parallel_lane_seed(
                    pos,
                    start_cy,
                    start_sy,
                    (0.65 * v_max).clamp(0.0, v_max),
                    vy_sign * vy_max,
                    w_max,
                );
                self.push_cand(&mut idx, cap, seq);
            }
        }
        if vy_max > 0.0 {
            for &sy in &[1.0_f64, -1.0] {
                self.push_cand(&mut idx, cap, [[0.0, sy * vy_max, 0.0]; HORIZON_STEPS]);
            }
        }
        if !on_slope {
            let yaw_signs: [f64; 2] =
                if self.align_turn_dir < 0 { [-1.0, 1.0] } else { [1.0, -1.0] };
            for s in yaw_signs {
                self.push_cand(&mut idx, cap, [[0.0, 0.0, s * w_max]; HORIZON_STEPS]);
            }
            if v_rev_lim > 1e-4 {
                for &wf in &[0.45_f64, -0.45] {
                    self.push_cand(
                        &mut idx,
                        cap,
                        [[-v_rev_lim, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS],
                    );
                }
            }
            if self.pred_cache_len == 0 || threat_hits_pos || self.aligning_heading {
                for &sign in &[1.0_f64, -1.0] {
                    let mut seq = [[0.0; 3]; HORIZON_STEPS];
                    for (t, u) in seq.iter_mut().enumerate() {
                        *u = if t < 5 {
                            [0.0, 0.0, sign * 0.90 * w_max]
                        } else {
                            [0.55 * v_max, 0.0, sign * 0.25 * w_max]
                        };
                    }
                    self.push_cand(&mut idx, cap, seq);
                }
            }
            // Yaw-bounded passing-bay pull-in & hold seeds for stale-tracker / narrow-corridor dodges.
            if self.pred_cache_len > 0 {
                for &sign in &[1.0_f64, -1.0] {
                    let mut seq = [[0.0; 3]; HORIZON_STEPS];
                    let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
                    let mut hint = 0usize;
                    for (t, step_u) in seq.iter_mut().enumerate() {
                        let (_, _, _, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
                        hint = nh;
                        let dev = -sign * yaw_to_dir(cy, s_y, tc, ts);
                        let (vx, vy, wz) = if t < 5 {
                            (0.15 * v_max, sign * vy_max, if dev < 0.65 { sign * 0.95 * w_max } else { 0.0 })
                        } else if t < 12 {
                            (0.65 * v_max, sign * vy_max, if dev < 0.75 { sign * 0.20 * w_max } else { 0.0 })
                        } else {
                            (0.0, 0.0, if dev > -0.15 { -sign * 0.75 * w_max } else { 0.0 })
                        };
                        *step_u = [vx, vy, wz];
                        step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
                    }
                    self.push_cand(&mut idx, cap, seq);
                }
            } else {
                // Tight S-chicane dodge pair for narrow static slaloms.
                let vx_s = (0.55 * v_max).clamp(0.0, v_max);
                for &w1 in &[0.85_f64, -0.85] {
                    let mut seq = [[0.0; 3]; HORIZON_STEPS];
                    for (t, u) in seq.iter_mut().enumerate() {
                        let wf = if t < 4 { w1 } else if t < 9 { -0.58 * w1.signum() } else { 0.0 };
                        *u = [vx_s, 0.0, (wf * w_max).clamp(-w_max, w_max)];
                    }
                    self.push_cand(&mut idx, cap, seq);
                }
            }
        } else if start_yaw_err.abs() > 0.35 {
            for &wf in &[-0.5_f64, 0.5] {
                self.push_cand(
                    &mut idx,
                    cap,
                    [[0.0, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS],
                );
            }
        }

        // Open-hall threat-aware escape and quick-peel forward S-dodges under dynamic threats.
        if !on_slope
            && self.pred_cache_len > 0
            && (start_esdf.max(ref_here_esdf) >= 1.25 || self.pred_cache_len >= 4)
        {
            if let Some((away, perp)) = self.urgent_threat_escape_axes(pos) {
                if threat_hits_pos || self.pred_cache_len >= 2 {
                    let dirs = [
                        perp,
                        [-perp[0], -perp[1]],
                        away,
                        [away[0] + 0.75 * perp[0], away[1] + 0.75 * perp[1]],
                        [away[0] - 0.75 * perp[0], away[1] - 0.75 * perp[1]],
                    ];
                    for [dx, dy] in dirs {
                        let n = dx.hypot(dy);
                        if n > 1e-4 {
                            let seq = self.build_escape_heading_seed(
                                start_cy, start_sy, dx / n, dy / n, v_max, vy_max, w_max,
                            );
                            self.push_cand(&mut idx, cap, seq);
                        }
                    }
                }
                for &(v1, v2) in &[(0.85_f64, 0.95_f64), (0.45, 0.75)] {
                    for &sign in &[1.0_f64, -1.0] {
                        let mut seq = [[0.0; 3]; HORIZON_STEPS];
                        for (t, u) in seq.iter_mut().enumerate() {
                            *u = if t < 6 {
                                [v1 * v_max, sign * vy_max, sign * w_max]
                            } else if t < 12 {
                                [v2 * v_max, 0.5 * sign * vy_max, -0.35 * sign * w_max]
                            } else {
                                [v2 * v_max, 0.0, 0.0]
                            };
                        }
                        self.push_cand(&mut idx, cap, seq);
                    }
                }
            }
        }

        // Compact lateral shoulder bypass anchors.
        let mid_lat = if self.pred_cache_len > 0 && ref_here_esdf < cyl_rad + 0.72 {
            (ref_here_esdf - cyl_rad - 0.10).clamp(0.46, 0.64)
        } else {
            0.64
        };
        let shoulder_pairs: &[(f64, f64, f64)] = if on_slope {
            &[
                (0.22, 0.85, 0.45),
                (-0.22, 0.85, 0.45),
                (0.45, 0.85, 0.45),
                (-0.45, 0.85, 0.45),
                (0.62, 0.65, 0.40),
                (-0.62, 0.65, 0.40),
                (0.82, 0.65, 0.40),
                (-0.82, 0.65, 0.40),
            ]
        } else {
            &[
                (0.36, 0.82, 0.35),
                (-0.36, 0.82, 0.35),
                (mid_lat, 0.88, 0.45),
                (-mid_lat, 0.88, 0.45),
                (0.78, 0.86, 0.38),
                (-0.78, 0.86, 0.38),
                (mid_lat.min(0.64), 0.50, 0.28),
                (-mid_lat.min(0.64), 0.50, 0.28),
            ]
        };
        for &(lat_off, v_frac, la_cut) in shoulder_pairs {
            let seq = self.build_shoulder_seed(
                pos,
                start_cy,
                start_sy,
                lat_off,
                la_cut,
                (v_frac * v_max).clamp(0.0, v_max),
                vy_max,
                w_max,
                HORIZON_STEPS,
            );
            if !self.push_cand(&mut idx, cap, seq) {
                break;
            }
        }

        // Wall-bounded forward shoulder-park anchors under dynamic oncoming actors.
        if !on_slope && self.pred_cache_len > 0 {
            for &(v_frac, hold_t) in &[(0.72_f64, 10usize), (0.52, 13)] {
                for &side in &[1.0_f64, -1.0] {
                    let seq = self.build_fwd_shoulder_park_seed(
                        pos,
                        start_cy,
                        start_sy,
                        side * fwd_shoulder_lat,
                        (v_frac * v_max).clamp(0.0, v_max),
                        vy_max,
                        w_max,
                        hold_t,
                    );
                    if !self.push_cand(&mut idx, cap, seq) {
                        break;
                    }
                }
            }
        }
        idx
    }

    /// Estimate upcoming horizontal path curvature `kappa` (rad/m) over `[s_cur, s_cur + 1.0 m]`.
    #[inline]
    pub(super) fn ref_lookahead_kappa(&self, s_cur: f64) -> f64 {
        if self.ref_is_straight || self.ref_len < 4 {
            return 0.0;
        }
        let last = self.ref_len - 1;
        let i0 = (((s_cur - self.ref_local[0].s) * (1.0 / REF_SAMPLE_STEP_M)).floor() as isize)
            .clamp(0, last as isize) as usize;
        if i0 >= last {
            return 0.0;
        }
        let ra = self.ref_local[i0];
        let mut max_kappa = 0.0_f64;
        for step in [3usize, 5usize] {
            let ib = (i0 + step).min(last);
            let rb = self.ref_local[ib];
            let ds = rb.s - ra.s;
            if ib <= i0 || ds < 0.20 {
                continue;
            }
            let cos_b = (ra.tan_cos * rb.tan_cos + ra.tan_sin * rb.tan_sin).clamp(-1.0, 1.0);
            if cos_b < 0.96 {
                max_kappa = max_kappa.max((2.0 * (1.0 - cos_b)).max(0.0).sqrt() / ds);
            }
        }
        max_kappa
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_pursuit_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        _start_s: f64,
        _d_goal_xy: f64,
        v_cap: f64,
        vy_max: f64,
        vy_clear: f64,
        w_max: f64,
        curv_shape: bool,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
        let mut hint = 0usize;
        let la = (0.45 + 0.35 * v_cap).clamp(0.45, 0.90);

        for step_u in &mut seq {
            let (s_cur, _, _, _, _, _, _, _, nh) = self.project_local(sx, sy, hint);
            hint = nh;
            let target = self.sample_ref_at_s((s_cur + la).min(self.ref_total_s));
            let (dx, dy) = (target[0] - sx, target[1] - sy);
            let dist_sq = dx * dx + dy * dy;
            if dist_sq <= 0.0064 {
                continue;
            }
            let (err_fwd, err_lat) = (cy * dx + s_y * dy, -s_y * dx + cy * dy);
            let yaw_err = err_lat.atan2(err_fwd);
            let eff_yaw_err = if self.align_turn_dir != 0 && yaw_err.abs() > PI - 0.50 {
                yaw_err.abs() * (self.align_turn_dir as f64)
            } else {
                yaw_err
            };
            let wz = (1.9 * eff_yaw_err).clamp(-w_max, w_max);
            let align_scale = align_ramp(yaw_err.abs(), 0.30, 1.10, 0.0);
            let v_curv = if curv_shape {
                let kappa = self.ref_lookahead_kappa(s_cur);
                if kappa > 0.35 {
                    (0.88 * w_max / kappa)
                        .min((0.80 / kappa).sqrt())
                        .clamp(0.45 * v_cap, v_cap)
                } else {
                    v_cap
                }
            } else {
                v_cap
            };
            let vx = (v_curv * align_scale * (dist_sq.sqrt() * (1.0 / 0.45)).clamp(0.25, 1.0))
                .clamp(0.0, v_cap);
            let vy = if align_scale > 0.25 && vy_max >= vy_clear {
                let raw_vy = (0.45 * err_lat).clamp(-vy_max, vy_max);
                if raw_vy.abs() >= vy_clear { raw_vy } else { 0.0 }
            } else {
                0.0
            };
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, vy, wz);
        }
        seq
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_shoulder_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        lateral_offset_m: f64,
        la_cut: f64,
        v_cap: f64,
        vy_max: f64,
        w_max: f64,
        hold_after_t: usize,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
        let mut hint = 0usize;
        let la_cruise = (0.35 + 0.20 * v_cap).clamp(0.35, 0.55);

        for (t, step_u) in seq.iter_mut().enumerate() {
            let (s_cur, _, signed_cross, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
            hint = nh;
            let lat_rem = (lateral_offset_m - signed_cross).abs();
            if t >= hold_after_t && lat_rem < 0.14 {
                let wz = (2.2 * yaw_to_dir(cy, s_y, tc, ts)).clamp(-w_max, w_max);
                *step_u = [0.0, 0.0, wz];
                step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, 0.0, 0.0, wz);
                continue;
            }
            let la = if lat_rem > 0.22 { la_cut } else { la_cruise };
            let base = self.sample_ref_at_s((s_cur + la).min(self.ref_total_s));
            let (dx, dy) = (
                base[0] - lateral_offset_m * ts - sx,
                base[1] + lateral_offset_m * tc - sy,
            );
            if dx * dx + dy * dy <= 0.0064 {
                continue;
            }
            let (err_fwd, err_lat) = (cy * dx + s_y * dy, -s_y * dx + cy * dy);
            let yaw_err = err_lat.atan2(err_fwd);
            let wz_gain = if !self.ref_is_flat || self.pred_cache_len > 0 { 2.6 } else { 2.4 };
            let wz = (wz_gain * yaw_err).clamp(-w_max, w_max);
            let vx = (v_cap * align_ramp(yaw_err.abs(), 0.45, 1.25, 0.25)).clamp(0.0, v_cap);
            let vy = (0.85 * err_lat).clamp(-vy_max, vy_max);
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
        }
        seq
    }

    /// Wall-bounded forward S-pull seed onto `target_lat`, then brake parallel to corridor.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_fwd_shoulder_park_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        target_lat: f64,
        v_cap: f64,
        vy_max: f64,
        w_max: f64,
        hold_after_t: usize,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
        let mut hint = 0usize;

        for (t, step_u) in seq.iter_mut().enumerate() {
            let (_, _, signed_cross, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
            hint = nh;
            let yaw_err = yaw_to_dir(cy, s_y, tc, ts);
            let lat_err = signed_cross - target_lat;
            let parked = (t >= hold_after_t && lat_err.abs() < 0.14)
                || (lat_err.abs() < 0.06 && yaw_err.abs() < 0.12);
            let (vx, vy, wz) = if parked {
                (0.0, (-1.2 * lat_err).clamp(-vy_max, vy_max), (2.4 * yaw_err).clamp(-w_max, w_max))
            } else {
                let des_ang = (-1.15 * lat_err).clamp(-0.34, 0.34);
                let wz = (2.8 * (yaw_err + des_ang)).clamp(-w_max, w_max);
                let vy = (-1.85 * lat_err).clamp(-vy_max, vy_max);
                (v_cap, vy, wz)
            };
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.45 * vy, wz);
        }
        seq
    }

    /// Controlled reverse-yield seeds for dynamic bottlenecks, open halls, and axial stair retreat.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_reverse_yield_seeds(
        &mut self,
        start_idx: usize,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        v_rev_max: f64,
        vy_max: f64,
        w_max: f64,
        narrow_bottleneck: bool,
        tucked_on_shoulder: bool,
        shoulder_room_m: f64,
        wall_pad: f64,
        axial_only: bool,
    ) -> usize {
        let mut idx = start_idx;
        if axial_only {
            let vy_lim = vy_max.min(0.05);
            let w_lim = w_max.min(0.45);
            for &v_frac in &[1.0_f64, 0.70, 0.45] {
                let vx = -(v_frac * v_rev_max);
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
                let mut hint = 0usize;
                for step_u in &mut seq {
                    let (_, _, signed_cross, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
                    hint = nh;
                    let wz = (1.8 * yaw_to_dir(cy, s_y, tc, ts) + 0.5 * signed_cross)
                        .clamp(-w_lim, w_lim);
                    let vy = (-0.5 * signed_cross).clamp(-vy_lim, vy_lim);
                    *step_u = [vx, vy, wz];
                    step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
                }
                if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) {
                    break;
                }
            }
            return idx;
        }

        if tucked_on_shoulder && !narrow_bottleneck && shoulder_room_m >= 0.55 {
            let mut hold_seq = [[0.0; 3]; HORIZON_STEPS];
            let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
            let mut hint = 0usize;
            for step_u in &mut hold_seq {
                let (_, _, _, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
                hint = nh;
                let wz = (2.0 * yaw_to_dir(cy, s_y, tc, ts))
                    .clamp(-0.65_f64.min(w_max), 0.65_f64.min(w_max));
                *step_u = [0.0, 0.0, wz];
                step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, 0.0, 0.0, wz);
            }
            let _ = self.push_cand(&mut idx, K_MAX_TOTAL, hold_seq);
        }

        // Centered straight and slight-bias reverse anchors.
        for &(v_frac, wz_bias) in &[(1.0, 0.0), (0.65, 0.0), (0.95, 0.22), (0.95, -0.22)] {
            let vx = -(v_frac * v_rev_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
            let mut hint = 0usize;
            for step_u in &mut seq {
                let (_, _, signed_cross, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
                hint = nh;
                let yaw_err = yaw_to_dir(cy, s_y, tc, ts);
                let wz = (2.0 * yaw_err + 0.8 * signed_cross + wz_bias)
                    .clamp(-0.65_f64.min(w_max), 0.65_f64.min(w_max));
                let vy = (-0.75 * signed_cross).clamp(-vy_max, vy_max);
                *step_u = [vx, vy, wz];
                step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
            }
            if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) {
                break;
            }
        }

        // Smooth reverse S-park pair for tight choke pullouts.
        let wz_s = 0.85_f64.min(w_max);
        for &(side, delay_t) in &[(1.0_f64, 0usize), (-1.0, 0), (1.0, 3), (-1.0, 3)] {
            if delay_t > 0 && !narrow_bottleneck {
                continue;
            }
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            let vx_swing = -(0.95 * v_rev_max);
            let vx_align = -(0.52 * v_rev_max);
            for (t, step_u) in seq.iter_mut().enumerate() {
                *step_u = if t < delay_t {
                    [vx_swing, 0.0, 0.0]
                } else if t < delay_t + 7 {
                    [vx_swing, -side * vy_max, side * wz_s]
                } else if t < delay_t + 13 {
                    [vx_align, -side * vy_max, -side * wz_s]
                } else {
                    [0.0; 3]
                };
            }
            if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) {
                break;
            }
        }

        // Closed-loop wall-bounded shoulder-lane reverse anchors.
        let shoulder_max = (shoulder_room_m - wall_pad).clamp(0.18, 0.90);
        let shoulder_inner = (shoulder_max - 0.07).max(0.14);
        for &side in &[-1.0_f64, 1.0] {
            for &(v_frac, target_lat, max_ang, stop_t) in &[
                (1.0_f64, shoulder_max, 0.34, HORIZON_STEPS),
                (1.0, shoulder_inner, 0.28, HORIZON_STEPS),
                (0.80, shoulder_max, 0.34, 12),
                (0.45, shoulder_max, 0.34, 6),
            ] {
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
                let mut hint = 0usize;
                for (t, step_u) in seq.iter_mut().enumerate() {
                    if t >= stop_t {
                        continue;
                    }
                    let (_, _, signed_cross, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
                    hint = nh;
                    let yaw_err = yaw_to_dir(cy, s_y, tc, ts);
                    let lat_err = signed_cross - side * target_lat;
                    let des_ang = (1.25 * lat_err).clamp(-max_ang, max_ang);
                    let wz = (2.8 * (yaw_err + des_ang)).clamp(-w_max, w_max);
                    let vx = -(v_frac * v_rev_max);
                    let vy = (-1.85 * lat_err).clamp(-vy_max, vy_max);
                    *step_u = [vx, vy, wz];
                    step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.45 * vy, wz);
                }
                if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) {
                    break;
                }
            }
        }

        // Open-bay oblique pullout, straighten-and-park, and threat-directed retreat.
        if !narrow_bottleneck && shoulder_room_m >= 0.95 {
            let wz_oblique = 0.62_f64.min(w_max);
            for &side in &[1.0_f64, -1.0] {
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                for (t, u) in seq.iter_mut().enumerate() {
                    *u = [-v_rev_max, -side * vy_max, if t < 6 { side * wz_oblique } else { 0.0 }];
                }
                self.push_cand(&mut idx, K_MAX_TOTAL, seq);
            }
            for &side_y in &[-1.0_f64, 1.0] {
                self.push_cand(&mut idx, K_MAX_TOTAL, [[-v_rev_max, side_y * vy_max, 0.0]; HORIZON_STEPS]);
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
                let mut hint = 0usize;
                for (t, step_u) in seq.iter_mut().enumerate() {
                    if t >= 11 {
                        continue;
                    }
                    let (_, _, _, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
                    hint = nh;
                    let wz = (2.2 * yaw_to_dir(cy, s_y, tc, ts)).clamp(-w_max, w_max);
                    let vx = -(0.60 * v_rev_max) * (1.0 - (t as f64) * 0.06);
                    let vy = (side_y * vy_max).clamp(-vy_max, vy_max);
                    *step_u = [vx, vy, wz];
                    step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
                }
                self.push_cand(&mut idx, K_MAX_TOTAL, seq);
            }
        }
        if !narrow_bottleneck && self.pred_cache_len > 0 {
            if let Some((away, perp)) = self.urgent_threat_escape_axes(pos) {
                for [dx, dy] in [away, perp, [-perp[0], -perp[1]]] {
                    let n = dx.hypot(dy);
                    if n <= 1e-4 {
                        continue;
                    }
                    let (ux, uy) = (dx / n, dy / n);
                    let mut seq = [[0.0; 3]; HORIZON_STEPS];
                    let (mut cy, mut s_y) = (start_cy, start_sy);
                    for step_u in &mut seq {
                        let fwd_proj = cy * ux + s_y * uy;
                        let lat_proj = -s_y * ux + cy * uy;
                        let wz = (2.0 * (-lat_proj).atan2(-fwd_proj)).clamp(-w_max, w_max);
                        let vx = if fwd_proj <= 0.25 { -v_rev_max } else { -(0.65 * v_rev_max) };
                        let vy = (lat_proj * vy_max * 1.4).clamp(-vy_max, vy_max);
                        *step_u = [vx, vy, wz];
                        let (mut ox, mut oy) = (0.0, 0.0);
                        step_se2(&mut ox, &mut oy, &mut cy, &mut s_y, 0.0, 0.0, wz);
                    }
                    if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) {
                        break;
                    }
                }
            }
        }
        idx
    }

    /// True if any tracked dynamic prediction enters `hard_r + 0.05 m` of current pose within 1.5 s.
    pub(super) fn threat_hits_stationary(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        cyl_off: f64,
    ) -> bool {
        let (fx, fy) = (pos[0] + cyl_off * start_cy, pos[1] + cyl_off * start_sy);
        let (rx, ry) = (pos[0] - cyl_off * start_cy, pos[1] - cyl_off * start_sy);
        for p in &self.pred_cache[..self.pred_cache_len] {
            if pos[2] < p.min_z || pos[2] > p.max_z {
                continue;
            }
            let r_lim_sq = (p.hard_r + 0.05) * (p.hard_r + 0.05);
            for &[px, py] in &p.end_xy[..15.min(HORIZON_STEPS)] {
                let d_sq = ((fx - px) * (fx - px) + (fy - py) * (fy - py))
                    .min((rx - px) * (rx - px) + (ry - py) * (ry - py));
                if d_sq <= r_lim_sq {
                    return true;
                }
            }
        }
        false
    }

    /// Find the most urgent closing dynamic threat and return `(away_unit, perp_unit)` escape axes.
    pub(super) fn urgent_threat_escape_axes(&self, pos: [f64; 3]) -> Option<([f64; 2], [f64; 2])> {
        let mut best_score = f64::INFINITY;
        let (mut best_away, mut best_perp) = ([0.0; 2], [0.0; 2]);
        for p in &self.pred_cache[..self.pred_cache_len] {
            if pos[2] < p.min_z || pos[2] > p.max_z {
                continue;
            }
            let (rx, ry) = (pos[0] - p.curr_xy[0], pos[1] - p.curr_xy[1]);
            let dist = rx.hypot(ry);
            if dist > p.hard_r + 3.2 || dist < 1e-4 {
                continue;
            }
            let vx = (p.end_xy[3][0] - p.end_xy[0][0]) / (3.0 * HORIZON_DT_S);
            let vy = (p.end_xy[3][1] - p.end_xy[0][1]) / (3.0 * HORIZON_DT_S);
            let v_sq = vx * vx + vy * vy;
            if (rx * vx + ry * vy) / dist <= 0.08 && dist > p.hard_r + 0.85 {
                continue;
            }
            let t_ca = if v_sq > 0.02 { ((rx * vx + ry * vy) / v_sq).clamp(0.0, 2.2) } else { 0.0 };
            let (mx, my) = (rx - vx * t_ca, ry - vy * t_ca);
            let miss = mx.hypot(my) - p.hard_r;
            if miss > 0.85 && dist > p.hard_r + 1.0 {
                continue;
            }
            let score = t_ca + 0.8 * miss.max(0.0) + 0.15 * dist;
            if score < best_score {
                best_score = score;
                let inv_d = 1.0 / dist;
                best_away = [rx * inv_d, ry * inv_d];
                let v_mag = v_sq.sqrt();
                best_perp = if v_mag > 0.12 {
                    let (px, py) = (-vy / v_mag, vx / v_mag);
                    if px * mx + py * my >= 0.0 { [px, py] } else { [-px, -py] }
                } else {
                    [-best_away[1], best_away[0]]
                };
            }
        }
        best_score.is_finite().then_some((best_away, best_perp))
    }

    /// Agile closed-loop turn-and-sprint escape seed along unit world heading `(dir_x, dir_y)`.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_escape_heading_seed(
        &self,
        start_cy: f64,
        start_sy: f64,
        dir_x: f64,
        dir_y: f64,
        v_cap: f64,
        vy_max: f64,
        w_max: f64,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut cy, mut s_y) = (start_cy, start_sy);
        for step_u in &mut seq {
            let fwd_proj = cy * dir_x + s_y * dir_y;
            let lat_proj = -s_y * dir_x + cy * dir_y;
            let yaw_err = lat_proj.atan2(fwd_proj);
            let wz = (2.8 * yaw_err).clamp(-w_max, w_max);
            let vx = (v_cap * align_ramp(yaw_err.abs(), 0.45, 1.25, 0.0)).clamp(0.0, v_cap);
            let vy = (lat_proj * vy_max * 1.4).clamp(-vy_max, vy_max);
            *step_u = [vx, vy, wz];
            let (mut ox, mut oy) = (0.0, 0.0);
            step_se2(&mut ox, &mut oy, &mut cy, &mut s_y, 0.0, 0.0, wz);
        }
        seq
    }

    /// Reverse-arc / 3-point-turn seeds for narrow static dead-end bays or misaligned doorways.
    pub(super) fn build_static_backout_seeds(
        &mut self,
        start_idx: usize,
        v_back_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        let specs: [(f64, f64, usize, f64); 8] = [
            (-0.55, 0.0, HORIZON_STEPS, 0.0),
            (-1.00, 0.0, HORIZON_STEPS, 0.0),
            (-0.75, 0.40, HORIZON_STEPS, 0.40),
            (-0.75, -0.40, HORIZON_STEPS, -0.40),
            (-0.75, 0.0, 6, 0.55),
            (-0.75, 0.0, 6, -0.55),
            (-0.65, 0.45, 7, -0.55),
            (-0.65, -0.45, 7, 0.55),
        ];
        let mut idx = start_idx;
        for &(vf, wf, rev_steps, post_wf) in &specs {
            let vx = (vf * v_back_max).clamp(-v_back_max, 0.0);
            let wz = (wf * w_max).clamp(-w_max, w_max);
            let post_wz = (post_wf * w_max).clamp(-w_max, w_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            for (t, u) in seq.iter_mut().enumerate() {
                *u = if t < rev_steps { [vx, 0.0, wz] } else { [0.0, 0.0, post_wz] };
            }
            if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) {
                break;
            }
        }
        if vy_max > 0.05 {
            let vx = (-0.55 * v_back_max).clamp(-v_back_max, 0.0);
            for &sy in &[1.0_f64, -1.0] {
                let vy = (0.70 * sy * vy_max).clamp(-vy_max, vy_max);
                self.push_cand(&mut idx, K_MAX_TOTAL, [[vx, vy, 0.0]; HORIZON_STEPS]);
            }
        }
        idx
    }

    pub(super) fn build_parallel_lane_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        vx: f64,
        vy_bias: f64,
        w_max: f64,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
        let mut hint = 0usize;
        for (t, step_u) in seq.iter_mut().enumerate() {
            let (_, _, _, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
            hint = nh;
            let wz = (2.2 * yaw_to_dir(cy, s_y, tc, ts)).clamp(-w_max, w_max);
            let vy = if t < 6 { vy_bias } else { 0.0 };
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
        }
        seq
    }
}

struct Xorshift64(u64);

impl Xorshift64 {
    #[inline]
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    #[inline]
    fn uniform_01(&mut self) -> f64 {
        let bits = (self.next_u64() >> 11).max(1);
        (bits as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    #[inline]
    fn normal_pair(&mut self) -> (f64, f64) {
        let u1 = self.uniform_01().max(1e-12);
        let u2 = self.uniform_01();
        let r = (-2.0 * u1.ln()).sqrt();
        let (s, c) = (2.0 * PI * u2).sin_cos();
        (r * c, r * s)
    }
}
