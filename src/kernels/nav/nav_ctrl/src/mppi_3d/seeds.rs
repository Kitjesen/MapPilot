//! Compact geometric anchor seeds and per-tick deterministic AR(1) Gaussian MPPI sampler.
//!
//! Aligned with ROS2 Nav2 MPPI + CMU local_planner: warm-start + AR(1) Gaussian noise +
//! minimal uniform motion-primitive anchors (no scenario-specific choreography scripts).

use super::rollout::step_se2;
use super::*;

#[inline(always)]
fn align_ramp(ay: f64, lo: f64, hi: f64, floor: f64) -> f64 {
    if ay >= hi { floor } else if ay <= lo { 1.0 } else { 1.0 - (1.0 - floor) * (ay - lo) / (hi - lo) }
}

#[inline(always)]
fn piecewise_seq(t1: usize, u1: [f64; 3], t2: usize, u2: [f64; 3], u3: [f64; 3]) -> [[f64; 3]; HORIZON_STEPS] {
    let mut seq = [u3; HORIZON_STEPS];
    let (n1, n2) = (t1.min(HORIZON_STEPS), t2.min(HORIZON_STEPS));
    seq[..n1].fill(u1);
    if n2 > n1 { seq[n1..n2].fill(u2); }
    seq
}

#[inline(always)]
pub(super) fn bounded_reverse_limit(v_max: f64) -> f64 {
    (0.35 * v_max).min(0.30).max(0.0)
}

impl Mppi3dController {
    #[inline(always)]
    fn push_cand(&mut self, idx: &mut usize, cap: usize, seq: [[f64; 3]; HORIZON_STEPS]) -> bool {
        if *idx >= cap { return false; }
        self.candidates[*idx] = seq;
        *idx += 1;
        true
    }

    fn push_arc_fan(&mut self, idx: &mut usize, cap: usize, vx: f64, w_max: f64, wfs: &[f64]) {
        for &wf in wfs {
            self.push_cand(idx, cap, [[vx, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS]);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn push_dir_seeds(
        &mut self, idx: &mut usize, cap: usize, start_cy: f64, start_sy: f64,
        v_cap: f64, vy_max: f64, w_max: f64, reverse: bool, dirs: &[[f64; 2]],
    ) {
        for &[dx, dy] in dirs {
            let n = dx.hypot(dy);
            if n > 1e-4 && !self.push_cand(idx, cap, build_dir_seed(start_cy, start_sy, dx / n, dy / n, v_cap, vy_max, w_max, reverse)) {
                break;
            }
        }
    }

    /// Generate fresh temporally-correlated AR(1) Gaussian trajectories per tick
    /// using deterministic `Xorshift64` state (zero heap allocations).
    #[allow(clippy::too_many_arguments)]
    pub(super) fn append_noise_candidates(
        &mut self, start_idx: usize, noise_count: usize, center: &[[f64; 3]; HORIZON_STEPS],
        v_lo: f64, v_max: f64, vy_max: f64, w_max: f64,
    ) -> usize {
        const ALPHA: f64 = 0.78;
        const BETA: f64 = 0.6257795; // sqrt(1 - 0.78^2)
        let mut rng = Xorshift64(self.rng_state);
        let mut idx = start_idx;
        for k in 0..noise_count.min(K_NOISE_TOTAL) {
            if idx >= K_MAX_TOTAL { break; }
            let (sx, sy, sw) = if k < 64 { (0.06, 0.08, 0.08) }
                else if k < K_FINE_NOISE { (0.24, 0.28, 0.30) }
                else { (0.48, 0.58, 0.68) };
            let (n0, n1) = rng.normal_pair();
            let (n2, mut spare) = rng.normal_pair();
            let (mut has_spare, mut state) = (true, [n0, n1, n2]);
            let dst = &mut self.candidates[idx];
            for t in 0..HORIZON_STEPS {
                for s in &mut state {
                    let z = if has_spare { has_spare = false; spare }
                        else { let (a, b) = rng.normal_pair(); (spare, has_spare) = (b, true); a };
                    *s = ALPHA * *s + BETA * z;
                }
                dst[t] = [
                    (center[t][0] + (state[0] * sx).clamp(-1.0, 1.0) * v_max).clamp(v_lo, v_max),
                    (center[t][1] + (state[1] * sy).clamp(-1.0, 1.0) * vy_max).clamp(-vy_max, vy_max),
                    (center[t][2] + (state[2] * sw).clamp(-1.0, 1.0) * w_max).clamp(-w_max, w_max),
                ];
            }
            idx += 1;
        }
        self.rng_state = rng.0;
        idx
    }

    /// Build compact uniform motion-primitive anchors (warm-start, pursuit, stop, ±yaw,
    /// forward/slow arcs, S-curves, bounded reverse, ±vy sidesteps).
    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_core_seeds(
        &mut self, pos: [f64; 3], start_cy: f64, start_sy: f64, v_lo: f64,
        v_max: f64, vy_max: f64, w_max: f64, on_slope: bool, shoulder_lat: f64,
    ) -> usize {
        let mut idx = 0usize;

        // Seed 0: clamped warm-start anchor.
        let mut warm = self.u_seq;
        for u in &mut warm {
            *u = [u[0].clamp(v_lo, v_max), u[1].clamp(-vy_max, vy_max), u[2].clamp(-w_max, w_max)];
        }
        self.push_cand(&mut idx, K_MAX_SEEDS, warm);

        // Seeds 1..=3: pure pursuit (1.0x), curvature-pre-shaped (0.55x), and static blind-zone creep.
        let is_dyn = self.pred_cache_len > 0;
        let pursuit_caps: &[(f64, bool)] = if is_dyn {
            &[(v_max, false), (v_max * 0.55, true)]
        } else {
            &[(v_max, false), (v_max * 0.55, true), ((v_max * 0.28).min(0.24), true)]
        };
        for &(v_cap, curv_shape) in pursuit_caps {
            let seq = self.build_shoulder_seed(
                pos, start_cy, start_sy, 0.0, 0.0, v_cap, vy_max, w_max, HORIZON_STEPS, false, curv_shape,
            );
            self.push_cand(&mut idx, K_MAX_SEEDS, seq);
        }

        // CMU local_planner style symmetric ±lateral-offset parallel-lane pursuit seeds.
        let sh_mid = (0.72 * shoulder_lat).clamp(0.48, 0.78);
        let lat_specs: &[(f64, f64, usize, f64, bool)] = if on_slope {
            &[(0.14, 0.55, HORIZON_STEPS, 0.40, false), (0.36, 0.75, HORIZON_STEPS, 0.40, false), (0.70, 0.75, HORIZON_STEPS, 0.40, false)]
        } else if is_dyn {
            &[
                (0.36, 0.82, HORIZON_STEPS, 0.42, false), (sh_mid, 0.88, HORIZON_STEPS, 0.42, false),
                (shoulder_lat, 0.85, HORIZON_STEPS, 0.42, false), (shoulder_lat, 0.78, 10, 0.16, true),
            ]
        } else {
            &[
                (0.14, 0.50, HORIZON_STEPS, 0.40, false), (0.30, 0.65, HORIZON_STEPS, 0.40, false),
                (0.55, 0.85, HORIZON_STEPS, 0.40, false), (0.88, 0.75, HORIZON_STEPS, 0.40, false),
            ]
        };
        for &(lat_mag, v_frac, hold_t, la_cut, sharp_cut) in lat_specs {
            for sgn in [1.0_f64, -1.0] {
                let seq = self.build_shoulder_seed(
                    pos, start_cy, start_sy, sgn * lat_mag, la_cut, v_max * v_frac, vy_max, w_max, hold_t, sharp_cut, false,
                );
                self.push_cand(&mut idx, K_MAX_SEEDS, seq);
            }
        }

        // Stop, ±yaw in-place rotations, and turn-then-advance cornering primitives.
        self.push_arc_fan(&mut idx, K_MAX_SEEDS, 0.0, w_max, &[0.0, 0.90, -0.90, 0.55, -0.55]);
        if !on_slope {
            for &s in &[1.0_f64, -1.0] {
                self.push_cand(&mut idx, K_MAX_SEEDS, piecewise_seq(
                    5, [0.0, 0.0, s * 0.90 * w_max], 5, [0.0; 3], [0.55 * v_max, 0.0, s * 0.25 * w_max],
                ));
            }
        }

        // Forward cruise + slow-precision + static-creep uniform arc fans.
        self.push_arc_fan(&mut idx, K_MAX_SEEDS, v_max, w_max, &[0.0, 0.16, -0.16, 0.38, -0.38, 0.75, -0.75]);
        self.push_arc_fan(&mut idx, K_MAX_SEEDS, (0.45 * v_max).clamp(0.0, v_max), w_max, &[0.0, 0.35, -0.35, 0.75, -0.75]);
        if !is_dyn {
            self.push_arc_fan(&mut idx, K_MAX_SEEDS, 0.24_f64.min(v_max).max(0.0), w_max, &[0.0, 0.45, -0.45]);
        }

        // Symmetric S-curve dodge pairs.
        let vx_s = (0.55 * v_max).clamp(0.0, v_max);
        for &(w1, w2) in &[(0.72_f64, -0.45), (-0.72, 0.45), (0.95, -0.62), (-0.95, 0.62)] {
            self.push_cand(&mut idx, K_MAX_SEEDS, piecewise_seq(
                4, [vx_s, 0.0, (w1 * w_max).clamp(-w_max, w_max)],
                9, [vx_s, 0.0, (w2 * w_max).clamp(-w_max, w_max)], [vx_s, 0.0, 0.0],
            ));
        }

        // Holonomic lateral sidestep + forward-oblique primitives.
        if vy_max > 0.02 {
            let vx_lat = (0.48 * v_max).clamp(0.0, v_max);
            for &sy in &[1.0_f64, -1.0] {
                self.push_cand(&mut idx, K_MAX_SEEDS, [[vx_lat, sy * vy_max, 0.0]; HORIZON_STEPS]);
                self.push_cand(&mut idx, K_MAX_SEEDS, [[0.0, sy * vy_max, 0.0]; HORIZON_STEPS]);
            }
        }

        // Threat-aligned geometric escape directions under dynamic actors.
        if is_dyn && !on_slope {
            if let Some((away, perp)) = self.threat_escape_axes(pos) {
                self.push_dir_seeds(&mut idx, K_MAX_SEEDS, start_cy, start_sy, v_max, vy_max, w_max, false, &[
                    perp, [-perp[0], -perp[1]], away,
                    [away[0] + 0.75 * perp[0], away[1] + 0.75 * perp[1]],
                    [away[0] - 0.75 * perp[0], away[1] - 0.75 * perp[1]],
                ]);
            }
        }

        if v_lo < -0.02 {
            idx = self.append_static_backout_seeds(idx, K_MAX_SEEDS, v_lo.max(-0.55), v_max, vy_max, w_max);
        }
        idx
    }

    /// Append compact bounded reverse + 3-point micro-backout primitives for tight doorways and landings.
    pub(super) fn append_static_backout_seeds(
        &mut self, start_idx: usize, cap: usize, vr: f64, v_max: f64, vy_max: f64, w_max: f64,
    ) -> usize {
        let mut idx = start_idx;
        self.push_arc_fan(&mut idx, cap, vr, w_max, &[0.0, 0.45, -0.45]);
        for &s in &[1.0_f64, -1.0] {
            self.push_cand(&mut idx, cap, piecewise_seq(6, [vr, 0.0, 0.0], 6, [0.0; 3], [0.0, 0.0, s * 0.85 * w_max]));
            self.push_cand(&mut idx, cap, piecewise_seq(
                6, [vr, 0.0, s * 0.55 * w_max], 6, [0.0; 3], [0.45 * v_max, 0.0, -s * 0.70 * w_max],
            ));
        }
        if vy_max > 0.02 {
            for &sy in &[1.0_f64, -1.0] {
                self.push_cand(&mut idx, cap, [[0.75 * vr, sy * vy_max, 0.0]; HORIZON_STEPS]);
            }
        }
        idx
    }

    /// Roll a corridor-referenced SE(2) control sequence using `(yaw_err, signed_cross) -> [vx, vy, wz]`.
    fn roll_local_se2(
        &self, pos: [f64; 3], start_cy: f64, start_sy: f64, stop_t: usize, vy_scale: f64,
        mut ctrl: impl FnMut(f64, f64) -> [f64; 3],
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y, mut hint) = (pos[0], pos[1], start_cy, start_sy, 0usize);
        for (t, step_u) in seq.iter_mut().enumerate() {
            if t >= stop_t { break; }
            let (_, _, signed_cross, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
            hint = nh;
            let yaw_err = (cy * ts - s_y * tc).atan2(cy * tc + s_y * ts);
            let u = ctrl(yaw_err, signed_cross);
            *step_u = u;
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, u[0], vy_scale * u[1], u[2]);
        }
        seq
    }

    /// Compact reverse-yield primitives: axial stair retreat, corridor-aligned reverse,
    /// wall-bounded shoulder pullout, and open-hall threat-axis retreat.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_reverse_yield_seeds(
        &mut self, start_idx: usize, pos: [f64; 3], start_cy: f64, start_sy: f64,
        v_rev_max: f64, vy_max: f64, w_max: f64, shoulder_room_m: f64, wall_pad: f64, axial_only: bool,
    ) -> usize {
        let mut idx = start_idx;
        let sim_vy_scale = if self.pred_cache_len > 0 { 0.35 } else { 1.0 };
        if axial_only {
            let (vy_lim, w_lim) = (vy_max.min(0.05), w_max.min(0.45));
            for &v_frac in &[1.0_f64, 0.70, 0.45] {
                let seq = self.roll_local_se2(pos, start_cy, start_sy, HORIZON_STEPS, sim_vy_scale, |ye, sc| {
                    [-(v_frac * v_rev_max), (-0.5 * sc).clamp(-vy_lim, vy_lim), (1.8 * ye + 0.5 * sc).clamp(-w_lim, w_lim)]
                });
                if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) { break; }
            }
            return idx;
        }

        let w_cor = 0.65_f64.min(w_max);
        for &(v_frac, wz_bias) in &[(1.0, 0.0), (0.65, 0.0), (0.95, 0.22), (0.95, -0.22)] {
            let seq = self.roll_local_se2(pos, start_cy, start_sy, HORIZON_STEPS, sim_vy_scale, |ye, sc| {
                [-(v_frac * v_rev_max), (-0.75 * sc).clamp(-vy_max, vy_max), (2.0 * ye + 0.8 * sc + wz_bias).clamp(-w_cor, w_cor)]
            });
            if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) { break; }
        }

        let shoulder_max = (shoulder_room_m - wall_pad).clamp(0.18, 0.85);
        for &side in &[-1.0_f64, 1.0] {
            for &(v_frac, stop_t) in &[(1.0_f64, HORIZON_STEPS), (0.80, 12usize)] {
                let seq = self.roll_local_se2(pos, start_cy, start_sy, stop_t, 0.45, |ye, sc| {
                    let lat_err = sc - side * shoulder_max;
                    let wz = (2.8 * (ye + (1.25 * lat_err).clamp(-0.34, 0.34))).clamp(-w_max, w_max);
                    [-(v_frac * v_rev_max), (-1.85 * lat_err).clamp(-vy_max, vy_max), wz]
                });
                if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) { break; }
            }
            let wz_s = 0.85_f64.min(w_max);
            let swing = piecewise_seq(
                7, [-(0.95 * v_rev_max), -side * vy_max, side * wz_s],
                13, [-(0.52 * v_rev_max), -side * vy_max, -side * wz_s], [0.0; 3],
            );
            if !self.push_cand(&mut idx, K_MAX_TOTAL, swing) { break; }
        }

        if shoulder_room_m >= 0.90 && self.pred_cache_len > 0 {
            if let Some((away, perp)) = self.threat_escape_axes(pos) {
                self.push_dir_seeds(&mut idx, K_MAX_TOTAL, start_cy, start_sy, v_rev_max, vy_max, w_max, true, &[
                    away, perp, [-perp[0], -perp[1]],
                ]);
            }
        }
        idx
    }

    fn threat_escape_axes(&self, pos: [f64; 3]) -> Option<([f64; 2], [f64; 2])> {
        let (mut best_score, mut best_away, mut best_perp) = (f64::INFINITY, [0.0; 2], [0.0; 2]);
        for p in &self.pred_cache[..self.pred_cache_len] {
            if pos[2] < p.min_z || pos[2] > p.max_z { continue; }
            let (rx, ry) = (pos[0] - p.curr_xy[0], pos[1] - p.curr_xy[1]);
            let dist = rx.hypot(ry);
            if !(1e-4..=4.5).contains(&dist) { continue; }
            let [vx, vy] = p.vel_xy;
            let v_sq = vx * vx + vy * vy;
            let t_ca = if v_sq > 0.02 { ((rx * vx + ry * vy) / v_sq).clamp(0.0, 2.2) } else { 0.0 };
            let (mx, my) = (rx - vx * t_ca, ry - vy * t_ca);
            let miss = mx.hypot(my) - p.hard_r;
            if miss > 0.85 && dist > p.hard_r + 1.0 { continue; }
            let score = t_ca + 0.8 * miss.max(0.0) + 0.15 * dist;
            if score < best_score {
                best_score = score;
                best_away = [rx / dist, ry / dist];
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

    /// Estimate upcoming horizontal path curvature `kappa` (rad/m) over `[s_cur, s_cur + 1.0 m]`.
    #[inline]
    pub(super) fn ref_lookahead_kappa(&self, s_cur: f64) -> f64 {
        if self.ref_is_straight || self.ref_len < 4 { return 0.0; }
        let last = self.ref_len - 1;
        let i0 = (((s_cur - self.ref_local[0].s) * (1.0 / REF_SAMPLE_STEP_M)).floor() as isize)
            .clamp(0, last as isize) as usize;
        if i0 >= last { return 0.0; }
        let ra = self.ref_local[i0];
        let mut max_kappa = 0.0_f64;
        for step in [3usize, 5usize] {
            let ib = (i0 + step).min(last);
            let rb = self.ref_local[ib];
            let ds = rb.s - ra.s;
            if ib <= i0 || ds < 0.20 { continue; }
            let cos_b = (ra.tan_cos * rb.tan_cos + ra.tan_sin * rb.tan_sin).clamp(-1.0, 1.0);
            if cos_b < 0.96 {
                max_kappa = max_kappa.max((2.0 * (1.0 - cos_b)).max(0.0).sqrt() / ds);
            }
        }
        max_kappa
    }

    /// Unified lane/pursuit seed generator: when `lat_off == 0.0 && la_cut == 0.0` runs centerline
    /// pure pursuit (with optional curvature speed pre-shaping); otherwise tracks the parallel shoulder.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_shoulder_seed(
        &self, pos: [f64; 3], start_cy: f64, start_sy: f64, lat_off: f64, la_cut: f64,
        v_cap: f64, vy_max: f64, w_max: f64, hold_after_t: usize, sharp_cut: bool, curv_shape: bool,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y, mut hint) = (pos[0], pos[1], start_cy, start_sy, 0usize);
        let is_pursuit = lat_off == 0.0 && la_cut == 0.0 && hold_after_t == HORIZON_STEPS;
        let la_cruise = if is_pursuit {
            (0.45 + 0.35 * v_cap).clamp(0.45, 0.90)
        } else {
            (0.35 + 0.20 * v_cap).clamp(0.35, 0.55)
        };
        for (t, step_u) in seq.iter_mut().enumerate() {
            let (s_cur, _, signed_cross, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
            hint = nh;
            let lat_rem = (lat_off - signed_cross).abs();
            if !is_pursuit && t >= hold_after_t && lat_rem < 0.14 {
                let wz = (2.2 * (cy * ts - s_y * tc).atan2(cy * tc + s_y * ts)).clamp(-w_max, w_max);
                *step_u = [0.0, 0.0, wz];
                step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, 0.0, 0.0, wz);
                continue;
            }
            let la = if !is_pursuit && lat_rem > 0.22 { la_cut } else { la_cruise };
            let raw_t = self.sample_ref_at_s((s_cur + la).min(self.ref_total_s));
            let (dx, dy) = (raw_t[0] - ts * lat_off - sx, raw_t[1] + tc * lat_off - sy);
            let dist_sq = dx * dx + dy * dy;
            if dist_sq <= 0.0064 { continue; }
            let (err_fwd, err_lat) = (cy * dx + s_y * dy, -s_y * dx + cy * dy);
            let yaw_err = err_lat.atan2(err_fwd);
            let (vx, vy, wz, vy_step) = if is_pursuit {
                let wz = (1.9 * yaw_err).clamp(-w_max, w_max);
                let align = align_ramp(yaw_err.abs(), 0.30, 1.10, 0.0);
                let v_curv = if curv_shape {
                    let k = self.ref_lookahead_kappa(s_cur);
                    if k > 0.35 { (0.88 * w_max / k).min((0.80 / k).sqrt()).clamp(0.45 * v_cap, v_cap) } else { v_cap }
                } else {
                    v_cap
                };
                let vx = (v_curv * align * (dist_sq.sqrt() * (1.0 / 0.45)).clamp(0.25, 1.0)).clamp(0.0, v_cap);
                let vy = if align > 0.25 && vy_max > 0.02 { (0.45 * err_lat).clamp(-vy_max, vy_max) } else { 0.0 };
                (vx, vy, wz, vy)
            } else {
                let wz = (2.6 * yaw_err).clamp(-w_max, w_max);
                let v_floor = if sharp_cut && lat_rem > 0.22 { 0.0 } else { 0.30 };
                let vx = (v_cap * align_ramp(yaw_err.abs(), 0.38, 1.08, v_floor)).clamp(0.0, v_cap);
                let vy = if vy_max > 0.02 { (1.4 * err_lat).clamp(-vy_max, vy_max) } else { 0.0 };
                (vx, vy, wz, if self.pred_cache_len > 0 { 0.35 * vy } else { vy })
            };
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, vy_step, wz);
        }
        seq
    }

    #[cfg(test)]
    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_pursuit_seed(
        &self, pos: [f64; 3], start_cy: f64, start_sy: f64,
        v_cap: f64, vy_max: f64, w_max: f64, curv_shape: bool,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        self.build_shoulder_seed(pos, start_cy, start_sy, 0.0, 0.0, v_cap, vy_max, w_max, HORIZON_STEPS, false, curv_shape)
    }
}

#[allow(clippy::too_many_arguments)]
fn build_dir_seed(
    start_cy: f64, start_sy: f64, dir_x: f64, dir_y: f64,
    v_cap: f64, vy_max: f64, w_max: f64, reverse: bool,
) -> [[f64; 3]; HORIZON_STEPS] {
    let mut seq = [[0.0; 3]; HORIZON_STEPS];
    let (mut cy, mut s_y) = (start_cy, start_sy);
    for step_u in &mut seq {
        let fwd_proj = cy * dir_x + s_y * dir_y;
        let lat_proj = -s_y * dir_x + cy * dir_y;
        let (vx, wz) = if reverse {
            (
                if fwd_proj <= 0.25 { -v_cap } else { -0.65 * v_cap },
                (2.0 * (-lat_proj).atan2(-fwd_proj)).clamp(-w_max, w_max),
            )
        } else {
            let yaw_err = lat_proj.atan2(fwd_proj);
            (
                (v_cap * align_ramp(yaw_err.abs(), 0.45, 1.25, 0.0)).clamp(0.0, v_cap),
                (2.8 * yaw_err).clamp(-w_max, w_max),
            )
        };
        let vy = (lat_proj * vy_max * 1.4).clamp(-vy_max, vy_max);
        *step_u = [vx, vy, wz];
        let (mut ox, mut oy) = (0.0, 0.0);
        step_se2(&mut ox, &mut oy, &mut cy, &mut s_y, 0.0, 0.0, wz);
    }
    seq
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
        (((self.next_u64() >> 11).max(1)) as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    #[inline]
    fn normal_pair(&mut self) -> (f64, f64) {
        let r = (-2.0 * self.uniform_01().max(1e-12).ln()).sqrt();
        let (s, c) = (2.0 * PI * self.uniform_01()).sin_cos();
        (r * c, r * s)
    }
}
