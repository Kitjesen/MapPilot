//! Compact geometric anchor seeds and per-tick deterministic AR(1) Gaussian MPPI sampler.
//!
//! Aligned with ROS2 Nav2 MPPI + CMU local_planner: warm-start + AR(1) Gaussian noise +
//! minimal uniform motion-primitive anchors (no scenario-specific choreography scripts).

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
        v_lo: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        const ALPHA: f64 = 0.78;
        const BETA: f64 = 0.6257795; // sqrt(1 - 0.78^2)
        let mut rng = Xorshift64(self.rng_state);
        let mut idx = start_idx;
        for k in 0..noise_count.min(K_NOISE_TOTAL) {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let (sx, sy, sw) = if k < 64 {
                (0.06, 0.08, 0.08)
            } else if k < K_FINE_NOISE {
                (0.24, 0.28, 0.30)
            } else {
                (0.48, 0.58, 0.68)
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
                    (center[t][0] + (state[0] * sx).clamp(-1.0, 1.0) * v_max).clamp(v_lo, v_max),
                    (center[t][1] + (state[1] * sy).clamp(-1.0, 1.0) * vy_max)
                        .clamp(-vy_max, vy_max),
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
        &mut self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        v_lo: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        on_slope: bool,
        dyn_shoulder: f64,
    ) -> usize {
        let mut idx = 0usize;

        // Seed 0: clamped warm-start anchor.
        let mut warm = self.u_seq;
        for u in &mut warm {
            *u = [
                u[0].clamp(v_lo, v_max),
                u[1].clamp(-vy_max, vy_max),
                u[2].clamp(-w_max, w_max),
            ];
        }
        self.push_cand(&mut idx, K_MAX_SEEDS, warm);

        // Seeds 1..=3: pure pursuit (1.0x), curvature-pre-shaped (0.55x), and blind-zone safe creep (<= 0.24 m/s).
        for &(v_cap, curv_shape) in &[
            (v_max, false),
            (v_max * 0.55, true),
            ((v_max * 0.28).min(0.24), true),
        ] {
            let seq = self.build_pursuit_seed(
                pos, start_cy, start_sy, v_cap, vy_max, w_max, curv_shape,
            );
            self.push_cand(&mut idx, K_MAX_SEEDS, seq);
        }

        // CMU local_planner style lateral-offset parallel-lane pursuit seeds (doorway nudges & bypasses).
        let is_dyn = self.pred_cache_len > 0;
        let la_cut = if is_dyn { 0.45 } else { 0.40 };
        let sh_mid = (0.72 * dyn_shoulder).clamp(0.45, 0.80);
        let lat_offsets: &[(f64, f64, usize)] = if on_slope {
            &[
                (0.14, 0.55, HORIZON_STEPS), (-0.14, 0.55, HORIZON_STEPS),
                (0.32, 0.75, HORIZON_STEPS), (-0.32, 0.75, HORIZON_STEPS),
                (0.55, 0.80, HORIZON_STEPS), (-0.55, 0.80, HORIZON_STEPS),
            ]
        } else if is_dyn {
            &[
                (sh_mid, 0.90, HORIZON_STEPS), (-sh_mid, 0.90, HORIZON_STEPS),
                (dyn_shoulder, 0.85, HORIZON_STEPS), (-dyn_shoulder, 0.85, HORIZON_STEPS),
                (dyn_shoulder, 0.70, 10), (-dyn_shoulder, 0.70, 10),
            ]
        } else {
            &[
                (0.14, 0.50, HORIZON_STEPS), (-0.14, 0.50, HORIZON_STEPS),
                (0.30, 0.65, HORIZON_STEPS), (-0.30, 0.65, HORIZON_STEPS),
                (0.55, 0.85, HORIZON_STEPS), (-0.55, 0.85, HORIZON_STEPS),
                (0.88, 0.75, HORIZON_STEPS), (-0.88, 0.75, HORIZON_STEPS),
            ]
        };
        for &(lat_off, v_frac, hold_t) in lat_offsets {
            let seq = self.build_shoulder_seed(
                pos, start_cy, start_sy, lat_off, la_cut, v_max * v_frac, vy_max, w_max, hold_t, false,
            );
            self.push_cand(&mut idx, K_MAX_SEEDS, seq);
        }

        // Stop and ±yaw in-place rotation primitives (high + medium rate).
        self.push_cand(&mut idx, K_MAX_SEEDS, [[0.0; 3]; HORIZON_STEPS]);
        for &rate in &[0.90_f64, 0.55] {
            for &s in &[1.0_f64, -1.0] {
                self.push_cand(
                    &mut idx,
                    K_MAX_SEEDS,
                    [[0.0, 0.0, (s * rate * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS],
                );
            }
        }

        // Turn-then-advance primitives for crisp large-angle cornering without freezing vx.
        if !on_slope {
            for &s in &[1.0_f64, -1.0] {
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                for (t, u) in seq.iter_mut().enumerate() {
                    *u = if t < 5 {
                        [0.0, 0.0, s * 0.90 * w_max]
                    } else {
                        [0.55 * v_max, 0.0, s * 0.25 * w_max]
                    };
                }
                self.push_cand(&mut idx, K_MAX_SEEDS, seq);
            }
        }

        // Forward cruise + slow-precision uniform arc fan (CMU local_planner style).
        for &wf in &[0.0, 0.16, -0.16, 0.38, -0.38, 0.75, -0.75] {
            self.push_cand(
                &mut idx,
                K_MAX_SEEDS,
                [[v_max, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS],
            );
        }
        let vx_slow = (0.45 * v_max).clamp(0.0, v_max);
        for &wf in &[0.0, 0.35, -0.35, 0.75, -0.75] {
            self.push_cand(
                &mut idx,
                K_MAX_SEEDS,
                [[vx_slow, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS],
            );
        }
        let vx_creep = (0.24_f64).min(v_max).max(0.0);
        for &wf in &[0.0, 0.45, -0.45] {
            self.push_cand(
                &mut idx,
                K_MAX_SEEDS,
                [[vx_creep, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS],
            );
        }

        // Symmetric S-curve dodge pairs.
        let vx_s = (0.55 * v_max).clamp(0.0, v_max);
        for &(w1, w2) in &[(0.72_f64, -0.45), (-0.72, 0.45), (0.95, -0.62), (-0.95, 0.62)] {
            self.push_cand(&mut idx, K_MAX_SEEDS, scurve_seq(vx_s, w1, w2, w_max));
        }

        // Holonomic lateral sidestep + forward-oblique primitives.
        if vy_max > 0.02 {
            let vx_lat = (0.48 * v_max).clamp(0.0, v_max);
            for &sy in &[1.0_f64, -1.0] {
                self.push_cand(&mut idx, K_MAX_SEEDS, [[vx_lat, sy * vy_max, 0.0]; HORIZON_STEPS]);
                self.push_cand(&mut idx, K_MAX_SEEDS, [[0.0, sy * vy_max, 0.0]; HORIZON_STEPS]);
            }
        }

        // Bounded reverse primitives (straight + gentle arcs + reverse-sidestep) in normal space.
        if v_lo < -0.02 {
            let vr = v_lo.max(-0.55);
            for &wf in &[0.0, 0.45, -0.45] {
                self.push_cand(
                    &mut idx,
                    K_MAX_SEEDS,
                    [[vr, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS],
                );
            }
            if vy_max > 0.02 {
                for &sy in &[1.0_f64, -1.0] {
                    self.push_cand(
                        &mut idx,
                        K_MAX_SEEDS,
                        [[0.75 * vr, sy * vy_max, 0.0]; HORIZON_STEPS],
                    );
                }
            }
        }

        idx
    }

    /// Append bounded reverse & oblique-shoulder retreat seeds for dynamic yield fallback.
    pub(super) fn append_reverse_seeds(
        &mut self,
        start_idx: usize,
        v_lo: f64,
        vy_max: f64,
        w_max: f64,
        on_slope: bool,
    ) -> usize {
        let mut idx = start_idx;
        if !(v_lo < -0.02) {
            return idx;
        }
        for &scale in &[1.0_f64, 0.55] {
            let vr = (v_lo * scale).max(-0.65);
            self.push_cand(&mut idx, K_MAX_TOTAL, [[vr, 0.0, 0.0]; HORIZON_STEPS]);
            if !on_slope {
                for &wf in &[0.45_f64, -0.45] {
                    self.push_cand(
                        &mut idx,
                        K_MAX_TOTAL,
                        [[vr, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS],
                    );
                }
            }
            if vy_max > 0.02 {
                for &sy in &[1.0_f64, -1.0] {
                    self.push_cand(
                        &mut idx,
                        K_MAX_TOTAL,
                        [[0.80 * vr, sy * vy_max, 0.0]; HORIZON_STEPS],
                    );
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
    pub(super) fn build_shoulder_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        lat_off: f64,
        la_cut: f64,
        v_cap: f64,
        vy_max: f64,
        w_max: f64,
        hold_after_t: usize,
        sharp_cut: bool,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
        let mut hint = 0usize;
        let la_cruise = (0.35 + 0.20 * v_cap).clamp(0.35, 0.55);

        for (t, step_u) in seq.iter_mut().enumerate() {
            let (s_cur, _, signed_cross, tc, ts, _, _, _, nh) = self.project_local(sx, sy, hint);
            hint = nh;
            let lat_rem = (lat_off - signed_cross).abs();
            if t >= hold_after_t && lat_rem < 0.14 {
                let align_err = (cy * ts - s_y * tc).atan2(cy * tc + s_y * ts);
                let wz = (2.2 * align_err).clamp(-w_max, w_max);
                *step_u = [0.0, 0.0, wz];
                step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, 0.0, 0.0, wz);
                continue;
            }
            let la = if lat_rem > 0.22 { la_cut } else { la_cruise };
            let raw_t = self.sample_ref_at_s((s_cur + la).min(self.ref_total_s));
            let (dx, dy) = (raw_t[0] - ts * lat_off - sx, raw_t[1] + tc * lat_off - sy);
            if dx * dx + dy * dy <= 0.0064 {
                continue;
            }
            let (err_fwd, err_lat) = (cy * dx + s_y * dy, -s_y * dx + cy * dy);
            let yaw_err = err_lat.atan2(err_fwd);
            let wz = (2.6 * yaw_err).clamp(-w_max, w_max);
            let v_floor = if sharp_cut && lat_rem > 0.22 { 0.0 } else { 0.30 };
            let vx = (v_cap * align_ramp(yaw_err.abs(), 0.38, 1.08, v_floor)).clamp(0.0, v_cap);
            let vy = if vy_max > 0.02 {
                (1.4 * err_lat).clamp(-vy_max, vy_max)
            } else {
                0.0
            };
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, vy, wz);
        }
        seq
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_pursuit_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        v_cap: f64,
        vy_max: f64,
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
            let raw_t = self.sample_ref_at_s((s_cur + la).min(self.ref_total_s));
            let (dx, dy) = (raw_t[0] - sx, raw_t[1] - sy);
            let dist_sq = dx * dx + dy * dy;
            if dist_sq <= 0.0064 {
                continue;
            }
            let (err_fwd, err_lat) = (cy * dx + s_y * dy, -s_y * dx + cy * dy);
            let yaw_err = err_lat.atan2(err_fwd);
            let wz = (1.9 * yaw_err).clamp(-w_max, w_max);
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
            let vy = if align_scale > 0.25 && vy_max > 0.02 {
                (0.45 * err_lat).clamp(-vy_max, vy_max)
            } else {
                0.0
            };
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, vy, wz);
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
