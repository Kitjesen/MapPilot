//! Structured multi-modal seed builders and fixed AR(1) Gaussian noise bank for MPPI.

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
fn clamp_speed2(v: &mut [f64; 2], v_max: f64) {
    let n = v[0].hypot(v[1]);
    if n > v_max && n > 1e-9 {
        let s = v_max / n;
        v[0] *= s;
        v[1] *= s;
    }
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

    #[allow(clippy::too_many_arguments)]
    fn append_noise_iter(
        &mut self,
        start_idx: usize,
        indices: impl Iterator<Item = usize>,
        center: &[[f64; 3]; HORIZON_STEPS],
        beta: f64,
        horizon_ramp: bool,
        v_lo: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        let mut idx = start_idx;
        let inv_h = 1.0 / ((HORIZON_STEPS - 1).max(1) as f64);
        for k in indices {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let noise = &self.noise_bank[k];
            let dst = &mut self.candidates[idx];
            for t in 0..HORIZON_STEPS {
                let s = if horizon_ramp {
                    beta * (0.65 + 0.55 * (t as f64) * inv_h)
                } else {
                    1.0
                };
                dst[t] = [
                    (center[t][0] + noise[t][0] * s * v_max).clamp(v_lo, v_max),
                    (center[t][1] + noise[t][1] * s * vy_max).clamp(-vy_max, vy_max),
                    (center[t][2] + noise[t][2] * s * w_max).clamp(-w_max, w_max),
                ];
            }
            idx += 1;
        }
        idx
    }

    /// Build the 12 core cruise seeds (warm-start, pure pursuit, forward arc fan, S-dodge).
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
        w_max: f64,
    ) -> usize {
        let mut idx = 0usize;
        // Seed 0: clamped warm-start anchor.
        let mut warm = self.u_seq;
        for u in &mut warm {
            *u = [u[0].clamp(0.0, v_max), u[1].clamp(-vy_max, vy_max), u[2].clamp(-w_max, w_max)];
        }
        self.push_cand(&mut idx, K_MAX_SEEDS, warm);

        // Seeds 1..=2: Biased-MPPI agile pursuit (1.0x) + curvature-pre-shaped entry (0.55x).
        for &(v_scale, curv_shape) in &[(1.0_f64, false), (0.55, true)] {
            let seq = self.build_pursuit_seed(
                pos, start_cy, start_sy, start_s, d_goal_xy, v_max * v_scale, vy_max, w_max, curv_shape,
            );
            self.push_cand(&mut idx, K_MAX_SEEDS, seq);
        }

        let vx_fast = (0.95 * v_max).clamp(0.0, v_max);
        for &wf in &[0.0, 0.14, -0.14, 0.36, -0.36, 0.72, -0.72] {
            self.push_cand(&mut idx, K_MAX_SEEDS, [[vx_fast, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS]);
        }
        let vx_s = (0.60 * v_max).clamp(0.0, v_max);
        for &w1 in &[0.70_f64, -0.70] {
            self.push_cand(&mut idx, K_MAX_SEEDS, scurve_seq(vx_s, w1, -0.45 * w1.signum(), w_max));
        }
        idx
    }

    /// Append tight-space, dynamic-yield, ORCA, strafe, and in-place turn seeds.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn append_extra_seeds(
        &mut self,
        start_idx: usize,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        init_exec_u: [f64; 3],
        start_cross: f64,
        start_tan_cos: f64,
        start_tan_sin: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        in_stair_regime: bool,
        bypass_lat: f64,
        start_esdf: f64,
        ref_here_esdf: f64,
        cyl_rad: f64,
        cp_pad: f64,
        loc_u: f64,
        threat_hits_pos: bool,
        fwd_shoulder_lat: f64,
    ) -> usize {
        let mut idx = start_idx;
        let cap = K_MAX_SEEDS;

        let vx_slow = (0.48 * v_max).clamp(0.0, v_max);
        for &wf in &[0.0, 0.14, -0.14, 0.36, -0.36, 0.72, -0.72] {
            self.push_cand(&mut idx, cap, [[vx_slow, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS]);
        }

        let scurve_specs: &[(f64, f64)] = if in_stair_regime {
            &[(0.78, -0.52), (-0.78, 0.52)]
        } else {
            &[(0.95, -0.65), (-0.95, 0.65)]
        };
        let vx_sc = (0.45 * v_max).clamp(0.0, v_max);
        for &(w1, w2) in scurve_specs {
            self.push_cand(&mut idx, cap, scurve_seq(vx_sc, w1, w2, w_max));
        }

        for &(vf, vy_sign) in &[(0.65_f64, 1.0_f64), (0.65, -1.0)] {
            let seq = self.build_parallel_lane_seed(
                pos, start_cy, start_sy, (vf * v_max).clamp(0.0, v_max), vy_sign * vy_max, w_max,
            );
            self.push_cand(&mut idx, cap, seq);
        }

        for &(vf, vyf, wf) in &[(0.45, 0.85, 0.0), (0.45, -0.85, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0)] {
            let u = [
                (vf * v_max).clamp(0.0, v_max),
                (vyf * vy_max).clamp(-vy_max, vy_max),
                (wf * w_max).clamp(-w_max, w_max),
            ];
            self.push_cand(&mut idx, cap, [u; HORIZON_STEPS]);
        }

        let rot_wf: &[f64] = if in_stair_regime {
            &[0.0]
        } else if self.align_turn_dir < 0 {
            &[-1.0, 1.0, -0.70, 0.70, 0.0]
        } else {
            &[1.0, -1.0, 0.70, -0.70, 0.0]
        };
        for &wf in rot_wf {
            self.push_cand(&mut idx, cap, [[0.0, 0.0, (wf * w_max).clamp(-w_max, w_max)]; HORIZON_STEPS]);
        }

        if !in_stair_regime {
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
            // Compact yaw-bounded passing-bay pull-in & hold seeds (stops 50 Hz replanning
            // from spinning nose-first past 0.55 rad into the corridor wall while keeping
            // full lateral reach for stale-tracker dodges).
            for &sign in &[1.0_f64, -1.0] {
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
                let mut hint = 0usize;
                for (t, step_u) in seq.iter_mut().enumerate() {
                    let (_, _, _, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
                    hint = nh;
                    let heading_err = yaw_to_dir(cy, s_y, tc, ts);
                    let dev = -sign * heading_err;
                    let (vx, vy, wz) = if t < 5 {
                        let wz_cmd = if dev < 0.65 { sign * 0.95 * w_max } else { 0.0 };
                        (0.15 * v_max, sign * vy_max, wz_cmd)
                    } else if t < 12 {
                        let wz_cmd = if dev < 0.75 { sign * 0.20 * w_max } else { 0.0 };
                        (0.65 * v_max, sign * vy_max, wz_cmd)
                    } else {
                        let wz_cmd = if dev > -0.15 { -sign * 0.75 * w_max } else { 0.0 };
                        (0.0, 0.0, wz_cmd)
                    };
                    *step_u = [vx, vy, wz];
                    step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
                }
                self.push_cand(&mut idx, cap, seq);
            }
        }

        if !in_stair_regime && bypass_lat.abs() > 1e-3 {
            for &(v_frac, la_cut) in &[(0.92_f64, 0.72_f64), (0.70, 0.32)] {
                let seq = self.build_shoulder_seed(
                    pos, start_cy, start_sy, bypass_lat, la_cut,
                    (v_frac * v_max).clamp(0.0, v_max), vy_max, w_max, HORIZON_STEPS,
                );
                self.push_cand(&mut idx, cap, seq);
            }
        }

        // Open halls / multi-obstacle swarms: threat-aware escape and quick-peel forward S-dodges.
        if !in_stair_regime && self.pred_cache_len > 0 && (start_esdf >= 1.35 || self.pred_cache_len >= 4) {
            if let Some((away, perp)) = self.urgent_threat_escape_axes(pos) {
                if threat_hits_pos || self.pred_cache_len >= 2 || cp_pad > 0.08 {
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

        let mid_lat = if self.pred_cache_len > 0 && ref_here_esdf < cyl_rad + 0.72 {
            (ref_here_esdf - cyl_rad - 0.10).clamp(0.46, 0.64)
        } else {
            0.64
        };
        let shoulder_specs = [
            (0.36, 0.82, 0.35), (-0.36, 0.82, 0.35),
            (mid_lat, 0.90, 0.45), (-mid_lat, 0.90, 0.45),
            (0.85, 0.88, 0.60), (-0.85, 0.88, 0.60),
            (1.08, 0.85, 0.72), (-1.08, 0.85, 0.72),
            (mid_lat.min(0.62), 0.45, 0.35), (-mid_lat.min(0.62), 0.45, 0.35),
        ];
        let stair_specs = [
            (0.22, 0.85, 0.45), (-0.22, 0.85, 0.45),
            (0.45, 0.85, 0.45), (-0.45, 0.85, 0.45),
            (0.62, 0.65, 0.40), (-0.62, 0.65, 0.40),
        ];
        let active_shoulders: &[(f64, f64, f64)] = if in_stair_regime { &stair_specs } else { &shoulder_specs };
        for &(lat_off, v_frac, la_cut) in active_shoulders {
            let seq = self.build_shoulder_seed(
                pos, start_cy, start_sy, lat_off, la_cut, (v_frac * v_max).clamp(0.0, v_max), vy_max, w_max, HORIZON_STEPS,
            );
            if !self.push_cand(&mut idx, cap, seq) {
                break;
            }
        }

        // Wall-bounded forward S-pull & shoulder-park seeds under dynamic obstacles.
        if !in_stair_regime && self.pred_cache_len > 0 {
            for &(v_frac, hold_t) in &[(0.72_f64, 10usize), (0.52, 13)] {
                for &side in &[1.0_f64, -1.0] {
                    let seq = self.build_fwd_shoulder_park_seed(
                        pos, start_cy, start_sy, side * fwd_shoulder_lat,
                        (v_frac * v_max).clamp(0.0, v_max), vy_max, w_max, hold_t,
                    );
                    if !self.push_cand(&mut idx, cap, seq) {
                        break;
                    }
                }
            }
        }

        if !in_stair_regime && self.pred_cache_len > 0 && ref_here_esdf >= cyl_rad + 0.72 && idx < cap {
            idx = self.append_orca_seeds(
                idx, cap, pos, start_cy, start_sy, init_exec_u, start_cross,
                start_tan_cos, start_tan_sin, v_max, vy_max, w_max, ref_here_esdf, cyl_rad, cp_pad, loc_u,
            );
        }
        idx
    }

    /// Append uphill camber-compensation and steep-incline oblique switchback seeds when slip is active.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn append_terrain_slip_seeds(
        &mut self,
        start_idx: usize,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        camber_vy_ff: f64,
        camber_crab_rad: f64,
        bias_y: f64,
        traction_backoff: f64,
        roll_rad: f64,
        camber_active: bool,
    ) -> usize {
        let mut idx = start_idx;
        let cap = K_MAX_SEEDS;
        if camber_vy_ff.abs() > 1e-3 || camber_crab_rad.abs() > 1e-3 {
            let specs = [
                (0.92_f64, 1.0_f64),
                (0.65, 1.25),
                (0.80, 0.0),
            ];
            for &(v_frac, crab_scale) in &specs {
                let seq = self.build_camber_hold_seed(
                    pos,
                    start_cy,
                    start_sy,
                    (v_frac * v_max).clamp(0.0, v_max),
                    camber_vy_ff,
                    (camber_crab_rad * crab_scale).clamp(-0.48, 0.48),
                    bias_y,
                    vy_max,
                    w_max,
                );
                if !self.push_cand(&mut idx, cap, seq) {
                    return idx;
                }
            }
        }
        if traction_backoff > 0.20 {
            let v_tack = (0.85 * v_max).clamp(0.0, v_max);
            if camber_active {
                let up = roll_rad.signum();
                for &ang in &[0.45_f64, 0.58] {
                    let seq = self.build_switchback_seed(
                        pos, start_cy, start_sy, up * ang, v_tack, up * vy_max, vy_max, w_max,
                    );
                    if !self.push_cand(&mut idx, cap, seq) {
                        return idx;
                    }
                }
            } else {
                for &ang in &[0.45_f64, 0.58] {
                    for &side in &[1.0_f64, -1.0] {
                        let seq = self.build_switchback_seed(
                            pos, start_cy, start_sy, side * ang, v_tack, 0.0, vy_max, w_max,
                        );
                        if !self.push_cand(&mut idx, cap, seq) {
                            return idx;
                        }
                    }
                }
            }
        }
        idx
    }

    #[allow(clippy::too_many_arguments)]
    fn build_camber_hold_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        v_cap: f64,
        vy_ff: f64,
        crab_rad: f64,
        bias_y: f64,
        vy_max: f64,
        w_max: f64,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
        let mut hint = 0usize;
        for step_u in &mut seq {
            let (_, _, signed_cross, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
            hint = nh;
            let ref_err = yaw_to_dir(cy, s_y, tc, ts);
            let target_crab = (crab_rad - 0.55 * signed_cross).clamp(-0.48, 0.48);
            let wz = (2.4 * (ref_err + target_crab)).clamp(-w_max, w_max);
            let vx = (v_cap * align_ramp(ref_err.abs(), 0.50, 1.25, 0.25)).clamp(0.0, v_cap);
            let vy = (vy_ff - 0.85 * signed_cross).clamp(-vy_max, vy_max);
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.45 * vy + bias_y, wz);
        }
        seq
    }

    #[allow(clippy::too_many_arguments)]
    fn build_switchback_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        tack_rad: f64,
        v_cap: f64,
        vy_bias: f64,
        vy_max: f64,
        w_max: f64,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
        let mut hint = 0usize;
        for step_u in &mut seq {
            let (_, _, _, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
            hint = nh;
            let ref_err = yaw_to_dir(cy, s_y, tc, ts);
            let wz = (2.4 * (ref_err + tack_rad)).clamp(-w_max, w_max);
            let vy = vy_bias.clamp(-vy_max, vy_max);
            *step_u = [v_cap, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, v_cap, 0.45 * vy, wz);
        }
        seq
    }

    pub(super) fn append_noise_candidates(
        &mut self,
        start_idx: usize,
        noise_count: usize,
        center: &[[f64; 3]; HORIZON_STEPS],
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        self.append_noise_iter(
            start_idx, 0..noise_count.min(K_NOISE_TOTAL), center, 1.0, false, 0.0, v_max, vy_max, w_max,
        )
    }

    /// Budget-neutral DIAL-MPC Stage-1 noise: reserves disjoint fine indices for Stage-2 annealing.
    pub(super) fn append_dial_stage1_noise(
        &mut self,
        start_idx: usize,
        center: &[[f64; 3]; HORIZON_STEPS],
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        let fine_keep = K_FINE_NOISE - K_ANNEAL_NOISE;
        self.append_noise_iter(
            start_idx, (0..fine_keep).chain(K_FINE_NOISE..K_NOISE_TOTAL), center, 1.0, false, 0.0, v_max, vy_max, w_max,
        )
    }

    /// DIAL-MPC / APC Stage-2 horizon-annealed perturbations around Stage-1 elite mean.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn append_annealed_candidates(
        &mut self,
        start_idx: usize,
        count: usize,
        center: &[[f64; 3]; HORIZON_STEPS],
        beta: f64,
        v_lo: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        let bank_start = K_FINE_NOISE - K_ANNEAL_NOISE;
        let limit = count.min(K_ANNEAL_NOISE);
        self.append_noise_iter(
            start_idx, bank_start..(bank_start + limit), center, beta, true, v_lo, v_max, vy_max, w_max,
        )
    }

    /// ESDF-guided SE(2) C-Free medial-axis sampling (CFU-MPPI, ICRA 2026).
    /// Returns `(new_end_idx, max_ridge_clearance_m)`.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn append_cfree_ridge_seeds(
        &mut self,
        start_idx: usize,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        start_s: f64,
        z_ref_offset: f64,
        cyl_rad: f64,
        cyl_off: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        flat_plane: Option<EsdfFlatPlane<'_>>,
        flat_occ_plane: Option<FlatOccPlane<'_>>,
        grid: &ScanGridView<'_>,
        esdf: &LocalEsdf3d,
    ) -> (usize, Option<f64>) {
        if self.ref_total_s <= start_s + 0.25 || start_idx >= K_MAX_TOTAL {
            return (start_idx, None);
        }
        let base_a = self.sample_ref_at_s(start_s);
        let s_far = (start_s + 1.45).min(self.ref_total_s);
        let base_far = self.sample_ref_at_s(s_far);
        let (cdx, cdy) = (base_far[0] - base_a[0], base_far[1] - base_a[1]);
        let clen = cdx.hypot(cdy);
        let (ax_c, ax_s) = if clen > 0.20 && (clen / (s_far - start_s).max(1e-4)) >= 0.78 {
            (cdx / clen, cdy / clen)
        } else {
            let base_m = self.sample_ref_at_s((start_s + 0.45).min(self.ref_total_s));
            let (_, _, _, tc, ts, _, _, _) = self.project_local(base_m[0], base_m[1], 0);
            (tc, ts)
        };
        let chan_yaw = ax_s.atan2(ax_c);
        let probe_z = pos[2];
        let esdf_min = (cyl_rad - 0.045).max(0.10);
        let robot_lat = -(pos[0] - base_a[0]) * ax_s + (pos[1] - base_a[1]) * ax_c;
        let (ox_f, oy_f) = ((cyl_off * ax_c) as f32, (cyl_off * ax_s) as f32);
        let query_esdf = |px: f64, py: f64| -> f64 {
            if let Some(fp) = flat_plane {
                fp.distance_local((px - pos[0]) as f32, (py - pos[1]) as f32) as f64
            } else {
                esdf.distance_m([px, py, probe_z]) as f64
            }
        };
        let query_occ = |px: f64, py: f64| -> i32 {
            if let Some(focc) = flat_occ_plane {
                focc.twin_cylinder_local((px - pos[0]) as f32, (py - pos[1]) as f32, ox_f, oy_f)
            } else {
                grid.cylinder_occupancy([px, py, probe_z], chan_yaw)
            }
        };

        let mut best_pos: Option<(f64, f64)> = None;
        let mut best_neg: Option<(f64, f64)> = None;
        for &d_ahead in &[0.72_f64, 0.50, 0.98] {
            let bx = pos[0] + d_ahead * ax_c + robot_lat * ax_s;
            let by = pos[1] + d_ahead * ax_s - robot_lat * ax_c;
            for &side in &[1.0_f64, -1.0] {
                let mut d = 0.0_f64;
                while d <= 1.32 + 1e-6 {
                    let lat = robot_lat + side * d;
                    if lat.abs() > 1.45 {
                        break;
                    }
                    if d > 0.06 && query_esdf(pos[0] - side * d * ax_s, pos[1] + side * d * ax_c) < cyl_rad - 0.06 {
                        break;
                    }
                    let (px, py) = (bx - lat * ax_s, by + lat * ax_c);
                    let clr = query_esdf(px, py);
                    if clr >= esdf_min && query_occ(px, py) == 0 {
                        let slot = if side > 0.0 { &mut best_pos } else { &mut best_neg };
                        let score = clr - 0.07 * (lat - robot_lat).abs();
                        if slot.is_none_or(|(ol, oc)| score > oc - 0.07 * (ol - robot_lat).abs()) {
                            *slot = Some((lat, clr));
                        }
                    }
                    d += 0.06;
                }
            }
            if best_pos.is_some() || best_neg.is_some() {
                break;
            }
        }

        let (modes, n_modes, max_esdf_ridge) = match (best_pos, best_neg) {
            (Some(p), Some(n)) => {
                let sp = p.1 - 0.05 * (p.0 - robot_lat).abs();
                let sn = n.1 - 0.05 * (n.0 - robot_lat).abs();
                let ordered = if sp >= sn { [p, n] } else { [n, p] };
                (ordered, 2usize, p.1.max(n.1))
            }
            (Some(p), None) => ([p, (0.0, 0.0)], 1, p.1),
            (None, Some(n)) => ([n, (0.0, 0.0)], 1, n.1),
            (None, None) => return (start_idx, None),
        };

        let mut idx = start_idx;
        let max_end = (start_idx + K_CFREE_SEEDS).min(K_MAX_TOTAL);
        for &(m_idx, v_frac, align_thread) in &[(0, 0.78, false), (0, 0.62, true), (1, 0.62, true), (0, 0.42, true)] {
            if idx >= max_end || m_idx >= n_modes {
                continue;
            }
            let seq = self.build_cfree_ridge_seed(
                pos, start_cy, start_sy, base_a, ax_c, ax_s, modes[m_idx].0, z_ref_offset, cyl_rad,
                (v_frac * v_max).clamp(0.0, v_max), vy_max, w_max, align_thread, flat_plane, esdf,
            );
            self.push_cand(&mut idx, max_end, seq);
        }
        (idx, Some((max_esdf_ridge - cyl_rad).max(0.0)))
    }

    #[allow(clippy::too_many_arguments)]
    fn build_cfree_ridge_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        origin_a: [f64; 3],
        ax_c: f64,
        ax_s: f64,
        init_lat: f64,
        z_ref_offset: f64,
        cyl_rad: f64,
        v_cap: f64,
        vy_max: f64,
        w_max: f64,
        align_thread: bool,
        flat_plane: Option<EsdfFlatPlane<'_>>,
        esdf: &LocalEsdf3d,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
        let mut hint = 0usize;
        let mut ridge_lat = init_lat;
        let esdf_min = (cyl_rad - 0.045).max(0.10);
        let la = if align_thread { 0.34 } else { (0.40 + 0.18 * v_cap).clamp(0.40, 0.54) };

        for step_u in &mut seq {
            let qz = if flat_plane.is_some() {
                pos[2]
            } else {
                let (_, _, _, _, _, z_cur, _, nh) = self.project_local(sx, sy, hint);
                hint = nh;
                (z_cur + z_ref_offset).clamp(pos[2] - 0.35, pos[2] + 0.35)
            };
            let probe_esdf = |px: f64, py: f64| -> f64 {
                if let Some(fp) = flat_plane {
                    fp.distance_local((px - pos[0]) as f32, (py - pos[1]) as f32) as f64
                } else {
                    esdf.distance_m([px, py, qz]) as f64
                }
            };

            let along = (sx - origin_a[0]) * ax_c + (sy - origin_a[1]) * ax_s;
            let cur_lat = -(sx - origin_a[0]) * ax_s + (sy - origin_a[1]) * ax_c;
            let (base_x, base_y) = (origin_a[0] + (along + la) * ax_c, origin_a[1] + (along + la) * ax_s);
            let (far_x, far_y) = (origin_a[0] + (along + 0.72) * ax_c, origin_a[1] + (along + 0.72) * ax_s);

            let mut best_lat = ridge_lat;
            let c_near = probe_esdf(base_x - ridge_lat * ax_s, base_y + ridge_lat * ax_c);
            let c_far = probe_esdf(far_x - ridge_lat * ax_s, far_y + ridge_lat * ax_c);
            let mut best_score = c_near.min(c_far) - 0.04 * (ridge_lat - init_lat).abs();
            for &side in &[1.0_f64, -1.0] {
                for step_i in 1..=4 {
                    let dlat = side * (step_i as f64) * 0.06;
                    let cand = (ridge_lat + dlat).clamp(-1.40, 1.40);
                    let cn = probe_esdf(base_x - cand * ax_s, base_y + cand * ax_c);
                    if cn < cyl_rad - 0.06 {
                        break;
                    }
                    let clr = cn.min(probe_esdf(far_x - cand * ax_s, far_y + cand * ax_c));
                    let score = clr - 0.04 * (cand - init_lat).abs() - 0.04 * dlat.abs();
                    if clr >= esdf_min && score > best_score {
                        best_score = score;
                        best_lat = cand;
                    }
                }
            }
            ridge_lat = 0.70 * best_lat + 0.30 * ridge_lat;

            let (dx, dy) = (base_x - ridge_lat * ax_s - sx, base_y + ridge_lat * ax_c - sy);
            if dx * dx + dy * dy <= 0.0049 {
                continue;
            }
            let (err_fwd, err_lat) = (cy * dx + s_y * dy, -s_y * dx + cy * dy);
            let bearing_err = err_lat.atan2(err_fwd);
            let chan_err = yaw_to_dir(cy, s_y, ax_c, ax_s);
            let lat_gap = ridge_lat - cur_lat;

            let (vx, vy, wz) = if align_thread {
                let ridge_lock = ((0.16 - lat_gap.abs()) * (1.0 / 0.12)).clamp(0.0, 0.85);
                let desired_err = ridge_lock * chan_err + (1.0 - ridge_lock) * bearing_err;
                let wz = (2.6 * desired_err).clamp(-w_max, w_max);
                let align_scale = align_ramp(desired_err.abs(), 0.38, 1.15, 0.0);
                let turn_brake = if ridge_lock > 0.35 && chan_err.abs() > 0.22 {
                    (1.0 - (chan_err.abs() - 0.22) * 1.1).clamp(0.28, 1.0)
                } else {
                    1.0
                };
                let body_lat_shift = -s_y * (-lat_gap * ax_s) + cy * (lat_gap * ax_c);
                ((v_cap * align_scale * turn_brake).clamp(0.0, v_cap), (1.2 * body_lat_shift).clamp(-vy_max, vy_max), wz)
            } else {
                let wz = (2.2 * bearing_err).clamp(-w_max, w_max);
                let vx = (v_cap * align_ramp(bearing_err.abs(), 0.30, 1.05, 0.0)).clamp(0.0, v_cap);
                (vx, (0.85 * err_lat).clamp(-vy_max, vy_max), wz)
            };
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
        }
        seq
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
        w_max: f64,
        curv_shape: bool,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
        let mut hint = 0usize;
        let la = (0.45 + 0.35 * v_cap).clamp(0.45, 0.90);

        for step_u in &mut seq {
            let (s_cur, _, _, _, _, _, _, nh) = self.project_local(sx, sy, hint);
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
                    (0.88 * w_max / kappa).min((0.80 / kappa).sqrt()).clamp(0.45 * v_cap, v_cap)
                } else {
                    v_cap
                }
            } else {
                v_cap
            };
            let vx = (v_curv * align_scale * (dist_sq.sqrt() * (1.0 / 0.45)).clamp(0.25, 1.0)).clamp(0.0, v_cap);
            let vy = if align_scale > 0.25 && vy_max >= 0.19 {
                let raw_vy = (0.45 * err_lat).clamp(-vy_max, vy_max);
                if raw_vy.abs() >= 0.19 { raw_vy } else { 0.0 }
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
            let (s_cur, _, signed_cross, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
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
            let (dx, dy) = (base[0] - lateral_offset_m * ts - sx, base[1] + lateral_offset_m * tc - sy);
            if dx * dx + dy * dy <= 0.0064 {
                continue;
            }
            let (err_fwd, err_lat) = (cy * dx + s_y * dy, -s_y * dx + cy * dy);
            let yaw_err = err_lat.atan2(err_fwd);
            // Keep full lateral authority so narrow 80 cm doorways and stairs can sidestep
            // cleanly; moderate flat static yaw gain slightly to avoid overshooting.
            let full_lateral = !self.ref_is_flat || self.pred_cache_len > 0;
            let wz_gain = if full_lateral { 2.6 } else { 2.4 };
            let wz = (wz_gain * yaw_err).clamp(-w_max, w_max);
            let vx = (v_cap * align_ramp(yaw_err.abs(), 0.45, 1.25, 0.25)).clamp(0.0, v_cap);
            let vy = (0.85 * err_lat).clamp(-vy_max, vy_max);
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
        }
        seq
    }

    /// Wall-bounded forward S-pull seed: pulls onto `target_lat` with bounded cut-in yaw
    /// (`<= 0.34 rad`) so the front cylinder clears narrow corridor walls, then brakes parallel.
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
            let (_, _, signed_cross, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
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

    /// Controlled reverse-yield seeds for narrow bottlenecks with oncoming dynamic actors.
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
    ) -> usize {
        let specs = [
            (1.0, 0.0, 0.0, HORIZON_STEPS),
            (0.75, 0.0, 0.0, HORIZON_STEPS),
            (0.50, 0.0, 0.0, HORIZON_STEPS),
            (0.95, 0.22, 0.0, HORIZON_STEPS),
            (0.95, -0.22, 0.0, HORIZON_STEPS),
            (0.0, 0.0, -1.0, 0),
            (0.0, 0.0, 1.0, 0),
        ];
        let mut idx = start_idx;
        if tucked_on_shoulder && !narrow_bottleneck && shoulder_room_m >= 0.55 {
            // Stationary shoulder-hold seed: only offered once safely tucked clear of the
            // oncoming actor's lane so the robot waits cleanly without backing unnecessarily.
            let mut hold_seq = [[0.0; 3]; HORIZON_STEPS];
            let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
            let mut hint = 0usize;
            for step_u in &mut hold_seq {
                let (_, _, _, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
                hint = nh;
                let wz = (2.0 * yaw_to_dir(cy, s_y, tc, ts)).clamp(-0.65_f64.min(w_max), 0.65_f64.min(w_max));
                *step_u = [0.0, 0.0, wz];
                step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, 0.0, 0.0, wz);
            }
            let _ = self.push_cand(&mut idx, K_MAX_TOTAL, hold_seq);
        }
        for &(v_frac, wz_bias, vy_sign, center_steps) in &specs {
            let vx = -(v_frac * v_rev_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
            let mut hint = 0usize;
            for (t, step_u) in seq.iter_mut().enumerate() {
                let (_, _, signed_cross, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
                hint = nh;
                let (wz, vy) = if t < center_steps {
                    let yaw_err = yaw_to_dir(cy, s_y, tc, ts);
                    (
                        (2.0 * yaw_err + 0.8 * signed_cross + wz_bias).clamp(-0.65_f64.min(w_max), 0.65_f64.min(w_max)),
                        (-0.75 * signed_cross).clamp(-vy_max, vy_max),
                    )
                } else {
                    (
                        wz_bias.clamp(-0.85_f64.min(w_max), 0.85_f64.min(w_max)),
                        (vy_sign * vy_max).clamp(-vy_max, vy_max),
                    )
                };
                *step_u = [vx, vy, wz];
                step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
            }
            if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) {
                break;
            }
        }

        // Smooth reverse S-park seeds; emit delayed-turn seeds only inside tight choke walls.
        let spark_specs = [
            (0.95, 1.0, 0), (0.95, -1.0, 0),
            (0.70, 1.0, 0), (0.70, -1.0, 0),
            (0.85, 1.0, 3), (0.85, -1.0, 3),
        ];
        let spark_count = if narrow_bottleneck { 6 } else { 4 };
        let wz_s = 0.85_f64.min(w_max);
        for &(v_frac, side, delay_t) in &spark_specs[..spark_count] {
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            let vx_swing = -(v_frac * v_rev_max);
            let vx_align = -(0.55 * v_frac * v_rev_max);
            for (t, step_u) in seq.iter_mut().enumerate() {
                *step_u = if t < delay_t {
                    [vx_swing, 0.0, 0.0]
                } else if t == delay_t {
                    [vx_swing, -0.5 * side * vy_max, 0.5 * side * wz_s]
                } else if t < delay_t + 7 {
                    [vx_swing, -side * vy_max, side * wz_s]
                } else if t == delay_t + 7 {
                    [vx_align, -side * vy_max, 0.0]
                } else if t < delay_t + 13 {
                    [vx_align, -side * vy_max, -side * wz_s]
                } else if t == delay_t + 13 {
                    [0.5 * vx_align, -0.5 * side * vy_max, -0.4 * side * wz_s]
                } else {
                    [0.0; 3]
                };
            }
            if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) {
                break;
            }
        }

        // Closed-loop wall-bounded shoulder-lane reverse seeds.
        let shoulder_max = (shoulder_room_m - wall_pad).clamp(0.18, 0.90);
        let shoulder_inner = (shoulder_max - 0.07).max(0.14);
        let lane_specs: [(f64, f64, f64, usize); 4] = [
            (1.0, shoulder_max, 0.34, HORIZON_STEPS),
            (1.0, shoulder_inner, 0.28, HORIZON_STEPS),
            (0.85, shoulder_max, 0.34, 12),
            (0.45, shoulder_max, 0.34, 6),
        ];
        let lane_count = if shoulder_room_m >= 0.65 { 4 } else { 3 };
        for &side in &[-1.0_f64, 1.0] {
            for &(v_frac, target_lat, max_ang, stop_t) in &lane_specs[..lane_count] {
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
                let mut hint = 0usize;
                for (t, step_u) in seq.iter_mut().enumerate() {
                    if t >= stop_t {
                        continue;
                    }
                    let (_, _, signed_cross, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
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
            }
            // Phase-2 bay straighten-and-park seeds.
            for &side_y in &[-1.0_f64, 1.0] {
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
                let mut hint = 0usize;
                for (t, step_u) in seq.iter_mut().enumerate() {
                    if t >= 11 {
                        continue;
                    }
                    let (_, _, _, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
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
        // Threat-directed open-space reverse & diagonal retreat seeds.
        if !narrow_bottleneck && self.pred_cache_len > 0 {
            if let Some((away, perp)) = self.urgent_threat_escape_axes(pos) {
                let rev_dirs = [
                    away,
                    perp,
                    [-perp[0], -perp[1]],
                    [away[0] + 0.65 * perp[0], away[1] + 0.65 * perp[1]],
                    [away[0] - 0.65 * perp[0], away[1] - 0.65 * perp[1]],
                ];
                for [dx, dy] in rev_dirs {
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

    /// Axial reverse-retreat seeds for blocked steep narrow stairs.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_stair_retreat_seeds(
        &mut self,
        start_idx: usize,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        v_rev_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        let mut idx = start_idx;
        for &(v_frac, vy_off) in &[(1.0, 0.0), (0.75, 0.0), (0.50, 0.0), (0.85, 0.04), (0.85, -0.04)] {
            let vx = -(v_frac * v_rev_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
            let mut hint = 0usize;
            for step_u in &mut seq {
                let (_, _, signed_cross, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
                hint = nh;
                let wz = (1.8 * yaw_to_dir(cy, s_y, tc, ts) + 0.5 * signed_cross).clamp(-w_max, w_max);
                let vy = (-0.5 * signed_cross + vy_off).clamp(-vy_max, vy_max);
                *step_u = [vx, vy, wz];
                step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
            }
            if !self.push_cand(&mut idx, K_MAX_TOTAL, seq) {
                break;
            }
        }
        idx
    }

    /// Reverse-arc / 3-point-turn seeds for narrow static dead-end bays or misaligned doorways.
    pub(super) fn build_static_backout_seeds(
        &mut self,
        start_idx: usize,
        v_back_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        let specs: [(f64, f64, usize, f64); 10] = [
            (-0.55, 0.0, HORIZON_STEPS, 0.0),
            (-1.00, 0.0, HORIZON_STEPS, 0.0),
            (-0.75, 0.35, HORIZON_STEPS, 0.35),
            (-0.75, -0.35, HORIZON_STEPS, -0.35),
            (-0.80, 0.65, HORIZON_STEPS, 0.65),
            (-0.80, -0.65, HORIZON_STEPS, -0.65),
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
            let (_, _, _, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
            hint = nh;
            let wz = (2.2 * yaw_to_dir(cy, s_y, tc, ts)).clamp(-w_max, w_max);
            let vy = if t < 6 { vy_bias } else { 0.0 };
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
        }
        seq
    }

    /// MPPI-ORCA probabilistic reciprocal avoidance seeds constrained by corridor wall clearance.
    #[allow(clippy::too_many_arguments)]
    fn append_orca_seeds(
        &mut self,
        start_idx: usize,
        max_seeds: usize,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        init_exec_u: [f64; 3],
        start_cross: f64,
        start_tan_cos: f64,
        start_tan_sin: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        ref_here_esdf: f64,
        cyl_rad: f64,
        cp_pad: f64,
        loc_u: f64,
    ) -> usize {
        let v_cur = [
            init_exec_u[0] * start_cy - init_exec_u[1] * start_sy,
            init_exec_u[0] * start_sy + init_exec_u[1] * start_cy,
        ];
        let wall_half = (ref_here_esdf - cyl_rad - 0.08).max(0.18);
        let extra_r = (0.14 + 0.35 * cp_pad + loc_u).clamp(0.10, 0.28);

        let mut idx = start_idx;
        for &(tau, resp, v_scale, hold_steps) in &[(1.50, 1.0, 0.92, 8usize), (0.95, 1.0, 0.95, 6)] {
            if idx >= max_seeds {
                break;
            }
            let v_pref_mag = (v_scale * v_max).max(0.15).min(v_max);
            let lat_pull = (-0.45 * start_cross).clamp(-0.35 * v_pref_mag, 0.35 * v_pref_mag);
            let mut v_pref = [
                v_pref_mag * start_tan_cos - lat_pull * start_tan_sin,
                v_pref_mag * start_tan_sin + lat_pull * start_tan_cos,
            ];
            clamp_speed2(&mut v_pref, v_max);
            if let Some(v_orca) = self.solve_orca_velocity(
                pos, v_cur, v_pref, v_max, tau, resp, extra_r, start_cross, start_tan_cos, start_tan_sin, wall_half,
            ) {
                let seq = self.build_orca_seed(pos, start_cy, start_sy, v_orca, hold_steps, v_max, vy_max, w_max);
                self.push_cand(&mut idx, max_seeds, seq);
            }
        }
        idx
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn solve_orca_velocity(
        &self,
        pos: [f64; 3],
        v_cur: [f64; 2],
        v_pref: [f64; 2],
        v_max: f64,
        tau: f64,
        resp: f64,
        extra_r: f64,
        start_cross: f64,
        tan_cos: f64,
        tan_sin: f64,
        wall_half: f64,
    ) -> Option<[f64; 2]> {
        let mut lines = [OrcaLine::default(); MAX_FAST_PREDS + 2];
        let mut n_lines = 0usize;
        let inv_tau = 1.0 / tau.max(0.25);

        for p in &self.pred_cache[..self.pred_cache_len] {
            if pos[2] < p.min_z || pos[2] > p.max_z {
                continue;
            }
            let (rx, ry) = (p.curr_xy[0] - pos[0], p.curr_xy[1] - pos[1]);
            let dist_sq = rx * rx + ry * ry;
            let comb_r = p.hard_r + extra_r;
            let max_range = comb_r + 3.6;
            if dist_sq > max_range * max_range {
                continue;
            }
            let obs_vx = (p.end_xy[3][0] - p.end_xy[0][0]) / (3.0 * HORIZON_DT_S);
            let obs_vy = (p.end_xy[3][1] - p.end_xy[0][1]) / (3.0 * HORIZON_DT_S);
            let (rel_vx, rel_vy) = (v_cur[0] - obs_vx, v_cur[1] - obs_vy);
            let comb_r_sq = comb_r * comb_r;

            let (u, normal) = if dist_sq > comb_r_sq {
                let (wx, wy) = (rel_vx - rx * inv_tau, rel_vy - ry * inv_tau);
                let w_sq = wx * wx + wy * wy;
                let dot = wx * rx + wy * ry;
                if dot < 0.0 && dot * dot > comb_r_sq * w_sq {
                    let w_len = w_sq.sqrt();
                    let (nx, ny) = if w_len > 1e-6 {
                        (wx / w_len, wy / w_len)
                    } else {
                        let d = dist_sq.sqrt().max(1e-6);
                        (-rx / d, -ry / d)
                    };
                    let mag = comb_r * inv_tau - w_len;
                    ([mag * nx, mag * ny], [nx, ny])
                } else {
                    let leg = (dist_sq - comb_r_sq).sqrt();
                    let inv_d2 = 1.0 / dist_sq;
                    let (dx, dy, nx, ny) = if rx * wy - ry * wx > 0.0 {
                        let (lx, ly) = ((rx * leg - ry * comb_r) * inv_d2, (ry * leg + rx * comb_r) * inv_d2);
                        (lx, ly, -ly, lx)
                    } else {
                        let (lx, ly) = ((rx * leg + ry * comb_r) * inv_d2, (ry * leg - rx * comb_r) * inv_d2);
                        (lx, ly, ly, -lx)
                    };
                    let proj = rel_vx * dx + rel_vy * dy;
                    ([proj * dx - rel_vx, proj * dy - rel_vy], [nx, ny])
                }
            } else {
                // Inside padded safety disk: separate smoothly over 0.25 s.
                let inv_em = 4.0;
                let (wx, wy) = (rel_vx - rx * inv_em, rel_vy - ry * inv_em);
                let w_len = wx.hypot(wy);
                let (nx, ny) = if w_len > 1e-6 {
                    (wx / w_len, wy / w_len)
                } else {
                    let d = dist_sq.sqrt();
                    if d > 1e-6 { (-rx / d, -ry / d) } else { (-tan_cos, -tan_sin) }
                };
                let mag = comb_r * inv_em - w_len;
                ([mag * nx, mag * ny], [nx, ny])
            };

            lines[n_lines] = OrcaLine {
                point: [v_cur[0] + resp * u[0], v_cur[1] + resp * u[1]],
                normal,
            };
            n_lines += 1;
        }
        if n_lines == 0 {
            return None;
        }

        let wall_tau = 0.85_f64;
        let left_cap = (wall_half - start_cross).max(-0.15) / wall_tau;
        let right_cap = (wall_half + start_cross).max(-0.15) / wall_tau;
        lines[n_lines] = OrcaLine { point: [-left_cap * tan_sin, left_cap * tan_cos], normal: [tan_sin, -tan_cos] };
        lines[n_lines + 1] = OrcaLine { point: [right_cap * tan_sin, -right_cap * tan_cos], normal: [-tan_sin, tan_cos] };
        Some(solve_orca_lp(&lines[..n_lines + 2], v_pref, v_max))
    }

    #[allow(clippy::too_many_arguments)]
    fn build_orca_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        v_orca: [f64; 2],
        hold_steps: usize,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let (mut sx, mut sy, mut cy, mut s_y) = (pos[0], pos[1], start_cy, start_sy);
        let mut hint = 0usize;
        let v_orca_mag = v_orca[0].hypot(v_orca[1]);
        let mut target_lat = 0.0_f64;

        for (t, step_u) in seq.iter_mut().enumerate() {
            let (s_cur, _, signed_cross, tc, ts, _, _, nh) = self.project_local(sx, sy, hint);
            hint = nh;
            let (vx, vy, wz) = if t < hold_steps {
                target_lat = signed_cross;
                if v_orca_mag < 0.04 {
                    (0.0, 0.0, (2.0 * yaw_to_dir(cy, s_y, tc, ts)).clamp(-w_max, w_max))
                } else {
                    let body_vx = cy * v_orca[0] + s_y * v_orca[1];
                    let body_vy = -s_y * v_orca[0] + cy * v_orca[1];
                    let wz = (2.2 * body_vy.atan2(body_vx.max(0.05))).clamp(-w_max, w_max);
                    (body_vx.clamp(0.0, v_max), (body_vy * 1.6).clamp(-vy_max, vy_max), wz)
                }
            } else {
                let base = self.sample_ref_at_s((s_cur + 0.45).min(self.ref_total_s));
                let (dx, dy) = (base[0] - target_lat * ts - sx, base[1] + target_lat * tc - sy);
                let (err_fwd, err_lat) = (cy * dx + s_y * dy, -s_y * dx + cy * dy);
                let yaw_err = err_lat.atan2(err_fwd.max(0.05));
                let wz = (2.4 * yaw_err).clamp(-w_max, w_max);
                let align_scale = (1.0 - (yaw_err.abs() - 0.35).max(0.0) * 0.9).clamp(0.25, 1.0);
                ((v_max * 0.85 * align_scale).clamp(0.0, v_max), (0.75 * err_lat).clamp(-vy_max, vy_max), wz)
            };
            *step_u = [vx, vy, wz];
            step_se2(&mut sx, &mut sy, &mut cy, &mut s_y, vx, 0.35 * vy, wz);
        }
        seq
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct OrcaLine {
    pub(super) point: [f64; 2],
    pub(super) normal: [f64; 2],
}

fn orca_lp1(lines: &[OrcaLine], line_no: usize, v_pref: [f64; 2], v_max: f64, out: &mut [f64; 2]) -> bool {
    let q = lines[line_no].point;
    let n = lines[line_no].normal;
    let t = [-n[1], n[0]];
    let qt = q[0] * t[0] + q[1] * t[1];
    let disc = qt * qt - (q[0] * q[0] + q[1] * q[1] - v_max * v_max);
    if disc < 0.0 {
        return false;
    }
    let sqrt_d = disc.sqrt();
    let (mut t_left, mut t_right) = (-qt - sqrt_d, -qt + sqrt_d);

    for prev in &lines[..line_no] {
        let a = t[0] * prev.normal[0] + t[1] * prev.normal[1];
        let b = (prev.point[0] - q[0]) * prev.normal[0] + (prev.point[1] - q[1]) * prev.normal[1];
        if a.abs() <= 1e-8 {
            if b > 1e-8 {
                return false;
            }
            continue;
        }
        let s = b / a;
        if a > 0.0 {
            t_left = t_left.max(s);
        } else {
            t_right = t_right.min(s);
        }
        if t_left > t_right + 1e-9 {
            return false;
        }
    }
    let s_opt = ((v_pref[0] - q[0]) * t[0] + (v_pref[1] - q[1]) * t[1]).clamp(t_left, t_right);
    *out = [q[0] + s_opt * t[0], q[1] + s_opt * t[1]];
    true
}

/// Exact 2D half-plane linear program inside `||v|| <= v_max` with bounded infeasibility relaxation.
pub(super) fn solve_orca_lp(lines: &[OrcaLine], v_pref: [f64; 2], v_max: f64) -> [f64; 2] {
    let mut res = v_pref;
    clamp_speed2(&mut res, v_max);
    let mut feasible = true;
    for i in 0..lines.len() {
        let l = lines[i];
        if (res[0] - l.point[0]) * l.normal[0] + (res[1] - l.point[1]) * l.normal[1] < -1e-9 {
            let saved = res;
            if !orca_lp1(lines, i, v_pref, v_max, &mut res) {
                res = saved;
                feasible = false;
                break;
            }
        }
    }
    if !feasible {
        for _ in 0..10 {
            let mut worst_pen = 0.0_f64;
            let mut worst_n = [0.0_f64; 2];
            for l in lines {
                let pen = (l.point[0] - res[0]) * l.normal[0] + (l.point[1] - res[1]) * l.normal[1];
                if pen > worst_pen {
                    worst_pen = pen;
                    worst_n = l.normal;
                }
            }
            if worst_pen <= 1e-4 {
                break;
            }
            res[0] += 0.65 * worst_pen * worst_n[0];
            res[1] += 0.65 * worst_pen * worst_n[1];
            clamp_speed2(&mut res, v_max);
        }
    }
    res
}

/// Pre-compute fixed AR(1) temporally-correlated Gaussian noise bank.
pub(super) fn build_noise_bank() -> Vec<[[f64; 3]; HORIZON_STEPS]> {
    let mut rng = Xorshift64(0x9E37_79B9_7F4A_7C15);
    let mut bank = vec![[[0.0; 3]; HORIZON_STEPS]; K_NOISE_TOTAL];
    const ALPHA: f64 = 0.78;
    const BETA: f64 = 0.6257795; // sqrt(1 - 0.78^2)

    for (k, traj) in bank.iter_mut().enumerate() {
        let (sx, sy, sw) = if k < K_FINE_NOISE { (0.24, 0.25, 0.30) } else { (0.45, 0.55, 0.65) };
        let mut state = [rng.normal(), rng.normal(), rng.normal()];
        for u in traj.iter_mut() {
            for s in &mut state {
                *s = ALPHA * *s + BETA * rng.normal();
            }
            *u = [
                (state[0] * sx).clamp(-1.0, 1.0),
                (state[1] * sy).clamp(-1.0, 1.0),
                (state[2] * sw).clamp(-1.0, 1.0),
            ];
        }
    }
    bank
}

struct Xorshift64(u64);

impl Xorshift64 {
    #[inline]
    pub(super) fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    #[inline]
    pub(super) fn uniform_01(&mut self) -> f64 {
        let bits = (self.next_u64() >> 11).max(1);
        (bits as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    #[inline]
    pub(super) fn normal(&mut self) -> f64 {
        let u1 = self.uniform_01().max(1e-12);
        let u2 = self.uniform_01();
        (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()
    }
}
