//! Structured multi-modal seed builders and fixed AR(1) Gaussian noise bank for MPPI.

use super::*;

impl Mppi3dController {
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

        // Seed 0: pure warm-start elitism anchor.
        self.candidates[idx] = self.u_seq;
        for step_u in &mut self.candidates[idx] {
            step_u[0] = step_u[0].clamp(0.0, v_max);
            step_u[1] = step_u[1].clamp(-vy_max, vy_max);
            step_u[2] = step_u[2].clamp(-w_max, w_max);
        }
        idx += 1;

        // Seeds 1..=2: spatial pure-pursuit seeds at 2 speed scales (fast cold-start convergence).
        for &v_scale in &[1.0_f64, 0.55] {
            self.candidates[idx] = self.build_pursuit_seed(
                pos,
                start_cy,
                start_sy,
                start_s,
                d_goal_xy,
                v_max * v_scale,
                vy_max,
                w_max,
            );
            idx += 1;
        }

        // Fast forward arc fan spanning full left/right turn envelope.
        let wz_fracs = [0.0, 0.14, -0.14, 0.36, -0.36, 0.72, -0.72];
        let vx_fast = (0.95 * v_max).clamp(0.0, v_max);
        for &wf in &wz_fracs {
            let wz = (wf * w_max).clamp(-w_max, w_max);
            self.candidates[idx] = [[vx_fast, 0.0, wz]; HORIZON_STEPS];
            idx += 1;
        }

        // Fast S-curve dodge-and-rejoin arcs (left/right).
        for &w1 in &[0.70_f64, -0.70] {
            let w2 = -0.45 * w1.signum();
            let vx = (0.60 * v_max).clamp(0.0, v_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            for (t, u) in seq.iter_mut().enumerate() {
                let wf = if t < 4 {
                    w1
                } else if t < 9 {
                    w2
                } else {
                    0.0
                };
                *u = [vx, 0.0, (wf * w_max).clamp(-w_max, w_max)];
            }
            self.candidates[idx] = seq;
            idx += 1;
        }
        idx
    }

    /// Append tight-space, dynamic-yield, strafe, and in-place turn seeds (runs BEFORE noise in
    /// cluttered/dynamic scenes so branch-and-bound prunes noise rollouts aggressively).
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
        in_stair_regime: bool,
        bypass_lat: f64,
        start_esdf: f64,
    ) -> usize {
        let mut idx = start_idx;
        let max_seeds = K_MAX_SEEDS;

        // Slow forward arc fan.
        let wz_fracs = [0.0, 0.14, -0.14, 0.36, -0.36, 0.72, -0.72];
        let vx_slow = (0.48 * v_max).clamp(0.0, v_max);
        for &wf in &wz_fracs {
            if idx >= max_seeds {
                break;
            }
            let wz = (wf * w_max).clamp(-w_max, w_max);
            self.candidates[idx] = [[vx_slow, 0.0, wz]; HORIZON_STEPS];
            idx += 1;
        }

        // S-curve dodge-and-rejoin arcs (gentler amplitude on stairs, still enables obstacle bypass).
        let scurve_specs: &[(f64, f64)] = if in_stair_regime {
            &[(0.78_f64, -0.52_f64), (-0.78, 0.52)]
        } else {
            &[(0.95_f64, -0.65_f64), (-0.95, 0.65)]
        };
        for &(w1, w2) in scurve_specs {
            if idx >= max_seeds {
                break;
            }
            let vx = (0.45 * v_max).clamp(0.0, v_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            for (t, u) in seq.iter_mut().enumerate() {
                let wf = if t < 4 {
                    w1
                } else if t < 9 {
                    w2
                } else {
                    0.0
                };
                *u = [vx, 0.0, (wf * w_max).clamp(-w_max, w_max)];
            }
            self.candidates[idx] = seq;
            idx += 1;
        }

        // Parallel-lane tangent alignment seeds.
        for &(vf, vy_sign) in &[(0.65_f64, 1.0_f64), (0.65_f64, -1.0_f64)] {
            if idx >= max_seeds {
                break;
            }
            self.candidates[idx] = self.build_parallel_lane_seed(
                pos,
                start_cy,
                start_sy,
                (vf * v_max).clamp(0.0, v_max),
                vy_sign * vy_max,
                w_max,
            );
            idx += 1;
        }

        // Strafe-assisted tight corridor centering & passing.
        let strafe_specs: [(f64, f64, f64); 4] = [
            (0.45, 0.85, 0.0),
            (0.45, -0.85, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, -1.0, 0.0),
        ];
        for &(vf, vyf, wf) in &strafe_specs {
            if idx >= max_seeds {
                break;
            }
            let u = [
                (vf * v_max).clamp(0.0, v_max),
                (vyf * vy_max).clamp(-vy_max, vy_max),
                (wf * w_max).clamp(-w_max, w_max),
            ];
            self.candidates[idx] = [u; HORIZON_STEPS];
            idx += 1;
        }

        // Pure in-place rotations above RL gait deadband + full brake (brake only on steep stairs).
        let rot_wf: &[f64] = if in_stair_regime {
            &[0.0]
        } else if self.align_turn_dir < 0 {
            &[-1.0_f64, 1.0, -0.70, 0.70, 0.0]
        } else {
            &[1.0_f64, -1.0, 0.70, -0.70, 0.0]
        };
        for &wf in rot_wf {
            if idx >= max_seeds {
                break;
            }
            let wz = (wf * w_max).clamp(-w_max, w_max);
            self.candidates[idx] = [[0.0, 0.0, wz]; HORIZON_STEPS];
            idx += 1;
        }

        // Turn-first in-place 90-deg spins are skipped on steep stairs; keep narrow shoulder-bypass
        // seeds so legitimate obstacle avoidance on stairs still converges cleanly.
        if !in_stair_regime {
            for &sign in &[1.0_f64, -1.0] {
                if idx >= max_seeds {
                    break;
                }
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                for (t, u) in seq.iter_mut().enumerate() {
                    if t < 5 {
                        *u = [0.0, 0.0, sign * 0.90 * w_max];
                    } else {
                        *u = [0.55 * v_max, 0.0, sign * 0.25 * w_max];
                    }
                }
                self.candidates[idx] = seq;
                idx += 1;
            }
            // Compact passing-bay pull-in & hold seeds: turn into open shoulder, slide clear of
            // centerline, then brake & align so short passing bays before a narrow choke never
            // drive into the choke corner wall.
            for &sign in &[1.0_f64, -1.0] {
                if idx >= max_seeds {
                    break;
                }
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                for (t, u) in seq.iter_mut().enumerate() {
                    if t < 5 {
                        *u = [0.15 * v_max, sign * vy_max, sign * 0.95 * w_max];
                    } else if t < 12 {
                        *u = [0.65 * v_max, sign * vy_max, sign * 0.20 * w_max];
                    } else {
                        *u = [0.0, 0.0, -sign * 0.75 * w_max];
                    }
                }
                self.candidates[idx] = seq;
                idx += 1;
            }
        }

        // When `find_bypass_lane` located a verified 3D opening past a blocking obstacle, emit
        // dedicated fast + tight closed-loop seeds directly targeting that opening first.
        if !in_stair_regime && bypass_lat.abs() > 1e-3 {
            for &(v_frac, la_cut) in &[(0.92_f64, 0.72_f64), (0.70, 0.32)] {
                if idx >= max_seeds {
                    break;
                }
                self.candidates[idx] = self.build_shoulder_seed(
                    pos,
                    start_cy,
                    start_sy,
                    bypass_lat,
                    la_cut,
                    (v_frac * v_max).clamp(0.0, v_max),
                    vy_max,
                    w_max,
                );
                idx += 1;
            }
        }

        // In open halls (static wall clearance >= 1.35 m) or dense multi-obstacle swarms (>= 4),
        // synthesize 360-deg threat-aware turn-and-sprint escape seeds; inside single-actor
        // corridors, wall-aligned shoulder seeds stay primary so side walls never trap turns.
        if !in_stair_regime && self.pred_cache_len > 0 && (start_esdf >= 1.35 || self.pred_cache_len >= 4) {
            if let Some((away, perp)) = self.urgent_threat_escape_axes(pos) {
                let dirs: [[f64; 2]; 5] = [
                    perp,
                    [-perp[0], -perp[1]],
                    away,
                    [away[0] + 0.75 * perp[0], away[1] + 0.75 * perp[1]],
                    [away[0] - 0.75 * perp[0], away[1] - 0.75 * perp[1]],
                ];
                for [dx, dy] in dirs {
                    if idx >= max_seeds {
                        break;
                    }
                    let n = dx.hypot(dy);
                    if n > 1e-4 {
                        self.candidates[idx] = self.build_escape_heading_seed(
                            start_cy,
                            start_sy,
                            dx / n,
                            dy / n,
                            v_max,
                            vy_max,
                            w_max,
                        );
                        idx += 1;
                    }
                }
                // High-speed sharp-cut S-dodges (full lateral assist + brisk yaw).
                for &sign in &[1.0_f64, -1.0] {
                    if idx >= max_seeds {
                        break;
                    }
                    let mut seq = [[0.0; 3]; HORIZON_STEPS];
                    for (t, u) in seq.iter_mut().enumerate() {
                        if t < 6 {
                            *u = [0.85 * v_max, sign * vy_max, sign * w_max];
                        } else if t < 12 {
                            *u = [0.95 * v_max, 0.5 * sign * vy_max, -0.35 * sign * w_max];
                        } else {
                            *u = [0.95 * v_max, 0.0, 0.0];
                        }
                    }
                    self.candidates[idx] = seq;
                    idx += 1;
                }
            }
        }

        // Closed-loop laterally-shifted shoulder-tracking seeds along `ref_local` normals.
        let shoulder_specs: &[(f64, f64, f64)] = if in_stair_regime {
            &[
                (0.22_f64, 0.85_f64, 0.45_f64),
                (-0.22, 0.85, 0.45),
                (0.45, 0.85, 0.45),
                (-0.45, 0.85, 0.45),
                (0.62, 0.65, 0.40),
                (-0.62, 0.65, 0.40),
            ]
        } else {
            &[
                (0.36_f64, 0.82_f64, 0.35_f64),
                (-0.36, 0.82, 0.35),
                (0.64, 0.90, 0.45),
                (-0.64, 0.90, 0.45),
                (0.85, 0.88, 0.60),
                (-0.85, 0.88, 0.60),
                (1.08, 0.85, 0.72),
                (-1.08, 0.85, 0.72),
                (0.62, 0.45, 0.35),
                (-0.62, 0.45, 0.35),
            ]
        };
        for &(lat_off, v_frac, la_cut) in shoulder_specs {
            if idx >= max_seeds {
                break;
            }
            self.candidates[idx] = self.build_shoulder_seed(
                pos,
                start_cy,
                start_sy,
                lat_off,
                la_cut,
                (v_frac * v_max).clamp(0.0, v_max),
                vy_max,
                w_max,
            );
            idx += 1;
        }
        idx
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
        let mut idx = start_idx;
        let limit = noise_count.min(K_NOISE_TOTAL);
        for k in 0..limit {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let noise = &self.noise_bank[k];
            let dst = &mut self.candidates[idx];
            for t in 0..HORIZON_STEPS {
                dst[t] = [
                    (center[t][0] + noise[t][0] * v_max).clamp(0.0, v_max),
                    (center[t][1] + noise[t][1] * vy_max).clamp(-vy_max, vy_max),
                    (center[t][2] + noise[t][2] * w_max).clamp(-w_max, w_max),
                ];
            }
            idx += 1;
        }
        idx
    }

    /// Budget-neutral DIAL-MPC Stage-1 noise: uses 16 fine (`0..16`) + all 12 broad (`32..44`)
    /// samples (`28` total), reserving the disjoint `16..32` fine bank for Stage-2 annealing so
    /// total clutter sample count stays `28 + 16 = 44` (zero budget expansion).
    pub(super) fn append_dial_stage1_noise(
        &mut self,
        start_idx: usize,
        center: &[[f64; 3]; HORIZON_STEPS],
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        let mut idx = start_idx;
        let fine_keep = K_FINE_NOISE - K_ANNEAL_NOISE;
        for k in (0..fine_keep).chain(K_FINE_NOISE..K_NOISE_TOTAL) {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let noise = &self.noise_bank[k];
            let dst = &mut self.candidates[idx];
            for t in 0..HORIZON_STEPS {
                dst[t] = [
                    (center[t][0] + noise[t][0] * v_max).clamp(0.0, v_max),
                    (center[t][1] + noise[t][1] * vy_max).clamp(-vy_max, vy_max),
                    (center[t][2] + noise[t][2] * w_max).clamp(-w_max, w_max),
                ];
            }
            idx += 1;
        }
        idx
    }

    /// DIAL-MPC / APC Stage-2 horizon-annealed perturbations (arXiv:2409.15610):
    /// uses the disjoint fine bank `16..32` with tighter variance at near-horizon steps
    /// (`0.65 * beta`) and broader tail flexibility (`1.20 * beta`) around Stage-1 elite mean.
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
        let mut idx = start_idx;
        let bank_start = K_FINE_NOISE - K_ANNEAL_NOISE;
        let limit = count.min(K_ANNEAL_NOISE);
        let inv_h = 1.0 / ((HORIZON_STEPS - 1).max(1) as f64);
        for j in 0..limit {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let noise = &self.noise_bank[bank_start + j];
            let dst = &mut self.candidates[idx];
            for t in 0..HORIZON_STEPS {
                let h_scale = beta * (0.65 + 0.55 * (t as f64) * inv_h);
                dst[t] = [
                    (center[t][0] + noise[t][0] * h_scale * v_max).clamp(v_lo, v_max),
                    (center[t][1] + noise[t][1] * h_scale * vy_max).clamp(-vy_max, vy_max),
                    (center[t][2] + noise[t][2] * h_scale * w_max).clamp(-w_max, w_max),
                ];
            }
            idx += 1;
        }
        idx
    }


    #[allow(clippy::too_many_arguments)]
    pub(super) fn build_pursuit_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        start_s: f64,
        _d_goal_xy: f64,
        v_cap: f64,
        vy_max: f64,
        w_max: f64,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let mut sx = pos[0];
        let mut sy = pos[1];
        let mut cy = start_cy;
        let mut s_y = start_sy;
        let mut hint = 0usize;
        let _ = start_s;
        let la = (0.45 + 0.35 * v_cap).clamp(0.45, 0.90);

        for step_u in &mut seq {
            let (s_cur, _, _, _, _, _, _, next_hint) = self.project_local(sx, sy, hint);
            hint = next_hint;
            let target = self.sample_ref_at_s((s_cur + la).min(self.ref_total_s));
            let dx = target[0] - sx;
            let dy = target[1] - sy;
            let dist_sq = dx * dx + dy * dy;
            if dist_sq <= 0.0064 {
                *step_u = [0.0; 3];
                continue;
            }
            let dist = dist_sq.sqrt();
            let err_fwd = cy * dx + s_y * dy;
            let err_lat = -s_y * dx + cy * dy;
            let yaw_err = err_lat.atan2(err_fwd);
            let eff_yaw_err = if self.align_turn_dir != 0 && yaw_err.abs() > PI - 0.50 {
                yaw_err.abs() * (self.align_turn_dir as f64)
            } else {
                yaw_err
            };
            let wz = (1.9 * eff_yaw_err).clamp(-w_max, w_max);
            let ay = yaw_err.abs();
            let align_scale = if ay >= 1.10 {
                0.0
            } else if ay <= 0.30 {
                1.0
            } else {
                1.0 - (ay - 0.30) * (1.0 / 0.80)
            };
            let vx = (v_cap * align_scale * (dist * (1.0 / 0.45)).clamp(0.25, 1.0)).clamp(0.0, v_cap);
            let vy = if align_scale > 0.25 {
                (0.45 * err_lat).clamp(-vy_max * 0.5, vy_max * 0.5)
            } else {
                0.0
            };
            *step_u = [vx, vy, wz];
            let half_d = 0.5 * wz * HORIZON_DT_S;
            let h2 = half_d * half_d;
            let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
            let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
            let mc = cy * ch - s_y * sh;
            let ms = s_y * ch + cy * sh;
            sx += (vx * mc - vy * ms) * HORIZON_DT_S;
            sy += (vx * ms + vy * mc) * HORIZON_DT_S;
            cy = mc * ch - ms * sh;
            s_y = ms * ch + mc * sh;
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
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let mut sx = pos[0];
        let mut sy = pos[1];
        let mut cy = start_cy;
        let mut s_y = start_sy;
        let mut hint = 0usize;
        let la_cruise = (0.35 + 0.20 * v_cap).clamp(0.35, 0.55);

        for step_u in &mut seq {
            let (s_cur, _, signed_cross, tan_cos, tan_sin, _, _, next_hint) =
                self.project_local(sx, sy, hint);
            hint = next_hint;
            // Cut off the centerline using `la_cut` until near the target shoulder, then switch
            // to `la_cruise` so the chassis straightens cleanly parallel to the corridor wall.
            let lat_rem = (lateral_offset_m - signed_cross).abs();
            let la = if lat_rem > 0.22 { la_cut } else { la_cruise };
            let base = self.sample_ref_at_s((s_cur + la).min(self.ref_total_s));
            // Offset target along left-hand path normal `(-tan_sin, tan_cos)`.
            let tx = base[0] - lateral_offset_m * tan_sin;
            let ty = base[1] + lateral_offset_m * tan_cos;
            let dx = tx - sx;
            let dy = ty - sy;
            let dist_sq = dx * dx + dy * dy;
            if dist_sq <= 0.0064 {
                *step_u = [0.0; 3];
                continue;
            }
            let err_fwd = cy * dx + s_y * dy;
            let err_lat = -s_y * dx + cy * dy;
            let yaw_err = err_lat.atan2(err_fwd);
            let wz = (2.6 * yaw_err).clamp(-w_max, w_max);
            let ay = yaw_err.abs();
            let align_scale = if ay >= 1.25 {
                0.25
            } else if ay <= 0.45 {
                1.0
            } else {
                1.0 - 0.75 * (ay - 0.45) * (1.0 / 0.80)
            };
            let vx = (v_cap * align_scale).clamp(0.0, v_cap);
            let vy = (0.85 * err_lat).clamp(-vy_max, vy_max);
            *step_u = [vx, vy, wz];
            let half_d = 0.5 * wz * HORIZON_DT_S;
            let h2 = half_d * half_d;
            let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
            let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
            let mc = cy * ch - s_y * sh;
            let ms = s_y * ch + cy * sh;
            sx += (vx * mc - 0.35 * vy * ms) * HORIZON_DT_S;
            sy += (vx * ms + 0.35 * vy * mc) * HORIZON_DT_S;
            cy = mc * ch - ms * sh;
            s_y = ms * ch + mc * sh;
        }
        seq
    }

    /// Build controlled reverse-yield seeds for impassable narrow bottlenecks with oncoming
    /// dynamic actors (backs up centered along `ref_local` tangent; strictly checked against
    /// rear 3D static voxels in `evaluate_rollout_impl`).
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
    ) -> usize {
        let specs: [(f64, f64, f64, usize); 7] = [
            (1.0, 0.0, 0.0, HORIZON_STEPS),
            (0.75, 0.0, 0.0, HORIZON_STEPS),
            (0.50, 0.0, 0.0, HORIZON_STEPS),
            (0.95, 0.22, 0.0, HORIZON_STEPS),
            (0.95, -0.22, 0.0, HORIZON_STEPS),
            // Pure lateral bay-shoulder sidestep when rear wall blocks further reversing.
            (0.0, 0.0, -1.0, 0),
            (0.0, 0.0, 1.0, 0),
        ];
        let mut idx = start_idx;
        for &(v_frac, wz_bias, vy_sign, center_steps) in &specs {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let vx = -(v_frac * v_rev_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            let mut sx = pos[0];
            let mut sy = pos[1];
            let mut cy = start_cy;
            let mut s_y = start_sy;
            let mut hint = 0usize;
            for (t, step_u) in seq.iter_mut().enumerate() {
                let (_, _, signed_cross, tan_cos, tan_sin, _, _, next_hint) =
                    self.project_local(sx, sy, hint);
                hint = next_hint;
                let (wz, vy) = if t < center_steps {
                    let cos_e = cy * tan_cos + s_y * tan_sin;
                    let sin_e = cy * tan_sin - s_y * tan_cos;
                    let yaw_err = sin_e.atan2(cos_e);
                    let wz = (2.0 * yaw_err + 0.8 * signed_cross + wz_bias)
                        .clamp(-0.65_f64.min(w_max), 0.65_f64.min(w_max));
                    let vy = (-0.75 * signed_cross).clamp(-vy_max, vy_max);
                    (wz, vy)
                } else {
                    (
                        wz_bias.clamp(-0.85_f64.min(w_max), 0.85_f64.min(w_max)),
                        (vy_sign * vy_max).clamp(-vy_max, vy_max),
                    )
                };
                *step_u = [vx, vy, wz];
                let half_d = 0.5 * wz * HORIZON_DT_S;
                let h2 = half_d * half_d;
                let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
                let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
                let mc = cy * ch - s_y * sh;
                let ms = s_y * ch + cy * sh;
                sx += (vx * mc - 0.35 * vy * ms) * HORIZON_DT_S;
                sy += (vx * ms + 0.35 * vy * mc) * HORIZON_DT_S;
                cy = mc * ch - ms * sh;
                s_y = ms * ch + mc * sh;
            }
            self.candidates[idx] = seq;
            idx += 1;
        }
        // Compact smooth reverse S-park seeds: swing off centerline into passing bay while
        // maintaining longitudinal runway, then counter-steer parallel to the bay wall.
        // Only emit delayed-turn seeds while still inside the narrow choke walls so the robot
        // never suffers receding-horizon procrastination once out in the wide passing bay.
        let spark_specs: [(f64, f64, usize); 6] = [
            (0.95, 1.0, 0),
            (0.95, -1.0, 0),
            (0.70, 1.0, 0),
            (0.70, -1.0, 0),
            (0.85, 1.0, 3),
            (0.85, -1.0, 3),
        ];
        let spark_count = if narrow_bottleneck { 6 } else { 4 };
        let wz_s = 0.85_f64.min(w_max);
        for &(v_frac, side, delay_t) in &spark_specs[..spark_count] {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            let vx_swing = -(v_frac * v_rev_max);
            let vx_align = -(0.55 * v_frac * v_rev_max);
            for (t, step_u) in seq.iter_mut().enumerate() {
                if t < delay_t {
                    *step_u = [vx_swing, 0.0, 0.0];
                } else if t == delay_t {
                    *step_u = [vx_swing, -0.5 * side * vy_max, 0.5 * side * wz_s];
                } else if t < delay_t + 7 {
                    *step_u = [vx_swing, -side * vy_max, side * wz_s];
                } else if t == delay_t + 7 {
                    *step_u = [vx_align, -side * vy_max, 0.0];
                } else if t < delay_t + 13 {
                    *step_u = [vx_align, -side * vy_max, -side * wz_s];
                } else if t == delay_t + 13 {
                    *step_u = [0.5 * vx_align, -0.5 * side * vy_max, -0.4 * side * wz_s];
                } else {
                    *step_u = [0.0, 0.0, 0.0];
                }
            }
            self.candidates[idx] = seq;
            idx += 1;
        }
        // Full-speed oblique & diagonal crab-reverse bay-escape seeds (`!narrow_bottleneck`):
        // once the robot's rear enters an open passing bay/landing, these retain >=95%
        // longitudinal `-X` speed to outrun close oncoming actors while peeling decisively off
        // the centerline (full action at t=0 avoids receding-horizon RL deadband trapping).
        if !narrow_bottleneck {
            let wz_oblique = 0.62_f64.min(w_max);
            for &side in &[1.0_f64, -1.0_f64] {
                if idx >= K_MAX_TOTAL {
                    break;
                }
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                for (t, step_u) in seq.iter_mut().enumerate() {
                    if t < 6 {
                        *step_u = [-v_rev_max, -side * vy_max, side * wz_oblique];
                    } else {
                        *step_u = [-v_rev_max, -side * vy_max, 0.0];
                    }
                }
                self.candidates[idx] = seq;
                idx += 1;
            }
            for &side_y in &[-1.0_f64, 1.0_f64] {
                if idx >= K_MAX_TOTAL {
                    break;
                }
                self.candidates[idx] = [[-v_rev_max, side_y * vy_max, 0.0]; HORIZON_STEPS];
                idx += 1;
            }
        }
        // Closed-loop Phase-2 bay straighten-and-park seeds: when already angled into the bay
        // (`!narrow_bottleneck`), counter-steer smoothly back parallel to the corridor tangent
        // while sliding deeper into the shoulder and braking to hold clear of the oncoming lane.
        if !narrow_bottleneck {
            for &side_y in &[-1.0_f64, 1.0_f64] {
                if idx >= K_MAX_TOTAL {
                    break;
                }
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                let mut sx = pos[0];
                let mut sy = pos[1];
                let mut cy = start_cy;
                let mut s_y = start_sy;
                let mut hint = 0usize;
                for (t, step_u) in seq.iter_mut().enumerate() {
                    if t >= 11 {
                        *step_u = [0.0, 0.0, 0.0];
                        continue;
                    }
                    let (_, _, _, tan_cos, tan_sin, _, _, next_hint) =
                        self.project_local(sx, sy, hint);
                    hint = next_hint;
                    let cos_e = cy * tan_cos + s_y * tan_sin;
                    let sin_e = cy * tan_sin - s_y * tan_cos;
                    let yaw_err = sin_e.atan2(cos_e);
                    let wz = (2.2 * yaw_err).clamp(-w_max, w_max);
                    let vx = -(0.60 * v_rev_max) * (1.0 - (t as f64) * 0.06);
                    let vy = (side_y * vy_max).clamp(-vy_max, vy_max);
                    *step_u = [vx, vy, wz];
                    let half_d = 0.5 * wz * HORIZON_DT_S;
                    let h2 = half_d * half_d;
                    let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
                    let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
                    let mc = cy * ch - s_y * sh;
                    let ms = s_y * ch + cy * sh;
                    sx += (vx * mc - 0.35 * vy * ms) * HORIZON_DT_S;
                    sy += (vx * ms + 0.35 * vy * mc) * HORIZON_DT_S;
                    cy = mc * ch - ms * sh;
                    s_y = ms * ch + mc * sh;
                }
                self.candidates[idx] = seq;
                idx += 1;
            }
        }
        // Threat-directed open-space reverse & diagonal retreat seeds: back out along the
        // perpendicular or away-from-threat axis rather than blindly reversing down `-tangent`.
        if !narrow_bottleneck && self.pred_cache_len > 0 {
            if let Some((away, perp)) = self.urgent_threat_escape_axes(pos) {
                let rev_dirs: [[f64; 2]; 4] = [
                    away,
                    perp,
                    [-perp[0], -perp[1]],
                    [away[0] + 0.65 * perp[0], away[1] + 0.65 * perp[1]],
                ];
                for [dx, dy] in rev_dirs {
                    if idx >= K_MAX_TOTAL {
                        break;
                    }
                    let n = dx.hypot(dy);
                    if n <= 1e-4 {
                        continue;
                    }
                    let ux = dx / n;
                    let uy = dy / n;
                    let mut seq = [[0.0; 3]; HORIZON_STEPS];
                    let mut cy = start_cy;
                    let mut s_y = start_sy;
                    for step_u in &mut seq {
                        // Align rear (-body_x) with escape direction `(ux, uy)` while reversing.
                        let back_fwd = -(cy * ux + s_y * uy);
                        let back_lat = -(-s_y * ux + cy * uy);
                        let yaw_err = back_lat.atan2(back_fwd);
                        let wz = (2.0 * yaw_err).clamp(-w_max, w_max);
                        let fwd_proj = cy * ux + s_y * uy;
                        let lat_proj = -s_y * ux + cy * uy;
                        let vx = if fwd_proj <= 0.25 {
                            -v_rev_max
                        } else {
                            -(0.65 * v_rev_max)
                        };
                        let vy = (lat_proj * vy_max * 1.4).clamp(-vy_max, vy_max);
                        *step_u = [vx, vy, wz];
                        let half_d = 0.5 * wz * HORIZON_DT_S;
                        let h2 = half_d * half_d;
                        let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
                        let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
                        let mc = cy * ch - s_y * sh;
                        let ms = s_y * ch + cy * sh;
                        cy = mc * ch - ms * sh;
                        s_y = ms * ch + mc * sh;
                    }
                    self.candidates[idx] = seq;
                    idx += 1;
                }
            }
        }
        idx
    }

    /// True if any tracked dynamic prediction enters `hard_r + 0.16 m` of the robot's current
    /// stationary twin-cylinder pose within 1.5 s (used to prevent "freezing robot" lockup).
    pub(super) fn threat_hits_stationary(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        cyl_off: f64,
    ) -> bool {
        let fx = pos[0] + cyl_off * start_cy;
        let fy = pos[1] + cyl_off * start_sy;
        let rx = pos[0] - cyl_off * start_cy;
        let ry = pos[1] - cyl_off * start_sy;
        for p in &self.pred_cache[..self.pred_cache_len] {
            if pos[2] < p.min_z || pos[2] > p.max_z {
                continue;
            }
            let r_lim = p.hard_r + 0.16;
            let r_lim_sq = r_lim * r_lim;
            for t in 0..15.min(HORIZON_STEPS) {
                let [px, py] = p.end_xy[t];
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
        let mut best_away = [0.0; 2];
        let mut best_perp = [0.0; 2];
        for p in &self.pred_cache[..self.pred_cache_len] {
            if pos[2] < p.min_z || pos[2] > p.max_z {
                continue;
            }
            let rx = pos[0] - p.curr_xy[0];
            let ry = pos[1] - p.curr_xy[1];
            let dist = rx.hypot(ry);
            if dist > p.hard_r + 3.2 || dist < 1e-4 {
                continue;
            }
            let vx = (p.end_xy[3][0] - p.end_xy[0][0]) / (3.0 * HORIZON_DT_S);
            let vy = (p.end_xy[3][1] - p.end_xy[0][1]) / (3.0 * HORIZON_DT_S);
            let v_sq = vx * vx + vy * vy;
            let v_mag = v_sq.sqrt();
            // Closing component of obstacle velocity toward robot.
            let closing_v = (rx * vx + ry * vy) / dist;
            if closing_v <= 0.08 && dist > p.hard_r + 0.85 {
                continue;
            }
            let t_ca = if v_sq > 0.02 {
                ((rx * vx + ry * vy) / v_sq).clamp(0.0, 2.2)
            } else {
                0.0
            };
            let mx = rx - vx * t_ca;
            let my = ry - vy * t_ca;
            let miss = mx.hypot(my) - p.hard_r;
            if miss > 0.85 && dist > p.hard_r + 1.0 {
                continue;
            }
            let score = t_ca + 0.8 * miss.max(0.0) + 0.15 * dist;
            if score < best_score {
                best_score = score;
                let inv_d = 1.0 / dist;
                best_away = [rx * inv_d, ry * inv_d];
                best_perp = if v_mag > 0.12 {
                    let inv_v = 1.0 / v_mag;
                    let px = -vy * inv_v;
                    let py = vx * inv_v;
                    // Orient primary perpendicular toward the side the robot is already on.
                    if px * mx + py * my >= 0.0 {
                        [px, py]
                    } else {
                        [-px, -py]
                    }
                } else {
                    [-best_away[1], best_away[0]]
                };
            }
        }
        if best_score.is_finite() {
            Some((best_away, best_perp))
        } else {
            None
        }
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
        let mut cy = start_cy;
        let mut s_y = start_sy;
        for step_u in &mut seq {
            let fwd_proj = cy * dir_x + s_y * dir_y;
            let lat_proj = -s_y * dir_x + cy * dir_y;
            let yaw_err = lat_proj.atan2(fwd_proj);
            let wz = (2.8 * yaw_err).clamp(-w_max, w_max);
            let ay = yaw_err.abs();
            let vx = if ay >= 1.25 {
                0.0
            } else if ay <= 0.45 {
                v_cap
            } else {
                v_cap * (1.0 - (ay - 0.45) * (1.0 / 0.80))
            };
            let vy = (lat_proj * vy_max * 1.4).clamp(-vy_max, vy_max);
            *step_u = [vx.clamp(0.0, v_cap), vy, wz];
            let half_d = 0.5 * wz * HORIZON_DT_S;
            let h2 = half_d * half_d;
            let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
            let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
            let mc = cy * ch - s_y * sh;
            let ms = s_y * ch + cy * sh;
            cy = mc * ch - ms * sh;
            s_y = ms * ch + mc * sh;
        }
        seq
    }

    /// Axial reverse-retreat seeds for blocked steep narrow stairs (keeps body aligned to stair
    /// tangent without broadside turning; zero blind reverse if rear voxels are occupied).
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
        let specs: [(f64, f64); 5] = [
            (1.0, 0.0),
            (0.75, 0.0),
            (0.50, 0.0),
            (0.85, 0.04),
            (0.85, -0.04),
        ];
        let mut idx = start_idx;
        for &(v_frac, vy_off) in &specs {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let vx = -(v_frac * v_rev_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            let mut sx = pos[0];
            let mut sy = pos[1];
            let mut cy = start_cy;
            let mut s_y = start_sy;
            let mut hint = 0usize;
            for step_u in &mut seq {
                let (_, _, signed_cross, tan_cos, tan_sin, _, _, next_hint) =
                    self.project_local(sx, sy, hint);
                hint = next_hint;
                let cos_e = cy * tan_cos + s_y * tan_sin;
                let sin_e = cy * tan_sin - s_y * tan_cos;
                let yaw_err = sin_e.atan2(cos_e);
                let wz = (1.8 * yaw_err + 0.5 * signed_cross).clamp(-w_max, w_max);
                let vy = (-0.5 * signed_cross + vy_off).clamp(-vy_max, vy_max);
                *step_u = [vx, vy, wz];
                let half_d = 0.5 * wz * HORIZON_DT_S;
                let h2 = half_d * half_d;
                let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
                let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
                let mc = cy * ch - s_y * sh;
                let ms = s_y * ch + cy * sh;
                sx += (vx * mc - 0.35 * vy * ms) * HORIZON_DT_S;
                sy += (vx * ms + 0.35 * vy * mc) * HORIZON_DT_S;
                cy = mc * ch - ms * sh;
                s_y = ms * ch + mc * sh;
            }
            self.candidates[idx] = seq;
            idx += 1;
        }
        idx
    }

    /// Build 6 short strict reverse-arc / 3-point-turn seeds for narrow static dead-end bays
    /// when forward/spin/strafe rollouts fail or cannot move.
    pub(super) fn build_static_backout_seeds(
        &mut self,
        start_idx: usize,
        v_back_max: f64,
        w_max: f64,
    ) -> usize {
        let specs: [(f64, f64); 6] = [
            (-0.24, 0.0),
            (-0.30, 0.0),
            (-0.26, 0.35),
            (-0.26, -0.35),
            (-0.28, 0.65),
            (-0.28, -0.65),
        ];
        let mut idx = start_idx;
        for &(vx_raw, wf) in &specs {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let vx = vx_raw.clamp(-v_back_max, 0.0);
            let wz = (wf * w_max).clamp(-w_max, w_max);
            self.candidates[idx] = [[vx, 0.0, wz]; HORIZON_STEPS];
            idx += 1;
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
        let mut sx = pos[0];
        let mut sy = pos[1];
        let mut cy = start_cy;
        let mut s_y = start_sy;
        let mut hint = 0usize;

        for (t, step_u) in seq.iter_mut().enumerate() {
            let (_, _, _, tan_cos, tan_sin, _, _, next_hint) = self.project_local(sx, sy, hint);
            hint = next_hint;
            let cos_e = cy * tan_cos + s_y * tan_sin;
            let sin_e = cy * tan_sin - s_y * tan_cos;
            let yaw_err = sin_e.atan2(cos_e);
            let wz = (2.2 * yaw_err).clamp(-w_max, w_max);
            let vy = if t < 6 { vy_bias } else { 0.0 };
            *step_u = [vx, vy, wz];
            let half_d = 0.5 * wz * HORIZON_DT_S;
            let h2 = half_d * half_d;
            let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
            let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
            let mc = cy * ch - s_y * sh;
            let ms = s_y * ch + cy * sh;
            sx += (vx * mc - 0.35 * vy * ms) * HORIZON_DT_S;
            sy += (vx * ms + 0.35 * vy * mc) * HORIZON_DT_S;
            cy = mc * ch - ms * sh;
            s_y = ms * ch + mc * sh;
        }
        seq
    }

}

/// Pre-compute fixed temporally-correlated Gaussian noise bank (Nav2 MPPI `regenerate_noises=false`).
pub(super) fn build_noise_bank() -> Vec<[[f64; 3]; HORIZON_STEPS]> {
    let mut rng = Xorshift64(0x9E37_79B9_7F4A_7C15);
    let mut bank = vec![[[0.0; 3]; HORIZON_STEPS]; K_NOISE_TOTAL];
    // AR(1) temporal correlation produces smooth physical trajectories rather than jitter.
    const ALPHA: f64 = 0.78;
    const BETA: f64 = 0.6257795; // sqrt(1 - 0.78^2)

    for (k, traj) in bank.iter_mut().enumerate() {
        let (sx, sy, sw) = if k < K_FINE_NOISE {
            (0.24, 0.25, 0.30)
        } else {
            (0.45, 0.55, 0.65)
        };
        let mut state = [rng.normal(), rng.normal(), rng.normal()];
        for u in traj.iter_mut() {
            state[0] = ALPHA * state[0] + BETA * rng.normal();
            state[1] = ALPHA * state[1] + BETA * rng.normal();
            state[2] = ALPHA * state[2] + BETA * rng.normal();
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
        // 53-bit IEEE uniform in (0, 1].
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

