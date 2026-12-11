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

        // Seeds 1..=2: Biased-MPPI (RA-L 2024, arXiv:2401.09241) dual ancillary pursuit seeds:
        // full-speed agile pursuit (1.0x) + curvature-pre-shaped smooth corner entry (0.55x).
        for &(v_scale, curv_shape) in &[(1.0_f64, false), (0.55, true)] {
            self.candidates[idx] = self.build_pursuit_seed(
                pos,
                start_cy,
                start_sy,
                start_s,
                d_goal_xy,
                v_max * v_scale,
                vy_max,
                w_max,
                curv_shape,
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

    /// Append tight-space, dynamic-yield, ORCA reciprocal avoidance, strafe, and in-place turn
    /// seeds (runs BEFORE noise in cluttered/dynamic scenes so branch-and-bound prunes noise
    /// rollouts aggressively).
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
        // In tight dynamic corridors (< ~2.0 m), adapt the mid-shoulder target inside the walls
        // so MPPI always has a wall-safe passing shoulder without adding extra rollouts.
        let mid_lat = if self.pred_cache_len > 0 && ref_here_esdf < cyl_rad + 0.72 {
            (ref_here_esdf - cyl_rad - 0.10).clamp(0.46, 0.64)
        } else {
            0.64
        };
        let shoulder_specs: [(f64, f64, f64); 10] = [
            (0.36_f64, 0.82_f64, 0.35_f64),
            (-0.36, 0.82, 0.35),
            (mid_lat, 0.90, 0.45),
            (-mid_lat, 0.90, 0.45),
            (0.85, 0.88, 0.60),
            (-0.85, 0.88, 0.60),
            (1.08, 0.85, 0.72),
            (-1.08, 0.85, 0.72),
            (mid_lat.min(0.62), 0.45, 0.35),
            (-mid_lat.min(0.62), 0.45, 0.35),
        ];
        let stair_specs: [(f64, f64, f64); 6] = [
            (0.22_f64, 0.85_f64, 0.45_f64),
            (-0.22, 0.85, 0.45),
            (0.45, 0.85, 0.45),
            (-0.45, 0.85, 0.45),
            (0.62, 0.65, 0.40),
            (-0.62, 0.65, 0.40),
        ];
        let active_shoulders: &[(f64, f64, f64)] = if in_stair_regime {
            &stair_specs
        } else {
            &shoulder_specs
        };
        for &(lat_off, v_frac, la_cut) in active_shoulders {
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
        // MPPI-ORCA (arXiv:2507.20293) probabilistic reciprocal avoidance seeds:
        // active in corridors with geometric turning room (`ref_here_esdf >= cyl_rad + 0.72`,
        // >= ~2.0 m wide) where 2D velocity-cone evasion widens actor standoff without turning
        // the elongated twin-cylinder body broadside inside sub-1.9 m narrow pinches.
        if !in_stair_regime
            && self.pred_cache_len > 0
            && ref_here_esdf >= cyl_rad + 0.72
            && idx < max_seeds
        {
            idx = self.append_orca_seeds(
                idx,
                max_seeds,
                pos,
                start_cy,
                start_sy,
                init_exec_u,
                start_cross,
                start_tan_cos,
                start_tan_sin,
                v_max,
                vy_max,
                w_max,
                ref_here_esdf,
                cyl_rad,
                cp_pad,
                loc_u,
            );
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

    /// ESDF-guided C-Free medial-axis trajectory seeds (CFU-MPPI, ICRA 2026 arXiv:2510.16905).
    /// ESDF-guided SE(2) C-Free medial-axis sampling (CFU-MPPI, ICRA 2026 arXiv:2510.16905).
    ///
    /// Scans cross-sections perpendicular to the smooth lookahead passage axis to locate 3D
    /// C-free clearance ridges (`esdf >= cyl_rad - 0.04` and exact twin-cylinder `occ == 0` at
    /// channel heading), then generates align-and-thread seeds that strafe/orient into narrow
    /// static gaps even when the nominal polyline grazes an obstacle or enters at a steep yaw.
    /// Returns `(new_end_idx, max_ridge_clearance_m)` where `max_ridge_clearance_m` is the
    /// highest physical ESDF clearance (`esdf - cyl_rad`, clamped >= 0) across discovered C-free
    /// openings ahead (or `None` if no C-free opening exists).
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
        // Use smooth lookahead chord ONLY when the reference ahead is reasonably straight
        // (`chord / arc >= 0.86`); on sharp 90-deg detours around barriers, follow local tangent
        // so C-free scanning never cuts across the barrier corner.
        let base_a = self.sample_ref_at_s(start_s);
        let s_far = (start_s + 1.45).min(self.ref_total_s);
        let arc_len = (s_far - start_s).max(1e-4);
        let base_far = self.sample_ref_at_s(s_far);
        let cdx = base_far[0] - base_a[0];
        let cdy = base_far[1] - base_a[1];
        let clen = cdx.hypot(cdy);
        let (ax_c, ax_s) = if clen > 0.20 && (clen / arc_len) >= 0.78 {
            (cdx / clen, cdy / clen)
        } else {
            let s_mid = (start_s + 0.45).min(self.ref_total_s);
            let base_m = self.sample_ref_at_s(s_mid);
            let (_, _, _, tc, ts, _, _, _) = self.project_local(base_m[0], base_m[1], 0);
            (tc, ts)
        };
        let chan_yaw = ax_s.atan2(ax_c);
        let probe_z = pos[2];
        let esdf_min = (cyl_rad - 0.045).max(0.10);
        let robot_lat = -(pos[0] - base_a[0]) * ax_s + (pos[1] - base_a[1]) * ax_c;
        let ox_f = (cyl_off * ax_c) as f32;
        let oy_f = (cyl_off * ax_s) as f32;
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

        // Scan C-free openings across lookahead depths (closest gap first if needed).
        let mut best_pos: Option<(f64, f64)> = None; // (lat_off_from_base_a, esdf_dist)
        let mut best_neg: Option<(f64, f64)> = None;
        for &d_ahead in &[0.72_f64, 0.50, 0.98] {
            let bx = pos[0] + d_ahead * ax_c - robot_lat * (-ax_s);
            let by = pos[1] + d_ahead * ax_s - robot_lat * ax_c;
            for &side in &[1.0_f64, -1.0] {
                let mut d = 0.0_f64;
                while d <= 1.32 + 1e-6 {
                    let lat = robot_lat + side * d;
                    if lat.abs() > 1.45 {
                        break;
                    }
                    // Never jump across a solid side wall into the exterior void or another room.
                    if d > 0.06 {
                        let wx0 = pos[0] - (side * d) * ax_s;
                        let wy0 = pos[1] + (side * d) * ax_c;
                        if query_esdf(wx0, wy0) < cyl_rad - 0.06 {
                            break;
                        }
                    }
                    let px = bx - lat * ax_s;
                    let py = by + lat * ax_c;
                    let clr = query_esdf(px, py);
                    if clr >= esdf_min && query_occ(px, py) == 0 {
                        let slot = if side > 0.0 { &mut best_pos } else { &mut best_neg };
                        let score = clr - 0.07 * (lat - robot_lat).abs();
                        let better = match *slot {
                            None => true,
                            Some((old_lat, old_clr)) => {
                                score > old_clr - 0.07 * (old_lat - robot_lat).abs()
                            }
                        };
                        if better {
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

        let mut modes = [(0.0_f64, 0.0_f64); 2];
        let n_modes: usize;
        let max_esdf_ridge: f64;
        match (best_pos, best_neg) {
            (Some(p), Some(n)) => {
                max_esdf_ridge = p.1.max(n.1);
                let sp = p.1 - 0.05 * (p.0 - robot_lat).abs();
                let sn = n.1 - 0.05 * (n.0 - robot_lat).abs();
                if sp >= sn {
                    modes[0] = p;
                    modes[1] = n;
                } else {
                    modes[0] = n;
                    modes[1] = p;
                }
                n_modes = 2;
            }
            (Some(p), None) => {
                max_esdf_ridge = p.1;
                modes[0] = p;
                n_modes = 1;
            }
            (None, Some(n)) => {
                max_esdf_ridge = n.1;
                modes[0] = n;
                n_modes = 1;
            }
            (None, None) => return (start_idx, None),
        }

        let mut idx = start_idx;
        let max_end = (start_idx + K_CFREE_SEEDS).min(K_MAX_TOTAL);
        // (mode_index, v_frac, align_thread_mode)
        let specs: &[(usize, f64, bool)] = &[
            (0, 0.78, false),
            (0, 0.62, true),
            (1, 0.62, true),
            (0, 0.42, true),
        ];
        for &(m_idx, v_frac, align_thread) in specs {
            if idx >= max_end || m_idx >= n_modes {
                continue;
            }
            self.candidates[idx] = self.build_cfree_ridge_seed(
                pos,
                start_cy,
                start_sy,
                base_a,
                ax_c,
                ax_s,
                modes[m_idx].0,
                z_ref_offset,
                cyl_rad,
                (v_frac * v_max).clamp(0.0, v_max),
                vy_max,
                w_max,
                align_thread,
                flat_plane,
                esdf,
            );
            idx += 1;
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
        let mut sx = pos[0];
        let mut sy = pos[1];
        let mut cy = start_cy;
        let mut s_y = start_sy;
        let mut hint = 0usize;
        let mut ridge_lat = init_lat;
        let esdf_min = (cyl_rad - 0.045).max(0.10);
        let la = if align_thread {
            0.34
        } else {
            (0.40 + 0.18 * v_cap).clamp(0.40, 0.54)
        };

        for step_u in &mut seq {
            let qz = if flat_plane.is_some() {
                pos[2]
            } else {
                let (_, _, _, _, _, z_cur, _, next_hint) = self.project_local(sx, sy, hint);
                hint = next_hint;
                (z_cur + z_ref_offset).clamp(pos[2] - 0.35, pos[2] + 0.35)
            };
            let probe_esdf = |px: f64, py: f64| -> f64 {
                if let Some(fp) = flat_plane {
                    fp.distance_local((px - pos[0]) as f32, (py - pos[1]) as f32) as f64
                } else {
                    esdf.distance_m([px, py, qz]) as f64
                }
            };

            // Project current state onto the smooth passage axis `(ax_c, ax_s)` and track the
            // continuous local 3D ESDF medial-axis ridge ahead without jumping across walls.
            let along = (sx - origin_a[0]) * ax_c + (sy - origin_a[1]) * ax_s;
            let cur_lat = -(sx - origin_a[0]) * ax_s + (sy - origin_a[1]) * ax_c;
            let base_x = origin_a[0] + (along + la) * ax_c;
            let base_y = origin_a[1] + (along + la) * ax_s;
            let far_x = origin_a[0] + (along + 0.72) * ax_c;
            let far_y = origin_a[1] + (along + 0.72) * ax_s;

            // Score candidate lateral ridges by the bottleneck clearance across `[la, 0.72 m]`
            // ahead so open vestibule space in front of a pillar never pulls `ridge_lat` off
            // the committed narrow doorway centerline back into the pillar face.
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
                    let cf = probe_esdf(far_x - cand * ax_s, far_y + cand * ax_c);
                    let clr = cn.min(cf);
                    let score = clr - 0.04 * (cand - init_lat).abs() - 0.04 * dlat.abs();
                    if clr >= esdf_min && score > best_score {
                        best_score = score;
                        best_lat = cand;
                    }
                }
            }
            ridge_lat = 0.70 * best_lat + 0.30 * ridge_lat;

            let tx = base_x - ridge_lat * ax_s;
            let ty = base_y + ridge_lat * ax_c;
            let dx = tx - sx;
            let dy = ty - sy;
            if dx * dx + dy * dy <= 0.0049 {
                *step_u = [0.0; 3];
                continue;
            }
            let err_fwd = cy * dx + s_y * dy;
            let err_lat = -s_y * dx + cy * dy;
            let bearing_err = err_lat.atan2(err_fwd);
            // Heading error relative to the passage axis itself (zero yaw keeps twin-cylinder
            // footprint at minimum 2*cyl_rad width inside razor-tight static gaps).
            let chan_err = (cy * ax_s - s_y * ax_c).atan2(cy * ax_c + s_y * ax_s);
            let lat_gap = ridge_lat - cur_lat;

            let (vx, vy, wz) = if align_thread {
                // Climb onto the C-free ridge first while `|lat_gap|` is large, then lock
                // heading onto `chan_yaw` once near the ridge centerline so the elongated body
                // enters the narrow pinch straight and centered.
                let ridge_lock = ((0.16 - lat_gap.abs()) * (1.0 / 0.12)).clamp(0.0, 0.85);
                let desired_err = ridge_lock * chan_err + (1.0 - ridge_lock) * bearing_err;
                let wz = (2.6 * desired_err).clamp(-w_max, w_max);
                let ay = desired_err.abs();
                let align_scale = if ay >= 1.15 {
                    0.0
                } else if ay <= 0.38 {
                    1.0
                } else {
                    1.0 - (ay - 0.38) * (1.0 / 0.77)
                };
                // Slow slightly while straightening into the gap (`ridge_lock > 0.4 && |chan_err| > 0.25`)
                // so the front cylinder does not overshoot the wall before yaw finishes aligning.
                let turn_brake = if ridge_lock > 0.35 && chan_err.abs() > 0.22 {
                    (1.0 - (chan_err.abs() - 0.22) * 1.1).clamp(0.28, 1.0)
                } else {
                    1.0
                };
                let vx = (v_cap * align_scale * turn_brake).clamp(0.0, v_cap);
                let body_lat_shift = -s_y * (-lat_gap * ax_s) + cy * (lat_gap * ax_c);
                let vy = (1.2 * body_lat_shift).clamp(-vy_max, vy_max);
                (vx, vy, wz)
            } else {
                let wz = (2.2 * bearing_err).clamp(-w_max, w_max);
                let ay = bearing_err.abs();
                let align_scale = if ay >= 1.05 {
                    0.0
                } else if ay <= 0.30 {
                    1.0
                } else {
                    1.0 - (ay - 0.30) * (1.0 / 0.75)
                };
                let vx = (v_cap * align_scale).clamp(0.0, v_cap);
                let vy = (0.85 * err_lat).clamp(-vy_max, vy_max);
                (vx, vy, wz)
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
        seq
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


    /// Estimate upcoming horizontal path curvature `kappa` (rad/m) over `[s_cur, s_cur + 1.0 m]`
    /// directly from precomputed unit tangents on `ref_local` (zero trig, zero allocation).
    #[inline]
    pub(super) fn ref_lookahead_kappa(&self, s_cur: f64) -> f64 {
        if self.ref_is_straight || self.ref_len < 4 {
            return 0.0;
        }
        let last = self.ref_len - 1;
        let s0 = self.ref_local[0].s;
        let i0 = (((s_cur - s0) * (1.0 / REF_SAMPLE_STEP_M)).floor() as isize)
            .clamp(0, last as isize) as usize;
        if i0 >= last {
            return 0.0;
        }
        let ra = self.ref_local[i0];
        let mut max_kappa = 0.0_f64;
        for step in [3usize, 5usize] {
            let ib = (i0 + step).min(last);
            if ib <= i0 {
                continue;
            }
            let rb = self.ref_local[ib];
            let ds = rb.s - ra.s;
            if ds < 0.20 {
                continue;
            }
            let cos_b = (ra.tan_cos * rb.tan_cos + ra.tan_sin * rb.tan_sin).clamp(-1.0, 1.0);
            if cos_b < 0.96 {
                let kappa = (2.0 * (1.0 - cos_b)).max(0.0).sqrt() / ds;
                if kappa > max_kappa {
                    max_kappa = kappa;
                }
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
        start_s: f64,
        _d_goal_xy: f64,
        v_cap: f64,
        vy_max: f64,
        w_max: f64,
        curv_shape: bool,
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
            let vx =
                (v_curv * align_scale * (dist * (1.0 / 0.45)).clamp(0.25, 1.0)).clamp(0.0, v_cap);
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

    /// MPPI-ORCA (arXiv:2507.20293): synthesize up to 2 probabilistic reciprocal collision
    /// avoidance seeds (proactive evasion and close cut-in evasion) constrained jointly by
    /// all tracked dynamic velocity obstacles and corridor wall clearance.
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
        // World-frame current robot velocity.
        let v_cur = [
            init_exec_u[0] * start_cy - init_exec_u[1] * start_sy,
            init_exec_u[0] * start_sy + init_exec_u[1] * start_cy,
        ];
        // Safe lateral room along the local corridor normals `(-tan_sin, tan_cos)` (left) and
        // `(tan_sin, -tan_cos)` (right).
        let wall_half = (ref_here_esdf - cyl_rad - 0.08).max(0.18);
        let extra_r = (0.14 + 0.35 * cp_pad + loc_u).clamp(0.10, 0.28);

        let mut idx = start_idx;
        // Two crisp full-responsibility ORCA seeds (proactive & close cut-in evasion).
        // Avoid slow stalling yield seeds that allow non-yielding adversarial pedestrians to overrun.
        let specs: [(f64, f64, f64, usize); 2] = [
            (1.50, 1.0, 0.92, 8),
            (0.95, 1.0, 0.95, 6),
        ];
        for &(tau, resp, v_scale, hold_steps) in &specs {
            if idx >= max_seeds {
                break;
            }
            let v_pref_mag = (v_scale * v_max).clamp(0.15, v_max);
            let lat_pull = (-0.45 * start_cross).clamp(-0.35 * v_pref_mag, 0.35 * v_pref_mag);
            let mut v_pref = [
                v_pref_mag * start_tan_cos - lat_pull * start_tan_sin,
                v_pref_mag * start_tan_sin + lat_pull * start_tan_cos,
            ];
            let vp_n = v_pref[0].hypot(v_pref[1]);
            if vp_n > v_max && vp_n > 1e-6 {
                let s = v_max / vp_n;
                v_pref[0] *= s;
                v_pref[1] *= s;
            }
            if let Some(v_orca) = self.solve_orca_velocity(
                pos,
                v_cur,
                v_pref,
                v_max,
                tau,
                resp,
                extra_r,
                start_cross,
                start_tan_cos,
                start_tan_sin,
                wall_half,
            ) {
                self.candidates[idx] = self.build_orca_seed(
                    pos,
                    start_cy,
                    start_sy,
                    v_orca,
                    hold_steps,
                    v_max,
                    vy_max,
                    w_max,
                );
                idx += 1;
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
        let mut has_threat = false;
        let inv_tau = 1.0 / tau.max(0.25);

        for p in &self.pred_cache[..self.pred_cache_len] {
            if pos[2] < p.min_z || pos[2] > p.max_z {
                continue;
            }
            let rx = p.curr_xy[0] - pos[0];
            let ry = p.curr_xy[1] - pos[1];
            let dist_sq = rx * rx + ry * ry;
            let comb_r = p.hard_r + extra_r;
            let max_range = comb_r + 3.6;
            if dist_sq > max_range * max_range {
                continue;
            }
            let obs_vx = (p.end_xy[3][0] - p.end_xy[0][0]) / (3.0 * HORIZON_DT_S);
            let obs_vy = (p.end_xy[3][1] - p.end_xy[0][1]) / (3.0 * HORIZON_DT_S);
            let rel_vx = v_cur[0] - obs_vx;
            let rel_vy = v_cur[1] - obs_vy;
            let comb_r_sq = comb_r * comb_r;

            let (u, normal) = if dist_sq > comb_r_sq {
                let wx = rel_vx - rx * inv_tau;
                let wy = rel_vy - ry * inv_tau;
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
                    let cross = rx * wy - ry * wx;
                    let (dx, dy, nx, ny) = if cross > 0.0 {
                        // Left tangent leg (CCW from r); outward normal points CCW from leg.
                        let lx = (rx * leg - ry * comb_r) * inv_d2;
                        let ly = (ry * leg + rx * comb_r) * inv_d2;
                        (lx, ly, -ly, lx)
                    } else {
                        // Right tangent leg (CW from r); outward normal points CW from leg.
                        let lx = (rx * leg + ry * comb_r) * inv_d2;
                        let ly = (ry * leg - rx * comb_r) * inv_d2;
                        (lx, ly, ly, -lx)
                    };
                    let proj = rel_vx * dx + rel_vy * dy;
                    ([proj * dx - rel_vx, proj * dy - rel_vy], [nx, ny])
                }
            } else {
                // Already inside the padded safety disk: separate smoothly over 0.25 s.
                let inv_em = 4.0;
                let wx = rel_vx - rx * inv_em;
                let wy = rel_vy - ry * inv_em;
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

            has_threat = true;
            lines[n_lines] = OrcaLine {
                point: [v_cur[0] + resp * u[0], v_cur[1] + resp * u[1]],
                normal,
            };
            n_lines += 1;
        }
        if !has_threat {
            return None;
        }

        // Add soft corridor wall half-planes so ORCA chooses a wall-feasible passing velocity.
        let wall_tau = 0.85_f64;
        let left_margin = (wall_half - start_cross).max(-0.15);
        let right_margin = (wall_half + start_cross).max(-0.15);
        // Left wall normal points right `(tan_sin, -tan_cos)`: v_lat <= left_margin / wall_tau.
        let left_cap = left_margin / wall_tau;
        lines[n_lines] = OrcaLine {
            point: [-left_cap * tan_sin, left_cap * tan_cos],
            normal: [tan_sin, -tan_cos],
        };
        n_lines += 1;
        // Right wall normal points left `(-tan_sin, tan_cos)`: -v_lat <= right_margin / wall_tau.
        let right_cap = right_margin / wall_tau;
        lines[n_lines] = OrcaLine {
            point: [right_cap * tan_sin, -right_cap * tan_cos],
            normal: [-tan_sin, tan_cos],
        };
        n_lines += 1;

        Some(solve_orca_lp(&lines[..n_lines], v_pref, v_max))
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
        let mut sx = pos[0];
        let mut sy = pos[1];
        let mut cy = start_cy;
        let mut s_y = start_sy;
        let mut hint = 0usize;
        let v_orca_mag = v_orca[0].hypot(v_orca[1]);
        let mut target_lat = 0.0_f64;

        for (t, step_u) in seq.iter_mut().enumerate() {
            let (s_cur, _, signed_cross, tan_cos, tan_sin, _, _, next_hint) =
                self.project_local(sx, sy, hint);
            hint = next_hint;
            let (vx, vy, wz) = if t < hold_steps {
                target_lat = signed_cross;
                if v_orca_mag < 0.04 {
                    // Hold & align gently parallel to the corridor while letting the actor pass.
                    let cos_e = cy * tan_cos + s_y * tan_sin;
                    let sin_e = cy * tan_sin - s_y * tan_cos;
                    let wz = (2.0 * sin_e.atan2(cos_e)).clamp(-w_max, w_max);
                    (0.0, 0.0, wz)
                } else {
                    let body_vx = cy * v_orca[0] + s_y * v_orca[1];
                    let body_vy = -s_y * v_orca[0] + cy * v_orca[1];
                    // Steer smoothly toward the ORCA velocity heading while using lateral strafe
                    // immediately at t=0 so the robot enters the safe half-plane without lag.
                    let heading_err = body_vy.atan2(body_vx.max(0.05));
                    let wz = (2.2 * heading_err).clamp(-w_max, w_max);
                    let vx = body_vx.clamp(0.0, v_max);
                    let vy = (body_vy * 1.6).clamp(-vy_max, vy_max);
                    (vx, vy, wz)
                }
            } else {
                // Rejoin parallel to the corridor along the achieved safe passing lane.
                let base = self.sample_ref_at_s((s_cur + 0.45).min(self.ref_total_s));
                let tx = base[0] - target_lat * tan_sin;
                let ty = base[1] + target_lat * tan_cos;
                let dx = tx - sx;
                let dy = ty - sy;
                let err_fwd = cy * dx + s_y * dy;
                let err_lat = -s_y * dx + cy * dy;
                let yaw_err = err_lat.atan2(err_fwd.max(0.05));
                let wz = (2.4 * yaw_err).clamp(-w_max, w_max);
                let align_scale = (1.0 - (yaw_err.abs() - 0.35).max(0.0) * 0.9).clamp(0.25, 1.0);
                let vx = (v_max * 0.85 * align_scale).clamp(0.0, v_max);
                let vy = (0.75 * err_lat).clamp(-vy_max, vy_max);
                (vx, vy, wz)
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
        seq
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct OrcaLine {
    pub(super) point: [f64; 2],
    pub(super) normal: [f64; 2],
}

/// Exact 1D projection onto boundary line `i` subject to prior half-planes `0..i` and speed disk.
fn orca_lp1(
    lines: &[OrcaLine],
    line_no: usize,
    v_pref: [f64; 2],
    v_max: f64,
    out: &mut [f64; 2],
) -> bool {
    let q = lines[line_no].point;
    let n = lines[line_no].normal;
    let t = [-n[1], n[0]];
    let qt = q[0] * t[0] + q[1] * t[1];
    let disc = qt * qt - (q[0] * q[0] + q[1] * q[1] - v_max * v_max);
    if disc < 0.0 {
        return false;
    }
    let sqrt_d = disc.sqrt();
    let mut t_left = -qt - sqrt_d;
    let mut t_right = -qt + sqrt_d;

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
            if s > t_left {
                t_left = s;
            }
        } else if s < t_right {
            t_right = s;
        }
        if t_left > t_right + 1e-9 {
            return false;
        }
    }
    let s_opt = ((v_pref[0] - q[0]) * t[0] + (v_pref[1] - q[1]) * t[1]).clamp(t_left, t_right);
    *out = [q[0] + s_opt * t[0], q[1] + s_opt * t[1]];
    true
}

/// Exact 2D half-plane linear program inside `||v|| <= v_max` with smooth infeasibility relaxation.
pub(super) fn solve_orca_lp(lines: &[OrcaLine], v_pref: [f64; 2], v_max: f64) -> [f64; 2] {
    let mut res = v_pref;
    let r_len = res[0].hypot(res[1]);
    if r_len > v_max && r_len > 1e-9 {
        let s = v_max / r_len;
        res[0] *= s;
        res[1] *= s;
    }
    let mut feasible = true;
    for i in 0..lines.len() {
        let l = lines[i];
        let signed = (res[0] - l.point[0]) * l.normal[0] + (res[1] - l.point[1]) * l.normal[1];
        if signed < -1e-9 {
            let saved = res;
            if !orca_lp1(lines, i, v_pref, v_max, &mut res) {
                res = saved;
                feasible = false;
                break;
            }
        }
    }
    if !feasible {
        // Minimize worst-case half-plane penetration inside the speed disk via bounded relaxation.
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
            let n = res[0].hypot(res[1]);
            if n > v_max && n > 1e-9 {
                let s = v_max / n;
                res[0] *= s;
                res[1] *= s;
            }
        }
    }
    res
}

/// Pre-compute fixed temporally-correlated Gaussian noise bank (Nav2 MPPI `regenerate_noises=false`).
pub(super) fn build_noise_bank() -> Vec<[[f64; 3]; HORIZON_STEPS]> {
    let mut rng = Xorshift64(0x9E37_79B9_7F4A_7C15);
    let mut bank = vec![[[0.0; 3]; HORIZON_STEPS]; K_NOISE_TOTAL];
    // AR(1) temporal correlation produces smooth physical trajectories while preserving
    // sharp t=0 evasive response for sudden dynamic cut-ins and full-horizon turn variance.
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

