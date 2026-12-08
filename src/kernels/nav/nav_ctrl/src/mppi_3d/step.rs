use std::f64::consts::PI;

use crate::control::LtNavTwist;
use lingtu_nav_geom::esdf_3d::LocalEsdf3d;
use lingtu_nav_geom::scan_grid::ScanGridView;

use super::reference::normalize_angle;
use super::rollout::savitzky_golay_smooth;
use super::{
    finite_clamp, Mppi3dConfig, Mppi3dController, Mppi3dStepOutcome, RolloutCtx, RolloutEval,
    HORIZON_DT_S, HORIZON_STEPS, INFEASIBLE_COST, K_FINE_NOISE, K_NOISE_TOTAL, REF_WINDOW_M,
    STALL_TIMEOUT_DYNAMIC_S, STALL_TIMEOUT_STATIC_S,
};

impl Mppi3dController {
    /// Execute one 50 Hz local control tick using exact 3D `ScanGridView` + `LocalEsdf3d`.
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        measured_vel: LtNavTwist,
        reference_path: &[[f64; 3]],
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        now_s: f64,
        cfg: &Mppi3dConfig,
        grid: &ScanGridView<'_>,
        esdf: &LocalEsdf3d,
    ) -> Mppi3dStepOutcome {
        if !pos[0].is_finite()
            || !pos[1].is_finite()
            || !pos[2].is_finite()
            || !yaw.is_finite()
            || !goal_xyz[0].is_finite()
            || !goal_xyz[1].is_finite()
            || !goal_xyz[2].is_finite()
        {
            self.reset_shaper();
            return Mppi3dStepOutcome::Blocked("non_finite_state");
        }

        let dt_ctrl = match self.last_step_s {
            Some(prev) if now_s.is_finite() && now_s > prev => (now_s - prev).clamp(0.005, 0.15),
            _ => 0.02,
        };
        if now_s.is_finite() {
            self.last_step_s = Some(now_s);
        }

        // Detect large localization relocalization jumps and clear stale warm-start/detour bias
        // while keeping actuator `last_cmd` smooth.
        if let Some(prev_p) = self.last_pos {
            let jx = pos[0] - prev_p[0];
            let jy = pos[1] - prev_p[1];
            let jz = (pos[2] - prev_p[2]).abs();
            if jx * jx + jy * jy > 0.50 * 0.50 || jz > 0.35 {
                self.u_seq = [[0.0; 3]; HORIZON_STEPS];
                self.detour_side = 0;
                self.detour_hold_ticks = 0;
                self.cmd_hist_len = 0;
            }
        }
        self.last_pos = Some(pos);

        let v_max = finite_clamp(cfg.max_speed_mps, 0.10, 2.5, 0.8);
        let vy_max = finite_clamp(cfg.max_lateral_mps, 0.0, 0.50, 0.28).min(0.45 * v_max);
        let w_max = finite_clamp(cfg.max_yaw_rate_rad_s, 0.20, 2.5, 1.2);
        let v_min = finite_clamp(cfg.min_speed_mps, 0.02, v_max, 0.05);
        let acc_max = finite_clamp(cfg.max_accel_mps2, 0.25, 4.0, 1.2);
        let w_acc_max = finite_clamp(cfg.max_yaw_accel_rad_s2, 0.5, 6.0, 2.0);
        let acc_rad = finite_clamp(cfg.acceptance_radius_m, 0.05, 5.0, 0.25);
        let h_tol = finite_clamp(cfg.height_tolerance_m, 0.10, 5.0, 0.75);
        let esdf_margin = finite_clamp(cfg.esdf_margin_m, 0.10, 1.5, 0.36);
        let temp = finite_clamp(cfg.temperature, 0.05, 5.0, 0.45);

        let d_goal_xy = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
        let d_goal_z = (goal_xyz[2] - pos[2]).abs();

        // 1. Terminal goal arrival and optional terminal yaw alignment (with 18 cm hysteresis once
        //    latched so normal 2–4 cm quadruped stepping drift during in-place spin never chatters).
        let in_goal_zone = d_goal_xy <= acc_rad && d_goal_z <= h_tol;
        let stay_terminal = self.terminal_aligning
            && align_terminal_yaw
            && goal_yaw.is_some()
            && d_goal_xy <= acc_rad + 0.18
            && d_goal_z <= h_tol + 0.10;
        if in_goal_zone || stay_terminal {
            if !align_terminal_yaw || goal_yaw.is_none() {
                self.reset();
                return Mppi3dStepOutcome::Reached;
            }
            self.terminal_aligning = true;
            let target_yaw = goal_yaw.unwrap();
            let yaw_err = normalize_angle(target_yaw - yaw);
            self.last_yaw_error_rad = yaw_err;
            if yaw_err.abs() <= 0.15 {
                self.reset();
                return Mppi3dStepOutcome::Reached;
            }
            if self.terminal_turn_dir != 0
                && (yaw_err.abs() <= 0.60 || yaw_err * (self.terminal_turn_dir as f64) > 0.0)
            {
                self.terminal_turn_dir = 0;
            }
            let mut turn_dir = if self.terminal_turn_dir != 0 {
                self.terminal_turn_dir as f64
            } else {
                yaw_err.signum()
            };
            let step_span = yaw_err.abs().min(0.25);
            let step_yaw = yaw + step_span * turn_dir;
            if !grid.turn_clear(pos, yaw, step_yaw) {
                let mut flipped = false;
                if self.terminal_turn_dir == 0 && yaw_err.abs() > 1.2 {
                    let alt_dir = -turn_dir;
                    // Verify the full opposite-way sweep in two halves (< PI each) so asymmetric
                    // bodies flip cleanly around side walls while blocked symmetric turns fail fast.
                    let total_alt = (2.0 * PI - yaw_err.abs() - 0.15).max(0.0);
                    let mid = yaw + (0.5 * total_alt) * alt_dir;
                    let end = yaw + total_alt * alt_dir;
                    if grid.turn_clear(pos, yaw, mid) && grid.turn_clear(pos, mid, end) {
                        self.terminal_turn_dir = alt_dir as i8;
                        turn_dir = alt_dir;
                        flipped = true;
                    }
                }
                if !flipped {
                    self.terminal_turn_dir = 0;
                    self.reset_shaper();
                    self.consecutive_blocked += 1;
                    return Mppi3dStepOutcome::Blocked("terminal_yaw_blocked");
                }
            }
            // Keep terminal alignment above real quadruped RL in-place yaw deadband (~0.35 rad/s).
            let min_align_wz = 0.40_f64.min(w_max);
            let eff_err = if self.terminal_turn_dir != 0 {
                (2.0 * PI - yaw_err.abs()).max(yaw_err.abs())
            } else {
                yaw_err.abs()
            };
            let raw_wz = (1.8 * eff_err).clamp(min_align_wz, w_max) * turn_dir;
            let cmd = self.shape_command(
                LtNavTwist {
                    vx: 0.0,
                    vy: 0.0,
                    wz: raw_wz,
                },
                dt_ctrl,
                0.0,
                v_max,
                vy_max,
                w_max,
                v_min,
                acc_max,
                w_acc_max,
                true,
            );
            self.consecutive_blocked = 0;
            return Mppi3dStepOutcome::Command {
                twist: cmd,
                progress: 0.99,
                execution_frozen: true,
                yaw_error_rad: yaw_err,
                min_clearance_m: (esdf.twin_cylinder_distance_m(
                    pos,
                    yaw,
                    grid.grid.cylinder_offset(),
                ) as f64
                    - grid.grid.cylinder_radius())
                .max(0.0),
                local_path: vec![pos, goal_xyz],
                margin_escaping: false,
            };
        }
        self.terminal_aligning = false;
        self.terminal_turn_dir = 0;

        // 2. Build local 3D reference sub-polyline from global path (or direct goal segment).
        let (start_s, progress) = self.extract_local_reference(pos, reference_path, goal_xyz);
        let mut stair_slope_mag = 0.0_f64;
        if !self.ref_is_flat {
            for s in &self.ref_local[..self.ref_len] {
                if s.s > start_s + 1.5 {
                    break;
                }
                stair_slope_mag = stair_slope_mag.max(s.slope_sin.abs());
            }
        }
        let in_stair_regime = !self.ref_is_flat && stair_slope_mag >= 0.22;
        let v_max = if in_stair_regime { v_max.min(0.50) } else { v_max };
        let vy_max = if in_stair_regime { vy_max.min(0.22) } else { vy_max };
        let w_max = if in_stair_regime { w_max.min(0.85) } else { w_max };
        let lookahead_pt = self.sample_ref_at_s(start_s + 0.45_f64.min(d_goal_xy.max(0.15)));
        let heading_to_ref = (lookahead_pt[1] - pos[1]).atan2(lookahead_pt[0] - pos[0]);
        let start_yaw_err = normalize_angle(heading_to_ref - yaw);
        self.last_yaw_error_rad = start_yaw_err;

        // 3. Check starting 3D clearance & whether monotonic-ESDF margin departure is active.
        let cyl_rad = grid.grid.cylinder_radius().max(0.10);
        let cyl_off = grid.grid.cylinder_offset().max(0.0);
        let (start_sy, start_cy) = yaw.sin_cos();
        let (_, _, start_cross, start_tan_cos, start_tan_sin, start_z_ref, start_slope_sin, _) =
            self.project_local(pos[0], pos[1], 0);
        // Anchor near-field 3D rollout Z to actual pose elevation so static MLS-vs-odom Z
        // quantization offsets cannot levitate rollouts over low rock ledges at t=0.
        let z_ref_offset = if start_z_ref.is_finite() {
            (pos[2] - start_z_ref).clamp(-0.30, 0.30)
        } else {
            0.0
        };
        let start_z_half = if start_slope_sin.abs() > 0.02 {
            let cos_align = start_cy * start_tan_cos + start_sy * start_tan_sin;
            cyl_off * (start_slope_sin * cos_align).clamp(-0.65, 0.65)
        } else {
            0.0
        };
        let start_occ = grid.cylinder_occupancy_pitched(pos, yaw, start_cy, start_sy, start_z_half);
        let start_esdf =
            esdf.twin_cylinder_distance_pitched(pos, start_cy, start_sy, cyl_off, start_z_half)
                as f64;
        let in_start_margin = start_occ != 0;
        let departure_floor = if in_start_margin {
            // Never permit motion deeper into a real physical obstacle; 0.04 m slack absorbs
            // 0.10 m ESDF trilinear quantization on grazing wall margins.
            if grid.grid.no_go_pose(pos, yaw, 0.0) || start_esdf < cyl_rad * 0.50 {
                self.reset_shaper();
                self.consecutive_blocked += 1;
                return Mppi3dStepOutcome::Blocked("start_in_collision");
            }
            (start_esdf - 0.04).max(cyl_rad * 0.50)
        } else {
            0.0
        };

        // Hysteresis for large initial heading alignment (prevents wide corner swing).
        // Do not latch in-place alignment while actively dodging dynamic obstacles, where
        // turning off the centerline temporarily increases heading error to `ref_local`.
        // In open space well clear of walls, release slightly earlier so forward arcs take over.
        let enter_rad = finite_clamp(cfg.heading_align_enter_rad, 0.45, 1.45, 0.90);
        let exit_rad = finite_clamp(cfg.heading_align_exit_rad, 0.15, enter_rad * 0.85, 0.35);
        let open_exit_rad = if !in_start_margin && start_esdf > cyl_rad + 0.12 {
            exit_rad.max(0.50)
        } else {
            exit_rad
        };
        let has_live_preds = !grid.grid.predictions().is_empty();
        let align_enter_thr = if in_stair_regime {
            1.35
        } else {
            (enter_rad + 0.15).min(1.25)
        };
        if self.aligning_heading {
            if start_yaw_err.abs() <= open_exit_rad
                || (has_live_preds && start_yaw_err.abs() < 1.75)
            {
                self.aligning_heading = false;
            }
        } else if !has_live_preds
            && start_yaw_err.abs() > align_enter_thr
            && d_goal_xy > acc_rad * 1.4
        {
            self.aligning_heading = true;
        }

        // 4. Compute in-flight command-delay feedforward (exact 60 ms ZOH over `cmd_hist`) +
        //    precompute dynamic-obstacle trajectory positions and flat-floor slices once per tick.
        let init_exec_u = if measured_vel.vx.is_finite()
            && measured_vel.vy.is_finite()
            && measured_vel.wz.is_finite()
        {
            [measured_vel.vx, measured_vel.vy, measured_vel.wz]
        } else {
            [self.last_cmd.vx, self.last_cmd.vy, self.last_cmd.wz]
        };
        let (inflight_u, delay_frac) = if has_live_preds && self.cmd_hist_len > 0 {
            const CMD_HIST_WINDOW_S: f64 = 0.06;
            let mut elapsed = 0.0;
            let mut sum = [0.0; 3];
            for &(c, c_dt) in self.cmd_hist[..self.cmd_hist_len as usize].iter().rev() {
                let w = c_dt.min(CMD_HIST_WINDOW_S - elapsed);
                if w <= 0.0 {
                    break;
                }
                sum[0] += c.vx * w;
                sum[1] += c.vy * w;
                sum[2] += c.wz * w;
                elapsed += w;
                if elapsed >= CMD_HIST_WINDOW_S - 1e-9 {
                    break;
                }
            }
            if elapsed > 1e-6 {
                (
                    [sum[0] / elapsed, sum[1] / elapsed, sum[2] / elapsed],
                    (elapsed / HORIZON_DT_S).min(0.50),
                )
            } else {
                (init_exec_u, 0.0)
            }
        } else {
            (init_exec_u, 0.0)
        };

        self.prepare_pred_cache(grid, pos, start_cy, start_sy, cyl_off);
        let flat_plane = if self.ref_is_flat {
            esdf.flat_plane(pos)
        } else {
            None
        };
        let flat_z_slice = if self.ref_is_flat && flat_plane.is_none() && esdf.valid() {
            Some(esdf.z_slice(pos[2]))
        } else {
            None
        };
        let flat_occ_plane = if self.ref_is_flat {
            grid.flat_occ_plane(pos)
        } else {
            None
        };
        let flat_occ_z = if self.ref_is_flat {
            grid.flat_occ_z_plane(pos[2])
        } else {
            None
        };
        let goal_yaw_sc = goal_yaw.filter(|g| g.is_finite()).map(|g| g.sin_cos());

        // Target point along reference path at horizon reach.
        let horizon_reach = (v_max * (HORIZON_STEPS as f64) * HORIZON_DT_S).clamp(1.2, REF_WINDOW_M);
        let target_s = (start_s + horizon_reach).min(self.ref_total_s);
        let target_pt = self.sample_ref_at_s(target_s);

        // Update detour-side hold decay when robot returns to centerline with clear sightline.
        if self.detour_hold_ticks > 0 {
            self.detour_hold_ticks -= 1;
            if self.detour_hold_ticks == 0 && start_cross.abs() < 0.10 {
                self.detour_side = 0;
            }
        }

        // 5. Two-phase candidate generation & specialized 3D evaluation with lossless branch-and-bound:
        //    - Evaluate 12 core cruise seeds first to establish a tight `min_cost` and detect clutter.
        //    - In tight/cluttered/dynamic scenes, evaluate the remaining 24 emergency/yield seeds
        //      BEFORE noise so all 44 noise rollouts prune immediately against the tightest `min_cost`.
        //    - In open cruise, skip emergency seeds + broad noise and evaluate only 32 fine perturbations.
        let has_preds = self.pred_cache_len > 0;
        // Exact 3D probe along `ref_local` ahead: when a static obstacle obstructs the centerline
        // itself (e.g. wide asymmetric overhang or blind pillar), scan outward inside the corridor
        // walls to locate the nearest 3D-passable lateral opening (`bypass_lat`).
        let (ref_blocked_ahead, bypass_lat) = if !in_stair_regime {
            self.find_bypass_lane(
                pos,
                start_s,
                z_ref_offset,
                start_cross,
                cyl_off,
                flat_occ_plane,
                grid,
            )
        } else {
            (false, 0.0)
        };
        let target_pt = if bypass_lat.abs() > 1e-3 {
            let base = self.sample_ref_at_s(target_s);
            let (_, _, _, tc, ts, _, _, _) = self.project_local(base[0], base[1], 0);
            [base[0] - bypass_lat * ts, base[1] + bypass_lat * tc, base[2]]
        } else {
            target_pt
        };
        let esdf_res_m = esdf.resolution_m() as f64;
        let eff_esdf_margin = if has_preds {
            esdf_margin.min(0.20)
        } else {
            esdf_margin
        };
        let crit_margin = if has_preds { 0.05 } else { 0.10 };
        let mut ctx = RolloutCtx {
            start_pos: pos,
            start_yaw: yaw,
            start_cy,
            start_sy,
            init_exec_u,
            inflight_u,
            delay_frac,
            start_s,
            z_ref_offset,
            target_s,
            target_pt,
            goal_xyz,
            goal_yaw_sc,
            align_terminal_yaw,
            v_max,
            acc_rad,
            cyl_rad,
            cyl_off,
            in_start_margin,
            in_stair_regime,
            ref_blocked_ahead,
            bypass_lat,
            reverse_yield: false,
            start_esdf,
            departure_floor,
            esdf_valid: esdf.valid(),
            esdf_safe_shell: cyl_rad + 0.75 * esdf_res_m + grid.grid.resolution() + 0.02,
            esdf_hard_reject: (cyl_rad - esdf_res_m - 0.02).max(0.05),
            eff_esdf_margin,
            inv_margin: 1.0 / eff_esdf_margin.max(0.10),
            crit_margin,
            inv_crit: 1.0 / crit_margin,
            cross_w: if in_stair_regime {
                5.0
            } else if has_preds {
                1.4
            } else if ref_blocked_ahead && bypass_lat.abs() > 1e-3 {
                2.6
            } else if ref_blocked_ahead {
                1.2
            } else {
                4.2
            },
            inv_two_acc: 1.0 / (2.0 * acc_max.max(0.40)),
            end_goal_s_thr: self.ref_total_s - 0.35,
            v_bound_dt: (v_max.max(init_exec_u[0].abs() + init_exec_u[1].abs()) + vy_max)
                * HORIZON_DT_S,
            flat_plane,
            flat_z_slice,
            flat_occ_plane,
            flat_occ_z,
            grid,
            esdf,
        };
        let flat_fast = flat_plane.is_some() && flat_occ_plane.is_some();

        let core_k = self.build_core_seeds(
            pos, start_cy, start_sy, start_s, d_goal_xy, v_max, vy_max, w_max,
        );
        let mut min_cost = INFEASIBLE_COST;
        let mut best_k: Option<usize> = None;
        let mut feasible_count = 0usize;
        let mut best_eval = RolloutEval {
            feasible: false,
            cost: INFEASIBLE_COST,
            end_s: start_s,
            end_goal_dist: d_goal_xy,
            end_yaw_err: start_yaw_err,
            min_clearance_m: 0.0,
            lateral_bias: 0.0,
            escaped_margin: false,
        };
        let prune_margin = 14.0 * temp + 1.5;

        self.eval_range(
            0..core_k,
            &ctx,
            flat_fast,
            has_preds,
            false,
            prune_margin,
            &mut min_cost,
            &mut best_k,
            &mut feasible_count,
            &mut best_eval,
        );

        let need_phase2 = has_preds
            || ref_blocked_ahead
            || in_start_margin
            || self.aligning_heading
            || best_k.is_none()
            || best_eval.min_clearance_m < esdf_margin * 0.75
            || (best_eval.end_s - start_s) < 0.65 * horizon_reach.min(self.ref_total_s - start_s);
        let mut total_k = core_k;
        if need_phase2 {
            let after_extra = self.append_extra_seeds(
                total_k,
                pos,
                start_cy,
                start_sy,
                v_max,
                vy_max,
                w_max,
                in_stair_regime,
                bypass_lat,
            );
            let after_noise = self.append_noise_candidates(
                after_extra,
                K_NOISE_TOTAL,
                v_max,
                vy_max,
                w_max,
            );
            self.eval_range(
                total_k..after_noise,
                &ctx,
                flat_fast,
                has_preds,
                false,
                prune_margin,
                &mut min_cost,
                &mut best_k,
                &mut feasible_count,
                &mut best_eval,
            );
            total_k = after_noise;
        } else {
            let after_noise = self.append_noise_candidates(
                total_k,
                K_FINE_NOISE,
                v_max,
                vy_max,
                w_max,
            );
            self.eval_range(
                total_k..after_noise,
                &ctx,
                flat_fast,
                has_preds,
                false,
                prune_margin,
                &mut min_cost,
                &mut best_k,
                &mut feasible_count,
                &mut best_eval,
            );
            total_k = after_noise;
        }

        let v_rev_max = (0.85 * v_max).clamp(0.30_f64.min(v_max), 0.72_f64.min(v_max));
        let mut relaxed_dyn = false;
        let mut reverse_yielding = false;
        // Measure bottleneck width along the reference centerline ahead (never along robot body
        // yaw, which points at side walls during normal lateral dodges in wide corridors).
        let ref_ahead_esdf = if has_preds && self.ref_total_s > start_s + 0.25 {
            let d1 = esdf.distance_m(self.sample_ref_at_s((start_s + 0.65).min(self.ref_total_s)))
                as f64;
            let d2 = esdf.distance_m(self.sample_ref_at_s((start_s + 1.15).min(self.ref_total_s)))
                as f64;
            d1.min(d2)
        } else {
            start_esdf
        };
        let narrow_bottleneck = start_esdf < cyl_rad + 0.38 && start_cross.abs() < 0.18;
        let aligned_with_choke = (start_cy * start_tan_cos + start_sy * start_tan_sin) > 0.65;
        let in_choke = narrow_bottleneck
            || (aligned_with_choke
                && start_cross.abs() < 0.55
                && ref_ahead_esdf < cyl_rad + 0.38);
        let forward_stalled_in_choke = match best_k {
            None => true,
            Some(_) => {
                // Keep reverse-yield active until clear of the oncoming centerline (`>= 0.50 m`)
                // or forward progress resumes once the actor has passed.
                (best_eval.end_s - start_s) < 0.45
                    && (narrow_bottleneck || best_eval.lateral_bias.abs() < 0.50)
            }
        };
        // Check if any tracked dynamic actor is closing in ahead inside the narrow bottleneck.
        let actor_closing_ahead = in_choke
            && self.pred_cache[..self.pred_cache_len].iter().any(|p| {
                let dx = p.end_xy[0][0] - pos[0];
                let dy = p.end_xy[0][1] - pos[1];
                let fwd = dx * start_tan_cos + dy * start_tan_sin;
                let lat = -dx * start_tan_sin + dy * start_tan_cos;
                let vx_p = (p.end_xy[3][0] - p.end_xy[0][0]) / (3.0 * HORIZON_DT_S);
                let vy_p = (p.end_xy[3][1] - p.end_xy[0][1]) / (3.0 * HORIZON_DT_S);
                let closing = dx * vx_p + dy * vy_p < -0.10;
                fwd > -0.15 && fwd < 2.6 && lat.abs() < 0.65 && closing
            });

        // Narrow-bottleneck controlled reverse-yield: ONLY when inside or blocking the mouth of
        // an impassable choke against a closing dynamic actor. Every reverse candidate is still
        // strictly checked against 3D static voxels behind the robot.
        if has_preds
            && in_choke
            && (best_k.is_none() || (forward_stalled_in_choke && actor_closing_ahead))
        {
            let saved_best_seq = best_k.map(|k| self.candidates[k]);
            let saved_best_eval = best_eval;
            let saved_min_cost = min_cost;
            let saved_feasible_count = feasible_count;
            let rev_k = self.build_reverse_yield_seeds(
                pos,
                start_cy,
                start_sy,
                v_rev_max,
                vy_max,
                w_max,
                narrow_bottleneck,
            );
            ctx.reverse_yield = true;
            min_cost = INFEASIBLE_COST;
            best_k = None;
            feasible_count = 0;
            self.eval_range(
                0..rev_k,
                &ctx,
                flat_fast,
                true,
                false,
                prune_margin,
                &mut min_cost,
                &mut best_k,
                &mut feasible_count,
                &mut best_eval,
            );
            if best_k.is_none() && saved_best_seq.is_none() {
                relaxed_dyn = true;
                self.eval_range(
                    0..rev_k,
                    &ctx,
                    flat_fast,
                    true,
                    true,
                    prune_margin,
                    &mut min_cost,
                    &mut best_k,
                    &mut feasible_count,
                    &mut best_eval,
                );
            }
            if best_k.is_some() {
                reverse_yielding = true;
                total_k = rev_k;
            } else {
                ctx.reverse_yield = false;
                relaxed_dyn = false;
                if let Some(seq) = saved_best_seq {
                    self.candidates[0] = seq;
                    self.costs[0] = saved_min_cost;
                    self.feasible[0] = true;
                    self.lateral_bias[0] = saved_best_eval.lateral_bias;
                    best_k = Some(0);
                    total_k = 1;
                    best_eval = saved_best_eval;
                    min_cost = saved_min_cost;
                    feasible_count = saved_feasible_count.min(1);
                } else {
                    best_k = None;
                }
            }
        }

        if best_k.is_none() && has_preds && !narrow_bottleneck {
            // Emergency 2nd-chance evasive escape in passable corridors: never freeze dead on
            // the centerline when stale/noisy 1.0 s predictions reject all candidates — keep
            // static 3D collision strictly hard, forbid advancing closer into point-blank actors
            // at t=0, and use a front-loaded dynamic barrier to pull into an open shoulder.
            relaxed_dyn = true;
            self.eval_range(
                0..total_k,
                &ctx,
                flat_fast,
                true,
                true,
                prune_margin,
                &mut min_cost,
                &mut best_k,
                &mut feasible_count,
                &mut best_eval,
            );
        }
        // Blocked steep narrow stairs without moving actors: retreat axially back toward landing
        // rather than spinning broadside or freezing on steps.
        let stair_forward_blocked = best_k.is_none()
            || ((best_eval.end_s - start_s) < 0.14
                && (d_goal_xy - best_eval.end_goal_dist) < 0.10
                && !best_eval.escaped_margin);
        if in_stair_regime && !has_preds && stair_forward_blocked {
            let rev_k = self.build_stair_retreat_seeds(
                pos,
                start_cy,
                start_sy,
                v_rev_max.min(0.30),
                vy_max.min(0.05),
                w_max.min(0.45),
            );
            ctx.reverse_yield = true;
            min_cost = INFEASIBLE_COST;
            best_k = None;
            feasible_count = 0;
            self.eval_range(
                0..rev_k,
                &ctx,
                flat_fast,
                false,
                false,
                prune_margin,
                &mut min_cost,
                &mut best_k,
                &mut feasible_count,
                &mut best_eval,
            );
            if best_k.is_some() {
                reverse_yielding = true;
                total_k = rev_k;
            } else {
                // No axial retreat room behind (e.g. rear wall) -> stay fail-closed.
                self.u_seq = [[0.0; 3]; HORIZON_STEPS];
                self.reset_shaper();
                self.consecutive_blocked += 1;
                return Mppi3dStepOutcome::Blocked("mppi_no_progress");
            }
        }

        let Some(best_idx) = best_k else {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            return Mppi3dStepOutcome::Blocked("mppi_no_feasible_rollout");
        };
        // Safety guard: never let a relaxed forward escape charge into a narrow bottleneck.
        if relaxed_dyn
            && !reverse_yielding
            && start_esdf < cyl_rad + 0.35
            && start_cross.abs() < 0.15
            && best_eval.lateral_bias.abs() < 0.22
        {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            return Mppi3dStepOutcome::Blocked("mppi_no_feasible_rollout");
        }
        let v_lo = if reverse_yielding { -v_rev_max } else { 0.0 };

        // 6. Softmax-weighted control fusion + Savitzky-Golay filter with 3D collision re-check.
        let mut u_blend = [[0.0; 3]; HORIZON_STEPS];
        let mut w_sum = 0.0;
        let best_side = self.lateral_bias[best_idx];
        let best_wz0 = self.candidates[best_idx][0][2];
        // Sharpen softmax temperature under active dynamic obstacles so evasive turns stay decisive.
        let eff_temp = if has_preds { (temp * 0.55).max(0.12) } else { temp };
        let inv_temp = 1.0 / eff_temp;
        let side_guard_thr = if has_preds { 0.04 } else { 0.14 };
        for k in 0..total_k {
            if !self.feasible[k] {
                continue;
            }
            // Prevent bi-modal averaging of opposite detour branches (and under active dynamic
            // obstacles, prevent opposite-turn or straight/timid rollouts from diluting a dodge).
            if best_side.abs() > side_guard_thr {
                let side_k = self.lateral_bias[k];
                if (side_k.abs() > side_guard_thr && best_side.signum() != side_k.signum())
                    || (has_preds && side_k * best_side <= 0.0)
                {
                    continue;
                }
            }
            if has_preds && best_wz0.abs() > 0.25 && self.candidates[k][0][2] * best_wz0 < -0.05 {
                continue;
            }
            let diff = ((self.costs[k] - min_cost) * inv_temp).min(40.0);
            let w = (-diff).exp();
            if w > 1e-6 {
                w_sum += w;
                let cand = &self.candidates[k];
                for t in 0..HORIZON_STEPS {
                    u_blend[t][0] += w * cand[t][0];
                    u_blend[t][1] += w * cand[t][1];
                    u_blend[t][2] += w * cand[t][2];
                }
            }
        }
        if w_sum > 1e-9 && feasible_count > 1 {
            let inv_w = 1.0 / w_sum;
            for step_u in &mut u_blend {
                step_u[0] *= inv_w;
                step_u[1] *= inv_w;
                step_u[2] *= inv_w;
            }
        } else {
            u_blend = self.candidates[best_idx];
        }

        let u_sg = if has_preds
            && ((u_blend[0][2] - self.last_cmd.wz).abs() > 0.35 || reverse_yielding)
        {
            // Skip t=0 lag toward stale `last_cmd` when initiating a decisive dynamic evasion.
            savitzky_golay_smooth(
                &u_blend,
                LtNavTwist {
                    vx: u_blend[0][0],
                    vy: u_blend[0][1],
                    wz: u_blend[0][2],
                },
                v_lo,
                v_max,
                vy_max,
                w_max,
            )
        } else {
            savitzky_golay_smooth(&u_blend, self.last_cmd, v_lo, v_max, vy_max, w_max)
        };
        let mut u_star = u_sg;
        let mut star_eval = self.eval_exact(&u_star, &ctx, has_preds, relaxed_dyn);

        // If blended/smoothed sequence collides or degrades substantially, verify best rollout
        // and (if ESDF quantization grazed a voxel) up to 4 next-best feasible fallbacks.
        if !star_eval.feasible || star_eval.cost > best_eval.cost + 2.5 {
            let u_best_sg = savitzky_golay_smooth(
                &self.candidates[best_idx],
                self.last_cmd,
                v_lo,
                v_max,
                vy_max,
                w_max,
            );
            let best_sg_eval = self.eval_exact(&u_best_sg, &ctx, has_preds, relaxed_dyn);
            if best_sg_eval.feasible && best_sg_eval.cost <= best_eval.cost + 1.5 {
                u_star = u_best_sg;
                star_eval = best_sg_eval;
            } else {
                let mut verified = false;
                let mut tried = [usize::MAX; 5];
                tried[0] = best_idx;
                let mut n_tried = 1usize;
                for attempt in 0..5 {
                    let cand_idx = if attempt == 0 {
                        best_idx
                    } else {
                        let mut next_best = None;
                        let mut next_cost = INFEASIBLE_COST;
                        for k in 0..total_k {
                            if !self.feasible[k] || self.costs[k] >= next_cost {
                                continue;
                            }
                            if tried[..n_tried].contains(&k) {
                                continue;
                            }
                            next_cost = self.costs[k];
                            next_best = Some(k);
                        }
                        let Some(idx) = next_best else {
                            break;
                        };
                        tried[n_tried] = idx;
                        n_tried += 1;
                        idx
                    };
                    let exact = self.eval_exact(&self.candidates[cand_idx], &ctx, has_preds, relaxed_dyn);
                    if exact.feasible {
                        u_star = self.candidates[cand_idx];
                        star_eval = exact;
                        verified = true;
                        break;
                    }
                }
                if !verified {
                    self.u_seq = [[0.0; 3]; HORIZON_STEPS];
                    self.reset_shaper();
                    self.consecutive_blocked += 1;
                    return Mppi3dStepOutcome::Blocked("mppi_no_feasible_rollout");
                }
            }
        }

        // Lock detour side whenever winning rollout bends meaningfully around an obstacle.
        // Require a strong opposite bias before reversing an active hold so noisy tracker
        // predictions never flip-flop a committed shoulder dodge.
        let lock_thr = if self.pred_cache_len > 0 { 0.08 } else { 0.18 };
        if star_eval.lateral_bias.abs() > lock_thr {
            let cand_side = if star_eval.lateral_bias > 0.0 { 1 } else { -1 };
            let reversing_hold = self.detour_side != 0
                && self.detour_hold_ticks > 0
                && cand_side != self.detour_side;
            if !reversing_hold || star_eval.lateral_bias.abs() > 0.28 {
                self.detour_side = cand_side;
                self.detour_hold_ticks = if self.pred_cache_len > 0 { 50 } else { 30 };
            }
        }

        // 7. Dead-end / no-progress check so BlockageGate + RotateRecovery escalate cleanly.
        let has_active_preds = !grid.grid.predictions().is_empty();
        let s_gain = star_eval.end_s - start_s;
        let goal_gain = d_goal_xy - star_eval.end_goal_dist;
        let yaw_gain = start_yaw_err.abs() - star_eval.end_yaw_err.abs();
        let max_cmd_v = u_star
            .iter()
            .take(4)
            .map(|u| u[0].hypot(u[1]))
            .fold(0.0_f64, f64::max);
        let max_cmd_w = u_star
            .iter()
            .take(4)
            .map(|u| u[2].abs())
            .fold(0.0_f64, f64::max);

        let no_motion = max_cmd_v < 0.03 && max_cmd_w < 0.08;
        // Allow active lateral pull-over / turn-off / evasive / stair-retreat maneuvers.
        let evasive_yield = (has_active_preds
            && (star_eval.lateral_bias.abs() > 0.10 || max_cmd_v >= 0.08 || max_cmd_w >= 0.35))
            || (reverse_yielding && max_cmd_v >= 0.08);
        // Scale same-floor progress thresholds down smoothly outside `acc_rad` so neither the
        // near-goal rim `(acc_rad, 1.1*acc_rad]` nor multi-floor vertical columns mask real stalls.
        let (s_thr, goal_thr) = if d_goal_z <= h_tol {
            let rem_xy = (d_goal_xy - acc_rad).max(0.0);
            (0.06_f64.min(0.45 * rem_xy), 0.04_f64.min(0.35 * rem_xy))
        } else {
            (0.06, 0.04)
        };
        let no_progress = s_gain < s_thr
            && goal_gain < goal_thr
            && yaw_gain < 0.10
            && !star_eval.escaped_margin
            && !evasive_yield;
        // Once blocked on a static route, require a genuinely open corridor or meaningful bypass
        // rollout before resuming so dead-end corner wiggles cannot flicker Blocked <-> Command
        // and reset BlockageGate's escalation timer.
        let clear_opening = (!ref_blocked_ahead
            && (s_gain >= 0.25 || goal_gain >= 0.20 || yaw_gain >= 0.25))
            || s_gain >= 0.45
            || (d_goal_xy <= acc_rad + 0.35
                && d_goal_z <= h_tol
                && goal_gain >= 0.35 * (d_goal_xy - acc_rad).max(0.0));
        let blocked_hold = self.consecutive_blocked > 0
            && !has_active_preds
            && !reverse_yielding
            && !star_eval.escaped_margin
            && !clear_opening;
        if no_motion || no_progress || blocked_hold {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            return Mppi3dStepOutcome::Blocked("mppi_no_progress");
        }

        // 7b. High-water-mark progress watchdog: detects static concave U-traps / local minima
        // where the robot stops, rocks, or paces sideways along a dead-end wall without advancing
        // path arc-length or reducing goal distance for >= 2.0 s.
        let stall_timeout = if reverse_yielding && !in_stair_regime {
            if has_active_preds {
                STALL_TIMEOUT_DYNAMIC_S + 2.5
            } else {
                3.5
            }
        } else if has_active_preds {
            STALL_TIMEOUT_DYNAMIC_S
        } else if in_stair_regime {
            // Steep risers need brief foot-placement headroom without inflating static
            // blocked-stair retreats into a 7 s wait before escalating.
            STALL_TIMEOUT_STATIC_S + 0.25
        } else {
            STALL_TIMEOUT_STATIC_S
        };
        let mut stalled = false;
        match self.progress_anchor_t {
            None => {
                self.progress_anchor_yaw_err = start_yaw_err.abs();
                self.best_progress_s = start_s;
                self.best_goal_dist = d_goal_xy;
                self.progress_anchor_t = Some(now_s);
            }
            Some(anchor_t) => {
                let aligned_gain = self.progress_anchor_yaw_err - start_yaw_err.abs();
                let measured_lin = measured_vel.vx.hypot(measured_vel.vy);
                let measured_still = measured_lin < 0.08 && measured_vel.wz.abs() < 0.12;
                // Latch physical stalls while the corridor ahead is blocked so optimistic
                // bypass rollouts cannot flap Blocked <-> Command and reset BlockageGate.
                // When the reference path ahead is already clear on flat ground (e.g. a
                // verified A* detour through a tight doorway), keep the 2.0x ceiling.
                let hard_ceiling = if in_stair_regime {
                    stall_timeout * 1.5
                } else {
                    stall_timeout * 2.0
                };
                let phys_stalled = !has_active_preds
                    && ((ref_blocked_ahead
                        && ((now_s - anchor_t >= stall_timeout && measured_still)
                            || now_s - anchor_t >= stall_timeout * 1.5))
                        || now_s - anchor_t >= hard_ceiling);
                let advanced_s = (start_s - self.best_progress_s) >= 0.16;
                let closer_goal = (self.best_goal_dist - d_goal_xy) >= 0.16;
                let made_progress = advanced_s
                    || closer_goal
                    || (aligned_gain >= 0.25 && self.progress_anchor_yaw_err > 0.55)
                    || (reverse_yielding && has_active_preds && max_cmd_v >= 0.08);
                if made_progress {
                    self.best_progress_s = self.best_progress_s.max(start_s);
                    self.best_goal_dist = self.best_goal_dist.min(d_goal_xy);
                    self.progress_anchor_yaw_err = start_yaw_err.abs();
                    self.progress_anchor_t = Some(now_s);
                } else if (now_s - anchor_t >= stall_timeout && yaw_gain < 0.25 && s_gain < 0.25)
                    || phys_stalled
                {
                    stalled = true;
                }
            }
        }
        if stalled {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            return Mppi3dStepOutcome::Blocked("mppi_local_minima_stall");
        }

        // 8. Shift warm-start horizon forward for next tick.
        self.u_seq[..(HORIZON_STEPS - 1)].copy_from_slice(&u_star[1..HORIZON_STEPS]);
        self.u_seq[HORIZON_STEPS - 1] = u_star[HORIZON_STEPS - 1];

        // 9. Shape immediate control command cleanly for physical actuator limits & min_speed_mps.
        let mut raw_cmd = LtNavTwist {
            vx: u_star[0][0],
            vy: u_star[0][1],
            wz: u_star[0][2],
        };
        // Smooth terminal slowdown inside final 0.55 m so robot never overshoots the goal.
        if d_goal_xy < 0.55 {
            let cap = (0.35 + (d_goal_xy / 0.55) * (v_max - 0.35)).min(v_max);
            let lin = raw_cmd.vx.hypot(raw_cmd.vy);
            if lin > cap && lin > 1e-6 {
                let sc = cap / lin;
                raw_cmd.vx *= sc;
                raw_cmd.vy *= sc;
            }
        }
        let execution_frozen = self.aligning_heading
            && raw_cmd.vx.hypot(raw_cmd.vy) < 0.05
            && raw_cmd.wz.abs() >= 0.08;
        if execution_frozen {
            // Keep pure in-place heading alignment above real quadruped RL yaw deadband (~0.35 rad/s)
            // whenever the 0.25 rad turn sweep ahead is collision-free.
            let min_align_wz = 0.38_f64.min(w_max);
            if raw_cmd.wz.abs() < min_align_wz
                && grid.turn_clear(pos, yaw, yaw + 0.25_f64.copysign(raw_cmd.wz))
            {
                raw_cmd.wz = min_align_wz.copysign(raw_cmd.wz);
            }
        }
        let eff_w_acc = if has_active_preds {
            (2.2 * w_acc_max).max(4.5)
        } else {
            w_acc_max
        };
        let eff_acc = if has_active_preds {
            (1.6 * acc_max).max(2.0)
        } else {
            acc_max
        };
        let cmd = self.shape_command(
            raw_cmd,
            dt_ctrl,
            v_lo,
            v_max,
            vy_max,
            w_max,
            v_min,
            eff_acc,
            eff_w_acc,
            execution_frozen,
        );
        if !has_active_preds
            && !reverse_yielding
            && cmd.vx.hypot(cmd.vy) < 1e-3
            && cmd.wz.abs() < 0.03
            && raw_cmd.vx.hypot(raw_cmd.vy) < v_min
            && raw_cmd.wz.abs() < 0.06
        {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            return Mppi3dStepOutcome::Blocked("mppi_no_progress");
        }

        let local_path = self.trace_local_path(&u_star, pos, yaw, start_s);
        // Report effective execution heading error against the verified local rollout direction
        // (when arcing cleanly, local heading matches body yaw; when turning in place, preserve
        // start_yaw_err so BlockageGate and safety checks see real alignment intent).
        // Check pre-shaper `raw_cmd.vx` so post-stop shaper ramp-up does not falsely latch `start_yaw_err`.
        let exec_yaw_err = if reverse_yielding {
            0.0
        } else if execution_frozen || raw_cmd.vx < 0.08 {
            start_yaw_err
        } else {
            
            if local_path.len() >= 3 {
                let lp = local_path[2];
                let dx = lp[0] - pos[0];
                let dy = lp[1] - pos[1];
                if dx.hypot(dy) > 0.08 {
                    normalize_angle(dy.atan2(dx) - yaw)
                } else {
                    0.0
                }
            } else {
                0.0
            }
        };
        self.last_yaw_error_rad = exec_yaw_err;
        self.consecutive_blocked = 0;

        Mppi3dStepOutcome::Command {
            twist: cmd,
            progress,
            execution_frozen,
            yaw_error_rad: exec_yaw_err,
            min_clearance_m: star_eval.min_clearance_m,
            local_path,
            margin_escaping: star_eval.escaped_margin,
        }
    }

}
