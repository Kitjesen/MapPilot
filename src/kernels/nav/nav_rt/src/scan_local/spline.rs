use super::*;

#[allow(clippy::too_many_arguments)]
pub(super) fn plan_scan_spline_core(
    opt_ws: &mut OptWorkspace,
    astar: &mut DynAStar,
    clearance_m: f64,
    _replan_failures: u64,
    preferred_side: i8,
    handoff: ScanHandoffState,
    pos: [f64; 3],
    yaw: f64,
    measured_body_vel: LtNavTwist,
    reference_path: &[[f64; 3]],
    goal_xyz: [f64; 3],
    goal_yaw: Option<f64>,
    align_terminal_yaw: bool,
    acceptance_radius_m: f64,
    height_tolerance_m: f64,
    max_vel: f64,
    max_acc: f64,
    submit_s: f64,
    grid: &ScanGridView<'_>,
    rolling_target: bool,
    check_predictions: bool,
) -> Result<Option<PlannedSpline>, &'static str> {
    let plan_started = Instant::now();
    let max_vel = max_vel.clamp(0.15, 2.5);
    let max_acc = max_acc.clamp(0.25, 4.0);

    let (target_pt, target_dir, is_final, truncated_at_obstacle, ref_total_len) = if rolling_target {
        let mut total_len = 0.0;
        for w in reference_path.windows(2) {
            total_len += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        }
        let dir = if reference_path.len() >= 2 {
            unit_xy_dir(
                reference_path[reference_path.len() - 2],
                *reference_path.last().unwrap_or(&goal_xyz),
            )
        } else {
            unit_xy_dir(pos, goal_xyz)
        };
        (goal_xyz, dir, false, false, total_len)
    } else {
        select_local_target(pos, reference_path, goal_xyz, grid)
    };
    if truncated_at_obstacle
        && !grid.pose_clear(target_pt, target_dir[1].atan2(target_dir[0]))
        && !grid.pose_clear(target_pt, yaw)
    {
        return Err("local_target_blocked");
    }
    let dist_xy = (target_pt[0] - pos[0]).hypot(target_pt[1] - pos[1]);
    if !dist_xy.is_finite() || dist_xy < 0.30 {
        if is_final {
            return Ok(None);
        }
        return Err("local_target_blocked");
    }

    let dist_to_goal_xy = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
    let brake_dist = (max_vel * max_vel) / (2.0 * max_acc);
    let target_vel = if is_final || truncated_at_obstacle || dist_to_goal_xy < brake_dist {
        [0.0; 3]
    } else {
        let cruise = (0.5 * max_vel).min(0.6);
        [cruise * target_dir[0], cruise * target_dir[1], 0.0]
    };

    let sq3 = |v: [f64; 3]| v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    let sanitize_vel =
        |p: [f64; 3], v: [f64; 3], a: [f64; 3], pres: bool| -> ([f64; 3], [f64; 3], bool, bool) {
            let chord_dir = unit_xy_dir(p, target_pt);
            let v_par = v[0] * chord_dir[0] + v[1] * chord_dir[1];
            let v_perp = (v[0] * chord_dir[1] - v[1] * chord_dir[0]).abs();
            let v_xy = v[0].hypot(v[1]);
            // Misaligned or oversized lateral handoff velocity whips short cubic B-splines sideways.
            let misaligned = v_xy > 1e-3
                && (v_par < 0.0
                    || v_perp > 0.25
                    || (dist_xy < 1.2 && (v_perp > 0.12 || v_xy > 0.45 * dist_xy)));
            if misaligned {
                ([0.0; 3], [0.0; 3], false, true)
            } else {
                (v, a, pres, false)
            }
        };
    // Preserve C2 moving spline handoffs around tight corners first (matches C++ Backend);
    // only sanitize/zero velocity on non-spline starts or if the continuous handoff fails.
    let (h_pt, h_vel, h_acc, h_pres, h_stripped) = if handoff.from_spline {
        (
            handoff.start_pt,
            handoff.start_vel,
            handoff.start_acc,
            handoff.preserve,
            false,
        )
    } else {
        let (v, a, p, s) = sanitize_vel(
            handoff.start_pt,
            handoff.start_vel,
            handoff.start_acc,
            handoff.preserve,
        );
        (if s { pos } else { handoff.start_pt }, v, a, p, s)
    };
    let calc_preserve = |hp: bool, sv: [f64; 3], sa: [f64; 3], tv: [f64; 3]| -> bool {
        hp || dist_xy <= CTRL_PT_DIST_M
            || sq3(sv).sqrt() > max_vel
            || (sq3(sv) == 0.0 && sq3(sa) == 0.0 && sq3(tv) == 0.0)
    };
    let preserve_boundary = calc_preserve(h_pres, h_vel, h_acc, target_vel);

    let mut from_spline_used = handoff.from_spline && !h_stripped;
    let mut chosen_side: i8 = preferred_side;
    let mut solved = solve_and_retime(
        opt_ws,
        h_pt,
        h_vel,
        h_acc,
        target_pt,
        target_vel,
        preserve_boundary,
        false,
        0.5,
        0,
        clearance_m,
        max_vel,
        max_acc,
        yaw,
        reference_path,
        grid,
        astar,
    );

    if matches!(solved, Err("retime_dynamic"))
        && sq3(target_vel) > 0.0
        && plan_started.elapsed().as_millis() < RETRY_BUDGET_MS
    {
        let p_zero = calc_preserve(h_pres, h_vel, h_acc, [0.0; 3]);
        solved = solve_and_retime(
            opt_ws,
            h_pt,
            h_vel,
            h_acc,
            target_pt,
            [0.0; 3],
            p_zero,
            false,
            0.5,
            0,
            clearance_m,
            max_vel,
            max_acc,
            yaw,
            reference_path,
            grid,
            astar,
        );
    }

    let meas = if solved.is_err() {
        let (mp, raw_mv, raw_ma, raw_pres) =
            ScanLocalPlanner::measured_handoff_state(pos, yaw, measured_body_vel, max_vel);
        let (mv, ma, mp_pres, _) = sanitize_vel(mp, raw_mv, raw_ma, raw_pres);
        Some((mp, mv, ma, mp_pres))
    } else {
        None
    };

    if solved.is_err()
        && (from_spline_used || sq3(h_vel) > 0.0)
        && plan_started.elapsed().as_millis() < RETRY_BUDGET_MS
    {
        if let Some((mp, mv, ma, mp_pres)) = meas {
            let p_meas = calc_preserve(mp_pres, mv, ma, [0.0; 3]);
            solved = solve_and_retime(
                opt_ws,
                mp,
                mv,
                ma,
                target_pt,
                [0.0; 3],
                p_meas,
                false,
                0.5,
                0,
                clearance_m,
                max_vel,
                max_acc,
                yaw,
                reference_path,
                grid,
                astar,
            );
            if solved.is_ok() {
                from_spline_used = false;
            }
        }
    }

    if matches!(solved, Err(r) if r != "reference_deadend_retreat")
        && dist_xy >= 0.85
        && plan_started.elapsed().as_millis() < RETRY_BUDGET_MS
    {
        if let Some((mp, mv, _, mp_pres)) = meas {
            let p_pert = calc_preserve(mp_pres, mv, [0.0; 3], [0.0; 3]);
            // Commit to the prior detour side or the side already aligned with current yaw
            // instead of blindly flipping left/right across retries.
            let primary_side: i8 = if preferred_side != 0 {
                preferred_side
            } else {
                let chord_yaw = (target_pt[1] - mp[1]).atan2(target_pt[0] - mp[0]);
                if normalize_angle(yaw - chord_yaw) >= 0.0 {
                    1
                } else {
                    -1
                }
            };
            for side in [primary_side, -primary_side] {
                if plan_started.elapsed().as_millis() >= RETRY_BUDGET_MS {
                    break;
                }
                let rand_h = if side > 0 { 1.0 } else { 0.0 };
                let cand = solve_and_retime(
                    opt_ws,
                    mp,
                    mv,
                    [0.0; 3],
                    target_pt,
                    [0.0; 3],
                    p_pert,
                    true,
                    rand_h,
                    1,
                    clearance_m,
                    max_vel,
                    max_acc,
                    yaw,
                    reference_path,
                    grid,
                    astar,
                );
                if cand.is_ok() {
                    solved = cand;
                    from_spline_used = false;
                    chosen_side = side;
                    break;
                }
            }
        }
    }

    let (pos_controls, pos_cols, interval_s, pos_knots, local_path) = solved?;
    let vel_cols = pos_cols - 1;
    let mut vel_controls = vec![0.0_f64; 3 * vel_cols];
    derivative_control_points(
        &pos_controls,
        3,
        pos_cols,
        DEGREE,
        &pos_knots,
        &mut vel_controls,
    );
    let vel_knots = pos_knots[1..(pos_knots.len() - 1)].to_vec();
    let duration_s = pos_knots[pos_cols] - pos_knots[DEGREE];
    if !duration_s.is_finite() || duration_s <= 1e-4 {
        return Err("degenerate_spline");
    }
    if check_predictions {
        let pos_traj = ScanBspline3d {
            controls: &pos_controls,
            cols: pos_cols,
            degree: DEGREE,
            last_knot: pos_cols + DEGREE,
            knots: &pos_knots,
            uniform_knots: true,
            uniform_step: interval_s,
        };
        let vel_traj = ScanBspline3d {
            controls: &vel_controls,
            cols: vel_cols,
            degree: DEGREE - 1,
            last_knot: vel_cols + DEGREE - 1,
            knots: &vel_knots,
            uniform_knots: true,
            uniform_step: interval_s,
        };
        if grid.bspline_prediction_intersects(pos_traj, vel_traj, 0.0, duration_s, 0.04) {
            return Err("prediction_blocked");
        }
    }
    let goal_yaw_f = goal_yaw.filter(|y| y.is_finite());

    // Capture active twin-cylinder departure envelope when starting inside static inflation
    // margin (matches C++ Backend::adoptManagerTrajectory).
    let start_pos = evaluate_de_boor_3d(
        &pos_controls,
        pos_cols,
        DEGREE,
        pos_cols + DEGREE,
        &pos_knots,
        true,
        interval_s,
        pos_knots[DEGREE],
    );
    let v0 = evaluate_de_boor_3d(
        &vel_controls,
        vel_cols,
        DEGREE - 1,
        vel_cols + DEGREE - 1,
        &vel_knots,
        true,
        interval_s,
        vel_knots[DEGREE - 1],
    );
    let start_yaw = if v0[0].hypot(v0[1]) > 0.03 {
        v0[1].atan2(v0[0])
    } else {
        yaw
    };
    let departure_window = if grid.cylinder_occupancy(start_pos, start_yaw) > 0 {
        grid.begin_clearance_departure(start_pos, start_yaw, 0.0, false, None)
            .map(|dep| ActiveDepartureWindow {
                origin: dep.origin,
                min_clearance_m: dep.min_clearance_m,
                max_distance_m: dep.max_distance_m,
            })
    } else {
        None
    };

    Ok(Some(PlannedSpline {
        pos_controls,
        pos_cols,
        pos_knots,
        vel_controls,
        vel_cols,
        vel_knots,
        interval_s,
        duration_s,
        local_path,
        local_target: target_pt,
        is_final_segment: is_final,
        rolling_target,
        goal_yaw: goal_yaw_f,
        align_terminal_yaw: align_terminal_yaw && goal_yaw_f.is_some(),
        acceptance_radius_m: acceptance_radius_m.max(0.05),
        height_tolerance_m: height_tolerance_m.max(0.2),
        total_length_m: ref_total_len.max(dist_xy),
        from_spline: from_spline_used,
        submit_s,
        detour_side: chosen_side,
        departure_window,
    }))
}

#[allow(clippy::too_many_arguments)]
pub(super) fn solve_and_retime(
    opt_ws: &mut OptWorkspace,
    start_pt: [f64; 3],
    start_vel: [f64; 3],
    start_acc: [f64; 3],
    target_pt: [f64; 3],
    target_vel: [f64; 3],
    preserve_boundary: bool,
    random_poly: bool,
    rand_h: f64,
    continuous_failures: i32,
    clearance_m: f64,
    max_vel: f64,
    max_acc: f64,
    yaw: f64,
    reference_path: &[[f64; 3]],
    grid: &ScanGridView<'_>,
    astar: &mut DynAStar,
) -> Result<(Vec<f64>, usize, f64, Vec<f64>, Vec<[f64; 3]>), &'static str> {
    let poly_in = LtScanReboundPolySeedInput {
        start_pt,
        start_vel,
        start_acc,
        target_pt,
        target_vel,
        max_vel,
        max_acc,
        max_jerk: MAX_JERK_MPS3,
        ctrl_pt_dist: CTRL_PT_DIST_M,
        initial_ts: (CTRL_PT_DIST_M / max_vel * 1.2).clamp(0.15, 1.0),
        rand_h,
        rand_v: 0.5,
        continuous_failures_count: continuous_failures,
        preserve_boundary: u8::from(preserve_boundary),
        random_poly_traj: u8::from(random_poly),
    };
    let (mut seed_pts, mut derivs, mut ts) = rebound_poly_seed(&poly_in);
    if preserve_boundary {
        derivs[0] = start_vel;
        derivs[1] = target_vel;
        derivs[2] = start_acc;
        derivs[3] = [0.0; 3];
    }

    // Preserve curved global routes via SCAN reference-bend seeding.
    if reference_path.len() >= 2 {
        let ref_out = apply_reference_seed(
            &seed_pts,
            ts,
            Some(reference_path),
            true,
            reference_path,
            start_pt,
            start_vel,
            target_pt,
            CTRL_PT_DIST_M,
            Some(grid),
            random_poly,
            0.0,
        );
        if ref_out.applied && ref_out.points.len() >= 4 {
            seed_pts = ref_out.points;
            ts = ref_out.interval;
        }
    }

    if seed_pts.len() <= DEGREE {
        return Err("seed_too_short");
    }

    let cols = seed_pts.len() + 2;
    let mut controls = vec![0.0_f64; 3 * cols];
    if !parameterize_to_bspline_3d(ts, &seed_pts, &derivs, &mut controls) {
        return Err("parameterize_failed");
    }
    if preserve_boundary {
        set_spline_boundary_3d(&mut controls, cols, ts, start_pt, target_pt, &derivs);
    }

    init_control_points(
        &controls,
        &controls,
        cols,
        DEGREE,
        true,
        &[],
        &[],
        grid,
        AStarBackend::Direct(astar),
        opt_ws,
    );
    let pair_offsets = opt_ws.init_pair_offsets().to_vec();
    let base_dirs = opt_ws.init_base_dirs().to_vec();

    let solve_out = solve_rebound(
        &mut controls,
        cols,
        DEGREE,
        ts,
        clearance_m,
        max_vel,
        max_acc,
        1.0,
        1.0,
        0.1,
        HEADING_PREVIEW_S,
        &pair_offsets,
        &base_dirs,
        grid,
        AStarBackend::Direct(astar),
        opt_ws,
    );
    if solve_out.reason_code != LT_SCAN_OPT_REASON_ACCEPTED {
        return Err(cstr_label(opt_reason_cstr(solve_out.reason_code)));
    }

    let knots_pre = build_uniform_cubic_knots(cols, ts);
    let retime_in = LtScanRetimeInput {
        start_pt,
        target_pt,
        start_end_derivs: [
            derivs[0][0],
            derivs[0][1],
            derivs[0][2],
            derivs[1][0],
            derivs[1][1],
            derivs[1][2],
            derivs[2][0],
            derivs[2][1],
            derivs[2][2],
            derivs[3][0],
            derivs[3][1],
            derivs[3][2],
        ],
        max_vel,
        max_acc,
        vel_tolerance: 1.0,
        acc_tolerance: 1.0,
        feasibility_tolerance: 0.5,
        max_body_vx: max_vel,
        max_body_vy: max_vel,
        body_yaw: yaw,
        has_body_yaw: 0,
        preserve_boundary: u8::from(preserve_boundary),
        opt_order: DEGREE as i32,
        opt_max_vel: max_vel,
        opt_max_acc: max_acc,
        opt_lambda1: 1.0,
        opt_lambda3: 0.1,
        opt_lambda4: 1.0,
        opt_heading_preview_time_s: HEADING_PREVIEW_S,
    };
    let (final_controls, retime_out) = retime_trajectory(
        &retime_in,
        &controls,
        cols,
        &knots_pre,
        ts,
        Some(grid),
        opt_ws,
    );
    if retime_out.success == 0
        || retime_out.out_cols <= DEGREE
        || !retime_out.out_interval.is_finite()
        || retime_out.out_interval <= 0.0
    {
        let reason = match retime_out.stage_code {
            LT_SCAN_RETIME_STAGE_RETIMED_COLLISION => "retime_collision",
            LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY => "retime_dynamic",
            _ => "retime_failed",
        };
        return Err(reason);
    }

    let final_cols = retime_out.out_cols;
    let final_ts = retime_out.out_interval;
    let final_knots = build_uniform_cubic_knots(final_cols, final_ts);
    let last_knot = final_cols + DEGREE;

    if reference_path.len() >= 2
        && check_deadend_retreat(
            &final_controls,
            final_cols,
            DEGREE,
            last_knot,
            &final_knots,
            true,
            final_ts,
            start_pt,
            target_pt,
            reference_path,
        )
    {
        return Err("reference_deadend_retreat");
    }

    let local_path = sample_spline_path(&final_controls, final_cols, &final_knots, final_ts);
    if is_spline_flyaway(&local_path, start_pt, target_pt, reference_path) {
        return Err("local_spline_flyaway");
    }

    Ok((final_controls, final_cols, final_ts, final_knots, local_path))
}

pub(super) fn point_to_segment_xy(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let abx = b[0] - a[0];
    let aby = b[1] - a[1];
    let len_sq = abx * abx + aby * aby;
    let t = if len_sq > 1e-12 {
        (((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len_sq).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - (a[0] + t * abx)).hypot(p[1] - (a[1] + t * aby))
}

pub(super) fn project_arc_xy(p: [f64; 3], path: &[[f64; 3]]) -> Option<(f64, f64)> {
    if path.len() < 2 {
        return None;
    }
    let mut best_d = f64::INFINITY;
    let mut best_s = 0.0;
    let mut cum_s = 0.0;
    for w in path.windows(2) {
        let abx = w[1][0] - w[0][0];
        let aby = w[1][1] - w[0][1];
        let seg_len = abx.hypot(aby);
        let t = if seg_len > 1e-9 {
            (((p[0] - w[0][0]) * abx + (p[1] - w[0][1]) * aby) / (seg_len * seg_len))
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        let d = (p[0] - (w[0][0] + t * abx)).hypot(p[1] - (w[0][1] + t * aby));
        if d < best_d {
            best_d = d;
            best_s = cum_s + t * seg_len;
        }
        cum_s += seg_len;
    }
    Some((best_s, best_d))
}

// Reject splines that whip sideways, loop, or blow up in Z relative to the local corridor.
pub(super) fn is_spline_flyaway(
    samples: &[[f64; 3]],
    start_pt: [f64; 3],
    target_pt: [f64; 3],
    reference_path: &[[f64; 3]],
) -> bool {
    if samples.len() < 2 {
        return true;
    }
    let dist_xy = (target_pt[0] - start_pt[0]).hypot(target_pt[1] - start_pt[1]);
    let ref_arc_xy = match (
        project_arc_xy(start_pt, reference_path),
        project_arc_xy(target_pt, reference_path),
    ) {
        (Some((s0, d0)), Some((s1, d1))) if d0 <= 0.8 && d1 <= 0.8 => (s1 - s0).abs(),
        _ => dist_xy,
    };
    let span_xy = dist_xy.max(ref_arc_xy);
    let lat_limit = (0.50 * span_xy + 0.25).clamp(0.45, 1.25);

    let mut z_min = start_pt[2].min(target_pt[2]);
    let mut z_max = start_pt[2].max(target_pt[2]);
    for p in reference_path {
        if p[2].is_finite() {
            z_min = z_min.min(p[2]);
            z_max = z_max.max(p[2]);
        }
    }
    let z_lo = z_min - 0.50;
    let z_hi = z_max + 0.50;

    let mut arc_xy = 0.0;
    for (idx, &p) in samples.iter().enumerate() {
        if !(p[0].is_finite() && p[1].is_finite() && p[2].is_finite()) {
            return true;
        }
        if p[2] < z_lo || p[2] > z_hi {
            return true;
        }
        let d_chord = point_to_segment_xy(p, start_pt, target_pt);
        let d_ref = if reference_path.len() >= 2 {
            reference_path
                .windows(2)
                .map(|w| point_to_segment_xy(p, w[0], w[1]))
                .fold(d_chord, f64::min)
        } else {
            d_chord
        };
        if d_ref > lat_limit {
            return true;
        }
        if idx > 0 {
            arc_xy += (p[0] - samples[idx - 1][0]).hypot(p[1] - samples[idx - 1][1]);
        }
    }

    let arc_limit = (2.1 * span_xy.max(0.30) + 0.75).max(1.8);
    if span_xy < 1.5 && arc_xy > arc_limit {
        return true;
    }
    let ref_bound = if reference_path.len() >= 2 {
        arc_limit.max(PLANNING_HORIZON_M * 1.8)
    } else {
        arc_limit
    };
    arc_xy > ref_bound
}

pub(super) fn build_uniform_cubic_knots(cols: usize, interval: f64) -> Vec<f64> {
    let n = cols + DEGREE + 1;
    let mut knots = Vec::with_capacity(n);
    for i in 0..n {
        knots.push(((i as isize) - (DEGREE as isize)) as f64 * interval);
    }
    knots
}

pub(super) fn sample_spline_path(
    controls: &[f64],
    cols: usize,
    knots: &[f64],
    interval: f64,
) -> Vec<[f64; 3]> {
    let last_knot = cols + DEGREE;
    let t0 = knots[DEGREE];
    let t1 = knots[cols];
    let duration = (t1 - t0).max(0.0);
    let steps = ((duration / 0.12).ceil() as usize).clamp(4, 128);
    let mut pts = Vec::with_capacity(steps + 1);
    for i in 0..=steps {
        let u = t0 + duration * (i as f64 / steps as f64);
        pts.push(evaluate_de_boor_3d(
            controls,
            cols,
            DEGREE,
            last_knot,
            knots,
            true,
            interval,
            u,
        ));
    }
    pts
}

pub(super) fn unit_xy_dir(a: [f64; 3], b: [f64; 3]) -> [f64; 2] {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len = dx.hypot(dy);
    if len > 1e-9 {
        [dx / len, dy / len]
    } else {
        [1.0, 0.0]
    }
}

pub(super) fn sample_polyline_at(
    path: &[[f64; 3]],
    start_seg: usize,
    start_pt: [f64; 3],
    dist_m: f64,
) -> ([f64; 3], [f64; 2], bool) {
    let mut prev = start_pt;
    let mut rem = dist_m.max(0.0);
    let mut last_dir = if start_seg + 1 < path.len() {
        unit_xy_dir(path[start_seg], path[start_seg + 1])
    } else {
        [1.0, 0.0]
    };
    for idx in (start_seg + 1)..path.len() {
        let p = path[idx];
        let seg = (p[0] - prev[0]).hypot(p[1] - prev[1]);
        if seg > 1e-9 {
            last_dir = [(p[0] - prev[0]) / seg, (p[1] - prev[1]) / seg];
        }
        if seg > 1e-9 && rem <= seg + 1e-9 {
            if idx + 1 >= path.len() && rem >= seg - 1e-6 {
                return (p, last_dir, true);
            }
            let frac = (rem / seg).clamp(0.0, 1.0);
            return (
                [
                    prev[0] + frac * (p[0] - prev[0]),
                    prev[1] + frac * (p[1] - prev[1]),
                    prev[2] + frac * (p[2] - prev[2]),
                ],
                last_dir,
                false,
            );
        }
        rem -= seg;
        prev = p;
    }
    (*path.last().unwrap_or(&start_pt), last_dir, true)
}

pub(super) fn select_local_target(
    pos: [f64; 3],
    reference_path: &[[f64; 3]],
    goal_xyz: [f64; 3],
    grid: &ScanGridView<'_>,
) -> ([f64; 3], [f64; 2], bool, bool, f64) {
    if reference_path.len() < 2 {
        let d = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
        let dir = unit_xy_dir(pos, goal_xyz);
        if d <= PLANNING_HORIZON_M {
            return (goal_xyz, dir, true, false, d);
        }
        let frac = PLANNING_HORIZON_M / d;
        return (
            [
                pos[0] + frac * (goal_xyz[0] - pos[0]),
                pos[1] + frac * (goal_xyz[1] - pos[1]),
                pos[2] + frac * (goal_xyz[2] - pos[2]),
            ],
            dir,
            false,
            false,
            d,
        );
    }

    let mut total_len = 0.0;
    for w in reference_path.windows(2) {
        total_len += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
    }

    // Project onto the closest 3D segment (heavy Z weighting separates overlapping floors)
    // while keeping XY arc-length lookahead on the chosen deck.
    let mut best_seg = 0usize;
    let mut proj = reference_path[0];
    let z0 = 4.0 * (proj[2] - pos[2]);
    let mut best_d_sq = (proj[0] - pos[0]).powi(2) + (proj[1] - pos[1]).powi(2) + z0 * z0;
    for (i, w) in reference_path.windows(2).enumerate() {
        let abx = w[1][0] - w[0][0];
        let aby = w[1][1] - w[0][1];
        let len_sq = abx * abx + aby * aby;
        let t = if len_sq > 1e-12 {
            (((pos[0] - w[0][0]) * abx + (pos[1] - w[0][1]) * aby) / len_sq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let cand = [
            w[0][0] + t * abx,
            w[0][1] + t * aby,
            w[0][2] + t * (w[1][2] - w[0][2]),
        ];
        let dz = 4.0 * (cand[2] - pos[2]);
        let d_sq = (cand[0] - pos[0]).powi(2) + (cand[1] - pos[1]).powi(2) + dz * dz;
        if d_sq < best_d_sq {
            best_d_sq = d_sq;
            best_seg = i;
            proj = cand;
        }
    }

    let mut remaining_len = (reference_path[best_seg + 1][0] - proj[0])
        .hypot(reference_path[best_seg + 1][1] - proj[1]);
    for w in reference_path[best_seg + 1..].windows(2) {
        remaining_len += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
    }

    let snap_horizon = PLANNING_HORIZON_M + HORIZON_GOAL_SNAP_M;
    let mut target_s = if remaining_len <= snap_horizon {
        remaining_len
    } else {
        PLANNING_HORIZON_M
    };
    let (mut target, mut target_dir, mut is_final) =
        sample_polyline_at(reference_path, best_seg, proj, target_s);
    let euclid_cap = if is_final {
        snap_horizon
    } else {
        PLANNING_HORIZON_M
    };
    while (target[0] - pos[0]).hypot(target[1] - pos[1]) > euclid_cap && target_s > 0.40 {
        target_s = (target_s - 0.25).max(0.40);
        let sampled = sample_polyline_at(reference_path, best_seg, proj, target_s);
        target = sampled.0;
        target_dir = sampled.1;
        is_final = false;
        if (target[0] - pos[0]).hypot(target[1] - pos[1]) <= PLANNING_HORIZON_M || target_s <= 0.40
        {
            break;
        }
    }

    // Search forward past narrow pinch points and backward along the polyline if
    // the horizon point sits inside an inflated obstacle (matches C++ Backend::selectLocalTarget).
    let mut truncated = false;
    if !grid.pose_clear(target, target_dir[1].atan2(target_dir[0])) {
        truncated = true;
        let max_fwd_s = remaining_len.min(target_s + 1.0);
        let mut delta = 0.25;
        while target_s + delta <= max_fwd_s + 1e-6 || target_s - delta >= 0.40 - 1e-6 {
            let fwd_s = target_s + delta;
            if fwd_s <= max_fwd_s + 1e-6 {
                let (cand, cand_dir, cand_final) =
                    sample_polyline_at(reference_path, best_seg, proj, fwd_s.min(remaining_len));
                if (cand[0] - pos[0]).hypot(cand[1] - pos[1]) <= PLANNING_HORIZON_M + 1.0
                    && grid.pose_clear(cand, cand_dir[1].atan2(cand_dir[0]))
                {
                    target = cand;
                    target_dir = cand_dir;
                    is_final = cand_final;
                    break;
                }
            }
            let back_s = target_s - delta;
            if back_s >= 0.40 - 1e-6 {
                let (cand, cand_dir, _) =
                    sample_polyline_at(reference_path, best_seg, proj, back_s.max(0.40));
                if grid.pose_clear(cand, cand_dir[1].atan2(cand_dir[0])) {
                    target = cand;
                    target_dir = cand_dir;
                    is_final = false;
                    break;
                }
            }
            delta += 0.25;
        }
    }
    (target, target_dir, is_final, truncated, total_len)
}

pub(super) fn cstr_label(bytes: &'static [u8]) -> &'static str {
    let len = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    std::str::from_utf8(&bytes[..len]).unwrap_or("unknown")
}

