use lingtu_nav_geom::bspline::{self, LtScanDynamicViolation};
use crate::bspline_opt::{
    self, LtScanOptSolveOutput, OptWorkspace, LT_SCAN_OPT_REASON_COLLISION_AFTER_REFINE,
};
use lingtu_nav_geom::scan_grid::ScanGridView;

use super::{
    build_uniform_cubic_knots, norm3, speed_ratio_3d, sq_norm3, LtScanRetimeInput,
    LtScanRetimeOutput, LT_SCAN_RETIME_REASON_ACC_LIMIT_EXCEEDED,
    LT_SCAN_RETIME_REASON_DYNAMIC_LIMITS_AFTER_RETIMING, LT_SCAN_RETIME_REASON_NONE,
    LT_SCAN_RETIME_REASON_SPEED_LIMIT_EXCEEDED, LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY,
    LT_SCAN_RETIME_STAGE_REFINE_OPT, LT_SCAN_RETIME_STAGE_RETIMED_COLLISION,
};

// ============================================================================
// Retiming & Reparameterization (`retiming.cpp`)
// ============================================================================

/// Exact port of `SCANPlannerManager::reparamBspline`.
pub fn reparam_bspline_3d(
    controls: &[f64],
    cols: usize,
    degree: usize,
    knots_in: &[f64],
    start_end_deriv: &[[f64; 3]; 4],
    ratio: f64,
) -> Option<(Vec<f64>, usize, f64)> {
    if cols < 4 || knots_in.len() != cols + degree + 1 {
        return None;
    }
    let seg_num = cols - 3;
    let mut knots = knots_in.to_vec();
    bspline::lengthen_time(&mut knots, ratio);

    let last_knot = cols + degree;
    let (uniform_knots, uniform_step) = bspline::is_uniform_knots(&knots, degree, last_knot);
    let t0 = knots[degree];
    let duration = knots[last_knot - degree] - t0;
    let dt = duration / (seg_num as f64);
    if !duration.is_finite() || !dt.is_finite() || dt <= 0.0 {
        return None;
    }

    let mut point_set = Vec::with_capacity(seg_num + 2);
    let mut time = 0.0_f64;
    let max_samples = seg_num + 64;
    while time <= duration + 1e-4 && point_set.len() < max_samples {
        point_set.push(bspline::evaluate_de_boor_3d(
            controls,
            cols,
            degree,
            last_knot,
            &knots,
            uniform_knots,
            uniform_step,
            time + t0,
        ));
        time += dt;
    }

    let out_cols = point_set.len() + 2;
    let mut ctrl_out = vec![0.0_f64; 3 * out_cols];
    if !bspline::parameterize_to_bspline_3d(dt, &point_set, start_end_deriv, &mut ctrl_out) {
        return None;
    }
    Some((ctrl_out, out_cols, dt))
}

#[allow(clippy::too_many_arguments)]
fn refine_traj_algo(
    controls: &[f64],
    cols: usize,
    knots: &[f64],
    derivs: &[[f64; 3]; 4],
    ratio: f64,
    input: &LtScanRetimeInput,
    grid: Option<&ScanGridView<'_>>,
    ws: &mut OptWorkspace,
) -> Option<(Vec<f64>, usize, f64, LtScanOptSolveOutput)> {
    let (mut ctrl_pts, new_cols, dt) = reparam_bspline_3d(controls, cols, 3, knots, derivs, ratio)?;
    let new_knots = build_uniform_cubic_knots(new_cols, dt);
    let t0 = new_knots[3];
    let duration = new_knots[new_cols] - t0;
    let segs = new_cols.saturating_sub(3);
    if segs == 0 || !duration.is_finite() || duration <= 0.0 {
        return None;
    }
    let t_step = duration / (segs as f64);
    let mut ref_pts = Vec::with_capacity((segs + 2) * 3);
    let mut t = 0.0_f64;
    let max_samples = segs + 64;
    let mut n = 0usize;
    while t < duration + 1e-4 && n < max_samples {
        let p = bspline::evaluate_de_boor_3d(
            &ctrl_pts,
            new_cols,
            3,
            new_cols + 3,
            &new_knots,
            true,
            dt,
            t + t0,
        );
        ref_pts.extend_from_slice(&p);
        t += t_step;
        n += 1;
    }

    let opt_out = bspline_opt::solve_refine(
        &mut ctrl_pts,
        new_cols,
        input.opt_order.max(0) as usize,
        dt,
        input.opt_max_vel,
        input.opt_max_acc,
        input.opt_lambda1,
        input.opt_lambda3,
        input.opt_lambda4,
        input.opt_heading_preview_time_s,
        &ref_pts,
        grid,
        false,
        ws,
    );
    Some((ctrl_pts, new_cols, dt, opt_out))
}

/// Exact port of `SCANPlannerManager::retime` including the 16-pass exact-boundary
/// retiming loop, vertical derivative gate, constrained refinement, and final
/// dynamic/collision verification.
pub fn retime_trajectory(
    input: &LtScanRetimeInput,
    controls_in: &[f64],
    cols_in: usize,
    knots_in: &[f64],
    interval_in: f64,
    grid: Option<&ScanGridView<'_>>,
    ws: &mut OptWorkspace,
) -> (Vec<f64>, LtScanRetimeOutput) {
    let mut pos_controls = controls_in.to_vec();
    let mut pos_cols = cols_in;
    let mut pos_knots = knots_in.to_vec();
    let mut ts = interval_in;
    let mut out = LtScanRetimeOutput {
        out_cols: pos_cols,
        out_interval: ts,
        ..LtScanRetimeOutput::default()
    };

    if pos_cols < 4 || pos_controls.len() != 3 * pos_cols || pos_knots.len() != pos_cols + 4 {
        return (pos_controls, out);
    }

    let derivs = [
        [
            input.start_end_derivs[0],
            input.start_end_derivs[1],
            input.start_end_derivs[2],
        ],
        [
            input.start_end_derivs[3],
            input.start_end_derivs[4],
            input.start_end_derivs[5],
        ],
        [
            input.start_end_derivs[6],
            input.start_end_derivs[7],
            input.start_end_derivs[8],
        ],
        [
            input.start_end_derivs[9],
            input.start_end_derivs[10],
            input.start_end_derivs[11],
        ],
    ];
    let body_yaw = if input.has_body_yaw != 0 {
        Some(input.body_yaw)
    } else {
        None
    };

    let dyn_ratio = |ctrl: &[f64], cols: usize, knots: &[f64], interval: f64| -> f64 {
        bspline::dynamic_time_ratio_3d(
            ctrl,
            cols,
            3,
            cols + 3,
            knots,
            interval,
            input.max_vel,
            input.max_acc,
            input.max_body_vx,
            input.max_body_vy,
            body_yaw,
        )
    };

    let check_dyn = |ctrl: &[f64], cols: usize, knots: &[f64]| -> LtScanDynamicViolation {
        bspline::check_dynamic_feasibility_3d(
            ctrl,
            cols,
            3,
            cols + 3,
            knots,
            input.max_vel + input.vel_tolerance,
            input.max_acc + input.acc_tolerance,
        )
    };

    let mut feasible = true;
    let mut vel_scratch = Vec::new();
    let mut acc_scratch = Vec::new();

    if input.preserve_boundary != 0 {
        if sq_norm3(derivs[2]) == 0.0
            && sq_norm3(derivs[3]) == 0.0
            && sq_norm3(derivs[0]) == 0.0
            && sq_norm3(derivs[1]) == 0.0
        {
            ts *= dyn_ratio(&pos_controls, pos_cols, &pos_knots, ts);
            pos_knots = build_uniform_cubic_knots(pos_cols, ts);
        } else {
            feasible = speed_ratio_3d(
                derivs[0],
                input.max_vel,
                input.max_body_vx,
                input.max_body_vy,
                body_yaw,
            ) <= 1.0 + 1e-9
                && speed_ratio_3d(
                    derivs[1],
                    input.max_vel,
                    input.max_body_vx,
                    input.max_body_vy,
                    body_yaw,
                ) <= 1.0 + 1e-9
                && norm3(derivs[2]) <= input.max_acc + 1e-9
                && norm3(derivs[3]) <= input.max_acc + 1e-9;

            let mut time_ratio = dyn_ratio(&pos_controls, pos_cols, &pos_knots, ts);
            if feasible && time_ratio > 1.0 + 1e-9 {
                let original_controls = pos_controls.clone();
                let original_cols = pos_cols;
                let original_knots = pos_knots.clone();
                let original_duration = original_knots[original_cols] - original_knots[3];
                let original_interval = ts;
                feasible = false;

                for _pass in 0..16 {
                    if !(time_ratio * original_duration).is_finite() {
                        break;
                    }
                    let interior_ratio = 1.0
                        + (time_ratio - 1.0) * original_duration
                            / (original_duration - 4.0 * original_interval);
                    let Some((mut controls, c_cols, new_ts)) = reparam_bspline_3d(
                        &original_controls,
                        original_cols,
                        3,
                        &original_knots,
                        &derivs,
                        interior_ratio,
                    ) else {
                        break;
                    };
                    ts = new_ts;
                    bspline::set_spline_boundary_3d(
                        &mut controls,
                        c_cols,
                        ts,
                        input.start_pt,
                        input.target_pt,
                        &derivs,
                    );
                    if !controls.iter().all(|v| v.is_finite()) {
                        break;
                    }
                    pos_controls = controls;
                    pos_cols = c_cols;
                    pos_knots = build_uniform_cubic_knots(pos_cols, ts);
                    if dyn_ratio(&pos_controls, pos_cols, &pos_knots, ts) <= 1.0 + 1e-9 {
                        feasible = true;
                        break;
                    }

                    // XY refinement cannot repair a fixed vertical derivative violation.
                    let v_cols = pos_cols - 1;
                    let a_cols = pos_cols - 2;
                    vel_scratch.resize(3 * v_cols, 0.0);
                    acc_scratch.resize(3 * a_cols, 0.0);
                    bspline::derivative_control_points(
                        &pos_controls,
                        3,
                        pos_cols,
                        3,
                        &pos_knots,
                        &mut vel_scratch[..3 * v_cols],
                    );
                    let v_knots = &pos_knots[1..pos_knots.len() - 1];
                    bspline::derivative_control_points(
                        &vel_scratch[..3 * v_cols],
                        3,
                        v_cols,
                        2,
                        v_knots,
                        &mut acc_scratch[..3 * a_cols],
                    );
                    let mut vertical_speed = f64::NEG_INFINITY;
                    for i in 1..v_cols.saturating_sub(1) {
                        vertical_speed = vertical_speed.max(vel_scratch[3 * i + 2].abs());
                    }
                    let mut vertical_acc = f64::NEG_INFINITY;
                    for i in 0..a_cols {
                        vertical_acc = vertical_acc.max(acc_scratch[3 * i + 2].abs());
                    }
                    if vertical_speed <= input.max_vel + 1e-9
                        && vertical_acc <= input.max_acc + 1e-9
                    {
                        let segments = pos_cols - 3;
                        let mut ref_pts = Vec::with_capacity((segments + 1) * 3);
                        let t0 = pos_knots[3];
                        for seg in 0..=segments {
                            let p = bspline::evaluate_de_boor_3d(
                                &pos_controls,
                                pos_cols,
                                3,
                                pos_cols + 3,
                                &pos_knots,
                                true,
                                ts,
                                ts * (seg as f64) + t0,
                            );
                            ref_pts.extend_from_slice(&p);
                        }
                        let opt_out = bspline_opt::solve_constrained(
                            &mut pos_controls,
                            pos_cols,
                            input.opt_order.max(0) as usize,
                            ts,
                            input.opt_max_vel,
                            input.opt_max_acc,
                            input.opt_lambda1,
                            input.opt_lambda3,
                            input.opt_lambda4,
                            input.opt_heading_preview_time_s,
                            &ref_pts,
                            input.has_body_yaw != 0,
                            input.body_yaw,
                            input.max_body_vx,
                            input.max_body_vy,
                            grid,
                            ws,
                        );
                        out.has_opt_output = 1;
                        out.opt_output = opt_out;
                        out.stage_code = LT_SCAN_RETIME_STAGE_REFINE_OPT;
                        feasible = opt_out.success != 0;
                        pos_knots = build_uniform_cubic_knots(pos_cols, ts);
                    }
                    let remaining_ratio = dyn_ratio(&pos_controls, pos_cols, &pos_knots, ts);
                    if feasible || remaining_ratio <= 1.0 + 1e-9 {
                        break;
                    }
                    time_ratio *= remaining_ratio.max(1.01);
                }
            }
        }

        if !feasible || dyn_ratio(&pos_controls, pos_cols, &pos_knots, ts) > 1.0 + 1e-9 {
            feasible = false;
            out.stage_code = LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY;
            out.retime_reason_code = LT_SCAN_RETIME_REASON_DYNAMIC_LIMITS_AFTER_RETIMING;
            out.has_candidate = 1;
            out.candidate_interval_s = ts;
            let violation = check_dyn(&pos_controls, pos_cols, &pos_knots);
            if violation.kind != 0 {
                out.retime_reason_code = if violation.kind == 1 {
                    LT_SCAN_RETIME_REASON_SPEED_LIMIT_EXCEEDED
                } else {
                    LT_SCAN_RETIME_REASON_ACC_LIMIT_EXCEEDED
                };
                out.dynamic_violation = violation;
            }
        }
        if feasible {
            let mut col_out = LtScanOptSolveOutput::default();
            let col_ok = if let Some(grid_view) = grid {
                let (uni, step) = bspline::is_uniform_knots(&pos_knots, 3, pos_cols + 3);
                bspline_opt::check_trajectory_collision_free(
                    &pos_controls,
                    pos_cols,
                    3,
                    pos_cols + 3,
                    &pos_knots,
                    uni,
                    step,
                    input.opt_heading_preview_time_s,
                    false,
                    grid_view,
                    ws.vel_scratch(),
                    &mut col_out,
                )
            } else {
                col_out.reason_code = LT_SCAN_OPT_REASON_COLLISION_AFTER_REFINE;
                col_out.collision_valid = 1;
                col_out.collision_state = -1;
                false
            };
            if !col_ok {
                feasible = false;
                out.has_opt_output = 1;
                out.opt_output = col_out;
                out.stage_code = LT_SCAN_RETIME_STAGE_RETIMED_COLLISION;
                out.retime_reason_code = LT_SCAN_RETIME_REASON_NONE;
                out.has_candidate = 1;
                out.candidate_interval_s = ts;
            }
        }
    } else {
        let (is_feas, ratio) = bspline::check_feasibility(
            &pos_controls,
            3,
            pos_cols,
            3,
            &pos_knots,
            input.max_vel,
            input.max_acc,
            input.feasibility_tolerance,
        );
        if !is_feas {
            if let Some((opt_controls, opt_cols, new_ts, opt_out)) =
                refine_traj_algo(&pos_controls, pos_cols, &pos_knots, &derivs, ratio, input, grid, ws)
            {
                ts = new_ts;
                out.has_opt_output = 1;
                out.opt_output = opt_out;
                out.stage_code = LT_SCAN_RETIME_STAGE_REFINE_OPT;
                pos_controls = opt_controls;
                pos_cols = opt_cols;
                pos_knots = build_uniform_cubic_knots(pos_cols, ts);
                feasible = opt_out.success != 0;
                if !feasible {
                    out.has_candidate = 1;
                    out.candidate_interval_s = ts;
                }
            } else {
                feasible = false;
            }
        }
    }

    out.out_cols = pos_cols;
    out.out_interval = ts;

    if !feasible {
        out.success = 0;
        return (pos_controls, out);
    }

    let final_violation = check_dyn(&pos_controls, pos_cols, &pos_knots);
    if final_violation.kind != 0 {
        out.stage_code = LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY;
        out.retime_reason_code = if final_violation.kind == 1 {
            LT_SCAN_RETIME_REASON_SPEED_LIMIT_EXCEEDED
        } else {
            LT_SCAN_RETIME_REASON_ACC_LIMIT_EXCEEDED
        };
        out.dynamic_violation = final_violation;
        out.has_candidate = 1;
        out.candidate_interval_s = ts;
        out.success = 0;
        return (pos_controls, out);
    }

    out.success = 1;
    (pos_controls, out)
}

