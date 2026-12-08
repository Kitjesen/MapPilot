use lingtu_nav_geom::bspline;
use crate::poly_traj;
use lingtu_nav_geom::scan_grid::ScanGridView;

use super::seeds::bounded_velocity_seed;
use super::{
    add3, build_uniform_cubic_knots, cross3, dot3, finite3, norm2, norm3, normalize3, scale3,
    speed_ratio_3d, sq_norm3, sub3, LtScanDecelerateInput, LtScanDecelerateOutput,
    LtScanBoundedSeedInput, LtScanReboundPolySeedInput,
};

// ============================================================================
// PlannerManager Rebound / Decelerate / Waypoint Helpers (`planner_manager.cpp`)
// ============================================================================

/// Upstream SCAN search pool sizing keeping a 10 m XY physical span on finer grids.
pub fn search_pool_size(resolution: f64) -> [i32; 3] {
    const POOL_SPAN_M: f64 = 10.0;
    const MIN_CELLS: i32 = 100;
    const MAX_CELLS: i32 = 256;
    let xy = if resolution > 1e-6 {
        ((POOL_SPAN_M / resolution).ceil() as i32).clamp(MIN_CELLS, MAX_CELLS)
    } else {
        MIN_CELLS
    };
    [xy, xy, MIN_CELLS]
}

/// Polynomial initialization + adaptive sampling for `SCANPlannerManager::reboundReplan`.
pub fn rebound_poly_seed(
    input: &LtScanReboundPolySeedInput,
) -> (Vec<[f64; 3]>, [[f64; 3]; 4], f64) {
    let diff = sub3(input.start_pt, input.target_pt);
    let dist = norm3(diff);
    let v2_over_a = (input.max_vel * input.max_vel) / input.max_acc;
    let mut time = if v2_over_a > dist {
        (dist / input.max_acc).sqrt()
    } else {
        (dist - v2_over_a) / input.max_vel + 2.0 * input.max_vel / input.max_acc
    };

    let stop_to_stop_time = time;
    if input.preserve_boundary != 0 && dist > v2_over_a {
        let direction = scale3(sub3(input.target_pt, input.start_pt), 1.0 / dist);
        let initial = dot3(input.start_vel, direction).clamp(0.0, input.max_vel);
        let terminal = dot3(input.target_vel, direction).clamp(0.0, input.max_vel);
        let initial_deficit = input.max_vel - initial;
        let terminal_deficit = input.max_vel - terminal;
        let moving_time = dist / input.max_vel
            + (initial_deficit * initial_deficit + terminal_deficit * terminal_deficit)
                / (2.0 * input.max_acc * input.max_vel);
        time = stop_to_stop_time.min(moving_time);
    }

    let mut ts = input.initial_ts;
    let gl_traj = if input.random_poly_traj == 0 {
        let seed_in = LtScanBoundedSeedInput {
            max_vel: input.max_vel,
            max_acc: input.max_acc,
            max_jerk: input.max_jerk,
            start: input.start_pt,
            start_vel: input.start_vel,
            start_acc: input.start_acc,
            target: input.target_pt,
            target_vel: input.target_vel,
            interval_in: ts,
        };
        if let Some((out, traj)) = bounded_velocity_seed(&seed_in) {
            time = out.duration;
            ts = out.interval;
            traj
        } else {
            if sq_norm3(input.start_vel) == 0.0
                && sq_norm3(input.start_acc) == 0.0
                && sq_norm3(input.target_vel) == 0.0
            {
                let v_lb = 1.875 * dist / input.max_vel;
                let a_lb = ((10.0 * 3.0_f64.sqrt() / 3.0) * dist / input.max_acc).sqrt();
                let j_lb = (60.0 * dist / input.max_jerk).cbrt();
                time = time.max(v_lb).max(a_lb).max(j_lb);
            }
            poly_traj::one_segment_traj_gen(
                input.start_pt,
                input.start_vel,
                input.start_acc,
                input.target_pt,
                input.target_vel,
                [0.0; 3],
                time,
            )
        }
    } else {
        let horizon_dir = normalize3(cross3(diff, [0.0, 0.0, 1.0]));
        let vertical_dir = normalize3(cross3(diff, horizon_dir));
        let scale_fail = -0.978 / ((input.continuous_failures_count as f64) + 0.989) + 0.989;
        let mid = scale3(add3(input.start_pt, input.target_pt), 0.5);
        let h_off = scale3(horizon_dir, (input.rand_h - 0.5) * dist * 0.8 * scale_fail);
        let v_off = scale3(vertical_dir, (input.rand_v - 0.5) * dist * 0.4 * scale_fail);
        let inserted = add3(add3(mid, h_off), v_off);
        let pos = [input.start_pt, inserted, input.target_pt];
        let seg_time = [time * 0.5, time * 0.5];
        poly_traj::min_snap_traj(
            &pos,
            input.start_vel,
            input.target_vel,
            input.start_acc,
            [0.0; 3],
            &seg_time,
        )
        .unwrap_or_default()
    };

    let mut point_set = Vec::new();
    let mut last_t = 0.0_f64;
    let max_step_dist = input.ctrl_pt_dist * 1.5;
    for _ in 0..64 {
        let intervals = 6i32.max((time / ts).ceil() as i32);
        ts = time / (intervals as f64);
        point_set.clear();
        let mut too_far = false;
        let mut last_pt = gl_traj.evaluate(0.0);
        for i in 0..=intervals {
            last_t = if i == intervals {
                time
            } else {
                (i as f64) * ts
            };
            let pt = gl_traj.evaluate(last_t);
            if norm3(sub3(last_pt, pt)) > max_step_dist {
                too_far = true;
                break;
            }
            last_pt = pt;
            point_set.push(pt);
        }
        if too_far {
            ts /= 1.5;
        }
        if !too_far && point_set.len() >= 7 {
            break;
        }
    }

    let derivs = [
        gl_traj.evaluate_vel(0.0),
        input.target_vel,
        gl_traj.evaluate_acc(0.0),
        if input.preserve_boundary != 0 {
            [0.0; 3]
        } else {
            gl_traj.evaluate_acc(last_t)
        },
    ];
    (point_set, derivs, ts)
}

/// Result of `rebound_cont_seed`.
pub struct ReboundContSeedOutcome {
    pub continuation_empty: bool,
    pub force_polynomial: bool,
    pub points: Vec<[f64; 3]>,
    pub derivs: [[f64; 3]; 4],
}

/// Continuation trajectory sampling from active `local_data_` B-spline for `reboundReplan`.
#[allow(clippy::too_many_arguments)]
pub fn rebound_cont_seed(
    pos_ctrl: &[f64],
    pos_cols: usize,
    pos_deg: usize,
    pos_last_knot: usize,
    pos_knots: &[f64],
    pos_uni: bool,
    pos_step: f64,
    vel_ctrl: &[f64],
    vel_cols: usize,
    vel_deg: usize,
    vel_last_knot: usize,
    vel_knots: &[f64],
    vel_uni: bool,
    vel_step: f64,
    acc_ctrl: &[f64],
    acc_cols: usize,
    acc_deg: usize,
    acc_last_knot: usize,
    acc_knots: &[f64],
    acc_uni: bool,
    acc_step: f64,
    t_cur: f64,
    duration: f64,
    ts: f64,
    target_pt: [f64; 3],
    target_vel: [f64; 3],
    max_vel: f64,
    ctrl_pt_dist: f64,
    planning_horizon: f64,
) -> ReboundContSeedOutcome {
    let eval_pos = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            pos_ctrl,
            pos_cols,
            pos_deg,
            pos_last_knot,
            pos_knots,
            pos_uni,
            pos_step,
            t + pos_knots[pos_deg],
        )
    };
    let eval_vel = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            vel_ctrl,
            vel_cols,
            vel_deg,
            vel_last_knot,
            vel_knots,
            vel_uni,
            vel_step,
            t + vel_knots[vel_deg],
        )
    };
    let eval_acc = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            acc_ctrl,
            acc_cols,
            acc_deg,
            acc_last_knot,
            acc_knots,
            acc_uni,
            acc_step,
            t + acc_knots[acc_deg],
        )
    };

    let mut pseudo_arc_length: Vec<f64> = Vec::new();
    let mut segment_point: Vec<[f64; 3]> = Vec::new();
    pseudo_arc_length.push(0.0);

    let mut t = t_cur;
    while t < duration + 1e-3 && ts > 0.0 {
        let p = eval_pos(t);
        segment_point.push(p);
        if t > t_cur && segment_point.len() >= 2 {
            let prev = segment_point[segment_point.len() - 2];
            let last_arc = *pseudo_arc_length.last().unwrap();
            pseudo_arc_length.push(norm3(sub3(p, prev)) + last_arc);
        }
        t += ts;
    }
    t -= ts;

    let end_pt = eval_pos(t);
    let poly_time = norm3(sub3(end_pt, target_pt)) / max_vel * 2.0;
    if poly_time > ts && ts > 0.0 {
        let gl_traj = poly_traj::one_segment_traj_gen(
            end_pt,
            eval_vel(t),
            eval_acc(t),
            target_pt,
            target_vel,
            [0.0; 3],
            poly_time,
        );
        let mut tp = ts;
        while tp < poly_time {
            if pseudo_arc_length.is_empty() || segment_point.is_empty() {
                return ReboundContSeedOutcome {
                    continuation_empty: true,
                    force_polynomial: false,
                    points: Vec::new(),
                    derivs: [[0.0; 3]; 4],
                };
            }
            let p = gl_traj.evaluate(tp);
            let prev = *segment_point.last().unwrap();
            segment_point.push(p);
            let last_arc = *pseudo_arc_length.last().unwrap();
            pseudo_arc_length.push(norm3(sub3(p, prev)) + last_arc);
            tp += ts;
        }
    }

    let mut point_set: Vec<[f64; 3]> = Vec::new();
    let mut cps_dist = ctrl_pt_dist * 1.5;
    let total_arc = *pseudo_arc_length.last().unwrap_or(&0.0);
    for _ in 0..64 {
        cps_dist /= 1.5;
        point_set.clear();
        let mut sample_length = 0.0_f64;
        let mut id = 0usize;
        while id + 1 < pseudo_arc_length.len() && sample_length <= total_arc {
            if sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1] {
                let span = pseudo_arc_length[id + 1] - pseudo_arc_length[id];
                let w1 = (sample_length - pseudo_arc_length[id]) / span;
                let w0 = (pseudo_arc_length[id + 1] - sample_length) / span;
                point_set.push(add3(
                    scale3(segment_point[id + 1], w1),
                    scale3(segment_point[id], w0),
                ));
                sample_length += cps_dist;
            } else {
                id += 1;
            }
        }
        point_set.push(target_pt);
        if point_set.len() >= 7 {
            break;
        }
    }

    let derivs = [eval_vel(t_cur), target_vel, eval_acc(t_cur), [0.0; 3]];
    let force_polynomial = (point_set.len() as f64) > (planning_horizon / ctrl_pt_dist * 3.0);
    ReboundContSeedOutcome {
        continuation_empty: false,
        force_polynomial,
        points: point_set,
        derivs,
    }
}

/// Rejects local trajectories that retreat > 0.30 m opposite the active global
/// segment into unreferenced space (> 0.45 m from reference polyline).
#[allow(clippy::too_many_arguments)]
pub fn check_deadend_retreat(
    controls: &[f64],
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: &[f64],
    uniform_knots: bool,
    uniform_step: f64,
    start_pt: [f64; 3],
    target_pt: [f64; 3],
    ref_waypoints: &[[f64; 3]],
) -> bool {
    if ref_waypoints.len() < 2 || knots.len() <= last_knot || last_knot < degree {
        return false;
    }
    let mut best_seg_sq = f64::INFINITY;
    let mut ref_dir_x = target_pt[0] - start_pt[0];
    let mut ref_dir_y = target_pt[1] - start_pt[1];
    for i in 0..(ref_waypoints.len() - 1) {
        let ax = ref_waypoints[i][0];
        let ay = ref_waypoints[i][1];
        let abx = ref_waypoints[i + 1][0] - ax;
        let aby = ref_waypoints[i + 1][1] - ay;
        let len_sq = abx * abx + aby * aby;
        if len_sq <= 1e-12 {
            continue;
        }
        let u = (((start_pt[0] - ax) * abx + (start_pt[1] - ay) * aby) / len_sq).clamp(0.0, 1.0);
        let dx = start_pt[0] - (ax + u * abx);
        let dy = start_pt[1] - (ay + u * aby);
        let d_sq = dx * dx + dy * dy;
        if d_sq < best_seg_sq {
            best_seg_sq = d_sq;
            let len = len_sq.sqrt();
            ref_dir_x = abx / len;
            ref_dir_y = aby / len;
        }
    }
    let dir_sq = ref_dir_x * ref_dir_x + ref_dir_y * ref_dir_y;
    if dir_sq <= 0.5 {
        return false;
    }
    let dir_len = dir_sq.sqrt();
    ref_dir_x /= dir_len;
    ref_dir_y /= dir_len;

    let t0 = knots[degree];
    let raw_dur = knots[last_knot - degree] - t0;
    let mut t = 0.0_f64;
    while t < raw_dur {
        let sample_t = (t + 0.05).min(raw_dur);
        let pt = bspline::evaluate_de_boor_3d(
            controls,
            cols,
            degree,
            last_knot,
            knots,
            uniform_knots,
            uniform_step,
            sample_t + t0,
        );
        let proj = (pt[0] - start_pt[0]) * ref_dir_x + (pt[1] - start_pt[1]) * ref_dir_y;
        if proj < -0.30 {
            let mut ref_dist_sq = f64::INFINITY;
            for i in 0..(ref_waypoints.len() - 1) {
                let ax = ref_waypoints[i][0];
                let ay = ref_waypoints[i][1];
                let abx = ref_waypoints[i + 1][0] - ax;
                let aby = ref_waypoints[i + 1][1] - ay;
                let len_sq = abx * abx + aby * aby;
                let u = if len_sq > 1e-12 {
                    (((pt[0] - ax) * abx + (pt[1] - ay) * aby) / len_sq).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let dx = pt[0] - (ax + u * abx);
                let dy = pt[1] - (ay + u * aby);
                ref_dist_sq = ref_dist_sq.min(dx * dx + dy * dy);
            }
            if ref_dist_sq > 0.45 * 0.45 {
                return true;
            }
        }
        t += 0.05;
    }
    false
}

/// Rejects motion-intent trajectories that reverse past `tolerance` along `heading`.
#[allow(clippy::too_many_arguments)]
pub fn check_motion_intent_reverses(
    controls: &[f64],
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: &[f64],
    uniform_knots: bool,
    uniform_step: f64,
    start_pt: [f64; 3],
    heading: f64,
    tolerance: f64,
) -> bool {
    if knots.len() <= last_knot || last_knot < degree {
        return false;
    }
    let dx = heading.cos();
    let dy = heading.sin();
    let t0 = knots[degree];
    let duration = knots[last_knot - degree] - t0;
    let mut furthest = 0.0_f64;
    let mut time = 0.0_f64;
    while time < duration {
        let sample_t = (time + 0.01).min(duration);
        let pt = bspline::evaluate_de_boor_3d(
            controls,
            cols,
            degree,
            last_knot,
            knots,
            uniform_knots,
            uniform_step,
            sample_t + t0,
        );
        let progress = (pt[0] - start_pt[0]) * dx + (pt[1] - start_pt[1]) * dy;
        if progress < furthest - tolerance {
            return true;
        }
        furthest = furthest.max(progress);
        time += 0.01;
    }
    false
}

/// Explicit cubic deceleration + constant-speed handoff tail validated over its
/// entire timed 3D swept path directly against `ScanGridView`.
pub fn build_decelerate_bspline(
    input: &LtScanDecelerateInput,
    grid: &ScanGridView<'_>,
) -> Option<(Vec<f64>, LtScanDecelerateOutput)> {
    let initial_speed = norm2(input.velocity[0], input.velocity[1]);
    if !finite3(input.position)
        || !finite3(input.velocity)
        || !finite3(input.acceleration)
        || initial_speed <= 1e-6
        || norm3(input.acceleration) > input.max_acc + 1e-9
    {
        return None;
    }

    let xy_scale = 1.0_f64.min(input.max_vel / initial_speed);
    let mut target = [
        input.velocity[0] * xy_scale,
        input.velocity[1] * xy_scale,
        0.0,
    ];
    let body_yaw = if input.has_body_yaw != 0 {
        Some(input.body_yaw)
    } else {
        None
    };
    let ratio = 1.0_f64.max(speed_ratio_3d(
        target,
        input.max_vel,
        input.max_body_vx,
        input.max_body_vy,
        body_yaw,
    ));
    target = scale3(target, 1.0 / ratio);

    let delta = sub3(target, input.velocity);
    let delta_norm = norm3(delta);
    let acc_norm = norm3(input.acceleration);
    let acc_sq = sq_norm3(input.acceleration);
    let interval = 0.05_f64
        .max(delta_norm / (input.max_acc - 0.5 * acc_norm))
        .max(
            (1.5 * acc_norm + (2.25 * acc_sq + 4.0 * input.max_jerk * delta_norm).sqrt())
                / (2.0 * input.max_jerk),
        );
    let middle_acc = sub3(scale3(delta, 1.0 / interval), scale3(input.acceleration, 0.5));
    let cruise_spans = 1usize.max((input.cruise_time_s / interval).ceil() as usize);
    let cols = 5 + cruise_spans;
    let sq_interval = interval * interval;

    let mut controls = vec![0.0_f64; 3 * cols];
    let set_col = |buf: &mut [f64], col: usize, v: [f64; 3]| {
        buf[3 * col] = v[0];
        buf[3 * col + 1] = v[1];
        buf[3 * col + 2] = v[2];
    };
    let get_col = |buf: &[f64], col: usize| -> [f64; 3] {
        [buf[3 * col], buf[3 * col + 1], buf[3 * col + 2]]
    };

    set_col(
        &mut controls,
        0,
        add3(
            sub3(input.position, scale3(input.velocity, interval)),
            scale3(input.acceleration, sq_interval / 3.0),
        ),
    );
    set_col(
        &mut controls,
        1,
        sub3(input.position, scale3(input.acceleration, sq_interval / 6.0)),
    );
    set_col(
        &mut controls,
        2,
        add3(
            add3(input.position, scale3(input.velocity, interval)),
            scale3(input.acceleration, sq_interval / 3.0),
        ),
    );
    for index in 1..(cols - 2) {
        let a = if index == 1 { middle_acc } else { [0.0; 3] };
        let c_next = get_col(&controls, index + 1);
        let c_cur = get_col(&controls, index);
        let c_out = sub3(add3(scale3(a, sq_interval), scale3(c_next, 2.0)), c_cur);
        set_col(&mut controls, index + 2, c_out);
    }

    let knots = build_uniform_cubic_knots(cols, interval);
    let v_cols = cols - 1;
    let mut vel_ctrl = vec![0.0_f64; 3 * v_cols];
    bspline::derivative_control_points(&controls, 3, cols, 3, &knots, &mut vel_ctrl);
    let v_knots = &knots[1..knots.len() - 1];
    let v_last_knot = v_cols + 2;

    let t0 = knots[3];
    let duration = knots[cols] - t0;
    let eval_pos = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(&controls, cols, 3, cols + 3, &knots, true, interval, t + t0)
    };
    let eval_vel = |t: f64| -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            &vel_ctrl,
            v_cols,
            2,
            v_last_knot,
            v_knots,
            true,
            interval,
            t + v_knots[2],
        )
    };

    let mut heading: Option<f64> = None;
    let mut time = 0.0_f64;
    while time < duration {
        let next = (time + 0.01).min(duration);
        if grid.upstream_trajectory_occupancy(
            eval_pos(time),
            eval_vel(time),
            eval_pos(next),
            eval_vel(next),
            time,
            next,
            Some(&mut heading),
            None,
        ) != 0
        {
            return None;
        }
        time += 0.01;
    }

    Some((
        controls,
        LtScanDecelerateOutput {
            cols,
            interval,
            transition_end_s: 2.0 * interval,
        },
    ))
}

/// Subdivide polyline segments longer than `dist_thresh` uniformly.
pub fn subdivide_waypoints(points: &[[f64; 3]], dist_thresh: f64) -> Vec<[f64; 3]> {
    if points.is_empty() {
        return Vec::new();
    }
    if points.len() == 1 || !(dist_thresh > 0.0) || !dist_thresh.is_finite() {
        return points.to_vec();
    }
    let mut out = Vec::with_capacity(points.len());
    for i in 0..(points.len() - 1) {
        out.push(points[i]);
        let dist = norm3(sub3(points[i + 1], points[i]));
        if dist > dist_thresh {
            let id_num = (dist / dist_thresh).floor() as usize + 1;
            let denom = id_num as f64;
            for j in 1..id_num {
                let frac = (j as f64) / denom;
                out.push(add3(
                    scale3(points[i], 1.0 - frac),
                    scale3(points[i + 1], frac),
                ));
            }
        }
    }
    out.push(*points.last().unwrap());
    out
}

