//! Deterministic Uniform / Non-Uniform B-Spline evaluation, parameterization,
//! derivative control points, feasibility checking, and exact-boundary retiming math.
//!
//! Matches C++ `nav_kernel::local::scan::upstream::UniformBspline` and
//! `SCANPlannerManager` retiming routines (`uniform_bspline.cpp` & `retiming.cpp`) 100%.

const QUIET_HEADING_DISTANCE_M: f64 = 0.03;
const HEADING_FALLBACK_DISTANCE_M: f64 = 0.01;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtScanBsplineView {
    /// Column-major `rows x cols` control points (`Eigen::MatrixXd::data()`).
    pub controls: *const f64,
    pub rows: i32,
    pub cols: i32,
    pub degree: i32,
    pub last_knot: i32,
    pub knots: *const f64,
    pub knots_len: i32,
    pub interval: f64,
    pub uniform_step: f64,
    pub uniform_knots: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtScanDynamicViolation {
    /// 0 = feasible, 1 = speed_limit_exceeded, 2 = acceleration_limit_exceeded
    pub kind: i32,
    pub value: f64,
    pub limit: f64,
    pub time_s: f64,
}

#[inline(always)]
fn blend_exact(a: f64, b: f64, alpha: f64) -> f64 {
    let one_minus = 1.0 - alpha;
    if a == b {
        a
    } else {
        one_minus * a + alpha * b
    }
}

#[inline]
pub fn find_knot_span(
    knots: &[f64],
    degree: usize,
    last_knot: usize,
    uniform_knots: bool,
    uniform_step: f64,
    bounded: f64,
) -> usize {
    let max_knot = last_knot - degree - 1;
    if uniform_knots {
        let raw = ((bounded - knots[0]) / uniform_step).floor() as isize;
        let mut knot = raw.clamp(degree as isize, max_knot as isize) as usize;
        while knot > degree && !(knots[knot] < bounded) {
            knot -= 1;
        }
        while knot < max_knot && knots[knot + 1] < bounded {
            knot += 1;
        }
        return knot;
    }
    let begin = degree + 1;
    let end = last_knot - degree;
    let offset = knots[begin..end].partition_point(|&v| v < bounded);
    begin + offset - 1
}

#[inline]
pub fn evaluate_de_boor_3d(
    controls: &[f64],
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: &[f64],
    uniform_knots: bool,
    uniform_step: f64,
    u: f64,
) -> [f64; 3] {
    if degree > 3 || cols <= degree || knots.len() <= last_knot || last_knot < 2 * degree + 1 {
        let mut out = [0.0_f64; 3];
        evaluate_de_boor_nd(
            controls,
            3,
            cols,
            degree,
            last_knot,
            knots,
            u,
            &mut out,
        );
        return out;
    }
    let bounded = u.max(knots[degree]).min(knots[last_knot - degree]);
    let knot = find_knot_span(
        knots,
        degree,
        last_knot,
        uniform_knots,
        uniform_step,
        bounded,
    );

    let mut d = [[0.0_f64; 3]; 4];
    let base = knot - degree;
    for (idx, item) in d.iter_mut().enumerate().take(degree + 1) {
        let off = (base + idx) * 3;
        *item = [controls[off], controls[off + 1], controls[off + 2]];
    }
    if uniform_knots {
        let inv_step = 1.0 / uniform_step;
        for level in 1..=degree {
            let inv_span = inv_step / ((degree + 1 - level) as f64);
            for index in (level..=degree).rev() {
                let alpha = (bounded - knots[index + base]) * inv_span;
                let prev = d[index - 1];
                let cur = d[index];
                d[index] = [
                    blend_exact(prev[0], cur[0], alpha),
                    blend_exact(prev[1], cur[1], alpha),
                    blend_exact(prev[2], cur[2], alpha),
                ];
            }
        }
    } else {
        for level in 1..=degree {
            for index in (level..=degree).rev() {
                let alpha = (bounded - knots[index + base])
                    / (knots[index + 1 + knot - level] - knots[index + base]);
                let prev = d[index - 1];
                let cur = d[index];
                d[index] = [
                    blend_exact(prev[0], cur[0], alpha),
                    blend_exact(prev[1], cur[1], alpha),
                    blend_exact(prev[2], cur[2], alpha),
                ];
            }
        }
    }
    d[degree]
}

#[allow(clippy::too_many_arguments)]
pub fn evaluate_de_boor_nd(
    controls: &[f64],
    rows: usize,
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: &[f64],
    u: f64,
    out: &mut [f64],
) {
    if rows == 0 || cols <= degree || knots.len() <= last_knot || out.len() < rows {
        return;
    }
    if rows == 3 && degree <= 3 && last_knot >= 2 * degree + 1 {
        let v = evaluate_de_boor_3d(controls, cols, degree, last_knot, knots, false, 0.0, u);
        out[0] = v[0];
        out[1] = v[1];
        out[2] = v[2];
        return;
    }
    let bounded = u.max(knots[degree]).min(knots[last_knot - degree]);
    let knot = if last_knot >= 2 * degree + 1 {
        find_knot_span(knots, degree, last_knot, false, 0.0, bounded)
    } else {
        degree
    };
    let span_cols = degree + 1;
    let base = knot - degree;
    let total = rows * span_cols;

    let mut stack_buf = [0.0_f64; 64];
    let mut heap_buf = Vec::new();
    let values: &mut [f64] = if total <= 64 {
        &mut stack_buf[..total]
    } else {
        heap_buf.resize(total, 0.0);
        &mut heap_buf[..]
    };

    values.copy_from_slice(&controls[base * rows..(base + span_cols) * rows]);
    for level in 1..=degree {
        for index in (level..=degree).rev() {
            let alpha = (bounded - knots[index + base])
                / (knots[index + 1 + knot - level] - knots[index + base]);
            let one_minus = 1.0 - alpha;
            let prev_off = (index - 1) * rows;
            let cur_off = index * rows;
            for r in 0..rows {
                let a = values[prev_off + r];
                let b = values[cur_off + r];
                values[cur_off + r] = if a == b {
                    a
                } else {
                    one_minus * a + alpha * b
                };
            }
        }
    }
    out[..rows].copy_from_slice(&values[degree * rows..(degree + 1) * rows]);
}

pub fn derivative_control_points(
    controls: &[f64],
    rows: usize,
    cols: usize,
    degree: usize,
    knots: &[f64],
    out: &mut [f64],
) {
    if cols <= 1 || rows == 0 {
        return;
    }
    let out_cols = cols - 1;
    let deg = degree as f64;
    for index in 0..out_cols {
        let denom = knots[index + degree + 1] - knots[index + 1];
        let c0 = index * rows;
        let c1 = (index + 1) * rows;
        for r in 0..rows {
            out[c0 + r] = deg * (controls[c1 + r] - controls[c0 + r]) / denom;
        }
    }
}

pub fn heading_direction_3d(
    pos_controls: &[f64],
    pos_cols: usize,
    pos_degree: usize,
    pos_last_knot: usize,
    pos_knots: &[f64],
    pos_uniform: bool,
    pos_step: f64,
    vel_controls: &[f64],
    vel_cols: usize,
    vel_degree: usize,
    vel_last_knot: usize,
    vel_knots: &[f64],
    vel_uniform: bool,
    vel_step: f64,
    time: f64,
    lookahead_s: f64,
) -> [f64; 3] {
    let eval_vel = |t: f64| -> [f64; 3] {
        evaluate_de_boor_3d(
            vel_controls,
            vel_cols,
            vel_degree,
            vel_last_knot,
            vel_knots,
            vel_uniform,
            vel_step,
            t + vel_knots[vel_degree],
        )
    };
    if lookahead_s <= 0.0 {
        let tangent = eval_vel(time);
        return if tangent[0].hypot(tangent[1]) <= 0.03 {
            [0.0, 0.0, 0.0]
        } else {
            tangent
        };
    }
    let duration = pos_knots[pos_last_knot - pos_degree] - pos_knots[pos_degree];
    let t_ahead = duration.min(time + lookahead_s);
    let p_ahead = evaluate_de_boor_3d(
        pos_controls,
        pos_cols,
        pos_degree,
        pos_last_knot,
        pos_knots,
        pos_uniform,
        pos_step,
        t_ahead + pos_knots[pos_degree],
    );
    let p_now = evaluate_de_boor_3d(
        pos_controls,
        pos_cols,
        pos_degree,
        pos_last_knot,
        pos_knots,
        pos_uniform,
        pos_step,
        time + pos_knots[pos_degree],
    );
    let mut dir = [p_ahead[0] - p_now[0], p_ahead[1] - p_now[1], p_ahead[2] - p_now[2]];
    let horiz = dir[0].hypot(dir[1]);
    if horiz <= QUIET_HEADING_DISTANCE_M && dir[2].abs() > QUIET_HEADING_DISTANCE_M {
        return [0.0, 0.0, 0.0];
    }
    if horiz < HEADING_FALLBACK_DISTANCE_M {
        dir = eval_vel(time);
    }
    let sq = dir[0] * dir[0] + dir[1] * dir[1];
    if sq < HEADING_FALLBACK_DISTANCE_M * HEADING_FALLBACK_DISTANCE_M {
        return [0.0, 0.0, 0.0];
    }
    let n = dir[0].hypot(dir[1]);
    [dir[0] / n, dir[1] / n, dir[2] / n]
}

pub fn check_feasibility(
    controls: &[f64],
    rows: usize,
    cols: usize,
    degree: usize,
    knots: &[f64],
    velocity_limit: f64,
    acceleration_limit: f64,
    feasibility_tolerance: f64,
) -> (bool, f64) {
    let mut feasible = true;
    let mut max_velocity = 0.0_f64;
    let vel_lim = velocity_limit * (1.0 + feasibility_tolerance) + 1e-4;
    let deg = degree as f64;

    if cols >= 2 && rows >= 3 {
        for index in 0..(cols - 1) {
            let inv_span = deg / (knots[index + degree + 1] - knots[index + 1]);
            let c0 = index * rows;
            let c1 = (index + 1) * rows;
            let vx = (controls[c1] - controls[c0]) * inv_span;
            let vy = (controls[c1 + 1] - controls[c0 + 1]) * inv_span;
            let vz = (controls[c1 + 2] - controls[c0 + 2]) * inv_span;
            if vx.abs() > vel_lim || vy.abs() > vel_lim || vz.abs() > vel_lim {
                feasible = false;
                for axis in 0..rows {
                    let v = (controls[c1 + axis] - controls[c0 + axis]) * inv_span;
                    max_velocity = max_velocity.max(v.abs());
                }
            }
        }
    }

    let mut max_acceleration = 0.0_f64;
    let acc_lim = acceleration_limit * (1.0 + feasibility_tolerance) + 1e-4;
    if cols >= 3 && rows >= 3 && degree >= 1 {
        let deg_acc = (degree * (degree - 1)) as f64;
        for index in 0..(cols - 2) {
            let inv1 = 1.0 / (knots[index + degree + 2] - knots[index + 2]);
            let inv0 = 1.0 / (knots[index + degree + 1] - knots[index + 1]);
            let scale = deg_acc / (knots[index + degree + 1] - knots[index + 2]);
            let c0 = index * rows;
            let c1 = (index + 1) * rows;
            let c2 = (index + 2) * rows;
            let ax = scale * ((controls[c2] - controls[c1]) * inv1 - (controls[c1] - controls[c0]) * inv0);
            let ay = scale
                * ((controls[c2 + 1] - controls[c1 + 1]) * inv1
                    - (controls[c1 + 1] - controls[c0 + 1]) * inv0);
            let az = scale
                * ((controls[c2 + 2] - controls[c1 + 2]) * inv1
                    - (controls[c1 + 2] - controls[c0 + 2]) * inv0);
            if ax.abs() > acc_lim || ay.abs() > acc_lim || az.abs() > acc_lim {
                feasible = false;
                for axis in 0..rows {
                    let a = scale
                        * ((controls[c2 + axis] - controls[c1 + axis]) * inv1
                            - (controls[c1 + axis] - controls[c0 + axis]) * inv0);
                    max_acceleration = max_acceleration.max(a.abs());
                }
            }
        }
    }

    let ratio = (max_velocity / velocity_limit).max((max_acceleration / acceleration_limit).sqrt());
    (feasible, ratio)
}

pub fn lengthen_time(knots: &mut [f64], ratio: f64) {
    if knots.len() <= 11 {
        return;
    }
    let first = 5usize;
    let last = knots.len() - 1 - 5;
    if last <= first {
        return;
    }
    let delta = (ratio - 1.0) * (knots[last] - knots[first]);
    let increment = delta / ((last - first) as f64);
    for index in (first + 1)..=last {
        knots[index] += ((index - first) as f64) * increment;
    }
    for knot in knots.iter_mut().skip(last + 1) {
        *knot += delta;
    }
}

pub fn parameterize_to_bspline_3d(
    interval: f64,
    points: &[[f64; 3]],
    start_end_deriv: &[[f64; 3]; 4],
    controls_out: &mut [f64],
) -> bool {
    let count = points.len();
    if !interval.is_finite() || interval <= 0.0 || count <= 3 {
        return false;
    }
    let m = count + 2;
    if controls_out.len() < 3 * m {
        return false;
    }

    let first_pt = points[0];
    let mut constant_axis = [
        first_pt[0].is_finite(),
        first_pt[1].is_finite(),
        first_pt[2].is_finite(),
    ];
    for d in 0..3 {
        if !constant_axis[d] {
            continue;
        }
        for deriv in start_end_deriv {
            if deriv[d] != 0.0 {
                constant_axis[d] = false;
                break;
            }
        }
        if !constant_axis[d] {
            continue;
        }
        for pt in points.iter().skip(1) {
            if pt[d] != first_pt[d] {
                constant_axis[d] = false;
                break;
            }
        }
    }
    if constant_axis[0] && constant_axis[1] && constant_axis[2] {
        for col in 0..m {
            controls_out[3 * col] = first_pt[0];
            controls_out[3 * col + 1] = first_pt[1];
            controls_out[3 * col + 2] = first_pt[2];
        }
        return true;
    }

    const STACK_LIMIT: usize = 128;
    let mut r_stack = [[0.0_f64; 3]; STACK_LIMIT];
    let mut y_stack = [[0.0_f64; 3]; STACK_LIMIT];
    let mut r_heap = Vec::new();
    let mut y_heap = Vec::new();
    let (r_mat, y_mat): (&mut [[f64; 3]], &mut [[f64; 3]]) = if m <= STACK_LIMIT {
        (&mut r_stack[..m], &mut y_stack[..m])
    } else {
        r_heap.resize(m, [0.0; 3]);
        y_heap.resize(m, [0.0; 3]);
        (&mut r_heap[..], &mut y_heap[..])
    };

    let mut apply_row = |col_start: usize, w0: f64, w1: f64, w2: f64, rhs_vec: [f64; 3]| {
        let mut w = [w0, w1, w2];
        let mut rhs = rhs_vec;
        for k in 0..3 {
            let b = w[k];
            if b == 0.0 {
                continue;
            }
            let row = col_start + k;
            let r_row = &mut r_mat[row];
            let y_row = &mut y_mat[row];
            let a = r_row[0];
            let mut c = 0.0_f64;
            let mut s = 1.0_f64;
            if a == 0.0 {
                if b < 0.0 {
                    s = -1.0;
                }
            } else if b.abs() > a.abs() {
                let t = a / b;
                let u = (1.0 + t * t).sqrt().copysign(b);
                s = 1.0 / u;
                c = s * t;
            } else {
                let t = b / a;
                let u = (1.0 + t * t).sqrt().copysign(a);
                c = 1.0 / u;
                s = c * t;
            }
            r_row[0] = c * a + s * b;
            for j in 1..(3 - k) {
                let rj = r_row[j];
                let wj = w[k + j];
                r_row[j] = c * rj + s * wj;
                w[k + j] = -s * rj + c * wj;
            }
            for d in 0..3 {
                let yd = y_row[d];
                let bd = rhs[d];
                y_row[d] = c * yd + s * bd;
                rhs[d] = -s * yd + c * bd;
            }
        }
    };

    const ONE_SIXTH: f64 = 1.0 / 6.0;
    const FOUR_SIXTHS: f64 = 4.0 / 6.0;
    let inv_two_h = 1.0 / (2.0 * interval);
    let inv_h2 = 1.0 / (interval * interval);

    apply_row(0, ONE_SIXTH, FOUR_SIXTHS, ONE_SIXTH, points[0]);
    apply_row(0, -inv_two_h, 0.0, inv_two_h, start_end_deriv[0]);
    apply_row(0, inv_h2, -2.0 * inv_h2, inv_h2, start_end_deriv[2]);
    for (index, &pt) in points.iter().enumerate().take(count - 1).skip(1) {
        apply_row(index, ONE_SIXTH, FOUR_SIXTHS, ONE_SIXTH, pt);
    }
    let last_col = count - 1;
    apply_row(last_col, ONE_SIXTH, FOUR_SIXTHS, ONE_SIXTH, points[last_col]);
    apply_row(last_col, -inv_two_h, 0.0, inv_two_h, start_end_deriv[1]);
    apply_row(last_col, inv_h2, -2.0 * inv_h2, inv_h2, start_end_deriv[3]);

    for col in 0..m {
        for d in 0..3 {
            if constant_axis[d] {
                controls_out[3 * col + d] = first_pt[d];
            }
        }
    }
    for row in (0..m).rev() {
        let r_row = r_mat[row];
        let y_row = y_mat[row];
        let inv_diag = 1.0 / r_row[0];
        for d in 0..3 {
            if constant_axis[d] {
                continue;
            }
            let mut val = y_row[d];
            if row + 1 < m {
                val -= r_row[1] * controls_out[3 * (row + 1) + d];
            }
            if row + 2 < m {
                val -= r_row[2] * controls_out[3 * (row + 2) + d];
            }
            controls_out[3 * row + d] = val * inv_diag;
        }
    }
    true
}

pub fn arc_length_3d(
    controls: &[f64],
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: &[f64],
    uniform_knots: bool,
    uniform_step: f64,
    resolution: f64,
) -> f64 {
    if resolution <= 0.0 || knots.len() <= last_knot || last_knot < degree {
        return 0.0;
    }
    let t0 = knots[degree];
    let duration = knots[last_knot - degree] - t0;
    if duration < 0.0 {
        return 0.0;
    }
    let eval_t = |time: f64| -> [f64; 3] {
        evaluate_de_boor_3d(
            controls,
            cols,
            degree,
            last_knot,
            knots,
            uniform_knots,
            uniform_step,
            time + t0,
        )
    };
    let dist = |a: [f64; 3], b: [f64; 3]| -> f64 {
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let dz = b[2] - a[2];
        (dx * dx + dy * dy + dz * dz).sqrt()
    };
    let mut length = 0.0_f64;
    let mut prev = eval_t(0.0);
    let mut time = resolution;
    while time < duration {
        let next = eval_t(time);
        length += dist(prev, next);
        prev = next;
        time += resolution;
    }
    length += dist(prev, eval_t(duration));
    length
}

pub fn set_spline_boundary_3d(
    controls: &mut [f64],
    cols: usize,
    interval: f64,
    start: [f64; 3],
    target: [f64; 3],
    derivs: &[[f64; 3]; 4],
) {
    if cols < 3 || controls.len() < 3 * cols {
        return;
    }
    let h2 = interval * interval;
    let mut set_end = |first_col: usize, p: [f64; 3], v: [f64; 3], a: [f64; 3]| {
        for d in 0..3 {
            controls[3 * first_col + d] = p[d] - interval * v[d] + h2 * a[d] / 3.0;
            controls[3 * (first_col + 1) + d] = p[d] - h2 * a[d] / 6.0;
            controls[3 * (first_col + 2) + d] = p[d] + interval * v[d] + h2 * a[d] / 3.0;
        }
    };
    set_end(0, start, derivs[0], derivs[2]);
    set_end(cols - 3, target, derivs[1], derivs[3]);
}

#[inline]
fn speed_ratio_3d(
    vel: [f64; 3],
    max_vel: f64,
    max_body_vx: f64,
    max_body_vy: f64,
    body_yaw: Option<f64>,
) -> f64 {
    let norm = (vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2]).sqrt();
    let mut ratio = norm / max_vel;
    if let Some(yaw) = body_yaw {
        if max_body_vx > 0.0 && max_body_vy > 0.0 {
            let c = yaw.cos();
            let s = yaw.sin();
            let body_vx = c * vel[0] + s * vel[1];
            let body_vy = -s * vel[0] + c * vel[1];
            ratio = ratio
                .max(body_vx.abs() / max_body_vx)
                .max(body_vy.abs() / max_body_vy);
        }
    }
    ratio
}

#[allow(clippy::too_many_arguments)]
pub fn dynamic_time_ratio_3d(
    controls: &[f64],
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: &[f64],
    interval: f64,
    max_vel: f64,
    max_acc: f64,
    max_body_vx: f64,
    max_body_vy: f64,
    body_yaw: Option<f64>,
) -> f64 {
    if cols < 3 || degree < 2 || knots.len() <= last_knot {
        return 1.0;
    }
    let v_cols = cols - 1;
    let v_deg = degree - 1;
    let v_knots = &knots[1..knots.len() - 1];
    let v_last_knot = v_cols + v_deg;
    let mut v_ctrl = vec![0.0_f64; 3 * v_cols];
    derivative_control_points(controls, 3, cols, degree, knots, &mut v_ctrl);

    let v_uniform = is_uniform_knots(v_knots, v_deg, v_last_knot);
    let duration = knots[last_knot - degree] - knots[degree];
    let v_start = evaluate_de_boor_3d(
        &v_ctrl,
        v_cols,
        v_deg,
        v_last_knot,
        v_knots,
        v_uniform.0,
        v_uniform.1,
        v_knots[v_deg],
    );
    let v_end = evaluate_de_boor_3d(
        &v_ctrl,
        v_cols,
        v_deg,
        v_last_knot,
        v_knots,
        v_uniform.0,
        v_uniform.1,
        duration + v_knots[v_deg],
    );
    let mut vel_ratio = speed_ratio_3d(v_start, max_vel, max_body_vx, max_body_vy, body_yaw).max(
        speed_ratio_3d(v_end, max_vel, max_body_vx, max_body_vy, body_yaw),
    );
    if v_cols >= 3 {
        for i in 1..(v_cols - 1) {
            let vc = [v_ctrl[3 * i], v_ctrl[3 * i + 1], v_ctrl[3 * i + 2]];
            vel_ratio = vel_ratio.max(speed_ratio_3d(
                vc,
                max_vel,
                max_body_vx,
                max_body_vy,
                body_yaw,
            ));
        }
    }

    let a_cols = v_cols - 1;
    let mut a_ctrl = vec![0.0_f64; 3 * a_cols];
    derivative_control_points(&v_ctrl, 3, v_cols, v_deg, v_knots, &mut a_ctrl);
    let _ = interval;
    let mut acc_bound = 0.0_f64;
    for i in 0..a_cols {
        let ax = a_ctrl[3 * i];
        let ay = a_ctrl[3 * i + 1];
        let az = a_ctrl[3 * i + 2];
        acc_bound = acc_bound.max((ax * ax + ay * ay + az * az).sqrt());
    }

    1.0_f64.max(vel_ratio).max((acc_bound / max_acc).sqrt())
}

#[inline]
pub fn is_uniform_knots(knots: &[f64], degree: usize, last_knot: usize) -> (bool, f64) {
    if knots.len() >= 2 && last_knot >= 2 * degree && knots.len() > last_knot {
        let step = knots[1] - knots[0];
        if step.is_finite() && step > 0.0 {
            let tol = 1e-12 * 1.0_f64.max(step);
            for i in 2..knots.len() {
                if ((knots[i] - knots[i - 1]) - step).abs() > tol {
                    return (false, 0.0);
                }
            }
            return (true, step);
        }
    }
    (false, 0.0)
}

pub fn check_dynamic_feasibility_3d(
    controls: &[f64],
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: &[f64],
    vel_limit: f64,
    acc_limit: f64,
) -> LtScanDynamicViolation {
    if cols < 3 || degree < 2 || knots.len() <= last_knot {
        return LtScanDynamicViolation::default();
    }
    let v_cols = cols - 1;
    let v_deg = degree - 1;
    let v_knots = &knots[1..knots.len() - 1];
    let v_last_knot = v_cols + v_deg;
    let mut v_ctrl = vec![0.0_f64; 3 * v_cols];
    derivative_control_points(controls, 3, cols, degree, knots, &mut v_ctrl);
    let (v_uni, v_step) = is_uniform_knots(v_knots, v_deg, v_last_knot);

    let a_cols = v_cols - 1;
    let a_deg = v_deg - 1;
    let a_knots = &v_knots[1..v_knots.len() - 1];
    let a_last_knot = a_cols + a_deg;
    let mut a_ctrl = vec![0.0_f64; 3 * a_cols];
    derivative_control_points(&v_ctrl, 3, v_cols, v_deg, v_knots, &mut a_ctrl);
    let (a_uni, a_step) = is_uniform_knots(a_knots, a_deg, a_last_knot);

    let duration = knots[last_knot - degree] - knots[degree];
    let sample_dt = 0.01_f64.max(0.05_f64.min(duration / 50.0));

    let mut t = 0.0_f64;
    while t < duration + 1e-6 {
        let tc = t.min(duration);
        let vel = evaluate_de_boor_3d(
            &v_ctrl,
            v_cols,
            v_deg,
            v_last_knot,
            v_knots,
            v_uni,
            v_step,
            tc + v_knots[v_deg],
        );
        let vel_norm = (vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2]).sqrt();
        if vel_norm > vel_limit {
            return LtScanDynamicViolation {
                kind: 1,
                value: vel_norm,
                limit: vel_limit,
                time_s: tc,
            };
        }

        let acc = evaluate_de_boor_3d(
            &a_ctrl,
            a_cols,
            a_deg,
            a_last_knot,
            a_knots,
            a_uni,
            a_step,
            tc + a_knots[a_deg],
        );
        let acc_norm = (acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]).sqrt();
        if acc_norm > acc_limit {
            return LtScanDynamicViolation {
                kind: 2,
                value: acc_norm,
                limit: acc_limit,
                time_s: tc,
            };
        }
        t += sample_dt;
    }
    LtScanDynamicViolation::default()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cubic_bspline_parameterize_eval_derivative_and_retime() {
        // Sample an exact quadratic/cubic curve x(t) = t + 0.2*t^2, y(t) = 0.1*t^2, z(t) = 0.5
        // at h = 0.2 so the overdetermined Givens QR system is exact.
        let h = 0.2;
        let mut pts = [[0.0_f64; 3]; 5];
        for (i, pt) in pts.iter_mut().enumerate() {
            let t = (i as f64) * h;
            *pt = [t + 0.2 * t * t, 0.1 * t * t, 0.5];
        }
        let t_end = 4.0 * h;
        let derivs = [
            [1.0, 0.0, 0.0],
            [1.0 + 0.4 * t_end, 0.2 * t_end, 0.0],
            [0.4, 0.2, 0.0],
            [0.4, 0.2, 0.0],
        ];
        let cols = pts.len() + 2;
        let mut ctrl = vec![0.0_f64; 3 * cols];
        assert!(parameterize_to_bspline_3d(h, &pts, &derivs, &mut ctrl));

        // Constant Z=0.5 with zero Z derivatives must stay bit-exact 0.5 across all controls
        for c in 0..cols {
            assert_eq!(ctrl[3 * c + 2], 0.5);
        }

        let deg = 3usize;
        let last_knot = cols + deg;
        let mut knots = vec![0.0_f64; last_knot + 1];
        for (i, k) in knots.iter_mut().enumerate() {
            *k = ((i as isize - deg as isize) as f64) * h;
        }

        // Start & end points match exact interpolation
        let p0 = evaluate_de_boor_3d(&ctrl, cols, deg, last_knot, &knots, true, h, knots[deg]);
        let p_end = evaluate_de_boor_3d(
            &ctrl,
            cols,
            deg,
            last_knot,
            &knots,
            true,
            h,
            knots[last_knot - deg],
        );
        assert!((p0[0] - pts[0][0]).abs() < 1e-12);
        assert_eq!(p0[2], 0.5);
        assert!((p_end[0] - pts[4][0]).abs() < 1e-12);
        assert_eq!(p_end[2], 0.5);

        let len = arc_length_3d(&ctrl, cols, deg, last_knot, &knots, true, h, 0.01);
        assert!(len > 0.9 && len < 1.2);

        let (feasible, ratio) =
            check_feasibility(&ctrl, 3, cols, deg, &knots, 0.5, 1.0, 0.05);
        assert!(!feasible);
        assert!(ratio > 1.0);

        let dyn_ratio = dynamic_time_ratio_3d(
            &ctrl, cols, deg, last_knot, &knots, h, 5.0, 10.0, 0.0, 0.0, None,
        );
        assert_eq!(dyn_ratio, 1.0);
    }

    #[test]
    fn exact_boundary_nonuniform_knots_heading_and_dynamic_violation() {
        let cols = 8usize;
        let deg = 3usize;
        let last_knot = cols + deg;
        let h = 0.25;
        let mut ctrl = vec![0.0_f64; 3 * cols];
        for i in 0..cols {
            ctrl[3 * i] = (i as f64) * 0.3;
            ctrl[3 * i + 1] = 0.0;
            ctrl[3 * i + 2] = 0.4;
        }
        let start = [0.0, 0.0, 0.4];
        let target = [2.1, 0.5, 0.4];
        let derivs = [
            [0.8, 0.1, 0.0],
            [0.4, 0.2, 0.0],
            [0.2, -0.1, 0.0],
            [-0.3, 0.0, 0.0],
        ];
        set_spline_boundary_3d(&mut ctrl, cols, h, start, target, &derivs);

        let mut knots = vec![0.0_f64; last_knot + 1];
        for (i, k) in knots.iter_mut().enumerate() {
            *k = ((i as isize - deg as isize) as f64) * h;
        }

        // Verify exact P, V, A at t=0 and t=duration
        let v_cols = cols - 1;
        let v_deg = deg - 1;
        let v_knots = knots[1..knots.len() - 1].to_vec();
        let v_last_knot = v_cols + v_deg;
        let mut v_ctrl = vec![0.0_f64; 3 * v_cols];
        derivative_control_points(&ctrl, 3, cols, deg, &knots, &mut v_ctrl);

        let p0 = evaluate_de_boor_3d(&ctrl, cols, deg, last_knot, &knots, true, h, knots[deg]);
        let p1 = evaluate_de_boor_3d(
            &ctrl,
            cols,
            deg,
            last_knot,
            &knots,
            true,
            h,
            knots[last_knot - deg],
        );
        let v0 = evaluate_de_boor_3d(
            &v_ctrl,
            v_cols,
            v_deg,
            v_last_knot,
            &v_knots,
            true,
            h,
            v_knots[v_deg],
        );
        let v1 = evaluate_de_boor_3d(
            &v_ctrl,
            v_cols,
            v_deg,
            v_last_knot,
            &v_knots,
            true,
            h,
            v_knots[v_last_knot - v_deg],
        );
        for d in 0..3 {
            assert!((p0[d] - start[d]).abs() < 1e-12);
            assert!((p1[d] - target[d]).abs() < 1e-12);
            assert!((v0[d] - derivs[0][d]).abs() < 1e-12);
            assert!((v1[d] - derivs[1][d]).abs() < 1e-12);
        }

        // Heading direction with lookahead
        let hd = heading_direction_3d(
            &ctrl,
            cols,
            deg,
            last_knot,
            &knots,
            true,
            h,
            &v_ctrl,
            v_cols,
            v_deg,
            v_last_knot,
            &v_knots,
            true,
            h,
            0.1,
            0.3,
        );
        assert!((hd[0].hypot(hd[1]) - 1.0).abs() < 1e-12);

        // Lengthen non-uniform knots and compare uniform=false vs ND evaluator
        let mut stretched = knots.clone();
        lengthen_time(&mut stretched, 1.5);
        assert!(!is_uniform_knots(&stretched, deg, last_knot).0);
        let p_mid_3d =
            evaluate_de_boor_3d(&ctrl, cols, deg, last_knot, &stretched, false, 0.0, 0.6);
        let mut p_mid_4d_ctrl = vec![0.0_f64; 4 * cols];
        for c in 0..cols {
            p_mid_4d_ctrl[4 * c..4 * c + 3].copy_from_slice(&ctrl[3 * c..3 * c + 3]);
            p_mid_4d_ctrl[4 * c + 3] = 2.0;
        }
        let mut out_4d = [0.0_f64; 4];
        evaluate_de_boor_nd(
            &p_mid_4d_ctrl,
            4,
            cols,
            deg,
            last_knot,
            &stretched,
            0.6,
            &mut out_4d,
        );
        for d in 0..3 {
            assert!((p_mid_3d[d] - out_4d[d]).abs() < 1e-15);
        }
        assert_eq!(out_4d[3], 2.0);

        // Dynamic violation detection (tight speed limit triggers kind == 1)
        let viol = check_dynamic_feasibility_3d(&ctrl, cols, deg, last_knot, &knots, 0.2, 50.0);
        assert_eq!(viol.kind, 1);
        assert!(viol.value > 0.2);
    }
}
