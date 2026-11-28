use std::slice;

use crate::bspline::{self, LtScanBsplineView, LtScanDynamicViolation};
use crate::catch_c;

#[inline]
pub(crate) unsafe fn unpack_bspline<'a>(
    view: *const LtScanBsplineView,
) -> Option<(&'a LtScanBsplineView, &'a [f64], &'a [f64])> {
    let v = view.as_ref()?;
    if v.rows <= 0
        || v.cols <= 0
        || v.degree < 0
        || v.knots_len <= 0
        || v.controls.is_null()
        || v.knots.is_null()
    {
        return None;
    }
    let ctrl_len = (v.rows as usize).checked_mul(v.cols as usize)?;
    let controls = slice::from_raw_parts(v.controls, ctrl_len);
    let knots = slice::from_raw_parts(v.knots, v.knots_len as usize);
    Some((v, controls, knots))
}

#[no_mangle]
/// # Safety
/// `view` and `out_xyz` (3 `f64`s) must be valid pointers.
pub unsafe extern "C" fn lt_scan_bspline_eval_3d(
    view: *const LtScanBsplineView,
    u: f64,
    out_xyz: *mut f64,
) -> i32 {
    catch_c(-1, || {
        if out_xyz.is_null() {
            return -1;
        }
        let Some((v, controls, knots)) = unpack_bspline(view) else {
            return -1;
        };
        if v.rows != 3 || v.last_knot < v.degree || (v.last_knot as usize) >= knots.len() {
            return -1;
        }
        let res = bspline::evaluate_de_boor_3d(
            controls,
            v.cols as usize,
            v.degree as usize,
            v.last_knot as usize,
            knots,
            v.uniform_knots != 0,
            v.uniform_step,
            u,
        );
        *out_xyz = res[0];
        *out_xyz.add(1) = res[1];
        *out_xyz.add(2) = res[2];
        0
    })
}

#[no_mangle]
/// # Safety
/// `view` must be valid; `out_vec` must point to at least `out_cap` writable `f64`s.
pub unsafe extern "C" fn lt_scan_bspline_eval_nd(
    view: *const LtScanBsplineView,
    u: f64,
    out_vec: *mut f64,
    out_cap: usize,
) -> i32 {
    catch_c(-1, || {
        if out_vec.is_null() {
            return -1;
        }
        let Some((v, controls, knots)) = unpack_bspline(view) else {
            return -1;
        };
        let rows = v.rows as usize;
        if out_cap < rows || v.last_knot < v.degree || (v.last_knot as usize) >= knots.len() {
            return -1;
        }
        if rows == 3 && v.degree <= 3 {
            return lt_scan_bspline_eval_3d(view, u, out_vec);
        }
        let dst = slice::from_raw_parts_mut(out_vec, rows);
        bspline::evaluate_de_boor_nd(
            controls,
            rows,
            v.cols as usize,
            v.degree as usize,
            v.last_knot as usize,
            knots,
            u,
            dst,
        );
        0
    })
}

#[no_mangle]
/// # Safety
/// `view` must be valid; `out_controls` must point to `rows * (cols - 1)` writable `f64`s.
pub unsafe extern "C" fn lt_scan_bspline_derivative_ctrl_pts(
    view: *const LtScanBsplineView,
    out_controls: *mut f64,
    out_cap: usize,
) -> i32 {
    catch_c(-1, || {
        if out_controls.is_null() {
            return -1;
        }
        let Some((v, controls, knots)) = unpack_bspline(view) else {
            return -1;
        };
        if v.cols <= 1 {
            return -1;
        }
        let rows = v.rows as usize;
        let out_cols = (v.cols - 1) as usize;
        let Some(needed) = rows.checked_mul(out_cols) else {
            return -1;
        };
        if out_cap < needed || knots.len() <= out_cols + (v.degree as usize) {
            return -1;
        }
        let dst = slice::from_raw_parts_mut(out_controls, needed);
        bspline::derivative_control_points(
            controls,
            rows,
            v.cols as usize,
            v.degree as usize,
            knots,
            dst,
        );
        0
    })
}

#[no_mangle]
/// # Safety
/// `pos_view`, `vel_view`, and `out_dir` (3 `f64`s) must be valid pointers.
pub unsafe extern "C" fn lt_scan_bspline_heading_direction(
    pos_view: *const LtScanBsplineView,
    vel_view: *const LtScanBsplineView,
    time: f64,
    lookahead_s: f64,
    out_dir: *mut f64,
) -> i32 {
    catch_c(-1, || {
        if out_dir.is_null() {
            return -1;
        }
        let (Some((pv, p_ctrl, p_knots)), Some((vv, v_ctrl, v_knots))) =
            (unpack_bspline(pos_view), unpack_bspline(vel_view))
        else {
            return -1;
        };
        if pv.rows != 3 || vv.rows != 3 {
            return -1;
        }
        let dir = bspline::heading_direction_3d(
            p_ctrl,
            pv.cols as usize,
            pv.degree as usize,
            pv.last_knot as usize,
            p_knots,
            pv.uniform_knots != 0,
            pv.uniform_step,
            v_ctrl,
            vv.cols as usize,
            vv.degree as usize,
            vv.last_knot as usize,
            v_knots,
            vv.uniform_knots != 0,
            vv.uniform_step,
            time,
            lookahead_s,
        );
        *out_dir = dir[0];
        *out_dir.add(1) = dir[1];
        *out_dir.add(2) = dir[2];
        0
    })
}

#[no_mangle]
/// # Safety
/// `view` and `ratio_out` must be valid pointers.
pub unsafe extern "C" fn lt_scan_bspline_check_feasibility(
    view: *const LtScanBsplineView,
    velocity_limit: f64,
    acceleration_limit: f64,
    feasibility_tolerance: f64,
    ratio_out: *mut f64,
) -> i32 {
    catch_c(0, || {
        if ratio_out.is_null() {
            return 0;
        }
        let Some((v, controls, knots)) = unpack_bspline(view) else {
            return 0;
        };
        let (feasible, ratio) = bspline::check_feasibility(
            controls,
            v.rows as usize,
            v.cols as usize,
            v.degree as usize,
            knots,
            velocity_limit,
            acceleration_limit,
            feasibility_tolerance,
        );
        *ratio_out = ratio;
        i32::from(feasible)
    })
}

#[no_mangle]
/// # Safety
/// `knots_inout` must point to `knots_len` mutable `f64`s.
pub unsafe extern "C" fn lt_scan_bspline_lengthen_time(
    knots_inout: *mut f64,
    knots_len: usize,
    ratio: f64,
) -> i32 {
    catch_c(-1, || {
        if knots_inout.is_null() || knots_len == 0 {
            return -1;
        }
        let knots = slice::from_raw_parts_mut(knots_inout, knots_len);
        bspline::lengthen_time(knots, ratio);
        0
    })
}

#[no_mangle]
/// # Safety
/// `points_xyz` must point to `point_count * 3` `f64`s; `start_end_deriv_xyz` to 12 `f64`s;
/// `controls_out` to `(point_count + 2) * 3` writable `f64`s.
pub unsafe extern "C" fn lt_scan_bspline_parameterize_3d(
    interval: f64,
    points_xyz: *const f64,
    point_count: usize,
    start_end_deriv_xyz: *const f64,
    controls_out: *mut f64,
    controls_cap: usize,
) -> i32 {
    catch_c(-1, || {
        if points_xyz.is_null()
            || start_end_deriv_xyz.is_null()
            || controls_out.is_null()
            || point_count <= 3
        {
            return -1;
        }
        let Some(needed) = point_count.checked_add(2).and_then(|c| c.checked_mul(3)) else {
            return -1;
        };
        if controls_cap < needed {
            return -2;
        }
        let Some(raw_len) = point_count.checked_mul(3) else {
            return -1;
        };
        let raw_pts = slice::from_raw_parts(points_xyz, raw_len);
        let mut pts = Vec::with_capacity(point_count);
        for i in 0..point_count {
            pts.push([raw_pts[3 * i], raw_pts[3 * i + 1], raw_pts[3 * i + 2]]);
        }
        let d = slice::from_raw_parts(start_end_deriv_xyz, 12);
        let derivs = [
            [d[0], d[1], d[2]],
            [d[3], d[4], d[5]],
            [d[6], d[7], d[8]],
            [d[9], d[10], d[11]],
        ];
        let dst = slice::from_raw_parts_mut(controls_out, needed);
        if bspline::parameterize_to_bspline_3d(interval, &pts, &derivs, dst) {
            0
        } else {
            -1
        }
    })
}

#[no_mangle]
/// # Safety
/// `view` must be a valid pointer to a 3D `LtScanBsplineView`.
pub unsafe extern "C" fn lt_scan_bspline_length_3d(
    view: *const LtScanBsplineView,
    resolution: f64,
) -> f64 {
    catch_c(0.0, || {
        let Some((v, controls, knots)) = unpack_bspline(view) else {
            return 0.0;
        };
        if v.rows != 3 || v.degree > 3 {
            return 0.0;
        }
        bspline::arc_length_3d(
            controls,
            v.cols as usize,
            v.degree as usize,
            v.last_knot as usize,
            knots,
            v.uniform_knots != 0,
            v.uniform_step,
            resolution,
        )
    })
}

#[no_mangle]
/// # Safety
/// `controls_inout` (`3 * cols` `f64`s), `start_xyz` (3), `target_xyz` (3), and
/// `derivs_xyz` (12) must be valid pointers.
pub unsafe extern "C" fn lt_scan_bspline_set_boundary_3d(
    controls_inout: *mut f64,
    cols: usize,
    interval: f64,
    start_xyz: *const f64,
    target_xyz: *const f64,
    derivs_xyz: *const f64,
) -> i32 {
    catch_c(-1, || {
        if controls_inout.is_null()
            || start_xyz.is_null()
            || target_xyz.is_null()
            || derivs_xyz.is_null()
            || cols < 3
        {
            return -1;
        }
        let Some(total) = cols.checked_mul(3) else {
            return -1;
        };
        let ctrl = slice::from_raw_parts_mut(controls_inout, total);
        let s = [*start_xyz, *start_xyz.add(1), *start_xyz.add(2)];
        let t = [*target_xyz, *target_xyz.add(1), *target_xyz.add(2)];
        let d = slice::from_raw_parts(derivs_xyz, 12);
        let derivs = [
            [d[0], d[1], d[2]],
            [d[3], d[4], d[5]],
            [d[6], d[7], d[8]],
            [d[9], d[10], d[11]],
        ];
        bspline::set_spline_boundary_3d(ctrl, cols, interval, s, t, &derivs);
        0
    })
}

#[no_mangle]
/// # Safety
/// `view` must be a valid pointer to a 3D `LtScanBsplineView`.
pub unsafe extern "C" fn lt_scan_bspline_dynamic_time_ratio_3d(
    view: *const LtScanBsplineView,
    max_vel: f64,
    max_acc: f64,
    max_body_vx: f64,
    max_body_vy: f64,
    has_body_yaw: u8,
    body_yaw: f64,
) -> f64 {
    catch_c(1.0, || {
        let Some((v, controls, knots)) = unpack_bspline(view) else {
            return 1.0;
        };
        if v.rows != 3 {
            return 1.0;
        }
        bspline::dynamic_time_ratio_3d(
            controls,
            v.cols as usize,
            v.degree as usize,
            v.last_knot as usize,
            knots,
            v.interval,
            max_vel,
            max_acc,
            max_body_vx,
            max_body_vy,
            if has_body_yaw != 0 {
                Some(body_yaw)
            } else {
                None
            },
        )
    })
}

#[no_mangle]
/// # Safety
/// `view` and `violation_out` must be valid pointers.
pub unsafe extern "C" fn lt_scan_bspline_check_dynamic_feasibility_3d(
    view: *const LtScanBsplineView,
    vel_limit: f64,
    acc_limit: f64,
    violation_out: *mut LtScanDynamicViolation,
) -> i32 {
    catch_c(0, || {
        let Some((v, controls, knots)) = unpack_bspline(view) else {
            return 0;
        };
        if v.rows != 3 {
            return 0;
        }
        let res = bspline::check_dynamic_feasibility_3d(
            controls,
            v.cols as usize,
            v.degree as usize,
            v.last_knot as usize,
            knots,
            vel_limit,
            acc_limit,
        );
        if !violation_out.is_null() {
            *violation_out = res;
        }
        i32::from(res.kind == 0)
    })
}
