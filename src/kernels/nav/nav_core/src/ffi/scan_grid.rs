use std::slice;
use std::sync::Arc;

use crate::bspline::LtScanBsplineView;
use crate::catch_c;
use crate::ffi::bspline::unpack_bspline;
use crate::scan_grid::{
    LtScanBodyConfig, LtScanBsplineCheckResult, LtScanClearanceDeparture, LtScanClearanceSample,
    LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanBody, ScanBspline3d, ScanGrid,
    ScanGridView, LT_SCAN_TRAJ_HIT_INVALID,
};

pub struct LtScanGridHandle {
    pub(crate) grid: ScanGrid,
    inflated_bits: *const u8,
    inflated_bytes: usize,
    measured_bits: *const u8,
    measured_bytes: usize,
}

impl LtScanGridHandle {
    #[inline]
    pub(crate) unsafe fn view(&self) -> ScanGridView<'_> {
        let inflated: &[u8] = if self.inflated_bits.is_null() || self.inflated_bytes == 0 {
            &[]
        } else {
            slice::from_raw_parts(self.inflated_bits, self.inflated_bytes)
        };
        let measured: &[u8] = if self.measured_bits.is_null() || self.measured_bytes == 0 {
            &[]
        } else {
            slice::from_raw_parts(self.measured_bits, self.measured_bytes)
        };
        self.grid.view(ScanBitmaps { inflated, measured })
    }
}

#[no_mangle]
/// # Safety
/// `config` must be a valid pointer to `LtScanGridConfig`; `body_config` may be null.
/// Bitmap pointers inside `config` must remain valid for the lifetime of the returned handle.
pub unsafe extern "C" fn lt_scan_grid_create_with_body(
    config: *const LtScanGridConfig,
    body_config: *const LtScanBodyConfig,
) -> *mut LtScanGridHandle {
    catch_c(std::ptr::null_mut(), || {
        let Some(cfg) = config.as_ref() else {
            return std::ptr::null_mut();
        };
        if (cfg.body_headings_count > 0 && cfg.body_headings.is_null())
            || (cfg.no_go_count > 0 && cfg.no_go_boxes.is_null())
            || (cfg.prediction_count > 0 && cfg.predictions.is_null())
            || (cfg.inflated_bytes > 0 && cfg.inflated_bits.is_null())
            || (cfg.measured_bytes > 0 && cfg.measured_bits.is_null())
        {
            return std::ptr::null_mut();
        }
        let headings = if cfg.body_headings_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(cfg.body_headings, cfg.body_headings_count)
        };
        let no_go = if cfg.no_go_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(cfg.no_go_boxes, cfg.no_go_count)
        };
        let preds = if cfg.prediction_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(cfg.predictions, cfg.prediction_count)
        };
        let (body_opt, terrain_opt) = if let Some(bcfg) = body_config.as_ref() {
            if bcfg.part_count == 0 || bcfg.parts.is_null() {
                return std::ptr::null_mut();
            }
            let parts = slice::from_raw_parts(bcfg.parts, bcfg.part_count);
            let Some(scan_body) =
                ScanBody::new(parts.to_vec(), bcfg.margin_m, bcfg.horizontal_margin_m)
            else {
                return std::ptr::null_mut();
            };
            let terrain = bcfg
                .terrain_handle
                .as_ref()
                .map(|th| Arc::clone(&th.terrain));
            (Some(scan_body), terrain)
        } else {
            (None, None)
        };
        let grid = ScanGrid::from_parts(
            cfg,
            headings.to_vec(),
            no_go.to_vec(),
            preds.to_vec(),
            body_opt,
            terrain_opt,
        );
        Box::into_raw(Box::new(LtScanGridHandle {
            grid,
            inflated_bits: cfg.inflated_bits,
            inflated_bytes: cfg.inflated_bytes,
            measured_bits: cfg.measured_bits,
            measured_bytes: cfg.measured_bytes,
        }))
    })
}

#[no_mangle]
/// # Safety
/// `config` must be a valid pointer to `LtScanGridConfig`; bitmap pointers inside `config`
/// must remain valid for the lifetime of the returned `LtScanGridHandle`.
pub unsafe extern "C" fn lt_scan_grid_create(
    config: *const LtScanGridConfig,
) -> *mut LtScanGridHandle {
    lt_scan_grid_create_with_body(config, std::ptr::null())
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer returned by `lt_scan_grid_create*`/`lt_scan_grid_clone`.
pub unsafe extern "C" fn lt_scan_grid_clone(
    handle: *const LtScanGridHandle,
) -> *mut LtScanGridHandle {
    catch_c(std::ptr::null_mut(), || {
        let Some(src) = handle.as_ref() else {
            return std::ptr::null_mut();
        };
        Box::into_raw(Box::new(LtScanGridHandle {
            grid: src.grid.clone(),
            inflated_bits: src.inflated_bits,
            inflated_bytes: src.inflated_bytes,
            measured_bits: src.measured_bits,
            measured_bytes: src.measured_bytes,
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a pointer previously returned by `lt_scan_grid_create*`/`lt_scan_grid_clone`.
pub unsafe extern "C" fn lt_scan_grid_destroy(handle: *mut LtScanGridHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid mutable pointer, `robot_pos` must point to 3 readable `f64`s,
/// and `predictions` must be readable for `prediction_count` elements when `prediction_count > 0`.
pub unsafe extern "C" fn lt_scan_grid_update_dynamic_state(
    handle: *mut LtScanGridHandle,
    robot_pos: *const f64,
    robot_yaw: f64,
    allow_boundary_departure: u8,
    prediction_age_s: f64,
    prediction_horizon_s: f64,
    predictions: *const LtScanPrediction,
    prediction_count: usize,
) -> i32 {
    catch_c(-1, || {
        let Some(h) = handle.as_mut() else {
            return -1;
        };
        if robot_pos.is_null() || (prediction_count > 0 && predictions.is_null()) {
            return -1;
        }
        let pos = [*robot_pos, *robot_pos.add(1), *robot_pos.add(2)];
        let preds = if prediction_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(predictions, prediction_count)
        };
        h.grid.update_dynamic_state(
            pos,
            robot_yaw,
            allow_boundary_departure != 0,
            prediction_age_s,
            prediction_horizon_s,
            preds,
        );
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer; `center` must point to 3 readable `f64`s.
pub unsafe extern "C" fn lt_scan_grid_cylinder_occupancy(
    handle: *const LtScanGridHandle,
    center: *const f64,
    yaw: f64,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), false) = (handle.as_ref(), center.is_null()) else {
            return -1;
        };
        let c = [*center, *center.add(1), *center.add(2)];
        h.view().cylinder_occupancy(c, yaw)
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer; `center` must point to 3 readable `f64`s.
pub unsafe extern "C" fn lt_scan_grid_inflated_occupancy(
    handle: *const LtScanGridHandle,
    center: *const f64,
    yaw: f64,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), false) = (handle.as_ref(), center.is_null()) else {
            return -1;
        };
        let c = [*center, *center.add(1), *center.add(2)];
        h.view().inflated_occupancy(c, yaw)
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `start`, and `end` must be valid pointers (`start`/`end` 3 `f64`s each).
pub unsafe extern "C" fn lt_scan_grid_segment_inflated_occupancy(
    handle: *const LtScanGridHandle,
    start: *const f64,
    start_yaw: f64,
    end: *const f64,
    end_yaw: f64,
) -> i32 {
    catch_c(-1, || {
        let Some(h) = handle.as_ref() else {
            return -1;
        };
        if start.is_null() || end.is_null() {
            return -1;
        }
        let s = [*start, *start.add(1), *start.add(2)];
        let e = [*end, *end.add(1), *end.add(2)];
        h.view().segment_inflated_occupancy(s, start_yaw, e, end_yaw)
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `start`, and `end` must be valid pointers (`start`/`end` 3 `f64`s each).
pub unsafe extern "C" fn lt_scan_grid_inflate_occupancy_segment(
    handle: *const LtScanGridHandle,
    start: *const f64,
    start_yaw: f64,
    end: *const f64,
    end_yaw: f64,
) -> i32 {
    catch_c(-1, || {
        let Some(h) = handle.as_ref() else {
            return -1;
        };
        if start.is_null() || end.is_null() {
            return -1;
        }
        let s = [*start, *start.add(1), *start.add(2)];
        let e = [*end, *end.add(1), *end.add(2)];
        h.view().inflate_occupancy_segment(s, start_yaw, e, end_yaw)
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `start`, and `end` must be valid pointers (`start`/`end` 3 `f64`s each).
pub unsafe extern "C" fn lt_scan_grid_prediction_intersects(
    handle: *const LtScanGridHandle,
    start: *const f64,
    start_yaw: f64,
    end: *const f64,
    end_yaw: f64,
) -> i32 {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        if start.is_null() || end.is_null() {
            return 0;
        }
        let s = [*start, *start.add(1), *start.add(2)];
        let e = [*end, *end.add(1), *end.add(2)];
        i32::from(h.view().prediction_intersects(s, start_yaw, e, end_yaw))
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `center` must be valid pointers; `hits_out` must point to at least 4
/// writable `LtScanClearanceSample` structs.
pub unsafe extern "C" fn lt_scan_grid_measured_clearance_hits(
    handle: *const LtScanGridHandle,
    center: *const f64,
    yaw: f64,
    clearance_m: f64,
    hits_out: *mut LtScanClearanceSample,
) -> i32 {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        if center.is_null() || hits_out.is_null() {
            return 0;
        }
        let c = [*center, *center.add(1), *center.add(2)];
        let mut local_hits = [LtScanClearanceSample::default(); 4];
        let n = h
            .view()
            .measured_clearance_hits(c, yaw, clearance_m, &mut local_hits);
        if n > 0 {
            slice::from_raw_parts_mut(hits_out, n as usize)
                .copy_from_slice(&local_hits[..n as usize]);
        }
        n
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `position`, and `departure_out` must be valid pointers.
pub unsafe extern "C" fn lt_scan_grid_begin_clearance_departure(
    handle: *const LtScanGridHandle,
    position: *const f64,
    yaw: f64,
    start_ahead_s: f64,
    check_predictions: u8,
    has_preview_yaw: u8,
    preview_yaw: f64,
    departure_out: *mut LtScanClearanceDeparture,
) -> i32 {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        if position.is_null() || departure_out.is_null() {
            return 0;
        }
        let p = [*position, *position.add(1), *position.add(2)];
        let pyaw = if has_preview_yaw != 0 {
            Some(preview_yaw)
        } else {
            None
        };
        match h.view().begin_clearance_departure(
            p,
            yaw,
            start_ahead_s,
            check_predictions != 0,
            pyaw,
        ) {
            Some(dep) => {
                *departure_out = dep;
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `departure_inout`, `start`, and `end` must be valid pointers.
pub unsafe extern "C" fn lt_scan_grid_clearance_departure_step(
    handle: *const LtScanGridHandle,
    departure_inout: *mut LtScanClearanceDeparture,
    start: *const f64,
    start_yaw: f64,
    end: *const f64,
    end_yaw: f64,
    start_ahead_s: f64,
    end_ahead_s: f64,
    check_predictions: u8,
) -> i32 {
    catch_c(0, || {
        let (Some(h), Some(dep)) = (handle.as_ref(), departure_inout.as_mut()) else {
            return 0;
        };
        if start.is_null() || end.is_null() {
            return 0;
        }
        let s = [*start, *start.add(1), *start.add(2)];
        let e = [*end, *end.add(1), *end.add(2)];
        i32::from(h.view().clearance_departure_step(
            dep,
            s,
            start_yaw,
            e,
            end_yaw,
            start_ahead_s,
            end_ahead_s,
            check_predictions != 0,
        ))
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `departure_inout`, `start`, and `end` must be valid pointers.
pub unsafe extern "C" fn lt_scan_grid_apply_clearance_departure(
    handle: *const LtScanGridHandle,
    state: i32,
    departure_inout: *mut LtScanClearanceDeparture,
    start: *const f64,
    start_yaw: f64,
    end: *const f64,
    end_yaw: f64,
    start_ahead_s: f64,
    end_ahead_s: f64,
    check_predictions: u8,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(dep)) = (handle.as_ref(), departure_inout.as_mut()) else {
            return -1;
        };
        if start.is_null() || end.is_null() {
            return -1;
        }
        let s = [*start, *start.add(1), *start.add(2)];
        let e = [*end, *end.add(1), *end.add(2)];
        h.view().apply_clearance_departure(
            state,
            dep,
            s,
            start_yaw,
            e,
            end_yaw,
            start_ahead_s,
            end_ahead_s,
            check_predictions != 0,
        )
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `start`, `velocity`, `end`, `end_velocity` must be valid pointers (3 `f64`s each).
/// `prev_heading_inout` / `has_prev_heading_inout` and `departure_inout` may be null.
pub unsafe extern "C" fn lt_scan_grid_trajectory_occupancy(
    handle: *const LtScanGridHandle,
    start: *const f64,
    velocity: *const f64,
    end: *const f64,
    end_velocity: *const f64,
    start_ahead_s: f64,
    end_ahead_s: f64,
    check_predictions: u8,
    prev_heading_inout: *mut f64,
    has_prev_heading_inout: *mut u8,
    departure_inout: *mut LtScanClearanceDeparture,
) -> i32 {
    catch_c(-1, || {
        let Some(h) = handle.as_ref() else {
            return -1;
        };
        if start.is_null() || velocity.is_null() || end.is_null() || end_velocity.is_null() {
            return -1;
        }
        let s = [*start, *start.add(1), *start.add(2)];
        let v = [*velocity, *velocity.add(1), *velocity.add(2)];
        let e = [*end, *end.add(1), *end.add(2)];
        let ev = [*end_velocity, *end_velocity.add(1), *end_velocity.add(2)];

        let use_prev = !prev_heading_inout.is_null() && !has_prev_heading_inout.is_null();
        let mut prev_opt: Option<f64> = if use_prev && *has_prev_heading_inout != 0 {
            Some(*prev_heading_inout)
        } else {
            None
        };

        let rc = h.view().trajectory_occupancy(
            s,
            v,
            e,
            ev,
            start_ahead_s,
            end_ahead_s,
            check_predictions != 0,
            if use_prev { Some(&mut prev_opt) } else { None },
            departure_inout.as_mut(),
        );

        if use_prev {
            if let Some(val) = prev_opt {
                *has_prev_heading_inout = 1;
                *prev_heading_inout = val;
            } else {
                *has_prev_heading_inout = 0;
            }
        }
        rc
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `start`, `velocity`, `end`, `end_velocity` must be valid pointers (3 `f64`s each).
/// `prev_heading_inout` / `has_prev_heading_inout` and `departure_inout` may be null.
pub unsafe extern "C" fn lt_scan_grid_upstream_trajectory_occupancy(
    handle: *const LtScanGridHandle,
    start: *const f64,
    velocity: *const f64,
    end: *const f64,
    end_velocity: *const f64,
    start_ahead_s: f64,
    end_ahead_s: f64,
    prev_heading_inout: *mut f64,
    has_prev_heading_inout: *mut u8,
    departure_inout: *mut LtScanClearanceDeparture,
) -> i32 {
    catch_c(-1, || {
        let Some(h) = handle.as_ref() else {
            return -1;
        };
        if start.is_null() || velocity.is_null() || end.is_null() || end_velocity.is_null() {
            return -1;
        }
        let s = [*start, *start.add(1), *start.add(2)];
        let v = [*velocity, *velocity.add(1), *velocity.add(2)];
        let e = [*end, *end.add(1), *end.add(2)];
        let ev = [*end_velocity, *end_velocity.add(1), *end_velocity.add(2)];

        let use_prev = !prev_heading_inout.is_null() && !has_prev_heading_inout.is_null();
        let mut prev_opt: Option<f64> = if use_prev && *has_prev_heading_inout != 0 {
            Some(*prev_heading_inout)
        } else {
            None
        };

        let rc = h.view().upstream_trajectory_occupancy(
            s,
            v,
            e,
            ev,
            start_ahead_s,
            end_ahead_s,
            if use_prev { Some(&mut prev_opt) } else { None },
            departure_inout.as_mut(),
        );

        if use_prev {
            if let Some(val) = prev_opt {
                *has_prev_heading_inout = 1;
                *prev_heading_inout = val;
            } else {
                *has_prev_heading_inout = 0;
            }
        }
        rc
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `start`, `velocity`, `end`, `end_velocity` must be valid pointers (3 `f64`s each).
pub unsafe extern "C" fn lt_scan_grid_trajectory_prediction_intersects(
    handle: *const LtScanGridHandle,
    start: *const f64,
    velocity: *const f64,
    end: *const f64,
    end_velocity: *const f64,
    start_ahead_s: f64,
    end_ahead_s: f64,
    prev_heading_inout: *mut f64,
    has_prev_heading_inout: *mut u8,
) -> i32 {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        if start.is_null() || velocity.is_null() || end.is_null() || end_velocity.is_null() {
            return 0;
        }
        let s = [*start, *start.add(1), *start.add(2)];
        let v = [*velocity, *velocity.add(1), *velocity.add(2)];
        let e = [*end, *end.add(1), *end.add(2)];
        let ev = [*end_velocity, *end_velocity.add(1), *end_velocity.add(2)];

        let use_prev = !prev_heading_inout.is_null() && !has_prev_heading_inout.is_null();
        let mut prev_opt: Option<f64> = if use_prev && *has_prev_heading_inout != 0 {
            Some(*prev_heading_inout)
        } else {
            None
        };

        let hit = h.view().trajectory_prediction_intersects(
            s,
            v,
            e,
            ev,
            start_ahead_s,
            end_ahead_s,
            if use_prev { Some(&mut prev_opt) } else { None },
        );

        if use_prev {
            if let Some(val) = prev_opt {
                *has_prev_heading_inout = 1;
                *prev_heading_inout = val;
            } else {
                *has_prev_heading_inout = 0;
            }
        }
        i32::from(hit)
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `start_pos`, and `end` must be valid pointers (3 `f64`s each).
pub unsafe extern "C" fn lt_scan_grid_boundary_departure_free(
    handle: *const LtScanGridHandle,
    start_pos: *const f64,
    start_yaw: f64,
    end: *const f64,
) -> i32 {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        if start_pos.is_null() || end.is_null() {
            return 0;
        }
        let sp = [*start_pos, *start_pos.add(1), *start_pos.add(2)];
        let ep = [*end, *end.add(1), *end.add(2)];
        i32::from(h.view().boundary_departure_free(sp, start_yaw, ep))
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `body_pos` (3 `f64`s) must be valid pointers.
pub unsafe extern "C" fn lt_scan_grid_braking_occupancy(
    handle: *const LtScanGridHandle,
    body_pos: *const f64,
    body_yaw: f64,
    vx: f64,
    vy: f64,
    wz: f64,
    reaction_s: f64,
    linear_decel: f64,
    yaw_decel: f64,
) -> i32 {
    catch_c(-1, || {
        let Some(h) = handle.as_ref() else {
            return -1;
        };
        if body_pos.is_null() {
            return -1;
        }
        let bp = [*body_pos, *body_pos.add(1), *body_pos.add(2)];
        h.view().braking_occupancy(
            bp,
            body_yaw,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `body_pos` (3 `f64`s) must be valid pointers.
pub unsafe extern "C" fn lt_scan_grid_braking_scale(
    handle: *const LtScanGridHandle,
    body_pos: *const f64,
    body_yaw: f64,
    vx: f64,
    vy: f64,
    wz: f64,
    reaction_s: f64,
    linear_decel: f64,
    yaw_decel: f64,
) -> f64 {
    catch_c(0.0, || {
        let Some(h) = handle.as_ref() else {
            return 0.0;
        };
        if body_pos.is_null() {
            return 0.0;
        }
        let bp = [*body_pos, *body_pos.add(1), *body_pos.add(2)];
        h.view().braking_scale(
            bp,
            body_yaw,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
        )
    })
}

#[inline]
unsafe fn unpack_bspline_3d<'a>(view: *const LtScanBsplineView) -> Option<ScanBspline3d<'a>> {
    let (v, controls, knots) = unpack_bspline(view)?;
    if v.rows != 3 || v.last_knot < v.degree || (v.last_knot as usize) >= knots.len() {
        return None;
    }
    Some(ScanBspline3d {
        controls,
        cols: v.cols as usize,
        degree: v.degree as usize,
        last_knot: v.last_knot as usize,
        knots,
        uniform_knots: v.uniform_knots != 0,
        uniform_step: v.uniform_step,
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `pos_view`, and `vel_view` must be valid pointers.
/// `departure_inout` and `result_out` may be null.
pub unsafe extern "C" fn lt_scan_grid_check_bspline_trajectory(
    handle: *const LtScanGridHandle,
    pos_view: *const LtScanBsplineView,
    vel_view: *const LtScanBsplineView,
    start_time: f64,
    end_time: f64,
    dt: f64,
    two_thirds_time: f64,
    check_two_thirds_stop: u8,
    check_predictions: u8,
    dynamic_emergency_horizon_s: f64,
    departure_inout: *mut LtScanClearanceDeparture,
    result_out: *mut LtScanBsplineCheckResult,
) -> i32 {
    catch_c(LT_SCAN_TRAJ_HIT_INVALID, || {
        let invalid = LtScanBsplineCheckResult {
            hit_kind: LT_SCAN_TRAJ_HIT_INVALID,
            hit_time_s: 0.0,
            hit_static_checked: 0,
        };
        let (Some(h), Some(pos_traj), Some(vel_traj)) = (
            handle.as_ref(),
            unpack_bspline_3d(pos_view),
            unpack_bspline_3d(vel_view),
        ) else {
            if let Some(out) = result_out.as_mut() {
                *out = invalid;
            }
            return LT_SCAN_TRAJ_HIT_INVALID;
        };
        let res = h.view().check_bspline_trajectory(
            pos_traj,
            vel_traj,
            start_time,
            end_time,
            dt,
            two_thirds_time,
            check_two_thirds_stop != 0,
            check_predictions != 0,
            dynamic_emergency_horizon_s,
            departure_inout.as_mut(),
        );
        if let Some(out) = result_out.as_mut() {
            *out = res;
        }
        res.hit_kind
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `pos_view`, and `vel_view` must be valid pointers.
pub unsafe extern "C" fn lt_scan_grid_bspline_prediction_intersects(
    handle: *const LtScanGridHandle,
    pos_view: *const LtScanBsplineView,
    vel_view: *const LtScanBsplineView,
    start_time: f64,
    end_time: f64,
    dt: f64,
) -> i32 {
    catch_c(0, || {
        let (Some(h), Some(pos_traj), Some(vel_traj)) = (
            handle.as_ref(),
            unpack_bspline_3d(pos_view),
            unpack_bspline_3d(vel_view),
        ) else {
            return 0;
        };
        i32::from(
            h.view()
                .bspline_prediction_intersects(pos_traj, vel_traj, start_time, end_time, dt),
        )
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `pos` (3 `f64`s) must be valid pointers.
pub unsafe extern "C" fn lt_scan_grid_turn_clear(
    handle: *const LtScanGridHandle,
    pos: *const f64,
    yaw: f64,
    target_yaw: f64,
) -> i32 {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        if pos.is_null() {
            return 0;
        }
        let p = [*pos, *pos.add(1), *pos.add(2)];
        i32::from(h.view().turn_clear(p, yaw, target_yaw))
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `pos` (3 `f64`s) must be valid pointers.
pub unsafe extern "C" fn lt_scan_grid_pose_clear(
    handle: *const LtScanGridHandle,
    pos: *const f64,
    yaw: f64,
) -> i32 {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        if pos.is_null() {
            return 0;
        }
        let p = [*pos, *pos.add(1), *pos.add(2)];
        i32::from(h.view().pose_clear(p, yaw))
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `pos` (3 `f64`s), and `target_pos` (3 `f64`s) must be valid pointers.
pub unsafe extern "C" fn lt_scan_grid_escape_clear(
    handle: *const LtScanGridHandle,
    pos: *const f64,
    yaw: f64,
    target_pos: *const f64,
) -> i32 {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        if pos.is_null() || target_pos.is_null() {
            return 0;
        }
        let p = [*pos, *pos.add(1), *pos.add(2)];
        let t = [*target_pos, *target_pos.add(1), *target_pos.add(2)];
        i32::from(h.view().escape_clear(p, yaw, t))
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `robot_pos` (3 `f64`s), `out_center` (3 `f64`s), and `out_radius_m` must be valid.
/// When `point_count > 0`, `route_xyz` must point to `3 * point_count` readable `f64`s.
pub unsafe extern "C" fn lt_scan_grid_blocked_reference_span(
    handle: *const LtScanGridHandle,
    robot_pos: *const f64,
    route_xyz: *const f64,
    point_count: usize,
    voxel_resolution: f64,
    out_center: *mut f64,
    out_radius_m: *mut f64,
) -> i32 {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        if robot_pos.is_null()
            || out_center.is_null()
            || out_radius_m.is_null()
            || (point_count > 0 && route_xyz.is_null())
        {
            return 0;
        }
        let Some(float_len) = point_count.checked_mul(3) else {
            return 0;
        };
        let route = if float_len == 0 {
            &[]
        } else {
            slice::from_raw_parts(route_xyz, float_len)
        };
        let rpos = [*robot_pos, *robot_pos.add(1), *robot_pos.add(2)];
        if let Some((center, radius)) =
            h.view()
                .blocked_reference_span(rpos, route, voxel_resolution)
        {
            *out_center = center[0];
            *out_center.add(1) = center[1];
            *out_center.add(2) = center[2];
            *out_radius_m = radius;
            1
        } else {
            0
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scan_grid::{LT_SCAN_TRAJ_HIT_CLEAR, LT_SCAN_TRAJ_HIT_DYNAMIC};

    #[test]
    fn ffi_update_dynamic_state_and_batch_bspline_null_and_roundtrip() {
        unsafe {
            assert_eq!(
                lt_scan_grid_update_dynamic_state(
                    std::ptr::null_mut(),
                    std::ptr::null(),
                    0.0,
                    1,
                    0.0,
                    1.0,
                    std::ptr::null(),
                    0,
                ),
                -1
            );
            let mut res = LtScanBsplineCheckResult::default();
            assert_eq!(
                lt_scan_grid_check_bspline_trajectory(
                    std::ptr::null(),
                    std::ptr::null(),
                    std::ptr::null(),
                    0.0,
                    1.0,
                    0.01,
                    0.0,
                    0,
                    1,
                    1.0,
                    std::ptr::null_mut(),
                    &mut res,
                ),
                LT_SCAN_TRAJ_HIT_INVALID
            );
            assert_eq!(res.hit_kind, LT_SCAN_TRAJ_HIT_INVALID);
            assert_eq!(
                lt_scan_grid_bspline_prediction_intersects(
                    std::ptr::null(),
                    std::ptr::null(),
                    std::ptr::null(),
                    0.0,
                    1.0,
                    0.01,
                ),
                0
            );

            let (sx, sy, sz) = (40usize, 40usize, 20usize);
            let bytes = (sx * sy * sz + 7) / 8;
            let inf = vec![0u8; bytes];
            let meas = vec![0u8; bytes];
            let cfg = LtScanGridConfig {
                valid: 1,
                check_obstacle: 1,
                collision_valid: 1,
                allow_boundary_departure: 1,
                configured_resolution: 0.1,
                cylinder_offset: 0.18,
                cylinder_radius: 0.40,
                clearance_below: 0.25,
                clearance_above: 0.35,
                heading_align_threshold_rad: 0.8,
                max_departure_yaw_rate_rad_s: 1.0,
                heading_sweep_padding: 0.0,
                robot_yaw: 0.0,
                robot_pos: [0.0, 0.0, 0.55],
                prediction_age_s: 0.0,
                prediction_horizon_s: 1.0,
                size_x: sx as i32,
                size_y: sy as i32,
                size_z: sz as i32,
                resolution: 0.1,
                aabb_min: [-2.0, -2.0, 0.0],
                aabb_max: [2.0, 2.0, 2.0],
                grid_from_planning_translation: [0.0; 3],
                grid_from_planning_yaw: 0.0,
                grid_from_planning_cos: 1.0,
                grid_from_planning_sin: 0.0,
                inflated_bits: inf.as_ptr(),
                inflated_bytes: inf.len(),
                measured_bits: meas.as_ptr(),
                measured_bytes: meas.len(),
                body_headings: std::ptr::null(),
                body_headings_count: 0,
                no_go_boxes: std::ptr::null(),
                no_go_count: 0,
                predictions: std::ptr::null(),
                prediction_count: 0,
            };
            let gh = lt_scan_grid_create(&cfg);
            assert!(!gh.is_null());

            let wp: Vec<[f64; 3]> = (0..=5).map(|i| [0.2 * (i as f64), 0.0, 0.55]).collect();
            let derivs = [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0; 3], [0.0; 3]];
            let pos_cols = wp.len() + 2;
            let mut pos_ctrl = vec![0.0_f64; pos_cols * 3];
            assert!(crate::bspline::parameterize_to_bspline_3d(
                0.2,
                &wp,
                &derivs,
                &mut pos_ctrl,
            ));
            let pos_knots: Vec<f64> = (0..=(pos_cols + 3))
                .map(|i| ((i as isize) - 3) as f64 * 0.2)
                .collect();
            let vel_cols = pos_cols - 1;
            let mut vel_ctrl = vec![0.0_f64; vel_cols * 3];
            crate::bspline::derivative_control_points(
                &pos_ctrl,
                3,
                pos_cols,
                3,
                &pos_knots,
                &mut vel_ctrl,
            );
            let vel_knots = pos_knots[1..pos_knots.len() - 1].to_vec();
            let pos_view = LtScanBsplineView {
                controls: pos_ctrl.as_ptr(),
                rows: 3,
                cols: pos_cols as i32,
                degree: 3,
                last_knot: (pos_knots.len() - 1) as i32,
                knots: pos_knots.as_ptr(),
                knots_len: pos_knots.len() as i32,
                interval: 0.2,
                uniform_step: 0.2,
                uniform_knots: 1,
            };
            let vel_view = LtScanBsplineView {
                controls: vel_ctrl.as_ptr(),
                rows: 3,
                cols: vel_cols as i32,
                degree: 2,
                last_knot: (vel_knots.len() - 1) as i32,
                knots: vel_knots.as_ptr(),
                knots_len: vel_knots.len() as i32,
                interval: 0.2,
                uniform_step: 0.2,
                uniform_knots: 1,
            };

            assert_eq!(
                lt_scan_grid_check_bspline_trajectory(
                    gh,
                    &pos_view,
                    &vel_view,
                    0.0,
                    1.0,
                    0.01,
                    0.66,
                    1,
                    1,
                    1.0,
                    std::ptr::null_mut(),
                    &mut res,
                ),
                LT_SCAN_TRAJ_HIT_CLEAR
            );
            assert_eq!(
                lt_scan_grid_bspline_prediction_intersects(gh, &pos_view, &vel_view, 0.0, 1.0, 0.01),
                0
            );

            let pred = LtScanPrediction {
                start_x: 0.5,
                start_y: 0.0,
                end_x: 0.5,
                end_y: 0.0,
                radius: 0.35,
                min_z: 0.1,
                max_z: 1.0,
            };
            let new_pos = [0.05, 0.0, 0.55];
            assert_eq!(
                lt_scan_grid_update_dynamic_state(gh, new_pos.as_ptr(), 0.0, 1, 0.0, 1.0, &pred, 1),
                0
            );
            assert_eq!(
                lt_scan_grid_bspline_prediction_intersects(gh, &pos_view, &vel_view, 0.0, 1.0, 0.01),
                1
            );
            assert_eq!(
                lt_scan_grid_check_bspline_trajectory(
                    gh,
                    &pos_view,
                    &vel_view,
                    0.0,
                    1.0,
                    0.01,
                    0.66,
                    1,
                    1,
                    1.0,
                    std::ptr::null_mut(),
                    &mut res,
                ),
                LT_SCAN_TRAJ_HIT_DYNAMIC
            );
            assert_eq!(res.hit_kind, LT_SCAN_TRAJ_HIT_DYNAMIC);
            assert_eq!(res.hit_static_checked, 1);

            lt_scan_grid_destroy(gh);
        }
    }
}
