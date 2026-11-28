use std::ffi::c_void;
use std::slice;

use crate::catch_c;
use crate::dyn_astar::{
    DynAStar, LtScanOccupancyCallback, LtScanTimeCallback, LT_SCAN_ASTAR_INIT_ERROR,
};
use crate::ffi::scan_grid::LtScanGridHandle;

pub struct LtScanAStarHandle {
    pub(crate) astar: DynAStar,
}

#[no_mangle]
pub extern "C" fn lt_scan_astar_create() -> *mut LtScanAStarHandle {
    catch_c(std::ptr::null_mut(), || {
        Box::into_raw(Box::new(LtScanAStarHandle {
            astar: DynAStar::new(),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a pointer returned by `lt_scan_astar_create`.
pub unsafe extern "C" fn lt_scan_astar_destroy(handle: *mut LtScanAStarHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_scan_astar_create`.
pub unsafe extern "C" fn lt_scan_astar_init_pool(
    handle: *mut LtScanAStarHandle,
    pool_x: i32,
    pool_y: i32,
    pool_z: i32,
) {
    catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.astar.init_pool([pool_x, pool_y, pool_z]);
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle`, `start`, and `end` must be valid pointers (`start`/`end` 3 `f64`s each).
/// Either `grid_handle` is non-null OR `occ_cb` is non-null.
pub unsafe extern "C" fn lt_scan_astar_search(
    handle: *mut LtScanAStarHandle,
    step_size: f64,
    start: *const f64,
    end: *const f64,
    grid_handle: *const LtScanGridHandle,
    occ_cb: Option<LtScanOccupancyCallback>,
    occ_ctx: *const c_void,
    time_cb: Option<LtScanTimeCallback>,
    time_ctx: *const c_void,
) -> i32 {
    catch_c(LT_SCAN_ASTAR_INIT_ERROR, || {
        let Some(h) = handle.as_mut() else {
            return LT_SCAN_ASTAR_INIT_ERROR;
        };
        if start.is_null() || end.is_null() {
            return LT_SCAN_ASTAR_INIT_ERROR;
        }
        let s = [*start, *start.add(1), *start.add(2)];
        let e = [*end, *end.add(1), *end.add(2)];

        let mut time_adapter = || time_cb.unwrap()(time_ctx);
        let time_opt: Option<&mut dyn FnMut() -> f64> = if time_cb.is_some() {
            Some(&mut time_adapter)
        } else {
            None
        };

        if let Some(gh) = grid_handle.as_ref() {
            let view = gh.view();
            h.astar.search_with_grid(step_size, s, e, view, time_opt)
        } else if let Some(func) = occ_cb {
            h.astar.search_fn(
                step_size,
                s,
                e,
                |pt, yaw| func(occ_ctx, pt[0], pt[1], pt[2], yaw),
                time_opt,
            )
        } else {
            LT_SCAN_ASTAR_INIT_ERROR
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_scan_astar_create`.
pub unsafe extern "C" fn lt_scan_astar_expanded_nodes(handle: *const LtScanAStarHandle) -> i32 {
    catch_c(0, || match handle.as_ref() {
        Some(h) => h.astar.expanded_nodes(),
        None => 0,
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_scan_astar_create`.
pub unsafe extern "C" fn lt_scan_astar_path_length(handle: *const LtScanAStarHandle) -> usize {
    catch_c(0, || match handle.as_ref() {
        Some(h) => h.astar.path().len(),
        None => 0,
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer; if `max_points > 0`, `out_xyz` must point to
/// writable memory for at least `max_points * 3` `f64`s.
pub unsafe extern "C" fn lt_scan_astar_copy_path(
    handle: *const LtScanAStarHandle,
    out_xyz: *mut f64,
    max_points: usize,
) -> usize {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        let path = h.astar.path();
        let count = path.len().min(max_points);
        if count == 0 || out_xyz.is_null() {
            return 0;
        }
        let Some(total) = count.checked_mul(3) else {
            return 0;
        };
        let dst = slice::from_raw_parts_mut(out_xyz, total);
        for (i, pt) in path.iter().take(count).enumerate() {
            dst[3 * i] = pt[0];
            dst[3 * i + 1] = pt[1];
            dst[3 * i + 2] = pt[2];
        }
        count
    })
}
