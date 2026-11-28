use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::common::{LtMapPointXyz, LT_MAP_ERR_NULL_PTR, LT_MAP_OK};
use crate::edit::{self, EditResult, LtMapEditOperation};
use crate::exploration_projection::{
    self, LtMapExplorationGridSummary, LtMapExplorationProjectionConfig, RollingSnapshotInput,
};
use crate::ffi::{
    clear_last_error, ffi_guard, ffi_ptr_guard, record_err, set_last_error, slice_from_raw_opt,
    slice_mut_from_raw_opt,
};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapRollingSnapshotView {
    pub resolution_m: f64,
    pub size_x: i32,
    pub size_y: i32,
    pub size_z: i32,
    pub _pad: u32,
    pub origin_x_m: f64,
    pub origin_y_m: f64,
    pub origin_z_m: f64,
    pub state: *const u8,
    pub state_len: usize,
}

pub struct LtMapEditResultHandle {
    result: EditResult,
}

// ============================================================================
// Struct Size Probes (ABI v2)
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_map_exploration_projection_config_size() -> usize {
    std::mem::size_of::<LtMapExplorationProjectionConfig>()
}

#[no_mangle]
pub extern "C" fn lt_map_rolling_snapshot_view_size() -> usize {
    std::mem::size_of::<LtMapRollingSnapshotView>()
}

#[no_mangle]
pub extern "C" fn lt_map_exploration_grid_summary_size() -> usize {
    std::mem::size_of::<LtMapExplorationGridSummary>()
}

#[no_mangle]
pub extern "C" fn lt_map_edit_operation_size() -> usize {
    std::mem::size_of::<LtMapEditOperation>()
}

// ============================================================================
// 9. Exploration Grid Projection
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_map_project_exploration_grid(
    snapshot: *const LtMapRollingSnapshotView,
    config: *const LtMapExplorationProjectionConfig,
    grid_data_out: *mut f32,
    observed_out: *mut u8,
    out_len: usize,
    summary_out: *mut LtMapExplorationGridSummary,
) -> i32 {
    ffi_guard(|| {
        if snapshot.is_null() || config.is_null() || summary_out.is_null() {
            set_last_error(
                LT_MAP_ERR_NULL_PTR,
                "null pointer in lt_map_project_exploration_grid",
            );
            return LT_MAP_ERR_NULL_PTR;
        }
        let s = unsafe { &*snapshot };
        let state = match unsafe { slice_from_raw_opt(s.state, s.state_len) } {
            Ok(v) => v,
            Err(e) => return record_err(e),
        };
        let grid_buf = match unsafe { slice_mut_from_raw_opt(grid_data_out, out_len) } {
            Ok(v) => v,
            Err(e) => return record_err(e),
        };
        let obs_buf = match unsafe { slice_mut_from_raw_opt(observed_out, out_len) } {
            Ok(v) => v,
            Err(e) => return record_err(e),
        };
        let input = RollingSnapshotInput {
            resolution_m: s.resolution_m,
            size_x: s.size_x,
            size_y: s.size_y,
            size_z: s.size_z,
            origin_x_m: s.origin_x_m,
            origin_y_m: s.origin_y_m,
            origin_z_m: s.origin_z_m,
            state,
        };
        match exploration_projection::project_exploration_grid_into(
            &input,
            unsafe { &*config },
            grid_buf,
            obs_buf,
        ) {
            Ok(summary) => {
                unsafe { *summary_out = summary };
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

// ============================================================================
// 10. Point-Cloud Edit Operations (KD-Tree, Voxel, SOR, Radius, DBSCAN, RANSAC)
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_map_edit_validate(
    ops: *const LtMapEditOperation,
    op_count: usize,
) -> i32 {
    ffi_guard(|| {
        let slice = match unsafe { slice_from_raw_opt(ops, op_count) } {
            Ok(v) => v,
            Err(e) => return record_err(e),
        };
        match edit::validate_source_edits(slice) {
            Ok(()) => {
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_edit_select(
    points: *const LtMapPointXyz,
    point_count: usize,
    ops: *const LtMapEditOperation,
    op_count: usize,
) -> *mut LtMapEditResultHandle {
    ffi_ptr_guard(|| {
        let pts = unsafe { slice_from_raw_opt(points, point_count)? };
        let operations = unsafe { slice_from_raw_opt(ops, op_count)? };
        let selected = edit::select_source_edits(pts, operations)?;
        Ok(Box::into_raw(Box::new(LtMapEditResultHandle {
            result: EditResult {
                selected,
                appended: Vec::new(),
            },
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_edit_apply(
    points: *const LtMapPointXyz,
    point_count: usize,
    ops: *const LtMapEditOperation,
    op_count: usize,
) -> *mut LtMapEditResultHandle {
    ffi_ptr_guard(|| {
        let pts = unsafe { slice_from_raw_opt(points, point_count)? };
        let operations = unsafe { slice_from_raw_opt(ops, op_count)? };
        let result = edit::apply_source_edits(pts, operations)?;
        Ok(Box::into_raw(Box::new(LtMapEditResultHandle { result })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_edit_result_selected_data(
    handle: *const LtMapEditResultHandle,
) -> *const usize {
    if handle.is_null() {
        return std::ptr::null();
    }
    unsafe { (*handle).result.selected.as_ptr() }
}

#[no_mangle]
pub extern "C" fn lt_map_edit_result_selected_len(
    handle: *const LtMapEditResultHandle,
) -> usize {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).result.selected.len() }
}

#[no_mangle]
pub extern "C" fn lt_map_edit_result_appended_data(
    handle: *const LtMapEditResultHandle,
) -> *const LtMapPointXyz {
    if handle.is_null() {
        return std::ptr::null();
    }
    unsafe { (*handle).result.appended.as_ptr() }
}

#[no_mangle]
pub extern "C" fn lt_map_edit_result_appended_len(
    handle: *const LtMapEditResultHandle,
) -> usize {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).result.appended.len() }
}

#[no_mangle]
pub extern "C" fn lt_map_edit_result_destroy(handle: *mut LtMapEditResultHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}
