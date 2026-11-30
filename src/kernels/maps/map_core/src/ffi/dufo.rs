use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};

use crate::common::{MapError, LT_MAP_ERR_NULL_PTR, LT_MAP_OK};
use crate::dufo::{
    self, CleanStaticOptions, CleanStaticResult, DufoMap, LtMapDufoCleanStats, LtMapDufoConfig,
    LtMapDufoPointXyzi, LtMapDufoPose, SaveMapOptions,
};
use crate::ffi::{
    clear_last_error, ffi_guard, ffi_ptr_guard, record_err, slice_from_raw_opt,
    slice_mut_from_raw_opt, str_from_raw,
};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapDufoCleanOptions {
    pub map_dir: *const c_char,
    pub map_dir_len: usize,
    pub output_clean_pcd: *const c_char,
    pub output_clean_pcd_len: usize,
    pub output_removed_pcd: *const c_char,
    pub output_removed_pcd_len: usize,
    pub voxel_size_m: f64,
    pub max_range_m: f64,
    pub keyframe_step_m: f64,
    pub sensor_origin: [f32; 3],
    pub has_sensor_origin: u8,
    pub overwrite: u8,
    pub apply_to_map: u8,
    pub dry_run: u8,
    pub num_threads: u32,
    pub _pad: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapDufoSaveOptions {
    pub map_pcd: *const c_char,
    pub map_pcd_len: usize,
    pub clean_pcd: *const c_char,
    pub clean_pcd_len: usize,
    pub removed_pcd: *const c_char,
    pub removed_pcd_len: usize,
    pub backup_pcd: *const c_char,
    pub backup_pcd_len: usize,
    pub tmp_map_pcd: *const c_char,
    pub tmp_map_pcd_len: usize,
    pub overwrite: u8,
    pub apply_to_map: u8,
    pub _pad: [u8; 6],
}

pub struct LtMapDufoHandle {
    inner: DufoMap,
}

pub struct LtMapDufoPcdHandle {
    points: Vec<LtMapDufoPointXyzi>,
}

pub struct LtMapDufoCleanResultHandle {
    result: CleanStaticResult,
    json: String,
}

// ============================================================================
// Struct Size Probes
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_map_dufo_point_xyzi_size() -> usize {
    std::mem::size_of::<LtMapDufoPointXyzi>()
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_pose_size() -> usize {
    std::mem::size_of::<LtMapDufoPose>()
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_config_size() -> usize {
    std::mem::size_of::<LtMapDufoConfig>()
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_clean_options_size() -> usize {
    std::mem::size_of::<LtMapDufoCleanOptions>()
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_save_options_size() -> usize {
    std::mem::size_of::<LtMapDufoSaveOptions>()
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_clean_stats_size() -> usize {
    std::mem::size_of::<LtMapDufoCleanStats>()
}

// ============================================================================
// Coordinate Conversion
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_map_dufo_to_key(
    resolution_m: f64,
    x: f32,
    y: f32,
    z: f32,
    out_key: *mut u32,
) -> i32 {
    ffi_guard(|| {
        if out_key.is_null() {
            return record_err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null out_key pointer".to_string(),
            });
        }
        match dufo::to_key(resolution_m, x, y, z) {
            Ok(key) => {
                unsafe {
                    std::ptr::copy_nonoverlapping(key.as_ptr(), out_key, 3);
                }
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_to_coord(
    resolution_m: f64,
    kx: u32,
    ky: u32,
    kz: u32,
    out_xyz: *mut f32,
) -> i32 {
    ffi_guard(|| {
        if out_xyz.is_null() {
            return record_err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null out_xyz pointer".to_string(),
            });
        }
        match dufo::to_coord(resolution_m, kx, ky, kz) {
            Ok(xyz) => {
                unsafe {
                    std::ptr::copy_nonoverlapping(xyz.as_ptr(), out_xyz, 3);
                }
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

// ============================================================================
// Streaming DUFOMap Handle
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_map_dufo_create(config: *const LtMapDufoConfig) -> *mut LtMapDufoHandle {
    ffi_ptr_guard(|| {
        if config.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null LtMapDufoConfig pointer".to_string(),
            });
        }
        let inner = DufoMap::new(unsafe { *config })?;
        Ok(Box::into_raw(Box::new(LtMapDufoHandle { inner })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_destroy(handle: *mut LtMapDufoHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_reset(handle: *mut LtMapDufoHandle) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        unsafe { (*handle).inner.reset() };
        clear_last_error();
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_observe(
    handle: *mut LtMapDufoHandle,
    scan: *const LtMapDufoPointXyzi,
    scan_len: usize,
    pose: *const LtMapDufoPose,
    sensor_origin: *const f32,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || pose.is_null() || sensor_origin.is_null() {
            return record_err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null pointer in lt_map_dufo_observe".to_string(),
            });
        }
        let pts = match unsafe { slice_from_raw_opt(scan, scan_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let pose_val = unsafe { &*pose };
        let origin_slice = match unsafe { slice_from_raw_opt(sensor_origin, 3) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let origin = [origin_slice[0], origin_slice[1], origin_slice[2]];
        match unsafe { (*handle).inner.observe(pts, pose_val, origin) } {
            Ok(()) => {
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_seen_free(
    handle: *const LtMapDufoHandle,
    x: f32,
    y: f32,
    z: f32,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        i32::from(unsafe { (*handle).inner.seen_free(x, y, z) })
    })
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_remove_mask(
    handle: *const LtMapDufoHandle,
    source: *const LtMapDufoPointXyzi,
    source_len: usize,
    mask_out: *mut u8,
    mask_len: usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return record_err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null handle in lt_map_dufo_remove_mask".to_string(),
            });
        }
        let pts = match unsafe { slice_from_raw_opt(source, source_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let out = match unsafe { slice_mut_from_raw_opt(mask_out, mask_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        match unsafe { (*handle).inner.fill_remove_mask(pts, out) } {
            Ok(()) => {
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

// ============================================================================
// PCD I/O & Partitioning
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_map_dufo_read_pcd(
    path_utf8: *const c_char,
    path_len: usize,
) -> *mut LtMapDufoPcdHandle {
    ffi_ptr_guard(|| {
        let p = unsafe { str_from_raw(path_utf8, path_len)? };
        let points = dufo::read_pcd_xyzi(Path::new(p))?;
        Ok(Box::into_raw(Box::new(LtMapDufoPcdHandle { points })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_pcd_data(
    handle: *const LtMapDufoPcdHandle,
) -> *const LtMapDufoPointXyzi {
    if handle.is_null() {
        return std::ptr::null();
    }
    unsafe { (*handle).points.as_ptr() }
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_pcd_len(handle: *const LtMapDufoPcdHandle) -> usize {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).points.len() }
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_pcd_destroy(handle: *mut LtMapDufoPcdHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_write_pcd(
    path_utf8: *const c_char,
    path_len: usize,
    points: *const LtMapDufoPointXyzi,
    point_count: usize,
) -> i32 {
    ffi_guard(|| {
        let p = match unsafe { str_from_raw(path_utf8, path_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let pts = match unsafe { slice_from_raw_opt(points, point_count) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        match dufo::write_pcd_xyzi(Path::new(p), pts) {
            Ok(()) => {
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_partition_pcd(
    source_utf8: *const c_char,
    source_len: usize,
    clean_utf8: *const c_char,
    clean_len: usize,
    removed_utf8: *const c_char,
    removed_len: usize,
    remove_mask: *const u8,
    mask_len: usize,
) -> i32 {
    ffi_guard(|| {
        let src = match unsafe { str_from_raw(source_utf8, source_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let cln = match unsafe { str_from_raw(clean_utf8, clean_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let rem = match unsafe { str_from_raw(removed_utf8, removed_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let mask = match unsafe { slice_from_raw_opt(remove_mask, mask_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        match dufo::partition_pcd(Path::new(src), Path::new(cln), Path::new(rem), mask) {
            Ok(()) => {
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

// ============================================================================
// Transactional Save & Full Cleaning Pipeline
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_map_dufo_write_cleaned_map(
    options: *const LtMapDufoSaveOptions,
    remove_mask: *const u8,
    mask_len: usize,
) -> *mut LtMapDufoCleanResultHandle {
    ffi_ptr_guard(|| {
        if options.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null LtMapDufoSaveOptions pointer".to_string(),
            });
        }
        let raw = unsafe { &*options };
        let map_pcd = unsafe { str_from_raw(raw.map_pcd, raw.map_pcd_len)? };
        let clean_pcd = unsafe { str_from_raw(raw.clean_pcd, raw.clean_pcd_len)? };
        let removed_pcd = unsafe { str_from_raw(raw.removed_pcd, raw.removed_pcd_len)? };
        let backup_pcd = unsafe { str_from_raw(raw.backup_pcd, raw.backup_pcd_len)? };
        let tmp_map_pcd = unsafe { str_from_raw(raw.tmp_map_pcd, raw.tmp_map_pcd_len)? };
        let mask = unsafe { slice_from_raw_opt(remove_mask, mask_len)? };

        let opts = SaveMapOptions {
            map_pcd: PathBuf::from(map_pcd),
            clean_pcd: PathBuf::from(clean_pcd),
            removed_pcd: PathBuf::from(removed_pcd),
            backup_pcd: PathBuf::from(backup_pcd),
            tmp_map_pcd: PathBuf::from(tmp_map_pcd),
            overwrite: raw.overwrite != 0,
            apply_to_map: raw.apply_to_map != 0,
        };
        let result = dufo::write_cleaned_map(&opts, mask);
        let json = result.to_json();
        Ok(Box::into_raw(Box::new(LtMapDufoCleanResultHandle {
            result,
            json,
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_clean_static_map(
    options: *const LtMapDufoCleanOptions,
) -> *mut LtMapDufoCleanResultHandle {
    ffi_ptr_guard(|| {
        if options.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null LtMapDufoCleanOptions pointer".to_string(),
            });
        }
        let raw = unsafe { &*options };
        let map_dir = unsafe { str_from_raw(raw.map_dir, raw.map_dir_len)? };
        let out_clean = unsafe { str_from_raw(raw.output_clean_pcd, raw.output_clean_pcd_len)? };
        let out_removed =
            unsafe { str_from_raw(raw.output_removed_pcd, raw.output_removed_pcd_len)? };

        let opts = CleanStaticOptions {
            map_dir: PathBuf::from(map_dir),
            output_clean_pcd: (!out_clean.is_empty()).then(|| PathBuf::from(out_clean)),
            output_removed_pcd: (!out_removed.is_empty()).then(|| PathBuf::from(out_removed)),
            sensor_origin: (raw.has_sensor_origin != 0).then_some(raw.sensor_origin),
            voxel_size_m: raw.voxel_size_m,
            max_range_m: raw.max_range_m,
            keyframe_step_m: raw.keyframe_step_m,
            overwrite: raw.overwrite != 0,
            apply_to_map: raw.apply_to_map != 0,
            dry_run: raw.dry_run != 0,
            num_threads: raw.num_threads as usize,
            remove_under_floor: true,
        };
        let result = dufo::clean_static_map(&opts);
        let json = result.to_json();
        Ok(Box::into_raw(Box::new(LtMapDufoCleanResultHandle {
            result,
            json,
        })))
    })
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn lt_map_dufo_clean_result_get(
    handle: *const LtMapDufoCleanResultHandle,
    stats_out: *mut LtMapDufoCleanStats,
    reason_out: *mut *const c_char,
    reason_len_out: *mut usize,
    message_out: *mut *const c_char,
    message_len_out: *mut usize,
    clean_pcd_out: *mut *const c_char,
    clean_pcd_len_out: *mut usize,
    removed_pcd_out: *mut *const c_char,
    removed_pcd_len_out: *mut usize,
    backup_pcd_out: *mut *const c_char,
    backup_pcd_len_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let r = unsafe { &(*handle).result };
        unsafe {
            if !stats_out.is_null() {
                *stats_out = r.stats;
            }
            if !reason_out.is_null() {
                *reason_out = r.reason_code.as_ptr() as *const c_char;
            }
            if !reason_len_out.is_null() {
                *reason_len_out = r.reason_code.len();
            }
            if !message_out.is_null() {
                *message_out = r.message.as_ptr() as *const c_char;
            }
            if !message_len_out.is_null() {
                *message_len_out = r.message.len();
            }
            if !clean_pcd_out.is_null() {
                *clean_pcd_out = r.clean_pcd.as_ptr() as *const c_char;
            }
            if !clean_pcd_len_out.is_null() {
                *clean_pcd_len_out = r.clean_pcd.len();
            }
            if !removed_pcd_out.is_null() {
                *removed_pcd_out = r.removed_pcd.as_ptr() as *const c_char;
            }
            if !removed_pcd_len_out.is_null() {
                *removed_pcd_len_out = r.removed_pcd.len();
            }
            if !backup_pcd_out.is_null() {
                *backup_pcd_out = r.backup_pcd.as_ptr() as *const c_char;
            }
            if !backup_pcd_len_out.is_null() {
                *backup_pcd_len_out = r.backup_pcd.len();
            }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_clean_result_json(
    handle: *const LtMapDufoCleanResultHandle,
    json_out: *mut *const c_char,
    json_len_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let j = unsafe { &(*handle).json };
        unsafe {
            if !json_out.is_null() {
                *json_out = j.as_ptr() as *const c_char;
            }
            if !json_len_out.is_null() {
                *json_len_out = j.len();
            }
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_dufo_clean_result_destroy(handle: *mut LtMapDufoCleanResultHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}
