use std::ffi::{c_char, CStr, CString, OsString};
use std::io;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};
use std::slice;

use crate::{
    cli, cloud_io, constraints, ffi_guard, map, pipeline, set_last_error, LtMapOptCandidateDiag,
    LtMapOptEdge, LtMapOptLoopOptions, LtMapOptPoint, LtMapOptPose, LT_MAP_OPT_ERR_CAPACITY,
    LT_MAP_OPT_ERR_INVALID_ARG, LT_MAP_OPT_ERR_NULL_PTR, LT_MAP_OPT_ERR_PANIC, LT_MAP_OPT_OK,
};

// ============================================================================
// Opaque Handles for I/O, Optimization & Assembly Results
// ============================================================================

pub struct LtMapOptPointVecHandle {
    points: Vec<LtMapOptPoint>,
}

pub struct LtMapOptKeyframeVecHandle {
    names: Vec<CString>,
    poses: Vec<LtMapOptPose>,
}

pub struct LtMapOptStringVecHandle {
    items: Vec<CString>,
}

pub struct LtMapOptEdgeVecHandle {
    edges: Vec<LtMapOptEdge>,
}

pub struct LtMapOptMapResultHandle {
    ok: u8,
    changed: u8,
    patch_count: usize,
    pose_count: usize,
    factor_count: usize,
    iterations: usize,
    code: CString,
    message: CString,
    report_path: CString,
}

pub struct LtMapOptAssemblyResultHandle {
    ready: u8,
    evidence_insufficient: u8,
    pose_count: usize,
    sequential_count: usize,
    loop_count: usize,
    code: CString,
    message: CString,
    constraints: Vec<LtMapOptEdge>,
}

fn to_cstring_lossy(s: &str) -> CString {
    match CString::new(s) {
        Ok(c) => c,
        Err(_) => {
            let cleaned: String = s.chars().map(|c| if c == '\0' { '_' } else { c }).collect();
            CString::new(cleaned).unwrap_or_default()
        }
    }
}

unsafe fn cstr_to_path(ptr: *const c_char) -> Option<PathBuf> {
    if ptr.is_null() {
        return None;
    }
    let cstr = CStr::from_ptr(ptr);
    #[cfg(unix)]
    {
        use std::os::unix::ffi::OsStrExt;
        Some(PathBuf::from(std::ffi::OsStr::from_bytes(cstr.to_bytes())))
    }
    #[cfg(not(unix))]
    {
        Some(PathBuf::from(cstr.to_string_lossy().into_owned()))
    }
}

unsafe fn cstr_to_os_string(ptr: *const c_char) -> OsString {
    if ptr.is_null() {
        return OsString::new();
    }
    let cstr = CStr::from_ptr(ptr);
    #[cfg(unix)]
    {
        use std::os::unix::ffi::OsStrExt;
        std::ffi::OsStr::from_bytes(cstr.to_bytes()).to_os_string()
    }
    #[cfg(not(unix))]
    {
        OsString::from(cstr.to_string_lossy().into_owned())
    }
}

unsafe fn cstr_to_str(ptr: *const c_char) -> Option<String> {
    if ptr.is_null() {
        return None;
    }
    Some(CStr::from_ptr(ptr).to_string_lossy().into_owned())
}

fn copy_cstr_buf(text: &str, out: *mut c_char, cap: usize) -> i32 {
    if cap == 0 || out.is_null() {
        return LT_MAP_OPT_ERR_NULL_PTR;
    }
    let bytes = text.as_bytes();
    let n = bytes.len().min(cap - 1);
    unsafe {
        let dst = slice::from_raw_parts_mut(out as *mut u8, cap);
        dst[..n].copy_from_slice(&bytes[..n]);
        dst[n] = 0;
    }
    LT_MAP_OPT_OK
}

// ============================================================================
// 6. Cloud, Pose, Patch & Constraints I/O FFI
// ============================================================================

#[no_mangle]
/// # Safety
/// `path` must be a valid NUL-terminated path string.
pub unsafe extern "C" fn lt_map_opt_read_pcd(path: *const c_char) -> *mut LtMapOptPointVecHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let Some(p) = cstr_to_path(path) else {
            set_last_error("null path in lt_map_opt_read_pcd");
            return std::ptr::null_mut();
        };
        match cloud_io::read_point_cloud(&p) {
            Ok(points) => Box::into_raw(Box::new(LtMapOptPointVecHandle { points })),
            Err(err) => {
                set_last_error(&err);
                std::ptr::null_mut()
            }
        }
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_read_pcd");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_read_pcd`.
pub unsafe extern "C" fn lt_map_opt_point_vec_len(handle: *const LtMapOptPointVecHandle) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.points.len())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_read_pcd`.
pub unsafe extern "C" fn lt_map_opt_point_vec_data(
    handle: *const LtMapOptPointVecHandle,
) -> *const LtMapOptPoint {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(std::ptr::null(), |h| h.points.as_ptr())
    })) {
        Ok(ptr) => ptr,
        Err(_) => std::ptr::null(),
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_read_pcd`.
pub unsafe extern "C" fn lt_map_opt_point_vec_destroy(handle: *mut LtMapOptPointVecHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `path` must be a valid NUL-terminated path string.
pub unsafe extern "C" fn lt_map_opt_read_poses(
    path: *const c_char,
) -> *mut LtMapOptKeyframeVecHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let Some(p) = cstr_to_path(path) else {
            set_last_error("null path in lt_map_opt_read_poses");
            return std::ptr::null_mut();
        };
        match cloud_io::read_poses(&p) {
            Ok(kfs) => {
                let mut names = Vec::with_capacity(kfs.len());
                let mut poses = Vec::with_capacity(kfs.len());
                for kf in kfs {
                    names.push(to_cstring_lossy(&kf.patch_name));
                    poses.push(kf.pose);
                }
                Box::into_raw(Box::new(LtMapOptKeyframeVecHandle { names, poses }))
            }
            Err(err) => {
                set_last_error(&err);
                std::ptr::null_mut()
            }
        }
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_read_poses");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_read_poses`.
pub unsafe extern "C" fn lt_map_opt_keyframe_vec_len(
    handle: *const LtMapOptKeyframeVecHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.poses.len())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle`, `name_out`, and `pose_out` must be valid pointers.
pub unsafe extern "C" fn lt_map_opt_keyframe_vec_get(
    handle: *const LtMapOptKeyframeVecHandle,
    index: usize,
    name_out: *mut *const c_char,
    pose_out: *mut LtMapOptPose,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(n_out), Some(p_out)) =
            (handle.as_ref(), name_out.as_mut(), pose_out.as_mut())
        else {
            set_last_error("null pointer in lt_map_opt_keyframe_vec_get");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if index >= h.poses.len() {
            set_last_error("keyframe index out of range");
            return LT_MAP_OPT_ERR_INVALID_ARG;
        }
        *n_out = h.names[index].as_ptr();
        *p_out = h.poses[index];
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_read_poses`.
pub unsafe extern "C" fn lt_map_opt_keyframe_vec_destroy(handle: *mut LtMapOptKeyframeVecHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `directory` must be a valid NUL-terminated path string.
pub unsafe extern "C" fn lt_map_opt_sorted_pcd_files(
    directory: *const c_char,
) -> *mut LtMapOptStringVecHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let Some(dir) = cstr_to_path(directory) else {
            set_last_error("null directory in lt_map_opt_sorted_pcd_files");
            return std::ptr::null_mut();
        };
        let files = cloud_io::sorted_point_cloud_files(&dir);
        let items = files
            .into_iter()
            .map(|p| to_cstring_lossy(&p.to_string_lossy()))
            .collect();
        Box::into_raw(Box::new(LtMapOptStringVecHandle { items }))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_sorted_pcd_files");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_sorted_pcd_files`.
pub unsafe extern "C" fn lt_map_opt_string_vec_len(
    handle: *const LtMapOptStringVecHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.items.len())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_sorted_pcd_files`.
pub unsafe extern "C" fn lt_map_opt_string_vec_get(
    handle: *const LtMapOptStringVecHandle,
    index: usize,
) -> *const c_char {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .and_then(|h| h.items.get(index))
            .map_or(std::ptr::null(), |s| s.as_ptr())
    })) {
        Ok(ptr) => ptr,
        Err(_) => std::ptr::null(),
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_sorted_pcd_files`.
pub unsafe extern "C" fn lt_map_opt_string_vec_destroy(handle: *mut LtMapOptStringVecHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `path` must be a valid NUL-terminated path string.
pub unsafe extern "C" fn lt_map_opt_read_constraints(
    path: *const c_char,
) -> *mut LtMapOptEdgeVecHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let Some(p) = cstr_to_path(path) else {
            set_last_error("null path in lt_map_opt_read_constraints");
            return std::ptr::null_mut();
        };
        match constraints::read_constraints(&p) {
            Ok(edges) => Box::into_raw(Box::new(LtMapOptEdgeVecHandle { edges })),
            Err(err) => {
                set_last_error(&err);
                std::ptr::null_mut()
            }
        }
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_read_constraints");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_read_constraints`.
pub unsafe extern "C" fn lt_map_opt_edge_vec_len(handle: *const LtMapOptEdgeVecHandle) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0, |h| h.edges.len())
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_read_constraints`.
pub unsafe extern "C" fn lt_map_opt_edge_vec_data(
    handle: *const LtMapOptEdgeVecHandle,
) -> *const LtMapOptEdge {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(std::ptr::null(), |h| h.edges.as_ptr())
    })) {
        Ok(ptr) => ptr,
        Err(_) => std::ptr::null(),
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_read_constraints`.
pub unsafe extern "C" fn lt_map_opt_edge_vec_destroy(handle: *mut LtMapOptEdgeVecHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `path` must be a valid NUL-terminated path string; `edges` valid for `count` elements.
pub unsafe extern "C" fn lt_map_opt_write_constraints_atomic(
    path: *const c_char,
    edges: *const LtMapOptEdge,
    count: usize,
) -> i32 {
    ffi_guard(|| {
        let Some(p) = cstr_to_path(path) else {
            set_last_error("constraints path is empty");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if count > 0 && edges.is_null() {
            set_last_error("null edges pointer");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let slice = if count == 0 {
            &[]
        } else {
            slice::from_raw_parts(edges, count)
        };
        match constraints::write_pose_graph_constraints_atomic(&p, slice) {
            Ok(()) => LT_MAP_OPT_OK,
            Err(err) => {
                set_last_error(&err);
                LT_MAP_OPT_ERR_INVALID_ARG
            }
        }
    })
}

// ============================================================================
// 7. Map Artifact Checks, Path Utilities, Pipelines & CLI Entrypoints
// ============================================================================

#[no_mangle]
/// # Safety
/// All path pointers must be valid NUL-terminated strings; output pointers valid.
pub unsafe extern "C" fn lt_map_opt_check_map(
    map_dir: *const c_char,
    map_pcd: *const c_char,
    poses_txt: *const c_char,
    patches_dir: *const c_char,
    ok_out: *mut u8,
    patch_count_out: *mut usize,
    code_buf: *mut c_char,
    code_cap: usize,
    msg_buf: *mut c_char,
    msg_cap: usize,
) -> i32 {
    ffi_guard(|| {
        let (Some(d), Some(pcd), Some(poses), Some(patches)) = (
            cstr_to_path(map_dir),
            cstr_to_path(map_pcd),
            cstr_to_path(poses_txt),
            cstr_to_path(patches_dir),
        ) else {
            set_last_error("null path in lt_map_opt_check_map");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if ok_out.is_null() || patch_count_out.is_null() {
            set_last_error("null output pointer in lt_map_opt_check_map");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let artifacts = map::MapArtifacts {
            map_dir: d.clone(),
            map_pcd: pcd,
            poses_txt: poses,
            patches_dir: patches,
            patch_bundle_manifest: d.join("patch_bundle.manifest"),
            output_dir: d,
        };
        let res = map::check(&artifacts);
        *ok_out = u8::from(res.ok);
        *patch_count_out = res.patch_count;
        if !code_buf.is_null() && code_cap > 0 {
            let _ = copy_cstr_buf(&res.code, code_buf, code_cap);
        }
        if !msg_buf.is_null() && msg_cap > 0 {
            let _ = copy_cstr_buf(&res.message, msg_buf, msg_cap);
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// `candidate`, `directory`, and `within_out` must be valid pointers.
pub unsafe extern "C" fn lt_map_opt_path_is_within(
    candidate: *const c_char,
    directory: *const c_char,
    within_out: *mut u8,
) -> i32 {
    ffi_guard(|| {
        let (Some(cand), Some(dir), Some(out)) =
            (cstr_to_path(candidate), cstr_to_path(directory), within_out.as_mut())
        else {
            set_last_error("null pointer in lt_map_opt_path_is_within");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        match map::path_is_within(&cand, &dir) {
            Ok(flag) => {
                *out = u8::from(flag);
                LT_MAP_OPT_OK
            }
            Err(err) => {
                set_last_error(&err);
                LT_MAP_OPT_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `input` and `out_len` must be valid; `out_buf` must hold `out_cap` bytes if non-null.
pub unsafe extern "C" fn lt_map_opt_json_escape(
    input: *const c_char,
    out_buf: *mut c_char,
    out_cap: usize,
    out_len: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let (Some(text), Some(len_out)) = (cstr_to_str(input), out_len.as_mut()) else {
            set_last_error("null pointer in lt_map_opt_json_escape");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        let escaped = map::json_escape(&text);
        let needed = escaped.len();
        *len_out = needed;
        if out_cap <= needed {
            set_last_error("json_escape buffer capacity insufficient");
            return LT_MAP_OPT_ERR_CAPACITY;
        }
        if out_buf.is_null() {
            set_last_error("null out_buf in lt_map_opt_json_escape");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let dst = slice::from_raw_parts_mut(out_buf as *mut u8, out_cap);
        dst[..needed].copy_from_slice(escaped.as_bytes());
        dst[needed] = 0;
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// All required string/array pointers must be valid for their declared lengths.
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn lt_map_opt_optimize_map(
    map_dir: *const c_char,
    map_pcd: *const c_char,
    poses_txt: *const c_char,
    patches_dir: *const c_char,
    manifest_path: *const c_char,
    output_dir: *const c_char,
    strategy: *const c_char,
    max_iterations: usize,
    max_gravity_error_rad: f64,
    edges: *const LtMapOptEdge,
    edge_count: usize,
    gravity_ref_names: *const *const c_char,
    gravity_ref_poses: *const LtMapOptPose,
    gravity_ref_count: usize,
) -> *mut LtMapOptMapResultHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let (Some(d), Some(pcd), Some(poses), Some(patches), Some(manifest), Some(out_dir)) = (
            cstr_to_path(map_dir),
            cstr_to_path(map_pcd),
            cstr_to_path(poses_txt),
            cstr_to_path(patches_dir),
            cstr_to_path(manifest_path),
            cstr_to_path(output_dir),
        ) else {
            set_last_error("null path in lt_map_opt_optimize_map");
            return std::ptr::null_mut();
        };
        if (edge_count > 0 && edges.is_null())
            || (gravity_ref_count > 0 && (gravity_ref_names.is_null() || gravity_ref_poses.is_null()))
        {
            set_last_error("null array in lt_map_opt_optimize_map");
            return std::ptr::null_mut();
        }
        let artifacts = map::MapArtifacts {
            map_dir: d,
            map_pcd: pcd,
            poses_txt: poses,
            patches_dir: patches,
            patch_bundle_manifest: manifest,
            output_dir: out_dir,
        };
        let edge_vec = if edge_count == 0 {
            Vec::new()
        } else {
            slice::from_raw_parts(edges, edge_count).to_vec()
        };
        let mut gravity_reference = Vec::with_capacity(gravity_ref_count);
        if gravity_ref_count > 0 {
            let names = slice::from_raw_parts(gravity_ref_names, gravity_ref_count);
            let rposes = slice::from_raw_parts(gravity_ref_poses, gravity_ref_count);
            for i in 0..gravity_ref_count {
                let name = cstr_to_str(names[i]).unwrap_or_default();
                gravity_reference.push(cloud_io::Keyframe {
                    patch_name: name,
                    pose: rposes[i],
                });
            }
        }
        let options = pipeline::OptimizeOptions {
            strategy: cstr_to_str(strategy).unwrap_or_else(|| "pgo".to_string()),
            max_iterations,
            geometric_constraints: edge_vec,
            gravity_reference,
            max_gravity_error_rad,
        };
        let res = pipeline::optimize_map(&artifacts, &options);
        Box::into_raw(Box::new(LtMapOptMapResultHandle {
            ok: u8::from(res.ok),
            changed: u8::from(res.changed),
            patch_count: res.patch_count,
            pose_count: res.pose_count,
            factor_count: res.factor_count,
            iterations: res.iterations,
            code: to_cstring_lossy(&res.code),
            message: to_cstring_lossy(&res.message),
            report_path: to_cstring_lossy(&res.report_path.to_string_lossy()),
        }))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_optimize_map");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_optimize_map`.
pub unsafe extern "C" fn lt_map_opt_map_result_destroy(handle: *mut LtMapOptMapResultHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; any output pointer may be null.
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn lt_map_opt_map_result_inspect(
    handle: *const LtMapOptMapResultHandle,
    ok_out: *mut u8,
    changed_out: *mut u8,
    patch_count_out: *mut usize,
    pose_count_out: *mut usize,
    factor_count_out: *mut usize,
    iterations_out: *mut usize,
    code_out: *mut *const c_char,
    message_out: *mut *const c_char,
    report_path_out: *mut *const c_char,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null map result handle");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if !ok_out.is_null() {
            *ok_out = h.ok;
        }
        if !changed_out.is_null() {
            *changed_out = h.changed;
        }
        if !patch_count_out.is_null() {
            *patch_count_out = h.patch_count;
        }
        if !pose_count_out.is_null() {
            *pose_count_out = h.pose_count;
        }
        if !factor_count_out.is_null() {
            *factor_count_out = h.factor_count;
        }
        if !iterations_out.is_null() {
            *iterations_out = h.iterations;
        }
        if !code_out.is_null() {
            *code_out = h.code.as_ptr();
        }
        if !message_out.is_null() {
            *message_out = h.message.as_ptr();
        }
        if !report_path_out.is_null() {
            *report_path_out = h.report_path.as_ptr();
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// All path pointers must be valid NUL-terminated strings; `options` may be null for defaults.
pub unsafe extern "C" fn lt_map_opt_assemble_map_constraints(
    map_dir: *const c_char,
    map_pcd: *const c_char,
    poses_txt: *const c_char,
    patches_dir: *const c_char,
    manifest_path: *const c_char,
    options: *const LtMapOptLoopOptions,
) -> *mut LtMapOptAssemblyResultHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let (Some(d), Some(pcd), Some(poses), Some(patches)) = (
            cstr_to_path(map_dir),
            cstr_to_path(map_pcd),
            cstr_to_path(poses_txt),
            cstr_to_path(patches_dir),
        ) else {
            set_last_error("null path in lt_map_opt_assemble_map_constraints");
            return std::ptr::null_mut();
        };
        let manifest = cstr_to_path(manifest_path).unwrap_or_else(|| d.join("patch_bundle.manifest"));
        let opts = options.as_ref().copied().unwrap_or_default();
        let artifacts = map::MapArtifacts {
            map_dir: d.clone(),
            map_pcd: pcd,
            poses_txt: poses,
            patches_dir: patches,
            patch_bundle_manifest: manifest,
            output_dir: d,
        };
        let res = pipeline::assemble_pose_graph_constraints(&artifacts, &opts);
        Box::into_raw(Box::new(LtMapOptAssemblyResultHandle {
            ready: u8::from(res.ready),
            evidence_insufficient: u8::from(res.evidence_insufficient),
            pose_count: res.pose_count,
            sequential_count: res.sequential_count,
            loop_count: res.loop_count,
            code: to_cstring_lossy(&res.code),
            message: to_cstring_lossy(&res.message),
            constraints: res.constraints,
        }))
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_map_opt_assemble_map_constraints");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or returned by `lt_map_opt_assemble_map_constraints`.
pub unsafe extern "C" fn lt_map_opt_assembly_result_destroy(
    handle: *mut LtMapOptAssemblyResultHandle,
) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; any output pointer may be null.
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn lt_map_opt_assembly_result_inspect(
    handle: *const LtMapOptAssemblyResultHandle,
    ready_out: *mut u8,
    evidence_insufficient_out: *mut u8,
    pose_count_out: *mut usize,
    sequential_count_out: *mut usize,
    loop_count_out: *mut usize,
    code_out: *mut *const c_char,
    message_out: *mut *const c_char,
    edge_count_out: *mut usize,
    edges_out: *mut *const LtMapOptEdge,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null assembly result handle");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if !ready_out.is_null() {
            *ready_out = h.ready;
        }
        if !evidence_insufficient_out.is_null() {
            *evidence_insufficient_out = h.evidence_insufficient;
        }
        if !pose_count_out.is_null() {
            *pose_count_out = h.pose_count;
        }
        if !sequential_count_out.is_null() {
            *sequential_count_out = h.sequential_count;
        }
        if !loop_count_out.is_null() {
            *loop_count_out = h.loop_count;
        }
        if !code_out.is_null() {
            *code_out = h.code.as_ptr();
        }
        if !message_out.is_null() {
            *message_out = h.message.as_ptr();
        }
        if !edge_count_out.is_null() {
            *edge_count_out = h.constraints.len();
        }
        if !edges_out.is_null() {
            *edges_out = h.constraints.as_ptr();
        }
        LT_MAP_OPT_OK
    })
}

#[no_mangle]
/// # Safety
/// Writes a loop-verification JSON report atomically; all non-null pointers must match counts.
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn lt_map_opt_write_loop_report(
    path: *const c_char,
    ok: u8,
    code: *const c_char,
    message: *const c_char,
    options: *const LtMapOptLoopOptions,
    pose_count: usize,
    patch_count: usize,
    candidate_count: usize,
    geometrically_verified_count: usize,
    accepted_constraint_count: usize,
    consensus_support_count: usize,
    rejected_count: usize,
    elapsed_ms: f64,
    constraints_ptr: *const LtMapOptEdge,
    constraints_count: usize,
    candidates_ptr: *const LtMapOptCandidateDiag,
    candidates_count: usize,
) -> i32 {
    ffi_guard(|| {
        let Some(out_path) = cstr_to_path(path) else {
            set_last_error("loop report path is empty");
            return LT_MAP_OPT_ERR_NULL_PTR;
        };
        if (constraints_count > 0 && constraints_ptr.is_null())
            || (candidates_count > 0 && candidates_ptr.is_null())
        {
            set_last_error("null buffer in lt_map_opt_write_loop_report");
            return LT_MAP_OPT_ERR_NULL_PTR;
        }
        let mut res = pipeline::LoopConstraintResult::default();
        res.ok = ok != 0;
        res.code = cstr_to_str(code).unwrap_or_default();
        res.message = cstr_to_str(message).unwrap_or_default();
        res.report.options = options.as_ref().copied().unwrap_or_default();
        res.report.pose_count = pose_count;
        res.report.patch_count = patch_count;
        res.report.candidate_count = candidate_count;
        res.report.geometrically_verified_count = geometrically_verified_count;
        res.report.accepted_constraint_count = accepted_constraint_count;
        res.report.consensus_support_count = consensus_support_count;
        res.report.rejected_count = rejected_count;
        res.report.elapsed_ms = elapsed_ms;
        if constraints_count > 0 {
            res.constraints = slice::from_raw_parts(constraints_ptr, constraints_count).to_vec();
        }
        if candidates_count > 0 {
            res.report.candidates =
                slice::from_raw_parts(candidates_ptr, candidates_count).to_vec();
        }
        match pipeline::write_loop_constraints_report(Path::new(&out_path), &res) {
            Ok(()) => LT_MAP_OPT_OK,
            Err(err) => {
                set_last_error(&err);
                LT_MAP_OPT_ERR_INVALID_ARG
            }
        }
    })
}

unsafe fn collect_cli_args(argc: i32, argv: *const *const c_char) -> Result<Vec<OsString>, i32> {
    if argc <= 1 {
        return Ok(Vec::new());
    }
    if argv.is_null() {
        return Err(LT_MAP_OPT_ERR_NULL_PTR);
    }
    let count = argc as usize;
    let raw = slice::from_raw_parts(argv, count);
    let mut args = Vec::with_capacity(count - 1);
    for &ptr in &raw[1..] {
        args.push(cstr_to_os_string(ptr));
    }
    Ok(args)
}

#[no_mangle]
/// # Safety
/// Entrypoint for the thin C `lt_pgo` executable shim; `argv` must hold `argc` C strings.
pub unsafe extern "C" fn lt_map_opt_pgo_cli_main(argc: i32, argv: *const *const c_char) -> i32 {
    match catch_unwind(AssertUnwindSafe(|| {
        let Ok(args) = collect_cli_args(argc, argv) else {
            return 2;
        };
        let mut stdout = io::stdout().lock();
        cli::run_pgo_cli(&args, &mut stdout)
    })) {
        Ok(rc) => rc,
        Err(_) => LT_MAP_OPT_ERR_PANIC,
    }
}

#[no_mangle]
/// # Safety
/// Entrypoint for the thin C `lt_loop_verify` executable shim; `argv` must hold `argc` C strings.
pub unsafe extern "C" fn lt_map_opt_loop_cli_main(argc: i32, argv: *const *const c_char) -> i32 {
    match catch_unwind(AssertUnwindSafe(|| {
        let Ok(args) = collect_cli_args(argc, argv) else {
            return 2;
        };
        let mut stdout = io::stdout().lock();
        let mut stderr = io::stderr().lock();
        cli::run_loop_cli(&args, &mut stdout, &mut stderr)
    })) {
        Ok(rc) => rc,
        Err(_) => LT_MAP_OPT_ERR_PANIC,
    }
}
