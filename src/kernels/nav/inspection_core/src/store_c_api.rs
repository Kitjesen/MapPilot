//! Pure-Rust drop-in C ABI v2 for `liblingtu_inspection.so` matching
//! `src/nav/inspection/c_api.h` and `src/nav/adapters/native/inspection_store.py`.

use std::ffi::{c_char, c_void, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::PathBuf;
use std::ptr;
use std::slice;

use crate::store::{route_list_to_json, route_to_json, Store, StoreResult};
use crate::types::{FailurePolicy, Point, Route};

const INSPECTION_STORE_ABI_VERSION: u32 = 2;

#[repr(C)]
pub struct LingtuInspectionPoint {
    pub id: *const c_char,
    pub x_m: f64,
    pub y_m: f64,
    pub z_m: f64,
    pub yaw_rad: f64,
    pub has_yaw: i32,
    pub position_tolerance_m: f64,
    pub yaw_tolerance_rad: f64,
    pub dwell_s: f64,
    pub action: *const c_char,
    pub enabled: i32,
}

#[repr(C)]
pub struct LingtuInspectionRoute {
    pub id: *const c_char,
    pub name: *const c_char,
    pub map_id: *const c_char,
    pub map_content_epoch: i64,
    pub revision: u64,
    pub loop_count: u32,
    pub failure_policy: i32,
    pub max_retries: u32,
    pub points: *const LingtuInspectionPoint,
    pub point_count: u64,
    pub loop_interval_s: f64,
}

struct StoreHandle {
    store: Store,
    last_error: CString,
}

impl StoreHandle {
    fn set_error(&mut self, msg: &[u8]) {
        self.last_error = clean_cstring(msg);
    }
}

fn clean_cstring(bytes: &[u8]) -> CString {
    let cleaned: Vec<u8> = bytes.iter().copied().filter(|&b| b != 0).collect();
    CString::new(cleaned).unwrap_or_default()
}

unsafe fn cstr_bytes(ptr: *const c_char) -> Vec<u8> {
    if ptr.is_null() { Vec::new() } else { CStr::from_ptr(ptr).to_bytes().to_vec() }
}

unsafe fn with_handle<T>(handle: *mut c_void, fallback: T, op: impl FnOnce(&mut StoreHandle) -> T) -> T {
    if handle.is_null() {
        return fallback;
    }
    let state = &mut *(handle as *mut StoreHandle);
    catch_unwind(AssertUnwindSafe(|| op(state))).unwrap_or(fallback)
}

unsafe fn with_store_i32(handle: *mut c_void, op: impl FnOnce(&mut Store) -> StoreResult) -> i32 {
    with_handle(handle, -1, |state| {
        let res = op(&mut state.store);
        state.set_error(if res.ok { b"" } else { res.reason.as_bytes() });
        if res.ok { 0 } else { -1 }
    })
}

unsafe fn with_store_json(
    handle: *mut c_void,
    op: impl FnOnce(&mut Store) -> Result<Vec<u8>, &'static [u8]>,
) -> *mut c_char {
    with_handle(handle, ptr::null_mut(), |state| match op(&mut state.store) {
        Ok(bytes) => {
            state.set_error(b"");
            clean_cstring(&bytes).into_raw()
        }
        Err(err) => {
            state.set_error(err);
            ptr::null_mut()
        }
    })
}

unsafe fn to_route(input: &LingtuInspectionRoute) -> Route {
    let policy = FailurePolicy::from_i32(input.failure_policy).unwrap_or(FailurePolicy::Stop);
    let count = input.point_count as usize;
    let raw_pts = if count > 0 && !input.points.is_null() {
        slice::from_raw_parts(input.points, count)
    } else {
        &[]
    };
    let points = raw_pts
        .iter()
        .map(|p| Point {
            id: cstr_bytes(p.id),
            x_m: p.x_m,
            y_m: p.y_m,
            z_m: p.z_m,
            yaw_rad: p.yaw_rad,
            has_yaw: p.has_yaw != 0,
            position_tolerance_m: p.position_tolerance_m,
            yaw_tolerance_rad: p.yaw_tolerance_rad,
            dwell_s: p.dwell_s,
            action: cstr_bytes(p.action),
            enabled: p.enabled != 0,
            ..Point::default()
        })
        .collect();
    Route {
        id: cstr_bytes(input.id),
        name: cstr_bytes(input.name),
        map_id: cstr_bytes(input.map_id),
        map_content_epoch: input.map_content_epoch,
        revision: input.revision,
        loop_count: input.loop_count,
        loop_interval_s: input.loop_interval_s,
        failure_policy: policy as i32,
        max_retries: input.max_retries,
        points,
        ..Route::default()
    }
}

#[no_mangle]
pub extern "C" fn lingtu_inspection_store_abi_version() -> u32 {
    INSPECTION_STORE_ABI_VERSION
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_create(data_dir: *const c_char) -> *mut c_void {
    if data_dir.is_null() {
        return ptr::null_mut();
    }
    catch_unwind(AssertUnwindSafe(|| {
        let dir_str = CStr::from_ptr(data_dir).to_string_lossy();
        if dir_str.is_empty() {
            return ptr::null_mut();
        }
        let handle = Box::new(StoreHandle {
            store: Store::new(PathBuf::from(dir_str.as_ref())),
            last_error: CString::default(),
        });
        Box::into_raw(handle) as *mut c_void
    }))
    .unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_destroy(handle: *mut c_void) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| drop(Box::from_raw(handle as *mut StoreHandle))));
    }
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_put(
    handle: *mut c_void,
    route: *const LingtuInspectionRoute,
) -> i32 {
    if handle.is_null() || route.is_null() || ((*route).point_count > 0 && (*route).points.is_null()) {
        return -1;
    }
    with_store_i32(handle, |store| store.put(&to_route(&*route)))
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_delete(
    handle: *mut c_void, map_id: *const c_char, route_id: *const c_char,
) -> i32 {
    with_store_i32(handle, |store| store.delete(&cstr_bytes(map_id), &cstr_bytes(route_id)))
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_get_json(
    handle: *mut c_void, map_id: *const c_char, route_id: *const c_char,
) -> *mut c_char {
    with_store_json(handle, |store| {
        store.get(&cstr_bytes(map_id), &cstr_bytes(route_id))
            .map(|r| route_to_json(&r))
            .ok_or(b"route_not_found".as_slice())
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_list_json(handle: *mut c_void, map_id: *const c_char) -> *mut c_char {
    with_store_json(handle, |store| Ok(route_list_to_json(&store.list(&cstr_bytes(map_id)))))
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_status_json(handle: *mut c_void) -> *mut c_char {
    with_store_json(handle, |store| Ok(store.status_json()))
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_last_error(handle: *mut c_void) -> *const c_char {
    if handle.is_null() {
        return b"invalid_inspection_store_handle\0".as_ptr() as *const c_char;
    }
    (*(handle as *const StoreHandle)).last_error.as_ptr()
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_string_free(value: *mut c_char) {
    if !value.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| drop(CString::from_raw(value))));
    }
}
