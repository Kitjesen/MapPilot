//! Pure-Rust drop-in C ABI v2 for `liblingtu_inspection.so` matching
//! `src/nav/inspection/c_api.h` and `src/nav/adapters/native/inspection_store.py`.

use std::ffi::{c_char, c_void, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::PathBuf;
use std::ptr;
use std::slice;

use crate::store::{route_list_to_json, route_to_json, Store};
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
        let cleaned: Vec<u8> = msg.iter().copied().filter(|&b| b != 0).collect();
        self.last_error = CString::new(cleaned).unwrap_or_default();
    }
}

unsafe fn cstr_bytes(ptr: *const c_char) -> Vec<u8> {
    if ptr.is_null() {
        Vec::new()
    } else {
        CStr::from_ptr(ptr).to_bytes().to_vec()
    }
}

fn alloc_cstring_bytes(bytes: Vec<u8>) -> *mut c_char {
    let cleaned: Vec<u8> = bytes.into_iter().filter(|&b| b != 0).collect();
    match CString::new(cleaned) {
        Ok(s) => s.into_raw(),
        Err(_) => ptr::null_mut(),
    }
}

unsafe fn to_route(input: &LingtuInspectionRoute) -> Route {
    let policy = match input.failure_policy {
        1 => FailurePolicy::Retry as i32,
        2 => FailurePolicy::Skip as i32,
        _ => FailurePolicy::Stop as i32,
    };
    let count = input.point_count as usize;
    let raw_pts = if count > 0 && !input.points.is_null() {
        slice::from_raw_parts(input.points, count)
    } else {
        &[]
    };
    let mut points = Vec::with_capacity(raw_pts.len());
    for p in raw_pts {
        points.push(Point {
            id: cstr_bytes(p.id),
            frame_id: b"map".to_vec(),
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
            pass_through: false,
        });
    }
    Route {
        id: cstr_bytes(input.id),
        name: cstr_bytes(input.name),
        map_id: cstr_bytes(input.map_id),
        map_content_epoch: input.map_content_epoch,
        revision: input.revision,
        loop_mode: b"once".to_vec(),
        loop_count: input.loop_count,
        loop_interval_s: input.loop_interval_s,
        default_speed_mps: 0.0,
        failure_policy: policy,
        max_retries: input.max_retries,
        points,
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
    let res = catch_unwind(AssertUnwindSafe(|| {
        let dir_str = CStr::from_ptr(data_dir).to_string_lossy();
        if dir_str.is_empty() {
            return ptr::null_mut();
        }
        let handle = Box::new(StoreHandle {
            store: Store::new(PathBuf::from(dir_str.as_ref())),
            last_error: CString::default(),
        });
        Box::into_raw(handle) as *mut c_void
    }));
    res.unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_destroy(handle: *mut c_void) {
    if handle.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| {
        drop(Box::from_raw(handle as *mut StoreHandle));
    }));
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_put(
    handle: *mut c_void,
    route: *const LingtuInspectionRoute,
) -> i32 {
    if handle.is_null() || route.is_null() {
        return -1;
    }
    let r = &*route;
    if r.point_count > 0 && r.points.is_null() {
        return -1;
    }
    let state = &mut *(handle as *mut StoreHandle);
    catch_unwind(AssertUnwindSafe(|| {
        let parsed = to_route(r);
        let res = state.store.put(&parsed);
        if res.ok {
            state.set_error(b"");
            0
        } else {
            state.set_error(res.reason.as_bytes());
            -1
        }
    }))
    .unwrap_or(-1)
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_delete(
    handle: *mut c_void,
    map_id: *const c_char,
    route_id: *const c_char,
) -> i32 {
    if handle.is_null() {
        return -1;
    }
    let state = &mut *(handle as *mut StoreHandle);
    catch_unwind(AssertUnwindSafe(|| {
        let mid = cstr_bytes(map_id);
        let rid = cstr_bytes(route_id);
        let res = state.store.delete(&mid, &rid);
        if res.ok {
            state.set_error(b"");
            0
        } else {
            state.set_error(res.reason.as_bytes());
            -1
        }
    }))
    .unwrap_or(-1)
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_get_json(
    handle: *mut c_void,
    map_id: *const c_char,
    route_id: *const c_char,
) -> *mut c_char {
    if handle.is_null() {
        return ptr::null_mut();
    }
    let state = &mut *(handle as *mut StoreHandle);
    catch_unwind(AssertUnwindSafe(|| {
        let mid = cstr_bytes(map_id);
        let rid = cstr_bytes(route_id);
        match state.store.get(&mid, &rid) {
            Some(route) => {
                state.set_error(b"");
                alloc_cstring_bytes(route_to_json(&route))
            }
            None => {
                state.set_error(b"route_not_found");
                ptr::null_mut()
            }
        }
    }))
    .unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_list_json(
    handle: *mut c_void,
    map_id: *const c_char,
) -> *mut c_char {
    if handle.is_null() {
        return ptr::null_mut();
    }
    let state = &mut *(handle as *mut StoreHandle);
    catch_unwind(AssertUnwindSafe(|| {
        let mid = cstr_bytes(map_id);
        let items = state.store.list(&mid);
        state.set_error(b"");
        alloc_cstring_bytes(route_list_to_json(&items))
    }))
    .unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_status_json(handle: *mut c_void) -> *mut c_char {
    if handle.is_null() {
        return ptr::null_mut();
    }
    let state = &mut *(handle as *mut StoreHandle);
    catch_unwind(AssertUnwindSafe(|| {
        state.set_error(b"");
        alloc_cstring_bytes(state.store.status_json())
    }))
    .unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_store_last_error(handle: *mut c_void) -> *const c_char {
    if handle.is_null() {
        return b"invalid_inspection_store_handle\0".as_ptr() as *const c_char;
    }
    let state = &*(handle as *const StoreHandle);
    state.last_error.as_ptr()
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_inspection_string_free(value: *mut c_char) {
    if value.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| {
        drop(CString::from_raw(value));
    }));
}
