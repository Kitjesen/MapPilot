use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::common::{MapError, LT_MAP_ERR_NULL_PTR, LT_MAP_OK};
use crate::ffi::{
    clear_last_error, ffi_guard, ffi_ptr_guard, record_err, set_last_error, slice_from_raw_opt,
    str_from_raw, LtMapBytesHandle,
};
use crate::no_go::{self, LtMapNoGoBox, NoGoRegion};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapNoGoRegionInput {
    pub id: *const c_char,
    pub id_len: usize,
    pub label: *const c_char,
    pub label_len: usize,
    pub kind: *const c_char,
    pub kind_len: usize,
    pub min: [f64; 3],
    pub max: [f64; 3],
}

pub struct LtMapNoGoListHandle {
    items: Vec<NoGoRegion>,
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_box_size() -> usize {
    std::mem::size_of::<LtMapNoGoBox>()
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_region_input_size() -> usize {
    std::mem::size_of::<LtMapNoGoRegionInput>()
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_intersects_aabb(
    region: *const LtMapNoGoBox,
    min_xyz: *const f64,
    max_xyz: *const f64,
) -> i32 {
    ffi_guard(|| {
        if region.is_null() || min_xyz.is_null() || max_xyz.is_null() {
            set_last_error(LT_MAP_ERR_NULL_PTR, "null pointer in lt_map_no_go_intersects_aabb");
            return LT_MAP_ERR_NULL_PTR;
        }
        unsafe {
            let min = [*min_xyz, *min_xyz.add(1), *min_xyz.add(2)];
            let max = [*max_xyz, *max_xyz.add(1), *max_xyz.add(2)];
            i32::from(no_go::intersects_aabb(&*region, min, max))
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_segment_intersects(
    region: *const LtMapNoGoBox,
    from_xyz: *const f64,
    to_xyz: *const f64,
    margin_xyz: *const f64,
) -> i32 {
    ffi_guard(|| {
        if region.is_null() || from_xyz.is_null() || to_xyz.is_null() {
            set_last_error(LT_MAP_ERR_NULL_PTR, "null pointer in lt_map_no_go_segment_intersects");
            return LT_MAP_ERR_NULL_PTR;
        }
        unsafe {
            let from = [*from_xyz, *from_xyz.add(1), *from_xyz.add(2)];
            let to = [*to_xyz, *to_xyz.add(1), *to_xyz.add(2)];
            let margin = if margin_xyz.is_null() {
                [0.0; 3]
            } else {
                [*margin_xyz, *margin_xyz.add(1), *margin_xyz.add(2)]
            };
            i32::from(no_go::segment_intersects(&*region, from, to, margin))
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_swept_cylinder_intersects(
    region: *const LtMapNoGoBox,
    from_xyz: *const f64,
    to_xyz: *const f64,
    radius: f64,
    below: f64,
    above: f64,
) -> i32 {
    ffi_guard(|| {
        if region.is_null() || from_xyz.is_null() || to_xyz.is_null() {
            set_last_error(
                LT_MAP_ERR_NULL_PTR,
                "null pointer in lt_map_no_go_swept_cylinder_intersects",
            );
            return LT_MAP_ERR_NULL_PTR;
        }
        unsafe {
            let from = [*from_xyz, *from_xyz.add(1), *from_xyz.add(2)];
            let to = [*to_xyz, *to_xyz.add(1), *to_xyz.add(2)];
            i32::from(no_go::swept_cylinder_intersects(
                &*region, from, to, radius, below, above,
            ))
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_any_swept_cylinder_intersects(
    regions: *const LtMapNoGoBox,
    region_count: usize,
    from_xyz: *const f64,
    to_xyz: *const f64,
    radius: f64,
    below: f64,
    above: f64,
) -> i32 {
    ffi_guard(|| {
        if from_xyz.is_null() || to_xyz.is_null() {
            set_last_error(
                LT_MAP_ERR_NULL_PTR,
                "null pointer in lt_map_no_go_any_swept_cylinder_intersects",
            );
            return LT_MAP_ERR_NULL_PTR;
        }
        let boxes = match unsafe { slice_from_raw_opt(regions, region_count) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        unsafe {
            let from = [*from_xyz, *from_xyz.add(1), *from_xyz.add(2)];
            let to = [*to_xyz, *to_xyz.add(1), *to_xyz.add(2)];
            i32::from(no_go::any_swept_cylinder_intersects(
                boxes, from, to, radius, below, above,
            ))
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_validate(region: *const LtMapNoGoRegionInput) -> i32 {
    ffi_guard(|| {
        if region.is_null() {
            set_last_error(LT_MAP_ERR_NULL_PTR, "null region pointer");
            return LT_MAP_ERR_NULL_PTR;
        }
        let r = unsafe { &*region };
        let id = match unsafe { str_from_raw(r.id, r.id_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let label = match unsafe { str_from_raw(r.label, r.label_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        let kind = match unsafe { str_from_raw(r.kind, r.kind_len) } {
            Ok(s) => s,
            Err(e) => return record_err(e),
        };
        match no_go::validate_no_go_region(id, label, kind, r.min, r.max) {
            Ok(()) => {
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_parse_json(
    json: *const c_char,
    json_len: usize,
) -> *mut LtMapNoGoListHandle {
    ffi_ptr_guard(|| {
        let text = unsafe { str_from_raw(json, json_len)? };
        let items = no_go::parse_no_go_regions_json(text)?;
        Ok(Box::into_raw(Box::new(LtMapNoGoListHandle { items })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_list_count(handle: *const LtMapNoGoListHandle) -> usize {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).items.len() }
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_list_get(
    handle: *const LtMapNoGoListHandle,
    index: usize,
    out: *mut LtMapNoGoRegionInput,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            set_last_error(LT_MAP_ERR_NULL_PTR, "null pointer in lt_map_no_go_list_get");
            return LT_MAP_ERR_NULL_PTR;
        }
        let items = unsafe { &(*handle).items };
        let Some(r) = items.get(index) else {
            return record_err(MapError::out_of_range("no-go index out of range"));
        };
        unsafe {
            *out = LtMapNoGoRegionInput {
                id: r.id.as_ptr() as *const c_char,
                id_len: r.id.len(),
                label: r.label.as_ptr() as *const c_char,
                label_len: r.label.len(),
                kind: r.kind.as_ptr() as *const c_char,
                kind_len: r.kind.len(),
                min: r.min,
                max: r.max,
            };
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_list_destroy(handle: *mut LtMapNoGoListHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_no_go_to_json(
    regions: *const LtMapNoGoRegionInput,
    count: usize,
) -> *mut LtMapBytesHandle {
    ffi_ptr_guard(|| {
        let inputs = unsafe { slice_from_raw_opt(regions, count)? };
        let mut owned = Vec::with_capacity(inputs.len());
        for r in inputs {
            owned.push(NoGoRegion {
                id: unsafe { str_from_raw(r.id, r.id_len)? }.to_string(),
                label: unsafe { str_from_raw(r.label, r.label_len)? }.to_string(),
                kind: unsafe { str_from_raw(r.kind, r.kind_len)? }.to_string(),
                min: r.min,
                max: r.max,
            });
        }
        let json = no_go::serialize_no_go_regions_json(&owned);
        Ok(Box::into_raw(Box::new(LtMapBytesHandle {
            data: json.into_bytes(),
        })))
    })
}
