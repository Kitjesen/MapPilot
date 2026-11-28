use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::common::{LtMapBounds, LtMapPointXyz, MapError, LT_MAP_ERR_NULL_PTR, LT_MAP_OK};
use crate::ffi::{
    clear_last_error, ffi_guard, ffi_ptr_guard, record_err, slice_from_raw_opt, str_from_raw,
    LtMapBytesHandle,
};
use crate::stairs::{
    self, LtMapStairGeometryHeader, LtMapStairRecognitionOptions, LtMapStairSurface,
    StairAnnotation, StairGeometry, StairPoint,
};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapStairPoint {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapStairAnnotationInput {
    pub id: *const c_char,
    pub id_len: usize,
    pub name: *const c_char,
    pub name_len: usize,
    pub frame_id: *const c_char,
    pub frame_id_len: usize,
    pub content_epoch: i64,
    pub minimum: LtMapStairPoint,
    pub maximum: LtMapStairPoint,
    pub lower: LtMapStairPoint,
    pub upper: LtMapStairPoint,
    pub geom_recognized: u8,
    pub _pad: [u8; 7],
    pub geom_reason: *const c_char,
    pub geom_reason_len: usize,
    pub geom_origin: LtMapPointXyz,
    pub geom_lower: LtMapPointXyz,
    pub geom_upper: LtMapPointXyz,
    pub _pad2: u32,
    pub geom_axis_x: f64,
    pub geom_axis_y: f64,
    pub geom_width_m: f64,
    pub geom_mean_rise_m: f64,
    pub geom_mean_run_m: f64,
    pub surfaces: *const LtMapStairSurface,
    pub surface_count: usize,
}

pub struct LtMapStairGeomHandle {
    geom: StairGeometry,
}

pub struct LtMapStairListHandle {
    items: Vec<StairAnnotation>,
}

#[no_mangle]
pub extern "C" fn lt_map_stair_surface_size() -> usize {
    std::mem::size_of::<LtMapStairSurface>()
}

#[no_mangle]
pub extern "C" fn lt_map_stair_recognition_options_size() -> usize {
    std::mem::size_of::<LtMapStairRecognitionOptions>()
}

#[no_mangle]
pub extern "C" fn lt_map_stair_geometry_header_size() -> usize {
    std::mem::size_of::<LtMapStairGeometryHeader>()
}

#[no_mangle]
pub extern "C" fn lt_map_stair_annotation_input_size() -> usize {
    std::mem::size_of::<LtMapStairAnnotationInput>()
}

#[no_mangle]
pub extern "C" fn lt_map_stair_recognize(
    points: *const LtMapPointXyz,
    point_count: usize,
    bounds: *const LtMapBounds,
    lower: *const LtMapPointXyz,
    upper: *const LtMapPointXyz,
    options: *const LtMapStairRecognitionOptions,
) -> *mut LtMapStairGeomHandle {
    ffi_ptr_guard(|| {
        if lower.is_null() || upper.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null lower/upper pointer in lt_map_stair_recognize".to_string(),
            });
        }
        let pts = unsafe { slice_from_raw_opt(points, point_count)? };
        let b = if bounds.is_null() {
            LtMapBounds::default()
        } else {
            unsafe { *bounds }
        };
        let opts = if options.is_null() {
            LtMapStairRecognitionOptions::default()
        } else {
            unsafe { *options }
        };
        let geom = stairs::recognize_stair_geometry(
            pts,
            &b,
            unsafe { *lower },
            unsafe { *upper },
            &opts,
        );
        Ok(Box::into_raw(Box::new(LtMapStairGeomHandle { geom })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_stair_geom_header(
    handle: *const LtMapStairGeomHandle,
    out: *mut LtMapStairGeometryHeader,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let g = unsafe { &(*handle).geom };
        unsafe {
            *out = LtMapStairGeometryHeader {
                recognized: u8::from(g.recognized),
                _pad: [0; 3],
                origin: g.origin,
                lower: g.lower,
                upper: g.upper,
                axis_x: g.axis_x,
                axis_y: g.axis_y,
                width_m: g.width_m,
                mean_rise_m: g.mean_rise_m,
                mean_run_m: g.mean_run_m,
                surface_count: g.surfaces.len(),
            };
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_stair_geom_reason(
    handle: *const LtMapStairGeomHandle,
    len_out: *mut usize,
) -> *const c_char {
    if handle.is_null() {
        return std::ptr::null();
    }
    let g = unsafe { &(*handle).geom };
    if !len_out.is_null() {
        unsafe { *len_out = g.reason.len() };
    }
    g.reason.as_ptr() as *const c_char
}

#[no_mangle]
pub extern "C" fn lt_map_stair_geom_surfaces(
    handle: *const LtMapStairGeomHandle,
) -> *const LtMapStairSurface {
    if handle.is_null() {
        return std::ptr::null();
    }
    unsafe { (*handle).geom.surfaces.as_ptr() }
}

#[no_mangle]
pub extern "C" fn lt_map_stair_geom_destroy(handle: *mut LtMapStairGeomHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}

#[no_mangle]
pub extern "C" fn lt_map_stair_surface_contains(
    surface: *const LtMapStairSurface,
    s: f64,
    t: f64,
    z: f64,
    horizontal_tolerance: f64,
    vertical_tolerance: f64,
) -> i32 {
    ffi_guard(|| {
        if surface.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        i32::from(stairs::stair_surface_contains(
            unsafe { &*surface },
            s,
            t,
            z,
            horizontal_tolerance,
            vertical_tolerance,
        ))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_stair_validate(input: *const LtMapStairAnnotationInput) -> i32 {
    ffi_guard(|| {
        if input.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let s = unsafe { &*input };
        let name = match unsafe { str_from_raw(s.name, s.name_len) } {
            Ok(v) => v,
            Err(e) => return record_err(e),
        };
        let frame_id = match unsafe { str_from_raw(s.frame_id, s.frame_id_len) } {
            Ok(v) => v,
            Err(e) => return record_err(e),
        };
        match stairs::validate_stair_annotation(
            name,
            frame_id,
            s.content_epoch,
            StairPoint { x: s.minimum.x, y: s.minimum.y, z: s.minimum.z },
            StairPoint { x: s.maximum.x, y: s.maximum.y, z: s.maximum.z },
            StairPoint { x: s.lower.x, y: s.lower.y, z: s.lower.z },
            StairPoint { x: s.upper.x, y: s.upper.y, z: s.upper.z },
        ) {
            Ok(()) => {
                clear_last_error();
                LT_MAP_OK
            }
            Err(e) => record_err(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_map_stair_to_json(
    input: *const LtMapStairAnnotationInput,
) -> *mut LtMapBytesHandle {
    ffi_ptr_guard(|| {
        if input.is_null() {
            return Err(MapError {
                code: LT_MAP_ERR_NULL_PTR,
                message: "null stair annotation pointer".to_string(),
            });
        }
        let s = unsafe { &*input };
        let surfaces = unsafe { slice_from_raw_opt(s.surfaces, s.surface_count)? };
        let stair = StairAnnotation {
            id: unsafe { str_from_raw(s.id, s.id_len)? }.to_string(),
            name: unsafe { str_from_raw(s.name, s.name_len)? }.to_string(),
            frame_id: unsafe { str_from_raw(s.frame_id, s.frame_id_len)? }.to_string(),
            content_epoch: s.content_epoch,
            minimum: StairPoint { x: s.minimum.x, y: s.minimum.y, z: s.minimum.z },
            maximum: StairPoint { x: s.maximum.x, y: s.maximum.y, z: s.maximum.z },
            lower: StairPoint { x: s.lower.x, y: s.lower.y, z: s.lower.z },
            upper: StairPoint { x: s.upper.x, y: s.upper.y, z: s.upper.z },
            geometry: StairGeometry {
                recognized: s.geom_recognized != 0,
                reason: unsafe { str_from_raw(s.geom_reason, s.geom_reason_len)? }.to_string(),
                origin: s.geom_origin,
                lower: s.geom_lower,
                upper: s.geom_upper,
                axis_x: s.geom_axis_x,
                axis_y: s.geom_axis_y,
                width_m: s.geom_width_m,
                mean_rise_m: s.geom_mean_rise_m,
                mean_run_m: s.geom_mean_run_m,
                surfaces: surfaces.to_vec(),
            },
        };
        let json = stairs::serialize_stair_json(&stair);
        Ok(Box::into_raw(Box::new(LtMapBytesHandle {
            data: json.into_bytes(),
        })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_stair_parse_tsv(
    content: *const c_char,
    content_len: usize,
) -> *mut LtMapStairListHandle {
    ffi_ptr_guard(|| {
        let text = unsafe { str_from_raw(content, content_len)? };
        let items = stairs::parse_stair_tsv(text)?;
        Ok(Box::into_raw(Box::new(LtMapStairListHandle { items })))
    })
}

#[no_mangle]
pub extern "C" fn lt_map_stair_list_count(handle: *const LtMapStairListHandle) -> usize {
    if handle.is_null() {
        return 0;
    }
    unsafe { (*handle).items.len() }
}

#[no_mangle]
pub extern "C" fn lt_map_stair_list_get(
    handle: *const LtMapStairListHandle,
    index: usize,
    out: *mut LtMapStairAnnotationInput,
) -> i32 {
    ffi_guard(|| {
        if handle.is_null() || out.is_null() {
            return LT_MAP_ERR_NULL_PTR;
        }
        let items = unsafe { &(*handle).items };
        let Some(s) = items.get(index) else {
            return record_err(MapError::out_of_range("stair index out of range"));
        };
        unsafe {
            *out = LtMapStairAnnotationInput {
                id: s.id.as_ptr() as *const c_char,
                id_len: s.id.len(),
                name: s.name.as_ptr() as *const c_char,
                name_len: s.name.len(),
                frame_id: s.frame_id.as_ptr() as *const c_char,
                frame_id_len: s.frame_id.len(),
                content_epoch: s.content_epoch,
                minimum: LtMapStairPoint { x: s.minimum.x, y: s.minimum.y, z: s.minimum.z },
                maximum: LtMapStairPoint { x: s.maximum.x, y: s.maximum.y, z: s.maximum.z },
                lower: LtMapStairPoint { x: s.lower.x, y: s.lower.y, z: s.lower.z },
                upper: LtMapStairPoint { x: s.upper.x, y: s.upper.y, z: s.upper.z },
                geom_recognized: u8::from(s.geometry.recognized),
                _pad: [0; 7],
                geom_reason: s.geometry.reason.as_ptr() as *const c_char,
                geom_reason_len: s.geometry.reason.len(),
                geom_origin: s.geometry.origin,
                geom_lower: s.geometry.lower,
                geom_upper: s.geometry.upper,
                _pad2: 0,
                geom_axis_x: s.geometry.axis_x,
                geom_axis_y: s.geometry.axis_y,
                geom_width_m: s.geometry.width_m,
                geom_mean_rise_m: s.geometry.mean_rise_m,
                geom_mean_run_m: s.geometry.mean_run_m,
                surfaces: s.geometry.surfaces.as_ptr(),
                surface_count: s.geometry.surfaces.len(),
            };
        }
        LT_MAP_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_map_stair_list_destroy(handle: *mut LtMapStairListHandle) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(handle));
        }));
    }
}
