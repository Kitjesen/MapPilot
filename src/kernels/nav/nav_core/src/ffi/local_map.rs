use std::slice;
use std::sync::Arc;

use crate::catch_c;
use crate::ffi::body::LtNavTerrainHandle;
use crate::local_map::{LocalMapConfig, LocalObstacleMap};

pub struct LtLocalMapHandle {
    map: LocalObstacleMap,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtLocalMapConfig {
    pub resolution_m: f64,
    pub size_x: i32,
    pub size_y: i32,
    pub size_z: i32,
    pub max_ray_range_m: f64,
    pub min_range_m: f64,
    pub inflation_radius_m: f64,
    pub inflate_z_min_m: f64,
    pub inflate_z_max_m: f64,
    pub roll_slide_m: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtHitBounds {
    pub min_x: f32,
    pub min_y: f32,
    pub min_z: f32,
    pub max_x: f32,
    pub max_y: f32,
    pub max_z: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtClearBox {
    pub min_x: f32,
    pub min_y: f32,
    pub min_z: f32,
    pub max_x: f32,
    pub max_y: f32,
    pub max_z: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtLocalMapSnapshot {
    pub size_x: i32,
    pub size_y: i32,
    pub size_z: i32,
    pub resolution_m: f64,
    pub min_x: f64,
    pub min_y: f64,
    pub min_z: f64,
    pub max_x: f64,
    pub max_y: f64,
    pub max_z: f64,
    pub generation: u64,
    pub occupied_cells: usize,
    pub inflated_cells: usize,
    pub known_free_cells: usize,
    pub bitmap_bytes: usize,
    pub hit_bounds_count: usize,
}

#[no_mangle]
/// # Safety
/// `config` must be a valid non-null pointer to `LtLocalMapConfig`.
pub unsafe extern "C" fn lt_local_map_create(
    config: *const LtLocalMapConfig,
) -> *mut LtLocalMapHandle {
    catch_c(std::ptr::null_mut(), || {
        if config.is_null() {
            return std::ptr::null_mut();
        }
        let raw = *config;
        let cfg = LocalMapConfig {
            resolution_m: raw.resolution_m,
            size_x: raw.size_x.max(0) as usize,
            size_y: raw.size_y.max(0) as usize,
            size_z: raw.size_z.max(0) as usize,
            max_ray_range_m: raw.max_ray_range_m,
            min_range_m: raw.min_range_m,
            inflation_radius_m: raw.inflation_radius_m,
            inflate_z_min_m: raw.inflate_z_min_m,
            inflate_z_max_m: raw.inflate_z_max_m,
            roll_slide_m: raw.roll_slide_m,
        };
        match LocalObstacleMap::new(cfg) {
            Some(map) => Box::into_raw(Box::new(LtLocalMapHandle { map })),
            None => std::ptr::null_mut(),
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a pointer previously returned by `lt_local_map_create`.
pub unsafe extern "C" fn lt_local_map_destroy(handle: *mut LtLocalMapHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid non-null pointer returned by `lt_local_map_create`.
pub unsafe extern "C" fn lt_local_map_clear(handle: *mut LtLocalMapHandle) {
    catch_c((), || {
        if let Some(state) = handle.as_mut() {
            state.map.clear();
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_local_map_create`, and if `box_count > 0`,
/// `boxes` must point to readable memory for at least `box_count` `LtClearBox` structs.
pub unsafe extern "C" fn lt_local_map_clear_boxes(
    handle: *mut LtLocalMapHandle,
    boxes: *const LtClearBox,
    box_count: usize,
) -> i32 {
    catch_c(-1, || {
        let Some(state) = handle.as_mut() else {
            return -1;
        };
        if box_count == 0 {
            return 0;
        }
        if boxes.is_null() {
            return -1;
        }
        for b in slice::from_raw_parts(boxes, box_count) {
            state.map.clear_occupied_box(
                [b.min_x as f64, b.min_y as f64, b.min_z as f64],
                [b.max_x as f64, b.max_y as f64, b.max_z as f64],
            );
        }
        0
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must remain valid for the duration of the call.
pub unsafe extern "C" fn lt_local_map_update_and_pack(
    handle: *mut LtLocalMapHandle,
    sensor_origin: *const f64,
    points_xyzh: *const f32,
    point_count: usize,
    inflated_out: *mut u8,
    inflated_cap: usize,
    measured_out: *mut u8,
    measured_cap: usize,
    known_free_out: *mut u8,
    known_free_cap: usize,
    snapshot_out: *mut LtLocalMapSnapshot,
) -> i32 {
    catch_c(-1, || {
        let Some(state) = handle.as_mut() else {
            return -1;
        };
        if sensor_origin.is_null() || snapshot_out.is_null() {
            return -1;
        }
        if point_count > 0 && points_xyzh.is_null() {
            return -1;
        }
        let Some(point_floats) = point_count.checked_mul(4) else {
            return -1;
        };
        let origin = [
            *sensor_origin,
            *sensor_origin.add(1),
            *sensor_origin.add(2),
        ];
        let points = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points_xyzh, point_floats)
        };
        let meta = state.map.update(origin, points);
        let required = meta.bitmap_bytes;
        if !inflated_out.is_null() {
            if inflated_cap < required {
                return -2;
            }
            state
                .map
                .pack_inflated(slice::from_raw_parts_mut(inflated_out, required));
        }
        if !measured_out.is_null() {
            if measured_cap < required {
                return -2;
            }
            state
                .map
                .pack_measured(slice::from_raw_parts_mut(measured_out, required));
        }
        if !known_free_out.is_null() {
            if known_free_cap < required {
                return -2;
            }
            state
                .map
                .pack_known_free(slice::from_raw_parts_mut(known_free_out, required));
        }
        *snapshot_out = LtLocalMapSnapshot {
            size_x: meta.size_x as i32,
            size_y: meta.size_y as i32,
            size_z: meta.size_z as i32,
            resolution_m: meta.resolution_m,
            min_x: meta.min_xyz[0],
            min_y: meta.min_xyz[1],
            min_z: meta.min_xyz[2],
            max_x: meta.max_xyz[0],
            max_y: meta.max_xyz[1],
            max_z: meta.max_xyz[2],
            generation: meta.generation,
            occupied_cells: meta.occupied_cells,
            inflated_cells: meta.inflated_cells,
            known_free_cells: meta.known_free_cells,
            bitmap_bytes: meta.bitmap_bytes,
            hit_bounds_count: meta.hit_bounds_count,
        };
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_local_map_create`, and if `cap > 0`,
/// `out` must point to writable memory for at least `cap` `LtHitBounds` structs.
pub unsafe extern "C" fn lt_local_map_copy_hit_bounds(
    handle: *const LtLocalMapHandle,
    out: *mut LtHitBounds,
    cap: usize,
) -> i64 {
    catch_c(-1, || {
        let Some(state) = handle.as_ref() else {
            return -1;
        };
        let count = state.map.hit_bounds_count();
        if count == 0 {
            return 0;
        }
        if out.is_null() {
            return -1;
        }
        if cap < count {
            return -2;
        }
        let dst = slice::from_raw_parts_mut(out, count);
        let mut written = 0usize;
        state.map.for_each_hit_bounds(|b| {
            if written < dst.len() {
                dst[written] = LtHitBounds {
                    min_x: b[0],
                    min_y: b[1],
                    min_z: b[2],
                    max_x: b[3],
                    max_y: b[4],
                    max_z: b[5],
                };
                written += 1;
            }
        });
        written as i64
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_local_map_create`.
pub unsafe extern "C" fn lt_local_map_build_terrain(
    handle: *const LtLocalMapHandle,
) -> *mut LtNavTerrainHandle {
    catch_c(std::ptr::null_mut(), || {
        let Some(state) = handle.as_ref() else {
            return std::ptr::null_mut();
        };
        match state.map.build_terrain() {
            Some(terrain) => Box::into_raw(Box::new(LtNavTerrainHandle {
                terrain: Arc::new(terrain),
            })),
            None => std::ptr::null_mut(),
        }
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must remain valid for the duration of the call.
pub unsafe extern "C" fn lt_local_map_overlay_negative_obstacles(
    handle: *mut LtLocalMapHandle,
    ground_z: f64,
    robot_xy: *const f64,
    inflated_inout: *mut u8,
    inflated_cap: usize,
    measured_inout: *mut u8,
    measured_cap: usize,
    known_free_in: *const u8,
    known_free_len: usize,
) -> i64 {
    catch_c(-1, || {
        let Some(state) = handle.as_mut() else {
            return -1;
        };
        if robot_xy.is_null()
            || inflated_inout.is_null()
            || measured_inout.is_null()
            || known_free_in.is_null()
        {
            return -1;
        }
        let required = state.map.meta().bitmap_bytes;
        if inflated_cap < required || measured_cap < required || known_free_len < required {
            return -2;
        }
        let xy = [*robot_xy, *robot_xy.add(1)];
        let inflated = slice::from_raw_parts_mut(inflated_inout, required);
        let measured = slice::from_raw_parts_mut(measured_inout, required);
        let known_free = slice::from_raw_parts(known_free_in, required);
        state
            .map
            .overlay_negative_obstacles(ground_z, xy, inflated, measured, known_free)
            as i64
    })
}
