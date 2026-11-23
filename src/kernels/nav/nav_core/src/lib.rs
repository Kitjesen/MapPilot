pub mod local_map;

use std::slice;

use local_map::{LocalMapConfig, LocalObstacleMap};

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
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a pointer previously returned by `lt_local_map_create`.
pub unsafe extern "C" fn lt_local_map_destroy(handle: *mut LtLocalMapHandle) {
    if !handle.is_null() {
        drop(Box::from_raw(handle));
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid non-null pointer returned by `lt_local_map_create`.
pub unsafe extern "C" fn lt_local_map_clear(handle: *mut LtLocalMapHandle) {
    if let Some(state) = handle.as_mut() {
        state.map.clear();
    }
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
    let Some(state) = handle.as_mut() else {
        return -1;
    };
    if sensor_origin.is_null() || snapshot_out.is_null() {
        return -1;
    }
    if point_count > 0 && points_xyzh.is_null() {
        return -1;
    }
    let origin = [
        *sensor_origin,
        *sensor_origin.add(1),
        *sensor_origin.add(2),
    ];
    let points = if point_count == 0 {
        &[]
    } else {
        slice::from_raw_parts(points_xyzh, point_count * 4)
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
}

#[cfg(test)]
mod ffi_tests {
    use super::*;

    #[test]
    fn c_abi_create_update_pack_clear_destroy_roundtrip() {
        let cfg = LtLocalMapConfig {
            resolution_m: 0.10,
            size_x: 40,
            size_y: 40,
            size_z: 20,
            max_ray_range_m: 3.0,
            min_range_m: 0.10,
            inflation_radius_m: 0.30,
            inflate_z_min_m: -0.80,
            inflate_z_max_m: -0.20,
            roll_slide_m: 0.20,
        };
        unsafe {
            let h = lt_local_map_create(&cfg);
            assert!(!h.is_null());

            let origin = [0.0f64, 0.0, 0.50];
            let pts: [f32; 8] = [
                1.5, 0.0, 0.01, 0.0, // floor
                1.5, 0.0, 0.45, 0.0, // obstacle
            ];
            let expected_bytes = (40 * 40 * 20 + 7) / 8;
            let mut inf = vec![0u8; expected_bytes];
            let mut meas = vec![0u8; expected_bytes];
            let mut free = vec![0u8; expected_bytes];
            let mut snap = LtLocalMapSnapshot::default();

            // Undersized buffer must return -2
            let rc_small = lt_local_map_update_and_pack(
                h,
                origin.as_ptr(),
                pts.as_ptr(),
                2,
                inf.as_mut_ptr(),
                expected_bytes - 1,
                std::ptr::null_mut(),
                0,
                std::ptr::null_mut(),
                0,
                &mut snap,
            );
            assert_eq!(rc_small, -2);

            let rc = lt_local_map_update_and_pack(
                h,
                origin.as_ptr(),
                pts.as_ptr(),
                2,
                inf.as_mut_ptr(),
                inf.len(),
                meas.as_mut_ptr(),
                meas.len(),
                free.as_mut_ptr(),
                free.len(),
                &mut snap,
            );
            assert_eq!(rc, 0);
            assert_eq!(snap.size_x, 40);
            assert_eq!(snap.bitmap_bytes, expected_bytes);
            assert_eq!(snap.occupied_cells, 2);
            assert_eq!(snap.hit_bounds_count, 2);
            assert!(snap.inflated_cells > 0);
            assert!(snap.known_free_cells > 0);
            assert!(inf.iter().any(|&b| b != 0));
            assert!(meas.iter().any(|&b| b != 0));
            assert!(free.iter().any(|&b| b != 0));

            let mut bounds = vec![LtHitBounds::default(); snap.hit_bounds_count];
            assert_eq!(
                lt_local_map_copy_hit_bounds(h, bounds.as_mut_ptr(), 1),
                -2
            );
            let copied = lt_local_map_copy_hit_bounds(h, bounds.as_mut_ptr(), bounds.len());
            assert_eq!(copied, 2);
            assert!(bounds.iter().any(|b| (b.min_z - 0.01).abs() < 1e-4));
            assert!(bounds.iter().any(|b| (b.max_z - 0.45).abs() < 1e-4));

            lt_local_map_clear(h);
            let rc2 = lt_local_map_update_and_pack(
                h,
                origin.as_ptr(),
                std::ptr::null(),
                0,
                inf.as_mut_ptr(),
                inf.len(),
                std::ptr::null_mut(),
                0,
                std::ptr::null_mut(),
                0,
                &mut snap,
            );
            assert_eq!(rc2, 0);
            assert_eq!(snap.occupied_cells, 0);
            assert_eq!(snap.inflated_cells, 0);

            // Insert floor + elevated obstacle, then clear only the elevated AABB via FFI.
            assert_eq!(
                lt_local_map_update_and_pack(
                    h,
                    origin.as_ptr(),
                    pts.as_ptr(),
                    2,
                    inf.as_mut_ptr(),
                    inf.len(),
                    meas.as_mut_ptr(),
                    meas.len(),
                    std::ptr::null_mut(),
                    0,
                    &mut snap,
                ),
                0
            );
            assert_eq!(snap.occupied_cells, 2);
            let clear_box = LtClearBox {
                min_x: 1.3,
                min_y: -0.2,
                min_z: 0.2,
                max_x: 1.7,
                max_y: 0.2,
                max_z: 1.0,
            };
            assert_eq!(lt_local_map_clear_boxes(h, &clear_box, 1), 0);
            assert_eq!(lt_local_map_clear_boxes(h, std::ptr::null(), 0), 0);
            assert_eq!(lt_local_map_clear_boxes(h, std::ptr::null(), 1), -1);
            assert_eq!(
                lt_local_map_update_and_pack(
                    h,
                    origin.as_ptr(),
                    std::ptr::null(),
                    0,
                    inf.as_mut_ptr(),
                    inf.len(),
                    meas.as_mut_ptr(),
                    meas.len(),
                    std::ptr::null_mut(),
                    0,
                    &mut snap,
                ),
                0
            );
            assert_eq!(snap.occupied_cells, 1);

            lt_local_map_destroy(h);
        }
    }
}
