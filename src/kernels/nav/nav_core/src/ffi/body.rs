use std::slice;
use std::sync::Arc;

use crate::body::{
    self, LtNavAabb, LtNavBodyPart, LtNavPose, LtNavPreparedPart, LtNavTerrainSurface, LtNavVec3,
    NavTerrain,
};
use crate::catch_c;

pub struct LtNavTerrainHandle {
    pub(crate) terrain: Arc<NavTerrain>,
}

#[no_mangle]
/// # Safety
/// `part`, `pose`, and `out_prepared` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_body_prepare_part(
    part: *const LtNavBodyPart,
    pose: *const LtNavPose,
    margin: f64,
    horizontal_margin: f64,
    out_prepared: *mut LtNavPreparedPart,
) -> i32 {
    catch_c(-1, || {
        let (Some(p), Some(ps), Some(dst)) = (part.as_ref(), pose.as_ref(), out_prepared.as_mut())
        else {
            return -1;
        };
        *dst = body::prepare_part(p, ps, margin, horizontal_margin);
        0
    })
}

#[no_mangle]
/// # Safety
/// `part`, `pose`, and `out_aabb` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_body_part_bounds(
    part: *const LtNavBodyPart,
    pose: *const LtNavPose,
    margin: f64,
    horizontal_margin: f64,
    out_aabb: *mut LtNavAabb,
) -> i32 {
    catch_c(-1, || {
        let (Some(p), Some(ps), Some(dst)) = (part.as_ref(), pose.as_ref(), out_aabb.as_mut())
        else {
            return -1;
        };
        *dst = body::part_bounds(p, ps, margin, horizontal_margin);
        0
    })
}

#[no_mangle]
/// # Safety
/// `part`, `pose`, and `out_aabb` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_body_primitive_bounds(
    part: *const LtNavBodyPart,
    pose: *const LtNavPose,
    out_aabb: *mut LtNavAabb,
) -> i32 {
    catch_c(-1, || {
        let (Some(p), Some(ps), Some(dst)) = (part.as_ref(), pose.as_ref(), out_aabb.as_mut())
        else {
            return -1;
        };
        *dst = body::primitive_bounds(p, ps);
        0
    })
}

#[no_mangle]
/// # Safety
/// `part` and `pose` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_body_primitive_lowest_z(
    part: *const LtNavBodyPart,
    pose: *const LtNavPose,
) -> f64 {
    catch_c(f64::NAN, || {
        let (Some(p), Some(ps)) = (part.as_ref(), pose.as_ref()) else {
            return f64::NAN;
        };
        body::primitive_lowest_z(p, ps)
    })
}

#[no_mangle]
/// # Safety
/// `prepared` and `occupied` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_body_allows_ground_contact(
    prepared: *const LtNavPreparedPart,
    occupied: *const LtNavAabb,
) -> i32 {
    catch_c(0, || {
        let (Some(p), Some(occ)) = (prepared.as_ref(), occupied.as_ref()) else {
            return 0;
        };
        i32::from(body::allows_ground_contact(p, occ))
    })
}

#[no_mangle]
/// # Safety
/// `pose` and `out_aabb` must be valid non-null pointers; if `part_count > 0`, `parts` must be valid.
pub unsafe extern "C" fn lt_nav_body_bounds(
    parts: *const LtNavBodyPart,
    part_count: usize,
    margin_m: f64,
    horizontal_margin_m: f64,
    pose: *const LtNavPose,
    out_aabb: *mut LtNavAabb,
) -> i32 {
    catch_c(-1, || {
        let (Some(ps), Some(dst)) = (pose.as_ref(), out_aabb.as_mut()) else {
            return -1;
        };
        if part_count > 0 && parts.is_null() {
            return -1;
        }
        let slice = if part_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(parts, part_count)
        };
        *dst = body::body_bounds(slice, margin_m, horizontal_margin_m, ps);
        0
    })
}

#[no_mangle]
/// # Safety
/// `part`, `pose`, and `box_aabb` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_body_intersects_part(
    part: *const LtNavBodyPart,
    pose: *const LtNavPose,
    box_aabb: *const LtNavAabb,
    margin: f64,
    horizontal_margin: f64,
) -> i32 {
    catch_c(0, || {
        let (Some(p), Some(ps), Some(b)) = (part.as_ref(), pose.as_ref(), box_aabb.as_ref()) else {
            return 0;
        };
        i32::from(body::intersects_part(p, ps, b, margin, horizontal_margin))
    })
}

#[no_mangle]
/// # Safety
/// `prepared` and `box_aabb` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_body_intersects_prepared(
    prepared: *const LtNavPreparedPart,
    box_aabb: *const LtNavAabb,
) -> i32 {
    catch_c(0, || {
        let (Some(p), Some(b)) = (prepared.as_ref(), box_aabb.as_ref()) else {
            return 0;
        };
        i32::from(body::intersects_prepared(p, b))
    })
}

#[no_mangle]
pub extern "C" fn lt_nav_body_shortest_yaw_delta(from: f64, to: f64) -> f64 {
    catch_c(0.0, || body::shortest_yaw_delta(from, to))
}

#[no_mangle]
/// # Safety
/// If `part_count > 0`, `parts` must point to `part_count` valid `LtNavBodyPart` values.
pub unsafe extern "C" fn lt_nav_body_sweep_radius(
    parts: *const LtNavBodyPart,
    part_count: usize,
    margin_m: f64,
    horizontal_margin_m: f64,
) -> f64 {
    catch_c(0.0, || {
        if part_count > 0 && parts.is_null() {
            return 0.0;
        }
        let slice = if part_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(parts, part_count)
        };
        body::sweep_radius(slice, margin_m, horizontal_margin_m)
    })
}

#[no_mangle]
/// # Safety
/// `from` and `to` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_body_sweep_bound(
    radius: f64,
    from: *const LtNavPose,
    to: *const LtNavPose,
) -> f64 {
    catch_c(0.0, || {
        let (Some(f), Some(t)) = (from.as_ref(), to.as_ref()) else {
            return 0.0;
        };
        body::sweep_bound(radius, f, t)
    })
}

#[no_mangle]
/// # Safety
/// `part` must be a valid non-null pointer.
pub unsafe extern "C" fn lt_nav_body_validate_part(part: *const LtNavBodyPart) -> i32 {
    catch_c(-1, || {
        let Some(p) = part.as_ref() else {
            return -1;
        };
        body::validate_part(p)
    })
}

#[no_mangle]
/// # Safety
/// `part`, `pose`, and `surface` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_body_primitive_plane_clearance(
    part: *const LtNavBodyPart,
    pose: *const LtNavPose,
    surface: *const LtNavTerrainSurface,
    margin: f64,
) -> f64 {
    catch_c(f64::NAN, || {
        let (Some(p), Some(ps), Some(s)) = (part.as_ref(), pose.as_ref(), surface.as_ref()) else {
            return f64::NAN;
        };
        body::primitive_plane_clearance(p, ps, s, margin)
    })
}

#[no_mangle]
/// # Safety
/// `surface` must be a valid non-null pointer.
pub unsafe extern "C" fn lt_nav_terrain_surface_height_at(
    surface: *const LtNavTerrainSurface,
    x: f64,
    y: f64,
) -> f64 {
    catch_c(f64::NAN, || {
        let Some(s) = surface.as_ref() else {
            return f64::NAN;
        };
        body::terrain_surface_height_at(s, x, y)
    })
}

#[no_mangle]
/// # Safety
/// If `count > 0`, `points` must point to `count` valid `LtNavVec3` entries.
pub unsafe extern "C" fn lt_nav_terrain_create_points(
    points: *const LtNavVec3,
    count: usize,
    sample_resolution_m: f64,
) -> *mut LtNavTerrainHandle {
    catch_c(std::ptr::null_mut(), || {
        if count > 0 && points.is_null() {
            return std::ptr::null_mut();
        }
        let slice = if count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points, count)
        };
        match NavTerrain::from_points(slice, sample_resolution_m) {
            Some(terrain) => Box::into_raw(Box::new(LtNavTerrainHandle {
                terrain: Arc::new(terrain),
            })),
            None => std::ptr::null_mut(),
        }
    })
}

#[no_mangle]
/// # Safety
/// If `count > 0`, `boxes` must point to `count` valid `LtNavAabb` entries.
pub unsafe extern "C" fn lt_nav_terrain_create_hit_bounds(
    boxes: *const LtNavAabb,
    count: usize,
    sample_resolution_m: f64,
) -> *mut LtNavTerrainHandle {
    catch_c(std::ptr::null_mut(), || {
        if count > 0 && boxes.is_null() {
            return std::ptr::null_mut();
        }
        let slice = if count == 0 {
            &[]
        } else {
            slice::from_raw_parts(boxes, count)
        };
        match NavTerrain::from_hit_bounds(slice, sample_resolution_m) {
            Some(terrain) => Box::into_raw(Box::new(LtNavTerrainHandle {
                terrain: Arc::new(terrain),
            })),
            None => std::ptr::null_mut(),
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or previously returned by `lt_nav_terrain_create_*`.
pub unsafe extern "C" fn lt_nav_terrain_destroy(handle: *mut LtNavTerrainHandle) {
    catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid non-null pointer.
pub unsafe extern "C" fn lt_nav_terrain_resolution(handle: *const LtNavTerrainHandle) -> f64 {
    catch_c(0.0, || {
        handle.as_ref().map_or(0.0, |h| h.terrain.resolution())
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `part`, and `occupied` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_terrain_hit_bounds_clear(
    handle: *const LtNavTerrainHandle,
    part: *const LtNavPreparedPart,
    occupied: *const LtNavAabb,
) -> i32 {
    catch_c(0, || {
        let (Some(h), Some(p), Some(occ)) = (handle.as_ref(), part.as_ref(), occupied.as_ref())
        else {
            return 0;
        };
        i32::from(h.terrain.hit_bounds_clear(p, occ))
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `expected`, and `out_surface` must be valid non-null pointers.
pub unsafe extern "C" fn lt_nav_terrain_fit_surface(
    handle: *const LtNavTerrainHandle,
    expected: *const LtNavVec3,
    height_tolerance_m: f64,
    radius_m: f64,
    classification: u8,
    out_surface: *mut LtNavTerrainSurface,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(exp), Some(dst)) =
            (handle.as_ref(), expected.as_ref(), out_surface.as_mut())
        else {
            return -1;
        };
        match h
            .terrain
            .fit_surface(*exp, height_tolerance_m, radius_m, classification != 0)
        {
            Some(surf) => {
                *dst = surf;
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle`, `occupied`, and `surface` must be valid non-null pointers;
/// `max_positive_residual_out` may be null.
pub unsafe extern "C" fn lt_nav_terrain_explains(
    handle: *const LtNavTerrainHandle,
    occupied: *const LtNavAabb,
    surface: *const LtNavTerrainSurface,
    max_positive_residual_out: *mut f64,
) -> i32 {
    catch_c(0, || {
        if let Some(out) = max_positive_residual_out.as_mut() {
            *out = 0.0;
        }
        let (Some(h), Some(occ), Some(surf)) = (handle.as_ref(), occupied.as_ref(), surface.as_ref())
        else {
            return 0;
        };
        match h.terrain.explains(occ, surf) {
            Some(max_pos) => {
                if let Some(out) = max_positive_residual_out.as_mut() {
                    *out = max_pos;
                }
                1
            }
            None => 0,
        }
    })
}
