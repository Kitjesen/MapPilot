use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

use crate::{
    ffi_guard, set_last_error, voxelizer, LtSlamAdaptiveVoxelConfig, LtSlamPoint,
    LtSlamScaleVoxelConfig, LtSlamScaleVoxelStats, LtSlamScaleVoxelizerHandle,
    ScaleAwareVoxelizer, LT_SLAM_ERR_CAPACITY, LT_SLAM_ERR_INVALID_ARG, LT_SLAM_ERR_NULL_PTR,
    LT_SLAM_OK,
};

// ============================================================================
// 2. Scale-Aware Voxelizer, Centroid Filter & Adaptive P-Controller C ABI
// ============================================================================

#[no_mangle]
/// # Safety
/// `config` must be null (uses defaults) or a valid pointer to `LtSlamScaleVoxelConfig`.
pub unsafe extern "C" fn lt_slam_scale_voxelizer_create(
    config: *const LtSlamScaleVoxelConfig,
) -> *mut LtSlamScaleVoxelizerHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let cfg = if config.is_null() {
            LtSlamScaleVoxelConfig::default()
        } else {
            *config
        };
        match ScaleAwareVoxelizer::new(cfg) {
            Some(inner) => Box::into_raw(Box::new(LtSlamScaleVoxelizerHandle { inner })),
            None => {
                set_last_error("invalid LtSlamScaleVoxelConfig");
                std::ptr::null_mut()
            }
        }
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_slam_scale_voxelizer_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a pointer returned by `lt_slam_scale_voxelizer_create`.
pub unsafe extern "C" fn lt_slam_scale_voxelizer_destroy(handle: *mut LtSlamScaleVoxelizerHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_slam_scale_voxelizer_create`.
pub unsafe extern "C" fn lt_slam_scale_voxelizer_reset(
    handle: *mut LtSlamScaleVoxelizerHandle,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null voxelizer handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        h.inner.reset();
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `config` must be valid pointers.
pub unsafe extern "C" fn lt_slam_scale_voxelizer_configure(
    handle: *mut LtSlamScaleVoxelizerHandle,
    config: *const LtSlamScaleVoxelConfig,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(cfg)) = (handle.as_mut(), config.as_ref()) else {
            set_last_error("null voxelizer handle or config");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if h.inner.configure(*cfg) {
            LT_SLAM_OK
        } else {
            set_last_error("invalid LtSlamScaleVoxelConfig");
            LT_SLAM_ERR_INVALID_ARG
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer returned by `lt_slam_scale_voxelizer_create`.
pub unsafe extern "C" fn lt_slam_scale_voxelizer_leaf_size(
    handle: *const LtSlamScaleVoxelizerHandle,
) -> f64 {
    match catch_unwind(AssertUnwindSafe(|| {
        handle.as_ref().map_or(0.0, |h| h.inner.leaf_size())
    })) {
        Ok(v) => v,
        Err(_) => 0.0,
    }
}

#[no_mangle]
/// # Safety
/// All non-null pointers must reference valid memory for their declared capacities.
pub unsafe extern "C" fn lt_slam_scale_voxelize_points(
    handle: *mut LtSlamScaleVoxelizerHandle,
    points: *const LtSlamPoint,
    point_count: usize,
    scan_end_time: f64,
    blind_distance: f64,
    mapping_out: *mut LtSlamPoint,
    mapping_cap: usize,
    estimation_out: *mut LtSlamPoint,
    estimation_cap: usize,
    stats_out: *mut LtSlamScaleVoxelStats,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null voxelizer handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if stats_out.is_null() {
            set_last_error("null stats_out");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if (point_count > 0 && points.is_null())
            || (mapping_cap > 0 && mapping_out.is_null())
            || (estimation_cap > 0 && estimation_out.is_null())
        {
            set_last_error("null buffer pointer in lt_slam_scale_voxelize_points");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let src = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points, point_count)
        };
        let map_dst = if mapping_cap == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(mapping_out, mapping_cap)
        };
        let est_dst = if estimation_cap == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(estimation_out, estimation_cap)
        };
        match h
            .inner
            .process_points(src, scan_end_time, blind_distance, map_dst, est_dst)
        {
            Ok(stats) => {
                *stats_out = stats;
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                if msg.contains("capacity") {
                    LT_SLAM_ERR_CAPACITY
                } else {
                    LT_SLAM_ERR_INVALID_ARG
                }
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `points_buf` must contain `point_count * stride_floats` readable `f32`s.
pub unsafe extern "C" fn lt_slam_scale_voxelize_strided_indices(
    handle: *mut LtSlamScaleVoxelizerHandle,
    points_buf: *const f32,
    point_count: usize,
    stride_floats: usize,
    xyz_offset_floats: usize,
    curvature_offset_floats: usize,
    scan_end_time: f64,
    blind_distance: f64,
    mapping_indices_out: *mut u32,
    mapping_cap: usize,
    estimation_indices_out: *mut u32,
    estimation_cap: usize,
    stats_out: *mut LtSlamScaleVoxelStats,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_mut() else {
            set_last_error("null voxelizer handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if stats_out.is_null() {
            set_last_error("null stats_out");
            return LT_SLAM_ERR_NULL_PTR;
        }
        if (point_count > 0 && points_buf.is_null())
            || (mapping_cap > 0 && mapping_indices_out.is_null())
            || (estimation_cap > 0 && estimation_indices_out.is_null())
        {
            set_last_error("null buffer pointer in lt_slam_scale_voxelize_strided_indices");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let Some(total_floats) = point_count.checked_mul(stride_floats) else {
            set_last_error("point_count * stride_floats overflow");
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let buf = if total_floats == 0 {
            &[]
        } else {
            slice::from_raw_parts(points_buf, total_floats)
        };
        let map_dst = if mapping_cap == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(mapping_indices_out, mapping_cap)
        };
        let est_dst = if estimation_cap == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(estimation_indices_out, estimation_cap)
        };
        match h.inner.process_strided_indices(
            buf,
            point_count,
            stride_floats,
            xyz_offset_floats,
            curvature_offset_floats,
            scan_end_time,
            blind_distance,
            map_dst,
            est_dst,
        ) {
            Ok(stats) => {
                *stats_out = stats;
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                if msg.contains("capacity") {
                    LT_SLAM_ERR_CAPACITY
                } else {
                    LT_SLAM_ERR_INVALID_ARG
                }
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must reference valid memory for their declared capacities.
pub unsafe extern "C" fn lt_slam_voxel_centroid_filter(
    points_in: *const LtSlamPoint,
    point_count: usize,
    leaf_size: f64,
    blind_distance: f64,
    points_out: *mut LtSlamPoint,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if out_count.is_null() {
            set_last_error("null out_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        *out_count = 0;
        if (point_count > 0 && points_in.is_null()) || (out_cap > 0 && points_out.is_null()) {
            set_last_error("null points_in or points_out");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let src = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points_in, point_count)
        };
        let dst = if out_cap == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(points_out, out_cap)
        };
        match voxelizer::voxel_centroid_filter(src, leaf_size, blind_distance, dst) {
            Ok(n) => {
                *out_count = n;
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_CAPACITY
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `points_in` must contain `point_count * stride_floats` readable `f32`s.
pub unsafe extern "C" fn lt_slam_voxel_centroid_filter_strided(
    points_in: *const f32,
    point_count: usize,
    stride_floats: usize,
    xyz_offset_floats: usize,
    intensity_offset_floats: usize,
    normal_offset_floats: usize,
    curvature_offset_floats: usize,
    leaf_size: f64,
    blind_distance: f64,
    points_out: *mut LtSlamPoint,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        if out_count.is_null() {
            set_last_error("null out_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        *out_count = 0;
        if (point_count > 0 && points_in.is_null()) || (out_cap > 0 && points_out.is_null()) {
            set_last_error("null points_in or points_out");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let Some(total_floats) = point_count.checked_mul(stride_floats) else {
            set_last_error("point_count * stride_floats overflow");
            return LT_SLAM_ERR_INVALID_ARG;
        };
        let src = if total_floats == 0 {
            &[]
        } else {
            slice::from_raw_parts(points_in, total_floats)
        };
        let dst = if out_cap == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(points_out, out_cap)
        };
        match voxelizer::voxel_centroid_filter_strided(
            src,
            point_count,
            stride_floats,
            xyz_offset_floats,
            intensity_offset_floats,
            normal_offset_floats,
            curvature_offset_floats,
            leaf_size,
            blind_distance,
            dst,
        ) {
            Ok(n) => {
                *out_count = n;
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                if msg.contains("capacity") {
                    LT_SLAM_ERR_CAPACITY
                } else {
                    LT_SLAM_ERR_INVALID_ARG
                }
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `voxel_inout` and `config_inout` must be valid pointers.
pub unsafe extern "C" fn lt_slam_adaptive_voxel_clamp(
    voxel_inout: *mut f64,
    config_inout: *mut LtSlamAdaptiveVoxelConfig,
) -> i32 {
    ffi_guard(|| {
        let (Some(v), Some(cfg)) = (voxel_inout.as_mut(), config_inout.as_mut()) else {
            set_last_error("null pointer in lt_slam_adaptive_voxel_clamp");
            return LT_SLAM_ERR_NULL_PTR;
        };
        voxelizer::adaptive_voxel_clamp(v, cfg);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `config` must be a valid non-null pointer to `LtSlamAdaptiveVoxelConfig`.
pub unsafe extern "C" fn lt_slam_adaptive_voxel_step(
    current_voxel: f64,
    n_points: usize,
    config: *const LtSlamAdaptiveVoxelConfig,
) -> f64 {
    match catch_unwind(AssertUnwindSafe(|| {
        let Some(cfg) = config.as_ref() else {
            set_last_error("null config in lt_slam_adaptive_voxel_step");
            return current_voxel;
        };
        voxelizer::adaptive_voxel_step(current_voxel, n_points, cfg)
    })) {
        Ok(v) => v,
        Err(_) => current_voxel,
    }
}

