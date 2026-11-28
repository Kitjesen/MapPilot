use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;
use std::sync::Mutex;

use crate::{
    ffi_guard, math, set_last_error, IkdMap, LtSlamHybridMapPoint, LtSlamHybridPointBucketSpan,
    LtSlamIkdBox, LtSlamIkdMapAddResult, LtSlamIkdMapConfig, LtSlamIkdMapHandle,
    LtSlamPlaneBatchCounts, LtSlamPlaneBatchHandle, LtSlamPoint, LtSlamProbabilityPlane,
    VoxelMapConfig, LT_SLAM_ERR_CAPACITY, LT_SLAM_ERR_INVALID_ARG, LT_SLAM_ERR_NULL_PTR,
    LT_SLAM_ERR_PANIC, LT_SLAM_OK,
};

// ============================================================================
// 6. IkdMap 3-Level Adaptive Probability-Plane Octree C ABI
// ============================================================================

#[no_mangle]
/// # Safety
/// `config` may be null (uses defaults) or point to a valid `LtSlamIkdMapConfig`.
pub unsafe extern "C" fn lt_slam_ikdmap_create(
    config: *const LtSlamIkdMapConfig,
) -> *mut LtSlamIkdMapHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let cfg = if config.is_null() {
            LtSlamIkdMapConfig::default()
        } else {
            *config
        };
        match IkdMap::new(cfg) {
            Some(inner) => Box::into_raw(Box::new(LtSlamIkdMapHandle {
                inner: Mutex::new(inner),
            })),
            None => {
                set_last_error("invalid LtSlamIkdMapConfig");
                std::ptr::null_mut()
            }
        }
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_slam_ikdmap_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a pointer returned by `lt_slam_ikdmap_create`.
pub unsafe extern "C" fn lt_slam_ikdmap_destroy(handle: *mut LtSlamIkdMapHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid `LtSlamIkdMapHandle` pointer.
pub unsafe extern "C" fn lt_slam_ikdmap_init(
    handle: *mut LtSlamIkdMapHandle,
    map_resolution: f64,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdmap handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        let Ok(mut map) = h.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return LT_SLAM_ERR_PANIC;
        };
        if map.init(map_resolution) {
            LT_SLAM_OK
        } else {
            set_last_error("invalid map_resolution");
            LT_SLAM_ERR_INVALID_ARG
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid `LtSlamIkdMapHandle` pointer.
pub unsafe extern "C" fn lt_slam_ikdmap_reset(handle: *mut LtSlamIkdMapHandle) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdmap handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        let Ok(mut map) = h.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return LT_SLAM_ERR_PANIC;
        };
        map.reset();
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid `LtSlamIkdMapHandle` pointer.
pub unsafe extern "C" fn lt_slam_ikdmap_enable_voxel_map(
    handle: *mut LtSlamIkdMapHandle,
    root_voxel_size_m: f64,
    max_layer: i32,
    max_points_per_cell: usize,
    plane_fit_rmse_threshold: f64,
    hybrid_enabled: u8,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdmap handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        let Ok(mut map) = h.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return LT_SLAM_ERR_PANIC;
        };
        let cfg = VoxelMapConfig {
            root_voxel_size_m,
            max_layer,
            max_points_per_cell,
            plane_fit_rmse_threshold,
            hybrid_enabled: hybrid_enabled != 0,
            ..VoxelMapConfig::default()
        };
        match map.enable_voxel_map(cfg) {
            Ok(()) => LT_SLAM_OK,
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// `points` must hold `point_count` elements when `point_count > 0`;
/// `covs_rm` may be null (zero covariances) or hold `point_count * 9` `f64`s.
pub unsafe extern "C" fn lt_slam_ikdmap_add(
    handle: *mut LtSlamIkdMapHandle,
    points: *const LtSlamPoint,
    covs_rm: *const f64,
    point_count: usize,
    result_out: *mut LtSlamIkdMapAddResult,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdmap handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if point_count > 0 && points.is_null() {
            set_last_error("null points with non-zero point_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let pts = if point_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(points, point_count)
        };
        let covs_opt = if covs_rm.is_null() {
            None
        } else {
            let Some(cov_len) = point_count.checked_mul(9) else {
                set_last_error("point_count * 9 overflow");
                return LT_SLAM_ERR_INVALID_ARG;
            };
            Some(if cov_len == 0 {
                &[][..]
            } else {
                slice::from_raw_parts(covs_rm, cov_len)
            })
        };
        let Ok(mut map) = h.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return LT_SLAM_ERR_PANIC;
        };
        match map.add(pts, covs_opt) {
            Ok(res) => {
                if let Some(dst) = result_out.as_mut() {
                    *dst = res;
                }
                LT_SLAM_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_SLAM_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
/// # Safety
/// Non-null output buffers must have at least their declared capacities.
pub unsafe extern "C" fn lt_slam_ikdmap_last_add_sync(
    handle: *const LtSlamIkdMapHandle,
    need_ds_out: *mut LtSlamPoint,
    need_ds_cap: usize,
    no_ds_out: *mut LtSlamPoint,
    no_ds_cap: usize,
    pruned_out: *mut LtSlamPoint,
    pruned_cap: usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdmap handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        let Ok(map) = h.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return LT_SLAM_ERR_PANIC;
        };
        let (need_ds, no_ds, pruned) = map.last_add_deltas();
        if !need_ds.is_empty() {
            if need_ds_out.is_null() {
                set_last_error("null need_ds_out");
                return LT_SLAM_ERR_NULL_PTR;
            }
            if need_ds_cap < need_ds.len() {
                set_last_error("need_ds_out capacity too small");
                return LT_SLAM_ERR_CAPACITY;
            }
            slice::from_raw_parts_mut(need_ds_out, need_ds.len()).copy_from_slice(need_ds);
        }
        if !no_ds.is_empty() {
            if no_ds_out.is_null() {
                set_last_error("null no_ds_out");
                return LT_SLAM_ERR_NULL_PTR;
            }
            if no_ds_cap < no_ds.len() {
                set_last_error("no_ds_out capacity too small");
                return LT_SLAM_ERR_CAPACITY;
            }
            slice::from_raw_parts_mut(no_ds_out, no_ds.len()).copy_from_slice(no_ds);
        }
        if !pruned.is_empty() {
            if pruned_out.is_null() {
                set_last_error("null pruned_out");
                return LT_SLAM_ERR_NULL_PTR;
            }
            if pruned_cap < pruned.len() {
                set_last_error("pruned_out capacity too small");
                return LT_SLAM_ERR_CAPACITY;
            }
            slice::from_raw_parts_mut(pruned_out, pruned.len()).copy_from_slice(pruned);
        }
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `current_pos` must point to 3 `f64`s; if non-null, `removed_boxes_out` must hold 3 `LtSlamIkdBox`es.
pub unsafe extern "C" fn lt_slam_ikdmap_remove_far(
    handle: *mut LtSlamIkdMapHandle,
    current_pos: *const f64,
    removed_boxes_out: *mut LtSlamIkdBox,
    removed_box_count_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdmap handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if current_pos.is_null() {
            set_last_error("null current_pos");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let pos = [*current_pos, *current_pos.add(1), *current_pos.add(2)];
        if !math::is_finite3(pos) {
            set_last_error("non-finite current_pos");
            return LT_SLAM_ERR_INVALID_ARG;
        }
        let Ok(mut map) = h.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return LT_SLAM_ERR_PANIC;
        };
        let (boxes, count) = map.remove_far(pos);
        if let Some(cnt) = removed_box_count_out.as_mut() {
            *cnt = count;
        }
        if count > 0 && !removed_boxes_out.is_null() {
            let dst = slice::from_raw_parts_mut(removed_boxes_out, count);
            dst.copy_from_slice(&boxes[..count]);
        }
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `cov_rm_out` must hold 9 `f64`s and `found_out` must be valid.
pub unsafe extern "C" fn lt_slam_ikdmap_point_covariance(
    handle: *const LtSlamIkdMapHandle,
    x: f32,
    y: f32,
    z: f32,
    cov_rm_out: *mut f64,
    found_out: *mut u8,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdmap handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if cov_rm_out.is_null() || found_out.is_null() {
            set_last_error("null output pointer in lt_slam_ikdmap_point_covariance");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let Ok(map) = h.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return LT_SLAM_ERR_PANIC;
        };
        match map.point_covariance(x, y, z) {
            Some(cov) => {
                slice::from_raw_parts_mut(cov_rm_out, 9).copy_from_slice(&cov);
                *found_out = 1;
            }
            None => {
                *found_out = 0;
            }
        }
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `handle` may be null or a valid `LtSlamIkdMapHandle` pointer.
pub unsafe extern "C" fn lt_slam_ikdmap_covariance_count(
    handle: *const LtSlamIkdMapHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .and_then(|h| h.inner.lock().ok().map(|m| m.covariance_count()))
            .unwrap_or(0)
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or a valid `LtSlamIkdMapHandle` pointer.
pub unsafe extern "C" fn lt_slam_ikdmap_plane_cache_root_count(
    handle: *const LtSlamIkdMapHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .and_then(|h| h.inner.lock().ok().map(|m| m.plane_cache_root_count()))
            .unwrap_or(0)
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or a valid `LtSlamIkdMapHandle` pointer.
pub unsafe extern "C" fn lt_slam_ikdmap_point_bucket_count(
    handle: *const LtSlamIkdMapHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .and_then(|h| h.inner.lock().ok().map(|m| m.point_bucket_count()))
            .unwrap_or(0)
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` may be null or a valid `LtSlamIkdMapHandle` pointer.
pub unsafe extern "C" fn lt_slam_ikdmap_validnum(handle: *const LtSlamIkdMapHandle) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .and_then(|h| h.inner.lock().ok().map(|m| m.valid_num()))
            .unwrap_or(0)
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `out_count` must be valid; `points_out` must hold `out_cap` slots if `out_cap > 0`.
pub unsafe extern "C" fn lt_slam_ikdmap_snapshot(
    handle: *const LtSlamIkdMapHandle,
    points_out: *mut LtSlamPoint,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdmap handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if out_count.is_null() || (out_cap > 0 && points_out.is_null()) {
            set_last_error("null output buffer or out_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let dst = if out_cap == 0 {
            &mut []
        } else {
            slice::from_raw_parts_mut(points_out, out_cap)
        };
        let Ok(map) = h.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return LT_SLAM_ERR_PANIC;
        };
        let count = map.snapshot_into(dst);
        *out_count = count;
        if count > out_cap {
            LT_SLAM_ERR_CAPACITY
        } else {
            LT_SLAM_OK
        }
    })
}

#[no_mangle]
/// # Safety
/// `neighbors` must hold `neighbor_count` points when non-zero; `plane_out` and `valid_out` must be valid.
pub unsafe extern "C" fn lt_slam_ikdmap_fit_plane(
    handle: *const LtSlamIkdMapHandle,
    neighbors: *const LtSlamPoint,
    neighbor_count: usize,
    max_rmse: f64,
    plane_out: *mut LtSlamProbabilityPlane,
    valid_out: *mut u8,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdmap handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if plane_out.is_null() || valid_out.is_null() || (neighbor_count > 0 && neighbors.is_null())
        {
            set_last_error("null pointer in lt_slam_ikdmap_fit_plane");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let slice_pts = if neighbor_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(neighbors, neighbor_count)
        };
        let Ok(map) = h.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return LT_SLAM_ERR_PANIC;
        };
        match map.fit_plane(slice_pts, max_rmse) {
            Some(plane) => {
                *plane_out = plane;
                *valid_out = 1;
            }
            None => {
                *valid_out = 0;
            }
        }
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// All non-null pointers must reference valid memory for their declared counts.
pub unsafe extern "C" fn lt_slam_ikdmap_plane_candidates(
    handle: *mut LtSlamIkdMapHandle,
    query: *const LtSlamPoint,
    nearest_points: *const LtSlamPoint,
    nearest_count: usize,
    max_rmse: f64,
    planes_out: *mut LtSlamProbabilityPlane,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(q)) = (handle.as_ref(), query.as_ref()) else {
            set_last_error("null ikdmap handle or query");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if out_count.is_null()
            || (nearest_count > 0 && nearest_points.is_null())
            || (out_cap > 0 && planes_out.is_null())
        {
            set_last_error("null buffer in lt_slam_ikdmap_plane_candidates");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let near = if nearest_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(nearest_points, nearest_count)
        };
        let Ok(mut map) = h.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return LT_SLAM_ERR_PANIC;
        };
        let planes = map.plane_candidates_single(q, near, max_rmse);
        *out_count = planes.len();
        if planes.len() > out_cap {
            return LT_SLAM_ERR_CAPACITY;
        }
        if !planes.is_empty() {
            slice::from_raw_parts_mut(planes_out, planes.len()).copy_from_slice(&planes);
        }
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// All array pointers must reference valid memory for their declared counts.
pub unsafe extern "C" fn lt_slam_ikdmap_plane_candidates_batch(
    handle: *mut LtSlamIkdMapHandle,
    queries: *const LtSlamPoint,
    query_count: usize,
    nearest_flat: *const LtSlamPoint,
    nearest_flat_count: usize,
    nearest_offsets: *const usize,
    eligible: *const u8,
    max_rmse: f64,
    include_point_candidates: u8,
) -> *mut LtSlamPlaneBatchHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdmap handle");
            return std::ptr::null_mut();
        };
        if nearest_offsets.is_null()
            || (query_count > 0 && (queries.is_null() || eligible.is_null()))
            || (nearest_flat_count > 0 && nearest_flat.is_null())
        {
            set_last_error("null buffer in lt_slam_ikdmap_plane_candidates_batch");
            return std::ptr::null_mut();
        }
        let q_slice = if query_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(queries, query_count)
        };
        let n_slice = if nearest_flat_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(nearest_flat, nearest_flat_count)
        };
        let off_slice = slice::from_raw_parts(nearest_offsets, query_count + 1);
        let elig_slice = if query_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(eligible, query_count)
        };
        let Ok(mut map) = h.inner.lock() else {
            set_last_error("poisoned ikdmap lock");
            return std::ptr::null_mut();
        };
        match map.plane_candidates_batch(
            q_slice,
            n_slice,
            off_slice,
            elig_slice,
            max_rmse,
            include_point_candidates != 0,
        ) {
            Ok(batch) => Box::into_raw(Box::new(LtSlamPlaneBatchHandle { inner: batch })),
            Err(msg) => {
                set_last_error(msg);
                std::ptr::null_mut()
            }
        }
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_slam_ikdmap_plane_candidates_batch");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `batch` and `counts_out` must be valid pointers.
pub unsafe extern "C" fn lt_slam_plane_batch_counts(
    batch: *const LtSlamPlaneBatchHandle,
    counts_out: *mut LtSlamPlaneBatchCounts,
) -> i32 {
    ffi_guard(|| {
        let (Some(b), Some(dst)) = (batch.as_ref(), counts_out.as_mut()) else {
            set_last_error("null batch or counts_out");
            return LT_SLAM_ERR_NULL_PTR;
        };
        *dst = b.inner.counts();
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// All non-empty output buffers must be allocated with sizes matching `lt_slam_plane_batch_counts`.
pub unsafe extern "C" fn lt_slam_plane_batch_read(
    batch: *const LtSlamPlaneBatchHandle,
    planes_out: *mut LtSlamProbabilityPlane,
    cand_offsets_out: *mut usize,
    cand_indices_out: *mut usize,
    buckets_out: *mut LtSlamHybridPointBucketSpan,
    bucket_pts_out: *mut LtSlamHybridMapPoint,
    bucket_idx_offsets_out: *mut usize,
    bucket_indices_out: *mut usize,
    cand_roots_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(b) = batch.as_ref() else {
            set_last_error("null batch handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        let inner = &b.inner;
        if !inner.planes.is_empty() {
            if planes_out.is_null() {
                set_last_error("null planes_out");
                return LT_SLAM_ERR_NULL_PTR;
            }
            slice::from_raw_parts_mut(planes_out, inner.planes.len())
                .copy_from_slice(&inner.planes);
        }
        if !inner.candidate_offsets.is_empty() && !cand_offsets_out.is_null() {
            slice::from_raw_parts_mut(cand_offsets_out, inner.candidate_offsets.len())
                .copy_from_slice(&inner.candidate_offsets);
        }
        if !inner.candidate_indices.is_empty() {
            if cand_indices_out.is_null() {
                set_last_error("null cand_indices_out");
                return LT_SLAM_ERR_NULL_PTR;
            }
            slice::from_raw_parts_mut(cand_indices_out, inner.candidate_indices.len())
                .copy_from_slice(&inner.candidate_indices);
        }
        if !inner.point_buckets.is_empty() {
            if buckets_out.is_null() {
                set_last_error("null buckets_out");
                return LT_SLAM_ERR_NULL_PTR;
            }
            let total_pts: usize = inner.point_buckets.iter().map(|bk| bk.points.len()).sum();
            if total_pts > 0 && bucket_pts_out.is_null() {
                set_last_error("null bucket_pts_out");
                return LT_SLAM_ERR_NULL_PTR;
            }
            let spans = slice::from_raw_parts_mut(buckets_out, inner.point_buckets.len());
            let pts_dst = if total_pts == 0 {
                &mut []
            } else {
                slice::from_raw_parts_mut(bucket_pts_out, total_pts)
            };
            let mut cursor = 0usize;
            for (i, bk) in inner.point_buckets.iter().enumerate() {
                spans[i] = LtSlamHybridPointBucketSpan {
                    minimum: bk.minimum,
                    maximum: bk.maximum,
                    point_offset: cursor,
                    point_count: bk.points.len(),
                };
                if !bk.points.is_empty() {
                    pts_dst[cursor..cursor + bk.points.len()].copy_from_slice(&bk.points);
                    cursor += bk.points.len();
                }
            }
        }
        if !inner.point_bucket_offsets.is_empty() && !bucket_idx_offsets_out.is_null() {
            slice::from_raw_parts_mut(bucket_idx_offsets_out, inner.point_bucket_offsets.len())
                .copy_from_slice(&inner.point_bucket_offsets);
        }
        if !inner.point_bucket_indices.is_empty() {
            if bucket_indices_out.is_null() {
                set_last_error("null bucket_indices_out");
                return LT_SLAM_ERR_NULL_PTR;
            }
            slice::from_raw_parts_mut(bucket_indices_out, inner.point_bucket_indices.len())
                .copy_from_slice(&inner.point_bucket_indices);
        }
        if !inner.candidate_roots.is_empty() && !cand_roots_out.is_null() {
            slice::from_raw_parts_mut(cand_roots_out, inner.candidate_roots.len())
                .copy_from_slice(&inner.candidate_roots);
        }
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `batch` must be null or returned by `lt_slam_ikdmap_plane_candidates_batch`.
pub unsafe extern "C" fn lt_slam_plane_batch_destroy(batch: *mut LtSlamPlaneBatchHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !batch.is_null() {
            drop(Box::from_raw(batch));
        }
    }));
}

