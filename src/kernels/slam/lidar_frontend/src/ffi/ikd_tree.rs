use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;
use std::sync::RwLock;

use crate::{
    ffi_guard, set_last_error, IkdTree, LtSlamIkdBox, LtSlamIkdTreeConfig,
    LtSlamIkdTreeHandle, LtSlamIkdTreeStats, LtSlamPoint, LT_SLAM_ERR_CAPACITY,
    LT_SLAM_ERR_INVALID_ARG, LT_SLAM_ERR_NULL_PTR, LT_SLAM_ERR_PANIC, LT_SLAM_OK,
};

// ============================================================================
// 4. Arena-Indexed Dynamic 3D ikd-Tree C ABI
// ============================================================================

#[no_mangle]
/// # Safety
/// `config` must be null (uses defaults) or a valid pointer to `LtSlamIkdTreeConfig`.
pub unsafe extern "C" fn lt_slam_ikdtree_create(
    config: *const LtSlamIkdTreeConfig,
) -> *mut LtSlamIkdTreeHandle {
    match catch_unwind(AssertUnwindSafe(|| {
        let cfg = if config.is_null() {
            LtSlamIkdTreeConfig::default()
        } else {
            *config
        };
        match IkdTree::new(cfg) {
            Some(tree) => Box::into_raw(Box::new(LtSlamIkdTreeHandle {
                inner: RwLock::new(tree),
            })),
            None => {
                set_last_error("invalid LtSlamIkdTreeConfig");
                std::ptr::null_mut()
            }
        }
    })) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic in lt_slam_ikdtree_create");
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or returned by `lt_slam_ikdtree_create`.
pub unsafe extern "C" fn lt_slam_ikdtree_destroy(handle: *mut LtSlamIkdTreeHandle) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    }));
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_slam_ikdtree_create`.
pub unsafe extern "C" fn lt_slam_ikdtree_reset(handle: *mut LtSlamIkdTreeHandle) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdtree handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        let Ok(mut tree) = h.inner.write() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        tree.reset();
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `config` must be valid pointers.
pub unsafe extern "C" fn lt_slam_ikdtree_configure(
    handle: *mut LtSlamIkdTreeHandle,
    config: *const LtSlamIkdTreeConfig,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(cfg)) = (handle.as_ref(), config.as_ref()) else {
            set_last_error("null ikdtree handle or config");
            return LT_SLAM_ERR_NULL_PTR;
        };
        let Ok(mut tree) = h.inner.write() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        if tree.configure(*cfg) {
            LT_SLAM_OK
        } else {
            set_last_error("invalid LtSlamIkdTreeConfig");
            LT_SLAM_ERR_INVALID_ARG
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_slam_ikdtree_create`.
pub unsafe extern "C" fn lt_slam_ikdtree_set_balance_param(
    handle: *mut LtSlamIkdTreeHandle,
    balance_param: f32,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdtree handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        let Ok(mut tree) = h.inner.write() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        if tree.set_balance_criterion_param(balance_param) {
            LT_SLAM_OK
        } else {
            set_last_error("invalid balance_param");
            LT_SLAM_ERR_INVALID_ARG
        }
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be a valid pointer returned by `lt_slam_ikdtree_create`.
pub unsafe extern "C" fn lt_slam_ikdtree_set_downsample_param(
    handle: *mut LtSlamIkdTreeHandle,
    downsample_size: f32,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdtree handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        let Ok(mut tree) = h.inner.write() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        if tree.set_downsample_param(downsample_size) {
            LT_SLAM_OK
        } else {
            set_last_error("invalid downsample_size");
            LT_SLAM_ERR_INVALID_ARG
        }
    })
}

#[no_mangle]
/// # Safety
/// `points` must reference `point_count` readable `LtSlamPoint`s when `point_count > 0`.
pub unsafe extern "C" fn lt_slam_ikdtree_build(
    handle: *mut LtSlamIkdTreeHandle,
    points: *const LtSlamPoint,
    point_count: usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdtree handle");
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
        let Ok(mut tree) = h.inner.write() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        tree.build(pts);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `points` must reference `point_count` readable `LtSlamPoint`s when `point_count > 0`.
/// `added_out` may be null.
pub unsafe extern "C" fn lt_slam_ikdtree_add_points(
    handle: *mut LtSlamIkdTreeHandle,
    points: *const LtSlamPoint,
    point_count: usize,
    downsample_on: u8,
    added_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdtree handle");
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
        let Ok(mut tree) = h.inner.write() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        let n = tree.add_points(pts, downsample_on != 0);
        if !added_out.is_null() {
            *added_out = n;
        }
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `points` must reference `point_count` readable `LtSlamPoint`s when `point_count > 0`.
/// `deleted_out` may be null.
pub unsafe extern "C" fn lt_slam_ikdtree_delete_points(
    handle: *mut LtSlamIkdTreeHandle,
    points: *const LtSlamPoint,
    point_count: usize,
    deleted_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdtree handle");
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
        let Ok(mut tree) = h.inner.write() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        let n = tree.delete_points(pts);
        if !deleted_out.is_null() {
            *deleted_out = n;
        }
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `boxes` must reference `box_count` readable `LtSlamIkdBox`es when `box_count > 0`.
/// `deleted_out` may be null.
pub unsafe extern "C" fn lt_slam_ikdtree_delete_point_boxes(
    handle: *mut LtSlamIkdTreeHandle,
    boxes: *const LtSlamIkdBox,
    box_count: usize,
    deleted_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdtree handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if box_count > 0 && boxes.is_null() {
            set_last_error("null boxes with non-zero box_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let bxs = if box_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(boxes, box_count)
        };
        let Ok(mut tree) = h.inner.write() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        let n = tree.delete_point_boxes(bxs);
        if !deleted_out.is_null() {
            *deleted_out = n;
        }
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `boxes` must reference `box_count` readable `LtSlamIkdBox`es when `box_count > 0`.
pub unsafe extern "C" fn lt_slam_ikdtree_add_point_boxes(
    handle: *mut LtSlamIkdTreeHandle,
    boxes: *const LtSlamIkdBox,
    box_count: usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdtree handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if box_count > 0 && boxes.is_null() {
            set_last_error("null boxes with non-zero box_count");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let bxs = if box_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(boxes, box_count)
        };
        let Ok(mut tree) = h.inner.write() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        tree.add_point_boxes(bxs);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `points_out` and `dist_sq_out` must hold at least `k` writable slots when `k > 0`.
pub unsafe extern "C" fn lt_slam_ikdtree_nearest_search(
    handle: *const LtSlamIkdTreeHandle,
    qx: f32,
    qy: f32,
    qz: f32,
    k: usize,
    max_dist: f64,
    points_out: *mut LtSlamPoint,
    dist_sq_out: *mut f32,
    found_out: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdtree handle");
            return LT_SLAM_ERR_NULL_PTR;
        };
        if found_out.is_null() {
            set_last_error("null found_out");
            return LT_SLAM_ERR_NULL_PTR;
        }
        *found_out = 0;
        if k == 0 {
            return LT_SLAM_OK;
        }
        if points_out.is_null() || dist_sq_out.is_null() {
            set_last_error("null points_out or dist_sq_out");
            return LT_SLAM_ERR_NULL_PTR;
        }
        let pts_dst = slice::from_raw_parts_mut(points_out, k);
        let d2_dst = slice::from_raw_parts_mut(dist_sq_out, k);
        let Ok(tree) = h.inner.read() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        *found_out = tree.nearest_search([qx, qy, qz], k, max_dist, pts_dst, d2_dst);
        LT_SLAM_OK
    })
}

#[no_mangle]
/// # Safety
/// `bbox` and `out_count` must be valid pointers. `points_out` must hold `out_cap` slots if `out_cap > 0`.
/// Always writes exact matching count to `*out_count`; returns `LT_SLAM_ERR_CAPACITY` if `out_cap < *out_count`.
pub unsafe extern "C" fn lt_slam_ikdtree_box_search(
    handle: *const LtSlamIkdTreeHandle,
    bbox: *const LtSlamIkdBox,
    points_out: *mut LtSlamPoint,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(b)) = (handle.as_ref(), bbox.as_ref()) else {
            set_last_error("null ikdtree handle or bbox");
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
        let Ok(tree) = h.inner.read() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        let count = tree.box_search_into(b, dst);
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
/// `out_count` must be valid; `points_out` must hold `out_cap` slots if `out_cap > 0`.
pub unsafe extern "C" fn lt_slam_ikdtree_radius_search(
    handle: *const LtSlamIkdTreeHandle,
    qx: f32,
    qy: f32,
    qz: f32,
    radius: f32,
    points_out: *mut LtSlamPoint,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdtree handle");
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
        let Ok(tree) = h.inner.read() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        let count = tree.radius_search_into([qx, qy, qz], radius, dst);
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
/// `out_count` must be valid; `points_out` must hold `out_cap` slots if `out_cap > 0`.
pub unsafe extern "C" fn lt_slam_ikdtree_snapshot(
    handle: *const LtSlamIkdTreeHandle,
    points_out: *mut LtSlamPoint,
    out_cap: usize,
    out_count: *mut usize,
) -> i32 {
    ffi_guard(|| {
        let Some(h) = handle.as_ref() else {
            set_last_error("null ikdtree handle");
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
        let Ok(tree) = h.inner.read() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        let count = tree.snapshot_into(dst);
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
/// `handle` must be null or a valid `LtSlamIkdTreeHandle` pointer.
pub unsafe extern "C" fn lt_slam_ikdtree_size(handle: *const LtSlamIkdTreeHandle) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .and_then(|h| h.inner.read().ok().map(|t| t.tree_size()))
            .unwrap_or(0)
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid `LtSlamIkdTreeHandle` pointer.
pub unsafe extern "C" fn lt_slam_ikdtree_validnum(handle: *const LtSlamIkdTreeHandle) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .and_then(|h| h.inner.read().ok().map(|t| t.valid_num()))
            .unwrap_or(0)
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid `LtSlamIkdTreeHandle` pointer.
pub unsafe extern "C" fn lt_slam_ikdtree_removed_points(
    handle: *const LtSlamIkdTreeHandle,
) -> usize {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .and_then(|h| h.inner.read().ok().map(|t| t.removed_points()))
            .unwrap_or(0)
    })) {
        Ok(n) => n,
        Err(_) => 0,
    }
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid `LtSlamIkdTreeHandle` pointer.
pub unsafe extern "C" fn lt_slam_ikdtree_empty(handle: *const LtSlamIkdTreeHandle) -> u8 {
    match catch_unwind(AssertUnwindSafe(|| {
        handle
            .as_ref()
            .and_then(|h| h.inner.read().ok().map(|t| u8::from(t.is_empty())))
            .unwrap_or(1)
    })) {
        Ok(v) => v,
        Err(_) => 1,
    }
}

#[no_mangle]
/// # Safety
/// `handle` and `out` must be valid pointers.
pub unsafe extern "C" fn lt_slam_ikdtree_stats(
    handle: *const LtSlamIkdTreeHandle,
    out: *mut LtSlamIkdTreeStats,
) -> i32 {
    ffi_guard(|| {
        let (Some(h), Some(dst)) = (handle.as_ref(), out.as_mut()) else {
            set_last_error("null ikdtree handle or stats out");
            return LT_SLAM_ERR_NULL_PTR;
        };
        let Ok(tree) = h.inner.read() else {
            set_last_error("poisoned ikdtree lock");
            return LT_SLAM_ERR_PANIC;
        };
        *dst = tree.stats();
        LT_SLAM_OK
    })
}

