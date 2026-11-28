use std::slice;

use crate::catch_c;
use crate::motion_layer::{
    self, LtDynamicCluster, LtMotionCellQuery, LtMotionLayerConfig, LtMotionLayerStats,
    LtPredictedVolume, LtSensorOrigin, MotionLayer,
};

pub struct LtMotionLayerHandle {
    layer: MotionLayer,
}

#[no_mangle]
/// # Safety
/// `config` may be null (uses defaults) or a valid pointer to `LtMotionLayerConfig`.
pub unsafe extern "C" fn lt_motion_layer_create(
    config: *const LtMotionLayerConfig,
) -> *mut LtMotionLayerHandle {
    catch_c(std::ptr::null_mut(), || {
        let cfg = config.as_ref().copied().unwrap_or_default();
        Box::into_raw(Box::new(LtMotionLayerHandle {
            layer: MotionLayer::new(cfg),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer returned by `lt_motion_layer_create`/`clone`.
pub unsafe extern "C" fn lt_motion_layer_clone(
    handle: *const LtMotionLayerHandle,
) -> *mut LtMotionLayerHandle {
    catch_c(std::ptr::null_mut(), || {
        let Some(src) = handle.as_ref() else {
            return std::ptr::null_mut();
        };
        Box::into_raw(Box::new(LtMotionLayerHandle {
            layer: src.layer.clone(),
        }))
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a pointer previously returned by `lt_motion_layer_create`/`clone`.
pub unsafe extern "C" fn lt_motion_layer_destroy(handle: *mut LtMotionLayerHandle) {
    let _ = catch_c((), || {
        if !handle.is_null() {
            drop(Box::from_raw(handle));
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` and `config` must be valid pointers.
pub unsafe extern "C" fn lt_motion_layer_configure(
    handle: *mut LtMotionLayerHandle,
    config: *const LtMotionLayerConfig,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(cfg)) = (handle.as_mut(), config.as_ref()) else {
            return -1;
        };
        h.layer.configure(*cfg);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_motion_layer_clear(handle: *mut LtMotionLayerHandle) {
    let _ = catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.layer.clear();
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_motion_layer_prune(handle: *mut LtMotionLayerHandle, now_s: f64) {
    let _ = catch_c((), || {
        if let Some(h) = handle.as_mut() {
            h.layer.prune(now_s);
        }
    });
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; if `float_count > 0`, `xyzh` must point to `float_count` readable `f32`s.
pub unsafe extern "C" fn lt_motion_layer_update(
    handle: *mut LtMotionLayerHandle,
    xyzh: *const f32,
    float_count: usize,
    stamp_s: f64,
) -> i32 {
    catch_c(-1, || {
        let Some(h) = handle.as_mut() else {
            return -1;
        };
        if float_count > 0 && xyzh.is_null() {
            return -1;
        }
        let pts = if float_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(xyzh, float_count)
        };
        h.layer.update(pts, stamp_s);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `origin` must be valid; `xyzh` and `dynamic_heights` must be valid for their counts.
pub unsafe extern "C" fn lt_motion_layer_update_from_scan(
    handle: *mut LtMotionLayerHandle,
    origin: *const LtSensorOrigin,
    xyzh: *const f32,
    float_count: usize,
    stamp_s: f64,
    dynamic_heights: *const f32,
    dynamic_heights_count: usize,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(orig)) = (handle.as_mut(), origin.as_ref()) else {
            return -1;
        };
        if float_count > 0 && xyzh.is_null() {
            return -1;
        }
        let pts = if float_count == 0 {
            &[]
        } else {
            slice::from_raw_parts(xyzh, float_count)
        };
        let dh = if !dynamic_heights.is_null() && dynamic_heights_count > 0 {
            Some(slice::from_raw_parts(dynamic_heights, dynamic_heights_count))
        } else {
            None
        };
        h.layer.update_from_scan(*orig, pts, stamp_s, dh);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; if `out_xyzh` is non-null and `out_point_cap > 0`, it must point to
/// at least `out_point_cap * 4` writable `f32`s.
pub unsafe extern "C" fn lt_motion_layer_snapshot(
    handle: *mut LtMotionLayerHandle,
    max_points: usize,
    now_s: f64,
    out_xyzh: *mut f32,
    out_point_cap: usize,
) -> usize {
    catch_c(0, || {
        let Some(h) = handle.as_mut() else {
            return 0;
        };
        let count = h.layer.prepare_snapshot(max_points, now_s);
        if count > 0 && !out_xyzh.is_null() && out_point_cap >= count {
            if let Some(total) = count.checked_mul(4) {
                slice::from_raw_parts_mut(out_xyzh, total)
                    .copy_from_slice(&h.layer.last_points_scratch[..total]);
            }
        }
        count
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; if `out_xyzh` is non-null, it must hold `out_point_cap * 4` `f32`s.
pub unsafe extern "C" fn lt_motion_layer_copy_last_points(
    handle: *const LtMotionLayerHandle,
    out_xyzh: *mut f32,
    out_point_cap: usize,
) -> usize {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        let avail = h.layer.last_points_scratch.len() / 4;
        let count = avail.min(out_point_cap);
        if count == 0 || out_xyzh.is_null() {
            return 0;
        }
        let Some(total) = count.checked_mul(4) else {
            return 0;
        };
        slice::from_raw_parts_mut(out_xyzh, total)
            .copy_from_slice(&h.layer.last_points_scratch[..total]);
        count
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; if `out_xyzh` is non-null, it must hold `out_point_cap * 4` `f32`s.
pub unsafe extern "C" fn lt_motion_layer_snapshot_dynamic(
    handle: *mut LtMotionLayerHandle,
    max_points: usize,
    now_s: f64,
    out_xyzh: *mut f32,
    out_point_cap: usize,
) -> usize {
    catch_c(0, || {
        let Some(h) = handle.as_mut() else {
            return 0;
        };
        let count = h.layer.prepare_snapshot_dynamic(max_points, now_s);
        if count > 0 && !out_xyzh.is_null() && out_point_cap >= count {
            if let Some(total) = count.checked_mul(4) {
                slice::from_raw_parts_mut(out_xyzh, total)
                    .copy_from_slice(&h.layer.last_points_scratch[..total]);
            }
        }
        count
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; if `out_xyzh` is non-null, it must hold `out_point_cap * 4` `f32`s.
pub unsafe extern "C" fn lt_motion_layer_snapshot_predicted_dynamic(
    handle: *mut LtMotionLayerHandle,
    max_points: usize,
    now_s: f64,
    out_xyzh: *mut f32,
    out_point_cap: usize,
) -> usize {
    catch_c(0, || {
        let Some(h) = handle.as_mut() else {
            return 0;
        };
        let count = h.layer.prepare_snapshot_predicted_dynamic(max_points, now_s);
        if count > 0 && !out_xyzh.is_null() && out_point_cap >= count {
            if let Some(total) = count.checked_mul(4) {
                slice::from_raw_parts_mut(out_xyzh, total)
                    .copy_from_slice(&h.layer.last_points_scratch[..total]);
            }
        }
        count
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; if `out_clusters` is non-null, it must hold `out_cluster_cap` structs.
pub unsafe extern "C" fn lt_motion_layer_dynamic_clusters(
    handle: *mut LtMotionLayerHandle,
    max_clusters: usize,
    now_s: f64,
    out_clusters: *mut LtDynamicCluster,
    out_cluster_cap: usize,
) -> usize {
    catch_c(0, || {
        let Some(h) = handle.as_mut() else {
            return 0;
        };
        let count = h.layer.prepare_dynamic_clusters(max_clusters, now_s);
        if count > 0 && !out_clusters.is_null() && out_cluster_cap >= count {
            slice::from_raw_parts_mut(out_clusters, count)
                .copy_from_slice(&h.layer.last_clusters_scratch[..count]);
        }
        count
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; if `out_clusters` is non-null, it must hold `out_cluster_cap` structs.
pub unsafe extern "C" fn lt_motion_layer_copy_last_clusters(
    handle: *const LtMotionLayerHandle,
    out_clusters: *mut LtDynamicCluster,
    out_cluster_cap: usize,
) -> usize {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        let count = h.layer.last_clusters_scratch.len().min(out_cluster_cap);
        if count == 0 || out_clusters.is_null() {
            return 0;
        }
        slice::from_raw_parts_mut(out_clusters, count)
            .copy_from_slice(&h.layer.last_clusters_scratch[..count]);
        count
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; if `out_volumes` is non-null, it must hold `out_volume_cap` structs.
pub unsafe extern "C" fn lt_motion_layer_predicted_volumes(
    handle: *mut LtMotionLayerHandle,
    now_s: f64,
    out_volumes: *mut LtPredictedVolume,
    out_volume_cap: usize,
) -> usize {
    catch_c(0, || {
        let Some(h) = handle.as_mut() else {
            return 0;
        };
        let count = h.layer.prepare_predicted_volumes(now_s);
        if count > 0 && !out_volumes.is_null() && out_volume_cap >= count {
            slice::from_raw_parts_mut(out_volumes, count)
                .copy_from_slice(&h.layer.last_volumes_scratch[..count]);
        }
        count
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be valid; if `out_volumes` is non-null, it must hold `out_volume_cap` structs.
pub unsafe extern "C" fn lt_motion_layer_copy_last_volumes(
    handle: *const LtMotionLayerHandle,
    out_volumes: *mut LtPredictedVolume,
    out_volume_cap: usize,
) -> usize {
    catch_c(0, || {
        let Some(h) = handle.as_ref() else {
            return 0;
        };
        let count = h.layer.last_volumes_scratch.len().min(out_volume_cap);
        if count == 0 || out_volumes.is_null() {
            return 0;
        }
        slice::from_raw_parts_mut(out_volumes, count)
            .copy_from_slice(&h.layer.last_volumes_scratch[..count]);
        count
    })
}

#[no_mangle]
/// # Safety
/// `handle` and `out_query` must be valid pointers.
pub unsafe extern "C" fn lt_motion_layer_query(
    handle: *const LtMotionLayerHandle,
    x: f32,
    y: f32,
    z: f32,
    now_s: f64,
    out_query: *mut LtMotionCellQuery,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(out)) = (handle.as_ref(), out_query.as_mut()) else {
            return -1;
        };
        *out = h.layer.query(x, y, z, now_s);
        0
    })
}

#[no_mangle]
/// # Safety
/// `handle` must be null or a valid pointer.
pub unsafe extern "C" fn lt_motion_layer_size(handle: *const LtMotionLayerHandle) -> usize {
    catch_c(0, || handle.as_ref().map_or(0, |h| h.layer.size()))
}

#[no_mangle]
/// # Safety
/// `handle` and `out_stats` must be valid pointers.
pub unsafe extern "C" fn lt_motion_layer_stats(
    handle: *const LtMotionLayerHandle,
    out_stats: *mut LtMotionLayerStats,
) -> i32 {
    catch_c(-1, || {
        let (Some(h), Some(out)) = (handle.as_ref(), out_stats.as_mut()) else {
            return -1;
        };
        *out = h.layer.stats();
        0
    })
}

#[no_mangle]
/// # Safety
/// `predicted_xyzh` (`predicted_floats` `f32`s) and `out_xyzh` (`out_point_cap * 4` `f32`s)
/// must be valid pointers when their counts are non-zero.
pub unsafe extern "C" fn lt_motion_layer_filter_predicted_cloud(
    predicted_xyzh: *const f32,
    predicted_floats: usize,
    max_prediction_points: usize,
    out_xyzh: *mut f32,
    out_point_cap: usize,
) -> usize {
    catch_c(0, || {
        if predicted_floats < 4 || max_prediction_points == 0 || out_point_cap == 0 {
            return 0;
        }
        if predicted_xyzh.is_null() || out_xyzh.is_null() {
            return 0;
        }
        let Some(dst_floats) = out_point_cap.checked_mul(4) else {
            return 0;
        };
        let src = slice::from_raw_parts(predicted_xyzh, predicted_floats);
        let dst = slice::from_raw_parts_mut(out_xyzh, dst_floats);
        motion_layer::filter_predicted_cloud(src, max_prediction_points, dst)
    })
}
