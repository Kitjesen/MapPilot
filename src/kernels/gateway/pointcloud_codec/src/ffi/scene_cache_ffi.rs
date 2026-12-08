use std::ffi::c_int;
use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::scene_cache::{
    pack_voxel_key_f32, pack_voxel_key_f64, quantize_axis_f32, quantize_axis_f64,
    voxel_downsample_f32, voxel_downsample_f64, LtCloudSceneCache, LT_SCENE_INGEST_MERGE,
    LT_SCENE_INGEST_MERGE_REPLACE_XY, LT_SCENE_INGEST_PROMOTE_HITS,
    LT_SCENE_INGEST_PROMOTE_HITS_REPLACE_XY, LT_SCENE_INGEST_RECORD_HITS, LT_SCENE_INGEST_REPLACE,
    LT_SCENE_INGEST_UPDATE_CLEAN,
};

use super::checked_slice_bytes;

#[no_mangle]
pub extern "C" fn lt_scene_cache_create(
    voxel_size: f64,
    max_points: u32,
    min_hits: i32,
    stale_grace: i32,
    max_stale_drops: u32,
) -> *mut LtCloudSceneCache {
    catch_unwind(AssertUnwindSafe(|| {
        if !voxel_size.is_finite() || voxel_size <= 0.0 || max_points == 0 {
            return core::ptr::null_mut();
        }
        Box::into_raw(Box::new(LtCloudSceneCache::new(
            voxel_size,
            max_points as usize,
            min_hits,
            stale_grace,
            max_stale_drops as usize,
        )))
    }))
    .unwrap_or(core::ptr::null_mut())
}

#[no_mangle]
pub unsafe extern "C" fn lt_scene_cache_destroy(cache: *mut LtCloudSceneCache) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !cache.is_null() {
            drop(Box::from_raw(cache));
        }
    }));
}

#[no_mangle]
pub unsafe extern "C" fn lt_scene_cache_clear(cache: *mut LtCloudSceneCache) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if cache.is_null() {
            return -1;
        }
        (*cache).clear();
        0
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_scene_cache_configure(
    cache: *mut LtCloudSceneCache,
    voxel_size: f64,
    max_points: u32,
    min_hits: i32,
    stale_grace: i32,
    max_stale_drops: u32,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if cache.is_null() {
            return -1;
        }
        if !voxel_size.is_finite() || voxel_size <= 0.0 || max_points == 0 {
            return -2;
        }
        (*cache).configure(
            voxel_size,
            max_points as usize,
            min_hits,
            stale_grace,
            max_stale_drops as usize,
        );
        0
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_scene_cache_point_count(cache: *const LtCloudSceneCache) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        if cache.is_null() {
            return 0;
        }
        (*cache).point_count() as u32
    }))
    .unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn lt_scene_cache_ingest(
    cache: *mut LtCloudSceneCache,
    xyz: *const f32,
    count: u32,
    mode: u32,
    out_point_count: *mut u32,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if cache.is_null() {
            return -1;
        }
        let c = &mut *cache;
        if count > 0 && xyz.is_null() {
            return -2;
        }
        let count_usize = count as usize;
        let pts: &[[f32; 3]] = if count_usize > 0 {
            if checked_slice_bytes::<[f32; 3]>(count_usize).is_none() {
                return -4;
            }
            core::slice::from_raw_parts(xyz as *const [f32; 3], count_usize)
        } else {
            &[]
        };

        match mode {
            LT_SCENE_INGEST_REPLACE => c.replace_points(pts),
            LT_SCENE_INGEST_MERGE => c.merge_points(pts, false),
            LT_SCENE_INGEST_MERGE_REPLACE_XY => c.merge_points(pts, true),
            LT_SCENE_INGEST_UPDATE_CLEAN => c.update_clean_points(pts),
            LT_SCENE_INGEST_RECORD_HITS => c.record_hits(pts),
            LT_SCENE_INGEST_PROMOTE_HITS => c.promote_hits(pts, false),
            LT_SCENE_INGEST_PROMOTE_HITS_REPLACE_XY => c.promote_hits(pts, true),
            _ => {
                return -3;
            }
        }
        if !out_point_count.is_null() {
            *out_point_count = c.point_count() as u32;
        }
        0
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_scene_cache_points(
    cache: *const LtCloudSceneCache,
    out_xyz: *mut f32,
    cap_points: u32,
    out_count: *mut u32,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if cache.is_null() || out_count.is_null() {
            return -1;
        }
        let c = &*cache;
        let pts = c.points_slice();
        let n = pts.len();
        *out_count = n as u32;
        if out_xyz.is_null() && cap_points == 0 {
            return 0;
        }
        if n == 0 {
            return 0;
        }
        if out_xyz.is_null() || (cap_points as usize) < n {
            return -10;
        }
        core::ptr::copy_nonoverlapping(pts.as_ptr() as *const f32, out_xyz, n * 3);
        0
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_scene_cache_keys_and_stale(
    cache: *const LtCloudSceneCache,
    out_keys: *mut i64,
    out_stale: *mut i32,
    cap_points: u32,
    out_count: *mut u32,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if cache.is_null() || out_count.is_null() {
            return -1;
        }
        let c = &*cache;
        let keys = c.keys_slice();
        let stale = c.stale_slice();
        let n = keys.len();
        *out_count = n as u32;
        if out_keys.is_null() && out_stale.is_null() && cap_points == 0 {
            return 0;
        }
        if n == 0 {
            return 0;
        }
        if (cap_points as usize) < n {
            return -10;
        }
        if !out_keys.is_null() {
            core::ptr::copy_nonoverlapping(keys.as_ptr(), out_keys, n);
        }
        if !out_stale.is_null() {
            core::ptr::copy_nonoverlapping(stale.as_ptr(), out_stale, n);
        }
        0
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_scene_cache_hits_snapshot(
    cache: *const LtCloudSceneCache,
    out_keys: *mut i64,
    out_counts: *mut i32,
    cap_entries: u32,
    out_count: *mut u32,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if cache.is_null() || out_count.is_null() {
            return -1;
        }
        let c = &*cache;
        let n = c.hit_count();
        *out_count = n as u32;
        if out_keys.is_null() && out_counts.is_null() && cap_entries == 0 {
            return 0;
        }
        if n == 0 {
            return 0;
        }
        if out_keys.is_null() || out_counts.is_null() || (cap_entries as usize) < n {
            return -10;
        }
        let (keys, counts) = c.hits_snapshot_sorted();
        let actual = keys.len();
        *out_count = actual as u32;
        if actual > 0 {
            core::ptr::copy_nonoverlapping(keys.as_ptr(), out_keys, actual);
            core::ptr::copy_nonoverlapping(counts.as_ptr(), out_counts, actual);
        }
        0
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_voxel_downsample_f32(
    xyz: *const f32,
    count: u32,
    voxel: f64,
    out_xyz: *mut f32,
    out_indices: *mut i64,
    cap_points: u32,
    out_count: *mut u32,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if out_count.is_null() {
            return -1;
        }
        *out_count = 0;
        if !voxel.is_finite() || voxel <= 0.0 {
            return -3;
        }
        let n = count as usize;
        if n == 0 {
            return 0;
        }
        if xyz.is_null() {
            return -2;
        }
        if (cap_points as usize) < n || (out_xyz.is_null() && out_indices.is_null()) {
            return -10;
        }
        if checked_slice_bytes::<[f32; 3]>(n).is_none() || checked_slice_bytes::<i64>(n).is_none() {
            return -4;
        }
        let pts = core::slice::from_raw_parts(xyz as *const [f32; 3], n);
        let indices = voxel_downsample_f32(pts, voxel);
        let k = indices.len();
        if !out_xyz.is_null() {
            let dst = core::slice::from_raw_parts_mut(out_xyz as *mut [f32; 3], k);
            for (d, &src_i) in dst.iter_mut().zip(indices.iter()) {
                *d = pts[src_i];
            }
        }
        if !out_indices.is_null() {
            let dst_idx = core::slice::from_raw_parts_mut(out_indices, k);
            for (d, &src_i) in dst_idx.iter_mut().zip(indices.iter()) {
                *d = src_i as i64;
            }
        }
        *out_count = k as u32;
        0
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_voxel_downsample_f64(
    xyz: *const f64,
    count: u32,
    voxel: f64,
    out_xyz: *mut f64,
    out_indices: *mut i64,
    cap_points: u32,
    out_count: *mut u32,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if out_count.is_null() {
            return -1;
        }
        *out_count = 0;
        if !voxel.is_finite() || voxel <= 0.0 {
            return -3;
        }
        let n = count as usize;
        if n == 0 {
            return 0;
        }
        if xyz.is_null() {
            return -2;
        }
        if (cap_points as usize) < n || (out_xyz.is_null() && out_indices.is_null()) {
            return -10;
        }
        if checked_slice_bytes::<[f64; 3]>(n).is_none() || checked_slice_bytes::<i64>(n).is_none() {
            return -4;
        }
        let pts = core::slice::from_raw_parts(xyz as *const [f64; 3], n);
        let indices = voxel_downsample_f64(pts, voxel);
        let k = indices.len();
        if !out_xyz.is_null() {
            let dst = core::slice::from_raw_parts_mut(out_xyz as *mut [f64; 3], k);
            for (d, &src_i) in dst.iter_mut().zip(indices.iter()) {
                *d = pts[src_i];
            }
        }
        if !out_indices.is_null() {
            let dst_idx = core::slice::from_raw_parts_mut(out_indices, k);
            for (d, &src_i) in dst_idx.iter_mut().zip(indices.iter()) {
                *d = src_i as i64;
            }
        }
        *out_count = k as u32;
        0
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_pack_voxel_keys_f32(
    coords: *const f32,
    count: u32,
    inv_voxel: f64,
    xy_only: u8,
    out_keys: *mut i64,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        let n = count as usize;
        if n == 0 {
            return 0;
        }
        if coords.is_null() || out_keys.is_null() {
            return -1;
        }
        if !inv_voxel.is_finite() || inv_voxel <= 0.0 {
            return -3;
        }
        if checked_slice_bytes::<i64>(n).is_none() {
            return -4;
        }
        let inv_f32 = inv_voxel as f32;
        let dst = core::slice::from_raw_parts_mut(out_keys, n);
        if xy_only != 0 {
            if checked_slice_bytes::<[f32; 2]>(n).is_none() {
                return -4;
            }
            let src = core::slice::from_raw_parts(coords as *const [f32; 2], n);
            for (d, pt) in dst.iter_mut().zip(src.iter()) {
                let kx = quantize_axis_f32(pt[0], inv_f32);
                let ky = quantize_axis_f32(pt[1], inv_f32);
                *d = (kx << 21) | ky;
            }
        } else {
            if checked_slice_bytes::<[f32; 3]>(n).is_none() {
                return -4;
            }
            let src = core::slice::from_raw_parts(coords as *const [f32; 3], n);
            for (d, &pt) in dst.iter_mut().zip(src.iter()) {
                *d = pack_voxel_key_f32(pt, inv_f32);
            }
        }
        0
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_pack_voxel_keys_f64(
    coords: *const f64,
    count: u32,
    inv_voxel: f64,
    xy_only: u8,
    out_keys: *mut i64,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        let n = count as usize;
        if n == 0 {
            return 0;
        }
        if coords.is_null() || out_keys.is_null() {
            return -1;
        }
        if !inv_voxel.is_finite() || inv_voxel <= 0.0 {
            return -3;
        }
        if checked_slice_bytes::<i64>(n).is_none() {
            return -4;
        }
        let dst = core::slice::from_raw_parts_mut(out_keys, n);
        if xy_only != 0 {
            if checked_slice_bytes::<[f64; 2]>(n).is_none() {
                return -4;
            }
            let src = core::slice::from_raw_parts(coords as *const [f64; 2], n);
            for (d, pt) in dst.iter_mut().zip(src.iter()) {
                let kx = quantize_axis_f64(pt[0], inv_voxel);
                let ky = quantize_axis_f64(pt[1], inv_voxel);
                *d = (kx << 21) | ky;
            }
        } else {
            if checked_slice_bytes::<[f64; 3]>(n).is_none() {
                return -4;
            }
            let src = core::slice::from_raw_parts(coords as *const [f64; 3], n);
            for (d, &pt) in dst.iter_mut().zip(src.iter()) {
                *d = pack_voxel_key_f64(pt, inv_voxel);
            }
        }
        0
    }))
    .unwrap_or(-99)
}

// ============================================================================
// Gateway Viewer Raster & Semantic Color Ops C ABI (ABI v3)
// ============================================================================

