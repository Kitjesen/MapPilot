//! Panic-guarded C ABI surface for `lingtu_pointcloud_codec` (ABI v3).
//!
//! All `extern "C"` symbols live here, validate pointers/lengths/overflow before
//! constructing slices, and delegate to pure `#[forbid(unsafe_code)]` modules.

use std::alloc::{alloc, dealloc, Layout};
use std::ffi::{c_char, c_int};
use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::codec::{
    decode_payload, encode_v1_into, encode_v2_into, parse_and_validate_frame, plan_v1_encode,
    plan_v2_encode, LtPointCloudHeader, PCLD_FLAG_HAS_COLOR,
};
use crate::scene_cache::{
    pack_voxel_key_f32, pack_voxel_key_f64, quantize_axis_f32, quantize_axis_f64,
    voxel_downsample_f32, voxel_downsample_f64, LtCloudSceneCache, LtSceneCacheConfig,
    LT_SCENE_INGEST_MERGE, LT_SCENE_INGEST_MERGE_REPLACE_XY, LT_SCENE_INGEST_PROMOTE_HITS,
    LT_SCENE_INGEST_PROMOTE_HITS_REPLACE_XY, LT_SCENE_INGEST_RECORD_HITS,
    LT_SCENE_INGEST_REPLACE, LT_SCENE_INGEST_UPDATE_CLEAN,
};
use crate::sim_pack::{
    pack_livox_custom_points, pack_pointcloud2_xyzitr, unpack_pointcloud2_xyz_strided,
    LT_LIVOX_CUSTOM_POINT_BYTES, LT_POINTCLOUD2_XYZITR_STEP,
};
use crate::viewer_ops::{
    downsample_min_observed_z_f32, downsample_occupancy_grid, grid_downsample_factor,
    map_semantic_colors_i32, LtMinZDownsampleStats, LtOccupancyGridSummary,
};
use crate::LT_POINTCLOUD_CODEC_ABI_VERSION;

const ALLOC_ALIGN: usize = 8;
const ALLOC_PREFIX: usize = 8;

#[inline]
fn checked_slice_bytes<T>(len: usize) -> Option<usize> {
    let bytes = len.checked_mul(core::mem::size_of::<T>())?;
    if bytes <= isize::MAX as usize {
        Some(len)
    } else {
        None
    }
}

unsafe fn alloc_wire_buf(len: usize) -> *mut u8 {
    let total = match len.checked_add(ALLOC_PREFIX) {
        Some(t) if t <= isize::MAX as usize => t,
        _ => return core::ptr::null_mut(),
    };
    let layout = match Layout::from_size_align(total, ALLOC_ALIGN) {
        Ok(l) => l,
        Err(_) => return core::ptr::null_mut(),
    };
    let raw = alloc(layout);
    if raw.is_null() {
        return core::ptr::null_mut();
    }
    (raw as *mut usize).write(total);
    raw.add(ALLOC_PREFIX)
}

unsafe fn free_wire_buf(user_ptr: *mut u8) {
    if user_ptr.is_null() {
        return;
    }
    let raw = user_ptr.sub(ALLOC_PREFIX);
    let total = (raw as *const usize).read();
    if total >= ALLOC_PREFIX && total <= isize::MAX as usize {
        if let Ok(layout) = Layout::from_size_align(total, ALLOC_ALIGN) {
            dealloc(raw, layout);
        }
    }
}

unsafe fn encode_v1_inner(
    xyz: *const f32,
    count: u32,
    scale: f64,
    colors: *const u8,
    has_colors: u8,
    out: *mut *mut u8,
    out_len: *mut usize,
) -> c_int {
    if out.is_null() || out_len.is_null() {
        return -1;
    }
    *out = core::ptr::null_mut();
    *out_len = 0;

    if count > 0 && xyz.is_null() {
        return -2;
    }
    let count_usize = count as usize;
    let with_colors = count > 0 && has_colors != 0 && !colors.is_null();

    let xyz_slice: &[f32] = if count > 0 {
        let xyz_len = match count_usize.checked_mul(3).and_then(checked_slice_bytes::<f32>) {
            Some(v) => v,
            None => return -4,
        };
        core::slice::from_raw_parts(xyz, xyz_len)
    } else {
        &[]
    };
    let colors_slice: Option<&[u8]> = if with_colors {
        let rgb_len = match count_usize.checked_mul(3).and_then(checked_slice_bytes::<u8>) {
            Some(v) => v,
            None => return -4,
        };
        Some(core::slice::from_raw_parts(colors, rgb_len))
    } else {
        None
    };

    let plan = match plan_v1_encode(xyz_slice, count, scale, with_colors) {
        Ok(p) => p,
        Err(rc) => return rc,
    };

    let ptr = alloc_wire_buf(plan.total_len);
    if ptr.is_null() {
        return -4;
    }
    let buf = core::slice::from_raw_parts_mut(ptr, plan.total_len);
    if let Err(rc) = encode_v1_into(buf, xyz_slice, count, colors_slice, &plan) {
        free_wire_buf(ptr);
        return rc;
    }

    *out = ptr;
    *out_len = plan.total_len;
    0
}

#[allow(clippy::too_many_arguments)]
unsafe fn encode_v2_inner(
    xyz: *const f32,
    count: u32,
    scale: f64,
    colors: *const u8,
    has_colors: u8,
    frame_id: *const c_char,
    frame_id_len: u8,
    epoch: u32,
    sequence: u32,
    stamp_s: f64,
    stream_code: u8,
    out: *mut *mut u8,
    out_len: *mut usize,
) -> c_int {
    if out.is_null() || out_len.is_null() {
        return -1;
    }
    *out = core::ptr::null_mut();
    *out_len = 0;

    if (count > 0 && xyz.is_null()) || (frame_id_len > 0 && frame_id.is_null()) {
        return -2;
    }
    let count_usize = count as usize;
    let with_colors = count > 0 && has_colors != 0 && !colors.is_null();

    let xyz_slice: &[f32] = if count > 0 {
        let xyz_len = match count_usize.checked_mul(3).and_then(checked_slice_bytes::<f32>) {
            Some(v) => v,
            None => return -4,
        };
        core::slice::from_raw_parts(xyz, xyz_len)
    } else {
        &[]
    };
    let colors_slice: Option<&[u8]> = if with_colors {
        let rgb_len = match count_usize.checked_mul(3).and_then(checked_slice_bytes::<u8>) {
            Some(v) => v,
            None => return -4,
        };
        Some(core::slice::from_raw_parts(colors, rgb_len))
    } else {
        None
    };
    let fid_slice: &[u8] = if frame_id_len > 0 {
        core::slice::from_raw_parts(frame_id as *const u8, frame_id_len as usize)
    } else {
        &[]
    };

    let plan = match plan_v2_encode(
        xyz_slice,
        count,
        scale,
        with_colors,
        frame_id_len,
        stamp_s,
        stream_code,
    ) {
        Ok(p) => p,
        Err(rc) => return rc,
    };

    let ptr = alloc_wire_buf(plan.total_len);
    if ptr.is_null() {
        return -4;
    }
    let buf = core::slice::from_raw_parts_mut(ptr, plan.total_len);
    if let Err(rc) = encode_v2_into(
        buf,
        xyz_slice,
        count,
        colors_slice,
        fid_slice,
        epoch,
        sequence,
        stamp_s,
        stream_code,
        &plan,
    ) {
        free_wire_buf(ptr);
        return rc;
    }

    *out = ptr;
    *out_len = plan.total_len;
    0
}

unsafe fn decode_inner(
    data: *const u8,
    data_len: usize,
    out_header: *mut LtPointCloudHeader,
    out_xyz: *mut f32,
    out_xyz_cap_points: usize,
    out_rgb: *mut u8,
    out_rgb_cap_points: usize,
) -> c_int {
    if out_header.is_null() || (data_len > 0 && data.is_null()) {
        return -1;
    }
    if data_len > isize::MAX as usize {
        return -9;
    }
    let buf = if data_len > 0 {
        core::slice::from_raw_parts(data, data_len)
    } else {
        &[]
    };
    let layout = match parse_and_validate_frame(buf) {
        Ok(l) => l,
        Err(rc) => return rc,
    };

    *out_header = layout.header;

    if out_xyz.is_null()
        && out_rgb.is_null()
        && out_xyz_cap_points == 0
        && out_rgb_cap_points == 0
    {
        return 0;
    }

    let count_usize = layout.header.count as usize;
    if count_usize == 0 {
        return 0;
    }
    let has_color = (layout.header.flags & PCLD_FLAG_HAS_COLOR) != 0;

    if out_xyz.is_null() || out_xyz_cap_points < count_usize {
        return -10;
    }
    if has_color && (!out_rgb.is_null() || out_rgb_cap_points > 0) {
        if out_rgb.is_null() || out_rgb_cap_points < count_usize {
            return -10;
        }
    }

    let xyz_len = match count_usize.checked_mul(3).and_then(checked_slice_bytes::<f32>) {
        Some(v) => v,
        None => return -9,
    };
    let xyz_out = core::slice::from_raw_parts_mut(out_xyz, xyz_len);
    let rgb_out = if has_color && !out_rgb.is_null() {
        Some(core::slice::from_raw_parts_mut(out_rgb, layout.color_bytes))
    } else {
        None
    };

    decode_payload(buf, &layout, xyz_out, rgb_out);
    0
}

// ============================================================================
// ABI Version & Struct-Size Probes
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_pointcloud_codec_abi_version() -> u32 {
    LT_POINTCLOUD_CODEC_ABI_VERSION
}

#[no_mangle]
pub extern "C" fn lt_pointcloud_codec_sizeof_header() -> u32 {
    core::mem::size_of::<LtPointCloudHeader>() as u32
}

#[no_mangle]
pub extern "C" fn lt_scene_cache_sizeof_config() -> u32 {
    core::mem::size_of::<LtSceneCacheConfig>() as u32
}

#[no_mangle]
pub extern "C" fn lt_viewer_ops_sizeof_min_z_stats() -> u32 {
    core::mem::size_of::<LtMinZDownsampleStats>() as u32
}

#[no_mangle]
pub extern "C" fn lt_viewer_ops_sizeof_occupancy_summary() -> u32 {
    core::mem::size_of::<LtOccupancyGridSummary>() as u32
}

#[no_mangle]
pub extern "C" fn lt_sim_pack_pointcloud2_step() -> u32 {
    LT_POINTCLOUD2_XYZITR_STEP as u32
}

#[no_mangle]
pub extern "C" fn lt_sim_pack_livox_point_bytes() -> u32 {
    LT_LIVOX_CUSTOM_POINT_BYTES as u32
}

// ============================================================================
// PCLD v1/v2 Wire Codec C ABI
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lingtu_encode_pointcloud_v1(
    xyz: *const f32,
    count: u32,
    scale: f32,
    colors: *const u8,
    has_colors: u8,
    out: *mut *mut u8,
    out_len: *mut usize,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if !(scale > 0.0) || !scale.is_finite() {
            if !out.is_null() && !out_len.is_null() {
                *out = core::ptr::null_mut();
                *out_len = 0;
                return -3;
            }
            return -1;
        }
        encode_v1_inner(xyz, count, scale as f64, colors, has_colors, out, out_len)
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_encode_pointcloud_v1_f64(
    xyz: *const f32,
    count: u32,
    scale: f64,
    colors: *const u8,
    has_colors: u8,
    out: *mut *mut u8,
    out_len: *mut usize,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        encode_v1_inner(xyz, count, scale, colors, has_colors, out, out_len)
    }))
    .unwrap_or(-99)
}

#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub unsafe extern "C" fn lingtu_encode_pointcloud_v2(
    xyz: *const f32,
    count: u32,
    scale: f64,
    colors: *const u8,
    has_colors: u8,
    frame_id: *const c_char,
    frame_id_len: u8,
    epoch: u32,
    sequence: u32,
    stamp_s: f64,
    stream_code: u8,
    out: *mut *mut u8,
    out_len: *mut usize,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        encode_v2_inner(
            xyz,
            count,
            scale,
            colors,
            has_colors,
            frame_id,
            frame_id_len,
            epoch,
            sequence,
            stamp_s,
            stream_code,
            out,
            out_len,
        )
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_decode_pointcloud(
    data: *const u8,
    data_len: usize,
    out_header: *mut LtPointCloudHeader,
    out_xyz: *mut f32,
    out_xyz_cap_points: usize,
    out_rgb: *mut u8,
    out_rgb_cap_points: usize,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        decode_inner(
            data,
            data_len,
            out_header,
            out_xyz,
            out_xyz_cap_points,
            out_rgb,
            out_rgb_cap_points,
        )
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_free_buffer(ptr: *mut u8) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        free_wire_buf(ptr);
    }));
}

// ============================================================================
// Stateful Voxel Scene Cache & Stateless Voxel Helpers C ABI
// ============================================================================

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
            (*cache).set_last_error(-2);
            return -2;
        }
        (*cache).configure(
            voxel_size,
            max_points as usize,
            min_hits,
            stale_grace,
            max_stale_drops as usize,
        );
        (*cache).set_last_error(0);
        0
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_scene_cache_last_error(cache: *const LtCloudSceneCache) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if cache.is_null() {
            return -1;
        }
        (*cache).last_error()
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
            c.set_last_error(-2);
            return -2;
        }
        let count_usize = count as usize;
        let pts: &[[f32; 3]] = if count_usize > 0 {
            if checked_slice_bytes::<[f32; 3]>(count_usize).is_none() {
                c.set_last_error(-4);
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
                c.set_last_error(-3);
                return -3;
            }
        }
        c.set_last_error(0);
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

#[no_mangle]
pub extern "C" fn lt_grid_downsample_factor(rows: u32, cols: u32, max_cells: u32) -> u32 {
    catch_unwind(AssertUnwindSafe(|| {
        grid_downsample_factor(rows, cols, max_cells)
    }))
    .unwrap_or(1)
}

#[no_mangle]
pub unsafe extern "C" fn lt_downsample_min_observed_z_f32(
    src: *const f32,
    rows: u32,
    cols: u32,
    factor: u32,
    out_z: *mut f32,
    cap_cells: usize,
    out_stats: *mut LtMinZDownsampleStats,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if rows == 0 || cols == 0 || factor == 0 {
            return -3;
        }
        let r = rows as usize;
        let c = cols as usize;
        let f = factor as usize;
        let out_rows = r.div_ceil(f);
        let out_cols = c.div_ceil(f);
        let out_len = match out_rows
            .checked_mul(out_cols)
            .and_then(checked_slice_bytes::<f32>)
        {
            Some(v) => v,
            None => return -4,
        };

        // Size-probe mode.
        if out_z.is_null() && cap_cells == 0 && !out_stats.is_null() {
            *out_stats = LtMinZDownsampleStats {
                out_rows: out_rows as u32,
                out_cols: out_cols as u32,
                valid_count: 0,
                has_valid: 0,
                min_z: f32::NAN,
                max_z: f32::NAN,
            };
            return 0;
        }
        if src.is_null() || out_z.is_null() {
            return -2;
        }
        if cap_cells < out_len {
            return -10;
        }
        let src_len = match r.checked_mul(c).and_then(checked_slice_bytes::<f32>) {
            Some(v) => v,
            None => return -4,
        };
        let src_slice = core::slice::from_raw_parts(src, src_len);
        let out_slice = core::slice::from_raw_parts_mut(out_z, out_len);
        match downsample_min_observed_z_f32(src_slice, r, c, f, out_slice) {
            Ok(stats) => {
                if !out_stats.is_null() {
                    *out_stats = stats;
                }
                0
            }
            Err(rc) => rc,
        }
    }))
    .unwrap_or(-99)
}

unsafe fn occupancy_downsample_ffi<T: crate::viewer_ops::OccupancyCell>(
    src: *const T,
    rows: u32,
    cols: u32,
    max_cells: u32,
    out_cells: *mut i8,
    cap_cells: usize,
    out_summary: *mut LtOccupancyGridSummary,
) -> c_int {
    if rows == 0 || cols == 0 || max_cells == 0 {
        return -3;
    }
    let r = rows as usize;
    let c = cols as usize;
    let factor_u32 = grid_downsample_factor(rows, cols, max_cells);
    let f = factor_u32 as usize;
    let out_rows = r.div_ceil(f);
    let out_cols = c.div_ceil(f);
    let out_len = match out_rows
        .checked_mul(out_cols)
        .and_then(checked_slice_bytes::<i8>)
    {
        Some(v) => v,
        None => return -4,
    };

    if out_cells.is_null() && cap_cells == 0 && !out_summary.is_null() {
        *out_summary = LtOccupancyGridSummary {
            out_rows: out_rows as u32,
            out_cols: out_cols as u32,
            factor: factor_u32,
            unknown_count: 0,
            free_count: 0,
            occupied_count: 0,
        };
        return 0;
    }
    if src.is_null() || out_cells.is_null() {
        return -2;
    }
    if cap_cells < out_len {
        return -10;
    }
    let src_len = match r.checked_mul(c).and_then(checked_slice_bytes::<T>) {
        Some(v) => v,
        None => return -4,
    };
    let src_slice = core::slice::from_raw_parts(src, src_len);
    let out_slice = core::slice::from_raw_parts_mut(out_cells, out_len);
    match downsample_occupancy_grid(src_slice, r, c, max_cells, out_slice) {
        Ok(summary) => {
            if !out_summary.is_null() {
                *out_summary = summary;
            }
            0
        }
        Err(rc) => rc,
    }
}

#[no_mangle]
pub unsafe extern "C" fn lt_occupancy_grid_downsample_f32(
    src: *const f32,
    rows: u32,
    cols: u32,
    max_cells: u32,
    out_cells: *mut i8,
    cap_cells: usize,
    out_summary: *mut LtOccupancyGridSummary,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        occupancy_downsample_ffi(src, rows, cols, max_cells, out_cells, cap_cells, out_summary)
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_occupancy_grid_downsample_i8(
    src: *const i8,
    rows: u32,
    cols: u32,
    max_cells: u32,
    out_cells: *mut i8,
    cap_cells: usize,
    out_summary: *mut LtOccupancyGridSummary,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        occupancy_downsample_ffi(src, rows, cols, max_cells, out_cells, cap_cells, out_summary)
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_occupancy_grid_downsample_f64(
    src: *const f64,
    rows: u32,
    cols: u32,
    max_cells: u32,
    out_cells: *mut i8,
    cap_cells: usize,
    out_summary: *mut LtOccupancyGridSummary,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        occupancy_downsample_ffi(src, rows, cols, max_cells, out_cells, cap_cells, out_summary)
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_semantic_colors_rgb_i32(
    labels: *const i32,
    count: u32,
    palette_labels: *const i32,
    palette_rgb: *const u8,
    palette_count: u32,
    out_rgb: *mut u8,
    out_cap_points: u32,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        let n = count as usize;
        if n == 0 {
            return 0;
        }
        if labels.is_null() || out_rgb.is_null() {
            return -2;
        }
        if (out_cap_points as usize) < n {
            return -10;
        }
        let pal_n = palette_count as usize;
        if pal_n > 0 && (palette_labels.is_null() || palette_rgb.is_null()) {
            return -2;
        }
        let out_bytes = match n.checked_mul(3).and_then(checked_slice_bytes::<u8>) {
            Some(v) => v,
            None => return -4,
        };
        if checked_slice_bytes::<i32>(n).is_none() || checked_slice_bytes::<i32>(pal_n).is_none() {
            return -4;
        }
        let pal_bytes = match pal_n.checked_mul(3).and_then(checked_slice_bytes::<u8>) {
            Some(v) => v,
            None => return -4,
        };

        let labels_slice = core::slice::from_raw_parts(labels, n);
        let pal_labels_slice = if pal_n > 0 {
            core::slice::from_raw_parts(palette_labels, pal_n)
        } else {
            &[]
        };
        let pal_rgb_slice = if pal_n > 0 {
            core::slice::from_raw_parts(palette_rgb, pal_bytes)
        } else {
            &[]
        };
        let out_slice = core::slice::from_raw_parts_mut(out_rgb, out_bytes);
        match map_semantic_colors_i32(labels_slice, pal_labels_slice, pal_rgb_slice, out_slice) {
            Ok(()) => 0,
            Err(rc) => rc,
        }
    }))
    .unwrap_or(-99)
}

// ============================================================================
// MuJoCo / Sim Binary PointCloud2 & Livox Packers / Unpacker C ABI (ABI v3)
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lt_pack_pointcloud2_xyzitr(
    xyzi: *const f32,
    relative_times: *const f32,
    rings: *const u16,
    count: u32,
    out_bytes: *mut u8,
    out_cap_bytes: usize,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        let n = count as usize;
        if n == 0 {
            return 0;
        }
        if xyzi.is_null() || out_bytes.is_null() {
            return -2;
        }
        let xyzi_len = match n.checked_mul(4).and_then(checked_slice_bytes::<f32>) {
            Some(v) => v,
            None => return -4,
        };
        let needed_bytes = match n
            .checked_mul(LT_POINTCLOUD2_XYZITR_STEP)
            .and_then(checked_slice_bytes::<u8>)
        {
            Some(v) => v,
            None => return -4,
        };
        if out_cap_bytes < needed_bytes {
            return -10;
        }
        if checked_slice_bytes::<f32>(n).is_none() || checked_slice_bytes::<u16>(n).is_none() {
            return -4;
        }

        let xyzi_slice = core::slice::from_raw_parts(xyzi, xyzi_len);
        let rel_slice = if relative_times.is_null() {
            None
        } else {
            Some(core::slice::from_raw_parts(relative_times, n))
        };
        let ring_slice = if rings.is_null() {
            None
        } else {
            Some(core::slice::from_raw_parts(rings, n))
        };
        let out_slice = core::slice::from_raw_parts_mut(out_bytes, needed_bytes);
        match pack_pointcloud2_xyzitr(xyzi_slice, rel_slice, ring_slice, n, out_slice) {
            Ok(()) => 0,
            Err(rc) => rc,
        }
    }))
    .unwrap_or(-99)
}

#[no_mangle]
pub unsafe extern "C" fn lt_pack_livox_custom_points(
    xyzi: *const f32,
    relative_times_s: *const f64,
    rings: *const u16,
    count: u32,
    out_bytes: *mut u8,
    out_cap_bytes: usize,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        let n = count as usize;
        if n == 0 {
            return 0;
        }
        if xyzi.is_null() || relative_times_s.is_null() || out_bytes.is_null() {
            return -2;
        }
        let xyzi_len = match n.checked_mul(4).and_then(checked_slice_bytes::<f32>) {
            Some(v) => v,
            None => return -4,
        };
        let needed_bytes = match n
            .checked_mul(LT_LIVOX_CUSTOM_POINT_BYTES)
            .and_then(checked_slice_bytes::<u8>)
        {
            Some(v) => v,
            None => return -4,
        };
        if out_cap_bytes < needed_bytes {
            return -10;
        }
        if checked_slice_bytes::<f64>(n).is_none() || checked_slice_bytes::<u16>(n).is_none() {
            return -4;
        }

        let xyzi_slice = core::slice::from_raw_parts(xyzi, xyzi_len);
        let times_slice = core::slice::from_raw_parts(relative_times_s, n);
        let ring_slice = if rings.is_null() {
            None
        } else {
            Some(core::slice::from_raw_parts(rings, n))
        };
        let out_slice = core::slice::from_raw_parts_mut(out_bytes, needed_bytes);
        match pack_livox_custom_points(xyzi_slice, times_slice, ring_slice, n, out_slice) {
            Ok(()) => 0,
            Err(rc) => rc,
        }
    }))
    .unwrap_or(-99)
}

#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub unsafe extern "C" fn lt_unpack_pointcloud2_xyz_strided(
    raw: *const u8,
    raw_len: usize,
    count: u32,
    point_step: u32,
    offset_x: u32,
    offset_y: u32,
    offset_z: u32,
    filter_finite: u8,
    out_xyz: *mut f32,
    cap_points: u32,
    out_count: *mut u32,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        if out_count.is_null() {
            return -1;
        }
        *out_count = 0;
        if point_step == 0 {
            return -3;
        }
        let n = count as usize;
        if n == 0 {
            return 0;
        }
        if raw.is_null() || out_xyz.is_null() {
            return -2;
        }
        if raw_len > isize::MAX as usize {
            return -9;
        }
        if (cap_points as usize) < n {
            return -10;
        }
        let out_floats = match n.checked_mul(3).and_then(checked_slice_bytes::<f32>) {
            Some(v) => v,
            None => return -4,
        };
        let raw_slice = core::slice::from_raw_parts(raw, raw_len);
        let out_slice = core::slice::from_raw_parts_mut(out_xyz, out_floats);
        match unpack_pointcloud2_xyz_strided(
            raw_slice,
            n,
            point_step as usize,
            offset_x as usize,
            offset_y as usize,
            offset_z as usize,
            filter_finite != 0,
            out_slice,
        ) {
            Ok(kept) => {
                *out_count = kept as u32;
                0
            }
            Err(rc) => rc,
        }
    }))
    .unwrap_or(-99)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_struct_size_and_abi_probes() {
        assert_eq!(lt_pointcloud_codec_abi_version(), 3);
        assert_eq!(lt_pointcloud_codec_sizeof_header(), 296);
        assert_eq!(lt_scene_cache_sizeof_config(), 24);
        assert_eq!(lt_viewer_ops_sizeof_min_z_stats(), 24);
        assert_eq!(lt_viewer_ops_sizeof_occupancy_summary(), 24);
        assert_eq!(lt_sim_pack_pointcloud2_step(), 24);
        assert_eq!(lt_sim_pack_livox_point_bytes(), 19);
    }

    #[test]
    fn encode_decode_v1_roundtrip_and_colors() {
        let pts: [f32; 9] = [-10.0, 0.5, 1.25, 0.0, -2.0, 3.0, 10.0, 4.0, -1.5];
        let rgb: [u8; 9] = [10, 20, 30, 40, 50, 60, 70, 80, 90];
        let mut out: *mut u8 = core::ptr::null_mut();
        let mut out_len: usize = 0;

        let rc = unsafe {
            lingtu_encode_pointcloud_v1_f64(
                pts.as_ptr(),
                3,
                0.005,
                rgb.as_ptr(),
                1,
                &mut out,
                &mut out_len,
            )
        };
        assert_eq!(rc, 0);
        assert!(!out.is_null());
        assert_eq!(out_len, 28 + 3 * 6 + 3 * 3);

        let mut hdr = LtPointCloudHeader::default();
        let mut dec_xyz = [0.0f32; 9];
        let mut dec_rgb = [0u8; 9];
        let drc = unsafe {
            lingtu_decode_pointcloud(
                out,
                out_len,
                &mut hdr,
                dec_xyz.as_mut_ptr(),
                3,
                dec_rgb.as_mut_ptr(),
                3,
            )
        };
        assert_eq!(drc, 0);
        assert_eq!(hdr.version, 1);
        assert_eq!(hdr.flags, PCLD_FLAG_HAS_COLOR);
        assert_eq!(hdr.count, 3);
        assert_eq!(dec_rgb, rgb);
        for (a, b) in pts.iter().zip(dec_xyz.iter()) {
            assert!((a - b).abs() <= 0.005);
        }
        unsafe { lingtu_free_buffer(out) };
    }

    #[test]
    fn encode_decode_v2_metadata_and_utf8_frame_id() {
        let pts: [f32; 6] = [-500.0, 10.0, -2.0, 500.0, -10.0, 4.0];
        let fid = "地图/map".as_bytes();
        let mut out: *mut u8 = core::ptr::null_mut();
        let mut out_len: usize = 0;

        let rc = unsafe {
            lingtu_encode_pointcloud_v2(
                pts.as_ptr(),
                2,
                0.005,
                core::ptr::null(),
                0,
                fid.as_ptr() as *const c_char,
                fid.len() as u8,
                7,
                42,
                123.456,
                2,
                &mut out,
                &mut out_len,
            )
        };
        assert_eq!(rc, 0);

        let mut hdr = LtPointCloudHeader::default();
        let prc = unsafe {
            lingtu_decode_pointcloud(
                out,
                out_len,
                &mut hdr,
                core::ptr::null_mut(),
                0,
                core::ptr::null_mut(),
                0,
            )
        };
        assert_eq!(prc, 0);
        assert_eq!(hdr.version, 2);
        assert_eq!(hdr.count, 2);
        assert_eq!(hdr.epoch, 7);
        assert_eq!(hdr.sequence, 42);
        assert_eq!(hdr.stream_code, 2);
        assert!((hdr.stamp_s - 123.456).abs() < 1e-12);
        assert_eq!(&hdr.frame_id[..hdr.frame_id_len as usize], fid);

        let mut dec_xyz = [0.0f32; 6];
        let drc = unsafe {
            lingtu_decode_pointcloud(
                out,
                out_len,
                &mut hdr,
                dec_xyz.as_mut_ptr(),
                2,
                core::ptr::null_mut(),
                0,
            )
        };
        assert_eq!(drc, 0);
        for (a, b) in pts.iter().zip(dec_xyz.iter()) {
            assert!((a - b).abs() < 0.02);
        }
        unsafe { lingtu_free_buffer(out) };
    }

    #[test]
    fn rejects_nonfinite_and_null_and_malformed_frames() {
        let mut out: *mut u8 = core::ptr::null_mut();
        let mut out_len: usize = 0;
        let bad = [1.0f32, f32::NAN, 0.0];

        assert_eq!(
            unsafe {
                lingtu_encode_pointcloud_v1(
                    bad.as_ptr(),
                    1,
                    0.005,
                    core::ptr::null(),
                    0,
                    &mut out,
                    &mut out_len,
                )
            },
            -5
        );
        assert_eq!(
            unsafe {
                lingtu_encode_pointcloud_v2(
                    bad.as_ptr(),
                    1,
                    0.005,
                    core::ptr::null(),
                    0,
                    core::ptr::null(),
                    0,
                    1,
                    1,
                    0.0,
                    0,
                    &mut out,
                    &mut out_len,
                )
            },
            -5
        );
        assert_eq!(
            unsafe {
                lingtu_encode_pointcloud_v1(
                    core::ptr::null(),
                    5,
                    0.005,
                    core::ptr::null(),
                    0,
                    &mut out,
                    &mut out_len,
                )
            },
            -2
        );

        let bad_magic = [b'X'; 28];
        let mut hdr = LtPointCloudHeader::default();
        assert_eq!(
            unsafe {
                lingtu_decode_pointcloud(
                    bad_magic.as_ptr(),
                    bad_magic.len(),
                    &mut hdr,
                    core::ptr::null_mut(),
                    0,
                    core::ptr::null_mut(),
                    0,
                )
            },
            -3
        );
        unsafe { lingtu_free_buffer(core::ptr::null_mut()) };
    }

    #[test]
    fn scene_cache_merge_stale_eviction_and_capped_drops() {
        let cache = lt_scene_cache_create(0.2, 120_000, 3, 2, 2);
        assert!(!cache.is_null());

        let base: [[f32; 3]; 5] = [
            [-1.0, -1.0, 0.0],
            [-1.0, -1.0, 1.0],
            [-1.0, -1.0, 2.0],
            [-1.0, -1.0, 3.0],
            [5.0, 5.0, 0.0],
        ];
        let mut count = 0u32;
        assert_eq!(
            unsafe {
                lt_scene_cache_ingest(
                    cache,
                    base.as_ptr() as *const f32,
                    5,
                    LT_SCENE_INGEST_REPLACE,
                    &mut count,
                )
            },
            0
        );
        assert_eq!(count, 5);

        let fresh: [[f32; 3]; 2] = [[-1.05, -1.05, 0.05], [2.0, 2.0, 0.0]];
        assert_eq!(
            unsafe {
                lt_scene_cache_ingest(
                    cache,
                    fresh.as_ptr() as *const f32,
                    2,
                    LT_SCENE_INGEST_MERGE_REPLACE_XY,
                    &mut count,
                )
            },
            0
        );
        assert_eq!(count, 6);

        assert_eq!(
            unsafe {
                lt_scene_cache_ingest(
                    cache,
                    fresh.as_ptr() as *const f32,
                    2,
                    LT_SCENE_INGEST_MERGE_REPLACE_XY,
                    &mut count,
                )
            },
            0
        );
        assert_eq!(count, 4);

        let mut snap = [[0.0f32; 3]; 4];
        let mut snap_n = 0u32;
        assert_eq!(
            unsafe {
                lt_scene_cache_points(cache, snap.as_mut_ptr() as *mut f32, 4, &mut snap_n)
            },
            0
        );
        assert_eq!(snap_n, 4);
        assert_eq!(snap[0], fresh[0]);
        assert_eq!(snap[1], base[3]);
        assert_eq!(snap[2], base[4]);
        assert_eq!(snap[3], fresh[1]);
        unsafe { lt_scene_cache_destroy(cache) };
    }

    #[test]
    fn scene_cache_hit_promotion_and_voxel_helpers() {
        let cache = lt_scene_cache_create(0.1, 3, 2, 3, 16);
        assert!(!cache.is_null());

        let frame1: [[f32; 3]; 4] = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
        ];
        let mut count = 0u32;
        assert_eq!(
            unsafe {
                lt_scene_cache_ingest(
                    cache,
                    frame1.as_ptr() as *const f32,
                    4,
                    LT_SCENE_INGEST_PROMOTE_HITS,
                    &mut count,
                )
            },
            0
        );
        assert_eq!(count, 0);
        assert_eq!(
            unsafe {
                lt_scene_cache_ingest(
                    cache,
                    frame1.as_ptr() as *const f32,
                    4,
                    LT_SCENE_INGEST_PROMOTE_HITS,
                    &mut count,
                )
            },
            0
        );
        assert!(count <= 3 && count > 0);
        unsafe { lt_scene_cache_destroy(cache) };

        let pts: [[f32; 3]; 4] = [
            [0.01, 0.01, 0.01],
            [0.02, 0.02, 0.02],
            [1.0, -2.0, 0.5],
            [1.01, -2.01, 0.51],
        ];
        let mut ds_pts = [[0.0f32; 3]; 4];
        let mut ds_idx = [0i64; 4];
        let mut ds_cnt = 0u32;
        assert_eq!(
            unsafe {
                lt_voxel_downsample_f32(
                    pts.as_ptr() as *const f32,
                    4,
                    0.15,
                    ds_pts.as_mut_ptr() as *mut f32,
                    ds_idx.as_mut_ptr(),
                    4,
                    &mut ds_cnt,
                )
            },
            0
        );
        assert_eq!(ds_cnt, 2);
        assert_eq!(&ds_idx[..2], &[0, 2]);
    }

    #[test]
    fn v3_viewer_and_sim_pack_c_abi_roundtrips_and_probes() {
        let mut z_stats = LtMinZDownsampleStats::default();
        assert_eq!(
            unsafe {
                lt_downsample_min_observed_z_f32(
                    core::ptr::null(),
                    5,
                    5,
                    2,
                    core::ptr::null_mut(),
                    0,
                    &mut z_stats,
                )
            },
            0
        );
        assert_eq!((z_stats.out_rows, z_stats.out_cols), (3, 3));

        let mut occ_summary = LtOccupancyGridSummary::default();
        assert_eq!(
            unsafe {
                lt_occupancy_grid_downsample_i8(
                    core::ptr::null(),
                    513,
                    513,
                    131_072,
                    core::ptr::null_mut(),
                    0,
                    &mut occ_summary,
                )
            },
            0
        );
        assert_eq!(
            (occ_summary.factor, occ_summary.out_rows, occ_summary.out_cols),
            (2, 257, 257)
        );

        let occ_i8 = [-1i8, 0, 100, 0];
        let mut occ_out = [0i8; 4];
        assert_eq!(
            unsafe {
                lt_occupancy_grid_downsample_i8(
                    occ_i8.as_ptr(),
                    2,
                    2,
                    16,
                    occ_out.as_mut_ptr(),
                    4,
                    &mut occ_summary,
                )
            },
            0
        );
        assert_eq!(occ_out, occ_i8);
        assert_eq!(
            (
                occ_summary.unknown_count,
                occ_summary.free_count,
                occ_summary.occupied_count
            ),
            (1, 2, 1)
        );

        let xyzi = [1.0f32, 2.0, 3.0, 50.0, 4.0, 5.0, 6.0, 120.0];
        let mut pc2 = [0u8; 48];
        assert_eq!(
            unsafe {
                lt_pack_pointcloud2_xyzitr(
                    xyzi.as_ptr(),
                    core::ptr::null(),
                    core::ptr::null(),
                    2,
                    pc2.as_mut_ptr(),
                    pc2.len(),
                )
            },
            0
        );
        let mut unpacked = [0.0f32; 6];
        let mut kept = 0u32;
        assert_eq!(
            unsafe {
                lt_unpack_pointcloud2_xyz_strided(
                    pc2.as_ptr(),
                    pc2.len(),
                    2,
                    24,
                    0,
                    4,
                    8,
                    1,
                    unpacked.as_mut_ptr(),
                    2,
                    &mut kept,
                )
            },
            0
        );
        assert_eq!(kept, 2);
        assert_eq!(unpacked, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
    }

    #[test]
    fn null_safety_across_v3_c_abi() {
        assert!(lt_scene_cache_create(f64::NAN, 100, 1, 1, 1).is_null());
        assert!(lt_scene_cache_create(0.1, 0, 1, 1, 1).is_null());
        unsafe {
            lt_scene_cache_destroy(core::ptr::null_mut());
            assert_eq!(lt_scene_cache_clear(core::ptr::null_mut()), -1);
            assert_eq!(
                lt_downsample_min_observed_z_f32(
                    core::ptr::null(),
                    4,
                    4,
                    2,
                    core::ptr::null_mut(),
                    4,
                    core::ptr::null_mut(),
                ),
                -2
            );
            assert_eq!(
                lt_occupancy_grid_downsample_f32(
                    core::ptr::null(),
                    4,
                    4,
                    16,
                    core::ptr::null_mut(),
                    16,
                    core::ptr::null_mut(),
                ),
                -2
            );
            assert_eq!(
                lt_semantic_colors_rgb_i32(
                    core::ptr::null(),
                    4,
                    core::ptr::null(),
                    core::ptr::null(),
                    0,
                    core::ptr::null_mut(),
                    4,
                ),
                -2
            );
            assert_eq!(
                lt_pack_pointcloud2_xyzitr(
                    core::ptr::null(),
                    core::ptr::null(),
                    core::ptr::null(),
                    4,
                    core::ptr::null_mut(),
                    96,
                ),
                -2
            );
            assert_eq!(
                lt_pack_livox_custom_points(
                    core::ptr::null(),
                    core::ptr::null(),
                    core::ptr::null(),
                    4,
                    core::ptr::null_mut(),
                    76,
                ),
                -2
            );
            let mut out_cnt = 0u32;
            assert_eq!(
                lt_unpack_pointcloud2_xyz_strided(
                    core::ptr::null(),
                    0,
                    4,
                    24,
                    0,
                    4,
                    8,
                    1,
                    core::ptr::null_mut(),
                    4,
                    &mut out_cnt,
                ),
                -2
            );
        }
    }
}
