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
use crate::scene_cache::LtSceneCacheConfig;
use crate::sim_pack::{
    LT_LIVOX_CUSTOM_POINT_BYTES, LT_POINTCLOUD2_XYZITR_STEP,
};
use crate::viewer_ops::{
    LtMinZDownsampleStats, LtOccupancyGridSummary,
};
use crate::LT_POINTCLOUD_CODEC_ABI_VERSION;


mod scene_cache_ffi;
#[cfg(test)]
mod tests;
mod viewer_sim_ffi;

pub use scene_cache_ffi::*;
pub use viewer_sim_ffi::*;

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

