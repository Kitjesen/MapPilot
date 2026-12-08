use std::ffi::c_int;
use std::panic::{catch_unwind, AssertUnwindSafe};

use crate::sim_pack::{
    pack_livox_custom_points, pack_pointcloud2_xyzitr, unpack_pointcloud2_xyz_strided,
    LT_LIVOX_CUSTOM_POINT_BYTES, LT_POINTCLOUD2_XYZITR_STEP,
};
use crate::viewer_ops::{
    downsample_min_observed_z_f32, downsample_occupancy_grid, grid_downsample_factor,
    map_semantic_colors_i32, LtMinZDownsampleStats, LtOccupancyGridSummary,
};

use super::checked_slice_bytes;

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

