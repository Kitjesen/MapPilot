//! Image rotation and RGB/BGR <-> NV12 conversion matching C++ `image_transform.hpp`.

use crate::record::RecordHeader;

pub fn normalize_rotation(degrees: i32) -> Result<i32, String> {
    let normalized = degrees.rem_euclid(360);
    match normalized {
        0 | 90 | 180 | 270 => Ok(normalized),
        _ => Err(format!("Unsupported camera rotation degrees: {degrees}")),
    }
}

#[inline]
fn clamp_u8(value: i32) -> u8 {
    value.clamp(0, 255) as u8
}

pub fn rotate_intrinsics(header: &mut RecordHeader, rotate_deg: i32) -> Result<(), String> {
    let rot = normalize_rotation(rotate_deg)?;
    if rot == 0 {
        return Ok(());
    }
    let w = header.width;
    let h = header.height;
    let fx = header.fx;
    let fy = header.fy;
    let cx = header.cx;
    let cy = header.cy;
    let p1 = header.dist_p1;
    let p2 = header.dist_p2;

    if rot == 180 {
        header.cx = if w > 0 { (w - 1) as f64 - cx } else { cx };
        header.cy = if h > 0 { (h - 1) as f64 - cy } else { cy };
        header.dist_p1 = -p1;
        header.dist_p2 = -p2;
        return Ok(());
    }
    header.width = h;
    header.height = w;
    header.fx = fy;
    header.fy = fx;
    if rot == 90 {
        header.cx = if h > 0 { (h - 1) as f64 - cy } else { cy };
        header.cy = cx;
        header.dist_p1 = p2;
        header.dist_p2 = -p1;
        return Ok(());
    }
    // rot == 270
    header.cx = cy;
    header.cy = if w > 0 { (w - 1) as f64 - cx } else { cx };
    header.dist_p1 = -p2;
    header.dist_p2 = p1;
    Ok(())
}

#[inline]
pub fn map_src_coords(dst_x: u32, dst_y: u32, src_w: u32, src_h: u32, rot: i32) -> (u32, u32) {
    match rot {
        90 => (dst_y, src_h - 1 - dst_x),
        180 => (src_w - 1 - dst_x, src_h - 1 - dst_y),
        270 => (src_w - 1 - dst_y, dst_x),
        _ => (dst_x, dst_y),
    }
}

pub fn rotate_rgb_or_bgr(
    src: &[u8],
    width: u32,
    height: u32,
    rotate_deg: i32,
    out: &mut Vec<u8>,
    swap_rb: bool,
) -> Result<(u32, u32), String> {
    let rot = normalize_rotation(rotate_deg)?;
    let bytes = (width as usize) * (height as usize) * 3;
    if src.len() < bytes {
        return Err("truncated RGB/BGR buffer".to_owned());
    }
    if rot == 0 && !swap_rb {
        out.clear();
        out.extend_from_slice(&src[..bytes]);
        return Ok((width, height));
    }
    let (out_w, out_h) = if rot == 90 || rot == 270 {
        (height, width)
    } else {
        (width, height)
    };
    out.resize(bytes, 0);
    let c0 = if swap_rb { 2usize } else { 0usize };
    let c2 = if swap_rb { 0usize } else { 2usize };
    if rot == 0 {
        let mut i = 0;
        while i < bytes {
            out[i] = src[i + c0];
            out[i + 1] = src[i + 1];
            out[i + 2] = src[i + c2];
            i += 3;
        }
        return Ok((out_w, out_h));
    }
    for y in 0..out_h {
        for x in 0..out_w {
            let (sx, sy) = map_src_coords(x, y, width, height, rot);
            let si = ((sy as usize) * (width as usize) + (sx as usize)) * 3;
            let di = ((y as usize) * (out_w as usize) + (x as usize)) * 3;
            out[di] = src[si + c0];
            out[di + 1] = src[si + 1];
            out[di + 2] = src[si + c2];
        }
    }
    Ok((out_w, out_h))
}

pub fn rotate_depth_u16(
    src: &[u8],
    width: u32,
    height: u32,
    rotate_deg: i32,
    out: &mut Vec<u8>,
) -> Result<(u32, u32), String> {
    let rot = normalize_rotation(rotate_deg)?;
    let count = (width as usize) * (height as usize);
    let bytes = count * 2;
    if src.len() < bytes {
        return Err("truncated depth U16 buffer".to_owned());
    }
    if rot == 0 {
        out.clear();
        out.extend_from_slice(&src[..bytes]);
        return Ok((width, height));
    }
    let (out_w, out_h) = if rot == 90 || rot == 270 {
        (height, width)
    } else {
        (width, height)
    };
    out.resize(bytes, 0);
    if rot == 180 {
        for i in 0..count {
            let si = (count - 1 - i) * 2;
            let di = i * 2;
            out[di] = src[si];
            out[di + 1] = src[si + 1];
        }
        return Ok((out_w, out_h));
    }
    for y in 0..out_h {
        for x in 0..out_w {
            let (sx, sy) = map_src_coords(x, y, width, height, rot);
            let si = ((sy as usize) * (width as usize) + (sx as usize)) * 2;
            let di = ((y as usize) * (out_w as usize) + (x as usize)) * 2;
            out[di] = src[si];
            out[di + 1] = src[si + 1];
        }
    }
    Ok((out_w, out_h))
}

/// Convert packed RGB8/BGR8 directly into rotated upright NV12 (BT.601 studio range)
/// in one pass without an intermediate rotated RGB buffer.
pub fn packed_color_to_nv12(
    src: &[u8],
    width: u32,
    height: u32,
    is_bgr: bool,
    rotate_deg: i32,
    out_nv12: &mut Vec<u8>,
) -> Result<(u32, u32), String> {
    let rot = normalize_rotation(rotate_deg)?;
    if (width & 1) != 0 || (height & 1) != 0 {
        return Err("NV12 requires even frame dimensions".to_owned());
    }
    let src_bytes = (width as usize) * (height as usize) * 3;
    if src.len() < src_bytes {
        return Err("truncated packed color buffer".to_owned());
    }
    let (out_w, out_h) = if rot == 90 || rot == 270 {
        (height, width)
    } else {
        (width, height)
    };
    let y_bytes = (out_w as usize) * (out_h as usize);
    out_nv12.resize(y_bytes + y_bytes / 2, 0);
    let (dst_y, dst_uv) = out_nv12.split_at_mut(y_bytes);

    let r_off = if is_bgr { 2usize } else { 0usize };
    let b_off = if is_bgr { 0usize } else { 2usize };

    let mut dy = 0u32;
    while dy < out_h {
        let mut dx = 0u32;
        while dx < out_w {
            let mut sum_r = 0i32;
            let mut sum_g = 0i32;
            let mut sum_b = 0i32;
            for oy in 0..2u32 {
                for ox in 0..2u32 {
                    let (sx, sy) = map_src_coords(dx + ox, dy + oy, width, height, rot);
                    let pi = ((sy as usize) * (width as usize) + (sx as usize)) * 3;
                    let r = src[pi + r_off] as i32;
                    let g = src[pi + 1] as i32;
                    let b = src[pi + b_off] as i32;
                    let y_val = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16;
                    dst_y[(dy + oy) as usize * out_w as usize + (dx + ox) as usize] =
                        clamp_u8(y_val);
                    sum_r += r;
                    sum_g += g;
                    sum_b += b;
                }
            }
            let ar = (sum_r + 2) >> 2;
            let ag = (sum_g + 2) >> 2;
            let ab = (sum_b + 2) >> 2;
            let u_val = ((-38 * ar - 74 * ag + 112 * ab + 128) >> 8) + 128;
            let v_val = ((112 * ar - 94 * ag - 18 * ab + 128) >> 8) + 128;
            let uv_idx = (dy / 2) as usize * out_w as usize + dx as usize;
            dst_uv[uv_idx] = clamp_u8(u_val);
            dst_uv[uv_idx + 1] = clamp_u8(v_val);
            dx += 2;
        }
        dy += 2;
    }
    Ok((out_w, out_h))
}

/// Rotate packed NV12 while preserving `[U, V]` byte pairs as one chroma sample.
pub fn rotate_nv12(
    src: &[u8],
    width: u32,
    height: u32,
    rotate_deg: i32,
    out_nv12: &mut Vec<u8>,
) -> Result<(u32, u32), String> {
    let rot = normalize_rotation(rotate_deg)?;
    if (width & 1) != 0 || (height & 1) != 0 {
        return Err("NV12 requires even frame dimensions".to_owned());
    }
    let y_bytes = (width as usize) * (height as usize);
    let total_bytes = y_bytes + y_bytes / 2;
    if src.len() < total_bytes {
        return Err("truncated NV12 buffer".to_owned());
    }
    if rot == 0 {
        out_nv12.clear();
        out_nv12.extend_from_slice(&src[..total_bytes]);
        return Ok((width, height));
    }
    let (out_w, out_h) = if rot == 90 || rot == 270 {
        (height, width)
    } else {
        (width, height)
    };
    out_nv12.resize(total_bytes, 0);
    let (dst_y, dst_uv) = out_nv12.split_at_mut(y_bytes);
    let src_uv = &src[y_bytes..total_bytes];

    if rot == 180 {
        for i in 0..y_bytes {
            dst_y[i] = src[y_bytes - 1 - i];
        }
        let uv_pairs = y_bytes / 4;
        for i in 0..uv_pairs {
            let si = (uv_pairs - 1 - i) * 2;
            let di = i * 2;
            dst_uv[di] = src_uv[si];
            dst_uv[di + 1] = src_uv[si + 1];
        }
        return Ok((out_w, out_h));
    }

    for dy in 0..out_h {
        for dx in 0..out_w {
            let (sx, sy) = map_src_coords(dx, dy, width, height, rot);
            dst_y[dy as usize * out_w as usize + dx as usize] =
                src[sy as usize * width as usize + sx as usize];
        }
    }
    let src_uv_w = width / 2;
    let src_uv_h = height / 2;
    let dst_uv_w = out_w / 2;
    let dst_uv_h = out_h / 2;
    for dy in 0..dst_uv_h {
        for dx in 0..dst_uv_w {
            let (sx, sy) = map_src_coords(dx, dy, src_uv_w, src_uv_h, rot);
            let si = (sy as usize * src_uv_w as usize + sx as usize) * 2;
            let di = (dy as usize * dst_uv_w as usize + dx as usize) * 2;
            dst_uv[di] = src_uv[si];
            dst_uv[di + 1] = src_uv[si + 1];
        }
    }
    Ok((out_w, out_h))
}
