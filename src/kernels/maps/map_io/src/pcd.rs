#![forbid(unsafe_code)]

use std::fs::{self, File};
use std::io::{BufRead, BufReader, Read, Seek, SeekFrom, Write};
use std::path::Path;

use crate::common::{
    fast_floor_i64, fast_set_with_capacity, LtMapBounds, LtMapPointXyz, MapError, MapResult,
};

const MAX_FIELDS: usize = 256;
const MAX_SCALARS: usize = 65_536;
const MAX_STRIDE_BYTES: usize = 1_048_576;
const SEEK_THRESHOLD_BYTES: u64 = 8_192;
const CHUNK_TARGET_BYTES: u64 = 1024 * 1024;
const FULL_VALIDATE_ASCII_MAX_BYTES: u64 = 1024 * 1024;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapPcdFilterOptions {
    pub voxel_size: f64,
    pub bounds: LtMapBounds,
    pub invert_bounds: u8,
    pub _pad: [u8; 7],
}

#[derive(Clone, Debug, Default)]
pub struct PcdSampledOutput {
    pub total_points: u64,
    pub stride: u64,
    pub points: Vec<LtMapPointXyz>,
}

#[derive(Default)]
struct PcdHeader {
    fields: Vec<String>,
    sizes: Vec<usize>,
    types: Vec<String>,
    counts: Vec<usize>,
    data: String,
    points: i64,
    width: i64,
    height: i64,
    fields_declared: bool,
    sizes_declared: bool,
    types_declared: bool,
    counts_declared: bool,
    points_declared: bool,
    width_declared: bool,
    height_declared: bool,
}

struct ScalarLayout {
    byte_stride: usize,
    x_scalar: usize,
    y_scalar: usize,
    z_scalar: usize,
    x_byte: usize,
    y_byte: usize,
    z_byte: usize,
}

#[inline(always)]
pub fn is_finite_point(p: LtMapPointXyz) -> bool {
    // IEEE-754: `NaN.abs() < 1e7` and `(±Inf).abs() < 1e7` are all false.
    (p.x.abs() < 1.0e7) & (p.y.abs() < 1.0e7) & (p.z.abs() < 1.0e7)
}

fn parse_positive_usize(s: &str) -> Option<usize> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let val: usize = s.parse().ok()?;
    (val > 0).then_some(val)
}

fn parse_non_negative_i64(s: &str) -> Option<i64> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let val: i64 = s.parse().ok()?;
    (val >= 0).then_some(val)
}

fn build_layout(header: &PcdHeader) -> MapResult<ScalarLayout> {
    if header.fields.is_empty() {
        return Err(MapError::format("PCD missing FIELDS"));
    }
    if header.fields.len() > MAX_FIELDS {
        return Err(MapError::format("PCD has too many fields"));
    }
    let n = header.fields.len();
    let sizes = if header.sizes.is_empty() {
        vec![4usize; n]
    } else {
        header.sizes.clone()
    };
    let types = if header.types.is_empty() {
        vec!["F".to_string(); n]
    } else {
        header.types.clone()
    };
    let counts = if header.counts.is_empty() {
        vec![1usize; n]
    } else {
        header.counts.clone()
    };
    if sizes.len() != n || types.len() != n || counts.len() != n {
        return Err(MapError::format("PCD FIELDS/SIZE/TYPE/COUNT length mismatch"));
    }

    let mut scalar = 0usize;
    let mut byte_offset = 0usize;
    let mut x_scalar = None;
    let mut y_scalar = None;
    let mut z_scalar = None;
    let mut x_byte = 0usize;
    let mut y_byte = 0usize;
    let mut z_byte = 0usize;

    for i in 0..n {
        let field = header.fields[i].to_ascii_lowercase();
        let count = counts[i];
        let size = sizes[i];
        let ty = types[i].to_ascii_uppercase();
        let valid_type_size = (ty == "F" && (size == 4 || size == 8))
            || ((ty == "I" || ty == "U") && matches!(size, 1 | 2 | 4 | 8));
        if count == 0 || size == 0 || !valid_type_size {
            return Err(MapError::format("PCD field layout is invalid"));
        }
        if count > MAX_SCALARS
            || scalar > MAX_SCALARS - count
            || size > MAX_STRIDE_BYTES / count
            || byte_offset > MAX_STRIDE_BYTES - size * count
        {
            return Err(MapError::format("PCD field layout exceeds parser limits"));
        }
        if count == 1 {
            match field.as_str() {
                "x" => {
                    if x_scalar.is_some() {
                        return Err(MapError::format("PCD contains duplicate x field"));
                    }
                    x_scalar = Some(scalar);
                    x_byte = byte_offset;
                }
                "y" => {
                    if y_scalar.is_some() {
                        return Err(MapError::format("PCD contains duplicate y field"));
                    }
                    y_scalar = Some(scalar);
                    y_byte = byte_offset;
                }
                "z" => {
                    if z_scalar.is_some() {
                        return Err(MapError::format("PCD contains duplicate z field"));
                    }
                    z_scalar = Some(scalar);
                    z_byte = byte_offset;
                }
                _ => {}
            }
        }
        if matches!(field.as_str(), "x" | "y" | "z") && (count != 1 || ty != "F" || size != 4) {
            return Err(MapError::format("PCD x/y/z fields must be scalar float32"));
        }
        scalar += count;
        byte_offset += size * count;
    }

    let (Some(xs), Some(ys), Some(zs)) = (x_scalar, y_scalar, z_scalar) else {
        return Err(MapError::format("PCD missing x/y/z fields"));
    };
    Ok(ScalarLayout {
        byte_stride: byte_offset,
        x_scalar: xs,
        y_scalar: ys,
        z_scalar: zs,
        x_byte,
        y_byte,
        z_byte,
    })
}

fn parse_header_from_reader<R: BufRead>(reader: &mut R) -> MapResult<PcdHeader> {
    let mut header = PcdHeader::default();
    let mut raw_line = Vec::new();
    loop {
        raw_line.clear();
        let n = reader
            .read_until(b'\n', &mut raw_line)
            .map_err(|e| MapError::io(format!("failed to read PCD header: {e}")))?;
        if n == 0 {
            break;
        }
        if raw_line.last() == Some(&b'\n') {
            raw_line.pop();
        }
        if raw_line.last() == Some(&b'\r') {
            raw_line.pop();
        }
        let line = String::from_utf8_lossy(&raw_line);
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts.is_empty() {
            continue;
        }
        match parts[0].to_ascii_uppercase().as_str() {
            "FIELDS" => {
                if header.fields_declared || parts.len() <= 1 {
                    return Err(MapError::format(
                        "PCD FIELDS declaration is invalid or duplicated",
                    ));
                }
                header.fields_declared = true;
                header.fields = parts[1..].iter().map(|s| (*s).to_string()).collect();
            }
            "SIZE" => {
                if header.sizes_declared || parts.len() <= 1 {
                    return Err(MapError::format(
                        "PCD SIZE declaration is invalid or duplicated",
                    ));
                }
                header.sizes_declared = true;
                header.sizes.clear();
                for &p in &parts[1..] {
                    let v = parse_positive_usize(p)
                        .ok_or_else(|| MapError::format("PCD SIZE contains an invalid integer"))?;
                    header.sizes.push(v);
                }
            }
            "TYPE" => {
                if header.types_declared || parts.len() <= 1 {
                    return Err(MapError::format(
                        "PCD TYPE declaration is invalid or duplicated",
                    ));
                }
                header.types_declared = true;
                header.types = parts[1..].iter().map(|s| s.to_ascii_uppercase()).collect();
            }
            "COUNT" => {
                if header.counts_declared || parts.len() <= 1 {
                    return Err(MapError::format(
                        "PCD COUNT declaration is invalid or duplicated",
                    ));
                }
                header.counts_declared = true;
                header.counts.clear();
                for &p in &parts[1..] {
                    let v = parse_positive_usize(p).ok_or_else(|| {
                        MapError::format("PCD COUNT contains an invalid integer")
                    })?;
                    header.counts.push(v);
                }
            }
            "POINTS" => {
                if header.points_declared || parts.len() != 2 {
                    return Err(MapError::format(
                        "PCD POINTS declaration is invalid or duplicated",
                    ));
                }
                header.points = parse_non_negative_i64(parts[1]).ok_or_else(|| {
                    MapError::format("PCD POINTS declaration is invalid or duplicated")
                })?;
                header.points_declared = true;
            }
            "WIDTH" => {
                if header.width_declared || parts.len() != 2 {
                    return Err(MapError::format(
                        "PCD WIDTH declaration is invalid or duplicated",
                    ));
                }
                header.width = parse_non_negative_i64(parts[1]).ok_or_else(|| {
                    MapError::format("PCD WIDTH declaration is invalid or duplicated")
                })?;
                header.width_declared = true;
            }
            "HEIGHT" => {
                if header.height_declared || parts.len() != 2 {
                    return Err(MapError::format(
                        "PCD HEIGHT declaration is invalid or duplicated",
                    ));
                }
                header.height = parse_non_negative_i64(parts[1]).ok_or_else(|| {
                    MapError::format("PCD HEIGHT declaration is invalid or duplicated")
                })?;
                header.height_declared = true;
            }
            "DATA" => {
                if !header.data.is_empty() || parts.len() != 2 {
                    return Err(MapError::format(
                        "PCD DATA declaration is invalid or duplicated",
                    ));
                }
                header.data = parts[1].to_ascii_lowercase();
                break;
            }
            _ => {}
        }
    }

    if header.width_declared != header.height_declared {
        return Err(MapError::format(
            "PCD WIDTH and HEIGHT must be declared together",
        ));
    }
    if header.width_declared {
        let dims = header
            .width
            .checked_mul(header.height)
            .ok_or_else(|| MapError::format("PCD WIDTH x HEIGHT overflows point count"))?;
        if header.points_declared && header.points != dims {
            return Err(MapError::format("PCD POINTS does not match WIDTH x HEIGHT"));
        }
        if !header.points_declared {
            header.points = dims;
            header.points_declared = true;
        }
    }
    Ok(header)
}

fn resolve_binary_point_count(
    header: &PcdHeader,
    layout: &ScalarLayout,
    remaining_bytes: u64,
) -> MapResult<u64> {
    if layout.byte_stride == 0 {
        return Err(MapError::format("PCD binary stride is invalid"));
    }
    let stride = layout.byte_stride as u64;
    let available = remaining_bytes / stride;
    if header.points_declared {
        if header.points < 0 || (header.points as u64) > available {
            return Err(MapError::format(
                "PCD binary payload does not match declared point count",
            ));
        }
        return Ok(header.points as u64);
    }
    if remaining_bytes % stride != 0 {
        return Err(MapError::format("PCD binary payload does not match its stride"));
    }
    Ok(available)
}

#[inline]
fn parse_ascii_point_row(line: &str, layout: &ScalarLayout) -> Option<LtMapPointXyz> {
    let max_idx = layout.x_scalar.max(layout.y_scalar).max(layout.z_scalar);
    let mut x = 0.0_f32;
    let mut y = 0.0_f32;
    let mut z = 0.0_f32;
    let mut count = 0usize;
    for tok in line.split_whitespace() {
        let Ok(v) = tok.parse::<f32>() else {
            break;
        };
        if count == layout.x_scalar {
            x = v;
        }
        if count == layout.y_scalar {
            y = v;
        }
        if count == layout.z_scalar {
            z = v;
        }
        count += 1;
        if count > max_idx {
            break;
        }
    }
    if count <= max_idx {
        return None;
    }
    let pt = LtMapPointXyz { x, y, z };
    is_finite_point(pt).then_some(pt)
}

/// Pure safe LZF decompression matching PCL/liblzf format.
pub fn lzf_decompress(input: &[u8], out_size: usize) -> Option<Vec<u8>> {
    let mut out = vec![0u8; out_size];
    let mut ip = 0usize;
    let mut op = 0usize;
    let in_len = input.len();
    while ip < in_len {
        let control = input[ip] as usize;
        ip += 1;
        if control < 32 {
            let length = control + 1;
            let ip_end = ip.checked_add(length)?;
            let op_end = op.checked_add(length)?;
            if ip_end > in_len || op_end > out_size {
                return None;
            }
            out[op..op_end].copy_from_slice(&input[ip..ip_end]);
            ip = ip_end;
            op = op_end;
            continue;
        }
        let mut length = control >> 5;
        if length == 7 {
            if ip >= in_len {
                return None;
            }
            length += input[ip] as usize;
            ip += 1;
        }
        if ip >= in_len {
            return None;
        }
        let back = ((control & 0x1f) << 8) + (input[ip] as usize) + 1;
        ip += 1;
        length += 2;
        let op_end = op.checked_add(length)?;
        if back > op || op_end > out_size {
            return None;
        }
        let src = op - back;
        if back >= length {
            out.copy_within(src..src + length, op);
        } else if back == 1 {
            let byte = out[src];
            out[op..op_end].fill(byte);
        } else if back == 4 {
            let p = [out[src], out[src + 1], out[src + 2], out[src + 3]];
            let p8 = [p[0], p[1], p[2], p[3], p[0], p[1], p[2], p[3]];
            let mut chunks = out[op..op_end].chunks_exact_mut(8);
            for c in &mut chunks {
                c.copy_from_slice(&p8);
            }
            let rem = chunks.into_remainder();
            rem.copy_from_slice(&p8[..rem.len()]);
        } else if back == 8 {
            let mut p8 = [0u8; 8];
            p8.copy_from_slice(&out[src..src + 8]);
            let mut chunks = out[op..op_end].chunks_exact_mut(8);
            for c in &mut chunks {
                c.copy_from_slice(&p8);
            }
            let rem = chunks.into_remainder();
            rem.copy_from_slice(&p8[..rem.len()]);
        } else if back == 12 {
            let mut p48 = [0u8; 48];
            p48[..12].copy_from_slice(&out[src..src + 12]);
            p48.copy_within(0..12, 12);
            p48.copy_within(0..24, 24);
            let mut chunks = out[op..op_end].chunks_exact_mut(48);
            for c in &mut chunks {
                c.copy_from_slice(&p48);
            }
            let rem = chunks.into_remainder();
            rem.copy_from_slice(&p48[..rem.len()]);
        } else if back <= 32 {
            let mut pat = [0u8; 32];
            pat[..back].copy_from_slice(&out[src..src + back]);
            let mut chunks = out[op..op_end].chunks_exact_mut(back);
            for c in &mut chunks {
                c.copy_from_slice(&pat[..back]);
            }
            let rem = chunks.into_remainder();
            rem.copy_from_slice(&pat[..rem.len()]);
        } else {
            let mut copied = back;
            out.copy_within(src..src + back, op);
            while copied < length {
                let step = copied.min(length - copied);
                out.copy_within(op..op + step, op + copied);
                copied += step;
            }
        }
        op = op_end;
    }
    (op == out_size).then_some(out)
}

#[inline]
fn read_le_f32(slice: &[u8], off: usize) -> f32 {
    f32::from_le_bytes([slice[off], slice[off + 1], slice[off + 2], slice[off + 3]])
}

fn load_ascii_points<R: BufRead>(reader: &mut R, layout: &ScalarLayout) -> MapResult<Vec<LtMapPointXyz>> {
    let mut points = Vec::new();
    let mut line = String::new();
    loop {
        line.clear();
        let n = reader
            .read_line(&mut line)
            .map_err(|e| MapError::io(format!("failed to read ASCII PCD: {e}")))?;
        if n == 0 {
            break;
        }
        let trimmed = line.trim_end_matches(['\r', '\n']);
        if trimmed.is_empty() {
            continue;
        }
        if let Some(pt) = parse_ascii_point_row(trimmed, layout) {
            points.push(pt);
        }
    }
    Ok(points)
}

fn append_binary_points_from_slice(
    payload: &[u8],
    layout: &ScalarLayout,
    point_count: usize,
    out: &mut Vec<LtMapPointXyz>,
) {
    let stride = layout.byte_stride;
    let total_bytes = point_count * stride;
    let slice = &payload[..total_bytes];
    if stride == 12 && layout.x_byte == 0 && layout.y_byte == 4 && layout.z_byte == 8 {
        const BATCH: usize = 64;
        let mut batch = [LtMapPointXyz::default(); BATCH];
        let mut chunks = slice.chunks_exact(BATCH * 12);
        for chunk in &mut chunks {
            let mut all_ok = true;
            for (dst, rec) in batch.iter_mut().zip(chunk.chunks_exact(12)) {
                let pt = LtMapPointXyz {
                    x: f32::from_le_bytes([rec[0], rec[1], rec[2], rec[3]]),
                    y: f32::from_le_bytes([rec[4], rec[5], rec[6], rec[7]]),
                    z: f32::from_le_bytes([rec[8], rec[9], rec[10], rec[11]]),
                };
                all_ok &= is_finite_point(pt);
                *dst = pt;
            }
            if all_ok {
                out.extend_from_slice(&batch);
            } else {
                for &pt in &batch {
                    if is_finite_point(pt) {
                        out.push(pt);
                    }
                }
            }
        }
        for rec in chunks.remainder().chunks_exact(12) {
            let pt = LtMapPointXyz {
                x: f32::from_le_bytes([rec[0], rec[1], rec[2], rec[3]]),
                y: f32::from_le_bytes([rec[4], rec[5], rec[6], rec[7]]),
                z: f32::from_le_bytes([rec[8], rec[9], rec[10], rec[11]]),
            };
            if is_finite_point(pt) {
                out.push(pt);
            }
        }
        return;
    }
    let xb = layout.x_byte;
    let yb = layout.y_byte;
    let zb = layout.z_byte;
    for rec in slice.chunks_exact(stride) {
        let pt = LtMapPointXyz {
            x: read_le_f32(rec, xb),
            y: read_le_f32(rec, yb),
            z: read_le_f32(rec, zb),
        };
        if is_finite_point(pt) {
            out.push(pt);
        }
    }
}

fn load_binary_points_from_slice(
    payload: &[u8],
    layout: &ScalarLayout,
    point_count: usize,
) -> Vec<LtMapPointXyz> {
    let mut points = Vec::with_capacity(point_count);
    append_binary_points_from_slice(payload, layout, point_count, &mut points);
    points
}

fn load_binary_points_from_reader<R: Read>(
    reader: &mut R,
    layout: &ScalarLayout,
    point_count: u64,
) -> MapResult<Vec<LtMapPointXyz>> {
    let payload_bytes_u64 = point_count
        .checked_mul(layout.byte_stride as u64)
        .ok_or_else(|| MapError::format("PCD binary payload exceeds addressable memory"))?;
    let _ = usize::try_from(payload_bytes_u64)
        .map_err(|_| MapError::format("PCD binary payload exceeds addressable memory"))?;
    let chunk_points = ((64 * 1024) / layout.byte_stride.max(1)).max(1);
    let total = point_count as usize;
    let mut points = Vec::with_capacity(total);
    let mut chunk = vec![0u8; chunk_points * layout.byte_stride];
    let mut remaining = total;
    while remaining > 0 {
        let n = remaining.min(chunk_points);
        let read_bytes = n * layout.byte_stride;
        reader
            .read_exact(&mut chunk[..read_bytes])
            .map_err(|_| MapError::format("PCD binary payload is unreadable"))?;
        append_binary_points_from_slice(&chunk[..read_bytes], layout, n, &mut points);
        remaining -= n;
    }
    Ok(points)
}

fn load_compressed_points_from_reader<R: Read>(
    reader: &mut R,
    header: &PcdHeader,
    layout: &ScalarLayout,
    remaining_bytes: u64,
) -> MapResult<Vec<LtMapPointXyz>> {
    if remaining_bytes < 8 {
        return Err(MapError::format("PCD binary_compressed header is truncated"));
    }
    let mut size_buf = [0u8; 8];
    reader
        .read_exact(&mut size_buf)
        .map_err(|_| MapError::format("PCD binary_compressed header is truncated"))?;
    let comp_size = u32::from_le_bytes([size_buf[0], size_buf[1], size_buf[2], size_buf[3]]) as usize;
    let uncomp_size =
        u32::from_le_bytes([size_buf[4], size_buf[5], size_buf[6], size_buf[7]]) as u64;
    if (comp_size as u64) > remaining_bytes - 8 {
        return Err(MapError::format("PCD binary_compressed payload is truncated"));
    }
    let point_count = if header.points_declared {
        header.points as u64
    } else {
        0u64
    };
    let expected = point_count
        .checked_mul(layout.byte_stride as u64)
        .ok_or_else(|| {
            MapError::format("PCD binary_compressed size does not match its fields and point count")
        })?;
    if uncomp_size != expected {
        return Err(MapError::format(
            "PCD binary_compressed size does not match its fields and point count",
        ));
    }
    let mut compressed = vec![0u8; comp_size];
    reader
        .read_exact(&mut compressed)
        .map_err(|_| MapError::format("PCD binary_compressed payload is truncated"))?;
    let data = lzf_decompress(&compressed, uncomp_size as usize)
        .ok_or_else(|| MapError::format("PCD binary_compressed payload is corrupt"))?;

    let n = point_count as usize;
    let x_base = n * layout.x_byte;
    let y_base = n * layout.y_byte;
    let z_base = n * layout.z_byte;
    let mut points = Vec::with_capacity(n);
    for i in 0..n {
        let off = i * 4;
        let pt = LtMapPointXyz {
            x: read_le_f32(&data, x_base + off),
            y: read_le_f32(&data, y_base + off),
            z: read_le_f32(&data, z_base + off),
        };
        if is_finite_point(pt) {
            points.push(pt);
        }
    }
    Ok(points)
}

fn read_binary_point_at(
    file: &mut File,
    data_start: u64,
    layout: &ScalarLayout,
    index: u64,
) -> MapResult<LtMapPointXyz> {
    let min_byte = layout.x_byte.min(layout.y_byte).min(layout.z_byte);
    let max_byte = layout.x_byte.max(layout.y_byte).max(layout.z_byte);
    let span = (max_byte - min_byte) + 4;
    let byte_offset = index
        .checked_mul(layout.byte_stride as u64)
        .and_then(|v| v.checked_add(min_byte as u64))
        .and_then(|v| v.checked_add(data_start))
        .ok_or_else(|| MapError::format("PCD binary offset overflow"))?;
    file.seek(SeekFrom::Start(byte_offset))
        .map_err(|_| MapError::format("PCD binary payload is unreadable"))?;
    let mut stack_buf = [0u8; 64];
    let mut heap_buf = Vec::new();
    let buf: &mut [u8] = if span <= stack_buf.len() {
        &mut stack_buf[..span]
    } else {
        heap_buf.resize(span, 0);
        &mut heap_buf
    };
    file.read_exact(buf)
        .map_err(|_| MapError::format("PCD binary payload is unreadable"))?;
    Ok(LtMapPointXyz {
        x: read_le_f32(buf, layout.x_byte - min_byte),
        y: read_le_f32(buf, layout.y_byte - min_byte),
        z: read_le_f32(buf, layout.z_byte - min_byte),
    })
}

pub fn parse_pcd_bytes(bytes: &[u8]) -> MapResult<Vec<LtMapPointXyz>> {
    let mut cursor = std::io::Cursor::new(bytes);
    let header = parse_header_from_reader(&mut cursor)?;
    let layout = build_layout(&header)?;
    let data_start = cursor.position() as usize;
    match header.data.as_str() {
        "ascii" => load_ascii_points(&mut cursor, &layout),
        "binary" => {
            let remaining = (bytes.len() - data_start) as u64;
            let point_count = resolve_binary_point_count(&header, &layout, remaining)?;
            let payload_bytes = (point_count as usize)
                .checked_mul(layout.byte_stride)
                .ok_or_else(|| MapError::format("PCD binary payload exceeds addressable memory"))?;
            Ok(load_binary_points_from_slice(
                &bytes[data_start..data_start + payload_bytes],
                &layout,
                point_count as usize,
            ))
        }
        "binary_compressed" => {
            let remaining = (bytes.len() - data_start) as u64;
            load_compressed_points_from_reader(&mut cursor, &header, &layout, remaining)
        }
        other => Err(MapError::format(format!(
            "unsupported PCD DATA format: {other}"
        ))),
    }
}

fn encode_xyz_prefix(count: usize, points: &[LtMapPointXyz]) -> Vec<u8> {
    let header = format!(
        "# .PCD v0.7 - Point Cloud Data file format\n\
         VERSION 0.7\n\
         FIELDS x y z\n\
         SIZE 4 4 4\n\
         TYPE F F F\n\
         COUNT 1 1 1\n\
         WIDTH {count}\n\
         HEIGHT 1\n\
         VIEWPOINT 0 0 0 1 0 0 0\n\
         POINTS {count}\n\
         DATA binary\n"
    );
    let mut out = vec![0; header.len() + points.len() * 12];
    let (prefix, payload) = out.split_at_mut(header.len());
    prefix.copy_from_slice(header.as_bytes());
    pack_binary_xyz(points, payload);
    out
}

fn pack_binary_xyz(points: &[LtMapPointXyz], dst: &mut [u8]) {
    for (p, record) in points.iter().zip(dst.chunks_exact_mut(12)) {
        record[..4].copy_from_slice(&p.x.to_le_bytes());
        record[4..8].copy_from_slice(&p.y.to_le_bytes());
        record[8..12].copy_from_slice(&p.z.to_le_bytes());
    }
}

pub fn encode_binary_xyz_pcd(points: &[LtMapPointXyz]) -> Vec<u8> {
    encode_xyz_prefix(points.len(), points)
}

fn load_binary_points_parallel(
    path: &Path,
    data_start: u64,
    layout: &ScalarLayout,
    point_count: u64,
) -> MapResult<Vec<LtMapPointXyz>> {
    let payload_bytes_u64 = point_count
        .checked_mul(layout.byte_stride as u64)
        .ok_or_else(|| MapError::format("PCD binary payload exceeds addressable memory"))?;
    let _ = usize::try_from(payload_bytes_u64)
        .map_err(|_| MapError::format("PCD binary payload exceeds addressable memory"))?;
    let total = point_count as usize;
    let stride = layout.byte_stride;
    let x_byte = layout.x_byte;
    let y_byte = layout.y_byte;
    let z_byte = layout.z_byte;
    let workers = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(2)
        .clamp(2, 6);
    let chunk_pts = total.div_ceil(workers);
    let mut points = vec![LtMapPointXyz::default(); total];
    let mut slice_meta = Vec::with_capacity(workers);
    let mut rest = points.as_mut_slice();
    let mut start_pt = 0usize;
    while !rest.is_empty() {
        let len = chunk_pts.min(rest.len());
        let (head, tail) = rest.split_at_mut(len);
        slice_meta.push((start_pt, len, head));
        rest = tail;
        start_pt += len;
    }

    let results: Vec<(usize, usize, MapResult<usize>)> = std::thread::scope(|scope| {
        let handles: Vec<_> = slice_meta
            .into_iter()
            .map(|(sp, len, dst)| {
                scope.spawn(move || {
                    let mut run = || -> MapResult<usize> {
                        let mut file = File::open(path).map_err(|_| {
                            MapError::io(format!("source PCD not found: {}", path.display()))
                        })?;
                        file.seek(SeekFrom::Start(data_start + (sp as u64) * (stride as u64)))
                            .map_err(|_| MapError::format("PCD binary payload is unreadable"))?;
                        let batch_pts = ((512 * 1024) / stride.max(1)).max(1);
                        let mut buf = vec![0u8; len.min(batch_pts) * stride];
                        let mut remaining = len;
                        let mut written = 0usize;
                        while remaining > 0 {
                            let n = remaining.min(batch_pts);
                            let read_bytes = n * stride;
                            file.read_exact(&mut buf[..read_bytes])
                                .map_err(|_| MapError::format("PCD binary payload is unreadable"))?;
                            let mut off = 0usize;
                            for _ in 0..n {
                                let pt = LtMapPointXyz {
                                    x: read_le_f32(&buf, off + x_byte),
                                    y: read_le_f32(&buf, off + y_byte),
                                    z: read_le_f32(&buf, off + z_byte),
                                };
                                if is_finite_point(pt) {
                                    dst[written] = pt;
                                    written += 1;
                                }
                                off += stride;
                            }
                            remaining -= n;
                        }
                        Ok(written)
                    };
                    (sp, len, run())
                })
            })
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });

    let mut counts = Vec::with_capacity(results.len());
    let mut all_full = true;
    for (sp, len, res) in results {
        let written = res?;
        if written != len {
            all_full = false;
        }
        counts.push((sp, written));
    }
    if !all_full {
        let mut cursor = 0usize;
        for (sp, written) in counts {
            if written > 0 && sp != cursor {
                points.copy_within(sp..sp + written, cursor);
            }
            cursor += written;
        }
        points.truncate(cursor);
    }
    Ok(points)
}

pub fn load_pcd_file(path: &Path) -> MapResult<Vec<LtMapPointXyz>> {
    let file =
        File::open(path).map_err(|_| MapError::io(format!("source PCD not found: {}", path.display())))?;
    let file_len = file
        .metadata()
        .map_err(|_| MapError::io("PCD payload size is unreadable"))?
        .len();
    let mut reader = BufReader::new(file);
    let header = parse_header_from_reader(&mut reader)?;
    let layout = build_layout(&header)?;
    let data_start = reader
        .stream_position()
        .map_err(|_| MapError::io("PCD payload position is unreadable"))?;

    match header.data.as_str() {
        "ascii" => load_ascii_points(&mut reader, &layout),
        "binary" => {
            let remaining = file_len
                .checked_sub(data_start)
                .ok_or_else(|| MapError::io("PCD payload size is unreadable"))?;
            let point_count = resolve_binary_point_count(&header, &layout, remaining)?;
            if point_count == 0 {
                return Ok(Vec::new());
            }
            if point_count >= 262_144 {
                drop(reader);
                return load_binary_points_parallel(path, data_start, &layout, point_count);
            }
            load_binary_points_from_reader(&mut reader, &layout, point_count)
        }
        "binary_compressed" => {
            let remaining = file_len
                .checked_sub(data_start)
                .ok_or_else(|| MapError::io("PCD payload size is unreadable"))?;
            load_compressed_points_from_reader(&mut reader, &header, &layout, remaining)
        }
        other => Err(MapError::format(format!(
            "unsupported PCD DATA format: {other}"
        ))),
    }
}

pub fn validate_pcd_file(path: &Path) -> MapResult<()> {
    let file =
        File::open(path).map_err(|_| MapError::io(format!("source PCD not found: {}", path.display())))?;
    let file_len = file
        .metadata()
        .map_err(|_| MapError::io("PCD payload size is unreadable"))?
        .len();
    let mut reader = BufReader::new(file);
    let header = parse_header_from_reader(&mut reader)?;
    let layout = build_layout(&header)?;
    let data_start = reader
        .stream_position()
        .map_err(|_| MapError::io("PCD payload position is unreadable"))?;
    let remaining = file_len
        .checked_sub(data_start)
        .ok_or_else(|| MapError::io("PCD payload size is unreadable"))?;

    match header.data.as_str() {
        "binary" => {
            let point_count = resolve_binary_point_count(&header, &layout, remaining)?;
            if point_count == 0 {
                return Err(MapError::format("PCD has no points"));
            }
            let mut raw_file = reader.into_inner();
            let first = read_binary_point_at(&mut raw_file, data_start, &layout, 0)?;
            let last = if point_count > 1 {
                read_binary_point_at(&mut raw_file, data_start, &layout, point_count - 1)?
            } else {
                first
            };
            if !is_finite_point(first) || !is_finite_point(last) {
                return Err(MapError::format("PCD binary endpoint is non-finite"));
            }
            Ok(())
        }
        "binary_compressed" => {
            if !header.points_declared || header.points <= 0 {
                return Err(MapError::format(
                    "PCD binary_compressed requires POINTS > 0",
                ));
            }
            if remaining < 8 {
                return Err(MapError::format("PCD binary_compressed header is truncated"));
            }
            let mut size_buf = [0u8; 8];
            reader
                .read_exact(&mut size_buf)
                .map_err(|_| MapError::format("PCD binary_compressed header is truncated"))?;
            let comp_size =
                u32::from_le_bytes([size_buf[0], size_buf[1], size_buf[2], size_buf[3]]) as u64;
            let uncomp_size =
                u32::from_le_bytes([size_buf[4], size_buf[5], size_buf[6], size_buf[7]]) as u64;
            let expected_uncomp = (header.points as u64)
                .checked_mul(layout.byte_stride as u64)
                .ok_or_else(|| {
                    MapError::format(
                        "PCD binary_compressed size does not match its fields and point count",
                    )
                })?;
            if comp_size == 0 || uncomp_size != expected_uncomp {
                return Err(MapError::format(
                    "PCD binary_compressed size does not match its fields and point count",
                ));
            }
            if remaining < 8u64.saturating_add(comp_size) {
                return Err(MapError::format(
                    "PCD binary_compressed payload is truncated",
                ));
            }
            Ok(())
        }
        "ascii" => {
            if header.points_declared && header.points <= 0 {
                return Err(MapError::format("PCD declares zero points"));
            }
            if remaining == 0 {
                return Err(MapError::format("PCD ASCII payload is empty"));
            }
            if remaining <= FULL_VALIDATE_ASCII_MAX_BYTES {
                let pts = load_ascii_points(&mut reader, &layout)?;
                if pts.is_empty() {
                    return Err(MapError::format("PCD has no finite XYZ points"));
                }
                return Ok(());
            }
            let mut line = String::new();
            loop {
                line.clear();
                let n = reader
                    .read_line(&mut line)
                    .map_err(|_| MapError::format("PCD ASCII payload is unreadable"))?;
                if n == 0 {
                    break;
                }
                let trimmed = line.trim_end_matches(['\r', '\n']);
                if trimmed.is_empty() {
                    continue;
                }
                if parse_ascii_point_row(trimmed, &layout).is_some() {
                    return Ok(());
                }
                return Err(MapError::format("PCD ASCII payload is unreadable"));
            }
            Err(MapError::format("PCD has no finite XYZ points"))
        }
        other => Err(MapError::format(format!(
            "unsupported PCD DATA format: {other}"
        ))),
    }
}

pub fn read_pcd_declared_point_count(path: &Path) -> MapResult<u64> {
    let file =
        File::open(path).map_err(|_| MapError::io(format!("source PCD not found: {}", path.display())))?;
    let file_len = file
        .metadata()
        .map_err(|_| MapError::io("PCD payload size is unreadable"))?
        .len();
    let mut reader = BufReader::new(file);
    let header = parse_header_from_reader(&mut reader)?;
    let layout = build_layout(&header)?;
    if header.points_declared {
        return Ok(header.points as u64);
    }
    if header.data == "binary" {
        let data_start = reader
            .stream_position()
            .map_err(|_| MapError::io("PCD payload position is unreadable"))?;
        let remaining = file_len
            .checked_sub(data_start)
            .ok_or_else(|| MapError::io("PCD payload size is unreadable"))?;
        return resolve_binary_point_count(&header, &layout, remaining);
    }
    Err(MapError::format("PCD does not declare POINTS"))
}

pub fn load_pcd_sampled_file(path: &Path, max_points: u64) -> MapResult<PcdSampledOutput> {
    let file =
        File::open(path).map_err(|_| MapError::io(format!("source PCD not found: {}", path.display())))?;
    let file_len = file
        .metadata()
        .map_err(|_| MapError::io("PCD payload size is unreadable"))?
        .len();
    let mut reader = BufReader::new(file);
    let header = parse_header_from_reader(&mut reader)?;
    let layout = build_layout(&header)?;
    let data_start = reader
        .stream_position()
        .map_err(|_| MapError::io("PCD payload position is unreadable"))?;

    if header.data == "binary" {
        let remaining = file_len
            .checked_sub(data_start)
            .ok_or_else(|| MapError::io("PCD payload size is unreadable"))?;
        let point_count = resolve_binary_point_count(&header, &layout, remaining)?;
        if point_count == 0 {
            return Ok(PcdSampledOutput {
                total_points: 0,
                stride: 1,
                points: Vec::new(),
            });
        }
        let limit = if max_points == 0 {
            point_count
        } else {
            point_count.min(max_points)
        };
        let sample_stride = if point_count <= limit || limit == 0 {
            1
        } else {
            point_count.div_ceil(limit)
        };
        if sample_stride <= 1 {
            let pts = load_binary_points_from_reader(&mut reader, &layout, point_count)?;
            let total = pts.len() as u64;
            return Ok(PcdSampledOutput {
                total_points: total,
                stride: 1,
                points: pts,
            });
        }

        let byte_stride = layout.byte_stride as u64;
        let step_bytes = sample_stride.saturating_mul(byte_stride);
        let expected_samples = limit.min(point_count.div_ceil(sample_stride)) as usize;
        let mut points = Vec::with_capacity(expected_samples);

        if step_bytes >= SEEK_THRESHOLD_BYTES {
            let mut raw_file = reader.into_inner();
            let mut i = 0u64;
            while i < point_count && (points.len() as u64) < limit {
                let pt = read_binary_point_at(&mut raw_file, data_start, &layout, i)?;
                if is_finite_point(pt) {
                    points.push(pt);
                }
                i += sample_stride;
            }
        } else {
            let chunk_points = (CHUNK_TARGET_BYTES / byte_stride).max(1);
            let mut chunk = vec![0u8; (chunk_points * byte_stride) as usize];
            let mut chunk_start = 0u64;
            let mut next_index = 0u64;
            while chunk_start < point_count && (points.len() as u64) < limit {
                let count = chunk_points.min(point_count - chunk_start);
                let read_bytes = (count * byte_stride) as usize;
                reader
                    .read_exact(&mut chunk[..read_bytes])
                    .map_err(|_| MapError::format("PCD binary payload is unreadable"))?;
                let chunk_end = chunk_start + count;
                while next_index < chunk_end && (points.len() as u64) < limit {
                    let base = ((next_index - chunk_start) * byte_stride) as usize;
                    let pt = LtMapPointXyz {
                        x: read_le_f32(&chunk, base + layout.x_byte),
                        y: read_le_f32(&chunk, base + layout.y_byte),
                        z: read_le_f32(&chunk, base + layout.z_byte),
                    };
                    if is_finite_point(pt) {
                        points.push(pt);
                    }
                    next_index += sample_stride;
                }
                chunk_start = chunk_end;
            }
        }
        return Ok(PcdSampledOutput {
            total_points: point_count,
            stride: sample_stride,
            points,
        });
    }

    let loaded = match header.data.as_str() {
        "ascii" => load_ascii_points(&mut reader, &layout)?,
        "binary_compressed" => {
            let remaining = file_len
                .checked_sub(data_start)
                .ok_or_else(|| MapError::io("PCD payload size is unreadable"))?;
            load_compressed_points_from_reader(&mut reader, &header, &layout, remaining)?
        }
        other => {
            return Err(MapError::format(format!(
                "unsupported PCD DATA format: {other}"
            )))
        }
    };
    let total = loaded.len() as u64;
    let limit = if max_points == 0 {
        total
    } else {
        total.min(max_points)
    };
    let sample_stride = if total <= limit || limit == 0 {
        1
    } else {
        total.div_ceil(limit)
    };
    let points = if sample_stride <= 1 {
        loaded
    } else {
        let mut out = Vec::with_capacity(limit as usize);
        let mut i = 0u64;
        while i < total && (out.len() as u64) < limit {
            out.push(loaded[i as usize]);
            i += sample_stride;
        }
        out
    };
    Ok(PcdSampledOutput {
        total_points: total,
        stride: sample_stride,
        points,
    })
}

pub fn write_binary_xyz_pcd_file(path: &Path, points: &[LtMapPointXyz]) -> MapResult<()> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|_| MapError::io(format!("failed to write PCD: {}", path.display())))?;
        }
    }
    let mut file = File::create(path)
        .map_err(|_| MapError::io(format!("failed to write PCD: {}", path.display())))?;
    let write_error = |_| MapError::io(format!("failed to finish writing PCD: {}", path.display()));
    let chunk_points = CHUNK_TARGET_BYTES as usize / 12;
    let (first, rest) = points.split_at(points.len().min(chunk_points));
    let mut buf = encode_xyz_prefix(points.len(), first);
    file.write_all(&buf).map_err(write_error)?;
    for chunk in rest.chunks(chunk_points) {
        let payload = &mut buf[..chunk.len() * 12];
        pack_binary_xyz(chunk, payload);
        file.write_all(payload).map_err(write_error)?;
    }
    file.flush().map_err(write_error)
}

pub fn filter_pcd_points(
    points: &[LtMapPointXyz],
    options: &LtMapPcdFilterOptions,
) -> Vec<LtMapPointXyz> {
    let mut bounded = Vec::with_capacity(points.len());
    let bounds_enabled = options.bounds.enabled != 0;
    let invert = options.invert_bounds != 0;
    for &pt in points {
        if !is_finite_point(pt) {
            continue;
        }
        if bounds_enabled {
            let inside = options.bounds.contains_point(pt);
            if if invert { inside } else { !inside } {
                continue;
            }
        }
        bounded.push(pt);
    }

    if bounded.is_empty() || !options.voxel_size.is_finite() || options.voxel_size <= 0.0 {
        return bounded;
    }

    let inv = 1.0 / options.voxel_size;
    let mut seen = fast_set_with_capacity::<(i64, i64, i64)>(bounded.len().min(4_194_304));
    let mut out = Vec::with_capacity(bounded.len());
    for pt in bounded {
        let key = (
            fast_floor_i64((pt.x as f64) * inv),
            fast_floor_i64((pt.y as f64) * inv),
            fast_floor_i64((pt.z as f64) * inv),
        );
        if seen.insert(key) {
            out.push(pt);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    // Verify parallel binary PCD reader matches serial parse_pcd_bytes with NaN/OOB filtering.
    #[test]
    fn parallel_binary_pcd_matches_serial() {
        let mut pts = Vec::with_capacity(300_000);
        for i in 0..300_000usize {
            let p = match i % 1009 {
                0 => LtMapPointXyz {
                    x: f32::NAN,
                    y: 0.0,
                    z: 0.0,
                },
                1 => LtMapPointXyz {
                    x: 2500.0,
                    y: 0.0,
                    z: 0.0,
                },
                _ => LtMapPointXyz {
                    x: (i % 200) as f32 * 0.1,
                    y: ((i / 200) % 200) as f32 * 0.1,
                    z: (i % 30) as f32 * 0.05,
                },
            };
            pts.push(p);
        }
        let bytes = encode_binary_xyz_pcd(&pts);
        let path = std::env::temp_dir().join(format!(
            "lt_pcd_par_{}_{}.pcd",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::write(&path, &bytes).unwrap();
        let par = load_pcd_file(&path).unwrap();
        let ser = parse_pcd_bytes(&bytes).unwrap();
        let _ = fs::remove_file(&path);
        assert_eq!(par.len(), ser.len());
        assert_eq!(par, ser);
    }

    // Reject oversized binary_compressed comp_size without OOM and preserve points on NaN voxel_size.
    #[test]
    fn pcd_chaos_corrupt_and_nan() {
        let mut corrupt = b"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary_compressed\n".to_vec();
        corrupt.extend_from_slice(&u32::MAX.to_le_bytes()); // 4 GiB claimed compressed size
        corrupt.extend_from_slice(&12u32.to_le_bytes());
        assert!(parse_pcd_bytes(&corrupt).is_err());

        let pts = vec![
            LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 5.0, y: 0.0, z: 0.0 },
        ];
        let opts = LtMapPcdFilterOptions {
            voxel_size: f64::NAN,
            ..Default::default()
        };
        assert_eq!(filter_pcd_points(&pts, &opts).len(), 2);
    }
}
