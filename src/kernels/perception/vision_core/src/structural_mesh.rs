//! Point-cloud to structural glTF 2.0 (`.glb`) kernel (zero-`unsafe`, O(N) histograms).
//!
//! Exposes two one-hop entry points so callers avoid Python/NumPy buffer roundtrips:
//! - [`build_structural_glb_from_pcd`]: reads `map.pcd` -> computes mesh -> atomically writes `.glb` (GIL released).
//! - [`build_structural_glb`]: accepts in-memory XYZ/(optional RGB) -> computes mesh -> atomically writes `.glb`.

use std::borrow::Cow;
use std::ffi::OsString;
use std::fs;
use std::path::{Path, PathBuf};

#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::{PyBytes, PyList, PyTuple};

#[cfg(feature = "extension-module")]
use crate::py_array::numpy;

const GLB_MAGIC: u32 = 0x4654_6C67; // b"glTF"
const GLB_VERSION: u32 = 2;
const CHUNK_JSON: u32 = 0x4E4F_534A; // b"JSON"
const CHUNK_BIN: u32 = 0x004E_4942; // b"BIN\0"

const COLOR_FLOOR: [f32; 3] = [0.18, 0.22, 0.27];
const COLOR_LOW_TOP: [f32; 3] = [0.58, 0.56, 0.51];
const COLOR_MID_TOP: [f32; 3] = [0.44, 0.59, 0.68];
const COLOR_WALL_TOP: [f32; 3] = [0.72, 0.77, 0.83];
const COLOR_LOW_SIDE: [f32; 3] = [0.48, 0.46, 0.42];
const COLOR_MID_SIDE: [f32; 3] = [0.35, 0.49, 0.58];
const COLOR_WALL_SIDE: [f32; 3] = [0.56, 0.62, 0.69];

/// Configuration scalars for structural mesh generation.
#[derive(Debug, Clone, Copy)]
pub struct StructuralMeshParams {
    pub cell_size_m: f64,
    pub ground_cell_size_m: f64,
    pub min_obstacle_height_m: f64,
    pub max_wall_height_m: f64,
    pub height_quant_m: f64,
    pub overhang_clearance_m: f64,
    pub min_cell_points: i64,
    pub floor_thickness_m: f64,
    pub use_point_rgb: bool,
}

/// Output mesh buffers and summary stats in glTF Y-up coordinates.
#[derive(Debug)]
pub struct StructuralMeshOutput {
    pub pos: Vec<f32>,
    pub nrm: Vec<f32>,
    pub col: Vec<f32>,
    pub idx: Vec<u32>,
    pub input_count: usize,
    pub floor_blocks: usize,
    pub structure_blocks: usize,
    pub floor_z: f64,
    pub filtered_count: usize,
    pub bounds_min: [f64; 3],
    pub bounds_max: [f64; 3],
}

/// Summary returned after writing a `.glb` file.
#[derive(Debug)]
pub struct StructuralGlbSummary {
    pub input_points: usize,
    pub filtered_points: usize,
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub floor_blocks: usize,
    pub structure_blocks: usize,
    pub floor_z_m: f64,
    pub bounds_min: [f64; 3],
    pub bounds_max: [f64; 3],
    pub size_bytes: usize,
}

#[inline(always)]
fn read_xyz_le(c: &[u8; 12]) -> (f32, f32, f32) {
    (
        f32::from_le_bytes([c[0], c[1], c[2], c[3]]),
        f32::from_le_bytes([c[4], c[5], c[6], c[7]]),
        f32::from_le_bytes([c[8], c[9], c[10], c[11]]),
    )
}

#[inline(always)]
fn unpack_packed_rgb(packed: u32) -> [f32; 3] {
    [
        (((packed >> 16) & 0xFF) as f32) / 255.0,
        (((packed >> 8) & 0xFF) as f32) / 255.0,
        ((packed & 0xFF) as f32) / 255.0,
    ]
}

fn read_scalar_as_f32(buf: &[u8], type_code: u8, size: usize) -> Result<f32, String> {
    match (type_code, size) {
        (b'F', 4) => Ok(f32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]])),
        (b'F', 8) => Ok(f64::from_le_bytes([
            buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7],
        ]) as f32),
        (b'I', 1) => Ok((buf[0] as i8) as f32),
        (b'I', 2) => Ok(i16::from_le_bytes([buf[0], buf[1]]) as f32),
        (b'I', 4) => Ok(i32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]) as f32),
        (b'I', 8) => Ok(i64::from_le_bytes([
            buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7],
        ]) as f32),
        (b'U', 1) => Ok(buf[0] as f32),
        (b'U', 2) => Ok(u16::from_le_bytes([buf[0], buf[1]]) as f32),
        (b'U', 4) => Ok(u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]) as f32),
        (b'U', 8) => Ok(u64::from_le_bytes([
            buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7],
        ]) as f32),
        _ => Err(format!(
            "Unsupported PCD field type {:?} size {size}",
            type_code as char
        )),
    }
}

fn lzf_decompress(data: &[u8], expected_size: usize) -> Result<Vec<u8>, String> {
    let mut out = Vec::with_capacity(expected_size);
    let mut i = 0usize;
    let n = data.len();
    while i < n {
        let ctrl = data[i] as usize;
        i += 1;
        if ctrl < 32 {
            let len = ctrl + 1;
            if i + len > n {
                return Err("Truncated LZF literal run".to_string());
            }
            out.extend_from_slice(&data[i..i + len]);
            i += len;
        } else {
            let mut len = ctrl >> 5;
            let mut ref_offset = ((ctrl & 0x1F) << 8) + 1;
            if len == 7 {
                if i >= n {
                    return Err("Truncated LZF extended length".to_string());
                }
                len += data[i] as usize;
                i += 1;
            }
            if i >= n {
                return Err("Truncated LZF back-reference".to_string());
            }
            ref_offset += data[i] as usize;
            i += 1;
            len += 2;
            if ref_offset > out.len() {
                return Err("Invalid LZF back-reference".to_string());
            }
            let mut ref_pos = out.len() - ref_offset;
            for _ in 0..len {
                let b = out[ref_pos];
                out.push(b);
                ref_pos += 1;
            }
        }
    }
    if expected_size > 0 && out.len() != expected_size {
        return Err(format!(
            "LZF size mismatch: expected {expected_size}, got {}",
            out.len()
        ));
    }
    Ok(out)
}

/// Parse raw PCD file bytes (ascii, binary, binary_compressed) into little-endian f32 XYZ/(RGB).
///
/// For LingTu's default binary `FIELDS x y z` (`F 4 4 4`), borrows the payload zero-copy.
fn parse_pcd_bytes<'a>(
    raw: &'a [u8],
    want_rgb: bool,
) -> Result<(Cow<'a, [u8]>, Option<Vec<u8>>), String> {
    let mut header_end: Option<usize> = None;
    let mut pos = 0usize;
    let mut fields: Vec<String> = Vec::new();
    let mut sizes: Vec<usize> = Vec::new();
    let mut types: Vec<u8> = Vec::new();
    let mut counts: Vec<usize> = Vec::new();
    let mut points: usize = 0;
    let mut data_mode = String::new();

    while pos < raw.len() {
        let nl = match raw[pos..].iter().position(|&b| b == b'\n') {
            Some(rel) => pos + rel,
            None => break,
        };
        let line = String::from_utf8_lossy(&raw[pos..nl]).trim().to_string();
        pos = nl + 1;
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let mut parts = line.split_whitespace();
        let Some(key) = parts.next() else { continue };
        match key.to_ascii_uppercase().as_str() {
            "FIELDS" => fields = parts.map(|s| s.to_ascii_lowercase()).collect(),
            "SIZE" => {
                sizes = parts
                    .map(|s| s.parse::<usize>().map_err(|_| "Invalid PCD SIZE".to_string()))
                    .collect::<Result<_, _>>()?;
            }
            "TYPE" => {
                types = parts
                    .map(|s| {
                        s.as_bytes()
                            .first()
                            .map(|b| b.to_ascii_uppercase())
                            .ok_or_else(|| "Invalid PCD TYPE".to_string())
                    })
                    .collect::<Result<_, _>>()?;
            }
            "COUNT" => {
                counts = parts
                    .map(|s| s.parse::<usize>().map_err(|_| "Invalid PCD COUNT".to_string()))
                    .collect::<Result<_, _>>()?;
            }
            "POINTS" => {
                if let Some(p) = parts.next() {
                    points = p.parse::<usize>().unwrap_or(0);
                }
            }
            "DATA" => {
                data_mode = parts.next().unwrap_or("").to_ascii_lowercase();
                header_end = Some(pos);
                break;
            }
            _ => {}
        }
    }

    let Some(hdr_end) = header_end else {
        return Err("Invalid PCD header (missing DATA)".to_string());
    };
    if counts.is_empty() {
        counts = vec![1; fields.len()];
    }
    if fields.is_empty()
        || sizes.len() != fields.len()
        || types.len() != fields.len()
        || counts.len() != fields.len()
    {
        return Err("Malformed PCD field metadata".to_string());
    }

    let ix = fields
        .iter()
        .position(|f| f == "x")
        .ok_or_else(|| "PCD missing required field 'x'".to_string())?;
    let iy = fields
        .iter()
        .position(|f| f == "y")
        .ok_or_else(|| "PCD missing required field 'y'".to_string())?;
    let iz = fields
        .iter()
        .position(|f| f == "z")
        .ok_or_else(|| "PCD missing required field 'z'".to_string())?;
    let irgb = if want_rgb {
        fields
            .iter()
            .position(|f| f == "rgb")
            .or_else(|| fields.iter().position(|f| f == "rgba"))
    } else {
        None
    };

    if points == 0 {
        return Ok((Cow::Owned(Vec::new()), None));
    }

    let payload = &raw[hdr_end..];

    if data_mode == "binary" {
        if fields.len() == 3
            && fields[0] == "x"
            && fields[1] == "y"
            && fields[2] == "z"
            && types == [b'F', b'F', b'F']
            && sizes == [4, 4, 4]
            && counts == [1, 1, 1]
        {
            let n_avail = points.min(payload.len() / 12);
            return Ok((Cow::Borrowed(&payload[..n_avail * 12]), None));
        }

        let mut offsets = Vec::with_capacity(fields.len());
        let mut stride = 0usize;
        for i in 0..fields.len() {
            offsets.push(stride);
            stride = stride
                .checked_add(sizes[i].saturating_mul(counts[i]))
                .ok_or_else(|| "PCD stride overflow".to_string())?;
        }
        if stride == 0 {
            return Err("Invalid zero-byte PCD record stride".to_string());
        }
        let n_avail = points.min(payload.len() / stride);
        let mut xyz = Vec::with_capacity(n_avail * 12);
        let has_rgb = irgb.is_some_and(|idx| sizes[idx] == 4);
        let mut rgb = if has_rgb {
            Some(Vec::with_capacity(n_avail * 12))
        } else {
            None
        };
        let ox = offsets[ix];
        let oy = offsets[iy];
        let oz = offsets[iz];
        let orgb = irgb.map(|i| offsets[i]).unwrap_or(0);

        for rec in payload[..n_avail * stride].chunks_exact(stride) {
            let x = read_scalar_as_f32(&rec[ox..ox + sizes[ix]], types[ix], sizes[ix])?;
            let y = read_scalar_as_f32(&rec[oy..oy + sizes[iy]], types[iy], sizes[iy])?;
            let z = read_scalar_as_f32(&rec[oz..oz + sizes[iz]], types[iz], sizes[iz])?;
            xyz.extend_from_slice(&x.to_le_bytes());
            xyz.extend_from_slice(&y.to_le_bytes());
            xyz.extend_from_slice(&z.to_le_bytes());
            if let Some(rgb_out) = rgb.as_mut() {
                let packed = u32::from_le_bytes([
                    rec[orgb],
                    rec[orgb + 1],
                    rec[orgb + 2],
                    rec[orgb + 3],
                ]);
                for c in unpack_packed_rgb(packed) {
                    rgb_out.extend_from_slice(&c.to_le_bytes());
                }
            }
        }
        return Ok((Cow::Owned(xyz), rgb));
    }

    if data_mode == "binary_compressed" {
        if payload.len() < 8 {
            return Err("Truncated binary_compressed PCD".to_string());
        }
        let comp_size = u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]) as usize;
        let uncomp_size = u32::from_le_bytes([payload[4], payload[5], payload[6], payload[7]]) as usize;
        if 8 + comp_size > payload.len() {
            return Err("Truncated binary_compressed PCD payload".to_string());
        }
        let uncomp = lzf_decompress(&payload[8..8 + comp_size], uncomp_size)?;
        let mut col_offsets = Vec::with_capacity(fields.len());
        let mut off = 0usize;
        for i in 0..fields.len() {
            col_offsets.push(off);
            off = off
                .checked_add(points.saturating_mul(counts[i]).saturating_mul(sizes[i]))
                .ok_or_else(|| "PCD column size overflow".to_string())?;
        }
        if off > uncomp.len() {
            return Err("Decompressed PCD shorter than declared fields".to_string());
        }
        let mut xyz = Vec::with_capacity(points * 12);
        let has_rgb = irgb.is_some_and(|idx| sizes[idx] == 4);
        let mut rgb = if has_rgb {
            Some(Vec::with_capacity(points * 12))
        } else {
            None
        };
        let sx = sizes[ix] * counts[ix];
        let sy = sizes[iy] * counts[iy];
        let sz = sizes[iz] * counts[iz];
        let srgb = irgb.map(|i| sizes[i] * counts[i]).unwrap_or(0);
        for p_idx in 0..points {
            let bx = col_offsets[ix] + p_idx * sx;
            let by = col_offsets[iy] + p_idx * sy;
            let bz = col_offsets[iz] + p_idx * sz;
            let x = read_scalar_as_f32(&uncomp[bx..bx + sizes[ix]], types[ix], sizes[ix])?;
            let y = read_scalar_as_f32(&uncomp[by..by + sizes[iy]], types[iy], sizes[iy])?;
            let z = read_scalar_as_f32(&uncomp[bz..bz + sizes[iz]], types[iz], sizes[iz])?;
            xyz.extend_from_slice(&x.to_le_bytes());
            xyz.extend_from_slice(&y.to_le_bytes());
            xyz.extend_from_slice(&z.to_le_bytes());
            if let (Some(idx_r), Some(rgb_out)) = (irgb, rgb.as_mut()) {
                let br = col_offsets[idx_r] + p_idx * srgb;
                let packed = u32::from_le_bytes([
                    uncomp[br],
                    uncomp[br + 1],
                    uncomp[br + 2],
                    uncomp[br + 3],
                ]);
                for c in unpack_packed_rgb(packed) {
                    rgb_out.extend_from_slice(&c.to_le_bytes());
                }
            }
        }
        return Ok((Cow::Owned(xyz), rgb));
    }

    if data_mode == "ascii" {
        let mut col_starts = Vec::with_capacity(fields.len());
        let mut total_cols = 0usize;
        for &c in &counts {
            col_starts.push(total_cols);
            total_cols += c;
        }
        let cx = col_starts[ix];
        let cy = col_starts[iy];
        let cz = col_starts[iz];
        let crgb = irgb.map(|i| col_starts[i]);
        let rgb_is_float = irgb.is_some_and(|i| types[i] == b'F');

        let text = String::from_utf8_lossy(payload);
        let mut xyz = Vec::with_capacity(points * 12);
        let mut rgb = crgb.map(|_| Vec::with_capacity(points * 12));
        for line in text.lines() {
            let toks: Vec<&str> = line.split_whitespace().collect();
            if toks.len() < total_cols {
                continue;
            }
            let (Ok(x), Ok(y), Ok(z)) = (
                toks[cx].parse::<f32>(),
                toks[cy].parse::<f32>(),
                toks[cz].parse::<f32>(),
            ) else {
                continue;
            };
            let packed_rgb = if let Some(col_r) = crgb {
                if rgb_is_float {
                    let Ok(fv) = toks[col_r].parse::<f32>() else { continue };
                    Some(fv.to_bits())
                } else {
                    let Ok(fv) = toks[col_r].parse::<f64>() else { continue };
                    Some(fv as u32)
                }
            } else {
                None
            };
            xyz.extend_from_slice(&x.to_le_bytes());
            xyz.extend_from_slice(&y.to_le_bytes());
            xyz.extend_from_slice(&z.to_le_bytes());
            if let (Some(p), Some(rgb_out)) = (packed_rgb, rgb.as_mut()) {
                for c in unpack_packed_rgb(p) {
                    rgb_out.extend_from_slice(&c.to_le_bytes());
                }
            }
        }
        return Ok((Cow::Owned(xyz), rgb));
    }

    Err(format!("Unsupported PCD DATA mode {data_mode:?}"))
}

fn write_glb_file(
    output_path: &Path,
    pos: &[f32],
    nrm: &[f32],
    col: &[f32],
    idx: &[u32],
) -> Result<usize, String> {
    let n_verts = pos.len() / 3;
    if n_verts == 0 || idx.is_empty() {
        return Err("Cannot write empty GLB mesh".to_string());
    }

    let mut pos_min = [f32::INFINITY; 3];
    let mut pos_max = [f32::NEG_INFINITY; 3];
    for v in pos.chunks_exact(3) {
        for k in 0..3 {
            if v[k] < pos_min[k] {
                pos_min[k] = v[k];
            }
            if v[k] > pos_max[k] {
                pos_max[k] = v[k];
            }
        }
    }

    let pos_len = pos.len() * 4;
    let nrm_len = nrm.len() * 4;
    let col_len = col.len() * 4;
    let idx_len = idx.len() * 4;
    let raw_bin_len = pos_len + nrm_len + col_len + idx_len;
    let bin_pad = (4 - (raw_bin_len & 3)) & 3;
    let bin_len = raw_bin_len + bin_pad;

    let json_str = format!(
        concat!(
            "{{\"asset\":{{\"version\":\"2.0\",\"generator\":\"lingtu-structural-mesh\"}},",
            "\"scene\":0,\"scenes\":[{{\"nodes\":[0]}}],",
            "\"nodes\":[{{\"name\":\"LingTuScene\",\"mesh\":0}}],",
            "\"materials\":[{{\"name\":\"ArchitecturalMatte\",\"doubleSided\":false,",
            "\"pbrMetallicRoughness\":{{\"baseColorFactor\":[1.0,1.0,1.0,1.0],",
            "\"metallicFactor\":0.0,\"roughnessFactor\":0.88}}}}],",
            "\"meshes\":[{{\"name\":\"StructuralScene\",\"primitives\":[",
            "{{\"attributes\":{{\"POSITION\":0,\"NORMAL\":1,\"COLOR_0\":2}},",
            "\"indices\":3,\"material\":0,\"mode\":4}}]}}],",
            "\"buffers\":[{{\"byteLength\":{bin_len}}}],",
            "\"bufferViews\":[",
            "{{\"buffer\":0,\"byteOffset\":0,\"byteLength\":{pos_len},\"target\":34962}},",
            "{{\"buffer\":0,\"byteOffset\":{nrm_off},\"byteLength\":{nrm_len},\"target\":34962}},",
            "{{\"buffer\":0,\"byteOffset\":{col_off},\"byteLength\":{col_len},\"target\":34962}},",
            "{{\"buffer\":0,\"byteOffset\":{idx_off},\"byteLength\":{idx_len},\"target\":34963}}],",
            "\"accessors\":[",
            "{{\"bufferView\":0,\"componentType\":5126,\"count\":{n_verts},\"type\":\"VEC3\",",
            "\"min\":[{min0},{min1},{min2}],\"max\":[{max0},{max1},{max2}]}},",
            "{{\"bufferView\":1,\"componentType\":5126,\"count\":{n_verts},\"type\":\"VEC3\"}},",
            "{{\"bufferView\":2,\"componentType\":5126,\"count\":{n_verts},\"type\":\"VEC3\"}},",
            "{{\"bufferView\":3,\"componentType\":5125,\"count\":{n_idx},\"type\":\"SCALAR\"}}]}}"
        ),
        bin_len = bin_len,
        pos_len = pos_len,
        nrm_off = pos_len,
        nrm_len = nrm_len,
        col_off = pos_len + nrm_len,
        col_len = col_len,
        idx_off = pos_len + nrm_len + col_len,
        idx_len = idx_len,
        n_verts = n_verts,
        min0 = pos_min[0] as f64,
        min1 = pos_min[1] as f64,
        min2 = pos_min[2] as f64,
        max0 = pos_max[0] as f64,
        max1 = pos_max[1] as f64,
        max2 = pos_max[2] as f64,
        n_idx = idx.len(),
    );

    let json_bytes = json_str.as_bytes();
    let json_pad = (4 - (json_bytes.len() & 3)) & 3;
    let json_len = json_bytes.len() + json_pad;
    let total_len = 12 + 8 + json_len + 8 + bin_len;

    let mut glb = Vec::with_capacity(total_len);
    glb.extend_from_slice(&GLB_MAGIC.to_le_bytes());
    glb.extend_from_slice(&GLB_VERSION.to_le_bytes());
    glb.extend_from_slice(&(total_len as u32).to_le_bytes());
    glb.extend_from_slice(&(json_len as u32).to_le_bytes());
    glb.extend_from_slice(&CHUNK_JSON.to_le_bytes());
    glb.extend_from_slice(json_bytes);
    glb.resize(glb.len() + json_pad, b' ');
    glb.extend_from_slice(&(bin_len as u32).to_le_bytes());
    glb.extend_from_slice(&CHUNK_BIN.to_le_bytes());
    for &v in pos {
        glb.extend_from_slice(&v.to_le_bytes());
    }
    for &v in nrm {
        glb.extend_from_slice(&v.to_le_bytes());
    }
    for &v in col {
        glb.extend_from_slice(&v.clamp(0.0, 1.0).to_le_bytes());
    }
    for &v in idx {
        glb.extend_from_slice(&v.to_le_bytes());
    }
    glb.resize(glb.len() + bin_pad, 0u8);

    if let Some(parent) = output_path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| format!("Failed creating output dir: {e}"))?;
        }
    }
    let mut tmp_os = OsString::from(output_path.as_os_str());
    tmp_os.push(".tmp");
    let tmp_path = PathBuf::from(tmp_os);
    fs::write(&tmp_path, &glb).map_err(|e| format!("Failed writing GLB temp file: {e}"))?;
    fs::rename(&tmp_path, output_path).map_err(|e| format!("Failed replacing GLB file: {e}"))?;
    Ok(total_len)
}

fn percentile_sorted_f32(sorted: &[f32], q_pct: f64) -> f64 {
    let n = sorted.len();
    if n == 0 {
        return f64::NAN;
    }
    if n == 1 {
        return sorted[0] as f64;
    }
    let idx = (q_pct / 100.0) * ((n - 1) as f64);
    let lo = idx.floor() as usize;
    let hi = idx.ceil() as usize;
    let frac = idx - (lo as f64);
    let a = sorted[lo] as f64;
    let b = sorted[hi] as f64;
    a + (b - a) * frac
}

fn estimate_floor_z(z_in: &[f32]) -> f64 {
    let mut z: Vec<f32> = if z_in.len() > 200_000 {
        let step = (z_in.len() / 200_000).max(1);
        z_in.iter().step_by(step).copied().collect()
    } else {
        z_in.to_vec()
    };
    z.sort_unstable_by(f32::total_cmp);
    let z_lo = percentile_sorted_f32(&z, 1.0);
    let z_mid = percentile_sorted_f32(&z, 50.0);
    let hi_lim = z_mid.max(z_lo + 0.4);
    let lo_lim = z_lo - 0.1;

    let start = z.partition_point(|&v| (v as f64) < lo_lim);
    let end = z.partition_point(|&v| (v as f64) <= hi_lim);
    let lower = &z[start..end];
    if lower.len() < 16 {
        return (percentile_sorted_f32(&z, 5.0) as f32) as f64;
    }

    let first_edge = lower[0] as f64;
    let last_edge = lower[lower.len() - 1] as f64;
    let n_bins = (((last_edge - first_edge) / 0.05).ceil() as isize).clamp(4, 200) as usize;
    let (e0, e1) = if first_edge == last_edge {
        (first_edge - 0.5, last_edge + 0.5)
    } else {
        (first_edge, last_edge)
    };
    let span = e1 - e0;
    let mut edges: Vec<f32> = Vec::with_capacity(n_bins + 1);
    let e0_f32 = e0 as f32;
    let e1_f32 = e1 as f32;
    let step_f32 = (e1_f32 - e0_f32) / (n_bins as f32);
    for k in 0..n_bins {
        edges.push(e0_f32 + (k as f32) * step_f32);
    }
    edges.push(e1_f32);

    let mut hist = vec![0usize; n_bins];
    let inv = (n_bins as f64) / span;
    for &v in lower {
        if v < edges[0] || v > edges[n_bins] {
            continue;
        }
        let mut b = (((v as f64) - e0) * inv).floor() as isize;
        if b < 0 {
            b = 0;
        } else if (b as usize) >= n_bins {
            b = (n_bins - 1) as isize;
        }
        let mut bu = b as usize;
        while bu + 1 < n_bins && v >= edges[bu + 1] {
            bu += 1;
        }
        while bu > 0 && v < edges[bu] {
            bu -= 1;
        }
        hist[bu] += 1;
    }
    let mut peak = 0usize;
    let mut peak_cnt = hist[0];
    for (i, &c) in hist.iter().enumerate().skip(1) {
        if c > peak_cnt {
            peak_cnt = c;
            peak = i;
        }
    }
    (0.5f32 * (edges[peak] + edges[peak + 1])) as f64
}

fn close_floor_holes(mask: &[bool], nx: usize, ny: usize) -> Vec<bool> {
    if nx < 3 || ny < 3 {
        return mask.to_vec();
    }
    let mut out = mask.to_vec();
    for x in 0..nx {
        for y in 0..ny {
            let idx = x * ny + y;
            if mask[idx] {
                continue;
            }
            let mut c = 0u8;
            if x > 0 && mask[(x - 1) * ny + y] {
                c += 1;
            }
            if x + 1 < nx && mask[(x + 1) * ny + y] {
                c += 1;
            }
            if y > 0 && mask[x * ny + (y - 1)] {
                c += 1;
            }
            if y + 1 < ny && mask[x * ny + (y + 1)] {
                c += 1;
            }
            if c >= 3 {
                out[idx] = true;
            }
        }
    }
    out
}

fn remove_isolated_cells(mask: &[bool], nx: usize, ny: usize) -> Vec<bool> {
    if nx < 3 || ny < 3 {
        return mask.to_vec();
    }
    let mut out = vec![false; nx * ny];
    for x in 0..nx {
        let x0 = x.saturating_sub(1);
        let x1 = (x + 1).min(nx - 1);
        for y in 0..ny {
            let idx = x * ny + y;
            if !mask[idx] {
                continue;
            }
            let y0 = y.saturating_sub(1);
            let y1 = (y + 1).min(ny - 1);
            let mut has_nb = false;
            'nb: for kx in x0..=x1 {
                for ky in y0..=y1 {
                    if (kx != x || ky != y) && mask[kx * ny + ky] {
                        has_nb = true;
                        break 'nb;
                    }
                }
            }
            out[idx] = has_nb;
        }
    }
    out
}

fn smooth_wall_bins(occ: &[bool], bins: &[i32], nx: usize, ny: usize) -> Vec<i32> {
    if nx < 3 || ny < 3 {
        return bins.to_vec();
    }
    let mut out = bins.to_vec();
    for x in 0..nx {
        for y in 0..ny {
            let idx = x * ny + y;
            if !occ[idx] {
                continue;
            }
            let mut cnt = 1i32;
            let mut total = bins[idx];
            if x > 0 && occ[(x - 1) * ny + y] {
                cnt += 1;
                total += bins[(x - 1) * ny + y];
            }
            if x + 1 < nx && occ[(x + 1) * ny + y] {
                cnt += 1;
                total += bins[(x + 1) * ny + y];
            }
            if y > 0 && occ[x * ny + (y - 1)] {
                cnt += 1;
                total += bins[x * ny + (y - 1)];
            }
            if y + 1 < ny && occ[x * ny + (y + 1)] {
                cnt += 1;
                total += bins[x * ny + (y + 1)];
            }
            out[idx] = ((total as f64) / (cnt as f64)).round_ties_even() as i32;
        }
    }
    out
}

fn greedy_merge_2d(grid: &[i32], nx: usize, ny: usize) -> Vec<[i32; 5]> {
    let mut visited = vec![false; nx * ny];
    let mut rects = Vec::new();
    for ix in 0..nx {
        let row_off = ix * ny;
        for iy in 0..ny {
            let idx = row_off + iy;
            let code = grid[idx];
            if code == 0 || visited[idx] {
                continue;
            }
            let mut y1 = iy + 1;
            while y1 < ny && grid[row_off + y1] == code && !visited[row_off + y1] {
                y1 += 1;
            }
            let mut x1 = ix + 1;
            while x1 < nx {
                let next_off = x1 * ny;
                let mut ok = true;
                for ky in iy..y1 {
                    if grid[next_off + ky] != code || visited[next_off + ky] {
                        ok = false;
                        break;
                    }
                }
                if !ok {
                    break;
                }
                x1 += 1;
            }
            for kx in ix..x1 {
                let off = kx * ny;
                for ky in iy..y1 {
                    visited[off + ky] = true;
                }
            }
            rects.push([ix as i32, iy as i32, x1 as i32, y1 as i32, code]);
        }
    }
    rects
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn emit_box(
    b: [f32; 6],
    top: [f32; 3],
    side: [f32; 3],
    include_bottom: bool,
    pos: &mut Vec<f32>,
    nrm: &mut Vec<f32>,
    col: &mut Vec<f32>,
    idx: &mut Vec<u32>,
    v_offset: &mut u32,
) {
    let gx0 = b[0];
    let gx1 = b[1];
    let gy0 = b[4];
    let gy1 = b[5];
    let gz0 = -b[3];
    let gz1 = -b[2];
    let side_shaded = [side[0] * 0.92f32, side[1] * 0.92f32, side[2] * 0.94f32];

    let mut push_face = |vx: [f32; 4], vy: [f32; 4], vz: [f32; 4], n: [f32; 3], c: [f32; 3]| {
        let base = *v_offset;
        for vi in 0..4 {
            pos.push(vx[vi]);
            pos.push(vy[vi]);
            pos.push(vz[vi]);
            nrm.push(n[0]);
            nrm.push(n[1]);
            nrm.push(n[2]);
            col.push(c[0]);
            col.push(c[1]);
            col.push(c[2]);
        }
        idx.push(base);
        idx.push(base + 1);
        idx.push(base + 2);
        idx.push(base);
        idx.push(base + 2);
        idx.push(base + 3);
        *v_offset += 4;
    };

    push_face([gx0, gx1, gx1, gx0], [gy1, gy1, gy1, gy1], [gz1, gz1, gz0, gz0], [0.0, 1.0, 0.0], top);
    push_face([gx0, gx1, gx1, gx0], [gy0, gy0, gy1, gy1], [gz1, gz1, gz1, gz1], [0.0, 0.0, 1.0], side);
    push_face([gx1, gx0, gx0, gx1], [gy0, gy0, gy1, gy1], [gz0, gz0, gz0, gz0], [0.0, 0.0, -1.0], side);
    push_face([gx1, gx1, gx1, gx1], [gy0, gy0, gy1, gy1], [gz1, gz0, gz0, gz1], [1.0, 0.0, 0.0], side_shaded);
    push_face([gx0, gx0, gx0, gx0], [gy0, gy0, gy1, gy1], [gz0, gz1, gz1, gz0], [-1.0, 0.0, 0.0], side_shaded);
    if include_bottom {
        let bot = [side[0] * 0.72f32, side[1] * 0.72f32, side[2] * 0.72f32];
        push_face([gx0, gx1, gx1, gx0], [gy0, gy0, gy0, gy0], [gz0, gz0, gz1, gz1], [0.0, -1.0, 0.0], bot);
    }
}

/// Core structural mesh builder operating on little-endian `f32` XYZ/RGB bytes.
pub fn compute_structural_mesh_core(
    pts_bytes: &[u8],
    rgb_bytes: Option<&[u8]>,
    p: &StructuralMeshParams,
) -> Result<StructuralMeshOutput, &'static str> {
    if !p.cell_size_m.is_finite()
        || p.cell_size_m <= 0.0
        || !p.ground_cell_size_m.is_finite()
        || p.ground_cell_size_m <= 0.0
        || !p.min_obstacle_height_m.is_finite()
        || !p.max_wall_height_m.is_finite()
        || p.max_wall_height_m <= 0.0
        || !p.height_quant_m.is_finite()
        || !p.overhang_clearance_m.is_finite()
        || !p.floor_thickness_m.is_finite()
    {
        return Err("Invalid non-finite or non-positive structural mesh parameters");
    }

    let input_count = pts_bytes.len() / 12;
    if input_count < 8 {
        return Err("Not enough valid 3D points to build structural mesh");
    }
    let pts_exact = &pts_bytes[..input_count * 12];
    let rgb_opt = if p.use_point_rgb {
        rgb_bytes.filter(|rb| rb.len() == input_count * 12)
    } else {
        None
    };

    // Estimate dominant floor Z on a finite stride sample first.
    let stride = (input_count / 200_000).max(1);
    let mut z_probe = Vec::with_capacity((input_count / stride) + 1);
    let mut i = 0usize;
    while i < input_count {
        let off = i * 12 + 8;
        let z = f32::from_le_bytes([
            pts_exact[off],
            pts_exact[off + 1],
            pts_exact[off + 2],
            pts_exact[off + 3],
        ]);
        if z.is_finite() {
            z_probe.push(z);
        }
        i += stride;
    }
    if z_probe.len() < 8 {
        z_probe.clear();
        for chunk in pts_exact.chunks_exact(12) {
            let Ok(c) = <&[u8; 12]>::try_from(chunk) else { continue };
            let z = f32::from_le_bytes([c[8], c[9], c[10], c[11]]);
            if z.is_finite() {
                z_probe.push(z);
            }
        }
    }
    if z_probe.len() < 8 {
        return Err("Not enough valid 3D points to build structural mesh");
    }
    let floor_z = estimate_floor_z(&z_probe);

    let z_lo_lim = (floor_z - 0.6) as f32;
    let z_hi_lim = (floor_z + p.max_wall_height_m + 0.25) as f32;

    // Pass 1: streaming filter + bounds.
    let mut filtered_count: usize = 0;
    let mut min_x = f32::INFINITY;
    let mut min_y = f32::INFINITY;
    let mut min_z = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    let mut max_z = f32::NEG_INFINITY;

    for chunk in pts_exact.chunks_exact(12) {
        let Ok(c) = <&[u8; 12]>::try_from(chunk) else { continue };
        let (x, y, z) = read_xyz_le(c);
        if z >= z_lo_lim && z <= z_hi_lim && x.is_finite() && y.is_finite() {
            filtered_count += 1;
            if x < min_x { min_x = x; }
            if y < min_y { min_y = y; }
            if z < min_z { min_z = z; }
            if x > max_x { max_x = x; }
            if y > max_y { max_y = y; }
            if z > max_z { max_z = z; }
        }
    }
    if filtered_count < 8 {
        return Err("No points remain within vertical structural bounds");
    }

    let span_x = (max_x - min_x).max(p.cell_size_m as f32) as f64;
    let span_y = (max_y - min_y).max(p.cell_size_m as f32) as f64;
    let span_max = span_x.max(span_y);

    let mut cell = p.cell_size_m;
    let max_cells_axis = 360.0f64;
    if span_max / cell > max_cells_axis {
        cell = span_max / max_cells_axis;
    }
    let cell_f32 = cell as f32;
    let floor_z_f32 = floor_z as f32;

    // 1. Coarse local ground elevation grid (O(N) fused 1-pass histogram when <= 8 MB).
    let g_cell = p.ground_cell_size_m.max(cell * 2.5);
    let g_cell_f32 = g_cell as f32;
    let gx_n = ((span_x / g_cell).ceil() as usize).max(1);
    let gy_n = ((span_y / g_cell).ceil() as usize).max(1);
    let g_total = gx_n * gy_n;
    let inv_g = (1.0 / g_cell) as f32;
    let low_lim = (floor_z + 0.45) as f32;

    let f_vmin = floor_z - 0.60;
    let f_vmax = floor_z + 0.45;
    let f_bin_step = 0.03f64;
    let f_span = f_bin_step.max(f_vmax - f_vmin);
    let f_nbins = (((f_span / f_bin_step).ceil() as isize) + 1).clamp(4, 128) as usize;
    let f_inv_step_f32 = (((f_nbins - 1) as f64) / f_span) as f32;
    let f_step_f32 = (f_span / ((f_nbins - 1) as f64)) as f32;
    let f_vmin_f32 = f_vmin as f32;

    let mut all_occ = vec![false; g_total];
    let mut low_counts = vec![0u32; g_total];
    let mut floor_grid_z = vec![floor_z_f32; g_total];
    let mut floor_occ = vec![false; g_total];

    let dense_floor = g_total.saturating_mul(f_nbins) <= 2_000_000;
    if dense_floor {
        // Single-pass floor occupancy + low-point histogram (eliminates Pass 2b).
        let mut hist = vec![0u32; g_total * f_nbins];
        for chunk in pts_exact.chunks_exact(12) {
            let Ok(c) = <&[u8; 12]>::try_from(chunk) else { continue };
            let (x, y, z) = read_xyz_le(c);
            if z >= z_lo_lim && z <= z_hi_lim && x.is_finite() && y.is_finite() {
                let gix = (((x - min_x) * inv_g) as i32).clamp(0, gx_n as i32 - 1) as usize;
                let giy = (((y - min_y) * inv_g) as i32).clamp(0, gy_n as i32 - 1) as usize;
                let gf = gix * gy_n + giy;
                all_occ[gf] = true;
                if z <= low_lim {
                    low_counts[gf] += 1;
                    let b = (((z - f_vmin_f32) * f_inv_step_f32).round_ties_even() as isize)
                        .clamp(0, (f_nbins - 1) as isize) as usize;
                    hist[gf * f_nbins + b] += 1;
                }
            }
        }
        for cell_id in 0..g_total {
            let cnt = low_counts[cell_id] as i64;
            if cnt < 2 {
                continue;
            }
            let target = 1 + (0.20f64 * ((cnt - 1) as f64)).round_ties_even() as i64;
            let row = &hist[cell_id * f_nbins..(cell_id + 1) * f_nbins];
            let mut acc = 0i64;
            let mut b_idx = 0usize;
            for (bi, &c) in row.iter().enumerate() {
                acc += c as i64;
                if acc >= target {
                    b_idx = bi;
                    break;
                }
            }
            let z_loc = f_vmin_f32 + (b_idx as f32) * f_step_f32;
            if (z_loc - floor_z_f32).abs() <= 0.45f32 {
                floor_grid_z[cell_id] = z_loc;
                floor_occ[cell_id] = true;
            }
        }
    } else {
        for chunk in pts_exact.chunks_exact(12) {
            let Ok(c) = <&[u8; 12]>::try_from(chunk) else { continue };
            let (x, y, z) = read_xyz_le(c);
            if z >= z_lo_lim && z <= z_hi_lim && x.is_finite() && y.is_finite() {
                let gix = (((x - min_x) * inv_g) as i32).clamp(0, gx_n as i32 - 1) as usize;
                let giy = (((y - min_y) * inv_g) as i32).clamp(0, gy_n as i32 - 1) as usize;
                let gf = gix * gy_n + giy;
                all_occ[gf] = true;
                if z <= low_lim {
                    low_counts[gf] += 1;
                }
            }
        }
        let mut g_active: Vec<usize> = Vec::new();
        let mut g_remap = vec![-1i32; g_total];
        for (idx_c, &cnt) in low_counts.iter().enumerate() {
            if cnt >= 2 {
                g_remap[idx_c] = g_active.len() as i32;
                g_active.push(idx_c);
            }
        }
        if !g_active.is_empty() {
            let mut hist = vec![0u32; g_active.len() * f_nbins];
            for chunk in pts_exact.chunks_exact(12) {
                let Ok(c) = <&[u8; 12]>::try_from(chunk) else { continue };
                let (x, y, z) = read_xyz_le(c);
                if z >= z_lo_lim && z <= low_lim && z <= z_hi_lim && x.is_finite() && y.is_finite() {
                    let gix = (((x - min_x) * inv_g) as i32).clamp(0, gx_n as i32 - 1) as usize;
                    let giy = (((y - min_y) * inv_g) as i32).clamp(0, gy_n as i32 - 1) as usize;
                    let d = g_remap[gix * gy_n + giy];
                    if d >= 0 {
                        let b = (((z - f_vmin_f32) * f_inv_step_f32).round_ties_even() as isize)
                            .clamp(0, (f_nbins - 1) as isize) as usize;
                        hist[(d as usize) * f_nbins + b] += 1;
                    }
                }
            }
            for (di, &cell_id) in g_active.iter().enumerate() {
                let cnt = low_counts[cell_id] as i64;
                let target = 1 + (0.20f64 * ((cnt - 1) as f64)).round_ties_even() as i64;
                let row = &hist[di * f_nbins..(di + 1) * f_nbins];
                let mut acc = 0i64;
                let mut b_idx = 0usize;
                for (bi, &c) in row.iter().enumerate() {
                    acc += c as i64;
                    if acc >= target {
                        b_idx = bi;
                        break;
                    }
                }
                let z_loc = f_vmin_f32 + (b_idx as f32) * f_step_f32;
                if (z_loc - floor_z_f32).abs() <= 0.45f32 {
                    floor_grid_z[cell_id] = z_loc;
                    floor_occ[cell_id] = true;
                }
            }
        }
    }

    for idx_c in 0..g_total {
        floor_occ[idx_c] = floor_occ[idx_c] || all_occ[idx_c];
    }
    floor_occ = close_floor_holes(&floor_occ, gx_n, gy_n);

    let floor_step_f32 = 0.12f32;
    let mut floor_bins = vec![0i32; g_total];
    for idx_c in 0..g_total {
        floor_bins[idx_c] = ((floor_grid_z[idx_c] - floor_z_f32) / floor_step_f32).round_ties_even() as i32;
    }
    floor_bins = smooth_wall_bins(&floor_occ, &floor_bins, gx_n, gy_n);
    let floor_code_offset = if !floor_bins.is_empty() {
        let min_b = *floor_bins.iter().min().unwrap();
        min_b.unsigned_abs() as i32 + 2
    } else {
        2
    };
    let mut floor_q = vec![0i32; g_total];
    for idx_c in 0..g_total {
        if floor_occ[idx_c] {
            floor_q[idx_c] = floor_bins[idx_c] + floor_code_offset;
        }
    }
    let floor_rects = greedy_merge_2d(&floor_q, gx_n, gy_n);

    // 2. Vertical wall & obstacle extraction (O(N) fused 1-pass histogram when <= 16 MB).
    let nx = ((span_x / cell).ceil() as usize + 1).max(1);
    let ny = ((span_y / cell).ceil() as usize + 1).max(1);
    let s_total = nx * ny;
    let inv_c = (1.0 / cell) as f32;
    let min_obs_f32 = p.min_obstacle_height_m as f32;
    let max_wall_f32 = p.max_wall_height_m as f32;
    let min_pts_u32 = p.min_cell_points.max(1) as u32;
    let q_step = p.height_quant_m.max(0.05);
    let q_step_f32 = q_step as f32;
    let oh_clear_f32 = p.overhang_clearance_m as f32;

    let o_vmin = p.min_obstacle_height_m;
    let o_vmax = p.max_wall_height_m;
    let o_bin_step = 0.04f64;
    let o_span = o_bin_step.max(o_vmax - o_vmin);
    let o_nbins = (((o_span / o_bin_step).ceil() as isize) + 1).clamp(4, 128) as usize;
    let o_inv_step_f32 = (((o_nbins - 1) as f64) / o_span) as f32;
    let o_step_f32 = (o_span / ((o_nbins - 1) as f64)) as f32;
    let o_vmin_f32 = o_vmin as f32;

    let mut obs_counts = vec![0u32; s_total];
    let mut struct_code = vec![0i32; s_total];
    let mut cell_rgb_grid: Option<Vec<[f32; 3]>> = None;
    let mut b_off: i32 = 0;
    let mut t_off: i32 = 0;

    let dense_obs = s_total.saturating_mul(o_nbins) <= 4_000_000;
    let (s_active, obs_hist, rgb_sums): (Vec<usize>, Vec<u32>, Option<Vec<[f64; 3]>>) = if dense_obs {
        // Single-pass obstacle counts + histogram + RGB sums (eliminates Pass 3b).
        let mut hist = vec![0u32; s_total * o_nbins];
        let mut sums: Option<Vec<[f64; 3]>> = rgb_opt.map(|_| vec![[0.0f64; 3]; s_total]);
        for (j, chunk) in pts_exact.chunks_exact(12).enumerate() {
            let Ok(c) = <&[u8; 12]>::try_from(chunk) else { continue };
            let (x, y, z) = read_xyz_le(c);
            if z >= z_lo_lim && z <= z_hi_lim && x.is_finite() && y.is_finite() {
                let gix = (((x - min_x) * inv_g) as i32).clamp(0, gx_n as i32 - 1) as usize;
                let giy = (((y - min_y) * inv_g) as i32).clamp(0, gy_n as i32 - 1) as usize;
                let rel = z - floor_grid_z[gix * gy_n + giy];
                if rel >= min_obs_f32 && rel <= max_wall_f32 {
                    let ix = (((x - min_x) * inv_c) as i32).clamp(0, nx as i32 - 1) as usize;
                    let iy = (((y - min_y) * inv_c) as i32).clamp(0, ny as i32 - 1) as usize;
                    let cell_id = ix * ny + iy;
                    obs_counts[cell_id] += 1;
                    let b = (((rel - o_vmin_f32) * o_inv_step_f32).round_ties_even() as isize)
                        .clamp(0, (o_nbins - 1) as isize) as usize;
                    hist[cell_id * o_nbins + b] += 1;
                    if let (Some(rb), Some(rs)) = (rgb_opt, sums.as_mut()) {
                        if let Ok(rc) = <&[u8; 12]>::try_from(&rb[j * 12..j * 12 + 12]) {
                            let (r0, r1, r2) = read_xyz_le(rc);
                            rs[cell_id][0] += r0.clamp(0.0, 1.0) as f64;
                            rs[cell_id][1] += r1.clamp(0.0, 1.0) as f64;
                            rs[cell_id][2] += r2.clamp(0.0, 1.0) as f64;
                        }
                    }
                }
            }
        }
        let active: Vec<usize> = obs_counts
            .iter()
            .enumerate()
            .filter_map(|(cid, &cnt)| (cnt >= min_pts_u32).then_some(cid))
            .collect();
        (active, hist, sums)
    } else {
        for chunk in pts_exact.chunks_exact(12) {
            let Ok(c) = <&[u8; 12]>::try_from(chunk) else { continue };
            let (x, y, z) = read_xyz_le(c);
            if z >= z_lo_lim && z <= z_hi_lim && x.is_finite() && y.is_finite() {
                let gix = (((x - min_x) * inv_g) as i32).clamp(0, gx_n as i32 - 1) as usize;
                let giy = (((y - min_y) * inv_g) as i32).clamp(0, gy_n as i32 - 1) as usize;
                let rel = z - floor_grid_z[gix * gy_n + giy];
                if rel >= min_obs_f32 && rel <= max_wall_f32 {
                    let ix = (((x - min_x) * inv_c) as i32).clamp(0, nx as i32 - 1) as usize;
                    let iy = (((y - min_y) * inv_c) as i32).clamp(0, ny as i32 - 1) as usize;
                    obs_counts[ix * ny + iy] += 1;
                }
            }
        }
        let mut active: Vec<usize> = Vec::new();
        let mut s_remap = vec![-1i32; s_total];
        for (idx_c, &cnt) in obs_counts.iter().enumerate() {
            if cnt >= min_pts_u32 {
                s_remap[idx_c] = active.len() as i32;
                active.push(idx_c);
            }
        }
        let mut hist = vec![0u32; active.len() * o_nbins];
        let mut sums: Option<Vec<[f64; 3]>> = rgb_opt.map(|_| vec![[0.0f64; 3]; active.len()]);
        if !active.is_empty() {
            for (j, chunk) in pts_exact.chunks_exact(12).enumerate() {
                let Ok(c) = <&[u8; 12]>::try_from(chunk) else { continue };
                let (x, y, z) = read_xyz_le(c);
                if z >= z_lo_lim && z <= z_hi_lim && x.is_finite() && y.is_finite() {
                    let gix = (((x - min_x) * inv_g) as i32).clamp(0, gx_n as i32 - 1) as usize;
                    let giy = (((y - min_y) * inv_g) as i32).clamp(0, gy_n as i32 - 1) as usize;
                    let rel = z - floor_grid_z[gix * gy_n + giy];
                    if rel >= min_obs_f32 && rel <= max_wall_f32 {
                        let ix = (((x - min_x) * inv_c) as i32).clamp(0, nx as i32 - 1) as usize;
                        let iy = (((y - min_y) * inv_c) as i32).clamp(0, ny as i32 - 1) as usize;
                        let d = s_remap[ix * ny + iy];
                        if d >= 0 {
                            let du = d as usize;
                            let b = (((rel - o_vmin_f32) * o_inv_step_f32).round_ties_even() as isize)
                                .clamp(0, (o_nbins - 1) as isize) as usize;
                            hist[du * o_nbins + b] += 1;
                            if let (Some(rb), Some(rs)) = (rgb_opt, sums.as_mut()) {
                                if let Ok(rc) = <&[u8; 12]>::try_from(&rb[j * 12..j * 12 + 12]) {
                                    let (r0, r1, r2) = read_xyz_le(rc);
                                    rs[du][0] += r0.clamp(0.0, 1.0) as f64;
                                    rs[du][1] += r1.clamp(0.0, 1.0) as f64;
                                    rs[du][2] += r2.clamp(0.0, 1.0) as f64;
                                }
                            }
                        }
                    }
                }
            }
        }
        (active, hist, sums)
    };

    if !s_active.is_empty() {
        let mut occ_mask = vec![false; s_total];
        let mut base_grid = vec![0i32; s_total];
        let mut top_grid = vec![0i32; s_total];
        let mut rgb_grid_buf: Option<Vec<[f32; 3]>> =
            rgb_sums.as_ref().map(|_| vec![[-1.0f32; 3]; s_total]);
        let mut any_tall = false;

        for (di, &cell_id) in s_active.iter().enumerate() {
            let slot = if dense_obs { cell_id } else { di };
            let cnt = obs_counts[cell_id] as i64;
            let t10 = 1 + (0.10f64 * ((cnt - 1) as f64)).round_ties_even() as i64;
            let t90 = 1 + (0.90f64 * ((cnt - 1) as f64)).round_ties_even() as i64;
            let row = &obs_hist[slot * o_nbins..(slot + 1) * o_nbins];
            let mut acc = 0i64;
            let mut b10 = 0usize;
            let mut b90 = 0usize;
            let mut got10 = false;
            for (bi, &c) in row.iter().enumerate() {
                acc += c as i64;
                if !got10 && acc >= t10 {
                    b10 = bi;
                    got10 = true;
                }
                if acc >= t90 {
                    b90 = bi;
                    break;
                }
            }
            let rel_min_c = o_vmin_f32 + (b10 as f32) * o_step_f32;
            let height = o_vmin_f32 + (b90 as f32) * o_step_f32;
            if height < min_obs_f32 {
                continue;
            }
            any_tall = true;
            let cx = cell_id / ny;
            let cy = cell_id % ny;
            let cell_x = min_x + ((cx as f32) + 0.5f32) * cell_f32;
            let cell_y = min_y + ((cy as f32) + 0.5f32) * cell_f32;
            let cgx = (((cell_x - min_x) / g_cell_f32) as i32).clamp(0, gx_n as i32 - 1) as usize;
            let cgy = (((cell_y - min_y) / g_cell_f32) as i32).clamp(0, gy_n as i32 - 1) as usize;
            let g_z = floor_grid_z[cgx * gy_n + cgy];

            let is_overhang = rel_min_c > oh_clear_f32;
            let base_z = if is_overhang {
                g_z + (rel_min_c / q_step_f32).round_ties_even() * q_step_f32
            } else {
                g_z
            };
            let top_z = (base_z + q_step_f32)
                .max(g_z + (height / q_step_f32).round_ties_even() * q_step_f32);
            let b_bin = ((base_z - floor_z_f32) / q_step_f32).round_ties_even() as i32;
            let t_bin = ((top_z - floor_z_f32) / q_step_f32).round_ties_even() as i32;

            occ_mask[cell_id] = true;
            base_grid[cell_id] = b_bin;
            top_grid[cell_id] = t_bin;
            if let (Some(sums), Some(grid_rgb)) = (rgb_sums.as_ref(), rgb_grid_buf.as_mut()) {
                let denom = cnt as f64;
                grid_rgb[cell_id] = [
                    (sums[slot][0] / denom) as f32,
                    (sums[slot][1] / denom) as f32,
                    (sums[slot][2] / denom) as f32,
                ];
            }
        }

        if any_tall {
            let clean_occ = remove_isolated_cells(&occ_mask, nx, ny);
            let mut smoothed_top = smooth_wall_bins(&clean_occ, &top_grid, nx, ny);
            let mut min_b = 0i32;
            let mut min_t = 0i32;
            for idx_c in 0..s_total {
                if smoothed_top[idx_c] < base_grid[idx_c] + 1 {
                    smoothed_top[idx_c] = base_grid[idx_c] + 1;
                }
                if base_grid[idx_c] < min_b {
                    min_b = base_grid[idx_c];
                }
                if smoothed_top[idx_c] < min_t {
                    min_t = smoothed_top[idx_c];
                }
            }
            b_off = min_b.unsigned_abs() as i32 + 16;
            t_off = min_t.unsigned_abs() as i32 + 16;
            for idx_c in 0..s_total {
                if clean_occ[idx_c] {
                    let height_m = ((smoothed_top[idx_c] - base_grid[idx_c]) as f64) * q_step;
                    let cat: i32 = if height_m >= 1.20 {
                        2
                    } else if height_m >= 0.45 {
                        1
                    } else {
                        0
                    };
                    struct_code[idx_c] = ((cat + 1) << 20)
                        | ((base_grid[idx_c] + b_off) << 10)
                        | (smoothed_top[idx_c] + t_off);
                }
            }
            cell_rgb_grid = rgb_grid_buf;
        }
    }

    let struct_rects = greedy_merge_2d(&struct_code, nx, ny);

    // 3. Direct glTF Y-up triangle emission.
    let est_boxes = floor_rects.len() + struct_rects.len();
    let mut pos: Vec<f32> = Vec::with_capacity(est_boxes * 20 * 3);
    let mut nrm: Vec<f32> = Vec::with_capacity(est_boxes * 20 * 3);
    let mut col: Vec<f32> = Vec::with_capacity(est_boxes * 20 * 3);
    let mut idx: Vec<u32> = Vec::with_capacity(est_boxes * 30);
    let mut v_offset: u32 = 0;

    let thick_f32 = p.floor_thickness_m.max(0.01) as f32;
    if !floor_rects.is_empty() {
        let f_side = [
            COLOR_FLOOR[0] * 0.80f32,
            COLOR_FLOOR[1] * 0.80f32,
            COLOR_FLOOR[2] * 0.82f32,
        ];
        let floor_off_f32 = floor_code_offset as f32;
        for r in &floor_rects {
            let fz = floor_z_f32 + ((r[4] as f32) - floor_off_f32) * floor_step_f32;
            let x0 = min_x + (r[0] as f32) * g_cell_f32;
            let x1 = max_x.min(min_x + (r[2] as f32) * g_cell_f32);
            let y0 = min_y + (r[1] as f32) * g_cell_f32;
            let y1 = max_y.min(min_y + (r[3] as f32) * g_cell_f32);
            emit_box(
                [x0, x1, y0, y1, fz - thick_f32, fz],
                COLOR_FLOOR,
                f_side,
                false,
                &mut pos,
                &mut nrm,
                &mut col,
                &mut idx,
                &mut v_offset,
            );
        }
    }

    if !struct_rects.is_empty() {
        let cat_top = [COLOR_LOW_TOP, COLOR_MID_TOP, COLOR_WALL_TOP];
        let cat_side = [COLOR_LOW_SIDE, COLOR_MID_SIDE, COLOR_WALL_SIDE];

        let sat: Option<(Vec<i32>, Vec<[f64; 3]>)> = cell_rgb_grid.as_ref().map(|grid| {
            let sy = ny + 1;
            let mut cnt_sat = vec![0i32; (nx + 1) * sy];
            let mut rgb_sat = vec![[0.0f64; 3]; (nx + 1) * sy];
            for x in 0..nx {
                let mut row_c = 0i32;
                let mut row_rgb = [0.0f64; 3];
                for y in 0..ny {
                    let v = grid[x * ny + y];
                    if v[0] >= 0.0 {
                        row_c += 1;
                        row_rgb[0] += v[0] as f64;
                        row_rgb[1] += v[1] as f64;
                        row_rgb[2] += v[2] as f64;
                    }
                    let dst = (x + 1) * sy + (y + 1);
                    let up = x * sy + (y + 1);
                    cnt_sat[dst] = cnt_sat[up] + row_c;
                    rgb_sat[dst] = [
                        rgb_sat[up][0] + row_rgb[0],
                        rgb_sat[up][1] + row_rgb[1],
                        rgb_sat[up][2] + row_rgb[2],
                    ];
                }
            }
            (cnt_sat, rgb_sat)
        });

        let overhang_z_f32 = (floor_z + p.overhang_clearance_m * 0.5) as f32;
        let mut grounded: Vec<([f32; 6], [f32; 3], [f32; 3])> = Vec::with_capacity(struct_rects.len());
        let mut overhangs: Vec<([f32; 6], [f32; 3], [f32; 3])> = Vec::new();
        let sy = ny + 1;

        for r in &struct_rects {
            let cid = r[4];
            let cat = ((cid >> 20) - 1) as usize;
            let b_bin = (((cid >> 10) & 0x3FF) - b_off) as f32;
            let t_bin = ((cid & 0x3FF) - t_off) as f32;
            let base_z = floor_z_f32 + b_bin * q_step_f32;
            let top_z = floor_z_f32 + t_bin * q_step_f32;
            let x0 = min_x + (r[0] as f32) * cell_f32;
            let x1 = min_x + (r[2] as f32) * cell_f32;
            let y0 = min_y + (r[1] as f32) * cell_f32;
            let y1 = min_y + (r[3] as f32) * cell_f32;
            let mut tc = cat_top[cat];
            let mut sc = cat_side[cat];

            if let Some((cnt_sat, rgb_sat)) = sat.as_ref() {
                let rx0 = r[0] as usize;
                let ry0 = r[1] as usize;
                let rx1 = r[2] as usize;
                let ry1 = r[3] as usize;
                let rc = cnt_sat[rx1 * sy + ry1]
                    - cnt_sat[rx0 * sy + ry1]
                    - cnt_sat[rx1 * sy + ry0]
                    + cnt_sat[rx0 * sy + ry0];
                if rc > 0 {
                    let s11 = rgb_sat[rx1 * sy + ry1];
                    let s01 = rgb_sat[rx0 * sy + ry1];
                    let s10 = rgb_sat[rx1 * sy + ry0];
                    let s00 = rgb_sat[rx0 * sy + ry0];
                    let denom = rc as f64;
                    let m0 = ((s11[0] - s01[0] - s10[0] + s00[0]) / denom) as f32;
                    let m1 = ((s11[1] - s01[1] - s10[1] + s00[1]) / denom) as f32;
                    let m2 = ((s11[2] - s01[2] - s10[2] + s00[2]) / denom) as f32;
                    tc = [
                        0.72f32 * m0 + 0.28f32 * tc[0],
                        0.72f32 * m1 + 0.28f32 * tc[1],
                        0.72f32 * m2 + 0.28f32 * tc[2],
                    ];
                    sc = [tc[0] * 0.88f32, tc[1] * 0.88f32, tc[2] * 0.90f32];
                }
            }

            let entry = ([x0, x1, y0, y1, base_z, top_z], tc, sc);
            if base_z > overhang_z_f32 {
                overhangs.push(entry);
            } else {
                grounded.push(entry);
            }
        }

        for &(b, tc, sc) in &grounded {
            emit_box(b, tc, sc, false, &mut pos, &mut nrm, &mut col, &mut idx, &mut v_offset);
        }
        for &(b, tc, sc) in &overhangs {
            emit_box(b, tc, sc, true, &mut pos, &mut nrm, &mut col, &mut idx, &mut v_offset);
        }
    }

    if pos.is_empty() {
        return Err("need at least one array to concatenate");
    }

    Ok(StructuralMeshOutput {
        pos,
        nrm,
        col,
        idx,
        input_count,
        floor_blocks: floor_rects.len(),
        structure_blocks: struct_rects.len(),
        floor_z,
        filtered_count,
        bounds_min: [min_x as f64, min_y as f64, min_z as f64],
        bounds_max: [max_x as f64, max_y as f64, max_z as f64],
    })
}

/// Compute structural mesh from raw bytes and atomically write `.glb` to `output_path`.
pub fn build_structural_glb_bytes_core(
    pts_bytes: &[u8],
    rgb_bytes: Option<&[u8]>,
    output_path: &Path,
    params: &StructuralMeshParams,
) -> Result<StructuralGlbSummary, String> {
    let out = compute_structural_mesh_core(pts_bytes, rgb_bytes, params).map_err(str::to_string)?;
    let size_bytes = write_glb_file(output_path, &out.pos, &out.nrm, &out.col, &out.idx)?;
    Ok(StructuralGlbSummary {
        input_points: out.input_count,
        filtered_points: out.filtered_count,
        vertex_count: out.pos.len() / 3,
        triangle_count: out.idx.len() / 3,
        floor_blocks: out.floor_blocks,
        structure_blocks: out.structure_blocks,
        floor_z_m: out.floor_z,
        bounds_min: out.bounds_min,
        bounds_max: out.bounds_max,
        size_bytes,
    })
}

/// Read `pcd_path`, build structural mesh, and atomically write `.glb` to `output_path`.
pub fn build_structural_glb_from_pcd_core(
    pcd_path: &Path,
    output_path: &Path,
    params: &StructuralMeshParams,
) -> Result<StructuralGlbSummary, String> {
    let raw = fs::read(pcd_path).map_err(|e| format!("Failed reading PCD {pcd_path:?}: {e}"))?;
    let (pts, rgb) = parse_pcd_bytes(&raw, params.use_point_rgb)?;
    build_structural_glb_bytes_core(&pts, rgb.as_deref(), output_path, params)
}

#[cfg(feature = "extension-module")]
fn to_le_f32_bytes<'py>(
    np: &Bound<'py, PyModule>,
    obj: &Bound<'py, PyAny>,
) -> PyResult<(Bound<'py, PyBytes>, usize)> {
    let arr = np.call_method1("ascontiguousarray", (obj, "<f4"))?;
    let reshaped = arr.call_method1("reshape", (-1i64, 3i64))?;
    let total: usize = reshaped.getattr("size")?.extract()?;
    let pb: Bound<'_, PyBytes> = reshaped.call_method0("tobytes")?.extract()?;
    Ok((pb, total / 3))
}

#[cfg(feature = "extension-module")]
fn summary_to_py_tuple(py: Python<'_>, s: &StructuralGlbSummary) -> PyResult<Py<PyAny>> {
    let bounds_min = PyList::new(py, s.bounds_min)?;
    let bounds_max = PyList::new(py, s.bounds_max)?;
    let tup = PyTuple::new(
        py,
        [
            s.input_points.into_pyobject(py)?.into_any(),
            s.filtered_points.into_pyobject(py)?.into_any(),
            s.vertex_count.into_pyobject(py)?.into_any(),
            s.triangle_count.into_pyobject(py)?.into_any(),
            s.floor_blocks.into_pyobject(py)?.into_any(),
            s.structure_blocks.into_pyobject(py)?.into_any(),
            s.floor_z_m.into_pyobject(py)?.into_any(),
            bounds_min.into_any(),
            bounds_max.into_any(),
            s.size_bytes.into_pyobject(py)?.into_any(),
        ],
    )?;
    Ok(tup.into_any().unbind())
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn build_structural_glb<'py>(
    py: Python<'py>,
    points_xyz: &Bound<'py, PyAny>,
    points_rgb: Option<&Bound<'py, PyAny>>,
    output_path: &str,
    cell_size_m: f64,
    ground_cell_size_m: f64,
    min_obstacle_height_m: f64,
    max_wall_height_m: f64,
    height_quant_m: f64,
    overhang_clearance_m: f64,
    min_cell_points: i64,
    floor_thickness_m: f64,
    use_point_rgb: bool,
) -> PyResult<Py<PyAny>> {
    let np = numpy(py)?;
    let (pts_pb, input_count) = to_le_f32_bytes(np, points_xyz)?;
    let rgb_pb: Option<Bound<'py, PyBytes>> = match points_rgb {
        Some(obj) if use_point_rgb && !obj.is_none() => {
            let (pb, rgb_count) = to_le_f32_bytes(np, obj)?;
            if rgb_count == input_count {
                Some(pb)
            } else {
                None
            }
        }
        _ => None,
    };

    let params = StructuralMeshParams {
        cell_size_m,
        ground_cell_size_m,
        min_obstacle_height_m,
        max_wall_height_m,
        height_quant_m,
        overhang_clearance_m,
        min_cell_points,
        floor_thickness_m,
        use_point_rgb,
    };

    let summary = build_structural_glb_bytes_core(
        pts_pb.as_bytes(),
        rgb_pb.as_ref().map(|b| b.as_bytes()),
        Path::new(output_path),
        &params,
    )
    .map_err(PyValueError::new_err)?;
    summary_to_py_tuple(py, &summary)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn build_structural_glb_from_pcd(
    py: Python<'_>,
    pcd_path: &str,
    output_path: &str,
    cell_size_m: f64,
    ground_cell_size_m: f64,
    min_obstacle_height_m: f64,
    max_wall_height_m: f64,
    height_quant_m: f64,
    overhang_clearance_m: f64,
    min_cell_points: i64,
    floor_thickness_m: f64,
    use_point_rgb: bool,
) -> PyResult<Py<PyAny>> {
    let params = StructuralMeshParams {
        cell_size_m,
        ground_cell_size_m,
        min_obstacle_height_m,
        max_wall_height_m,
        height_quant_m,
        overhang_clearance_m,
        min_cell_points,
        floor_thickness_m,
        use_point_rgb,
    };
    let pcd = PathBuf::from(pcd_path);
    let out = PathBuf::from(output_path);
    // Release Python GIL for the entire disk read -> mesh build -> atomic GLB write.
    let summary = py
        .detach(|| build_structural_glb_from_pcd_core(&pcd, &out, &params))
        .map_err(PyValueError::new_err)?;
    summary_to_py_tuple(py, &summary)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_room_xyz() -> Vec<u8> {
        let mut pts = Vec::new();
        for ix in 0..20 {
            for iy in 0..15 {
                let x = ix as f32 * 0.2;
                let y = iy as f32 * 0.2;
                for v in [x, y, 0.0f32] {
                    pts.extend_from_slice(&v.to_le_bytes());
                }
            }
        }
        for ix in 0..20 {
            for iz in 1..10 {
                let x = ix as f32 * 0.2;
                let z = iz as f32 * 0.2;
                for v in [x, 0.0f32, z] {
                    pts.extend_from_slice(&v.to_le_bytes());
                }
            }
        }
        pts
    }

    #[test]
    fn builds_room_glb_from_pcd_roundtrip() {
        let pts = sample_room_xyz();
        let n = pts.len() / 12;
        let hdr = format!(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA binary\n"
        );
        let mut pcd = hdr.into_bytes();
        pcd.extend_from_slice(&pts);

        let dir = std::env::temp_dir().join(format!("lingtu_sm_test_{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let pcd_path = dir.join("map.pcd");
        let glb_path = dir.join("scene.glb");
        fs::write(&pcd_path, &pcd).unwrap();

        let params = StructuralMeshParams {
            cell_size_m: 0.16,
            ground_cell_size_m: 0.50,
            min_obstacle_height_m: 0.14,
            max_wall_height_m: 2.60,
            height_quant_m: 0.25,
            overhang_clearance_m: 0.65,
            min_cell_points: 3,
            floor_thickness_m: 0.04,
            use_point_rgb: true,
        };
        // Write twice to confirm atomic rename overwrites cleanly on Windows and Linux.
        let s1 = build_structural_glb_from_pcd_core(&pcd_path, &glb_path, &params).unwrap();
        let s2 = build_structural_glb_from_pcd_core(&pcd_path, &glb_path, &params).unwrap();
        assert_eq!(s1.vertex_count, s2.vertex_count);
        assert_eq!(s1.size_bytes, s2.size_bytes);
        assert!(s1.floor_blocks >= 1);
        assert!(s1.structure_blocks >= 1);
        assert!(s1.floor_z_m.abs() < 0.06);

        let raw_glb = fs::read(&glb_path).unwrap();
        assert_eq!(&raw_glb[0..4], b"glTF");
        assert_eq!(raw_glb.len(), s1.size_bytes);
        let _ = fs::remove_dir_all(&dir);
    }
}
