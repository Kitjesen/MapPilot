#![forbid(unsafe_code)]

use std::collections::BTreeMap;

use crate::common::{MapError, MapResult};

const MAX_GRID_CELLS: usize = 25_000_000;

const CRC32_TABLES: [[u32; 256]; 8] = {
    let mut tables = [[0u32; 256]; 8];
    let mut i = 0usize;
    while i < 256 {
        let mut c = i as u32;
        let mut bit = 0;
        while bit < 8 {
            c = if (c & 1) != 0 {
                (c >> 1) ^ 0xedb8_8320
            } else {
                c >> 1
            };
            bit += 1;
        }
        tables[0][i] = c;
        i += 1;
    }
    let mut slice = 1usize;
    while slice < 8 {
        let mut j = 0usize;
        while j < 256 {
            let prev = tables[slice - 1][j];
            tables[slice][j] = (prev >> 8) ^ tables[0][(prev & 0xff) as usize];
            j += 1;
        }
        slice += 1;
    }
    tables
};

/// Table-driven slicing-by-8 IEEE 802.3 CRC32 matching `lingtu::maps::Crc32`.
pub fn crc32(data: &[u8]) -> u32 {
    if data.is_empty() {
        return 0;
    }
    let mut crc = 0xffff_ffff_u32;
    let mut chunks = data.chunks_exact(8);
    for chunk in &mut chunks {
        let lo = u32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
        let hi = u32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
        let one = crc ^ lo;
        crc = CRC32_TABLES[7][(one & 0xff) as usize]
            ^ CRC32_TABLES[6][((one >> 8) & 0xff) as usize]
            ^ CRC32_TABLES[5][((one >> 16) & 0xff) as usize]
            ^ CRC32_TABLES[4][((one >> 24) & 0xff) as usize]
            ^ CRC32_TABLES[3][(hi & 0xff) as usize]
            ^ CRC32_TABLES[2][((hi >> 8) & 0xff) as usize]
            ^ CRC32_TABLES[1][((hi >> 16) & 0xff) as usize]
            ^ CRC32_TABLES[0][((hi >> 24) & 0xff) as usize];
    }
    for &b in chunks.remainder() {
        crc = (crc >> 8) ^ CRC32_TABLES[0][((crc ^ (b as u32)) & 0xff) as usize];
    }
    !crc
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapTraversabilityParams {
    pub lethal: f32,
    pub inscribed: f32,
    pub max_slope_deg: f32,
    pub soft_slope_start_deg: f32,
    pub safe_distance: f32,
    pub proximity_cap: f32,
}

impl Default for LtMapTraversabilityParams {
    fn default() -> Self {
        Self {
            lethal: 100.0,
            inscribed: 99.0,
            max_slope_deg: 35.0,
            soft_slope_start_deg: 3.0,
            safe_distance: 1.5,
            proximity_cap: 50.0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapGridMeta {
    pub rows: i32,
    pub cols: i32,
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
}

#[derive(Clone, Debug)]
pub struct OccupancyArtifact {
    pub meta: LtMapGridMeta,
    pub grid: Vec<i8>,
}

#[derive(Clone, Debug)]
pub struct EsdfArtifact {
    pub meta: LtMapGridMeta,
    pub distance: Vec<f32>,
    pub grad_x: Vec<f32>,
    pub grad_y: Vec<f32>,
}

struct NpyArray {
    descr: String,
    shape: Vec<i32>,
    payload: Vec<u8>,
}

fn read_u16_le(bytes: &[u8], off: usize) -> MapResult<u16> {
    if off.checked_add(2).map_or(true, |end| end > bytes.len()) {
        return Err(MapError::format("unexpected EOF while reading u16"));
    }
    Ok(u16::from_le_bytes([bytes[off], bytes[off + 1]]))
}

fn read_u32_le(bytes: &[u8], off: usize) -> MapResult<u32> {
    if off.checked_add(4).map_or(true, |end| end > bytes.len()) {
        return Err(MapError::format("unexpected EOF while reading u32"));
    }
    Ok(u32::from_le_bytes([
        bytes[off],
        bytes[off + 1],
        bytes[off + 2],
        bytes[off + 3],
    ]))
}

pub fn read_stored_npz(bytes: &[u8]) -> MapResult<BTreeMap<String, Vec<u8>>> {
    let mut out = BTreeMap::new();
    let mut offset = 0usize;
    while offset + 4 <= bytes.len() {
        let sig = read_u32_le(bytes, offset)?;
        if sig == 0x0201_4b50 || sig == 0x0605_4b50 {
            break;
        }
        if sig != 0x0403_4b50 {
            return Err(MapError::format("invalid npz local header"));
        }
        let flags = read_u16_le(bytes, offset + 6)?;
        let method = read_u16_le(bytes, offset + 8)?;
        let expected_crc = read_u32_le(bytes, offset + 14)?;
        let compressed = read_u32_le(bytes, offset + 18)? as usize;
        let uncompressed = read_u32_le(bytes, offset + 22)? as usize;
        let name_len = read_u16_le(bytes, offset + 26)? as usize;
        let extra_len = read_u16_le(bytes, offset + 28)? as usize;
        if (flags & 0x8) != 0 {
            return Err(MapError::format("npz data descriptors are not supported"));
        }
        if method != 0 {
            return Err(MapError::format(
                "compressed npz is not supported by native maps builder; rebuild occupancy with native pipeline",
            ));
        }
        let name_offset = offset + 30;
        let data_offset = name_offset
            .checked_add(name_len)
            .and_then(|v| v.checked_add(extra_len))
            .ok_or_else(|| MapError::format("truncated npz entry"))?;
        let data_end = data_offset
            .checked_add(compressed)
            .ok_or_else(|| MapError::format("truncated npz entry"))?;
        if data_end > bytes.len() {
            return Err(MapError::format("truncated npz entry"));
        }
        if compressed != uncompressed {
            return Err(MapError::format("stored npz entry size mismatch"));
        }
        let name = String::from_utf8_lossy(&bytes[name_offset..name_offset + name_len]).into_owned();
        let entry = bytes[data_offset..data_end].to_vec();
        if crc32(&entry) != expected_crc {
            return Err(MapError::format(format!("npz entry CRC mismatch: {name}")));
        }
        if out.insert(name.clone(), entry).is_some() {
            return Err(MapError::format(format!("duplicate npz entry: {name}")));
        }
        offset = data_end;
    }
    Ok(out)
}

fn make_npy(descr: &str, shape: &str, payload: &[u8]) -> Vec<u8> {
    let mut dict = format!("{{'descr': '{descr}', 'fortran_order': False, 'shape': {shape}, }}");
    let prefix = 10usize;
    let rem = (prefix + dict.len() + 1) % 16;
    let padding = if rem == 0 { 0 } else { 16 - rem };
    for _ in 0..padding {
        dict.push(' ');
    }
    dict.push('\n');

    let mut out = Vec::with_capacity(10 + dict.len() + payload.len());
    out.push(0x93);
    out.extend_from_slice(b"NUMPY");
    out.push(1);
    out.push(0);
    out.extend_from_slice(&(dict.len() as u16).to_le_bytes());
    out.extend_from_slice(dict.as_bytes());
    out.extend_from_slice(payload);
    out
}

fn make_scalar_f64_npy(val: f64) -> Vec<u8> {
    make_npy("<f8", "()", &val.to_le_bytes())
}

fn make_origin_npy(ox: f64, oy: f64) -> Vec<u8> {
    let mut buf = [0u8; 16];
    buf[..8].copy_from_slice(&ox.to_le_bytes());
    buf[8..].copy_from_slice(&oy.to_le_bytes());
    make_npy("<f8", "(2,)", &buf)
}

fn make_grid_f32_npy(grid: &[f32], rows: i32, cols: i32) -> Vec<u8> {
    let shape = format!("({rows}, {cols})");
    let mut payload = Vec::with_capacity(grid.len() * 4);
    for &v in grid {
        payload.extend_from_slice(&v.to_le_bytes());
    }
    make_npy("<f4", &shape, &payload)
}

fn make_grid_i8_npy(grid: &[i8], rows: i32, cols: i32) -> Vec<u8> {
    let shape = format!("({rows}, {cols})");
    let payload: Vec<u8> = grid.iter().map(|&v| v as u8).collect();
    make_npy("|i1", &shape, &payload)
}

pub fn write_stored_zip(entries: &[(&str, Vec<u8>)]) -> Vec<u8> {
    let mut total_size = 22usize;
    for (name, data) in entries {
        total_size += 30 + name.len() + data.len() + 46 + name.len();
    }
    let mut out = Vec::with_capacity(total_size);
    let mut meta: Vec<(&str, u32, u32, u32)> = Vec::with_capacity(entries.len());

    for (name, data) in entries {
        let entry_crc = crc32(data);
        let local_offset = out.len() as u32;
        let len_u32 = data.len() as u32;
        meta.push((name, entry_crc, len_u32, local_offset));

        out.extend_from_slice(&0x0403_4b50_u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&entry_crc.to_le_bytes());
        out.extend_from_slice(&len_u32.to_le_bytes());
        out.extend_from_slice(&len_u32.to_le_bytes());
        out.extend_from_slice(&(name.len() as u16).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(name.as_bytes());
        out.extend_from_slice(data);
    }

    let central_start = out.len() as u32;
    for (name, entry_crc, len_u32, local_offset) in meta {
        out.extend_from_slice(&0x0201_4b50_u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&entry_crc.to_le_bytes());
        out.extend_from_slice(&len_u32.to_le_bytes());
        out.extend_from_slice(&len_u32.to_le_bytes());
        out.extend_from_slice(&(name.len() as u16).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());
        out.extend_from_slice(&local_offset.to_le_bytes());
        out.extend_from_slice(name.as_bytes());
    }
    let central_size = (out.len() as u32) - central_start;
    let count = entries.len() as u16;
    out.extend_from_slice(&0x0605_4b50_u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&central_size.to_le_bytes());
    out.extend_from_slice(&central_start.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out
}

fn parse_npy(bytes: &[u8]) -> MapResult<NpyArray> {
    if bytes.len() < 10 || bytes[0] != 0x93 || &bytes[1..6] != b"NUMPY" {
        return Err(MapError::format("invalid npy payload"));
    }
    let major = bytes[6];
    let (header_len, header_offset) = match major {
        1 => (read_u16_le(bytes, 8)? as usize, 10usize),
        2 | 3 => (read_u32_le(bytes, 8)? as usize, 12usize),
        _ => return Err(MapError::format("unsupported npy version")),
    };
    let payload_offset = header_offset
        .checked_add(header_len)
        .ok_or_else(|| MapError::format("truncated npy header"))?;
    if payload_offset > bytes.len() {
        return Err(MapError::format("truncated npy header"));
    }
    let header = String::from_utf8_lossy(&bytes[header_offset..payload_offset]);
    let find_quoted = |key: &str| -> MapResult<String> {
        let marker = format!("'{key}': '");
        let start = header
            .find(&marker)
            .ok_or_else(|| MapError::format(format!("missing npy header field: {key}")))?;
        let val_start = start + marker.len();
        let rel_end = header[val_start..]
            .find('\'')
            .ok_or_else(|| MapError::format(format!("unterminated npy header field: {key}")))?;
        Ok(header[val_start..val_start + rel_end].to_string())
    };
    let descr = find_quoted("descr")?;
    let shape_key = header
        .find("'shape':")
        .ok_or_else(|| MapError::format("missing npy shape"))?;
    let open = header[shape_key..]
        .find('(')
        .map(|i| shape_key + i)
        .ok_or_else(|| MapError::format("invalid npy shape"))?;
    let close = header[open..]
        .find(')')
        .map(|i| open + i)
        .ok_or_else(|| MapError::format("invalid npy shape"))?;
    let shape_text = &header[open + 1..close];

    let mut shape = Vec::new();
    let mut cursor = 0usize;
    while cursor < shape_text.len() {
        let comma = shape_text[cursor..].find(',').map(|i| cursor + i);
        let end = comma.unwrap_or(shape_text.len());
        let token = shape_text[cursor..end].trim();
        if token.is_empty() {
            return Err(MapError::format("npy shape contains an empty dimension"));
        }
        let dim: i32 = token
            .parse()
            .map_err(|_| MapError::format("npy shape contains an invalid dimension"))?;
        if dim <= 0 {
            return Err(MapError::format("npy shape contains an invalid dimension"));
        }
        shape.push(dim);
        if shape.len() > 8 {
            return Err(MapError::format("npy shape rank exceeds parser limits"));
        }
        let Some(cpos) = comma else {
            break;
        };
        cursor = cpos + 1;
        if shape_text[cursor..].trim().is_empty() {
            if shape.len() != 1 {
                return Err(MapError::format("npy shape has an invalid trailing comma"));
            }
            break;
        }
    }

    Ok(NpyArray {
        descr,
        shape,
        payload: bytes[payload_offset..].to_vec(),
    })
}

fn checked_grid_cells(rows: i32, cols: i32, ctx: &str) -> MapResult<usize> {
    if rows <= 0 || cols <= 0 {
        return Err(MapError::format(format!("{ctx} grid is empty")));
    }
    let r = rows as usize;
    let c = cols as usize;
    if r > MAX_GRID_CELLS / c {
        return Err(MapError::format(format!(
            "{ctx} grid exceeds parser limits"
        )));
    }
    Ok(r * c)
}

fn npy_entry<'a>(entries: &'a BTreeMap<String, Vec<u8>>, name: &str) -> MapResult<&'a [u8]> {
    entries
        .get(name)
        .map(Vec::as_slice)
        .ok_or_else(|| MapError::format(format!("missing npz entry: {name}")))
}

fn scalar_f64(array: &NpyArray) -> MapResult<f64> {
    if array.descr != "<f8" || !array.shape.is_empty() || array.payload.len() != 8 {
        return Err(MapError::format("expected scalar float64 npy"));
    }
    Ok(f64::from_le_bytes(array.payload[..8].try_into().unwrap()))
}

fn origin_f64(array: &NpyArray) -> MapResult<[f64; 2]> {
    if array.descr != "<f8"
        || array.shape.len() != 1
        || array.shape[0] != 2
        || array.payload.len() != 16
    {
        return Err(MapError::format("expected origin float64[2] npy"));
    }
    Ok([
        f64::from_le_bytes(array.payload[0..8].try_into().unwrap()),
        f64::from_le_bytes(array.payload[8..16].try_into().unwrap()),
    ])
}

fn payload_f32(array: &NpyArray, count: usize) -> MapResult<Vec<f32>> {
    if array.descr != "<f4" {
        return Err(MapError::format(format!(
            "unexpected npy dtype: {}, expected <f4",
            array.descr
        )));
    }
    if array.payload.len() != count * 4 {
        return Err(MapError::format("npy payload size does not match shape"));
    }
    let mut out = Vec::with_capacity(count);
    for chunk in array.payload.chunks_exact(4) {
        out.push(f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
    }
    Ok(out)
}

pub fn decode_occupancy_npz(bytes: &[u8]) -> MapResult<OccupancyArtifact> {
    let entries = read_stored_npz(bytes)?;
    let grid_arr = parse_npy(npy_entry(&entries, "grid.npy")?)?;
    if grid_arr.descr != "|i1" || grid_arr.shape.len() != 2 {
        return Err(MapError::format("occupancy grid must be int8 HxW"));
    }
    let rows = grid_arr.shape[0];
    let cols = grid_arr.shape[1];
    let cells = checked_grid_cells(rows, cols, "occupancy")?;
    if grid_arr.payload.len() != cells {
        return Err(MapError::format("npy payload size does not match shape"));
    }
    let mut grid = Vec::with_capacity(cells);
    for &b in &grid_arr.payload {
        let v = b as i8;
        if !(-1..=100).contains(&v) {
            return Err(MapError::format(
                "occupancy grid contains a value outside [-1, 100]",
            ));
        }
        grid.push(v);
    }
    let resolution = scalar_f64(&parse_npy(npy_entry(&entries, "resolution.npy")?)?)?;
    let origin = origin_f64(&parse_npy(npy_entry(&entries, "origin.npy")?)?)?;
    if !resolution.is_finite()
        || resolution <= 0.0
        || !origin[0].is_finite()
        || !origin[1].is_finite()
    {
        return Err(MapError::format("occupancy grid geometry is invalid"));
    }
    Ok(OccupancyArtifact {
        meta: LtMapGridMeta {
            rows,
            cols,
            resolution,
            origin_x: origin[0],
            origin_y: origin[1],
        },
        grid,
    })
}

pub fn decode_esdf_npz(bytes: &[u8]) -> MapResult<EsdfArtifact> {
    let entries = read_stored_npz(bytes)?;
    let dist_arr = parse_npy(npy_entry(&entries, "distance.npy")?)?;
    if dist_arr.descr != "<f4" || dist_arr.shape.len() != 2 {
        return Err(MapError::format("esdf distance must be float32 HxW"));
    }
    let rows = dist_arr.shape[0];
    let cols = dist_arr.shape[1];
    let cells = checked_grid_cells(rows, cols, "esdf")?;
    let distance = payload_f32(&dist_arr, cells)?;
    let grad_x = if let Some(gx_bytes) = entries.get("grad_x.npy") {
        let gx_arr = parse_npy(gx_bytes)?;
        if gx_arr.shape != dist_arr.shape {
            return Err(MapError::format("esdf grad_x shape does not match distance"));
        }
        payload_f32(&gx_arr, cells)?
    } else {
        Vec::new()
    };
    let grad_y = if let Some(gy_bytes) = entries.get("grad_y.npy") {
        let gy_arr = parse_npy(gy_bytes)?;
        if gy_arr.shape != dist_arr.shape {
            return Err(MapError::format("esdf grad_y shape does not match distance"));
        }
        payload_f32(&gy_arr, cells)?
    } else {
        Vec::new()
    };
    let resolution = scalar_f64(&parse_npy(npy_entry(&entries, "resolution.npy")?)?)?;
    let origin = origin_f64(&parse_npy(npy_entry(&entries, "origin.npy")?)?)?;
    if !resolution.is_finite()
        || resolution <= 0.0
        || !origin[0].is_finite()
        || !origin[1].is_finite()
    {
        return Err(MapError::format("esdf grid geometry is invalid"));
    }
    Ok(EsdfArtifact {
        meta: LtMapGridMeta {
            rows,
            cols,
            resolution,
            origin_x: origin[0],
            origin_y: origin[1],
        },
        distance,
        grad_x,
        grad_y,
    })
}

pub fn encode_occupancy_npz(grid: &[i8], meta: &LtMapGridMeta) -> MapResult<Vec<u8>> {
    let cells = checked_grid_cells(meta.rows, meta.cols, "occupancy")?;
    if grid.len() != cells {
        return Err(MapError::format("occupancy grid size does not match shape"));
    }
    Ok(write_stored_zip(&[
        ("grid.npy", make_grid_i8_npy(grid, meta.rows, meta.cols)),
        ("resolution.npy", make_scalar_f64_npy(meta.resolution)),
        ("origin.npy", make_origin_npy(meta.origin_x, meta.origin_y)),
    ]))
}

pub fn encode_esdf_npz(
    distance: &[f32],
    grad_x: &[f32],
    grad_y: &[f32],
    meta: &LtMapGridMeta,
) -> MapResult<Vec<u8>> {
    let cells = checked_grid_cells(meta.rows, meta.cols, "esdf")?;
    if distance.len() != cells || grad_x.len() != cells || grad_y.len() != cells {
        return Err(MapError::format("esdf payload size does not match shape"));
    }
    Ok(write_stored_zip(&[
        (
            "distance.npy",
            make_grid_f32_npy(distance, meta.rows, meta.cols),
        ),
        (
            "grad_x.npy",
            make_grid_f32_npy(grad_x, meta.rows, meta.cols),
        ),
        (
            "grad_y.npy",
            make_grid_f32_npy(grad_y, meta.rows, meta.cols),
        ),
        ("resolution.npy", make_scalar_f64_npy(meta.resolution)),
        ("origin.npy", make_origin_npy(meta.origin_x, meta.origin_y)),
    ]))
}

pub fn encode_traversability_npz(cost: &[f32], meta: &LtMapGridMeta) -> MapResult<Vec<u8>> {
    let cells = checked_grid_cells(meta.rows, meta.cols, "traversability")?;
    if cost.len() != cells {
        return Err(MapError::format(
            "traversability payload size does not match shape",
        ));
    }
    Ok(write_stored_zip(&[
        ("cost.npy", make_grid_f32_npy(cost, meta.rows, meta.cols)),
        ("resolution.npy", make_scalar_f64_npy(meta.resolution)),
        ("origin.npy", make_origin_npy(meta.origin_x, meta.origin_y)),
    ]))
}

// ============================================================================
// Felzenszwalb-Huttenlocher 1D/2D EDT, Signed ESDF & Traversability Fusion
// ============================================================================

struct Edt1DScratch {
    v: Vec<i32>,
    z: Vec<f64>,
}

fn distance_transform_1d_into(f: &[f32], d: &mut [f32], scratch: &mut Edt1DScratch) {
    let inf = 1e20_f32;
    let inf_half = inf * 0.5;
    let n = f.len();
    if n == 0 {
        return;
    }
    if scratch.v.len() < n {
        scratch.v.resize(n, 0);
    }
    if scratch.z.len() < n + 1 {
        scratch.z.resize(n + 1, 0.0);
    }

    let mut first = true;
    let mut k = 0usize;
    for (qi, &val) in f.iter().enumerate() {
        if !val.is_finite() || val >= inf_half {
            continue;
        }
        let q = qi as i32;
        if first {
            first = false;
            scratch.v[0] = q;
            scratch.z[0] = f64::NEG_INFINITY;
            scratch.z[1] = f64::INFINITY;
            continue;
        }
        let dq = q as f64;
        let fq = val as f64;
        let mut s;
        loop {
            let vk = scratch.v[k];
            let dvk = vk as f64;
            let fvk = f[vk as usize] as f64;
            s = (fq - fvk) / (2.0 * (dq - dvk)) + 0.5 * (dq + dvk);
            if s <= scratch.z[k] && k > 0 {
                k -= 1;
            } else {
                break;
            }
        }
        k += 1;
        scratch.v[k] = q;
        scratch.z[k] = s;
        scratch.z[k + 1] = f64::INFINITY;
    }
    if first {
        d[..n].fill(inf);
        return;
    }

    k = 0;
    let mut vk = scratch.v[0];
    let mut fvk = f[vk as usize] as f64;
    let mut next_z = scratch.z[1];
    for (q, dst) in d[..n].iter_mut().enumerate() {
        let dq = q as f64;
        while next_z < dq {
            k += 1;
            vk = scratch.v[k];
            fvk = f[vk as usize] as f64;
            next_z = scratch.z[k + 1];
        }
        let diff = (q as i32 - vk) as f64;
        *dst = (diff * diff + fvk) as f32;
    }
}

fn distance_transform_1d_binary_into(feature: &[u8], d: &mut [f32], scratch: &mut Vec<i32>) {
    let inf = 1e20_f32;
    let n = feature.len();
    if n == 0 {
        return;
    }
    if scratch.len() < n {
        scratch.resize(n, i32::MAX);
    }
    let mut last = -1i32;
    for col in 0..n {
        if feature[col] != 0 {
            last = col as i32;
            scratch[col] = 0;
        } else if last >= 0 {
            scratch[col] = (col as i32) - last;
        } else {
            scratch[col] = i32::MAX;
        }
    }
    let mut next = -1i32;
    for col in (0..n).rev() {
        let mut best = scratch[col];
        if feature[col] != 0 {
            next = col as i32;
            best = 0;
        } else if next >= 0 {
            let dist = next - (col as i32);
            if dist < best {
                best = dist;
            }
        }
        d[col] = if best == i32::MAX {
            inf
        } else {
            let df = best as f64;
            (df * df) as f32
        };
    }
}

fn transpose_blocked_f32(src: &[f32], dst: &mut [f32], src_rows: usize, src_cols: usize, workers: usize) {
    const TILE: usize = 64;
    if workers <= 1 || src_cols < TILE {
        for r0 in (0..src_rows).step_by(TILE) {
            let r1 = (r0 + TILE).min(src_rows);
            for c0 in (0..src_cols).step_by(TILE) {
                let c1 = (c0 + TILE).min(src_cols);
                for r in r0..r1 {
                    let srow = r * src_cols;
                    for c in c0..c1 {
                        dst[c * src_rows + r] = src[srow + c];
                    }
                }
            }
        }
        return;
    }
    let cols_per_worker = src_cols.div_ceil(workers);
    std::thread::scope(|s| {
        for (band, dst_chunk) in dst.chunks_mut(cols_per_worker * src_rows).enumerate() {
            let c_start = band * cols_per_worker;
            let c_len = dst_chunk.len() / src_rows;
            s.spawn(move || {
                for r0 in (0..src_rows).step_by(TILE) {
                    let r1 = (r0 + TILE).min(src_rows);
                    for lc0 in (0..c_len).step_by(TILE) {
                        let lc1 = (lc0 + TILE).min(c_len);
                        for r in r0..r1 {
                            let srow = r * src_cols + c_start;
                            for lc in lc0..lc1 {
                                dst_chunk[lc * src_rows + r] = src[srow + lc];
                            }
                        }
                    }
                }
            });
        }
    });
}

pub fn distance_transform_2d(feature: &[u8], rows: usize, cols: usize) -> MapResult<Vec<f32>> {
    if rows == 0 || cols == 0 || feature.len() != rows * cols {
        return Err(MapError::invalid_arg(
            "distanceTransform2D: invalid geometry",
        ));
    }
    let total = rows * cols;
    // Only parallelize multi-megapixel grids where OS thread spawn is amortized.
    let workers = if total >= 4_000_000 {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, 4)
    } else {
        1
    };

    // Pass 1: O(N) binary 1D EDT along rows (no parabola divisions).
    let mut temp = vec![0.0_f32; total];
    if workers <= 1 || rows < 8 {
        let mut dist_scratch = vec![i32::MAX; cols];
        for row in 0..rows {
            let row_off = row * cols;
            distance_transform_1d_binary_into(
                &feature[row_off..row_off + cols],
                &mut temp[row_off..row_off + cols],
                &mut dist_scratch,
            );
        }
    } else {
        let rows_per_worker = rows.div_ceil(workers);
        std::thread::scope(|s| {
            for (band, out_band) in temp.chunks_mut(rows_per_worker * cols).enumerate() {
                let r_start = band * rows_per_worker;
                let band_rows = out_band.len() / cols;
                s.spawn(move || {
                    let mut dist_scratch = vec![i32::MAX; cols];
                    for lr in 0..band_rows {
                        let feat_off = (r_start + lr) * cols;
                        let out_off = lr * cols;
                        distance_transform_1d_binary_into(
                            &feature[feat_off..feat_off + cols],
                            &mut out_band[out_off..out_off + cols],
                            &mut dist_scratch,
                        );
                    }
                });
            }
        });
    }

    // Cache-blocked transpose -> contiguous row-major Pass 2 -> transpose back into `temp`.
    let mut trans = vec![0.0_f32; total];
    transpose_blocked_f32(&temp, &mut trans, rows, cols, workers);
    let mut trans_out = vec![0.0_f32; total];
    if workers <= 1 || cols < 8 {
        let mut scratch = Edt1DScratch {
            v: vec![0i32; rows],
            z: vec![0.0f64; rows + 1],
        };
        for col in 0..cols {
            let off = col * rows;
            distance_transform_1d_into(
                &trans[off..off + rows],
                &mut trans_out[off..off + rows],
                &mut scratch,
            );
        }
    } else {
        let cols_per_worker = cols.div_ceil(workers);
        std::thread::scope(|s| {
            let trans_ref = &trans;
            for (band, out_band) in trans_out.chunks_mut(cols_per_worker * rows).enumerate() {
                let c_start = band * cols_per_worker;
                let band_cols = out_band.len() / rows;
                s.spawn(move || {
                    let mut scratch = Edt1DScratch {
                        v: vec![0i32; rows],
                        z: vec![0.0f64; rows + 1],
                    };
                    for lc in 0..band_cols {
                        let src_off = (c_start + lc) * rows;
                        let dst_off = lc * rows;
                        distance_transform_1d_into(
                            &trans_ref[src_off..src_off + rows],
                            &mut out_band[dst_off..dst_off + rows],
                            &mut scratch,
                        );
                    }
                });
            }
        });
    }

    transpose_blocked_f32(&trans_out, &mut temp, cols, rows, workers);
    Ok(temp)
}

pub fn occupancy_to_cost_2d(occ: &[i8]) -> Vec<f32> {
    occ.iter()
        .map(|&v| {
            let iv = v as i32;
            if iv < 0 {
                100.0_f32
            } else {
                iv.clamp(0, 100) as f32
            }
        })
        .collect()
}

pub fn compute_esdf_2d(
    occupancy_cost: &[f32],
    rows: i32,
    cols: i32,
    resolution: f64,
    obstacle_threshold: f32,
) -> MapResult<(Vec<f32>, Vec<f32>, Vec<f32>)> {
    let n = checked_grid_cells(rows, cols, "occupancy")?;
    if occupancy_cost.len() != n || !(resolution > 0.0) || !resolution.is_finite() {
        return Err(MapError::invalid_arg("computeEsdf: invalid occupancy grid"));
    }
    let r = rows as usize;
    let c = cols as usize;
    let mut obstacles = vec![0u8; n];
    let mut free_cells = vec![0u8; n];
    let mut any_obs = false;
    let mut any_free = false;
    for i in 0..n {
        let obs = occupancy_cost[i] >= obstacle_threshold;
        obstacles[i] = u8::from(obs);
        free_cells[i] = u8::from(!obs);
        any_obs = any_obs || obs;
        any_free = any_free || !obs;
    }

    let mut distance = vec![0.0_f32; n];
    let mut grad_x = vec![0.0_f32; n];
    let mut grad_y = vec![0.0_f32; n];
    if !any_obs || !any_free {
        let val = if !any_obs {
            f32::INFINITY
        } else {
            f32::NEG_INFINITY
        };
        distance.fill(val);
        return Ok((distance, grad_x, grad_y));
    }

    let dist_obs_sq = distance_transform_2d(&obstacles, r, c)?;
    let dist_free_sq = distance_transform_2d(&free_cells, r, c)?;
    let res_f32 = resolution as f32;
    for i in 0..n {
        let obs = obstacles[i] != 0;
        let cell_dist = if obs {
            dist_free_sq[i].sqrt()
        } else {
            dist_obs_sq[i].sqrt()
        };
        distance[i] = (if obs { -cell_dist } else { cell_dist }) * res_f32;
    }

    let safe_val = |row: usize, col: usize| -> f32 {
        let v = distance[row * c + col];
        if v.is_finite() {
            v
        } else {
            0.0
        }
    };
    let two_res = (2.0 * resolution) as f32;
    for row in 0..r {
        for col in 0..c {
            let idx = row * c + col;
            grad_x[idx] = if c <= 1 {
                0.0
            } else if col == 0 {
                (safe_val(row, 1) - safe_val(row, 0)) / res_f32
            } else if col == c - 1 {
                (safe_val(row, col) - safe_val(row, col - 1)) / res_f32
            } else {
                (safe_val(row, col + 1) - safe_val(row, col - 1)) / two_res
            };
            grad_y[idx] = if r <= 1 {
                0.0
            } else if row == 0 {
                (safe_val(1, col) - safe_val(0, col)) / res_f32
            } else if row == r - 1 {
                (safe_val(row, col) - safe_val(row - 1, col)) / res_f32
            } else {
                (safe_val(row + 1, col) - safe_val(row - 1, col)) / two_res
            };
        }
    }

    Ok((distance, grad_x, grad_y))
}

pub fn fuse_traversability_2d(
    costmap: &[f32],
    slope_deg: Option<&[f32]>,
    esdf_distance: Option<&[f32]>,
    terrain_risk: Option<&[f32]>,
    params: &LtMapTraversabilityParams,
) -> MapResult<Vec<f32>> {
    let n = costmap.len();
    if let Some(s) = slope_deg {
        if s.len() != n {
            return Err(MapError::invalid_arg(
                "slopeDeg: geometry does not match costmap",
            ));
        }
    }
    if let Some(e) = esdf_distance {
        if e.len() != n {
            return Err(MapError::invalid_arg(
                "esdfDistance: geometry does not match costmap",
            ));
        }
    }
    if let Some(t) = terrain_risk {
        if t.len() != n {
            return Err(MapError::invalid_arg(
                "terrainRisk: geometry does not match costmap",
            ));
        }
    }

    let mut fused = costmap.to_vec();
    let inscribed = params.inscribed;
    let lethal = params.lethal;
    let max_slope = params.max_slope_deg.max(1.0);
    let safe_dist = params.safe_distance.max(1e-3);
    let prox_cap = params.proximity_cap.clamp(0.0, 100.0);

    for i in 0..n {
        let hard = costmap[i] >= inscribed;
        if !hard {
            if let Some(slopes) = slope_deg {
                let slope = slopes[i];
                if slope.is_finite() {
                    if slope >= max_slope {
                        fused[i] = lethal;
                    } else if slope > params.soft_slope_start_deg {
                        fused[i] = fused[i].max((slope / max_slope).clamp(0.0, 0.97) * 100.0);
                    }
                }
            }
        }
        if fused[i] < inscribed {
            if let Some(esdf) = esdf_distance {
                let d = esdf[i];
                if d.is_finite() {
                    let prox = (1.0 - d / safe_dist).clamp(0.0, 1.0) * prox_cap;
                    fused[i] = fused[i].max(prox);
                }
            }
        }
        if fused[i] < inscribed {
            if let Some(risks) = terrain_risk {
                let risk = risks[i];
                if risk.is_finite() {
                    fused[i] = fused[i].max(risk.clamp(0.0, 100.0));
                }
            }
        }
        fused[i] = fused[i].clamp(0.0, 100.0);
    }
    Ok(fused)
}

pub fn encode_pgm_p5(grid: &[i8], rows: i32, cols: i32) -> MapResult<Vec<u8>> {
    let n = checked_grid_cells(rows, cols, "pgm")?;
    if grid.len() != n {
        return Err(MapError::invalid_arg("pgm grid size does not match shape"));
    }
    let header = format!("P5\n{cols} {rows}\n255\n");
    let mut out = Vec::with_capacity(header.len() + n);
    out.extend_from_slice(header.as_bytes());
    let r = rows as usize;
    let c = cols as usize;
    for row in (0..r).rev() {
        let start = row * c;
        for &val in &grid[start..start + c] {
            let pixel = match val {
                0 => 254u8,
                100 => 0u8,
                _ => 205u8,
            };
            out.push(pixel);
        }
    }
    Ok(out)
}
