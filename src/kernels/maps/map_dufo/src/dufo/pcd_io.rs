//! Field-preserving PCD reader/writer (`ascii`, `binary`, LZF `binary_compressed`) and partitioning.

use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Read, Seek, Write};
use std::path::Path;

use lingtu_map_io::common::{MapError, MapResult};
use lingtu_map_io::pcd::lzf_decompress;

use super::types::{LtMapDufoPointXyzi, BULK_READ_CHUNK_BYTES, PARTITION_OUT_BUF_BYTES};

// ============================================================================
// Field-Preserving PCD I/O (ASCII, Binary, LZF Binary_Compressed)
// ============================================================================

struct RawPcdHeader {
    lines: Vec<String>,
    fields: Vec<String>,
    sizes: Vec<usize>,
    types: Vec<u8>,
    counts: Vec<usize>,
    points: u64,
    data: String,
    payload_offset: u64,
}

impl RawPcdHeader {
    fn field_index(&self, name: &str) -> Option<usize> {
        self.fields.iter().position(|f| f == name)
    }

    fn stride(&self) -> usize {
        self.counts
            .iter()
            .zip(self.sizes.iter())
            .map(|(&c, &s)| c * s)
            .sum()
    }

    fn field_offsets(&self, binary: bool) -> Vec<usize> {
        let mut offsets = Vec::with_capacity(self.fields.len());
        let mut off = 0usize;
        for i in 0..self.fields.len() {
            offsets.push(off);
            off += self.counts[i] * if binary { self.sizes[i] } else { 1 };
        }
        offsets
    }

    fn total_ascii_scalars(&self) -> usize {
        self.counts.iter().sum()
    }
}

fn read_pcd_header(reader: &mut BufReader<File>, path: &Path) -> MapResult<RawPcdHeader> {
    let mut lines = Vec::new();
    let mut fields = Vec::new();
    let mut sizes = Vec::new();
    let mut types = Vec::new();
    let mut counts = Vec::new();
    let mut points = 0u64;
    let mut has_points = false;
    let mut data = String::new();

    let mut raw_line = Vec::new();
    loop {
        raw_line.clear();
        let n = reader
            .read_until(b'\n', &mut raw_line)
            .map_err(|e| MapError::io(format!("failed to read PCD header {}: {e}", path.display())))?;
        if n == 0 {
            break;
        }
        if raw_line.last() == Some(&b'\n') {
            raw_line.pop();
        }
        if raw_line.last() == Some(&b'\r') {
            raw_line.pop();
        }
        let line = String::from_utf8_lossy(&raw_line).into_owned();
        lines.push(line.clone());
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let parts: Vec<&str> = trimmed.split_whitespace().collect();
        if parts.is_empty() {
            continue;
        }
        match parts[0] {
            "FIELDS" => {
                fields = parts[1..].iter().map(|s| (*s).to_string()).collect();
            }
            "SIZE" => {
                sizes.clear();
                for &p in &parts[1..] {
                    let v: i64 = p.parse().map_err(|_| {
                        MapError::format(format!("unsupported PCD field metadata: {}", path.display()))
                    })?;
                    if v <= 0 {
                        return Err(MapError::format(format!(
                            "unsupported PCD field metadata: {}",
                            path.display()
                        )));
                    }
                    sizes.push(v as usize);
                }
            }
            "TYPE" => {
                types.clear();
                for &p in &parts[1..] {
                    types.push(p.as_bytes().first().copied().unwrap_or(b'F'));
                }
            }
            "COUNT" => {
                counts.clear();
                for &p in &parts[1..] {
                    let v: i64 = p.parse().map_err(|_| {
                        MapError::format(format!("unsupported PCD field metadata: {}", path.display()))
                    })?;
                    if v <= 0 {
                        return Err(MapError::format(format!(
                            "unsupported PCD field metadata: {}",
                            path.display()
                        )));
                    }
                    counts.push(v as usize);
                }
            }
            "POINTS" if parts.len() >= 2 => {
                points = parts[1].parse::<u64>().map_err(|_| {
                    MapError::format(format!("invalid PCD header: {}", path.display()))
                })?;
                has_points = true;
            }
            "DATA" if parts.len() >= 2 => {
                data = parts[1].to_string();
                break;
            }
            _ => {}
        }
    }

    if fields.is_empty() || data.is_empty() || !has_points {
        return Err(MapError::format(format!(
            "invalid PCD header: {}",
            path.display()
        )));
    }
    if sizes.is_empty() {
        sizes = vec![4; fields.len()];
    }
    if types.is_empty() {
        types = vec![b'F'; fields.len()];
    }
    if counts.is_empty() {
        counts = vec![1; fields.len()];
    }
    if sizes.len() != fields.len() || types.len() != fields.len() || counts.len() != fields.len() {
        return Err(MapError::format(format!(
            "unsupported PCD field metadata: {}",
            path.display()
        )));
    }

    let payload_offset = reader
        .stream_position()
        .map_err(|e| MapError::io(format!("failed to read PCD stream position: {e}")))?;

    let header = RawPcdHeader {
        lines,
        fields,
        sizes,
        types,
        counts,
        points,
        data,
        payload_offset,
    };

    if header.field_index("x").is_none()
        || header.field_index("y").is_none()
        || header.field_index("z").is_none()
    {
        return Err(MapError::format(format!(
            "PCD is missing x/y/z fields: {}",
            path.display()
        )));
    }
    for i in 0..header.fields.len() {
        let sz = header.sizes[i];
        let ty = header.types[i];
        let valid = (ty == b'F' && (sz == 4 || sz == 8))
            || ((ty == b'I' || ty == b'U') && matches!(sz, 1 | 2 | 4 | 8));
        if header.counts[i] == 0 || !valid {
            return Err(MapError::format(format!(
                "unsupported PCD field metadata: {}",
                path.display()
            )));
        }
    }
    for name in ["x", "y", "z", "intensity"] {
        if let Some(idx) = header.field_index(name) {
            if header.counts[idx] != 1 {
                return Err(MapError::format(format!(
                    "PCD geometry and intensity fields require COUNT 1: {}",
                    path.display()
                )));
            }
        }
    }
    if header.data != "ascii" && header.data != "binary" && header.data != "binary_compressed" {
        return Err(MapError::format(format!(
            "unsupported PCD DATA mode: {}",
            header.data
        )));
    }
    if header.data == "binary" {
        let file_len = reader
            .get_ref()
            .metadata()
            .map_err(|e| MapError::io(format!("failed to stat PCD {}: {e}", path.display())))?
            .len();
        let stride = header.stride() as u64;
        let expected = header
            .points
            .checked_mul(stride)
            .ok_or_else(|| {
                MapError::format(format!(
                    "truncated or inconsistent binary PCD point data: {}",
                    path.display()
                ))
            })?;
        let remaining = file_len.saturating_sub(header.payload_offset);
        if file_len < header.payload_offset || remaining != expected {
            return Err(MapError::format(format!(
                "truncated or inconsistent binary PCD point data: {}",
                path.display()
            )));
        }
    }
    Ok(header)
}

#[inline(always)]
fn read_le_f32(buf: &[u8], off: usize) -> f32 {
    f32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
}

#[inline]
fn read_scalar_f32(row: &[u8], header: &RawPcdHeader, offsets: &[usize], idx: usize) -> MapResult<f32> {
    let off = offsets[idx];
    let sz = header.sizes[idx];
    let ty = header.types[idx];
    let v = match (ty, sz) {
        (b'F', 4) => f32::from_le_bytes([row[off], row[off + 1], row[off + 2], row[off + 3]]),
        (b'F', 8) => f64::from_le_bytes([
            row[off],
            row[off + 1],
            row[off + 2],
            row[off + 3],
            row[off + 4],
            row[off + 5],
            row[off + 6],
            row[off + 7],
        ]) as f32,
        (b'U', 1) => row[off] as f32,
        (b'U', 2) => u16::from_le_bytes([row[off], row[off + 1]]) as f32,
        (b'U', 4) => u32::from_le_bytes([row[off], row[off + 1], row[off + 2], row[off + 3]]) as f32,
        (b'U', 8) => u64::from_le_bytes([
            row[off],
            row[off + 1],
            row[off + 2],
            row[off + 3],
            row[off + 4],
            row[off + 5],
            row[off + 6],
            row[off + 7],
        ]) as f32,
        (b'I', 1) => (row[off] as i8) as f32,
        (b'I', 2) => i16::from_le_bytes([row[off], row[off + 1]]) as f32,
        (b'I', 4) => i32::from_le_bytes([row[off], row[off + 1], row[off + 2], row[off + 3]]) as f32,
        (b'I', 8) => i64::from_le_bytes([
            row[off],
            row[off + 1],
            row[off + 2],
            row[off + 3],
            row[off + 4],
            row[off + 5],
            row[off + 6],
            row[off + 7],
        ]) as f32,
        _ => {
            return Err(MapError::format(format!(
                "unsupported PCD scalar field: {}",
                header.fields[idx]
            )));
        }
    };
    Ok(v)
}

fn read_ascii_row<R: BufRead>(
    reader: &mut R,
    expected_scalars: usize,
    path: &Path,
    line_buf: &mut String,
) -> MapResult<bool> {
    loop {
        line_buf.clear();
        let n = reader
            .read_line(line_buf)
            .map_err(|e| MapError::io(format!("failed to read ASCII PCD {}: {e}", path.display())))?;
        if n == 0 {
            return Ok(false);
        }
        if line_buf.ends_with('\n') {
            line_buf.pop();
        }
        if line_buf.ends_with('\r') {
            line_buf.pop();
        }
        let cleaned = line_buf.trim();
        if cleaned.is_empty() || cleaned.starts_with('#') {
            continue;
        }
        let count = line_buf.split_whitespace().count();
        if count != expected_scalars {
            return Err(MapError::format(format!(
                "inconsistent ASCII PCD point data: {}",
                path.display()
            )));
        }
        return Ok(true);
    }
}

fn decompress_pcd_payload<R: Read>(
    reader: &mut R,
    header: &RawPcdHeader,
    path: &Path,
) -> MapResult<Vec<u8>> {
    let mut size_buf = [0u8; 8];
    reader.read_exact(&mut size_buf).map_err(|_| {
        MapError::format(format!(
            "truncated binary_compressed PCD header: {}",
            path.display()
        ))
    })?;
    let comp_size = u32::from_le_bytes([size_buf[0], size_buf[1], size_buf[2], size_buf[3]]) as usize;
    let uncomp_size =
        u32::from_le_bytes([size_buf[4], size_buf[5], size_buf[6], size_buf[7]]) as u64;
    let expected = header
        .points
        .checked_mul(header.stride() as u64)
        .ok_or_else(|| {
            MapError::format(format!(
                "truncated or inconsistent binary_compressed PCD point data: {}",
                path.display()
            ))
        })?;
    if uncomp_size != expected {
        return Err(MapError::format(format!(
            "truncated or inconsistent binary_compressed PCD point data: {}",
            path.display()
        )));
    }
    let mut compressed = vec![0u8; comp_size];
    reader.read_exact(&mut compressed).map_err(|_| {
        MapError::format(format!(
            "truncated binary_compressed PCD payload: {}",
            path.display()
        ))
    })?;
    lzf_decompress(&compressed, uncomp_size as usize).ok_or_else(|| {
        MapError::format(format!(
            "corrupt LZF binary_compressed PCD payload: {}",
            path.display()
        ))
    })
}

pub fn read_pcd_xyzi(path: &Path) -> MapResult<Vec<LtMapDufoPointXyzi>> {
    let file =
        File::open(path).map_err(|_| MapError::io(format!("failed to open PCD: {}", path.display())))?;
    let mut reader = BufReader::with_capacity(256 * 1024, file);
    let header = read_pcd_header(&mut reader, path)?;
    let x_idx = header.field_index("x").unwrap();
    let y_idx = header.field_index("y").unwrap();
    let z_idx = header.field_index("z").unwrap();
    let i_idx = header.field_index("intensity");
    let count = usize::try_from(header.points)
        .map_err(|_| MapError::overflow("PCD point count exceeds addressable memory"))?;

    let mut points = Vec::with_capacity(count);

    if header.data == "ascii" {
        let offsets = header.field_offsets(false);
        let expected_scalars = header.total_ascii_scalars();
        let x_col = offsets[x_idx];
        let y_col = offsets[y_idx];
        let z_col = offsets[z_idx];
        let i_col = i_idx.map(|idx| offsets[idx]);
        let mut line = String::new();
        while read_ascii_row(&mut reader, expected_scalars, path, &mut line)? {
            let mut vals = line.split_whitespace();
            let mut x = 0.0_f32;
            let mut y = 0.0_f32;
            let mut z = 0.0_f32;
            let mut intensity = 1.0_f32;
            for col in 0..expected_scalars {
                let tok = vals.next().unwrap();
                if col == x_col {
                    x = tok.parse::<f32>().map_err(|_| {
                        MapError::format(format!("invalid ASCII float in {}", path.display()))
                    })?;
                } else if col == y_col {
                    y = tok.parse::<f32>().map_err(|_| {
                        MapError::format(format!("invalid ASCII float in {}", path.display()))
                    })?;
                } else if col == z_col {
                    z = tok.parse::<f32>().map_err(|_| {
                        MapError::format(format!("invalid ASCII float in {}", path.display()))
                    })?;
                } else if i_col == Some(col) {
                    intensity = tok.parse::<f32>().map_err(|_| {
                        MapError::format(format!("invalid ASCII float in {}", path.display()))
                    })?;
                }
            }
            points.push(LtMapDufoPointXyzi { x, y, z, intensity });
        }
        if points.len() as u64 != header.points {
            return Err(MapError::format(format!(
                "truncated or inconsistent ASCII PCD point data: {}",
                path.display()
            )));
        }
        return Ok(points);
    }

    if count == 0 {
        return Ok(points);
    }

    let stride = header.stride();
    let offsets = header.field_offsets(true);
    let is_f32 = |idx: usize| header.types[idx] == b'F' && header.sizes[idx] == 4 && header.counts[idx] == 1;

    if header.data == "binary_compressed" {
        let data = decompress_pcd_payload(&mut reader, &header, path)?;
        // PCL binary_compressed stores fields in planar (column-major) order.
        let mut field_bases = Vec::with_capacity(header.fields.len());
        let mut base = 0usize;
        for idx in 0..header.fields.len() {
            field_bases.push(base);
            base += count * header.counts[idx] * header.sizes[idx];
        }
        let mut row_tmp = vec![0u8; stride];
        let f32_geom =
            is_f32(x_idx) && is_f32(y_idx) && is_f32(z_idx) && i_idx.map_or(true, is_f32);
        if f32_geom {
            let xb = field_bases[x_idx];
            let yb = field_bases[y_idx];
            let zb = field_bases[z_idx];
            let ib = i_idx.map(|idx| field_bases[idx]);
            for i in 0..count {
                let off = i * 4;
                points.push(LtMapDufoPointXyzi {
                    x: read_le_f32(&data, xb + off),
                    y: read_le_f32(&data, yb + off),
                    z: read_le_f32(&data, zb + off),
                    intensity: ib.map_or(1.0_f32, |b| read_le_f32(&data, b + off)),
                });
            }
        } else {
            for i in 0..count {
                for f in 0..header.fields.len() {
                    let fsz = header.counts[f] * header.sizes[f];
                    let src_off = field_bases[f] + i * fsz;
                    row_tmp[offsets[f]..offsets[f] + fsz]
                        .copy_from_slice(&data[src_off..src_off + fsz]);
                }
                points.push(LtMapDufoPointXyzi {
                    x: read_scalar_f32(&row_tmp, &header, &offsets, x_idx)?,
                    y: read_scalar_f32(&row_tmp, &header, &offsets, y_idx)?,
                    z: read_scalar_f32(&row_tmp, &header, &offsets, z_idx)?,
                    intensity: match i_idx {
                        Some(idx) => read_scalar_f32(&row_tmp, &header, &offsets, idx)?,
                        None => 1.0_f32,
                    },
                });
            }
        }
        return Ok(points);
    }

    // `DATA binary` bulk-buffered reader.
    let f32_geom = is_f32(x_idx) && is_f32(y_idx) && is_f32(z_idx) && i_idx.map_or(true, is_f32);
    let x_off = offsets[x_idx];
    let y_off = offsets[y_idx];
    let z_off = offsets[z_idx];
    let i_off = i_idx.map(|idx| offsets[idx]);

    let chunk_points = (BULK_READ_CHUNK_BYTES / stride).max(1);
    let mut chunk_buf = vec![0u8; count.min(chunk_points) * stride];
    let mut remaining = count;

    while remaining > 0 {
        let batch = remaining.min(chunk_points);
        let bytes = batch * stride;
        reader.read_exact(&mut chunk_buf[..bytes]).map_err(|_| {
            MapError::format(format!("truncated PCD point data: {}", path.display()))
        })?;
        if f32_geom {
            if let Some(ioff) = i_off {
                for row in chunk_buf[..bytes].chunks_exact(stride) {
                    points.push(LtMapDufoPointXyzi {
                        x: read_le_f32(row, x_off),
                        y: read_le_f32(row, y_off),
                        z: read_le_f32(row, z_off),
                        intensity: read_le_f32(row, ioff),
                    });
                }
            } else {
                for row in chunk_buf[..bytes].chunks_exact(stride) {
                    points.push(LtMapDufoPointXyzi {
                        x: read_le_f32(row, x_off),
                        y: read_le_f32(row, y_off),
                        z: read_le_f32(row, z_off),
                        intensity: 1.0_f32,
                    });
                }
            }
        } else {
            for row in chunk_buf[..bytes].chunks_exact(stride) {
                points.push(LtMapDufoPointXyzi {
                    x: read_scalar_f32(row, &header, &offsets, x_idx)?,
                    y: read_scalar_f32(row, &header, &offsets, y_idx)?,
                    z: read_scalar_f32(row, &header, &offsets, z_idx)?,
                    intensity: match i_idx {
                        Some(idx) => read_scalar_f32(row, &header, &offsets, idx)?,
                        None => 1.0_f32,
                    },
                });
            }
        }
        remaining -= batch;
    }

    Ok(points)
}

pub fn write_pcd_xyzi(path: &Path, points: &[LtMapDufoPointXyzi]) -> MapResult<()> {
    let file = File::create(path)
        .map_err(|_| MapError::io(format!("failed to write PCD: {}", path.display())))?;
    let mut out = BufWriter::with_capacity(PARTITION_OUT_BUF_BYTES, file);
    let header = format!(
        "# .PCD v0.7 - Point Cloud Data file format\n\
         VERSION 0.7\n\
         FIELDS x y z intensity\n\
         SIZE 4 4 4 4\n\
         TYPE F F F F\n\
         COUNT 1 1 1 1\n\
         WIDTH {}\n\
         HEIGHT 1\n\
         VIEWPOINT 0 0 0 1 0 0 0\n\
         POINTS {}\n\
         DATA binary\n",
        points.len(),
        points.len()
    );
    out.write_all(header.as_bytes())
        .map_err(|_| MapError::io(format!("failed to write PCD: {}", path.display())))?;
    let mut buf = Vec::with_capacity(points.len().min(65_536) * 16);
    for chunk in points.chunks(65_536) {
        buf.clear();
        for p in chunk {
            buf.extend_from_slice(&p.x.to_le_bytes());
            buf.extend_from_slice(&p.y.to_le_bytes());
            buf.extend_from_slice(&p.z.to_le_bytes());
            buf.extend_from_slice(&p.intensity.to_le_bytes());
        }
        out.write_all(&buf)
            .map_err(|_| MapError::io(format!("failed to finish PCD output: {}", path.display())))?;
    }
    out.flush()
        .map_err(|_| MapError::io(format!("failed to finish PCD output: {}", path.display())))?;
    Ok(())
}

fn write_partition_header<W: Write>(
    out: &mut W,
    header: &RawPcdHeader,
    points: u64,
    force_binary: bool,
) -> MapResult<()> {
    let mut has_width = false;
    let mut has_height = false;
    for line in &header.lines {
        let key = line.split_whitespace().next().unwrap_or("");
        match key {
            "WIDTH" => {
                writeln!(out, "WIDTH {points}")
                    .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                has_width = true;
            }
            "HEIGHT" => {
                writeln!(out, "HEIGHT 1")
                    .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                has_height = true;
            }
            "POINTS" => {
                writeln!(out, "POINTS {points}")
                    .map_err(|_| MapError::io("failed to write PCD partition header"))?;
            }
            "DATA" => {
                if !has_width {
                    writeln!(out, "WIDTH {points}")
                        .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                }
                if !has_height {
                    writeln!(out, "HEIGHT 1")
                        .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                }
                if force_binary {
                    writeln!(out, "DATA binary")
                        .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                } else {
                    writeln!(out, "{line}")
                        .map_err(|_| MapError::io("failed to write PCD partition header"))?;
                }
            }
            _ => {
                writeln!(out, "{line}")
                    .map_err(|_| MapError::io("failed to write PCD partition header"))?;
            }
        }
    }
    Ok(())
}

pub fn partition_pcd(
    source: &Path,
    clean: &Path,
    removed: &Path,
    remove_mask: &[u8],
) -> MapResult<()> {
    let file = File::open(source)
        .map_err(|_| MapError::io(format!("failed to open PCD: {}", source.display())))?;
    let mut reader = BufReader::with_capacity(256 * 1024, file);
    let header = read_pcd_header(&mut reader, source)?;

    if remove_mask.len() as u64 != header.points || !remove_mask.iter().all(|&v| v <= 1) {
        return Err(MapError::invalid_arg(
            "PCD partition mask must contain one 0/1 entry per source point",
        ));
    }

    let removed_count = remove_mask.iter().filter(|&&v| v == 1).count() as u64;
    let clean_file = File::create(clean)
        .map_err(|_| MapError::io("failed to open PCD partition outputs"))?;
    let removed_file = File::create(removed)
        .map_err(|_| MapError::io("failed to open PCD partition outputs"))?;
    let mut clean_out = BufWriter::with_capacity(PARTITION_OUT_BUF_BYTES, clean_file);
    let mut removed_out = BufWriter::with_capacity(PARTITION_OUT_BUF_BYTES, removed_file);

    let force_binary = header.data == "binary_compressed";
    write_partition_header(
        &mut clean_out,
        &header,
        header.points - removed_count,
        force_binary,
    )?;
    write_partition_header(&mut removed_out, &header, removed_count, force_binary)?;

    if header.data == "binary" {
        let stride = header.stride();
        let total = remove_mask.len();
        if total > 0 {
            let chunk_points = (BULK_READ_CHUNK_BYTES / stride).max(1);
            let mut in_buf = vec![0u8; total.min(chunk_points) * stride];
            let mut offset = 0usize;
            while offset < total {
                let batch = (total - offset).min(chunk_points);
                let bytes = batch * stride;
                reader.read_exact(&mut in_buf[..bytes]).map_err(|_| {
                    MapError::format(format!("truncated PCD point data: {}", source.display()))
                })?;
                let mut j = 0usize;
                while j < batch {
                    let flag = remove_mask[offset + j];
                    let mut run_end = j + 1;
                    while run_end < batch && remove_mask[offset + run_end] == flag {
                        run_end += 1;
                    }
                    let slice = &in_buf[j * stride..run_end * stride];
                    if flag != 0 {
                        removed_out.write_all(slice).map_err(|_| {
                            MapError::io("failed to finish PCD partition outputs")
                        })?;
                    } else {
                        clean_out.write_all(slice).map_err(|_| {
                            MapError::io("failed to finish PCD partition outputs")
                        })?;
                    }
                    j = run_end;
                }
                offset += batch;
            }
        }
    } else if header.data == "binary_compressed" {
        let data = decompress_pcd_payload(&mut reader, &header, source)?;
        let count = remove_mask.len();
        let stride = header.stride();
        let offsets = header.field_offsets(true);
        let mut field_bases = Vec::with_capacity(header.fields.len());
        let mut base = 0usize;
        for f in 0..header.fields.len() {
            field_bases.push(base);
            base += count * header.counts[f] * header.sizes[f];
        }
        let mut row = vec![0u8; stride];
        for (i, &flag) in remove_mask.iter().enumerate() {
            for f in 0..header.fields.len() {
                let fsz = header.counts[f] * header.sizes[f];
                let src_off = field_bases[f] + i * fsz;
                row[offsets[f]..offsets[f] + fsz].copy_from_slice(&data[src_off..src_off + fsz]);
            }
            if flag != 0 {
                removed_out
                    .write_all(&row)
                    .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
            } else {
                clean_out
                    .write_all(&row)
                    .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
            }
        }
    } else {
        let expected_scalars = header.total_ascii_scalars();
        let mut line = String::new();
        for &flag in remove_mask {
            if !read_ascii_row(&mut reader, expected_scalars, source, &mut line)? {
                return Err(MapError::format(format!(
                    "truncated ASCII PCD point data: {}",
                    source.display()
                )));
            }
            let target = if flag != 0 {
                &mut removed_out
            } else {
                &mut clean_out
            };
            writeln!(target, "{line}")
                .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
        }
        if read_ascii_row(&mut reader, expected_scalars, source, &mut line)? {
            return Err(MapError::format(format!(
                "inconsistent ASCII PCD point count: {}",
                source.display()
            )));
        }
    }

    clean_out
        .flush()
        .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
    removed_out
        .flush()
        .map_err(|_| MapError::io("failed to finish PCD partition outputs"))?;
    Ok(())
}
