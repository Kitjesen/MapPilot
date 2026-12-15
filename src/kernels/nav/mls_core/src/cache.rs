//! Compact versioned binary cache for prepared [`PlannerState`] artifacts.
//!
//! Uses only `std` I/O and O(1) header metadata keys (no point-cloud content
//! hashing). On cache hit, restores flat arrays directly and eagerly populates
//! both `query_surface` and `geometry_index` so the first query has zero cold
//! spike.

use std::cmp::Ordering;
use std::fs::{self, File};
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering as AtomicOrdering};
use std::sync::{Arc, OnceLock};

use crate::fast_grid::{fast_set_with_capacity, ColumnGrid};
use crate::{
    edges, query, route_check, Edge, GraphConfig, LtMlsPoint, MetricBounds, Node, PlannerArtifact,
    PlannerState, SurfaceCell, SurfaceConfig, SurfaceGraph, SurfaceMap, LT_MLS_ABI_VERSION,
};

const MAGIC: &[u8; 5] = b"LTMLS";
const FORMAT_VERSION: u32 = 5;
const ENDIAN_MARKER: u32 = 0x0102_0304;
const MAX_META_STR_LEN: usize = 4096;
const MAX_PROFILE_LEN: usize = 256;

static NEXT_TEMP_SEQ: AtomicU64 = AtomicU64::new(0);

/// O(1) cache key checked against the binary file header before loading payload.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CacheMeta<'a> {
    pub map_id: &'a str,
    pub content_epoch: i64,
    pub frame_id: &'a str,
    pub source_file_size: u64,
    pub source_mtime_ns: i64,
    pub profile: &'a [f64],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CacheError {
    NotFound,
    Mismatch,
    Corrupt,
    Io,
}

impl From<std::io::Error> for CacheError {
    fn from(err: std::io::Error) -> Self {
        match err.kind() {
            std::io::ErrorKind::NotFound => Self::NotFound,
            std::io::ErrorKind::UnexpectedEof => Self::Corrupt,
            _ => Self::Io,
        }
    }
}

fn merge_sorted_unique(a: &[SurfaceCell], b: &[SurfaceCell]) -> Vec<SurfaceCell> {
    let mut out = Vec::with_capacity(a.len() + b.len());
    let (mut i, mut j) = (0usize, 0usize);
    while i < a.len() && j < b.len() {
        match a[i].cmp(&b[j]) {
            Ordering::Less => {
                out.push(a[i]);
                i += 1;
            }
            Ordering::Greater => {
                out.push(b[j]);
                j += 1;
            }
            Ordering::Equal => {
                out.push(a[i]);
                i += 1;
                j += 1;
            }
        }
    }
    out.extend_from_slice(&a[i..]);
    out.extend_from_slice(&b[j..]);
    out
}

fn write_u8(w: &mut impl Write, v: u8) -> std::io::Result<()> {
    w.write_all(&[v])
}

fn write_i32(w: &mut impl Write, v: i32) -> std::io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

fn write_u32(w: &mut impl Write, v: u32) -> std::io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

fn write_i64(w: &mut impl Write, v: i64) -> std::io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

fn write_u64(w: &mut impl Write, v: u64) -> std::io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

fn write_f32(w: &mut impl Write, v: f32) -> std::io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

fn write_f64(w: &mut impl Write, v: f64) -> std::io::Result<()> {
    w.write_all(&v.to_le_bytes())
}

fn write_str(w: &mut impl Write, s: &str) -> Result<(), CacheError> {
    let len = u32::try_from(s.len()).map_err(|_| CacheError::Corrupt)?;
    write_u32(w, len)?;
    w.write_all(s.as_bytes())?;
    Ok(())
}

const WRITE_CHUNK_BYTES: usize = 64 * 1024;

fn write_cells(w: &mut impl Write, cells: &[SurfaceCell], buf: &mut Vec<u8>) -> std::io::Result<()> {
    write_u64(w, cells.len() as u64)?;
    buf.clear();
    for cell in cells {
        buf.extend_from_slice(&cell.x.to_le_bytes());
        buf.extend_from_slice(&cell.y.to_le_bytes());
        buf.extend_from_slice(&cell.z.to_le_bytes());
        if buf.len() >= WRITE_CHUNK_BYTES {
            w.write_all(buf)?;
            buf.clear();
        }
    }
    if !buf.is_empty() {
        w.write_all(buf)?;
        buf.clear();
    }
    Ok(())
}

fn write_f32_slice(w: &mut impl Write, vals: &[f32], buf: &mut Vec<u8>) -> std::io::Result<()> {
    write_u64(w, vals.len() as u64)?;
    buf.clear();
    for &v in vals {
        buf.extend_from_slice(&v.to_le_bytes());
        if buf.len() >= WRITE_CHUNK_BYTES {
            w.write_all(buf)?;
            buf.clear();
        }
    }
    if !buf.is_empty() {
        w.write_all(buf)?;
        buf.clear();
    }
    Ok(())
}

fn temp_sibling_path(target: &Path) -> PathBuf {
    let parent = target.parent().unwrap_or_else(|| Path::new("."));
    let stem = target
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("mls_cache");
    let seq = NEXT_TEMP_SEQ.fetch_add(1, AtomicOrdering::Relaxed);
    parent.join(format!(".{stem}.tmp-{}-{seq}", std::process::id()))
}

fn write_state_payload(
    w: &mut impl Write,
    state: &PlannerState,
    revision: u64,
    meta: &CacheMeta<'_>,
) -> Result<(), CacheError> {
    // Header.
    w.write_all(MAGIC)?;
    write_u32(w, FORMAT_VERSION)?;
    write_u32(w, ENDIAN_MARKER)?;
    write_u32(w, LT_MLS_ABI_VERSION)?;
    write_str(w, meta.map_id)?;
    write_i64(w, meta.content_epoch)?;
    write_str(w, meta.frame_id)?;
    write_u64(w, meta.source_file_size)?;
    write_i64(w, meta.source_mtime_ns)?;
    let profile_len = u32::try_from(meta.profile.len()).map_err(|_| CacheError::Corrupt)?;
    write_u32(w, profile_len)?;
    for &v in meta.profile {
        write_f64(w, v)?;
    }

    // Scalar metadata.
    match state.resolution {
        Some(res) => {
            write_u8(w, 1)?;
            write_f64(w, res)?;
        }
        None => {
            write_u8(w, 0)?;
            write_f64(w, 0.0)?;
        }
    }
    match state.bounds {
        Some(b) => {
            write_u8(w, 1)?;
            write_f64(w, b.min.x)?;
            write_f64(w, b.min.y)?;
            write_f64(w, b.min.z)?;
            write_f64(w, b.max.x)?;
            write_f64(w, b.max.y)?;
            write_f64(w, b.max.z)?;
        }
        None => {
            write_u8(w, 0)?;
            for _ in 0..6 {
                write_f64(w, 0.0)?;
            }
        }
    }

    let sc = state.surface_config;
    write_i32(w, sc.clearance_cells)?;
    write_u32(w, sc.closing_passes)?;
    write_f32(w, sc.closing_radius_cells)?;

    let gc = state.graph_config;
    write_i32(w, gc.node_spacing_cells)?;
    write_i32(w, gc.max_link_cells)?;
    write_i32(w, gc.wall_clearance_cells)?;
    write_i32(w, gc.wall_buffer_cells)?;
    write_f32(w, gc.wall_buffer_weight)?;
    write_f32(w, gc.step_penalty_weight)?;
    write_f32(w, gc.max_slope)?;
    write_i32(w, gc.max_step_cells)?;
    write_i32(w, gc.horizontal_hop_cells)?;

    write_u64(w, revision)?;
    write_u8(w, u8::from(state.surface_source))?;
    write_f32(w, state.metric_step_limit_m)?;

    // Flat arrays streamed in 64 KB chunks to avoid per-element write_all overhead.
    let surface = &state.artifact.surface;
    let graph = &state.artifact.graph;
    let mut chunk_buf = Vec::with_capacity(WRITE_CHUNK_BYTES + 64);
    write_cells(w, &state.occupied, &mut chunk_buf)?;
    write_f32_slice(w, &state.occupied_z, &mut chunk_buf)?;
    write_cells(w, &surface.observed, &mut chunk_buf)?;
    write_cells(w, &surface.inferred, &mut chunk_buf)?;

    write_u64(w, graph.nodes.len() as u64)?;
    chunk_buf.clear();
    for node in &graph.nodes {
        chunk_buf.extend_from_slice(&node.id.to_le_bytes());
        chunk_buf.extend_from_slice(&node.cell.x.to_le_bytes());
        chunk_buf.extend_from_slice(&node.cell.y.to_le_bytes());
        chunk_buf.extend_from_slice(&node.cell.z.to_le_bytes());
        if chunk_buf.len() >= WRITE_CHUNK_BYTES {
            w.write_all(&chunk_buf)?;
            chunk_buf.clear();
        }
    }
    if !chunk_buf.is_empty() {
        w.write_all(&chunk_buf)?;
        chunk_buf.clear();
    }

    write_u64(w, graph.edges.len() as u64)?;
    let mut total_corridor: u64 = 0;
    for edge in &graph.edges {
        let len = u64::from(edge.corridor_len);
        chunk_buf.extend_from_slice(&edge.a.to_le_bytes());
        chunk_buf.extend_from_slice(&edge.b.to_le_bytes());
        chunk_buf.extend_from_slice(&edge.cost.to_le_bytes());
        chunk_buf.extend_from_slice(&total_corridor.to_le_bytes());
        chunk_buf.extend_from_slice(&len.to_le_bytes());
        if chunk_buf.len() >= WRITE_CHUNK_BYTES {
            w.write_all(&chunk_buf)?;
            chunk_buf.clear();
        }
        total_corridor = total_corridor.checked_add(len).ok_or(CacheError::Corrupt)?;
    }
    if !chunk_buf.is_empty() {
        w.write_all(&chunk_buf)?;
        chunk_buf.clear();
    }

    write_u64(w, total_corridor)?;
    for edge in &graph.edges {
        for cell in graph.edge_corridor(edge) {
            chunk_buf.extend_from_slice(&cell.x.to_le_bytes());
            chunk_buf.extend_from_slice(&cell.y.to_le_bytes());
            chunk_buf.extend_from_slice(&cell.z.to_le_bytes());
            if chunk_buf.len() >= WRITE_CHUNK_BYTES {
                w.write_all(&chunk_buf)?;
                chunk_buf.clear();
            }
        }
    }
    if !chunk_buf.is_empty() {
        w.write_all(&chunk_buf)?;
        chunk_buf.clear();
    }

    let qs = state
        .query_surface
        .get_or_init(|| query::Surface::new(state));
    let merged_cells;
    let all_cells: &[SurfaceCell] = if surface.inferred.is_empty() {
        surface.observed.as_slice()
    } else if surface.observed.is_empty() {
        surface.inferred.as_slice()
    } else {
        merged_cells = merge_sorted_unique(&surface.observed, &surface.inferred);
        merged_cells.as_slice()
    };
    let direct_order = qs.cells_slice() == all_cells;
    if direct_order {
        write_f32_slice(w, qs.wall_slice(), &mut chunk_buf)?;
        if let Some(sz) = qs.surface_z() {
            write_f32_slice(w, sz, &mut chunk_buf)?;
        } else {
            write_u64(w, 0)?;
        }
    } else {
        write_u64(w, all_cells.len() as u64)?;
        for cell in all_cells {
            let val = qs.wall_dist(*cell).unwrap_or(0.0);
            chunk_buf.extend_from_slice(&val.to_le_bytes());
            if chunk_buf.len() >= WRITE_CHUNK_BYTES {
                w.write_all(&chunk_buf)?;
                chunk_buf.clear();
            }
        }
        if !chunk_buf.is_empty() {
            w.write_all(&chunk_buf)?;
            chunk_buf.clear();
        }
        if qs.surface_z().is_some() {
            let res = state.resolution.unwrap_or(0.20);
            write_u64(w, all_cells.len() as u64)?;
            for cell in all_cells {
                let z = qs
                    .surface_z_for_cell(*cell)
                    .unwrap_or(((cell.z as f64 + 1.0) * res) as f32);
                chunk_buf.extend_from_slice(&z.to_le_bytes());
                if chunk_buf.len() >= WRITE_CHUNK_BYTES {
                    w.write_all(&chunk_buf)?;
                    chunk_buf.clear();
                }
            }
            if !chunk_buf.is_empty() {
                w.write_all(&chunk_buf)?;
                chunk_buf.clear();
            }
        } else {
            write_u64(w, 0)?;
        }
    }

    Ok(())
}

/// Atomically persist `state` and `revision` with its O(1) `meta` header.
pub(crate) fn save_to_file(
    state: &PlannerState,
    revision: u64,
    path: &Path,
    meta: &CacheMeta<'_>,
) -> Result<(), CacheError> {
    if meta.map_id.len() > MAX_META_STR_LEN
        || meta.frame_id.len() > MAX_META_STR_LEN
        || meta.profile.len() > MAX_PROFILE_LEN
        || meta.profile.iter().any(|v| v.is_nan())
    {
        return Err(CacheError::Corrupt);
    }
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)?;
        }
    }
    let temp = temp_sibling_path(path);
    let write_res = (|| -> Result<(), CacheError> {
        let file = File::create(&temp)?;
        let mut writer = BufWriter::with_capacity(256 * 1024, file);
        write_state_payload(&mut writer, state, revision, meta)?;
        writer.flush()?;
        Ok(())
    })();
    if let Err(err) = write_res {
        let _ = fs::remove_file(&temp);
        return Err(err);
    }
    if let Err(err) = fs::rename(&temp, path) {
        let _ = fs::remove_file(&temp);
        return Err(err.into());
    }
    Ok(())
}

fn read_exact_array<const N: usize>(r: &mut (impl Read + ?Sized)) -> Result<[u8; N], CacheError> {
    let mut buf = [0u8; N];
    r.read_exact(&mut buf)?;
    Ok(buf)
}

fn read_header_and_check(
    r: &mut impl Read,
    expected: &CacheMeta<'_>,
) -> Result<(), CacheError> {
    let magic = read_exact_array::<5>(r)?;
    if &magic != MAGIC {
        return Err(CacheError::Mismatch);
    }
    let format_version = u32::from_le_bytes(read_exact_array::<4>(r)?);
    if format_version != FORMAT_VERSION {
        return Err(CacheError::Mismatch);
    }
    let endian = u32::from_le_bytes(read_exact_array::<4>(r)?);
    if endian != ENDIAN_MARKER {
        return Err(CacheError::Mismatch);
    }
    let abi_version = u32::from_le_bytes(read_exact_array::<4>(r)?);
    if abi_version != LT_MLS_ABI_VERSION {
        return Err(CacheError::Mismatch);
    }

    let read_str_checked = |r: &mut dyn Read| -> Result<String, CacheError> {
        let len = u32::from_le_bytes(read_exact_array::<4>(&mut *r)?) as usize;
        if len > MAX_META_STR_LEN {
            return Err(CacheError::Corrupt);
        }
        let mut buf = vec![0u8; len];
        r.read_exact(&mut buf)?;
        String::from_utf8(buf).map_err(|_| CacheError::Corrupt)
    };

    let map_id = read_str_checked(r)?;
    let content_epoch = i64::from_le_bytes(read_exact_array::<8>(r)?);
    let frame_id = read_str_checked(r)?;
    let source_file_size = u64::from_le_bytes(read_exact_array::<8>(r)?);
    let source_mtime_ns = i64::from_le_bytes(read_exact_array::<8>(r)?);
    let profile_len = u32::from_le_bytes(read_exact_array::<4>(r)?) as usize;
    if profile_len > MAX_PROFILE_LEN {
        return Err(CacheError::Corrupt);
    }
    if map_id != expected.map_id
        || content_epoch != expected.content_epoch
        || frame_id != expected.frame_id
        || source_file_size != expected.source_file_size
        || source_mtime_ns != expected.source_mtime_ns
        || profile_len != expected.profile.len()
    {
        return Err(CacheError::Mismatch);
    }
    for &exp_val in expected.profile {
        let val = f64::from_le_bytes(read_exact_array::<8>(r)?);
        if val != exp_val {
            return Err(CacheError::Mismatch);
        }
    }
    Ok(())
}

struct SliceReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> SliceReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    #[inline]
    fn remaining(&self) -> usize {
        self.data.len() - self.pos
    }

    #[inline]
    fn take(&mut self, n: usize) -> Result<&'a [u8], CacheError> {
        if n > self.remaining() {
            return Err(CacheError::Corrupt);
        }
        let slice = &self.data[self.pos..self.pos + n];
        self.pos += n;
        Ok(slice)
    }

    fn u8(&mut self) -> Result<u8, CacheError> {
        Ok(self.take(1)?[0])
    }

    fn i32(&mut self) -> Result<i32, CacheError> {
        Ok(i32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn u32(&mut self) -> Result<u32, CacheError> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn u64(&mut self) -> Result<u64, CacheError> {
        Ok(u64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    fn f32(&mut self) -> Result<f32, CacheError> {
        Ok(f32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn f64(&mut self) -> Result<f64, CacheError> {
        Ok(f64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    fn count(&mut self, elem_bytes: usize) -> Result<usize, CacheError> {
        let raw = self.u64()?;
        let count = usize::try_from(raw).map_err(|_| CacheError::Corrupt)?;
        let need = count.checked_mul(elem_bytes).ok_or(CacheError::Corrupt)?;
        if need > self.remaining() {
            return Err(CacheError::Corrupt);
        }
        Ok(count)
    }

    fn sorted_cells(&mut self) -> Result<Vec<SurfaceCell>, CacheError> {
        let count = self.count(12)?;
        let bytes = self.take(count * 12)?;
        let mut cells = Vec::with_capacity(count);
        let mut prev: Option<SurfaceCell> = None;
        for chunk in bytes.chunks_exact(12) {
            let cell = SurfaceCell::new(
                i32::from_le_bytes(chunk[0..4].try_into().unwrap()),
                i32::from_le_bytes(chunk[4..8].try_into().unwrap()),
                i32::from_le_bytes(chunk[8..12].try_into().unwrap()),
            );
            if let Some(p) = prev {
                if cell <= p {
                    return Err(CacheError::Corrupt);
                }
            }
            prev = Some(cell);
            cells.push(cell);
        }
        Ok(cells)
    }

    fn raw_cells(&mut self) -> Result<Vec<SurfaceCell>, CacheError> {
        let count = self.count(12)?;
        let bytes = self.take(count * 12)?;
        let mut cells = Vec::with_capacity(count);
        for chunk in bytes.chunks_exact(12) {
            cells.push(SurfaceCell::new(
                i32::from_le_bytes(chunk[0..4].try_into().unwrap()),
                i32::from_le_bytes(chunk[4..8].try_into().unwrap()),
                i32::from_le_bytes(chunk[8..12].try_into().unwrap()),
            ));
        }
        Ok(cells)
    }
}

/// Load a cached [`PlannerState`] if the header, ABI version, and `expected`
/// metadata match, eagerly initializing both query and geometry indices.
pub(crate) fn load_from_file(
    path: &Path,
    expected: &CacheMeta<'_>,
) -> Result<(PlannerState, u64), CacheError> {
    if expected.profile.iter().any(|v| v.is_nan()) {
        return Err(CacheError::Mismatch);
    }
    let file = File::open(path)?;
    // Read only the small header first so mismatched slots reject in O(1) I/O.
    let mut reader = BufReader::with_capacity(4096, file);
    read_header_and_check(&mut reader, expected)?;

    let mut payload = Vec::new();
    reader.read_to_end(&mut payload)?;
    let mut r = SliceReader::new(&payload);

    let has_resolution = r.u8()?;
    let raw_resolution = r.f64()?;
    let resolution = match has_resolution {
        0 => None,
        1 => {
            if !raw_resolution.is_finite() || raw_resolution <= 0.0 {
                return Err(CacheError::Corrupt);
            }
            Some(raw_resolution)
        }
        _ => return Err(CacheError::Corrupt),
    };

    let has_bounds = r.u8()?;
    let b = [r.f64()?, r.f64()?, r.f64()?, r.f64()?, r.f64()?, r.f64()?];
    let bounds = match has_bounds {
        0 => None,
        1 => {
            if !b.iter().all(|v| v.is_finite()) || b[0] > b[3] || b[1] > b[4] || b[2] > b[5] {
                return Err(CacheError::Corrupt);
            }
            Some(MetricBounds {
                min: LtMlsPoint {
                    x: b[0],
                    y: b[1],
                    z: b[2],
                },
                max: LtMlsPoint {
                    x: b[3],
                    y: b[4],
                    z: b[5],
                },
            })
        }
        _ => return Err(CacheError::Corrupt),
    };

    let surface_config = SurfaceConfig {
        clearance_cells: r.i32()?,
        closing_passes: r.u32()?,
        closing_radius_cells: r.f32()?,
    };
    if surface_config.clearance_cells < 0
        || !surface_config.closing_radius_cells.is_finite()
        || surface_config.closing_radius_cells < 0.0
    {
        return Err(CacheError::Corrupt);
    }

    let graph_config = GraphConfig {
        node_spacing_cells: r.i32()?,
        max_link_cells: r.i32()?,
        wall_clearance_cells: r.i32()?,
        wall_buffer_cells: r.i32()?,
        wall_buffer_weight: r.f32()?,
        step_penalty_weight: r.f32()?,
        max_slope: r.f32()?,
        max_step_cells: r.i32()?,
        horizontal_hop_cells: r.i32()?,
    };
    if graph_config.node_spacing_cells < 1 || graph_config.max_link_cells < 1 {
        return Err(CacheError::Corrupt);
    }

    let revision = r.u64()?;
    let surface_source = match r.u8()? {
        0 => false,
        1 => true,
        _ => return Err(CacheError::Corrupt),
    };
    let metric_step_limit_m = r.f32()?;
    if !metric_step_limit_m.is_finite() || metric_step_limit_m < 0.0 {
        return Err(CacheError::Corrupt);
    }

    let occupied = r.sorted_cells()?;
    let occupied_z_count = r.count(4)?;
    let occupied_z_bytes = r.take(occupied_z_count * 4)?;
    if occupied_z_count != 0 && occupied_z_count != occupied.len() {
        return Err(CacheError::Corrupt);
    }
    let mut occupied_z = Vec::with_capacity(occupied_z_count);
    for chunk in occupied_z_bytes.chunks_exact(4) {
        let z = f32::from_le_bytes(chunk.try_into().unwrap());
        if !z.is_finite() {
            return Err(CacheError::Corrupt);
        }
        occupied_z.push(z);
    }
    let observed = r.sorted_cells()?;
    let inferred = r.sorted_cells()?;

    let node_count = r.count(16)?;
    let node_bytes = r.take(node_count * 16)?;
    let mut nodes = Vec::with_capacity(node_count);
    let mut max_node_id = 0u32;
    for chunk in node_bytes.chunks_exact(16) {
        let id = u32::from_le_bytes(chunk[0..4].try_into().unwrap());
        if id > max_node_id {
            max_node_id = id;
        }
        nodes.push(Node {
            id,
            cell: SurfaceCell::new(
                i32::from_le_bytes(chunk[4..8].try_into().unwrap()),
                i32::from_le_bytes(chunk[8..12].try_into().unwrap()),
                i32::from_le_bytes(chunk[12..16].try_into().unwrap()),
            ),
        });
    }

    // Use a dense `Vec<bool>` when node IDs are compact (avoids 3x hashing per edge).
    let dense_limit = node_count.saturating_mul(2).max(65_536);
    let dense_ids = if (max_node_id as usize) < dense_limit {
        let mut seen = vec![false; (max_node_id as usize) + 1];
        for node in &nodes {
            let slot = &mut seen[node.id as usize];
            if *slot {
                return Err(CacheError::Corrupt);
            }
            *slot = true;
        }
        Some(seen)
    } else {
        None
    };
    let sparse_ids = if dense_ids.is_none() {
        let mut set = fast_set_with_capacity(node_count);
        for node in &nodes {
            if !set.insert(node.id) {
                return Err(CacheError::Corrupt);
            }
        }
        Some(set)
    } else {
        None
    };

    let edge_count = r.count(28)?;
    let edge_bytes = r.take(edge_count * 28)?;
    let mut raw_edges = Vec::with_capacity(edge_count);
    for chunk in edge_bytes.chunks_exact(28) {
        let a = u32::from_le_bytes(chunk[0..4].try_into().unwrap());
        let b = u32::from_le_bytes(chunk[4..8].try_into().unwrap());
        let cost = f32::from_le_bytes(chunk[8..12].try_into().unwrap());
        let offset = u64::from_le_bytes(chunk[12..20].try_into().unwrap());
        let len = u64::from_le_bytes(chunk[20..28].try_into().unwrap());
        let endpoints_ok = if let Some(ref seen) = dense_ids {
            seen.get(a as usize).copied().unwrap_or(false)
                && seen.get(b as usize).copied().unwrap_or(false)
        } else {
            let set = sparse_ids.as_ref().unwrap();
            set.contains(&a) && set.contains(&b)
        };
        if a == b || !endpoints_ok || !cost.is_finite() || cost <= 0.0 {
            return Err(CacheError::Corrupt);
        }
        raw_edges.push((a, b, cost, offset, len));
    }

    let corridor_pool = r.raw_cells()?;
    let mut edges = Vec::with_capacity(edge_count);
    for (a, b, cost, offset, len) in raw_edges {
        let end = offset.checked_add(len).ok_or(CacheError::Corrupt)?;
        let start = usize::try_from(offset).map_err(|_| CacheError::Corrupt)?;
        let end = usize::try_from(end).map_err(|_| CacheError::Corrupt)?;
        if start >= end || end > corridor_pool.len() {
            return Err(CacheError::Corrupt);
        }
        let corridor_offset = u32::try_from(start).map_err(|_| CacheError::Corrupt)?;
        let corridor_len = u32::try_from(len).map_err(|_| CacheError::Corrupt)?;
        edges.push(Edge {
            a,
            b,
            cost,
            corridor_offset,
            corridor_len,
        });
    }

    let wall_count = r.count(4)?;
    let wall_bytes = r.take(wall_count * 4)?;
    let mut wall = Vec::with_capacity(wall_count);
    for chunk in wall_bytes.chunks_exact(4) {
        let w = f32::from_le_bytes(chunk.try_into().unwrap());
        if w.is_nan() || w < 0.0 {
            return Err(CacheError::Corrupt);
        }
        wall.push(w);
    }

    let surface_z_count = r.count(4)?;
    let surface_z_bytes = r.take(surface_z_count * 4)?;
    let mut surface_z = Vec::with_capacity(surface_z_count);
    for chunk in surface_z_bytes.chunks_exact(4) {
        let z = f32::from_le_bytes(chunk.try_into().unwrap());
        if !z.is_finite() {
            return Err(CacheError::Corrupt);
        }
        surface_z.push(z);
    }

    if r.remaining() != 0 {
        return Err(CacheError::Corrupt);
    }

    let all_cells = merge_sorted_unique(&observed, &inferred);
    if wall.len() != all_cells.len() {
        return Err(CacheError::Corrupt);
    }
    if !surface_z.is_empty() && surface_z.len() != all_cells.len() {
        return Err(CacheError::Corrupt);
    }

    let graph = SurfaceGraph {
        nodes,
        edges,
        corridor_pool,
    };
    let occupied_grid = ColumnGrid::from_sorted_z(&occupied);
    let columns = Arc::new(ColumnGrid::from_sorted_indexed(&all_cells));
    let check_flat_metric = !surface_z.is_empty()
        && metric_step_limit_m > 0.0
        && resolution.is_some_and(|r| r.is_finite() && r > f64::from(metric_step_limit_m) - 1e-6);
    let built_query = query::Surface::from_built(
        edges::BuiltGraphCache {
            cells: all_cells,
            columns: Arc::clone(&columns),
            // Adjacency stays lazy on cache hit; local endpoint trees compute
            // exact neighbors on-the-fly from `columns`.
            adjacency: None,
            wall,
            surface_z: (!surface_z.is_empty()).then_some(surface_z),
            metric_step_limit_m,
            check_flat_metric,
        },
        &graph,
        graph_config,
        !surface_source,
    );
    let built_index = route_check::Index::from_grids(occupied_grid, columns);
    let query_surface = OnceLock::new();
    let _ = query_surface.set(built_query);
    let geometry_index = OnceLock::new();
    let _ = geometry_index.set(built_index);

    let state = PlannerState {
        occupied,
        occupied_z,
        metric_step_limit_m,
        known_free: Vec::new(),
        surface_config,
        graph_config,
        artifact: PlannerArtifact {
            surface: SurfaceMap { observed, inferred },
            graph,
        },
        incremental_graph: None,
        surface_source,
        bounds,
        resolution,
        query_surface,
        geometry_index,
        wall_patch_base: None,
    };
    Ok((state, revision))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{LtMlsGroundConfig, LtMlsPose};

    fn test_temp_path(label: &str) -> PathBuf {
        let seq = NEXT_TEMP_SEQ.fetch_add(1, AtomicOrdering::Relaxed);
        std::env::temp_dir().join(format!(
            "lingtu_mls_cache_{label}_{}_{seq}.bin",
            std::process::id()
        ))
    }

    fn sample_pcd_state() -> PlannerState {
        let mut pcd = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
        );
        // 12x9 floor with a 1-cell hole (tests inferred closing) and a central pillar (tests wall distances).
        for ix in 0..12 {
            for iy in 0..9 {
                if ix == 3 && iy == 4 {
                    continue;
                }
                pcd.push_str(&format!(
                    "{:.2} {:.2} 0.00\n",
                    ix as f64 * 0.2 + 0.1,
                    iy as f64 * 0.2 + 0.1
                ));
                if ix == 6 && (3..=5).contains(&iy) {
                    for iz in 1..=3 {
                        pcd.push_str(&format!(
                            "{:.2} {:.2} {:.2}\n",
                            ix as f64 * 0.2 + 0.1,
                            iy as f64 * 0.2 + 0.1,
                            iz as f64 * 0.2
                        ));
                    }
                }
            }
        }
        PlannerState::from_pcd_bytes(
            pcd.as_bytes(),
            0.20,
            SurfaceConfig {
                clearance_cells: 3,
                closing_passes: 1,
                closing_radius_cells: 1.0,
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 2,
                wall_clearance_cells: 1,
                wall_buffer_cells: 2,
                wall_buffer_weight: 0.5,
                step_penalty_weight: 0.0,
                max_slope: 0.57735,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
            },
        )
        .expect("build sample PCD state")
    }

    fn sample_meta<'a>(profile: &'a [f64]) -> CacheMeta<'a> {
        CacheMeta {
            map_id: "office_f2",
            content_epoch: 42,
            frame_id: "map",
            source_file_size: 187_000_000,
            source_mtime_ns: 1_760_000_000_000_000_000,
            profile,
        }
    }

    #[test]
    fn round_trip_preserves_state_wall_indices_and_ground_query() {
        let original = sample_pcd_state();
        let profile = [0.20, 0.20, 0.25, 0.0, 0.10, 0.25, 0.0, 1.0];
        let meta = sample_meta(&profile);
        let path = test_temp_path("round_trip");

        save_to_file(&original, 7, &path, &meta).expect("save cache");
        let (restored, rev) = load_from_file(&path, &meta).expect("load cache");
        let _ = fs::remove_file(&path);

        assert_eq!(rev, 7);
        assert_eq!(restored.occupied, original.occupied);
        assert_eq!(restored.artifact.surface, original.artifact.surface);
        assert_eq!(restored.artifact.graph, original.artifact.graph);
        assert_eq!(restored.surface_config, original.surface_config);
        assert_eq!(restored.graph_config, original.graph_config);
        assert_eq!(restored.bounds, original.bounds);
        assert_eq!(restored.resolution, original.resolution);
        assert_eq!(restored.surface_source, original.surface_source);

        // Eagerly initialized OnceLocks prevent first-query cold spikes while
        // keeping full-map CSR adjacency lazy on cache hit.
        let orig_qs = original.query_surface.get().expect("orig query_surface");
        let rest_qs = restored
            .query_surface
            .get()
            .expect("restored query_surface must be eagerly populated");
        assert!(
            !rest_qs.has_materialized_adjacency(),
            "cache load must not eagerly build full-map CSR adjacency"
        );
        assert!(
            restored.geometry_index.get().is_some(),
            "restored geometry_index must be eagerly populated"
        );
        for &cell in original
            .artifact
            .surface
            .observed
            .iter()
            .chain(&original.artifact.surface.inferred)
        {
            assert_eq!(rest_qs.wall_dist(cell), orig_qs.wall_dist(cell));
        }

        let start = LtMlsPose {
            point: LtMlsPoint {
                x: 0.5,
                y: 0.9,
                z: 0.0,
            },
            yaw: 0.0,
            has_yaw: 0,
        };
        let goal = LtMlsPose {
            point: LtMlsPoint {
                x: 2.1,
                y: 0.9,
                z: 0.0,
            },
            yaw: 0.5,
            has_yaw: 1,
        };
        let gcfg = LtMlsGroundConfig::default();
        let orig_route = original
            .query_ground(start, goal, gcfg, &[], || false)
            .expect("original route");
        let rest_route = restored
            .query_ground(start, goal, gcfg, &[], || false)
            .expect("restored route");
        assert!(
            !rest_qs.has_materialized_adjacency(),
            "normal sparse query after cache hit must stay lazy without full CSR build"
        );
        assert_eq!(orig_route.len(), rest_route.len());
        for (a, b) in orig_route.iter().zip(&rest_route) {
            assert_eq!(a.point.x.to_bits(), b.point.x.to_bits());
            assert_eq!(a.point.y.to_bits(), b.point.y.to_bits());
            assert_eq!(a.point.z.to_bits(), b.point.z.to_bits());
            assert_eq!(a.has_yaw, b.has_yaw);
        }
    }

    #[test]
    fn rejects_metadata_abi_endian_truncation_and_trailing_bytes() {
        let state = sample_pcd_state();
        let profile = [0.20, 0.25, 0.45];
        let meta = sample_meta(&profile);
        let path = test_temp_path("mismatch");
        save_to_file(&state, 1, &path, &meta).expect("save cache");

        // Metadata key mismatches.
        let mut bad = meta;
        bad.map_id = "other_map";
        assert_eq!(load_from_file(&path, &bad).err(), Some(CacheError::Mismatch));

        bad = meta;
        bad.content_epoch = 43;
        assert_eq!(load_from_file(&path, &bad).err(), Some(CacheError::Mismatch));

        bad = meta;
        bad.frame_id = "odom";
        assert_eq!(load_from_file(&path, &bad).err(), Some(CacheError::Mismatch));

        bad = meta;
        bad.source_file_size += 1;
        assert_eq!(load_from_file(&path, &bad).err(), Some(CacheError::Mismatch));

        bad = meta;
        bad.source_mtime_ns += 1;
        assert_eq!(load_from_file(&path, &bad).err(), Some(CacheError::Mismatch));

        let other_profile = [0.20, 0.30, 0.45];
        bad = meta;
        bad.profile = &other_profile;
        assert_eq!(load_from_file(&path, &bad).err(), Some(CacheError::Mismatch));

        let raw = fs::read(&path).unwrap();

        // Corrupt ABI version (bytes 13..17).
        let abi_path = test_temp_path("bad_abi");
        let mut bad_abi = raw.clone();
        bad_abi[13..17].copy_from_slice(&(LT_MLS_ABI_VERSION - 1).to_le_bytes());
        fs::write(&abi_path, &bad_abi).unwrap();
        assert_eq!(load_from_file(&abi_path, &meta).err(), Some(CacheError::Mismatch));
        let _ = fs::remove_file(&abi_path);

        // Corrupt endian marker (bytes 9..13).
        let endian_path = test_temp_path("bad_endian");
        let mut bad_endian = raw.clone();
        bad_endian[9..13].copy_from_slice(&0x0403_0201u32.to_le_bytes());
        fs::write(&endian_path, &bad_endian).unwrap();
        assert_eq!(load_from_file(&endian_path, &meta).err(), Some(CacheError::Mismatch));
        let _ = fs::remove_file(&endian_path);

        // Truncated file (both mid-header and mid-payload).
        let trunc_path = test_temp_path("trunc");
        for cut in [4usize, raw.len() / 2, raw.len() - 1] {
            fs::write(&trunc_path, &raw[..cut]).unwrap();
            assert_eq!(load_from_file(&trunc_path, &meta).err(), Some(CacheError::Corrupt));
        }

        // Trailing garbage byte.
        let mut trailing = raw.clone();
        trailing.push(0xAB);
        fs::write(&trunc_path, &trailing).unwrap();
        assert_eq!(load_from_file(&trunc_path, &meta).err(), Some(CacheError::Corrupt));

        let _ = fs::remove_file(&trunc_path);
        let _ = fs::remove_file(&path);
    }
}
