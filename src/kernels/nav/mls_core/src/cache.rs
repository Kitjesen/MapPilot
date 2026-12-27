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
    edges, query, route_check, Edge, GraphConfig, LtMlsPoint, MetricBounds, Node,
    PlannerArtifact, PlannerState, SurfaceCell, SurfaceConfig, SurfaceGraph, SurfaceMap,
    LT_MLS_ABI_VERSION,
};

const MAGIC: &[u8; 5] = b"LTMLS";
const FORMAT_VERSION: u32 = 10;
const ENDIAN_MARKER: u32 = 0x0102_0304;
const MAX_META_STR_LEN: usize = 4096;
const MAX_PROFILE_LEN: usize = 256;
// Bit 31 of v7 edge `flags_and_len`: endpoints match `nodes[a].cell` / `nodes[b].cell`
// (with dense `nodes[id].id == id`), so only interior cells are stored in `corridor_pool`.
const IMPLICIT_ENDPOINTS_BIT: u32 = 1u32 << 31;
const EDGE_CORRIDOR_LEN_MASK: u32 = !IMPLICIT_ENDPOINTS_BIT;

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
    /// Sibling trajectory presence tag: `0` = none/disabled, `1` = `poses.txt`, `2` = `trajectory.txt`.
    pub traj_present_tag: u8,
    pub traj_file_size: u64,
    pub traj_mtime_ns: i64,
    pub traj_prior_enabled: bool,
    /// Explicit voxel resolution override (`0.0` = adaptive from PCD).
    pub voxel_resolution_override_m: f64,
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

fn matches_merged_sorted(cells: &[SurfaceCell], a: &[SurfaceCell], b: &[SurfaceCell]) -> bool {
    if b.is_empty() {
        return cells == a;
    }
    if a.is_empty() {
        return cells == b;
    }
    let (mut i, mut j, mut k) = (0usize, 0usize, 0usize);
    while i < a.len() && j < b.len() {
        let next = match a[i].cmp(&b[j]) {
            Ordering::Less => {
                let c = a[i];
                i += 1;
                c
            }
            Ordering::Greater => {
                let c = b[j];
                j += 1;
                c
            }
            Ordering::Equal => {
                let c = a[i];
                i += 1;
                j += 1;
                c
            }
        };
        if k >= cells.len() || cells[k] != next {
            return false;
        }
        k += 1;
    }
    if i < a.len() {
        cells[k..] == a[i..]
    } else {
        cells[k..] == b[j..]
    }
}

#[inline]
fn direct_node_cell(nodes: &[Node], id: u32) -> Option<SurfaceCell> {
    let node = nodes.get(id as usize)?;
    (node.id == id).then_some(node.cell)
}

#[inline]
fn edge_corridor_encoding(
    nodes: &[Node],
    edge: &Edge,
    corridor: &[SurfaceCell],
) -> Option<(bool, usize)> {
    let implicit = corridor.len() >= 2
        && direct_node_cell(nodes, edge.a) == Some(corridor[0])
        && direct_node_cell(nodes, edge.b) == Some(corridor[corridor.len() - 1]);
    let stored_len = if implicit {
        corridor.len() - 2
    } else {
        corridor.len()
    };
    (stored_len <= EDGE_CORRIDOR_LEN_MASK as usize).then_some((implicit, stored_len))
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
    write_u8(w, meta.traj_present_tag)?;
    write_u64(w, meta.traj_file_size)?;
    write_i64(w, meta.traj_mtime_ns)?;
    write_u8(w, u8::from(meta.traj_prior_enabled))?;
    write_f64(w, meta.voxel_resolution_override_m)?;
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
    write_f32(w, state.metric_clearance_m)?;
    write_f32(w, state.metric_wall_clearance_cells)?;
    write_f64(w, state.support_height_hint_m)?;

    let surface = &state.artifact.surface;
    let graph = &state.artifact.graph;
    let qs = state.query_surface();

    let mut chunk_buf = Vec::with_capacity(WRITE_CHUNK_BYTES + 64);
    write_cells(w, &state.occupied, &mut chunk_buf)?;
    write_f32_slice(w, &state.occupied_z, &mut chunk_buf)?;
    write_f32_slice(w, &state.occupied_min_z, &mut chunk_buf)?;
    write_f32_slice(w, &state.occupied_max_z, &mut chunk_buf)?;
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

    // Compact v7 edge table (16 B/edge): (a, b, cost, flags_and_len).
    write_u64(w, graph.edges.len() as u64)?;
    let mut total_corridor: u64 = 0;
    for edge in &graph.edges {
        let corridor = graph.edge_corridor(edge);
        let (implicit, stored_len) =
            edge_corridor_encoding(&graph.nodes, edge, corridor).ok_or(CacheError::Corrupt)?;
        let flags_and_len =
            (stored_len as u32) | if implicit { IMPLICIT_ENDPOINTS_BIT } else { 0 };
        chunk_buf.extend_from_slice(&edge.a.to_le_bytes());
        chunk_buf.extend_from_slice(&edge.b.to_le_bytes());
        chunk_buf.extend_from_slice(&edge.cost.to_le_bytes());
        chunk_buf.extend_from_slice(&flags_and_len.to_le_bytes());
        if chunk_buf.len() >= WRITE_CHUNK_BYTES {
            w.write_all(&chunk_buf)?;
            chunk_buf.clear();
        }
        total_corridor = total_corridor
            .checked_add(stored_len as u64)
            .ok_or(CacheError::Corrupt)?;
    }
    if !chunk_buf.is_empty() {
        w.write_all(&chunk_buf)?;
        chunk_buf.clear();
    }

    write_u64(w, total_corridor)?;
    for edge in &graph.edges {
        let corridor = graph.edge_corridor(edge);
        let (implicit, _) =
            edge_corridor_encoding(&graph.nodes, edge, corridor).ok_or(CacheError::Corrupt)?;
        let stored = if implicit {
            &corridor[1..corridor.len() - 1]
        } else {
            corridor
        };
        for cell in stored {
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

    if matches_merged_sorted(qs.cells_slice(), &surface.observed, &surface.inferred) {
        write_f32_slice(w, qs.wall_slice(), &mut chunk_buf)?;
        if let Some(sz) = qs.surface_z() {
            write_f32_slice(w, sz, &mut chunk_buf)?;
        } else {
            write_u64(w, 0)?;
        }
    } else {
        let all_cells = crate::state::merge_sorted_dedup(&surface.observed, &surface.inferred);
        write_u64(w, all_cells.len() as u64)?;
        for cell in &all_cells {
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
            for cell in &all_cells {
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

    // Persist walked trajectory poses so live `ClearObserved` rebuilds after a warm
    // cache hit retain trajectory-prior stair landings.
    write_u64(w, state.trajectory.len() as u64)?;
    chunk_buf.clear();
    for &[x, y, z] in &state.trajectory {
        chunk_buf.extend_from_slice(&x.to_le_bytes());
        chunk_buf.extend_from_slice(&y.to_le_bytes());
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

    // Trailing optional-section flag = 0 (no landmark table; preserves framing).
    write_u8(w, 0)?;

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
        || meta.voxel_resolution_override_m.is_nan()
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
    let traj_present_tag = read_exact_array::<1>(r)?[0];
    let traj_file_size = u64::from_le_bytes(read_exact_array::<8>(r)?);
    let traj_mtime_ns = i64::from_le_bytes(read_exact_array::<8>(r)?);
    let traj_prior_enabled = read_exact_array::<1>(r)?[0] != 0;
    let voxel_resolution_override_m = f64::from_le_bytes(read_exact_array::<8>(r)?);
    let profile_len = u32::from_le_bytes(read_exact_array::<4>(r)?) as usize;
    if profile_len > MAX_PROFILE_LEN {
        return Err(CacheError::Corrupt);
    }
    if map_id != expected.map_id
        || content_epoch != expected.content_epoch
        || frame_id != expected.frame_id
        || source_file_size != expected.source_file_size
        || source_mtime_ns != expected.source_mtime_ns
        || traj_present_tag != expected.traj_present_tag
        || traj_file_size != expected.traj_file_size
        || traj_mtime_ns != expected.traj_mtime_ns
        || traj_prior_enabled != expected.traj_prior_enabled
        || voxel_resolution_override_m != expected.voxel_resolution_override_m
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
}

fn decode_sorted_cells(bytes: &[u8]) -> Result<Vec<SurfaceCell>, CacheError> {
    let mut cells = Vec::with_capacity(bytes.len() / 12);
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

fn decode_finite_f32s(bytes: &[u8]) -> Result<Vec<f32>, CacheError> {
    let mut vals = Vec::with_capacity(bytes.len() / 4);
    for chunk in bytes.chunks_exact(4) {
        let v = f32::from_le_bytes(chunk.try_into().unwrap());
        if !v.is_finite() {
            return Err(CacheError::Corrupt);
        }
        vals.push(v);
    }
    Ok(vals)
}

fn decode_nonneg_f32s(bytes: &[u8]) -> Result<Vec<f32>, CacheError> {
    let mut vals = Vec::with_capacity(bytes.len() / 4);
    for chunk in bytes.chunks_exact(4) {
        let v = f32::from_le_bytes(chunk.try_into().unwrap());
        if v.is_nan() || v < 0.0 {
            return Err(CacheError::Corrupt);
        }
        vals.push(v);
    }
    Ok(vals)
}

fn decode_graph_v7(
    nodes_raw: &[u8],
    edges_raw: &[u8],
    corridor_raw: &[u8],
) -> Result<SurfaceGraph, CacheError> {
    let node_count = nodes_raw.len() / 16;
    let mut nodes = Vec::with_capacity(node_count);
    let mut max_node_id = 0u32;
    for chunk in nodes_raw.chunks_exact(16) {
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
    let dense_ids = if nodes.is_empty() {
        Some(Vec::new())
    } else if (max_node_id as usize) < dense_limit {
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

    let edge_count = edges_raw.len() / 16;
    let stored_corridor_count = corridor_raw.len() / 12;
    let mut edges = Vec::with_capacity(edge_count);
    let mut corridor_pool = Vec::with_capacity(
        stored_corridor_count.saturating_add(edge_count.saturating_mul(2)),
    );
    let mut stored_cursor = 0usize;
    for chunk in edges_raw.chunks_exact(16) {
        let a = u32::from_le_bytes(chunk[0..4].try_into().unwrap());
        let b = u32::from_le_bytes(chunk[4..8].try_into().unwrap());
        let cost = f32::from_le_bytes(chunk[8..12].try_into().unwrap());
        let flags_and_len = u32::from_le_bytes(chunk[12..16].try_into().unwrap());
        let implicit = (flags_and_len & IMPLICIT_ENDPOINTS_BIT) != 0;
        let stored_len = (flags_and_len & EDGE_CORRIDOR_LEN_MASK) as usize;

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
        let next_stored = stored_cursor
            .checked_add(stored_len)
            .ok_or(CacheError::Corrupt)?;
        if next_stored > stored_corridor_count {
            return Err(CacheError::Corrupt);
        }
        let full_len = if implicit {
            stored_len.checked_add(2).ok_or(CacheError::Corrupt)?
        } else {
            if stored_len == 0 {
                return Err(CacheError::Corrupt);
            }
            stored_len
        };
        let corridor_offset =
            u32::try_from(corridor_pool.len()).map_err(|_| CacheError::Corrupt)?;
        let corridor_len = u32::try_from(full_len).map_err(|_| CacheError::Corrupt)?;
        let _ = corridor_offset
            .checked_add(corridor_len)
            .ok_or(CacheError::Corrupt)?;

        let raw_slice = &corridor_raw[stored_cursor * 12..next_stored * 12];
        if implicit {
            let ca = direct_node_cell(&nodes, a).ok_or(CacheError::Corrupt)?;
            let cb = direct_node_cell(&nodes, b).ok_or(CacheError::Corrupt)?;
            corridor_pool.push(ca);
            for cbytes in raw_slice.chunks_exact(12) {
                corridor_pool.push(SurfaceCell::new(
                    i32::from_le_bytes(cbytes[0..4].try_into().unwrap()),
                    i32::from_le_bytes(cbytes[4..8].try_into().unwrap()),
                    i32::from_le_bytes(cbytes[8..12].try_into().unwrap()),
                ));
            }
            corridor_pool.push(cb);
        } else {
            for cbytes in raw_slice.chunks_exact(12) {
                corridor_pool.push(SurfaceCell::new(
                    i32::from_le_bytes(cbytes[0..4].try_into().unwrap()),
                    i32::from_le_bytes(cbytes[4..8].try_into().unwrap()),
                    i32::from_le_bytes(cbytes[8..12].try_into().unwrap()),
                ));
            }
        }
        stored_cursor = next_stored;
        edges.push(Edge {
            a,
            b,
            cost,
            corridor_offset,
            corridor_len,
        });
    }
    if stored_cursor != stored_corridor_count {
        return Err(CacheError::Corrupt);
    }
    Ok(SurfaceGraph {
        nodes,
        edges,
        corridor_pool,
    })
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
    let metric_clearance_m = r.f32()?;
    if !metric_clearance_m.is_finite() || metric_clearance_m < 0.0 {
        return Err(CacheError::Corrupt);
    }
    let metric_wall_clearance_cells = r.f32()?;
    if !metric_wall_clearance_cells.is_finite() || metric_wall_clearance_cells < 0.0 {
        return Err(CacheError::Corrupt);
    }
    let support_height_hint_m = r.f64()?;
    if !support_height_hint_m.is_finite() || support_height_hint_m < 0.0 {
        return Err(CacheError::Corrupt);
    }

    // Frame every independent bulk section in O(1) before parallel decoding.
    let occupied_count = r.count(12)?;
    let occupied_raw = r.take(occupied_count * 12)?;
    let occupied_z_count = r.count(4)?;
    let occupied_z_raw = r.take(occupied_z_count * 4)?;
    if occupied_z_count != 0 && occupied_z_count != occupied_count {
        return Err(CacheError::Corrupt);
    }
    let occupied_min_z_count = r.count(4)?;
    let occupied_min_z_raw = r.take(occupied_min_z_count * 4)?;
    if occupied_min_z_count != 0 && occupied_min_z_count != occupied_count {
        return Err(CacheError::Corrupt);
    }
    let occupied_max_z_count = r.count(4)?;
    let occupied_max_z_raw = r.take(occupied_max_z_count * 4)?;
    if occupied_max_z_count != 0 && occupied_max_z_count != occupied_count {
        return Err(CacheError::Corrupt);
    }
    let observed_count = r.count(12)?;
    let observed_raw = r.take(observed_count * 12)?;
    let inferred_count = r.count(12)?;
    let inferred_raw = r.take(inferred_count * 12)?;
    let node_count = r.count(16)?;
    let nodes_raw = r.take(node_count * 16)?;
    let edge_count = r.count(16)?;
    let edges_raw = r.take(edge_count * 16)?;
    let stored_corridor_count = r.count(12)?;
    let corridor_raw = r.take(stored_corridor_count * 12)?;
    let wall_count = r.count(4)?;
    let wall_raw = r.take(wall_count * 4)?;
    let surface_z_count = r.count(4)?;
    let surface_z_raw = r.take(surface_z_count * 4)?;
    let traj_count = r.count(24)?;
    let traj_raw = r.take(traj_count * 24)?;

    if r.u8()? != 0 || r.remaining() != 0 {
        return Err(CacheError::Corrupt);
    }

    let mut trajectory = Vec::with_capacity(traj_count);
    for chunk in traj_raw.chunks_exact(24) {
        let x = f64::from_le_bytes(chunk[0..8].try_into().unwrap());
        let y = f64::from_le_bytes(chunk[8..16].try_into().unwrap());
        let z = f64::from_le_bytes(chunk[16..24].try_into().unwrap());
        if !(x.is_finite() && y.is_finite() && z.is_finite()) {
            return Err(CacheError::Corrupt);
        }
        trajectory.push([x, y, z]);
    }

    // Decode & validate all independent byte spans and build column grids; avoid OS
    // thread-spawn overhead on smaller caches (< 16 MB).
    let (occ_res, surf_res, graph_res, f32_res) = if payload.len() >= 16 * 1024 * 1024 {
        std::thread::scope(|scope| {
            let occ_h = scope.spawn(move || -> Result<_, CacheError> {
                let occupied = decode_sorted_cells(occupied_raw)?;
                let occupied_grid = ColumnGrid::from_sorted_z(&occupied);
                Ok((occupied, occupied_grid))
            });
            let surf_h = scope.spawn(move || -> Result<_, CacheError> {
                let observed = decode_sorted_cells(observed_raw)?;
                let inferred = decode_sorted_cells(inferred_raw)?;
                let all_cells = crate::state::merge_sorted_dedup(&observed, &inferred);
                let columns = Arc::new(ColumnGrid::from_sorted_indexed(&all_cells));
                Ok((observed, inferred, all_cells, columns))
            });
            let graph_h = scope.spawn(move || decode_graph_v7(nodes_raw, edges_raw, corridor_raw));
            let f32_h = scope.spawn(move || -> Result<_, CacheError> {
                let occupied_z = decode_finite_f32s(occupied_z_raw)?;
                let occupied_min_z = decode_finite_f32s(occupied_min_z_raw)?;
                let occupied_max_z = decode_finite_f32s(occupied_max_z_raw)?;
                let wall = decode_nonneg_f32s(wall_raw)?;
                let surface_z = decode_finite_f32s(surface_z_raw)?;
                Ok((occupied_z, occupied_min_z, occupied_max_z, wall, surface_z))
            });
            (
                occ_h.join().expect("cache occupied decode worker panicked"),
                surf_h.join().expect("cache surface decode worker panicked"),
                graph_h.join().expect("cache graph decode worker panicked"),
                f32_h.join().expect("cache float decode worker panicked"),
            )
        })
    } else {
        let occ = (|| -> Result<_, CacheError> {
            let occupied = decode_sorted_cells(occupied_raw)?;
            let occupied_grid = ColumnGrid::from_sorted_z(&occupied);
            Ok((occupied, occupied_grid))
        })();
        let surf = (|| -> Result<_, CacheError> {
            let observed = decode_sorted_cells(observed_raw)?;
            let inferred = decode_sorted_cells(inferred_raw)?;
            let all_cells = crate::state::merge_sorted_dedup(&observed, &inferred);
            let columns = Arc::new(ColumnGrid::from_sorted_indexed(&all_cells));
            Ok((observed, inferred, all_cells, columns))
        })();
        let graph = decode_graph_v7(nodes_raw, edges_raw, corridor_raw);
        let f32s = (|| -> Result<_, CacheError> {
            let occupied_z = decode_finite_f32s(occupied_z_raw)?;
            let occupied_min_z = decode_finite_f32s(occupied_min_z_raw)?;
            let occupied_max_z = decode_finite_f32s(occupied_max_z_raw)?;
            let wall = decode_nonneg_f32s(wall_raw)?;
            let surface_z = decode_finite_f32s(surface_z_raw)?;
            Ok((occupied_z, occupied_min_z, occupied_max_z, wall, surface_z))
        })();
        (occ, surf, graph, f32s)
    };
    // Free raw cache payload buffer before constructing Surface/Index structures.
    drop(payload);

    let (occupied, occupied_grid) = occ_res?;
    let (observed, inferred, all_cells, columns) = surf_res?;
    let graph = graph_res?;
    let (occupied_z, occupied_min_z, occupied_max_z, wall, surface_z) = f32_res?;

    if wall.len() != all_cells.len() {
        return Err(CacheError::Corrupt);
    }
    if !surface_z.is_empty() && surface_z.len() != all_cells.len() {
        return Err(CacheError::Corrupt);
    }

    let res_m = resolution.unwrap_or(0.20);
    let check_flat_metric = !surface_z.is_empty()
        && metric_step_limit_m > 0.0
        && resolution.is_some_and(|r| r.is_finite() && r > f64::from(metric_step_limit_m) - 1e-6);
    let cols_for_idx = Arc::clone(&columns);
    let built_index = route_check::Index::from_grids(occupied_grid, cols_for_idx);
    let built_query = query::Surface::from_built(
        edges::BuiltGraphCache {
            cells: all_cells,
            columns,
            // Adjacency and stair_exempt stay lazy on cache hit; open-floor checks
            // short-circuit on `wall >= clearance`, avoiding eager recomputation.
            adjacency: None,
            wall,
            stair_exempt: None,
            surface_z: (!surface_z.is_empty()).then_some(surface_z),
            metric_step_limit_m,
            metric_wall_clearance_cells,
            check_flat_metric,
            resolution: res_m,
        },
        &graph,
        graph_config,
        !surface_source,
    );
    let query_surface = OnceLock::new();
    let _ = query_surface.set(built_query);
    let geometry_index = OnceLock::new();
    let _ = geometry_index.set(built_index);

    let state = PlannerState {
        occupied,
        occupied_z,
        occupied_min_z,
        occupied_max_z,
        metric_step_limit_m,
        metric_clearance_m,
        metric_wall_clearance_cells,
        trajectory,
        support_height_hint_m,
        surface_config,
        graph_config,
        artifact: PlannerArtifact {
            surface: SurfaceMap { observed, inferred },
            graph,
        },
        surface_source,
        bounds,
        resolution,
        query_surface,
        geometry_index,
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
            traj_present_tag: 0,
            traj_file_size: 0,
            traj_mtime_ns: 0,
            traj_prior_enabled: true,
            voxel_resolution_override_m: 0.0,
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

    // Verify v7 implicit-endpoint corridor compression, non-matching/non-dense fallbacks,
    // zero-alloc merged check, and v7 format/corruption guards.
    #[test]
    fn v7_corridor_compression_round_trip() {
        let profile = [0.20, 0.25];
        let meta = sample_meta(&profile);

        // 1. Dense >= 128-node graph mixing unit implicit, multi-cell implicit,
        //    non-matching endpoints, and single-cell corridors (exercises overlapped u16 ALT).
        let mut nodes = Vec::with_capacity(140);
        let mut observed = Vec::with_capacity(140);
        for i in 0..140usize {
            let c = SurfaceCell::new((i % 14) as i32 * 2, (i / 14) as i32 * 2, 0);
            nodes.push(Node { id: i as u32, cell: c });
            observed.push(c);
        }
        let mut edges = Vec::new();
        let mut corridor_pool = Vec::new();
        let mut push_edge = |a: u32, b: u32, cost: f32, corr: &[SurfaceCell]| {
            let off = corridor_pool.len() as u32;
            corridor_pool.extend_from_slice(corr);
            edges.push(Edge {
                a,
                b,
                cost,
                corridor_offset: off,
                corridor_len: corr.len() as u32,
            });
        };
        for i in 0..139u32 {
            let ca = nodes[i as usize].cell;
            let cb = nodes[(i + 1) as usize].cell;
            match i % 4 {
                // Unit edge with matching endpoints -> implicit (stored_len = 0).
                0 => push_edge(i, i + 1, 1.5, &[ca, cb]),
                // Multi-cell corridor with matching endpoints -> implicit (stored_len = 2).
                1 => push_edge(
                    i,
                    i + 1,
                    2.5,
                    &[
                        ca,
                        SurfaceCell::new(ca.x + 1, ca.y, 0),
                        SurfaceCell::new(cb.x, cb.y + 1, 0),
                        cb,
                    ],
                ),
                // Non-matching start endpoint -> bit 31 = 0, stored verbatim.
                2 => push_edge(
                    i,
                    i + 1,
                    3.0,
                    &[
                        SurfaceCell::new(ca.x, ca.y, 1),
                        SurfaceCell::new(ca.x + 1, ca.y, 0),
                        cb,
                    ],
                ),
                // Single-cell corridor (< 2) -> bit 31 = 0, stored verbatim.
                _ => push_edge(i, i + 1, 1.0, &[ca]),
            }
        }
        let state = PlannerState::from_graph(
            observed,
            vec![SurfaceCell::new(1, 0, 0), SurfaceCell::new(3, 0, 0)],
            SurfaceGraph {
                nodes,
                edges,
                corridor_pool,
            },
            GraphConfig::default(),
        );
        let path = test_temp_path("v7_dense");
        save_to_file(&state, 9, &path, &meta).expect("save v7 dense");
        let raw = fs::read(&path).unwrap();
        assert_eq!(&raw[5..9], &FORMAT_VERSION.to_le_bytes());

        let (restored, rev) = load_from_file(&path, &meta).expect("load v7 dense");
        assert_eq!(rev, 9);
        assert_eq!(restored.artifact.graph, state.artifact.graph);
        assert!(restored.query_surface.get().is_some());

        // Old format version must reject with Mismatch.
        let v6_path = test_temp_path("v6_old");
        let mut old_ver = raw;
        old_ver[5..9].copy_from_slice(&(FORMAT_VERSION - 1).to_le_bytes());
        fs::write(&v6_path, &old_ver).unwrap();
        assert_eq!(load_from_file(&v6_path, &meta).err(), Some(CacheError::Mismatch));
        let _ = fs::remove_file(&v6_path);
        let _ = fs::remove_file(&path);

        // 2. Arbitrary sparse non-dense node IDs must bypass implicit bit and round-trip identically.
        let s_nodes = vec![
            Node { id: 100_000, cell: SurfaceCell::new(0, 0, 0) },
            Node { id: 500_000, cell: SurfaceCell::new(2, 0, 0) },
            Node { id: 900_000, cell: SurfaceCell::new(4, 0, 0) },
        ];
        let s_pool = vec![
            s_nodes[0].cell,
            s_nodes[1].cell,
            s_nodes[1].cell,
            SurfaceCell::new(3, 0, 0),
            s_nodes[2].cell,
        ];
        let s_edges = vec![
            Edge { a: 100_000, b: 500_000, cost: 2.0, corridor_offset: 0, corridor_len: 2 },
            Edge { a: 500_000, b: 900_000, cost: 2.0, corridor_offset: 2, corridor_len: 3 },
        ];
        let sparse_state = PlannerState::from_graph(
            vec![s_nodes[0].cell, s_nodes[1].cell, s_nodes[2].cell],
            Vec::new(),
            SurfaceGraph {
                nodes: s_nodes,
                edges: s_edges,
                corridor_pool: s_pool,
            },
            GraphConfig::default(),
        );
        let spath = test_temp_path("v7_sparse_ids");
        save_to_file(&sparse_state, 3, &spath, &meta).expect("save sparse ids");
        let (s_restored, s_rev) = load_from_file(&spath, &meta).expect("load sparse ids");
        let _ = fs::remove_file(&spath);
        assert_eq!(s_rev, 3);
        assert_eq!(s_restored.artifact.graph, sparse_state.artifact.graph);

        // 3. `matches_merged_sorted` equivalence with `merge_sorted_dedup`.
        let a = [SurfaceCell::new(0, 0, 0), SurfaceCell::new(2, 0, 0), SurfaceCell::new(4, 0, 0)];
        let b = [SurfaceCell::new(1, 0, 0), SurfaceCell::new(2, 0, 0), SurfaceCell::new(5, 0, 0)];
        let merged = crate::state::merge_sorted_dedup(&a, &b);
        assert!(matches_merged_sorted(&merged, &a, &b));
        assert!(matches_merged_sorted(&a, &a, &[]));
        assert!(matches_merged_sorted(&b, &[], &b));
        assert!(!matches_merged_sorted(&merged[..merged.len() - 1], &a, &b));
        let mut wrong = merged.clone();
        wrong[2] = SurfaceCell::new(9, 9, 9);
        assert!(!matches_merged_sorted(&wrong, &a, &b));

        // 4. Direct v7 graph decoder corruption checks.
        let mut nbytes = Vec::new();
        for &(id, x) in &[(10u32, 0i32), (20u32, 1i32)] {
            nbytes.extend_from_slice(&id.to_le_bytes());
            nbytes.extend_from_slice(&x.to_le_bytes());
            nbytes.extend_from_slice(&0i32.to_le_bytes());
            nbytes.extend_from_slice(&0i32.to_le_bytes());
        }
        // Non-implicit zero-length corridor -> Corrupt.
        let mut e_empty = Vec::new();
        e_empty.extend_from_slice(&10u32.to_le_bytes());
        e_empty.extend_from_slice(&20u32.to_le_bytes());
        e_empty.extend_from_slice(&1.0f32.to_le_bytes());
        e_empty.extend_from_slice(&0u32.to_le_bytes());
        assert_eq!(decode_graph_v7(&nbytes, &e_empty, &[]).err(), Some(CacheError::Corrupt));

        // Bogus implicit bit on non-dense node IDs -> Corrupt.
        let mut e_imp = Vec::new();
        e_imp.extend_from_slice(&10u32.to_le_bytes());
        e_imp.extend_from_slice(&20u32.to_le_bytes());
        e_imp.extend_from_slice(&1.0f32.to_le_bytes());
        e_imp.extend_from_slice(&IMPLICIT_ENDPOINTS_BIT.to_le_bytes());
        assert_eq!(decode_graph_v7(&nbytes, &e_imp, &[]).err(), Some(CacheError::Corrupt));

        // Trailing unused corridor cells -> Corrupt.
        let mut e_one = Vec::new();
        e_one.extend_from_slice(&10u32.to_le_bytes());
        e_one.extend_from_slice(&20u32.to_le_bytes());
        e_one.extend_from_slice(&1.0f32.to_le_bytes());
        e_one.extend_from_slice(&1u32.to_le_bytes());
        let extra_corr = [0u8; 24];
        assert_eq!(
            decode_graph_v7(&nbytes, &e_one, &extra_corr).err(),
            Some(CacheError::Corrupt)
        );
    }
}
