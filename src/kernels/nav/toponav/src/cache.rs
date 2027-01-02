//! Compact versioned binary cache for prepared [`PlannerState`] artifacts.
//!
//! Uses only `std` I/O and O(1) header metadata keys (no point-cloud content
//! hashing). On cache hit, restores flat arrays directly and eagerly populates
//! both `query_surface` and `geometry_index` so the first query has zero cold
//! spike.

use std::fs::{self, File};
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering as AtomicOrdering};
use std::sync::{Arc, OnceLock};

use crate::fast_grid::{fast_set_with_capacity, ColumnGrid};
use crate::{
    edges, query, route_check, Edge, GraphConfig, LtTopoPoint, MetricBounds, Node,
    PlannerArtifact, PlannerState, SurfaceCell, SurfaceConfig, SurfaceGraph, SurfaceMap,
    LT_TOPO_ABI_VERSION,
};

const MAGIC: &[u8; 5] = b"LTTN3";
const FORMAT_VERSION: u32 = 11;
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

#[inline]
fn direct_node_cell(nodes: &[Node], id: u32) -> Option<SurfaceCell> {
    let node = nodes.get(id as usize)?;
    (node.id == id).then_some(node.cell)
}

#[inline]
fn corridor_stored<'a>(
    nodes: &[Node],
    edge: &Edge,
    graph: &'a SurfaceGraph,
) -> Option<(bool, &'a [SurfaceCell])> {
    let corridor = graph.edge_corridor(edge);
    let implicit = corridor.len() >= 2
        && direct_node_cell(nodes, edge.a) == Some(corridor[0])
        && direct_node_cell(nodes, edge.b) == Some(corridor[corridor.len() - 1]);
    let stored = if implicit { &corridor[1..corridor.len() - 1] } else { corridor };
    (stored.len() <= EDGE_CORRIDOR_LEN_MASK as usize).then_some((implicit, stored))
}

trait LePod: Sized {
    const SIZE: usize;
    fn encode(&self, dst: &mut [u8]);
    fn decode(src: &[u8]) -> Self;
}

macro_rules! impl_le_num {
    ($($ty:ty),+ $(,)?) => {$(
        impl LePod for $ty {
            const SIZE: usize = std::mem::size_of::<Self>();
            #[inline(always)]
            fn encode(&self, dst: &mut [u8]) { dst[..Self::SIZE].copy_from_slice(&self.to_le_bytes()); }
            #[inline(always)]
            fn decode(src: &[u8]) -> Self { Self::from_le_bytes(src[..Self::SIZE].try_into().unwrap()) }
        }
    )+};
}
impl_le_num!(u8, i32, u32, i64, u64, f32, f64);

macro_rules! impl_le_struct {
    ($ty:ty, $size:expr, { $($field:ident),+ $(,)? }) => {
        impl LePod for $ty {
            const SIZE: usize = $size;
            #[inline(always)]
            fn encode(&self, dst: &mut [u8]) {
                let mut o = 0;
                $({
                    let s = le_size(&self.$field);
                    self.$field.encode(&mut dst[o..o + s]);
                    o += s;
                })+
                debug_assert_eq!(o, Self::SIZE);
            }
            #[inline(always)]
            fn decode(src: &[u8]) -> Self {
                let mut o = 0;
                let out = Self { $($field: dec_next(src, &mut o)),+ };
                debug_assert_eq!(o, Self::SIZE);
                out
            }
        }
    };
}

#[inline(always)]
const fn le_size<T: LePod>(_: &T) -> usize { T::SIZE }

#[inline(always)]
fn dec_next<T: LePod>(src: &[u8], off: &mut usize) -> T {
    let v = T::decode(&src[*off..*off + T::SIZE]);
    *off += T::SIZE;
    v
}

impl_le_struct!(SurfaceCell, 12, { x, y, z });
impl_le_struct!(Node, 16, { id, cell });
impl_le_struct!(LtTopoPoint, 24, { x, y, z });
impl_le_struct!(MetricBounds, 48, { min, max });
impl_le_struct!(SurfaceConfig, 12, { clearance_cells, closing_passes, closing_radius_cells });
impl_le_struct!(GraphConfig, 36, {
    node_spacing_cells, max_link_cells, wall_clearance_cells, wall_buffer_cells,
    wall_buffer_weight, step_penalty_weight, max_slope, max_step_cells, horizontal_hop_cells,
});

impl<T: LePod + Copy, const N: usize> LePod for [T; N] {
    const SIZE: usize = T::SIZE * N;
    #[inline(always)]
    fn encode(&self, dst: &mut [u8]) {
        for (i, item) in self.iter().enumerate() {
            item.encode(&mut dst[i * T::SIZE..(i + 1) * T::SIZE]);
        }
    }
    #[inline(always)]
    fn decode(src: &[u8]) -> Self {
        std::array::from_fn(|i| T::decode(&src[i * T::SIZE..(i + 1) * T::SIZE]))
    }
}

macro_rules! le_pod_struct {
    ($(#[$meta:meta])* struct $name:ident ($size:expr) { $($field:ident : $ty:ty),+ $(,)? }) => {
        $(#[$meta])*
        struct $name { $($field: $ty),+ }
        impl_le_struct!($name, $size, { $($field),+ });
    };
}

le_pod_struct! { #[derive(Clone, Copy)] struct RawEdgeV7(16) { a: u32, b: u32, cost: f32, flags_and_len: u32 } }
le_pod_struct! {
    #[derive(Clone, Copy, PartialEq)]
    struct HeaderTail(42) {
        source_file_size: u64, source_mtime_ns: i64, traj_present_tag: u8,
        traj_file_size: u64, traj_mtime_ns: i64, traj_prior_enabled: u8,
        voxel_resolution_override_m: f64,
    }
}
le_pod_struct! {
    #[derive(Clone, Copy)]
    struct PayloadScalars(135) {
        has_resolution: u8, resolution: f64, has_bounds: u8, bounds: MetricBounds,
        surface_config: SurfaceConfig, graph_config: GraphConfig, revision: u64, reserved: u8,
        metric_step_limit_m: f32, metric_clearance_m: f32, metric_wall_clearance_cells: f32,
        support_height_hint_m: f64,
    }
}

const MAX_POD: usize = 144;

#[inline(always)]
fn write_pod<T: LePod>(w: &mut impl Write, v: &T) -> std::io::Result<()> {
    let mut buf = [0u8; MAX_POD];
    v.encode(&mut buf[..T::SIZE]);
    w.write_all(&buf[..T::SIZE])
}

fn write_pod_slice<T: LePod>(w: &mut impl Write, vals: &[T]) -> std::io::Result<()> {
    write_pod(w, &(vals.len() as u64))?;
    for v in vals {
        write_pod(w, v)?;
    }
    Ok(())
}

fn read_pod<T: LePod>(r: &mut impl Read) -> Result<T, CacheError> {
    let mut buf = [0u8; MAX_POD];
    r.read_exact(&mut buf[..T::SIZE])?;
    Ok(T::decode(&buf[..T::SIZE]))
}

fn write_str(w: &mut impl Write, s: &str) -> Result<(), CacheError> {
    write_pod(w, &u32::try_from(s.len()).map_err(|_| CacheError::Corrupt)?)?;
    Ok(w.write_all(s.as_bytes())?)
}

fn read_str(r: &mut impl Read) -> Result<String, CacheError> {
    let len = read_pod::<u32>(r)? as usize;
    if len > MAX_META_STR_LEN {
        return Err(CacheError::Corrupt);
    }
    let mut buf = vec![0u8; len];
    r.read_exact(&mut buf)?;
    String::from_utf8(buf).map_err(|_| CacheError::Corrupt)
}

fn header_tail(m: &CacheMeta<'_>) -> HeaderTail {
    HeaderTail {
        source_file_size: m.source_file_size, source_mtime_ns: m.source_mtime_ns,
        traj_present_tag: m.traj_present_tag, traj_file_size: m.traj_file_size,
        traj_mtime_ns: m.traj_mtime_ns, traj_prior_enabled: u8::from(m.traj_prior_enabled),
        voxel_resolution_override_m: m.voxel_resolution_override_m,
    }
}

fn write_header(w: &mut impl Write, meta: &CacheMeta<'_>) -> Result<(), CacheError> {
    w.write_all(MAGIC)?;
    write_pod(w, &[FORMAT_VERSION, ENDIAN_MARKER, LT_TOPO_ABI_VERSION])?;
    write_str(w, meta.map_id)?;
    write_pod(w, &meta.content_epoch)?;
    write_str(w, meta.frame_id)?;
    write_pod(w, &header_tail(meta))?;
    write_pod(w, &u32::try_from(meta.profile.len()).map_err(|_| CacheError::Corrupt)?)?;
    for &v in meta.profile {
        write_pod(w, &v)?;
    }
    Ok(())
}

fn read_header_and_check(r: &mut impl Read, expected: &CacheMeta<'_>) -> Result<(), CacheError> {
    if &read_pod::<[u8; 5]>(r)? != MAGIC
        || read_pod::<[u32; 3]>(r)? != [FORMAT_VERSION, ENDIAN_MARKER, LT_TOPO_ABI_VERSION]
    {
        return Err(CacheError::Mismatch);
    }
    let map_id = read_str(r)?;
    let content_epoch: i64 = read_pod(r)?;
    let frame_id = read_str(r)?;
    let mut tail: HeaderTail = read_pod(r)?;
    tail.traj_prior_enabled = u8::from(tail.traj_prior_enabled != 0);
    let profile_len = read_pod::<u32>(r)? as usize;
    if profile_len > MAX_PROFILE_LEN {
        return Err(CacheError::Corrupt);
    }
    if map_id != expected.map_id
        || content_epoch != expected.content_epoch
        || frame_id != expected.frame_id
        || tail != header_tail(expected)
        || profile_len != expected.profile.len()
    {
        return Err(CacheError::Mismatch);
    }
    for &exp_val in expected.profile {
        if read_pod::<f64>(r)? != exp_val {
            return Err(CacheError::Mismatch);
        }
    }
    Ok(())
}

fn write_state_payload(
    w: &mut impl Write,
    state: &PlannerState,
    revision: u64,
    meta: &CacheMeta<'_>,
) -> Result<(), CacheError> {
    write_header(w, meta)?;
    write_pod(
        w,
        &PayloadScalars {
            has_resolution: u8::from(state.resolution.is_some()),
            resolution: state.resolution.unwrap_or(0.0),
            has_bounds: u8::from(state.bounds.is_some()),
            bounds: state.bounds.unwrap_or_default(),
            surface_config: state.surface_config,
            graph_config: state.graph_config,
            revision,
            reserved: 0,
            metric_step_limit_m: state.metric_step_limit_m,
            metric_clearance_m: state.metric_clearance_m,
            metric_wall_clearance_cells: state.metric_wall_clearance_cells,
            support_height_hint_m: state.support_height_hint_m,
        },
    )?;

    let (surface, graph, qs) = (&state.artifact.surface, &state.artifact.graph, state.query_surface());
    write_pod_slice(w, &state.occupied)?;
    write_pod_slice(w, &state.occupied_z)?;
    write_pod_slice(w, &state.occupied_min_z)?;
    write_pod_slice(w, &state.occupied_max_z)?;
    write_pod_slice(w, &surface.observed)?;
    write_pod_slice(w, &surface.inferred)?;
    write_pod_slice(w, &graph.nodes)?;

    // Compact v7 edge table (16 B/edge): (a, b, cost, flags_and_len).
    write_pod(w, &(graph.edges.len() as u64))?;
    let mut total_corridor: u64 = 0;
    for edge in &graph.edges {
        let (implicit, stored) = corridor_stored(&graph.nodes, edge, graph).ok_or(CacheError::Corrupt)?;
        let flags_and_len = (stored.len() as u32) | if implicit { IMPLICIT_ENDPOINTS_BIT } else { 0 };
        write_pod(w, &RawEdgeV7 { a: edge.a, b: edge.b, cost: edge.cost, flags_and_len })?;
        total_corridor = total_corridor.checked_add(stored.len() as u64).ok_or(CacheError::Corrupt)?;
    }
    write_pod(w, &total_corridor)?;
    for edge in &graph.edges {
        let (_, stored) = corridor_stored(&graph.nodes, edge, graph).ok_or(CacheError::Corrupt)?;
        for cell in stored {
            write_pod(w, cell)?;
        }
    }

    debug_assert_eq!(
        qs.cells_slice(),
        crate::state::merge_sorted_dedup(&surface.observed, &surface.inferred).as_slice()
    );
    write_pod_slice(w, qs.wall_slice())?;
    write_pod_slice(w, qs.surface_z().unwrap_or(&[]))?;
    write_pod_slice(w, &state.trajectory)?;
    write_pod(w, &0u8)?;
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
    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent)?;
    }
    let parent = path.parent().unwrap_or_else(|| Path::new("."));
    let stem = path.file_name().and_then(|s| s.to_str()).unwrap_or("toponav_cache");
    let seq = NEXT_TEMP_SEQ.fetch_add(1, AtomicOrdering::Relaxed);
    let temp = parent.join(format!(".{stem}.tmp-{}-{seq}", std::process::id()));
    let write_res = (|| -> Result<(), CacheError> {
        let mut writer = BufWriter::with_capacity(256 * 1024, File::create(&temp)?);
        write_state_payload(&mut writer, state, revision, meta)?;
        writer.flush()?;
        Ok(())
    })();
    if let Err(err) = write_res.and_then(|()| fs::rename(&temp, path).map_err(CacheError::from)) {
        let _ = fs::remove_file(&temp);
        return Err(err);
    }
    Ok(())
}

struct SliceReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> SliceReader<'a> {
    #[inline]
    fn take(&mut self, n: usize) -> Result<&'a [u8], CacheError> {
        if n > self.data.len() - self.pos {
            return Err(CacheError::Corrupt);
        }
        let slice = &self.data[self.pos..self.pos + n];
        self.pos += n;
        Ok(slice)
    }

    #[inline]
    fn read<T: LePod>(&mut self) -> Result<T, CacheError> {
        Ok(T::decode(self.take(T::SIZE)?))
    }

    fn take_slice<T: LePod>(&mut self) -> Result<&'a [u8], CacheError> {
        let count = usize::try_from(self.read::<u64>()?).map_err(|_| CacheError::Corrupt)?;
        self.take(count.checked_mul(T::SIZE).ok_or(CacheError::Corrupt)?)
    }

    fn read_vec<T: LePod>(&mut self, mut ok: impl FnMut(&T) -> bool) -> Result<Vec<T>, CacheError> {
        let raw = self.take_slice::<T>()?;
        let mut out = Vec::with_capacity(raw.len() / T::SIZE);
        for chunk in raw.chunks_exact(T::SIZE) {
            let val = T::decode(chunk);
            if !ok(&val) {
                return Err(CacheError::Corrupt);
            }
            out.push(val);
        }
        Ok(out)
    }

    fn read_sorted_cells(&mut self) -> Result<Vec<SurfaceCell>, CacheError> {
        let mut prev: Option<SurfaceCell> = None;
        self.read_vec(|&cell| {
            let ok = prev.is_none_or(|p| cell > p);
            prev = Some(cell);
            ok
        })
    }

    fn read_f32s(&mut self, allow_neg: bool) -> Result<Vec<f32>, CacheError> {
        self.read_vec(|&v: &f32| if allow_neg { v.is_finite() } else { !v.is_nan() && v >= 0.0 })
    }
}

fn decode_graph_v7(
    nodes_raw: &[u8],
    edges_raw: &[u8],
    corridor_raw: &[u8],
) -> Result<SurfaceGraph, CacheError> {
    let mut seen_ids = fast_set_with_capacity::<u32>(nodes_raw.len() / Node::SIZE);
    let mut nodes = Vec::with_capacity(nodes_raw.len() / Node::SIZE);
    for chunk in nodes_raw.chunks_exact(Node::SIZE) {
        let node = Node::decode(chunk);
        if !seen_ids.insert(node.id) {
            return Err(CacheError::Corrupt);
        }
        nodes.push(node);
    }

    let edge_count = edges_raw.len() / RawEdgeV7::SIZE;
    let stored_corridor_count = corridor_raw.len() / SurfaceCell::SIZE;
    let mut edges = Vec::with_capacity(edge_count);
    let mut corridor_pool =
        Vec::with_capacity(stored_corridor_count.saturating_add(edge_count.saturating_mul(2)));
    let mut cursor = 0usize;
    for chunk in edges_raw.chunks_exact(RawEdgeV7::SIZE) {
        let RawEdgeV7 { a, b, cost, flags_and_len } = RawEdgeV7::decode(chunk);
        let implicit = (flags_and_len & IMPLICIT_ENDPOINTS_BIT) != 0;
        let stored_len = (flags_and_len & EDGE_CORRIDOR_LEN_MASK) as usize;
        let next = cursor.checked_add(stored_len).ok_or(CacheError::Corrupt)?;
        if a == b
            || !seen_ids.contains(&a)
            || !seen_ids.contains(&b)
            || !cost.is_finite()
            || cost <= 0.0
            || next > stored_corridor_count
            || (!implicit && stored_len == 0)
        {
            return Err(CacheError::Corrupt);
        }
        let full_len = stored_len.checked_add(if implicit { 2 } else { 0 }).ok_or(CacheError::Corrupt)?;
        let corridor_offset = u32::try_from(corridor_pool.len()).map_err(|_| CacheError::Corrupt)?;
        let corridor_len = u32::try_from(full_len).map_err(|_| CacheError::Corrupt)?;
        corridor_offset.checked_add(corridor_len).ok_or(CacheError::Corrupt)?;

        let end_cell = if implicit {
            corridor_pool.push(direct_node_cell(&nodes, a).ok_or(CacheError::Corrupt)?);
            Some(direct_node_cell(&nodes, b).ok_or(CacheError::Corrupt)?)
        } else {
            None
        };
        let raw_slice = &corridor_raw[cursor * SurfaceCell::SIZE..next * SurfaceCell::SIZE];
        corridor_pool.extend(raw_slice.chunks_exact(SurfaceCell::SIZE).map(SurfaceCell::decode));
        corridor_pool.extend(end_cell);
        cursor = next;
        edges.push(Edge { a, b, cost, corridor_offset, corridor_len });
    }
    if cursor != stored_corridor_count {
        return Err(CacheError::Corrupt);
    }
    Ok(SurfaceGraph { nodes, edges, corridor_pool })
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
    let mut reader = BufReader::with_capacity(4096, File::open(path)?);
    read_header_and_check(&mut reader, expected)?;

    let mut payload = Vec::new();
    reader.read_to_end(&mut payload)?;
    let mut r = SliceReader { data: &payload, pos: 0 };

    let s: PayloadScalars = r.read()?;
    let resolution = match (s.has_resolution, s.resolution) {
        (0, _) => None,
        (1, v) if v.is_finite() && v > 0.0 => Some(v),
        _ => return Err(CacheError::Corrupt),
    };
    let bounds = match (s.has_bounds, s.bounds) {
        (0, _) => None,
        (1, b) if route_check::LtTopoMetricRegion { min: b.min, max: b.max }.is_valid() => Some(b),
        _ => return Err(CacheError::Corrupt),
    };
    let nonneg_f32 = |v: f32| v.is_finite() && v >= 0.0;
    if s.surface_config.clearance_cells < 0
        || !nonneg_f32(s.surface_config.closing_radius_cells)
        || s.graph_config.node_spacing_cells < 1
        || s.graph_config.max_link_cells < 1
        || s.reserved > 1
        || ![s.metric_step_limit_m, s.metric_clearance_m, s.metric_wall_clearance_cells]
            .into_iter()
            .all(nonneg_f32)
        || !s.support_height_hint_m.is_finite()
        || s.support_height_hint_m < 0.0
    {
        return Err(CacheError::Corrupt);
    }

    let occupied = r.read_sorted_cells()?;
    let [occupied_z, occupied_min_z, occupied_max_z] =
        [r.read_f32s(true)?, r.read_f32s(true)?, r.read_f32s(true)?];
    if [&occupied_z, &occupied_min_z, &occupied_max_z]
        .iter()
        .any(|v| !v.is_empty() && v.len() != occupied.len())
    {
        return Err(CacheError::Corrupt);
    }
    let observed = r.read_sorted_cells()?;
    let inferred = r.read_sorted_cells()?;
    let graph = decode_graph_v7(
        r.take_slice::<Node>()?,
        r.take_slice::<RawEdgeV7>()?,
        r.take_slice::<SurfaceCell>()?,
    )?;
    let wall = r.read_f32s(false)?;
    let surface_z = r.read_f32s(true)?;
    let trajectory = r.read_vec::<[f64; 3]>(|p| p.iter().all(|v| v.is_finite()))?;
    if r.read::<u8>()? != 0 || r.pos != r.data.len() {
        return Err(CacheError::Corrupt);
    }
    drop(payload);

    let all_cells = crate::state::merge_sorted_dedup(&observed, &inferred);
    if wall.len() != all_cells.len()
        || (!surface_z.is_empty() && surface_z.len() != all_cells.len())
    {
        return Err(CacheError::Corrupt);
    }
    let columns = Arc::new(ColumnGrid::from_sorted_indexed(&all_cells));
    let built_index = route_check::Index::from_grids(
        ColumnGrid::from_sorted_z(&occupied),
        Arc::clone(&columns),
    );
    let res = resolution.unwrap_or(0.20);
    let check_flat_metric = !surface_z.is_empty()
        && resolution.is_some_and(|rv| crate::adjacency::MetricStep::check_flat_for(s.metric_step_limit_m, rv));
    let built_query = query::Surface::from_built(
        edges::BuiltGraphCache {
            cells: all_cells, columns, adjacency: None, allowed_adjacency: None, wall, stair_exempt: None,
            surface_z: (!surface_z.is_empty()).then_some(surface_z),
            metric_step_limit_m: s.metric_step_limit_m,
            metric_wall_clearance_cells: s.metric_wall_clearance_cells,
            check_flat_metric, resolution: res,
        },
        &graph, s.graph_config, true,
    );
    Ok((
        PlannerState {
            occupied, occupied_z, occupied_min_z, occupied_max_z,
            metric_step_limit_m: s.metric_step_limit_m,
            metric_clearance_m: s.metric_clearance_m,
            metric_wall_clearance_cells: s.metric_wall_clearance_cells,
            trajectory, support_height_hint_m: s.support_height_hint_m,
            surface_config: s.surface_config, graph_config: s.graph_config,
            artifact: PlannerArtifact { surface: SurfaceMap { observed, inferred }, graph },
            bounds, resolution,
            query_surface: OnceLock::from(built_query),
            geometry_index: OnceLock::from(built_index),
        },
        s.revision,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;
    use crate::{LtTopoGroundConfig, LtTopoPose};

    fn test_temp_path(label: &str) -> PathBuf {
        let seq = NEXT_TEMP_SEQ.fetch_add(1, AtomicOrdering::Relaxed);
        std::env::temp_dir().join(format!(
            "lingtu_toponav_cache_{label}_{}_{seq}.bin",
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
        PlannerState::from_pcd_bytes_test(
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

        let start = LtTopoPose {
            point: LtTopoPoint {
                x: 0.5,
                y: 0.9,
                z: 0.0,
            },
            yaw: 0.0,
            has_yaw: 0,
        };
        let goal = LtTopoPose {
            point: LtTopoPoint {
                x: 2.1,
                y: 0.9,
                z: 0.0,
            },
            yaw: 0.5,
            has_yaw: 1,
        };
        let gcfg = LtTopoGroundConfig::default();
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
        bad_abi[13..17].copy_from_slice(&(LT_TOPO_ABI_VERSION - 1).to_le_bytes());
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
    // and v7 format/corruption guards.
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

        // 3. Direct v7 graph decoder corruption checks.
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
