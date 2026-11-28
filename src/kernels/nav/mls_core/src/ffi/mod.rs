pub(crate) mod graph;
mod planner;
pub(crate) mod query;
mod session;
mod smoothing;
mod surface;

pub use graph::*;
pub use planner::*;
pub use query::*;
pub use session::*;
pub use smoothing::*;
pub use surface::*;

use crate::{LtMlsPose, PlannerState, RegionBounds, SurfaceCell};

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsCell {
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsConfig {
    pub clearance_cells: i32,
    pub closing_passes: u32,
    pub closing_radius_cells: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsGraphConfig {
    pub node_spacing_cells: i32,
    pub max_link_cells: i32,
    pub wall_clearance_cells: i32,
    pub wall_buffer_cells: i32,
    pub wall_buffer_weight: f32,
    pub step_penalty_weight: f32,
    pub max_slope: f32,
    pub max_step_cells: i32,
    pub horizontal_hop_cells: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsGraphNode {
    pub id: u32,
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsGraphEdge {
    /// Stable identity derived from the unordered endpoint pair.
    pub id: u64,
    pub from: u32,
    pub to: u32,
    pub cost: f32,
    pub corridor_offset: u64,
    pub corridor_len: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsGraphOutput {
    pub nodes_ptr: *mut LtMlsGraphNode,
    pub nodes_len: u64,
    pub nodes_cap: u64,
    pub edges_ptr: *mut LtMlsGraphEdge,
    pub edges_len: u64,
    pub edges_cap: u64,
    pub corridor_ptr: *mut LtMlsCell,
    pub corridor_len: u64,
    pub corridor_cap: u64,
}

impl Default for LtMlsGraphOutput {
    fn default() -> Self {
        Self {
            nodes_ptr: std::ptr::null_mut(),
            nodes_len: 0,
            nodes_cap: 0,
            edges_ptr: std::ptr::null_mut(),
            edges_len: 0,
            edges_cap: 0,
            corridor_ptr: std::ptr::null_mut(),
            corridor_len: 0,
            corridor_cap: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsGraphSummary {
    pub node_count: u64,
    pub edge_count: u64,
    pub component_count: u64,
    pub corridor_cells: u64,
    pub max_corridor_cells: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsArtifactSummary {
    pub revision: u64,
    pub observed_surface_count: u64,
    pub inferred_surface_count: u64,
    pub node_count: u64,
    pub edge_count: u64,
    pub component_count: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsClearedColumn {
    pub x: i32,
    pub y: i32,
    pub floor_z: i32,
    pub clear_min_z: i32,
    pub clear_max_z: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsRegion {
    pub min_x: i32,
    pub max_x: i32,
    pub min_y: i32,
    pub max_y: i32,
    pub min_z: i32,
    pub max_z: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsUpdateReport {
    pub revision: u64,
    pub surface_cells_rebuilt: u64,
    pub affected_nodes: u64,
    pub affected_edges: u64,
    pub preserved_nodes: u64,
    pub preserved_edges: u64,
    pub reused_nodes: u64,
    pub new_nodes: u64,
    pub removed_nodes: u64,
    pub reused_edges: u64,
    pub rebuilt_edges: u64,
    pub route_replan_required: u8,
    pub graph_rebuilt_globally: u8,
}

#[repr(C)]
#[allow(dead_code)]
pub struct LtMlsArtifactHandle {
    pub(crate) state: PlannerState,
    pub(crate) revision: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsBuffer {
    pub ptr: *mut LtMlsCell,
    pub len: u64,
    pub cap: u64,
}

impl Default for LtMlsBuffer {
    fn default() -> Self {
        Self {
            ptr: std::ptr::null_mut(),
            len: 0,
            cap: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsPoseBuffer {
    pub ptr: *mut LtMlsPose,
    pub len: u64,
    pub cap: u64,
    pub failure_stage: u32,
    pub failure_segment: i32,
    pub failure_cell: LtMlsCell,
}

impl Default for LtMlsPoseBuffer {
    fn default() -> Self {
        Self {
            ptr: std::ptr::null_mut(),
            len: 0,
            cap: 0,
            failure_stage: 0,
            failure_segment: 0,
            failure_cell: LtMlsCell::default(),
        }
    }
}

pub const LT_MLS_QUERY_NONE: u32 = 0;
pub const LT_MLS_QUERY_GOAL_ATTACH: u32 = 1;
pub const LT_MLS_QUERY_START_ATTACH: u32 = 2;
pub const LT_MLS_QUERY_ENDPOINT_ATTACH: u32 = 3;
pub const LT_MLS_QUERY_EDGE_SEARCH: u32 = 4;
pub const LT_MLS_QUERY_ROUTE_GEOMETRY: u32 = 5;
pub const LT_MLS_QUERY_BUDGET: u32 = 6;
pub const LT_MLS_QUERY_CANCELLED: u32 = 7;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsCacheMeta {
    pub map_id: *const std::ffi::c_char,
    pub content_epoch: i64,
    pub frame_id: *const std::ffi::c_char,
    pub source_file_size: u64,
    pub source_mtime_ns: i64,
    pub profile: *const f64,
    pub profile_len: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsSliceConfig {
    pub min_x: i32,
    pub min_y: i32,
    pub ref_z_cell: i32,
    pub low_z: i32,
    pub high_z: i32,
    pub rows: i32,
    pub cols: i32,
    pub resolution: f64,
    pub robot_radius: f64,
    pub expected_ground: f64,
    pub support_tolerance: f64,
    pub ground_support: u8,
    pub body_collision: u8,
}

pub const LT_MLS_ABI_VERSION: u32 = 14;

#[no_mangle]
pub extern "C" fn lt_mls_abi_version() -> u32 {
    LT_MLS_ABI_VERSION
}

pub(crate) fn put_buffer(cells: Vec<SurfaceCell>, output: &mut LtMlsBuffer) -> Result<(), ()> {
    let converted: Vec<LtMlsCell> = cells
        .into_iter()
        .map(|cell| LtMlsCell {
            x: cell.x,
            y: cell.y,
            z: cell.z,
        })
        .collect();
    let len = u64::try_from(converted.len()).map_err(|_| ())?;
    let cap = u64::try_from(converted.capacity()).map_err(|_| ())?;
    output.ptr = converted.as_ptr() as *mut LtMlsCell;
    output.len = len;
    output.cap = cap;
    std::mem::forget(converted);
    Ok(())
}

pub(crate) fn put_raw<T>(
    values: Vec<T>,
    ptr: &mut *mut T,
    len: &mut u64,
    cap: &mut u64,
) -> Result<(), ()> {
    *len = u64::try_from(values.len()).map_err(|_| ())?;
    *cap = u64::try_from(values.capacity()).map_err(|_| ())?;
    *ptr = values.as_ptr() as *mut T;
    std::mem::forget(values);
    Ok(())
}

pub(crate) unsafe fn read_cells(ptr: *const LtMlsCell, len: u64) -> Result<Vec<SurfaceCell>, i32> {
    if len > 0 && ptr.is_null() {
        return Err(-1);
    }
    let len = usize::try_from(len).map_err(|_| -3)?;
    if len == 0 {
        return Ok(Vec::new());
    }
    Ok(std::slice::from_raw_parts(ptr, len)
        .iter()
        .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z))
        .collect())
}

pub(crate) unsafe fn read_slice<'a, T>(ptr: *const T, len: u64) -> Result<&'a [T], i32> {
    if len > 0 && ptr.is_null() {
        return Err(-1);
    }
    let len = usize::try_from(len).map_err(|_| -3)?;
    if len == 0 {
        Ok(&[])
    } else {
        Ok(std::slice::from_raw_parts(ptr, len))
    }
}

pub(crate) fn region_from_ffi(region: LtMlsRegion) -> RegionBounds {
    RegionBounds::new(
        region.min_x,
        region.max_x,
        region.min_y,
        region.max_y,
        region.min_z,
        region.max_z,
    )
}

pub(crate) fn cell_from_abi(cell: LtMlsCell) -> SurfaceCell {
    SurfaceCell::new(cell.x, cell.y, cell.z)
}

pub(crate) fn cell_to_abi(cell: SurfaceCell) -> LtMlsCell {
    LtMlsCell {
        x: cell.x,
        y: cell.y,
        z: cell.z,
    }
}

#[no_mangle]
/// # Safety
///
/// `buffer` must be a buffer returned by `lt_mls_extract_surfaces` and must
/// not be freed more than once.
pub unsafe extern "C" fn lt_mls_free_buffer(buffer: *mut LtMlsBuffer) {
    if buffer.is_null() {
        return;
    }
    let buffer = &mut *buffer;
    if !buffer.ptr.is_null() {
        let _ = Vec::from_raw_parts(buffer.ptr, buffer.len as usize, buffer.cap as usize);
    }
    *buffer = LtMlsBuffer::default();
}

#[no_mangle]
/// # Safety
/// The buffer must be returned by query_metric and must not be freed twice.
pub unsafe extern "C" fn lt_mls_free_pose_buffer(buffer: *mut LtMlsPoseBuffer) {
    if buffer.is_null() {
        return;
    }
    let buffer = &mut *buffer;
    if !buffer.ptr.is_null() {
        let _ = Vec::from_raw_parts(buffer.ptr, buffer.len as usize, buffer.cap as usize);
    }
    *buffer = LtMlsPoseBuffer::default();
}
