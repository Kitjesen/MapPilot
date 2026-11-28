use std::collections::HashSet;

use crate::ffi::{
    cell_from_abi, cell_to_abi, lt_mls_free_buffer, lt_mls_free_pose_buffer, put_buffer, put_raw,
    read_cells, LtMlsArtifactHandle, LtMlsBuffer, LtMlsCell, LtMlsPoseBuffer, LtMlsRegion,
    LtMlsSliceConfig, LT_MLS_QUERY_BUDGET, LT_MLS_QUERY_CANCELLED, LT_MLS_QUERY_EDGE_SEARCH,
    LT_MLS_QUERY_ENDPOINT_ATTACH, LT_MLS_QUERY_GOAL_ATTACH, LT_MLS_QUERY_NONE,
    LT_MLS_QUERY_START_ATTACH,
};
use crate::ground_query::{self, LtMlsGroundConfig};
use crate::query;
use crate::route_check::{
    self, LtMlsCancelCheck, LtMlsMetricConfig, LtMlsMetricRegion, LtMlsPoint, LtMlsPose,
};
use crate::{graph_cells, PlannerState, SurfaceCell};

pub type LtMlsSegmentCheck =
    unsafe extern "C" fn(LtMlsCell, LtMlsCell, u32, *mut std::ffi::c_void) -> i32;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtMlsGeometry {
    pub config: LtMlsMetricConfig,
    pub regions: *const LtMlsMetricRegion,
    pub regions_len: u64,
    pub preblocked: *const LtMlsCell,
    pub preblocked_len: u64,
    pub cancel: Option<LtMlsCancelCheck>,
    pub context: *mut std::ffi::c_void,
}

fn surface_column(cells: &[SurfaceCell], x: i32, y: i32) -> &[SurfaceCell] {
    let first = cells.partition_point(|cell| (cell.x, cell.y) < (x, y));
    let end = first + cells[first..].partition_point(|cell| (cell.x, cell.y) == (x, y));
    &cells[first..end]
}

#[no_mangle]
/// # Safety
///
/// `handle` and `result` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_below(
    handle: *const LtMlsArtifactHandle,
    x: i32,
    y: i32,
    z: i32,
    result: *mut i32,
) -> i32 {
    if handle.is_null() || result.is_null() {
        return -1;
    }
    let artifact = &*handle;
    let index = artifact
        .state
        .geometry_index
        .get_or_init(|| route_check::Index::new(&artifact.state));
    let Some(entries) = index.surface_entries(x, y) else {
        return 0;
    };
    let end = entries.partition_point(|&(sz, _)| sz <= z);
    match end.checked_sub(1) {
        Some(pos) => {
            *result = entries[pos].0;
            1
        }
        None => 0,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` must be a valid artifact pointer for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_inferred(
    handle: *const LtMlsArtifactHandle,
    x: i32,
    y: i32,
    min_z: i32,
    max_z: i32,
) -> i32 {
    if handle.is_null() {
        return -1;
    }
    let artifact = &*handle;
    if surface_column(&artifact.state.artifact.surface.inferred, x, y)
        .iter()
        .any(|cell| cell.z >= min_z && cell.z <= max_z)
    {
        1
    } else {
        0
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` must be a valid artifact pointer for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_occupied(
    handle: *const LtMlsArtifactHandle,
    x: i32,
    y: i32,
    min_z: i32,
    max_z: i32,
) -> i32 {
    if handle.is_null() {
        return -1;
    }
    let artifact = &*handle;
    if artifact.state.surface_source {
        return -2;
    }
    if min_z > max_z {
        return 0;
    }
    let index = artifact
        .state
        .geometry_index
        .get_or_init(|| route_check::Index::new(&artifact.state));
    let Some(levels) = index.occupied_levels(x, y) else {
        return 0;
    };
    let hit = if min_z == max_z {
        index.is_occupied(SurfaceCell::new(x, y, min_z))
    } else {
        let start = levels.partition_point(|&z| z < min_z);
        start < levels.len() && levels[start] <= max_z
    };
    i32::from(hit)
}

#[no_mangle]
/// # Safety
///
/// `handle` and `result` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_occupied_below(
    handle: *const LtMlsArtifactHandle,
    x: i32,
    y: i32,
    z: i32,
    result: *mut i32,
) -> i32 {
    if handle.is_null() || result.is_null() {
        return -1;
    }
    let artifact = &*handle;
    if artifact.state.surface_source {
        return -2;
    }
    let index = artifact
        .state
        .geometry_index
        .get_or_init(|| route_check::Index::new(&artifact.state));
    let Some(levels) = index.occupied_levels(x, y) else {
        return 0;
    };
    let end = levels.partition_point(|&oz| oz < z);
    match end.checked_sub(1) {
        Some(pos) => {
            *result = levels[pos];
            1
        }
        None => 0,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` must be a valid artifact pointer for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_region_occupied(
    handle: *const LtMlsArtifactHandle,
    region: LtMlsRegion,
) -> i32 {
    if handle.is_null() {
        return -1;
    }
    let artifact = &*handle;
    if artifact.state.surface_source {
        return -2;
    }
    if region.min_x > region.max_x || region.min_y > region.max_y || region.min_z > region.max_z {
        return 0;
    }
    let index = artifact
        .state
        .geometry_index
        .get_or_init(|| route_check::Index::new(&artifact.state));
    let occupied = index.occupied_grid();
    if let Some((gx0, gx1, gy0, gy1)) = occupied.dense_bounds() {
        let x0 = region.min_x.max(gx0);
        let x1 = region.max_x.min(gx1);
        let y0 = region.min_y.max(gy0);
        let y1 = region.max_y.min(gy1);
        if x0 > x1 || y0 > y1 {
            return 0;
        }
        let area = (i64::from(x1) - i64::from(x0) + 1) * (i64::from(y1) - i64::from(y0) + 1);
        if area <= artifact.state.occupied().len() as i64 * 2 {
            for y in y0..=y1 {
                for x in x0..=x1 {
                    if let Some(levels) = occupied.get(x, y) {
                        let pos = levels.partition_point(|&oz| oz < region.min_z);
                        if pos < levels.len() && levels[pos] <= region.max_z {
                            return 1;
                        }
                    }
                }
            }
            return 0;
        }
    }
    if artifact.state.occupied().iter().any(|cell| {
        cell.x >= region.min_x
            && cell.x <= region.max_x
            && cell.y >= region.min_y
            && cell.y <= region.max_y
            && cell.z >= region.min_z
            && cell.z <= region.max_z
    }) {
        1
    } else {
        0
    }
}

pub(crate) fn surface_height_at(
    index: &route_check::Index,
    x: i32,
    y: i32,
    expected_z: f64,
    tolerance: f64,
    resolution: f64,
) -> Option<f64> {
    let entries = index.surface_entries(x, y)?;
    let mut best = None;
    for &(cz, _) in entries {
        // Select the observed voxel interval with the existing standing-height tolerance.
        // Its exposed top remains the physical height returned to the caller.
        let bottom = f64::from(cz) * resolution;
        let value = f64::from(cz + 1) * resolution;
        let distance = (bottom - expected_z).max(0.0).max(expected_z - value);
        if distance > tolerance + 1e-7 {
            continue;
        }
        if distance <= 1e-7 {
            return Some(value);
        }
        if best.map_or(true, |(current, _)| distance < current) {
            best = Some((distance, value));
        }
    }
    best.map(|(_, value)| value)
}

#[no_mangle]
/// # Safety
///
/// `handle` and `result` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_height(
    handle: *const LtMlsArtifactHandle,
    x: i32,
    y: i32,
    expected_z: f64,
    tolerance: f64,
    resolution: f64,
    result: *mut f64,
) -> i32 {
    if handle.is_null() || result.is_null() {
        return -1;
    }
    if !expected_z.is_finite()
        || !tolerance.is_finite()
        || tolerance < 0.0
        || !resolution.is_finite()
        || resolution <= 0.0
    {
        return -2;
    }
    let artifact = &*handle;
    let index = artifact
        .state
        .geometry_index
        .get_or_init(|| route_check::Index::new(&artifact.state));
    match surface_height_at(index, x, y, expected_z, tolerance, resolution) {
        Some(value) => {
            *result = value;
            1
        }
        None => 0,
    }
}

#[inline]
fn occupied_in_z_range(levels: &[i32], low_z: i32, high_z: i32) -> bool {
    if levels.len() <= 8 {
        levels.iter().any(|&z| z >= low_z && z <= high_z)
    } else {
        let pos = levels.partition_point(|&z| z < low_z);
        pos < levels.len() && levels[pos] <= high_z
    }
}

#[inline]
fn column_has_surface_height(
    index: &route_check::Index,
    x: i32,
    y: i32,
    expected_z: f64,
    tolerance: f64,
    resolution: f64,
) -> bool {
    let Some(entries) = index.surface_entries(x, y) else {
        return false;
    };
    for &(cz, _) in entries {
        let bottom = f64::from(cz) * resolution;
        let value = f64::from(cz + 1) * resolution;
        let distance = (bottom - expected_z).max(0.0).max(expected_z - value);
        if distance <= tolerance + 1e-7 {
            return true;
        }
    }
    false
}

pub(crate) fn project_slice_cells(
    state: &PlannerState,
    cfg: LtMlsSliceConfig,
    mut cancel: impl FnMut() -> bool,
    out: &mut [u8],
) -> Result<i32, i32> {
    if state.surface_source
        || cfg.rows <= 0
        || cfg.cols <= 0
        || !cfg.resolution.is_finite()
        || cfg.resolution <= 0.0
        || !cfg.robot_radius.is_finite()
        || cfg.robot_radius < 0.0
        || !cfg.expected_ground.is_finite()
        || !cfg.support_tolerance.is_finite()
        || cfg.support_tolerance < 0.0
    {
        return Err(-2);
    }
    let rows = cfg.rows as usize;
    let cols = cfg.cols as usize;
    let total = rows.checked_mul(cols).ok_or(-3)?;
    if out.len() < total {
        return Err(-2);
    }
    let out = &mut out[..total];
    out.fill(0);
    if cancel() {
        return Ok(3);
    }

    let index = state
        .geometry_index
        .get_or_init(|| route_check::Index::new(state));
    let occupied = index.occupied_grid();
    let r = cfg.resolution;

    // Pass 1: scatter-dilate occupied slab `[low_z, high_z]` by exact disk offsets.
    if cfg.body_collision != 0 && cfg.low_z <= cfg.high_z {
        let radius_cells = ((cfg.robot_radius / r - 1e-9).ceil() as i32).max(0);
        let radius_sq = cfg.robot_radius * cfg.robot_radius;
        let mut disk_offsets = Vec::new();
        for dx in -radius_cells..=radius_cells {
            let fx = dx as f64 * r;
            for dy in -radius_cells..=radius_cells {
                let fy = dy as f64 * r;
                if fx * fx + fy * fy <= radius_sq + 1e-9 {
                    disk_offsets.push((dx, dy));
                }
            }
        }
        let mut gx_lo = cfg.min_x.saturating_sub(radius_cells);
        let mut gx_hi = cfg
            .min_x
            .saturating_add(cfg.cols - 1)
            .saturating_add(radius_cells);
        let mut gy_lo = cfg.min_y.saturating_sub(radius_cells);
        let mut gy_hi = cfg
            .min_y
            .saturating_add(cfg.rows - 1)
            .saturating_add(radius_cells);
        if let Some((bx0, bx1, by0, by1)) = occupied.dense_bounds() {
            gx_lo = gx_lo.max(bx0);
            gx_hi = gx_hi.min(bx1);
            gy_lo = gy_lo.max(by0);
            gy_hi = gy_hi.min(by1);
        }
        for gy in gy_lo..=gy_hi {
            if cancel() {
                return Ok(3);
            }
            for gx in gx_lo..=gx_hi {
                let Some(levels) = occupied.get(gx, gy) else {
                    continue;
                };
                if !occupied_in_z_range(levels, cfg.low_z, cfg.high_z) {
                    continue;
                }
                for &(dx, dy) in &disk_offsets {
                    let col = gx - dx - cfg.min_x;
                    let row = gy - dy - cfg.min_y;
                    if col >= 0 && col < cfg.cols && row >= 0 && row < cfg.rows {
                        out[row as usize * cols + col as usize] = 2;
                    }
                }
            }
        }
    }

    // Pass 2: check `ref_z_cell` occupancy (when not already covered by slab)
    // and O(1) ground support from `geometry_index.surface`.
    let check_ref_z =
        cfg.body_collision == 0 || cfg.ref_z_cell < cfg.low_z || cfg.ref_z_cell > cfg.high_z;
    for row in 0..rows {
        if cancel() {
            return Ok(3);
        }
        let y = cfg.min_y + row as i32;
        let row_off = row * cols;
        for col in 0..cols {
            let idx = row_off + col;
            if out[idx] == 2 {
                continue;
            }
            let x = cfg.min_x + col as i32;
            if check_ref_z && index.is_occupied(SurfaceCell::new(x, y, cfg.ref_z_cell)) {
                out[idx] = 2;
                continue;
            }
            if cfg.ground_support == 0
                || column_has_surface_height(
                    index,
                    x,
                    y,
                    cfg.expected_ground,
                    cfg.support_tolerance,
                    r,
                )
            {
                out[idx] = 1;
            }
        }
    }
    Ok(0)
}

#[no_mangle]
/// # Safety
///
/// `handle`, `config`, and `out_cells` (`out_cells_len >= rows * cols`) must be
/// valid for the duration of the call. Returns 0 on success, 3 on cancelled, or
/// negative on ABI/state error.
pub unsafe extern "C" fn lt_mls_artifact_project_slice(
    handle: *const LtMlsArtifactHandle,
    config: *const LtMlsSliceConfig,
    cancel: Option<LtMlsCancelCheck>,
    context: *mut std::ffi::c_void,
    out_cells: *mut u8,
    out_cells_len: u64,
) -> i32 {
    if handle.is_null() || config.is_null() || out_cells.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let cfg = *config;
        let len = usize::try_from(out_cells_len).map_err(|_| -3)?;
        let out = std::slice::from_raw_parts_mut(out_cells, len);
        project_slice_cells(
            &(*handle).state,
            cfg,
            || cancel.is_some_and(|f| f(context) != 0),
            out,
        )
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

unsafe fn legacy_query(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    max_snap_cells: i32,
    max_iterations: usize,
    blocked: &[SurfaceCell],
    route: *mut LtMlsBuffer,
) -> i32 {
    let route = &mut *route;
    lt_mls_free_buffer(route);
    let blocked = blocked.iter().copied().collect::<HashSet<_>>();
    let cells = graph_cells(&(*handle).state.artifact.surface);
    let nearest_distance = |target: LtMlsCell| {
        cells
            .iter()
            .map(|cell| {
                let dx = i64::from(cell.x) - i64::from(target.x);
                let dy = i64::from(cell.y) - i64::from(target.y);
                let dz = i64::from(cell.z) - i64::from(target.z);
                dx * dx + dy * dy + dz * dz
            })
            .min()
    };
    let start_distance = nearest_distance(start);
    let goal_distance = nearest_distance(goal);
    match query::plan(
        &(*handle).state,
        cell_from_abi(start),
        cell_from_abi(goal),
        max_snap_cells,
        max_iterations,
        false,
        |from, to, kind| {
            if kind == 3 {
                return 1;
            }
            if blocked.contains(&from) || blocked.contains(&to) {
                return 0;
            }
            let dx = i64::from(to.x) - i64::from(from.x);
            let dy = i64::from(to.y) - i64::from(from.y);
            let dz = i64::from(to.z) - i64::from(from.z);
            let distance = dx * dx + dy * dy + dz * dz;
            match kind {
                1 => i32::from(start_distance == Some(distance)),
                2 => i32::from(goal_distance == Some(distance)),
                _ => 1,
            }
        },
    ) {
        Ok(mut path) => {
            let start = cell_from_abi(start);
            let goal = cell_from_abi(goal);
            if path.first() != Some(&start) {
                path.insert(0, start);
            }
            if path.last() != Some(&goal) {
                path.push(goal);
            }
            put_buffer(path, route).map_or(-3, |_| 0)
        }
        Err(_) => -2,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` and `route` must be valid. The returned buffer belongs to the caller.
pub unsafe extern "C" fn lt_mls_artifact_query(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    route: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || route.is_null() {
        return -1;
    }
    legacy_query(handle, start, goal, i32::MAX, usize::MAX, &[], route)
}

#[no_mangle]
/// # Safety
///
/// `handle` and `route` must be valid. The returned buffer belongs to the caller.
pub unsafe extern "C" fn lt_mls_artifact_query_limited(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    max_snap_cells: i32,
    route: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || route.is_null() || max_snap_cells < 0 {
        return -1;
    }
    legacy_query(handle, start, goal, max_snap_cells, usize::MAX, &[], route)
}

#[no_mangle]
/// # Safety
///
/// `handle` and `route` must be valid. The returned buffer belongs to the caller.
pub unsafe extern "C" fn lt_mls_artifact_query_budgeted(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    max_snap_cells: i32,
    max_iterations: i32,
    route: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || route.is_null() || max_snap_cells < 0 || max_iterations < 1 {
        return -1;
    }
    legacy_query(
        handle,
        start,
        goal,
        max_snap_cells,
        max_iterations as usize,
        &[],
        route,
    )
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
/// # Safety
///
/// Input cells, `handle`, and `route` must be valid for the call.
pub unsafe extern "C" fn lt_mls_artifact_query_avoiding(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    max_snap_cells: i32,
    max_iterations: i32,
    blocked_cells: *const LtMlsCell,
    blocked_cells_len: u64,
    route: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || route.is_null() || max_snap_cells < 0 || max_iterations < 1 {
        return -1;
    }
    let blocked = match read_cells(blocked_cells, blocked_cells_len) {
        Ok(value) => value,
        Err(code) => return code,
    };
    legacy_query(
        handle,
        start,
        goal,
        max_snap_cells,
        max_iterations as usize,
        &blocked,
        route,
    )
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
/// # Safety
///
/// `handle`, callback context, and `route` must remain valid throughout the call.
/// Callback kinds are segment=0, start connector=1, goal connector=2, cancel poll=3.
/// Callback results are pass=1, blocked=0, cancel=-1. Query status is found=0,
/// exhausted=1, budget=2, cancelled=3. Negative status denotes invalid ABI input.
pub unsafe extern "C" fn lt_mls_artifact_query_checked(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    max_snap_cells: i32,
    max_iterations: i32,
    check: Option<LtMlsSegmentCheck>,
    context: *mut std::ffi::c_void,
    route: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || route.is_null() || max_snap_cells < 0 || max_iterations < 1 {
        return -1;
    }
    let Some(check) = check else {
        return -1;
    };
    let route = &mut *route;
    lt_mls_free_buffer(route);
    match query::plan(
        &(*handle).state,
        cell_from_abi(start),
        cell_from_abi(goal),
        max_snap_cells,
        max_iterations as usize,
        true,
        |from, to, kind| check(cell_to_abi(from), cell_to_abi(to), kind, context),
    ) {
        Ok(path) => put_buffer(path, route).map_or(-3, |_| 0),
        Err(
            query::QueryError::Exhausted
            | query::QueryError::StartUnreachable
            | query::QueryError::GoalUnreachable,
        ) => 1,
        Err(query::QueryError::Budget) => 2,
        Err(query::QueryError::Cancelled) => 3,
    }
}

pub(crate) unsafe fn metric_checker<'a>(
    state: &'a PlannerState,
    geometry: &'a LtMlsGeometry,
) -> Result<route_check::Checker<'a>, ()> {
    if geometry.regions_len > 0 && geometry.regions.is_null() {
        return Err(());
    }
    let regions_len = usize::try_from(geometry.regions_len).map_err(|_| ())?;
    let regions = if regions_len == 0 {
        &[]
    } else {
        std::slice::from_raw_parts(geometry.regions, regions_len)
    };
    let preblocked = read_cells(geometry.preblocked, geometry.preblocked_len).map_err(|_| ())?;
    route_check::prepare(
        state,
        geometry.config,
        regions,
        &preblocked,
        geometry.cancel,
        geometry.context,
    )
}

#[no_mangle]
/// # Safety
/// The handle, geometry buffers, output and callback context must be valid throughout this call.
pub unsafe extern "C" fn lt_mls_artifact_query_metric(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsPose,
    goal: LtMlsPose,
    max_snap_cells: i32,
    max_iterations: i32,
    geometry: *const LtMlsGeometry,
    route: *mut LtMlsPoseBuffer,
) -> i32 {
    if handle.is_null()
        || geometry.is_null()
        || route.is_null()
        || max_snap_cells < 0
        || max_iterations < 1
    {
        return -1;
    }
    if [start, goal]
        .iter()
        .any(|pose| !pose.point.finite() || (pose.has_yaw != 0 && !pose.yaw.is_finite()))
    {
        return -1;
    }
    let geometry = &*geometry;
    let checker = match metric_checker(&(*handle).state, geometry) {
        Ok(c) => c,
        Err(_) => return -2,
    };
    let config = geometry.config;
    let output = &mut *route;
    lt_mls_free_pose_buffer(output);
    let mut set_failure = |stage: u32, segment: i32, cell: SurfaceCell| {
        output.failure_stage = stage;
        output.failure_segment = segment;
        output.failure_cell = LtMlsCell {
            x: cell.x,
            y: cell.y,
            z: cell.z,
        };
    };
    let mut budget = query::Budget {
        remaining: max_iterations as usize,
    };
    let nominal_height = if config.support_height > 0.0 {
        config.support_height
    } else {
        0.5 * config.resolution
    };
    let cell = |pose: LtMlsPose| {
        SurfaceCell::new(
            (pose.point.x / config.resolution).floor() as i32,
            (pose.point.y / config.resolution).floor() as i32,
            ((pose.point.z - nominal_height) / config.resolution).round() as i32 - 1,
        )
    };
    let start_attachment = checker.column_surface(start.point);
    let goal_attachment = checker.column_surface(goal.point);
    let start_cell = start_attachment.unwrap_or_else(|| cell(start));
    let goal_cell = goal_attachment.unwrap_or_else(|| cell(goal));
    if !checker.stance_allowed(start.point) {
        set_failure(LT_MLS_QUERY_START_ATTACH, -1, start_cell);
        return 4;
    }
    // Keep a measured standing height instead of lowering the route to nominal.
    let height = start_attachment
        .map(|z| start.point.z - (z.z as f64 + 1.0) * config.resolution)
        .filter(|h| *h >= 0.0 && *h < 2.0 * nominal_height.max(config.resolution))
        .unwrap_or(nominal_height);
    let pose = |cell: SurfaceCell| LtMlsPose {
        point: LtMlsPoint {
            x: (cell.x as f64 + 0.5) * config.resolution,
            y: (cell.y as f64 + 0.5) * config.resolution,
            z: (cell.z as f64 + 1.0) * config.resolution + height,
        },
        ..LtMlsPose::default()
    };
    let same_xy = |a: LtMlsPoint, b: LtMlsPoint| {
        (a.x - b.x).abs() <= 1e-6 && (a.y - b.y).abs() <= 1e-6
    };
    let virtual_start = |cell: SurfaceCell| {
        start_attachment == Some(cell) && same_xy(start.point, pose(cell).point)
    };
    let virtual_goal =
        |cell: SurfaceCell| goal_attachment == Some(cell) && same_xy(goal.point, pose(cell).point);
    // When start or goal already sits on an admissible surface, stay on its
    // component rather than letting a wide snap radius jump across walls or gaps.
    let start_on_surface = start_attachment.filter(|&s| checker.stance_allowed(pose(s).point));
    let goal_on_surface = goal_attachment.filter(|&g| checker.stance_allowed(pose(g).point));
    // One arrival-consistent bound: the snapped terminal stays within the
    // task's XY acceptance and on the same vertical level as the request so an
    // off-surface snap cannot climb onto an obstacle top or another floor.
    let z_window = config.support_tolerance.max(0.5 * nominal_height) + config.resolution;
    let same_level = |stance: LtMlsPoint, target: LtMlsPoint| {
        (stance.z - target.z).abs() <= z_window + 1e-6
    };
    let goal_reachable = |point: LtMlsPoint| {
        same_level(point, goal.point)
            && (config.goal_xy_tolerance <= 0.0
                || (point.x - goal.point.x).hypot(point.y - goal.point.y)
                    <= config.goal_xy_tolerance + 1e-6)
    };
    let mut query_stage = query::QueryStage::None;
    // The prepared graph already encodes support, step and slope. Searching it
    // applies only policy (bounds, no-go, temporary blocks), as DimOS does.
    let path = match query::plan_budgeted_with_stage(
        &(*handle).state,
        start_cell,
        goal_cell,
        max_snap_cells,
        &mut budget,
        false,
        &mut query_stage,
        |a, b, kind| {
            if geometry
                .cancel
                .is_some_and(|cancel| cancel(geometry.context) != 0)
            {
                return -1;
            }
            i32::from(match kind {
                3 => true,
                1 => match start_on_surface {
                    Some(s) => b == s,
                    None => {
                        let stance = pose(b).point;
                        same_level(stance, start.point)
                            && checker.step_and_slope_allowed(start.point, stance)
                            && checker.segment_allowed(start.point, stance)
                            && checker.endpoint_line_clear(start.point, stance)
                    }
                },
                2 => match goal_on_surface {
                    Some(g) => a == g,
                    None => {
                        let stance = pose(a).point;
                        goal_reachable(stance)
                            && checker.segment_allowed(stance, goal.point)
                            && checker.endpoint_line_clear(stance, goal.point)
                    }
                },
                _ => {
                    checker.stance_allowed(pose(a).point)
                        && checker.segment_allowed(pose(a).point, pose(b).point)
                        && checker.step_and_slope_allowed(pose(a).point, pose(b).point)
                }
            })
        },
    ) {
        Ok(path) => path,
        Err(query::QueryError::Exhausted) => {
            let stage = match query_stage {
                query::QueryStage::StartAttach => LT_MLS_QUERY_START_ATTACH,
                query::QueryStage::GoalAttach => LT_MLS_QUERY_GOAL_ATTACH,
                query::QueryStage::EndpointAttach => LT_MLS_QUERY_ENDPOINT_ATTACH,
                _ => LT_MLS_QUERY_EDGE_SEARCH,
            };
            set_failure(stage, -1, start_cell);
            return 1;
        }
        Err(query::QueryError::StartUnreachable) => {
            set_failure(LT_MLS_QUERY_START_ATTACH, -1, start_cell);
            return 4;
        }
        Err(query::QueryError::GoalUnreachable) => {
            set_failure(LT_MLS_QUERY_GOAL_ATTACH, -1, goal_cell);
            return 5;
        }
        Err(query::QueryError::Budget) => {
            set_failure(LT_MLS_QUERY_BUDGET, -1, start_cell);
            return 2;
        }
        Err(query::QueryError::Cancelled) => {
            set_failure(LT_MLS_QUERY_CANCELLED, -1, start_cell);
            return 3;
        }
    };
    let mut poses = Vec::with_capacity(path.len() + 2);
    poses.push(start);
    poses.extend(path.iter().copied().map(pose));
    let last = *path.last().unwrap();
    // A goal on the reached column keeps its requested XY/yaw while aligning Z
    // to the reached surface's standing height so downstream 3D local planners
    // do not descend into the ground-inflation layer.
    if goal_attachment == Some(last) {
        if virtual_goal(last) {
            poses.pop();
        }
        let surface_z = (last.z as f64 + 1.0) * config.resolution + height;
        let mut terminal = goal;
        if (terminal.point.z - surface_z).abs() > config.support_tolerance + 1e-6 {
            terminal.point.z = surface_z;
        }
        poses.push(terminal);
    }
    if virtual_start(path[0]) && poses.len() > 2 {
        poses.remove(1);
    }
    put_raw(poses, &mut output.ptr, &mut output.len, &mut output.cap).map_or(-3, |_| 0)
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
/// # Safety
///
/// `handle`, `config`, `route`, `blocked_regions` (when len > 0), and `context`
/// must remain valid for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_query_ground(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsPose,
    goal: LtMlsPose,
    config: *const LtMlsGroundConfig,
    blocked_regions: *const LtMlsMetricRegion,
    blocked_regions_len: u64,
    cancel: Option<LtMlsCancelCheck>,
    context: *mut std::ffi::c_void,
    route: *mut LtMlsPoseBuffer,
) -> i32 {
    if handle.is_null()
        || config.is_null()
        || route.is_null()
        || (blocked_regions_len > 0 && blocked_regions.is_null())
    {
        return -1;
    }
    if [start, goal]
        .iter()
        .any(|pose| !pose.point.finite() || (pose.has_yaw != 0 && !pose.yaw.is_finite()))
    {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let regions_len = usize::try_from(blocked_regions_len).map_err(|_| -3)?;
        let regions = if regions_len == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(blocked_regions, regions_len)
        };
        let cfg = *config;
        if !ground_query::validate_config(&cfg, regions) {
            return Err(-2);
        }
        let output = &mut *route;
        lt_mls_free_pose_buffer(output);
        let query_result = (*handle)
            .state
            .query_ground(start, goal, cfg, regions, || {
                cancel.is_some_and(|f| f(context) != 0)
            });
        match query_result {
            Ok(poses) => put_raw(poses, &mut output.ptr, &mut output.len, &mut output.cap)
                .map_or(Err(-3), |_| Ok(0)),
            Err(fail) => {
                output.failure_stage = match fail.stage {
                    query::QueryStage::StartAttach => LT_MLS_QUERY_START_ATTACH,
                    query::QueryStage::GoalAttach => LT_MLS_QUERY_GOAL_ATTACH,
                    query::QueryStage::EndpointAttach => LT_MLS_QUERY_ENDPOINT_ATTACH,
                    query::QueryStage::EdgeSearch => LT_MLS_QUERY_EDGE_SEARCH,
                    query::QueryStage::None => LT_MLS_QUERY_NONE,
                };
                output.failure_segment = -1;
                output.failure_cell = LtMlsCell {
                    x: fail.cell.x,
                    y: fail.cell.y,
                    z: fail.cell.z,
                };
                Ok(match fail.error {
                    query::QueryError::Exhausted => 1,
                    query::QueryError::Budget => {
                        output.failure_stage = LT_MLS_QUERY_BUDGET;
                        2
                    }
                    query::QueryError::Cancelled => {
                        output.failure_stage = LT_MLS_QUERY_CANCELLED;
                        3
                    }
                    query::QueryError::StartUnreachable => {
                        output.failure_stage = LT_MLS_QUERY_START_ATTACH;
                        4
                    }
                    query::QueryError::GoalUnreachable => {
                        output.failure_stage = LT_MLS_QUERY_GOAL_ATTACH;
                        5
                    }
                })
            }
        }
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}
