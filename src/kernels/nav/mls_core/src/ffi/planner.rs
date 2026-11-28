use crate::ffi::{
    lt_mls_free_pose_buffer, put_raw, read_slice, LtMlsArtifactHandle, LtMlsCell, LtMlsConfig,
    LtMlsGraphConfig, LtMlsPoseBuffer, LtMlsSliceConfig,
};
use crate::ground_query::LtMlsGroundConfig;
use crate::planner::{
    compute_metric_bounds, derive_surface_and_graph_config, has_surface_support,
    is_external_preblocked_at, is_inside_metric_bounds, is_step_within_limits,
    metric_connection_within_limits, no_go_intersects, plan_route, project_planning_slice,
    LtMlsExternalBlockedRegion, LtMlsPlanMeta, LtMlsPlannerConfig, LtMlsSliceOutput,
    LT_MLS_SLICE_OK,
};
use crate::route_check::{LtMlsCancelCheck, LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use crate::SurfaceCell;

// --- Struct-size ABI probes ---

#[no_mangle]
pub extern "C" fn lt_mls_config_size() -> u64 {
    std::mem::size_of::<LtMlsConfig>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_graph_config_size() -> u64 {
    std::mem::size_of::<LtMlsGraphConfig>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_ground_config_size() -> u64 {
    std::mem::size_of::<LtMlsGroundConfig>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_slice_config_size() -> u64 {
    std::mem::size_of::<LtMlsSliceConfig>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_pose_size() -> u64 {
    std::mem::size_of::<LtMlsPose>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_planner_config_size() -> u64 {
    std::mem::size_of::<LtMlsPlannerConfig>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_external_blocked_region_size() -> u64 {
    std::mem::size_of::<LtMlsExternalBlockedRegion>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_plan_meta_size() -> u64 {
    std::mem::size_of::<LtMlsPlanMeta>() as u64
}

#[no_mangle]
pub extern "C" fn lt_mls_slice_output_size() -> u64 {
    std::mem::size_of::<LtMlsSliceOutput>() as u64
}

// --- Upper-layer OctoPlanner3D C ABI ---

#[no_mangle]
/// # Safety
///
/// `cfg`, `out_surface`, and `out_graph` (when non-null) must be valid pointers.
/// At least one of `out_surface` or `out_graph` may be null if unneeded.
pub unsafe extern "C" fn lt_mls_planner_surface_config(
    cfg: *const LtMlsPlannerConfig,
    resolution: f64,
    out_surface: *mut LtMlsConfig,
    out_graph: *mut LtMlsGraphConfig,
) -> i32 {
    if cfg.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let (surface, graph) = derive_surface_and_graph_config(&*cfg, resolution)?;
        if !out_surface.is_null() {
            *out_surface = surface;
        }
        if !out_graph.is_null() {
            *out_graph = graph;
        }
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle`, `cfg`, and `out_bounds` must be valid pointers for the call.
/// Returns `1` when bounds are populated, `0` when unavailable, `< 0` on error.
pub unsafe extern "C" fn lt_mls_planner_metric_bounds(
    handle: *const LtMlsArtifactHandle,
    cfg: *const LtMlsPlannerConfig,
    resolution: f64,
    out_bounds: *mut LtMlsMetricRegion,
) -> i32 {
    if handle.is_null() || cfg.is_null() || out_bounds.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        match compute_metric_bounds(&(*handle).state, &*cfg, resolution) {
            Some(bounds) => {
                *out_bounds = bounds;
                Ok(1)
            }
            None => Ok(0),
        }
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `cfg` and `regions` (when `regions_len > 0`) must be valid for the call.
/// Returns `1` if intersected, `0` if clear, `< 0` on ABI error.
pub unsafe extern "C" fn lt_mls_planner_nogo_intersects(
    cfg: *const LtMlsPlannerConfig,
    resolution: f64,
    regions: *const LtMlsMetricRegion,
    regions_len: u64,
    from: LtMlsPoint,
    to: LtMlsPoint,
    radius: f64,
) -> i32 {
    if cfg.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        if !from.finite() || !to.finite() || !radius.is_finite() || radius < 0.0 {
            return Err(-2);
        }
        let regions = read_slice(regions, regions_len)?;
        Ok(i32::from(no_go_intersects(
            &*cfg, resolution, regions, from, to, radius,
        )))
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `cfg` and `regions` (when `regions_len > 0`) must be valid for the call.
/// Returns `1` if blocked, `0` if clear, `< 0` on ABI error.
pub unsafe extern "C" fn lt_mls_planner_external_preblocked(
    cfg: *const LtMlsPlannerConfig,
    resolution: f64,
    regions: *const LtMlsExternalBlockedRegion,
    regions_len: u64,
    point: LtMlsPoint,
) -> i32 {
    if cfg.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        if !point.finite() {
            return Err(-2);
        }
        let regions = read_slice(regions, regions_len)?;
        Ok(i32::from(is_external_preblocked_at(
            &*cfg, resolution, regions, point,
        )))
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` and `cfg` must be valid; `bounds` may be null if unavailable.
/// Returns `1` if supported, `0` if unsupported, `< 0` on ABI error.
pub unsafe extern "C" fn lt_mls_planner_has_surface_support(
    handle: *const LtMlsArtifactHandle,
    cfg: *const LtMlsPlannerConfig,
    resolution: f64,
    bounds: *const LtMlsMetricRegion,
    point: LtMlsPoint,
) -> i32 {
    if handle.is_null() || cfg.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let bounds = (!bounds.is_null()).then(|| *bounds);
        Ok(i32::from(has_surface_support(
            &(*handle).state,
            &*cfg,
            resolution,
            bounds,
            point,
        )))
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `cfg` must be a valid pointer. Returns `1` if within step/slope limits, `0` otherwise.
pub unsafe extern "C" fn lt_mls_planner_step_within_limits(
    cfg: *const LtMlsPlannerConfig,
    dx: f64,
    dy: f64,
    dz: f64,
) -> i32 {
    if cfg.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        if !dx.is_finite() || !dy.is_finite() || !dz.is_finite() {
            return Ok(0);
        }
        Ok(i32::from(is_step_within_limits(&*cfg, dx, dy, dz)))
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` and `cfg` must be valid pointers. Returns `1` if metric connection is allowed.
pub unsafe extern "C" fn lt_mls_planner_metric_connection_ok(
    handle: *const LtMlsArtifactHandle,
    cfg: *const LtMlsPlannerConfig,
    resolution: f64,
    from: LtMlsPoint,
    to: LtMlsPoint,
) -> i32 {
    if handle.is_null() || cfg.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        if !from.finite() || !to.finite() || !resolution.is_finite() || resolution <= 0.0 {
            return Ok(0);
        }
        Ok(i32::from(metric_connection_within_limits(
            &(*handle).state,
            &*cfg,
            resolution,
            from,
            to,
        )))
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `bounds` must be a valid pointer. Returns `1` if cell center lies inside bounds.
pub unsafe extern "C" fn lt_mls_planner_inside_bounds(
    bounds: *const LtMlsMetricRegion,
    resolution: f64,
    cell: LtMlsCell,
) -> i32 {
    if bounds.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        if !resolution.is_finite() || resolution <= 0.0 {
            return Ok(0);
        }
        Ok(i32::from(is_inside_metric_bounds(
            *bounds,
            SurfaceCell::new(cell.x, cell.y, cell.z),
            resolution,
        )))
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
/// # Safety
///
/// `handle`, `cfg`, `out_route`, and `out_meta` must be valid pointers. `bounds`
/// may be null when bounds are unavailable. Slice pointers must be valid when
/// their length is non-zero.
pub unsafe extern "C" fn lt_mls_planner_plan(
    handle: *const LtMlsArtifactHandle,
    cfg: *const LtMlsPlannerConfig,
    resolution: f64,
    bounds: *const LtMlsMetricRegion,
    start: LtMlsPose,
    goal: LtMlsPose,
    no_go_regions: *const LtMlsMetricRegion,
    no_go_len: u64,
    ext_regions: *const LtMlsExternalBlockedRegion,
    ext_len: u64,
    cancel: Option<LtMlsCancelCheck>,
    context: *mut std::ffi::c_void,
    out_route: *mut LtMlsPoseBuffer,
    out_meta: *mut LtMlsPlanMeta,
) -> i32 {
    if handle.is_null() || cfg.is_null() || out_route.is_null() || out_meta.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let no_go = read_slice(no_go_regions, no_go_len)?;
        let ext = read_slice(ext_regions, ext_len)?;
        let bounds = (!bounds.is_null()).then(|| *bounds);
        let out = &mut *out_route;
        lt_mls_free_pose_buffer(out);
        let (poses, meta) = plan_route(
            &(*handle).state,
            &*cfg,
            resolution,
            bounds,
            start,
            goal,
            no_go,
            ext,
            || cancel.is_some_and(|f| f(context) != 0),
        )?;
        *out_meta = meta;
        if !poses.is_empty() {
            put_raw(poses, &mut out.ptr, &mut out.len, &mut out.cap).map_err(|_| -3)?;
        }
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
/// # Safety
///
/// `handle`, `cfg`, and `out_slice` must be valid pointers. `bounds` may be null.
/// Slice pointers must be valid when their length is non-zero.
pub unsafe extern "C" fn lt_mls_planner_project_slice(
    handle: *const LtMlsArtifactHandle,
    cfg: *const LtMlsPlannerConfig,
    resolution: f64,
    bounds: *const LtMlsMetricRegion,
    reference_z: f64,
    max_cells: u64,
    no_go_regions: *const LtMlsMetricRegion,
    no_go_len: u64,
    ext_regions: *const LtMlsExternalBlockedRegion,
    ext_len: u64,
    cancel: Option<LtMlsCancelCheck>,
    context: *mut std::ffi::c_void,
    out_slice: *mut LtMlsSliceOutput,
) -> i32 {
    if handle.is_null() || cfg.is_null() || out_slice.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let no_go = read_slice(no_go_regions, no_go_len)?;
        let ext = read_slice(ext_regions, ext_len)?;
        let bounds = (!bounds.is_null()).then(|| *bounds);
        let out = &mut *out_slice;
        lt_mls_free_slice_output(out);
        let (cells, origin, rows, cols, status) = project_planning_slice(
            &(*handle).state,
            &*cfg,
            resolution,
            bounds,
            reference_z,
            max_cells,
            no_go,
            ext,
            || cancel.is_some_and(|f| f(context) != 0),
        )?;
        out.origin = origin;
        out.resolution = resolution;
        out.rows = rows;
        out.cols = cols;
        out.status = status;
        if status == LT_MLS_SLICE_OK && !cells.is_empty() {
            put_raw(cells, &mut out.ptr, &mut out.len, &mut out.cap).map_err(|_| -3)?;
        }
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `output` must be null or initialized by `lt_mls_planner_project_slice` and
/// must not be freed twice.
pub unsafe extern "C" fn lt_mls_free_slice_output(output: *mut LtMlsSliceOutput) {
    if output.is_null() {
        return;
    }
    let output = &mut *output;
    if !output.ptr.is_null() {
        let _ = Vec::from_raw_parts(output.ptr, output.len as usize, output.cap as usize);
    }
    *output = LtMlsSliceOutput::default();
}
