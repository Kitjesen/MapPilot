use crate::cache::{self, CacheMeta};
use crate::ffi::graph::graph_component_count;
use crate::ffi::{
    lt_mls_free_buffer, put_buffer, read_cells, region_from_ffi, LtMlsArtifactHandle,
    LtMlsArtifactSummary, LtMlsBuffer, LtMlsCacheMeta, LtMlsCell, LtMlsConfig, LtMlsGraphConfig,
    LtMlsRegion, LtMlsUpdateReport,
};
use crate::{
    extract_surfaces_with_free, GraphConfig, LtMlsMetricRegion, PlannerState, SurfaceCell,
    SurfaceConfig,
};

#[no_mangle]
/// # Safety
///
/// All input buffers must point to readable cells for the duration of the call.
/// `out` must be a valid writable handle pointer and is initialized on success.
pub unsafe extern "C" fn lt_mls_artifact_create(
    occupied: *const LtMlsCell,
    occupied_len: u64,
    known_free: *const LtMlsCell,
    known_free_len: u64,
    surface_config: *const LtMlsConfig,
    graph_config: *const LtMlsGraphConfig,
    revision: u64,
    out: *mut *mut LtMlsArtifactHandle,
) -> i32 {
    if surface_config.is_null() || graph_config.is_null() || out.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let occupied = read_cells(occupied, occupied_len)?;
        let known_free = read_cells(known_free, known_free_len)?;
        let surface_config = *surface_config;
        let graph_config = *graph_config;
        if surface_config.clearance_cells < 0
            || !surface_config.closing_radius_cells.is_finite()
            || surface_config.closing_radius_cells < 0.0
            || graph_config.node_spacing_cells < 1
            || graph_config.max_link_cells < 1
        {
            return Err(-2);
        }
        let state = PlannerState::new(
            occupied,
            known_free,
            SurfaceConfig {
                clearance_cells: surface_config.clearance_cells,
                closing_passes: surface_config.closing_passes,
                closing_radius_cells: surface_config.closing_radius_cells,
            },
            GraphConfig {
                node_spacing_cells: graph_config.node_spacing_cells,
                max_link_cells: graph_config.max_link_cells,
                wall_clearance_cells: graph_config.wall_clearance_cells,
                wall_buffer_cells: graph_config.wall_buffer_cells,
                wall_buffer_weight: graph_config.wall_buffer_weight,
                step_penalty_weight: graph_config.step_penalty_weight,
                max_slope: graph_config.max_slope,
                max_step_cells: graph_config.max_step_cells,
                horizontal_hop_cells: graph_config.horizontal_hop_cells,
            },
        );
        *out = Box::into_raw(Box::new(LtMlsArtifactHandle { state, revision }));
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
/// `observed` and `inferred` must point to readable cells for the duration of
/// the call. `graph_config` and `out` must be valid writable/readable pointers.
pub unsafe extern "C" fn lt_mls_artifact_create_from_surface(
    observed: *const LtMlsCell,
    observed_len: u64,
    inferred: *const LtMlsCell,
    inferred_len: u64,
    graph_config: *const LtMlsGraphConfig,
    revision: u64,
    out: *mut *mut LtMlsArtifactHandle,
) -> i32 {
    if graph_config.is_null() || out.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let observed = read_cells(observed, observed_len)?;
        let inferred = read_cells(inferred, inferred_len)?;
        let graph_config = *graph_config;
        if graph_config.node_spacing_cells < 1 || graph_config.max_link_cells < 1 {
            return Err(-2);
        }
        let state = PlannerState::from_surface(
            observed,
            inferred,
            GraphConfig {
                node_spacing_cells: graph_config.node_spacing_cells,
                max_link_cells: graph_config.max_link_cells,
                wall_clearance_cells: graph_config.wall_clearance_cells,
                wall_buffer_cells: graph_config.wall_buffer_cells,
                wall_buffer_weight: graph_config.wall_buffer_weight,
                step_penalty_weight: graph_config.step_penalty_weight,
                max_slope: graph_config.max_slope,
                max_step_cells: graph_config.max_step_cells,
                horizontal_hop_cells: graph_config.horizontal_hop_cells,
            },
        );
        *out = Box::into_raw(Box::new(LtMlsArtifactHandle { state, revision }));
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
/// `pcd_path` must be a valid NUL-terminated UTF-8 file path. `surface_config`,
/// `graph_config`, and `out` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_create_from_pcd(
    pcd_path: *const std::ffi::c_char,
    resolution: f64,
    surface_config: *const LtMlsConfig,
    graph_config: *const LtMlsGraphConfig,
    revision: u64,
    out: *mut *mut LtMlsArtifactHandle,
) -> i32 {
    if pcd_path.is_null() || surface_config.is_null() || graph_config.is_null() || out.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let path_str = std::ffi::CStr::from_ptr(pcd_path)
            .to_str()
            .map_err(|_| -2)?;
        let surface_config = *surface_config;
        let graph_config = *graph_config;
        if !resolution.is_finite()
            || resolution <= 0.0
            || surface_config.clearance_cells < 0
            || !surface_config.closing_radius_cells.is_finite()
            || surface_config.closing_radius_cells < 0.0
            || graph_config.node_spacing_cells < 1
            || graph_config.max_link_cells < 1
        {
            return Err(-2);
        }
        let state = PlannerState::from_pcd_path(
            path_str,
            resolution,
            SurfaceConfig {
                clearance_cells: surface_config.clearance_cells,
                closing_passes: surface_config.closing_passes,
                closing_radius_cells: surface_config.closing_radius_cells,
            },
            GraphConfig {
                node_spacing_cells: graph_config.node_spacing_cells,
                max_link_cells: graph_config.max_link_cells,
                wall_clearance_cells: graph_config.wall_clearance_cells,
                wall_buffer_cells: graph_config.wall_buffer_cells,
                wall_buffer_weight: graph_config.wall_buffer_weight,
                step_penalty_weight: graph_config.step_penalty_weight,
                max_slope: graph_config.max_slope,
                max_step_cells: graph_config.max_step_cells,
                horizontal_hop_cells: graph_config.horizontal_hop_cells,
            },
        )
        .map_err(|_| -5)?;
        *out = Box::into_raw(Box::new(LtMlsArtifactHandle { state, revision }));
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

unsafe fn read_cache_meta<'a>(meta: *const LtMlsCacheMeta) -> Result<CacheMeta<'a>, i32> {
    if meta.is_null() {
        return Err(-1);
    }
    let meta = &*meta;
    if meta.map_id.is_null()
        || meta.frame_id.is_null()
        || (meta.profile_len > 0 && meta.profile.is_null())
    {
        return Err(-1);
    }
    let map_id = std::ffi::CStr::from_ptr(meta.map_id)
        .to_str()
        .map_err(|_| -2)?;
    let frame_id = std::ffi::CStr::from_ptr(meta.frame_id)
        .to_str()
        .map_err(|_| -2)?;
    let profile_len = usize::try_from(meta.profile_len).map_err(|_| -3)?;
    let profile = if profile_len == 0 {
        &[]
    } else {
        std::slice::from_raw_parts(meta.profile, profile_len)
    };
    if profile.iter().any(|v| v.is_nan()) {
        return Err(-2);
    }
    Ok(CacheMeta {
        map_id,
        content_epoch: meta.content_epoch,
        frame_id,
        source_file_size: meta.source_file_size,
        source_mtime_ns: meta.source_mtime_ns,
        profile,
    })
}

#[no_mangle]
/// # Safety
///
/// `handle`, `path`, and `meta` (including its string and profile pointers) must
/// remain valid for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_save_file(
    handle: *const LtMlsArtifactHandle,
    path: *const std::ffi::c_char,
    meta: *const LtMlsCacheMeta,
) -> i32 {
    if handle.is_null() || path.is_null() || meta.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let path_str = std::ffi::CStr::from_ptr(path).to_str().map_err(|_| -2)?;
        let cache_meta = read_cache_meta(meta)?;
        let handle = &*handle;
        cache::save_to_file(
            &handle.state,
            handle.revision,
            std::path::Path::new(path_str),
            &cache_meta,
        )
        .map_err(|err| match err {
            cache::CacheError::Corrupt => -2,
            _ => -5,
        })?;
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
/// `path`, `expected_meta`, and `out` must remain valid for the duration of the call.
/// Returns 0 on cache hit (`*out` populated), 1 on cache miss/mismatch/corrupt, < 0 on ABI error.
pub unsafe extern "C" fn lt_mls_artifact_load_file(
    path: *const std::ffi::c_char,
    expected_meta: *const LtMlsCacheMeta,
    out: *mut *mut LtMlsArtifactHandle,
) -> i32 {
    if path.is_null() || expected_meta.is_null() || out.is_null() {
        return -1;
    }
    *out = std::ptr::null_mut();
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let path_str = std::ffi::CStr::from_ptr(path).to_str().map_err(|_| -2)?;
        let meta = read_cache_meta(expected_meta)?;
        match cache::load_from_file(std::path::Path::new(path_str), &meta) {
            Ok((state, revision)) => {
                *out = Box::into_raw(Box::new(LtMlsArtifactHandle { state, revision }));
                Ok(0)
            }
            Err(_) => Ok(1),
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
/// `handle` and `out_bounds` must be valid pointers for the duration of the call.
/// Returns `1` when metric bounds are populated, `0` when unavailable, or `-1` on null pointers.
pub unsafe extern "C" fn lt_mls_artifact_bounds(
    handle: *const LtMlsArtifactHandle,
    out_bounds: *mut LtMlsMetricRegion,
) -> i32 {
    if handle.is_null() || out_bounds.is_null() {
        return -1;
    }
    match (*handle).state.bounds() {
        Some(bounds) => {
            *out_bounds = LtMlsMetricRegion {
                min: bounds.min,
                max: bounds.max,
            };
            1
        }
        None => 0,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` must be null or a handle returned by `lt_mls_artifact_create` that
/// has not already been freed.
pub unsafe extern "C" fn lt_mls_artifact_free(handle: *mut LtMlsArtifactHandle) {
    if !handle.is_null() {
        drop(Box::from_raw(handle));
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` and `summary` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_summary(
    handle: *const LtMlsArtifactHandle,
    summary: *mut LtMlsArtifactSummary,
) -> i32 {
    if handle.is_null() || summary.is_null() {
        return -1;
    }
    let handle = &*handle;
    let artifact = handle.state.artifact();
    *summary = LtMlsArtifactSummary {
        revision: handle.revision,
        observed_surface_count: artifact.surface.observed.len() as u64,
        inferred_surface_count: artifact.surface.inferred.len() as u64,
        node_count: artifact.graph.nodes.len() as u64,
        edge_count: artifact.graph.edges.len() as u64,
        component_count: graph_component_count(&artifact.graph) as u64,
    };
    0
}

#[no_mangle]
/// # Safety
///
/// `handle` and output buffers must be valid. Existing output buffers are freed
/// before replacement.
pub unsafe extern "C" fn lt_mls_artifact_surfaces(
    handle: *const LtMlsArtifactHandle,
    observed: *mut LtMlsBuffer,
    inferred: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || observed.is_null() || inferred.is_null() {
        return -1;
    }
    let handle = &*handle;
    let observed = &mut *observed;
    let inferred = &mut *inferred;
    lt_mls_free_buffer(observed);
    lt_mls_free_buffer(inferred);
    if put_buffer(handle.state.artifact().surface.observed.clone(), observed).is_err() {
        return -3;
    }
    if put_buffer(handle.state.artifact().surface.inferred.clone(), inferred).is_err() {
        lt_mls_free_buffer(observed);
        return -3;
    }
    0
}

#[no_mangle]
/// # Safety
///
/// The handle, config and nonempty cell buffers must remain valid for the call.
pub unsafe extern "C" fn lt_mls_artifact_set_geometry(
    handle: *mut LtMlsArtifactHandle,
    occupied: *const LtMlsCell,
    occupied_len: u64,
    known_free: *const LtMlsCell,
    known_free_len: u64,
    config: *const LtMlsConfig,
) -> i32 {
    if handle.is_null() || config.is_null() {
        return -1;
    }
    let config = *config;
    if config.clearance_cells < 0
        || !config.closing_radius_cells.is_finite()
        || config.closing_radius_cells < 0.0
    {
        return -2;
    }
    let occupied = match read_cells(occupied, occupied_len) {
        Ok(c) => c,
        Err(e) => return e,
    };
    let known_free = match read_cells(known_free, known_free_len) {
        Ok(c) => c,
        Err(e) => return e,
    };
    (*handle).state.set_geometry(
        occupied,
        known_free,
        SurfaceConfig {
            clearance_cells: config.clearance_cells,
            closing_passes: config.closing_passes,
            closing_radius_cells: config.closing_radius_cells,
        },
    );
    0
}

#[no_mangle]
/// # Safety
///
/// All buffers and the handle must be valid for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_update(
    handle: *mut LtMlsArtifactHandle,
    region: LtMlsRegion,
    replacement_occupied: *const LtMlsCell,
    replacement_occupied_len: u64,
    replacement_known_free: *const LtMlsCell,
    replacement_known_free_len: u64,
    report: *mut LtMlsUpdateReport,
) -> i32 {
    if handle.is_null() || report.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let handle = &mut *handle;
        let occupied = read_cells(replacement_occupied, replacement_occupied_len)?;
        let known_free = read_cells(replacement_known_free, replacement_known_free_len)?;
        let raw = handle
            .state
            .update_region(region_from_ffi(region), &occupied, &known_free)
            .map_err(|_| -2)?;
        handle.revision = handle.revision.saturating_add(1);
        *report = LtMlsUpdateReport {
            revision: handle.revision,
            surface_cells_rebuilt: raw.surface_cells_rebuilt as u64,
            affected_nodes: raw.affected_nodes as u64,
            affected_edges: raw.affected_edges as u64,
            preserved_nodes: raw.preserved_nodes as u64,
            preserved_edges: raw.preserved_edges as u64,
            reused_nodes: raw.reused_nodes as u64,
            new_nodes: raw.new_nodes as u64,
            removed_nodes: raw.removed_nodes as u64,
            reused_edges: raw.reused_edges as u64,
            rebuilt_edges: raw.rebuilt_edges as u64,
            route_replan_required: raw.route_replan_required as u8,
            graph_rebuilt_globally: raw.graph_rebuilt_globally as u8,
        };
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
/// `handle`, `cleared_cells_out`, and `report` must be valid writable pointers;
/// `columns` must point to `columns_len` readable entries when `columns_len > 0`.
pub unsafe extern "C" fn lt_mls_artifact_clear_observed(
    handle: *mut LtMlsArtifactHandle,
    columns: *const super::LtMlsClearedColumn,
    columns_len: u64,
    cleared_cells_out: *mut u64,
    report: *mut LtMlsUpdateReport,
) -> i32 {
    if handle.is_null() || cleared_cells_out.is_null() || report.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let handle = &mut *handle;
        let raw_cols = super::read_slice(columns, columns_len)?;
        let cols: Vec<(i32, i32, i32, i32, i32)> = raw_cols
            .iter()
            .map(|c| (c.x, c.y, c.floor_z, c.clear_min_z, c.clear_max_z))
            .collect();
        let (changed, maybe_report) = handle
            .state
            .clear_observed_columns(&cols)
            .map_err(|_| -2)?;
        *cleared_cells_out = changed as u64;
        if let Some(raw) = maybe_report {
            handle.revision = handle.revision.saturating_add(1);
            *report = LtMlsUpdateReport {
                revision: handle.revision,
                surface_cells_rebuilt: raw.surface_cells_rebuilt as u64,
                affected_nodes: raw.affected_nodes as u64,
                affected_edges: raw.affected_edges as u64,
                preserved_nodes: raw.preserved_nodes as u64,
                preserved_edges: raw.preserved_edges as u64,
                reused_nodes: raw.reused_nodes as u64,
                new_nodes: raw.new_nodes as u64,
                removed_nodes: raw.removed_nodes as u64,
                reused_edges: raw.reused_edges as u64,
                rebuilt_edges: raw.rebuilt_edges as u64,
                route_replan_required: raw.route_replan_required as u8,
                graph_rebuilt_globally: raw.graph_rebuilt_globally as u8,
            };
        } else {
            *report = LtMlsUpdateReport {
                revision: handle.revision,
                ..LtMlsUpdateReport::default()
            };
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
/// `occupied` must point to `occupied_len` readable cells. `config`, `observed`
/// and `inferred` must be valid writable pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_extract_surfaces(
    occupied: *const LtMlsCell,
    occupied_len: u64,
    known_free: *const LtMlsCell,
    known_free_len: u64,
    config: *const LtMlsConfig,
    observed: *mut LtMlsBuffer,
    inferred: *mut LtMlsBuffer,
) -> i32 {
    if occupied.is_null()
        || (known_free_len > 0 && known_free.is_null())
        || config.is_null()
        || observed.is_null()
        || inferred.is_null()
    {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let config = *config;
        if config.clearance_cells < 0
            || !config.closing_radius_cells.is_finite()
            || config.closing_radius_cells < 0.0
        {
            return Err(-2);
        }
        let len = usize::try_from(occupied_len).map_err(|_| -3)?;
        let input = std::slice::from_raw_parts(occupied, len);
        let cells: Vec<SurfaceCell> = input
            .iter()
            .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z))
            .collect();
        let free_len = usize::try_from(known_free_len).map_err(|_| -3)?;
        let free = if free_len == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(known_free, free_len)
        };
        let free_cells: Vec<SurfaceCell> = free
            .iter()
            .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z))
            .collect();
        let map = extract_surfaces_with_free(
            &cells,
            &free_cells,
            SurfaceConfig {
                clearance_cells: config.clearance_cells,
                closing_passes: config.closing_passes,
                closing_radius_cells: config.closing_radius_cells,
            },
        );
        let observed_output = &mut *observed;
        let inferred_output = &mut *inferred;
        *observed_output = LtMlsBuffer::default();
        *inferred_output = LtMlsBuffer::default();
        put_buffer(map.observed, observed_output).map_err(|_| -3)?;
        if put_buffer(map.inferred, inferred_output).is_err() {
            lt_mls_free_buffer(observed_output);
            return Err(-3);
        }
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}
