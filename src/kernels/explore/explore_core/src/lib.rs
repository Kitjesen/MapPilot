//! LingTu zero-dependency Rust autonomous exploration kernel (`lingtu_explore_core_rs`).
//!
//! Conforms to `src/kernels/CONTRACT.md`:
//! - `std`-only, zero external crates (`staticlib` + `rlib`)
//! - `#[forbid(unsafe_code)]` on all pure algorithm modules (`frontier`, `keypose_graph`, `tare_policy`, `semantic_views`)
//! - Non-unwinding `extern "C"` boundary (`catch_unwind`, entry null/bounds/overflow checks, struct-size probes, RAII handles, `lt_explore_last_error`)

#[forbid(unsafe_code)]
pub mod frontier;
#[forbid(unsafe_code)]
pub mod keypose_graph;
#[forbid(unsafe_code)]
pub mod semantic_views;
#[forbid(unsafe_code)]
pub mod tare_policy;

use std::cell::RefCell;
use std::ffi::{c_char, c_void};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

pub use frontier::{
    analyze_frontiers, cell_to_world, has_free_line_of_sight, world_to_cell, FrontierAnalysis,
    FrontierCluster, GridView, LtExploreCell, LtExplorePose2D, CELL_FREE, CELL_OCCUPIED,
    CELL_UNKNOWN,
};
pub use keypose_graph::{KeyposeGraph, LtExploreKeyposeConfig, LtExploreKeyposeStats};
pub use semantic_views::{propose_semantic_views, LtExploreCameraView, SemanticViewProposals};
pub use tare_policy::{
    DirectedTarget, ExploreDecision, ExploreDiagnostics, ExploreInput, ExploreMapIdentity,
    LtExploreCandidate, LtExploreTareConfig, TarePolicy,
};

pub const LT_EXPLORE_CORE_ABI_VERSION: u32 = 1;

pub const LT_EXPLORE_OK: i32 = 0;
pub const LT_EXPLORE_ERR_NULL_PTR: i32 = -1;
pub const LT_EXPLORE_ERR_INVALID_ARG: i32 = -2;
pub const LT_EXPLORE_ERR_CAPACITY: i32 = -3;
pub const LT_EXPLORE_ERR_REJECTED: i32 = -4;
pub const LT_EXPLORE_ERR_PANIC: i32 = -255;

pub type LtExploreCancelCallback = Option<unsafe extern "C" fn(*const c_void) -> u8>;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtExploreGridView {
    pub width: i32,
    pub height: i32,
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub cells: *const i8,
    pub cells_len: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtExploreFrontierSummary {
    pub valid: u8,
    pub resource_limited: u8,
    pub robot_cell: LtExploreCell,
    pub cell_count: usize,
    pub cluster_count: usize,
    pub reachable_free_cells: usize,
    pub frontier_cells: usize,
    pub reason: [c_char; 64],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtExploreFrontierClusterMeta {
    pub id: u64,
    pub centroid: LtExploreCell,
    pub cell_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtExploreMapIdentityView {
    pub frame_id: *const c_char,
    pub frame_id_len: usize,
    pub session_id: *const c_char,
    pub session_id_len: usize,
    pub map_id: *const c_char,
    pub map_id_len: usize,
    pub map_content_epoch: i64,
    pub reset_epoch: u64,
    pub generation: u64,
    pub live: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtExploreInputView {
    pub exploration_grid: LtExploreGridView,
    pub live_observation_grid: LtExploreGridView,
    pub has_live_observation_grid: u8,
    pub robot_pose: LtExplorePose2D,
    pub visited_goals: *const LtExplorePose2D,
    pub visited_goals_len: usize,
    pub stamp_s: f64,
    pub map_frame: *const c_char,
    pub map_frame_len: usize,
    pub directed_target_x: f64,
    pub directed_target_y: f64,
    pub has_directed_target: u8,
    pub directed_intent_revision: u64,
    pub map: LtExploreMapIdentityView,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtExploreDiagnostics {
    pub map_content_epoch: i64,
    pub reset_epoch: u64,
    pub generation: u64,
    pub accepted_generation: u64,
    pub accepted_intent_revision: u64,
    pub reachable_free_cells: usize,
    pub frontier_cells: usize,
    pub frontier_clusters: usize,
    pub keypose_nodes: usize,
    pub keypose_edges: usize,
    pub covered_cells: usize,
    pub covered_reachable_cells: usize,
    pub uncovered_reachable_cells: usize,
    pub route_targets: usize,
    pub reset_count: usize,
    pub coverage_ratio: f64,
    pub route_length_m: f64,
    pub planning_time_ms: f64,
    pub state_committed: u8,
    pub phase: [c_char; 32],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtExploreDecisionSummary {
    pub has_goal: u8,
    pub done: u8,
    pub goal_x: f64,
    pub goal_y: f64,
    pub goal_z: f64,
    pub goal_yaw: f64,
    pub candidate_count: usize,
    pub route_count: usize,
    pub reason: [c_char; 64],
    pub diagnostics: LtExploreDiagnostics,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtExploreSemanticSummary {
    pub map_valid: u8,
    pub geometry_exhausted: u8,
    pub candidate_count: usize,
    pub reason: [c_char; 64],
    pub diagnostics: LtExploreDiagnostics,
}

pub struct LtExploreFrontierResultHandle {
    analysis: FrontierAnalysis,
}

pub struct LtExploreKeyposeGraphHandle {
    graph: KeyposeGraph,
}

pub struct LtExploreTareHandle {
    policy: TarePolicy,
    last_candidates: Vec<LtExploreCandidate>,
    last_route: Vec<LtExplorePose2D>,
}

pub struct LtExploreSemanticResultHandle {
    proposals: SemanticViewProposals,
}

const TARE_NAME_CSTR: &[u8] = b"tare_hierarchical\0";

thread_local! {
    static LAST_ERROR: RefCell<[u8; 256]> = const { RefCell::new([0u8; 256]) };
}

fn set_last_error(msg: &str) {
    LAST_ERROR.with(|buf| {
        let mut arr = buf.borrow_mut();
        let bytes = msg.as_bytes();
        let n = bytes.len().min(arr.len() - 1);
        arr[..n].copy_from_slice(&bytes[..n]);
        arr[n] = 0;
    });
}

fn clear_last_error() {
    LAST_ERROR.with(|buf| {
        buf.borrow_mut()[0] = 0;
    });
}

#[inline]
fn ffi_guard<F: FnOnce() -> i32>(f: F) -> i32 {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(rc) => rc,
        Err(_) => {
            set_last_error("panic caught at lingtu_explore_core_rs C ABI boundary");
            LT_EXPLORE_ERR_PANIC
        }
    }
}

#[inline]
fn ffi_guard_i64<F: FnOnce() -> i64>(f: F) -> i64 {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(rc) => rc,
        Err(_) => {
            set_last_error("panic caught at lingtu_explore_core_rs C ABI boundary");
            LT_EXPLORE_ERR_PANIC as i64
        }
    }
}

#[inline]
fn ffi_guard_ptr<T, F: FnOnce() -> *mut T>(f: F) -> *mut T {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(ptr) => ptr,
        Err(_) => {
            set_last_error("panic caught at lingtu_explore_core_rs C ABI boundary");
            std::ptr::null_mut()
        }
    }
}

#[inline]
fn ffi_guard_void<F: FnOnce()>(f: F) {
    if catch_unwind(AssertUnwindSafe(f)).is_err() {
        set_last_error("panic caught at lingtu_explore_core_rs C ABI boundary");
    }
}

fn copy_str_to_fixed<const N: usize>(src: &str) -> [c_char; N] {
    let mut out = [0 as c_char; N];
    let bytes = src.as_bytes();
    let n = bytes.len().min(N.saturating_sub(1));
    for i in 0..n {
        out[i] = bytes[i] as c_char;
    }
    out
}

unsafe fn copy_str_to_raw_buf(src: &str, dst: *mut c_char, cap: usize) -> Result<(), i32> {
    if cap == 0 {
        return Ok(());
    }
    if dst.is_null() {
        set_last_error("null output string buffer with non-zero capacity");
        return Err(LT_EXPLORE_ERR_NULL_PTR);
    }
    if cap > isize::MAX as usize {
        set_last_error("output string buffer capacity overflow");
        return Err(LT_EXPLORE_ERR_INVALID_ARG);
    }
    let slice = slice::from_raw_parts_mut(dst, cap);
    let bytes = src.as_bytes();
    let n = bytes.len().min(cap - 1);
    for i in 0..n {
        slice[i] = bytes[i] as c_char;
    }
    slice[n] = 0;
    Ok(())
}

unsafe fn slice_from_raw_checked<'a, T>(ptr: *const T, len: usize) -> Result<&'a [T], i32> {
    if len == 0 {
        return Ok(&[]);
    }
    if ptr.is_null() {
        set_last_error("null pointer with non-zero length");
        return Err(LT_EXPLORE_ERR_NULL_PTR);
    }
    let elem_size = std::mem::size_of::<T>().max(1);
    if len > (isize::MAX as usize) / elem_size {
        set_last_error("slice byte length exceeds isize::MAX");
        return Err(LT_EXPLORE_ERR_INVALID_ARG);
    }
    Ok(slice::from_raw_parts(ptr, len))
}

unsafe fn slice_mut_from_raw_checked<'a, T>(ptr: *mut T, len: usize) -> Result<&'a mut [T], i32> {
    if len == 0 {
        return Ok(&mut []);
    }
    if ptr.is_null() {
        set_last_error("null mutable pointer with non-zero length");
        return Err(LT_EXPLORE_ERR_NULL_PTR);
    }
    let elem_size = std::mem::size_of::<T>().max(1);
    if len > (isize::MAX as usize) / elem_size {
        set_last_error("mutable slice byte length exceeds isize::MAX");
        return Err(LT_EXPLORE_ERR_INVALID_ARG);
    }
    Ok(slice::from_raw_parts_mut(ptr, len))
}

unsafe fn string_from_raw(ptr: *const c_char, len: usize) -> Result<String, i32> {
    let bytes = slice_from_raw_checked(ptr as *const u8, len)?;
    Ok(String::from_utf8_lossy(bytes).into_owned())
}

unsafe fn grid_view_from_raw<'a>(raw: &LtExploreGridView) -> Result<GridView<'a>, i32> {
    let cells = slice_from_raw_checked(raw.cells, raw.cells_len)?;
    Ok(GridView {
        width: raw.width,
        height: raw.height,
        resolution: raw.resolution,
        origin_x: raw.origin_x,
        origin_y: raw.origin_y,
        cells,
    })
}

unsafe fn identity_from_raw(raw: &LtExploreMapIdentityView) -> Result<ExploreMapIdentity, i32> {
    Ok(ExploreMapIdentity {
        frame_id: string_from_raw(raw.frame_id, raw.frame_id_len)?,
        session_id: string_from_raw(raw.session_id, raw.session_id_len)?,
        map_id: string_from_raw(raw.map_id, raw.map_id_len)?,
        map_content_epoch: raw.map_content_epoch,
        reset_epoch: raw.reset_epoch,
        generation: raw.generation,
        live: raw.live != 0,
    })
}

fn diagnostics_to_c(diag: &ExploreDiagnostics) -> LtExploreDiagnostics {
    LtExploreDiagnostics {
        map_content_epoch: diag.map_content_epoch,
        reset_epoch: diag.reset_epoch,
        generation: diag.generation,
        accepted_generation: diag.accepted_generation,
        accepted_intent_revision: diag.accepted_intent_revision,
        reachable_free_cells: diag.reachable_free_cells,
        frontier_cells: diag.frontier_cells,
        frontier_clusters: diag.frontier_clusters,
        keypose_nodes: diag.keypose_nodes,
        keypose_edges: diag.keypose_edges,
        covered_cells: diag.covered_cells,
        covered_reachable_cells: diag.covered_reachable_cells,
        uncovered_reachable_cells: diag.uncovered_reachable_cells,
        route_targets: diag.route_targets,
        reset_count: diag.reset_count,
        coverage_ratio: diag.coverage_ratio,
        route_length_m: diag.route_length_m,
        planning_time_ms: diag.planning_time_ms,
        state_committed: u8::from(diag.state_committed),
        phase: copy_str_to_fixed::<32>(diag.phase),
    }
}

fn make_cancel_closure(
    cancel_cb: LtExploreCancelCallback,
    cancel_ctx: *const c_void,
) -> impl FnMut() -> bool {
    move || match cancel_cb {
        Some(cb) => unsafe { cb(cancel_ctx) != 0 },
        None => false,
    }
}

// ============================================================================
// ABI Version, Diagnostic Error & Struct-Size Probes
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_explore_core_abi_version() -> u32 {
    LT_EXPLORE_CORE_ABI_VERSION
}

#[no_mangle]
pub extern "C" fn lt_explore_last_error() -> *const c_char {
    LAST_ERROR.with(|buf| buf.borrow().as_ptr() as *const c_char)
}

#[no_mangle]
pub extern "C" fn lt_explore_cell_size() -> usize {
    std::mem::size_of::<LtExploreCell>()
}

#[no_mangle]
pub extern "C" fn lt_explore_pose2d_size() -> usize {
    std::mem::size_of::<LtExplorePose2D>()
}

#[no_mangle]
pub extern "C" fn lt_explore_grid_view_size() -> usize {
    std::mem::size_of::<LtExploreGridView>()
}

#[no_mangle]
pub extern "C" fn lt_explore_frontier_summary_size() -> usize {
    std::mem::size_of::<LtExploreFrontierSummary>()
}

#[no_mangle]
pub extern "C" fn lt_explore_frontier_cluster_meta_size() -> usize {
    std::mem::size_of::<LtExploreFrontierClusterMeta>()
}

#[no_mangle]
pub extern "C" fn lt_explore_keypose_config_size() -> usize {
    std::mem::size_of::<LtExploreKeyposeConfig>()
}

#[no_mangle]
pub extern "C" fn lt_explore_keypose_stats_size() -> usize {
    std::mem::size_of::<LtExploreKeyposeStats>()
}

#[no_mangle]
pub extern "C" fn lt_explore_tare_config_size() -> usize {
    std::mem::size_of::<LtExploreTareConfig>()
}

#[no_mangle]
pub extern "C" fn lt_explore_map_identity_view_size() -> usize {
    std::mem::size_of::<LtExploreMapIdentityView>()
}

#[no_mangle]
pub extern "C" fn lt_explore_input_view_size() -> usize {
    std::mem::size_of::<LtExploreInputView>()
}

#[no_mangle]
pub extern "C" fn lt_explore_candidate_size() -> usize {
    std::mem::size_of::<LtExploreCandidate>()
}

#[no_mangle]
pub extern "C" fn lt_explore_diagnostics_size() -> usize {
    std::mem::size_of::<LtExploreDiagnostics>()
}

#[no_mangle]
pub extern "C" fn lt_explore_decision_summary_size() -> usize {
    std::mem::size_of::<LtExploreDecisionSummary>()
}

#[no_mangle]
pub extern "C" fn lt_explore_camera_view_size() -> usize {
    std::mem::size_of::<LtExploreCameraView>()
}

#[no_mangle]
pub extern "C" fn lt_explore_semantic_summary_size() -> usize {
    std::mem::size_of::<LtExploreSemanticSummary>()
}

// ============================================================================
// Frontier Extraction & Line-of-Sight
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_explore_world_to_cell(
    grid: *const LtExploreGridView,
    x: f64,
    y: f64,
    out: *mut LtExploreCell,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if grid.is_null() || out.is_null() {
            set_last_error("null pointer in lt_explore_world_to_cell");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let view = match unsafe { grid_view_from_raw(&*grid) } {
            Ok(v) => v,
            Err(rc) => return rc,
        };
        match world_to_cell(&view, x, y) {
            Some(cell) => {
                unsafe { *out = cell };
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_cell_to_world(
    grid: *const LtExploreGridView,
    row: i32,
    col: i32,
    x_out: *mut f64,
    y_out: *mut f64,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if grid.is_null() || x_out.is_null() || y_out.is_null() {
            set_last_error("null pointer in lt_explore_cell_to_world");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let view = match unsafe { grid_view_from_raw(&*grid) } {
            Ok(v) => v,
            Err(rc) => return rc,
        };
        let (x, y) = cell_to_world(&view, row, col);
        unsafe {
            *x_out = x;
            *y_out = y;
        }
        LT_EXPLORE_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_has_free_los(
    grid: *const LtExploreGridView,
    from: *const LtExplorePose2D,
    to: *const LtExplorePose2D,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if grid.is_null() || from.is_null() || to.is_null() {
            set_last_error("null pointer in lt_explore_has_free_los");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let view = match unsafe { grid_view_from_raw(&*grid) } {
            Ok(v) => v,
            Err(rc) => return rc,
        };
        let ok = has_free_line_of_sight(&view, unsafe { *from }, unsafe { *to });
        i32::from(ok)
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_analyze_frontiers(
    grid: *const LtExploreGridView,
    robot: *const LtExplorePose2D,
    min_frontier_size: i32,
    max_frontier_cells: usize,
    max_frontier_clusters: usize,
    cancel_cb: LtExploreCancelCallback,
    cancel_ctx: *const c_void,
) -> *mut LtExploreFrontierResultHandle {
    ffi_guard_ptr(|| {
        clear_last_error();
        if grid.is_null() || robot.is_null() {
            set_last_error("null pointer in lt_explore_analyze_frontiers");
            return std::ptr::null_mut();
        }
        let view = match unsafe { grid_view_from_raw(&*grid) } {
            Ok(v) => v,
            Err(_) => return std::ptr::null_mut(),
        };
        let mut cancel = make_cancel_closure(cancel_cb, cancel_ctx);
        let analysis = analyze_frontiers(
            &view,
            unsafe { *robot },
            min_frontier_size,
            max_frontier_cells,
            max_frontier_clusters,
            &mut cancel,
        );
        Box::into_raw(Box::new(LtExploreFrontierResultHandle { analysis }))
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_frontier_result_destroy(handle: *mut LtExploreFrontierResultHandle) {
    ffi_guard_void(|| {
        if !handle.is_null() {
            unsafe {
                drop(Box::from_raw(handle));
            }
        }
    });
}

#[no_mangle]
pub extern "C" fn lt_explore_frontier_result_summary(
    handle: *const LtExploreFrontierResultHandle,
    summary_out: *mut LtExploreFrontierSummary,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() || summary_out.is_null() {
            set_last_error("null pointer in lt_explore_frontier_result_summary");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let analysis = unsafe { &(*handle).analysis };
        unsafe {
            *summary_out = LtExploreFrontierSummary {
                valid: u8::from(analysis.valid),
                resource_limited: u8::from(analysis.resource_limited),
                robot_cell: analysis.robot_cell,
                cell_count: analysis.reachable.len(),
                cluster_count: analysis.clusters.len(),
                reachable_free_cells: analysis.reachable_free_cells,
                frontier_cells: analysis.frontier_cells,
                reason: copy_str_to_fixed::<64>(analysis.reason),
            };
        }
        LT_EXPLORE_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_frontier_result_copy_maps(
    handle: *const LtExploreFrontierResultHandle,
    reachable_out: *mut u8,
    reachable_cap: usize,
    travel_dist_out: *mut f64,
    travel_dist_cap: usize,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() {
            set_last_error("null handle in lt_explore_frontier_result_copy_maps");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let analysis = unsafe { &(*handle).analysis };
        let n = analysis.reachable.len();
        if n == 0 {
            return LT_EXPLORE_OK;
        }
        if reachable_cap < n || travel_dist_cap < n {
            set_last_error("buffer capacity too small for frontier maps");
            return LT_EXPLORE_ERR_CAPACITY;
        }
        let reach = match unsafe { slice_mut_from_raw_checked(reachable_out, n) } {
            Ok(s) => s,
            Err(rc) => return rc,
        };
        let dist = match unsafe { slice_mut_from_raw_checked(travel_dist_out, n) } {
            Ok(s) => s,
            Err(rc) => return rc,
        };
        reach.copy_from_slice(&analysis.reachable);
        dist.copy_from_slice(&analysis.travel_distance_m);
        LT_EXPLORE_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_frontier_result_cluster_meta(
    handle: *const LtExploreFrontierResultHandle,
    cluster_index: usize,
    meta_out: *mut LtExploreFrontierClusterMeta,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() || meta_out.is_null() {
            set_last_error("null pointer in lt_explore_frontier_result_cluster_meta");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let analysis = unsafe { &(*handle).analysis };
        let Some(cluster) = analysis.clusters.get(cluster_index) else {
            set_last_error("cluster index out of bounds");
            return LT_EXPLORE_ERR_INVALID_ARG;
        };
        unsafe {
            *meta_out = LtExploreFrontierClusterMeta {
                id: cluster.id,
                centroid: cluster.centroid,
                cell_count: cluster.cells.len(),
            };
        }
        LT_EXPLORE_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_frontier_result_copy_cluster_cells(
    handle: *const LtExploreFrontierResultHandle,
    cluster_index: usize,
    cells_out: *mut LtExploreCell,
    cap: usize,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() {
            set_last_error("null handle in lt_explore_frontier_result_copy_cluster_cells");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let analysis = unsafe { &(*handle).analysis };
        let Some(cluster) = analysis.clusters.get(cluster_index) else {
            set_last_error("cluster index out of bounds");
            return LT_EXPLORE_ERR_INVALID_ARG;
        };
        if cap < cluster.cells.len() {
            set_last_error("cluster cell output capacity too small");
            return LT_EXPLORE_ERR_CAPACITY;
        }
        let dst = match unsafe { slice_mut_from_raw_checked(cells_out, cluster.cells.len()) } {
            Ok(s) => s,
            Err(rc) => return rc,
        };
        dst.copy_from_slice(&cluster.cells);
        LT_EXPLORE_OK
    })
}

// ============================================================================
// Incremental Keypose Topology Graph
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_explore_keypose_graph_create(
    config: *const LtExploreKeyposeConfig,
) -> *mut LtExploreKeyposeGraphHandle {
    ffi_guard_ptr(|| {
        clear_last_error();
        if config.is_null() {
            set_last_error("null config in lt_explore_keypose_graph_create");
            return std::ptr::null_mut();
        }
        match KeyposeGraph::new(unsafe { *config }) {
            Ok(graph) => Box::into_raw(Box::new(LtExploreKeyposeGraphHandle { graph })),
            Err(msg) => {
                set_last_error(msg);
                std::ptr::null_mut()
            }
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_keypose_graph_clone(
    handle: *const LtExploreKeyposeGraphHandle,
) -> *mut LtExploreKeyposeGraphHandle {
    ffi_guard_ptr(|| {
        clear_last_error();
        if handle.is_null() {
            set_last_error("null handle in lt_explore_keypose_graph_clone");
            return std::ptr::null_mut();
        }
        let cloned = unsafe { (*handle).graph.clone() };
        Box::into_raw(Box::new(LtExploreKeyposeGraphHandle { graph: cloned }))
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_keypose_graph_destroy(handle: *mut LtExploreKeyposeGraphHandle) {
    ffi_guard_void(|| {
        if !handle.is_null() {
            unsafe {
                drop(Box::from_raw(handle));
            }
        }
    });
}

#[no_mangle]
pub extern "C" fn lt_explore_keypose_graph_reset(
    handle: *mut LtExploreKeyposeGraphHandle,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() {
            set_last_error("null handle in lt_explore_keypose_graph_reset");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        unsafe { (*handle).graph.reset() };
        LT_EXPLORE_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_keypose_graph_update(
    handle: *mut LtExploreKeyposeGraphHandle,
    robot: *const LtExplorePose2D,
    grid: *const LtExploreGridView,
    generation: u64,
    cancel_cb: LtExploreCancelCallback,
    cancel_ctx: *const c_void,
    reason_out: *mut c_char,
    reason_cap: usize,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() || robot.is_null() || grid.is_null() {
            set_last_error("null pointer in lt_explore_keypose_graph_update");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let view = match unsafe { grid_view_from_raw(&*grid) } {
            Ok(v) => v,
            Err(rc) => return rc,
        };
        let mut cancel = make_cancel_closure(cancel_cb, cancel_ctx);
        match unsafe { (*handle).graph.update(*robot, &view, generation, &mut cancel) } {
            Ok(()) => LT_EXPLORE_OK,
            Err(reason) => {
                set_last_error(reason);
                if let Err(rc) = unsafe { copy_str_to_raw_buf(reason, reason_out, reason_cap) } {
                    return rc;
                }
                LT_EXPLORE_ERR_REJECTED
            }
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_keypose_graph_home(
    handle: *const LtExploreKeyposeGraphHandle,
    home_out: *mut LtExplorePose2D,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() || home_out.is_null() {
            set_last_error("null pointer in lt_explore_keypose_graph_home");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        match unsafe { (*handle).graph.home() } {
            Some(pose) => {
                unsafe { *home_out = pose };
                1
            }
            None => 0,
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_keypose_graph_stats(
    handle: *const LtExploreKeyposeGraphHandle,
    stats_out: *mut LtExploreKeyposeStats,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() || stats_out.is_null() {
            set_last_error("null pointer in lt_explore_keypose_graph_stats");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        unsafe { *stats_out = (*handle).graph.stats() };
        LT_EXPLORE_OK
    })
}

unsafe fn copy_route_to_out(
    route: &[LtExplorePose2D],
    route_out: *mut LtExplorePose2D,
    route_cap: usize,
) -> i64 {
    if route_out.is_null() {
        return route.len() as i64;
    }
    if route_cap < route.len() {
        set_last_error("route output buffer capacity too small");
        return LT_EXPLORE_ERR_CAPACITY as i64;
    }
    match slice_mut_from_raw_checked(route_out, route.len()) {
        Ok(dst) => {
            dst.copy_from_slice(route);
            route.len() as i64
        }
        Err(rc) => rc as i64,
    }
}

#[no_mangle]
pub extern "C" fn lt_explore_keypose_graph_route_home(
    handle: *const LtExploreKeyposeGraphHandle,
    route_out: *mut LtExplorePose2D,
    route_cap: usize,
) -> i64 {
    ffi_guard_i64(|| {
        clear_last_error();
        if handle.is_null() {
            set_last_error("null handle in lt_explore_keypose_graph_route_home");
            return LT_EXPLORE_ERR_NULL_PTR as i64;
        }
        let route = unsafe { (*handle).graph.route_home() };
        unsafe { copy_route_to_out(&route, route_out, route_cap) }
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_keypose_graph_shortest_path(
    handle: *const LtExploreKeyposeGraphHandle,
    start_index: usize,
    goal_index: usize,
    route_out: *mut LtExplorePose2D,
    route_cap: usize,
) -> i64 {
    ffi_guard_i64(|| {
        clear_last_error();
        if handle.is_null() {
            set_last_error("null handle in lt_explore_keypose_graph_shortest_path");
            return LT_EXPLORE_ERR_NULL_PTR as i64;
        }
        let route = unsafe { (*handle).graph.shortest_path(start_index, goal_index) };
        unsafe { copy_route_to_out(&route, route_out, route_cap) }
    })
}

// ============================================================================
// TARE Hierarchical Exploration Policy
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_explore_tare_create(
    config: *const LtExploreTareConfig,
) -> *mut LtExploreTareHandle {
    ffi_guard_ptr(|| {
        clear_last_error();
        if config.is_null() {
            set_last_error("null config in lt_explore_tare_create");
            return std::ptr::null_mut();
        }
        match TarePolicy::new(unsafe { *config }) {
            Ok(policy) => Box::into_raw(Box::new(LtExploreTareHandle {
                policy,
                last_candidates: Vec::new(),
                last_route: Vec::new(),
            })),
            Err(msg) => {
                set_last_error(msg);
                std::ptr::null_mut()
            }
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_tare_destroy(handle: *mut LtExploreTareHandle) {
    ffi_guard_void(|| {
        if !handle.is_null() {
            unsafe {
                drop(Box::from_raw(handle));
            }
        }
    });
}

#[no_mangle]
pub extern "C" fn lt_explore_tare_reset(handle: *mut LtExploreTareHandle) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() {
            set_last_error("null handle in lt_explore_tare_reset");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let h = unsafe { &mut *handle };
        h.policy.reset();
        h.last_candidates.clear();
        h.last_route.clear();
        LT_EXPLORE_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_tare_configure(
    handle: *mut LtExploreTareHandle,
    config: *const LtExploreTareConfig,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() || config.is_null() {
            set_last_error("null pointer in lt_explore_tare_configure");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let h = unsafe { &mut *handle };
        match h.policy.configure(unsafe { *config }) {
            Ok(()) => {
                h.last_candidates.clear();
                h.last_route.clear();
                LT_EXPLORE_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_EXPLORE_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_tare_name() -> *const c_char {
    TARE_NAME_CSTR.as_ptr() as *const c_char
}

#[no_mangle]
pub extern "C" fn lt_explore_tare_plan(
    handle: *mut LtExploreTareHandle,
    input: *const LtExploreInputView,
    cancel_cb: LtExploreCancelCallback,
    cancel_ctx: *const c_void,
    summary_out: *mut LtExploreDecisionSummary,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() || input.is_null() || summary_out.is_null() {
            set_last_error("null pointer in lt_explore_tare_plan");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let raw = unsafe { &*input };
        let exploration_grid = match unsafe { grid_view_from_raw(&raw.exploration_grid) } {
            Ok(g) => g,
            Err(rc) => return rc,
        };
        let live_observation_grid = if raw.has_live_observation_grid != 0 {
            match unsafe { grid_view_from_raw(&raw.live_observation_grid) } {
                Ok(g) => Some(g),
                Err(rc) => return rc,
            }
        } else {
            None
        };
        let visited_goals =
            match unsafe { slice_from_raw_checked(raw.visited_goals, raw.visited_goals_len) } {
                Ok(s) => s,
                Err(rc) => return rc,
            };
        let map_frame = match unsafe { string_from_raw(raw.map_frame, raw.map_frame_len) } {
            Ok(s) => s,
            Err(rc) => return rc,
        };
        let map = match unsafe { identity_from_raw(&raw.map) } {
            Ok(id) => id,
            Err(rc) => return rc,
        };
        let directed_target = if raw.has_directed_target != 0 {
            Some(DirectedTarget {
                x: raw.directed_target_x,
                y: raw.directed_target_y,
            })
        } else {
            None
        };

        let rust_input = ExploreInput {
            exploration_grid,
            live_observation_grid,
            robot_pose: raw.robot_pose,
            visited_goals,
            stamp_s: raw.stamp_s,
            map_frame: &map_frame,
            directed_target,
            directed_intent_revision: raw.directed_intent_revision,
            map,
        };

        let cancel = make_cancel_closure(cancel_cb, cancel_ctx);
        let h = unsafe { &mut *handle };
        let decision = h.policy.plan(&rust_input, cancel);

        let summary = LtExploreDecisionSummary {
            has_goal: u8::from(decision.has_goal),
            done: u8::from(decision.done),
            goal_x: decision.goal_x,
            goal_y: decision.goal_y,
            goal_z: decision.goal_z,
            goal_yaw: decision.goal_yaw,
            candidate_count: decision.candidates.len(),
            route_count: decision.route.len(),
            reason: copy_str_to_fixed::<64>(decision.reason),
            diagnostics: diagnostics_to_c(&decision.diagnostics),
        };
        h.last_candidates = decision.candidates;
        h.last_route = decision.route;
        unsafe { *summary_out = summary };
        LT_EXPLORE_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_tare_copy_last_candidates(
    handle: *const LtExploreTareHandle,
    out: *mut LtExploreCandidate,
    cap: usize,
) -> i64 {
    ffi_guard_i64(|| {
        clear_last_error();
        if handle.is_null() {
            set_last_error("null handle in lt_explore_tare_copy_last_candidates");
            return LT_EXPLORE_ERR_NULL_PTR as i64;
        }
        let src = unsafe { &(*handle).last_candidates };
        if out.is_null() {
            return src.len() as i64;
        }
        if cap < src.len() {
            set_last_error("candidate output buffer capacity too small");
            return LT_EXPLORE_ERR_CAPACITY as i64;
        }
        match unsafe { slice_mut_from_raw_checked(out, src.len()) } {
            Ok(dst) => {
                dst.copy_from_slice(src);
                src.len() as i64
            }
            Err(rc) => rc as i64,
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_tare_copy_last_route(
    handle: *const LtExploreTareHandle,
    out: *mut LtExplorePose2D,
    cap: usize,
) -> i64 {
    ffi_guard_i64(|| {
        clear_last_error();
        if handle.is_null() {
            set_last_error("null handle in lt_explore_tare_copy_last_route");
            return LT_EXPLORE_ERR_NULL_PTR as i64;
        }
        let src = unsafe { &(*handle).last_route };
        unsafe { copy_route_to_out(src, out, cap) }
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_tare_diagnostics(
    handle: *const LtExploreTareHandle,
    out: *mut LtExploreDiagnostics,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() || out.is_null() {
            set_last_error("null pointer in lt_explore_tare_diagnostics");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let diag = unsafe { (*handle).policy.diagnostics() };
        unsafe { *out = diagnostics_to_c(diag) };
        LT_EXPLORE_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_tare_diagnostics_strings(
    handle: *const LtExploreTareHandle,
    frame_id_out: *mut c_char,
    frame_id_cap: usize,
    session_id_out: *mut c_char,
    session_id_cap: usize,
    map_id_out: *mut c_char,
    map_id_cap: usize,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() {
            set_last_error("null handle in lt_explore_tare_diagnostics_strings");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let diag = unsafe { (*handle).policy.diagnostics() };
        if let Err(rc) =
            unsafe { copy_str_to_raw_buf(&diag.frame_id, frame_id_out, frame_id_cap) }
        {
            return rc;
        }
        if let Err(rc) =
            unsafe { copy_str_to_raw_buf(&diag.session_id, session_id_out, session_id_cap) }
        {
            return rc;
        }
        if let Err(rc) = unsafe { copy_str_to_raw_buf(&diag.map_id, map_id_out, map_id_cap) } {
            return rc;
        }
        LT_EXPLORE_OK
    })
}

// ============================================================================
// Semantic Search Viewpoint Proposals
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_explore_propose_semantic_views(
    input: *const LtExploreInputView,
    reference_heights_m: *const f64,
    reference_heights_len: usize,
    history_map: *const LtExploreMapIdentityView,
    history_views: *const LtExploreCameraView,
    history_views_len: usize,
    config: *const LtExploreTareConfig,
    cancel_cb: LtExploreCancelCallback,
    cancel_ctx: *const c_void,
    result_out: *mut *mut LtExploreSemanticResultHandle,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if input.is_null() || history_map.is_null() || config.is_null() || result_out.is_null() {
            set_last_error("null pointer in lt_explore_propose_semantic_views");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        unsafe { *result_out = std::ptr::null_mut() };

        let raw = unsafe { &*input };
        let exploration_grid = match unsafe { grid_view_from_raw(&raw.exploration_grid) } {
            Ok(g) => g,
            Err(rc) => return rc,
        };
        let heights =
            match unsafe { slice_from_raw_checked(reference_heights_m, reference_heights_len) } {
                Ok(s) => s,
                Err(rc) => return rc,
            };
        let views = match unsafe { slice_from_raw_checked(history_views, history_views_len) } {
            Ok(s) => s,
            Err(rc) => return rc,
        };
        let map_frame = match unsafe { string_from_raw(raw.map_frame, raw.map_frame_len) } {
            Ok(s) => s,
            Err(rc) => return rc,
        };
        let map = match unsafe { identity_from_raw(&raw.map) } {
            Ok(id) => id,
            Err(rc) => return rc,
        };
        let hist_map = match unsafe { identity_from_raw(&*history_map) } {
            Ok(id) => id,
            Err(rc) => return rc,
        };
        let directed_target = if raw.has_directed_target != 0 {
            Some(DirectedTarget {
                x: raw.directed_target_x,
                y: raw.directed_target_y,
            })
        } else {
            None
        };

        let rust_input = ExploreInput {
            exploration_grid,
            live_observation_grid: None,
            robot_pose: raw.robot_pose,
            visited_goals: &[],
            stamp_s: raw.stamp_s,
            map_frame: &map_frame,
            directed_target,
            directed_intent_revision: raw.directed_intent_revision,
            map,
        };
        let cancel = make_cancel_closure(cancel_cb, cancel_ctx);
        match propose_semantic_views(
            &rust_input,
            heights,
            &hist_map,
            views,
            unsafe { *config },
            cancel,
        ) {
            Ok(proposals) => {
                unsafe {
                    *result_out = Box::into_raw(Box::new(LtExploreSemanticResultHandle {
                        proposals,
                    }));
                }
                LT_EXPLORE_OK
            }
            Err(msg) => {
                set_last_error(msg);
                LT_EXPLORE_ERR_INVALID_ARG
            }
        }
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_semantic_result_destroy(handle: *mut LtExploreSemanticResultHandle) {
    ffi_guard_void(|| {
        if !handle.is_null() {
            unsafe {
                drop(Box::from_raw(handle));
            }
        }
    });
}

#[no_mangle]
pub extern "C" fn lt_explore_semantic_result_summary(
    handle: *const LtExploreSemanticResultHandle,
    summary_out: *mut LtExploreSemanticSummary,
) -> i32 {
    ffi_guard(|| {
        clear_last_error();
        if handle.is_null() || summary_out.is_null() {
            set_last_error("null pointer in lt_explore_semantic_result_summary");
            return LT_EXPLORE_ERR_NULL_PTR;
        }
        let p = unsafe { &(*handle).proposals };
        unsafe {
            *summary_out = LtExploreSemanticSummary {
                map_valid: u8::from(p.map_valid),
                geometry_exhausted: u8::from(p.geometry_exhausted),
                candidate_count: p.candidates.len(),
                reason: copy_str_to_fixed::<64>(p.reason),
                diagnostics: diagnostics_to_c(&p.diagnostics),
            };
        }
        LT_EXPLORE_OK
    })
}

#[no_mangle]
pub extern "C" fn lt_explore_semantic_result_copy_candidates(
    handle: *const LtExploreSemanticResultHandle,
    out: *mut LtExploreCandidate,
    cap: usize,
) -> i64 {
    ffi_guard_i64(|| {
        clear_last_error();
        if handle.is_null() {
            set_last_error("null handle in lt_explore_semantic_result_copy_candidates");
            return LT_EXPLORE_ERR_NULL_PTR as i64;
        }
        let src = unsafe { &(*handle).proposals.candidates };
        if out.is_null() {
            return src.len() as i64;
        }
        if cap < src.len() {
            set_last_error("semantic candidate output capacity too small");
            return LT_EXPLORE_ERR_CAPACITY as i64;
        }
        match unsafe { slice_mut_from_raw_checked(out, src.len()) } {
            Ok(dst) => {
                dst.copy_from_slice(src);
                src.len() as i64
            }
            Err(rc) => rc as i64,
        }
    })
}

// ============================================================================
// Unit Tests & Latency Benchmarks
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    use std::ffi::CStr;
    use std::time::Instant;

    fn make_cells(width: i32, height: i32, fill: i8) -> Vec<i8> {
        vec![fill; (width as usize) * (height as usize)]
    }

    fn make_frontier_cells(width: i32, height: i32) -> Vec<i8> {
        let mut cells = make_cells(width, height, CELL_FREE);
        for r in 0..height {
            cells[(r * width + (width - 1)) as usize] = CELL_UNKNOWN;
        }
        cells
    }

    fn make_live_identity(gen: u64, reset_epoch: u64) -> ExploreMapIdentity {
        ExploreMapIdentity {
            frame_id: "map".to_string(),
            session_id: "test-session".to_string(),
            map_id: String::new(),
            map_content_epoch: 0,
            reset_epoch,
            generation: gen,
            live: true,
        }
    }

    fn make_saved_identity(gen: u64) -> ExploreMapIdentity {
        ExploreMapIdentity {
            frame_id: "map".to_string(),
            session_id: "known-session".to_string(),
            map_id: "known-map".to_string(),
            map_content_epoch: 3,
            reset_epoch: 1,
            generation: gen,
            live: false,
        }
    }

    #[test]
    fn abi_version_and_struct_size_probes() {
        assert_eq!(lt_explore_core_abi_version(), LT_EXPLORE_CORE_ABI_VERSION);
        assert_eq!(lt_explore_cell_size(), std::mem::size_of::<LtExploreCell>());
        assert_eq!(
            lt_explore_pose2d_size(),
            std::mem::size_of::<LtExplorePose2D>()
        );
        assert_eq!(
            lt_explore_grid_view_size(),
            std::mem::size_of::<LtExploreGridView>()
        );
        assert_eq!(
            lt_explore_frontier_summary_size(),
            std::mem::size_of::<LtExploreFrontierSummary>()
        );
        assert_eq!(
            lt_explore_frontier_cluster_meta_size(),
            std::mem::size_of::<LtExploreFrontierClusterMeta>()
        );
        assert_eq!(
            lt_explore_keypose_config_size(),
            std::mem::size_of::<LtExploreKeyposeConfig>()
        );
        assert_eq!(
            lt_explore_keypose_stats_size(),
            std::mem::size_of::<LtExploreKeyposeStats>()
        );
        assert_eq!(
            lt_explore_tare_config_size(),
            std::mem::size_of::<LtExploreTareConfig>()
        );
        assert_eq!(
            lt_explore_map_identity_view_size(),
            std::mem::size_of::<LtExploreMapIdentityView>()
        );
        assert_eq!(
            lt_explore_input_view_size(),
            std::mem::size_of::<LtExploreInputView>()
        );
        assert_eq!(
            lt_explore_candidate_size(),
            std::mem::size_of::<LtExploreCandidate>()
        );
        assert_eq!(
            lt_explore_diagnostics_size(),
            std::mem::size_of::<LtExploreDiagnostics>()
        );
        assert_eq!(
            lt_explore_decision_summary_size(),
            std::mem::size_of::<LtExploreDecisionSummary>()
        );
        assert_eq!(
            lt_explore_camera_view_size(),
            std::mem::size_of::<LtExploreCameraView>()
        );
        assert_eq!(
            lt_explore_semantic_summary_size(),
            std::mem::size_of::<LtExploreSemanticSummary>()
        );
        let name = unsafe { CStr::from_ptr(lt_explore_tare_name()) };
        assert_eq!(name.to_str().unwrap(), "tare_hierarchical");
    }

    #[test]
    fn ffi_null_and_bounds_safety() {
        let mut cell = LtExploreCell::default();
        assert_eq!(
            lt_explore_world_to_cell(std::ptr::null(), 0.0, 0.0, &mut cell),
            LT_EXPLORE_ERR_NULL_PTR
        );
        assert_eq!(
            lt_explore_has_free_los(std::ptr::null(), std::ptr::null(), std::ptr::null()),
            LT_EXPLORE_ERR_NULL_PTR
        );
        assert!(lt_explore_analyze_frontiers(
            std::ptr::null(),
            std::ptr::null(),
            1,
            10,
            10,
            None,
            std::ptr::null()
        )
        .is_null());
        assert!(lt_explore_keypose_graph_create(std::ptr::null()).is_null());
        assert!(lt_explore_tare_create(std::ptr::null()).is_null());
        assert_eq!(
            lt_explore_tare_reset(std::ptr::null_mut()),
            LT_EXPLORE_ERR_NULL_PTR
        );
        assert_eq!(
            lt_explore_tare_copy_last_candidates(std::ptr::null(), std::ptr::null_mut(), 0),
            LT_EXPLORE_ERR_NULL_PTR as i64
        );
        // Safe null destroys.
        lt_explore_frontier_result_destroy(std::ptr::null_mut());
        lt_explore_keypose_graph_destroy(std::ptr::null_mut());
        lt_explore_tare_destroy(std::ptr::null_mut());
        lt_explore_semantic_result_destroy(std::ptr::null_mut());
        let err = unsafe { CStr::from_ptr(lt_explore_last_error()) }
            .to_str()
            .unwrap();
        assert!(!err.is_empty());
    }

    #[test]
    fn frontier_boundary_stability_los_and_clustering() {
        // Float32 resolution metadata boundary stability (0.2f -> 75,75).
        let mut cells = make_cells(150, 150, CELL_UNKNOWN);
        cells[75 * 150 + 75] = CELL_FREE;
        let grid = GridView {
            width: 150,
            height: 150,
            resolution: f64::from(0.2f32),
            origin_x: -15.0,
            origin_y: -15.0,
            cells: &cells,
        };
        let robot_cell = world_to_cell(&grid, 0.0, 0.0).expect("boundary stable");
        assert_eq!(robot_cell, LtExploreCell { row: 75, col: 75 });

        // Diagonal corner-cutting blocked in LOS.
        let mut corner = make_cells(4, 4, CELL_FREE);
        corner[0 * 4 + 1] = CELL_OCCUPIED;
        corner[1 * 4 + 0] = CELL_OCCUPIED;
        let corner_grid = GridView {
            width: 4,
            height: 4,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &corner,
        };
        assert!(!has_free_line_of_sight(
            &corner_grid,
            LtExplorePose2D {
                x: 0.5,
                y: 0.5,
                yaw: 0.0,
            },
            LtExplorePose2D {
                x: 1.5,
                y: 1.5,
                yaw: 0.0,
            }
        ));

        // Frontier extraction with two separated clusters.
        let mut fcells = make_cells(16, 10, CELL_FREE);
        for r in 0..10 {
            fcells[(r * 16 + 15) as usize] = CELL_UNKNOWN;
        }
        fcells[5 * 16 + 14] = CELL_OCCUPIED; // Splits right edge into 2 clusters.
        let fgrid = GridView {
            width: 16,
            height: 10,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &fcells,
        };
        let mut never = || false;
        let analysis = analyze_frontiers(
            &fgrid,
            LtExplorePose2D {
                x: 2.5,
                y: 3.5,
                yaw: 0.0,
            },
            2,
            1000,
            100,
            &mut never,
        );
        assert!(analysis.valid);
        assert_eq!(analysis.reason, "ok");
        assert_eq!(analysis.clusters.len(), 2);
        assert_eq!(analysis.frontier_cells, 9);
    }

    #[test]
    fn keypose_graph_loop_closure_and_shortest_path() {
        let cells = make_cells(20, 20, CELL_FREE);
        let grid = GridView {
            width: 20,
            height: 20,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut cfg = LtExploreKeyposeConfig::default();
        cfg.min_node_distance_m = 1.0;
        cfg.connect_distance_m = 3.5;
        let mut graph = KeyposeGraph::new(cfg).unwrap();
        let mut never = || false;

        // Walk in a square back near origin: (1,1) -> (4,1) -> (7,1) -> (7,4) -> (4,4) -> (2,3)
        let waypoints = [
            (1.5, 1.5),
            (4.5, 1.5),
            (7.5, 1.5),
            (7.5, 4.5),
            (4.5, 4.5),
            (2.5, 3.5),
        ];
        for (i, &(x, y)) in waypoints.iter().enumerate() {
            graph
                .update(
                    LtExplorePose2D { x, y, yaw: 0.0 },
                    &grid,
                    (i + 1) as u64,
                    &mut never,
                )
                .unwrap();
        }
        assert_eq!(graph.stats().nodes, 6);
        // Node 5 at (2.5, 3.5) is sqrt(1+4)=2.236m <= 3.5m from node 0 at (1.5, 1.5), so direct loop edge!
        let home_route = graph.route_home();
        assert_eq!(home_route.len(), 2);
        assert_eq!(home_route[0].x, 2.5);
        assert_eq!(home_route[1].x, 1.5);
    }

    #[test]
    fn tare_policy_transactional_rollback_and_return_home() {
        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 1.1;
        cfg.max_coverage_cells = 7;
        let mut subject = TarePolicy::new(cfg).unwrap();
        let mut control = TarePolicy::new(cfg).unwrap();
        let fcells = make_frontier_cells(16, 10);
        let grid = GridView {
            width: 16,
            height: 10,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &fcells,
        };

        let first_in = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D {
                x: 2.5,
                y: 3.5,
                yaw: 0.0,
            },
            visited_goals: &[],
            stamp_s: 1.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: make_live_identity(1, 1),
        };
        let d1 = subject.plan(&first_in, || false);
        let c1 = control.plan(&first_in, || false);
        assert!(d1.diagnostics.state_committed);
        assert_eq!(d1.diagnostics.covered_cells, 5);
        assert_eq!(c1.diagnostics.covered_cells, 5);

        // Fails on coverage resource limit -> must NOT mutate committed state!
        let fail_in = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D {
                x: 5.5,
                y: 3.5,
                yaw: 0.0,
            },
            visited_goals: &[],
            stamp_s: 2.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: make_live_identity(2, 1),
        };
        let failed = subject.plan(&fail_in, || false);
        assert_eq!(failed.reason, "resource_limit_coverage_cells");
        assert!(failed.has_goal);
        assert!(!failed.route.is_empty());
        assert!(!failed.diagnostics.state_committed);
        assert_eq!(subject.diagnostics().accepted_generation, 1);
        assert_eq!(subject.diagnostics().covered_cells, 5);

        // Subsequent valid step matches untouched control policy identically!
        let next_in = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D {
                x: 2.5,
                y: 3.5,
                yaw: 0.0,
            },
            visited_goals: &[],
            stamp_s: 3.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: make_live_identity(3, 1),
        };
        let d3 = subject.plan(&next_in, || false);
        let c3 = control.plan(&next_in, || false);
        assert!(d3.diagnostics.state_committed);
        assert_eq!(d3.goal_x, c3.goal_x);
        assert_eq!(d3.goal_y, c3.goal_y);
        assert_eq!(d3.diagnostics.covered_cells, c3.diagnostics.covered_cells);
    }

    #[test]
    fn semantic_views_fov_parity_and_camera_turn() {
        let cells = make_cells(25, 25, CELL_FREE);
        let grid = GridView {
            width: 25,
            height: 25,
            resolution: 0.5,
            origin_x: -6.25,
            origin_y: -6.25,
            cells: &cells,
        };
        let heights = vec![0.5; 625];
        let map = make_saved_identity(1);
        let input = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D {
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
            },
            visited_goals: &[],
            stamp_s: 10.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: map.clone(),
        };
        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 3.0;
        cfg.sensor_horizontal_fov_rad = 1.0;
        cfg.max_plan_time_ms = 5000.0;

        let fovs = [0.25, PI * 0.5, PI, 1.5 * PI, 1.95 * PI, 2.0 * PI];
        let yaws = [0.0, 0.37, PI * 0.5, -2.1, PI];
        let ranges = [1.5, 3.0, 5.0];
        for &fov in &fovs {
            for &yaw in &yaws {
                for &range in &ranges {
                    let view_pose = LtExplorePose2D { x: 0.0, y: 0.0, yaw };
                    let mut expected = 0usize;
                    for r in 0..grid.height {
                        for c in 0..grid.width {
                            let x = grid.origin_x + (c as f64 + 0.5) * grid.resolution;
                            let y = grid.origin_y + (r as f64 + 0.5) * grid.resolution;
                            let dx = x - view_pose.x;
                            let dy = y - view_pose.y;
                            let angle = dy.atan2(dx) - view_pose.yaw;
                            let rem = angle - (angle / (2.0 * PI)).round_ties_even() * (2.0 * PI);
                            if dx.hypot(dy) <= range && rem.abs() <= fov * 0.5 {
                                expected += 1;
                            }
                        }
                    }
                    let views = [LtExploreCameraView {
                        pose: view_pose,
                        range_m: range,
                        horizontal_fov_rad: fov,
                    }];
                    let prop =
                        propose_semantic_views(&input, &heights, &map, &views, cfg, || false)
                            .unwrap();
                    assert_eq!(
                        prop.diagnostics.covered_reachable_cells, expected,
                        "fov={fov} yaw={yaw} range={range}"
                    );
                }
            }
        }
    }

    #[test]
    fn c_abi_tare_and_semantic_roundtrip() {
        let cfg = LtExploreTareConfig::default();
        let handle = lt_explore_tare_create(&cfg);
        assert!(!handle.is_null());

        let fcells = make_frontier_cells(16, 10);
        let frame = b"map";
        let sess = b"c-abi-session";
        let input = LtExploreInputView {
            exploration_grid: LtExploreGridView {
                width: 16,
                height: 10,
                resolution: 1.0,
                origin_x: 0.0,
                origin_y: 0.0,
                cells: fcells.as_ptr(),
                cells_len: fcells.len(),
            },
            live_observation_grid: LtExploreGridView {
                width: 0,
                height: 0,
                resolution: 0.0,
                origin_x: 0.0,
                origin_y: 0.0,
                cells: std::ptr::null(),
                cells_len: 0,
            },
            has_live_observation_grid: 0,
            robot_pose: LtExplorePose2D {
                x: 2.5,
                y: 3.5,
                yaw: 0.0,
            },
            visited_goals: std::ptr::null(),
            visited_goals_len: 0,
            stamp_s: 1.0,
            map_frame: frame.as_ptr() as *const c_char,
            map_frame_len: frame.len(),
            directed_target_x: 0.0,
            directed_target_y: 0.0,
            has_directed_target: 0,
            directed_intent_revision: 0,
            map: LtExploreMapIdentityView {
                frame_id: frame.as_ptr() as *const c_char,
                frame_id_len: frame.len(),
                session_id: sess.as_ptr() as *const c_char,
                session_id_len: sess.len(),
                map_id: std::ptr::null(),
                map_id_len: 0,
                map_content_epoch: 0,
                reset_epoch: 1,
                generation: 1,
                live: 1,
            },
        };

        let mut summary = std::mem::MaybeUninit::<LtExploreDecisionSummary>::zeroed();
        let rc = lt_explore_tare_plan(handle, &input, None, std::ptr::null(), summary.as_mut_ptr());
        assert_eq!(rc, LT_EXPLORE_OK);
        let summary = unsafe { summary.assume_init() };
        assert_eq!(summary.has_goal, 1);
        assert_eq!(summary.diagnostics.state_committed, 1);
        assert!(summary.candidate_count >= 1);
        assert!(summary.route_count >= 1);

        let mut cands = vec![LtExploreCandidate::default(); summary.candidate_count];
        assert_eq!(
            lt_explore_tare_copy_last_candidates(handle, cands.as_mut_ptr(), cands.len()),
            summary.candidate_count as i64
        );
        let mut route = vec![LtExplorePose2D::default(); summary.route_count];
        assert_eq!(
            lt_explore_tare_copy_last_route(handle, route.as_mut_ptr(), route.len()),
            summary.route_count as i64
        );

        let mut f_buf = [0 as c_char; 32];
        let mut s_buf = [0 as c_char; 32];
        let mut m_buf = [0 as c_char; 32];
        assert_eq!(
            lt_explore_tare_diagnostics_strings(
                handle,
                f_buf.as_mut_ptr(),
                f_buf.len(),
                s_buf.as_mut_ptr(),
                s_buf.len(),
                m_buf.as_mut_ptr(),
                m_buf.len(),
            ),
            LT_EXPLORE_OK
        );
        assert_eq!(
            unsafe { CStr::from_ptr(s_buf.as_ptr()) }.to_str().unwrap(),
            "c-abi-session"
        );

        assert_eq!(lt_explore_tare_configure(handle, &cfg), LT_EXPLORE_OK);
        lt_explore_tare_destroy(handle);
    }

    #[test]
    fn frontier_limits_and_c_abi_roundtrip() {
        let cells = make_frontier_cells(16, 10);
        let grid_raw = LtExploreGridView {
            width: 16,
            height: 10,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: cells.as_ptr(),
            cells_len: cells.len(),
        };
        let robot = LtExplorePose2D {
            x: 2.5,
            y: 3.5,
            yaw: 0.0,
        };
        // Frontier cell limit triggers resource_limited.
        let limited = lt_explore_analyze_frontiers(&grid_raw, &robot, 1, 3, 100, None, std::ptr::null());
        assert!(!limited.is_null());
        let mut summary = std::mem::MaybeUninit::<LtExploreFrontierSummary>::zeroed();
        assert_eq!(
            lt_explore_frontier_result_summary(limited, summary.as_mut_ptr()),
            LT_EXPLORE_OK
        );
        let summary = unsafe { summary.assume_init() };
        assert_eq!(summary.valid, 0);
        assert_eq!(summary.resource_limited, 1);
        assert_eq!(
            unsafe { CStr::from_ptr(summary.reason.as_ptr()) }.to_str().unwrap(),
            "resource_limit_frontier_cells"
        );
        lt_explore_frontier_result_destroy(limited);

        // Full frontier C ABI roundtrip.
        let ok = lt_explore_analyze_frontiers(&grid_raw, &robot, 1, 1000, 100, None, std::ptr::null());
        assert!(!ok.is_null());
        let mut s2 = std::mem::MaybeUninit::<LtExploreFrontierSummary>::zeroed();
        assert_eq!(lt_explore_frontier_result_summary(ok, s2.as_mut_ptr()), LT_EXPLORE_OK);
        let s2 = unsafe { s2.assume_init() };
        assert_eq!(s2.valid, 1);
        assert_eq!(s2.cluster_count, 1);
        assert_eq!(s2.frontier_cells, 10);

        let mut reach = vec![0u8; s2.cell_count];
        let mut dist = vec![0.0f64; s2.cell_count];
        assert_eq!(
            lt_explore_frontier_result_copy_maps(
                ok,
                reach.as_mut_ptr(),
                reach.len(),
                dist.as_mut_ptr(),
                dist.len()
            ),
            LT_EXPLORE_OK
        );
        assert_eq!(reach[3 * 16 + 2], 1);
        assert_eq!(dist[3 * 16 + 2], 0.0);

        let mut meta = std::mem::MaybeUninit::<LtExploreFrontierClusterMeta>::zeroed();
        assert_eq!(
            lt_explore_frontier_result_cluster_meta(ok, 0, meta.as_mut_ptr()),
            LT_EXPLORE_OK
        );
        let meta = unsafe { meta.assume_init() };
        assert_eq!(meta.cell_count, 10);
        let mut cluster_cells = vec![LtExploreCell::default(); meta.cell_count];
        assert_eq!(
            lt_explore_frontier_result_copy_cluster_cells(
                ok,
                0,
                cluster_cells.as_mut_ptr(),
                cluster_cells.len()
            ),
            LT_EXPLORE_OK
        );
        assert_eq!(cluster_cells.len(), 10);
        lt_explore_frontier_result_destroy(ok);
    }

    #[test]
    fn keypose_graph_limits_wall_occlusion_and_c_abi() {
        let mut cells = make_cells(12, 12, CELL_FREE);
        for r in 0..12 {
            cells[r * 12 + 6] = CELL_OCCUPIED;
        }
        let grid_raw = LtExploreGridView {
            width: 12,
            height: 12,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: cells.as_ptr(),
            cells_len: cells.len(),
        };
        let cfg = LtExploreKeyposeConfig {
            min_node_distance_m: 1.0,
            connect_distance_m: 8.0,
            max_nodes: 3,
            max_edges: 16,
            max_neighbor_links: 4,
        };
        let handle = lt_explore_keypose_graph_create(&cfg);
        assert!(!handle.is_null());
        let mut reason = [0 as c_char; 64];
        let p0 = LtExplorePose2D { x: 1.5, y: 1.5, yaw: 0.0 };
        let p1 = LtExplorePose2D { x: 3.5, y: 1.5, yaw: 0.0 };
        let p2 = LtExplorePose2D { x: 5.5, y: 1.5, yaw: 0.0 };
        let p3 = LtExplorePose2D { x: 5.5, y: 4.5, yaw: 0.0 };
        assert_eq!(
            lt_explore_keypose_graph_update(handle, &p0, &grid_raw, 1, None, std::ptr::null(), reason.as_mut_ptr(), reason.len()),
            LT_EXPLORE_OK
        );
        assert_eq!(
            lt_explore_keypose_graph_update(handle, &p1, &grid_raw, 2, None, std::ptr::null(), reason.as_mut_ptr(), reason.len()),
            LT_EXPLORE_OK
        );
        assert_eq!(
            lt_explore_keypose_graph_update(handle, &p2, &grid_raw, 3, None, std::ptr::null(), reason.as_mut_ptr(), reason.len()),
            LT_EXPLORE_OK
        );
        // 4th node hits max_nodes=3.
        assert_eq!(
            lt_explore_keypose_graph_update(handle, &p3, &grid_raw, 4, None, std::ptr::null(), reason.as_mut_ptr(), reason.len()),
            LT_EXPLORE_ERR_REJECTED
        );
        assert_eq!(
            unsafe { CStr::from_ptr(reason.as_ptr()) }.to_str().unwrap(),
            "resource_limit_keypose_nodes"
        );

        let cloned = lt_explore_keypose_graph_clone(handle);
        assert!(!cloned.is_null());
        let mut route = [LtExplorePose2D::default(); 4];
        let hops = lt_explore_keypose_graph_route_home(cloned, route.as_mut_ptr(), route.len());
        assert_eq!(hops, 2); // Direct LOS edge (0 <-> 2)
        assert_eq!(lt_explore_keypose_graph_reset(cloned), LT_EXPLORE_OK);
        let mut stats = LtExploreKeyposeStats::default();
        assert_eq!(lt_explore_keypose_graph_stats(handle, &mut stats), LT_EXPLORE_OK);
        assert_eq!(stats.nodes, 3); // Original unaffected by clone reset.
        lt_explore_keypose_graph_destroy(cloned);
        lt_explore_keypose_graph_destroy(handle);
    }

    #[test]
    fn tare_policy_directed_known_map_and_2opt_tour() {
        // Known-map LOS occlusion and forward FOV.
        let mut known = make_cells(9, 7, CELL_FREE);
        known[3 * 9 + 4] = CELL_OCCUPIED;
        let kgrid = GridView {
            width: 9,
            height: 7,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &known,
        };
        let mut cfg = LtExploreTareConfig::default();
        cfg.return_home_when_done = 0;
        cfg.sensor_range_m = 5.1;
        cfg.sensor_horizontal_fov_rad = 0.2;
        cfg.known_map_require_line_of_sight = 1;
        let mut policy = TarePolicy::new(cfg).unwrap();
        let dec = policy.plan(
            &ExploreInput {
                exploration_grid: kgrid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 2.5, y: 3.5, yaw: 0.0 },
                visited_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_saved_identity(1),
            },
            || false,
        );
        assert!(!dec.done);
        assert_eq!(dec.diagnostics.covered_reachable_cells, 2);

        // Directed target progress bias on symmetric frontiers.
        let mut sym = make_cells(21, 11, CELL_FREE);
        for r in 0..11 {
            sym[r * 21] = CELL_UNKNOWN;
            sym[r * 21 + 20] = CELL_UNKNOWN;
        }
        let sgrid = GridView {
            width: 21,
            height: 11,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &sym,
        };
        let mut dcfg = LtExploreTareConfig::default();
        dcfg.travel_weight = 0.0;
        dcfg.momentum_weight = 0.0;
        dcfg.revisit_weight = 0.0;
        dcfg.directed_progress_weight = 10.0;
        let mut dpolicy = TarePolicy::new(dcfg).unwrap();
        let ddec = dpolicy.plan(
            &ExploreInput {
                exploration_grid: sgrid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 10.5, y: 5.5, yaw: 0.0 },
                visited_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: Some(DirectedTarget { x: 100.0, y: 5.5 }),
                directed_intent_revision: 1,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(ddec.has_goal);
        assert!(ddec.goal_x > 10.5);
        assert_eq!(ddec.diagnostics.accepted_intent_revision, 1);
    }

    #[test]
    fn semantic_views_camera_turn_convergence_and_nan_isolation() {
        // Unsupported NaN heights isolate disconnected region.
        let cells = make_cells(11, 11, CELL_FREE);
        let grid = GridView {
            width: 11,
            height: 11,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut heights = vec![1.25; 121];
        for r in 0..11 {
            heights[r * 11 + 6] = f64::NAN;
        }
        let map = make_saved_identity(1);
        let input = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D { x: 5.5, y: 5.5, yaw: 0.0 },
            visited_goals: &[],
            stamp_s: 10.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: map.clone(),
        };
        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 3.0;
        cfg.sensor_horizontal_fov_rad = 1.0;
        cfg.max_plan_time_ms = 5000.0;
        let isolated = propose_semantic_views(&input, &heights, &map, &[], cfg, || false).unwrap();
        assert_eq!(isolated.diagnostics.reachable_free_cells, 66);
        assert!(isolated.candidates.iter().all(|c| c.x < 6.0 && c.z.is_finite()));

        // In-place camera turn convergence on small 7x7 grid.
        let small_cells = make_cells(7, 7, CELL_FREE);
        let small_grid = GridView {
            width: 7,
            height: 7,
            resolution: 0.1,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &small_cells,
        };
        let small_heights = vec![0.45; 49];
        let small_in = ExploreInput {
            exploration_grid: small_grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D { x: 0.35, y: 0.35, yaw: 0.0 },
            visited_goals: &[],
            stamp_s: 10.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: map.clone(),
        };
        let mut views = vec![LtExploreCameraView {
            pose: small_in.robot_pose,
            range_m: 3.0,
            horizontal_fov_rad: 1.0,
        }];
        let mut prev_cov = propose_semantic_views(&small_in, &small_heights, &map, &views, cfg, || false)
            .unwrap()
            .diagnostics
            .covered_reachable_cells;
        let mut exhausted = false;
        for _ in 0..12 {
            let prop = propose_semantic_views(&small_in, &small_heights, &map, &views, cfg, || false).unwrap();
            if prop.geometry_exhausted {
                assert_eq!(prop.reason, "camera_search_geometry_covered");
                exhausted = true;
                break;
            }
            let c = prop.candidates[0];
            views.push(LtExploreCameraView {
                pose: LtExplorePose2D { x: c.x, y: c.y, yaw: c.yaw },
                range_m: 3.0,
                horizontal_fov_rad: 1.0,
            });
            let after = propose_semantic_views(&small_in, &small_heights, &map, &views, cfg, || false)
                .unwrap()
                .diagnostics
                .covered_reachable_cells;
            assert!(after > prev_cov);
            prev_cov = after;
        }
        assert!(exhausted, "camera turn search did not converge");
    }

    #[test]
    fn bench_explore_core_latencies() {
        // 1. Frontier extraction on 200x200 (40,000-cell) multi-room occupancy grid.
        let w = 200;
        let h = 200;
        let mut cells = make_cells(w, h, CELL_FREE);
        for r in 0..h {
            for c in 0..w {
                if r < 10 || r >= h - 10 || c < 10 || c >= w - 10 {
                    cells[(r * w + c) as usize] = CELL_UNKNOWN;
                } else if (c == 70 || c == 130) && !(r >= 90 && r <= 110) {
                    cells[(r * w + c) as usize] = CELL_OCCUPIED;
                }
            }
        }
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.2,
            origin_x: -20.0,
            origin_y: -20.0,
            cells: &cells,
        };
        let robot = LtExplorePose2D {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        };

        let mut never = || false;
        let iters = 10;
        let t0 = Instant::now();
        let mut last_clusters = 0;
        for _ in 0..iters {
            let res = analyze_frontiers(&grid, robot, 3, 200_000, 4096, &mut never);
            assert!(res.valid);
            last_clusters = res.clusters.len();
        }
        let frontier_ms = t0.elapsed().as_secs_f64() * 1000.0 / (iters as f64);

        // 2. KeyposeGraph incremental build (500 nodes) + Dijkstra route_home.
        let mut kp_cfg = LtExploreKeyposeConfig::default();
        kp_cfg.min_node_distance_m = 0.5;
        kp_cfg.connect_distance_m = 3.0;
        let mut graph = KeyposeGraph::new(kp_cfg).unwrap();
        let t_kp = Instant::now();
        for i in 0..500 {
            let row = i / 25;
            let col = if row % 2 == 0 { i % 25 } else { 24 - (i % 25) };
            let x = -12.0 + (col as f64) * 1.0;
            let y = -12.0 + (row as f64) * 1.0;
            // Ensure free cell
            if let Some(c) = world_to_cell(&grid, x, y) {
                if grid.is_free(c.row, c.col) {
                    let _ = graph.update(
                        LtExplorePose2D { x, y, yaw: 0.0 },
                        &grid,
                        (i + 1) as u64,
                        &mut never,
                    );
                }
            }
        }
        let kp_build_ms = t_kp.elapsed().as_secs_f64() * 1000.0;
        let stats = graph.stats();
        let route_iters = 200;
        let t_route = Instant::now();
        let mut route_len = 0;
        for _ in 0..route_iters {
            route_len = graph.route_home().len();
        }
        let kp_route_us = t_route.elapsed().as_secs_f64() * 1_000_000.0 / (route_iters as f64);

        // 3. Full TARE step on 200x200 live grid.
        let mut tare_cfg = LtExploreTareConfig::default();
        tare_cfg.max_plan_time_ms = 5000.0;
        let mut policy = TarePolicy::new(tare_cfg).unwrap();
        let t_tare = Instant::now();
        for step in 1..=iters {
            let inp = ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: robot,
                visited_goals: &[],
                stamp_s: step as f64,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(step as u64, 1),
            };
            let dec = policy.plan(&inp, || false);
            assert!(dec.diagnostics.state_committed);
        }
        let tare_ms = t_tare.elapsed().as_secs_f64() * 1000.0 / (iters as f64);

        // 4. Semantic views on 100x100 grid with 16 history views.
        let sw = 100;
        let sh = 100;
        let scells = make_cells(sw, sh, CELL_FREE);
        let sgrid = GridView {
            width: sw,
            height: sh,
            resolution: 0.25,
            origin_x: -12.5,
            origin_y: -12.5,
            cells: &scells,
        };
        let sheights = vec![0.45; (sw * sh) as usize];
        let smap = make_saved_identity(1);
        let sinput = ExploreInput {
            exploration_grid: sgrid,
            live_observation_grid: None,
            robot_pose: robot,
            visited_goals: &[],
            stamp_s: 1.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: smap.clone(),
        };
        let views: Vec<LtExploreCameraView> = (0..16)
            .map(|i| LtExploreCameraView {
                pose: LtExplorePose2D {
                    x: -5.0 + (i as f64) * 0.6,
                    y: 0.0,
                    yaw: (i as f64) * 0.4,
                },
                range_m: 4.0,
                horizontal_fov_rad: 1.2,
            })
            .collect();
        let mut scfg = LtExploreTareConfig::default();
        scfg.sensor_range_m = 4.0;
        scfg.sensor_horizontal_fov_rad = 1.2;
        scfg.max_plan_time_ms = 5000.0;
        let t_sem = Instant::now();
        for _ in 0..5 {
            let prop =
                propose_semantic_views(&sinput, &sheights, &smap, &views, scfg, || false).unwrap();
            assert!(prop.map_valid);
        }
        let sem_ms = t_sem.elapsed().as_secs_f64() * 1000.0 / 5.0;

        println!(
            "[BENCH explore_core] frontier_200x200={frontier_ms:.3}ms (clusters={last_clusters}) | \
             keypose_build({}n/{}e)={kp_build_ms:.3}ms route_home={kp_route_us:.2}us (hops={route_len}) | \
             tare_step_200x200={tare_ms:.3}ms | semantic_views_100x100_16v={sem_ms:.3}ms",
            stats.nodes, stats.edges
        );
    }
}
