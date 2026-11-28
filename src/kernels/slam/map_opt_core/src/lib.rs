//! LingTu zero-dependency Rust SLAM pose-graph optimization, loop-closure ICP,
//! online incremental loop-closure backend, and map assembly compute kernel (`lingtu_map_opt_core`).
//!
//! Exposes a non-unwinding `extern "C"` ABI following `src/kernels/CONTRACT.md`:
//! - `std`-only (zero external crates)
//! - `#[forbid(unsafe_code)]` on every pure math/solver submodule
//! - `catch_unwind` + entry null/bounds/overflow checks on every FFI boundary
//! - ABI version, struct-size probes, opaque RAII handles, and `lt_map_opt_last_error`

#[forbid(unsafe_code)]
pub mod assembly;
#[forbid(unsafe_code)]
pub mod cli;
#[forbid(unsafe_code)]
pub mod cloud_io;
#[forbid(unsafe_code)]
pub mod constraints;
#[forbid(unsafe_code)]
pub mod loop_icp;
#[forbid(unsafe_code)]
pub mod map;
#[forbid(unsafe_code)]
pub mod online_backend;
#[forbid(unsafe_code)]
pub mod pgo;
#[forbid(unsafe_code)]
pub mod pipeline;
#[forbid(unsafe_code)]
pub mod pose_math;
#[forbid(unsafe_code)]
pub mod se3;

mod ffi;
pub use ffi::*;

use std::cell::RefCell;
use std::ffi::c_char;
use std::panic::catch_unwind;
use std::panic::AssertUnwindSafe;
use std::slice;

pub use assembly::{LtMapOptAssemblyConfig, LtMapOptAssemblyStats};
pub use loop_icp::{
    FlatKdTree, LoopBatchOutput, LtMapOptCandidateDiag, LtMapOptIcp6Config, LtMapOptIcp6Result,
    LtMapOptLoopOptions, LtMapOptPlaneInfo, LtMapOptPlaneSample, PreparedCloud,
};
pub use online_backend::{
    LtMapOptOnlineConfig, LtMapOptOnlineLoopResult, OnlineBackend, OnlinePreviewGrid,
    LT_MAP_OPT_ONLINE_REASON_ACCEPTED, LT_MAP_OPT_ONLINE_REASON_AMBIGUOUS_PLACE,
    LT_MAP_OPT_ONLINE_REASON_CANDIDATE_BUDGET_PENDING,
    LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_INCONSISTENT,
    LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_PENDING, LT_MAP_OPT_ONLINE_REASON_FITNESS_REJECTED,
    LT_MAP_OPT_ONLINE_REASON_ICP_NOT_CONVERGED, LT_MAP_OPT_ONLINE_REASON_INSUFFICIENT_GEOMETRY,
    LT_MAP_OPT_ONLINE_REASON_NONFINITE_TRANSFORM, LT_MAP_OPT_ONLINE_REASON_NO_CANDIDATE,
    LT_MAP_OPT_ONLINE_REASON_OVERLAP_REJECTED, LT_MAP_OPT_ONLINE_REASON_VALID_GEOMETRY,
};
pub use pgo::{
    LtMapOptEdge, LtMapOptGravityPrior, LtMapOptPgoConfig, LtMapOptPgoReport,
    LT_MAP_OPT_KERNEL_CAUCHY, LT_MAP_OPT_KERNEL_HUBER, LT_MAP_OPT_KERNEL_L2,
    LT_MAP_OPT_PGO_DISCONNECTED, LT_MAP_OPT_PGO_GRAVITY_INCONSISTENT,
    LT_MAP_OPT_PGO_INVALID_CONSTRAINT, LT_MAP_OPT_PGO_INVALID_GRAVITY_REF,
    LT_MAP_OPT_PGO_INVALID_INPUT, LT_MAP_OPT_PGO_INVALID_POSE, LT_MAP_OPT_PGO_NO_CONSTRAINTS,
    LT_MAP_OPT_PGO_OK, LT_MAP_OPT_PGO_QUALITY_FAILED, LT_MAP_OPT_PGO_SOLVER_FAILED,
    LT_MAP_OPT_SOLVER_PCG, LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
};
pub use se3::{LtMapOptPoint, LtMapOptPose};

pub const LT_MAP_OPT_CORE_ABI_VERSION: u32 = 2;

pub const LT_MAP_OPT_OK: i32 = 0;
pub const LT_MAP_OPT_ERR_NULL_PTR: i32 = -1;
pub const LT_MAP_OPT_ERR_INVALID_ARG: i32 = -2;
pub const LT_MAP_OPT_ERR_CAPACITY: i32 = -3;
pub const LT_MAP_OPT_ERR_DEGENERATE: i32 = -4;
pub const LT_MAP_OPT_ERR_PANIC: i32 = -255;

pub struct LtMapOptKdTreeHandle {
    pub(crate) inner: FlatKdTree,
}

pub struct LtMapOptPreparedCloudHandle {
    pub(crate) inner: PreparedCloud,
}

pub struct LtMapOptLoopBatchHandle {
    pub(crate) inner: LoopBatchOutput,
}

pub struct LtMapOptPgoSolverHandle {
    pub(crate) config: LtMapOptPgoConfig,
    pub(crate) last_report: LtMapOptPgoReport,
}

pub struct LtMapOptOnlineBackendHandle {
    pub(crate) inner: OnlineBackend,
}

pub struct LtMapOptPreviewGridHandle {
    pub(crate) inner: OnlinePreviewGrid,
}

thread_local! {
    static LAST_ERROR: RefCell<[u8; 256]> = const { RefCell::new([0u8; 256]) };
}

pub(crate) fn set_last_error(msg: &str) {
    LAST_ERROR.with(|buf| {
        let mut arr = buf.borrow_mut();
        let bytes = msg.as_bytes();
        let n = bytes.len().min(arr.len() - 1);
        arr[..n].copy_from_slice(&bytes[..n]);
        arr[n] = 0;
    });
}

pub(crate) fn clear_last_error() {
    LAST_ERROR.with(|buf| {
        buf.borrow_mut()[0] = 0;
    });
}

#[inline]
pub(crate) fn ffi_guard<F: FnOnce() -> i32>(f: F) -> i32 {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(rc) => rc,
        Err(_) => {
            set_last_error("panic caught at lingtu_map_opt_core C ABI boundary");
            LT_MAP_OPT_ERR_PANIC
        }
    }
}

/// Helper to slice a packed concatenated cloud buffer `(all_points, offsets[0..=count])`.
pub(crate) unsafe fn unpack_cloud_slices<'a>(
    all_points: *const LtMapOptPoint,
    total_points: usize,
    cloud_offsets: *const usize,
    cloud_count: usize,
) -> Result<Vec<&'a [LtMapOptPoint]>, &'static str> {
    if cloud_count == 0 {
        return Ok(Vec::new());
    }
    if cloud_offsets.is_null() {
        return Err("null cloud_offsets");
    }
    if total_points > 0 && all_points.is_null() {
        return Err("null all_points with non-zero total_points");
    }
    let Some(offsets_len) = cloud_count.checked_add(1) else {
        return Err("cloud_count overflow");
    };
    let offsets = slice::from_raw_parts(cloud_offsets, offsets_len);
    let points = if total_points == 0 {
        &[]
    } else {
        slice::from_raw_parts(all_points, total_points)
    };
    let mut slices = Vec::with_capacity(cloud_count);
    for i in 0..cloud_count {
        let start = offsets[i];
        let end = offsets[i + 1];
        if start > end || end > total_points {
            return Err("invalid cloud_offsets range");
        }
        slices.push(&points[start..end]);
    }
    Ok(slices)
}

// ============================================================================
// ABI Version, Diagnostic & Struct Size Probes
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_map_opt_core_abi_version() -> u32 {
    LT_MAP_OPT_CORE_ABI_VERSION
}

#[no_mangle]
pub extern "C" fn lt_map_opt_last_error() -> *const c_char {
    LAST_ERROR.with(|buf| buf.borrow().as_ptr() as *const c_char)
}

#[no_mangle]
pub extern "C" fn lt_map_opt_clear_error() {
    let _ = catch_unwind(clear_last_error);
}

#[no_mangle]
pub extern "C" fn lt_map_opt_reason_str(code: u32) -> *const c_char {
    loop_icp::reason_to_cstr_bytes(code).as_ptr() as *const c_char
}

#[no_mangle]
pub extern "C" fn lt_map_opt_online_reason_str(code: u32) -> *const c_char {
    online_backend::online_reason_to_cstr_bytes(code).as_ptr() as *const c_char
}

#[no_mangle]
pub extern "C" fn lt_map_opt_pose_size() -> usize {
    std::mem::size_of::<LtMapOptPose>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_point_size() -> usize {
    std::mem::size_of::<LtMapOptPoint>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_edge_size() -> usize {
    std::mem::size_of::<LtMapOptEdge>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_gravity_prior_size() -> usize {
    std::mem::size_of::<LtMapOptGravityPrior>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_pgo_config_size() -> usize {
    std::mem::size_of::<LtMapOptPgoConfig>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_pgo_report_size() -> usize {
    std::mem::size_of::<LtMapOptPgoReport>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_loop_options_size() -> usize {
    std::mem::size_of::<LtMapOptLoopOptions>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_plane_sample_size() -> usize {
    std::mem::size_of::<LtMapOptPlaneSample>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_plane_info_size() -> usize {
    std::mem::size_of::<LtMapOptPlaneInfo>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_candidate_diag_size() -> usize {
    std::mem::size_of::<LtMapOptCandidateDiag>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_icp6_config_size() -> usize {
    std::mem::size_of::<LtMapOptIcp6Config>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_icp6_result_size() -> usize {
    std::mem::size_of::<LtMapOptIcp6Result>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_assembly_config_size() -> usize {
    std::mem::size_of::<LtMapOptAssemblyConfig>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_assembly_stats_size() -> usize {
    std::mem::size_of::<LtMapOptAssemblyStats>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_online_config_size() -> usize {
    std::mem::size_of::<LtMapOptOnlineConfig>()
}

#[no_mangle]
pub extern "C" fn lt_map_opt_online_loop_result_size() -> usize {
    std::mem::size_of::<LtMapOptOnlineLoopResult>()
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_io_cli;
