//! LingTu unified navigation core (`lingtu_nav_core`, ABI v6).
//!
//! Pure safe Rust compute kernels (`#[forbid(unsafe_code)]`, `std`-only) sit in
//! top-level domain modules; thin `catch_unwind`-guarded C ABI entrypoints live
//! in `ffi::*`.

#[forbid(unsafe_code)]
pub mod body;
#[forbid(unsafe_code)]
pub mod bspline;
#[forbid(unsafe_code)]
pub mod bspline_opt;
#[forbid(unsafe_code)]
pub mod control;
#[forbid(unsafe_code)]
pub mod dyn_astar;
#[forbid(unsafe_code)]
pub mod dynamic_clear;
#[forbid(unsafe_code)]
pub mod esdf_3d;
#[forbid(unsafe_code)]
pub mod lbfgs;
pub mod local_map;
#[forbid(unsafe_code)]
pub mod motion_layer;
#[forbid(unsafe_code)]
pub mod mppi_3d;
#[forbid(unsafe_code)]
pub mod nav_fsm;
#[forbid(unsafe_code)]
pub mod nav_gates;
#[forbid(unsafe_code)]
pub mod plan_manage;
#[forbid(unsafe_code)]
pub mod poly_traj;
#[forbid(unsafe_code)]
pub mod recovery;
#[forbid(unsafe_code)]
pub mod scan_grid;
#[forbid(unsafe_code)]
pub mod terrain;

pub mod ffi;
pub(crate) mod worker_pool;
pub use ffi::*;

use body::{LtNavBodyPart, LtNavPreparedPart, LtNavTerrainSurface};
use bspline::LtScanBsplineView;
use bspline_opt::{
    LtScanOptConstrainedInput, LtScanOptReboundInput, LtScanOptRefineInput,
    LtScanOptSolveConstrainedInput, LtScanOptSolveOutput, LtScanOptSolveReboundInput,
    LtScanOptSolveRefineInput,
};
use control::{
    LtNavCmdSafetyConfig, LtNavCmdSafetyDecision, LtNavFinalEvalInput, LtNavFinalSafetyParams,
    LtNavFollowerDiagnostics, LtNavFollowerOutput, LtNavFollowerParams, LtNavFollowerState,
    LtNavSmootherConfig, LtNavSmootherOutput, LtNavSmootherState,
};
use lbfgs::LtScanLbfgsParams;
use motion_layer::{
    LtDynamicCluster, LtMotionCellQuery, LtMotionLayerConfig, LtMotionLayerStats,
    LtPredictedVolume,
};
use nav_fsm::{LtNavFsmBlockedRegion, LtNavFsmConfig};
use plan_manage::{
    LtScanBoundedSeedInput, LtScanBoundedSeedOutput, LtScanControllerOutput,
    LtScanControllerParams, LtScanControllerState, LtScanDecelerateInput, LtScanDecelerateOutput,
    LtScanReboundContSeedInput, LtScanReboundPolySeedInput, LtScanRefSeedInput, LtScanRetimeInput,
    LtScanRetimeOutput,
};
use recovery::{
    LtNavBlockageGateInput, LtNavBlockageGateOutput, LtNavRecoveryConfig, LtNavRecoveryStep,
};
use scan_grid::{
    LtScanBodyConfig, LtScanClearanceDeparture, LtScanGridConfig, LtScanNoGoBox, LtScanPrediction,
};

pub const LT_NAV_CORE_ABI_VERSION: u32 = 7;

#[inline]
pub(crate) fn catch_c<T, F: FnOnce() -> T>(fallback: T, f: F) -> T {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)) {
        Ok(val) => val,
        Err(_) => fallback,
    }
}

// ============================================================================
// ABI Version & Struct Size Probes
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_nav_core_abi_version() -> u32 {
    LT_NAV_CORE_ABI_VERSION
}

macro_rules! size_probe {
    ($fn_name:ident, $ty:ty) => {
        #[no_mangle]
        pub extern "C" fn $fn_name() -> usize {
            std::mem::size_of::<$ty>()
        }
    };
}

size_probe!(lt_scan_grid_config_size, LtScanGridConfig);
size_probe!(lt_scan_body_config_size, LtScanBodyConfig);
size_probe!(lt_scan_no_go_box_size, LtScanNoGoBox);
size_probe!(lt_scan_prediction_size, LtScanPrediction);
size_probe!(lt_scan_clearance_departure_size, LtScanClearanceDeparture);
size_probe!(lt_scan_bspline_view_size, LtScanBsplineView);
size_probe!(lt_motion_layer_config_size, LtMotionLayerConfig);
size_probe!(lt_motion_layer_stats_size, LtMotionLayerStats);
size_probe!(lt_motion_cell_query_size, LtMotionCellQuery);
size_probe!(lt_dynamic_cluster_size, LtDynamicCluster);
size_probe!(lt_predicted_volume_size, LtPredictedVolume);
size_probe!(lt_scan_opt_rebound_input_size, LtScanOptReboundInput);
size_probe!(lt_scan_opt_refine_input_size, LtScanOptRefineInput);
size_probe!(lt_scan_opt_constrained_input_size, LtScanOptConstrainedInput);
size_probe!(lt_scan_lbfgs_params_size, LtScanLbfgsParams);
size_probe!(lt_scan_opt_solve_output_size, LtScanOptSolveOutput);
size_probe!(lt_scan_opt_solve_refine_input_size, LtScanOptSolveRefineInput);
size_probe!(
    lt_scan_opt_solve_constrained_input_size,
    LtScanOptSolveConstrainedInput
);
size_probe!(
    lt_scan_opt_solve_rebound_input_size,
    LtScanOptSolveReboundInput
);
size_probe!(lt_nav_body_part_size, LtNavBodyPart);
size_probe!(lt_nav_prepared_part_size, LtNavPreparedPart);
size_probe!(lt_nav_terrain_surface_size, LtNavTerrainSurface);
size_probe!(lt_nav_smoother_config_size, LtNavSmootherConfig);
size_probe!(lt_nav_smoother_state_size, LtNavSmootherState);
size_probe!(lt_nav_smoother_output_size, LtNavSmootherOutput);
size_probe!(lt_nav_follower_params_size, LtNavFollowerParams);
size_probe!(lt_nav_follower_state_size, LtNavFollowerState);
size_probe!(lt_nav_follower_output_size, LtNavFollowerOutput);
size_probe!(lt_nav_follower_diagnostics_size, LtNavFollowerDiagnostics);
size_probe!(lt_nav_cmd_safety_config_size, LtNavCmdSafetyConfig);
size_probe!(lt_nav_cmd_safety_decision_size, LtNavCmdSafetyDecision);
size_probe!(lt_nav_final_safety_params_size, LtNavFinalSafetyParams);
// ABI v6 probes (poly_traj + plan_manage)
size_probe!(lt_scan_bounded_seed_input_size, LtScanBoundedSeedInput);
size_probe!(lt_scan_bounded_seed_output_size, LtScanBoundedSeedOutput);
size_probe!(lt_scan_ref_seed_input_size, LtScanRefSeedInput);
size_probe!(lt_scan_retime_input_size, LtScanRetimeInput);
size_probe!(lt_scan_retime_output_size, LtScanRetimeOutput);
size_probe!(lt_scan_controller_params_size, LtScanControllerParams);
size_probe!(lt_scan_controller_state_size, LtScanControllerState);
size_probe!(lt_scan_controller_output_size, LtScanControllerOutput);
size_probe!(
    lt_scan_rebound_poly_seed_input_size,
    LtScanReboundPolySeedInput
);
size_probe!(
    lt_scan_rebound_cont_seed_input_size,
    LtScanReboundContSeedInput
);
size_probe!(lt_scan_decelerate_input_size, LtScanDecelerateInput);
size_probe!(lt_scan_decelerate_output_size, LtScanDecelerateOutput);
// ABI v7 probes (recovery + blockage_gate + nav_fsm + final_eval)
size_probe!(lt_nav_recovery_config_size, LtNavRecoveryConfig);
size_probe!(lt_nav_recovery_step_size, LtNavRecoveryStep);
size_probe!(lt_nav_blockage_gate_input_size, LtNavBlockageGateInput);
size_probe!(lt_nav_blockage_gate_output_size, LtNavBlockageGateOutput);
size_probe!(lt_nav_fsm_config_size, LtNavFsmConfig);
size_probe!(lt_nav_fsm_blocked_region_size, LtNavFsmBlockedRegion);
size_probe!(lt_nav_final_eval_input_size, LtNavFinalEvalInput);
