//! LingTu unified navigation core (`lingtu_nav_core`, ABI v7).
//!
//! Pure safe Rust compute kernels (`#[forbid(unsafe_code)]`, `std`-only).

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
pub mod plan_manage;
#[forbid(unsafe_code)]
pub mod poly_traj;
#[forbid(unsafe_code)]
pub mod recovery;
#[forbid(unsafe_code)]
pub mod scan_grid;
#[forbid(unsafe_code)]
pub mod terrain;

pub const LT_NAV_CORE_ABI_VERSION: u32 = 7;
