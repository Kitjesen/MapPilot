//! LingTu 3D MPPI local controller, closed-loop velocity smoothing, safety gating, and recovery.
//!
//! Pure safe Rust (`#[forbid(unsafe_code)]`, `std`-only).

#[forbid(unsafe_code)]
pub mod control;
#[forbid(unsafe_code)]
pub mod mppi_3d;
#[forbid(unsafe_code)]
pub mod recovery;
