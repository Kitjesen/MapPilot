//! LingTu zero-dependency Rust spatial, voxel, occupancy, no-go, stair, PCD,
//! 2D grid, exploration projection, and point-cloud edit kernel (`lingtu_map_core_rs`).
//!
//! Exposes a non-unwinding `extern "C"` ABI following `src/kernels/CONTRACT.md`:
//! - `std`-only (zero external crates)
//! - `0 unsafe` across every pure algorithm submodule (`#![forbid(unsafe_code)]`)
//! - `catch_unwind` + entry null/bounds/overflow validation on every FFI entrypoint
//! - ABI version, struct-size probes, opaque RAII handles, and `lt_map_last_error`

pub mod block_grid;
pub mod common;
pub mod dufo;
pub mod edit;
pub mod exploration_projection;
pub mod grids;
pub mod no_go;
pub mod pcd;
pub mod rolling_occupancy;
pub mod semantic_occupancy;
pub mod spatial_chunks;
pub mod stairs;
pub mod surface;
pub mod terrain_semantics;
pub mod under_floor;
pub mod voxel;

mod ffi;
pub use ffi::*;

pub const LT_MAP_CORE_ABI_VERSION: u32 = 2;

#[cfg(test)]
mod tests;
