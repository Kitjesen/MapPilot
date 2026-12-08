//! LingTu zero-dependency Rust spatial, voxel, occupancy, no-go, stair, PCD,
//! 2D grid, exploration projection, and point-cloud edit kernel (`lingtu_map_core_rs`).
//!
//! Composed from `lingtu_map_io`, `lingtu_map_dufo`, and `lingtu_map_occ`.

pub use lingtu_map_dufo::{dufo, under_floor};
pub use lingtu_map_io::{common, pcd, spatial_chunks};
pub use lingtu_map_occ::{
    block_grid, edit, exploration_projection, grids, no_go, rolling_occupancy, stairs, surface,
    voxel,
};

#[cfg(test)]
mod tests;
