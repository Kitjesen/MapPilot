#![forbid(unsafe_code)]

use lingtu_map_io::common::{MapError, MapResult};
use lingtu_map_io::grids::LtMapGridMeta;
use crate::rolling_occupancy::{OCCUPANCY_FREE, OCCUPANCY_OCCUPIED};

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapExplorationProjectionConfig {
    pub robot_z_m: f32,
    pub obstacle_min_z_m: f32,
    pub obstacle_max_z_m: f32,
    pub inflation_radius_m: f32,
}

impl Default for LtMapExplorationProjectionConfig {
    fn default() -> Self {
        Self {
            robot_z_m: 0.0,
            obstacle_min_z_m: 0.10,
            obstacle_max_z_m: 1.20,
            inflation_radius_m: 0.45,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapExplorationGridSummary {
    pub meta: LtMapGridMeta,
    pub free_cells: usize,
    pub occupied_cells: usize,
    pub unknown_cells: usize,
}

/// Safe view of a 3D `RollingOccupancySnapshot` payload passed from FFI or Rust callers.
pub struct RollingSnapshotInput<'a> {
    pub resolution_m: f64,
    pub size_x: i32,
    pub size_y: i32,
    pub size_z: i32,
    pub origin_x_m: f64,
    pub origin_y_m: f64,
    pub origin_z_m: f64,
    pub state: &'a [u8],
}

/// Exact 3D `RollingOccupancySnapshot` -> 2D `ExplorationGridSnapshot` column projection
/// with conservative circular obstacle inflation.
///
/// Writes `rows * cols` elements into `grid_data_out` (`100.0` occupied, `0.0` free/unknown)
/// and `observed_out` (`1` observed, `0` unknown).
pub fn project_exploration_grid_into(
    snapshot: &RollingSnapshotInput<'_>,
    config: &LtMapExplorationProjectionConfig,
    grid_data_out: &mut [f32],
    observed_out: &mut [u8],
) -> MapResult<LtMapExplorationGridSummary> {
    if !snapshot.resolution_m.is_finite()
        || snapshot.resolution_m <= 0.0
        || snapshot.size_x <= 0
        || snapshot.size_y <= 0
        || snapshot.size_z <= 0
        || !snapshot.origin_x_m.is_finite()
        || !snapshot.origin_y_m.is_finite()
        || !snapshot.origin_z_m.is_finite()
    {
        return Err(MapError::invalid_arg(
            "rolling occupancy snapshot metadata is invalid",
        ));
    }

    let sx = snapshot.size_x as usize;
    let sy = snapshot.size_y as usize;
    let sz = snapshot.size_z as usize;
    let plane_cells = sx
        .checked_mul(sy)
        .ok_or_else(|| MapError::overflow("exploration grid cell count overflow"))?;
    let total_cells = plane_cells
        .checked_mul(sz)
        .ok_or_else(|| MapError::overflow("rolling occupancy snapshot cell count overflow"))?;
    if snapshot.state.len() != total_cells {
        return Err(MapError::invalid_arg(
            "rolling occupancy snapshot payload size is invalid",
        ));
    }

    if !config.robot_z_m.is_finite()
        || !config.obstacle_min_z_m.is_finite()
        || !config.obstacle_max_z_m.is_finite()
        || !config.inflation_radius_m.is_finite()
        || config.obstacle_min_z_m > config.obstacle_max_z_m
        || config.inflation_radius_m < 0.0
    {
        return Err(MapError::invalid_arg(
            "exploration projection configuration is invalid",
        ));
    }

    if grid_data_out.len() < plane_cells || observed_out.len() < plane_cells {
        return Err(MapError::capacity(
            "exploration grid output buffer is smaller than size_x * size_y",
        ));
    }

    let data = &mut grid_data_out[..plane_cells];
    let observed = &mut observed_out[..plane_cells];
    data.fill(0.0);
    observed.fill(0);

    // Match C++ center_z and relative_z rounding semantics exactly.
    let mut valid_zs = Vec::with_capacity(sz);
    for z in 0..sz {
        let center_z =
            (snapshot.origin_z_m + ((z as f32 + 0.5_f32) as f64) * snapshot.resolution_m) as f32;
        let relative_z = center_z - config.robot_z_m;
        if relative_z >= config.obstacle_min_z_m && relative_z <= config.obstacle_max_z_m {
            valid_zs.push(z);
        }
    }

    let mut occupied = vec![0u8; plane_cells];
    for &z in &valid_zs {
        let layer = &snapshot.state[z * plane_cells..(z + 1) * plane_cells];
        for i in 0..plane_cells {
            let state = layer[i];
            if state == OCCUPANCY_OCCUPIED {
                occupied[i] = 1;
                data[i] = 100.0;
                observed[i] = 1;
            } else if state == OCCUPANCY_FREE {
                observed[i] = 1;
            }
        }
    }

    finalize_exploration_projection(
        &occupied,
        snapshot.size_x,
        snapshot.size_y,
        snapshot.resolution_m,
        snapshot.origin_x_m,
        snapshot.origin_y_m,
        config.inflation_radius_m,
        data,
        observed,
    )
}

/// Shared circular obstacle inflation + summary counting for both dense snapshot
/// projection and direct packed-bitmap `RollingOccupancyGrid::project_exploration_2d_into`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn finalize_exploration_projection(
    occupied: &[u8],
    size_x: i32,
    size_y: i32,
    resolution_m: f64,
    origin_x_m: f64,
    origin_y_m: f64,
    inflation_radius_m: f32,
    data: &mut [f32],
    observed: &mut [u8],
) -> MapResult<LtMapExplorationGridSummary> {
    let sx = size_x as usize;
    let sy = size_y as usize;
    let plane_cells = sx * sy;

    let inflation_r = inflation_radius_m as f64;
    let res = resolution_m;
    let max_dim = sx.max(sy) as i32;
    let inflation_cells_f = (inflation_r / res).ceil();
    let inflation_cells = if inflation_cells_f >= max_dim as f64 {
        max_dim
    } else {
        inflation_cells_f as i32
    };

    if inflation_cells > 0 {
        let inflation_sq = inflation_r * inflation_r;
        let mut spans: Vec<(i32, i32, i32)> = Vec::with_capacity((2 * inflation_cells + 1) as usize);
        for dr in -inflation_cells..=inflation_cells {
            let dy = (dr as f64) * res;
            let dy2 = dy * dy;
            if dy2 > inflation_sq + 1e-12 {
                continue;
            }
            let mut dc_min = i32::MAX;
            let mut dc_max = i32::MIN;
            for dc in -inflation_cells..=inflation_cells {
                let dx = (dc as f64) * res;
                if dx * dx + dy2 <= inflation_sq + 1e-12 {
                    if dc < dc_min {
                        dc_min = dc;
                    }
                    if dc > dc_max {
                        dc_max = dc;
                    }
                }
            }
            if dc_min <= dc_max {
                spans.push((dr, dc_min, dc_max));
            }
        }

        let rows_i32 = size_y;
        let cols_i32 = size_x;
        for row in 0..sy {
            let src_row_off = row * sx;
            for col in 0..sx {
                if occupied[src_row_off + col] == 0 {
                    continue;
                }
                let r_i32 = row as i32;
                let c_i32 = col as i32;
                for &(dr, dc_min, dc_max) in &spans {
                    let target_row = r_i32 + dr;
                    if target_row < 0 || target_row >= rows_i32 {
                        continue;
                    }
                    let c0 = (c_i32 + dc_min).max(0) as usize;
                    let c1 = (c_i32 + dc_max).min(cols_i32 - 1) as usize;
                    if c0 <= c1 {
                        let dst_off = target_row as usize * sx;
                        data[dst_off + c0..=dst_off + c1].fill(100.0);
                        observed[dst_off + c0..=dst_off + c1].fill(1);
                    }
                }
            }
        }
    }

    let mut free_cells = 0usize;
    let mut occupied_cells = 0usize;
    let mut unknown_cells = 0usize;
    for i in 0..plane_cells {
        if observed[i] == 0 {
            unknown_cells += 1;
        } else if data[i] >= 65.0 {
            occupied_cells += 1;
        } else {
            free_cells += 1;
        }
    }

    Ok(LtMapExplorationGridSummary {
        meta: LtMapGridMeta {
            rows: size_y,
            cols: size_x,
            resolution: resolution_m,
            origin_x: origin_x_m,
            origin_y: origin_y_m,
        },
        free_cells,
        occupied_cells,
        unknown_cells,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rolling_occupancy::OCCUPANCY_UNKNOWN;

    fn make_3x3x3_snapshot() -> Vec<u8> {
        let mut state = vec![OCCUPANCY_UNKNOWN; 27];
        for y in 0..3 {
            for x in 0..3 {
                state[(1 * 3 + y) * 3 + x] = OCCUPANCY_FREE;
            }
        }
        state[(1 * 3 + 1) * 3 + 1] = OCCUPANCY_OCCUPIED;
        state
    }

    #[test]
    fn projects_trinary_inflates_and_respects_height_band() {
        let state = make_3x3x3_snapshot();
        let snap = RollingSnapshotInput {
            resolution_m: 1.0,
            size_x: 3,
            size_y: 3,
            size_z: 3,
            origin_x_m: -1.5,
            origin_y_m: -1.5,
            origin_z_m: -1.5,
            state: &state,
        };

        let mut data = vec![0.0f32; 9];
        let mut obs = vec![0u8; 9];

        // Trinary columns with zero inflation
        let cfg = LtMapExplorationProjectionConfig {
            robot_z_m: 0.0,
            obstacle_min_z_m: -0.1,
            obstacle_max_z_m: 0.6,
            inflation_radius_m: 0.0,
        };
        let sum = project_exploration_grid_into(&snap, &cfg, &mut data, &mut obs).unwrap();
        assert_eq!(sum.occupied_cells, 1);
        assert_eq!(sum.free_cells, 8);
        assert_eq!(sum.unknown_cells, 0);
        assert_eq!(data[4], 100.0);

        // Conservative 1.01 m inflation covers the 4-connected cross (5 cells)
        let cfg_inf = LtMapExplorationProjectionConfig {
            inflation_radius_m: 1.01,
            ..cfg
        };
        let sum_inf = project_exploration_grid_into(&snap, &cfg_inf, &mut data, &mut obs).unwrap();
        assert_eq!(sum_inf.occupied_cells, 5);
        assert_eq!(sum_inf.free_cells, 4);
        assert_eq!(sum_inf.unknown_cells, 0);

        // Unobserved height band stays unknown
        let cfg_high = LtMapExplorationProjectionConfig {
            robot_z_m: 10.0,
            obstacle_min_z_m: 0.0,
            obstacle_max_z_m: 1.0,
            inflation_radius_m: 0.0,
        };
        let sum_high =
            project_exploration_grid_into(&snap, &cfg_high, &mut data, &mut obs).unwrap();
        assert_eq!(sum_high.occupied_cells, 0);
        assert_eq!(sum_high.free_cells, 0);
        assert_eq!(sum_high.unknown_cells, 9);
    }

    #[test]
    fn bitmap_projection_matches_snapshot_after_roll() {
        use crate::rolling_occupancy::{
            LtMapRollingOccConfig, LtMapRollingOccFrameParams, RollingOccupancyGrid,
        };
        use lingtu_map_io::common::{CloudSlice, LT_MAP_CLOUD_XYZ_F32_INTERLEAVED};

        let mut grid = RollingOccupancyGrid::new(LtMapRollingOccConfig {
            size_x: 24,
            size_y: 24,
            size_z: 12,
            roll_margin_x: 4,
            roll_margin_y: 4,
            roll_margin_z: 2,
            resolution_m: 0.25,
            max_ray_range_m: 6.0,
            hit_log_odds: 0.85,
            miss_log_odds: 0.40,
            min_log_odds: -2.0,
            max_log_odds: 3.5,
            occupied_probability: 0.65,
            inflation_radius_m: 0.0,
            inflation_z_up_m: 0.0,
            inflation_z_down_m: 0.0,
            ground_height_m: 0.0,
            local_update_range_x_m: 3.0,
            local_update_range_y_m: 3.0,
            local_update_range_z_m: 1.5,
            decay_after_ns: 0,
            decay_factor: 1.0,
            auto_roll: 1,
            reject_out_of_order: 0,
            _pad: [0; 6],
        })
        .unwrap();

        // Feed two frames shifting origin so ring_x / ring_y / ring_z are all non-zero.
        let pts1: Vec<f32> = vec![1.5, 0.2, 0.3, -1.2, 1.0, 0.4, 0.5, -1.5, 0.2, 2.0, 1.5, 0.5];
        let pts2: Vec<f32> = vec![3.1, 1.9, 0.6, 0.4, 2.3, 0.7, 2.6, 0.1, 0.5, 3.3, 2.5, 0.8];
        for (idx, (origin, pts)) in [([0.0, 0.0, 0.2], &pts1), ([1.75, 1.5, 0.5], &pts2)]
            .into_iter()
            .enumerate()
        {
            let cloud = CloudSlice {
                layout: LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
                point_count: pts.len() / 3,
                interleaved: pts,
                x: &[],
                y: &[],
                z: &[],
                precise_xyz: None,
            };
            let params = LtMapRollingOccFrameParams {
                stamp_ns: (idx as i64 + 1) * 100_000_000,
                decay_stamp_ns: (idx as i64 + 1) * 100_000_000,
                sensor_origin_x_m: origin[0],
                sensor_origin_y_m: origin[1],
                sensor_origin_z_m: origin[2],
            };
            grid.update(&cloud, "map", &params).unwrap();
        }

        let cfg = LtMapExplorationProjectionConfig {
            robot_z_m: 0.3,
            obstacle_min_z_m: -0.1,
            obstacle_max_z_m: 1.0,
            inflation_radius_m: 0.45,
        };
        let snap = grid.snapshot();
        let plane = (snap.size_x * snap.size_y) as usize;
        let mut ref_data = vec![0.0f32; plane];
        let mut ref_obs = vec![0u8; plane];
        let ref_sum = project_exploration_grid_into(
            &RollingSnapshotInput {
                resolution_m: snap.resolution_m,
                size_x: snap.size_x,
                size_y: snap.size_y,
                size_z: snap.size_z,
                origin_x_m: snap.origin_x_m,
                origin_y_m: snap.origin_y_m,
                origin_z_m: snap.origin_z_m,
                state: &snap.state,
            },
            &cfg,
            &mut ref_data,
            &mut ref_obs,
        )
        .unwrap();

        let mut fast_data = vec![0.0f32; plane];
        let mut fast_obs = vec![0u8; plane];
        let fast_sum = grid
            .project_exploration_2d_into(&cfg, &mut fast_data, &mut fast_obs)
            .unwrap();

        assert_eq!(fast_sum, ref_sum);
        assert_eq!(fast_data, ref_data);
        assert_eq!(fast_obs, ref_obs);
    }

    #[test]
    fn rejects_invalid_config_and_small_buffers() {
        let state = make_3x3x3_snapshot();
        let snap = RollingSnapshotInput {
            resolution_m: 1.0,
            size_x: 3,
            size_y: 3,
            size_z: 3,
            origin_x_m: -1.5,
            origin_y_m: -1.5,
            origin_z_m: -1.5,
            state: &state,
        };
        let mut data = vec![0.0f32; 9];
        let mut obs = vec![0u8; 9];
        let bad = LtMapExplorationProjectionConfig {
            robot_z_m: 0.0,
            obstacle_min_z_m: 1.0,
            obstacle_max_z_m: 0.5,
            inflation_radius_m: 0.0,
        };
        assert!(project_exploration_grid_into(&snap, &bad, &mut data, &mut obs).is_err());
        let mut short = vec![0.0f32; 4];
        assert!(project_exploration_grid_into(
            &snap,
            &LtMapExplorationProjectionConfig::default(),
            &mut short,
            &mut obs
        )
        .is_err());
    }
}
