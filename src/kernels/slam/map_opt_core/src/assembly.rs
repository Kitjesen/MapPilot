//! Pose-corrected submap point-cloud transformation, deterministic voxel
//! deduplication, save-time dynamic/outlier map assembly, and pose-graph
//! constraint merging / sequential bridge selection.
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

use crate::loop_icp::{voxel_key, FlatKdTree, VoxelKey};
use crate::pgo::{connected_pose_indices, LtMapOptEdge};
use crate::se3::{fast_map_with_capacity, FastHashMap, LtMapOptPoint, LtMapOptPose, RigidTransform};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptAssemblyConfig {
    /// Voxel leaf size (m) for global map deduplication (`<= 0` disables voxel dedup).
    pub voxel_size_m: f64,
    /// Maximum output points (`0 = unlimited`).
    pub max_output_points: usize,
    /// Minimum distinct submaps observing a voxel to retain it (`<= 1` keeps single-hit voxels).
    pub min_submap_observations: u32,
    /// Minimum total points accumulated in a voxel to retain it (`<= 1` keeps all).
    pub min_voxel_points: u32,
    /// Radius (m) for post-dedup outlier pruning (`<= 0` disables radius outlier filter).
    pub outlier_radius_m: f64,
    /// Minimum neighbors (including self) within `outlier_radius_m` to keep a point.
    pub outlier_min_neighbors: u32,
    pub _pad: u32,
}

impl Default for LtMapOptAssemblyConfig {
    fn default() -> Self {
        Self {
            voxel_size_m: 0.10,
            max_output_points: 0,
            min_submap_observations: 1,
            min_voxel_points: 1,
            outlier_radius_m: 0.0,
            outlier_min_neighbors: 0,
            _pad: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMapOptAssemblyStats {
    pub input_points: usize,
    pub finite_points: usize,
    pub voxel_count: usize,
    pub dynamic_pruned_voxels: usize,
    pub outlier_pruned_points: usize,
    pub output_points: usize,
}

/// Transform a body-local point cloud into the global frame using `pose`.
/// Preserves exact 1-to-1 point order and count (matching `graph.cpp::write_transformed_map_pcd`).
pub fn transform_cloud_into(
    points: &[LtMapOptPoint],
    pose: LtMapOptPose,
    out: &mut [LtMapOptPoint],
) -> Result<usize, &'static str> {
    if out.len() < points.len() {
        return Err("output buffer capacity smaller than input point count");
    }
    let tf = RigidTransform::from_pose(pose);
    for (dst, &src) in out.iter_mut().zip(points.iter()) {
        *dst = tf.apply_point(src);
    }
    Ok(points.len())
}

#[derive(Clone, Copy, Default)]
struct GlobalVoxel {
    x: f64,
    y: f64,
    z: f64,
    intensity: f64,
    point_count: u32,
    submap_obs: u32,
    last_submap: u32,
}

/// Assemble pose-corrected submaps into a deduplicated, dynamically/outlier-pruned
/// global point cloud in deterministic voxel-key order.
pub fn assemble_submap_clouds(
    submaps: &[&[LtMapOptPoint]],
    poses: &[LtMapOptPose],
    config: &LtMapOptAssemblyConfig,
) -> Result<(Vec<LtMapOptPoint>, LtMapOptAssemblyStats), &'static str> {
    if submaps.len() != poses.len() {
        return Err("submap count must match pose count");
    }
    if !config.voxel_size_m.is_finite()
        || config.voxel_size_m < 0.0
        || !config.outlier_radius_m.is_finite()
        || config.outlier_radius_m < 0.0
    {
        return Err("non-finite or negative assembly config parameter");
    }

    let mut stats = LtMapOptAssemblyStats::default();
    let total_in: usize = submaps.iter().map(|c| c.len()).sum();
    stats.input_points = total_in;

    // Fast path when voxel dedup is disabled: direct transformed concatenation.
    let mut assembled = if config.voxel_size_m <= 0.0 {
        let mut pts = Vec::with_capacity(total_in);
        for (cloud, &pose) in submaps.iter().zip(poses.iter()) {
            let tf = RigidTransform::from_pose(pose);
            for &p in *cloud {
                if p.is_finite() {
                    stats.finite_points += 1;
                    pts.push(tf.apply_point(p));
                }
            }
        }
        pts
    } else {
        let mut grid: FastHashMap<VoxelKey, GlobalVoxel> =
            fast_map_with_capacity(total_in / 2 + 16);
        for (submap_idx, (cloud, &pose)) in submaps.iter().zip(poses.iter()).enumerate() {
            let tf = RigidTransform::from_pose(pose);
            let submap_tag = (submap_idx as u32).wrapping_add(1);
            for &p in *cloud {
                if !p.is_finite() {
                    continue;
                }
                stats.finite_points += 1;
                let w = tf.apply(p.x as f64, p.y as f64, p.z as f64);
                let key = voxel_key(w[0], w[1], w[2], config.voxel_size_m);
                let cell = grid.entry(key).or_default();
                cell.x += w[0];
                cell.y += w[1];
                cell.z += w[2];
                cell.intensity += p.intensity as f64;
                cell.point_count = cell.point_count.saturating_add(1);
                if cell.last_submap != submap_tag {
                    cell.last_submap = submap_tag;
                    cell.submap_obs = cell.submap_obs.saturating_add(1);
                }
            }
        }
        stats.voxel_count = grid.len();
        let min_obs = config.min_submap_observations.max(1);
        let min_pts = config.min_voxel_points.max(1);
        let mut kept: Vec<(VoxelKey, GlobalVoxel)> = Vec::with_capacity(grid.len());
        for (k, v) in grid {
            if v.submap_obs < min_obs || v.point_count < min_pts {
                stats.dynamic_pruned_voxels += 1;
            } else {
                kept.push((k, v));
            }
        }
        kept.sort_unstable_by(|a, b| a.0.cmp(&b.0));

        kept.into_iter()
            .map(|(_, v)| {
                let inv = 1.0 / (v.point_count as f64);
                LtMapOptPoint {
                    x: (v.x * inv) as f32,
                    y: (v.y * inv) as f32,
                    z: (v.z * inv) as f32,
                    intensity: (v.intensity * inv) as f32,
                }
            })
            .collect()
    };

    // Optional radius outlier pruning via FlatKdTree.
    if config.outlier_radius_m > 0.0 && config.outlier_min_neighbors > 1 && !assembled.is_empty() {
        let tree = FlatKdTree::build(&assembled);
        let rad_sq = config.outlier_radius_m * config.outlier_radius_m;
        let min_nbrs = config.outlier_min_neighbors as usize;
        let mut neighbors = Vec::with_capacity(32);
        let mut filtered = Vec::with_capacity(assembled.len());
        for &p in &assembled {
            tree.radius_search(p, rad_sq, &mut neighbors);
            if neighbors.len() >= min_nbrs {
                filtered.push(p);
            } else {
                stats.outlier_pruned_points += 1;
            }
        }
        assembled = filtered;
    }

    // Optional deterministic stride cap.
    if config.max_output_points > 0 && assembled.len() > config.max_output_points {
        let limit = config.max_output_points;
        let stride = ((assembled.len() as f64) / (limit as f64)).ceil() as usize;
        let mut capped = Vec::with_capacity(limit);
        let mut idx = 0usize;
        while idx < assembled.len() && capped.len() < limit {
            capped.push(assembled[idx]);
            idx += stride;
        }
        assembled = capped;
    }

    stats.output_points = assembled.len();
    Ok((assembled, stats))
}

/// Merge sequential edges followed by loop edges stable-sorted by `(from_index, to_index)`
/// (exact match to `assembly.cpp::merge_pose_graph_constraints`).
pub fn merge_pose_graph_constraints(
    sequential: &[LtMapOptEdge],
    loops: &[LtMapOptEdge],
) -> Vec<LtMapOptEdge> {
    let mut sorted_loops = loops.to_vec();
    sorted_loops.sort_by(|lhs, rhs| {
        if lhs.from_index != rhs.from_index {
            lhs.from_index.cmp(&rhs.from_index)
        } else {
            lhs.to_index.cmp(&rhs.to_index)
        }
    });
    let mut merged = Vec::with_capacity(sequential.len() + sorted_loops.len());
    merged.extend_from_slice(sequential);
    merged.extend_from_slice(&sorted_loops);
    merged
}

/// Select recent predecessor indices in `[to_index - max_gap ..= to_index - 2]` that are
/// not yet connected to `to_index`, using the fast unbroken-tail short-circuit matching `assembly.cpp`.
pub fn select_sequential_bridges(
    pose_count: usize,
    edges: &[(usize, usize)],
    to_index: usize,
    adjacent_ok: bool,
    max_gap_limit: usize,
) -> Result<Vec<usize>, &'static str> {
    if to_index < 2 || to_index >= pose_count {
        return Ok(Vec::new());
    }
    let max_gap = max_gap_limit.min(to_index);
    if max_gap < 2 {
        return Ok(Vec::new());
    }
    if adjacent_ok && edges.len() >= max_gap {
        let mut unbroken_tail = true;
        for k in 0..max_gap {
            let (from, to) = edges[edges.len() - 1 - k];
            if from != to_index - 1 - k || to != to_index - k {
                unbroken_tail = false;
                break;
            }
        }
        if unbroken_tail {
            return Ok(Vec::new());
        }
    }
    let component = connected_pose_indices(pose_count, edges, to_index)?;
    let mut bridges = Vec::new();
    for gap in 2..=max_gap {
        let from = to_index - gap;
        if component.binary_search(&from).is_err() {
            bridges.push(from);
        }
    }
    Ok(bridges)
}
