use std::cmp::Ordering;
use std::collections::HashMap;

use crate::se3::{
    between_poses, gravity_body_pose, sym_eigen, LtMapOptPoint, LtMapOptPose, RigidTransform,
};

use super::types::LtMapOptLoopOptions;

// ============================================================================
// Deterministic Voxel Downsampling & Gravity Alignment
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct VoxelKey {
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

#[inline]
pub fn voxel_key(x: f64, y: f64, z: f64, resolution: f64) -> VoxelKey {
    let safe_res = resolution.max(1.0e-6);
    VoxelKey {
        x: (x / safe_res).floor() as i32,
        y: (y / safe_res).floor() as i32,
        z: (z / safe_res).floor() as i32,
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct VoxelAccum {
    pub(super) x: f64,
    pub(super) y: f64,
    pub(super) z: f64,
    pub(super) intensity: f64,
    pub(super) count: usize,
}

/// Deterministic voxel centroid downsampling matching `loop_constraints.cpp::voxel_downsample`.
pub fn voxel_downsample(
    input: &[LtMapOptPoint],
    resolution: f64,
    max_points: usize,
) -> Vec<LtMapOptPoint> {
    let mut voxels: HashMap<VoxelKey, VoxelAccum> = HashMap::with_capacity(input.len());
    for &p in input {
        if !p.is_finite() {
            continue;
        }
        let key = voxel_key(p.x as f64, p.y as f64, p.z as f64, resolution);
        let acc = voxels.entry(key).or_default();
        acc.x += p.x as f64;
        acc.y += p.y as f64;
        acc.z += p.z as f64;
        acc.intensity += p.intensity as f64;
        acc.count += 1;
    }

    let mut ordered: Vec<(VoxelKey, VoxelAccum)> = voxels.into_iter().collect();
    ordered.sort_unstable_by(|a, b| a.0.cmp(&b.0));

    let limit = max_points.max(1);
    let stride = if ordered.len() <= limit {
        1
    } else {
        ((ordered.len() as f64) / (limit as f64)).ceil() as usize
    };
    let mut output = Vec::with_capacity(limit.min(ordered.len()));
    let mut idx = 0usize;
    while idx < ordered.len() && output.len() < limit {
        let acc = ordered[idx].1;
        if acc.count > 0 {
            let scale = 1.0 / (acc.count as f64);
            output.push(LtMapOptPoint {
                x: (acc.x * scale) as f32,
                y: (acc.y * scale) as f32,
                z: (acc.z * scale) as f32,
                intensity: (acc.intensity * scale) as f32,
            });
        }
        idx += stride;
    }
    output
}

pub fn gravity_aligned_cloud(
    body_cloud: &[LtMapOptPoint],
    map_body: LtMapOptPose,
) -> Vec<LtMapOptPoint> {
    let tf = RigidTransform::from_pose(gravity_body_pose(map_body));
    body_cloud.iter().map(|&p| tf.apply_point(p)).collect()
}

pub fn build_submap_cached(
    body_clouds: &[&[LtMapOptPoint]],
    poses: &[LtMapOptPose],
    anchor: usize,
    options: &LtMapOptLoopOptions,
) -> Vec<LtMapOptPoint> {
    if poses.is_empty() || anchor >= poses.len() {
        return Vec::new();
    }
    let begin = anchor.saturating_sub(options.submap_half_window);
    let end = (anchor + options.submap_half_window).min(poses.len() - 1);
    let mut accumulated = Vec::new();
    for index in begin..=end {
        let tf = RigidTransform::from_pose(between_poses(poses[anchor], poses[index]));
        let cloud = body_clouds[index];
        accumulated.reserve(cloud.len());
        for &p in cloud {
            if p.is_finite() {
                accumulated.push(tf.apply_point(p));
            }
        }
    }
    voxel_downsample(&accumulated, options.voxel_size_m, options.max_points_per_submap)
}

// ============================================================================
// Exact Flat KD-Tree (Deterministic Tie-Breaking Matching PointKdTree)
// ============================================================================

#[derive(Clone, Copy)]
pub(super) struct KdPoint {
    pub(super) x: f32,
    pub(super) y: f32,
    pub(super) z: f32,
    pub(super) original_index: u32,
}

#[derive(Clone, Copy, Default)]
pub(super) struct KdNode {
    pub(super) split_value: f32,
    pub(super) left_or_start: u32,
    pub(super) right_or_end: u32,
    pub(super) axis: u8, // 0:x, 1:y, 2:z, 3:leaf
}

pub struct FlatKdTree {
    pub(super) points: Vec<KdPoint>,
    pub(super) nodes: Vec<KdNode>,
}

impl FlatKdTree {
    pub fn build(cloud: &[LtMapOptPoint]) -> Self {
        let mut points = Vec::with_capacity(cloud.len());
        for (i, &p) in cloud.iter().enumerate() {
            if p.is_finite() {
                points.push(KdPoint {
                    x: p.x,
                    y: p.y,
                    z: p.z,
                    original_index: i as u32,
                });
            }
        }
        let mut tree = Self {
            points,
            nodes: Vec::new(),
        };
        if !tree.points.is_empty() {
            let cap = (tree.points.len() / 8 + 1).max(1);
            tree.nodes.reserve(cap);
            let n = tree.points.len() as u32;
            tree.build_node(0, n);
        }
        tree
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.points.len()
    }

    pub(super) fn build_node(&mut self, begin: u32, end: u32) -> u32 {
        let node_index = self.nodes.len() as u32;
        self.nodes.push(KdNode::default());
        const LEAF_SIZE: u32 = 16;
        if end - begin <= LEAF_SIZE {
            self.nodes[node_index as usize] = KdNode {
                split_value: 0.0,
                left_or_start: begin,
                right_or_end: end,
                axis: 3,
            };
            return node_index;
        }
        let b = begin as usize;
        let e = end as usize;
        let mut min_x = self.points[b].x;
        let mut max_x = min_x;
        let mut min_y = self.points[b].y;
        let mut max_y = min_y;
        let mut min_z = self.points[b].z;
        let mut max_z = min_z;
        for p in &self.points[(b + 1)..e] {
            if p.x < min_x {
                min_x = p.x;
            } else if p.x > max_x {
                max_x = p.x;
            }
            if p.y < min_y {
                min_y = p.y;
            } else if p.y > max_y {
                max_y = p.y;
            }
            if p.z < min_z {
                min_z = p.z;
            } else if p.z > max_z {
                max_z = p.z;
            }
        }
        let span_x = (max_x as f64) - (min_x as f64);
        let span_y = (max_y as f64) - (min_y as f64);
        let span_z = (max_z as f64) - (min_z as f64);
        let axis: u8 = if span_x >= span_y && span_x >= span_z {
            0
        } else if span_y >= span_z {
            1
        } else {
            2
        };
        let mid_rel = (e - b) / 2;
        let axis_val = |p: &KdPoint| match axis {
            0 => p.x,
            1 => p.y,
            _ => p.z,
        };
        self.points[b..e].select_nth_unstable_by(mid_rel, |lhs, rhs| {
            let a = axis_val(lhs);
            let b_val = axis_val(rhs);
            match a.total_cmp(&b_val) {
                Ordering::Equal => lhs.original_index.cmp(&rhs.original_index),
                other => other,
            }
        });
        let mid = begin + (mid_rel as u32);
        let split_value = axis_val(&self.points[mid as usize]);
        let left = self.build_node(begin, mid);
        let right = self.build_node(mid, end);
        self.nodes[node_index as usize] = KdNode {
            split_value,
            left_or_start: left,
            right_or_end: right,
            axis,
        };
        node_index
    }

    /// Exact nearest neighbor for an `[f64; 3]` query with either strict (`<`) or
    /// inclusive (`<=`) squared-distance gate, using a stack-allocated traversal buffer.
    pub fn nearest_xyz(
        &self,
        q: [f64; 3],
        max_distance_sq: f64,
        inclusive: bool,
    ) -> Option<(usize, f64)> {
        if self.nodes.is_empty()
            || !q[0].is_finite()
            || !q[1].is_finite()
            || !q[2].is_finite()
            || (inclusive && !(max_distance_sq >= 0.0))
            || (!inclusive && !(max_distance_sq > 0.0))
        {
            return None;
        }
        let mut best_d2 = max_distance_sq;
        let mut best_idx = 0usize;
        let mut found = false;

        let mut stack_buf = [(0u32, 0.0_f64); 64];
        let mut stack_len = 0usize;
        let mut overflow: Vec<(u32, f64)> = Vec::new();
        let mut curr = 0u32;
        loop {
            let node = self.nodes[curr as usize];
            if node.axis == 3 {
                let start = node.left_or_start as usize;
                let end = node.right_or_end as usize;
                for p in &self.points[start..end] {
                    let dx = (p.x as f64) - q[0];
                    let dy = (p.y as f64) - q[1];
                    let dz = (p.z as f64) - q[2];
                    let d2 = dx * dx + dy * dy + dz * dz;
                    let orig = p.original_index as usize;
                    let better = if found {
                        d2 < best_d2 || (d2 == best_d2 && orig < best_idx)
                    } else if inclusive {
                        d2 <= best_d2
                    } else {
                        d2 < best_d2
                    };
                    if better {
                        best_d2 = d2;
                        best_idx = orig;
                        found = true;
                    }
                }
                let mut has_next = false;
                loop {
                    let popped = if let Some(item) = overflow.pop() {
                        Some(item)
                    } else if stack_len > 0 {
                        stack_len -= 1;
                        Some(stack_buf[stack_len])
                    } else {
                        None
                    };
                    let Some((node_id, min_d2)) = popped else {
                        break;
                    };
                    let visit = if found || inclusive {
                        min_d2 <= best_d2
                    } else {
                        min_d2 < best_d2
                    };
                    if visit {
                        curr = node_id;
                        has_next = true;
                        break;
                    }
                }
                if !has_next {
                    break;
                }
            } else {
                let diff = q[node.axis as usize] - (node.split_value as f64);
                let plane_d2 = diff * diff;
                let (near_child, far_child) = if diff < 0.0 {
                    (node.left_or_start, node.right_or_end)
                } else {
                    (node.right_or_end, node.left_or_start)
                };
                let push_far = if found || inclusive {
                    plane_d2 <= best_d2
                } else {
                    plane_d2 < best_d2
                };
                if push_far {
                    if stack_len < stack_buf.len() {
                        stack_buf[stack_len] = (far_child, plane_d2);
                        stack_len += 1;
                    } else {
                        overflow.push((far_child, plane_d2));
                    }
                }
                curr = near_child;
            }
        }
        if found {
            Some((best_idx, best_d2))
        } else {
            None
        }
    }

    /// Exact nearest neighbor with strict `distance_sq < max_distance_sq`,
    /// breaking ties in favor of the smallest `original_index`.
    pub fn nearest_within_strict(
        &self,
        query: LtMapOptPoint,
        max_distance_sq: f64,
    ) -> Option<(usize, f64)> {
        self.nearest_xyz([query.x as f64, query.y as f64, query.z as f64], max_distance_sq, false)
    }

    /// All original point indices with `distance_sq <= radius_squared`.
    pub fn radius_search(
        &self,
        query: LtMapOptPoint,
        radius_squared: f64,
        out: &mut Vec<usize>,
    ) {
        out.clear();
        if self.nodes.is_empty() || !query.is_finite() || !(radius_squared >= 0.0) {
            return;
        }
        let q = [query.x as f64, query.y as f64, query.z as f64];
        let mut stack_buf = [0u32; 64];
        let mut stack_len = 0usize;
        let mut overflow: Vec<u32> = Vec::new();
        let mut curr = 0u32;
        loop {
            let node = self.nodes[curr as usize];
            if node.axis == 3 {
                let start = node.left_or_start as usize;
                let end = node.right_or_end as usize;
                for p in &self.points[start..end] {
                    let dx = (p.x as f64) - q[0];
                    let dy = (p.y as f64) - q[1];
                    let dz = (p.z as f64) - q[2];
                    if dx * dx + dy * dy + dz * dz <= radius_squared {
                        out.push(p.original_index as usize);
                    }
                }
                let next = if let Some(v) = overflow.pop() {
                    Some(v)
                } else if stack_len > 0 {
                    stack_len -= 1;
                    Some(stack_buf[stack_len])
                } else {
                    None
                };
                match next {
                    Some(n) => curr = n,
                    None => break,
                }
            } else {
                let diff = q[node.axis as usize] - (node.split_value as f64);
                let (near_child, far_child) = if diff < 0.0 {
                    (node.left_or_start, node.right_or_end)
                } else {
                    (node.right_or_end, node.left_or_start)
                };
                if diff * diff <= radius_squared {
                    if stack_len < stack_buf.len() {
                        stack_buf[stack_len] = far_child;
                        stack_len += 1;
                    } else {
                        overflow.push(far_child);
                    }
                }
                curr = near_child;
            }
        }
    }
}

// ============================================================================
// Prepared Cloud (KD-Tree + Parallel Voxel-Grid PCA Surface Normals)
// ============================================================================

#[derive(Clone, Copy, Default)]
pub struct NormalEstimate {
    pub unit: [f64; 3],
    pub valid: bool,
}

#[derive(Clone, Copy, Default)]
pub(super) struct VoxelCellSlot {
    pub(super) key: (i32, i32, i32),
    pub(super) start: u32,
    pub(super) end: u32,
}

pub(super) struct VoxelRadiusGrid {
    pub(super) inv_cell: f64,
    pub(super) indices: Vec<u32>,
    pub(super) slots: Vec<VoxelCellSlot>,
    pub(super) mask: usize,
}

#[inline]
pub(super) fn hash_cell_key(key: (i32, i32, i32)) -> usize {
    let mut h = (key.0 as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
        ^ (key.1 as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9)
        ^ (key.2 as u64).wrapping_mul(0x94D0_49BB_1331_11EB);
    h ^= h >> 30;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h ^= h >> 27;
    h as usize
}

impl VoxelRadiusGrid {
    pub(super) fn build(points: &[LtMapOptPoint], radius_m: f64) -> Option<Self> {
        if points.is_empty() || !radius_m.is_finite() || radius_m <= 0.0 {
            return None;
        }
        // Slightly widen cell width so exact-radius boundary points never miss a neighbor cell due to ULP rounding.
        let inv_cell = 1.0 / (radius_m * (1.0 + 1.0e-6));
        const MAX_COORD: f64 = 1.0e8;
        let mut entries: Vec<((i32, i32, i32), u32)> = Vec::with_capacity(points.len());
        for (i, &p) in points.iter().enumerate() {
            if !p.is_finite() {
                continue;
            }
            let cx = (p.x as f64) * inv_cell;
            let cy = (p.y as f64) * inv_cell;
            let cz = (p.z as f64) * inv_cell;
            if cx.abs() > MAX_COORD || cy.abs() > MAX_COORD || cz.abs() > MAX_COORD {
                return None;
            }
            entries.push(((cx.floor() as i32, cy.floor() as i32, cz.floor() as i32), i as u32));
        }
        if entries.is_empty() {
            return None;
        }
        entries.sort_unstable_by_key(|e| e.0);

        let mut unique_cells = 1usize;
        for w in entries.windows(2) {
            if w[0].0 != w[1].0 {
                unique_cells += 1;
            }
        }
        let cap = (unique_cells * 2).next_power_of_two().max(16);
        let mask = cap - 1;
        let mut slots = vec![VoxelCellSlot::default(); cap];
        let mut indices = Vec::with_capacity(entries.len());

        let mut run_start = 0usize;
        while run_start < entries.len() {
            let key = entries[run_start].0;
            let mut run_end = run_start + 1;
            while run_end < entries.len() && entries[run_end].0 == key {
                run_end += 1;
            }
            for e in &entries[run_start..run_end] {
                indices.push(e.1);
            }
            let mut pos = hash_cell_key(key) & mask;
            while slots[pos].end != 0 {
                pos = (pos + 1) & mask;
            }
            slots[pos] = VoxelCellSlot {
                key,
                start: run_start as u32,
                end: run_end as u32,
            };
            run_start = run_end;
        }

        Some(Self {
            inv_cell,
            indices,
            slots,
            mask,
        })
    }

    #[inline]
    pub(super) fn cell_slice(&self, key: (i32, i32, i32)) -> &[u32] {
        let mut pos = hash_cell_key(key) & self.mask;
        loop {
            let slot = self.slots[pos];
            if slot.end == 0 {
                return &[];
            }
            if slot.key == key {
                return &self.indices[slot.start as usize..slot.end as usize];
            }
            pos = (pos + 1) & self.mask;
        }
    }

    pub(super) fn radius_search(
        &self,
        points: &[LtMapOptPoint],
        center: LtMapOptPoint,
        radius_sq: f64,
        out: &mut Vec<usize>,
    ) {
        out.clear();
        if !center.is_finite() {
            return;
        }
        let cx = ((center.x as f64) * self.inv_cell).floor() as i32;
        let cy = ((center.y as f64) * self.inv_cell).floor() as i32;
        let cz = ((center.z as f64) * self.inv_cell).floor() as i32;
        let qx = center.x as f64;
        let qy = center.y as f64;
        let qz = center.z as f64;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    for &idx in self.cell_slice((cx + dx, cy + dy, cz + dz)) {
                        let p = points[idx as usize];
                        let ddx = (p.x as f64) - qx;
                        let ddy = (p.y as f64) - qy;
                        let ddz = (p.z as f64) - qz;
                        if ddx * ddx + ddy * ddy + ddz * ddz <= radius_sq {
                            out.push(idx as usize);
                        }
                    }
                }
            }
        }
    }
}

pub(super) fn estimate_normal_from_neighbors(
    points: &[LtMapOptPoint],
    neighbors: &[usize],
    options: &LtMapOptLoopOptions,
) -> NormalEstimate {
    if neighbors.len() < options.normal_min_neighbors {
        return NormalEstimate::default();
    }
    let inv_n = 1.0 / (neighbors.len() as f64);
    let mut centroid = [0.0_f64; 3];
    for &ni in neighbors {
        let p = points[ni];
        centroid[0] += p.x as f64;
        centroid[1] += p.y as f64;
        centroid[2] += p.z as f64;
    }
    centroid[0] *= inv_n;
    centroid[1] *= inv_n;
    centroid[2] *= inv_n;

    let mut cov = [[0.0_f64; 3]; 3];
    for &ni in neighbors {
        let p = points[ni];
        let dx = (p.x as f64) - centroid[0];
        let dy = (p.y as f64) - centroid[1];
        let dz = (p.z as f64) - centroid[2];
        cov[0][0] += dx * dx;
        cov[0][1] += dx * dy;
        cov[0][2] += dx * dz;
        cov[1][1] += dy * dy;
        cov[1][2] += dy * dz;
        cov[2][2] += dz * dz;
    }
    cov[0][0] *= inv_n;
    cov[0][1] *= inv_n;
    cov[0][2] *= inv_n;
    cov[1][1] *= inv_n;
    cov[1][2] *= inv_n;
    cov[2][2] *= inv_n;
    cov[1][0] = cov[0][1];
    cov[2][0] = cov[0][2];
    cov[2][1] = cov[1][2];

    let Some((evals, evecs)) = sym_eigen(&cov) else {
        return NormalEstimate::default();
    };
    let middle = evals[1];
    let largest = evals[2];
    if middle < options.normal_min_middle_variance_m2
        || largest <= 1.0e-12
        || evals[0] / middle > options.normal_max_small_to_middle_ratio
        || middle / largest < options.normal_min_middle_to_large_ratio
    {
        return NormalEstimate::default();
    }
    NormalEstimate {
        unit: [evecs[0][0], evecs[1][0], evecs[2][0]],
        valid: true,
    }
}

pub(super) fn compute_normals_parallel(
    points: &[LtMapOptPoint],
    grid: &VoxelRadiusGrid,
    options: &LtMapOptLoopOptions,
) -> Vec<NormalEstimate> {
    let mut normals = vec![NormalEstimate::default(); points.len()];
    let radius_sq = options.normal_radius_m * options.normal_radius_m;
    let threads = if points.len() >= 2048 {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, 6)
    } else {
        1
    };
    if threads <= 1 {
        let mut neighbors = Vec::with_capacity(64);
        for (i, &center) in points.iter().enumerate() {
            grid.radius_search(points, center, radius_sq, &mut neighbors);
            normals[i] = estimate_normal_from_neighbors(points, &neighbors, options);
        }
        return normals;
    }

    let chunk_size = points.len().div_ceil(threads);
    std::thread::scope(|s| {
        for (chunk_idx, out_chunk) in normals.chunks_mut(chunk_size).enumerate() {
            let start = chunk_idx * chunk_size;
            s.spawn(move || {
                let mut neighbors = Vec::with_capacity(64);
                for (offset, dst) in out_chunk.iter_mut().enumerate() {
                    let center = points[start + offset];
                    grid.radius_search(points, center, radius_sq, &mut neighbors);
                    *dst = estimate_normal_from_neighbors(points, &neighbors, options);
                }
            });
        }
    });
    normals
}

pub struct PreparedCloud {
    pub points: Vec<LtMapOptPoint>,
    pub match_index: FlatKdTree,
    pub normals: Vec<NormalEstimate>,
}

impl PreparedCloud {
    pub fn build(points: Vec<LtMapOptPoint>, options: &LtMapOptLoopOptions) -> Self {
        if let Some(grid) = VoxelRadiusGrid::build(&points, options.normal_radius_m) {
            let (match_index, normals) = if points.len() >= 2048 {
                std::thread::scope(|s| {
                    let kd_handle = s.spawn(|| FlatKdTree::build(&points));
                    let normals = compute_normals_parallel(&points, &grid, options);
                    let match_index = kd_handle.join().expect("kd-tree builder panicked");
                    (match_index, normals)
                })
            } else {
                let match_index = FlatKdTree::build(&points);
                let normals = compute_normals_parallel(&points, &grid, options);
                (match_index, normals)
            };
            return Self {
                points,
                match_index,
                normals,
            };
        }

        let match_index = FlatKdTree::build(&points);
        let mut normals = vec![NormalEstimate::default(); points.len()];
        let radius_sq = options.normal_radius_m * options.normal_radius_m;
        let mut neighbors = Vec::with_capacity(64);
        for (i, &center) in points.iter().enumerate() {
            match_index.radius_search(center, radius_sq, &mut neighbors);
            normals[i] = estimate_normal_from_neighbors(&points, &neighbors, options);
        }
        Self {
            points,
            match_index,
            normals,
        }
    }

    pub fn from_body_patch(
        body_cloud: &[LtMapOptPoint],
        map_body_pose: LtMapOptPose,
        options: &LtMapOptLoopOptions,
    ) -> Self {
        let gravity_points = gravity_aligned_cloud(body_cloud, map_body_pose);
        Self::build(gravity_points, options)
    }
}
