use std::cmp::Ordering;

use crate::voxelizer::voxel_hash;

// ============================================================================
// 3. 3D Spatial-Voxel Nearest-Neighbor Index
// ============================================================================

#[derive(Clone, Copy)]
pub(super) struct IndexedPoint {
    pub(super) x: f32,
    pub(super) y: f32,
    pub(super) z: f32,
    pub(super) index: u32,
}

/// Cache-contiguous CSR spatial-hash voxel grid for fast bounded-radius 1-NN and k-NN queries.
pub struct VoxelNearestIndex {
    pub(super) inv_voxel: f64,
    pub(super) voxel_size: f64,
    pub(super) table_keys: Vec<[i64; 3]>,
    pub(super) table_bucket: Vec<u32>,
    pub(super) mask: usize,
    pub(super) bucket_offsets: Vec<u32>,
    pub(super) points: Vec<IndexedPoint>,
}

impl VoxelNearestIndex {
    pub fn build(points_xyz: &[f32], point_count: usize, voxel_size: f64) -> Option<Self> {
        if !(voxel_size > 0.0) || !voxel_size.is_finite() || points_xyz.len() < point_count * 3 {
            return None;
        }
        let inv_voxel = 1.0 / voxel_size;
        let mut valid_pts = Vec::with_capacity(point_count);
        for i in 0..point_count {
            let x = points_xyz[i * 3];
            let y = points_xyz[i * 3 + 1];
            let z = points_xyz[i * 3 + 2];
            if x.is_finite() && y.is_finite() && z.is_finite() {
                valid_pts.push(IndexedPoint {
                    x,
                    y,
                    z,
                    index: i as u32,
                });
            }
        }

        let cap = (valid_pts.len() * 2).max(64).next_power_of_two();
        let mask = cap - 1;
        let mut table_keys = vec![[0i64; 3]; cap];
        let mut table_bucket = vec![u32::MAX; cap];
        let mut bucket_counts: Vec<u32> = Vec::new();
        let mut pt_bucket = Vec::with_capacity(valid_pts.len());

        for p in &valid_pts {
            let key = [
                ((p.x as f64) * inv_voxel).floor() as i64,
                ((p.y as f64) * inv_voxel).floor() as i64,
                ((p.z as f64) * inv_voxel).floor() as i64,
            ];
            let mut slot = (voxel_hash(key[0], key[1], key[2]) as usize) & mask;
            let b_idx = loop {
                let existing = table_bucket[slot];
                if existing == u32::MAX {
                    let nb = bucket_counts.len() as u32;
                    table_keys[slot] = key;
                    table_bucket[slot] = nb;
                    bucket_counts.push(0);
                    break nb;
                }
                if table_keys[slot] == key {
                    break existing;
                }
                slot = (slot + 1) & mask;
            };
            bucket_counts[b_idx as usize] += 1;
            pt_bucket.push(b_idx);
        }

        let mut bucket_offsets = Vec::with_capacity(bucket_counts.len() + 1);
        let mut running = 0u32;
        for &c in &bucket_counts {
            bucket_offsets.push(running);
            running += c;
        }
        bucket_offsets.push(running);

        let mut cursor = bucket_offsets.clone();
        let mut csr_points = vec![
            IndexedPoint {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                index: 0,
            };
            valid_pts.len()
        ];
        for (p, &b_idx) in valid_pts.iter().zip(&pt_bucket) {
            let pos = cursor[b_idx as usize] as usize;
            csr_points[pos] = *p;
            cursor[b_idx as usize] += 1;
        }

        Some(Self {
            inv_voxel,
            voxel_size,
            table_keys,
            table_bucket,
            mask,
            bucket_offsets,
            points: csr_points,
        })
    }

    #[inline]
    pub(super) fn lookup_bucket(&self, key: [i64; 3]) -> Option<(usize, usize)> {
        let mut slot = (voxel_hash(key[0], key[1], key[2]) as usize) & self.mask;
        loop {
            let b = self.table_bucket[slot];
            if b == u32::MAX {
                return None;
            }
            if self.table_keys[slot] == key {
                let bi = b as usize;
                return Some((
                    self.bucket_offsets[bi] as usize,
                    self.bucket_offsets[bi + 1] as usize,
                ));
            }
            slot = (slot + 1) & self.mask;
        }
    }

    pub fn nearest_within(&self, qx_f: f32, qy_f: f32, qz_f: f32, max_d2: f64) -> Option<(usize, f64)> {
        if self.points.is_empty()
            || !(max_d2 >= 0.0)
            || !qx_f.is_finite()
            || !qy_f.is_finite()
            || !qz_f.is_finite()
        {
            return None;
        }
        let qx = qx_f as f64;
        let qy = qy_f as f64;
        let qz = qz_f as f64;
        let radius = max_d2.sqrt();
        let reach = (radius * self.inv_voxel).ceil() as i64;
        let cx = (qx * self.inv_voxel).floor() as i64;
        let cy = (qy * self.inv_voxel).floor() as i64;
        let cz = (qz * self.inv_voxel).floor() as i64;

        let mut best_d2 = max_d2;
        let mut best_idx = 0usize;
        let mut found = false;

        for dz in -reach..=reach {
            let vz = cz + dz;
            let min_z = (vz as f64) * self.voxel_size;
            let max_z = min_z + self.voxel_size;
            let box_dz = if qz < min_z {
                min_z - qz
            } else if qz > max_z {
                qz - max_z
            } else {
                0.0
            };
            if box_dz * box_dz > best_d2 {
                continue;
            }
            for dy in -reach..=reach {
                let vy = cy + dy;
                let min_y = (vy as f64) * self.voxel_size;
                let max_y = min_y + self.voxel_size;
                let box_dy = if qy < min_y {
                    min_y - qy
                } else if qy > max_y {
                    qy - max_y
                } else {
                    0.0
                };
                if box_dz * box_dz + box_dy * box_dy > best_d2 {
                    continue;
                }
                for dx in -reach..=reach {
                    let vx = cx + dx;
                    let min_x = (vx as f64) * self.voxel_size;
                    let max_x = min_x + self.voxel_size;
                    let box_dx = if qx < min_x {
                        min_x - qx
                    } else if qx > max_x {
                        qx - max_x
                    } else {
                        0.0
                    };
                    if box_dz * box_dz + box_dy * box_dy + box_dx * box_dx > best_d2 {
                        continue;
                    }
                    if let Some((start, end)) = self.lookup_bucket([vx, vy, vz]) {
                        for p in &self.points[start..end] {
                            let ddx = (p.x as f64) - qx;
                            let ddy = (p.y as f64) - qy;
                            let ddz = (p.z as f64) - qz;
                            let d2 = ddx * ddx + ddy * ddy + ddz * ddz;
                            let p_idx = p.index as usize;
                            if d2 < best_d2 || (d2 == best_d2 && (!found || p_idx < best_idx)) {
                                best_d2 = d2;
                                best_idx = p_idx;
                                found = true;
                            }
                        }
                    }
                }
            }
        }
        if found {
            Some((best_idx, best_d2))
        } else {
            None
        }
    }

    pub fn knn(
        &self,
        qx_f: f32,
        qy_f: f32,
        qz_f: f32,
        k: usize,
        max_d2: f64,
        indices_out: &mut [usize],
        dists_out: &mut [f64],
    ) -> usize {
        let cap = k.min(indices_out.len()).min(dists_out.len());
        if cap == 0
            || self.points.is_empty()
            || !(max_d2 >= 0.0)
            || !qx_f.is_finite()
            || !qy_f.is_finite()
            || !qz_f.is_finite()
        {
            return 0;
        }
        let qx = qx_f as f64;
        let qy = qy_f as f64;
        let qz = qz_f as f64;
        let reach = (max_d2.sqrt() * self.inv_voxel).ceil() as i64;
        let cx = (qx * self.inv_voxel).floor() as i64;
        let cy = (qy * self.inv_voxel).floor() as i64;
        let cz = (qz * self.inv_voxel).floor() as i64;

        let mut count = 0usize;
        let mut worst_d2 = max_d2;

        for dz in -reach..=reach {
            let vz = cz + dz;
            let min_z = (vz as f64) * self.voxel_size;
            let box_dz = if qz < min_z {
                min_z - qz
            } else if qz > min_z + self.voxel_size {
                qz - (min_z + self.voxel_size)
            } else {
                0.0
            };
            if box_dz * box_dz > worst_d2 {
                continue;
            }
            for dy in -reach..=reach {
                let vy = cy + dy;
                let min_y = (vy as f64) * self.voxel_size;
                let box_dy = if qy < min_y {
                    min_y - qy
                } else if qy > min_y + self.voxel_size {
                    qy - (min_y + self.voxel_size)
                } else {
                    0.0
                };
                if box_dz * box_dz + box_dy * box_dy > worst_d2 {
                    continue;
                }
                for dx in -reach..=reach {
                    let vx = cx + dx;
                    let min_x = (vx as f64) * self.voxel_size;
                    let box_dx = if qx < min_x {
                        min_x - qx
                    } else if qx > min_x + self.voxel_size {
                        qx - (min_x + self.voxel_size)
                    } else {
                        0.0
                    };
                    if box_dz * box_dz + box_dy * box_dy + box_dx * box_dx > worst_d2 {
                        continue;
                    }
                    if let Some((start, end)) = self.lookup_bucket([vx, vy, vz]) {
                        for p in &self.points[start..end] {
                            let ddx = (p.x as f64) - qx;
                            let ddy = (p.y as f64) - qy;
                            let ddz = (p.z as f64) - qz;
                            let d2 = ddx * ddx + ddy * ddy + ddz * ddz;
                            let p_idx = p.index as usize;
                            if d2 > worst_d2 {
                                continue;
                            }
                            if count == cap
                                && (d2 > dists_out[count - 1]
                                    || (d2 == dists_out[count - 1] && p_idx >= indices_out[count - 1]))
                            {
                                continue;
                            }
                            let insert_pos = {
                                let mut pos = count.min(cap - 1);
                                if count < cap {
                                    count += 1;
                                    pos = count - 1;
                                }
                                while pos > 0
                                    && (d2 < dists_out[pos - 1]
                                        || (d2 == dists_out[pos - 1] && p_idx < indices_out[pos - 1]))
                                {
                                    dists_out[pos] = dists_out[pos - 1];
                                    indices_out[pos] = indices_out[pos - 1];
                                    pos -= 1;
                                }
                                pos
                            };
                            dists_out[insert_pos] = d2;
                            indices_out[insert_pos] = p_idx;
                            if count == cap {
                                worst_d2 = dists_out[cap - 1];
                            }
                        }
                    }
                }
            }
        }
        count
    }
}

// ============================================================================
// 4. Flat Immutable 3D KD-Tree & Relocalization Planar ICP
// ============================================================================

#[derive(Clone, Copy)]
pub(super) struct KdNode {
    pub(super) split_value: f32,
    pub(super) left_or_start: u32,
    pub(super) right_or_end: u32,
    pub(super) axis: u8, // 0:x, 1:y, 2:z, 3:leaf
}

/// Lock-free immutable 3D KD-tree matching `ICPLocalizer::RefineKdTree` exactly
/// (inclusive `max_distance_sq` and smallest-index tie breaking).
pub struct FlatKdTree {
    pub(super) points: Vec<IndexedPoint>,
    pub(super) nodes: Vec<KdNode>,
}

impl FlatKdTree {
    const LEAF_SIZE: usize = 16;

    pub fn build(points_xyz: &[f32], point_count: usize) -> Self {
        let cap = point_count.min(points_xyz.len() / 3);
        let mut points = Vec::with_capacity(cap);
        for i in 0..cap {
            let x = points_xyz[i * 3];
            let y = points_xyz[i * 3 + 1];
            let z = points_xyz[i * 3 + 2];
            if x.is_finite() && y.is_finite() && z.is_finite() {
                points.push(IndexedPoint {
                    x,
                    y,
                    z,
                    index: i as u32,
                });
            }
        }
        if points.is_empty() {
            return Self {
                points,
                nodes: Vec::new(),
            };
        }
        let mut nodes = Vec::with_capacity((points.len() / 8) + 2);
        let len = points.len();
        Self::build_node(&mut points, &mut nodes, 0, len);
        Self { points, nodes }
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    pub(super) fn build_node(
        points: &mut [IndexedPoint],
        nodes: &mut Vec<KdNode>,
        begin: usize,
        end: usize,
    ) -> u32 {
        let node_idx = nodes.len() as u32;
        nodes.push(KdNode {
            split_value: 0.0,
            left_or_start: begin as u32,
            right_or_end: end as u32,
            axis: 3,
        });
        if end - begin <= Self::LEAF_SIZE {
            return node_idx;
        }
        let first = points[begin];
        let (mut min_x, mut max_x) = (first.x, first.x);
        let (mut min_y, mut max_y) = (first.y, first.y);
        let (mut min_z, mut max_z) = (first.z, first.z);
        for p in &points[(begin + 1)..end] {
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
        let mid_offset = (end - begin) / 2;
        let mid = begin + mid_offset;
        let axis_val = |p: &IndexedPoint| -> f32 {
            match axis {
                0 => p.x,
                1 => p.y,
                _ => p.z,
            }
        };
        points[begin..end].select_nth_unstable_by(mid_offset, |a, b| {
            let va = axis_val(a);
            let vb = axis_val(b);
            if va < vb {
                Ordering::Less
            } else if va > vb {
                Ordering::Greater
            } else {
                a.index.cmp(&b.index)
            }
        });
        let split_value = axis_val(&points[mid]);
        let left = Self::build_node(points, nodes, begin, mid);
        let right = Self::build_node(points, nodes, mid, end);
        nodes[node_idx as usize] = KdNode {
            split_value,
            left_or_start: left,
            right_or_end: right,
            axis,
        };
        node_idx
    }

    pub fn nearest_within(
        &self,
        qx_f: f32,
        qy_f: f32,
        qz_f: f32,
        max_distance_sq: f64,
    ) -> Option<(usize, f64)> {
        if self.nodes.is_empty()
            || !(max_distance_sq >= 0.0)
            || !qx_f.is_finite()
            || !qy_f.is_finite()
            || !qz_f.is_finite()
        {
            return None;
        }
        let qx = qx_f as f64;
        let qy = qy_f as f64;
        let qz = qz_f as f64;
        let q = [qx, qy, qz];

        let mut best_d2 = max_distance_sq;
        let mut best_idx = 0usize;
        let mut found = false;

        #[derive(Clone, Copy)]
        struct Frame {
            node: u32,
            min_d2: f64,
        }
        let mut stack = [Frame {
            node: 0,
            min_d2: 0.0,
        }; 64];
        let mut sp = 0usize;
        let mut curr = 0usize;

        loop {
            let node = self.nodes[curr];
            if node.axis == 3 {
                for p in &self.points[(node.left_or_start as usize)..(node.right_or_end as usize)] {
                    let dx = (p.x as f64) - qx;
                    let dy = (p.y as f64) - qy;
                    let dz = (p.z as f64) - qz;
                    let d2 = dx * dx + dy * dy + dz * dz;
                    let p_idx = p.index as usize;
                    if d2 < best_d2 || (d2 == best_d2 && (!found || p_idx < best_idx)) {
                        best_d2 = d2;
                        best_idx = p_idx;
                        found = true;
                    }
                }
                let mut has_next = false;
                while sp > 0 {
                    sp -= 1;
                    let f = stack[sp];
                    if f.min_d2 <= best_d2 {
                        curr = f.node as usize;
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
                if plane_d2 <= best_d2 {
                    stack[sp] = Frame {
                        node: far_child,
                        min_d2: plane_d2,
                    };
                    sp += 1;
                }
                curr = near_child as usize;
            }
        }
        if found {
            Some((best_idx, best_d2))
        } else {
            None
        }
    }
}
