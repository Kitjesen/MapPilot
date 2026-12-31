//! Deterministic 3D OBB footprint collision, sweep bounds, and sub-voxel
//! hit-bounds spatial index (`NavTerrain`) for local navigation.

use std::cmp::Ordering;
use std::f64::consts::PI;

const CONTACT_TOLERANCE_M: f64 = 1e-12;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtNavVec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtNavAabb {
    pub center: LtNavVec3,
    pub half_size: LtNavVec3,
}

/// Yaw-rotated, Z-aligned rectangular footprint in the robot body frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ObbBox {
    pub center: [f64; 3],
    pub half_size: [f64; 3],
}

impl ObbBox {
    /// Build a symmetric turn-check OBB from XY half-extents and vertical clearances.
    #[inline]
    pub fn symmetric_turn(
        half_x: f64,
        half_y: f64,
        clearance_below: f64,
        clearance_above: f64,
    ) -> Option<Self> {
        let hz = 0.5 * (clearance_above + clearance_below);
        if !half_x.is_finite()
            || !half_y.is_finite()
            || !hz.is_finite()
            || half_x <= 0.0
            || half_y <= 0.0
            || hz <= 0.0
        {
            return None;
        }
        Some(Self {
            center: [0.0, 0.0, 0.5 * (clearance_above - clearance_below)],
            half_size: [half_x, half_y, hz],
        })
    }

    #[inline]
    pub fn is_valid(&self) -> bool {
        self.center.iter().all(|v| v.is_finite())
            && self.half_size.iter().all(|&v| v.is_finite() && v > 0.0)
    }

    #[inline]
    pub fn is_offset_xy(&self) -> bool {
        self.center[0].abs() > 1e-9 || self.center[1].abs() > 1e-9
    }

    /// Worst-case horizontal distance from body origin to any OBB corner.
    #[inline]
    pub fn sweep_radius(&self) -> f64 {
        (self.center[0].abs() + self.half_size[0])
            .hypot(self.center[1].abs() + self.half_size[1])
    }

    /// Axis-aligned bounding box enclosing this OBB at `(pos, yaw)` with uniform `pad`.
    #[inline]
    pub fn world_bounds(&self, pos: [f64; 3], cos: f64, sin: f64, pad: f64) -> ([f64; 3], [f64; 3]) {
        let cx = pos[0] + cos * self.center[0] - sin * self.center[1];
        let cy = pos[1] + sin * self.center[0] + cos * self.center[1];
        let cz = pos[2] + self.center[2];
        let hx = self.half_size[0] + pad;
        let hy = self.half_size[1] + pad;
        let hz = self.half_size[2] + pad;
        let ex = cos.abs() * hx + sin.abs() * hy;
        let ey = sin.abs() * hx + cos.abs() * hy;
        ([cx - ex, cy - ey, cz - hz], [cx + ex, cy + ey, cz + hz])
    }

    /// Exact Z-aligned 3D OBB vs AABB separating-axis test (Z + World X/Y + OBB U/V).
    #[inline]
    pub fn intersects_aabb(
        &self,
        pos: [f64; 3],
        cos: f64,
        sin: f64,
        pad: f64,
        aabb: &LtNavAabb,
    ) -> bool {
        let cx = pos[0] + cos * self.center[0] - sin * self.center[1];
        let cy = pos[1] + sin * self.center[0] + cos * self.center[1];
        let cz = pos[2] + self.center[2];
        let hx = self.half_size[0] + pad;
        let hy = self.half_size[1] + pad;
        let hz = self.half_size[2] + pad;
        let dx = aabb.center.x - cx;
        let dy = aabb.center.y - cy;
        let dz = aabb.center.z - cz;
        if dz.abs() > hz + aabb.half_size.z + CONTACT_TOLERANCE_M {
            return false;
        }
        let ac = cos.abs();
        let as_ = sin.abs();
        if dx.abs() > ac * hx + as_ * hy + aabb.half_size.x + CONTACT_TOLERANCE_M {
            return false;
        }
        if dy.abs() > as_ * hx + ac * hy + aabb.half_size.y + CONTACT_TOLERANCE_M {
            return false;
        }
        if (dx * cos + dy * sin).abs()
            > hx + ac * aabb.half_size.x + as_ * aabb.half_size.y + CONTACT_TOLERANCE_M
        {
            return false;
        }
        if (-dx * sin + dy * cos).abs()
            > hy + as_ * aabb.half_size.x + ac * aabb.half_size.y + CONTACT_TOLERANCE_M
        {
            return false;
        }
        true
    }
}

#[inline]
pub fn shortest_yaw_delta(from: f64, to: f64) -> f64 {
    let x = to - from;
    let y = 2.0 * PI;
    let q = (x / y).round_ties_even();
    x - q * y
}

#[inline]
pub fn sweep_bound(
    radius: f64,
    start: [f64; 3],
    start_yaw: f64,
    end: [f64; 3],
    end_yaw: f64,
) -> f64 {
    let dx = end[0] - start[0];
    let dy = end[1] - start[1];
    let dz = end[2] - start[2];
    (dx * dx + dy * dy + dz * dz).sqrt() + radius * shortest_yaw_delta(start_yaw, end_yaw).abs()
}

#[inline]
fn is_finite_vec3(v: LtNavVec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct TerrainCell {
    x: i32,
    y: i32,
    z: i32,
}

#[derive(Clone, Copy, Debug)]
struct TerrainBucket {
    key: TerrainCell,
    begin: u32,
    end: u32,
}

/// Sub-voxel hit-bounds spatial index for recovery turn refinement.
pub struct NavTerrain {
    resolution_m: f64,
    samples: Vec<LtNavAabb>,
    hit_buckets: Vec<TerrainBucket>,
    hit_indices: Vec<u32>,
}

impl NavTerrain {
    #[inline]
    fn hit_cell(&self, p: LtNavVec3) -> TerrainCell {
        let r = self.resolution_m;
        TerrainCell {
            x: (p.x / r).floor() as i32,
            y: (p.y / r).floor() as i32,
            z: (p.z / r).floor() as i32,
        }
    }

    fn build_hit_index(samples: &[LtNavAabb], res: f64) -> (Vec<TerrainBucket>, Vec<u32>) {
        let n = samples.len();
        if n == 0 {
            return (Vec::new(), Vec::new());
        }
        let mut cells = Vec::with_capacity(n);
        let (mut min_x, mut max_x) = (i32::MAX, i32::MIN);
        let (mut min_y, mut max_y) = (i32::MAX, i32::MIN);
        let (mut min_z, mut max_z) = (i32::MAX, i32::MIN);
        for s in samples {
            let c = TerrainCell {
                x: (s.center.x / res).floor() as i32,
                y: (s.center.y / res).floor() as i32,
                z: (s.center.z / res).floor() as i32,
            };
            min_x = min_x.min(c.x);
            max_x = max_x.max(c.x);
            min_y = min_y.min(c.y);
            max_y = max_y.max(c.y);
            min_z = min_z.min(c.z);
            max_z = max_z.max(c.z);
            cells.push(c);
        }

        let span_x = i64::from(max_x) - i64::from(min_x);
        let span_y = i64::from(max_y) - i64::from(min_y);
        let span_z = i64::from(max_z) - i64::from(min_z);
        if span_x < 1024 && span_y < 1024 && span_z < 1024 {
            // 3-pass 10-bit LSD radix sort: O(N) for local windows <= 51 m at 5 cm res.
            let mut src: Vec<(u32, u32)> = cells
                .iter()
                .enumerate()
                .map(|(i, c)| {
                    let rx = (c.x - min_x) as u32;
                    let ry = (c.y - min_y) as u32;
                    let rz = (c.z - min_z) as u32;
                    ((rx << 20) | (ry << 10) | rz, i as u32)
                })
                .collect();
            let mut dst = vec![(0u32, 0u32); n];
            let mut counts = [0u32; 1024];
            for (span, shift) in [
                (span_z as usize, 0u32),
                (span_y as usize, 10u32),
                (span_x as usize, 20u32),
            ] {
                if span == 0 {
                    continue;
                }
                let bins = span + 1;
                counts[..bins].fill(0);
                for &(k, _) in &src {
                    counts[((k >> shift) & 0x3FF) as usize] += 1;
                }
                let mut sum = 0u32;
                for c in &mut counts[..bins] {
                    let v = *c;
                    *c = sum;
                    sum += v;
                }
                for &item in &src {
                    let b = ((item.0 >> shift) & 0x3FF) as usize;
                    let pos = counts[b] as usize;
                    counts[b] = (pos + 1) as u32;
                    dst[pos] = item;
                }
                std::mem::swap(&mut src, &mut dst);
            }
            let mut indices = Vec::with_capacity(n);
            let mut buckets = Vec::with_capacity(n / 4 + 1);
            let mut begin = 0usize;
            while begin < n {
                let packed = src[begin].0;
                let mut end = begin;
                while end < n && src[end].0 == packed {
                    indices.push(src[end].1);
                    end += 1;
                }
                buckets.push(TerrainBucket {
                    key: TerrainCell {
                        x: min_x + ((packed >> 20) as i32),
                        y: min_y + (((packed >> 10) & 0x3FF) as i32),
                        z: min_z + ((packed & 0x3FF) as i32),
                    },
                    begin: begin as u32,
                    end: end as u32,
                });
                begin = end;
            }
            return (buckets, indices);
        }

        let mut entries: Vec<(TerrainCell, u32)> = cells
            .into_iter()
            .enumerate()
            .map(|(i, c)| (c, i as u32))
            .collect();
        entries.sort_unstable_by(|a, b| match a.0.cmp(&b.0) {
            Ordering::Equal => a.1.cmp(&b.1),
            ord => ord,
        });
        let mut indices = Vec::with_capacity(n);
        let mut buckets = Vec::with_capacity(n / 4 + 1);
        let mut begin = 0usize;
        while begin < n {
            let key = entries[begin].0;
            let mut end = begin;
            while end < n && entries[end].0 == key {
                indices.push(entries[end].1);
                end += 1;
            }
            buckets.push(TerrainBucket {
                key,
                begin: begin as u32,
                end: end as u32,
            });
            begin = end;
        }
        (buckets, indices)
    }

    pub fn from_owned_hit_bounds(
        samples: Vec<LtNavAabb>,
        sample_resolution_m: f64,
    ) -> Option<Self> {
        if !sample_resolution_m.is_finite() || sample_resolution_m <= 0.0 {
            return None;
        }
        let (hit_buckets, hit_indices) = Self::build_hit_index(&samples, sample_resolution_m);
        Some(Self {
            resolution_m: sample_resolution_m,
            samples,
            hit_buckets,
            hit_indices,
        })
    }

    pub fn from_hit_bounds(boxes: &[LtNavAabb], sample_resolution_m: f64) -> Option<Self> {
        if !sample_resolution_m.is_finite() || sample_resolution_m <= 0.0 {
            return None;
        }
        let samples = boxes
            .iter()
            .copied()
            .filter(|b| {
                is_finite_vec3(b.center)
                    && is_finite_vec3(b.half_size)
                    && b.half_size.x >= 0.0
                    && b.half_size.y >= 0.0
                    && b.half_size.z >= 0.0
            })
            .collect();
        Self::from_owned_hit_bounds(samples, sample_resolution_m)
    }

    #[inline]
    pub fn resolution(&self) -> f64 {
        self.resolution_m
    }

    #[inline]
    pub fn samples(&self) -> &[LtNavAabb] {
        &self.samples
    }

    fn visit_voxel_hits(
        &self,
        occupied: &LtNavAabb,
        mut f: impl FnMut(&LtNavAabb) -> bool,
    ) -> (bool, bool) {
        if self.hit_buckets.is_empty() {
            return (false, true);
        }
        // Reconstructing the inclusive lower face from a rolling grid's origin and
        // cell center can round it above a hit already assigned to this bucket.
        let eps = self.resolution_m * 1e-9;
        let min_x = occupied.center.x - occupied.half_size.x - eps;
        let min_y = occupied.center.y - occupied.half_size.y - eps;
        let min_z = occupied.center.z - occupied.half_size.z - eps;
        let max_x = occupied.center.x + occupied.half_size.x;
        let max_y = occupied.center.y + occupied.half_size.y;
        let max_z = occupied.center.z + occupied.half_size.z;
        let c0 = self.hit_cell(LtNavVec3 {
            x: (occupied.center.x - occupied.half_size.x + eps).min(occupied.center.x),
            y: (occupied.center.y - occupied.half_size.y + eps).min(occupied.center.y),
            z: (occupied.center.z - occupied.half_size.z + eps).min(occupied.center.z),
        });
        let c1 = self.hit_cell(LtNavVec3 {
            x: (max_x - eps).max(occupied.center.x),
            y: (max_y - eps).max(occupied.center.y),
            z: (max_z - eps).max(occupied.center.z),
        });
        let mut observed = false;
        for cx in c0.x..=c1.x {
            for cy in c0.y..=c1.y {
                for cz in c0.z..=c1.z {
                    let key = TerrainCell { x: cx, y: cy, z: cz };
                    let idx = self.hit_buckets.partition_point(|b| b.key < key);
                    if idx >= self.hit_buckets.len() || self.hit_buckets[idx].key != key {
                        continue;
                    }
                    let bucket = self.hit_buckets[idx];
                    for i in (bucket.begin as usize)..(bucket.end as usize) {
                        let sample = &self.samples[self.hit_indices[i] as usize];
                        if sample.center.x < min_x
                            || sample.center.x >= max_x
                            || sample.center.y < min_y
                            || sample.center.y >= max_y
                            || sample.center.z < min_z
                            || sample.center.z >= max_z
                        {
                            continue;
                        }
                        observed = true;
                        if !f(sample) {
                            return (true, false);
                        }
                    }
                }
            }
        }
        (observed, true)
    }

    /// Returns true if `occupied` voxel has observed sub-voxel hit bounds and none match `hits`.
    pub fn hit_bounds_clear_by(
        &self,
        occupied: &LtNavAabb,
        mut hits: impl FnMut(&LtNavAabb) -> bool,
    ) -> bool {
        let (observed, all_clear) = self.visit_voxel_hits(occupied, |s| !hits(s));
        observed && all_clear
    }

    /// Returns observed `(min_z, max_z)` across all hit-bounds samples inside `occupied`,
    /// or `None` when unobserved or empty.
    pub fn voxel_hit_z_bounds(&self, occupied: &LtNavAabb) -> Option<(f64, f64)> {
        let mut z_lo = f64::INFINITY;
        let mut z_hi = f64::NEG_INFINITY;
        let (observed, _) = self.visit_voxel_hits(occupied, |s| {
            z_lo = z_lo.min(s.center.z - s.half_size.z);
            z_hi = z_hi.max(s.center.z + s.half_size.z);
            true
        });
        observed.then_some((z_lo, z_hi))
    }

    /// Returns true if `occupied` voxel has observed sub-voxel hit bounds and none intersect `obb`.
    pub fn hit_bounds_clear_obb(
        &self,
        obb: &ObbBox,
        pos: [f64; 3],
        cos: f64,
        sin: f64,
        pad: f64,
        occupied: &LtNavAabb,
    ) -> bool {
        self.hit_bounds_clear_by(occupied, |sample| obb.intersects_aabb(pos, cos, sin, pad, sample))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn aabb(cx: f64, cy: f64, cz: f64, hx: f64, hy: f64, hz: f64) -> LtNavAabb {
        LtNavAabb {
            center: LtNavVec3 { x: cx, y: cy, z: cz },
            half_size: LtNavVec3 { x: hx, y: hy, z: hz },
        }
    }

    #[test]
    fn obb_sat_and_offset_rotation() {
        let obb = ObbBox {
            center: [0.18, 0.0, 0.0],
            half_size: [0.36, 0.10, 0.10],
        };
        let pillar = aabb(0.40, 0.225, 0.44, 0.025, 0.025, 0.25);
        // Clear at yaw = 0, hits at yaw = +0.25 rad, clear when Z is separated.
        assert!(!obb.intersects_aabb([0.0, 0.0, 0.44], 1.0, 0.0, 0.0, &pillar));
        let (s, c) = 0.25_f64.sin_cos();
        assert!(obb.intersects_aabb([0.0, 0.0, 0.44], c, s, 0.0, &pillar));
        assert!(!obb.intersects_aabb([0.0, 0.0, 1.0], c, s, 0.0, &pillar));
        assert!(obb.is_offset_xy());
        assert!((obb.sweep_radius() - 0.54_f64.hypot(0.10)).abs() < 1e-12);
    }

    #[test]
    fn nav_terrain_hit_bounds_refinement() {
        // Voxel [0.40, 0.45] x [0.20, 0.25] x [0.40, 0.45] only contains a tight hit near x = 0.445.
        let hit = aabb(0.445, 0.245, 0.425, 0.004, 0.004, 0.01);
        let terrain = NavTerrain::from_hit_bounds(&[hit], 0.05).unwrap();
        let voxel = aabb(0.425, 0.225, 0.425, 0.025, 0.025, 0.025);
        // Box reaches x = 0.415 (intersects coarse voxel [0.40, 0.45], misses tight hit at 0.445).
        let obb = ObbBox {
            center: [0.0, 0.0, 0.0],
            half_size: [0.415, 0.22, 0.10],
        };
        assert!(obb.intersects_aabb([0.0, 0.0, 0.425], 1.0, 0.0, 0.0, &voxel));
        assert!(terrain.hit_bounds_clear_obb(&obb, [0.0, 0.0, 0.425], 1.0, 0.0, 0.0, &voxel));
        // Extending OBB to x = 0.445 hits the sub-voxel bound.
        let deeper = ObbBox {
            center: [0.0, 0.0, 0.0],
            half_size: [0.445, 0.245, 0.10],
        };
        assert!(!terrain.hit_bounds_clear_obb(&deeper, [0.0, 0.0, 0.425], 1.0, 0.0, 0.0, &voxel));
        // Unobserved voxel returns false (conservative).
        let empty_voxel = aabb(0.925, 0.225, 0.425, 0.025, 0.025, 0.025);
        assert!(!terrain.hit_bounds_clear_obb(&obb, [0.0, 0.0, 0.425], 1.0, 0.0, 0.0, &empty_voxel));
    }
}
