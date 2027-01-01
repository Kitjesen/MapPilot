//! Deterministic sub-voxel hit-bounds spatial index (`NavTerrain`) for local navigation.

use std::cmp::Ordering;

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

/// Sub-voxel hit-bounds spatial index for obstacle and support refinement.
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
        let mut entries: Vec<(TerrainCell, u32)> = samples
            .iter()
            .enumerate()
            .map(|(i, s)| {
                (
                    TerrainCell {
                        x: (s.center.x / res).floor() as i32,
                        y: (s.center.y / res).floor() as i32,
                        z: (s.center.z / res).floor() as i32,
                    },
                    i as u32,
                )
            })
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

    fn aabbs_overlap(a: &LtNavAabb, b: &LtNavAabb) -> bool {
        (a.center.x - b.center.x).abs() <= a.half_size.x + b.half_size.x
            && (a.center.y - b.center.y).abs() <= a.half_size.y + b.half_size.y
            && (a.center.z - b.center.z).abs() <= a.half_size.z + b.half_size.z
    }

    #[test]
    fn nav_terrain_hit_bounds_refinement() {
        // Voxel [0.40, 0.45] x [0.20, 0.25] x [0.40, 0.45] only contains a tight hit near x = 0.445.
        let hit = aabb(0.445, 0.245, 0.425, 0.004, 0.004, 0.01);
        let terrain = NavTerrain::from_owned_hit_bounds(vec![hit], 0.05).unwrap();
        let voxel = aabb(0.425, 0.225, 0.425, 0.025, 0.025, 0.025);
        // Box reaches x = 0.415 (intersects coarse voxel [0.40, 0.45], misses tight hit at 0.445).
        let clear_box = aabb(0.0, 0.0, 0.425, 0.415, 0.22, 0.10);
        assert!(aabbs_overlap(&clear_box, &voxel));
        assert!(terrain.hit_bounds_clear_by(&voxel, |s| aabbs_overlap(&clear_box, s)));
        // Extending box to x = 0.445 hits the sub-voxel bound.
        let deeper = aabb(0.0, 0.0, 0.425, 0.445, 0.245, 0.10);
        assert!(!terrain.hit_bounds_clear_by(&voxel, |s| aabbs_overlap(&deeper, s)));
        // Observed z bounds match sample [0.415, 0.435]; unobserved voxel returns false/None.
        assert_eq!(terrain.voxel_hit_z_bounds(&voxel), Some((0.415, 0.435)));
        let empty_voxel = aabb(0.925, 0.225, 0.425, 0.025, 0.025, 0.025);
        assert!(!terrain.hit_bounds_clear_by(&empty_voxel, |s| aabbs_overlap(&clear_box, s)));
        assert_eq!(terrain.voxel_hit_z_bounds(&empty_voxel), None);
    }
}
