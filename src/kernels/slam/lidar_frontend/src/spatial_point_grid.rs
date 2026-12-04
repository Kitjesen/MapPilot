//! Clean-room uniform 3D spatial hash point container for incremental LiDAR mapping.
//!
//! Stores map points in `1.0 m` cubic hash buckets (`#![forbid(unsafe_code)]`, `std`-only)
//! with deterministic voxel-center downsampling, O(1) root-cube queries, box deletion, and
//! expanding-shell exact k-NN search with canonical `(dist_sq, x, y, z)` tie-breaking.

#![forbid(unsafe_code)]

use std::cmp::Ordering;

use crate::deskew::LtSlamPoint;
use crate::ikd_map::FastHashMap;

const BUCKET_SIZE: f32 = 1.0;
const POINT_DELETE_EPS: f32 = 1.0e-6;
const MAX_SHELL_RADIUS: i32 = 4;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtSlamIkdBox {
    pub vertex_min: [f32; 3],
    pub vertex_max: [f32; 3],
}

#[inline]
fn is_finite_point(p: &LtSlamPoint) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

#[inline]
fn bucket_key(x: f32, y: f32, z: f32) -> [i32; 3] {
    [
        (x / BUCKET_SIZE).floor() as i32,
        (y / BUCKET_SIZE).floor() as i32,
        (z / BUCKET_SIZE).floor() as i32,
    ]
}

#[inline]
fn voxel_key(p: &LtSlamPoint, ds: f32) -> [i32; 3] {
    [
        (p.x / ds).floor() as i32,
        (p.y / ds).floor() as i32,
        (p.z / ds).floor() as i32,
    ]
}

#[inline]
fn dist_sq_arr(p: &LtSlamPoint, q: [f32; 3]) -> f32 {
    let dx = p.x - q[0];
    let dy = p.y - q[1];
    let dz = p.z - q[2];
    dx * dx + dy * dy + dz * dz
}

#[inline]
fn cmp_candidate(a_d2: f32, a: &LtSlamPoint, b_d2: f32, b: &LtSlamPoint) -> Ordering {
    a_d2.total_cmp(&b_d2)
        .then_with(|| a.x.total_cmp(&b.x))
        .then_with(|| a.y.total_cmp(&b.y))
        .then_with(|| a.z.total_cmp(&b.z))
}

#[inline]
fn box_contains_point(b: &LtSlamIkdBox, p: &LtSlamPoint) -> bool {
    p.x >= b.vertex_min[0]
        && p.x < b.vertex_max[0]
        && p.y >= b.vertex_min[1]
        && p.y < b.vertex_max[1]
        && p.z >= b.vertex_min[2]
        && p.z < b.vertex_max[2]
}

#[inline]
fn bucket_min_dist_sq(q: [f32; 3], key: [i32; 3]) -> f32 {
    let mut sum = 0.0_f32;
    for axis in 0..3 {
        let lo = key[axis] as f32 * BUCKET_SIZE;
        let hi = lo + BUCKET_SIZE;
        let d = if q[axis] < lo {
            lo - q[axis]
        } else if q[axis] > hi {
            q[axis] - hi
        } else {
            0.0
        };
        sum += d * d;
    }
    sum
}

/// Uniform `1.0 m` spatial hash map storing 3D LiDAR map points.
pub struct SpatialPointGrid {
    downsample_size: f32,
    buckets: FastHashMap<[i32; 3], Vec<LtSlamPoint>>,
    valid_count: usize,
    min_key: [i32; 3],
    max_key: [i32; 3],
}

impl SpatialPointGrid {
    pub fn new(downsample_size: f32) -> Option<Self> {
        if !downsample_size.is_finite() || downsample_size <= 0.0 {
            return None;
        }
        Some(Self {
            downsample_size,
            buckets: FastHashMap::default(),
            valid_count: 0,
            min_key: [i32::MAX; 3],
            max_key: [i32::MIN; 3],
        })
    }

    pub fn set_downsample_size(&mut self, downsample_size: f32) -> bool {
        if !downsample_size.is_finite() || downsample_size <= 0.0 {
            return false;
        }
        self.downsample_size = downsample_size;
        true
    }

    pub fn reset(&mut self) {
        self.buckets.clear();
        self.valid_count = 0;
        self.min_key = [i32::MAX; 3];
        self.max_key = [i32::MIN; 3];
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.valid_count == 0
    }

    #[inline]
    pub fn valid_num(&self) -> usize {
        self.valid_count
    }

    #[inline]
    fn expand_bounds(&mut self, key: [i32; 3]) {
        for (axis, &coord) in key.iter().enumerate() {
            if coord < self.min_key[axis] {
                self.min_key[axis] = coord;
            }
            if coord > self.max_key[axis] {
                self.max_key[axis] = coord;
            }
        }
    }

    fn insert_raw(&mut self, pt: LtSlamPoint) {
        let key = bucket_key(pt.x, pt.y, pt.z);
        self.expand_bounds(key);
        self.buckets.entry(key).or_default().push(pt);
        self.valid_count += 1;
    }

    /// Replaces all stored points with `points` (skipping non-finite entries).
    pub fn build(&mut self, points: &[LtSlamPoint]) {
        self.reset();
        self.buckets.reserve(points.len() / 8);
        for &pt in points {
            if is_finite_point(&pt) {
                self.insert_raw(pt);
            }
        }
    }

    /// Inserts points; when `downsample` is true, retains only the canonical point closest to
    /// each `downsample_size` voxel center.
    pub fn add_points(&mut self, points: &[LtSlamPoint], downsample: bool) -> usize {
        if !downsample {
            let mut added = 0usize;
            for &pt in points {
                if is_finite_point(&pt) {
                    self.insert_raw(pt);
                    added += 1;
                }
            }
            return added;
        }

        let ds = self.downsample_size;
        let eps = 1.0e-5_f32 * ds;
        let mut inserted = 0usize;
        for &pt in points {
            if !is_finite_point(&pt) {
                continue;
            }
            let vk = voxel_key(&pt, ds);
            let vc = [
                (vk[0] as f32 + 0.5) * ds,
                (vk[1] as f32 + 0.5) * ds,
                (vk[2] as f32 + 0.5) * ds,
            ];
            let mut bmin = [0_i32; 3];
            let mut bmax = [0_i32; 3];
            for axis in 0..3 {
                let lo = vk[axis] as f32 * ds;
                let hi = lo + ds;
                bmin[axis] = (lo / BUCKET_SIZE).floor() as i32;
                bmax[axis] = (((hi - eps) / BUCKET_SIZE).ceil() as i32 - 1).max(bmin[axis]);
            }

            let mut best = pt;
            let mut best_d2 = dist_sq_arr(&pt, vc);
            let mut removed = 0usize;
            for bx in bmin[0]..=bmax[0] {
                for by in bmin[1]..=bmax[1] {
                    for bz in bmin[2]..=bmax[2] {
                        let bkey = [bx, by, bz];
                        let mut became_empty = false;
                        if let Some(vec) = self.buckets.get_mut(&bkey) {
                            let mut idx = 0usize;
                            while idx < vec.len() {
                                if voxel_key(&vec[idx], ds) == vk {
                                    let existing = vec.swap_remove(idx);
                                    removed += 1;
                                    let d2 = dist_sq_arr(&existing, vc);
                                    if cmp_candidate(d2, &existing, best_d2, &best)
                                        == Ordering::Less
                                    {
                                        best = existing;
                                        best_d2 = d2;
                                    }
                                } else {
                                    idx += 1;
                                }
                            }
                            became_empty = vec.is_empty();
                        }
                        if became_empty {
                            self.buckets.remove(&bkey);
                        }
                    }
                }
            }
            self.valid_count = self.valid_count.saturating_sub(removed);
            self.insert_raw(best);
            if removed == 0 {
                inserted += 1;
            }
        }
        inserted
    }

    pub fn delete_points(&mut self, points: &[LtSlamPoint]) -> usize {
        let mut deleted = 0usize;
        for &pt in points {
            if !is_finite_point(&pt) {
                continue;
            }
            let key = bucket_key(pt.x, pt.y, pt.z);
            let mut became_empty = false;
            if let Some(vec) = self.buckets.get_mut(&key) {
                if let Some(pos) = vec.iter().position(|p| {
                    (p.x - pt.x).abs() <= POINT_DELETE_EPS
                        && (p.y - pt.y).abs() <= POINT_DELETE_EPS
                        && (p.z - pt.z).abs() <= POINT_DELETE_EPS
                }) {
                    vec.swap_remove(pos);
                    deleted += 1;
                    self.valid_count -= 1;
                }
                became_empty = vec.is_empty();
            }
            if became_empty {
                self.buckets.remove(&key);
            }
        }
        deleted
    }

    pub fn delete_point_boxes(&mut self, boxes: &[LtSlamIkdBox]) -> usize {
        if boxes.is_empty() || self.valid_count == 0 {
            return 0;
        }
        let mut deleted = 0usize;
        self.buckets.retain(|&key, vec| {
            let bmin = [
                key[0] as f32 * BUCKET_SIZE,
                key[1] as f32 * BUCKET_SIZE,
                key[2] as f32 * BUCKET_SIZE,
            ];
            let bmax = [
                bmin[0] + BUCKET_SIZE,
                bmin[1] + BUCKET_SIZE,
                bmin[2] + BUCKET_SIZE,
            ];
            let mut any_overlap = false;
            for b in boxes {
                if bmax[0] <= b.vertex_min[0]
                    || bmin[0] >= b.vertex_max[0]
                    || bmax[1] <= b.vertex_min[1]
                    || bmin[1] >= b.vertex_max[1]
                    || bmax[2] <= b.vertex_min[2]
                    || bmin[2] >= b.vertex_max[2]
                {
                    continue;
                }
                any_overlap = true;
                // Bucket fully enclosed inside this deletion box -> drop bucket in O(1).
                if bmin[0] >= b.vertex_min[0]
                    && bmax[0] <= b.vertex_max[0]
                    && bmin[1] >= b.vertex_min[1]
                    && bmax[1] <= b.vertex_max[1]
                    && bmin[2] >= b.vertex_min[2]
                    && bmax[2] <= b.vertex_max[2]
                {
                    deleted += vec.len();
                    return false;
                }
            }
            if !any_overlap {
                return true;
            }
            let before = vec.len();
            vec.retain(|p| !boxes.iter().any(|b| box_contains_point(b, p)));
            deleted += before - vec.len();
            !vec.is_empty()
        });
        self.valid_count = self.valid_count.saturating_sub(deleted);
        deleted
    }

    /// Collects all points inside the half-open axis-aligned box `[vertex_min, vertex_max)`.
    pub fn box_search_vec(&self, bbox: &LtSlamIkdBox, out: &mut Vec<LtSlamPoint>) {
        out.clear();
        if self.valid_count == 0 {
            return;
        }
        let mut lo = [0_i32; 3];
        let mut hi = [0_i32; 3];
        for axis in 0..3 {
            if bbox.vertex_min[axis] >= bbox.vertex_max[axis]
                || !bbox.vertex_min[axis].is_finite()
                || !bbox.vertex_max[axis].is_finite()
            {
                return;
            }
            lo[axis] = (bbox.vertex_min[axis] / BUCKET_SIZE).floor() as i32;
            hi[axis] = (((bbox.vertex_max[axis] - 1.0e-6) / BUCKET_SIZE).ceil() as i32 - 1)
                .max(lo[axis]);
        }
        for bx in lo[0]..=hi[0] {
            for by in lo[1]..=hi[1] {
                for bz in lo[2]..=hi[2] {
                    if let Some(vec) = self.buckets.get(&[bx, by, bz]) {
                        for &pt in vec {
                            if box_contains_point(bbox, &pt) {
                                out.push(pt);
                            }
                        }
                    }
                }
            }
        }
    }

    /// Exact k-NN search within `max_dist` meters with canonical `(dist_sq, x, y, z)` ordering.
    pub fn nearest_search(
        &self,
        query: [f32; 3],
        k: usize,
        max_dist: f64,
        out_pts: &mut [LtSlamPoint],
        out_d2: &mut [f32],
    ) -> usize {
        if k == 0
            || self.valid_count == 0
            || out_pts.len() < k
            || out_d2.len() < k
            || !query[0].is_finite()
            || !query[1].is_finite()
            || !query[2].is_finite()
            || max_dist < 0.0
        {
            return 0;
        }

        let max_d2_f64 = if max_dist.is_finite() {
            max_dist * max_dist
        } else {
            f64::INFINITY
        };
        let mut found = 0usize;

        let consider_bucket = |pts: &[LtSlamPoint],
                               found: &mut usize,
                               out_pts: &mut [LtSlamPoint],
                               out_d2: &mut [f32]| {
            for &pt in pts {
                let d2 = dist_sq_arr(&pt, query);
                if (d2 as f64) > max_d2_f64 {
                    continue;
                }
                if *found == k {
                    let last = k - 1;
                    if cmp_candidate(d2, &pt, out_d2[last], &out_pts[last]) != Ordering::Less {
                        continue;
                    }
                }
                let insert_at = if *found < k {
                    let pos = *found;
                    *found += 1;
                    pos
                } else {
                    k - 1
                };
                out_pts[insert_at] = pt;
                out_d2[insert_at] = d2;
                let mut cur = insert_at;
                while cur > 0
                    && cmp_candidate(out_d2[cur], &out_pts[cur], out_d2[cur - 1], &out_pts[cur - 1])
                        == Ordering::Less
                {
                    out_pts.swap(cur, cur - 1);
                    out_d2.swap(cur, cur - 1);
                    cur -= 1;
                }
            }
        };

        let qk = bucket_key(query[0], query[1], query[2]);
        let max_r_by_dist = if max_dist.is_finite() {
            (max_dist / BUCKET_SIZE as f64).ceil().min(MAX_SHELL_RADIUS as f64) as i32
        } else {
            MAX_SHELL_RADIUS
        };

        let mut completed_by_shell = false;
        for r in 0..=max_r_by_dist {
            let shell_min_d2 = if r <= 1 {
                0.0_f64
            } else {
                let s = (r - 1) as f64 * BUCKET_SIZE as f64;
                s * s
            };
            if shell_min_d2 > max_d2_f64 {
                completed_by_shell = true;
                break;
            }
            if found == k && shell_min_d2 > out_d2[k - 1] as f64 {
                completed_by_shell = true;
                break;
            }
            let x0 = (qk[0] - r).max(self.min_key[0]);
            let x1 = (qk[0] + r).min(self.max_key[0]);
            let y0 = (qk[1] - r).max(self.min_key[1]);
            let y1 = (qk[1] + r).min(self.max_key[1]);
            let z0 = (qk[2] - r).max(self.min_key[2]);
            let z1 = (qk[2] + r).min(self.max_key[2]);
            if x0 <= x1 && y0 <= y1 && z0 <= z1 {
                for bx in x0..=x1 {
                    let on_x = (bx - qk[0]).abs() == r;
                    for by in y0..=y1 {
                        let on_xy = on_x || (by - qk[1]).abs() == r;
                        for bz in z0..=z1 {
                            if !on_xy && (bz - qk[2]).abs() != r {
                                continue;
                            }
                            let key = [bx, by, bz];
                            let b_d2 = bucket_min_dist_sq(query, key) as f64;
                            if b_d2 > max_d2_f64 {
                                continue;
                            }
                            if found == k && b_d2 > out_d2[k - 1] as f64 {
                                continue;
                            }
                            if let Some(vec) = self.buckets.get(&key) {
                                consider_bucket(vec, &mut found, out_pts, out_d2);
                            }
                        }
                    }
                }
            }
            // Check whether the next shell would already lie outside the active map envelope.
            if qk[0] - r <= self.min_key[0]
                && qk[0] + r >= self.max_key[0]
                && qk[1] - r <= self.min_key[1]
                && qk[1] + r >= self.max_key[1]
                && qk[2] - r <= self.min_key[2]
                && qk[2] + r >= self.max_key[2]
            {
                completed_by_shell = true;
                break;
            }
        }

        if !completed_by_shell {
            let next_shell_min_d2 = (max_r_by_dist as f64 * BUCKET_SIZE as f64).powi(2);
            let need_fallback = next_shell_min_d2 <= max_d2_f64
                && (found < k || next_shell_min_d2 <= out_d2[k - 1] as f64);
            if need_fallback {
                for (&key, vec) in &self.buckets {
                    if (key[0] - qk[0])
                        .abs()
                        .max((key[1] - qk[1]).abs())
                        .max((key[2] - qk[2]).abs())
                        <= max_r_by_dist
                    {
                        continue;
                    }
                    let b_d2 = bucket_min_dist_sq(query, key) as f64;
                    if b_d2 > max_d2_f64 {
                        continue;
                    }
                    if found == k && b_d2 > out_d2[k - 1] as f64 {
                        continue;
                    }
                    consider_bucket(vec, &mut found, out_pts, out_d2);
                }
            }
        }

        found
    }

    /// Copies up to `out_buf.len()` live points into `out_buf` and returns `valid_num()`.
    pub fn snapshot_into(&self, out_buf: &mut [LtSlamPoint]) -> usize {
        let mut written = 0usize;
        for vec in self.buckets.values() {
            for &pt in vec {
                if written < out_buf.len() {
                    out_buf[written] = pt;
                    written += 1;
                } else {
                    return self.valid_count;
                }
            }
        }
        self.valid_count
    }
}
