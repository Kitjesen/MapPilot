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
const INV_BUCKET_SIZE: f32 = 1.0 / BUCKET_SIZE;
const POINT_DELETE_EPS: f32 = 1.0e-6;
const MAX_SHELL_RADIUS: i32 = 4;
const KEY_BIAS: i64 = 1 << 20;
const KEY_LIMIT: i64 = 1 << 21;
const KEY_MASK: u64 = (1u64 << 21) - 1;

#[inline(always)]
fn fast_floor_i32(x: f32) -> i32 {
    let i = x as i32;
    i.saturating_sub(i32::from(x < (i as f32)))
}

#[inline(always)]
fn pack_bucket_key(k: [i32; 3]) -> Option<u64> {
    let bx = (k[0] as i64).wrapping_add(KEY_BIAS);
    let by = (k[1] as i64).wrapping_add(KEY_BIAS);
    let bz = (k[2] as i64).wrapping_add(KEY_BIAS);
    if (bx | by | bz) >= 0 && bx < KEY_LIMIT && by < KEY_LIMIT && bz < KEY_LIMIT {
        Some(((bx as u64) << 42) | ((by as u64) << 21) | (bz as u64))
    } else {
        None
    }
}

#[inline(always)]
fn unpack_bucket_key(pk: u64) -> [i32; 3] {
    [
        (((pk >> 42) & KEY_MASK) as i64 - KEY_BIAS) as i32,
        (((pk >> 21) & KEY_MASK) as i64 - KEY_BIAS) as i32,
        ((pk & KEY_MASK) as i64 - KEY_BIAS) as i32,
    ]
}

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

#[inline(always)]
fn bucket_key(x: f32, y: f32, z: f32) -> [i32; 3] {
    [
        fast_floor_i32(x * INV_BUCKET_SIZE),
        fast_floor_i32(y * INV_BUCKET_SIZE),
        fast_floor_i32(z * INV_BUCKET_SIZE),
    ]
}

#[inline(always)]
fn voxel_key(p: &LtSlamPoint, inv_ds: f32) -> [i32; 3] {
    [
        fast_floor_i32(p.x * inv_ds),
        fast_floor_i32(p.y * inv_ds),
        fast_floor_i32(p.z * inv_ds),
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

#[inline(always)]
fn axis_min_dist_sq(q: f32, cell: i32) -> f32 {
    let lo = cell as f32 * BUCKET_SIZE;
    let hi = lo + BUCKET_SIZE;
    let d = if q < lo {
        lo - q
    } else if q > hi {
        q - hi
    } else {
        0.0
    };
    d * d
}

#[inline]
fn bucket_min_dist_sq(q: [f32; 3], key: [i32; 3]) -> f32 {
    axis_min_dist_sq(q[0], key[0])
        + axis_min_dist_sq(q[1], key[1])
        + axis_min_dist_sq(q[2], key[2])
}

#[inline(always)]
fn aabb_min_dist_sq(q: [f32; 3], lo: [f32; 3], hi: [f32; 3]) -> f32 {
    let dx = (lo[0] - q[0]).max(0.0).max(q[0] - hi[0]);
    let dy = (lo[1] - q[1]).max(0.0).max(q[1] - hi[1]);
    let dz = (lo[2] - q[2]).max(0.0).max(q[2] - hi[2]);
    dx * dx + dy * dy + dz * dz
}

/// Compact bucket keeping hot XYZ coords in a contiguous 12-byte array alongside full points,
/// paired with a tight AABB for fast bucket-level rejection.
struct Bucket {
    min_xyz: [f32; 3],
    max_xyz: [f32; 3],
    coords: Vec<[f32; 3]>,
    points: Vec<LtSlamPoint>,
}

impl Default for Bucket {
    fn default() -> Self {
        Self {
            min_xyz: [f32::INFINITY; 3],
            max_xyz: [f32::NEG_INFINITY; 3],
            coords: Vec::new(),
            points: Vec::new(),
        }
    }
}

impl Bucket {
    #[inline]
    fn push(&mut self, pt: LtSlamPoint) {
        let (x, y, z) = (pt.x, pt.y, pt.z);
        if x < self.min_xyz[0] { self.min_xyz[0] = x; }
        if y < self.min_xyz[1] { self.min_xyz[1] = y; }
        if z < self.min_xyz[2] { self.min_xyz[2] = z; }
        if x > self.max_xyz[0] { self.max_xyz[0] = x; }
        if y > self.max_xyz[1] { self.max_xyz[1] = y; }
        if z > self.max_xyz[2] { self.max_xyz[2] = z; }
        self.coords.push([x, y, z]);
        self.points.push(pt);
    }

    #[inline]
    fn swap_remove(&mut self, idx: usize) -> LtSlamPoint {
        self.coords.swap_remove(idx);
        self.points.swap_remove(idx)
    }

    #[inline]
    fn len(&self) -> usize {
        self.points.len()
    }

    #[inline]
    fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    fn recompute_bounds(&mut self) {
        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        for &[x, y, z] in &self.coords {
            if x < lo[0] { lo[0] = x; }
            if y < lo[1] { lo[1] = y; }
            if z < lo[2] { lo[2] = z; }
            if x > hi[0] { hi[0] = x; }
            if y > hi[1] { hi[1] = y; }
            if z > hi[2] { hi[2] = z; }
        }
        self.min_xyz = lo;
        self.max_xyz = hi;
    }
}

/// Uniform `1.0 m` spatial hash map storing 3D LiDAR map points with packed 64-bit keys.
pub struct SpatialPointGrid {
    downsample_size: f32,
    buckets: FastHashMap<u64, Bucket>,
    overflow: FastHashMap<[i32; 3], Bucket>,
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
            overflow: FastHashMap::default(),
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
        self.overflow.clear();
        self.valid_count = 0;
        self.min_key = [i32::MAX; 3];
        self.max_key = [i32::MIN; 3];
    }

    #[inline(always)]
    fn get_bucket(&self, key: [i32; 3]) -> Option<&Bucket> {
        if let Some(pk) = pack_bucket_key(key) {
            self.buckets.get(&pk)
        } else {
            self.overflow.get(&key)
        }
    }

    #[inline(always)]
    fn get_bucket_mut(&mut self, key: [i32; 3]) -> Option<&mut Bucket> {
        if let Some(pk) = pack_bucket_key(key) {
            self.buckets.get_mut(&pk)
        } else {
            self.overflow.get_mut(&key)
        }
    }

    #[inline(always)]
    fn remove_bucket(&mut self, key: [i32; 3]) {
        if let Some(pk) = pack_bucket_key(key) {
            self.buckets.remove(&pk);
        } else {
            self.overflow.remove(&key);
        }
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
        if let Some(pk) = pack_bucket_key(key) {
            self.buckets.entry(pk).or_default().push(pt);
        } else {
            self.overflow.entry(key).or_default().push(pt);
        }
        self.valid_count += 1;
    }

    /// Replaces all stored points with `points` (skipping non-finite entries).
    pub fn build(&mut self, points: &[LtSlamPoint]) {
        self.reset();
        self.buckets.reserve(points.len() / 16);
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
        let inv_ds = 1.0 / ds;
        let eps = 1.0e-5_f32 * ds;
        let mut inserted = 0usize;
        for &pt in points {
            if !is_finite_point(&pt) {
                continue;
            }
            let vk = voxel_key(&pt, inv_ds);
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
                bmin[axis] = fast_floor_i32(lo * INV_BUCKET_SIZE);
                bmax[axis] = (((hi - eps) * INV_BUCKET_SIZE).ceil() as i32 - 1).max(bmin[axis]);
            }

            let mut best = pt;
            let mut best_d2 = dist_sq_arr(&pt, vc);
            let mut removed = 0usize;
            for bx in bmin[0]..=bmax[0] {
                for by in bmin[1]..=bmax[1] {
                    for bz in bmin[2]..=bmax[2] {
                        let bkey = [bx, by, bz];
                        let mut became_empty = false;
                        if let Some(bucket) = self.get_bucket_mut(bkey) {
                            let mut idx = 0usize;
                            while idx < bucket.len() {
                                if voxel_key(&bucket.points[idx], inv_ds) == vk {
                                    let existing = bucket.swap_remove(idx);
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
                            became_empty = bucket.is_empty();
                        }
                        if became_empty {
                            self.remove_bucket(bkey);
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
            let mut removed = false;
            if let Some(bucket) = self.get_bucket_mut(key) {
                if let Some(pos) = bucket.points.iter().position(|p| {
                    (p.x - pt.x).abs() <= POINT_DELETE_EPS
                        && (p.y - pt.y).abs() <= POINT_DELETE_EPS
                        && (p.z - pt.z).abs() <= POINT_DELETE_EPS
                }) {
                    bucket.swap_remove(pos);
                    deleted += 1;
                    removed = true;
                }
                became_empty = bucket.is_empty();
            }
            if removed {
                self.valid_count -= 1;
            }
            if became_empty {
                self.remove_bucket(key);
            }
        }
        deleted
    }

    pub fn delete_point_boxes(&mut self, boxes: &[LtSlamIkdBox]) -> usize {
        if boxes.is_empty() || self.valid_count == 0 {
            return 0;
        }
        let mut deleted = 0usize;
        let mut retain_bucket = |key: [i32; 3], bucket: &mut Bucket| -> bool {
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
                    deleted += bucket.len();
                    return false;
                }
            }
            if !any_overlap {
                return true;
            }
            let before = bucket.len();
            let mut idx = 0usize;
            while idx < bucket.len() {
                if boxes.iter().any(|b| box_contains_point(b, &bucket.points[idx])) {
                    bucket.swap_remove(idx);
                } else {
                    idx += 1;
                }
            }
            deleted += before - bucket.len();
            if bucket.is_empty() {
                false
            } else {
                if before != bucket.len() {
                    bucket.recompute_bounds();
                }
                true
            }
        };
        self.buckets
            .retain(|&pk, bucket| retain_bucket(unpack_bucket_key(pk), bucket));
        if !self.overflow.is_empty() {
            self.overflow.retain(|&key, bucket| retain_bucket(key, bucket));
        }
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
            lo[axis] = fast_floor_i32(bbox.vertex_min[axis] * INV_BUCKET_SIZE);
            hi[axis] = (((bbox.vertex_max[axis] - 1.0e-6) * INV_BUCKET_SIZE).ceil() as i32 - 1)
                .max(lo[axis]);
        }
        for bx in lo[0]..=hi[0] {
            for by in lo[1]..=hi[1] {
                for bz in lo[2]..=hi[2] {
                    if let Some(bucket) = self.get_bucket([bx, by, bz]) {
                        for &pt in &bucket.points {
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
        let max_d2_f32 = if max_d2_f64 >= (f32::MAX as f64) {
            f32::INFINITY
        } else {
            // Round up by 1 ULP so f32 pre-filter never falsely drops a point with (d2 as f64) <= max_d2_f64.
            let v = max_d2_f64 as f32;
            if (v as f64) < max_d2_f64 {
                v.next_up()
            } else {
                v
            }
        };
        let qx = query[0];
        let qy = query[1];
        let qz = query[2];

        // Fast deferred-copy path for small `k` (all SLAM plane-fit queries use `k = 5`):
        // avoids reading 32-byte `LtSlamPoint` or swapping `out_pts` for evicted candidates.
        if k <= 8 {
            return self.nearest_search_small_k(
                query,
                k,
                max_dist,
                max_d2_f64,
                max_d2_f32,
                out_pts,
                out_d2,
            );
        }

        let mut found = 0usize;

        let consider_bucket = |bucket: &Bucket,
                               found: &mut usize,
                               out_pts: &mut [LtSlamPoint],
                               out_d2: &mut [f32]| {
            let last = k - 1;
            let mut full = *found == k;
            let mut worst_d2 = if full { out_d2[last] } else { f32::INFINITY };
            let mut limit_f32 = worst_d2.min(max_d2_f32);
            if aabb_min_dist_sq(query, bucket.min_xyz, bucket.max_xyz) > limit_f32 {
                return;
            }
            let coords = &bucket.coords;
            let pts = &bucket.points;
            for (idx, &[px, py, pz]) in coords.iter().enumerate() {
                let dx = px - qx;
                let dy = py - qy;
                let dz = pz - qz;
                let d2 = dx * dx + dy * dy + dz * dz;
                if d2 > limit_f32 {
                    continue;
                }
                if (d2 as f64) > max_d2_f64 {
                    continue;
                }
                let pt = &pts[idx];
                if full && d2 == worst_d2
                    && cmp_candidate(d2, pt, worst_d2, &out_pts[last]) != Ordering::Less
                {
                    continue;
                }
                let insert_at = if !full {
                    let pos = *found;
                    *found += 1;
                    full = *found == k;
                    pos
                } else {
                    last
                };
                out_pts[insert_at] = *pt;
                out_d2[insert_at] = d2;
                let mut cur = insert_at;
                while cur > 0
                    && (out_d2[cur] < out_d2[cur - 1]
                        || (out_d2[cur] == out_d2[cur - 1]
                            && cmp_candidate(
                                out_d2[cur],
                                &out_pts[cur],
                                out_d2[cur - 1],
                                &out_pts[cur - 1],
                            ) == Ordering::Less))
                {
                    out_pts.swap(cur, cur - 1);
                    out_d2.swap(cur, cur - 1);
                    cur -= 1;
                }
                if full {
                    worst_d2 = out_d2[last];
                    limit_f32 = worst_d2.min(max_d2_f32);
                }
            }
        };

        // O(1) bounding-envelope reject for out-of-range queries.
        if max_dist.is_finite() {
            let ex = (self.min_key[0] as f32 * BUCKET_SIZE - query[0])
                .max(0.0)
                .max(query[0] - (self.max_key[0] + 1) as f32 * BUCKET_SIZE) as f64;
            let ey = (self.min_key[1] as f32 * BUCKET_SIZE - query[1])
                .max(0.0)
                .max(query[1] - (self.max_key[1] + 1) as f32 * BUCKET_SIZE) as f64;
            let ez = (self.min_key[2] as f32 * BUCKET_SIZE - query[2])
                .max(0.0)
                .max(query[2] - (self.max_key[2] + 1) as f32 * BUCKET_SIZE) as f64;
            if ex * ex + ey * ey + ez * ez > max_d2_f64 {
                return 0;
            }
        }

        let qk = bucket_key(query[0], query[1], query[2]);
        if let Some(home) = self.get_bucket(qk) {
            consider_bucket(home, &mut found, out_pts, out_d2);
        }
        if qk[0] <= self.min_key[0]
            && qk[0] >= self.max_key[0]
            && qk[1] <= self.min_key[1]
            && qk[1] >= self.max_key[1]
            && qk[2] <= self.min_key[2]
            && qk[2] >= self.max_key[2]
        {
            return found;
        }

        let max_r_by_dist = if max_dist.is_finite() {
            ((max_dist * (INV_BUCKET_SIZE as f64)).floor() as i32)
                .saturating_add(1)
                .clamp(1, MAX_SHELL_RADIUS)
        } else {
            MAX_SHELL_RADIUS
        };

        let mut completed_by_shell = false;
        for r in 1..=max_r_by_dist {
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
                let mut cur_limit = if found == k {
                    (out_d2[k - 1] as f64).min(max_d2_f64)
                } else {
                    max_d2_f64
                };
                for bx in x0..=x1 {
                    let dx2 = axis_min_dist_sq(query[0], bx);
                    if (dx2 as f64) > cur_limit {
                        continue;
                    }
                    let on_x = (bx - qk[0]).abs() == r;
                    for by in y0..=y1 {
                        let dxy2 = dx2 + axis_min_dist_sq(query[1], by);
                        if (dxy2 as f64) > cur_limit {
                            continue;
                        }
                        let on_xy = on_x || (by - qk[1]).abs() == r;
                        if on_xy {
                            for bz in z0..=z1 {
                                let b_d2 = (dxy2 + axis_min_dist_sq(query[2], bz)) as f64;
                                if b_d2 > cur_limit {
                                    continue;
                                }
                                if let Some(vec) = self.get_bucket([bx, by, bz]) {
                                    consider_bucket(vec, &mut found, out_pts, out_d2);
                                    if found == k {
                                        cur_limit = (out_d2[k - 1] as f64).min(max_d2_f64);
                                    }
                                }
                            }
                        } else {
                            // Only the two Z faces (qk[2] - r, qk[2] + r) lie on shell `r`.
                            for bz in [qk[2] - r, qk[2] + r] {
                                if bz < z0 || bz > z1 {
                                    continue;
                                }
                                let b_d2 = (dxy2 + axis_min_dist_sq(query[2], bz)) as f64;
                                if b_d2 > cur_limit {
                                    continue;
                                }
                                if let Some(vec) = self.get_bucket([bx, by, bz]) {
                                    consider_bucket(vec, &mut found, out_pts, out_d2);
                                    if found == k {
                                        cur_limit = (out_d2[k - 1] as f64).min(max_d2_f64);
                                    }
                                }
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
                let mut visit_far = |key: [i32; 3], vec: &Bucket| {
                    if (key[0] - qk[0])
                        .abs()
                        .max((key[1] - qk[1]).abs())
                        .max((key[2] - qk[2]).abs())
                        <= max_r_by_dist
                    {
                        return;
                    }
                    let b_d2 = bucket_min_dist_sq(query, key) as f64;
                    if b_d2 > max_d2_f64 {
                        return;
                    }
                    if found == k && b_d2 > out_d2[k - 1] as f64 {
                        return;
                    }
                    consider_bucket(vec, &mut found, out_pts, out_d2);
                };
                for (&pk, vec) in &self.buckets {
                    visit_far(unpack_bucket_key(pk), vec);
                }
                for (&key, vec) in &self.overflow {
                    visit_far(key, vec);
                }
            }
        }

        found
    }

    #[allow(clippy::too_many_arguments)]
    fn nearest_search_small_k<'a>(
        &'a self,
        query: [f32; 3],
        k: usize,
        max_dist: f64,
        max_d2_f64: f64,
        max_d2_f32: f32,
        out_pts: &mut [LtSlamPoint],
        out_d2: &mut [f32],
    ) -> usize {
        let qx = query[0];
        let qy = query[1];
        let qz = query[2];
        let last = k - 1;
        let mut found = 0usize;
        let mut top_d2 = [f32::INFINITY; 8];
        let mut top_bkt: [Option<&Bucket>; 8] = [None; 8];
        let mut top_idx = [0usize; 8];

        #[inline(always)]
        fn push_candidate<'a>(
            bucket: &'a Bucket,
            idx: usize,
            d2: f32,
            k: usize,
            last: usize,
            max_d2_f64: f64,
            max_d2_f32: f32,
            found: &mut usize,
            full: &mut bool,
            worst_d2: &mut f32,
            limit_f32: &mut f32,
            top_d2: &mut [f32; 8],
            top_bkt: &mut [Option<&'a Bucket>; 8],
            top_idx: &mut [usize; 8],
        ) {
            if (d2 as f64) > max_d2_f64 {
                return;
            }
            if *full && d2 == *worst_d2 {
                let pt = &bucket.points[idx];
                let worst_pt = &top_bkt[last].unwrap().points[top_idx[last]];
                if cmp_candidate(d2, pt, *worst_d2, worst_pt) != Ordering::Less {
                    return;
                }
            }
            let insert_at = if !*full {
                let pos = *found;
                *found += 1;
                *full = *found == k;
                pos
            } else {
                last
            };
            top_d2[insert_at] = d2;
            top_bkt[insert_at] = Some(bucket);
            top_idx[insert_at] = idx;
            let mut cur = insert_at;
            while cur > 0 {
                let prev = cur - 1;
                let swap = if top_d2[cur] < top_d2[prev] {
                    true
                } else if top_d2[cur] == top_d2[prev] {
                    let cur_pt = &top_bkt[cur].unwrap().points[top_idx[cur]];
                    let prev_pt = &top_bkt[prev].unwrap().points[top_idx[prev]];
                    cmp_candidate(top_d2[cur], cur_pt, top_d2[prev], prev_pt) == Ordering::Less
                } else {
                    false
                };
                if !swap {
                    break;
                }
                top_d2.swap(cur, prev);
                top_bkt.swap(cur, prev);
                top_idx.swap(cur, prev);
                cur = prev;
            }
            if *full {
                *worst_d2 = top_d2[last];
                *limit_f32 = (*worst_d2).min(max_d2_f32);
            }
        }

        let consider_bucket = |bucket: &'a Bucket,
                               found: &mut usize,
                               top_d2: &mut [f32; 8],
                               top_bkt: &mut [Option<&'a Bucket>; 8],
                               top_idx: &mut [usize; 8]| {
            let mut full = *found == k;
            let mut worst_d2 = if full { top_d2[last] } else { f32::INFINITY };
            let mut limit_f32 = worst_d2.min(max_d2_f32);
            if aabb_min_dist_sq(query, bucket.min_xyz, bucket.max_xyz) > limit_f32 {
                return;
            }
            let coords = &bucket.coords;
            let chunks = coords.chunks_exact(4);
            let rem = chunks.remainder();
            let mut base = 0usize;
            for ch in chunks {
                let dx0 = ch[0][0] - qx;
                let dy0 = ch[0][1] - qy;
                let dz0 = ch[0][2] - qz;
                let d0 = dx0 * dx0 + dy0 * dy0 + dz0 * dz0;

                let dx1 = ch[1][0] - qx;
                let dy1 = ch[1][1] - qy;
                let dz1 = ch[1][2] - qz;
                let d1 = dx1 * dx1 + dy1 * dy1 + dz1 * dz1;

                let dx2 = ch[2][0] - qx;
                let dy2 = ch[2][1] - qy;
                let dz2 = ch[2][2] - qz;
                let d2 = dx2 * dx2 + dy2 * dy2 + dz2 * dz2;

                let dx3 = ch[3][0] - qx;
                let dy3 = ch[3][1] - qy;
                let dz3 = ch[3][2] - qz;
                let d3 = dx3 * dx3 + dy3 * dy3 + dz3 * dz3;

                if (d0 <= limit_f32) | (d1 <= limit_f32) | (d2 <= limit_f32) | (d3 <= limit_f32) {
                    if d0 <= limit_f32 {
                        push_candidate(
                            bucket, base, d0, k, last, max_d2_f64, max_d2_f32, found, &mut full,
                            &mut worst_d2, &mut limit_f32, top_d2, top_bkt, top_idx,
                        );
                    }
                    if d1 <= limit_f32 {
                        push_candidate(
                            bucket, base + 1, d1, k, last, max_d2_f64, max_d2_f32, found,
                            &mut full, &mut worst_d2, &mut limit_f32, top_d2, top_bkt, top_idx,
                        );
                    }
                    if d2 <= limit_f32 {
                        push_candidate(
                            bucket, base + 2, d2, k, last, max_d2_f64, max_d2_f32, found,
                            &mut full, &mut worst_d2, &mut limit_f32, top_d2, top_bkt, top_idx,
                        );
                    }
                    if d3 <= limit_f32 {
                        push_candidate(
                            bucket, base + 3, d3, k, last, max_d2_f64, max_d2_f32, found,
                            &mut full, &mut worst_d2, &mut limit_f32, top_d2, top_bkt, top_idx,
                        );
                    }
                }
                base += 4;
            }
            for (off, &[px, py, pz]) in rem.iter().enumerate() {
                let dx = px - qx;
                let dy = py - qy;
                let dz = pz - qz;
                let d2 = dx * dx + dy * dy + dz * dz;
                if d2 <= limit_f32 {
                    push_candidate(
                        bucket, base + off, d2, k, last, max_d2_f64, max_d2_f32, found, &mut full,
                        &mut worst_d2, &mut limit_f32, top_d2, top_bkt, top_idx,
                    );
                }
            }
        };

        // O(1) bounding-envelope reject for out-of-range queries.
        if max_dist.is_finite() {
            let ex = (self.min_key[0] as f32 * BUCKET_SIZE - qx)
                .max(0.0)
                .max(qx - (self.max_key[0] + 1) as f32 * BUCKET_SIZE) as f64;
            let ey = (self.min_key[1] as f32 * BUCKET_SIZE - qy)
                .max(0.0)
                .max(qy - (self.max_key[1] + 1) as f32 * BUCKET_SIZE) as f64;
            let ez = (self.min_key[2] as f32 * BUCKET_SIZE - qz)
                .max(0.0)
                .max(qz - (self.max_key[2] + 1) as f32 * BUCKET_SIZE) as f64;
            if ex * ex + ey * ey + ez * ez > max_d2_f64 {
                return 0;
            }
        }

        let qk = bucket_key(qx, qy, qz);
        if let Some(home) = self.get_bucket(qk) {
            consider_bucket(home, &mut found, &mut top_d2, &mut top_bkt, &mut top_idx);
        }

        let in_envelope = !(qk[0] <= self.min_key[0]
            && qk[0] >= self.max_key[0]
            && qk[1] <= self.min_key[1]
            && qk[1] >= self.max_key[1]
            && qk[2] <= self.min_key[2]
            && qk[2] >= self.max_key[2]);

        let mut handled_by_aabb = false;
        if in_envelope && found == k {
            let mut cur_limit = (top_d2[last] as f64).min(max_d2_f64);
            if cur_limit < 1.0 {
                // Exact 1-ring center-out fast path: sort each axis by distance to query face
                // so the closest face neighbor shrinks `cur_limit` first and prunes edges/corners.
                let r_bound = (cur_limit.sqrt() as f32) + 1.0e-4;
                let x0 = fast_floor_i32(qx - r_bound).max(self.min_key[0]);
                let x1 = fast_floor_i32(qx + r_bound).min(self.max_key[0]);
                let y0 = fast_floor_i32(qy - r_bound).max(self.min_key[1]);
                let y1 = fast_floor_i32(qy + r_bound).min(self.max_key[1]);
                let z0 = fast_floor_i32(qz - r_bound).max(self.min_key[2]);
                let z1 = fast_floor_i32(qz + r_bound).min(self.max_key[2]);
                if x0 <= x1 && y0 <= y1 && z0 <= z1 {
                    let order_axis = |q: f32, c: i32, lo: i32, hi: i32| -> ([(i32, f32); 3], usize) {
                        let mut arr = [(0i32, 0.0f32); 3];
                        let mut n = 0usize;
                        if c >= lo && c <= hi {
                            arr[n] = (c, 0.0);
                            n += 1;
                        }
                        let neg_ok = (c - 1) >= lo && (c - 1) <= hi;
                        let pos_ok = (c + 1) >= lo && (c + 1) <= hi;
                        if neg_ok && pos_ok {
                            let dn = axis_min_dist_sq(q, c - 1);
                            let dp = axis_min_dist_sq(q, c + 1);
                            if dn <= dp {
                                arr[n] = (c - 1, dn);
                                arr[n + 1] = (c + 1, dp);
                            } else {
                                arr[n] = (c + 1, dp);
                                arr[n + 1] = (c - 1, dn);
                            }
                            n += 2;
                        } else if neg_ok {
                            arr[n] = (c - 1, axis_min_dist_sq(q, c - 1));
                            n += 1;
                        } else if pos_ok {
                            arr[n] = (c + 1, axis_min_dist_sq(q, c + 1));
                            n += 1;
                        }
                        (arr, n)
                    };
                    let (xs, nx) = order_axis(qx, qk[0], x0, x1);
                    let (ys, ny) = order_axis(qy, qk[1], y0, y1);
                    let (zs, nz) = order_axis(qz, qk[2], z0, z1);
                    let all_packed = self.overflow.is_empty()
                        && (x0 as i64 + KEY_BIAS) >= 0
                        && (x1 as i64 + KEY_BIAS) < KEY_LIMIT
                        && (y0 as i64 + KEY_BIAS) >= 0
                        && (y1 as i64 + KEY_BIAS) < KEY_LIMIT
                        && (z0 as i64 + KEY_BIAS) >= 0
                        && (z1 as i64 + KEY_BIAS) < KEY_LIMIT;
                    if all_packed {
                        for &(bx, dx2) in &xs[..nx] {
                            if (dx2 as f64) > cur_limit {
                                break;
                            }
                            let pk_x = ((bx as i64 + KEY_BIAS) as u64) << 42;
                            for &(by, dy2) in &ys[..ny] {
                                let dxy2 = dx2 + dy2;
                                if (dxy2 as f64) > cur_limit {
                                    break;
                                }
                                let pk_xy = pk_x | (((by as i64 + KEY_BIAS) as u64) << 21);
                                for &(bz, dz2) in &zs[..nz] {
                                    if bx == qk[0] && by == qk[1] && bz == qk[2] {
                                        continue;
                                    }
                                    if ((dxy2 + dz2) as f64) > cur_limit {
                                        break;
                                    }
                                    let pk = pk_xy | ((bz as i64 + KEY_BIAS) as u64);
                                    if let Some(vec) = self.buckets.get(&pk) {
                                        consider_bucket(
                                            vec,
                                            &mut found,
                                            &mut top_d2,
                                            &mut top_bkt,
                                            &mut top_idx,
                                        );
                                        cur_limit = (top_d2[last] as f64).min(max_d2_f64);
                                    }
                                }
                            }
                        }
                    } else {
                        for &(bx, dx2) in &xs[..nx] {
                            if (dx2 as f64) > cur_limit {
                                break;
                            }
                            for &(by, dy2) in &ys[..ny] {
                                let dxy2 = dx2 + dy2;
                                if (dxy2 as f64) > cur_limit {
                                    break;
                                }
                                for &(bz, dz2) in &zs[..nz] {
                                    if bx == qk[0] && by == qk[1] && bz == qk[2] {
                                        continue;
                                    }
                                    if ((dxy2 + dz2) as f64) > cur_limit {
                                        break;
                                    }
                                    if let Some(vec) = self.get_bucket([bx, by, bz]) {
                                        consider_bucket(
                                            vec,
                                            &mut found,
                                            &mut top_d2,
                                            &mut top_bkt,
                                            &mut top_idx,
                                        );
                                        cur_limit = (top_d2[last] as f64).min(max_d2_f64);
                                    }
                                }
                            }
                        }
                    }
                }
                handled_by_aabb = true;
            }
        }

        if in_envelope && !handled_by_aabb {
            let max_r_by_dist = if max_dist.is_finite() {
                ((max_dist * (INV_BUCKET_SIZE as f64)).floor() as i32)
                    .saturating_add(1)
                    .clamp(1, MAX_SHELL_RADIUS)
            } else {
                MAX_SHELL_RADIUS
            };
            let mut completed_by_shell = false;
            for r in 1..=max_r_by_dist {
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
                if found == k && shell_min_d2 > top_d2[last] as f64 {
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
                    let mut cur_limit = if found == k {
                        (top_d2[last] as f64).min(max_d2_f64)
                    } else {
                        max_d2_f64
                    };
                    for bx in x0..=x1 {
                        let dx2 = axis_min_dist_sq(qx, bx);
                        if (dx2 as f64) > cur_limit {
                            continue;
                        }
                        let on_x = (bx - qk[0]).abs() == r;
                        for by in y0..=y1 {
                            let dxy2 = dx2 + axis_min_dist_sq(qy, by);
                            if (dxy2 as f64) > cur_limit {
                                continue;
                            }
                            let on_xy = on_x || (by - qk[1]).abs() == r;
                            if on_xy {
                                for bz in z0..=z1 {
                                    let b_d2 = (dxy2 + axis_min_dist_sq(qz, bz)) as f64;
                                    if b_d2 > cur_limit {
                                        continue;
                                    }
                                    if let Some(vec) = self.get_bucket([bx, by, bz]) {
                                        consider_bucket(
                                            vec,
                                            &mut found,
                                            &mut top_d2,
                                            &mut top_bkt,
                                            &mut top_idx,
                                        );
                                        if found == k {
                                            cur_limit = (top_d2[last] as f64).min(max_d2_f64);
                                        }
                                    }
                                }
                            } else {
                                for bz in [qk[2] - r, qk[2] + r] {
                                    if bz < z0 || bz > z1 {
                                        continue;
                                    }
                                    let b_d2 = (dxy2 + axis_min_dist_sq(qz, bz)) as f64;
                                    if b_d2 > cur_limit {
                                        continue;
                                    }
                                    if let Some(vec) = self.get_bucket([bx, by, bz]) {
                                        consider_bucket(
                                            vec,
                                            &mut found,
                                            &mut top_d2,
                                            &mut top_bkt,
                                            &mut top_idx,
                                        );
                                        if found == k {
                                            cur_limit = (top_d2[last] as f64).min(max_d2_f64);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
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
                    && (found < k || next_shell_min_d2 <= top_d2[last] as f64);
                if need_fallback {
                    let mut visit_far = |key: [i32; 3], vec: &'a Bucket| {
                        if (key[0] - qk[0])
                            .abs()
                            .max((key[1] - qk[1]).abs())
                            .max((key[2] - qk[2]).abs())
                            <= max_r_by_dist
                        {
                            return;
                        }
                        let b_d2 = bucket_min_dist_sq(query, key) as f64;
                        if b_d2 > max_d2_f64 {
                            return;
                        }
                        if found == k && b_d2 > top_d2[last] as f64 {
                            return;
                        }
                        consider_bucket(vec, &mut found, &mut top_d2, &mut top_bkt, &mut top_idx);
                    };
                    for (&pk, vec) in &self.buckets {
                        visit_far(unpack_bucket_key(pk), vec);
                    }
                    for (&key, vec) in &self.overflow {
                        visit_far(key, vec);
                    }
                }
            }
        }

        for i in 0..found {
            out_d2[i] = top_d2[i];
            out_pts[i] = top_bkt[i].unwrap().points[top_idx[i]];
        }
        found
    }

    /// Copies up to `out_buf.len()` live points into `out_buf` and returns `valid_num()`.
    pub fn snapshot_into(&self, out_buf: &mut [LtSlamPoint]) -> usize {
        let mut written = 0usize;
        for bucket in self.buckets.values().chain(self.overflow.values()) {
            for &pt in &bucket.points {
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
