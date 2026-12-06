//! Clean-room uniform 3D spatial grid point container for incremental LiDAR mapping.
//!
//! Stores map points in a Z-Y-X spatially ordered SoA flat arena indexed by an L1/L2-resident
//! dense cell grid (with automatic sparse hash overflow for unbounded dynamic growth),
//! `#![forbid(unsafe_code)]`, `std`-only, deterministic voxel-center downsampling, O(1) box
//! deletion, and nearest-face-first expanding-shell exact k-NN search with canonical
//! `(dist_sq, x, y, z)` tie-breaking.

#![forbid(unsafe_code)]

use std::cmp::Ordering;

use crate::deskew::LtSlamPoint;
use crate::ikd_map::FastHashMap;

const POINT_DELETE_EPS: f32 = 1.0e-6;
const EMPTY_BUCKET: u32 = u32::MAX;
const MAX_DENSE_CELLS: usize = 2_000_000;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtSlamIkdBox {
    pub vertex_min: [f32; 3],
    pub vertex_max: [f32; 3],
}

#[inline(always)]
fn bucket_size_for(ds: f32) -> f32 {
    // 0.5 and 1.0 are exact binary powers of 2 so cell bounds and scaling stay IEEE-754 exact.
    if ds <= 0.25 {
        0.5
    } else {
        1.0
    }
}

#[inline(always)]
fn is_finite_point(p: &LtSlamPoint) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

#[inline(always)]
fn bucket_key(x: f32, y: f32, z: f32, inv_bs: f32) -> [i32; 3] {
    [
        (x * inv_bs).floor() as i32,
        (y * inv_bs).floor() as i32,
        (z * inv_bs).floor() as i32,
    ]
}

#[inline(always)]
fn voxel_key_xyz(x: f32, y: f32, z: f32, ds: f32) -> [i32; 3] {
    [
        (x / ds).floor() as i32,
        (y / ds).floor() as i32,
        (z / ds).floor() as i32,
    ]
}

#[inline(always)]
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

#[inline(always)]
fn box_contains_xyz(b: &LtSlamIkdBox, x: f32, y: f32, z: f32) -> bool {
    x >= b.vertex_min[0]
        && x < b.vertex_max[0]
        && y >= b.vertex_min[1]
        && y < b.vertex_max[1]
        && z >= b.vertex_min[2]
        && z < b.vertex_max[2]
}

#[inline(always)]
fn axis_min_dist_sq(q: f32, cell: i32, bs: f32) -> f32 {
    let lo = cell as f32 * bs;
    let hi = lo + bs;
    let d = if q < lo {
        lo - q
    } else if q > hi {
        q - hi
    } else {
        0.0
    };
    d * d
}

#[inline(always)]
fn bucket_min_dist_sq(q: [f32; 3], key: [i32; 3], bs: f32) -> f32 {
    axis_min_dist_sq(q[0], key[0], bs)
        + axis_min_dist_sq(q[1], key[1], bs)
        + axis_min_dist_sq(q[2], key[2], bs)
}

#[inline(always)]
fn aabb_min_dist_sq(q: [f32; 3], lo: [f32; 3], hi: [f32; 3]) -> f32 {
    let dx = (lo[0] - q[0]).max(0.0).max(q[0] - hi[0]);
    let dy = (lo[1] - q[1]).max(0.0).max(q[1] - hi[1]);
    let dz = (lo[2] - q[2]).max(0.0).max(q[2] - hi[2]);
    dx * dx + dy * dy + dz * dz
}

#[derive(Clone, Copy)]
struct BucketMeta {
    key: [i32; 3],
    min_xyz: [f32; 3],
    max_xyz: [f32; 3],
    flat_start: u32,
    flat_len: u32,
    flat_cap: u32,
    extra_id: u32,
}

impl BucketMeta {
    #[inline]
    fn empty(key: [i32; 3]) -> Self {
        Self {
            key,
            min_xyz: [f32::INFINITY; 3],
            max_xyz: [f32::NEG_INFINITY; 3],
            flat_start: 0,
            flat_len: 0,
            flat_cap: 0,
            extra_id: EMPTY_BUCKET,
        }
    }

    #[inline(always)]
    fn expand(&mut self, x: f32, y: f32, z: f32) {
        if x < self.min_xyz[0] { self.min_xyz[0] = x; }
        if y < self.min_xyz[1] { self.min_xyz[1] = y; }
        if z < self.min_xyz[2] { self.min_xyz[2] = z; }
        if x > self.max_xyz[0] { self.max_xyz[0] = x; }
        if y > self.max_xyz[1] { self.max_xyz[1] = y; }
        if z > self.max_xyz[2] { self.max_xyz[2] = z; }
    }
}

#[derive(Default)]
struct ExtraBucket {
    xs: Vec<f32>,
    ys: Vec<f32>,
    zs: Vec<f32>,
    points: Vec<LtSlamPoint>,
}

impl ExtraBucket {
    #[inline(always)]
    fn push(&mut self, pt: LtSlamPoint) {
        self.xs.push(pt.x);
        self.ys.push(pt.y);
        self.zs.push(pt.z);
        self.points.push(pt);
    }

    #[inline(always)]
    fn swap_remove(&mut self, idx: usize) -> LtSlamPoint {
        self.xs.swap_remove(idx);
        self.ys.swap_remove(idx);
        self.zs.swap_remove(idx);
        self.points.swap_remove(idx)
    }

    #[inline(always)]
    fn clear(&mut self) {
        self.xs.clear();
        self.ys.clear();
        self.zs.clear();
        self.points.clear();
    }
}

/// Uniform spatial grid storing 3D LiDAR map points in a Z-Y-X SoA arena with L1/L2 lookup.
pub struct SpatialPointGrid {
    downsample_size: f32,
    bucket_size: f32,
    inv_bucket_size: f32,
    flat_x: Vec<f32>,
    flat_y: Vec<f32>,
    flat_z: Vec<f32>,
    flat_points: Vec<LtSlamPoint>,
    buckets: Vec<BucketMeta>,
    extras: Vec<ExtraBucket>,
    dense_min: [i32; 3],
    dense_dims: [usize; 3],
    dense_grid: Vec<u32>,
    overflow: FastHashMap<[i32; 3], u32>,
    valid_count: usize,
    min_key: [i32; 3],
    max_key: [i32; 3],
}

impl SpatialPointGrid {
    pub fn new(downsample_size: f32) -> Option<Self> {
        if !downsample_size.is_finite() || downsample_size <= 0.0 {
            return None;
        }
        let bs = bucket_size_for(downsample_size);
        Some(Self {
            downsample_size,
            bucket_size: bs,
            inv_bucket_size: 1.0 / bs,
            flat_x: Vec::new(),
            flat_y: Vec::new(),
            flat_z: Vec::new(),
            flat_points: Vec::new(),
            buckets: Vec::new(),
            extras: Vec::new(),
            dense_min: [0; 3],
            dense_dims: [0; 3],
            dense_grid: Vec::new(),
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
        if self.valid_count == 0 {
            let bs = bucket_size_for(downsample_size);
            self.bucket_size = bs;
            self.inv_bucket_size = 1.0 / bs;
        }
        true
    }

    pub fn reset(&mut self) {
        let bs = bucket_size_for(self.downsample_size);
        self.bucket_size = bs;
        self.inv_bucket_size = 1.0 / bs;
        self.flat_x.clear();
        self.flat_y.clear();
        self.flat_z.clear();
        self.flat_points.clear();
        self.buckets.clear();
        self.extras.clear();
        self.dense_min = [0; 3];
        self.dense_dims = [0; 3];
        self.dense_grid.clear();
        self.overflow.clear();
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

    #[inline(always)]
    fn dense_cell_index(&self, key: [i32; 3]) -> Option<usize> {
        let [dx, dy, dz] = self.dense_dims;
        if dx == 0 {
            return None;
        }
        let ix = (key[0] as i64) - (self.dense_min[0] as i64);
        let iy = (key[1] as i64) - (self.dense_min[1] as i64);
        let iz = (key[2] as i64) - (self.dense_min[2] as i64);
        if ix < 0 || iy < 0 || iz < 0 {
            return None;
        }
        let ix = ix as usize;
        let iy = iy as usize;
        let iz = iz as usize;
        if ix >= dx || iy >= dy || iz >= dz {
            return None;
        }
        Some((iz * dy + iy) * dx + ix)
    }

    #[inline(always)]
    fn lookup_bucket(&self, key: [i32; 3]) -> Option<usize> {
        if let Some(didx) = self.dense_cell_index(key) {
            let bid = self.dense_grid[didx];
            if bid != EMPTY_BUCKET {
                return Some(bid as usize);
            }
            return None;
        }
        if self.overflow.is_empty() {
            return None;
        }
        self.overflow.get(&key).map(|&bid| bid as usize)
    }

    #[inline]
    fn unlink_bucket(&mut self, key: [i32; 3]) {
        if let Some(didx) = self.dense_cell_index(key) {
            self.dense_grid[didx] = EMPTY_BUCKET;
        } else {
            self.overflow.remove(&key);
        }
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

    #[inline]
    fn bucket_len(&self, b: &BucketMeta) -> usize {
        let extra = if b.extra_id == EMPTY_BUCKET {
            0
        } else {
            self.extras[b.extra_id as usize].points.len()
        };
        (b.flat_len as usize) + extra
    }

    #[inline(always)]
    fn flat_swap_remove(&mut self, b: &mut BucketMeta, idx: usize) -> LtSlamPoint {
        let start = b.flat_start as usize;
        let slot = start + idx;
        let last = start + (b.flat_len as usize - 1);
        let removed = self.flat_points[slot];
        self.flat_x[slot] = self.flat_x[last];
        self.flat_y[slot] = self.flat_y[last];
        self.flat_z[slot] = self.flat_z[last];
        self.flat_points[slot] = self.flat_points[last];
        b.flat_len -= 1;
        removed
    }

    fn recompute_bucket_bounds(&mut self, bid: usize) {
        let b = self.buckets[bid];
        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        let start = b.flat_start as usize;
        let end = start + (b.flat_len as usize);
        for i in start..end {
            let x = self.flat_x[i];
            let y = self.flat_y[i];
            let z = self.flat_z[i];
            if x < lo[0] { lo[0] = x; }
            if y < lo[1] { lo[1] = y; }
            if z < lo[2] { lo[2] = z; }
            if x > hi[0] { hi[0] = x; }
            if y > hi[1] { hi[1] = y; }
            if z > hi[2] { hi[2] = z; }
        }
        if b.extra_id != EMPTY_BUCKET {
            let ex = &self.extras[b.extra_id as usize];
            for i in 0..ex.xs.len() {
                let x = ex.xs[i];
                let y = ex.ys[i];
                let z = ex.zs[i];
                if x < lo[0] { lo[0] = x; }
                if y < lo[1] { lo[1] = y; }
                if z < lo[2] { lo[2] = z; }
                if x > hi[0] { hi[0] = x; }
                if y > hi[1] { hi[1] = y; }
                if z > hi[2] { hi[2] = z; }
            }
        }
        self.buckets[bid].min_xyz = lo;
        self.buckets[bid].max_xyz = hi;
    }

    fn insert_raw(&mut self, pt: LtSlamPoint) {
        let key = bucket_key(pt.x, pt.y, pt.z, self.inv_bucket_size);
        self.expand_bounds(key);
        let bid = if let Some(existing) = self.lookup_bucket(key) {
            existing
        } else {
            let new_bid = self.buckets.len();
            self.buckets.push(BucketMeta::empty(key));
            if let Some(didx) = self.dense_cell_index(key) {
                self.dense_grid[didx] = new_bid as u32;
            } else {
                self.overflow.insert(key, new_bid as u32);
            }
            new_bid
        };
        let b = &mut self.buckets[bid];
        b.expand(pt.x, pt.y, pt.z);
        if b.flat_len < b.flat_cap {
            let slot = (b.flat_start + b.flat_len) as usize;
            b.flat_len += 1;
            self.flat_x[slot] = pt.x;
            self.flat_y[slot] = pt.y;
            self.flat_z[slot] = pt.z;
            self.flat_points[slot] = pt;
            self.valid_count += 1;
            return;
        }
        let eid = if b.extra_id == EMPTY_BUCKET {
            let id = self.extras.len() as u32;
            self.extras.push(ExtraBucket::default());
            b.extra_id = id;
            id as usize
        } else {
            b.extra_id as usize
        };
        self.extras[eid].push(pt);
        self.valid_count += 1;
    }

    /// Replaces all stored points with `points` (skipping non-finite entries).
    pub fn build(&mut self, points: &[LtSlamPoint]) {
        self.reset();
        if points.is_empty() {
            return;
        }
        let inv_bs = self.inv_bucket_size;
        let mut min_k = [i32::MAX; 3];
        let mut max_k = [i32::MIN; 3];
        let mut keys: Vec<[i32; 3]> = Vec::with_capacity(points.len());
        let mut finite_indices: Vec<u32> = Vec::with_capacity(points.len());
        for (i, pt) in points.iter().enumerate() {
            if !is_finite_point(pt) {
                continue;
            }
            let k = bucket_key(pt.x, pt.y, pt.z, inv_bs);
            if k[0] < min_k[0] { min_k[0] = k[0]; }
            if k[1] < min_k[1] { min_k[1] = k[1]; }
            if k[2] < min_k[2] { min_k[2] = k[2]; }
            if k[0] > max_k[0] { max_k[0] = k[0]; }
            if k[1] > max_k[1] { max_k[1] = k[1]; }
            if k[2] > max_k[2] { max_k[2] = k[2]; }
            keys.push(k);
            finite_indices.push(i as u32);
        }
        let finite_count = finite_indices.len();
        if finite_count == 0 {
            return;
        }
        self.min_key = min_k;
        self.max_key = max_k;
        self.valid_count = finite_count;

        let dx_i64 = (max_k[0] as i64) - (min_k[0] as i64) + 1;
        let dy_i64 = (max_k[1] as i64) - (min_k[1] as i64) + 1;
        let dz_i64 = (max_k[2] as i64) - (min_k[2] as i64) + 1;
        let dense_vol = dx_i64
            .checked_mul(dy_i64)
            .and_then(|xy| xy.checked_mul(dz_i64))
            .filter(|&v| v > 0 && (v as usize) <= MAX_DENSE_CELLS)
            .map(|v| v as usize);

        self.flat_x.resize(finite_count, 0.0);
        self.flat_y.resize(finite_count, 0.0);
        self.flat_z.resize(finite_count, 0.0);
        self.flat_points.resize(finite_count, LtSlamPoint::default());

        if let Some(vol) = dense_vol {
            let dx = dx_i64 as usize;
            let dy = dy_i64 as usize;
            let dz = dz_i64 as usize;
            self.dense_min = min_k;
            self.dense_dims = [dx, dy, dz];
            self.dense_grid.resize(vol, EMPTY_BUCKET);
            let mut cell_counts = vec![0u32; vol];
            let mut point_didx: Vec<u32> = Vec::with_capacity(finite_count);
            for k in &keys {
                let didx = ((k[2] - min_k[2]) as usize * dy + (k[1] - min_k[1]) as usize) * dx
                    + (k[0] - min_k[0]) as usize;
                cell_counts[didx] += 1;
                point_didx.push(didx as u32);
            }
            // Assign bucket IDs and flat arena offsets in Z-Y-X spatial order so adjacent X/Y
            // buckets and their SoA coordinates sit contiguously in L1/L2 cache lines.
            let mut non_empty = 0usize;
            for &c in &cell_counts {
                if c > 0 {
                    non_empty += 1;
                }
            }
            self.buckets.reserve(non_empty);
            let mut cursor = 0u32;
            let mut didx = 0usize;
            for iz in 0..dz {
                let kz = min_k[2] + iz as i32;
                for iy in 0..dy {
                    let ky = min_k[1] + iy as i32;
                    for ix in 0..dx {
                        let cnt = cell_counts[didx];
                        if cnt > 0 {
                            let bid = self.buckets.len() as u32;
                            self.dense_grid[didx] = bid;
                            let mut meta = BucketMeta::empty([min_k[0] + ix as i32, ky, kz]);
                            meta.flat_start = cursor;
                            meta.flat_cap = cnt;
                            self.buckets.push(meta);
                            cursor += cnt;
                        }
                        didx += 1;
                    }
                }
            }
            for (&pi, &cell_id) in finite_indices.iter().zip(point_didx.iter()) {
                let pt = points[pi as usize];
                let bid = self.dense_grid[cell_id as usize] as usize;
                let b = &mut self.buckets[bid];
                b.expand(pt.x, pt.y, pt.z);
                let slot = (b.flat_start + b.flat_len) as usize;
                b.flat_len += 1;
                self.flat_x[slot] = pt.x;
                self.flat_y[slot] = pt.y;
                self.flat_z[slot] = pt.z;
                self.flat_points[slot] = pt;
            }
            return;
        }

        let mut point_bids: Vec<u32> = Vec::with_capacity(finite_count);
        self.overflow.reserve(finite_count / 4);
        self.buckets.reserve(finite_count / 4);
        for (&pi, &k) in finite_indices.iter().zip(keys.iter()) {
            let pt = points[pi as usize];
            let bid = *self.overflow.entry(k).or_insert_with(|| {
                let id = self.buckets.len() as u32;
                self.buckets.push(BucketMeta::empty(k));
                id
            });
            let b = &mut self.buckets[bid as usize];
            b.expand(pt.x, pt.y, pt.z);
            b.flat_len += 1;
            point_bids.push(bid);
        }
        let mut cursor = 0u32;
        for b in &mut self.buckets {
            b.flat_start = cursor;
            b.flat_cap = b.flat_len;
            cursor += b.flat_len;
            b.flat_len = 0;
        }
        for (&pi, &bid) in finite_indices.iter().zip(point_bids.iter()) {
            let pt = points[pi as usize];
            let b = &mut self.buckets[bid as usize];
            let slot = (b.flat_start + b.flat_len) as usize;
            b.flat_len += 1;
            self.flat_x[slot] = pt.x;
            self.flat_y[slot] = pt.y;
            self.flat_z[slot] = pt.z;
            self.flat_points[slot] = pt;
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
        let inv_bs = self.inv_bucket_size;
        let eps = 1.0e-5_f32 * ds;
        let mut inserted = 0usize;
        for &pt in points {
            if !is_finite_point(&pt) {
                continue;
            }
            let vk = voxel_key_xyz(pt.x, pt.y, pt.z, ds);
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
                bmin[axis] = (lo * inv_bs).floor() as i32;
                bmax[axis] = (((hi - eps) * inv_bs).ceil() as i32 - 1).max(bmin[axis]);
            }

            let mut best = pt;
            let mut best_d2 = dist_sq_arr(&pt, vc);
            let mut removed = 0usize;
            for bz in bmin[2]..=bmax[2] {
                for by in bmin[1]..=bmax[1] {
                    for bx in bmin[0]..=bmax[0] {
                        let bkey = [bx, by, bz];
                        let Some(bid) = self.lookup_bucket(bkey) else {
                            continue;
                        };
                        let mut b = self.buckets[bid];
                        let start = b.flat_start as usize;
                        let mut idx = 0usize;
                        while idx < b.flat_len as usize {
                            let slot = start + idx;
                            if voxel_key_xyz(
                                self.flat_x[slot],
                                self.flat_y[slot],
                                self.flat_z[slot],
                                ds,
                            ) == vk
                            {
                                let existing = self.flat_swap_remove(&mut b, idx);
                                removed += 1;
                                let d2 = dist_sq_arr(&existing, vc);
                                if cmp_candidate(d2, &existing, best_d2, &best) == Ordering::Less {
                                    best = existing;
                                    best_d2 = d2;
                                }
                            } else {
                                idx += 1;
                            }
                        }
                        if b.extra_id != EMPTY_BUCKET {
                            let ex = &mut self.extras[b.extra_id as usize];
                            let mut eidx = 0usize;
                            while eidx < ex.points.len() {
                                if voxel_key_xyz(ex.xs[eidx], ex.ys[eidx], ex.zs[eidx], ds) == vk {
                                    let existing = ex.swap_remove(eidx);
                                    removed += 1;
                                    let d2 = dist_sq_arr(&existing, vc);
                                    if cmp_candidate(d2, &existing, best_d2, &best)
                                        == Ordering::Less
                                    {
                                        best = existing;
                                        best_d2 = d2;
                                    }
                                } else {
                                    eidx += 1;
                                }
                            }
                        }
                        self.buckets[bid] = b;
                        if self.bucket_len(&b) == 0 {
                            self.unlink_bucket(bkey);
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
        let inv_bs = self.inv_bucket_size;
        for &pt in points {
            if !is_finite_point(&pt) {
                continue;
            }
            let key = bucket_key(pt.x, pt.y, pt.z, inv_bs);
            let Some(bid) = self.lookup_bucket(key) else {
                continue;
            };
            let mut b = self.buckets[bid];
            let start = b.flat_start as usize;
            let len = b.flat_len as usize;
            let mut found = false;
            for idx in 0..len {
                let slot = start + idx;
                if (self.flat_x[slot] - pt.x).abs() <= POINT_DELETE_EPS
                    && (self.flat_y[slot] - pt.y).abs() <= POINT_DELETE_EPS
                    && (self.flat_z[slot] - pt.z).abs() <= POINT_DELETE_EPS
                {
                    let _ = self.flat_swap_remove(&mut b, idx);
                    found = true;
                    break;
                }
            }
            if !found && b.extra_id != EMPTY_BUCKET {
                let ex = &mut self.extras[b.extra_id as usize];
                if let Some(pos) = (0..ex.xs.len()).find(|&i| {
                    (ex.xs[i] - pt.x).abs() <= POINT_DELETE_EPS
                        && (ex.ys[i] - pt.y).abs() <= POINT_DELETE_EPS
                        && (ex.zs[i] - pt.z).abs() <= POINT_DELETE_EPS
                }) {
                    let _ = ex.swap_remove(pos);
                    found = true;
                }
            }
            if found {
                self.buckets[bid] = b;
                deleted += 1;
                self.valid_count -= 1;
                if self.bucket_len(&b) == 0 {
                    self.unlink_bucket(key);
                }
            }
        }
        deleted
    }

    pub fn delete_point_boxes(&mut self, boxes: &[LtSlamIkdBox]) -> usize {
        if boxes.is_empty() || self.valid_count == 0 {
            return 0;
        }
        let bs = self.bucket_size;
        let mut deleted = 0usize;
        for bid in 0..self.buckets.len() {
            let mut b = self.buckets[bid];
            let before = self.bucket_len(&b);
            if before == 0 {
                continue;
            }
            let bmin = [
                b.key[0] as f32 * bs,
                b.key[1] as f32 * bs,
                b.key[2] as f32 * bs,
            ];
            let bmax = [bmin[0] + bs, bmin[1] + bs, bmin[2] + bs];
            let mut any_overlap = false;
            let mut fully_enclosed = false;
            for bx in boxes {
                if bmax[0] <= bx.vertex_min[0]
                    || bmin[0] >= bx.vertex_max[0]
                    || bmax[1] <= bx.vertex_min[1]
                    || bmin[1] >= bx.vertex_max[1]
                    || bmax[2] <= bx.vertex_min[2]
                    || bmin[2] >= bx.vertex_max[2]
                {
                    continue;
                }
                any_overlap = true;
                if bmin[0] >= bx.vertex_min[0]
                    && bmax[0] <= bx.vertex_max[0]
                    && bmin[1] >= bx.vertex_min[1]
                    && bmax[1] <= bx.vertex_max[1]
                    && bmin[2] >= bx.vertex_min[2]
                    && bmax[2] <= bx.vertex_max[2]
                {
                    fully_enclosed = true;
                    break;
                }
            }
            if !any_overlap {
                continue;
            }
            if fully_enclosed {
                deleted += before;
                b.flat_len = 0;
                if b.extra_id != EMPTY_BUCKET {
                    self.extras[b.extra_id as usize].clear();
                }
                self.buckets[bid] = b;
                self.unlink_bucket(b.key);
                continue;
            }
            let start = b.flat_start as usize;
            let mut idx = 0usize;
            while idx < b.flat_len as usize {
                let slot = start + idx;
                let (x, y, z) = (self.flat_x[slot], self.flat_y[slot], self.flat_z[slot]);
                if boxes.iter().any(|bx| box_contains_xyz(bx, x, y, z)) {
                    let _ = self.flat_swap_remove(&mut b, idx);
                } else {
                    idx += 1;
                }
            }
            if b.extra_id != EMPTY_BUCKET {
                let ex = &mut self.extras[b.extra_id as usize];
                let mut eidx = 0usize;
                while eidx < ex.points.len() {
                    let (x, y, z) = (ex.xs[eidx], ex.ys[eidx], ex.zs[eidx]);
                    if boxes.iter().any(|bx| box_contains_xyz(bx, x, y, z)) {
                        let _ = ex.swap_remove(eidx);
                    } else {
                        eidx += 1;
                    }
                }
            }
            self.buckets[bid] = b;
            let after = self.bucket_len(&b);
            deleted += before - after;
            if after == 0 {
                self.unlink_bucket(b.key);
            } else if after != before {
                self.recompute_bucket_bounds(bid);
            }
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
        let inv_bs = self.inv_bucket_size;
        let mut lo = [0_i32; 3];
        let mut hi = [0_i32; 3];
        for axis in 0..3 {
            if bbox.vertex_min[axis] >= bbox.vertex_max[axis]
                || !bbox.vertex_min[axis].is_finite()
                || !bbox.vertex_max[axis].is_finite()
            {
                return;
            }
            lo[axis] = (bbox.vertex_min[axis] * inv_bs).floor() as i32;
            hi[axis] = (((bbox.vertex_max[axis] - 1.0e-6) * inv_bs).ceil() as i32 - 1)
                .max(lo[axis]);
        }
        for bz in lo[2]..=hi[2] {
            for by in lo[1]..=hi[1] {
                for bx in lo[0]..=hi[0] {
                    if let Some(bid) = self.lookup_bucket([bx, by, bz]) {
                        let b = &self.buckets[bid];
                        let start = b.flat_start as usize;
                        let end = start + (b.flat_len as usize);
                        for slot in start..end {
                            if box_contains_xyz(
                                bbox,
                                self.flat_x[slot],
                                self.flat_y[slot],
                                self.flat_z[slot],
                            ) {
                                out.push(self.flat_points[slot]);
                            }
                        }
                        if b.extra_id != EMPTY_BUCKET {
                            let ex = &self.extras[b.extra_id as usize];
                            for i in 0..ex.xs.len() {
                                if box_contains_xyz(bbox, ex.xs[i], ex.ys[i], ex.zs[i]) {
                                    out.push(ex.points[i]);
                                }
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
        let bs = self.bucket_size;
        let inv_bs = self.inv_bucket_size;

        let flat_x = self.flat_x.as_slice();
        let flat_y = self.flat_y.as_slice();
        let flat_z = self.flat_z.as_slice();
        let flat_points = self.flat_points.as_slice();
        let extras = self.extras.as_slice();
        let buckets = self.buckets.as_slice();

        let scan_soa = |xs: &[f32],
                        ys: &[f32],
                        zs: &[f32],
                        pts: &[LtSlamPoint],
                        found: &mut usize,
                        out_pts: &mut [LtSlamPoint],
                        out_d2: &mut [f32]| {
            let last = k - 1;
            let mut full = *found == k;
            let mut worst_d2 = if full { out_d2[last] } else { f32::INFINITY };
            let mut limit_f32 = worst_d2.min(max_d2_f32);
            let n = xs.len();
            for idx in 0..n {
                let dx = xs[idx] - qx;
                let dy = ys[idx] - qy;
                let dz = zs[idx] - qz;
                let d2 = dx * dx + dy * dy + dz * dz;
                if d2 > limit_f32 {
                    continue;
                }
                if (d2 as f64) > max_d2_f64 {
                    continue;
                }
                let pt = &pts[idx];
                if full
                    && d2 == worst_d2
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

        let consider_bucket = |bid: usize,
                               found: &mut usize,
                               out_pts: &mut [LtSlamPoint],
                               out_d2: &mut [f32]| {
            let b = &buckets[bid];
            let limit_f32 = if *found == k {
                out_d2[k - 1].min(max_d2_f32)
            } else {
                max_d2_f32
            };
            if aabb_min_dist_sq(query, b.min_xyz, b.max_xyz) > limit_f32 {
                return;
            }
            if b.flat_len > 0 {
                let s = b.flat_start as usize;
                let e = s + (b.flat_len as usize);
                scan_soa(
                    &flat_x[s..e],
                    &flat_y[s..e],
                    &flat_z[s..e],
                    &flat_points[s..e],
                    found,
                    out_pts,
                    out_d2,
                );
            }
            if b.extra_id != EMPTY_BUCKET {
                let ex = &extras[b.extra_id as usize];
                if !ex.xs.is_empty() {
                    scan_soa(&ex.xs, &ex.ys, &ex.zs, &ex.points, found, out_pts, out_d2);
                }
            }
        };

        let qk = bucket_key(qx, qy, qz, inv_bs);
        let max_shell = if bs <= 0.5 { 8_i32 } else { 4_i32 };
        let max_r_by_dist = if max_dist.is_finite() {
            (max_dist / bs as f64).ceil().min(max_shell as f64) as i32
        } else {
            max_shell
        };

        let dense_only = self.dense_dims[0] > 0 && self.overflow.is_empty();
        let [dmx, dmy, dmz] = self.dense_min;
        let [ddx, ddy, ddz] = self.dense_dims;
        let dense_grid = self.dense_grid.as_slice();
        let plane_xy = ddx * ddy;

        // Seed shell r = 0 directly first, then visit the 3 closest face-adjacent cells of r = 1
        // ordered by distance to cell faces so `cur_limit` tightens before scanning far corners.
        if let Some(bid0) = self.lookup_bucket(qk) {
            consider_bucket(bid0, &mut found, out_pts, out_d2);
        }
        let mut completed_by_shell = qk[0] <= self.min_key[0]
            && qk[0] >= self.max_key[0]
            && qk[1] <= self.min_key[1]
            && qk[1] >= self.max_key[1]
            && qk[2] <= self.min_key[2]
            && qk[2] >= self.max_key[2];

        let mut probed_faces: [[i32; 3]; 3] = [[i32::MIN; 3]; 3];
        let mut probed_face_cnt = 0usize;
        if !completed_by_shell && max_r_by_dist >= 1 {
            let fx_lo = qx - (qk[0] as f32 * bs);
            let fy_lo = qy - (qk[1] as f32 * bs);
            let fz_lo = qz - (qk[2] as f32 * bs);
            let (sx, dx_f) = if fx_lo < 0.5 * bs {
                (-1, fx_lo)
            } else {
                (1, bs - fx_lo)
            };
            let (sy, dy_f) = if fy_lo < 0.5 * bs {
                (-1, fy_lo)
            } else {
                (1, bs - fy_lo)
            };
            let (sz, dz_f) = if fz_lo < 0.5 * bs {
                (-1, fz_lo)
            } else {
                (1, bs - fz_lo)
            };
            let mut faces = [
                (dx_f * dx_f, [qk[0] + sx, qk[1], qk[2]]),
                (dy_f * dy_f, [qk[0], qk[1] + sy, qk[2]]),
                (dz_f * dz_f, [qk[0], qk[1], qk[2] + sz]),
            ];
            if faces[0].0 > faces[1].0 {
                faces.swap(0, 1);
            }
            if faces[1].0 > faces[2].0 {
                faces.swap(1, 2);
            }
            if faces[0].0 > faces[1].0 {
                faces.swap(0, 1);
            }
            let mut cur_limit = if found == k {
                (out_d2[k - 1] as f64).min(max_d2_f64)
            } else {
                max_d2_f64
            };
            for &(fd2, fkey) in &faces {
                if (fd2 as f64) > cur_limit {
                    break;
                }
                probed_faces[probed_face_cnt] = fkey;
                probed_face_cnt += 1;
                if let Some(bid) = self.lookup_bucket(fkey) {
                    consider_bucket(bid, &mut found, out_pts, out_d2);
                    if found == k {
                        cur_limit = (out_d2[k - 1] as f64).min(max_d2_f64);
                    }
                }
            }
        }

        if !completed_by_shell {
            for r in 1..=max_r_by_dist {
                let shell_min_d2 = if r <= 1 {
                    0.0_f64
                } else {
                    let s = (r - 1) as f64 * bs as f64;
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
                    let skip_probed = r == 1 && probed_face_cnt > 0;
                    if dense_only {
                        let cx0 = x0.max(dmx);
                        let cx1 = x1.min(dmx + ddx as i32 - 1);
                        let cy0 = y0.max(dmy);
                        let cy1 = y1.min(dmy + ddy as i32 - 1);
                        let cz0 = z0.max(dmz);
                        let cz1 = z1.min(dmz + ddz as i32 - 1);
                        if cx0 <= cx1 && cy0 <= cy1 && cz0 <= cz1 {
                            for bz in cz0..=cz1 {
                                let dz2 = axis_min_dist_sq(qz, bz, bs);
                                if (dz2 as f64) > cur_limit {
                                    continue;
                                }
                                let z_off = ((bz - dmz) as usize) * plane_xy;
                                let on_z = (bz - qk[2]).abs() == r;
                                for by in cy0..=cy1 {
                                    let dzy2 = dz2 + axis_min_dist_sq(qy, by, bs);
                                    if (dzy2 as f64) > cur_limit {
                                        continue;
                                    }
                                    let row_off = z_off + ((by - dmy) as usize) * ddx;
                                    let on_zy = on_z || (by - qk[1]).abs() == r;
                                    if on_zy {
                                        for bx in cx0..=cx1 {
                                            let b_d2 = (dzy2 + axis_min_dist_sq(qx, bx, bs)) as f64;
                                            if b_d2 > cur_limit {
                                                continue;
                                            }
                                            if skip_probed
                                                && probed_faces[..probed_face_cnt]
                                                    .contains(&[bx, by, bz])
                                            {
                                                continue;
                                            }
                                            let bid = dense_grid[row_off + (bx - dmx) as usize];
                                            if bid != EMPTY_BUCKET {
                                                consider_bucket(
                                                    bid as usize,
                                                    &mut found,
                                                    out_pts,
                                                    out_d2,
                                                );
                                                if found == k {
                                                    cur_limit =
                                                        (out_d2[k - 1] as f64).min(max_d2_f64);
                                                }
                                            }
                                        }
                                    } else {
                                        let x_faces = [qk[0] - r, qk[0] + r];
                                        for &bx in &x_faces {
                                            if bx < cx0 || bx > cx1 {
                                                continue;
                                            }
                                            let b_d2 = (dzy2 + axis_min_dist_sq(qx, bx, bs)) as f64;
                                            if b_d2 > cur_limit {
                                                continue;
                                            }
                                            if skip_probed
                                                && probed_faces[..probed_face_cnt]
                                                    .contains(&[bx, by, bz])
                                            {
                                                continue;
                                            }
                                            let bid = dense_grid[row_off + (bx - dmx) as usize];
                                            if bid != EMPTY_BUCKET {
                                                consider_bucket(
                                                    bid as usize,
                                                    &mut found,
                                                    out_pts,
                                                    out_d2,
                                                );
                                                if found == k {
                                                    cur_limit =
                                                        (out_d2[k - 1] as f64).min(max_d2_f64);
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    } else {
                        for bz in z0..=z1 {
                            let dz2 = axis_min_dist_sq(qz, bz, bs);
                            if (dz2 as f64) > cur_limit {
                                continue;
                            }
                            let on_z = (bz - qk[2]).abs() == r;
                            for by in y0..=y1 {
                                let dzy2 = dz2 + axis_min_dist_sq(qy, by, bs);
                                if (dzy2 as f64) > cur_limit {
                                    continue;
                                }
                                let on_zy = on_z || (by - qk[1]).abs() == r;
                                if on_zy {
                                    for bx in x0..=x1 {
                                        let b_d2 = (dzy2 + axis_min_dist_sq(qx, bx, bs)) as f64;
                                        if b_d2 > cur_limit {
                                            continue;
                                        }
                                        let key = [bx, by, bz];
                                        if skip_probed
                                            && probed_faces[..probed_face_cnt].contains(&key)
                                        {
                                            continue;
                                        }
                                        if let Some(bid) = self.lookup_bucket(key) {
                                            consider_bucket(bid, &mut found, out_pts, out_d2);
                                            if found == k {
                                                cur_limit = (out_d2[k - 1] as f64).min(max_d2_f64);
                                            }
                                        }
                                    }
                                } else {
                                    let x_faces = [qk[0] - r, qk[0] + r];
                                    for &bx in &x_faces {
                                        if bx < x0 || bx > x1 {
                                            continue;
                                        }
                                        let b_d2 = (dzy2 + axis_min_dist_sq(qx, bx, bs)) as f64;
                                        if b_d2 > cur_limit {
                                            continue;
                                        }
                                        let key = [bx, by, bz];
                                        if skip_probed
                                            && probed_faces[..probed_face_cnt].contains(&key)
                                        {
                                            continue;
                                        }
                                        if let Some(bid) = self.lookup_bucket(key) {
                                            consider_bucket(bid, &mut found, out_pts, out_d2);
                                            if found == k {
                                                cur_limit = (out_d2[k - 1] as f64).min(max_d2_f64);
                                            }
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
        }

        if !completed_by_shell {
            let next_shell_min_d2 = (max_r_by_dist as f64 * bs as f64).powi(2);
            let need_fallback = next_shell_min_d2 <= max_d2_f64
                && (found < k || next_shell_min_d2 <= out_d2[k - 1] as f64);
            if need_fallback {
                for (bid, b) in buckets.iter().enumerate() {
                    if b.flat_len == 0
                        && (b.extra_id == EMPTY_BUCKET
                            || extras[b.extra_id as usize].points.is_empty())
                    {
                        continue;
                    }
                    let key = b.key;
                    if (key[0] - qk[0])
                        .abs()
                        .max((key[1] - qk[1]).abs())
                        .max((key[2] - qk[2]).abs())
                        <= max_r_by_dist
                    {
                        continue;
                    }
                    let b_d2 = bucket_min_dist_sq(query, key, bs) as f64;
                    if b_d2 > max_d2_f64 {
                        continue;
                    }
                    if found == k && b_d2 > out_d2[k - 1] as f64 {
                        continue;
                    }
                    consider_bucket(bid, &mut found, out_pts, out_d2);
                }
            }
        }

        found
    }

    /// Copies up to `out_buf.len()` live points into `out_buf` and returns `valid_num()`.
    pub fn snapshot_into(&self, out_buf: &mut [LtSlamPoint]) -> usize {
        let mut written = 0usize;
        for b in &self.buckets {
            if b.flat_len > 0 {
                let s = b.flat_start as usize;
                let e = s + (b.flat_len as usize);
                for &pt in &self.flat_points[s..e] {
                    if written < out_buf.len() {
                        out_buf[written] = pt;
                        written += 1;
                    } else {
                        return self.valid_count;
                    }
                }
            }
            if b.extra_id != EMPTY_BUCKET {
                for &pt in &self.extras[b.extra_id as usize].points {
                    if written < out_buf.len() {
                        out_buf[written] = pt;
                        written += 1;
                    } else {
                        return self.valid_count;
                    }
                }
            }
        }
        self.valid_count
    }
}
