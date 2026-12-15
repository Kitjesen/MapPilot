#![forbid(unsafe_code)]

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::common::{
    fast_map_with_capacity, fast_set_with_capacity, FastHashMap, LtMapBounds, LtMapPointXyz,
    MapError, MapResult,
};

pub const LT_MAP_EDIT_UNKNOWN: u32 = 0;
pub const LT_MAP_EDIT_DELETE_INSIDE: u32 = 1;
pub const LT_MAP_EDIT_KEEP_INSIDE: u32 = 2;
pub const LT_MAP_EDIT_VOXEL: u32 = 3;
pub const LT_MAP_EDIT_STATISTICAL: u32 = 4;
pub const LT_MAP_EDIT_RADIUS: u32 = 5;
pub const LT_MAP_EDIT_CLUSTERS: u32 = 6;
pub const LT_MAP_EDIT_PLANE_CROP: u32 = 7;
pub const LT_MAP_EDIT_ADD_PLANE: u32 = 8;

pub const LT_MAP_EDIT_AXIS_X: u32 = 0;
pub const LT_MAP_EDIT_AXIS_Y: u32 = 1;
pub const LT_MAP_EDIT_AXIS_Z: u32 = 2;
pub const LT_MAP_EDIT_AXIS_INVALID: u32 = 255;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapEditOperation {
    pub kind: u32,
    pub axis: u32,
    pub bounds: LtMapBounds,
    pub voxel_size: f64,
    pub neighbors: i32,
    pub min_points: i32,
    pub min_cluster_points: i32,
    pub _pad: i32,
    pub std_ratio: f64,
    pub radius: f64,
    pub distance_threshold: f64,
    pub margin: f64,
    pub offset: f64,
    pub spacing: f64,
}

impl Default for LtMapEditOperation {
    fn default() -> Self {
        Self {
            kind: LT_MAP_EDIT_UNKNOWN,
            axis: LT_MAP_EDIT_AXIS_Z,
            bounds: LtMapBounds::default(),
            voxel_size: 0.1,
            neighbors: 20,
            min_points: 12,
            min_cluster_points: 100,
            _pad: 0,
            std_ratio: 1.5,
            radius: 0.2,
            distance_threshold: 0.05,
            margin: 0.5,
            offset: 0.0,
            spacing: 0.05,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct EditResult {
    pub selected: Vec<usize>,
    pub appended: Vec<LtMapPointXyz>,
}

struct PointStore<'a> {
    base: &'a [LtMapPointXyz],
    appended: Vec<LtMapPointXyz>,
}

impl<'a> PointStore<'a> {
    #[inline]
    fn len(&self) -> usize {
        self.base.len() + self.appended.len()
    }

    #[inline]
    fn get(&self, idx: usize) -> LtMapPointXyz {
        if idx < self.base.len() {
            self.base[idx]
        } else {
            self.appended[idx - self.base.len()]
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct OrderedF64(f64);

impl PartialEq for OrderedF64 {
    fn eq(&self, other: &Self) -> bool {
        self.0.to_bits() == other.0.to_bits()
    }
}

impl Eq for OrderedF64 {}

impl PartialOrd for OrderedF64 {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for OrderedF64 {
    fn cmp(&self, other: &Self) -> Ordering {
        self.0.total_cmp(&other.0)
    }
}

#[inline]
fn dist_sq(a: [f64; 3], b: [f64; 3]) -> f64 {
    let x = a[0] - b[0];
    let y = a[1] - b[1];
    let z = a[2] - b[2];
    x * x + y * y + z * z
}

#[inline]
fn cmp_coord(left: f64, a: usize, right: f64, b: usize) -> Ordering {
    if left < right {
        Ordering::Less
    } else if left > right {
        Ordering::Greater
    } else if left == right {
        a.cmp(&b)
    } else {
        left.total_cmp(&right).then_with(|| a.cmp(&b))
    }
}

/// Balanced pure-Rust 3D KD-tree over the currently selected subset of points.
struct PointIndex {
    query_xyz: Vec<[f64; 3]>,
    node_xyz: Vec<[f64; 3]>,
    node_sel_idx: Vec<usize>,
    node_axis: Vec<u8>,
}

impl PointIndex {
    fn build(points: &PointStore<'_>, selected: &[usize]) -> Self {
        let n = selected.len();
        let mut query_xyz = Vec::with_capacity(n);
        for &idx in selected {
            let p = points.get(idx);
            query_xyz.push([p.x as f64, p.y as f64, p.z as f64]);
        }
        let mut order: Vec<usize> = (0..n).collect();
        let mut axis = vec![0u8; n];
        Self::build_range(&query_xyz, &mut order, &mut axis, 0, n);

        let mut node_xyz = Vec::with_capacity(n);
        for &sel_idx in &order {
            node_xyz.push(query_xyz[sel_idx]);
        }

        Self {
            query_xyz,
            node_xyz,
            node_sel_idx: order,
            node_axis: axis,
        }
    }

    fn build_range(
        query_xyz: &[[f64; 3]],
        order: &mut [usize],
        axis_out: &mut [u8],
        first: usize,
        last: usize,
    ) {
        if first == last {
            return;
        }
        let middle = first + (last - first) / 2;
        let p0 = query_xyz[order[first]];
        let mut minimum = p0;
        let mut maximum = p0;
        for &idx in &order[first + 1..last] {
            let p = query_xyz[idx];
            for a in 0..3 {
                if p[a] < minimum[a] {
                    minimum[a] = p[a];
                }
                if p[a] > maximum[a] {
                    maximum[a] = p[a];
                }
            }
        }
        let mut split_axis = 0usize;
        for candidate in 1..3 {
            if maximum[candidate] - minimum[candidate]
                > maximum[split_axis] - minimum[split_axis]
            {
                split_axis = candidate;
            }
        }
        axis_out[middle] = split_axis as u8;
        let rel_mid = middle - first;
        order[first..last].select_nth_unstable_by(rel_mid, |&a, &b| {
            cmp_coord(query_xyz[a][split_axis], a, query_xyz[b][split_axis], b)
        });
        Self::build_range(query_xyz, order, axis_out, first, middle);
        Self::build_range(query_xyz, order, axis_out, middle + 1, last);
    }

    fn mean_distance(&self, query: usize, count: usize, heap: &mut BinaryHeap<OrderedF64>) -> f64 {
        heap.clear();
        let q = self.query_xyz[query];
        self.nearest_rec(query, q, count, 0, self.node_sel_idx.len(), heap);
        let size = heap.len();
        if size == 0 {
            return 0.0;
        }
        let mut sum = 0.0;
        while let Some(OrderedF64(d2)) = heap.pop() {
            sum += d2.sqrt();
        }
        sum / (size as f64)
    }

    fn nearest_rec(
        &self,
        query: usize,
        q: [f64; 3],
        count: usize,
        first: usize,
        last: usize,
        found: &mut BinaryHeap<OrderedF64>,
    ) {
        if first == last {
            return;
        }
        let middle = first + (last - first) / 2;
        let index = self.node_sel_idx[middle];
        let point = self.node_xyz[middle];
        if index != query {
            let d2 = dist_sq(q, point);
            if found.len() < count {
                found.push(OrderedF64(d2));
            } else if let Some(&OrderedF64(top)) = found.peek() {
                if d2 < top {
                    found.pop();
                    found.push(OrderedF64(d2));
                }
            }
        }
        let ax = self.node_axis[middle] as usize;
        let delta = q[ax] - point[ax];
        let go_left = delta < 0.0;
        let (near_lo, near_hi, far_lo, far_hi) = if go_left {
            (first, middle, middle + 1, last)
        } else {
            (middle + 1, last, first, middle)
        };
        self.nearest_rec(query, q, count, near_lo, near_hi, found);
        let need_far = found.len() < count
            || found
                .peek()
                .map_or(true, |&OrderedF64(top)| delta * delta < top);
        if need_far {
            self.nearest_rec(query, q, count, far_lo, far_hi, found);
        }
    }

    fn count_within_radius(&self, query: usize, radius: f64, limit: usize) -> usize {
        let mut count = 0usize;
        let q = self.query_xyz[query];
        self.radius_count_rec(q, radius * radius, limit, 0, self.node_sel_idx.len(), &mut count);
        count
    }

    fn radius_count_rec(
        &self,
        q: [f64; 3],
        radius_sq: f64,
        limit: usize,
        first: usize,
        last: usize,
        count: &mut usize,
    ) {
        if first == last || *count >= limit {
            return;
        }
        let middle = first + (last - first) / 2;
        let point = self.node_xyz[middle];
        if dist_sq(q, point) <= radius_sq {
            *count += 1;
            if *count >= limit {
                return;
            }
        }
        let ax = self.node_axis[middle] as usize;
        let delta = q[ax] - point[ax];
        let go_left = delta < 0.0;
        let (near_lo, near_hi, far_lo, far_hi) = if go_left {
            (first, middle, middle + 1, last)
        } else {
            (middle + 1, last, first, middle)
        };
        self.radius_count_rec(q, radius_sq, limit, near_lo, near_hi, count);
        if *count < limit && delta * delta <= radius_sq {
            self.radius_count_rec(q, radius_sq, limit, far_lo, far_hi, count);
        }
    }

    fn within_radius_into(&self, query: usize, radius: f64, out: &mut Vec<usize>) {
        out.clear();
        let q = self.query_xyz[query];
        self.radius_collect_rec(q, radius * radius, 0, self.node_sel_idx.len(), out);
    }

    fn radius_collect_rec(
        &self,
        q: [f64; 3],
        radius_sq: f64,
        first: usize,
        last: usize,
        found: &mut Vec<usize>,
    ) {
        if first == last {
            return;
        }
        let middle = first + (last - first) / 2;
        let index = self.node_sel_idx[middle];
        let point = self.node_xyz[middle];
        if dist_sq(q, point) <= radius_sq {
            found.push(index);
        }
        let ax = self.node_axis[middle] as usize;
        let delta = q[ax] - point[ax];
        let go_left = delta < 0.0;
        let (near_lo, near_hi, far_lo, far_hi) = if go_left {
            (first, middle, middle + 1, last)
        } else {
            (middle + 1, last, first, middle)
        };
        self.radius_collect_rec(q, radius_sq, near_lo, near_hi, found);
        if delta * delta <= radius_sq {
            self.radius_collect_rec(q, radius_sq, far_lo, far_hi, found);
        }
    }
}

/// Standard MT19937 PRNG for deterministic, platform-independent RANSAC sampling.
struct Mt19937 {
    state: [u32; 624],
    index: usize,
}

impl Mt19937 {
    fn new(seed: u32) -> Self {
        let mut state = [0u32; 624];
        state[0] = seed;
        for i in 1..624 {
            let prev = state[i - 1];
            state[i] = 1_812_433_253_u32
                .wrapping_mul(prev ^ (prev >> 30))
                .wrapping_add(i as u32);
        }
        Self { state, index: 624 }
    }

    fn twist(&mut self) {
        const N: usize = 624;
        const M: usize = 397;
        const MATRIX_A: u32 = 0x9908_b0df;
        const UPPER_MASK: u32 = 0x8000_0000;
        const LOWER_MASK: u32 = 0x7fff_ffff;
        for i in 0..N {
            let y = (self.state[i] & UPPER_MASK) | (self.state[(i + 1) % N] & LOWER_MASK);
            let mut x = self.state[(i + M) % N] ^ (y >> 1);
            if (y & 1) != 0 {
                x ^= MATRIX_A;
            }
            self.state[i] = x;
        }
        self.index = 0;
    }

    #[inline]
    fn next_u32(&mut self) -> u32 {
        if self.index >= 624 {
            self.twist();
        }
        let mut y = self.state[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^= y >> 18;
        y
    }

    #[inline]
    fn next_u64(&mut self) -> u64 {
        let lo = self.next_u32() as u64;
        let hi = self.next_u32() as u64;
        (hi << 32) | lo
    }

    /// Unbiased uniform integer in `0..=max`.
    #[inline]
    fn gen_range_inclusive(&mut self, max: usize) -> usize {
        if max == 0 {
            return 0;
        }
        let bound = (max as u64).wrapping_add(1);
        if bound == 0 {
            return self.next_u64() as usize;
        }
        let threshold = bound.wrapping_neg() % bound;
        loop {
            let r = if bound <= (u32::MAX as u64) + 1 {
                self.next_u32() as u64
            } else {
                self.next_u64()
            };
            if bound <= (u32::MAX as u64) + 1 {
                let lim32 = ((u32::MAX as u64) + 1) - (((u32::MAX as u64) + 1) % bound);
                if r < lim32 {
                    return (r % bound) as usize;
                }
            } else if r >= threshold {
                return (r % bound) as usize;
            }
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Plane {
    x: f64,
    y: f64,
    z: f64,
    offset: f64,
}

impl Plane {
    fn fit(a: LtMapPointXyz, b: LtMapPointXyz, c: LtMapPointXyz) -> Option<Self> {
        let ux = b.x as f64 - a.x as f64;
        let uy = b.y as f64 - a.y as f64;
        let uz = b.z as f64 - a.z as f64;
        let vx = c.x as f64 - a.x as f64;
        let vy = c.y as f64 - a.y as f64;
        let vz = c.z as f64 - a.z as f64;
        let nx = uy * vz - uz * vy;
        let ny = uz * vx - ux * vz;
        let nz = ux * vy - uy * vx;
        let norm = (nx * nx + ny * ny + nz * nz).sqrt();
        if norm <= 1e-12 {
            return None;
        }
        let x = nx / norm;
        let y = ny / norm;
        let z = nz / norm;
        let offset = -(x * a.x as f64 + y * a.y as f64 + z * a.z as f64);
        Some(Self { x, y, z, offset })
    }

    #[inline]
    fn contains(&self, p: LtMapPointXyz, threshold: f64) -> bool {
        (self.x * p.x as f64 + self.y * p.y as f64 + self.z * p.z as f64 + self.offset).abs()
            <= threshold
    }
}

#[inline]
fn is_positive(v: f64) -> bool {
    v.is_finite() && v > 0.0
}

fn op_name(kind: u32) -> &'static str {
    match kind {
        LT_MAP_EDIT_DELETE_INSIDE => "delete_inside",
        LT_MAP_EDIT_KEEP_INSIDE => "keep_inside",
        LT_MAP_EDIT_VOXEL => "voxel",
        LT_MAP_EDIT_STATISTICAL => "statistical",
        LT_MAP_EDIT_RADIUS => "radius",
        LT_MAP_EDIT_CLUSTERS => "clusters",
        LT_MAP_EDIT_PLANE_CROP => "plane_crop",
        LT_MAP_EDIT_ADD_PLANE => "add_plane",
        _ => "",
    }
}

pub fn validate_operation(edit: &LtMapEditOperation) -> MapResult<()> {
    let mut valid = false;
    match edit.kind {
        LT_MAP_EDIT_DELETE_INSIDE | LT_MAP_EDIT_KEEP_INSIDE | LT_MAP_EDIT_ADD_PLANE => {
            let b = edit.bounds;
            valid = b.enabled != 0
                && b.min_x.is_finite()
                && b.min_y.is_finite()
                && b.min_z.is_finite()
                && b.max_x.is_finite()
                && b.max_y.is_finite()
                && b.max_z.is_finite()
                && b.min_x <= b.max_x
                && b.min_y <= b.max_y
                && b.min_z <= b.max_z;
            if edit.kind == LT_MAP_EDIT_ADD_PLANE {
                let axis_ok = edit.axis <= LT_MAP_EDIT_AXIS_Z;
                let minimum = [b.min_x, b.min_y, b.min_z];
                let maximum = [b.max_x, b.max_y, b.max_z];
                if !axis_ok {
                    valid = false;
                } else {
                    let axis = edit.axis as usize;
                    valid = valid
                        && edit.offset.is_finite()
                        && is_positive(edit.spacing)
                        && edit.offset >= minimum[axis]
                        && edit.offset <= maximum[axis];
                    let fmax = f32::MAX as f64;
                    let mut count = 1.0_f64;
                    for i in 0..3 {
                        if i != axis {
                            valid = valid
                                && maximum[i] > minimum[i]
                                && minimum[i].abs() <= fmax
                                && maximum[i].abs() <= fmax;
                            count *= ((maximum[i] - minimum[i]) / edit.spacing).ceil() + 1.0;
                        }
                    }
                    valid = valid
                        && edit.offset.abs() <= fmax
                        && count.is_finite()
                        && count <= 1_000_000.0;
                }
            }
        }
        LT_MAP_EDIT_VOXEL => valid = is_positive(edit.voxel_size),
        LT_MAP_EDIT_STATISTICAL => valid = edit.neighbors > 0 && is_positive(edit.std_ratio),
        LT_MAP_EDIT_RADIUS => valid = is_positive(edit.radius) && edit.min_points > 0,
        LT_MAP_EDIT_CLUSTERS => {
            valid =
                is_positive(edit.radius) && edit.neighbors > 0 && edit.min_cluster_points > 0;
        }
        LT_MAP_EDIT_PLANE_CROP => {
            valid = is_positive(edit.distance_threshold)
                && edit.margin.is_finite()
                && edit.margin >= 0.0;
        }
        _ => {}
    }
    if !valid {
        return Err(MapError::invalid_arg(format!(
            "invalid point cloud edit: {}",
            op_name(edit.kind)
        )));
    }
    Ok(())
}

pub fn validate_source_edits(operations: &[LtMapEditOperation]) -> MapResult<()> {
    for op in operations {
        validate_operation(op)?;
    }
    Ok(())
}

fn filter_box(points: &PointStore<'_>, selected: &mut Vec<usize>, bounds: &LtMapBounds, delete: bool) {
    selected.retain(|&i| {
        let inside = bounds.contains_point(points.get(i));
        if delete { !inside } else { inside }
    });
}

fn filter_voxel(points: &PointStore<'_>, selected: &mut Vec<usize>, voxel_size: f64) {
    let mut seen = fast_set_with_capacity::<(i64, i64, i64)>(selected.len());
    let inverse = 1.0 / voxel_size;
    selected.retain(|&i| {
        let p = points.get(i);
        let key = (
            (p.x as f64 * inverse).floor() as i64,
            (p.y as f64 * inverse).floor() as i64,
            (p.z as f64 * inverse).floor() as i64,
        );
        seen.insert(key)
    });
}

fn filter_statistical(
    points: &PointStore<'_>,
    selected: &mut Vec<usize>,
    op: &LtMapEditOperation,
) {
    if selected.len() < 2 {
        return;
    }
    let index = PointIndex::build(points, selected);
    let count = (op.neighbors as usize).min(selected.len() - 1);
    let mut distances = vec![0.0_f64; selected.len()];
    let mut heap = BinaryHeap::with_capacity(count + 1);
    let mut sum = 0.0_f64;
    for i in 0..selected.len() {
        let d = index.mean_distance(i, count, &mut heap);
        distances[i] = d;
        sum += d;
    }
    let mean = sum / (distances.len() as f64);
    let mut variance = 0.0_f64;
    for &d in &distances {
        let diff = d - mean;
        variance += diff * diff;
    }
    let threshold =
        mean + op.std_ratio * (variance / ((distances.len() - 1) as f64)).sqrt();
    let mut kept = Vec::with_capacity(selected.len());
    for (i, &src_idx) in selected.iter().enumerate() {
        if distances[i] <= threshold {
            kept.push(src_idx);
        }
    }
    *selected = kept;
}

/// Flat CSR 3D spatial hash grid for O(1) fixed-radius neighbor queries.
struct RadiusHashGrid {
    radius_sq: f64,
    query_xyz: Vec<[f64; 3]>,
    query_keys: Vec<(i64, i64, i64)>,
    cell_map: FastHashMap<(i64, i64, i64), u32>,
    offsets: Vec<u32>,
    pt_xyz: Vec<[f64; 3]>,
    pt_idx: Vec<usize>,
}

impl RadiusHashGrid {
    fn try_build(points: &PointStore<'_>, selected: &[usize], radius: f64) -> Option<Self> {
        if !radius.is_finite() || radius <= 1e-9 {
            return None;
        }
        let inv_cell = 1.0 / radius;
        let n = selected.len();
        let mut query_xyz = Vec::with_capacity(n);
        let mut query_keys = Vec::with_capacity(n);
        let mut cell_map: FastHashMap<(i64, i64, i64), u32> = fast_map_with_capacity(n / 4 + 16);
        let mut counts: Vec<u32> = Vec::with_capacity(n / 4 + 16);
        let mut pt_cell: Vec<u32> = Vec::with_capacity(n);

        for &src_idx in selected {
            let p = points.get(src_idx);
            let q = [p.x as f64, p.y as f64, p.z as f64];
            let sx = (q[0] * inv_cell).floor();
            let sy = (q[1] * inv_cell).floor();
            let sz = (q[2] * inv_cell).floor();
            if !sx.is_finite()
                || !sy.is_finite()
                || !sz.is_finite()
                || sx.abs() > 1e15
                || sy.abs() > 1e15
                || sz.abs() > 1e15
            {
                return None;
            }
            let key = (sx as i64, sy as i64, sz as i64);
            let cid = match cell_map.get(&key) {
                Some(&id) => {
                    counts[id as usize] += 1;
                    id
                }
                None => {
                    let id = counts.len() as u32;
                    cell_map.insert(key, id);
                    counts.push(1);
                    id
                }
            };
            query_xyz.push(q);
            query_keys.push(key);
            pt_cell.push(cid);
        }

        let mut offsets = Vec::with_capacity(counts.len() + 1);
        let mut acc = 0u32;
        offsets.push(0);
        for &c in &counts {
            acc += c;
            offsets.push(acc);
        }
        let mut cursor = offsets[..counts.len()].to_vec();
        let mut pt_xyz = vec![[0.0; 3]; n];
        let mut pt_idx = vec![0usize; n];
        for i in 0..n {
            let cid = pt_cell[i] as usize;
            let dst = cursor[cid] as usize;
            cursor[cid] += 1;
            pt_xyz[dst] = query_xyz[i];
            pt_idx[dst] = i;
        }

        Some(Self {
            radius_sq: radius * radius,
            query_xyz,
            query_keys,
            cell_map,
            offsets,
            pt_xyz,
            pt_idx,
        })
    }

    #[inline]
    fn has_at_least(&self, query: usize, min_count: usize) -> bool {
        let q = self.query_xyz[query];
        let (kx, ky, kz) = self.query_keys[query];
        let r2 = self.radius_sq;
        let mut count = 0usize;
        // Check own voxel first for fast early exit on dense surfaces.
        if let Some(&cid) = self.cell_map.get(&(kx, ky, kz)) {
            let s = self.offsets[cid as usize] as usize;
            let e = self.offsets[cid as usize + 1] as usize;
            for p in &self.pt_xyz[s..e] {
                if dist_sq(q, *p) <= r2 {
                    count += 1;
                    if count >= min_count {
                        return true;
                    }
                }
            }
        }
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if dx == 0 && dy == 0 && dz == 0 {
                        continue;
                    }
                    let Some(&cid) = self.cell_map.get(&(kx + dx, ky + dy, kz + dz)) else {
                        continue;
                    };
                    let s = self.offsets[cid as usize] as usize;
                    let e = self.offsets[cid as usize + 1] as usize;
                    for p in &self.pt_xyz[s..e] {
                        if dist_sq(q, *p) <= r2 {
                            count += 1;
                            if count >= min_count {
                                return true;
                            }
                        }
                    }
                }
            }
        }
        false
    }

    #[inline]
    fn for_each_within_radius(&self, query: usize, mut f: impl FnMut(usize)) {
        let q = self.query_xyz[query];
        let (kx, ky, kz) = self.query_keys[query];
        let r2 = self.radius_sq;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let Some(&cid) = self.cell_map.get(&(kx + dx, ky + dy, kz + dz)) else {
                        continue;
                    };
                    let s = self.offsets[cid as usize] as usize;
                    let e = self.offsets[cid as usize + 1] as usize;
                    for slot in s..e {
                        if dist_sq(q, self.pt_xyz[slot]) <= r2 {
                            f(self.pt_idx[slot]);
                        }
                    }
                }
            }
        }
    }
}

fn filter_radius(points: &PointStore<'_>, selected: &mut Vec<usize>, op: &LtMapEditOperation) {
    if selected.is_empty() {
        return;
    }
    let min_pts = op.min_points as usize;
    let n = selected.len();
    if let Some(grid) = RadiusHashGrid::try_build(points, selected, op.radius) {
        let workers = if n >= 65_536 {
            std::thread::available_parallelism()
                .map(|t| t.get())
                .unwrap_or(1)
                .clamp(1, 4)
        } else {
            1
        };
        let mut keep_flags = vec![0u8; n];
        if workers <= 1 {
            for (i, flag) in keep_flags.iter_mut().enumerate() {
                *flag = u8::from(grid.has_at_least(i, min_pts));
            }
        } else {
            let chunk_len = n.div_ceil(workers);
            std::thread::scope(|s| {
                let grid_ref = &grid;
                for (band, chunk) in keep_flags.chunks_mut(chunk_len).enumerate() {
                    let base = band * chunk_len;
                    s.spawn(move || {
                        for (off, flag) in chunk.iter_mut().enumerate() {
                            *flag = u8::from(grid_ref.has_at_least(base + off, min_pts));
                        }
                    });
                }
            });
        }
        let mut kept = Vec::with_capacity(n);
        for (i, &src_idx) in selected.iter().enumerate() {
            if keep_flags[i] != 0 {
                kept.push(src_idx);
            }
        }
        *selected = kept;
        return;
    }
    let index = PointIndex::build(points, selected);
    let mut kept = Vec::with_capacity(n);
    for (i, &src_idx) in selected.iter().enumerate() {
        if index.count_within_radius(i, op.radius, min_pts) >= min_pts {
            kept.push(src_idx);
        }
    }
    *selected = kept;
}

fn filter_clusters(points: &PointStore<'_>, selected: &mut Vec<usize>, op: &LtMapEditOperation) {
    if selected.is_empty() {
        return;
    }
    let n = selected.len();
    let min_neighbors = op.neighbors as usize;
    let min_cluster = op.min_cluster_points as usize;
    if let Some(grid) = RadiusHashGrid::try_build(points, selected, op.radius) {
        // Precompute core-point flags in parallel on large clouds with early-exit at `min_neighbors`.
        let workers = if n >= 65_536 {
            std::thread::available_parallelism()
                .map(|t| t.get())
                .unwrap_or(1)
                .clamp(1, 4)
        } else {
            1
        };
        let mut is_core = vec![0u8; n];
        if workers <= 1 {
            for (i, flag) in is_core.iter_mut().enumerate() {
                *flag = u8::from(grid.has_at_least(i, min_neighbors));
            }
        } else {
            let chunk_len = n.div_ceil(workers);
            std::thread::scope(|s| {
                let grid_ref = &grid;
                for (band, chunk) in is_core.chunks_mut(chunk_len).enumerate() {
                    let base = band * chunk_len;
                    s.spawn(move || {
                        for (off, flag) in chunk.iter_mut().enumerate() {
                            *flag = u8::from(grid_ref.has_at_least(base + off, min_neighbors));
                        }
                    });
                }
            });
        }

        let unassigned = usize::MAX;
        let mut labels = vec![unassigned; n];
        let mut visited = vec![false; n];
        let mut sizes: Vec<usize> = Vec::new();
        let mut pending: Vec<usize> = Vec::new();

        for i in 0..n {
            if visited[i] {
                continue;
            }
            visited[i] = true;
            if is_core[i] == 0 {
                continue;
            }
            let label = sizes.len();
            let mut size = 1usize;
            labels[i] = label;
            pending.clear();
            grid.for_each_within_radius(i, |neighbor| {
                if labels[neighbor] == unassigned {
                    labels[neighbor] = label;
                    size += 1;
                    pending.push(neighbor);
                }
            });
            let mut next = 0usize;
            while next < pending.len() {
                let point = pending[next];
                next += 1;
                if visited[point] {
                    continue;
                }
                visited[point] = true;
                if is_core[point] != 0 {
                    grid.for_each_within_radius(point, |neighbor| {
                        if labels[neighbor] == unassigned {
                            labels[neighbor] = label;
                            size += 1;
                            pending.push(neighbor);
                        }
                    });
                }
            }
            sizes.push(size);
        }

        let mut kept = Vec::with_capacity(n);
        for (i, &src_idx) in selected.iter().enumerate() {
            let lbl = labels[i];
            if lbl != unassigned && sizes[lbl] >= min_cluster {
                kept.push(src_idx);
            }
        }
        *selected = kept;
        return;
    }

    let index = PointIndex::build(points, selected);
    let unassigned = usize::MAX;
    let mut labels = vec![unassigned; n];
    let mut visited = vec![false; n];
    let mut sizes: Vec<usize> = Vec::new();
    let mut pending: Vec<usize> = Vec::new();
    let mut neighbors: Vec<usize> = Vec::new();

    for i in 0..n {
        if visited[i] {
            continue;
        }
        visited[i] = true;
        index.within_radius_into(i, op.radius, &mut pending);
        if pending.len() < min_neighbors {
            continue;
        }
        let label = sizes.len();
        let mut size = 1usize;
        labels[i] = label;
        let mut next = 0usize;
        while next < pending.len() {
            let point = pending[next];
            next += 1;
            if labels[point] == unassigned {
                labels[point] = label;
                size += 1;
            }
            if visited[point] {
                continue;
            }
            visited[point] = true;
            index.within_radius_into(point, op.radius, &mut neighbors);
            if neighbors.len() >= min_neighbors {
                for &neighbor in &neighbors {
                    if labels[neighbor] != unassigned {
                        continue;
                    }
                    labels[neighbor] = label;
                    size += 1;
                    pending.push(neighbor);
                }
            }
        }
        sizes.push(size);
    }

    let mut kept = Vec::with_capacity(n);
    for (i, &src_idx) in selected.iter().enumerate() {
        let lbl = labels[i];
        if lbl != unassigned && sizes[lbl] >= min_cluster {
            kept.push(src_idx);
        }
    }
    *selected = kept;
}

fn filter_plane_crop(
    points: &PointStore<'_>,
    selected: &mut Vec<usize>,
    op: &LtMapEditOperation,
) -> MapResult<()> {
    const MIN_INLIERS: usize = 80;
    const SAMPLE_LIMIT: usize = 8192;
    let mut rng = Mt19937::new(0);

    // Bound candidate scoring by a uniform reservoir sample, then measure accepted planes on all points.
    let mut sample = Vec::with_capacity(selected.len().min(SAMPLE_LIMIT));
    for (i, &idx) in selected.iter().enumerate() {
        if i < SAMPLE_LIMIT {
            sample.push(idx);
        } else {
            let slot = rng.gen_range_inclusive(i);
            if slot < SAMPLE_LIMIT {
                sample[slot] = idx;
            }
        }
    }

    let mut remaining = selected.clone();
    let mut boxes: Vec<LtMapBounds> = Vec::new();
    for _plane in 0..6 {
        if remaining.len() < MIN_INLIERS || sample.len() < 3 {
            break;
        }
        let mut best = Plane::default();
        let mut best_count = 0usize;
        let max_idx = sample.len() - 1;
        for _candidate in 0..1000 {
            let a = rng.gen_range_inclusive(max_idx);
            let b = rng.gen_range_inclusive(max_idx);
            let c = rng.gen_range_inclusive(max_idx);
            if a == b || a == c || b == c {
                continue;
            }
            let Some(fitted) = Plane::fit(
                points.get(sample[a]),
                points.get(sample[b]),
                points.get(sample[c]),
            ) else {
                continue;
            };
            let mut count = 0usize;
            for &i in &sample {
                if fitted.contains(points.get(i), op.distance_threshold) {
                    count += 1;
                }
            }
            if count > best_count {
                best = fitted;
                best_count = count;
            }
        }
        if best_count < 3 {
            break;
        }

        let mut bounds = LtMapBounds {
            enabled: 1,
            _pad: [0; 7],
            min_x: f64::INFINITY,
            min_y: f64::INFINITY,
            min_z: f64::INFINITY,
            max_x: f64::NEG_INFINITY,
            max_y: f64::NEG_INFINITY,
            max_z: f64::NEG_INFINITY,
        };
        let mut outside = Vec::with_capacity(remaining.len());
        let mut count = 0usize;
        for &i in &remaining {
            let p = points.get(i);
            if !best.contains(p, op.distance_threshold) {
                outside.push(i);
                continue;
            }
            count += 1;
            bounds.min_x = bounds.min_x.min(p.x as f64);
            bounds.min_y = bounds.min_y.min(p.y as f64);
            bounds.min_z = bounds.min_z.min(p.z as f64);
            bounds.max_x = bounds.max_x.max(p.x as f64);
            bounds.max_y = bounds.max_y.max(p.y as f64);
            bounds.max_z = bounds.max_z.max(p.z as f64);
        }
        if count < MIN_INLIERS {
            break;
        }
        bounds.min_x -= op.margin;
        bounds.min_y -= op.margin;
        bounds.min_z -= op.margin;
        bounds.max_x += op.margin;
        bounds.max_y += op.margin;
        bounds.max_z += op.margin;
        boxes.push(bounds);
        remaining = outside;
        sample.retain(|&i| !best.contains(points.get(i), op.distance_threshold));
    }

    if boxes.is_empty() {
        return Err(MapError::no_match(
            "plane_crop found no plane with at least 80 inliers",
        ));
    }
    selected.retain(|&i| {
        let p = points.get(i);
        boxes.iter().any(|b| b.contains_point(p))
    });
    Ok(())
}

fn filter_selection(
    points: &PointStore<'_>,
    selected: &mut Vec<usize>,
    edit: &LtMapEditOperation,
) -> MapResult<()> {
    match edit.kind {
        LT_MAP_EDIT_DELETE_INSIDE => filter_box(points, selected, &edit.bounds, true),
        LT_MAP_EDIT_KEEP_INSIDE => filter_box(points, selected, &edit.bounds, false),
        LT_MAP_EDIT_VOXEL => filter_voxel(points, selected, edit.voxel_size),
        LT_MAP_EDIT_STATISTICAL => filter_statistical(points, selected, edit),
        LT_MAP_EDIT_RADIUS => filter_radius(points, selected, edit),
        LT_MAP_EDIT_CLUSTERS => filter_clusters(points, selected, edit),
        LT_MAP_EDIT_PLANE_CROP => filter_plane_crop(points, selected, edit)?,
        _ => {
            return Err(MapError::invalid_arg(format!(
                "unsupported subset edit: {}",
                op_name(edit.kind)
            )));
        }
    }
    Ok(())
}

pub fn select_source_edits(
    points: &[LtMapPointXyz],
    operations: &[LtMapEditOperation],
) -> MapResult<Vec<usize>> {
    let store = PointStore {
        base: points,
        appended: Vec::new(),
    };
    let mut selected: Vec<usize> = (0..points.len()).collect();
    for op in operations {
        if op.kind == LT_MAP_EDIT_ADD_PLANE {
            return Err(MapError::invalid_arg("unsupported subset edit: add_plane"));
        }
        validate_operation(op)?;
        filter_selection(&store, &mut selected, op)?;
    }
    Ok(selected)
}

pub fn apply_source_edits(
    points: &[LtMapPointXyz],
    operations: &[LtMapEditOperation],
) -> MapResult<EditResult> {
    let mut store = PointStore {
        base: points,
        appended: Vec::new(),
    };
    let mut selected: Vec<usize> = (0..points.len()).collect();
    for op in operations {
        validate_operation(op)?;
        if op.kind != LT_MAP_EDIT_ADD_PLANE {
            filter_selection(&store, &mut selected, op)?;
            continue;
        }
        let b = op.bounds;
        let minimum = [b.min_x, b.min_y, b.min_z];
        let maximum = [b.max_x, b.max_y, b.max_z];
        let axis = op.axis as usize;
        let u = if axis == 0 { 1 } else { 0 };
        let v = if axis == 2 { 1 } else { 2 };
        let nu = ((maximum[u] - minimum[u]) / op.spacing).ceil() as usize;
        let nv = ((maximum[v] - minimum[v]) / op.spacing).ceil() as usize;
        if nu == 0 || nv == 0 {
            return Err(MapError::invalid_arg("invalid point cloud edit: add_plane"));
        }
        let extra = (nu + 1)
            .checked_mul(nv + 1)
            .ok_or_else(|| MapError::overflow("add_plane point count overflow"))?;
        selected.reserve(extra);
        store.appended.reserve(extra);
        for i in 0..=nu {
            for j in 0..=nv {
                let mut p = [0.0_f64; 3];
                p[axis] = op.offset;
                p[u] = minimum[u] + (maximum[u] - minimum[u]) * (i as f64) / (nu as f64);
                p[v] = minimum[v] + (maximum[v] - minimum[v]) * (j as f64) / (nv as f64);
                selected.push(store.len());
                store.appended.push(LtMapPointXyz {
                    x: p[0] as f32,
                    y: p[1] as f32,
                    z: p[2] as f32,
                });
            }
        }
    }
    Ok(EditResult {
        selected,
        appended: store.appended,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: f32, y: f32, z: f32) -> LtMapPointXyz {
        LtMapPointXyz { x, y, z }
    }

    #[test]
    fn sor_radius_and_voxel_parity() {
        let mut pts = Vec::new();
        for x in 0..3 {
            for y in 0..3 {
                for z in 0..3 {
                    pts.push(pt(x as f32 * 0.01, y as f32 * 0.01, z as f32 * 0.01));
                }
            }
        }
        pts.push(pt(5.0, 5.0, 5.0));

        let sor = LtMapEditOperation {
            kind: LT_MAP_EDIT_STATISTICAL,
            neighbors: 5,
            std_ratio: 1.0,
            ..Default::default()
        };
        let denoised = select_source_edits(&pts, &[sor]).unwrap();
        assert_eq!(denoised.len(), 27);
        assert_eq!(*denoised.last().unwrap(), 26);

        let rad = LtMapEditOperation {
            kind: LT_MAP_EDIT_RADIUS,
            radius: 0.05,
            min_points: 5,
            ..Default::default()
        };
        assert_eq!(select_source_edits(&pts, &[rad]).unwrap(), denoised);

        // Signed voxel floor across zero
        let signed = [pt(-0.01, 0.0, 0.0), pt(0.01, 0.0, 0.0), pt(0.02, 0.0, 0.0)];
        let vox = LtMapEditOperation {
            kind: LT_MAP_EDIT_VOXEL,
            voxel_size: 0.1,
            ..Default::default()
        };
        assert_eq!(select_source_edits(&signed, &[vox]).unwrap(), vec![0, 1]);
    }

    #[test]
    fn dbscan_plane_crop_and_add_plane() {
        let mut pts = Vec::new();
        for x in 0..5 {
            for y in 0..5 {
                pts.push(pt(x as f32 * 0.01, y as f32 * 0.01, 0.0));
            }
        }
        for x in 0..8 {
            pts.push(pt(2.0 + x as f32 * 0.005, 0.0, 0.0));
        }
        pts.push(pt(5.0, 5.0, 5.0));
        let clusters = LtMapEditOperation {
            kind: LT_MAP_EDIT_CLUSTERS,
            radius: 0.1,
            neighbors: 5,
            min_cluster_points: 20,
            ..Default::default()
        };
        let kept = select_source_edits(&pts, &[clusters]).unwrap();
        assert_eq!(kept.len(), 25);
        assert_eq!(kept[0], 0);
        assert_eq!(kept[24], 24);

        // Plane crop
        let mut plane_pts = Vec::new();
        for x in 0..10 {
            for y in 0..10 {
                plane_pts.push(pt(x as f32 * 0.1, y as f32 * 0.1, 0.0));
            }
        }
        plane_pts.push(pt(0.4, 0.4, 0.05));
        plane_pts.push(pt(10.0, 10.0, 10.0));
        let plane = LtMapEditOperation {
            kind: LT_MAP_EDIT_PLANE_CROP,
            distance_threshold: 0.001,
            margin: 0.1,
            ..Default::default()
        };
        let cropped = select_source_edits(&plane_pts, &[plane]).unwrap();
        assert_eq!(cropped.len(), 101);
        assert_eq!(cropped[0], 0);
        assert_eq!(cropped[100], 100);
        assert_eq!(cropped, select_source_edits(&plane_pts, &[plane]).unwrap());
        assert!(select_source_edits(&plane_pts[..79], &[plane]).is_err());

        // Add plane + delete inside
        let add = LtMapEditOperation {
            kind: LT_MAP_EDIT_ADD_PLANE,
            axis: LT_MAP_EDIT_AXIS_Z,
            bounds: LtMapBounds {
                enabled: 1,
                _pad: [0; 7],
                min_x: 0.0,
                min_y: 0.0,
                min_z: 0.0,
                max_x: 1.0,
                max_y: 1.0,
                max_z: 1.0,
            },
            offset: 0.5,
            spacing: 0.5,
            ..Default::default()
        };
        let del = LtMapEditOperation {
            kind: LT_MAP_EDIT_DELETE_INSIDE,
            bounds: add.bounds,
            ..Default::default()
        };
        let base = [pt(3.0, 4.0, 5.0)];
        let res = apply_source_edits(&base, &[add]).unwrap();
        assert_eq!(res.selected.len(), 10);
        assert_eq!(res.appended.len(), 9);
        let res2 = apply_source_edits(&base, &[add, del]).unwrap();
        assert_eq!(res2.selected, vec![0]);
    }
}
