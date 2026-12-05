//! Safe 3-level adaptive probability-plane octree (`IkdMap`) backed by either our
//! GenZ-style probabilistic `VoxelMap` (production default) or clean-room `SpatialPointGrid`
//! directly in Rust (`#![forbid(unsafe_code)]`, `std`-only).

#![forbid(unsafe_code)]

use std::cmp::Ordering;
use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

use crate::deskew::LtSlamPoint;
use crate::icp_core::{fit_probability_plane, LtSlamProbabilityPlane};
use crate::spatial_point_grid::{LtSlamIkdBox, SpatialPointGrid};
use crate::voxel_map::{VoxelMap, VoxelMapConfig};

const MAX_PLANE_SUPPORT: usize = 100;
const MAX_OCTREE_LAYER: i32 = 3;
const MIN_INSERT_DISTANCE_SQ: f32 = 0.02 * 0.02;
const PARALLEL_REFRESH_THRESHOLD: usize = 16;
const PARALLEL_ADD_KNN_THRESHOLD: usize = 512;
const MATURE_PLANE_SUPPORT: usize = 40;
const MATURE_ON_PLANE_TOL_M: f64 = 0.02;

/// Deterministic non-cryptographic 64-bit FxHash mixer for integer keys (`std`-only).
#[derive(Default)]
pub(crate) struct FastKeyHasher {
    state: u64,
}

impl FastKeyHasher {
    const K: u64 = 0x517cc1b727220a95;

    #[inline(always)]
    fn mix_word(&mut self, w: u64) {
        self.state = (self.state.rotate_left(5) ^ w).wrapping_mul(Self::K);
    }
}

impl Hasher for FastKeyHasher {
    #[inline]
    fn write(&mut self, mut bytes: &[u8]) {
        while bytes.len() >= 8 {
            let w = u64::from_ne_bytes(bytes[..8].try_into().unwrap());
            self.mix_word(w);
            bytes = &bytes[8..];
        }
        if bytes.len() >= 4 {
            let w = u32::from_ne_bytes(bytes[..4].try_into().unwrap());
            self.mix_word(w as u64);
            bytes = &bytes[4..];
        }
        for &b in bytes {
            self.mix_word(b as u64);
        }
    }

    #[inline(always)]
    fn write_i32(&mut self, i: i32) {
        self.mix_word(i as u32 as u64);
    }

    #[inline(always)]
    fn write_u32(&mut self, i: u32) {
        self.mix_word(i as u64);
    }

    #[inline(always)]
    fn write_i64(&mut self, i: i64) {
        self.mix_word(i as u64);
    }

    #[inline(always)]
    fn write_u64(&mut self, i: u64) {
        self.mix_word(i);
    }

    #[inline(always)]
    fn write_usize(&mut self, i: usize) {
        self.mix_word(i as u64);
    }

    #[inline(always)]
    fn finish(&self) -> u64 {
        let h = self.state ^ (self.state >> 27);
        h.wrapping_mul(0x94D0_49BB_1331_11EB) ^ (h >> 31)
    }
}

pub(crate) type FastHashMap<K, V> = HashMap<K, V, BuildHasherDefault<FastKeyHasher>>;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIkdMapConfig {
    pub knn: i32,
    pub _pad0: i32,
    pub default_map_resolution: f64,
    pub voxel_half_extent_ratio: f64,
    pub local_map_cube_len: f64,
    pub local_map_detect_range: f64,
    pub local_map_move_threshold: f64,
    pub local_map_move_scale: f64,
    pub max_map_points: usize,
}

impl Default for LtSlamIkdMapConfig {
    fn default() -> Self {
        Self {
            knn: 5,
            _pad0: 0,
            default_map_resolution: 0.5,
            voxel_half_extent_ratio: 0.5,
            local_map_cube_len: 1500.0,
            local_map_detect_range: 200.0,
            local_map_move_threshold: 1.5,
            local_map_move_scale: 0.9,
            max_map_points: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamIkdMapAddResult {
    pub submitted_count: usize,
    pub need_downsample_count: usize,
    pub no_need_downsample_count: usize,
    pub pruned_count: usize,
    pub was_initial_build: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamHybridMapPoint {
    pub position: [f64; 3],
    /// Row-major 3x3 world-frame point covariance.
    pub covariance: [f64; 9],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamHybridPointBucketSpan {
    pub minimum: [f64; 3],
    pub maximum: [f64; 3],
    pub point_offset: usize,
    pub point_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamPlaneBatchCounts {
    pub query_count: usize,
    pub plane_count: usize,
    pub candidate_index_count: usize,
    pub point_bucket_count: usize,
    pub point_bucket_point_count: usize,
    pub point_bucket_index_count: usize,
}

/// Canonical bit-exact key for a 3D `f32` point with `-0.0` normalized to `+0.0`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) struct PointKey([u32; 3]);

impl PointKey {
    #[inline]
    pub(crate) fn from_xyz(x: f32, y: f32, z: f32) -> Self {
        #[inline]
        fn norm_bits(v: f32) -> u32 {
            if v == 0.0 {
                0.0_f32.to_bits()
            } else {
                v.to_bits()
            }
        }
        Self([norm_bits(x), norm_bits(y), norm_bits(z)])
    }

    #[inline]
    pub(crate) fn from_point(p: &LtSlamPoint) -> Self {
        Self::from_xyz(p.x, p.y, p.z)
    }

    #[inline]
    pub(crate) fn to_f32(self) -> [f32; 3] {
        [
            f32::from_bits(self.0[0]),
            f32::from_bits(self.0[1]),
            f32::from_bits(self.0[2]),
        ]
    }
}

impl Ord for PointKey {
    #[inline]
    fn cmp(&self, other: &Self) -> Ordering {
        let a = self.to_f32();
        let b = other.to_f32();
        a[0].total_cmp(&b[0])
            .then_with(|| a[1].total_cmp(&b[1]))
            .then_with(|| a[2].total_cmp(&b[2]))
    }
}

impl PartialOrd for PointKey {
    #[inline]
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

pub(crate) type RootKey = [i64; 3];

#[derive(Clone, Debug)]
pub struct HybridPointBucket {
    pub minimum: [f64; 3],
    pub maximum: [f64; 3],
    pub points: Vec<LtSlamHybridMapPoint>,
}

#[derive(Clone, Debug, Default)]
pub struct PlaneBatch {
    pub planes: Vec<LtSlamProbabilityPlane>,
    pub candidate_offsets: Vec<usize>,
    pub candidate_indices: Vec<usize>,
    pub point_buckets: Vec<HybridPointBucket>,
    pub point_bucket_offsets: Vec<usize>,
    pub point_bucket_indices: Vec<usize>,
    pub candidate_roots: Vec<usize>,
}

impl PlaneBatch {
    pub fn counts(&self) -> LtSlamPlaneBatchCounts {
        let query_count = self.candidate_offsets.len().saturating_sub(1);
        let point_bucket_point_count = self.point_buckets.iter().map(|b| b.points.len()).sum();
        LtSlamPlaneBatchCounts {
            query_count,
            plane_count: self.planes.len(),
            candidate_index_count: self.candidate_indices.len(),
            point_bucket_count: self.point_buckets.len(),
            point_bucket_point_count,
            point_bucket_index_count: self.point_bucket_indices.len(),
        }
    }
}

#[derive(Clone, Debug, Default)]
struct PlaneNode {
    plane: LtSlamProbabilityPlane,
    planar: bool,
    support: Vec<PointKey>,
    point_bucket: Option<HybridPointBucket>,
    children: [Option<Box<PlaneNode>>; 8],
}

impl PlaneNode {
    fn count_point_buckets(&self) -> usize {
        let mut total = usize::from(self.point_bucket.is_some());
        for child in self.children.iter().flatten() {
            total += child.count_point_buckets();
        }
        total
    }

    fn collect_planes(&self, out: &mut Vec<LtSlamProbabilityPlane>) {
        if self.planar {
            out.push(self.plane);
            return;
        }
        for child in self.children.iter().flatten() {
            child.collect_planes(out);
        }
    }

    fn visit_planes<F: FnMut(&LtSlamProbabilityPlane)>(&self, f: &mut F) {
        if self.planar {
            f(&self.plane);
            return;
        }
        for child in self.children.iter().flatten() {
            child.visit_planes(f);
        }
    }

    fn collect_point_buckets(&self, out: &mut Vec<HybridPointBucket>) {
        // An accepted planar leaf contributes no second, correlated point term.
        if self.planar {
            return;
        }
        if let Some(ref bucket) = self.point_bucket {
            if !bucket.points.is_empty() {
                out.push(bucket.clone());
                return;
            }
        }
        for child in self.children.iter().flatten() {
            child.collect_point_buckets(out);
        }
    }

    fn visit_point_buckets<F: FnMut(&HybridPointBucket)>(&self, f: &mut F) {
        if self.planar {
            return;
        }
        if let Some(ref bucket) = self.point_bucket {
            if !bucket.points.is_empty() {
                f(bucket);
                return;
            }
        }
        for child in self.children.iter().flatten() {
            child.visit_point_buckets(f);
        }
    }
}

#[derive(Clone, Debug)]
struct CachedRoot {
    node: PlaneNode,
    dirty: bool,
    max_rmse: f64,
    point_candidates_ready: bool,
}

impl CachedRoot {
    #[inline]
    fn should_dirty_on_insert(&self, pt: &LtSlamPoint) -> bool {
        if self.dirty {
            return true;
        }
        if self.node.planar && self.node.plane.support_points >= MATURE_PLANE_SUPPORT {
            let p = &self.node.plane;
            let pd = (pt.x as f64 - p.center[0]) * p.normal[0]
                + (pt.y as f64 - p.center[1]) * p.normal[1]
                + (pt.z as f64 - p.center[2]) * p.normal[2];
            if pd.abs() <= MATURE_ON_PLANE_TOL_M {
                return false;
            }
        }
        true
    }
}

impl Default for CachedRoot {
    fn default() -> Self {
        Self {
            node: PlaneNode::default(),
            dirty: true,
            max_rmse: 0.0,
            point_candidates_ready: false,
        }
    }
}

#[inline]
pub(crate) fn root_key_xyz(x: f32, y: f32, z: f32) -> RootKey {
    [x.floor() as i64, y.floor() as i64, z.floor() as i64]
}

#[inline]
pub(crate) fn root_key(p: &LtSlamPoint) -> RootKey {
    root_key_xyz(p.x, p.y, p.z)
}

#[inline]
pub(crate) fn root_box(key: RootKey) -> LtSlamIkdBox {
    LtSlamIkdBox {
        vertex_min: [key[0] as f32, key[1] as f32, key[2] as f32],
        vertex_max: [(key[0] + 1) as f32, (key[1] + 1) as f32, (key[2] + 1) as f32],
    }
}

#[inline]
fn voxel_center(p: &LtSlamPoint, size: f64, half: f64) -> [f32; 3] {
    [
        (((p.x as f64) / size).floor() * size + half) as f32,
        (((p.y as f64) / size).floor() * size + half) as f32,
        (((p.z as f64) / size).floor() * size + half) as f32,
    ]
}

#[inline]
fn dist_sq_pt_arr(p: &LtSlamPoint, q: [f32; 3]) -> f32 {
    let dx = p.x - q[0];
    let dy = p.y - q[1];
    let dz = p.z - q[2];
    dx * dx + dy * dy + dz * dz
}

fn refresh_plane_node(
    node: &mut PlaneNode,
    retained: &[LtSlamPoint],
    point_covariances: &FastHashMap<PointKey, [f64; 9]>,
    root_bbox: &LtSlamIkdBox,
    max_rmse: f64,
    include_point_candidates: bool,
) {
    struct RetainedRef {
        index: usize,
        key: PointKey,
        cov_checked: bool,
        cov: Option<[f64; 9]>,
    }

    let mut refs: Vec<RetainedRef> = Vec::with_capacity(retained.len());
    for (i, pt) in retained.iter().enumerate() {
        refs.push(RetainedRef {
            index: i,
            key: PointKey::from_point(pt),
            cov_checked: false,
            cov: None,
        });
    }
    refs.sort_unstable_by(|a, b| a.key.cmp(&b.key).then_with(|| a.index.cmp(&b.index)));
    let root_indices: Vec<usize> = (0..refs.len()).collect();

    #[allow(clippy::too_many_arguments)]
    fn recurse(
        current: &mut PlaneNode,
        indices: &[usize],
        refs: &mut [RetainedRef],
        retained: &[LtSlamPoint],
        point_covariances: &FastHashMap<PointKey, [f64; 9]>,
        current_box: &LtSlamIkdBox,
        depth: i32,
        max_rmse: f64,
        include_point_candidates: bool,
    ) {
        let cap = MAX_PLANE_SUPPORT.min(indices.len());
        let mut selected: Vec<usize> = Vec::with_capacity(cap);
        let mut support: Vec<PointKey> = Vec::with_capacity(cap);
        let mut used = vec![false; indices.len()];

        // Preserve surviving support before adding new exact-XYZ groups.
        for &key in &current.support {
            let pos = indices.partition_point(|&ri| refs[ri].key < key);
            if pos >= indices.len() || refs[indices[pos]].key != key {
                continue;
            }
            if used[pos] {
                continue;
            }
            used[pos] = true;
            selected.push(indices[pos]);
            support.push(key);
        }

        let mut pos = 0usize;
        while pos < indices.len() {
            if selected.len() == MAX_PLANE_SUPPORT {
                break;
            }
            let key = refs[indices[pos]].key;
            if !used[pos] {
                selected.push(indices[pos]);
                support.push(key);
            }
            // The first original retained occurrence represents duplicates.
            pos += 1;
            while pos < indices.len() && refs[indices[pos]].key == key {
                pos += 1;
            }
        }
        current.support = support;

        let mut pts_xyz = Vec::with_capacity(selected.len() * 3);
        let mut pts_covs = Vec::with_capacity(selected.len() * 9);
        let mut valid_count = 0usize;
        for &ri in &selected {
            let r = &mut refs[ri];
            if !r.cov_checked {
                r.cov = point_covariances.get(&r.key).copied();
                r.cov_checked = true;
            }
            let Some(cov) = r.cov else {
                continue;
            };
            let pt = &retained[r.index];
            pts_xyz.push(pt.x as f64);
            pts_xyz.push(pt.y as f64);
            pts_xyz.push(pt.z as f64);
            pts_covs.extend_from_slice(&cov);
            valid_count += 1;
        }

        if valid_count >= 4 {
            if let Some(plane) = fit_probability_plane(&pts_xyz, &pts_covs, valid_count, max_rmse) {
                current.plane = plane;
                current.planar = true;
            } else {
                current.planar = false;
            }
        } else {
            current.planar = false;
        }

        if let Some(ref mut bucket) = current.point_bucket {
            bucket.points.clear();
        }

        if current.planar || depth == MAX_OCTREE_LAYER || indices.len() < 4 {
            for child in &mut current.children {
                *child = None;
            }
            if include_point_candidates && !current.planar && valid_count > 0 {
                let first = [pts_xyz[0], pts_xyz[1], pts_xyz[2]];
                let mut minimum = first;
                let mut maximum = first;
                let mut bucket_points = Vec::with_capacity(valid_count);
                for i in 0..valid_count {
                    let p = [pts_xyz[i * 3], pts_xyz[i * 3 + 1], pts_xyz[i * 3 + 2]];
                    for a in 0..3 {
                        minimum[a] = minimum[a].min(p[a]);
                        maximum[a] = maximum[a].max(p[a]);
                    }
                    let mut cov = [0.0_f64; 9];
                    cov.copy_from_slice(&pts_covs[i * 9..(i + 1) * 9]);
                    bucket_points.push(LtSlamHybridMapPoint {
                        position: p,
                        covariance: cov,
                    });
                }
                current.point_bucket = Some(HybridPointBucket {
                    minimum,
                    maximum,
                    points: bucket_points,
                });
            } else {
                current.point_bucket = None;
            }
            return;
        }

        current.point_bucket = None;
        let middle = [
            0.5_f32 * (current_box.vertex_min[0] + current_box.vertex_max[0]),
            0.5_f32 * (current_box.vertex_min[1] + current_box.vertex_max[1]),
            0.5_f32 * (current_box.vertex_min[2] + current_box.vertex_max[2]),
        ];
        let mut partition: [Vec<usize>; 8] = Default::default();
        // Stable filtering retains sorted order and full point multiplicity.
        for &ri in indices {
            let pt = &retained[refs[ri].index];
            let child = usize::from(pt.x >= middle[0]) * 4
                + usize::from(pt.y >= middle[1]) * 2
                + usize::from(pt.z >= middle[2]);
            partition[child].push(ri);
        }

        for (child_idx, part) in partition.iter().enumerate() {
            if part.is_empty() {
                current.children[child_idx] = None;
                continue;
            }
            let child_node = current.children[child_idx]
                .get_or_insert_with(|| Box::new(PlaneNode::default()));
            let mut child_box = *current_box;
            for axis in 0..3 {
                if (child_idx & (4 >> axis)) != 0 {
                    child_box.vertex_min[axis] = middle[axis];
                } else {
                    child_box.vertex_max[axis] = middle[axis];
                }
            }
            recurse(
                child_node,
                part,
                refs,
                retained,
                point_covariances,
                &child_box,
                depth + 1,
                max_rmse,
                include_point_candidates,
            );
        }
    }

    recurse(
        node,
        &root_indices,
        &mut refs,
        retained,
        point_covariances,
        root_bbox,
        0,
        max_rmse,
        include_point_candidates,
    );
}

/// Incremental 3D map owning a clean-room `SpatialPointGrid` fallback, per-point
/// covariances, 3-level adaptive probability-plane octree cache, and primary `VoxelMap`.
pub struct IkdMap {
    config: LtSlamIkdMapConfig,
    tree: SpatialPointGrid,
    initialized: bool,
    map_resolution: f64,
    localmap_initialized: bool,
    local_map_points: LtSlamIkdBox,
    current_position: [f64; 3],
    point_covariances: FastHashMap<PointKey, [f64; 9]>,
    plane_roots: FastHashMap<RootKey, CachedRoot>,
    voxel_map: Option<VoxelMap>,
    // Retained delta buffers from the latest `add()` for optional external-tree sync.
    last_need_downsample: Vec<LtSlamPoint>,
    last_no_need_downsample: Vec<LtSlamPoint>,
    last_pruned: Vec<LtSlamPoint>,
    submitted_indices_scratch: Vec<usize>,
    snapshot_scratch: Vec<LtSlamPoint>,
    decisions_scratch: Vec<u8>,
}

impl IkdMap {
    pub fn new(config: LtSlamIkdMapConfig) -> Option<Self> {
        if !config.default_map_resolution.is_finite()
            || !config.voxel_half_extent_ratio.is_finite()
            || !config.local_map_cube_len.is_finite()
            || !config.local_map_detect_range.is_finite()
            || !config.local_map_move_threshold.is_finite()
            || !config.local_map_move_scale.is_finite()
        {
            return None;
        }
        let tree = SpatialPointGrid::new(0.2)?;
        Some(Self {
            map_resolution: config.default_map_resolution,
            config,
            tree,
            initialized: false,
            localmap_initialized: false,
            local_map_points: LtSlamIkdBox::default(),
            current_position: [0.0; 3],
            point_covariances: FastHashMap::default(),
            plane_roots: FastHashMap::default(),
            voxel_map: None,
            last_need_downsample: Vec::new(),
            last_no_need_downsample: Vec::new(),
            last_pruned: Vec::new(),
            submitted_indices_scratch: Vec::new(),
            snapshot_scratch: Vec::new(),
            decisions_scratch: Vec::new(),
        })
    }

    pub fn init(&mut self, map_resolution: f64) -> bool {
        if !map_resolution.is_finite() {
            return false;
        }
        if map_resolution > 0.0 {
            self.map_resolution = map_resolution;
            let _ = self.tree.set_downsample_size(map_resolution as f32);
        }
        self.initialized = true;
        true
    }

    pub fn enable_voxel_map(&mut self, mut cfg: VoxelMapConfig) -> Result<(), &'static str> {
        if !(cfg.map_range_m > 0.0) && self.config.local_map_cube_len > 0.0 {
            cfg.map_range_m = 0.5 * self.config.local_map_cube_len;
        }
        if cfg.max_map_points == 0 && self.config.max_map_points > 0 {
            cfg.max_map_points = self.config.max_map_points;
        }
        self.voxel_map = Some(VoxelMap::new(cfg)?);
        Ok(())
    }

    #[inline]
    pub(crate) fn voxel_map(&self) -> Option<&VoxelMap> {
        self.voxel_map.as_ref()
    }

    #[inline]
    pub fn is_voxel_map_enabled(&self) -> bool {
        self.voxel_map.is_some()
    }

    pub fn reset(&mut self) {
        self.tree.reset();
        self.point_covariances.clear();
        self.plane_roots.clear();
        if let Some(ref mut vm) = self.voxel_map {
            vm.reset();
        }
        self.localmap_initialized = false;
        self.local_map_points = LtSlamIkdBox::default();
        self.last_need_downsample.clear();
        self.last_no_need_downsample.clear();
        self.last_pruned.clear();
    }

    #[inline]
    pub fn tree(&self) -> &SpatialPointGrid {
        &self.tree
    }

    #[inline]
    pub fn valid_num(&self) -> usize {
        if let Some(ref vm) = self.voxel_map {
            return vm.valid_num();
        }
        self.tree.valid_num()
    }

    #[inline]
    pub fn snapshot_into(&self, out_buf: &mut [LtSlamPoint]) -> usize {
        if let Some(ref vm) = self.voxel_map {
            return vm.snapshot_into(out_buf);
        }
        self.tree.snapshot_into(out_buf)
    }

    #[inline]
    pub fn point_covariance(&self, x: f32, y: f32, z: f32) -> Option<[f64; 9]> {
        self.point_covariances
            .get(&PointKey::from_xyz(x, y, z))
            .copied()
    }

    #[inline]
    pub fn covariance_count(&self) -> usize {
        self.point_covariances.len()
    }

    #[inline]
    pub fn plane_cache_root_count(&self) -> usize {
        if let Some(ref vm) = self.voxel_map {
            return vm.root_count();
        }
        self.plane_roots.len()
    }

    pub fn point_bucket_count(&self) -> usize {
        self.plane_roots
            .values()
            .map(|r| r.node.count_point_buckets())
            .sum()
    }

    #[inline]
    pub fn last_add_deltas(&self) -> (&[LtSlamPoint], &[LtSlamPoint], &[LtSlamPoint]) {
        (
            &self.last_need_downsample,
            &self.last_no_need_downsample,
            &self.last_pruned,
        )
    }

    pub fn fit_plane(&self, neighbors: &[LtSlamPoint], max_rmse: f64) -> Option<LtSlamProbabilityPlane> {
        if neighbors.len() < 4 {
            return None;
        }
        let mut pts_xyz = Vec::with_capacity(neighbors.len() * 3);
        let mut covs = Vec::with_capacity(neighbors.len() * 9);
        for pt in neighbors {
            let cov = self.point_covariances.get(&PointKey::from_point(pt))?;
            pts_xyz.push(pt.x as f64);
            pts_xyz.push(pt.y as f64);
            pts_xyz.push(pt.z as f64);
            covs.extend_from_slice(cov);
        }
        fit_probability_plane(&pts_xyz, &covs, neighbors.len(), max_rmse)
    }

    /// Inserts world-frame points and their optional row-major 3x3 covariances
    /// (`None` means zero covariance for every point).
    pub fn add(
        &mut self,
        points: &[LtSlamPoint],
        covs_row_major: Option<&[f64]>,
    ) -> Result<LtSlamIkdMapAddResult, &'static str> {
        self.last_need_downsample.clear();
        self.last_no_need_downsample.clear();
        self.last_pruned.clear();
        if points.is_empty() {
            return Ok(LtSlamIkdMapAddResult::default());
        }
        if let Some(covs) = covs_row_major {
            if covs.len() != points.len() * 9 {
                return Err("map covariance count must equal point count");
            }
        }
        if !self.initialized {
            return Ok(LtSlamIkdMapAddResult::default());
        }
        if let Some(ref mut vm) = self.voxel_map {
            let was_initial = vm.root_count() == 0;
            let submitted_count = vm.add(points, covs_row_major)?;
            return Ok(LtSlamIkdMapAddResult {
                submitted_count,
                need_downsample_count: 0,
                no_need_downsample_count: 0,
                pruned_count: 0,
                was_initial_build: u8::from(was_initial),
                _pad: [0; 7],
            });
        }

        let cov_at = |idx: usize| -> [f64; 9] {
            match covs_row_major {
                Some(slice) => {
                    let mut c = [0.0_f64; 9];
                    c.copy_from_slice(&slice[idx * 9..(idx + 1) * 9]);
                    c
                }
                None => [0.0_f64; 9],
            }
        };

        if self.tree.is_empty() {
            for (i, pt) in points.iter().enumerate() {
                self.point_covariances
                    .entry(PointKey::from_point(pt))
                    .or_insert_with(|| cov_at(i));
            }
            self.tree.build(points);
            self.enforce_point_limit();
            self.compact_covariance_storage();
            return Ok(LtSlamIkdMapAddResult {
                submitted_count: points.len(),
                need_downsample_count: 0,
                no_need_downsample_count: 0,
                pruned_count: self.last_pruned.len(),
                was_initial_build: 1,
                _pad: [0; 7],
            });
        }

        self.submitted_indices_scratch.clear();
        self.last_need_downsample.reserve(points.len());
        self.last_no_need_downsample.reserve(points.len());
        self.submitted_indices_scratch.reserve(points.len());

        let k_num = self.config.knn.max(1) as usize;
        let filter_size = if self.map_resolution > 0.0 {
            self.map_resolution
        } else {
            self.config.default_map_resolution
        };
        let half_filter = self.config.voxel_half_extent_ratio * filter_size;
        let tree_has_enough = self.tree.valid_num() >= k_num;
        let max_search_dist = if filter_size > 0.0 && filter_size.is_finite() {
            2.0 * 3.0_f64.sqrt() * filter_size
        } else {
            f64::INFINITY
        };

        // 0 = skip, 1 = need_downsample, 2 = no_need_downsample
        let mut decisions = std::mem::take(&mut self.decisions_scratch);
        decisions.clear();
        decisions.resize(points.len(), 0);
        let tree_ref = &self.tree;
        let classify_slice = |pts_slice: &[LtSlamPoint], dec_slice: &mut [u8]| {
            let mut near_stack = [LtSlamPoint::default(); 32];
            let mut d2_stack = [0.0_f32; 32];
            let mut near_heap = if k_num > 32 {
                vec![LtSlamPoint::default(); k_num]
            } else {
                Vec::new()
            };
            let mut d2_heap = if k_num > 32 {
                vec![0.0_f32; k_num]
            } else {
                Vec::new()
            };
            for (local_idx, &world_point) in pts_slice.iter().enumerate() {
                let (near_buf, d2_buf): (&mut [LtSlamPoint], &mut [f32]) = if k_num <= 32 {
                    (&mut near_stack[..k_num], &mut d2_stack[..k_num])
                } else {
                    (&mut near_heap[..k_num], &mut d2_heap[..k_num])
                };
                let found = tree_ref.nearest_search(
                    [world_point.x, world_point.y, world_point.z],
                    k_num,
                    max_search_dist,
                    near_buf,
                    d2_buf,
                );
                if found > 0 {
                    if d2_buf[0] <= MIN_INSERT_DISTANCE_SQ {
                        continue;
                    }
                    let mid = voxel_center(&world_point, filter_size, half_filter);
                    let dist = dist_sq_pt_arr(&world_point, mid);
                    if ((near_buf[0].x - mid[0]).abs() as f64) > half_filter
                        && ((near_buf[0].y - mid[1]).abs() as f64) > half_filter
                        && ((near_buf[0].z - mid[2]).abs() as f64) > half_filter
                    {
                        dec_slice[local_idx] = 2;
                        continue;
                    }
                    let mut need_add = true;
                    if tree_has_enough {
                        for near_pt in near_buf.iter().take(found) {
                            if dist_sq_pt_arr(near_pt, mid) < dist {
                                need_add = false;
                                break;
                            }
                        }
                    }
                    if need_add {
                        dec_slice[local_idx] = 1;
                    }
                } else {
                    dec_slice[local_idx] = 1;
                }
            }
        };

        if points.len() >= PARALLEL_ADD_KNN_THRESHOLD {
            crate::worker_pool::parallel_for_chunks(&mut decisions, 128, |start, dec_c| {
                classify_slice(&points[start..start + dec_c.len()], dec_c);
            });
        } else {
            classify_slice(points, &mut decisions);
        }

        for (point_index, (&world_point, &dec)) in points.iter().zip(&decisions).enumerate() {
            match dec {
                1 => {
                    self.last_need_downsample.push(world_point);
                    self.submitted_indices_scratch.push(point_index);
                }
                2 => {
                    self.last_no_need_downsample.push(world_point);
                    self.submitted_indices_scratch.push(point_index);
                }
                _ => {}
            }
        }
        self.decisions_scratch = decisions;

        self.tree.add_points(&self.last_need_downsample, true);
        self.tree.add_points(&self.last_no_need_downsample, false);

        for &i in &self.submitted_indices_scratch {
            self.point_covariances
                .insert(PointKey::from_point(&points[i]), cov_at(i));
        }
        let need_ds_len = self.last_need_downsample.len();
        for idx in 0..need_ds_len {
            let pt = self.last_need_downsample[idx];
            self.dirty_downsample_roots(&pt);
        }
        let no_ds_len = self.last_no_need_downsample.len();
        for idx in 0..no_ds_len {
            let pt = self.last_no_need_downsample[idx];
            self.dirty_root(&pt);
        }

        self.enforce_point_limit();
        self.compact_covariance_storage();

        Ok(LtSlamIkdMapAddResult {
            submitted_count: self.submitted_indices_scratch.len(),
            need_downsample_count: self.last_need_downsample.len(),
            no_need_downsample_count: self.last_no_need_downsample.len(),
            pruned_count: self.last_pruned.len(),
            was_initial_build: 0,
            _pad: [0; 7],
        })
    }

    /// Slides the local map cube if `current_pos` approaches an edge, deleting out-of-cube
    /// points, their covariances, and dirtying/purging affected plane roots.
    /// Returns the removed boxes (0..=3) for optional external tree synchronization.
    pub fn remove_far(&mut self, current_pos: [f64; 3]) -> ([LtSlamIkdBox; 3], usize) {
        self.current_position = current_pos;
        let mut out_boxes = [LtSlamIkdBox::default(); 3];
        if !self.initialized {
            return (out_boxes, 0);
        }
        if let Some(ref mut vm) = self.voxel_map {
            let _ = vm.remove_far(current_pos);
            return (out_boxes, 0);
        }

        let cube_len = self.config.local_map_cube_len;
        let det_range = self.config.local_map_detect_range;
        let mov_threshold = self.config.local_map_move_threshold;

        if !self.localmap_initialized {
            for i in 0..3 {
                self.local_map_points.vertex_min[i] = (current_pos[i] - cube_len * 0.5) as f32;
                self.local_map_points.vertex_max[i] = (current_pos[i] + cube_len * 0.5) as f32;
            }
            self.localmap_initialized = true;
            return (out_boxes, 0);
        }

        let mut dist_to_edge = [[0.0_f64; 2]; 3];
        let mut need_move = false;
        let threshold_dist = mov_threshold * det_range;
        for i in 0..3 {
            dist_to_edge[i][0] = (current_pos[i] - self.local_map_points.vertex_min[i] as f64).abs();
            dist_to_edge[i][1] = (current_pos[i] - self.local_map_points.vertex_max[i] as f64).abs();
            if dist_to_edge[i][0] <= threshold_dist || dist_to_edge[i][1] <= threshold_dist {
                need_move = true;
            }
        }
        if !need_move {
            return (out_boxes, 0);
        }

        let mut new_box = self.local_map_points;
        let mut box_count = 0usize;
        let mov_dist = (self.config.local_map_move_scale * (0.5 * cube_len - threshold_dist))
            .max(det_range * (mov_threshold - 1.0)) as f32;

        for i in 0..3 {
            let mut tmp = self.local_map_points;
            if dist_to_edge[i][0] <= threshold_dist {
                new_box.vertex_min[i] -= mov_dist;
                new_box.vertex_max[i] -= mov_dist;
                tmp.vertex_min[i] = self.local_map_points.vertex_max[i] - mov_dist;
                out_boxes[box_count] = tmp;
                box_count += 1;
            } else if dist_to_edge[i][1] <= threshold_dist {
                new_box.vertex_min[i] += mov_dist;
                new_box.vertex_max[i] += mov_dist;
                tmp.vertex_max[i] = self.local_map_points.vertex_min[i] + mov_dist;
                out_boxes[box_count] = tmp;
                box_count += 1;
            }
        }

        self.local_map_points = new_box;
        if box_count > 0 {
            let removed_slice = &out_boxes[..box_count];
            self.tree.delete_point_boxes(removed_slice);
            for bbox in removed_slice {
                self.dirty_box(bbox);
            }
            self.point_covariances.retain(|key, _| {
                let p = key.to_f32();
                !removed_slice.iter().any(|b| {
                    p[0] >= b.vertex_min[0]
                        && p[0] < b.vertex_max[0]
                        && p[1] >= b.vertex_min[1]
                        && p[1] < b.vertex_max[1]
                        && p[2] >= b.vertex_min[2]
                        && p[2] < b.vertex_max[2]
                })
            });
            self.purge_empty_plane_roots();
        }
        (out_boxes, box_count)
    }

    pub fn plane_candidates_single(
        &mut self,
        query: &LtSlamPoint,
        nearest_points: &[LtSlamPoint],
        max_rmse: f64,
    ) -> Vec<LtSlamProbabilityPlane> {
        let mut roots: Vec<RootKey> = Vec::with_capacity(nearest_points.len() + 1);
        roots.push(root_key(query));
        for pt in nearest_points {
            let k = root_key(pt);
            if !roots.contains(&k) {
                roots.push(k);
            }
        }
        let mut planes = Vec::new();
        for key in roots {
            self.append_root_planes(key, max_rmse, &mut planes);
        }
        planes
    }

    /// Batched plane & optional hybrid point-bucket extraction over pre-computed
    /// `(queries, nearest_points, eligible)` matching `IkdMap::planeCandidatesBatch`.
    pub fn plane_candidates_batch(
        &mut self,
        queries: &[LtSlamPoint],
        nearest_flat: &[LtSlamPoint],
        nearest_offsets: &[usize],
        eligible: &[u8],
        max_rmse: f64,
        include_point_candidates: bool,
    ) -> Result<PlaneBatch, &'static str> {
        let n = queries.len();
        if eligible.len() != n || nearest_offsets.len() != n + 1 {
            return Err("plane batch query counts must match");
        }
        let mut root_keys_per_query: Vec<Vec<RootKey>> = vec![Vec::new(); n];
        for i in 0..n {
            if eligible[i] == 0 {
                continue;
            }
            let start = nearest_offsets[i];
            let end = nearest_offsets[i + 1];
            if start > end || end > nearest_flat.len() {
                return Err("invalid nearest_offsets range");
            }
            let rlist = &mut root_keys_per_query[i];
            rlist.push(root_key(&queries[i]));
            for pt in &nearest_flat[start..end] {
                let k = root_key(pt);
                if !rlist.contains(&k) {
                    rlist.push(k);
                }
            }
        }
        Ok(self.build_plane_batch_from_roots(
            &root_keys_per_query,
            max_rmse,
            include_point_candidates,
        ))
    }

    /// Internal shared core used by both `plane_candidates_batch` and the fused
    /// scan-to-map batch evaluator in `correspondence.rs`.
    pub(crate) fn build_plane_batch_from_roots(
        &mut self,
        query_roots: &[Vec<RootKey>],
        max_rmse: f64,
        include_point_candidates: bool,
    ) -> PlaneBatch {
        let n = query_roots.len();
        let mut work_keys: Vec<RootKey> = Vec::new();
        let mut prepared: FastHashMap<RootKey, usize> =
            FastHashMap::with_capacity_and_hasher(n, Default::default());
        let mut point_roots: Vec<Vec<usize>> = Vec::with_capacity(n);

        for roots in query_roots {
            let mut mapped = Vec::with_capacity(roots.len());
            for &key in roots {
                let idx = match prepared.get(&key) {
                    Some(&existing) => existing,
                    None => {
                        let next_idx = work_keys.len();
                        prepared.insert(key, next_idx);
                        work_keys.push(key);
                        next_idx
                    }
                };
                mapped.push(idx);
            }
            point_roots.push(mapped);
        }

        // Pull out only roots requiring refresh so disjoint workers can run with zero `unsafe`.
        struct DirtyJob {
            work_idx: usize,
            key: RootKey,
            cached: CachedRoot,
            empty: bool,
        }

        let mut dirty_jobs: Vec<DirtyJob> = Vec::new();
        let mut work_empty = vec![false; work_keys.len()];

        for (work_idx, &key) in work_keys.iter().enumerate() {
            let needs_refresh = match self.plane_roots.get(&key) {
                None => true,
                Some(cached) => {
                    cached.dirty
                        || cached.max_rmse != max_rmse
                        || (include_point_candidates && !cached.point_candidates_ready)
                }
            };
            if needs_refresh {
                let cached = self.plane_roots.remove(&key).unwrap_or_default();
                dirty_jobs.push(DirtyJob {
                    work_idx,
                    key,
                    cached,
                    empty: false,
                });
            }
        }

        if !dirty_jobs.is_empty() {
            let tree = &self.tree;
            let covs = &self.point_covariances;

            let process_slice = |jobs: &mut [DirtyJob]| {
                let mut retained = Vec::with_capacity(128);
                for job in jobs.iter_mut() {
                    let bbox = root_box(job.key);
                    tree.box_search_vec(&bbox, &mut retained);
                    if retained.is_empty() {
                        job.empty = true;
                        continue;
                    }
                    refresh_plane_node(
                        &mut job.cached.node,
                        &retained,
                        covs,
                        &bbox,
                        max_rmse,
                        include_point_candidates,
                    );
                    job.cached.dirty = false;
                    job.cached.max_rmse = max_rmse;
                    job.cached.point_candidates_ready = include_point_candidates;
                }
            };

            if dirty_jobs.len() >= PARALLEL_REFRESH_THRESHOLD {
                crate::worker_pool::parallel_for_chunks(&mut dirty_jobs, 4, |_, chunk| {
                    process_slice(chunk);
                });
            } else {
                process_slice(&mut dirty_jobs);
            }

            for job in dirty_jobs {
                if job.empty {
                    work_empty[job.work_idx] = true;
                } else {
                    self.plane_roots.insert(job.key, job.cached);
                }
            }
        }

        // Collect planes and optional hybrid point buckets in deterministic work order.
        let mut batch = PlaneBatch::default();
        batch.planes.reserve(work_keys.len());
        let mut plane_ranges: Vec<(usize, usize)> = Vec::with_capacity(work_keys.len());
        let mut bucket_ranges: Vec<(usize, usize)> = if include_point_candidates {
            Vec::with_capacity(work_keys.len())
        } else {
            Vec::new()
        };

        for (i, &key) in work_keys.iter().enumerate() {
            let first_plane = batch.planes.len();
            let first_bucket = batch.point_buckets.len();
            if !work_empty[i] {
                if let Some(cached) = self.plane_roots.get(&key) {
                    cached.node.collect_planes(&mut batch.planes);
                    if include_point_candidates {
                        cached.node.collect_point_buckets(&mut batch.point_buckets);
                    }
                }
            }
            plane_ranges.push((first_plane, batch.planes.len()));
            if include_point_candidates {
                bucket_ranges.push((first_bucket, batch.point_buckets.len()));
            }
        }

        batch.candidate_offsets.reserve(n + 1);
        batch.candidate_offsets.push(0);
        if include_point_candidates {
            batch.point_bucket_offsets.reserve(n + 1);
            batch.point_bucket_offsets.push(0);
            batch.candidate_roots.resize(n, 0);
        }

        for i in 0..n {
            for &w_idx in &point_roots[i] {
                let (p_start, p_end) = plane_ranges[w_idx];
                batch.candidate_indices.extend(p_start..p_end);
                if include_point_candidates {
                    if !work_empty[w_idx] {
                        batch.candidate_roots[i] += 1;
                    }
                    let (b_start, b_end) = bucket_ranges[w_idx];
                    batch.point_bucket_indices.extend(b_start..b_end);
                }
            }
            batch.candidate_offsets.push(batch.candidate_indices.len());
            if include_point_candidates {
                batch
                    .point_bucket_offsets
                    .push(batch.point_bucket_indices.len());
            }
        }

        batch
    }

    /// Refreshes only missing/dirty roots from `unique_keys` in parallel with zero
    /// `PlaneBatch` copying, then lets callers read `&self.plane_roots` lock-free.
    pub(crate) fn ensure_roots_refreshed(
        &mut self,
        dirty_keys: &[RootKey],
        max_rmse: f64,
        include_point_candidates: bool,
    ) {
        if dirty_keys.is_empty() {
            return;
        }
        struct DirtyJob {
            key: RootKey,
            cached: CachedRoot,
            empty: bool,
        }
        let mut jobs: Vec<DirtyJob> = Vec::with_capacity(dirty_keys.len());
        for &key in dirty_keys {
            let needs_refresh = match self.plane_roots.get(&key) {
                None => true,
                Some(cached) => {
                    cached.dirty
                        || cached.max_rmse != max_rmse
                        || (include_point_candidates && !cached.point_candidates_ready)
                }
            };
            if needs_refresh {
                let cached = self.plane_roots.remove(&key).unwrap_or_default();
                jobs.push(DirtyJob {
                    key,
                    cached,
                    empty: false,
                });
            }
        }
        if jobs.is_empty() {
            return;
        }
        let tree = &self.tree;
        let covs = &self.point_covariances;
        let process_slice = |slice: &mut [DirtyJob]| {
            let mut retained = Vec::with_capacity(128);
            for job in slice.iter_mut() {
                let bbox = root_box(job.key);
                tree.box_search_vec(&bbox, &mut retained);
                if retained.is_empty() {
                    job.empty = true;
                    continue;
                }
                refresh_plane_node(
                    &mut job.cached.node,
                    &retained,
                    covs,
                    &bbox,
                    max_rmse,
                    include_point_candidates,
                );
                job.cached.dirty = false;
                job.cached.max_rmse = max_rmse;
                job.cached.point_candidates_ready = include_point_candidates;
            }
        };
        if jobs.len() >= PARALLEL_REFRESH_THRESHOLD {
            crate::worker_pool::parallel_for_chunks(&mut jobs, 4, |_, chunk| {
                process_slice(chunk);
            });
        } else {
            process_slice(&mut jobs);
        }
        for job in jobs {
            if !job.empty {
                self.plane_roots.insert(job.key, job.cached);
            }
        }
    }

    #[inline]
    pub(crate) fn root_needs_refresh(
        &self,
        key: RootKey,
        max_rmse: f64,
        include_point_candidates: bool,
    ) -> bool {
        match self.plane_roots.get(&key) {
            None => true,
            Some(cached) => {
                cached.dirty
                    || cached.max_rmse != max_rmse
                    || (include_point_candidates && !cached.point_candidates_ready)
            }
        }
    }

    #[inline]
    pub(crate) fn has_root(&self, key: RootKey) -> bool {
        self.plane_roots.contains_key(&key)
    }

    #[inline]
    pub(crate) fn visit_root_planes<F: FnMut(&LtSlamProbabilityPlane)>(
        &self,
        key: RootKey,
        f: &mut F,
    ) {
        if let Some(cached) = self.plane_roots.get(&key) {
            cached.node.visit_planes(f);
        }
    }

    #[inline]
    pub(crate) fn visit_root_point_buckets<F: FnMut(&HybridPointBucket)>(
        &self,
        key: RootKey,
        f: &mut F,
    ) {
        if let Some(cached) = self.plane_roots.get(&key) {
            cached.node.visit_point_buckets(f);
        }
    }

    fn append_root_planes(
        &mut self,
        key: RootKey,
        max_rmse: f64,
        planes: &mut Vec<LtSlamProbabilityPlane>,
    ) {
        let needs_refresh = match self.plane_roots.get(&key) {
            None => true,
            Some(cached) => cached.dirty || cached.max_rmse != max_rmse,
        };
        if needs_refresh {
            let bbox = root_box(key);
            let mut retained = Vec::new();
            self.tree.box_search_vec(&bbox, &mut retained);
            if retained.is_empty() {
                self.plane_roots.remove(&key);
                return;
            }
            let mut cached = self.plane_roots.remove(&key).unwrap_or_default();
            refresh_plane_node(
                &mut cached.node,
                &retained,
                &self.point_covariances,
                &bbox,
                max_rmse,
                false,
            );
            cached.dirty = false;
            cached.max_rmse = max_rmse;
            cached.point_candidates_ready = false;
            cached.node.collect_planes(planes);
            self.plane_roots.insert(key, cached);
        } else if let Some(cached) = self.plane_roots.get(&key) {
            cached.node.collect_planes(planes);
        }
    }

    fn dirty_root(&mut self, point: &LtSlamPoint) {
        if let Some(entry) = self.plane_roots.get_mut(&root_key(point)) {
            if entry.should_dirty_on_insert(point) {
                entry.dirty = true;
            }
        }
    }

    fn dirty_downsample_roots(&mut self, point: &LtSlamPoint) {
        // A map-resolution voxel can straddle a 1 m plane-root boundary.
        let ds = self.map_resolution as f32;
        if !(ds > 0.0) || !ds.is_finite() {
            self.dirty_root(point);
            return;
        }
        let own = root_key(point);
        let coords = [point.x, point.y, point.z];
        let mut lower = [0_i64; 3];
        let mut upper = [0_i64; 3];
        let eps = 1.0e-5_f32 * ds;
        for axis in 0..3 {
            let minimum = (coords[axis] / ds).floor() * ds;
            let maximum = minimum + ds;
            lower[axis] = minimum.floor() as i64;
            upper[axis] = (((maximum - eps).ceil() as i64) - 1).max(lower[axis]);
        }
        for x in lower[0]..=upper[0] {
            for y in lower[1]..=upper[1] {
                for z in lower[2]..=upper[2] {
                    let key = [x, y, z];
                    if let Some(entry) = self.plane_roots.get_mut(&key) {
                        if key != own || entry.should_dirty_on_insert(point) {
                            entry.dirty = true;
                        }
                    }
                }
            }
        }
    }

    fn dirty_box(&mut self, bbox: &LtSlamIkdBox) {
        for (&key, entry) in self.plane_roots.iter_mut() {
            let cell = root_box(key);
            let intersects = cell.vertex_min[0] < bbox.vertex_max[0]
                && cell.vertex_max[0] > bbox.vertex_min[0]
                && cell.vertex_min[1] < bbox.vertex_max[1]
                && cell.vertex_max[1] > bbox.vertex_min[1]
                && cell.vertex_min[2] < bbox.vertex_max[2]
                && cell.vertex_max[2] > bbox.vertex_min[2];
            if intersects {
                entry.dirty = true;
            }
        }
    }

    fn purge_empty_plane_roots(&mut self) {
        let tree = &self.tree;
        let mut retained = Vec::new();
        self.plane_roots.retain(|&key, entry| {
            if !entry.dirty {
                return true;
            }
            tree.box_search_vec(&root_box(key), &mut retained);
            !retained.is_empty()
        });
    }

    fn compact_covariance_storage(&mut self) {
        let active = self.tree.valid_num();
        if self.point_covariances.len() <= 2 * active {
            return;
        }
        let mut retained = std::mem::take(&mut self.snapshot_scratch);
        retained.resize(active, LtSlamPoint::default());
        let n = self.tree.snapshot_into(&mut retained);
        if n > retained.len() {
            retained.resize(n, LtSlamPoint::default());
            self.tree.snapshot_into(&mut retained);
        } else {
            retained.truncate(n);
        }
        let mut next_covs = FastHashMap::with_capacity_and_hasher(retained.len(), Default::default());
        for pt in &retained {
            let k = PointKey::from_point(pt);
            if let Some(&cov) = self.point_covariances.get(&k) {
                next_covs.insert(k, cov);
            }
        }
        self.point_covariances = next_covs;
        self.snapshot_scratch = retained;
        self.purge_empty_plane_roots();
    }

    fn enforce_point_limit(&mut self) {
        let limit = self.config.max_map_points;
        if limit == 0 {
            return;
        }
        let valid = self.tree.valid_num();
        if valid <= limit {
            return;
        }
        let mut points = std::mem::take(&mut self.snapshot_scratch);
        points.resize(valid, LtSlamPoint::default());
        let n = self.tree.snapshot_into(&mut points);
        if n > points.len() {
            points.resize(n, LtSlamPoint::default());
            self.tree.snapshot_into(&mut points);
        } else {
            points.truncate(n);
        }
        if points.len() <= limit {
            self.snapshot_scratch = points;
            return;
        }

        let pos = self.current_position;
        let dist_sq = |p: &LtSlamPoint| -> f64 {
            let dx = (p.x as f64) - pos[0];
            let dy = (p.y as f64) - pos[1];
            let dz = (p.z as f64) - pos[2];
            dx * dx + dy * dy + dz * dz
        };
        points.select_nth_unstable_by(limit, |a, b| dist_sq(a).total_cmp(&dist_sq(b)));

        self.last_pruned.clear();
        self.last_pruned.extend_from_slice(&points[limit..]);
        self.snapshot_scratch = points;

        self.tree.delete_points(&self.last_pruned);
        let pruned_len = self.last_pruned.len();
        for idx in 0..pruned_len {
            let pt = self.last_pruned[idx];
            self.point_covariances.remove(&PointKey::from_point(&pt));
            if let Some(entry) = self.plane_roots.get_mut(&root_key(&pt)) {
                entry.dirty = true;
            }
        }
        self.purge_empty_plane_roots();
    }
}
