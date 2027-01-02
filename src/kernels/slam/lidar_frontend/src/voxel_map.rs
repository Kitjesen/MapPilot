//! Independent opt-in adaptive probabilistic `VoxelMap` modeled on GenZ-LIO
//! (`#![forbid(unsafe_code)]`, `std`-only).
//!
//! Stores raw `f64` points in 1 m hash-indexed root octrees (`max_layer = 3` ->
//! 1.0 / 0.5 / 0.25 m cells), permanently freezes mature planes at
//! `max_points_per_cell`, and serves O(1) scan-to-map plane + hybrid point lookup
//! without `IkdTree` 0.2 m voxel replacement.

#![forbid(unsafe_code)]

use crate::deskew::LtSlamPoint;
use crate::ikd_map::{FastHashMap, LtSlamHybridMapPoint, RootKey};
use crate::math::{add3, dot3, is_finite3, norm_sq3, scale3, sub3, sym_eigen_3x3};

const PLANE_RADIUS_MULTIPLIER_SQ: f64 = 9.0; // radius_k = 3.0
const SIGMA_GATE_SQ: f64 = 9.0; // sigma_num = 3.0

/// Compact probabilistic plane pre-contracting the constant `(-normal)` block of the
/// 6x6 `[normal, center]` covariance:
/// `j^T C j = d^T C_nn d + c_vec . d + c_scalar` (`d = pt - center`),
/// cutting storage from 368 B (`LtSlamProbabilityPlane`) to 136 B and evaluation from
/// 72 FLOPs to 18 FLOPs with bit-exact algebraic equivalence.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct CompactPlane {
    pub normal: [f64; 3],
    pub center: [f64; 3],
    /// Upper triangle of `C_nn` with off-diagonals doubled: `[c00, 2*c01, 2*c02, c11, 2*c12, c22]`.
    pub nn_ut2: [f64; 6],
    /// `-2 * C_nc * normal`.
    pub c_vec: [f64; 3],
    /// `normal^T * C_cc * normal`.
    pub c_scalar: f64,
    pub radius_gate_sq: f64,
}

#[inline(always)]
pub(crate) fn eval_sym6_quad_ut2(u: &[f64; 21], v: [f64; 6]) -> f64 {
    let (v0, v1, v2, v3, v4, v5) = (v[0], v[1], v[2], v[3], v[4], v[5]);
    v0 * (u[0] * v0 + u[1] * v1 + u[2] * v2 + u[3] * v3 + u[4] * v4 + u[5] * v5)
        + v1 * (u[6] * v1 + u[7] * v2 + u[8] * v3 + u[9] * v4 + u[10] * v5)
        + v2 * (u[11] * v2 + u[12] * v3 + u[13] * v4 + u[14] * v5)
        + v3 * (u[15] * v3 + u[16] * v4 + u[17] * v5)
        + v4 * (u[18] * v4 + u[19] * v5)
        + v5 * (u[20] * v5)
}

impl CompactPlane {
    #[inline(always)]
    pub(crate) fn residual_variance_delta(
        &self,
        delta: [f64; 3],
        sensor_n_var: f64,
    ) -> f64 {
        let (d0, d1, d2) = (delta[0], delta[1], delta[2]);
        let u = &self.nn_ut2;
        let c = &self.c_vec;
        let q = d0 * (u[0] * d0 + u[1] * d1 + u[2] * d2 + c[0])
            + d1 * (u[3] * d1 + u[4] * d2 + c[1])
            + d2 * (u[5] * d2 + c[2])
            + self.c_scalar;
        q + sensor_n_var
    }
}

#[derive(Clone, Copy)]
pub(crate) struct PlaneMatchQuery<'a> {
    pub pt_world: [f64; 3],
    pub pt_imu: [f64; 3],
    pub r_wb: &'a [[f64; 3]; 3],
    pub p06_ut2: &'a [f64; 21],
    pub sensor_iso: f64,
    pub sensor_aniso_diff: f64,
    pub sensor_ray_w: [f64; 3],
}

impl<'a> PlaneMatchQuery<'a> {
    #[inline(always)]
    fn sensor_var_along(&self, n: [f64; 3]) -> f64 {
        let base = self.sensor_iso * dot3(n, n);
        if self.sensor_aniso_diff != 0.0 {
            let dn = dot3(self.sensor_ray_w, n);
            base + self.sensor_aniso_diff * dn * dn
        } else {
            base
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct VoxelMapConfig {
    pub root_voxel_size_m: f64,
    pub max_layer: i32,
    pub min_plane_points: usize,
    pub update_stride: usize,
    pub max_points_per_cell: usize,
    pub max_points_per_voxel: usize,
    pub reduction_ratio: usize,
    pub map_range_m: f64,
    pub max_map_points: usize,
    pub plane_fit_rmse_threshold: f64,
    pub hybrid_enabled: bool,
}

impl Default for VoxelMapConfig {
    fn default() -> Self {
        Self {
            root_voxel_size_m: 1.0,
            max_layer: 3,
            min_plane_points: 5,
            update_stride: 5,
            max_points_per_cell: 100,
            max_points_per_voxel: 128,
            reduction_ratio: 4,
            map_range_m: 0.0,
            max_map_points: 0,
            plane_fit_rmse_threshold: 0.05,
            hybrid_enabled: false,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct StoredPoint {
    pos: [f64; 3],
    cov: [f64; 9],
    intensity: f32,
}

impl StoredPoint {
    #[inline]
    fn to_hybrid(self) -> LtSlamHybridMapPoint {
        LtSlamHybridMapPoint {
            position: self.pos,
            covariance: self.cov,
        }
    }

    #[inline]
    fn to_lt_point(self) -> LtSlamPoint {
        LtSlamPoint {
            x: self.pos[0] as f32,
            y: self.pos[1] as f32,
            z: self.pos[2] as f32,
            intensity: self.intensity,
            ..Default::default()
        }
    }
}

#[inline(always)]
fn fast_floor_i64(x: f64) -> i64 {
    let i = x as i64;
    i - i64::from(x < (i as f64))
}

#[inline(always)]
fn root_key_inv(p: [f64; 3], inv_voxel_size: f64) -> RootKey {
    [
        fast_floor_i64(p[0] * inv_voxel_size),
        fast_floor_i64(p[1] * inv_voxel_size),
        fast_floor_i64(p[2] * inv_voxel_size),
    ]
}

/// Pack root coordinates in `[-1_048_576, 1_048_575]` (`±1,000 km` at 1 m root voxel)
/// into a compact `u64` for L2-resident `FastHashMap<u64, u32>` lookup.
#[inline(always)]
fn pack_root_key(key: RootKey) -> Option<u64> {
    const BIAS: i64 = 1 << 20;
    const LIMIT: i64 = 1 << 21;
    let bx = key[0].wrapping_add(BIAS);
    let by = key[1].wrapping_add(BIAS);
    let bz = key[2].wrapping_add(BIAS);
    if (bx | by | bz) >= 0 && bx < LIMIT && by < LIMIT && bz < LIMIT {
        Some(((bx as u64) << 42) | ((by as u64) << 21) | (bz as u64))
    } else {
        None
    }
}

#[inline]
fn root_center(key: RootKey, voxel_size: f64) -> [f64; 3] {
    [
        (key[0] as f64 + 0.5) * voxel_size,
        (key[1] as f64 + 0.5) * voxel_size,
        (key[2] as f64 + 0.5) * voxel_size,
    ]
}

#[inline]
fn box_distance_squared(query: [f64; 3], minimum: [f64; 3], maximum: [f64; 3]) -> f64 {
    let mut d2 = 0.0_f64;
    for a in 0..3 {
        let clamped = query[a].max(minimum[a]).min(maximum[a]);
        let diff = clamped - query[a];
        d2 += diff * diff;
    }
    d2
}

#[inline]
fn expand_bounds(min_b: &mut [f64; 3], max_b: &mut [f64; 3], p: [f64; 3]) {
    for a in 0..3 {
        min_b[a] = min_b[a].min(p[a]);
        max_b[a] = max_b[a].max(p[a]);
    }
}

#[derive(Clone, Debug)]
struct VoxelOctoNode {
    layer: i32,
    center: [f64; 3],
    quarter_length: f64,
    points: Vec<StoredPoint>,
    pv_center: Option<StoredPoint>,
    grid_points: Vec<LtSlamHybridMapPoint>,
    min_bound: [f64; 3],
    max_bound: [f64; 3],
    plane: Option<CompactPlane>,
    init_octo: bool,
    init_grids: bool,
    update_enable: bool,
    all_points_num: usize,
    new_points_num: usize,
    snapshot_points: usize,
    children: [Option<Box<VoxelOctoNode>>; 8],
}

impl VoxelOctoNode {
    fn new(layer: i32, center: [f64; 3], quarter_length: f64) -> Self {
        Self {
            layer,
            center,
            quarter_length,
            points: Vec::new(),
            pv_center: None,
            grid_points: Vec::new(),
            min_bound: [f64::INFINITY; 3],
            max_bound: [f64::NEG_INFINITY; 3],
            plane: None,
            init_octo: false,
            init_grids: false,
            update_enable: true,
            all_points_num: 0,
            new_points_num: 0,
            snapshot_points: 0,
            children: Default::default(),
        }
    }

    #[inline]
    fn recompute_snapshot_points(&mut self, hybrid_enabled: bool) {
        self.snapshot_points = if self.plane.is_some() || self.children.iter().all(|c| c.is_none())
        {
            if hybrid_enabled && !self.grid_points.is_empty() {
                self.grid_points.len()
            } else {
                usize::from(self.pv_center.is_some())
            }
        } else {
            self.children.iter().flatten().map(|c| c.snapshot_points).sum()
        };
    }

    #[inline]
    fn update_pv_center(&mut self, pt: &StoredPoint) {
        expand_bounds(&mut self.min_bound, &mut self.max_bound, pt.pos);
        let replace = match self.pv_center {
            None => true,
            Some(prev) => norm_sq3(sub3(pt.pos, self.center)) < norm_sq3(sub3(prev.pos, self.center)),
        };
        if replace {
            self.pv_center = Some(*pt);
        }
    }

    fn fit_plane(&mut self, max_rmse: f64) {
        let n = self.points.len();
        if n < 3 {
            self.plane = None;
            return;
        }
        let inv_n = 1.0 / (n as f64);
        let mut center = [0.0_f64; 3];
        for pt in &self.points {
            if !is_finite3(pt.pos) {
                self.plane = None;
                return;
            }
            center = add3(center, pt.pos);
        }
        center = scale3(center, inv_n);

        // Compute centered scatter directly to prevent precision loss at large coordinates.
        let mut s00 = 0.0_f64;
        let mut s01 = 0.0_f64;
        let mut s02 = 0.0_f64;
        let mut s11 = 0.0_f64;
        let mut s12 = 0.0_f64;
        let mut s22 = 0.0_f64;
        for pt in &self.points {
            let dx = pt.pos[0] - center[0];
            let dy = pt.pos[1] - center[1];
            let dz = pt.pos[2] - center[2];
            s00 += dx * dx;
            s01 += dx * dy;
            s02 += dx * dz;
            s11 += dy * dy;
            s12 += dy * dz;
            s22 += dz * dz;
        }
        let scatter = [
            [s00 * inv_n, s01 * inv_n, s02 * inv_n],
            [s01 * inv_n, s11 * inv_n, s12 * inv_n],
            [s02 * inv_n, s12 * inv_n, s22 * inv_n],
        ];
        let Some((evals, evecs)) = sym_eigen_3x3(&scatter) else {
            self.plane = None;
            return;
        };

        let l0 = evals[0].max(0.0);
        let max_abs_eval = evals[0].abs().max(evals[1].abs()).max(evals[2].abs()).max(1.0);
        let eigengap_tol = 64.0 * f64::EPSILON * max_abs_eval;
        let planar_threshold = max_rmse * max_rmse;
        if !(l0 < planar_threshold && (evals[1] - evals[0]) > eigengap_tol) {
            self.plane = None;
            return;
        }

        let u0 = [evecs[0][0], evecs[1][0], evecs[2][0]];
        let u1 = [evecs[0][1], evecs[1][1], evecs[2][1]];
        let u2 = [evecs[0][2], evecs[1][2], evecs[2][2]];
        let sign = if dot3(u0, center) > 0.0 { -1.0 } else { 1.0 };
        let normal = scale3(u0, sign);
        let radius = evals[2].max(0.0).sqrt();

        let c1 = sign * inv_n / (evals[0] - evals[1]);
        let c2 = sign * inv_n / (evals[0] - evals[2]);

        let mut cov_nn_11 = 0.0_f64;
        let mut cov_nn_22 = 0.0_f64;
        let mut cov_nn_12 = 0.0_f64;
        let mut cov_nn_21 = 0.0_f64;
        let mut cov_nc_1 = [0.0_f64; 3];
        let mut cov_nc_2 = [0.0_f64; 3];
        let mut cov_cc = [[0.0_f64; 3]; 3];

        for pt in &self.points {
            let delta = sub3(pt.pos, center);
            let d0 = dot3(u0, delta);
            let d1 = dot3(u1, delta);
            let d2 = dot3(u2, delta);
            let r1 = [
                c1 * (d1 * u0[0] + d0 * u1[0]),
                c1 * (d1 * u0[1] + d0 * u1[1]),
                c1 * (d1 * u0[2] + d0 * u1[2]),
            ];
            let r2 = [
                c2 * (d2 * u0[0] + d0 * u2[0]),
                c2 * (d2 * u0[1] + d0 * u2[1]),
                c2 * (d2 * u0[2] + d0 * u2[2]),
            ];
            let c = &pt.cov;
            let r1_cov = [
                r1[0] * c[0] + r1[1] * c[3] + r1[2] * c[6],
                r1[0] * c[1] + r1[1] * c[4] + r1[2] * c[7],
                r1[0] * c[2] + r1[1] * c[5] + r1[2] * c[8],
            ];
            let r2_cov = [
                r2[0] * c[0] + r2[1] * c[3] + r2[2] * c[6],
                r2[0] * c[1] + r2[1] * c[4] + r2[2] * c[7],
                r2[0] * c[2] + r2[1] * c[5] + r2[2] * c[8],
            ];
            cov_nn_11 += dot3(r1_cov, r1);
            cov_nn_22 += dot3(r2_cov, r2);
            cov_nn_12 += dot3(r1_cov, r2);
            cov_nn_21 += dot3(r2_cov, r1);
            cov_nc_1 = add3(cov_nc_1, r1_cov);
            cov_nc_2 = add3(cov_nc_2, r2_cov);
            for r in 0..3 {
                cov_cc[r][0] += c[r * 3];
                cov_cc[r][1] += c[r * 3 + 1];
                cov_cc[r][2] += c[r * 3 + 2];
            }
        }

        let inv_n2 = inv_n * inv_n;
        let nn = |r: usize, c: usize| -> f64 {
            cov_nn_11 * (u1[r] * u1[c])
                + cov_nn_12 * (u1[r] * u2[c])
                + cov_nn_21 * (u2[r] * u1[c])
                + cov_nn_22 * (u2[r] * u2[c])
        };
        let nn_ut2 = [
            nn(0, 0),
            nn(0, 1) + nn(1, 0),
            nn(0, 2) + nn(2, 0),
            nn(1, 1),
            nn(1, 2) + nn(2, 1),
            nn(2, 2),
        ];
        let k1 = -2.0 * inv_n * dot3(cov_nc_1, normal);
        let k2 = -2.0 * inv_n * dot3(cov_nc_2, normal);
        let c_vec = [
            k1 * u1[0] + k2 * u2[0],
            k1 * u1[1] + k2 * u2[1],
            k1 * u1[2] + k2 * u2[2],
        ];
        let (n0, n1, n2) = (normal[0], normal[1], normal[2]);
        let c_scalar = inv_n2
            * (n0
                * (cov_cc[0][0] * n0
                    + (cov_cc[0][1] + cov_cc[1][0]) * n1
                    + (cov_cc[0][2] + cov_cc[2][0]) * n2)
                + n1 * (cov_cc[1][1] * n1 + (cov_cc[1][2] + cov_cc[2][1]) * n2)
                + n2 * (cov_cc[2][2] * n2));
        if !(nn_ut2.iter().all(|v| v.is_finite())
            && is_finite3(c_vec)
            && c_scalar.is_finite()
            && cov_nc_1.iter().all(|v| v.is_finite())
            && cov_nc_2.iter().all(|v| v.is_finite()))
        {
            self.plane = None;
            return;
        }
        self.plane = Some(CompactPlane {
            normal,
            center,
            nn_ut2,
            c_vec,
            c_scalar,
            radius_gate_sq: PLANE_RADIUS_MULTIPLIER_SQ * radius * radius,
        });
    }

    #[inline]
    fn hybrid_cell_budget(&self, cfg: &VoxelMapConfig) -> (usize, f64) {
        let layer_u = self.layer.max(0) as u32;
        let denom = cfg.reduction_ratio.max(1).saturating_pow(layer_u).max(1);
        let max_pts = (cfg.max_points_per_voxel / denom).max(1);
        let scale = 1.0_f64 / ((1usize << layer_u.min(16)) as f64);
        let octo_size = cfg.root_voxel_size_m * scale;
        let sq_res = (octo_size * octo_size) / (max_pts as f64);
        (max_pts, sq_res)
    }

    fn init_candidate_points(&mut self, cfg: &VoxelMapConfig) {
        let (max_pts, sq_res) = self.hybrid_cell_budget(cfg);
        self.grid_points.clear();
        self.grid_points.reserve(max_pts.min(self.points.len()));
        for pt in &self.points {
            if self.grid_points.len() >= max_pts {
                break;
            }
            if self
                .grid_points
                .iter()
                .any(|gp| norm_sq3(sub3(gp.position, pt.pos)) < sq_res)
            {
                continue;
            }
            self.grid_points.push(pt.to_hybrid());
        }
        self.init_grids = true;
    }

    fn update_candidate_point(&mut self, pt: &StoredPoint, cfg: &VoxelMapConfig) {
        let (max_pts, sq_res) = self.hybrid_cell_budget(cfg);
        if self.grid_points.len() >= max_pts
            || self
                .grid_points
                .iter()
                .any(|gp| norm_sq3(sub3(gp.position, pt.pos)) < sq_res)
        {
            return;
        }
        self.grid_points.push(pt.to_hybrid());
    }

    #[inline]
    fn clear_candidate_points(&mut self) {
        self.grid_points = Vec::new();
        self.init_grids = false;
    }

    fn subdivide(&mut self, cfg: &VoxelMapConfig) {
        let pts = std::mem::take(&mut self.points);
        let c = self.center;
        let child_layer = self.layer + 1;
        let child_quarter = 0.5 * self.quarter_length;

        for pt in pts {
            let lx = usize::from(pt.pos[0] > c[0]);
            let ly = usize::from(pt.pos[1] > c[1]);
            let lz = usize::from(pt.pos[2] > c[2]);
            let idx = lx * 4 + ly * 2 + lz;
            let child = self.children[idx].get_or_insert_with(|| {
                let cx = c[0] + (if lx == 1 { 1.0 } else { -1.0 }) * self.quarter_length;
                let cy = c[1] + (if ly == 1 { 1.0 } else { -1.0 }) * self.quarter_length;
                let cz = c[2] + (if lz == 1 { 1.0 } else { -1.0 }) * self.quarter_length;
                Box::new(VoxelOctoNode::new(child_layer, [cx, cy, cz], child_quarter))
            });
            child.update_pv_center(&pt);
            child.points.push(pt);
            child.all_points_num += 1;
            child.new_points_num += 1;
        }

        for child in self.children.iter_mut().flatten() {
            if child.points.len() > cfg.min_plane_points {
                child.initialize(cfg);
            } else {
                child.recompute_snapshot_points(cfg.hybrid_enabled);
            }
        }
        self.recompute_snapshot_points(cfg.hybrid_enabled);
    }

    fn initialize(&mut self, cfg: &VoxelMapConfig) {
        if self.points.len() <= cfg.min_plane_points {
            self.recompute_snapshot_points(cfg.hybrid_enabled);
            return;
        }
        self.fit_plane(cfg.plane_fit_rmse_threshold);
        if self.plane.is_some() {
            if cfg.hybrid_enabled && !self.init_grids {
                self.init_candidate_points(cfg);
            }
            if self.all_points_num >= cfg.max_points_per_cell {
                self.update_enable = false;
                self.points = Vec::new();
            }
        } else if self.layer < cfg.max_layer - 1 {
            self.subdivide(cfg);
            if cfg.hybrid_enabled && self.init_grids {
                self.clear_candidate_points();
            }
        } else if cfg.hybrid_enabled && !self.init_grids {
            self.init_candidate_points(cfg);
        }
        self.init_octo = true;
        self.new_points_num = 0;
        self.recompute_snapshot_points(cfg.hybrid_enabled);
    }

    fn update(&mut self, pt: StoredPoint, cfg: &VoxelMapConfig) {
        self.update_pv_center(&pt);
        if !self.init_octo {
            self.points.push(pt);
            self.all_points_num += 1;
            self.new_points_num += 1;
            if self.points.len() > cfg.min_plane_points {
                self.initialize(cfg);
            } else {
                self.recompute_snapshot_points(cfg.hybrid_enabled);
            }
            return;
        }

        if self.plane.is_some() {
            if cfg.hybrid_enabled && self.init_grids {
                self.update_candidate_point(&pt, cfg);
            }
            if self.update_enable {
                self.points.push(pt);
                self.all_points_num += 1;
                self.new_points_num += 1;
                if self.new_points_num > cfg.update_stride {
                    self.fit_plane(cfg.plane_fit_rmse_threshold);
                    self.new_points_num = 0;
                }
                if self.all_points_num >= cfg.max_points_per_cell {
                    self.update_enable = false;
                    if self.plane.is_some() {
                        self.points = Vec::new();
                    }
                }
            }
            self.recompute_snapshot_points(cfg.hybrid_enabled);
            return;
        }

        if self.layer < cfg.max_layer - 1 {
            if cfg.hybrid_enabled && self.init_grids {
                self.clear_candidate_points();
            }
            // Redistribute accumulated points into children when a coarse plane breaks on revisit
            // instead of wiping up to max_points_per_cell historical surface samples.
            let carried = std::mem::take(&mut self.points);
            for old_pt in carried {
                self.insert_into_child(old_pt, cfg);
            }
            self.insert_into_child(pt, cfg);
            self.recompute_snapshot_points(cfg.hybrid_enabled);
        } else {
            if self.update_enable {
                self.points.push(pt);
                self.all_points_num += 1;
                self.new_points_num += 1;
                if self.new_points_num > cfg.update_stride {
                    self.fit_plane(cfg.plane_fit_rmse_threshold);
                    self.new_points_num = 0;
                }
                if self.all_points_num >= cfg.max_points_per_cell {
                    self.update_enable = false;
                }
            }
            if cfg.hybrid_enabled {
                if self.init_grids {
                    self.update_candidate_point(&pt, cfg);
                } else {
                    self.init_candidate_points(cfg);
                }
            }
            if !self.update_enable {
                self.points = Vec::new();
            }
            self.recompute_snapshot_points(cfg.hybrid_enabled);
        }
    }

    fn insert_into_child(&mut self, pt: StoredPoint, cfg: &VoxelMapConfig) {
        let c = self.center;
        let lx = usize::from(pt.pos[0] > c[0]);
        let ly = usize::from(pt.pos[1] > c[1]);
        let lz = usize::from(pt.pos[2] > c[2]);
        let idx = lx * 4 + ly * 2 + lz;
        let child = self.children[idx].get_or_insert_with(|| {
            let cx = c[0] + (if lx == 1 { 1.0 } else { -1.0 }) * self.quarter_length;
            let cy = c[1] + (if ly == 1 { 1.0 } else { -1.0 }) * self.quarter_length;
            let cz = c[2] + (if lz == 1 { 1.0 } else { -1.0 }) * self.quarter_length;
            Box::new(VoxelOctoNode::new(
                self.layer + 1,
                [cx, cy, cz],
                0.5 * self.quarter_length,
            ))
        });
        child.update(pt, cfg);
    }

    #[cfg(test)]
    fn count_snapshot_points(&self, hybrid_enabled: bool) -> usize {
        if self.plane.is_some() || self.children.iter().all(|c| c.is_none()) {
            if hybrid_enabled && !self.grid_points.is_empty() {
                return self.grid_points.len();
            }
            return usize::from(self.pv_center.is_some());
        }
        let mut total = 0usize;
        for child in self.children.iter().flatten() {
            total += child.count_snapshot_points(hybrid_enabled);
        }
        total
    }

    fn collect_snapshot_points(
        &self,
        hybrid_enabled: bool,
        out_buf: &mut [LtSlamPoint],
        cursor: &mut usize,
    ) {
        if *cursor >= out_buf.len() {
            return;
        }
        if self.plane.is_some() || self.children.iter().all(|c| c.is_none()) {
            if hybrid_enabled && !self.grid_points.is_empty() {
                for gp in &self.grid_points {
                    if *cursor >= out_buf.len() {
                        return;
                    }
                    out_buf[*cursor] = LtSlamPoint {
                        x: gp.position[0] as f32,
                        y: gp.position[1] as f32,
                        z: gp.position[2] as f32,
                        ..Default::default()
                    };
                    *cursor += 1;
                }
            } else if let Some(pt) = self.pv_center {
                out_buf[*cursor] = pt.to_lt_point();
                *cursor += 1;
            }
            return;
        }
        for child in self.children.iter().flatten() {
            child.collect_snapshot_points(hybrid_enabled, out_buf, cursor);
            if *cursor >= out_buf.len() {
                return;
            }
        }
    }

    fn match_plane_best(
        &self,
        q: &PlaneMatchQuery<'_>,
        max_layer: i32,
        best_ll: &mut f64,
        best: &mut Option<(CompactPlane, [f64; 3], f64, f64)>,
    ) {
        if let Some(ref plane) = self.plane {
            let delta = sub3(q.pt_world, plane.center);
            let n = plane.normal;
            let pd = dot3(n, delta);
            let tangent_d2 = (norm_sq3(delta) - pd * pd).max(0.0);
            if tangent_d2 > plane.radius_gate_sq {
                return;
            }
            let sensor_n_var = q.sensor_var_along(n);
            let res_var = plane.residual_variance_delta(delta, sensor_n_var);
            if !(res_var > 0.0) || !res_var.is_finite() {
                return;
            }
            // Exact lazy scalar pose variance: `n^T (J P_06 J^T) n = h^T P_06 h`, where
            // `h = [dr, n]` with `dr = p_imu x (R_wb^T n)` — reused directly in HTH accumulation.
            let r_wb = q.r_wb;
            let nr0 = n[0] * r_wb[0][0] + n[1] * r_wb[1][0] + n[2] * r_wb[2][0];
            let nr1 = n[0] * r_wb[0][1] + n[1] * r_wb[1][1] + n[2] * r_wb[2][1];
            let nr2 = n[0] * r_wb[0][2] + n[1] * r_wb[1][2] + n[2] * r_wb[2][2];
            let px = q.pt_imu[0];
            let py = q.pt_imu[1];
            let pz = q.pt_imu[2];
            let dr = [
                py * nr2 - pz * nr1,
                pz * nr0 - px * nr2,
                px * nr1 - py * nr0,
            ];
            let pose_var = eval_sym6_quad_ut2(q.p06_ut2, [dr[0], dr[1], dr[2], n[0], n[1], n[2]]);
            let assoc_var = res_var + pose_var;
            if !assoc_var.is_finite()
                || !(assoc_var > 0.0)
                || pd * pd >= SIGMA_GATE_SQ * assoc_var
            {
                return;
            }
            let ll = -0.5 * (assoc_var.ln() + (pd * pd) / assoc_var);
            if ll > *best_ll {
                *best_ll = ll;
                *best = Some((*plane, dr, pd, res_var));
            }
            return;
        }
        if !self.init_octo || self.layer >= max_layer - 1 {
            return;
        }
        for child in self.children.iter().flatten() {
            child.match_plane_best(q, max_layer, best_ll, best);
        }
    }

    fn count_hybrid_candidates(&self, max_layer: i32) -> usize {
        if self.plane.is_some() || !self.init_octo || self.layer >= max_layer - 1 {
            let mut count = usize::from(self.pv_center.is_some());
            if self.init_grids && !self.grid_points.is_empty() {
                count += self.grid_points.len();
            } else if !self.init_octo || !self.init_grids {
                count += self.points.len();
            }
            return count;
        }
        self.children
            .iter()
            .flatten()
            .map(|c| c.count_hybrid_candidates(max_layer))
            .sum()
    }

    fn match_hybrid_point_best(
        &self,
        pt_world: [f64; 3],
        max_layer: i32,
        prune: bool,
        best_d2: &mut f64,
        best_target: &mut Option<LtSlamHybridMapPoint>,
        searched_points: &mut usize,
    ) {
        if prune && self.min_bound[0] <= self.max_bound[0] {
            if box_distance_squared(pt_world, self.min_bound, self.max_bound) >= *best_d2 {
                // Keep discretization denominator identical between pruned and exact search.
                *searched_points += self.count_hybrid_candidates(max_layer);
                return;
            }
        }

        let scan_candidate =
            |cand: &LtSlamHybridMapPoint,
             best_d2: &mut f64,
             best_target: &mut Option<LtSlamHybridMapPoint>,
             searched_points: &mut usize| {
                *searched_points += 1;
                let d2 = norm_sq3(sub3(cand.position, pt_world));
                if d2 < *best_d2 {
                    *best_d2 = d2;
                    *best_target = Some(*cand);
                }
            };

        if self.plane.is_some() || !self.init_octo || self.layer >= max_layer - 1 {
            if let Some(ref pv) = self.pv_center {
                scan_candidate(&pv.to_hybrid(), best_d2, best_target, searched_points);
            }
            if self.init_grids && !self.grid_points.is_empty() {
                for gp in &self.grid_points {
                    scan_candidate(gp, best_d2, best_target, searched_points);
                }
            } else if !self.init_octo || !self.init_grids {
                for sp in &self.points {
                    scan_candidate(&sp.to_hybrid(), best_d2, best_target, searched_points);
                }
            }
            return;
        }

        for child in self.children.iter().flatten() {
            child.match_hybrid_point_best(
                pt_world,
                max_layer,
                prune,
                best_d2,
                best_target,
                searched_points,
            );
        }
    }
}

/// Independent GenZ-LIO-style probabilistic voxel map backed by compact
/// hash-indexed root octrees stored in a contiguous dense arena (`nodes`).
pub struct VoxelMap {
    config: VoxelMapConfig,
    inv_root_voxel_size: f64,
    root_index: FastHashMap<u64, u32>,
    overflow_index: FastHashMap<RootKey, u32>,
    nodes: Vec<VoxelOctoNode>,
    node_keys: Vec<RootKey>,
    leaf_count: usize,
    last_pos: [f64; 3],
}

impl VoxelMap {
    pub fn new(config: VoxelMapConfig) -> Result<Self, &'static str> {
        if !config.root_voxel_size_m.is_finite()
            || !(config.root_voxel_size_m > 0.0)
            || config.max_layer < 1
            || config.max_layer > 5
            || config.max_points_per_cell < 6
            || !config.plane_fit_rmse_threshold.is_finite()
            || !(config.plane_fit_rmse_threshold > 0.0)
            || !config.map_range_m.is_finite()
        {
            return Err("invalid VoxelMapConfig");
        }
        Ok(Self {
            inv_root_voxel_size: 1.0 / config.root_voxel_size_m,
            config,
            root_index: FastHashMap::default(),
            overflow_index: FastHashMap::default(),
            nodes: Vec::new(),
            node_keys: Vec::new(),
            leaf_count: 0,
            last_pos: [0.0; 3],
        })
    }

    #[inline]
    pub fn config(&self) -> &VoxelMapConfig {
        &self.config
    }

    pub fn reset(&mut self) {
        self.root_index.clear();
        self.overflow_index.clear();
        self.nodes.clear();
        self.node_keys.clear();
        self.leaf_count = 0;
        self.last_pos = [0.0; 3];
    }

    #[inline]
    pub fn root_count(&self) -> usize {
        self.nodes.len()
    }

    #[inline(always)]
    fn get_node(&self, key: RootKey) -> Option<&VoxelOctoNode> {
        let idx = match pack_root_key(key) {
            Some(pk) => *self.root_index.get(&pk)? as usize,
            None => *self.overflow_index.get(&key)? as usize,
        };
        Some(&self.nodes[idx])
    }

    #[inline(always)]
    fn get_or_insert_node_idx(&mut self, key: RootKey, init_cap: usize) -> usize {
        let vs = self.config.root_voxel_size_m;
        if let Some(pk) = pack_root_key(key) {
            if let Some(&idx) = self.root_index.get(&pk) {
                return idx as usize;
            }
            let idx = self.nodes.len();
            let mut node = VoxelOctoNode::new(0, root_center(key, vs), 0.25 * vs);
            if init_cap > 0 {
                node.points.reserve(init_cap);
            }
            self.nodes.push(node);
            self.node_keys.push(key);
            self.root_index.insert(pk, idx as u32);
            idx
        } else {
            if let Some(&idx) = self.overflow_index.get(&key) {
                return idx as usize;
            }
            let idx = self.nodes.len();
            let mut node = VoxelOctoNode::new(0, root_center(key, vs), 0.25 * vs);
            if init_cap > 0 {
                node.points.reserve(init_cap);
            }
            self.nodes.push(node);
            self.node_keys.push(key);
            self.overflow_index.insert(key, idx as u32);
            idx
        }
    }

    fn remove_node_by_key(&mut self, key: RootKey) -> bool {
        let idx = match pack_root_key(key) {
            Some(pk) => match self.root_index.remove(&pk) {
                Some(i) => i as usize,
                None => return false,
            },
            None => match self.overflow_index.remove(&key) {
                Some(i) => i as usize,
                None => return false,
            },
        };
        let removed_snaps = self.nodes[idx].snapshot_points;
        let last_idx = self.nodes.len() - 1;
        self.nodes.swap_remove(idx);
        self.node_keys.swap_remove(idx);
        if idx < last_idx {
            let moved_key = self.node_keys[idx];
            match pack_root_key(moved_key) {
                Some(pk) => {
                    self.root_index.insert(pk, idx as u32);
                }
                None => {
                    self.overflow_index.insert(moved_key, idx as u32);
                }
            }
        }
        self.leaf_count = self.leaf_count.saturating_sub(removed_snaps);
        true
    }

    pub fn add(
        &mut self,
        points: &[LtSlamPoint],
        covs_row_major: Option<&[f64]>,
    ) -> Result<usize, &'static str> {
        if points.is_empty() {
            return Ok(0);
        }
        if let Some(covs) = covs_row_major {
            if covs.len() != points.len() * 9 {
                return Err("voxel_map covariance count must equal point count");
            }
        }
        let inv_vs = self.inv_root_voxel_size;
        let is_initial = self.nodes.is_empty();
        let cfg = self.config;

        if is_initial {
            // Two-pass L2-resident CSR grouping + parallel root materialization & plane fit:
            // Pass 1 maps finite points to dense root IDs (`u32`, 400 KB for 100k pts) without
            // touching the 7.2 MB covariance buffer or allocating per-root `Vec`s.
            let n_pts = points.len();
            let est_roots = (n_pts / 16).max(64);
            self.root_index.reserve(est_roots);
            self.nodes.reserve(est_roots);
            self.node_keys.reserve(est_roots);

            let mut pt_root = vec![u32::MAX; n_pts];
            let mut counts: Vec<u32> = Vec::with_capacity(est_roots);
            let mut last_key = [i64::MIN; 3];
            let mut last_idx = usize::MAX;
            for (i, pt) in points.iter().enumerate() {
                let pos = [pt.x as f64, pt.y as f64, pt.z as f64];
                if !is_finite3(pos) {
                    continue;
                }
                let key = root_key_inv(pos, inv_vs);
                let idx = if key == last_key && last_idx < self.nodes.len() {
                    last_idx
                } else {
                    let found = self.get_or_insert_node_idx(key, 0);
                    if found >= counts.len() {
                        counts.resize(found + 1, 0);
                    }
                    last_key = key;
                    last_idx = found;
                    found
                };
                pt_root[i] = idx as u32;
                counts[idx] += 1;
            }

            let num_roots = self.nodes.len();
            let mut offsets = vec![0usize; num_roots + 1];
            let mut total_valid = 0usize;
            for r in 0..num_roots {
                offsets[r] = total_valid;
                total_valid += counts[r] as usize;
            }
            offsets[num_roots] = total_valid;

            // Pass 2: scatter 4-byte point indices into contiguous CSR buckets (fits in L2).
            let mut cursor = offsets[..num_roots].to_vec();
            let mut grouped = vec![0u32; total_valid];
            for (i, &r_u32) in pt_root.iter().enumerate() {
                if r_u32 != u32::MAX {
                    let r = r_u32 as usize;
                    let pos = cursor[r];
                    grouped[pos] = i as u32;
                    cursor[r] = pos + 1;
                }
            }

            // Pass 3: parallelize exact-capacity point ingestion, covariance copy, and octree
            // plane fitting across all worker threads with zero reallocations.
            let offsets_ref = &offsets;
            let grouped_ref = &grouped;
            crate::worker_pool::parallel_for_chunks(&mut self.nodes, 16, |start, chunk| {
                for (local_r, node) in chunk.iter_mut().enumerate() {
                    let r = start + local_r;
                    let s = offsets_ref[r];
                    let e = offsets_ref[r + 1];
                    let cnt = e - s;
                    if cnt == 0 {
                        continue;
                    }
                    // Leave headroom for incremental updates on cells that remain mutable;
                    // cells already at `max_points_per_cell` freeze immediately after init.
                    let cap = if cnt < cfg.max_points_per_cell {
                        (cnt + cfg.update_stride + 12).min(cfg.max_points_per_cell)
                    } else {
                        cnt
                    };
                    node.points.reserve(cap);
                    for &pi_u32 in &grouped_ref[s..e] {
                        let pi = pi_u32 as usize;
                        let pt = points[pi];
                        let pos = [pt.x as f64, pt.y as f64, pt.z as f64];
                        let cov = match covs_row_major {
                            Some(slice) => {
                                let base = pi * 9;
                                [
                                    slice[base],
                                    slice[base + 1],
                                    slice[base + 2],
                                    slice[base + 3],
                                    slice[base + 4],
                                    slice[base + 5],
                                    slice[base + 6],
                                    slice[base + 7],
                                    slice[base + 8],
                                ]
                            }
                            None => [0.0_f64; 9],
                        };
                        let sp = StoredPoint {
                            pos,
                            cov,
                            intensity: pt.intensity,
                        };
                        node.update_pv_center(&sp);
                        node.points.push(sp);
                    }
                    node.all_points_num = cnt;
                    node.new_points_num = cnt;
                    if cnt > cfg.min_plane_points {
                        node.initialize(&cfg);
                    } else {
                        node.recompute_snapshot_points(cfg.hybrid_enabled);
                    }
                }
            });
            self.leaf_count = self.nodes.iter().map(|n| n.snapshot_points).sum();
        } else {
            let mut last_key = [i64::MIN; 3];
            let mut last_idx = usize::MAX;
            for (i, pt) in points.iter().enumerate() {
                let pos = [pt.x as f64, pt.y as f64, pt.z as f64];
                if !is_finite3(pos) {
                    continue;
                }
                let cov = match covs_row_major {
                    Some(slice) => {
                        let mut c = [0.0_f64; 9];
                        c.copy_from_slice(&slice[i * 9..(i + 1) * 9]);
                        c
                    }
                    None => [0.0_f64; 9],
                };
                let sp = StoredPoint {
                    pos,
                    cov,
                    intensity: pt.intensity,
                };
                let key = root_key_inv(pos, inv_vs);
                let idx = if key == last_key && last_idx < self.nodes.len() {
                    last_idx
                } else {
                    let found = self.get_or_insert_node_idx(key, 0);
                    last_key = key;
                    last_idx = found;
                    found
                };
                let node = &mut self.nodes[idx];
                let before = node.snapshot_points;
                node.update(sp, &cfg);
                self.leaf_count = self.leaf_count - before + node.snapshot_points;
            }
        }

        if cfg.max_map_points > 0 && self.leaf_count > cfg.max_map_points {
            let pos = self.last_pos;
            let mut ranked: Vec<(f64, RootKey, usize)> = self
                .nodes
                .iter()
                .zip(self.node_keys.iter())
                .map(|(node, &k)| (norm_sq3(sub3(node.center, pos)), k, node.snapshot_points))
                .collect();
            ranked.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
            let mut kept = 0usize;
            let mut drop_from = ranked.len();
            for (idx, &(_, _, cnt)) in ranked.iter().enumerate() {
                if kept + cnt <= cfg.max_map_points || kept == 0 {
                    kept += cnt;
                } else {
                    drop_from = idx;
                    break;
                }
            }
            for &(_, key, _) in &ranked[drop_from..] {
                self.remove_node_by_key(key);
            }
        }
        Ok(points.len())
    }

    pub fn remove_far(&mut self, current_pos: [f64; 3]) -> usize {
        if !is_finite3(current_pos) {
            return 0;
        }
        self.last_pos = current_pos;
        if !(self.config.map_range_m > 0.0) {
            return 0;
        }
        let r2 = self.config.map_range_m * self.config.map_range_m;
        let before = self.nodes.len();
        let mut i = 0usize;
        while i < self.nodes.len() {
            if norm_sq3(sub3(self.nodes[i].center, current_pos)) < r2 {
                i += 1;
            } else {
                let key = self.node_keys[i];
                self.remove_node_by_key(key);
            }
        }
        before.saturating_sub(self.nodes.len())
    }

    #[inline]
    pub fn valid_num(&self) -> usize {
        self.leaf_count
    }

    pub fn snapshot_into(&self, out_buf: &mut [LtSlamPoint]) -> usize {
        let hybrid = self.config.hybrid_enabled;
        let mut cursor = 0usize;
        for node in &self.nodes {
            node.collect_snapshot_points(hybrid, out_buf, &mut cursor);
            if cursor >= out_buf.len() {
                break;
            }
        }
        cursor
    }

    pub(crate) fn match_plane_query(
        &self,
        q: &PlaneMatchQuery<'_>,
    ) -> Option<(CompactPlane, [f64; 3], f64, f64)> {
        let vs = self.config.root_voxel_size_m;
        let max_layer = self.config.max_layer;
        let pt_world = q.pt_world;
        let root = root_key_inv(pt_world, self.inv_root_voxel_size);
        let mut best_ll = f64::NEG_INFINITY;
        let mut best = None;

        if let Some(node) = self.get_node(root) {
            node.match_plane_best(q, max_layer, &mut best_ll, &mut best);
        }
        if best.is_some() {
            return best;
        }

        // Check nearest outer-quarter face neighbor when own root yielded no valid plane.
        let center = root_center(root, vs);
        let q_len = 0.25 * vs;
        let mut closest_face = vs;
        let mut near_axis: Option<(usize, i64)> = None;
        for a in 0..3 {
            let shift = if pt_world[a] > center[a] + q_len {
                1_i64
            } else if pt_world[a] < center[a] - q_len {
                -1_i64
            } else {
                0_i64
            };
            if shift == 0 {
                continue;
            }
            let boundary = if shift > 0 {
                (root[a] + shift) as f64 * vs
            } else {
                root[a] as f64 * vs
            };
            let dist = (boundary - pt_world[a]).abs();
            if dist < closest_face {
                closest_face = dist;
                near_axis = Some((a, shift));
            }
        }
        if let Some((axis, shift)) = near_axis {
            let mut near_root = root;
            near_root[axis] += shift;
            if let Some(node) = self.get_node(near_root) {
                node.match_plane_best(q, max_layer, &mut best_ll, &mut best);
            }
        }
        best
    }

    #[cfg(test)]
    pub(crate) fn match_plane(
        &self,
        pt_world: [f64; 3],
        pose_cov: &[[f64; 3]; 3],
        sensor_cov: &[f64; 9],
    ) -> Option<(CompactPlane, f64, f64)> {
        let eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let p06_ut2 = [
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0,
            pose_cov[0][0],
            pose_cov[0][1] + pose_cov[1][0],
            pose_cov[0][2] + pose_cov[2][0],
            pose_cov[1][1],
            pose_cov[1][2] + pose_cov[2][1],
            pose_cov[2][2],
        ];
        let q = PlaneMatchQuery {
            pt_world,
            pt_imu: [0.0; 3],
            r_wb: &eye,
            p06_ut2: &p06_ut2,
            sensor_iso: sensor_cov[0],
            sensor_aniso_diff: 0.0,
            sensor_ray_w: [0.0; 3],
        };
        self.match_plane_query(&q)
            .map(|(plane, _dr, pd, res_var)| (plane, pd, res_var))
    }

    pub(crate) fn match_hybrid_point(
        &self,
        pt_world: [f64; 3],
        max_dist2: f64,
        prune: bool,
    ) -> Option<(LtSlamHybridMapPoint, usize, usize)> {
        let vs = self.config.root_voxel_size_m;
        let max_layer = self.config.max_layer;
        let root = root_key_inv(pt_world, self.inv_root_voxel_size);
        let center = root_center(root, vs);
        let q = 0.25 * vs;

        let mut best_d2 = max_dist2;
        let mut best_target = None;
        let mut visited_roots = 0usize;
        let mut searched_points = 0usize;

        let mut check_root = |key: RootKey| {
            if let Some(node) = self.get_node(key) {
                visited_roots += 1;
                node.match_hybrid_point_best(
                    pt_world,
                    max_layer,
                    prune,
                    &mut best_d2,
                    &mut best_target,
                    &mut searched_points,
                );
            }
        };

        check_root(root);
        for a in 0..3 {
            let shift = if pt_world[a] > center[a] + q {
                1_i64
            } else if pt_world[a] < center[a] - q {
                -1_i64
            } else {
                0_i64
            };
            if shift != 0 {
                let mut near = root;
                near[a] += shift;
                check_root(near);
            }
        }

        best_target.map(|t| (t, visited_roots, searched_points))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: f32, y: f32, z: f32) -> LtSlamPoint {
        LtSlamPoint {
            x,
            y,
            z,
            ..Default::default()
        }
    }

    fn exact_count(vm: &VoxelMap) -> usize {
        vm.nodes
            .iter()
            .map(|n| n.count_snapshot_points(vm.config.hybrid_enabled))
            .sum()
    }

    // Incremental leaf_count matches recursive count across init, subdivision, revisit plane break,
    // budget pruning, remove_far, and reset for both hybrid=false and hybrid=true.
    #[test]
    fn incremental_leaf_count() {
        for hybrid in [false, true] {
            let mut vm = VoxelMap::new(VoxelMapConfig {
                root_voxel_size_m: 1.0,
                max_layer: 3,
                min_plane_points: 5,
                update_stride: 3,
                max_points_per_cell: 30,
                map_range_m: 10.0,
                max_map_points: 180,
                hybrid_enabled: hybrid,
                ..Default::default()
            })
            .unwrap();

            // Initial flat patch + L-corner root that subdivides immediately.
            let mut init_pts = Vec::new();
            for ix in 0..4 {
                for iy in 0..4 {
                    init_pts.push(pt(0.1 + ix as f32 * 0.15, 0.1 + iy as f32 * 0.15, 0.05));
                    init_pts.push(pt(2.1 + ix as f32 * 0.15, 0.1 + iy as f32 * 0.15, 0.05));
                }
            }
            for iz in 0..4 {
                for iy in 0..4 {
                    init_pts.push(pt(2.85, 0.1 + iy as f32 * 0.15, 0.25 + iz as f32 * 0.15));
                }
            }
            vm.add(&init_pts, None).unwrap();
            assert_eq!(vm.valid_num(), exact_count(&vm));

            // Revisit flat root [0, 1)^3 with orthogonal wall points to break coarse plane into children.
            let mut break_pts = Vec::new();
            for iz in 1..=6 {
                for iy in 0..3 {
                    break_pts.push(pt(0.85, 0.2 + iy as f32 * 0.2, 0.15 * iz as f32));
                }
            }
            vm.add(&break_pts, None).unwrap();
            assert_eq!(vm.valid_num(), exact_count(&vm));

            // Add far roots to exercise max_map_points eviction + remove_far.
            let mut more = Vec::new();
            for rx in [4.0_f32, 6.0, 8.0] {
                for ix in 0..8 {
                    for iy in 0..8 {
                        more.push(pt(rx + 0.05 + ix as f32 * 0.1, 0.05 + iy as f32 * 0.1, 0.05));
                    }
                }
            }
            vm.add(&more, None).unwrap();
            assert_eq!(vm.valid_num(), exact_count(&vm));
            assert!(vm.valid_num() <= 180);

            vm.remove_far([5.0, 0.0, 0.0]);
            assert_eq!(vm.valid_num(), exact_count(&vm));

            vm.reset();
            assert_eq!(vm.valid_num(), 0);
            assert_eq!(exact_count(&vm), 0);
        }
    }
}
