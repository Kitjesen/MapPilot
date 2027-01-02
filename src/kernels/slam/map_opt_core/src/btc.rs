//! BTC / STD 3D Binary & Triangle Combined Place Recognition (`btc.rs`).
//!
//! Pure safe Rust (`#![forbid(unsafe_code)]`, `std` only) implementing the core
//! viewpoint-invariant 3D triangle descriptor and plane-overlap verification from:
//! - C. Yuan et al., "BTC: Binary and Triangle Combined Descriptor for 3D Place
//!   Recognition" (IEEE T-RO 2024)
//! - C. Yuan et al., "STD: Stable Triangle Descriptor for 3D Place Recognition"
//!   (ICRA 2023)
//!
//! Unlike egocentric 2D polar descriptors (ScanContext), BTC extracts structural
//! keypoints from physical 3D walls, corners, and pillars in a gravity-leveled
//! frame, attaches a 24-bit vertical/radial binary occupancy signature to each
//! keypoint, and hashes canonical 3D triangle side triples `(s1 <= s2 <= s3)`.
//! This recovers exact 4-DoF `(yaw, tx, ty, tz)` loop seeds under 180-degree
//! reverse traversals, lateral offsets, and multi-floor environments.

#![forbid(unsafe_code)]

use crate::se3::{
    cross3, dot3, fast_map_with_capacity, gravity_body_pose, norm3, sub3, sym_eigen, FastHashMap,
    LtMapOptPoint, LtMapOptPose, RigidTransform,
};

const VOXEL_SIZE_M: f64 = 1.0;
const MAX_RANGE_M: f64 = 40.0;
const MIN_RANGE_M: f64 = 0.5;
const MIN_VOXEL_POINTS: usize = 6;
const MAX_PLANE_VAR_M2: f64 = 0.04;
const MAX_PLANE_EIGEN_RATIO: f64 = 0.12;
const MAX_KEYPOINTS: usize = 28;
const MIN_KEYPOINT_SEP_M: f64 = 1.4;
const MIN_TRI_SIDE_M: f64 = 2.5;
const MAX_TRI_SIDE_M: f64 = 28.0;
const MIN_TRI_HEIGHT_M: f64 = 0.9;
const MAX_TRIANGLES_PER_FRAME: usize = 128;
const SIDE_BIN_M: f64 = 0.35;
const MAX_BUCKET_ENTRIES: usize = 48;
const MAX_BINARY_HAMMING: u32 = 8;
const MAX_PLANES_PER_FRAME: usize = 96;

/// Compact gravity-leveled planar patch used for fast geometric verification.
#[derive(Clone, Copy, Debug)]
pub struct BtcPlane {
    pub center: [f32; 3],
    pub normal: [f32; 3],
    pub is_ground: bool,
}

/// Gravity-leveled 3D salient structural keypoint with rotation-invariant binary signature.
#[derive(Clone, Copy, Debug)]
struct BtcKeypoint {
    pos: [f32; 3],
    binary: u32,
    salience: f32,
}

/// Canonical 3D triangle descriptor built from three structural keypoints.
#[derive(Clone, Copy, Debug)]
pub struct BtcTriangle {
    pub key: u64,
    pub q_sides: [u16; 3],
    /// Vertices ordered canonically opposite `(s0 <= s1 <= s2)`.
    pub vertices: [[f32; 3]; 3],
    pub binaries: [u32; 3],
    pub sides: [f32; 3],
}

/// Per-keyframe BTC descriptor (gravity-leveled, invariant to PGO `(x, y, z, yaw)` updates).
#[derive(Clone, Debug, Default)]
pub struct BtcFrame {
    pub triangles: Vec<BtcTriangle>,
    pub planes: Vec<BtcPlane>,
    pub keypoint_count: usize,
}

/// Verified loop-closure candidate returned by [`BtcIndex::query`].
#[derive(Clone, Copy, Debug, Default)]
pub struct BtcMatch {
    /// Matched historical keyframe index stored in the index.
    pub frame_id: usize,
    /// Combined geometric verification score in `[0, 1]`.
    pub score: f64,
    /// Fraction of query planar patches aligned with target planar patches (`[0, 1]`).
    pub plane_overlap: f64,
    /// Number of mutually consistent 3D triangles supporting this transform.
    pub triangle_inliers: usize,
    /// Relative gravity-leveled yaw `theta` (`R_z(theta) * p_query + t ≈ p_target`).
    pub yaw_rad: f64,
    /// Relative gravity-leveled translation `t` (`R_z(theta) * p_query + t ≈ p_target`).
    pub translation: [f64; 3],
}

#[inline]
fn pack_side_key(q0: u16, q1: u16, q2: u16) -> u64 {
    ((q0 as u64) << 32) | ((q1 as u64) << 16) | (q2 as u64)
}

#[inline]
fn quantize_side(side_m: f64) -> u16 {
    (side_m / SIDE_BIN_M).round().clamp(0.0, 65530.0) as u16
}

/// Computes a 24-bit gravity-aligned, 360-deg yaw-invariant binary occupancy signature
/// around keypoint `center` (8 vertical slices x 3 radial rings).
fn compute_binary_signature(
    center: [f64; 3],
    voxels: &FastHashMap<(i32, i32, i32), Vec<[f64; 3]>>,
) -> u32 {
    let mut mask = 0u32;
    let cx = (center[0] / VOXEL_SIZE_M).floor() as i32;
    let cy = (center[1] / VOXEL_SIZE_M).floor() as i32;
    let cz = (center[2] / VOXEL_SIZE_M).floor() as i32;

    for dx in -3..=3 {
        for dy in -3..=3 {
            for dz in -2..=3 {
                let Some(pts) = voxels.get(&(cx + dx, cy + dy, cz + dz)) else {
                    continue;
                };
                for &p in pts {
                    let rx = p[0] - center[0];
                    let ry = p[1] - center[1];
                    let rz = p[2] - center[2];
                    if !(-1.5..2.5).contains(&rz) {
                        continue;
                    }
                    let r = rx.hypot(ry);
                    if r >= 2.4 {
                        continue;
                    }
                    let z_bin = (((rz + 1.5) / 0.5).floor() as u32).min(7);
                    let r_bin = ((r / 0.8).floor() as u32).min(2);
                    let bit = z_bin * 3 + r_bin;
                    mask |= 1u32 << bit;
                }
            }
        }
    }
    mask
}

/// Extracts a viewpoint-invariant BTC descriptor from body-frame points leveled to gravity.
pub fn extract_btc_frame(body_points: &[LtMapOptPoint], gravity_ref: LtMapOptPose) -> BtcFrame {
    let tf = RigidTransform::from_pose(gravity_body_pose(gravity_ref));
    let mut voxels: FastHashMap<(i32, i32, i32), Vec<[f64; 3]>> =
        fast_map_with_capacity(body_points.len() / 8 + 64);

    for &pt in body_points {
        if !pt.is_finite() {
            continue;
        }
        let g = tf.apply(pt.x as f64, pt.y as f64, pt.z as f64);
        let r = g[0].hypot(g[1]);
        if r < MIN_RANGE_M || r > MAX_RANGE_M || g[2].abs() > 20.0 {
            continue;
        }
        let key = (
            (g[0] / VOXEL_SIZE_M).floor() as i32,
            (g[1] / VOXEL_SIZE_M).floor() as i32,
            (g[2] / VOXEL_SIZE_M).floor() as i32,
        );
        voxels.entry(key).or_default().push(g);
    }

    // 1. Extract planar patches and vertical/corner structural candidates.
    struct VoxelPlane {
        key: (i32, i32, i32),
        center: [f64; 3],
        normal: [f64; 3],
        is_ground: bool,
        count: usize,
        linearity: f64,
    }

    let mut voxel_planes: Vec<VoxelPlane> = Vec::new();
    let mut plane_map: FastHashMap<(i32, i32, i32), usize> =
        fast_map_with_capacity(voxels.len() / 2 + 16);
    let mut raw_keypoints: Vec<([f64; 3], f64)> = Vec::new();

    // Deterministic voxel ordering for reproducible descriptor generation.
    let mut vkeys: Vec<(i32, i32, i32)> = voxels.keys().copied().collect();
    vkeys.sort_unstable();

    for vkey in vkeys {
        let pts = &voxels[&vkey];
        if pts.len() < MIN_VOXEL_POINTS {
            continue;
        }
        let inv_n = 1.0 / (pts.len() as f64);
        let mut mean = [0.0_f64; 3];
        for &p in pts {
            mean[0] += p[0];
            mean[1] += p[1];
            mean[2] += p[2];
        }
        mean = [mean[0] * inv_n, mean[1] * inv_n, mean[2] * inv_n];

        let mut cov = [[0.0_f64; 3]; 3];
        for &p in pts {
            let d = [p[0] - mean[0], p[1] - mean[1], p[2] - mean[2]];
            for r in 0..3 {
                for c in r..3 {
                    cov[r][c] += d[r] * d[c];
                }
            }
        }
        for r in 0..3 {
            for c in r..3 {
                cov[r][c] *= inv_n;
                cov[c][r] = cov[r][c];
            }
        }
        let Some((evals, evecs)) = sym_eigen::<3>(&cov) else {
            continue;
        };
        let e0 = evals[0].max(0.0);
        let e1 = evals[1].max(1e-9);
        let e2 = evals[2].max(1e-9);

        if e0 < MAX_PLANE_VAR_M2 && (e0 / e1) < MAX_PLANE_EIGEN_RATIO {
            let mut n = [evecs[0][0], evecs[1][0], evecs[2][0]];
            let n_len = norm3(n);
            if n_len < 1e-9 {
                continue;
            }
            n = [n[0] / n_len, n[1] / n_len, n[2] / n_len];
            // Canonical normal orientation: upward if horizontal, else pointing toward origin.
            let is_ground = n[2].abs() >= 0.85;
            if is_ground {
                if n[2] < 0.0 {
                    n = [-n[0], -n[1], -n[2]];
                }
            } else if dot3(n, mean) > 0.0 {
                n = [-n[0], -n[1], -n[2]];
            }
            let idx = voxel_planes.len();
            plane_map.insert(vkey, idx);
            voxel_planes.push(VoxelPlane {
                key: vkey,
                center: mean,
                normal: n,
                is_ground,
                count: pts.len(),
                linearity: (e2 - e1) / e2,
            });
        } else if (e2 - e1) / e2 > 0.55 && e2 > 0.04 {
            // Vertical pillar, tree trunk, or column edge (dominant principal axis near Z).
            let axis = [evecs[0][2], evecs[1][2], evecs[2][2]];
            if axis[2].abs() > 0.70 {
                let score = (pts.len() as f64) * ((e2 - e1) / e2);
                raw_keypoints.push((mean, score));
            }
        }
    }

    // 2. Extract wall-wall and wall-floor structural corners from adjacent orthogonal planes.
    for (idx_a, pa) in voxel_planes.iter().enumerate() {
        if pa.is_ground {
            continue;
        }
        let (vx, vy, vz) = pa.key;
        for dx in -2..=2 {
            for dy in -2..=2 {
                for dz in -1..=1 {
                    if dx == 0 && dy == 0 && dz == 0 {
                        continue;
                    }
                    let Some(&idx_b) = plane_map.get(&(vx + dx, vy + dy, vz + dz)) else {
                        continue;
                    };
                    if idx_b <= idx_a {
                        continue;
                    }
                    let pb = &voxel_planes[idx_b];
                    if pb.is_ground {
                        continue;
                    }
                    let cos_ang = dot3(pa.normal, pb.normal).abs();
                    if cos_ang > 0.55 {
                        continue;
                    }
                    // Solve 2-plane intersection line closest to the midpoint of the two patches.
                    let line_dir = cross3(pa.normal, pb.normal);
                    let ld_norm = norm3(line_dir);
                    if ld_norm < 0.3 {
                        continue;
                    }
                    let mid = [
                        0.5 * (pa.center[0] + pb.center[0]),
                        0.5 * (pa.center[1] + pb.center[1]),
                        0.5 * (pa.center[2] + pb.center[2]),
                    ];
                    let da = dot3(pa.normal, pa.center);
                    let db = dot3(pb.normal, pb.center);
                    let n_ab = dot3(pa.normal, pb.normal);
                    let denom = 1.0 - n_ab * n_ab;
                    if denom.abs() < 0.25 {
                        continue;
                    }
                    // Project `mid` onto both planes simultaneously: p = mid + alpha*na + beta*nb.
                    let ra = da - dot3(pa.normal, mid);
                    let rb = db - dot3(pb.normal, mid);
                    let alpha = (ra - n_ab * rb) / denom;
                    let beta = (rb - n_ab * ra) / denom;
                    let corner = [
                        mid[0] + alpha * pa.normal[0] + beta * pb.normal[0],
                        mid[1] + alpha * pa.normal[1] + beta * pb.normal[1],
                        mid[2] + alpha * pa.normal[2] + beta * pb.normal[2],
                    ];
                    if norm3(sub3(corner, mid)) <= 2.2 {
                        let ortho_boost = 1.0 - cos_ang;
                        let score = ((pa.count + pb.count) as f64) * ortho_boost * 2.5;
                        raw_keypoints.push((corner, score));
                    }
                }
            }
        }
    }

    // Fallback: include high-density wall boundary patches if corners/pillars are sparse.
    if raw_keypoints.len() < 12 {
        for pa in &voxel_planes {
            if !pa.is_ground {
                let score = (pa.count as f64) * (0.4 + pa.linearity);
                raw_keypoints.push((pa.center, score));
            }
        }
    }

    // 3. Non-maximum suppression on structural keypoints and binary signature extraction.
    raw_keypoints.sort_by(|a, b| b.1.total_cmp(&a.1));
    let mut keypoints: Vec<BtcKeypoint> = Vec::with_capacity(MAX_KEYPOINTS);
    let min_sep_sq = MIN_KEYPOINT_SEP_M * MIN_KEYPOINT_SEP_M;
    for (pos, score) in raw_keypoints {
        let too_close = keypoints.iter().any(|k| {
            let dx = pos[0] - k.pos[0] as f64;
            let dy = pos[1] - k.pos[1] as f64;
            let dz = pos[2] - k.pos[2] as f64;
            dx * dx + dy * dy + dz * dz < min_sep_sq
        });
        if too_close {
            continue;
        }
        let binary = compute_binary_signature(pos, &voxels);
        if binary.count_ones() < 2 {
            continue;
        }
        keypoints.push(BtcKeypoint {
            pos: [pos[0] as f32, pos[1] as f32, pos[2] as f32],
            binary,
            salience: score as f32,
        });
        if keypoints.len() >= MAX_KEYPOINTS {
            break;
        }
    }

    // 4. Form canonical 3D triangles sorted by `(s0 <= s1 <= s2)`.
    let k_n = keypoints.len();
    let mut triangles: Vec<(f32, BtcTriangle)> = Vec::new();
    for i in 0..k_n {
        for j in (i + 1)..k_n {
            let pi = [
                keypoints[i].pos[0] as f64,
                keypoints[i].pos[1] as f64,
                keypoints[i].pos[2] as f64,
            ];
            let pj = [
                keypoints[j].pos[0] as f64,
                keypoints[j].pos[1] as f64,
                keypoints[j].pos[2] as f64,
            ];
            let dij = norm3(sub3(pi, pj));
            if !(MIN_TRI_SIDE_M..=MAX_TRI_SIDE_M).contains(&dij) {
                continue;
            }
            for k in (j + 1)..k_n {
                let pk = [
                    keypoints[k].pos[0] as f64,
                    keypoints[k].pos[1] as f64,
                    keypoints[k].pos[2] as f64,
                ];
                let djk = norm3(sub3(pj, pk));
                let dki = norm3(sub3(pk, pi));
                if !(MIN_TRI_SIDE_M..=MAX_TRI_SIDE_M).contains(&djk)
                    || !(MIN_TRI_SIDE_M..=MAX_TRI_SIDE_M).contains(&dki)
                {
                    continue;
                }
                let area2 = norm3(cross3(sub3(pj, pi), sub3(pk, pi)));
                let max_side = dij.max(djk).max(dki);
                if area2 / max_side < MIN_TRI_HEIGHT_M {
                    continue;
                }

                // Order vertices canonically by opposite side length ascending:
                // side opposite i is djk, opposite j is dki, opposite k is dij.
                let mut verts = [(djk, i), (dki, j), (dij, k)];
                verts.sort_by(|a, b| a.0.total_cmp(&b.0));

                let s0 = verts[0].0;
                let s1 = verts[1].0;
                let s2 = verts[2].0;
                let q0 = quantize_side(s0);
                let q1 = quantize_side(s1);
                let q2 = quantize_side(s2);
                let key = pack_side_key(q0, q1, q2);

                let v0 = keypoints[verts[0].1];
                let v1 = keypoints[verts[1].1];
                let v2 = keypoints[verts[2].1];
                let tri_score = v0.salience + v1.salience + v2.salience;

                triangles.push((
                    tri_score,
                    BtcTriangle {
                        key,
                        q_sides: [q0, q1, q2],
                        vertices: [v0.pos, v1.pos, v2.pos],
                        binaries: [v0.binary, v1.binary, v2.binary],
                        sides: [s0 as f32, s1 as f32, s2 as f32],
                    },
                ));
            }
        }
    }
    triangles.sort_by(|a, b| b.0.total_cmp(&a.0));
    triangles.truncate(MAX_TRIANGLES_PER_FRAME);

    // Keep top planar patches (wall + ground) for fast geometric overlap verification.
    voxel_planes.sort_by(|a, b| b.count.cmp(&a.count));
    voxel_planes.truncate(MAX_PLANES_PER_FRAME);
    let planes: Vec<BtcPlane> = voxel_planes
        .into_iter()
        .map(|vp| BtcPlane {
            center: [vp.center[0] as f32, vp.center[1] as f32, vp.center[2] as f32],
            normal: [vp.normal[0] as f32, vp.normal[1] as f32, vp.normal[2] as f32],
            is_ground: vp.is_ground,
        })
        .collect();

    BtcFrame {
        triangles: triangles.into_iter().map(|(_, t)| t).collect(),
        planes,
        keypoint_count: keypoints.len(),
    }
}

/// Closed-form gravity-leveled 4-DoF `(yaw, translation)` aligning 3D triangle `q` onto `t`.
fn solve_triangle_4dof(q: &BtcTriangle, t: &BtcTriangle) -> Option<(f64, [f64; 3], f64)> {
    // Verify side lengths and vertical height differences agree closely before fitting yaw.
    for k in 0..3 {
        if (q.sides[k] - t.sides[k]).abs() > 0.45 {
            return None;
        }
    }
    for (a, b) in [(0usize, 1usize), (1, 2), (2, 0)] {
        let qdz = q.vertices[b][2] - q.vertices[a][2];
        let tdz = t.vertices[b][2] - t.vertices[a][2];
        if (qdz - tdz).abs() > 0.40 {
            return None;
        }
    }

    let mut cq = [0.0_f64; 3];
    let mut ct = [0.0_f64; 3];
    for k in 0..3 {
        for a in 0..3 {
            cq[a] += q.vertices[k][a] as f64;
            ct[a] += t.vertices[k][a] as f64;
        }
    }
    for a in 0..3 {
        cq[a] /= 3.0;
        ct[a] /= 3.0;
    }

    let mut c_den = 0.0_f64;
    let mut s_num = 0.0_f64;
    for k in 0..3 {
        let qx = q.vertices[k][0] as f64 - cq[0];
        let qy = q.vertices[k][1] as f64 - cq[1];
        let tx = t.vertices[k][0] as f64 - ct[0];
        let ty = t.vertices[k][1] as f64 - ct[1];
        c_den += qx * tx + qy * ty;
        s_num += qx * ty - qy * tx;
    }
    if c_den.hypot(s_num) < 0.25 {
        return None;
    }
    let yaw = s_num.atan2(c_den);
    let (sy, cy) = yaw.sin_cos();
    let trans = [
        ct[0] - (cy * cq[0] - sy * cq[1]),
        ct[1] - (sy * cq[0] + cy * cq[1]),
        ct[2] - cq[2],
    ];

    let mut max_err = 0.0_f64;
    for k in 0..3 {
        let qx = q.vertices[k][0] as f64;
        let qy = q.vertices[k][1] as f64;
        let qz = q.vertices[k][2] as f64;
        let px = cy * qx - sy * qy + trans[0];
        let py = sy * qx + cy * qy + trans[1];
        let pz = qz + trans[2];
        let err = ((px - t.vertices[k][0] as f64).powi(2)
            + (py - t.vertices[k][1] as f64).powi(2)
            + (pz - t.vertices[k][2] as f64).powi(2))
        .sqrt();
        max_err = max_err.max(err);
    }
    if max_err > 0.45 {
        return None;
    }
    Some((yaw, trans, max_err))
}

/// Verifies a 4-DoF `(yaw, trans)` hypothesis by checking geometric plane-to-plane overlap
/// (both point-to-plane distance `< 0.45 m`, center distance `< 2.5 m`, and normal dot `> 0.85`).
fn verify_plane_overlap(
    query_planes: &[BtcPlane],
    target_planes: &[BtcPlane],
    yaw: f64,
    trans: [f64; 3],
) -> f64 {
    if query_planes.is_empty() || target_planes.is_empty() {
        return 0.0;
    }
    let (sy, cy) = yaw.sin_cos();
    let mut matched = 0usize;
    for qp in query_planes {
        let qcx = cy * qp.center[0] as f64 - sy * qp.center[1] as f64 + trans[0];
        let qcy = sy * qp.center[0] as f64 + cy * qp.center[1] as f64 + trans[1];
        let qcz = qp.center[2] as f64 + trans[2];
        let qnx = cy * qp.normal[0] as f64 - sy * qp.normal[1] as f64;
        let qny = sy * qp.normal[0] as f64 + cy * qp.normal[1] as f64;
        let qnz = qp.normal[2] as f64;

        let mut hit = false;
        for tp in target_planes {
            let ndot = (qnx * tp.normal[0] as f64
                + qny * tp.normal[1] as f64
                + qnz * tp.normal[2] as f64)
                .abs();
            if ndot < 0.85 {
                continue;
            }
            let dx = qcx - tp.center[0] as f64;
            let dy = qcy - tp.center[1] as f64;
            let dz = qcz - tp.center[2] as f64;
            let dist_sq = dx * dx + dy * dy + dz * dz;
            if dist_sq > 2.5 * 2.5 {
                continue;
            }
            let p2plane = (dx * tp.normal[0] as f64
                + dy * tp.normal[1] as f64
                + dz * tp.normal[2] as f64)
                .abs();
            if p2plane <= 0.45 {
                hit = true;
                break;
            }
        }
        if hit {
            matched += 1;
        }
    }
    (matched as f64) / (query_planes.len() as f64)
}

/// Inverted hash-table index over historical `BtcFrame`s for O(1) 3D triangle recall.
#[derive(Default)]
pub struct BtcIndex {
    frames: Vec<BtcFrame>,
    table: FastHashMap<u64, Vec<(u32, u16)>>,
}

impl BtcIndex {
    pub fn new() -> Self {
        Self {
            frames: Vec::new(),
            table: fast_map_with_capacity(4096),
        }
    }

    pub fn len(&self) -> usize {
        self.frames.len()
    }

    pub fn is_empty(&self) -> bool {
        self.frames.is_empty()
    }

    pub fn clear(&mut self) {
        self.frames.clear();
        self.table.clear();
    }

    /// Truncates indexed frames to `len` and rebuilds triangle buckets (used only on rollback).
    pub fn truncate(&mut self, len: usize) {
        if len >= self.frames.len() {
            return;
        }
        self.frames.truncate(len);
        self.table.clear();
        for (fid, frame) in self.frames.iter().enumerate() {
            for (tri_idx, tri) in frame.triangles.iter().enumerate() {
                let bucket = self.table.entry(tri.key).or_default();
                if bucket.len() < MAX_BUCKET_ENTRIES {
                    bucket.push((fid as u32, tri_idx as u16));
                }
            }
        }
    }

    pub fn frame(&self, id: usize) -> Option<&BtcFrame> {
        self.frames.get(id)
    }

    /// Inserts a pre-extracted `BtcFrame` and indexes all its 3D triangles.
    pub fn insert(&mut self, frame: BtcFrame) -> usize {
        let frame_id = self.frames.len();
        for (tri_idx, tri) in frame.triangles.iter().enumerate() {
            let bucket = self.table.entry(tri.key).or_default();
            if bucket.len() < MAX_BUCKET_ENTRIES {
                bucket.push((frame_id as u32, tri_idx as u16));
            }
        }
        self.frames.push(frame);
        frame_id
    }

    /// Queries the index for historical frames passing `allow_frame(cand_id)` and returns up
    /// to `max_results` geometrically verified matches sorted by descending `score`.
    pub fn query<F>(
        &self,
        query: &BtcFrame,
        max_results: usize,
        mut allow_frame: F,
    ) -> Vec<BtcMatch>
    where
        F: FnMut(usize) -> bool,
    {
        if query.triangles.is_empty() || self.frames.is_empty() || max_results == 0 {
            return Vec::new();
        }

        // Accumulate binary-gated triangle pair votes per candidate frame.
        let mut votes: FastHashMap<usize, Vec<(u16, u16)>> = fast_map_with_capacity(64);

        for (q_idx, q_tri) in query.triangles.iter().enumerate() {
            let [q0, q1, q2] = q_tri.q_sides;
            // Probe exact bin + 6 face-adjacent side bins so boundary quantization never drops hits.
            let probes = [
                (q0, q1, q2),
                (q0.saturating_sub(1), q1, q2),
                (q0 + 1, q1, q2),
                (q0, q1.saturating_sub(1), q2),
                (q0, q1 + 1, q2),
                (q0, q1, q2.saturating_sub(1)),
                (q0, q1, q2 + 1),
            ];
            for &(p0, p1, p2) in &probes {
                if p0 > p1 || p1 > p2 {
                    continue;
                }
                let Some(entries) = self.table.get(&pack_side_key(p0, p1, p2)) else {
                    continue;
                };
                for &(fid_u32, t_idx) in entries {
                    let fid = fid_u32 as usize;
                    if !allow_frame(fid) {
                        continue;
                    }
                    let t_tri = &self.frames[fid].triangles[t_idx as usize];
                    // Fast 3-instruction binary occupancy gate on all 3 triangle vertices.
                    let mut bin_ok = true;
                    for v in 0..3 {
                        if (q_tri.binaries[v] ^ t_tri.binaries[v]).count_ones() > MAX_BINARY_HAMMING
                        {
                            bin_ok = false;
                            break;
                        }
                    }
                    if !bin_ok {
                        continue;
                    }
                    let list = votes.entry(fid).or_default();
                    if list.len() < 48 {
                        list.push((q_idx as u16, t_idx));
                    }
                }
            }
        }

        if votes.is_empty() {
            return Vec::new();
        }
        let mut ranked: Vec<(usize, Vec<(u16, u16)>)> = votes
            .into_iter()
            .filter(|(_, pairs)| pairs.len() >= 2)
            .collect();
        ranked.sort_by(|a, b| b.1.len().cmp(&a.1.len()).then_with(|| a.0.cmp(&b.0)));
        ranked.truncate((max_results * 3).max(8));

        let mut results: Vec<BtcMatch> = Vec::with_capacity(ranked.len());
        for (fid, pairs) in ranked {
            let target = &self.frames[fid];
            // Extract valid 4-DoF hypotheses from voted triangle pairs and find max consensus.
            let mut hyps: Vec<(f64, [f64; 3])> = Vec::with_capacity(pairs.len());
            for &(qi, ti) in &pairs {
                if let Some((yaw, tr, _)) =
                    solve_triangle_4dof(&query.triangles[qi as usize], &target.triangles[ti as usize])
                {
                    hyps.push((yaw, tr));
                }
            }
            if hyps.is_empty() {
                continue;
            }

            let mut best_inliers = 0usize;
            let mut best_yaw = 0.0_f64;
            let mut best_tr = [0.0_f64; 3];
            for (hi, &(yaw, tr)) in hyps.iter().enumerate() {
                let mut count = 0usize;
                let mut sum_c = 0.0_f64;
                let mut sum_s = 0.0_f64;
                let mut sum_t = [0.0_f64; 3];
                for &(oy, ot) in &hyps {
                    let dyaw = (oy - yaw).sin().atan2((oy - yaw).cos()).abs();
                    let dt = ((ot[0] - tr[0]).powi(2)
                        + (ot[1] - tr[1]).powi(2)
                        + (ot[2] - tr[2]).powi(2))
                    .sqrt();
                    if dyaw <= 0.12 && dt <= 0.60 {
                        count += 1;
                        sum_c += oy.cos();
                        sum_s += oy.sin();
                        sum_t[0] += ot[0];
                        sum_t[1] += ot[1];
                        sum_t[2] += ot[2];
                    }
                }
                if count > best_inliers || (count == best_inliers && hi == 0) {
                    best_inliers = count;
                    best_yaw = sum_s.atan2(sum_c);
                    let inv = 1.0 / (count as f64);
                    best_tr = [sum_t[0] * inv, sum_t[1] * inv, sum_t[2] * inv];
                }
            }
            if best_inliers < 2 {
                continue;
            }

            let plane_overlap =
                verify_plane_overlap(&query.planes, &target.planes, best_yaw, best_tr);
            if plane_overlap < 0.30 {
                continue;
            }
            let inlier_factor = ((best_inliers as f64) / 6.0).min(1.0);
            let score = (0.70 * plane_overlap + 0.30 * inlier_factor).clamp(0.0, 1.0);
            results.push(BtcMatch {
                frame_id: fid,
                score,
                plane_overlap,
                triangle_inliers: best_inliers,
                yaw_rad: best_yaw,
                translation: best_tr,
            });
        }

        results.sort_by(|a, b| {
            b.score
                .total_cmp(&a.score)
                .then_with(|| b.triangle_inliers.cmp(&a.triangle_inliers))
        });
        results.truncate(max_results);
        results
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::se3::pose_with_rpy;

    fn build_asymmetric_room_cloud() -> Vec<LtMapOptPoint> {
        let mut pts = Vec::new();
        let add_plane = |pts: &mut Vec<LtMapOptPoint>,
                         origin: [f64; 3],
                         u_dir: [f64; 3],
                         v_dir: [f64; 3],
                         nu: usize,
                         nv: usize,
                         step: f64| {
            for iu in 0..nu {
                for iv in 0..nv {
                    let u = iu as f64 * step;
                    let v = iv as f64 * step;
                    pts.push(LtMapOptPoint {
                        x: (origin[0] + u * u_dir[0] + v * v_dir[0]) as f32,
                        y: (origin[1] + u * u_dir[1] + v * v_dir[1]) as f32,
                        z: (origin[2] + u * u_dir[2] + v * v_dir[2]) as f32,
                        intensity: 1.0,
                    });
                }
            }
        };
        // Asymmetric L-shaped room with 5 orthogonal walls + floor + pillar for unique triangles.
        add_plane(&mut pts, [-6.0, -5.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 56, 12, 0.25);
        add_plane(&mut pts, [8.0, -5.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 48, 12, 0.25);
        add_plane(&mut pts, [-6.0, 7.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 32, 12, 0.25);
        add_plane(&mut pts, [2.0, 3.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 17, 12, 0.25);
        add_plane(&mut pts, [2.0, 3.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 25, 12, 0.25);
        add_plane(&mut pts, [-6.0, -5.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 48, 12, 0.25);
        add_plane(&mut pts, [-5.5, -4.5, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 26, 22, 0.5);
        // Interior column near (-1.5, 1.5).
        for iz in 0..14 {
            for ia in 0..8 {
                let ang = (ia as f64) * std::f64::consts::FRAC_PI_4;
                pts.push(LtMapOptPoint {
                    x: (-1.5 + 0.30 * ang.cos()) as f32,
                    y: (1.5 + 0.30 * ang.sin()) as f32,
                    z: (iz as f64 * 0.20) as f32,
                    intensity: 1.0,
                });
            }
        }
        pts
    }

    fn transform_cloud(pts: &[LtMapOptPoint], pose: LtMapOptPose) -> Vec<LtMapOptPoint> {
        let tf = RigidTransform::from_pose(pose);
        pts.iter().map(|&p| tf.apply_point(p)).collect()
    }

    // BTC must recover exact 180-deg reverse traversal + 3.2 m lateral offset + pitch tilt.
    #[test]
    fn btc_recovers_reverse_offset_loop() {
        let world_room = build_asymmetric_room_cloud();
        let p_target = pose_with_rpy(
            LtMapOptPose { x: 0.0, y: 0.0, z: 0.8, ..Default::default() },
            0.05,
            -0.04,
            0.2,
        );
        // Revisit from 180 deg reversed heading, shifted (+2.8, -1.6, +0.3) m with different pitch.
        let p_query = pose_with_rpy(
            LtMapOptPose { x: 2.8, y: -1.6, z: 1.1, ..Default::default() },
            -0.06,
            0.09,
            0.2 + std::f64::consts::PI,
        );
        let target_body = transform_cloud(&world_room, crate::se3::inverse_pose(p_target));
        let query_body = transform_cloud(&world_room, crate::se3::inverse_pose(p_query));

        let target_btc = extract_btc_frame(&target_body, p_target);
        let query_btc = extract_btc_frame(&query_body, p_query);
        assert!(
            target_btc.triangles.len() >= 10 && query_btc.triangles.len() >= 10,
            "expected >=10 triangles, got target={} query={}",
            target_btc.triangles.len(),
            query_btc.triangles.len()
        );

        let mut index = BtcIndex::new();
        index.insert(target_btc);
        let hits = index.query(&query_btc, 3, |_| true);
        assert!(!hits.is_empty(), "BTC failed to recall 180 deg reversed + shifted room");
        let best = hits[0];
        assert_eq!(best.frame_id, 0);
        // Expected yaw mapping gravity-leveled query -> gravity-leveled target is pi (180 deg).
        let yaw_err = (best.yaw_rad - std::f64::consts::PI)
            .sin()
            .atan2((best.yaw_rad - std::f64::consts::PI).cos())
            .abs();
        assert!(
            yaw_err < 0.08,
            "BTC yaw error too large: {:.3} deg (got {:.3} deg)",
            yaw_err.to_degrees(),
            best.yaw_rad.to_degrees()
        );
        assert!(
            best.plane_overlap >= 0.55,
            "expected high plane overlap, got {:.3}",
            best.plane_overlap
        );
    }

    // Distinct geometry (different room size/layout) must be rejected cleanly by BTC.
    #[test]
    fn btc_rejects_different_room() {
        let room_a = build_asymmetric_room_cloud();
        // Small narrow corridor (completely different triangle lengths & planes).
        let mut room_b = Vec::new();
        for ix in 0..40 {
            for iz in 0..10 {
                let x = ix as f32 * 0.25 - 5.0;
                let z = iz as f32 * 0.25;
                room_b.push(LtMapOptPoint { x, y: -1.2, z, intensity: 1.0 });
                room_b.push(LtMapOptPoint { x, y: 1.2, z, intensity: 1.0 });
            }
        }
        let id = LtMapOptPose::identity();
        let mut index = BtcIndex::new();
        index.insert(extract_btc_frame(&room_a, id));
        let query_b = extract_btc_frame(&room_b, id);
        let hits = index.query(&query_b, 3, |_| true);
        assert!(
            hits.is_empty() || hits[0].score < 0.45,
            "distinct corridor falsely matched room_a: {hits:?}"
        );
    }
}
