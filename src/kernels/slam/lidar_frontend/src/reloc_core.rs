//! Relocalization SE(3) gravity-aligned pose math, `poses.txt` endpoint parser,
//! and saved-pose candidate ambiguity/selection kernel.

use std::fs;
use std::path::Path;

pub const LT_SLAM_CANDIDATE_FAILED: u8 = 0;
pub const LT_SLAM_CANDIDATE_OK: u8 = 1;
pub const LT_SLAM_CANDIDATE_GEN_MISMATCH: u8 = 2;
pub const LT_SLAM_CANDIDATE_CANCELLED: u8 = 3;

pub const LT_SLAM_SAVED_SELECT_NONE: u8 = 0;
pub const LT_SLAM_SAVED_SELECT_OK: u8 = 1;
pub const LT_SLAM_SAVED_SELECT_AMBIGUOUS: u8 = 2;
pub const LT_SLAM_SAVED_SELECT_GEN_MISMATCH: u8 = 3;
pub const LT_SLAM_SAVED_SELECT_CANCELLED: u8 = 4;

const SAVED_POSE_AMBIGUITY_XY_M: f64 = 0.75;
const SAVED_POSE_AMBIGUITY_Z_M: f64 = 0.2;
// Unit quaternion dot product equals cos(theta / 2), so 10 deg ambiguity is cos(5 deg).
const SAVED_POSE_AMBIGUITY_COS_HALF_ANGLE: f64 = 0.996_194_698_091_745_5;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtSlamPose3d {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
    pub qw: f64,
}

impl Default for LtSlamPose3d {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamSavedCandidateEval {
    pub map_body_col_major: [f32; 16],
    pub quality: f64,
    pub status: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamSavedSelectResult {
    pub map_body: LtSlamPose3d,
    pub map_odom: LtSlamPose3d,
    pub selected_index: i32,
    pub status: u8,
    pub _pad: [u8; 3],
}

impl Default for LtSlamSavedSelectResult {
    fn default() -> Self {
        Self {
            map_body: LtSlamPose3d::default(),
            map_odom: LtSlamPose3d::default(),
            selected_index: -1,
            status: LT_SLAM_SAVED_SELECT_NONE,
            _pad: [0; 3],
        }
    }
}

fn normalized_quat(pose: &LtSlamPose3d) -> [f64; 4] {
    let n = (pose.qw * pose.qw + pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz).sqrt();
    if !n.is_finite() || n <= 0.0 {
        return [1.0, 0.0, 0.0, 0.0];
    }
    [pose.qw / n, pose.qx / n, pose.qy / n, pose.qz / n]
}

fn quat_to_rot_f64(q: [f64; 4]) -> [[f64; 3]; 3] {
    let [w, x, y, z] = q;
    let xx = x * x;
    let yy = y * y;
    let zz = z * z;
    let xy = x * y;
    let xz = x * z;
    let yz = y * z;
    let wx = w * x;
    let wy = w * y;
    let wz = w * z;
    [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ]
}

fn rot_to_quat_f64(r: &[[f64; 3]; 3]) -> [f64; 4] {
    let trace = r[0][0] + r[1][1] + r[2][2];
    let (w, x, y, z) = if trace > 0.0 {
        let s = (trace + 1.0).max(0.0).sqrt() * 2.0;
        (
            0.25 * s,
            (r[2][1] - r[1][2]) / s,
            (r[0][2] - r[2][0]) / s,
            (r[1][0] - r[0][1]) / s,
        )
    } else if r[0][0] > r[1][1] && r[0][0] > r[2][2] {
        let s = (1.0 + r[0][0] - r[1][1] - r[2][2]).max(0.0).sqrt() * 2.0;
        (
            (r[2][1] - r[1][2]) / s,
            0.25 * s,
            (r[0][1] + r[1][0]) / s,
            (r[0][2] + r[2][0]) / s,
        )
    } else if r[1][1] > r[2][2] {
        let s = (1.0 + r[1][1] - r[0][0] - r[2][2]).max(0.0).sqrt() * 2.0;
        (
            (r[0][2] - r[2][0]) / s,
            (r[0][1] + r[1][0]) / s,
            0.25 * s,
            (r[1][2] + r[2][1]) / s,
        )
    } else {
        let s = (1.0 + r[2][2] - r[0][0] - r[1][1]).max(0.0).sqrt() * 2.0;
        (
            (r[1][0] - r[0][1]) / s,
            (r[0][2] + r[2][0]) / s,
            (r[1][2] + r[2][1]) / s,
            0.25 * s,
        )
    };
    let n = (w * w + x * x + y * y + z * z).sqrt();
    if !n.is_finite() || n <= 0.0 {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let sign = if w < 0.0 { -1.0 } else { 1.0 };
    [sign * w / n, sign * x / n, sign * y / n, sign * z / n]
}

fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

fn rot_z(yaw: f64) -> [[f64; 3]; 3] {
    let (s, c) = yaw.sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

/// Convert `LtSlamPose3d` to column-major 4x4 `f32` rigid transform.
pub fn pose_to_matrix(pose: &LtSlamPose3d) -> [f32; 16] {
    let r = quat_to_rot_f64(normalized_quat(pose));
    [
        r[0][0] as f32,
        r[1][0] as f32,
        r[2][0] as f32,
        0.0,
        r[0][1] as f32,
        r[1][1] as f32,
        r[2][1] as f32,
        0.0,
        r[0][2] as f32,
        r[1][2] as f32,
        r[2][2] as f32,
        0.0,
        pose.x as f32,
        pose.y as f32,
        pose.z as f32,
        1.0,
    ]
}

/// Extract `LtSlamPose3d` from a column-major 4x4 `f32` rigid transform.
pub fn matrix_to_pose(m: &[f32; 16]) -> LtSlamPose3d {
    let r = [
        [m[0] as f64, m[4] as f64, m[8] as f64],
        [m[1] as f64, m[5] as f64, m[9] as f64],
        [m[2] as f64, m[6] as f64, m[10] as f64],
    ];
    let [qw, qx, qy, qz] = rot_to_quat_f64(&r);
    LtSlamPose3d {
        x: m[12] as f64,
        y: m[13] as f64,
        z: m[14] as f64,
        qx,
        qy,
        qz,
        qw,
    }
}

/// Remove yaw from `odom_body` to obtain row-major `R_gravity_from_body`.
pub fn body_to_gravity_frame(odom_body: &LtSlamPose3d) -> [f64; 9] {
    let r = quat_to_rot_f64(normalized_quat(odom_body));
    let yaw = r[1][0].atan2(r[0][0]);
    let g = mat3_mul(&rot_z(-yaw), &r);
    [
        g[0][0], g[0][1], g[0][2], g[1][0], g[1][1], g[1][2], g[2][0], g[2][1], g[2][2],
    ]
}

/// Keep `map_body`'s yaw and translation while injecting measured roll/pitch from `odom_body`.
pub fn with_measured_tilt(map_body_col_major: &[f32; 16], odom_body: &LtSlamPose3d) -> [f32; 16] {
    let yaw = (map_body_col_major[1] as f64).atan2(map_body_col_major[0] as f64);
    let g_rm = body_to_gravity_frame(odom_body);
    let g = [
        [g_rm[0], g_rm[1], g_rm[2]],
        [g_rm[3], g_rm[4], g_rm[5]],
        [g_rm[6], g_rm[7], g_rm[8]],
    ];
    let r = mat3_mul(&rot_z(yaw), &g);
    let mut out = *map_body_col_major;
    out[0] = r[0][0] as f32;
    out[1] = r[1][0] as f32;
    out[2] = r[2][0] as f32;
    out[4] = r[0][1] as f32;
    out[5] = r[1][1] as f32;
    out[6] = r[2][1] as f32;
    out[8] = r[0][2] as f32;
    out[9] = r[1][2] as f32;
    out[10] = r[2][2] as f32;
    out
}

fn pose_to_rigid_f64(pose: &LtSlamPose3d) -> ([[f64; 3]; 3], [f64; 3]) {
    (quat_to_rot_f64(normalized_quat(pose)), [pose.x, pose.y, pose.z])
}

fn col_major_f32_to_rigid_f64(m: &[f32; 16]) -> ([[f64; 3]; 3], [f64; 3]) {
    (
        [
            [m[0] as f64, m[4] as f64, m[8] as f64],
            [m[1] as f64, m[5] as f64, m[9] as f64],
            [m[2] as f64, m[6] as f64, m[10] as f64],
        ],
        [m[12] as f64, m[13] as f64, m[14] as f64],
    )
}

fn invert_rigid_f64(r: &[[f64; 3]; 3], t: [f64; 3]) -> ([[f64; 3]; 3], [f64; 3]) {
    let rt = [
        [r[0][0], r[1][0], r[2][0]],
        [r[0][1], r[1][1], r[2][1]],
        [r[0][2], r[1][2], r[2][2]],
    ];
    let it = [
        -(rt[0][0] * t[0] + rt[0][1] * t[1] + rt[0][2] * t[2]),
        -(rt[1][0] * t[0] + rt[1][1] * t[1] + rt[1][2] * t[2]),
        -(rt[2][0] * t[0] + rt[2][1] * t[1] + rt[2][2] * t[2]),
    ];
    (rt, it)
}

fn mul_rigid_f64(
    ra: &[[f64; 3]; 3],
    ta: [f64; 3],
    rb: &[[f64; 3]; 3],
    tb: [f64; 3],
) -> LtSlamPose3d {
    let r = mat3_mul(ra, rb);
    let [qw, qx, qy, qz] = rot_to_quat_f64(&r);
    LtSlamPose3d {
        x: ra[0][0] * tb[0] + ra[0][1] * tb[1] + ra[0][2] * tb[2] + ta[0],
        y: ra[1][0] * tb[0] + ra[1][1] * tb[1] + ra[1][2] * tb[2] + ta[1],
        z: ra[2][0] * tb[0] + ra[2][1] * tb[1] + ra[2][2] * tb[2] + ta[2],
        qx,
        qy,
        qz,
        qw,
    }
}

/// Compute `(map_body, map_odom = map_body * inv(odom_body))` poses in f64 precision.
pub fn compose_map_odom(
    map_body_col_major: &[f32; 16],
    odom_body: &LtSlamPose3d,
) -> (LtSlamPose3d, LtSlamPose3d) {
    let (r_mb, t_mb) = col_major_f32_to_rigid_f64(map_body_col_major);
    let (r_ob, t_ob) = pose_to_rigid_f64(odom_body);
    let (r_bo, t_bo) = invert_rigid_f64(&r_ob, t_ob);
    let [qw, qx, qy, qz] = rot_to_quat_f64(&r_mb);
    let map_body = LtSlamPose3d {
        x: t_mb[0],
        y: t_mb[1],
        z: t_mb[2],
        qx,
        qy,
        qz,
        qw,
    };
    let map_odom = mul_rigid_f64(&r_mb, t_mb, &r_bo, t_bo);
    (map_body, map_odom)
}

/// Parse `<map_dir>/poses.txt` endpoint candidates (`[last, first]` when >= 2 rows).
pub fn parse_saved_pose_candidates_str(text: &str) -> Vec<LtSlamPose3d> {
    let mut endpoints = Vec::with_capacity(2);
    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let mut parts = trimmed.split_whitespace();
        let Some(_name) = parts.next() else {
            continue;
        };
        let mut vals = [0.0_f64; 7];
        for slot in &mut vals {
            let Some(tok) = parts.next() else {
                return Vec::new();
            };
            let Ok(v) = tok.parse::<f64>() else {
                return Vec::new();
            };
            if !v.is_finite() {
                return Vec::new();
            }
            *slot = v;
        }
        let pose = LtSlamPose3d {
            x: vals[0],
            y: vals[1],
            z: vals[2],
            qw: vals[3],
            qx: vals[4],
            qy: vals[5],
            qz: vals[6],
        };
        if endpoints.len() < 2 {
            endpoints.push(pose);
        } else {
            endpoints[1] = pose;
        }
    }
    if endpoints.len() == 2 {
        endpoints.swap(0, 1);
    }
    endpoints
}

pub fn load_saved_pose_candidates(map_pcd_path: &Path) -> Vec<LtSlamPose3d> {
    let poses_path = map_pcd_path
        .parent()
        .unwrap_or_else(|| Path::new(""))
        .join("poses.txt");
    let Ok(text) = fs::read_to_string(poses_path) else {
        return Vec::new();
    };
    parse_saved_pose_candidates_str(&text)
}

/// Select the best consistent verified saved-pose candidate or report ambiguity/cancellation.
pub fn select_saved_pose_candidate(
    candidates: &[LtSlamSavedCandidateEval],
    odom_body: &LtSlamPose3d,
) -> LtSlamSavedSelectResult {
    let (r_ob, t_ob) = pose_to_rigid_f64(odom_body);
    let (r_bo, t_bo) = invert_rigid_f64(&r_ob, t_ob);
    let mut best: Option<(usize, f64, LtSlamPose3d, LtSlamPose3d)> = None;

    for (i, cand) in candidates.iter().enumerate() {
        match cand.status {
            LT_SLAM_CANDIDATE_GEN_MISMATCH => {
                return LtSlamSavedSelectResult {
                    selected_index: i as i32,
                    status: LT_SLAM_SAVED_SELECT_GEN_MISMATCH,
                    ..Default::default()
                };
            }
            LT_SLAM_CANDIDATE_CANCELLED => {
                return LtSlamSavedSelectResult {
                    selected_index: i as i32,
                    status: LT_SLAM_SAVED_SELECT_CANCELLED,
                    ..Default::default()
                };
            }
            LT_SLAM_CANDIDATE_OK => {}
            _ => continue,
        }

        let (r_mb, t_mb) = col_major_f32_to_rigid_f64(&cand.map_body_col_major);
        let [qw, qx, qy, qz] = rot_to_quat_f64(&r_mb);
        let map_body = LtSlamPose3d {
            x: t_mb[0],
            y: t_mb[1],
            z: t_mb[2],
            qx,
            qy,
            qz,
            qw,
        };
        let map_odom = mul_rigid_f64(&r_mb, t_mb, &r_bo, t_bo);

        if let Some((_, _, ref prev_body, _)) = best {
            let sep_xy = (map_body.x - prev_body.x).hypot(map_body.y - prev_body.y);
            let sep_z = (map_body.z - prev_body.z).abs();
            let qdot = (map_body.qw * prev_body.qw
                + map_body.qx * prev_body.qx
                + map_body.qy * prev_body.qy
                + map_body.qz * prev_body.qz)
                .abs();
            if sep_xy > SAVED_POSE_AMBIGUITY_XY_M
                || sep_z > SAVED_POSE_AMBIGUITY_Z_M
                || qdot < SAVED_POSE_AMBIGUITY_COS_HALF_ANGLE
            {
                return LtSlamSavedSelectResult {
                    selected_index: i as i32,
                    status: LT_SLAM_SAVED_SELECT_AMBIGUOUS,
                    ..Default::default()
                };
            }
        }

        if best.map_or(true, |(_, best_q, _, _)| cand.quality < best_q) {
            best = Some((i, cand.quality, map_body, map_odom));
        }
    }

    match best {
        Some((idx, _, map_body, map_odom)) => LtSlamSavedSelectResult {
            map_body,
            map_odom,
            selected_index: idx as i32,
            status: LT_SLAM_SAVED_SELECT_OK,
            _pad: [0; 3],
        },
        None => LtSlamSavedSelectResult::default(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn yaw_col_major(yaw: f32) -> [f32; 16] {
        let (s, c) = yaw.sin_cos();
        [
            c, s, 0.0, 0.0, //
            -s, c, 0.0, 0.0, //
            0.0, 0.0, 1.0, 0.0, //
            0.0, 0.0, 0.0, 1.0,
        ]
    }

    // Half-angle ambiguity threshold must flag a 12 deg heading split as ambiguous.
    #[test]
    fn saved_pose_ambiguity_10deg() {
        let odom = LtSlamPose3d::default();
        let c0 = LtSlamSavedCandidateEval {
            map_body_col_major: yaw_col_major(0.0),
            quality: 0.05,
            status: LT_SLAM_CANDIDATE_OK,
            _pad: [0; 7],
        };
        let c1 = LtSlamSavedCandidateEval {
            map_body_col_major: yaw_col_major(12.0_f32.to_radians()),
            quality: 0.06,
            status: LT_SLAM_CANDIDATE_OK,
            _pad: [0; 7],
        };
        let res = select_saved_pose_candidate(&[c0, c1], &odom);
        assert_eq!(res.status, LT_SLAM_SAVED_SELECT_AMBIGUOUS);
    }

    // f64 rigid composition must preserve sub-millimeter precision on large UTM offsets.
    #[test]
    fn compose_map_odom_large_utm() {
        let r = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let map_odom = mul_rigid_f64(
            &r,
            [500_000.125, 4_000_000.25, 100.5],
            &r,
            [-0.125, -0.25, -0.5],
        );
        assert!((map_odom.x - 500_000.0).abs() < 1e-9);
        assert!((map_odom.y - 4_000_000.0).abs() < 1e-9);
        assert!((map_odom.z - 100.0).abs() < 1e-9);
    }

    // parse_saved_pose_candidates_str skips blank lines and `#` comments cleanly.
    #[test]
    fn parse_saved_poses_comments() {
        let text = "\
# header comment

   # indented comment
kf_0 1.0 2.0 3.0 1.0 0.0 0.0 0.0
   
# mid comment
kf_1 4.0 5.0 6.0 1.0 0.0 0.0 0.0

kf_2 7.0 8.0 9.0 0.0 0.0 0.0 1.0
# trailing comment
";
        let cands = parse_saved_pose_candidates_str(text);
        assert_eq!(cands.len(), 2);
        // Endpoints returned in [last, first] order.
        assert!((cands[0].x - 7.0).abs() < 1e-12);
        assert!((cands[0].y - 8.0).abs() < 1e-12);
        assert!((cands[0].z - 9.0).abs() < 1e-12);
        assert!((cands[0].qz - 1.0).abs() < 1e-12);
        assert!((cands[1].x - 1.0).abs() < 1e-12);
        assert!((cands[1].y - 2.0).abs() < 1e-12);
        assert!((cands[1].z - 3.0).abs() < 1e-12);
        assert!((cands[1].qw - 1.0).abs() < 1e-12);

        let single = "\n# only one pose\nkf_0 2.5 -1.5 0.5 1.0 0.0 0.0 0.0\n\n";
        let one = parse_saved_pose_candidates_str(single);
        assert_eq!(one.len(), 1);
        assert!((one[0].x - 2.5).abs() < 1e-12);

        assert!(parse_saved_pose_candidates_str("  \n# comment only\n\n").is_empty());
    }
}
