//! SE(3) / SO(3) Lie algebra, pose utilities, symmetric eigensolver, and
//! analytic Jacobians matching `src/localization/map_optimization/pose_math.hpp`
//! and GTSAM `Pose3` right-tangent conventions `[omega_x, omega_y, omega_z, v_x, v_y, v_z]`.
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI};
use std::hash::{BuildHasher, Hasher};

/// Fast non-cryptographic integer hasher (FxHash-style) replacing SipHash in internal voxel maps.
#[derive(Clone, Copy, Default)]
pub(crate) struct FastIntHasher(u64);

impl FastIntHasher {
    const K: u64 = 0x517c_c1b7_2722_0a95;

    #[inline(always)]
    fn mix(&mut self, word: u64) {
        self.0 = (self.0.rotate_left(5) ^ word).wrapping_mul(Self::K);
    }
}

impl Hasher for FastIntHasher {
    #[inline(always)]
    fn finish(&self) -> u64 {
        // Avalanche high bits into low bucket-index bits so clustered 3D voxel tuples
        // spread evenly across both SwissTable bucket indices and top-7 h2 tags.
        let h = self.0 ^ (self.0 >> 27);
        h.wrapping_mul(0x94d0_49bb_1331_11eb) ^ (h >> 31)
    }

    #[inline(always)]
    fn write(&mut self, bytes: &[u8]) {
        let mut chunks = bytes.chunks_exact(8);
        for c in &mut chunks {
            self.mix(u64::from_ne_bytes(c.try_into().unwrap()));
        }
        let rem = chunks.remainder();
        if !rem.is_empty() {
            let mut tail = 0u64;
            for (i, &b) in rem.iter().enumerate() {
                tail |= (b as u64) << (i * 8);
            }
            self.mix(tail);
        }
    }

    #[inline(always)]
    fn write_u32(&mut self, i: u32) {
        self.mix(i as u64);
    }

    #[inline(always)]
    fn write_i32(&mut self, i: i32) {
        self.mix(i as u32 as u64);
    }

    #[inline(always)]
    fn write_u64(&mut self, i: u64) {
        self.mix(i);
    }

    #[inline(always)]
    fn write_i64(&mut self, i: i64) {
        self.mix(i as u64);
    }

    #[inline(always)]
    fn write_usize(&mut self, i: usize) {
        self.mix(i as u64);
    }
}

#[derive(Clone, Copy, Default)]
pub(crate) struct FastIntBuildHasher;

impl BuildHasher for FastIntBuildHasher {
    type Hasher = FastIntHasher;

    #[inline(always)]
    fn build_hasher(&self) -> Self::Hasher {
        FastIntHasher(0)
    }
}

pub(crate) type FastHashMap<K, V> = HashMap<K, V, FastIntBuildHasher>;

#[inline]
pub(crate) fn fast_map_with_capacity<K, V>(cap: usize) -> FastHashMap<K, V> {
    HashMap::with_capacity_and_hasher(cap, FastIntBuildHasher)
}

pub const TWO_PI: f64 = 2.0 * PI;

pub type Mat3 = [[f64; 3]; 3];
pub type Mat4 = [[f64; 4]; 4];
pub type Mat6 = [[f64; 6]; 6];
pub type Mat6x4 = [[f64; 4]; 6];
pub type Mat4x6 = [[f64; 6]; 4];

/// Rigid 3D pose (`T_parent_child`) matching `map_optimization::Pose` binary layout.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapOptPose {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub qw: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
}

impl Default for LtMapOptPose {
    fn default() -> Self {
        Self::identity()
    }
}

impl LtMapOptPose {
    #[inline]
    pub const fn identity() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            qw: 1.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
        }
    }
}

/// 3D point with intensity matching `map_optimization::Point` binary layout.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapOptPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
}

impl LtMapOptPoint {
    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

/// Row-major rigid transform cached from a normalized `LtMapOptPose`.
#[derive(Clone, Copy, Debug)]
pub struct RigidTransform {
    pub r: Mat3,
    pub t: [f64; 3],
}

impl RigidTransform {
    #[inline]
    pub fn from_pose(pose: LtMapOptPose) -> Self {
        let p = normalize_pose(pose);
        Self {
            r: rot_from_unit_quat(p.qw, p.qx, p.qy, p.qz),
            t: [p.x, p.y, p.z],
        }
    }

    #[inline]
    pub fn apply(&self, x: f64, y: f64, z: f64) -> [f64; 3] {
        [
            self.r[0][0] * x + self.r[0][1] * y + self.r[0][2] * z + self.t[0],
            self.r[1][0] * x + self.r[1][1] * y + self.r[1][2] * z + self.t[1],
            self.r[2][0] * x + self.r[2][1] * y + self.r[2][2] * z + self.t[2],
        ]
    }

    #[inline]
    pub fn apply_point(&self, p: LtMapOptPoint) -> LtMapOptPoint {
        let q = self.apply(p.x as f64, p.y as f64, p.z as f64);
        LtMapOptPoint {
            x: q[0] as f32,
            y: q[1] as f32,
            z: q[2] as f32,
            intensity: p.intensity,
        }
    }
}

#[inline]
pub fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
pub fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

#[inline]
pub fn mat3_identity() -> Mat3 {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

#[inline]
pub fn mat3_transpose(m: &Mat3) -> Mat3 {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

#[inline]
pub fn mat3_vec(m: &Mat3, v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

#[inline]
pub fn mat3_t_vec(m: &Mat3, v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    ]
}

#[inline]
pub fn mat3_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

#[inline]
pub fn mat3_add(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][c] + b[r][c];
        }
    }
    out
}

#[inline]
pub fn mat3_scale(a: &Mat3, s: f64) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][c] * s;
        }
    }
    out
}

#[inline]
pub fn mat6_mul(a: &Mat6, b: &Mat6) -> Mat6 {
    let mut out = [[0.0; 6]; 6];
    for r in 0..6 {
        for c in 0..6 {
            let mut sum = 0.0;
            for k in 0..6 {
                sum += a[r][k] * b[k][c];
            }
            out[r][c] = sum;
        }
    }
    out
}

#[inline]
pub fn mat6_mul_6x4(a: &Mat6, b: &Mat6x4) -> Mat6x4 {
    let mut out = [[0.0; 4]; 6];
    for r in 0..6 {
        for c in 0..4 {
            let mut sum = 0.0;
            for k in 0..6 {
                sum += a[r][k] * b[k][c];
            }
            out[r][c] = sum;
        }
    }
    out
}

#[inline]
pub fn skew3(w: [f64; 3]) -> Mat3 {
    [
        [0.0, -w[2], w[1]],
        [w[2], 0.0, -w[0]],
        [-w[1], w[0], 0.0],
    ]
}

#[inline]
pub fn wrap_angle(mut angle: f64) -> f64 {
    if !angle.is_finite() {
        return angle;
    }
    angle = (angle + PI).rem_euclid(TWO_PI) - PI;
    if angle <= -PI {
        angle += TWO_PI;
    }
    angle
}

#[inline]
pub fn is_valid_pose(pose: LtMapOptPose) -> bool {
    let norm = (pose.qw * pose.qw + pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz)
        .sqrt();
    pose.x.is_finite()
        && pose.y.is_finite()
        && pose.z.is_finite()
        && norm.is_finite()
        && (0.9..=1.1).contains(&norm)
}

#[inline]
pub fn normalize_pose(mut pose: LtMapOptPose) -> LtMapOptPose {
    let norm = (pose.qw * pose.qw + pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz)
        .sqrt();
    if !norm.is_finite() || norm <= f64::EPSILON {
        pose.qw = 1.0;
        pose.qx = 0.0;
        pose.qy = 0.0;
        pose.qz = 0.0;
        return pose;
    }
    pose.qw /= norm;
    pose.qx /= norm;
    pose.qy /= norm;
    pose.qz /= norm;
    pose
}

#[inline]
pub fn rot_from_unit_quat(qw: f64, qx: f64, qy: f64, qz: f64) -> Mat3 {
    let xx = qx * qx;
    let yy = qy * qy;
    let zz = qz * qz;
    let xy = qx * qy;
    let xz = qx * qz;
    let yz = qy * qz;
    let wx = qw * qx;
    let wy = qw * qy;
    let wz = qw * qz;
    [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
    ]
}

#[inline]
pub fn rot_from_pose(pose: LtMapOptPose) -> Mat3 {
    let p = normalize_pose(pose);
    rot_from_unit_quat(p.qw, p.qx, p.qy, p.qz)
}

/// Shepperd's method converting a proper rotation matrix `R` to unit quaternion `[qw, qx, qy, qz]`.
pub fn quat_from_rot(r: &Mat3) -> [f64; 4] {
    let trace = r[0][0] + r[1][1] + r[2][2];
    let (qw, qx, qy, qz) = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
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
    let n = (qw * qw + qx * qx + qy * qy + qz * qz).sqrt();
    if n <= f64::EPSILON || !n.is_finite() {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let sign = if qw < 0.0 { -1.0 } else { 1.0 };
    [sign * qw / n, sign * qx / n, sign * qy / n, sign * qz / n]
}

#[inline]
pub fn pose_from_rt(r: &Mat3, t: [f64; 3]) -> LtMapOptPose {
    let q = quat_from_rot(r);
    LtMapOptPose {
        x: t[0],
        y: t[1],
        z: t[2],
        qw: q[0],
        qx: q[1],
        qy: q[2],
        qz: q[3],
    }
}

#[inline]
pub fn rotate_vector(pose: LtMapOptPose, x: f64, y: f64, z: f64) -> [f64; 3] {
    let r = rot_from_unit_quat(pose.qw, pose.qx, pose.qy, pose.qz);
    mat3_vec(&r, [x, y, z])
}

#[inline]
pub fn inverse_pose(input: LtMapOptPose) -> LtMapOptPose {
    let pose = normalize_pose(input);
    let mut out = LtMapOptPose {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        qw: pose.qw,
        qx: -pose.qx,
        qy: -pose.qy,
        qz: -pose.qz,
    };
    let t = rotate_vector(out, -pose.x, -pose.y, -pose.z);
    out.x = t[0];
    out.y = t[1];
    out.z = t[2];
    normalize_pose(out)
}

#[inline]
pub fn compose_pose(lhs_input: LtMapOptPose, rhs_input: LtMapOptPose) -> LtMapOptPose {
    let lhs = normalize_pose(lhs_input);
    let rhs = normalize_pose(rhs_input);
    let t = rotate_vector(lhs, rhs.x, rhs.y, rhs.z);
    normalize_pose(LtMapOptPose {
        x: lhs.x + t[0],
        y: lhs.y + t[1],
        z: lhs.z + t[2],
        qw: lhs.qw * rhs.qw - lhs.qx * rhs.qx - lhs.qy * rhs.qy - lhs.qz * rhs.qz,
        qx: lhs.qw * rhs.qx + lhs.qx * rhs.qw + lhs.qy * rhs.qz - lhs.qz * rhs.qy,
        qy: lhs.qw * rhs.qy - lhs.qx * rhs.qz + lhs.qy * rhs.qw + lhs.qz * rhs.qx,
        qz: lhs.qw * rhs.qz + lhs.qx * rhs.qy - lhs.qy * rhs.qx + lhs.qz * rhs.qw,
    })
}

#[inline]
pub fn between_poses(from: LtMapOptPose, to: LtMapOptPose) -> LtMapOptPose {
    compose_pose(inverse_pose(from), to)
}

#[inline]
pub fn pose_rpy(input: LtMapOptPose) -> [f64; 3] {
    let p = normalize_pose(input);
    let sinr = 2.0 * (p.qw * p.qx + p.qy * p.qz);
    let cosr = 1.0 - 2.0 * (p.qx * p.qx + p.qy * p.qy);
    let roll = sinr.atan2(cosr);
    let sinp = 2.0 * (p.qw * p.qy - p.qz * p.qx);
    let pitch = if sinp.abs() >= 1.0 {
        FRAC_PI_2.copysign(sinp)
    } else {
        sinp.asin()
    };
    let siny = 2.0 * (p.qw * p.qz + p.qx * p.qy);
    let cosy = 1.0 - 2.0 * (p.qy * p.qy + p.qz * p.qz);
    let yaw = siny.atan2(cosy);
    [roll, pitch, yaw]
}

#[inline]
pub fn pose_with_rpy(mut pose: LtMapOptPose, roll: f64, pitch: f64, yaw: f64) -> LtMapOptPose {
    let (sr, cr) = (roll * 0.5).sin_cos();
    let (sp, cp) = (pitch * 0.5).sin_cos();
    let (sy, cy) = (yaw * 0.5).sin_cos();
    pose.qw = cr * cp * cy + sr * sp * sy;
    pose.qx = sr * cp * cy - cr * sp * sy;
    pose.qy = cr * sp * cy + sr * cp * sy;
    pose.qz = cr * cp * sy - sr * sp * cy;
    normalize_pose(pose)
}

#[inline]
pub fn gravity_preserving_alignment(target: LtMapOptPose, source: LtMapOptPose) -> LtMapOptPose {
    let dyaw = wrap_angle(pose_rpy(target)[2] - pose_rpy(source)[2]);
    let mut alignment = pose_with_rpy(LtMapOptPose::identity(), 0.0, 0.0, dyaw);
    let pos = rotate_vector(alignment, source.x, source.y, source.z);
    alignment.x = target.x - pos[0];
    alignment.y = target.y - pos[1];
    alignment.z = target.z - pos[2];
    alignment
}

#[inline]
pub fn pose_xy_distance(lhs: LtMapOptPose, rhs: LtMapOptPose) -> f64 {
    (lhs.x - rhs.x).hypot(lhs.y - rhs.y)
}

#[inline]
pub fn pose_translation_distance(lhs: LtMapOptPose, rhs: LtMapOptPose) -> f64 {
    let dx = lhs.x - rhs.x;
    let dy = lhs.y - rhs.y;
    let dz = lhs.z - rhs.z;
    (dx * dx + dy * dy + dz * dz).sqrt()
}

#[inline]
pub fn pose_yaw_difference(lhs: LtMapOptPose, rhs: LtMapOptPose) -> f64 {
    wrap_angle(pose_rpy(lhs)[2] - pose_rpy(rhs)[2]).abs()
}

#[inline]
pub fn map_gravity_pose(map_body: LtMapOptPose) -> LtMapOptPose {
    let rpy = pose_rpy(map_body);
    pose_with_rpy(map_body, 0.0, 0.0, rpy[2])
}

#[inline]
pub fn gravity_body_pose(map_body: LtMapOptPose) -> LtMapOptPose {
    between_poses(map_gravity_pose(map_body), map_body)
}

#[inline]
pub fn gravity_measurement_to_body(
    gravity_from_to: LtMapOptPose,
    map_body_from: LtMapOptPose,
    map_body_to: LtMapOptPose,
) -> LtMapOptPose {
    compose_pose(
        inverse_pose(gravity_body_pose(map_body_from)),
        compose_pose(gravity_from_to, gravity_body_pose(map_body_to)),
    )
}

#[inline]
pub fn rot_z(theta: f64) -> Mat3 {
    let (s, c) = theta.sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

// ============================================================================
// SO(3) / SE(3) Lie Group Exponential, Logarithm, Adjoint & Jacobians
// ============================================================================

/// SO(3) exponential map `Exp(w)`.
pub fn so3_exp(w: [f64; 3]) -> Mat3 {
    let theta2 = dot3(w, w);
    let (a, b) = if theta2 < 1e-10 {
        (
            1.0 - theta2 / 6.0 + theta2 * theta2 / 120.0,
            0.5 - theta2 / 24.0 + theta2 * theta2 / 720.0,
        )
    } else {
        let theta = theta2.sqrt();
        (theta.sin() / theta, (1.0 - theta.cos()) / theta2)
    };
    let wx = skew3(w);
    let wx2 = mat3_mul(&wx, &wx);
    let eye = mat3_identity();
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = eye[r][c] + a * wx[r][c] + b * wx2[r][c];
        }
    }
    out
}

/// SO(3) logarithm map `Log(R)`.
pub fn so3_log(r: &Mat3) -> [f64; 3] {
    let v = [
        0.5 * (r[2][1] - r[1][2]),
        0.5 * (r[0][2] - r[2][0]),
        0.5 * (r[1][0] - r[0][1]),
    ];
    let sin_theta = norm3(v);
    let cos_theta = (0.5 * (r[0][0] + r[1][1] + r[2][2] - 1.0)).clamp(-1.0, 1.0);
    let theta = sin_theta.atan2(cos_theta);
    if theta < 1e-5 {
        let t2 = theta * theta;
        let scale = 1.0 + t2 / 6.0 + 7.0 * t2 * t2 / 360.0;
        return scale3(v, scale);
    }
    if PI - theta < 1e-5 {
        // Near pi: recover axis from the largest diagonal of (R + I) / 2.
        let mut axis = [0.0; 3];
        let mut k = 0usize;
        if r[1][1] > r[k][k] {
            k = 1;
        }
        if r[2][2] > r[k][k] {
            k = 2;
        }
        let uk = (0.5 * (r[k][k] + 1.0)).max(0.0).sqrt();
        axis[k] = uk;
        if uk > 1e-12 {
            for j in 0..3 {
                if j != k {
                    axis[j] = 0.25 * (r[j][k] + r[k][j]) / uk;
                }
            }
        }
        let n = norm3(axis);
        if n > 1e-12 {
            axis = scale3(axis, 1.0 / n);
        } else {
            axis = [1.0, 0.0, 0.0];
        }
        if dot3(axis, v) < 0.0 {
            axis = scale3(axis, -1.0);
        }
        return scale3(axis, theta);
    }
    scale3(v, theta / sin_theta)
}

/// SO(3) left Jacobian `J_l(w)`.
pub fn so3_left_jacobian(w: [f64; 3]) -> Mat3 {
    let theta2 = dot3(w, w);
    let (a, b) = if theta2 < 1e-8 {
        (
            0.5 - theta2 / 24.0 + theta2 * theta2 / 720.0,
            1.0 / 6.0 - theta2 / 120.0 + theta2 * theta2 / 5040.0,
        )
    } else {
        let theta = theta2.sqrt();
        (
            (1.0 - theta.cos()) / theta2,
            (theta - theta.sin()) / (theta2 * theta),
        )
    };
    let wx = skew3(w);
    let wx2 = mat3_mul(&wx, &wx);
    let eye = mat3_identity();
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = eye[r][c] + a * wx[r][c] + b * wx2[r][c];
        }
    }
    out
}

/// SO(3) right Jacobian `J_r(w) = J_l(-w)`.
#[inline]
pub fn so3_right_jacobian(w: [f64; 3]) -> Mat3 {
    so3_left_jacobian([-w[0], -w[1], -w[2]])
}

/// Inverse SO(3) left Jacobian `J_l(w)^{-1}`.
pub fn so3_left_jacobian_inv(w: [f64; 3]) -> Mat3 {
    let theta2 = dot3(w, w);
    let c = if theta2 < 1e-8 {
        1.0 / 12.0 + theta2 / 720.0 + theta2 * theta2 / 30240.0
    } else {
        let theta = theta2.sqrt();
        let half = 0.5 * theta;
        1.0 / theta2 - half.cos() / (theta * 2.0 * half.sin())
    };
    let wx = skew3(w);
    let wx2 = mat3_mul(&wx, &wx);
    let eye = mat3_identity();
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for col in 0..3 {
            out[r][col] = eye[r][col] - 0.5 * wx[r][col] + c * wx2[r][col];
        }
    }
    out
}

/// Inverse SO(3) right Jacobian `J_r(w)^{-1} = J_l(-w)^{-1}`.
#[inline]
pub fn so3_right_jacobian_inv(w: [f64; 3]) -> Mat3 {
    so3_left_jacobian_inv([-w[0], -w[1], -w[2]])
}

/// SE(3) exponential map `Exp([w; v]) -> (R, t)` matching GTSAM `Pose3::Expmap`.
pub fn se3_exp(xi: &[f64; 6]) -> (Mat3, [f64; 3]) {
    let w = [xi[0], xi[1], xi[2]];
    let v = [xi[3], xi[4], xi[5]];
    let r = so3_exp(w);
    let jl = so3_left_jacobian(w);
    let t = mat3_vec(&jl, v);
    (r, t)
}

/// SE(3) logarithm map `Log(R, t) -> [w; v]` matching GTSAM `Pose3::Logmap`.
pub fn se3_log(r: &Mat3, t: [f64; 3]) -> [f64; 6] {
    let w = so3_log(r);
    let jl_inv = so3_left_jacobian_inv(w);
    let v = mat3_vec(&jl_inv, t);
    [w[0], w[1], w[2], v[0], v[1], v[2]]
}

/// SE(3) exponential returning a normalized `LtMapOptPose`.
#[inline]
pub fn se3_exp_pose(xi: &[f64; 6]) -> LtMapOptPose {
    let (r, t) = se3_exp(xi);
    pose_from_rt(&r, t)
}

/// SE(3) logarithm from `LtMapOptPose`.
#[inline]
pub fn se3_log_pose(pose: LtMapOptPose) -> [f64; 6] {
    let tf = RigidTransform::from_pose(pose);
    se3_log(&tf.r, tf.t)
}

/// SE(3) 6x6 Adjoint matrix `Ad_T` in `[omega; v]` order.
pub fn se3_adjoint(r: &Mat3, t: [f64; 3]) -> Mat6 {
    let txr = mat3_mul(&skew3(t), r);
    let mut adj = [[0.0; 6]; 6];
    for row in 0..3 {
        for col in 0..3 {
            adj[row][col] = r[row][col];
            adj[row + 3][col] = txr[row][col];
            adj[row + 3][col + 3] = r[row][col];
        }
    }
    adj
}

/// Inverse SE(3) 6x6 Adjoint `Ad_{T^{-1}} = Ad_T^{-1}`.
pub fn se3_adjoint_inv(r: &Mat3, t: [f64; 3]) -> Mat6 {
    let rt = mat3_transpose(r);
    let neg_rt_t = scale3(mat3_vec(&rt, t), -1.0);
    se3_adjoint(&rt, neg_rt_t)
}

/// Lower-left 3x3 coupling block `Q_l(w, v)` of the SE(3) left Jacobian (Barfoot eq. 7.86a).
fn se3_q_left(w: [f64; 3], v: [f64; 3]) -> Mat3 {
    let theta2 = dot3(w, w);
    let (c1, c2, c3) = if theta2 < 1e-6 {
        let theta4 = theta2 * theta2;
        (
            1.0 / 6.0 - theta2 / 120.0 + theta4 / 5040.0,
            1.0 / 24.0 - theta2 / 720.0 + theta4 / 40320.0,
            1.0 / 120.0 - theta2 / 2520.0 + theta4 / 120960.0,
        )
    } else {
        let theta = theta2.sqrt();
        let (st, ct) = theta.sin_cos();
        let theta3 = theta2 * theta;
        let theta4 = theta2 * theta2;
        let theta5 = theta4 * theta;
        (
            (theta - st) / theta3,
            (theta2 + 2.0 * ct - 2.0) / (2.0 * theta4),
            (2.0 * theta - 3.0 * st + theta * ct) / (2.0 * theta5),
        )
    };
    let wm = skew3(w);
    let vm = skew3(v);
    let wm2 = mat3_mul(&wm, &wm);
    let wv = mat3_mul(&wm, &vm);
    let vw = mat3_mul(&vm, &wm);
    let wvw = mat3_mul(&wv, &wm);
    let w2v = mat3_mul(&wm2, &vm);
    let vw2 = mat3_mul(&vm, &wm2);
    let wvw2 = mat3_mul(&wv, &wm2);
    let w2vw = mat3_mul(&wm2, &vw);

    let mut q = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            q[r][c] = 0.5 * vm[r][c]
                + c1 * (wv[r][c] + vw[r][c] + wvw[r][c])
                + c2 * (w2v[r][c] + vw2[r][c] - 3.0 * wvw[r][c])
                + c3 * (wvw2[r][c] + w2vw[r][c]);
        }
    }
    q
}

/// Inverse SE(3) right Jacobian `J_r(xi)^{-1}` = `d/d(delta) Log(Exp(xi) * Exp(delta))|_{0}`.
pub fn se3_right_jacobian_inv(xi: &[f64; 6]) -> Mat6 {
    let w = [xi[0], xi[1], xi[2]];
    let v = [xi[3], xi[4], xi[5]];
    let jr_inv = so3_right_jacobian_inv(w);
    let qr = se3_q_left([-w[0], -w[1], -w[2]], [-v[0], -v[1], -v[2]]);
    let tmp = mat3_mul(&jr_inv, &qr);
    let lower_left = mat3_scale(&mat3_mul(&tmp, &jr_inv), -1.0);
    let mut out = [[0.0; 6]; 6];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = jr_inv[r][c];
            out[r + 3][c] = lower_left[r][c];
            out[r + 3][c + 3] = jr_inv[r][c];
        }
    }
    out
}

/// Exact SE(3) relative pose residual `e = Log(Z^{-1} * T_from^{-1} * T_to)` and its
/// analytic 6x6 right-tangent Jacobians `(H_from, H_to)`.
pub fn se3_between_residual_and_jacobians(
    z_r: &Mat3,
    z_t: [f64; 3],
    from_r: &Mat3,
    from_t: [f64; 3],
    to_r: &Mat3,
    to_t: [f64; 3],
) -> ([f64; 6], Mat6, Mat6) {
    // predicted P = T_from^{-1} * T_to
    let from_rt = mat3_transpose(from_r);
    let p_r = mat3_mul(&from_rt, to_r);
    let p_t = mat3_vec(&from_rt, sub3(to_t, from_t));

    // delta = Z^{-1} * P
    let z_rt = mat3_transpose(z_r);
    let d_r = mat3_mul(&z_rt, &p_r);
    let d_t = mat3_vec(&z_rt, sub3(p_t, z_t));

    let err = se3_log(&d_r, d_t);
    let h_log = se3_right_jacobian_inv(&err);
    let adj_p_inv = se3_adjoint_inv(&p_r, p_t);

    let mut neg_adj_p_inv = [[0.0; 6]; 6];
    for r in 0..6 {
        for c in 0..6 {
            neg_adj_p_inv[r][c] = -adj_p_inv[r][c];
        }
    }
    let h_from = mat6_mul(&h_log, &neg_adj_p_inv);
    let h_to = h_log;
    (err, h_from, h_to)
}

/// Exact gravity-constrained relative pose evaluation matching `gravity_graph.cpp`.
/// State order per pose is `[delta_yaw, x, y, z]`.
pub fn evaluate_gravity_relative_rt(
    z_r: &Mat3,
    z_t: [f64; 3],
    from_ref_r: &Mat3,
    to_ref_r: &Mat3,
    from_state: [f64; 4],
    to_state: [f64; 4],
    compute_jacobians: bool,
) -> ([f64; 6], Mat6x4, Mat6x4) {
    let from_r = mat3_mul(&rot_z(from_state[0]), from_ref_r);
    let to_r = mat3_mul(&rot_z(to_state[0]), to_ref_r);
    let from_t = [from_state[1], from_state[2], from_state[3]];
    let to_t = [to_state[1], to_state[2], to_state[3]];

    if !compute_jacobians {
        let from_rt = mat3_transpose(&from_r);
        let p_r = mat3_mul(&from_rt, &to_r);
        let p_t = mat3_vec(&from_rt, sub3(to_t, from_t));
        let z_rt = mat3_transpose(z_r);
        let d_r = mat3_mul(&z_rt, &p_r);
        let d_t = mat3_vec(&z_rt, sub3(p_t, z_t));
        return (se3_log(&d_r, d_t), [[0.0; 4]; 6], [[0.0; 4]; 6]);
    }

    let (err, h6_from, h6_to) =
        se3_between_residual_and_jacobians(z_r, z_t, &from_r, from_t, &to_r, to_t);

    // R_z(theta) leaves e_z invariant, so R(theta)^T * e_z = R_ref^T * e_z (row 2 of R_ref).
    let make_pose_jac = |rot: &Mat3, ref_r: &Mat3| -> Mat6x4 {
        let mut h = [[0.0; 4]; 6];
        h[0][0] = ref_r[2][0];
        h[1][0] = ref_r[2][1];
        h[2][0] = ref_r[2][2];
        for r in 0..3 {
            for c in 0..3 {
                h[3 + r][1 + c] = rot[c][r];
            }
        }
        h
    };
    let h_from = mat6_mul_6x4(&h6_from, &make_pose_jac(&from_r, from_ref_r));
    let h_to = mat6_mul_6x4(&h6_to, &make_pose_jac(&to_r, to_ref_r));
    (err, h_from, h_to)
}

/// Wrapper accepting `LtMapOptPose` inputs matching `detail::evaluate_gravity_relative`.
pub fn evaluate_gravity_relative(
    relative: LtMapOptPose,
    from_ref: LtMapOptPose,
    to_ref: LtMapOptPose,
    from_state: [f64; 4],
    to_state: [f64; 4],
) -> ([f64; 6], Mat6x4, Mat6x4) {
    let rel_tf = RigidTransform::from_pose(relative);
    let from_ref_r = rot_from_pose(from_ref);
    let to_ref_r = rot_from_pose(to_ref);
    evaluate_gravity_relative_rt(
        &rel_tf.r,
        rel_tf.t,
        &from_ref_r,
        &to_ref_r,
        from_state,
        to_state,
        true,
    )
}

// ============================================================================
// Small Fixed-Size Symmetric Eigensolver & Upper-21 Packing
// ============================================================================

/// Unpack row-major upper triangle (21 elements) into a symmetric 6x6 matrix.
pub fn unpack_upper_21(upper: &[f64; 21]) -> Mat6 {
    let mut m = [[0.0; 6]; 6];
    let mut k = 0usize;
    for r in 0..6 {
        for c in r..6 {
            let v = upper[k];
            m[r][c] = v;
            m[c][r] = v;
            k += 1;
        }
    }
    m
}

/// Pack symmetric 6x6 matrix into row-major upper triangle (21 elements).
pub fn pack_upper_21(m: &Mat6) -> [f64; 21] {
    let mut out = [0.0; 21];
    let mut k = 0usize;
    for r in 0..6 {
        for c in r..6 {
            out[k] = m[r][c];
            k += 1;
        }
    }
    out
}

/// Rutishauser cyclic Jacobi eigensolver for small fixed-size real symmetric matrices.
/// Returns `(eigenvalues, eigenvectors)` sorted ascending with orthonormal columns
/// stored in `eigenvectors[row][col]` and deterministic column signs.
pub fn sym_eigen<const N: usize>(mat: &[[f64; N]; N]) -> Option<([f64; N], [[f64; N]; N])> {
    for row in mat {
        for &val in row {
            if !val.is_finite() {
                return None;
            }
        }
    }
    let mut a = *mat;
    for i in 0..N {
        for j in (i + 1)..N {
            let s = 0.5 * (a[i][j] + a[j][i]);
            a[i][j] = s;
            a[j][i] = s;
        }
    }
    let mut v = [[0.0; N]; N];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }

    const MAX_SWEEPS: usize = 64;
    let mut converged = false;
    for _ in 0..MAX_SWEEPS {
        let mut max_off = 0.0_f64;
        let mut max_diag = 0.0_f64;
        for i in 0..N {
            max_diag = max_diag.max(a[i][i].abs());
            for j in (i + 1)..N {
                max_off = max_off.max(a[i][j].abs());
            }
        }
        if max_off == 0.0 || max_off <= 4.0 * f64::EPSILON * max_diag {
            converged = true;
            break;
        }
        for p in 0..N {
            for q in (p + 1)..N {
                let apq = a[p][q];
                if apq == 0.0 {
                    continue;
                }
                let app = a[p][p];
                let aqq = a[q][q];
                let diff = aqq - app;
                let t = if apq.abs() * 1e18 < diff.abs() {
                    apq / diff
                } else {
                    let phi = diff / (2.0 * apq);
                    let denom = phi.abs() + (1.0 + phi * phi).sqrt();
                    if phi < 0.0 {
                        -1.0 / denom
                    } else {
                        1.0 / denom
                    }
                };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;
                let tau = s / (1.0 + c);
                let h = t * apq;
                a[p][p] = app - h;
                a[q][q] = aqq + h;
                a[p][q] = 0.0;
                a[q][p] = 0.0;
                for r in 0..N {
                    if r != p && r != q {
                        let arp = a[r][p];
                        let arq = a[r][q];
                        a[r][p] = arp - s * (arq + tau * arp);
                        a[p][r] = a[r][p];
                        a[r][q] = arq + s * (arp - tau * arq);
                        a[q][r] = a[r][q];
                    }
                }
                for row in v.iter_mut() {
                    let vrp = row[p];
                    let vrq = row[q];
                    row[p] = vrp - s * (vrq + tau * vrp);
                    row[q] = vrq + s * (vrp - tau * vrq);
                }
            }
        }
    }
    if !converged {
        return None;
    }

    let mut evals = [0.0; N];
    for i in 0..N {
        if !a[i][i].is_finite() {
            return None;
        }
        evals[i] = a[i][i];
    }

    for i in 1..N {
        let key_val = evals[i];
        let mut key_col = [0.0; N];
        for r in 0..N {
            key_col[r] = v[r][i];
        }
        let mut j = i;
        while j > 0 && evals[j - 1] > key_val {
            evals[j] = evals[j - 1];
            for r in 0..N {
                v[r][j] = v[r][j - 1];
            }
            j -= 1;
        }
        evals[j] = key_val;
        for r in 0..N {
            v[r][j] = key_col[r];
        }
    }

    for col in 0..N {
        let mut best_row = 0;
        let mut best_abs = v[0][col].abs();
        for r in 1..N {
            let av = v[r][col].abs();
            if av > best_abs {
                best_abs = av;
                best_row = r;
            }
        }
        if v[best_row][col] < 0.0 {
            for row in v.iter_mut() {
                row[col] = -row[col];
            }
        }
    }

    Some((evals, v))
}

/// Project a symmetric 6x6 information matrix onto the PSD cone by clamping
/// negative eigenvalues to zero (matching GTSAM whitening of rank-4 information).
pub fn project_psd_6x6(info: &Mat6) -> Option<Mat6> {
    let (evals, evecs) = sym_eigen(info)?;
    let mut out = [[0.0; 6]; 6];
    for k in 0..6 {
        let lam = evals[k].max(0.0);
        if lam <= 0.0 {
            continue;
        }
        for r in 0..6 {
            let vr = evecs[r][k] * lam;
            for c in r..6 {
                out[r][c] += vr * evecs[c][k];
            }
        }
    }
    for r in 0..6 {
        for c in (r + 1)..6 {
            out[c][r] = out[r][c];
        }
    }
    Some(out)
}
