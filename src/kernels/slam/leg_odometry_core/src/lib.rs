//! Zero-dependency quadruped leg forward kinematics, Jacobian, and contact
//! velocity residual kernel with C ABI for `src/localization/leg_odometry`.

use std::ffi::c_char;
use std::slice;

pub const LT_LEG_OK: i32 = 0;
pub const LT_LEG_ERR_NULL_PTR: i32 = -1;
pub const LT_LEG_ERR_INVALID_MODEL: i32 = -2;
pub const LT_LEG_ERR_INVALID_JOINT: i32 = -3;
pub const LT_LEG_ERR_NONFINITE: i32 = -4;

pub const LT_LEG_CONTACT_UNKNOWN: u32 = 0;
pub const LT_LEG_CONTACT_SWING: u32 = 1;
pub const LT_LEG_CONTACT_STANCE: u32 = 2;
pub const LT_LEG_CONTACT_SLIPPING: u32 = 3;

pub const LT_LEG_STATUS_AVAILABLE: u32 = 0;
pub const LT_LEG_STATUS_UNKNOWN_CONTACT: u32 = 1;
pub const LT_LEG_STATUS_SWING: u32 = 2;
pub const LT_LEG_STATUS_SLIPPING: u32 = 3;
pub const LT_LEG_STATUS_UNALIGNED_TIME: u32 = 4;
pub const LT_LEG_STATUS_INVALID_TIME: u32 = 5;
pub const LT_LEG_STATUS_FUTURE_SAMPLE: u32 = 6;
pub const LT_LEG_STATUS_STALE_SAMPLE: u32 = 7;
pub const LT_LEG_STATUS_SAMPLE_SKEW: u32 = 8;
pub const LT_LEG_STATUS_INVALID_INPUT: u32 = 9;

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct LtLegRevoluteJoint {
    /// 4x4 homogeneous transform stored column-major (Eigen::Isometry3d layout).
    pub parent_from_joint: [f64; 16],
    pub axis_joint: [f64; 3],
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct LtLegContactObservation {
    pub q_rad: *const f64,
    pub q_len: usize,
    pub dq_rps: *const f64,
    pub dq_len: usize,
    pub omega_body_rps: [f64; 3],
    pub contact: u32,
    pub timestamps_aligned: u32,
    pub joint_stamp_s: f64,
    pub gyro_stamp_s: f64,
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct LtLegEvaluationWindow {
    pub query_stamp_s: f64,
    pub max_age_s: f64,
    pub max_skew_s: f64,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct LtLegContactVelocityOut {
    pub measurement_stamp_s: f64,
    pub point_position_body: [f64; 3],
    pub velocity_at_origin_body_mps: [f64; 3],
    pub contact_velocity_residual_body_mps: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KinematicsError {
    InvalidModel,
    InvalidJoint,
    NonFinite,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContactState {
    Unknown,
    Swing,
    Stance,
    Slipping,
}

impl ContactState {
    pub fn from_u32(value: u32) -> Self {
        match value {
            LT_LEG_CONTACT_SWING => Self::Swing,
            LT_LEG_CONTACT_STANCE => Self::Stance,
            LT_LEG_CONTACT_SLIPPING => Self::Slipping,
            _ => Self::Unknown,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum ContactVelocityStatus {
    Available = LT_LEG_STATUS_AVAILABLE,
    UnknownContact = LT_LEG_STATUS_UNKNOWN_CONTACT,
    Swing = LT_LEG_STATUS_SWING,
    Slipping = LT_LEG_STATUS_SLIPPING,
    UnalignedTime = LT_LEG_STATUS_UNALIGNED_TIME,
    InvalidTime = LT_LEG_STATUS_INVALID_TIME,
    FutureSample = LT_LEG_STATUS_FUTURE_SAMPLE,
    StaleSample = LT_LEG_STATUS_STALE_SAMPLE,
    SampleSkew = LT_LEG_STATUS_SAMPLE_SKEW,
    InvalidInput = LT_LEG_STATUS_INVALID_INPUT,
}

#[derive(Debug, Clone)]
pub struct Kinematics {
    pub point_position_body: [f64; 3],
    /// 3 x N Jacobian stored column-major (`col i` occupies `3*i .. 3*i + 3`).
    pub position_jacobian_col_major: Vec<f64>,
}

#[derive(Debug, Clone)]
pub struct ContactVelocity {
    pub measurement_stamp_s: f64,
    pub kinematics: Kinematics,
    pub velocity_at_origin_body_mps: [f64; 3],
    pub contact_velocity_residual_body_mps: [f64; 3],
}

#[derive(Debug, Clone)]
pub struct ContactVelocityResult {
    pub status: ContactVelocityStatus,
    pub measurement: Option<ContactVelocity>,
}

#[derive(Debug, Clone, Copy)]
pub struct ContactObservationRef<'a> {
    pub q_rad: &'a [f64],
    pub dq_rps: &'a [f64],
    pub omega_body_rps: [f64; 3],
    pub contact: ContactState,
    pub timestamps_aligned: bool,
    pub joint_stamp_s: f64,
    pub gyro_stamp_s: f64,
}

#[derive(Debug, Clone, Copy)]
struct Isometry3 {
    rot: [[f64; 3]; 3],
    trans: [f64; 3],
}

impl Isometry3 {
    const fn identity() -> Self {
        Self {
            rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            trans: [0.0, 0.0, 0.0],
        }
    }

    fn from_col_major(m: &[f64; 16]) -> Self {
        Self {
            rot: [
                [m[0], m[4], m[8]],
                [m[1], m[5], m[9]],
                [m[2], m[6], m[10]],
            ],
            trans: [m[12], m[13], m[14]],
        }
    }

    fn compose(&self, rhs: &Self) -> Self {
        Self {
            rot: mat3_mul(&self.rot, &rhs.rot),
            trans: add3(mat3_mul_vec3(&self.rot, rhs.trans), self.trans),
        }
    }

    fn rotate_axis_angle(&mut self, angle: f64, unit_axis: [f64; 3]) {
        let rot = rodrigues(angle, unit_axis);
        self.rot = mat3_mul(&self.rot, &rot);
    }

    fn transform_point(&self, p: [f64; 3]) -> [f64; 3] {
        add3(mat3_mul_vec3(&self.rot, p), self.trans)
    }
}

#[inline]
fn vec3_all_finite(v: [f64; 3]) -> bool {
    v[0].is_finite() && v[1].is_finite() && v[2].is_finite()
}

#[inline]
fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn mat3_mul_vec3(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

#[inline]
fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

#[inline]
fn rodrigues(angle: f64, u: [f64; 3]) -> [[f64; 3]; 3] {
    let (s, c) = angle.sin_cos();
    let t = 1.0 - c;
    let [ux, uy, uz] = u;
    [
        [t * ux * ux + c, t * ux * uy - s * uz, t * ux * uz + s * uy],
        [t * ux * uy + s * uz, t * uy * uy + c, t * uy * uz - s * ux],
        [t * ux * uz - s * uy, t * uy * uz + s * ux, t * uz * uz + c],
    ]
}

fn is_rigid(m: &[f64; 16]) -> bool {
    if !m.iter().all(|v| v.is_finite()) {
        return false;
    }
    // Check R^T * R == I within 1e-9 max abs entry.
    for i in 0..3 {
        let ci = i * 4;
        for j in 0..3 {
            let cj = j * 4;
            let dot = m[ci] * m[cj] + m[ci + 1] * m[cj + 1] + m[ci + 2] * m[cj + 2];
            let target = if i == j { 1.0 } else { 0.0 };
            if !((dot - target).abs() < 1e-9) {
                return false;
            }
        }
    }
    // det(R) == +1 within 1e-9.
    let r00 = m[0];
    let r10 = m[1];
    let r20 = m[2];
    let r01 = m[4];
    let r11 = m[5];
    let r21 = m[6];
    let r02 = m[8];
    let r12 = m[9];
    let r22 = m[10];
    let det =
        r00 * (r11 * r22 - r12 * r21) - r01 * (r10 * r22 - r12 * r20) + r02 * (r10 * r21 - r11 * r20);
    if !((det - 1.0).abs() < 1e-9) {
        return false;
    }
    // Homogeneous bottom row [0, 0, 0, 1] within 1e-9.
    m[3].abs() < 1e-9 && m[7].abs() < 1e-9 && m[11].abs() < 1e-9 && (m[15] - 1.0).abs() < 1e-9
}

pub fn forward_kinematics(
    joints: &[LtLegRevoluteJoint],
    last_link_from_tip: &[f64; 16],
    q_rad: &[f64],
    point_tip: [f64; 3],
) -> Result<Kinematics, KinematicsError> {
    if joints.is_empty()
        || q_rad.len() != joints.len()
        || !q_rad.iter().all(|v| v.is_finite())
        || !vec3_all_finite(point_tip)
        || !is_rigid(last_link_from_tip)
    {
        return Err(KinematicsError::InvalidModel);
    }

    let n = joints.len();
    let mut body_from_link = Isometry3::identity();
    let mut origins = Vec::with_capacity(n);
    let mut axes = Vec::with_capacity(n);

    for (joint, &q) in joints.iter().zip(q_rad.iter()) {
        let ax = joint.axis_joint;
        let axis_norm = (ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]).sqrt();
        if !is_rigid(&joint.parent_from_joint)
            || !vec3_all_finite(ax)
            || !axis_norm.is_finite()
            || axis_norm <= 0.0
        {
            return Err(KinematicsError::InvalidJoint);
        }
        let unit_axis = [ax[0] / axis_norm, ax[1] / axis_norm, ax[2] / axis_norm];
        body_from_link = body_from_link.compose(&Isometry3::from_col_major(&joint.parent_from_joint));
        origins.push(body_from_link.trans);
        axes.push(mat3_mul_vec3(&body_from_link.rot, unit_axis));
        body_from_link.rotate_axis_angle(q, unit_axis);
    }

    let body_from_tip = body_from_link.compose(&Isometry3::from_col_major(last_link_from_tip));
    let point_position_body = body_from_tip.transform_point(point_tip);

    let mut jacobian = Vec::with_capacity(n * 3);
    for i in 0..n {
        let col = cross3(axes[i], sub3(point_position_body, origins[i]));
        jacobian.extend_from_slice(&col);
    }

    if !vec3_all_finite(point_position_body) || !jacobian.iter().all(|v| v.is_finite()) {
        return Err(KinematicsError::NonFinite);
    }

    Ok(Kinematics {
        point_position_body,
        position_jacobian_col_major: jacobian,
    })
}

pub fn evaluate_contact_velocity(
    joints: &[LtLegRevoluteJoint],
    last_link_from_tip: &[f64; 16],
    observation: &ContactObservationRef<'_>,
    window: &LtLegEvaluationWindow,
    point_tip: [f64; 3],
    velocity_origin_body: [f64; 3],
    predicted_velocity_body_mps: [f64; 3],
) -> ContactVelocityResult {
    let unavailable = |status| ContactVelocityResult {
        status,
        measurement: None,
    };

    match observation.contact {
        ContactState::Unknown => return unavailable(ContactVelocityStatus::UnknownContact),
        ContactState::Swing => return unavailable(ContactVelocityStatus::Swing),
        ContactState::Slipping => return unavailable(ContactVelocityStatus::Slipping),
        ContactState::Stance => {}
    }

    if !observation.timestamps_aligned {
        return unavailable(ContactVelocityStatus::UnalignedTime);
    }
    if !window.query_stamp_s.is_finite()
        || !window.max_age_s.is_finite()
        || !window.max_skew_s.is_finite()
        || window.max_age_s < 0.0
        || window.max_skew_s < 0.0
        || !observation.joint_stamp_s.is_finite()
        || !observation.gyro_stamp_s.is_finite()
    {
        return unavailable(ContactVelocityStatus::InvalidTime);
    }
    if observation.joint_stamp_s > window.query_stamp_s
        || observation.gyro_stamp_s > window.query_stamp_s
    {
        return unavailable(ContactVelocityStatus::FutureSample);
    }
    if window.query_stamp_s - observation.joint_stamp_s > window.max_age_s
        || window.query_stamp_s - observation.gyro_stamp_s > window.max_age_s
    {
        return unavailable(ContactVelocityStatus::StaleSample);
    }
    if (observation.joint_stamp_s - observation.gyro_stamp_s).abs() > window.max_skew_s {
        return unavailable(ContactVelocityStatus::SampleSkew);
    }
    if observation.dq_rps.len() != observation.q_rad.len()
        || !observation.dq_rps.iter().all(|v| v.is_finite())
        || !vec3_all_finite(observation.omega_body_rps)
        || !vec3_all_finite(velocity_origin_body)
        || !vec3_all_finite(predicted_velocity_body_mps)
    {
        return unavailable(ContactVelocityStatus::InvalidInput);
    }

    let kinematics = match forward_kinematics(joints, last_link_from_tip, observation.q_rad, point_tip) {
        Ok(k) => k,
        Err(_) => return unavailable(ContactVelocityStatus::InvalidInput),
    };

    let mut j_dq = [0.0; 3];
    for (i, &dq) in observation.dq_rps.iter().enumerate() {
        let base = i * 3;
        j_dq[0] += kinematics.position_jacobian_col_major[base] * dq;
        j_dq[1] += kinematics.position_jacobian_col_major[base + 1] * dq;
        j_dq[2] += kinematics.position_jacobian_col_major[base + 2] * dq;
    }

    let lever = sub3(kinematics.point_position_body, velocity_origin_body);
    let point_velocity_relative = add3(cross3(observation.omega_body_rps, lever), j_dq);
    let velocity_at_origin_body_mps = [
        -point_velocity_relative[0],
        -point_velocity_relative[1],
        -point_velocity_relative[2],
    ];
    let contact_velocity_residual_body_mps = add3(predicted_velocity_body_mps, point_velocity_relative);

    if !vec3_all_finite(velocity_at_origin_body_mps)
        || !vec3_all_finite(contact_velocity_residual_body_mps)
    {
        return unavailable(ContactVelocityStatus::InvalidInput);
    }

    ContactVelocityResult {
        status: ContactVelocityStatus::Available,
        measurement: Some(ContactVelocity {
            measurement_stamp_s: observation.joint_stamp_s,
            kinematics,
            velocity_at_origin_body_mps,
            contact_velocity_residual_body_mps,
        }),
    }
}

pub fn contact_velocity_status_name(status: u32) -> &'static [u8] {
    match status {
        LT_LEG_STATUS_AVAILABLE => b"available\0",
        LT_LEG_STATUS_UNKNOWN_CONTACT => b"unknown_contact\0",
        LT_LEG_STATUS_SWING => b"swing\0",
        LT_LEG_STATUS_SLIPPING => b"slipping\0",
        LT_LEG_STATUS_UNALIGNED_TIME => b"unaligned_time\0",
        LT_LEG_STATUS_INVALID_TIME => b"invalid_time\0",
        LT_LEG_STATUS_FUTURE_SAMPLE => b"future_sample\0",
        LT_LEG_STATUS_STALE_SAMPLE => b"stale_sample\0",
        LT_LEG_STATUS_SAMPLE_SKEW => b"sample_skew\0",
        LT_LEG_STATUS_INVALID_INPUT => b"invalid_input\0",
        _ => b"invalid_input\0",
    }
}

unsafe fn slice_from_raw<'a, T>(ptr: *const T, len: usize) -> Option<&'a [T]> {
    if len == 0 {
        Some(&[])
    } else if ptr.is_null() {
        None
    } else {
        Some(slice::from_raw_parts(ptr, len))
    }
}

/// # Safety
/// All non-empty input/output pointers must be valid for their declared lengths.
#[no_mangle]
pub unsafe extern "C" fn lt_leg_forward_kinematics(
    joints: *const LtLegRevoluteJoint,
    joint_count: usize,
    last_link_from_tip: *const f64,
    q_rad: *const f64,
    q_len: usize,
    point_tip: *const f64,
    out_position_body: *mut f64,
    out_jacobian_col_major: *mut f64,
    out_jacobian_len: usize,
) -> i32 {
    if last_link_from_tip.is_null() || point_tip.is_null() || out_position_body.is_null() {
        return LT_LEG_ERR_NULL_PTR;
    }
    let Some(joints_slice) = slice_from_raw(joints, joint_count) else {
        return LT_LEG_ERR_NULL_PTR;
    };
    let Some(q_slice) = slice_from_raw(q_rad, q_len) else {
        return LT_LEG_ERR_NULL_PTR;
    };
    let Some(required_jac_len) = joint_count.checked_mul(3) else {
        return LT_LEG_ERR_INVALID_MODEL;
    };
    if required_jac_len > 0 && (out_jacobian_col_major.is_null() || out_jacobian_len < required_jac_len) {
        return LT_LEG_ERR_NULL_PTR;
    }

    let mut tip_tf = [0.0; 16];
    tip_tf.copy_from_slice(slice::from_raw_parts(last_link_from_tip, 16));
    let mut pt = [0.0; 3];
    pt.copy_from_slice(slice::from_raw_parts(point_tip, 3));

    match forward_kinematics(joints_slice, &tip_tf, q_slice, pt) {
        Ok(kin) => {
            slice::from_raw_parts_mut(out_position_body, 3).copy_from_slice(&kin.point_position_body);
            if required_jac_len > 0 {
                slice::from_raw_parts_mut(out_jacobian_col_major, required_jac_len)
                    .copy_from_slice(&kin.position_jacobian_col_major);
            }
            LT_LEG_OK
        }
        Err(KinematicsError::InvalidModel) => LT_LEG_ERR_INVALID_MODEL,
        Err(KinematicsError::InvalidJoint) => LT_LEG_ERR_INVALID_JOINT,
        Err(KinematicsError::NonFinite) => LT_LEG_ERR_NONFINITE,
    }
}

/// # Safety
/// All non-empty input/output pointers must be valid for their declared lengths.
#[no_mangle]
pub unsafe extern "C" fn lt_leg_evaluate_contact_velocity(
    joints: *const LtLegRevoluteJoint,
    joint_count: usize,
    last_link_from_tip: *const f64,
    observation: *const LtLegContactObservation,
    window: *const LtLegEvaluationWindow,
    point_tip: *const f64,
    velocity_origin_body: *const f64,
    predicted_velocity_body_mps: *const f64,
    out_measurement: *mut LtLegContactVelocityOut,
    out_jacobian_col_major: *mut f64,
    out_jacobian_len: usize,
) -> u32 {
    if last_link_from_tip.is_null()
        || observation.is_null()
        || window.is_null()
        || point_tip.is_null()
        || velocity_origin_body.is_null()
        || predicted_velocity_body_mps.is_null()
        || out_measurement.is_null()
    {
        return LT_LEG_STATUS_INVALID_INPUT;
    }

    let obs_raw = &*observation;
    let win_raw = &*window;

    let Some(joints_slice) = slice_from_raw(joints, joint_count) else {
        return LT_LEG_STATUS_INVALID_INPUT;
    };
    let Some(q_slice) = slice_from_raw(obs_raw.q_rad, obs_raw.q_len) else {
        return LT_LEG_STATUS_INVALID_INPUT;
    };
    let Some(dq_slice) = slice_from_raw(obs_raw.dq_rps, obs_raw.dq_len) else {
        return LT_LEG_STATUS_INVALID_INPUT;
    };

    let obs = ContactObservationRef {
        q_rad: q_slice,
        dq_rps: dq_slice,
        omega_body_rps: obs_raw.omega_body_rps,
        contact: ContactState::from_u32(obs_raw.contact),
        timestamps_aligned: obs_raw.timestamps_aligned != 0,
        joint_stamp_s: obs_raw.joint_stamp_s,
        gyro_stamp_s: obs_raw.gyro_stamp_s,
    };

    let mut tip_tf = [0.0; 16];
    tip_tf.copy_from_slice(slice::from_raw_parts(last_link_from_tip, 16));
    let mut pt = [0.0; 3];
    pt.copy_from_slice(slice::from_raw_parts(point_tip, 3));
    let mut origin = [0.0; 3];
    origin.copy_from_slice(slice::from_raw_parts(velocity_origin_body, 3));
    let mut predicted = [0.0; 3];
    predicted.copy_from_slice(slice::from_raw_parts(predicted_velocity_body_mps, 3));

    let res = evaluate_contact_velocity(
        joints_slice,
        &tip_tf,
        &obs,
        win_raw,
        pt,
        origin,
        predicted,
    );

    if let Some(meas) = res.measurement {
        let required_jac_len = meas.kinematics.position_jacobian_col_major.len();
        if required_jac_len > 0
            && (out_jacobian_col_major.is_null() || out_jacobian_len < required_jac_len)
        {
            return LT_LEG_STATUS_INVALID_INPUT;
        }
        *out_measurement = LtLegContactVelocityOut {
            measurement_stamp_s: meas.measurement_stamp_s,
            point_position_body: meas.kinematics.point_position_body,
            velocity_at_origin_body_mps: meas.velocity_at_origin_body_mps,
            contact_velocity_residual_body_mps: meas.contact_velocity_residual_body_mps,
        };
        if required_jac_len > 0 {
            slice::from_raw_parts_mut(out_jacobian_col_major, required_jac_len)
                .copy_from_slice(&meas.kinematics.position_jacobian_col_major);
        }
    }

    res.status as u32
}

#[no_mangle]
pub extern "C" fn lt_leg_contact_velocity_status_name(status: u32) -> *const c_char {
    contact_velocity_status_name(status).as_ptr() as *const c_char
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::ffi::CStr;

    fn col_major_from_rot_trans(rot: [[f64; 3]; 3], trans: [f64; 3]) -> [f64; 16] {
        [
            rot[0][0], rot[1][0], rot[2][0], 0.0,
            rot[0][1], rot[1][1], rot[2][1], 0.0,
            rot[0][2], rot[1][2], rot[2][2], 0.0,
            trans[0],  trans[1],  trans[2],  1.0,
        ]
    }

    fn norm3(v: [f64; 3]) -> f64 {
        (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
    }

    fn assert_near3(actual: [f64; 3], expected: [f64; 3], tol: f64) {
        let diff = norm3(sub3(actual, expected));
        assert!(diff < tol, "actual={actual:?} expected={expected:?} diff={diff} tol={tol}");
    }

    fn example_chain() -> (Vec<LtLegRevoluteJoint>, [f64; 16]) {
        let mut joints = Vec::new();
        for i in 0..3 {
            let fi = i as f64;
            let rz = rodrigues(0.17 * (fi + 1.0), [0.0, 0.0, 1.0]);
            let rx = rodrigues(-0.11 * fi, [1.0, 0.0, 0.0]);
            let rot = mat3_mul(&rz, &rx);
            let trans = [0.13 * (fi + 1.0), -0.07 * fi, -0.18];
            let axis_joint = if i == 0 { [1.0, 0.0, 0.0] } else { [0.0, 2.0, 0.0] };
            joints.push(LtLegRevoluteJoint {
                parent_from_joint: col_major_from_rot_trans(rot, trans),
                axis_joint,
            });
        }
        let tip = col_major_from_rot_trans(
            rodrigues(0.31, [0.0, 1.0, 0.0]),
            [0.025, -0.012, -0.22],
        );
        (joints, tip)
    }

    #[test]
    fn known_transform_and_point() {
        let pi = std::f64::consts::PI;
        let joint = LtLegRevoluteJoint {
            parent_from_joint: col_major_from_rot_trans(
                rodrigues(pi / 2.0, [1.0, 0.0, 0.0]),
                [0.2, -0.1, 0.3],
            ),
            axis_joint: [0.0, 0.0, 1.0],
        };
        let tip = col_major_from_rot_trans(
            rodrigues(pi / 2.0, [0.0, 1.0, 0.0]),
            [1.0, 0.0, 0.0],
        );
        let kin = forward_kinematics(&[joint], &tip, &[pi / 2.0], [0.0, 0.0, 0.2]).unwrap();
        assert_near3(kin.point_position_body, [0.2, -0.1, 1.5], 1e-12);
        let j0 = [
            kin.position_jacobian_col_major[0],
            kin.position_jacobian_col_major[1],
            kin.position_jacobian_col_major[2],
        ];
        assert_near3(j0, [-1.2, 0.0, 0.0], 1e-12);
    }

    #[test]
    fn jacobian_matches_finite_difference() {
        let (joints, tip) = example_chain();
        let point = [0.014, -0.018, -0.021];
        for trial in 0..12 {
            let t = trial as f64;
            let q = [0.11 * t - 0.5, 0.7 - 0.09 * t, -0.8 + 0.03 * t];
            let actual = forward_kinematics(&joints, &tip, &q, point).unwrap();
            for i in 0..3 {
                let mut plus = q;
                let mut minus = q;
                plus[i] += 1e-6;
                minus[i] -= 1e-6;
                let p_plus = forward_kinematics(&joints, &tip, &plus, point)
                    .unwrap()
                    .point_position_body;
                let p_minus = forward_kinematics(&joints, &tip, &minus, point)
                    .unwrap()
                    .point_position_body;
                let deriv = [
                    (p_plus[0] - p_minus[0]) / 2e-6,
                    (p_plus[1] - p_minus[1]) / 2e-6,
                    (p_plus[2] - p_minus[2]) / 2e-6,
                ];
                let col = [
                    actual.position_jacobian_col_major[i * 3],
                    actual.position_jacobian_col_major[i * 3 + 1],
                    actual.position_jacobian_col_major[i * 3 + 2],
                ];
                assert_near3(col, deriv, 2e-9);
            }
        }
    }

    #[test]
    fn moving_body_and_lever_arm() {
        let (joints, tip) = example_chain();
        let q = [0.2, 0.7, -1.4];
        let dq = [0.3, -0.4, 0.1];
        let omega = [0.2, -0.1, 0.3];
        let point = [0.014, -0.018, -0.021];
        let origin = [0.09, -0.04, 0.07];
        let window = LtLegEvaluationWindow {
            query_stamp_s: 10.005,
            max_age_s: 0.02,
            max_skew_s: 0.005,
        };
        let obs = ContactObservationRef {
            q_rad: &q,
            dq_rps: &dq,
            omega_body_rps: omega,
            contact: ContactState::Stance,
            timestamps_aligned: true,
            joint_stamp_s: 10.0,
            gyro_stamp_s: 10.002,
        };

        let geom = forward_kinematics(&joints, &tip, &q, point).unwrap();
        let mut j_dq = [0.0; 3];
        for i in 0..3 {
            j_dq[0] += geom.position_jacobian_col_major[i * 3] * dq[i];
            j_dq[1] += geom.position_jacobian_col_major[i * 3 + 1] * dq[i];
            j_dq[2] += geom.position_jacobian_col_major[i * 3 + 2] * dq[i];
        }
        let cross = cross3(omega, sub3(geom.point_position_body, origin));
        let expected = [
            -cross[0] - j_dq[0],
            -cross[1] - j_dq[1],
            -cross[2] - j_dq[2],
        ];
        assert!(norm3(expected) > 0.05);

        let res = evaluate_contact_velocity(&joints, &tip, &obs, &window, point, origin, expected);
        assert_eq!(res.status, ContactVelocityStatus::Available);
        let meas = res.measurement.unwrap();
        assert_eq!(meas.measurement_stamp_s, 10.0);
        assert_near3(meas.velocity_at_origin_body_mps, expected, 1e-12);
        assert_near3(meas.contact_velocity_residual_body_mps, [0.0, 0.0, 0.0], 1e-12);

        let body_origin =
            evaluate_contact_velocity(&joints, &tip, &obs, &window, point, [0.0; 3], expected);
        let delta = sub3(
            meas.velocity_at_origin_body_mps,
            body_origin.measurement.unwrap().velocity_at_origin_body_mps,
        );
        assert_near3(delta, cross3(omega, origin), 1e-12);

        let perturb = [0.1, -0.02, 0.03];
        let mismatched = evaluate_contact_velocity(
            &joints,
            &tip,
            &obs,
            &window,
            point,
            origin,
            add3(expected, perturb),
        );
        assert_near3(
            mismatched.measurement.unwrap().contact_velocity_residual_body_mps,
            perturb,
            1e-12,
        );
    }

    #[test]
    fn quality_gates_and_ffi_roundtrip() {
        let (mut joints, tip) = example_chain();
        let q = [0.2, 0.7, -1.4];
        let dq = [0.3, -0.4, 0.1];
        let window = LtLegEvaluationWindow {
            query_stamp_s: 10.005,
            max_age_s: 0.02,
            max_skew_s: 0.005,
        };
        let base = ContactObservationRef {
            q_rad: &q,
            dq_rps: &dq,
            omega_body_rps: [0.2, -0.1, 0.3],
            contact: ContactState::Stance,
            timestamps_aligned: true,
            joint_stamp_s: 10.0,
            gyro_stamp_s: 10.002,
        };

        let check = |obs: ContactObservationRef<'_>, expected: ContactVelocityStatus| {
            let r = evaluate_contact_velocity(&joints, &tip, &obs, &window, [0.0; 3], [0.0; 3], [0.0; 3]);
            assert_eq!(r.status, expected);
            assert!(r.measurement.is_none());
        };

        check(ContactObservationRef { contact: ContactState::Unknown, ..base }, ContactVelocityStatus::UnknownContact);
        check(ContactObservationRef { contact: ContactState::Swing, ..base }, ContactVelocityStatus::Swing);
        check(ContactObservationRef { contact: ContactState::Slipping, ..base }, ContactVelocityStatus::Slipping);
        check(ContactObservationRef { timestamps_aligned: false, ..base }, ContactVelocityStatus::UnalignedTime);
        check(ContactObservationRef { gyro_stamp_s: f64::NAN, ..base }, ContactVelocityStatus::InvalidTime);
        check(ContactObservationRef { joint_stamp_s: 10.006, ..base }, ContactVelocityStatus::FutureSample);
        check(ContactObservationRef { gyro_stamp_s: 9.98, ..base }, ContactVelocityStatus::StaleSample);
        check(ContactObservationRef { gyro_stamp_s: 9.99, ..base }, ContactVelocityStatus::SampleSkew);
        check(ContactObservationRef { dq_rps: &[0.3, -0.4], ..base }, ContactVelocityStatus::InvalidInput);
        check(ContactObservationRef { q_rad: &[f64::INFINITY, 0.7, -1.4], ..base }, ContactVelocityStatus::InvalidInput);

        // Non-rigid transform and zero axis rejected.
        joints[0].parent_from_joint[0] = 2.0;
        assert_eq!(
            forward_kinematics(&joints, &tip, &q, [0.0; 3]).unwrap_err(),
            KinematicsError::InvalidJoint
        );
        let (mut joints2, tip2) = example_chain();
        joints2[1].axis_joint = [0.0, 0.0, 0.0];
        assert_eq!(
            forward_kinematics(&joints2, &tip2, &q, [0.0; 3]).unwrap_err(),
            KinematicsError::InvalidJoint
        );
        assert_eq!(
            forward_kinematics(&[], &tip2, &[], [0.0; 3]).unwrap_err(),
            KinematicsError::InvalidModel
        );

        // FFI check for status names and FK/contact velocity.
        let (joints_ok, tip_ok) = example_chain();
        let mut out_pos = [0.0; 3];
        let mut out_jac = [0.0; 9];
        let rc = unsafe {
            lt_leg_forward_kinematics(
                joints_ok.as_ptr(),
                joints_ok.len(),
                tip_ok.as_ptr(),
                q.as_ptr(),
                q.len(),
                [0.0; 3].as_ptr(),
                out_pos.as_mut_ptr(),
                out_jac.as_mut_ptr(),
                out_jac.len(),
            )
        };
        assert_eq!(rc, LT_LEG_OK);

        let raw_obs = LtLegContactObservation {
            q_rad: q.as_ptr(),
            q_len: q.len(),
            dq_rps: dq.as_ptr(),
            dq_len: dq.len(),
            omega_body_rps: [0.2, -0.1, 0.3],
            contact: LT_LEG_CONTACT_STANCE,
            timestamps_aligned: 1,
            joint_stamp_s: 10.0,
            gyro_stamp_s: 10.002,
        };
        let mut out_vel = LtLegContactVelocityOut::default();
        let status = unsafe {
            lt_leg_evaluate_contact_velocity(
                joints_ok.as_ptr(),
                joints_ok.len(),
                tip_ok.as_ptr(),
                &raw_obs,
                &window,
                [0.0; 3].as_ptr(),
                [0.0; 3].as_ptr(),
                [0.0; 3].as_ptr(),
                &mut out_vel,
                out_jac.as_mut_ptr(),
                out_jac.len(),
            )
        };
        assert_eq!(status, LT_LEG_STATUS_AVAILABLE);
        assert_near3(out_vel.point_position_body, out_pos, 1e-12);

        let name = unsafe { CStr::from_ptr(lt_leg_contact_velocity_status_name(LT_LEG_STATUS_SAMPLE_SKEW)) };
        assert_eq!(name.to_str().unwrap(), "sample_skew");
        let unknown = unsafe { CStr::from_ptr(lt_leg_contact_velocity_status_name(999)) };
        assert_eq!(unknown.to_str().unwrap(), "invalid_input");
    }
}
