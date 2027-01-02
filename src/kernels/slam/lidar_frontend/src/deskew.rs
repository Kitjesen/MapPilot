//! LiDAR scan intake filtering (range / finite / stride / Livox tag) and
//! single-pass piecewise IMU motion undistortion into the scan-end frame.

use crate::math::{
    add3, cross3, is_finite3, is_finite_mat3, mat3_mul, mat3_vec, norm3, quat_wxyz_to_rot,
    row_major_to_mat3, scale3, transpose3,
};

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamRawTimedPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
    pub offset_ns: u64,
    pub line: u8,
    pub tag: u8,
    pub _pad: [u8; 6],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtSlamPoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
    pub normal_x: f32,
    pub normal_y: f32,
    pub normal_z: f32,
    pub curvature: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamExtrinsic {
    /// Row-major 3x3 rotation `R_IL` (`imu_from_lidar_rotation`).
    pub r_il: [f64; 9],
    /// Translation `t_IL` (`imu_from_lidar_translation`).
    pub t_il: [f64; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamImuPose {
    /// Time offset (seconds) relative to `scan_start_s`.
    pub offset_time: f64,
    /// World-from-IMU unit quaternion `[w, x, y, z]`.
    pub q_wxyz: [f64; 4],
    /// World-frame IMU position `[x, y, z]`.
    pub p: [f64; 3],
    /// World-frame IMU linear velocity `[vx, vy, vz]`.
    pub v: [f64; 3],
    /// Bias-corrected body-frame angular velocity `[wx, wy, wz]` (rad/s).
    pub gyr: [f64; 3],
    /// World-frame bias/gravity-compensated linear acceleration `[ax, ay, az]` (m/s^2).
    pub acc: [f64; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamEndState {
    /// Scan-end world-from-IMU unit quaternion `[w, x, y, z]`.
    pub q_wxyz: [f64; 4],
    /// Scan-end world-frame IMU position `[x, y, z]`.
    pub p: [f64; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamDeskewConfig {
    pub blind_m: f64,
    pub max_range_m: f64,
    pub stride: i32,
    pub skip_first: u8,
    pub check_livox_tag: u8,
    pub _pad: [u8; 2],
}

impl Default for LtSlamDeskewConfig {
    fn default() -> Self {
        Self {
            blind_m: 0.5,
            max_range_m: 100.0,
            stride: 1,
            skip_first: 1,
            check_livox_tag: 1,
            _pad: [0; 2],
        }
    }
}

/// Livox timed-point intake: skips point 0 when `skip_first != 0`, validates `line < 6`
/// and Livox Mid-360 hardware tag confidence bits when `check_livox_tag != 0`, strides
/// valid returns, converts `offset_ns` to milliseconds in `curvature`, and enforces
/// `(blind^2, max_range^2]`.
///
/// Upstream comparison:
/// - Pinned upstream `hku-mars/FAST_LIO` (`src/preprocess.cpp::avia_handler`) and
///   `hku-mars/r3live` (`r3live/src/loam/LiDAR_front_end.cpp`) check only `line < N_SCANS`
///   and `(tag & 0x30) in {0x00, 0x10}`.
/// - Local difference (Livox Mid-360 Ethernet Protocol §1.2.1.3.4, Tag Information):
///   in addition to `bits [5:4]` (`0x30`, return/other confidence), also reject
///   low (`2`) and reserved (`3`) confidence on `bits [3:2]` (`0x0C`, spatial/rain/fog/dust)
///   and `bits [1:0]` (`0x03`, adjacent-object edge-dragging/multipath), while keeping
///   high (`0`) and medium (`1`) returns and leaving `bits [7:6]` unchecked.
/// - Reason: drops hardware-flagged atmospheric and edge-dragging noise at intake while
///   staying compatible with sim (`0x00`), FAST-LIO2 `0x00`/`0x10`, and normal Mid-360 returns.
// Livox Mid-360 encodes diffuse Lambertian targets in 0..=150 and specular/retroreflective
// returns in 151..=255. Thresholding strictly above 150 preserves normal-incidence Fresnel
// glass peaks while keeping diffuse white walls/ceilings under normal tag/stride filtering.
const SPECULAR_GLASS_INTENSITY: f32 = 155.0;
const NS_TO_MS_F32: f32 = 1.0e-6_f32;

const LIVOX_TAG_OK: [bool; 256] = {
    let mut lut = [false; 256];
    let mut t = 0usize;
    while t < 256 {
        lut[t] = (t & 0x30) < 0x20 && (t & 0x0C) < 0x08 && (t & 0x03) < 0x02;
        t += 1;
    }
    lut
};

#[inline(always)]
fn is_specular_glass_peak(pt: &LtSlamRawTimedPoint) -> bool {
    pt.line < 6
        && (pt.tag & 0xF0) < 0x20
        && pt.intensity.is_finite()
        && pt.intensity >= SPECULAR_GLASS_INTENSITY
}

pub fn select_timed_points(
    raw: &[LtSlamRawTimedPoint],
    cfg: &LtSlamDeskewConfig,
    out: &mut [LtSlamPoint],
) -> Result<usize, &'static str> {
    if !cfg.blind_m.is_finite()
        || cfg.blind_m < 0.0
        || cfg.max_range_m.is_nan()
        || cfg.max_range_m < cfg.blind_m
    {
        return Err("invalid blind/max_range bounds");
    }
    let stride = cfg.stride.max(1) as u32;
    let blind_sq = cfg.blind_m * cfg.blind_m;
    let max_sq = cfg.max_range_m * cfg.max_range_m;
    let start_idx = if cfg.skip_first != 0 { 1usize } else { 0usize };
    let check_tag = cfg.check_livox_tag != 0;

    let mut valid_num: u32 = 0;
    let mut written: usize = 0;

    if start_idx >= raw.len() {
        return Ok(0);
    }

    let slice = &raw[start_idx..];
    if stride == 1 && !check_tag {
        if out.len() >= slice.len() {
            let out_buf = &mut out[..slice.len()];
            for pt in slice {
                let range_sq = (pt.x * pt.x + pt.y * pt.y + pt.z * pt.z) as f64;
                if range_sq > blind_sq && range_sq <= max_sq {
                    out_buf[written] = LtSlamPoint {
                        x: pt.x,
                        y: pt.y,
                        z: pt.z,
                        intensity: pt.intensity,
                        normal_x: 0.0,
                        normal_y: 0.0,
                        normal_z: 0.0,
                        curvature: (pt.offset_ns as f32) * NS_TO_MS_F32,
                    };
                    written += 1;
                }
            }
            return Ok(written);
        }
        for pt in slice {
            let range_sq = (pt.x * pt.x + pt.y * pt.y + pt.z * pt.z) as f64;
            if range_sq > blind_sq && range_sq <= max_sq {
                if written >= out.len() {
                    return Err("output capacity too small for selected points");
                }
                out[written] = LtSlamPoint {
                    x: pt.x,
                    y: pt.y,
                    z: pt.z,
                    intensity: pt.intensity,
                    normal_x: 0.0,
                    normal_y: 0.0,
                    normal_z: 0.0,
                    curvature: (pt.offset_ns as f32) * NS_TO_MS_F32,
                };
                written += 1;
            }
        }
        return Ok(written);
    }
    if stride == 1 {
        if out.len() >= slice.len() {
            let out_buf = &mut out[..slice.len()];
            for pt in slice {
                // Single 256-byte LUT lookup for standard Mid-360 tags; only test specular
                // Fresnel glass exemption when the LUT rejects a low spatial/edge tag.
                if pt.line >= 6
                    || (!LIVOX_TAG_OK[pt.tag as usize]
                        && ((pt.tag & 0x30) >= 0x20 || !is_specular_glass_peak(pt)))
                {
                    continue;
                }
                let range_sq = (pt.x * pt.x + pt.y * pt.y + pt.z * pt.z) as f64;
                if range_sq > blind_sq && range_sq <= max_sq {
                    out_buf[written] = LtSlamPoint {
                        x: pt.x,
                        y: pt.y,
                        z: pt.z,
                        intensity: pt.intensity,
                        normal_x: 0.0,
                        normal_y: 0.0,
                        normal_z: 0.0,
                        curvature: (pt.offset_ns as f32) * NS_TO_MS_F32,
                    };
                    written += 1;
                }
            }
            return Ok(written);
        }
        for pt in slice {
            if pt.line >= 6
                || (!LIVOX_TAG_OK[pt.tag as usize]
                    && ((pt.tag & 0x30) >= 0x20 || !is_specular_glass_peak(pt)))
            {
                continue;
            }
            let range_sq = (pt.x * pt.x + pt.y * pt.y + pt.z * pt.z) as f64;
            if range_sq > blind_sq && range_sq <= max_sq {
                if written >= out.len() {
                    return Err("output capacity too small for selected points");
                }
                out[written] = LtSlamPoint {
                    x: pt.x,
                    y: pt.y,
                    z: pt.z,
                    intensity: pt.intensity,
                    normal_x: 0.0,
                    normal_y: 0.0,
                    normal_z: 0.0,
                    curvature: (pt.offset_ns as f32) * NS_TO_MS_F32,
                };
                written += 1;
            }
        }
        return Ok(written);
    }

    for pt in slice {
        let specular = is_specular_glass_peak(pt);
        if check_tag
            && (pt.line >= 6
                || (!LIVOX_TAG_OK[pt.tag as usize] && ((pt.tag & 0x30) >= 0x20 || !specular)))
        {
            continue;
        }
        valid_num = valid_num.wrapping_add(1);
        if !specular && valid_num % stride != 0 {
            continue;
        }
        // Match C++ `float range_sq = p.x * p.x + p.y * p.y + p.z * p.z;` promoted to double.
        // Non-finite xyz produces NaN/Inf `range_sq`, which fails `range_sq > blind_sq && <= max_sq`.
        let range_sq = (pt.x * pt.x + pt.y * pt.y + pt.z * pt.z) as f64;
        if range_sq > blind_sq && range_sq <= max_sq {
            if written >= out.len() {
                return Err("output capacity too small for selected points");
            }
            out[written] = LtSlamPoint {
                x: pt.x,
                y: pt.y,
                z: pt.z,
                intensity: pt.intensity,
                normal_x: 0.0,
                normal_y: 0.0,
                normal_z: 0.0,
                curvature: (pt.offset_ns as f32) * NS_TO_MS_F32,
            };
            written += 1;
        }
    }
    Ok(written)
}

#[derive(Clone, Copy)]
struct IntervalKinematics {
    head_offset: f64,
    tail_offset_limit: f64,
    r_le_imu: [[f64; 3]; 3],
    r_le_l: [[f64; 3]; 3],
    t_le_l: [f64; 3],
    axis_le: [f64; 3],
    fused_rot: bool,
    pos_le: [f64; 3],
    vel_le: [f64; 3],
    half_acc_le: [f64; 3],
    gyr_norm: f64,
    has_rot: bool,
    r_axis: [f64; 3],
}

#[inline]
fn is_proper_rotation(m: &[[f64; 3]; 3]) -> bool {
    for r in 0..3 {
        for c in r..3 {
            let dot = m[0][r] * m[0][c] + m[1][r] * m[1][c] + m[2][r] * m[2][c];
            let target = if r == c { 1.0 } else { 0.0 };
            if (dot - target).abs() > 1.0e-9 {
                return false;
            }
        }
    }
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    det > 0.999
}

impl IntervalKinematics {
    #[inline]
    fn from_pair(
        r_il: &[[f64; 3]; 3],
        t_il: [f64; 3],
        r_le_w: &[[f64; 3]; 3],
        t_le_w: [f64; 3],
        head: &LtSlamImuPose,
        tail: &LtSlamImuPose,
    ) -> Result<Self, &'static str> {
        if !head.offset_time.is_finite()
            || !tail.offset_time.is_finite()
            || !is_finite3(head.p)
            || !is_finite3(head.v)
            || !is_finite3(tail.gyr)
            || !is_finite3(tail.acc)
        {
            return Err("non-finite IMU pose interval");
        }
        let r_w_head = quat_wxyz_to_rot(head.q_wxyz).ok_or("invalid IMU head quaternion")?;
        let r_le_imu = mat3_mul(r_le_w, &r_w_head);
        let pos_le = add3(mat3_vec(r_le_w, head.p), t_le_w);
        let vel_le = mat3_vec(r_le_w, head.v);
        let half_acc_le = scale3(mat3_vec(r_le_w, tail.acc), 0.5);
        let gyr_norm = norm3(tail.gyr);
        let has_rot = gyr_norm >= 1.0e-7;
        let r_axis = if has_rot {
            let inv_g = 1.0 / gyr_norm;
            [tail.gyr[0] * inv_g, tail.gyr[1] * inv_g, tail.gyr[2] * inv_g]
        } else {
            [0.0, 0.0, 0.0]
        };
        let r_le_l = mat3_mul(&r_le_imu, r_il);
        let t_le_l = mat3_vec(&r_le_imu, t_il);
        let axis_le = mat3_vec(&r_le_imu, r_axis);
        let fused_rot = is_proper_rotation(&r_le_imu);
        Ok(Self {
            head_offset: head.offset_time,
            tail_offset_limit: tail.offset_time + 1.0e-6,
            r_le_imu,
            r_le_l,
            t_le_l,
            axis_le,
            fused_rot,
            pos_le,
            vel_le,
            half_acc_le,
            gyr_norm,
            has_rot,
            r_axis,
        })
    }

    #[inline(always)]
    fn deskew_point_fused(&self, px: f32, py: f32, pz: f32, point_time_s: f64) -> [f32; 3] {
        let dt = point_time_s - self.head_offset;
        let p_l = [px as f64, py as f64, pz as f64];
        let p_base = add3(mat3_vec(&self.r_le_l, p_l), self.t_le_l);
        let rot_imu = if self.has_rot {
            let r_ang = self.gyr_norm * dt;
            let (s_ang, omc) = if r_ang.abs() <= 0.15 {
                let x2 = r_ang * r_ang;
                let s = r_ang
                    * (1.0
                        + x2 * (-1.0 / 6.0
                            + x2 * (1.0 / 120.0
                                + x2 * (-1.0 / 5040.0 + x2 * (1.0 / 362_880.0)))));
                let omc = x2
                    * (0.5
                        + x2 * (-1.0 / 24.0
                            + x2 * (1.0 / 720.0
                                + x2 * (-1.0 / 40_320.0 + x2 * (1.0 / 3_628_800.0)))));
                (s, omc)
            } else {
                let (s, c) = r_ang.sin_cos();
                (s, 1.0 - c)
            };
            // Direct Rodrigues formula: `c*v + s*(k x v) + (1-c)*(k . v)*k` runs `dot` and
            // `cross` in parallel (shorter critical path than chained `k x (k x v)`).
            let c_ang = 1.0 - omc;
            let ax = self.axis_le;
            let kv = omc * (ax[0] * p_base[0] + ax[1] * p_base[1] + ax[2] * p_base[2]);
            let c1 = cross3(ax, p_base);
            [
                c_ang * p_base[0] + s_ang * c1[0] + kv * ax[0],
                c_ang * p_base[1] + s_ang * c1[1] + kv * ax[1],
                c_ang * p_base[2] + s_ang * c1[2] + kv * ax[2],
            ]
        } else {
            p_base
        };
        let p_le_x = rot_imu[0] + self.pos_le[0] + dt * (self.vel_le[0] + dt * self.half_acc_le[0]);
        let p_le_y = rot_imu[1] + self.pos_le[1] + dt * (self.vel_le[1] + dt * self.half_acc_le[1]);
        let p_le_z = rot_imu[2] + self.pos_le[2] + dt * (self.vel_le[2] + dt * self.half_acc_le[2]);
        [p_le_x as f32, p_le_y as f32, p_le_z as f32]
    }

    #[inline(always)]
    fn deskew_point(
        &self,
        r_il: &[[f64; 3]; 3],
        t_il: [f64; 3],
        px: f32,
        py: f32,
        pz: f32,
        point_time_s: f64,
    ) -> [f32; 3] {
        if self.fused_rot {
            return self.deskew_point_fused(px, py, pz, point_time_s);
        }
        let dt = point_time_s - self.head_offset;
        let p_l = [px as f64, py as f64, pz as f64];
        let p_i = add3(mat3_vec(r_il, p_l), t_il);
        let mut p_rot = p_i;
        if self.has_rot {
            let r_ang = self.gyr_norm * dt;
            let (s_ang, c_ang) = r_ang.sin_cos();
            let c1 = cross3(self.r_axis, p_i);
            let c2 = cross3(self.r_axis, c1);
            let omc = 1.0 - c_ang;
            p_rot[0] += s_ang * c1[0] + omc * c2[0];
            p_rot[1] += s_ang * c1[1] + omc * c2[1];
            p_rot[2] += s_ang * c1[2] + omc * c2[2];
        }
        let rot_imu = mat3_vec(&self.r_le_imu, p_rot);
        let p_le_x = rot_imu[0] + self.pos_le[0] + dt * (self.vel_le[0] + dt * self.half_acc_le[0]);
        let p_le_y = rot_imu[1] + self.pos_le[1] + dt * (self.vel_le[1] + dt * self.half_acc_le[1]);
        let p_le_z = rot_imu[2] + self.pos_le[2] + dt * (self.vel_le[2] + dt * self.half_acc_le[2]);
        [p_le_x as f32, p_le_y as f32, p_le_z as f32]
    }
}

fn prepare_end_frame(
    extrinsic: &LtSlamExtrinsic,
    end_state: &LtSlamEndState,
) -> Result<([[f64; 3]; 3], [f64; 3], [[f64; 3]; 3], [f64; 3]), &'static str> {
    let r_il = row_major_to_mat3(&extrinsic.r_il);
    if !is_finite_mat3(&r_il) || !is_finite3(extrinsic.t_il) || !is_finite3(end_state.p) {
        return Err("non-finite extrinsic or end state");
    }
    // `lidar_end_state.q.inverse().toRotationMatrix()` == transpose of `q.toRotationMatrix()`
    // for unit quaternions, or exact `[w, -x, -y, -z]` through `quat_wxyz_to_rot`.
    let q_inv = [
        end_state.q_wxyz[0],
        -end_state.q_wxyz[1],
        -end_state.q_wxyz[2],
        -end_state.q_wxyz[3],
    ];
    let r_end_inv = quat_wxyz_to_rot(q_inv).ok_or("invalid end-state quaternion")?;
    let r_li = transpose3(&r_il);
    let r_le_w = mat3_mul(&r_li, &r_end_inv);
    let r_le_p = mat3_vec(&r_le_w, end_state.p);
    let r_li_t = mat3_vec(&r_li, extrinsic.t_il);
    let t_le_w = [-r_le_p[0] - r_li_t[0], -r_le_p[1] - r_li_t[1], -r_le_p[2] - r_li_t[2]];
    Ok((r_il, extrinsic.t_il, r_le_w, t_le_w))
}

/// In-place motion undistortion over `LtSlamPoint` array (`curvature` in milliseconds),
/// matching `LidarPipeline::undistortFrame` verbatim.
pub fn undistort_scan_points(
    points: &mut [LtSlamPoint],
    extrinsic: &LtSlamExtrinsic,
    imu_poses: &[LtSlamImuPose],
    end_state: &LtSlamEndState,
) -> Result<(), &'static str> {
    if imu_poses.is_empty() {
        return Err("empty IMU pose table");
    }
    let (r_il, t_il, r_le_w, t_le_w) = prepare_end_frame(extrinsic, end_state)?;
    if points.is_empty() || imu_poses.len() < 2 {
        return Ok(());
    }

    let mut intervals = Vec::with_capacity(imu_poses.len() - 1);
    for pair in imu_poses.windows(2) {
        intervals.push(IntervalKinematics::from_pair(
            &r_il, t_il, &r_le_w, t_le_w, &pair[0], &pair[1],
        )?);
    }

    let n_pts = points.len();
    let last_idx = intervals.len() - 1;
    let all_fused = intervals.iter().all(|k| k.fused_rot);
    let process_chunk = |chunk: &mut [LtSlamPoint]| {
        if chunk.is_empty() {
            return;
        }
        let first_t = (chunk[0].curvature as f64) * 1.0e-3;
        let mut iv = intervals
            .partition_point(|k| k.tail_offset_limit < first_t)
            .min(last_idx);
        if all_fused {
            for pt in chunk.iter_mut() {
                let point_time = (pt.curvature as f64) * 1.0e-3;
                if iv > 0 && point_time < intervals[iv].head_offset {
                    iv = intervals
                        .partition_point(|k| point_time > k.tail_offset_limit)
                        .min(last_idx);
                } else {
                    while iv < last_idx && point_time > intervals[iv].tail_offset_limit {
                        iv += 1;
                    }
                }
                let p_le = intervals[iv].deskew_point_fused(pt.x, pt.y, pt.z, point_time);
                pt.x = p_le[0];
                pt.y = p_le[1];
                pt.z = p_le[2];
            }
        } else {
            for pt in chunk.iter_mut() {
                let point_time = (pt.curvature as f64) * 1.0e-3;
                if iv > 0 && point_time < intervals[iv].head_offset {
                    iv = intervals
                        .partition_point(|k| point_time > k.tail_offset_limit)
                        .min(last_idx);
                } else {
                    while iv < last_idx && point_time > intervals[iv].tail_offset_limit {
                        iv += 1;
                    }
                }
                let p_le = intervals[iv].deskew_point(&r_il, t_il, pt.x, pt.y, pt.z, point_time);
                pt.x = p_le[0];
                pt.y = p_le[1];
                pt.z = p_le[2];
            }
        }
    };

    if n_pts >= 2048 {
        crate::worker_pool::parallel_for_chunks(points, 1024, |_, chunk| {
            process_chunk(chunk);
        });
    } else {
        process_chunk(points);
    }
    Ok(())
}

/// Zero-copy in-place motion undistortion over a strided `f32` point buffer
/// (e.g. `pcl::PointXYZINormal` with `stride_floats = 12`, `xyz_offset = 0`, `curvature_offset = 9`).
pub fn undistort_scan_strided(
    buf: &mut [f32],
    point_count: usize,
    stride_floats: usize,
    xyz_offset: usize,
    curvature_offset: usize,
    extrinsic: &LtSlamExtrinsic,
    imu_poses: &[LtSlamImuPose],
    end_state: &LtSlamEndState,
) -> Result<(), &'static str> {
    if imu_poses.is_empty() {
        return Err("empty IMU pose table");
    }
    if stride_floats < 4 || xyz_offset + 3 > stride_floats || curvature_offset >= stride_floats {
        return Err("invalid strided point layout");
    }
    let required_floats = point_count
        .checked_mul(stride_floats)
        .ok_or("point buffer size overflow")?;
    if buf.len() < required_floats {
        return Err("strided point buffer shorter than point_count * stride");
    }
    let (r_il, t_il, r_le_w, t_le_w) = prepare_end_frame(extrinsic, end_state)?;
    if point_count == 0 || imu_poses.len() < 2 {
        return Ok(());
    }

    let mut intervals = Vec::with_capacity(imu_poses.len() - 1);
    for pair in imu_poses.windows(2) {
        intervals.push(IntervalKinematics::from_pair(
            &r_il, t_il, &r_le_w, t_le_w, &pair[0], &pair[1],
        )?);
    }

    let mut is_monotonic = true;
    for i in 1..point_count {
        let prev = buf[(i - 1) * stride_floats + curvature_offset];
        let cur = buf[i * stride_floats + curvature_offset];
        if !(prev <= cur) {
            is_monotonic = false;
            break;
        }
    }
    let last_idx = intervals.len() - 1;
    if is_monotonic && point_count >= 2048 {
        crate::worker_pool::parallel_for_chunks_aligned(
            &mut buf[..required_floats],
            stride_floats,
            1024,
            |_, chunk| {
                let n_local = chunk.len() / stride_floats;
                let first_t = (chunk[curvature_offset] as f64) * 1.0e-3;
                let mut iv = intervals
                    .partition_point(|k| k.tail_offset_limit < first_t)
                    .min(last_idx);
                for j in 0..n_local {
                    let base = j * stride_floats;
                    let point_time = (chunk[base + curvature_offset] as f64) * 1.0e-3;
                    while iv < last_idx && point_time > intervals[iv].tail_offset_limit {
                        iv += 1;
                    }
                    let p_le = intervals[iv].deskew_point(
                        &r_il,
                        t_il,
                        chunk[base + xyz_offset],
                        chunk[base + xyz_offset + 1],
                        chunk[base + xyz_offset + 2],
                        point_time,
                    );
                    chunk[base + xyz_offset] = p_le[0];
                    chunk[base + xyz_offset + 1] = p_le[1];
                    chunk[base + xyz_offset + 2] = p_le[2];
                }
            },
        );
        return Ok(());
    }

    let mut pt_idx = 0usize;
    for kin in &intervals {
        while pt_idx < point_count {
            let base = pt_idx * stride_floats;
            let point_time = (buf[base + curvature_offset] as f64) * 1.0e-3;
            if point_time > kin.tail_offset_limit {
                break;
            }
            let p_le = kin.deskew_point(
                &r_il,
                t_il,
                buf[base + xyz_offset],
                buf[base + xyz_offset + 1],
                buf[base + xyz_offset + 2],
                point_time,
            );
            buf[base + xyz_offset] = p_le[0];
            buf[base + xyz_offset + 1] = p_le[1];
            buf[base + xyz_offset + 2] = p_le[2];
            pt_idx += 1;
        }
        if pt_idx == point_count {
            break;
        }
    }
    Ok(())
}

/// Single-pass fused filter + deskew over raw `(x, y, z, intensity, rel_time_s)` 5-float tuples.
/// Applies finite/stride/blind/max-range filtering and piecewise IMU motion undistortion
/// into scan-end coordinates in one cache-friendly pass (`curvature` stored in ms).
pub fn undistort_scan_raw(
    raw_xyzit: &[f32],
    point_count: usize,
    cfg: &LtSlamDeskewConfig,
    extrinsic: &LtSlamExtrinsic,
    imu_poses: &[LtSlamImuPose],
    end_state: &LtSlamEndState,
    out: &mut [LtSlamPoint],
) -> Result<usize, &'static str> {
    if imu_poses.is_empty() {
        return Err("empty IMU pose table");
    }
    if !cfg.blind_m.is_finite()
        || cfg.blind_m < 0.0
        || cfg.max_range_m.is_nan()
        || cfg.max_range_m < cfg.blind_m
    {
        return Err("invalid blind/max_range bounds");
    }
    let needed = point_count.checked_mul(5).ok_or("raw_xyzit size overflow")?;
    if raw_xyzit.len() < needed {
        return Err("raw_xyzit buffer too small");
    }
    let (r_il, t_il, r_le_w, t_le_w) = prepare_end_frame(extrinsic, end_state)?;

    let stride = cfg.stride.max(1) as u32;
    let blind_sq = cfg.blind_m * cfg.blind_m;
    let max_sq = cfg.max_range_m * cfg.max_range_m;
    let start_idx = if cfg.skip_first != 0 { 1usize } else { 0usize };
    if start_idx >= point_count {
        return Ok(0);
    }

    // Precompute interval kinematics once across the ~20 IMU intervals in a 10 Hz scan.
    let mut intervals = Vec::with_capacity(imu_poses.len().saturating_sub(1));
    for pair in imu_poses.windows(2) {
        intervals.push(IntervalKinematics::from_pair(
            &r_il, t_il, &r_le_w, t_le_w, &pair[0], &pair[1],
        )?);
    }

    let mut valid_num: u32 = 0;
    let mut written: usize = 0;
    let mut iv_idx: usize = 0;

    for i in start_idx..point_count {
        valid_num = valid_num.wrapping_add(1);
        if valid_num % stride != 0 {
            continue;
        }
        let base = i * 5;
        let px = raw_xyzit[base];
        let py = raw_xyzit[base + 1];
        let pz = raw_xyzit[base + 2];
        let intensity = raw_xyzit[base + 3];
        let rel_time_s = raw_xyzit[base + 4];
        if !rel_time_s.is_finite() {
            continue;
        }
        let r2 = (px as f64) * (px as f64) + (py as f64) * (py as f64) + (pz as f64) * (pz as f64);
        if !(r2 > blind_sq && r2 <= max_sq) {
            continue;
        }
        if written >= out.len() {
            return Err("output capacity too small for undistorted scan");
        }

        let t_s = rel_time_s as f64;
        let mut xyz = [px, py, pz];
        if !intervals.is_empty() {
            // Advance monotonic cursor, or binary-search if points are out of time order.
            if t_s < intervals[iv_idx].head_offset {
                iv_idx = intervals.partition_point(|iv| iv.tail_offset_limit < t_s);
            } else {
                while iv_idx < intervals.len() && t_s > intervals[iv_idx].tail_offset_limit {
                    iv_idx += 1;
                }
            }
            if iv_idx < intervals.len() {
                xyz = intervals[iv_idx].deskew_point(&r_il, t_il, px, py, pz, t_s);
            } else {
                iv_idx = intervals.len() - 1;
            }
        }

        out[written] = LtSlamPoint {
            x: xyz[0],
            y: xyz[1],
            z: xyz[2],
            intensity,
            normal_x: 0.0,
            normal_y: 0.0,
            normal_z: 0.0,
            curvature: rel_time_s * 1000.0_f32,
        };
        written += 1;
    }

    Ok(written)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn raw_pt(x: f32, line: u8, tag: u8) -> LtSlamRawTimedPoint {
        LtSlamRawTimedPoint {
            x,
            y: 0.0,
            z: 0.0,
            intensity: tag as f32,
            offset_ns: 2_000_000,
            line,
            tag,
            _pad: [0; 6],
        }
    }

    // Mid-360 tag filter accepts both high (0x00) and medium (0x10) return confidence,
    // matching FAST-LIO2 preprocess.cpp:168, while rejecting low/reserved (>= 0x20, [3:2], [1:0]).
    #[test]
    fn fastlio_mid360_tag_filter() {
        let raw: Vec<LtSlamRawTimedPoint> = (0u8..=255).map(|tag| raw_pt(4.0, 0, tag)).collect();
        let expected: Vec<u8> = (0u8..=255)
            .filter(|&t| (t & 0x30) < 0x20 && (t & 0x0C) < 0x08 && (t & 0x03) < 0x02)
            .collect();

        // stride == 1 fast path
        let cfg1 = LtSlamDeskewConfig {
            stride: 1,
            skip_first: 0,
            check_livox_tag: 1,
            ..LtSlamDeskewConfig::default()
        };
        let mut out1 = vec![LtSlamPoint::default(); raw.len()];
        let n1 = select_timed_points(&raw, &cfg1, &mut out1).unwrap();
        let kept1: Vec<u8> = out1[..n1].iter().map(|p| p.intensity as u8).collect();
        assert_eq!(kept1, expected);
        assert!(kept1.contains(&0x00));
        assert!(kept1.contains(&0x10));
        assert!(kept1.contains(&0x15));
        for bad in [0x02_u8, 0x03, 0x08, 0x0C, 0x20, 0x30] {
            assert!(!kept1.contains(&bad), "tag 0x{bad:02X} must be rejected");
        }

        // stride > 1 general path must apply identical tag acceptance
        let strided = [
            raw_pt(3.0, 0, 0x20), // rejected low confidence
            raw_pt(3.0, 0, 0x00), // valid #1 (skipped by stride=2)
            raw_pt(5.0, 1, 0x10), // valid #2 medium confidence (kept by stride=2)
        ];
        let cfg2 = LtSlamDeskewConfig {
            stride: 2,
            skip_first: 0,
            check_livox_tag: 1,
            ..LtSlamDeskewConfig::default()
        };
        let mut out2 = vec![LtSlamPoint::default(); strided.len()];
        let n2 = select_timed_points(&strided, &cfg2, &mut out2).unwrap();
        assert_eq!(n2, 1);
        assert_eq!(out2[0].intensity as u8, 0x10);
    }

    // Specular Fresnel glass peaks (intensity >= 140, valid tag group) survive Mid-360
    // edge/spatial flags (tag=2/8) and stride thinning while low-intensity tag=8 noise drops.
    #[test]
    fn specular_glass_peak_survives_tag_and_stride() {
        let mut glass_peak = raw_pt(1.2, 0, 0x08);
        glass_peak.intensity = 255.0;
        let mut diffuse_noise = raw_pt(1.2, 0, 0x08);
        diffuse_noise.intensity = 15.0;
        let normal_pt = raw_pt(2.0, 0, 0x00);

        let raw = [glass_peak, diffuse_noise, normal_pt];
        let cfg = LtSlamDeskewConfig {
            stride: 3,
            skip_first: 0,
            check_livox_tag: 1,
            ..LtSlamDeskewConfig::default()
        };
        let mut out = vec![LtSlamPoint::default(); raw.len()];
        let n = select_timed_points(&raw, &cfg, &mut out).unwrap();
        assert_eq!(n, 1, "only specular glass peak should survive stride=3 & tag=0x08");
        assert_eq!(out[0].intensity, 255.0);
    }
}
