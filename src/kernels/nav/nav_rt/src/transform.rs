//! Shared 6DOF rigid transforms (`RigidTransform`, `Pose6D`) and bounded
//! time-indexed SLERP/LERP `TransformBuffer` for navigation, glass perception,
//! depth fusion, exploration, and traversability runtimes.

use std::collections::VecDeque;

use lingtu_zenoh_bus::generated::messages as msg;

#[derive(Clone, Copy, Debug)]
pub struct RigidTransform {
    pub tx: f64,
    pub ty: f64,
    pub tz: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
    pub qw: f64,
    pub stamp_s: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Pose6D {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

impl RigidTransform {
    pub fn from_pose_stamp(pos: &msg::Point, q: &msg::Quaternion, stamp_s: f64) -> Option<Self> {
        if !pos.x.is_finite()
            || !pos.y.is_finite()
            || !pos.z.is_finite()
            || !q.x.is_finite()
            || !q.y.is_finite()
            || !q.z.is_finite()
            || !q.w.is_finite()
        {
            return None;
        }
        let norm = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
        if !(norm > 1e-9) {
            return None;
        }
        Some(Self {
            tx: pos.x,
            ty: pos.y,
            tz: pos.z,
            qx: q.x / norm,
            qy: q.y / norm,
            qz: q.z / norm,
            qw: q.w / norm,
            stamp_s,
        })
    }

    pub fn from_odometry(odom: &msg::Odometry) -> Option<Self> {
        let s = (odom.header.stamp.sec as f64) + (odom.header.stamp.nanosec as f64) * 1e-9;
        Self::from_pose_stamp(&odom.pose.pose.position, &odom.pose.pose.orientation, s)
    }

    pub fn from_tf_frames(tf: &msg::TFMessage, parent: &str, child: &str) -> Option<Self> {
        for t in &tf.transforms {
            if t.header.frame_id == parent && t.child_frame_id == child {
                let s = (t.header.stamp.sec as f64) + (t.header.stamp.nanosec as f64) * 1e-9;
                let pos = msg::Point {
                    x: t.transform.translation.x,
                    y: t.transform.translation.y,
                    z: t.transform.translation.z,
                };
                return Self::from_pose_stamp(&pos, &t.transform.rotation, s);
            }
        }
        None
    }

    pub fn from_tf_map_odom(tf: &msg::TFMessage) -> Option<Self> {
        Self::from_tf_frames(tf, "map", "odom")
    }

    /// Interpolate translation (LERP) and orientation (shortest-arc SLERP).
    pub fn interpolate(&self, other: &Self, alpha: f64, stamp_s: f64) -> Self {
        let t = alpha.clamp(0.0, 1.0);
        let (mut bx, mut by, mut bz, mut bw) = (other.qx, other.qy, other.qz, other.qw);
        let mut dot = self.qx * bx + self.qy * by + self.qz * bz + self.qw * bw;
        if dot < 0.0 {
            dot = -dot;
            bx = -bx;
            by = -by;
            bz = -bz;
            bw = -bw;
        }
        let (qx, qy, qz, qw) = if dot > 0.9995 {
            (
                self.qx + t * (bx - self.qx),
                self.qy + t * (by - self.qy),
                self.qz + t * (bz - self.qz),
                self.qw + t * (bw - self.qw),
            )
        } else {
            let theta = dot.clamp(-1.0, 1.0).acos();
            let sin_t = theta.sin().max(1e-12);
            let w0 = ((1.0 - t) * theta).sin() / sin_t;
            let w1 = (t * theta).sin() / sin_t;
            (
                w0 * self.qx + w1 * bx,
                w0 * self.qy + w1 * by,
                w0 * self.qz + w1 * bz,
                w0 * self.qw + w1 * bw,
            )
        };
        let norm = (qx * qx + qy * qy + qz * qz + qw * qw).sqrt().max(1e-12);
        Self {
            tx: self.tx + t * (other.tx - self.tx),
            ty: self.ty + t * (other.ty - self.ty),
            tz: self.tz + t * (other.tz - self.tz),
            qx: qx / norm,
            qy: qy / norm,
            qz: qz / norm,
            qw: qw / norm,
            stamp_s,
        }
    }

    /// Short-horizon constant-velocity LERP + SLERP extrapolation ahead of `other`.
    /// Returns `None` if implied linear (>5 m/s) or angular (>4 rad/s) speed is implausible.
    pub fn extrapolate_from(&self, other: &Self, span_s: f64, ahead_s: f64, stamp_s: f64) -> Option<Self> {
        if !(span_s >= 2e-3 && span_s <= 0.15 && ahead_s > 0.0 && ahead_s <= 0.15) {
            return None;
        }
        let dx = other.tx - self.tx;
        let dy = other.ty - self.ty;
        let dz = other.tz - self.tz;
        let lin_speed = (dx * dx + dy * dy + dz * dz).sqrt() / span_s;
        if !lin_speed.is_finite() || lin_speed > 5.0 {
            return None;
        }
        let (mut bx, mut by, mut bz, mut bw) = (other.qx, other.qy, other.qz, other.qw);
        let mut dot = self.qx * bx + self.qy * by + self.qz * bz + self.qw * bw;
        if dot < 0.0 {
            dot = -dot;
            bx = -bx;
            by = -by;
            bz = -bz;
            bw = -bw;
        }
        let half_theta = dot.clamp(-1.0, 1.0).acos();
        let omega = (2.0 * half_theta) / span_s;
        if !omega.is_finite() || omega > 4.0 {
            return None;
        }
        let t = 1.0 + ahead_s / span_s;
        let (qx, qy, qz, qw) = if dot > 0.999_999 {
            (
                self.qx + t * (bx - self.qx),
                self.qy + t * (by - self.qy),
                self.qz + t * (bz - self.qz),
                self.qw + t * (bw - self.qw),
            )
        } else {
            let sin_t = half_theta.sin().max(1e-12);
            let w0 = ((1.0 - t) * half_theta).sin() / sin_t;
            let w1 = (t * half_theta).sin() / sin_t;
            (
                w0 * self.qx + w1 * bx,
                w0 * self.qy + w1 * by,
                w0 * self.qz + w1 * bz,
                w0 * self.qw + w1 * bw,
            )
        };
        let norm = (qx * qx + qy * qy + qz * qz + qw * qw).sqrt();
        if !norm.is_finite() || norm <= 1e-12 {
            return None;
        }
        Some(Self {
            tx: self.tx + t * dx,
            ty: self.ty + t * dy,
            tz: self.tz + t * dz,
            qx: qx / norm,
            qy: qy / norm,
            qz: qz / norm,
            qw: qw / norm,
            stamp_s,
        })
    }

    pub fn rot_matrix(&self) -> [[f64; 3]; 3] {
        let (x, y, z, w) = (self.qx, self.qy, self.qz, self.qw);
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ]
    }

    pub fn rotate(&self, p: [f64; 3]) -> [f64; 3] {
        let r = self.rot_matrix();
        [
            r[0][0] * p[0] + r[0][1] * p[1] + r[0][2] * p[2],
            r[1][0] * p[0] + r[1][1] * p[1] + r[1][2] * p[2],
            r[2][0] * p[0] + r[2][1] * p[1] + r[2][2] * p[2],
        ]
    }

    pub fn transform_point(&self, p: [f64; 3]) -> [f64; 3] {
        let rp = self.rotate(p);
        [self.tx + rp[0], self.ty + rp[1], self.tz + rp[2]]
    }

    pub fn compose(&self, rhs: &Self) -> Self {
        let t = self.transform_point([rhs.tx, rhs.ty, rhs.tz]);
        let (ax, ay, az, aw) = (self.qx, self.qy, self.qz, self.qw);
        let (bx, by, bz, bw) = (rhs.qx, rhs.qy, rhs.qz, rhs.qw);
        let qx = aw * bx + ax * bw + ay * bz - az * by;
        let qy = aw * by - ax * bz + ay * bw + az * bx;
        let qz = aw * bz + ax * by - ay * bx + az * bw;
        let qw = aw * bw - ax * bx - ay * by - az * bz;
        let norm = (qx * qx + qy * qy + qz * qz + qw * qw).sqrt().max(1e-12);
        Self {
            tx: t[0],
            ty: t[1],
            tz: t[2],
            qx: qx / norm,
            qy: qy / norm,
            qz: qz / norm,
            qw: qw / norm,
            stamp_s: rhs.stamp_s,
        }
    }

    pub fn inverse(&self) -> Self {
        let inv_q = (-self.qx, -self.qy, -self.qz, self.qw);
        let q_only = Self {
            tx: 0.0,
            ty: 0.0,
            tz: 0.0,
            qx: inv_q.0,
            qy: inv_q.1,
            qz: inv_q.2,
            qw: inv_q.3,
            stamp_s: self.stamp_s,
        };
        let t = q_only.rotate([-self.tx, -self.ty, -self.tz]);
        Self {
            tx: t[0],
            ty: t[1],
            tz: t[2],
            ..q_only
        }
    }

    pub fn to_pose6d(&self) -> Pose6D {
        let (x, y, z, w) = (self.qx, self.qy, self.qz, self.qw);
        let sinr_cosp = 2.0 * (w * x + y * z);
        let cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
        let roll = sinr_cosp.atan2(cosr_cosp);
        let sinp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
        let pitch = sinp.asin();
        let siny_cosp = 2.0 * (w * z + x * y);
        let cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
        let yaw = siny_cosp.atan2(cosy_cosp);
        Pose6D {
            x: self.tx,
            y: self.ty,
            z: self.tz,
            roll,
            pitch,
            yaw,
        }
    }

    /// Forward-nose elevation angle (`> 0` when body `+X` tilts upward in world `+Z`).
    /// Standard REP-103 `to_pose6d().pitch` is a right-handed `+Y` rotation (`< 0` nose-up).
    pub fn nose_up_pitch(&self) -> f64 {
        self.rot_matrix()[2][0].clamp(-1.0, 1.0).asin()
    }
}

pub struct TransformBuffer {
    window_s: f64,
    entries: VecDeque<(f64, RigidTransform)>,
}

impl TransformBuffer {
    pub fn new(window_s: f64) -> Self {
        Self {
            window_s: window_s.max(0.1),
            entries: VecDeque::with_capacity(64),
        }
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }

    pub fn push(&mut self, stamp_s: f64, tf: RigidTransform) {
        const MAX_ENTRIES: usize = 512;
        if !stamp_s.is_finite() || stamp_s <= 0.0 {
            return;
        }
        if let Some(last) = self.entries.back_mut() {
            if (stamp_s - last.0).abs() <= 1e-9 {
                *last = (stamp_s, tf);
                return;
            }
        }
        self.entries.push_back((stamp_s, tf));
        while let Some(&(front_s, _)) = self.entries.front() {
            if (stamp_s - front_s > self.window_s && self.entries.len() > 2)
                || self.entries.len() > MAX_ENTRIES
            {
                self.entries.pop_front();
            } else {
                break;
            }
        }
    }

    pub fn latest_stamp(&self) -> Option<f64> {
        self.entries
            .iter()
            .map(|&(ts, _)| ts)
            .reduce(f64::max)
    }

    pub fn sample(&self, stamp_s: f64, max_gap_s: f64) -> Option<(RigidTransform, f64)> {
        if self.entries.is_empty() {
            return None;
        }
        // Bracketed LERP + SLERP when two samples surround `stamp_s`.
        let mut before: Option<(f64, RigidTransform)> = None;
        let mut after: Option<(f64, RigidTransform)> = None;
        for &(ts, tf) in &self.entries {
            if ts <= stamp_s {
                if before.is_none_or(|(b_ts, _)| ts >= b_ts) {
                    before = Some((ts, tf));
                }
            }
            if ts >= stamp_s {
                if after.is_none_or(|(a_ts, _)| ts <= a_ts) {
                    after = Some((ts, tf));
                }
            }
        }
        if let (Some((t0, tf0)), Some((t1, tf1))) = (before, after) {
            let span = t1 - t0;
            if span <= 1e-9 {
                return Some((tf0, (stamp_s - t0).abs()));
            }
            let max_span = if max_gap_s > 0.0 {
                (max_gap_s * 2.0).max(0.5)
            } else {
                f64::INFINITY
            };
            if span <= max_span {
                let alpha = (stamp_s - t0) / span;
                let gap = (stamp_s - t0).min(t1 - stamp_s);
                if max_gap_s <= 0.0 || gap <= max_gap_s {
                    return Some((tf0.interpolate(&tf1, alpha, stamp_s), gap));
                }
            }
        }
        // When a body-frame cloud slightly leads the latest pose (e.g. during brisk turns),
        // extrapolate over a bounded short window instead of clamping to stale yaw.
        if let (Some((t1, tf1)), None) = (before, after) {
            let ahead = stamp_s - t1;
            if ahead > 1e-6 && ahead <= 0.15 && (max_gap_s <= 0.0 || ahead <= max_gap_s) {
                let mut prev: Option<(f64, RigidTransform)> = None;
                for &(ts, tf) in &self.entries {
                    if ts < t1 - 1e-6 && prev.is_none_or(|(p_ts, _)| ts > p_ts) {
                        prev = Some((ts, tf));
                    }
                }
                if let Some((t0, tf0)) = prev {
                    if let Some(ext) = tf0.extrapolate_from(&tf1, t1 - t0, ahead, stamp_s) {
                        return Some((ext, ahead));
                    }
                }
            }
        }
        let mut best: Option<(RigidTransform, f64)> = None;
        for &(ts, tf) in &self.entries {
            let gap = (ts - stamp_s).abs();
            if best.is_none_or(|(_, g)| gap < g) {
                best = Some((tf, gap));
            }
        }
        best.filter(|(_, gap)| max_gap_s <= 0.0 || *gap <= max_gap_s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // TransformBuffer must LERP translation and shortest-arc SLERP rotation across antipodal quats.
    #[test]
    fn transform_buffer_slerp_interpolates_midpoint() {
        let mut buf = TransformBuffer::new(2.0);
        let tf0 = RigidTransform {
            tx: 0.0,
            ty: 0.0,
            tz: 0.4,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 1.0,
        };
        // Yaw = pi/2 with negated (antipodal) quaternion sign.
        let half = std::f64::consts::FRAC_PI_4;
        let tf1 = RigidTransform {
            tx: 2.0,
            ty: 0.0,
            tz: 0.6,
            qx: 0.0,
            qy: 0.0,
            qz: -half.sin(),
            qw: -half.cos(),
            stamp_s: 1.1,
        };
        buf.push(1.0, tf0);
        buf.push(1.1, tf1);
        let (mid, gap) = buf.sample(1.05, 0.35).expect("midpoint sample");
        assert!(gap <= 0.051);
        assert!((mid.tx - 1.0).abs() < 1e-6);
        assert!((mid.tz - 0.5).abs() < 1e-6);
        assert!((mid.to_pose6d().yaw - std::f64::consts::FRAC_PI_4).abs() < 1e-5);
    }

    // REP-103 uphill nose-up tilt yields negative Euler pitch but positive nose_up_pitch.
    #[test]
    fn nose_up_pitch_sign_matches_body_forward_z() {
        let slope_rad = 0.5_f64.atan();
        // Right-handed rotation about +Y by -slope_rad tilts body +X upward (+Z).
        let half = -0.5 * slope_rad;
        let tf = RigidTransform {
            tx: 0.0,
            ty: 0.0,
            tz: 0.5,
            qx: 0.0,
            qy: half.sin(),
            qz: 0.0,
            qw: half.cos(),
            stamp_s: 1.0,
        };
        assert!(tf.rotate([1.0, 0.0, 0.0])[2] > 0.44);
        assert!((tf.to_pose6d().pitch + slope_rad).abs() < 1e-9);
        assert!((tf.nose_up_pitch() - slope_rad).abs() < 1e-9);
    }

    // Short-horizon extrapolation predicts turn yaw lead and caps duplicate pushes.
    #[test]
    fn transform_buffer_extrapolates_turn_and_caps() {
        let mut buf = TransformBuffer::new(2.0);
        let mk = |t: f64, yaw: f64| RigidTransform {
            tx: t,
            ty: 0.0,
            tz: 0.4,
            qx: 0.0,
            qy: 0.0,
            qz: (0.5 * yaw).sin(),
            qw: (0.5 * yaw).cos(),
            stamp_s: t,
        };
        buf.push(1.00, mk(1.00, 0.0));
        buf.push(1.05, mk(1.05, 0.06)); // 1.2 rad/s yaw rate
        let (ext, gap) = buf.sample(1.15, 0.35).expect("extrapolated");
        assert!((gap - 0.10).abs() < 1e-9);
        assert!((ext.tx - 1.15).abs() < 1e-6);
        assert!((ext.to_pose6d().yaw - 0.18).abs() < 1e-4);

        // Frozen duplicate timestamps must not grow the buffer unboundedly.
        for _ in 0..600 {
            buf.push(1.05, mk(1.05, 0.06));
        }
        assert!(buf.entries.len() <= 512);
    }
}
