//! Pure-Rust traversability geometry, observed-free ray cache, 2D safety/risk grids,
//! rolling exploration projection, and PointCloud2 packing for `lingtu_traversability_dds`.

use std::collections::{HashMap, VecDeque};

use lingtu_map_core_rs::common::{CloudSlice, LT_MAP_CLOUD_XYZ_F32_INTERLEAVED};
use lingtu_map_core_rs::exploration_projection::{
    project_exploration_grid_into, LtMapExplorationProjectionConfig, RollingSnapshotInput,
};
use lingtu_map_core_rs::rolling_occupancy::{
    LtMapRollingOccConfig, LtMapRollingOccFrameParams, RollingOccupancyGrid,
};
use lingtu_zenoh_bus::generated::messages as msg;

const POINT_FIELD_FLOAT32: u8 = 7;

// ============================================================================
// 6DOF Rigid Transform & Time-Indexed Transform Buffer
// ============================================================================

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

// ============================================================================
// 2D Safety & Risk Grids
// ============================================================================

#[derive(Clone, Debug)]
pub struct SafetyGrid2D {
    pub rows: usize,
    pub cols: usize,
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub data: Vec<f32>,
}

impl SafetyGrid2D {
    pub fn new(rows: usize, cols: usize, resolution: f64, origin_x: f64, origin_y: f64, fill: f32) -> Self {
        Self {
            rows,
            cols,
            resolution,
            origin_x,
            origin_y,
            data: vec![fill; rows * cols],
        }
    }

    pub fn snapped_origin(center: f64, radius: f64, resolution: f64) -> f64 {
        let raw = center - radius;
        if !raw.is_finite() || !resolution.is_finite() || resolution <= 0.0 {
            return raw;
        }
        ((raw / resolution) + 1e-9).floor() * resolution
    }

    #[inline]
    pub fn world_to_cell(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let col = ((x - self.origin_x) / self.resolution).floor() as isize;
        let row = ((y - self.origin_y) / self.resolution).floor() as isize;
        if row >= 0 && (row as usize) < self.rows && col >= 0 && (col as usize) < self.cols {
            Some((row as usize, col as usize))
        } else {
            None
        }
    }

    #[inline]
    pub fn index(&self, row: usize, col: usize) -> usize {
        row * self.cols + col
    }

    pub fn same_geometry(&self, other: &Self) -> bool {
        self.rows == other.rows
            && self.cols == other.cols
            && (self.resolution - other.resolution).abs() <= 1e-6
            && (self.origin_x - other.origin_x).abs() <= 1e-4
            && (self.origin_y - other.origin_y).abs() <= 1e-4
    }

    /// Merge `other` into `self` with element-wise max, projecting across shifted origins
    /// or differing resolutions. Fast integer-shift path when resolutions match.
    pub fn merge_max(&mut self, other: &Self) -> bool {
        self.merge_max_impl(other, None)
    }

    /// Same as `merge_max`, updating only cells where `mask[idx] != 0`.
    pub fn merge_max_masked(&mut self, other: &Self, mask: &[u8]) -> bool {
        if mask.len() != self.data.len() {
            return false;
        }
        self.merge_max_impl(other, Some(mask))
    }

    fn merge_max_impl(&mut self, other: &Self, mask: Option<&[u8]>) -> bool {
        if self.rows == 0 || self.cols == 0 || other.rows == 0 || other.cols == 0 {
            return false;
        }
        if self.same_geometry(other) {
            if let Some(m) = mask {
                for ((dst, &src), &obs) in self.data.iter_mut().zip(&other.data).zip(m) {
                    if obs != 0 && src.is_finite() {
                        *dst = dst.max(src);
                    }
                }
            } else {
                for (dst, &src) in self.data.iter_mut().zip(&other.data) {
                    if src.is_finite() {
                        *dst = dst.max(src);
                    }
                }
            }
            return true;
        }
        if (self.resolution - other.resolution).abs() <= 1e-6 && self.resolution > 0.0 {
            let fx = (self.origin_x - other.origin_x) / self.resolution;
            let fy = (self.origin_y - other.origin_y) / self.resolution;
            let dx = fx.round() as isize;
            let dy = fy.round() as isize;
            if (fx - dx as f64).abs() <= 1e-3 && (fy - dy as f64).abs() <= 1e-3 {
                let r_start = (-dy).max(0) as usize;
                let r_end = (other.rows as isize - dy).min(self.rows as isize).max(0) as usize;
                let c_start = (-dx).max(0) as usize;
                let c_end = (other.cols as isize - dx).min(self.cols as isize).max(0) as usize;
                if r_start >= r_end || c_start >= c_end {
                    return false;
                }
                for r in r_start..r_end {
                    let sr = (r as isize + dy) as usize;
                    let dst_row = r * self.cols;
                    let src_row = sr * other.cols;
                    for c in c_start..c_end {
                        let di = dst_row + c;
                        if mask.is_some_and(|m| m[di] == 0) {
                            continue;
                        }
                        let sc = (c as isize + dx) as usize;
                        let v = other.data[src_row + sc];
                        if v.is_finite() {
                            self.data[di] = self.data[di].max(v);
                        }
                    }
                }
                return true;
            }
        }
        let mut overlapped = false;
        for r in 0..self.rows {
            let wy = self.origin_y + (r as f64 + 0.5) * self.resolution;
            let row_off = r * self.cols;
            for c in 0..self.cols {
                let di = row_off + c;
                if mask.is_some_and(|m| m[di] == 0) {
                    continue;
                }
                let wx = self.origin_x + (c as f64 + 0.5) * self.resolution;
                if let Some((sr, sc)) = other.world_to_cell(wx, wy) {
                    overlapped = true;
                    let v = other.data[other.index(sr, sc)];
                    if v.is_finite() {
                        self.data[di] = self.data[di].max(v);
                    }
                }
            }
        }
        overlapped
    }

    /// Project this risk grid (`[0, 100]`) onto `target`'s geometry as `u8`,
    /// filling out-of-bounds cells with `default_cost`. Returns `(costs, any_overlap)`.
    pub fn project_u8(&self, target: &Self, default_cost: u8) -> (Vec<u8>, bool) {
        let n = target.rows * target.cols;
        if n == 0 || self.rows == 0 || self.cols == 0 {
            return (vec![default_cost; n], false);
        }
        if target.same_geometry(self) {
            let out = self
                .data
                .iter()
                .map(|&v| {
                    if v.is_finite() {
                        v.clamp(0.0, 100.0).round() as u8
                    } else {
                        default_cost
                    }
                })
                .collect();
            return (out, true);
        }
        let mut out = vec![default_cost; n];
        if (target.resolution - self.resolution).abs() <= 1e-6 && target.resolution > 0.0 {
            let fx = (target.origin_x - self.origin_x) / target.resolution;
            let fy = (target.origin_y - self.origin_y) / target.resolution;
            let dx = fx.round() as isize;
            let dy = fy.round() as isize;
            if (fx - dx as f64).abs() <= 1e-3 && (fy - dy as f64).abs() <= 1e-3 {
                let r_start = (-dy).max(0) as usize;
                let r_end = (self.rows as isize - dy).min(target.rows as isize).max(0) as usize;
                let c_start = (-dx).max(0) as usize;
                let c_end = (self.cols as isize - dx).min(target.cols as isize).max(0) as usize;
                if r_start >= r_end || c_start >= c_end {
                    return (out, false);
                }
                for r in r_start..r_end {
                    let sr = (r as isize + dy) as usize;
                    let dst_row = r * target.cols;
                    let src_row = sr * self.cols;
                    for c in c_start..c_end {
                        let sc = (c as isize + dx) as usize;
                        let v = self.data[src_row + sc];
                        if v.is_finite() {
                            out[dst_row + c] = v.clamp(0.0, 100.0).round() as u8;
                        }
                    }
                }
                return (out, true);
            }
        }
        let mut overlapped = false;
        for r in 0..target.rows {
            let wy = target.origin_y + (r as f64 + 0.5) * target.resolution;
            let row_off = r * target.cols;
            for c in 0..target.cols {
                let wx = target.origin_x + (c as f64 + 0.5) * target.resolution;
                if let Some((sr, sc)) = self.world_to_cell(wx, wy) {
                    overlapped = true;
                    let v = self.data[self.index(sr, sc)];
                    if v.is_finite() {
                        out[row_off + c] = v.clamp(0.0, 100.0).round() as u8;
                    }
                }
            }
        }
        (out, overlapped)
    }
}

/// Convert a terrain metric into the shared `[0, 100]` traversability contract:
/// `< soft` -> `0`, `[soft, hard)` -> `[40, 80)` slowdown, `>= hard` -> `100` hard obstacle.
pub fn graded_risk_cost(value: f64, soft_thre: f64, hard_thre: f64) -> f32 {
    if !value.is_finite() || !soft_thre.is_finite() || !hard_thre.is_finite() || soft_thre < 0.0 || hard_thre <= soft_thre {
        return 100.0;
    }
    if value < soft_thre {
        return 0.0;
    }
    if value >= hard_thre {
        return 100.0;
    }
    let ratio = ((value - soft_thre) / (hard_thre - soft_thre)).clamp(0.0, 1.0);
    (40.0 + 40.0 * ratio) as f32
}

pub fn build_height_risk_grid(
    terrain_xyzi: &[f32],
    pose: Pose6D,
    radius: f64,
    resolution: f64,
    soft_height_m: f64,
    hard_height_m: f64,
) -> SafetyGrid2D {
    let size = ((2.0 * radius) / resolution + 1e-9).floor().max(1.0) as usize;
    let ox = SafetyGrid2D::snapped_origin(pose.x, radius, resolution);
    let oy = SafetyGrid2D::snapped_origin(pose.y, radius, resolution);
    let mut grid = SafetyGrid2D::new(size, size, resolution, ox, oy, 0.0);
    for c in terrain_xyzi.chunks_exact(4) {
        let cost = graded_risk_cost(c[3] as f64, soft_height_m, hard_height_m);
        if cost <= 0.0 {
            continue;
        }
        if let Some((r, col)) = grid.world_to_cell(c[0] as f64, c[1] as f64) {
            let idx = grid.index(r, col);
            grid.data[idx] = grid.data[idx].max(cost);
        }
    }
    grid
}

/// Computes local surface slope/step/roughness risk from lowest support returns.
#[allow(clippy::too_many_arguments)]
pub fn build_surface_risk_grid(
    terrain_xyzi: &[f32],
    pose: Pose6D,
    radius: f64,
    resolution: f64,
    z_min: f64,
    z_max: f64,
    soft_height_m: f64,
    hard_height_m: f64,
    soft_slope_deg: f64,
    hard_slope_deg: f64,
) -> SafetyGrid2D {
    let size = ((2.0 * radius) / resolution + 1e-9).floor().max(1.0) as usize;
    let ox = SafetyGrid2D::snapped_origin(pose.x, radius, resolution);
    let oy = SafetyGrid2D::snapped_origin(pose.y, radius, resolution);
    let n = size * size;
    let mut min_z = vec![f32::INFINITY; n];
    let mut max_z = vec![f32::NEG_INFINITY; n];
    let mut max_h = vec![0.0_f32; n];
    let z_floor = pose.z + z_min;
    let z_ceil = pose.z + z_max;
    let mut grid = SafetyGrid2D::new(size, size, resolution, ox, oy, 0.0);

    for c in terrain_xyzi.chunks_exact(4) {
        let (x, y, z, h) = (c[0] as f64, c[1] as f64, c[2] as f64, c[3]);
        if !x.is_finite() || !y.is_finite() || !z.is_finite() || !h.is_finite() || z <= z_floor || z >= z_ceil {
            continue;
        }
        if let Some((r, col)) = grid.world_to_cell(x, y) {
            let idx = grid.index(r, col);
            min_z[idx] = min_z[idx].min(c[2]);
            max_z[idx] = max_z[idx].max(c[2]);
            max_h[idx] = max_h[idx].max(h);
        }
    }

    let mut support_z = vec![f32::NAN; n];
    for i in 0..n {
        if min_z[i].is_finite()
            && ((max_z[i] - min_z[i]) as f64) < hard_height_m
            && (max_h[i] as f64) < hard_height_m
        {
            support_z[i] = min_z[i];
        }
    }

    let rad2deg = 180.0 / std::f64::consts::PI;
    for r in 0..size {
        for c in 0..size {
            let idx = r * size + c;
            let z0 = support_z[idx];
            if !z0.is_finite() {
                continue;
            }
            let mut max_step = 0.0_f64;
            let mut max_slope_deg = 0.0_f64;
            for dr in -1isize..=1 {
                for dc in -1isize..=1 {
                    if dr == 0 && dc == 0 {
                        continue;
                    }
                    let (nr, nc) = (r as isize + dr, c as isize + dc);
                    if nr < 0 || nr >= size as isize || nc < 0 || nc >= size as isize {
                        continue;
                    }
                    let nz = support_z[(nr as usize) * size + (nc as usize)];
                    if !nz.is_finite() {
                        continue;
                    }
                    let dz = ((nz - z0).abs()) as f64;
                    let dist = ((dr * dr + dc * dc) as f64).sqrt() * resolution;
                    max_step = max_step.max(dz);
                    max_slope_deg = max_slope_deg.max((dz / dist).atan() * rad2deg);
                }
            }
            let slope_cost = graded_risk_cost(max_slope_deg, soft_slope_deg, hard_slope_deg);
            let step_cost = graded_risk_cost(max_step, soft_height_m, hard_height_m);
            grid.data[idx] = slope_cost.max(step_cost);
        }
    }
    grid
}

/// Projects a map-frame risk grid into odom frame centered around `odom_pos`.
pub fn project_risk_to_odom(
    map_grid: &SafetyGrid2D,
    map_odom: &RigidTransform,
    odom_pos: [f64; 3],
    unknown_cost: f32,
) -> SafetyGrid2D {
    let half = 0.5 * (map_grid.cols as f64) * map_grid.resolution;
    let ox = SafetyGrid2D::snapped_origin(odom_pos[0], half, map_grid.resolution);
    let oy = SafetyGrid2D::snapped_origin(odom_pos[1], half, map_grid.resolution);
    let mut out = SafetyGrid2D::new(map_grid.rows, map_grid.cols, map_grid.resolution, ox, oy, unknown_cost);
    for r in 0..out.rows {
        let wy = oy + (r as f64 + 0.5) * out.resolution;
        for c in 0..out.cols {
            let wx = ox + (c as f64 + 0.5) * out.resolution;
            let mp = map_odom.transform_point([wx, wy, odom_pos[2]]);
            if let Some((mr, mc)) = map_grid.world_to_cell(mp[0], mp[1]) {
                out.data[r * out.cols + c] = map_grid.data[mr * map_grid.cols + mc];
            }
        }
    }
    out
}

// ============================================================================
// Observed-Free Ray Cache
// ============================================================================

pub struct ObservedFreeCache {
    res: f64,
    cells: HashMap<(i64, i64), f64>,
}

impl ObservedFreeCache {
    pub fn new(resolution_m: f64) -> Self {
        Self {
            res: resolution_m.max(0.01),
            cells: HashMap::with_capacity(4096),
        }
    }

    pub fn clear(&mut self) {
        self.cells.clear();
    }

    pub fn len(&self) -> usize {
        self.cells.len()
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    pub fn observe_cloud(&mut self, ox: f64, oy: f64, xyz: &[f32], stamp_s: f64, max_range_m: f64) {
        if !ox.is_finite() || !oy.is_finite() || !stamp_s.is_finite() || stamp_s <= 0.0 {
            return;
        }
        let step = (self.res * 0.5).max(0.05);
        for c in xyz.chunks_exact(3) {
            let (hx, hy) = (c[0] as f64, c[1] as f64);
            if !hx.is_finite() || !hy.is_finite() {
                continue;
            }
            let (dx, dy) = (hx - ox, hy - oy);
            let dist = dx.hypot(dy);
            if !dist.is_finite() {
                continue;
            }
            let trav = if max_range_m > 0.0 { dist.min(max_range_m) } else { dist };
            let steps = ((trav / step).ceil() as usize).max(1);
            for s in 0..=steps {
                let frac = if dist > 1e-12 {
                    ((s as f64) * trav / (steps as f64)) / dist
                } else {
                    0.0
                };
                let cx = ((ox + dx * frac) / self.res).floor() as i64;
                let cy = ((oy + dy * frac) / self.res).floor() as i64;
                let entry = self.cells.entry((cx, cy)).or_insert(0.0);
                if stamp_s > *entry {
                    *entry = stamp_s;
                }
            }
        }
    }

    pub fn apply(&mut self, grid: &mut SafetyGrid2D, now_s: f64, ttl_s: f64, free_cost: f32) -> usize {
        let cutoff = now_s - ttl_s.max(0.0);
        self.cells.retain(|_, &mut ts| ts.is_finite() && ts >= cutoff);
        let mut applied = 0usize;
        for &(cx, cy) in self.cells.keys() {
            let wx = (cx as f64 + 0.5) * self.res;
            let wy = (cy as f64 + 0.5) * self.res;
            if let Some((r, c)) = grid.world_to_cell(wx, wy) {
                let idx = grid.index(r, c);
                grid.data[idx] = free_cost;
                applied += 1;
            }
        }
        applied
    }
}

pub fn build_fast_occupancy_grid(
    xyz: &[f32],
    pose: Pose6D,
    sensor_origin: [f64; 3],
    stamp_s: f64,
    observed_free: &mut ObservedFreeCache,
    radius: f64,
    resolution: f64,
    observed_free_ttl_s: f64,
    obstacle_min_z: f64,
    z_max: f64,
) -> (SafetyGrid2D, Vec<u8>) {
    let size = ((2.0 * radius) / resolution + 1e-9).floor().max(1.0) as usize;
    let ox = SafetyGrid2D::snapped_origin(pose.x, radius, resolution);
    let oy = SafetyGrid2D::snapped_origin(pose.y, radius, resolution);
    let mut grid = SafetyGrid2D::new(size, size, resolution, ox, oy, 100.0);
    observed_free.observe_cloud(sensor_origin[0], sensor_origin[1], xyz, stamp_s, radius * 2.0);
    observed_free.apply(&mut grid, stamp_s, observed_free_ttl_s, 0.0);
    let observed: Vec<u8> = grid.data.iter().map(|&v| u8::from(v < 100.0)).collect();
    for c in xyz.chunks_exact(3) {
        let rel_z = (c[2] as f64) - pose.z;
        if rel_z < obstacle_min_z || rel_z > z_max {
            continue;
        }
        if let Some((r, col)) = grid.world_to_cell(c[0] as f64, c[1] as f64) {
            let idx = grid.index(r, col);
            grid.data[idx] = 100.0;
        }
    }
    (grid, observed)
}

// ============================================================================
// Rolling Exploration Projection (wrapping lingtu_map_core_rs directly)
// ============================================================================

pub struct ExplorationSnapshotOut {
    pub grid: SafetyGrid2D,
    pub observed: Vec<u8>,
    pub generation: u64,
    pub stamp_ns: i64,
    pub free_cells: usize,
    pub occupied_cells: usize,
    pub unknown_cells: usize,
}

pub struct RollingExplorationMap {
    occ: RollingOccupancyGrid,
    initialized: bool,
    obstacle_min_z: f32,
    obstacle_max_z: f32,
    inflation_radius_m: f32,
}

impl RollingExplorationMap {
    pub fn new(
        size_xy: i32,
        size_z: i32,
        resolution_m: f64,
        max_ray_range_m: f64,
        obstacle_min_z: f32,
        obstacle_max_z: f32,
        inflation_radius_m: f32,
    ) -> Result<Self, String> {
        let log_odds = |p: f64| (p / (1.0 - p)).ln();
        let roll_margin = |s: i32| ((s / 4).max(1)).min((s - 1) / 2);
        let occ = RollingOccupancyGrid::new(LtMapRollingOccConfig {
            size_x: size_xy,
            size_y: size_xy,
            size_z,
            roll_margin_x: roll_margin(size_xy),
            roll_margin_y: roll_margin(size_xy),
            roll_margin_z: roll_margin(size_z),
            resolution_m,
            max_ray_range_m,
            hit_log_odds: log_odds(0.70),
            miss_log_odds: -log_odds(0.40),
            min_log_odds: log_odds(0.12),
            max_log_odds: log_odds(0.97),
            occupied_probability: 0.65,
            inflation_radius_m: 0.0,
            inflation_z_up_m: 0.0,
            inflation_z_down_m: 0.0,
            ground_height_m: 0.0,
            local_update_range_x_m: 0.5 * (size_xy as f64) * resolution_m,
            local_update_range_y_m: 0.5 * (size_xy as f64) * resolution_m,
            local_update_range_z_m: 0.5 * (size_z as f64) * resolution_m,
            decay_after_ns: 0,
            decay_factor: 1.0,
            auto_roll: 1,
            reject_out_of_order: 0,
            _pad: [0; 6],
        })
        .map_err(|e| e.message)?;
        Ok(Self {
            occ,
            initialized: false,
            obstacle_min_z,
            obstacle_max_z,
            inflation_radius_m,
        })
    }

    pub fn clear(&mut self) {
        self.initialized = false;
    }

    pub fn update(
        &mut self,
        xyz: &[f32],
        sensor_origin: [f64; 3],
        robot_z: f64,
        stamp_ns: i64,
    ) -> Result<ExplorationSnapshotOut, String> {
        if !self.initialized {
            self.occ
                .reset("map", sensor_origin[0], sensor_origin[1], sensor_origin[2], stamp_ns.max(0))
                .map_err(|e| e.message)?;
            self.initialized = true;
        }
        let n = xyz.len() / 3;
        let cloud = CloudSlice {
            layout: LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
            point_count: n,
            interleaved: xyz,
            x: &[],
            y: &[],
            z: &[],
            precise_xyz: None,
        };
        let params = LtMapRollingOccFrameParams {
            stamp_ns: stamp_ns.max(0),
            decay_stamp_ns: stamp_ns.max(0),
            sensor_origin_x_m: sensor_origin[0],
            sensor_origin_y_m: sensor_origin[1],
            sensor_origin_z_m: sensor_origin[2],
        };
        let _ = self.occ.update(&cloud, "map", &params).map_err(|e| e.message)?;
        let snap = self.occ.snapshot();
        let plane = (snap.size_x as usize) * (snap.size_y as usize);
        let mut grid_data = vec![0.0_f32; plane];
        let mut observed = vec![0u8; plane];
        let input = RollingSnapshotInput {
            resolution_m: snap.resolution_m,
            size_x: snap.size_x,
            size_y: snap.size_y,
            size_z: snap.size_z,
            origin_x_m: snap.origin_x_m,
            origin_y_m: snap.origin_y_m,
            origin_z_m: snap.origin_z_m,
            state: &snap.state,
        };
        let summary = project_exploration_grid_into(
            &input,
            &LtMapExplorationProjectionConfig {
                robot_z_m: robot_z as f32,
                obstacle_min_z_m: self.obstacle_min_z,
                obstacle_max_z_m: self.obstacle_max_z,
                inflation_radius_m: self.inflation_radius_m,
            },
            &mut grid_data,
            &mut observed,
        )
        .map_err(|e| e.message)?;
        Ok(ExplorationSnapshotOut {
            grid: SafetyGrid2D {
                rows: summary.meta.rows as usize,
                cols: summary.meta.cols as usize,
                resolution: summary.meta.resolution,
                origin_x: summary.meta.origin_x,
                origin_y: summary.meta.origin_y,
                data: grid_data,
            },
            observed,
            generation: snap.generation.max(1),
            stamp_ns: stamp_ns.max(1),
            free_cells: summary.free_cells,
            occupied_cells: summary.occupied_cells,
            unknown_cells: summary.unknown_cells,
        })
    }
}

// ============================================================================
// PointCloud2 Decode (with TF + Self-Filter) & Message Packing
// ============================================================================

pub fn cloud_to_map_xyz(
    msg: &msg::PointCloud2,
    map_body: Option<&RigidTransform>,
    map_odom: Option<&RigidTransform>,
    max_points: usize,
    self_len: f64,
    self_wid: f64,
    self_pad: f64,
) -> Result<(Vec<f32>, usize), &'static str> {
    if msg.is_bigendian || msg.data.is_empty() || msg.point_step < 12 {
        return Err("invalid_cloud_layout");
    }
    let (mut ox, mut oy, mut oz) = (None, None, None);
    for f in &msg.fields {
        if f.datatype != POINT_FIELD_FLOAT32 || f.count != 1 {
            continue;
        }
        match f.name.as_str() {
            "x" => ox = Some(f.offset as usize),
            "y" => oy = Some(f.offset as usize),
            "z" => oz = Some(f.offset as usize),
            _ => {}
        }
    }
    let (Some(ox), Some(oy), Some(oz)) = (ox, oy, oz) else {
        return Err("invalid_cloud_layout");
    };
    let step = msg.point_step as usize;
    if ox + 4 > step || oy + 4 > step || oz + 4 > step {
        return Err("invalid_cloud_layout");
    }
    let total = ((msg.width as usize) * (msg.height.max(1) as usize)).min(msg.data.len() / step);
    let tf: Option<&RigidTransform> = match msg.header.frame_id.as_str() {
        "map" => None,
        "odom" => Some(map_odom.ok_or("map_odom_tf_missing")?),
        "body" | "base_link" | "base" => Some(map_body.ok_or("map_body_pose_missing")?),
        "" => return Err("cloud_frame_empty"),
        _ => return Err("cloud_frame_unsupported"),
    };
    let body_from_map = if self_len > 0.0 && self_wid > 0.0 {
        map_body.map(RigidTransform::inverse)
    } else {
        None
    };
    let half_x = 0.5 * self_len + self_pad;
    let half_y = 0.5 * self_wid + self_pad;
    let stride = if max_points > 0 && total > max_points {
        ((total as f64) / (max_points as f64)).ceil() as usize
    } else {
        1
    };
    let mut xyz = Vec::with_capacity((total / stride + 1) * 3);
    let mut self_filtered = 0usize;
    for i in (0..total).step_by(stride.max(1)) {
        let base = i * step;
        let x = f32::from_le_bytes(msg.data[base + ox..base + ox + 4].try_into().unwrap());
        let y = f32::from_le_bytes(msg.data[base + oy..base + oy + 4].try_into().unwrap());
        let z = f32::from_le_bytes(msg.data[base + oz..base + oz + 4].try_into().unwrap());
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            continue;
        }
        let mp = if let Some(t) = tf {
            t.transform_point([x as f64, y as f64, z as f64])
        } else {
            [x as f64, y as f64, z as f64]
        };
        if let Some(ref bfm) = body_from_map {
            let bp = bfm.transform_point(mp);
            if bp[0].abs() <= half_x && bp[1].abs() <= half_y && bp[2] >= -0.6 && bp[2] <= 0.8 {
                self_filtered += 1;
                continue;
            }
        }
        xyz.push(mp[0] as f32);
        xyz.push(mp[1] as f32);
        xyz.push(mp[2] as f32);
    }
    Ok((xyz, self_filtered))
}

pub fn make_header(stamp_s: f64, frame_id: &str) -> msg::Header {
    let sec = stamp_s.max(0.0).floor() as i32;
    let nanosec = ((stamp_s.max(0.0) - sec as f64) * 1e9).clamp(0.0, 999_999_999.0) as u32;
    msg::Header {
        stamp: msg::Time { sec, nanosec },
        frame_id: frame_id.to_owned(),
    }
}

pub fn to_map_meta(grid: &SafetyGrid2D, stamp: msg::Time) -> msg::MapMetaData {
    msg::MapMetaData {
        map_load_time: stamp,
        resolution: grid.resolution as f32,
        width: grid.cols as u32,
        height: grid.rows as u32,
        origin: msg::Pose {
            position: msg::Point { x: grid.origin_x, y: grid.origin_y, z: 0.0 },
            orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
        },
    }
}

pub fn to_occupancy_msg(grid: &SafetyGrid2D, stamp_s: f64, frame_id: &str) -> msg::OccupancyGrid {
    let header = make_header(stamp_s, frame_id);
    let data: Vec<u8> = grid
        .data
        .iter()
        .map(|&v| {
            let c = if v.is_finite() { v.clamp(0.0, 100.0) } else { 100.0 };
            c.round() as u8
        })
        .collect();
    msg::OccupancyGrid {
        info: to_map_meta(grid, header.stamp.clone()),
        header,
        data,
    }
}

pub fn encode_trinary_exploration(grid: &SafetyGrid2D, observed: &[u8]) -> Vec<u8> {
    grid.data
        .iter()
        .zip(observed)
        .map(|(&v, &obs)| {
            if obs == 0 {
                255u8 // unknown
            } else if !v.is_finite() || v >= 50.0 {
                100u8 // occupied
            } else {
                0u8 // free
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    // Shifted-origin SafetyGrid2D merge and u8 projection must preserve world coordinates.
    #[test]
    fn shifted_grid_merge_and_project() {
        let mut dst = SafetyGrid2D::new(4, 4, 0.5, 0.0, 0.0, 0.0);
        let mut src = SafetyGrid2D::new(4, 4, 0.5, 0.5, 0.5, 0.0);
        // World point (1.25, 1.25) -> src cell (1, 1), dst cell (2, 2).
        let si = src.index(1, 1);
        src.data[si] = 75.0;
        assert!(dst.merge_max(&src));
        assert!((dst.data[dst.index(2, 2)] - 75.0).abs() < 1e-6);
        assert!((dst.data[dst.index(1, 1)] - 0.0).abs() < 1e-6);

        let (costs, overlap) = src.project_u8(&dst, 100);
        assert!(overlap);
        assert_eq!(costs[dst.index(2, 2)], 75);
        assert_eq!(costs[dst.index(0, 0)], 100);
    }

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
