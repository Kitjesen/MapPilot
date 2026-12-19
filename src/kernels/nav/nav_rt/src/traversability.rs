//! Pure-Rust traversability geometry, observed-free ray cache, 2D safety/risk grids,
//! rolling exploration projection, and PointCloud2 packing for `lingtu_traversability_dds`.

use std::collections::{HashMap, VecDeque};

use lingtu_map_core_rs::common::{CloudSlice, LT_MAP_CLOUD_XYZ_F32_INTERLEAVED};
use lingtu_map_core_rs::exploration_projection::LtMapExplorationProjectionConfig;
use lingtu_map_core_rs::rolling_occupancy::{
    LtMapRollingOccConfig, LtMapRollingOccFrameParams, RollingOccupancyGrid,
};
use lingtu_mls_core::{extract_surfaces_with_free, SurfaceCell, SurfaceConfig};
use lingtu_zenoh_bus::generated::messages as msg;

pub const SURFACE_FLAG_FRONTIER: u8 = 1;
pub const SURFACE_FLAG_STAIR: u8 = 2;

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
    /// Circularly inflates cells with cost >= `hard_threshold` to 100.0 and marks them observed.
    pub fn inflate_hard_obstacles(
        &mut self,
        observed: &mut [u8],
        hard_threshold: f32,
        radius_m: f64,
    ) {
        if !(radius_m > 0.0) || !radius_m.is_finite() || self.resolution <= 0.0 {
            return;
        }
        let n = self.rows * self.cols;
        if n == 0 || observed.len() != n {
            return;
        }
        let mut hard_cells: Vec<(usize, usize)> = Vec::new();
        for r in 0..self.rows {
            let off = r * self.cols;
            for c in 0..self.cols {
                let i = off + c;
                if observed[i] != 0 && (!self.data[i].is_finite() || self.data[i] >= hard_threshold) {
                    hard_cells.push((r, c));
                }
            }
        }
        if hard_cells.is_empty() {
            return;
        }
        let max_dim = self.rows.max(self.cols) as isize;
        let r_cells = ((radius_m / self.resolution).ceil() as isize).min(max_dim);
        let r_sq = radius_m * radius_m + 1e-12;
        let mut spans: Vec<(isize, isize, isize)> = Vec::new();
        for dr in -r_cells..=r_cells {
            let dy = (dr as f64) * self.resolution;
            let dy2 = dy * dy;
            if dy2 > r_sq {
                continue;
            }
            let mut dc_min = isize::MAX;
            let mut dc_max = isize::MIN;
            for dc in -r_cells..=r_cells {
                let dx = (dc as f64) * self.resolution;
                if dx * dx + dy2 <= r_sq {
                    dc_min = dc_min.min(dc);
                    dc_max = dc_max.max(dc);
                }
            }
            if dc_min <= dc_max {
                spans.push((dr, dc_min, dc_max));
            }
        }
        let rows_i = self.rows as isize;
        let cols_i = self.cols as isize;
        for (r, c) in hard_cells {
            let ri = r as isize;
            let ci = c as isize;
            for &(dr, dc_min, dc_max) in &spans {
                let nr = ri + dr;
                if nr < 0 || nr >= rows_i {
                    continue;
                }
                let c0 = (ci + dc_min).max(0) as usize;
                let c1 = (ci + dc_max).min(cols_i - 1) as usize;
                if c0 <= c1 {
                    let off = (nr as usize) * self.cols;
                    self.data[off + c0..=off + c1].fill(100.0);
                    observed[off + c0..=off + c1].fill(1);
                }
            }
        }
    }

    /// Fuses slope/step terrain analysis into a flat-slice grid: clears false flat-slice
    /// obstacle hits on proven walkable ground surfaces (`support == 1 && risk < 80`) while
    /// preserving or raising all hard obstacles, walls, steep slopes, steps, and overhangs.
    pub fn apply_terrain_surface(
        &mut self,
        observed: Option<&mut [u8]>,
        terrain_risk: &Self,
        terrain_support: &[u8],
    ) {
        if self.rows == 0
            || self.cols == 0
            || terrain_risk.rows == 0
            || terrain_risk.cols == 0
            || terrain_support.len() != terrain_risk.rows * terrain_risk.cols
        {
            return;
        }
        let mut obs = observed;
        for r in 0..self.rows {
            let wy = self.origin_y + (r as f64 + 0.5) * self.resolution;
            let row_off = r * self.cols;
            for c in 0..self.cols {
                let wx = self.origin_x + (c as f64 + 0.5) * self.resolution;
                let Some((tr, tc)) = terrain_risk.world_to_cell(wx, wy) else {
                    continue;
                };
                let di = row_off + c;
                let ti = terrain_risk.index(tr, tc);
                let tv = terrain_risk.data[ti];
                if !tv.is_finite() {
                    continue;
                }
                let has_support = terrain_support[ti] != 0;
                if tv >= 80.0 {
                    // Hard risk (>= 80) is only emitted where LiDAR returns proved a wall,
                    // steep slope, step, or negative drop — always mark observed & occupied.
                    self.data[di] = 100.0;
                    if let Some(ref mut mask) = obs {
                        mask[di] = 1;
                    }
                } else if has_support {
                    self.data[di] = tv;
                    if let Some(ref mut mask) = obs {
                        mask[di] = 1;
                    }
                } else if obs.as_ref().is_none_or(|m| m[di] != 0) {
                    self.data[di] = self.data[di].max(tv);
                }
            }
        }
    }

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
    build_surface_risk_mask(
        terrain_xyzi,
        pose,
        radius,
        resolution,
        z_min,
        z_max,
        soft_height_m,
        hard_height_m,
        soft_slope_deg,
        hard_slope_deg,
    )
    .0
}

/// Computes local surface slope/step risk alongside a per-cell ground-support mask
/// (`1` iff continuous ground returns exist with no vertical obstacle or low overhang column).
#[allow(clippy::too_many_arguments)]
pub fn build_surface_risk_mask(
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
) -> (SafetyGrid2D, Vec<u8>) {
    let size = ((2.0 * radius) / resolution + 1e-9).floor().max(1.0) as usize;
    let ox = SafetyGrid2D::snapped_origin(pose.x, radius, resolution);
    let oy = SafetyGrid2D::snapped_origin(pose.y, radius, resolution);
    let n = size * size;
    let mut min_z = vec![f32::INFINITY; n];
    let mut max_z = vec![f32::NEG_INFINITY; n];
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
        }
    }

    let mut support_z = vec![f32::NAN; n];
    for i in 0..n {
        // Judge surface continuity from this cell's own vertical thickness (< hard_height_m)
        // rather than coarse 1 m terrain patch height `max_h`, which rises > 0.25 m on > 14 deg ramps.
        if min_z[i].is_finite() && ((max_z[i] - min_z[i]) as f64) < hard_height_m {
            support_z[i] = min_z[i];
        }
    }

    let rad2deg = 180.0 / std::f64::consts::PI;
    // Fit macro slope over a body-scale patch (~0.8-1.0 m) while checking single-cell step height
    // independently, so 15-18 cm stair risers read their true ~29 deg slope instead of >35 deg artifacts.
    let fit_r = ((0.4 / resolution).round() as isize).clamp(2, 4);
    for r in 0..size {
        for c in 0..size {
            let idx = r * size + c;
            let z0 = support_z[idx];
            if !z0.is_finite() {
                continue;
            }
            let mut max_step = 0.0_f64;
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
                    if nz.is_finite() {
                        max_step = max_step.max(((nz - z0).abs()) as f64);
                    }
                }
            }

            // Local plane fit z = a*x + b*y + d in centered coordinates around (r, c).
            let mut count = 0.0_f64;
            let (mut sx, mut sy, mut sz) = (0.0_f64, 0.0_f64, 0.0_f64);
            let (mut sxx, mut sxy, mut syy) = (0.0_f64, 0.0_f64, 0.0_f64);
            let (mut sxz, mut syz) = (0.0_f64, 0.0_f64);
            for dr in -fit_r..=fit_r {
                let nr = r as isize + dr;
                if nr < 0 || nr >= size as isize {
                    continue;
                }
                let dy = (dr as f64) * resolution;
                for dc in -fit_r..=fit_r {
                    let nc = c as isize + dc;
                    if nc < 0 || nc >= size as isize {
                        continue;
                    }
                    let nz = support_z[(nr as usize) * size + (nc as usize)];
                    if !nz.is_finite() {
                        continue;
                    }
                    let dx = (dc as f64) * resolution;
                    let dz = (nz - z0) as f64;
                    count += 1.0;
                    sx += dx;
                    sy += dy;
                    sz += dz;
                    sxx += dx * dx;
                    sxy += dx * dy;
                    syy += dy * dy;
                    sxz += dx * dz;
                    syz += dy * dz;
                }
            }
            let slope_deg = if count >= 3.0 {
                let inv = 1.0 / count;
                let (mx, my, mz) = (sx * inv, sy * inv, sz * inv);
                let cxx = sxx - count * mx * mx;
                let cxy = sxy - count * mx * my;
                let cyy = syy - count * my * my;
                let cxz = sxz - count * mx * mz;
                let cyz = syz - count * my * mz;
                let det = cxx * cyy - cxy * cxy;
                if det > 1e-8 {
                    let a = (cyy * cxz - cxy * cyz) / det;
                    let b = (cxx * cyz - cxy * cxz) / det;
                    a.hypot(b).atan() * rad2deg
                } else if cxx > 1e-8 {
                    (cxz / cxx).abs().atan() * rad2deg
                } else if cyy > 1e-8 {
                    (cyz / cyy).abs().atan() * rad2deg
                } else {
                    0.0
                }
            } else {
                0.0
            };

            let slope_cost = graded_risk_cost(slope_deg, soft_slope_deg, hard_slope_deg);
            let step_cost = graded_risk_cost(max_step, soft_height_m, hard_height_m);
            grid.data[idx] = slope_cost.max(step_cost);
        }
    }
    let support_mask: Vec<u8> = support_z.iter().map(|z| u8::from(z.is_finite())).collect();
    (grid, support_mask)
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
    pub surfaces: Vec<msg::SurfaceNode3D>,
    pub generation: u64,
    pub stamp_ns: i64,
    pub free_cells: usize,
    pub occupied_cells: usize,
    pub unknown_cells: usize,
}

pub struct RollingExplorationMap {
    occ: RollingOccupancyGrid,
    initialized: bool,
    frame_generation: u64,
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
            miss_log_odds: -log_odds(0.46),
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
            frame_generation: 0,
            obstacle_min_z,
            obstacle_max_z,
            inflation_radius_m,
        })
    }

    pub fn clear(&mut self) {
        self.initialized = false;
        self.frame_generation = 0;
    }

    pub fn update(
        &mut self,
        xyz: &[f32],
        sensor_origin: [f64; 3],
        robot_z: f64,
        stamp_ns: i64,
    ) -> Result<ExplorationSnapshotOut, String> {
        self.update_with_terrain(xyz, sensor_origin, robot_z, stamp_ns, None)
    }

    /// Extracts 3D multi-level standable surfaces directly from the rolling 3D occupancy
    /// bitmaps via `mls_core::extract_surfaces_with_free`, computing per-layer plane-fit
    /// slope, single-step risk, per-layer 3D wall clearance, and 3D frontier/stair tags.
    fn extract_multi_level_surfaces(&self) -> Vec<msg::SurfaceNode3D> {
        let cfg = self.occ.config();
        let sx = cfg.size_x;
        let sy = cfg.size_y;
        let res = cfg.resolution_m;
        if sx <= 0 || sy <= 0 || !(res > 0.0) {
            return Vec::new();
        }
        let (occ_vox, _free_vox, origin) = self.occ.extract_observed_voxels();
        if occ_vox.is_empty() {
            return Vec::new();
        }
        let occ_cells: Vec<SurfaceCell> = occ_vox
            .into_iter()
            .map(|v| SurfaceCell::new(v[0], v[1], v[2]))
            .collect();
        let clearance_cells = ((0.65 / res).ceil() as i32).max(2);
        // Pass empty known-free so grazing LiDAR rays through a flat floor's own 0.20 m
        // voxel layer cannot block bounded 1-pass closing across <= 2-cell (40 cm) interior
        // shadow holes; 1-pass closing never extends off open drop lips or bridges >= 0.6 m voids.
        let smap = extract_surfaces_with_free(
            &occ_cells,
            &[],
            SurfaceConfig {
                clearance_cells,
                closing_passes: 1,
                closing_radius_cells: 1.0,
            },
        );
        let plane = (sx as usize) * (sy as usize);
        let mut columns: Vec<Vec<(i32, f64)>> = vec![Vec::new(); plane];
        let admit = |columns: &mut [Vec<(i32, f64)>], cell: SurfaceCell, z_m: f64| {
            if cell.x < 0 || cell.x >= sx || cell.y < 0 || cell.y >= sy {
                return;
            }
            // Only admit surfaces whose free headroom above has actually been observed;
            // prevents Floor 1 ceiling-underside hits from registering as explored Floor 2.
            let headroom_observed = (1..=2).any(|dz| {
                self.occ.is_logical_observed(cell.x, cell.y, cell.z + dz)
                    && !self.occ.is_logical_occupied(cell.x, cell.y, cell.z + dz)
            });
            if !headroom_observed {
                return;
            }
            let col_vec = &mut columns[(cell.y as usize) * (sx as usize) + (cell.x as usize)];
            if !col_vec.iter().any(|&(ez, _)| ez == cell.z) {
                col_vec.push((cell.z, z_m));
            }
        };
        for &cell in &smap.observed {
            // Sub-voxel measured top elevation eliminates 0.20 m voxel-boundary step jumps
            // when a floor or stair landing straddles a voxel plane (e.g. z = 1.800 m).
            let z_m = self
                .occ
                .logical_hit_z_bounds(cell.x, cell.y, cell.z)
                .map_or(origin[2] + (cell.z as f64 + 0.5) * res, |(_, z_max)| z_max);
            admit(&mut columns, cell, z_m);
        }
        let is_free = |lx: i32, ly: i32, lz: i32| -> bool {
            self.occ.is_logical_observed(lx, ly, lz) && !self.occ.is_logical_occupied(lx, ly, lz)
        };
        let free_below = |lx: i32, ly: i32, lz: i32| -> bool {
            is_free(lx, ly, lz - 1) || is_free(lx, ly, lz - 2)
        };
        let mut inferred_admit: Vec<(SurfaceCell, f64)> = Vec::with_capacity(smap.inferred.len());
        for &cell in &smap.inferred {
            // Reject closing across confirmed solid-ground voids (e.g. 0.2-0.4 m trenches where
            // LiDAR rays carved free air below `z`), while keeping grazing-shadow closing on
            // floating stair slabs whose flanking observed solid cells also sit over free air.
            if free_below(cell.x, cell.y, cell.z) {
                let mut flank_solid = 0usize;
                let mut flank_air_below = 0usize;
                for dy in -2..=2 {
                    for dx in -2..=2 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let (nx, ny) = (cell.x + dx, cell.y + dy);
                        if nx < 0 || nx >= sx || ny < 0 || ny >= sy {
                            continue;
                        }
                        let has_obs = columns[(ny as usize) * (sx as usize) + (nx as usize)]
                            .iter()
                            .any(|&(ez, _)| ez == cell.z);
                        if has_obs {
                            flank_solid += 1;
                            if is_free(nx, ny, cell.z - 1) {
                                flank_air_below += 1;
                            }
                        }
                    }
                }
                let slab_over_air = flank_solid > 0 && flank_air_below * 2 >= flank_solid;
                if !slab_over_air {
                    continue;
                }
            }
            let mut sum = 0.0_f64;
            let mut cnt = 0usize;
            for dy in -2..=2 {
                for dx in -2..=2 {
                    let (nx, ny) = (cell.x + dx, cell.y + dy);
                    if nx < 0 || nx >= sx || ny < 0 || ny >= sy {
                        continue;
                    }
                    if let Some(&(_, nz_m)) = columns[(ny as usize) * (sx as usize) + (nx as usize)]
                        .iter()
                        .find(|&&(ez, _)| ez == cell.z)
                    {
                        sum += nz_m;
                        cnt += 1;
                    }
                }
            }
            let z_m = if cnt > 0 {
                sum / (cnt as f64)
            } else {
                origin[2] + (cell.z as f64 + 0.5) * res
            };
            inferred_admit.push((cell, z_m));
        }
        for (cell, z_m) in inferred_admit {
            admit(&mut columns, cell, z_m);
        }
        for col_vec in &mut columns {
            col_vec.sort_unstable_by_key(|&(z, _)| z);
        }

        let closest_z_in = |cx: i32, cy: i32, ref_z_m: f64, max_dz_m: f64| -> Option<(i32, f64)> {
            if cx < 0 || cx >= sx || cy < 0 || cy >= sy {
                return None;
            }
            let list = &columns[(cy as usize) * (sx as usize) + (cx as usize)];
            let mut best: Option<(f64, i32, f64)> = None;
            for &(nz, nz_m) in list {
                let diff = (nz_m - ref_z_m).abs();
                if diff <= max_dz_m + 1e-6 && best.is_none_or(|b| diff < b.0) {
                    best = Some((diff, nz, nz_m));
                }
            }
            best.map(|(_, nz, nz_m)| (nz, nz_m))
        };

        let fit_r = ((0.4 / res).round() as i32).clamp(2, 4);
        let wall_r = ((self.inflation_radius_m as f64 / res).floor() as i32).max(0);
        let wall_r_sq = (self.inflation_radius_m as f64) * (self.inflation_radius_m as f64) + 1e-9;
        let rad2deg = 180.0 / std::f64::consts::PI;
        let mut out = Vec::with_capacity(smap.observed.len() + smap.inferred.len());

        for ly in 0..sy {
            for lx in 0..sx {
                let list = &columns[(ly as usize) * (sx as usize) + (lx as usize)];
                for &(lz, z_m) in list {
                    let mut max_step_m = 0.0_f64;
                    let mut neighbor_count = 0usize;
                    for dy in -1..=1 {
                        for dx in -1..=1 {
                            if dx == 0 && dy == 0 {
                                continue;
                            }
                            if let Some((_, nz_m)) = closest_z_in(lx + dx, ly + dy, z_m, 0.45) {
                                let step_m = (nz_m - z_m).abs();
                                // Downward under-stair floor jumps (>0.28 m) belong to a lower sheet
                                // (real drops are guarded by `confirmed_void`); upward steps up to
                                // 0.45 m remain penalized as curbs/cliffs.
                                if nz_m >= z_m || step_m <= 0.28 + 1e-6 {
                                    max_step_m = max_step_m.max(step_m);
                                    neighbor_count += 1;
                                }
                            }
                        }
                    }
                    if neighbor_count == 0 {
                        continue;
                    }

                    // Body-scale 3D plane fit via connected-sheet BFS (<= 0.28 m per step) inside
                    // `[-fit_r..=fit_r]^2` so open-underside floors beneath floating stairs cannot
                    // jump across gaps and contaminate stair roughness.
                    let mut count = 0.0_f64;
                    let (mut sx_m, mut sy_m, mut sz_m) = (0.0_f64, 0.0_f64, 0.0_f64);
                    let (mut sxx, mut sxy, mut syy) = (0.0_f64, 0.0_f64, 0.0_f64);
                    let (mut sxz, mut syz, mut szz) = (0.0_f64, 0.0_f64, 0.0_f64);
                    let side = (2 * fit_r + 1) as usize;
                    let mut seen = [false; 81];
                    let mut queue = [(0i32, 0i32, 0.0_f64); 81];
                    let (mut qh, mut qt) = (0usize, 0usize);
                    seen[(fit_r as usize) * side + (fit_r as usize)] = true;
                    queue[qt] = (0, 0, z_m);
                    qt += 1;
                    while qh < qt {
                        let (dx, dy, cz_m) = queue[qh];
                        qh += 1;
                        let dxm = (dx as f64) * res;
                        let dym = (dy as f64) * res;
                        let dzm = cz_m - z_m;
                        count += 1.0;
                        sx_m += dxm;
                        sy_m += dym;
                        sz_m += dzm;
                        sxx += dxm * dxm;
                        sxy += dxm * dym;
                        syy += dym * dym;
                        sxz += dxm * dzm;
                        syz += dym * dzm;
                        szz += dzm * dzm;
                        for ndy in -1..=1 {
                            let ny = dy + ndy;
                            if ny < -fit_r || ny > fit_r {
                                continue;
                            }
                            for ndx in -1..=1 {
                                if ndx == 0 && ndy == 0 {
                                    continue;
                                }
                                let nx = dx + ndx;
                                if nx < -fit_r || nx > fit_r {
                                    continue;
                                }
                                let si = ((ny + fit_r) as usize) * side + ((nx + fit_r) as usize);
                                if seen[si] {
                                    continue;
                                }
                                if let Some((_, nz_m)) = closest_z_in(lx + nx, ly + ny, cz_m, 0.28) {
                                    seen[si] = true;
                                    queue[qt] = (nx, ny, nz_m);
                                    qt += 1;
                                }
                            }
                        }
                    }
                    let (slope_deg, roughness_m) = if count >= 3.0 {
                        let inv = 1.0 / count;
                        let (mx, my, mz) = (sx_m * inv, sy_m * inv, sz_m * inv);
                        let cxx = sxx - count * mx * mx;
                        let cxy = sxy - count * mx * my;
                        let cyy = syy - count * my * my;
                        let cxz = sxz - count * mx * mz;
                        let cyz = syz - count * my * mz;
                        let czz = szz - count * mz * mz;
                        let det = cxx * cyy - cxy * cxy;
                        let (a, b) = if det > 1e-8 {
                            ((cyy * cxz - cxy * cyz) / det, (cxx * cyz - cxy * cxz) / det)
                        } else if cxx > 1e-8 {
                            (cxz / cxx, 0.0)
                        } else if cyy > 1e-8 {
                            (0.0, cyz / cyy)
                        } else {
                            (0.0, 0.0)
                        };
                        let ssr = (czz - a * cxz - b * cyz).max(0.0);
                        (a.hypot(b).atan() * rad2deg, (ssr * inv).sqrt())
                    } else {
                        (0.0, 0.0)
                    };

                    // On coarse voxel grids (e.g. res=0.20 m), a smooth ramp must step by 1 voxel;
                    // rely on body-scale plane slope & RMS roughness for 1-voxel transitions and
                    // treat multi-voxel jumps (> max(0.25, 1.5*res)) as hard cliffs.
                    let step_soft = 0.14_f64.max(res + 0.01);
                    let step_hard = 0.25_f64.max(1.5 * res);
                    let mut cost = graded_risk_cost(slope_deg, 20.0, 35.0)
                        .max(graded_risk_cost(max_step_m, step_soft, step_hard))
                        .max(graded_risk_cost(roughness_m, 0.07, 0.14));

                    // Per-layer 3D wall inflation: inflate when a nearby column has body-height
                    // occupancy without a connected walkable surface at this floor (protects rising
                    // stair treads while still inflating 0.4-0.8 m tables/crates/walls).
                    if cost < 80.0 && wall_r > 0 {
                        'wall: for dy in -wall_r..=wall_r {
                            let dym = (dy as f64) * res;
                            for dx in -wall_r..=wall_r {
                                if dx == 0 && dy == 0 {
                                    continue;
                                }
                                let dxm = (dx as f64) * res;
                                if dxm * dxm + dym * dym > wall_r_sq {
                                    continue;
                                }
                                let (nx, ny) = (lx + dx, ly + dy);
                                if closest_z_in(nx, ny, z_m, 0.35).is_some() {
                                    continue;
                                }
                                for kz in (lz + 2)..=(lz + clearance_cells) {
                                    if self.occ.is_logical_occupied(nx, ny, kz) {
                                        cost = 100.0;
                                        break 'wall;
                                    }
                                }
                            }
                        }
                    }

                    // Confirmed negative-obstacle protection: if an adjacent column has no walkable
                    // support within 0.45 m of `z_m` and LiDAR rays observed empty free air >= 2 voxels
                    // below `lz` (loading dock / open stairwell void), block the exposed lip and never
                    // treat that drop as an exploration frontier.
                    let mut confirmed_drop = false;
                    let mut touches_unknown = false;
                    for &(dx, dy) in &[(-1, 0), (1, 0), (0, -1), (0, 1)] {
                        let (nx, ny) = (lx + dx, ly + dy);
                        if nx < 0 || nx >= sx || ny < 0 || ny >= sy {
                            continue;
                        }
                        if closest_z_in(nx, ny, z_m, 0.35).is_some() {
                            continue;
                        }
                        let wall_adj = self.occ.is_logical_occupied(nx, ny, lz + 1)
                            || self.occ.is_logical_occupied(nx, ny, lz + 2);
                        if wall_adj {
                            continue;
                        }
                        let free_at = |kz: i32| {
                            self.occ.is_logical_observed(nx, ny, kz)
                                && !self.occ.is_logical_occupied(nx, ny, kz)
                        };
                        let nx2 = lx + 2 * dx;
                        let ny2 = ly + 2 * dy;
                        let in2 = nx2 >= 0 && nx2 < sx && ny2 >= 0 && ny2 < sy;
                        let k1_deep_free = free_at(lz) && (free_at(lz - 1) || free_at(lz - 2));
                        let k2_no_support = in2
                            && closest_z_in(nx2, ny2, z_m, 0.35).is_none()
                            && !(0..=2)
                                .any(|dz| self.occ.is_logical_occupied(nx2, ny2, lz + dz));
                        let confirmed_void = k1_deep_free
                            && k2_no_support
                            && closest_z_in(nx, ny, z_m, 0.45).is_none()
                            && closest_z_in(nx2, ny2, z_m, 0.45).is_none()
                            && (self.occ.is_logical_observed(nx2, ny2, lz)
                                || self.occ.is_logical_observed(nx2, ny2, lz - 1)
                                || self.occ.is_logical_observed(nx2, ny2, lz - 2))
                            && !self.occ.is_logical_occupied(nx2, ny2, lz - 1);
                        // Ascending stairs above LiDAR eye height can have grazing free rays at
                        // `lz` and open-underside free rays below from Floor 1; at ~20 deg,
                        // 3 cells share one 0.20 m Z tier, and a 1-cell scan hole inside a
                        // floating stair tread must not fire a false drop barrier. However, a
                        // 2-cell (0.40 m) gap with confirmed deep free air at k=1 and no support
                        // in k=1..=2 at/above `lz` is a real trench/drop, not an ascending stair,
                        // so a raised opposite bank at k=3 must never override confirmed_drop.
                        let uphill_stair = !(k1_deep_free && k2_no_support)
                            && ((1..=3).any(|k| {
                                closest_z_in(lx - k * dx, ly - k * dy, z_m, 0.65)
                                    .is_some_and(|(_, pz_m)| pz_m < z_m - 0.05)
                            }) || (2..=3).any(|k| {
                                let ax = lx + k * dx;
                                let ay = ly + k * dy;
                                ax >= 0
                                    && ax < sx
                                    && ay >= 0
                                    && ay < sy
                                    && (1..=2)
                                        .any(|dz| self.occ.is_logical_occupied(ax, ay, lz + dz))
                            }));
                        if confirmed_void {
                            confirmed_drop = true;
                        } else if uphill_stair {
                            touches_unknown = true;
                        } else if !self.occ.is_logical_observed(nx, ny, lz)
                            || !self.occ.is_logical_observed(nx, ny, lz + 1)
                            || !self.occ.is_logical_observed(nx, ny, lz - 1)
                        {
                            touches_unknown = true;
                        }
                    }
                    if confirmed_drop {
                        cost = cost.max(95.0);
                    }

                    let mut flags = 0u8;
                    if cost <= 68.0 {
                        if touches_unknown {
                            flags |= SURFACE_FLAG_FRONTIER;
                        }
                        if slope_deg >= 12.0 || max_step_m >= 0.08 {
                            flags |= SURFACE_FLAG_STAIR;
                        }
                    }

                    out.push(msg::SurfaceNode3D {
                        row: ly,
                        col: lx,
                        z_m: z_m as f32,
                        terrain_cost: cost.clamp(0.0, 100.0).round() as u8,
                        flags,
                    });
                }
            }
        }
        out
    }

    pub fn update_with_terrain(
        &mut self,
        xyz: &[f32],
        sensor_origin: [f64; 3],
        robot_z: f64,
        stamp_ns: i64,
        terrain: Option<(&SafetyGrid2D, &[u8])>,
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
        let plane = (self.occ.config().size_x as usize) * (self.occ.config().size_y as usize);
        let mut grid_data = vec![0.0_f32; plane];
        let mut observed = vec![0u8; plane];
        let proj_inflation = if terrain.is_some() { 0.0 } else { self.inflation_radius_m };
        let summary = self
            .occ
            .project_exploration_2d_into(
                &LtMapExplorationProjectionConfig {
                    robot_z_m: robot_z as f32,
                    obstacle_min_z_m: self.obstacle_min_z,
                    obstacle_max_z_m: self.obstacle_max_z,
                    inflation_radius_m: proj_inflation,
                },
                &mut grid_data,
                &mut observed,
            )
            .map_err(|e| e.message)?;
        let mut grid = SafetyGrid2D {
            rows: summary.meta.rows as usize,
            cols: summary.meta.cols as usize,
            resolution: summary.meta.resolution,
            origin_x: summary.meta.origin_x,
            origin_y: summary.meta.origin_y,
            data: grid_data,
        };
        let (free_cells, occupied_cells, unknown_cells) = if let Some((tr, sup)) = terrain {
            grid.apply_terrain_surface(Some(&mut observed), tr, sup);
            grid.inflate_hard_obstacles(&mut observed, 80.0, self.inflation_radius_m as f64);
            let mut free = 0usize;
            let mut occ = 0usize;
            let mut unk = 0usize;
            for (&v, &obs) in grid.data.iter().zip(&observed) {
                if obs == 0 {
                    unk += 1;
                } else if !v.is_finite() || v >= 80.0 {
                    occ += 1;
                } else {
                    free += 1;
                }
            }
            (free, occ, unk)
        } else {
            (summary.free_cells, summary.occupied_cells, summary.unknown_cells)
        };
        // Advance monotonically per accepted frame so static saturated scans do not freeze
        // generation and deadlock explore SegmentReplanBarrier.
        self.frame_generation = self.frame_generation.max(self.occ.generation()) + 1;
        let surfaces = self.extract_multi_level_surfaces();
        Ok(ExplorationSnapshotOut {
            grid,
            observed,
            surfaces,
            generation: self.frame_generation,
            stamp_ns: stamp_ns.max(1),
            free_cells,
            occupied_cells,
            unknown_cells,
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
    let layout = msg.xyz_layout(false, true).ok_or("invalid_cloud_layout")?;
    let (ox, oy, oz, step, total) = (layout.ox, layout.oy, layout.oz, layout.step, layout.count);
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
            } else if !v.is_finite() || v >= 80.0 {
                100u8 // occupied (matches graded_risk_cost: [40, 80) slowdown, >= hard -> 100)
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

    // Terrain fusion clears false flat-slice walls on a 20 deg uphill ramp while blocking
    // walls, steep drops, and low overhangs above the ramp.
    #[test]
    fn terrain_ramp_cliff() {
        let pose = Pose6D {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        };
        let mut xyz = Vec::new();
        let mut xyzi = Vec::new();
        // Smooth 20-deg uphill ramp (tan(20 deg) ~= 0.364) for x in [-2.0, 2.6], y in [-2.0, 2.0],
        // with a steep negative cliff/ditch drop to z = -0.6 m at ix <= -8 (x <= -1.4), y in [-0.6, 0.8].
        for ix in -10..=12 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -10..=9 {
                let y = (iy as f32 + 0.5) * 0.2;
                let z = if ix <= -8 && (-3..=3).contains(&iy) {
                    -0.6
                } else {
                    x.max(0.0) * 0.364
                };
                xyz.extend_from_slice(&[x, y, z]);
                xyzi.extend_from_slice(&[x, y, z, 0.0]);
            }
        }
        // Real vertical boulder/wall at cell center (1.7, 1.3) rising +0.6 m above the ramp.
        let wall_base = 1.7_f32 * 0.364;
        for iz in 1..=6 {
            let z = wall_base + iz as f32 * 0.1;
            xyz.extend_from_slice(&[1.7, 1.3, z]);
            xyzi.extend_from_slice(&[1.7, 1.3, z, iz as f32 * 0.1]);
        }

        let mut risk = build_height_risk_grid(&xyzi, pose, 3.0, 0.2, 0.14, 0.25);
        let (surf, support) =
            build_surface_risk_mask(&xyzi, pose, 3.0, 0.2, -1.5, 1.8, 0.14, 0.25, 20.0, 35.0);
        let _ = risk.merge_max(&surf);

        let mut rolling = RollingExplorationMap::new(30, 24, 0.2, 8.0, 0.10, 1.80, 0.25).unwrap();
        let flat_snap = rolling.update(&xyz, [0.0, 0.0, 0.5], 0.0, 1_000_000_000).unwrap();
        let flat_trinary = encode_trinary_exploration(&flat_snap.grid, &flat_snap.observed);
        let ramp_cell = flat_snap.grid.world_to_cell(1.7, 0.1).unwrap();
        let ramp_idx = flat_snap.grid.index(ramp_cell.0, ramp_cell.1);
        assert_eq!(
            flat_trinary[ramp_idx], 100,
            "baseline flat slice falsely marks 20-deg uphill ramp as occupied"
        );

        let fused_snap = rolling
            .update_with_terrain(&xyz, [0.0, 0.0, 0.5], 0.0, 2_000_000_000, Some((&risk, &support)))
            .unwrap();
        let fused_trinary = encode_trinary_exploration(&fused_snap.grid, &fused_snap.observed);
        let ramp_cell2 = fused_snap.grid.world_to_cell(1.7, 0.1).unwrap();
        assert_eq!(
            fused_trinary[fused_snap.grid.index(ramp_cell2.0, ramp_cell2.1)],
            0,
            "walkable 20-deg uphill ramp must stay free after terrain fusion"
        );
        let wall_cell = fused_snap.grid.world_to_cell(1.7, 1.3).unwrap();
        assert_eq!(
            fused_trinary[fused_snap.grid.index(wall_cell.0, wall_cell.1)],
            100,
            "real obstacle on ramp must remain occupied"
        );
        let cliff_cell = fused_snap.grid.world_to_cell(-1.5, 0.1).unwrap();
        assert_eq!(
            fused_trinary[fused_snap.grid.index(cliff_cell.0, cliff_cell.1)],
            100,
            "steep negative cliff drop must be marked occupied"
        );
    }

    // Standard 16 cm x 28 cm stairs (~29.7 deg macro slope) stay passable (not treated as walls),
    // while a 40 deg cliff ramp and a 30 cm vertical curb are still blocked at 100.
    #[test]
    fn terrain_fusion_stairs_passable() {
        let pose = Pose6D {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        };
        let mut xyzi = Vec::new();
        for ix in -10..=12 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -10..=9 {
                let y = (iy as f32 + 0.5) * 0.2;
                let z = if x >= 0.0 && (-1.0..=1.0).contains(&y) {
                    // 16 cm riser every 28 cm tread (~29.7 deg staircase).
                    ((x / 0.28).floor()) * 0.16
                } else if x >= 0.0 && y > 1.2 {
                    // 40 deg impassable slope (tan 40 deg ~= 0.839).
                    x * 0.839
                } else if x <= -1.2 && (-0.6..=0.6).contains(&y) {
                    // 30 cm vertical curb (>= 0.25 m hard_height_m).
                    0.30
                } else {
                    0.0
                };
                xyzi.extend_from_slice(&[x, y, z, 0.0]);
            }
        }
        let (surf, support) =
            build_surface_risk_mask(&xyzi, pose, 3.0, 0.2, -1.5, 2.5, 0.14, 0.25, 20.0, 35.0);

        // Mid-staircase cell must keep ground support and risk <= navd resume limit (68).
        let stair_c = surf.world_to_cell(1.1, 0.1).unwrap();
        let stair_i = surf.index(stair_c.0, stair_c.1);
        assert_eq!(support[stair_i], 1, "stair tread should keep continuous ground support");
        assert!(
            surf.data[stair_i] <= 68.0,
            "16x28cm stair should remain passable (<=68), got {}",
            surf.data[stair_i]
        );

        // 40 deg ramp must be blocked as 100.
        let steep_c = surf.world_to_cell(1.1, 1.7).unwrap();
        assert_eq!(surf.data[surf.index(steep_c.0, steep_c.1)], 100.0);

        // 30 cm vertical curb must be blocked as 100.
        let curb_c = surf.world_to_cell(-1.3, 0.1).unwrap();
        assert_eq!(surf.data[surf.index(curb_c.0, curb_c.1)], 100.0);
    }

    // Two stacked floors (z=0.0 and z=2.2 m) sharing the same XY columns extract independent
    // 3D surface nodes once both headrooms are observed, ceiling-only hits from Floor 1 do not
    // falsely extract unvisited Floor 2, and a Floor 1 wall does not block Floor 2 directly above it.
    #[test]
    fn mls_surfaces_stacked_floors() {
        let mut rolling = RollingExplorationMap::new(24, 32, 0.2, 8.0, 0.10, 1.80, 0.25).unwrap();
        let mut xyz_f1 = Vec::new();
        let mut xyz_f2 = Vec::new();
        for ix in -6..=6 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -6..=6 {
                let y = (iy as f32 + 0.5) * 0.2;
                xyz_f1.extend_from_slice(&[x, y, 0.0]); // Floor 1
                xyz_f1.extend_from_slice(&[x, y, 2.2]); // Ceiling underside seen from Floor 1
                xyz_f2.extend_from_slice(&[x, y, 2.2]); // Floor 2 top seen from Floor 2
            }
        }
        // Floor 1 wall only (z in 0.2..1.0 at x = 0.7 m); Floor 2 above x = 0.7 stays completely open!
        for iy in -4..=4 {
            let y = (iy as f32 + 0.5) * 0.2;
            for iz in 1..=5 {
                xyz_f1.extend_from_slice(&[0.7, y, iz as f32 * 0.2]);
            }
        }
        // Floor 1 scan alone (sensor at z=1.0 below ceiling) must NOT falsely extract Floor 2
        // from ceiling-underside hits whose headroom above z=2.2 is completely unobserved.
        let snap_f1 = rolling
            .update(&xyz_f1, [0.0, 0.0, 1.0], 0.0, 1_000_000_000)
            .unwrap();
        let center_c = snap_f1.grid.world_to_cell(0.1, 0.1).unwrap();
        let f1_only: Vec<_> = snap_f1
            .surfaces
            .iter()
            .filter(|n| n.row == center_c.0 as i32 && n.col == center_c.1 as i32)
            .collect();
        assert_eq!(
            f1_only.len(),
            1,
            "ceiling-only hits must not extract unobserved Floor 2, got {:?}",
            f1_only
        );
        assert!((f1_only[0].z_m - 0.0).abs() < 0.25);

        // Once Floor 2 is scanned from above (sensor at z=2.8), both stacked floors extract
        // cleanly at the same XY column and the Floor 1 wall stays isolated from Floor 2.
        let snap = rolling
            .update(&xyz_f2, [0.0, 0.0, 2.8], 2.2, 2_000_000_000)
            .unwrap();
        let center_c = snap.grid.world_to_cell(0.1, 0.1).unwrap();
        let stacked: Vec<_> = snap
            .surfaces
            .iter()
            .filter(|n| n.row == center_c.0 as i32 && n.col == center_c.1 as i32)
            .collect();
        assert_eq!(
            stacked.len(),
            2,
            "expected 2 stacked surfaces at same XY, got {:?}",
            stacked
        );
        assert!((stacked[0].z_m - 0.0).abs() < 0.25);
        assert!((stacked[1].z_m - 2.2).abs() < 0.25);

        // Above the Floor 1 wall (x=0.7, y=0.1), Floor 2 must remain free (cost < 80).
        let wall_c = snap.grid.world_to_cell(0.7, 0.1).unwrap();
        let floor2_above_wall = snap
            .surfaces
            .iter()
            .find(|n| n.row == wall_c.0 as i32 && n.col == wall_c.1 as i32 && n.z_m > 1.8)
            .expect("floor 2 surface above floor 1 wall");
        assert!(
            floor2_above_wall.terrain_cost < 80,
            "floor 1 wall must not inflate onto floor 2, got cost={}",
            floor2_above_wall.terrain_cost
        );
    }

    // Smooth 18-deg ramp stays low-cost while irregular jagged rubble gets penalized via plane-fit RMS roughness.
    #[test]
    fn mls_ramp_rubble() {
        let mut rolling = RollingExplorationMap::new(28, 24, 0.2, 8.0, 0.10, 1.80, 0.0).unwrap();
        let mut xyz = Vec::new();
        for ix in -8i32..=8 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -8i32..=8 {
                let y = (iy as f32 + 0.5) * 0.2;
                let z = if ix >= 2 {
                    // Smooth ~18-deg ramp on +X side.
                    (x - 0.4).max(0.0) * 0.32
                } else if ix <= -2 && iy.abs() <= 4 {
                    // Alternating jagged +/- 0.20 m rubble bumps on -X side.
                    if (ix + iy) & 1 == 0 { 0.20 } else { 0.0 }
                } else {
                    0.0
                };
                xyz.extend_from_slice(&[x, y, z]);
            }
        }
        let snap = rolling.update(&xyz, [0.0, 0.0, 1.2], 0.0, 1_000_000_000).unwrap();
        let ramp_c = snap.grid.world_to_cell(1.1, 0.1).unwrap();
        let ramp = snap
            .surfaces
            .iter()
            .find(|n| n.row == ramp_c.0 as i32 && n.col == ramp_c.1 as i32)
            .expect("ramp surface");
        let rubble_c = snap.grid.world_to_cell(-0.9, 0.1).unwrap();
        let rubble = snap
            .surfaces
            .iter()
            .find(|n| n.row == rubble_c.0 as i32 && n.col == rubble_c.1 as i32)
            .expect("rubble surface");
        assert!(
            ramp.terrain_cost < 50,
            "smooth 18-deg ramp should stay low-cost, got {}",
            ramp.terrain_cost
        );
        assert!(
            rubble.terrain_cost > ramp.terrain_cost + 20,
            "jagged rubble ({}) should cost significantly more than smooth ramp ({})",
            rubble.terrain_cost,
            ramp.terrain_cost
        );
    }

    // 0.6 m tabletop must still inflate adjacent floor cells; unobserved floor under
    // observed free air still emits FRONTIER; confirmed drop-off lip gets blocked without FRONTIER.
    #[test]
    fn mls_table_and_drop() {
        let mut rolling = RollingExplorationMap::new(28, 32, 0.2, 8.0, 0.10, 1.80, 0.25).unwrap();
        let mut xyz = Vec::new();
        // Elevated deck at z=1.6 m over x in [-1.2, 1.0], y in [-1.2, 1.2].
        for ix in -6i32..=5 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -6i32..=6 {
                let y = (iy as f32 + 0.5) * 0.2;
                xyz.extend_from_slice(&[x, y, 1.6]);
            }
        }
        // 0.6 m tall crate at x=-0.5, y=0.1 (occupied at z=1.8, 2.0, 2.2 with open air above).
        for kz in 1..=3 {
            xyz.extend_from_slice(&[-0.5, 0.1, 1.6 + kz as f32 * 0.2]);
        }
        // Lower floor at z=0.0 m past the loading-dock edge (x in [1.8, 3.0]) with robot sensor
        // at (0.6, 0.0, 2.2) so rays clear the lip at x=1.1 and carve free air through z=1.6..1.2
        // right past the edge at x=1.3.
        for ix in 9i32..=15 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -4i32..=4 {
                let y = (iy as f32 + 0.5) * 0.2;
                xyz.extend_from_slice(&[x, y, 0.0]);
            }
        }
        let snap = rolling
            .update(&xyz, [0.6, 0.0, 2.2], 2.0, 1_000_000_000)
            .unwrap();

        // Floor cell right next to the 0.6 m crate (-0.3, 0.1) must be wall-inflated (>= 80).
        let near_crate = snap.grid.world_to_cell(-0.3, 0.1).unwrap();
        let crate_adj = snap
            .surfaces
            .iter()
            .find(|n| n.row == near_crate.0 as i32 && n.col == near_crate.1 as i32 && n.z_m > 1.2)
            .expect("floor surface adjacent to crate");
        assert!(
            crate_adj.terrain_cost >= 80,
            "0.6 m crate must inflate adjacent floor cell, got cost={}",
            crate_adj.terrain_cost
        );

        // Exposed loading-dock edge (x=1.1, y=0.1) bordering observed empty void below must be protected
        // (cost >= 80) and NOT flagged as an exploration frontier.
        let lip_c = snap.grid.world_to_cell(1.1, 0.1).unwrap();
        let lip = snap
            .surfaces
            .iter()
            .find(|n| n.row == lip_c.0 as i32 && n.col == lip_c.1 as i32 && n.z_m > 1.2)
            .expect("deck lip surface");
        assert!(
            lip.terrain_cost >= 80 && (lip.flags & SURFACE_FLAG_FRONTIER) == 0,
            "confirmed drop lip must be blocked without frontier, got cost={} flags={}",
            lip.terrain_cost,
            lip.flags
        );
    }

    // Grazing-ray shadow (2 cells = 0.40 m) on a flat landing closes cleanly without bridging a
    // 0.60 m ditch, and 1.9 cm noise above a 1.80 m voxel boundary preserves stair continuity.
    #[test]
    fn mls_stair_noise_and_shadow() {
        let mut rolling = RollingExplorationMap::new(32, 32, 0.2, 8.0, 0.10, 1.80, 0.25).unwrap();
        let mut xyz = Vec::new();
        // Flat landing at z = 0.90 m with a 2-cell shadow gap at x in {0.5, 0.7} (grazed by rays
        // from (-0.3, 0.1, 1.26) hitting x >= 0.9) and a real 0.60 m ditch at x in {-1.5, -1.3, -1.1}.
        for ix in -10i32..=8 {
            let x = (ix as f32 + 0.5) * 0.2;
            if ix == 2 || ix == 3 || (-8..=-6).contains(&ix) {
                continue;
            }
            for iy in -4i32..=4 {
                let y = (iy as f32 + 0.5) * 0.2;
                xyz.extend_from_slice(&[x, y, 0.90]);
            }
        }
        let snap1 = rolling.update(&xyz, [-0.3, 0.1, 1.26], 0.9, 1_000_000_000).unwrap();
        for gx in [0.5_f64, 0.7_f64] {
            let gc = snap1.grid.world_to_cell(gx, 0.1).unwrap();
            let node = snap1
                .surfaces
                .iter()
                .find(|n| n.row == gc.0 as i32 && n.col == gc.1 as i32 && (n.z_m - 0.90).abs() < 0.2);
            assert!(node.is_some(), "2-cell grazing shadow at x={gx} must close cleanly");
        }
        let ditch_c = snap1.grid.world_to_cell(-1.3, 0.1).unwrap();
        let ditch_node = snap1
            .surfaces
            .iter()
            .find(|n| n.row == ditch_c.0 as i32 && n.col == ditch_c.1 as i32);
        assert!(ditch_node.is_none(), "0.60 m ditch must NOT be closed");

        // Stair top straddling the 1.800 m voxel boundary: step at x=0.5 (z=1.59 m), top landing
        // at x=0.7..1.3 (z=1.80 m with +1.9 cm noise reaching 1.819 m).
        let mut r2 = RollingExplorationMap::new(28, 32, 0.2, 8.0, 0.10, 1.80, 0.25).unwrap();
        let mut xyz2 = Vec::new();
        for ix in -4i32..=8 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -4i32..=4 {
                let y = (iy as f32 + 0.5) * 0.2;
                let z = if ix <= 2 {
                    1.19 + (ix + 4) as f32 * 0.067
                } else {
                    1.80
                };
                xyz2.extend_from_slice(&[x, y, z]);
                if ix >= 3 {
                    xyz2.extend_from_slice(&[x, y, 1.819]);
                }
            }
        }
        let snap2 = r2.update(&xyz2, [0.1, 0.1, 2.25], 1.8, 1_000_000_000).unwrap();
        let step_c = snap2.grid.world_to_cell(0.5, 0.1).unwrap();
        let top_c = snap2.grid.world_to_cell(0.7, 0.1).unwrap();
        let step_n = snap2
            .surfaces
            .iter()
            .find(|n| n.row == step_c.0 as i32 && n.col == step_c.1 as i32)
            .expect("stair step before landing");
        let top_n = snap2
            .surfaces
            .iter()
            .find(|n| n.row == top_c.0 as i32 && n.col == top_c.1 as i32)
            .expect("stair top landing");
        assert!(
            (top_n.z_m - step_n.z_m).abs() <= 0.28,
            "sub-voxel step must stay <= 0.28 m, got {} -> {}",
            step_n.z_m,
            top_n.z_m
        );
        assert!(
            step_n.terrain_cost <= 68 && top_n.terrain_cost <= 68,
            "stair-to-landing boundary noise must not cause wall inflation: step={} top={}",
            step_n.terrain_cost,
            top_n.terrain_cost
        );
    }

    // Confirmed 0.40 m wide solid-ground trench with known_free rays inside must NOT be bridged
    // by closing, and flat opposite bank (dz=0) must NOT fire uphill_stair/FRONTIER on the lip.
    #[test]
    fn mls_trench_not_bridged() {
        for depth_m in [0.40_f32, 0.60_f32] {
            let mut rolling =
                RollingExplorationMap::new(32, 32, 0.2, 8.0, 0.10, 1.80, 0.25).unwrap();
            let mut xyz = Vec::new();
            for ix in -8i32..=10 {
                let x = (ix as f32 + 0.5) * 0.2;
                let z = if ix == 2 || ix == 3 { -depth_m } else { 0.0 };
                for iy in -4i32..=4 {
                    let y = (iy as f32 + 0.5) * 0.2;
                    xyz.extend_from_slice(&[x, y, z]);
                }
            }
            // Scan from above left bank so rays carve known_free down into both trench columns.
            let snap = rolling
                .update(&xyz, [0.1, 0.1, 0.65], 0.0, 1_000_000_000)
                .unwrap();

            for tx in [0.5_f64, 0.7_f64] {
                let tc = snap.grid.world_to_cell(tx, 0.1).unwrap();
                let bridged = snap.surfaces.iter().find(|n| {
                    n.row == tc.0 as i32
                        && n.col == tc.1 as i32
                        && (n.z_m as f64 - 0.0).abs() < 0.25
                });
                assert!(
                    bridged.is_none(),
                    "0.40 m wide, {depth_m} m deep trench at x={tx} must NOT be bridged: {bridged:?}"
                );
            }

            let lip_c = snap.grid.world_to_cell(0.3, 0.1).unwrap();
            let lip = snap
                .surfaces
                .iter()
                .find(|n| {
                    n.row == lip_c.0 as i32
                        && n.col == lip_c.1 as i32
                        && (n.z_m as f64 - 0.0).abs() < 0.25
                })
                .expect("left trench bank lip");
            assert_eq!(
                lip.flags & SURFACE_FLAG_FRONTIER,
                0,
                "flat opposite bank across {depth_m} m trench must not trigger uphill_stair/frontier: flags={}",
                lip.flags
            );
            if depth_m >= 0.60 {
                assert!(
                    lip.terrain_cost >= 95,
                    "0.60 m deep trench lip must trigger confirmed_drop, got cost={}",
                    lip.terrain_cost
                );
            }
        }
    }

    // Floating staircase mid-landing with open Floor 1 air beneath the entire slab must still
    // close its 2-cell (0.40 m) grazing-ray shadow cleanly via the slab_over_air invariant.
    #[test]
    fn mls_floating_landing_closes() {
        let mut rolling = RollingExplorationMap::new(32, 32, 0.2, 8.0, 0.10, 1.80, 0.25).unwrap();

        // Scan 1 from Floor 1 below: carves known_free air underneath the floating landing slab
        // (z = 0.70 m, i.e. lz - 1) under both the solid treads and the shadow gap at x in {0.5, 0.7}.
        let mut xyz_f1 = Vec::new();
        for ix in -6i32..=10 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -4i32..=4 {
                let y = (iy as f32 + 0.5) * 0.2;
                xyz_f1.extend_from_slice(&[x, y, 0.0]);
                if (0..=8).contains(&ix) && ix != 2 && ix != 3 {
                    xyz_f1.extend_from_slice(&[x, y, 0.90]);
                }
            }
        }
        // Include a high ceiling hit above the shadow gap so Floor 1 rays carve z = 0.70 m free
        // directly beneath the gap without marking z = 0.90 m occupied.
        for ix in [2i32, 3] {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -4i32..=4 {
                let y = (iy as f32 + 0.5) * 0.2;
                xyz_f1.extend_from_slice(&[x, y, 2.10]);
            }
        }
        let _ = rolling
            .update(&xyz_f1, [0.1, 0.1, 0.45], 0.0, 1_000_000_000)
            .unwrap();
        let _ = rolling
            .update(&xyz_f1, [0.9, 0.1, 0.45], 0.0, 1_500_000_000)
            .unwrap();

        // Scan 2 from upper approach: 2-cell grazing shadow at x in {0.5, 0.7} (ix in {2, 3})
        // where grazing rays carve known_free at z = 0.90 on top of Floor 1's free air at z = 0.70.
        let mut xyz_top = Vec::new();
        for ix in 0i32..=8 {
            if ix == 2 || ix == 3 {
                continue;
            }
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -4i32..=4 {
                let y = (iy as f32 + 0.5) * 0.2;
                xyz_top.extend_from_slice(&[x, y, 0.90]);
            }
        }
        let snap = rolling
            .update(&xyz_top, [-0.3, 0.1, 1.26], 0.9, 2_000_000_000)
            .unwrap();

        let (_, _, origin) = rolling.occ.extract_observed_voxels();
        let res = rolling.occ.config().resolution_m;
        let lz = ((0.90 - origin[2]) / res).floor() as i32;
        for gx in [0.5_f64, 0.7_f64] {
            let gc = snap.grid.world_to_cell(gx, 0.1).unwrap();
            let (lx, ly) = (gc.1 as i32, gc.0 as i32);
            assert!(
                !rolling.occ.is_logical_occupied(lx, ly, lz)
                    && rolling.occ.is_logical_observed(lx, ly, lz),
                "test setup: shadow cell at x={gx} must be known_free at z=0.90"
            );
            assert!(
                !rolling.occ.is_logical_occupied(lx, ly, lz - 1)
                    && rolling.occ.is_logical_observed(lx, ly, lz - 1),
                "test setup: floating shadow cell at x={gx} must have known_free air below at z=0.70"
            );
            let node = snap.surfaces.iter().find(|n| {
                n.row == ly && n.col == lx && (n.z_m as f64 - 0.90).abs() < 0.25
            });
            assert!(
                node.is_some(),
                "floating landing 2-cell grazing shadow over Floor 1 at x={gx} must still close"
            );
            assert!(
                node.unwrap().terrain_cost <= 68,
                "closed floating landing shadow must stay passable, got cost={}",
                node.unwrap().terrain_cost
            );
        }
    }

    // Codex R2 P1-F: 0.40 m wide x 0.60 m deep trench (k=1, k=2 confirmed free) with a raised
    // opposite bank at k=3 (+0.20 m / lz+1, or +0.40 m / lz+2) must trigger confirmed_drop
    // (risk >= 95, NOT FRONTIER) instead of letting uphill_stair override the trench drop.
    #[test]
    fn mls_trench_raised_bank_drop() {
        for opp_z in [0.20_f32, 0.40_f32] {
            let mut rolling =
                RollingExplorationMap::new(32, 32, 0.2, 8.0, 0.10, 1.80, 0.25).unwrap();
            let mut xyz = Vec::new();
            for ix in -8i32..=10 {
                let x = (ix as f32 + 0.5) * 0.2;
                let z = if ix == 2 || ix == 3 {
                    -0.60
                } else if ix >= 4 {
                    opp_z
                } else {
                    0.0
                };
                for iy in -4i32..=4 {
                    let y = (iy as f32 + 0.5) * 0.2;
                    xyz.extend_from_slice(&[x, y, z]);
                }
            }
            let snap = rolling
                .update(&xyz, [0.1, 0.1, 0.65], 0.0, 1_000_000_000)
                .unwrap();

            // Verify setup: k=1 and k=2 have confirmed free rays in the trench and k=3 is raised.
            let (_, _, origin) = rolling.occ.extract_observed_voxels();
            let res = rolling.occ.config().resolution_m;
            let lz = ((0.0 - origin[2]) / res).floor() as i32;
            let lip_c = snap.grid.world_to_cell(0.3, 0.1).unwrap();
            let (lx, ly) = (lip_c.1 as i32, lip_c.0 as i32);
            let k3_dz = ((opp_z as f64) / res).round() as i32;
            assert!(
                rolling.occ.is_logical_occupied(lx + 3, ly, lz + k3_dz),
                "test setup: opposite bank at k=3 must be occupied at lz+{k3_dz}"
            );
            assert!(
                rolling.occ.is_logical_observed(lx + 1, ly, lz)
                    && !rolling.occ.is_logical_occupied(lx + 1, ly, lz)
                    && rolling.occ.is_logical_observed(lx + 1, ly, lz - 1)
                    && !rolling.occ.is_logical_occupied(lx + 1, ly, lz - 1),
                "test setup: k=1 trench column must be confirmed free at lz and lz-1"
            );

            for tx in [0.5_f64, 0.7_f64] {
                let tc = snap.grid.world_to_cell(tx, 0.1).unwrap();
                let bridged = snap.surfaces.iter().find(|n| {
                    n.row == tc.0 as i32
                        && n.col == tc.1 as i32
                        && (n.z_m as f64 - 0.0).abs() < 0.25
                });
                assert!(
                    bridged.is_none(),
                    "trench at x={tx} (opp_z={opp_z}) must not be bridged: {bridged:?}"
                );
            }

            let lip = snap
                .surfaces
                .iter()
                .find(|n| n.row == ly && n.col == lx && (n.z_m as f64 - 0.0).abs() < 0.25)
                .expect("left trench bank lip");
            assert!(
                lip.terrain_cost >= 95,
                "raised opposite bank (+{opp_z} m at k=3) must not override confirmed_drop: cost={}",
                lip.terrain_cost
            );
            assert_eq!(
                lip.flags & SURFACE_FLAG_FRONTIER,
                0,
                "confirmed trench drop with raised bank must not emit FRONTIER: flags={}",
                lip.flags
            );
        }
    }
}
