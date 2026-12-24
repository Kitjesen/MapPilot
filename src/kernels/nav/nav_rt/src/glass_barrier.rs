//! Minimal online 3D glass barrier tracker (~250 LOC core).
//!
//! Combines two physically grounded, low-false-positive glass signals into a
//! non-destructive 3D obstacle point overlay (applied after `LocalSurfaceClassifier`
//! so oblique penetrating LiDAR rays never erase confirmed glass):
//! 1. Camera 2D glass box (`rt/perception/glass_observation`) anchored to real
//!    left/right LiDAR jamb clusters with behind-plane laser transmission proof.
//! 2. Optional in-place Mid-360 narrow specular-peak + behind-transmission lock-in
//!    (strictly local <= 0.25 m half-bar; zero multi-meter extrapolation, zero
//!    floor-rail door guessing, zero proprioceptive slip walls).

use std::f64::consts::PI;

use serde_json::Value;

use crate::depth_supplement::{transform_from_xyz_rpy, DepthIntrinsics};
use crate::traversability::RigidTransform;

pub const DEFAULT_SPEC_INTENSITY_MIN: f32 = 155.0;

const N_BINS: usize = 180;
const MAX_SEGMENTS: usize = 16;
const MAX_OVERLAY_POINTS: usize = 512;
const CONFIRM_HITS: u8 = 2;
const MIN_CONFIRM_DT_S: f64 = 0.08;
const CAMERA_TTL_S: f64 = 15.0;
const SPECULAR_TTL_S: f64 = 10.0;
const PENDING_TTL_S: f64 = 2.0;

#[derive(Clone, Debug)]
struct GlassSegment {
    p0: [f64; 2],
    p1: [f64; 2],
    ground_z: f64,
    hits: u8,
    last_confirm_s: f64,
    expires_s: f64,
    is_camera: bool,
}

impl GlassSegment {
    fn confirmed(&self) -> bool {
        self.hits >= CONFIRM_HITS
    }

    fn matches(&self, a: [f64; 2], b: [f64; 2], tol_m: f64) -> bool {
        let d_same = dist2(self.p0, a).max(dist2(self.p1, b));
        let d_flip = dist2(self.p0, b).max(dist2(self.p1, a));
        d_same.min(d_flip) <= tol_m * tol_m
    }

    fn walked_through(&self, robot_xy: [f64; 2]) -> bool {
        let (dx, dy) = (self.p1[0] - self.p0[0], self.p1[1] - self.p0[1]);
        let len2 = dx * dx + dy * dy;
        if len2 < 1e-6 {
            return dist2(self.p0, robot_xy) <= 0.28 * 0.28;
        }
        let t = ((robot_xy[0] - self.p0[0]) * dx + (robot_xy[1] - self.p0[1]) * dy) / len2;
        if !(0.10..=0.90).contains(&t) {
            return false;
        }
        let px = self.p0[0] + t * dx;
        let py = self.p0[1] + t * dy;
        let clear_r = if len2 <= 0.60 * 0.60 { 0.28 } else { 0.22 };
        dist2([px, py], robot_xy) <= clear_r * clear_r
    }
}

#[derive(Clone, Copy, Default)]
struct AzBin {
    spec_cnt: u16,
    spec_sum_x: f64,
    spec_sum_y: f64,
    spec_min_r: f64,
    max_r: f64,
}

/// Synchronous, zero-thread online glass barrier tracker.
pub struct GlassBarrierTracker {
    camera_to_body: [f64; 6],
    spec_intensity_min: f32,
    segments: Vec<GlassSegment>,
    cached_scan: Vec<[f32; 3]>,
    cached_ground_z: f64,
    cached_scan_s: f64,
    overlay_pts: Vec<[f64; 3]>,
    overlay_dirty: bool,
    rev: u64,
}

impl GlassBarrierTracker {
    pub fn new(camera_to_body: [f64; 6], spec_intensity_min: f32) -> Self {
        Self {
            camera_to_body,
            spec_intensity_min,
            segments: Vec::new(),
            cached_scan: Vec::new(),
            cached_ground_z: 0.0,
            cached_scan_s: f64::NEG_INFINITY,
            overlay_pts: Vec::new(),
            overlay_dirty: false,
            rev: 0,
        }
    }

    pub fn clear(&mut self) {
        if !self.segments.is_empty() || !self.overlay_pts.is_empty() {
            self.rev = self.rev.wrapping_add(1);
        }
        self.segments.clear();
        self.cached_scan.clear();
        self.cached_scan_s = f64::NEG_INFINITY;
        self.overlay_pts.clear();
        self.overlay_dirty = false;
    }

    pub fn revision(&self) -> u64 {
        self.rev
    }

    pub fn confirmed_count(&self) -> usize {
        self.segments.iter().filter(|s| s.confirmed()).count()
    }

    /// Cache torso-height LiDAR points for camera-jamb anchoring and optionally
    /// lock in narrow in-place Mid-360 specular + behind-transmission hits.
    pub fn ingest_lidar_scan(
        &mut self,
        sensor_origin: [f64; 3],
        ground_z: f64,
        xyzh: &[f32],
        intensities: &[f32],
        mono_s: f64,
    ) {
        let n_pts = xyzh.len() / 4;
        self.cached_scan.clear();
        self.cached_ground_z = ground_z;
        self.cached_scan_s = mono_s;

        let z_lo = (ground_z + 0.18) as f32;
        let z_hi = (ground_z + 1.80) as f32;
        let run_spec = self.spec_intensity_min > 0.0 && intensities.len() == n_pts;
        let mut bins = [AzBin {
            spec_min_r: f64::INFINITY,
            ..AzBin::default()
        }; N_BINS];

        for i in 0..n_pts {
            let wx = xyzh[i * 4];
            let wy = xyzh[i * 4 + 1];
            let wz = xyzh[i * 4 + 2];
            if wz < z_lo || wz > z_hi {
                continue;
            }
            let dx = wx as f64 - sensor_origin[0];
            let dy = wy as f64 - sensor_origin[1];
            let r2 = dx * dx + dy * dy;
            if !(0.30 * 0.30..=5.5 * 5.5).contains(&r2) {
                continue;
            }
            self.cached_scan.push([wx, wy, wz]);

            if run_spec && wz <= (ground_z + 1.60) as f32 {
                let r = r2.sqrt();
                let mut ang = dy.atan2(dx);
                if ang < 0.0 {
                    ang += 2.0 * PI;
                }
                let bi = ((ang * (N_BINS as f64 / (2.0 * PI))) as usize).min(N_BINS - 1);
                let b = &mut bins[bi];
                if r > b.max_r {
                    b.max_r = r;
                }
                if r <= 4.20 && intensities[i] >= self.spec_intensity_min {
                    b.spec_cnt = b.spec_cnt.saturating_add(1);
                    b.spec_sum_x += wx as f64;
                    b.spec_sum_y += wy as f64;
                    if r < b.spec_min_r {
                        b.spec_min_r = r;
                    }
                }
            }
        }

        if run_spec {
            self.extract_inplace_specular(&bins, sensor_origin, ground_z, mono_s);
        }
    }

    /// Ingest a `glass_observation_v1` JSON payload from `rt/perception/glass_observation`.
    /// Anchors each 2D glass box to real left/right LiDAR jamb clusters and requires
    /// interior LiDAR points behind the plane before confirming a barrier segment.
    pub fn ingest_camera_observation_json(
        &mut self,
        payload: &[u8],
        fallback_intr: Option<DepthIntrinsics>,
        map_body: RigidTransform,
        mono_s: f64,
    ) -> usize {
        if self.cached_scan.is_empty() || (mono_s - self.cached_scan_s).abs() > 1.0 {
            return 0;
        }
        let Ok(root) = serde_json::from_slice::<Value>(payload) else {
            return 0;
        };
        let Some(instances) = root.get("instances").and_then(Value::as_array) else {
            return 0;
        };
        if instances.is_empty() {
            return 0;
        }
        let img_w = root.get("image_w").and_then(Value::as_f64).unwrap_or(0.0);
        let img_h = root.get("image_h").and_then(Value::as_f64).unwrap_or(0.0);
        let Some(intr) = parse_intrinsics(root.get("intrinsics"), fallback_intr, img_w, img_h)
        else {
            return 0;
        };

        let body_from_cam = transform_from_xyz_rpy(self.camera_to_body);
        let map_from_cam = map_body.compose(&body_from_cam);
        let cam_from_map = map_from_cam.inverse();
        let cam_xy = [map_from_cam.tx, map_from_cam.ty];

        // Project torso-height LiDAR points once for all instances in this frame.
        let mut proj: Vec<(f64, f64, [f64; 2])> = Vec::with_capacity(self.cached_scan.len().min(2048));
        for &[wx, wy, wz] in &self.cached_scan {
            let cp = cam_from_map.transform_point([wx as f64, wy as f64, wz as f64]);
            if cp[2] < 0.30 || cp[2] > 5.0 {
                continue;
            }
            let u = intr.fx * (cp[0] / cp[2]) + intr.cx;
            let v = intr.fy * (cp[1] / cp[2]) + intr.cy;
            if u >= -40.0 && u <= intr.width as f64 + 40.0 && v >= 0.0 && v <= intr.height as f64 {
                proj.push((u, v, [wx as f64, wy as f64]));
            }
        }
        if proj.len() < 9 {
            return 0;
        }

        let mut matched = 0usize;
        for inst in instances.iter().take(16) {
            let conf = inst.get("confidence").and_then(Value::as_f64).unwrap_or(0.0);
            if !conf.is_finite() || conf < 0.45 {
                continue;
            }
            let Some(bb) = inst.get("bbox").and_then(Value::as_array) else {
                continue;
            };
            if bb.len() != 4 {
                continue;
            }
            let (Some(u0), Some(v0), Some(u1), Some(v1)) = (
                bb[0].as_f64(),
                bb[1].as_f64(),
                bb[2].as_f64(),
                bb[3].as_f64(),
            ) else {
                continue;
            };
            let (bw, bh) = (u1 - u0, v1 - v0);
            if bw < 24.0 || bh < 24.0 {
                continue;
            }
            let margin_u = (0.08 * bw).clamp(12.0, 36.0);
            let mut left_pts = Vec::new();
            let mut right_pts = Vec::new();
            let mut inner_pts = Vec::new();
            for &(u, v, xy) in &proj {
                if v < v0 || v > v1 {
                    continue;
                }
                if (u - u0).abs() <= margin_u {
                    left_pts.push(xy);
                } else if (u - u1).abs() <= margin_u {
                    right_pts.push(xy);
                } else if u >= u0 + 0.22 * bw
                    && u <= u1 - 0.22 * bw
                    && v >= v0 + 0.15 * bh
                    && v <= v1 - 0.15 * bh
                {
                    inner_pts.push(xy);
                }
            }
            if left_pts.len() < 3 || right_pts.len() < 3 || inner_pts.len() < 3 {
                continue;
            }
            let p0 = median_xy(&mut left_pts);
            let p1 = median_xy(&mut right_pts);
            let span = (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
            if !(0.35..=4.50).contains(&span) {
                continue;
            }
            let mid = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])];
            let (mut nx, mut ny) = (-(p1[1] - p0[1]) / span, (p1[0] - p0[0]) / span);
            if (mid[0] - cam_xy[0]) * nx + (mid[1] - cam_xy[1]) * ny < 0.0 {
                nx = -nx;
                ny = -ny;
            }
            let mut behind = 0usize;
            let mut on_plane = 0usize;
            for &[ix, iy] in &inner_pts {
                let sd = (ix - mid[0]) * nx + (iy - mid[1]) * ny;
                if sd >= 0.35 {
                    behind += 1;
                } else if sd.abs() < 0.18 {
                    on_plane += 1;
                }
            }
            // Reject opaque walls/posters where returns sit on the plane instead of penetrating.
            if behind < 3 || behind <= on_plane {
                continue;
            }
            self.record_segment(p0, p1, self.cached_ground_z, mono_s, true);
            matched += 1;
        }
        matched
    }

    /// Expire old segments and immediately clear any segment the robot physically walked through.
    pub fn prune_and_walk_clear(&mut self, robot_xy: [f64; 2], mono_s: f64) {
        let before_confirmed = self.confirmed_count();
        self.segments
            .retain(|s| mono_s <= s.expires_s && !s.walked_through(robot_xy));
        if self.confirmed_count() != before_confirmed {
            self.overlay_dirty = true;
            self.rev = self.rev.wrapping_add(1);
        }
    }

    /// Return confirmed 3D glass barrier points for non-destructive bitmap overlay.
    pub fn overlay_points(&mut self, res_m: f64) -> &[[f64; 3]] {
        if !self.overlay_dirty {
            return &self.overlay_pts;
        }
        self.overlay_pts.clear();
        self.overlay_dirty = false;
        let step_xy = res_m.clamp(0.05, 0.12);
        let step_z = res_m.clamp(0.08, 0.15);
        for seg in &self.segments {
            if !seg.confirmed() {
                continue;
            }
            let (dx, dy) = (seg.p1[0] - seg.p0[0], seg.p1[1] - seg.p0[1]);
            let len = dx.hypot(dy);
            let n_xy = ((len / step_xy).ceil() as usize).max(1);
            let z0 = seg.ground_z + 0.16;
            let z1 = seg.ground_z + 1.16;
            let n_z = (((z1 - z0) / step_z).ceil() as usize).max(1);
            for ix in 0..=n_xy {
                let t = (ix as f64) / (n_xy as f64);
                let x = seg.p0[0] + t * dx;
                let y = seg.p0[1] + t * dy;
                for iz in 0..=n_z {
                    if self.overlay_pts.len() >= MAX_OVERLAY_POINTS {
                        return &self.overlay_pts;
                    }
                    let z = z0 + (iz as f64) * step_z;
                    self.overlay_pts.push([x, y, z.min(z1)]);
                }
            }
        }
        &self.overlay_pts
    }

    fn extract_inplace_specular(
        &mut self,
        bins: &[AzBin; N_BINS],
        sensor_origin: [f64; 3],
        ground_z: f64,
        mono_s: f64,
    ) {
        let mut visited = [false; N_BINS];
        for start in 0..N_BINS {
            if visited[start] || bins[start].spec_cnt == 0 {
                continue;
            }
            // Walk backward to find true run start across wrap-around.
            let mut s = start;
            let mut guard = 0usize;
            while bins[(s + N_BINS - 1) % N_BINS].spec_cnt > 0 && guard < N_BINS {
                s = (s + N_BINS - 1) % N_BINS;
                guard += 1;
            }
            if guard >= N_BINS {
                return;
            }
            let mut width = 0usize;
            let mut total_cnt = 0u32;
            let mut sum_x = 0.0;
            let mut sum_y = 0.0;
            let mut min_r = f64::INFINITY;
            let mut cur = s;
            while bins[cur].spec_cnt > 0 && width < N_BINS {
                visited[cur] = true;
                let b = bins[cur];
                total_cnt += b.spec_cnt as u32;
                sum_x += b.spec_sum_x;
                sum_y += b.spec_sum_y;
                min_r = min_r.min(b.spec_min_r);
                cur = (cur + 1) % N_BINS;
                width += 1;
            }
            // Narrow normal-incidence Fresnel hotspot only (<= 10 deg); reject bright walls.
            if total_cnt < 3 || width > 5 || !min_r.is_finite() {
                continue;
            }
            // Require >= 2 bins in hotspot +/- 1 halo with returns strictly behind the hotspot
            // by >= 0.40 m (laser penetrated transparent glass; rejects solid metal poles/signs).
            let mut behind_bins = 0usize;
            let halo_start = (s + N_BINS - 1) % N_BINS;
            for k in 0..(width + 2) {
                let bi = (halo_start + k) % N_BINS;
                if bins[bi].max_r >= min_r + 0.40 {
                    behind_bins += 1;
                }
            }
            if behind_bins < 2 {
                continue;
            }
            let cx = sum_x / (total_cnt as f64);
            let cy = sum_y / (total_cnt as f64);
            let (rx, ry) = (cx - sensor_origin[0], cy - sensor_origin[1]);
            let rn = rx.hypot(ry).max(1e-6);
            let (tx, ty) = (-ry / rn, rx / rn);
            // In-place only: tiny <= 0.25 m half-bar centered on the measured hotspot.
            let half = (0.5 * (width as f64) * (2.0 * PI / N_BINS as f64) * rn).clamp(0.12, 0.25);
            let p0 = [cx - tx * half, cy - ty * half];
            let p1 = [cx + tx * half, cy + ty * half];
            self.record_segment(p0, p1, ground_z, mono_s, false);
        }
    }

    fn record_segment(
        &mut self,
        p0: [f64; 2],
        p1: [f64; 2],
        ground_z: f64,
        mono_s: f64,
        is_camera: bool,
    ) {
        let ttl = if is_camera { CAMERA_TTL_S } else { SPECULAR_TTL_S };
        let tol = if is_camera { 0.40 } else { 0.30 };
        for seg in &mut self.segments {
            if seg.is_camera == is_camera && seg.matches(p0, p1, tol) {
                let was_confirmed = seg.confirmed();
                if mono_s - seg.last_confirm_s >= MIN_CONFIRM_DT_S {
                    seg.hits = seg.hits.saturating_add(1);
                    seg.last_confirm_s = mono_s;
                }
                if seg.confirmed() {
                    seg.p0 = [0.5 * (seg.p0[0] + p0[0]), 0.5 * (seg.p0[1] + p0[1])];
                    seg.p1 = [0.5 * (seg.p1[0] + p1[0]), 0.5 * (seg.p1[1] + p1[1])];
                    seg.ground_z = ground_z;
                    seg.expires_s = mono_s + ttl;
                    if !was_confirmed || is_camera {
                        self.overlay_dirty = true;
                        self.rev = self.rev.wrapping_add(1);
                    }
                } else {
                    seg.expires_s = mono_s + PENDING_TTL_S;
                }
                return;
            }
        }
        if self.segments.len() >= MAX_SEGMENTS {
            if let Some((idx, _)) = self
                .segments
                .iter()
                .enumerate()
                .min_by(|a, b| a.1.expires_s.total_cmp(&b.1.expires_s))
            {
                self.segments.swap_remove(idx);
            }
        }
        self.segments.push(GlassSegment {
            p0,
            p1,
            ground_z,
            hits: 1,
            last_confirm_s: mono_s,
            expires_s: mono_s + PENDING_TTL_S,
            is_camera,
        });
    }
}

fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (a[0] - b[0], a[1] - b[1]);
    dx * dx + dy * dy
}

fn median_xy(pts: &mut [[f64; 2]]) -> [f64; 2] {
    let mid = pts.len() / 2;
    let mut xs: Vec<f64> = pts.iter().map(|p| p[0]).collect();
    let mut ys: Vec<f64> = pts.iter().map(|p| p[1]).collect();
    xs.sort_by(f64::total_cmp);
    ys.sort_by(f64::total_cmp);
    [xs[mid], ys[mid]]
}

fn parse_intrinsics(
    wire: Option<&Value>,
    fallback: Option<DepthIntrinsics>,
    img_w: f64,
    img_h: f64,
) -> Option<DepthIntrinsics> {
    let mut intr = if let Some(obj) = wire {
        let fx = obj.get("fx").and_then(Value::as_f64)?;
        let fy = obj.get("fy").and_then(Value::as_f64)?;
        let cx = obj.get("cx").and_then(Value::as_f64)?;
        let cy = obj.get("cy").and_then(Value::as_f64)?;
        let w = obj.get("width").and_then(Value::as_u64).unwrap_or(img_w as u64) as u32;
        let h = obj.get("height").and_then(Value::as_u64).unwrap_or(img_h as u64) as u32;
        DepthIntrinsics {
            width: w,
            height: h,
            fx,
            fy,
            cx,
            cy,
            depth_scale: 0.001,
        }
    } else {
        fallback?
    };
    if !intr.is_valid() {
        return None;
    }
    if img_w >= 3.0
        && img_h >= 3.0
        && ((intr.width as f64 - img_w).abs() > 1.0 || (intr.height as f64 - img_h).abs() > 1.0)
    {
        let sx = img_w / (intr.width as f64);
        let sy = img_h / (intr.height as f64);
        intr.fx *= sx;
        intr.cx *= sx;
        intr.fy *= sy;
        intr.cy *= sy;
        intr.width = img_w.round() as u32;
        intr.height = img_h.round() as u32;
    }
    Some(intr)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn cam_cfg() -> [f64; 6] {
        [0.20, 0.0, 0.10, -FRAC_PI_2, 0.0, -FRAC_PI_2]
    }

    fn identity_pose() -> RigidTransform {
        RigidTransform {
            tx: 0.0,
            ty: 0.0,
            tz: 0.40,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 1.0,
        }
    }

    fn make_glass_json(u0: f64, v0: f64, u1: f64, v1: f64) -> Vec<u8> {
        format!(
            r#"{{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":480,"intrinsics":{{"width":640,"height":480,"fx":500.0,"fy":500.0,"cx":320.0,"cy":240.0}},"instances":[{{"id":1,"label":"glass_wall","confidence":0.85,"bbox":[{u0},{v0},{u1},{v1}]}}]}}"#
        )
        .into_bytes()
    }

    // Camera glass box + LiDAR jambs + behind-plane laser returns confirms a barrier;
    // solid opaque walls are rejected, and walking through clears the barrier.
    #[test]
    fn camera_jamb_confirms_glass_rejects_wall_and_clears_on_walkthrough() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), 0.0);
        let mut xyzh = Vec::new();
        // Glass wall at x = 2.2 m (cam z = 2.0 m), jambs at y = +0.6 m (u=170) and y = -0.6 m (u=470).
        for iz in 0..6 {
            let z = 0.30 + iz as f32 * 0.15;
            xyzh.extend_from_slice(&[2.20, 0.60, z, z]);
            xyzh.extend_from_slice(&[2.20, -0.60, z, z]);
            // Background wall behind glass at x = 4.2 m (penetrating rays).
            xyzh.extend_from_slice(&[4.20, 0.0, z, z]);
            xyzh.extend_from_slice(&[4.20, 0.20, z, z]);
            xyzh.extend_from_slice(&[4.20, -0.20, z, z]);
        }
        let payload = make_glass_json(170.0, 80.0, 470.0, 400.0);
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
        assert_eq!(tracker.ingest_camera_observation_json(&payload, None, identity_pose(), 1.0), 1);
        assert_eq!(tracker.confirmed_count(), 0, "single frame must remain pending");
        assert_eq!(tracker.ingest_camera_observation_json(&payload, None, identity_pose(), 1.2), 1);
        assert_eq!(tracker.confirmed_count(), 1, "2nd frame confirms camera glass segment");
        let pts = tracker.overlay_points(0.08);
        assert!(!pts.is_empty());
        assert!(pts.iter().all(|p| (p[0] - 2.20).abs() < 0.05 && p[1].abs() <= 0.65));

        // Robot walking physically through the doorway auto-clears the segment.
        tracker.prune_and_walk_clear([2.20, 0.0], 1.5);
        assert_eq!(tracker.confirmed_count(), 0);
        assert!(tracker.overlay_points(0.08).is_empty());

        // Solid opaque wall at x = 2.2 m (no behind-plane points) must be rejected.
        let mut wall_xyzh = Vec::new();
        for iz in 0..6 {
            let z = 0.30 + iz as f32 * 0.15;
            for iy in -6..=6 {
                wall_xyzh.extend_from_slice(&[2.20, iy as f32 * 0.10, z, z]);
            }
        }
        tracker.ingest_lidar_scan([0.2, 0.0, 0.45], 0.0, &wall_xyzh, &[], 2.0);
        assert_eq!(tracker.ingest_camera_observation_json(&payload, None, identity_pose(), 2.0), 0);
        assert_eq!(tracker.confirmed_count(), 0);
    }

    // In-place Mid-360 narrow specular hotspot + behind transmission locks a <= 0.5 m bar;
    // solid metal reflectors (no behind returns) and wide glossy walls are rejected.
    #[test]
    fn specular_inplace_requires_transmission_and_never_extrapolates() {
        let mut tracker = GlassBarrierTracker::new(cam_cfg(), DEFAULT_SPEC_INTENSITY_MIN);
        let mut xyzh = Vec::new();
        let mut inten = Vec::new();
        // Narrow specular hotspot at x = 2.0 m, y in [-0.08, 0.08] + behind returns at x = 4.0 m.
        for iz in 0..4 {
            let z = 0.40 + iz as f32 * 0.12;
            for &y in &[-0.06_f32, 0.0, 0.06] {
                xyzh.extend_from_slice(&[2.0, y, z, z]);
                inten.push(210.0);
                xyzh.extend_from_slice(&[4.0, y, z, z]);
                inten.push(40.0);
            }
        }
        tracker.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.0);
        assert_eq!(tracker.confirmed_count(), 0);
        tracker.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &xyzh, &inten, 1.2);
        assert_eq!(tracker.confirmed_count(), 1);
        let pts = tracker.overlay_points(0.08);
        assert!(!pts.is_empty());
        assert!(
            pts.iter().all(|p| p[1].abs() <= 0.26 && (p[0] - 2.0).abs() < 0.05),
            "in-place specular barrier must stay strictly local (<= 0.25 m half-bar)"
        );

        // Solid reflector pole (no behind-plane returns) must never trigger.
        let mut solid = GlassBarrierTracker::new(cam_cfg(), DEFAULT_SPEC_INTENSITY_MIN);
        let mut s_xyzh = Vec::new();
        let mut s_int = Vec::new();
        for iz in 0..4 {
            let z = 0.40 + iz as f32 * 0.12;
            for &y in &[-0.06_f32, 0.0, 0.06] {
                s_xyzh.extend_from_slice(&[2.0, y, z, z]);
                s_int.push(240.0);
            }
        }
        solid.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &s_xyzh, &s_int, 1.0);
        solid.ingest_lidar_scan([0.0, 0.0, 0.45], 0.0, &s_xyzh, &s_int, 1.2);
        assert_eq!(solid.confirmed_count(), 0, "solid reflector without transmission must not fire");
    }
}
