//! Pure-Rust geometric core of GlassGuard (arXiv:2610.02110, 2026):
//! Verified depth-free 3D glass plane mapping from 2D camera glass masks + 3D LiDAR.
//!
//! Design invariants (never trust monocular/RGB-D depth on transparent glass):
//! 1. Metric 3D plane hypotheses are derived solely from vertical LiDAR frame/jamb
//!    clusters aligned with the left/right edges of a 2D glass mask (never from
//!    hallucinated depth inside the pane).
//! 2. Depth-free 2D projective verification enforces horizontal IoU >= 0.72 between the
//!    reprojected 3D segment and the 2D mask, while LiDAR interior rays must confirm
//!    transparency (penetration behind the plane or zero-return AR dropout, never a
//!    dense opaque wall on or in front of the plane).
//! 3. Multi-view consolidation (>= 2 views) and trajectory/floor-conflict pruning prevent
//!    free-space contamination across open corridors and adjacent narrow doorways.

/// Pinhole camera intrinsics and rigid base-link mount (optical Z forward, X right, Y down).
#[derive(Clone, Copy, Debug)]
pub struct CameraModel2d {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub width: f64,
    pub height: f64,
    /// Camera origin in robot base frame `[x, y, z]` (meters).
    pub mount_xyz: [f64; 3],
    /// Camera yaw offset relative to robot base `+X` (radians).
    pub mount_yaw: f64,
}

impl Default for CameraModel2d {
    fn default() -> Self {
        Self {
            fx: 520.0,
            fy: 520.0,
            cx: 320.0,
            cy: 240.0,
            width: 640.0,
            height: 480.0,
            mount_xyz: [0.22, 0.0, 0.12],
            mount_yaw: 0.0,
        }
    }
}

impl CameraModel2d {
    /// Project a world-frame 3D point into `(u, v, z_cam)` given robot base pose.
    #[inline]
    pub fn project_world(
        &self,
        pt: [f64; 3],
        robot_pos: [f64; 3],
        robot_yaw: f64,
    ) -> Option<(f64, f64, f64)> {
        let (sy, cy) = robot_yaw.sin_cos();
        let cam_wx = robot_pos[0] + self.mount_xyz[0] * cy - self.mount_xyz[1] * sy;
        let cam_wy = robot_pos[1] + self.mount_xyz[0] * sy + self.mount_xyz[1] * cy;
        let cam_wz = robot_pos[2] + self.mount_xyz[2];
        let dx = pt[0] - cam_wx;
        let dy = pt[1] - cam_wy;
        let dz = pt[2] - cam_wz;
        let (csy, ccy) = (robot_yaw + self.mount_yaw).sin_cos();
        let fwd = dx * ccy + dy * csy;
        if fwd <= 0.20 {
            return None;
        }
        let left = -dx * csy + dy * ccy;
        let u = self.cx - self.fx * (left / fwd);
        let v = self.cy - self.fy * (dz / fwd);
        if !u.is_finite() || !v.is_finite() {
            return None;
        }
        Some((u, v, fwd))
    }
}

/// 2D glass instance bounding box from any upstream camera segmenter (e.g. Slim SAM3).
#[derive(Clone, Copy, Debug)]
pub struct GlassMask2d {
    pub u_min: f64,
    pub u_max: f64,
    pub v_min: f64,
    pub v_max: f64,
    pub confidence: f32,
}

#[derive(Clone, Copy)]
struct ProjectedLidar {
    wx: f64,
    wy: f64,
    wz: f64,
    u: f64,
    v: f64,
    z_cam: f64,
}

struct TrackedGlassPlane {
    p0: [f64; 2],
    p1: [f64; 2],
    /// Unit tangent from `p0` to `p1`.
    tx: f64,
    ty: f64,
    len_m: f64,
    ground_z: f64,
    obs_count: u32,
    confirmed: bool,
    last_obs_s: f64,
    expires_s: f64,
    points: Vec<[f64; 3]>,
}

/// Verified multi-view depth-free 3D glass plane detector (`GlassGuard`, arXiv:2610.02110).
pub struct GlassGuardDetector {
    enabled: bool,
    planes: Vec<TrackedGlassPlane>,
    flat_points: Vec<[f64; 3]>,
    confirmed_total: u64,
    rev: u64,
    proj_scratch: Vec<ProjectedLidar>,
}

impl Default for GlassGuardDetector {
    fn default() -> Self {
        Self {
            enabled: true,
            planes: Vec::new(),
            flat_points: Vec::new(),
            confirmed_total: 0,
            rev: 0,
            proj_scratch: Vec::with_capacity(512),
        }
    }
}

impl GlassGuardDetector {
    const MIN_CONFIDENCE: f32 = 0.45;
    const MIN_MASK_W_PX: f64 = 24.0;
    const MIN_MASK_H_PX: f64 = 20.0;
    const MIN_RANGE_M: f64 = 0.35;
    const MAX_ANCHOR_RANGE_M: f64 = 4.60;
    const MAX_PROJ_RANGE_M: f64 = 8.50;
    const MIN_SPAN_M: f64 = 0.35;
    const MAX_SPAN_M: f64 = 7.50;
    const MIN_PROJECTIVE_IOU: f64 = 0.72;
    const MIN_ANCHOR_Z_SPAN_M: f64 = 0.18;
    const MIN_CONFIRM_OBS: u32 = 2;
    const MIN_VIEW_GAP_S: f64 = 0.08;
    const TENTATIVE_TTL_S: f64 = 1.5;
    const CONFIRMED_TTL_S: f64 = 25.0;
    const MAX_PLANES: usize = 12;

    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
        if !enabled {
            self.clear();
        }
    }

    pub fn clear(&mut self) {
        if !self.planes.is_empty() || !self.flat_points.is_empty() {
            self.planes.clear();
            self.flat_points.clear();
            self.rev = self.rev.wrapping_add(1);
        }
    }

    #[inline]
    pub fn points(&self) -> &[[f64; 3]] {
        &self.flat_points
    }

    #[inline]
    pub fn rev(&self) -> u64 {
        self.rev
    }

    #[inline]
    pub fn active_plane_count(&self) -> usize {
        self.planes.iter().filter(|p| p.confirmed).count()
    }

    #[inline]
    pub fn confirmed_total(&self) -> u64 {
        self.confirmed_total
    }

    /// Ingest 2D camera glass masks together with a world-frame LiDAR scan (`xyzh` stride 4 or
    /// `xyz` stride 3). Returns `true` if the confirmed 3D glass overlay changed.
    #[allow(clippy::too_many_arguments)]
    pub fn ingest_masks_and_scan(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        ground_z: f64,
        camera: &CameraModel2d,
        masks: &[GlassMask2d],
        scan_points: &[f32],
        point_stride: usize,
        mono_s: f64,
    ) -> bool {
        if !self.enabled
            || !mono_s.is_finite()
            || !robot_pos[0].is_finite()
            || !robot_pos[1].is_finite()
            || !robot_yaw.is_finite()
            || point_stride < 3
        {
            return false;
        }

        let mut changed = self.prune_expired_and_traversed(robot_pos, mono_s);
        if masks.is_empty() || scan_points.len() < point_stride {
            if changed {
                self.rebuild_flat();
                self.rev = self.rev.wrapping_add(1);
            }
            return changed;
        }

        // 1. Project architectural-band LiDAR returns into camera image once per frame.
        self.proj_scratch.clear();
        let z_lo = ground_z + 0.16;
        let z_hi = ground_z + 1.85;
        for chunk in scan_points.chunks_exact(point_stride) {
            let wx = chunk[0] as f64;
            let wy = chunk[1] as f64;
            let wz = chunk[2] as f64;
            if !(wx.is_finite() && wy.is_finite() && wz.is_finite()) || wz < z_lo || wz > z_hi {
                continue;
            }
            let Some((u, v, z_cam)) = camera.project_world([wx, wy, wz], robot_pos, robot_yaw)
            else {
                continue;
            };
            if z_cam < Self::MIN_RANGE_M
                || z_cam > Self::MAX_PROJ_RANGE_M
                || u < -40.0
                || u > camera.width + 40.0
                || v < -40.0
                || v > camera.height + 40.0
            {
                continue;
            }
            self.proj_scratch.push(ProjectedLidar {
                wx,
                wy,
                wz,
                u,
                v,
                z_cam,
            });
        }

        if self.proj_scratch.is_empty() {
            if changed {
                self.rebuild_flat();
                self.rev = self.rev.wrapping_add(1);
            }
            return changed;
        }

        // 2. For each 2D glass mask, derive a depth-free 3D plane hypothesis from LiDAR vertical
        //    frame/jamb clusters and run 2D projective + penetration consistency verification.
        let mut accepted: Vec<([f64; 2], [f64; 2])> = Vec::new();
        for mask in masks {
            if !mask.confidence.is_finite() || mask.confidence < Self::MIN_CONFIDENCE {
                continue;
            }
            let u0 = mask.u_min.min(mask.u_max).clamp(0.0, camera.width);
            let u1 = mask.u_min.max(mask.u_max).clamp(0.0, camera.width);
            let v0 = mask.v_min.min(mask.v_max).clamp(0.0, camera.height);
            let v1 = mask.v_min.max(mask.v_max).clamp(0.0, camera.height);
            let mw = u1 - u0;
            let mh = v1 - v0;
            if mw < Self::MIN_MASK_W_PX || mh < Self::MIN_MASK_H_PX {
                continue;
            }
            let border_px = (0.11 * mw).clamp(10.0, 34.0);
            let Some(p_left) = self.extract_edge_anchor(u0, border_px, v0 - 12.0, v1 + 12.0) else {
                continue;
            };
            let Some(p_right) = self.extract_edge_anchor(u1, border_px, v0 - 12.0, v1 + 12.0)
            else {
                continue;
            };
            let dx = p_right[0] - p_left[0];
            let dy = p_right[1] - p_left[1];
            let span = dx.hypot(dy);
            if !(Self::MIN_SPAN_M..=Self::MAX_SPAN_M).contains(&span) {
                continue;
            }
            // Reject pathological near-foreground-to-distant-wall pairings by checking 2D
            // reprojection IoU and incidence angle.
            let Some((ul_p, _, zl)) =
                camera.project_world([p_left[0], p_left[1], ground_z + 0.55], robot_pos, robot_yaw)
            else {
                continue;
            };
            let Some((ur_p, _, zr)) = camera.project_world(
                [p_right[0], p_right[1], ground_z + 0.55],
                robot_pos,
                robot_yaw,
            ) else {
                continue;
            };
            let p_lo = ul_p.min(ur_p).clamp(0.0, camera.width);
            let p_hi = ul_p.max(ur_p).clamp(0.0, camera.width);
            let inter = (p_hi.min(u1) - p_lo.max(u0)).max(0.0);
            let union = (p_hi.max(u1) - p_lo.min(u0)).max(1e-6);
            if inter / union < Self::MIN_PROJECTIVE_IOU {
                continue;
            }
            let max_z = zl.max(zr);
            if max_z > Self::MAX_ANCHOR_RANGE_M || span > 1.35 * max_z + 0.80 {
                continue;
            }
            // Reject hallucinated masks in open corridors that merely pair two featureless
            // parallel corridor side walls with zero 3D jamb/mullion/corner discontinuity.
            let left_smooth_wall = self.is_continuous_side_wall(p_left, p_right);
            let right_smooth_wall = self.is_continuous_side_wall(p_right, p_left);
            if left_smooth_wall && right_smooth_wall {
                continue;
            }
            if !self.verify_interior_transparent(p_left, p_right, u0, u1, v0, v1, robot_pos) {
                continue;
            }
            accepted.push((p_left, p_right));
        }

        for (p0, p1) in accepted {
            if self.consolidate_plane(p0, p1, ground_z, mono_s) {
                changed = true;
            }
        }

        if changed {
            self.rebuild_flat();
            self.rev = self.rev.wrapping_add(1);
        }
        changed
    }

    /// Extract the nearest vertically structured LiDAR jamb/frame anchor near pixel column `u_edge`.
    fn extract_edge_anchor(
        &self,
        u_edge: f64,
        border_px: f64,
        v_lo: f64,
        v_hi: f64,
    ) -> Option<[f64; 2]> {
        let mut cands: Vec<ProjectedLidar> = self
            .proj_scratch
            .iter()
            .copied()
            .filter(|p| (p.u - u_edge).abs() <= border_px && p.v >= v_lo && p.v <= v_hi)
            .collect();
        if cands.len() < 2 {
            return None;
        }
        cands.sort_by(|a, b| a.z_cam.total_cmp(&b.z_cam));

        // Walk nearest depth clusters and pick the first cluster with real vertical structure
        // (`z_span >= MIN_ANCHOR_Z_SPAN_M`) to reject flat stray points.
        let mut start = 0usize;
        while start < cands.len() {
            let z0 = cands[start].z_cam;
            let mut end = start + 1;
            while end < cands.len() && cands[end].z_cam - z0 <= 0.28 {
                end += 1;
            }
            if end - start >= 2 {
                let cluster = &cands[start..end];
                let mut z_min = f64::INFINITY;
                let mut z_max = f64::NEG_INFINITY;
                for p in cluster {
                    z_min = z_min.min(p.wz);
                    z_max = z_max.max(p.wz);
                }
                if z_max - z_min >= Self::MIN_ANCHOR_Z_SPAN_M {
                    let mid = cluster.len() / 2;
                    let mut xs: Vec<f64> = cluster.iter().map(|p| p.wx).collect();
                    let mut ys: Vec<f64> = cluster.iter().map(|p| p.wy).collect();
                    xs.sort_by(|a, b| a.total_cmp(b));
                    ys.sort_by(|a, b| a.total_cmp(b));
                    return Some([xs[mid], ys[mid]]);
                }
            }
            start = end;
        }
        None
    }

    /// Returns `true` when `anchor` lies in the middle of a continuous smooth wall running
    /// perpendicular to the hypothesized glass segment `(anchor -> other)` — i.e., a corridor
    /// side wall with LiDAR hits both in front of and behind `anchor` and no 3D jamb/corner.
    fn is_continuous_side_wall(&self, anchor: [f64; 2], other: [f64; 2]) -> bool {
        let dx = other[0] - anchor[0];
        let dy = other[1] - anchor[1];
        let len = dx.hypot(dy).max(1e-6);
        let tx = dx / len;
        let ty = dy / len;
        let nx = -ty;
        let ny = tx;
        let mut front_wall = 0usize;
        let mut back_wall = 0usize;
        for p in &self.proj_scratch {
            let rx = p.wx - anchor[0];
            let ry = p.wy - anchor[1];
            let along_t = (rx * tx + ry * ty).abs();
            if along_t > 0.14 {
                continue;
            }
            let along_n = rx * nx + ry * ny;
            if (0.18..=0.80).contains(&along_n) {
                front_wall += 1;
            } else if (-0.80..=-0.18).contains(&along_n) {
                back_wall += 1;
            }
        }
        front_wall >= 2 && back_wall >= 2
    }

    /// Verify LiDAR rays through the mask interior match transparent glass (behind-plane
    /// transmission with sparse/zero on-plane returns), rejecting solid walls and empty
    /// max-range corridor air.
    #[allow(clippy::too_many_arguments)]
    fn verify_interior_transparent(
        &self,
        p0: [f64; 2],
        p1: [f64; 2],
        u0: f64,
        u1: f64,
        v0: f64,
        v1: f64,
        robot_pos: [f64; 3],
    ) -> bool {
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let len = dx.hypot(dy).max(1e-6);
        let mut nx = -dy / len;
        let mut ny = dx / len;
        // Orient normal toward the robot so `signed_d > 0` means IN FRONT of the glass plane
        // and `signed_d < 0` means BEHIND the glass plane (penetrating rays).
        let mid_x = 0.5 * (p0[0] + p1[0]);
        let mid_y = 0.5 * (p0[1] + p1[1]);
        if (robot_pos[0] - mid_x) * nx + (robot_pos[1] - mid_y) * ny < 0.0 {
            nx = -nx;
            ny = -ny;
        }

        let inset = 0.16 * (u1 - u0);
        let iu0 = u0 + inset;
        let iu1 = u1 - inset;
        if iu1 <= iu0 {
            return false;
        }
        let mut front_hits = 0usize;
        let mut on_plane_bins = 0u16; // 8 horizontal interior bins
        let mut on_plane_hits = 0usize;
        let mut behind_hits = 0usize;
        let inv_span_u = 8.0 / (iu1 - iu0);

        for p in &self.proj_scratch {
            if p.u < iu0 || p.u > iu1 || p.v < v0 || p.v > v1 {
                continue;
            }
            let signed_d = (p.wx - p0[0]) * nx + (p.wy - p0[1]) * ny;
            if signed_d > 0.22 {
                front_hits += 1;
            } else if signed_d.abs() <= 0.14 {
                on_plane_hits += 1;
                let bin = (((p.u - iu0) * inv_span_u) as usize).min(7);
                on_plane_bins |= 1u16 << bin;
            } else if signed_d < -0.26 {
                behind_hits += 1;
            }
        }

        // Reject if blocked by a closer foreground obstacle or if the surface itself is opaque
        // (dense LiDAR hits across >= 4 horizontal interior sectors -> normal solid wall/poster).
        if front_hits >= 4 || (on_plane_bins.count_ones() >= 4 && on_plane_hits >= 8) {
            return false;
        }
        // Require verified LiDAR transmission behind the transparent pane (excludes empty
        // max-range corridor air where no structure exists behind a hallucinated mask).
        behind_hits >= 2
    }

    fn consolidate_plane(
        &mut self,
        p0: [f64; 2],
        p1: [f64; 2],
        ground_z: f64,
        mono_s: f64,
    ) -> bool {
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let len = dx.hypot(dy);
        if len < Self::MIN_SPAN_M {
            return false;
        }
        let tx = dx / len;
        let ty = dy / len;
        let mid = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])];

        for pl in &mut self.planes {
            let dot = (pl.tx * tx + pl.ty * ty).abs();
            if dot < 0.90 {
                continue;
            }
            let pl_nx = -pl.ty;
            let pl_ny = pl.tx;
            let perp = ((mid[0] - pl.p0[0]) * pl_nx + (mid[1] - pl.p0[1]) * pl_ny).abs();
            if perp > 0.35 {
                continue;
            }
            let s0 = (p0[0] - pl.p0[0]) * pl.tx + (p0[1] - pl.p0[1]) * pl.ty;
            let s1 = (p1[0] - pl.p0[0]) * pl.tx + (p1[1] - pl.p0[1]) * pl.ty;
            let lo = s0.min(s1);
            let hi = s0.max(s1);
            if hi < -0.60 || lo > pl.len_m + 0.60 {
                continue;
            }
            if mono_s - pl.last_obs_s >= Self::MIN_VIEW_GAP_S {
                pl.obs_count = pl.obs_count.saturating_add(1);
                pl.last_obs_s = mono_s;
            }
            // Gently refine endpoints without over-extending past verified jamb anchors.
            let new_lo = lo.min(0.0).max(-0.20);
            let new_hi = hi.max(pl.len_m).min(pl.len_m + 0.20);
            let base = pl.p0;
            pl.p0 = [base[0] + new_lo * pl.tx, base[1] + new_lo * pl.ty];
            pl.p1 = [base[0] + new_hi * pl.tx, base[1] + new_hi * pl.ty];
            pl.len_m = (new_hi - new_lo).max(Self::MIN_SPAN_M);
            pl.ground_z = ground_z;

            let was_confirmed = pl.confirmed;
            if pl.obs_count >= Self::MIN_CONFIRM_OBS {
                pl.confirmed = true;
                pl.expires_s = mono_s + Self::CONFIRMED_TTL_S;
                pl.points = sample_glass_segment(pl.p0, pl.p1, pl.tx, pl.ty, pl.len_m, ground_z);
                if !was_confirmed {
                    self.confirmed_total = self.confirmed_total.saturating_add(1);
                    return true;
                }
                return true;
            }
            pl.expires_s = mono_s + Self::TENTATIVE_TTL_S;
            return false;
        }

        if self.planes.len() >= Self::MAX_PLANES {
            if let Some((oldest_i, _)) = self
                .planes
                .iter()
                .enumerate()
                .min_by(|a, b| a.1.last_obs_s.total_cmp(&b.1.last_obs_s))
            {
                self.planes.remove(oldest_i);
            }
        }
        self.planes.push(TrackedGlassPlane {
            p0,
            p1,
            tx,
            ty,
            len_m: len,
            ground_z,
            obs_count: 1,
            confirmed: false,
            last_obs_s: mono_s,
            expires_s: mono_s + Self::TENTATIVE_TTL_S,
            points: Vec::new(),
        });
        false
    }

    /// Prune expired planes and any stale hypothesis contradicted by verified robot traversal
    /// (free-space floor-conflict pruning).
    fn prune_expired_and_traversed(&mut self, robot_pos: [f64; 3], mono_s: f64) -> bool {
        let before = self.planes.len();
        let before_conf = self.active_plane_count();
        self.planes.retain(|pl| {
            if mono_s > pl.expires_s {
                return false;
            }
            // If the robot's physical body center passes directly across the plane footprint,
            // it was a false hypothesis and must be evicted immediately.
            let rx = robot_pos[0] - pl.p0[0];
            let ry = robot_pos[1] - pl.p0[1];
            let s = rx * pl.tx + ry * pl.ty;
            if s > 0.12 && s < pl.len_m - 0.12 {
                let perp = (rx * (-pl.ty) + ry * pl.tx).abs();
                if perp < 0.24 {
                    return false;
                }
            }
            true
        });
        self.planes.len() != before && self.active_plane_count() != before_conf
    }

    fn rebuild_flat(&mut self) {
        self.flat_points.clear();
        for pl in &self.planes {
            if pl.confirmed {
                self.flat_points.extend_from_slice(&pl.points);
            }
        }
    }
}

fn sample_glass_segment(
    p0: [f64; 2],
    _p1: [f64; 2],
    tx: f64,
    ty: f64,
    len_m: f64,
    ground_z: f64,
) -> Vec<[f64; 3]> {
    // Trim 4 cm at each jamb anchor so the glass overlay seals the transparent pane tightly
    // without spilling into an adjacent open doorway.
    let s_lo = 0.04_f64.min(0.20 * len_m);
    let s_hi = (len_m - 0.04).max(s_lo);
    let n_steps = (((s_hi - s_lo) / 0.08).ceil() as usize).max(2);
    let mut pts = Vec::with_capacity((n_steps + 1) * 4);
    for i in 0..=n_steps {
        let frac = (i as f64) / (n_steps as f64);
        let s = s_lo + frac * (s_hi - s_lo);
        let x = p0[0] + s * tx;
        let y = p0[1] + s * ty;
        for &dz in &[0.22_f64, 0.44, 0.66, 0.88] {
            pts.push([x, y, ground_z + dz]);
        }
    }
    pts
}

#[cfg(test)]
mod tests {
    use super::*;

    fn push_pillar(pts: &mut Vec<f32>, x: f64, y: f64) {
        for iz in 0..6 {
            let z = 0.22 + iz as f64 * 0.14;
            pts.extend_from_slice(&[x as f32, y as f32, z as f32, 80.0]);
        }
    }

    // GlassGuard must confirm 100% zero-return AR glass in 2 views from LiDAR jamb cues,
    // reject hallucinated masks in open corridors, reject opaque solid walls, and prune on
    // verified traversal conflict.
    #[test]
    fn glass_guard_verifies_ar_glass_and_rejects_false_masks() {
        let cam = CameraModel2d::default();
        let robot_pos = [0.6, 0.0, 0.45];
        let robot_yaw = 0.0;

        // AR glass spans x = 3.25, y in [-1.25, +0.35] with zero interior returns and two
        // architectural frame jambs + back wall at x = 6.0.
        let mut scan = Vec::new();
        push_pillar(&mut scan, 3.25, -1.25);
        push_pillar(&mut scan, 3.25, 0.35);
        for iy in -12..=4 {
            let y = iy as f64 * 0.10;
            scan.extend_from_slice(&[6.0_f32, y as f32, 0.55_f32, 60.0]);
        }

        let (u_l, v_t, _) = cam.project_world([3.25, 0.35, 1.05], robot_pos, robot_yaw).unwrap();
        let (u_r, v_b, _) = cam.project_world([3.25, -1.25, 0.18], robot_pos, robot_yaw).unwrap();
        let mask = GlassMask2d {
            u_min: u_l.min(u_r),
            u_max: u_l.max(u_r),
            v_min: v_t.min(v_b),
            v_max: v_t.max(v_b),
            confidence: 0.88,
        };

        let mut gg = GlassGuardDetector::default();
        assert!(!gg.ingest_masks_and_scan(robot_pos, robot_yaw, 0.0, &cam, &[mask], &scan, 4, 1.0));
        assert_eq!(gg.active_plane_count(), 0);
        assert!(gg.ingest_masks_and_scan(robot_pos, robot_yaw, 0.0, &cam, &[mask], &scan, 4, 1.15));
        assert_eq!(gg.active_plane_count(), 1);
        assert!(!gg.points().is_empty());
        // Must NOT spill into adjacent 1.00 m open doorway y in [0.35, 1.35].
        assert!(gg.points().iter().all(|p| p[1] <= 0.35 && p[1] >= -1.25));

        // Traversal conflict pruning evicts a false plane if the robot physically walks through it.
        assert!(gg.ingest_masks_and_scan([3.25, -0.45, 0.45], 0.0, 0.0, &cam, &[], &scan, 4, 1.4));
        assert_eq!(gg.active_plane_count(), 0);

        // 2) Hallucinated 2D mask in an open corridor (no jamb anchors at mask borders) -> 0 planes.
        let mut open_scan = Vec::new();
        for ix in 10..60 {
            let x = ix as f64 * 0.12;
            push_pillar(&mut open_scan, x, 1.35);
            push_pillar(&mut open_scan, x, -1.35);
        }
        let fake_mask = GlassMask2d {
            u_min: 220.0,
            u_max: 420.0,
            v_min: 140.0,
            v_max: 340.0,
            confidence: 0.92,
        };
        let mut gg_fake = GlassGuardDetector::default();
        for k in 0..4 {
            gg_fake.ingest_masks_and_scan(
                robot_pos,
                robot_yaw,
                0.0,
                &cam,
                &[fake_mask],
                &open_scan,
                4,
                1.0 + k as f64 * 0.15,
            );
        }
        assert_eq!(gg_fake.active_plane_count(), 0);

        // 3) Opaque solid wall with poster (dense interior hits on the plane) -> 0 glass overlays.
        let mut opaque_scan = scan.clone();
        for iy in -12..=3 {
            let y = iy as f64 * 0.10;
            for iz in 0..3 {
                opaque_scan.extend_from_slice(&[3.25_f32, y as f32, (0.35 + iz as f32 * 0.22), 70.0]);
            }
        }
        let mut gg_opaque = GlassGuardDetector::default();
        for k in 0..4 {
            gg_opaque.ingest_masks_and_scan(
                robot_pos,
                robot_yaw,
                0.0,
                &cam,
                &[mask],
                &opaque_scan,
                4,
                1.0 + k as f64 * 0.15,
            );
        }
        assert_eq!(gg_opaque.active_plane_count(), 0);
    }
}
