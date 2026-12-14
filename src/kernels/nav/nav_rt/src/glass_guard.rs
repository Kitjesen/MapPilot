//! Pure-Rust geometric core of GlassGuard (arXiv:2610.02110, 2026):
//! Verified depth-free 3D glass plane mapping from 2D camera glass masks + 3D LiDAR.
//!
//! Design invariants (never trust monocular/RGB-D depth on transparent glass):
//! 1. Metric 3D plane hypotheses are derived solely from vertical LiDAR frame/jamb
//!    clusters aligned with the left/right edges of a 2D glass mask (never from
//!    hallucinated depth inside the pane).
//! 2. Depth-free 2D projective verification enforces horizontal IoU >= 0.72 between the
//!    reprojected 3D segment and the 2D mask, while LiDAR interior rays must confirm
//!    transparency with returns behind the plane. Missing returns alone do not qualify.
//! 3. Two time-separated observations and same-floor body traversal constrain false
//!    positives. A convincing false mask between real posts can still pass these checks.

use std::collections::HashMap;
use std::f64::consts::FRAC_PI_2;

use lingtu_zenoh_bus::generated::messages as msg;
use serde_json::Value;

use crate::depth_supplement::{transform_from_xyz_rpy, DepthIntrinsics};
use crate::traversability::RigidTransform;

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
    /// Optional exact 6-DoF body-to-optical-camera transform (preserves camera pitch & roll).
    pub cam_from_body: Option<RigidTransform>,
    /// Optional precomputed 6-DoF world-to-optical-camera transform (preserves body pitch/roll).
    pub cam_from_world: Option<RigidTransform>,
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
            cam_from_body: None,
            cam_from_world: None,
        }
    }
}

impl CameraModel2d {
    /// Build a 2D pinhole model from `CameraInfo` intrinsics and `LINGTU_NAV_CAMERA_TO_BODY`.
    pub fn from_intrinsics_and_extrinsic(
        intr: &DepthIntrinsics,
        camera_to_body: [f64; 6],
        extrinsic_set: bool,
    ) -> Self {
        let def = Self::default();
        let (mount_xyz, mount_yaw, cam_from_body) = if extrinsic_set {
            let tf = transform_from_xyz_rpy(camera_to_body);
            let p_fwd = tf.transform_point([0.0, 0.0, 1.0]);
            let fx = p_fwd[0] - tf.tx;
            let fy = p_fwd[1] - tf.ty;
            let yaw = if fx.hypot(fy) > 1e-6 {
                fy.atan2(fx)
            } else {
                0.0
            };
            ([tf.tx, tf.ty, tf.tz], yaw, Some(tf.inverse()))
        } else {
            (def.mount_xyz, def.mount_yaw, None)
        };
        Self {
            fx: intr.fx,
            fy: intr.fy,
            cx: intr.cx,
            cy: intr.cy,
            width: intr.width as f64,
            height: intr.height as f64,
            mount_xyz,
            mount_yaw,
            cam_from_body,
            cam_from_world: None,
        }
    }

    /// Rescale intrinsics when a semantic mask image is published at a different resolution than `CameraInfo`.
    pub fn scaled_to(mut self, width: u32, height: u32) -> Self {
        if width >= 3 && height >= 3 && self.width > 0.0 && self.height > 0.0 {
            let w = width as f64;
            let h = height as f64;
            if (self.width - w).abs() > 1e-6 || (self.height - h).abs() > 1e-6 {
                let sx = w / self.width;
                let sy = h / self.height;
                self.fx *= sx;
                self.cx *= sx;
                self.fy *= sy;
                self.cy *= sy;
                self.width = w;
                self.height = h;
            }
        }
        self
    }

    /// Bind a 6-DoF world-to-body pose so projections account for robot pitch/roll and capture timestamp.
    pub fn with_map_body(mut self, map_body: RigidTransform) -> Self {
        let cfb = self.cam_from_body.unwrap_or_else(|| {
            transform_from_xyz_rpy([
                self.mount_xyz[0],
                self.mount_xyz[1],
                self.mount_xyz[2],
                -FRAC_PI_2,
                0.0,
                -FRAC_PI_2 + self.mount_yaw,
            ])
            .inverse()
        });
        self.cam_from_world = Some(cfb.compose(&map_body.inverse()));
        self
    }

    /// Project a world-frame 3D point into `(u, v, z_cam)` given robot base pose.
    #[inline]
    pub fn project_world(
        &self,
        pt: [f64; 3],
        robot_pos: [f64; 3],
        robot_yaw: f64,
    ) -> Option<(f64, f64, f64)> {
        if let Some(cfw) = self.cam_from_world {
            let cam_pt = cfw.transform_point(pt);
            if cam_pt[2] <= 0.20 {
                return None;
            }
            let u = self.cx + self.fx * (cam_pt[0] / cam_pt[2]);
            let v = self.cy + self.fy * (cam_pt[1] / cam_pt[2]);
            if !u.is_finite() || !v.is_finite() {
                return None;
            }
            return Some((u, v, cam_pt[2]));
        }
        let (sy, cy) = robot_yaw.sin_cos();
        if let Some(cfb) = self.cam_from_body {
            let dx = pt[0] - robot_pos[0];
            let dy = pt[1] - robot_pos[1];
            let dz = pt[2] - robot_pos[2];
            let body_pt = [dx * cy + dy * sy, -dx * sy + dy * cy, dz];
            let cam_pt = cfb.transform_point(body_pt);
            if cam_pt[2] <= 0.20 {
                return None;
            }
            let u = self.cx + self.fx * (cam_pt[0] / cam_pt[2]);
            let v = self.cy + self.fy * (cam_pt[1] / cam_pt[2]);
            if !u.is_finite() || !v.is_finite() {
                return None;
            }
            return Some((u, v, cam_pt[2]));
        }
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

const MAX_SEMANTIC_MASKS: usize = 16;

fn is_glass_label(label: &str) -> bool {
    let low = label.trim().to_ascii_lowercase().replace([' ', '-'], "_");
    matches!(
        low.as_str(),
        "glass"
            | "glass_wall"
            | "glass_door"
            | "glass_partition"
            | "glass_panel"
            | "glass_window"
            | "sliding_glass_door"
            | "window"
            | "windowpane"
            | "transparent_barrier"
    )
}

fn parse_bbox_entry(item: &Value, max_w: f64, max_h: f64) -> Option<GlassMask2d> {
    let conf = item
        .get("confidence")
        .or_else(|| item.get("score"))
        .and_then(Value::as_f64)
        .unwrap_or(0.90);
    if !conf.is_finite() || conf <= 0.0 {
        return None;
    }
    let bbox = item.get("bbox").or_else(|| item.get("box")).and_then(Value::as_array)?;
    if bbox.len() != 4 {
        return None;
    }
    let x0 = bbox[0].as_f64()?;
    let y0 = bbox[1].as_f64()?;
    let x1 = bbox[2].as_f64()?;
    let y1 = bbox[3].as_f64()?;
    if !(x0.is_finite() && y0.is_finite() && x1.is_finite() && y1.is_finite()) {
        return None;
    }
    let u_min = x0.min(x1).clamp(0.0, max_w);
    let u_max = x0.max(x1).clamp(0.0, max_w);
    let v_min = y0.min(y1).clamp(0.0, max_h);
    let v_max = y0.max(y1).clamp(0.0, max_h);
    if (u_max - u_min) < 8.0 * max_w / 640.0 || (v_max - v_min) < 8.0 * max_h / 480.0 {
        return None;
    }
    Some(GlassMask2d {
        u_min,
        u_max,
        v_min,
        v_max,
        confidence: conf.clamp(0.0, 1.0) as f32,
    })
}

/// Extract bounded 2D glass instance masks from a `SemanticImage` message.
/// Supports structured `metadata_json` (`glass_masks` / `detections`) and dense pixel
/// `class_ids` / `instance_ids` / `valid_mask` grids (subsampled at stride 2).
pub fn extract_glass_masks_from_semantic(
    img: &msg::SemanticImage,
    default_glass_class_id: u32,
) -> Vec<GlassMask2d> {
    decode_glass_masks(img, default_glass_class_id, None)
}

pub(crate) fn decode_glass_masks(
    img: &msg::SemanticImage,
    default_glass_class_id: u32,
    camera: Option<&mut CameraModel2d>,
) -> Vec<GlassMask2d> {
    let w = img.width as usize;
    let h = img.height as usize;
    if w < 3 || h < 3 {
        return Vec::new();
    }
    let max_w = w as f64;
    let max_h = h as f64;
    let mut masks = Vec::new();
    let mut glass_class_ids: Vec<u32> = Vec::new();
    if default_glass_class_id > 0 {
        glass_class_ids.push(default_glass_class_id);
    }

    if !img.metadata_json.trim().is_empty() {
        if let Ok(meta) = serde_json::from_str::<Value>(&img.metadata_json) {
            // The semantic imager can have a different field of view from the
            // RGB-D CameraInfo, even when the optical mount is shared.
            if let (Some(cam), Some(model)) =
                (camera, meta.pointer("/configuration/calibration_model"))
            {
                let intr = &meta["configuration"]["calibration"];
                let (Some(fx), Some(fy), Some(cx), Some(cy)) = (
                    intr["fx_px"].as_f64(),
                    intr["fy_px"].as_f64(),
                    intr["cx_px"].as_f64(),
                    intr["cy_px"].as_f64(),
                ) else {
                    return Vec::new();
                };
                if model != "pinhole"
                    || intr["width"] != img.width
                    || intr["height"] != img.height
                    || fx <= 0.0
                    || fy <= 0.0
                {
                    return Vec::new();
                }
                (cam.fx, cam.fy, cam.cx, cam.cy) = (fx, fy, cx, cy);
                (cam.width, cam.height) = (max_w, max_h);
            }
            if let Some(arr) = meta.get("glass_masks").and_then(Value::as_array) {
                for item in arr {
                    if masks.len() >= MAX_SEMANTIC_MASKS {
                        break;
                    }
                    if let Some(m) = parse_bbox_entry(item, max_w, max_h) {
                        masks.push(m);
                    }
                }
            }
            if let Some(arr) = meta.get("detections").and_then(Value::as_array) {
                for item in arr {
                    if masks.len() >= MAX_SEMANTIC_MASKS {
                        break;
                    }
                    let label = item
                        .get("label")
                        .or_else(|| item.get("class"))
                        .or_else(|| item.get("name"))
                        .and_then(Value::as_str)
                        .unwrap_or("");
                    if is_glass_label(label) {
                        if let Some(m) = parse_bbox_entry(item, max_w, max_h) {
                            masks.push(m);
                        }
                    }
                }
            }
            if let Some(arr) = meta.get("glass_class_ids").and_then(Value::as_array) {
                for v in arr {
                    if let Some(cid) = v.as_u64().and_then(|u| u32::try_from(u).ok()) {
                        if cid > 0 && !glass_class_ids.contains(&cid) {
                            glass_class_ids.push(cid);
                        }
                    }
                }
            }
            for key in ["classes", "class_names", "id_to_label"] {
                if let Some(map) = meta.get(key).and_then(Value::as_object) {
                    for (k, v) in map {
                        let Ok(cid) = k.parse::<u32>() else {
                            continue;
                        };
                        if cid > 0 && v.as_str().is_some_and(is_glass_label) && !glass_class_ids.contains(&cid) {
                            glass_class_ids.push(cid);
                        }
                    }
                }
            }
        }
    }

    if !masks.is_empty() || glass_class_ids.is_empty() {
        return masks;
    }

    let n_pix = w.saturating_mul(h);
    if img.class_ids.len() < n_pix {
        return masks;
    }
    let has_inst = img.instance_ids.len() >= n_pix;
    let has_valid = img.valid_mask.len() >= n_pix;
    let stride = if w >= 160 && h >= 120 { 2usize } else { 1usize };
    // Map `(class_id, instance_id)` -> `(u_min, u_max, v_min, v_max, hit_count)`.
    let mut boxes: HashMap<(u32, u32), (usize, usize, usize, usize, usize)> = HashMap::new();
    // Without instance IDs, a single class box can bridge an open doorway.
    // Scan columns in order and retain separate runs for disconnected panes.
    let mut entries = Vec::new();
    for u in (0..w).step_by(stride) {
        for v in (0..h).step_by(stride) {
            let idx = v * w + u;
            if has_valid && img.valid_mask[idx] == 0 {
                continue;
            }
            let cid = img.class_ids[idx];
            if !glass_class_ids.contains(&cid) {
                continue;
            }
            let inst = if has_inst { img.instance_ids[idx] } else { 0 };
            boxes
                .entry((cid, inst))
                .and_modify(|b| {
                    if inst == 0 && u > b.1 + stride {
                        entries.push(*b);
                        *b = (u, u, v, v, 1);
                        return;
                    }
                    b.1 = u;
                    b.2 = b.2.min(v);
                    b.3 = b.3.max(v);
                    b.4 += 1;
                })
                .or_insert((u, u, v, v, 1));
        }
    }
    entries.extend(boxes.into_values());
    entries.sort_by(|a, b| b.4.cmp(&a.4));
    for (u0, u1, v0, v1, count) in entries.into_iter().take(MAX_SEMANTIC_MASKS) {
        if count < 12 {
            continue;
        }
        masks.push(GlassMask2d {
            u_min: u0 as f64,
            u_max: (u1 + stride).min(w) as f64,
            v_min: v0 as f64,
            v_max: (v1 + stride).min(h) as f64,
            confidence: 0.90,
        });
    }
    masks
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

/// A close approach or a crossing of the infinite plane outside the observed
/// segment does not contradict glass. Intersect consecutive body centers.
pub(crate) fn crosses_pane(
    from: [f64; 3],
    to: [f64; 3],
    anchor: [f64; 2],
    [tx, ty]: [f64; 2],
    [lo, hi]: [f64; 2],
    [z_lo, z_hi]: [f64; 2],
) -> bool {
    if !(z_lo..=z_hi).contains(&from[2]) || !(z_lo..=z_hi).contains(&to[2]) {
        return false;
    }
    let side = |p: [f64; 3]| (p[1] - anchor[1]) * tx - (p[0] - anchor[0]) * ty;
    let (a, b) = (side(from), side(to));
    if a == 0.0 || a * b > 0.0 {
        return false;
    }
    let fraction = a / (a - b);
    let x = from[0] + fraction * (to[0] - from[0]);
    let y = from[1] + fraction * (to[1] - from[1]);
    let along = (x - anchor[0]) * tx + (y - anchor[1]) * ty;
    along > lo && along < hi
}

/// Verified multi-view depth-free 3D glass plane detector (`GlassGuard`, arXiv:2610.02110).
pub struct GlassGuardDetector {
    enabled: bool,
    last_body: Option<[f64; 3]>,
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
            last_body: None,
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
        self.last_body = None;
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

    /// Prune expired or robot-traversed glass planes without requiring a new semantic frame.
    pub fn prune(&mut self, robot_pos: [f64; 3], mono_s: f64) -> bool {
        if !self.enabled || self.planes.is_empty() || !mono_s.is_finite() {
            return false;
        }
        if self.prune_expired_and_traversed(robot_pos, mono_s) {
            self.rebuild_flat();
            self.rev = self.rev.wrapping_add(1);
            true
        } else {
            false
        }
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
            if !(Self::MIN_RANGE_M..=Self::MAX_PROJ_RANGE_M).contains(&z_cam)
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
        // Pixel gates are calibrated at 640 x 480. Semantic images can be
        // downsampled independently of the RGB-D camera.
        let sx = camera.width / 640.0;
        let sy = camera.height / 480.0;
        let v_pad = 12.0 * sy;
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
            if mw < Self::MIN_MASK_W_PX * sx || mh < Self::MIN_MASK_H_PX * sy {
                continue;
            }
            if u0 == 0.0 || u1 == camera.width {
                self.refresh_cropped(
                    robot_pos, robot_yaw, ground_z, camera, [u0, u1, v0, v1], mono_s,
                );
            }
            let border_px = (0.11 * mw).clamp(10.0 * sx, 34.0 * sx);
            let Some(p_left) = self.extract_edge_anchor(u0, border_px, v0 - v_pad, v1 + v_pad) else {
                continue;
            };
            let Some(p_right) = self.extract_edge_anchor(u1, border_px, v0 - v_pad, v1 + v_pad)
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

    // At close range the jambs leave the image before the pane does. Only
    // refresh existing geometry when its visible span and transmitted rays agree.
    fn refresh_cropped(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        ground_z: f64,
        camera: &CameraModel2d,
        [u0, u1, v0, v1]: [f64; 4],
        mono_s: f64,
    ) {
        for i in 0..self.planes.len() {
            let p = &self.planes[i];
            if !p.confirmed || (p.ground_z - ground_z).abs() > 0.80 {
                continue;
            }
            let (mut lo, mut hi) = (camera.width, 0.0_f64);
            for &point in &p.points {
                if let Some((u, v, depth)) = camera.project_world(point, robot_pos, robot_yaw) {
                    if depth <= Self::MAX_ANCHOR_RANGE_M && (v0..=v1).contains(&v) {
                        lo = lo.min(u.max(0.0));
                        hi = hi.max(u.min(camera.width));
                    }
                }
            }
            let overlap = hi.min(u1) - lo.max(u0);
            let union = hi.max(u1) - lo.min(u0);
            if overlap >= Self::MIN_PROJECTIVE_IOU * union
                && self.verify_interior_transparent(p.p0, p.p1, u0, u1, v0, v1, robot_pos)
            {
                self.planes[i].expires_s = mono_s + Self::CONFIRMED_TTL_S;
            }
        }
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
        const DEPTH_BAND_M: f64 = 0.28;
        let mut start = 0usize;
        while start < cands.len() {
            let z0 = cands[start].z_cam;
            let mut end = start + 1;
            while end < cands.len() && cands[end].z_cam - z0 <= DEPTH_BAND_M {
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
                    // A tall surface continuing through both sides of the mask edge
                    // at the same depth is background, not a structural discontinuity.
                    let mut sides = [0; 2];
                    for p in &self.proj_scratch {
                        let du = p.u - u_edge;
                        if (border_px..=2.0 * border_px).contains(&du.abs())
                            && (v_lo..=v_hi).contains(&p.v)
                            && (p.z_cam - cluster[mid].z_cam).abs() <= DEPTH_BAND_M
                        {
                            sides[usize::from(du > 0.0)] += 1;
                            if sides[0] >= 2 && sides[1] >= 2 {
                                return None;
                            }
                        }
                    }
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
            // Preserve stacked multi-floor glass walls as independent 3D planes.
            if (ground_z - pl.ground_z).abs() > 0.80 {
                continue;
            }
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
            // Coplanar panels with disjoint jamb intervals may border an open door.
            if hi < 0.0 || lo > pl.len_m {
                continue;
            }
            // If this plane is already at `MAX_SPAN_M` and a new panel lies mostly beyond it
            // (e.g. > 7.5 m lobby glass wall), let it form an adjacent plane instead of dropping it.
            let overlap = (hi.min(pl.len_m) - lo.max(0.0)).max(0.0);
            if pl.len_m >= Self::MAX_SPAN_M - 0.05 && overlap < 0.5 * len {
                continue;
            }
            if mono_s - pl.last_obs_s >= Self::MIN_VIEW_GAP_S {
                pl.obs_count = pl.obs_count.saturating_add(1);
                pl.last_obs_s = mono_s;
            }
            // Gently refine endpoints within `MAX_SPAN_M` so noisy jambs cannot creep across doors.
            let prev_len = pl.len_m;
            let prev_gz = pl.ground_z;
            let mut new_lo = lo.clamp(-0.20, 0.0);
            let mut new_hi = hi.max(pl.len_m).min(pl.len_m + 0.20);
            if new_hi - new_lo > Self::MAX_SPAN_M {
                let excess = (new_hi - new_lo) - Self::MAX_SPAN_M;
                let lo_grow = -new_lo;
                let hi_grow = new_hi - pl.len_m;
                let total_grow = (lo_grow + hi_grow).max(1e-6);
                new_lo += excess * (lo_grow / total_grow);
                new_hi -= excess * (hi_grow / total_grow);
            }
            let geom_changed = new_lo.abs() > 0.02
                || (new_hi - prev_len).abs() > 0.02
                || (ground_z - prev_gz).abs() > 0.03;
            if geom_changed {
                let base = pl.p0;
                pl.p0 = [base[0] + new_lo * pl.tx, base[1] + new_lo * pl.ty];
                pl.p1 = [base[0] + new_hi * pl.tx, base[1] + new_hi * pl.ty];
                pl.len_m = (new_hi - new_lo).clamp(Self::MIN_SPAN_M, Self::MAX_SPAN_M);
                pl.ground_z = ground_z;
            }

            let was_confirmed = pl.confirmed;
            if pl.obs_count >= Self::MIN_CONFIRM_OBS {
                pl.confirmed = true;
                pl.expires_s = mono_s + Self::CONFIRMED_TTL_S;
                if !was_confirmed || geom_changed {
                    pl.points =
                        sample_glass_segment(pl.p0, pl.p1, pl.tx, pl.ty, pl.len_m, pl.ground_z);
                    if !was_confirmed {
                        self.confirmed_total = self.confirmed_total.saturating_add(1);
                    }
                    return true;
                }
                return false;
            }
            pl.expires_s = mono_s + Self::TENTATIVE_TTL_S;
            return false;
        }

        let mut evicted_confirmed = false;
        if self.planes.len() >= Self::MAX_PLANES {
            if let Some((evict_i, _)) = self
                .planes
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| {
                    a.confirmed
                        .cmp(&b.confirmed)
                        .then_with(|| a.last_obs_s.total_cmp(&b.last_obs_s))
                })
            {
                evicted_confirmed = self.planes.remove(evict_i).confirmed;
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
        evicted_confirmed
    }

    /// Prune expired planes and any stale hypothesis contradicted by verified robot traversal
    /// (free-space floor-conflict pruning).
    fn prune_expired_and_traversed(&mut self, robot_pos: [f64; 3], mono_s: f64) -> bool {
        let previous = self.last_body.replace(robot_pos);
        let before_conf = self.active_plane_count();
        self.planes.retain(|pl| {
            mono_s <= pl.expires_s && !previous.is_some_and(|from| {
                crosses_pane(
                    from, robot_pos, pl.p0, [pl.tx, pl.ty],
                    [0.12, pl.len_m - 0.12], [pl.ground_z - 0.45, pl.ground_z + 1.35],
                )
            })
        });
        self.active_plane_count() != before_conf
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

    #[test]
    fn compact_semantic_camera() {
        // The packaged 64 x 48 pinhole camera has a 32 px focal length.
        // A 1.6 m pane at 2.5 m spans about 20 pixels, with two visible posts.
        let cam = CameraModel2d {
            width: 64.0, height: 48.0, fx: 32.0, fy: 32.0, cx: 32.0, cy: 24.0,
            mount_xyz: [0.0; 3],
            ..Default::default()
        };
        let mut sem = msg::SemanticImage {
            width: 64, height: 48, class_ids: vec![0; 64 * 48],
            ..Default::default()
        };
        for row in sem.class_ids.chunks_exact_mut(64).skip(16).take(12) {
            row[22..42].fill(7);
        }
        let masks = extract_glass_masks_from_semantic(&sem, 7);
        assert_eq!(masks.len(), 1);
        let mut scan = Vec::new();
        push_pillar(&mut scan, 2.5, -0.8);
        push_pillar(&mut scan, 2.5, 0.8);
        for iy in -6..=6 {
            scan.extend_from_slice(&[5.0, iy as f32 * 0.1, 0.5, 0.5]);
        }
        let mut det = GlassGuardDetector::default();
        for t in [1.0, 1.1] {
            det.ingest_masks_and_scan([0.0, 0.0, 0.45], 0.0, 0.0, &cam, &masks, &scan, 4, t);
        }
        assert_eq!(det.active_plane_count(), 1);

        // With only one post, the far wall crosses the other mask border.
        // It is background, not a second anchor for an oblique plane.
        det.clear();
        scan.clear();
        push_pillar(&mut scan, 2.5, 0.8);
        for i in -30..=30 {
            push_pillar(&mut scan, 4.5, i as f64 * 0.1);
        }
        for t in [2.0, 2.1] {
            det.ingest_masks_and_scan([0.0, 0.0, 0.45], 0.0, 0.0, &cam, &masks, &scan, 4, t);
        }
        assert_eq!(det.active_plane_count(), 0, "background used as a jamb");
    }

    // The jambs leave the camera view during approach. A matching cropped
    // mask with transmission can refresh, but cannot create or move a pane.
    #[test]
    fn cropped_pane_lifetime() {
        let cam = CameraModel2d::default();
        let far = [0.0, 0.0, 0.45];
        let near = [1.78, 0.0, 0.45];
        let full = GlassMask2d {
            u_min: 125.0, u_max: 515.0, v_min: 90.0, v_max: 355.0, confidence: 0.9,
        };
        let cropped = GlassMask2d {
            u_min: 0.0, u_max: cam.width, v_min: 0.0, v_max: cam.height, ..full
        };
        let side = GlassMask2d { u_max: 185.0, ..cropped };
        let mut scan = Vec::new();
        push_pillar(&mut scan, 2.5, -0.85);
        push_pillar(&mut scan, 2.5, 0.85);
        let posts = scan.len();
        for i in -15..=15 {
            scan.extend_from_slice(&[4.5, 0.10 * i as f32, 0.5, 55.0]);
        }
        for (mask, rays, expected) in [
            (cropped, &scan[..], 1),
            (cropped, &scan[..posts], 0),
            (side, &scan[..], 0),
        ] {
            let mut det = GlassGuardDetector::default();
            for t in [1.0, 1.1] {
                det.ingest_masks_and_scan(far, 0.0, 0.0, &cam, &[full], &scan, 4, t);
            }
            assert_eq!(det.active_plane_count(), 1);
            let original = det.points().to_vec();
            assert!(!det.ingest_masks_and_scan(near, 0.0, 0.0, &cam, &[mask], rays, 4, 24.0));
            assert_eq!(det.points(), original);
            det.prune(near, 26.2);
            assert_eq!(det.active_plane_count(), expected);
            det.prune(near, 49.1);
            assert_eq!(det.active_plane_count(), 0);
        }
    }

    #[test]
    fn semantic_panes_keep_gap() {
        // Class-only segmentation has no instance IDs to separate two panes.
        let mut sem = msg::SemanticImage {
            width: 160,
            height: 120,
            class_ids: vec![0; 160 * 120],
            ..Default::default()
        };
        for row in sem.class_ids.chunks_exact_mut(160).skip(10).take(80) {
            row[10..60].fill(7);
            row[100..150].fill(7);
        }
        let masks = extract_glass_masks_from_semantic(&sem, 7);
        assert_eq!(masks.len(), 2);
        assert!(masks.iter().all(|m| m.u_max <= 60.0 || m.u_min >= 100.0));
    }

    #[test]
    fn architectural_glass_labels() {
        let semantic = msg::SemanticImage {
            width: 640,
            height: 480,
            metadata_json: r#"{"detections":[
                {"label":"drinking glass","bbox":[10,10,60,80]},
                {"label":"glass bottle","bbox":[10,10,60,80]},
                {"label":"fiberglass","bbox":[10,10,60,80]},
                {"label":"Sliding Glass Door","bbox":[120,80,380,410]},
                {"label":"glass-wall","bbox":[140,120,400,440]}]}"#.to_owned(),
            ..Default::default()
        };
        let masks = extract_glass_masks_from_semantic(&semantic, 0);
        assert_eq!(masks.len(), 2);
        assert!(masks.iter().all(|m| m.u_min >= 120.0));
    }

    // SemanticImage parser must extract glass boxes from both metadata_json and pixel class grids,
    // ignore non-glass labels like "wine glass", and derive camera mount yaw from extrinsics.
    #[test]
    fn semantic_image_extracts_glass_masks_and_camera_model() {
        let intr = DepthIntrinsics {
            width: 640,
            height: 480,
            fx: 510.0,
            fy: 510.0,
            cx: 320.0,
            cy: 240.0,
            depth_scale: 0.001,
        };
        // Standard optical-to-body (-pi/2 roll, -pi/2 yaw) points optical +Z along body +X (yaw = 0).
        let cam = CameraModel2d::from_intrinsics_and_extrinsic(
            &intr,
            [0.24, 0.02, 0.15, -std::f64::consts::FRAC_PI_2, 0.0, -std::f64::consts::FRAC_PI_2],
            true,
        );
        assert!((cam.mount_xyz[0] - 0.24).abs() < 1e-6);
        assert!(cam.mount_yaw.abs() < 1e-6);
        // Verify 6-DoF projection matches level optical frame and handles downward camera pitch.
        let (u0, v0, z0) = cam
            .project_world([2.24, 0.52, 0.65], [0.0, 0.0, 0.0], 0.0)
            .expect("front-left-up point must project");
        assert!((z0 - 2.0).abs() < 1e-6);
        assert!((u0 - (320.0 - 510.0 * 0.25)).abs() < 1e-5);
        assert!((v0 - (240.0 - 510.0 * 0.25)).abs() < 1e-5);
        let tilted = CameraModel2d::from_intrinsics_and_extrinsic(
            &intr,
            [
                0.24,
                0.0,
                0.15,
                -std::f64::consts::FRAC_PI_2 - 0.25,
                0.0,
                -std::f64::consts::FRAC_PI_2,
            ],
            true,
        );
        let (_, v_level, _) = cam.project_world([2.24, 0.0, 0.15], [0.0, 0.0, 0.0], 0.0).unwrap();
        let (_, v_tilt, _) = tilted.project_world([2.24, 0.0, 0.15], [0.0, 0.0, 0.0], 0.0).unwrap();
        assert!(
            v_tilt < v_level - 100.0,
            "downward-pitched camera must project horizon points higher in image: v_tilt={v_tilt:.1}, v_level={v_level:.1}"
        );

        let sem_json = msg::SemanticImage {
            width: 640,
            height: 480,
            metadata_json: r#"{"detections":[{"label":"wine glass","bbox":[10,10,60,80],"confidence":0.95},{"label":"glass_wall","bbox":[120,80,380,410],"confidence":0.86}]}"#.to_owned(),
            ..Default::default()
        };
        let m_json = extract_glass_masks_from_semantic(&sem_json, 0);
        assert_eq!(m_json.len(), 1);
        assert!((m_json[0].u_min - 120.0).abs() < 1e-6);
        assert!((m_json[0].u_max - 380.0).abs() < 1e-6);

        let (w, h) = (64u32, 48u32);
        let mut class_ids = vec![0u32; (w * h) as usize];
        let mut instance_ids = vec![0u32; (w * h) as usize];
        let valid_mask = vec![1u8; (w * h) as usize];
        for v in 10..34 {
            for u in 16..48 {
                let idx = (v * w + u) as usize;
                class_ids[idx] = 7;
                instance_ids[idx] = 2;
            }
        }
        let sem_pix = msg::SemanticImage {
            width: w,
            height: h,
            class_ids,
            instance_ids,
            valid_mask,
            metadata_json: r#"{"class_names":{"7":"glass"}}"#.to_owned(),
            ..Default::default()
        };
        let m_pix = extract_glass_masks_from_semantic(&sem_pix, 0);
        assert_eq!(m_pix.len(), 1);
        assert!((m_pix[0].u_min - 16.0).abs() <= 2.0);
        assert!((m_pix[0].u_max - 48.0).abs() <= 2.0);
    }

    #[test]
    fn glass_requires_crossing() {
        let mut gg = GlassGuardDetector::default();
        for t in [1.0, 1.1] {
            gg.consolidate_plane([3.0, -1.0], [3.0, 1.0], 0.0, t);
        }
        gg.rebuild_flat();
        // Approach, back off and walk around the end. No segment traverses the pane.
        for (i, [x, y]) in [[2.4, 0.0], [2.8, 0.0], [2.4, 0.0], [2.4, 1.6],
            [3.6, 1.6], [3.6, 0.0]].into_iter().enumerate()
        {
            assert!(!gg.prune([x, y, 0.45], 1.2 + 0.1 * i as f64), "pose {i}");
        }
        // The crossing between samples contradicts the pane even with neither sample near it.
        assert!(gg.prune([2.6, 0.0, 0.45], 1.9));
        assert!(gg.points().is_empty());
    }

    #[test]
    fn glass_keeps_separate_panels() {
        let mut gg = GlassGuardDetector::default();
        for t in [1.0, 1.1] {
            gg.consolidate_plane([3.0, -1.2], [3.0, -0.29], 0.0, t);
            gg.consolidate_plane([3.0, 0.29], [3.0, 1.2], 0.0, t);
        }
        gg.rebuild_flat();
        assert_eq!(gg.active_plane_count(), 2);
        assert!(gg.points().iter().all(|p| p[1].abs() >= 0.29));
    }

    // GlassGuard must keep stacked multi-floor planes distinct, bound consolidated span to
    // MAX_SPAN_M, and skip redundant flat-point rebuilds when a confirmed plane has not moved.
    #[test]
    fn glass_guard_multifloor_and_span_cap() {
        let mut gg = GlassGuardDetector::default();
        assert!(!gg.consolidate_plane([3.0, -1.0], [3.0, 1.0], 0.0, 1.0));
        assert!(gg.consolidate_plane([3.0, -1.0], [3.0, 1.0], 0.0, 1.2));
        gg.rebuild_flat();
        assert_eq!(gg.active_plane_count(), 1);
        // Re-observing the same unchanged plane refreshes TTL without forcing a rebuild.
        assert!(!gg.consolidate_plane([3.0, -1.0], [3.0, 1.0], 0.0, 1.4));

        // Walking across x = 3.0 on Floor 2 (z = 3.65 m) must NOT evict Floor 1's plane.
        assert!(!gg.prune_expired_and_traversed([3.0, 0.0, 3.65], 1.5));
        assert_eq!(gg.active_plane_count(), 1);

        // Floor 2 glass directly above Floor 1 must track independently without merging.
        assert!(!gg.consolidate_plane([3.0, -1.0], [3.0, 1.0], 3.2, 1.6));
        assert!(gg.consolidate_plane([3.0, -1.0], [3.0, 1.0], 3.2, 1.8));
        assert_eq!(gg.active_plane_count(), 2);

        // Repeated outward noisy endpoints (within valid single-mask span) must never creep
        // past MAX_SPAN_M.
        for k in 0..30 {
            let t = 2.0 + k as f64 * 0.2;
            let ext = (1.0 + (k + 1) as f64 * 0.18).min(3.75);
            let _ = gg.consolidate_plane([3.0, -ext], [3.0, ext], 0.0, t);
        }
        assert_eq!(gg.active_plane_count(), 2, "same-wall jitter must not spawn duplicate planes");
        assert!(
            gg.planes[0].len_m <= GlassGuardDetector::MAX_SPAN_M + 1e-6,
            "glass span crept past MAX_SPAN_M: {:.2}",
            gg.planes[0].len_m
        );
        // A continuation glass panel on a > 7.5 m lobby wall must spawn an adjacent plane rather
        // than being swallowed by the capped first plane.
        let p0_end = gg.planes[0].p1[1];
        assert!(!gg.consolidate_plane([3.0, p0_end - 0.4], [3.0, p0_end + 1.8], 0.0, 9.0));
        assert!(gg.consolidate_plane([3.0, p0_end - 0.4], [3.0, p0_end + 1.8], 0.0, 9.2));
        assert_eq!(
            gg.active_plane_count(),
            3,
            "continuation past MAX_SPAN_M must confirm as a separate adjacent plane"
        );
    }

    // CameraModel2d::scaled_to must align CameraInfo intrinsics to downsampled SemanticImage
    // masks, with_map_body must honor 6-DoF body pitch on ramps, and prune() must expire planes
    // without requiring new semantic frames.
    #[test]
    fn camera_scale_pitch_and_prune() {
        let intr_hd = DepthIntrinsics {
            width: 1280,
            height: 720,
            fx: 920.0,
            fy: 920.0,
            cx: 640.0,
            cy: 360.0,
            depth_scale: 0.001,
        };
        let cam_hd = CameraModel2d::from_intrinsics_and_extrinsic(
            &intr_hd,
            [0.25, 0.0, 0.12, -FRAC_PI_2, 0.0, -FRAC_PI_2],
            true,
        );
        let cam_q = cam_hd.scaled_to(320, 180);
        let pt = [3.25, 0.60, 0.90];
        let (u_hd, v_hd, z_hd) = cam_hd.project_world(pt, [0.0, 0.0, 0.45], 0.0).unwrap();
        let (u_q, v_q, z_q) = cam_q.project_world(pt, [0.0, 0.0, 0.45], 0.0).unwrap();
        assert!((u_q - 0.25 * u_hd).abs() < 1e-6);
        assert!((v_q - 0.25 * v_hd).abs() < 1e-6);
        assert!((z_q - z_hd).abs() < 1e-6);

        // 15-deg nose-up ramp tilt (REP-103 negative +Y Euler pitch) lowers a level target's
        // image coordinate significantly (larger v).
        let map_body_pitched = transform_from_xyz_rpy([0.0, 0.0, 0.45, 0.0, -15.0_f64.to_radians(), 0.0]);
        let cam_pitched = cam_hd.with_map_body(map_body_pitched);
        let (_, v_flat, _) = cam_hd.project_world([3.25, 0.0, 0.57], [0.0, 0.0, 0.45], 0.0).unwrap();
        let (_, v_ramp, _) = cam_pitched
            .project_world([3.25, 0.0, 0.57], [0.0, 0.0, 0.45], 0.0)
            .unwrap();
        assert!(
            v_ramp - v_flat > 200.0,
            "15-deg nose-up body pitch must shift v downward by >200 px at fx=920: flat={v_flat:.1} ramp={v_ramp:.1}"
        );

        let mut gg = GlassGuardDetector::default();
        assert!(!gg.consolidate_plane([3.0, -1.0], [3.0, 1.0], 0.0, 1.0));
        assert!(gg.consolidate_plane([3.0, -1.0], [3.0, 1.0], 0.0, 1.2));
        gg.rebuild_flat();
        assert_eq!(gg.active_plane_count(), 1);
        assert!(!gg.points().is_empty());
        assert!(gg.prune([0.0, 0.0, 0.45], 30.0));
        assert_eq!(gg.active_plane_count(), 0);
        assert!(gg.points().is_empty());
    }
}
