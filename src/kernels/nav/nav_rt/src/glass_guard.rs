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

use crate::depth_supplement::{transform_from_xyz_rpy, DepthFrame, DepthIntrinsics};
use crate::specular_glass::DEFAULT_SPEC_INTENSITY_MIN;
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

    /// Unproject pixel `(u, v)` into a world-frame `(origin, unit_dir)` ray matching `project_world`.
    #[inline]
    pub fn unproject_ray_world(
        &self,
        u: f64,
        v: f64,
        robot_pos: [f64; 3],
        robot_yaw: f64,
    ) -> Option<([f64; 3], [f64; 3])> {
        if !(self.fx.is_finite()
            && self.fy.is_finite()
            && self.fx > 1.0
            && self.fy > 1.0
            && u.is_finite()
            && v.is_finite())
        {
            return None;
        }
        let rx = (u - self.cx) / self.fx;
        let ry = (v - self.cy) / self.fy;
        let (origin, dir) = if let Some(cfw) = self.cam_from_world {
            let wfc = cfw.inverse();
            let o = wfc.transform_point([0.0, 0.0, 0.0]);
            let p1 = wfc.transform_point([rx, ry, 1.0]);
            (o, [p1[0] - o[0], p1[1] - o[1], p1[2] - o[2]])
        } else if let Some(cfb) = self.cam_from_body {
            let bfc = cfb.inverse();
            let ob = bfc.transform_point([0.0, 0.0, 0.0]);
            let p1b = bfc.transform_point([rx, ry, 1.0]);
            let db = [p1b[0] - ob[0], p1b[1] - ob[1], p1b[2] - ob[2]];
            let (sy, cy) = robot_yaw.sin_cos();
            let o = [
                robot_pos[0] + ob[0] * cy - ob[1] * sy,
                robot_pos[1] + ob[0] * sy + ob[1] * cy,
                robot_pos[2] + ob[2],
            ];
            let d = [db[0] * cy - db[1] * sy, db[0] * sy + db[1] * cy, db[2]];
            (o, d)
        } else {
            let (sy, cy) = robot_yaw.sin_cos();
            let o = [
                robot_pos[0] + self.mount_xyz[0] * cy - self.mount_xyz[1] * sy,
                robot_pos[1] + self.mount_xyz[0] * sy + self.mount_xyz[1] * cy,
                robot_pos[2] + self.mount_xyz[2],
            ];
            let (csy, ccy) = (robot_yaw + self.mount_yaw).sin_cos();
            let d = [ccy + rx * csy, csy - rx * ccy, -ry];
            (o, d)
        };
        let norm = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
        if !norm.is_finite() || norm <= 1e-9 {
            return None;
        }
        Some((origin, [dir[0] / norm, dir[1] / norm, dir[2] / norm]))
    }
}

/// Wire topic published by `PerceptionModule` for 2D glass observations (`glass_observation_v1`).
pub const GLASS_OBSERVATION_TOPIC: &str = "rt/perception/glass_observation";
pub const GLASS_OBSERVATION_SCHEMA: &str = "glass_observation_v1";

/// 2D glass instance observation carrying bbox plus optional pixel contour & decoded RLE mask.
#[derive(Clone, Debug)]
pub struct GlassInstanceObs {
    pub mask: GlassMask2d,
    /// Per-column bottom-most mask pixel `(u, v)` in camera image coordinates.
    pub bottom_edge_uv: Vec<(f64, f64)>,
    pub mask_w: u32,
    pub mask_h: u32,
    /// Decoded row-major binary mask (`mask_w * mask_h`, 0 or 1).
    pub mask_bits: Vec<u8>,
    pub is_real_prediction: bool,
}

impl GlassInstanceObs {
    pub fn from_mask(mask: GlassMask2d) -> Self {
        Self {
            mask,
            bottom_edge_uv: Vec::new(),
            mask_w: 0,
            mask_h: 0,
            mask_bits: Vec::new(),
            is_real_prediction: false,
        }
    }

    #[inline]
    fn contains_eroded_uv(&self, u: f64, v: f64, img_w: f64, img_h: f64) -> bool {
        if self.mask_bits.is_empty() || self.mask_w < 3 || self.mask_h < 3 || img_w <= 0.0 || img_h <= 0.0 {
            return u >= self.mask.u_min
                && u <= self.mask.u_max
                && v >= self.mask.v_min
                && v <= self.mask.v_max;
        }
        let mw = self.mask_w as usize;
        let mh = self.mask_h as usize;
        let mx = ((u * mw as f64 / img_w).floor() as isize).clamp(0, (mw - 1) as isize) as usize;
        let my = ((v * mh as f64 / img_h).floor() as isize).clamp(0, (mh - 1) as isize) as usize;
        if self.mask_bits[my * mw + mx] == 0 {
            return false;
        }
        if mx == 0 || mx + 1 >= mw || my == 0 || my + 1 >= mh {
            return false;
        }
        self.mask_bits[my * mw + (mx - 1)] != 0
            && self.mask_bits[my * mw + (mx + 1)] != 0
            && self.mask_bits[(my - 1) * mw + mx] != 0
            && self.mask_bits[(my + 1) * mw + mx] != 0
    }
}

/// Decoded `glass_observation_v1` message from `rt/perception/glass_observation`.
#[derive(Clone, Debug)]
pub struct DecodedGlassObs {
    pub stamp_s: f64,
    pub depth_stamp_s: Option<f64>,
    pub source_generation: i64,
    pub image_w: u32,
    pub image_h: u32,
    pub intrinsics: Option<DepthIntrinsics>,
    pub instances: Vec<GlassInstanceObs>,
}

/// Unfiltered raw `DepthFrame` context used for frameless glass hole-contrast and far-depth checks.
#[derive(Clone, Copy)]
pub struct DepthGlassContext<'a> {
    pub frame: &'a DepthFrame,
    pub fallback_scale: f64,
}

/// Short-term caution segment for frameless `G ∧ T` hypotheses lacking an independent positive cue.
/// Never promoted to a 25 s hard wall; caps forward approach speed to `0.30 m/s`.
#[derive(Clone, Copy, Debug)]
pub struct GlassCautionZone {
    pub p0: [f64; 2],
    pub p1: [f64; 2],
    pub tx: f64,
    pub ty: f64,
    pub len_m: f64,
    pub ground_z: f64,
    pub expires_s: f64,
}

/// Evaluate whether any active caution zone ahead of the robot warrants a `0.30 m/s` speed cap.
pub fn caution_speed_cap_for_zones(
    zones: &[GlassCautionZone],
    robot_pos: [f64; 3],
    robot_yaw: f64,
    mono_s: f64,
) -> Option<f64> {
    if zones.is_empty() || !mono_s.is_finite() || !robot_yaw.is_finite() {
        return None;
    }
    let (sy, cy) = robot_yaw.sin_cos();
    for z in zones {
        if mono_s > z.expires_s || (robot_pos[2] - (z.ground_z + 0.35)).abs() > 0.85 {
            continue;
        }
        let along = (robot_pos[0] - z.p0[0]) * z.tx + (robot_pos[1] - z.p0[1]) * z.ty;
        if along < -0.45 || along > z.len_m + 0.45 {
            continue;
        }
        let mut nx = -z.ty;
        let mut ny = z.tx;
        let sd = (robot_pos[0] - z.p0[0]) * nx + (robot_pos[1] - z.p0[1]) * ny;
        if sd < 0.0 {
            nx = -nx;
            ny = -ny;
        }
        let dist = sd.abs();
        if dist <= 1.80 {
            // Heading points toward the caution plane (`cos(heading, -normal) > 0.20`).
            let toward = -(cy * nx + sy * ny);
            if toward > 0.20 || dist <= 0.75 {
                return Some(0.30);
            }
        }
    }
    None
}

fn decode_rle_mask_and_contour(
    runs: &[Value],
    mask_w: u32,
    mask_h: u32,
    img_w: f64,
    img_h: f64,
) -> Option<(Vec<u8>, Vec<(f64, f64)>)> {
    if !(3..=640).contains(&mask_w) || !(3..=480).contains(&mask_h) {
        return None;
    }
    let mw = mask_w as usize;
    let mh = mask_h as usize;
    let total = mw.checked_mul(mh)?;
    let mut bits = vec![0u8; total];
    let mut cursor = 0usize;
    let mut val = 0u8;
    for r in runs {
        let len = usize::try_from(r.as_u64()?).ok()?;
        if cursor.checked_add(len)? > total {
            return None;
        }
        if val != 0 && len > 0 {
            bits[cursor..cursor + len].fill(1);
        }
        cursor += len;
        val ^= 1;
    }
    if cursor != total {
        return None;
    }
    let scale_x = img_w / mw as f64;
    let scale_y = img_h / mh as f64;
    let col_step = (mw / 96).max(1);
    let mut bottom = Vec::with_capacity(mw.min(96));
    for mx in (0..mw).step_by(col_step) {
        let mut count = 0usize;
        let mut max_y = 0usize;
        for my in 0..mh {
            if bits[my * mw + mx] != 0 {
                count += 1;
                max_y = my;
            }
        }
        // Exclude columns touching top/bottom mask borders so cropped FOV edges
        // are never mistaken for the physical floor-contact line after downsampling.
        if count >= 2 && max_y > 0 && max_y + 1 < mh {
            bottom.push(((mx as f64 + 0.5) * scale_x, (max_y as f64 + 0.5) * scale_y));
        }
    }
    Some((bits, bottom))
}

/// Decode compact JSON `glass_observation_v1` payload published by `PerceptionModule`.
/// Rejects invalid schemas, zero/non-finite timestamps, and malformed RLE masks.
pub fn decode_glass_observation_json(bytes: &[u8]) -> Option<DecodedGlassObs> {
    let root: Value = serde_json::from_slice(bytes).ok()?;
    if root.get("schema").and_then(Value::as_str)? != GLASS_OBSERVATION_SCHEMA {
        return None;
    }
    let stamp_s = root.get("stamp_s").and_then(Value::as_f64)?;
    if !stamp_s.is_finite() || stamp_s <= 0.0 {
        return None;
    }
    let depth_stamp_s = root
        .get("depth_stamp_s")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0);
    let source_generation = root
        .get("source_generation")
        .and_then(Value::as_i64)
        .unwrap_or(0);
    let image_w = root.get("image_w").and_then(Value::as_u64).and_then(|v| u32::try_from(v).ok())?;
    let image_h = root.get("image_h").and_then(Value::as_u64).and_then(|v| u32::try_from(v).ok())?;
    if image_w < 3 || image_h < 3 {
        return None;
    }
    let intrinsics = root.get("intrinsics").and_then(|intr| {
        let w = intr.get("width")?.as_u64().and_then(|v| u32::try_from(v).ok())?;
        let h = intr.get("height")?.as_u64().and_then(|v| u32::try_from(v).ok())?;
        let fx = intr.get("fx")?.as_f64()?;
        let fy = intr.get("fy")?.as_f64()?;
        let cx = intr.get("cx")?.as_f64()?;
        let cy = intr.get("cy")?.as_f64()?;
        let depth_scale = intr
            .get("depth_scale")
            .and_then(Value::as_f64)
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(0.0);
        let d = DepthIntrinsics {
            width: w,
            height: h,
            fx,
            fy,
            cx,
            cy,
            depth_scale,
        };
        d.is_valid().then_some(d)
    });
    let max_w = image_w as f64;
    let max_h = image_h as f64;
    let mut instances = Vec::new();
    if let Some(arr) = root.get("instances").and_then(Value::as_array) {
        for item in arr.iter().take(MAX_SEMANTIC_MASKS) {
            let label = item.get("label").and_then(Value::as_str).unwrap_or("");
            if !is_glass_label(label) {
                continue;
            }
            let Some(mask) = parse_bbox_entry(item, max_w, max_h) else {
                continue;
            };
            let mask_w = item
                .get("mask_w")
                .and_then(Value::as_u64)
                .and_then(|v| u32::try_from(v).ok())
                .unwrap_or(0);
            let mask_h = item
                .get("mask_h")
                .and_then(Value::as_u64)
                .and_then(|v| u32::try_from(v).ok())
                .unwrap_or(0);
            let (mask_bits, bottom_edge_uv) = item
                .get("mask_rle")
                .and_then(Value::as_array)
                .and_then(|runs| decode_rle_mask_and_contour(runs, mask_w, mask_h, max_w, max_h))
                .unwrap_or_default();
            let (mw, mh) = if mask_bits.is_empty() { (0, 0) } else { (mask_w, mask_h) };
            instances.push(GlassInstanceObs {
                mask,
                bottom_edge_uv,
                mask_w: mw,
                mask_h: mh,
                mask_bits,
                is_real_prediction: true,
            });
        }
    }
    Some(DecodedGlassObs {
        stamp_s,
        depth_stamp_s,
        source_generation,
        image_w,
        image_h,
        intrinsics,
        instances,
    })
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
    decode_semantic_instances(img, default_glass_class_id, camera)
        .into_iter()
        .map(|inst| inst.mask)
        .collect()
}

pub(crate) fn decode_semantic_instances(
    img: &msg::SemanticImage,
    default_glass_class_id: u32,
    camera: Option<&mut CameraModel2d>,
) -> Vec<GlassInstanceObs> {
    let w = img.width as usize;
    let h = img.height as usize;
    if w < 3 || h < 3 {
        return Vec::new();
    }
    let max_w = w as f64;
    let max_h = h as f64;
    let mut instances = Vec::new();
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
                    if instances.len() >= MAX_SEMANTIC_MASKS {
                        break;
                    }
                    if let Some(m) = parse_bbox_entry(item, max_w, max_h) {
                        instances.push(GlassInstanceObs::from_mask(m));
                    }
                }
            }
            if let Some(arr) = meta.get("detections").and_then(Value::as_array) {
                for item in arr {
                    if instances.len() >= MAX_SEMANTIC_MASKS {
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
                            instances.push(GlassInstanceObs::from_mask(m));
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

    if !instances.is_empty() || glass_class_ids.is_empty() {
        return instances;
    }

    let n_pix = w.saturating_mul(h);
    if img.class_ids.len() < n_pix {
        return instances;
    }
    let has_inst = img.instance_ids.len() >= n_pix;
    let has_valid = img.valid_mask.len() >= n_pix;
    let stride = if w >= 160 && h >= 120 { 2usize } else { 1usize };
    struct BoxAcc {
        u0: usize,
        u1: usize,
        v0: usize,
        v1: usize,
        count: usize,
        bottom: Vec<(f64, f64)>,
    }
    let mut boxes: HashMap<(u32, u32), BoxAcc> = HashMap::new();
    // Without instance IDs, a single class box can bridge an open doorway.
    // Scan columns in order and retain separate runs for disconnected panes.
    let mut entries: Vec<BoxAcc> = Vec::new();
    let mut col_bot: HashMap<(u32, u32), (usize, usize)> = HashMap::new();
    for u in (0..w).step_by(stride) {
        col_bot.clear();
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
            col_bot
                .entry((cid, inst))
                .and_modify(|(c, vmax)| {
                    *c += 1;
                    *vmax = (*vmax).max(v);
                })
                .or_insert((1, v));
            boxes
                .entry((cid, inst))
                .and_modify(|b| {
                    if inst == 0 && u > b.u1 + stride {
                        let prev = std::mem::replace(
                            b,
                            BoxAcc {
                                u0: u,
                                u1: u,
                                v0: v,
                                v1: v,
                                count: 1,
                                bottom: Vec::new(),
                            },
                        );
                        entries.push(prev);
                        return;
                    }
                    b.u1 = u;
                    b.v0 = b.v0.min(v);
                    b.v1 = b.v1.max(v);
                    b.count += 1;
                })
                .or_insert_with(|| BoxAcc {
                    u0: u,
                    u1: u,
                    v0: v,
                    v1: v,
                    count: 1,
                    bottom: Vec::new(),
                });
        }
        for (key, (col_cnt, vmax)) in &col_bot {
            if *col_cnt >= 2 && *vmax > 0 && *vmax + stride < h {
                if let Some(b) = boxes.get_mut(key) {
                    b.bottom.push((
                        u as f64 + 0.5 * stride as f64,
                        *vmax as f64 + 0.5 * stride as f64,
                    ));
                }
            }
        }
    }
    entries.extend(boxes.into_values());
    entries.sort_by(|a, b| b.count.cmp(&a.count));
    for acc in entries.into_iter().take(MAX_SEMANTIC_MASKS) {
        if acc.count < 12 {
            continue;
        }
        let bottom = if acc.bottom.len() > 96 {
            let last = acc.bottom.len() - 1;
            (0..96).map(|i| acc.bottom[(i * last) / 95]).collect()
        } else {
            acc.bottom
        };
        instances.push(GlassInstanceObs {
            mask: GlassMask2d {
                u_min: acc.u0 as f64,
                u_max: (acc.u1 + stride).min(w) as f64,
                v_min: acc.v0 as f64,
                v_max: (acc.v1 + stride).min(h) as f64,
                confidence: 0.90,
            },
            bottom_edge_uv: bottom,
            mask_w: 0,
            mask_h: 0,
            mask_bits: Vec::new(),
            is_real_prediction: false,
        });
    }
    instances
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
    frameless: bool,
    left_confirmed_edge: bool,
    right_confirmed_edge: bool,
    first_obs_s: f64,
    last_obs_s: f64,
    expires_s: f64,
    points: Vec<[f64; 3]>,
}

#[derive(Clone, Copy)]
struct DepthInteriorMetrics {
    r_invalid_in: f64,
    delta_r_invalid: f64,
    r_far: f64,
    r_on_plane: f64,
    r_front: f64,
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

/// Verified multi-view depth-free 3D glass plane detector (`GlassGuard`, arXiv:2610.02110)
/// extended with frameless floor-contact RGB-D+LiDAR fusion and `G ∧ T ∧ P` 3-tier gating.
pub struct GlassGuardDetector {
    enabled: bool,
    spec_intensity_min: f32,
    last_body: Option<[f64; 3]>,
    planes: Vec<TrackedGlassPlane>,
    caution_zones: Vec<GlassCautionZone>,
    flat_points: Vec<[f64; 3]>,
    confirmed_total: u64,
    rev: u64,
    proj_scratch: Vec<ProjectedLidar>,
}

impl Default for GlassGuardDetector {
    fn default() -> Self {
        Self {
            enabled: true,
            spec_intensity_min: DEFAULT_SPEC_INTENSITY_MIN,
            last_body: None,
            planes: Vec::new(),
            caution_zones: Vec::new(),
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
    const MIN_FRAMELESS_CONFIRM_OBS: u32 = 3;
    const MIN_FRAMELESS_SPAN_S: f64 = 0.20;
    const MIN_VIEW_GAP_S: f64 = 0.08;
    const TENTATIVE_TTL_S: f64 = 1.5;
    const CONFIRMED_TTL_S: f64 = 25.0;
    const CAUTION_TTL_S: f64 = 1.2;
    const MAX_PLANES: usize = 12;
    const MAX_CAUTION_ZONES: usize = 8;

    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
        if !enabled {
            self.clear();
        }
    }

    pub fn set_spec_intensity_min(&mut self, threshold: f32) {
        if threshold.is_finite() && threshold > 0.0 {
            self.spec_intensity_min = threshold.clamp(1.0, 65535.0);
        }
    }

    pub fn clear(&mut self) {
        self.last_body = None;
        self.caution_zones.clear();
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
    pub fn caution_zones(&self) -> &[GlassCautionZone] {
        &self.caution_zones
    }

    #[inline]
    pub fn caution_speed_cap_mps(
        &self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        mono_s: f64,
    ) -> Option<f64> {
        caution_speed_cap_for_zones(&self.caution_zones, robot_pos, robot_yaw, mono_s)
    }

    #[inline]
    pub fn rev(&self) -> u64 {
        self.rev
    }

    #[inline]
    pub fn active_plane_count(&self) -> usize {
        self.planes.iter().filter(|p| p.confirmed).count()
    }

    pub fn active_segments(&self) -> Vec<[f64; 6]> {
        self.planes
            .iter()
            .filter(|p| p.confirmed)
            .map(|p| {
                let (mut z_lo, mut z_hi) = (f64::INFINITY, f64::NEG_INFINITY);
                for pt in &p.points {
                    z_lo = z_lo.min(pt[2]);
                    z_hi = z_hi.max(pt[2]);
                }
                if !z_lo.is_finite() || !z_hi.is_finite() {
                    z_lo = p.ground_z;
                    z_hi = p.ground_z + 1.5;
                }
                [p.p0[0], p.p0[1], z_lo, p.p1[0], p.p1[1], z_hi]
            })
            .collect()
    }

    #[inline]
    pub fn confirmed_total(&self) -> u64 {
        self.confirmed_total
    }

    /// Prune expired or robot-traversed glass planes and caution zones without a new semantic frame.
    pub fn prune(&mut self, robot_pos: [f64; 3], mono_s: f64) -> bool {
        if !self.enabled || (self.planes.is_empty() && self.caution_zones.is_empty()) || !mono_s.is_finite() {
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
        let obs: Vec<GlassInstanceObs> = masks.iter().copied().map(GlassInstanceObs::from_mask).collect();
        self.ingest_observations_and_scan(
            robot_pos,
            robot_yaw,
            ground_z,
            camera,
            &obs,
            scan_points,
            point_stride,
            None,
            None,
            mono_s,
        )
    }

    /// Ingest rich 2D glass observations (bbox + optional bottom-edge contour & RLE mask) with
    /// live LiDAR points, optional true-intensity `scan_xyzi` (`P_lidar`), and optional raw
    /// `DepthFrame` (`DepthGlassContext`) for frameless RGB-D+LiDAR verification.
    #[allow(clippy::too_many_arguments)]
    pub fn ingest_observations_and_scan(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        ground_z: f64,
        camera: &CameraModel2d,
        instances: &[GlassInstanceObs],
        scan_points: &[f32],
        point_stride: usize,
        scan_xyzi: Option<&[[f32; 4]]>,
        depth_ctx: Option<DepthGlassContext<'_>>,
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
        if instances.is_empty() || (scan_points.len() < point_stride && depth_ctx.is_none()) {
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

        let has_contours = instances.iter().any(|inst| inst.bottom_edge_uv.len() >= 6);
        if self.proj_scratch.is_empty() && !has_contours {
            if changed {
                self.rebuild_flat();
                self.rev = self.rev.wrapping_add(1);
            }
            return changed;
        }
        let need_ground = has_contours || scan_xyzi.is_some();
        let ground_plane = need_ground
            .then(|| fit_local_ground_plane(scan_points, point_stride, robot_pos, ground_z));

        // 2. For each 2D glass instance, solve 3D plane geometry (framed jambs first, else
        //    frameless floor-contact solver), verify transparency `T`, and gate by `G ∧ T ∧ P`.
        let sx = camera.width / 640.0;
        let sy = camera.height / 480.0;
        let v_pad = 12.0 * sy;
        // (p0, p1, frameless, left_confirmed_edge, right_confirmed_edge)
        let mut accepted: Vec<([f64; 2], [f64; 2], bool, bool, bool)> = Vec::new();
        let mut cautions: Vec<([f64; 2], [f64; 2])> = Vec::new();

        for inst in instances {
            let mask = inst.mask;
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
                    robot_pos,
                    robot_yaw,
                    ground_z,
                    camera,
                    inst,
                    [u0, u1, v0, v1],
                    depth_ctx,
                    mono_s,
                );
            }
            let border_px = (0.11 * mw).clamp(10.0 * sx, 34.0 * sx);
            let p_left_jamb = self.extract_edge_anchor(u0, border_px, v0 - v_pad, v1 + v_pad);
            let p_right_jamb = self.extract_edge_anchor(u1, border_px, v0 - v_pad, v1 + v_pad);

            if let (Some(p_left), Some(p_right)) = (p_left_jamb, p_right_jamb) {
                // Tier 1: Framed jamb-anchored geometry (`G_jamb ∧ T`).
                if !self.check_framed_pair(
                    p_left, p_right, u0, u1, v0, v1, ground_z, robot_pos, robot_yaw, camera, inst,
                    depth_ctx,
                ) {
                    continue;
                }
                if inst.is_real_prediction {
                    // On real detections, two jambs + behind wall match an open doorway too;
                    // require an independent in-plane LiDAR cue before locking a 25 s hard wall.
                    let gp = ground_plane.unwrap_or(([0.0, 0.0, 1.0], -ground_z, false));
                    let has_pos_cue = scan_xyzi.is_some_and(|xyzi| {
                        has_coplanar_positive_lidar_cue(
                            p_left,
                            p_right,
                            gp,
                            xyzi,
                            self.spec_intensity_min,
                        )
                    });
                    if has_pos_cue {
                        accepted.push((p_left, p_right, false, true, true));
                    } else {
                        cautions.push((p_left, p_right));
                    }
                } else {
                    accepted.push((p_left, p_right, false, true, true));
                }
                continue;
            }

            // Frameless / partially framed floor-contact 3D plane solver.
            let Some(gp) = ground_plane else {
                continue;
            };
            if inst.bottom_edge_uv.len() < 6 {
                continue;
            }
            let Some((mut p_left, mut p_right)) = fit_frameless_floor_segment(
                &inst.bottom_edge_uv,
                camera,
                robot_pos,
                robot_yaw,
                (gp.0, gp.1),
                depth_ctx,
            ) else {
                continue;
            };
            let mut left_edge = false;
            let mut right_edge = false;
            let fdx = p_right[0] - p_left[0];
            let fdy = p_right[1] - p_left[1];
            let flen = fdx.hypot(fdy).max(1e-6);
            let fnx = -fdy / flen;
            let fny = fdx / flen;
            if let Some(jl) = p_left_jamb {
                if ((jl[0] - p_left[0]) * fnx + (jl[1] - p_left[1]) * fny).abs() <= 0.15 {
                    p_left = jl;
                    left_edge = true;
                }
            }
            if let Some(jr) = p_right_jamb {
                if ((jr[0] - p_left[0]) * fnx + (jr[1] - p_left[1]) * fny).abs() <= 0.15 {
                    p_right = jr;
                    right_edge = true;
                }
            }
            // Confirm a non-jamb edge only when clearly inside the image FOV (never FOV-clipped).
            if u0 <= 4.0 {
                left_edge = false;
            }
            if u1 >= camera.width - 4.0 {
                right_edge = false;
            }
            if !self.check_reprojection_bounds(p_left, p_right, u0, u1, ground_z, robot_pos, robot_yaw, camera) {
                continue;
            }
            if !self.verify_interior_transparent_ext(
                p_left, p_right, u0, u1, v0, v1, robot_pos, robot_yaw, camera, inst, depth_ctx,
            ) {
                continue;
            }
            // Independent in-plane positive cue `P`: coplanar specular glint or narrow raised rail.
            // Structural jambs refine endpoints (`G`) but do not independently prove closed glass.
            let has_pos_cue = scan_xyzi.is_some_and(|xyzi| {
                has_coplanar_positive_lidar_cue(
                    p_left,
                    p_right,
                    gp,
                    xyzi,
                    self.spec_intensity_min,
                )
            });
            if has_pos_cue {
                accepted.push((p_left, p_right, true, left_edge, right_edge));
            } else {
                // `G ∧ T` without `P` (possible open doorway or 100% zero-return frameless AR glass):
                // emit short-term caution speed cap only, NEVER a 25 s hard wall.
                cautions.push((p_left, p_right));
            }
        }

        for (p0, p1, frameless, left_edge, right_edge) in accepted {
            let (pts_changed, confirmed) = self.consolidate_plane_ext(
                p0, p1, ground_z, mono_s, frameless, left_edge, right_edge,
            );
            if pts_changed {
                changed = true;
            }
            if confirmed {
                self.clear_caution_for_plane(p0, p1, ground_z);
            } else {
                // Keep speed-cap protection active while tentative candidates await confirmation.
                self.record_caution_zone(p0, p1, ground_z, mono_s);
            }
        }
        for (p0, p1) in cautions {
            self.record_caution_zone(p0, p1, ground_z, mono_s);
        }

        if changed {
            self.rebuild_flat();
            self.rev = self.rev.wrapping_add(1);
        }
        changed
    }

    #[allow(clippy::too_many_arguments)]
    fn check_reprojection_bounds(
        &self,
        p_left: [f64; 2],
        p_right: [f64; 2],
        u0: f64,
        u1: f64,
        ground_z: f64,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        camera: &CameraModel2d,
    ) -> bool {
        let span = (p_right[0] - p_left[0]).hypot(p_right[1] - p_left[1]);
        if !(Self::MIN_SPAN_M..=Self::MAX_SPAN_M).contains(&span) {
            return false;
        }
        let Some((ul_p, _, zl)) =
            camera.project_world([p_left[0], p_left[1], ground_z + 0.55], robot_pos, robot_yaw)
        else {
            return false;
        };
        let Some((ur_p, _, zr)) =
            camera.project_world([p_right[0], p_right[1], ground_z + 0.55], robot_pos, robot_yaw)
        else {
            return false;
        };
        let p_lo = ul_p.min(ur_p).clamp(0.0, camera.width);
        let p_hi = ul_p.max(ur_p).clamp(0.0, camera.width);
        let inter = (p_hi.min(u1) - p_lo.max(u0)).max(0.0);
        let union = (p_hi.max(u1) - p_lo.min(u0)).max(1e-6);
        if inter / union < Self::MIN_PROJECTIVE_IOU {
            return false;
        }
        let max_z = zl.max(zr);
        max_z <= Self::MAX_ANCHOR_RANGE_M && span <= 1.35 * max_z + 0.80
    }

    #[allow(clippy::too_many_arguments)]
    fn check_framed_pair(
        &self,
        p_left: [f64; 2],
        p_right: [f64; 2],
        u0: f64,
        u1: f64,
        v0: f64,
        v1: f64,
        ground_z: f64,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        camera: &CameraModel2d,
        inst: &GlassInstanceObs,
        depth_ctx: Option<DepthGlassContext<'_>>,
    ) -> bool {
        if !self.check_reprojection_bounds(
            p_left, p_right, u0, u1, ground_z, robot_pos, robot_yaw, camera,
        ) {
            return false;
        }
        // Reject hallucinated masks in open corridors that merely pair two featureless
        // parallel corridor side walls with zero 3D jamb/mullion/corner discontinuity.
        let left_smooth_wall = self.is_continuous_side_wall(p_left, p_right);
        let right_smooth_wall = self.is_continuous_side_wall(p_right, p_left);
        if left_smooth_wall && right_smooth_wall {
            return false;
        }
        self.verify_interior_transparent_ext(
            p_left, p_right, u0, u1, v0, v1, robot_pos, robot_yaw, camera, inst, depth_ctx,
        )
    }

    // At close range the jambs leave the image before the pane does. Only
    // refresh existing geometry when its visible span and transmitted rays agree.
    #[allow(clippy::too_many_arguments)]
    fn refresh_cropped(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        ground_z: f64,
        camera: &CameraModel2d,
        inst: &GlassInstanceObs,
        [u0, u1, v0, v1]: [f64; 4],
        depth_ctx: Option<DepthGlassContext<'_>>,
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
                && self.verify_interior_transparent_ext(
                    p.p0, p.p1, u0, u1, v0, v1, robot_pos, robot_yaw, camera, inst, depth_ctx,
                )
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

    /// Verify LiDAR rays + optional raw RGB-D depth through the mask interior match transparent
    /// glass (rejecting opaque walls, matte-black LiDAR-visible walls, foreground occluders,
    /// whole-frame sunlight dropout, and empty corridor air).
    #[allow(clippy::too_many_arguments)]
    fn verify_interior_transparent_ext(
        &self,
        p0: [f64; 2],
        p1: [f64; 2],
        u0: f64,
        u1: f64,
        v0: f64,
        v1: f64,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        camera: &CameraModel2d,
        inst: &GlassInstanceObs,
        depth_ctx: Option<DepthGlassContext<'_>>,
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

        // Reject if blocked by a closer foreground obstacle or if LiDAR sees a solid opaque surface
        // (including matte black walls that drop out in RGB-D IR but reflect LiDAR across >= 4 bins).
        if front_hits >= 4 || (on_plane_bins.count_ones() >= 4 && on_plane_hits >= 8) {
            return false;
        }
        let depth_m = depth_ctx.and_then(|dctx| {
            evaluate_depth_interior(
                p0, nx, ny, u0, u1, v0, v1, robot_pos, robot_yaw, camera, inst, dctx,
            )
        });
        if let Some(dm) = depth_m {
            // Solid/opaque surface in RGB-D depth or foreground occluder -> reject unconditionally.
            if dm.r_on_plane >= 0.30 || dm.r_front >= 0.35 {
                return false;
            }
            if behind_hits >= 2 || dm.r_far >= 0.22 {
                return true;
            }
            // Selective interior depth dropout relative to exterior ring (rejects whole-frame
            // sunlight dropout where exterior ring is also invalid -> delta_r_invalid ~ 0).
            return dm.delta_r_invalid >= 0.35
                && dm.r_invalid_in >= 0.55
                && dm.r_on_plane <= 0.10
                && on_plane_bins.count_ones() <= 2;
        }
        // Without raw depth frame, require verified LiDAR transmission behind the transparent pane.
        behind_hits >= 2
    }

    #[cfg_attr(not(test), allow(dead_code))]
    fn consolidate_plane(
        &mut self,
        p0: [f64; 2],
        p1: [f64; 2],
        ground_z: f64,
        mono_s: f64,
    ) -> bool {
        self.consolidate_plane_ext(p0, p1, ground_z, mono_s, false, true, true).0
    }

    /// Returns `(confirmed_points_changed, is_confirmed)`.
    #[allow(clippy::too_many_arguments)]
    fn consolidate_plane_ext(
        &mut self,
        p0: [f64; 2],
        p1: [f64; 2],
        ground_z: f64,
        mono_s: f64,
        frameless: bool,
        left_confirmed_edge: bool,
        right_confirmed_edge: bool,
    ) -> (bool, bool) {
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let len = dx.hypot(dy);
        if len < Self::MIN_SPAN_M {
            return (false, false);
        }
        let tx = dx / len;
        let ty = dy / len;
        let mid = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])];

        for pl in &mut self.planes {
            // Preserve stacked multi-floor glass walls as independent 3D planes.
            if (ground_z - pl.ground_z).abs() > 0.80 {
                continue;
            }
            let dot_signed = pl.tx * tx + pl.ty * ty;
            let dot = dot_signed.abs();
            let strict_frameless = frameless && pl.frameless;
            let min_dot = if strict_frameless { 0.996 } else { 0.90 };
            if dot < min_dot {
                continue;
            }
            let pl_nx = -pl.ty;
            let pl_ny = pl.tx;
            let perp = ((mid[0] - pl.p0[0]) * pl_nx + (mid[1] - pl.p0[1]) * pl_ny).abs();
            let max_perp = if strict_frameless { 0.08 } else { 0.35 };
            if perp > max_perp {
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
            if !frameless {
                pl.frameless = false;
            }
            let (l_edge, r_edge) = if dot_signed >= 0.0 {
                (left_confirmed_edge, right_confirmed_edge)
            } else {
                (right_confirmed_edge, left_confirmed_edge)
            };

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
            // Bind edge-confirmation flags to the observation that owns each endpoint.
            let new_left_edge = if new_lo < -0.02 {
                l_edge
            } else if lo <= 0.02 {
                pl.left_confirmed_edge || l_edge
            } else {
                pl.left_confirmed_edge
            };
            let new_right_edge = if new_hi > prev_len + 0.02 {
                r_edge
            } else if hi >= prev_len - 0.02 {
                pl.right_confirmed_edge || r_edge
            } else {
                pl.right_confirmed_edge
            };
            let geom_changed = new_lo.abs() > 0.02
                || (new_hi - prev_len).abs() > 0.02
                || (ground_z - prev_gz).abs() > 0.03
                || (pl.left_confirmed_edge, pl.right_confirmed_edge) != (new_left_edge, new_right_edge);
            pl.left_confirmed_edge = new_left_edge;
            pl.right_confirmed_edge = new_right_edge;
            if geom_changed {
                let base = pl.p0;
                pl.p0 = [base[0] + new_lo * pl.tx, base[1] + new_lo * pl.ty];
                pl.p1 = [base[0] + new_hi * pl.tx, base[1] + new_hi * pl.ty];
                pl.len_m = (new_hi - new_lo).clamp(Self::MIN_SPAN_M, Self::MAX_SPAN_M);
                pl.ground_z = ground_z;
            }

            let was_confirmed = pl.confirmed;
            let ready_to_confirm = if pl.frameless {
                pl.obs_count >= Self::MIN_FRAMELESS_CONFIRM_OBS
                    && (mono_s - pl.first_obs_s) >= Self::MIN_FRAMELESS_SPAN_S - 1e-6
            } else {
                pl.obs_count >= Self::MIN_CONFIRM_OBS
            };
            if ready_to_confirm {
                pl.confirmed = true;
                pl.expires_s = mono_s + Self::CONFIRMED_TTL_S;
                if !was_confirmed || geom_changed {
                    pl.points = sample_glass_segment(
                        pl.p0,
                        pl.p1,
                        pl.tx,
                        pl.ty,
                        pl.len_m,
                        pl.ground_z,
                        pl.left_confirmed_edge,
                        pl.right_confirmed_edge,
                    );
                    if !was_confirmed {
                        self.confirmed_total = self.confirmed_total.saturating_add(1);
                    }
                    return (true, true);
                }
                return (false, true);
            }
            pl.expires_s = mono_s + Self::TENTATIVE_TTL_S;
            return (false, false);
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
            frameless,
            left_confirmed_edge,
            right_confirmed_edge,
            first_obs_s: mono_s,
            last_obs_s: mono_s,
            expires_s: mono_s + Self::TENTATIVE_TTL_S,
            points: Vec::new(),
        });
        (evicted_confirmed, false)
    }

    fn clear_caution_for_plane(&mut self, p0: [f64; 2], p1: [f64; 2], ground_z: f64) {
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let len = dx.hypot(dy);
        if len < 1e-6 {
            return;
        }
        let tx = dx / len;
        let ty = dy / len;
        self.caution_zones.retain(|z| {
            if (ground_z - z.ground_z).abs() > 0.80 || (z.tx * tx + z.ty * ty).abs() < 0.90 {
                return true;
            }
            let zmid = [0.5 * (z.p0[0] + z.p1[0]), 0.5 * (z.p0[1] + z.p1[1])];
            let perp = ((zmid[0] - p0[0]) * (-ty) + (zmid[1] - p0[1]) * tx).abs();
            if perp > 0.35 {
                return true;
            }
            let s0 = (z.p0[0] - p0[0]) * tx + (z.p0[1] - p0[1]) * ty;
            let s1 = (z.p1[0] - p0[0]) * tx + (z.p1[1] - p0[1]) * ty;
            s0.max(s1) < 0.0 || s0.min(s1) > len
        });
    }

    fn record_caution_zone(&mut self, p0: [f64; 2], p1: [f64; 2], ground_z: f64, mono_s: f64) {
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let len = dx.hypot(dy);
        if len < Self::MIN_SPAN_M {
            return;
        }
        let tx = dx / len;
        let ty = dy / len;
        let mid = [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])];
        for z in &mut self.caution_zones {
            if (ground_z - z.ground_z).abs() > 0.80 {
                continue;
            }
            if (z.tx * tx + z.ty * ty).abs() < 0.90 {
                continue;
            }
            let perp = ((mid[0] - z.p0[0]) * (-z.ty) + (mid[1] - z.p0[1]) * z.tx).abs();
            if perp > 0.30 {
                continue;
            }
            let s0 = (p0[0] - z.p0[0]) * z.tx + (p0[1] - z.p0[1]) * z.ty;
            let s1 = (p1[0] - z.p0[0]) * z.tx + (p1[1] - z.p0[1]) * z.ty;
            if s0.max(s1) < 0.0 || s0.min(s1) > z.len_m {
                continue;
            }
            z.p0 = p0;
            z.p1 = p1;
            z.tx = tx;
            z.ty = ty;
            z.len_m = len;
            z.ground_z = ground_z;
            z.expires_s = mono_s + Self::CAUTION_TTL_S;
            return;
        }
        if self.caution_zones.len() >= Self::MAX_CAUTION_ZONES {
            self.caution_zones.remove(0);
        }
        self.caution_zones.push(GlassCautionZone {
            p0,
            p1,
            tx,
            ty,
            len_m: len,
            ground_z,
            expires_s: mono_s + Self::CAUTION_TTL_S,
        });
    }

    /// Prune expired planes and caution zones, plus any hypothesis contradicted by robot traversal.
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
        self.caution_zones.retain(|z| {
            mono_s <= z.expires_s && !previous.is_some_and(|from| {
                crosses_pane(
                    from, robot_pos, z.p0, [z.tx, z.ty],
                    [0.05, (z.len_m - 0.05).max(0.05)], [z.ground_z - 0.45, z.ground_z + 1.35],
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

fn solve_ground_ls(pts: &[[f64; 3]]) -> Option<([f64; 3], f64, f64)> {
    let n = pts.len();
    if n < 12 {
        return None;
    }
    let inv_n = 1.0 / n as f64;
    let (mut sx, mut sy, mut sz) = (0.0_f64, 0.0_f64, 0.0_f64);
    for &[x, y, z] in pts {
        sx += x;
        sy += y;
        sz += z;
    }
    let (mx, my, mz) = (sx * inv_n, sy * inv_n, sz * inv_n);
    let (mut sxx, mut sxy, mut syy, mut sxz, mut syz) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for &[x, y, z] in pts {
        let dx = x - mx;
        let dy = y - my;
        let dz = z - mz;
        sxx += dx * dx;
        sxy += dx * dy;
        syy += dy * dy;
        sxz += dx * dz;
        syz += dy * dz;
    }
    let det = sxx * syy - sxy * sxy;
    if det <= 1e-3 {
        return None;
    }
    let a = (syy * sxz - sxy * syz) / det;
    let b = (sxx * syz - sxy * sxz) / det;
    let inv_norm = 1.0 / (a * a + b * b + 1.0).sqrt();
    let ng = [-a * inv_norm, -b * inv_norm, inv_norm];
    if ng[2] < 0.85 {
        return None;
    }
    let dg = -(ng[0] * mx + ng[1] * my + ng[2] * mz);
    let mut err2 = 0.0_f64;
    for &[x, y, z] in pts {
        let r = ng[0] * x + ng[1] * y + ng[2] * z + dg;
        err2 += r * r;
    }
    Some((ng, dg, (err2 * inv_n).sqrt()))
}

/// Fit local observed LiDAR ground plane `n_g · X + d_g = 0` (`n_g[2] > 0`) near the robot with
/// 1-pass residual outlier rejection so low thresholds/curbs cannot bias the floor fit.
/// Returns `(ng, dg, fitted_from_lidar)`.
fn fit_local_ground_plane(
    scan_points: &[f32],
    point_stride: usize,
    robot_pos: [f64; 3],
    ground_z: f64,
) -> ([f64; 3], f64, bool) {
    let fallback = ([0.0, 0.0, 1.0], -ground_z, false);
    if point_stride < 3 {
        return fallback;
    }
    let mut cands: Vec<[f64; 3]> = Vec::new();
    for chunk in scan_points.chunks_exact(point_stride) {
        let (wx, wy, wz) = (chunk[0] as f64, chunk[1] as f64, chunk[2] as f64);
        if !(wx.is_finite() && wy.is_finite() && wz.is_finite()) {
            continue;
        }
        if (wz - ground_z).abs() <= 0.25
            && (wx - robot_pos[0]).hypot(wy - robot_pos[1]) <= 5.5
        {
            cands.push([wx, wy, wz]);
        }
    }
    let Some((ng0, dg0, _)) = solve_ground_ls(&cands) else {
        return fallback;
    };
    let inliers: Vec<[f64; 3]> = cands
        .into_iter()
        .filter(|&[x, y, z]| (ng0[0] * x + ng0[1] * y + ng0[2] * z + dg0).abs() <= 0.05)
        .collect();
    let Some((ng, dg, rms)) = solve_ground_ls(&inliers) else {
        return fallback;
    };
    if rms > 0.045 {
        return fallback;
    }
    (ng, dg, true)
}

/// Fit a vertical frameless glass segment in XY by intersecting bottom-edge contour rays with
/// the local LiDAR ground plane, filtering cropped borders and foreground depth occluders,
/// and running 2D RANSAC + PCA line refinement.
fn fit_frameless_floor_segment(
    bottom_edge_uv: &[(f64, f64)],
    camera: &CameraModel2d,
    robot_pos: [f64; 3],
    robot_yaw: f64,
    (ng, dg): ([f64; 3], f64),
    depth_ctx: Option<DepthGlassContext<'_>>,
) -> Option<([f64; 2], [f64; 2])> {
    let mut pts: Vec<[f64; 2]> = Vec::with_capacity(bottom_edge_uv.len());
    for &(u, v) in bottom_edge_uv {
        // Cropped bottom image border is not the physical floor-contact line.
        if v >= camera.height - 4.0 || v <= 4.0 {
            continue;
        }
        let Some((orig, dir)) = camera.unproject_ray_world(u, v, robot_pos, robot_yaw) else {
            continue;
        };
        let denom = ng[0] * dir[0] + ng[1] * dir[1] + ng[2] * dir[2];
        if denom >= -0.04 {
            continue;
        }
        let t = -(ng[0] * orig[0] + ng[1] * orig[1] + ng[2] * orig[2] + dg) / denom;
        if !(GlassGuardDetector::MIN_RANGE_M..=GlassGuardDetector::MAX_ANCHOR_RANGE_M).contains(&t) {
            continue;
        }
        let hit = [
            orig[0] + t * dir[0],
            orig[1] + t * dir[1],
            orig[2] + t * dir[2],
        ];
        // Exclude bottom contour pixels occluded by a closer foreground object in raw RGB-D depth.
        if let Some(dctx) = depth_ctx {
            if let Some((_, _, z_exp)) = camera.project_world(hit, robot_pos, robot_yaw) {
                let du = ((u * dctx.frame.width as f64 / camera.width).floor() as isize)
                    .clamp(0, dctx.frame.width.saturating_sub(1) as isize)
                    as usize;
                let dv = (((v - 3.0).max(0.0) * dctx.frame.height as f64 / camera.height).floor()
                    as isize)
                    .clamp(0, dctx.frame.height.saturating_sub(1) as isize)
                    as usize;
                if let Some(d_obs) = dctx.frame.sample_depth_m(du, dv, dctx.fallback_scale) {
                    if d_obs < z_exp - 0.25 {
                        continue;
                    }
                }
            }
        }
        pts.push([hit[0], hit[1]]);
    }
    let n = pts.len();
    if n < 6 {
        return None;
    }

    // Deterministic RANSAC over evenly-spaced candidate pairs.
    const INLIER_THR_M: f64 = 0.06;
    let stride = (n / 10).max(1);
    let mut best_cnt = 0usize;
    let mut best_line: Option<([f64; 2], [f64; 2])> = None; // (origin, unit_normal)
    for i in (0..n).step_by(stride) {
        for j in ((i + 1)..n).step_by(stride) {
            let dx = pts[j][0] - pts[i][0];
            let dy = pts[j][1] - pts[i][1];
            let d = dx.hypot(dy);
            if d < 0.20 {
                continue;
            }
            let nx = -dy / d;
            let ny = dx / d;
            let mut cnt = 0usize;
            for p in &pts {
                if ((p[0] - pts[i][0]) * nx + (p[1] - pts[i][1]) * ny).abs() <= INLIER_THR_M {
                    cnt += 1;
                }
            }
            if cnt > best_cnt {
                best_cnt = cnt;
                best_line = Some((pts[i], [nx, ny]));
            }
        }
    }
    let (line_p, line_n) = best_line?;
    if best_cnt < 6 || best_cnt * 5 < n * 3 {
        return None;
    }

    // Exact 2D PCA refinement on RANSAC inliers.
    let (mut cx, mut cy) = (0.0_f64, 0.0_f64);
    let mut inliers: Vec<[f64; 2]> = Vec::with_capacity(best_cnt);
    for &p in &pts {
        if ((p[0] - line_p[0]) * line_n[0] + (p[1] - line_p[1]) * line_n[1]).abs() <= INLIER_THR_M {
            cx += p[0];
            cy += p[1];
            inliers.push(p);
        }
    }
    let inv_k = 1.0 / inliers.len() as f64;
    cx *= inv_k;
    cy *= inv_k;
    let (mut cxx, mut cxy, mut cyy) = (0.0_f64, 0.0_f64, 0.0_f64);
    for &p in &inliers {
        let dx = p[0] - cx;
        let dy = p[1] - cy;
        cxx += dx * dx;
        cxy += dx * dy;
        cyy += dy * dy;
    }
    let theta = 0.5 * (2.0 * cxy).atan2(cxx - cyy);
    let (ty, tx) = theta.sin_cos();
    let nx = -ty;
    let ny = tx;
    let mut err2 = 0.0_f64;
    let mut s_min = f64::INFINITY;
    let mut s_max = f64::NEG_INFINITY;
    for &p in &inliers {
        let dx = p[0] - cx;
        let dy = p[1] - cy;
        let perp = dx * nx + dy * ny;
        err2 += perp * perp;
        let s = dx * tx + dy * ty;
        s_min = s_min.min(s);
        s_max = s_max.max(s);
    }
    if (err2 * inv_k).sqrt() > 0.05 {
        return None;
    }
    let span = s_max - s_min;
    if !(GlassGuardDetector::MIN_SPAN_M..=GlassGuardDetector::MAX_SPAN_M).contains(&span) {
        return None;
    }
    let pa = [cx + s_min * tx, cy + s_min * ty];
    let pb = [cx + s_max * tx, cy + s_max * ty];
    let gz = -(dg + ng[0] * cx + ng[1] * cy) / ng[2].max(0.5);
    let ua = camera
        .project_world([pa[0], pa[1], gz + 0.5], robot_pos, robot_yaw)
        .map_or(0.0, |(u, _, _)| u);
    let ub = camera
        .project_world([pb[0], pb[1], gz + 0.5], robot_pos, robot_yaw)
        .map_or(0.0, |(u, _, _)| u);
    if ua <= ub {
        Some((pa, pb))
    } else {
        Some((pb, pa))
    }
}

/// Evaluate raw RGB-D depth statistics inside the eroded glass mask vs horizontal exterior ring.
#[allow(clippy::too_many_arguments)]
fn evaluate_depth_interior(
    p0: [f64; 2],
    nx: f64,
    ny: f64,
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
    robot_pos: [f64; 3],
    robot_yaw: f64,
    camera: &CameraModel2d,
    inst: &GlassInstanceObs,
    dctx: DepthGlassContext<'_>,
) -> Option<DepthInteriorMetrics> {
    let mw = u1 - u0;
    let mh = v1 - v0;
    let eu = (0.12 * mw).max(2.0);
    let ev = (0.12 * mh).max(2.0);
    let iu0 = u0 + eu;
    let iu1 = u1 - eu;
    let iv0 = v0 + ev;
    let iv1 = v1 - ev;
    if iu1 <= iu0 || iv1 <= iv0 {
        return None;
    }
    let dw = dctx.frame.width as f64;
    let dh = dctx.frame.height as f64;
    let sx = dw / camera.width;
    let sy = dh / camera.height;

    let (mut in_total, mut in_invalid, mut in_front, mut in_on_plane, mut in_far) = (0usize, 0usize, 0usize, 0usize, 0usize);
    let nu = 10usize;
    let nv = 8usize;
    for iy in 0..nv {
        let v = iv0 + (iy as f64 + 0.5) * (iv1 - iv0) / nv as f64;
        for ix in 0..nu {
            let u = iu0 + (ix as f64 + 0.5) * (iu1 - iu0) / nu as f64;
            if !inst.contains_eroded_uv(u, v, camera.width, camera.height) {
                continue;
            }
            let Some((orig, dir)) = camera.unproject_ray_world(u, v, robot_pos, robot_yaw) else {
                continue;
            };
            let denom = dir[0] * nx + dir[1] * ny;
            if denom >= -1e-4 {
                continue;
            }
            let d_orig = (orig[0] - p0[0]) * nx + (orig[1] - p0[1]) * ny;
            let t_plane = -d_orig / denom;
            if !(0.20..=GlassGuardDetector::MAX_PROJ_RANGE_M).contains(&t_plane) {
                continue;
            }
            let x_plane = [
                orig[0] + t_plane * dir[0],
                orig[1] + t_plane * dir[1],
                orig[2] + t_plane * dir[2],
            ];
            let Some((_, _, z_plane)) = camera.project_world(x_plane, robot_pos, robot_yaw) else {
                continue;
            };
            let du = ((u * sx).floor() as isize).clamp(0, dctx.frame.width.saturating_sub(1) as isize) as usize;
            let dv = ((v * sy).floor() as isize).clamp(0, dctx.frame.height.saturating_sub(1) as isize) as usize;
            in_total += 1;
            match dctx.frame.sample_depth_m(du, dv, dctx.fallback_scale) {
                None => in_invalid += 1,
                Some(d_obs) if d_obs < z_plane - 0.22 => in_front += 1,
                Some(d_obs) if (d_obs - z_plane).abs() <= 0.15 => in_on_plane += 1,
                Some(d_obs) if d_obs > z_plane + 0.25 => in_far += 1,
                Some(_) => {}
            }
        }
    }
    if in_total < 10 {
        return None;
    }

    // Horizontal exterior comparison bands (avoiding top sky/ceiling 15%).
    let ext_v0 = v0.max(0.15 * camera.height);
    let ext_v1 = v1.min(0.92 * camera.height);
    let mut out_total = 0usize;
    let mut out_invalid = 0usize;
    if ext_v1 > ext_v0 + 4.0 {
        let band_w = (0.28 * mw).max(16.0);
        let bands = [
            ((u0 - band_w).max(2.0), (u0 - 4.0).max(2.0)),
            ((u1 + 4.0).min(camera.width - 2.0), (u1 + band_w).min(camera.width - 2.0)),
        ];
        for (bu0, bu1) in bands {
            if bu1 <= bu0 + 2.0 {
                continue;
            }
            for iy in 0..5 {
                let v = ext_v0 + (iy as f64 + 0.5) * (ext_v1 - ext_v0) / 5.0;
                for ix in 0..4 {
                    let u = bu0 + (ix as f64 + 0.5) * (bu1 - bu0) / 4.0;
                    let du = ((u * sx).floor() as isize)
                        .clamp(0, dctx.frame.width.saturating_sub(1) as isize) as usize;
                    let dv = ((v * sy).floor() as isize)
                        .clamp(0, dctx.frame.height.saturating_sub(1) as isize) as usize;
                    out_total += 1;
                    if dctx.frame.sample_depth_m(du, dv, dctx.fallback_scale).is_none() {
                        out_invalid += 1;
                    }
                }
            }
        }
    }
    let inv_in = 1.0 / in_total as f64;
    let r_invalid_in = in_invalid as f64 * inv_in;
    let delta_r_invalid = if out_total >= 8 {
        r_invalid_in - (out_invalid as f64 / out_total as f64)
    } else {
        0.0
    };
    Some(DepthInteriorMetrics {
        r_invalid_in,
        delta_r_invalid,
        r_far: in_far as f64 * inv_in,
        r_on_plane: in_on_plane as f64 * inv_in,
        r_front: in_front as f64 * inv_in,
    })
}

/// Check independent positive physical cue `P_lidar` on the hypothesized plane from true-intensity
/// LiDAR points: either coplanar specular glint (`>= 2` torso returns at `>= 0.85 * spec_min`)
/// or a narrow raised floor channel/rail standing proud above the fitted local ground plane
/// (excluding sloping ramps and broad steps/thresholds via perpendicular flank checks).
fn has_coplanar_positive_lidar_cue(
    p0: [f64; 2],
    p1: [f64; 2],
    (ng, dg, ground_fitted): ([f64; 3], f64, bool),
    scan_xyzi: &[[f32; 4]],
    spec_intensity_min: f32,
) -> bool {
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let len = dx.hypot(dy);
    if len < 1e-6 {
        return false;
    }
    let tx = dx / len;
    let ty = dy / len;
    let nx = -ty;
    let ny = tx;
    // Exclude door-jamb posts near p0/p1 so glossy frames or jamb bases on an open doorway
    // cannot satisfy P_glint or P_rail without genuine interior in-pane returns.
    let inset = (0.14 * len).clamp(0.12, 0.25);
    if len <= 2.0 * inset + 0.15 {
        return false;
    }
    let glint_thr = spec_intensity_min * 0.85;
    let mut glint_hits = 0usize;
    let mut rail_hits = 0usize;
    let mut flank_raised_hits = 0usize;
    let mut rail_s_min = f64::INFINITY;
    let mut rail_s_max = f64::NEG_INFINITY;
    let mut rail_bin_mask = 0u64;
    for &[wx_f, wy_f, wz_f, inten] in scan_xyzi {
        if !(wx_f.is_finite() && wy_f.is_finite() && wz_f.is_finite() && inten.is_finite()) {
            continue;
        }
        let (wx, wy, wz) = (wx_f as f64, wy_f as f64, wz_f as f64);
        let rx = wx - p0[0];
        let ry = wy - p0[1];
        let along = rx * tx + ry * ty;
        if along < inset || along > len - inset {
            continue;
        }
        let perp = (rx * nx + ry * ny).abs();
        if perp > 0.28 {
            continue;
        }
        let h_local = ng[0] * wx + ng[1] * wy + ng[2] * wz + dg;
        if perp <= 0.12 && (0.16..=1.85).contains(&h_local) && inten >= glint_thr {
            glint_hits += 1;
            if glint_hits >= 2 {
                return true;
            }
        } else if ground_fitted && (0.04..=0.16).contains(&h_local) {
            if perp <= 0.06 {
                rail_hits += 1;
                rail_s_min = rail_s_min.min(along);
                rail_s_max = rail_s_max.max(along);
                let bin = (((along - inset) / 0.15).floor() as usize).min(63);
                rail_bin_mask |= 1u64 << bin;
            } else if perp > 0.10 {
                flank_raised_hits += 1;
            }
        }
    }
    ground_fitted
        && rail_hits >= 4
        && rail_bin_mask.count_ones() >= 2
        && (rail_s_max - rail_s_min) >= 0.25
        && flank_raised_hits < 3
}

#[allow(clippy::too_many_arguments)]
fn sample_glass_segment(
    p0: [f64; 2],
    _p1: [f64; 2],
    tx: f64,
    ty: f64,
    len_m: f64,
    ground_z: f64,
    left_confirmed_edge: bool,
    right_confirmed_edge: bool,
) -> Vec<[f64; 3]> {
    // Trim 4 cm only on confirmed jamb edges so adjacent doorways stay clear, while preserving
    // full extent on FOV-clipped frameless glass edges.
    let s_lo = if left_confirmed_edge {
        0.04_f64.min(0.20 * len_m)
    } else {
        0.0
    };
    let s_hi = if right_confirmed_edge {
        (len_m - 0.04).max(s_lo)
    } else {
        len_m.max(s_lo)
    };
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

    fn make_depth_frame(w: u32, h: u32, fill_mm: u16) -> DepthFrame {
        let mut data = Vec::with_capacity((w * h * 2) as usize);
        let bytes = fill_mm.to_le_bytes();
        for _ in 0..(w * h) {
            data.extend_from_slice(&bytes);
        }
        DepthFrame {
            stamp_s: 1.0,
            width: w,
            height: h,
            step: (w * 2) as usize,
            encoding: "16UC1".to_owned(),
            data,
            source: "test",
            inline_intrinsics: None,
        }
    }

    fn set_depth_rect(frame: &mut DepthFrame, u0: usize, u1: usize, v0: usize, v1: usize, val_mm: u16) {
        let bytes = val_mm.to_le_bytes();
        let w = frame.width as usize;
        let h = frame.height as usize;
        for v in v0.min(h)..v1.min(h) {
            for u in u0.min(w)..u1.min(w) {
                let off = v * frame.step + u * 2;
                frame.data[off] = bytes[0];
                frame.data[off + 1] = bytes[1];
            }
        }
    }

    fn make_frameless_obs(
        cam: &CameraModel2d,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        p0: [f64; 2],
        p1: [f64; 2],
        ground_z: f64,
    ) -> GlassInstanceObs {
        let mut bottom = Vec::new();
        let (mut u_min, mut u_max) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut v_min, mut v_max) = (f64::INFINITY, f64::NEG_INFINITY);
        for i in 0..=24 {
            let f = i as f64 / 24.0;
            let x = p0[0] + f * (p1[0] - p0[0]);
            let y = p0[1] + f * (p1[1] - p0[1]);
            let (ub, vb, _) = cam.project_world([x, y, ground_z], robot_pos, robot_yaw).unwrap();
            let (ut, vt, _) = cam.project_world([x, y, ground_z + 1.15], robot_pos, robot_yaw).unwrap();
            bottom.push((ub, vb));
            u_min = u_min.min(ub).min(ut);
            u_max = u_max.max(ub).max(ut);
            v_min = v_min.min(vt);
            v_max = v_max.max(vb);
        }
        GlassInstanceObs {
            mask: GlassMask2d {
                u_min: u_min.clamp(0.0, cam.width),
                u_max: u_max.clamp(0.0, cam.width),
                v_min: v_min.clamp(0.0, cam.height),
                v_max: v_max.clamp(0.0, cam.height),
                confidence: 0.90,
            },
            bottom_edge_uv: bottom,
            mask_w: 0,
            mask_h: 0,
            mask_bits: Vec::new(),
            is_real_prediction: true,
        }
    }

    // All 3 CameraModel2d modes must unproject rays whose world points reproject to < 1e-5 px.
    #[test]
    fn unproject_project_roundtrip() {
        let intr = DepthIntrinsics {
            width: 640,
            height: 480,
            fx: 580.0,
            fy: 585.0,
            cx: 318.0,
            cy: 242.0,
            depth_scale: 0.001,
        };
        let cam_legacy = CameraModel2d { mount_yaw: 0.12, ..Default::default() };
        let cam_body = CameraModel2d::from_intrinsics_and_extrinsic(
            &intr,
            [0.24, -0.02, 0.16, -FRAC_PI_2 - 0.15, 0.04, -FRAC_PI_2 + 0.08],
            true,
        );
        let map_body = transform_from_xyz_rpy([1.2, -0.5, 0.48, 0.05, -0.18, 0.63]);
        let cam_world = cam_body.with_map_body(map_body);

        for (label, cam, rpos, ryaw) in [
            ("legacy", cam_legacy, [1.2, -0.5, 0.45], 0.63),
            ("body", cam_body, [1.2, -0.5, 0.45], 0.63),
            ("world", cam_world, [1.2, -0.5, 0.48], 0.63),
        ] {
            for (u, v) in [(120.0, 90.0), (320.0, 240.0), (540.0, 390.0)] {
                let (orig, dir) = cam.unproject_ray_world(u, v, rpos, ryaw).expect(label);
                let pt = [orig[0] + 2.8 * dir[0], orig[1] + 2.8 * dir[1], orig[2] + 2.8 * dir[2]];
                let (pu, pv, _) = cam.project_world(pt, rpos, ryaw).expect(label);
                assert!(
                    (pu - u).abs() < 1e-5 && (pv - v).abs() < 1e-5,
                    "{label}: ({u},{v}) -> ({pu},{pv})"
                );
            }
        }
    }

    // Compact glass_observation_v1 RLE decoder must recover angled bottom contour and reject bad inputs.
    #[test]
    fn decode_glass_obs_rle_contour() {
        let (w, h) = (32usize, 24usize);
        let mut bits = vec![0u8; w * h];
        for mx in 6..26 {
            let v_bot = 14 + (mx - 6) / 4;
            for my in 4..v_bot {
                bits[my * w + mx] = 1;
            }
        }
        let mut runs: Vec<usize> = Vec::new();
        let mut cur_val = 0u8;
        let mut run = 0usize;
        for &b in &bits {
            if b == cur_val {
                run += 1;
            } else {
                runs.push(run);
                cur_val = b;
                run = 1;
            }
        }
        runs.push(run);
        let payload = serde_json::json!({
            "schema": GLASS_OBSERVATION_SCHEMA,
            "stamp_s": 10.25,
            "source_generation": 3,
            "image_w": 640,
            "image_h": 480,
            "intrinsics": {"fx": 615.0, "fy": 615.0, "cx": 320.0, "cy": 240.0, "width": 640, "height": 480, "depth_scale": 0.001},
            "instances": [{
                "label": "glass_wall",
                "confidence": 0.89,
                "bbox": [120.0, 80.0, 520.0, 380.0],
                "mask_w": w,
                "mask_h": h,
                "mask_rle": runs,
            }]
        });
        let dec = decode_glass_observation_json(payload.to_string().as_bytes()).unwrap();
        assert_eq!(dec.source_generation, 3);
        assert_eq!(dec.instances.len(), 1);
        let bot = &dec.instances[0].bottom_edge_uv;
        assert_eq!(bot.len(), 20);
        // Bottom contour must slant downward from left to right.
        assert!(bot.last().unwrap().1 > bot.first().unwrap().1 + 60.0);

        // Zero timestamp must be rejected strictly.
        let bad_ts = serde_json::json!({
            "schema": GLASS_OBSERVATION_SCHEMA,
            "stamp_s": 0.0,
            "image_w": 640,
            "image_h": 480,
            "instances": []
        });
        assert!(decode_glass_observation_json(bad_ts.to_string().as_bytes()).is_none());
    }

    // Angled frameless glass (no jambs) with floor contour + RGB-D interior hole contrast +
    // coplanar LiDAR specular glint must confirm in 3 views spanning >= 0.20 s.
    #[test]
    fn frameless_glass_confirms_with_glint() {
        let cam = CameraModel2d::default();
        let robot_pos = [0.0, 0.0, 0.45];
        let p0 = [2.6, 0.9];
        let p1 = [3.1, -0.7];
        let obs = make_frameless_obs(&cam, robot_pos, 0.0, p0, p1, 0.0);

        // Floor LiDAR points (for ground plane fit) + 3 coplanar specular glint hits, NO jambs!
        let mut scan_xyzh = Vec::new();
        for ix in 1..=8 {
            for iy in -4..=4 {
                scan_xyzh.extend_from_slice(&[ix as f32 * 0.4, iy as f32 * 0.35, 0.0, 0.0]);
            }
        }
        let mut scan_xyzi: Vec<[f32; 4]> = Vec::new();
        for f in [0.45_f64, 0.50, 0.55] {
            let x = (p0[0] + f * (p1[0] - p0[0])) as f32;
            let y = (p0[1] + f * (p1[1] - p0[1])) as f32;
            scan_xyzi.push([x, y, 0.55, 190.0]);
        }

        // Raw DepthFrame: valid 2800 mm exterior walls/floor, invalid 0 mm hole inside glass mask.
        let mut depth = make_depth_frame(640, 480, 2800);
        set_depth_rect(
            &mut depth,
            obs.mask.u_min as usize,
            obs.mask.u_max as usize,
            obs.mask.v_min as usize,
            obs.mask.v_max as usize,
            0,
        );
        let dctx = DepthGlassContext { frame: &depth, fallback_scale: 0.001 };

        let mut gg = GlassGuardDetector::default();
        assert!(!gg.ingest_observations_and_scan(
            robot_pos, 0.0, 0.0, &cam, &[obs.clone()], &scan_xyzh, 4, Some(&scan_xyzi), Some(dctx), 1.00
        ));
        assert_eq!(gg.active_plane_count(), 0);
        assert!(!gg.ingest_observations_and_scan(
            robot_pos, 0.0, 0.0, &cam, &[obs.clone()], &scan_xyzh, 4, Some(&scan_xyzi), Some(dctx), 1.10
        ));
        assert_eq!(gg.active_plane_count(), 0, "frameless requires >= 3 frames & >= 0.20 s");
        assert!(gg.ingest_observations_and_scan(
            robot_pos, 0.0, 0.0, &cam, &[obs], &scan_xyzh, 4, Some(&scan_xyzi), Some(dctx), 1.22
        ));
        assert_eq!(gg.active_plane_count(), 1);
        // Check recovered points lie within 0.05 m of the true angled line.
        let dx = p1[0] - p0[0];
        let dy = p1[1] - p0[1];
        let len = dx.hypot(dy);
        let nx = -dy / len;
        let ny = dx / len;
        for pt in gg.points() {
            let err = ((pt[0] - p0[0]) * nx + (pt[1] - p0[1]) * ny).abs();
            assert!(err <= 0.05, "frameless plane perp error {err:.3}m");
        }
    }

    // Matte black wall (RGB-D hole, solid LiDAR hits) and sunlight dropout (all-zero depth, no
    // LiDAR behind hits) must both be rejected cleanly.
    #[test]
    fn frameless_matte_black_and_sunlight_rejected() {
        let cam = CameraModel2d::default();
        let robot_pos = [0.0, 0.0, 0.45];
        let p0 = [2.8, 0.8];
        let p1 = [2.8, -0.8];
        let obs = make_frameless_obs(&cam, robot_pos, 0.0, p0, p1, 0.0);

        // 1) Matte black wall: depth=0 inside, valid outside, BUT dense opaque LiDAR returns on plane.
        let mut matte_scan = Vec::new();
        for iy in -8..=8 {
            let y = iy as f32 * 0.10;
            for iz in 0..3 {
                matte_scan.extend_from_slice(&[2.8, y, 0.35 + iz as f32 * 0.22, 0.0]);
            }
        }
        let mut depth_hole = make_depth_frame(640, 480, 2800);
        set_depth_rect(
            &mut depth_hole,
            obs.mask.u_min as usize,
            obs.mask.u_max as usize,
            obs.mask.v_min as usize,
            obs.mask.v_max as usize,
            0,
        );
        let d_hole = DepthGlassContext { frame: &depth_hole, fallback_scale: 0.001 };
        let mut gg_matte = GlassGuardDetector::default();
        for t in [1.0, 1.12, 1.25] {
            gg_matte.ingest_observations_and_scan(
                robot_pos, 0.0, 0.0, &cam, &[obs.clone()], &matte_scan, 4, None, Some(d_hole), t,
            );
        }
        assert_eq!(gg_matte.active_plane_count(), 0);
        assert!(gg_matte.caution_zones().is_empty());

        // 2) Sunlight dropout: entire depth frame invalid (0 mm everywhere), no behind-plane LiDAR.
        let depth_sun = make_depth_frame(640, 480, 0);
        let d_sun = DepthGlassContext { frame: &depth_sun, fallback_scale: 0.001 };
        let mut gg_sun = GlassGuardDetector::default();
        for t in [1.0, 1.12, 1.25] {
            gg_sun.ingest_observations_and_scan(
                robot_pos, 0.0, 0.0, &cam, &[obs.clone()], &[], 4, None, Some(d_sun), t,
            );
        }
        assert_eq!(gg_sun.active_plane_count(), 0);
        assert!(gg_sun.caution_zones().is_empty());
    }

    // Frameless mask over an open doorway (G ∧ T without positive cue P) must NEVER confirm a
    // 25 s hard wall; it emits only a 1.2 s 0.30 m/s caution cap that expires/prunes cleanly.
    #[test]
    fn open_doorway_cautions_never_locks() {
        let cam = CameraModel2d::default();
        let obs_pos = [0.2, 0.0, 0.45];
        let near_pos = [1.5, 0.0, 0.45];
        let p0 = [2.8, 0.6];
        let p1 = [2.8, -0.6];
        let obs = make_frameless_obs(&cam, obs_pos, 0.0, p0, p1, 0.0);

        // Background wall behind the open doorway (5.5 m) -> T passes, NO jambs, NO glint/rail -> P fails!
        let mut scan_xyzh = Vec::new();
        for iy in -6..=6 {
            scan_xyzh.extend_from_slice(&[5.5, iy as f32 * 0.10, 0.55, 0.55]);
        }
        let mut gg = GlassGuardDetector::default();
        for t in [1.0, 1.12, 1.25, 1.40] {
            gg.ingest_observations_and_scan(
                obs_pos, 0.0, 0.0, &cam, &[obs.clone()], &scan_xyzh, 4, Some(&[]), None, t,
            );
        }
        assert_eq!(gg.active_plane_count(), 0, "open doorway without P must never lock 25 s wall");
        assert_eq!(gg.caution_speed_cap_mps(near_pos, 0.0, 1.50), Some(0.30));
        // Facing away or expired -> no speed cap.
        assert_eq!(gg.caution_speed_cap_mps(near_pos, std::f64::consts::PI, 1.50), None);
        assert_eq!(gg.caution_speed_cap_mps(near_pos, 0.0, 2.75), None);
    }

    // FOV-clipped frameless glass endpoints must not be trimmed by 4 cm jamb clearance.
    #[test]
    fn fov_clipped_frameless_skips_trim() {
        let pts_jamb = sample_glass_segment([3.0, -1.0], [3.0, 1.0], 0.0, 1.0, 2.0, 0.0, true, true);
        let pts_fov = sample_glass_segment([3.0, -1.0], [3.0, 1.0], 0.0, 1.0, 2.0, 0.0, false, false);
        let y_min_jamb = pts_jamb.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
        let y_max_jamb = pts_jamb.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
        let y_min_fov = pts_fov.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
        let y_max_fov = pts_fov.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
        assert!((y_min_jamb - (-0.96)).abs() < 1e-6 && (y_max_jamb - 0.96).abs() < 1e-6);
        assert!((y_min_fov - (-1.00)).abs() < 1e-6 && (y_max_fov - 1.00).abs() < 1e-6);
    }

    // 1080p bottom-cropped RLE mask (stride=12 -> mask_h=90) must drop cropped border columns
    // instead of letting row 89 (v=1074 < 1076) pose as a physical floor-contact line.
    #[test]
    fn rle_bottom_crop_and_wide_semantic_sampling() {
        let (mw, mh) = (160usize, 90usize);
        let mut bits = vec![0u8; mw * mh];
        for mx in 20..140 {
            for my in 10..mh {
                bits[my * mw + mx] = 1;
            }
        }
        let mut runs: Vec<usize> = Vec::new();
        let (mut cur, mut len) = (0u8, 0usize);
        for &b in &bits {
            if b == cur {
                len += 1;
            } else {
                runs.push(len);
                cur = b;
                len = 1;
            }
        }
        runs.push(len);
        let payload = serde_json::json!({
            "schema": GLASS_OBSERVATION_SCHEMA,
            "stamp_s": 5.5,
            "depth_stamp_s": 5.496,
            "image_w": 1920,
            "image_h": 1080,
            "instances": [{
                "label": "glass_wall",
                "confidence": 0.91,
                "bbox": [240.0, 120.0, 1680.0, 1080.0],
                "mask_w": mw,
                "mask_h": mh,
                "mask_rle": runs,
            }]
        });
        let dec = decode_glass_observation_json(payload.to_string().as_bytes()).unwrap();
        assert_eq!(dec.depth_stamp_s, Some(5.496));
        assert!(
            dec.instances[0].bottom_edge_uv.is_empty(),
            "bottom-cropped 1080p mask must yield zero floor-contact contour points"
        );

        // Wide 640x480 semantic glass pane must uniformly sample across full width (not first 96 cols).
        let mut sem = msg::SemanticImage {
            width: 640,
            height: 480,
            class_ids: vec![0; 640 * 480],
            ..Default::default()
        };
        for row in sem.class_ids.chunks_exact_mut(640).skip(80).take(300) {
            row[100..540].fill(7);
        }
        let insts = decode_semantic_instances(&sem, 7, None);
        assert_eq!(insts.len(), 1);
        let bot = &insts[0].bottom_edge_uv;
        assert_eq!(bot.len(), 96);
        assert!(bot.first().unwrap().0 <= 104.0);
        assert!(bot.last().unwrap().0 >= 534.0);
    }

    // Real predictions on framed open doorways (2 jambs + wall behind, NO in-plane positive cue)
    // must only emit short-term caution and NEVER lock a 25 s hard wall.
    #[test]
    fn framed_open_doorway_cautions_never_locks() {
        let cam = CameraModel2d::default();
        let robot_pos = [0.6, 0.0, 0.45];
        let mut scan = Vec::new();
        push_pillar(&mut scan, 3.25, -0.75);
        push_pillar(&mut scan, 3.25, 0.75);
        for iy in -8..=8 {
            scan.extend_from_slice(&[6.0_f32, iy as f32 * 0.10, 0.55, 60.0]);
        }
        let (u_l, v_t, _) = cam.project_world([3.25, 0.75, 1.05], robot_pos, 0.0).unwrap();
        let (u_r, v_b, _) = cam.project_world([3.25, -0.75, 0.18], robot_pos, 0.0).unwrap();
        let real_obs = GlassInstanceObs {
            mask: GlassMask2d {
                u_min: u_l.min(u_r),
                u_max: u_l.max(u_r),
                v_min: v_t.min(v_b),
                v_max: v_t.max(v_b),
                confidence: 0.90,
            },
            bottom_edge_uv: Vec::new(),
            mask_w: 0,
            mask_h: 0,
            mask_bits: Vec::new(),
            is_real_prediction: true,
        };
        // Feed real jamb-containing scan_xyzi (including glossy frame + low jamb bases at p0/p1)
        // matching live navd::scene.rs; open doorway must still caution only and never lock!
        let mut live_jamb_xyzi: Vec<[f32; 4]> = scan
            .chunks_exact(4)
            .map(|c| [c[0], c[1], c[2], 210.0])
            .collect();
        for &jy in &[-0.75_f32, 0.75] {
            for iz in 0..3 {
                live_jamb_xyzi.push([3.25, jy, 0.06 + iz as f32 * 0.03, 210.0]);
            }
        }
        let mut gg = GlassGuardDetector::default();
        for t in [1.0, 1.15, 1.30] {
            gg.ingest_observations_and_scan(
                robot_pos, 0.0, 0.0, &cam, &[real_obs.clone()], &scan, 4, Some(&live_jamb_xyzi), None, t,
            );
        }
        assert_eq!(gg.active_plane_count(), 0, "framed open doorway with real jambs must not lock 25 s wall");
        assert_eq!(gg.caution_speed_cap_mps([2.0, 0.0, 0.45], 0.0, 1.40), Some(0.30));

        // Adding coplanar interior in-pane specular glint confirms the closed framed glass door.
        let mut glint_xyzi = live_jamb_xyzi;
        glint_xyzi.push([3.25_f32, -0.05, 0.55, 195.0]);
        glint_xyzi.push([3.25, 0.05, 0.55, 195.0]);
        assert!(!gg.ingest_observations_and_scan(
            robot_pos, 0.0, 0.0, &cam, &[real_obs.clone()], &scan, 4, Some(&glint_xyzi), None, 2.0,
        ));
        assert!(gg.ingest_observations_and_scan(
            robot_pos, 0.0, 0.0, &cam, &[real_obs], &scan, 4, Some(&glint_xyzi), None, 2.15,
        ));
        assert_eq!(gg.active_plane_count(), 1);
    }

    // 2% uphill ramp floor and wide steps must NOT trigger P_rail, while a true narrow aluminum
    // channel proud of the fitted ramp plane does; tentative frameless candidates keep caution.
    #[test]
    fn ramp_rail_guard_tentative_caution_and_merge() {
        let robot_pos = [0.0, 0.0, 0.45];
        // 2% uphill ramp: z = 0.02 * x (at x = 3.0 m, z = +0.06 m > 0.03 m flat threshold).
        let mut ramp_scan = Vec::new();
        let mut ramp_xyzi = Vec::new();
        for ix in 1..=10 {
            let x = ix as f32 * 0.4;
            let z = 0.02 * x;
            for iy in -5..=5 {
                let y = iy as f32 * 0.25;
                ramp_scan.extend_from_slice(&[x, y, z, 0.0]);
                ramp_xyzi.push([x, y, z, 40.0]);
            }
        }
        let gp = fit_local_ground_plane(&ramp_scan, 4, robot_pos, 0.0);
        assert!(gp.2, "ramp plane must fit cleanly");
        assert!(
            !has_coplanar_positive_lidar_cue([3.0, -0.8], [3.0, 0.8], gp, &ramp_xyzi, 140.0),
            "2% uphill ramp floor must never trigger fake P_rail"
        );
        // Broad raised step (25 cm deep) must fail narrow-rail flank check.
        let mut broad_step = ramp_xyzi.clone();
        for iy in -4..=4 {
            for &dx in &[-0.18_f32, 0.0, 0.18] {
                let x = 3.0 + dx;
                broad_step.push([x, iy as f32 * 0.12, 0.02 * x + 0.07, 40.0]);
            }
        }
        assert!(
            !has_coplanar_positive_lidar_cue([3.0, -0.8], [3.0, 0.8], gp, &broad_step, 140.0),
            "broad curb/step must not trigger narrow P_rail"
        );
        // Narrow aluminum channel (perp <= 0.02 m, proud by 7 cm above ramp) succeeds.
        let mut narrow_rail = ramp_xyzi;
        for iy in -3..=3 {
            narrow_rail.push([3.0, iy as f32 * 0.10, 0.06 + 0.07, 40.0]);
        }
        assert!(has_coplanar_positive_lidar_cue(
            [3.0, -0.8], [3.0, 0.8], gp, &narrow_rail, 140.0
        ));

        // Coplanar separate caution zones must NOT overwrite each other (P2-04).
        let mut gg = GlassGuardDetector::default();
        gg.record_caution_zone([3.0, -1.6], [3.0, -0.5], 0.0, 1.0);
        gg.record_caution_zone([3.0, 0.5], [3.0, 1.6], 0.0, 1.0);
        assert_eq!(gg.caution_zones().len(), 2);

        // Extending a confirmed plane outward with a FOV-clipped edge (r_edge=false) must clear
        // right_confirmed_edge so the new FOV edge is not trimmed by 4 cm (P2-05).
        assert_eq!(gg.consolidate_plane_ext([3.0, -1.0], [3.0, 0.5], 0.0, 1.0, false, true, true), (false, false));
        assert_eq!(gg.consolidate_plane_ext([3.0, -1.0], [3.0, 0.5], 0.0, 1.15, false, true, true), (true, true));
        let (changed, confirmed) =
            gg.consolidate_plane_ext([3.0, -1.0], [3.0, 0.68], 0.0, 1.30, true, true, false);
        assert!(changed && confirmed);
        let y_max = gg.planes[0].points.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
        assert!(
            (y_max - 0.68).abs() < 1e-6,
            "FOV-clipped extension must reach full 0.68 without 4 cm trim, got {y_max:.3}"
        );
    }

    // Tentative frameless G+T+P candidate must keep 0.30 m/s caution during its 3-frame window
    // and clear that caution zone once promoted to a confirmed hard wall (P1-06).
    #[test]
    fn tentative_frameless_keeps_caution_until_confirmed() {
        let cam = CameraModel2d::default();
        let robot_pos = [0.0, 0.0, 0.45];
        let p0 = [2.6, 0.8];
        let p1 = [2.6, -0.8];
        let obs = make_frameless_obs(&cam, robot_pos, 0.0, p0, p1, 0.0);
        let mut scan_xyzh = Vec::new();
        for ix in 1..=8 {
            for iy in -4..=4 {
                scan_xyzh.extend_from_slice(&[ix as f32 * 0.4, iy as f32 * 0.35, 0.0, 0.0]);
            }
        }
        let glint = vec![[2.6_f32, -0.1, 0.55, 195.0], [2.6, 0.1, 0.55, 195.0]];
        let mut depth = make_depth_frame(640, 480, 2600);
        set_depth_rect(
            &mut depth,
            obs.mask.u_min as usize,
            obs.mask.u_max as usize,
            obs.mask.v_min as usize,
            obs.mask.v_max as usize,
            0,
        );
        let dctx = DepthGlassContext { frame: &depth, fallback_scale: 0.001 };
        let mut gg = GlassGuardDetector::default();
        assert!(!gg.ingest_observations_and_scan(
            robot_pos, 0.0, 0.0, &cam, &[obs.clone()], &scan_xyzh, 4, Some(&glint), Some(dctx), 1.00,
        ));
        assert_eq!(gg.active_plane_count(), 0);
        assert_eq!(
            gg.caution_speed_cap_mps([1.4, 0.0, 0.45], 0.0, 1.05),
            Some(0.30),
            "tentative frameless candidate must emit caution immediately on frame 1"
        );
        assert!(!gg.ingest_observations_and_scan(
            robot_pos, 0.0, 0.0, &cam, &[obs.clone()], &scan_xyzh, 4, Some(&glint), Some(dctx), 1.12,
        ));
        assert_eq!(gg.caution_speed_cap_mps([1.4, 0.0, 0.45], 0.0, 1.15), Some(0.30));
        assert!(gg.ingest_observations_and_scan(
            robot_pos, 0.0, 0.0, &cam, &[obs], &scan_xyzh, 4, Some(&glint), Some(dctx), 1.24,
        ));
        assert_eq!(gg.active_plane_count(), 1);
        assert!(gg.caution_zones().is_empty(), "confirmed hard plane clears replaced caution");
    }

    // Adversarial wire/RLE fuzzing must never panic, allocate unbounded memory, or emit NaN,
    // and must decode exact Python `build_glass_payload()` wire JSON cleanly.
    #[test]
    fn adversarial_glass_json_fuzz_and_wire_contract() {
        // Exact wire shape emitted by `src/perception/glass_observation.py::build_glass_payload`.
        let py_wire = br#"{"schema":"glass_observation_v1","stamp_s":123.45,"depth_stamp_s":123.44,"frame_id":"cam_color","source_generation":3,"image_w":640,"image_h":480,"instances":[{"id":7,"label":"glass door","confidence":0.92,"bbox":[160.0,80.0,480.0,360.0],"mask_w":8,"mask_h":6,"mask_rle":[10,4,4,4,4,4,4,4,10]}],"intrinsics":{"width":640,"height":480,"fx":615.0,"fy":615.0,"cx":320.0,"cy":240.0,"depth_scale":0.001}}"#;
        let dec = decode_glass_observation_json(py_wire).expect("valid Python wire payload");
        assert_eq!(dec.stamp_s, 123.45);
        assert_eq!(dec.depth_stamp_s, Some(123.44));
        assert_eq!(dec.source_generation, 3);
        assert_eq!((dec.image_w, dec.image_h), (640, 480));
        let intr = dec.intrinsics.expect("valid intrinsics");
        assert!((intr.depth_scale - 0.001).abs() < 1e-9);
        assert_eq!(dec.instances.len(), 1);
        assert!(dec.instances[0].is_real_prediction);
        assert!(!dec.instances[0].mask_bits.is_empty());
        assert!(!dec.instances[0].bottom_edge_uv.is_empty());

        // Malformed / adversarial payloads must reject cleanly or drop bad instances without panicking.
        let bad_payloads: &[&[u8]] = &[
            b"",
            b"{",
            b"null",
            br#"{"schema":"wrong_v0","stamp_s":1.0,"image_w":640,"image_h":480,"instances":[]}"#,
            br#"{"schema":"glass_observation_v1","stamp_s":-1.0,"image_w":640,"image_h":480,"instances":[]}"#,
            br#"{"schema":"glass_observation_v1","stamp_s":0.0,"image_w":640,"image_h":480,"instances":[]}"#,
            br#"{"schema":"glass_observation_v1","stamp_s":1.0,"width":640,"height":480,"instances":[]}"#,
            br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":0,"image_h":480,"instances":[]}"#,
            br#"{"schema":"glass_observation_v1","stamp_s":1.0,"image_w":640,"image_h":2,"instances":[]}"#,
        ];
        for raw in bad_payloads {
            assert!(decode_glass_observation_json(raw).is_none());
        }

        // Valid outer header with adversarial instances: overflow RLE, negative run, truncated RLE,
        // huge mask dims, reversed/OOB bbox, non-glass label, zero confidence, and >MAX instances.
        let mut arr = Vec::new();
        arr.push(serde_json::json!({
            "label": "glass_wall", "confidence": 0.9, "bbox": [100.0, 80.0, 300.0, 320.0],
            "mask_w": 100000, "mask_h": 100000, "mask_rle": [18446744073709551615u64]
        }));
        arr.push(serde_json::json!({
            "label": "glass", "confidence": 0.9, "bbox": [100.0, 80.0, 300.0, 320.0],
            "mask_w": 8, "mask_h": 6, "mask_rle": [-5, 53]
        }));
        arr.push(serde_json::json!({
            "label": "glass", "confidence": 0.9, "bbox": [300.0, 320.0, 100.0, 80.0],
            "mask_w": 8, "mask_h": 6, "mask_rle": [10, 4]
        }));
        arr.push(serde_json::json!({
            "label": "chair", "confidence": 0.99, "bbox": [100.0, 80.0, 300.0, 320.0]
        }));
        arr.push(serde_json::json!({
            "label": "glass", "confidence": 0.0, "bbox": [100.0, 80.0, 300.0, 320.0]
        }));
        for i in 0..32 {
            arr.push(serde_json::json!({
                "label": "glass", "confidence": 0.85,
                "bbox": [50.0 + i as f64, 50.0, 250.0 + i as f64, 300.0]
            }));
        }
        let adv = serde_json::json!({
            "schema": GLASS_OBSERVATION_SCHEMA,
            "stamp_s": 10.0,
            "depth_stamp_s": -5.0,
            "image_w": 640,
            "image_h": 480,
            "intrinsics": {"width": 640, "height": 480, "fx": 0.0, "fy": 500.0, "cx": 320.0, "cy": 240.0},
            "instances": arr,
        });
        let dec_adv = decode_glass_observation_json(adv.to_string().as_bytes()).unwrap();
        assert_eq!(dec_adv.depth_stamp_s, None, "negative depth_stamp_s must be ignored");
        assert!(dec_adv.intrinsics.is_none(), "fx=0 intrinsics must be rejected");
        assert!(dec_adv.instances.len() <= MAX_SEMANTIC_MASKS);
        for inst in &dec_adv.instances {
            assert!(inst.mask_bits.is_empty(), "malformed RLE must degrade to empty bits cleanly");
            assert!(inst.mask.u_min.is_finite() && inst.mask.u_max.is_finite());
            assert!(inst.mask.v_min.is_finite() && inst.mask.v_max.is_finite());
        }
    }

    // Sliding glass door opening mid-approach must expire its barrier cleanly and never re-lock
    // on bright jamb posts; oblique ~45 deg glass pane with interior glint must confirm cleanly.
    #[test]
    fn sliding_door_and_oblique_pane() {
        let cam = CameraModel2d::default();
        let robot_pos = [0.0, 0.0, 0.45];
        let p0 = [2.8, 0.75];
        let p1 = [2.8, -0.75];
        let obs = make_frameless_obs(&cam, robot_pos, 0.0, p0, p1, 0.0);
        let mut scan_xyzh = Vec::new();
        for ix in 1..=9 {
            for iy in -4..=4 {
                scan_xyzh.extend_from_slice(&[ix as f32 * 0.4, iy as f32 * 0.35, 0.0, 0.0]);
            }
        }
        let glint = vec![[2.8_f32, -0.10, 0.55, 200.0], [2.8, 0.10, 0.55, 200.0]];
        let mut depth_closed = make_depth_frame(640, 480, 2800);
        set_depth_rect(
            &mut depth_closed,
            obs.mask.u_min as usize,
            obs.mask.u_max as usize,
            obs.mask.v_min as usize,
            obs.mask.v_max as usize,
            0,
        );
        let dctx_closed = DepthGlassContext { frame: &depth_closed, fallback_scale: 0.001 };
        let mut gg = GlassGuardDetector::default();
        for i in 0..3 {
            let t = 1.0 + i as f64 * 0.15;
            gg.ingest_observations_and_scan(
                robot_pos, 0.0, 0.0, &cam, &[obs.clone()], &scan_xyzh, 4,
                Some(&glint), Some(dctx_closed), t,
            );
        }
        assert_eq!(gg.active_plane_count(), 1, "closed sliding door must confirm");

        // Door slides open: no glass mask, only bright metal door-jamb posts at endpoints.
        let jambs_only = vec![
            [2.8_f32, 0.76, 0.55, 220.0],
            [2.8, 0.74, 0.75, 220.0],
            [2.8, -0.76, 0.55, 220.0],
            [2.8, -0.74, 0.75, 220.0],
        ];
        let depth_open = make_depth_frame(640, 480, 5000);
        let dctx_open = DepthGlassContext { frame: &depth_open, fallback_scale: 0.001 };
        // After plane TTL expires, open doorway with bright jambs must stay unlocked.
        let t_open = 1.3 + GlassGuardDetector::CONFIRMED_TTL_S + 2.0;
        gg.ingest_observations_and_scan(
            robot_pos, 0.0, 0.0, &cam, &[], &scan_xyzh, 4,
            Some(&jambs_only), Some(dctx_open), t_open,
        );
        assert_eq!(gg.active_plane_count(), 0, "opened sliding door must clear after TTL");
        assert!(
            !has_coplanar_positive_lidar_cue(p0, p1, ([0.0, 0.0, 1.0], 0.0, true), &jambs_only, 140.0),
            "open doorway jambs must never count as interior glass cues"
        );

        // Oblique ~45 deg frameless glass pane with interior glint + depth dropout locks cleanly.
        let ob0 = [2.2, 0.85];
        let ob1 = [3.2, -0.15];
        let ob_obs = make_frameless_obs(&cam, robot_pos, 0.0, ob0, ob1, 0.0);
        let ob_glint = vec![[2.65_f32, 0.40, 0.55, 195.0], [2.75, 0.30, 0.55, 195.0]];
        let mut depth_ob = make_depth_frame(640, 480, 2700);
        set_depth_rect(
            &mut depth_ob,
            ob_obs.mask.u_min as usize,
            ob_obs.mask.u_max as usize,
            ob_obs.mask.v_min as usize,
            ob_obs.mask.v_max as usize,
            0,
        );
        let dctx_ob = DepthGlassContext { frame: &depth_ob, fallback_scale: 0.001 };
        for i in 0..3 {
            let t = t_open + 1.0 + i as f64 * 0.15;
            gg.ingest_observations_and_scan(
                robot_pos, 0.0, 0.0, &cam, &[ob_obs.clone()], &scan_xyzh, 4,
                Some(&ob_glint), Some(dctx_ob), t,
            );
        }
        assert_eq!(gg.active_plane_count(), 1, "oblique glass pane with glint+depth must confirm");
    }
}
