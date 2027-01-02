//! RGB-D tracking, observation assembly, and image decoding.

pub(crate) mod live;
pub use live::{
    start_live_intake, LiveIntakeConfig, LiveIntakeHandle, LivePoseMapSnapshot, PoseMapProvider,
};

use crate::backends::{AppearanceBackend, DetectorBackend};
use lingtu_follow_core::byte_track::ByteTracker2D;
use lingtu_follow_core::codec::nv12_to_bgr;
use lingtu_follow_core::projection::project_person_3d;
use lingtu_follow_core::{
    decode_depth_image, is_person_label, BBox2D, CameraIntrinsics, DepthBuffer, Detection2D,
    Detection3D, ImageBgr, ObservationStatus, RobotPose, SemanticObservation, Transform3D,
};
use std::collections::HashMap;
use std::sync::Arc;

pub const MAX_SENSOR_SKEW_S: f64 = 0.10;
pub const MAX_ATTITUDE_DT_S: f64 = 0.50;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraExtrinsics {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

impl Default for CameraExtrinsics {
    fn default() -> Self {
        Self {
            x: 0.35,
            y: 0.0,
            z: 0.10,
            roll: -std::f64::consts::FRAC_PI_2,
            pitch: 0.0,
            yaw: -std::f64::consts::FRAC_PI_2,
        }
    }
}

impl CameraExtrinsics {
    pub fn to_mat4(self) -> Transform3D {
        let (sr, cr) = self.roll.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        let (sy, cy) = self.yaw.sin_cos();
        [
            [
                cy * cp,
                cy * sp * sr - sy * cr,
                cy * sp * cr + sy * sr,
                self.x,
            ],
            [
                sy * cp,
                sy * sp * sr + cy * cr,
                sy * sp * cr - cy * sr,
                self.y,
            ],
            [-sp, cp * sr, cp * cr, self.z],
            [0.0, 0.0, 0.0, 1.0],
        ]
    }
}

pub fn pose_to_mat4(pose: &RobotPose) -> Transform3D {
    let (sy, cy) = pose.yaw.sin_cos();
    [
        [cy, -sy, 0.0, pose.x],
        [sy, cy, 0.0, pose.y],
        [0.0, 0.0, 1.0, pose.z],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// Build SE(3) map-from-robot transform from XYZ position and quaternion `[x, y, z, w]`.
pub fn pose_quat_to_mat4(x: f64, y: f64, z: f64, q: [f64; 4]) -> Transform3D {
    let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if !norm.is_finite() || norm <= 1e-12 {
        return [
            [1.0, 0.0, 0.0, x],
            [0.0, 1.0, 0.0, y],
            [0.0, 0.0, 1.0, z],
            [0.0, 0.0, 0.0, 1.0],
        ];
    }
    let (qx, qy, qz, qw) = (q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm);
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
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy), x],
        [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx), y],
        [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy), z],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// Exact center-ray pixel shift caused by camera attitude change between two frames.
pub fn camera_ray_shift_prior(
    prev_mfc: &Transform3D,
    curr_mfc: &Transform3D,
    k: &CameraIntrinsics,
) -> Option<[f32; 2]> {
    if !k.fx.is_finite() || !k.fy.is_finite() || k.fx <= 0.0 || k.fy <= 0.0 {
        return None;
    }
    let pz = [prev_mfc[0][2], prev_mfc[1][2], prev_mfc[2][2]];
    let rx = curr_mfc[0][0] * pz[0] + curr_mfc[1][0] * pz[1] + curr_mfc[2][0] * pz[2];
    let ry = curr_mfc[0][1] * pz[0] + curr_mfc[1][1] * pz[1] + curr_mfc[2][1] * pz[2];
    let rz = curr_mfc[0][2] * pz[0] + curr_mfc[1][2] * pz[1] + curr_mfc[2][2] * pz[2];
    if !rx.is_finite() || !ry.is_finite() || !rz.is_finite() || rz <= 1e-3 {
        return None;
    }
    Some([(k.fx * (rx / rz)) as f32, (k.fy * (ry / rz)) as f32])
}

#[derive(Debug, Clone, Copy)]
struct StampedAttitude {
    mfc: Transform3D,
    source_ts: f64,
    source_generation: i64,
    dims: (u32, u32),
}

fn mul_mat4(a: &Transform3D, b: &Transform3D) -> Transform3D {
    let mut out = [[0.0_f64; 4]; 4];
    for r in 0..4 {
        for c in 0..4 {
            out[r][c] = (0..4).map(|k| a[r][k] * b[k][c]).sum();
        }
    }
    out
}

pub struct RgbDPerceptionPipeline {
    extrinsics: Transform3D,
    tracker: ByteTracker2D,
    sequence: u64,
    product_session_id: String,
    default_intrinsics: Option<CameraIntrinsics>,
    last_attitude: Option<StampedAttitude>,
    dino_refresh_interval_s: f64,
    dino_cache: HashMap<i64, (f64, Vec<f32>)>,
}

impl RgbDPerceptionPipeline {
    pub fn new(
        extrinsics: CameraExtrinsics,
        product_session_id: impl Into<String>,
        default_intrinsics: Option<CameraIntrinsics>,
    ) -> Self {
        Self {
            extrinsics: extrinsics.to_mat4(),
            tracker: ByteTracker2D::new(15, 0.45, 0.1, 0.5, 30, 0.8, 0.5),
            sequence: 0,
            product_session_id: product_session_id.into(),
            default_intrinsics,
            last_attitude: None,
            dino_refresh_interval_s: 0.0,
            dino_cache: HashMap::new(),
        }
    }

    pub fn set_dino_refresh_interval_s(&mut self, seconds: f64) {
        self.dino_refresh_interval_s = if seconds.is_finite() {
            seconds.max(0.0)
        } else {
            0.0
        };
    }

    #[allow(clippy::too_many_arguments)]
    pub async fn process_frame(
        &mut self,
        bgr: ImageBgr,
        depth: Option<DepthBuffer>,
        intrinsics: Option<CameraIntrinsics>,
        pose: Option<RobotPose>,
        source_generation: i64,
        source_ts: f64,
        prompt: &str,
        confidence: f32,
        detector: Option<&Arc<dyn DetectorBackend>>,
        appearance: Option<&Arc<dyn AppearanceBackend>>,
    ) -> SemanticObservation {
        self.process_frame_with_attitude(
            bgr,
            depth,
            intrinsics,
            pose,
            None,
            None,
            source_generation,
            source_ts,
            prompt,
            confidence,
            detector,
            appearance,
        )
        .await
    }

    #[allow(clippy::too_many_arguments)]
    pub async fn process_frame_with_attitude(
        &mut self,
        bgr: ImageBgr,
        depth: Option<DepthBuffer>,
        intrinsics: Option<CameraIntrinsics>,
        pose: Option<RobotPose>,
        pose_quat: Option<[f64; 4]>,
        pose_ts: Option<f64>,
        source_generation: i64,
        source_ts: f64,
        prompt: &str,
        confidence: f32,
        detector: Option<&Arc<dyn DetectorBackend>>,
        appearance: Option<&Arc<dyn AppearanceBackend>>,
    ) -> SemanticObservation {
        self.process_frame_with_context(
            bgr,
            depth.map(Arc::new),
            intrinsics,
            pose,
            pose_quat,
            pose_ts,
            source_generation,
            source_ts,
            "",
            0,
            prompt,
            confidence,
            detector,
            appearance,
        )
        .await
    }

    #[allow(clippy::too_many_arguments)]
    pub async fn process_frame_with_context(
        &mut self,
        bgr: ImageBgr,
        depth: Option<Arc<DepthBuffer>>,
        intrinsics: Option<CameraIntrinsics>,
        pose: Option<RobotPose>,
        pose_quat: Option<[f64; 4]>,
        pose_ts: Option<f64>,
        source_generation: i64,
        source_ts: f64,
        map_id: &str,
        content_epoch: i64,
        prompt: &str,
        confidence: f32,
        detector: Option<&Arc<dyn DetectorBackend>>,
        appearance: Option<&Arc<dyn AppearanceBackend>>,
    ) -> SemanticObservation {
        self.sequence += 1;
        let cam_info = intrinsics.or_else(|| self.default_intrinsics.clone());
        let valid_k = cam_info.as_ref().filter(|k| {
            k.width == bgr.width
                && k.height == bgr.height
                && k.fx.is_finite()
                && k.fy.is_finite()
                && k.fx > 0.0
                && k.fy > 0.0
        });
        let pose_valid = pose.as_ref().is_some_and(|p| {
            p.frame_id == "map"
                && p.x.is_finite()
                && p.y.is_finite()
                && p.z.is_finite()
                && p.yaw.is_finite()
        });
        let pose_fresh = pose_valid
            && pose_ts.is_none_or(|pt| {
                pt.is_finite() && pt > 0.0 && (source_ts - pt).abs() <= MAX_SENSOR_SKEW_S
            });
        let obs_pose = if pose_fresh { pose } else { None };
        let map_from_camera = obs_pose.as_ref().map(|p| {
            let map_from_robot = match pose_quat {
                Some(q) => pose_quat_to_mat4(p.x, p.y, p.z, q),
                None => pose_to_mat4(p),
            };
            mul_mat4(&map_from_robot, &self.extrinsics)
        });

        let dims = (bgr.width, bgr.height);
        let mut prior_shift = [0.0_f32; 2];
        if let (Some(curr_mfc), Some(k)) = (map_from_camera.as_ref(), valid_k) {
            if let Some(prev) = self.last_attitude {
                let dt = source_ts - prev.source_ts;
                if prev.source_generation == source_generation
                    && prev.dims == dims
                    && dt > 0.0
                    && dt <= MAX_ATTITUDE_DT_S
                {
                    if let Some(p) = camera_ray_shift_prior(&prev.mfc, curr_mfc, k) {
                        prior_shift = p;
                    }
                }
            }
            self.last_attitude = Some(StampedAttitude {
                mfc: *curr_mfc,
                source_ts,
                source_generation,
                dims,
            });
        } else {
            self.last_attitude = None;
        }

        let depth_fresh = depth.as_ref().is_some_and(|db| {
            db.is_valid_shape(bgr.width, bgr.height)
                && db.ts.is_finite()
                && db.ts > 0.0
                && (db.ts - source_ts).abs() <= MAX_SENSOR_SKEW_S
        });
        let bgr = Arc::new(bgr);
        let mut status = ObservationStatus::Unavailable;
        let mut reason = String::new();
        let mut detections_3d = Vec::new();
        if let Some(backend) = detector {
            match backend
                .detect_arc(
                    Arc::clone(&bgr),
                    prompt,
                    confidence,
                    source_ts,
                    "default",
                    source_generation.max(0) as u64,
                )
                .await
            {
                Ok(raw) => {
                    let mut filtered = filter_detections(raw, prompt);
                    let app_dino = appearance.filter(|app| app.has_dino());
                    if !backend.has_internal_tracker() {
                        if let Some(app) = app_dino {
                            if self.tracker.has_missed_tracks_with_appearance()
                                && !filtered.is_empty()
                            {
                                // Missed tracks hold appearance features: pre-extract DINO even for
                                // single detections so Round-4 GIoU+DINO Re-Link can match them.
                                add_dino_features(&mut filtered, &bgr, app.as_ref()).await;
                            } else if filtered.len() > 1 {
                                if self.dino_refresh_interval_s <= 0.0 {
                                    add_dino_features(&mut filtered, &bgr, app.as_ref()).await;
                                } else {
                                    // Only pre-extract DINO before ByteTracker2D for boxes near/overlapping
                                    // another person; well-separated people reuse cached per-track features.
                                    let mask = crossing_pair_mask(&filtered);
                                    if mask.iter().any(|&v| v) {
                                        add_dino_features_masked(
                                            &mut filtered,
                                            &mask,
                                            &bgr,
                                            app.as_ref(),
                                        )
                                        .await;
                                    }
                                }
                            }
                        }
                    }
                    let mut tracked = if backend.has_internal_tracker() {
                        filtered
                    } else {
                        self.tracker.update_with_camera_shift(
                            &filtered,
                            Some(&bgr),
                            Some(source_ts),
                            prior_shift,
                        )
                    };
                    if let Some(app) = app_dino {
                        let newly_encoded = self
                            .populate_dino_features(&mut tracked, &bgr, source_ts, app.as_ref())
                            .await;
                        if !backend.has_internal_tracker() {
                            for (d, encoded) in tracked.iter().zip(newly_encoded) {
                                if encoded {
                                    if let (Some(tid), Some(feat)) =
                                        (d.track_id, d.dino_feature.as_deref())
                                    {
                                        self.tracker.update_track_appearance(tid, feat, d.score);
                                    }
                                }
                            }
                        }
                    }
                    detections_3d = project_detections(
                        tracked,
                        depth.as_deref().filter(|_| depth_fresh),
                        valid_k,
                        map_from_camera.as_ref(),
                        source_ts,
                    );
                    status = if detections_3d.is_empty() {
                        ObservationStatus::Negative
                    } else if map_from_camera.is_none() {
                        reason = "missing_or_stale_map_pose".into();
                        ObservationStatus::Degraded
                    } else if !depth_fresh || valid_k.is_none() {
                        reason = "missing_or_stale_depth_or_camera_info".into();
                        ObservationStatus::Degraded
                    } else {
                        ObservationStatus::Positive
                    };
                }
                Err(err) => {
                    status = ObservationStatus::Error;
                    reason = err;
                }
            }
        } else {
            reason = "detector_unavailable".into();
        }

        // All backend futures have dropped their Arc clones, so try_unwrap moves without copying.
        let bgr = Arc::try_unwrap(bgr).unwrap_or_else(|shared| (*shared).clone());

        SemanticObservation {
            product_session_id: self.product_session_id.clone(),
            sequence: self.sequence,
            source_generation,
            map_id: map_id.to_owned(),
            content_epoch,
            status,
            reason,
            source_ts,
            robot_pose: obs_pose,
            map_from_camera,
            camera_info: cam_info,
            image: Some(bgr),
            depth,
            detections: detections_3d,
        }
    }

    async fn populate_dino_features(
        &mut self,
        tracked: &mut [Detection2D],
        bgr: &Arc<ImageBgr>,
        source_ts: f64,
        app: &dyn AppearanceBackend,
    ) -> Vec<bool> {
        if self.dino_refresh_interval_s <= 0.0 {
            let missing: Vec<bool> = tracked.iter().map(|d| d.dino_feature.is_none()).collect();
            add_dino_features(tracked, bgr, app).await;
            self.update_dino_cache(tracked, source_ts, None);
            return tracked
                .iter()
                .zip(missing)
                .map(|(d, was_missing)| was_missing && d.dino_feature.is_some())
                .collect();
        }

        // First record tracks that were already freshly encoded pre-track (crossing/re-link).
        let mut fresh_mask: Vec<bool> = tracked.iter().map(|d| d.dino_feature.is_some()).collect();
        let mut encode_mask = vec![false; tracked.len()];
        let mut oldest_stale: Option<(usize, f64)> = None;

        for (idx, d) in tracked.iter_mut().enumerate() {
            if !is_person_label(&d.label) || d.dino_feature.is_some() {
                continue;
            }
            if let Some(tid) = d.track_id {
                if let Some((cached_ts, cached_feat)) = self.dino_cache.get(&tid) {
                    let dt = source_ts - *cached_ts;
                    if dt >= 0.0 && dt < self.dino_refresh_interval_s {
                        d.dino_feature = Some(cached_feat.clone());
                        continue;
                    }
                    // Stagger cached track refreshes to at most 1 per frame to avoid N*latency spikes.
                    let age = if dt.is_finite() {
                        dt.abs()
                    } else {
                        f64::INFINITY
                    };
                    if oldest_stale.is_none_or(|(_, best_age)| age > best_age) {
                        oldest_stale = Some((idx, age));
                    }
                    d.dino_feature = Some(cached_feat.clone());
                    continue;
                }
            }
            // Brand-new or untracked person encodes immediately on first sight.
            encode_mask[idx] = true;
        }

        if let Some((stale_idx, _)) = oldest_stale {
            if !encode_mask.iter().any(|&v| v) {
                tracked[stale_idx].dino_feature = None;
                encode_mask[stale_idx] = true;
            }
        }

        let mut newly_encoded = vec![false; tracked.len()];
        if encode_mask.iter().any(|&v| v) {
            add_dino_features_masked(tracked, &encode_mask, bgr, app).await;
            for (idx, need) in encode_mask.iter().enumerate() {
                if *need && tracked[idx].dino_feature.is_some() {
                    fresh_mask[idx] = true;
                    newly_encoded[idx] = true;
                }
            }
        }

        self.update_dino_cache(tracked, source_ts, Some(&fresh_mask));
        newly_encoded
    }

    fn update_dino_cache(
        &mut self,
        tracked: &[Detection2D],
        source_ts: f64,
        fresh_mask: Option<&[bool]>,
    ) {
        if self.dino_cache.len() > 16 {
            self.dino_cache
                .retain(|_, (ts, _)| (source_ts - *ts).abs() <= 10.0);
        }
        for (idx, d) in tracked.iter().enumerate() {
            if fresh_mask.is_some_and(|m| !m[idx]) {
                continue;
            }
            if let (Some(tid), Some(feat)) = (d.track_id, d.dino_feature.as_ref()) {
                self.dino_cache.insert(tid, (source_ts, feat.clone()));
            }
        }
    }
}

/// Mark person detections that overlap or sit close to another person (crossing risk).
fn crossing_pair_mask(dets: &[Detection2D]) -> Vec<bool> {
    let n = dets.len();
    let mut mask = vec![false; n];
    for i in 0..n {
        if !is_person_label(&dets[i].label) {
            continue;
        }
        let a = dets[i].bbox;
        let aw = (a[2] - a[0]).max(1.0);
        let ah = (a[3] - a[1]).max(1.0);
        for j in (i + 1)..n {
            if !is_person_label(&dets[j].label) {
                continue;
            }
            let b = dets[j].bbox;
            let bw = (b[2] - b[0]).max(1.0);
            let bh = (b[3] - b[1]).max(1.0);
            let pad_x = 0.25 * aw.min(bw);
            let pad_y = 0.15 * ah.min(bh);
            if a[0] - pad_x <= b[2]
                && b[0] - pad_x <= a[2]
                && a[1] - pad_y <= b[3]
                && b[1] - pad_y <= a[3]
            {
                mask[i] = true;
                mask[j] = true;
            }
        }
    }
    mask
}

fn filter_detections(mut raw: Vec<Detection2D>, prompt: &str) -> Vec<Detection2D> {
    // Drop invalid or tiny noise detections before tracker, DINO, and 3D depth work.
    let person_only = prompt.trim().is_empty() || is_person_label(prompt);
    raw.retain(|d| {
        d.bbox.iter().all(|v| v.is_finite())
            && (d.bbox[2] - d.bbox[0]) >= 12.0
            && (d.bbox[3] - d.bbox[1]) >= 12.0
            && (!person_only || is_person_label(&d.label))
    });
    raw
}

fn valid_roi_min_px(img: &ImageBgr, bbox: BBox2D, min_px: i64) -> bool {
    if !img.is_valid() || !bbox.iter().all(|v| v.is_finite()) {
        return false;
    }
    let w = img.width as i64;
    let h = img.height as i64;
    let x1 = (bbox[0] as i64).clamp(0, w);
    let y1 = (bbox[1] as i64).clamp(0, h);
    let x2 = (bbox[2] as i64).clamp(0, w);
    let y2 = (bbox[3] as i64).clamp(0, h);
    x2 - x1 >= min_px && y2 - y1 >= min_px
}

async fn add_dino_features(
    tracked: &mut [Detection2D],
    bgr: &Arc<ImageBgr>,
    app: &dyn AppearanceBackend,
) {
    let mask = vec![true; tracked.len()];
    add_dino_features_masked(tracked, &mask, bgr, app).await;
}

async fn add_dino_features_masked(
    tracked: &mut [Detection2D],
    mask: &[bool],
    bgr: &Arc<ImageBgr>,
    app: &dyn AppearanceBackend,
) {
    let (detections, bboxes): (Vec<_>, Vec<BBox2D>) = tracked
        .iter_mut()
        .enumerate()
        .filter(|(idx, d)| {
            mask.get(*idx).copied().unwrap_or(false)
                && is_person_label(&d.label)
                && d.dino_feature.is_none()
                && valid_roi_min_px(bgr, d.bbox, 10)
        })
        .map(|(_, d)| {
            let bbox = d.bbox;
            (d, bbox)
        })
        .unzip();
    if bboxes.is_empty() {
        return;
    }
    if let Ok(features) = app.encode_dino_rois(Arc::clone(bgr), bboxes).await {
        for (detection, feature) in detections.into_iter().zip(features) {
            detection.dino_feature = Some(feature);
        }
    }
}

fn project_detections(
    tracked: Vec<Detection2D>,
    depth: Option<&DepthBuffer>,
    intrinsics: Option<&CameraIntrinsics>,
    map_from_camera: Option<&Transform3D>,
    source_ts: f64,
) -> Vec<Detection3D> {
    let mut fallback_idx = 0;
    tracked
        .into_iter()
        .map(|d| {
            let bbox = d.bbox.map(f64::from);
            let position = match (depth, intrinsics, map_from_camera) {
                (Some(db), Some(k), Some(mfc)) => project_person_3d(bbox, db, k, Some(mfc)),
                _ => None,
            };
            let id = match d.track_id {
                Some(tid) => format!("p_{tid}"),
                None => {
                    fallback_idx += 1;
                    format!("det_{fallback_idx}")
                }
            };
            Detection3D {
                id,
                label: d.label,
                confidence: d.score as f64,
                bbox_2d: bbox,
                position,
                dino_feature: d.dino_feature,
                ts: source_ts,
            }
        })
        .collect()
}

fn pixel_rows(
    data: &[u8],
    width: u32,
    height: u32,
    stride: u32,
    bpp: usize,
) -> Option<impl Iterator<Item = &[u8]>> {
    let row_bytes = (width as usize).checked_mul(bpp)?;
    let stride = if stride == 0 {
        row_bytes
    } else {
        stride as usize
    };
    if row_bytes == 0 || height == 0 || stride < row_bytes {
        return None;
    }
    let end = (height as usize - 1)
        .checked_mul(stride)?
        .checked_add(row_bytes)?;
    Some(
        data.get(..end)?
            .chunks(stride)
            .map(move |row| &row[..row_bytes]),
    )
}

fn decode_color(
    data: &[u8],
    encoding: &str,
    width: u32,
    height: u32,
    stride: u32,
) -> Option<ImageBgr> {
    let encoding = encoding.trim();
    let pixels = if encoding.eq_ignore_ascii_case("nv12") {
        let stride = if stride == 0 { width } else { stride };
        nv12_to_bgr(data, width as usize, height as usize, stride as usize)?
    } else {
        let rgb = encoding.eq_ignore_ascii_case("rgb8");
        if !rgb && !encoding.is_empty() && !encoding.eq_ignore_ascii_case("bgr8") {
            return None;
        }
        let row_bytes = (width as usize).checked_mul(3)?;
        let total_bytes = row_bytes.checked_mul(height as usize)?;
        if !rgb && (stride == 0 || stride as usize == row_bytes) && total_bytes > 0 {
            data.get(..total_bytes)?.to_vec()
        } else {
            let rows = pixel_rows(data, width, height, stride, 3)?;
            let mut out = vec![0u8; total_bytes];
            for (src_row, dst_row) in rows.zip(out.chunks_exact_mut(row_bytes)) {
                if rgb {
                    for (sp, dp) in src_row.chunks_exact(3).zip(dst_row.chunks_exact_mut(3)) {
                        dp[0] = sp[2];
                        dp[1] = sp[1];
                        dp[2] = sp[0];
                    }
                } else {
                    dst_row.copy_from_slice(src_row);
                }
            }
            out
        }
    };
    Some(ImageBgr {
        width,
        height,
        data: pixels,
    })
}

#[cfg(any(unix, test))]
pub(crate) fn decode_depth(
    data: &[u8],
    encoding: &str,
    width: u32,
    height: u32,
    stride: u32,
    ts: f64,
    depth_scale: f64,
) -> Option<DepthBuffer> {
    decode_depth_endian(data, encoding, false, width, height, stride, ts, depth_scale)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn decode_depth_endian(
    data: &[u8],
    encoding: &str,
    is_bigendian: bool,
    width: u32,
    height: u32,
    stride: u32,
    ts: f64,
    depth_scale: f64,
) -> Option<DepthBuffer> {
    let enc = if encoding.trim().is_empty() {
        "16UC1"
    } else {
        encoding
    };
    let scale = if depth_scale.is_finite() && depth_scale > 0.0 && depth_scale <= 0.1 {
        depth_scale
    } else {
        0.001
    };
    decode_depth_image(
        width,
        height,
        stride,
        enc,
        is_bigendian,
        data,
        ts,
        scale,
        [0.3, 6.0],
    )
}
