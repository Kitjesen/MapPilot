//! Live Zenoh/SHM frame intake, idle gating, and `map -> odom` TF alignment.

use super::{decode_color, decode_depth_endian, CameraExtrinsics, RgbDPerceptionPipeline};
use crate::depth_shm::{DepthFrameSample, DepthShmReader};
use crate::runtime::FollowRuntime;
use lingtu_camera_rt::shm::{ColorFrame, ColorReader};
use lingtu_follow_core::{CameraIntrinsics, DepthBuffer, ImageBgr, RobotPose};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedSubscriber};
use std::fmt;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone, Default)]
pub struct LivePoseMapSnapshot {
    pub pose_map: Option<(RobotPose, [f64; 4])>,
    pub map_id: String,
    pub content_epoch: i64,
}

pub type PoseMapProvider = Arc<dyn Fn() -> LivePoseMapSnapshot + Send + Sync>;

#[derive(Clone)]
pub struct LiveIntakeConfig {
    pub domain_id: u32,
    pub color_shm_name: String,
    pub depth_shm_name: String,
    pub extrinsics: CameraExtrinsics,
    pub default_intrinsics: Option<CameraIntrinsics>,
    pub min_period_ms: u64,
    pub dino_refresh_s: f64,
    pub pose_map_provider: Option<PoseMapProvider>,
}

impl fmt::Debug for LiveIntakeConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LiveIntakeConfig")
            .field("domain_id", &self.domain_id)
            .field("color_shm_name", &self.color_shm_name)
            .field("depth_shm_name", &self.depth_shm_name)
            .field("extrinsics", &self.extrinsics)
            .field("default_intrinsics", &self.default_intrinsics)
            .field("min_period_ms", &self.min_period_ms)
            .field("dino_refresh_s", &self.dino_refresh_s)
            .field("has_pose_map_provider", &self.pose_map_provider.is_some())
            .finish()
    }
}

impl Default for LiveIntakeConfig {
    fn default() -> Self {
        Self {
            domain_id: 0,
            color_shm_name: "/lingtu_camera_color".to_owned(),
            depth_shm_name: "/lingtu_camera_depth".to_owned(),
            extrinsics: CameraExtrinsics::default(),
            default_intrinsics: None,
            min_period_ms: 33,
            dino_refresh_s: 0.25,
            pose_map_provider: None,
        }
    }
}

pub struct LiveIntakeHandle {
    stop: Arc<AtomicBool>,
}

impl LiveIntakeHandle {
    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

impl Drop for LiveIntakeHandle {
    fn drop(&mut self) {
        self.stop();
    }
}

fn yaw_from_quat_arr(q: [f64; 4]) -> f64 {
    let [qx, qy, qz, qw] = q;
    let siny = 2.0 * (qw * qz + qx * qy);
    let cosy = qw * qw + qx * qx - qy * qy - qz * qz;
    siny.atan2(cosy)
}

fn normalize_quat(q: [f64; 4]) -> Option<[f64; 4]> {
    if !q.iter().all(|v| v.is_finite()) {
        return None;
    }
    let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    (norm.is_finite() && norm > 1e-9).then_some([q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm])
}

fn rotate_vec3(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let [qx, qy, qz, qw] = q;
    let [vx, vy, vz] = v;
    let tx = 2.0 * (qy * vz - qz * vy);
    let ty = 2.0 * (qz * vx - qx * vz);
    let tz = 2.0 * (qx * vy - qy * vx);
    [
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    ]
}

fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [ax, ay, az, aw] = a;
    let [bx, by, bz, bw] = b;
    let out = [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ];
    normalize_quat(out).unwrap_or([0.0, 0.0, 0.0, 1.0])
}

/// Convert `odom`-frame odometry into `map` frame using `map -> odom` TF when available.
pub(crate) fn apply_map_odom_tf(
    odom: &msg::Odometry,
    tf: Option<&msg::TransformStamped>,
) -> (RobotPose, [f64; 4]) {
    let raw_frame = odom.header.frame_id.trim().trim_start_matches('/');
    let ox = odom.pose.pose.position.x;
    let oy = odom.pose.pose.position.y;
    let oz = odom.pose.pose.position.z;
    let oq = [
        odom.pose.pose.orientation.x,
        odom.pose.pose.orientation.y,
        odom.pose.pose.orientation.z,
        odom.pose.pose.orientation.w,
    ];
    let raw_yaw = yaw_from_quat_arr(oq);
    if raw_frame == "map" {
        return (
            RobotPose {
                x: ox,
                y: oy,
                z: oz,
                yaw: raw_yaw,
                frame_id: "map".to_owned(),
            },
            oq,
        );
    }
    if raw_frame == "odom" {
        if let Some(t) = tf {
            let parent = t.header.frame_id.trim().trim_start_matches('/');
            let child = t.child_frame_id.trim().trim_start_matches('/');
            let frames_ok =
                (parent.is_empty() && child.is_empty()) || (parent == "map" && child == "odom");
            let tx = t.transform.translation.x;
            let ty = t.transform.translation.y;
            let tz = t.transform.translation.z;
            if frames_ok && tx.is_finite() && ty.is_finite() && tz.is_finite() {
                let raw_tq = [
                    t.transform.rotation.x,
                    t.transform.rotation.y,
                    t.transform.rotation.z,
                    t.transform.rotation.w,
                ];
                if let Some(tq) = normalize_quat(raw_tq) {
                    let p_rot = rotate_vec3(tq, [ox, oy, oz]);
                    let oq_norm = normalize_quat(oq).unwrap_or([0.0, 0.0, 0.0, 1.0]);
                    let q_map = quat_mul(tq, oq_norm);
                    let yaw_map = yaw_from_quat_arr(q_map);
                    return (
                        RobotPose {
                            x: tx + p_rot[0],
                            y: ty + p_rot[1],
                            z: tz + p_rot[2],
                            yaw: yaw_map,
                            frame_id: "map".to_owned(),
                        },
                        q_map,
                    );
                }
            }
        }
    }
    (
        RobotPose {
            x: ox,
            y: oy,
            z: oz,
            yaw: raw_yaw,
            frame_id: raw_frame.to_owned(),
        },
        oq,
    )
}

const MAX_SHM_AGE_NS: u64 = 2_000_000_000;

pub(crate) fn next_color(
    shm: &ColorFrame,
    new_frame: bool,
    now_ns: u64,
    take_dds: impl FnOnce() -> Option<msg::Image>,
) -> Option<(ImageBgr, i64, f64)> {
    if new_frame {
        let bgr = decode_color(
            &shm.payload,
            &shm.encoding,
            shm.width,
            shm.height,
            shm.stride,
        )?;
        return Some((
            bgr,
            shm.source_generation as i64,
            shm.timestamp_ns as f64 * 1e-9,
        ));
    }
    // An unchanged but fresh SHM frame still owns the stream generation.
    if shm.timestamp_ns != 0
        && now_ns
            .checked_sub(shm.timestamp_ns)
            .is_some_and(|age| age <= MAX_SHM_AGE_NS)
    {
        return None;
    }
    let img = take_dds()?;
    let bgr = decode_color(&img.data, &img.encoding, img.width, img.height, img.step)?;
    let ts = img.header.stamp.sec as f64 + img.header.stamp.nanosec as f64 * 1e-9;
    Some((bgr, 0, ts))
}

pub(crate) fn next_depth(
    shm_sample: Option<DepthFrameSample>,
    last_shm_ts_ns: &mut u64,
    now_ns: u64,
    depth_scale: f64,
    take_dds: impl FnOnce() -> Option<msg::Image>,
) -> Option<(Arc<DepthBuffer>, Option<CameraIntrinsics>)> {
    if let Some(sample) = shm_sample {
        *last_shm_ts_ns = sample.timestamp_ns;
        return Some((sample.buffer, sample.intrinsics));
    }
    // Fresh SHM depth stream takes precedence over DDS depth until SHM ages out.
    if *last_shm_ts_ns != 0
        && now_ns
            .checked_sub(*last_shm_ts_ns)
            .is_some_and(|age| age <= MAX_SHM_AGE_NS)
    {
        return None;
    }
    let img = take_dds()?;
    let db = image_msg_to_depth(&img, depth_scale)?;
    Some((Arc::new(db), None))
}

pub(crate) fn image_msg_to_depth(img: &msg::Image, depth_scale: f64) -> Option<DepthBuffer> {
    let ts = img.header.stamp.sec as f64 + img.header.stamp.nanosec as f64 * 1e-9;
    decode_depth_endian(
        &img.data,
        &img.encoding,
        img.is_bigendian,
        img.width,
        img.height,
        img.step,
        ts,
        depth_scale,
    )
}

fn camera_info_to_core(ci: &msg::CameraInfo) -> Option<CameraIntrinsics> {
    let fx = ci.k[0];
    let fy = ci.k[4];
    let cx = ci.k[2];
    let cy = ci.k[5];
    if !(fx.is_finite() && fy.is_finite() && fx > 1.0 && fy > 1.0) {
        return None;
    }
    let dist = [
        ci.d.first().copied().unwrap_or(0.0),
        ci.d.get(1).copied().unwrap_or(0.0),
        ci.d.get(2).copied().unwrap_or(0.0),
        ci.d.get(3).copied().unwrap_or(0.0),
        ci.d.get(4).copied().unwrap_or(0.0),
    ];
    let scale = if ci.depth_scale.is_finite() && ci.depth_scale > 0.0 && ci.depth_scale <= 0.1 {
        ci.depth_scale
    } else {
        0.001
    };
    Some(CameraIntrinsics {
        width: ci.width,
        height: ci.height,
        fx,
        fy,
        cx,
        cy,
        depth_scale: scale,
        dist,
    })
}

fn drain_map_odom_tf(
    sub: &TypedSubscriber<msg::TFMessage>,
    latest: &mut Option<msg::TransformStamped>,
) {
    while let Ok(Some((tf_msg, _))) = sub.take() {
        for t in tf_msg.transforms {
            if t.header.frame_id.trim().trim_start_matches('/') == "map"
                && t.child_frame_id.trim().trim_start_matches('/') == "odom"
            {
                *latest = Some(t);
            }
        }
    }
}

fn update_map_state(
    sub: &TypedSubscriber<msg::MapRuntimeState>,
    map_id: &mut String,
    content_epoch: &mut i64,
) {
    if let Ok(Some((ms, _, _))) = sub.take_latest() {
        if ms.active_map.present {
            *map_id = ms.active_map.map_id;
            *content_epoch = ms.active_map.content_epoch;
        } else {
            map_id.clear();
            *content_epoch = 0;
        }
    }
}

pub(crate) struct CapturedFrame {
    pub bgr: ImageBgr,
    pub source_generation: i64,
    pub source_ts: f64,
    pub depth: Option<Arc<DepthBuffer>>,
    pub intrinsics: Option<CameraIntrinsics>,
    pub pose: Option<RobotPose>,
    pub pose_quat: Option<[f64; 4]>,
    pub pose_ts: Option<f64>,
    pub map_id: String,
    pub content_epoch: i64,
}

/// Gate frame capture, perception, and observation dispatch behind `follow.needs_observations()`.
pub(crate) async fn ingest_if_needed(
    follow: &Arc<FollowRuntime>,
    pipeline: &mut RgbDPerceptionPipeline,
    capture: impl FnOnce() -> Option<CapturedFrame>,
) -> bool {
    if !follow.needs_observations() {
        return false;
    }
    let Some(frame) = capture() else {
        return false;
    };
    let det = follow.detector().cloned();
    let app = follow.appearance().cloned();
    let prompt = follow.config.prompt.clone();
    let conf = follow.config.confidence;
    let obs = pipeline
        .process_frame_with_context(
            frame.bgr,
            frame.depth,
            frame.intrinsics,
            frame.pose,
            frame.pose_quat,
            frame.pose_ts,
            frame.source_generation,
            frame.source_ts,
            &frame.map_id,
            frame.content_epoch,
            &prompt,
            conf,
            det.as_ref(),
            app.as_ref(),
        )
        .await;
    follow.on_observation(obs, None).await;
    true
}

pub fn start_live_intake(
    cfg: LiveIntakeConfig,
    follow: Arc<FollowRuntime>,
    handle: &tokio::runtime::Handle,
) -> LiveIntakeHandle {
    let stop = Arc::new(AtomicBool::new(false));
    let stop_flag = Arc::clone(&stop);
    let rt_handle = handle.clone();

    std::thread::Builder::new()
        .name("follow-rgbd-intake".to_owned())
        .spawn(move || {
            let session = match BusSession::open(cfg.domain_id as i32, None) {
                Ok(s) => Some(s),
                Err(err) => {
                    tracing::warn!("follow intake BusSession::open failed: {err}");
                    None
                }
            };
            let pose_map_provider = cfg.pose_map_provider.clone();
            let odom_sub = if pose_map_provider.is_none() {
                session.as_ref().and_then(|s| {
                    s.declare_typed_subscriber::<msg::Odometry>(
                        topics::ODOMETRY.wire_key,
                        topics::ODOMETRY.qos,
                    )
                    .ok()
                })
            } else {
                None
            };
            let tf_sub = if pose_map_provider.is_none() {
                session.as_ref().and_then(|s| {
                    s.declare_typed_subscriber::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos)
                        .ok()
                })
            } else {
                None
            };
            let map_state_sub = if pose_map_provider.is_none() {
                session.as_ref().and_then(|s| {
                    s.declare_typed_subscriber::<msg::MapRuntimeState>(
                        topics::MAPS_STATE.wire_key,
                        topics::MAPS_STATE.qos,
                    )
                    .ok()
                })
            } else {
                None
            };
            let color_sub = session.as_ref().and_then(|s| {
                s.declare_typed_subscriber::<msg::Image>(
                    topics::CAMERA_COLOR.wire_key,
                    topics::CAMERA_COLOR.qos,
                )
                .ok()
            });
            let depth_sub = session.as_ref().and_then(|s| {
                s.declare_typed_subscriber::<msg::Image>(
                    topics::CAMERA_DEPTH.wire_key,
                    topics::CAMERA_DEPTH.qos,
                )
                .ok()
            });
            let info_sub = session.as_ref().and_then(|s| {
                s.declare_typed_subscriber::<msg::CameraInfo>(
                    topics::CAMERA_INFO.wire_key,
                    topics::CAMERA_INFO.qos,
                )
                .ok()
            });

            let mut color_shm = ColorReader::new(&cfg.color_shm_name).ok();
            let mut color_frame = ColorFrame::default();
            let mut depth_shm = DepthShmReader::new(&cfg.depth_shm_name).ok();

            let mut pipeline = RgbDPerceptionPipeline::new(
                cfg.extrinsics,
                follow.product_session_id(),
                cfg.default_intrinsics.clone(),
            );
            pipeline.set_dino_refresh_interval_s(cfg.dino_refresh_s);

            let mut latest_odom_msg: Option<(msg::Odometry, f64)> = None;
            let mut latest_map_odom_tf: Option<msg::TransformStamped> = None;
            let mut latest_map_id = String::new();
            let mut latest_content_epoch: i64 = 0;
            let mut latest_depth: Option<Arc<DepthBuffer>> = None;
            let mut latest_depth_shm_ns: u64 = 0;
            let mut latest_info: Option<CameraIntrinsics> = cfg.default_intrinsics.clone();
            let min_period = Duration::from_millis(cfg.min_period_ms.max(10));
            let mut last_tick = Instant::now()
                .checked_sub(min_period)
                .unwrap_or_else(Instant::now);

            while !stop_flag.load(Ordering::Relaxed) {
                if !follow.needs_observations() {
                    if let Some(sub) = &info_sub {
                        if let Ok(Some((ci, _, _))) = sub.take_latest() {
                            if let Some(k) = camera_info_to_core(&ci) {
                                latest_info = Some(k);
                            }
                        }
                    }
                    if let Some(sub) = &tf_sub {
                        drain_map_odom_tf(sub, &mut latest_map_odom_tf);
                    }
                    if let Some(sub) = &map_state_sub {
                        update_map_state(sub, &mut latest_map_id, &mut latest_content_epoch);
                    }
                    if let Some(sub) = &odom_sub {
                        let _ = sub.take_latest();
                    }
                    if let Some(sub) = &color_sub {
                        let _ = sub.take_latest();
                    }
                    if let Some(sub) = &depth_sub {
                        let _ = sub.take_latest();
                    }
                    std::thread::sleep(Duration::from_millis(50));
                    continue;
                }

                let elapsed = last_tick.elapsed();
                if elapsed < min_period {
                    std::thread::sleep((min_period - elapsed).min(Duration::from_millis(4)));
                    continue;
                }

                if let Some(sub) = &info_sub {
                    if let Ok(Some((ci, _, _))) = sub.take_latest() {
                        if let Some(k) = camera_info_to_core(&ci) {
                            latest_info = Some(k);
                        }
                    }
                }
                if let Some(sub) = &tf_sub {
                    drain_map_odom_tf(sub, &mut latest_map_odom_tf);
                }
                if let Some(sub) = &map_state_sub {
                    update_map_state(sub, &mut latest_map_id, &mut latest_content_epoch);
                }
                if let Some(sub) = &odom_sub {
                    if let Ok(Some((o, _, _))) = sub.take_latest() {
                        let odom_ts =
                            o.header.stamp.sec as f64 + (o.header.stamp.nanosec as f64) * 1e-9;
                        latest_odom_msg = Some((o, odom_ts));
                    }
                }

                let now_ns = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map(|d| d.as_nanos() as u64)
                    .unwrap_or(0);
                let depth_scale = latest_info.as_ref().map_or(0.001, |k| k.depth_scale);
                let shm_depth = depth_shm
                    .as_mut()
                    .and_then(|reader| reader.read_latest(now_ns, MAX_SHM_AGE_NS));
                if let Some((db, intr)) = next_depth(
                    shm_depth,
                    &mut latest_depth_shm_ns,
                    now_ns,
                    depth_scale,
                    || depth_sub.as_ref()?.take_latest().ok()?.map(|(img, _, _)| img),
                ) {
                    if let Some(k) = intr {
                        latest_info = Some(k);
                    }
                    latest_depth = Some(db);
                }

                let new_color = color_shm.as_mut().is_some_and(|reader| {
                    reader
                        .read_latest(&mut color_frame, now_ns, MAX_SHM_AGE_NS)
                        .unwrap_or(false)
                });
                let next_bgr = next_color(&color_frame, new_color, now_ns, || {
                    color_sub
                        .as_ref()?
                        .take_latest()
                        .ok()?
                        .map(|(img, _, _)| img)
                });

                if let Some((bgr, src_gen, src_ts)) = next_bgr {
                    last_tick = Instant::now();
                    let (pose, pose_quat, pose_ts, map_id, content_epoch) =
                        if let Some(ref provider) = pose_map_provider {
                            let snap = provider();
                            let (p, q) = match snap.pose_map {
                                Some((p, q)) => (Some(p), Some(q)),
                                None => (None, None),
                            };
                            (p, q, None, snap.map_id, snap.content_epoch)
                        } else {
                            let (p, q, ts) = match latest_odom_msg.as_ref() {
                                Some((odom, odom_ts)) => {
                                    let (pose, quat) =
                                        apply_map_odom_tf(odom, latest_map_odom_tf.as_ref());
                                    (Some(pose), Some(quat), Some(*odom_ts))
                                }
                                None => (None, None, None),
                            };
                            (p, q, ts, latest_map_id.clone(), latest_content_epoch)
                        };
                    let frame = CapturedFrame {
                        bgr,
                        source_generation: src_gen,
                        source_ts: src_ts,
                        depth: latest_depth.clone(),
                        intrinsics: latest_info.clone(),
                        pose,
                        pose_quat,
                        pose_ts,
                        map_id,
                        content_epoch,
                    };
                    rt_handle.block_on(ingest_if_needed(&follow, &mut pipeline, || Some(frame)));
                } else {
                    std::thread::sleep(Duration::from_millis(4));
                }
            }
        })
        .ok();

    LiveIntakeHandle { stop }
}
