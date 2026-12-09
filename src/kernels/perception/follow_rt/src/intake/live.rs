//! Live Zenoh/SHM frame intake and odometry alignment.

use super::{decode_color, decode_depth, CameraExtrinsics, RgbDPerceptionPipeline};
use crate::depth_shm::DepthShmReader;
use crate::runtime::FollowRuntime;
use lingtu_camera_rt::shm::{ColorFrame, ColorReader};
use lingtu_follow_core::{CameraIntrinsics, DepthBuffer, ImageBgr, RobotPose};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::BusSession;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone)]
pub struct LiveIntakeConfig {
    pub domain_id: u32,
    pub color_shm_name: String,
    pub depth_shm_name: String,
    pub extrinsics: CameraExtrinsics,
    pub default_intrinsics: Option<CameraIntrinsics>,
    pub min_period_ms: u64,
    pub dino_refresh_s: f64,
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

fn yaw_from_quat(q: &msg::Quaternion) -> f64 {
    let siny = 2.0 * (q.w * q.z + q.x * q.y);
    let cosy = q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z;
    siny.atan2(cosy)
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

pub(crate) fn image_msg_to_depth(img: &msg::Image, depth_scale: f64) -> Option<DepthBuffer> {
    let ts = img.header.stamp.sec as f64 + img.header.stamp.nanosec as f64 * 1e-9;
    decode_depth(
        &img.data,
        &img.encoding,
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
            let odom_sub = session.as_ref().and_then(|s| {
                s.declare_typed_subscriber::<msg::Odometry>(
                    topics::ODOMETRY.wire_key,
                    topics::ODOMETRY.qos,
                )
                .ok()
            });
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
            let mut latest_odom: Option<(RobotPose, [f64; 4], f64)> = None;
            let mut latest_depth: Option<DepthBuffer> = None;
            let mut latest_info: Option<CameraIntrinsics> = cfg.default_intrinsics.clone();
            let mut last_tick = Instant::now();
            let min_period = Duration::from_millis(cfg.min_period_ms.max(10));

            while !stop_flag.load(Ordering::Relaxed) {
                if let Some(sub) = &odom_sub {
                    if let Ok(Some((o, _, _))) = sub.take_latest() {
                        let odom_ts =
                            o.header.stamp.sec as f64 + (o.header.stamp.nanosec as f64) * 1e-9;
                        let quat = [
                            o.pose.pose.orientation.x,
                            o.pose.pose.orientation.y,
                            o.pose.pose.orientation.z,
                            o.pose.pose.orientation.w,
                        ];
                        let pose = RobotPose {
                            x: o.pose.pose.position.x,
                            y: o.pose.pose.position.y,
                            z: o.pose.pose.position.z,
                            yaw: yaw_from_quat(&o.pose.pose.orientation),
                            frame_id: o.header.frame_id,
                        };
                        latest_odom = Some((pose, quat, odom_ts));
                    }
                }
                if let Some(sub) = &info_sub {
                    if let Ok(Some((ci, _, _))) = sub.take_latest() {
                        if let Some(k) = camera_info_to_core(&ci) {
                            latest_info = Some(k);
                        }
                    }
                }

                let now_ns = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map(|d| d.as_nanos() as u64)
                    .unwrap_or(0);
                if let Some(reader) = depth_shm.as_mut() {
                    if let Some(sample) = reader.read_latest(now_ns, MAX_SHM_AGE_NS) {
                        if let Some(k) = sample.intrinsics {
                            latest_info = Some(k);
                        }
                        latest_depth = Some(sample.buffer);
                    }
                }
                if let Some(sub) = &depth_sub {
                    if let Ok(Some((img, _, _))) = sub.take_latest() {
                        let scale = latest_info.as_ref().map_or(0.001, |k| k.depth_scale);
                        if let Some(db) = image_msg_to_depth(&img, scale) {
                            latest_depth = Some(db);
                        }
                    }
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
                    if last_tick.elapsed() >= min_period {
                        last_tick = Instant::now();
                        let depth_clone = latest_depth.clone();
                        let info_clone = latest_info.clone();
                        let (pose_clone, quat_clone, odom_ts_clone) = match latest_odom {
                            Some((ref p, q, ts)) => (Some(p.clone()), Some(q), Some(ts)),
                            None => (None, None, None),
                        };
                        let det = follow.detector().cloned();
                        let app = follow.appearance().cloned();
                        let prompt = follow.config.prompt.clone();
                        let conf = follow.config.confidence;
                        let obs = rt_handle.block_on(pipeline.process_frame_with_attitude(
                            bgr,
                            depth_clone,
                            info_clone,
                            pose_clone,
                            quat_clone,
                            odom_ts_clone,
                            src_gen,
                            src_ts,
                            &prompt,
                            conf,
                            det.as_ref(),
                            app.as_ref(),
                        ));
                        rt_handle.block_on(follow.on_observation(obs, None));
                    }
                } else {
                    std::thread::sleep(Duration::from_millis(4));
                }
            }
        })
        .ok();

    LiveIntakeHandle { stop }
}
