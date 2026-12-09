//! Standalone Rust person-following daemon (`lingtu_followd`).
//! Task start and confirmation belong to `lingtu_gateway`. This daemon starts idle.

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Duration;

use lingtu_camera_rt::signals::{install_stop_handlers, stop_requested};
use lingtu_follow_core::GoalAdmissionUpdate;
use lingtu_follow_rt::backends::{
    AppearanceBackend, DetectorBackend, OpenAiVlmBackend, RemoteVisionBackend, TrtDinoBackend,
    TrtYoloBackend, VlmBackend,
};
use lingtu_follow_rt::intake::{start_live_intake, LiveIntakeConfig};
use lingtu_follow_rt::runtime::{FollowGoalSink, FollowRuntime, FollowRuntimeConfig};
use lingtu_nav_client::client::{make_request_id, NavClient};
use lingtu_zenoh_bus::generated::enums;

struct NavClientGoalSink {
    client: NavClient,
    goal_timeout: Duration,
}

impl FollowGoalSink for NavClientGoalSink {
    fn dispatch_goal(
        &self,
        x: f64,
        y: f64,
        z: f64,
        yaw: f64,
        task_id: &str,
        request_id: &str,
        _product_session_id: &str,
    ) -> Result<GoalAdmissionUpdate, String> {
        let req_id = if request_id.is_empty() {
            make_request_id("follow")
        } else {
            request_id.to_owned()
        };
        let ack = self.client.send_goal(
            x,
            y,
            z,
            Some(yaw),
            task_id,
            &req_id,
            self.goal_timeout,
        )?;
        Ok(GoalAdmissionUpdate {
            action: "visual_servo".to_owned(),
            task_id: ack.task_id,
            request_id: req_id,
            accepted: ack.accepted,
            admission_unconfirmed: false,
            state: if ack.accepted { "accepted" } else { "rejected" }.to_owned(),
            reason: ack.reason,
        })
    }

    fn cancel_goals(&self, task_ids: &[String], reason: &str, _product_session_id: &str) {
        if task_ids.is_empty() {
            let _ = self.client.send_simple(
                enums::NavigationCommandKind::TASK_CANCEL,
                "",
                reason,
                &make_request_id("follow-cancel"),
                Duration::from_millis(500),
            );
            return;
        }
        for tid in task_ids {
            let _ = self.client.send_simple(
                enums::NavigationCommandKind::TASK_CANCEL,
                tid,
                reason,
                &make_request_id("follow-cancel"),
                Duration::from_millis(500),
            );
        }
    }
}

#[derive(Default)]
struct DaemonArgs {
    domain_id: u32,
    vision_url: Option<String>,
    yolo_engine: Option<PathBuf>,
    dino_engine: Option<PathBuf>,
    vlm_url: Option<String>,
    vlm_model: String,
    vlm_api_key: Option<String>,
    color_shm: String,
    depth_shm: String,
    follow_distance: f64,
    lost_timeout_s: f64,
    target_fps: u64,
    dino_refresh_s: f64,
}

fn parse_args() -> DaemonArgs {
    let mut out = DaemonArgs {
        domain_id: std::env::var("LINGTU_DDS_DOMAIN")
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(0),
        vision_url: std::env::var("LINGTU_VISION_URL")
            .ok()
            .filter(|s| !s.trim().is_empty()),
        yolo_engine: std::env::var("LINGTU_YOLO_TRT_ENGINE")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .map(PathBuf::from),
        dino_engine: std::env::var("LINGTU_DINO_TRT_ENGINE")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .map(PathBuf::from),
        vlm_url: std::env::var("LINGTU_VLM_URL")
            .ok()
            .filter(|s| !s.trim().is_empty()),
        vlm_model: std::env::var("LINGTU_VLM_MODEL")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_default(),
        vlm_api_key: std::env::var("LINGTU_VLM_API_KEY")
            .ok()
            .filter(|s| !s.trim().is_empty()),
        color_shm: std::env::var("LINGTU_CAMERA_COLOR_SHM")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| "/lingtu_camera_color".to_owned()),
        depth_shm: std::env::var("LINGTU_CAMERA_DEPTH_SHM")
            .ok()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| "/lingtu_camera_depth".to_owned()),
        follow_distance: 1.5,
        lost_timeout_s: 5.0,
        target_fps: std::env::var("LINGTU_FOLLOW_TARGET_FPS")
            .ok()
            .and_then(|s| s.parse().ok())
            .map_or(30, |v: u64| v.clamp(1, 60)),
        dino_refresh_s: std::env::var("LINGTU_DINO_REFRESH_S")
            .ok()
            .and_then(|s| s.parse().ok())
            .filter(|v: &f64| v.is_finite() && *v >= 0.0)
            .unwrap_or(0.25),
    };
    let args: Vec<String> = std::env::args().collect();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--domain-id" if i + 1 < args.len() => {
                out.domain_id = args[i + 1].parse().unwrap_or(out.domain_id);
                i += 1;
            }
            "--vision-service-url" if i + 1 < args.len() => {
                out.vision_url = Some(args[i + 1].clone());
                i += 1;
            }
            "--yolo-trt-engine" if i + 1 < args.len() => {
                out.yolo_engine = Some(PathBuf::from(&args[i + 1]));
                i += 1;
            }
            "--dino-trt-engine" if i + 1 < args.len() => {
                out.dino_engine = Some(PathBuf::from(&args[i + 1]));
                i += 1;
            }
            "--vlm-url" if i + 1 < args.len() => {
                out.vlm_url = Some(args[i + 1].clone());
                i += 1;
            }
            "--vlm-model" if i + 1 < args.len() => {
                out.vlm_model = args[i + 1].clone();
                i += 1;
            }
            "--color-shm" if i + 1 < args.len() => {
                out.color_shm = args[i + 1].clone();
                i += 1;
            }
            "--depth-shm" if i + 1 < args.len() => {
                out.depth_shm = args[i + 1].clone();
                i += 1;
            }
            "--follow-distance" if i + 1 < args.len() => {
                if let Ok(v) = args[i + 1].parse::<f64>() {
                    out.follow_distance = v;
                }
                i += 1;
            }
            "--follow-lost-timeout" if i + 1 < args.len() => {
                if let Ok(v) = args[i + 1].parse::<f64>() {
                    out.lost_timeout_s = v;
                }
                i += 1;
            }
            "--target-fps" if i + 1 < args.len() => {
                if let Ok(v) = args[i + 1].parse::<u64>() {
                    out.target_fps = v.clamp(1, 60);
                }
                i += 1;
            }
            "--dino-refresh-s" if i + 1 < args.len() => {
                if let Ok(v) = args[i + 1].parse::<f64>() {
                    if v.is_finite() && v >= 0.0 {
                        out.dino_refresh_s = v;
                    }
                }
                i += 1;
            }
            _ => {}
        }
        i += 1;
    }
    out
}

#[tokio::main]
async fn main() {
    tracing_subscriber::fmt()
        .with_env_filter(tracing_subscriber::EnvFilter::from_default_env())
        .init();

    let args = parse_args();
    let client = match NavClient::open(args.domain_id, "lingtu_followd") {
        Ok(c) => c,
        Err(err) => {
            eprintln!("lingtu_followd failed to open NavClient: {err}");
            std::process::exit(1);
        }
    };
    let sink = Arc::new(NavClientGoalSink {
        client,
        goal_timeout: Duration::from_secs(2),
    });

    let remote_vision = args.vision_url.as_deref().and_then(|u| {
        match RemoteVisionBackend::new(u, Duration::from_secs(5)) {
            Ok(b) => Some(Arc::new(b)),
            Err(err) => {
                tracing::error!("invalid --vision-url '{u}': {err}");
                None
            }
        }
    });
    if let Some(ref rv) = remote_vision {
        if let Err(err) = rv.probe_health().await {
            tracing::warn!("remote vision health probe failed: {err}");
        }
    }

    let detector: Option<Arc<dyn DetectorBackend>> = if let Some(ref eng) = args.yolo_engine {
        let so = TrtYoloBackend::default_so_path(eng);
        match TrtYoloBackend::load(so, eng) {
            Ok(b) => Some(Arc::new(b)),
            Err(err) => {
                tracing::warn!("YOLO TensorRT load failed: {err}");
                remote_vision.clone().map(|r| r as Arc<dyn DetectorBackend>)
            }
        }
    } else {
        remote_vision.clone().map(|r| r as Arc<dyn DetectorBackend>)
    };

    let appearance: Option<Arc<dyn AppearanceBackend>> = if let Some(ref eng) = args.dino_engine {
        let so = TrtDinoBackend::default_so_path(eng);
        match TrtDinoBackend::load(so, eng) {
            Ok(b) => Some(Arc::new(b)),
            Err(err) => {
                tracing::warn!("DINO TensorRT load failed: {err}");
                remote_vision
                    .clone()
                    .map(|r| r as Arc<dyn AppearanceBackend>)
            }
        }
    } else {
        remote_vision
            .clone()
            .map(|r| r as Arc<dyn AppearanceBackend>)
    };

    let vlm: Option<Arc<dyn VlmBackend>> = args.vlm_url.as_deref().and_then(|u| {
        match OpenAiVlmBackend::new(
            u,
            args.vlm_model.clone(),
            args.vlm_api_key.clone(),
            Duration::from_secs(15),
        ) {
            Ok(v) => Some(Arc::new(v) as Arc<dyn VlmBackend>),
            Err(err) => {
                tracing::error!("invalid --vlm-url '{u}': {err}");
                None
            }
        }
    });

    let mut cfg = FollowRuntimeConfig::default();
    cfg.follow.follow_distance = args.follow_distance;
    cfg.follow.target_distance = args.follow_distance;
    cfg.follow.lost_timeout_s = args.lost_timeout_s;

    let runtime = FollowRuntime::new(cfg, detector, appearance, vlm, sink);
    let handle = tokio::runtime::Handle::current();
    runtime.start_watchdog(&handle);
    let min_period_ms = (1000 / args.target_fps.clamp(1, 60)).max(16);
    let intake = start_live_intake(
        LiveIntakeConfig {
            domain_id: args.domain_id,
            color_shm_name: args.color_shm,
            depth_shm_name: args.depth_shm,
            min_period_ms,
            dino_refresh_s: args.dino_refresh_s,
            ..Default::default()
        },
        Arc::clone(&runtime),
        &handle,
    );

    install_stop_handlers();
    tracing::info!("lingtu_followd started (domain_id={})", args.domain_id);
    while !stop_requested() {
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    intake.stop();
    runtime.shutdown();
}
