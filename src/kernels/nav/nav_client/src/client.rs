//! Pure-Rust Zenoh navigation client replacing the command/state surface of
//! C++ `src/nav/cpp/client/client.cpp` (3,879 lines) + `client_c.cpp` (1,479 lines).

use std::env;
use std::fs;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::BusSession;

#[inline]
pub fn yaw_from_quat(q: &msg::Quaternion) -> f64 {
    let siny = 2.0 * (q.w * q.z + q.x * q.y);
    let cosy = q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z;
    siny.atan2(cosy)
}

/// Read the OS host boot id matching `lingtu-driver` (`LINGTU_HOST_BOOT_ID`
/// override, then Linux `/proc/sys/kernel/random/boot_id`, with safe fallback).
pub fn read_host_boot_id(fallback_hint: Option<&str>) -> String {
    let pid_mix = (std::process::id() as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    let fallback_host = format!("{:016x}{:016x}", pid_mix, now_unix_ns());
    env::var("LINGTU_HOST_BOOT_ID")
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .or_else(|| {
            fs::read_to_string("/proc/sys/kernel/random/boot_id")
                .ok()
                .map(|s| s.trim().to_owned())
                .filter(|s| !s.is_empty())
        })
        .or_else(|| {
            fallback_hint
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
        })
        .unwrap_or(fallback_host)
}

/// Host monotonic boot clock in nanoseconds, matching `CLOCK_BOOTTIME` (Linux)
/// and `QueryPerformanceCounter` (Windows) used by `lingtu-driver` and sim bridge.
#[cfg(windows)]
pub fn now_boottime_ns() -> u64 {
    extern "system" {
        fn QueryPerformanceCounter(lp_performance_count: *mut i64) -> i32;
        fn QueryPerformanceFrequency(lp_frequency: *mut i64) -> i32;
    }
    let mut counter: i64 = 0;
    let mut freq: i64 = 0;
    unsafe {
        if QueryPerformanceCounter(&mut counter) != 0
            && QueryPerformanceFrequency(&mut freq) != 0
            && counter > 0
            && freq > 0
        {
            let ticks = counter as u64;
            let tps = freq as u64;
            let secs = ticks / tps;
            let rem = ticks % tps;
            return secs
                .saturating_mul(1_000_000_000)
                .saturating_add(((rem as u128) * 1_000_000_000 / (tps as u128)) as u64);
        }
    }
    now_unix_ns()
}

#[cfg(target_os = "linux")]
pub fn now_boottime_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        if libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut ts) == 0 && ts.tv_sec >= 0 && ts.tv_nsec >= 0
        {
            return (ts.tv_sec as u64)
                .saturating_mul(1_000_000_000)
                .saturating_add(ts.tv_nsec as u64);
        }
    }
    now_unix_ns()
}

#[cfg(not(any(windows, target_os = "linux")))]
pub fn now_boottime_ns() -> u64 {
    now_unix_ns()
}

pub fn now_header(frame_id: &str) -> msg::Header {
    let dur = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    msg::Header {
        stamp: msg::Time {
            sec: dur.as_secs() as i32,
            nanosec: dur.subsec_nanos(),
        },
        frame_id: frame_id.to_owned(),
    }
}

pub fn now_unix_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

pub fn quat_from_yaw(yaw: f64) -> msg::Quaternion {
    let half = yaw * 0.5;
    msg::Quaternion {
        x: 0.0,
        y: 0.0,
        z: half.sin(),
        w: half.cos(),
    }
}

pub fn make_request_id(prefix: &str) -> String {
    format!("{prefix}-{}-{}", std::process::id(), now_unix_ns())
}

pub struct NavClient {
    session: BusSession,
    client_id: String,
}

impl NavClient {
    pub fn open(domain_id: u32, client_id: impl Into<String>) -> Result<Self, String> {
        let session = BusSession::open(domain_id as i32, None)?;
        Ok(Self {
            session,
            client_id: client_id.into(),
        })
    }

    pub fn send_nav_command(
        &self,
        mut req: msg::NavigationCommandRequest,
        timeout: Duration,
    ) -> Result<msg::NavigationCommandAck, String> {
        if req.client_id.is_empty() {
            req.client_id = self.client_id.clone();
        }
        if req.request_id.is_empty() {
            req.request_id = make_request_id("nav");
        }
        req.header = now_header("map");

        let pub_ = self.session.declare_typed_publisher::<msg::NavigationCommandRequest>(
            topics::NAV_COMMAND_REQUEST.wire_key,
            topics::NAV_COMMAND_REQUEST.qos,
        )?;
        let sub = self.session.declare_typed_subscriber::<msg::NavigationCommandAck>(
            topics::NAV_COMMAND_ACK.wire_key,
            topics::NAV_COMMAND_ACK.qos,
        )?;

        let deadline = Instant::now() + timeout;
        let disc_dl = deadline.min(Instant::now() + Duration::from_millis(350));
        while Instant::now() < disc_dl {
            if pub_.matched_subscribers() > 0 && sub.matched_publishers() > 0 {
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }

        let mut next_pub = Instant::now();
        while Instant::now() < deadline {
            if Instant::now() >= next_pub {
                pub_.publish(&req)?;
                next_pub = Instant::now() + Duration::from_millis(120);
            }
            if let Some((ack, _)) = sub.wait_take(Duration::from_millis(20))? {
                if ack.request_id == req.request_id {
                    return Ok(ack);
                }
            }
        }
        Err(format!("nav command timeout (request_id={})", req.request_id))
    }

    pub fn send_goal(
        &self,
        x: f64,
        y: f64,
        z: f64,
        yaw: Option<f64>,
        task_id: &str,
        request_id: &str,
        timeout: Duration,
    ) -> Result<msg::NavigationCommandAck, String> {
        self.send_goal_with_options(x, y, z, yaw, task_id, request_id, false, 0.0, 0.0, timeout)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn send_goal_with_options(
        &self,
        x: f64,
        y: f64,
        z: f64,
        yaw: Option<f64>,
        task_id: &str,
        request_id: &str,
        continue_motion: bool,
        acceptance_radius_m: f64,
        max_speed_mps: f64,
        timeout: Duration,
    ) -> Result<msg::NavigationCommandAck, String> {
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::GOAL;
        req.task_id = if task_id.is_empty() {
            make_request_id("task")
        } else {
            task_id.to_owned()
        };
        req.request_id = request_id.to_owned();
        req.continue_motion = continue_motion;
        if acceptance_radius_m.is_finite() && acceptance_radius_m > 0.0 {
            req.acceptance_radius_m = acceptance_radius_m;
        }
        if max_speed_mps.is_finite() && max_speed_mps > 0.0 {
            req.max_speed_mps = max_speed_mps;
        }
        req.goal = msg::Pose {
            position: msg::Point { x, y, z },
            orientation: quat_from_yaw(yaw.unwrap_or(0.0)),
        };
        self.send_nav_command(req, timeout)
    }

    pub fn send_simple(
        &self,
        kind: i32,
        task_id: &str,
        reason: &str,
        request_id: &str,
        timeout: Duration,
    ) -> Result<msg::NavigationCommandAck, String> {
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = kind;
        req.task_id = task_id.to_owned();
        req.reason = reason.to_owned();
        req.request_id = request_id.to_owned();
        self.send_nav_command(req, timeout)
    }

    pub fn configure_mode(
        &self,
        control_mode: i32,
        map_id: &str,
        reason: &str,
        request_id: &str,
        timeout: Duration,
    ) -> Result<msg::NavigationCommandAck, String> {
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::CONFIGURE_MODE;
        req.control_mode = control_mode;
        req.map_id = map_id.to_owned();
        req.reason = reason.to_owned();
        req.request_id = request_id.to_owned();
        self.send_nav_command(req, timeout)
    }

    pub fn send_explore_command(
        &self,
        mut req: msg::ExplorationCommandRequest,
        timeout: Duration,
    ) -> Result<msg::ExplorationCommandAck, String> {
        if req.request_id.is_empty() {
            req.request_id = make_request_id("exp");
        }
        req.header = now_header("map");

        let pub_ = self
            .session
            .declare_typed_publisher::<msg::ExplorationCommandRequest>(
                topics::EXPLORATION_COMMAND.wire_key,
                topics::EXPLORATION_COMMAND.qos,
            )?;
        let sub = self
            .session
            .declare_typed_subscriber::<msg::ExplorationCommandAck>(
                topics::EXPLORATION_ACK.wire_key,
                topics::EXPLORATION_ACK.qos,
            )?;

        let deadline = Instant::now() + timeout;
        let disc_dl = deadline.min(Instant::now() + Duration::from_millis(350));
        while Instant::now() < disc_dl {
            if pub_.matched_subscribers() > 0 && sub.matched_publishers() > 0 {
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }

        let mut next_pub = Instant::now();
        while Instant::now() < deadline {
            if Instant::now() >= next_pub {
                pub_.publish(&req)?;
                next_pub = Instant::now() + Duration::from_millis(120);
            }
            if let Some((ack, _)) = sub.wait_take(Duration::from_millis(20))? {
                if ack.request_id == req.request_id {
                    return Ok(ack);
                }
            }
        }
        Err(format!(
            "exploration command timeout (request_id={})",
            req.request_id
        ))
    }

    pub fn send_geofence_command(
        &self,
        mut req: msg::GeofenceCommandRequest,
        timeout: Duration,
    ) -> Result<msg::GeofenceCommandAck, String> {
        if req.request_id.is_empty() {
            req.request_id = make_request_id("geo");
        }
        req.header = now_header("map");

        let pub_ = self
            .session
            .declare_typed_publisher::<msg::GeofenceCommandRequest>(
                topics::GEOFENCE_COMMAND.wire_key,
                topics::GEOFENCE_COMMAND.qos,
            )?;
        let sub = self
            .session
            .declare_typed_subscriber::<msg::GeofenceCommandAck>(
                topics::GEOFENCE_RESPONSE.wire_key,
                topics::GEOFENCE_RESPONSE.qos,
            )?;

        let deadline = Instant::now() + timeout;
        let disc_dl = deadline.min(Instant::now() + Duration::from_millis(350));
        while Instant::now() < disc_dl {
            if pub_.matched_subscribers() > 0 && sub.matched_publishers() > 0 {
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }

        let mut next_pub = Instant::now();
        while Instant::now() < deadline {
            if Instant::now() >= next_pub {
                pub_.publish(&req)?;
                next_pub = Instant::now() + Duration::from_millis(120);
            }
            if let Some((ack, _)) = sub.wait_take(Duration::from_millis(20))? {
                if ack.request_id == req.request_id {
                    return Ok(ack);
                }
            }
        }
        Err(format!(
            "geofence command timeout (request_id={})",
            req.request_id
        ))
    }

    pub fn publish_clear(&self, target: &str) -> Result<(), String> {
        let do_map = target == "map" || target == "all";
        let do_cloud = target == "cloud" || target == "all";
        if !do_map && !do_cloud {
            return Err("clear target must be map, cloud, or all".into());
        }
        if do_map {
            let p = self.session.declare_typed_publisher::<msg::Bool>(
                topics::MAP_CLEARING.wire_key,
                topics::MAP_CLEARING.qos,
            )?;
            thread::sleep(Duration::from_millis(40));
            p.publish(&msg::Bool { data: true })?;
        }
        if do_cloud {
            let p = self.session.declare_typed_publisher::<msg::Bool>(
                topics::CLOUD_CLEARING.wire_key,
                topics::CLOUD_CLEARING.qos,
            )?;
            thread::sleep(Duration::from_millis(40));
            p.publish(&msg::Bool { data: true })?;
        }
        Ok(())
    }

    pub fn publish_instruction(&self, text: &str) -> Result<(), String> {
        let p = self.session.declare_typed_publisher::<msg::Text>(
            topics::SEMANTIC_INSTRUCTION.wire_key,
            topics::SEMANTIC_INSTRUCTION.qos,
        )?;
        let dl = Instant::now() + Duration::from_millis(300);
        while p.matched_subscribers() == 0 && Instant::now() < dl {
            thread::sleep(Duration::from_millis(10));
        }
        p.publish(&msg::Text {
            data: text.to_owned(),
        })
    }

    pub fn read_nav_state(&self, timeout: Duration) -> Result<msg::NavigationState, String> {
        let sub = self.session.declare_typed_subscriber::<msg::NavigationState>(
            topics::NAV_STATE.wire_key,
            topics::NAV_STATE.qos,
        )?;
        let dl = Instant::now() + timeout;
        while Instant::now() < dl {
            if let Some((state, _)) = sub.wait_take(Duration::from_millis(50))? {
                return Ok(state);
            }
        }
        Err("timed out waiting for /nav/state".into())
    }

    pub fn send_operator_motion(
        &self,
        vx: f64,
        vy: f64,
        wz: f64,
        duration_s: f64,
        rate_hz: f64,
        source_id: &str,
        lease_ttl_ms: u32,
        freshness_budget_ms: u32,
        timeout: Duration,
    ) -> Result<u64, String> {
        let ctrl_pub = self
            .session
            .declare_typed_publisher::<msg::OperatorMotionControl>(
                topics::OPERATOR_MOTION_CONTROL.wire_key,
                topics::OPERATOR_MOTION_CONTROL.qos,
            )?;
        let sample_pub = self
            .session
            .declare_typed_publisher::<msg::OperatorMotionSample>(
                topics::OPERATOR_MOTION_SAMPLE.wire_key,
                topics::OPERATOR_MOTION_SAMPLE.qos,
            )?;
        let ack_sub = self
            .session
            .declare_typed_subscriber::<msg::OperatorMotionAck>(
                topics::OPERATOR_MOTION_ACK.wire_key,
                topics::OPERATOR_MOTION_ACK.qos,
            )?;

        let epoch = now_unix_ns();
        let claim_id = make_request_id("op-claim");
        let claim = msg::OperatorMotionControl {
            header: now_header("base_link"),
            source_id: source_id.to_owned(),
            source_epoch: epoch,
            source_sequence: 1,
            request_id: claim_id.clone(),
            action: enums::OperatorMotionAction::CLAIM,
            lease_ttl_ms,
            reason: "lingtu_nav_control operator-motion".into(),
        };
        let dl = Instant::now() + timeout;
        let mut claimed = false;
        let mut next_pub = Instant::now();
        while Instant::now() < dl {
            if Instant::now() >= next_pub {
                ctrl_pub.publish(&claim)?;
                next_pub = Instant::now() + Duration::from_millis(100);
            }
            if let Some((ack, _)) = ack_sub.wait_take(Duration::from_millis(20))? {
                if ack.request_id == claim_id {
                    if !ack.accepted {
                        return Err(format!("operator-motion claim rejected: {}", ack.reason));
                    }
                    claimed = true;
                    break;
                }
            }
        }
        if !claimed {
            return Err("operator-motion claim timed out".into());
        }

        let period = Duration::from_secs_f64(1.0 / rate_hz.max(1.0));
        let end = Instant::now() + Duration::from_secs_f64(duration_s.max(0.05));
        let mut seq = 2u64;
        let mut sent = 0u64;
        while Instant::now() < end {
            let sample = msg::OperatorMotionSample {
                header: now_header("base_link"),
                source_id: source_id.to_owned(),
                source_epoch: epoch,
                source_sequence: seq,
                request_id: format!("op-sample-{seq}"),
                deadman: true,
                manual_mode: false,
                velocity: msg::Twist {
                    linear: msg::Vector3 { x: vx, y: vy, z: 0.0 },
                    angular: msg::Vector3 { x: 0.0, y: 0.0, z: wz },
                },
                freshness_budget_ms,
                source_stamp_ns: now_unix_ns(),
            };
            sample_pub.publish(&sample)?;
            seq += 1;
            sent += 1;
            thread::sleep(period);
        }

        let release = msg::OperatorMotionControl {
            header: now_header("base_link"),
            source_id: source_id.to_owned(),
            source_epoch: epoch,
            source_sequence: seq,
            request_id: make_request_id("op-rel"),
            action: enums::OperatorMotionAction::RELEASE,
            lease_ttl_ms,
            reason: "operator-motion completed".into(),
        };
        let _ = ctrl_pub.publish(&release);
        Ok(sent)
    }
}
