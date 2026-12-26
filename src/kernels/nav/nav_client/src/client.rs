//! Pure-Rust Zenoh navigation client replacing the command/state surface of
//! C++ `src/nav/cpp/client/client.cpp` (3,879 lines) + `client_c.cpp` (1,479 lines).

use std::collections::HashMap;
use std::env;
use std::fs;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex, OnceLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, CdrDecode, CdrEncode, QosProfile, TypedPublisher};

#[inline]
pub fn yaw_from_quat(q: &msg::Quaternion) -> f64 {
    let siny = 2.0 * (q.w * q.z + q.x * q.y);
    let cosy = q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z;
    siny.atan2(cosy)
}

/// Decode an optional goal yaw: zero-norm quaternion encodes unspecified orientation.
#[inline]
pub fn optional_yaw_from_quat(q: &msg::Quaternion) -> Option<f64> {
    let n2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if n2.is_finite() && n2 > 1e-6 {
        Some(yaw_from_quat(q))
    } else {
        None
    }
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

/// Persistent Zenoh request/ACK channel that pre-declares pub/sub once and demuxes
/// concurrent responses by `request_id`, eliminating per-call discovery overhead.
pub struct PersistentRpc<Req: CdrEncode, Ack> {
    pub_: TypedPublisher<Req>,
    sub_matched: Arc<AtomicBool>,
    pending: Arc<Mutex<HashMap<String, mpsc::Sender<Ack>>>>,
    stop: Arc<AtomicBool>,
    reader: Option<JoinHandle<()>>,
}

struct PendingGuard<'a, Ack> {
    pending: &'a Mutex<HashMap<String, mpsc::Sender<Ack>>>,
    id: &'a str,
}

impl<Ack> Drop for PendingGuard<'_, Ack> {
    fn drop(&mut self) {
        if let Ok(mut map) = self.pending.lock() {
            map.remove(self.id);
        }
    }
}

impl<Req, Ack> PersistentRpc<Req, Ack>
where
    Req: CdrEncode + Send + Sync + 'static,
    Ack: CdrDecode + Send + 'static,
{
    pub fn open(
        session: &BusSession,
        req_key: &str,
        req_qos: QosProfile,
        ack_key: &str,
        ack_qos: QosProfile,
        thread_name: &str,
        id_of: fn(&Ack) -> &str,
    ) -> Result<Self, String> {
        let pub_ = session.declare_typed_publisher::<Req>(req_key, req_qos)?;
        let sub = session.declare_typed_subscriber::<Ack>(ack_key, ack_qos)?;
        let sub_matched = Arc::new(AtomicBool::new(sub.matched_publishers() > 0));
        let pending: Arc<Mutex<HashMap<String, mpsc::Sender<Ack>>>> =
            Arc::new(Mutex::new(HashMap::new()));
        let stop = Arc::new(AtomicBool::new(false));

        let sub_matched_bg = Arc::clone(&sub_matched);
        let pending_bg = Arc::clone(&pending);
        let stop_bg = Arc::clone(&stop);
        let reader = thread::Builder::new()
            .name(thread_name.to_owned())
            .spawn(move || {
                while !stop_bg.load(Ordering::Relaxed) {
                    if !sub_matched_bg.load(Ordering::Relaxed) && sub.matched_publishers() > 0 {
                        sub_matched_bg.store(true, Ordering::Relaxed);
                    }
                    match sub.wait_take(Duration::from_millis(25)) {
                        Ok(Some((ack, _))) => {
                            let id = id_of(&ack);
                            let tx = pending_bg
                                .lock()
                                .ok()
                                .and_then(|mut map| map.remove(id));
                            if let Some(tx) = tx {
                                let _ = tx.send(ack);
                            }
                        }
                        Ok(None) => {}
                        Err(_) => break,
                    }
                }
            })
            .map_err(|e| format!("failed to spawn {thread_name}: {e}"))?;

        Ok(Self {
            pub_,
            sub_matched,
            pending,
            stop,
            reader: Some(reader),
        })
    }

    pub fn call(
        &self,
        req: &Req,
        request_id: &str,
        timeout: Duration,
        retry_interval: Duration,
        discovery_wait: Duration,
    ) -> Result<Ack, String> {
        let deadline = Instant::now() + timeout;
        if !discovery_wait.is_zero()
            && (self.pub_.matched_subscribers() == 0 || !self.sub_matched.load(Ordering::Relaxed))
        {
            let disc_dl = deadline.min(Instant::now() + discovery_wait);
            while Instant::now() < disc_dl {
                if self.pub_.matched_subscribers() > 0 && self.sub_matched.load(Ordering::Relaxed) {
                    break;
                }
                thread::sleep(Duration::from_millis(10));
            }
        }

        let (tx, rx) = mpsc::channel();
        {
            let mut map = self
                .pending
                .lock()
                .map_err(|_| "rpc pending lock poisoned".to_owned())?;
            map.insert(request_id.to_owned(), tx);
        }
        let _guard = PendingGuard {
            pending: &self.pending,
            id: request_id,
        };

        let mut backoff = retry_interval.max(Duration::from_millis(20));
        let max_backoff = retry_interval.max(Duration::from_secs(2));
        while Instant::now() < deadline {
            self.pub_.publish(req)?;
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                break;
            }
            match rx.recv_timeout(remaining.min(backoff)) {
                Ok(ack) => return Ok(ack),
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    backoff = backoff.saturating_mul(2).min(max_backoff);
                    continue;
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => {
                    return Err("rpc ACK reader stopped".to_owned());
                }
            }
        }
        Err(format!("rpc timeout (request_id={request_id})"))
    }
}

impl<Req: CdrEncode, Ack> Drop for PersistentRpc<Req, Ack> {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(handle) = self.reader.take() {
            let _ = handle.join();
        }
    }
}

pub struct NavClient {
    session: Arc<BusSession>,
    client_id: String,
    nav_rpc: PersistentRpc<msg::NavigationCommandRequest, msg::NavigationCommandAck>,
    explore_rpc:
        Mutex<Option<Arc<PersistentRpc<msg::ExplorationCommandRequest, msg::ExplorationCommandAck>>>>,
    geofence_rpc:
        Mutex<Option<Arc<PersistentRpc<msg::GeofenceCommandRequest, msg::GeofenceCommandAck>>>>,
    map_clear_pub: OnceLock<TypedPublisher<msg::Bool>>,
    cloud_clear_pub: OnceLock<TypedPublisher<msg::Bool>>,
}

impl NavClient {
    pub fn open(domain_id: u32, client_id: impl Into<String>) -> Result<Self, String> {
        let session = Arc::new(BusSession::open(domain_id as i32, None)?);
        Self::from_session(session, client_id)
    }

    pub fn from_session(
        session: Arc<BusSession>,
        client_id: impl Into<String>,
    ) -> Result<Self, String> {
        let nav_rpc = PersistentRpc::open(
            &session,
            topics::NAV_COMMAND_REQUEST.wire_key,
            topics::NAV_COMMAND_REQUEST.qos,
            topics::NAV_COMMAND_ACK.wire_key,
            topics::NAV_COMMAND_ACK.qos,
            "nav-rpc-ack",
            |a: &msg::NavigationCommandAck| a.request_id.as_str(),
        )?;
        Ok(Self {
            session,
            client_id: client_id.into(),
            nav_rpc,
            explore_rpc: Mutex::new(None),
            geofence_rpc: Mutex::new(None),
            map_clear_pub: OnceLock::new(),
            cloud_clear_pub: OnceLock::new(),
        })
    }

    fn explore_rpc(
        &self,
    ) -> Result<Arc<PersistentRpc<msg::ExplorationCommandRequest, msg::ExplorationCommandAck>>, String>
    {
        let mut slot = self
            .explore_rpc
            .lock()
            .map_err(|_| "explore_rpc lock poisoned".to_owned())?;
        if let Some(rpc) = slot.as_ref() {
            return Ok(Arc::clone(rpc));
        }
        let rpc = Arc::new(PersistentRpc::open(
            &self.session,
            topics::EXPLORATION_COMMAND.wire_key,
            topics::EXPLORATION_COMMAND.qos,
            topics::EXPLORATION_ACK.wire_key,
            topics::EXPLORATION_ACK.qos,
            "exp-rpc-ack",
            |a: &msg::ExplorationCommandAck| a.request_id.as_str(),
        )?);
        *slot = Some(Arc::clone(&rpc));
        Ok(rpc)
    }

    fn geofence_rpc(
        &self,
    ) -> Result<Arc<PersistentRpc<msg::GeofenceCommandRequest, msg::GeofenceCommandAck>>, String> {
        let mut slot = self
            .geofence_rpc
            .lock()
            .map_err(|_| "geofence_rpc lock poisoned".to_owned())?;
        if let Some(rpc) = slot.as_ref() {
            return Ok(Arc::clone(rpc));
        }
        let rpc = Arc::new(PersistentRpc::open(
            &self.session,
            topics::GEOFENCE_COMMAND.wire_key,
            topics::GEOFENCE_COMMAND.qos,
            topics::GEOFENCE_RESPONSE.wire_key,
            topics::GEOFENCE_RESPONSE.qos,
            "geo-rpc-ack",
            |a: &msg::GeofenceCommandAck| a.request_id.as_str(),
        )?);
        *slot = Some(Arc::clone(&rpc));
        Ok(rpc)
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
        let req_id = req.request_id.clone();
        self.nav_rpc
            .call(
                &req,
                &req_id,
                timeout,
                Duration::from_millis(120),
                Duration::from_millis(350),
            )
            .map_err(|_| format!("nav command timeout (request_id={req_id})"))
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
            orientation: match yaw.filter(|y| y.is_finite()) {
                Some(y) => quat_from_yaw(y),
                None => msg::Quaternion::default(),
            },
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
        let req_id = req.request_id.clone();
        let rpc = self.explore_rpc()?;
        rpc.call(
            &req,
            &req_id,
            timeout,
            Duration::from_millis(120),
            Duration::from_millis(350),
        )
        .map_err(|_| format!("exploration command timeout (request_id={req_id})"))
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
        let req_id = req.request_id.clone();
        let rpc = self.geofence_rpc()?;
        rpc.call(
            &req,
            &req_id,
            timeout,
            Duration::from_millis(120),
            Duration::from_millis(350),
        )
        .map_err(|_| format!("geofence command timeout (request_id={req_id})"))
    }

    pub fn publish_clear(&self, target: &str) -> Result<(), String> {
        let do_map = target == "map" || target == "all";
        let do_cloud = target == "cloud" || target == "all";
        if !do_map && !do_cloud {
            return Err("clear target must be map, cloud, or all".into());
        }
        if do_map {
            let p = match self.map_clear_pub.get() {
                Some(p) => p,
                None => {
                    let created = self.session.declare_typed_publisher::<msg::Bool>(
                        topics::MAP_CLEARING.wire_key,
                        topics::MAP_CLEARING.qos,
                    )?;
                    thread::sleep(Duration::from_millis(40));
                    self.map_clear_pub.get_or_init(|| created)
                }
            };
            p.publish(&msg::Bool { data: true })?;
        }
        if do_cloud {
            let p = match self.cloud_clear_pub.get() {
                Some(p) => p,
                None => {
                    let created = self.session.declare_typed_publisher::<msg::Bool>(
                        topics::CLOUD_CLEARING.wire_key,
                        topics::CLOUD_CLEARING.qos,
                    )?;
                    thread::sleep(Duration::from_millis(40));
                    self.cloud_clear_pub.get_or_init(|| created)
                }
            };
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
