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
use lingtu_zenoh_bus::{BusSession, CdrDecode, CdrEncode, QosProfile, TypedPublisher, TypedSubscriber};

#[inline]
pub fn yaw_from_quat(q: &msg::Quaternion) -> f64 {
    (2.0 * (q.w * q.z + q.x * q.y)).atan2(q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z)
}

/// Decode an optional goal yaw: zero-norm quaternion encodes unspecified orientation.
#[inline]
pub fn optional_yaw_from_quat(q: &msg::Quaternion) -> Option<f64> {
    let n2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    (n2.is_finite() && n2 > 1e-6).then(|| yaw_from_quat(q))
}

/// Read the OS host boot id matching `lingtu-driver` (`LINGTU_HOST_BOOT_ID`
/// override, then Linux `/proc/sys/kernel/random/boot_id`, with safe fallback).
pub fn read_host_boot_id(fallback_hint: Option<&str>) -> String {
    let non_empty = |s: String| { let t = s.trim(); (!t.is_empty()).then(|| t.to_owned()) };
    env::var("LINGTU_HOST_BOOT_ID").ok().and_then(non_empty)
        .or_else(|| fs::read_to_string("/proc/sys/kernel/random/boot_id").ok().and_then(non_empty))
        .or_else(|| fallback_hint.map(str::trim).filter(|s| !s.is_empty()).map(str::to_owned))
        .unwrap_or_else(|| {
            let pid_mix = (std::process::id() as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
            format!("{pid_mix:016x}{:016x}", now_unix_ns())
        })
}

/// Host monotonic boot clock in nanoseconds, matching `CLOCK_BOOTTIME` (Linux)
/// and `QueryPerformanceCounter` (Windows) used by `lingtu-driver` and sim bridge.
#[cfg(windows)]
pub fn now_boottime_ns() -> u64 {
    extern "system" {
        fn QueryPerformanceCounter(lp_performance_count: *mut i64) -> i32;
        fn QueryPerformanceFrequency(lp_frequency: *mut i64) -> i32;
    }
    let (mut counter, mut freq) = (0i64, 0i64);
    unsafe {
        if QueryPerformanceCounter(&mut counter) != 0
            && QueryPerformanceFrequency(&mut freq) != 0
            && counter > 0 && freq > 0
        {
            let (ticks, tps) = (counter as u64, freq as u64);
            return (ticks / tps)
                .saturating_mul(1_000_000_000)
                .saturating_add((((ticks % tps) as u128) * 1_000_000_000 / (tps as u128)) as u64);
        }
    }
    now_unix_ns()
}

#[cfg(target_os = "linux")]
pub fn now_boottime_ns() -> u64 {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    unsafe {
        if libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut ts) == 0 && ts.tv_sec >= 0 && ts.tv_nsec >= 0 {
            return (ts.tv_sec as u64).saturating_mul(1_000_000_000).saturating_add(ts.tv_nsec as u64);
        }
    }
    now_unix_ns()
}

#[cfg(not(any(windows, target_os = "linux")))]
pub fn now_boottime_ns() -> u64 { now_unix_ns() }

pub fn now_header(frame_id: &str) -> msg::Header {
    let dur = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    msg::Header {
        stamp: msg::Time { sec: dur.as_secs() as i32, nanosec: dur.subsec_nanos() },
        frame_id: frame_id.to_owned(),
    }
}

pub fn now_unix_ns() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_nanos() as u64)
}

pub fn quat_from_yaw(yaw: f64) -> msg::Quaternion {
    let half = yaw * 0.5;
    msg::Quaternion { x: 0.0, y: 0.0, z: half.sin(), w: half.cos() }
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
        req_key: &str, req_qos: QosProfile,
        ack_key: &str, ack_qos: QosProfile,
        thread_name: &str,
        id_of: fn(&Ack) -> &str,
    ) -> Result<Self, String> {
        let pub_ = session.declare_typed_publisher::<Req>(req_key, req_qos)?;
        let sub = session.declare_typed_subscriber::<Ack>(ack_key, ack_qos)?;
        let sub_matched = Arc::new(AtomicBool::new(sub.matched_publishers() > 0));
        let pending: Arc<Mutex<HashMap<String, mpsc::Sender<Ack>>>> = Arc::new(Mutex::new(HashMap::new()));
        let stop = Arc::new(AtomicBool::new(false));
        let (sub_matched_bg, pending_bg, stop_bg) =
            (Arc::clone(&sub_matched), Arc::clone(&pending), Arc::clone(&stop));
        let reader = thread::Builder::new()
            .name(thread_name.to_owned())
            .spawn(move || {
                while !stop_bg.load(Ordering::Relaxed) {
                    if !sub_matched_bg.load(Ordering::Relaxed) && sub.matched_publishers() > 0 {
                        sub_matched_bg.store(true, Ordering::Relaxed);
                    }
                    match sub.wait_take(Duration::from_millis(25)) {
                        Ok(Some((ack, _))) => {
                            if let Some(tx) = pending_bg.lock().ok().and_then(|mut m| m.remove(id_of(&ack))) {
                                let _ = tx.send(ack);
                            }
                        }
                        Ok(None) => {}
                        Err(_) => break,
                    }
                }
            })
            .map_err(|e| format!("failed to spawn {thread_name}: {e}"))?;
        Ok(Self { pub_, sub_matched, pending, stop, reader: Some(reader) })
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
        self.pending
            .lock().map_err(|_| "rpc pending lock poisoned".to_owned())?
            .insert(request_id.to_owned(), tx);
        let _guard = PendingGuard { pending: &self.pending, id: request_id };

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
                Err(mpsc::RecvTimeoutError::Timeout) => backoff = backoff.saturating_mul(2).min(max_backoff),
                Err(mpsc::RecvTimeoutError::Disconnected) => return Err("rpc ACK reader stopped".to_owned()),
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

fn pub_topic<T: CdrEncode>(session: &BusSession, t: topics::TopicContract) -> Result<TypedPublisher<T>, String> {
    session.declare_typed_publisher(t.wire_key, t.qos)
}

fn sub_topic<T: CdrDecode>(session: &BusSession, t: topics::TopicContract) -> Result<TypedSubscriber<T>, String> {
    session.declare_typed_subscriber(t.wire_key, t.qos)
}

fn lazy_rpc<Req, Ack>(
    session: &BusSession,
    slot: &Mutex<Option<Arc<PersistentRpc<Req, Ack>>>>,
    req: topics::TopicContract,
    ack: topics::TopicContract,
    thread_name: &str,
    id_of: fn(&Ack) -> &str,
) -> Result<Arc<PersistentRpc<Req, Ack>>, String>
where
    Req: CdrEncode + Send + Sync + 'static,
    Ack: CdrDecode + Send + 'static,
{
    let mut guard = slot.lock().map_err(|_| format!("{thread_name} lock poisoned"))?;
    if let Some(rpc) = guard.as_ref() {
        return Ok(Arc::clone(rpc));
    }
    let rpc = Arc::new(PersistentRpc::open(
        session, req.wire_key, req.qos, ack.wire_key, ack.qos, thread_name, id_of,
    )?);
    *guard = Some(Arc::clone(&rpc));
    Ok(rpc)
}

fn call_cmd<Req, Ack>(
    rpc: &PersistentRpc<Req, Ack>,
    req: &Req,
    req_id: &str,
    timeout: Duration,
    label: &str,
) -> Result<Ack, String>
where
    Req: CdrEncode + Send + Sync + 'static,
    Ack: CdrDecode + Send + 'static,
{
    rpc.call(req, req_id, timeout, Duration::from_millis(120), Duration::from_millis(350))
        .map_err(|_| format!("{label} timeout (request_id={req_id})"))
}

fn prepare_cmd(header: &mut msg::Header, request_id: &mut String, prefix: &str) {
    if request_id.is_empty() {
        *request_id = make_request_id(prefix);
    }
    *header = now_header("map");
}

#[allow(clippy::too_many_arguments)]
fn send_op_ctrl_once(
    ctrl_pub: &TypedPublisher<msg::OperatorMotionControl>,
    ack_sub: &TypedSubscriber<msg::OperatorMotionAck>,
    source_id: &str, epoch: u64, seq: u64, action: i32, lease_ttl_ms: u32,
    reason: &str, prefix: &str, timeout: Duration, retry: Option<Duration>,
) -> Result<Option<msg::OperatorMotionAck>, String> {
    let req_id = make_request_id(prefix);
    let ctrl = msg::OperatorMotionControl {
        header: now_header("base_link"),
        source_id: source_id.to_owned(),
        source_epoch: epoch,
        source_sequence: seq,
        request_id: req_id.clone(),
        action,
        lease_ttl_ms,
        reason: reason.to_owned(),
    };
    let dl = Instant::now() + timeout;
    let mut next_pub = Some(Instant::now());
    while Instant::now() < dl {
        if next_pub.is_some_and(|t| Instant::now() >= t) {
            ctrl_pub.publish(&ctrl)?;
            next_pub = retry.map(|r| Instant::now() + r);
        }
        if let Some((ack, _)) = ack_sub.wait_take(Duration::from_millis(20))? {
            if ack.request_id == req_id {
                return Ok(Some(ack));
            }
        }
    }
    Ok(None)
}

pub struct NavClient {
    session: Arc<BusSession>,
    client_id: String,
    nav_rpc: PersistentRpc<msg::NavigationCommandRequest, msg::NavigationCommandAck>,
    explore_rpc: Mutex<Option<Arc<PersistentRpc<msg::ExplorationCommandRequest, msg::ExplorationCommandAck>>>>,
    geofence_rpc: Mutex<Option<Arc<PersistentRpc<msg::GeofenceCommandRequest, msg::GeofenceCommandAck>>>>,
    map_clear_pub: OnceLock<TypedPublisher<msg::Bool>>,
    cloud_clear_pub: OnceLock<TypedPublisher<msg::Bool>>,
}

impl NavClient {
    pub fn open(domain_id: u32, client_id: impl Into<String>) -> Result<Self, String> {
        Self::from_session(Arc::new(BusSession::open(domain_id as i32, None)?), client_id)
    }

    pub fn from_session(session: Arc<BusSession>, client_id: impl Into<String>) -> Result<Self, String> {
        let nav_rpc = PersistentRpc::open(
            &session,
            topics::NAV_COMMAND_REQUEST.wire_key, topics::NAV_COMMAND_REQUEST.qos,
            topics::NAV_COMMAND_ACK.wire_key, topics::NAV_COMMAND_ACK.qos,
            "nav-rpc-ack", |a: &msg::NavigationCommandAck| a.request_id.as_str(),
        )?;
        Ok(Self {
            session, client_id: client_id.into(), nav_rpc,
            explore_rpc: Mutex::new(None), geofence_rpc: Mutex::new(None),
            map_clear_pub: OnceLock::new(), cloud_clear_pub: OnceLock::new(),
        })
    }

    pub fn send_nav_command(
        &self, mut req: msg::NavigationCommandRequest, timeout: Duration,
    ) -> Result<msg::NavigationCommandAck, String> {
        if req.client_id.is_empty() {
            req.client_id = self.client_id.clone();
        }
        prepare_cmd(&mut req.header, &mut req.request_id, "nav");
        call_cmd(&self.nav_rpc, &req, &req.request_id, timeout, "nav command")
    }

    pub fn send_goal(
        &self, x: f64, y: f64, z: f64, yaw: Option<f64>, task_id: &str, request_id: &str, timeout: Duration,
    ) -> Result<msg::NavigationCommandAck, String> {
        self.send_goal_with_options(x, y, z, yaw, task_id, request_id, false, 0.0, 0.0, timeout)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn send_goal_with_options(
        &self, x: f64, y: f64, z: f64, yaw: Option<f64>, task_id: &str, request_id: &str,
        continue_motion: bool, acceptance_radius_m: f64, max_speed_mps: f64, timeout: Duration,
    ) -> Result<msg::NavigationCommandAck, String> {
        let mut req = msg::NavigationCommandRequest {
            kind: enums::NavigationCommandKind::GOAL,
            task_id: if task_id.is_empty() { make_request_id("task") } else { task_id.to_owned() },
            request_id: request_id.to_owned(),
            continue_motion,
            goal: msg::Pose {
                position: msg::Point { x, y, z },
                orientation: yaw.filter(|y| y.is_finite()).map_or_else(msg::Quaternion::default, quat_from_yaw),
            },
            ..Default::default()
        };
        if acceptance_radius_m.is_finite() && acceptance_radius_m > 0.0 {
            req.acceptance_radius_m = acceptance_radius_m;
        }
        if max_speed_mps.is_finite() && max_speed_mps > 0.0 {
            req.max_speed_mps = max_speed_mps;
        }
        self.send_nav_command(req, timeout)
    }

    pub fn send_simple(
        &self, kind: i32, task_id: &str, reason: &str, request_id: &str, timeout: Duration,
    ) -> Result<msg::NavigationCommandAck, String> {
        self.send_nav_command(
            msg::NavigationCommandRequest {
                kind, task_id: task_id.to_owned(), reason: reason.to_owned(),
                request_id: request_id.to_owned(), ..Default::default()
            },
            timeout,
        )
    }

    pub fn configure_mode(
        &self, control_mode: i32, map_id: &str, reason: &str, request_id: &str, timeout: Duration,
    ) -> Result<msg::NavigationCommandAck, String> {
        self.send_nav_command(
            msg::NavigationCommandRequest {
                kind: enums::NavigationCommandKind::CONFIGURE_MODE,
                control_mode, map_id: map_id.to_owned(), reason: reason.to_owned(),
                request_id: request_id.to_owned(), ..Default::default()
            },
            timeout,
        )
    }

    pub fn send_explore_command(
        &self, mut req: msg::ExplorationCommandRequest, timeout: Duration,
    ) -> Result<msg::ExplorationCommandAck, String> {
        prepare_cmd(&mut req.header, &mut req.request_id, "exp");
        let rpc = lazy_rpc(
            &self.session, &self.explore_rpc, topics::EXPLORATION_COMMAND, topics::EXPLORATION_ACK,
            "exp-rpc-ack", |a| a.request_id.as_str(),
        )?;
        call_cmd(&rpc, &req, &req.request_id, timeout, "exploration command")
    }

    pub fn send_geofence_command(
        &self, mut req: msg::GeofenceCommandRequest, timeout: Duration,
    ) -> Result<msg::GeofenceCommandAck, String> {
        prepare_cmd(&mut req.header, &mut req.request_id, "geo");
        let rpc = lazy_rpc(
            &self.session, &self.geofence_rpc, topics::GEOFENCE_COMMAND, topics::GEOFENCE_RESPONSE,
            "geo-rpc-ack", |a| a.request_id.as_str(),
        )?;
        call_cmd(&rpc, &req, &req.request_id, timeout, "geofence command")
    }

    fn publish_clear_topic(
        &self, slot: &OnceLock<TypedPublisher<msg::Bool>>, topic: topics::TopicContract,
    ) -> Result<(), String> {
        let p = match slot.get() {
            Some(p) => p,
            None => {
                let created = pub_topic(&self.session, topic)?;
                thread::sleep(Duration::from_millis(40));
                slot.get_or_init(|| created)
            }
        };
        p.publish(&msg::Bool { data: true })
    }

    pub fn publish_clear(&self, target: &str) -> Result<(), String> {
        let (do_map, do_cloud) = match target {
            "map" => (true, false),
            "cloud" => (false, true),
            "all" => (true, true),
            _ => return Err("clear target must be map, cloud, or all".into()),
        };
        if do_map { self.publish_clear_topic(&self.map_clear_pub, topics::MAP_CLEARING)?; }
        if do_cloud { self.publish_clear_topic(&self.cloud_clear_pub, topics::CLOUD_CLEARING)?; }
        Ok(())
    }

    pub fn publish_instruction(&self, text: &str) -> Result<(), String> {
        let p = pub_topic::<msg::Text>(&self.session, topics::SEMANTIC_INSTRUCTION)?;
        let dl = Instant::now() + Duration::from_millis(300);
        while p.matched_subscribers() == 0 && Instant::now() < dl {
            thread::sleep(Duration::from_millis(10));
        }
        p.publish(&msg::Text { data: text.to_owned() })
    }

    pub fn read_nav_state(&self, timeout: Duration) -> Result<msg::NavigationState, String> {
        let sub = sub_topic::<msg::NavigationState>(&self.session, topics::NAV_STATE)?;
        let dl = Instant::now() + timeout;
        while Instant::now() < dl {
            if let Some((state, _)) = sub.wait_take(Duration::from_millis(50))? {
                return Ok(state);
            }
        }
        Err("timed out waiting for /nav/state".into())
    }

    #[allow(clippy::too_many_arguments)]
    pub fn send_operator_motion(
        &self, vx: f64, vy: f64, wz: f64, duration_s: f64, rate_hz: f64,
        source_id: &str, lease_ttl_ms: u32, freshness_budget_ms: u32, timeout: Duration,
    ) -> Result<u64, String> {
        self.send_operator_motion_with_hook(
            vx, vy, wz, duration_s, rate_hz, source_id, lease_ttl_ms, freshness_budget_ms, timeout, || Ok(()),
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn send_operator_motion_with_hook<F: FnOnce() -> Result<(), String>>(
        &self, vx: f64, vy: f64, wz: f64, duration_s: f64, rate_hz: f64,
        source_id: &str, lease_ttl_ms: u32, freshness_budget_ms: u32, timeout: Duration, on_claimed: F,
    ) -> Result<u64, String> {
        let ctrl_pub = pub_topic(&self.session, topics::OPERATOR_MOTION_CONTROL)?;
        let sample_pub = pub_topic(&self.session, topics::OPERATOR_MOTION_SAMPLE)?;
        let ack_sub = sub_topic(&self.session, topics::OPERATOR_MOTION_ACK)?;

        let epoch = now_unix_ns().max(1);
        let ack = send_op_ctrl_once(
            &ctrl_pub, &ack_sub, source_id, epoch, 1,
            enums::OperatorMotionAction::CLAIM, lease_ttl_ms,
            "lingtu_nav_control operator-motion", "op-claim",
            timeout, Some(Duration::from_millis(100)),
        )?
        .ok_or_else(|| "operator-motion claim timed out".to_owned())?;
        if !ack.accepted {
            return Err(format!("operator-motion claim rejected: {}", ack.reason));
        }

        let publish_release = |seq: u64| {
            let _ = send_op_ctrl_once(
                &ctrl_pub, &ack_sub, source_id, epoch, seq,
                enums::OperatorMotionAction::RELEASE, 0,
                "lingtu_nav_control done", "op-rel",
                Duration::from_millis(200), None,
            );
        };

        if let Err(err) = on_claimed() {
            publish_release(2);
            return Err(err);
        }

        let period = Duration::from_secs_f64(1.0 / rate_hz.max(1.0));
        let end = Instant::now() + Duration::from_secs_f64(duration_s.max(0.05));
        let (mut seq, mut sent) = (2u64, 0u64);
        while Instant::now() < end {
            sample_pub.publish(&msg::OperatorMotionSample {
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
            })?;
            seq += 1;
            sent += 1;
            let rem = end.saturating_duration_since(Instant::now());
            if rem.is_zero() {
                break;
            }
            thread::sleep(period.min(rem));
        }

        publish_release(seq);
        Ok(sent)
    }
}
