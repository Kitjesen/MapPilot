//! Core Zenoh 1.x session, SHM zero-copy publisher, ring-buffered subscriber,
//! TRANSIENT_LOCAL late-joiner cache, liveliness peer tracking, and Queryable/Get RPC.

use std::collections::{HashSet, VecDeque};
use std::fs::{File, OpenOptions, TryLockError};
use std::marker::PhantomData;
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use zenoh::bytes::{Encoding, ZBytes};
use zenoh::liveliness::LivelinessToken;
use zenoh::pubsub::{Publisher, Subscriber};
use zenoh::query::Queryable;
use zenoh::sample::SampleKind;
use zenoh::shm::{
    GarbageCollect, PosixShmProviderBackend, ShmProvider, ShmProviderBuilder, ShmProviderState,
};
use zenoh::{Config, Session, Wait};
use zenoh_ext::{
    AdvancedPublisher, AdvancedPublisherBuilderExt, AdvancedSubscriber,
    AdvancedSubscriberBuilderExt, CacheConfig, HistoryConfig, MissDetectionConfig, RecoveryConfig,
};

use crate::cdr::{CdrDecode, CdrEncode};
use crate::qos::{QosProfile, QosSpec};

// Zenoh 1.10's POSIX SHM backend mlocks every created and attached segment on Unix
// (~pool + 1.25 MiB metadata per SHM-producing peer). A 4 MiB pool keeps up to 12
// concurrent local peers under Linux's default 64 MiB RLIMIT_MEMLOCK while covering
// LiDAR, PointCloud2, occupancy grids, and 720p images; larger frames fall back to TCP.
const SHM_DEFAULT_POOL_BYTES: usize = 4 * 1024 * 1024;
const SHM_MIN_MEMLOCK_BYTES: u64 = 8 * 1024 * 1024;
const SHM_MIN_PAYLOAD_BYTES: usize = 4096;

#[cfg(target_os = "linux")]
fn parse_linux_memlock_limit(limits_text: &str) -> Option<u64> {
    for line in limits_text.lines() {
        if let Some(rest) = line.strip_prefix("Max locked memory") {
            let soft = rest.split_whitespace().next()?;
            return if soft.eq_ignore_ascii_case("unlimited") {
                Some(u64::MAX)
            } else {
                soft.parse::<u64>().ok()
            };
        }
    }
    None
}

fn shm_pool_for_memlock(memlock_bytes: Option<u64>) -> Option<usize> {
    match memlock_bytes {
        Some(limit) if limit < SHM_MIN_MEMLOCK_BYTES => None,
        Some(limit) if limit < 32 * 1024 * 1024 => Some(1024 * 1024),
        Some(limit) if limit < 64 * 1024 * 1024 => Some(2 * 1024 * 1024),
        _ => Some(SHM_DEFAULT_POOL_BYTES),
    }
}

fn resolve_shm_pool_bytes(shm_disabled: bool) -> Option<usize> {
    if shm_disabled {
        return None;
    }
    #[cfg(target_os = "linux")]
    let memlock = std::fs::read_to_string("/proc/self/limits")
        .ok()
        .and_then(|s| parse_linux_memlock_limit(&s));
    #[cfg(not(target_os = "linux"))]
    let memlock = None;
    shm_pool_for_memlock(memlock)
}

static NEXT_ENDPOINT_UID: AtomicU64 = AtomicU64::new(1);

fn now_unix_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

fn next_uid() -> u64 {
    let pid = std::process::id() as u64;
    let seq = NEXT_ENDPOINT_UID.fetch_add(1, Ordering::Relaxed);
    (pid << 32) ^ seq
}

pub fn scoped_key(domain_id: i32, wire_key: &str) -> String {
    let trimmed = wire_key.trim_matches('/');
    format!("lt/{domain_id}/{trimmed}")
}

fn liveliness_pub_key(domain_id: i32, wire_key: &str, uid: u64) -> String {
    let trimmed = wire_key.trim_matches('/');
    format!("lt/{domain_id}/_alive/pub/{trimmed}/{uid:016x}")
}

fn liveliness_pub_pattern(domain_id: i32, wire_key: &str) -> String {
    let trimmed = wire_key.trim_matches('/');
    format!("lt/{domain_id}/_alive/pub/{trimmed}/*")
}

fn liveliness_sub_key(domain_id: i32, wire_key: &str, uid: u64) -> String {
    let trimmed = wire_key.trim_matches('/');
    format!("lt/{domain_id}/_alive/sub/{trimmed}/{uid:016x}")
}

fn liveliness_sub_pattern(domain_id: i32, wire_key: &str) -> String {
    let trimmed = wire_key.trim_matches('/');
    format!("lt/{domain_id}/_alive/sub/{trimmed}/*")
}

#[derive(Debug, Clone)]
pub struct ReceivedSample {
    pub payload: Vec<u8>,
    pub recv_ns: u64,
    pub source_ns: u64,
}

fn dec_saturating(counter: &AtomicU32) {
    let mut cur = counter.load(Ordering::Relaxed);
    while cur > 0 {
        match counter.compare_exchange_weak(cur, cur - 1, Ordering::Relaxed, Ordering::Relaxed) {
            Ok(_) => break,
            Err(actual) => cur = actual,
        }
    }
}

const LOCAL_SEED_BASE_PORT: u16 = 19000;
const LOCAL_SEED_SLOTS: u16 = 32;
static LOCAL_OPEN_LOCK: Mutex<()> = Mutex::new(());
static LOCAL_CLAIMED_SLOTS: OnceLock<Mutex<HashSet<(i32, u16)>>> = OnceLock::new();

fn local_claimed_slots() -> &'static Mutex<HashSet<(i32, u16)>> {
    LOCAL_CLAIMED_SLOTS.get_or_init(|| Mutex::new(HashSet::new()))
}

struct LocalSeedLease {
    domain_id: i32,
    slot: u16,
    _lock_file: File,
}

impl Drop for LocalSeedLease {
    fn drop(&mut self) {
        if let Ok(mut guard) = local_claimed_slots().lock() {
            guard.remove(&(self.domain_id, self.slot));
        }
    }
}

fn local_seed_base_port(domain_id: i32) -> u16 {
    let bucket = (domain_id.rem_euclid(400)) as u16;
    LOCAL_SEED_BASE_PORT + bucket * LOCAL_SEED_SLOTS
}

fn local_seed_lock_dir() -> PathBuf {
    #[cfg(unix)]
    {
        let canonical = PathBuf::from("/tmp/lingtu-zenoh-seeds-v1");
        if std::fs::create_dir_all(&canonical).is_ok() {
            return canonical;
        }
    }
    let dir = std::env::temp_dir().join("lingtu-zenoh-seeds-v1");
    let _ = std::fs::create_dir_all(&dir);
    dir
}

fn port_accepting_tcp(port: u16) -> bool {
    let addr = SocketAddr::from(([127, 0, 0, 1], port));
    TcpStream::connect_timeout(&addr, Duration::from_millis(5)).is_ok()
}

// Claims one exclusive local seed slot via an OS file lock held for the lifetime of
// BusSession. On Windows, Zenoh binds TCP listeners with SO_REUSEADDR, which otherwise
// lets concurrently starting processes bind the same loopback port and isolate publishers.
fn claim_local_seed_ring(
    domain_id: i32,
    start_slot: u16,
) -> (Option<(u16, LocalSeedLease)>, Vec<u16>, usize) {
    let base = local_seed_base_port(domain_id);
    let lock_dir = local_seed_lock_dir();
    let mut claimed: Option<(u16, LocalSeedLease)> = None;
    let mut bound_peers = Vec::new();

    for offset in 0..LOCAL_SEED_SLOTS {
        let slot = (start_slot + offset) % LOCAL_SEED_SLOTS;
        let port = base + slot;

        let already_in_proc = local_claimed_slots()
            .lock()
            .map(|g| g.contains(&(domain_id, slot)))
            .unwrap_or(false);
        if already_in_proc {
            bound_peers.push(port);
            continue;
        }

        let lock_path = lock_dir.join(format!("d{domain_id}_s{slot}.lock"));
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(&lock_path);
        match file {
            Ok(f) => match f.try_lock() {
                Ok(()) => {
                    if claimed.is_none() {
                        let tcp_free =
                            TcpListener::bind(("127.0.0.1", port)).is_ok() && !port_accepting_tcp(port);
                        if tcp_free {
                            if let Ok(mut g) = local_claimed_slots().lock() {
                                g.insert((domain_id, slot));
                            }
                            claimed = Some((
                                port,
                                LocalSeedLease {
                                    domain_id,
                                    slot,
                                    _lock_file: f,
                                },
                            ));
                        } else {
                            bound_peers.push(port);
                        }
                    }
                }
                Err(TryLockError::WouldBlock) => bound_peers.push(port),
                Err(TryLockError::Error(_)) => {
                    if TcpListener::bind(("127.0.0.1", port)).is_err() || port_accepting_tcp(port) {
                        bound_peers.push(port);
                    }
                }
            },
            Err(_) => {
                if TcpListener::bind(("127.0.0.1", port)).is_err() || port_accepting_tcp(port) {
                    bound_peers.push(port);
                }
            }
        }
    }

    let listen_port = claimed.as_ref().map(|(p, _)| *p);
    let expected_peers = bound_peers.len();
    // Dial every lower seed slot plus any already-bound higher slots so simultaneous
    // startups converge via Zenoh's background reconnect instead of a 25 ms probe window.
    let lower_end = listen_port.unwrap_or(base + LOCAL_SEED_SLOTS);
    let mut connect_peers: Vec<u16> = (base..lower_end).collect();
    for port in bound_peers {
        if Some(port) != listen_port && !connect_peers.contains(&port) {
            connect_peers.push(port);
        }
    }
    (claimed, connect_peers, expected_peers)
}

type ShmProviderCell = Arc<OnceLock<Option<Arc<ShmProvider<PosixShmProviderBackend>>>>>;

pub struct BusSession {
    domain_id: i32,
    session: Session,
    shm_enabled: bool,
    shm_pool_bytes: usize,
    shm_provider: ShmProviderCell,
    _seed_lease: Option<LocalSeedLease>,
}

impl BusSession {
    pub fn open(domain_id: i32, config_json: Option<&str>) -> Result<Self, String> {
        let shm_disabled = std::env::var("LINGTU_ZENOH_DISABLE_SHM")
            .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
            .unwrap_or(false);
        let shm_pool = resolve_shm_pool_bytes(shm_disabled);
        let shm_enabled = shm_pool.is_some();
        let shm_pool_bytes = shm_pool.unwrap_or(0);

        let custom_json = config_json.map(str::trim).filter(|s| !s.is_empty());
        let custom_file = std::env::var("LINGTU_ZENOH_CONFIG")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        let custom_connect = std::env::var("LINGTU_ZENOH_CONNECT")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        let custom_listen = std::env::var("LINGTU_ZENOH_LISTEN")
            .ok()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());

        if custom_json.is_some()
            || custom_file.is_some()
            || custom_connect.is_some()
            || custom_listen.is_some()
        {
            let mut config = if let Some(json) = custom_json {
                Config::from_json5(json).map_err(|e| format!("invalid zenoh config json: {e}"))?
            } else if let Some(path) = custom_file {
                Config::from_file(&path)
                    .map_err(|e| format!("failed to load LINGTU_ZENOH_CONFIG={path}: {e}"))?
            } else {
                Self::default_config(shm_pool)?
            };

            if let Some(endpoints) = custom_connect {
                Self::apply_endpoint_csv(
                    &mut config,
                    "connect/endpoints",
                    &endpoints,
                    "LINGTU_ZENOH_CONNECT",
                )?;
            }
            if let Some(endpoints) = custom_listen {
                Self::apply_endpoint_csv(
                    &mut config,
                    "listen/endpoints",
                    &endpoints,
                    "LINGTU_ZENOH_LISTEN",
                )?;
            }

            let session = zenoh::open(config)
                .wait()
                .map_err(|e| format!("zenoh::open failed: {e}"))?;

            return Ok(Self {
                domain_id,
                session,
                shm_enabled,
                shm_pool_bytes,
                shm_provider: Arc::new(OnceLock::new()),
                _seed_lease: None,
            });
        }

        // Default local peer mesh over 127.0.0.1 per-domain seed ports so multi-process
        // services discover each other deterministically without UDP multicast or active NICs.
        let _guard = LOCAL_OPEN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let mut last_err = String::new();
        for attempt in 0..LOCAL_SEED_SLOTS {
            let mut config = Self::default_config(shm_pool)?;
            let (claimed, connect_peers, expected_peers) =
                claim_local_seed_ring(domain_id, attempt);
            let (listen_port, seed_lease) = match claimed {
                Some((port, lease)) => (Some(port), Some(lease)),
                None => (None, None),
            };
            let listen_arr = format!("[\"tcp/127.0.0.1:{}\"]", listen_port.unwrap_or(0));
            config
                .insert_json5("listen/endpoints", &listen_arr)
                .map_err(|e| format!("invalid local listen endpoint: {e}"))?;
            if !connect_peers.is_empty() {
                let peers_csv = connect_peers
                    .iter()
                    .map(|p| format!("\"tcp/127.0.0.1:{p}\""))
                    .collect::<Vec<_>>()
                    .join(",");
                let connect_arr = format!("[{peers_csv}]");
                config
                    .insert_json5("connect/endpoints", &connect_arr)
                    .map_err(|e| format!("invalid local connect endpoints: {e}"))?;
            }

            match zenoh::open(config).wait() {
                Ok(session) => {
                    if expected_peers > 0 {
                        // Wait until all active local peers complete TCP handshake so one-shot
                        // CLI/RPC clients (slamctl, MapClient) don't fire before seeing mapd/slamd.
                        let deadline = std::time::Instant::now() + Duration::from_millis(1000);
                        while std::time::Instant::now() < deadline {
                            if session.info().peers_zid().wait().count() >= expected_peers {
                                std::thread::sleep(Duration::from_millis(50));
                                break;
                            }
                            std::thread::sleep(Duration::from_millis(10));
                        }
                    }
                    return Ok(Self {
                        domain_id,
                        session,
                        shm_enabled,
                        shm_pool_bytes,
                        shm_provider: Arc::new(OnceLock::new()),
                        _seed_lease: seed_lease,
                    });
                }
                Err(e) => {
                    drop(seed_lease);
                    last_err = format!("zenoh::open failed (attempt {}): {e}", attempt + 1);
                    std::thread::sleep(Duration::from_millis(15));
                }
            }
        }

        Err(last_err)
    }

    fn apply_endpoint_csv(
        config: &mut Config,
        key: &str,
        endpoints: &str,
        env_name: &str,
    ) -> Result<(), String> {
        let list: Vec<String> = endpoints
            .split(',')
            .map(|s| s.trim())
            .filter(|s| !s.is_empty())
            .map(|s| format!("\"{s}\""))
            .collect();
        if !list.is_empty() {
            let arr = format!("[{}]", list.join(","));
            config
                .insert_json5(key, &arr)
                .map_err(|e| format!("invalid {env_name}: {e}"))?;
        }
        Ok(())
    }

    fn default_config(shm_pool: Option<usize>) -> Result<Config, String> {
        let mut cfg = Config::default();
        let multicast_enabled = std::env::var("LINGTU_ZENOH_MULTICAST")
            .map(|v| v == "1" || v.eq_ignore_ascii_case("true"))
            .unwrap_or(false);
        let _ = cfg.insert_json5(
            "scouting/multicast/enabled",
            if multicast_enabled { "true" } else { "false" },
        );
        let _ = cfg.insert_json5("scouting/gossip/enabled", "true");
        // Allow multi-megabyte best-effort frames that exceed the SHM pool to finish
        // network fragmentation without delaying unfragmented/SHM real-time streams.
        let _ = cfg.insert_json5(
            "transport/link/tx/queue/congestion_control/drop/max_wait_before_drop_fragments",
            "500000",
        );
        let _ = cfg.insert_json5(
            "transport/shared_memory/enabled",
            if shm_pool.is_some() { "true" } else { "false" },
        );
        if let Some(pool_bytes) = shm_pool {
            let _ = cfg.insert_json5("transport/shared_memory/mode", "\"init\"");
            let _ = cfg.insert_json5(
                "transport/shared_memory/transport_optimization/enabled",
                "true",
            );
            let _ = cfg.insert_json5(
                "transport/shared_memory/transport_optimization/pool_size",
                &pool_bytes.to_string(),
            );
            let _ = cfg.insert_json5(
                "transport/shared_memory/transport_optimization/message_size_threshold",
                &SHM_MIN_PAYLOAD_BYTES.to_string(),
            );
        }
        Ok(cfg)
    }

    pub fn domain_id(&self) -> i32 {
        self.domain_id
    }

    pub fn shm_enabled(&self) -> bool {
        self.shm_enabled
    }

    pub fn inner(&self) -> &Session {
        &self.session
    }

    pub fn declare_publisher(
        &self,
        wire_key: &str,
        qos: QosProfile,
    ) -> Result<BusPublisher, String> {
        let spec = qos.spec();
        let key = scoped_key(self.domain_id, wire_key);
        let uid = next_uid();

        let inner = if spec.transient_local {
            let adv = self
                .session
                .declare_publisher(key.clone())
                .encoding(Encoding::APPLICATION_CDR)
                .congestion_control(spec.congestion)
                .priority(spec.priority)
                .cache(CacheConfig::default().max_samples(spec.history))
                .sample_miss_detection(
                    MissDetectionConfig::default().heartbeat(Duration::from_millis(20)),
                )
                .publisher_detection()
                .wait()
                .map_err(|e| format!("declare_advanced_publisher({key}) failed: {e}"))?;
            PublisherKind::Advanced(adv)
        } else {
            let plain = self
                .session
                .declare_publisher(key.clone())
                .encoding(Encoding::APPLICATION_CDR)
                .congestion_control(spec.congestion)
                .priority(spec.priority)
                .wait()
                .map_err(|e| format!("declare_publisher({key}) failed: {e}"))?;
            PublisherKind::Plain(plain)
        };

        let alive_key = liveliness_pub_key(self.domain_id, wire_key, uid);
        let liveliness_token = self
            .session
            .liveliness()
            .declare_token(alive_key.as_str())
            .wait()
            .map_err(|e| format!("liveliness token({alive_key}) failed: {e}"))?;

        let matched_subs = Arc::new(AtomicU32::new(0));
        let counter = Arc::clone(&matched_subs);
        let sub_pat = liveliness_sub_pattern(self.domain_id, wire_key);
        let liveliness_sub = self
            .session
            .liveliness()
            .declare_subscriber(sub_pat.as_str())
            .history(true)
            .callback(move |sample| match sample.kind() {
                SampleKind::Put => {
                    counter.fetch_add(1, Ordering::Relaxed);
                }
                SampleKind::Delete => {
                    dec_saturating(&counter);
                }
            })
            .wait()
            .map_err(|e| format!("liveliness sub({sub_pat}) failed: {e}"))?;

        Ok(BusPublisher {
            inner: Some(inner),
            _spec: spec,
            liveliness_token: Some(liveliness_token),
            liveliness_sub: Some(liveliness_sub),
            matched_subs,
            session: self.session.clone(),
            shm_enabled: self.shm_enabled,
            shm_pool_bytes: self.shm_pool_bytes,
            shm_provider: Arc::clone(&self.shm_provider),
        })
    }

    pub fn declare_subscriber(
        &self,
        wire_key: &str,
        qos: QosProfile,
    ) -> Result<BusSubscriber, String> {
        let spec = qos.spec();
        let key = scoped_key(self.domain_id, wire_key);
        let uid = next_uid();
        let queue = Arc::new((
            Mutex::new(VecDeque::<ReceivedSample>::with_capacity(spec.history.min(64))),
            Condvar::new(),
        ));
        let max_len = spec.history;

        let q_cb = Arc::clone(&queue);
        let push_sample = move |sample: zenoh::sample::Sample| {
            let bytes = sample.payload().to_bytes().into_owned();
            let recv_ns = now_unix_ns();
            let source_ns = sample
                .attachment()
                .and_then(|att| {
                    let raw = att.to_bytes();
                    if raw.len() == 8 {
                        Some(u64::from_le_bytes(raw[..8].try_into().ok()?))
                    } else {
                        None
                    }
                })
                .filter(|&ts| ts > 0)
                .unwrap_or(recv_ns);
            let (lock, cvar) = &*q_cb;
            if let Ok(mut guard) = lock.lock() {
                while guard.len() >= max_len {
                    guard.pop_front();
                }
                guard.push_back(ReceivedSample {
                    payload: bytes,
                    recv_ns,
                    source_ns,
                });
                cvar.notify_one();
            }
        };

        let inner = if spec.transient_local {
            let adv = self
                .session
                .declare_subscriber(key.as_str())
                .history(HistoryConfig::default().detect_late_publishers())
                .recovery(RecoveryConfig::default().heartbeat())
                .subscriber_detection()
                .callback(push_sample)
                .wait()
                .map_err(|e| format!("declare_advanced_subscriber({key}) failed: {e}"))?;
            SubscriberKind::Advanced(adv)
        } else {
            let plain = self
                .session
                .declare_subscriber(key.as_str())
                .callback(push_sample)
                .wait()
                .map_err(|e| format!("declare_subscriber({key}) failed: {e}"))?;
            SubscriberKind::Plain(plain)
        };

        let alive_key = liveliness_sub_key(self.domain_id, wire_key, uid);
        let liveliness_token = self
            .session
            .liveliness()
            .declare_token(alive_key.as_str())
            .wait()
            .map_err(|e| format!("liveliness sub token({alive_key}) failed: {e}"))?;

        let matched_pubs = Arc::new(AtomicU32::new(0));
        let counter = Arc::clone(&matched_pubs);
        let pub_pat = liveliness_pub_pattern(self.domain_id, wire_key);
        let liveliness_sub = self
            .session
            .liveliness()
            .declare_subscriber(pub_pat.as_str())
            .history(true)
            .callback(move |sample| match sample.kind() {
                SampleKind::Put => {
                    counter.fetch_add(1, Ordering::Relaxed);
                }
                SampleKind::Delete => {
                    dec_saturating(&counter);
                }
            })
            .wait()
            .map_err(|e| format!("liveliness pub sub({pub_pat}) failed: {e}"))?;

        Ok(BusSubscriber {
            inner: Some(inner),
            queue,
            liveliness_token: Some(liveliness_token),
            liveliness_sub: Some(liveliness_sub),
            matched_pubs,
        })
    }

    pub fn declare_typed_publisher<T: CdrEncode>(
        &self,
        wire_key: &str,
        qos: QosProfile,
    ) -> Result<TypedPublisher<T>, String> {
        Ok(TypedPublisher {
            inner: self.declare_publisher(wire_key, qos)?,
            _marker: PhantomData,
        })
    }

    pub fn declare_typed_subscriber<T: CdrDecode>(
        &self,
        wire_key: &str,
        qos: QosProfile,
    ) -> Result<TypedSubscriber<T>, String> {
        Ok(TypedSubscriber {
            inner: self.declare_subscriber(wire_key, qos)?,
            _marker: PhantomData,
        })
    }

    pub fn declare_queryable<F>(&self, wire_key: &str, handler: F) -> Result<BusQueryable, String>
    where
        F: Fn(&str, &[u8]) -> Result<Vec<u8>, String> + Send + Sync + 'static,
    {
        let key = scoped_key(self.domain_id, wire_key);
        let handler = Arc::new(handler);
        let q = self
            .session
            .declare_queryable(key.as_str())
            .callback(move |query| {
                let req_key = query.key_expr().as_str().to_owned();
                let req_payload = query
                    .payload()
                    .map(|p| p.to_bytes().into_owned())
                    .unwrap_or_default();
                match handler(&req_key, &req_payload) {
                    Ok(reply_bytes) => {
                        let _ = query
                            .reply(query.key_expr().clone(), reply_bytes)
                            .wait();
                    }
                    Err(err_msg) => {
                        let _ = query.reply_err(err_msg).wait();
                    }
                }
            })
            .wait()
            .map_err(|e| format!("declare_queryable({key}) failed: {e}"))?;
        Ok(BusQueryable { _inner: q })
    }

    pub fn get(
        &self,
        wire_key: &str,
        payload: &[u8],
        timeout_ms: u64,
    ) -> Result<Option<Vec<u8>>, String> {
        let key = scoped_key(self.domain_id, wire_key);
        let total_budget = Duration::from_millis(timeout_ms.max(1));
        let retry_until =
            std::time::Instant::now() + total_budget.min(Duration::from_millis(1500));
        loop {
            let attempt_start = std::time::Instant::now();
            let mut builder = self.session.get(key.as_str()).timeout(total_budget);
            if !payload.is_empty() {
                builder = builder.payload(payload);
            }
            let replies = builder
                .wait()
                .map_err(|e| format!("zenoh get({key}) failed: {e}"))?;

            if let Ok(reply) = replies.recv() {
                match reply.result() {
                    Ok(sample) => return Ok(Some(sample.payload().to_bytes().into_owned())),
                    Err(err) => {
                        let text = err.payload().try_to_string().unwrap_or_default();
                        return Err(format!("queryable error on {key}: {text}"));
                    }
                }
            }
            // In peer mode, a freshly opened session can finish TCP connect before remote
            // DeclareQueryable announcements propagate, making get() return empty in <5 ms.
            if attempt_start.elapsed() < Duration::from_millis(80)
                && std::time::Instant::now() < retry_until
            {
                std::thread::sleep(Duration::from_millis(40));
                continue;
            }
            return Ok(None);
        }
    }

    pub fn declare_liveliness(&self, wire_key: &str) -> Result<BusLivelinessToken, String> {
        let key = scoped_key(self.domain_id, wire_key);
        let token = self
            .session
            .liveliness()
            .declare_token(key.as_str())
            .wait()
            .map_err(|e| format!("declare_liveliness({key}) failed: {e}"))?;
        Ok(BusLivelinessToken { token: Some(token) })
    }

    pub fn liveliness_keys(&self, wire_key: &str, timeout_ms: u64) -> Result<Vec<String>, String> {
        let key = scoped_key(self.domain_id, wire_key);
        let prefix = format!("lt/{}/", self.domain_id);
        let replies = self
            .session
            .liveliness()
            .get(key.as_str())
            .timeout(Duration::from_millis(timeout_ms.max(1)))
            .wait()
            .map_err(|e| format!("liveliness_get({key}) failed: {e}"))?;
        let mut out = Vec::new();
        while let Ok(reply) = replies.recv() {
            if let Ok(sample) = reply.result() {
                let full = sample.key_expr().as_str();
                let logical = full.strip_prefix(prefix.as_str()).unwrap_or(full);
                if !out.iter().any(|existing| existing == logical) {
                    out.push(logical.to_owned());
                }
            }
        }
        out.sort();
        Ok(out)
    }
}

impl Drop for BusSession {
    fn drop(&mut self) {
        let _ = self.session.close().wait();
    }
}

enum PublisherKind {
    Plain(Publisher<'static>),
    Advanced(AdvancedPublisher<'static>),
}

pub struct BusPublisher {
    inner: Option<PublisherKind>,
    _spec: QosSpec,
    liveliness_token: Option<LivelinessToken>,
    liveliness_sub: Option<Subscriber<()>>,
    matched_subs: Arc<AtomicU32>,
    session: Session,
    shm_enabled: bool,
    shm_pool_bytes: usize,
    shm_provider: ShmProviderCell,
}

impl Drop for BusPublisher {
    fn drop(&mut self) {
        if let Some(token) = self.liveliness_token.take() {
            let _ = token.undeclare().wait();
        }
        if let Some(sub) = self.liveliness_sub.take() {
            let _ = sub.undeclare().wait();
        }
        if let Some(kind) = self.inner.take() {
            match kind {
                PublisherKind::Plain(p) => {
                    let _ = p.undeclare().wait();
                }
                PublisherKind::Advanced(p) => {
                    let _ = p.undeclare().wait();
                }
            }
        }
    }
}

impl BusPublisher {
    pub fn publish_bytes(&self, data: &[u8]) -> Result<(), String> {
        self.publish_bytes_with_timestamp(data, 0)
    }

    pub fn publish_bytes_with_timestamp(&self, data: &[u8], source_ts_ns: u64) -> Result<(), String> {
        // Zenoh 1.10+ transparent transport_optimization automatically promotes
        // payloads >= SHM_MIN_PAYLOAD_BYTES into shared memory for local peers.
        self.put_zbytes(ZBytes::from(data), source_ts_ns)
    }

    /// Reuse the session's built-in `transport_optimization` SHM provider so explicit
    /// `publish_in_place` and implicit large-message SHM share a single mlocked segment.
    fn shared_shm_provider(&self) -> Option<&Arc<ShmProvider<PosixShmProviderBackend>>> {
        self.shm_provider
            .get_or_init(|| {
                let deadline = std::time::Instant::now() + Duration::from_secs(2);
                loop {
                    match self.session.get_shm_provider() {
                        ShmProviderState::Ready(provider) => return Some(provider),
                        ShmProviderState::Initializing(_) => {
                            // Poll instead of calling `.wait()` on `Initializing`: Zenoh 1.10's
                            // `LazyShmProvider` uses a single-consumer flume channel, so receiving
                            // here would steal the ready notification from `try_get_provider()`.
                            if std::time::Instant::now() >= deadline {
                                return None;
                            }
                            std::thread::sleep(Duration::from_millis(2));
                        }
                        ShmProviderState::Disabled => {
                            let pool = self.shm_pool_bytes.max(SHM_MIN_PAYLOAD_BYTES);
                            return ShmProviderBuilder::default_backend(pool)
                                .wait()
                                .ok()
                                .map(Arc::new);
                        }
                        ShmProviderState::Error => return None,
                    }
                }
            })
            .as_ref()
    }

    /// Allocate a Zenoh SHM buffer via the session's shared `ShmProvider` so producers
    /// (LiDAR/camera) can write payload bytes directly into shared memory with zero extra `memcpy`.
    /// Returns `Ok(true)` when published via explicit SHM, or `Ok(false)` on heap fallback.
    pub fn publish_in_place<F>(
        &self,
        len: usize,
        source_ts_ns: u64,
        writer: F,
    ) -> Result<bool, String>
    where
        F: FnOnce(&mut [u8]),
    {
        if self.shm_enabled && len >= SHM_MIN_PAYLOAD_BYTES {
            if let Some(prov) = self.shared_shm_provider() {
                if let Ok(mut buf) = prov.alloc(len).with_policy::<GarbageCollect>().wait() {
                    writer(buf.as_mut());
                    self.put_zbytes(ZBytes::from(buf), source_ts_ns)?;
                    return Ok(true);
                }
            }
        }
        let mut heap = vec![0u8; len];
        writer(&mut heap);
        self.put_zbytes(ZBytes::from(heap), source_ts_ns)?;
        Ok(false)
    }

    fn put_zbytes(&self, payload: ZBytes, source_ts_ns: u64) -> Result<(), String> {
        let Some(inner) = &self.inner else {
            return Err("publisher closed".into());
        };
        match inner {
            PublisherKind::Plain(p) => {
                let mut builder = p.put(payload);
                if source_ts_ns > 0 {
                    builder = builder.attachment(source_ts_ns.to_le_bytes());
                }
                builder.wait().map_err(|e| format!("zenoh put failed: {e}"))
            }
            PublisherKind::Advanced(p) => {
                let mut builder = p.put(payload);
                if source_ts_ns > 0 {
                    builder = builder.attachment(source_ts_ns.to_le_bytes());
                }
                builder
                    .wait()
                    .map_err(|e| format!("zenoh advanced put failed: {e}"))
            }
        }
    }

    pub fn matched_subscribers(&self) -> u32 {
        self.matched_subs.load(Ordering::Relaxed)
    }
}

#[allow(dead_code)]
enum SubscriberKind {
    Plain(Subscriber<()>),
    Advanced(AdvancedSubscriber<()>),
}

pub struct BusSubscriber {
    inner: Option<SubscriberKind>,
    queue: Arc<(Mutex<VecDeque<ReceivedSample>>, Condvar)>,
    liveliness_token: Option<LivelinessToken>,
    liveliness_sub: Option<Subscriber<()>>,
    matched_pubs: Arc<AtomicU32>,
}

impl Drop for BusSubscriber {
    fn drop(&mut self) {
        if let Some(token) = self.liveliness_token.take() {
            let _ = token.undeclare().wait();
        }
        if let Some(sub) = self.liveliness_sub.take() {
            let _ = sub.undeclare().wait();
        }
        if let Some(kind) = self.inner.take() {
            match kind {
                SubscriberKind::Plain(s) => {
                    let _ = s.undeclare().wait();
                }
                SubscriberKind::Advanced(s) => {
                    let _ = s.undeclare().wait();
                }
            }
        }
    }
}

impl BusSubscriber {
    pub fn take(&self) -> Option<ReceivedSample> {
        let (lock, _) = &*self.queue;
        lock.lock().ok()?.pop_front()
    }

    pub fn wait_take(&self, timeout: Duration) -> Option<ReceivedSample> {
        let (lock, cvar) = &*self.queue;
        let guard = lock.lock().ok()?;
        let (mut guard, _) = cvar
            .wait_timeout_while(guard, timeout, |q| q.is_empty())
            .ok()?;
        guard.pop_front()
    }

    pub fn pending(&self) -> usize {
        let (lock, _) = &*self.queue;
        lock.lock().map(|g| g.len()).unwrap_or(0)
    }

    pub fn matched_publishers(&self) -> u32 {
        self.matched_pubs.load(Ordering::Relaxed)
    }
}

pub struct BusQueryable {
    _inner: Queryable<()>,
}

pub struct BusLivelinessToken {
    token: Option<LivelinessToken>,
}

impl Drop for BusLivelinessToken {
    fn drop(&mut self) {
        if let Some(token) = self.token.take() {
            let _ = token.undeclare().wait();
        }
    }
}

pub struct TypedPublisher<T: CdrEncode> {
    inner: BusPublisher,
    _marker: PhantomData<T>,
}

impl<T: CdrEncode> TypedPublisher<T> {
    pub fn publish(&self, msg: &T) -> Result<(), String> {
        self.inner.publish_bytes(&msg.encode_cdr())
    }

    pub fn matched_subscribers(&self) -> u32 {
        self.inner.matched_subscribers()
    }
}

pub struct TypedSubscriber<T: CdrDecode> {
    inner: BusSubscriber,
    _marker: PhantomData<T>,
}

impl<T: CdrDecode> TypedSubscriber<T> {
    pub fn take(&self) -> Result<Option<(T, u64)>, String> {
        let Some(sample) = self.inner.take() else {
            return Ok(None);
        };
        let msg = T::decode_cdr(&sample.payload).map_err(|e| e.0)?;
        Ok(Some((msg, sample.recv_ns)))
    }

    pub fn wait_take(&self, timeout: Duration) -> Result<Option<(T, u64)>, String> {
        let Some(sample) = self.inner.wait_take(timeout) else {
            return Ok(None);
        };
        let msg = T::decode_cdr(&sample.payload).map_err(|e| e.0)?;
        Ok(Some((msg, sample.recv_ns)))
    }

    pub fn matched_publishers(&self) -> u32 {
        self.inner.matched_publishers()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shm_pool_scales_with_memlock_limit() {
        assert_eq!(shm_pool_for_memlock(Some(64 * 1024)), None);
        assert_eq!(shm_pool_for_memlock(Some(4 * 1024 * 1024)), None);
        assert_eq!(shm_pool_for_memlock(Some(8 * 1024 * 1024)), Some(1024 * 1024));
        assert_eq!(shm_pool_for_memlock(Some(32 * 1024 * 1024)), Some(2 * 1024 * 1024));
        assert_eq!(
            shm_pool_for_memlock(Some(64 * 1024 * 1024)),
            Some(SHM_DEFAULT_POOL_BYTES)
        );
        assert_eq!(
            shm_pool_for_memlock(Some(u64::MAX)),
            Some(SHM_DEFAULT_POOL_BYTES)
        );
        assert_eq!(shm_pool_for_memlock(None), Some(SHM_DEFAULT_POOL_BYTES));
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn parses_proc_limits_memlock() {
        let sample = "\
Limit                     Soft Limit           Hard Limit           Units
Max locked memory         67108864             67108864             bytes
";
        assert_eq!(parse_linux_memlock_limit(sample), Some(67_108_864));

        let unlim = "Max locked memory         unlimited            unlimited            bytes\n";
        assert_eq!(parse_linux_memlock_limit(unlim), Some(u64::MAX));
    }
}
