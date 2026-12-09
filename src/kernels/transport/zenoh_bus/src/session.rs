//! Core Zenoh 1.x session, SHM zero-copy publisher, ring-buffered subscriber,
//! TRANSIENT_LOCAL late-joiner cache, liveliness peer tracking, and Queryable/Get RPC.

use std::borrow::Cow;
use std::collections::{HashSet, VecDeque};
use std::fs::{File, OpenOptions, TryLockError};
use std::marker::PhantomData;
use std::net::{SocketAddr, TcpListener, TcpStream};
#[cfg(unix)]
use std::os::unix::net::UnixStream;
#[cfg(unix)]
use std::path::Path;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use zenoh::bytes::{Encoding, ZBytes};
use zenoh::liveliness::LivelinessToken;
use zenoh::pubsub::{Publisher, Subscriber};
use zenoh::query::{Querier, Queryable};
use zenoh::sample::SampleKind;
use zenoh::shm::{
    Defragment, GarbageCollect, PosixShmProviderBackend, ShmProvider, ShmProviderBuilder,
    ShmProviderState, ZShmMut,
};
use zenoh::{Config, Session, Wait};
use zenoh_ext::{
    AdvancedPublisher, AdvancedPublisherBuilderExt, AdvancedSubscriber,
    AdvancedSubscriberBuilderExt, CacheConfig, HistoryConfig, MissDetectionConfig, RecoveryConfig,
};

use crate::cdr::{CdrDecode, CdrEncode, CdrWriter};
use crate::qos::{QosProfile, QosSpec};

// Zenoh 1.10's POSIX SHM backend mlocks every created and attached segment on Unix
// (~pool + 1.25 MiB metadata per SHM-producing peer). Keep 4 MiB under Linux's default
// 64 MiB RLIMIT_MEMLOCK so up to 12 local peers coexist cleanly, and scale up to
// Zenoh 1.10's 16 MiB default when memlock is ample (>= 256 MiB / unlimited / non-Linux).
const SHM_DEFAULT_POOL_BYTES: usize = 4 * 1024 * 1024;
const SHM_LARGE_POOL_BYTES: usize = 16 * 1024 * 1024;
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
        Some(limit) if limit < 256 * 1024 * 1024 => Some(SHM_DEFAULT_POOL_BYTES),
        _ => Some(SHM_LARGE_POOL_BYTES),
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
    let memlock: Option<u64> = None;

    if let Ok(raw) = std::env::var("LINGTU_ZENOH_SHM_POOL_MB") {
        if let Ok(mb) = raw.trim().parse::<usize>() {
            let mut bytes = mb.clamp(1, 512) * 1024 * 1024;
            if let Some(limit) = memlock {
                if limit < SHM_MIN_MEMLOCK_BYTES {
                    return None;
                }
                if limit < u64::MAX {
                    bytes = bytes.min((limit / 4) as usize).max(SHM_MIN_PAYLOAD_BYTES);
                }
            }
            return Some(bytes);
        }
    }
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

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PublisherStats {
    pub published: u64,
    pub shm_published: u64,
    pub heap_fallback: u64,
    pub shm_alloc_failed: u64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SubscriberStats {
    pub received: u64,
    pub dropped: u64,
    pub shm_received: u64,
    pub net_received: u64,
    pub last_latency_ns: u64,
}

#[derive(Default)]
struct PubCounters {
    published: AtomicU64,
    shm_published: AtomicU64,
    heap_fallback: AtomicU64,
    shm_alloc_failed: AtomicU64,
}

impl PubCounters {
    fn snapshot(&self) -> PublisherStats {
        PublisherStats {
            published: self.published.load(Ordering::Relaxed),
            shm_published: self.shm_published.load(Ordering::Relaxed),
            heap_fallback: self.heap_fallback.load(Ordering::Relaxed),
            shm_alloc_failed: self.shm_alloc_failed.load(Ordering::Relaxed),
        }
    }
}

#[derive(Default)]
struct SubCounters {
    received: AtomicU64,
    dropped: AtomicU64,
    shm_received: AtomicU64,
    net_received: AtomicU64,
    last_latency_ns: AtomicU64,
}

impl SubCounters {
    fn snapshot(&self) -> SubscriberStats {
        SubscriberStats {
            received: self.received.load(Ordering::Relaxed),
            dropped: self.dropped.load(Ordering::Relaxed),
            shm_received: self.shm_received.load(Ordering::Relaxed),
            net_received: self.net_received.load(Ordering::Relaxed),
            last_latency_ns: self.last_latency_ns.load(Ordering::Relaxed),
        }
    }
}

#[derive(Debug, Clone)]
pub struct ReceivedSample {
    zbytes: ZBytes,
    pub recv_ns: u64,
    pub source_ns: u64,
    pub is_shm: bool,
}

impl ReceivedSample {
    #[inline]
    pub fn as_bytes(&self) -> Cow<'_, [u8]> {
        self.zbytes.to_bytes()
    }

    #[inline]
    pub fn into_vec(self) -> Vec<u8> {
        self.zbytes.to_bytes().into_owned()
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.zbytes.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.zbytes.is_empty()
    }

    #[inline]
    pub fn is_shm(&self) -> bool {
        self.is_shm
    }

    #[inline]
    pub fn zbytes(&self) -> &ZBytes {
        &self.zbytes
    }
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LocalTransport {
    #[cfg(unix)]
    UnixSock,
    Tcp,
}

fn resolve_local_transport() -> LocalTransport {
    if let Ok(raw) = std::env::var("LINGTU_ZENOH_LOCAL_TRANSPORT") {
        let trimmed = raw.trim();
        if trimmed.eq_ignore_ascii_case("tcp") {
            return LocalTransport::Tcp;
        }
        if trimmed.eq_ignore_ascii_case("unix") || trimmed.eq_ignore_ascii_case("unixsock") {
            #[cfg(unix)]
            return LocalTransport::UnixSock;
        }
    }
    #[cfg(unix)]
    {
        LocalTransport::UnixSock
    }
    #[cfg(not(unix))]
    {
        LocalTransport::Tcp
    }
}

struct LocalSeedLease {
    domain_id: i32,
    slot: u16,
    #[cfg(unix)]
    sock_path: Option<PathBuf>,
    _lock_file: File,
}

impl Drop for LocalSeedLease {
    fn drop(&mut self) {
        #[cfg(unix)]
        if let Some(ref sock_path) = self.sock_path {
            let _ = std::fs::remove_file(sock_path);
        }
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

#[cfg(unix)]
fn unix_seed_sock_path(lock_dir: &Path, domain_id: i32, slot: u16) -> PathBuf {
    lock_dir.join(format!("d{domain_id}_s{slot}.sock"))
}

#[cfg(unix)]
fn unix_socket_accepting(path: &Path) -> bool {
    UnixStream::connect(path).is_ok()
}

// Claims one exclusive Unix domain socket seed slot via `d{domain}_s{slot}.seed.lock`,
// kept distinct from `{sock_path}.lock` used internally by `zenoh-link-unixsock_stream`.
#[cfg(unix)]
fn claim_local_unix_seed_ring(
    domain_id: i32,
    start_slot: u16,
) -> (Option<(PathBuf, LocalSeedLease)>, Vec<PathBuf>, usize) {
    let lock_dir = local_seed_lock_dir();
    let mut claimed: Option<(PathBuf, LocalSeedLease)> = None;
    let mut claimed_slot: Option<u16> = None;
    let mut bound_peers = Vec::new();

    for offset in 0..LOCAL_SEED_SLOTS {
        let slot = (start_slot + offset) % LOCAL_SEED_SLOTS;
        let sock_path = unix_seed_sock_path(&lock_dir, domain_id, slot);

        let already_in_proc = local_claimed_slots()
            .lock()
            .map(|g| g.contains(&(domain_id, slot)))
            .unwrap_or(false);
        if already_in_proc {
            bound_peers.push(sock_path);
            continue;
        }

        let lock_path = lock_dir.join(format!("d{domain_id}_s{slot}.seed.lock"));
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
                        let _ = std::fs::remove_file(&sock_path);
                        if let Ok(mut g) = local_claimed_slots().lock() {
                            g.insert((domain_id, slot));
                        }
                        claimed_slot = Some(slot);
                        claimed = Some((
                            sock_path.clone(),
                            LocalSeedLease {
                                domain_id,
                                slot,
                                sock_path: Some(sock_path),
                                _lock_file: f,
                            },
                        ));
                    }
                }
                Err(TryLockError::WouldBlock) => bound_peers.push(sock_path),
                Err(TryLockError::Error(_)) => {
                    if unix_socket_accepting(&sock_path) {
                        bound_peers.push(sock_path);
                    }
                }
            },
            Err(_) => {
                if unix_socket_accepting(&sock_path) {
                    bound_peers.push(sock_path);
                }
            }
        }
    }

    let listen_path = claimed.as_ref().map(|(p, _)| p.clone());
    let expected_peers = bound_peers.len();
    let lower_end = claimed_slot.unwrap_or(LOCAL_SEED_SLOTS);
    let mut connect_peers: Vec<PathBuf> = (0..lower_end)
        .map(|s| unix_seed_sock_path(&lock_dir, domain_id, s))
        .collect();
    for path in bound_peers {
        if listen_path.as_ref() != Some(&path) && !connect_peers.contains(&path) {
            connect_peers.push(path);
        }
    }
    (claimed, connect_peers, expected_peers)
}

fn port_accepting_tcp(port: u16) -> bool {
    let addr = SocketAddr::from(([127, 0, 0, 1], port));
    TcpStream::connect_timeout(&addr, Duration::from_millis(5)).is_ok()
}

// Claims one exclusive local TCP seed slot via an OS file lock held for the lifetime of
// BusSession. On Windows, Zenoh binds TCP listeners with SO_REUSEADDR, which otherwise
// lets concurrently starting processes bind the same loopback port and isolate publishers.
fn claim_local_tcp_seed_ring(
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
                                    #[cfg(unix)]
                                    sock_path: None,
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

        // Default local peer mesh over unixsock-stream (Unix) or 127.0.0.1 TCP (Windows)
        // per-domain seed slots so services discover deterministically without UDP multicast.
        // Optional LINGTU_ZENOH_EXTRA_LISTEN appends LAN locators (e.g. udp/0.0.0.0:17447)
        // to the same session without detaching it from the local seed mesh.
        let extra_listen = Self::parse_endpoint_csv(
            std::env::var("LINGTU_ZENOH_EXTRA_LISTEN")
                .ok()
                .as_deref()
                .unwrap_or(""),
        );
        let transport = resolve_local_transport();
        let _guard = LOCAL_OPEN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let mut last_err = String::new();
        for attempt in 0..LOCAL_SEED_SLOTS {
            let mut config = Self::default_config(shm_pool)?;
            let (seed_lease, expected_peers) = match transport {
                #[cfg(unix)]
                LocalTransport::UnixSock => {
                    let (claimed, connect_peers, expected) =
                        claim_local_unix_seed_ring(domain_id, attempt);
                    let (listen_path, seed_lease) = match claimed {
                        Some((path, lease)) => (Some(path), Some(lease)),
                        None => (None, None),
                    };
                    let mut listen_endpoints: Vec<String> = Vec::new();
                    if let Some(ref path) = listen_path {
                        listen_endpoints.push(format!("unixsock-stream/{}", path.display()));
                    }
                    listen_endpoints.extend(extra_listen.iter().cloned());
                    if !listen_endpoints.is_empty() {
                        Self::insert_endpoint_list(
                            &mut config,
                            "listen/endpoints",
                            &listen_endpoints,
                            "local unix listen endpoint",
                        )?;
                    }
                    if !connect_peers.is_empty() {
                        let peers_csv = connect_peers
                            .iter()
                            .map(|p| format!("\"unixsock-stream/{}\"", p.display()))
                            .collect::<Vec<_>>()
                            .join(",");
                        let connect_arr = format!("[{peers_csv}]");
                        config
                            .insert_json5("connect/endpoints", &connect_arr)
                            .map_err(|e| format!("invalid local unix connect endpoints: {e}"))?;
                    }
                    (seed_lease, expected)
                }
                _ => {
                    let (claimed, connect_peers, expected) =
                        claim_local_tcp_seed_ring(domain_id, attempt);
                    let (listen_port, seed_lease) = match claimed {
                        Some((port, lease)) => (Some(port), Some(lease)),
                        None => (None, None),
                    };
                    let mut listen_endpoints =
                        vec![format!("tcp/127.0.0.1:{}", listen_port.unwrap_or(0))];
                    listen_endpoints.extend(extra_listen.iter().cloned());
                    Self::insert_endpoint_list(
                        &mut config,
                        "listen/endpoints",
                        &listen_endpoints,
                        "local listen endpoint",
                    )?;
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
                    (seed_lease, expected)
                }
            };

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

    /// Opens a direct remote peer session to explicit Zenoh locators (e.g.
    /// `udp/192.168.66.13:17447`) without joining the local seed ring, SHM, or
    /// gossip mesh. Suitable for off-robot operator clients over Wi-Fi/LAN.
    pub fn open_remote(domain_id: i32, connect_endpoints: &[String]) -> Result<Self, String> {
        let cleaned: Vec<String> = connect_endpoints
            .iter()
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .collect();
        if cleaned.is_empty() {
            return Err("open_remote requires at least one connect endpoint".into());
        }
        let mut config = Self::default_config(None)?;
        let _ = config.insert_json5("scouting/gossip/enabled", "false");
        config
            .insert_json5("listen/endpoints", "[]")
            .map_err(|e| format!("invalid remote listen endpoints: {e}"))?;
        Self::insert_endpoint_list(
            &mut config,
            "connect/endpoints",
            &cleaned,
            "remote connect endpoints",
        )?;
        let session = zenoh::open(config)
            .wait()
            .map_err(|e| format!("zenoh::open(remote) failed: {e}"))?;
        Ok(Self {
            domain_id,
            session,
            shm_enabled: false,
            shm_pool_bytes: 0,
            shm_provider: Arc::new(OnceLock::new()),
            _seed_lease: None,
        })
    }

    fn parse_endpoint_csv(endpoints: &str) -> Vec<String> {
        endpoints
            .split(',')
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .collect()
    }

    fn insert_endpoint_list(
        config: &mut Config,
        key: &str,
        endpoints: &[String],
        label: &str,
    ) -> Result<(), String> {
        let list: Vec<String> = endpoints
            .iter()
            .map(|s| {
                let escaped = s.replace('\\', "\\\\").replace('"', "\\\"");
                format!("\"{escaped}\"")
            })
            .collect();
        if !list.is_empty() {
            let arr = format!("[{}]", list.join(","));
            config
                .insert_json5(key, &arr)
                .map_err(|e| format!("invalid {label}: {e}"))?;
        }
        Ok(())
    }

    fn apply_endpoint_csv(
        config: &mut Config,
        key: &str,
        endpoints: &str,
        env_name: &str,
    ) -> Result<(), String> {
        let parsed = Self::parse_endpoint_csv(endpoints);
        Self::insert_endpoint_list(config, key, &parsed, env_name)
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
            let _ = cfg.insert_json5(
                "transport/shared_memory/transport_optimization/messages",
                "[\"put\",\"reply\"]",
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
        let express = matches!(
            spec.priority,
            zenoh::qos::Priority::RealTime | zenoh::qos::Priority::InteractiveHigh
        ) || spec.prefer_shm;

        let inner = if spec.transient_local {
            let adv = self
                .session
                .declare_publisher(key.clone())
                .encoding(Encoding::APPLICATION_CDR)
                .congestion_control(spec.congestion)
                .priority(spec.priority)
                .express(express)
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
                .express(express)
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

        let has_matched_sub = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&has_matched_sub);
        let listener = match &inner {
            PublisherKind::Plain(p) => p.matching_listener(),
            PublisherKind::Advanced(p) => p.matching_listener(),
        };
        listener
            .callback(move |status| {
                flag.store(status.matching(), Ordering::Relaxed);
            })
            .background()
            .wait()
            .map_err(|e| format!("matching_listener({key}) failed: {e}"))?;

        Ok(BusPublisher {
            inner: Some(inner),
            _spec: spec,
            liveliness_token: Some(liveliness_token),
            has_matched_sub,
            counters: PubCounters::default(),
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
        let queue = Arc::new((
            Mutex::new(VecDeque::<ReceivedSample>::with_capacity(spec.history.min(64))),
            Condvar::new(),
        ));
        let counters = Arc::new(SubCounters::default());
        let max_len = spec.history;

        let q_cb = Arc::clone(&queue);
        let c_cb = Arc::clone(&counters);
        let push_sample = move |sample: zenoh::sample::Sample| {
            let zbytes = sample.payload().clone();
            let is_shm = zbytes.as_shm().is_some();
            let recv_ns = now_unix_ns();
            let mut explicit_source_ns = 0u64;
            if let Some(att) = sample.attachment() {
                let raw = att.to_bytes();
                if raw.len() == 8 {
                    if let Ok(arr) = raw[..8].try_into() {
                        explicit_source_ns = u64::from_le_bytes(arr);
                    }
                }
            }
            let source_ns = if explicit_source_ns > 0 {
                explicit_source_ns
            } else {
                recv_ns
            };
            c_cb.received.fetch_add(1, Ordering::Relaxed);
            if is_shm {
                c_cb.shm_received.fetch_add(1, Ordering::Relaxed);
            } else {
                c_cb.net_received.fetch_add(1, Ordering::Relaxed);
            }
            if explicit_source_ns > 0 && recv_ns >= explicit_source_ns {
                c_cb.last_latency_ns
                    .store(recv_ns - explicit_source_ns, Ordering::Relaxed);
            }
            let (lock, cvar) = &*q_cb;
            if let Ok(mut guard) = lock.lock() {
                while guard.len() >= max_len {
                    guard.pop_front();
                    c_cb.dropped.fetch_add(1, Ordering::Relaxed);
                }
                guard.push_back(ReceivedSample {
                    zbytes,
                    recv_ns,
                    source_ns,
                    is_shm,
                });
                cvar.notify_one();
            }
        };

        let inner = if spec.transient_local {
            let adv = self
                .session
                .declare_subscriber(key.as_str())
                .history(HistoryConfig::default().detect_late_publishers())
                .recovery(
                    RecoveryConfig::default()
                        .heartbeat()
                        .retention_period(Duration::from_secs(300)),
                )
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
            liveliness_sub: Some(liveliness_sub),
            matched_pubs,
            counters,
        })
    }

    pub fn declare_typed_publisher<T: CdrEncode>(
        &self,
        wire_key: &str,
        qos: QosProfile,
    ) -> Result<TypedPublisher<T>, String> {
        Ok(TypedPublisher {
            inner: self.declare_publisher(wire_key, qos)?,
            last_encoded_len: AtomicUsize::new(0),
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
        let drain = Arc::new((
            Mutex::new(QueryableDrainState {
                closed: false,
                inflight: 0,
            }),
            Condvar::new(),
        ));
        let drain_cb = Arc::clone(&drain);
        let q = self
            .session
            .declare_queryable(key.as_str())
            .callback(move |query| {
                let Some(_inflight_guard) = QueryableInflightGuard::enter(&drain_cb) else {
                    let _ = query.reply_err("queryable closed").wait();
                    return;
                };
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
        Ok(BusQueryable {
            inner: Some(q),
            drain,
        })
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

    pub fn declare_querier(&self, wire_key: &str, timeout_ms: u64) -> Result<BusQuerier, String> {
        let key = scoped_key(self.domain_id, wire_key);
        let timeout = Duration::from_millis(timeout_ms.max(1));
        let querier = self
            .session
            .declare_querier(key.clone())
            .priority(zenoh::qos::Priority::InteractiveHigh)
            .congestion_control(zenoh::qos::CongestionControl::Block)
            .express(true)
            .timeout(timeout)
            .wait()
            .map_err(|e| format!("declare_querier({key}) failed: {e}"))?;
        let has_matched_queryable = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&has_matched_queryable);
        querier
            .matching_listener()
            .callback(move |status| {
                flag.store(status.matching(), Ordering::Relaxed);
            })
            .background()
            .wait()
            .map_err(|e| format!("querier matching_listener({key}) failed: {e}"))?;
        Ok(BusQuerier {
            inner: Some(querier),
            key,
            timeout,
            has_matched_queryable,
        })
    }

    pub fn connectivity(&self) -> ConnectivityInfo {
        let info = self.session.info();
        let zid = info.zid().wait().to_string();
        let mut transport_count = 0usize;
        let mut shm_zids = HashSet::new();
        for transport in info.transports().wait() {
            transport_count += 1;
            if transport.is_shm() {
                shm_zids.insert(transport.zid().to_string());
            }
        }
        let links = info
            .links()
            .wait()
            .map(|link| {
                let peer_zid = link.zid().to_string();
                let is_shm = shm_zids.contains(&peer_zid);
                LinkInfo {
                    peer_zid,
                    src: link.src().to_string(),
                    dst: link.dst().to_string(),
                    mtu: link.mtu(),
                    is_shm,
                }
            })
            .collect();
        ConnectivityInfo {
            zid,
            shm_enabled: self.shm_enabled,
            shm_pool_bytes: self.shm_pool_bytes,
            transport_count,
            shm_transport_count: shm_zids.len(),
            links,
        }
    }
}

impl Drop for BusSession {
    fn drop(&mut self) {
        let _ = self.session.close().wait();
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LinkInfo {
    pub peer_zid: String,
    pub src: String,
    pub dst: String,
    pub mtu: u16,
    pub is_shm: bool,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ConnectivityInfo {
    pub zid: String,
    pub shm_enabled: bool,
    pub shm_pool_bytes: usize,
    pub transport_count: usize,
    pub shm_transport_count: usize,
    pub links: Vec<LinkInfo>,
}

enum PublisherKind {
    Plain(Publisher<'static>),
    Advanced(AdvancedPublisher<'static>),
}

pub struct BusPublisher {
    inner: Option<PublisherKind>,
    _spec: QosSpec,
    liveliness_token: Option<LivelinessToken>,
    has_matched_sub: Arc<AtomicBool>,
    counters: PubCounters,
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
        self.put_zbytes(ZBytes::from(data), source_ts_ns)?;
        self.counters.published.fetch_add(1, Ordering::Relaxed);
        self.counters.heap_fallback.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    pub fn publish_owned(&self, data: Vec<u8>, source_ts_ns: u64) -> Result<(), String> {
        self.put_zbytes(ZBytes::from(data), source_ts_ns)?;
        self.counters.published.fetch_add(1, Ordering::Relaxed);
        self.counters.heap_fallback.fetch_add(1, Ordering::Relaxed);
        Ok(())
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

    pub fn alloc_shm(&self, len: usize) -> Option<ZShmMut> {
        if !self.shm_enabled || len < SHM_MIN_PAYLOAD_BYTES {
            return None;
        }
        let Some(prov) = self.shared_shm_provider() else {
            self.counters.shm_alloc_failed.fetch_add(1, Ordering::Relaxed);
            return None;
        };
        match prov
            .alloc(len)
            .with_policy::<Defragment<GarbageCollect>>()
            .wait()
        {
            Ok(buf) => Some(buf),
            Err(_) => {
                self.counters.shm_alloc_failed.fetch_add(1, Ordering::Relaxed);
                None
            }
        }
    }

    pub fn publish_shm(&self, buf: ZShmMut, source_ts_ns: u64) -> Result<(), String> {
        self.put_zbytes(ZBytes::from(buf), source_ts_ns)?;
        self.counters.published.fetch_add(1, Ordering::Relaxed);
        self.counters.shm_published.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    /// Allocate a Zenoh SHM buffer via the session's shared `ShmProvider` so producers
    /// (LiDAR/camera/XCDR1) can write payload bytes directly into shared memory with zero extra `memcpy`.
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
        if let Some(mut buf) = self.alloc_shm(len) {
            writer(&mut buf);
            self.publish_shm(buf, source_ts_ns)?;
            return Ok(true);
        }
        let mut heap = vec![0u8; len];
        writer(&mut heap);
        self.publish_owned(heap, source_ts_ns)?;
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

    pub fn has_matching_subscribers(&self) -> bool {
        self.has_matched_sub.load(Ordering::Relaxed)
    }

    pub fn matched_subscribers(&self) -> u32 {
        u32::from(self.has_matching_subscribers())
    }

    pub fn stats(&self) -> PublisherStats {
        self.counters.snapshot()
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
    liveliness_sub: Option<Subscriber<()>>,
    matched_pubs: Arc<AtomicU32>,
    counters: Arc<SubCounters>,
}

impl Drop for BusSubscriber {
    fn drop(&mut self) {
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

    /// Drain queued samples under one lock and return `(newest, drained_count)`,
    /// discarding stale intermediates without cloning or decoding them.
    pub fn take_latest(&self) -> Option<(ReceivedSample, usize)> {
        let (lock, _) = &*self.queue;
        let mut guard = lock.lock().ok()?;
        let count = guard.len();
        if count == 0 {
            return None;
        }
        let newest = guard.pop_back()?;
        guard.clear();
        Some((newest, count))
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

    pub fn stats(&self) -> SubscriberStats {
        self.counters.snapshot()
    }
}

struct QueryableDrainState {
    closed: bool,
    inflight: usize,
}

struct QueryableInflightGuard {
    drain: Arc<(Mutex<QueryableDrainState>, Condvar)>,
}

impl QueryableInflightGuard {
    fn enter(drain: &Arc<(Mutex<QueryableDrainState>, Condvar)>) -> Option<Self> {
        let (lock, _) = &**drain;
        let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
        if guard.closed {
            return None;
        }
        guard.inflight += 1;
        drop(guard);
        Some(Self {
            drain: Arc::clone(drain),
        })
    }
}

impl Drop for QueryableInflightGuard {
    fn drop(&mut self) {
        let (lock, cvar) = &*self.drain;
        let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
        guard.inflight = guard.inflight.saturating_sub(1);
        if guard.inflight == 0 {
            cvar.notify_all();
        }
    }
}

pub struct BusQueryable {
    inner: Option<Queryable<()>>,
    drain: Arc<(Mutex<QueryableDrainState>, Condvar)>,
}

impl Drop for BusQueryable {
    fn drop(&mut self) {
        {
            let (lock, _) = &*self.drain;
            let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
            guard.closed = true;
        }
        if let Some(q) = self.inner.take() {
            let _ = q.undeclare().wait();
        }
        // Wait for any already-dispatched FFI callback to return before Python drops its trampoline.
        let (lock, cvar) = &*self.drain;
        let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
        while guard.inflight > 0 {
            guard = cvar.wait(guard).unwrap_or_else(|e| e.into_inner());
        }
    }
}

pub struct BusQuerier {
    inner: Option<Querier<'static>>,
    key: String,
    timeout: Duration,
    has_matched_queryable: Arc<AtomicBool>,
}

impl Drop for BusQuerier {
    fn drop(&mut self) {
        if let Some(q) = self.inner.take() {
            let _ = q.undeclare().wait();
        }
    }
}

impl BusQuerier {
    pub fn has_matching_queryables(&self) -> bool {
        self.has_matched_queryable.load(Ordering::Relaxed)
    }

    pub fn get(&self, payload: &[u8]) -> Result<Option<Vec<u8>>, String> {
        let Some(querier) = &self.inner else {
            return Err("querier closed".into());
        };
        let retry_until =
            std::time::Instant::now() + self.timeout.min(Duration::from_millis(1500));
        loop {
            let attempt_start = std::time::Instant::now();
            let mut builder = querier.get();
            if !payload.is_empty() {
                builder = builder.payload(payload);
            }
            let replies = builder
                .wait()
                .map_err(|e| format!("zenoh querier get({}) failed: {e}", self.key))?;

            if let Ok(reply) = replies.recv() {
                match reply.result() {
                    Ok(sample) => return Ok(Some(sample.payload().to_bytes().into_owned())),
                    Err(err) => {
                        let text = err.payload().try_to_string().unwrap_or_default();
                        return Err(format!("queryable error on {}: {text}", self.key));
                    }
                }
            }
            if attempt_start.elapsed() < Duration::from_millis(80)
                && std::time::Instant::now() < retry_until
            {
                std::thread::sleep(Duration::from_millis(40));
                continue;
            }
            return Ok(None);
        }
    }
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
    /// Last encoded payload size used to skip the pre-count pass on small (< SHM threshold)
    /// high-rate topics (`Odometry`, `Imu`, `TFMessage`, `FinalVelocityCommand`).
    last_encoded_len: AtomicUsize,
    _marker: PhantomData<T>,
}

impl<T: CdrEncode> TypedPublisher<T> {
    pub fn publish(&self, msg: &T) -> Result<(), String> {
        self.publish_with_timestamp(msg, 0)
    }

    pub fn publish_with_timestamp(&self, msg: &T, source_ts_ns: u64) -> Result<(), String> {
        let prev_len = self.last_encoded_len.load(Ordering::Relaxed);
        let use_single_pass =
            !self.inner.shm_enabled || (prev_len > 0 && prev_len < SHM_MIN_PAYLOAD_BYTES);
        if use_single_pass {
            let cap = if prev_len > 0 {
                prev_len.saturating_add(64)
            } else {
                256
            };
            let mut w = CdrWriter::with_capacity(cap);
            msg.encode_cdr_into(&mut w);
            let encoded = w.finish();
            self.last_encoded_len.store(encoded.len(), Ordering::Relaxed);
            return self.inner.publish_owned(encoded, source_ts_ns);
        }

        let len = msg.encoded_cdr_len();
        self.last_encoded_len.store(len, Ordering::Relaxed);
        if len >= SHM_MIN_PAYLOAD_BYTES {
            self.inner
                .publish_in_place(len, source_ts_ns, |slot| {
                    let _ = msg.encode_cdr_into_slice(slot);
                })
                .map(|_| ())
        } else {
            let mut w = CdrWriter::with_capacity(len);
            msg.encode_cdr_into(&mut w);
            self.inner.publish_owned(w.finish(), source_ts_ns)
        }
    }

    pub fn has_matching_subscribers(&self) -> bool {
        self.inner.has_matching_subscribers()
    }

    pub fn matched_subscribers(&self) -> u32 {
        self.inner.matched_subscribers()
    }

    pub fn raw(&self) -> &BusPublisher {
        &self.inner
    }

    pub fn stats(&self) -> PublisherStats {
        self.inner.stats()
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
        let bytes = sample.as_bytes();
        let msg = T::decode_cdr(&bytes).map_err(|e| e.0)?;
        Ok(Some((msg, sample.recv_ns)))
    }

    /// Drain all queued samples, decoding only the newest sample once, and
    /// returning `(msg, recv_ns, drained_count)`.
    pub fn take_latest(&self) -> Result<Option<(T, u64, usize)>, String> {
        let Some((sample, drained)) = self.inner.take_latest() else {
            return Ok(None);
        };
        let bytes = sample.as_bytes();
        let msg = T::decode_cdr(&bytes).map_err(|e| e.0)?;
        Ok(Some((msg, sample.recv_ns, drained)))
    }

    pub fn wait_take(&self, timeout: Duration) -> Result<Option<(T, u64)>, String> {
        let Some(sample) = self.inner.wait_take(timeout) else {
            return Ok(None);
        };
        let bytes = sample.as_bytes();
        let msg = T::decode_cdr(&bytes).map_err(|e| e.0)?;
        Ok(Some((msg, sample.recv_ns)))
    }

    pub fn matched_publishers(&self) -> u32 {
        self.inner.matched_publishers()
    }

    pub fn stats(&self) -> SubscriberStats {
        self.inner.stats()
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
            shm_pool_for_memlock(Some(256 * 1024 * 1024)),
            Some(SHM_LARGE_POOL_BYTES)
        );
        assert_eq!(
            shm_pool_for_memlock(Some(u64::MAX)),
            Some(SHM_LARGE_POOL_BYTES)
        );
        assert_eq!(shm_pool_for_memlock(None), Some(SHM_LARGE_POOL_BYTES));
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

    // Verifies a local seed-ring session with extra UDP listener exchanges both Reliable
    // control messages and BestEffort RealTime samples with a direct remote peer and
    // accepts a fresh client reconnect on the same UDP port.
    #[test]
    fn remote_udp_peer_roundtrip_and_reconnect() {
        let probe = std::net::UdpSocket::bind("127.0.0.1:0").expect("bind ephemeral udp port");
        let port = probe.local_addr().expect("udp local addr").port();
        drop(probe);

        let domain = 197;
        let udp_locator = format!("udp/127.0.0.1:{port}");
        let mut server_cfg = BusSession::default_config(None).expect("default config");
        BusSession::insert_endpoint_list(
            &mut server_cfg,
            "listen/endpoints",
            &[udp_locator.clone()],
            "test udp listen",
        )
        .expect("insert udp listen");
        let server_session = zenoh::open(server_cfg).wait().expect("open udp server");
        let server = BusSession {
            domain_id: domain,
            session: server_session,
            shm_enabled: false,
            shm_pool_bytes: 0,
            shm_provider: Arc::new(OnceLock::new()),
            _seed_lease: None,
        };

        let ctrl_sub = server
            .declare_subscriber("rt/test/op/ctrl", QosProfile::OperatorMotionControl)
            .expect("ctrl sub");
        let sample_sub = server
            .declare_subscriber("rt/test/op/sample", QosProfile::OperatorMotionSample)
            .expect("sample sub");
        let ack_pub = server
            .declare_publisher("rt/test/op/ack", QosProfile::OperatorMotionAck)
            .expect("ack pub");

        for attempt in 0..2u8 {
            let client =
                BusSession::open_remote(domain, &[udp_locator.clone()]).expect("open remote");
            let ctrl_pub = client
                .declare_publisher("rt/test/op/ctrl", QosProfile::OperatorMotionControl)
                .expect("ctrl pub");
            let sample_pub = client
                .declare_publisher("rt/test/op/sample", QosProfile::OperatorMotionSample)
                .expect("sample pub");
            let ack_sub = client
                .declare_subscriber("rt/test/op/ack", QosProfile::OperatorMotionAck)
                .expect("ack sub");

            let deadline = std::time::Instant::now() + Duration::from_secs(3);
            let mut got_ctrl = false;
            while std::time::Instant::now() < deadline {
                let _ = ctrl_pub.publish_owned(vec![attempt, 1, 2, 3], 0);
                if let Some(pkt) = ctrl_sub.wait_take(Duration::from_millis(40)) {
                    if pkt.as_bytes().as_ref() == [attempt, 1, 2, 3] {
                        got_ctrl = true;
                        break;
                    }
                }
            }
            assert!(got_ctrl, "attempt {attempt}: UDP control message not received");

            let mut got_ack = false;
            while std::time::Instant::now() < deadline {
                let _ = ack_pub.publish_owned(vec![attempt, 9], 0);
                if let Some(pkt) = ack_sub.wait_take(Duration::from_millis(40)) {
                    if pkt.as_bytes().as_ref() == [attempt, 9] {
                        got_ack = true;
                        break;
                    }
                }
            }
            assert!(got_ack, "attempt {attempt}: UDP ack message not received");

            let mut got_sample = false;
            while std::time::Instant::now() < deadline {
                let _ = sample_pub.publish_owned(vec![attempt, 7, 7], 0);
                if let Some(pkt) = sample_sub.wait_take(Duration::from_millis(40)) {
                    if pkt.as_bytes().as_ref() == [attempt, 7, 7] {
                        got_sample = true;
                        break;
                    }
                }
            }
            assert!(got_sample, "attempt {attempt}: UDP best-effort sample not received");
            drop(client);
            std::thread::sleep(Duration::from_millis(50));
        }
    }

    // Verifies BusQueryable::drop blocks until an in-flight callback exits.
    #[test]
    fn queryable_drop_drains_inflight() {
        let sess = BusSession::open(198, None).expect("open session");
        let entered = Arc::new(AtomicBool::new(false));
        let finished = Arc::new(AtomicBool::new(false));
        let e_cb = Arc::clone(&entered);
        let f_cb = Arc::clone(&finished);
        let q = sess
            .declare_queryable("rt/test/drain_q", move |_k, _p| {
                e_cb.store(true, Ordering::Release);
                std::thread::sleep(Duration::from_millis(120));
                f_cb.store(true, Ordering::Release);
                Ok(b"ok".to_vec())
            })
            .expect("declare queryable");

        let s_client = BusSession::open(198, None).expect("open client");
        let caller = std::thread::spawn(move || s_client.get("rt/test/drain_q", b"hi", 2000));
        let deadline = std::time::Instant::now() + Duration::from_secs(2);
        while !entered.load(Ordering::Acquire) && std::time::Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(entered.load(Ordering::Acquire), "callback never started");
        drop(q);
        assert!(
            finished.load(Ordering::Acquire),
            "BusQueryable::drop returned while callback was still running"
        );
        let reply = caller.join().expect("join caller").expect("get ok");
        assert_eq!(reply.as_deref(), Some(b"ok".as_slice()));
    }
}
