//! Core Zenoh 1.x session, SHM zero-copy publisher, ring-buffered subscriber,
//! TRANSIENT_LOCAL late-joiner cache, liveliness peer tracking, and Queryable/Get RPC.

use std::borrow::Cow;
use std::collections::HashSet;
use std::fs::{File, OpenOptions, TryLockError};
use std::net::{SocketAddr, TcpListener, TcpStream};
#[cfg(unix)]
use std::os::unix::net::UnixStream;
#[cfg(unix)]
use std::path::Path;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use zenoh::bytes::ZBytes;
use zenoh::shm::{
    PosixShmProviderBackend, ShmProvider,
};



mod bus;
mod handles;
#[cfg(test)]
mod tests;

pub use bus::BusSession;
pub use handles::*;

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

