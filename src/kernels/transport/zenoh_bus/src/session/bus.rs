use std::collections::VecDeque;
use std::marker::PhantomData;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use zenoh::bytes::Encoding;
use zenoh::sample::SampleKind;
use zenoh::{Config, Session, Wait};
use zenoh_ext::{
    AdvancedPublisherBuilderExt,
    AdvancedSubscriberBuilderExt, CacheConfig, HistoryConfig, MissDetectionConfig, RecoveryConfig,
};

use crate::cdr::{CdrDecode, CdrEncode};
use crate::qos::QosProfile;

use super::handles::{PublisherKind, SubscriberKind};
use super::*;

pub struct BusSession {
    pub(super) domain_id: i32,
    pub(super) session: Session,
    pub(super) shm_enabled: bool,
    pub(super) shm_pool_bytes: usize,
    pub(super) shm_provider: ShmProviderCell,
    pub(super) _seed_lease: Option<LocalSeedLease>,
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

    pub(super) fn insert_endpoint_list(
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

    pub(super) fn default_config(shm_pool: Option<usize>) -> Result<Config, String> {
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

