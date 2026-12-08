use std::collections::VecDeque;
use std::marker::PhantomData;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use zenoh::bytes::ZBytes;
use zenoh::liveliness::LivelinessToken;
use zenoh::pubsub::{Publisher, Subscriber};
use zenoh::query::{Querier, Queryable};
use zenoh::shm::{
    Defragment, GarbageCollect, PosixShmProviderBackend, ShmProvider, ShmProviderBuilder,
    ShmProviderState, ZShmMut,
};
use zenoh::{Session, Wait};
use zenoh_ext::{
    AdvancedPublisher, AdvancedSubscriber,
};

use crate::cdr::{CdrDecode, CdrEncode, CdrWriter};
use crate::qos::QosSpec;

use super::*;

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

pub(super) enum PublisherKind {
    Plain(Publisher<'static>),
    Advanced(AdvancedPublisher<'static>),
}

pub struct BusPublisher {
    pub(super) inner: Option<PublisherKind>,
    pub(super) _spec: QosSpec,
    pub(super) liveliness_token: Option<LivelinessToken>,
    pub(super) has_matched_sub: Arc<AtomicBool>,
    pub(super) counters: PubCounters,
    pub(super) session: Session,
    pub(super) shm_enabled: bool,
    pub(super) shm_pool_bytes: usize,
    pub(super) shm_provider: ShmProviderCell,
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
pub(super) enum SubscriberKind {
    Plain(Subscriber<()>),
    Advanced(AdvancedSubscriber<()>),
}

pub struct BusSubscriber {
    pub(super) inner: Option<SubscriberKind>,
    pub(super) queue: Arc<(Mutex<VecDeque<ReceivedSample>>, Condvar)>,
    pub(super) liveliness_sub: Option<Subscriber<()>>,
    pub(super) matched_pubs: Arc<AtomicU32>,
    pub(super) counters: Arc<SubCounters>,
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

pub struct BusQueryable {
    pub(super) _inner: Queryable<()>,
}

pub struct BusQuerier {
    pub(super) inner: Option<Querier<'static>>,
    pub(super) key: String,
    pub(super) timeout: Duration,
    pub(super) has_matched_queryable: Arc<AtomicBool>,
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
    pub(super) token: Option<LivelinessToken>,
}

impl Drop for BusLivelinessToken {
    fn drop(&mut self) {
        if let Some(token) = self.token.take() {
            let _ = token.undeclare().wait();
        }
    }
}

pub struct TypedPublisher<T: CdrEncode> {
    pub(super) inner: BusPublisher,
    pub(super) _marker: PhantomData<T>,
}

impl<T: CdrEncode> TypedPublisher<T> {
    pub fn publish(&self, msg: &T) -> Result<(), String> {
        self.publish_with_timestamp(msg, 0)
    }

    pub fn publish_with_timestamp(&self, msg: &T, source_ts_ns: u64) -> Result<(), String> {
        let len = msg.encoded_cdr_len();
        if self.inner.shm_enabled && len >= SHM_MIN_PAYLOAD_BYTES {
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
    pub(super) inner: BusSubscriber,
    pub(super) _marker: PhantomData<T>,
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

