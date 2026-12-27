#![forbid(unsafe_code)]

//! Timestamp mapping, fallback/replay clocks, single-device guard, exit state,
//! scan batching, and IMU rate limiting.

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Condvar, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::wire::LidarPoint;

/// Clock abstraction enabling deterministic tests of NTP/wall-clock steps.
pub trait ClockSource {
    fn realtime_ns(&self) -> u64;
    fn steady_ns(&self) -> u64;
}

/// Production wall/monotonic clock backed by `SystemTime` and `Instant`.
#[derive(Debug)]
pub struct SystemClockSource {
    origin: Instant,
}

impl Default for SystemClockSource {
    fn default() -> Self {
        Self::new()
    }
}

impl SystemClockSource {
    pub fn new() -> Self {
        Self {
            origin: Instant::now(),
        }
    }
}

impl ClockSource for SystemClockSource {
    fn realtime_ns(&self) -> u64 {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos().min(u64::MAX as u128) as u64)
            .unwrap_or(0)
    }

    fn steady_ns(&self) -> u64 {
        self.origin.elapsed().as_nanos().min(u64::MAX as u128) as u64
    }
}

/// Anchors realtime epoch once at construction and advances strictly via steady clock.
pub struct FallbackTimestampClock<C: ClockSource = SystemClockSource> {
    clock: C,
    realtime_anchor_ns: u64,
    steady_anchor_ns: u64,
    last_timestamp_ns: AtomicU64,
}

impl FallbackTimestampClock<SystemClockSource> {
    pub fn new() -> Self {
        Self::with_clock(SystemClockSource::new())
    }
}

impl Default for FallbackTimestampClock<SystemClockSource> {
    fn default() -> Self {
        Self::new()
    }
}

impl<C: ClockSource> FallbackTimestampClock<C> {
    pub fn with_clock(clock: C) -> Self {
        let realtime_anchor_ns = clock.realtime_ns();
        let steady_anchor_ns = clock.steady_ns();
        Self {
            clock,
            realtime_anchor_ns,
            steady_anchor_ns,
            last_timestamp_ns: AtomicU64::new(realtime_anchor_ns),
        }
    }

    pub fn now_ns(&self) -> u64 {
        let steady_now = self.clock.steady_ns();
        let elapsed_ns = steady_now.saturating_sub(self.steady_anchor_ns);
        let candidate = self.realtime_anchor_ns.saturating_add(elapsed_ns);
        self.clamp_monotonic(candidate)
    }

    fn clamp_monotonic(&self, candidate: u64) -> u64 {
        let mut previous = self.last_timestamp_ns.load(Ordering::Relaxed);
        while candidate > previous {
            match self.last_timestamp_ns.compare_exchange_weak(
                previous,
                candidate,
                Ordering::Relaxed,
                Ordering::Relaxed,
            ) {
                Ok(_) => return candidate,
                Err(actual) => previous = actual,
            }
        }
        previous
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PacketTimestampStream {
    Lidar = 0,
    Imu = 1,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PacketTimestampSource {
    Fallback = 0,
    Ptp = 1,
    Gps = 2,
    Invalid = 3,
    DeviceInternal = 4,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PacketTimestampAction {
    Publish = 0,
    DropStale = 1,
    Fatal = 2,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PacketTimestampResult {
    pub action: PacketTimestampAction,
    pub stamp_ns: u64,
    pub reason: &'static str,
}

impl PacketTimestampResult {
    pub fn publish(&self) -> bool {
        self.action == PacketTimestampAction::Publish
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct StreamState {
    has_device: bool,
    has_output: bool,
    last_device_ns: u64,
    last_output_ns: u64,
    suspect_device_ns: u64,
    suspect_reason: &'static str,
    suspect_count: u32,
}

const REANCHOR_WARN_PERIOD_NS: u64 = 5_000_000_000;
// Bound soft-slew to 500 ppm (0.5 ms/s => <= 0.05 ms across a 100 ms scan).
const MAX_SLEW_DIVISOR: u64 = 2_000;
// Ignore normal sub-2 ms UDP delivery jitter when clocks are already aligned.
const SLEW_DEADBAND_NS: u64 = 2_000_000;

#[derive(Debug)]
struct PacketClockInner {
    has_fallback: bool,
    device_anchor_ns: Option<u64>,
    output_anchor_ns: Option<u64>,
    last_slew_device_ns: Option<u64>,
    sync_source: Option<PacketTimestampSource>,
    latest_fallback_ns: u64,
    last_warn_fallback_ns: u64,
    suppressed_warns: u64,
    streams: [StreamState; 2],
}

/// Maps fallback host clock and synchronized device clock (PTP/GPS) onto one
/// continuous timeline shared by LiDAR and IMU from the same physical device.
pub struct PacketTimestampClock {
    max_source_skew_ns: u64,
    inner: Mutex<PacketClockInner>,
}

impl PacketTimestampClock {
    pub const DEFAULT_MAX_SOURCE_SKEW_NS: u64 = 250_000_000;
    pub const SEVERE_ROLLBACK_NS: u64 = 1_000_000_000;

    pub fn new(max_source_skew_ns: u64) -> Self {
        Self {
            max_source_skew_ns,
            inner: Mutex::new(PacketClockInner {
                has_fallback: false,
                device_anchor_ns: None,
                output_anchor_ns: None,
                last_slew_device_ns: None,
                sync_source: None,
                latest_fallback_ns: 0,
                last_warn_fallback_ns: 0,
                suppressed_warns: 0,
                streams: [StreamState::default(); 2],
            }),
        }
    }

    pub fn map(
        &self,
        stream: PacketTimestampStream,
        source: PacketTimestampSource,
        device_ns: u64,
        fallback_ns: u64,
    ) -> PacketTimestampResult {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        let fallback_ns = Self::commit_fallback(&mut g, fallback_ns);
        let idx = stream as usize;

        if source == PacketTimestampSource::Invalid {
            return Self::reanchor_to_fallback(
                &mut g,
                idx,
                source,
                0,
                fallback_ns,
                "timestamp_source_invalid",
            );
        }
        if source == PacketTimestampSource::Fallback {
            let state = &mut g.streams[idx];
            if state.has_output && fallback_ns < state.last_output_ns {
                return PacketTimestampResult {
                    action: PacketTimestampAction::DropStale,
                    stamp_ns: 0,
                    reason: "fallback_packet_older_than_stream",
                };
            }
            state.has_output = true;
            state.last_output_ns = fallback_ns;
            return PacketTimestampResult {
                action: PacketTimestampAction::Publish,
                stamp_ns: fallback_ns,
                reason: "fallback",
            };
        }

        if device_ns == 0 {
            return Self::reanchor_to_fallback(
                &mut g,
                idx,
                source,
                0,
                fallback_ns,
                "device_timestamp_zero",
            );
        }
        if g.sync_source.is_some_and(|prev| prev != source) {
            return Self::reanchor_to_fallback(
                &mut g,
                idx,
                source,
                device_ns,
                fallback_ns,
                "device_timestamp_source_changed",
            );
        }
        if g.sync_source.is_none() {
            g.sync_source = Some(source);
        }
        if g.device_anchor_ns.is_none() || g.output_anchor_ns.is_none() {
            let anchor_out = Self::monotonic_anchor_ns(&g, fallback_ns);
            g.device_anchor_ns = Some(device_ns);
            g.output_anchor_ns = Some(anchor_out);
            g.last_slew_device_ns = Some(device_ns);
        }

        if g.streams[idx].has_device && device_ns < g.streams[idx].last_device_ns {
            let rollback_ns = g.streams[idx].last_device_ns - device_ns;
            let reanchor_count = if rollback_ns > Self::SEVERE_ROLLBACK_NS {
                2
            } else {
                3
            };
            return Self::suspect(
                &mut g,
                idx,
                source,
                device_ns,
                fallback_ns,
                "device_timestamp_rollback",
                reanchor_count,
            );
        }

        let Some(mut candidate_ns) = Self::translate_from_device(&g, device_ns) else {
            return Self::reanchor_to_fallback(
                &mut g,
                idx,
                source,
                device_ns,
                fallback_ns,
                "device_timestamp_arithmetic_overflow",
            );
        };
        if candidate_ns.abs_diff(fallback_ns) > self.max_source_skew_ns {
            let reason = if candidate_ns > fallback_ns {
                "device_timestamp_forward_jump"
            } else {
                "device_timestamp_rollback"
            };
            return Self::suspect(&mut g, idx, source, device_ns, fallback_ns, reason, 3);
        }
        if g.streams[idx].has_output && candidate_ns < g.streams[idx].last_output_ns {
            return Self::suspect(
                &mut g,
                idx,
                source,
                device_ns,
                fallback_ns,
                "device_timestamp_stream_reorder",
                3,
            );
        }

        candidate_ns = self.slew_anchor(&mut g, idx, device_ns, candidate_ns, fallback_ns);

        let state = &mut g.streams[idx];
        state.suspect_count = 0;
        state.suspect_device_ns = 0;
        state.suspect_reason = "";
        state.has_device = true;
        state.last_device_ns = device_ns;
        state.has_output = true;
        state.last_output_ns = candidate_ns;
        PacketTimestampResult {
            action: PacketTimestampAction::Publish,
            stamp_ns: candidate_ns,
            reason: "synchronized",
        }
    }

    pub fn faulted(&self) -> bool {
        false
    }

    pub fn fault_reason(&self) -> &'static str {
        ""
    }

    fn slew_anchor(
        &self,
        g: &mut PacketClockInner,
        idx: usize,
        device_ns: u64,
        candidate_ns: u64,
        fallback_ns: u64,
    ) -> u64 {
        let Some(prev_dev) = g.last_slew_device_ns else {
            g.last_slew_device_ns = Some(device_ns);
            return candidate_ns;
        };
        if device_ns <= prev_dev {
            return candidate_ns;
        }
        let max_slew = (device_ns - prev_dev) / MAX_SLEW_DIVISOR;
        if max_slew == 0 {
            return candidate_ns;
        }
        g.last_slew_device_ns = Some(device_ns);
        let deadband = SLEW_DEADBAND_NS.min(self.max_source_skew_ns / 4);
        let diff = candidate_ns.abs_diff(fallback_ns);
        if diff <= deadband {
            return candidate_ns;
        }
        let Some(anchor) = g.output_anchor_ns else {
            return candidate_ns;
        };
        let mut step = (diff - deadband).min(max_slew);
        if fallback_ns > candidate_ns {
            if let (Some(new_anchor), Some(new_cand)) =
                (anchor.checked_add(step), candidate_ns.checked_add(step))
            {
                g.output_anchor_ns = Some(new_anchor);
                return new_cand;
            }
        } else {
            if g.streams[idx].has_output {
                step = step.min(candidate_ns.saturating_sub(g.streams[idx].last_output_ns));
            }
            if let (Some(new_anchor), Some(new_cand)) =
                (anchor.checked_sub(step), candidate_ns.checked_sub(step))
            {
                g.output_anchor_ns = Some(new_anchor);
                return new_cand;
            }
        }
        candidate_ns
    }

    fn monotonic_anchor_ns(g: &PacketClockInner, fallback_ns: u64) -> u64 {
        let prev_emitted = g
            .streams
            .iter()
            .filter(|s| s.has_output)
            .map(|s| s.last_output_ns)
            .max();
        match prev_emitted {
            Some(prev) if fallback_ns < prev => prev.saturating_add(1),
            _ => fallback_ns,
        }
    }

    fn suspect(
        g: &mut PacketClockInner,
        idx: usize,
        source: PacketTimestampSource,
        device_ns: u64,
        fallback_ns: u64,
        reason: &'static str,
        reanchor_count: u32,
    ) -> PacketTimestampResult {
        let state = &mut g.streams[idx];
        let continuing = state.suspect_count > 0
            && state.suspect_reason == reason
            && device_ns >= state.suspect_device_ns;
        state.suspect_count = if continuing {
            state.suspect_count + 1
        } else {
            1
        };
        state.suspect_device_ns = device_ns;
        state.suspect_reason = reason;
        if state.suspect_count >= reanchor_count {
            return Self::reanchor_to_fallback(g, idx, source, device_ns, fallback_ns, reason);
        }
        PacketTimestampResult {
            action: PacketTimestampAction::DropStale,
            stamp_ns: 0,
            reason,
        }
    }

    fn reanchor_to_fallback(
        g: &mut PacketClockInner,
        idx: usize,
        source: PacketTimestampSource,
        device_ns: u64,
        fallback_ns: u64,
        reason: &'static str,
    ) -> PacketTimestampResult {
        if g.last_warn_fallback_ns == 0
            || fallback_ns.saturating_sub(g.last_warn_fallback_ns) >= REANCHOR_WARN_PERIOD_NS
        {
            eprintln!(
                "livox_lidar: timestamp re-anchor to fallback reason={reason} suppressed={}",
                g.suppressed_warns
            );
            g.last_warn_fallback_ns = fallback_ns;
            g.suppressed_warns = 0;
        } else {
            g.suppressed_warns += 1;
        }
        let stamp_ns = Self::monotonic_anchor_ns(g, fallback_ns);
        let anchor_device = device_ns != 0
            && matches!(
                source,
                PacketTimestampSource::Ptp
                    | PacketTimestampSource::Gps
                    | PacketTimestampSource::DeviceInternal
            );
        if anchor_device {
            g.sync_source = Some(source);
            g.device_anchor_ns = Some(device_ns);
            g.output_anchor_ns = Some(stamp_ns);
            g.last_slew_device_ns = Some(device_ns);
        } else {
            g.sync_source = None;
            g.device_anchor_ns = None;
            g.output_anchor_ns = None;
            g.last_slew_device_ns = None;
        }
        // Reset per-stream device/suspect state while keeping each stream's monotonic output floor.
        for stream in &mut g.streams {
            stream.has_device = false;
            stream.last_device_ns = 0;
            stream.suspect_device_ns = 0;
            stream.suspect_reason = "";
            stream.suspect_count = 0;
        }
        let state = &mut g.streams[idx];
        state.has_output = true;
        state.last_output_ns = stamp_ns;
        if anchor_device {
            state.has_device = true;
            state.last_device_ns = device_ns;
        }
        PacketTimestampResult {
            action: PacketTimestampAction::Publish,
            stamp_ns,
            reason,
        }
    }

    fn translate_from_device(g: &PacketClockInner, device_ns: u64) -> Option<u64> {
        let (device_anchor_ns, output_anchor_ns) = (g.device_anchor_ns?, g.output_anchor_ns?);
        if device_ns >= device_anchor_ns {
            output_anchor_ns.checked_add(device_ns - device_anchor_ns)
        } else {
            output_anchor_ns.checked_sub(device_anchor_ns - device_ns)
        }
    }

    fn commit_fallback(g: &mut PacketClockInner, fallback_ns: u64) -> u64 {
        if !g.has_fallback || fallback_ns > g.latest_fallback_ns {
            g.latest_fallback_ns = fallback_ns;
        }
        g.has_fallback = true;
        g.latest_fallback_ns
    }
}

impl Default for PacketTimestampClock {
    fn default() -> Self {
        Self::new(Self::DEFAULT_MAX_SOURCE_SKEW_NS)
    }
}

/// Restamps stdin replay records against live realtime while preserving lateness
/// and discarding cached timestamps if realtime steps backwards.
pub struct ReplayDeadlineRestamper<C: ClockSource = SystemClockSource> {
    clock: C,
    cached_source_ns: Option<u64>,
    cached_output_ns: Option<u64>,
}

impl ReplayDeadlineRestamper<SystemClockSource> {
    pub fn new() -> Self {
        Self::with_clock(SystemClockSource::new())
    }
}

impl Default for ReplayDeadlineRestamper<SystemClockSource> {
    fn default() -> Self {
        Self::new()
    }
}

impl<C: ClockSource> ReplayDeadlineRestamper<C> {
    pub fn with_clock(clock: C) -> Self {
        Self {
            clock,
            cached_source_ns: None,
            cached_output_ns: None,
        }
    }

    pub fn steady_now_ns(&self) -> u64 {
        self.clock.steady_ns()
    }

    pub fn stamp_ns(&mut self, source_timestamp_ns: u64, target_deadline_steady_ns: u64) -> u64 {
        let realtime_now_ns = self.clock.realtime_ns();
        if self.cached_source_ns == Some(source_timestamp_ns) {
            if let Some(cached) = self.cached_output_ns {
                if cached <= realtime_now_ns {
                    return cached;
                }
            }
        }
        let steady_now = self.clock.steady_ns();
        let lateness_ns = steady_now.saturating_sub(target_deadline_steady_ns);
        let output_ns = realtime_now_ns.saturating_sub(lateness_ns);
        self.cached_source_ns = Some(source_timestamp_ns);
        self.cached_output_ns = Some(output_ns);
        output_ns
    }
}

/// Rejects a second physical LiDAR handle instead of silently merging clouds.
pub struct SingleLidarHandleGuard {
    active: AtomicU32,
}

impl Default for SingleLidarHandleGuard {
    fn default() -> Self {
        Self::new()
    }
}

impl SingleLidarHandleGuard {
    const UNSET: u32 = u32::MAX;

    pub fn new() -> Self {
        Self {
            active: AtomicU32::new(Self::UNSET),
        }
    }

    pub fn accept(&self, handle: u32) -> bool {
        match self.active.compare_exchange(
            Self::UNSET,
            handle,
            Ordering::Relaxed,
            Ordering::Relaxed,
        ) {
            Ok(_) => true,
            Err(existing) => existing == handle,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StreamExitDecision {
    pub timestamp_fault: bool,
    pub flush_final_batch: bool,
    pub return_code: i32,
}

/// Coordinates clean signal stops and fatal timestamp-fault shutdowns.
pub struct StreamExitState {
    wait_mutex: Mutex<()>,
    wait_cv: Condvar,
    quit: AtomicBool,
    timestamp_fault: AtomicBool,
}

impl Default for StreamExitState {
    fn default() -> Self {
        Self::new()
    }
}

impl StreamExitState {
    pub fn new() -> Self {
        Self {
            wait_mutex: Mutex::new(()),
            wait_cv: Condvar::new(),
            quit: AtomicBool::new(false),
            timestamp_fault: AtomicBool::new(false),
        }
    }

    /// Returns true only for the first fatal timestamp request.
    pub fn request_timestamp_fault(&self) -> bool {
        let first = {
            let _guard = self.wait_mutex.lock().unwrap_or_else(|e| e.into_inner());
            let was_faulted = self.timestamp_fault.swap(true, Ordering::AcqRel);
            self.quit.store(true, Ordering::Release);
            !was_faulted
        };
        self.wait_cv.notify_all();
        first
    }

    /// Async-signal-safe lock-free stop request.
    pub fn request_signal_stop(&self) {
        self.quit.store(true, Ordering::Release);
    }

    pub fn quit_requested(&self) -> bool {
        self.quit.load(Ordering::Acquire)
    }

    pub fn wait_for_stop(&self) {
        let mut guard = self.wait_mutex.lock().unwrap_or_else(|e| e.into_inner());
        while !self.quit.load(Ordering::Acquire) {
            let (next_guard, _) = self
                .wait_cv
                .wait_timeout(guard, Duration::from_millis(100))
                .unwrap_or_else(|e| e.into_inner());
            guard = next_guard;
        }
    }

    pub fn snapshot_exit_decision(&self) -> StreamExitDecision {
        let timestamp_fault = self.timestamp_fault.load(Ordering::Acquire);
        StreamExitDecision {
            timestamp_fault,
            flush_final_batch: !timestamp_fault,
            return_code: if timestamp_fault { 1 } else { 0 },
        }
    }
}

/// Minimum-interval IMU emission throttle matching `should_emit_imu` in `main.cpp`.
pub struct ImuRateLimiter {
    min_interval_ns: u64,
    last_emit_ns: AtomicU64,
}

impl ImuRateLimiter {
    pub fn from_hz(imu_publish_hz: f64) -> Self {
        let min_interval_ns = if imu_publish_hz > 0.0 {
            (1_000_000_000.0 / imu_publish_hz) as u64
        } else {
            0
        };
        Self {
            min_interval_ns,
            last_emit_ns: AtomicU64::new(0),
        }
    }

    pub fn should_emit(&self, timestamp_ns: u64) -> bool {
        if self.min_interval_ns == 0 {
            return true;
        }
        let mut previous = self.last_emit_ns.load(Ordering::Relaxed);
        loop {
            if previous != 0 {
                if timestamp_ns <= previous {
                    return false;
                }
                if timestamp_ns - previous < self.min_interval_ns {
                    return false;
                }
            }
            match self.last_emit_ns.compare_exchange_weak(
                previous,
                timestamp_ns,
                Ordering::Relaxed,
                Ordering::Relaxed,
            ) {
                Ok(_) => return true,
                Err(actual) => previous = actual,
            }
        }
    }
}

#[derive(Debug, Clone)]
pub struct CloudBatch {
    pub lidar_id: u8,
    pub timestamp_ns: u64,
    pub points: Vec<LidarPoint>,
}

struct ScanAccInner {
    has_scan: bool,
    scan_start_ns: u64,
    lidar_id: u8,
    points: Vec<LidarPoint>,
}

/// Accumulates UDP point packets into fixed-window scan frames (`scan_window_s`).
pub struct ScanAccumulator {
    window_ns: u64,
    inner: Mutex<ScanAccInner>,
}

impl ScanAccumulator {
    pub fn new(window_s: f64) -> Self {
        let window_ns = (window_s.max(0.0) * 1_000_000_000.0) as u64;
        Self {
            window_ns,
            inner: Mutex::new(ScanAccInner {
                has_scan: false,
                scan_start_ns: 0,
                lidar_id: 0,
                points: Vec::new(),
            }),
        }
    }

    pub fn submit(
        &self,
        lidar_id: u8,
        timestamp_ns: u64,
        points: &[LidarPoint],
    ) -> Vec<CloudBatch> {
        let mut ready = Vec::new();
        if points.is_empty() {
            return ready;
        }
        let packet_end_ns = Self::packet_end_time_ns(timestamp_ns, points);
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if g.has_scan && timestamp_ns < g.scan_start_ns {
            ready.push(Self::take_locked(&mut g));
        }
        if g.has_scan
            && self.window_ns > 0
            && packet_end_ns > g.scan_start_ns
            && packet_end_ns - g.scan_start_ns > self.window_ns
            && !g.points.is_empty()
        {
            ready.push(Self::take_locked(&mut g));
        }
        if !g.has_scan {
            g.has_scan = true;
            g.scan_start_ns = timestamp_ns;
            g.lidar_id = lidar_id;
        }
        Self::append_locked(&mut g, timestamp_ns, points);
        if self.window_ns == 0 {
            ready.push(Self::take_locked(&mut g));
        }
        ready
    }

    pub fn flush(&self) -> Option<CloudBatch> {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if !g.has_scan || g.points.is_empty() {
            return None;
        }
        Some(Self::take_locked(&mut g))
    }

    fn packet_end_time_ns(timestamp_ns: u64, points: &[LidarPoint]) -> u64 {
        let max_offset = points
            .iter()
            .map(|p| p.offset_time_ns as u64)
            .max()
            .unwrap_or(0);
        timestamp_ns.saturating_add(max_offset)
    }

    fn append_locked(g: &mut ScanAccInner, timestamp_ns: u64, points: &[LidarPoint]) {
        let base_offset = timestamp_ns.saturating_sub(g.scan_start_ns);
        g.points.reserve(points.len());
        for &pt in points {
            let mut merged = pt;
            let offset = base_offset.saturating_add(pt.offset_time_ns as u64);
            merged.offset_time_ns = offset.min(u32::MAX as u64) as u32;
            g.points.push(merged);
        }
    }

    fn take_locked(g: &mut ScanAccInner) -> CloudBatch {
        let batch = CloudBatch {
            lidar_id: g.lidar_id,
            timestamp_ns: g.scan_start_ns,
            points: std::mem::take(&mut g.points),
        };
        g.has_scan = false;
        g.scan_start_ns = 0;
        g.lidar_id = 0;
        batch
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use std::thread;

    const MS: u64 = 1_000_000;
    const SEC: u64 = 1_000_000_000;

    #[derive(Clone)]
    struct FakeClock {
        realtime_ns: Arc<AtomicU64>,
        steady_ns: Arc<AtomicU64>,
    }

    impl FakeClock {
        fn new(realtime_ns: u64, steady_ns: u64) -> Self {
            Self {
                realtime_ns: Arc::new(AtomicU64::new(realtime_ns)),
                steady_ns: Arc::new(AtomicU64::new(steady_ns)),
            }
        }

        fn add_realtime(&self, delta: i64) {
            let cur = self.realtime_ns.load(Ordering::SeqCst) as i128;
            self.realtime_ns
                .store((cur + delta as i128).max(0) as u64, Ordering::SeqCst);
        }

        fn add_steady(&self, delta: i64) {
            let cur = self.steady_ns.load(Ordering::SeqCst) as i128;
            self.steady_ns
                .store((cur + delta as i128).max(0) as u64, Ordering::SeqCst);
        }
    }

    impl ClockSource for FakeClock {
        fn realtime_ns(&self) -> u64 {
            self.realtime_ns.load(Ordering::SeqCst)
        }
        fn steady_ns(&self) -> u64 {
            self.steady_ns.load(Ordering::SeqCst)
        }
    }

    // Ported from tests/drivers/cpp/lidar/sdk2_stream/test_fallback_timestamp_clock.cpp
    #[test]
    fn fallback_timestamp_clock_ignores_realtime_steps() {
        let epoch_s = 1_720_000_000u64;
        let fake = FakeClock::new(epoch_s * SEC, 42 * SEC);
        let clock = FallbackTimestampClock::with_clock(fake.clone());

        let initial = clock.now_ns();
        assert_eq!(initial, epoch_s * SEC);
        assert!(initial > 1_577_836_800u64 * SEC);

        fake.add_realtime(13 * 3600 * SEC as i64);
        fake.add_steady(100 * MS as i64);
        let after_fwd = clock.now_ns();
        assert_eq!(after_fwd - initial, 100 * MS);

        fake.add_realtime(-26 * 3600 * SEC as i64);
        fake.add_steady(100 * MS as i64);
        let after_back = clock.now_ns();
        assert_eq!(after_back - after_fwd, 100 * MS);

        fake.add_steady(-(SEC as i64));
        assert_eq!(clock.now_ns(), after_back);
    }

    // Ported from tests/drivers/cpp/lidar/sdk2_stream/test_packet_timestamp_clock.cpp
    #[test]
    fn packet_timestamp_clock_full_matrix() {
        let lidar = PacketTimestampStream::Lidar;
        let imu = PacketTimestampStream::Imu;
        let fallback = PacketTimestampSource::Fallback;
        let ptp = PacketTimestampSource::Ptp;
        let fallback_start = 1_720_000_000u64 * SEC;
        let observed_jump = 8864 * SEC + 975 * MS;
        let first_ptp_raw = fallback_start + observed_jump;

        let expect_pub = |r: PacketTimestampResult, expected: u64| {
            assert_eq!(r.action, PacketTimestampAction::Publish);
            assert_eq!(r.stamp_ns, expected);
        };

        // Fallback -> PTP with +8864.975s raw offset stays on steady timeline.
        let field = PacketTimestampClock::default();
        expect_pub(field.map(lidar, fallback, 0, fallback_start), fallback_start);
        expect_pub(
            field.map(lidar, ptp, first_ptp_raw, fallback_start + 5 * MS),
            fallback_start + 5 * MS,
        );
        expect_pub(
            field.map(imu, ptp, first_ptp_raw + 1_580_000, fallback_start + 7 * MS),
            fallback_start + 5 * MS + 1_580_000,
        );
        expect_pub(
            field.map(lidar, ptp, first_ptp_raw + 100 * MS, fallback_start + 105 * MS),
            fallback_start + 105 * MS,
        );
        expect_pub(
            field.map(imu, ptp, first_ptp_raw + 90 * MS, fallback_start + 106 * MS),
            fallback_start + 95 * MS,
        );
        expect_pub(
            field.map(lidar, fallback, 0, fallback_start + 107 * MS),
            fallback_start + 107 * MS,
        );

        // PTP-first -> fallback -> PTP stays continuous.
        let ptp_first = PacketTimestampClock::default();
        expect_pub(ptp_first.map(lidar, ptp, first_ptp_raw, fallback_start), fallback_start);
        expect_pub(
            ptp_first.map(lidar, fallback, 0, fallback_start + 10 * MS),
            fallback_start + 10 * MS,
        );
        expect_pub(
            ptp_first.map(lidar, ptp, first_ptp_raw + 20 * MS, fallback_start + 20 * MS),
            fallback_start + 20 * MS,
        );

        // Isolated future outlier is dropped without poisoning next sample.
        let outlier = PacketTimestampClock::default();
        expect_pub(outlier.map(imu, ptp, first_ptp_raw, fallback_start), fallback_start);
        assert_eq!(
            outlier
                .map(imu, ptp, first_ptp_raw + 10 * SEC, fallback_start + 5 * MS)
                .action,
            PacketTimestampAction::DropStale
        );
        expect_pub(
            outlier.map(imu, ptp, first_ptp_raw + 10 * MS, fallback_start + 10 * MS),
            fallback_start + 10 * MS,
        );

        // Persistent forward jump / > 250 ms drift re-anchors cleanly on third monotonic packet.
        let fwd = PacketTimestampClock::default();
        expect_pub(fwd.map(lidar, ptp, first_ptp_raw, fallback_start), fallback_start);
        assert_eq!(
            fwd.map(lidar, ptp, first_ptp_raw + 10 * SEC, fallback_start + 5 * MS).action,
            PacketTimestampAction::DropStale
        );
        assert_eq!(
            fwd.map(lidar, ptp, first_ptp_raw + 10 * SEC + 5 * MS, fallback_start + 10 * MS).action,
            PacketTimestampAction::DropStale
        );
        expect_pub(
            fwd.map(lidar, ptp, first_ptp_raw + 10 * SEC + 10 * MS, fallback_start + 15 * MS),
            fallback_start + 15 * MS,
        );
        assert!(!fwd.faulted());
        let reanchored = fwd.map(lidar, ptp, first_ptp_raw + 10 * SEC + 15 * MS, fallback_start + 20 * MS);
        expect_pub(reanchored, fallback_start + 20 * MS);
        assert_eq!(reanchored.reason, "synchronized");

        // Severe rollback (>1s) re-anchors after two confirming packets without faulting.
        let rb = PacketTimestampClock::default();
        expect_pub(rb.map(imu, ptp, first_ptp_raw, fallback_start), fallback_start);
        expect_pub(
            rb.map(imu, ptp, first_ptp_raw + 10 * SEC, fallback_start + 10 * SEC),
            fallback_start + 10 * SEC,
        );
        assert_eq!(
            rb.map(imu, ptp, 50 * MS, fallback_start + 10 * SEC + 5 * MS).action,
            PacketTimestampAction::DropStale
        );
        expect_pub(
            rb.map(imu, ptp, 55 * MS, fallback_start + 10 * SEC + 10 * MS),
            fallback_start + 10 * SEC + 10 * MS,
        );
        assert!(!rb.faulted());
        let rb_next = rb.map(imu, ptp, 60 * MS, fallback_start + 10 * SEC + 15 * MS);
        expect_pub(rb_next, fallback_start + 10 * SEC + 15 * MS);
        assert_eq!(rb_next.reason, "synchronized");

        // Real 10s gap advances both device and fallback equally.
        let gap = PacketTimestampClock::default();
        expect_pub(gap.map(lidar, ptp, first_ptp_raw, fallback_start), fallback_start);
        expect_pub(
            gap.map(lidar, ptp, first_ptp_raw + 10 * SEC, fallback_start + 10 * SEC),
            fallback_start + 10 * SEC,
        );

        // PTP -> GPS epoch switch and device_ns == 0 re-anchor cleanly onto fallback.
        let src = PacketTimestampClock::default();
        expect_pub(src.map(lidar, ptp, first_ptp_raw, fallback_start), fallback_start);
        expect_pub(
            src.map(lidar, PacketTimestampSource::Gps, first_ptp_raw + 5 * MS, fallback_start + 5 * MS),
            fallback_start + 5 * MS,
        );
        let gps_next = src.map(lidar, PacketTimestampSource::Gps, first_ptp_raw + 10 * MS, fallback_start + 10 * MS);
        expect_pub(gps_next, fallback_start + 10 * MS);
        assert_eq!(gps_next.reason, "synchronized");
        expect_pub(
            src.map(lidar, PacketTimestampSource::Gps, 0, fallback_start + 15 * MS),
            fallback_start + 15 * MS,
        );
        assert!(!src.faulted());

        // Overflow re-anchors onto fallback without emitting u64::MAX or faulting.
        let ovf = PacketTimestampClock::default();
        let near_max = u64::MAX - 2;
        expect_pub(ovf.map(lidar, ptp, 1, near_max), near_max);
        let res = ovf.map(lidar, ptp, 10, near_max);
        expect_pub(res, near_max);
        assert_ne!(res.stamp_ns, u64::MAX);
        assert!(!ovf.faulted());
    }

    // Ported from tests/drivers/cpp/lidar/sdk2_stream/test_replay_deadline_restamper.cpp
    #[test]
    fn replay_deadline_restamper_handles_delay_and_steps() {
        let fake = FakeClock::new(1000 * SEC, 10 * SEC);
        let mut restamper = ReplayDeadlineRestamper::with_clock(fake.clone());

        let first_deadline = fake.steady_ns();
        let first = restamper.stamp_ns(100, first_deadline);
        assert_eq!(first, 1000 * SEC);

        fake.add_realtime(10 * MS as i64);
        fake.add_steady(10 * MS as i64);
        let second_deadline = fake.steady_ns();
        let second = restamper.stamp_ns(110, second_deadline);
        assert_eq!(second - first, 10 * MS);

        // Same source timestamp retains identical output stamp.
        fake.add_realtime(2 * MS as i64);
        fake.add_steady(2 * MS as i64);
        assert_eq!(restamper.stamp_ns(110, second_deadline), second);

        // Processing delay is kept as age.
        let delayed_deadline = fake.steady_ns() - 250 * MS;
        let delayed_now = fake.realtime_ns();
        let delayed = restamper.stamp_ns(120, delayed_deadline);
        assert_eq!(delayed_now - delayed, 250 * MS);

        // Realtime backward step discards future cached value even for same source stamp.
        fake.add_realtime(-(700 * MS as i64));
        fake.add_steady(MS as i64);
        let backward_now = fake.realtime_ns();
        let after_back = restamper.stamp_ns(120, fake.steady_ns());
        assert_eq!(after_back, backward_now);
        assert!(after_back < delayed);

        // Forward step followed immediately.
        fake.add_realtime(3 * SEC as i64);
        fake.add_steady(10 * MS as i64);
        let forward_now = fake.realtime_ns();
        assert_eq!(restamper.stamp_ns(130, fake.steady_ns()), forward_now);
    }

    // Ported from tests/drivers/cpp/lidar/sdk2_stream/test_single_lidar_handle_guard.cpp
    #[test]
    fn single_lidar_handle_guard_rejects_second_device() {
        let guard = SingleLidarHandleGuard::new();
        assert!(guard.accept(2_986_453_184));
        assert!(guard.accept(2_986_453_184));
        assert!(!guard.accept(123_456_789));
        assert!(guard.accept(2_986_453_184));
    }

    // Ported from tests/drivers/cpp/lidar/sdk2_stream/test_stream_exit_state.cpp
    #[test]
    fn stream_exit_state_fault_and_signal_visibility() {
        for _ in 0..256 {
            let state = Arc::new(StreamExitState::new());
            let producer_state = Arc::clone(&state);
            let t = thread::spawn(move || {
                assert!(producer_state.request_timestamp_fault());
            });
            while !state.quit_requested() {
                thread::yield_now();
            }
            let decision = state.snapshot_exit_decision();
            assert!(decision.timestamp_fault);
            assert!(!decision.flush_final_batch);
            assert_eq!(decision.return_code, 1);
            t.join().unwrap();
            assert!(!state.request_timestamp_fault());
        }

        let already = StreamExitState::new();
        assert!(already.request_timestamp_fault());
        let t0 = Instant::now();
        already.wait_for_stop();
        assert!(t0.elapsed() < Duration::from_millis(50));

        let sig_state = Arc::new(StreamExitState::new());
        let sig_clone = Arc::clone(&sig_state);
        let t = thread::spawn(move || {
            thread::sleep(Duration::from_millis(10));
            sig_clone.request_signal_stop();
        });
        let t1 = Instant::now();
        sig_state.wait_for_stop();
        let elapsed = t1.elapsed();
        t.join().unwrap();
        assert!(elapsed < Duration::from_millis(300));
        let clean = sig_state.snapshot_exit_decision();
        assert!(!clean.timestamp_fault);
        assert!(clean.flush_final_batch);
        assert_eq!(clean.return_code, 0);
    }

    // Simulates 2 hours (7,200 s) of +100 ppm and -100 ppm crystal drift across interleaved
    // 200 Hz IMU and 20 Hz LiDAR packets: verifies zero re-anchors, strict monotonicity,
    // and |mapped - fallback| < 50 ms throughout.
    #[test]
    fn crystal_drift_soft_slew() {
        let fallback_start = 1_720_000_000u64 * SEC;
        let device_start = 50_000u64 * SEC;
        let duration_s = 7_200u64;
        let imu_step_ns = 5 * MS;
        let steps = duration_s * (SEC / imu_step_ns);

        for ppm in [100i64, -100i64] {
            let clock = PacketTimestampClock::default();
            let mut prev_imu = 0u64;
            let mut prev_lidar = 0u64;

            for step in 0..=steps {
                let elapsed_ns = step * imu_step_ns;
                let fallback_ns = fallback_start + elapsed_ns;
                let drift_ns = (elapsed_ns as i128 * ppm as i128) / 1_000_000;
                let device_ns = (device_start as i128 + elapsed_ns as i128 + drift_ns) as u64;

                let imu_res = clock.map(
                    PacketTimestampStream::Imu,
                    PacketTimestampSource::Ptp,
                    device_ns,
                    fallback_ns,
                );
                assert_eq!(imu_res.action, PacketTimestampAction::Publish);
                assert_eq!(imu_res.reason, "synchronized", "unexpected reanchor at step={step} ppm={ppm}");
                if step > 0 {
                    assert!(imu_res.stamp_ns > prev_imu, "backward IMU step at step={step} ppm={ppm}");
                }
                assert!(
                    imu_res.stamp_ns.abs_diff(fallback_ns) < 50 * MS,
                    "skew {} ms exceeded 50 ms at step={step} ppm={ppm}",
                    imu_res.stamp_ns.abs_diff(fallback_ns) / MS
                );
                prev_imu = imu_res.stamp_ns;

                if step % 10 == 0 {
                    let lidar_offset = 500_000u64;
                    let lidar_res = clock.map(
                        PacketTimestampStream::Lidar,
                        PacketTimestampSource::Ptp,
                        device_ns + lidar_offset,
                        fallback_ns + lidar_offset,
                    );
                    assert_eq!(lidar_res.action, PacketTimestampAction::Publish);
                    assert_eq!(lidar_res.reason, "synchronized");
                    if step > 0 {
                        assert!(lidar_res.stamp_ns > prev_lidar);
                    }
                    assert!(lidar_res.stamp_ns.abs_diff(fallback_ns + lidar_offset) < 50 * MS);
                    prev_lidar = lidar_res.stamp_ns;
                }
            }
        }
    }

    // Re-anchoring while fallback trails the last emitted stamp must stay strictly monotonic
    // across both LiDAR and IMU streams so ImuRateLimiter does not drop an IMU window.
    #[test]
    fn reanchor_preserves_monotonicity() {
        let lidar = PacketTimestampStream::Lidar;
        let imu = PacketTimestampStream::Imu;
        let ptp = PacketTimestampSource::Ptp;
        let gps = PacketTimestampSource::Gps;
        let fallback_start = 1_720_000_000u64 * SEC;
        let dev_start = 10_000u64 * SEC;
        let gps_start = 20_000u64 * SEC;

        let clock = PacketTimestampClock::default();
        let limiter = ImuRateLimiter::from_hz(200.0);

        let r0 = clock.map(lidar, ptp, dev_start, fallback_start);
        assert_eq!(r0.action, PacketTimestampAction::Publish);
        let r1 = clock.map(lidar, ptp, dev_start + 100 * MS, fallback_start + 10 * MS);
        assert_eq!(r1.action, PacketTimestampAction::Publish);
        let pre_imu = clock.map(imu, ptp, dev_start + 95 * MS, fallback_start + 11 * MS);
        assert_eq!(pre_imu.action, PacketTimestampAction::Publish);
        assert!(limiter.should_emit(pre_imu.stamp_ns));

        // Fallback (F0 + 15 ms) is ~85 ms behind r1.stamp_ns (~F0 + 100 ms); re-anchor must not jump backward.
        let reanchored = clock.map(lidar, gps, gps_start, fallback_start + 15 * MS);
        assert_eq!(reanchored.action, PacketTimestampAction::Publish);
        assert_eq!(reanchored.reason, "device_timestamp_source_changed");
        assert!(reanchored.stamp_ns >= r1.stamp_ns + 1);

        let post_imu = clock.map(imu, gps, gps_start + 5 * MS, fallback_start + 20 * MS);
        assert_eq!(post_imu.action, PacketTimestampAction::Publish);
        assert_eq!(post_imu.reason, "synchronized");
        assert!(post_imu.stamp_ns > pre_imu.stamp_ns);
        assert!(limiter.should_emit(post_imu.stamp_ns));

        let post_lidar = clock.map(lidar, gps, gps_start + 10 * MS, fallback_start + 25 * MS);
        assert_eq!(post_lidar.action, PacketTimestampAction::Publish);
        assert_eq!(post_lidar.reason, "synchronized");
        assert!(post_lidar.stamp_ns > reanchored.stamp_ns);
    }

    // TIME_TYPE_NO_SYNC with nonzero hardware timestamp_ns preserves exact point/IMU delta
    // timing across 15 ms host recv jitter while falling back cleanly when device_ns == 0.
    #[test]
    fn device_internal_jitter() {
        let lidar = PacketTimestampStream::Lidar;
        let imu = PacketTimestampStream::Imu;
        let internal = PacketTimestampSource::DeviceInternal;
        let f0 = 1_720_000_000u64 * SEC;
        let d0 = 42u64 * SEC;

        let clock = PacketTimestampClock::default();
        let p0 = clock.map(lidar, internal, d0, f0);
        assert_eq!(p0.action, PacketTimestampAction::Publish);
        assert_eq!(p0.stamp_ns, f0);

        // IMU hardware stamp is +5 ms after LiDAR, but OS recv_from delivers it 15 ms late (+20 ms).
        let i0 = clock.map(imu, internal, d0 + 5 * MS, f0 + 20 * MS);
        assert_eq!(i0.action, PacketTimestampAction::Publish);
        assert_eq!(i0.reason, "synchronized");
        let delta_ns = i0.stamp_ns - p0.stamp_ns;
        // Max soft-slew over 5 ms at 500 ppm is 2.5 us (vs 15,000 us recv jitter).
        assert!(
            delta_ns.abs_diff(5 * MS) <= 5_000,
            "expected ~5 ms delta, got {} ns",
            delta_ns
        );

        // Next LiDAR arrives at +10 ms hardware with zero jitter; delta from i0 stays ~5 ms.
        let p1 = clock.map(lidar, internal, d0 + 10 * MS, f0 + 20 * MS);
        assert_eq!(p1.action, PacketTimestampAction::Publish);
        assert!((p1.stamp_ns - i0.stamp_ns).abs_diff(5 * MS) <= 5_000);

        // Earlier IMU sample (+8 ms) arriving after p1 (+10 ms) with 15 ms delay keeps exact delta.
        let i1 = clock.map(imu, internal, d0 + 8 * MS, f0 + 23 * MS);
        assert_eq!(i1.action, PacketTimestampAction::Publish);
        assert_eq!(p1.stamp_ns - i1.stamp_ns, 2 * MS);

        // Fallback cleanly when device_ns == 0, and re-anchor cleanly when PTP locks later.
        let z = clock.map(lidar, internal, 0, f0 + 30 * MS);
        assert_eq!(z.action, PacketTimestampAction::Publish);
        assert_eq!(z.reason, "device_timestamp_zero");
        let ptp = clock.map(lidar, PacketTimestampSource::Ptp, 9_000 * SEC, f0 + 35 * MS);
        assert_eq!(ptp.action, PacketTimestampAction::Publish);
        assert!(ptp.stamp_ns > z.stamp_ns);
    }
}
