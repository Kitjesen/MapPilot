//! Pure-Rust Zenoh MCAP v0 recorder, safe replay engine (`ltplay`), and live bus observer.
//!
//! Replaces C++ `recorder_main.cpp`, `player_main.cpp`, and `observer_main.cpp` on top of
//! `lingtu_recording_core_rs` (MCAP v0 + CRC32 + allowlist) and `lingtu_zenoh_bus` (Zenoh 1.x + SHM).

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_recording_core_rs::mcap::{read_mcap_file, ParsedMcap};
use lingtu_recording_core_rs::mcap_session::{ChannelDefinition, McapSessionWriter, MCAP_PROFILE};
use lingtu_recording_core_rs::recording_core::{
    is_sensor_replay_topic, recording_executable_path, replay_offset_ns, resolve_recording_idl,
    validate_replay_domain, BoundedMessageQueue, RecordedMessage,
};
use lingtu_zenoh_bus::generated::topics::{self, TopicContract};
use lingtu_zenoh_bus::session::scoped_key;
use lingtu_zenoh_bus::{BusPublisher, BusSession, BusSubscriber};
use zenoh::Wait;
pub mod export;
pub mod history;
pub mod preview;
pub mod scene;

pub mod events;
pub mod incident;
pub mod segments;
#[cfg(unix)]
pub mod camera_linux;

use events::{is_event_topic, EventDetector};
use segments::SegmentWriter;

pub const DEFAULT_RECORDING_TOPICS: &[&str] = &[
    "/lidar/raw_frame",
    "/imu/raw",
    "/slam/odometry",
    "/slam/registered_cloud",
    "/gnss/fix",
    "/gnss/odom",
    "/gnss/heading",
    "/gnss/status",
];

const RAW_ESTIMATOR_TOPICS: &[&str] = &[
    "/imu/raw",
    "/lidar/raw_frame",
    "/gnss/fix",
    "/gnss/odom",
    "/gnss/heading",
    "/gnss/status",
];

fn now_unix_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

/// Civil-from-days (Howard Hinnant) UTC formatting without a date crate.
pub fn unix_secs_to_utc(secs: u64) -> (i64, u32, u32, u32, u32, u32) {
    let days = (secs / 86_400) as i64;
    let rem = secs % 86_400;
    let (hour, min, sec) = ((rem / 3600) as u32, ((rem % 3600) / 60) as u32, (rem % 60) as u32);
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = (yoe as i64) + era * 400 + i64::from(m <= 2);
    (y, m as u32, d as u32, hour, min, sec)
}

pub fn json_escape(input: &str) -> String {
    let mut out = String::with_capacity(input.len() + 2);
    out.push('"');
    for ch in input.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                use std::fmt::Write as _;
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

pub fn find_topic_contract(name: &str) -> Option<&'static TopicContract> {
    let trimmed = name.trim();
    if trimmed.is_empty() {
        return None;
    }
    let with_slash = if trimmed.starts_with('/') {
        trimmed.to_owned()
    } else if let Some(rest) = trimmed.strip_prefix("rt/") {
        format!("/{rest}")
    } else {
        format!("/{trimmed}")
    };
    let wire_candidate = if trimmed.starts_with("rt/") {
        trimmed.to_owned()
    } else {
        format!("rt/{}", trimmed.trim_start_matches('/'))
    };
    topics::ALL_TOPICS
        .iter()
        .find(|c| c.topic == trimmed || c.topic == with_slash || c.wire_key == trimmed || c.wire_key == wire_candidate)
}

pub fn default_idl_path(invocation: &Path) -> Result<PathBuf, String> {
    let exe = recording_executable_path(invocation).map_err(|e| e.message().to_owned())?;
    let fallback = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../../message/idl/messages.idl");
    resolve_recording_idl(&exe, &fallback).map_err(|e| e.message().to_owned())
}

fn channel_def(c: &TopicContract) -> ChannelDefinition {
    ChannelDefinition {
        canonical_topic: c.topic.to_owned(),
        wire_topic: c.wire_key.to_owned(),
        idl_type: c.idl_type.to_owned(),
        qos_profile: format!("{:?}", c.qos),
    }
}

#[derive(Clone, Debug)]
pub struct RecordOptions {
    pub output: PathBuf,
    pub idl_path: Option<PathBuf>,
    pub domain_id: i32,
    pub seconds: f64,
    pub queue_bytes: usize,
    pub chunk_bytes: u64,
    pub topics: Vec<String>,
    pub required_topics: Vec<String>,
    /// Subscribe using Zenoh wildcard `lt/<domain>/rt/**` covering all known LingTu topics.
    pub wildcard_all: bool,
    /// Rotate into `output` as a directory of segments of this length; 0 writes one file.
    pub segment_seconds: f64,
    /// Oldest segments are deleted beyond this many bytes; 0 keeps all.
    pub retain_bytes: u64,
    /// Append detected navigation/driver events here as JSON lines.
    pub events_path: Option<PathBuf>,
    /// When this file appears the open segment is committed, then the file is removed.
    pub rotate_file: Option<PathBuf>,
}

impl Default for RecordOptions {
    fn default() -> Self {
        Self {
            output: PathBuf::new(),
            idl_path: None,
            domain_id: 0,
            seconds: 0.0,
            queue_bytes: 256 * 1024 * 1024,
            chunk_bytes: 4 * 1024 * 1024,
            topics: Vec::new(),
            required_topics: Vec::new(),
            wildcard_all: false,
            segment_seconds: 0.0,
            retain_bytes: 0,
            events_path: None,
            rotate_file: None,
        }
    }
}

#[derive(Clone, Debug)]
pub struct RecordSummary {
    pub output_path: PathBuf,
    pub per_topic_counts: BTreeMap<String, u64>,
    pub captured_total: u64,
    pub dropped_messages: u64,
    pub queue_high_watermark_bytes: usize,
}

pub fn record_session(
    options: &RecordOptions,
    stop_flag: Arc<AtomicBool>,
) -> Result<RecordSummary, String> {
    if options.output.as_os_str().is_empty() {
        return Err("--output is required".into());
    }
    if options.seconds < 0.0 || !options.seconds.is_finite() {
        return Err("--seconds must be finite and non-negative".into());
    }
    if !(0..=232).contains(&options.domain_id) {
        return Err("DDS domain must be between 0 and 232".into());
    }

    let idl_path = match &options.idl_path {
        Some(p) => p.clone(),
        None => default_idl_path(Path::new("lingtu_dds_recorder"))?,
    };
    let idl_schema = fs::read_to_string(&idl_path)
        .map_err(|e| format!("failed to read IDL {}: {e}", idl_path.display()))?;

    let contracts: Vec<&'static TopicContract> = if options.wildcard_all {
        topics::ALL_TOPICS.iter().collect()
    } else if options.topics.is_empty() {
        DEFAULT_RECORDING_TOPICS
            .iter()
            .map(|t| {
                find_topic_contract(t)
                    .ok_or_else(|| format!("default recording topic missing from catalog: {t}"))
            })
            .collect::<Result<Vec<_>, _>>()?
    } else {
        let mut seen = HashSet::new();
        let mut out = Vec::with_capacity(options.topics.len());
        for t in &options.topics {
            let c = find_topic_contract(t)
                .ok_or_else(|| format!("topic is not in the native recording catalog: {t}"))?;
            if seen.insert(c.wire_key) {
                out.push(c);
            }
        }
        out
    };

    let required_contracts: Vec<&'static TopicContract> = options
        .required_topics
        .iter()
        .map(|t| {
            let c = find_topic_contract(t)
                .ok_or_else(|| format!("required topic is not in catalog: {t}"))?;
            if !contracts.iter().any(|sel| sel.wire_key == c.wire_key) {
                return Err(format!("required topic was not selected for recording: {t}"));
            }
            Ok(c)
        })
        .collect::<Result<Vec<_>, _>>()?;

    let channels: Vec<ChannelDefinition> = contracts.iter().map(|c| channel_def(c)).collect();
    let segmented = options.segment_seconds > 0.0;
    let mut storage = if segmented {
        Storage::Segments(SegmentWriter::new(
            options.output.clone(),
            idl_schema,
            channels,
            options.chunk_bytes,
            options.segment_seconds,
            options.retain_bytes,
        )?)
    } else {
        Storage::Single(
            McapSessionWriter::open(options.output.clone(), idl_schema, channels, options.chunk_bytes)
                .map_err(|e| e.message().to_owned())?,
        )
    };
    let queue = Arc::new(
        BoundedMessageQueue::new(options.queue_bytes).map_err(|e| e.message().to_owned())?,
    );

    let rotate_requested = Arc::new(AtomicBool::new(false));
    let writer_done = Arc::new(AtomicBool::new(false));
    if let Some(path) = options.rotate_file.clone() {
        let flag = Arc::clone(&rotate_requested);
        let done = Arc::clone(&writer_done);
        thread::spawn(move || {
            while !done.load(Ordering::Relaxed) {
                if path.exists() {
                    flag.store(true, Ordering::SeqCst);
                }
                thread::sleep(Duration::from_millis(50));
            }
        });
    }

    let writer_queue = Arc::clone(&queue);
    let writer_stop = Arc::clone(&stop_flag);
    let rotate_file = options.rotate_file.clone();
    const MAX_EVENTS_BYTES: u64 = 16 * 1024 * 1024;
    let events_path = options.events_path.clone();
    let mut events_bytes: u64 = events_path
        .as_ref()
        .and_then(|p| fs::metadata(p).ok())
        .map(|m| m.len())
        .unwrap_or(0);
    let mut events_out = match &events_path {
        Some(path) => Some(
            fs::OpenOptions::new()
                .create(true)
                .append(true)
                .open(path)
                .map_err(|e| format!("failed to open events file {}: {e}", path.display()))?,
        ),
        None => None,
    };
    let writer_handle = thread::spawn(move || -> Result<Storage, String> {
        struct SetOnDrop(Arc<AtomicBool>);
        impl Drop for SetOnDrop {
            fn drop(&mut self) {
                self.0.store(true, Ordering::SeqCst);
            }
        }
        let _done = SetOnDrop(writer_done);
        let mut detector = EventDetector::default();
        while let Some(msg) = writer_queue.pop() {
            if rotate_requested.swap(false, Ordering::SeqCst) {
                if let Storage::Segments(segments) = &mut storage {
                    segments.rotate()?;
                }
                if let Some(path) = &rotate_file {
                    let _ = fs::remove_file(path);
                }
            }
            if events_out.is_some() && is_event_topic(&msg.wire_topic) {
                for event in detector.observe(&msg.wire_topic, msg.log_time_ns, &msg.payload) {
                    use std::io::Write as _;
                    let line = event.to_json_line();
                    if events_bytes.saturating_add(line.len() as u64) > MAX_EVENTS_BYTES {
                        if let Some(path) = &events_path {
                            events_out = None;
                            let prev = PathBuf::from(format!("{}.prev", path.display()));
                            let _ = fs::rename(path, &prev);
                            if let Ok(reopened) = fs::OpenOptions::new()
                                .create(true)
                                .write(true)
                                .truncate(true)
                                .open(path)
                            {
                                events_out = Some(reopened);
                                events_bytes = 0;
                            }
                        }
                    }
                    if let Some(out) = events_out.as_mut() {
                        out.write_all(line.as_bytes())
                            .map_err(|e| format!("failed to append event: {e}"))?;
                        events_bytes = events_bytes.saturating_add(line.len() as u64);
                    }
                }
            }
            if let Err(e) = storage.write(&msg) {
                writer_stop.store(true, Ordering::Relaxed);
                return Err(e);
            }
        }
        Ok(storage)
    });

    let mut per_topic_counts: BTreeMap<String, u64> = contracts
        .iter()
        .map(|c| (c.topic.to_owned(), 0u64))
        .collect();
    let mut capture_err: Option<String> = None;

    let session_res = BusSession::open(options.domain_id, None);
    match session_res {
        Err(e) => capture_err = Some(e),
        Ok(session) => {
            let deadline = if options.seconds > 0.0 {
                Some(Instant::now() + Duration::from_secs_f64(options.seconds))
            } else {
                None
            };

            if options.wildcard_all {
                // Native Zenoh key-expression wildcard capture (`lt/<domain>/rt/**`).
                let prefix = format!("lt/{}/", options.domain_id);
                let pattern = scoped_key(options.domain_id, "rt/**");
                let known_wires: HashMap<&'static str, &'static TopicContract> =
                    contracts.iter().map(|&c| (c.wire_key, c)).collect();
                let seq_map = Arc::new(std::sync::Mutex::new(HashMap::<String, u32>::new()));
                let count_map = Arc::new(std::sync::Mutex::new(BTreeMap::<String, u64>::new()));
                let q_cb = Arc::clone(&queue);
                let seq_cb = Arc::clone(&seq_map);
                let cnt_cb = Arc::clone(&count_map);
                let sub_res = session
                    .inner()
                    .declare_subscriber(pattern.as_str())
                    .callback(move |sample| {
                        let key_str = sample.key_expr().as_str();
                        let Some(wire_key) = key_str.strip_prefix(&prefix) else {
                            return;
                        };
                        let Some(contract) = known_wires.get(wire_key) else {
                            return;
                        };
                        let payload = sample.payload().to_bytes().into_owned();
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
                        let seq = {
                            let mut g = seq_cb.lock().unwrap_or_else(|e| e.into_inner());
                            let entry = g.entry(wire_key.to_owned()).or_insert(0);
                            *entry = entry.wrapping_add(1);
                            *entry
                        };
                        {
                            let mut cg = cnt_cb.lock().unwrap_or_else(|e| e.into_inner());
                            *cg.entry(contract.topic.to_owned()).or_insert(0) += 1;
                        }
                        q_cb.try_push(RecordedMessage {
                            wire_topic: wire_key.to_owned(),
                            log_time_ns: recv_ns,
                            publish_time_ns: source_ns,
                            sequence: seq,
                            payload,
                        });
                    })
                    .wait();
                match sub_res {
                    Err(e) => capture_err = Some(format!("wildcard subscriber({pattern}) failed: {e}")),
                    Ok(sub) => {
                        while !stop_flag.load(Ordering::Relaxed) {
                            if let Some(dl) = deadline {
                                if Instant::now() >= dl {
                                    break;
                                }
                            }
                            thread::sleep(Duration::from_millis(5));
                        }
                        let _ = sub.undeclare().wait();
                        let cg = count_map.lock().unwrap_or_else(|e| e.into_inner());
                        for (k, v) in cg.iter() {
                            per_topic_counts.insert(k.clone(), *v);
                        }
                    }
                }
            } else {
                struct SubState {
                    contract: &'static TopicContract,
                    sub: BusSubscriber,
                    seq: u32,
                    captured: u64,
                }
                let mut subs = Vec::with_capacity(contracts.len());
                for &c in &contracts {
                    match session.declare_subscriber(c.wire_key, c.qos) {
                        Ok(sub) => subs.push(SubState {
                            contract: c,
                            sub,
                            seq: 0,
                            captured: 0,
                        }),
                        Err(e) => {
                            capture_err = Some(e);
                            break;
                        }
                    }
                }
                if capture_err.is_none() {
                    while !stop_flag.load(Ordering::Relaxed) {
                        if let Some(dl) = deadline {
                            if Instant::now() >= dl {
                                break;
                            }
                        }
                        let mut any = false;
                        for st in &mut subs {
                            while let Some(sample) = st.sub.take() {
                                any = true;
                                st.seq = st.seq.wrapping_add(1);
                                st.captured += 1;
                                queue.try_push(RecordedMessage {
                                    wire_topic: st.contract.wire_key.to_owned(),
                                    log_time_ns: sample.recv_ns,
                                    publish_time_ns: sample.source_ns,
                                    sequence: st.seq,
                                    payload: sample.into_vec(),
                                });
                            }
                        }
                        if !any {
                            thread::sleep(Duration::from_millis(2));
                        }
                    }
                    for st in &subs {
                        per_topic_counts.insert(st.contract.topic.to_owned(), st.captured);
                    }
                }
            }
        }
    }

    queue.close();
    let writer_res = writer_handle
        .join()
        .map_err(|_| "MCAP writer thread panicked".to_owned())?;

    if let Some(err) = capture_err {
        return Err(err);
    }
    let storage = writer_res?;

    let captured_total: u64 = per_topic_counts.values().sum();
    if captured_total == 0 {
        return Err("no sensor samples were captured".into());
    }
    for req in &required_contracts {
        if per_topic_counts.get(req.topic).copied().unwrap_or(0) == 0 {
            return Err(format!(
                "required recording topic captured no samples: {}",
                req.topic
            ));
        }
    }
    if queue.dropped_messages() != 0 && !segmented {
        return Err(format!(
            "bounded queue dropped {} messages; final MCAP was not published",
            queue.dropped_messages()
        ));
    }

    let output_path = storage.finish()?;
    Ok(RecordSummary {
        output_path,
        per_topic_counts,
        captured_total,
        dropped_messages: queue.dropped_messages(),
        queue_high_watermark_bytes: queue.high_watermark_bytes(),
    })
}

enum Storage {
    Single(McapSessionWriter),
    Segments(SegmentWriter),
}

impl Storage {
    fn write(&mut self, msg: &RecordedMessage) -> Result<(), String> {
        match self {
            Storage::Single(w) => w.write(msg).map_err(|e| e.message().to_owned()),
            Storage::Segments(w) => w.write(msg),
        }
    }

    fn finish(self) -> Result<PathBuf, String> {
        match self {
            Storage::Single(mut w) => {
                w.commit().map_err(|e| e.message().to_owned())?;
                Ok(w.final_path().to_path_buf())
            }
            Storage::Segments(mut w) => {
                w.rotate()?;
                Ok(w.directory().to_path_buf())
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct ChannelInfo {
    pub wire_topic: String,
    pub canonical_topic: String,
    pub idl_type: String,
    pub message_count: u64,
    pub replayable: bool,
}

#[derive(Clone, Debug)]
pub struct McapInfo {
    pub path: PathBuf,
    pub profile: String,
    pub message_count: u64,
    pub start_time_ns: u64,
    pub end_time_ns: u64,
    pub duration_s: f64,
    pub channels: Vec<ChannelInfo>,
}

pub fn resolve_playback_input(input: &Path, prefer_raw_inputs: bool) -> PathBuf {
    if input.is_dir() {
        return input.join("dds").join("sensors.mcap");
    }
    if prefer_raw_inputs && input.parent().map_or(true, |p| p.as_os_str().is_empty()) && !input.exists() {
        let root = std::env::var("LINGTU_RECORDING_ROOT")
            .ok()
            .filter(|s| !s.is_empty())
            .map(PathBuf::from)
            .or_else(|| {
                std::env::var("HOME")
                    .or_else(|_| std::env::var("USERPROFILE"))
                    .ok()
                    .map(|h| PathBuf::from(h).join("data").join("lingtu").join("recordings"))
            });
        if let Some(root_dir) = root {
            let candidate = root_dir.join(input).join("dds").join("sensors.mcap");
            if candidate.is_file() {
                return candidate;
            }
        }
    }
    input.to_path_buf()
}

pub fn inspect_mcap(path: &Path) -> Result<McapInfo, String> {
    let parsed: ParsedMcap = read_mcap_file(path)?;
    let mut counts: HashMap<u16, u64> = HashMap::new();
    let mut start_ns = u64::MAX;
    let mut end_ns = 0u64;
    for msg in &parsed.messages {
        *counts.entry(msg.channel_id).or_insert(0) += 1;
        start_ns = start_ns.min(msg.log_time);
        end_ns = end_ns.max(msg.log_time);
    }
    if parsed.messages.is_empty() {
        start_ns = 0;
    }
    let mut channels = Vec::new();
    for (id, ch) in &parsed.channels {
        let canonical = ch
            .metadata
            .get("lingtu.canonical_topic")
            .cloned()
            .unwrap_or_else(|| {
                find_topic_contract(&ch.topic)
                    .map(|c| c.topic.to_owned())
                    .unwrap_or_else(|| ch.topic.clone())
            });
        let idl_type = ch
            .metadata
            .get("lingtu.idl_type")
            .cloned()
            .or_else(|| parsed.schemas.get(&ch.schema_id).map(|s| s.name.clone()))
            .unwrap_or_default();
        let count = counts.get(id).copied().unwrap_or(0);
        let replayable = is_sensor_replay_topic(&canonical) || is_sensor_replay_topic(&ch.topic);
        channels.push(ChannelInfo {
            wire_topic: ch.topic.clone(),
            canonical_topic: canonical,
            idl_type,
            message_count: count,
            replayable,
        });
    }
    channels.sort_by(|a, b| a.canonical_topic.cmp(&b.canonical_topic));
    let duration_s = if end_ns > start_ns {
        (end_ns - start_ns) as f64 / 1e9
    } else {
        0.0
    };
    Ok(McapInfo {
        path: path.to_path_buf(),
        profile: parsed.header.profile,
        message_count: parsed.messages.len() as u64,
        start_time_ns: start_ns,
        end_time_ns: end_ns,
        duration_s,
        channels,
    })
}

pub fn format_mcap_info_json(info: &McapInfo) -> String {
    // Field names match the established player contract read by Gateway/Web.
    let mut out = String::new();
    use std::fmt::Write as _;
    let _ = write!(
        out,
        "{{\"version\":1,\"ok\":true,\"path\":{},\"profile\":{},\"message_count\":{},\"start_time_ns\":{},\"end_time_ns\":{},\"duration_ns\":{},\"topics\":[",
        json_escape(&info.path.display().to_string()),
        json_escape(&info.profile),
        info.message_count,
        info.start_time_ns,
        info.end_time_ns,
        info.end_time_ns.saturating_sub(info.start_time_ns),
    );
    for (idx, ch) in info.channels.iter().enumerate() {
        if idx > 0 {
            out.push(',');
        }
        let _ = write!(
            out,
            "{{\"topic\":{},\"dds_topic\":{},\"type_name\":{},\"message_count\":{},\"replayable\":{}}}",
            json_escape(&ch.canonical_topic),
            json_escape(&ch.wire_topic),
            json_escape(&ch.idl_type),
            ch.message_count,
            ch.replayable
        );
    }
    out.push_str("]}");
    out
}

#[derive(Clone, Debug)]
pub struct ReplayOptions {
    pub input: PathBuf,
    pub domain_id: i32,
    pub rate: f64,
    pub allow_live_domain: bool,
    pub dry_run: bool,
    pub prefer_raw_inputs: bool,
    pub topics: Vec<String>,
}

impl Default for ReplayOptions {
    fn default() -> Self {
        Self {
            input: PathBuf::new(),
            domain_id: 84,
            rate: 1.0,
            allow_live_domain: false,
            dry_run: false,
            prefer_raw_inputs: false,
            topics: Vec::new(),
        }
    }
}

#[derive(Clone, Debug)]
pub struct ReplaySummary {
    pub replayed: u64,
    pub skipped_record_only: u64,
    pub domain_id: i32,
    pub rate: f64,
    pub dry_run: bool,
}

pub fn replay_session(options: &ReplayOptions) -> Result<ReplaySummary, String> {
    if !options.dry_run {
        let domain_err = validate_replay_domain(options.domain_id, options.allow_live_domain);
        if !domain_err.is_empty() {
            return Err(domain_err);
        }
    }
    if !options.rate.is_finite() || options.rate <= 0.0 {
        return Err("--rate must be finite and positive".into());
    }

    let resolved = resolve_playback_input(&options.input, options.prefer_raw_inputs);
    let parsed = read_mcap_file(&resolved)?;
    if parsed.header.profile != MCAP_PROFILE {
        return Err(format!(
            "unexpected MCAP profile '{}' (expected '{MCAP_PROFILE}')",
            parsed.header.profile
        ));
    }

    // Validate all channels and determine requested topic filter.
    let mut explicit_wires: HashSet<&'static str> = HashSet::new();
    for topic in &options.topics {
        let contract = find_topic_contract(topic)
            .ok_or_else(|| format!("replay topic is not in catalog: {topic}"))?;
        if !is_sensor_replay_topic(contract.wire_key) {
            return Err(format!(
                "topic is excluded from sensor replay allowlist: {}",
                contract.topic
            ));
        }
        explicit_wires.insert(contract.wire_key);
    }

    // `ltplay` prefers raw estimator inputs when present so old SLAM outputs don't collide.
    let use_raw_only = options.prefer_raw_inputs
        && explicit_wires.is_empty()
        && parsed.channels.values().any(|ch| {
            find_topic_contract(&ch.topic)
                .map(|c| RAW_ESTIMATOR_TOPICS.contains(&c.topic))
                .unwrap_or(false)
        });

    let mut messages = parsed.messages;
    messages.sort_by_key(|m| m.log_time);

    let session = if options.dry_run {
        None
    } else {
        Some(BusSession::open(options.domain_id, None)?)
    };
    let mut publishers: HashMap<String, BusPublisher> = HashMap::new();
    let mut replayed = 0u64;
    let mut skipped_record_only = 0u64;
    let mut base_log_time = 0u64;
    let mut replay_start = Instant::now();

    for msg in &messages {
        let Some(ch) = parsed.channels.get(&msg.channel_id) else {
            return Err(format!("MCAP message references missing channel {}", msg.channel_id));
        };
        if ch.message_encoding != "cdr" {
            return Err(format!("MCAP channel {} is not native cdr", ch.topic));
        }
        let Some(contract) = find_topic_contract(&ch.topic) else {
            return Err(format!("MCAP contains unknown topic: {}", ch.topic));
        };
        if msg.data.len() < 4 {
            return Err(format!("MCAP CDR payload is truncated on {}", ch.topic));
        }

        if !is_sensor_replay_topic(contract.wire_key) {
            skipped_record_only += 1;
            if options.dry_run {
                replayed += 1;
            }
            continue;
        }
        if !explicit_wires.is_empty() && !explicit_wires.contains(contract.wire_key) {
            continue;
        }
        if use_raw_only && !RAW_ESTIMATOR_TOPICS.contains(&contract.topic) {
            continue;
        }

        if let Some(ref sess) = session {
            if !publishers.contains_key(contract.wire_key) {
                let pub_handle = sess.declare_publisher(contract.wire_key, contract.qos)?;
                publishers.insert(contract.wire_key.to_owned(), pub_handle);
            }
            if base_log_time == 0 {
                base_log_time = msg.log_time;
                replay_start = Instant::now();
            }
            let offset_ns = replay_offset_ns(base_log_time, msg.log_time, options.rate)
                .map_err(|e| e.message().to_owned())?;
            let target = replay_start + Duration::from_nanos(offset_ns);
            let now = Instant::now();
            if target > now {
                thread::sleep(target - now);
            }
            let writer = &publishers[contract.wire_key];
            writer.publish_bytes_with_timestamp(&msg.data, msg.publish_time)?;
        }
        replayed += 1;
    }

    if replayed == 0 {
        return Err("no selected messages were found in the MCAP".into());
    }

    Ok(ReplaySummary {
        replayed,
        skipped_record_only,
        domain_id: options.domain_id,
        rate: options.rate,
        dry_run: options.dry_run,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_zenoh_bus::generated::messages as msg;
    use lingtu_zenoh_bus::CdrEncode;

    // Verify GNSS fix/heading/status record into MCAP, decode in numeric preview,
    // and survive ltplay raw-estimator replay while old SLAM odometry is skipped.
    #[test]
    fn gnss_mcap_preview_and_replay() {
        let dir = std::env::temp_dir().join(format!(
            "lt_gnss_rec_test_{}_{}",
            std::process::id(),
            now_unix_ns()
        ));
        fs::create_dir_all(&dir).unwrap();
        let mcap_path = dir.join("sensors.mcap");

        let selected = [
            "/imu/raw",
            "/lidar/raw_frame",
            "/gnss/fix",
            "/gnss/heading",
            "/gnss/status",
            "/slam/odometry",
        ];
        let channels: Vec<ChannelDefinition> = selected
            .iter()
            .map(|t| channel_def(find_topic_contract(t).expect(t)))
            .collect();
        let idl = "module lingtu { module dds {}; };".to_owned();

        let fix_bytes = msg::GnssFix {
            latitude: 31.2304,
            longitude: 121.4737,
            altitude: 12.5,
            fix_type: 4,
            num_sat: 24,
            num_sat_used: 18,
            hdop: 0.7,
            rtcm_age_s: 0.4,
            ..Default::default()
        }
        .encode_cdr();
        let heading_bytes = msg::GnssHeading {
            yaw_enu_rad: 0.5,
            yaw_std_rad: 0.01,
            heading_deg: 61.3,
            pitch_rad: 0.02,
            baseline_m: 0.48,
            heading_fix_type: 4,
            num_sat: 20,
            num_sat_used: 16,
            rtcm_age_s: 0.4,
            valid: true,
            ..Default::default()
        }
        .encode_cdr();
        let status_bytes = msg::GnssStatus {
            device: "/dev/ttyUSB0".into(),
            fix_type: 4,
            link_ok: true,
            rtk: true,
            num_sat: 24,
            num_sat_used: 18,
            hdop: 0.7,
            rtcm_age_s: 0.4,
            ..Default::default()
        }
        .encode_cdr();
        let imu_bytes = msg::Imu::default().encode_cdr();
        let odom_bytes = msg::Odometry::default().encode_cdr();

        let fix_prev = preview::numeric_preview("lingtu.dds.GnssFix", &fix_bytes).unwrap();
        assert!(fix_prev.values.iter().any(|(k, v)| k == "hdop" && *v == Some(0.7)));
        let hdg_prev = preview::numeric_preview("lingtu.dds.GnssHeading", &heading_bytes).unwrap();
        assert!(hdg_prev.values.iter().any(|(k, v)| k == "baseline_m" && *v == Some(0.48)));
        assert!(hdg_prev.values.iter().any(|(k, v)| k == "valid" && *v == Some(1.0)));
        let st_prev = preview::numeric_preview("lingtu.dds.GnssStatus", &status_bytes).unwrap();
        assert!(st_prev.values.iter().any(|(k, v)| k == "rtk" && *v == Some(1.0)));

        let mut writer = McapSessionWriter::open(mcap_path.clone(), idl, channels, 64 * 1024).unwrap();
        let samples = [
            ("rt/imu/raw", 1_000_000u64, imu_bytes),
            ("rt/gnss/fix", 2_000_000, fix_bytes),
            ("rt/gnss/heading", 3_000_000, heading_bytes),
            ("rt/gnss/status", 4_000_000, status_bytes),
            ("rt/slam/odometry", 5_000_000, odom_bytes),
        ];
        for (idx, (wire, ts, payload)) in samples.into_iter().enumerate() {
            writer
                .write(&RecordedMessage {
                    wire_topic: wire.to_owned(),
                    log_time_ns: ts,
                    publish_time_ns: ts,
                    sequence: (idx + 1) as u32,
                    payload,
                })
                .unwrap();
        }
        writer.commit().unwrap();

        let info = inspect_mcap(&mcap_path).unwrap();
        for gnss_topic in ["/gnss/fix", "/gnss/heading", "/gnss/status"] {
            let ch = info.channels.iter().find(|c| c.canonical_topic == gnss_topic).unwrap();
            assert!(ch.replayable, "{gnss_topic} must be replayable");
            assert_eq!(ch.message_count, 1);
        }

        // With `prefer_raw_inputs = true` (`ltplay`), IMU + all 3 GNSS topics replay while
        // `/slam/odometry` is skipped so live SLAM does not collide with recorded estimates.
        let summary = replay_session(&ReplayOptions {
            input: mcap_path,
            dry_run: true,
            prefer_raw_inputs: true,
            ..ReplayOptions::default()
        })
        .unwrap();
        assert_eq!(summary.replayed, 4);
        assert_eq!(summary.skipped_record_only, 0);

        let _ = fs::remove_dir_all(&dir);
    }
}
