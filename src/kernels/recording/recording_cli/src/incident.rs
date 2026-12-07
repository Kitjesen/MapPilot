//! Copies a blackbox time window into an ordinary completed recording session,
//! so incidents open in the same history viewer as manual recordings.

use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};

use lingtu_recording_core_rs::mcap::read_mcap_file;
use lingtu_recording_core_rs::mcap_session::{ChannelDefinition, McapSessionWriter};
use lingtu_recording_core_rs::recording_core::RecordedMessage;
use lingtu_recording_core_rs::recording_manager::{
    write_manifest, RecordingChildStatus, RecordingContext, RecordingIncident, RecordingState,
    RecordingStatus,
};

use crate::events::RecordingEvent;
use crate::segments::list_segments;

pub struct IncidentWindow<'a> {
    /// Blackbox session directory holding `dds/segments` and `events.jsonl`.
    pub source: &'a Path,
    pub source_session_id: &'a str,
    pub context: RecordingContext,
    pub event: &'a RecordingEvent,
    pub from_ns: u64,
    pub to_ns: u64,
}

#[derive(Debug)]
pub struct IncidentSummary {
    pub session_id: String,
    pub directory: PathBuf,
    pub messages: u64,
    pub events: usize,
}

pub fn export_incident(root: &Path, window: &IncidentWindow<'_>, chunk_bytes: u64) -> Result<IncidentSummary, String> {
    let segments = list_segments(&window.source.join("dds").join("segments"));
    let picked: Vec<_> = segments
        .iter()
        .enumerate()
        .filter(|(i, seg)| {
            let end = segments.get(i + 1).map_or(u64::MAX, |next| next.start_ns);
            seg.start_ns <= window.to_ns && end > window.from_ns
        })
        .map(|(_, seg)| seg)
        .collect();
    if picked.is_empty() {
        return Err("blackbox has no data in the incident window".into());
    }

    let session_id = incident_session_id(window.event);
    let directory = root.join(&session_id);
    fs::create_dir_all(directory.join("dds"))
        .map_err(|e| format!("failed to create incident session {}: {e}", directory.display()))?;

    // Every segment of one blackbox session shares the same channel set.
    let first = read_mcap_file(&picked[0].path)?;
    let idl = first
        .schemas
        .values()
        .next()
        .map(|s| String::from_utf8_lossy(&s.data).into_owned())
        .ok_or("blackbox segment has no schema")?;
    let channels: Vec<ChannelDefinition> = first
        .channels
        .values()
        .map(|ch| ChannelDefinition {
            canonical_topic: ch.metadata.get("lingtu.canonical_topic").cloned().unwrap_or_else(|| ch.topic.clone()),
            wire_topic: ch.topic.clone(),
            idl_type: ch.metadata.get("lingtu.idl_type").cloned().unwrap_or_default(),
            qos_profile: ch.metadata.get("lingtu.qos_profile").cloned().unwrap_or_default(),
        })
        .collect();
    let selected_topics = channels.iter().map(|c| c.canonical_topic.clone()).collect();

    let mut writer = McapSessionWriter::open(directory.join("dds").join("sensors.mcap"), idl, channels, chunk_bytes)
        .map_err(|e| e.message().to_owned())?;
    let mut messages = 0u64;
    let mut parsed = Some(first);
    for (index, seg) in picked.iter().enumerate() {
        let mcap = match parsed.take() {
            Some(mcap) if index == 0 => mcap,
            _ => read_mcap_file(&seg.path)?,
        };
        for msg in mcap.messages.iter().filter(|m| (window.from_ns..=window.to_ns).contains(&m.log_time)) {
            let Some(ch) = mcap.channels.get(&msg.channel_id) else { continue };
            writer
                .write(&RecordedMessage {
                    wire_topic: ch.topic.clone(),
                    log_time_ns: msg.log_time,
                    publish_time_ns: msg.publish_time,
                    sequence: msg.sequence,
                    payload: msg.data.clone(),
                })
                .map_err(|e| e.message().to_owned())?;
            messages += 1;
        }
    }
    if messages == 0 {
        return Err("blackbox has no messages in the incident window".into());
    }
    writer.commit().map_err(|e| e.message().to_owned())?;

    let events = copy_events(&window.source.join("events.jsonl"), &directory.join("events.jsonl"), window)?;
    let mut artifacts = vec![PathBuf::from("dds").join("sensors.mcap")];
    if events > 0 {
        artifacts.push(PathBuf::from("events.jsonl"));
    }

    // The manifest is written last: the catalog ignores directories without one.
    let mut status = RecordingStatus {
        session_id: session_id.clone(),
        session_directory: directory.clone(),
        context: window.context.clone(),
        manager_process_id: std::process::id() as i64,
        state: RecordingState::Completed,
        created_at_unix_ns: now_ns(),
        started_at_unix_ns: window.from_ns,
        ended_at_unix_ns: window.to_ns,
        children: vec![RecordingChildStatus {
            name: "dds".into(),
            required: true,
            process_id: std::process::id() as i64,
            running: false,
            exit_code: Some(0),
            argv: Vec::new(),
            stdout_log: PathBuf::new(),
            stderr_log: PathBuf::new(),
            artifacts,
            selected_topics,
            required_topics: Vec::new(),
        }],
        incident: Some(RecordingIncident {
            kind: window.event.kind.clone(),
            detail: window.event.detail.clone(),
            trigger_unix_ns: window.event.t_ns,
            window_start_unix_ns: window.from_ns,
            window_end_unix_ns: window.to_ns,
            source_session_id: window.source_session_id.to_owned(),
        }),
        ..RecordingStatus::default()
    };
    write_manifest(&mut status).map_err(|e| e.message().to_owned())?;
    Ok(IncidentSummary { session_id, directory, messages, events })
}

fn copy_events(source: &Path, target: &Path, window: &IncidentWindow<'_>) -> Result<usize, String> {
    // Include rotated `events.jsonl.prev` so windows crossing the 16 MiB boundary keep full events.
    let prev_path = PathBuf::from(format!("{}.prev", source.display()));
    let mut lines: Vec<String> = Vec::new();
    for path in [&prev_path, source] {
        let Ok(text) = fs::read_to_string(path) else {
            continue;
        };
        for line in text.lines() {
            if RecordingEvent::parse_line(line)
                .is_some_and(|e| (window.from_ns..=window.to_ns).contains(&e.t_ns))
            {
                lines.push(line.to_owned());
            }
        }
    }
    if lines.is_empty() {
        return Ok(0);
    }
    let mut file = fs::File::create(target).map_err(|e| format!("failed to write incident events: {e}"))?;
    for line in &lines {
        writeln!(file, "{line}").map_err(|e| format!("failed to write incident events: {e}"))?;
    }
    Ok(lines.len())
}

fn incident_session_id(event: &RecordingEvent) -> String {
    let secs = event.t_ns / 1_000_000_000;
    let (y, mo, d, h, mi, s) = crate::unix_secs_to_utc(secs);
    format!("incident_{y:04}{mo:02}{d:02}T{h:02}{mi:02}{s:02}Z_{}", event.kind)
}

pub fn now_ns() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}
