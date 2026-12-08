//! Rotating MCAP segments with a byte budget for the always-on recorder.
//!
//! Each segment is a complete `lingtu.dds.v1` file named by the log time of its
//! first message, so a time window maps to files without opening them.

use std::fs;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use lingtu_recording_core_rs::mcap_session::{ChannelDefinition, McapSessionWriter};
use lingtu_recording_core_rs::recording_core::RecordedMessage;

pub struct SegmentWriter {
    dir: PathBuf,
    idl: String,
    channels: Vec<ChannelDefinition>,
    chunk_bytes: u64,
    span_ns: u64,
    span: Duration,
    retain_bytes: u64,
    current: Option<(McapSessionWriter, u64, Instant)>,
}

impl SegmentWriter {
    pub fn new(
        dir: PathBuf,
        idl: String,
        channels: Vec<ChannelDefinition>,
        chunk_bytes: u64,
        span_s: f64,
        retain_bytes: u64,
    ) -> Result<Self, String> {
        fs::create_dir_all(&dir)
            .map_err(|e| format!("failed to create segment directory {}: {e}", dir.display()))?;
        // Remove orphaned temporary segments left behind by a prior crash or power loss.
        if let Ok(entries) = fs::read_dir(&dir) {
            for entry in entries.flatten() {
                if let Some(name) = entry.file_name().to_str() {
                    if name.ends_with(".mcap.tmp") {
                        let _ = fs::remove_file(entry.path());
                    }
                }
            }
        }
        let clamped_span_s = if span_s.is_finite() && span_s > 0.0 {
            span_s
        } else {
            60.0
        };
        Ok(Self {
            dir,
            idl,
            channels,
            chunk_bytes,
            span_ns: (clamped_span_s * 1e9) as u64,
            span: Duration::from_secs_f64(clamped_span_s),
            retain_bytes,
            current: None,
        })
    }

    pub fn write(&mut self, msg: &RecordedMessage) -> Result<(), String> {
        if let Some((_, start, opened_at)) = &self.current {
            if msg.log_time_ns >= start.saturating_add(self.span_ns)
                || opened_at.elapsed() >= self.span
            {
                self.rotate()?;
            }
        }
        if self.current.is_none() {
            let mut path = segment_path(&self.dir, msg.log_time_ns);
            // Avoid overwriting an existing segment if wall clock stepped backward.
            if path.exists() {
                let mut candidate_ns = msg.log_time_ns.saturating_add(1);
                while segment_path(&self.dir, candidate_ns).exists() {
                    candidate_ns = candidate_ns.saturating_add(1);
                }
                path = segment_path(&self.dir, candidate_ns);
            }
            let writer = McapSessionWriter::open(path, self.idl.clone(), self.channels.clone(), self.chunk_bytes)
                .map_err(|e| e.message().to_owned())?;
            self.current = Some((writer, msg.log_time_ns, Instant::now()));
        }
        let (writer, _, _) = self.current.as_mut().expect("segment opened above");
        writer.write(msg).map_err(|e| e.message().to_owned())
    }

    pub fn directory(&self) -> &Path {
        &self.dir
    }

    /// Commits the open segment so readers can use it, then applies retention.
    pub fn rotate(&mut self) -> Result<(), String> {
        if let Some((mut writer, _, _)) = self.current.take() {
            writer.commit().map_err(|e| e.message().to_owned())?;
            self.prune();
        }
        Ok(())
    }

    fn prune(&self) {
        if self.retain_bytes == 0 {
            return;
        }
        let segments = list_segments(&self.dir);
        let mut total: u64 = segments.iter().map(|s| s.bytes).sum();
        // The newest segment always survives so a recent window stays readable.
        for old in &segments[..segments.len().saturating_sub(1)] {
            if total <= self.retain_bytes {
                break;
            }
            if fs::remove_file(&old.path).is_ok() {
                total -= old.bytes;
            }
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Segment {
    pub start_ns: u64,
    pub path: PathBuf,
    pub bytes: u64,
}

pub fn segment_path(dir: &Path, start_ns: u64) -> PathBuf {
    dir.join(format!("{start_ns:020}.mcap"))
}

/// Committed segments sorted by start time; in-progress `.tmp` files are excluded.
pub fn list_segments(dir: &Path) -> Vec<Segment> {
    let Ok(entries) = fs::read_dir(dir) else { return Vec::new() };
    let mut segments: Vec<Segment> = entries
        .filter_map(|entry| {
            let entry = entry.ok()?;
            let name = entry.file_name().into_string().ok()?;
            let start_ns = name.strip_suffix(".mcap")?.parse().ok()?;
            Some(Segment { start_ns, path: entry.path(), bytes: entry.metadata().ok()?.len() })
        })
        .collect();
    segments.sort_by_key(|s| s.start_ns);
    segments
}
