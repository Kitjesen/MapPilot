//! Offline numeric field curves (`lingtu_dds_player --series`).

use std::collections::{BTreeMap, HashSet};
use std::fmt::Write as _;
use std::path::Path;

use crate::find_topic_contract;
use crate::preview::{
    gap_threshold, json_number, json_quote, numeric_field_unit, numeric_preview, preview_value,
    QueryError, Recording,
};

#[derive(Clone, Debug)]
pub struct SeriesQuery {
    pub topic: String,
    pub field: String,
    pub start_s: f64,
    pub end_s: Option<f64>,
    pub max_points: usize,
}

impl Default for SeriesQuery {
    fn default() -> Self {
        Self { topic: String::new(), field: String::new(), start_s: 0.0, end_s: None, max_points: 2000 }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeriesSample {
    pub t: f64,
    pub value: Option<f64>,
    pub gap_before: bool,
}

#[derive(Clone, Debug, Default)]
pub struct HistorySeries {
    pub topic: String,
    pub field: String,
    pub frame_id: String,
    pub start_time_ns: u64,
    pub original_count: u64,
    pub read_count: u64,
    pub numeric_count: u64,
    pub duration_s: f64,
    pub start_s: f64,
    pub end_s: f64,
    pub gap_threshold_s: f64,
    pub fields: Vec<(String, &'static str)>,
    pub samples: Vec<SeriesSample>,
    pub max_points: usize,
    pub downsampled: bool,
}

#[derive(Clone, Copy)]
struct Indexed {
    index: u64,
    segment: u64,
    sample: SeriesSample,
}

#[derive(Default)]
struct Bucket {
    first: Option<Indexed>,
    last: Option<Indexed>,
    minimum: Option<Indexed>,
    maximum: Option<Indexed>,
    missing: Option<Indexed>,
    gap: Option<Indexed>,
}

impl Bucket {
    fn add(&mut self, point: Indexed) {
        self.first.get_or_insert(point);
        self.last = Some(point);
        match point.sample.value {
            None => {
                self.missing.get_or_insert(point);
            }
            Some(v) => {
                if self.minimum.map_or(true, |m| v < m.sample.value.unwrap_or(v)) {
                    self.minimum = Some(point);
                }
                if self.maximum.map_or(true, |m| v > m.sample.value.unwrap_or(v)) {
                    self.maximum = Some(point);
                }
            }
        }
        if point.sample.gap_before {
            self.gap.get_or_insert(point);
        }
    }
}

fn unreadable() -> QueryError {
    QueryError::new(
        "recording_series_unreadable",
        "Recorded DDS data or its typed schema could not be read.",
    )
}

pub fn read_history_series(file: &Path, query: &SeriesQuery) -> Result<HistorySeries, QueryError> {
    if !query.start_s.is_finite()
        || query.start_s < 0.0
        || query.end_s.is_some_and(|end| !end.is_finite() || end < query.start_s)
        || !(16..=10000).contains(&query.max_points)
    {
        return Err(QueryError::new(
            "recording_series_invalid_query",
            "Use a finite nonnegative time window and 16 to 10000 output points.",
        ));
    }
    let contract = find_topic_contract(&query.topic).ok_or_else(|| {
        QueryError::new(
            "recording_series_unsupported_topic",
            "This topic has no current LingTu DDS recording contract.",
        )
    })?;
    let recording = Recording::open(file).ok_or_else(unreadable)?;
    let mut result = HistorySeries {
        topic: contract.topic.to_owned(),
        start_time_ns: recording.start_ns,
        duration_s: recording.duration_s,
        max_points: query.max_points,
        ..HistorySeries::default()
    };
    result.start_s = query.start_s.min(result.duration_s);
    result.end_s = query.end_s.unwrap_or(result.duration_s).min(result.duration_s);
    let mut channels = HashSet::new();
    for (id, channel) in &recording.parsed.channels {
        if channel.topic != contract.wire_key {
            continue;
        }
        result.original_count += recording.counts.get(id).copied().unwrap_or(0);
        if !recording.channel_matches(channel, contract.idl_type) {
            return Err(unreadable());
        }
        channels.insert(*id);
    }
    if query.start_s > result.duration_s {
        return Ok(result);
    }
    let window = &recording.parsed.messages[recording.window(result.start_s, result.end_s)];
    let messages: Vec<_> = window.iter().filter(|m| channels.contains(&m.channel_id)).collect();
    let preview = |data: &[u8]| numeric_preview(contract.idl_type, data).map_err(|_| unreadable());

    let mut periods = Vec::new();
    let mut seen = HashSet::new();
    let mut previous: Option<u64> = None;
    for message in &messages {
        result.read_count += 1;
        if let Some(prev) = previous {
            if message.log_time > prev && periods.len() < 4096 {
                periods.push((message.log_time - prev) as f64 / 1e9);
            }
        }
        previous = Some(message.log_time);
        let values = preview(&message.data)?;
        if result.frame_id.is_empty() {
            result.frame_id = values.frame_id;
        }
        for (path, _) in values.values {
            let header = path == "stamp_sec" || path == "stamp_nanosec";
            if result.field.is_empty() && query.field.is_empty() && !header {
                result.field = path.clone();
            }
            if seen.insert(path.clone()) {
                result.fields.push((path.clone(), numeric_field_unit(&path)));
            }
        }
    }
    if query.field.is_empty() {
        let preferred = [
            "position_rad[0]",
            "angular_velocity_rad_s.x",
            "pose.position.x",
            "twist.linear.x",
            "progress",
            "data",
        ];
        if let Some(found) = preferred.iter().find(|p| seen.contains(**p)) {
            result.field = (*found).to_owned();
        }
    } else {
        if !seen.contains(&query.field) && result.read_count > 0 {
            return Err(QueryError::new(
                "recording_series_unsupported_field",
                "Choose a numeric field from the recorded topic's fields list.",
            ));
        }
        result.field = query.field.clone();
    }
    if result.field.is_empty() {
        if let Some((first, _)) = result.fields.first() {
            result.field = first.clone();
        }
    }
    if result.field.is_empty() || result.read_count == 0 {
        return Ok(result);
    }
    result.gap_threshold_s = gap_threshold(periods);

    // Six representatives per bucket: first/last, min/max, null and gap.
    // Source index rather than timestamp deduplicates, preserving equal-time samples.
    let read_count = result.read_count;
    let bucket_count = (query.max_points / 6).max(1) as u64;
    let mut buckets: Vec<Bucket> = (0..bucket_count).map(|_| Bucket::default()).collect();
    let mut exact = Vec::new();
    let (mut index, mut segment) = (0u64, 0u64);
    let mut previous: Option<u64> = None;
    for message in &messages {
        let value = preview(&message.data)?
            .values
            .into_iter()
            .find(|(path, _)| *path == result.field)
            .and_then(|(_, value)| value)
            .map(preview_value);
        if value.is_some() {
            result.numeric_count += 1;
        }
        let gap = previous.is_some_and(|prev| {
            result.gap_threshold_s > 0.0
                && (message.log_time - prev) as f64 / 1e9 > result.gap_threshold_s
        });
        if gap || value.is_none() {
            segment += 1;
        }
        let sample = SeriesSample { t: recording.seconds(message.log_time), value, gap_before: gap };
        if read_count <= query.max_points as u64 {
            exact.push(sample);
        }
        let bucket = (bucket_count - 1).min(index * bucket_count / read_count) as usize;
        buckets[bucket].add(Indexed { index, segment, sample });
        index += 1;
        if value.is_none() {
            segment += 1;
        }
        previous = Some(message.log_time);
    }
    result.downsampled = read_count > query.max_points as u64;
    if !result.downsampled {
        result.samples = exact;
        return Ok(result);
    }
    let mut retained = BTreeMap::new();
    for bucket in &buckets {
        for point in [bucket.first, bucket.last, bucket.minimum, bucket.maximum, bucket.missing, bucket.gap]
            .into_iter()
            .flatten()
        {
            retained.entry(point.index).or_insert(point);
        }
    }
    // Segment identity survives discarded samples: multiple gaps/nonfinite
    // intervals in one bucket cannot become a fabricated connecting line.
    let mut previous_segment = None;
    for mut point in retained.into_values() {
        if previous_segment.is_some_and(|s| s != point.segment) {
            point.sample.gap_before = true;
        }
        previous_segment = Some(point.segment);
        result.samples.push(point.sample);
    }
    Ok(result)
}

impl HistorySeries {
    pub fn json(&self) -> String {
        let nullable = |s: &str| if s.is_empty() { "null".to_owned() } else { json_quote(s) };
        let mut out = format!(
            "{{\"version\":1,\"ok\":true,\"mode\":\"series\",\"topic\":{},\"field\":{},\"fields\":[",
            json_quote(&self.topic),
            nullable(&self.field)
        );
        for (i, (path, unit)) in self.fields.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            let _ = write!(out, "{{\"path\":{},\"unit\":{}}}", json_quote(path), json_quote(unit));
        }
        let _ = write!(
            out,
            "],\"start_time_ns\":\"{}\",\"duration_s\":{},\"window\":{{\"start_s\":{},\"end_s\":{}}},\
             \"frame_id\":{},\"original_count\":{},\"read_count\":{},\"numeric_count\":{},\
             \"returned_count\":{},\"gap_threshold_s\":{},\"downsampling\":{{\"method\":\"{}\",\
             \"max_points\":{}}},\"samples\":[",
            self.start_time_ns,
            json_number(self.duration_s),
            json_number(self.start_s),
            json_number(self.end_s),
            nullable(&self.frame_id),
            self.original_count,
            self.read_count,
            self.numeric_count,
            self.samples.len(),
            json_number(self.gap_threshold_s),
            if self.downsampled { "minmax" } else { "none" },
            self.max_points
        );
        for (i, sample) in self.samples.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            let value = sample.value.map_or("null".to_owned(), json_number);
            let _ = write!(out, "{{\"t\":{},\"value\":{value}", json_number(sample.t));
            if sample.gap_before {
                out.push_str(",\"gap_before\":true");
            }
            out.push('}');
        }
        out.push_str("]}");
        out
    }
}
