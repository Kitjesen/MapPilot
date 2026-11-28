//! Offline recorded 3D scenes (`lingtu_dds_player --scene` / `--scene-info`).

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fmt::Write as _;
use std::path::Path;

use lingtu_zenoh_bus::generated::messages as msg;
use lingtu_zenoh_bus::generated::topics::TopicContract;
use lingtu_zenoh_bus::{CdrDecode, CdrReader};

use crate::find_topic_contract;
use crate::preview::{gap_threshold, json_number, json_quote, QueryError, Recording};

const MAX_VERTICES: usize = 65536;

#[derive(Clone, Debug)]
pub struct SceneQuery {
    pub start_s: f64,
    pub end_s: f64,
    pub max_frames: usize,
    pub max_points: usize,
    pub max_poses: usize,
    pub cloud_topic: String,
    pub pose_topic: String,
    pub path_topics: Vec<String>,
    pub info: bool,
}

impl Default for SceneQuery {
    fn default() -> Self {
        Self {
            start_s: 0.0,
            end_s: 10.0,
            max_frames: 16,
            max_points: 2048,
            max_poses: 2000,
            cloud_topic: String::new(),
            pose_topic: String::new(),
            path_topics: Vec::new(),
            info: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SceneKind {
    Cloud,
    Pose,
    Path,
}

impl SceneKind {
    fn of(idl_type: &str) -> Option<Self> {
        match idl_type {
            "lingtu.dds.PointCloud2" | "lingtu.dds.LivoxFrame" => Some(Self::Cloud),
            "lingtu.dds.Odometry" => Some(Self::Pose),
            "lingtu.dds.Path" => Some(Self::Path),
            _ => None,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Self::Cloud => "cloud",
            Self::Pose => "pose",
            Self::Path => "path",
        }
    }
}

#[derive(Clone, Debug)]
pub struct SceneTopic {
    pub topic: &'static str,
    pub type_name: &'static str,
    pub kind: SceneKind,
    pub message_count: u64,
}

#[derive(Clone, Debug, Default)]
pub struct SceneFrame {
    pub t: f64,
    pub source_time_ns: u64,
    pub original_count: u64,
    pub frame_id: String,
    pub points: Vec<f64>,
    pub orientation: [f64; 4],
    pub gap_before: bool,
    pub carried_forward: bool,
}

#[derive(Clone, Debug, Default)]
pub struct SceneStream {
    pub topic: String,
    pub original_count: u64,
    pub read_count: u64,
    pub gap_threshold_s: f64,
    pub frames: Vec<SceneFrame>,
}

#[derive(Clone, Debug)]
pub struct RecordedScene {
    pub info: bool,
    pub cloud_points_per_frame: usize,
    pub path_points_per_frame: usize,
    pub start_time_ns: u64,
    pub duration_s: f64,
    pub start_s: f64,
    pub end_s: f64,
    pub topics: Vec<SceneTopic>,
    pub cloud: Option<SceneStream>,
    pub trajectory: Option<SceneStream>,
    pub paths: Vec<SceneStream>,
}

fn fail(message: &str) -> QueryError {
    QueryError::new("recording_scene_unreadable", message)
}

fn unreadable() -> QueryError {
    fail("Recorded scene data could not be read.")
}

fn decode<T: CdrDecode>(data: &[u8]) -> Result<T, QueryError> {
    if data.len() <= 4 {
        return Err(unreadable());
    }
    T::decode_cdr(data).map_err(|_| unreadable())
}

fn stamp(header: &msg::Header) -> u64 {
    u64::try_from(header.stamp.sec).map_or(0, |sec| sec * 1_000_000_000 + u64::from(header.stamp.nanosec))
}

fn push_point(output: &mut Vec<f64>, x: f64, y: f64, z: f64) {
    if x.is_finite() && y.is_finite() && z.is_finite() {
        output.extend([x, y, z]);
    }
}

fn path_pose_count(data: &[u8]) -> Result<u32, QueryError> {
    let mut reader = CdrReader::new(data).map_err(|_| unreadable())?;
    msg::Header::decode_cdr_from(&mut reader)
        .and_then(|_| reader.read_u32())
        .map_err(|_| unreadable())
}

fn cloud_frame(idl_type: &str, data: &[u8], max_points: usize) -> Result<SceneFrame, QueryError> {
    let mut frame = SceneFrame::default();
    if idl_type == "lingtu.dds.LivoxFrame" {
        let cloud: msg::LivoxFrame = decode(data)?;
        frame.frame_id = cloud.header.frame_id.clone();
        frame.source_time_ns = stamp(&cloud.header);
        frame.original_count = cloud.points.len() as u64;
        let stride = cloud.points.len().div_ceil(max_points).max(1);
        for p in cloud.points.iter().step_by(stride) {
            push_point(&mut frame.points, f64::from(p.x), f64::from(p.y), f64::from(p.z));
        }
        return Ok(frame);
    }
    let cloud: msg::PointCloud2 = decode(data)?;
    frame.frame_id = cloud.header.frame_id.clone();
    frame.source_time_ns = stamp(&cloud.header);
    frame.original_count = u64::from(cloud.width) * u64::from(cloud.height);
    let mut axes: [Option<&msg::PointField>; 3] = [None; 3];
    for field in &cloud.fields {
        for (axis, name) in ["x", "y", "z"].into_iter().enumerate() {
            if field.name == name {
                axes[axis] = Some(field);
            }
        }
    }
    let mut layout = [(0usize, false); 3];
    for (axis, field) in axes.into_iter().enumerate() {
        let field = field
            .filter(|f| {
                let size = if f.datatype == 7 { 4 } else { 8 };
                f.count == 1
                    && (f.datatype == 7 || f.datatype == 8)
                    && u64::from(f.offset) + size <= u64::from(cloud.point_step)
            })
            .ok_or_else(|| fail("Point cloud needs valid float32/float64 x, y and z fields."))?;
        layout[axis] = (field.offset as usize, field.datatype == 8);
    }
    let (width, point_step, row_step) =
        (u64::from(cloud.width), u64::from(cloud.point_step), u64::from(cloud.row_step));
    if point_step == 0
        || width * point_step > row_step
        || row_step * u64::from(cloud.height) > cloud.data.len() as u64
    {
        return Err(fail("Point cloud row layout is incomplete."));
    }
    let stride = frame.original_count.div_ceil(max_points as u64).max(1);
    let mut index = 0u64;
    while index < frame.original_count {
        let base = ((index / width) * row_step + (index % width) * point_step) as usize;
        let mut xyz = [0.0; 3];
        for (axis, (offset, wide)) in layout.into_iter().enumerate() {
            let at = base + offset;
            xyz[axis] = if wide {
                let bytes: [u8; 8] = cloud.data[at..at + 8].try_into().unwrap_or_default();
                if cloud.is_bigendian { f64::from_be_bytes(bytes) } else { f64::from_le_bytes(bytes) }
            } else {
                let bytes: [u8; 4] = cloud.data[at..at + 4].try_into().unwrap_or_default();
                f64::from(if cloud.is_bigendian { f32::from_be_bytes(bytes) } else { f32::from_le_bytes(bytes) })
            };
        }
        push_point(&mut frame.points, xyz[0], xyz[1], xyz[2]);
        index += stride;
    }
    Ok(frame)
}

fn pose_frame(pose: &msg::Odometry) -> SceneFrame {
    let p = &pose.pose.pose;
    let q = &p.orientation;
    let mut frame = SceneFrame {
        frame_id: pose.header.frame_id.clone(),
        source_time_ns: stamp(&pose.header),
        orientation: [q.x, q.y, q.z, q.w],
        ..SceneFrame::default()
    };
    if frame.orientation.iter().all(|v| v.is_finite()) {
        push_point(&mut frame.points, p.position.x, p.position.y, p.position.z);
    }
    frame
}

fn path_frame(path: &msg::Path, max_points: usize) -> Result<SceneFrame, QueryError> {
    let mut frame = SceneFrame {
        frame_id: path.header.frame_id.clone(),
        source_time_ns: stamp(&path.header),
        original_count: path.poses.len() as u64,
        ..SceneFrame::default()
    };
    let total = path.poses.len();
    let count = total.min(max_points);
    for index in 0..count {
        let i = if count == 1 { total - 1 } else { index * (total - 1) / (count - 1) };
        let pose = &path.poses[i];
        let pose_frame_id = &pose.header.frame_id;
        if frame.frame_id.is_empty() {
            frame.frame_id = pose_frame_id.clone();
        }
        if !pose_frame_id.is_empty() && *pose_frame_id != frame.frame_id {
            return Err(fail("Path contains poses in different coordinate frames."));
        }
        let p = &pose.pose.position;
        push_point(&mut frame.points, p.x, p.y, p.z);
    }
    Ok(frame)
}

struct Selection {
    contract: &'static TopicContract,
    kind: SceneKind,
    limit: usize,
    out: SceneStream,
    times: Vec<u64>,
    selected: BTreeSet<usize>,
    segments: Vec<u64>,
    path_nonempty: Vec<bool>,
}

pub fn read_recorded_scene(file: &Path, query: &SceneQuery) -> Result<RecordedScene, QueryError> {
    if !query.start_s.is_finite()
        || !query.end_s.is_finite()
        || query.start_s < 0.0
        || query.end_s < query.start_s
        || (!query.info && query.end_s - query.start_s > 30.0)
        || !(1..=32).contains(&query.max_frames)
        || !(1..=4096).contains(&query.max_points)
        || !(2..=4000).contains(&query.max_poses)
        || query.path_topics.len() > 2
    {
        return Err(QueryError::new(
            "recording_scene_invalid_query",
            "Use a nonnegative window up to 30 seconds and bounded scene detail.",
        ));
    }
    let recording = Recording::open(file).ok_or_else(unreadable)?;
    let mut result = RecordedScene {
        info: query.info,
        cloud_points_per_frame: 0,
        path_points_per_frame: 512,
        start_time_ns: recording.start_ns,
        duration_s: recording.duration_s,
        start_s: query.start_s.min(recording.duration_s),
        end_s: query.end_s.min(recording.duration_s),
        topics: Vec::new(),
        cloud: None,
        trajectory: None,
        paths: Vec::new(),
    };
    let mut available: BTreeMap<&'static str, &'static TopicContract> = BTreeMap::new();
    for (id, channel) in &recording.parsed.channels {
        let Some(contract) = find_topic_contract(&channel.topic) else { continue };
        let Some(kind) = SceneKind::of(contract.idl_type) else { continue };
        if !recording.channel_matches(channel, contract.idl_type) {
            return Err(unreadable());
        }
        result.topics.push(SceneTopic {
            topic: contract.topic,
            type_name: contract.idl_type,
            kind,
            message_count: recording.counts.get(id).copied().unwrap_or(0),
        });
        available.insert(contract.topic, contract);
    }
    if query.info {
        return Ok(result);
    }
    let choose = |requested: &str,
                  role: SceneKind,
                  preferred: &[&str]|
     -> Result<Option<&'static TopicContract>, QueryError> {
        if !requested.is_empty() {
            let contract = find_topic_contract(requested)
                .filter(|c| SceneKind::of(c.idl_type) == Some(role))
                .ok_or_else(|| {
                    QueryError::new(
                        "recording_scene_unsupported_topic",
                        "Choose a recorded topic of the requested scene type.",
                    )
                })?;
            return Ok(available.get(contract.topic).copied());
        }
        if let Some(found) = preferred.iter().find_map(|name| available.get(name)) {
            return Ok(Some(*found));
        }
        Ok(available.values().copied().find(|c| SceneKind::of(c.idl_type) == Some(role)))
    };
    let topics = &result.topics;
    let select = |contract: &'static TopicContract, kind: SceneKind, limit: usize| Selection {
        contract,
        kind,
        limit,
        out: SceneStream {
            topic: contract.topic.to_owned(),
            original_count: topics.iter().filter(|t| t.topic == contract.topic).map(|t| t.message_count).sum(),
            ..SceneStream::default()
        },
        times: Vec::new(),
        selected: BTreeSet::new(),
        segments: Vec::new(),
        path_nonempty: Vec::new(),
    };
    let mut streams = Vec::new();
    let cloud_preferred = ["/slam/registered_cloud", "/slam/map_cloud", "/lidar/raw_frame"];
    if let Some(c) = choose(&query.cloud_topic, SceneKind::Cloud, &cloud_preferred)? {
        streams.push(select(c, SceneKind::Cloud, query.max_frames));
    }
    let pose_preferred = ["/slam/odometry", "/slam/state_at_scan", "/driver/odometry"];
    if let Some(c) = choose(&query.pose_topic, SceneKind::Pose, &pose_preferred)? {
        streams.push(select(c, SceneKind::Pose, query.max_poses));
    }
    let mut paths: Vec<&'static TopicContract> = Vec::new();
    if query.path_topics.is_empty() {
        for topic in topics.iter().filter(|t| t.kind == SceneKind::Path).take(2) {
            paths.push(available[topic.topic]);
        }
    } else {
        for name in &query.path_topics {
            if let Some(c) = choose(name, SceneKind::Path, &[])? {
                if !paths.iter().any(|p| p.wire_key == c.wire_key) {
                    paths.push(c);
                }
            }
        }
    }
    for contract in paths {
        streams.push(select(contract, SceneKind::Path, query.max_frames.min(16)));
    }
    if query.start_s <= result.duration_s && !streams.is_empty() {
        fill_streams(&recording, &mut result, &mut streams, query.max_points)?;
    }
    for stream in streams {
        match stream.kind {
            SceneKind::Cloud => result.cloud = Some(stream.out),
            SceneKind::Pose => result.trajectory = Some(stream.out),
            SceneKind::Path => result.paths.push(stream.out),
        }
    }
    Ok(result)
}

fn fill_streams(
    recording: &Recording,
    result: &mut RecordedScene,
    streams: &mut [Selection],
    max_points: usize,
) -> Result<(), QueryError> {
    let route: HashMap<u16, usize> = recording
        .parsed
        .channels
        .iter()
        .filter_map(|(id, ch)| streams.iter().position(|s| s.contract.wire_key == ch.topic).map(|i| (*id, i)))
        .collect();
    let range = recording.window(result.start_s, result.end_s);
    let messages = &recording.parsed.messages;
    for message in &messages[range.clone()] {
        let Some(&i) = route.get(&message.channel_id) else { continue };
        let stream = &mut streams[i];
        stream.times.push(message.log_time);
        if stream.kind == SceneKind::Path {
            stream.path_nonempty.push(path_pose_count(&message.data)? > 0);
        }
    }
    // A plan is a state snapshot, not a sensor frame. Carry its latest actual
    // predecessor so it remains visible until a later recorded plan replaces
    // or clears it.
    let window_start = recording.offset_ns(result.start_s);
    for (i, stream) in streams.iter_mut().enumerate() {
        if stream.kind != SceneKind::Path
            || window_start <= recording.start_ns
            || !(stream.times.is_empty() || stream.limit > 1)
        {
            continue;
        }
        let before = messages[..range.start].iter().rev();
        if let Some(message) = before.into_iter().find(|m| route.get(&m.channel_id) == Some(&i)) {
            let mut frame = path_frame(&decode(&message.data)?, result.path_points_per_frame)?;
            frame.t = recording.seconds(message.log_time);
            frame.carried_forward = true;
            stream.out.frames.push(frame);
        }
    }
    for stream in streams.iter_mut() {
        let size = stream.times.len();
        stream.out.read_count = size as u64;
        if size == 0 {
            continue;
        }
        let periods = stream
            .times
            .windows(2)
            .filter(|w| w[1] > w[0])
            .map(|w| (w[1] - w[0]) as f64 / 1e9)
            .collect();
        stream.out.gap_threshold_s = gap_threshold(periods);
        let threshold = stream.out.gap_threshold_s;
        let mut segment = 0u64;
        stream.segments.push(0);
        for w in stream.times.windows(2) {
            if threshold > 0.0 && (w[1] - w[0]) as f64 / 1e9 > threshold {
                segment += 1;
            }
            stream.segments.push(segment);
        }
        let count = size.min(stream.limit - stream.out.frames.len());
        for i in 0..count {
            stream.selected.insert(if count == 1 { size - 1 } else { i * (size - 1) / (count - 1) });
        }
        // A sampled plan must not remain visible through an actual recorded clear.
        // Keep the clear and the first resumed nonempty snapshot, including runs
        // that occur entirely between the ordinary display sample times.
        let nonempty = &stream.path_nonempty;
        for i in 0..nonempty.len() {
            let after_change = i > 0 && nonempty[i - 1] != nonempty[i];
            if (!nonempty[i] && (i == 0 || after_change)) || (nonempty[i] && after_change) {
                stream.selected.insert(i);
            }
        }
    }
    // One display budget spans every overlay. A high requested cloud detail
    // is sampled down to the remaining budget rather than rejecting the view.
    let (mut reserved, mut cloud_frames, mut path_frames) = (0usize, 0usize, 0usize);
    for stream in streams.iter() {
        let count = stream.selected.len() + stream.out.frames.len();
        match stream.kind {
            SceneKind::Path => {
                path_frames += stream.selected.iter().filter(|&&i| stream.path_nonempty[i]).count();
                path_frames += stream.out.frames.iter().filter(|f| !f.points.is_empty()).count();
            }
            SceneKind::Pose => reserved += count,
            SceneKind::Cloud => cloud_frames = count,
        }
    }
    let path_budget = (32768 / path_frames.max(1)).clamp(2, 512);
    result.path_points_per_frame = path_budget;
    for stream in streams.iter_mut().filter(|s| s.kind == SceneKind::Path) {
        for frame in &mut stream.out.frames {
            let count = frame.points.len() / 3;
            if count > path_budget {
                let points = std::mem::take(&mut frame.points);
                for i in 0..path_budget {
                    let index = i * (count - 1) / (path_budget - 1);
                    frame.points.extend_from_slice(&points[index * 3..index * 3 + 3]);
                }
            }
        }
    }
    reserved += path_frames * path_budget;
    let remaining = MAX_VERTICES - reserved.min(MAX_VERTICES - 1);
    result.cloud_points_per_frame = max_points.min(remaining / cloud_frames.max(1)).max(1);

    let mut indices = vec![0usize; streams.len()];
    let mut previous_segments: Vec<Option<u64>> = vec![None; streams.len()];
    for message in &messages[range] {
        let Some(&i) = route.get(&message.channel_id) else { continue };
        let stream = &mut streams[i];
        let index = indices[i];
        indices[i] += 1;
        if !stream.selected.contains(&index) {
            continue;
        }
        let mut frame = match stream.kind {
            SceneKind::Cloud => {
                cloud_frame(stream.contract.idl_type, &message.data, result.cloud_points_per_frame)?
            }
            SceneKind::Pose => pose_frame(&decode(&message.data)?),
            SceneKind::Path => path_frame(&decode(&message.data)?, path_budget)?,
        };
        frame.t = recording.seconds(message.log_time);
        let segment = stream.segments[index];
        frame.gap_before = previous_segments[i].is_some_and(|previous| {
            previous != segment
                || stream.out.frames.last().is_some_and(|last| last.frame_id != frame.frame_id)
        });
        previous_segments[i] = Some(segment);
        if stream.kind == SceneKind::Pose && frame.points.is_empty() {
            previous_segments[i] = Some(segment + 1);
            continue;
        }
        stream.out.frames.push(frame);
    }
    Ok(())
}

fn numbers(values: &[f64]) -> String {
    let parts: Vec<String> = values.iter().map(|v| json_number(*v)).collect();
    format!("[{}]", parts.join(","))
}

fn stream_json(out: &mut String, stream: &SceneStream, kind: SceneKind) {
    let _ = write!(
        out,
        "{{\"topic\":{},\"original_count\":{},\"read_count\":{},\"returned_count\":{},\"gap_threshold_s\":{},\"{}\":[",
        json_quote(&stream.topic),
        stream.original_count,
        stream.read_count,
        stream.frames.len(),
        json_number(stream.gap_threshold_s),
        if kind == SceneKind::Pose { "samples" } else { "frames" }
    );
    for (i, frame) in stream.frames.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(
            out,
            "{{\"t\":{},\"source_time_ns\":\"{}\",\"frame_id\":{}",
            json_number(frame.t),
            frame.source_time_ns,
            json_quote(&frame.frame_id)
        );
        if kind == SceneKind::Pose {
            let _ = write!(
                out,
                ",\"position\":{},\"orientation\":{}",
                numbers(&frame.points),
                numbers(&frame.orientation)
            );
        } else {
            let label = if kind == SceneKind::Cloud { "original_points" } else { "original_poses" };
            let _ = write!(out, ",\"{label}\":{},\"points\":{}", frame.original_count, numbers(&frame.points));
        }
        if frame.gap_before {
            out.push_str(",\"gap_before\":true");
        }
        if frame.carried_forward {
            out.push_str(",\"carried_forward\":true");
        }
        out.push('}');
    }
    out.push_str("]}");
}

impl RecordedScene {
    pub fn json(&self) -> String {
        let mut out = format!(
            "{{\"version\":1,\"ok\":true,\"mode\":\"{}\",\"start_time_ns\":\"{}\",\"duration_s\":{},\
             \"window\":{{\"start_s\":{},\"end_s\":{}}},\"topics\":[",
            if self.info { "scene-info" } else { "scene" },
            self.start_time_ns,
            json_number(self.duration_s),
            json_number(self.start_s),
            json_number(self.end_s)
        );
        for (i, topic) in self.topics.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            let _ = write!(
                out,
                "{{\"topic\":{},\"type_name\":{},\"kind\":\"{}\",\"message_count\":{}}}",
                json_quote(topic.topic),
                json_quote(topic.type_name),
                topic.kind.name(),
                topic.message_count
            );
        }
        let _ = write!(
            out,
            "],\"display_budget\":{{\"max_vertices\":{MAX_VERTICES},\"cloud_points_per_frame\":{},\
             \"path_points_per_frame\":{}}},\"cloud\":",
            self.cloud_points_per_frame, self.path_points_per_frame
        );
        match &self.cloud {
            Some(stream) => stream_json(&mut out, stream, SceneKind::Cloud),
            None => out.push_str("null"),
        }
        out.push_str(",\"trajectory\":");
        match &self.trajectory {
            Some(stream) => stream_json(&mut out, stream, SceneKind::Pose),
            None => out.push_str("null"),
        }
        out.push_str(",\"paths\":[");
        for (i, stream) in self.paths.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            stream_json(&mut out, stream, SceneKind::Path);
        }
        out.push_str("]}");
        out
    }
}
