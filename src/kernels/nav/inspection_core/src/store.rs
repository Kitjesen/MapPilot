use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use crate::types::{
    normalize_loop_mode, safe_field, safe_id, validate_route, validate_task_event, FailurePolicy,
    Point, Route, RouteSummary, RunState, RunStatus, TaskEvent, TaskEventKind,
};

const ROUTE_HEADER: &[u8] = b"LINGTU_INSPECTION_ROUTE\t1";
const CHECKPOINT_HEADER: &[u8] = b"LINGTU_INSPECTION_TASK_EVENT_CHECKPOINT\t1\n";
const MAX_CHECKPOINT_BYTES: u64 = 64 * 1024;

static TEMP_COUNTER: AtomicU64 = AtomicU64::new(0);

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StoreResult {
    pub ok: bool,
    pub reason: String,
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CheckpointLoadState {
    NotFound = 0,
    Loaded = 1,
    Corrupt = 2,
    IoError = 3,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CheckpointLoadResult {
    pub state: CheckpointLoadState,
    pub event: Option<TaskEvent>,
    pub reason: String,
}

fn temporary_path(target: &Path) -> PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let seq = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
    let mut os = target.as_os_str().to_os_string();
    os.push(format!(".tmp.{nanos}.{seq}"));
    PathBuf::from(os)
}

fn lock_path(target: &Path) -> PathBuf {
    let mut os = target.as_os_str().to_os_string();
    os.push(".lock");
    PathBuf::from(os)
}

struct RouteFileLock {
    _file: File,
}

impl RouteFileLock {
    fn acquire(path: &Path) -> io::Result<Self> {
        let mut opts = OpenOptions::new();
        opts.read(true).write(true).create(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            opts.mode(0o600);
        }
        let file = opts.open(path)?;
        file.lock()?;
        Ok(Self { _file: file })
    }
}

pub fn atomic_publish_file(temporary: &Path, target: &Path) -> Result<(), String> {
    match fs::rename(temporary, target) {
        Ok(()) => {
            #[cfg(unix)]
            if let Some(dir) = target.parent() {
                if let Ok(d) = File::open(dir) {
                    let _ = d.sync_all();
                }
            }
            Ok(())
        }
        Err(err) => {
            let _ = fs::remove_file(temporary);
            Err(format!("route_publish_failed:{err}"))
        }
    }
}

fn hex_encode(bytes: &[u8]) -> Vec<u8> {
    const DIGITS: &[u8; 16] = b"0123456789abcdef";
    let mut out = Vec::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push(DIGITS[(b >> 4) as usize]);
        out.push(DIGITS[(b & 0x0f) as usize]);
    }
    out
}

fn hex_decode(encoded: &[u8]) -> Option<Vec<u8>> {
    if encoded.len() % 2 != 0 {
        return None;
    }
    let nibble = |ch: u8| -> Option<u8> {
        match ch {
            b'0'..=b'9' => Some(ch - b'0'),
            b'a'..=b'f' => Some(ch - b'a' + 10),
            b'A'..=b'F' => Some(ch - b'A' + 10),
            _ => None,
        }
    };
    let mut out = Vec::with_capacity(encoded.len() / 2);
    for pair in encoded.chunks_exact(2) {
        let hi = nibble(pair[0])?;
        let lo = nibble(pair[1])?;
        out.push((hi << 4) | lo);
    }
    Some(out)
}

fn append_field(payload: &mut Vec<u8>, name: &[u8], value: &[u8]) {
    payload.extend_from_slice(name);
    payload.push(b'\t');
    payload.extend_from_slice(value);
    payload.push(b'\n');
}

fn format_double(value: f64) -> String {
    format!("{value}")
}

fn serialize_checkpoint_payload(event: &TaskEvent) -> Vec<u8> {
    let status = &event.status;
    let mut payload = Vec::with_capacity(512);
    payload.extend_from_slice(CHECKPOINT_HEADER);
    append_field(&mut payload, b"sequence", event.sequence.to_string().as_bytes());
    append_field(&mut payload, b"timestamp", format_double(event.timestamp_s).as_bytes());
    append_field(&mut payload, b"kind", event.kind.to_string().as_bytes());
    append_field(&mut payload, b"event_request_id", &hex_encode(&event.request_id));
    append_field(&mut payload, b"state", status.state.to_string().as_bytes());
    append_field(&mut payload, b"task_id", &hex_encode(&status.task_id));
    append_field(&mut payload, b"command_request_id", &hex_encode(&status.request_id));
    append_field(&mut payload, b"map_id", &hex_encode(&status.map_id));
    append_field(
        &mut payload,
        b"map_content_epoch",
        status.map_content_epoch.to_string().as_bytes(),
    );
    append_field(&mut payload, b"route_id", &hex_encode(&status.route_id));
    append_field(
        &mut payload,
        b"route_revision",
        status.route_revision.to_string().as_bytes(),
    );
    append_field(
        &mut payload,
        b"point_index",
        status.point_index.to_string().as_bytes(),
    );
    append_field(
        &mut payload,
        b"point_count",
        status.point_count.to_string().as_bytes(),
    );
    append_field(
        &mut payload,
        b"loop_index",
        status.loop_index.to_string().as_bytes(),
    );
    append_field(
        &mut payload,
        b"retry_count",
        status.retry_count.to_string().as_bytes(),
    );
    append_field(&mut payload, b"action", &hex_encode(&status.action));
    append_field(
        &mut payload,
        b"action_request_id",
        &hex_encode(&status.action_request_id),
    );
    append_field(&mut payload, b"evidence_id", &hex_encode(&status.evidence_id));
    append_field(
        &mut payload,
        b"phase_started_at",
        format_double(status.phase_started_at_s).as_bytes(),
    );
    append_field(
        &mut payload,
        b"stable_since",
        format_double(status.stable_since_s).as_bytes(),
    );
    append_field(
        &mut payload,
        b"deadline",
        format_double(status.deadline_s).as_bytes(),
    );
    append_field(&mut payload, b"reason", &hex_encode(&status.reason));
    payload
}

fn parse_u64_strict(bytes: &[u8]) -> Option<u64> {
    if bytes.is_empty() || !bytes.iter().all(|b| b.is_ascii_digit()) {
        return None;
    }
    std::str::from_utf8(bytes).ok()?.parse::<u64>().ok()
}

fn parse_u32_strict(bytes: &[u8]) -> Option<u32> {
    if bytes.is_empty() || !bytes.iter().all(|b| b.is_ascii_digit()) {
        return None;
    }
    std::str::from_utf8(bytes).ok()?.parse::<u32>().ok()
}

fn parse_i64_strict(bytes: &[u8]) -> Option<i64> {
    if bytes.is_empty() {
        return None;
    }
    let digits = if bytes[0] == b'-' {
        &bytes[1..]
    } else {
        bytes
    };
    if digits.is_empty() || !digits.iter().all(|b| b.is_ascii_digit()) {
        return None;
    }
    std::str::from_utf8(bytes).ok()?.parse::<i64>().ok()
}

fn parse_i32_strict(bytes: &[u8]) -> Option<i32> {
    if bytes.is_empty() {
        return None;
    }
    let digits = if bytes[0] == b'-' {
        &bytes[1..]
    } else {
        bytes
    };
    if digits.is_empty() || !digits.iter().all(|b| b.is_ascii_digit()) {
        return None;
    }
    std::str::from_utf8(bytes).ok()?.parse::<i32>().ok()
}

fn parse_f64_strict(bytes: &[u8]) -> Option<f64> {
    if bytes.is_empty() {
        return None;
    }
    let s = std::str::from_utf8(bytes).ok()?;
    let val = s.parse::<f64>().ok()?;
    val.is_finite().then_some(val)
}

fn parse_checkpoint_payload(payload: &[u8]) -> Result<TaskEvent, String> {
    const FIELDS: [&[u8]; 22] = [
        b"sequence",
        b"timestamp",
        b"kind",
        b"event_request_id",
        b"state",
        b"task_id",
        b"command_request_id",
        b"map_id",
        b"map_content_epoch",
        b"route_id",
        b"route_revision",
        b"point_index",
        b"point_count",
        b"loop_index",
        b"retry_count",
        b"action",
        b"action_request_id",
        b"evidence_id",
        b"phase_started_at",
        b"stable_since",
        b"deadline",
        b"reason",
    ];
    const LEGACY_FIELDS: [&[u8]; 24] = [
        b"sequence",
        b"timestamp",
        b"kind",
        b"event_request_id",
        b"state",
        b"task_id",
        b"run_id",
        b"command_request_id",
        b"map_id",
        b"map_content_epoch",
        b"route_id",
        b"route_revision",
        b"point_index",
        b"point_count",
        b"loop_index",
        b"retry_count",
        b"point_id",
        b"action",
        b"action_request_id",
        b"evidence_id",
        b"phase_started_at",
        b"stable_since",
        b"deadline",
        b"reason",
    ];

    if !payload.starts_with(CHECKPOINT_HEADER) {
        return Err("checkpoint_header_invalid".to_string());
    }
    let header_size = CHECKPOINT_HEADER.len();
    let tail = &payload[header_size..];
    let legacy = tail.windows(b"\nrun_id\t".len()).any(|w| w == b"\nrun_id\t");
    let fields: &[&[u8]] = if legacy { &LEGACY_FIELDS } else { &FIELDS };

    let mut values: Vec<&[u8]> = Vec::with_capacity(fields.len());
    let mut begin = header_size;
    for &expected in fields {
        let Some(rel_end) = payload[begin..].iter().position(|&b| b == b'\n') else {
            return Err("checkpoint_field_missing".to_string());
        };
        let end = begin + rel_end;
        let line = &payload[begin..end];
        let Some(sep) = line.iter().position(|&b| b == b'\t') else {
            return Err(format!(
                "checkpoint_field_invalid:{}",
                String::from_utf8_lossy(expected)
            ));
        };
        if line[sep + 1..].contains(&b'\t') || &line[..sep] != expected {
            return Err(format!(
                "checkpoint_field_invalid:{}",
                String::from_utf8_lossy(expected)
            ));
        }
        values.push(&line[sep + 1..]);
        begin = end + 1;
    }
    if begin != payload.len() {
        return Err("checkpoint_extra_fields".to_string());
    }

    let idx = |modern: usize, old: usize| if legacy { old } else { modern };
    let val_err = || "checkpoint_value_invalid".to_string();

    let sequence = parse_u64_strict(values[0]).ok_or_else(val_err)?;
    let timestamp_s = parse_f64_strict(values[1]).ok_or_else(val_err)?;
    let kind = parse_i32_strict(values[2]).ok_or_else(val_err)?;
    let request_id = hex_decode(values[3]).ok_or_else(val_err)?;
    let state = parse_i32_strict(values[4]).ok_or_else(val_err)?;
    let task_id = hex_decode(values[5]).ok_or_else(val_err)?;
    let cmd_request_id = hex_decode(values[idx(6, 7)]).ok_or_else(val_err)?;
    let map_id = hex_decode(values[idx(7, 8)]).ok_or_else(val_err)?;
    let map_content_epoch = parse_i64_strict(values[idx(8, 9)]).ok_or_else(val_err)?;
    let route_id = hex_decode(values[idx(9, 10)]).ok_or_else(val_err)?;
    let route_revision = parse_u64_strict(values[idx(10, 11)]).ok_or_else(val_err)?;
    let point_index_u64 = parse_u64_strict(values[idx(11, 12)]).ok_or_else(val_err)?;
    let point_count_u64 = parse_u64_strict(values[idx(12, 13)]).ok_or_else(val_err)?;
    let loop_index = parse_u32_strict(values[idx(13, 14)]).ok_or_else(val_err)?;
    let retry_count = parse_u32_strict(values[idx(14, 15)]).ok_or_else(val_err)?;
    let action = hex_decode(values[idx(15, 17)]).ok_or_else(val_err)?;
    let action_request_id = hex_decode(values[idx(16, 18)]).ok_or_else(val_err)?;
    let evidence_id = hex_decode(values[idx(17, 19)]).ok_or_else(val_err)?;
    let phase_started_at_s = parse_f64_strict(values[idx(18, 20)]).ok_or_else(val_err)?;
    let stable_since_s = parse_f64_strict(values[idx(19, 21)]).ok_or_else(val_err)?;
    let deadline_s = parse_f64_strict(values[idx(20, 22)]).ok_or_else(val_err)?;
    let reason = hex_decode(values[idx(21, 23)]).ok_or_else(val_err)?;

    let point_index = usize::try_from(point_index_u64).map_err(|_| val_err())?;
    let point_count = usize::try_from(point_count_u64).map_err(|_| val_err())?;

    let parsed = TaskEvent {
        sequence,
        timestamp_s,
        kind,
        request_id,
        status: RunStatus {
            state,
            task_id,
            request_id: cmd_request_id,
            map_id,
            map_content_epoch,
            route_id,
            route_revision,
            point_index,
            point_count,
            loop_index,
            retry_count,
            action,
            action_request_id,
            evidence_id,
            phase_started_at_s,
            stable_since_s,
            deadline_s,
            reason,
        },
    };

    let validation = validate_task_event(&parsed);
    if !validation.ok {
        return Err(format!("checkpoint_event_invalid:{}", validation.reason));
    }
    if !legacy && serialize_checkpoint_payload(&parsed).as_slice() != payload {
        return Err("checkpoint_not_canonical".to_string());
    }
    Ok(parsed)
}

fn split_lines_lf(bytes: &[u8]) -> Vec<&[u8]> {
    let mut lines = Vec::new();
    let mut start = 0usize;
    while start < bytes.len() {
        match bytes[start..].iter().position(|&b| b == b'\n') {
            Some(rel) => {
                lines.push(&bytes[start..start + rel]);
                start += rel + 1;
            }
            None => {
                lines.push(&bytes[start..]);
                break;
            }
        }
    }
    lines
}

fn split_tab(line: &[u8]) -> Vec<&[u8]> {
    line.split(|&b| b == b'\t').collect()
}

fn parse_route_number<T: std::str::FromStr>(bytes: &[u8]) -> Option<T> {
    std::str::from_utf8(bytes).ok()?.parse::<T>().ok()
}

fn serialize_route_file(route: &Route) -> Vec<u8> {
    let mut out = Vec::with_capacity(256 + route.points.len() * 96);
    out.extend_from_slice(ROUTE_HEADER);
    out.push(b'\n');
    out.extend_from_slice(b"R\t");
    out.extend_from_slice(&route.id);
    out.push(b'\t');
    out.extend_from_slice(&route.name);
    out.push(b'\t');
    out.extend_from_slice(&route.map_id);
    out.push(b'\t');
    out.extend_from_slice(route.map_content_epoch.to_string().as_bytes());
    out.push(b'\t');
    out.extend_from_slice(route.revision.to_string().as_bytes());
    out.push(b'\t');
    out.extend_from_slice(route.loop_count.to_string().as_bytes());
    out.push(b'\t');
    out.extend_from_slice(FailurePolicy::name_from_i32(route.failure_policy).as_bytes());
    out.push(b'\t');
    out.extend_from_slice(route.max_retries.to_string().as_bytes());
    out.push(b'\t');
    out.extend_from_slice(format_double(route.loop_interval_s).as_bytes());
    out.push(b'\t');
    let loop_mode = normalize_loop_mode(&route.loop_mode).unwrap_or(b"once");
    out.extend_from_slice(loop_mode);
    out.push(b'\t');
    out.extend_from_slice(format_double(route.default_speed_mps).as_bytes());
    out.push(b'\n');

    for point in &route.points {
        out.extend_from_slice(b"P\t");
        out.extend_from_slice(&point.id);
        out.push(b'\t');
        out.extend_from_slice(&point.frame_id);
        out.push(b'\t');
        out.extend_from_slice(format_double(point.x_m).as_bytes());
        out.push(b'\t');
        out.extend_from_slice(format_double(point.y_m).as_bytes());
        out.push(b'\t');
        out.extend_from_slice(format_double(point.z_m).as_bytes());
        out.push(b'\t');
        out.push(if point.has_yaw { b'1' } else { b'0' });
        out.push(b'\t');
        out.extend_from_slice(format_double(point.yaw_rad).as_bytes());
        out.push(b'\t');
        out.extend_from_slice(format_double(point.position_tolerance_m).as_bytes());
        out.push(b'\t');
        out.extend_from_slice(format_double(point.yaw_tolerance_rad).as_bytes());
        out.push(b'\t');
        out.extend_from_slice(format_double(point.dwell_s).as_bytes());
        out.push(b'\t');
        out.push(if point.enabled { b'1' } else { b'0' });
        out.push(b'\t');
        out.extend_from_slice(&point.action);
        out.push(b'\t');
        out.push(if point.pass_through { b'1' } else { b'0' });
        out.push(b'\n');
    }
    out
}

fn parse_route_file(bytes: &[u8], expected_map_id: &[u8], expected_route_id: &[u8]) -> Option<Route> {
    let lines = split_lines_lf(bytes);
    if lines.len() < 2 || lines[0] != ROUTE_HEADER {
        return None;
    }
    let route_fields = split_tab(lines[1]);
    if !(9..=12).contains(&route_fields.len()) || route_fields[0] != b"R" {
        return None;
    }
    let loop_interval_s = if route_fields.len() >= 10 {
        parse_route_number::<f64>(route_fields[9])?
    } else {
        0.0
    };
    let loop_mode = if route_fields.len() >= 11 {
        normalize_loop_mode(route_fields[10])?.to_vec()
    } else {
        b"once".to_vec()
    };
    let default_speed_mps = if route_fields.len() >= 12 {
        parse_route_number::<f64>(route_fields[11])?
    } else {
        0.0
    };
    let mut route = Route {
        id: route_fields[1].to_vec(),
        name: route_fields[2].to_vec(),
        map_id: route_fields[3].to_vec(),
        map_content_epoch: parse_route_number::<i64>(route_fields[4])?,
        revision: parse_route_number::<u64>(route_fields[5])?,
        loop_mode,
        loop_count: parse_route_number::<u32>(route_fields[6])?,
        failure_policy: FailurePolicy::parse_name(route_fields[7]) as i32,
        max_retries: parse_route_number::<u32>(route_fields[8])?,
        loop_interval_s,
        default_speed_mps,
        points: Vec::with_capacity(lines.len().saturating_sub(2)),
    };

    for &line in &lines[2..] {
        let fields = split_tab(line);
        if (fields.len() != 13 && fields.len() != 14) || fields[0] != b"P" {
            return None;
        }
        let pass_through = if fields.len() == 14 {
            parse_route_number::<i32>(fields[13])? != 0
        } else {
            false
        };
        route.points.push(Point {
            id: fields[1].to_vec(),
            frame_id: fields[2].to_vec(),
            x_m: parse_route_number::<f64>(fields[3])?,
            y_m: parse_route_number::<f64>(fields[4])?,
            z_m: parse_route_number::<f64>(fields[5])?,
            has_yaw: parse_route_number::<i32>(fields[6])? != 0,
            yaw_rad: parse_route_number::<f64>(fields[7])?,
            position_tolerance_m: parse_route_number::<f64>(fields[8])?,
            yaw_tolerance_rad: parse_route_number::<f64>(fields[9])?,
            dwell_s: parse_route_number::<f64>(fields[10])?,
            enabled: parse_route_number::<i32>(fields[11])? != 0,
            action: fields[12].to_vec(),
            pass_through,
        });
    }

    if route.map_id != expected_map_id
        || route.id != expected_route_id
        || !validate_route(&route).ok
    {
        return None;
    }
    Some(route)
}

#[derive(Clone)]
pub struct Store {
    data_dir: PathBuf,
}

impl Store {
    pub fn new(data_dir: PathBuf) -> Self {
        let abs = std::path::absolute(&data_dir).unwrap_or(data_dir);
        Self { data_dir: abs }
    }

    pub fn data_dir(&self) -> &Path {
        &self.data_dir
    }

    pub fn task_event_checkpoint_path(&self) -> PathBuf {
        self.data_dir.join("task_event_checkpoint.v1")
    }

    pub fn route_directory(&self, map_id: &str) -> PathBuf {
        self.data_dir.join("routes").join(map_id)
    }

    pub fn route_path(&self, map_id: &str, route_id: &str) -> PathBuf {
        self.route_directory(map_id)
            .join(format!("{route_id}.ltroute"))
    }

    pub fn put(&self, route: &Route) -> StoreResult {
        let validation = validate_route(route);
        if !validation.ok {
            return StoreResult {
                ok: false,
                reason: validation.reason.to_string(),
            };
        }
        if !safe_field(&route.name) {
            return StoreResult {
                ok: false,
                reason: "invalid_route_name".to_string(),
            };
        }
        for point in &route.points {
            if !safe_field(&point.action) {
                return StoreResult {
                    ok: false,
                    reason: "invalid_point_action".to_string(),
                };
            }
        }
        // Safe IDs are pure ASCII.
        let map_id_str = std::str::from_utf8(&route.map_id).unwrap_or("");
        let route_id_str = std::str::from_utf8(&route.id).unwrap_or("");
        let directory = self.route_directory(map_id_str);
        let target = self.route_path(map_id_str, route_id_str);
        if let Err(err) = fs::create_dir_all(&directory) {
            return StoreResult {
                ok: false,
                reason: format!("route_directory_create_failed:{err}"),
            };
        }

        let _lock = match RouteFileLock::acquire(&lock_path(&target)) {
            Ok(l) => l,
            Err(_) => {
                return StoreResult {
                    ok: false,
                    reason: "route_lock_failed".to_string(),
                };
            }
        };

        let existing = self.get(&route.map_id, &route.id);
        if existing.is_none() && route.revision != 1 {
            return StoreResult {
                ok: false,
                reason: "new_route_revision_must_be_one".to_string(),
            };
        }
        if let Some(prev) = existing {
            if route.revision != prev.revision.saturating_add(1) || prev.revision == u64::MAX {
                return StoreResult {
                    ok: false,
                    reason: "route_revision_must_increment_by_one".to_string(),
                };
            }
        }

        let temporary = temporary_path(&target);
        let bytes = serialize_route_file(route);
        let mut file = match File::create(&temporary) {
            Ok(f) => f,
            Err(_) => {
                return StoreResult {
                    ok: false,
                    reason: "route_temporary_open_failed".to_string(),
                };
            }
        };
        if file.write_all(&bytes).is_err() || file.flush().is_err() || file.sync_data().is_err() {
            drop(file);
            let _ = fs::remove_file(&temporary);
            return StoreResult {
                ok: false,
                reason: "route_temporary_write_failed".to_string(),
            };
        }
        drop(file);
        if let Err(err) = atomic_publish_file(&temporary, &target) {
            return StoreResult {
                ok: false,
                reason: err,
            };
        }
        StoreResult {
            ok: true,
            reason: "route_saved".to_string(),
        }
    }

    pub fn get(&self, map_id: &[u8], route_id: &[u8]) -> Option<Route> {
        if !safe_id(map_id) || !safe_id(route_id) {
            return None;
        }
        let map_id_str = std::str::from_utf8(map_id).ok()?;
        let route_id_str = std::str::from_utf8(route_id).ok()?;
        let bytes = fs::read(self.route_path(map_id_str, route_id_str)).ok()?;
        parse_route_file(&bytes, map_id, route_id)
    }

    pub fn delete(&self, map_id: &[u8], route_id: &[u8]) -> StoreResult {
        if !safe_id(map_id) || !safe_id(route_id) {
            return StoreResult {
                ok: false,
                reason: "invalid_route_identifier".to_string(),
            };
        }
        let map_id_str = std::str::from_utf8(map_id).unwrap_or("");
        let route_id_str = std::str::from_utf8(route_id).unwrap_or("");
        let path = self.route_path(map_id_str, route_id_str);
        let parent_exists = path
            .parent()
            .and_then(|p| p.try_exists().ok())
            .unwrap_or(false);
        if !parent_exists {
            return StoreResult {
                ok: false,
                reason: "route_not_found".to_string(),
            };
        }
        let _lock = match RouteFileLock::acquire(&lock_path(&path)) {
            Ok(l) => l,
            Err(_) => {
                return StoreResult {
                    ok: false,
                    reason: "route_lock_failed".to_string(),
                };
            }
        };
        if !path.exists() {
            return StoreResult {
                ok: false,
                reason: "route_not_found".to_string(),
            };
        }
        if let Err(err) = fs::remove_file(&path) {
            return StoreResult {
                ok: false,
                reason: format!("route_delete_failed:{err}"),
            };
        }
        StoreResult {
            ok: true,
            reason: "route_deleted".to_string(),
        }
    }

    pub fn list(&self, map_id: &[u8]) -> Vec<RouteSummary> {
        let mut routes = Vec::new();
        if !safe_id(map_id) {
            return routes;
        }
        let Ok(map_id_str) = std::str::from_utf8(map_id) else {
            return routes;
        };
        let directory = self.route_directory(map_id_str);
        let Ok(entries) = fs::read_dir(&directory) else {
            return routes;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            let Ok(ft) = entry.file_type() else {
                continue;
            };
            if !ft.is_file() || path.extension().and_then(|e| e.to_str()) != Some("ltroute") {
                continue;
            }
            let Some(stem) = path.file_stem().and_then(|s| s.to_str()) else {
                continue;
            };
            let Some(route) = self.get(map_id, stem.as_bytes()) else {
                continue;
            };
            routes.push(RouteSummary {
                id: route.id,
                name: route.name,
                map_id: route.map_id,
                map_content_epoch: route.map_content_epoch,
                revision: route.revision,
                point_count: route.points.len(),
            });
        }
        routes.sort_by(|lhs, rhs| lhs.id.cmp(&rhs.id));
        routes
    }

    pub fn status_json(&self) -> Vec<u8> {
        let path = self.data_dir.join("run_status.json");
        match fs::read(&path) {
            Ok(bytes) if !bytes.is_empty() => bytes,
            _ => run_status_to_json(&RunStatus::default()),
        }
    }

    pub fn write_run_status(&self, status: &RunStatus) -> StoreResult {
        let target = self.data_dir.join("run_status.json");
        if let Some(directory) = target.parent() {
            if let Err(err) = fs::create_dir_all(directory) {
                return StoreResult {
                    ok: false,
                    reason: format!("status_directory_create_failed:{err}"),
                };
            }
        }
        let temporary = temporary_path(&target);
        let payload = run_status_to_json(status);
        let mut file = match File::create(&temporary) {
            Ok(f) => f,
            Err(_) => {
                return StoreResult {
                    ok: false,
                    reason: "status_temporary_open_failed".to_string(),
                };
            }
        };
        if file.write_all(&payload).is_err() || file.flush().is_err() || file.sync_data().is_err()
        {
            drop(file);
            let _ = fs::remove_file(&temporary);
            return StoreResult {
                ok: false,
                reason: "status_temporary_write_failed".to_string(),
            };
        }
        drop(file);
        if let Err(err) = atomic_publish_file(&temporary, &target) {
            return StoreResult {
                ok: false,
                reason: err,
            };
        }
        StoreResult {
            ok: true,
            reason: "status_saved".to_string(),
        }
    }

    pub fn quarantine_corrupt_checkpoint(&self) -> bool {
        let path = self.task_event_checkpoint_path();
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let mut quarantined = path.as_os_str().to_os_string();
        quarantined.push(format!(".corrupt.{nanos}"));
        fs::rename(&path, PathBuf::from(quarantined)).is_ok()
    }

    pub fn put_task_event_checkpoint(&self, event: &TaskEvent) -> StoreResult {
        let validation = validate_task_event(event);
        if !validation.ok {
            return StoreResult {
                ok: false,
                reason: format!("checkpoint_invalid:{}", validation.reason),
            };
        }

        let target = self.task_event_checkpoint_path();
        if let Some(directory) = target.parent() {
            if let Err(err) = fs::create_dir_all(directory) {
                return StoreResult {
                    ok: false,
                    reason: format!("checkpoint_directory_create_failed:{err}"),
                };
            }
        }

        let existing = self.load_task_event_checkpoint();
        match existing.state {
            CheckpointLoadState::Corrupt => {
                return StoreResult {
                    ok: false,
                    reason: format!("checkpoint_existing_corrupt:{}", existing.reason),
                };
            }
            CheckpointLoadState::IoError => {
                return StoreResult {
                    ok: false,
                    reason: format!("checkpoint_existing_io_error:{}", existing.reason),
                };
            }
            CheckpointLoadState::NotFound => {
                if event.sequence != 1 {
                    return StoreResult {
                        ok: false,
                        reason: "checkpoint_first_sequence_must_be_one".to_string(),
                    };
                }
            }
            CheckpointLoadState::Loaded => {
                if let Some(current) = existing.event {
                    if event.sequence < current.sequence {
                        return StoreResult {
                            ok: false,
                            reason: "checkpoint_sequence_regression".to_string(),
                        };
                    }
                    if event.sequence == current.sequence {
                        if serialize_checkpoint_payload(event)
                            != serialize_checkpoint_payload(&current)
                        {
                            return StoreResult {
                                ok: false,
                                reason: "checkpoint_sequence_conflict".to_string(),
                            };
                        }
                        return StoreResult {
                            ok: true,
                            reason: "checkpoint_unchanged".to_string(),
                        };
                    }
                    if current.sequence == u64::MAX || event.sequence != current.sequence + 1 {
                        return StoreResult {
                            ok: false,
                            reason: "checkpoint_sequence_gap".to_string(),
                        };
                    }
                }
            }
        }

        let temporary = temporary_path(&target);
        let payload = serialize_checkpoint_payload(event);
        let mut file = match File::create(&temporary) {
            Ok(f) => f,
            Err(_) => {
                return StoreResult {
                    ok: false,
                    reason: "checkpoint_temporary_open_failed".to_string(),
                };
            }
        };
        if file.write_all(&payload).is_err() || file.flush().is_err() || file.sync_data().is_err() {
            drop(file);
            let _ = fs::remove_file(&temporary);
            return StoreResult {
                ok: false,
                reason: "checkpoint_temporary_write_failed".to_string(),
            };
        }
        drop(file);
        if let Err(err) = atomic_publish_file(&temporary, &target) {
            return StoreResult {
                ok: false,
                reason: err,
            };
        }
        StoreResult {
            ok: true,
            reason: "checkpoint_saved".to_string(),
        }
    }

    pub fn load_task_event_checkpoint(&self) -> CheckpointLoadResult {
        let path = self.task_event_checkpoint_path();
        let meta = match fs::metadata(&path) {
            Ok(m) => m,
            Err(err) if err.kind() == io::ErrorKind::NotFound => {
                return CheckpointLoadResult {
                    state: CheckpointLoadState::NotFound,
                    event: None,
                    reason: "checkpoint_not_found".to_string(),
                };
            }
            Err(err) => {
                return CheckpointLoadResult {
                    state: CheckpointLoadState::IoError,
                    event: None,
                    reason: format!("checkpoint_stat_failed:{err}"),
                };
            }
        };
        let size = meta.len();
        if size == 0 || size > MAX_CHECKPOINT_BYTES {
            return CheckpointLoadResult {
                state: CheckpointLoadState::Corrupt,
                event: None,
                reason: "checkpoint_size_invalid".to_string(),
            };
        }

        let serialized = match fs::read(&path) {
            Ok(b) => b,
            Err(_) => {
                return CheckpointLoadResult {
                    state: CheckpointLoadState::IoError,
                    event: None,
                    reason: "checkpoint_read_failed".to_string(),
                };
            }
        };

        match parse_checkpoint_payload(&serialized) {
            Ok(event) => CheckpointLoadResult {
                state: CheckpointLoadState::Loaded,
                event: Some(event),
                reason: "checkpoint_loaded".to_string(),
            },
            Err(reason) => CheckpointLoadResult {
                state: CheckpointLoadState::Corrupt,
                event: None,
                reason,
            },
        }
    }
}

fn push_escaped_json_string(out: &mut Vec<u8>, value: &[u8]) {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    out.push(b'"');
    for &ch in value {
        match ch {
            b'"' => out.extend_from_slice(b"\\\""),
            b'\\' => out.extend_from_slice(b"\\\\"),
            0x08 => out.extend_from_slice(b"\\b"),
            0x0c => out.extend_from_slice(b"\\f"),
            b'\n' => out.extend_from_slice(b"\\n"),
            b'\r' => out.extend_from_slice(b"\\r"),
            b'\t' => out.extend_from_slice(b"\\t"),
            0x00..=0x1f => {
                out.extend_from_slice(b"\\u00");
                out.push(HEX[(ch >> 4) as usize]);
                out.push(HEX[(ch & 0x0f) as usize]);
            }
            _ => out.push(ch),
        }
    }
    out.push(b'"');
}

pub fn route_to_json(route: &Route) -> Vec<u8> {
    let mut out = Vec::with_capacity(256 + route.points.len() * 160);
    out.extend_from_slice(br#"{"schema_version":"nav.inspection.route.v1","id":"#);
    push_escaped_json_string(&mut out, &route.id);
    out.extend_from_slice(br#","name":"#);
    push_escaped_json_string(&mut out, &route.name);
    out.extend_from_slice(br#","map_id":"#);
    push_escaped_json_string(&mut out, &route.map_id);
    out.extend_from_slice(br#","map_content_epoch":"#);
    out.extend_from_slice(route.map_content_epoch.to_string().as_bytes());
    out.extend_from_slice(br#","revision":"#);
    out.extend_from_slice(route.revision.to_string().as_bytes());
    out.extend_from_slice(br#","loop_mode":""#);
    out.extend_from_slice(normalize_loop_mode(&route.loop_mode).unwrap_or(b"once"));
    out.extend_from_slice(br#"","loop_count":"#);
    out.extend_from_slice(route.loop_count.to_string().as_bytes());
    out.extend_from_slice(br#","loop_interval_s":"#);
    out.extend_from_slice(format_double(route.loop_interval_s).as_bytes());
    out.extend_from_slice(br#","default_speed_mps":"#);
    if route.default_speed_mps.is_finite() && route.default_speed_mps > 0.0 {
        out.extend_from_slice(format_double(route.default_speed_mps).as_bytes());
    } else {
        out.extend_from_slice(b"null");
    }
    out.extend_from_slice(br#","failure_policy":""#);
    out.extend_from_slice(FailurePolicy::name_from_i32(route.failure_policy).as_bytes());
    out.extend_from_slice(br#"","max_retries":"#);
    out.extend_from_slice(route.max_retries.to_string().as_bytes());
    out.extend_from_slice(br#","points":["#);
    for (i, point) in route.points.iter().enumerate() {
        if i > 0 {
            out.push(b',');
        }
        out.extend_from_slice(br#"{"id":"#);
        push_escaped_json_string(&mut out, &point.id);
        out.extend_from_slice(br#","frame_id":"#);
        push_escaped_json_string(&mut out, &point.frame_id);
        out.extend_from_slice(br#","x":"#);
        out.extend_from_slice(format_double(point.x_m).as_bytes());
        out.extend_from_slice(br#","y":"#);
        out.extend_from_slice(format_double(point.y_m).as_bytes());
        out.extend_from_slice(br#","z":"#);
        out.extend_from_slice(format_double(point.z_m).as_bytes());
        out.extend_from_slice(br#","yaw":"#);
        if point.has_yaw {
            out.extend_from_slice(format_double(point.yaw_rad).as_bytes());
        } else {
            out.extend_from_slice(b"null");
        }
        out.extend_from_slice(br#","position_tolerance_m":"#);
        out.extend_from_slice(format_double(point.position_tolerance_m).as_bytes());
        out.extend_from_slice(br#","yaw_tolerance_rad":"#);
        out.extend_from_slice(format_double(point.yaw_tolerance_rad).as_bytes());
        out.extend_from_slice(br#","dwell_s":"#);
        out.extend_from_slice(format_double(point.dwell_s).as_bytes());
        out.extend_from_slice(br#","action":"#);
        push_escaped_json_string(&mut out, &point.action);
        out.extend_from_slice(br#","enabled":"#);
        out.extend_from_slice(if point.enabled { b"true" } else { b"false" });
        out.extend_from_slice(br#","pass_through":"#);
        out.extend_from_slice(if point.pass_through { b"true" } else { b"false" });
        out.push(b'}');
    }
    out.extend_from_slice(b"]}");
    out
}

pub fn route_list_to_json(routes: &[RouteSummary]) -> Vec<u8> {
    let mut out = Vec::with_capacity(96 + routes.len() * 128);
    out.extend_from_slice(br#"{"schema_version":"nav.inspection.route-list.v1","routes":["#);
    for (i, route) in routes.iter().enumerate() {
        if i > 0 {
            out.push(b',');
        }
        out.extend_from_slice(br#"{"id":"#);
        push_escaped_json_string(&mut out, &route.id);
        out.extend_from_slice(br#","name":"#);
        push_escaped_json_string(&mut out, &route.name);
        out.extend_from_slice(br#","map_id":"#);
        push_escaped_json_string(&mut out, &route.map_id);
        out.extend_from_slice(br#","map_content_epoch":"#);
        out.extend_from_slice(route.map_content_epoch.to_string().as_bytes());
        out.extend_from_slice(br#","revision":"#);
        out.extend_from_slice(route.revision.to_string().as_bytes());
        out.extend_from_slice(br#","point_count":"#);
        out.extend_from_slice(route.point_count.to_string().as_bytes());
        out.push(b'}');
    }
    out.extend_from_slice(b"]}");
    out
}

pub fn run_status_to_json(status: &RunStatus) -> Vec<u8> {
    let mut out = Vec::with_capacity(384);
    out.extend_from_slice(br#"{"schema_version":"nav.inspection.status.v1","task_id":"#);
    push_escaped_json_string(&mut out, &status.task_id);
    out.extend_from_slice(br#","request_id":"#);
    push_escaped_json_string(&mut out, &status.request_id);
    out.extend_from_slice(br#","map_id":"#);
    push_escaped_json_string(&mut out, &status.map_id);
    out.extend_from_slice(br#","map_content_epoch":"#);
    out.extend_from_slice(status.map_content_epoch.to_string().as_bytes());
    out.extend_from_slice(br#","route_id":"#);
    push_escaped_json_string(&mut out, &status.route_id);
    out.extend_from_slice(br#","route_revision":"#);
    out.extend_from_slice(status.route_revision.to_string().as_bytes());
    out.extend_from_slice(br#","state":""#);
    out.extend_from_slice(RunState::name_from_i32(status.state).as_bytes());
    out.extend_from_slice(br#"","state_code":"#);
    out.extend_from_slice(status.state.to_string().as_bytes());
    out.extend_from_slice(br#","point_index":"#);
    out.extend_from_slice(status.point_index.to_string().as_bytes());
    out.extend_from_slice(br#","point_count":"#);
    out.extend_from_slice(status.point_count.to_string().as_bytes());
    out.extend_from_slice(br#","loop_index":"#);
    out.extend_from_slice(status.loop_index.to_string().as_bytes());
    out.extend_from_slice(br#","retry_count":"#);
    out.extend_from_slice(status.retry_count.to_string().as_bytes());
    out.extend_from_slice(br#","action":"#);
    push_escaped_json_string(&mut out, &status.action);
    out.extend_from_slice(br#","action_request_id":"#);
    push_escaped_json_string(&mut out, &status.action_request_id);
    out.extend_from_slice(br#","evidence_id":"#);
    push_escaped_json_string(&mut out, &status.evidence_id);
    out.extend_from_slice(br#","phase_started_at":"#);
    out.extend_from_slice(format_double(status.phase_started_at_s).as_bytes());
    out.extend_from_slice(br#","stable_since":"#);
    out.extend_from_slice(format_double(status.stable_since_s).as_bytes());
    out.extend_from_slice(br#","deadline":"#);
    out.extend_from_slice(format_double(status.deadline_s).as_bytes());
    out.extend_from_slice(br#","reason":"#);
    push_escaped_json_string(&mut out, &status.reason);
    out.push(b'}');
    out
}

pub fn task_event_to_json(event: &TaskEvent) -> Vec<u8> {
    let status = &event.status;
    let mut out = Vec::with_capacity(384);
    out.extend_from_slice(br#"{"schema_version":"nav.inspection.task-event.v1","sequence":"#);
    out.extend_from_slice(event.sequence.to_string().as_bytes());
    out.extend_from_slice(br#","timestamp":"#);
    out.extend_from_slice(format_double(event.timestamp_s).as_bytes());
    out.extend_from_slice(br#","kind":""#);
    out.extend_from_slice(TaskEventKind::name_from_i32(event.kind).as_bytes());
    out.extend_from_slice(br#"","task_id":"#);
    push_escaped_json_string(&mut out, &status.task_id);
    out.extend_from_slice(br#","request_id":"#);
    push_escaped_json_string(&mut out, &event.request_id);
    out.extend_from_slice(br#","map_id":"#);
    push_escaped_json_string(&mut out, &status.map_id);
    out.extend_from_slice(br#","map_content_epoch":"#);
    out.extend_from_slice(status.map_content_epoch.to_string().as_bytes());
    out.extend_from_slice(br#","route_id":"#);
    push_escaped_json_string(&mut out, &status.route_id);
    out.extend_from_slice(br#","route_revision":"#);
    out.extend_from_slice(status.route_revision.to_string().as_bytes());
    out.extend_from_slice(br#","state":""#);
    out.extend_from_slice(RunState::name_from_i32(status.state).as_bytes());
    out.extend_from_slice(br#"","state_code":"#);
    out.extend_from_slice(status.state.to_string().as_bytes());
    out.extend_from_slice(br#","point_index":"#);
    out.extend_from_slice(status.point_index.to_string().as_bytes());
    out.extend_from_slice(br#","point_count":"#);
    out.extend_from_slice(status.point_count.to_string().as_bytes());
    out.extend_from_slice(br#","loop_index":"#);
    out.extend_from_slice(status.loop_index.to_string().as_bytes());
    out.extend_from_slice(br#","retry_count":"#);
    out.extend_from_slice(status.retry_count.to_string().as_bytes());
    out.extend_from_slice(br#","action":"#);
    push_escaped_json_string(&mut out, &status.action);
    out.extend_from_slice(br#","action_request_id":"#);
    push_escaped_json_string(&mut out, &status.action_request_id);
    out.extend_from_slice(br#","evidence_id":"#);
    push_escaped_json_string(&mut out, &status.evidence_id);
    out.extend_from_slice(br#","reason":"#);
    push_escaped_json_string(&mut out, &status.reason);
    out.push(b'}');
    out
}
