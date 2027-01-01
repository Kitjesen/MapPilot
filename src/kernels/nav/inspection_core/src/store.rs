use std::fmt::Display;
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

impl StoreResult {
    fn ok(reason: impl Into<String>) -> Self {
        Self { ok: true, reason: reason.into() }
    }

    fn err(reason: impl Into<String>) -> Self {
        Self { ok: false, reason: reason.into() }
    }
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

impl CheckpointLoadResult {
    fn err(state: CheckpointLoadState, reason: impl Into<String>) -> Self {
        Self { state, event: None, reason: reason.into() }
    }
}

fn now_nanos() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0)
}

fn path_with_suffix(target: &Path, suffix: &str) -> PathBuf {
    let mut os = target.as_os_str().to_os_string();
    os.push(suffix);
    PathBuf::from(os)
}

fn temporary_path(target: &Path) -> PathBuf {
    let seq = TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
    path_with_suffix(target, &format!(".tmp.{}.{seq}", now_nanos()))
}

fn lock_path(target: &Path) -> PathBuf {
    path_with_suffix(target, ".lock")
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

fn ensure_dir(dir: &Path, kind: &str) -> Result<(), StoreResult> {
    fs::create_dir_all(dir)
        .map_err(|err| StoreResult::err(format!("{kind}_directory_create_failed:{err}")))
}

fn write_atomic_bytes(target: &Path, bytes: &[u8], kind: &str) -> StoreResult {
    let temporary = temporary_path(target);
    let Ok(mut file) = File::create(&temporary) else {
        return StoreResult::err(format!("{kind}_temporary_open_failed"));
    };
    if file.write_all(bytes).is_err() || file.flush().is_err() || file.sync_data().is_err() {
        drop(file);
        let _ = fs::remove_file(&temporary);
        return StoreResult::err(format!("{kind}_temporary_write_failed"));
    }
    drop(file);
    match atomic_publish_file(&temporary, target) {
        Ok(()) => StoreResult::ok(format!("{kind}_saved")),
        Err(err) => StoreResult::err(err),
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
    let nibble = |ch: u8| match ch {
        b'0'..=b'9' => Some(ch - b'0'),
        b'a'..=b'f' => Some(ch - b'a' + 10),
        b'A'..=b'F' => Some(ch - b'A' + 10),
        _ => None,
    };
    let mut out = Vec::with_capacity(encoded.len() / 2);
    for pair in encoded.chunks_exact(2) {
        out.push((nibble(pair[0])? << 4) | nibble(pair[1])?);
    }
    Some(out)
}

fn append_kv(payload: &mut Vec<u8>, name: &[u8], value: impl AsRef<[u8]>) {
    payload.extend_from_slice(name);
    payload.push(b'\t');
    payload.extend_from_slice(value.as_ref());
    payload.push(b'\n');
}

fn serialize_checkpoint_payload(event: &TaskEvent) -> Vec<u8> {
    let s = &event.status;
    let mut out = Vec::with_capacity(512);
    out.extend_from_slice(CHECKPOINT_HEADER);
    append_kv(&mut out, b"sequence", event.sequence.to_string());
    append_kv(&mut out, b"timestamp", event.timestamp_s.to_string());
    append_kv(&mut out, b"kind", event.kind.to_string());
    append_kv(&mut out, b"event_request_id", hex_encode(&event.request_id));
    append_kv(&mut out, b"state", s.state.to_string());
    append_kv(&mut out, b"task_id", hex_encode(&s.task_id));
    append_kv(&mut out, b"command_request_id", hex_encode(&s.request_id));
    append_kv(&mut out, b"map_id", hex_encode(&s.map_id));
    append_kv(&mut out, b"map_content_epoch", s.map_content_epoch.to_string());
    append_kv(&mut out, b"route_id", hex_encode(&s.route_id));
    append_kv(&mut out, b"route_revision", s.route_revision.to_string());
    append_kv(&mut out, b"point_index", s.point_index.to_string());
    append_kv(&mut out, b"point_count", s.point_count.to_string());
    append_kv(&mut out, b"loop_index", s.loop_index.to_string());
    append_kv(&mut out, b"retry_count", s.retry_count.to_string());
    append_kv(&mut out, b"action", hex_encode(&s.action));
    append_kv(&mut out, b"action_request_id", hex_encode(&s.action_request_id));
    append_kv(&mut out, b"evidence_id", hex_encode(&s.evidence_id));
    append_kv(&mut out, b"phase_started_at", s.phase_started_at_s.to_string());
    append_kv(&mut out, b"stable_since", s.stable_since_s.to_string());
    append_kv(&mut out, b"deadline", s.deadline_s.to_string());
    append_kv(&mut out, b"reason", hex_encode(&s.reason));
    out
}

fn parse_int_strict<T: std::str::FromStr>(bytes: &[u8], signed: bool) -> Option<T> {
    let digits = if signed && bytes.first() == Some(&b'-') {
        &bytes[1..]
    } else {
        bytes
    };
    if digits.is_empty() || !digits.iter().all(u8::is_ascii_digit) {
        return None;
    }
    std::str::from_utf8(bytes).ok()?.parse().ok()
}

fn parse_f64_strict(bytes: &[u8]) -> Option<f64> {
    let val = std::str::from_utf8(bytes).ok()?.parse::<f64>().ok()?;
    val.is_finite().then_some(val)
}

fn read_checkpoint_field<'a>(
    payload: &'a [u8],
    begin: &mut usize,
    expected: &[u8],
) -> Result<&'a [u8], String> {
    let rel_end = payload[*begin..]
        .iter()
        .position(|&b| b == b'\n')
        .ok_or_else(|| "checkpoint_field_missing".to_string())?;
    let line = &payload[*begin..*begin + rel_end];
    *begin += rel_end + 1;
    match line.iter().position(|&b| b == b'\t') {
        Some(sep) if &line[..sep] == expected && !line[sep + 1..].contains(&b'\t') => {
            Ok(&line[sep + 1..])
        }
        _ => Err(format!("checkpoint_field_invalid:{}", String::from_utf8_lossy(expected))),
    }
}

fn parse_checkpoint_payload(payload: &[u8]) -> Result<TaskEvent, String> {
    const FIELDS: [&[u8]; 22] = [
        b"sequence", b"timestamp", b"kind", b"event_request_id", b"state", b"task_id",
        b"command_request_id", b"map_id", b"map_content_epoch", b"route_id", b"route_revision",
        b"point_index", b"point_count", b"loop_index", b"retry_count", b"action",
        b"action_request_id", b"evidence_id", b"phase_started_at", b"stable_since", b"deadline",
        b"reason",
    ];

    if !payload.starts_with(CHECKPOINT_HEADER) {
        return Err("checkpoint_header_invalid".to_string());
    }
    let mut begin = CHECKPOINT_HEADER.len();
    let legacy = payload[begin..]
        .windows(b"\nrun_id\t".len())
        .any(|w| w == b"\nrun_id\t");

    let mut v: [&[u8]; 22] = [b""; 22];
    for (i, &expected) in FIELDS.iter().enumerate() {
        // Legacy checkpoints include run_id before command_request_id and point_id before action.
        if legacy && i == 6 {
            let _ = read_checkpoint_field(payload, &mut begin, b"run_id")?;
        } else if legacy && i == 15 {
            let _ = read_checkpoint_field(payload, &mut begin, b"point_id")?;
        }
        v[i] = read_checkpoint_field(payload, &mut begin, expected)?;
    }
    if begin != payload.len() {
        return Err("checkpoint_extra_fields".to_string());
    }

    let val_err = || "checkpoint_value_invalid".to_string();
    let parsed = TaskEvent {
        sequence: parse_int_strict(v[0], false).ok_or_else(val_err)?,
        timestamp_s: parse_f64_strict(v[1]).ok_or_else(val_err)?,
        kind: parse_int_strict(v[2], true).ok_or_else(val_err)?,
        request_id: hex_decode(v[3]).ok_or_else(val_err)?,
        status: RunStatus {
            state: parse_int_strict(v[4], true).ok_or_else(val_err)?,
            task_id: hex_decode(v[5]).ok_or_else(val_err)?,
            request_id: hex_decode(v[6]).ok_or_else(val_err)?,
            map_id: hex_decode(v[7]).ok_or_else(val_err)?,
            map_content_epoch: parse_int_strict(v[8], true).ok_or_else(val_err)?,
            route_id: hex_decode(v[9]).ok_or_else(val_err)?,
            route_revision: parse_int_strict(v[10], false).ok_or_else(val_err)?,
            point_index: parse_int_strict(v[11], false).ok_or_else(val_err)?,
            point_count: parse_int_strict(v[12], false).ok_or_else(val_err)?,
            loop_index: parse_int_strict(v[13], false).ok_or_else(val_err)?,
            retry_count: parse_int_strict(v[14], false).ok_or_else(val_err)?,
            action: hex_decode(v[15]).ok_or_else(val_err)?,
            action_request_id: hex_decode(v[16]).ok_or_else(val_err)?,
            evidence_id: hex_decode(v[17]).ok_or_else(val_err)?,
            phase_started_at_s: parse_f64_strict(v[18]).ok_or_else(val_err)?,
            stable_since_s: parse_f64_strict(v[19]).ok_or_else(val_err)?,
            deadline_s: parse_f64_strict(v[20]).ok_or_else(val_err)?,
            reason: hex_decode(v[21]).ok_or_else(val_err)?,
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
    if bytes.is_empty() {
        return Vec::new();
    }
    bytes.strip_suffix(b"\n").unwrap_or(bytes).split(|&b| b == b'\n').collect()
}

fn parse_route_number<T: std::str::FromStr>(bytes: &[u8]) -> Option<T> {
    std::str::from_utf8(bytes).ok()?.parse().ok()
}

macro_rules! tsv_row {
    ($out:expr, $tag:expr $(, $field:expr)* $(,)?) => {{
        $out.extend_from_slice($tag);
        $(
            $out.push(b'\t');
            $out.extend_from_slice($field.as_ref());
        )*
        $out.push(b'\n');
    }};
}

fn serialize_route_file(route: &Route) -> Vec<u8> {
    let mut out = Vec::with_capacity(256 + route.points.len() * 96);
    out.extend_from_slice(ROUTE_HEADER);
    out.push(b'\n');
    let loop_mode = normalize_loop_mode(&route.loop_mode).unwrap_or(b"once");
    tsv_row!(
        out,
        b"R",
        &route.id,
        &route.name,
        &route.map_id,
        route.map_content_epoch.to_string(),
        route.revision.to_string(),
        route.loop_count.to_string(),
        FailurePolicy::name_from_i32(route.failure_policy),
        route.max_retries.to_string(),
        route.loop_interval_s.to_string(),
        loop_mode,
        route.default_speed_mps.to_string(),
    );
    let bit = |flag: bool| if flag { b"1" } else { b"0" };
    for p in &route.points {
        tsv_row!(
            out,
            b"P",
            &p.id,
            &p.frame_id,
            p.x_m.to_string(),
            p.y_m.to_string(),
            p.z_m.to_string(),
            bit(p.has_yaw),
            p.yaw_rad.to_string(),
            p.position_tolerance_m.to_string(),
            p.yaw_tolerance_rad.to_string(),
            p.dwell_s.to_string(),
            bit(p.enabled),
            &p.action,
            bit(p.pass_through),
        );
    }
    out
}

fn parse_route_file(bytes: &[u8], expected_map_id: &[u8], expected_route_id: &[u8]) -> Option<Route> {
    let lines = split_lines_lf(bytes);
    if lines.len() < 2 || lines[0] != ROUTE_HEADER {
        return None;
    }
    let rf: Vec<&[u8]> = lines[1].split(|&b| b == b'\t').collect();
    if !(9..=12).contains(&rf.len()) || rf[0] != b"R" {
        return None;
    }
    let mut route = Route {
        id: rf[1].to_vec(),
        name: rf[2].to_vec(),
        map_id: rf[3].to_vec(),
        map_content_epoch: parse_route_number(rf[4])?,
        revision: parse_route_number(rf[5])?,
        loop_count: parse_route_number(rf[6])?,
        failure_policy: FailurePolicy::parse_name(rf[7]) as i32,
        max_retries: parse_route_number(rf[8])?,
        loop_interval_s: if rf.len() >= 10 { parse_route_number(rf[9])? } else { 0.0 },
        loop_mode: if rf.len() >= 11 {
            normalize_loop_mode(rf[10])?.to_vec()
        } else {
            b"once".to_vec()
        },
        default_speed_mps: if rf.len() >= 12 { parse_route_number(rf[11])? } else { 0.0 },
        points: Vec::with_capacity(lines.len().saturating_sub(2)),
    };

    for &line in &lines[2..] {
        let f: Vec<&[u8]> = line.split(|&b| b == b'\t').collect();
        if (f.len() != 13 && f.len() != 14) || f[0] != b"P" {
            return None;
        }
        route.points.push(Point {
            id: f[1].to_vec(),
            frame_id: f[2].to_vec(),
            x_m: parse_route_number(f[3])?,
            y_m: parse_route_number(f[4])?,
            z_m: parse_route_number(f[5])?,
            has_yaw: parse_route_number::<i32>(f[6])? != 0,
            yaw_rad: parse_route_number(f[7])?,
            position_tolerance_m: parse_route_number(f[8])?,
            yaw_tolerance_rad: parse_route_number(f[9])?,
            dwell_s: parse_route_number(f[10])?,
            enabled: parse_route_number::<i32>(f[11])? != 0,
            action: f[12].to_vec(),
            pass_through: f.len() == 14 && parse_route_number::<i32>(f[13])? != 0,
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
        Self { data_dir: std::path::absolute(&data_dir).unwrap_or(data_dir) }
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
        self.route_directory(map_id).join(format!("{route_id}.ltroute"))
    }

    pub fn put(&self, route: &Route) -> StoreResult {
        let validation = validate_route(route);
        if !validation.ok {
            return StoreResult::err(validation.reason);
        }
        if !safe_field(&route.name) {
            return StoreResult::err("invalid_route_name");
        }
        if route.points.iter().any(|p| !safe_field(&p.action)) {
            return StoreResult::err("invalid_point_action");
        }
        // Safe IDs are pure ASCII.
        let map_id_str = std::str::from_utf8(&route.map_id).unwrap_or("");
        let route_id_str = std::str::from_utf8(&route.id).unwrap_or("");
        let directory = self.route_directory(map_id_str);
        let target = self.route_path(map_id_str, route_id_str);
        if let Err(err) = ensure_dir(&directory, "route") {
            return err;
        }
        let Ok(_lock) = RouteFileLock::acquire(&lock_path(&target)) else {
            return StoreResult::err("route_lock_failed");
        };

        match self.get(&route.map_id, &route.id) {
            None if route.revision != 1 => {
                return StoreResult::err("new_route_revision_must_be_one");
            }
            Some(prev)
                if route.revision != prev.revision.saturating_add(1)
                    || prev.revision == u64::MAX =>
            {
                return StoreResult::err("route_revision_must_increment_by_one");
            }
            _ => {}
        }

        write_atomic_bytes(&target, &serialize_route_file(route), "route")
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
            return StoreResult::err("invalid_route_identifier");
        }
        let path = self.route_path(
            std::str::from_utf8(map_id).unwrap_or(""),
            std::str::from_utf8(route_id).unwrap_or(""),
        );
        if !path.parent().and_then(|p| p.try_exists().ok()).unwrap_or(false) {
            return StoreResult::err("route_not_found");
        }
        let Ok(_lock) = RouteFileLock::acquire(&lock_path(&path)) else {
            return StoreResult::err("route_lock_failed");
        };
        if !path.exists() {
            return StoreResult::err("route_not_found");
        }
        match fs::remove_file(&path) {
            Ok(()) => StoreResult::ok("route_deleted"),
            Err(err) => StoreResult::err(format!("route_delete_failed:{err}")),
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
        let Ok(entries) = fs::read_dir(self.route_directory(map_id_str)) else {
            return routes;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if !entry.file_type().is_ok_and(|ft| ft.is_file())
                || path.extension().and_then(|e| e.to_str()) != Some("ltroute")
            {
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
        match fs::read(self.data_dir.join("run_status.json")) {
            Ok(bytes) if !bytes.is_empty() => bytes,
            _ => run_status_to_json(&RunStatus::default()),
        }
    }

    pub fn write_run_status(&self, status: &RunStatus) -> StoreResult {
        let target = self.data_dir.join("run_status.json");
        if let Some(dir) = target.parent() {
            if let Err(err) = ensure_dir(dir, "status") {
                return err;
            }
        }
        write_atomic_bytes(&target, &run_status_to_json(status), "status")
    }

    pub fn quarantine_corrupt_checkpoint(&self) -> bool {
        let path = self.task_event_checkpoint_path();
        fs::rename(&path, path_with_suffix(&path, &format!(".corrupt.{}", now_nanos()))).is_ok()
    }

    pub fn put_task_event_checkpoint(&self, event: &TaskEvent) -> StoreResult {
        let validation = validate_task_event(event);
        if !validation.ok {
            return StoreResult::err(format!("checkpoint_invalid:{}", validation.reason));
        }
        let target = self.task_event_checkpoint_path();
        if let Some(dir) = target.parent() {
            if let Err(err) = ensure_dir(dir, "checkpoint") {
                return err;
            }
        }

        let existing = self.load_task_event_checkpoint();
        match (existing.state, existing.event) {
            (CheckpointLoadState::Corrupt, _) => {
                return StoreResult::err(format!("checkpoint_existing_corrupt:{}", existing.reason));
            }
            (CheckpointLoadState::IoError, _) => {
                return StoreResult::err(format!(
                    "checkpoint_existing_io_error:{}",
                    existing.reason
                ));
            }
            (CheckpointLoadState::NotFound, _) if event.sequence != 1 => {
                return StoreResult::err("checkpoint_first_sequence_must_be_one");
            }
            (CheckpointLoadState::Loaded, Some(current)) => {
                if event.sequence < current.sequence {
                    return StoreResult::err("checkpoint_sequence_regression");
                }
                if event.sequence == current.sequence {
                    return if serialize_checkpoint_payload(event)
                        == serialize_checkpoint_payload(&current)
                    {
                        StoreResult::ok("checkpoint_unchanged")
                    } else {
                        StoreResult::err("checkpoint_sequence_conflict")
                    };
                }
                if current.sequence == u64::MAX || event.sequence != current.sequence + 1 {
                    return StoreResult::err("checkpoint_sequence_gap");
                }
            }
            _ => {}
        }

        write_atomic_bytes(&target, &serialize_checkpoint_payload(event), "checkpoint")
    }

    pub fn load_task_event_checkpoint(&self) -> CheckpointLoadResult {
        let path = self.task_event_checkpoint_path();
        let meta = match fs::metadata(&path) {
            Ok(m) => m,
            Err(err) if err.kind() == io::ErrorKind::NotFound => {
                return CheckpointLoadResult::err(
                    CheckpointLoadState::NotFound,
                    "checkpoint_not_found",
                );
            }
            Err(err) => {
                return CheckpointLoadResult::err(
                    CheckpointLoadState::IoError,
                    format!("checkpoint_stat_failed:{err}"),
                );
            }
        };
        if meta.len() == 0 || meta.len() > MAX_CHECKPOINT_BYTES {
            return CheckpointLoadResult::err(
                CheckpointLoadState::Corrupt,
                "checkpoint_size_invalid",
            );
        }
        let Ok(serialized) = fs::read(&path) else {
            return CheckpointLoadResult::err(
                CheckpointLoadState::IoError,
                "checkpoint_read_failed",
            );
        };
        match parse_checkpoint_payload(&serialized) {
            Ok(event) => CheckpointLoadResult {
                state: CheckpointLoadState::Loaded,
                event: Some(event),
                reason: "checkpoint_loaded".to_string(),
            },
            Err(reason) => CheckpointLoadResult::err(CheckpointLoadState::Corrupt, reason),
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

struct JsonWriter {
    buf: Vec<u8>,
    need_comma: bool,
}

impl JsonWriter {
    fn new(cap: usize) -> Self {
        let mut buf = Vec::with_capacity(cap);
        buf.push(b'{');
        Self { buf, need_comma: false }
    }

    fn key(&mut self, name: &str) {
        if self.need_comma {
            self.buf.push(b',');
        }
        self.need_comma = true;
        self.buf.push(b'"');
        self.buf.extend_from_slice(name.as_bytes());
        self.buf.extend_from_slice(b"\":");
    }

    fn str(&mut self, name: &str, value: &[u8]) {
        self.key(name);
        push_escaped_json_string(&mut self.buf, value);
    }

    fn num(&mut self, name: &str, value: impl Display) {
        self.key(name);
        let _ = write!(&mut self.buf, "{value}");
    }

    fn opt_f64(&mut self, name: &str, value: Option<f64>) {
        self.key(name);
        if let Some(v) = value {
            let _ = write!(&mut self.buf, "{v}");
        } else {
            self.buf.extend_from_slice(b"null");
        }
    }

    fn bool(&mut self, name: &str, value: bool) {
        self.key(name);
        self.buf.extend_from_slice(if value { b"true" } else { b"false" });
    }

    fn array<T>(&mut self, name: &str, items: &[T], mut f: impl FnMut(&mut Self, &T)) {
        self.key(name);
        self.buf.push(b'[');
        for (i, item) in items.iter().enumerate() {
            if i > 0 {
                self.buf.push(b',');
            }
            self.buf.push(b'{');
            self.need_comma = false;
            f(self, item);
            self.buf.push(b'}');
        }
        self.buf.push(b']');
        self.need_comma = true;
    }

    fn finish(mut self) -> Vec<u8> {
        self.buf.push(b'}');
        self.buf
    }
}

fn write_status_core_fields(w: &mut JsonWriter, status: &RunStatus, request_id: &[u8]) {
    w.str("task_id", &status.task_id);
    w.str("request_id", request_id);
    w.str("map_id", &status.map_id);
    w.num("map_content_epoch", status.map_content_epoch);
    w.str("route_id", &status.route_id);
    w.num("route_revision", status.route_revision);
    w.str("state", RunState::name_from_i32(status.state).as_bytes());
    w.num("state_code", status.state);
    w.num("point_index", status.point_index);
    w.num("point_count", status.point_count);
    w.num("loop_index", status.loop_index);
    w.num("retry_count", status.retry_count);
    w.str("action", &status.action);
    w.str("action_request_id", &status.action_request_id);
    w.str("evidence_id", &status.evidence_id);
}

pub fn route_to_json(route: &Route) -> Vec<u8> {
    let mut w = JsonWriter::new(256 + route.points.len() * 160);
    w.str("schema_version", b"nav.inspection.route.v1");
    w.str("id", &route.id);
    w.str("name", &route.name);
    w.str("map_id", &route.map_id);
    w.num("map_content_epoch", route.map_content_epoch);
    w.num("revision", route.revision);
    w.str("loop_mode", normalize_loop_mode(&route.loop_mode).unwrap_or(b"once"));
    w.num("loop_count", route.loop_count);
    w.num("loop_interval_s", route.loop_interval_s);
    w.opt_f64(
        "default_speed_mps",
        (route.default_speed_mps.is_finite() && route.default_speed_mps > 0.0)
            .then_some(route.default_speed_mps),
    );
    w.str("failure_policy", FailurePolicy::name_from_i32(route.failure_policy).as_bytes());
    w.num("max_retries", route.max_retries);
    w.array("points", &route.points, |w, p| {
        w.str("id", &p.id);
        w.str("frame_id", &p.frame_id);
        w.num("x", p.x_m);
        w.num("y", p.y_m);
        w.num("z", p.z_m);
        w.opt_f64("yaw", p.has_yaw.then_some(p.yaw_rad));
        w.num("position_tolerance_m", p.position_tolerance_m);
        w.num("yaw_tolerance_rad", p.yaw_tolerance_rad);
        w.num("dwell_s", p.dwell_s);
        w.str("action", &p.action);
        w.bool("enabled", p.enabled);
        w.bool("pass_through", p.pass_through);
    });
    w.finish()
}

pub fn route_list_to_json(routes: &[RouteSummary]) -> Vec<u8> {
    let mut w = JsonWriter::new(96 + routes.len() * 128);
    w.str("schema_version", b"nav.inspection.route-list.v1");
    w.array("routes", routes, |w, r| {
        w.str("id", &r.id);
        w.str("name", &r.name);
        w.str("map_id", &r.map_id);
        w.num("map_content_epoch", r.map_content_epoch);
        w.num("revision", r.revision);
        w.num("point_count", r.point_count);
    });
    w.finish()
}

pub fn run_status_to_json(status: &RunStatus) -> Vec<u8> {
    let mut w = JsonWriter::new(384);
    w.str("schema_version", b"nav.inspection.status.v1");
    write_status_core_fields(&mut w, status, &status.request_id);
    w.num("phase_started_at", status.phase_started_at_s);
    w.num("stable_since", status.stable_since_s);
    w.num("deadline", status.deadline_s);
    w.str("reason", &status.reason);
    w.finish()
}

pub fn task_event_to_json(event: &TaskEvent) -> Vec<u8> {
    let mut w = JsonWriter::new(384);
    w.str("schema_version", b"nav.inspection.task-event.v1");
    w.num("sequence", event.sequence);
    w.num("timestamp", event.timestamp_s);
    w.str("kind", TaskEventKind::name_from_i32(event.kind).as_bytes());
    write_status_core_fields(&mut w, &event.status, &event.request_id);
    w.str("reason", &event.status.reason);
    w.finish()
}
