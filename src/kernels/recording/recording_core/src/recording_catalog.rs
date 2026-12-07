//! Recording session manifest validation and bounded catalog inspection.

use std::fs::{self, File, OpenOptions, TryLockError};
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use crate::path_util::{
    lexically_normal, make_absolute, replace_file_durable, weakly_canonical, RecError, RecResult,
};
use crate::platform::{disk_space, open_shared_read, DiskSpace};

const MAX_MANIFEST_BYTES: u64 = 4 * 1024 * 1024;
pub const MANAGER_LOCK_FILE: &str = ".manager.lock";

pub fn host_boot_id() -> String {
    #[cfg(target_os = "linux")]
    {
        fs::read_to_string("/proc/sys/kernel/random/boot_id")
            .map(|s| s.trim().to_owned())
            .unwrap_or_default()
    }
    #[cfg(not(target_os = "linux"))]
    {
        String::new()
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecordingManifestSnapshot {
    pub session_directory: PathBuf,
    pub manifest_json: String,
    pub session_id: String,
    pub state: String,
    pub manager_process_id: i64,
    pub manager_boot_id: String,
    pub modified_unix_secs: i64,
    pub modified_subsec_nanos: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecordingCatalogSnapshot {
    pub root: PathBuf,
    pub sessions: Vec<RecordingManifestSnapshot>,
    pub selected: Option<RecordingManifestSnapshot>,
    pub selected_size_bytes: u64,
    pub selected_size_truncated: bool,
    pub disk_free_bytes: u64,
    pub disk_total_bytes: u64,
}

pub fn recording_state_is_active(state: &str) -> bool {
    matches!(state, "preparing" | "recording" | "stopping")
}

pub fn recording_state_is_terminal(state: &str) -> bool {
    matches!(state, "completed" | "failed")
}

fn invalid_manifest<T>(path: &Path, reason: impl AsRef<str>) -> RecResult<T> {
    Err(RecError::catalog(
        "recording_manifest_invalid",
        format!(
            "invalid recording manifest {}: {}",
            path.display(),
            reason.as_ref()
        ),
    ))
}

fn is_ws(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\r' | b'\n')
}

fn json_field_value(json: &str, field: &str, path: &Path) -> RecResult<usize> {
    let bytes = json.as_bytes();
    let mut found: Option<usize> = None;
    let mut depth: usize = 0;
    let mut expect_key = false;
    let mut index = 0usize;

    while index < bytes.len() {
        let value = bytes[index];
        if value == b'"' {
            let mut token = Vec::new();
            let mut escaped = false;
            let mut cursor = index + 1;
            while cursor < bytes.len() {
                let ch = bytes[cursor];
                if escaped {
                    token.push(ch);
                    escaped = false;
                } else if ch == b'\\' {
                    escaped = true;
                } else if ch == b'"' {
                    break;
                } else {
                    token.push(ch);
                }
                cursor += 1;
            }
            if cursor == bytes.len() {
                return invalid_manifest(path, "unterminated JSON string");
            }
            if depth == 1 && expect_key {
                let mut colon = cursor + 1;
                while colon < bytes.len() && is_ws(bytes[colon]) {
                    colon += 1;
                }
                if colon == bytes.len() || bytes[colon] != b':' {
                    return invalid_manifest(path, "top-level key has no value");
                }
                let mut position = colon + 1;
                while position < bytes.len() && is_ws(bytes[position]) {
                    position += 1;
                }
                if token.as_slice() == field.as_bytes() {
                    if found.is_some() {
                        return invalid_manifest(
                            path,
                            format!("top-level field is duplicated: {field}"),
                        );
                    }
                    found = Some(position);
                }
                expect_key = false;
            }
            index = cursor + 1;
            continue;
        }
        if value == b'{' || value == b'[' {
            depth += 1;
            if depth == 1 && value == b'{' {
                expect_key = true;
            }
        } else if value == b'}' || value == b']' {
            if depth == 0 {
                return invalid_manifest(path, "JSON nesting is malformed");
            }
            depth -= 1;
        } else if value == b',' && depth == 1 {
            expect_key = true;
        }
        index += 1;
    }

    if depth != 0 {
        return invalid_manifest(path, "JSON nesting is incomplete");
    }
    match found {
        Some(pos) => Ok(pos),
        None => invalid_manifest(path, format!("top-level field is missing: {field}")),
    }
}

fn json_string_field(json: &str, field: &str, path: &Path) -> RecResult<String> {
    let position = json_field_value(json, field, path)?;
    let bytes = json.as_bytes();
    if position >= bytes.len() || bytes[position] != b'"' {
        return invalid_manifest(path, format!("field is not a string: {field}"));
    }
    let mut result = Vec::new();
    let mut escaped = false;
    for &value in &bytes[position + 1..] {
        if escaped {
            match value {
                b'"' | b'\\' | b'/' => result.push(value),
                b'b' => result.push(0x08),
                b'f' => result.push(0x0C),
                b'n' => result.push(b'\n'),
                b'r' => result.push(b'\r'),
                b't' => result.push(b'\t'),
                _ => {
                    return invalid_manifest(
                        path,
                        format!("unsupported string escape in field: {field}"),
                    );
                }
            }
            escaped = false;
            continue;
        }
        if value == b'\\' {
            escaped = true;
            continue;
        }
        if value == b'"' {
            return String::from_utf8(result)
                .map_err(|_| RecError::catalog("recording_manifest_invalid", "invalid UTF-8"));
        }
        if value < 0x20 {
            return invalid_manifest(path, format!("control character in field: {field}"));
        }
        result.push(value);
    }
    invalid_manifest(path, format!("unterminated string field: {field}"))
}

fn json_integer_field(json: &str, field: &str, path: &Path) -> RecResult<i64> {
    let position = json_field_value(json, field, path)?;
    let bytes = json.as_bytes();
    let mut cursor = position;
    if cursor < bytes.len() && bytes[cursor] == b'-' {
        cursor += 1;
    }
    let digits_start = cursor;
    while cursor < bytes.len() && bytes[cursor].is_ascii_digit() {
        cursor += 1;
    }
    if cursor == digits_start {
        return invalid_manifest(path, format!("field is not an integer: {field}"));
    }
    let slice = &json[position..cursor];
    let value: i64 = match slice.parse() {
        Ok(v) => v,
        Err(_) => return invalid_manifest(path, format!("field is not an integer: {field}")),
    };
    while cursor < bytes.len() && is_ws(bytes[cursor]) {
        cursor += 1;
    }
    if cursor == bytes.len() || (bytes[cursor] != b',' && bytes[cursor] != b'}') {
        return invalid_manifest(path, format!("integer field is malformed: {field}"));
    }
    Ok(value)
}

fn normalized_path(input: &Path, error_path: &Path) -> RecResult<PathBuf> {
    weakly_canonical(input)
        .map_err(|_| invalid_manifest::<()>(error_path, "cannot normalize session directory").unwrap_err())
}

fn system_time_to_unix(t: SystemTime) -> (i64, u32) {
    match t.duration_since(UNIX_EPOCH) {
        Ok(dur) => (dur.as_secs() as i64, dur.subsec_nanos()),
        Err(err) => {
            let dur = err.duration();
            if dur.subsec_nanos() == 0 {
                (-(dur.as_secs() as i64), 0)
            } else {
                (-(dur.as_secs() as i64) - 1, 1_000_000_000 - dur.subsec_nanos())
            }
        }
    }
}

fn directory_size(root: &Path, maximum_files: usize) -> (u64, bool) {
    let mut total: u64 = 0;
    let mut files: usize = 0;
    let mut stack = vec![root.to_path_buf()];

    while let Some(dir) = stack.pop() {
        let entries = match fs::read_dir(&dir) {
            Ok(iter) => iter,
            Err(e) if e.kind() == io::ErrorKind::PermissionDenied => continue,
            Err(_) => return (total, true),
        };
        for entry_res in entries {
            let entry = match entry_res {
                Ok(e) => e,
                Err(_) => return (total, true),
            };
            let meta = match fs::symlink_metadata(entry.path()) {
                Ok(m) => m,
                Err(_) => return (total, true),
            };
            let ft = meta.file_type();
            if ft.is_symlink() {
                continue;
            }
            if ft.is_dir() {
                stack.push(entry.path());
                continue;
            }
            if !ft.is_file() {
                continue;
            }
            files += 1;
            if files > maximum_files {
                return (total, true);
            }
            let size = meta.len();
            match total.checked_add(size) {
                Some(sum) => total = sum,
                None => return (total, true),
            }
        }
    }
    (total, false)
}

fn existing_storage_path(mut path: PathBuf) -> PathBuf {
    while !path.as_os_str().is_empty() && !path.exists() {
        match path.parent() {
            Some(parent) if parent != path.as_path() => path = parent.to_path_buf(),
            _ => break,
        }
    }
    if path.as_os_str().is_empty() {
        PathBuf::from(".")
    } else {
        path
    }
}

pub fn read_recording_manifest(session_directory: &Path) -> RecResult<RecordingManifestSnapshot> {
    let path = session_directory.join("session.json");
    let meta = match fs::symlink_metadata(&path) {
        Ok(m) => m,
        Err(_) => return invalid_manifest(&path, "file is missing, unsafe, or not regular"),
    };
    if !meta.file_type().is_file() || meta.file_type().is_symlink() {
        return invalid_manifest(&path, "file is missing, unsafe, or not regular");
    }
    let size = meta.len();
    if size == 0 || size > MAX_MANIFEST_BYTES {
        return invalid_manifest(&path, "file size is outside the accepted range");
    }

    let normalized_session = normalized_path(session_directory, &path)?;
    let mut file = match open_shared_read(&path) {
        Ok(f) => f,
        Err(_) => return invalid_manifest(&path, "file cannot be opened"),
    };
    let mut raw = Vec::new();
    let mut limited = (&mut file).take(MAX_MANIFEST_BYTES + 1);
    if limited.read_to_end(&mut raw).is_err() || (raw.len() as u64) > MAX_MANIFEST_BYTES {
        return invalid_manifest(&path, "file cannot be read within the accepted size");
    }
    let manifest_json = match String::from_utf8(raw) {
        Ok(s) => s,
        Err(_) => return invalid_manifest(&path, "manifest is not valid UTF-8"),
    };

    if json_integer_field(&manifest_json, "version", &path)? != 1 {
        return invalid_manifest(&path, "unsupported manifest version");
    }
    let session_id = json_string_field(&manifest_json, "session_id", &path)?;
    let state = json_string_field(&manifest_json, "state", &path)?;
    let manager_process_id = json_integer_field(&manifest_json, "manager_pid", &path)?;

    if session_id.is_empty()
        || (!recording_state_is_active(&state) && !recording_state_is_terminal(&state))
        || manager_process_id <= 1
        || manager_process_id > (i32::MAX as i64)
    {
        return invalid_manifest(&path, "identity or state is invalid");
    }

    let declared = json_string_field(&manifest_json, "session_directory", &path)?;
    if declared.is_empty() || normalized_path(Path::new(&declared), &path)? != normalized_session {
        return invalid_manifest(
            &path,
            "session_directory does not match its catalog entry",
        );
    }

    let manager_boot_id = json_string_field(&manifest_json, "manager_boot_id", &path)
        .unwrap_or_default();

    let modified = match fs::metadata(&path).and_then(|m| m.modified()) {
        Ok(t) => t,
        Err(_) => return invalid_manifest(&path, "modification time cannot be read"),
    };
    let (modified_unix_secs, modified_subsec_nanos) = system_time_to_unix(modified);

    let mut snap = RecordingManifestSnapshot {
        session_directory: normalized_session,
        manifest_json,
        session_id,
        state,
        manager_process_id,
        manager_boot_id,
        modified_unix_secs,
        modified_subsec_nanos,
    };
    converge_orphaned_manifest(&mut snap);
    Ok(snap)
}

fn session_manager_lock_held(session_dir: &Path) -> bool {
    let lock_path = session_dir.join(MANAGER_LOCK_FILE);
    let Ok(meta) = fs::symlink_metadata(&lock_path) else {
        return false;
    };
    if !meta.file_type().is_file() {
        return true;
    }
    let Ok(file) = OpenOptions::new().read(true).write(true).open(&lock_path) else {
        return true;
    };
    match file.try_lock() {
        Ok(()) => {
            drop(file);
            false
        }
        Err(TryLockError::WouldBlock) => true,
        Err(_) => true,
    }
}

fn try_acquire_orphan_lock(session_dir: &Path, manager_boot_id: &str) -> Option<Option<File>> {
    let lock_path = session_dir.join(MANAGER_LOCK_FILE);
    if let Ok(meta) = fs::symlink_metadata(&lock_path) {
        if meta.file_type().is_file() {
            if let Ok(file) = OpenOptions::new().read(true).write(true).open(&lock_path) {
                return match file.try_lock() {
                    Ok(()) => Some(Some(file)),
                    Err(TryLockError::WouldBlock) | Err(_) => None,
                };
            }
        }
    }
    if !manager_boot_id.is_empty() {
        let cur_boot = host_boot_id();
        if !cur_boot.is_empty() && cur_boot != manager_boot_id {
            return Some(None);
        }
    }
    None
}

pub fn session_manager_orphaned(session_dir: &Path, manager_boot_id: &str) -> bool {
    try_acquire_orphan_lock(session_dir, manager_boot_id).is_some()
}

fn converge_orphaned_manifest(snap: &mut RecordingManifestSnapshot) -> bool {
    if !recording_state_is_active(&snap.state) {
        return false;
    }
    let Some(lock_guard) = try_acquire_orphan_lock(&snap.session_directory, &snap.manager_boot_id)
    else {
        return false;
    };
    let old_state_kv = format!("\"state\":\"{}\"", snap.state);
    if !snap.manifest_json.contains(&old_state_kv) {
        return false;
    }
    let mut updated = snap.manifest_json.replacen(&old_state_kv, "\"state\":\"failed\"", 1);
    if updated.contains("\"error\":null") {
        updated = updated.replacen(
            "\"error\":null",
            "\"error\":\"manager_terminated_unexpectedly\"",
            1,
        );
    }
    let final_path = snap.session_directory.join("session.json");
    let unique_ns = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let tmp_path = snap.session_directory.join(format!(
        "session.json.recover.{}.{}.tmp",
        std::process::id(),
        unique_ns
    ));
    let mut converged_on_disk = false;
    if let Ok(mut f) = File::create(&tmp_path) {
        let wrote = f.write_all(updated.as_bytes()).is_ok()
            && f.flush().is_ok()
            && f.sync_data().is_ok();
        drop(f);
        if wrote && replace_file_durable(&tmp_path, &final_path).is_ok() {
            converged_on_disk = true;
        } else {
            let _ = fs::remove_file(&tmp_path);
        }
    }
    drop(lock_guard);
    if converged_on_disk {
        let _ = fs::remove_file(snap.session_directory.join(MANAGER_LOCK_FILE));
    }
    snap.state = "failed".to_owned();
    snap.manifest_json = updated;
    true
}

pub fn inspect_recording_catalog_with_space<F>(
    input_root: &Path,
    maximum_sessions: usize,
    maximum_files: usize,
    query_space: F,
) -> RecResult<RecordingCatalogSnapshot>
where
    F: Fn(&Path) -> Option<DiskSpace>,
{
    let root = make_absolute(input_root)
        .map(|p| lexically_normal(&p))
        .unwrap_or_else(|_| lexically_normal(input_root));

    let mut root_is_dir = false;
    match fs::symlink_metadata(&root) {
        Ok(meta) => {
            if meta.file_type().is_symlink() || !meta.file_type().is_dir() {
                return Err(RecError::catalog(
                    "recording_catalog_unsafe",
                    format!("recording root is not a safe directory: {}", root.display()),
                ));
            }
            root_is_dir = true;
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(_) => {
            return Err(RecError::catalog(
                "recording_catalog_unreadable",
                format!("recording root cannot be inspected: {}", root.display()),
            ));
        }
    }

    let mut sessions = Vec::new();
    if root_is_dir {
        let iter = fs::read_dir(&root).map_err(|e| {
            RecError::catalog(
                "recording_catalog_unreadable",
                format!("recording catalog traversal failed: {e}"),
            )
        })?;
        let mut entries: usize = 0;
        for entry_res in iter {
            entries += 1;
            if entries > maximum_sessions {
                return Err(RecError::catalog(
                    "recording_catalog_too_large",
                    "recording catalog exceeds its hard session limit",
                ));
            }
            let entry = entry_res.map_err(|e| {
                RecError::catalog(
                    "recording_catalog_unreadable",
                    format!("recording catalog traversal failed: {e}"),
                )
            })?;
            let entry_path = entry.path();
            let meta = fs::symlink_metadata(&entry_path).map_err(|e| {
                RecError::catalog(
                    "recording_catalog_unreadable",
                    format!("recording catalog traversal failed: {e}"),
                )
            })?;
            if meta.file_type().is_symlink() {
                return Err(RecError::catalog(
                    "recording_catalog_unsafe",
                    format!(
                        "recording catalog contains a symbolic link: {}",
                        entry_path.display()
                    ),
                ));
            }
            if !meta.file_type().is_dir() {
                continue;
            }
            let manifest_path = entry_path.join("session.json");
            match fs::symlink_metadata(&manifest_path) {
                Ok(_) => match read_recording_manifest(&entry_path) {
                    Ok(snap) => sessions.push(snap),
                    Err(e) if e.catalog_code() == Some("recording_manifest_invalid") => {
                        if session_manager_lock_held(&entry_path) {
                            return Err(e);
                        }
                        eprintln!(
                            "recording_catalog: skipping corrupt manifest {}: {}",
                            manifest_path.display(),
                            e.message()
                        );
                    }
                    Err(e) => return Err(e),
                },
                Err(e) if e.kind() == io::ErrorKind::NotFound => continue,
                Err(e) => {
                    return Err(RecError::catalog(
                        "recording_catalog_unreadable",
                        format!("recording catalog traversal failed: {e}"),
                    ));
                }
            }
        }
    }

    sessions.sort_by(|a, b| {
        (b.modified_unix_secs, b.modified_subsec_nanos)
            .cmp(&(a.modified_unix_secs, a.modified_subsec_nanos))
    });

    let active_indices: Vec<usize> = sessions
        .iter()
        .enumerate()
        .filter(|(_, s)| recording_state_is_active(&s.state))
        .map(|(i, _)| i)
        .collect();
    if active_indices.len() > 1 {
        return Err(RecError::catalog(
            "multiple_recordings_active",
            "recording catalog contains more than one active session",
        ));
    }

    let selected = if let Some(&idx) = active_indices.first() {
        Some(sessions[idx].clone())
    } else {
        sessions.first().cloned()
    };

    let (selected_size_bytes, selected_size_truncated) = if let Some(ref sel) = selected {
        directory_size(&sel.session_directory, maximum_files)
    } else {
        (0, false)
    };

    let storage = existing_storage_path(root.clone());
    let space = query_space(&storage).unwrap_or_default();

    Ok(RecordingCatalogSnapshot {
        root,
        sessions,
        selected,
        selected_size_bytes,
        selected_size_truncated,
        disk_free_bytes: space.available_bytes,
        disk_total_bytes: space.total_bytes,
    })
}

pub fn inspect_recording_catalog(
    input_root: &Path,
    maximum_sessions: usize,
    maximum_files: usize,
) -> RecResult<RecordingCatalogSnapshot> {
    inspect_recording_catalog_with_space(input_root, maximum_sessions, maximum_files, |p| {
        disk_space(p).ok()
    })
}
