//! Saved-map bundle resolution, artifact integrity checks, manifest parsing,
//! path containment checks, and JSON string escaping.
//!
//! Matches `src/localization/map_optimization/map.cpp` and `graph.cpp`.
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

use std::ffi::OsStr;
use std::fs::{self, File};
use std::io::{BufRead, BufReader};
use std::path::{Component, Path, PathBuf};

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MapArtifacts {
    pub map_dir: PathBuf,
    pub map_pcd: PathBuf,
    pub poses_txt: PathBuf,
    pub patches_dir: PathBuf,
    pub patch_bundle_manifest: PathBuf,
    pub output_dir: PathBuf,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MapResult {
    pub ok: bool,
    pub code: String,
    pub message: String,
    pub patch_count: usize,
    pub pose_count: usize,
    pub factor_count: usize,
    pub iterations: usize,
    pub changed: bool,
    pub report_path: PathBuf,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PatchBundleManifest {
    pub complete: bool,
    pub dropped_count: u64,
    pub first_sequence: u64,
    pub last_sequence: u64,
    pub patch_count: usize,
}

pub fn files(map_dir: &Path, output_dir: Option<&Path>) -> MapArtifacts {
    let out = match output_dir {
        Some(p) if !p.as_os_str().is_empty() => p.to_path_buf(),
        _ => map_dir.to_path_buf(),
    };
    MapArtifacts {
        map_dir: map_dir.to_path_buf(),
        map_pcd: map_dir.join("map.pcd"),
        poses_txt: map_dir.join("poses.txt"),
        patches_dir: map_dir.join("patches"),
        patch_bundle_manifest: map_dir.join("patch_bundle.manifest"),
        output_dir: out,
    }
}

fn is_regular_file(path: &Path) -> bool {
    fs::metadata(path).map(|m| m.is_file()).unwrap_or(false)
}

fn is_directory(path: &Path) -> bool {
    fs::metadata(path).map(|m| m.is_dir()).unwrap_or(false)
}

fn count_pcd_patches(patches_dir: &Path) -> usize {
    let Ok(entries) = fs::read_dir(patches_dir) else {
        return 0;
    };
    let mut count = 0usize;
    for entry in entries {
        let Ok(entry) = entry else {
            return 0;
        };
        let path = entry.path();
        if is_regular_file(&path) && path.extension() == Some(OsStr::new("pcd")) {
            count += 1;
        }
    }
    count
}

pub fn check(map: &MapArtifacts) -> MapResult {
    let mut result = MapResult::default();
    if !is_directory(&map.map_dir) {
        result.code = "map_dir_missing".to_string();
        result.message = "map directory does not exist".to_string();
        return result;
    }
    if !is_regular_file(&map.map_pcd) {
        result.code = "map_pcd_missing".to_string();
        result.message = "map.pcd does not exist".to_string();
        return result;
    }
    if !is_regular_file(&map.poses_txt) {
        result.code = "poses_txt_missing".to_string();
        result.message = "poses.txt does not exist".to_string();
        return result;
    }
    if !is_directory(&map.patches_dir) {
        result.code = "patches_dir_missing".to_string();
        result.message = "patches directory does not exist".to_string();
        return result;
    }
    result.patch_count = count_pcd_patches(&map.patches_dir);
    if result.patch_count == 0 {
        result.code = "patches_empty".to_string();
        result.message = "patches directory has no .pcd patches".to_string();
        return result;
    }
    result.ok = true;
    result.code = "ready".to_string();
    result.message = "native map artifacts are ready".to_string();
    result
}

pub fn json_escape(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    for ch in value.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                out.push_str(&format!("\\u{:04x}", c as u32));
            }
            c => out.push(c),
        }
    }
    out
}

fn lexically_normalize(path: &Path) -> PathBuf {
    let mut out = PathBuf::new();
    for comp in path.components() {
        match comp {
            Component::CurDir => {}
            Component::ParentDir => {
                if !out.pop() {
                    out.push(comp.as_os_str());
                }
            }
            other => out.push(other.as_os_str()),
        }
    }
    out
}

fn weakly_canonical(path: &Path) -> Result<PathBuf, String> {
    let abs = if path.is_absolute() {
        path.to_path_buf()
    } else {
        let cwd = std::env::current_dir()
            .map_err(|e| format!("failed to normalize path {}: {e}", path.display()))?;
        cwd.join(path)
    };
    let mut cur = abs.as_path();
    let mut tail: Vec<&OsStr> = Vec::new();
    let resolved_prefix = loop {
        if cur.exists() {
            break fs::canonicalize(cur)
                .map_err(|e| format!("failed to normalize path {}: {e}", path.display()))?;
        }
        match (cur.parent(), cur.file_name()) {
            (Some(parent), Some(name)) => {
                tail.push(name);
                cur = parent;
            }
            _ => break cur.to_path_buf(),
        }
    };
    let mut full = resolved_prefix;
    for name in tail.into_iter().rev() {
        full.push(name);
    }
    Ok(lexically_normalize(&full))
}

/// Returns `true` when `candidate` resolves inside (or equal to) `directory`.
pub fn path_is_within(candidate: &Path, directory: &Path) -> Result<bool, String> {
    let child = weakly_canonical(candidate)?;
    let parent = weakly_canonical(directory)?;
    let mut child_it = child.components();
    for parent_comp in parent.components() {
        match child_it.next() {
            Some(c) if c == parent_comp => {}
            _ => return Ok(false),
        }
    }
    Ok(true)
}

fn parse_u64_strict(token: &str) -> Option<u64> {
    if token.is_empty() || token.starts_with('-') || token.starts_with('+') {
        return None;
    }
    token.parse::<u64>().ok()
}

/// Parses `patch_bundle.manifest` (`LINGTU_PATCH_BUNDLE_V1`), returning the exact
/// manifest error code on missing or malformed inputs.
pub fn read_patch_bundle_manifest(path: &Path) -> Result<PatchBundleManifest, &'static str> {
    let file = File::open(path).map_err(|_| "patch_bundle_manifest_missing")?;
    let mut reader = BufReader::new(file);
    let mut line = String::new();
    let n = reader
        .read_line(&mut line)
        .map_err(|_| "patch_bundle_manifest_malformed")?;
    if n == 0 || line.trim_end_matches(&['\r', '\n'][..]) != "LINGTU_PATCH_BUNDLE_V1" {
        return Err("patch_bundle_manifest_malformed");
    }

    const KEYS: [&str; 5] = [
        "complete",
        "dropped_count",
        "first_sequence",
        "last_sequence",
        "patch_count",
    ];
    let mut values = [0u64; 5];
    for (slot, expected_key) in values.iter_mut().zip(KEYS.iter()) {
        line.clear();
        let n = reader
            .read_line(&mut line)
            .map_err(|_| "patch_bundle_manifest_malformed")?;
        if n == 0 {
            return Err("patch_bundle_manifest_malformed");
        }
        let tokens: Vec<&str> = line.split_ascii_whitespace().collect();
        if tokens.len() != 2 || tokens[0] != *expected_key {
            return Err("patch_bundle_manifest_malformed");
        }
        *slot = parse_u64_strict(tokens[1]).ok_or("patch_bundle_manifest_malformed")?;
    }

    loop {
        line.clear();
        let n = reader
            .read_line(&mut line)
            .map_err(|_| "patch_bundle_manifest_malformed")?;
        if n == 0 {
            break;
        }
        if line.split_ascii_whitespace().next().is_some() {
            return Err("patch_bundle_manifest_malformed");
        }
    }

    let patch_count = usize::try_from(values[4]).map_err(|_| "patch_bundle_manifest_malformed")?;
    if values[0] > 1 {
        return Err("patch_bundle_manifest_malformed");
    }
    Ok(PatchBundleManifest {
        complete: values[0] == 1,
        dropped_count: values[1],
        first_sequence: values[2],
        last_sequence: values[3],
        patch_count,
    })
}

/// Atomically publishes `temporary` over `destination` (same filesystem).
pub fn publish_replace(temporary: &Path, destination: &Path) -> Result<(), String> {
    fs::rename(temporary, destination).map_err(|e| e.to_string())
}
