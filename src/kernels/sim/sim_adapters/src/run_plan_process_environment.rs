#![forbid(unsafe_code)]

//! Validated RunPlan process identity for `--local-endpoint` simulation peers.

use std::env;
use std::fmt;
use std::path::{Component, Path, PathBuf};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EnvironmentError(pub String);

impl fmt::Display for EnvironmentError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for EnvironmentError {}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EndpointFiles {
    pub readiness_basename: String,
    pub auth_basename: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RunPlanProcessEnvironment {
    pub product_session_id: String,
    pub run_plan_path: PathBuf,
    pub readiness_path: PathBuf,
    pub auth_file_name: String,
}

pub fn is_safe_basename(value: &str) -> bool {
    if value.is_empty() || value.len() > 128 || value == "." || value == ".." {
        return false;
    }
    let path = Path::new(value);
    let mut comps = path.components();
    match (comps.next(), comps.next()) {
        (Some(Component::Normal(name)), None) if name.to_str() == Some(value) => {}
        _ => return false,
    }
    value
        .bytes()
        .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-' | b'.'))
}

pub fn is_product_session_id(value: &str) -> bool {
    let bytes = value.as_bytes();
    if bytes.is_empty() || bytes.len() > 63 || !bytes[0].is_ascii_alphanumeric() {
        return false;
    }
    bytes
        .iter()
        .all(|&b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-' | b'.'))
}

/// Checks whether `path` is absolute and already lexically normalized (no `.`, `..`,
/// or redundant separators).
pub fn is_lexically_normal_absolute(path: &Path) -> bool {
    if !path.is_absolute() {
        return false;
    }
    let Some(raw) = path.to_str() else {
        return false;
    };
    let mut normalized = PathBuf::new();
    for comp in path.components() {
        match comp {
            Component::CurDir | Component::ParentDir => return false,
            other => normalized.push(other),
        }
    }
    let Some(norm_str) = normalized.to_str() else {
        return false;
    };
    if cfg!(windows) {
        // Windows paths may use either '/' or '\' without changing lexical normalization,
        // except repeated separators or trailing separator on non-root paths.
        let raw_slash = raw.replace('/', "\\");
        let norm_slash = norm_str.replace('/', "\\");
        raw_slash == norm_slash
    } else {
        raw == norm_str
    }
}

fn require_env_value<F>(lookup: &F, name: &str) -> Result<String, EnvironmentError>
where
    F: Fn(&str) -> Option<String>,
{
    let Some(value) = lookup(name) else {
        return Err(EnvironmentError(format!(
            "missing RunPlan process environment: {name}"
        )));
    };
    let bytes = value.as_bytes();
    if bytes.is_empty()
        || bytes[0].is_ascii_whitespace()
        || bytes[bytes.len() - 1].is_ascii_whitespace()
    {
        return Err(EnvironmentError(format!(
            "invalid RunPlan process environment: {name}"
        )));
    }
    Ok(value)
}

pub fn load_run_plan_process_environment_with<F>(
    files: &EndpointFiles,
    lookup: F,
) -> Result<RunPlanProcessEnvironment, EnvironmentError>
where
    F: Fn(&str) -> Option<String>,
{
    if !is_safe_basename(&files.readiness_basename)
        || !is_safe_basename(&files.auth_basename)
        || files.readiness_basename == files.auth_basename
    {
        return Err(EnvironmentError(
            "local endpoint files must be distinct safe basenames".to_owned(),
        ));
    }

    let run_plan_raw = require_env_value(&lookup, "LINGTU_RUN_PLAN")?;
    let run_plan_path = PathBuf::from(&run_plan_raw);
    if !is_lexically_normal_absolute(&run_plan_path) {
        return Err(EnvironmentError(
            "LINGTU_RUN_PLAN must be an absolute normalized path".to_owned(),
        ));
    }

    let product_session_id = require_env_value(&lookup, "LINGTU_PRODUCT_SESSION_ID")?;
    if !is_product_session_id(&product_session_id) {
        return Err(EnvironmentError(
            "LINGTU_PRODUCT_SESSION_ID is invalid".to_owned(),
        ));
    }

    let is_regular = std::fs::metadata(&run_plan_path)
        .map(|m| m.is_file())
        .unwrap_or(false);
    if !is_regular {
        return Err(EnvironmentError(
            "LINGTU_RUN_PLAN must be an existing file".to_owned(),
        ));
    }

    let parent = run_plan_path.parent().ok_or_else(|| {
        EnvironmentError("LINGTU_RUN_PLAN must have a parent directory".to_owned())
    })?;
    Ok(RunPlanProcessEnvironment {
        product_session_id,
        readiness_path: parent.join(&files.readiness_basename),
        run_plan_path,
        auth_file_name: files.auth_basename.clone(),
    })
}

pub fn load_run_plan_process_environment(
    files: &EndpointFiles,
) -> Result<RunPlanProcessEnvironment, EnvironmentError> {
    load_run_plan_process_environment_with(files, |name| env::var(name).ok())
}
