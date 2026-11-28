//! Shared error model, path normalization, and durable file helpers.

use std::fmt;
use std::fs;
use std::io;
use std::path::{Component, Path, PathBuf};

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RecError {
    InvalidArg(String),
    Logic(String),
    Runtime(String),
    Catalog { code: String, message: String },
}

impl RecError {
    pub fn invalid_arg(msg: impl Into<String>) -> Self {
        Self::InvalidArg(msg.into())
    }

    pub fn logic(msg: impl Into<String>) -> Self {
        Self::Logic(msg.into())
    }

    pub fn runtime(msg: impl Into<String>) -> Self {
        Self::Runtime(msg.into())
    }

    pub fn catalog(code: impl Into<String>, message: impl Into<String>) -> Self {
        Self::Catalog {
            code: code.into(),
            message: message.into(),
        }
    }

    pub fn message(&self) -> &str {
        match self {
            Self::InvalidArg(m) | Self::Logic(m) | Self::Runtime(m) => m,
            Self::Catalog { message, .. } => message,
        }
    }

    pub fn catalog_code(&self) -> Option<&str> {
        match self {
            Self::Catalog { code, .. } => Some(code.as_str()),
            _ => None,
        }
    }
}

impl fmt::Display for RecError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.message())
    }
}

impl std::error::Error for RecError {}

pub type RecResult<T> = Result<T, RecError>;

/// Converts path separators to `/` to match C++ `std::filesystem::path::generic_string()`.
pub fn generic_string(path: &Path) -> String {
    let raw = path.to_string_lossy();
    #[cfg(windows)]
    {
        raw.replace('\\', "/")
    }
    #[cfg(not(windows))]
    {
        raw.into_owned()
    }
}

/// Strips Windows `\\?\` extended-length verbatim prefix returned by `fs::canonicalize`.
pub fn strip_windows_verbatim(path: PathBuf) -> PathBuf {
    #[cfg(windows)]
    {
        let s = path.to_string_lossy();
        if let Some(rest) = s.strip_prefix(r"\\?\UNC\") {
            return PathBuf::from(format!(r"\\{rest}"));
        }
        if let Some(rest) = s.strip_prefix(r"\\?\") {
            return PathBuf::from(rest);
        }
    }
    path
}

/// Lexically normalizes `.` and `..` without touching the filesystem, matching C++17 semantics.
pub fn lexically_normal(path: &Path) -> PathBuf {
    let mut parts: Vec<Component<'_>> = Vec::new();
    let mut has_root = false;

    for comp in path.components() {
        match comp {
            Component::Prefix(_) => parts.push(comp),
            Component::RootDir => {
                has_root = true;
                parts.push(comp);
            }
            Component::CurDir => {}
            Component::ParentDir => match parts.last() {
                Some(Component::Normal(_)) => {
                    parts.pop();
                }
                Some(Component::RootDir) => {
                    // Cannot ascend above root.
                }
                _ => {
                    if !has_root {
                        parts.push(comp);
                    }
                }
            },
            Component::Normal(_) => parts.push(comp),
        }
    }

    if parts.is_empty() {
        if path.as_os_str().is_empty() {
            return PathBuf::new();
        }
        return PathBuf::from(".");
    }

    let mut out = PathBuf::new();
    for comp in parts {
        out.push(comp.as_os_str());
    }
    out
}

/// Makes `path` absolute against the current working directory if relative.
pub fn make_absolute(path: &Path) -> io::Result<PathBuf> {
    if path.is_absolute() {
        Ok(path.to_path_buf())
    } else {
        Ok(std::env::current_dir()?.join(path))
    }
}

/// Canonicalizes the longest existing prefix and lexically normalizes remaining components,
/// matching C++17 `std::filesystem::weakly_canonical`.
pub fn weakly_canonical(path: &Path) -> io::Result<PathBuf> {
    weakly_canonical_depth(path, 0)
}

fn weakly_canonical_depth(path: &Path, depth: usize) -> io::Result<PathBuf> {
    if depth > 40 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "too many symbolic link levels",
        ));
    }
    let abs = make_absolute(path)?;
    if let Ok(canon) = fs::canonicalize(&abs) {
        return Ok(strip_windows_verbatim(canon));
    }

    let mut existing = abs.as_path();
    let mut suffix: Vec<std::ffi::OsString> = Vec::new();
    loop {
        if let Ok(canon) = fs::canonicalize(existing) {
            let mut result = strip_windows_verbatim(canon);
            for part in suffix.into_iter().rev() {
                result.push(part);
            }
            return Ok(lexically_normal(&result));
        }
        // Check for a dangling symlink at `existing` before walking up.
        if let Ok(meta) = fs::symlink_metadata(existing) {
            if meta.file_type().is_symlink() {
                if let Ok(target) = fs::read_link(existing) {
                    let resolved = if target.is_absolute() {
                        target
                    } else {
                        existing.parent().unwrap_or(Path::new("")).join(target)
                    };
                    let mut combined = resolved;
                    for part in suffix.into_iter().rev() {
                        combined.push(part);
                    }
                    return weakly_canonical_depth(&combined, depth + 1);
                }
            }
        }
        match (existing.file_name(), existing.parent()) {
            (Some(name), Some(parent)) => {
                suffix.push(name.to_os_string());
                existing = parent;
            }
            _ => {
                return Ok(lexically_normal(&abs));
            }
        }
    }
}

/// Computes `path` relative to `base` lexically, matching C++17 `path::lexically_relative`.
pub fn lexically_relative(path: &Path, base: &Path) -> PathBuf {
    let p_comps: Vec<Component<'_>> = path.components().collect();
    let b_comps: Vec<Component<'_>> = base.components().collect();

    // Check root/prefix compatibility.
    let p_has_root = matches!(
        p_comps.first(),
        Some(Component::RootDir | Component::Prefix(_))
    );
    let b_has_root = matches!(
        b_comps.first(),
        Some(Component::RootDir | Component::Prefix(_))
    );
    if p_has_root != b_has_root {
        return PathBuf::new();
    }

    let mut common = 0usize;
    while common < p_comps.len() && common < b_comps.len() && p_comps[common] == b_comps[common] {
        common += 1;
    }
    if p_has_root && common == 0 {
        return PathBuf::new();
    }

    let mut out = PathBuf::new();
    for comp in &b_comps[common..] {
        if matches!(comp, Component::Normal(_)) {
            out.push("..");
        } else if matches!(comp, Component::ParentDir) {
            return PathBuf::new();
        }
    }
    for comp in &p_comps[common..] {
        out.push(comp.as_os_str());
    }
    if out.as_os_str().is_empty() {
        PathBuf::from(".")
    } else {
        out
    }
}

/// Durably syncs a file's data to storage (`fdatasync` on Linux, `FlushFileBuffers` on Windows).
pub fn durable_sync_file(path: &Path) -> io::Result<()> {
    #[cfg(windows)]
    let file = std::fs::OpenOptions::new().read(true).write(true).open(path)?;
    #[cfg(not(windows))]
    let file = fs::File::open(path)?;
    file.sync_data()
}

/// Durably syncs a directory entry on Unix; no-op on Windows (matching C++ implementation).
pub fn durable_sync_directory(directory: &Path) -> io::Result<()> {
    #[cfg(windows)]
    {
        let _ = directory;
        Ok(())
    }
    #[cfg(not(windows))]
    {
        let target = if directory.as_os_str().is_empty() {
            Path::new(".")
        } else {
            directory
        };
        let dir = fs::File::open(target)?;
        dir.sync_all()
    }
}

/// Durably replaces `destination` with `source` and syncs the destination directory on Unix.
pub fn replace_file_durable(source: &Path, destination: &Path) -> io::Result<()> {
    fs::rename(source, destination)?;
    if let Some(parent) = destination.parent() {
        durable_sync_directory(parent)?;
    } else {
        durable_sync_directory(Path::new("."))?;
    }
    Ok(())
}
