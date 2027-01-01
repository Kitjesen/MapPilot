use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;

mod glass_eval;
mod nav_control_e2e;
mod nav_invariants_fuzz;
mod navd_e2e;
mod tight_space_heading;

fn resolve_workspace_bin(pkg: &str, bin: &str) -> PathBuf {
    let exe = std::env::current_exe().expect("current test exe");
    let profile_dir = exe
        .parent()
        .and_then(|p| p.parent())
        .expect("target/<profile> dir");
    let path = profile_dir.join(format!("{bin}{}", std::env::consts::EXE_SUFFIX));
    if path.is_file() {
        return path;
    }
    let cargo = std::env::var_os("CARGO").unwrap_or_else(|| "cargo".into());
    let mut cmd = Command::new(cargo);
    cmd.args(["build", "-p", pkg, "--bin", bin]);
    if std::env::var_os("CARGO_TARGET_DIR").is_none() {
        if let Some(target_dir) = profile_dir.parent() {
            if target_dir.join("CACHEDIR.TAG").is_file() {
                cmd.arg("--target-dir").arg(target_dir);
            }
        }
    }
    if let Some(profile) = profile_dir.file_name().and_then(|n| n.to_str()) {
        if profile == "release" {
            cmd.arg("--release");
        } else if profile != "debug" {
            cmd.args(["--profile", profile]);
        }
    }
    let status = cmd.status().unwrap_or_else(|e| panic!("build {pkg}/{bin}: {e}"));
    assert!(status.success(), "cargo build -p {pkg} --bin {bin} failed: {status}");
    assert!(path.is_file(), "missing built binary {}", path.display());
    path
}

pub(crate) fn nav_control_bin() -> &'static Path {
    static BIN: OnceLock<PathBuf> = OnceLock::new();
    BIN.get_or_init(|| resolve_workspace_bin("lingtu_nav_client", "lingtu_nav_control"))
}

pub(crate) fn motion_mock_bin() -> &'static Path {
    static BIN: OnceLock<PathBuf> = OnceLock::new();
    BIN.get_or_init(|| resolve_workspace_bin("lingtu_sim_adapters", "lingtu_motion_mock_dds"))
}
