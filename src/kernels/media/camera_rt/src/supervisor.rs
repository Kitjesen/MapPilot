//! CLI/env parsing, child argument builders, executable resolution, and restart/backoff policy
//! for `lingtu_camera_webrtc` (replacing `webrtc_main.cpp`).

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use crate::settings;

pub const USAGE_TEXT: &str = "\
lingtu_camera_webrtc: native str0m+Zenoh WebRTC supervisor (zero GStreamer)
  --color-shm NAME           POSIX color SHM name
  --listen URI               HTTP WHEP listen URL or host:port
  --stun-server URI          accepted for CLI compatibility (str0m uses host ICE)
  --encoder BACKEND          auto|hobot|v4l2|x264|synthetic
  --fps N                    encoder target fps
  --min-bitrate BPS          min adaptive bitrate
  --start-bitrate BPS        initial bitrate
  --max-bitrate BPS          max adaptive bitrate
  --max-age-ms N             max SHM frame age
  --idle-timeout-ms N        encoder SHM idle timeout (0 = disabled)
  --metrics FILE             encoder metrics JSONL path
  --metrics-interval-ms N    metrics cadence in ms
  --status-file FILE         atomic service status JSON path
  --rotate DEG               fallback rotation when SHM frame is not upright
  --domain-id N              Zenoh domain id
  --udp-ips CSV              explicit ICE UDP bind IPs for str0m
  --public-ip IP             optional NAT/public ICE candidate IP
  --udp-port PORT            preferred ICE UDP port
  --whep-bin PATH            override lingtu_whep executable
  --enc-bin PATH             override lingtu_video_enc executable
  --max-restarts N           bounded in-process child restarts (default 0 = exit to systemd)
";

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SupervisorOptions {
    pub color_shm: String,
    pub listen: String,
    pub stun_server: String,
    pub encoder: String,
    pub fps: String,
    pub min_bitrate: String,
    pub start_bitrate: String,
    pub max_bitrate: String,
    pub max_age_ms: String,
    pub idle_timeout_ms: String,
    pub metrics_interval_ms: String,
    pub metrics_file: String,
    pub status_file: String,
    pub rotate: String,
    pub domain_id: String,
    pub udp_ips: String,
    pub public_ip: String,
    pub udp_port: String,
    pub whep_bin: String,
    pub enc_bin: String,
    pub max_restarts: u32,
}

impl Default for SupervisorOptions {
    fn default() -> Self {
        Self {
            color_shm: settings::SHM_COLOR.to_owned(),
            listen: settings::VIDEO_LISTEN.to_owned(),
            stun_server: settings::VIDEO_STUN_SERVER.to_owned(),
            encoder: "auto".to_owned(),
            fps: settings::VIDEO_FPS.to_string(),
            min_bitrate: settings::VIDEO_MIN_BITRATE.to_string(),
            start_bitrate: settings::VIDEO_START_BITRATE.to_string(),
            max_bitrate: settings::VIDEO_MAX_BITRATE.to_string(),
            max_age_ms: settings::VIDEO_MAX_AGE_MS.to_string(),
            idle_timeout_ms: settings::VIDEO_IDLE_TIMEOUT_MS.to_string(),
            metrics_interval_ms: settings::VIDEO_METRICS_INTERVAL_MS.to_string(),
            metrics_file: settings::VIDEO_METRICS_FILE.to_owned(),
            status_file: settings::VIDEO_STATUS_FILE.to_owned(),
            rotate: "0".to_owned(),
            domain_id: String::new(),
            udp_ips: String::new(),
            public_ip: String::new(),
            udp_port: String::new(),
            whep_bin: String::new(),
            enc_bin: String::new(),
            max_restarts: 0,
        }
    }
}

fn env_or<F>(env_fn: &F, name: &str, fallback: String) -> String
where
    F: Fn(&str) -> Option<String>,
{
    match env_fn(name) {
        Some(v) if !v.is_empty() => v,
        _ => fallback,
    }
}

/// Parse `lingtu_camera_webrtc` CLI arguments with environment defaults.
/// Returns `Ok(None)` when `--help` or `-h` was requested.
pub fn parse_supervisor_args<F>(
    args: &[String],
    env_fn: F,
) -> Result<Option<SupervisorOptions>, String>
where
    F: Fn(&str) -> Option<String>,
{
    let mut opt = SupervisorOptions::default();
    opt.color_shm = env_or(&env_fn, "LINGTU_VIDEO_COLOR_SHM", opt.color_shm);
    opt.listen = env_or(&env_fn, "LINGTU_VIDEO_LISTEN", opt.listen);
    opt.encoder = env_or(&env_fn, "LINGTU_VIDEO_ENCODER", opt.encoder);
    opt.status_file = env_or(&env_fn, "LINGTU_VIDEO_STATUS_FILE", opt.status_file);
    opt.metrics_file = env_or(&env_fn, "LINGTU_VIDEO_METRICS_FILE", opt.metrics_file);
    opt.rotate = env_or(&env_fn, "LINGTU_VIDEO_ROTATE", opt.rotate);
    opt.domain_id = env_or(&env_fn, "LINGTU_DDS_DOMAIN_ID", String::new());
    opt.udp_ips = env_or(&env_fn, "LINGTU_WEBRTC_UDP_IPS", String::new());
    opt.public_ip = env_or(&env_fn, "LINGTU_WEBRTC_PUBLIC_IP", String::new());
    opt.udp_port = env_or(&env_fn, "LINGTU_VIDEO_UDP_PORT", String::new());
    opt.whep_bin = env_or(&env_fn, "LINGTU_WHEP_BIN", String::new());
    opt.enc_bin = env_or(&env_fn, "LINGTU_VIDEO_ENC_BIN", String::new());
    if let Some(raw) = env_fn("LINGTU_VIDEO_MAX_RESTARTS").filter(|s| !s.is_empty()) {
        opt.max_restarts = raw
            .parse::<u32>()
            .map_err(|_| format!("invalid LINGTU_VIDEO_MAX_RESTARTS: {raw}"))?;
    }

    let mut i = 0usize;
    while i < args.len() {
        let key = &args[i];
        if key == "--help" || key == "-h" {
            return Ok(None);
        }
        let val = args
            .get(i + 1)
            .ok_or_else(|| format!("missing value for {key}"))?;
        match key.as_str() {
            "--color-shm" => opt.color_shm = val.clone(),
            "--listen" => opt.listen = val.clone(),
            "--stun-server" => opt.stun_server = val.clone(),
            "--encoder" => {
                if !val.is_empty() {
                    opt.encoder = val.clone();
                }
            }
            "--fps" => opt.fps = val.clone(),
            "--min-bitrate" => opt.min_bitrate = val.clone(),
            "--start-bitrate" => opt.start_bitrate = val.clone(),
            "--max-bitrate" => opt.max_bitrate = val.clone(),
            "--max-age-ms" => opt.max_age_ms = val.clone(),
            "--idle-timeout-ms" => opt.idle_timeout_ms = val.clone(),
            "--metrics" => opt.metrics_file = val.clone(),
            "--metrics-interval-ms" => opt.metrics_interval_ms = val.clone(),
            "--status-file" => opt.status_file = val.clone(),
            "--rotate" => opt.rotate = val.clone(),
            "--domain-id" => opt.domain_id = val.clone(),
            "--udp-ips" => opt.udp_ips = val.clone(),
            "--public-ip" => opt.public_ip = val.clone(),
            "--udp-port" => opt.udp_port = val.clone(),
            "--whep-bin" => opt.whep_bin = val.clone(),
            "--enc-bin" => opt.enc_bin = val.clone(),
            "--max-restarts" => {
                opt.max_restarts = val
                    .parse::<u32>()
                    .map_err(|_| format!("invalid value for --max-restarts: {val}"))?;
            }
            _ => return Err(format!("unknown option: {key}")),
        }
        i += 2;
    }
    Ok(Some(opt))
}

pub fn start_bitrate_to_kbps(raw: &str) -> u32 {
    match raw.trim().parse::<u64>() {
        Ok(v) if v > 50_000 => (v / 1000) as u32,
        Ok(v) => v as u32,
        Err(_) => 2000,
    }
}

pub fn build_whep_args(opt: &SupervisorOptions) -> Vec<String> {
    let mut args = vec![
        "--listen".to_owned(),
        opt.listen.clone(),
        "--status-file".to_owned(),
        opt.status_file.clone(),
        "--bitrate-kbps".to_owned(),
        start_bitrate_to_kbps(&opt.start_bitrate).to_string(),
    ];
    if !opt.domain_id.is_empty() {
        args.push("--domain-id".to_owned());
        args.push(opt.domain_id.clone());
    }
    if !opt.udp_ips.is_empty() {
        args.push("--udp-ips".to_owned());
        args.push(opt.udp_ips.clone());
    }
    if !opt.public_ip.is_empty() {
        args.push("--public-ip".to_owned());
        args.push(opt.public_ip.clone());
    }
    if !opt.udp_port.is_empty() {
        args.push("--udp-port".to_owned());
        args.push(opt.udp_port.clone());
    }
    args
}

pub fn build_enc_args(opt: &SupervisorOptions) -> Vec<String> {
    let mut args = vec![
        "--color-shm".to_owned(),
        opt.color_shm.clone(),
        "--encoder".to_owned(),
        opt.encoder.clone(),
        "--fps".to_owned(),
        opt.fps.clone(),
        "--min-bitrate".to_owned(),
        opt.min_bitrate.clone(),
        "--start-bitrate".to_owned(),
        opt.start_bitrate.clone(),
        "--max-bitrate".to_owned(),
        opt.max_bitrate.clone(),
        "--max-age-ms".to_owned(),
        opt.max_age_ms.clone(),
        "--idle-timeout-ms".to_owned(),
        opt.idle_timeout_ms.clone(),
        "--metrics-interval-ms".to_owned(),
        opt.metrics_interval_ms.clone(),
        "--rotate".to_owned(),
        opt.rotate.clone(),
    ];
    if !opt.metrics_file.is_empty() {
        args.push("--metrics".to_owned());
        args.push(opt.metrics_file.clone());
    }
    if !opt.domain_id.is_empty() {
        args.push("--domain-id".to_owned());
        args.push(opt.domain_id.clone());
    }
    args
}

/// Locate a sibling runtime binary (`lingtu_whep` / `lingtu_video_enc`).
pub fn resolve_executable<F>(
    explicit_path: &str,
    exe_dir: &Path,
    binary_name: &str,
    is_executable: F,
) -> PathBuf
where
    F: Fn(&Path) -> bool,
{
    if !explicit_path.is_empty() {
        return PathBuf::from(explicit_path);
    }
    let sibling = exe_dir.join(binary_name);
    if is_executable(&sibling) {
        return sibling;
    }
    let cargo_rel = exe_dir
        .join("..")
        .join("cargo-target")
        .join("release")
        .join(binary_name);
    if is_executable(&cargo_rel) {
        return cargo_rel.canonicalize().unwrap_or(cargo_rel);
    }
    PathBuf::from(binary_name)
}

/// Bounded exponential-backoff tracker for optional in-process child restarts.
/// With `max_restarts == 0` (the default), any child exit immediately escalates so systemd owns restart.
#[derive(Debug, Clone)]
pub struct RestartPolicy {
    pub max_restarts: u32,
    pub initial_backoff: Duration,
    pub max_backoff: Duration,
    pub healthy_reset_after: Duration,
    consecutive_failures: u32,
    last_start: Instant,
}

impl RestartPolicy {
    pub fn new(
        max_restarts: u32,
        initial_backoff: Duration,
        max_backoff: Duration,
        healthy_reset_after: Duration,
        now: Instant,
    ) -> Self {
        Self {
            max_restarts,
            initial_backoff,
            max_backoff,
            healthy_reset_after,
            consecutive_failures: 0,
            last_start: now,
        }
    }

    pub fn mark_started(&mut self, now: Instant) {
        self.last_start = now;
    }

    /// Record an unexpected child exit. Returns `Some(delay)` to restart after `delay`,
    /// or `None` when the restart budget is exhausted.
    pub fn on_failure(&mut self, now: Instant) -> Option<Duration> {
        if now.saturating_duration_since(self.last_start) >= self.healthy_reset_after {
            self.consecutive_failures = 0;
        }
        if self.consecutive_failures >= self.max_restarts {
            return None;
        }
        let shift = self.consecutive_failures.min(16);
        let factor = 1u32 << shift;
        let delay = self
            .initial_backoff
            .saturating_mul(factor)
            .min(self.max_backoff);
        self.consecutive_failures += 1;
        Some(delay)
    }

    pub fn failures(&self) -> u32 {
        self.consecutive_failures
    }
}
