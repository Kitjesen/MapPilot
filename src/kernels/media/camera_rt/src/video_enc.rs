//! CLI/env parsing and JSONL metrics formatters for `lingtu_video_enc`.

use serde::Serialize;

use crate::settings;
use crate::transform::normalize_rotation;

pub const ENC_USAGE_TEXT: &str = "\
lingtu_video_enc: POSIX SHM -> NV12 -> H.264 -> Zenoh (/camera/color/h264)
  --color-shm NAME           POSIX color SHM name
  --encoder BACKEND          auto|hobot|v4l2|x264|synthetic
  --fps N                    target frame rate (1..120)
  --bitrate-kbps N           target bitrate in kbps
  --min-bitrate N            min bitrate (kbps, or bps if >50000)
  --start-bitrate N          start bitrate (kbps, or bps if >50000)
  --max-bitrate N            max bitrate (kbps, or bps if >50000)
  --max-age-ms N             maximum SHM frame age
  --idle-timeout-ms N        fail if no fresh SHM frame (0 = wait forever)
  --rotate DEG               fallback rotation if SHM not upright (0|90|180|270)
  --domain-id N              Zenoh domain id
  --metrics FILE             optional JSONL metrics file
  --metrics-interval-ms N    metrics cadence in ms
  --always-encode 0|1        encode even with zero matching Zenoh subscribers
";

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EncCliConfig {
    pub color_shm: String,
    pub encoder: String,
    pub metrics_path: String,
    pub fps: u32,
    pub min_bitrate_kbps: u32,
    pub start_bitrate_kbps: u32,
    pub max_bitrate_kbps: u32,
    pub max_age_ms: u32,
    pub idle_timeout_ms: u32,
    pub metrics_interval_ms: u32,
    pub rotate_deg: i32,
    pub domain_id: i32,
    pub always_encode: bool,
}

impl Default for EncCliConfig {
    fn default() -> Self {
        Self {
            color_shm: settings::SHM_COLOR.to_owned(),
            encoder: "auto".to_owned(),
            metrics_path: String::new(),
            fps: settings::VIDEO_FPS,
            min_bitrate_kbps: 500,
            start_bitrate_kbps: 2000,
            max_bitrate_kbps: 4000,
            max_age_ms: settings::VIDEO_MAX_AGE_MS,
            idle_timeout_ms: settings::VIDEO_IDLE_TIMEOUT_MS,
            metrics_interval_ms: settings::VIDEO_METRICS_INTERVAL_MS,
            rotate_deg: 0,
            domain_id: 0,
            always_encode: false,
        }
    }
}

pub fn bps_or_kbps_to_kbps(raw: u32) -> u32 {
    if raw > 50_000 {
        (raw / 1000).max(100)
    } else {
        raw.max(100)
    }
}

fn parse_uint(text: &str, key: &str, allow_zero: bool) -> Result<u32, String> {
    if text.is_empty() || !text.bytes().all(|b| b.is_ascii_digit()) {
        return Err(format!("{key} requires a non-negative integer"));
    }
    let val = text
        .parse::<u64>()
        .map_err(|_| format!("{key} is out of range"))?;
    if (!allow_zero && val == 0) || val > u32::MAX as u64 {
        return Err(format!("{key} is out of range"));
    }
    Ok(val as u32)
}

fn parse_int(text: &str, key: &str) -> Result<i32, String> {
    text.parse::<i32>()
        .map_err(|_| format!("{key} requires an integer"))
}

fn env_str<F>(env_fn: &F, name: &str, fallback: &str) -> String
where
    F: Fn(&str) -> Option<String>,
{
    match env_fn(name) {
        Some(v) if !v.is_empty() => v,
        _ => fallback.to_owned(),
    }
}

fn env_uint<F>(env_fn: &F, name: &str, fallback: u32) -> u32
where
    F: Fn(&str) -> Option<String>,
{
    env_fn(name)
        .filter(|s| !s.is_empty())
        .and_then(|s| s.trim().parse::<u32>().ok())
        .unwrap_or(fallback)
}

fn env_int<F>(env_fn: &F, name: &str, fallback: i32) -> i32
where
    F: Fn(&str) -> Option<String>,
{
    env_fn(name)
        .filter(|s| !s.is_empty())
        .and_then(|s| s.trim().parse::<i32>().ok())
        .unwrap_or(fallback)
}

/// Parse `lingtu_video_enc` CLI arguments with environment defaults.
/// Returns `Ok(None)` when `--help`/`-h` is passed.
pub fn parse_enc_args<F>(args: &[String], env_fn: F) -> Result<Option<EncCliConfig>, String>
where
    F: Fn(&str) -> Option<String>,
{
    let mut opt = EncCliConfig::default();
    opt.encoder = env_str(&env_fn, "LINGTU_VIDEO_ENCODER", "auto");
    opt.domain_id = env_int(&env_fn, "LINGTU_DDS_DOMAIN_ID", 0);
    opt.min_bitrate_kbps =
        bps_or_kbps_to_kbps(env_uint(&env_fn, "LINGTU_VIDEO_MIN_BITRATE", settings::VIDEO_MIN_BITRATE));
    opt.start_bitrate_kbps = bps_or_kbps_to_kbps(env_uint(
        &env_fn,
        "LINGTU_VIDEO_START_BITRATE",
        settings::VIDEO_START_BITRATE,
    ));
    opt.max_bitrate_kbps =
        bps_or_kbps_to_kbps(env_uint(&env_fn, "LINGTU_VIDEO_MAX_BITRATE", settings::VIDEO_MAX_BITRATE));
    opt.rotate_deg = normalize_rotation(env_int(&env_fn, "LINGTU_VIDEO_ROTATE", 0))?;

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
            "--encoder" => opt.encoder = val.clone(),
            "--fps" => opt.fps = parse_uint(val, key, false)?,
            "--bitrate-kbps" => opt.start_bitrate_kbps = parse_uint(val, key, false)?,
            "--min-bitrate" => {
                opt.min_bitrate_kbps = bps_or_kbps_to_kbps(parse_uint(val, key, false)?);
            }
            "--start-bitrate" => {
                opt.start_bitrate_kbps = bps_or_kbps_to_kbps(parse_uint(val, key, false)?);
            }
            "--max-bitrate" => {
                opt.max_bitrate_kbps = bps_or_kbps_to_kbps(parse_uint(val, key, false)?);
            }
            "--max-age-ms" => opt.max_age_ms = parse_uint(val, key, false)?,
            "--idle-timeout-ms" => opt.idle_timeout_ms = parse_uint(val, key, true)?,
            "--rotate" => opt.rotate_deg = normalize_rotation(parse_int(val, key)?)?,
            "--domain-id" => opt.domain_id = parse_int(val, key)?,
            "--metrics" => {
                opt.metrics_path = if val == "-" { String::new() } else { val.clone() };
            }
            "--metrics-interval-ms" => opt.metrics_interval_ms = parse_uint(val, key, false)?,
            "--always-encode" => opt.always_encode = parse_uint(val, key, true)? != 0,
            _ => return Err(format!("unknown option: {key}")),
        }
        i += 2;
    }

    if opt.fps > 120 {
        return Err("--fps must be at most 120".to_owned());
    }
    opt.min_bitrate_kbps = opt.min_bitrate_kbps.min(opt.start_bitrate_kbps);
    opt.max_bitrate_kbps = opt.max_bitrate_kbps.max(opt.start_bitrate_kbps);
    Ok(Some(opt))
}

#[derive(Serialize)]
struct StreamEvent<'a> {
    event: &'static str,
    source_generation: u64,
    width: u32,
    height: u32,
    encoding: &'a str,
    upright: bool,
    encoder: &'a str,
}

#[derive(Serialize)]
struct MetricsEvent<'a> {
    event: &'static str,
    source_generation: u64,
    encoded_frames: u64,
    keyframes: u64,
    bytes: u64,
    dropped_stale: u64,
    bitrate_kbps: u32,
    encoder: &'a str,
}

pub fn stream_event_json(
    source_generation: u64,
    width: u32,
    height: u32,
    encoding: &str,
    upright: bool,
    encoder: &str,
) -> String {
    serde_json::to_string(&StreamEvent {
        event: "stream",
        source_generation,
        width,
        height,
        encoding,
        upright,
        encoder,
    })
    .unwrap_or_else(|_| "{\"event\":\"stream\"}".to_owned())
}

pub fn metrics_event_json(
    source_generation: u64,
    encoded_frames: u64,
    keyframes: u64,
    bytes: u64,
    dropped_stale: u64,
    bitrate_kbps: u32,
    encoder: &str,
) -> String {
    serde_json::to_string(&MetricsEvent {
        event: "metrics",
        source_generation,
        encoded_frames,
        keyframes,
        bytes,
        dropped_stale,
        bitrate_kbps,
        encoder,
    })
    .unwrap_or_else(|_| "{\"event\":\"metrics\"}".to_owned())
}
