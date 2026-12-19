#![forbid(unsafe_code)]

//! Configuration loading, environment resolution, CLI parsing, and validation.

use crate::common::{MotionError, K_MINIMUM_POLL_HZ};
use crate::core::Limits;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct BrainstemTlsConfig {
    pub ca_file: String,
    pub certificate_file: String,
    pub private_key_file: String,
    pub server_name: String,
}

impl BrainstemTlsConfig {
    pub fn enabled(&self) -> bool {
        !self.ca_file.is_empty()
            && !self.certificate_file.is_empty()
            && !self.private_key_file.is_empty()
    }

    pub fn partially_configured(&self) -> bool {
        let configured = u32::from(!self.ca_file.is_empty())
            + u32::from(!self.certificate_file.is_empty())
            + u32::from(!self.private_key_file.is_empty());
        configured != 0 && configured != 3
    }
}

pub const DEFAULT_DOSO_STAIRS_UP_PROFILE: &str = "stairs";
pub const DEFAULT_DOSO_STAIRS_DOWN_PROFILE: &str = "stairs";

#[derive(Clone, Debug, PartialEq)]
pub struct DriverConfig {
    pub robot: String,
    pub domain_id: i32,
    pub network_interface: String,
    pub host: String,
    pub port: u16,
    pub brainstem_tls: BrainstemTlsConfig,
    pub stairs_up_profile: String,
    pub stairs_down_profile: String,
    pub limits: Limits,
    pub tilt_limit_deg: f64,
    pub pitch_tilt_limit_deg: Option<f64>,
    pub poll_hz: f64,
    pub rpc_timeout_ms: i64,
    pub reconnect_delay_ms: i64,
    pub status_file: String,
    pub help: bool,
}

impl Default for DriverConfig {
    fn default() -> Self {
        Self {
            robot: String::new(),
            domain_id: 0,
            network_interface: String::new(),
            host: "127.0.0.1".to_string(),
            port: 13145,
            brainstem_tls: BrainstemTlsConfig::default(),
            stairs_up_profile: String::new(),
            stairs_down_profile: String::new(),
            limits: Limits::default(),
            tilt_limit_deg: 30.0,
            pitch_tilt_limit_deg: None,
            poll_hz: 100.0,
            rpc_timeout_ms: 100,
            reconnect_delay_ms: 1000,
            status_file: "/dev/shm/lingtu/driver_status.json".to_string(),
            help: false,
        }
    }
}

pub const USAGE_TEXT: &str = "\
usage: lingtu_driver [options]\n\
  --robot NAME          doso or go2\n\
  --network-interface IFACE  Go2 DDS discovery interface\n\
  --stairs-up-profile NAME    installed ascent controller profile\n\
  --stairs-down-profile NAME  installed descent controller profile\n\
  --domain-id N          CycloneDDS domain\n\
  --host HOST            Brainstem gRPC host\n\
  --port PORT            Brainstem gRPC port\n\
  remote hosts require LINGTU_BRAINSTEM_TLS_{CA,CERT,KEY}_FILE\n\
  --max-linear MPS       physical vx/vy limit in m/s\n\
  --max-angular RPS      physical yaw-rate limit in rad/s\n\
  --cmd-timeout-ms MS    zero command watchdog\n\
  --poll-hz HZ           DDS polling rate (minimum 10 Hz)\n\
  --rpc-timeout-ms MS    per-adapter command deadline\n\
  --reconnect-ms MS      zero-probe retry interval\n\
  --status-file PATH     atomic readiness JSON\n";

fn parse_double(value: &str, name: &str) -> Result<f64, MotionError> {
    let trimmed = value.trim_start();
    let parsed = trimmed
        .parse::<f64>()
        .map_err(|_| MotionError::runtime(format!("{name} must be a finite number")))?;
    if !parsed.is_finite() {
        return Err(MotionError::runtime(format!(
            "{name} must be a finite number"
        )));
    }
    Ok(parsed)
}

fn parse_long(value: &str, name: &str) -> Result<i64, MotionError> {
    let trimmed = value.trim_start();
    trimmed
        .parse::<i64>()
        .map_err(|_| MotionError::runtime(format!("{name} must be an integer")))
}

fn checked_port(value: i64) -> Result<u16, MotionError> {
    if value <= 0 || value > u16::MAX as i64 {
        return Err(MotionError::runtime(
            "Brainstem port must be within [1, 65535]",
        ));
    }
    Ok(value as u16)
}

fn checked_milliseconds(value: f64, name: &str) -> Result<i64, MotionError> {
    if !value.is_finite() || value <= 0.0 || value > 3_600_000.0 {
        return Err(MotionError::runtime(format!(
            "{name} must be within (0, 3600000]"
        )));
    }
    Ok(value.round() as i64)
}

fn valid_interface_name(name: &str) -> bool {
    !name.is_empty()
        && name.bytes().all(|b| {
            b.is_ascii_alphanumeric() || matches!(b, b'_' | b'.' | b':' | b'-')
        })
}

pub fn is_loopback_host(host: &str) -> bool {
    let lower = host.to_ascii_lowercase();
    matches!(
        lower.as_str(),
        "localhost" | "localhost.localdomain" | "127.0.0.1" | "::1" | "[::1]"
    )
}

pub fn validate_config(cfg: &DriverConfig) -> Result<(), MotionError> {
    if cfg.robot != "doso" && cfg.robot != "go2" {
        return Err(MotionError::runtime("driver robot must be doso or go2"));
    }
    if cfg.domain_id < 0 {
        return Err(MotionError::runtime("domain id must be nonnegative"));
    }
    if cfg.robot == "go2" {
        if !cfg.tilt_limit_deg.is_finite()
            || cfg.tilt_limit_deg <= 0.0
            || cfg.tilt_limit_deg >= 90.0
        {
            return Err(MotionError::runtime(
                "Go2 tilt limit must be within (0, 90) degrees",
            ));
        }
        if !valid_interface_name(&cfg.network_interface) {
            return Err(MotionError::runtime(
                "Go2 requires a valid network interface name",
            ));
        }
    } else {
        if cfg.host.is_empty() {
            return Err(MotionError::runtime("Brainstem host must not be empty"));
        }
        if cfg.port == 0 {
            return Err(MotionError::runtime("Brainstem port must be positive"));
        }
        if cfg.brainstem_tls.partially_configured() {
            return Err(MotionError::runtime(
                "Brainstem mTLS requires CA, client certificate, and private key files",
            ));
        }
        if !is_loopback_host(&cfg.host) && !cfg.brainstem_tls.enabled() {
            return Err(MotionError::runtime(
                "remote Brainstem requires mTLS credentials",
            ));
        }
    }
    if let Some(pitch_limit) = cfg.pitch_tilt_limit_deg {
        if !pitch_limit.is_finite() || pitch_limit <= 0.0 || pitch_limit >= 90.0 {
            return Err(MotionError::runtime(
                "Go2 pitch tilt limit must be within (0, 90) degrees",
            ));
        }
    }
    if !cfg.poll_hz.is_finite() || cfg.poll_hz < K_MINIMUM_POLL_HZ || cfg.poll_hz > 1000.0 {
        return Err(MotionError::runtime(
            "poll rate must be finite and within [10, 1000] Hz",
        ));
    }
    let cmd_timeout_ms = cfg.limits.command_timeout_ns / 1_000_000;
    if !cfg.limits.max_linear_mps.is_finite()
        || cfg.limits.max_linear_mps <= 0.0
        || !cfg.limits.max_angular_rps.is_finite()
        || cfg.limits.max_angular_rps <= 0.0
        || cmd_timeout_ms <= 0
        || cfg.rpc_timeout_ms <= 0
        || cfg.reconnect_delay_ms <= 0
    {
        return Err(MotionError::runtime(
            "driver limits and timeouts must be finite and positive",
        ));
    }
    Ok(())
}

/// Loads and validates `DriverConfig` using an injected environment lookup and CLI argv slice
/// (`args` excludes argv[0], matching standard flag iteration from index 1).
pub fn load_config<F>(mut env_get: F, args: &[&str]) -> Result<DriverConfig, MotionError>
where
    F: FnMut(&str) -> Option<String>,
{
    let mut env_nonempty = |name: &str| -> Option<String> {
        env_get(name).filter(|v| !v.is_empty())
    };
    let env_string = |lookup: &mut dyn FnMut(&str) -> Option<String>,
                      name: &str,
                      fallback: &str|
     -> String { lookup(name).unwrap_or_else(|| fallback.to_string()) };
    let env_double = |lookup: &mut dyn FnMut(&str) -> Option<String>,
                      name: &str,
                      fallback: f64|
     -> Result<f64, MotionError> {
        match lookup(name) {
            Some(v) => parse_double(&v, name),
            None => Ok(fallback),
        }
    };
    let env_long = |lookup: &mut dyn FnMut(&str) -> Option<String>,
                    name: &str,
                    fallback: i64|
     -> Result<i64, MotionError> {
        match lookup(name) {
            Some(v) => parse_long(&v, name),
            None => Ok(fallback),
        }
    };
    let compat_env_double = |lookup: &mut dyn FnMut(&str) -> Option<String>,
                             canonical: &str,
                             compat: &str,
                             fallback: f64|
     -> Result<f64, MotionError> {
        if let Some(v) = lookup(canonical) {
            return parse_double(&v, canonical);
        }
        env_double(lookup, compat, fallback)
    };
    let compat_env_string = |lookup: &mut dyn FnMut(&str) -> Option<String>,
                             canonical: &str,
                             compat: &str|
     -> String {
        if let Some(v) = lookup(canonical) {
            return v;
        }
        lookup(compat).unwrap_or_default()
    };

    let mut cfg = DriverConfig {
        robot: env_string(&mut env_nonempty, "LINGTU_DRIVER_BACKEND", ""),
        stairs_up_profile: env_string(&mut env_nonempty, "LINGTU_DRIVER_STAIRS_UP_PROFILE", ""),
        stairs_down_profile: env_string(&mut env_nonempty, "LINGTU_DRIVER_STAIRS_DOWN_PROFILE", ""),
        domain_id: env_long(&mut env_nonempty, "LINGTU_DDS_DOMAIN_ID", 0)? as i32,
        network_interface: env_string(&mut env_nonempty, "LINGTU_DRIVER_NETWORK_INTERFACE", ""),
        tilt_limit_deg: env_double(&mut env_nonempty, "LINGTU_DRIVER_TILT_LIMIT_DEG", 30.0)?,
        pitch_tilt_limit_deg: match env_nonempty("LINGTU_DRIVER_PITCH_TILT_LIMIT_DEG") {
            Some(v) => Some(parse_double(&v, "LINGTU_DRIVER_PITCH_TILT_LIMIT_DEG")?),
            None => None,
        },
        host: env_string(&mut env_nonempty, "LINGTU_BRAINSTEM_HOST", "127.0.0.1"),
        port: checked_port(env_long(&mut env_nonempty, "LINGTU_BRAINSTEM_PORT", 13145)?)?,
        brainstem_tls: BrainstemTlsConfig {
            ca_file: compat_env_string(
                &mut env_nonempty,
                "LINGTU_DRIVER_TLS_CA_FILE",
                "LINGTU_BRAINSTEM_TLS_CA_FILE",
            ),
            certificate_file: compat_env_string(
                &mut env_nonempty,
                "LINGTU_DRIVER_TLS_CERT_FILE",
                "LINGTU_BRAINSTEM_TLS_CERT_FILE",
            ),
            private_key_file: compat_env_string(
                &mut env_nonempty,
                "LINGTU_DRIVER_TLS_KEY_FILE",
                "LINGTU_BRAINSTEM_TLS_KEY_FILE",
            ),
            server_name: compat_env_string(
                &mut env_nonempty,
                "LINGTU_DRIVER_TLS_SERVER_NAME",
                "LINGTU_BRAINSTEM_TLS_SERVER_NAME",
            ),
        },
        limits: Limits {
            max_linear_mps: compat_env_double(
                &mut env_nonempty,
                "LINGTU_DRIVER_MAX_LINEAR_MPS",
                "LINGTU_BRAINSTEM_MAX_LINEAR",
                1.0,
            )?,
            max_angular_rps: compat_env_double(
                &mut env_nonempty,
                "LINGTU_DRIVER_MAX_ANGULAR_RPS",
                "LINGTU_BRAINSTEM_MAX_ANGULAR",
                1.0,
            )?,
            command_timeout_ns: checked_milliseconds(
                compat_env_double(
                    &mut env_nonempty,
                    "LINGTU_DRIVER_CMD_TIMEOUT_MS",
                    "LINGTU_BRAINSTEM_CMD_TIMEOUT_MS",
                    200.0,
                )?,
                "command timeout",
            )? * 1_000_000,
        },
        poll_hz: env_double(&mut env_nonempty, "LINGTU_DRIVER_POLL_HZ", 100.0)?,
        rpc_timeout_ms: checked_milliseconds(
            env_double(&mut env_nonempty, "LINGTU_DRIVER_RPC_TIMEOUT_MS", 100.0)?,
            "RPC timeout",
        )?,
        reconnect_delay_ms: checked_milliseconds(
            env_double(&mut env_nonempty, "LINGTU_DRIVER_RECONNECT_MS", 1000.0)?,
            "reconnect delay",
        )?,
        status_file: env_string(
            &mut env_nonempty,
            "LINGTU_DRIVER_STATUS_FILE",
            "/dev/shm/lingtu/driver_status.json",
        ),
        help: false,
    };

    let mut stairs_up_explicit = env_nonempty("LINGTU_DRIVER_STAIRS_UP_PROFILE").is_some();
    let mut stairs_down_explicit = env_nonempty("LINGTU_DRIVER_STAIRS_DOWN_PROFILE").is_some();
    let mut i = 0;
    while i < args.len() {
        let arg = args[i];
        let next = |idx: &mut usize| -> Result<&str, MotionError> {
            if *idx + 1 >= args.len() {
                return Err(MotionError::runtime(format!("missing value for {arg}")));
            }
            *idx += 1;
            Ok(args[*idx])
        };
        match arg {
            "--stairs-up-profile" => {
                cfg.stairs_up_profile = next(&mut i)?.to_string();
                stairs_up_explicit = true;
            }
            "--stairs-down-profile" => {
                cfg.stairs_down_profile = next(&mut i)?.to_string();
                stairs_down_explicit = true;
            }
            "--robot" => cfg.robot = next(&mut i)?.to_string(),
            "--network-interface" => cfg.network_interface = next(&mut i)?.to_string(),
            "--domain-id" => cfg.domain_id = parse_long(next(&mut i)?, "domain id")? as i32,
            "--host" => cfg.host = next(&mut i)?.to_string(),
            "--port" => cfg.port = checked_port(parse_long(next(&mut i)?, "port")?)?,
            "--max-linear" => {
                cfg.limits.max_linear_mps = parse_double(next(&mut i)?, "max linear speed")?;
            }
            "--max-angular" => {
                cfg.limits.max_angular_rps = parse_double(next(&mut i)?, "max angular speed")?;
            }
            "--cmd-timeout-ms" => {
                cfg.limits.command_timeout_ns = checked_milliseconds(
                    parse_double(next(&mut i)?, "command timeout")?,
                    "command timeout",
                )? * 1_000_000;
            }
            "--poll-hz" => cfg.poll_hz = parse_double(next(&mut i)?, "poll rate")?,
            "--rpc-timeout-ms" => {
                cfg.rpc_timeout_ms =
                    checked_milliseconds(parse_double(next(&mut i)?, "RPC timeout")?, "RPC timeout")?;
            }
            "--reconnect-ms" => {
                cfg.reconnect_delay_ms = checked_milliseconds(
                    parse_double(next(&mut i)?, "reconnect delay")?,
                    "reconnect delay",
                )?;
            }
            "--status-file" => cfg.status_file = next(&mut i)?.to_string(),
            "--help" | "-h" => cfg.help = true,
            _ => return Err(MotionError::runtime(format!("unknown argument: {arg}"))),
        }
        i += 1;
    }

    if !cfg.help {
        if cfg.robot == "doso" {
            if !stairs_up_explicit && cfg.stairs_up_profile.is_empty() {
                cfg.stairs_up_profile = DEFAULT_DOSO_STAIRS_UP_PROFILE.to_string();
            }
            if !stairs_down_explicit && cfg.stairs_down_profile.is_empty() {
                cfg.stairs_down_profile = DEFAULT_DOSO_STAIRS_DOWN_PROFILE.to_string();
            }
        }
        validate_config(&cfg)?;
    }
    Ok(cfg)
}
