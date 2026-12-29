//! CLI flag and environment variable parsing for `lingtu_gnss_dds`.

use lingtu_zenoh_bus::generated::topics;

use crate::ntrip::NtripConfig;
use crate::state::Origin;

pub const USAGE: &str = "\
usage: lingtu_gnss_dds [--device DEV] [--baud N]
                       [--domain-id N] [--frame-id FRAME]
                       [--fix-topic TOPIC] [--heading-topic TOPIC] [--status-topic TOPIC]
                       [--baseline-yaw-offset-deg DEG] [--time-offset-s SEC] [--init-um982 0|1]
                       [--ntrip-host HOST --ntrip-port PORT --ntrip-mount MOUNT
                        --ntrip-user USER --ntrip-password PASS --ntrip-gga-interval-s SEC]
                       [--publish-odom 0|1 --origin-lat LAT --origin-lon LON]";

#[derive(Debug, Clone, PartialEq)]
pub struct Config {
    pub device: String,
    pub baud: i32,
    pub timeout_ms: i32,
    pub domain_id: i32,
    pub frame_id: String,
    pub map_frame_id: String,
    pub status_file: String,
    pub fix_topic: String,
    pub heading_topic: String,
    pub status_topic: String,
    pub odom_topic: String,
    pub origin: Option<Origin>,
    pub publish_odom: bool,
    pub baseline_yaw_offset_deg: f64,
    pub time_offset_s: f64,
    pub init_um982: bool,
    pub ntrip: NtripConfig,
    pub max_samples: u64,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            device: "/dev/wtrtk980".to_owned(),
            baud: 115_200,
            timeout_ms: 1000,
            domain_id: 0,
            frame_id: "gnss_antenna".to_owned(),
            map_frame_id: "map".to_owned(),
            status_file: "/dev/shm/lingtu/gnss_status.json".to_owned(),
            fix_topic: topics::GNSS_FIX.wire_key.to_owned(),
            heading_topic: topics::GNSS_HEADING.wire_key.to_owned(),
            status_topic: topics::GNSS_STATUS.wire_key.to_owned(),
            odom_topic: topics::GNSS_ODOM.wire_key.to_owned(),
            origin: None,
            publish_odom: false,
            baseline_yaw_offset_deg: 0.0,
            time_offset_s: 0.0,
            init_um982: false,
            ntrip: NtripConfig::default(),
            max_samples: 0,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum CliOutcome {
    Run(Config),
    Help,
}

pub fn parse_bool(value: &str) -> bool {
    matches!(value, "1" | "true" | "TRUE" | "yes" | "on")
}

fn env_non_empty(get_env: &impl Fn(&str) -> Option<String>, name: &str) -> Option<String> {
    get_env(name).filter(|v| !v.is_empty())
}

fn env_i32(get_env: &impl Fn(&str) -> Option<String>, name: &str, fallback: i32) -> Result<i32, String> {
    match env_non_empty(get_env, name) {
        Some(raw) => raw
            .parse::<i32>()
            .map_err(|_| format!("invalid integer for {name}: {raw}")),
        None => Ok(fallback),
    }
}

fn env_f64(get_env: &impl Fn(&str) -> Option<String>, name: &str) -> Result<Option<f64>, String> {
    match env_non_empty(get_env, name) {
        Some(raw) => raw
            .parse::<f64>()
            .map(Some)
            .map_err(|_| format!("invalid float for {name}: {raw}")),
        None => Ok(None),
    }
}

pub fn parse_args<I, S>(args: I) -> Result<CliOutcome, String>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    parse_args_with_env(args, |name| std::env::var(name).ok())
}

pub fn parse_args_with_env<I, S, F>(args: I, get_env: F) -> Result<CliOutcome, String>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
    F: Fn(&str) -> Option<String>,
{
    let mut cfg = Config::default();

    if let Some(v) = env_non_empty(&get_env, "LINGTU_GNSS_DEVICE") {
        cfg.device = v;
    }
    cfg.baud = env_i32(&get_env, "LINGTU_GNSS_BAUD", cfg.baud)?;
    cfg.timeout_ms = env_i32(&get_env, "LINGTU_GNSS_TIMEOUT_MS", cfg.timeout_ms)?;
    cfg.domain_id = env_i32(&get_env, "LINGTU_DDS_DOMAIN_ID", cfg.domain_id)?;
    if let Some(v) = env_non_empty(&get_env, "LINGTU_GNSS_FRAME_ID") {
        cfg.frame_id = v;
    }
    if let Some(v) = env_non_empty(&get_env, "LINGTU_GNSS_MAP_FRAME_ID") {
        cfg.map_frame_id = v;
    }
    if let Some(v) = env_non_empty(&get_env, "LINGTU_GNSS_STATUS_FILE") {
        cfg.status_file = v;
    }
    if let Some(v) = env_non_empty(&get_env, "LINGTU_GNSS_FIX_TOPIC") {
        cfg.fix_topic = v;
    }
    if let Some(v) = env_non_empty(&get_env, "LINGTU_GNSS_HEADING_TOPIC") {
        cfg.heading_topic = v;
    }
    if let Some(v) = env_non_empty(&get_env, "LINGTU_GNSS_STATUS_TOPIC") {
        cfg.status_topic = v;
    }
    if let Some(v) = env_non_empty(&get_env, "LINGTU_GNSS_ODOM_TOPIC") {
        cfg.odom_topic = v;
    }
    if let Some(v) = env_non_empty(&get_env, "LINGTU_GNSS_PUBLISH_ODOM") {
        cfg.publish_odom = parse_bool(&v);
    }
    if let Some(v) = env_f64(&get_env, "LINGTU_GNSS_BASELINE_YAW_OFFSET_DEG")? {
        cfg.baseline_yaw_offset_deg = v;
    }
    if let Some(v) = env_f64(&get_env, "LINGTU_GNSS_TIME_OFFSET_S")? {
        cfg.time_offset_s = v;
    }
    if let Some(v) = env_non_empty(&get_env, "LINGTU_GNSS_INIT_UM982") {
        cfg.init_um982 = parse_bool(&v);
    }
    if let Some(v) = env_non_empty(&get_env, "LINGTU_NTRIP_HOST") {
        cfg.ntrip.host = v;
    }
    let ntrip_port = env_i32(&get_env, "LINGTU_NTRIP_PORT", i32::from(cfg.ntrip.port))?;
    if !(1..=65535).contains(&ntrip_port) {
        return Err(format!("invalid LINGTU_NTRIP_PORT: {ntrip_port}"));
    }
    cfg.ntrip.port = ntrip_port as u16;
    if let Some(v) = env_non_empty(&get_env, "LINGTU_NTRIP_MOUNT")
        .or_else(|| env_non_empty(&get_env, "LINGTU_NTRIP_MOUNTPOINT"))
    {
        cfg.ntrip.mountpoint = v;
    }
    if let Some(v) = env_non_empty(&get_env, "LINGTU_NTRIP_USER") {
        cfg.ntrip.username = v;
    }
    if let Some(v) = env_non_empty(&get_env, "LINGTU_NTRIP_PASSWORD") {
        cfg.ntrip.password = v;
    }
    if let Some(v) = env_f64(&get_env, "LINGTU_NTRIP_GGA_INTERVAL_S")? {
        if !v.is_finite() || v <= 0.0 {
            return Err(format!("invalid LINGTU_NTRIP_GGA_INTERVAL_S: {v}"));
        }
        cfg.ntrip.gga_interval_s = v;
    }
    let mut origin_lat = env_f64(&get_env, "LINGTU_GNSS_ORIGIN_LAT")?;
    let mut origin_lon = env_f64(&get_env, "LINGTU_GNSS_ORIGIN_LON")?;
    let mut origin_alt = env_f64(&get_env, "LINGTU_GNSS_ORIGIN_ALT")?;

    let items: Vec<String> = args.into_iter().map(|s| s.as_ref().to_owned()).collect();
    let mut i = 0;
    while i < items.len() {
        let arg = items[i].as_str();
        let next = |idx: &mut usize, flag: &str| -> Result<String, String> {
            if *idx + 1 >= items.len() {
                return Err(format!("missing value for {flag}"));
            }
            *idx += 1;
            Ok(items[*idx].clone())
        };
        match arg {
            "--device" => cfg.device = next(&mut i, arg)?,
            "--baud" => {
                let raw = next(&mut i, arg)?;
                cfg.baud = raw
                    .parse::<i32>()
                    .map_err(|_| format!("invalid value for --baud: {raw}"))?;
            }
            "--timeout-ms" => {
                let raw = next(&mut i, arg)?;
                cfg.timeout_ms = raw
                    .parse::<i32>()
                    .map_err(|_| format!("invalid value for --timeout-ms: {raw}"))?;
            }
            "--domain-id" | "--domain" => {
                let raw = next(&mut i, arg)?;
                cfg.domain_id = raw
                    .parse::<i32>()
                    .map_err(|_| format!("invalid value for {arg}: {raw}"))?;
            }
            "--frame-id" => cfg.frame_id = next(&mut i, arg)?,
            "--map-frame-id" => cfg.map_frame_id = next(&mut i, arg)?,
            "--status-file" => cfg.status_file = next(&mut i, arg)?,
            "--fix-topic" => cfg.fix_topic = next(&mut i, arg)?,
            "--heading-topic" => cfg.heading_topic = next(&mut i, arg)?,
            "--status-topic" => cfg.status_topic = next(&mut i, arg)?,
            "--odom-topic" => cfg.odom_topic = next(&mut i, arg)?,
            "--baseline-yaw-offset-deg" => {
                let raw = next(&mut i, arg)?;
                cfg.baseline_yaw_offset_deg = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid value for {arg}: {raw}"))?;
            }
            "--time-offset-s" => {
                let raw = next(&mut i, arg)?;
                cfg.time_offset_s = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid value for {arg}: {raw}"))?;
            }
            "--init-um982" => {
                if items.get(i + 1).is_some_and(|v| !v.starts_with('-')) {
                    let raw = next(&mut i, arg)?;
                    cfg.init_um982 = parse_bool(&raw);
                } else {
                    cfg.init_um982 = true;
                }
            }
            "--ntrip-host" => cfg.ntrip.host = next(&mut i, arg)?,
            "--ntrip-port" => {
                let raw = next(&mut i, arg)?;
                cfg.ntrip.port = raw
                    .parse::<u16>()
                    .map_err(|_| format!("invalid value for {arg}: {raw}"))?;
            }
            "--ntrip-mount" => cfg.ntrip.mountpoint = next(&mut i, arg)?,
            "--ntrip-user" => cfg.ntrip.username = next(&mut i, arg)?,
            "--ntrip-password" => cfg.ntrip.password = next(&mut i, arg)?,
            "--ntrip-gga-interval-s" => {
                let raw = next(&mut i, arg)?;
                let val = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid value for {arg}: {raw}"))?;
                if !val.is_finite() || val <= 0.0 {
                    return Err(format!("invalid value for {arg}: {raw}"));
                }
                cfg.ntrip.gga_interval_s = val;
            }
            "--origin-lat" => {
                let raw = next(&mut i, arg)?;
                let val = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid value for --origin-lat: {raw}"))?;
                origin_lat = Some(val);
            }
            "--origin-lon" => {
                let raw = next(&mut i, arg)?;
                let val = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid value for --origin-lon: {raw}"))?;
                origin_lon = Some(val);
            }
            "--origin-alt" => {
                let raw = next(&mut i, arg)?;
                let val = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid value for --origin-alt: {raw}"))?;
                origin_alt = Some(val);
            }
            "--publish-odom" => {
                let raw = next(&mut i, arg)?;
                cfg.publish_odom = parse_bool(&raw);
            }
            "--max-samples" => {
                let raw = next(&mut i, arg)?;
                cfg.max_samples = raw
                    .parse::<u64>()
                    .map_err(|_| format!("invalid value for --max-samples: {raw}"))?;
            }
            "--help" | "-h" => return Ok(CliOutcome::Help),
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }

    if origin_lat.is_some() ^ origin_lon.is_some() {
        return Err("both --origin-lat and --origin-lon must be provided together".to_owned());
    }
    if let (Some(lat), Some(lon)) = (origin_lat, origin_lon) {
        cfg.origin = Some(Origin {
            latitude_deg: lat,
            longitude_deg: lon,
            altitude_m: origin_alt.unwrap_or(0.0),
        });
    }
    if cfg.publish_odom && cfg.origin.is_none() {
        return Err("GNSS odometry requires --origin-lat and --origin-lon".to_owned());
    }
    Ok(CliOutcome::Run(cfg))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    // Verifies all flags used by run_gnss_dds.sh parse into Config.
    #[test]
    fn parse_cli_flags() {
        let env: HashMap<&str, &str> = HashMap::new();
        let outcome = parse_args_with_env(
            [
                "--device",
                "/dev/ttyUSB0",
                "--baud",
                "230400",
                "--timeout-ms",
                "750",
                "--domain-id",
                "7",
                "--frame-id",
                "gps_link",
                "--map-frame-id",
                "world",
                "--status-file",
                "/tmp/gnss.json",
                "--fix-topic",
                "rt/custom/fix",
                "--status-topic",
                "rt/custom/status",
                "--odom-topic",
                "rt/custom/odom",
                "--publish-odom",
                "1",
                "--origin-lat",
                "31.23",
                "--origin-lon",
                "121.47",
                "--origin-alt",
                "12.5",
                "--max-samples",
                "42",
            ],
            |k| env.get(k).map(|v| (*v).to_owned()),
        )
        .unwrap();

        let CliOutcome::Run(cfg) = outcome else {
            panic!("expected Run");
        };
        assert_eq!(cfg.device, "/dev/ttyUSB0");
        assert_eq!(cfg.baud, 230_400);
        assert_eq!(cfg.timeout_ms, 750);
        assert_eq!(cfg.domain_id, 7);
        assert_eq!(cfg.frame_id, "gps_link");
        assert_eq!(cfg.map_frame_id, "world");
        assert_eq!(cfg.status_file, "/tmp/gnss.json");
        assert_eq!(cfg.fix_topic, "rt/custom/fix");
        assert_eq!(cfg.status_topic, "rt/custom/status");
        assert_eq!(cfg.odom_topic, "rt/custom/odom");
        assert!(cfg.publish_odom);
        assert_eq!(
            cfg.origin,
            Some(Origin {
                latitude_deg: 31.23,
                longitude_deg: 121.47,
                altitude_m: 12.5,
            })
        );
        assert_eq!(cfg.max_samples, 42);
    }

    // Verifies env fallback, --domain alias, --help outcome, and validation errors.
    #[test]
    fn parse_env_and_help() {
        let env: HashMap<&str, &str> = HashMap::from([
            ("LINGTU_GNSS_DEVICE", "/dev/ttyACM0"),
            ("LINGTU_DDS_DOMAIN_ID", "3"),
            ("LINGTU_GNSS_ORIGIN_LAT", "48.1"),
            ("LINGTU_GNSS_ORIGIN_LON", "11.5"),
            ("LINGTU_GNSS_PUBLISH_ODOM", "true"),
        ]);
        let CliOutcome::Run(cfg) =
            parse_args_with_env(["--domain", "9"], |k| env.get(k).map(|v| (*v).to_owned()))
                .unwrap()
        else {
            panic!("expected Run");
        };
        assert_eq!(cfg.device, "/dev/ttyACM0");
        assert_eq!(cfg.domain_id, 9);
        assert!(cfg.publish_odom);
        assert_eq!(cfg.origin.unwrap().altitude_m, 0.0);

        let help = parse_args_with_env(["--help"], |_| None).unwrap();
        assert_eq!(help, CliOutcome::Help);

        let missing_origin = parse_args_with_env(["--publish-odom", "1"], |_| None);
        assert!(missing_origin.unwrap_err().contains("--origin-lat"));

        let unknown = parse_args_with_env(["--bogus"], |_| None);
        assert!(unknown.unwrap_err().contains("unknown argument"));

        let missing_val = parse_args_with_env(["--baud"], |_| None);
        assert!(missing_val.unwrap_err().contains("missing value"));
    }

    // Verifies UM982 and NTRIP flags emitted by run_gnss_dds.sh and LINGTU_NTRIP_MOUNT env.
    #[test]
    fn parse_um982_and_ntrip_flags() {
        let env: HashMap<&str, &str> = HashMap::from([
            ("LINGTU_NTRIP_HOST", "rtk.ntrip.qxwz.com"),
            ("LINGTU_NTRIP_PORT", "8002"),
            ("LINGTU_NTRIP_MOUNT", "AUTO"),
            ("LINGTU_NTRIP_USER", "env_user"),
            ("LINGTU_NTRIP_PASSWORD", "env_pass"),
            ("LINGTU_NTRIP_GGA_INTERVAL_S", "4.5"),
        ]);
        let CliOutcome::Run(from_env) =
            parse_args_with_env(Vec::<&str>::new(), |k| env.get(k).map(|v| (*v).to_owned()))
                .unwrap()
        else {
            panic!("expected Run");
        };
        assert!(from_env.ntrip.is_enabled());
        assert_eq!(from_env.ntrip.host, "rtk.ntrip.qxwz.com");
        assert_eq!(from_env.ntrip.port, 8002);
        assert_eq!(from_env.ntrip.mountpoint, "AUTO");
        assert_eq!(from_env.ntrip.username, "env_user");
        assert_eq!(from_env.ntrip.password, "env_pass");
        assert_eq!(from_env.ntrip.gga_interval_s, 4.5);

        let CliOutcome::Run(from_cli) = parse_args_with_env(
            [
                "--device",
                "/dev/rtk",
                "--heading-topic",
                "rt/gnss/heading",
                "--baseline-yaw-offset-deg",
                "-90.0",
                "--time-offset-s",
                "0.01",
                "--init-um982",
                "1",
                "--ntrip-host",
                "caster.example.com",
                "--ntrip-port",
                "2101",
                "--ntrip-mount",
                "RTCM33_GRCE",
                "--ntrip-user",
                "cli_user",
                "--ntrip-password",
                "cli_pass",
                "--ntrip-gga-interval-s",
                "5",
            ],
            |_| None,
        )
        .unwrap() else {
            panic!("expected Run");
        };
        assert_eq!(from_cli.device, "/dev/rtk");
        assert_eq!(from_cli.heading_topic, "rt/gnss/heading");
        assert_eq!(from_cli.baseline_yaw_offset_deg, -90.0);
        assert_eq!(from_cli.time_offset_s, 0.01);
        assert!(from_cli.init_um982);
        assert_eq!(from_cli.ntrip.host, "caster.example.com");
        assert_eq!(from_cli.ntrip.port, 2101);
        assert_eq!(from_cli.ntrip.mountpoint, "RTCM33_GRCE");
        assert_eq!(from_cli.ntrip.username, "cli_user");
        assert_eq!(from_cli.ntrip.password, "cli_pass");
        assert_eq!(from_cli.ntrip.gga_interval_s, 5.0);

        // Bare --init-um982 flag before another option also enables init cleanly.
        let CliOutcome::Run(bare) =
            parse_args_with_env(["--init-um982", "--baud", "115200"], |_| None).unwrap()
        else {
            panic!("expected Run");
        };
        assert!(bare.init_um982);
        assert_eq!(bare.baud, 115_200);

        let bad_gga = parse_args_with_env(["--ntrip-gga-interval-s", "0"], |_| None);
        assert!(bad_gga.unwrap_err().contains("--ntrip-gga-interval-s"));
    }
}
