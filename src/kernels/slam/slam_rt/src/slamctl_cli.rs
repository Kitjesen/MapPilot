#![forbid(unsafe_code)]

//! Pure-Rust `slamctl` CLI parser, wire request builder, JSON formatter, and
//! Zenoh RPC runner ported from `src/localization/slam/cpp/slam_control.cpp`.

use std::fmt::Write;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::BusSession;

use crate::json_escape::json_escape;

pub const USAGE: &str = "\
usage: slamctl load-map PATH [--domain-id N] [--timeout-s SECONDS]
       slamctl relocalize --x X --y Y [--z Z] [--yaw YAW] [--domain-id N] [--timeout-s SECONDS]
       slamctl global-relocalize [--domain-id N] [--timeout-s SECONDS]
       slamctl status [--domain-id N] [--timeout-s SECONDS]
       slamctl track-against-map [--domain-id N] [--timeout-s SECONDS]
       slamctl pause-mapping|resume-mapping [--domain-id N]
       slamctl restore-mapping PATH [--x X --y Y --z Z --yaw YAW]
       slamctl start-odometry|start-mapping [--domain-id N]
       slamctl start-localization PATH [--x X --y Y --z Z --yaw YAW]";

#[derive(Clone, Debug, PartialEq)]
pub struct CliConfig {
    pub command: String,
    pub path: String,
    pub x: Option<f64>,
    pub y: Option<f64>,
    pub z: Option<f64>,
    pub yaw: Option<f64>,
    pub domain_id: i32,
    pub timeout_s: f64,
}

impl Default for CliConfig {
    fn default() -> Self {
        Self {
            command: String::new(),
            path: String::new(),
            x: None,
            y: None,
            z: None,
            yaw: None,
            domain_id: 0,
            timeout_s: 30.0,
        }
    }
}

pub fn normalized_command(command: &str) -> String {
    match command {
        "load" | "load-map" => "load_map".to_owned(),
        "relocalize-saved-map" | "relocalize_saved_map" => "relocalize".to_owned(),
        "global-relocalize" | "global_relocalize" => "global_relocalize".to_owned(),
        "status" | "query-status" | "query_status" => "query_status".to_owned(),
        "track-against-map" | "track_against_map" => "track_against_map".to_owned(),
        "pause-mapping"
        | "resume-mapping"
        | "restore-mapping"
        | "start-mapping"
        | "start-localization"
        | "start-odometry" => command.replace('-', "_"),
        other => other.to_owned(),
    }
}

fn is_supported_command(command: &str) -> bool {
    matches!(
        command,
        "load_map"
            | "relocalize"
            | "global_relocalize"
            | "query_status"
            | "track_against_map"
            | "pause_mapping"
            | "resume_mapping"
            | "restore_mapping"
            | "start_mapping"
            | "start_localization"
            | "start_odometry"
    )
}

fn accepts_positional_path(command: &str) -> bool {
    matches!(
        command,
        "load_map" | "restore_mapping" | "start_localization" | "relocalize" | "track_against_map"
    )
}

fn requires_map_path(command: &str) -> bool {
    matches!(command, "load_map" | "restore_mapping" | "start_localization")
}

/// Parse CLI arguments (excluding `argv[0]`), matching `slam_control.cpp::parseArgs`.
pub fn parse_args(args: &[String]) -> Result<CliConfig, String> {
    if args.is_empty() || args[0] == "--help" || args[0] == "-h" {
        return Err(USAGE.to_owned());
    }

    let mut cfg = CliConfig {
        command: normalized_command(&args[0]),
        ..CliConfig::default()
    };
    if !is_supported_command(&cfg.command) {
        return Err(format!("unsupported command: {}", cfg.command));
    }

    let mut i = 1usize;
    if i < args.len() && !args[i].starts_with("--") {
        if !accepts_positional_path(&cfg.command) {
            return Err(format!(
                "unexpected positional map path for command: {}",
                cfg.command
            ));
        }
        cfg.path = args[i].clone();
        i += 1;
    }
    if requires_map_path(&cfg.command) && cfg.path.is_empty() {
        return Err("missing map path".to_owned());
    }

    while i < args.len() {
        let arg = args[i].as_str();
        let next = |idx: &mut usize| -> Result<&str, String> {
            *idx += 1;
            args.get(*idx)
                .map(String::as_str)
                .ok_or_else(|| format!("missing value for {arg}"))
        };
        match arg {
            "--domain-id" => {
                let raw = next(&mut i)?;
                cfg.domain_id = raw
                    .parse::<i32>()
                    .map_err(|_| format!("invalid integer for --domain-id: {raw}"))?;
            }
            "--timeout-s" => {
                let raw = next(&mut i)?;
                cfg.timeout_s = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid number for --timeout-s: {raw}"))?;
            }
            "--x" => {
                let raw = next(&mut i)?;
                cfg.x = Some(
                    raw.parse::<f64>()
                        .map_err(|_| format!("invalid number for --x: {raw}"))?,
                );
            }
            "--y" => {
                let raw = next(&mut i)?;
                cfg.y = Some(
                    raw.parse::<f64>()
                        .map_err(|_| format!("invalid number for --y: {raw}"))?,
                );
            }
            "--z" => {
                let raw = next(&mut i)?;
                cfg.z = Some(
                    raw.parse::<f64>()
                        .map_err(|_| format!("invalid number for --z: {raw}"))?,
                );
            }
            "--yaw" => {
                let raw = next(&mut i)?;
                cfg.yaw = Some(
                    raw.parse::<f64>()
                        .map_err(|_| format!("invalid number for --yaw: {raw}"))?,
                );
            }
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }
    Ok(cfg)
}

pub fn typed_action(cfg: &CliConfig) -> &str {
    if cfg.command == "relocalize" {
        "seeded_relocalize"
    } else {
        cfg.command.as_str()
    }
}

pub fn engine_for_action(action: &str) -> &'static str {
    match action {
        "global_relocalize" => "bbs3d_gicp",
        "seeded_relocalize" => "seeded_gicp",
        _ => "auto",
    }
}

pub fn has_initial_pose(cfg: &CliConfig) -> bool {
    cfg.x.is_some() || cfg.y.is_some() || cfg.z.is_some() || cfg.yaw.is_some()
}

pub fn build_initial_pose(cfg: &CliConfig) -> msg::Pose {
    let (qz, qw) = match cfg.yaw {
        Some(yaw) => {
            let half_yaw = yaw * 0.5;
            (half_yaw.sin(), half_yaw.cos())
        }
        None => (0.0, 1.0),
    };
    msg::Pose {
        position: msg::Point {
            x: cfg.x.unwrap_or(0.0),
            y: cfg.y.unwrap_or(0.0),
            z: cfg.z.unwrap_or(0.0),
        },
        orientation: msg::Quaternion {
            x: 0.0,
            y: 0.0,
            z: qz,
            w: qw,
        },
    }
}

pub fn build_relocalization_request(cfg: &CliConfig, request_id: &str) -> msg::RelocalizationRequest {
    let action = typed_action(cfg);
    let engine = engine_for_action(action);
    msg::RelocalizationRequest {
        request_id: request_id.to_owned(),
        action: action.to_owned(),
        engine: engine.to_owned(),
        map_path: cfg.path.clone(),
        has_initial_pose: has_initial_pose(cfg),
        initial_pose: build_initial_pose(cfg),
        timeout_s: cfg.timeout_s,
    }
}

fn push_f64(out: &mut String, value: f64) {
    if value.is_finite() {
        let _ = write!(out, "{value}");
    } else {
        out.push_str("null");
    }
}

pub fn dds_pose_json(pose: &msg::Pose) -> String {
    let mut out = String::with_capacity(96);
    out.push_str("{\"x\":");
    push_f64(&mut out, pose.position.x);
    out.push_str(",\"y\":");
    push_f64(&mut out, pose.position.y);
    out.push_str(",\"z\":");
    push_f64(&mut out, pose.position.z);
    out.push_str(",\"qx\":");
    push_f64(&mut out, pose.orientation.x);
    out.push_str(",\"qy\":");
    push_f64(&mut out, pose.orientation.y);
    out.push_str(",\"qz\":");
    push_f64(&mut out, pose.orientation.z);
    out.push_str(",\"qw\":");
    push_f64(&mut out, pose.orientation.w);
    out.push('}');
    out
}

pub fn relocalization_response_json(
    response: &msg::RelocalizationResponse,
    cfg: &CliConfig,
) -> String {
    let mut json = String::with_capacity(512);
    let _ = write!(
        json,
        "{{\"schema_version\":\"lingtu.slam.relocalization_response.v1\",\
         \"request_id\":\"{}\",\
         \"action\":\"{}\",\
         \"engine\":\"{}\",\
         \"success\":{},\
         \"path\":\"{}\",\
         \"message\":\"{}\",\
         \"last_relocalization_message\":\"{}\",\
         \"quality\":",
        json_escape(&response.request_id),
        json_escape(&response.action),
        json_escape(&response.engine),
        response.success,
        json_escape(&cfg.path),
        json_escape(&response.message),
        json_escape(&response.message),
    );
    push_f64(&mut json, response.quality);
    json.push_str(",\"relocalization_quality\":");
    push_f64(&mut json, response.quality);
    let _ = write!(
        json,
        ",\"map_loaded\":{},\
         \"relocalization_state\":\"{}\",\
         \"relocalization_refine_backend\":\"{}\",\
         \"relocalization_refine_iterations\":{},\
         \"relocalization_refine_inliers\":{},\
         \"relocalization_refine_input_points\":{},\
         \"relocalization_refine_evaluated_points\":{},\
         \"relocalization_refine_support_ratio\":",
        response.map_loaded,
        json_escape(&response.state),
        json_escape(&response.refine_backend),
        response.refine_iterations,
        response.refine_inliers,
        response.refine_input_points,
        response.refine_evaluated_points,
    );
    push_f64(&mut json, response.refine_support_ratio);
    json.push_str(",\"relocalization_refine_overlap_inlier_ratio\":");
    push_f64(&mut json, response.refine_overlap_inlier_ratio);
    let _ = write!(
        json,
        ",\"relocalization_refine_converged\":{},\"relocalization_refine_pos_cov_trace\":",
        response.refine_converged,
    );
    push_f64(&mut json, response.refine_pos_cov_trace);
    let _ = write!(
        json,
        ",\"track_against_map_supported\":{},\
         \"track_against_map_enabled\":{},\
         \"track_against_map_failures\":{},\
         \"relocalization_map_body\":",
        response.track_against_map_supported,
        response.track_against_map_enabled,
        response.track_against_map_failures,
    );
    if response.has_map_body {
        json.push_str(&dds_pose_json(&response.map_body));
    } else {
        json.push_str("null");
    }
    json.push_str(",\"map_odom_tf\":");
    if response.has_map_odom {
        json.push_str("{\"valid\":true,\"frame_id\":\"map\",\"child_frame_id\":\"odom\",\"pose\":");
        json.push_str(&dds_pose_json(&response.map_odom));
        json.push('}');
    } else {
        json.push_str("null");
    }
    json.push_str(",\"source\":\"cpp_typed_dds\"}");
    json
}

pub fn make_request_id() -> String {
    let micros = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_micros() as u64)
        .unwrap_or(0);
    format!("slamctl-{micros}")
}

#[derive(Clone, Debug, PartialEq)]
pub enum RunOutcome {
    Responded {
        json: String,
        success: bool,
    },
    TimedOut,
}

impl RunOutcome {
    pub fn exit_code(&self) -> u8 {
        match self {
            Self::Responded { success: true, .. } => 0,
            Self::Responded { success: false, .. } => 3,
            Self::TimedOut => 4,
        }
    }
}

pub fn run_typed_relocalization_with_session(
    session: &BusSession,
    cfg: &CliConfig,
    request_id: &str,
) -> Result<RunOutcome, String> {
    let writer = session.declare_typed_publisher::<msg::RelocalizationRequest>(
        topics::SLAM_RELOCALIZATION_REQUEST.wire_key,
        topics::SLAM_RELOCALIZATION_REQUEST.qos,
    )?;
    let reader = session.declare_typed_subscriber::<msg::RelocalizationResponse>(
        topics::SLAM_RELOCALIZATION_RESPONSE.wire_key,
        topics::SLAM_RELOCALIZATION_RESPONSE.qos,
    )?;

    let request = build_relocalization_request(cfg, request_id);
    let timeout = if cfg.timeout_s.is_finite() && cfg.timeout_s > 0.0 {
        Duration::from_secs_f64(cfg.timeout_s)
    } else {
        Duration::ZERO
    };

    let discovery_budget = timeout.min(Duration::from_secs(2)).max(Duration::from_millis(300));
    let discovery_deadline = Instant::now() + discovery_budget;
    let mut matched = false;
    while Instant::now() < discovery_deadline {
        if writer.matched_subscribers() > 0 && reader.matched_publishers() > 0 {
            matched = true;
            break;
        }
        thread::sleep(Duration::from_millis(10));
    }
    if matched {
        // Allow Zenoh subscription routing to finish propagating after liveliness match.
        thread::sleep(Duration::from_millis(40));
    }

    writer
        .publish(&request)
        .map_err(|e| format!("zenoh publish(relocalization_request): {e}"))?;

    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        let remaining = deadline.saturating_duration_since(Instant::now());
        let slice = remaining.min(Duration::from_millis(50));
        if let Some((response, _)) = reader.wait_take(slice)? {
            if response.request_id != request_id {
                continue;
            }
            let json = relocalization_response_json(&response, cfg);
            return Ok(RunOutcome::Responded {
                json,
                success: response.success,
            });
        }
    }
    Ok(RunOutcome::TimedOut)
}

pub fn run_typed_relocalization_service(
    cfg: &CliConfig,
    request_id: &str,
) -> Result<RunOutcome, String> {
    let session = BusSession::open(cfg.domain_id, None)
        .map_err(|e| format!("zenoh session open failed: {e}"))?;
    run_typed_relocalization_with_session(&session, cfg, request_id)
}

#[cfg(test)]
mod tests {
    use serde_json::Value;

    use super::*;

    fn vec_args(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_owned()).collect()
    }

    #[test]
    fn normalizes_all_command_aliases() {
        let cases = [
            ("load", "load_map"),
            ("load-map", "load_map"),
            ("load_map", "load_map"),
            ("relocalize", "relocalize"),
            ("relocalize-saved-map", "relocalize"),
            ("relocalize_saved_map", "relocalize"),
            ("global-relocalize", "global_relocalize"),
            ("global_relocalize", "global_relocalize"),
            ("status", "query_status"),
            ("query-status", "query_status"),
            ("query_status", "query_status"),
            ("track-against-map", "track_against_map"),
            ("track_against_map", "track_against_map"),
            ("pause-mapping", "pause_mapping"),
            ("resume-mapping", "resume_mapping"),
            ("restore-mapping", "restore_mapping"),
            ("start-mapping", "start_mapping"),
            ("start-localization", "start_localization"),
            ("start-odometry", "start_odometry"),
        ];
        for (input, expected) in cases {
            assert_eq!(normalized_command(input), expected, "alias={input}");
        }
    }

    #[test]
    fn parses_cli_flags_and_rejects_invalid_invocations() {
        assert!(parse_args(&[]).unwrap_err().contains("usage: slamctl "));
        assert!(parse_args(&vec_args(&["--help"])).unwrap_err().contains("usage: slamctl "));
        assert!(parse_args(&vec_args(&["-h"])).unwrap_err().contains("usage: slamctl "));
        assert_eq!(
            parse_args(&vec_args(&["bogus"])).unwrap_err(),
            "unsupported command: bogus"
        );
        assert_eq!(
            parse_args(&vec_args(&["load-map"])).unwrap_err(),
            "missing map path"
        );
        assert_eq!(
            parse_args(&vec_args(&["restore-mapping"])).unwrap_err(),
            "missing map path"
        );
        assert_eq!(
            parse_args(&vec_args(&["start-localization"])).unwrap_err(),
            "missing map path"
        );
        assert_eq!(
            parse_args(&vec_args(&["status", "/tmp/map.pcd"])).unwrap_err(),
            "unexpected positional map path for command: query_status"
        );
        assert_eq!(
            parse_args(&vec_args(&["status", "--domain-id"])).unwrap_err(),
            "missing value for --domain-id"
        );
        assert_eq!(
            parse_args(&vec_args(&["status", "--bogus"])).unwrap_err(),
            "unknown argument: --bogus"
        );

        let reloc = parse_args(&vec_args(&[
            "relocalize-saved-map",
            "--x",
            "1.25",
            "--y",
            "-2.5",
            "--z",
            "0.45",
            "--yaw",
            "0.6",
            "--domain-id",
            "7",
            "--timeout-s",
            "12.5",
        ]))
        .expect("parse relocalize");
        assert_eq!(reloc.command, "relocalize");
        assert_eq!(typed_action(&reloc), "seeded_relocalize");
        assert_eq!(engine_for_action(typed_action(&reloc)), "seeded_gicp");
        assert_eq!(reloc.x, Some(1.25));
        assert_eq!(reloc.y, Some(-2.5));
        assert_eq!(reloc.z, Some(0.45));
        assert_eq!(reloc.yaw, Some(0.6));
        assert_eq!(reloc.domain_id, 7);
        assert_eq!(reloc.timeout_s, 12.5);

        let req = build_relocalization_request(&reloc, "req-1");
        assert!(req.has_initial_pose);
        assert_eq!(req.initial_pose.position.x, 1.25);
        assert!((req.initial_pose.orientation.z - 0.3_f64.sin()).abs() < 1e-12);
        assert!((req.initial_pose.orientation.w - 0.3_f64.cos()).abs() < 1e-12);

        let global = parse_args(&vec_args(&["global-relocalize"])).unwrap();
        let greq = build_relocalization_request(&global, "req-2");
        assert_eq!(greq.action, "global_relocalize");
        assert_eq!(greq.engine, "bbs3d_gicp");
        assert!(!greq.has_initial_pose);
        assert_eq!(greq.initial_pose.orientation.w, 1.0);
    }

    #[test]
    fn formats_relocalization_response_json_with_exact_schema_and_escaping() {
        let cfg = parse_args(&vec_args(&["load-map", "C:\\maps\\plant\"1\\map.pcd"])).unwrap();
        let response = msg::RelocalizationResponse {
            request_id: "slamctl-42".to_owned(),
            action: "load_map".to_owned(),
            engine: "auto".to_owned(),
            success: true,
            message: "loaded\n\"ok\"".to_owned(),
            quality: 0.92,
            map_loaded: true,
            has_map_body: true,
            map_body: msg::Pose {
                position: msg::Point {
                    x: 1.0,
                    y: 2.0,
                    z: 0.3,
                },
                orientation: msg::Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    w: 1.0,
                },
            },
            has_map_odom: true,
            map_odom: msg::Pose {
                position: msg::Point {
                    x: 0.1,
                    y: -0.2,
                    z: 0.0,
                },
                orientation: msg::Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    w: 1.0,
                },
            },
            state: "TRACKING".to_owned(),
            refine_backend: "small_gicp".to_owned(),
            refine_iterations: 8,
            refine_inliers: 140,
            refine_input_points: 300,
            refine_evaluated_points: 200,
            refine_support_ratio: 0.7,
            refine_overlap_inlier_ratio: 0.85,
            refine_converged: true,
            refine_pos_cov_trace: 0.04,
            track_against_map_supported: true,
            track_against_map_enabled: true,
            track_against_map_failures: 0,
        };

        let raw = relocalization_response_json(&response, &cfg);
        let parsed: Value = serde_json::from_str(&raw).expect("valid json");
        assert_eq!(
            parsed["schema_version"],
            "lingtu.slam.relocalization_response.v1"
        );
        assert_eq!(parsed["request_id"], "slamctl-42");
        assert_eq!(parsed["path"], "C:\\maps\\plant\"1\\map.pcd");
        assert_eq!(parsed["message"], "loaded\n\"ok\"");
        assert_eq!(parsed["last_relocalization_message"], "loaded\n\"ok\"");
        assert_eq!(parsed["success"], true);
        assert_eq!(parsed["quality"], 0.92);
        assert_eq!(parsed["relocalization_quality"], 0.92);
        assert_eq!(parsed["relocalization_map_body"]["x"], 1.0);
        assert_eq!(parsed["map_odom_tf"]["valid"], true);
        assert_eq!(parsed["map_odom_tf"]["frame_id"], "map");
        assert_eq!(parsed["map_odom_tf"]["child_frame_id"], "odom");
        assert_eq!(parsed["map_odom_tf"]["pose"]["y"], -0.2);
        assert_eq!(parsed["source"], "cpp_typed_dds");
    }
}
