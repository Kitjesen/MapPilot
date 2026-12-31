//! Pure-Rust `lingtu_nav_control` CLI replacing C++ `src/nav/cpp/endpoint/tools/navctl.cpp`
//! (1,417 lines). Speaks native Zenoh CDR messages directly via `lingtu_nav_rt::client`.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::thread;
use std::time::{Duration, Instant};

use lingtu_nav_rt::client::{make_request_id, now_header, now_unix_ns, NavClient};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::BusSession;
use serde_json::json;

fn print_usage() {
    println!(
        "\
usage: lingtu_nav_control <command> [args] [options]

Pure-Rust Zenoh navigation control CLI.

commands:
  goal X Y [Z YAW]                 Send navigation goal
  cancel TASK_ID [REASON]          Cancel active navigation task
  stop [REASON]                    Request controlled zero-speed stop
  estop [REASON]                   Assert emergency stop
  clear-estop [REASON]             Clear emergency stop
  resume [REASON]                  Resume autonomy
  mode <autonomy|teleop|teleop_avoid> [MAP_ID]
  explore <start|pause|resume|stop> RUN_ID SESSION_ID [REASON]
  geofence add NAME X1 Y1 X2 Y2 X3 Y3 [X Y ...]
  geofence <remove|enable|disable> NAME
  geofence <clear|list>
  operator-motion VX VY WZ [--duration-s S] [--rate-hz HZ] [--ready-file PATH]
  clear <map|cloud|all>            Trigger map/cloud clearing
  instruction TEXT                 Publish semantic instruction
  state                            Read live /nav/state snapshot

common options:
  --domain-id N     Zenoh/DDS domain id (default: LINGTU_DDS_DOMAIN_ID or 0)
  --request-id ID   Explicit idempotency request id
  --task-id ID      Explicit task id (for goal)
  --ready-file PATH Write admission marker after operator-motion CLAIM ACK
  --timeout-ms N    ACK deadline in ms (default: 3000)"
    );
}

struct CommonFlags {
    domain_id: u32,
    request_id: String,
    task_id: String,
    timeout_ms: u64,
    duration_s: f64,
    rate_hz: f64,
    source_id: String,
    lease_ttl_ms: u32,
    freshness_budget_ms: u32,
    continue_motion: bool,
    acceptance_radius_m: f64,
    max_speed_mps: f64,
    ready_file: Option<PathBuf>,
}

fn parse_common(args: &[String]) -> Result<(Vec<String>, CommonFlags), String> {
    let default_domain = env::var("LINGTU_DDS_DOMAIN_ID")
        .ok()
        .filter(|s| !s.is_empty())
        .or_else(|| env::var("LINGTU_DDS_DOMAIN").ok().filter(|s| !s.is_empty()))
        .or_else(|| env::var("CYCLONEDDS_DOMAIN_ID").ok().filter(|s| !s.is_empty()))
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    let mut flags = CommonFlags {
        domain_id: default_domain,
        request_id: String::new(),
        task_id: String::new(),
        timeout_ms: 3000,
        duration_s: 0.5,
        rate_hz: 20.0,
        source_id: "lingtu-nav-control".into(),
        lease_ttl_ms: 1000,
        freshness_budget_ms: 350,
        continue_motion: false,
        acceptance_radius_m: 0.0,
        max_speed_mps: 0.0,
        ready_file: None,
    };
    let mut pos = Vec::new();
    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("{a} requires a value"))
        };
        match a {
            "--domain-id" | "--domain" => {
                flags.domain_id = next(&mut i)?
                    .parse()
                    .map_err(|_| "--domain-id is invalid".to_owned())?;
            }
            "--request-id" => flags.request_id = next(&mut i)?,
            "--task-id" => flags.task_id = next(&mut i)?,
            "--timeout-ms" => {
                flags.timeout_ms = next(&mut i)?
                    .parse()
                    .map_err(|_| "--timeout-ms is invalid".to_owned())?;
            }
            "--duration-s" => {
                flags.duration_s = next(&mut i)?
                    .parse()
                    .map_err(|_| "--duration-s is invalid".to_owned())?;
            }
            "--rate-hz" => {
                flags.rate_hz = next(&mut i)?
                    .parse()
                    .map_err(|_| "--rate-hz is invalid".to_owned())?;
            }
            "--source-id" => flags.source_id = next(&mut i)?,
            "--lease-ttl-ms" => {
                flags.lease_ttl_ms = next(&mut i)?
                    .parse()
                    .map_err(|_| "--lease-ttl-ms is invalid".to_owned())?;
            }
            "--freshness-budget-ms" => {
                flags.freshness_budget_ms = next(&mut i)?
                    .parse()
                    .map_err(|_| "--freshness-budget-ms is invalid".to_owned())?;
            }
            "--continue-motion" => {
                flags.continue_motion = true;
            }
            "--acceptance-radius" | "--acceptance-radius-m" => {
                flags.acceptance_radius_m = parse_f64(&next(&mut i)?, a)?;
            }
            "--max-speed-mps" => {
                flags.max_speed_mps = parse_f64(&next(&mut i)?, a)?;
            }
            "--ready-file" => {
                let raw_path = next(&mut i)?;
                if raw_path.trim().is_empty() {
                    return Err("--ready-file requires a non-empty path".to_owned());
                }
                flags.ready_file = Some(PathBuf::from(raw_path));
            }
            _ => pos.push(args[i].clone()),
        }
        i += 1;
    }
    Ok((pos, flags))
}

fn write_ready_marker(path: &Path) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create ready-file directory: {e}"))?;
        }
    }
    let tmp = path.with_extension(format!("tmp.{}", std::process::id()));
    fs::write(&tmp, "ready\n").map_err(|e| format!("failed to write ready-file: {e}"))?;
    fs::rename(&tmp, path).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        format!("failed to commit ready-file: {e}")
    })
}

#[allow(clippy::too_many_arguments)]
fn run_operator_motion(
    domain_id: u32,
    vx: f64,
    vy: f64,
    wz: f64,
    duration_s: f64,
    rate_hz: f64,
    source_id: &str,
    lease_ttl_ms: u32,
    freshness_budget_ms: u32,
    ready_file: Option<&Path>,
    timeout: Duration,
) -> Result<u64, String> {
    let session = BusSession::open(domain_id as i32, None)?;
    let ctrl_pub = session.declare_typed_publisher::<msg::OperatorMotionControl>(
        topics::OPERATOR_MOTION_CONTROL.wire_key,
        topics::OPERATOR_MOTION_CONTROL.qos,
    )?;
    let sample_pub = session.declare_typed_publisher::<msg::OperatorMotionSample>(
        topics::OPERATOR_MOTION_SAMPLE.wire_key,
        topics::OPERATOR_MOTION_SAMPLE.qos,
    )?;
    let ack_sub = session.declare_typed_subscriber::<msg::OperatorMotionAck>(
        topics::OPERATOR_MOTION_ACK.wire_key,
        topics::OPERATOR_MOTION_ACK.qos,
    )?;

    let epoch = now_unix_ns().max(1);
    let claim_id = make_request_id("op-claim");
    let claim = msg::OperatorMotionControl {
        header: now_header("base_link"),
        source_id: source_id.to_owned(),
        source_epoch: epoch,
        source_sequence: 1,
        request_id: claim_id.clone(),
        action: enums::OperatorMotionAction::CLAIM,
        lease_ttl_ms,
        reason: "lingtu_nav_control operator-motion".into(),
    };
    let dl = Instant::now() + timeout;
    let mut claimed = false;
    let mut next_pub = Instant::now();
    while Instant::now() < dl {
        if Instant::now() >= next_pub {
            ctrl_pub.publish(&claim)?;
            next_pub = Instant::now() + Duration::from_millis(100);
        }
        if let Some((ack, _)) = ack_sub.wait_take(Duration::from_millis(20))? {
            if ack.request_id == claim_id {
                if !ack.accepted {
                    return Err(format!("operator-motion claim rejected: {}", ack.reason));
                }
                claimed = true;
                break;
            }
        }
    }
    if !claimed {
        return Err("operator-motion claim timed out".into());
    }

    let publish_release = |seq: u64| {
        let rel_id = make_request_id("op-rel");
        let _ = ctrl_pub.publish(&msg::OperatorMotionControl {
            header: now_header("base_link"),
            source_id: source_id.to_owned(),
            source_epoch: epoch,
            source_sequence: seq,
            request_id: rel_id.clone(),
            action: enums::OperatorMotionAction::RELEASE,
            lease_ttl_ms: 0,
            reason: "lingtu_nav_control done".into(),
        });
        let rel_dl = Instant::now() + Duration::from_millis(200);
        while Instant::now() < rel_dl {
            if let Ok(Some((ack, _))) = ack_sub.wait_take(Duration::from_millis(20)) {
                if ack.request_id == rel_id {
                    break;
                }
            }
        }
    };

    if let Some(path) = ready_file {
        if let Err(err) = write_ready_marker(path) {
            publish_release(2);
            return Err(err);
        }
    }

    let period = Duration::from_secs_f64(1.0 / rate_hz.max(1.0));
    let end = Instant::now() + Duration::from_secs_f64(duration_s.max(0.05));
    let mut seq = 2u64;
    let mut sent = 0u64;
    while Instant::now() < end {
        let sample = msg::OperatorMotionSample {
            header: now_header("base_link"),
            source_id: source_id.to_owned(),
            source_epoch: epoch,
            source_sequence: seq,
            request_id: format!("op-sample-{seq}"),
            deadman: true,
            manual_mode: false,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: vx, y: vy, z: 0.0 },
                angular: msg::Vector3 { x: 0.0, y: 0.0, z: wz },
            },
            freshness_budget_ms,
            source_stamp_ns: now_unix_ns(),
        };
        sample_pub.publish(&sample)?;
        seq += 1;
        sent += 1;
        let rem = end.saturating_duration_since(Instant::now());
        if rem.is_zero() {
            break;
        }
        thread::sleep(period.min(rem));
    }

    publish_release(seq);
    Ok(sent)
}

fn parse_f64(s: &str, name: &str) -> Result<f64, String> {
    let v: f64 = s.parse().map_err(|_| format!("invalid {name}: {s}"))?;
    if !v.is_finite() {
        return Err(format!("non-finite {name}: {s}"));
    }
    Ok(v)
}

fn print_nav_ack(ack: &msg::NavigationCommandAck) -> ExitCode {
    println!(
        "{}",
        json!({
            "accepted": ack.accepted,
            "duplicate": ack.duplicate,
            "kind": ack.kind,
            "task_id": ack.task_id,
            "request_id": ack.request_id,
            "reason": ack.reason,
        })
    );
    if ack.accepted {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(2)
    }
}

pub fn run_cli() -> ExitCode {
    let raw: Vec<String> = env::args().skip(1).collect();
    if raw.is_empty() || raw[0] == "-h" || raw[0] == "--help" {
        print_usage();
        return if raw.is_empty() {
            ExitCode::from(2)
        } else {
            ExitCode::SUCCESS
        };
    }

    let cmd = raw[0].as_str();
    let (pos, flags) = match parse_common(&raw[1..]) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("lingtu_nav_control: {e}");
            return ExitCode::from(2);
        }
    };
    let timeout = Duration::from_millis(flags.timeout_ms.max(100));

    if matches!(cmd, "operator-motion" | "teleop") {
        if pos.len() < 3 {
            eprintln!("lingtu_nav_control: {cmd} requires VX VY WZ");
            return ExitCode::from(2);
        }
        let res = (|| -> Result<u64, String> {
            let vx = parse_f64(&pos[0], "VX")?;
            let vy = parse_f64(&pos[1], "VY")?;
            let wz = parse_f64(&pos[2], "WZ")?;
            run_operator_motion(
                flags.domain_id,
                vx,
                vy,
                wz,
                flags.duration_s,
                flags.rate_hz,
                &flags.source_id,
                flags.lease_ttl_ms,
                flags.freshness_budget_ms,
                flags.ready_file.as_deref(),
                timeout,
            )
        })();
        return match res {
            Ok(sent) => {
                println!("{}", json!({"ok": true, "samples_sent": sent}));
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("lingtu_nav_control: {e}");
                ExitCode::from(3)
            }
        };
    }

    let client = match NavClient::open(flags.domain_id, "lingtu-nav-control") {
        Ok(c) => c,
        Err(e) => {
            eprintln!("lingtu_nav_control: {e}");
            return ExitCode::from(3);
        }
    };

    match cmd {
        "goal" => {
            if pos.len() < 2 {
                eprintln!("lingtu_nav_control: goal requires X Y [Z YAW]");
                return ExitCode::from(2);
            }
            let res = (|| -> Result<msg::NavigationCommandAck, String> {
                let x = parse_f64(&pos[0], "X")?;
                let y = parse_f64(&pos[1], "Y")?;
                let z = if pos.len() >= 3 { parse_f64(&pos[2], "Z")? } else { 0.0 };
                let yaw = if pos.len() >= 4 {
                    Some(parse_f64(&pos[3], "YAW")?)
                } else {
                    None
                };
                client.send_goal_with_options(
                    x,
                    y,
                    z,
                    yaw,
                    &flags.task_id,
                    &flags.request_id,
                    flags.continue_motion,
                    flags.acceptance_radius_m,
                    flags.max_speed_mps,
                    timeout,
                )
            })();
            match res {
                Ok(ack) => print_nav_ack(&ack),
                Err(e) => {
                    eprintln!("lingtu_nav_control: {e}");
                    ExitCode::from(3)
                }
            }
        }
        "cancel" => {
            if pos.is_empty() {
                eprintln!("lingtu_nav_control: cancel requires TASK_ID");
                return ExitCode::from(2);
            }
            let reason = pos.get(1).map(String::as_str).unwrap_or("operator cancel");
            match client.send_simple(
                enums::NavigationCommandKind::TASK_CANCEL,
                &pos[0],
                reason,
                &flags.request_id,
                timeout,
            ) {
                Ok(ack) => print_nav_ack(&ack),
                Err(e) => {
                    eprintln!("lingtu_nav_control: {e}");
                    ExitCode::from(3)
                }
            }
        }
        "stop" | "estop" | "clear-estop" | "resume" => {
            let kind = match cmd {
                "stop" => enums::NavigationCommandKind::STOP,
                "estop" => enums::NavigationCommandKind::ESTOP,
                "clear-estop" => enums::NavigationCommandKind::CLEAR_ESTOP,
                _ => enums::NavigationCommandKind::RESUME_AUTONOMY,
            };
            let reason = pos.first().map(String::as_str).unwrap_or(cmd);
            match client.send_simple(kind, "", reason, &flags.request_id, timeout) {
                Ok(ack) => print_nav_ack(&ack),
                Err(e) => {
                    eprintln!("lingtu_nav_control: {e}");
                    ExitCode::from(3)
                }
            }
        }
        "mode" => {
            let Some(m) = pos.first().map(String::as_str) else {
                eprintln!("lingtu_nav_control: mode requires autonomy|teleop|teleop_avoid");
                return ExitCode::from(2);
            };
            let mode_id = match m {
                "autonomy" | "nav" => enums::NavigationControlMode::AUTONOMY,
                "teleop" => enums::NavigationControlMode::TELEOP,
                "teleop_avoid" => enums::NavigationControlMode::TELEOP_AVOID,
                other => {
                    eprintln!("lingtu_nav_control: unknown mode {other}");
                    return ExitCode::from(2);
                }
            };
            let map_id = pos.get(1).map(String::as_str).unwrap_or("");
            match client.configure_mode(mode_id, map_id, "cli mode switch", &flags.request_id, timeout) {
                Ok(ack) => print_nav_ack(&ack),
                Err(e) => {
                    eprintln!("lingtu_nav_control: {e}");
                    ExitCode::from(3)
                }
            }
        }
        "explore" => {
            if pos.len() < 3 {
                eprintln!("lingtu_nav_control: explore requires <start|pause|resume|stop> RUN_ID SESSION_ID");
                return ExitCode::from(2);
            }
            let kind = match pos[0].as_str() {
                "start" => enums::ExplorationCommandKind::START,
                "pause" => enums::ExplorationCommandKind::PAUSE,
                "resume" => enums::ExplorationCommandKind::RESUME,
                "stop" => enums::ExplorationCommandKind::STOP,
                other => {
                    eprintln!("lingtu_nav_control: unknown explore action {other}");
                    return ExitCode::from(2);
                }
            };
            let mut req = msg::ExplorationCommandRequest::default();
            req.kind = kind;
            req.request_id = flags.request_id;
            req.exploration_run_id = pos[1].clone();
            req.product_session_id = pos[2].clone();
            req.reason = pos.get(3).cloned().unwrap_or_default();
            match client.send_explore_command(req, timeout) {
                Ok(ack) => {
                    println!(
                        "{}",
                        json!({
                            "accepted": ack.accepted,
                            "duplicate": ack.duplicate,
                            "kind": ack.kind,
                            "exploration_run_id": ack.exploration_run_id,
                            "request_id": ack.request_id,
                            "reason": ack.reason,
                            "intent_revision": ack.intent_revision,
                        })
                    );
                    if ack.accepted {
                        ExitCode::SUCCESS
                    } else {
                        ExitCode::from(2)
                    }
                }
                Err(e) => {
                    eprintln!("lingtu_nav_control: {e}");
                    ExitCode::from(3)
                }
            }
        }
        "geofence" => {
            if pos.is_empty() {
                eprintln!("lingtu_nav_control: geofence requires an action");
                return ExitCode::from(2);
            }
            let res = (|| -> Result<msg::GeofenceCommandAck, String> {
                let mut req = msg::GeofenceCommandRequest::default();
                req.request_id = flags.request_id;
                match pos[0].as_str() {
                    "add" => {
                        if pos.len() < 8 || (pos.len() - 2) % 2 != 0 {
                            return Err("geofence add requires NAME and >=3 X Y coordinate pairs".into());
                        }
                        req.action = enums::GeofenceAction::ADD;
                        req.name = pos[1].clone();
                        for pair in pos[2..].chunks_exact(2) {
                            req.polygon.push(msg::Point {
                                x: parse_f64(&pair[0], "X")?,
                                y: parse_f64(&pair[1], "Y")?,
                                z: 0.0,
                            });
                        }
                    }
                    "remove" | "enable" | "disable" => {
                        if pos.len() < 2 {
                            return Err(format!("geofence {} requires NAME", pos[0]));
                        }
                        req.action = match pos[0].as_str() {
                            "remove" => enums::GeofenceAction::REMOVE,
                            "enable" => enums::GeofenceAction::ENABLE,
                            _ => enums::GeofenceAction::DISABLE,
                        };
                        req.name = pos[1].clone();
                    }
                    "clear" => req.action = enums::GeofenceAction::CLEAR,
                    "list" => req.action = enums::GeofenceAction::LIST,
                    other => return Err(format!("unknown geofence action: {other}")),
                }
                client.send_geofence_command(req, timeout)
            })();
            match res {
                Ok(ack) => {
                    println!(
                        "{}",
                        json!({
                            "accepted": ack.accepted,
                            "action": ack.action,
                            "request_id": ack.request_id,
                            "reason": ack.reason,
                            "revision": ack.revision,
                            "zone_count": ack.zones.len(),
                        })
                    );
                    if ack.accepted {
                        ExitCode::SUCCESS
                    } else {
                        ExitCode::from(2)
                    }
                }
                Err(e) => {
                    eprintln!("lingtu_nav_control: {e}");
                    ExitCode::from(3)
                }
            }
        }
        "clear" => {
            let target = pos.first().map(String::as_str).unwrap_or("all");
            match client.publish_clear(target) {
                Ok(()) => {
                    println!("{}", json!({"ok": true, "cleared": target}));
                    ExitCode::SUCCESS
                }
                Err(e) => {
                    eprintln!("lingtu_nav_control: {e}");
                    ExitCode::from(2)
                }
            }
        }
        "instruction" => {
            if pos.is_empty() {
                eprintln!("lingtu_nav_control: instruction requires TEXT");
                return ExitCode::from(2);
            }
            let text = pos.join(" ");
            match client.publish_instruction(&text) {
                Ok(()) => {
                    println!("{}", json!({"ok": true, "instruction": text}));
                    ExitCode::SUCCESS
                }
                Err(e) => {
                    eprintln!("lingtu_nav_control: {e}");
                    ExitCode::from(3)
                }
            }
        }
        "state" => match client.read_nav_state(timeout) {
            Ok(st) => {
                println!(
                    "{}",
                    json!({
                        "boot_id": st.boot_id,
                        "state_sequence": st.state_sequence,
                        "control_mode": st.control_mode,
                        "lifecycle_state": st.lifecycle_state,
                        "active_task_id": st.active_task_id,
                        "map_id": st.map_id,
                        "progress": st.progress,
                        "authority": st.authority,
                    })
                );
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("lingtu_nav_control: {e}");
                ExitCode::from(3)
            }
        },
        other => {
            eprintln!("lingtu_nav_control: unknown command {other}");
            ExitCode::from(2)
        }
    }
}

#[allow(dead_code)]
fn main() -> ExitCode {
    run_cli()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn parse_ready_file_and_neg_vel() {
        let args: Vec<String> = [
            "-0.2",
            "0",
            "-0.3",
            "--duration-s",
            "2",
            "--rate-hz",
            "50",
            "--source-id",
            "lingtu-drive",
            "--domain-id",
            "7",
            "--ready-file",
            "/tmp/op.ready",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        let (pos, flags) = parse_common(&args).expect("parse_common");
        assert_eq!(pos, vec!["-0.2", "0", "-0.3"]);
        assert_eq!(flags.domain_id, 7);
        assert_eq!(flags.source_id, "lingtu-drive");
        assert_eq!(flags.ready_file, Some(PathBuf::from("/tmp/op.ready")));

        let bad: Vec<String> = ["--ready-file", ""]
            .iter()
            .map(|s| s.to_string())
            .collect();
        assert!(parse_common(&bad).is_err());
    }

    #[test]
    fn write_ready_marker_atomic() {
        let ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let path = env::temp_dir()
            .join(format!("lingtu_ready_test_{}_{ns}", std::process::id()))
            .join("marker.ready");
        write_ready_marker(&path).expect("write_ready_marker");
        assert_eq!(fs::read_to_string(&path).unwrap(), "ready\n");
        let _ = fs::remove_dir_all(path.parent().unwrap());
    }
}
