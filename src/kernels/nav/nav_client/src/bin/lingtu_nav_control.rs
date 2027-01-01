//! Pure-Rust `lingtu_nav_control` CLI replacing C++ `src/nav/cpp/endpoint/tools/navctl.cpp`
//! (1,417 lines). Speaks native Zenoh CDR messages directly via `lingtu_nav_client::client`.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Duration;

use lingtu_nav_client::client::NavClient;
use lingtu_zenoh_bus::generated::{enums, messages as msg};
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
    let domain_id = ["LINGTU_DDS_DOMAIN_ID", "LINGTU_DDS_DOMAIN", "CYCLONEDDS_DOMAIN_ID"]
        .iter()
        .find_map(|k| env::var(k).ok().filter(|s| !s.is_empty()))
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    let mut flags = CommonFlags {
        domain_id,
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
            args.get(*idx).cloned().ok_or_else(|| format!("{a} requires a value"))
        };
        macro_rules! parse_opt {
            ($dst:expr, $name:literal) => {
                $dst = next(&mut i)?.parse().map_err(|_| concat!($name, " is invalid").to_owned())?
            };
        }
        match a {
            "--domain-id" | "--domain" => parse_opt!(flags.domain_id, "--domain-id"),
            "--request-id" => flags.request_id = next(&mut i)?,
            "--task-id" => flags.task_id = next(&mut i)?,
            "--timeout-ms" => parse_opt!(flags.timeout_ms, "--timeout-ms"),
            "--duration-s" => parse_opt!(flags.duration_s, "--duration-s"),
            "--rate-hz" => parse_opt!(flags.rate_hz, "--rate-hz"),
            "--source-id" => flags.source_id = next(&mut i)?,
            "--lease-ttl-ms" => parse_opt!(flags.lease_ttl_ms, "--lease-ttl-ms"),
            "--freshness-budget-ms" => parse_opt!(flags.freshness_budget_ms, "--freshness-budget-ms"),
            "--continue-motion" => flags.continue_motion = true,
            "--acceptance-radius" | "--acceptance-radius-m" => flags.acceptance_radius_m = parse_f64(&next(&mut i)?, a)?,
            "--max-speed-mps" => flags.max_speed_mps = parse_f64(&next(&mut i)?, a)?,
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
    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        fs::create_dir_all(parent).map_err(|e| format!("failed to create ready-file directory: {e}"))?;
    }
    let tmp = path.with_extension(format!("tmp.{}", std::process::id()));
    fs::write(&tmp, "ready\n").map_err(|e| format!("failed to write ready-file: {e}"))?;
    fs::rename(&tmp, path).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        format!("failed to commit ready-file: {e}")
    })
}

fn parse_f64(s: &str, name: &str) -> Result<f64, String> {
    let v: f64 = s.parse().map_err(|_| format!("invalid {name}: {s}"))?;
    if !v.is_finite() {
        return Err(format!("non-finite {name}: {s}"));
    }
    Ok(v)
}

fn print_ack_json(accepted: bool, payload: serde_json::Value) -> ExitCode {
    println!("{payload}");
    if accepted { ExitCode::SUCCESS } else { ExitCode::from(2) }
}

fn print_nav_ack(ack: &msg::NavigationCommandAck) -> ExitCode {
    print_ack_json(ack.accepted, json!({
        "accepted": ack.accepted,
        "duplicate": ack.duplicate,
        "kind": ack.kind,
        "task_id": ack.task_id,
        "request_id": ack.request_id,
        "reason": ack.reason,
    }))
}

fn dispatch(cmd: &str, rest: &[String]) -> Result<ExitCode, (u8, String)> {
    let (pos, flags) = parse_common(rest).map_err(|e| (2, e))?;
    let timeout = Duration::from_millis(flags.timeout_ms.max(100));
    let usage = |m: String| (2u8, m);
    let fail = |e: String| (3u8, e);

    if matches!(cmd, "operator-motion" | "teleop") {
        if pos.len() < 3 {
            return Err(usage(format!("{cmd} requires VX VY WZ")));
        }
        let vx = parse_f64(&pos[0], "VX").map_err(fail)?;
        let vy = parse_f64(&pos[1], "VY").map_err(fail)?;
        let wz = parse_f64(&pos[2], "WZ").map_err(fail)?;
        let client = NavClient::open(flags.domain_id, &flags.source_id).map_err(fail)?;
        let sent = client
            .send_operator_motion_with_hook(
                vx, vy, wz, flags.duration_s, flags.rate_hz, &flags.source_id,
                flags.lease_ttl_ms, flags.freshness_budget_ms, timeout,
                || flags.ready_file.as_deref().map_or(Ok(()), write_ready_marker),
            )
            .map_err(fail)?;
        println!("{}", json!({"ok": true, "samples_sent": sent}));
        return Ok(ExitCode::SUCCESS);
    }

    let client = NavClient::open(flags.domain_id, "lingtu-nav-control").map_err(fail)?;
    match cmd {
        "goal" => {
            if pos.len() < 2 {
                return Err(usage("goal requires X Y [Z YAW]".into()));
            }
            let x = parse_f64(&pos[0], "X").map_err(fail)?;
            let y = parse_f64(&pos[1], "Y").map_err(fail)?;
            let z = pos.get(2).map_or(Ok(0.0), |s| parse_f64(s, "Z")).map_err(fail)?;
            let yaw = pos.get(3).map(|s| parse_f64(s, "YAW")).transpose().map_err(fail)?;
            let ack = client
                .send_goal_with_options(
                    x, y, z, yaw, &flags.task_id, &flags.request_id,
                    flags.continue_motion, flags.acceptance_radius_m, flags.max_speed_mps, timeout,
                )
                .map_err(fail)?;
            Ok(print_nav_ack(&ack))
        }
        "cancel" => {
            let task_id = pos.first().ok_or_else(|| usage("cancel requires TASK_ID".into()))?;
            let reason = pos.get(1).map(String::as_str).unwrap_or("operator cancel");
            let ack = client
                .send_simple(enums::NavigationCommandKind::TASK_CANCEL, task_id, reason, &flags.request_id, timeout)
                .map_err(fail)?;
            Ok(print_nav_ack(&ack))
        }
        "stop" | "estop" | "clear-estop" | "resume" => {
            let kind = match cmd {
                "stop" => enums::NavigationCommandKind::STOP,
                "estop" => enums::NavigationCommandKind::ESTOP,
                "clear-estop" => enums::NavigationCommandKind::CLEAR_ESTOP,
                _ => enums::NavigationCommandKind::RESUME_AUTONOMY,
            };
            let reason = pos.first().map(String::as_str).unwrap_or(cmd);
            let ack = client.send_simple(kind, "", reason, &flags.request_id, timeout).map_err(fail)?;
            Ok(print_nav_ack(&ack))
        }
        "mode" => {
            let m = pos.first().map(String::as_str)
                .ok_or_else(|| usage("mode requires autonomy|teleop|teleop_avoid".into()))?;
            let mode_id = match m {
                "autonomy" | "nav" => enums::NavigationControlMode::AUTONOMY,
                "teleop" => enums::NavigationControlMode::TELEOP,
                "teleop_avoid" => enums::NavigationControlMode::TELEOP_AVOID,
                other => return Err(usage(format!("unknown mode {other}"))),
            };
            let map_id = pos.get(1).map(String::as_str).unwrap_or("");
            let ack = client
                .configure_mode(mode_id, map_id, "cli mode switch", &flags.request_id, timeout)
                .map_err(fail)?;
            Ok(print_nav_ack(&ack))
        }
        "explore" => {
            if pos.len() < 3 {
                return Err(usage("explore requires <start|pause|resume|stop> RUN_ID SESSION_ID".into()));
            }
            let kind = match pos[0].as_str() {
                "start" => enums::ExplorationCommandKind::START,
                "pause" => enums::ExplorationCommandKind::PAUSE,
                "resume" => enums::ExplorationCommandKind::RESUME,
                "stop" => enums::ExplorationCommandKind::STOP,
                other => return Err(usage(format!("unknown explore action {other}"))),
            };
            let req = msg::ExplorationCommandRequest {
                kind,
                request_id: flags.request_id,
                exploration_run_id: pos[1].clone(),
                product_session_id: pos[2].clone(),
                reason: pos.get(3).cloned().unwrap_or_default(),
                ..Default::default()
            };
            let ack = client.send_explore_command(req, timeout).map_err(fail)?;
            Ok(print_ack_json(ack.accepted, json!({
                "accepted": ack.accepted,
                "duplicate": ack.duplicate,
                "kind": ack.kind,
                "exploration_run_id": ack.exploration_run_id,
                "request_id": ack.request_id,
                "reason": ack.reason,
                "intent_revision": ack.intent_revision,
            })))
        }
        "geofence" => {
            let action = pos.first().map(String::as_str)
                .ok_or_else(|| usage("geofence requires an action".into()))?;
            let mut req = msg::GeofenceCommandRequest { request_id: flags.request_id, ..Default::default() };
            match action {
                "add" => {
                    if pos.len() < 8 || (pos.len() - 2) % 2 != 0 {
                        return Err(fail("geofence add requires NAME and >=3 X Y coordinate pairs".into()));
                    }
                    req.action = enums::GeofenceAction::ADD;
                    req.name = pos[1].clone();
                    for pair in pos[2..].chunks_exact(2) {
                        req.polygon.push(msg::Point {
                            x: parse_f64(&pair[0], "X").map_err(fail)?,
                            y: parse_f64(&pair[1], "Y").map_err(fail)?,
                            z: 0.0,
                        });
                    }
                }
                "remove" | "enable" | "disable" => {
                    if pos.len() < 2 {
                        return Err(fail(format!("geofence {action} requires NAME")));
                    }
                    req.action = match action {
                        "remove" => enums::GeofenceAction::REMOVE,
                        "enable" => enums::GeofenceAction::ENABLE,
                        _ => enums::GeofenceAction::DISABLE,
                    };
                    req.name = pos[1].clone();
                }
                "clear" => req.action = enums::GeofenceAction::CLEAR,
                "list" => req.action = enums::GeofenceAction::LIST,
                other => return Err(fail(format!("unknown geofence action: {other}"))),
            }
            let ack = client.send_geofence_command(req, timeout).map_err(fail)?;
            Ok(print_ack_json(ack.accepted, json!({
                "accepted": ack.accepted,
                "action": ack.action,
                "request_id": ack.request_id,
                "reason": ack.reason,
                "revision": ack.revision,
                "zone_count": ack.zones.len(),
            })))
        }
        "clear" => {
            let target = pos.first().map(String::as_str).unwrap_or("all");
            client.publish_clear(target).map_err(usage)?;
            println!("{}", json!({"ok": true, "cleared": target}));
            Ok(ExitCode::SUCCESS)
        }
        "instruction" => {
            if pos.is_empty() {
                return Err(usage("instruction requires TEXT".into()));
            }
            let text = pos.join(" ");
            client.publish_instruction(&text).map_err(fail)?;
            println!("{}", json!({"ok": true, "instruction": text}));
            Ok(ExitCode::SUCCESS)
        }
        "state" => {
            let st = client.read_nav_state(timeout).map_err(fail)?;
            println!("{}", json!({
                "boot_id": st.boot_id,
                "state_sequence": st.state_sequence,
                "control_mode": st.control_mode,
                "lifecycle_state": st.lifecycle_state,
                "active_task_id": st.active_task_id,
                "map_id": st.map_id,
                "progress": st.progress,
                "authority": st.authority,
            }));
            Ok(ExitCode::SUCCESS)
        }
        other => Err(usage(format!("unknown command {other}"))),
    }
}

pub fn run_cli() -> ExitCode {
    let raw: Vec<String> = env::args().skip(1).collect();
    if raw.is_empty() || raw[0] == "-h" || raw[0] == "--help" {
        print_usage();
        return if raw.is_empty() { ExitCode::from(2) } else { ExitCode::SUCCESS };
    }
    match dispatch(&raw[0], &raw[1..]) {
        Ok(code) => code,
        Err((code, msg)) => {
            eprintln!("lingtu_nav_control: {msg}");
            ExitCode::from(code)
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
