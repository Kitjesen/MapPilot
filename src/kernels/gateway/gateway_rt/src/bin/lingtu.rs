#[path = "../cli/args.rs"]
mod args;
#[path = "../cli/catalog.rs"]
mod catalog;
#[path = "../cli/field.rs"]
mod field;
#[path = "../cli/gateway.rs"]
mod gateway;
#[path = "../cli/overrides.rs"]
mod overrides;
#[path = "../cli/profile.rs"]
mod profile;
#[path = "../cli/release.rs"]
mod release;
#[path = "../cli/robot.rs"]
mod robot;
#[path = "../cli/settings.rs"]
mod settings;
#[path = "../cli/stop.rs"]
mod stop;

use anyhow::{ensure, Result};
use args::{Args, HELP};
use field::{Field, Runner, Systemctl};
use gateway::Gateway;
use serde_json::{json, Value};
use std::process::ExitCode;

async fn execute(args: Args, runner: &impl Runner) -> Result<Value> {
    let gw = Gateway::new(&args.gateway)?;
    match args.action.as_str() {
        "mode" => {
            args.config("modes", &args.target)?;
            gw.call("mode/switch", Some(args.body), 65).await
        }
        "status" => {
            let mode = match gw.call("mode", None, 3).await {
                Ok(v) => v,
                Err(err) => {
                    if gw.local()
                        && args.env == "real"
                        && err
                            .downcast_ref::<std::io::Error>()
                            .is_some_and(|e| e.kind() == std::io::ErrorKind::ConnectionRefused)
                        && !runner.active("lt-stack.target")?
                        && !runner.active("lt-nav.service")?
                    {
                        return Ok(
                            json!({"ok":true,"status":"stopped","env":"real","product":null}),
                        );
                    }
                    return Err(err);
                }
            };
            let mut result = json!({"ok":true,"status":"active"});
            result
                .as_object_mut()
                .unwrap()
                .extend(mode.as_object().unwrap().clone());
            Ok(result)
        }
        _ => {
            ensure!(args.env == "real", "field lifecycle requires --env real");
            ensure!(gw.local(), "field lifecycle requires the local Gateway");
            Field {
                args: &args,
                runner,
                gw,
            }
            .apply()
            .await
        }
    }
}

fn summary(v: &Value) -> String {
    let status = v["status"].as_str().unwrap_or("active");
    let mode = v["mode"]
        .as_str()
        .or(v["product"].as_str())
        .unwrap_or("stopped");
    let mut line = format!("{status}: mode={mode}");
    if let Some(map) = v["active_map"].as_str().or(v["map_name"].as_str()) {
        line.push_str(&format!(" map={map}"));
    }
    if let Some(avoid) = v["teleop_avoid"].as_bool() {
        line.push_str(if avoid { " avoid=on" } else { " avoid=off" });
    }
    line
}

fn dispatch_subcommand(words: &[String]) -> Option<Result<i32>> {
    let sub = words.first()?.as_str();
    let rest = &words[1..];
    match sub {
        "catalog" => Some(catalog::run(rest)),
        "platform-overrides" => Some(overrides::run(rest).map(|()| 0)),
        "robot-info" => Some(robot::run_robot_info(rest).map(|()| 0)),
        "build-scripts" => Some(robot::run_build_scripts(rest).map(|()| 0)),
        "prepare-profile" => Some(profile::run_prepare_profile(rest).map(|()| 0)),
        "gen-settings" => Some(settings::run(rest).map(|()| 0)),
        "release-version" => Some(release::run_version(rest).map(|()| 0)),
        "release-plan-facts" => Some(release::run_plan_facts(rest).map(|()| 0)),
        "hash-manifest" => Some(release::run_hash_manifest(rest).map(|()| 0)),
        "verify-release" => Some(release::run_verify(rest)),
        _ => None,
    }
}

fn main() -> ExitCode {
    let words: Vec<_> = std::env::args().skip(1).collect();
    if words.is_empty() || words.iter().any(|s| matches!(s.as_str(), "-h" | "--help")) {
        println!("{HELP}");
        return if words.is_empty() {
            ExitCode::from(2)
        } else {
            ExitCode::SUCCESS
        };
    }
    if let Some(sub_res) = dispatch_subcommand(&words) {
        return match sub_res {
            Ok(code) => ExitCode::from(code as u8),
            Err(err) => {
                eprintln!("ERROR: {err:#}");
                ExitCode::from(2)
            }
        };
    }
    let json = words.iter().any(|s| s == "--json");
    let result = Args::parse(words).and_then(|args| {
        tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()?
            .block_on(execute(args, &Systemctl))
    });
    match result {
        Ok(v) => {
            println!(
                "{}",
                if json {
                    serde_json::to_string_pretty(&v).unwrap()
                } else {
                    summary(&v)
                }
            );
            ExitCode::SUCCESS
        }
        Err(err) => {
            println!("{}", json!({"ok":false,"error":format!("{err:#}")}));
            ExitCode::from(2)
        }
    }
}
