//! Pure-Rust Zenoh MCAP replay CLI (`lingtu_dds_player`).

use std::env;
use std::path::PathBuf;
use std::process::ExitCode;

use lingtu_recording_cli::export::{export_mcap, ExportOptions};
use lingtu_recording_cli::history::{read_history_series, SeriesQuery};
use lingtu_recording_cli::preview::QueryError;
use lingtu_recording_cli::scene::{read_recorded_scene, SceneQuery};
use lingtu_recording_cli::{
    format_mcap_info_json, inspect_mcap, replay_session, resolve_playback_input, ReplayOptions,
};
use lingtu_recording_core_rs::recording_core::is_sensor_replay_topic;
use lingtu_zenoh_bus::generated::topics;

fn print_help() {
    println!(
        "\
usage: ltplay SESSION_DIR_OR_MCAP [options]
       lingtu_dds_player FILE [options]
       lingtu_dds_player --list-topics
       lingtu_dds_player --info FILE [--json]
       lingtu_dds_player --export FILE --output-dir DIR [--start S --end S] [--json]

  --domain N           Isolated replay domain (default: 84)
  -r, --rate N         Playback speed multiplier (default: 1.0)
  --topic TOPIC        Replay only this sensor topic; repeatable
  --dry-run            Validate MCAP/CDR without publishing
  --info FILE          Print offline MCAP topic summary
  --export FILE        Export MCAP offline to binary PCD + CSV + TUM files
  --output-dir DIR     Destination directory for --export
  --series FILE        Read an offline numeric field curve (never publishes)
  --field PATH         Numeric field path, e.g. position_rad[0]
  --scene-info FILE    List recorded cloud/pose/path streams offline
  --scene FILE         Read a scene window up to 30 seconds offline
  --start S --end S    Window in seconds from recording start
  --max-points N       Curve samples (16..10000) or scene cloud points/frame (1..4096)
  --max-frames N       Retain at most N cloud frames (1..32)
  --max-poses N        Retain at most N trajectory poses (2..4000)
  --cloud-topic TOPIC  Select a recorded point cloud stream
  --pose-topic TOPIC   Select a recorded odometry stream
  --path-topic TOPIC   Select a recorded plan stream; repeat up to twice
  --json               Emit JSON for --info, --export, or --dry-run
  --list-topics        List replayable sensor topics
  --allow-live-domain  Explicitly permit replaying onto live domain 0"
    );
}

#[derive(Default)]
struct ReadQuery {
    series: bool,
    scene: Option<bool>,
    field: String,
    start: Option<f64>,
    end: Option<f64>,
    max_points: Option<usize>,
    max_frames: Option<usize>,
    max_poses: Option<usize>,
    cloud_topic: String,
    pose_topic: String,
    path_topics: Vec<String>,
}

fn number<T: std::str::FromStr>(value: String, flag: &str) -> Result<T, String> {
    value.parse().map_err(|_| format!("invalid {flag}"))
}

pub fn run_player_cli(prefer_raw_inputs: bool) -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let mut opts = ReplayOptions {
        prefer_raw_inputs,
        ..ReplayOptions::default()
    };
    let mut list_topics = false;
    let mut info_mode = false;
    let mut export_mode = false;
    let mut output_dir = PathBuf::new();
    let mut json_mode = false;
    let mut read = ReadQuery::default();
    let scene_arg = args.iter().any(|a| a == "--scene" || a == "--scene-info");
    let structured = (scene_arg || args.iter().any(|a| a == "--series"))
        && args.iter().any(|a| a == "--json");
    let usage_error = |message: String| {
        if structured {
            let (code, text) = if scene_arg {
                ("recording_scene_invalid_query", "Invalid recorded scene query.")
            } else {
                ("recording_series_invalid_query", "Invalid numeric series query.")
            };
            println!("{}", QueryError::new(code, text).json());
        } else {
            eprintln!("lingtu_dds_player: {message}");
        }
        ExitCode::from(2)
    };

    let mut i = 0usize;
    while i < args.len() {
        let a = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            if *idx + 1 >= args.len() {
                return Err(format!("missing value for {a}"));
            }
            *idx += 1;
            Ok(args[*idx].clone())
        };
        let set_input = |idx: &mut usize, input: &mut PathBuf| {
            next(idx).and_then(|v| {
                if !input.as_os_str().is_empty() {
                    return Err(format!("{a} requires one input"));
                }
                *input = PathBuf::from(v);
                Ok(())
            })
        };
        let step: Result<(), String> = match a {
            "-h" | "--help" => {
                print_help();
                return ExitCode::SUCCESS;
            }
            "--list-topics" => {
                list_topics = true;
                Ok(())
            }
            "--json" => {
                json_mode = true;
                Ok(())
            }
            "--dry-run" => {
                opts.dry_run = true;
                Ok(())
            }
            "--allow-live-domain" => {
                opts.allow_live_domain = true;
                Ok(())
            }
            "--info" => next(&mut i).map(|v| {
                opts.input = PathBuf::from(v);
                info_mode = true;
            }),
            "--export" => set_input(&mut i, &mut opts.input).map(|()| export_mode = true),
            "--output-dir" => next(&mut i).map(|v| output_dir = PathBuf::from(v)),
            "--series" => set_input(&mut i, &mut opts.input).map(|()| read.series = true),
            "--scene" | "--scene-info" => set_input(&mut i, &mut opts.input)
                .map(|()| read.scene = Some(a == "--scene-info")),
            "--field" => next(&mut i).map(|v| read.field = v),
            "--start" => next(&mut i).and_then(|v| number(v, a)).map(|v| read.start = Some(v)),
            "--end" => next(&mut i).and_then(|v| number(v, a)).map(|v| read.end = Some(v)),
            "--max-points" => {
                next(&mut i).and_then(|v| number(v, a)).map(|v| read.max_points = Some(v))
            }
            "--max-frames" => {
                next(&mut i).and_then(|v| number(v, a)).map(|v| read.max_frames = Some(v))
            }
            "--max-poses" => {
                next(&mut i).and_then(|v| number(v, a)).map(|v| read.max_poses = Some(v))
            }
            "--cloud-topic" => next(&mut i).map(|v| read.cloud_topic = v),
            "--pose-topic" => next(&mut i).map(|v| read.pose_topic = v),
            "--path-topic" => next(&mut i).map(|v| read.path_topics.push(v)),
            "--domain" => next(&mut i).and_then(|v| {
                opts.domain_id = v.parse().map_err(|_| "invalid --domain".to_owned())?;
                Ok(())
            }),
            "--rate" | "-r" => next(&mut i).and_then(|v| {
                opts.rate = v.parse().map_err(|_| "invalid --rate".to_owned())?;
                Ok(())
            }),
            "--topic" => next(&mut i).map(|v| opts.topics.push(v)),
            other if other.starts_with('-') => Err(format!("unknown option: {other}")),
            pos => {
                if !opts.input.as_os_str().is_empty() {
                    Err(format!("unexpected positional argument: {pos}"))
                } else {
                    opts.input = PathBuf::from(pos);
                    Ok(())
                }
            }
        };
        if let Err(e) = step {
            return usage_error(e);
        }
        i += 1;
    }

    if export_mode && (read.scene.is_some() || read.series || info_mode || list_topics || opts.dry_run) {
        return usage_error("--export cannot be combined with other modes".into());
    }
    if !export_mode && !output_dir.as_os_str().is_empty() {
        return usage_error("--output-dir requires --export".into());
    }
    if read.scene.is_some() && (read.series || info_mode || list_topics || opts.dry_run) {
        return usage_error("select one read mode".into());
    }
    if read.series && (list_topics || info_mode || opts.dry_run || opts.topics.len() != 1) {
        return usage_error("--series requires exactly one --topic and no other read mode".into());
    }

    if list_topics {
        for c in topics::ALL_TOPICS {
            if is_sensor_replay_topic(c.wire_key) {
                println!("{}\t{}\t{}", c.topic, c.wire_key, c.idl_type);
            }
        }
        return ExitCode::SUCCESS;
    }

    if opts.input.as_os_str().is_empty() {
        return usage_error("MCAP input file or session directory is required".into());
    }

    if export_mode {
        let resolved = resolve_playback_input(&opts.input, prefer_raw_inputs);
        let export_opts = ExportOptions {
            input: resolved,
            output_dir,
            start_s: read.start,
            end_s: read.end,
            cloud_topic: read.cloud_topic,
            pose_topic: read.pose_topic,
        };
        return match export_mcap(&export_opts) {
            Ok(s) => {
                if json_mode {
                    println!("{}", s.to_json());
                } else {
                    println!(
                        "exported={} lidar_frames={} lidar_points={} imu={} gnss_fix={} gnss_heading={} gnss_status={} slam_poses={} gnss_poses={} driver_poses={}",
                        s.output_dir.display(),
                        s.lidar_frames,
                        s.lidar_points,
                        s.imu_samples,
                        s.gnss_fix_samples,
                        s.gnss_heading_samples,
                        s.gnss_status_samples,
                        s.slam_poses,
                        s.gnss_poses,
                        s.driver_poses,
                    );
                }
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("lingtu_dds_player: {e}");
                ExitCode::from(2)
            }
        };
    }

    // Offline history reads always answer in JSON and never open a bus session.
    let history = if let Some(info) = read.scene {
        let defaults = SceneQuery::default();
        let query = SceneQuery {
            start_s: read.start.unwrap_or(defaults.start_s),
            end_s: read.end.unwrap_or(defaults.end_s),
            max_frames: read.max_frames.unwrap_or(defaults.max_frames),
            max_points: read.max_points.unwrap_or(defaults.max_points),
            max_poses: read.max_poses.unwrap_or(defaults.max_poses),
            cloud_topic: read.cloud_topic,
            pose_topic: read.pose_topic,
            path_topics: read.path_topics,
            info,
        };
        let input = resolve_playback_input(&opts.input, prefer_raw_inputs);
        Some(read_recorded_scene(&input, &query).map(|scene| scene.json()))
    } else if read.series {
        let query = SeriesQuery {
            topic: opts.topics[0].clone(),
            field: read.field,
            start_s: read.start.unwrap_or(0.0),
            end_s: read.end,
            max_points: read.max_points.unwrap_or(SeriesQuery::default().max_points),
        };
        let input = resolve_playback_input(&opts.input, prefer_raw_inputs);
        Some(read_history_series(&input, &query).map(|series| series.json()))
    } else {
        None
    };
    match history {
        Some(Ok(json)) => {
            println!("{json}");
            return ExitCode::SUCCESS;
        }
        Some(Err(error)) => {
            if json_mode {
                println!("{}", error.json());
            } else {
                eprintln!("lingtu_dds_player: {}", error.message);
            }
            return ExitCode::from(2);
        }
        None => {}
    }

    if info_mode {
        let resolved = resolve_playback_input(&opts.input, prefer_raw_inputs);
        return match inspect_mcap(&resolved) {
            Ok(info) => {
                if json_mode {
                    println!("{}", format_mcap_info_json(&info));
                } else {
                    println!(
                        "path={} profile={} messages={} duration_s={:.3}",
                        info.path.display(),
                        info.profile,
                        info.message_count,
                        info.duration_s
                    );
                    for ch in &info.channels {
                        println!(
                            "  {} ({}) messages={} replayable={}",
                            ch.canonical_topic, ch.idl_type, ch.message_count, ch.replayable
                        );
                    }
                }
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("lingtu_dds_player: {e}");
                ExitCode::from(2)
            }
        };
    }

    match replay_session(&opts) {
        Ok(s) => {
            if json_mode && s.dry_run {
                println!(
                    "{{\"version\":1,\"ok\":true,\"mode\":\"validate\",\"validated_messages\":{},\"skipped_record_only\":{},\"domain\":{},\"rate\":{}}}",
                    s.replayed, s.skipped_record_only, s.domain_id, s.rate
                );
            } else {
                println!(
                    "{}={} domain={} rate={} skipped_record_only={}",
                    if s.dry_run { "validated" } else { "replayed" },
                    s.replayed,
                    s.domain_id,
                    s.rate,
                    s.skipped_record_only
                );
            }
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("lingtu_dds_player: {e}");
            ExitCode::from(2)
        }
    }
}

fn main() -> ExitCode {
    run_player_cli(false)
}
