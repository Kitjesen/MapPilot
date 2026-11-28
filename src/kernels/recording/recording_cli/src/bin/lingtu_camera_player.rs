//! Pure-Rust offline camera segment inspector and extractor (`lingtu_camera_player`).
//!
//! Offline camera segment inspection/export only; never publishes to a live bus.

use std::env;
use std::path::PathBuf;
use std::process::ExitCode;

use lingtu_recording_core_rs::camera_recording::{
    camera_segment_index_json, extract_camera_window, read_camera_segment_index,
    verify_camera_segments,
};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Action {
    List,
    Verify,
    Extract,
}

struct Options {
    index_path: PathBuf,
    output_directory: PathBuf,
    action: Action,
    action_selected: bool,
    json: bool,
    segment: Option<usize>,
    start_time_ns: u64,
    end_time_ns: u64,
}

fn print_help() {
    println!(
        "\
usage: lingtu_camera_player INDEX [action]

Offline camera segment inspection/export only; never publishes DDS or SHM.

  --segment N                    Include exact timestamps of one segment with --json
  --json                         Read indexed camera metadata as JSON
  --list                         List indexed segments (default)
  --verify                       Verify every segment size and CRC32
  --extract-window START END     Copy overlapping segments by nanosecond time
  --output DIRECTORY             Required with --extract-window"
    );
}

fn parse_time(value: &str, option: &str) -> Result<u64, String> {
    value
        .parse::<u64>()
        .map_err(|_| format!("invalid timestamp for {option}: {value}"))
}

fn parse_options(args: &[String]) -> Result<Option<Options>, String> {
    let mut options = Options {
        index_path: PathBuf::new(),
        output_directory: PathBuf::new(),
        action: Action::List,
        action_selected: false,
        json: false,
        segment: None,
        start_time_ns: 0,
        end_time_ns: 0,
    };

    let mut index = 0usize;
    while index < args.len() {
        let argument = args[index].as_str();
        let next_value = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("missing value for {argument}"))
        };
        let select = |opts: &mut Options, action: Action| -> Result<(), String> {
            if opts.action_selected {
                return Err("select exactly one camera player action".to_owned());
            }
            opts.action = action;
            opts.action_selected = true;
            Ok(())
        };

        match argument {
            "--json" => options.json = true,
            "--segment" => {
                let raw = next_value(&mut index)?;
                options.segment = Some(
                    raw.parse::<usize>()
                        .map_err(|_| format!("invalid segment index: {raw}"))?,
                );
            }
            "--list" => select(&mut options, Action::List)?,
            "--verify" => select(&mut options, Action::Verify)?,
            "--extract-window" => {
                select(&mut options, Action::Extract)?;
                let start_raw = next_value(&mut index)?;
                let end_raw = next_value(&mut index)?;
                options.start_time_ns = parse_time(&start_raw, "--extract-window")?;
                options.end_time_ns = parse_time(&end_raw, "--extract-window")?;
            }
            "--output" => options.output_directory = PathBuf::from(next_value(&mut index)?),
            "-h" | "--help" => {
                print_help();
                return Ok(None);
            }
            arg if arg.starts_with('-') => return Err(format!("unknown option: {arg}")),
            pos => {
                if options.index_path.as_os_str().is_empty() {
                    options.index_path = PathBuf::from(pos);
                } else {
                    return Err(format!("unexpected positional argument: {pos}"));
                }
            }
        }
        index += 1;
    }

    if options.index_path.as_os_str().is_empty() {
        return Err("camera MCAP index path is required".to_owned());
    }
    if options.action == Action::Extract && options.output_directory.as_os_str().is_empty() {
        return Err("--output is required with --extract-window".to_owned());
    }
    if options.action != Action::Extract && !options.output_directory.as_os_str().is_empty() {
        return Err("--output is valid only with --extract-window".to_owned());
    }
    Ok(Some(options))
}

fn run(args: &[String]) -> Result<ExitCode, String> {
    let Some(options) = parse_options(args)? else {
        return Ok(ExitCode::SUCCESS);
    };

    if options.action == Action::List && options.json {
        let json = camera_segment_index_json(&options.index_path, options.segment)
            .map_err(|e| e.message().to_owned())?;
        println!("{json}");
        return Ok(ExitCode::SUCCESS);
    }

    if options.action == Action::List {
        let segments = read_camera_segment_index(&options.index_path)
            .map_err(|e| e.message().to_owned())?;
        for segment in &segments {
            println!(
                "segment={} camera={} file={} codec={} size={}x{} time_ns={}..{} sequence={}..{} frames={} dropped={} bytes={} crc32={}",
                segment.index,
                segment.camera_id,
                segment.relative_path,
                segment.codec,
                segment.width,
                segment.height,
                segment.start_time_ns,
                segment.end_time_ns,
                segment.first_sequence,
                segment.last_sequence,
                segment.frame_count,
                segment.dropped_frames,
                segment.byte_size,
                segment.crc32,
            );
        }
        return Ok(ExitCode::SUCCESS);
    }

    if options.action == Action::Verify {
        let issues = verify_camera_segments(&options.index_path)
            .map_err(|e| e.message().to_owned())?;
        if !issues.is_empty() {
            for issue in &issues {
                eprintln!("{}: {}", issue.path.display(), issue.message);
            }
            return Ok(ExitCode::from(3));
        }
        let segments = read_camera_segment_index(&options.index_path)
            .map_err(|e| e.message().to_owned())?;
        println!("verified={}", segments.len());
        return Ok(ExitCode::SUCCESS);
    }

    let extracted = extract_camera_window(
        &options.index_path,
        &options.output_directory,
        options.start_time_ns,
        options.end_time_ns,
    )
    .map_err(|e| e.message().to_owned())?;
    for path in &extracted {
        println!("{}", path.display());
    }
    println!("extracted={}", extracted.len());
    Ok(ExitCode::SUCCESS)
}

pub fn run_cli() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    match run(&args) {
        Ok(code) => code,
        Err(error) => {
            if args.iter().any(|a| a == "--json") {
                println!(
                    "{{\"version\":1,\"ok\":false,\"error\":{{\"code\":\"recording_camera_unreadable\",\"message\":\"Camera recording index could not be read.\"}}}}"
                );
            } else {
                eprintln!("lingtu_camera_player: {error}");
            }
            ExitCode::from(2)
        }
    }
}

#[allow(dead_code)]
fn main() -> ExitCode {
    run_cli()
}
