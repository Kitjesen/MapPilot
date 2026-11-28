//! Pure-Rust CLI implementations for `lt_pgo` and `lt_loop_verify`.
//!
//! Preserves 100% flag names, JSON stdout contracts, stderr messages, atomic
//! private-constraint cleanup, and exit codes from `pgo_cli.cpp` / `loop_cli.cpp`,
//! while also supporting `-h` / `--help`.
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

use std::ffi::{OsStr, OsString};
use std::fs;
use std::io::{self, Write};
use std::path::PathBuf;

use crate::cloud_io::read_poses;
use crate::constraints::{read_constraints, write_pose_graph_constraints_atomic};
use crate::loop_icp::LtMapOptLoopOptions;
use crate::map::{files, json_escape, path_is_within};
use crate::pipeline::{
    assemble_pose_graph_constraints, generate_loop_constraints_for_map, pgo,
    write_loop_constraints_report, LoopConstraintResult,
};

const PGO_USAGE: &str = "\
usage: lt_pgo --map MAP_DIR --out NEW_BUNDLE_DIR (--constraints CONSTRAINTS.txt | --auto-constraints)

Options:
  --map MAP_DIR                Source saved-map bundle directory
  --out NEW_BUNDLE_DIR         New output bundle directory (outside --map, must not exist)
  --constraints FILE           Explicit pose-graph constraints file
  --auto-constraints           Assemble sequential and loop constraints automatically
  -h, --help                   Show this help message and exit
";

const LOOP_USAGE: &str = "\
usage: lt_loop_verify --map MAP_DIR --report REPORT.json [OPTIONS]

Options:
  -m, --map MAP_DIR            Source saved-map bundle directory
  -r, --report REPORT.json     New output audit report path (.json, outside --map)
  --xy-radius METERS           Candidate XY search radius in (0, 100]
  --z-gate METERS              Candidate max |dz| gate in [0, 50]
  --min-path METERS            Minimum path separation in [0, 100000]
  --max-candidates N           Maximum total candidates in [1, 4096]
  -h, --help                   Show this help message and exit
";

struct PgoArgs {
    help: bool,
    map: PathBuf,
    out: PathBuf,
    constraints: PathBuf,
    auto_constraints: bool,
}

fn parse_pgo_args(args: &[OsString]) -> Result<PgoArgs, String> {
    let mut parsed = PgoArgs {
        help: false,
        map: PathBuf::new(),
        out: PathBuf::new(),
        constraints: PathBuf::new(),
        auto_constraints: false,
    };
    let mut i = 0usize;
    while i < args.len() {
        let key = args[i].to_string_lossy();
        match key.as_ref() {
            "-h" | "--help" => {
                parsed.help = true;
                return Ok(parsed);
            }
            "--map" => {
                i += 1;
                let val = args.get(i).ok_or_else(|| "missing value for --map".to_string())?;
                parsed.map = PathBuf::from(val);
            }
            "--out" => {
                i += 1;
                let val = args.get(i).ok_or_else(|| "missing value for --out".to_string())?;
                parsed.out = PathBuf::from(val);
            }
            "--constraints" => {
                i += 1;
                let val = args
                    .get(i)
                    .ok_or_else(|| "missing value for --constraints".to_string())?;
                parsed.constraints = PathBuf::from(val);
            }
            "--auto-constraints" => {
                parsed.auto_constraints = true;
            }
            other => {
                return Err(format!("unknown argument: {other}"));
            }
        }
        i += 1;
    }

    if parsed.map.as_os_str().is_empty()
        || parsed.out.as_os_str().is_empty()
        || (parsed.constraints.as_os_str().is_empty() == !parsed.auto_constraints)
    {
        return Err(
            "usage: lt_pgo --map MAP_DIR --out NEW_BUNDLE_DIR \
             (--constraints CONSTRAINTS.txt | --auto-constraints)"
                .to_string(),
        );
    }
    if path_is_within(&parsed.out, &parsed.map)? {
        return Err("--out must be outside the source map directory".to_string());
    }
    if parsed.out.exists() {
        return Err("--out already exists".to_string());
    }
    Ok(parsed)
}

#[allow(clippy::too_many_arguments)]
fn write_pgo_json<W: Write>(
    out: &mut W,
    ok: bool,
    performed: bool,
    code: &str,
    message: &str,
    pose_count: usize,
    factor_count: usize,
    sequential_count: usize,
    loop_count: usize,
) {
    let _ = writeln!(
        out,
        "{{\"ok\":{},\"performed\":{},\"code\":\"{}\",\"message\":\"{}\",\
         \"pose_count\":{},\"factor_count\":{},\"sequential_count\":{},\"loop_count\":{}}}",
        if ok { "true" } else { "false" },
        if performed { "true" } else { "false" },
        json_escape(code),
        json_escape(message),
        pose_count,
        factor_count,
        sequential_count,
        loop_count
    );
    let _ = out.flush();
}

/// Executes `lt_pgo` with CLI arguments (excluding `argv[0]`).
pub fn run_pgo_cli<W: Write>(args: &[OsString], stdout: &mut W) -> i32 {
    let parsed = match parse_pgo_args(args) {
        Ok(p) => p,
        Err(msg) => {
            write_pgo_json(stdout, false, false, "cli_error", &msg, 0, 0, 0, 0);
            return 2;
        }
    };
    if parsed.help {
        let _ = stdout.write_all(PGO_USAGE.as_bytes());
        let _ = stdout.flush();
        return 0;
    }

    let map = files(&parsed.map, Some(&parsed.out));
    let mut sequential_count = 0usize;
    let mut loop_count = 0usize;

    let constraints = if parsed.auto_constraints {
        let assembly = assemble_pose_graph_constraints(&map, &LtMapOptLoopOptions::default());
        if !assembly.ready {
            let factor_count = assembly.sequential_count + assembly.loop_count;
            write_pgo_json(
                stdout,
                assembly.evidence_insufficient,
                false,
                &assembly.code,
                &assembly.message,
                assembly.pose_count,
                factor_count,
                assembly.sequential_count,
                assembly.loop_count,
            );
            return if assembly.evidence_insufficient { 0 } else { 2 };
        }
        let mut private_os = OsString::from(parsed.out.as_os_str());
        private_os.push(".pose_graph.constraints");
        let constraints_path = PathBuf::from(private_os);

        if let Err(err) = write_pose_graph_constraints_atomic(&constraints_path, &assembly.constraints)
        {
            write_pgo_json(stdout, false, false, "cli_error", &err, 0, 0, 0, 0);
            return 2;
        }
        let read_back = match read_constraints(&constraints_path) {
            Ok(c) => c,
            Err(err) => {
                let _ = fs::remove_file(&constraints_path);
                write_pgo_json(stdout, false, false, "cli_error", &err, 0, 0, 0, 0);
                return 2;
            }
        };
        if let Err(err) = fs::remove_file(&constraints_path) {
            let msg = format!("failed to remove private constraints file: {err}");
            write_pgo_json(stdout, false, false, "cli_error", &msg, 0, 0, 0, 0);
            return 2;
        }
        sequential_count = assembly.sequential_count;
        loop_count = assembly.loop_count;
        read_back
    } else {
        let loaded = match read_constraints(&parsed.constraints) {
            Ok(c) => c,
            Err(err) => {
                write_pgo_json(stdout, false, false, "cli_error", &err, 0, 0, 0, 0);
                return 2;
            }
        };
        if loaded.is_empty() {
            write_pgo_json(
                stdout,
                false,
                false,
                "cli_error",
                "constraints file contains no graph factors",
                0,
                0,
                0,
                0,
            );
            return 2;
        }
        for c in &loaded {
            if c.to_index == c.from_index + 1 {
                sequential_count += 1;
            } else {
                loop_count += 1;
            }
        }
        loaded
    };

    let result = pgo(&map, constraints);
    let input_factor_count = sequential_count + loop_count;
    if result.ok && result.factor_count != input_factor_count {
        write_pgo_json(
            stdout,
            false,
            false,
            "pgo_factor_count_mismatch",
            "optimizer factor count does not match the assembled input graph",
            result.pose_count,
            input_factor_count,
            sequential_count,
            loop_count,
        );
        return 2;
    }
    let performed = result.ok && result.changed;
    write_pgo_json(
        stdout,
        result.ok && performed,
        performed,
        &result.code,
        &result.message,
        result.pose_count,
        input_factor_count,
        sequential_count,
        loop_count,
    );
    if result.ok && performed {
        0
    } else {
        2
    }
}

pub fn run_pgo_cli_env() -> i32 {
    let args: Vec<OsString> = std::env::args_os().skip(1).collect();
    let mut stdout = io::stdout().lock();
    run_pgo_cli(&args, &mut stdout)
}

// ============================================================================
// `lt_loop_verify` CLI
// ============================================================================

struct LoopArgs {
    help: bool,
    map_dir: PathBuf,
    report_path: PathBuf,
    options: LtMapOptLoopOptions,
}

fn parse_double_arg(key: &str, value: &str) -> Result<f64, String> {
    let parsed: f64 = value
        .parse()
        .map_err(|_| format!("{key} requires a finite number"))?;
    if !parsed.is_finite() {
        return Err(format!("{key} requires a finite number"));
    }
    Ok(parsed)
}

fn parse_size_arg(key: &str, value: &str) -> Result<usize, String> {
    if value.is_empty() || value.starts_with('-') || value.starts_with('+') {
        return Err(format!("{key} requires a positive integer"));
    }
    let parsed: usize = value
        .parse()
        .map_err(|_| format!("{key} requires a positive integer"))?;
    if parsed == 0 {
        return Err(format!("{key} requires a positive integer"));
    }
    Ok(parsed)
}

fn parse_loop_args(args: &[OsString]) -> Result<LoopArgs, String> {
    let mut parsed = LoopArgs {
        help: false,
        map_dir: PathBuf::new(),
        report_path: PathBuf::new(),
        options: LtMapOptLoopOptions::default(),
    };
    let mut i = 0usize;
    while i < args.len() {
        let key = args[i].to_string_lossy();
        match key.as_ref() {
            "-h" | "--help" => {
                parsed.help = true;
                return Ok(parsed);
            }
            "--map" | "-m" => {
                i += 1;
                let val = args.get(i).ok_or_else(|| format!("missing value for {key}"))?;
                parsed.map_dir = PathBuf::from(val);
            }
            "--report" | "-r" => {
                i += 1;
                let val = args.get(i).ok_or_else(|| format!("missing value for {key}"))?;
                parsed.report_path = PathBuf::from(val);
            }
            "--xy-radius" => {
                i += 1;
                let val = args.get(i).ok_or_else(|| format!("missing value for {key}"))?;
                let v = parse_double_arg(&key, &val.to_string_lossy())?;
                if v <= 0.0 || v > 100.0 {
                    return Err("--xy-radius must be in (0, 100]".to_string());
                }
                parsed.options.candidate_xy_radius_m = v;
            }
            "--z-gate" => {
                i += 1;
                let val = args.get(i).ok_or_else(|| format!("missing value for {key}"))?;
                let v = parse_double_arg(&key, &val.to_string_lossy())?;
                if !(0.0..=50.0).contains(&v) {
                    return Err("--z-gate must be in [0, 50]".to_string());
                }
                parsed.options.candidate_max_abs_z_m = v;
            }
            "--min-path" => {
                i += 1;
                let val = args.get(i).ok_or_else(|| format!("missing value for {key}"))?;
                let v = parse_double_arg(&key, &val.to_string_lossy())?;
                if !(0.0..=100_000.0).contains(&v) {
                    return Err("--min-path must be in [0, 100000]".to_string());
                }
                parsed.options.min_path_separation_m = v;
            }
            "--max-candidates" => {
                i += 1;
                let val = args.get(i).ok_or_else(|| format!("missing value for {key}"))?;
                let v = parse_size_arg(&key, &val.to_string_lossy())?;
                if v > 4096 {
                    return Err("--max-candidates must be in [1, 4096]".to_string());
                }
                parsed.options.max_total_candidates = v;
            }
            other => {
                return Err(format!("unknown argument: {other}"));
            }
        }
        i += 1;
    }

    if parsed.map_dir.as_os_str().is_empty() || parsed.report_path.as_os_str().is_empty() {
        return Err("usage: lt_loop_verify --map MAP_DIR --report REPORT.json".to_string());
    }
    if parsed.report_path.extension() != Some(OsStr::new("json")) {
        return Err("--report must use a .json filename".to_string());
    }
    if path_is_within(&parsed.report_path, &parsed.map_dir)? {
        return Err("--report must be outside the source map directory in shadow mode".to_string());
    }
    if parsed.report_path.exists() {
        return Err("--report already exists; choose a new audit path".to_string());
    }
    Ok(parsed)
}

/// Executes `lt_loop_verify` with CLI arguments (excluding `argv[0]`).
pub fn run_loop_cli<WOut: Write, WErr: Write>(
    args: &[OsString],
    stdout: &mut WOut,
    stderr: &mut WErr,
) -> i32 {
    let parsed = match parse_loop_args(args) {
        Ok(p) => p,
        Err(msg) => {
            let _ = writeln!(stderr, "lt_loop_verify: {msg}");
            let _ = stderr.flush();
            return 2;
        }
    };
    if parsed.help {
        let _ = stdout.write_all(LOOP_USAGE.as_bytes());
        let _ = stdout.flush();
        return 0;
    }

    let map = files(&parsed.map_dir, None);
    let result = match read_poses(&map.poses_txt) {
        Ok(keyframes) => generate_loop_constraints_for_map(&map, &keyframes, &parsed.options),
        Err(err) => {
            let mut failed = LoopConstraintResult::default();
            failed.ok = false;
            failed.code = "loop_cli_failed".to_string();
            failed.message = err;
            failed
        }
    };

    let (report_written, report_error) = match write_loop_constraints_report(&parsed.report_path, &result) {
        Ok(()) => (true, String::new()),
        Err(err) => (false, err),
    };
    let report_str = parsed.report_path.to_string_lossy();
    let _ = writeln!(
        stdout,
        "{{\"ok\":{},\"mode\":\"shadow\",\"code\":\"{}\",\"candidate_count\":{},\
         \"verified_count\":{},\"accepted_constraint_count\":{},\"consensus_support_count\":{},\
         \"report\":\"{}\",\"report_error\":\"{}\"}}",
        if result.ok && report_written {
            "true"
        } else {
            "false"
        },
        json_escape(&result.code),
        result.report.candidate_count,
        result.report.geometrically_verified_count,
        result.report.accepted_constraint_count,
        result.report.consensus_support_count,
        json_escape(&report_str),
        json_escape(&report_error)
    );
    let _ = stdout.flush();
    if result.ok && report_written {
        0
    } else {
        2
    }
}

pub fn run_loop_cli_env() -> i32 {
    let args: Vec<OsString> = std::env::args_os().skip(1).collect();
    let mut stdout = io::stdout().lock();
    let mut stderr = io::stderr().lock();
    run_loop_cli(&args, &mut stdout, &mut stderr)
}
