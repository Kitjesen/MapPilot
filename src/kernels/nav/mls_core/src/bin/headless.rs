//! Headless JSON CLI for OctoPlanner3D global planning and session benchmarks.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::io::{self, Read};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use lingtu_map_io::common::{format_f64_json, json_escape_into, parse_json, JsonVal};
use lingtu_map_io::no_go::parse_no_go_regions_json;
use lingtu_mls_core::planner::LtMlsPlannerConfig;
use lingtu_mls_core::session::{
    default_planner_config, run_plan_once, MapIdentity, PlanRequest, PlanResult, PlannerSession,
};
use lingtu_mls_core::{LtMlsMetricRegion, LtMlsPoint, LtMlsPose};

fn write_json_f64(out: &mut String, value: f64) {
    if !value.is_finite() {
        out.push_str("null");
    } else {
        format_f64_json(value, out);
    }
}

struct BenchmarkOptions {
    samples: usize,
    cache_directory: PathBuf,
}

struct HeadlessRequest {
    map_path: String,
    plan: PlanRequest,
    benchmark: Option<BenchmarkOptions>,
}

struct BenchmarkResult {
    cold_prepare_ms: f64,
    warmup_ms: f64,
    query_ms: Vec<f64>,
    cache_restore_ms: f64,
    restored_query_ms: f64,
    prepare_count: u64,
    cache_load_count: u64,
    map_load_count: u64,
    restored_prepare_count: u64,
    restored_cache_load_count: u64,
    same_result: bool,
}

fn req_object<'a>(val: &'a JsonVal, ctx: &str) -> Result<&'a BTreeMap<String, JsonVal>, String> {
    val.as_object(ctx).map_err(|e| e.message)
}

fn req_str<'a>(obj: &'a BTreeMap<String, JsonVal>, key: &str) -> Result<&'a str, String> {
    match obj.get(key) {
        Some(JsonVal::String(s)) => Ok(s),
        Some(_) => Err(format!("invalid string field: {key}")),
        None => Err(format!("missing string field: {key}")),
    }
}

fn parse_point(obj: &BTreeMap<String, JsonVal>, key: &str) -> Result<LtMlsPoint, String> {
    let items = match obj.get(key) {
        Some(JsonVal::Array(a)) => a,
        Some(_) => return Err(format!("invalid numeric array field: {key}")),
        None => return Err(format!("missing numeric array field: {key}")),
    };
    if items.len() < 2 {
        return Err(format!("field must contain at least x and y: {key}"));
    }
    let coord = |idx: usize| -> Result<f64, String> {
        match items.get(idx) {
            Some(JsonVal::Number(v)) if v.is_finite() => Ok(*v),
            _ => Err(format!("invalid number in field: {key}")),
        }
    };
    let x = coord(0)?;
    let y = coord(1)?;
    let z = if items.len() >= 3 { coord(2)? } else { 0.0 };
    Ok(LtMlsPoint { x, y, z })
}

fn opt_f64(obj: &BTreeMap<String, JsonVal>, key: &str, default: f64) -> Result<f64, String> {
    match obj.get(key) {
        None => Ok(default),
        Some(JsonVal::Number(v)) if v.is_finite() => Ok(*v),
        Some(_) => Err(format!("invalid numeric option: {key}")),
    }
}

fn opt_i32(obj: &BTreeMap<String, JsonVal>, key: &str, default: i32) -> Result<i32, String> {
    match obj.get(key) {
        None => Ok(default),
        Some(JsonVal::Number(v))
            if v.is_finite()
                && v.fract() == 0.0
                && *v >= f64::from(i32::MIN)
                && *v <= f64::from(i32::MAX) =>
        {
            Ok(*v as i32)
        }
        Some(_) => Err(format!("invalid integer option: {key}")),
    }
}

fn opt_bool_u8(obj: &BTreeMap<String, JsonVal>, key: &str, default: u8) -> Result<u8, String> {
    match obj.get(key) {
        None => Ok(default),
        Some(JsonVal::Bool(b)) => Ok(u8::from(*b)),
        Some(_) => Err(format!("invalid boolean option: {key}")),
    }
}

macro_rules! for_planner_fields {
    ($mode:tt, $($arg:expr),+) => {
        for_planner_fields!(@$mode $($arg),+;
            (f64, robot_radius),
            (f64, body_offset_m),
            (f64, body_clearance_below_m),
            (f64, body_clearance_above_m),
            (i32, max_iterations),
            (i32, snap_search_radius_cells),
            (bool, body_collision),
            (bool, ground_support),
            (bool, direct_support_only, "LINGTU_NAV_OCTO_DIRECT_SUPPORT_ONLY"),
            (f64, search_resolution_m, "LINGTU_NAV_OCTO_SEARCH_RESOLUTION_M"),
            (f64, surface_closing_radius_m, "LINGTU_NAV_OCTO_SURFACE_CLOSING_RADIUS_M"),
            (f64, support_height_m, "LINGTU_NAV_OCTO_SUPPORT_HEIGHT_M"),
            (f64, support_height_tolerance_m),
            (f64, floor_change_penalty, "LINGTU_NAV_OCTO_FLOOR_CHANGE_PENALTY"),
            (f64, max_step_height, "LINGTU_NAV_OCTO_MAX_STEP_HEIGHT_M"),
            (f64, max_slope, "LINGTU_NAV_OCTO_MAX_SLOPE"),
            (i32, obstacle_clearance_radius_cells, "LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_RADIUS_CELLS"),
            (f64, obstacle_clearance_weight, "LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_WEIGHT"),
            (f64, terminal_goal_tolerance_m),
            (f64, terminal_goal_xy_tolerance_m),
            (f64, terminal_goal_z_tolerance_m),
        )
    };
    (@json $opts:expr, $body:expr; $(($kind:ident, $field:ident $(, $_env:literal)?)),* $(,)?) => {
        $(for_planner_fields!(@json_one $opts, $body, $kind, $field);)*
    };
    (@json_one $opts:expr, $body:expr, f64, $f:ident) => { $opts.$f = opt_f64($body, stringify!($f), $opts.$f)?; };
    (@json_one $opts:expr, $body:expr, i32, $f:ident) => { $opts.$f = opt_i32($body, stringify!($f), $opts.$f)?; };
    (@json_one $opts:expr, $body:expr, bool, $f:ident) => { $opts.$f = opt_bool_u8($body, stringify!($f), $opts.$f)?; };
    (@write $out:expr, $opts:expr; $(($kind:ident, $field:ident $(, $_env:literal)?)),* $(,)?) => {{
        let mut first = true;
        $(
            if !first { $out.push(','); }
            first = false;
            let _ = write!($out, "\"{}\":", stringify!($field));
            for_planner_fields!(@write_one $out, $opts.$field, $kind);
        )*
        let _ = first;
    }};
    (@write_one $out:expr, $v:expr, f64) => { write_json_f64($out, $v); };
    (@write_one $out:expr, $v:expr, i32) => { let _ = write!($out, "{}", $v); };
    (@write_one $out:expr, $v:expr, bool) => { $out.push_str(if $v != 0 { "true" } else { "false" }); };
    (@env $cfg:expr; $(($kind:ident, $field:ident $(, $env:literal)?)),* $(,)?) => {
        $(for_planner_fields!(@env_one $cfg, $kind, $field $(, $env)?);)*
    };
    (@env_one $cfg:expr, f64, $f:ident, $e:literal) => {
        if let Some(v) = std::env::var($e).ok().and_then(|s| s.trim().parse::<f64>().ok()).filter(|v| v.is_finite()) { $cfg.$f = v; }
    };
    (@env_one $cfg:expr, i32, $f:ident, $e:literal) => {
        if let Some(v) = std::env::var($e).ok().and_then(|s| s.trim().parse::<i32>().ok()) { $cfg.$f = v; }
    };
    (@env_one $cfg:expr, bool, $f:ident, $e:literal) => {
        if std::env::var($e).ok().is_some_and(|s| matches!(s.trim(), "1" | "true" | "TRUE" | "yes")) { $cfg.$f = 1; }
    };
    (@env_one $cfg:expr, $k:ident, $f:ident) => {};
}

fn apply_options(
    opts: &mut LtMlsPlannerConfig,
    body: &BTreeMap<String, JsonVal>,
) -> Result<(), String> {
    for_planner_fields!(json, opts, body);
    Ok(())
}

fn parse_optional_yaw(obj: &BTreeMap<String, JsonVal>, key: &str) -> Result<(f64, u8), String> {
    match obj.get(key) {
        None | Some(JsonVal::Null) => Ok((0.0, 0)),
        Some(JsonVal::Number(v)) if v.is_finite() => Ok((*v, 1)),
        Some(_) => Err(format!("invalid numeric option: {key}")),
    }
}

fn parse_request(input: &str) -> Result<HeadlessRequest, String> {
    let root = parse_json(input).map_err(|e| e.message)?;
    let obj = req_object(&root, "request")?;
    let map_path = req_str(obj, "map_path")?.to_string();
    let start_pt = parse_point(obj, "start")?;
    let goal_pt = parse_point(obj, "goal")?;
    let (start_yaw, start_has_yaw) = parse_optional_yaw(obj, "start_yaw")?;
    let (goal_yaw, goal_has_yaw) = parse_optional_yaw(obj, "goal_yaw")?;

    let mut plan = PlanRequest {
        start: LtMlsPose { point: start_pt, yaw: start_yaw, has_yaw: start_has_yaw },
        goal: LtMlsPose { point: goal_pt, yaw: goal_yaw, has_yaw: goal_has_yaw },
        ..PlanRequest::default()
    };

    if let Some(opts_val) = obj.get("options").filter(|v| !matches!(v, JsonVal::Null)) {
        apply_options(&mut plan.options, req_object(opts_val, "options")?)?;
    }

    let benchmark = match obj.get("benchmark") {
        None | Some(JsonVal::Null) => None,
        Some(val) => {
            let bench = req_object(val, "benchmark")?;
            let samples = match bench.get("samples") {
                None => 20usize,
                Some(JsonVal::Number(v))
                    if v.is_finite() && *v >= 1.0 && *v <= f64::from(i32::MAX) && v.fract() == 0.0 =>
                {
                    *v as usize
                }
                Some(_) => return Err("benchmark samples must be a positive integer".to_string()),
            };
            let cache_dir = req_str(bench, "cache_directory")?;
            if cache_dir.is_empty() {
                return Err("benchmark cache_directory must not be empty".to_string());
            }
            Some(BenchmarkOptions { samples, cache_directory: PathBuf::from(cache_dir) })
        }
    };

    if map_path.is_empty() {
        return Err("map_path must not be empty".to_string());
    }
    Ok(HeadlessRequest { map_path, plan, benchmark })
}

fn load_no_go_regions(map_path: &Path) -> Result<Vec<LtMlsMetricRegion>, String> {
    let no_go_path = map_path
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .map_or_else(|| PathBuf::from("no_go.json"), |d| d.join("no_go.json"));
    if !no_go_path.exists() {
        return Ok(Vec::new());
    }
    let text = std::fs::read_to_string(&no_go_path).map_err(|_| "cannot read no_go.json".to_string())?;
    parse_no_go_regions_json(&text)
        .map(|regs| {
            regs.into_iter()
                .map(|r| LtMlsMetricRegion {
                    min: LtMlsPoint { x: r.min[0], y: r.min[1], z: r.min[2] },
                    max: LtMlsPoint { x: r.max[0], y: r.max[1], z: r.max[2] },
                })
                .collect()
        })
        .map_err(|e| e.message)
}

fn same_plan_result(a: &PlanResult, b: &PlanResult) -> bool {
    if a.ok != b.ok
        || a.reached_goal != b.reached_goal
        || a.failure_reason != b.failure_reason
        || a.path.len() != b.path.len()
        || (a.meta.used_rust_graph != 0) != (b.meta.used_rust_graph != 0)
        || a.rust_fallback != b.rust_fallback
    {
        return false;
    }
    a.path
        .iter()
        .zip(b.path.iter())
        .all(|(p, q)| p.point.x == q.point.x && p.point.y == q.point.y && p.point.z == q.point.z)
}

fn elapsed_ms(started: Instant) -> f64 {
    started.elapsed().as_secs_f64() * 1000.0
}

fn write_f64_kv(out: &mut String, key: &str, value: f64) {
    let _ = write!(out, ",\"{key}\":");
    write_json_f64(out, value);
}

fn write_str_kv(out: &mut String, key: &str, value: &str) {
    let _ = write!(out, ",\"{key}\":");
    json_escape_into(value, out);
}

fn run_benchmark(
    request: &HeadlessRequest,
    bench: &BenchmarkOptions,
    no_go: &[LtMlsMetricRegion],
) -> Result<(PlanResult, BenchmarkResult), String> {
    if bench.cache_directory.exists()
        && std::fs::read_dir(&bench.cache_directory)
            .map_err(|e| format!("cannot inspect benchmark cache_directory: {e}"))?
            .next()
            .is_some()
    {
        return Err("benchmark cache_directory must be empty for a cold preparation".to_string());
    }

    let identity = MapIdentity::new(request.map_path.clone(), 1, "map");
    let timed_prepare = |s: &PlannerSession| -> Result<f64, String> {
        let t = Instant::now();
        s.prepare(&request.map_path, &identity, &request.plan.options, || false)
            .map_err(|e| e.0)?;
        Ok(elapsed_ms(t))
    };
    let timed_run = |s: &PlannerSession| -> Result<(PlanResult, f64), String> {
        let t = Instant::now();
        let res = s
            .run(&request.map_path, &identity, &request.plan, no_go, || false)
            .map_err(|e| e.0)?;
        Ok((res, elapsed_ms(t)))
    };

    let session = PlannerSession::new(Some(bench.cache_directory.clone()));
    let cold_prepare_ms = timed_prepare(&session)?;
    let (result, warmup_ms) = timed_run(&session)?;

    let mut query_ms = Vec::with_capacity(bench.samples);
    let mut same_result = true;
    for _ in 0..bench.samples {
        let (next, ms) = timed_run(&session)?;
        query_ms.push(ms);
        same_result &= same_plan_result(&result, &next);
    }
    let stats = session.stats();

    let restored = PlannerSession::new(Some(bench.cache_directory.clone()));
    let cache_restore_ms = timed_prepare(&restored)?;
    let (restored_result, restored_query_ms) = timed_run(&restored)?;
    same_result &= same_plan_result(&result, &restored_result);
    let restored_stats = restored.stats();

    Ok((
        result,
        BenchmarkResult {
            cold_prepare_ms,
            warmup_ms,
            query_ms,
            cache_restore_ms,
            restored_query_ms,
            prepare_count: stats.prepare_count,
            cache_load_count: stats.cache_load_count,
            map_load_count: stats.map_load_count,
            restored_prepare_count: restored_stats.prepare_count,
            restored_cache_load_count: restored_stats.cache_load_count,
            same_result,
        },
    ))
}

fn write_constraints(out: &mut String, opts: &LtMlsPlannerConfig) {
    out.push_str("\"constraints\":{");
    for_planner_fields!(write, out, opts);
    out.push('}');
}

fn format_error(message: &str) -> String {
    let mut out = String::with_capacity(512 + message.len());
    out.push_str("{\"planner\":\"octoplanner3d\",\"protocol_version\":1,\"ok\":false");
    write_str_kv(&mut out, "error", message);
    out.push_str(
        ",\"diagnostics\":{\"source\":\"octoplanner3d_headless\",\"ros2_required\":false,\"pcd_conversion\":false,\"octomap_file\":false,",
    );
    write_constraints(&mut out, &default_planner_config());
    out.push_str("}}");
    out
}

fn format_success(result: &PlanResult, benchmark: Option<&BenchmarkResult>) -> String {
    let mut out = String::with_capacity(1024 + result.path.len() * 48);
    let _ = write!(out, "{{\"planner\":\"octoplanner3d\",\"protocol_version\":1,\"ok\":{}", result.ok);
    if !result.ok {
        let err = if result.failure_reason.is_empty() { "empty_path" } else { &result.failure_reason };
        write_str_kv(&mut out, "error", err);
    }
    out.push_str(",\"path\":[");
    for (i, pose) in result.path.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push('[');
        write_json_f64(&mut out, pose.point.x);
        out.push(',');
        write_json_f64(&mut out, pose.point.y);
        out.push(',');
        write_json_f64(&mut out, pose.point.z);
        out.push(']');
    }
    let _ = write!(
        out,
        "],\"reached_goal\":{},\"diagnostics\":{{\"source\":\"octoplanner3d_headless\",\"ros2_required\":false,\"pcd_conversion\":false,\"octomap_file\":false,\"path_points\":{},\"used_surface_graph\":{},\"used_rust_graph\":{},\"rust_fallback\":{}",
        result.reached_goal,
        result.path.len(),
        result.meta.used_surface_graph != 0,
        result.meta.used_rust_graph != 0,
        result.rust_fallback,
    );
    write_str_kv(&mut out, "rust_failure_kind", result.rust_failure_kind);
    write_str_kv(&mut out, "rust_failure", &result.rust_failure);
    write_str_kv(&mut out, "rust_failure_stage", result.rust_failure_stage);
    let c = result.meta.failure_cell;
    let _ = write!(
        out,
        ",\"rust_failure_segment\":{},\"rust_failure_cell\":[{},{},{}],\"rust_query_failures\":{}",
        result.meta.failure_segment, c.x, c.y, c.z, result.rust_query_failures,
    );
    for (k, v) in [
        ("goal_error_m", result.goal_error_m),
        ("goal_xy_error_m", result.goal_xy_error_m),
        ("goal_z_error_m", result.goal_z_error_m),
        ("elapsed_ms", result.elapsed_ms),
    ] {
        write_f64_kv(&mut out, k, v);
    }
    out.push(',');
    write_constraints(&mut out, &result.options);
    out.push('}');

    if let Some(b) = benchmark {
        let mut sorted = b.query_ms.clone();
        sorted.sort_by(f64::total_cmp);
        let n = sorted.len();
        let median = if n % 2 == 0 { (sorted[n / 2 - 1] + sorted[n / 2]) * 0.5 } else { sorted[n / 2] };
        let p95_idx = ((n as f64 * 0.95).ceil() as usize).saturating_sub(1).min(n - 1);
        let _ = write!(out, ",\"benchmark\":{{\"samples\":{n}");
        for (k, v) in [
            ("cold_prepare_ms", b.cold_prepare_ms),
            ("warmup_ms", b.warmup_ms),
            ("warm_query_median_ms", median),
            ("warm_query_p95_ms", sorted[p95_idx]),
            ("cache_restore_ms", b.cache_restore_ms),
            ("restored_query_ms", b.restored_query_ms),
        ] {
            write_f64_kv(&mut out, k, v);
        }
        let _ = write!(
            out,
            ",\"prepare_count\":{},\"cache_load_count\":{},\"map_load_count\":{},\"restored_prepare_count\":{},\"restored_cache_load_count\":{},\"same_result\":{},\"query_ms\":[",
            b.prepare_count, b.cache_load_count, b.map_load_count,
            b.restored_prepare_count, b.restored_cache_load_count, b.same_result,
        );
        for (i, &ms) in b.query_ms.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            write_json_f64(&mut out, ms);
        }
        out.push_str("]}");
    }
    out.push('}');
    out
}

fn execute(input: &str) -> Result<(String, bool), String> {
    let request = parse_request(input)?;
    let no_go = load_no_go_regions(Path::new(&request.map_path))?;
    let (result, bench) = match request.benchmark.as_ref() {
        Some(opts) => {
            let (r, b) = run_benchmark(&request, opts, &no_go)?;
            (r, Some(b))
        }
        None => (
            run_plan_once(&request.map_path, &request.plan, &no_go, || false).map_err(|e| e.0)?,
            None,
        ),
    };
    Ok((format_success(&result, bench.as_ref()), result.ok))
}

fn run_prebuild(args: &[String]) -> ExitCode {
    let (mut map_path, mut cache_dir, mut map_id) = (None, None, None);
    let (mut frame_id, mut force, mut i) = ("map".to_string(), false, 0usize);
    while i < args.len() {
        let next = args.get(i + 1);
        match args[i].as_str() {
            "--prebuild" if next.is_some_and(|s| !s.starts_with("--")) => {
                map_path = next.map(PathBuf::from);
                i += 1;
            }
            "--cache-dir" if next.is_some() => { cache_dir = next.map(PathBuf::from); i += 1; }
            "--map-id" if next.is_some() => { map_id = next.cloned(); i += 1; }
            "--frame-id" if next.is_some() => { frame_id = next.unwrap().clone(); i += 1; }
            "--force" => force = true,
            _ => {}
        }
        i += 1;
    }
    let Some(map_path) = map_path else {
        println!("{}", format_error("--prebuild requires <map.pcd>"));
        return ExitCode::from(2);
    };
    let resolved_id = map_id.unwrap_or_else(|| {
        map_path
            .parent()
            .and_then(|p| p.file_name())
            .and_then(|s| s.to_str())
            .filter(|s| !s.is_empty())
            .unwrap_or("offline")
            .to_string()
    });
    let identity = MapIdentity::new(resolved_id, 1, frame_id);
    let mut cfg = default_planner_config();
    for_planner_fields!(env, cfg);
    match lingtu_mls_core::offline::compile_map_to_cache(
        &map_path, &identity, &cfg, cache_dir.as_deref(), force,
    ) {
        Ok(rep) => {
            let mut out = String::from("{\"ok\":true,\"mode\":\"offline_prebuild\"");
            write_f64_kv(&mut out, "resolution_m", rep.resolution_m);
            let _ = write!(
                out,
                ",\"occupied_cells\":{},\"observed_surfaces\":{},\"inferred_surfaces\":{},\"nodes\":{},\"edges\":{},\"trajectory_poses\":{},\"cache_hit\":{}",
                rep.occupied_cells, rep.observed_surfaces, rep.inferred_surfaces,
                rep.nodes, rep.edges, rep.trajectory_poses, rep.cache_hit,
            );
            write_f64_kv(&mut out, "elapsed_ms", rep.elapsed_ms);
            write_str_kv(&mut out, "cache_path", &rep.cache_path.display().to_string());
            out.push('}');
            println!("{out}");
            ExitCode::SUCCESS
        }
        Err(err) => {
            println!("{}", format_error(&err.0));
            ExitCode::from(1)
        }
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "--prebuild") {
        return run_prebuild(&args);
    }
    let mut input = String::new();
    if let Err(err) = io::stdin().read_to_string(&mut input) {
        println!("{}", format_error(&format!("failed to read stdin: {err}")));
        return ExitCode::from(1);
    }
    match execute(&input) {
        Ok((json, ok)) => {
            println!("{json}");
            if ok {
                ExitCode::SUCCESS
            } else {
                ExitCode::from(2)
            }
        }
        Err(msg) => {
            println!("{}", format_error(&msg));
            ExitCode::from(1)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEST_SEQ: AtomicU64 = AtomicU64::new(0);

    // Parses nested options, benchmark, escapes, and duplicate key text inside strings.
    #[test]
    fn parse_nested_and_escaped_request() {
        let input = r#"{
            "map_path": "D:\\maps\\\"start\":[9,9,9]\\sub\\map.pcd",
            "note": "{\"options\":{\"robot_radius\":99.0}}",
            "start": [1.25, -2.5, 0.35],
            "goal": [4.0, 5.0],
            "start_yaw": 0.5,
            "goal_yaw": null,
            "options": {
                "robot_radius": 0.22,
                "max_iterations": 12345,
                "body_collision": true,
                "support_depth_cells": 2,
                "same_floor_preference": true,
                "preblocked_costmap_weight": 1.0,
                "nested_ignored": {"max_iterations": 1, "start": [0, 0, 0]}
            },
            "benchmark": {
                "samples": 5,
                "cache_directory": "C:\\cache\\dir\t1"
            }
        }"#;
        let req = parse_request(input).unwrap();
        assert_eq!(req.map_path, "D:\\maps\\\"start\":[9,9,9]\\sub\\map.pcd");
        assert_eq!(req.plan.start.point.x, 1.25);
        assert_eq!(req.plan.start.point.y, -2.5);
        assert_eq!(req.plan.start.point.z, 0.35);
        assert_eq!(req.plan.start.has_yaw, 1);
        assert_eq!(req.plan.start.yaw, 0.5);
        assert_eq!(req.plan.goal.point.x, 4.0);
        assert_eq!(req.plan.goal.point.y, 5.0);
        assert_eq!(req.plan.goal.point.z, 0.0);
        assert_eq!(req.plan.goal.has_yaw, 0);
        assert_eq!(req.plan.options.robot_radius, 0.22);
        assert_eq!(req.plan.options.max_iterations, 12345);
        assert_eq!(req.plan.options.body_collision, 1);
        let bench = req.benchmark.unwrap();
        assert_eq!(bench.samples, 5);
        assert_eq!(bench.cache_directory, PathBuf::from("C:\\cache\\dir\t1"));
    }

    // Validates benchmark.samples bounds with the exact legacy error message.
    #[test]
    fn reject_invalid_benchmark_samples() {
        for samples in ["0", "-1", "1.5", "2147483648"] {
            let input = format!(
                r#"{{"map_path":"m.pcd","start":[0,0,0],"goal":[1,0,0],"benchmark":{{"samples":{samples},"cache_directory":"c"}}}}"#
            );
            let err = parse_request(&input).err().unwrap();
            assert_eq!(err, "benchmark samples must be a positive integer");
        }
    }

    // Escapes Windows backslashes, quotes, and control chars into valid round-trip JSON.
    #[test]
    fn escape_windows_paths_and_controls() {
        let msg = "map_path does not exist: D:\\missing\\\"dir\"\\a\nb\rc\td\x07.pcd";
        let rendered = format_error(msg);
        let parsed = parse_json(&rendered).unwrap();
        let obj = req_object(&parsed, "error").unwrap();
        assert_eq!(req_str(obj, "error").unwrap(), msg);
        let diag = req_object(obj.get("diagnostics").unwrap(), "diag").unwrap();
        assert_eq!(diag.get("octomap_file"), Some(&JsonVal::Bool(false)));
        assert_eq!(diag.get("pcd_conversion"), Some(&JsonVal::Bool(false)));
    }

    // Runs normal, no-go detour, and benchmark flows end-to-end on a temp PCD map.
    #[test]
    fn end_to_end_pcd_and_benchmark() {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "lingtu_headless_bin_{}_{seq}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let map = dir.join("map.pcd");
        let mut pcd = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
        );
        for x in -10..=10 {
            for y in -6..=6 {
                let _ = writeln!(
                    pcd,
                    "{} {} 0.0",
                    (x as f64 + 0.5) * 0.2,
                    (y as f64 + 0.5) * 0.2
                );
            }
        }
        std::fs::write(&map, pcd).unwrap();

        let mut map_json = String::new();
        json_escape_into(&map.to_string_lossy(), &mut map_json);
        let mut cache_json = String::new();
        json_escape_into(&dir.join("cache").to_string_lossy(), &mut cache_json);

        let req = format!(
            r#"{{"map_path":{map_json},"start":[-1.5,0.1,0.35],"goal":[1.5,0.1,0.35],"options":{{"robot_radius":0.15,"support_height_m":0.35,"support_height_tolerance_m":0.05,"search_resolution_m":0.2}},"benchmark":{{"samples":2,"cache_directory":{cache_json}}}}}"#
        );
        let (out, ok) = execute(&req).unwrap();
        assert!(ok, "expected valid plan: {out}");
        let doc = parse_json(&out).unwrap();
        let root = req_object(&doc, "root").unwrap();
        assert_eq!(root.get("ok"), Some(&JsonVal::Bool(true)));
        let bench = req_object(root.get("benchmark").unwrap(), "benchmark").unwrap();
        assert_eq!(bench.get("same_result"), Some(&JsonVal::Bool(true)));
        assert_eq!(bench.get("prepare_count"), Some(&JsonVal::Number(1.0)));
        assert_eq!(
            bench.get("restored_cache_load_count"),
            Some(&JsonVal::Number(1.0))
        );

        // Full-width no_go.json blocks the corridor.
        std::fs::write(
            dir.join("no_go.json"),
            r#"{"schema":"lingtu.no_go.v1","frame_id":"map","regions":[{"id":"wall","min":[-0.2,-3.0,-0.5],"max":[0.2,3.0,1.5]}]}"#,
        )
        .unwrap();
        let blocked_req = format!(
            r#"{{"map_path":{map_json},"start":[-1.5,0.1,0.35],"goal":[1.5,0.1,0.35],"options":{{"robot_radius":0.15,"support_height_m":0.35,"support_height_tolerance_m":0.05,"search_resolution_m":0.2}}}}"#
        );
        let (blocked_out, blocked_ok) = execute(&blocked_req).unwrap();
        assert!(!blocked_ok, "expected no_go wall to block route: {blocked_out}");
        assert!(parse_json(&blocked_out).is_ok());

        let _ = std::fs::remove_dir_all(&dir);
    }
}
