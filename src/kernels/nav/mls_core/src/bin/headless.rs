//! Headless JSON CLI for OctoPlanner3D global planning and session benchmarks.

use std::collections::{BTreeMap, HashSet};
use std::fmt::Write as _;
use std::io::{self, BufRead, Read};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::{Instant, UNIX_EPOCH};

use lingtu_mls_core::planner::LtMlsPlannerConfig;
use lingtu_mls_core::session::{
    default_planner_config, run_plan_once, MapIdentity, PlanRequest, PlanResult, PlannerSession,
};
use lingtu_mls_core::{LtMlsMetricRegion, LtMlsPoint, LtMlsPose};

const MAX_JSON_DEPTH: usize = 64;

#[derive(Clone, Debug, PartialEq)]
enum JsonVal {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<JsonVal>),
    Object(BTreeMap<String, JsonVal>),
}

struct JsonParser<'a> {
    bytes: &'a [u8],
    pos: usize,
    depth: usize,
}

impl<'a> JsonParser<'a> {
    fn new(input: &'a str) -> Self {
        Self {
            bytes: input.as_bytes(),
            pos: 0,
            depth: 0,
        }
    }

    fn err(&self, msg: &str) -> String {
        format!("JSON error at byte {}: {msg}", self.pos)
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len()
            && matches!(self.bytes[self.pos], b' ' | b'\t' | b'\r' | b'\n')
        {
            self.pos += 1;
        }
    }

    fn eat(&mut self, ch: u8) -> bool {
        if self.bytes.get(self.pos) == Some(&ch) {
            self.pos += 1;
            true
        } else {
            false
        }
    }

    fn expect(&mut self, ch: u8) -> Result<(), String> {
        if self.eat(ch) {
            Ok(())
        } else {
            Err(self.err(&format!("expected '{}'", ch as char)))
        }
    }

    fn parse_value(&mut self) -> Result<JsonVal, String> {
        match self.bytes.get(self.pos) {
            Some(b'{') => self.parse_object(),
            Some(b'[') => self.parse_array(),
            Some(b'"') => self.parse_string().map(JsonVal::String),
            Some(b't') => self.eat_literal(b"true").map(|()| JsonVal::Bool(true)),
            Some(b'f') => self.eat_literal(b"false").map(|()| JsonVal::Bool(false)),
            Some(b'n') => self.eat_literal(b"null").map(|()| JsonVal::Null),
            Some(b'-' | b'0'..=b'9') => self.parse_number().map(JsonVal::Number),
            Some(_) => Err(self.err("unexpected token")),
            None => Err(self.err("expected value")),
        }
    }

    fn eat_literal(&mut self, lit: &[u8]) -> Result<(), String> {
        if self.bytes.get(self.pos..self.pos + lit.len()) == Some(lit) {
            self.pos += lit.len();
            Ok(())
        } else {
            Err(self.err("invalid literal"))
        }
    }

    fn parse_object(&mut self) -> Result<JsonVal, String> {
        if self.depth >= MAX_JSON_DEPTH {
            return Err(self.err("nesting depth exceeded"));
        }
        self.depth += 1;
        self.expect(b'{')?;
        self.skip_ws();
        let mut map = BTreeMap::new();
        if !self.eat(b'}') {
            loop {
                self.skip_ws();
                if self.bytes.get(self.pos) != Some(&b'"') {
                    return Err(self.err("object key must be a string"));
                }
                let key = self.parse_string()?;
                self.skip_ws();
                self.expect(b':')?;
                self.skip_ws();
                let val = self.parse_value()?;
                map.insert(key, val);
                self.skip_ws();
                if self.eat(b'}') {
                    break;
                }
                self.expect(b',')?;
            }
        }
        self.depth -= 1;
        Ok(JsonVal::Object(map))
    }

    fn parse_array(&mut self) -> Result<JsonVal, String> {
        if self.depth >= MAX_JSON_DEPTH {
            return Err(self.err("nesting depth exceeded"));
        }
        self.depth += 1;
        self.expect(b'[')?;
        self.skip_ws();
        let mut items = Vec::new();
        if !self.eat(b']') {
            loop {
                self.skip_ws();
                items.push(self.parse_value()?);
                self.skip_ws();
                if self.eat(b']') {
                    break;
                }
                self.expect(b',')?;
            }
        }
        self.depth -= 1;
        Ok(JsonVal::Array(items))
    }

    fn parse_hex4(&mut self) -> Result<u32, String> {
        if self.bytes.len().saturating_sub(self.pos) < 4 {
            return Err(self.err("truncated unicode escape"));
        }
        let mut code = 0u32;
        for _ in 0..4 {
            let b = self.bytes[self.pos];
            self.pos += 1;
            let digit = match b {
                b'0'..=b'9' => (b - b'0') as u32,
                b'a'..=b'f' => (b - b'a' + 10) as u32,
                b'A'..=b'F' => (b - b'A' + 10) as u32,
                _ => return Err(self.err("invalid hex digit in unicode escape")),
            };
            code = (code << 4) | digit;
        }
        Ok(code)
    }

    fn parse_string(&mut self) -> Result<String, String> {
        self.expect(b'"')?;
        let mut out = Vec::new();
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            self.pos += 1;
            if b == b'"' {
                return String::from_utf8(out).map_err(|_| self.err("invalid UTF-8 in string"));
            }
            if b < 0x20 {
                return Err(self.err("unescaped control character in string"));
            }
            if b != b'\\' {
                out.push(b);
                continue;
            }
            let Some(&esc) = self.bytes.get(self.pos) else {
                return Err(self.err("truncated escape sequence"));
            };
            self.pos += 1;
            match esc {
                b'"' => out.push(b'"'),
                b'\\' => out.push(b'\\'),
                b'/' => out.push(b'/'),
                b'b' => out.push(0x08),
                b'f' => out.push(0x0C),
                b'n' => out.push(b'\n'),
                b'r' => out.push(b'\r'),
                b't' => out.push(b'\t'),
                b'u' => {
                    let hi = self.parse_hex4()?;
                    let cp = if (0xD800..=0xDBFF).contains(&hi) {
                        if self.bytes.get(self.pos..self.pos + 2) != Some(b"\\u") {
                            return Err(self.err("missing low surrogate escape"));
                        }
                        self.pos += 2;
                        let lo = self.parse_hex4()?;
                        if !(0xDC00..=0xDFFF).contains(&lo) {
                            return Err(self.err("invalid low surrogate escape"));
                        }
                        0x10000 + (((hi - 0xD800) << 10) | (lo - 0xDC00))
                    } else if (0xDC00..=0xDFFF).contains(&hi) {
                        return Err(self.err("unexpected low surrogate escape"));
                    } else {
                        hi
                    };
                    let ch = char::from_u32(cp).ok_or_else(|| self.err("invalid unicode scalar"))?;
                    let mut buf = [0u8; 4];
                    out.extend_from_slice(ch.encode_utf8(&mut buf).as_bytes());
                }
                _ => return Err(self.err("invalid escape sequence")),
            }
        }
        Err(self.err("unterminated string"))
    }

    fn parse_number(&mut self) -> Result<f64, String> {
        let start = self.pos;
        if self.eat(b'-') && self.pos >= self.bytes.len() {
            return Err(self.err("truncated number"));
        }
        if self.eat(b'0') {
            if self.bytes.get(self.pos).is_some_and(u8::is_ascii_digit) {
                return Err(self.err("leading zero in number"));
            }
        } else {
            if !self.bytes.get(self.pos).is_some_and(u8::is_ascii_digit) {
                return Err(self.err("invalid number"));
            }
            while self.bytes.get(self.pos).is_some_and(u8::is_ascii_digit) {
                self.pos += 1;
            }
        }
        if self.eat(b'.') {
            if !self.bytes.get(self.pos).is_some_and(u8::is_ascii_digit) {
                return Err(self.err("invalid fraction"));
            }
            while self.bytes.get(self.pos).is_some_and(u8::is_ascii_digit) {
                self.pos += 1;
            }
        }
        if matches!(self.bytes.get(self.pos), Some(b'e' | b'E')) {
            self.pos += 1;
            if matches!(self.bytes.get(self.pos), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            if !self.bytes.get(self.pos).is_some_and(u8::is_ascii_digit) {
                return Err(self.err("invalid exponent"));
            }
            while self.bytes.get(self.pos).is_some_and(u8::is_ascii_digit) {
                self.pos += 1;
            }
        }
        let text = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|_| self.err("invalid UTF-8 in number"))?;
        let val: f64 = text.parse().map_err(|_| self.err("invalid number"))?;
        if !val.is_finite() {
            return Err(self.err("non-finite number"));
        }
        Ok(val)
    }
}

fn parse_json(input: &str) -> Result<JsonVal, String> {
    let mut parser = JsonParser::new(input);
    parser.skip_ws();
    let val = parser.parse_value()?;
    parser.skip_ws();
    if parser.pos != parser.bytes.len() {
        return Err(parser.err("unexpected trailing data"));
    }
    Ok(val)
}

fn write_json_str(out: &mut String, value: &str) {
    out.push('"');
    for ch in value.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0C}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

fn write_json_f64(out: &mut String, value: f64) {
    if !value.is_finite() {
        out.push_str("null");
    } else if value == 0.0 {
        out.push('0');
    } else {
        let _ = write!(out, "{value}");
    }
}

struct BenchmarkOptions {
    samples: usize,
    cache_directory: PathBuf,
}

struct HeadlessRequest {
    request_id: Option<String>,
    map_path: String,
    no_go_path: Option<PathBuf>,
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
    match val {
        JsonVal::Object(map) => Ok(map),
        _ => Err(format!("{ctx} must be a JSON object")),
    }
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

fn apply_options(opts: &mut LtMlsPlannerConfig, body: &BTreeMap<String, JsonVal>) -> Result<(), String> {
    opts.robot_radius = opt_f64(body, "robot_radius", opts.robot_radius)?;
    opts.body_offset_m = opt_f64(body, "body_offset_m", opts.body_offset_m)?;
    opts.body_clearance_below_m =
        opt_f64(body, "body_clearance_below_m", opts.body_clearance_below_m)?;
    opts.body_clearance_above_m =
        opt_f64(body, "body_clearance_above_m", opts.body_clearance_above_m)?;
    opts.max_iterations = opt_i32(body, "max_iterations", opts.max_iterations)?;
    opts.snap_search_radius_cells = opt_i32(
        body,
        "snap_search_radius_cells",
        opts.snap_search_radius_cells,
    )?;
    opts.body_collision = opt_bool_u8(body, "body_collision", opts.body_collision)?;
    opts.ground_support = opt_bool_u8(body, "ground_support", opts.ground_support)?;
    opts.direct_support_only = opt_bool_u8(body, "direct_support_only", opts.direct_support_only)?;
    opts.search_resolution_m = opt_f64(body, "search_resolution_m", opts.search_resolution_m)?;
    opts.surface_closing_radius_m = opt_f64(
        body,
        "surface_closing_radius_m",
        opts.surface_closing_radius_m,
    )?;
    opts.support_height_m = opt_f64(body, "support_height_m", opts.support_height_m)?;
    opts.support_height_tolerance_m = opt_f64(
        body,
        "support_height_tolerance_m",
        opts.support_height_tolerance_m,
    )?;
    opts.floor_change_penalty = opt_f64(body, "floor_change_penalty", opts.floor_change_penalty)?;
    opts.max_step_height = opt_f64(body, "max_step_height", opts.max_step_height)?;
    opts.max_slope = opt_f64(body, "max_slope", opts.max_slope)?;
    opts.obstacle_clearance_radius_cells = opt_i32(
        body,
        "obstacle_clearance_radius_cells",
        opts.obstacle_clearance_radius_cells,
    )?;
    opts.obstacle_clearance_weight = opt_f64(
        body,
        "obstacle_clearance_weight",
        opts.obstacle_clearance_weight,
    )?;
    opts.terminal_goal_tolerance_m = opt_f64(
        body,
        "terminal_goal_tolerance_m",
        opts.terminal_goal_tolerance_m,
    )?;
    opts.terminal_goal_xy_tolerance_m = opt_f64(
        body,
        "terminal_goal_xy_tolerance_m",
        opts.terminal_goal_xy_tolerance_m,
    )?;
    opts.terminal_goal_z_tolerance_m = opt_f64(
        body,
        "terminal_goal_z_tolerance_m",
        opts.terminal_goal_z_tolerance_m,
    )?;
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
    let root = parse_json(input)?;
    let obj = req_object(&root, "request")?;
    let request_id = match obj.get("id") {
        None | Some(JsonVal::Null) => None,
        Some(JsonVal::String(s)) => Some(s.clone()),
        Some(_) => return Err("invalid string field: id".to_string()),
    };
    let map_path = req_str(obj, "map_path")?.to_string();
    let no_go_path = match obj.get("no_go_path") {
        None | Some(JsonVal::Null) => None,
        Some(JsonVal::String(s)) if !s.is_empty() => Some(PathBuf::from(s)),
        Some(_) => return Err("invalid string field: no_go_path".to_string()),
    };
    let start_pt = parse_point(obj, "start")?;
    let goal_pt = parse_point(obj, "goal")?;
    let (start_yaw, start_has_yaw) = parse_optional_yaw(obj, "start_yaw")?;
    let (goal_yaw, goal_has_yaw) = parse_optional_yaw(obj, "goal_yaw")?;

    let mut plan = PlanRequest {
        start: LtMlsPose {
            point: start_pt,
            yaw: start_yaw,
            has_yaw: start_has_yaw,
        },
        goal: LtMlsPose {
            point: goal_pt,
            yaw: goal_yaw,
            has_yaw: goal_has_yaw,
        },
        ..PlanRequest::default()
    };

    if let Some(opts_val) = obj.get("options") {
        if !matches!(opts_val, JsonVal::Null) {
            apply_options(&mut plan.options, req_object(opts_val, "options")?)?;
        }
    }

    let benchmark = match obj.get("benchmark") {
        None | Some(JsonVal::Null) => None,
        Some(val) => {
            let bench = req_object(val, "benchmark")?;
            let samples = match bench.get("samples") {
                None => 20usize,
                Some(JsonVal::Number(v))
                    if v.is_finite()
                        && *v >= 1.0
                        && *v <= f64::from(i32::MAX)
                        && v.fract() == 0.0 =>
                {
                    *v as usize
                }
                Some(_) => {
                    return Err("benchmark samples must be a positive integer".to_string());
                }
            };
            let cache_dir = req_str(bench, "cache_directory")?;
            if cache_dir.is_empty() {
                return Err("benchmark cache_directory must not be empty".to_string());
            }
            Some(BenchmarkOptions {
                samples,
                cache_directory: PathBuf::from(cache_dir),
            })
        }
    };

    if map_path.is_empty() {
        return Err("map_path must not be empty".to_string());
    }
    Ok(HeadlessRequest {
        request_id,
        map_path,
        no_go_path,
        plan,
        benchmark,
    })
}

fn extract_request_id(input: &str) -> Option<String> {
    let JsonVal::Object(map) = parse_json(input).ok()? else {
        return None;
    };
    match map.get("id") {
        Some(JsonVal::String(s)) => Some(s.clone()),
        _ => None,
    }
}

fn parse_no_go_json(text: &str) -> Result<Vec<LtMlsMetricRegion>, String> {
    let root = parse_json(text)?;
    let obj = req_object(&root, "no-go document")?;
    let schema = req_str(obj, "schema")?;
    let frame_id = req_str(obj, "frame_id")?;
    if schema != "lingtu.no_go.v1" || frame_id != "map" {
        return Err("no-go document requires lingtu.no_go.v1 in frame map".to_string());
    }
    let items = match obj.get("regions") {
        Some(JsonVal::Array(a)) => a,
        _ => return Err("no-go document missing regions".to_string()),
    };
    let mut regions = Vec::with_capacity(items.len());
    let mut seen_ids = HashSet::with_capacity(items.len());
    for item in items {
        let entry = req_object(item, "region")?;
        let id = req_str(entry, "id")?;
        if id.is_empty()
            || id.len() > 128
            || !id
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
        {
            return Err("region id must use letters, digits, '_' or '-'".to_string());
        }
        if let Some(label_val) = entry.get("label") {
            match label_val {
                JsonVal::String(s) if s.len() <= 512 => {}
                _ => return Err("invalid region label or kind".to_string()),
            }
        }
        if let Some(kind_val) = entry.get("kind") {
            match kind_val {
                JsonVal::String(s) if s == "no_go" || s == "glass" => {}
                _ => return Err("invalid region label or kind".to_string()),
            }
        }
        let read_vec3 = |field: &str| -> Result<[f64; 3], String> {
            let arr = match entry.get(field) {
                Some(JsonVal::Array(a)) if a.len() == 3 => a,
                _ => return Err(format!("no-go {field} needs three values")),
            };
            let mut out = [0.0; 3];
            for axis in 0..3 {
                match arr[axis] {
                    JsonVal::Number(v) if v.is_finite() => out[axis] = v,
                    _ => return Err(format!("no-go {field} must be finite")),
                }
            }
            Ok(out)
        };
        let min = read_vec3("min")?;
        let max = read_vec3("max")?;
        for axis in 0..3 {
            if min[axis] >= max[axis] {
                return Err(
                    "no-go bounds must be finite with min below max on every axis".to_string(),
                );
            }
        }
        if !seen_ids.insert(id.to_string()) {
            return Err("duplicate no-go region id".to_string());
        }
        regions.push(LtMlsMetricRegion {
            min: LtMlsPoint {
                x: min[0],
                y: min[1],
                z: min[2],
            },
            max: LtMlsPoint {
                x: max[0],
                y: max[1],
                z: max[2],
            },
        });
    }
    Ok(regions)
}

fn no_go_path_for_map(map_path: &Path) -> PathBuf {
    match map_path.parent() {
        Some(dir) if !dir.as_os_str().is_empty() => dir.join("no_go.json"),
        _ => PathBuf::from("no_go.json"),
    }
}

fn file_stamp(path: &Path) -> Option<(u64, i64)> {
    let meta = std::fs::metadata(path).ok()?;
    let mtime_ns = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_nanos().min(i64::MAX as u128) as i64)
        .unwrap_or(0);
    Some((meta.len(), mtime_ns))
}

fn load_no_go_from_path(no_go_path: &Path, required: bool) -> Result<Vec<LtMlsMetricRegion>, String> {
    if !no_go_path.exists() {
        if required {
            return Err("cannot read no_go.json".to_string());
        }
        return Ok(Vec::new());
    }
    let text =
        std::fs::read_to_string(no_go_path).map_err(|_| "cannot read no_go.json".to_string())?;
    parse_no_go_json(&text)
}

fn load_no_go_regions(map_path: &Path) -> Result<Vec<LtMlsMetricRegion>, String> {
    load_no_go_from_path(&no_go_path_for_map(map_path), false)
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

fn run_benchmark(
    request: &HeadlessRequest,
    bench: &BenchmarkOptions,
    no_go: &[LtMlsMetricRegion],
) -> Result<(PlanResult, BenchmarkResult), String> {
    if bench.cache_directory.exists() {
        let mut entries = std::fs::read_dir(&bench.cache_directory)
            .map_err(|e| format!("cannot inspect benchmark cache_directory: {e}"))?;
        if entries.next().is_some() {
            return Err(
                "benchmark cache_directory must be empty for a cold preparation".to_string(),
            );
        }
    }

    let identity = MapIdentity::new(request.map_path.clone(), 1, "map");
    let session = PlannerSession::new(Some(bench.cache_directory.clone()));

    let t0 = Instant::now();
    session
        .prepare(&request.map_path, &identity, &request.plan.options, || false)
        .map_err(|e| e.0)?;
    let cold_prepare_ms = elapsed_ms(t0);

    let t1 = Instant::now();
    let result = session
        .run(&request.map_path, &identity, &request.plan, no_go, || false)
        .map_err(|e| e.0)?;
    let warmup_ms = elapsed_ms(t1);

    let mut query_ms = Vec::with_capacity(bench.samples);
    let mut same_result = true;
    for _ in 0..bench.samples {
        let ts = Instant::now();
        let next = session
            .run(&request.map_path, &identity, &request.plan, no_go, || false)
            .map_err(|e| e.0)?;
        query_ms.push(elapsed_ms(ts));
        same_result = same_plan_result(&result, &next) && same_result;
    }
    let stats = session.stats();

    let restored = PlannerSession::new(Some(bench.cache_directory.clone()));
    let t2 = Instant::now();
    restored
        .prepare(&request.map_path, &identity, &request.plan.options, || false)
        .map_err(|e| e.0)?;
    let cache_restore_ms = elapsed_ms(t2);

    let t3 = Instant::now();
    let restored_result = restored
        .run(&request.map_path, &identity, &request.plan, no_go, || false)
        .map_err(|e| e.0)?;
    let restored_query_ms = elapsed_ms(t3);
    same_result = same_plan_result(&result, &restored_result) && same_result;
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
    let b = |v: u8| if v != 0 { "true" } else { "false" };
    out.push_str("\"constraints\":{\"robot_radius\":");
    write_json_f64(out, opts.robot_radius);
    out.push_str(",\"body_offset_m\":");
    write_json_f64(out, opts.body_offset_m);
    out.push_str(",\"body_clearance_below_m\":");
    write_json_f64(out, opts.body_clearance_below_m);
    out.push_str(",\"body_clearance_above_m\":");
    write_json_f64(out, opts.body_clearance_above_m);
    let _ = write!(
        out,
        ",\"max_iterations\":{},\"snap_search_radius_cells\":{},\"body_collision\":{},\"ground_support\":{},\"direct_support_only\":{},\"search_resolution_m\":",
        opts.max_iterations,
        opts.snap_search_radius_cells,
        b(opts.body_collision),
        b(opts.ground_support),
        b(opts.direct_support_only),
    );
    write_json_f64(out, opts.search_resolution_m);
    out.push_str(",\"surface_closing_radius_m\":");
    write_json_f64(out, opts.surface_closing_radius_m);
    out.push_str(",\"support_height_m\":");
    write_json_f64(out, opts.support_height_m);
    out.push_str(",\"support_height_tolerance_m\":");
    write_json_f64(out, opts.support_height_tolerance_m);
    out.push_str(",\"floor_change_penalty\":");
    write_json_f64(out, opts.floor_change_penalty);
    out.push_str(",\"max_step_height\":");
    write_json_f64(out, opts.max_step_height);
    out.push_str(",\"max_slope\":");
    write_json_f64(out, opts.max_slope);
    let _ = write!(
        out,
        ",\"obstacle_clearance_radius_cells\":{},\"obstacle_clearance_weight\":",
        opts.obstacle_clearance_radius_cells,
    );
    write_json_f64(out, opts.obstacle_clearance_weight);
    out.push_str(",\"terminal_goal_tolerance_m\":");
    write_json_f64(out, opts.terminal_goal_tolerance_m);
    out.push_str(",\"terminal_goal_xy_tolerance_m\":");
    write_json_f64(out, opts.terminal_goal_xy_tolerance_m);
    out.push_str(",\"terminal_goal_z_tolerance_m\":");
    write_json_f64(out, opts.terminal_goal_z_tolerance_m);
    out.push('}');
}

fn write_id_prefix(out: &mut String, request_id: Option<&str>) {
    out.push('{');
    if let Some(id) = request_id {
        out.push_str("\"id\":");
        write_json_str(out, id);
        out.push(',');
    }
}

fn format_error(message: &str, request_id: Option<&str>) -> String {
    let mut out = String::with_capacity(512 + message.len());
    write_id_prefix(&mut out, request_id);
    out.push_str("\"planner\":\"octoplanner3d\",\"protocol_version\":1,\"ok\":false,\"error\":");
    write_json_str(&mut out, message);
    out.push_str(
        ",\"diagnostics\":{\"source\":\"octoplanner3d_headless\",\"ros2_required\":false,\"pcd_conversion\":false,\"octomap_file\":false,",
    );
    write_constraints(&mut out, &default_planner_config());
    out.push_str("}}");
    out
}

fn format_success(
    result: &PlanResult,
    benchmark: Option<&BenchmarkResult>,
    request_id: Option<&str>,
) -> String {
    let mut out = String::with_capacity(1024 + result.path.len() * 48);
    write_id_prefix(&mut out, request_id);
    let _ = write!(
        out,
        "\"planner\":\"octoplanner3d\",\"protocol_version\":1,\"ok\":{},",
        result.ok,
    );
    if !result.ok {
        let err = if result.failure_reason.is_empty() {
            "empty_path"
        } else {
            &result.failure_reason
        };
        out.push_str("\"error\":");
        write_json_str(&mut out, err);
        out.push(',');
    }
    out.push_str("\"path\":[");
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
        "],\"reached_goal\":{},\"diagnostics\":{{\"source\":\"octoplanner3d_headless\",\"ros2_required\":false,\"pcd_conversion\":false,\"octomap_file\":false,\"path_points\":{},\"used_surface_graph\":{},\"used_rust_graph\":{},\"rust_fallback\":{},\"rust_failure_kind\":",
        result.reached_goal,
        result.path.len(),
        result.meta.used_surface_graph != 0,
        result.meta.used_rust_graph != 0,
        result.rust_fallback,
    );
    write_json_str(&mut out, result.rust_failure_kind);
    out.push_str(",\"rust_failure\":");
    write_json_str(&mut out, &result.rust_failure);
    out.push_str(",\"rust_failure_stage\":");
    write_json_str(&mut out, result.rust_failure_stage);
    let _ = write!(
        out,
        ",\"rust_failure_segment\":{},\"rust_failure_cell\":[{},{},{}],\"rust_query_failures\":{},\"goal_error_m\":",
        result.meta.failure_segment,
        result.meta.failure_cell.x,
        result.meta.failure_cell.y,
        result.meta.failure_cell.z,
        result.rust_query_failures,
    );
    write_json_f64(&mut out, result.goal_error_m);
    out.push_str(",\"goal_xy_error_m\":");
    write_json_f64(&mut out, result.goal_xy_error_m);
    out.push_str(",\"goal_z_error_m\":");
    write_json_f64(&mut out, result.goal_z_error_m);
    out.push_str(",\"elapsed_ms\":");
    write_json_f64(&mut out, result.elapsed_ms);
    out.push(',');
    write_constraints(&mut out, &result.options);
    out.push('}');

    if let Some(b) = benchmark {
        let mut sorted = b.query_ms.clone();
        sorted.sort_by(f64::total_cmp);
        let n = sorted.len();
        let median = if n % 2 == 0 {
            (sorted[n / 2 - 1] + sorted[n / 2]) * 0.5
        } else {
            sorted[n / 2]
        };
        let p95_idx = ((n as f64 * 0.95).ceil() as usize)
            .saturating_sub(1)
            .min(n - 1);
        let _ = write!(out, ",\"benchmark\":{{\"samples\":{},\"cold_prepare_ms\":", n);
        write_json_f64(&mut out, b.cold_prepare_ms);
        out.push_str(",\"warmup_ms\":");
        write_json_f64(&mut out, b.warmup_ms);
        out.push_str(",\"warm_query_median_ms\":");
        write_json_f64(&mut out, median);
        out.push_str(",\"warm_query_p95_ms\":");
        write_json_f64(&mut out, sorted[p95_idx]);
        out.push_str(",\"cache_restore_ms\":");
        write_json_f64(&mut out, b.cache_restore_ms);
        out.push_str(",\"restored_query_ms\":");
        write_json_f64(&mut out, b.restored_query_ms);
        let _ = write!(
            out,
            ",\"prepare_count\":{},\"cache_load_count\":{},\"map_load_count\":{},\"restored_prepare_count\":{},\"restored_cache_load_count\":{},\"same_result\":{},\"query_ms\":[",
            b.prepare_count,
            b.cache_load_count,
            b.map_load_count,
            b.restored_prepare_count,
            b.restored_cache_load_count,
            b.same_result,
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
    let no_go = match request.no_go_path.as_deref() {
        Some(path) => load_no_go_from_path(path, true)?,
        None => load_no_go_regions(Path::new(&request.map_path))?,
    };
    let req_id = request.request_id.as_deref();
    if let Some(bench_opts) = request.benchmark.as_ref() {
        let (result, bench) = run_benchmark(&request, bench_opts, &no_go)?;
        let ok = result.ok;
        Ok((format_success(&result, Some(&bench), req_id), ok))
    } else {
        let result = run_plan_once(&request.map_path, &request.plan, &no_go, || false)
            .map_err(|e| e.0)?;
        let ok = result.ok;
        Ok((format_success(&result, None, req_id), ok))
    }
}

struct BatchSession {
    session: PlannerSession,
    cached_no_go_path: Option<PathBuf>,
    cached_no_go_stamp: Option<(u64, i64)>,
    cached_no_go: Vec<LtMlsMetricRegion>,
}

impl BatchSession {
    fn new() -> Self {
        Self {
            session: PlannerSession::new(None),
            cached_no_go_path: None,
            cached_no_go_stamp: None,
            cached_no_go: Vec::new(),
        }
    }

    fn resolve_no_go(&mut self, request: &HeadlessRequest) -> Result<&[LtMlsMetricRegion], String> {
        let (path, required) = match request.no_go_path.as_ref() {
            Some(p) => (p.clone(), true),
            None => (no_go_path_for_map(Path::new(&request.map_path)), false),
        };
        let stamp = file_stamp(&path);
        if self.cached_no_go_path.as_ref() != Some(&path) || self.cached_no_go_stamp != stamp {
            self.cached_no_go = load_no_go_from_path(&path, required)?;
            self.cached_no_go_path = Some(path);
            self.cached_no_go_stamp = stamp;
        }
        Ok(&self.cached_no_go)
    }

    fn execute_line(&mut self, line: &str) -> String {
        let request = match parse_request(line) {
            Ok(req) => req,
            Err(msg) => return format_error(&msg, extract_request_id(line).as_deref()),
        };
        let req_id = request.request_id.clone();
        let res = (|| -> Result<String, String> {
            let no_go = self.resolve_no_go(&request)?.to_vec();
            if let Some(bench_opts) = request.benchmark.as_ref() {
                let (result, bench) = run_benchmark(&request, bench_opts, &no_go)?;
                Ok(format_success(&result, Some(&bench), req_id.as_deref()))
            } else {
                // Derive content_epoch from (size, mtime_ns) so in-place PCD overwrites invalidate cache.
                let content_epoch = file_stamp(Path::new(&request.map_path))
                    .map(|(size, mtime_ns)| {
                        let mixed = size.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (mtime_ns as u64);
                        ((mixed & (i64::MAX as u64)) as i64).max(1)
                    })
                    .unwrap_or(1);
                let identity = MapIdentity::new(request.map_path.clone(), content_epoch, "map");
                let result = self
                    .session
                    .run(&request.map_path, &identity, &request.plan, &no_go, || false)
                    .map_err(|e| e.0)?;
                Ok(format_success(&result, None, req_id.as_deref()))
            }
        })();
        match res {
            Ok(json) => json,
            Err(msg) => format_error(&msg, req_id.as_deref()),
        }
    }

    fn run_stream<R: BufRead, W: io::Write>(
        &mut self,
        reader: R,
        mut writer: W,
    ) -> io::Result<()> {
        for line_res in reader.lines() {
            let line = line_res?;
            if line.trim().is_empty() {
                continue;
            }
            let json = self.execute_line(&line);
            writeln!(writer, "{json}")?;
            writer.flush()?;
        }
        Ok(())
    }
}

fn run_prebuild(args: &[String]) -> ExitCode {
    let mut map_path: Option<PathBuf> = None;
    let mut cache_dir: Option<PathBuf> = None;
    let mut map_id: Option<String> = None;
    let mut frame_id = "map".to_string();
    let mut force = false;
    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--prebuild" => {
                if i + 1 < args.len() && !args[i + 1].starts_with("--") {
                    map_path = Some(PathBuf::from(&args[i + 1]));
                    i += 1;
                }
            }
            "--cache-dir" if i + 1 < args.len() => {
                cache_dir = Some(PathBuf::from(&args[i + 1]));
                i += 1;
            }
            "--map-id" if i + 1 < args.len() => {
                map_id = Some(args[i + 1].clone());
                i += 1;
            }
            "--frame-id" if i + 1 < args.len() => {
                frame_id = args[i + 1].clone();
                i += 1;
            }
            "--force" => force = true,
            _ => {}
        }
        i += 1;
    }
    let Some(map_path) = map_path else {
        println!("{}", format_error("--prebuild requires <map.pcd>", None));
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
    let env_f64 = |name: &str| -> Option<f64> {
        std::env::var(name)
            .ok()
            .and_then(|s| s.trim().parse::<f64>().ok())
            .filter(|v| v.is_finite())
    };
    let env_i32 = |name: &str| -> Option<i32> {
        std::env::var(name)
            .ok()
            .and_then(|s| s.trim().parse::<i32>().ok())
    };
    if let Some(v) = env_f64("LINGTU_NAV_OCTO_SEARCH_RESOLUTION_M") {
        cfg.search_resolution_m = v;
    }
    if let Some(v) = env_f64("LINGTU_NAV_OCTO_SURFACE_CLOSING_RADIUS_M") {
        cfg.surface_closing_radius_m = v;
    }
    if let Some(v) = env_f64("LINGTU_NAV_OCTO_SUPPORT_HEIGHT_M") {
        cfg.support_height_m = v;
    }
    if let Some(v) = env_f64("LINGTU_NAV_OCTO_FLOOR_CHANGE_PENALTY") {
        cfg.floor_change_penalty = v;
    }
    if let Some(v) = env_f64("LINGTU_NAV_OCTO_MAX_STEP_HEIGHT_M") {
        cfg.max_step_height = v;
    }
    if let Some(v) = env_f64("LINGTU_NAV_OCTO_MAX_SLOPE") {
        cfg.max_slope = v;
    }
    if let Some(v) = env_i32("LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_RADIUS_CELLS") {
        cfg.obstacle_clearance_radius_cells = v;
    }
    if let Some(v) = env_f64("LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_WEIGHT") {
        cfg.obstacle_clearance_weight = v;
    }
    if let Ok(raw) = std::env::var("LINGTU_NAV_OCTO_DIRECT_SUPPORT_ONLY") {
        if matches!(raw.trim(), "1" | "true" | "TRUE" | "yes") {
            cfg.direct_support_only = 1;
        }
    }
    match lingtu_mls_core::offline::compile_map_to_cache(
        &map_path,
        &identity,
        &cfg,
        cache_dir.as_deref(),
        force,
    ) {
        Ok(rep) => {
            let mut out = String::from("{\"ok\":true,\"mode\":\"offline_prebuild\",\"resolution_m\":");
            write_json_f64(&mut out, rep.resolution_m);
            let _ = write!(
                out,
                ",\"occupied_cells\":{},\"observed_surfaces\":{},\"inferred_surfaces\":{},\"nodes\":{},\"edges\":{},\"trajectory_poses\":{},\"cache_hit\":{},\"elapsed_ms\":",
                rep.occupied_cells,
                rep.observed_surfaces,
                rep.inferred_surfaces,
                rep.nodes,
                rep.edges,
                rep.trajectory_poses,
                rep.cache_hit,
            );
            write_json_f64(&mut out, rep.elapsed_ms);
            out.push_str(",\"cache_path\":");
            write_json_str(&mut out, &rep.cache_path.display().to_string());
            out.push('}');
            println!("{out}");
            ExitCode::SUCCESS
        }
        Err(err) => {
            println!("{}", format_error(&err.0, None));
            ExitCode::from(1)
        }
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "--prebuild") {
        return run_prebuild(&args);
    }
    if args.iter().any(|a| a == "--batch") {
        let mut batch = BatchSession::new();
        let stdin = io::stdin();
        let stdout = io::stdout();
        return match batch.run_stream(stdin.lock(), stdout.lock()) {
            Ok(()) => ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("batch I/O error: {err}");
                ExitCode::from(1)
            }
        };
    }
    let mut input = String::new();
    if let Err(err) = io::stdin().read_to_string(&mut input) {
        println!(
            "{}",
            format_error(&format!("failed to read stdin: {err}"), None)
        );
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
            println!("{}", format_error(&msg, None));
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

    // Decodes unicode and surrogate escapes and rejects malformed JSON inputs.
    #[test]
    fn json_unicode_and_errors() {
        let v = parse_json(r#"{"a":"\u0041\uD83D\uDE00","n":-1.5e2}"#).unwrap();
        let obj = req_object(&v, "root").unwrap();
        assert_eq!(req_str(obj, "a").unwrap(), "A😀");
        assert_eq!(opt_f64(obj, "n", 0.0).unwrap(), -150.0);

        assert!(parse_json("{trailing").is_err());
        assert!(parse_json("{} extra").is_err());
        assert!(parse_json("{\"x\":01}").is_err());
        assert!(parse_json("{\"x\":\"\x01\"}").is_err());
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
        let rendered = format_error(msg, None);
        let parsed = parse_json(&rendered).unwrap();
        let obj = req_object(&parsed, "error").unwrap();
        assert_eq!(req_str(obj, "error").unwrap(), msg);
        let diag = req_object(obj.get("diagnostics").unwrap(), "diag").unwrap();
        assert_eq!(diag.get("octomap_file"), Some(&JsonVal::Bool(false)));
        assert_eq!(diag.get("pcd_conversion"), Some(&JsonVal::Bool(false)));
    }

    // Parses valid no_go.json and rejects invalid schema or inverted bounds.
    #[test]
    fn parse_no_go_regions_validation() {
        let ok = parse_no_go_json(
            r#"{"schema":"lingtu.no_go.v1","frame_id":"map","regions":[{"id":"box-1","kind":"glass","min":[-1,-2,0],"max":[1,2,3]}]}"#,
        )
        .unwrap();
        assert_eq!(ok.len(), 1);
        assert_eq!(ok[0].min.x, -1.0);
        assert_eq!(ok[0].max.z, 3.0);

        assert!(parse_no_go_json(
            r#"{"schema":"wrong","frame_id":"map","regions":[]}"#
        )
        .is_err());
        assert!(parse_no_go_json(
            r#"{"schema":"lingtu.no_go.v1","frame_id":"map","regions":[{"id":"a","min":[1,0,0],"max":[1,2,3]}]}"#
        )
        .is_err());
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
                let _ = writeln!(pcd, "{} {} 0.0", (x as f64 + 0.5) * 0.2, (y as f64 + 0.5) * 0.2);
            }
        }
        std::fs::write(&map, pcd).unwrap();

        let mut map_json = String::new();
        write_json_str(&mut map_json, &map.to_string_lossy());
        let mut cache_json = String::new();
        write_json_str(&mut cache_json, &dir.join("cache").to_string_lossy());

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
        assert_eq!(bench.get("restored_cache_load_count"), Some(&JsonVal::Number(1.0)));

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

    // Reuses one prepared MLS surface graph across multi-query --batch requests and refreshes no_go.
    #[test]
    fn batch_mode_reuses_session() {
        let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "lingtu_headless_batch_{}_{seq}",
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
        write_json_str(&mut map_json, &map.to_string_lossy());
        let opts = r#"{"robot_radius":0.15,"support_height_m":0.35,"support_height_tolerance_m":0.05,"search_resolution_m":0.2}"#;
        let stream_in = format!(
            "\n{{\"id\":\"q0\",\"map_path\":{map_json},\"start\":[-1.5,-0.5,0.35],\"goal\":[1.5,0.5,0.35],\"options\":{opts}}}\n\
             \n\
             {{\"id\":\"q1\",\"map_path\":{map_json},\"start\":[-1.5,0.5,0.35],\"goal\":[1.5,-0.5,0.35],\"options\":{opts}}}\n\
             {{\"id\":\"q2\",\"map_path\":{map_json},\"start\":[1.5,0.1,0.35],\"goal\":[-1.5,0.1,0.35],\"options\":{opts}}}\n"
        );

        let mut batch = BatchSession::new();
        let mut out_bytes = Vec::new();
        batch
            .run_stream(io::Cursor::new(stream_in.as_bytes()), &mut out_bytes)
            .unwrap();
        let out_str = String::from_utf8(out_bytes).unwrap();
        let lines: Vec<&str> = out_str.lines().collect();
        assert_eq!(lines.len(), 3, "expected 3 compact JSON lines: {out_str}");
        for (i, line) in lines.iter().enumerate() {
            let doc = parse_json(line).unwrap();
            let root = req_object(&doc, "batch_out").unwrap();
            assert_eq!(
                root.get("id"),
                Some(&JsonVal::String(format!("q{i}"))),
                "expected echoed query id"
            );
            assert_eq!(root.get("ok"), Some(&JsonVal::Bool(true)));
            assert_eq!(root.get("reached_goal"), Some(&JsonVal::Bool(true)));
        }
        let stats = batch.session.stats();
        assert_eq!(stats.prepare_count, 1);
        assert_eq!(stats.map_load_count, 1);

        // Adding no_go.json must invalidate the no-go cache without rebuilding the MLS graph.
        std::fs::write(
            dir.join("no_go.json"),
            r#"{"schema":"lingtu.no_go.v1","frame_id":"map","regions":[{"id":"wall","min":[-0.2,-3.0,-0.5],"max":[0.2,3.0,1.5]}]}"#,
        )
        .unwrap();
        let blocked_line = format!(
            "{{\"id\":\"q_blocked\",\"map_path\":{map_json},\"start\":[-1.5,0.1,0.35],\"goal\":[1.5,0.1,0.35],\"options\":{opts}}}\n"
        );
        let mut blocked_bytes = Vec::new();
        batch
            .run_stream(io::Cursor::new(blocked_line.as_bytes()), &mut blocked_bytes)
            .unwrap();
        let blocked_str = String::from_utf8(blocked_bytes).unwrap();
        let blocked_doc = parse_json(blocked_str.trim()).unwrap();
        let blocked_root = req_object(&blocked_doc, "blocked_out").unwrap();
        assert_eq!(
            blocked_root.get("id"),
            Some(&JsonVal::String("q_blocked".to_string()))
        );
        assert_eq!(blocked_root.get("ok"), Some(&JsonVal::Bool(false)));
        assert_eq!(batch.session.stats().prepare_count, 1);

        let _ = std::fs::remove_dir_all(&dir);
    }
}
