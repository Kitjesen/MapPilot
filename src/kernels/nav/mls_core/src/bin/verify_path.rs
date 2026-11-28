//! Standalone 3D path verification CLI backed by `lingtu_mls_core::verify`.

use std::fmt::Write as _;
use std::path::Path;
use std::process::ExitCode;

use lingtu_mls_core::planner::LtMlsPlannerConfig;
use lingtu_mls_core::verify::{
    default_verify_config, run_self_test_detailed, verify_pcd, SegmentFailure, Verification,
};
use lingtu_mls_core::{LtMlsPoint, LtMlsPose};

const USAGE: &str = "usage: octoplanner3d_verify_path --map map.pcd --path path.xyz \
[--planning-anchor x y z] [--planning-anchor-yaw radians] [--body-offset meters] \
[planner profile options]; path.xyz contains 'x y z [yaw]' per line";

struct Args {
    map_path: String,
    path_path: String,
    self_test: bool,
    config: LtMlsPlannerConfig,
    planning_anchor: Option<LtMlsPose>,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            map_path: String::new(),
            path_path: String::new(),
            self_test: false,
            config: default_verify_config(),
            planning_anchor: None,
        }
    }
}

fn parse_f64(value: &str, option: &str) -> Result<f64, String> {
    let parsed: f64 = value
        .parse()
        .map_err(|_| format!("invalid value for {option}: {value}"))?;
    if !parsed.is_finite() {
        return Err(format!("invalid value for {option}: {value}"));
    }
    Ok(parsed)
}

fn parse_i32(value: &str, option: &str) -> Result<i32, String> {
    value
        .parse()
        .map_err(|_| format!("invalid value for {option}: {value}"))
}

fn parse_bool_u8(value: &str, option: &str) -> Result<u8, String> {
    match value {
        "true" | "1" => Ok(1),
        "false" | "0" => Ok(0),
        _ => Err(format!("invalid value for {option}: {value}")),
    }
}

fn parse_args<I, S>(iter: I) -> Result<Args, String>
where
    I: IntoIterator<Item = S>,
    S: Into<String>,
{
    let raw: Vec<String> = iter.into_iter().map(Into::into).collect();
    let mut args = Args::default();
    let mut i = 0usize;
    while i < raw.len() {
        let option = raw[i].as_str();
        let next = |idx: &mut usize| -> Result<&str, String> {
            *idx += 1;
            raw.get(*idx)
                .map(String::as_str)
                .ok_or_else(|| format!("missing value for {option}"))
        };
        match option {
            "--map" => args.map_path = next(&mut i)?.to_string(),
            "--path" => args.path_path = next(&mut i)?.to_string(),
            "--planning-anchor" => {
                let x = parse_f64(next(&mut i)?, option)?;
                let y = parse_f64(next(&mut i)?, option)?;
                let z = parse_f64(next(&mut i)?, option)?;
                args.planning_anchor = Some(LtMlsPose {
                    point: LtMlsPoint { x, y, z },
                    yaw: 0.0,
                    has_yaw: 0,
                });
            }
            "--planning-anchor-yaw" => {
                let anchor = args
                    .planning_anchor
                    .as_mut()
                    .ok_or_else(|| "planning-anchor-yaw requires planning-anchor".to_string())?;
                anchor.yaw = parse_f64(next(&mut i)?, option)?;
                anchor.has_yaw = 1;
            }
            "--self-test" => args.self_test = true,
            "--robot-radius" => args.config.robot_radius = parse_f64(next(&mut i)?, option)?,
            "--body-offset" => args.config.body_offset_m = parse_f64(next(&mut i)?, option)?,
            "--body-clearance-below" => {
                args.config.body_clearance_below_m = parse_f64(next(&mut i)?, option)?
            }
            "--body-clearance-above" => {
                args.config.body_clearance_above_m = parse_f64(next(&mut i)?, option)?
            }
            "--body-collision" => {
                args.config.body_collision = parse_bool_u8(next(&mut i)?, option)?
            }
            "--direct-support-only" => {
                args.config.direct_support_only = parse_bool_u8(next(&mut i)?, option)?
            }
            "--support-depth-cells" => {
                args.config.support_depth_cells = parse_i32(next(&mut i)?, option)?
            }
            "--search-resolution" => {
                args.config.search_resolution_m = parse_f64(next(&mut i)?, option)?
            }
            "--surface-closing-radius" => {
                args.config.surface_closing_radius_m = parse_f64(next(&mut i)?, option)?
            }
            "--support-height" => {
                args.config.support_height_m = parse_f64(next(&mut i)?, option)?
            }
            "--support-height-tolerance" => {
                args.config.support_height_tolerance_m = parse_f64(next(&mut i)?, option)?
            }
            "--support-patch-radius-cells" => {
                args.config.support_patch_radius_cells = parse_i32(next(&mut i)?, option)?
            }
            "--support-patch-min-samples" => {
                args.config.support_patch_min_samples = parse_i32(next(&mut i)?, option)?
            }
            "--lowest-traversable-only" => {
                args.config.lowest_traversable_only = parse_bool_u8(next(&mut i)?, option)?
            }
            "--max-step-height" => {
                args.config.max_step_height = parse_f64(next(&mut i)?, option)?
            }
            "--max-slope" => args.config.max_slope = parse_f64(next(&mut i)?, option)?,
            "--help" | "-h" => return Err(USAGE.to_string()),
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }
    if args.self_test {
        return Ok(args);
    }
    if args.map_path.is_empty() {
        return Err("missing --map".to_string());
    }
    if args.path_path.is_empty() {
        return Err("missing --path".to_string());
    }
    Ok(args)
}

fn parse_path_text(text: &str) -> Result<Vec<LtMlsPose>, String> {
    let mut points = Vec::new();
    for (idx, raw_line) in text.lines().enumerate() {
        let line_number = idx + 1;
        let line = raw_line.split('#').next().unwrap_or("");
        let mut cols = line.split_whitespace();
        let Some(xs) = cols.next() else {
            continue;
        };
        let (Some(ys), Some(zs)) = (cols.next(), cols.next()) else {
            return Err(format!("invalid path point at line {line_number}"));
        };
        let (Ok(x), Ok(y), Ok(z)) = (xs.parse::<f64>(), ys.parse::<f64>(), zs.parse::<f64>())
        else {
            return Err(format!("invalid path point at line {line_number}"));
        };
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(format!("invalid path point at line {line_number}"));
        }
        let (yaw, has_yaw) = match cols.next() {
            None => (0.0, 0),
            Some(yaw_str) => {
                if cols.next().is_some() {
                    return Err(format!("invalid path yaw at line {line_number}"));
                }
                let Ok(yv) = yaw_str.parse::<f64>() else {
                    return Err(format!("invalid path yaw at line {line_number}"));
                };
                if !yv.is_finite() {
                    return Err(format!("invalid path yaw at line {line_number}"));
                }
                (yv, 1)
            }
        };
        points.push(LtMlsPose {
            point: LtMlsPoint { x, y, z },
            yaw,
            has_yaw,
        });
    }
    if points.len() < 2 {
        return Err("path must contain at least two points".to_string());
    }
    Ok(points)
}

fn load_path(path: &str) -> Result<Vec<LtMlsPose>, String> {
    let text =
        std::fs::read_to_string(Path::new(path)).map_err(|_| format!("failed to open path: {path}"))?;
    parse_path_text(&text)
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

fn write_point(out: &mut String, p: LtMlsPoint) {
    out.push('[');
    write_json_f64(out, p.x);
    out.push(',');
    write_json_f64(out, p.y);
    out.push(',');
    write_json_f64(out, p.z);
    out.push(']');
}

fn write_segment_failures(out: &mut String, failures: &[SegmentFailure]) {
    out.push('[');
    for (i, failure) in failures.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(out, "{{\"segment_index\":{},\"reason\":", failure.index);
        write_json_str(out, &failure.reason);
        out.push_str(",\"from\":");
        write_point(out, failure.from.point);
        out.push_str(",\"to\":");
        write_point(out, failure.to.point);
        out.push_str(",\"at\":");
        match failure.at {
            Some(at) => write_point(out, at.point),
            None => out.push_str("null"),
        }
        out.push_str(",\"horizontal_m\":");
        write_json_f64(out, failure.horizontal_m);
        out.push_str(",\"rise_m\":");
        write_json_f64(out, failure.rise_m);
        out.push_str(",\"slope\":");
        if failure.horizontal_m > 1e-9 {
            write_json_f64(out, failure.rise_m / failure.horizontal_m);
        } else {
            out.push_str("null");
        }
        out.push('}');
    }
    out.push(']');
}

fn format_verification(result: &Verification, cfg: &LtMlsPlannerConfig) -> String {
    let mut out = String::with_capacity(512);
    let _ = write!(out, "{{\"route_valid\":{},\"route_reason\":", result.route_valid);
    write_json_str(&mut out, &result.route_reason);
    let _ = write!(out, ",\"valid\":{},\"reason\":", result.valid);
    write_json_str(&mut out, &result.reason);
    let _ = write!(
        out,
        ",\"point_index\":{},\"segment_index\":{},\"checked_points\":{},\"checked_segments\":{},\"resolution\":",
        result.point_index, result.segment_index, result.checked_points, result.checked_segments,
    );
    write_json_f64(&mut out, result.resolution);
    out.push_str(",\"planning_z_resolution\":");
    write_json_f64(&mut out, result.planning_z_resolution);
    let _ = write!(
        out,
        ",\"sweep_valid\":{},\"motion_diagnostic_valid\":{},\"max_step_height_m\":",
        result.sweep_valid, result.motion_diagnostic_valid,
    );
    write_json_f64(&mut out, cfg.max_step_height);
    out.push_str(",\"max_slope\":");
    write_json_f64(&mut out, cfg.max_slope);
    out.push_str(",\"sweep_failures\":");
    write_segment_failures(&mut out, &result.sweep_failures);
    out.push_str(",\"motion_failures\":");
    write_segment_failures(&mut out, &result.motion_failures);
    out.push('}');
    out
}

fn format_error(message: &str) -> String {
    let mut out = String::with_capacity(64 + message.len());
    out.push_str("{\"valid\":false,\"error\":");
    write_json_str(&mut out, message);
    out.push('}');
    out
}

fn execute<I, S>(args_iter: I) -> Result<(String, bool), String>
where
    I: IntoIterator<Item = S>,
    S: Into<String>,
{
    let args = parse_args(args_iter)?;
    let result = if args.self_test {
        let passed = match run_self_test_detailed(&args.config) {
            Ok(()) => true,
            Err(failed) => {
                for name in failed {
                    eprintln!("self_test check failed: {name}");
                }
                false
            }
        };
        let label = if passed {
            "self_test_passed"
        } else {
            "self_test_failed"
        };
        Verification {
            valid: passed,
            route_valid: passed,
            route_reason: label.to_string(),
            reason: label.to_string(),
            sweep_valid: passed,
            motion_diagnostic_valid: passed,
            ..Verification::default()
        }
    } else {
        let path = load_path(&args.path_path)?;
        verify_pcd(&args.map_path, &path, &args.config, args.planning_anchor).map_err(|e| e.0)?
    };
    let valid = result.valid;
    Ok((format_verification(&result, &args.config), valid))
}

fn main() -> ExitCode {
    match execute(std::env::args().skip(1)) {
        Ok((json, valid)) => {
            println!("{json}");
            if valid {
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

    // Parses all supported CLI flags and validates anchor-yaw dependency.
    #[test]
    fn parse_all_cli_options() {
        let args = parse_args([
            "--map",
            "D:\\maps\\a.pcd",
            "--path",
            "route.xyz",
            "--planning-anchor",
            "1.0",
            "2.0",
            "0.35",
            "--planning-anchor-yaw",
            "0.75",
            "--robot-radius",
            "0.25",
            "--body-offset",
            "0.19",
            "--body-clearance-below",
            "0.08",
            "--body-clearance-above",
            "0.24",
            "--body-collision",
            "true",
            "--direct-support-only",
            "1",
            "--support-depth-cells",
            "3",
            "--search-resolution",
            "0.2",
            "--surface-closing-radius",
            "0.15",
            "--support-height",
            "0.35",
            "--support-height-tolerance",
            "0.08",
            "--support-patch-radius-cells",
            "1",
            "--support-patch-min-samples",
            "2",
            "--lowest-traversable-only",
            "false",
            "--max-step-height",
            "0.4",
            "--max-slope",
            "0.6",
        ])
        .unwrap();
        assert_eq!(args.map_path, "D:\\maps\\a.pcd");
        assert_eq!(args.path_path, "route.xyz");
        let anchor = args.planning_anchor.unwrap();
        assert_eq!(anchor.has_yaw, 1);
        assert_eq!(anchor.yaw, 0.75);
        assert_eq!(args.config.robot_radius, 0.25);
        assert_eq!(args.config.body_offset_m, 0.19);
        assert_eq!(args.config.body_collision, 1);
        assert_eq!(args.config.direct_support_only, 1);
        assert_eq!(args.config.lowest_traversable_only, 0);
        assert_eq!(args.config.max_slope, 0.6);

        assert!(parse_args(["--planning-anchor-yaw", "0.5", "--self-test"]).is_err());
        assert!(parse_args(["--unknown"]).is_err());
        assert!(parse_args(["--help"]).is_err());
    }

    // Parses path XYZ/yaw lines with comments and rejects invalid rows.
    #[test]
    fn parse_path_xyz_and_errors() {
        let pts = parse_path_text("# header\n\n0 1 0.35\n1.5 2.0 0.35 0.5 # end\n").unwrap();
        assert_eq!(pts.len(), 2);
        assert_eq!(pts[0].has_yaw, 0);
        assert_eq!(pts[1].has_yaw, 1);
        assert_eq!(pts[1].yaw, 0.5);

        assert!(parse_path_text("0 1 0.35\n").is_err());
        assert!(parse_path_text("0 1\n2 3 4\n").is_err());
        assert!(parse_path_text("0 1 2 3 4\n2 3 4\n").is_err());
    }

    // Runs --self-test and verifies escaped error JSON formatting.
    #[test]
    fn self_test_and_error_escaping() {
        let (out, valid) = execute(["--self-test"]).unwrap();
        assert!(valid, "self-test failed: {out}");
        assert!(out.contains("\"reason\":\"self_test_passed\""));

        let err = format_error("failed to open path: C:\\bad\\\"p\"\n\x07");
        assert_eq!(
            err,
            "{\"valid\":false,\"error\":\"failed to open path: C:\\\\bad\\\\\\\"p\\\"\\n\\u0007\"}"
        );
    }
}
