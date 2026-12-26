#![forbid(unsafe_code)]

//! SLAM YAML profile loader and `defaults:` inheritance resolver ported from
//! `src/localization/slam/cpp/profile.hpp`.
//!
//! Zero external YAML crate dependency: parses the YAML subset used by LingTu
//! SLAM settings and robot calibration profiles (indentation-based mappings,
//! block/flow sequences, inline flow mappings, quoted/unquoted scalars,
//! booleans, integers, floats including `.inf`/`.nan`, nulls, and comments).

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

#[derive(Clone, Debug, PartialEq)]
pub enum YamlValue {
    Null,
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(String),
    Seq(Vec<YamlValue>),
    Map(BTreeMap<String, YamlValue>),
}

impl YamlValue {
    pub fn is_map(&self) -> bool {
        matches!(self, Self::Map(_))
    }

    pub fn is_seq(&self) -> bool {
        matches!(self, Self::Seq(_))
    }

    pub fn as_map(&self) -> Option<&BTreeMap<String, YamlValue>> {
        match self {
            Self::Map(m) => Some(m),
            _ => None,
        }
    }

    pub fn as_map_mut(&mut self) -> Option<&mut BTreeMap<String, YamlValue>> {
        match self {
            Self::Map(m) => Some(m),
            _ => None,
        }
    }

    pub fn as_seq(&self) -> Option<&[YamlValue]> {
        match self {
            Self::Seq(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub fn as_i64(&self) -> Option<i64> {
        match self {
            Self::Int(v) => Some(*v),
            _ => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Float(v) => Some(*v),
            Self::Int(v) => Some(*v as f64),
            _ => None,
        }
    }

    pub fn get(&self, key: &str) -> Option<&YamlValue> {
        self.as_map()?.get(key)
    }
}

struct Line<'a> {
    indent: usize,
    content: &'a str,
    line_no: usize,
}

fn strip_comment(raw: &str) -> &str {
    let bytes = raw.as_bytes();
    let mut in_single = false;
    let mut in_double = false;
    let mut escaped = false;
    for (idx, &b) in bytes.iter().enumerate() {
        if in_double {
            if escaped {
                escaped = false;
            } else if b == b'\\' {
                escaped = true;
            } else if b == b'"' {
                in_double = false;
            }
            continue;
        }
        if in_single {
            if b == b'\'' {
                in_single = false;
            }
            continue;
        }
        match b {
            b'"' => in_double = true,
            b'\'' => in_single = true,
            b'#' if idx == 0 || bytes[idx - 1].is_ascii_whitespace() => {
                return raw[..idx].trim_end();
            }
            _ => {}
        }
    }
    raw.trim_end()
}

fn split_key_value(content: &str) -> Option<(&str, &str)> {
    let bytes = content.as_bytes();
    let mut in_single = false;
    let mut in_double = false;
    let mut escaped = false;
    for (idx, &b) in bytes.iter().enumerate() {
        if in_double {
            if escaped {
                escaped = false;
            } else if b == b'\\' {
                escaped = true;
            } else if b == b'"' {
                in_double = false;
            }
            continue;
        }
        if in_single {
            if b == b'\'' {
                in_single = false;
            }
            continue;
        }
        match b {
            b'"' => in_double = true,
            b'\'' => in_single = true,
            b':' if idx + 1 == bytes.len() || bytes[idx + 1].is_ascii_whitespace() => {
                let key = content[..idx].trim();
                let val = content[idx + 1..].trim();
                return Some((key, val));
            }
            _ => {}
        }
    }
    None
}

fn split_flow_items(inner: &str) -> Result<Vec<&str>, String> {
    let mut items = Vec::new();
    let mut start = 0usize;
    let mut depth = 0usize;
    let mut in_single = false;
    let mut in_double = false;
    let mut escaped = false;
    let bytes = inner.as_bytes();
    for (idx, &b) in bytes.iter().enumerate() {
        if in_double {
            if escaped {
                escaped = false;
            } else if b == b'\\' {
                escaped = true;
            } else if b == b'"' {
                in_double = false;
            }
            continue;
        }
        if in_single {
            if b == b'\'' {
                in_single = false;
            }
            continue;
        }
        match b {
            b'"' => in_double = true,
            b'\'' => in_single = true,
            b'[' | b'{' => depth += 1,
            b']' | b'}' => {
                if depth == 0 {
                    return Err("unmatched closing bracket in YAML flow collection".to_owned());
                }
                depth -= 1;
            }
            b',' if depth == 0 => {
                items.push(inner[start..idx].trim());
                start = idx + 1;
            }
            _ => {}
        }
    }
    if in_single || in_double || depth != 0 {
        return Err("unterminated YAML flow collection or quoted string".to_owned());
    }
    let tail = inner[start..].trim();
    if !tail.is_empty() {
        items.push(tail);
    }
    Ok(items)
}

fn unquote_double(s: &str) -> Result<String, String> {
    let mut out = String::with_capacity(s.len());
    let mut chars = s.chars();
    while let Some(ch) = chars.next() {
        if ch != '\\' {
            out.push(ch);
            continue;
        }
        match chars.next() {
            Some('n') => out.push('\n'),
            Some('r') => out.push('\r'),
            Some('t') => out.push('\t'),
            Some('\\') => out.push('\\'),
            Some('"') => out.push('"'),
            Some('/') => out.push('/'),
            Some(other) => out.push(other),
            None => return Err("unterminated escape sequence in YAML string".to_owned()),
        }
    }
    Ok(out)
}

fn parse_key(raw: &str) -> Result<String, String> {
    if raw.len() >= 2 && raw.starts_with('"') && raw.ends_with('"') {
        unquote_double(&raw[1..raw.len() - 1])
    } else if raw.len() >= 2 && raw.starts_with('\'') && raw.ends_with('\'') {
        Ok(raw[1..raw.len() - 1].replace("''", "'"))
    } else {
        Ok(raw.to_owned())
    }
}

fn parse_scalar(token: &str) -> Result<YamlValue, String> {
    let t = token.trim();
    if t.is_empty() || t == "null" || t == "Null" || t == "NULL" || t == "~" {
        return Ok(YamlValue::Null);
    }
    if t.len() >= 2 && t.starts_with('"') && t.ends_with('"') {
        return Ok(YamlValue::Str(unquote_double(&t[1..t.len() - 1])?));
    }
    if t.len() >= 2 && t.starts_with('\'') && t.ends_with('\'') {
        return Ok(YamlValue::Str(t[1..t.len() - 1].replace("''", "'")));
    }
    if t.starts_with('[') && t.ends_with(']') {
        let inner = t[1..t.len() - 1].trim();
        if inner.is_empty() {
            return Ok(YamlValue::Seq(Vec::new()));
        }
        let mut seq = Vec::new();
        for item in split_flow_items(inner)? {
            seq.push(parse_scalar(item)?);
        }
        return Ok(YamlValue::Seq(seq));
    }
    if t.starts_with('{') && t.ends_with('}') {
        let inner = t[1..t.len() - 1].trim();
        let mut map = BTreeMap::new();
        if inner.is_empty() {
            return Ok(YamlValue::Map(map));
        }
        for item in split_flow_items(inner)? {
            let Some((k, v)) = split_key_value(item) else {
                return Err(format!("invalid YAML flow mapping entry: {item}"));
            };
            map.insert(parse_key(k)?, parse_scalar(v)?);
        }
        return Ok(YamlValue::Map(map));
    }
    match t {
        "true" | "True" | "TRUE" => return Ok(YamlValue::Bool(true)),
        "false" | "False" | "FALSE" => return Ok(YamlValue::Bool(false)),
        ".inf" | ".Inf" | ".INF" | "+.inf" | "+.Inf" | "+.INF" => {
            return Ok(YamlValue::Float(f64::INFINITY));
        }
        "-.inf" | "-.Inf" | "-.INF" => {
            return Ok(YamlValue::Float(f64::NEG_INFINITY));
        }
        ".nan" | ".NaN" | ".NAN" => {
            return Ok(YamlValue::Float(f64::NAN));
        }
        _ => {}
    }
    if let Ok(int_val) = t.parse::<i64>() {
        return Ok(YamlValue::Int(int_val));
    }
    if let Ok(float_val) = t.parse::<f64>() {
        if float_val.is_finite() {
            return Ok(YamlValue::Float(float_val));
        }
    }
    Ok(YamlValue::Str(t.to_owned()))
}

fn parse_block(lines: &[Line<'_>], pos: &mut usize, min_indent: usize) -> Result<YamlValue, String> {
    if *pos >= lines.len() || lines[*pos].indent < min_indent {
        return Ok(YamlValue::Null);
    }
    let base_indent = lines[*pos].indent;
    if lines[*pos].content == "-" || lines[*pos].content.starts_with("- ") {
        parse_seq(lines, pos, base_indent)
    } else if split_key_value(lines[*pos].content).is_some() {
        parse_map(lines, pos, base_indent)
    } else {
        let val = parse_scalar(lines[*pos].content)?;
        *pos += 1;
        Ok(val)
    }
}

fn parse_seq(lines: &[Line<'_>], pos: &mut usize, base_indent: usize) -> Result<YamlValue, String> {
    let mut items = Vec::new();
    while *pos < lines.len() {
        let line = &lines[*pos];
        if line.indent < base_indent {
            break;
        }
        if line.indent != base_indent {
            return Err(format!(
                "unexpected indentation on YAML line {}",
                line.line_no
            ));
        }
        let rest = if line.content == "-" {
            ""
        } else if let Some(after) = line.content.strip_prefix("- ") {
            after.trim()
        } else {
            break;
        };
        *pos += 1;
        if rest.is_empty() {
            if *pos < lines.len() && lines[*pos].indent > base_indent {
                items.push(parse_block(lines, pos, base_indent + 1)?);
            } else {
                items.push(YamlValue::Null);
            }
        } else {
            items.push(parse_scalar(rest)?);
        }
    }
    Ok(YamlValue::Seq(items))
}

fn parse_map(lines: &[Line<'_>], pos: &mut usize, base_indent: usize) -> Result<YamlValue, String> {
    let mut map = BTreeMap::new();
    while *pos < lines.len() {
        let line = &lines[*pos];
        if line.indent < base_indent {
            break;
        }
        if line.indent != base_indent {
            return Err(format!(
                "unexpected indentation on YAML line {}",
                line.line_no
            ));
        }
        if line.content == "-" || line.content.starts_with("- ") {
            break;
        }
        let Some((raw_key, raw_val)) = split_key_value(line.content) else {
            return Err(format!("expected key: value on YAML line {}", line.line_no));
        };
        let key = parse_key(raw_key)?;
        *pos += 1;
        let value = if raw_val.is_empty() {
            if *pos < lines.len() && lines[*pos].indent > base_indent {
                parse_block(lines, pos, base_indent + 1)?
            } else {
                YamlValue::Null
            }
        } else {
            parse_scalar(raw_val)?
        };
        map.insert(key, value);
    }
    Ok(YamlValue::Map(map))
}

pub fn parse_yaml_str(input: &str) -> Result<YamlValue, String> {
    let stripped = input.strip_prefix('\u{feff}').unwrap_or(input);
    let mut lines = Vec::new();
    for (idx, raw_line) in stripped.lines().enumerate() {
        let cleaned = strip_comment(raw_line);
        let trimmed = cleaned.trim();
        if trimmed.is_empty() || trimmed == "---" || trimmed == "..." {
            continue;
        }
        let indent = cleaned.bytes().take_while(|&b| b == b' ').count();
        lines.push(Line {
            indent,
            content: &cleaned[indent..],
            line_no: idx + 1,
        });
    }
    if lines.is_empty() {
        return Ok(YamlValue::Null);
    }
    let mut pos = 0usize;
    parse_block(&lines, &mut pos, 0)
}

pub fn load_yaml_file(path: &Path) -> Result<YamlValue, String> {
    let text = fs::read_to_string(path)
        .map_err(|e| format!("failed to read YAML {}: {e}", path.display()))?;
    parse_yaml_str(&text)
}

/// Read a SLAM installation profile and merge it over its `defaults:` common
/// `slam:` section, matching `lingtu::slam::readProfile()` in `profile.hpp`.
pub fn read_profile(path: &Path) -> Result<YamlValue, String> {
    let profile = load_yaml_file(path)?;
    let Some(profile_map) = profile.as_map() else {
        return Ok(profile);
    };
    let Some(defaults_val) = profile_map.get("defaults") else {
        return Ok(profile);
    };
    let Some(defaults_rel) = defaults_val.as_str() else {
        return Err("SLAM defaults must be a relative path string".to_owned());
    };
    let common_path = path.parent().unwrap_or_else(|| Path::new("")).join(defaults_rel);
    let common_doc = load_yaml_file(&common_path)?;
    let Some(common_slam) = common_doc.get("slam").and_then(YamlValue::as_map) else {
        return Err("SLAM defaults must contain a slam mapping".to_owned());
    };

    let mut config = common_slam.clone();
    for (key, value) in profile_map {
        if key == "defaults" {
            continue;
        }
        if let (Some(YamlValue::Map(section)), YamlValue::Map(override_section)) =
            (config.get_mut(key), value)
        {
            for (field_k, field_v) in override_section {
                section.insert(field_k.clone(), field_v.clone());
            }
        } else {
            config.insert(key.clone(), value.clone());
        }
    }
    Ok(YamlValue::Map(config))
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use std::time::{SystemTime, UNIX_EPOCH};

    use super::*;

    fn temp_dir(prefix: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let dir = std::env::temp_dir().join(format!("{prefix}-{}-{nanos}", std::process::id()));
        fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    #[test]
    fn merges_defaults_and_preserves_partial_section_overrides() {
        let dir = temp_dir("lingtu-slam-profile");
        let common_path = dir.join("common.yaml");
        let robot_path = dir.join("robot.yaml");

        fs::write(
            &common_path,
            "\
topics:
  - /slam/odometry
slam:
  scan_resolution: 0.25
  elevator_mode: \"invalid\"
  elevator_entry:
    range_m: 3.0
    hold_s: 3.25
    motion_m: 0.15
",
        )
        .unwrap();
        fs::write(
            &robot_path,
            "\
defaults: common.yaml
elevator_mode: \"off\"
elevator_entry:
  range_m: 4.25
",
        )
        .unwrap();

        let merged = read_profile(&robot_path).expect("merge profile");
        assert_eq!(merged.get("scan_resolution").and_then(YamlValue::as_f64), Some(0.25));
        assert_eq!(merged.get("elevator_mode").and_then(YamlValue::as_str), Some("off"));
        let entry = merged.get("elevator_entry").expect("elevator_entry");
        assert_eq!(entry.get("hold_s").and_then(YamlValue::as_f64), Some(3.25));
        assert_eq!(entry.get("range_m").and_then(YamlValue::as_f64), Some(4.25));
        assert_eq!(entry.get("motion_m").and_then(YamlValue::as_f64), Some(0.15));
        assert!(merged.get("defaults").is_none());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn rejects_defaults_without_slam_mapping() {
        let dir = temp_dir("lingtu-slam-profile-bad");
        fs::write(dir.join("common.yaml"), "other: 1\n").unwrap();
        let robot_path = dir.join("robot.yaml");
        fs::write(&robot_path, "defaults: common.yaml\n").unwrap();

        let err = read_profile(&robot_path).unwrap_err();
        assert_eq!(err, "SLAM defaults must contain a slam mapping");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn parses_real_repository_slam_profiles() {
        let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .ancestors()
            .nth(4)
            .expect("repo root");

        let go2 = repo_root.join("config/robots/unitree/go2/sensors/mid360_ltlio.yaml");
        let go2_cfg = read_profile(&go2).expect("read go2 profile");
        assert_eq!(go2_cfg.get("acc_scale").and_then(YamlValue::as_f64), Some(9.91));
        assert_eq!(
            go2_cfg.get("scan_resolution").and_then(YamlValue::as_f64),
            Some(0.25)
        );
        assert_eq!(
            go2_cfg.get("imu_init_num").and_then(YamlValue::as_i64),
            Some(100)
        );
        assert_eq!(
            go2_cfg
                .get("navigation_body_from_imu_rotation")
                .and_then(YamlValue::as_seq)
                .map(<[YamlValue]>::len),
            Some(9)
        );
        assert_eq!(
            go2_cfg
                .get("online_mapping")
                .and_then(|m| m.get("huber_k"))
                .and_then(YamlValue::as_f64),
            Some(1.345)
        );
        assert_eq!(
            go2_cfg
                .get("bbs3d")
                .and_then(|m| m.get("source_max_range"))
                .and_then(YamlValue::as_f64),
            Some(25.0)
        );
        assert_eq!(
            go2_cfg
                .get("bbs3d")
                .and_then(|m| m.get("timeout_ms"))
                .and_then(YamlValue::as_i64),
            Some(30_000)
        );

        let thunder = repo_root.join("config/robots/doso/thunder_v4/sensors/mid360_ltlio.yaml");
        let thunder_cfg = read_profile(&thunder).expect("read thunder profile");
        assert_eq!(
            thunder_cfg
                .get("imu_static_acc_thresh")
                .and_then(YamlValue::as_f64),
            Some(0.25)
        );

        let sim = repo_root.join("config/system/settings/sim_mid360.yaml");
        let sim_cfg = read_profile(&sim).expect("read sim profile");
        assert_eq!(
            sim_cfg.get("odom_prior_enabled").and_then(YamlValue::as_bool),
            Some(true)
        );
        assert_eq!(
            sim_cfg
                .get("relocalization_min_evaluated_points")
                .and_then(YamlValue::as_i64),
            Some(30)
        );
    }

    #[test]
    fn parses_special_yaml_floats_and_flow_maps() {
        let doc = parse_yaml_str("a: .inf\nb: -.inf\nc: .nan\nd: {x: 1, y: true}\n").unwrap();
        assert_eq!(
            doc.get("a").and_then(YamlValue::as_f64),
            Some(f64::INFINITY)
        );
        assert_eq!(
            doc.get("b").and_then(YamlValue::as_f64),
            Some(f64::NEG_INFINITY)
        );
        assert!(doc.get("c").and_then(YamlValue::as_f64).unwrap().is_nan());
        assert_eq!(
            doc.get("d").and_then(|m| m.get("y")).and_then(YamlValue::as_bool),
            Some(true)
        );
    }
}
