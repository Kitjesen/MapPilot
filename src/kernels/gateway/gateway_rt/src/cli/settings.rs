//! Generate C++17 `lingtu/settings.hpp` from `config/system/settings/*.yaml`.

use anyhow::{bail, ensure, Context, Result};
use serde_yaml::{Mapping, Value};
use std::fmt::Write as _;
use std::fs;
use std::path::Path;

fn is_valid_cpp_ident(s: &str) -> bool {
    let mut bytes = s.bytes();
    bytes
        .next()
        .is_some_and(|b| b.is_ascii_alphabetic() || b == b'_')
        && bytes.all(|b| b.is_ascii_alphanumeric() || b == b'_')
}

fn scalar_literal(val: &Value) -> Result<(&'static str, String)> {
    match val {
        Value::Bool(b) => Ok(("bool", if *b { "true" } else { "false" }.to_owned())),
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                Ok(("int", i.to_string()))
            } else if let Some(u) = n.as_u64() {
                Ok(("int", u.to_string()))
            } else if let Some(f) = n.as_f64().filter(|f| f.is_finite()) {
                let mut s = f.to_string();
                if !s.contains(['.', 'e', 'E']) {
                    s.push_str(".0");
                }
                Ok(("double", s))
            } else {
                bail!("non-finite numeric setting: {val:?}")
            }
        }
        Value::String(s) => Ok(("const char*", serde_json::to_string(s)?)),
        Value::Sequence(items) if !items.is_empty() => {
            let mut rendered = Vec::with_capacity(items.len());
            let mut has_int = false;
            let mut has_double = false;
            let mut other_kind: Option<&'static str> = None;

            for item in items {
                let (kind, text) = scalar_literal(item)?;
                match kind {
                    "int" => has_int = true,
                    "double" => has_double = true,
                    _ => {
                        ensure!(other_kind.is_none_or(|k| k == kind), "mixed array types");
                        other_kind = Some(kind);
                    }
                }
                rendered.push(text);
            }
            let kind = if other_kind.is_some() {
                ensure!(!has_int && !has_double, "mixed array types");
                other_kind.unwrap()
            } else if has_double {
                "double"
            } else {
                "int"
            };
            let _ = other_kind;
            Ok((
                // Caller wraps with std::array<T, N>
                "__array",
                format!("std::array<{kind}, {}>|{{{{{}}}}}", rendered.len(), rendered.join(", ")),
            ))
        }
        _ => bail!("unsupported setting value: {val:?}"),
    }
}

fn emit_declarations(mapping: &Mapping, prefix: &str, out: &mut String) -> Result<()> {
    for (k, v) in mapping {
        let key = k.as_str().context("YAML setting key must be string")?;
        let name = key.replace('.', "_");
        ensure!(is_valid_cpp_ident(&name), "invalid C++ setting name: {prefix}{key}");
        if let Value::Mapping(sub) = v {
            writeln!(out, "namespace {name} {{").unwrap();
            emit_declarations(sub, &format!("{prefix}{key}."), out)?;
            writeln!(out, "}}  // namespace {name}").unwrap();
        } else {
            let (kind, text) = scalar_literal(v)?;
            if kind == "__array" {
                let (arr_type, init) = text.split_once('|').unwrap();
                writeln!(out, "inline constexpr {arr_type} {name} = {init};").unwrap();
            } else {
                writeln!(out, "inline constexpr {kind} {name} = {text};").unwrap();
            }
        }
    }
    Ok(())
}

pub fn generate_header(dir: &Path) -> Result<String> {
    let mut paths: Vec<_> = fs::read_dir(dir)
        .with_context(|| dir.display().to_string())?
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().and_then(|e| e.to_str()) == Some("yaml"))
        .collect();
    paths.sort();

    let mut out = String::from(
        "// Generated from config/system/settings/*.yaml. Do not edit.\n#pragma once\n#include <array>\nnamespace lingtu::settings {\n",
    );
    for path in paths {
        let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("");
        ensure!(is_valid_cpp_ident(stem), "invalid settings filename: {}", path.display());
        let doc: Value = serde_yaml::from_str(&fs::read_to_string(&path)?)
            .with_context(|| path.display().to_string())?;
        let map = doc.as_mapping().context("settings YAML root must be mapping")?;
        writeln!(out, "namespace {stem} {{").unwrap();
        emit_declarations(map, "", &mut out)?;
        writeln!(out, "}}  // namespace {stem}").unwrap();
    }
    out.push_str("}  // namespace lingtu::settings\n");
    Ok(out)
}

/// Dispatch `lingtu gen-settings <settings-dir> <output-hpp>`.
pub fn run(args: &[String]) -> Result<()> {
    ensure!(args.len() == 2, "usage: lingtu gen-settings <settings-dir> <output-hpp>");
    let content = generate_header(Path::new(&args[0]))?;
    let out_path = Path::new(&args[1]);
    if let Some(parent) = out_path.parent() {
        fs::create_dir_all(parent)?;
    }
    if fs::read_to_string(out_path).ok().as_deref() != Some(content.as_str()) {
        fs::write(out_path, content)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn generates_cpp_settings_header() {
        let settings_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../../config/system/settings");
        let hdr = generate_header(&settings_dir).expect("generate settings header");
        assert!(hdr.starts_with("// Generated from config/system/settings/*.yaml."));
        assert!(hdr.contains("namespace control {"));
        assert!(hdr.contains("tick_hz = 100.0;"));
    }
}
