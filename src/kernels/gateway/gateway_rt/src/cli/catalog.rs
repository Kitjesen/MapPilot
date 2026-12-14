//! Real systemd service catalog resolved from `config/system/envs/real.yaml`.

use anyhow::{bail, ensure, Context, Result};
use serde::Deserialize;
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

const RUNTIME_INSTALL_ORDER: &[&str] = &[
    "lidar",
    "camera",
    "video",
    "slam",
    "maps",
    "traversability",
    "nav",
    "driver",
    "explore",
    "lingtu",
];

#[derive(Deserialize)]
struct ProcessEntry {
    target: String,
}

#[derive(Deserialize)]
struct RealEnv {
    processes: BTreeMap<String, ProcessEntry>,
}

struct ServiceDef {
    name: String,
    unit: Option<String>,
    retired: Vec<String>,
}

fn canonical_name(name: &str) -> &str {
    match name {
        "host" => "lingtu",
        _ => name,
    }
}

fn load_catalog(repo: &Path) -> Result<Vec<ServiceDef>> {
    let path = repo.join("config/system/envs/real.yaml");
    let raw = fs::read_to_string(&path).with_context(|| path.display().to_string())?;
    let env: RealEnv = serde_yaml::from_str(&raw).with_context(|| path.display().to_string())?;
    let unit_for = |role: &str| -> Result<String> {
        env.processes
            .get(role)
            .map(|p| p.target.clone())
            .with_context(|| format!("missing process '{role}' in {}", path.display()))
    };
    let host_unit = unit_for("host")?;

    Ok(vec![
        ServiceDef { name: "lingtu".into(), unit: Some(host_unit.clone()), retired: vec![] },
        ServiceDef { name: "gateway".into(), unit: Some(host_unit), retired: vec![] },
        ServiceDef { name: "lidar".into(), unit: Some(unit_for("lidar")?), retired: vec![] },
        ServiceDef { name: "driver".into(), unit: Some(unit_for("driver")?), retired: vec![] },
        ServiceDef { name: "camera".into(), unit: Some(unit_for("camera")?), retired: vec![] },
        ServiceDef { name: "video".into(), unit: Some(unit_for("video")?), retired: vec![] },
        ServiceDef { name: "brainstem".into(), unit: None, retired: vec![] },
        ServiceDef { name: "gnss".into(), unit: Some("lt-gnss.service".into()), retired: vec![] },
        ServiceDef { name: "nav".into(), unit: Some(unit_for("nav")?), retired: vec![] },
        ServiceDef { name: "traversability".into(), unit: Some(unit_for("traversability")?), retired: vec![] },
        ServiceDef { name: "explore".into(), unit: Some(unit_for("explore")?), retired: vec![] },
        ServiceDef { name: "slam".into(), unit: Some(unit_for("slam")?), retired: vec![] },
        ServiceDef { name: "maps".into(), unit: Some(unit_for("maps")?), retired: vec![] },
    ])
}

fn find_service<'a>(catalog: &'a [ServiceDef], raw: &str) -> Option<&'a ServiceDef> {
    let key = canonical_name(raw.trim());
    catalog.iter().find(|s| s.name == key)
}

fn install_modes(catalog: &[ServiceDef]) -> Vec<String> {
    let mut modes: Vec<String> = catalog
        .iter()
        .filter(|s| s.unit.is_some())
        .map(|s| s.name.clone())
        .collect();
    modes.extend(["host", "field-cpp"].into_iter().map(str::to_owned));
    modes.sort();
    modes.dedup();
    modes
}

fn extract_repo(args: &[String]) -> Result<(PathBuf, Vec<String>)> {
    let mut repo = super::args::default_repo_root();
    let mut rest = Vec::with_capacity(args.len());
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        if let Some(val) = arg.strip_prefix("--repo=") {
            repo = PathBuf::from(val);
        } else if arg == "--repo" {
            let val = it.next().context("--repo requires a path")?;
            repo = PathBuf::from(val);
        } else {
            rest.push(arg.clone());
        }
    }
    Ok((repo, rest))
}

/// Dispatch `lingtu catalog <cmd> ...`, returning process exit code (2 for unknown items).
pub fn run(args: &[String]) -> Result<i32> {
    let (repo, rest) = extract_repo(args)?;
    let catalog = load_catalog(&repo)?;
    let cmd = rest.first().map(String::as_str).unwrap_or("install-services");
    let arg = rest.get(1).map(String::as_str).unwrap_or("field-cpp").trim();

    match cmd {
        "install-services" => {
            if arg.is_empty() || arg == "field-cpp" {
                for item in RUNTIME_INSTALL_ORDER {
                    println!("{item}");
                }
                return Ok(0);
            }
            if let Some(def) = find_service(&catalog, arg).filter(|d| d.unit.is_some()) {
                println!("{}", def.name);
                return Ok(0);
            }
            Ok(2)
        }
        "install-modes" => {
            for mode in install_modes(&catalog) {
                println!("{mode}");
            }
            Ok(0)
        }
        "install-unit" => {
            ensure!(rest.len() >= 2, "install-unit requires a service name");
            if let Some(unit) = find_service(&catalog, arg).and_then(|d| d.unit.as_deref()) {
                println!("{unit}");
                return Ok(0);
            }
            Ok(2)
        }
        "retired-units" => {
            ensure!(rest.len() >= 2, "retired-units requires a service name");
            let Some(def) = find_service(&catalog, arg) else {
                return Ok(2);
            };
            for unit in &def.retired {
                println!("{unit}");
            }
            Ok(0)
        }
        "resolve-batch" => {
            for raw in rest.iter().skip(1) {
                let Some(def) = find_service(&catalog, raw) else {
                    bail!("Unknown real catalog service: {raw}");
                };
                let Some(unit) = def.unit.as_deref() else {
                    bail!("Service has no install unit: {raw}");
                };
                println!("{}\t{}\t{}", raw, unit, def.retired.join(","));
            }
            Ok(0)
        }
        _ => Ok(2),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn repo() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../..")
    }

    #[test]
    fn catalog_resolves_real_units() {
        let cat = load_catalog(&repo()).expect("load real.yaml catalog");
        let host = find_service(&cat, "host").unwrap();
        assert_eq!(host.name, "lingtu");
        assert_eq!(host.unit.as_deref(), Some("lt-host.service"));
        assert_eq!(find_service(&cat, "driver").unwrap().unit.as_deref(), Some("lt-driver.service"));
        assert_eq!(find_service(&cat, "gnss").unwrap().unit.as_deref(), Some("lt-gnss.service"));
        assert!(find_service(&cat, "brainstem").unwrap().unit.is_none());
        let modes = install_modes(&cat);
        assert!(modes.contains(&"field-cpp".to_owned()));
        assert!(modes.contains(&"host".to_owned()));
        assert!(!modes.contains(&"brainstem".to_owned()));
    }

    #[test]
    fn catalog_run_exit_codes() {
        let root = repo().display().to_string();
        let rc = run(&["install-unit".into(), "nav".into(), "--repo".into(), root.clone()]).unwrap();
        assert_eq!(rc, 0);
        let rc_bad = run(&["install-unit".into(), "missing_svc".into(), "--repo".into(), root]).unwrap();
        assert_eq!(rc_bad, 2);
    }
}
