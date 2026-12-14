//! Robot identity lookup (`robot-info`) and Product build resolution (`build-scripts`).

use anyhow::{bail, ensure, Context, Result};
use serde_json::json;
use serde_yaml::Value;
use std::collections::BTreeSet;
use std::env;
use std::fs;
use std::path::{Path, PathBuf};

const NATIVE_BUILD_STAGES: &[(&[&str], &str)] = &[
    (&["lidar", "imu"], "scripts/build/build_livox_sdk2_stream.sh"),
    (&["slam"], "scripts/build/build_slam_core.sh"),
    (&["maps"], "scripts/build/build_mapd.sh"),
    (&["traversability", "nav", "explore"], "scripts/build/build_nav_endpoint.sh"),
    (&["camera"], "scripts/build/build_camera_dds.sh"),
    (&["video"], "scripts/build/build_camera_video.sh"),
    (&["host"], "scripts/build/build_dds_probe.sh"),
    (&["host"], "scripts/build/build_gateway_rt.sh"),
    (&["driver"], "scripts/build/build_driver.sh"),
];

pub(crate) fn valid_segment(seg: &str) -> bool {
    !seg.is_empty() && seg.bytes().all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-'))
}

pub(crate) fn find_robot_yaml(repo: &Path, robot: &str) -> Result<(String, PathBuf)> {
    if let Some(ovr) = env::var("LINGTU_ROBOT_CONFIG").ok().filter(|s| !s.trim().is_empty()) {
        let p = PathBuf::from(ovr.trim());
        ensure!(p.is_file(), "LINGTU_ROBOT_CONFIG for robot '{robot}' not found: {}", p.display());
        return Ok((robot.to_owned(), p));
    }

    let robots_dir = repo.join("config/robots");
    if robot.contains('/') {
        let parts: Vec<&str> = robot.split('/').collect();
        ensure!(parts.len() == 2 && parts.iter().all(|s| valid_segment(s)), "invalid robot name: {robot}");
        let p = robots_dir.join(parts[0]).join(parts[1]).join("robot.yaml");
        ensure!(p.is_file(), "RobotConfig not found: {}", p.display());
        return Ok((robot.to_owned(), p));
    }

    ensure!(valid_segment(robot), "invalid robot name: {robot}");
    let mut matches = Vec::new();
    for vendor_entry in fs::read_dir(&robots_dir).with_context(|| robots_dir.display().to_string())?.flatten() {
        let vpath = vendor_entry.path();
        if !vpath.is_dir() {
            continue;
        }
        let cfg = vpath.join(robot).join("robot.yaml");
        if cfg.is_file() {
            let vendor = vendor_entry.file_name().to_string_lossy().into_owned();
            matches.push((format!("{vendor}/{robot}"), cfg));
        }
    }
    ensure!(matches.len() == 1, "expected unique robot '{robot}' in {}, found {}", robots_dir.display(), matches.len());
    Ok(matches.pop().unwrap())
}

fn yaml_str<'a>(val: &'a Value, section: &str, key: &str) -> &'a str {
    val.get(section)
        .and_then(|s| s.get(key))
        .and_then(Value::as_str)
        .map(str::trim)
        .unwrap_or("")
}

/// Dispatch `lingtu robot-info [--robot MODEL] [--repo PATH] [--format defaults|backend|go2-net|json]`.
pub fn run_robot_info(args: &[String]) -> Result<()> {
    let mut robot_arg: Option<String> = None;
    let mut repo = super::args::default_repo_root();
    let mut format = "defaults".to_owned();

    let mut it = args.iter();
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--robot" => robot_arg = Some(it.next().context("--robot requires value")?.trim().to_owned()),
            "--repo" => repo = PathBuf::from(it.next().context("--repo requires path")?),
            "--format" => format = it.next().context("--format requires value")?.trim().to_owned(),
            other => bail!("unknown robot-info option: {other}"),
        }
    }

    let env_robot = ["LINGTU_PACKAGE_ROBOT", "LINGTU_DEPLOY_ROBOT", "LINGTU_ROBOT"]
        .into_iter()
        .find_map(|k| env::var(k).ok().map(|s| s.trim().to_owned()).filter(|s| !s.is_empty()));
    let config_path_env = env::var("LINGTU_CONFIG_PATH")
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty());

    let (resolved_robot, cfg_path) = if let Some(r) = robot_arg.filter(|s| !s.is_empty()).or(env_robot) {
        find_robot_yaml(&repo, &r)?
    } else if let Some(cp) = config_path_env {
        let p = PathBuf::from(cp);
        ensure!(p.is_file(), "RobotConfig not found: {}", p.display());
        ("custom".to_owned(), p)
    } else {
        bail!("set --robot, LINGTU_PACKAGE_ROBOT, LINGTU_DEPLOY_ROBOT, LINGTU_ROBOT, or LINGTU_CONFIG_PATH");
    };

    let raw = fs::read_to_string(&cfg_path).with_context(|| cfg_path.display().to_string())?;
    let yaml: Value = serde_yaml::from_str(&raw).with_context(|| cfg_path.display().to_string())?;
    let backend = yaml_str(&yaml, "driver", "backend");
    ensure!(matches!(backend, "doso" | "go2"), "unsupported driver.backend '{backend}' in {}", cfg_path.display());

    let cam_raw = yaml_str(&yaml, "camera", "capture_driver");
    let camera_driver = if cam_raw.is_empty() { "orbbec_native" } else { cam_raw };
    ensure!(
        matches!(camera_driver, "orbbec_native" | "realsense_native"),
        "unsupported camera.capture_driver '{camera_driver}'"
    );

    let iface = yaml_str(&yaml, "driver", "network_interface");
    let net_addr = yaml_str(&yaml, "driver", "network_address");
    let probe_ip = yaml_str(&yaml, "driver", "probe_ip");

    match format.as_str() {
        "defaults" => println!("{resolved_robot} {backend} {camera_driver}"),
        "backend" => println!("{backend}"),
        "go2-net" => println!("{iface} {net_addr} {probe_ip}"),
        "json" => println!(
            "{}",
            json!({
                "robot": resolved_robot,
                "backend": backend,
                "capture_driver": camera_driver,
                "network_interface": iface,
                "network_address": net_addr,
                "probe_ip": probe_ip,
            })
        ),
        other => bail!("unknown --format '{other}' (expected defaults|backend|go2-net|json)"),
    }
    Ok(())
}

fn push_process_names(out: &mut Vec<String>, val: Option<&Value>) -> Result<()> {
    let Some(list) = val else {
        return Ok(());
    };
    let arr = list.as_sequence().context("processes field must be a sequence")?;
    for item in arr {
        let s = item.as_str().context("process entry must be string")?.trim();
        if !s.is_empty() && !out.iter().any(|x| x == s) {
            out.push(s.to_owned());
        }
    }
    Ok(())
}

/// Dispatch `lingtu build-scripts PRODUCT [--profile|--variant NAME] [--camera-driver DRIVER] [--repo PATH]`.
pub fn run_build_scripts(args: &[String]) -> Result<()> {
    let mut product_raw: Option<String> = None;
    let mut variant_opt: Option<String> = None;
    let mut camera_driver = "orbbec_native".to_owned();
    let mut repo = super::args::default_repo_root();

    let mut it = args.iter();
    while let Some(arg) = it.next() {
        if let Some(val) = arg.strip_prefix("--profile=").or_else(|| arg.strip_prefix("--variant=")) {
            variant_opt = Some(val.trim().to_owned());
        } else {
            match arg.as_str() {
                "--profile" | "--variant" => {
                    variant_opt = Some(it.next().context("--profile requires value")?.trim().to_owned());
                }
                "--camera-driver" => {
                    camera_driver = it.next().context("--camera-driver requires value")?.trim().to_owned();
                }
                "--repo" => repo = PathBuf::from(it.next().context("--repo requires path")?),
                s if s.starts_with('-') => bail!("unknown build-scripts option: {s}"),
                _ => {
                    ensure!(product_raw.is_none(), "unexpected argument: {arg}");
                    product_raw = Some(arg.clone());
                }
            }
        }
    }

    let raw_product = product_raw.context("build-scripts requires PRODUCT")?;
    let product = match raw_product.trim() {
        "tracking" | "inspection" => "nav",
        other => other,
    };
    ensure!(valid_segment(product), "invalid product name: {product}");

    let ppath = repo.join("config/system/products").join(format!("{product}.yaml"));
    let doc: Value = serde_yaml::from_str(&fs::read_to_string(&ppath).with_context(|| ppath.display().to_string())?)?;

    let mut processes = Vec::new();
    push_process_names(&mut processes, doc.get("processes"))?;

    if let Some(variants) = doc.get("variants").and_then(Value::as_mapping) {
        let def_var = doc.get("default_variant").and_then(Value::as_str).unwrap_or("").trim();
        let selected = variant_opt.as_deref().unwrap_or(def_var);
        let variant = variants
            .get(Value::String(selected.to_owned()))
            .and_then(Value::as_mapping)
            .with_context(|| format!("product '{product}' has no variant '{selected}'"))?;
        if variant.contains_key(&Value::String("processes".into())) {
            processes.clear();
            push_process_names(&mut processes, variant.get(&Value::String("processes".into())))?;
        }
        push_process_names(&mut processes, variant.get(&Value::String("processes_add".into())))?;
    } else if variant_opt.is_some() {
        bail!("product '{product}' does not declare variants");
    }

    let name_set: BTreeSet<&str> = processes.iter().map(String::as_str).collect();
    let capture_script = match camera_driver.as_str() {
        "orbbec_native" => "scripts/build/build_orbbec_native.sh",
        "realsense_native" => "scripts/build/build_realsense_native.sh",
        other => bail!("unsupported camera capture driver: {other}"),
    };

    for (required, script) in NATIVE_BUILD_STAGES {
        if !required.iter().any(|r| name_set.contains(*r)) {
            continue;
        }
        if required.contains(&"camera") {
            println!("{capture_script}");
        }
        println!("{script}");
    }
    println!("scripts/build/build_native_recording.sh");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn repo() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../..")
    }

    #[test]
    fn resolves_go2_and_thunder_configs() {
        let (_, p_go2) = find_robot_yaml(&repo(), "go2").unwrap();
        let y_go2: Value = serde_yaml::from_str(&fs::read_to_string(p_go2).unwrap()).unwrap();
        assert_eq!(yaml_str(&y_go2, "driver", "backend"), "go2");
        assert_eq!(yaml_str(&y_go2, "camera", "capture_driver"), "realsense_native");

        let (id_th, p_th) = find_robot_yaml(&repo(), "doso/thunder_v4").unwrap();
        assert_eq!(id_th, "doso/thunder_v4");
        let y_th: Value = serde_yaml::from_str(&fs::read_to_string(p_th).unwrap()).unwrap();
        assert_eq!(yaml_str(&y_th, "driver", "backend"), "doso");
    }

    #[test]
    fn resolves_nav_camera_and_explore_scripts() {
        let root = repo().display().to_string();
        run_build_scripts(&["tracking".into(), "--variant".into(), "camera".into(), "--repo".into(), root.clone()]).unwrap();
        run_build_scripts(&["explore".into(), "--repo".into(), root]).unwrap();
    }
}
