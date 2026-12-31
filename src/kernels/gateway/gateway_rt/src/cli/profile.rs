//! Compile RunPlan and native process session environment from YAML configs.

use anyhow::{bail, ensure, Context, Result};
use serde_json::{json, Value as JsonValue};
use serde_yaml::{Mapping, Value};
use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

const NAV_SETTINGS_FILES: &[&str] = &[
    "control", "local", "global", "follower", "limits", "teleop", "recovery",
];

const NAV_TUNING_FIELDS: &[(&str, &str)] = &[
    ("status_s", "LINGTU_NAV_STATUS_S"),
    ("control_loop_deadline_miss_ratio_limit", "LINGTU_NAV_CONTROL_LOOP_DEADLINE_MISS_RATIO_LIMIT"),
    ("control_loop_p95_utilization_limit", "LINGTU_NAV_CONTROL_LOOP_P95_UTILIZATION_LIMIT"),
    ("localization_health_max_age_s", "LINGTU_NAV_LOCALIZATION_HEALTH_MAX_AGE_S"),
    ("driver_control_max_age_s", "LINGTU_NAV_DRIVER_CONTROL_MAX_AGE_S"),
    ("odom_max_age_s", "LINGTU_NAV_ODOM_MAX_AGE_S"),
    ("tf_max_age_s", "LINGTU_NAV_TF_MAX_AGE_S"),
    ("cloud_max_age_s", "LINGTU_NAV_CLOUD_MAX_AGE_S"),
    ("local_map_debug_points", "LINGTU_NAV_LOCAL_MAP_DEBUG_POINTS"),
    ("obstacle_voxel_size_m", "LINGTU_NAV_OBSTACLE_VOXEL_SIZE_M"),
    ("live_obstacle_ray_clear_max_range_m", "LINGTU_NAV_LIVE_OBSTACLE_RAY_CLEAR_MAX_RANGE_M"),
    ("live_obstacle_min_hits", "LINGTU_NAV_LIVE_OBSTACLE_MIN_HITS"),
    ("teleop_cmd_max_age_s", "LINGTU_TELEOP_CMD_MAX_AGE_S"),
    ("teleop_min_motion_speed_mps", "LINGTU_TELEOP_MIN_MOTION_SPEED_MPS"),
];

const OCTO_FIELDS: &[(&str, &str)] = &[
    ("max_iterations", "LINGTU_NAV_OCTO_MAX_ITERATIONS"),
    ("snap_search_radius_cells", "LINGTU_NAV_OCTO_SNAP_RADIUS_CELLS"),
    ("body_collision", "LINGTU_NAV_OCTO_BODY_COLLISION"),
    ("ground_support", "LINGTU_NAV_OCTO_GROUND_SUPPORT"),
    ("direct_support_only", "LINGTU_NAV_OCTO_DIRECT_SUPPORT_ONLY"),
    ("search_resolution_m", "LINGTU_NAV_OCTO_SEARCH_RESOLUTION_M"),
    ("surface_closing_radius_m", "LINGTU_NAV_OCTO_SURFACE_CLOSING_RADIUS_M"),
    ("support_height_m", "LINGTU_NAV_OCTO_SUPPORT_HEIGHT_M"),
    ("support_height_tolerance_m", "LINGTU_NAV_OCTO_SUPPORT_HEIGHT_TOLERANCE_M"),
    ("floor_change_penalty", "LINGTU_NAV_OCTO_FLOOR_CHANGE_PENALTY"),
    ("max_step_height_m", "LINGTU_NAV_OCTO_MAX_STEP_HEIGHT_M"),
    ("max_slope", "LINGTU_NAV_OCTO_MAX_SLOPE"),
    ("obstacle_clearance_radius_cells", "LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_RADIUS_CELLS"),
    ("obstacle_clearance_weight", "LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_WEIGHT"),
    ("terminal_tolerance_m", "LINGTU_NAV_OCTO_TERMINAL_GOAL_TOLERANCE_M"),
    ("terminal_xy_tolerance_m", "LINGTU_NAV_OCTO_TERMINAL_GOAL_XY_TOLERANCE_M"),
    ("terminal_z_tolerance_m", "LINGTU_NAV_OCTO_TERMINAL_GOAL_Z_TOLERANCE_M"),
];

const ALL_TERRAIN_GEOM_FIELDS: &[(&str, &str)] = &[
    ("lower_body_half_length", "LINGTU_NAV_LOWER_BODY_HALF_LENGTH_M"),
    ("lower_body_half_width", "LINGTU_NAV_LOWER_BODY_HALF_WIDTH_M"),
    ("wheelbase_half_length", "LINGTU_NAV_WHEELBASE_HALF_LENGTH_M"),
    ("track_half_width", "LINGTU_NAV_TRACK_HALF_WIDTH_M"),
    ("max_climb_pitch_rad", "LINGTU_NAV_MAX_CLIMB_PITCH_RAD"),
    ("min_tread_depth", "LINGTU_NAV_MIN_TREAD_DEPTH_M"),
];

const MAPS_FIELDS: &[(&str, &str, &str)] = &[
    ("publish", "state_hz", "LINGTU_MAPD_STATE_HZ"),
    ("publish", "cloud_hz", "LINGTU_MAPD_CLOUD_HZ"),
    ("publish", "map_hz", "LINGTU_MAPD_MAP_HZ"),
    ("publish", "scene_hz", "LINGTU_MAPD_SCENE_HZ"),
    ("input", "max_points", "LINGTU_MAPD_MAX_POINTS"),
    ("input", "min_range_m", "LINGTU_MAPD_MIN_RANGE_M"),
    ("input", "max_range_m", "LINGTU_MAPD_MAX_RANGE_M"),
    ("input", "stale_ms", "LINGTU_MAPD_STALE_MS"),
    ("occupancy", "resolution_m", "LINGTU_MAPD_OCCUPANCY_RESOLUTION_M"),
    ("occupancy", "size_x", "LINGTU_MAPD_OCCUPANCY_SIZE_X"),
    ("occupancy", "size_y", "LINGTU_MAPD_OCCUPANCY_SIZE_Y"),
    ("occupancy", "size_z", "LINGTU_MAPD_OCCUPANCY_SIZE_Z"),
    ("occupancy", "slide_m", "LINGTU_MAPD_OCCUPANCY_SLIDE_M"),
    ("occupancy", "ray_m", "LINGTU_MAPD_OCCUPANCY_RAY_M"),
    ("occupancy", "p_hit", "LINGTU_MAPD_OCCUPANCY_P_HIT"),
    ("occupancy", "p_miss", "LINGTU_MAPD_OCCUPANCY_P_MISS"),
    ("occupancy", "p_min", "LINGTU_MAPD_OCCUPANCY_P_MIN"),
    ("occupancy", "p_max", "LINGTU_MAPD_OCCUPANCY_P_MAX"),
    ("occupancy", "p_occ", "LINGTU_MAPD_OCCUPANCY_P_OCC"),
    ("occupancy", "decay_after_s", "LINGTU_MAPD_OCCUPANCY_DECAY_AFTER_S"),
    ("occupancy", "decay_ms", "LINGTU_MAPD_DECAY_MS"),
    ("capacity", "cloud_bytes", "LINGTU_MAPD_MAX_CLOUD_BYTES"),
    ("capacity", "point_fields", "LINGTU_MAPD_MAX_POINT_FIELDS"),
    ("capacity", "point_step", "LINGTU_MAPD_MAX_POINT_STEP"),
    ("capacity", "string_bytes", "LINGTU_MAPD_MAX_STRING_BYTES"),
    ("capacity", "scene_bytes", "LINGTU_MAPD_MAX_SCENE_BYTES"),
    ("capacity", "voxel_snapshot_points", "LINGTU_MAPD_MAX_VOXEL_SNAPSHOT_POINTS"),
    ("capacity", "voxel_snapshot_radius_m", "LINGTU_MAPD_VOXEL_SNAPSHOT_RADIUS_M"),
    ("capacity", "voxels", "LINGTU_MAPD_MAX_VOXELS"),
    ("capacity", "accumulated_cells", "LINGTU_MAPD_MAX_ACCUMULATED_CELLS"),
    ("capacity", "accumulated_blocks", "LINGTU_MAPD_MAX_ACCUMULATED_BLOCKS"),
    ("capacity", "query_json_bytes", "LINGTU_MAPD_QUERY_MAX_JSON_BYTES"),
    ("save", "patches", "LINGTU_MAP_SAVE_PATCHES"),
    ("save", "build_octomap", "LINGTU_MAP_SAVE_BUILD_OCTOMAP"),
    ("save", "octomap_resolution_m", "LINGTU_MAP_SAVE_OCTOMAP_RESOLUTION"),
    ("save", "dynamic_filter", "LINGTU_SAVE_DYNAMIC_FILTER"),
    ("save", "dynamic_filter_required", "LINGTU_SAVE_DYNAMIC_FILTER_REQUIRED"),
    ("save", "dynamic_filter_command", "LINGTU_SAVE_DYNAMIC_FILTER_COMMAND"),
    ("save", "dynamic_filter_timeout_s", "LINGTU_MAP_SAVE_DYNAMIC_FILTER_TIMEOUT_SEC"),
    ("save", "max_xy_m", "LINGTU_MAP_SAVE_MAX_XY_M"),
    ("save", "z_below_m", "LINGTU_MAP_SAVE_Z_BELOW_M"),
    ("save", "z_above_m", "LINGTU_MAP_SAVE_Z_ABOVE_M"),
    ("save", "profile", "LINGTU_MAP_SAVE_PROFILE"),
    ("save", "data_source", "LINGTU_DATA_SOURCE"),
];

const SLAM_RUNTIME_FIELDS: &[(&str, &str)] = &[
    ("tick_hz", "LINGTU_SLAM_TICK_HZ"),
    ("log_status_s", "LINGTU_SLAM_LOG_STATUS_S"),
    ("status_json_hz", "LINGTU_SLAM_STATUS_JSON_HZ"),
    ("cloud_snapshot_hz", "LINGTU_SLAM_CLOUD_SNAPSHOT_HZ"),
    ("lidar_scan_snapshot_hz", "LINGTU_SLAM_LIDAR_SCAN_SNAPSHOT_HZ"),
    ("track_against_map_period_s", "LINGTU_SLAM_TRACK_AGAINST_MAP_PERIOD_S"),
];

const EXPLORE_PARAM_FLOATS: &[(&str, &str, f64, f64)] = &[
    ("segment.max_distance_m", "LINGTU_NAV_SEGMENT_MAX_DISTANCE_M", 0.25, 50.0),
    ("risk.stop_threshold", "LINGTU_NAV_SEGMENT_RISK_STOP", 0.0, 100.0),
    ("risk.resume_threshold", "LINGTU_NAV_SEGMENT_RISK_RESUME", 0.0, 100.0),
    ("map_input.max_age_s", "LINGTU_NAV_SEGMENT_MAP_MAX_AGE_S", 0.02, 10.0),
];

const EXPLORE_PARAM_INTS: &[(&str, &str, i64, i64)] = &[
    ("segment.max_waypoints", "LINGTU_NAV_SEGMENT_MAX_WAYPOINTS", 2, 4096),
];

fn read_yaml(path: &Path) -> Result<Value> {
    let raw = fs::read_to_string(path).with_context(|| path.display().to_string())?;
    serde_yaml::from_str(&raw).with_context(|| path.display().to_string())
}

fn repo_rel_posix(repo: &Path, path: &Path) -> String {
    match path.strip_prefix(repo) {
        Ok(rel) => rel.to_string_lossy().replace('\\', "/"),
        Err(_) => path.to_string_lossy().replace('\\', "/"),
    }
}

fn scalar_text(val: &Value) -> Result<String> {
    match val {
        Value::Bool(b) => Ok(if *b { "1" } else { "0" }.to_owned()),
        Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                Ok(i.to_string())
            } else if let Some(u) = n.as_u64() {
                Ok(u.to_string())
            } else if let Some(f) = n.as_f64().filter(|f| f.is_finite()) {
                Ok(fmt_num(f))
            } else {
                bail!("non-finite YAML number: {val:?}")
            }
        }
        Value::String(s) => Ok(s.clone()),
        Value::Null => Ok(String::new()),
        other => bail!("expected scalar YAML value, got {other:?}"),
    }
}

fn fmt_num(v: f64) -> String {
    if v == 0.0 {
        "0".to_owned()
    } else {
        format!("{v}")
    }
}

// Match Python float formatting (`12.0`, `0.0`) for RunPlan env parity.
fn fmt_float(v: f64) -> String {
    if v == 0.0 {
        return "0.0".to_owned();
    }
    let mut s = format!("{v}");
    if !s.contains(['.', 'e', 'E']) {
        s.push_str(".0");
    }
    s
}

fn get_f64(map: Option<&Value>, key: &str, default: Option<f64>) -> Result<f64> {
    match map.and_then(|m| m.get(key)) {
        Some(v) => v
            .as_f64()
            .filter(|n| n.is_finite())
            .with_context(|| format!("expected finite number for '{key}'")),
        None => default.with_context(|| format!("missing required numeric key '{key}'")),
    }
}

fn get_i64(map: Option<&Value>, key: &str, default: Option<i64>) -> Result<i64> {
    match map.and_then(|m| m.get(key)) {
        Some(v) => v
            .as_i64()
            .with_context(|| format!("expected integer for '{key}'")),
        None => default.with_context(|| format!("missing required integer key '{key}'")),
    }
}

fn get_str<'a>(map: Option<&'a Value>, key: &str, default: &'a str) -> &'a str {
    map.and_then(|m| m.get(key))
        .and_then(Value::as_str)
        .map(str::trim)
        .unwrap_or(default)
}

fn get_bool(map: Option<&Value>, key: &str, default: bool) -> bool {
    map.and_then(|m| m.get(key))
        .and_then(Value::as_bool)
        .unwrap_or(default)
}

fn map_at<'a>(val: &'a Value, key: &str) -> Option<&'a Value> {
    val.get(key)
}

fn insert_yaml_map(dst: &mut BTreeMap<String, Value>, src: &Mapping) {
    for (k, v) in src {
        if let Some(ks) = k.as_str() {
            dst.insert(ks.to_owned(), v.clone());
        }
    }
}

fn resolve_profile_roles(repo: &Path, profile: &str) -> Result<(Vec<String>, Vec<JsonValue>)> {
    ensure!(
        matches!(profile, "standard" | "camera" | "semantic"),
        "unknown profile '{profile}'"
    );
    let mut chain = Vec::new();
    let mut cur = Some(profile.to_owned());
    let mut seen = BTreeSet::new();
    while let Some(name) = cur {
        ensure!(seen.insert(name.clone()), "cyclic profile inheritance");
        let doc = read_yaml(&repo.join("config/system/profiles").join(format!("{name}.yaml")))?;
        cur = doc.get("extends").and_then(Value::as_str).map(str::to_owned);
        chain.push(doc);
    }
    chain.reverse();

    let mut roles = Vec::new();
    for doc in &chain {
        for field in ["processes", "processes_add"] {
            if let Some(seq) = doc.get(field).and_then(Value::as_sequence) {
                for item in seq {
                    if let Some(r) = item.as_str().map(str::trim).filter(|s| !s.is_empty()) {
                        if !roles.iter().any(|x| x == r) {
                            roles.push(r.to_owned());
                        }
                    }
                }
            }
        }
    }

    let real_env = read_yaml(&repo.join("config/system/envs/real.yaml"))?;
    let real_procs = real_env
        .get("processes")
        .and_then(Value::as_mapping)
        .context("real.yaml missing processes")?;

    let mut resolved_roles = Vec::new();
    let mut processes = Vec::new();
    let mut seen_procs = BTreeSet::new();
    for role in roles {
        let mut matched = real_procs
            .iter()
            .find(|(k, _)| k.as_str() == Some(role.as_str()));
        if matched.is_none() {
            matched = real_procs.iter().find(|(_, v)| {
                v.get("provides")
                    .and_then(Value::as_sequence)
                    .is_some_and(|arr| arr.iter().any(|p| p.as_str() == Some(role.as_str())))
            });
        }
        let Some((owner_val, spec)) = matched else {
            continue;
        };
        resolved_roles.push(role);
        let owner = owner_val.as_str().unwrap_or("");
        if seen_procs.insert(owner.to_owned()) {
            let target = spec.get("target").and_then(Value::as_str).unwrap_or("");
            processes.push(json!({"name": owner, "target": target}));
        }
    }
    Ok((resolved_roles, processes))
}

fn add_driver_env(robot_yaml: &Value, env: &mut BTreeMap<String, String>) -> Result<()> {
    let driver = map_at(robot_yaml, "driver");
    let backend = get_str(driver, "backend", "");
    ensure!(matches!(backend, "go2" | "doso"), "unsupported driver.backend '{backend}'");
    let net_if = get_str(driver, "network_interface", "");
    let control_hz = get_f64(driver, "control_rate", Some(50.0))?;
    let reconnect_s = get_f64(driver, "reconnect_interval", Some(3.0))?;
    let speed = map_at(robot_yaml, "speed");
    let safety = map_at(robot_yaml, "safety");

    env.insert("LINGTU_DRIVER_BACKEND".into(), backend.into());
    env.insert("LINGTU_DRIVER_TARGET".into(), get_str(driver, "target", "").into());
    env.insert("LINGTU_DRIVER_NETWORK_INTERFACE".into(), net_if.into());
    env.insert("LINGTU_DRIVER_NETWORK_ADDRESS".into(), get_str(driver, "network_address", "").into());
    env.insert("LINGTU_DRIVER_PROBE_IP".into(), get_str(driver, "probe_ip", "").into());
    env.insert("LINGTU_DDS_NETWORK_INTERFACE".into(), net_if.into());
    env.insert("LINGTU_DRIVER_MAX_LINEAR_MPS".into(), fmt_num(get_f64(speed, "max_linear", None)?));
    env.insert("LINGTU_DRIVER_MAX_ANGULAR_RPS".into(), fmt_num(get_f64(speed, "max_angular", None)?));
    env.insert("LINGTU_DRIVER_CMD_TIMEOUT_MS".into(), fmt_num(get_f64(safety, "cmd_vel_timeout_ms", None)?));
    env.insert("LINGTU_DRIVER_TILT_LIMIT_DEG".into(), fmt_num(get_f64(safety, "tilt_limit_deg", None)?));
    env.insert("LINGTU_DRIVER_POLL_HZ".into(), fmt_num(control_hz));
    env.insert("LINGTU_DRIVER_RECONNECT_MS".into(), fmt_num(reconnect_s * 1000.0));
    for (field, key) in [
        ("tls_ca_file", "LINGTU_DRIVER_TLS_CA_FILE"),
        ("tls_cert_file", "LINGTU_DRIVER_TLS_CERT_FILE"),
        ("tls_key_file", "LINGTU_DRIVER_TLS_KEY_FILE"),
        ("tls_server_name", "LINGTU_DRIVER_TLS_SERVER_NAME"),
    ] {
        let val = get_str(driver, field, "");
        if !val.is_empty() {
            env.insert(key.into(), val.into());
        }
    }
    env.insert("LINGTU_DRIVER_STAIRS_UP_PROFILE".into(), get_str(driver, "stairs_up_profile", "").into());
    env.insert("LINGTU_DRIVER_STAIRS_DOWN_PROFILE".into(), get_str(driver, "stairs_down_profile", "").into());
    if backend == "go2" {
        let iface = net_if.trim();
        ensure!(
            !iface.is_empty()
                && iface
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '.' | ':' | '-')),
            "Go2 driver network_interface is invalid: '{iface}'"
        );
        env.insert(
            "CYCLONEDDS_URI".into(),
            format!(
                "<CycloneDDS><Domain><General><NetworkInterfaceAddress>{iface}</NetworkInterfaceAddress></General></Domain></CycloneDDS>"
            ),
        );
    }
    Ok(())
}

fn add_lidar_env(repo: &Path, robot_yaml: &Value, env: &mut BTreeMap<String, String>) -> Result<()> {
    let settings = read_yaml(&repo.join("config/system/settings/lidar.yaml"))?;
    let lidar_set = settings.get("lidar").context("lidar.yaml missing lidar")?;
    let sdk = lidar_set.get("sdk").context("lidar.yaml missing lidar.sdk")?;
    let robot_lidar = map_at(robot_yaml, "lidar");

    let lidar_ip = get_str(robot_lidar, "lidar_ip", "");
    let host_ip = get_str(robot_lidar, "host_ip", "");
    let net_iface = get_str(robot_lidar, "network_interface", "");
    ensure!(
        !lidar_ip.is_empty() && !host_ip.is_empty() && !net_iface.is_empty(),
        "robot.yaml lidar requires lidar_ip, host_ip and network_interface"
    );

    let ports = robot_lidar.and_then(|l| l.get("livox_ports"));
    let channels = [
        ("command", "cmd_data_port"),
        ("status", "push_msg_port"),
        ("points", "point_data_port"),
        ("imu", "imu_data_port"),
        ("log", "log_data_port"),
    ];
    let mut dev_ports = serde_json::Map::new();
    let mut host_ports = serde_json::Map::new();
    let dev_defaults = sdk.get("device_ports");
    let host_defaults = sdk.get("host_ports");
    for (ch, target) in channels {
        let dev_val = ports
            .and_then(|p| p.get(target).and_then(Value::as_i64))
            .unwrap_or(get_i64(dev_defaults, ch, None)?);
        let host_key = format!("{target}_host");
        let host_val = ports
            .and_then(|p| p.get(&host_key).and_then(Value::as_i64))
            .unwrap_or(get_i64(host_defaults, ch, None)?);
        dev_ports.insert(target.into(), json!(dev_val));
        host_ports.insert(target.into(), json!(host_val));
    }

    let multicast_ip = get_str(
        robot_lidar,
        "livox_multicast_ip",
        get_str(Some(sdk), "multicast_ip", "224.1.1.5"),
    );
    let bind_lidar_ip = get_bool(
        robot_lidar,
        "livox_bind_lidar_ip",
        get_bool(Some(sdk), "bind_lidar_ip", false),
    );
    let mut host_info = serde_json::Map::new();
    host_info.insert("host_ip".into(), json!(host_ip));
    host_info.insert("multicast_ip".into(), json!(multicast_ip));
    host_info.extend(host_ports);
    if bind_lidar_ip {
        host_info.insert("lidar_ip".into(), json!([lidar_ip]));
    }

    let pcl_data_type = get_i64(
        robot_lidar,
        "livox_pcl_data_type",
        Some(get_i64(Some(sdk), "pcl_data_type", None)?),
    )?;
    let pattern_mode = get_i64(
        robot_lidar,
        "livox_pattern_mode",
        Some(get_i64(Some(sdk), "pattern_mode", None)?),
    )?;
    let mid360_json = json!({
        "lidar_summary_info": {"lidar_type": 8},
        "MID360": {
            "lidar_net_info": dev_ports,
            "host_net_info": [host_info],
        },
        "lidar_configs": [{
            "ip": lidar_ip,
            "pcl_data_type": pcl_data_type,
            "pattern_mode": pattern_mode,
            "extrinsic_parameter": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "x": 0, "y": 0, "z": 0},
        }]
    });

    env.insert("LINGTU_LIVOX_LIDAR_FRAME".into(), "lidar_link".into());
    env.insert("LINGTU_LIVOX_IMU_FRAME".into(), "imu_link".into());
    env.insert("LINGTU_LIVOX_SCAN_HZ".into(), fmt_num(get_f64(Some(lidar_set), "scan_hz", None)?));
    env.insert("LINGTU_LIVOX_IMU_HZ".into(), fmt_num(get_f64(Some(lidar_set), "imu_hz", None)?));
    env.insert("LINGTU_LIVOX_LIDAR_IP".into(), lidar_ip.into());
    env.insert("LINGTU_LIVOX_HOST_IP".into(), host_ip.into());
    env.insert("LINGTU_LIVOX_NET_IFACE".into(), net_iface.into());
    env.insert("LINGTU_LIVOX_CONFIG_JSON".into(), serde_json::to_string(&mid360_json)?);
    Ok(())
}

fn add_slam_env(repo: &Path, robot_dir: &Path, env: &mut BTreeMap<String, String>) -> Result<()> {
    let model_path = robot_dir.join("model.yaml");
    let model = read_yaml(&model_path)?;
    let rel_cfg = model
        .get("sensors")
        .and_then(|s| s.get("mid360"))
        .and_then(|m| m.get("ltlio_config"))
        .and_then(Value::as_str)
        .with_context(|| format!("missing sensors.mid360.ltlio_config in {}", model_path.display()))?;
    let slam_cfg = robot_dir.join(rel_cfg);
    ensure!(slam_cfg.is_file(), "SLAM config not found: {}", slam_cfg.display());
    env.insert("LINGTU_SLAM_CONFIG".into(), repo_rel_posix(repo, &slam_cfg));

    let slam_yaml = read_yaml(&repo.join("config/system/settings/slam.yaml"))?;
    let rt = slam_yaml
        .get("slam")
        .and_then(|s| s.get("runtime"))
        .context("slam.yaml missing slam.runtime")?;
    for (field, key) in SLAM_RUNTIME_FIELDS {
        let val = rt.get(*field).with_context(|| format!("missing slam.runtime.{field}"))?;
        env.insert((*key).into(), scalar_text(val)?);
    }
    Ok(())
}

fn add_maps_env(
    repo: &Path,
    cyl_radius: f64,
    clear_below: f64,
    clear_above: f64,
    env: &mut BTreeMap<String, String>,
) -> Result<()> {
    let doc = read_yaml(&repo.join("config/system/settings/maps.yaml"))?;
    let maps = doc.get("maps").context("maps.yaml missing maps")?;
    for (group, field, key) in MAPS_FIELDS {
        let val = maps
            .get(*group)
            .and_then(|g| g.get(*field))
            .with_context(|| format!("maps.yaml missing {group}.{field}"))?;
        env.insert((*key).into(), scalar_text(val)?);
    }
    env.insert("LINGTU_MAPD_EAGER_LAYERS".into(), "0".into());
    // Leave LINGTU_EXPLORE_ROUTE unset at persistent boot so online mode switches reconfigure route.
    // Expanding obstacles into body-centre coordinates reverses vertical clearances.
    env.insert("LINGTU_MAPD_INFLATION_RADIUS_M".into(), fmt_num(cyl_radius));
    env.insert("LINGTU_MAPD_INFLATION_Z_UP_M".into(), fmt_num(clear_below));
    env.insert("LINGTU_MAPD_INFLATION_Z_DOWN_M".into(), fmt_num(clear_above));
    Ok(())
}

fn add_explore_env(repo: &Path, env: &mut BTreeMap<String, String>) -> Result<()> {
    let doc = read_yaml(&repo.join("config/system/settings/explore.yaml"))?;
    let explore = doc
        .get("explore")
        .and_then(Value::as_mapping)
        .context("explore.yaml missing explore mapping")?;
    for (k, v) in explore {
        let name = k.as_str().context("explore key must be string")?;
        let text = match v {
            Value::Number(n) if n.as_i64().is_none() && n.as_u64().is_none() => {
                let f = n
                    .as_f64()
                    .filter(|f| f.is_finite())
                    .with_context(|| format!("non-finite explore.{name}"))?;
                fmt_float(f)
            }
            _ => scalar_text(v)?,
        };
        env.insert(format!("LINGTU_EXPLORE_{}", name.to_ascii_uppercase()), text);
    }
    explore
        .get("replan_period_s")
        .and_then(Value::as_f64)
        .filter(|f| f.is_finite())
        .context("explore.yaml missing finite explore.replan_period_s")?;

    let find_param = |key: &str| -> Option<&Value> {
        for section in [
            doc.get("parameters"),
            doc.get("standalone").and_then(|s| s.get("parameters")),
        ] {
            let Some(m) = section else { continue };
            if let Some(v) = m.get(key) {
                return Some(v);
            }
            if let Some((group, field)) = key.split_once('.') {
                if let Some(v) = m.get(group).and_then(|g| g.get(field)) {
                    return Some(v);
                }
            }
        }
        None
    };

    let mut risk_stop = None;
    let mut risk_resume = None;
    for &(field, env_key, min, max) in EXPLORE_PARAM_FLOATS {
        let v = find_param(field)
            .and_then(Value::as_f64)
            .filter(|n| n.is_finite())
            .with_context(|| format!("explore.yaml missing finite parameter '{field}'"))?;
        ensure!((min..=max).contains(&v), "explore.yaml {field}={v} outside [{min}, {max}]");
        if field == "risk.stop_threshold" {
            risk_stop = Some(v);
        } else if field == "risk.resume_threshold" {
            risk_resume = Some(v);
        }
        env.insert(env_key.into(), fmt_float(v));
    }
    if let (Some(stop), Some(resume)) = (risk_stop, risk_resume) {
        ensure!(
            resume <= stop,
            "explore.yaml risk.resume_threshold ({resume}) exceeds risk.stop_threshold ({stop})"
        );
    }
    for &(field, env_key, min, max) in EXPLORE_PARAM_INTS {
        let v = find_param(field)
            .and_then(Value::as_i64)
            .with_context(|| format!("explore.yaml missing integer parameter '{field}'"))?;
        ensure!((min..=max).contains(&v), "explore.yaml {field}={v} outside [{min}, {max}]");
        env.insert(env_key.into(), v.to_string());
    }
    Ok(())
}

fn add_nav_env(repo: &Path, robot_yaml: &Value, env: &mut BTreeMap<String, String>) -> Result<(f64, f64, f64)> {
    let settings_dir = repo.join("config/system/settings");
    let mut flat = BTreeMap::<String, Value>::new();
    let mut octo = BTreeMap::<String, Value>::new();
    let mut follower = BTreeMap::<String, Value>::new();
    let mut teleop = BTreeMap::<String, Value>::new();
    let mut recovery = BTreeMap::<String, Value>::new();

    let merge_nav = |src: &Value,
                     flat: &mut BTreeMap<String, Value>,
                     octo: &mut BTreeMap<String, Value>,
                     follower: &mut BTreeMap<String, Value>,
                     teleop: &mut BTreeMap<String, Value>,
                     recovery: &mut BTreeMap<String, Value>| {
        if let Some(m) = src.as_mapping() {
            for (k, v) in m {
                let Some(ks) = k.as_str() else { continue };
                match (ks, v) {
                    ("global", Value::Mapping(sub)) => insert_yaml_map(octo, sub),
                    ("follower", Value::Mapping(sub)) => insert_yaml_map(follower, sub),
                    ("teleop", Value::Mapping(sub)) => insert_yaml_map(teleop, sub),
                    ("recovery", Value::Mapping(sub)) => insert_yaml_map(recovery, sub),
                    _ => {
                        flat.insert(ks.to_owned(), v.clone());
                    }
                }
            }
        }
    };

    for name in NAV_SETTINGS_FILES {
        let doc = read_yaml(&settings_dir.join(format!("{name}.yaml")))?;
        if let Some(nav) = doc.get("native_nav") {
            merge_nav(nav, &mut flat, &mut octo, &mut follower, &mut teleop, &mut recovery);
        }
    }
    let nav_prod = read_yaml(&repo.join("config/system/products/nav.yaml"))?;
    if let Some(nav) = nav_prod.get("native_nav") {
        merge_nav(nav, &mut flat, &mut octo, &mut follower, &mut teleop, &mut recovery);
    }

    let geom = map_at(robot_yaml, "geometry");
    let lidar = map_at(robot_yaml, "lidar");
    let speed = map_at(robot_yaml, "speed");
    let max_linear = get_f64(speed, "max_linear", None)?;
    let max_angular = get_f64(speed, "max_angular", None)?;
    let max_planar = max_linear.hypot(max_linear);

    let len_m = get_f64(geom, "vehicle_length", Some(1.0))?;
    let wid_m = get_f64(geom, "vehicle_width", Some(0.6))?;
    let h_m = get_f64(geom, "vehicle_height", Some(0.5))?;
    let cyl_r = get_f64(geom, "collision_cylinder_radius", Some((0.25 * len_m).hypot(0.5 * wid_m)))?;
    let cyl_off = get_f64(geom, "collision_cylinder_offset", Some(0.25 * len_m))?;
    let clear_below = get_f64(geom, "collision_clearance_below", Some(0.5 * h_m))?;
    let clear_above = get_f64(geom, "collision_clearance_above", Some(0.5 * h_m))?;
    let hard_margin = get_f64(geom, "collision_hard_margin", Some(0.08))?;
    let sx = get_f64(lidar, "offset_x", Some(0.0))?;
    let sy = get_f64(lidar, "offset_y", Some(0.0))?;
    let sz = get_f64(lidar, "offset_z", Some(0.0))?;
    let sroll = get_f64(lidar, "roll", Some(0.0))?;
    let spitch = get_f64(lidar, "pitch", Some(0.0))?;
    let syaw = get_f64(lidar, "yaw", Some(0.0))?;

    if let Some(v) = geom.and_then(|g| g.get("support_height")) {
        octo.insert("support_height_m".into(), v.clone());
    }
    if let Some(v) = geom.and_then(|g| g.get("support_height_tolerance")) {
        octo.insert("support_height_tolerance_m".into(), v.clone());
    }

    let val_num = |m: &BTreeMap<String, Value>, k: &str| -> Result<f64> {
        m.get(k)
            .and_then(Value::as_f64)
            .filter(|n| n.is_finite())
            .with_context(|| format!("missing finite nav setting '{k}'"))
    };

    let teleop_speed = val_num(&teleop, "max_speed_mps")?.min(max_linear);
    let teleop_yaw = val_num(&teleop, "max_yaw_rate_rad_s")?.min(max_angular);
    let pf_speed = flat
        .get("path_follower_max_speed_mps")
        .or_else(|| follower.get("max_speed_mps"))
        .and_then(Value::as_f64)
        .context("missing path_follower_max_speed_mps")?
        .min(max_planar);
    let pf_min_speed = val_num(&follower, "min_speed_mps")?.min(pf_speed);
    let pf_yaw = val_num(&follower, "max_yaw_rate_rad_s")?.min(max_angular);
    let pf_accel = val_num(&follower, "max_accel_mps2")?;
    let pf_yaw_accel = val_num(&follower, "max_yaw_accel_rad_s2")?;
    let decel = val_num(&flat, "braking_deceleration_mps2")?;
    let rec_speed = val_num(&recovery, "translation_speed_mps")?.min(max_planar);
    let goal_reached = val_num(&flat, "goal_reached_m")?;
    // Persistent online stacks switch across teleop/teleop_avoid/map/nav without restarting navd;
    // navd only engages the velocity smoother on unassisted teleop and operator takeover.
    let smoothing = true;

    env.insert(
        "NAV_GLOBAL_PLANNER".into(),
        octo.get("planner")
            .and_then(Value::as_str)
            .unwrap_or("octoplanner3d")
            .into(),
    );
    env.insert("LINGTU_NAV_LOCAL_PLANNER_BACKEND".into(), "scan".into());
    env.insert("LINGTU_NAV_LOCAL_PLANNERS".into(), "scan".into());
    env.insert("LINGTU_NAV_CONTROL_MODE".into(), "teleop_avoid".into());
    env.insert("LINGTU_NAV_PUBLISH_CMD_VEL".into(), scalar_text(flat.get("publish_cmd_vel").unwrap_or(&Value::Bool(true)))?);
    env.insert("LINGTU_NAV_CHECK_OBSTACLE".into(), "1".into());
    env.insert("LINGTU_NAV_ALLOW_TELEOP_TAKEOVER".into(), "1".into());
    env.insert("LINGTU_TELEOP_LOCAL_PLANNER".into(), "1".into());
    env.insert("LINGTU_PRODUCT".into(), "teleop_avoid".into());

    for (k, env_key) in NAV_TUNING_FIELDS {
        let src = flat.get(*k).or_else(|| teleop.get(k.strip_prefix("teleop_").unwrap_or("")));
        if let Some(v) = src {
            env.insert((*env_key).into(), scalar_text(v)?);
        }
    }
    for (k, env_key) in OCTO_FIELDS {
        if let Some(v) = octo.get(*k) {
            env.insert((*env_key).into(), scalar_text(v)?);
        }
    }
    let robot_step_height = match geom.and_then(|g| g.get("max_step_height")) {
        Some(v) if !v.is_null() => {
            let parsed = v
                .as_f64()
                .filter(|n| n.is_finite())
                .context("expected finite number for 'max_step_height'")?;
            ensure!(parsed > 0.0, "geometry.max_step_height must be positive");
            Some(parsed)
        }
        _ => None,
    };
    if let Some(step) = robot_step_height {
        env.insert("LINGTU_NAV_MAX_STEP_HEIGHT_M".into(), fmt_num(step));
        let octo_step_missing = octo
            .get("max_step_height_m")
            .and_then(Value::as_f64)
            .is_none_or(|n| !n.is_finite() || n <= 0.0);
        if octo_step_missing {
            env.insert("LINGTU_NAV_OCTO_MAX_STEP_HEIGHT_M".into(), fmt_num(step));
        }
    } else if let Some(v) = octo.get("max_step_height_m") {
        env.insert("LINGTU_NAV_MAX_STEP_HEIGHT_M".into(), scalar_text(v)?);
    }

    let goal_height_tol = flat
        .get("goal_height_tolerance_m")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(goal_reached);
    let pairs: &[(&str, String)] = &[
        ("LINGTU_NAV_DDS_TICK_HZ", fmt_num(val_num(&flat, "tick_hz")?)),
        ("LINGTU_NAV_GOAL_REACHED_M", fmt_num(goal_reached)),
        ("LINGTU_NAV_GOAL_HEIGHT_TOLERANCE_M", fmt_num(goal_height_tol)),
        ("LINGTU_NAV_SMOOTHER_ENABLED", if smoothing { "1" } else { "0" }.into()),
        ("LINGTU_NAV_SMOOTHER_X_DECEL_MPS2", fmt_num(decel)),
        ("LINGTU_NAV_SMOOTHER_Y_DECEL_MPS2", fmt_num(decel)),
        ("LINGTU_NAV_SMOOTHER_YAW_DECEL_RADPS2", fmt_num(pf_yaw_accel)),
        ("LINGTU_NAV_PATH_FOLLOWER_MAX_ACCEL_MPS2", fmt_num(pf_accel)),
        ("LINGTU_NAV_PATH_FOLLOWER_MAX_SPEED_MPS", fmt_num(pf_speed)),
        ("LINGTU_NAV_PATH_FOLLOWER_MIN_SPEED_MPS", fmt_num(pf_min_speed)),
        ("LINGTU_NAV_PATH_FOLLOWER_MAX_YAW_RATE_RAD_S", fmt_num(pf_yaw)),
        ("LINGTU_NAV_PATH_FOLLOWER_MAX_YAW_ACCEL_RAD_S2", fmt_num(pf_yaw_accel)),
        ("LINGTU_NAV_PATH_FOLLOWER_HEADING_ALIGN_ENTER_RAD", fmt_num(val_num(&follower, "align_enter_rad")?)),
        ("LINGTU_NAV_PATH_FOLLOWER_HEADING_ALIGN_EXIT_RAD", fmt_num(val_num(&follower, "align_exit_rad")?)),
        ("LINGTU_NAV_RECOVERY_TRANSLATION_SPEED_MPS", fmt_num(rec_speed)),
        ("LINGTU_TELEOP_MAX_SPEED_MPS", fmt_num(teleop_speed)),
        ("LINGTU_TELEOP_MAX_YAW_RATE", fmt_num(teleop_yaw)),
        ("LINGTU_TELEOP_OBSTACLE_MARGIN_M", fmt_num(hard_margin)),
        ("LINGTU_NAV_VEHICLE_LENGTH_M", fmt_num(len_m)),
        ("LINGTU_NAV_VEHICLE_WIDTH_M", fmt_num(wid_m)),
        ("LINGTU_NAV_COLLISION_CYLINDER_RADIUS_M", fmt_num(cyl_r)),
        ("LINGTU_NAV_COLLISION_CYLINDER_OFFSET_M", fmt_num(cyl_off)),
        ("LINGTU_NAV_COLLISION_CLEARANCE_BELOW_M", fmt_num(clear_below)),
        ("LINGTU_NAV_COLLISION_CLEARANCE_ABOVE_M", fmt_num(clear_above)),
        ("LINGTU_NAV_SENSOR_OFFSET_X_M", fmt_num(sx)),
        ("LINGTU_NAV_SENSOR_OFFSET_Y_M", fmt_num(sy)),
        ("LINGTU_NAV_SENSOR_OFFSET_Z_M", fmt_num(sz)),
        ("LINGTU_NAV_SENSOR_ROLL_RAD", fmt_num(sroll)),
        ("LINGTU_NAV_SENSOR_PITCH_RAD", fmt_num(spitch)),
        ("LINGTU_NAV_SENSOR_YAW_RAD", fmt_num(syaw)),
    ];
    for (k, v) in pairs {
        env.insert((*k).into(), v.clone());
    }
    for &(field, env_key) in ALL_TERRAIN_GEOM_FIELDS {
        if let Some(v) = geom.and_then(|g| g.get(field)).filter(|v| !v.is_null()) {
            let parsed = v
                .as_f64()
                .filter(|n| n.is_finite())
                .with_context(|| format!("expected finite number for '{field}'"))?;
            ensure!(parsed > 0.0, "geometry.{field} must be positive");
            if field == "max_climb_pitch_rad" {
                ensure!(
                    parsed < std::f64::consts::FRAC_PI_2,
                    "geometry.max_climb_pitch_rad must be in (0, pi/2)"
                );
            }
            env.insert(env_key.into(), fmt_num(parsed));
        }
    }
    if let Some(rcam) = map_at(robot_yaml, "camera") {
        let px = get_f64(Some(rcam), "position_x", Some(0.15))?;
        let py = get_f64(Some(rcam), "position_y", Some(0.0))?;
        let pz = get_f64(Some(rcam), "position_z", Some(0.0))?;
        let rr = get_f64(Some(rcam), "roll", Some(0.0))?;
        let rp = get_f64(Some(rcam), "pitch", Some(0.0))?;
        let ry = get_f64(Some(rcam), "yaw", Some(0.0))?;
        if [px, py, pz, rr, rp, ry].iter().any(|v| v.abs() > 1e-6) {
            env.insert(
                "LINGTU_NAV_CAMERA_TO_BODY".into(),
                format!("{px:.6},{py:.6},{pz:.6},{rr:.6},{rp:.6},{ry:.6}"),
            );
        }
        env.insert("LINGTU_NAV_DEPTH_SCALE".into(), fmt_num(get_f64(Some(rcam), "depth_scale", Some(0.001))?));
    }
    if let Some(spec_min) = lidar.and_then(|l| l.get("glass_spec_intensity_min")).and_then(Value::as_f64) {
        if spec_min.is_finite() && spec_min >= 0.0 {
            env.insert("LINGTU_NAV_GLASS_SPEC_INTENSITY_MIN".into(), fmt_num(spec_min));
        }
    }
    Ok((cyl_r, clear_below, clear_above))
}

fn add_camera_env(
    repo: &Path,
    robot_yaml: &Value,
    include_video: bool,
    env: &mut BTreeMap<String, String>,
) -> Result<()> {
    let settings = read_yaml(&repo.join("config/system/settings/camera.yaml"))?;
    let cam_set = settings.get("camera").context("camera.yaml missing camera")?;
    let cap = cam_set.get("capture").context("camera.yaml missing capture")?;
    let orbbec = cam_set.get("orbbec").context("camera.yaml missing orbbec")?;
    let shm = cam_set.get("shm").context("camera.yaml missing shm")?;
    let video = cam_set.get("video").context("camera.yaml missing video")?;
    let rcam = map_at(robot_yaml, "camera");

    let driver = match get_str(rcam, "capture_driver", "") {
        "" => "orbbec_native",
        d => d,
    };
    ensure!(matches!(driver, "orbbec_native" | "realsense_native"), "unsupported camera.capture_driver '{driver}'");
    let serial = get_str(rcam, "serial_number", "");
    let serial_key = if driver == "realsense_native" {
        "LINGTU_REALSENSE_SERIAL_NUMBER"
    } else {
        "LINGTU_ORBBEC_SERIAL_NUMBER"
    };
    env.insert("LINGTU_CAMERA_DRIVER".into(), driver.into());
    env.insert(serial_key.into(), serial.into());

    let cap_int = |field: &str, rkey: &str| -> Result<i64> {
        let ovr = rcam.and_then(|m| m.get(rkey)).and_then(Value::as_i64);
        Ok(ovr.unwrap_or(get_i64(Some(cap), field, None)?))
    };
    let cw = cap_int("color_width", "capture_color_width")?;
    let ch = cap_int("color_height", "capture_color_height")?;
    let cfps = cap_int("color_fps", "capture_color_fps")?;
    let dw = cap_int("depth_width", "capture_depth_width")?;
    let dh = cap_int("depth_height", "capture_depth_height")?;
    let dfps = cap_int("depth_fps", "capture_depth_fps")?;

    env.insert("LINGTU_CAMERA_COLOR_WIDTH".into(), cw.to_string());
    env.insert("LINGTU_CAMERA_COLOR_HEIGHT".into(), ch.to_string());
    env.insert("LINGTU_CAMERA_COLOR_FPS".into(), cfps.to_string());
    env.insert("LINGTU_CAMERA_DEPTH_WIDTH".into(), dw.to_string());
    env.insert("LINGTU_CAMERA_DEPTH_HEIGHT".into(), dh.to_string());
    env.insert("LINGTU_CAMERA_DEPTH_FPS".into(), dfps.to_string());
    env.insert("LINGTU_CAMERA_CAPTURE_TIMEOUT_MS".into(), get_i64(Some(cap), "timeout_ms", None)?.to_string());
    env.insert("LINGTU_CAMERA_STARTUP_FRAME_TIMEOUT_MS".into(), get_i64(Some(cap), "startup_timeout_ms", None)?.to_string());
    env.insert("LINGTU_CAMERA_CAPTURE_STALE_TIMEOUT_MS".into(), get_i64(Some(cap), "stale_timeout_ms", None)?.to_string());
    env.insert("LINGTU_CAMERA_FRAME_ID".into(), "camera_link".into());
    env.insert("LINGTU_CAMERA_STATUS_FILE".into(), "/dev/shm/lingtu/camera_status.json".into());

    let min_slot = get_i64(Some(shm), "min_slot_bytes", None)?;
    let capacity = min_slot.max(cw * ch * 3).max(dw * dh * 2);
    ensure!(capacity <= 128 * 1024 * 1024, "camera shm slot capacity exceeds 128 MiB");
    env.insert("LINGTU_CAMERA_SHM_SLOT_CAPACITY_BYTES".into(), capacity.to_string());
    env.insert("LINGTU_ORBBEC_CONNECT_TIMEOUT_MS".into(), get_i64(Some(orbbec), "connect_timeout_ms", None)?.to_string());
    env.insert("LINGTU_ORBBEC_PRODUCT_ID".into(), get_str(Some(orbbec), "product_id", "0").into());
    env.insert("LINGTU_ORBBEC_DEVICE_INDEX".into(), get_i64(Some(orbbec), "device_index", None)?.to_string());
    env.insert("LINGTU_ORBBEC_SDK_CONFIG".into(), get_str(Some(orbbec), "sdk_config", "").into());
    env.insert("LINGTU_ORBBEC_ENABLE_FRAME_SYNC".into(), if get_bool(Some(orbbec), "frame_sync", false) { "1" } else { "0" }.into());
    env.insert("LINGTU_CAMERA_PUBLISH_IMAGE_DDS".into(), if get_bool(Some(shm), "publish_image_dds", false) { "1" } else { "0" }.into());
    env.insert("LINGTU_CAMERA_COLOR_SHM".into(), get_str(Some(shm), "color", "").into());
    env.insert("LINGTU_CAMERA_DEPTH_SHM".into(), get_str(Some(shm), "depth", "").into());
    env.insert("LINGTU_CAMERA_INFO_SHM".into(), get_str(Some(shm), "info", "").into());
    env.insert("LINGTU_CAMERA_SHM_SLOT_COUNT".into(), get_i64(Some(shm), "slots", None)?.to_string());
    env.insert("LINGTU_CAMERA_OUTPUT_FORMAT".into(), get_str(Some(shm), "output_format", "native").into());

    let rotate = get_i64(rcam, "rotate", Some(0))?;
    let upright = get_bool(Some(shm), "upright", false);
    let eff_rot = if upright { 0 } else { rotate };
    env.insert("LINGTU_CAMERA_ROTATE".into(), rotate.to_string());
    env.insert("LINGTU_CAMERA_UPRIGHT".into(), if upright { "1" } else { "0" }.into());
    env.insert("LINGTU_CAMERA_PRE_ROTATED".into(), if upright { "1" } else { "0" }.into());
    env.insert("LINGTU_WEBRTC_ROTATION".into(), eff_rot.to_string());

    if include_video {
        let fps = rcam
            .and_then(|m| m.get("video_fps"))
            .and_then(Value::as_i64)
            .unwrap_or(get_i64(Some(video), "fps", None)?);
        let listen = get_str(Some(video), "listen", "");
        env.insert("LINGTU_VIDEO_FPS".into(), fps.to_string());
        for (field, key) in [
            ("min_bitrate", "LINGTU_VIDEO_MIN_BITRATE"),
            ("start_bitrate", "LINGTU_VIDEO_START_BITRATE"),
            ("max_bitrate", "LINGTU_VIDEO_MAX_BITRATE"),
            ("max_age_ms", "LINGTU_VIDEO_MAX_AGE_MS"),
            ("idle_timeout_ms", "LINGTU_VIDEO_IDLE_TIMEOUT_MS"),
            ("metrics_interval_ms", "LINGTU_VIDEO_METRICS_INTERVAL_MS"),
        ] {
            env.insert(key.into(), get_i64(Some(video), field, None)?.to_string());
        }
        env.insert("LINGTU_VIDEO_LISTEN".into(), listen.into());
        env.insert("LINGTU_VIDEO_METRICS_FILE".into(), get_str(Some(video), "metrics_file", "/dev/null").into());
        env.insert("LINGTU_VIDEO_STUN_SERVER".into(), get_str(Some(video), "stun_server", "").into());
        env.insert("LINGTU_VIDEO_COLOR_SHM".into(), env["LINGTU_CAMERA_COLOR_SHM"].clone());
        env.insert("LINGTU_VIDEO_STATUS_FILE".into(), "/dev/shm/lingtu/video_status.json".into());
        env.insert("LINGTU_WEBRTC_URL".into(), format!("{}/whep/endpoint", listen.trim_end_matches('/')));
        env.insert("LINGTU_VIDEO_ROTATE".into(), eff_rot.to_string());
        let enc = get_str(rcam, "video_encoder", "");
        if !enc.is_empty() {
            env.insert("LINGTU_VIDEO_ENCODER".into(), enc.into());
        }
    }
    Ok(())
}

fn trav_hard_slope_deg(robot_yaml: &Value) -> String {
    let max_pitch = map_at(robot_yaml, "geometry")
        .and_then(|g| g.get("max_climb_pitch_rad"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0);
    match max_pitch {
        Some(rad) => ((rad.to_degrees() + 8.0).clamp(25.0, 45.0).round() as i32).to_string(),
        None => "45".to_owned(),
    }
}

/// Compile the field boot `RunPlan` (`teleop_avoid`) and native session environment.
pub fn compile_profile(
    repo: &Path,
    robot: &str,
    profile: &str,
) -> Result<(JsonValue, BTreeMap<String, String>)> {
    let (canon_robot, cfg_path) = super::robot::find_robot_yaml(repo, robot)?;
    let robot_dir = cfg_path.parent().context("robot.yaml has no parent directory")?;
    let robot_yaml = read_yaml(&cfg_path)?;
    let (roles, processes) = resolve_profile_roles(repo, profile)?;

    let plan = json!({
        "identity": {
            "schema": "lingtu.run_plan.v11",
            "env": "real",
            "product": "teleop_avoid",
            "product_variant": profile,
            "robot": canon_robot,
        },
        "launch": {"controller": "systemd"},
        "processes": processes,
    });

    let mut env = BTreeMap::new();
    for (k, v) in [
        ("LINGTU_ENV", "real"),
        ("LINGTU_ROBOT", canon_robot.as_str()),
        ("LINGTU_PROFILE", profile),
        ("LINGTU_PRODUCT", "teleop_avoid"),
        ("LINGTU_MODE", "teleop_avoid"),
        ("LINGTU_ENDPOINT_TRANSPORT", "dds"),
        ("LINGTU_ENDPOINT_CONTRACT", "field_dds_v1"),
        ("LINGTU_COMMAND_OUTPUT_MODE", "endpoint_only"),
        ("LINGTU_HARDWARE_CONTROL_BOUNDARY", "driver"),
        ("LINGTU_SLAM_MODE", "odometry"),
        ("LINGTU_SLAM_MAP", ""),
        ("OCTOPLANNER_MAP_PATH", ""),
        ("EXPLORE_OCCUPANCY_PATH", ""),
        ("LINGTU_WEBRTC_URL", ""),
        ("OMP_NUM_THREADS", "1"),
        ("OPENBLAS_NUM_THREADS", "1"),
        ("MKL_NUM_THREADS", "1"),
        ("LINGTU_SLAM_THREADS", "3"),
        ("LINGTU_NAV_THREADS", "3"),
        ("LINGTU_MLS_THREADS", "2"),
        ("LINGTU_MAP_THREADS", "2"),
        ("LINGTU_GATEWAY_THREADS", "1"),
        ("LINGTU_GATEWAY_WORKER_THREADS", "2"),
    ] {
        env.insert(k.into(), v.into());
    }
    env.insert("LINGTU_CONFIG_PATH".into(), repo_rel_posix(repo, &cfg_path));

    add_driver_env(&robot_yaml, &mut env)?;
    let (cyl_r, clear_below, clear_above) = add_nav_env(repo, &robot_yaml, &mut env)?;
    add_lidar_env(repo, &robot_yaml, &mut env)?;
    add_slam_env(repo, robot_dir, &mut env)?;
    add_maps_env(repo, cyl_r, clear_below, clear_above, &mut env)?;
    add_explore_env(repo, &mut env)?;
    if roles.iter().any(|r| r == "traversability") {
        env.insert(
            "LINGTU_TRAVERSABILITY_TERRAIN_HARD_SLOPE_DEG".into(),
            trav_hard_slope_deg(&robot_yaml),
        );
    }
    let has_camera = roles.iter().any(|r| r == "camera");
    env.insert(
        "LINGTU_NAV_GLASS_DEPTH_ENABLED".into(),
        if has_camera { "1" } else { "0" }.into(),
    );
    for key in [
        "LINGTU_GLASS_DEPTH_MODEL",
        "LINGTU_GLASS_MASK_MODEL",
        "LINGTU_GLASS_MASK_CLASS_IDS",
        "LINGTU_GLASS_DEPTH_MAX_SIDE",
        "LINGTU_GLASS_RECON_MIN_INTERVAL_S",
        "LINGTU_GLASS_OBSERVATION_ZENOH",
        "LINGTU_TRT_CACHE_DIR",
        "LINGTU_PERCEPTION_DETECTOR",
    ] {
        if let Ok(val) = std::env::var(key) {
            let trimmed = val.trim();
            if !trimmed.is_empty() {
                env.insert(key.into(), trimmed.into());
            }
        }
    }
    if has_camera {
        let include_video = roles.iter().any(|r| r == "video");
        add_camera_env(repo, &robot_yaml, include_video, &mut env)?;
    }

    Ok((plan, env))
}

/// Dispatch `lingtu prepare-profile <robot> <profile> [--directory DIR] [--repo PATH]`.
pub fn run_prepare_profile(args: &[String]) -> Result<()> {
    let mut pos = Vec::new();
    let mut dir = PathBuf::from("/etc/lingtu/plans");
    let mut repo = super::args::default_repo_root();
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--directory" => dir = PathBuf::from(it.next().context("--directory requires path")?),
            "--repo" => repo = PathBuf::from(it.next().context("--repo requires path")?),
            s if s.starts_with('-') => bail!("unknown prepare-profile option: {s}"),
            _ => pos.push(arg.as_str()),
        }
    }
    ensure!(pos.len() == 2, "usage: lingtu prepare-profile <robot> <profile> [--directory DIR] [--repo PATH]");
    let (plan, environment) = compile_profile(&repo, pos[0], pos[1])?;
    let canon_robot = plan["identity"]["robot"].as_str().unwrap_or(pos[0]);
    let target_dir = dir.join(canon_robot).join(pos[1]);
    fs::create_dir_all(&target_dir)?;
    let path = target_dir.join("profile.json");
    let tmp = target_dir.join(".environment.tmp");
    fs::write(&tmp, serde_json::to_vec(&json!({"plan": plan, "environment": environment}))?)?;
    fs::rename(&tmp, &path)?;
    println!("{}", path.display());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn repo() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../..")
    }

    #[test]
    fn compiles_go2_camera_and_thunder_semantic_profiles() {
        let (plan_g, env_g) = compile_profile(&repo(), "go2", "camera").expect("compile go2 camera");
        assert_eq!(plan_g["identity"]["schema"], "lingtu.run_plan.v11");
        assert_eq!(plan_g["identity"]["robot"], "unitree/go2");
        assert_eq!(plan_g["identity"]["product_variant"], "camera");
        assert_eq!(env_g["LINGTU_DRIVER_BACKEND"], "go2");
        assert_eq!(env_g["LINGTU_CAMERA_DRIVER"], "realsense_native");
        assert_eq!(env_g["LINGTU_REALSENSE_SERIAL_NUMBER"], "419522073370");
        assert_eq!(env_g["LINGTU_SLAM_CONFIG"], "config/robots/unitree/go2/sensors/mid360_ltlio.yaml");
        assert_eq!(env_g["LINGTU_NAV_VEHICLE_WIDTH_M"], "0.31");
        assert_eq!(env_g["LINGTU_NAV_SENSOR_OFFSET_Z_M"], "0.20262");
        assert_eq!(env_g["LINGTU_MAPD_INFLATION_Z_UP_M"], "0.1");
        assert_eq!(env_g["LINGTU_MAPD_INFLATION_Z_DOWN_M"], "0.24");
        assert_eq!(env_g["LINGTU_WEBRTC_URL"], "http://127.0.0.1:9090/whep/endpoint");
        let livox: JsonValue = serde_json::from_str(&env_g["LINGTU_LIVOX_CONFIG_JSON"]).unwrap();
        assert_eq!(livox["lidar_configs"][0]["ip"], "192.168.123.20");
        assert_eq!(livox["MID360"]["host_net_info"][0]["host_ip"], "192.168.123.18");

        let (plan_t, env_t) = compile_profile(&repo(), "doso/thunder_v4", "standard").expect("compile thunder");
        assert_eq!(plan_t["identity"]["robot"], "doso/thunder_v4");
        assert_eq!(env_t["LINGTU_DRIVER_BACKEND"], "doso");
        assert_eq!(env_t["LINGTU_WEBRTC_URL"], "");
        assert!(!env_t.contains_key("LINGTU_CAMERA_DRIVER"));
        for key in [
            "LINGTU_DRIVER_TLS_CA_FILE",
            "LINGTU_DRIVER_TLS_CERT_FILE",
            "LINGTU_DRIVER_TLS_KEY_FILE",
            "LINGTU_DRIVER_TLS_SERVER_NAME",
        ] {
            assert!(!env_t.contains_key(key), "empty optional TLS key {key} must not be emitted");
            assert!(!env_g.contains_key(key), "empty optional TLS key {key} must not be emitted");
        }

        let (_, env_s) = compile_profile(&repo(), "doso/thunder_v4", "semantic").expect("compile thunder semantic");
        assert_eq!(env_s["LINGTU_CAMERA_DRIVER"], "orbbec_native");
        assert_eq!(env_s["LINGTU_VIDEO_FPS"], "30");
    }

    #[test]
    fn prepare_profile_writes_atomic_bundle() {
        let tmp = std::env::temp_dir().join(format!("lt_prof_{}", uuid::Uuid::new_v4()));
        run_prepare_profile(&[
            "unitree/go2".into(),
            "camera".into(),
            "--directory".into(),
            tmp.display().to_string(),
            "--repo".into(),
            repo().display().to_string(),
        ])
        .unwrap();
        let out = tmp.join("unitree/go2/camera/profile.json");
        assert!(out.is_file());
        let bundle: JsonValue = serde_json::from_slice(&fs::read(&out).unwrap()).unwrap();
        assert_eq!(bundle["plan"]["identity"]["robot"], "unitree/go2");
        assert_eq!(bundle["environment"]["NAV_GLOBAL_PLANNER"], "octoplanner3d");
        fs::remove_dir_all(tmp).unwrap();
    }

    // Verify explore.yaml segment, risk, map_input, and replan env parity with Python RunPlan.
    #[test]
    fn explore_env_matches_run_plan() {
        let (_, env) = compile_profile(&repo(), "go2", "standard").expect("compile go2 standard");
        assert_eq!(env["LINGTU_NAV_SEGMENT_MAX_DISTANCE_M"], "25.0");
        assert_eq!(env["LINGTU_NAV_SEGMENT_MAX_WAYPOINTS"], "128");
        assert_eq!(env["LINGTU_NAV_SEGMENT_RISK_STOP"], "75.0");
        assert_eq!(env["LINGTU_NAV_SEGMENT_RISK_RESUME"], "68.0");
        assert_eq!(env["LINGTU_NAV_SEGMENT_MAP_MAX_AGE_S"], "1.5");
        assert_eq!(env["LINGTU_EXPLORE_REPLAN_PERIOD_S"], "1.5");
        assert_eq!(env["LINGTU_EXPLORE_TICK_HZ"], "2.0");
        assert_eq!(env["LINGTU_EXPLORE_RETURN_HOME"], "1");
        assert_eq!(env["LINGTU_NAV_SMOOTHER_ENABLED"], "1");
        assert_eq!(env["LINGTU_NAV_LIVE_OBSTACLE_MIN_HITS"], "2");
        assert_eq!(env["LINGTU_NAV_OBSTACLE_VOXEL_SIZE_M"], "0.08");
        assert_eq!(env["LINGTU_NAV_GOAL_HEIGHT_TOLERANCE_M"], "0.75");
        assert_eq!(env["LINGTU_NAV_MAX_STEP_HEIGHT_M"], "0.23");
        assert_eq!(env["LINGTU_NAV_OCTO_MAX_STEP_HEIGHT_M"], "0.25");
        assert!(
            !env.contains_key("LINGTU_EXPLORE_ROUTE"),
            "persistent boot must not lock LINGTU_EXPLORE_ROUTE"
        );
    }

    // Verify Go2, Thunder V4, and minimal robot.yaml emit matching all-terrain geometry env vars.
    #[test]
    fn all_terrain_geom_env_parity() {
        let (_, env_g) = compile_profile(&repo(), "go2", "standard").expect("compile go2");
        assert_eq!(env_g["LINGTU_NAV_LOWER_BODY_HALF_LENGTH_M"], "0.38");
        assert_eq!(env_g["LINGTU_NAV_LOWER_BODY_HALF_WIDTH_M"], "0.17");
        assert_eq!(env_g["LINGTU_NAV_WHEELBASE_HALF_LENGTH_M"], "0.22");
        assert_eq!(env_g["LINGTU_NAV_TRACK_HALF_WIDTH_M"], "0.14");
        assert_eq!(env_g["LINGTU_NAV_MAX_CLIMB_PITCH_RAD"], "0.72");
        assert_eq!(env_g["LINGTU_NAV_MIN_TREAD_DEPTH_M"], "0.2");
        assert_eq!(env_g["LINGTU_NAV_MAX_STEP_HEIGHT_M"], "0.23");
        assert_eq!(env_g["LINGTU_NAV_OCTO_MAX_STEP_HEIGHT_M"], "0.25");

        let (_, env_t) =
            compile_profile(&repo(), "doso/thunder_v4", "standard").expect("compile thunder");
        assert_eq!(env_t["LINGTU_NAV_LOWER_BODY_HALF_LENGTH_M"], "0.5");
        assert_eq!(env_t["LINGTU_NAV_LOWER_BODY_HALF_WIDTH_M"], "0.31");
        assert_eq!(env_t["LINGTU_NAV_WHEELBASE_HALF_LENGTH_M"], "0.35");
        assert_eq!(env_t["LINGTU_NAV_TRACK_HALF_WIDTH_M"], "0.23");
        assert_eq!(env_t["LINGTU_NAV_MAX_CLIMB_PITCH_RAD"], "0.65");
        assert_eq!(env_t["LINGTU_NAV_MIN_TREAD_DEPTH_M"], "0.22");
        assert_eq!(env_t["LINGTU_NAV_MAX_STEP_HEIGHT_M"], "0.25");
        assert_eq!(env_t["LINGTU_NAV_OCTO_MAX_STEP_HEIGHT_M"], "0.25");

        let minimal: Value = serde_yaml::from_str(
            "geometry:\n  vehicle_length: 0.8\n  vehicle_width: 0.4\nspeed:\n  max_linear: 1.0\n  max_angular: 1.0\n",
        )
        .unwrap();
        let mut env_m = BTreeMap::new();
        add_nav_env(&repo(), &minimal, &mut env_m).expect("add_nav_env minimal");
        for &(_, key) in ALL_TERRAIN_GEOM_FIELDS {
            assert!(!env_m.contains_key(key), "optional {key} must be omitted when unset");
        }
        assert_eq!(env_m["LINGTU_NAV_MAX_STEP_HEIGHT_M"], "0.25");
        assert_eq!(env_m["LINGTU_NAV_OCTO_MAX_STEP_HEIGHT_M"], "0.25");
    }

    // Verify add_maps_env keeps mapd inflation/layers while leaving LINGTU_EXPLORE_ROUTE unset.
    #[test]
    fn maps_env_omits_explore_route() {
        let mut env = BTreeMap::new();
        add_maps_env(&repo(), 0.35, 0.2, 0.4, &mut env).expect("add_maps_env");
        assert!(!env.contains_key("LINGTU_EXPLORE_ROUTE"));
        assert_eq!(env["LINGTU_MAPD_EAGER_LAYERS"], "0");
        assert_eq!(env["LINGTU_MAPD_INFLATION_RADIUS_M"], "0.35");
        assert_eq!(env["LINGTU_MAP_SAVE_MAX_XY_M"], "30");
        assert_eq!(env["LINGTU_MAP_SAVE_Z_BELOW_M"], "4");
        assert_eq!(env["LINGTU_MAP_SAVE_Z_ABOVE_M"], "10");
    }

    // Verify Thunder V4 emits stairs profiles while Go2 stays data-driven (empty) and
    // traversability hard slope tracks max_climb_pitch_rad without hard-coding one model.
    #[test]
    fn stair_profiles_and_trav_slope_data_driven() {
        let (_, env_t) =
            compile_profile(&repo(), "doso/thunder_v4", "standard").expect("compile thunder");
        assert_eq!(env_t["LINGTU_DRIVER_STAIRS_UP_PROFILE"], "stairs");
        assert_eq!(env_t["LINGTU_DRIVER_STAIRS_DOWN_PROFILE"], "stairs");
        assert_eq!(env_t["LINGTU_TRAVERSABILITY_TERRAIN_HARD_SLOPE_DEG"], "45");

        let (_, env_g) =
            compile_profile(&repo(), "unitree/go2", "standard").expect("compile go2");
        assert_eq!(env_g["LINGTU_DRIVER_STAIRS_UP_PROFILE"], "");
        assert_eq!(env_g["LINGTU_DRIVER_STAIRS_DOWN_PROFILE"], "");
        assert_eq!(env_g["LINGTU_TRAVERSABILITY_TERRAIN_HARD_SLOPE_DEG"], "45");

        let flat_robot: Value = serde_yaml::from_str(
            "geometry:\n  max_climb_pitch_rad: 0.35\n",
        )
        .unwrap();
        assert_eq!(trav_hard_slope_deg(&flat_robot), "28");
        assert_eq!(trav_hard_slope_deg(&Value::Null), "45");
    }

    // Verify custom explore.yaml overrides plus hysteresis and missing-replan validation.
    #[test]
    fn explore_env_custom_yaml() {
        let tmp = std::env::temp_dir().join(format!("lt_exp_{}", uuid::Uuid::new_v4()));
        let cfg_dir = tmp.join("config/system/settings");
        fs::create_dir_all(&cfg_dir).unwrap();
        let path = cfg_dir.join("explore.yaml");

        fs::write(
            &path,
            "parameters:\n  segment:\n    max_distance_m: 8\n    max_waypoints: 64\n  risk.stop_threshold: 70.0\n  risk.resume_threshold: 60.0\n  map_input.max_age_s: 2.0\nexplore:\n  replan_period_s: 2.5\n",
        )
        .unwrap();
        let mut env = BTreeMap::new();
        add_explore_env(&tmp, &mut env).unwrap();
        assert_eq!(env["LINGTU_NAV_SEGMENT_MAX_DISTANCE_M"], "8.0");
        assert_eq!(env["LINGTU_NAV_SEGMENT_MAX_WAYPOINTS"], "64");
        assert_eq!(env["LINGTU_NAV_SEGMENT_RISK_STOP"], "70.0");
        assert_eq!(env["LINGTU_NAV_SEGMENT_RISK_RESUME"], "60.0");
        assert_eq!(env["LINGTU_NAV_SEGMENT_MAP_MAX_AGE_S"], "2.0");
        assert_eq!(env["LINGTU_EXPLORE_REPLAN_PERIOD_S"], "2.5");

        fs::write(
            &path,
            "parameters:\n  segment.max_distance_m: 12.0\n  segment.max_waypoints: 128\n  risk.stop_threshold: 60.0\n  risk.resume_threshold: 70.0\nstandalone:\n  parameters:\n    map_input.max_age_s: 1.5\nexplore:\n  replan_period_s: 1.5\n",
        )
        .unwrap();
        assert!(add_explore_env(&tmp, &mut BTreeMap::new()).is_err());

        fs::write(
            &path,
            "parameters:\n  segment.max_distance_m: 12.0\n  segment.max_waypoints: 128\n  risk.stop_threshold: 75.0\n  risk.resume_threshold: 68.0\nstandalone:\n  parameters:\n    map_input.max_age_s: 1.5\nexplore:\n  tick_hz: 2.0\n",
        )
        .unwrap();
        assert!(add_explore_env(&tmp, &mut BTreeMap::new()).is_err());

        fs::remove_dir_all(tmp).unwrap();
    }
}
