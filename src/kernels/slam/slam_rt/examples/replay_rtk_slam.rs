#![forbid(unsafe_code)]

//! End-to-end real-data replay harness for the ISPRS RTK-SLAM (`rtk-slam-mid360`) benchmark.
//!
//! Streams raw Livox Mid-360 per-point CSV (`lidar0_data.csv`), 200 Hz IMU (`imu0_data.csv`),
//! and 10 Hz Unicore UM980 RTK (`gps0_data_raw.csv` + `rtk.txt`) directly through LingTu's
//! production `LtlioBackend` + `GnssFusionEngine` + `lingtu_map_opt_core::pipeline::optimize_map`
//! and exports TUM trajectories in local ENU (`traj_online_imu.txt`, `traj_offline_imu.txt`,
//! `enu_origin.json`) for official scoring via `Willyzw/rtk-slam-eval`.

use std::env;
use std::fs::{self, File};
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::Instant;

use lingtu_map_opt_core::cloud_io::read_poses;
use lingtu_map_opt_core::georef::{
    read_georef_json, read_gnss_priors_txt, MapGeoRef, GEOREF_FILENAME, GNSS_PRIORS_FILENAME,
};
use lingtu_map_opt_core::loop_icp::LtMapOptLoopOptions;
use lingtu_map_opt_core::map as opt_map;
use lingtu_map_opt_core::pgo::{LtMapOptEdge, LT_MAP_OPT_KERNEL_CAUCHY};
use lingtu_map_opt_core::pipeline::{
    assemble_pose_graph_constraints, optimize_map, OptimizeOptions,
};
use lingtu_map_opt_core::se3::{between_poses, quat_from_rot, LtMapOptPose};
use lingtu_slam_core::math::quat_wxyz_to_rot;
use lingtu_slam_rt::ltlio_backend::LtlioBackend;
use lingtu_slam_rt::types::{
    GnssFixSample, ImuSample, LidarFrame, PointXyzit, Pose3d, SlamBackend, SlamConfig,
};

struct RawRtkRow {
    stamp_s: f64,
    lat: f64,
    lon: f64,
    alt: f64,
    fix_type: i32,
    h_std: f64,
    v_std: f64,
    n_sat: i32,
}

fn load_imu_csv(path: &Path) -> Vec<ImuSample> {
    let f = File::open(path).unwrap_or_else(|e| panic!("open {}: {e}", path.display()));
    let mut out = Vec::with_capacity(130_000);
    for (lineno, line) in BufReader::new(f).lines().enumerate() {
        let line = line.expect("read imu line");
        if lineno == 0 || line.starts_with('#') || line.trim().is_empty() {
            continue;
        }
        let mut it = line.split(',');
        let ts_ns: i64 = it.next().unwrap().trim().parse().unwrap();
        let gx: f64 = it.next().unwrap().trim().parse().unwrap();
        let gy: f64 = it.next().unwrap().trim().parse().unwrap();
        let gz: f64 = it.next().unwrap().trim().parse().unwrap();
        let ax: f64 = it.next().unwrap().trim().parse().unwrap();
        let ay: f64 = it.next().unwrap().trim().parse().unwrap();
        let az: f64 = it.next().unwrap().trim().parse().unwrap();
        out.push(ImuSample {
            stamp_s: (ts_ns as f64) * 1.0e-9,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            gx,
            gy,
            gz,
            ax,
            ay,
            az,
        });
    }
    out
}

fn load_gnss(gps_csv: &Path, rtk_txt: &Path) -> Vec<RawRtkRow> {
    // Parse rtk.txt: timestamp lat lon height status blt_std
    let mut rtk_status: Vec<(f64, i32, f64)> = Vec::with_capacity(8_000);
    let f_rtk = File::open(rtk_txt).unwrap_or_else(|e| panic!("open {}: {e}", rtk_txt.display()));
    for line in BufReader::new(f_rtk).lines() {
        let line = line.expect("read rtk line");
        let s = line.trim();
        if s.is_empty() || s.starts_with('#') {
            continue;
        }
        let cols: Vec<&str> = s.split_whitespace().collect();
        if cols.len() < 6 {
            continue;
        }
        let ts: f64 = cols[0].parse().unwrap();
        let st: i32 = cols[4].parse().unwrap();
        let std_blt: f64 = cols[5].parse().unwrap();
        rtk_status.push((ts, st, std_blt));
    }

    // Parse gps0_data_raw.csv: timestamp,latitude,longitude,altitude,horizontal_error,vertical_error,n_sat
    let f_gps = File::open(gps_csv).unwrap_or_else(|e| panic!("open {}: {e}", gps_csv.display()));
    let mut out = Vec::with_capacity(8_000);
    let mut rtk_idx = 0usize;
    for (lineno, line) in BufReader::new(f_gps).lines().enumerate() {
        let line = line.expect("read gps line");
        if lineno == 0 || line.starts_with('#') || line.trim().is_empty() {
            continue;
        }
        let cols: Vec<&str> = line.split(',').collect();
        if cols.len() < 7 {
            continue;
        }
        let ts_ns: i64 = cols[0].trim().parse().unwrap();
        let ts = (ts_ns as f64) * 1.0e-9;
        let lat: f64 = cols[1].trim().parse().unwrap();
        let lon: f64 = cols[2].trim().parse().unwrap();
        let alt: f64 = cols[3].trim().parse().unwrap();
        let h_err: f64 = cols[4].trim().parse().unwrap();
        let v_err: f64 = cols[5].trim().parse().unwrap();
        let n_sat: i32 = cols[6].trim().parse().unwrap();

        // Match nearest timestamp in rtk.txt for exact UM980 fix status (4=Fixed, 5=Float, 2=DGPS)
        while rtk_idx + 1 < rtk_status.len()
            && (rtk_status[rtk_idx + 1].0 - ts).abs() <= (rtk_status[rtk_idx].0 - ts).abs()
        {
            rtk_idx += 1;
        }
        let fix_type = if rtk_idx < rtk_status.len() && (rtk_status[rtk_idx].0 - ts).abs() <= 0.15 {
            rtk_status[rtk_idx].1
        } else {
            1
        };
        out.push(RawRtkRow {
            stamp_s: ts,
            lat,
            lon,
            alt,
            fix_type,
            h_std: h_err.max(0.015),
            v_std: v_err.max(0.025),
            n_sat,
        });
    }
    out
}

fn to_fix_sample(r: &RawRtkRow) -> GnssFixSample {
    let var_h = r.h_std * r.h_std;
    let var_v = r.v_std * r.v_std;
    GnssFixSample {
        stamp_s: r.stamp_s,
        latitude: r.lat,
        longitude: r.lon,
        altitude: r.alt,
        fix_type: r.fix_type,
        position_covariance: [var_h, 0.0, 0.0, 0.0, var_h, 0.0, 0.0, 0.0, var_v],
        num_sat: r.n_sat.max(0) as u32,
        num_sat_used: r.n_sat.max(0) as u32,
        hdop: if r.fix_type == 4 { 0.8 } else { 2.5 },
        rtcm_age_s: if r.fix_type == 4 { 0.5 } else { 1.0 },
    }
}

fn compose_pose(a: &Pose3d, b: &Pose3d) -> Pose3d {
    let ra = quat_wxyz_to_rot([a.qw, a.qx, a.qy, a.qz]).unwrap_or([
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ]);
    let rb = quat_wxyz_to_rot([b.qw, b.qx, b.qy, b.qz]).unwrap_or([
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ]);
    let mut r = [[0.0_f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = ra[i][0] * rb[0][j] + ra[i][1] * rb[1][j] + ra[i][2] * rb[2][j];
        }
    }
    let t = [
        a.x + ra[0][0] * b.x + ra[0][1] * b.y + ra[0][2] * b.z,
        a.y + ra[1][0] * b.x + ra[1][1] * b.y + ra[1][2] * b.z,
        a.z + ra[2][0] * b.x + ra[2][1] * b.y + ra[2][2] * b.z,
    ];
    let q = quat_from_rot(&r);
    Pose3d {
        x: t[0],
        y: t[1],
        z: t[2],
        qx: q[1],
        qy: q[2],
        qz: q[3],
        qw: q[0],
    }
}

fn map_pose_to_enu(pose: &Pose3d, georef: &MapGeoRef) -> Pose3d {
    let enu_p = georef.map_to_enu_point([pose.x, pose.y, pose.z]);
    let r_map = quat_wxyz_to_rot([pose.qw, pose.qx, pose.qy, pose.qz]).unwrap_or([
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ]);
    let (s, c) = (-georef.yaw_enu_to_map_rad).sin_cos();
    let rz = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]];
    let mut r_enu = [[0.0_f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            r_enu[i][j] = rz[i][0] * r_map[0][j] + rz[i][1] * r_map[1][j] + rz[i][2] * r_map[2][j];
        }
    }
    let q = quat_from_rot(&r_enu);
    Pose3d {
        x: enu_p[0],
        y: enu_p[1],
        z: enu_p[2],
        qx: q[1],
        qy: q[2],
        qz: q[3],
        qw: q[0],
    }
}

fn invert_pose(p: &Pose3d) -> Pose3d {
    let r = quat_wxyz_to_rot([p.qw, p.qx, p.qy, p.qz]).unwrap_or([
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ]);
    let rt = [
        [r[0][0], r[1][0], r[2][0]],
        [r[0][1], r[1][1], r[2][1]],
        [r[0][2], r[1][2], r[2][2]],
    ];
    let t = [
        -(rt[0][0] * p.x + rt[0][1] * p.y + rt[0][2] * p.z),
        -(rt[1][0] * p.x + rt[1][1] * p.y + rt[1][2] * p.z),
        -(rt[2][0] * p.x + rt[2][1] * p.y + rt[2][2] * p.z),
    ];
    let q = quat_from_rot(&rt);
    Pose3d {
        x: t[0],
        y: t[1],
        z: t[2],
        qx: q[1],
        qy: q[2],
        qz: q[3],
        qw: q[0],
    }
}

fn lt_to_pose(p: LtMapOptPose) -> Pose3d {
    Pose3d {
        x: p.x,
        y: p.y,
        z: p.z,
        qx: p.qx,
        qy: p.qy,
        qz: p.qz,
        qw: p.qw,
    }
}

fn write_tum(path: &Path, poses: &[(f64, Pose3d)]) {
    let f = File::create(path).unwrap_or_else(|e| panic!("create {}: {e}", path.display()));
    let mut w = BufWriter::new(f);
    for &(ts, p) in poses {
        writeln!(
            w,
            "{:.9} {:.6} {:.6} {:.6} {:.9} {:.9} {:.9} {:.9}",
            ts, p.x, p.y, p.z, p.qx, p.qy, p.qz, p.qw
        )
        .unwrap();
    }
    w.flush().unwrap();
}

fn build_profile_yaml(base_slam_yaml: &Path, out_yaml: &Path) {
    let mut content = fs::read_to_string(base_slam_yaml)
        .unwrap_or_else(|e| panic!("read {}: {e}", base_slam_yaml.display()));
    // Append rig-specific calibration from official ISPRS RTK-SLAM calib/calib.yaml:
    //   T_lidar_imu = [-0.011, -0.023, 0.044], R = I
    //   gnss_antenna_phase_center = [0.023, -0.023, 0.090]
    //   IMU is already in m/s^2 -> acc_scale = 1.0
    content.push_str(
        "\n  # ISPRS RTK-SLAM (calib/calib.yaml) rig calibration overrides\n\
         \x20 acc_scale: 1.0\n\
         \x20 imu_from_lidar_translation: [-0.011, -0.023, 0.044]\n\
         \x20 imu_from_lidar_rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n\
         \x20 patch_min_interval_s: 0.5\n\
         \x20 patch_min_translation_m: 0.35\n",
    );
    // Patch antenna_offset_m inside gnss_fusion section in place
    let patched = content.replace(
        "antenna_offset_m: [0.0, 0.0, 0.0]",
        "antenna_offset_m: [0.023, -0.023, 0.090]",
    );
    fs::write(out_yaml, patched).expect("write overlay slam yaml");
}

fn stream_lidar_and_run(
    lidar_csv: &Path,
    imus: &[ImuSample],
    gnss: &[RawRtkRow],
    online_backend: &mut LtlioBackend,
    mapping_backend: &mut LtlioBackend,
) -> (Vec<(f64, Pose3d)>, Vec<(f64, Pose3d)>, Option<[f64; 3]>) {
    let f = File::open(lidar_csv).unwrap_or_else(|e| panic!("open {}: {e}", lidar_csv.display()));
    let mut reader = BufReader::with_capacity(4 * 1024 * 1024, f);
    let mut line = String::with_capacity(256);

    let mut imu_i = 0usize;
    let mut gnss_i = 0usize;
    let mut scan_start_ns: Option<i64> = None;
    let mut pts: Vec<PointXyzit> = Vec::with_capacity(24_000);
    let mut scan_count = 0usize;
    let mut accepted_online = 0usize;
    let mut accepted_map = 0usize;
    let mut indoor_true_outdoor = 0usize;
    let mut indoor_true_hall = 0usize;
    let mut hall_scans = 0usize;
    let mut outdoor_scans = 0usize;
    let mut online_lock_time: Option<f64> = None;
    let mut map_lock_time: Option<f64> = None;

    let mut online_enu_traj: Vec<(f64, Pose3d)> = Vec::with_capacity(6_500);
    let mut mapping_raw_odom: Vec<(f64, Pose3d)> = Vec::with_capacity(6_500);
    let mut online_origin: Option<[f64; 3]> = None;

    let t0_wall = Instant::now();
    let t_seq0 = gnss.first().map(|g| g.stamp_s).unwrap_or(0.0);

    let mut flush_scan = |start_ns: i64, scan_pts: &mut Vec<PointXyzit>| {
        if scan_pts.is_empty() {
            return;
        }
        let last_off_ns = scan_pts.last().map(|p| p.offset_time_ns).unwrap_or(0);
        let end_s = ((start_ns + last_off_ns) as f64) * 1.0e-9;
        let start_s = (start_ns as f64) * 1.0e-9;

        // Interleave all IMU samples up to scan_end + 5 ms
        while imu_i < imus.len() && imus[imu_i].stamp_s <= end_s + 0.005 {
            let s = &imus[imu_i];
            let _ = online_backend.process_imu(s);
            let _ = mapping_backend.process_imu(s);
            imu_i += 1;
        }
        // Interleave all GNSS samples up to scan_end
        while gnss_i < gnss.len() && gnss[gnss_i].stamp_s <= end_s {
            let fix = to_fix_sample(&gnss[gnss_i]);
            let _ = online_backend.feed_gnss_fix(&fix);
            let _ = mapping_backend.feed_gnss_fix(&fix);
            gnss_i += 1;
        }

        let frame = LidarFrame {
            stamp_s: start_s,
            frame_id: "lidar".to_owned(),
            points: std::mem::take(scan_pts),
        };
        let _ = online_backend.process_lidar(&frame);
        let _ = mapping_backend.process_lidar(&frame);

        scan_count += 1;
        let rel_t = end_s - t_seq0;
        let is_hall = rel_t >= 115.0 && rel_t <= 570.0;
        if is_hall {
            hall_scans += 1;
            if online_backend.gnss_is_indoor() {
                indoor_true_hall += 1;
            }
        } else {
            outdoor_scans += 1;
            if online_backend.gnss_is_indoor() {
                indoor_true_outdoor += 1;
            }
        }

        let out_on = online_backend.outputs();
        if out_on.ltlio_converged {
            accepted_online += 1;
        }
        if let Some(georef) = online_backend.gnss_georef() {
            if online_lock_time.is_none() {
                online_lock_time = Some(rel_t);
                online_origin = Some([
                    georef.origin_lat_deg,
                    georef.origin_lon_deg,
                    georef.origin_alt_m,
                ]);
                println!(
                    "[ONLINE] georef locked at t={:.1}s (source={}, rms={:.3}m, samples={})",
                    rel_t, georef.source, georef.rms_m, georef.sample_count
                );
            }
            if let (Some(tf), Some(ob)) = (
                out_on.map_odom_tf.as_ref(),
                out_on.state_estimation_at_scan.or(out_on.odometry_odom_body),
            ) {
                let map_body = compose_pose(&tf.pose, &ob);
                let enu_body = map_pose_to_enu(&map_body, georef);
                online_enu_traj.push((end_s, enu_body));
            }
        }

        let out_map = mapping_backend.outputs();
        if out_map.ltlio_converged {
            accepted_map += 1;
        }
        if let Some(georef) = mapping_backend.gnss_georef() {
            if map_lock_time.is_none() {
                map_lock_time = Some(rel_t);
                println!(
                    "[MAPPING] georef locked at t={:.1}s (source={}, rms={:.3}m, samples={})",
                    rel_t, georef.source, georef.rms_m, georef.sample_count
                );
            }
        }
        if let Some(ob) = out_map
            .state_estimation_at_scan
            .or(out_map.odometry_odom_body)
        {
            mapping_raw_odom.push((end_s, ob));
        }

        if scan_count % 600 == 0 {
            let h_on = &out_on.gnss_fusion_health;
            println!(
                "  scan {:4} (t={:5.1}s) | wall={:5.1}s | on_acc={} map_acc={} | fix={} res={:.3}m relocks={} | indoor={}",
                scan_count,
                rel_t,
                t0_wall.elapsed().as_secs_f64(),
                accepted_online,
                accepted_map,
                h_on.last_fix_type,
                h_on.last_residual_m,
                h_on.relock_count,
                online_backend.gnss_is_indoor(),
            );
        }
    };

    // Skip CSV header
    let _ = reader.read_line(&mut line);
    loop {
        line.clear();
        let n = reader.read_line(&mut line).expect("read lidar line");
        if n == 0 {
            break;
        }
        let s = line.trim_end();
        if s.is_empty() || s.starts_with('#') {
            continue;
        }
        let mut it = s.split(',');
        let Ok(ts_ns) = it.next().unwrap_or("").parse::<i64>() else {
            continue;
        };
        let Ok(x) = it.next().unwrap_or("").parse::<f32>() else {
            continue;
        };
        let Ok(y) = it.next().unwrap_or("").parse::<f32>() else {
            continue;
        };
        let Ok(z) = it.next().unwrap_or("").parse::<f32>() else {
            continue;
        };
        let intensity: f32 = it.next().unwrap_or("0").parse().unwrap_or(0.0);
        let line_id: u8 = it.next().unwrap_or("0").parse().unwrap_or(0);

        let cur_start = match scan_start_ns {
            Some(st) => {
                if ts_ns - st >= 100_000_000 {
                    flush_scan(st, &mut pts);
                    scan_start_ns = Some(ts_ns);
                    ts_ns
                } else {
                    st
                }
            }
            None => {
                scan_start_ns = Some(ts_ns);
                ts_ns
            }
        };
        let off_ns = (ts_ns - cur_start).max(0);
        pts.push(PointXyzit {
            x,
            y,
            z,
            intensity,
            offset_time_ns: off_ns,
            line: line_id,
            tag: 0,
        });
    }
    if let Some(st) = scan_start_ns {
        flush_scan(st, &mut pts);
    }

    println!(
        "\n=== STREAM COMPLETE in {:.1}s ===",
        t0_wall.elapsed().as_secs_f64()
    );
    println!(
        "scans={} | online_acc={} ({:.1}%) | map_acc={} ({:.1}%)",
        scan_count,
        accepted_online,
        100.0 * accepted_online as f64 / scan_count.max(1) as f64,
        accepted_map,
        100.0 * accepted_map as f64 / scan_count.max(1) as f64
    );
    println!(
        "indoor_guard: hall={}/{} ({:.1}%) | outdoor={}/{} ({:.1}%)",
        indoor_true_hall,
        hall_scans,
        100.0 * indoor_true_hall as f64 / hall_scans.max(1) as f64,
        indoor_true_outdoor,
        outdoor_scans,
        100.0 * indoor_true_outdoor as f64 / outdoor_scans.max(1) as f64,
    );
    (online_enu_traj, mapping_raw_odom, online_origin)
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let seq_dir = PathBuf::from(
        args.get(1)
            .map(String::as_str)
            .unwrap_or(r"D:\inovxio\brain\lingtu\sim\evaluation\data\rtk_slam_mid360\construction_seq2"),
    );
    let rtk_txt = PathBuf::from(
        args.get(2)
            .map(String::as_str)
            .unwrap_or(r"D:\inovxio\brain\lingtu\sim\evaluation\data\rtk_slam_mid360\eval_ref\data\construction_seq2\rtk.txt"),
    );
    let out_dir = PathBuf::from(
        args.get(3)
            .map(String::as_str)
            .unwrap_or(r"D:\inovxio\brain\lingtu\sim\evaluation\data\rtk_slam_mid360\lingtu_out\construction_seq2"),
    );
    fs::create_dir_all(&out_dir).expect("create out_dir");

    let pgo_only = args.iter().any(|a| a == "--pgo-only");
    let enable_ba = args.iter().any(|a| a == "--ba");
    let raw_map_dir = out_dir.join("raw_map");
    let opt_map_dir = out_dir.join("opt_map");

    if !pgo_only {
        let repo_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../..");
        let base_yaml = repo_root.join("config/system/settings/slam.yaml");
        let overlay_yaml = out_dir.join("rtk_slam_profile.yaml");
        build_profile_yaml(&base_yaml, &overlay_yaml);

        println!("Loading IMU & GNSS...");
        let imus = load_imu_csv(&seq_dir.join("imu0_data.csv"));
        let gnss = load_gnss(&seq_dir.join("gps0_data_raw.csv"), &rtk_txt);
        println!(
            "Loaded {} IMU samples, {} GNSS fixes (Fixed={})",
            imus.len(),
            gnss.len(),
            gnss.iter().filter(|g| g.fix_type == 4).count()
        );

        let slam_cfg = SlamConfig {
            config_path: overlay_yaml.to_string_lossy().to_string(),
            ..SlamConfig::default()
        };

        // 1. Online causal RTK-LIO backend (mapless odometry mode)
        let mut online_backend = LtlioBackend::new();
        let st = online_backend.configure(&slam_cfg);
        assert!(st.ok, "online configure failed: {}", st.message);
        let fe_c = online_backend.frontend().config();
        let gf_c = online_backend.gnss_config();
        println!(
            "Verified loaded config: max_range={:.1}m | hybrid={} | T_il={:?} | ant_off={:?} | na_var={:.2e}",
            fe_c.max_range_m,
            fe_c.hybrid_enabled,
            fe_c.imu_from_lidar_translation,
            gf_c.antenna_offset_body_m,
            fe_c.imu.noise.acc_noise_var,
        );
        assert!(
            (gf_c.antenna_offset_body_m[2] - 0.090).abs() < 1e-6,
            "profile failed to load antenna_offset_m!"
        );
        assert!(
            (fe_c.imu_from_lidar_translation[2] - 0.044).abs() < 1e-6,
            "profile failed to load imu_from_lidar_translation!"
        );
        let st = online_backend.start_odometry();
        assert!(st.ok, "start_odometry failed: {}", st.message);
        let ant_off = online_backend.gnss_antenna_offset_m();
        println!(
            "Active calibration verified: antenna_offset={:?}, lidar_max_range={:.1}m, acc_scale={:.3}",
            ant_off,
            online_backend.frontend().config().max_range_m,
            online_backend.frontend().config().imu.acc_scale,
        );
        assert!(
            (ant_off[2] - 0.090).abs() < 1e-6,
            "calibration profile failed to load antenna_offset_m!"
        );

        // 2. Full Mapping + Online Loop Closure + SaveMap GNC PGO backend
        let mut mapping_backend = LtlioBackend::new();
        let st = mapping_backend.configure(&slam_cfg);
        assert!(st.ok, "mapping configure failed: {}", st.message);
        let st = mapping_backend.start_mapping();
        assert!(st.ok, "start_mapping failed: {}", st.message);

        let (online_enu, mapping_raw_odom, online_origin) = stream_lidar_and_run(
            &seq_dir.join("lidar0_data.csv"),
            &imus,
            &gnss,
            &mut online_backend,
            &mut mapping_backend,
        );

        // Save dense 10 Hz raw odom so `--pgo-only` can also export dense 10 Hz offline poses.
        write_tum(&out_dir.join("mapping_raw_odom.txt"), &mapping_raw_odom);

        // Export causal online ENU trajectory
        if let Some(orig) = online_origin {
            write_tum(&out_dir.join("traj_online_imu.txt"), &online_enu);
            let orig_json = format!("[\n  {:.9},\n  {:.9},\n  {:.6}\n]\n", orig[0], orig[1], orig[2]);
            fs::write(out_dir.join("enu_origin_online.json"), orig_json).unwrap();
            println!("Wrote {} causal online ENU poses.", online_enu.len());
        } else {
            eprintln!("WARNING: online georef never locked!");
        }

        // Save map & run production SaveMap GNC PGO
        let _ = fs::remove_dir_all(&raw_map_dir);
        fs::create_dir_all(&raw_map_dir).unwrap();
        let save_st = mapping_backend.save_map(raw_map_dir.join("map.pcd").to_str().unwrap());
        println!("save_map: ok={} msg={}", save_st.ok, save_st.message);
        assert!(save_st.ok, "save_map failed: {}", save_st.message);
    }

    let _ = fs::remove_dir_all(&opt_map_dir);
    let kf_before = read_poses(&raw_map_dir.join("poses.txt")).expect("read raw keyframes");
    let kf_raw_odom = read_poses(&raw_map_dir.join("poses.raw.txt"))
        .ok()
        .filter(|v| v.len() == kf_before.len());
    let priors = read_gnss_priors_txt(&raw_map_dir.join(GNSS_PRIORS_FILENAME)).unwrap_or_default();
    let raw_georef = read_georef_json(&raw_map_dir.join(GEOREF_FILENAME)).ok();
    println!(
        "Saved map: {} keyframes, {} gnss_priors, raw_georef={}",
        kf_before.len(),
        priors.len(),
        raw_georef.is_some()
    );

    // Run production constraint assembly + optimize_map
    let t_pgo = Instant::now();
    let map_files = opt_map::files(&raw_map_dir, Some(&opt_map_dir));
    let assembly = assemble_pose_graph_constraints(&map_files, &LtMapOptLoopOptions::default());
    println!(
        "PGO assembly: ready={} seq={} loop={} code={} msg={}",
        assembly.ready, assembly.sequential_count, assembly.loop_count, assembly.code, assembly.message
    );
    // Upgraded factor-graph assembly:
    //   1. Sequential backbone from continuous LTLIO odometry (`poses.raw.txt`, preserving
    //      200 Hz IMU + local voxel-map accuracy instead of noisy single-scan pairwise ICP).
    //   2. Verified non-sequential loop closures (`to - from > 1`) from `assembly` guarded
    //      with a Cauchy robust kernel so an outdoor foliage false loop cannot warp the graph.
    //   3. Verified RTK_FIXED GNSS priors solved via 3-stage GNC (Huber -> Cauchy).
    let chain = kf_raw_odom.as_deref().unwrap_or(&kf_before);
    let mut constraints: Vec<LtMapOptEdge> = Vec::with_capacity(chain.len() + assembly.loop_count);
    for i in 0..chain.len().saturating_sub(1) {
        let rel = between_poses(chain[i].pose, chain[i + 1].pose);
        let mut info = [0.0_f64; 21];
        // Calibrated LTLIO sequential odometry stiffness (sigma_rot ~= 0.18 deg/kf,
        // sigma_trans ~= 2.5 cm/kf) matching 200 Hz IMU + voxel-map accuracy.
        info[0] = 100_000.0;
        info[6] = 100_000.0;
        info[11] = 100_000.0;
        info[15] = 1_600.0;
        info[18] = 1_600.0;
        info[20] = 1_600.0;
        constraints.push(LtMapOptEdge {
            from_index: i,
            to_index: i + 1,
            pose_from_to: rel,
            information_upper: info,
            ..Default::default()
        });
    }
    let mut added_loops = 0usize;
    for mut edge in assembly.constraints {
        // Only add true long-range loop closures (not short 2-3 frame sequential skip bridges),
        // guarded by Cauchy robust kernel.
        if edge.to_index.abs_diff(edge.from_index) > 10 {
            edge.robust_kernel = LT_MAP_OPT_KERNEL_CAUCHY;
            edge.robust_delta = 1.5;
            constraints.push(edge);
            added_loops += 1;
        }
    }
    println!(
        "Upgraded PGO graph: seq_odom={} + cauchy_loops={} + gnss_priors={}",
        chain.len().saturating_sub(1),
        added_loops,
        priors.len()
    );

    let opt_res = optimize_map(
        &map_files,
        &OptimizeOptions {
            geometric_constraints: constraints,
            gnss_priors: priors,
            georef: raw_georef,
            enable_lidar_ba: enable_ba,
            ..OptimizeOptions::default()
        },
    );
    println!(
        "optimize_map ({:.1}s): ok={} code={} msg={} iters={} changed={}",
        t_pgo.elapsed().as_secs_f64(),
        opt_res.ok,
        opt_res.code,
        opt_res.message,
        opt_res.iterations,
        opt_res.changed
    );
    assert!(opt_res.ok, "optimize_map failed: {} {}", opt_res.code, opt_res.message);

    // Load optimized keyframes + refined georef.json + keyframes.timestamps.txt -> export traj_offline_imu.txt in ENU
    let opt_kfs = read_poses(&opt_map_dir.join("poses.txt")).expect("read opt keyframes");
    let opt_georef = read_georef_json(&opt_map_dir.join(GEOREF_FILENAME)).expect("read opt georef");
    let ts_txt = fs::read_to_string(raw_map_dir.join("keyframes.timestamps.txt")).expect("read kf timestamps");
    let mut kf_ts: Vec<f64> = Vec::with_capacity(opt_kfs.len());
    for line in ts_txt.lines() {
        let cols: Vec<&str> = line.split_whitespace().collect();
        if cols.len() >= 2 {
            if let Ok(t) = cols[1].parse::<f64>() {
                kf_ts.push(t);
            }
        }
    }
    println!(
        "Optimized georef: origin=({:.7}, {:.7}, {:.3}) yaw={:.3}deg rms={:.4}m samples={}",
        opt_georef.origin_lat_deg,
        opt_georef.origin_lon_deg,
        opt_georef.origin_alt_m,
        opt_georef.yaw_enu_to_map_rad.to_degrees(),
        opt_georef.rms_m,
        opt_georef.sample_count
    );

    // Export dense 10 Hz offline PGO ENU trajectory by applying each bracketing keyframe's
    // rigid correction `T_opt * T_raw^-1` to the dense 10 Hz `mapping_raw_odom` scan poses
    // (preserving exact sub-0.1 s timestamps at every stationary checkpoint!).
    let raw_kfs = read_poses(&raw_map_dir.join("poses.raw.txt")).expect("read poses.raw.txt");
    let raw_odom_path = out_dir.join("mapping_raw_odom.txt");
    let mut offline_enu: Vec<(f64, Pose3d)> = Vec::new();
    if raw_odom_path.is_file() && raw_kfs.len() == opt_kfs.len() && kf_ts.len() == opt_kfs.len() {
        let mut dense_odom: Vec<(f64, Pose3d)> = Vec::with_capacity(6_500);
        for line in BufReader::new(File::open(&raw_odom_path).unwrap()).lines().flatten() {
            let cols: Vec<&str> = line.split_whitespace().collect();
            if cols.len() == 8 {
                if let (Ok(ts), Ok(x), Ok(y), Ok(z), Ok(qx), Ok(qy), Ok(qz), Ok(qw)) = (
                    cols[0].parse::<f64>(),
                    cols[1].parse::<f64>(),
                    cols[2].parse::<f64>(),
                    cols[3].parse::<f64>(),
                    cols[4].parse::<f64>(),
                    cols[5].parse::<f64>(),
                    cols[6].parse::<f64>(),
                    cols[7].parse::<f64>(),
                ) {
                    dense_odom.push((ts, Pose3d { x, y, z, qx, qy, qz, qw }));
                }
            }
        }
        let mut ki = 0usize;
        for &(ts, raw_p) in &dense_odom {
            while ki + 1 < kf_ts.len() && kf_ts[ki + 1] <= ts {
                ki += 1;
            }
            let delta = compose_pose(&lt_to_pose(opt_kfs[ki].pose), &invert_pose(&lt_to_pose(raw_kfs[ki].pose)));
            let opt_map_p = compose_pose(&delta, &raw_p);
            offline_enu.push((ts, map_pose_to_enu(&opt_map_p, &opt_georef)));
        }
    } else {
        for (kf, &ts) in opt_kfs.iter().zip(kf_ts.iter()) {
            let map_p = lt_to_pose(kf.pose);
            offline_enu.push((ts, map_pose_to_enu(&map_p, &opt_georef)));
        }
    }
    write_tum(&out_dir.join("traj_offline_imu.txt"), &offline_enu);
    let orig_json = format!(
        "[\n  {:.9},\n  {:.9},\n  {:.6}\n]\n",
        opt_georef.origin_lat_deg, opt_georef.origin_lon_deg, opt_georef.origin_alt_m
    );
    fs::write(out_dir.join("enu_origin.json"), orig_json).unwrap();
    println!("Wrote {} offline PGO ENU poses.", offline_enu.len());
}
