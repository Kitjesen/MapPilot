#![forbid(unsafe_code)]

//! Generic binary-stream benchmark runner for LingTu SLAM (`LtlioBackend` + `GnssFusionEngine`
//! + `map_opt_core::pipeline::optimize_map`).
//!
//! Supports both pure LiDAR-IMU leaderboards (e.g. Hilti SLAM Challenge 2022/2023, KITTI,
//! SubT-MRS) and GNSS+LiDAR+IMU leaderboards (e.g. ETH GrandTour / COMFORT, ISPRS RTK-SLAM).
//!
//! Binary inputs in `<in_dir>`:
//!   - `profile.yaml`: slam profile overlay with dataset extrinsics & sensor params
//!   - `imu.bin`: packed little-endian `7 * f64` (`stamp_s, gx, gy, gz, ax, ay, az`)
//!   - `lidar.bin`: repeated `[stamp_s: f64][end_s: f64][n_pts: u32]` + `n_pts` records of
//!                  `[x: f32, y: f32, z: f32, intensity: f32, offset_ns: i64, line: u8]` (25 B)
//!   - `gnss.bin` (optional): packed `[stamp_s, lat, lon, alt, h_std, v_std, rtcm_age_s: f64]`
//!                            + `[fix_type: i32, num_sat: i32]` (64 B)

use std::env;
use std::fs::{self, File};
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::time::Instant;

use lingtu_map_opt_core::cloud_io::{read_point_cloud, read_poses};
use lingtu_map_opt_core::georef::{
    read_georef_json, read_gnss_priors_txt, MapGeoRef, GEOREF_FILENAME, GNSS_PRIORS_FILENAME,
};
use lingtu_map_opt_core::lidar_ba::{run_lidar_ba, LidarBaConfig};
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

struct RawGnss {
    stamp_s: f64,
    lat: f64,
    lon: f64,
    alt: f64,
    h_std: f64,
    v_std: f64,
    rtcm_age_s: f64,
    fix_type: i32,
    num_sat: i32,
}

fn load_imu_bin(path: &Path) -> Vec<ImuSample> {
    let mut f = BufReader::new(File::open(path).unwrap_or_else(|e| panic!("open {}: {e}", path.display())));
    let mut buf = Vec::new();
    f.read_to_end(&mut buf).expect("read imu.bin");
    assert_eq!(buf.len() % 56, 0, "imu.bin size not multiple of 56");
    let n = buf.len() / 56;
    let mut out = Vec::with_capacity(n);
    for chunk in buf.chunks_exact(56) {
        let f64_at = |o: usize| f64::from_le_bytes(chunk[o..o + 8].try_into().unwrap());
        out.push(ImuSample {
            stamp_s: f64_at(0),
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            gx: f64_at(8),
            gy: f64_at(16),
            gz: f64_at(24),
            ax: f64_at(32),
            ay: f64_at(40),
            az: f64_at(48),
        });
    }
    out
}

fn load_gnss_bin(path: &Path) -> Vec<RawGnss> {
    if !path.is_file() {
        return Vec::new();
    }
    let mut f = BufReader::new(File::open(path).unwrap_or_else(|e| panic!("open {}: {e}", path.display())));
    let mut buf = Vec::new();
    f.read_to_end(&mut buf).expect("read gnss.bin");
    assert_eq!(buf.len() % 64, 0, "gnss.bin size not multiple of 64");
    let mut out = Vec::with_capacity(buf.len() / 64);
    for chunk in buf.chunks_exact(64) {
        let f64_at = |o: usize| f64::from_le_bytes(chunk[o..o + 8].try_into().unwrap());
        let i32_at = |o: usize| i32::from_le_bytes(chunk[o..o + 4].try_into().unwrap());
        out.push(RawGnss {
            stamp_s: f64_at(0),
            lat: f64_at(8),
            lon: f64_at(16),
            alt: f64_at(24),
            h_std: f64_at(32),
            v_std: f64_at(40),
            rtcm_age_s: f64_at(48),
            fix_type: i32_at(56),
            num_sat: i32_at(60),
        });
    }
    out
}

fn to_fix_sample(r: &RawGnss) -> GnssFixSample {
    let mut cov = [0.0_f64; 9];
    let vh = (r.h_std.max(0.015)).powi(2);
    let vv = (r.v_std.max(0.025)).powi(2);
    cov[0] = vh;
    cov[4] = vh;
    cov[8] = vv;
    GnssFixSample {
        stamp_s: r.stamp_s,
        latitude: r.lat,
        longitude: r.lon,
        altitude: r.alt,
        position_covariance: cov,
        fix_type: r.fix_type,
        num_sat: r.num_sat.max(0) as u32,
        num_sat_used: r.num_sat.max(0) as u32,
        hdop: (r.h_std / 0.02).clamp(0.5, 25.0),
        rtcm_age_s: r.rtcm_age_s,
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
    let mut rc = [[0.0_f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            rc[i][j] = ra[i][0] * rb[0][j] + ra[i][1] * rb[1][j] + ra[i][2] * rb[2][j];
        }
    }
    let tx = a.x + ra[0][0] * b.x + ra[0][1] * b.y + ra[0][2] * b.z;
    let ty = a.y + ra[1][0] * b.x + ra[1][1] * b.y + ra[1][2] * b.z;
    let tz = a.z + ra[2][0] * b.x + ra[2][1] * b.y + ra[2][2] * b.z;
    let q = quat_from_rot(&rc);
    Pose3d {
        x: tx,
        y: ty,
        z: tz,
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

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.len() < 3 {
        eprintln!("Usage: replay_benchmark <in_dir> <out_dir> [--realtime-only]");
        std::process::exit(2);
    }
    let in_dir = PathBuf::from(&args[1]);
    let out_dir = PathBuf::from(&args[2]);
    let realtime_only = args.iter().any(|a| a == "--realtime-only");
    fs::create_dir_all(&out_dir).expect("create out_dir");

    let profile_yaml = in_dir.join("profile.yaml");
    let imu_path = in_dir.join("imu.bin");
    let lidar_path = in_dir.join("lidar.bin");
    let gnss_path = in_dir.join("gnss.bin");

    let imus = load_imu_bin(&imu_path);
    let gnss = load_gnss_bin(&gnss_path);
    let has_gnss = !gnss.is_empty();
    let fixed_cnt = gnss.iter().filter(|g| g.fix_type == 4).count();
    println!(
        "Loaded {} IMU samples, {} GNSS fixes (Fixed={})",
        imus.len(),
        gnss.len(),
        fixed_cnt
    );

    let cfg = SlamConfig {
        config_path: profile_yaml.to_string_lossy().into_owned(),
        ..SlamConfig::default()
    };

    let mut map_backend = LtlioBackend::new();
    let st = map_backend.configure(&cfg);
    assert!(st.ok, "map configure failed: {}", st.message);
    let st = if realtime_only {
        map_backend.start_odometry()
    } else {
        map_backend.start_mapping()
    };
    assert!(st.ok, "start backend failed: {}", st.message);
    let fe_c = map_backend.frontend().config();
    println!(
        "Active config: max_range={:.1}m | blind={:.2}m | check_livox_tag={} | acc_scale={:.3} | T_il={:?} | R_il={:?} | ant_off={:?}",
        fe_c.max_range_m,
        fe_c.blind_m,
        fe_c.check_livox_tag,
        fe_c.imu.acc_scale,
        fe_c.imu_from_lidar_translation,
        fe_c.imu_from_lidar_rotation,
        map_backend.gnss_antenna_offset_m(),
    );

    let mut online_backend = if has_gnss {
        let mut b = LtlioBackend::new();
        let st = b.configure(&cfg);
        assert!(st.ok, "online configure failed: {}", st.message);
        let st = b.start_odometry();
        assert!(st.ok, "start odometry failed: {}", st.message);
        Some(b)
    } else {
        None
    };

    let mut reader = BufReader::with_capacity(
        4 * 1024 * 1024,
        File::open(&lidar_path).unwrap_or_else(|e| panic!("open {}: {e}", lidar_path.display())),
    );
    let mut imu_i = 0usize;
    let mut gnss_i = 0usize;
    let mut scan_count = 0usize;
    let mut accepted = 0usize;
    let mut raw_odom_traj: Vec<(f64, Pose3d)> = Vec::with_capacity(6_000);
    let mut online_map_traj: Vec<(f64, Pose3d)> = Vec::with_capacity(6_000);
    let mut online_enu_traj: Vec<(f64, Pose3d)> = Vec::with_capacity(6_000);
    let mut online_locked = false;

    let t0_wall = Instant::now();
    let t_seq0 = imus.first().map(|s| s.stamp_s).unwrap_or(0.0);

    let mut hdr = [0u8; 20];
    let mut pt_buf: Vec<u8> = Vec::with_capacity(25 * 40_000);
    loop {
        match reader.read_exact(&mut hdr) {
            Ok(()) => {}
            Err(e) if e.kind() == std::io::ErrorKind::UnexpectedEof => break,
            Err(e) => panic!("read lidar.bin header: {e}"),
        }
        let start_s = f64::from_le_bytes(hdr[0..8].try_into().unwrap());
        let end_s = f64::from_le_bytes(hdr[8..16].try_into().unwrap());
        let n_pts = u32::from_le_bytes(hdr[16..20].try_into().unwrap()) as usize;
        pt_buf.resize(n_pts * 25, 0);
        reader.read_exact(&mut pt_buf).expect("read lidar points");

        let mut pts = Vec::with_capacity(n_pts);
        for chunk in pt_buf.chunks_exact(25) {
            let f32_at = |o: usize| f32::from_le_bytes(chunk[o..o + 4].try_into().unwrap());
            let off_ns = i64::from_le_bytes(chunk[16..24].try_into().unwrap());
            pts.push(PointXyzit {
                x: f32_at(0),
                y: f32_at(4),
                z: f32_at(8),
                intensity: f32_at(12),
                offset_time_ns: off_ns,
                line: chunk[24],
                tag: 0,
            });
        }

        while imu_i < imus.len() && imus[imu_i].stamp_s <= end_s + 0.025 {
            let s = &imus[imu_i];
            let _ = map_backend.process_imu(s);
            if let Some(ob) = online_backend.as_mut() {
                let _ = ob.process_imu(s);
            }
            imu_i += 1;
        }
        while gnss_i < gnss.len() && gnss[gnss_i].stamp_s <= end_s {
            let fix = to_fix_sample(&gnss[gnss_i]);
            let _ = map_backend.feed_gnss_fix(&fix);
            if let Some(ob) = online_backend.as_mut() {
                let _ = ob.feed_gnss_fix(&fix);
            }
            gnss_i += 1;
        }

        let frame = LidarFrame {
            stamp_s: start_s,
            frame_id: "lidar".to_owned(),
            points: pts,
        };
        let _ = map_backend.process_lidar(&frame);
        if let Some(ob) = online_backend.as_mut() {
            let _ = ob.process_lidar(&frame);
        }
        scan_count += 1;

        let out_map = map_backend.outputs();
        if out_map.ltlio_converged {
            accepted += 1;
        }
        if let Some(ob_pose) = out_map
            .state_estimation_at_scan
            .or(out_map.odometry_odom_body)
        {
            let pose_ts = if out_map.stamp_s > 0.0 && out_map.stamp_s.is_finite() {
                out_map.stamp_s
            } else {
                end_s
            };
            raw_odom_traj.push((pose_ts, ob_pose));
            let map_pose = match out_map.map_odom_tf.as_ref() {
                Some(tf) => compose_pose(&tf.pose, &ob_pose),
                None => ob_pose,
            };
            online_map_traj.push((pose_ts, map_pose));
        }

        if let Some(ob) = online_backend.as_ref() {
            let out_on = ob.outputs();
            if let Some(georef) = ob.gnss_georef() {
                if !online_locked {
                    online_locked = true;
                    println!(
                        "[ONLINE] georef locked at t={:.1}s (source={}, rms={:.3}m, samples={})",
                        end_s - t_seq0,
                        georef.source,
                        georef.rms_m,
                        georef.sample_count
                    );
                }
                if let (Some(tf), Some(p)) = (
                    out_on.map_odom_tf.as_ref(),
                    out_on.state_estimation_at_scan.or(out_on.odometry_odom_body),
                ) {
                    let mb = compose_pose(&tf.pose, &p);
                    online_enu_traj.push((end_s, map_pose_to_enu(&mb, georef)));
                }
            }
        }

        if scan_count % 400 == 0 {
            println!(
                "  scan {:4} (t={:5.1}s) | wall={:5.1}s | acc={}/{} | state={:?}",
                scan_count,
                end_s - t_seq0,
                t0_wall.elapsed().as_secs_f64(),
                accepted,
                scan_count,
                out_map.state
            );
        }
    }

    println!(
        "=== STREAM DONE in {:.1}s | scans={} accepted={} ({:.1}%) ===",
        t0_wall.elapsed().as_secs_f64(),
        scan_count,
        accepted,
        100.0 * accepted as f64 / scan_count.max(1) as f64
    );
    write_tum(&out_dir.join("traj_lio_imu.txt"), &raw_odom_traj);
    write_tum(&out_dir.join("traj_online_map_imu.txt"), &online_map_traj);
    if !online_enu_traj.is_empty() {
        write_tum(&out_dir.join("traj_online_enu_imu.txt"), &online_enu_traj);
    }
    if realtime_only {
        return;
    }

    // Save raw map + run offline PGO (same production SaveMap pipeline)
    let raw_map_dir = out_dir.join("raw_map");
    let opt_map_dir = out_dir.join("opt_map");
    let _ = fs::remove_dir_all(&raw_map_dir);
    let _ = fs::remove_dir_all(&opt_map_dir);
    fs::create_dir_all(&raw_map_dir).unwrap();
    let save_res = map_backend.save_map(raw_map_dir.join("map.pcd").to_str().unwrap());
    println!("save_map: ok={} msg={}", save_res.ok, save_res.message);
    if !save_res.ok {
        return;
    }

    let raw_kfs = read_poses(&raw_map_dir.join("poses.raw.txt"))
        .or_else(|_| read_poses(&raw_map_dir.join("poses.txt")))
        .expect("read raw keyframes");
    let priors_path = raw_map_dir.join(GNSS_PRIORS_FILENAME);
    let priors = if priors_path.is_file() {
        read_gnss_priors_txt(&priors_path).unwrap_or_default()
    } else {
        Vec::new()
    };
    let raw_georef = read_georef_json(&raw_map_dir.join(GEOREF_FILENAME)).ok();
    println!(
        "Saved map: {} keyframes, {} gnss_priors, georef={}",
        raw_kfs.len(),
        priors.len(),
        raw_georef.is_some()
    );

    let map_files = opt_map::files(&raw_map_dir, Some(&opt_map_dir));
    let t_pgo = Instant::now();
    let assembly = assemble_pose_graph_constraints(&map_files, &LtMapOptLoopOptions::default());
    println!(
        "PGO assembly: ready={} seq={} loop={} code={} msg={}",
        assembly.ready, assembly.sequential_count, assembly.loop_count, assembly.code, assembly.message
    );

    // Build sequential edges from raw LTLIO chain + Cauchy long-range loops
    let mut constraints: Vec<LtMapOptEdge> = Vec::new();
    for i in 0..raw_kfs.len().saturating_sub(1) {
        let rel = between_poses(raw_kfs[i].pose, raw_kfs[i + 1].pose);
        let mut info = [0.0_f64; 21];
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
        if edge.to_index.abs_diff(edge.from_index) > 10 {
            edge.robust_kernel = LT_MAP_OPT_KERNEL_CAUCHY;
            edge.robust_delta = 1.5;
            constraints.push(edge);
            added_loops += 1;
        }
    }
    println!(
        "PGO graph: seq={} + cauchy_loops={} + gnss_priors={}",
        raw_kfs.len().saturating_sub(1),
        added_loops,
        priors.len()
    );

    let ts_txt = fs::read_to_string(raw_map_dir.join("keyframes.timestamps.txt")).unwrap_or_default();
    let kf_ts: Vec<f64> = ts_txt
        .lines()
        .filter_map(|l| l.split_whitespace().nth(1)?.parse::<f64>().ok())
        .collect();

    let interpolate_kf_traj = |target_kfs: &[lingtu_map_opt_core::cloud_io::Keyframe],
                               georef: Option<&MapGeoRef>|
     -> (Vec<(f64, Pose3d)>, Vec<(f64, Pose3d)>) {
        let mut out_map = Vec::with_capacity(raw_odom_traj.len());
        let mut out_enu = Vec::with_capacity(raw_odom_traj.len());
        if kf_ts.len() == target_kfs.len() && raw_kfs.len() == target_kfs.len() {
            let mut ki = 0usize;
            for &(ts, raw_p) in &raw_odom_traj {
                while ki + 1 < kf_ts.len() && kf_ts[ki + 1] <= ts {
                    ki += 1;
                }
                let delta = compose_pose(
                    &lt_to_pose(target_kfs[ki].pose),
                    &invert_pose(&lt_to_pose(raw_kfs[ki].pose)),
                );
                let opt_p = compose_pose(&delta, &raw_p);
                out_map.push((ts, opt_p));
                if let Some(g) = georef {
                    out_enu.push((ts, map_pose_to_enu(&opt_p, g)));
                }
            }
        }
        (out_map, out_enu)
    };

    let has_priors = !priors.is_empty();
    let (base_kfs, opt_georef) = if added_loops == 0 && !has_priors {
        println!("No loops or GNSS priors: copying raw LIO as PGO baseline.");
        write_tum(&out_dir.join("traj_offline_map_imu.txt"), &raw_odom_traj);
        (raw_kfs.clone(), raw_georef.clone())
    } else {
        let opt_res = optimize_map(
            &map_files,
            &OptimizeOptions {
                geometric_constraints: constraints,
                gnss_priors: priors,
                georef: raw_georef,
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
        if !opt_res.ok {
            return;
        }
        let opt_kfs = read_poses(&opt_map_dir.join("poses.txt")).expect("read opt poses");
        let opt_georef = read_georef_json(&opt_map_dir.join(GEOREF_FILENAME)).ok();
        let (offline_map, offline_enu) = interpolate_kf_traj(&opt_kfs, opt_georef.as_ref());
        write_tum(&out_dir.join("traj_offline_map_imu.txt"), &offline_map);
        if let Some(g) = opt_georef.as_ref() {
            write_tum(&out_dir.join("traj_offline_enu_imu.txt"), &offline_enu);
            let orig_json = format!(
                "[{:.9}, {:.9}, {:.6}]\n",
                g.origin_lat_deg, g.origin_lon_deg, g.origin_alt_m
            );
            fs::write(out_dir.join("enu_origin.json"), orig_json).unwrap();
            println!(
                "Optimized georef: origin=({:.7},{:.7},{:.3}) yaw={:.3}deg rms={:.4}m samples={}",
                g.origin_lat_deg,
                g.origin_lon_deg,
                g.origin_alt_m,
                g.yaw_enu_to_map_rad.to_degrees(),
                g.rms_m,
                g.sample_count
            );
        }
        (opt_kfs, opt_georef)
    };

    // Run BALM2 multi-scale voxel LiDAR Bundle Adjustment only when loop closures or GNSS priors
    // constrain global drift; unconstrained open-loop BA can slide in degenerate corridors/stairs.
    if base_kfs.len() >= 2 && (added_loops > 0 || has_priors) {
        let patches_dir = raw_map_dir.join("patches");
        let clouds_local: Vec<_> = base_kfs
            .iter()
            .map(|kf| read_point_cloud(&patches_dir.join(&kf.patch_name)).expect("read patch"))
            .collect();
        let t_ba = Instant::now();
        match run_lidar_ba(&base_kfs, &clouds_local, &LidarBaConfig::default()) {
            Ok((ba_kfs, ba_rep)) => {
                println!(
                    "BALM2 BA ({:.2}s): conv={} iters={} voxels={} (ground={}) rmse={:.4}m -> {:.4}m",
                    t_ba.elapsed().as_secs_f64(),
                    ba_rep.converged,
                    ba_rep.iterations,
                    ba_rep.voxel_count,
                    ba_rep.ground_voxel_count,
                    ba_rep.mean_plane_rmse_before_m,
                    ba_rep.mean_plane_rmse_after_m,
                );
                let (ba_map, ba_enu) = interpolate_kf_traj(&ba_kfs, opt_georef.as_ref());
                write_tum(&out_dir.join("traj_offline_ba_imu.txt"), &ba_map);
                if opt_georef.is_some() {
                    write_tum(&out_dir.join("traj_offline_ba_enu_imu.txt"), &ba_enu);
                }
            }
            Err(e) => println!("BALM2 BA skipped: {e}"),
        }
    }
}
