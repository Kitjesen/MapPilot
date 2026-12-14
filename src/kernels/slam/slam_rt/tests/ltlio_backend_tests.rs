#![forbid(unsafe_code)]

//! End-to-end unit and integration tests for the pure-Rust LTLIO SLAM backend,
//! IMU/LiDAR frontend, online loop archive, MapIcp, NativeRelocalizer, and mode switches.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use lingtu_slam_core::math::{mat3_vec, quat_wxyz_to_rot};
use lingtu_slam_core::reloc_core::{pose_to_matrix, LtSlamPose3d};
use lingtu_slam_rt::distance::TravelDistance;
use lingtu_slam_rt::frames::resolve_map_frames;
use lingtu_slam_rt::imu_process::{ImuConfig, ImuProcess, RawImu};
use lingtu_slam_rt::ltlio_backend::LtlioBackend;
use lingtu_slam_rt::ltlio_frontend::LtlioFrontendConfig;
use lingtu_slam_rt::manual_relocalization::ManualRelocalization;
use lingtu_slam_rt::map_chunks::ChunkPoint;
use lingtu_slam_rt::map_icp::{MapIcp, MapIcpConfig};
use lingtu_slam_rt::mode_switch::{execute_slam_mode_command, SlamModeRuntimeState};
use lingtu_slam_rt::native_relocalizer::{GlobalLocalizationResult, GlobalLocalizer};
use lingtu_slam_rt::relocalization_gate::RelocalizationGateConfig;
use lingtu_slam_rt::semantic_map_client::{
    write_semantic_map_binary_atomic, SemanticMapBinaryChunk, SEMANTIC_MAP_ARTIFACT_FILENAME,
};
use lingtu_slam_rt::types::{
    ImuSample, LidarFrame, PointXyzit, Pose3d, RelocalizationSearch, SlamBackend, SlamConfig,
    SlamMode, SlamState,
};
use serde_json::Value;

static TEST_DIR_SEQ: AtomicUsize = AtomicUsize::new(0);

fn temp_dir(prefix: &str) -> PathBuf {
    let seq = TEST_DIR_SEQ.fetch_add(1, Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let dir = std::env::temp_dir().join(format!("{prefix}-{}-{nanos}-{seq}", std::process::id()));
    fs::create_dir_all(&dir).expect("create temp test dir");
    dir
}

fn yaw_to_quat(yaw: f64) -> (f64, f64, f64, f64) {
    let half = 0.5 * yaw;
    (0.0, 0.0, half.sin(), half.cos())
}

fn pose_yaw(p: &Pose3d) -> f64 {
    (2.0 * (p.qw * p.qz + p.qx * p.qy)).atan2(1.0 - 2.0 * (p.qy * p.qy + p.qz * p.qz))
}

fn wrap_angle(mut a: f64) -> f64 {
    while a > std::f64::consts::PI {
        a -= 2.0 * std::f64::consts::PI;
    }
    while a < -std::f64::consts::PI {
        a += 2.0 * std::f64::consts::PI;
    }
    a
}

/// Builds a rich asymmetric 3D room (4 walls, floor, ceiling, and an off-center
/// structural L-pillar) in world coordinates so all 6 DoF are strongly observable.
fn build_synthetic_room_world() -> Vec<[f64; 3]> {
    let mut pts = Vec::new();
    let step = 0.25_f64;

    // Floor (z = -0.5) and ceiling (z = 2.5)
    let mut x = -4.0;
    while x <= 4.0 + 1e-6 {
        let mut y = -3.5;
        while y <= 3.5 + 1e-6 {
            pts.push([x, y, -0.5]);
            pts.push([x, y, 2.5]);
            y += step;
        }
        x += step;
    }

    // Front/back walls (x = -4.0, x = +4.0)
    let mut y = -3.5;
    while y <= 3.5 + 1e-6 {
        let mut z = -0.5;
        while z <= 2.5 + 1e-6 {
            pts.push([-4.0, y, z]);
            pts.push([4.0, y, z]);
            z += step;
        }
        y += step;
    }

    // Left/right walls (y = -3.5, y = +3.5)
    let mut x = -4.0;
    while x <= 4.0 + 1e-6 {
        let mut z = -0.5;
        while z <= 2.5 + 1e-6 {
            pts.push([x, -3.5, z]);
            pts.push([x, 3.5, z]);
            z += step;
        }
        x += step;
    }

    // Off-center interior pillar at x in [1.8, 2.4], y in [1.2, 2.0] to break symmetry.
    let mut z = -0.5;
    while z <= 2.5 + 1e-6 {
        let mut px = 1.8;
        while px <= 2.4 + 1e-6 {
            pts.push([px, 1.2, z]);
            pts.push([px, 2.0, z]);
            px += 0.2;
        }
        let mut py = 1.2;
        while py <= 2.0 + 1e-6 {
            pts.push([1.8, py, z]);
            pts.push([2.4, py, z]);
            py += 0.2;
        }
        z += 0.2;
    }

    pts
}

/// Transforms world room points into a synthetic Livox-tagged LiDAR frame as
/// observed from `robot_pose` (assuming identity `imu_from_lidar`).
fn observe_room_frame(
    world_pts: &[[f64; 3]],
    robot_pose: &Pose3d,
    stamp_s: f64,
    scan_duration_ns: i64,
) -> LidarFrame {
    let r_wb = quat_wxyz_to_rot([robot_pose.qw, robot_pose.qx, robot_pose.qy, robot_pose.qz])
        .expect("valid pose quat");
    let mut points = Vec::with_capacity(world_pts.len() + 1);
    // Point 0 is skipped by default Livox intake (`skip_first = true`).
    points.push(PointXyzit {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        intensity: 0.0,
        offset_time_ns: 0,
        line: 0,
        tag: 0x00,
    });

    let count = world_pts.len().max(1);
    for (idx, w) in world_pts.iter().enumerate() {
        let dx = w[0] - robot_pose.x;
        let dy = w[1] - robot_pose.y;
        let dz = w[2] - robot_pose.z;
        // p_body = R_wb^T * (p_world - t_wb)
        let bx = r_wb[0][0] * dx + r_wb[1][0] * dy + r_wb[2][0] * dz;
        let by = r_wb[0][1] * dx + r_wb[1][1] * dy + r_wb[2][1] * dz;
        let bz = r_wb[0][2] * dx + r_wb[1][2] * dy + r_wb[2][2] * dz;
        let offset_ns = if scan_duration_ns > 0 {
            ((idx as i64) * scan_duration_ns) / (count as i64)
        } else {
            0
        };
        points.push(PointXyzit {
            x: bx as f32,
            y: by as f32,
            z: bz as f32,
            intensity: 42.0,
            offset_time_ns: offset_ns,
            line: (idx % 6) as u8,
            tag: 0x00,
        });
    }

    LidarFrame {
        stamp_s,
        frame_id: "lidar".to_owned(),
        points,
    }
}

fn make_fast_frontend_config() -> LtlioFrontendConfig {
    let mut cfg = LtlioFrontendConfig::default();
    cfg.imu.imu_init_samples = 20;
    cfg.imu.acc_scale = 1.0;
    cfg.blind_m = 0.2;
    cfg.max_range_m = 30.0;
    cfg.scan_resolution = 0.2;
    cfg.map_resolution = 0.2;
    cfg.ikd_map.default_map_resolution = 0.2;
    cfg.init_lidar_accum_frames = 3;
    cfg.use_deskew = true;
    cfg.zupt_enabled = true;
    cfg
}

fn make_test_backend() -> LtlioBackend {
    let mut backend = LtlioBackend::new();
    backend.configure(&SlamConfig::default());
    backend.configure_frontend(make_fast_frontend_config());
    backend.set_relocalization_gate_config(RelocalizationGateConfig {
        max_fitness: 0.25,
        min_inliers: 30,
        min_evaluated_points: 30,
        max_pos_cov_trace: 1.0,
        ..RelocalizationGateConfig::default()
    });
    backend.set_track_gate_config(RelocalizationGateConfig {
        max_fitness: 0.25,
        min_inliers: 30,
        min_evaluated_points: 30,
        max_pos_cov_trace: 1.0,
        max_alignment_translation_m: 0.25,
        max_alignment_yaw_rad: 5.0_f64.to_radians(),
        max_alignment_tilt_rad: 5.0_f64.to_radians(),
        require_alignment_degeneracy_metrics: true,
    });
    backend
}

fn feed_static_imu_range(
    backend: &mut dyn SlamBackend,
    start_s: f64,
    count: usize,
    dt_s: f64,
    acc_z: f64,
) {
    for i in 0..count {
        let s = ImuSample {
            stamp_s: start_s + (i as f64) * dt_s,
            ax: 0.0,
            ay: 0.0,
            az: acc_z,
            gx: 0.0,
            gy: 0.0,
            gz: 0.0,
            ..ImuSample::default()
        };
        assert!(backend.feed_imu(&s).ok);
    }
}

// ============================================================================
// 1. IMU Initialization, Acceleration Scaling, Gravity Alignment & Spike Filter
// ============================================================================

#[test]
fn imu_init_and_accel_scale() {
    // Mid360-style g-unit accelerometer with acc_scale = 9.91.
    let mut cfg = ImuConfig::default();
    cfg.imu_init_samples = 20;
    cfg.acc_scale = 9.91;
    cfg.static_acc_thresh = 0.25;
    cfg.static_gyro_thresh = 0.05;

    let mut imu = ImuProcess::new(cfg);
    // Inject noisy motion first: static variance check must reject initialization.
    for i in 0..20 {
        let wobble = if i % 2 == 0 { 0.2 } else { -0.2 };
        let ok = imu.add_imu_data(RawImu {
            stamp_s: i as f64 * 0.005,
            acc: [wobble, 0.0, 1.0],
            gyr: [0.01, -0.02, 0.03],
        });
        assert!(!ok);
    }
    assert!(!imu.is_initialized());

    // Now feed 20 quiet tilted samples (30 deg pitch): gravity alignment must align
    // R_wb * (scaled_acc) + g = 0 and estimate gyro bias accurately.
    let tilt = 30.0_f64.to_radians();
    let raw_acc = [tilt.sin(), 0.0, tilt.cos()];
    let raw_gyr = [0.015, -0.025, 0.005];
    let mut t = 1.0;
    for _ in 0..20 {
        let ready = imu.add_imu_data(RawImu {
            stamp_s: t,
            acc: raw_acc,
            gyr: raw_gyr,
        });
        t += 0.005;
        if ready {
            break;
        }
    }
    assert!(imu.is_initialized());
    assert!((imu.gravity_norm() - 9.91).abs() < 1e-6);

    let state = imu.latest_state().expect("init state");
    assert!((state.bw[0] - raw_gyr[0]).abs() < 1e-9);
    assert!((state.bw[1] - raw_gyr[1]).abs() < 1e-9);
    assert!((state.bw[2] - raw_gyr[2]).abs() < 1e-9);
    let r_wb = quat_wxyz_to_rot(state.q_wxyz).expect("valid quat");
    let scaled_acc = [
        raw_acc[0] * cfg.acc_scale,
        raw_acc[1] * cfg.acc_scale,
        raw_acc[2] * cfg.acc_scale,
    ];
    let net = mat3_vec(&r_wb, scaled_acc);
    assert!((net[0] + state.g[0]).abs() < 1e-6);
    assert!((net[1] + state.g[1]).abs() < 1e-6);
    assert!((net[2] + state.g[2]).abs() < 1e-6);

    // Propagate stationary samples + inject a single huge gyro spike: spike is suppressed.
    for i in 0..20 {
        let gyr = if i == 10 {
            [50.0, -40.0, 30.0]
        } else {
            raw_gyr
        };
        assert!(imu.add_imu_data(RawImu {
            stamp_s: t,
            acc: raw_acc,
            gyr,
        }));
        t += 0.005;
    }
    let after = imu.latest_state().expect("propagated state");
    assert!(
        (after.p[0].hypot(after.p[1]).hypot(after.p[2])) < 1e-3,
        "stationary scaled IMU should not drift: {:?}",
        after.p
    );

    // Verify interpolation and state replacement re-integration.
    let mid_t = 1.12;
    let mut mid_state = imu.get_state_at_t(mid_t).expect("mid state");
    mid_state.p[0] += 0.5;
    assert!(imu.set_state_at_t(mid_t, mid_state, false));
    let shifted = imu.latest_state().expect("reintegrated state");
    assert!((shifted.p[0] - 0.5).abs() < 1e-3);

    let poses = imu
        .get_imu_poses_for_scan(1.10, 1.18)
        .expect("deskew imu poses");
    assert!(poses.len() >= 3);
    assert!((poses.first().unwrap().offset_time - 0.0).abs() < 1e-9);
    assert!((poses.last().unwrap().offset_time - 0.08).abs() < 1e-6);
}

// ============================================================================
// 2. Synthetic 3D Room LiDAR + IMU Tracking & Localizability Diagnostics
// ============================================================================

#[test]
fn synthetic_room_tracking() {
    let world_pts = build_synthetic_room_world();
    let mut backend = make_test_backend();

    // Initialize IMU at rest for 0.25s (50 samples @ 200 Hz).
    let g = 9.80665;
    feed_static_imu_range(&mut backend, 0.0, 50, 0.005, g);
    assert!(backend.frontend().is_imu_initialized());

    // 4 stationary scans to build initial IkdMap (`init_lidar_accum_frames = 3`).
    let mut t = 0.25;
    let origin = Pose3d::default();
    for _ in 0..4 {
        feed_static_imu_range(&mut backend, t, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &origin, t, 90_000_000);
        assert!(backend.process_lidar(&frame).ok);
        t += 0.10;
    }
    assert!(backend.frontend().is_map_ready());
    let initial_map_pts = backend.frontend().ikd_map_point_count();
    assert!(
        initial_map_pts > 200,
        "expected IkdMap growth, got {initial_map_pts}"
    );

    // Move smoothly along +X (0 -> 1.2 m) with gentle yaw (+0.15 rad) over 12 scans.
    let total_steps = 12usize;
    let total_dx = 1.2_f64;
    let total_dyaw = 0.15_f64;
    let step_dt = 0.10_f64;
    let vx = total_dx / (total_steps as f64 * step_dt);
    let wz = total_dyaw / (total_steps as f64 * step_dt);

    let mut true_pose = origin;
    for step in 1..=total_steps {
        let frac = (step as f64) / (total_steps as f64);
        let target_x = total_dx * frac;
        let target_yaw = total_dyaw * frac;
        let (qx, qy, qz, qw) = yaw_to_quat(target_yaw);
        true_pose = Pose3d {
            x: target_x,
            y: 0.0,
            z: 0.0,
            qx,
            qy,
            qz,
            qw,
        };

        // Feed 20 IMU samples across this 100 ms scan with slight forward acceleration pulse
        // on step 1 to seed velocity, then cruise with matching yaw rate.
        let ax_pulse = if step == 1 { vx / step_dt } else { 0.0 };
        for k in 0..20 {
            let s = ImuSample {
                stamp_s: t + (k as f64) * 0.005,
                ax: ax_pulse,
                ay: 0.0,
                az: g,
                gx: 0.0,
                gy: 0.0,
                gz: wz,
                ..ImuSample::default()
            };
            assert!(backend.process_imu(&s).ok);
        }

        let frame = observe_room_frame(&world_pts, &true_pose, t, 90_000_000);
        assert!(backend.process_lidar(&frame).ok);
        t += step_dt;
    }

    let out = backend.outputs();
    assert_eq!(out.state, SlamState::Tracking);
    assert!(out.localization_quality > 0.0);
    assert!(out.registered_cloud_body.is_some());
    assert!(!out.registered_cloud_body.as_ref().unwrap().points.is_empty());
    assert!(out.map_cloud_map.is_some());
    assert!(backend.frontend().ikd_map_point_count() >= initial_map_pts);

    let est = out.odometry_odom_body.expect("odom pose");
    let pos_err = ((est.x - true_pose.x).powi(2)
        + (est.y - true_pose.y).powi(2)
        + (est.z - true_pose.z).powi(2))
    .sqrt();
    let yaw_err = wrap_angle(pose_yaw(&est) - total_dyaw).abs();
    assert!(
        pos_err < 0.20,
        "odometry position error too large: {pos_err:.4} m (est={est:?}, true={true_pose:?})"
    );
    assert!(
        yaw_err < 0.10,
        "odometry yaw error too large: {yaw_err:.4} rad"
    );

    // Localizability JSON contract check.
    let diag_json = backend.geometry_diagnostics_json();
    let parsed: Value = serde_json::from_str(&diag_json).expect("valid geometry JSON");
    assert_eq!(parsed["available"], true);
    assert_eq!(parsed["detected"], false);
    assert_eq!(parsed["direction_frame"], "imu");
    assert_eq!(parsed["eigenvalues"].as_array().unwrap().len(), 6);
    assert!(parsed["condition_number"].as_f64().unwrap().is_finite());
}

// ============================================================================
// 3. Full Save -> Load -> Relocalize (Manual + Saved Pose + Global Hook) -> Track
// ============================================================================

struct MockGlobalLocalizer {
    has_map: bool,
    hint_pose: Pose3d,
}

impl GlobalLocalizer for MockGlobalLocalizer {
    fn available(&self) -> bool {
        true
    }

    fn set_map(&mut self, points: &[ChunkPoint]) -> Result<(), String> {
        self.has_map = !points.is_empty();
        Ok(())
    }

    fn has_map(&self) -> bool {
        self.has_map
    }

    fn localize(
        &self,
        _scan_body: &[ChunkPoint],
        _body_to_level_row_major: &[f64; 9],
    ) -> GlobalLocalizationResult {
        let mat = pose_to_matrix(&LtSlamPose3d {
            x: self.hint_pose.x,
            y: self.hint_pose.y,
            z: self.hint_pose.z,
            qx: self.hint_pose.qx,
            qy: self.hint_pose.qy,
            qz: self.hint_pose.qz,
            qw: self.hint_pose.qw,
        });
        GlobalLocalizationResult {
            success: true,
            pose_col_major: mat,
            score_percentage: 0.95,
            elapsed_ms: 4.2,
            message: "mock_bbs3d_hit".to_owned(),
        }
    }
}

#[test]
fn save_load_relocalize_track_roundtrip() {
    let dir = temp_dir("lingtu-ltlio-roundtrip");
    let map_dir = dir.join("room_map");
    let map_pcd = map_dir.join("map.pcd");
    let world_pts = build_synthetic_room_world();
    let g = 9.80665;

    // 1) Map the room with LtlioBackend and save all map artifacts + pre-warm `.chunks/`.
    // Hold stationary at the world origin during the 3-frame initial map accumulation so
    // the saved `map` frame is anchored exactly to world origin `(0, 0, 0)`, then traverse.
    let mut mapper = make_test_backend();
    mapper.set_chunking_params(4.0, 200);
    feed_static_imu_range(&mut mapper, 0.0, 40, 0.005, g);
    let mut t = 0.20;
    for _ in 0..3 {
        feed_static_imu_range(&mut mapper, t, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &Pose3d::default(), t, 0);
        assert!(mapper.process_lidar(&frame).ok);
        t += 0.10;
    }
    assert!(mapper.frontend().is_map_ready());
    for step in 0..5 {
        let p = Pose3d::translation(step as f64 * 0.15, 0.0, 0.0);
        feed_static_imu_range(&mut mapper, t, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &p, t, 0);
        assert!(mapper.process_lidar(&frame).ok);
        t += 0.10;
    }

    let save_st = mapper.save_map(map_pcd.to_str().unwrap());
    assert!(save_st.ok, "save_map failed: {}", save_st.message);

    // Verify all expected persistent artifacts were written.
    for rel in [
        "map.pcd",
        "poses.txt",
        "poses.raw.txt",
        "trajectory.txt",
        "trajectory.raw.txt",
        "keyframes.timestamps.txt",
        "patch_bundle.manifest",
        "scan_origin.txt",
        "sam_loops.json",
        "map_optimization.json",
        "mapping_state.yaml",
        "patches/patch_000000.pcd",
        ".chunks/manifest.bin",
    ] {
        assert!(
            map_dir.join(rel).is_file(),
            "missing saved artifact: {rel}"
        );
    }

    // Also test async save into a second directory.
    let async_pcd = dir.join("room_map_async").join("map.pcd");
    assert!(mapper.start_save_map_async(async_pcd.to_str().unwrap()).ok);
    let mut async_save_done = None;
    for _ in 0..200 {
        if let Some(st) = mapper.poll_save_map_async() {
            async_save_done = Some(st);
            break;
        }
        thread::sleep(Duration::from_millis(5));
    }
    assert!(
        async_save_done.as_ref().is_some_and(|s| s.ok),
        "async save_map failed: {async_save_done:?}"
    );
    assert!(async_pcd.is_file());

    // 2) Start fresh localization backend at true robot pose (0.6, 0.2, 0.0, yaw=0.1).
    let (tqx, tqy, tqz, tqw) = yaw_to_quat(0.10);
    let true_loc_pose = Pose3d {
        x: 0.6,
        y: 0.2,
        z: 0.0,
        qx: tqx,
        qy: tqy,
        qz: tqz,
        qw: tqw,
    };

    let mut loc = make_test_backend();
    loc.set_chunking_params(20.0, 50_000);
    let start_st = loc.start_localization(map_pcd.to_str().unwrap());
    assert!(start_st.ok, "start_localization failed: {}", start_st.message);
    assert!(loc.outputs().map_loaded);
    assert_eq!(loc.state(), SlamState::Localizing);

    feed_static_imu_range(&mut loc, 10.0, 40, 0.005, g);
    let mut lt = 10.20;
    for _ in 0..4 {
        feed_static_imu_range(&mut loc, lt, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &true_loc_pose, lt, 0);
        assert!(loc.process_lidar(&frame).ok);
        lt += 0.10;
    }
    assert!(
        loc.outputs().map_odom_tf.is_none() && loc.outputs().map_cloud_map.is_none(),
        "map_cloud_map must stay None while map_odom_tf is missing"
    );
    assert!(loc.outputs().registered_cloud_body.is_some());

    // 2a) Manual seeded relocalization with perturbed initial guess (+0.22 m, -0.18 m, +5 deg).
    let (gqx, gqy, gqz, gqw) = yaw_to_quat(0.10 + 5.0_f64.to_radians());
    let perturbed_seed = Pose3d {
        x: true_loc_pose.x + 0.22,
        y: true_loc_pose.y - 0.18,
        z: 0.0,
        qx: gqx,
        qy: gqy,
        qz: gqz,
        qw: gqw,
    };
    let reloc_st = loc.relocalize(Some(&perturbed_seed), RelocalizationSearch::Automatic);
    assert!(reloc_st.ok, "seeded relocalize failed: {}", reloc_st.message);
    let loc_out = loc.outputs();
    assert_eq!(loc_out.state, SlamState::Tracking);
    assert_eq!(loc_out.relocalization_engine, "seeded_gicp");
    assert!(loc_out.map_odom_tf.is_some());
    assert!(loc_out.map_cloud_map.is_some());
    let map_body = loc_out.relocalization_map_body.expect("relocalized body pose");
    let seed_err = ((map_body.x - true_loc_pose.x).powi(2)
        + (map_body.y - true_loc_pose.y).powi(2)
        + (map_body.z - true_loc_pose.z).powi(2))
    .sqrt();
    assert!(
        seed_err < 0.15,
        "manual seed relocalization residual too high: {seed_err:.4} m (got {map_body:?})"
    );

    // 2b) Periodic drift refinement via `track_against_map()`.
    let track_st = loc.track_against_map();
    assert!(track_st.ok, "track_against_map failed: {}", track_st.message);
    assert_eq!(loc.outputs().relocalization_engine, "icp_refine");

    // 2c) Async manual relocalization worker.
    assert!(
        loc.start_relocalize_async(Some(&perturbed_seed), RelocalizationSearch::Automatic)
            .ok
    );
    let mut async_reloc_done = None;
    for _ in 0..200 {
        if let Some(st) = loc.poll_relocalize_async() {
            async_reloc_done = Some(st);
            break;
        }
        thread::sleep(Duration::from_millis(5));
    }
    assert!(
        async_reloc_done.as_ref().is_some_and(|s| s.ok),
        "async relocalize failed: {async_reloc_done:?}"
    );

    // 2d) Saved-pose candidate global relocalization near the saved start pose `(0, 0, 0)`.
    let mut saved_loc = make_test_backend();
    saved_loc.set_chunking_params(20.0, 50_000);
    assert!(saved_loc.start_localization(map_pcd.to_str().unwrap()).ok);
    feed_static_imu_range(&mut saved_loc, 20.0, 40, 0.005, g);
    let mut st_t = 20.20;
    let near_saved = Pose3d::translation(0.10, -0.08, 0.0);
    for _ in 0..4 {
        feed_static_imu_range(&mut saved_loc, st_t, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &near_saved, st_t, 0);
        assert!(saved_loc.process_lidar(&frame).ok);
        st_t += 0.10;
    }
    let global_saved = saved_loc.relocalize(None, RelocalizationSearch::Global);
    assert!(
        global_saved.ok,
        "saved-pose global relocalize failed: {}",
        global_saved.message
    );
    assert_eq!(saved_loc.outputs().relocalization_engine, "saved_pose_icp");

    // 2e) Phase 2 GlobalLocalizer hook (`bbs3d_gicp` path) at a pose far from saved endpoints.
    let far_true = Pose3d::translation(-1.2, 1.0, 0.0);
    let mock_hint = Pose3d::translation(-1.15, 0.96, 0.0);
    let mut gl_loc = LtlioBackend::with_global_localizer(Box::new(MockGlobalLocalizer {
        has_map: false,
        hint_pose: mock_hint,
    }));
    gl_loc.configure(&SlamConfig::default());
    gl_loc.configure_frontend(make_fast_frontend_config());
    gl_loc.set_chunking_params(20.0, 50_000);
    gl_loc.set_relocalization_gate_config(RelocalizationGateConfig {
        max_fitness: 0.25,
        min_inliers: 30,
        min_evaluated_points: 30,
        max_pos_cov_trace: 1.0,
        ..RelocalizationGateConfig::default()
    });
    assert!(gl_loc.start_localization(map_pcd.to_str().unwrap()).ok);
    assert!(gl_loc.outputs().global_relocalization_supported);
    feed_static_imu_range(&mut gl_loc, 30.0, 40, 0.005, g);
    let mut gl_t = 30.20;
    for _ in 0..4 {
        feed_static_imu_range(&mut gl_loc, gl_t, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &far_true, gl_t, 0);
        assert!(gl_loc.process_lidar(&frame).ok);
        gl_t += 0.10;
    }
    let gl_st = gl_loc.relocalize(None, RelocalizationSearch::Global);
    assert!(gl_st.ok, "global localizer hook failed: {}", gl_st.message);
    assert_eq!(gl_loc.outputs().relocalization_engine, "bbs3d_gicp");
    let gl_body = gl_loc
        .outputs()
        .relocalization_map_body
        .expect("global map body");
    assert!((gl_body.x - far_true.x).hypot(gl_body.y - far_true.y) < 0.15);

    let _ = fs::remove_dir_all(&dir);
}

// ============================================================================
// 4. Mode Switching and Restore Mapping Orchestration
// ============================================================================

#[test]
fn mode_switches_and_restore_mapping() {
    let dir = temp_dir("lingtu-ltlio-modes");
    let map_pcd = dir.join("saved").join("map.pcd");
    let world_pts = build_synthetic_room_world();
    let g = 9.80665;

    let mut backend = make_test_backend();
    // Odometry-only -> Mapping -> Pause -> Resume -> Save -> Localization -> Restore
    assert!(backend.start_odometry().ok);
    assert_eq!(backend.outputs().global_map_state, "odometry_only");

    assert!(backend.start_mapping().ok);
    feed_static_imu_range(&mut backend, 0.0, 40, 0.005, g);
    let mut t = 0.20;
    for step in 0..5 {
        let p = Pose3d::translation(step as f64 * 0.12, 0.0, 0.0);
        feed_static_imu_range(&mut backend, t, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &p, t, 0);
        assert!(backend.process_lidar(&frame).ok);
        t += 0.10;
    }
    let kf_before_pause = backend.online_loop().keyframe_count();
    assert!(kf_before_pause >= 1);

    assert!(backend.pause_mapping(true).ok);
    assert_eq!(backend.outputs().global_map_state, "paused");
    feed_static_imu_range(&mut backend, t, 20, 0.005, g);
    let frame = observe_room_frame(&world_pts, &Pose3d::translation(1.5, 0.0, 0.0), t, 0);
    assert!(backend.process_lidar(&frame).ok);
    assert_eq!(backend.online_loop().keyframe_count(), kf_before_pause);

    assert!(backend.resume_mapping().ok);
    assert!(backend.save_map(map_pcd.to_str().unwrap()).ok);

    // Mode-switch orchestration over LtlioBackend: restore_mapping -> relocalize -> resume Mapping.
    let mut restored = make_test_backend();
    let mut manual = ManualRelocalization::new();
    let mut mode_state = SlamModeRuntimeState::default();
    let mut travel = TravelDistance::new();
    let restore_res = execute_slam_mode_command(
        &mut restored,
        &mut manual,
        &mut mode_state,
        "restore_mapping",
        map_pcd.to_str().unwrap(),
        false,
        false,
    );
    assert!(
        restore_res.status.ok,
        "restore_mapping failed: {}",
        restore_res.status.message
    );
    assert_eq!(mode_state.runtime_mode, SlamMode::Localization);
    assert!(mode_state.resume_after_alignment);

    feed_static_imu_range(&mut restored, 50.0, 40, 0.005, g);
    let mut st = 50.20;
    for _ in 0..4 {
        feed_static_imu_range(&mut restored, st, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &Pose3d::default(), st, 0);
        assert!(restored.feed_lidar(&frame).ok);
        travel.update(&restored.outputs());
        st += 0.10;
    }
    assert!(travel.meters().is_some());

    let align_st = restored.relocalize(Some(&Pose3d::default()), RelocalizationSearch::Automatic);
    assert!(
        align_st.ok,
        "restore alignment failed: {}",
        align_st.message
    );
    assert!(restored.set_mode(SlamMode::Mapping, "").ok);
    assert!(restored.pause_mapping(false).ok);
    mode_state.runtime_mode = SlamMode::Mapping;
    mode_state.resume_after_alignment = false;
    assert_eq!(mode_state.runtime_mode, SlamMode::Mapping);
    assert!(resolve_map_frames(&restored.outputs(), &Pose3d::default()).body.is_some());

    let _ = fs::remove_dir_all(&dir);
}

// ============================================================================
// 5. Elevator Mode Transitions & Semantic Map Loading
// ============================================================================

#[test]
fn elevator_transition_smoke() {
    let world_pts = build_synthetic_room_world();
    let g = 9.80665;

    let mut cfg = make_fast_frontend_config();
    cfg.elevator_mode = "manual".to_owned();
    let mut backend = LtlioBackend::new();
    backend.configure(&SlamConfig::default());
    backend.configure_frontend(cfg);

    feed_static_imu_range(&mut backend, 0.0, 40, 0.005, g);
    let mut t = 0.20;
    for _ in 0..4 {
        feed_static_imu_range(&mut backend, t, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &Pose3d::default(), t, 0);
        assert!(backend.process_lidar(&frame).ok);
        t += 0.10;
    }
    assert!(backend.frontend().is_map_ready());
    let map_pts_before = backend.frontend().ikd_map_point_count();

    // Enter elevator transport mode.
    assert!(backend.set_elevator(true).ok);
    feed_static_imu_range(&mut backend, t, 20, 0.005, g);
    let cabin_frame = observe_room_frame(&world_pts, &Pose3d::default(), t, 0);
    assert!(backend.process_lidar(&cabin_frame).ok);
    t += 0.10;

    let riding = backend.outputs();
    assert!(riding.elevator.active);
    assert_eq!(riding.elevator.entries, 1);
    assert_eq!(riding.elevator.exits, 0);
    // While inside elevator, map growth is suppressed while cabin-frame IEKF tracks transport.
    assert_eq!(backend.frontend().ikd_map_point_count(), map_pts_before);

    // Accelerate upward inside the cabin for 1.0 s while LiDAR continues observing cabin walls.
    for _ in 0..10 {
        feed_static_imu_range(&mut backend, t, 20, 0.005, g + 1.0);
        let moving_cabin = observe_room_frame(&world_pts, &Pose3d::default(), t, 0);
        assert!(backend.process_lidar(&moving_cabin).ok);
        t += 0.10;
    }
    let riding_up = backend.outputs();
    assert!(riding_up.elevator.active);
    assert!(riding_up.ltlio_lidar_update.accepted);
    assert!(
        riding_up.elevator.velocity_mps > 0.3 && riding_up.elevator.height_m > 0.1,
        "expected transport state tracking in cabin: {:?}",
        riding_up.elevator
    );
    assert_eq!(backend.frontend().ikd_map_point_count(), map_pts_before);

    // Exit elevator mode: mode_exit commits after IEKF update and inserts exit floor cloud.
    assert!(backend.set_elevator(false).ok);
    feed_static_imu_range(&mut backend, t, 20, 0.005, g);
    let exit_frame = observe_room_frame(&world_pts, &Pose3d::default(), t, 0);
    assert!(backend.process_lidar(&exit_frame).ok);

    let exited = backend.outputs();
    assert!(!exited.elevator.active);
    assert!(exited.ltlio_lidar_update.accepted);
    assert_eq!(exited.elevator.entries, 1);
    assert_eq!(exited.elevator.exits, 1);
    assert!(
        exited.odometry_odom_body.expect("exited odom").z > 0.1,
        "expected folded floor elevation after exit"
    );

    // Auto mode: sustained tight cabin enclosure triggers DoorDetector automatically.
    let mut auto_cfg = make_fast_frontend_config();
    auto_cfg.elevator_mode = "auto".to_owned();
    auto_cfg.door_config.dist_threshold = 2.0;
    auto_cfg.door_config.time_threshold = 0.25;
    auto_cfg.door_config.entry_motion_m = 0.5;
    let mut auto_backend = LtlioBackend::new();
    auto_backend.configure(&SlamConfig::default());
    auto_backend.configure_frontend(auto_cfg);
    feed_static_imu_range(&mut auto_backend, 0.0, 40, 0.005, g);
    let mut at = 0.20;
    for _ in 0..4 {
        feed_static_imu_range(&mut auto_backend, at, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &Pose3d::default(), at, 0);
        assert!(auto_backend.process_lidar(&frame).ok);
        at += 0.10;
    }
    assert!(!auto_backend.outputs().elevator.active);

    // Tight 1.2 m elevator cabin points held for > 0.25 s.
    let mut cabin_pts = Vec::new();
    let mut z = -0.3;
    while z <= 1.2 {
        let mut s = -0.7;
        while s <= 0.7 {
            cabin_pts.push([0.8, s, z]);
            cabin_pts.push([-0.8, s, z]);
            cabin_pts.push([s, 0.8, z]);
            cabin_pts.push([s, -0.8, z]);
            s += 0.2;
        }
        z += 0.25;
    }
    for _ in 0..5 {
        feed_static_imu_range(&mut auto_backend, at, 20, 0.005, g);
        let frame = observe_room_frame(&cabin_pts, &Pose3d::default(), at, 0);
        assert!(auto_backend.process_lidar(&frame).ok);
        at += 0.10;
    }
    assert!(auto_backend.outputs().elevator.active);
    assert_eq!(auto_backend.outputs().elevator.entries, 1);
}

#[test]
fn map_icp_cancel_and_gate_reject() {
    let world_pts = build_synthetic_room_world();
    let map_chunks: Vec<ChunkPoint> = world_pts
        .iter()
        .map(|p| ChunkPoint {
            x: p[0] as f32,
            y: p[1] as f32,
            z: p[2] as f32,
            intensity: 1.0,
        })
        .collect();
    let icp = MapIcp::new(MapIcpConfig::default());
    let gen = icp.set_map_points(&map_chunks).expect("set map points");
    assert_eq!(gen, 1);

    // Pre-cancelled MapIcp returns cancelled immediately without matching.
    icp.cancel();
    let identity = [
        1.0, 0.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0, //
        0.0, 0.0, 0.0, 1.0,
    ];
    let res = icp.verify_seed(&map_chunks[..200], &identity, Some(gen));
    assert!(res.cancelled && !res.ok);
    icp.clear_cancel();

    // Generation mismatch is reported cleanly.
    let stale = icp.verify_seed(&map_chunks[..200], &identity, Some(gen + 99));
    assert!(stale.generation_mismatch && !stale.ok);
}

// Default bounded seed verification accepts ~50% close-range unmapped occlusion around the true pose.
#[test]
fn occluded_seed_passes_verification() {
    let world_pts = build_synthetic_room_world();
    let map_chunks: Vec<ChunkPoint> = world_pts
        .iter()
        .map(|p| ChunkPoint {
            x: p[0] as f32,
            y: p[1] as f32,
            z: p[2] as f32,
            intensity: 1.0,
        })
        .collect();
    let icp = MapIcp::new(MapIcpConfig::default());
    let gen = icp.set_map_points(&map_chunks).expect("set map points");

    let mut occluded_scan = map_chunks.clone();
    // Inject an unmapped close pocket baffle (~45% extra unmatched obstacle points at x = 0.65).
    for iy in -25..=25 {
        for iz in 0..16 {
            occluded_scan.push(ChunkPoint {
                x: 0.65,
                y: (iy as f32) * 0.05,
                z: (iz as f32) * 0.05,
                intensity: 1.0,
            });
        }
    }
    let identity = [
        1.0, 0.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0, //
        0.0, 0.0, 0.0, 1.0,
    ];
    let res = icp.verify_seed(&occluded_scan, &identity, Some(gen));
    assert!(
        res.ok,
        "explicit/bounded seed should verify despite close unmapped pocket occlusion: msg={} overlap={}",
        res.message, res.overlap_inlier_ratio
    );
}

#[test]
fn semantic_map_icp_and_profiles() {
    // 1) SemanticMapClient -> MapIcp loading & generation tracking.
    let dir = temp_dir("lingtu-sem-icp");
    let sem_path = dir.join(SEMANTIC_MAP_ARTIFACT_FILENAME);
    let mut chunk = SemanticMapBinaryChunk {
        generation: 42,
        voxel_size_m: 0.2,
        frame_id: "map".to_owned(),
        taxonomy: "lingtu-room".to_owned(),
        taxonomy_version: 1,
        ..SemanticMapBinaryChunk::default()
    };
    let world_pts = build_synthetic_room_world();
    for (idx, p) in world_pts.iter().take(400).enumerate() {
        chunk.index_x.push(idx as i32);
        chunk.index_y.push(0);
        chunk.index_z.push(0);
        chunk.center_x_m.push(p[0] as f32);
        chunk.center_y_m.push(p[1] as f32);
        chunk.center_z_m.push(p[2] as f32);
        chunk.occupancy_probability.push(0.9);
        chunk.hit_count.push(3);
        chunk.miss_count.push(0);
        chunk.point_count.push(3);
        chunk.mean_x_m.push(p[0] as f32);
        chunk.mean_y_m.push(p[1] as f32);
        chunk.mean_z_m.push(p[2] as f32);
        chunk.covariance_xx.push(0.0);
        chunk.covariance_xy.push(0.0);
        chunk.covariance_xz.push(0.0);
        chunk.covariance_yy.push(0.0);
        chunk.covariance_yz.push(0.0);
        chunk.covariance_zz.push(0.0);
        chunk.dominant_label.push(1);
        chunk.semantic_confidence.push(0.85);
    }
    write_semantic_map_binary_atomic(&sem_path, &chunk).expect("write semantic_map.bin");

    let icp = MapIcp::new(MapIcpConfig::default());
    let (gen, snap) = icp.load_semantic_map(&sem_path).expect("load semantic map");
    assert_eq!(gen, 1);
    assert_eq!(snap.generation, 42);
    assert_eq!(icp.semantic_generation(), 42);
    assert!(icp.has_map());
    assert_eq!(icp.metadata().point_count, 400);

    // 2) Load real repository YAML profiles directly via `LtlioBackend::configure`.
    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(4)
        .expect("repo root");
    for rel in [
        "config/robots/unitree/go2/sensors/mid360_ltlio.yaml",
        "config/system/settings/sim_mid360.yaml",
    ] {
        let profile_path = repo_root.join(rel);
        let mut backend = LtlioBackend::new();
        let st = backend.configure(&SlamConfig {
            config_path: profile_path.to_string_lossy().into_owned(),
            ..SlamConfig::default()
        });
        assert!(st.ok, "profile configure failed for {rel}: {}", st.message);
        assert_eq!(backend.state(), SlamState::Initializing);
    }

    let _ = fs::remove_dir_all(&dir);
}

// Thunder V4 upside-down 45 deg pitched MID-360 must output a level anchored body pose
// and transform deskewed lidar_link points into navigation_body frame.
#[test]
fn tilted_navigation_body_extrinsics() {
    let c = std::f64::consts::FRAC_1_SQRT_2;
    let r_bi = [[c, 0.0, c], [0.0, -1.0, 0.0], [c, 0.0, -c]];
    let t_bi = [0.379456698, -0.02329, 0.097177671];
    let t_il = [-0.011, -0.02329, 0.04412];
    let g = 9.80665;

    let mut cfg = make_fast_frontend_config();
    cfg.imu_from_lidar_translation = t_il;
    let mut backend = LtlioBackend::new();
    backend.configure(&SlamConfig::default());
    backend.configure_frontend(cfg);
    backend.set_navigation_body_from_imu(r_bi, t_bi);

    // Flat robot gravity in IMU frame: R_bi^T * [0, 0, +g] = [+c*g, 0, -c*g].
    let acc_imu = [c * g, 0.0, -c * g];
    let mut t = 0.0;
    for _ in 0..45 {
        let _ = backend.feed_imu(&ImuSample {
            stamp_s: t,
            ax: acc_imu[0],
            ay: acc_imu[1],
            az: acc_imu[2],
            gx: 0.0,
            gy: 0.0,
            gz: 0.0,
            ..ImuSample::default()
        });
        t += 0.005;
    }

    // Check anchored navigation_body pose is level at origin (0 roll, 0 pitch, 0 yaw).
    let odom = backend
        .outputs()
        .odometry_odom_body
        .expect("initialized odom");
    assert!(odom.x.abs() < 1e-3 && odom.y.abs() < 1e-3 && odom.z.abs() < 1e-3, "pos={odom:?}");
    assert!(
        odom.qx.abs() < 1e-3 && odom.qy.abs() < 1e-3 && odom.qz.abs() < 1e-3 && odom.qw.abs() > 0.999,
        "quat={odom:?}"
    );

    // Transform room points from body frame to lidar_link via R_bl^T * (p_b - t_bl).
    let t_bl = [
        t_bi[0] + r_bi[0][0] * t_il[0] + r_bi[0][1] * t_il[1] + r_bi[0][2] * t_il[2],
        t_bi[1] + r_bi[1][0] * t_il[0] + r_bi[1][1] * t_il[1] + r_bi[1][2] * t_il[2],
        t_bi[2] + r_bi[2][0] * t_il[0] + r_bi[2][1] * t_il[1] + r_bi[2][2] * t_il[2],
    ];
    let world_pts = build_synthetic_room_world();
    let lidar_pts: Vec<PointXyzit> = world_pts
        .iter()
        .map(|p| {
            let d = [p[0] - t_bl[0], p[1] - t_bl[1], p[2] - t_bl[2]];
            PointXyzit {
                x: (r_bi[0][0] * d[0] + r_bi[1][0] * d[1] + r_bi[2][0] * d[2]) as f32,
                y: (r_bi[0][1] * d[0] + r_bi[1][1] * d[1] + r_bi[2][1] * d[2]) as f32,
                z: (r_bi[0][2] * d[0] + r_bi[1][2] * d[1] + r_bi[2][2] * d[2]) as f32,
                intensity: 1.0,
                offset_time_ns: 0,
                line: 0,
                tag: 0,
            }
        })
        .collect();

    let scan_t = t - 0.01;
    assert!(backend
        .process_lidar(&LidarFrame {
            stamp_s: scan_t,
            frame_id: "lidar_link".to_owned(),
            points: lidar_pts,
        })
        .ok);

    let reg = backend
        .outputs()
        .registered_cloud_body
        .expect("registered body cloud");
    assert!(!reg.points.is_empty());
    let (mut min_z, mut max_z) = (f32::INFINITY, f32::NEG_INFINITY);
    for p in &reg.points {
        min_z = min_z.min(p.z);
        max_z = max_z.max(p.z);
    }
    // Synthetic room floor is near z=-0.5 and ceiling/wall top near z=2.0 in body frame.
    assert!(min_z > -1.0 && min_z < 0.1, "body min_z={min_z}");
    assert!(max_z > 1.0 && max_z < 3.0, "body max_z={max_z}");
}

// Blind Phase-2 3D-BBS+GICP on a chunked map when the robot is outside the initial chunk window.
#[test]
fn chunked_map_global_relocalize() {
    use lingtu_map_core_rs::common::LtMapPointXyz;
    use lingtu_map_core_rs::pcd::encode_binary_xyz_pcd;
    use lingtu_slam_core::bbs3d::Bbs3dConfig;
    use lingtu_slam_rt::native_relocalizer::{NativeRelocalizer, NativeRelocalizerConfig};

    let dir = temp_dir("lingtu-chunked-bbs3d");
    let map_pcd = dir.join("map.pcd");
    let room = build_synthetic_room_world();
    let far_offset = [42.0_f64, -6.0, 0.0];

    // Build a two-wing map with distinct room geometries across distant chunk tiles (> 500 pts).
    let mut map_pts = Vec::with_capacity(room.len() * 3);
    for p in &room {
        map_pts.push(LtMapPointXyz {
            x: p[0] as f32,
            y: p[1] as f32,
            z: p[2] as f32,
        });
    }
    // Distinct L-shaped hall at far_offset (different span + interior wall so origin room cannot alias).
    let mut push_far = |x: f64, y: f64, z: f64| {
        map_pts.push(LtMapPointXyz {
            x: (x + far_offset[0]) as f32,
            y: (y + far_offset[1]) as f32,
            z: (z + far_offset[2]) as f32,
        });
    };
    for ix in -14..=18 {
        for iy in -10..=16 {
            push_far(ix as f64 * 0.25, iy as f64 * 0.25, -0.5);
        }
    }
    for iz in -2..=9 {
        let z = iz as f64 * 0.25;
        for ix in -14..=18 {
            let x = ix as f64 * 0.25;
            push_far(x, -2.5, z);
            push_far(x, 4.0, z);
        }
        for iy in -10..=16 {
            let y = iy as f64 * 0.25;
            push_far(-3.5, y, z);
            push_far(4.5, y, z);
        }
        // Asymmetric interior partition dividing the northeast corner.
        for iy in 0..=16 {
            push_far(1.8, iy as f64 * 0.25, z);
        }
    }
    assert!(map_pts.len() > 1500);
    fs::write(&map_pcd, encode_binary_xyz_pcd(&map_pts)).unwrap();

    let mut cfg = NativeRelocalizerConfig::default();
    cfg.chunk_size_m = 20.0;
    cfg.chunk_load_radius_m = 15.0;
    cfg.min_points_for_chunking = 500;
    let mut bbs_cfg = Bbs3dConfig::indoor_field();
    bbs_cfg.score_threshold = 0.75;
    let mut reloc = NativeRelocalizer::with_bbs3d(cfg, bbs_cfg);

    let meta = reloc.load_map(&map_pcd).expect("load chunked map");
    assert!(reloc.is_chunked(), "expected chunked map mode");
    assert_eq!(meta.point_count, map_pts.len());

    // Robot sits inside the far room (outside initial chunk window around origin) with 110 deg yaw.
    let true_yaw = 110.0_f64.to_radians();
    let (qx, qy, qz, qw) = yaw_to_quat(true_yaw);
    let true_pose = Pose3d {
        x: far_offset[0] + 0.6,
        y: far_offset[1] - 0.4,
        z: 0.0,
        qx,
        qy,
        qz,
        qw,
    };
    let r_mb = quat_wxyz_to_rot([qw, qx, qy, qz]).unwrap();
    let mut scan_body = Vec::new();
    for p in &map_pts {
        let dx = p.x as f64 - true_pose.x;
        let dy = p.y as f64 - true_pose.y;
        let dz = p.z as f64 - true_pose.z;
        if dx * dx + dy * dy + dz * dz > 64.0 {
            continue;
        }
        let bx = r_mb[0][0] * dx + r_mb[1][0] * dy + r_mb[2][0] * dz;
        let by = r_mb[0][1] * dx + r_mb[1][1] * dy + r_mb[2][1] * dz;
        let bz = r_mb[0][2] * dx + r_mb[1][2] * dy + r_mb[2][2] * dz;
        scan_body.push(ChunkPoint {
            x: bx as f32,
            y: by as f32,
            z: bz as f32,
            intensity: 1.0,
        });
    }

    let odom = Pose3d::default();
    let outcome = reloc.global_relocalize(&scan_body, &odom);
    assert!(
        outcome.ok,
        "chunked global_relocalize failed: engine={} msg={}",
        outcome.engine,
        outcome.message
    );
    assert_eq!(outcome.engine, "bbs3d_gicp");
    let pos_err = ((outcome.map_body.x - true_pose.x).powi(2)
        + (outcome.map_body.y - true_pose.y).powi(2)
        + (outcome.map_body.z - true_pose.z).powi(2))
    .sqrt();
    let yaw_err = wrap_angle(pose_yaw(&outcome.map_body) - true_yaw).abs().to_degrees();
    assert!(pos_err < 0.15, "pos_err={pos_err:.3} m");
    assert!(yaw_err < 3.0, "yaw_err={yaw_err:.2} deg");

    let _ = fs::remove_dir_all(&dir);
}

// Verify background map loading completes without blocking and refreshes map outputs.
#[test]
fn load_map_async_completes() {
    use lingtu_map_core_rs::common::LtMapPointXyz;
    use lingtu_map_core_rs::pcd::encode_binary_xyz_pcd;

    let dir = temp_dir("ltlio-async-load");
    let map_pcd = dir.join("map.pcd");
    let pts: Vec<LtMapPointXyz> = build_synthetic_room_world()
        .into_iter()
        .map(|p| LtMapPointXyz {
            x: p[0] as f32,
            y: p[1] as f32,
            z: p[2] as f32,
        })
        .collect();
    fs::write(&map_pcd, encode_binary_xyz_pcd(&pts)).unwrap();

    let mut backend = LtlioBackend::new();
    let st = backend.start_load_map_async(map_pcd.to_str().unwrap());
    assert!(st.ok, "start_load_map_async failed: {}", st.message);
    assert!(backend.load_map_async_in_flight());

    let mut result = None;
    for _ in 0..400 {
        if let Some(done) = backend.poll_load_map_async() {
            result = Some(done);
            break;
        }
        thread::sleep(Duration::from_millis(10));
    }
    let done = result.expect("async map load timed out");
    assert!(done.ok, "poll_load_map_async failed: {}", done.message);
    assert!(!backend.load_map_async_in_flight());
    let out = backend.outputs();
    assert!(out.map_loaded);
    assert_eq!(out.saved_map_points as usize, pts.len());

    let _ = fs::remove_dir_all(&dir);
}

// Verify restore_mapping after relocalizing at T_reloc != I keeps T_reloc when new keyframes append.
#[test]
fn restore_mapping_keeps_reloc_pose() {
    let dir = temp_dir("ltlio-restore-reloc");
    let map_pcd = dir.join("saved").join("map.pcd");
    let world_pts = build_synthetic_room_world();
    let g = 9.80665;

    // Session 1: map around origin and save archive.
    let mut s1 = make_test_backend();
    assert!(s1.start_mapping().ok);
    feed_static_imu_range(&mut s1, 0.0, 40, 0.005, g);
    let mut t = 0.20;
    for step in 0..5 {
        let p = Pose3d::translation(step as f64 * 0.12, 0.0, 0.0);
        feed_static_imu_range(&mut s1, t, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &p, t, 0);
        assert!(s1.process_lidar(&frame).ok);
        t += 0.10;
    }
    assert!(s1.online_loop().keyframe_count() >= 1);
    assert!(s1.save_map(map_pcd.to_str().unwrap()).ok);

    // Session 2: restore_mapping, observe room from a non-identity pose T_reloc, relocalize, and resume mapping.
    let mut backend = make_test_backend();
    let mut manual = ManualRelocalization::new();
    let mut mode_state = SlamModeRuntimeState::default();
    let restore_res = execute_slam_mode_command(
        &mut backend,
        &mut manual,
        &mut mode_state,
        "restore_mapping",
        map_pcd.to_str().unwrap(),
        false,
        false,
    );
    assert!(restore_res.status.ok, "restore_mapping failed: {}", restore_res.status.message);

    let true_yaw = 35.0_f64.to_radians();
    let (qx, qy, qz, qw) = yaw_to_quat(true_yaw);
    let t_reloc = Pose3d {
        x: 1.1,
        y: -0.7,
        z: 0.0,
        qx,
        qy,
        qz,
        qw,
    };

    feed_static_imu_range(&mut backend, 50.0, 40, 0.005, g);
    let mut st = 50.20;
    for _ in 0..4 {
        feed_static_imu_range(&mut backend, st, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &t_reloc, st, 0);
        assert!(backend.feed_lidar(&frame).ok);
        st += 0.10;
    }

    let align_st = backend.relocalize(Some(&t_reloc), RelocalizationSearch::Automatic);
    assert!(align_st.ok, "relocalize at T_reloc failed: {}", align_st.message);
    assert!(backend.set_mode(SlamMode::Mapping, "").ok);
    assert!(backend.pause_mapping(false).ok);
    mode_state.runtime_mode = SlamMode::Mapping;
    mode_state.resume_after_alignment = false;
    assert_eq!(mode_state.runtime_mode, SlamMode::Mapping);
    let reloc_tf = backend
        .outputs()
        .map_odom_tf
        .expect("map_odom_tf after relocalize")
        .pose;
    assert!(
        (reloc_tf.x - t_reloc.x).hypot(reloc_tf.y - t_reloc.y) < 0.25,
        "unexpected initial reloc_tf: {reloc_tf:?}"
    );

    // Feed additional scans in resumed Mapping mode so new keyframes append to OnlineLoopBackend.
    let kf_before = backend.outputs().global_map_keyframes;
    for _ in 0..3 {
        feed_static_imu_range(&mut backend, st, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &t_reloc, st, 0);
        assert!(backend.feed_lidar(&frame).ok);
        st += 0.10;
    }
    let after = backend.outputs();
    assert!(
        after.global_map_keyframes > kf_before,
        "expected new keyframe appended after restore_mapping resume"
    );
    let after_tf = after
        .map_odom_tf
        .as_ref()
        .expect("map_odom_tf after new keyframe")
        .pose;
    let tf_jump = ((after_tf.x - reloc_tf.x).powi(2)
        + (after_tf.y - reloc_tf.y).powi(2)
        + (after_tf.z - reloc_tf.z).powi(2))
    .sqrt();
    assert!(
        tf_jump < 0.05,
        "map_odom_tf teleported after appending keyframe: before={reloc_tf:?} after={after_tf:?}"
    );
    let body_map = resolve_map_frames(&after, &Pose3d::default())
        .body
        .expect("body in map");
    let body_err = (body_map.x - t_reloc.x).hypot(body_map.y - t_reloc.y);
    assert!(
        body_err < 0.25,
        "robot pose teleported away from T_reloc: got {body_map:?}, expected ~{t_reloc:?}"
    );

    let _ = fs::remove_dir_all(&dir);
}

// Verify lock-free global cancellation interrupts a busy GlobalLocalizer and frontend reset
// releases ManualRelocalization while clearing stale relocalization/quality/twist outputs.
#[test]
fn reset_and_lockfree_global_cancel() {
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;
    use std::time::Instant;

    use lingtu_slam_rt::manual_relocalization::{
        ManualRelocalization, RelocalizationRequestIdentity, CANCELLED_BY_BACKEND_RESET,
    };
    use lingtu_slam_rt::native_relocalizer::Bbs3dGlobalLocalizer;

    struct BlockingGlobalLocalizer {
        entered: Arc<AtomicBool>,
        cancel: Arc<AtomicBool>,
        has_map: bool,
    }

    impl GlobalLocalizer for BlockingGlobalLocalizer {
        fn available(&self) -> bool {
            true
        }
        fn set_map(&mut self, pts: &[ChunkPoint]) -> Result<(), String> {
            self.has_map = !pts.is_empty();
            Ok(())
        }
        fn has_map(&self) -> bool {
            self.has_map
        }
        fn localize(&self, _: &[ChunkPoint], _: &[f64; 9]) -> GlobalLocalizationResult {
            self.entered.store(true, Ordering::Release);
            let deadline = Instant::now() + Duration::from_secs(5);
            while Instant::now() < deadline {
                if self.cancel.load(Ordering::Acquire) {
                    return GlobalLocalizationResult {
                        success: false,
                        message: "relocalization_cancelled".to_owned(),
                        ..GlobalLocalizationResult::default()
                    };
                }
                thread::sleep(Duration::from_millis(2));
            }
            GlobalLocalizationResult {
                success: false,
                message: "timed_out_without_cancel".to_owned(),
                ..GlobalLocalizationResult::default()
            }
        }
        fn clear_map(&mut self) {
            self.has_map = false;
        }
        fn cancel(&self) {
            self.cancel.store(true, Ordering::Release);
        }
        fn clear_cancel(&self) {
            self.cancel.store(false, Ordering::Release);
        }
        fn cancel_flag(&self) -> Option<Arc<AtomicBool>> {
            Some(Arc::clone(&self.cancel))
        }
    }

    assert!(Bbs3dGlobalLocalizer::default().cancel_flag().is_some());

    let dir = temp_dir("ltlio-reset-cancel");
    let map_pcd = dir.join("map.pcd");
    let world_pts = build_synthetic_room_world();
    let g = 9.80665;

    let mut s1 = make_test_backend();
    assert!(s1.start_mapping().ok);
    feed_static_imu_range(&mut s1, 0.0, 40, 0.005, g);
    let mut t = 0.20;
    for _ in 0..4 {
        feed_static_imu_range(&mut s1, t, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &Pose3d::default(), t, 0);
        assert!(s1.process_lidar(&frame).ok);
        t += 0.10;
    }
    assert!(s1.save_map(map_pcd.to_str().unwrap()).ok);
    // Remove poses.txt so global_relocalize enters Phase 2 (BlockingGlobalLocalizer).
    for name in ["poses.txt", "poses.raw.txt", "trajectory.txt", "trajectory.raw.txt"] {
        let _ = fs::remove_file(dir.join(name));
    }

    let entered = Arc::new(AtomicBool::new(false));
    let cancel = Arc::new(AtomicBool::new(false));
    let mut backend = make_test_backend();
    backend.set_global_localizer(Box::new(BlockingGlobalLocalizer {
        entered: Arc::clone(&entered),
        cancel: Arc::clone(&cancel),
        has_map: false,
    }));
    assert!(backend.start_localization(map_pcd.to_str().unwrap()).ok);

    feed_static_imu_range(&mut backend, 10.0, 40, 0.005, g);
    let mut st = 10.20;
    for _ in 0..4 {
        feed_static_imu_range(&mut backend, st, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &Pose3d::default(), st, 0);
        assert!(backend.process_lidar(&frame).ok);
        st += 0.10;
    }
    // Establish localized state so stale outputs exist prior to frontend reset.
    assert!(backend
        .relocalize(Some(&Pose3d::default()), RelocalizationSearch::Automatic)
        .ok);
    let localized = backend.outputs();
    assert_eq!(localized.relocalization_state, "localized");
    assert!(localized.relocalization_map_body.is_some());
    assert!(localized.localization_quality > 0.0);
    assert!(localized.odometry_twist_body.is_some());

    // Start async global relocalization via ManualRelocalization; worker holds relocalizer mutex.
    let mut manual = ManualRelocalization::new();
    let start = manual.start(
        &mut backend,
        RelocalizationRequestIdentity {
            request_id: "global-1".to_owned(),
            action: "global_relocalize".to_owned(),
            engine: "bbs3d_gicp".to_owned(),
        },
        None,
        RelocalizationSearch::Global,
    );
    assert!(start.ok, "async start failed: {}", start.message);
    for _ in 0..200 {
        if entered.load(Ordering::Acquire) {
            break;
        }
        thread::sleep(Duration::from_millis(5));
    }
    assert!(entered.load(Ordering::Acquire), "worker never entered localize");

    // Trigger reset_frontend_keeping_map() via a >3.0s LiDAR gap while worker holds mutex.
    let gap_start = Instant::now();
    let gap_frame = observe_room_frame(&world_pts, &Pose3d::default(), st + 4.0, 0);
    let _ = backend.feed_lidar(&gap_frame);
    let elapsed = gap_start.elapsed();
    assert!(
        elapsed < Duration::from_secs(1),
        "cancel_relocalize_async blocked waiting on GlobalLocalizer: {elapsed:?}"
    );
    assert!(!backend.relocalize_async_in_flight());

    // Stale localization outputs must be cleared while keeping the loaded map.
    let after = backend.outputs();
    assert!(after.map_loaded);
    assert_eq!(after.relocalization_state, "ready");
    assert!(after.relocalization_map_body.is_none());
    assert_eq!(after.localization_quality, 0.0);
    assert!(after.odometry_twist_body.is_none());
    assert!(after.map_odom_tf.is_none());

    // ManualRelocalization::poll() must detect the cancelled worker and unwedge.
    let done = manual
        .poll(&mut backend)
        .expect("manual relocalization stayed wedged after frontend reset");
    assert!(!done.status.ok);
    assert_eq!(done.status.message, CANCELLED_BY_BACKEND_RESET);
    assert!(!manual.pending());

    let _ = fs::remove_dir_all(&dir);
}

// Re-entering localization with the same unchanged map reuses the loaded map without async rebuild.
#[test]
fn start_load_map_async_reuses_unchanged_map() {
    use std::time::{Duration, Instant};

    let dir = temp_dir("slam-reuse-loaded-map");
    let map_pcd = dir.join("map.pcd");
    let world_pts = build_synthetic_room_world();
    let g = 9.80665;

    let mut s1 = make_test_backend();
    assert!(s1.start_mapping().ok);
    feed_static_imu_range(&mut s1, 0.0, 40, 0.005, g);
    let mut t = 0.20;
    for _ in 0..5 {
        feed_static_imu_range(&mut s1, t, 20, 0.005, g);
        let frame = observe_room_frame(&world_pts, &Pose3d::default(), t, 0);
        assert!(s1.process_lidar(&frame).ok);
        t += 0.10;
    }
    assert!(s1.save_map(map_pcd.to_str().unwrap()).ok);

    let mut backend = make_test_backend();
    let first = backend.start_load_map_async(map_pcd.to_str().unwrap());
    assert!(first.ok, "initial async load failed: {}", first.message);
    assert!(backend.load_map_async_in_flight());
    let deadline = Instant::now() + Duration::from_secs(10);
    let mut loaded = None;
    while Instant::now() < deadline {
        if let Some(st) = backend.poll_load_map_async() {
            loaded = Some(st);
            break;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(loaded.expect("async load timed out").ok);

    // Switching back to odometry keeps the loaded map; re-entering skips async reload.
    assert!(backend.start_odometry().ok);
    let second = backend.start_load_map_async(map_pcd.to_str().unwrap());
    assert!(second.ok);
    assert_eq!(second.message, "map_already_loaded");
    assert!(!backend.load_map_async_in_flight());

    let _ = fs::remove_dir_all(&dir);
}

// Verify Phase 1 saved-pose verification rejects partial-overlap 180-deg flipped corridor scans
// (< global_min_overlap) and falls through to Phase 2 global relocalization.
#[test]
fn saved_pose_rejects_flipped_overlap() {
    use lingtu_slam_rt::native_relocalizer::{NativeRelocalizer, NativeRelocalizerConfig};

    let mut map_pts = Vec::new();
    let step = 0.25_f32;
    // Symmetric corridor floor + side walls along X in [-3.5, 3.5], Y in [-2.0, 2.0].
    let mut x = -3.5_f32;
    while x <= 3.5 + 1e-4 {
        let mut y = -2.0_f32;
        while y <= 2.0 + 1e-4 {
            map_pts.push(ChunkPoint { x, y, z: -0.5, intensity: 1.0 });
            y += step;
        }
        let mut z = -0.5_f32;
        while z <= 1.5 + 1e-4 {
            map_pts.push(ChunkPoint { x, y: -2.0, z, intensity: 1.0 });
            map_pts.push(ChunkPoint { x, y: 2.0, z, intensity: 1.0 });
            z += step;
        }
        x += step;
    }
    // Asymmetric front wall + alcove ONLY on the +X side (absent on -X) so a 180-deg flip
    // still overlaps the floor and side walls (~65% >= 0.45) while missing this wall (< 0.80).
    let mut y = -2.0_f32;
    while y <= 2.0 + 1e-4 {
        let mut z = -0.5_f32;
        while z <= 1.5 + 1e-4 {
            map_pts.push(ChunkPoint { x: 2.5, y, z, intensity: 1.0 });
            map_pts.push(ChunkPoint { x: 1.5, y, z, intensity: 1.0 });
            z += 0.20;
        }
        y += 0.20;
    }

    let (fqx, fqy, fqz, fqw) = yaw_to_quat(std::f64::consts::PI);
    let true_flipped = Pose3d {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        qx: fqx,
        qy: fqy,
        qz: fqz,
        qw: fqw,
    };

    let mut reloc = NativeRelocalizer::with_global_localizer(
        NativeRelocalizerConfig::default(),
        Box::new(MockGlobalLocalizer {
            has_map: false,
            hint_pose: true_flipped,
        }),
    );
    reloc
        .load_points(&map_pts, vec![Pose3d::default()])
        .expect("load corridor map");

    // Scan captured while the robot actually faces 180 deg opposite the saved origin pose.
    let flipped_scan: Vec<ChunkPoint> = map_pts
        .iter()
        .map(|p| ChunkPoint {
            x: -p.x,
            y: -p.y,
            z: p.z,
            intensity: p.intensity,
        })
        .collect();

    // Confirm raw verify_seed passes at the 0.45 seed floor with partial overlap (< 0.80).
    let saved_seed = pose_to_matrix(&LtSlamPose3d::default());
    let raw_seed = reloc.map_icp().verify_seed(&flipped_scan, &saved_seed, None);
    assert!(
        raw_seed.ok && raw_seed.overlap_inlier_ratio < 0.80,
        "expected partial-overlap false seed match, got ok={} overlap={:.3} msg={}",
        raw_seed.ok,
        raw_seed.overlap_inlier_ratio,
        raw_seed.message
    );

    // global_relocalize must reject Phase 1 and recover yaw=180 deg via Phase 2.
    let odom = Pose3d::default();
    let outcome = reloc.global_relocalize(&flipped_scan, &odom);
    assert!(
        outcome.ok,
        "expected Phase 2 recovery, got engine={} msg={}",
        outcome.engine,
        outcome.message
    );
    assert_eq!(outcome.engine, "bbs3d_gicp");
    let yaw_err = wrap_angle(pose_yaw(&outcome.map_body) - std::f64::consts::PI)
        .abs()
        .to_degrees();
    assert!(yaw_err < 3.0, "expected ~180 deg yaw, err={yaw_err:.2} deg");

    // When the robot truly matches the saved pose (yaw=0), Phase 1 fast path still succeeds.
    let aligned = reloc.global_relocalize(&map_pts, &odom);
    assert!(aligned.ok, "aligned saved pose failed: {}", aligned.message);
    assert_eq!(aligned.engine, "saved_pose_icp");
}
