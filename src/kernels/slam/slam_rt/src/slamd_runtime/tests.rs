#[allow(unused_imports)]
use super::bus::*;
#[allow(unused_imports)]
use super::cli::*;
#[allow(unused_imports)]
use super::dds_convert::*;
#[allow(unused_imports)]
use super::status_json::*;
#[allow(unused_imports)]
use super::tracking::*;
use super::*;
use crate::distance::TravelDistance;
use crate::types::*;
use lingtu_zenoh_bus::generated::messages as msg;
use serde_json::Value;
use std::fs;
use std::time::{Duration, Instant};

fn vec_args(items: &[&str]) -> Vec<String> {
    items.iter().map(|s| (*s).to_owned()).collect()
}

#[test]
fn parses_cli_flags_and_validates_contracts() {
    let help = parse_args(&vec_args(&["--help"])).unwrap_err();
    assert!(help.starts_with("usage: slamd "));

    let cfg = parse_args(&vec_args(&[
        "--backend",
        "ltlio",
        "--mode",
        "localization",
        "--map-path",
        "/tmp/plant/map.pcd",
        "--config",
        "/tmp/mid360.yaml",
        "--domain-id",
        "42",
        "--status-file",
        "/tmp/slam.status.json",
        "--tick-hz",
        "25",
        "--track-against-map-period-s",
        "0",
        "--track-against-map-initial-pose",
        "1.5",
        "-2.0",
        "0.25",
        "0.5",
    ]))
    .expect("parse valid args");

    assert_eq!(cfg.backend, "ltlio");
    assert_eq!(cfg.mode, "localization");
    assert_eq!(cfg.map_path, "/tmp/plant/map.pcd");
    assert_eq!(cfg.config_path, "/tmp/mid360.yaml");
    assert_eq!(cfg.domain_id, 42);
    assert_eq!(cfg.status_json_path, "/tmp/slam.status.json");
    assert!((cfg.tick_hz - 25.0).abs() < 1e-9);
    assert_eq!(cfg.track_against_map_period_s, 0.0);
    let init_pose = cfg.track_against_map_initial_pose.expect("initial pose");
    assert!((init_pose.x - 1.5).abs() < 1e-12);
    assert!((init_pose.y + 2.0).abs() < 1e-12);
    assert!((init_pose.z - 0.25).abs() < 1e-12);
    assert!((init_pose.qz - 0.25_f64.sin()).abs() < 1e-12);
    assert!((init_pose.qw - 0.25_f64.cos()).abs() < 1e-12);

    assert!(parse_args(&vec_args(&["--tick-hz", "0.5"])).is_err());
    assert!(parse_args(&vec_args(&["--track-against-map-period-s", "0.5"])).is_err());
    assert!(create_backend("fastlio").is_err());
    assert!(create_backend("ltlio").is_ok());
}

#[test]
fn status_and_health_json_match_schema() {
    let mut out = SlamOutputs::default();
    out.alive = true;
    out.mode = "mapping".to_owned();
    out.state = SlamState::Mapping;
    out.reason = "mapping".to_owned();
    out.stamp_s = 12.5;
    out.source_epoch = 99;
    out.observation_sequence = 7;
    out.odometry_odom_body = Some(Pose3d::translation(1.0, 2.0, 0.3));
    out.state_estimation_at_scan = out.odometry_odom_body;
    out.odometry_twist_body = Some(BodyTwist::default());
    out.map_odom_tf = Some(Transform3d::default());

    let tracking = RuntimeMapTrackingStatus::default();
    let imu_in = ImuFrameInputStatus {
        accepted_frames: 40,
        ..ImuFrameInputStatus::default()
    };
    let rates = RuntimeRates {
        status_target_hz: 10.0,
        imu_input_hz: 200.0,
        lidar_input_hz: 10.0,
        slam_tick_hz: 50.0,
        processed_scan_hz: 10.0,
    };
    let mut dist = TravelDistance::new();
    dist.update(&out);

    let status_raw = status_snapshot_json(
        &out,
        "ltlio",
        "mapping",
        &rates,
        &tracking,
        &imu_in,
        &Pose3d::default(),
        &dist,
    );
    let status: Value = serde_json::from_str(&status_raw).expect("valid status JSON");
    assert_eq!(status["schema_version"], "lingtu.slam.status_snapshot.v1");
    assert_eq!(status["source"], "cpp_cyclone_slam");
    assert_eq!(status["backend"], "ltlio");
    assert_eq!(status["mode"], "mapping");
    assert_eq!(status["state"], "MAPPING");
    assert_eq!(status["alive"], true);
    assert_eq!(status["has_odom"], true);
    assert_eq!(status["imu_input"]["accepted_frames"], 40);
    assert_eq!(status["map_odometry"]["session_distance_source"], "slam_odom");

    let health_raw = health_json(&out, &tracking, &imu_in);
    let health: Value = serde_json::from_str(&health_raw).expect("valid health JSON");
    assert_eq!(health["backend"], "cpp_cyclone_slam");
    assert_eq!(health["mode"], "mapping");
    assert_eq!(health["map_loaded"], false);
    assert_eq!(health["state"], "MAPPING");
    assert_eq!(health["source_epoch"], 99);

    out.mode = "odometry".to_owned();
    out.map_loaded = false;
    let odom_health: Value =
        serde_json::from_str(&health_json(&out, &tracking, &imu_in)).expect("valid odom health");
    assert_eq!(odom_health["mode"], "odometry");
    assert_eq!(odom_health["map_loaded"], false);

    out.mode = "localization".to_owned();
    out.map_loaded = true;
    let loc_health: Value =
        serde_json::from_str(&health_json(&out, &tracking, &imu_in)).expect("valid loc health");
    assert_eq!(loc_health["mode"], "localization");
    assert_eq!(loc_health["map_loaded"], true);
}

#[test]
fn track_seed_round_trips_yaw_only() {
    let dir = env::temp_dir().join(format!("lingtu-slamd-seed-{}", std::process::id()));
    let _ = fs::create_dir_all(&dir);
    let seed_path = dir.join("track_seed.json");
    let yaw = 0.7_f64;
    let pose = Pose3d {
        x: 3.0,
        y: -1.5,
        z: 0.2,
        qx: 0.05,
        qy: -0.04,
        qz: (0.5 * yaw).sin(),
        qw: (0.5 * yaw).cos(),
    };
    save_track_seed(seed_path.to_str().unwrap(), "/maps/a/map.pcd", Some(pose));
    let loaded = load_track_seed(seed_path.to_str().unwrap(), "/maps/a/map.pcd").expect("seed");
    assert!((loaded.x - 3.0).abs() < 1e-9);
    assert!((loaded.y + 1.5).abs() < 1e-9);
    assert_eq!(loaded.qx, 0.0);
    assert_eq!(loaded.qy, 0.0);
    assert!(load_track_seed(seed_path.to_str().unwrap(), "/maps/other/map.pcd").is_none());
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn normalizes_hyphenated_mode_actions() {
    for (raw, expected) in [
        ("start-mapping", "start_mapping"),
        ("start-odometry", "start_odometry"),
        ("start-localization", "start_localization"),
        ("pause-mapping", "pause_mapping"),
        ("resume-mapping", "resume_mapping"),
        ("restore-mapping", "restore_mapping"),
        ("query-status", "query_status"),
        ("status", "query_status"),
        ("global-relocalize", "global_relocalize"),
        ("load-map", "load_map"),
    ] {
        assert_eq!(normalized_relocalization_action(raw), expected);
    }
}

// Async map snapshot ack must preserve request product_session_id for mapd validation.
#[test]
fn async_ack_keeps_session_id() {
    let pending = PendingMapSnapshot {
        request_id: "req-1".into(),
        map_id: "plant".into(),
        product_session_id: "persistent".into(),
        output_path: "/maps/.save_jobs/j1/capture/map.pcd".into(),
        source_epoch: 12,
        observation_sequence: 34,
        stamp_s: 56.0,
        state: SlamState::Tracking,
        reason: "tracking".into(),
    };
    let ack = finish_pending_snapshot(pending, true, "ok", &SlamOutputs::default());
    assert_eq!(ack.product_session_id, "persistent");
    assert_eq!(ack.map_id, "plant");
    assert_eq!(ack.observation_sequence, 34);
}

// Client retries every 200 ms with the same request_id must match in-flight ownership and cached replies.
#[test]
fn reloc_request_dedup_cache() {
    let pending = PendingMapLoad {
        request: msg::RelocalizationRequest {
            request_id: "slam-42".into(),
            action: "start_localization".into(),
            ..msg::RelocalizationRequest::default()
        },
        action: "start_localization".into(),
    };
    assert!(pending.owns("slam-42"));
    assert!(!pending.owns("slam-43"));
    assert!(!pending.owns(""));

    let mut cache = RecentRelocResponses::default();
    let resp = msg::RelocalizationResponse {
        request_id: "slam-42".into(),
        action: "start_localization".into(),
        success: true,
        message: "mode_localization".into(),
        ..msg::RelocalizationResponse::default()
    };
    cache.record(&resp);
    assert_eq!(cache.get("slam-42").map(|r| r.message.as_str()), Some("mode_localization"));
    assert!(cache.get("").is_none());

    for i in 0..40 {
        cache.record(&msg::RelocalizationResponse {
            request_id: format!("req-{i}"),
            success: true,
            ..msg::RelocalizationResponse::default()
        });
    }
    assert!(cache.get("slam-42").is_none());
    assert!(cache.get("req-39").is_some());
}

// Explicit startup initial pose must survive initial close-occlusion seed rejections.
#[test]
fn explicit_seed_survives_occlusion() {
    assert!(!should_discard_track_seed(true, 0, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT));
    assert!(should_discard_track_seed(false, 0, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT));
    assert!(should_discard_track_seed(true, 1, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT));

    let out = SlamOutputs {
        global_relocalization_supported: true,
        ..SlamOutputs::default()
    };
    assert_eq!(
        map_tracking_search(&out, true, true, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT),
        Some(RelocalizationSearch::Automatic)
    );
    assert_eq!(
        map_tracking_search(&out, true, false, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT),
        Some(RelocalizationSearch::Global)
    );

    let tracking_out = SlamOutputs {
        state: SlamState::Tracking,
        map_odom_tf: Some(Transform3d::default()),
        global_relocalization_supported: true,
        ..SlamOutputs::default()
    };
    assert_eq!(
        map_tracking_search(&tracking_out, false, false, 10),
        Some(RelocalizationSearch::Automatic)
    );

    let lost_out = SlamOutputs {
        state: SlamState::Lost,
        map_odom_tf: Some(Transform3d::default()),
        global_relocalization_supported: true,
        ..SlamOutputs::default()
    };
    assert_eq!(
        map_tracking_search(&lost_out, false, false, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT),
        Some(RelocalizationSearch::Global)
    );
}

// Degraded map tracking breaks jump deadlocks when stationary without allowing mid-motion global jumps.
#[test]
fn stationary_degraded_tracking_recovers() {
    let mut out = SlamOutputs {
        state: SlamState::Tracking,
        map_odom_tf: Some(Transform3d {
            frame_id: "map".into(),
            child_frame_id: "odom".into(),
            pose: Pose3d::translation(1.0, 2.0, 0.0),
        }),
        odometry_odom_body: Some(Pose3d::translation(0.5, -0.5, 0.0)),
        odometry_twist_body: Some(BodyTwist {
            vx: 0.35,
            ..BodyTwist::default()
        }),
        last_relocalization_message: "relocalization_translation_jump_rejected".into(),
        global_relocalization_supported: true,
        ..SlamOutputs::default()
    };

    // Moving robot stays strictly local even after many failures.
    assert!(stationary_recovery_seed(&out, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT).is_none());
    assert_eq!(
        map_tracking_search(&out, false, false, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT * 2),
        Some(RelocalizationSearch::Automatic)
    );

    // Stationary degraded robot first tries seeded local re-anchor, then escalates to Global BBS3D.
    out.odometry_twist_body = Some(BodyTwist::default());
    let seed = stationary_recovery_seed(&out, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT)
        .expect("stationary recovery seed");
    assert!((seed.x - 1.5).abs() < 1e-9);
    assert!((seed.y - 1.5).abs() < 1e-9);
    assert_eq!(
        map_tracking_search(&out, false, false, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT),
        Some(RelocalizationSearch::Automatic)
    );
    assert_eq!(
        map_tracking_search(&out, false, false, TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT * 2),
        Some(RelocalizationSearch::Global)
    );
}

// Mode switch out of nav and back must reset successes/last_success_s and propagate explicit seeds.
#[test]
fn mode_switch_resets_tracking_health() {
    let mut tracking = MapTrackingState::new(true, "/maps/a/map.pcd".into(), None, "");
    tracking.successes = 2;
    tracking.last_success_s = 10.0;
    tracking.failures = 1;

    // Leave nav (start_mapping / start_odometry) then re-enter nav 60s later with explicit seed.
    tracking.reset_for_mode(false, "", None, "");
    assert!(!tracking.enabled);
    assert_eq!(tracking.successes, 0);
    assert_eq!(tracking.last_success_s, -1.0);
    assert!(!tracking.seed_explicit);

    let seed = Pose3d::translation(2.0, -1.0, 0.0);
    tracking.reset_for_mode(true, "/maps/a/map.pcd", Some(seed), "");
    assert!(tracking.enabled);
    assert_eq!(tracking.successes, 0);
    assert_eq!(tracking.last_success_s, -1.0);
    assert_eq!(tracking.failures, 0);
    assert!(tracking.seed_explicit);
    assert_eq!(tracking.seed, Some(seed));

    let out = SlamOutputs {
        state: SlamState::Tracking,
        confidence: 0.9,
        reason: "tracking".into(),
        global_relocalization_supported: true,
        ..SlamOutputs::default()
    };
    let health = projected_health(&out, &tracking.status(70.0, 5.0, false));
    assert_eq!(health.state, SlamState::Localizing);
    assert_eq!(health.reason, "map_tracking_initial_alignment_pending");
    assert!(!health.degraded);
    assert!(!should_discard_track_seed(
        tracking.seed_explicit,
        tracking.successes,
        TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
    ));

    // Explicit seed on track_against_map sets seed_explicit; switching maps without pose clears it.
    tracking.successes = 3;
    tracking.last_success_s = 75.0;
    tracking.reset_for_track_request("", None, "");
    assert_eq!(tracking.successes, 0);
    assert_eq!(tracking.last_success_s, -1.0);
    assert!(tracking.seed_explicit);

    let seed2 = Pose3d::translation(4.0, 1.0, 0.0);
    tracking.reset_for_track_request("/maps/b/map.pcd", Some(seed2), "");
    assert_eq!(tracking.path, "/maps/b/map.pcd");
    assert!(tracking.seed_explicit);
    assert_eq!(tracking.seed, Some(seed2));

    tracking.reset_for_track_request("/maps/c/map.pcd", None, "");
    assert_eq!(tracking.path, "/maps/c/map.pcd");
    assert!(!tracking.seed_explicit);
    assert!(tracking.seed.is_none());
}

// Verifies monotonic periodic timer and RateCounter recovery if timestamps step backward.
#[test]
fn interval_due_and_rate_counter() {
    let base = Instant::now();
    let period = Duration::from_secs(2);
    let mut last: Option<Instant> = None;
    assert!(interval_due(&mut last, base, period));
    assert!(!interval_due(&mut last, base + Duration::from_secs(1), period));
    assert!(interval_due(&mut last, base + Duration::from_secs(2), period));

    let mut rate = RateCounter::default();
    rate.mark(100.0);
    // Backward timestamp must reset the window rather than stalling hz forever.
    rate.mark(50.0);
    for i in 1..=10 {
        rate.mark(50.0 + (i as f64) * 0.1);
    }
    assert!((rate.hz() - 11.0).abs() < 0.2, "unexpected hz: {}", rate.hz());
}

// Verifies initial and post-reset map tracking attempts fire immediately on low monotonic t.
#[test]
fn tracking_attempt_due_startup() {
    let mut tracking = MapTrackingState::new(true, "/maps/a/map.pcd".into(), None, "");
    assert!(tracking.attempt_due(1.0, 5.0));
    tracking.last_attempt_s = 1.0;
    assert!(!tracking.attempt_due(4.0, 5.0));
    assert!(tracking.attempt_due(6.0, 5.0));
    tracking.reset_counters();
    assert!(tracking.attempt_due(6.1, 5.0));
}
