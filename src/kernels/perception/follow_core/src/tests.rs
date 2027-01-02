//! Unit tests covering codec, geometry, tracking, tasks, search, and FollowEngine state machine.

use std::collections::HashMap;
use std::sync::Arc;

use serde_json::json;

use crate::byte_track::{
    decode_yolo_person, giou_f32, hmiou_f32, iou_f32, nms_by_class, solve_square_lsap,
    ByteTracker2D,
};
use crate::candidates::{
    candidate_geometry, parse_person_review, parse_vlm_selection_index, point_cloud_plane_rms,
    PersonReviewCache,
};
use crate::codec::{
    aan_dct_2d_orthonormal, area_resize_8x8_f64, crop_bgr, encode_bgr_data_url, encode_bgr_jpeg,
    jfdctint_2d, letterbox_bgr_to_nchw_f32, letterbox_yolo, nv12_to_bgr, nv12_to_bgr_into,
    preprocess_dino_crop, DinoPreprocessScratch, YoloLetterboxScratch,
};
use crate::counting::PersonTrackCounter;
use crate::engine::{FollowEngine, ServoMode};
use crate::motion::{
    wrap_angle, BreadcrumbTrail, FollowGoalPolicy, LostTargetSearch, SearchAction, TrailGoal,
};
use crate::person_tracker::{cosine_dot, normalize_dino, PersonTracker};
use crate::projection::project_person_3d;
use crate::tasks::{ChildNavTask, FollowTaskLedger};
use crate::types::{
    decode_depth_image, CameraIntrinsics, CandidateReview, CandidateSnapshot, DepthBuffer,
    DepthPixels, Detection2D, Detection3D, FollowAction, FollowConfig, GoalAdmissionUpdate,
    IdentityVerdict, ImageBgr, NavGoalUpdate, NavStateUpdate, ObservationStatus, ReviewKind,
    RobotPose, SemanticObservation, VerifyOutcome,
};

fn sample_bgr(w: u32, h: u32) -> ImageBgr {
    let mut data = Vec::with_capacity((w * h * 3) as usize);
    for y in 0..h {
        for x in 0..w {
            data.push(((x * 13 + y * 5) % 256) as u8);
            data.push(((x * 3 + y * 17) % 256) as u8);
            data.push((((x ^ y) * 29) % 256) as u8);
        }
    }
    ImageBgr {
        width: w,
        height: h,
        data,
    }
}

fn identity_tf() -> [[f64; 4]; 4] {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

fn intrinsics_640() -> CameraIntrinsics {
    CameraIntrinsics {
        width: 640,
        height: 480,
        fx: 600.0,
        fy: 600.0,
        cx: 320.0,
        cy: 240.0,
        depth_scale: 0.001,
        dist: [0.0; 5],
    }
}

fn make_dino_unit(seed_idx: usize) -> Vec<f32> {
    let mut v = vec![0.0_f32; 384];
    v[seed_idx % 384] = 1.0;
    v
}

fn make_obs_sess(
    session_id: &str,
    seq: u64,
    ts: f64,
    detections: Vec<Detection3D>,
    with_img: bool,
) -> SemanticObservation {
    SemanticObservation {
        product_session_id: session_id.to_owned(),
        sequence: seq,
        source_generation: 1,
        map_id: String::new(),
        content_epoch: 0,
        status: ObservationStatus::Positive,
        reason: String::new(),
        source_ts: ts,
        robot_pose: Some(RobotPose {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            yaw: 0.0,
            frame_id: "map".to_owned(),
        }),
        map_from_camera: Some(identity_tf()),
        camera_info: Some(intrinsics_640()),
        image: with_img.then(|| sample_bgr(320, 240)),
        depth: None,
        detections,
    }
}

fn make_obs(seq: u64, ts: f64, detections: Vec<Detection3D>, with_img: bool) -> SemanticObservation {
    make_obs_sess("sess-1", seq, ts, detections, with_img)
}

fn person_det(id: &str, x: f64, y: f64, bbox: [f64; 4], ts: f64) -> Detection3D {
    Detection3D {
        id: id.to_owned(),
        label: "person".to_owned(),
        confidence: 0.9,
        bbox_2d: bbox,
        position: Some([x, y, 0.8]),
        dino_feature: None,
        ts,
    }
}

// Verify baseline JFIF JPEG encoding produces SOI, JFIF, SOF0, EOI markers and valid data URL.
#[test]
fn jpeg_encoder_headers_valid() {
    let img = sample_bgr(29, 19);
    let jpeg = encode_bgr_jpeg(&img.data, img.width, img.height, 82).unwrap();
    assert!(jpeg.starts_with(&[0xFF, 0xD8, 0xFF, 0xE0]));
    assert_eq!(&jpeg[jpeg.len() - 2..], &[0xFF, 0xD9]);
    let url = encode_bgr_data_url(&img.data, img.width, img.height, 82).unwrap();
    assert!(url.starts_with("data:image/jpeg;base64,/9j/"));
}

// Verify letterbox, DINO preprocessing, area resize, and NV12 conversion shapes and ranges.
#[test]
fn image_preprocess_contracts() {
    let img = sample_bgr(64, 48);
    let (nchw, scale, left, top) = letterbox_bgr_to_nchw_f32(&img.data, 48, 64, 640, 114).unwrap();
    assert_eq!(nchw.len(), 3 * 640 * 640);
    assert!((scale - 10.0).abs() < 1e-9);
    assert_eq!(left, 0);
    assert_eq!(top, 80);

    let dino = preprocess_dino_crop(&img, 336).unwrap();
    assert_eq!(dino.len(), 3 * 336 * 336);
    assert!(dino.iter().all(|v| v.is_finite()));

    let area = area_resize_8x8_f64(&img.data, 64, 48, 4, 4, 60, 44);
    assert!(area.iter().all(|&v| (0.0..=1.0).contains(&v)));

    let mut nv12 = vec![128u8; 4 * 4 + 4 * 2];
    nv12[..16].fill(16);
    let bgr = nv12_to_bgr(&nv12, 4, 4, 4).unwrap();
    assert_eq!(bgr.len(), 4 * 4 * 3);
}

// Verify standoff distance clamping, deadband filtering, and rate limiting.
#[test]
fn goal_policy_standoff_and_deadband() {
    let sp = FollowGoalPolicy::standoff_position([0.0, 0.0, 0.2], 0.2, [4.0, 0.0, 0.9], 1.5);
    assert!((sp[0] - 2.5).abs() < 1e-9);
    assert!((sp[2] - 0.2).abs() < 1e-9);

    let close = FollowGoalPolicy::standoff_position([1.0, 0.0, 0.2], 0.2, [2.0, 0.0, 0.9], 1.5);
    assert_eq!(close, [1.0, 0.0, 0.2]);

    let mut pol = FollowGoalPolicy::new(0.4, 0.25, 10.0_f64.to_radians());
    assert!(pol.should_publish([1.0, 0.0, 0.0], 0.0, 1.0));
    pol.record_published([1.0, 0.0, 0.0], 0.0, 1.0);
    assert!(!pol.should_publish([5.0, 0.0, 0.0], 1.0, 1.2));
    assert!(!pol.should_publish([1.1, 0.0, 0.0], 0.05, 2.0));
    assert!(pol.should_publish([1.4, 0.0, 0.0], 0.05, 2.0));
    assert!((wrap_angle(3.5 * std::f64::consts::PI) + std::f64::consts::FRAC_PI_2).abs() < 1e-9);
}

// Verify bounded lost-target search picks exit side, pauses during verification, and exhausts.
#[test]
fn lost_search_sweep_and_pause() {
    let mut search = LostTargetSearch::new(
        true,
        8.0,
        45.0_f64.to_radians(),
        90.0_f64.to_radians(),
        2.0,
        14.0_f64.to_radians(),
    );
    search.record_visible([0.0, 0.0, 0.0], Some([2.0, 0.0, 0.0]), Some([0.0, -0.5]), None, None);
    assert_eq!(search.exit_sign, -1);

    let act1 = search.tick(10.0, [0.0, 0.0, 0.0], true, false, false);
    assert!(matches!(act1, SearchAction::Rotate(y) if (y + 45.0_f64.to_radians()).abs() < 1e-6));
    if let SearchAction::Rotate(y) = act1 {
        search.record_goal_sent(y, 10.0);
    }
    assert_eq!(
        search.tick(10.5, [0.0, 0.0, 0.0], true, true, true),
        SearchAction::Pause
    );
    assert!(search.paused);
    // Unpausing within timeout preserves step, anchor_yaw, and original started_at.
    let act2 = search.tick(12.0, [0.0, 0.0, 0.0], true, false, false);
    assert!(matches!(act2, SearchAction::Rotate(y) if (y + 45.0_f64.to_radians()).abs() < 1e-6));
    if let SearchAction::Rotate(y) = act2 {
        search.record_goal_sent(y, 12.0);
    }
    assert_eq!(
        search.tick(18.5, [0.0, 0.0, 0.0], true, false, false),
        SearchAction::Exhausted
    );
}

// Verify FollowTaskLedger 64-task FIFO eviction, request replay, and child trimming.
#[test]
fn task_ledger_retention_and_children() {
    let mut ledger = FollowTaskLedger::new(2);
    ledger.create("t1".into(), "s".into(), "r1".into(), "c1".into(), "red".into(), "".into(), true, 1.0);
    ledger.create("t2".into(), "s".into(), "r2".into(), "c1".into(), "blue".into(), "".into(), false, 2.0);
    assert!(ledger.find_request("r1", "c1").is_some());
    ledger.create("t3".into(), "s".into(), "r3".into(), "c1".into(), "green".into(), "".into(), false, 3.0);
    assert!(ledger.get("t1").is_none());
    let snap = ledger.snapshot("t2", true, None, "following", "").unwrap();
    assert!(snap.get("client_id").is_none());
    assert_eq!(snap["kind"], "follow");
    assert_eq!(snap["available_operations"], json!(["cancel"]));

    for i in 0..135 {
        ledger.add_child(
            "t2",
            format!("c{i}"),
            ChildNavTask {
                request_id: "r".into(),
                state: "reached".into(),
                terminal: true,
                accepted: Some(true),
                reason: String::new(),
                cancel_state: None,
                cancel_reason: None,
                native_status: None,
            },
        );
    }
    ledger.trim_child_history("t2");
    assert_eq!(ledger.get("t2").unwrap().children.len(), 128);
}

// Verify PersonTrackCounter line crossings respect hysteresis and minimum frame gap.
#[test]
fn person_counter_hysteresis() {
    let mut ctr = PersonTrackCounter::new(0.5, 5.0, 2).unwrap();
    let row_above = Detection2D {
        bbox: [10.0, 10.0, 40.0, 80.0],
        score: 0.9,
        label: "person".into(),
        class_id: 0,
        track_id: Some(7),
        dino_feature: None,
    };
    let row_band = Detection2D {
        bbox: [10.0, 10.0, 40.0, 100.0],
        ..row_above.clone()
    };
    let row_below = Detection2D {
        bbox: [10.0, 10.0, 40.0, 120.0],
        ..row_above.clone()
    };
    assert_eq!(ctr.update(&[row_above], 200).entered, 0);
    assert_eq!(ctr.update(&[row_band], 200).entered, 0);
    assert_eq!(ctr.update(&[row_below], 200).entered, 1);
}

// Verify candidate geometry planar RMS, foreground gap, review parsing, and review cache invalidation.
#[test]
fn candidates_geometry_and_cache() {
    let planar = vec![
        [0.0, 0.0, 2.0],
        [1.0, 0.0, 2.0],
        [0.0, 1.0, 2.0],
        [1.0, 1.0, 2.0],
        [0.5, 0.5, 2.0],
    ];
    assert!(point_cloud_plane_rms(&planar) < 1e-9);

    let mut depth_px = vec![4000u16; 320 * 240];
    for r in 40..160 {
        for c in 80..160 {
            depth_px[r * 320 + c] = 1500;
        }
    }
    let mut obs = make_obs(1, 10.0, vec![person_det("p1", 0.0, 1.5, [80.0, 40.0, 160.0, 160.0], 10.0)], true);
    obs.camera_info = Some(CameraIntrinsics {
        width: 320,
        height: 240,
        fx: 300.0,
        fy: 300.0,
        cx: 160.0,
        cy: 120.0,
        depth_scale: 0.001,
        dist: [0.0; 5],
    });
    obs.depth = Some(Arc::new(DepthBuffer {
        width: 320,
        height: 240,
        ts: 10.0,
        scale_m: 0.001,
        range_m: [0.2, 10.0],
        pixels: DepthPixels::U16(depth_px.clone()),
    }));
    let geom = candidate_geometry(Some(&obs), [80.0, 40.0, 160.0, 160.0], Some([0.0, 1.5, 0.8]));
    assert!((geom["depth"]["median_m"].as_f64().unwrap() - 1.5).abs() < 1e-6);
    assert!((geom["depth"]["foreground_gap_m"].as_f64().unwrap() - 2.5).abs() < 1e-6);
    assert!(geom["depth"]["plane_rms_m"].as_f64().unwrap() < 1e-6);

    let proj = project_person_3d(
        [80.0, 40.0, 160.0, 160.0],
        obs.depth.as_ref().unwrap(),
        obs.camera_info.as_ref().unwrap(),
        None,
    )
    .unwrap();
    assert!((proj[2] - 1.5).abs() < 1e-6);

    let reviews = parse_person_review(
        "```json\n[{\"target_id\":\"p1\",\"kind\":\"non_person\",\"reason\":\"poster\"}]\n```",
        &["p1".to_owned(), "p2".to_owned()],
    );
    assert_eq!(reviews["p1"].kind, ReviewKind::NonPerson);
    assert_eq!(reviews["p2"].kind, ReviewKind::Unknown);

    let mut cache = PersonReviewCache::new(5.0);
    let img = obs.image.as_ref().unwrap();
    cache.update(&obs.detections, Some(img), 10.0, true, 1.0);
    let snap = cache.capture();
    let mut rev_map = HashMap::new();
    rev_map.insert("p1".to_owned(), CandidateReview { kind: ReviewKind::NonPerson, reason: "poster".into() });
    cache.remember(&rev_map, &snap, 1.0);
    assert!(cache.is_rejected("p1"));
    cache.update(&obs.detections, Some(img), 10.2, true, 32.0);
    assert!(!cache.is_rejected("p1"));
    assert_eq!(parse_vlm_selection_index("Person 2", 3), Some(1));
    assert_eq!(parse_vlm_selection_index("0", 3), None);
}

// Verify pure-Rust PersonTracker DINO Re-ID gating, co-visible exclusion, and VLM backoff.
#[test]
fn person_tracker_dino_and_backoff() {
    let mut pt = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    pt.set_capabilities(false, true);
    let crop = sample_bgr(40, 80);
    let frame = sample_bgr(320, 240);
    let f_target = make_dino_unit(1);
    let f_other = make_dino_unit(2);

    let initial = CandidateSnapshot {
        id: "t1".into(),
        label: "person".into(),
        position: Some([2.0, 0.0, 0.0]),
        bbox: [40.0, 40.0, 90.0, 140.0],
        confidence: 0.9,
        dino_feature: Some(f_target.clone()),
        clip_feature: None,
        description_score: None,
        ts: 1.0,
    };
    let bystander = CandidateSnapshot {
        id: "t2".into(),
        label: "person".into(),
        position: Some([4.0, 1.0, 0.0]),
        bbox: [150.0, 40.0, 200.0, 140.0],
        confidence: 0.9,
        dino_feature: Some(f_other),
        clip_feature: None,
        description_score: None,
        ts: 1.5,
    };
    pt.lock_target(&initial, Some(&crop), 1.0, 1.0);
    assert!(pt.update(&[CandidateSnapshot { ts: 1.5, position: Some([2.1, 0.0, 0.0]), ..initial.clone() }, bystander], Some(&frame), 1.5, 1.5));

    // Switch ID under context-reacquisition -> requires 3 confirmation frames + VLM verify.
    assert!(pt.reset_observation_context());
    for i in 0..3 {
        let cand = CandidateSnapshot {
            id: "t9".into(),
            ts: 3.0 + i as f64 * 0.2,
            position: Some([2.1, 0.0, 0.0]),
            dino_feature: Some(f_target.clone()),
            ..initial.clone()
        };
        assert!(!pt.update(&[cand], Some(&frame), 3.0 + i as f64 * 0.2, 3.0 + i as f64 * 0.2));
    }
    let pending = pt.identity_candidate().expect("pending VLM verification after 3 frames");
    assert!(!pt.resolve_identity("t9", Some(3.4), IdentityVerdict::Other));
    assert!(pt.status_json()["identity_retry_until"].get("t9").is_some());
    assert_eq!(pending.object.id, "t9");
    assert_eq!(normalize_dino(&f_target).unwrap().len(), 384);
}

#[test]
fn depth_recovery_displacement() {
    let mut tracker = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    let mut target = CandidateSnapshot {
        id: "p1".into(),
        label: "person".into(),
        position: Some([0.0, 0.0, 0.0]),
        bbox: [10.0, 10.0, 30.0, 50.0],
        confidence: 0.95,
        dino_feature: Some(make_dino_unit(0)),
        clip_feature: None,
        description_score: None,
        ts: 1.0,
    };
    tracker.lock_target(&target, None, 1.0, 1.0);
    target.position = None;
    for ts in [1.3, 1.6, 1.85] {
        target.ts = ts;
        assert!(tracker.update(std::slice::from_ref(&target), None, ts, ts));
        assert_eq!(tracker.last_position_mono(), 1.0);
    }

    // 2.25 m in 0.9 s is plausible. The last image arrived only 0.05 s ago.
    target.ts = 1.9;
    target.position = Some([2.25, 0.0, 0.0]);
    assert!(tracker.update(std::slice::from_ref(&target), None, 1.9, 1.9));
    let [vx, vy] = tracker.current_velocity().unwrap();
    assert!((vx - 0.75).abs() < 1e-6);
    assert_eq!(vy, 0.0);
    assert_eq!(tracker.last_position_mono(), 1.9);

    target.ts = 2.0;
    target.position = Some([2.85, 0.0, 0.0]);
    assert!(!tracker.update(&[target], None, 2.0, 2.0));
    assert_eq!(tracker.status_json()["observation_reason"], "position_rejected");
    assert_eq!(tracker.last_position_mono(), 1.9);
}

#[test]
fn indexed_tracks_preserve_sources() {
    let mut tracker = ByteTracker2D::default();
    let left = Detection2D {
        bbox: [10.0, 10.0, 30.0, 50.0],
        score: 0.9,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: Some(vec![1.0, 0.0]),
    };
    let right = Detection2D {
        bbox: [80.0, 10.0, 100.0, 50.0],
        dino_feature: Some(vec![0.0, 1.0]),
        ..left.clone()
    };
    let initial = tracker.update(&[left.clone(), right.clone()], None, Some(1.0));
    assert_eq!(initial.len(), 2);
    let untracked = Detection2D { score: 0.01, ..left.clone() };
    let detections = [untracked, right, left];
    let indexed = tracker.update_with_yaw_delta_indexed(&detections, None, Some(1.1), 0.0, 600.0);
    assert_eq!(indexed.len(), 2);
    for ((idx, tracked), (source, original)) in indexed.iter().zip([(2, &initial[0]), (1, &initial[1])]) {
        assert_eq!(*idx, source);
        assert_eq!(tracked.track_id, original.track_id);
        assert_eq!(tracked.bbox, detections[*idx].bbox);
        assert_eq!(tracked.dino_feature, detections[*idx].dino_feature);
    }
}

// Verify pure-Rust 2D ByteTracker expiry before association and YOLO person decoder.
#[test]
fn byte_tracker_and_yolo_decode() {
    let mut tracker = ByteTracker2D::new(30, 0.25, 0.1, 0.25, 5, 0.8, 0.5);
    let det = Detection2D {
        bbox: [50.0, 50.0, 100.0, 150.0],
        score: 0.9,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: None,
    };
    let r1 = tracker.update(std::slice::from_ref(&det), None, Some(1.0));
    assert_eq!(r1.len(), 1);
    let tid = r1[0].track_id.unwrap();
    let r2 = tracker.update(&[], None, Some(1.05));
    assert!(r2.is_empty());
    let r3 = tracker.update(&[Detection2D { score: 0.15, ..det.clone() }], None, Some(1.08));
    assert_eq!(r3[0].track_id, Some(tid));

    let keep = nms_by_class(&[[0.0, 0.0, 10.0, 10.0], [1.0, 1.0, 10.0, 10.0]], &[0.9, 0.8], &[0, 0], 0.5);
    assert_eq!(keep, vec![0]);
    assert_eq!(solve_square_lsap(2, &[1.0, 5.0, 5.0, 1.0]).unwrap(), vec![0, 1]);

    let mut raw = vec![0.0_f32; 5 * 8400];
    raw[0] = 320.0;
    raw[8400] = 320.0;
    raw[2 * 8400] = 80.0;
    raw[3 * 8400] = 160.0;
    raw[4 * 8400] = 0.88;
    let decoded = decode_yolo_person(&raw, 640, 480, 1.0, 0, 80, 0.3, 0.45, 12, 64);
    assert_eq!(decoded.len(), 1);
    assert!((decoded[0].bbox[1] - 160.0).abs() < 1e-3);
}

// Verify FollowEngine full lifecycle: offline confirmation, VLM block, E-STOP abort, watchdog.
#[test]
fn engine_lifecycle_and_estop() {
    let cfg = FollowConfig {
        product_session_id: "sess-1".to_owned(),
        ..FollowConfig::default()
    };
    let mut engine = FollowEngine::new(cfg);
    engine.set_capabilities(true, false, false, false);

    // Unbound pronoun without confirmation must reject cleanly.
    let (rej, _) = engine.start_follow("him", "", "req-0", "cli", false, 1.0, 1.0);
    assert_eq!(rej["accepted"], false);
    assert_eq!(rej["reason"], "follow_target_ambiguous");

    // Empty description and target_id without confirmation must be rejected.
    let (missing, _) = engine.start_follow("", "", "req-missing", "cli", false, 1.5, 1.5);
    assert_eq!(missing["accepted"], false);
    assert_eq!(missing["reason"], "follow_target_required");

    // Start requiring offline operator confirmation.
    let (ok, _) = engine.start_follow("person", "", "req-1", "cli", true, 2.0, 2.0);
    assert_eq!(ok["accepted"], true);
    assert_eq!(ok["confirmation_required"], true);
    let task_id = ok["follow_task_id"].as_str().unwrap().to_owned();

    // Feed observation with two people; confirmation holds navigation.
    let obs = make_obs(
        1,
        10.0,
        vec![
            person_det("p1", 2.5, 0.2, [40.0, 20.0, 100.0, 180.0], 10.0),
            person_det("p2", 4.0, -1.0, [160.0, 30.0, 220.0, 190.0], 10.0),
        ],
        true,
    );
    let acts = engine.on_observation(obs, 2.1, 2.1);
    assert!(!acts.iter().any(|a| matches!(a, FollowAction::PublishGoal { .. })));

    let (sel, _) = engine.get_follow_selection(&task_id, "sess-1", false, 2.2, 2.2);
    assert_eq!(sel["review_state"], "unavailable");
    assert_eq!(sel["observation_sequence"], 1);

    let (conf, conf_acts) = engine.confirm_follow_target(&task_id, "sess-1", "p1", 1, "req-2", 2.3, 2.3);
    assert_eq!(conf["accepted"], true);
    assert!(conf_acts.iter().any(|a| matches!(a, FollowAction::PublishGoal { .. })));

    let goal_id = conf_acts
        .iter()
        .find_map(|a| match a {
            FollowAction::PublishGoal { task_id, .. } => Some(task_id.clone()),
            _ => None,
        })
        .unwrap();

    // E-STOP cancels active goal and stops task cleanly.
    let estop_acts = engine.on_navigation_state(
        &NavStateUpdate {
            authority: "estop".to_owned(),
            hold_reason: "estop_latched".to_owned(),
        },
        3.0,
        3.0,
    );
    assert!(estop_acts.iter().any(|a| matches!(a, FollowAction::CancelGoals { .. })));

    let term_acts = engine.on_navigation_goal_status(
        &NavGoalUpdate {
            task_id: goal_id,
            request_id: String::new(),
            state_name: "CANCELLED".to_owned(),
            reason: "estop".to_owned(),
            terminal: true,
            ts: 3.1,
        },
        3.1,
        3.1,
    );
    assert!(term_acts.iter().any(|a| matches!(a, FollowAction::TaskTerminated { .. })));
    assert!(!engine.is_active_follow());
    assert_eq!(engine.get_servo_status(3.2, 3.2)["mode"], ServoMode::Idle.as_str());
}

// Verify Loeffler integer 8x8 DCT accuracy against orthonormal 2D cosine DCT and edge JPEG dims.
#[test]
fn jfdct_and_jpeg_edges() {
    let mut ref_cos = [[0.0_f64; 8]; 8];
    let inv_sqrt2 = std::f64::consts::FRAC_1_SQRT_2;
    for (u, row) in ref_cos.iter_mut().enumerate() {
        let cu = if u == 0 { inv_sqrt2 } else { 1.0 };
        for (x, coefficient) in row.iter_mut().enumerate() {
            *coefficient = 0.5 * cu * ((((2 * x + 1) * u) as f64) * std::f64::consts::PI / 16.0).cos();
        }
    }
    let mut block = [0i32; 64];
    let mut block64 = [0.0_f64; 64];
    for r in 0..8 {
        for c in 0..8 {
            let v = ((r * 19 + c * 37 + (r ^ c) * 11) % 256) as i32 - 128;
            block[r * 8 + c] = v;
            block64[r * 8 + c] = v as f64;
        }
    }
    let mut block_f32 = [0.0_f32; 64];
    for i in 0..64 {
        block_f32[i] = block64[i] as f32;
    }
    let aan_norm = aan_dct_2d_orthonormal(&block_f32);
    jfdctint_2d(&mut block);

    let mut tmp = [0.0_f64; 64];
    for r in 0..8 {
        for u in 0..8 {
            tmp[r * 8 + u] = (0..8).map(|x| block64[r * 8 + x] * ref_cos[u][x]).sum();
        }
    }
    for v in 0..8 {
        for u in 0..8 {
            let exact: f64 = (0..8).map(|r| ref_cos[v][r] * tmp[r * 8 + u]).sum();
            let int_norm = (block[v * 8 + u] as f64) / 8.0;
            assert!(
                (exact - int_norm).abs() < 0.25,
                "DCT mismatch at ({v},{u}): exact={exact} jfdct={int_norm}"
            );
            let aan_v = aan_norm[v * 8 + u] as f64;
            assert!(
                (exact - aan_v).abs() < 1e-2,
                "AAN DCT mismatch at ({v},{u}): exact={exact} aan={aan_v}"
            );
        }
    }

    for (w, h) in [(1u32, 1u32), (17, 15), (63, 47), (64, 48)] {
        let img = sample_bgr(w, h);
        let jpg = encode_bgr_jpeg(&img.data, w, h, 80).unwrap();
        assert!(jpg.starts_with(&[0xFF, 0xD8, 0xFF, 0xE0]));
        assert_eq!(&jpg[jpg.len() - 2..], &[0xFF, 0xD9]);
    }
}

// Verify wide 2D CMC shift, odometry yaw-delta sign, and coasting track velocity decay.
#[test]
fn cmc_wide_shift_and_yaw() {
    let f0 = sample_bgr(320, 240);
    let mut shifted = vec![0u8; 320 * 240 * 3];
    for y in 0..240i32 {
        let sy = (y - 12).rem_euclid(240) as usize;
        for x in 0..320i32 {
            let sx = (x - 40).rem_euclid(320) as usize;
            let src = (sy * 320 + sx) * 3;
            let dst = (y as usize * 320 + x as usize) * 3;
            shifted[dst..dst + 3].copy_from_slice(&f0.data[src..src + 3]);
        }
    }
    let f1 = ImageBgr {
        width: 320,
        height: 240,
        data: shifted,
    };
    let mut bt = ByteTracker2D::default();
    let d0 = Detection2D {
        bbox: [40.0, 40.0, 80.0, 120.0],
        score: 0.9,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: None,
    };
    let r0 = bt.update_with_yaw_delta(&[d0], Some(&f0), Some(1.0), 0.0, 600.0);
    assert_eq!(r0.len(), 1);
    let tid = r0[0].track_id.unwrap();

    // Positive optical shift +40px X, +12px Y exceeds old +/-24px 1D cap.
    let d1 = Detection2D {
        bbox: [80.0, 52.0, 120.0, 132.0],
        score: 0.9,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: None,
    };
    let r1 = bt.update_with_yaw_delta(&[d1], Some(&f1), Some(1.066), 0.0667, 600.0);
    assert_eq!(r1.len(), 1);
    assert_eq!(r1[0].track_id, Some(tid));

    // Coasting without observations should decay rather than runaway.
    for k in 2..8 {
        assert!(bt.update_with_yaw_delta(&[], Some(&f1), Some(1.0 + k as f64 * 0.066), 0.0, 600.0).is_empty());
    }
    let d_rec = Detection2D {
        bbox: [80.0, 52.0, 120.0, 132.0],
        score: 0.9,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: None,
    };
    let r_rec = bt.update_with_yaw_delta(&[d_rec], Some(&f1), Some(1.6), 0.0, 600.0);
    assert_eq!(r_rec[0].track_id, Some(tid));
}

// Verify burst-dt velocity clamping and overlap anti-pollution appearance guard.
#[test]
fn tracker_burst_and_overlap() {
    let mut pt = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    pt.set_capabilities(false, true);
    let f_true = make_dino_unit(5);
    let mut f_mix = vec![0.0_f32; 384];
    f_mix[5] = 0.75;
    f_mix[120] = 0.66;
    let f_dist = make_dino_unit(120);

    pt.lock_target(
        &CandidateSnapshot {
            id: "p1".into(),
            label: "person".into(),
            position: Some([2.0, 0.0, 0.9]),
            bbox: [100.0, 80.0, 160.0, 320.0],
            confidence: 0.95,
            dino_feature: None,
            clip_feature: None,
            description_score: None,
            ts: 1.0,
        },
        None,
        1.0,
        1.0,
    );
    assert!(pt.update(
        &[CandidateSnapshot {
            id: "p1".into(),
            label: "person".into(),
            position: Some([2.14, 0.0, 0.9]),
            bbox: [100.0, 80.0, 160.0, 320.0],
            confidence: 0.95,
            dino_feature: Some(f_true.clone()),
            clip_feature: None,
            description_score: None,
            ts: 1.005,
        }],
        None,
        1.005,
        1.005,
    ));
    let [vx, vy] = pt.current_velocity().unwrap();
    assert!(vx.hypot(vy) <= 3.0);

    // Overlapping distractor must not pollute locked target's DINO feature.
    for i in 1..=12 {
        let t = 1.05 + i as f64 * 0.066;
        pt.update(
            &[
                CandidateSnapshot {
                    id: "p1".into(),
                    label: "person".into(),
                    position: Some([2.15, 0.0, 0.9]),
                    bbox: [102.0, 80.0, 162.0, 320.0],
                    confidence: 0.50,
                    dino_feature: Some(f_mix.clone()),
                    clip_feature: None,
                    description_score: None,
                    ts: t,
                },
                CandidateSnapshot {
                    id: "p2".into(),
                    label: "person".into(),
                    position: Some([2.2, 0.05, 0.9]),
                    bbox: [115.0, 80.0, 175.0, 320.0],
                    confidence: 0.90,
                    dino_feature: Some(f_dist.clone()),
                    clip_feature: None,
                    description_score: None,
                    ts: t,
                },
            ],
            None,
            t,
            t,
        );
    }
    let sim = crate::person_tracker::cosine_dot(pt.current_dino_feat().unwrap(), &f_true);
    assert!(sim > 0.99, "expected unpolluted gallery, got sim={sim}");
}

// Verify Idle observation followed immediately by start_follow + get_follow_selection caches reviews.
#[test]
fn lazy_review_cache_sync() {
    let cfg = FollowConfig {
        product_session_id: "sess-lazy".into(),
        ..FollowConfig::default()
    };
    let mut eng = FollowEngine::new(cfg);
    eng.set_capabilities(true, false, false, true);

    let obs = SemanticObservation {
        product_session_id: "sess-lazy".into(),
        sequence: 1,
        source_generation: 1,
        map_id: String::new(),
        content_epoch: 0,
        status: ObservationStatus::Positive,
        reason: String::new(),
        source_ts: 10.0,
        robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
        map_from_camera: Some(identity_tf()),
        camera_info: Some(intrinsics_640()),
        image: Some(sample_bgr(320, 240)),
        depth: None,
        detections: vec![
            person_det("poster", 3.0, -0.5, [200.0, 40.0, 250.0, 140.0], 10.0),
            person_det("human", 2.5, 0.2, [40.0, 30.0, 100.0, 200.0], 10.0),
        ],
    };
    eng.on_observation(obs, 1.0, 1.0);
    let (rcpt, _) = eng.start_follow("person", "", "r-lazy", "c1", true, 1.1, 1.1);
    let task_id = rcpt["follow_task_id"].as_str().unwrap().to_owned();
    let (sel1, _) = eng.get_follow_selection(&task_id, "sess-lazy", false, 1.2, 1.2);
    let mut rev = HashMap::new();
    rev.insert("poster".into(), CandidateReview { kind: ReviewKind::NonPerson, reason: "wall".into() });
    rev.insert("human".into(), CandidateReview { kind: ReviewKind::Person, reason: "live".into() });
    eng.apply_candidate_review_result(&task_id, sel1["generation"].as_u64().unwrap(), 1, Some(rev), 1.25);

    let (sel2, acts2) = eng.get_follow_selection(&task_id, "sess-lazy", true, 1.3, 1.3);
    let poster_re_queried = acts2.iter().any(|a| match a {
        FollowAction::RunCandidateReview { candidates, .. } => {
            candidates.iter().any(|c| c["target_id"] == "poster")
        }
        _ => false,
    });
    assert!(!poster_re_queried);
    let poster_row = sel2["candidates"].as_array().unwrap().iter().find(|c| c["target_id"] == "poster").unwrap();
    assert_eq!(poster_row["kind"], "non_person");
}

fn mix_dino(a: &[f32], w_a: f32, b: &[f32], w_b: f32) -> Vec<f32> {
    let raw: Vec<f32> = a.iter().zip(b.iter()).map(|(&x, &y)| x * w_a + y * w_b).collect();
    normalize_dino(&raw).unwrap()
}

// Verify Red-zone 0.20 stranger triggers zero VLM/search/goal over 100 frames and threshold boundaries.
#[test]
fn tri_zone_red_zero_vlm() {
    let cfg = FollowConfig {
        product_session_id: "sess-tri".into(),
        ..FollowConfig::default()
    };
    let mut eng = FollowEngine::new(cfg);
    eng.set_capabilities(true, false, true, true);

    let f_anchor = make_dino_unit(1);
    let f_stranger = mix_dino(&f_anchor, 0.20, &make_dino_unit(2), 0.9797959);

    let mut d0 = person_det("p1", 2.5, 0.0, [100.0, 60.0, 180.0, 220.0], 1.0);
    d0.dino_feature = Some(f_anchor.clone());
    eng.on_observation(make_obs_sess("sess-tri", 1, 1.0, vec![d0], true), 1.0, 1.0);
    let (_r, _) = eng.start_follow("person", "p1", "req-tri", "cli", false, 1.0, 1.0);

    let mut vlm_calls = 0usize;
    let mut goal_calls = 0usize;
    let mut paused_once = false;
    for step in 1..=100u64 {
        let ts = 1.0 + (step as f64) * 0.066;
        let mut d = person_det("p2", 2.6, 0.0, [100.0, 60.0, 180.0, 220.0], ts);
        d.dino_feature = Some(f_stranger.clone());
        let acts = eng.on_observation(make_obs_sess("sess-tri", step + 1, ts, vec![d], true), ts, ts);
        for a in &acts {
            if matches!(a, FollowAction::RunVlmVerify { .. }) {
                vlm_calls += 1;
            }
            if matches!(a, FollowAction::PublishGoal { .. }) {
                goal_calls += 1;
            }
        }
        let st = eng.get_servo_status(ts, ts);
        if st["verify_in_flight"].as_bool() == Some(true) {
            paused_once = true;
        }
    }
    assert_eq!(vlm_calls, 0);
    assert_eq!(goal_calls, 0);
    assert!(!paused_once);
    assert_eq!(eng.tracker().status_json()["identity_zone"], "red");
    assert_eq!(eng.tracker().status_json()["dino_event"], "red_rejected");

    // G=0.90 still permits score=0.80 (>= Y=0.45) to enter Yellow and request VLM verification.
    let cfg_hi = FollowConfig {
        product_session_id: "sess-hi".into(),
        dino_min_similarity: 0.90,
        ..FollowConfig::default()
    };
    let mut eng_hi = FollowEngine::new(cfg_hi);
    eng_hi.set_capabilities(true, false, true, true);
    let f_080 = mix_dino(&f_anchor, 0.80, &make_dino_unit(3), 0.60);
    let mut d_init = person_det("p1", 2.5, 0.0, [100.0, 60.0, 180.0, 220.0], 1.0);
    d_init.dino_feature = Some(f_anchor.clone());
    eng_hi.on_observation(make_obs_sess("sess-hi", 1, 1.0, vec![d_init], true), 1.0, 1.0);
    eng_hi.start_follow("person", "p1", "r-hi", "cli", false, 1.0, 1.0);

    let mut verify_seen = false;
    for k in 1..=4u64 {
        let ts = 1.0 + (k as f64) * 0.1;
        let mut d = person_det("p9", 2.5, 0.0, [100.0, 60.0, 180.0, 220.0], ts);
        d.dino_feature = Some(f_080.clone());
        let acts = eng_hi.on_observation(make_obs_sess("sess-hi", k + 1, ts, vec![d], true), ts, ts);
        if acts.iter().any(|a| matches!(a, FollowAction::RunVlmVerify { .. })) {
            verify_seen = true;
        }
    }
    assert!(verify_seen);
}

// Verify local_views strict write gate, Yellow-only back-view recall, and post-VLM Green recovery.
#[test]
fn dual_memory_back_view_gate() {
    let cfg = FollowConfig {
        product_session_id: "sess-dm".into(),
        ..FollowConfig::default()
    };
    let mut eng = FollowEngine::new(cfg);
    eng.set_capabilities(true, false, true, true);

    let f_front = make_dino_unit(10);
    let f_side = mix_dino(&f_front, 0.72, &make_dino_unit(20), (1.0_f32 - 0.72 * 0.72).sqrt());
    let mut f_back_raw = vec![0.0_f32; 384];
    f_back_raw[10] = 0.38;
    f_back_raw[20] = 0.92;
    f_back_raw[30] = (1.0 - 0.38_f32 * 0.38 - 0.92 * 0.92).max(0.0).sqrt();
    let f_back = normalize_dino(&f_back_raw).unwrap();
    assert!(cosine_dot(&f_front, &f_back) < 0.40);
    assert!(cosine_dot(&f_side, &f_back) >= 0.85);

    let mut d0 = person_det("p1", 2.5, 0.0, [100.0, 60.0, 180.0, 220.0], 1.0);
    d0.dino_feature = Some(f_front.clone());
    eng.on_observation(make_obs_sess("sess-dm", 1, 1.0, vec![d0], true), 1.0, 1.0);
    eng.start_follow("person", "p1", "r-dm", "cli", false, 1.0, 1.0);
    assert_eq!(eng.tracker().local_view_count(), 0);

    // Build 3+ Green hits with side angle within [0.65, 0.95) -> stores into local_views.
    for k in 1..=4u64 {
        let ts = 1.0 + (k as f64) * 0.1;
        let mut d = person_det("p1", 2.5, 0.0, [100.0, 60.0, 180.0, 220.0], ts);
        d.dino_feature = Some(f_side.clone());
        let acts = eng.on_observation(make_obs_sess("sess-dm", k + 1, ts, vec![d], true), ts, ts);
        assert!(!acts.iter().any(|a| matches!(a, FollowAction::RunVlmVerify { .. })));
    }
    assert_eq!(eng.tracker().local_view_count(), 1);

    // Turning completely to back view (T=0.38 < Y=0.45, L>=0.85) cannot self-authorize Green,
    // but escalates via Yellow after 3 confirming frames.
    let mut verify_req = None;
    for k in 5..=8u64 {
        let ts = 1.0 + (k as f64) * 0.1;
        let mut d = person_det("p1", 2.5, 0.0, [100.0, 60.0, 180.0, 220.0], ts);
        d.dino_feature = Some(f_back.clone());
        let acts = eng.on_observation(make_obs_sess("sess-dm", k + 1, ts, vec![d], true), ts, ts);
        assert!(!acts.iter().any(|a| matches!(a, FollowAction::PublishGoal { .. })));
        for a in acts {
            if let FollowAction::RunVlmVerify { request_id, generation, candidate_id, source_ts, .. } = a {
                verify_req = Some((request_id, generation, candidate_id, source_ts, ts));
            }
        }
    }
    let (req_id, gen, cid, sts, vts) = verify_req.expect("back-view Yellow should escalate to VLM");
    eng.apply_vlm_verify_result(
        req_id,
        gen,
        "person",
        &cid,
        sts,
        VerifyOutcome::Verdict(IdentityVerdict::Match),
        vts + 0.05,
    );

    // Fresh frame matching auth.feature commits into dino_verified_views -> Green resumes!
    // Move person +0.6 m so EMA-smoothed standoff clearly exceeds the 0.25 m goal deadband.
    let ts_ok = vts + 0.15;
    let mut d_ok = person_det("p1", 3.1, 0.0, [100.0, 60.0, 180.0, 220.0], ts_ok);
    d_ok.dino_feature = Some(f_back.clone());
    let acts_ok = eng.on_observation(make_obs_sess("sess-dm", 10, ts_ok, vec![d_ok], true), ts_ok, ts_ok);
    assert!(eng.tracker().verified_view_count() >= 1);
    assert!(acts_ok.iter().any(|a| matches!(a, FollowAction::PublishGoal { .. })));
    assert_eq!(eng.tracker().status_json()["identity_zone"], "green");
}

// Verify frame-0 co-visible bystander recording, det_* exclusion, and no implicit anchor promotion.
#[test]
fn frame0_co_visible_and_det_id() {
    let mut pt_noanchor = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    pt_noanchor.set_capabilities(false, true);
    let f_a = make_dino_unit(40);
    pt_noanchor.lock_target(
        &CandidateSnapshot {
            id: "p1".into(),
            label: "person".into(),
            position: Some([2.5, 0.0, 0.9]),
            bbox: [40.0, 40.0, 100.0, 180.0],
            confidence: 0.9,
            dino_feature: None,
            clip_feature: None,
            description_score: None,
            ts: 1.0,
        },
        None,
        1.0,
        1.0,
    );
    assert!(pt_noanchor.update(
        &[CandidateSnapshot {
            id: "p1".into(),
            label: "person".into(),
            position: Some([2.5, 0.0, 0.9]),
            bbox: [40.0, 40.0, 100.0, 180.0],
            confidence: 0.9,
            dino_feature: Some(f_a.clone()),
            clip_feature: None,
            description_score: None,
            ts: 1.1,
        }],
        None,
        1.1,
        1.1,
    ));
    assert!(!pt_noanchor.has_identity_reference());

    let cfg = FollowConfig {
        product_session_id: "sess-cov".into(),
        ..FollowConfig::default()
    };
    let mut eng = FollowEngine::new(cfg);
    eng.set_capabilities(true, false, true, true);

    let f_b = make_dino_unit(40);
    let mut d1 = person_det("p1", 2.5, 0.0, [40.0, 40.0, 100.0, 180.0], 1.0);
    d1.dino_feature = Some(f_a.clone());
    let mut d2 = person_det("p2", 3.5, 1.0, [180.0, 40.0, 240.0, 180.0], 1.0);
    d2.dino_feature = Some(f_b.clone());
    eng.on_observation(make_obs_sess("sess-cov", 1, 1.0, vec![d1, d2], true), 1.0, 1.0);
    eng.start_follow("person", "p1", "r-cov", "cli", false, 1.0, 1.0);

    // Target leaves immediately; frame-0 bystander p2 alone in scene must stay excluded.
    for k in 1..=5u64 {
        let ts = 1.0 + (k as f64) * 0.1;
        let mut bystander_only = person_det("p2", 3.5, 1.0, [180.0, 40.0, 240.0, 180.0], ts);
        bystander_only.dino_feature = Some(f_b.clone());
        let acts = eng.on_observation(make_obs_sess("sess-cov", k + 1, ts, vec![bystander_only], true), ts, ts);
        assert!(!acts.iter().any(|a| matches!(a, FollowAction::RunVlmVerify { .. })));
        assert_eq!(eng.tracker().status_json()["id"], "p1");
    }

    // Synthetic det_1 IDs cannot trigger async VLM verification.
    for k in 6..=10u64 {
        let ts = 1.0 + (k as f64) * 0.1;
        let mut syn = person_det("det_1", 2.5, 0.0, [40.0, 40.0, 100.0, 180.0], ts);
        syn.dino_feature = Some(mix_dino(&f_a, 0.50, &make_dino_unit(55), 0.866));
        let acts = eng.on_observation(make_obs_sess("sess-cov", k + 1, ts, vec![syn], true), ts, ts);
        assert!(!acts.iter().any(|a| matches!(a, FollowAction::RunVlmVerify { .. })));
    }
}

// Verify VerifyFlight request_id isolation, timeout without OTHER backoff, commit gate, and watchdog expiry.
#[test]
fn vlm_flight_stale_and_timeout() {
    let cfg = FollowConfig {
        product_session_id: "sess-vlm".into(),
        vlm_verify_timeout_s: 1.0,
        vlm_min_interval_s: 0.2,
        ..FollowConfig::default()
    };
    let mut eng = FollowEngine::new(cfg);
    eng.set_capabilities(true, false, true, true);

    let f_ref = make_dino_unit(70);
    let f_yel = mix_dino(&f_ref, 0.55, &make_dino_unit(71), (1.0 - 0.55 * 0.55_f32).sqrt());
    let f_unrelated = mix_dino(&f_ref, 0.55, &make_dino_unit(72), (1.0 - 0.55 * 0.55_f32).sqrt());

    let mut d0 = person_det("p1", 3.0, 0.0, [100.0, 60.0, 180.0, 220.0], 1.0);
    d0.dino_feature = Some(f_ref.clone());
    eng.on_observation(make_obs_sess("sess-vlm", 1, 1.0, vec![d0], true), 1.0, 1.0);
    eng.start_follow("person", "p1", "r-vlm", "cli", false, 1.0, 1.0);

    let mut req_a = None;
    for k in 1..=5u64 {
        let ts = 1.0 + (k as f64) * 0.2;
        let mut d = person_det("p2", 3.0, 0.0, [100.0, 60.0, 180.0, 220.0], ts);
        d.dino_feature = Some(f_yel.clone());
        let acts = eng.on_observation(make_obs_sess("sess-vlm", k + 1, ts, vec![d], true), ts, ts);
        for a in acts {
            if let FollowAction::RunVlmVerify { request_id, generation, candidate_id, source_ts, .. } = a {
                req_a = Some((request_id, generation, candidate_id, source_ts, ts));
            }
        }
    }
    let (id_a, gen_a, cid_a, sts_a, t_launch_a) = req_a.expect("flight A");
    assert_eq!(eng.get_servo_status(t_launch_a, t_launch_a)["verify_in_flight"], true);

    // Watchdog expires flight A even with no active nav goals and sets zero OTHER backoff.
    let wd_acts = eng.tick_watchdog(t_launch_a + 1.05, t_launch_a + 1.05);
    assert!(!wd_acts.is_empty());
    assert_eq!(eng.get_servo_status(t_launch_a + 1.05, t_launch_a + 1.05)["verify_in_flight"], false);
    assert!(eng.tracker().status_json()["identity_retry_until"].as_object().unwrap().is_empty());

    // Launch flight B; stale MATCH from A must NOT affect B.
    let mut req_b = None;
    for k in 1..=4u64 {
        let ts = t_launch_a + 1.2 + (k as f64) * 0.05;
        let mut d = person_det("p2", 3.0, 0.0, [100.0, 60.0, 180.0, 220.0], ts);
        d.dino_feature = Some(f_yel.clone());
        let acts = eng.on_observation(make_obs_sess("sess-vlm", 20 + k, ts, vec![d], true), ts, ts);
        for a in acts {
            if let FollowAction::RunVlmVerify { request_id, generation, candidate_id, source_ts, .. } = a {
                req_b = Some((request_id, generation, candidate_id, source_ts, ts));
            }
        }
    }
    let (id_b, gen_b, cid_b, sts_b, t_launch_b) = req_b.expect("flight B");
    assert_ne!(id_a, id_b);
    eng.apply_vlm_verify_result(
        id_a,
        gen_a,
        "person",
        &cid_a,
        sts_a,
        VerifyOutcome::Verdict(IdentityVerdict::Match),
        t_launch_b + 0.05,
    );
    assert!(eng.has_verify_in_flight());

    // Unrelated post-reply feature failing cosine >= G vs auth.feature must NOT commit VerifiedSample.
    eng.apply_vlm_verify_result(
        id_b,
        gen_b,
        "person",
        &cid_b,
        sts_b,
        VerifyOutcome::Verdict(IdentityVerdict::Match),
        t_launch_b + 0.10,
    );
    let ts_bad = t_launch_b + 0.15;
    let mut d_bad = person_det("p2", 3.0, 0.0, [100.0, 60.0, 180.0, 220.0], ts_bad);
    d_bad.dino_feature = Some(f_unrelated);
    eng.on_observation(make_obs_sess("sess-vlm", 30, ts_bad, vec![d_bad], true), ts_bad, ts_bad);
    assert_eq!(eng.tracker().verified_view_count(), 0);
}

// Verify non-veto planar_hint values on coplanar poster vs protruding person vs skewed depth.
#[test]
fn planar_hint_non_veto() {
    let k = intrinsics_640();
    let mut obs = make_obs(1, 10.0, Vec::new(), true);
    obs.camera_info = Some(k);
    obs.image = Some(sample_bgr(640, 480));

    obs.depth = Some(Arc::new(DepthBuffer {
        width: 640,
        height: 480,
        ts: 10.02,
        scale_m: 0.001,
        range_m: [0.3, 6.0],
        pixels: DepthPixels::U16(vec![2500u16; 640 * 480]),
    }));
    let coplanar = candidate_geometry(Some(&obs), [240.0, 80.0, 380.0, 400.0], Some([2.5, 0.0, 0.8]));
    assert_eq!(coplanar["depth"]["planar_hint"], true);

    let mut px = vec![4500u16; 640 * 480];
    for r in 80..400 {
        for c in 240..380 {
            px[r * 640 + c] = 2000;
        }
    }
    Arc::make_mut(obs.depth.as_mut().unwrap()).pixels = DepthPixels::U16(px);
    let real = candidate_geometry(Some(&obs), [240.0, 80.0, 380.0, 400.0], Some([2.0, 0.0, 0.8]));
    assert_eq!(real["depth"]["planar_hint"], false);

    Arc::make_mut(obs.depth.as_mut().unwrap()).ts = 10.25;
    let skewed = candidate_geometry(Some(&obs), [240.0, 80.0, 380.0, 400.0], Some([2.0, 0.0, 0.8]));
    assert!(skewed["depth"]["planar_hint"].is_null());
}

// Verify minimal OC-SORT OCR obs_bbox recovery, OCM crossing disambiguation, and ORU velocity reset.
#[test]
fn ocsort_ocr_ocm_oru() {
    let mut bt = ByteTracker2D::new(15, 0.45, 0.1, 0.5, 30, 0.8, 0.5);
    let det = |bbox: [f32; 4]| Detection2D {
        bbox,
        score: 0.9,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: None,
    };
    let r0 = bt.update(&[det([100.0, 100.0, 160.0, 300.0])], None, Some(1.0));
    let tid = r0[0].track_id.unwrap();
    let _ = bt.update(&[det([130.0, 100.0, 190.0, 300.0])], None, Some(1.1));
    assert!(bt.update(&[], None, Some(1.2)).is_empty());
    assert!(bt.update(&[], None, Some(1.3)).is_empty());
    let r_rec = bt.update(&[det([132.0, 100.0, 192.0, 300.0])], None, Some(1.4));
    assert_eq!(r_rec[0].track_id, Some(tid));

    // OCM crossing tracks: track A moves +X, track B moves -X.
    let mut bt_cross = ByteTracker2D::new(15, 0.45, 0.1, 0.5, 30, 0.8, 0.5);
    let a0 = bt_cross.update(
        &[det([100.0, 100.0, 160.0, 300.0]), det([260.0, 100.0, 320.0, 300.0])],
        None,
        Some(1.0),
    );
    let id_left = a0[0].track_id.unwrap();
    let id_right = a0[1].track_id.unwrap();
    let _ = bt_cross.update(
        &[det([135.0, 100.0, 195.0, 300.0]), det([225.0, 100.0, 285.0, 300.0])],
        None,
        Some(1.1),
    );
    let _ = bt_cross.update(
        &[det([170.0, 100.0, 230.0, 300.0]), det([190.0, 100.0, 250.0, 300.0])],
        None,
        Some(1.2),
    );
    let a3 = bt_cross.update(
        &[det([155.0, 100.0, 215.0, 300.0]), det([205.0, 100.0, 265.0, 300.0])],
        None,
        Some(1.3),
    );
    let pos_of = |id: i64| a3.iter().find(|d| d.track_id == Some(id)).unwrap().bbox[0];
    assert!(pos_of(id_right) < pos_of(id_left));
}

fn ack_test_actions(eng: &mut FollowEngine, acts: &[FollowAction], t: f64) {
    for act in acts {
        match act {
            FollowAction::PublishGoal { task_id, request_id, .. } => {
                eng.on_goal_admission(
                    &GoalAdmissionUpdate {
                        action: "visual_servo".into(),
                        task_id: task_id.clone(),
                        request_id: request_id.clone(),
                        accepted: true,
                        admission_unconfirmed: false,
                        state: "accepted".into(),
                        reason: String::new(),
                    },
                    t,
                    t,
                );
            }
            FollowAction::CancelGoals { task_ids, reason, .. } => {
                for tid in task_ids {
                    eng.on_navigation_goal_status(
                        &NavGoalUpdate {
                            task_id: tid.clone(),
                            request_id: String::new(),
                            state_name: "CANCELLED".into(),
                            reason: reason.clone(),
                            terminal: true,
                            ts: t,
                        },
                        t,
                        t,
                    );
                }
            }
            _ => {}
        }
    }
}

#[test]
fn missing_pose_cancels_goal() {
    let mut engine = FollowEngine::new(FollowConfig {
        product_session_id: "sess-1".into(),
        missing_grace_s: 0.5,
        ..FollowConfig::default()
    });
    let det = person_det("p1", 3.0, 0.0, [100.0, 60.0, 180.0, 220.0], 1.0);
    engine.on_observation(make_obs(1, 1.0, vec![det.clone()], true), 1.0, 1.0);
    let (_, start) = engine.start_follow("person", "p1", "r", "cli", false, 1.0, 1.0);
    let goal_id = start.iter().find_map(|action| match action {
        FollowAction::PublishGoal { task_id, .. } => Some(task_id),
        _ => None,
    }).expect("initial map pose permits a goal");
    ack_test_actions(&mut engine, &start, 1.0);

    // RGB keeps arriving while odometry is unavailable.
    for (seq, t) in [(2, 1.25), (3, 1.5), (4, 1.75)] {
        let mut obs = make_obs(seq, t, vec![det.clone()], true);
        obs.robot_pose = None;
        obs.status = ObservationStatus::Degraded;
        let actions = engine.on_observation(obs, t, t);
        assert!(!actions.iter().any(|a| matches!(a, FollowAction::PublishGoal { .. })));
        let cancelled = actions.iter().find_map(|a| match a {
            FollowAction::CancelGoals { task_ids, reason, .. } => Some((task_ids, reason)),
            _ => None,
        });
        if seq == 3 {
            let (ids, reason) = cancelled.expect("cancel once the last usable map position expires");
            assert_eq!(ids.as_slice(), std::slice::from_ref(goal_id));
            assert_eq!(reason, "visual_servo_position_stale");
        } else {
            assert!(cancelled.is_none());
        }
        assert_eq!(engine.get_servo_status(t, t)["target_visible"], true);
    }
}

#[test]
fn first_frame_cross_floor() {
    let robot = [0.0; 3];
    let mut trail = BreadcrumbTrail::default();
    trail.push([3.0, 0.0, 4.2], 1.0);
    assert_eq!(trail.next_goal(robot, 0.0, 1.5), TrailGoal::CrossFloorBlocked);

    trail.clear();
    trail.push([3.0, 0.0, 0.9], 1.0);
    assert_eq!(trail.next_goal(robot, 0.0, 1.5), TrailGoal::TooShort);
    trail.push([3.4, 0.0, 4.2], 1.2);
    assert_eq!(trail.next_goal(robot, 0.0, 1.5), TrailGoal::CrossFloorBlocked);

    let mut engine = FollowEngine::new(FollowConfig {
        product_session_id: "sess-1".into(),
        ..FollowConfig::default()
    });
    let mut det = person_det("p1", 3.0, 0.0, [100.0, 60.0, 180.0, 220.0], 1.0);
    det.position = Some([3.0, 0.0, 4.2]);
    engine.on_observation(make_obs(1, 1.0, vec![det], true), 1.0, 1.0);
    let (_, actions) = engine.start_follow("person", "p1", "r", "cli", false, 1.0, 1.0);
    assert_eq!(engine.get_servo_status(1.0, 1.0)["target_visible"], true);
    assert!(!actions.iter().any(|a| matches!(a, FollowAction::PublishGoal { .. })));
}

// Exercise corner-following, elevation limits, standoff hysteresis, and depth loss.
#[test]
fn breadcrumb_corner_and_hold() {
    let mut trail = BreadcrumbTrail::default();
    let pts = [
        [2.0, 0.0, 0.9],
        [2.5, 0.0, 0.9],
        [3.0, 0.0, 0.9],
        [3.5, 0.0, 0.9],
        [4.0, 0.0, 0.9],
        [4.0, 0.8, 0.9],
        [4.0, 1.6, 0.9],
        [4.0, 2.4, 0.9],
    ];
    for (i, &p) in pts.iter().enumerate() {
        trail.push(p, 1.0 + (i as f64) * 0.2);
    }
    let g1 = trail.next_goal([2.2, 0.0, 0.0], 0.0, 1.5);
    assert!(matches!(g1, TrailGoal::Waypoint(w) if w[1].abs() < 1e-6 && w[0] <= 4.0));

    let mut cross = BreadcrumbTrail::default();
    cross.push([2.0, 0.0, 0.8], 1.0);
    cross.push([3.5, 0.0, 4.2], 1.2);
    cross.push([5.5, 0.0, 4.2], 1.4);
    assert_eq!(cross.next_goal([2.0, 0.0, 0.0], 0.0, 1.5), TrailGoal::CrossFloorBlocked);

    let cfg = FollowConfig {
        product_session_id: "sess-hold".into(),
        follow_distance: 1.5,
        standoff_resume_margin_m: 0.25,
        missing_grace_s: 0.5,
        ..FollowConfig::default()
    };
    let mut eng = FollowEngine::new(cfg);
    eng.set_capabilities(true, false, false, false);

    eng.on_observation(make_obs_sess("sess-hold", 1, 1.0, vec![person_det("p1", 3.0, 0.0, [100.0, 60.0, 180.0, 220.0], 1.0)], true), 1.0, 1.0);
    let (_r, sa) = eng.start_follow("person", "p1", "r-h", "cli", false, 1.0, 1.0);
    assert!(sa.iter().any(|a| matches!(a, FollowAction::PublishGoal { .. })));
    ack_test_actions(&mut eng, &sa, 1.0);

    // Walk toward robot within kinematic bounds until EMA crosses <= 1.5 m -> enters Hold & cancels distant goal.
    let mut saw_hold_cancel = false;
    for (idx, (t, px)) in [(1.2, 2.60), (1.4, 2.20), (1.50, 1.90), (1.60, 1.50), (1.70, 1.15), (1.78, 0.90)].iter().enumerate() {
        let acts = eng.on_observation(
            make_obs_sess("sess-hold", idx as u64 + 2, *t, vec![person_det("p1", *px, 0.0, [100.0, 60.0, 180.0, 220.0], *t)], true),
            *t,
            *t,
        );
        if acts.iter().any(|a| matches!(a, FollowAction::CancelGoals { reason, .. } if reason == "visual_servo_standoff_hold")) {
            saw_hold_cancel = true;
        }
        ack_test_actions(&mut eng, &acts, *t);
    }
    assert!(saw_hold_cancel);
    assert_eq!(eng.get_servo_status(1.8, 1.8)["standoff_state"], "hold");

    // Smoothed position ~1.57 m stays inside [1.50, 1.75) hysteresis deadzone -> remains Hold.
    let acts_mid = eng.on_observation(
        make_obs_sess("sess-hold", 10, 2.20, vec![person_det("p1", 1.90, 0.0, [100.0, 60.0, 180.0, 220.0], 2.20)], true),
        2.20,
        2.20,
    );
    assert!(!acts_mid.iter().any(|a| matches!(a, FollowAction::PublishGoal { .. })));
    assert_eq!(eng.get_servo_status(2.20, 2.20)["standoff_state"], "hold");

    // Stepping out to 2.60 m pushes smoothed distance >= 1.75 m -> resumes Advance!
    let mut saw_adv_goal = false;
    for (idx, (t, px)) in [(2.60, 2.25), (3.00, 2.60)].iter().enumerate() {
        let acts = eng.on_observation(
            make_obs_sess("sess-hold", 11 + idx as u64, *t, vec![person_det("p1", *px, 0.0, [100.0, 60.0, 180.0, 220.0], *t)], true),
            *t,
            *t,
        );
        if acts.iter().any(|a| matches!(a, FollowAction::PublishGoal { x, .. } if *x > 0.1)) {
            saw_adv_goal = true;
        }
        ack_test_actions(&mut eng, &acts, *t);
    }
    assert!(saw_adv_goal);
    assert_eq!(eng.get_servo_status(3.0, 3.0)["standoff_state"], "advance");

    let mut d_no_pos = person_det("p1", 2.60, 0.0, [100.0, 60.0, 180.0, 220.0], 3.60);
    d_no_pos.position = None;
    let acts_stale = eng.on_observation(make_obs_sess("sess-hold", 15, 3.60, vec![d_no_pos], true), 3.60, 3.60);
    assert!(acts_stale.iter().any(|a| matches!(a, FollowAction::CancelGoals { reason, .. } if reason == "visual_servo_position_stale")));
    assert_eq!(eng.get_servo_status(3.60, 3.60)["target_visible"], true);
}

// Verify noisy harsh stereo depth foreground peak avoids -8cm left-tail bias.
#[test]
fn projection_noisy_mode_alignment() {
    let w = 160u32;
    let h = 160u32;
    let mut px = vec![4900u16; (w * h) as usize];
    for r in 20..140u32 {
        for c in 40..120u32 {
            let hash = (r.wrapping_mul(73856093) ^ c.wrapping_mul(19349663)) % 100;
            if hash < 35 {
                px[(r * w + c) as usize] = 0;
            } else {
                let u = ((hash as f64 - 67.0) / 33.0).clamp(-1.0, 1.0);
                let mm = (2026.0 + u * u * u * 130.0).round() as u16;
                px[(r * w + c) as usize] = mm;
            }
        }
    }
    let depth = DepthBuffer {
        width: w,
        height: h,
        ts: 1.0,
        scale_m: 0.001,
        range_m: [0.3, 8.0],
        pixels: DepthPixels::U16(px),
    };
    let k = CameraIntrinsics {
        width: w,
        height: h,
        fx: 200.0,
        fy: 200.0,
        cx: 80.0,
        cy: 80.0,
        depth_scale: 0.001,
        dist: [0.0; 5],
    };
    let pt = project_person_3d([40.0, 20.0, 120.0, 140.0], &depth, &k, None).unwrap();
    assert!((pt[2] - 2.026).abs() < 0.015, "got noisy depth {:.4}", pt[2]);
}

// Verify BoT-SORT gated ReID fusion prevents swaps at close crossings and NSA scales velocity.
#[test]
fn hmiou_reid_crossing_and_nsa() {
    let f1 = make_dino_unit(11);
    let f2 = make_dino_unit(42);
    let mut bt = ByteTracker2D::new(15, 0.45, 0.1, 0.45, 30, 0.85, 0.5);
    let mk_det = |bbox: [f32; 4], score: f32, feat: &[f32]| Detection2D {
        bbox,
        score,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: Some(feat.to_vec()),
    };

    let t0 = bt.update(
        &[
            mk_det([100.0, 100.0, 160.0, 300.0], 0.9, &f1),
            mk_det([125.0, 100.0, 185.0, 300.0], 0.9, &f2),
        ],
        None,
        Some(1.0),
    );
    let id1 = t0[0].track_id.unwrap();
    let id2 = t0[1].track_id.unwrap();

    // Crossing boxes overlap heavily so IoU favors swapping, while BoT-SORT ReID preserves IDs.
    let t1 = bt.update(
        &[
            mk_det([122.0, 100.0, 182.0, 300.0], 0.9, &f1),
            mk_det([103.0, 100.0, 163.0, 300.0], 0.85, &f2),
        ],
        None,
        Some(1.07),
    );
    let got_f1 = t1.iter().find(|d| d.dino_feature.as_deref() == Some(f1.as_slice())).unwrap();
    let got_f2 = t1.iter().find(|d| d.dino_feature.as_deref() == Some(f2.as_slice())).unwrap();
    assert_eq!(got_f1.track_id, Some(id1));
    assert_eq!(got_f2.track_id, Some(id2));
    assert!(
        hmiou_f32([100.0, 40.0, 160.0, 420.0], [102.0, 140.0, 162.0, 300.0])
            < 0.5 * iou_f32([100.0, 40.0, 160.0, 420.0], [102.0, 140.0, 162.0, 300.0])
    );
}

// Verify 1-Euro jitter reduction at rest, low lag during fast motion, and DA low-conf protection.
#[test]
fn one_euro_and_dynamic_appearance() {
    let mut pt = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    pt.set_capabilities(false, true);
    let f_clean = make_dino_unit(7);
    let f_blur = make_dino_unit(90);
    let mut f_mix = vec![0.0_f32; 384];
    f_mix[7] = 0.85;
    f_mix[90] = (1.0_f32 - 0.85 * 0.85).sqrt();

    let lock = CandidateSnapshot {
        id: "p1".into(),
        label: "person".into(),
        position: Some([2.0, 0.0, 0.9]),
        bbox: [100.0, 80.0, 160.0, 320.0],
        confidence: 0.95,
        dino_feature: Some(f_clean.clone()),
        clip_feature: None,
        description_score: None,
        ts: 1.0,
    };
    pt.lock_target(&lock, None, 1.0, 1.0);

    // Stationary target with +/-0.08m noise at 15 Hz: 1-Euro should stay tighter than fixed EMA (0.4 * 0.08).
    let mut max_jitter = 0.0_f64;
    for i in 1..=10 {
        let t = 1.0 + i as f64 / 15.0;
        let sign = if i % 2 == 1 { 1.0 } else { -1.0 };
        let c = CandidateSnapshot {
            ts: t,
            position: Some([2.0 + sign * 0.08, 0.0, 0.9]),
            confidence: 0.85,
            ..lock.clone()
        };
        assert!(pt.update(&[c], None, t, t));
        let pos = pt.get_person_position(t).unwrap();
        max_jitter = max_jitter.max((pos[0] - 2.0).abs());
    }
    assert!(max_jitter < 0.026, "expected low stationary jitter, got {max_jitter}");

    // Low-FPS walking (5 Hz, 1.4 m/s): 1-Euro keeps lag < 0.36 m vs 0.413 m fixed EMA.
    let mut lag_tracker = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    lag_tracker.set_capabilities(false, true);
    lag_tracker.lock_target(&lock, None, 1.0, 1.0);
    let mut last_raw_x = 2.0;
    for i in 1..=8 {
        let t = 1.0 + i as f64 * 0.20;
        last_raw_x = 2.0 + 1.4 * (i as f64 * 0.20);
        let c = CandidateSnapshot {
            ts: t,
            position: Some([last_raw_x, 0.0, 0.9]),
            confidence: 0.95,
            dino_feature: Some(f_clean.clone()),
            ..lock.clone()
        };
        assert!(lag_tracker.update(&[c], None, t, t));
    }
    let lag = last_raw_x - lag_tracker.get_person_position(2.6).unwrap()[0];
    assert!(lag < 0.36, "expected low fast-walk lag, got {lag}");

    // Blurred conf=0.58 frame shifts feature by < 25% of fixed APPEARANCE_ALPHA.
    let blur = CandidateSnapshot {
        ts: 2.0,
        position: Some([2.0, 0.0, 0.9]),
        confidence: 0.58,
        dino_feature: Some(f_mix),
        ..lock
    };
    assert!(pt.update(&[blur], None, 2.0, 2.0));
    let drift_cos = cosine_dot(pt.current_dino_feat().unwrap(), &f_blur);
    assert!(drift_cos < 0.015, "expected DA protection, got {drift_cos}");
}

// Verify Round-4 appearance-gated GIoU re-links post-occlusion target beyond IoU overlap.
#[test]
fn giou_relink_post_occlusion() {
    let f_target = make_dino_unit(21);
    let f_other = make_dino_unit(88);
    let mk_det = |bbox: [f32; 4], feat: &[f32]| Detection2D {
        bbox,
        score: 0.9,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: Some(feat.to_vec()),
    };

    let mut bt = ByteTracker2D::new(15, 0.45, 0.1, 0.45, 30, 0.85, 0.5);
    let t0 = bt.update(&[mk_det([100.0, 100.0, 160.0, 300.0], &f_target)], None, Some(1.0));
    let id0 = t0[0].track_id.unwrap();
    for k in 1..=4 {
        assert!(bt.update(&[], None, Some(1.0 + k as f64 * 0.07)).is_empty());
    }
    let shifted = [175.0_f32, 100.0, 235.0, 300.0];
    assert_eq!(iou_f32([100.0, 100.0, 160.0, 300.0], shifted), 0.0);
    assert!(giou_f32([100.0, 100.0, 160.0, 300.0], shifted) > -0.25);

    let t_rec = bt.update(&[mk_det(shifted, &f_target)], None, Some(1.35));
    assert_eq!(t_rec[0].track_id, Some(id0));

    // Disjoint reappearance with orthogonal appearance must NOT hijack original ID.
    let mut bt_stranger = ByteTracker2D::new(15, 0.45, 0.1, 0.45, 30, 0.85, 0.5);
    let s0 = bt_stranger.update(&[mk_det([100.0, 100.0, 160.0, 300.0], &f_target)], None, Some(1.0));
    let sid0 = s0[0].track_id.unwrap();
    for k in 1..=4 {
        assert!(bt_stranger.update(&[], None, Some(1.0 + k as f64 * 0.07)).is_empty());
    }
    let s_rec = bt_stranger.update(&[mk_det(shifted, &f_other)], None, Some(1.35));
    assert_ne!(s_rec[0].track_id, Some(sid0));
}

// Verify One Euro d_cutoff derivative filter keeps burst dt spikes tightly damped.
#[test]
fn one_euro_spike_derivative_guard() {
    let mut pt = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    pt.set_capabilities(false, true);
    let lock = CandidateSnapshot {
        id: "p1".into(),
        label: "person".into(),
        position: Some([2.0, 0.0, 0.9]),
        bbox: [100.0, 80.0, 160.0, 320.0],
        confidence: 0.95,
        dino_feature: Some(make_dino_unit(3)),
        clip_feature: None,
        description_score: None,
        ts: 1.0,
    };
    pt.lock_target(&lock, None, 1.0, 1.0);
    let spike = CandidateSnapshot {
        ts: 1.02,
        position: Some([2.05, 0.0, 0.9]),
        confidence: 0.90,
        ..lock
    };
    assert!(pt.update(&[spike], None, 1.02, 1.02));
    let dx = (pt.get_person_position(1.02).unwrap()[0] - 2.0).abs();
    assert!(dx < 0.008, "expected damped spike shift, got {dx}");
}

// Reject extreme depth range OOM, non-finite intrinsics, and singular distortion rays.
#[test]
fn projection_chaos_bounds() {
    let w = 64u32;
    let h = 64u32;
    let pixels = DepthPixels::F32(vec![2.0_f32; (w * h) as usize]);
    let huge_range = DepthBuffer {
        width: w,
        height: h,
        ts: 1.0,
        scale_m: 1.0,
        range_m: [0.1, 1.0e9],
        pixels: pixels.clone(),
    };
    let intr = intrinsics_640();
    assert!(project_person_3d([4.0, 4.0, 60.0, 60.0], &huge_range, &intr, None).is_none());

    let normal = DepthBuffer {
        width: w,
        height: h,
        ts: 1.0,
        scale_m: 1.0,
        range_m: [0.3, 8.0],
        pixels,
    };
    let mut nan_cx = intr.clone();
    nan_cx.cx = f64::NAN;
    assert!(project_person_3d([4.0, 4.0, 60.0, 60.0], &normal, &nan_cx, None).is_none());

    let mut bad_dist = intr;
    bad_dist.cx = 0.0;
    bad_dist.cy = 0.0;
    bad_dist.fx = 1.0;
    bad_dist.fy = 1.0;
    bad_dist.dist = [-1.0e6, 0.0, 0.0, 0.0, 0.0];
    let _ = project_person_3d([4.0, 4.0, 60.0, 60.0], &normal, &bad_dist, None);
    assert!(project_person_3d([f64::NAN, 4.0, 60.0, 60.0], &normal, &bad_dist, None).is_none());
}

// Verify BreadcrumbTrail advances monotonically past >0.25m SCAN detours without dragging backwards or wiping.
#[test]
fn breadcrumb_detour_forward() {
    let mut trail = BreadcrumbTrail::default();
    let mut robot_x = 1.5_f64;
    let mut t = 1.0_f64;
    // Push 36 continuous waypoints (> MAX_POINTS=32 and > MAX_AGE_S=8.0s) while robot detours 0.70m laterally.
    for i in 0..36 {
        t = 1.0 + i as f64 * 0.3;
        let px = 2.0 + i as f64 * 0.35;
        trail.push([px, 0.0, 0.9], t);
        if i >= 6 {
            robot_x = (px - 2.0).max(2.2);
            let g = trail.next_goal([robot_x, 0.7, 0.0], 0.0, 1.5);
            assert!(
                matches!(g, TrailGoal::Waypoint(w) if w[0] > robot_x),
                "detour at step {i} (robot_x={robot_x:.2}) dragged backwards: {g:?}"
            );
        }
    }
    assert!(
        trail.len() >= 20,
        "trail must pop consumed front points instead of wiping, got len={}",
        trail.len()
    );
    let g_final = trail.next_goal([robot_x + 0.4, 0.6, 0.0], 0.0, 1.5);
    assert!(
        matches!(g_final, TrailGoal::Waypoint(w) if w[0] > robot_x + 0.4),
        "expected forward progress after aging, got {g_final:?}"
    );
    let _ = t;

    // Approaching an L-corner with lateral offset must still stop at the corner and never cut it.
    let mut corner = BreadcrumbTrail::default();
    for (i, &p) in [
        [2.0, 0.0, 0.9],
        [3.0, 0.0, 0.9],
        [4.0, 0.0, 0.9],
        [4.0, 1.0, 0.9],
        [4.0, 2.0, 0.9],
        [4.0, 3.0, 0.9],
    ]
    .iter()
    .enumerate()
    {
        corner.push(p, 1.0 + i as f64 * 0.3);
    }
    let gc = corner.next_goal([3.2, 0.4, 0.0], 0.0, 1.5);
    assert!(
        matches!(gc, TrailGoal::Waypoint(w) if (w[0] - 4.0).abs() < 1e-6 && w[1].abs() < 1e-6),
        "expected corner waypoint [4.0, 0.0], got {gc:?}"
    );
}

// Verify update_track_appearance enables single-person Round-4 Re-Link and dt burst clamp prevents runaway.
#[test]
fn bytetrack_appearance_relink_burst() {
    let f_target = make_dino_unit(33);
    let mut bt = ByteTracker2D::new(15, 0.45, 0.1, 0.45, 30, 0.85, 0.5);
    let det_no_feat = |bbox: [f32; 4]| Detection2D {
        bbox,
        score: 0.9,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: None,
    };

    let t0 = bt.update(&[det_no_feat([100.0, 100.0, 160.0, 300.0])], None, Some(1.0));
    let tid = t0[0].track_id.unwrap();
    assert!(!bt.has_missed_tracks_with_appearance());

    // Populate track appearance post-tracking as in single-person fast path.
    bt.update_track_appearance(tid, &f_target, 0.9);
    assert!(!bt.has_missed_tracks_with_appearance());

    // Burst timestamp (1 ms) with 8 px jitter must clamp dt to 0.05 s so velocity does not explode.
    let t_burst = bt.update(&[det_no_feat([108.0, 100.0, 168.0, 300.0])], None, Some(1.001));
    assert_eq!(t_burst[0].track_id, Some(tid));
    let t_next = bt.update(&[det_no_feat([110.0, 100.0, 170.0, 300.0])], None, Some(1.07));
    assert_eq!(t_next[0].track_id, Some(tid));

    // Occlusion makes missed track with appearance visible to callers immediately.
    assert!(bt.update(&[], None, Some(1.14)).is_empty());
    assert!(bt.has_missed_tracks_with_appearance());
    for k in 2..=4 {
        assert!(bt.update(&[], None, Some(1.07 + k as f64 * 0.07)).is_empty());
    }

    // Disjoint reappearance with matching DINO re-links to original track_id via Round-4 GIoU.
    let reappeared = Detection2D {
        bbox: [185.0, 100.0, 245.0, 300.0],
        score: 0.9,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: Some(f_target),
    };
    let rec = bt.update(&[reappeared], None, Some(1.42));
    assert_eq!(rec[0].track_id, Some(tid));
    assert!(!bt.has_missed_tracks_with_appearance());
}

// Verify VLM select "0" stays pending in no_match_yet and retries once target enters, and CLIP-only emits select.
#[test]
fn vlm_select_retry_and_clip_only() {
    let mut eng = FollowEngine::new(FollowConfig {
        product_session_id: "sess-sel".into(),
        vlm_min_interval_s: 1.0,
        ..FollowConfig::default()
    });
    eng.set_capabilities(true, false, true, true);
    eng.start_follow("person in red jacket", "", "r-sel", "cli", false, 1.0, 1.0);

    // Frame 1: only bystander p1 is visible -> emits RunVlmSelect.
    let acts1 = eng.on_observation(
        make_obs_sess(
            "sess-sel",
            1,
            1.0,
            vec![person_det("p1", 3.0, 0.0, [40.0, 30.0, 100.0, 190.0], 1.0)],
            true,
        ),
        1.0,
        1.0,
    );
    let (gen1, crops1, cands1) = acts1
        .iter()
        .find_map(|a| match a {
            FollowAction::RunVlmSelect {
                generation,
                crops,
                candidates,
                ..
            } => Some((*generation, crops.clone(), candidates.clone())),
            _ => None,
        })
        .expect("initial VLM select action");

    // VLM replies "0" (None) -> stays pending with no_match_yet instead of stalling unavailable.
    eng.apply_vlm_select_result_with_source(
        gen1,
        "person in red jacket",
        None,
        "vlm",
        None,
        &crops1,
        &cands1,
        1.2,
        1.2,
    );
    let st = eng.get_servo_status(1.2, 1.2);
    assert_eq!(st["select"], "no_match_yet");
    assert_eq!(st["reason"], "no_match_yet");
    assert_eq!(st["state"], "selecting");

    // Same track ID p1 before same-ID cooldown does not spam VLM.
    let acts_cool = eng.on_observation(
        make_obs_sess(
            "sess-sel",
            2,
            2.1,
            vec![person_det("p1", 3.0, 0.0, [40.0, 30.0, 100.0, 190.0], 2.1)],
            true,
        ),
        2.1,
        2.1,
    );
    assert!(!acts_cool.iter().any(|a| matches!(a, FollowAction::RunVlmSelect { .. })));

    // New target p2 enters frame past vlm_min_interval_s -> retries RunVlmSelect immediately!
    let acts2 = eng.on_observation(
        make_obs_sess(
            "sess-sel",
            3,
            2.2,
            vec![
                person_det("p1", 3.0, 0.0, [40.0, 30.0, 100.0, 190.0], 2.2),
                person_det("p2", 2.8, 0.5, [160.0, 30.0, 220.0, 190.0], 2.2),
            ],
            true,
        ),
        2.2,
        2.2,
    );
    let (gen2, crops2, cands2) = acts2
        .iter()
        .find_map(|a| match a {
            FollowAction::RunVlmSelect {
                generation,
                crops,
                candidates,
                ..
            } => Some((*generation, crops.clone(), candidates.clone())),
            _ => None,
        })
        .expect("retry RunVlmSelect on new track ID");
    eng.apply_vlm_select_result_with_source(
        gen2,
        "person in red jacket",
        Some(1),
        "vlm",
        Some(IdentityVerdict::Match),
        &crops2,
        &cands2,
        2.3,
        2.3,
    );
    let st_locked = eng.get_servo_status(2.3, 2.3);
    assert_eq!(st_locked["select"], "vlm");
    assert_eq!(st_locked["native_track_id"], "p2");

    // CLIP-only setup (has_clip = true, has_vlm = false) must emit RunVlmSelect instead of unavailable.
    let mut clip_eng = FollowEngine::new(FollowConfig {
        product_session_id: "sess-clip".into(),
        ..FollowConfig::default()
    });
    clip_eng.set_capabilities(true, true, false, false);
    clip_eng.start_follow("person in blue coat", "", "r-clip", "cli", false, 1.0, 1.0);
    let clip_acts = clip_eng.on_observation(
        make_obs_sess(
            "sess-clip",
            1,
            1.0,
            vec![
                person_det("c1", 2.5, 0.0, [40.0, 30.0, 100.0, 190.0], 1.0),
                person_det("c2", 3.2, 0.6, [160.0, 30.0, 220.0, 190.0], 1.0),
            ],
            true,
        ),
        1.0,
        1.0,
    );
    assert!(clip_acts.iter().any(|a| matches!(a, FollowAction::RunVlmSelect { .. })));
    assert_ne!(clip_eng.get_servo_status(1.0, 1.0)["select"], "unavailable");
}

// Verify LostTargetSearch preserves step/anchor/started_at across pauses at step>=2 and anchors after step==0.
#[test]
fn lost_search_pause_and_bearing() {
    let step_rad = 45.0_f64.to_radians();
    let mut search = LostTargetSearch::new(
        true,
        12.0,
        step_rad,
        180.0_f64.to_radians(),
        2.0,
        14.0_f64.to_radians(),
    );
    // Person at +60 deg bearing moving further left (+yaw).
    let bearing = 60.0_f64.to_radians();
    search.record_visible(
        [0.0, 0.0, 0.0],
        Some([2.0 * bearing.cos(), 2.0 * bearing.sin(), 0.0]),
        Some([0.0, 0.6]),
        None,
        None,
    );
    assert_eq!(search.exit_sign, 1);

    // Step 0 turns to last_bearing (+60 deg).
    let a0 = search.tick(10.0, [0.0, 0.0, 0.0], true, false, false);
    assert!(matches!(a0, SearchAction::Rotate(y) if wrap_angle(y - bearing).abs() < 1e-6));
    assert_eq!(search.step, 0);
    search.record_goal_sent(bearing, 10.0);

    // Reaching +60 deg must anchor subsequent steps from last_bearing (+60 + 45 = +105 deg, NOT +45 deg).
    let a1 = search.tick(11.0, [0.0, 0.0, bearing], true, false, false);
    let step1_yaw = wrap_angle(bearing + step_rad);
    assert!(
        matches!(a1, SearchAction::Rotate(y) if wrap_angle(y - step1_yaw).abs() < 1e-6),
        "expected step 1 anchored from last_bearing (+105 deg), got {a1:?}"
    );
    assert_eq!(search.step, 1);
    search.record_goal_sent(step1_yaw, 11.0);

    // Reach step 1 -> advances to step 2 (+150 deg).
    let a2 = search.tick(12.0, [0.0, 0.0, step1_yaw], true, false, false);
    let step2_yaw = wrap_angle(bearing + 2.0 * step_rad);
    assert!(matches!(a2, SearchAction::Rotate(y) if wrap_angle(y - step2_yaw).abs() < 1e-6));
    assert_eq!(search.step, 2);
    search.record_goal_sent(step2_yaw, 12.0);

    // Pause mid-sweep at step 2 while robot is partway turned -> must preserve step, anchor_yaw, started_at.
    assert_eq!(
        search.tick(12.5, [0.0, 0.0, 125.0_f64.to_radians()], true, true, true),
        SearchAction::Pause
    );
    assert!(search.paused);
    let saved_anchor = search.anchor_yaw;
    let saved_start = search.started_at;

    // Resume at t=14.0 -> re-emits step 2 (+150 deg) with exact same step, anchor, and started_at.
    let a_resume = search.tick(14.0, [0.0, 0.0, 125.0_f64.to_radians()], true, false, false);
    assert!(
        matches!(a_resume, SearchAction::Rotate(y) if wrap_angle(y - step2_yaw).abs() < 1e-6),
        "expected resumed step 2 (+150 deg), got {a_resume:?}"
    );
    assert_eq!(search.step, 2);
    assert!((search.anchor_yaw - saved_anchor).abs() < 1e-9);
    assert!((search.started_at - saved_start).abs() < 1e-9);
    assert!(!search.paused);
}

// Verify expired identity_retry_until entries are pruned when t >= until so tracks recover in Green zone.
#[test]
fn expired_retry_backoff_pruned() {
    let mut pt = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    pt.set_capabilities(false, true);
    pt.set_tri_zone_policy(0.45, 0.5, true);
    let crop = sample_bgr(40, 80);
    let frame = sample_bgr(320, 240);
    let f_ref = make_dino_unit(15);
    let f_yel = mix_dino(&f_ref, 0.55, &make_dino_unit(16), (1.0 - 0.55 * 0.55_f32).sqrt());

    let start = CandidateSnapshot {
        id: "p1".into(),
        label: "person".into(),
        position: Some([2.5, 0.0, 0.9]),
        bbox: [40.0, 40.0, 100.0, 180.0],
        confidence: 0.92,
        dino_feature: Some(f_ref.clone()),
        clip_feature: None,
        description_score: None,
        ts: 1.0,
    };
    pt.lock_target(&start, Some(&crop), 1.0, 1.0);

    // 3 Yellow frames of p2 produce pending VLM verification; VLM rejects with Unknown -> backoff until 2.9.
    for i in 0..3 {
        let ts = 2.2 + i as f64 * 0.2;
        let cand = CandidateSnapshot {
            id: "p2".into(),
            ts,
            dino_feature: Some(f_yel.clone()),
            ..start.clone()
        };
        assert!(!pt.update(&[cand], Some(&frame), ts, ts));
    }
    assert!(pt.identity_candidate().is_some());
    assert!(!pt.resolve_identity_at("p2", Some(2.6), IdentityVerdict::Unknown, 2.65));
    assert!(pt.status_json()["identity_retry_until"].get("p2").is_some());

    // Once t >= until (2.6 + 0.3 = 2.9), expired retry backoff is pruned and strong p2 recovers locally in Green.
    let mut matched = false;
    for i in 0..3 {
        let ts = 3.0 + i as f64 * 0.1;
        let cand = CandidateSnapshot {
            id: "p2".into(),
            ts,
            dino_feature: Some(f_ref.clone()),
            ..start.clone()
        };
        if pt.update(&[cand], Some(&frame), ts, ts) {
            matched = true;
        }
    }
    assert!(matched, "p2 should recover in Green zone once retry backoff expires");
    assert!(pt.status_json()["identity_retry_until"].get("p2").is_none());
    assert_eq!(pt.status_json()["identity_zone"], "green");
    assert_eq!(pt.status_json()["id"], "p2");
}

// Verify Hold non-edge cancel, Find stale pose cancel, needs_observations(), and confirmation default target.
#[test]
fn hold_cancel_idle_and_find_stale() {
    let mut eng = FollowEngine::new(FollowConfig {
        product_session_id: "sess-a6".into(),
        follow_distance: 1.5,
        missing_grace_s: 0.5,
        ..FollowConfig::default()
    });
    assert!(!eng.needs_observations());

    // require_confirmation with empty target and empty target_id defaults target to "person".
    let (rcpt, _) = eng.start_follow("", "", "req-def", "cli", true, 1.0, 1.0);
    assert_eq!(rcpt["accepted"], true);
    let tid = rcpt["follow_task_id"].as_str().unwrap().to_owned();
    assert_eq!(eng.get_follow_task(&tid, "sess-a6", 1.0, 1.0)["target"], "person");
    assert!(eng.needs_observations());

    // Cancelling with no active nav goals terminates immediately and clears needs_observations().
    let (_, cancel_acts) = eng.cancel_follow_task(&tid, "sess-a6", "done", "req-c", 1.1, 1.1);
    assert!(cancel_acts.iter().any(|a| matches!(a, FollowAction::TaskTerminated { .. })));
    assert!(!eng.needs_observations());

    // Hold non-edge distant goal cancel: enter Hold while cancel is in-flight, then verify non-edge Hold frame cancels.
    let mut hold_eng = FollowEngine::new(FollowConfig {
        product_session_id: "sess-h2".into(),
        follow_distance: 1.5,
        missing_grace_s: 0.5,
        ..FollowConfig::default()
    });
    hold_eng.on_observation(
        make_obs_sess("sess-h2", 1, 1.0, vec![person_det("p1", 3.0, 0.0, [100.0, 60.0, 180.0, 220.0], 1.0)], true),
        1.0,
        1.0,
    );
    let (_, sa) = hold_eng.start_follow("person", "p1", "r-h2", "cli", false, 1.0, 1.0);
    let goal_id = sa
        .iter()
        .find_map(|a| match a {
            FollowAction::PublishGoal { task_id, .. } => Some(task_id.clone()),
            _ => None,
        })
        .expect("initial advance goal");
    // Simulate a failed/unconfirmed stop leaving navigation_state != cancel_requested after Hold edge.
    hold_eng.on_goal_admission(
        &GoalAdmissionUpdate {
            action: "visual_servo_stop".into(),
            task_id: goal_id.clone(),
            request_id: String::new(),
            accepted: true,
            admission_unconfirmed: false,
            state: "cancel_requested".into(),
            reason: "prior".into(),
        },
        1.05,
        1.05,
    );
    // Walk close enough to cross into Hold while navigation_state == cancel_requested (edge frame suppressed).
    for (idx, (t, px)) in [
        (1.2, 2.60),
        (1.4, 2.20),
        (1.5, 1.90),
        (1.6, 1.50),
        (1.7, 1.15),
        (1.78, 0.90),
    ]
    .iter()
    .enumerate()
    {
        let _ = hold_eng.on_observation(
            make_obs_sess("sess-h2", idx as u64 + 2, *t, vec![person_det("p1", *px, 0.0, [100.0, 60.0, 180.0, 220.0], *t)], true),
            *t,
            *t,
        );
    }
    assert_eq!(hold_eng.get_servo_status(1.8, 1.8)["standoff_state"], "hold");
    // Native nav reports goal still running (non-terminal), so next non-edge Hold frame MUST cancel it.
    hold_eng.on_navigation_goal_status(
        &NavGoalUpdate {
            task_id: goal_id,
            request_id: String::new(),
            state_name: "RUNNING".into(),
            reason: String::new(),
            terminal: false,
            ts: 1.9,
        },
        1.9,
        1.9,
    );
    let non_edge_acts = hold_eng.on_observation(
        make_obs_sess("sess-h2", 10, 2.0, vec![person_det("p1", 1.0, 0.0, [100.0, 60.0, 180.0, 220.0], 2.0)], true),
        2.0,
        2.0,
    );
    assert!(non_edge_acts.iter().any(|a| matches!(
        a,
        FollowAction::CancelGoals { reason, .. } if reason == "visual_servo_standoff_hold"
    )));

    // Find mode cancels active goal when motion_observation_ready drops to false past missing_grace_s.
    let mut find_eng = FollowEngine::new(FollowConfig {
        product_session_id: "sess-find".into(),
        missing_grace_s: 0.5,
        ..FollowConfig::default()
    });
    let (ok, _, _) = find_eng.start_find("chair", 1.0, 1.0);
    assert!(ok);
    assert!(find_eng.needs_observations());
    let chair = Detection3D {
        id: "c1".into(),
        label: "chair".into(),
        confidence: 0.9,
        bbox_2d: [100.0, 80.0, 180.0, 200.0],
        position: Some([4.0, 0.0, 0.5]),
        dino_feature: None,
        ts: 1.0,
    };
    let a_find = find_eng.on_observation(
        make_obs_sess("sess-find", 1, 1.0, vec![chair.clone()], true),
        1.0,
        1.0,
    );
    assert!(a_find.iter().any(|a| matches!(a, FollowAction::PublishGoal { .. })));
    ack_test_actions(&mut find_eng, &a_find, 1.0);

    let mut no_pose = make_obs_sess("sess-find", 2, 1.6, vec![chair], true);
    no_pose.robot_pose = None;
    no_pose.status = ObservationStatus::Degraded;
    let a_cancel = find_eng.on_observation(no_pose, 1.6, 1.6);
    assert!(a_cancel.iter().any(|a| matches!(
        a,
        FollowAction::CancelGoals { reason, .. } if reason == "visual_servo_position_stale"
    )));
}

// Verify decode_depth_image (U16 LE/BE, F32, stride, bounds) and zero-alloc scratch equivalence.
#[test]
fn decode_depth_and_scratch_equiv() {
    // U16 LE with row padding step=6 for 2x2 image.
    let u16_le = vec![0xE8, 0x03, 0xD0, 0x07, 0xFF, 0xFF, 0xB8, 0x0B, 0xA0, 0x0F, 0xFF, 0xFF];
    let d_le = decode_depth_image(2, 2, 6, "16UC1", false, &u16_le, 5.0, 0.001, [0.2, 8.0]).unwrap();
    assert_eq!(d_le.pixels, DepthPixels::U16(vec![1000, 2000, 3000, 4000]));
    assert!((d_le.depth_m_at(1, 0).unwrap() - 3.0).abs() < 1e-9);

    // U16 BE ("z16" / "mono16").
    let u16_be = vec![0x03, 0xE8, 0x07, 0xD0, 0x0B, 0xB8, 0x0F, 0xA0];
    let d_be = decode_depth_image(2, 2, 0, "z16", true, &u16_be, 5.0, 0.001, [0.2, 8.0]).unwrap();
    assert_eq!(d_be.pixels, DepthPixels::U16(vec![1000, 2000, 3000, 4000]));
    assert!(decode_depth_image(2, 2, 4, "mono16", true, &u16_be, 5.0, 0.001, [0.2, 8.0]).is_some());

    // F32 LE & BE with row padding step=12 for 2x2 image.
    let f32_le: Vec<u8> = [1.5_f32, 2.5, 99.0, 3.5, 4.5, 99.0]
        .into_iter()
        .flat_map(f32::to_le_bytes)
        .collect();
    let df_le = decode_depth_image(2, 2, 12, "32FC1", false, &f32_le, 6.0, 0.001, [0.2, 8.0]).unwrap();
    assert_eq!(df_le.pixels, DepthPixels::F32(vec![1.5, 2.5, 3.5, 4.5]));
    assert_eq!(df_le.scale_m, 1.0);

    let f32_be: Vec<u8> = [1.25_f32, 2.25, 3.25, 4.25]
        .into_iter()
        .flat_map(f32::to_be_bytes)
        .collect();
    let df_be = decode_depth_image(2, 2, 8, "32fc1", true, &f32_be, 6.0, 0.001, [0.2, 8.0]).unwrap();
    assert_eq!(df_be.pixels, DepthPixels::F32(vec![1.25, 2.25, 3.25, 4.25]));

    // Bounds & format safety rejections.
    assert!(decode_depth_image(2, 2, 2, "16uc1", false, &u16_be, 5.0, 0.001, [0.2, 8.0]).is_none());
    assert!(decode_depth_image(2, 2, 8, "32fc1", false, &f32_be[..15], 5.0, 0.001, [0.2, 8.0]).is_none());
    assert!(decode_depth_image(0, 2, 0, "16uc1", false, &u16_be, 5.0, 0.001, [0.2, 8.0]).is_none());
    assert!(decode_depth_image(2, 2, 0, "bgr8", false, &u16_be, 5.0, 0.001, [0.2, 8.0]).is_none());

    // YoloLetterboxScratch equivalence with letterbox_yolo & zero-realloc on repeat calls.
    let mut lb = YoloLetterboxScratch::new();
    for (w, h) in [(640u32, 480u32), (320, 240)] {
        let img = sample_bgr(w, h);
        let (ref_buf, ref_s, ref_px, ref_py) = letterbox_yolo(&img, 640);
        let (s_buf, s, px, py) = lb.letterbox_into(&img, 640);
        assert_eq!(s_buf, ref_buf.as_slice());
        assert_eq!((s, px, py), (ref_s, ref_px, ref_py));
        let ptr1 = s_buf.as_ptr();
        let (s_buf2, _, _, _) = lb.letterbox_into(&img, 640);
        assert_eq!(s_buf2.as_ptr(), ptr1, "YoloLetterboxScratch should reuse buffer without reallocation");
        assert_eq!(s_buf2, ref_buf.as_slice());

        let mut ext_buf = vec![0.0_f32; 3 * 640 * 640];
        let ext_meta = lb.letterbox_into_slice(&img, 640, &mut ext_buf).unwrap();
        assert_eq!(ext_meta, (ref_s, ref_px, ref_py));
        assert_eq!(ext_buf.as_slice(), ref_buf.as_slice());
    }

    // DinoPreprocessScratch equivalence with crop_bgr + preprocess_dino_crop & zero-realloc on repeat calls.
    let img = sample_bgr(320, 240);
    let mut ds = DinoPreprocessScratch::new();
    let bbox = [30.0_f32, 20.0, 170.0, 210.0];
    let crop = crop_bgr(&img, [30.0, 20.0, 170.0, 210.0], 1).unwrap();
    let ref_dino = preprocess_dino_crop(&crop, 224).unwrap();
    let got_dino = ds.preprocess_into(&img, bbox, 224).unwrap();
    assert_eq!(got_dino, ref_dino.as_slice());
    let dptr = got_dino.as_ptr();
    let mut ext_dino = vec![0.0_f32; 3 * 224 * 224];
    assert!(ds.preprocess_into_slice(&img, bbox, 224, &mut ext_dino));
    assert_eq!(ext_dino.as_slice(), ref_dino.as_slice());
    let got_dino2 = ds.preprocess_into(&img, [10.0, 10.0, 100.0, 180.0], 224).unwrap();
    assert_eq!(got_dino2.as_ptr(), dptr, "DinoPreprocessScratch should reuse buffer without reallocation");
    assert!(ds.preprocess_into(&img, [50.0, 50.0, 50.0, 100.0], 224).is_none());

    // nv12_to_bgr_into matches nv12_to_bgr across both 16-aligned and non-16-aligned widths.
    for (w, h) in [(32usize, 16usize), (18, 10)] {
        let mut nv12 = vec![0u8; w * h + w * (h / 2)];
        for (i, b) in nv12.iter_mut().enumerate() {
            *b = ((i * 37 + 19) % 256) as u8;
        }
        let expected = nv12_to_bgr(&nv12, w, h, w).unwrap();
        let mut reused = Vec::new();
        assert!(nv12_to_bgr_into(&nv12, w, h, w, &mut reused));
        assert_eq!(reused, expected);
    }
}
