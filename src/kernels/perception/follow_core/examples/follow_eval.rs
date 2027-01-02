//! Microbenchmark and 12-scenario closed-loop stress evaluator for `lingtu_follow_core`.

use std::collections::HashMap;
use std::time::Instant;

use serde_json::Value;

use lingtu_follow_core::byte_track::{decode_yolo_person, ByteTracker2D};
use lingtu_follow_core::codec::{
    encode_bgr_jpeg, letterbox_bgr_to_nchw_f32, nv12_to_bgr, nv12_to_bgr_into,
    preprocess_dino_crop, DinoPreprocessScratch, YoloLetterboxScratch,
};
use lingtu_follow_core::engine::FollowEngine;
use lingtu_follow_core::person_tracker::{normalize_dino, PersonTracker};
use lingtu_follow_core::projection::project_person_3d;
use lingtu_follow_core::types::{
    CameraIntrinsics, CandidateReview, CandidateSnapshot, DepthBuffer, DepthPixels, Detection2D,
    Detection3D, FollowAction, FollowConfig, GoalAdmissionUpdate, IdentityVerdict, ImageBgr,
    NavGoalUpdate, ObservationStatus, ReviewKind, RobotPose, SemanticObservation, VerifyOutcome,
};

fn black_box<T>(x: T) -> T {
    std::hint::black_box(x)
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

fn textured_bgr(w: u32, h: u32, shift_x: i32, shift_y: i32) -> ImageBgr {
    let mut data = vec![0u8; (w * h * 3) as usize];
    for y in 0..h as i32 {
        let sy = (y - shift_y).rem_euclid(480);
        for x in 0..w as i32 {
            let sx = (x - shift_x).rem_euclid(640);
            let idx = ((y as u32 * w + x as u32) * 3) as usize;
            let checker = (((sx / 24) ^ (sy / 24)) & 1) * 90;
            let b = ((sx * 7 + sy * 3 + checker) % 256) as u8;
            let g = ((sx * 5 + sy * 11 + checker / 2) % 256) as u8;
            let r = (((sx ^ sy) * 13 + checker) % 256) as u8;
            data[idx] = b;
            data[idx + 1] = g;
            data[idx + 2] = r;
        }
    }
    ImageBgr {
        width: w,
        height: h,
        data,
    }
}

fn sample_nv12(w: u32, h: u32) -> Vec<u8> {
    let y_bytes = (w * h) as usize;
    let uv_bytes = (w * (h / 2)) as usize;
    let mut buf = vec![128u8; y_bytes + uv_bytes];
    for (i, b) in buf[..y_bytes].iter_mut().enumerate() {
        *b = ((i * 17) % 220 + 16) as u8;
    }
    buf
}

fn sample_depth_wall(drop_pct: u32) -> DepthBuffer {
    let w = 640u32;
    let h = 480u32;
    let mut px = vec![5000u16; (w * h) as usize];
    // Person bbox [240, 80, 380, 420] at 2.20 m with center hole showing 4.9 m wall.
    for y in 80..420u32 {
        for x in 240..380u32 {
            let hash = (x * 73856093) ^ (y * 19349663);
            if hash % 100 < drop_pct {
                px[(y * w + x) as usize] = 0;
            } else if (285..335).contains(&x) && (220..290).contains(&y) {
                px[(y * w + x) as usize] = 4900;
            } else {
                px[(y * w + x) as usize] = 2200;
            }
        }
    }
    DepthBuffer {
        width: w,
        height: h,
        ts: 10.0,
        scale_m: 0.001,
        range_m: [0.3, 6.0],
        pixels: DepthPixels::U16(px),
    }
}

fn map_from_camera_pose(pose: [f64; 3], cam_z: f64) -> [[f64; 4]; 4] {
    let c = pose[2].cos();
    let s = pose[2].sin();
    // Robot +X fwd -> Cam +Z, Robot -Y right -> Cam +X, Robot -Z down -> Cam +Y.
    [
        [s, 0.0, c, pose[0]],
        [-c, 0.0, s, pose[1]],
        [0.0, -1.0, 0.0, cam_z],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

fn project_world_to_bbox(
    pose: [f64; 3],
    cam_z: f64,
    target: [f64; 3],
    k: &CameraIntrinsics,
) -> Option<[f64; 4]> {
    let dx = target[0] - pose[0];
    let dy = target[1] - pose[1];
    let dz = target[2] - cam_z;
    let c = pose[2].cos();
    let s = pose[2].sin();
    let x_rob = c * dx + s * dy;
    let y_rob = -s * dx + c * dy;
    let z_rob = dz;
    let zc = x_rob;
    if zc <= 0.4 {
        return None;
    }
    let xc = -y_rob;
    let yc = -z_rob;
    let u = k.fx * (xc / zc) + k.cx;
    let v = k.fy * (yc / zc) + k.cy;
    let box_h = (1.70 * k.fy / zc).clamp(24.0, 440.0);
    let box_w = box_h * 0.36;
    let x1 = u - box_w * 0.5;
    let y1 = v - box_h * 0.5;
    let x2 = u + box_w * 0.5;
    let y2 = v + box_h * 0.5;
    if x2 < 10.0 || x1 > (k.width as f64 - 10.0) {
        return None;
    }
    Some([
        x1.clamp(0.0, k.width as f64),
        y1.clamp(0.0, k.height as f64),
        x2.clamp(0.0, k.width as f64),
        y2.clamp(0.0, k.height as f64),
    ])
}

fn make_unit_vec(seed: usize, noise_dim: Option<(usize, f32)>) -> Vec<f32> {
    let mut v = vec![0.0f32; 384];
    v[seed % 384] = 1.0;
    v[(seed + 7) % 384] = 0.25;
    if let Some((dim, amt)) = noise_dim {
        v[dim % 384] += amt;
    }
    let n = v.iter().map(|x| x * x).sum::<f32>().sqrt();
    for x in &mut v {
        *x /= n;
    }
    v
}

fn median_us(mut samples: Vec<f64>) -> (f64, f64, f64) {
    samples.sort_by(f64::total_cmp);
    let n = samples.len();
    let med = samples[n / 2];
    let p95 = samples[(n * 95) / 100];
    let mean = samples.iter().sum::<f64>() / (n as f64);
    (med, mean, p95)
}

fn bench<F: FnMut(usize)>(name: &str, warmup: usize, iters: usize, mut f: F) {
    for i in 0..warmup {
        f(i);
    }
    let mut samples = Vec::with_capacity(iters);
    for i in 0..iters {
        let t0 = Instant::now();
        f(warmup + i);
        samples.push(t0.elapsed().as_secs_f64() * 1e6);
    }
    let (med, mean, p95) = median_us(samples);
    let hz = if med > 0.0 { 1e6 / med } else { 0.0 };
    println!(
        "BENCH {:30} median={:9.2} us  mean={:9.2} us  p95={:9.2} us  rate={:9.0} Hz",
        name, med, mean, p95, hz
    );
}

fn run_microbenchmarks() {
    println!("=== PART A: MICROBENCHMARKS (release) ===");
    let img640 = textured_bgr(640, 480, 0, 0);
    let img640_s1 = textured_bgr(640, 480, 40, 8);
    let crop = textured_bgr(160, 320, 0, 0);
    let nv12 = sample_nv12(640, 480);
    let depth = sample_depth_wall(30);
    let k = intrinsics_640();
    let tf = map_from_camera_pose([0.0, 0.0, 0.0], 0.45);

    let mut jpg_bytes = 0usize;
    bench("encode_bgr_jpeg_640x480_q80", 10, 120, |_| {
        let out = encode_bgr_jpeg(&img640.data, 640, 480, 80).unwrap();
        jpg_bytes = out.len();
        black_box(out);
    });
    println!("  -> jpeg_size_bytes={}", jpg_bytes);

    bench("letterbox_640x480_to_640", 10, 120, |_| {
        let out = letterbox_bgr_to_nchw_f32(&img640.data, 480, 640, 640, 114).unwrap();
        black_box(out);
    });

    let mut lb_scratch = YoloLetterboxScratch::new();
    bench("letterbox_scratch_640x480", 10, 200, |_| {
        let (out, s, px, py) = lb_scratch.letterbox_into(&img640, 640);
        black_box((out.len(), out[0], s, px, py));
    });

    bench("preprocess_dino_160x320_336", 10, 150, |_| {
        let out = preprocess_dino_crop(&crop, 336).unwrap();
        black_box(out);
    });

    let mut dino_scratch = DinoPreprocessScratch::new();
    let roi = [200.0_f32, 80.0, 360.0, 400.0];
    bench("dino_scratch_160x320_336", 10, 200, |_| {
        let out = dino_scratch.preprocess_into(&img640, roi, 336).unwrap();
        black_box((out.len(), out[0]));
    });

    bench("dino_scratch_160x320_224", 10, 200, |_| {
        let out = dino_scratch.preprocess_into(&img640, roi, 224).unwrap();
        black_box((out.len(), out[0]));
    });

    bench("nv12_to_bgr_640x480", 10, 200, |_| {
        let out = nv12_to_bgr(&nv12, 640, 480, 640).unwrap();
        black_box(out);
    });

    let mut bgr_scratch = Vec::new();
    bench("nv12_to_bgr_into_640x480", 10, 200, |_| {
        assert!(nv12_to_bgr_into(&nv12, 640, 480, 640, &mut bgr_scratch));
        black_box(bgr_scratch[0]);
    });

    let mut yolo_raw = vec![0.0_f32; 5 * 8400];
    for k in 0..8usize {
        let i = 300 + k * 700;
        yolo_raw[i] = 80.0 + (k as f32) * 65.0;
        yolo_raw[8400 + i] = 280.0;
        yolo_raw[2 * 8400 + i] = 60.0;
        yolo_raw[3 * 8400 + i] = 200.0;
        yolo_raw[4 * 8400 + i] = 0.85;
    }
    bench("decode_yolo_person_8400", 20, 400, |_| {
        let dets = decode_yolo_person(&yolo_raw, 640, 480, 1.0, 0, 80, 0.35, 0.45, 12, 64);
        black_box(dets);
    });

    let dets_8: Vec<Detection2D> = (0..8)
        .map(|i| {
            let x = 40.0 + (i as f32) * 70.0;
            Detection2D {
                bbox: [x, 120.0, x + 50.0, 360.0],
                score: 0.88,
                label: "person".to_owned(),
                class_id: 0,
                track_id: None,
                dino_feature: None,
            }
        })
        .collect();
    let mut bt = ByteTracker2D::default();
    let frames = [&img640, &img640_s1];
    bench("byte_tracker_8det_cmc_640", 10, 150, |i| {
        let res = bt.update(&dets_8, Some(frames[i & 1]), Some(i as f64 * 0.066));
        black_box(res);
    });

    let mut bt_nocmc = ByteTracker2D::default();
    bench("byte_tracker_8det_assoc", 10, 300, |i| {
        let res = bt_nocmc.update(&dets_8, None, Some(i as f64 * 0.066));
        black_box(res);
    });

    bench("project_person_3d_640x480", 20, 400, |_| {
        let p = project_person_3d([240.0, 80.0, 380.0, 420.0], &depth, &k, Some(&tf));
        black_box(p);
    });

    let mut eng = FollowEngine::new(FollowConfig {
        product_session_id: "s".to_owned(),
        ..Default::default()
    });
    eng.on_observation(
        SemanticObservation {
            product_session_id: "s".to_owned(),
            sequence: 1,
            source_generation: 1,
            map_id: String::new(),
            content_epoch: 0,
            status: ObservationStatus::Positive,
            reason: String::new(),
            source_ts: 1.0,
            robot_pose: Some(RobotPose {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                yaw: 0.0,
                frame_id: "map".to_owned(),
            }),
            map_from_camera: Some(tf),
            camera_info: Some(k.clone()),
            image: Some(img640.clone()),
            depth: None,
            detections: vec![Detection3D {
                id: "p1".to_owned(),
                label: "person".to_owned(),
                confidence: 0.9,
                bbox_2d: [250.0, 100.0, 340.0, 380.0],
                position: Some([2.5, 0.0, 0.9]),
                dino_feature: Some(make_unit_vec(10, None)),
                ts: 1.0,
            }],
        },
        None,
        1.0,
        1.0,
    );
    eng.start_follow("person in red", "p1", "r1", "c1", false, None, 1.0, 1.0);
    let d3_four: Vec<Detection3D> = (0..4)
        .map(|i| Detection3D {
            id: if i == 0 { "p1".to_owned() } else { format!("p{}", i + 1) },
            label: "person".to_owned(),
            confidence: 0.9,
            bbox_2d: [80.0 + i as f64 * 120.0, 100.0, 150.0 + i as f64 * 120.0, 380.0],
            position: Some([2.5, (i as f64 - 1.5) * 0.8, 0.9]),
            dino_feature: Some(make_unit_vec(10 + i * 20, None)),
            ts: 1.0,
        })
        .collect();
    bench("follow_engine_obs_4det_640", 10, 150, |i| {
        let mut d = d3_four.clone();
        let ts = 2.0 + i as f64 * 0.066;
        for item in &mut d {
            item.ts = ts;
        }
        let act = eng.on_observation(
            SemanticObservation {
                product_session_id: "s".to_owned(),
                sequence: (i + 2) as u64,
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
                map_from_camera: Some(tf),
                camera_info: Some(k.clone()),
                image: Some(img640.clone()),
                depth: None,
                detections: d,
            },
            None,
            ts,
            ts,
        );
        black_box(act);
    });
}

fn step_robot(pose: &mut [f64; 3], goal: Option<[f64; 3]>, dt: f64) {
    let Some(g) = goal else {
        return;
    };
    let dx = g[0] - pose[0];
    let dy = g[1] - pose[1];
    let dist = dx.hypot(dy);
    if dist > 0.04 {
        let step = (1.25 * dt).min(dist);
        pose[0] += (dx / dist) * step;
        pose[1] += (dy / dist) * step;
    }
    let mut dyaw = g[2] - pose[2];
    dyaw = dyaw.sin().atan2(dyaw.cos());
    let max_turn = 1.6 * dt;
    pose[2] += dyaw.clamp(-max_turn, max_turn);
}

fn handle_actions(
    eng: &mut FollowEngine,
    actions: &[FollowAction],
    active_goal: &mut Option<[f64; 3]>,
    goal_count: &mut usize,
    cancel_count: &mut usize,
    t: f64,
) {
    for act in actions {
        match act {
            FollowAction::PublishGoal {
                x,
                y,
                yaw,
                task_id,
                request_id,
                ..
            } => {
                *active_goal = Some([*x, *y, *yaw]);
                *goal_count += 1;
                eng.on_goal_admission(
                    &GoalAdmissionUpdate {
                        action: "visual_servo".to_owned(),
                        task_id: task_id.clone(),
                        request_id: request_id.clone(),
                        accepted: true,
                        admission_unconfirmed: false,
                        state: "accepted".to_owned(),
                        reason: String::new(),
                    },
                    t,
                    t,
                );
            }
            FollowAction::CancelGoals {
                task_ids,
                reason,
                ..
            } => {
                *active_goal = None;
                *cancel_count += 1;
                for tid in task_ids {
                    eng.on_navigation_goal_status(
                        &NavGoalUpdate {
                            task_id: tid.clone(),
                            request_id: String::new(),
                            state_name: "cancelled".to_owned(),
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

fn eval_s1_straight() -> bool {
    let k = intrinsics_640();
    let img = textured_bgr(640, 480, 0, 0);
    let mut eng = FollowEngine::new(FollowConfig {
        product_session_id: "s1".to_owned(),
        ..Default::default()
    });
    let dino = make_unit_vec(5, None);
    let mut pose = [0.0, 0.0, 0.0];
    let mut goal: Option<[f64; 3]> = None;
    let mut goals = 0usize;
    let mut cancels = 0usize;
    let mut locked_frames = 0usize;
    let dt = 1.0 / 15.0;
    let mut task_id = String::new();
    for step in 0..110usize {
        let t = 1.0 + step as f64 * dt;
        let walk_t = (t - 1.0).min(4.0);
        let person = [2.5 + walk_t * 1.0, 0.0, 0.90];
        let bbox = project_world_to_bbox(pose, 0.45, person, &k).unwrap_or([280.0, 80.0, 360.0, 380.0]);
        let acts = eng.on_observation(
            SemanticObservation {
                product_session_id: "s1".to_owned(),
                sequence: (step + 1) as u64,
                source_generation: 1,
                map_id: String::new(),
                content_epoch: 0,
                status: ObservationStatus::Positive,
                reason: String::new(),
                source_ts: t,
                robot_pose: Some(RobotPose {
                    x: pose[0],
                    y: pose[1],
                    z: 0.0,
                    yaw: pose[2],
                    frame_id: "map".to_owned(),
                }),
                map_from_camera: Some(map_from_camera_pose(pose, 0.45)),
                camera_info: Some(k.clone()),
                image: Some(img.clone()),
                depth: None,
                detections: vec![Detection3D {
                    id: "p1".to_owned(),
                    label: "person".to_owned(),
                    confidence: 0.92,
                    bbox_2d: bbox,
                    position: Some(person),
                    dino_feature: Some(dino.clone()),
                    ts: t,
                }],
            },
            None,
            t,
            t,
        );
        if step == 0 {
            let (rcpt, sa) = eng.start_follow("the visible person", "p1", "req1", "cli", false, None, t, t);
            task_id = extract_task_id(&rcpt);
            handle_actions(&mut eng, &sa, &mut goal, &mut goals, &mut cancels, t);
        }
        handle_actions(&mut eng, &acts, &mut goal, &mut goals, &mut cancels, t);
        if step >= 1 {
            let st = eng.get_follow_task(&task_id, "s1", t, t);
            if st["details"]["state"].as_str() == Some("following") {
                locked_frames += 1;
            }
        }
        step_robot(&mut pose, goal, dt);
    }
    let person_end = [6.5, 0.0];
    let final_dist = (person_end[0] - pose[0]).hypot(person_end[1] - pose[1]);
    let standoff_err = (final_dist - 1.5).abs();
    let goal_hz = goals as f64 / 7.3;
    let pass = standoff_err <= 0.35 && cancels == 0 && goal_hz <= 3.0 && locked_frames >= 100;
    println!(
        "S1 straight_walk     : {}  standoff_err={:.3}m  final_dist={:.3}m  goals={} ({:.2}Hz)  cancels={}",
        if pass { "PASS" } else { "FAIL" },
        standoff_err,
        final_dist,
        goals,
        goal_hz,
        cancels
    );
    pass
}

// Local traitless helper? Let's just capture follow_task_id from start_follow receipt!
fn extract_task_id(receipt: &Value) -> String {
    receipt
        .get("follow_task_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_owned()
}

fn eval_s2_rapid_turn() -> bool {
    // 1) Pure 2D CMC with 40 px/frame horizontal + 4 px/frame vertical pitch bob (1.0 rad/s).
    let mut bt_cmc = ByteTracker2D::default();
    let mut shift_x = 0i32;
    let mut ids_cmc = Vec::new();
    for step in 0..12usize {
        let t = 1.0 + step as f64 / 15.0;
        let bg = textured_bgr(640, 480, shift_x, step as i32 * 4);
        let u = 560.0 - (step as f32) * 40.0;
        let dets = vec![Detection2D {
            bbox: [u - 25.0, 120.0 + step as f32 * 4.0, u + 25.0, 360.0 + step as f32 * 4.0],
            score: 0.9,
            label: "person".to_owned(),
            class_id: 0,
            track_id: None,
            dino_feature: None,
        }];
        let out = bt_cmc.update(&dets, Some(&bg), Some(t));
        if let Some(tid) = out.first().and_then(|d| d.track_id) {
            ids_cmc.push(tid);
        }
        shift_x -= 40;
    }
    let sw_cmc = ids_cmc.windows(2).filter(|w| w[0] != w[1]).count();

    // 2) Odometry yaw-delta assisted 1.5 rad/s turn (60 px/frame optical shift at fx=600, 15 Hz).
    let mut bt_odom = ByteTracker2D::default();
    let mut shift_x2 = 0i32;
    let mut ids_odom = Vec::new();
    for step in 0..10usize {
        let t = 1.0 + step as f64 / 15.0;
        let bg = textured_bgr(640, 480, shift_x2, step as i32 * 3);
        let u = 600.0 - (step as f32) * 60.0;
        let yaw_delta = if step == 0 { 0.0 } else { -0.1_f32 }; // -1.5 rad/s * (1/15)s
        let dets = vec![Detection2D {
            bbox: [u - 25.0, 120.0 + step as f32 * 3.0, u + 25.0, 360.0 + step as f32 * 3.0],
            score: 0.9,
            label: "person".to_owned(),
            class_id: 0,
            track_id: None,
            dino_feature: None,
        }];
        let out = bt_odom.update_with_yaw_delta(&dets, Some(&bg), Some(t), yaw_delta, 600.0);
        if let Some(tid) = out.first().and_then(|d| d.track_id) {
            ids_odom.push(tid);
        }
        shift_x2 -= 60;
    }
    let sw_odom = ids_odom.windows(2).filter(|w| w[0] != w[1]).count();
    let pass = ids_cmc.len() >= 12 && sw_cmc == 0 && ids_odom.len() >= 10 && sw_odom == 0;
    println!(
        "S2 rapid_turn_cmc    : {}  cmc_1rad_sw={} ({:?})  odom_1.5rad_sw={} ({:?})",
        if pass { "PASS" } else { "FAIL" },
        sw_cmc,
        &ids_cmc[..ids_cmc.len().min(5)],
        sw_odom,
        &ids_odom[..ids_odom.len().min(5)],
    );
    pass
}

fn eval_s3_pillar_occlusion() -> bool {
    let dino_target = make_unit_vec(21, None);
    let dino_bystander = make_unit_vec(99, None);
    let mut pt = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    pt.set_capabilities(false, true);
    let crop_ref = textured_bgr(60, 140, 0, 0);
    let full = textured_bgr(640, 480, 0, 0);
    let start_obj = CandidateSnapshot {
        id: "p1".to_owned(),
        label: "person".to_owned(),
        position: Some([2.5, 0.0, 0.9]),
        bbox: [290.0, 100.0, 350.0, 380.0],
        confidence: 0.92,
        dino_feature: Some(dino_target.clone()),
        clip_feature: None,
        description_score: None,
        ts: 1.0,
    };
    pt.lock_target(&start_obj, Some(&crop_ref), 1.0, 1.0);

    let dt = 1.0 / 15.0;
    let mut bystander_hijacks = 0usize;
    // 1.2 s occlusion (18 frames) with bystander visible nearby.
    for i in 1..=18usize {
        let t = 1.0 + i as f64 * dt;
        let obs = [CandidateSnapshot {
            id: "p_bystander".to_owned(),
            label: "person".to_owned(),
            position: Some([2.9, 0.7, 0.9]),
            bbox: [430.0, 110.0, 490.0, 380.0],
            confidence: 0.91,
            dino_feature: Some(dino_bystander.clone()),
            clip_feature: None,
            description_score: None,
            ts: t,
        }];
        if pt.update(&obs, Some(&full), t, t) {
            bystander_hijacks += 1;
        }
    }
    // Re-emerge as new YOLO track ID `p_42` with DINO match.
    let mut reacquire_frames = None;
    for j in 19..=35usize {
        let t = 1.0 + j as f64 * dt;
        let obs = [
            CandidateSnapshot {
                id: "p_bystander".to_owned(),
                label: "person".to_owned(),
                position: Some([2.9, 0.7, 0.9]),
                bbox: [430.0, 110.0, 490.0, 380.0],
                confidence: 0.91,
                dino_feature: Some(dino_bystander.clone()),
                clip_feature: None,
                description_score: None,
                ts: t,
            },
            CandidateSnapshot {
                id: "p_42".to_owned(),
                label: "person".to_owned(),
                position: Some([2.6, 0.05, 0.9]),
                bbox: [295.0, 100.0, 355.0, 380.0],
                confidence: 0.90,
                dino_feature: Some(make_unit_vec(21, Some((33, 0.08)))),
                clip_feature: None,
                description_score: None,
                ts: t,
            },
        ];
        if pt.update(&obs, Some(&full), t, t) && reacquire_frames.is_none() {
            let st = pt.status_json();
            if st["id"].as_str() == Some("p_42") {
                reacquire_frames = Some(j - 18);
            } else {
                bystander_hijacks += 1;
            }
        }
    }
    let rec_s = reacquire_frames.map_or(99.0, |f| f as f64 * dt);
    let pass = bystander_hijacks == 0 && rec_s <= 0.50;
    println!(
        "S3 pillar_occlusion  : {}  hijacks={}  reacquire_frames={:?} ({:.2}s)",
        if pass { "PASS" } else { "FAIL" },
        bystander_hijacks,
        reacquire_frames,
        rec_s
    );
    pass
}

fn eval_s4_post_crossing_probe() -> bool {
    let dino_true = make_unit_vec(14, None);
    let dino_dist = make_unit_vec(180, None);
    // Realistic overlap blend (0.72 target + 0.69 distractor): stays above 0.65 gate so unguarded EMA drifts.
    let mut mixed_crop = vec![0.0f32; 384];
    for i in 0..384 {
        mixed_crop[i] = 0.72 * dino_true[i] + 0.69 * dino_dist[i];
    }
    let full = textured_bgr(640, 480, 0, 0);
    let dt = 1.0 / 15.0;
    let mut pt2 = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    pt2.set_capabilities(false, true);
    pt2.lock_target(
        &CandidateSnapshot {
            id: "p1".to_owned(),
            label: "person".to_owned(),
            position: Some([2.5, 0.0, 0.9]),
            bbox: [290.0, 100.0, 350.0, 380.0],
            confidence: 0.95,
            dino_feature: Some(dino_true.clone()),
            clip_feature: None,
            description_score: None,
            ts: 1.0,
        },
        None,
        1.0,
        1.0,
    );
    // Clean frame 2 sets initial dino_feat to dino_true
    pt2.update(
        &[CandidateSnapshot {
            id: "p1".to_owned(),
            label: "person".to_owned(),
            position: Some([2.5, 0.0, 0.9]),
            bbox: [290.0, 100.0, 350.0, 380.0],
            confidence: 0.95,
            dino_feature: Some(dino_true.clone()),
            clip_feature: None,
            description_score: None,
            ts: 1.1,
        }],
        Some(&full),
        1.1,
        1.1,
    );
    // Crossing with high overlap + low confidence + polluted crop for 35 frames
    for i in 1..=35usize {
        let t = 1.1 + i as f64 * dt;
        pt2.update(
            &[
                CandidateSnapshot {
                    id: "p1".to_owned(),
                    label: "person".to_owned(),
                    position: Some([2.55, 0.0, 0.9]),
                    bbox: [292.0, 100.0, 352.0, 380.0],
                    confidence: 0.48,
                    dino_feature: Some(mixed_crop.clone()),
                    clip_feature: None,
                    description_score: None,
                    ts: t,
                },
                CandidateSnapshot {
                    id: "p2".to_owned(),
                    label: "person".to_owned(),
                    position: Some([2.45, 0.05, 0.9]),
                    bbox: [305.0, 100.0, 365.0, 380.0],
                    confidence: 0.88,
                    dino_feature: Some(dino_dist.clone()),
                    clip_feature: None,
                    description_score: None,
                    ts: t,
                },
            ],
            Some(&full),
            t,
            t,
        );
    }
    // Probe with clean target vs false distractor-skewed candidate on next frame
    let t_probe = 1.1 + 36.0 * dt;
    let acc_true = pt2.update(
        &[CandidateSnapshot {
            id: "p_reid".to_owned(),
            label: "person".to_owned(),
            position: Some([2.55, 0.0, 0.9]),
            bbox: [292.0, 100.0, 352.0, 380.0],
            confidence: 0.92,
            dino_feature: Some(dino_true.clone()),
            clip_feature: None,
            description_score: None,
            ts: t_probe,
        }],
        Some(&full),
        t_probe,
        t_probe,
    );
    let sim_to_true = pt2.status_json()["dino_similarity"].as_f64().unwrap_or(0.0);
    let pass = acc_true && sim_to_true >= 0.90;
    println!(
        "S4 crowd_crossing    : {}  post_crossing_true_sim={:.3}  reid_accepted={}",
        if pass { "PASS" } else { "FAIL" },
        sim_to_true,
        acc_true
    );
    pass
}

fn eval_s5_poster_cache() -> bool {
    let k = intrinsics_640();
    let img = textured_bgr(640, 480, 0, 0);
    let mut eng = FollowEngine::new(FollowConfig {
        product_session_id: "s5".to_owned(),
        ..Default::default()
    });
    eng.set_capabilities(true, false, false, true);
    let obs1 = SemanticObservation {
        product_session_id: "s5".to_owned(),
        sequence: 1,
        source_generation: 1,
        map_id: String::new(),
        content_epoch: 0,
        status: ObservationStatus::Positive,
        reason: String::new(),
        source_ts: 1.0,
        robot_pose: Some(RobotPose {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            yaw: 0.0,
            frame_id: "map".to_owned(),
        }),
        map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
        camera_info: Some(k.clone()),
        image: Some(img.clone()),
        depth: None,
        detections: vec![
            Detection3D {
                id: "p_poster".to_owned(),
                label: "person".to_owned(),
                confidence: 0.78,
                bbox_2d: [420.0, 120.0, 490.0, 260.0],
                position: Some([3.0, -0.7, 0.9]),
                dino_feature: None,
                ts: 1.0,
            },
            Detection3D {
                id: "p_real".to_owned(),
                label: "person".to_owned(),
                confidence: 0.92,
                bbox_2d: [180.0, 100.0, 260.0, 400.0],
                position: Some([2.5, 0.4, 0.9]),
                dino_feature: None,
                ts: 1.0,
            },
        ],
    };
    eng.on_observation(obs1, None, 1.0, 1.0);
    let (receipt, _) = eng.start_follow("person", "", "r5", "cli", true, None, 1.0, 1.0);
    let task_id = extract_task_id(&receipt);
    let (sel1, acts1) = eng.get_follow_selection(&task_id, "s5", false, 1.0, 1.0);
    let gen = sel1["generation"].as_u64().unwrap_or(0);
    let mut rev_map = HashMap::new();
    rev_map.insert(
        "p_poster".to_owned(),
        CandidateReview {
            kind: ReviewKind::NonPerson,
            reason: "wall poster".to_owned(),
        },
    );
    rev_map.insert(
        "p_real".to_owned(),
        CandidateReview {
            kind: ReviewKind::Person,
            reason: "real person".to_owned(),
        },
    );
    eng.apply_candidate_review_result(&task_id, gen, 1, Some(rev_map), 1.05);

    let mut re_queried = 0usize;
    let mut seq = 1u64;
    for i in 1..=20usize {
        seq += 1;
        let t = 1.0 + i as f64 * 0.066;
        let j = ((i % 3) as f64 - 1.0) * 2.0;
        eng.on_observation(
            SemanticObservation {
                product_session_id: "s5".to_owned(),
                sequence: seq,
                source_generation: 1,
                map_id: String::new(),
                content_epoch: 0,
                status: ObservationStatus::Positive,
                reason: String::new(),
                source_ts: t,
                robot_pose: Some(RobotPose {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    yaw: 0.0,
                    frame_id: "map".to_owned(),
                }),
                map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
                camera_info: Some(k.clone()),
                image: Some(img.clone()),
                depth: None,
                detections: vec![
                    Detection3D {
                        id: "p_poster".to_owned(),
                        label: "person".to_owned(),
                        confidence: 0.78,
                        bbox_2d: [420.0 + j, 120.0 + j, 490.0 + j, 260.0 + j],
                        position: Some([3.0, -0.7, 0.9]),
                        dino_feature: None,
                        ts: t,
                    },
                    Detection3D {
                        id: "p_real".to_owned(),
                        label: "person".to_owned(),
                        confidence: 0.92,
                        bbox_2d: [180.0 + i as f64 * 0.5, 100.0, 260.0 + i as f64 * 0.5, 400.0],
                        position: Some([2.5 + i as f64 * 0.02, 0.4, 0.9]),
                        dino_feature: None,
                        ts: t,
                    },
                ],
            },
            None,
            t,
            t,
        );
    }
    let (sel2, acts2) = eng.get_follow_selection(&task_id, "s5", true, 2.35, 2.35);
    for a in &acts2 {
        if matches!(a, FollowAction::RunCandidateReview { .. }) {
            // Confirm only real person is sent to VLM if new frames unreviewed, and confirm poster kind stays non_person
        }
    }
    if acts2.iter().any(|a| {
        if let FollowAction::RunCandidateReview { candidates, .. } = a {
            candidates
                .iter()
                .any(|c| c.get("target_id").and_then(Value::as_str) == Some("p_poster"))
        } else {
            false
        }
    }) {
        re_queried += 1;
    }
    let poster_suppressed = sel2["candidates"]
        .as_array()
        .is_some_and(|arr| {
            arr.iter().any(|c| {
                c["target_id"].as_str() == Some("p_poster")
                    && c["kind"].as_str() == Some("non_person")
            })
        });
    let pass = !acts1.is_empty() && poster_suppressed && re_queried == 0;
    println!(
        "S5 poster_cache      : {}  poster_suppressed={}  poster_re_queried={}",
        if pass { "PASS" } else { "FAIL" },
        poster_suppressed,
        re_queried
    );
    pass
}

fn eval_s6_depth_wall_burst() -> bool {
    let k = intrinsics_640();
    let depth = sample_depth_wall(30);
    let tf = map_from_camera_pose([0.0, 0.0, 0.0], 0.45);
    let pos = project_person_3d([240.0, 80.0, 380.0, 420.0], &depth, &k, Some(&tf));
    let depth_err = pos.map_or(99.0, |p| (p[0] - 2.20).abs());

    // Burst dt = 0.005 s with 0.15 m measurement jitter -> baseline spikes above 3.0 m/s!
    let mut pt = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    pt.lock_target(
        &CandidateSnapshot {
            id: "p1".to_owned(),
            label: "person".to_owned(),
            position: Some([2.20, 0.0, 0.9]),
            bbox: [240.0, 80.0, 380.0, 420.0],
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
    pt.update(
        &[CandidateSnapshot {
            id: "p1".to_owned(),
            label: "person".to_owned(),
            position: Some([2.34, 0.0, 0.9]),
            bbox: [240.0, 80.0, 380.0, 420.0],
            confidence: 0.9,
            dino_feature: None,
            clip_feature: None,
            description_score: None,
            ts: 1.005, // 5ms burst timestamp!
        }],
        None,
        1.005,
        1.005,
    );
    let vel = pt.status_json()["velocity"]
        .as_array()
        .map_or(0.0, |v| {
            let vx = v[0].as_f64().unwrap_or(0.0);
            let vy = v[1].as_f64().unwrap_or(0.0);
            vx.hypot(vy)
        });
    let pass = depth_err < 0.15 && vel <= 3.0;
    println!(
        "S6 depth_wall_burst  : {}  depth_err={:.4}m  burst_vel={:.2} m/s (limit <= 3.0)",
        if pass { "PASS" } else { "FAIL" },
        depth_err,
        vel
    );
    pass
}

fn eval_s7_lost_search_sweep() -> bool {
    let k = intrinsics_640();
    let img = textured_bgr(640, 480, 0, 0);
    let mut eng = FollowEngine::new(FollowConfig {
        product_session_id: "s7".to_owned(),
        ..Default::default()
    });
    let mut pose = [0.0, 0.0, 0.0];
    let mut goal = None;
    let mut goals = 0usize;
    let mut cancels = 0usize;
    let dt = 1.0 / 15.0;
    let mut task_id = String::new();
    // 5 visible frames moving right, then exit FOV.
    for step in 0..35usize {
        let t = 1.0 + step as f64 * dt;
        let dets = if step < 6 {
            let y_person = -0.3 - step as f64 * 0.25;
            vec![Detection3D {
                id: "p1".to_owned(),
                label: "person".to_owned(),
                confidence: 0.9,
                bbox_2d: [500.0 + step as f64 * 18.0, 100.0, 560.0 + step as f64 * 18.0, 380.0],
                position: Some([2.5, y_person, 0.9]),
                dino_feature: None,
                ts: t,
            }]
        } else {
            vec![]
        };
        let acts = eng.on_observation(
            SemanticObservation {
                product_session_id: "s7".to_owned(),
                sequence: (step + 1) as u64,
                source_generation: 1,
                map_id: String::new(),
                content_epoch: 0,
                status: if dets.is_empty() { ObservationStatus::Negative } else { ObservationStatus::Positive },
                reason: String::new(),
                source_ts: t,
                robot_pose: Some(RobotPose {
                    x: pose[0],
                    y: pose[1],
                    z: 0.0,
                    yaw: pose[2],
                    frame_id: "map".to_owned(),
                }),
                map_from_camera: Some(map_from_camera_pose(pose, 0.45)),
                camera_info: Some(k.clone()),
                image: Some(img.clone()),
                depth: None,
                detections: dets,
            },
            None,
            t,
            t,
        );
        if step == 0 {
            let (rcpt, sa) = eng.start_follow("person", "p1", "r7", "cli", false, None, t, t);
            task_id = extract_task_id(&rcpt);
            handle_actions(&mut eng, &sa, &mut goal, &mut goals, &mut cancels, t);
        }
        handle_actions(&mut eng, &acts, &mut goal, &mut goals, &mut cancels, t);
        step_robot(&mut pose, goal, dt);
    }
    let st = eng.get_follow_task(&task_id, "s7", 3.3, 3.3);
    let searching = st["details"]["state"].as_str() == Some("searching");
    let right_sweep = pose[2] < -0.15;
    let pass = searching && right_sweep && cancels >= 1;
    println!(
        "S7 lost_search_sweep : {}  state={:?}  robot_yaw={:.3}rad  cancels={}",
        if pass { "PASS" } else { "FAIL" },
        st["details"]["state"].as_str(),
        pose[2],
        cancels
    );
    pass
}

fn eval_s8_estop_mode_switch() -> bool {
    let k = intrinsics_640();
    let img = textured_bgr(640, 480, 0, 0);
    let mut eng = FollowEngine::new(FollowConfig {
        product_session_id: "s8".to_owned(),
        ..Default::default()
    });
    let mut goal = None;
    let mut goals = 0usize;
    let mut cancels = 0usize;
    eng.on_observation(
        SemanticObservation {
            product_session_id: "s8".to_owned(),
            sequence: 1,
            source_generation: 1,
            map_id: String::new(),
            content_epoch: 0,
            status: ObservationStatus::Positive,
            reason: String::new(),
            source_ts: 1.0,
            robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".to_owned() }),
            map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
            camera_info: Some(k.clone()),
            image: Some(img.clone()),
            depth: None,
            detections: vec![Detection3D {
                id: "p1".to_owned(),
                label: "person".to_owned(),
                confidence: 0.9,
                bbox_2d: [280.0, 100.0, 360.0, 380.0],
                position: Some([3.0, 0.0, 0.9]),
                dino_feature: None,
                ts: 1.0,
            }],
        },
        None,
        1.0,
        1.0,
    );
    let (_, sa) = eng.start_follow("person", "p1", "r8", "cli", false, None, 1.0, 1.0);
    handle_actions(&mut eng, &sa, &mut goal, &mut goals, &mut cancels, 1.0);
    let (_, estop_acts) = eng.cancel_for_estop("estop_hw", 1.1, 1.1);
    let estop_cancelled = estop_acts.iter().any(|a| matches!(a, FollowAction::CancelGoals { .. }));
    let obs2 = eng.on_observation(
        SemanticObservation {
            product_session_id: "s8".to_owned(),
            sequence: 2,
            source_generation: 1,
            map_id: String::new(),
            content_epoch: 0,
            status: ObservationStatus::Positive,
            reason: String::new(),
            source_ts: 1.2,
            robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".to_owned() }),
            map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
            camera_info: Some(k),
            image: Some(img),
            depth: None,
            detections: vec![Detection3D {
                id: "p1".to_owned(),
                label: "person".to_owned(),
                confidence: 0.9,
                bbox_2d: [280.0, 100.0, 360.0, 380.0],
                position: Some([3.2, 0.0, 0.9]),
                dino_feature: None,
                ts: 1.2,
            }],
        },
        None,
        1.2,
        1.2,
    );
    let no_goal_after_estop = !obs2.iter().any(|a| matches!(a, FollowAction::PublishGoal { .. }));

    let mut eng2 = FollowEngine::new(FollowConfig {
        product_session_id: "s8b".to_owned(),
        ..Default::default()
    });
    let (rcpt2, _) = eng2.start_follow("person", "p1", "r8b", "cli", false, None, 1.0, 1.0);
    let tid2 = extract_task_id(&rcpt2);
    let (sw_ok, sw_acts) = eng2.cancel_for_mode_switch("mode_switch_map", 1.1, 1.1);
    let t2 = eng2.get_follow_task(&tid2, "s8b", 1.2, 1.2);
    let sw_cancel_state = t2["state"].as_str() == Some("cancelling") || t2["state"].as_str() == Some("cancelled");
    let pass = goals >= 1 && estop_cancelled && no_goal_after_estop && sw_ok && !sw_acts.is_empty() && sw_cancel_state;
    println!(
        "S8 estop_mode_switch : {}  initial_goals={}  estop_cancelled={}  blocked_post_estop={}  mode_switch_cancelled={}",
        if pass { "PASS" } else { "FAIL" },
        goals,
        estop_cancelled,
        no_goal_after_estop,
        sw_ok
    );
    pass
}

fn make_mix_vec(a: &[f32], wa: f32, b: &[f32], wb: f32) -> Vec<f32> {
    let raw: Vec<f32> = a.iter().zip(b.iter()).map(|(&x, &y)| x * wa + y * wb).collect();
    normalize_dino(&raw).unwrap()
}

fn eval_s9_trilock_red_zero_vlm() -> bool {
    let k = intrinsics_640();
    let img = textured_bgr(640, 480, 0, 0);
    let mut eng = FollowEngine::new(FollowConfig {
        product_session_id: "s9".to_owned(),
        ..Default::default()
    });
    eng.set_capabilities(true, false, true, true);
    let f_ref = make_unit_vec(12, None);
    let f_red = make_mix_vec(&f_ref, 0.20, &make_unit_vec(22, None), 0.9797959);
    eng.on_observation(
        SemanticObservation {
            product_session_id: "s9".to_owned(),
            sequence: 1,
            source_generation: 1,
            map_id: String::new(),
            content_epoch: 0,
            status: ObservationStatus::Positive,
            reason: String::new(),
            source_ts: 1.0,
            robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
            map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
            camera_info: Some(k.clone()),
            image: Some(img.clone()),
            depth: None,
            detections: vec![Detection3D {
                id: "p1".into(),
                label: "person".into(),
                confidence: 0.92,
                bbox_2d: [280.0, 100.0, 360.0, 380.0],
                position: Some([2.5, 0.0, 0.9]),
                dino_feature: Some(f_ref),
                ts: 1.0,
            }],
        },
        None,
        1.0,
        1.0,
    );
    eng.start_follow("person", "p1", "r9", "cli", false, None, 1.0, 1.0);

    let mut vlm_calls = 0usize;
    let mut goal_calls = 0usize;
    for step in 1..=100u64 {
        let ts = 1.0 + step as f64 / 15.0;
        let acts = eng.on_observation(
            SemanticObservation {
                product_session_id: "s9".to_owned(),
                sequence: step + 1,
                source_generation: 1,
                map_id: String::new(),
                content_epoch: 0,
                status: ObservationStatus::Positive,
                reason: String::new(),
                source_ts: ts,
                robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
                map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
                camera_info: Some(k.clone()),
                image: Some(img.clone()),
                depth: None,
                detections: vec![Detection3D {
                    id: "p2".into(),
                    label: "person".into(),
                    confidence: 0.90,
                    bbox_2d: [280.0, 100.0, 360.0, 380.0],
                    position: Some([2.6, 0.0, 0.9]),
                    dino_feature: Some(f_red.clone()),
                    ts,
                }],
            },
            None,
            ts,
            ts,
        );
        vlm_calls += acts.iter().filter(|a| matches!(a, FollowAction::RunVlmVerify { .. })).count();
        goal_calls += acts.iter().filter(|a| matches!(a, FollowAction::PublishGoal { .. })).count();
    }
    let pass = vlm_calls == 0 && goal_calls == 0;
    println!(
        "S9 red_zero_vlm      : {}  vlm_calls={} (100 frames)  spurious_goals={}",
        if pass { "PASS" } else { "FAIL" },
        vlm_calls,
        goal_calls
    );
    pass
}

fn eval_s10_corner_breadcrumb_hold() -> bool {
    let k = intrinsics_640();
    let img = textured_bgr(640, 480, 0, 0);
    let mut eng = FollowEngine::new(FollowConfig {
        product_session_id: "s10".to_owned(),
        ..Default::default()
    });
    let dino = make_unit_vec(7, None);
    let mut pose = [0.0, 0.0, 0.0];
    let mut goal: Option<[f64; 3]> = None;
    let mut goals = 0usize;
    let mut cancels = 0usize;
    let mut cut_corner = false;
    let mut task_id = String::new();
    let dt = 1.0 / 15.0;

    for step in 0..120usize {
        let t = 1.0 + step as f64 * dt;
        let walk_t = (t - 1.0).min(6.0);
        // L-shaped walk: 2.0 m east to corner [4.5, 0], then 3.0 m north to [4.5, 3.0].
        let person = if walk_t <= 2.5 {
            [2.0 + walk_t, 0.0, 0.9]
        } else {
            [4.5, (walk_t - 2.5) * 0.9, 0.9]
        };
        let acts = eng.on_observation(
            SemanticObservation {
                product_session_id: "s10".to_owned(),
                sequence: (step + 1) as u64,
                source_generation: 1,
                map_id: String::new(),
                content_epoch: 0,
                status: ObservationStatus::Positive,
                reason: String::new(),
                source_ts: t,
                robot_pose: Some(RobotPose { x: pose[0], y: pose[1], z: 0.0, yaw: pose[2], frame_id: "map".into() }),
                map_from_camera: Some(map_from_camera_pose(pose, 0.45)),
                camera_info: Some(k.clone()),
                image: Some(img.clone()),
                depth: None,
                detections: vec![Detection3D {
                    id: "p1".into(),
                    label: "person".into(),
                    confidence: 0.92,
                    bbox_2d: [260.0, 100.0, 340.0, 380.0],
                    position: Some(person),
                    dino_feature: Some(dino.clone()),
                    ts: t,
                }],
            },
            None,
            t,
            t,
        );
        if step == 0 {
            let (rcpt, sa) = eng.start_follow("person", "p1", "r10", "cli", false, None, t, t);
            task_id = extract_task_id(&rcpt);
            handle_actions(&mut eng, &sa, &mut goal, &mut goals, &mut cancels, t);
        }
        handle_actions(&mut eng, &acts, &mut goal, &mut goals, &mut cancels, t);
        if let Some(g) = goal {
            // Turning north before x reaches 4.0 would be corner cutting!
            if g[0] < 4.0 && g[1] > 0.35 {
                cut_corner = true;
            }
        }
        step_robot(&mut pose, goal, dt);
    }
    let st = eng.get_follow_task(&task_id, "s10", 9.0, 9.0);
    let end_dist = (4.5 - pose[0]).hypot(3.15 - pose[1]);
    let pass = !cut_corner && end_dist <= 2.0 && st["details"]["breadcrumb_len"].as_u64().unwrap_or(0) >= 5;
    println!(
        "S10 corner_breadcrumb: {}  cut_corner={}  final_dist={:.2}m  crumbs={}",
        if pass { "PASS" } else { "FAIL" },
        cut_corner,
        end_dist,
        st["details"]["breadcrumb_len"].as_u64().unwrap_or(0)
    );
    pass
}

fn eval_s11_vlm_timeout_search() -> bool {
    let k = intrinsics_640();
    let img = textured_bgr(640, 480, 0, 0);
    let mut cfg = FollowConfig {
        product_session_id: "s11".to_owned(),
        ..Default::default()
    };
    cfg.vlm_verify_timeout_s = 1.0;
    cfg.lost_search_timeout_s = 4.0;
    let mut eng = FollowEngine::new(cfg);
    eng.set_capabilities(true, false, true, true);
    let f_ref = make_unit_vec(31, None);
    let f_yel = make_mix_vec(&f_ref, 0.55, &make_unit_vec(32, None), (1.0 - 0.55 * 0.55_f32).sqrt());

    eng.on_observation(
        SemanticObservation {
            product_session_id: "s11".to_owned(),
            sequence: 1,
            source_generation: 1,
            map_id: String::new(),
            content_epoch: 0,
            status: ObservationStatus::Positive,
            reason: String::new(),
            source_ts: 1.0,
            robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
            map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
            camera_info: Some(k.clone()),
            image: Some(img.clone()),
            depth: None,
            detections: vec![Detection3D {
                id: "p1".into(),
                label: "person".into(),
                confidence: 0.9,
                bbox_2d: [280.0, 100.0, 360.0, 380.0],
                position: Some([2.5, -0.5, 0.9]),
                dino_feature: Some(f_ref),
                ts: 1.0,
            }],
        },
        None,
        1.0,
        1.0,
    );
    let mut goal: Option<[f64; 3]> = None;
    let mut goals = 0usize;
    let mut cancels = 0usize;
    let (_, sa) = eng.start_follow("person", "p1", "r11", "cli", false, None, 1.0, 1.0);
    handle_actions(&mut eng, &sa, &mut goal, &mut goals, &mut cancels, 1.0);

    let mut req = None;
    for s in 1..=5u64 {
        let t = 1.0 + s as f64 * 0.2;
        let acts = eng.on_observation(
            SemanticObservation {
                product_session_id: "s11".to_owned(),
                sequence: s + 1,
                source_generation: 1,
                map_id: String::new(),
                content_epoch: 0,
                status: ObservationStatus::Positive,
                reason: String::new(),
                source_ts: t,
                robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
                map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
                camera_info: Some(k.clone()),
                image: Some(img.clone()),
                depth: None,
                detections: vec![Detection3D {
                    id: "p2".into(),
                    label: "person".into(),
                    confidence: 0.9,
                    bbox_2d: [280.0, 100.0, 360.0, 380.0],
                    position: Some([2.6, -0.6, 0.9]),
                    dino_feature: Some(f_yel.clone()),
                    ts: t,
                }],
            },
            None,
            t,
            t,
        );
        for a in &acts {
            if let FollowAction::RunVlmVerify { request_id, generation, candidate_id, source_ts, .. } = a {
                req = Some((*request_id, *generation, candidate_id.clone(), *source_ts, t));
            }
        }
        handle_actions(&mut eng, &acts, &mut goal, &mut goals, &mut cancels, t);
    }
    let (id, gen, cid, sts, t0) = req.unwrap();
    eng.apply_vlm_verify_result(id, gen, "person", &cid, sts, VerifyOutcome::Timeout, t0 + 1.01);
    let st_mid = eng.get_servo_status(t0 + 1.1, t0 + 1.1);
    let unpaused_search = !st_mid["verify_in_flight"].as_bool().unwrap_or(true);
    let empty_acts = eng.on_observation(
        SemanticObservation {
            product_session_id: "s11".to_owned(),
            sequence: 20,
            source_generation: 1,
            map_id: String::new(),
            content_epoch: 0,
            status: ObservationStatus::Negative,
            reason: String::new(),
            source_ts: t0 + 1.2,
            robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
            map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
            camera_info: Some(k),
            image: Some(img),
            depth: None,
            detections: vec![],
        },
        None,
        t0 + 1.2,
        t0 + 1.2,
    );
    let rotates = empty_acts.iter().any(|a| matches!(a, FollowAction::PublishGoal { .. }));
    let pass = unpaused_search && rotates;
    println!(
        "S11 vlm_timeout_recov: {}  cleared_flight={}  search_resumed={}",
        if pass { "PASS" } else { "FAIL" },
        unpaused_search,
        rotates
    );
    pass
}

fn eval_s12_dual_memory_backview() -> bool {
    let k = intrinsics_640();
    let img = textured_bgr(640, 480, 0, 0);
    let mut eng = FollowEngine::new(FollowConfig {
        product_session_id: "s12".to_owned(),
        ..Default::default()
    });
    eng.set_capabilities(true, false, true, true);
    let f_front = make_unit_vec(51, None);
    let f_side = make_mix_vec(&f_front, 0.72, &make_unit_vec(52, None), (1.0 - 0.72 * 0.72_f32).sqrt());
    let mut f_back_raw = vec![0.0_f32; 384];
    f_back_raw[51] = 0.38;
    f_back_raw[52] = 0.92;
    f_back_raw[53] = (1.0 - 0.38_f32 * 0.38 - 0.92 * 0.92).max(0.0).sqrt();
    let f_back = normalize_dino(&f_back_raw).unwrap();

    eng.on_observation(
        SemanticObservation {
            product_session_id: "s12".to_owned(),
            sequence: 1,
            source_generation: 1,
            map_id: String::new(),
            content_epoch: 0,
            status: ObservationStatus::Positive,
            reason: String::new(),
            source_ts: 1.0,
            robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
            map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
            camera_info: Some(k.clone()),
            image: Some(img.clone()),
            depth: None,
            detections: vec![Detection3D {
                id: "p1".into(),
                label: "person".into(),
                confidence: 0.92,
                bbox_2d: [280.0, 100.0, 360.0, 380.0],
                position: Some([2.5, 0.0, 0.9]),
                dino_feature: Some(f_front),
                ts: 1.0,
            }],
        },
        None,
        1.0,
        1.0,
    );
    eng.start_follow("person", "p1", "r12", "cli", false, None, 1.0, 1.0);
    for i in 1..=4u64 {
        let t = 1.0 + i as f64 * 0.1;
        eng.on_observation(
            SemanticObservation {
                product_session_id: "s12".to_owned(),
                sequence: i + 1,
                source_generation: 1,
                map_id: String::new(),
                content_epoch: 0,
                status: ObservationStatus::Positive,
                reason: String::new(),
                source_ts: t,
                robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
                map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
                camera_info: Some(k.clone()),
                image: Some(img.clone()),
                depth: None,
                detections: vec![Detection3D {
                    id: "p1".into(),
                    label: "person".into(),
                    confidence: 0.92,
                    bbox_2d: [280.0, 100.0, 360.0, 380.0],
                    position: Some([2.5, 0.0, 0.9]),
                    dino_feature: Some(f_side.clone()),
                    ts: t,
                }],
            },
            None,
            t,
            t,
        );
    }
    let mut vreq = None;
    for i in 5..=8u64 {
        let t = 1.0 + i as f64 * 0.1;
        let acts = eng.on_observation(
            SemanticObservation {
                product_session_id: "s12".to_owned(),
                sequence: i + 1,
                source_generation: 1,
                map_id: String::new(),
                content_epoch: 0,
                status: ObservationStatus::Positive,
                reason: String::new(),
                source_ts: t,
                robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
                map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
                camera_info: Some(k.clone()),
                image: Some(img.clone()),
                depth: None,
                detections: vec![Detection3D {
                    id: "p1".into(),
                    label: "person".into(),
                    confidence: 0.90,
                    bbox_2d: [280.0, 100.0, 360.0, 380.0],
                    position: Some([2.5, 0.0, 0.9]),
                    dino_feature: Some(f_back.clone()),
                    ts: t,
                }],
            },
            None,
            t,
            t,
        );
        for a in acts {
            if let FollowAction::RunVlmVerify { request_id, generation, candidate_id, source_ts, .. } = a {
                vreq = Some((request_id, generation, candidate_id, source_ts, t));
            }
        }
    }
    let local_learned = eng.tracker().local_view_count() >= 1;
    let pass = if let Some((id, gen, cid, sts, t)) = vreq {
        eng.apply_vlm_verify_result(id, gen, "person", &cid, sts, VerifyOutcome::Verdict(IdentityVerdict::Match), t + 0.05);
        eng.on_observation(
            SemanticObservation {
                product_session_id: "s12".to_owned(),
                sequence: 10,
                source_generation: 1,
                map_id: String::new(),
                content_epoch: 0,
                status: ObservationStatus::Positive,
                reason: String::new(),
                source_ts: t + 0.1,
                robot_pose: Some(RobotPose { x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, frame_id: "map".into() }),
                map_from_camera: Some(map_from_camera_pose([0.0, 0.0, 0.0], 0.45)),
                camera_info: Some(k),
                image: Some(img),
                depth: None,
                detections: vec![Detection3D {
                    id: "p1".into(),
                    label: "person".into(),
                    confidence: 0.90,
                    bbox_2d: [280.0, 100.0, 360.0, 380.0],
                    position: Some([2.6, 0.0, 0.9]),
                    dino_feature: Some(f_back),
                    ts: t + 0.1,
                }],
            },
            None,
            t + 0.1,
            t + 0.1,
        );
        local_learned && eng.tracker().verified_view_count() >= 1
    } else {
        false
    };
    println!(
        "S12 dual_mem_backview: {}  local_views={}  verified_views={}",
        if pass { "PASS" } else { "FAIL" },
        eng.tracker().local_view_count(),
        eng.tracker().verified_view_count()
    );
    pass
}

fn eval_s13_harsh_depth_mode() -> bool {
    let w = 160u32;
    let h = 160u32;
    let mut px = vec![4900u16; (w * h) as usize];
    for r in 20..140u32 {
        for c in 40..120u32 {
            let hash = ((r * 73856093) ^ (c * 19349663)) % 100;
            if hash < 38 {
                px[(r * w + c) as usize] = 0;
            } else {
                let u = ((hash as f64 - 69.0) / 31.0).clamp(-1.0, 1.0);
                px[(r * w + c) as usize] = (2026.0 + u * u * u * 135.0).round() as u16;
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
    let err = project_person_3d([40.0, 20.0, 120.0, 140.0], &depth, &k, None)
        .map_or(f64::INFINITY, |p| (p[2] - 2.026).abs());
    let pass = err < 0.015;
    println!("S13 harsh_depth_mode : {}  mode_err={:.4}m", if pass { "PASS" } else { "FAIL" }, err);
    pass
}

fn eval_s14_hmiou_reid_crossing() -> bool {
    let f1 = make_unit_vec(12, None);
    let f2 = make_unit_vec(77, None);
    let mut bt = ByteTracker2D::new(15, 0.45, 0.1, 0.45, 30, 0.85, 0.5);
    let mk = |bbox: [f32; 4], score: f32, f: &[f32]| Detection2D {
        bbox,
        score,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: Some(f.to_vec()),
    };
    let t0 = bt.update(&[mk([100.0, 100.0, 160.0, 300.0], 0.9, &f1), mk([125.0, 100.0, 185.0, 300.0], 0.9, &f2)], None, Some(1.0));
    let id1 = t0[0].track_id;
    let id2 = t0[1].track_id;
    let t1 = bt.update(&[mk([122.0, 100.0, 182.0, 300.0], 0.9, &f1), mk([103.0, 100.0, 163.0, 300.0], 0.85, &f2)], None, Some(1.07));
    let ok1 = t1.iter().find(|d| d.dino_feature.as_deref() == Some(f1.as_slice())).and_then(|d| d.track_id) == id1;
    let ok2 = t1.iter().find(|d| d.dino_feature.as_deref() == Some(f2.as_slice())).and_then(|d| d.track_id) == id2;
    let pass = ok1 && ok2;
    println!("S14 hmiou_reid_cross : {}  id_swaps={}", if pass { "PASS" } else { "FAIL" }, usize::from(!ok1) + usize::from(!ok2));
    pass
}

fn eval_s15_one_euro_jitter_lag() -> bool {
    let mut pt = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    pt.set_capabilities(false, true);
    let f = make_unit_vec(9, None);
    let lock = CandidateSnapshot {
        id: "p1".into(),
        label: "person".into(),
        position: Some([2.0, 0.0, 0.9]),
        bbox: [100.0, 80.0, 160.0, 320.0],
        confidence: 0.95,
        dino_feature: Some(f),
        clip_feature: None,
        description_score: None,
        ts: 1.0,
    };
    pt.lock_target(&lock, None, 1.0, 1.0);
    let mut jitter = 0.0_f64;
    for i in 1..=10 {
        let t = 1.0 + i as f64 / 15.0;
        let sign = if i % 2 == 1 { 1.0 } else { -1.0 };
        pt.update(&[CandidateSnapshot { ts: t, position: Some([2.0 + sign * 0.08, 0.0, 0.9]), confidence: 0.85, ..lock.clone() }], None, t, t);
        jitter = jitter.max((pt.get_person_position(t).unwrap()[0] - 2.0).abs());
    }
    let mut walker = PersonTracker::new(1.5, 5.0, 0.65, 0.03);
    walker.set_capabilities(false, true);
    walker.lock_target(&lock, None, 1.0, 1.0);
    for i in 1..=8 {
        let t = 1.0 + i as f64 * 0.20;
        walker.update(&[CandidateSnapshot { ts: t, position: Some([2.0 + 1.4 * (i as f64 * 0.20), 0.0, 0.9]), confidence: 0.95, ..lock.clone() }], None, t, t);
    }
    let walk_lag = (2.0 + 1.4 * 1.6) - walker.get_person_position(2.6).unwrap()[0];
    let pass = jitter < 0.026 && walk_lag < 0.36;
    println!("S15 one_euro_adapt   : {}  max_jitter={:.4}m  walk_lag={:.4}m (ema_lag=0.4129m)", if pass { "PASS" } else { "FAIL" }, jitter, walk_lag);
    pass
}

fn eval_s16_giou_relink_occl() -> bool {
    let f1 = make_unit_vec(19, None);
    let f2 = make_unit_vec(91, None);
    let mk = |bbox: [f32; 4], f: &[f32]| Detection2D {
        bbox,
        score: 0.9,
        label: "person".into(),
        class_id: 0,
        track_id: None,
        dino_feature: Some(f.to_vec()),
    };
    let mut bt = ByteTracker2D::new(15, 0.45, 0.1, 0.45, 30, 0.85, 0.5);
    let t0 = bt.update(&[mk([100.0, 100.0, 160.0, 300.0], &f1)], None, Some(1.0));
    let id0 = t0[0].track_id;
    for k in 1..=4 {
        let _ = bt.update(&[], None, Some(1.0 + k as f64 * 0.07));
    }
    let rec = bt.update(&[mk([175.0, 100.0, 235.0, 300.0], &f1)], None, Some(1.35));
    let relinked = rec.first().and_then(|d| d.track_id) == id0;

    let mut bt_str = ByteTracker2D::new(15, 0.45, 0.1, 0.45, 30, 0.85, 0.5);
    let s0 = bt_str.update(&[mk([100.0, 100.0, 160.0, 300.0], &f1)], None, Some(1.0));
    let sid0 = s0[0].track_id;
    for k in 1..=4 {
        let _ = bt_str.update(&[], None, Some(1.0 + k as f64 * 0.07));
    }
    let srec = bt_str.update(&[mk([175.0, 100.0, 235.0, 300.0], &f2)], None, Some(1.35));
    let stranger_new = srec.first().and_then(|d| d.track_id) != sid0;
    let pass = relinked && stranger_new;
    println!("S16 giou_relink_occl : {}  relinked={}  stranger_new_id={}", if pass { "PASS" } else { "FAIL" }, relinked, stranger_new);
    pass
}

fn main() {
    run_microbenchmarks();
    println!("\n=== PART B: 16-SCENARIO CLOSED-LOOP TRILOCK STRESS EVALUATION ===");
    let mut passed = 0usize;
    let total = 16usize;
    for ok in [
        eval_s1_straight(),
        eval_s2_rapid_turn(),
        eval_s3_pillar_occlusion(),
        eval_s4_post_crossing_probe(),
        eval_s5_poster_cache(),
        eval_s6_depth_wall_burst(),
        eval_s7_lost_search_sweep(),
        eval_s8_estop_mode_switch(),
        eval_s9_trilock_red_zero_vlm(),
        eval_s10_corner_breadcrumb_hold(),
        eval_s11_vlm_timeout_search(),
        eval_s12_dual_memory_backview(),
        eval_s13_harsh_depth_mode(),
        eval_s14_hmiou_reid_crossing(),
        eval_s15_one_euro_jitter_lag(),
        eval_s16_giou_relink_occl(),
    ] {
        if ok {
            passed += 1;
        }
    }
    println!("\nSUMMARY: {}/{} scenarios passed", passed, total);
}
