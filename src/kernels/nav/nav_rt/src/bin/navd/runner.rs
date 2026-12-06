//! Control-loop health telemetry and main `navd` Zenoh daemon loop.

use super::*;

pub(super) fn evaluate_control_loop_health(
    overruns: &[f64],
    utils: &[f64],
    miss_ratio_limit: f64,
    p95_util_limit: f64,
) -> (bool, &'static str, usize, f64, f64, f64) {
    let overrun_count = overruns.iter().filter(|&&v| v > 0.0).count();
    let max_overrun_ms = overruns.iter().copied().fold(0.0_f64, f64::max);
    let miss_ratio = if overruns.is_empty() {
        0.0
    } else {
        overrun_count as f64 / overruns.len() as f64
    };
    let p95_util = if utils.is_empty() {
        0.0
    } else {
        let mut sorted = utils.to_vec();
        sorted.sort_by(f64::total_cmp);
        let idx = ((sorted.len() - 1) * 95) / 100;
        sorted[idx]
    };
    if overruns.len() < 32 {
        (true, "healthy", overrun_count, max_overrun_ms, miss_ratio, p95_util)
    } else if miss_ratio > miss_ratio_limit {
        (
            false,
            "deadline_miss_ratio_high",
            overrun_count,
            max_overrun_ms,
            miss_ratio,
            p95_util,
        )
    } else if p95_util > p95_util_limit {
        (
            false,
            "p95_utilization_high",
            overrun_count,
            max_overrun_ms,
            miss_ratio,
            p95_util,
        )
    } else {
        (true, "healthy", overrun_count, max_overrun_ms, miss_ratio, p95_util)
    }
}

pub(super) fn summarize_loop_periods(periods: &[f64]) -> (f64, f64, f64) {
    let Some(&last_ms) = periods.last() else {
        return (0.0, 0.0, 0.0);
    };
    let max_ms = periods.iter().copied().fold(0.0_f64, f64::max);
    let mut sorted = periods.to_vec();
    sorted.sort_by(f64::total_cmp);
    let idx = ((sorted.len() - 1) * 95) / 100;
    (last_ms, sorted[idx], max_ms)
}

pub(super) fn sample_straight_line(start: [f64; 3], goal: [f64; 3], step_m: f64) -> Vec<[f64; 3]> {
    let dx = goal[0] - start[0];
    let dy = goal[1] - start[1];
    let dz = goal[2] - start[2];
    let dist = (dx * dx + dy * dy + dz * dz).sqrt();
    let n = ((dist / step_m).ceil() as usize).clamp(1, 512);
    let mut pts = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let t = i as f64 / n as f64;
        pts.push([start[0] + t * dx, start[1] + t * dy, start[2] + t * dz]);
    }
    pts
}

pub(super) fn run(cfg: NavdConfig) -> Result<(), String> {
    let session = BusSession::open(cfg.domain_id, None)?;

    // Subscribers
    let tf_sub = session.declare_typed_subscriber::<msg::TFMessage>(
        topics::TF.wire_key,
        topics::TF.qos,
    )?;
    let odom_sub = session.declare_typed_subscriber::<msg::Odometry>(
        topics::ODOMETRY.wire_key,
        topics::ODOMETRY.qos,
    )?;
    let cloud_sub = session.declare_typed_subscriber::<msg::PointCloud2>(
        topics::REGISTERED_CLOUD.wire_key,
        topics::REGISTERED_CLOUD.qos,
    )?;
    let depth_enabled = cfg.depth_supplement.enabled;
    if depth_enabled && !cfg.depth_supplement.extrinsic_set {
        eprintln!(
            "lingtu_navd: depth supplement enabled without LINGTU_NAV_CAMERA_TO_BODY; using default optical extrinsics"
        );
    }
    let depth_sub = depth_enabled
        .then(|| {
            session.declare_typed_subscriber::<msg::Image>(
                topics::CAMERA_DEPTH.wire_key,
                topics::CAMERA_DEPTH.qos,
            )
        })
        .transpose()?;
    let cam_info_sub = depth_enabled
        .then(|| {
            session.declare_typed_subscriber::<msg::CameraInfo>(
                topics::CAMERA_INFO.wire_key,
                topics::CAMERA_INFO.qos,
            )
        })
        .transpose()?;
    let mut depth_shm = if depth_enabled {
        let shm_name = cfg
            .depth_supplement
            .shm_name
            .as_deref()
            .unwrap_or("/lingtu_camera_depth");
        match DepthShmReader::new(shm_name) {
            Ok(reader) => Some(reader),
            Err(err) => {
                eprintln!("lingtu_navd: disabled depth SHM {shm_name}: {err}");
                None
            }
        }
    } else {
        None
    };
    let mut cached_cam_info: Option<DepthIntrinsics> = None;
    let mut last_depth_ingest_s = f64::NEG_INFINITY;
    let driver_sub = session.declare_typed_subscriber::<msg::DriverControlState>(
        topics::DRIVER_CONTROL_STATE.wire_key,
        topics::DRIVER_CONTROL_STATE.qos,
    )?;
    let nav_cmd_sub = session.declare_typed_subscriber::<msg::NavigationCommandRequest>(
        topics::NAV_COMMAND_REQUEST.wire_key,
        topics::NAV_COMMAND_REQUEST.qos,
    )?;
    let plan_req_sub = session.declare_typed_subscriber::<msg::PlanRequest>(
        topics::PLAN_REQUEST.wire_key,
        topics::PLAN_REQUEST.qos,
    )?;
    let op_ctrl_sub = session.declare_typed_subscriber::<msg::OperatorMotionControl>(
        topics::OPERATOR_MOTION_CONTROL.wire_key,
        topics::OPERATOR_MOTION_CONTROL.qos,
    )?;
    let op_sample_sub = session.declare_typed_subscriber::<msg::OperatorMotionSample>(
        topics::OPERATOR_MOTION_SAMPLE.wire_key,
        topics::OPERATOR_MOTION_SAMPLE.qos,
    )?;
    let geofence_sub = session.declare_typed_subscriber::<msg::GeofenceCommandRequest>(
        topics::GEOFENCE_COMMAND.wire_key,
        topics::GEOFENCE_COMMAND.qos,
    )?;
    let exec_grid_sub = session.declare_typed_subscriber::<msg::ExplorationExecutionGrid>(
        topics::EXPLORATION_EXECUTION_SNAPSHOT.wire_key,
        topics::EXPLORATION_EXECUTION_SNAPSHOT.qos,
    )?;
    let seg_req_sub = session.declare_typed_subscriber::<msg::ExplorationSegmentRequest>(
        topics::EXPLORATION_SEGMENT_REQUEST.wire_key,
        topics::EXPLORATION_SEGMENT_REQUEST.qos,
    )?;
    let insp_req_sub = session.declare_typed_subscriber::<msg::InspectionTaskRequest>(
        topics::INSPECTION_TASK_REQUEST.wire_key,
        topics::INSPECTION_TASK_REQUEST.qos,
    )?;
    let insp_evid_sub = session.declare_typed_subscriber::<msg::InspectionEvidenceResult>(
        topics::INSPECTION_EVIDENCE_RESULT.wire_key,
        topics::INSPECTION_EVIDENCE_RESULT.qos,
    )?;
    let map_clear_sub = session.declare_typed_subscriber::<msg::Bool>(
        topics::MAP_CLEARING.wire_key,
        topics::MAP_CLEARING.qos,
    )?;
    let cloud_clear_sub = session.declare_typed_subscriber::<msg::Bool>(
        topics::CLOUD_CLEARING.wire_key,
        topics::CLOUD_CLEARING.qos,
    )?;
    let maps_state_sub = session.declare_typed_subscriber::<msg::MapRuntimeState>(
        topics::MAPS_STATE.wire_key,
        topics::MAPS_STATE.qos,
    )?;
    let loc_health_sub = session.declare_typed_subscriber::<msg::Text>(
        topics::LOCALIZATION_HEALTH.wire_key,
        topics::LOCALIZATION_HEALTH.qos,
    )?;
    let loc_quality_sub = session.declare_typed_subscriber::<msg::Float32>(
        topics::LOCALIZATION_QUALITY.wire_key,
        topics::LOCALIZATION_QUALITY.qos,
    )?;
    let posture_ack_sub = session.declare_typed_subscriber::<msg::MotionPostureAck>(
        topics::MOTION_POSTURE_ACK.wire_key,
        topics::MOTION_POSTURE_ACK.qos,
    )?;

    // Publishers
    let cmd_vel_pub = session.declare_typed_publisher::<msg::FinalVelocityCommand>(
        topics::CMD_VEL.wire_key,
        topics::CMD_VEL.qos,
    )?;
    let posture_req_pub = session.declare_typed_publisher::<msg::MotionPostureRequest>(
        topics::MOTION_POSTURE_REQUEST.wire_key,
        topics::MOTION_POSTURE_REQUEST.qos,
    )?;
    let nav_ack_pub = session.declare_typed_publisher::<msg::NavigationCommandAck>(
        topics::NAV_COMMAND_ACK.wire_key,
        topics::NAV_COMMAND_ACK.qos,
    )?;
    let nav_state_pub = session.declare_typed_publisher::<msg::NavigationState>(
        topics::NAV_STATE.wire_key,
        topics::NAV_STATE.qos,
    )?;
    let goal_status_pub = session.declare_typed_publisher::<msg::NavigationGoalStatus>(
        topics::NAV_GOAL_STATUS.wire_key,
        topics::NAV_GOAL_STATUS.qos,
    )?;
    let global_path_pub = session.declare_typed_publisher::<msg::Path>(
        topics::GLOBAL_PATH.wire_key,
        topics::GLOBAL_PATH.qos,
    )?;
    let local_path_pub = session.declare_typed_publisher::<msg::Path>(
        topics::LOCAL_PATH.wire_key,
        topics::LOCAL_PATH.qos,
    )?;
    let plan_result_pub = session.declare_typed_publisher::<msg::PlanResult>(
        topics::PLAN_RESULT.wire_key,
        topics::PLAN_RESULT.qos,
    )?;
    let op_ack_pub = session.declare_typed_publisher::<msg::OperatorMotionAck>(
        topics::OPERATOR_MOTION_ACK.wire_key,
        topics::OPERATOR_MOTION_ACK.qos,
    )?;
    let op_status_pub = session.declare_typed_publisher::<msg::OperatorMotionStatus>(
        topics::OPERATOR_MOTION_STATUS.wire_key,
        topics::OPERATOR_MOTION_STATUS.qos,
    )?;
    let geofence_ack_pub = session.declare_typed_publisher::<msg::GeofenceCommandAck>(
        topics::GEOFENCE_RESPONSE.wire_key,
        topics::GEOFENCE_RESPONSE.qos,
    )?;
    let geofence_alert_pub = session.declare_typed_publisher::<msg::GeofenceAlert>(
        topics::GEOFENCE_ALERT.wire_key,
        topics::GEOFENCE_ALERT.qos,
    )?;
    let seg_ack_pub = session.declare_typed_publisher::<msg::ExplorationSegmentAck>(
        topics::EXPLORATION_SEGMENT_ACK.wire_key,
        topics::EXPLORATION_SEGMENT_ACK.qos,
    )?;
    let seg_status_pub = session.declare_typed_publisher::<msg::ExplorationSegmentStatus>(
        topics::EXPLORATION_SEGMENT_STATUS.wire_key,
        topics::EXPLORATION_SEGMENT_STATUS.qos,
    )?;
    let insp_ack_pub = session.declare_typed_publisher::<msg::InspectionTaskAck>(
        topics::INSPECTION_TASK_ACK.wire_key,
        topics::INSPECTION_TASK_ACK.qos,
    )?;
    let insp_event_pub = session.declare_typed_publisher::<msg::InspectionTaskEvent>(
        topics::INSPECTION_TASK_EVENT.wire_key,
        topics::INSPECTION_TASK_EVENT.qos,
    )?;
    let insp_status_pub = session.declare_typed_publisher::<msg::InspectionStatus>(
        topics::INSPECTION_STATUS.wire_key,
        topics::INSPECTION_STATUS.qos,
    )?;

    let mut rt = NavdRuntime::new(cfg);

    // Prewarm static map in background if configured at startup.
    if rt.has_valid_static_map() {
        let _ = rt.planner.submit(PlanWorkerJob::Prewarm {
            request_id: "startup-prewarm".to_owned(),
            map_path: PathBuf::from(&rt.map_path),
            identity: rt.map_identity(),
            options: rt.cfg.octo_options,
        });
    }

    if let Some(ref p) = rt.cfg.status_file {
        rt.write_status_file(p);
    }

    let tick_period = Duration::from_secs_f64(1.0 / rt.cfg.tick_hz);
    let status_period = Duration::from_secs_f64(rt.cfg.status_s);
    let mut last_status = Instant::now();
    let mut last_nav_state = Instant::now() - Duration::from_secs(1);
    let mut cmd_vel_msg = msg::FinalVelocityCommand {
        host_boot_id: rt.host_boot_id.clone(),
        producer_boot_id: rt.boot_id.clone(),
        ..Default::default()
    };
    let mut prev_loop_start: Option<Instant> = None;

    while !STOP_REQUESTED.load(Ordering::Relaxed) {
        if let Some(ref stop_path) = rt.cfg.stop_file {
            if stop_path.exists() {
                break;
            }
        }
        let loop_start = Instant::now();
        let actual_period_ms = prev_loop_start
            .map(|prev| loop_start.saturating_duration_since(prev).as_secs_f64() * 1000.0);
        prev_loop_start = Some(loop_start);
        let now_s = now_seconds();
        let mono_s = rt.start_instant.elapsed().as_secs_f64();
        rt.counters.ticks += 1;
        rt.has_health_pub = loc_health_sub.matched_publishers() > 0;
        let mut status_dirty = false;

        // 1. Drain latest sensor & state inputs.
        while let Ok(Some((tf, _))) = tf_sub.take() {
            if let Some(next_tf) = RigidTransform::from_tf_map_odom(&tf) {
                if let Some(prev_tf) = rt.map_odom_tf {
                    if is_tf_jump(&prev_tf, &next_tf) {
                        rt.cancel_active_goal("map_frame_jump", &goal_status_pub);
                        rt.cancel_active_segment(
                            "map_frame_jump",
                            SEGMENT_STATE_CANCELLED,
                            &seg_status_pub,
                        );
                        rt.smoother.reset();
                        rt.reset_spatial_state(false, Some(&global_path_pub));
                        rt.last_tf_jump_mono_s = mono_s;
                        status_dirty = true;
                    }
                }
                rt.map_odom_tf = Some(next_tf);
                rt.last_map_odom_at_s = mono_s;
                if next_tf.stamp_s.is_finite() && next_tf.stamp_s > 0.0 {
                    rt.map_odom_buf.push(next_tf.stamp_s, next_tf);
                }
            }
        }

        while let Ok(Some((health, _))) = loc_health_sub.take() {
            if rt.loc_gate.on_health_json(&health.data, mono_s) {
                rt.cancel_active_goal("map_frame_jump", &goal_status_pub);
                rt.cancel_active_segment(
                    "map_frame_jump",
                    SEGMENT_STATE_CANCELLED,
                    &seg_status_pub,
                );
                rt.smoother.reset();
                rt.reset_spatial_state(false, Some(&global_path_pub));
                rt.last_tf_jump_mono_s = mono_s;
                status_dirty = true;
            }
        }
        while let Ok(Some((qual, _))) = loc_quality_sub.take() {
            rt.loc_gate.on_quality(qual.data, mono_s);
        }

        while let Ok(Some((odom, _))) = odom_sub.take() {
            let p = &odom.pose.pose.position;
            let q = &odom.pose.pose.orientation;
            if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                rt.last_odom_frame_id = odom.header.frame_id.clone();
                rt.measured_twist = LtNavTwist {
                    vx: odom.twist.twist.linear.x,
                    vy: odom.twist.twist.linear.y,
                    wz: odom.twist.twist.angular.z,
                };
                rt.counters.odom_rx += 1;
                let odom_stamp = (odom.header.stamp.sec as f64)
                    + (odom.header.stamp.nanosec as f64) * 1e-9;
                let ob = RigidTransform::from_odometry(&odom).unwrap_or(RigidTransform {
                    tx: p.x,
                    ty: p.y,
                    tz: p.z,
                    qx: 0.0,
                    qy: 0.0,
                    qz: 0.0,
                    qw: 1.0,
                    stamp_s: odom_stamp,
                });
                let map_body = if odom.header.frame_id == "odom" && rt.map_frame != "odom" {
                    let mo = if rt.map_tf_fresh(mono_s) {
                        if odom_stamp.is_finite() && odom_stamp > 0.0 {
                            rt.map_odom_buf
                                .sample(odom_stamp, 0.50)
                                .map(|(t, _)| t)
                                .or_else(|| {
                                    rt.map_odom_tf.filter(|tf| {
                                        tf.stamp_s <= 0.0
                                            || (odom_stamp - tf.stamp_s).abs()
                                                <= rt.cfg.tf_max_age_s.max(0.1)
                                    })
                                })
                        } else {
                            rt.map_odom_tf
                        }
                    } else {
                        None
                    };
                    match mo {
                        Some(mo) => mo.compose(&ob),
                        None if rt.requires_map_tf() => {
                            rt.pose = None;
                            rt.pose_tf = None;
                            continue;
                        }
                        None => ob,
                    }
                } else {
                    ob
                };
                let pos = [map_body.tx, map_body.ty, map_body.tz];
                let yaw = if q.x == 0.0 && q.y == 0.0 && q.z == 0.0 && q.w == 0.0 {
                    yaw_from_quat(q)
                } else {
                    map_body.to_pose6d().yaw
                };
                rt.pose = Some((pos, yaw));
                rt.pose_tf = Some(map_body);
                if odom_stamp.is_finite() && odom_stamp > 0.0 {
                    rt.pose_buf.push(odom_stamp, map_body);
                    rt.update_odom_clock(odom_stamp);
                }
                rt.last_odom_mono_s = mono_s;
                rt.scene.ensure_initialized(pos);
            }
        }
        if rt.requires_map_tf()
            && rt.last_odom_frame_id == "odom"
            && !rt.map_tf_fresh(mono_s)
        {
            rt.pose = None;
            rt.pose_tf = None;
        }

        if let Ok(Some((cloud, _, drained))) = cloud_sub.take_latest() {
            rt.counters.cloud_rx += drained as u64;
            if !(rt.requires_map_tf() && rt.pose_tf.is_none()) {
                let c_stamp = (cloud.header.stamp.sec as f64)
                    + (cloud.header.stamp.nanosec as f64) * 1e-9;
                let map_body = if c_stamp.is_finite() && c_stamp > 0.0 {
                    rt.pose_buf
                        .sample(c_stamp, 0.35)
                        .map(|(t, _)| t)
                        .or_else(|| {
                            rt.pose_tf.filter(|tf| {
                                tf.stamp_s <= 0.0 || (c_stamp - tf.stamp_s).abs() <= 0.35
                            })
                        })
                } else {
                    rt.pose_tf
                };
                let map_odom = if c_stamp.is_finite() && c_stamp > 0.0 {
                    rt.map_odom_buf
                        .sample(c_stamp, 0.50)
                        .map(|(t, _)| t)
                        .or_else(|| {
                            rt.map_odom_tf.filter(|tf| {
                                tf.stamp_s <= 0.0 || (c_stamp - tf.stamp_s).abs() <= 0.50
                            })
                        })
                } else {
                    rt.map_odom_tf
                };
                let origin = map_body
                    .map(|tf| {
                        tf.transform_point([
                            rt.cfg.sensor_offset_x_m,
                            rt.cfg.sensor_offset_y_m,
                            rt.cfg.sensor_offset_z_m,
                        ])
                    })
                    .or_else(|| {
                        rt.pose.map(|(p, _)| {
                            [
                                p[0] + rt.cfg.sensor_offset_x_m,
                                p[1] + rt.cfg.sensor_offset_y_m,
                                p[2] + rt.cfg.sensor_offset_z_m,
                            ]
                        })
                    })
                    .unwrap_or([0.0, 0.0, rt.cfg.sensor_offset_z_m]);
                rt.last_sensor_origin = origin;
                let cloud_mono_s = rt.start_instant.elapsed().as_secs_f64();
                rt.scene.submit_cloud_transformed(
                    origin,
                    cloud,
                    map_body,
                    map_odom,
                    now_s,
                    cloud_mono_s,
                );
            }
        }
        if rt.cfg.depth_supplement.enabled {
            if let Some(ref sub) = cam_info_sub {
                if let Ok(Some((info, _, _))) = sub.take_latest() {
                    if let Some(intr) = DepthIntrinsics::from_camera_info(&info) {
                        cached_cam_info = Some(intr);
                    }
                }
            }
            let min_depth_period_s = 1.0 / rt.cfg.depth_supplement.max_hz.clamp(1.0, 30.0);
            let due = (mono_s - last_depth_ingest_s) >= min_depth_period_s;
            let mut pending_depth: Option<DepthFrame> = None;
            if let Some(ref sub) = depth_sub {
                if let Ok(Some((img, _, drained))) = sub.take_latest() {
                    rt.counters.depth_rx += drained as u64;
                    if due {
                        pending_depth = DepthFrame::from_image(&img);
                    }
                }
            }
            if pending_depth.is_none() && due {
                if let Some(ref mut reader) = depth_shm {
                    if let Some(frame) = reader.read_latest(now_unix_ns(), 500_000_000) {
                        rt.counters.depth_rx += 1;
                        pending_depth = Some(frame);
                    }
                }
            }
            if let Some(frame) = pending_depth {
                if !(rt.requires_map_tf() && rt.pose_tf.is_none()) {
                    let intr = frame.inline_intrinsics.or(cached_cam_info);
                    let map_body = if frame.stamp_s.is_finite() && frame.stamp_s > 0.0 {
                        rt.pose_buf
                            .sample(frame.stamp_s, 0.35)
                            .map(|(t, _)| t)
                            .or_else(|| {
                                rt.pose_tf.filter(|tf| {
                                    tf.stamp_s <= 0.0 || (frame.stamp_s - tf.stamp_s).abs() <= 0.35
                                })
                            })
                    } else {
                        rt.pose_tf
                    };
                    if let (Some(intr), Some(map_body)) = (intr, map_body) {
                        let depth_mono_s = rt.start_instant.elapsed().as_secs_f64();
                        rt.scene
                            .submit_depth_frame(frame, intr, map_body, depth_mono_s);
                        last_depth_ingest_s = mono_s;
                    }
                }
            }
            rt.scene.maybe_prune_depth(mono_s);
        }
        rt.scene.poll_snapshot();

        while let Ok(Some((ds, _))) = driver_sub.take() {
            if rt.handle_driver_control_state(
                &ds,
                mono_s,
                now_s,
                &goal_status_pub,
                &seg_status_pub,
            ) {
                status_dirty = true;
            }
        }

        while let Ok(Some((ack, _))) = posture_ack_sub.take() {
            rt.handle_posture_ack(
                &ack,
                now_s,
                &posture_req_pub,
                &nav_ack_pub,
                &goal_status_pub,
                &seg_status_pub,
            );
            status_dirty = true;
        }
        rt.tick_posture(mono_s, &posture_req_pub, &nav_ack_pub);

        while let Ok(Some((ms, _))) = maps_state_sub.take() {
            if ms.active_map.present && !ms.active_map.map_id.is_empty()
                && (ms.active_map.map_id != rt.map_id
                    || ms.active_map.content_epoch != rt.map_content_epoch)
                {
                    rt.map_id = ms.active_map.map_id.clone();
                    rt.map_content_epoch = ms.active_map.content_epoch.max(1);
                    if !ms.active_map.frame_id.is_empty() {
                        rt.map_frame = ms.active_map.frame_id.clone();
                    }
                    rt.inspection_exec
                        .on_map_changed(rt.map_id.as_bytes(), rt.map_content_epoch);
                }
        }

        while let Ok(Some((flag, _))) = map_clear_sub.take() {
            if flag.data {
                rt.scene.clear();
            }
        }
        while let Ok(Some((flag, _))) = cloud_clear_sub.take() {
            if flag.data {
                rt.scene.clear();
            }
        }

        if let Ok(Some((grid, _, _))) = exec_grid_sub.take_latest() {
            rt.exec_grid = Some((grid, mono_s));
        }

        // 2. Process control commands & queries.
        while let Ok(Some((req, _))) = nav_cmd_sub.take() {
            rt.handle_nav_command(
                &req,
                now_s,
                &nav_ack_pub,
                &goal_status_pub,
                &global_path_pub,
                &seg_status_pub,
                &posture_req_pub,
            );
            status_dirty = true;
        }

        while let Ok(Some((req, _))) = plan_req_sub.take() {
            if let Some((start_pos, start_yaw)) = rt.pose {
                if rt.has_valid_static_map() {
                    rt.submit_live_map_clear(mono_s, true);
                    let _ = rt.planner.submit(PlanWorkerJob::PlanQuery {
                        request_id: req.request_id,
                        map_path: PathBuf::from(&rt.map_path),
                        identity: rt.map_identity(),
                        start: mls_pose(start_pos, start_yaw),
                        goal: mls_pose([req.goal.x, req.goal.y, req.goal.z], 0.0),
                        options: rt.cfg.octo_options,
                        no_go: rt.geofence.mls_no_go_regions(),
                        live_obstacles: rt.live_obstacle_columns_for_plan(),
                    });
                } else {
                    let pts = sample_straight_line(start_pos, [req.goal.x, req.goal.y, req.goal.z], 0.5);
                    let _ = plan_result_pub.publish(&msg::PlanResult {
                        header: now_header(&rt.map_frame),
                        request_id: req.request_id,
                        feasible: true,
                        start_valid: true,
                        reason: "open_space".to_owned(),
                        elapsed_ms: 0.1,
                        planner: "direct_3d".to_owned(),
                        start: msg::Point {
                            x: start_pos[0],
                            y: start_pos[1],
                            z: start_pos[2],
                        },
                        goal: req.goal,
                        path: pts
                            .into_iter()
                            .map(|p| msg::Point { x: p[0], y: p[1], z: p[2] })
                            .collect(),
                    });
                }
            }
        }

        while let Ok(Some((ctrl, _))) = op_ctrl_sub.take() {
            rt.counters.op_ctrl_rx += 1;
            let ack = rt.operator.handle_control(
                &ctrl,
                mono_s,
                rt.control_mode,
                rt.cfg.allow_teleop_takeover,
                rt.estop,
                rt.output_seq,
            );
            let _ = op_ack_pub.publish(&ack);
            status_dirty = true;
        }

        while let Ok(Some((sample, _))) = op_sample_sub.take() {
            rt.counters.op_sample_rx += 1;
            rt.operator.handle_sample(
                &sample,
                mono_s,
                rt.cfg.teleop_cmd_max_age_s,
                rt.estop,
            );
        }

        while let Ok(Some((req, _))) = geofence_sub.take() {
            rt.counters.geofence_rx += 1;
            let ack = rt.geofence.handle_command(&req);
            let _ = geofence_ack_pub.publish(&ack);
        }

        while let Ok(Some((req, _))) = seg_req_sub.take() {
            rt.handle_segment_request(
                &req,
                now_s,
                &seg_ack_pub,
                &seg_status_pub,
                &goal_status_pub,
                &local_path_pub,
            );
        }

        while let Ok(Some((req, _))) = insp_req_sub.take() {
            rt.handle_inspection_request(&req, now_s, &insp_ack_pub, &goal_status_pub);
        }
        while let Ok(Some((res, _))) = insp_evid_sub.take() {
            rt.inspection_exec.on_action_result(
                res.request_id.as_bytes(),
                res.persisted,
                res.evidence_id.as_bytes(),
                res.reason.as_bytes(),
                now_s,
            );
        }

        // 3. Refresh live static-map obstacle clearing, collect planner results, advance inspection.
        rt.submit_live_map_clear(mono_s, false);
        rt.drain_planner_replies(
            &goal_status_pub,
            &global_path_pub,
            &local_path_pub,
            &plan_result_pub,
        );
        rt.drain_scan_replies(&local_path_pub);
        rt.tick_inspection(
            now_s,
            &goal_status_pub,
            &global_path_pub,
            &seg_status_pub,
            &insp_event_pub,
            &insp_status_pub,
        );

        // 4. Compute safe final velocity command & publish `/nav/cmd_vel`.
        let final_cmd = rt.compute_control(
            now_s,
            &goal_status_pub,
            &global_path_pub,
            &local_path_pub,
            &seg_status_pub,
            &geofence_alert_pub,
        );
        if rt.cfg.publish_cmd_vel {
            rt.output_seq += 1;
            rt.counters.cmd_vel_tx += 1;
            cmd_vel_msg.output_seq = rt.output_seq;
            cmd_vel_msg.source_boottime_ns = now_boottime_ns();
            cmd_vel_msg.source_wall_ns = now_unix_ns();
            cmd_vel_msg.twist = twist_to_msg(final_cmd);
            if cmd_vel_pub.publish(&cmd_vel_msg).is_ok() {
                let is_zero = linear_speed(final_cmd) < 1e-4 && final_cmd.wz.abs() < 1e-4;
                rt.stop_evidence.on_cmd_published(is_zero);
            }
        }

        // 5. Publish periodic NavigationState & OperatorMotionStatus (10 Hz or immediately on control change).
        if status_dirty || last_nav_state.elapsed() >= Duration::from_millis(100) {
            let nav_state = rt.build_nav_state();
            let _ = nav_state_pub.publish(&nav_state);
            let op_status =
                rt.operator
                    .status_msg(rt.last_teleop_cmd, rt.last_final_cmd, rt.output_seq);
            let _ = op_status_pub.publish(&op_status);
            last_nav_state = Instant::now();
        }

        if let Some(ref p) = rt.cfg.status_file {
            if status_dirty || last_status.elapsed() >= status_period {
                rt.write_status_file(p);
                last_status = Instant::now();
            }
        }

        let elapsed = loop_start.elapsed();
        let overrun_ms = elapsed
            .checked_sub(tick_period)
            .map(|d| d.as_secs_f64() * 1000.0)
            .unwrap_or(0.0);
        let util = (elapsed.as_secs_f64() / tick_period.as_secs_f64().max(1e-9)).max(0.0);
        // Exclude initial 3 cold-start warmup ticks (session/allocator init before goals)
        // so boot jitter does not poison control_loop_health metrics.
        let (overrun_ms, util) = if rt.counters.ticks <= 3 {
            (0.0, 0.0)
        } else {
            (overrun_ms, util)
        };
        if rt.loop_overrun_history.len() >= 512 {
            rt.loop_overrun_history.pop_front();
            rt.loop_util_history.pop_front();
            rt.loop_history_first_seq += 1;
        }
        rt.loop_overrun_history.push_back(overrun_ms);
        rt.loop_util_history.push_back(util);
        if rt.counters.ticks > 3 {
            if let Some(period_ms) = actual_period_ms {
                if rt.loop_period_history.len() >= 512 {
                    rt.loop_period_history.pop_front();
                }
                rt.loop_period_history.push_back(period_ms);
            }
        }

        if elapsed < tick_period {
            thread::sleep(tick_period - elapsed);
        }
    }

    // Motion-safe shutdown: emit final zero command and flush status JSON.
    if rt.cfg.publish_cmd_vel {
        rt.output_seq += 1;
        rt.last_final_cmd = LtNavTwist::default();
        cmd_vel_msg.output_seq = rt.output_seq;
        cmd_vel_msg.source_boottime_ns = now_boottime_ns();
        cmd_vel_msg.source_wall_ns = now_unix_ns();
        cmd_vel_msg.twist = twist_to_msg(LtNavTwist::default());
        let _ = cmd_vel_pub.publish(&cmd_vel_msg);
    }
    if let Some(ref p) = rt.cfg.status_file {
        rt.write_status_file(p);
    }
    Ok(())
}
