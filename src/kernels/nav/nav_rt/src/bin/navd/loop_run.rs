//! Zenoh pub/sub wiring and 20 Hz navigation daemon main loop.

use super::*;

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
    let depth_needed = cfg.depth_supplement.enabled || cfg.glass_depth_enabled;
    if depth_needed && !cfg.depth_supplement.extrinsic_set {
        eprintln!(
            "lingtu_navd: depth/glass enabled without LINGTU_NAV_CAMERA_TO_BODY; using default optical extrinsics"
        );
    }
    let depth_sub = depth_needed
        .then(|| {
            session.declare_typed_subscriber::<msg::Image>(
                topics::CAMERA_DEPTH.wire_key,
                topics::CAMERA_DEPTH.qos,
            )
        })
        .transpose()?;
    let cam_info_sub = Some(session.declare_typed_subscriber::<msg::CameraInfo>(
        topics::CAMERA_INFO.wire_key,
        topics::CAMERA_INFO.qos,
    )?);
    let mut depth_shm = if depth_needed {
        let shm_name = cfg
            .depth_supplement
            .shm_name
            .as_deref()
            .unwrap_or("/lingtu_camera_depth");
        match DepthShmReader::new(shm_name) {
            Ok(reader) => Some(reader),
            Err(err) => {
                if cfg.depth_supplement.enabled {
                    eprintln!("lingtu_navd: disabled depth SHM {shm_name}: {err}");
                }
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
    let wp_req_sub = session.declare_typed_subscriber::<msg::WaypointMissionRequest>(
        topics::NAV_WAYPOINTS_REQUEST.wire_key,
        topics::NAV_WAYPOINTS_REQUEST.qos,
    )?;
    let multi_plan_req_sub = session.declare_typed_subscriber::<msg::MultiPlanRequest>(
        topics::NAV_MULTI_PLAN_REQUEST.wire_key,
        topics::NAV_MULTI_PLAN_REQUEST.qos,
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
    let sem_view_req_sub = session.declare_typed_subscriber::<msg::SemanticViewRequest>(
        topics::SEMANTIC_VIEW_REQUEST.wire_key,
        topics::SEMANTIC_VIEW_REQUEST.qos,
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
    let profile_state_sub = session.declare_typed_subscriber::<msg::MotionProfileState>(
        topics::MOTION_PROFILE_STATE.wire_key,
        topics::MOTION_PROFILE_STATE.qos,
    )?;
    let terrain_sem_sub =
        session.declare_subscriber("rt/maps/terrain_semantics", QosProfile::MapGrid)?;
    let glass_obs_sub =
        session.declare_subscriber("rt/perception/glass_observation", QosProfile::SensorStream)?;

    // Publishers
    let cmd_vel_pub = session.declare_typed_publisher::<msg::FinalVelocityCommand>(
        topics::CMD_VEL.wire_key,
        topics::CMD_VEL.qos,
    )?;
    let posture_req_pub = session.declare_typed_publisher::<msg::MotionPostureRequest>(
        topics::MOTION_POSTURE_REQUEST.wire_key,
        topics::MOTION_POSTURE_REQUEST.qos,
    )?;
    let profile_req_pub = session.declare_typed_publisher::<msg::MotionProfileRequest>(
        topics::MOTION_PROFILE_REQUEST.wire_key,
        topics::MOTION_PROFILE_REQUEST.qos,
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
    let wp_ack_pub = session.declare_typed_publisher::<msg::WaypointMissionAck>(
        topics::NAV_WAYPOINTS_ACK.wire_key,
        topics::NAV_WAYPOINTS_ACK.qos,
    )?;
    let wp_status_pub = session.declare_typed_publisher::<msg::WaypointMissionStatus>(
        topics::NAV_WAYPOINTS_STATUS.wire_key,
        topics::NAV_WAYPOINTS_STATUS.qos,
    )?;
    let multi_plan_res_pub = session.declare_typed_publisher::<msg::MultiPlanResult>(
        topics::NAV_MULTI_PLAN_RESULT.wire_key,
        topics::NAV_MULTI_PLAN_RESULT.qos,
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
    let insp_evid_req_pub = session.declare_typed_publisher::<msg::InspectionEvidenceRequest>(
        topics::INSPECTION_EVIDENCE_REQUEST.wire_key,
        topics::INSPECTION_EVIDENCE_REQUEST.qos,
    )?;
    let sem_view_res_pub = session.declare_typed_publisher::<msg::SemanticViewResult>(
        topics::SEMANTIC_VIEW_RESULT.wire_key,
        topics::SEMANTIC_VIEW_RESULT.qos,
    )?;
    let glass_planes_pub =
        session.declare_publisher("rt/nav/glass_planes", QosProfile::Default)?;
    let mut last_glass_planes_pub_rev: u64 = 0;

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

    let status_writer = rt.cfg.status_file.as_ref().map(|p| {
        rt.write_status_file(p);
        StatusFileWriter::spawn(p.clone())
    });

    let tick_period = Duration::from_secs_f64(1.0 / rt.cfg.tick_hz);
    let status_period = Duration::from_secs_f64(rt.cfg.status_s);
    let mut last_status = Instant::now();
    let mut last_nav_state = Instant::now() - Duration::from_secs(1);
    let mut last_global_path_repub = Instant::now();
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
        let actual_period_s = prev_loop_start
            .map(|prev| loop_start.saturating_duration_since(prev).as_secs_f64());
        prev_loop_start = Some(loop_start);
        let now_s = now_seconds();
        let mono_s = rt.start_instant.elapsed().as_secs_f64();
        rt.counters.ticks += 1;
        rt.has_health_pub = loc_health_sub.matched_publishers() > 0;
        let mut status_dirty = false;

        // 1. Drain latest sensor & state inputs.
        while let Ok(Some((tf, _))) = tf_sub.take() {
            if let Some(next_tf) = RigidTransform::from_tf_frames(&tf, &rt.map_frame, "odom") {
                if rt.apply_map_odom_tf(next_tf, mono_s, Some(&global_path_pub)) {
                    status_dirty = true;
                }
            }
        }

        while let Ok(Some((health, _))) = loc_health_sub.take() {
            if rt.apply_loc_health_json(&health.data, mono_s) {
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
                rt.stop_evidence.on_odometry_twist(
                    [
                        odom.twist.twist.linear.x,
                        odom.twist.twist.linear.y,
                        odom.twist.twist.linear.z,
                    ],
                    [
                        odom.twist.twist.angular.x,
                        odom.twist.twist.angular.y,
                        odom.twist.twist.angular.z,
                    ],
                    mono_s,
                );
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
                    rt.last_odom_body = Some(ob);
                    // Keep the last valid map->odom TF alive for pose composition and LiDAR
                    // obstacle ingestion even when /tf ages; staleness is checked separately
                    // by the input gate without blinding local obstacle sensing.
                    match rt.resolve_map_odom_tf(odom_stamp) {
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
                    rt.update_odom_clock(odom_stamp, mono_s);
                }
                rt.last_odom_mono_s = mono_s;
                rt.scene.ensure_initialized(pos);
            }
        }

        if let Ok(Some((cloud, _, drained))) = cloud_sub.take_latest() {
            rt.counters.cloud_rx += drained as u64;
            rt.pending_cloud = Some((cloud, 0));
        }
        if let Some((cloud, waited)) = rt.pending_cloud.take() {
            let needs_body_tf = matches!(
                cloud.header.frame_id.as_str(),
                "body" | "base_link" | "base" | "lidar_link"
            );
            let c_stamp = (cloud.header.stamp.sec as f64)
                + (cloud.header.stamp.nanosec as f64) * 1e-9;
            // Hold body-frame cloud up to 2 ticks (~20 ms) if its matching odom hasn't arrived yet.
            if needs_body_tf
                && waited < 2
                && c_stamp.is_finite()
                && c_stamp > 0.0
                && rt
                    .pose_buf
                    .latest_stamp()
                    .is_some_and(|latest| c_stamp > latest + 0.002 && (c_stamp - latest) <= 0.25)
            {
                rt.pending_cloud = Some((cloud, waited + 1));
            } else if !(rt.requires_map_tf() && rt.pose_tf.is_none()) {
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
                let map_odom = rt.resolve_map_odom_tf(c_stamp).or_else(|| {
                    (!rt.requires_map_tf()).then_some(RigidTransform {
                        tx: 0.0,
                        ty: 0.0,
                        tz: 0.0,
                        qx: 0.0,
                        qy: 0.0,
                        qz: 0.0,
                        qw: 1.0,
                        stamp_s: c_stamp,
                    })
                });
                let origin_tf = map_body.or(rt.pose_tf);
                let origin = origin_tf
                    .map(|tf| {
                        tf.transform_point([
                            rt.cfg.sensor_offset_x_m,
                            rt.cfg.sensor_offset_y_m,
                            rt.cfg.sensor_offset_z_m,
                        ])
                    })
                    .or_else(|| {
                        rt.pose.map(|(p, yaw)| {
                            let (sy, cy) = yaw.sin_cos();
                            [
                                p[0] + cy * rt.cfg.sensor_offset_x_m - sy * rt.cfg.sensor_offset_y_m,
                                p[1] + sy * rt.cfg.sensor_offset_x_m + cy * rt.cfg.sensor_offset_y_m,
                                p[2] + rt.cfg.sensor_offset_z_m,
                            ]
                        })
                    })
                    .unwrap_or([0.0, 0.0, rt.cfg.sensor_offset_z_m]);
                rt.last_sensor_origin = origin;
                let cloud_mono_s = rt.start_instant.elapsed().as_secs_f64();
                // For map-frame clouds with lagged odom, still pass `origin_tf` so ground_z
                // subtracts `support_height_m` instead of using base Z.
                let body_for_ingest = if matches!(cloud.header.frame_id.as_str(), "map" | "") {
                    origin_tf
                } else {
                    map_body
                };
                rt.scene.submit_cloud_transformed_opts(
                    origin,
                    cloud,
                    body_for_ingest,
                    map_odom,
                    now_s,
                    rt.pose_buf.latest_stamp(),
                    cloud_mono_s,
                );
            }
        }
        if let Some(ref sub) = cam_info_sub {
            if let Ok(Some((info, _, _))) = sub.take_latest() {
                if let Some(intr) = DepthIntrinsics::from_camera_info(&info) {
                    cached_cam_info = Some(intr);
                }
            }
        }
        if rt.cfg.depth_supplement.enabled || rt.cfg.glass_depth_enabled {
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
                    let depth_mono_s = rt.start_instant.elapsed().as_secs_f64();
                    let intr = frame.inline_intrinsics.or(cached_cam_info);
                    let map_body = sample_camera_body_pose(&rt, frame.stamp_s, now_s, mono_s);
                    if let (Some(intr_val), Some(map_body)) = (intr, map_body) {
                        rt.scene.submit_depth_frame_ex(
                            frame,
                            Some(intr_val),
                            Some(map_body),
                            rt.cfg.depth_supplement.enabled,
                            depth_mono_s,
                        );
                        last_depth_ingest_s = mono_s;
                    }
                }
            }
            if rt.cfg.depth_supplement.enabled {
                rt.scene.maybe_prune_depth(mono_s);
            }
        }
        let mut latest_glass_bytes: Option<Vec<u8>> = None;
        while let Some(sample) = glass_obs_sub.take() {
            latest_glass_bytes = Some(sample.as_bytes().to_vec());
        }
        if let Some(bytes) = latest_glass_bytes {
            rt.counters.glass_obs_rx += 1;
            if !(rt.requires_map_tf() && rt.pose_tf.is_none()) {
                #[derive(serde::Deserialize)]
                struct GlassStampOnly {
                    stamp_s: Option<f64>,
                }
                let stamp_s = serde_json::from_slice::<GlassStampOnly>(&bytes)
                    .ok()
                    .and_then(|v| v.stamp_s)
                    .unwrap_or(0.0);
                if let Some(map_body) = sample_camera_body_pose(&rt, stamp_s, now_s, mono_s) {
                    let g_mono_s = rt.start_instant.elapsed().as_secs_f64();
                    rt.scene
                        .submit_glass_observation(bytes, cached_cam_info, map_body, g_mono_s);
                }
            }
        }
        let mut latest_sem_bytes: Option<Vec<u8>> = None;
        while let Some(sample) = terrain_sem_sub.take() {
            latest_sem_bytes = Some(sample.as_bytes().to_vec());
        }
        if let Some(bytes) = latest_sem_bytes {
            if rt.cfg.terrain_semantics_enabled {
                if let Ok((gen, _stamp_ns, grid)) = decode_snapshot(&bytes) {
                    if gen != rt.live_terrain_gen || rt.live_terrain.is_none() {
                        rt.live_terrain_gen = gen;
                        rt.live_terrain = Some(Arc::new(grid));
                        rt.rebuild_combined_terrain();
                        rt.on_live_terrain_updated(mono_s);
                        status_dirty = true;
                    }
                }
            }
        }
        rt.scene.poll_snapshot();
        rt.check_glass_corridor_replan(mono_s);
        let glass_pub_rev = rt.scene.glass_rev();
        if glass_pub_rev != last_glass_planes_pub_rev {
            last_glass_planes_pub_rev = glass_pub_rev;
            let planes = rt.scene.glass_confirmed_planes();
            if !planes.is_empty() && glass_planes_pub.has_matching_subscribers() {
                let items: Vec<serde_json::Value> = planes
                    .iter()
                    .map(|&(p0, p1, z_min, z_max, is_door)| {
                        serde_json::json!({
                            "p0": p0,
                            "p1": p1,
                            "z_min": z_min,
                            "z_max": z_max,
                            "kind": if is_door { "door" } else { "wall" },
                        })
                    })
                    .collect();
                let payload = serde_json::json!({
                    "schema": "glass_planes_v1",
                    "planes": items,
                })
                .to_string();
                let _ = glass_planes_pub.publish_bytes(payload.as_bytes());
            }
        }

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
        while let Ok(Some((st, _))) = profile_state_sub.take() {
            if st.requirement == "restore"
                && (st.phase == "ready" || st.phase == "unsupported")
            {
                rt.stair_profile_active = false;
            }
        }
        if mono_s - rt.last_profile_pub_mono_s >= 0.20
            && profile_req_pub.matched_subscribers() > 0
        {
            let desired = if rt.control_mode == enums::NavigationControlMode::AUTONOMY {
                rt.pose
                    .zip(rt.active_goal.as_ref())
                    .and_then(|((pos, _), g)| {
                        stair_profile_requirement(pos, &g.reference_path_flat)
                            .map(|req| (g.task_id.clone(), req))
                    })
            } else {
                None
            };
            if let Some((task_id, req)) = desired {
                rt.stair_profile_active = true;
                rt.last_profile_pub_mono_s = mono_s;
                let _ = profile_req_pub.publish(&msg::MotionProfileRequest {
                    header: now_header("body"),
                    task_id,
                    requirement: req.to_owned(),
                });
            } else if rt.stair_profile_active {
                let task_id = rt
                    .active_goal
                    .as_ref()
                    .map(|g| g.task_id.clone())
                    .unwrap_or_default();
                rt.last_profile_pub_mono_s = mono_s;
                let _ = profile_req_pub.publish(&msg::MotionProfileRequest {
                    header: now_header("body"),
                    task_id,
                    requirement: "restore".to_owned(),
                });
            }
        }

        while let Ok(Some((ms, _))) = maps_state_sub.take() {
            // CONFIGURE_MODE / GOAL own map_id and map_path; passive /maps/state updates
            // only refresh epoch/frame metadata for the already-bound static AUTONOMY map.
            if ms.active_map.present
                && rt.control_mode == enums::NavigationControlMode::AUTONOMY
                && !rt.map_path.is_empty()
                && !rt.map_id.is_empty()
                && ms.active_map.map_id == rt.map_id
                && (ms.active_map.content_epoch != rt.map_content_epoch
                    || (!ms.active_map.frame_id.is_empty()
                        && ms.active_map.frame_id != rt.map_frame))
            {
                rt.map_content_epoch = ms.active_map.content_epoch.max(1);
                if !ms.active_map.frame_id.is_empty() {
                    rt.map_frame = ms.active_map.frame_id.clone();
                }
                rt.refresh_map_no_go();
                rt.inspection_exec
                    .on_map_changed(rt.map_id.as_bytes(), rt.map_content_epoch);
                rt.semantic_view_frame_epoch =
                    rt.semantic_view_frame_epoch.wrapping_add(1).max(1);
                if rt.has_valid_static_map() {
                    let _ = rt.planner.submit(PlanWorkerJob::Prewarm {
                        request_id: format!("maps_state_epoch_{}", rt.map_content_epoch),
                        map_path: PathBuf::from(&rt.map_path),
                        identity: rt.map_identity(),
                        options: rt.cfg.octo_options,
                    });
                }
            }
        }

        while let Ok(Some((flag, _))) = map_clear_sub.take() {
            if flag.data {
                rt.scene.clear();
                rt.local_esdf.invalidate();
                rt.semantic_view_frame_epoch = rt.semantic_view_frame_epoch.wrapping_add(1).max(1);
            }
        }
        while let Ok(Some((flag, _))) = cloud_clear_sub.take() {
            if flag.data {
                rt.scene.clear();
                rt.local_esdf.invalidate();
                rt.semantic_view_frame_epoch = rt.semantic_view_frame_epoch.wrapping_add(1).max(1);
            }
        }

        let grid_updated = match exec_grid_sub.take_latest() {
            Ok(Some((grid, _, _))) => rt.receive_execution_grid(grid, mono_s),
            _ => false,
        };
        match rt.check_grid_goal(mono_s, grid_updated) {
            Ok(Some(path)) => {
                rt.install_grid_goal_path(path, Some(&global_path_pub), Some(&local_path_pub));
                status_dirty = true;
            }
            Ok(None) => {}
            Err((seg_state, reason)) => {
                rt.fail_active_goal(&reason, seg_state, &goal_status_pub, &seg_status_pub);
                rt.smoother.reset();
                status_dirty = true;
            }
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
            rt.handle_plan_request(req, mono_s, &plan_result_pub);
        }

        while let Ok(Some((ctrl, _))) = op_ctrl_sub.take() {
            rt.counters.op_ctrl_rx += 1;
            let ack = rt.operator.handle_control(
                &ctrl,
                mono_s,
                rt.control_mode,
                rt.cfg.allow_teleop_takeover,
                rt.estop || rt.geofence.corrupt_on_load(),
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
                rt.estop || rt.geofence.corrupt_on_load(),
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
                &global_path_pub,
                &local_path_pub,
            );
            status_dirty = true;
        }

        while let Ok(Some((req, _))) = insp_req_sub.take() {
            rt.handle_inspection_request(
                &req,
                now_s,
                &insp_ack_pub,
                &goal_status_pub,
                &seg_status_pub,
            );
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
        while let Ok(Some((req, _))) = sem_view_req_sub.take() {
            rt.handle_semantic_view_request(&req, mono_s, &sem_view_res_pub);
        }
        while let Ok(Some((req, _))) = wp_req_sub.take() {
            rt.handle_waypoint_request(
                &req,
                now_s,
                mono_s,
                &wp_ack_pub,
                &wp_status_pub,
                &goal_status_pub,
                &global_path_pub,
                &seg_status_pub,
            );
            status_dirty = true;
        }
        while let Ok(Some((req, _))) = multi_plan_req_sub.take() {
            rt.handle_multi_plan_request(req, mono_s, &multi_plan_res_pub);
        }

        // 3. Refresh live static-map obstacle clearing, collect planner results, advance missions.
        rt.submit_live_map_clear(mono_s, false);
        rt.drain_planner_replies(
            &goal_status_pub,
            &global_path_pub,
            &local_path_pub,
            &seg_status_pub,
            &plan_result_pub,
            &multi_plan_res_pub,
        );
        rt.tick_inspection(
            now_s,
            &goal_status_pub,
            &global_path_pub,
            &seg_status_pub,
            &insp_event_pub,
            &insp_status_pub,
            &insp_evid_req_pub,
        );
        rt.tick_waypoint_mission(
            mono_s,
            &goal_status_pub,
            &global_path_pub,
            &seg_status_pub,
            &wp_status_pub,
        );

        // 4. Compute safe final velocity command & publish `/nav/cmd_vel`.
        let final_cmd = rt.compute_control(
            now_s,
            actual_period_s.unwrap_or_default(),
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
        let zero_output =
            linear_speed(rt.last_final_cmd) < 1e-4 && rt.last_final_cmd.wz.abs() < 1e-4;
        let (physical_settled, _, _) = rt.stop_evidence.physical_settled(
            zero_output,
            rt.cfg.publish_cmd_vel,
            mono_s,
            rt.cfg.driver_control_max_age_s,
            rt.cfg.odom_max_age_s,
        );
        status_dirty |= physical_settled != rt.last_physical_settled;
        rt.last_physical_settled = physical_settled;
        if status_dirty || last_nav_state.elapsed() >= Duration::from_millis(100) {
            let nav_state = rt.build_nav_state();
            let _ = nav_state_pub.publish(&nav_state);
            let op_status =
                rt.operator
                    .status_msg(rt.last_teleop_cmd, rt.last_final_cmd, rt.output_seq);
            let _ = op_status_pub.publish(&op_status);
            last_nav_state = Instant::now();
        }

        // Periodically republish active global path at 1 Hz so late/resynced UI subscribers recover it.
        if rt.active_goal.is_some()
            && !rt.last_global_path.is_empty()
            && last_global_path_repub.elapsed() >= Duration::from_secs(1)
        {
            let _ = global_path_pub.publish(&build_path_msg(&rt.last_global_path, &rt.map_frame));
            last_global_path_repub = Instant::now();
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
            if let Some(period_s) = actual_period_s {
                if rt.loop_period_history.len() >= 512 {
                    rt.loop_period_history.pop_front();
                }
                rt.loop_period_history.push_back(period_s * 1000.0);
            }
        }

        if let Some(ref writer) = status_writer {
            if status_dirty || last_status.elapsed() >= status_period {
                writer.publish(rt.build_status_json());
                last_status = Instant::now();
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
    drop(status_writer);
    if let Some(ref p) = rt.cfg.status_file {
        rt.write_status_file(p);
    }
    Ok(())
}
