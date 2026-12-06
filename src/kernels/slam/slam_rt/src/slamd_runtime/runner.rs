//! Main `slamd` event loop orchestrating sensor ingestion, SLAM ticks, mode switches, and snapshots.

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
#[allow(unused_imports)]
use super::*;

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use lingtu_zenoh_bus::generated::messages as msg;

use crate::distance::TravelDistance;
use crate::imu_frame_contract::{validate_imu_frame, ImuFrameValidation};
use crate::manual_relocalization::{
    ManualRelocalization, ManualRelocalizationCompletion, RelocalizationRequestIdentity,
};
use crate::mode_switch::{
    execute_slam_mode_command, is_slam_mode_command, SlamModeRuntimeState,
};
use crate::types::{
    RelocalizationSearch, SlamBackend, SlamConfig, SlamMode, SlamOutputs, Status,
};

// ============================================================================
// Main Daemon Loop
// ============================================================================

pub fn run_slamd(cli: &SlamdCliConfig, stop_flag: &Arc<AtomicBool>) -> Result<(), String> {
    let mut backend = create_backend(&cli.backend)?;
    let slam_config = SlamConfig {
        backend: cli.backend.clone(),
        config_path: cli.config_path.clone(),
        ..SlamConfig::default()
    };
    let status = backend.configure(&slam_config);
    if !status.ok {
        return Err(format!("SLAM configure failed: {}", status.message));
    }

    let mut odometry_only = cli.mode == "odometry";
    let mut runtime_mode = if odometry_only {
        SlamMode::Mapping
    } else {
        cli.mode.parse::<SlamMode>()?
    };
    let mut resume_after_alignment =
        !odometry_only && runtime_mode == SlamMode::Mapping && !cli.map_path.is_empty();
    let mode_status = if odometry_only {
        backend.start_odometry()
    } else if resume_after_alignment {
        backend.restore_mapping(&cli.map_path)
    } else {
        backend.set_mode(runtime_mode, &cli.map_path)
    };
    if !mode_status.ok {
        return Err(format!("SLAM mode set failed: {}", mode_status.message));
    }
    if resume_after_alignment {
        runtime_mode = SlamMode::Localization;
    }

    let mut bus = ZenohSlamBus::open(cli.domain_id)?;
    let period = Duration::from_secs_f64(1.0 / cli.tick_hz);

    let mono_origin = Instant::now();
    // Positive monotonic seconds for internal rates and tracking windows (NTP-safe).
    let mono_s = || mono_origin.elapsed().as_secs_f64() + 1.0;
    let mut last_log_at: Option<Instant> = None;
    let mut last_status_json_at: Option<Instant> = None;
    let mut last_cloud_snapshot_at: Option<Instant> = None;
    let mut last_global_snapshot_epoch = 0_u64;
    let mut last_global_snapshot_revision = 0_u64;
    let mut last_registered_snapshot_epoch = 0_u64;
    let mut last_registered_snapshot_stamp_s = -1.0_f64;
    let mut last_map_snapshot_epoch = 0_u64;
    let mut last_map_snapshot_stamp_s = -1.0_f64;
    let mut last_saved_snapshot_epoch = 0_u64;
    let mut last_saved_snapshot_revision = 0_u64;
    let mut last_global_dds_epoch = 0_u64;
    let mut last_global_dds_revision = 0_u64;
    let mut last_registered_cloud_stamp_s = -1.0_f64;
    let mut last_map_cloud_stamp_s = -1.0_f64;
    let mut last_odometry_stamp_s = -1.0_f64;
    let mut last_state_estimation_stamp_s = -1.0_f64;
    let mut last_map_observation_epoch = 0_u64;
    let mut last_map_observation_sequence = 0_u64;
    let mut observation_reference_path = String::new();
    let mut observation_reference_id = String::new();
    let mut observation_reference_epoch = 0_i64;
    let mut pending_map_snapshot: Option<PendingMapSnapshot> = None;
    let mut pending_map_load: Option<PendingMapLoad> = None;
    let mut recent_reloc_responses = RecentRelocResponses::default();
    let mut last_lidar_scan_snapshot_stamp_s = -1.0_f64;

    let status_json_period = (cli.status_json_hz > 0.0)
        .then(|| Duration::from_secs_f64(1.0 / cli.status_json_hz));
    let cloud_snapshot_period = (cli.cloud_snapshot_hz > 0.0)
        .then(|| Duration::from_secs_f64(1.0 / cli.cloud_snapshot_hz));
    let log_status_period = (cli.log_status_s > 0.0)
        .then(|| Duration::from_secs_f64(cli.log_status_s));
    let lidar_scan_snapshot_period_s = if cli.lidar_scan_snapshot_hz > 0.0 {
        1.0 / cli.lidar_scan_snapshot_hz
    } else {
        0.0
    };

    let mut imu_input_rate = RateCounter::default();
    let mut imu_frame_input = ImuFrameInputStatus::default();
    let mut lidar_input_rate = RateCounter::default();
    let mut slam_tick_rate = RateCounter::default();
    let mut processed_scan_rate = RateCounter::default();

    let repeat_track_against_map = cli.track_against_map_period_s > 0.0;
    let track_against_map_period_s = cli.track_against_map_period_s;
    let mut tracking = MapTrackingState::new(
        runtime_mode == SlamMode::Localization && !cli.map_path.is_empty(),
        cli.map_path.clone(),
        cli.track_against_map_initial_pose,
        &cli.track_against_map_seed_file,
    );

    let mut manual_relocalization = ManualRelocalization::new();
    let mut travel_distance = TravelDistance::new();
    let stop_file_path = (!cli.stop_file.is_empty()).then(|| PathBuf::from(&cli.stop_file));

    let write_manual_reply = |bus: &ZenohSlamBus,
                              cache: &mut RecentRelocResponses,
                              completion: &ManualRelocalizationCompletion,
                              outputs: &SlamOutputs,
                              mode: SlamMode,
                              track_enabled: bool,
                              track_failures: i32| {
        let pending_req = msg::RelocalizationRequest {
            request_id: completion.request.request_id.clone(),
            action: completion.request.action.clone(),
            engine: completion.request.engine.clone(),
            ..msg::RelocalizationRequest::default()
        };
        let resp = relocalization_response(
            &pending_req,
            completion.status.ok,
            &completion.status.message,
            outputs,
            mode == SlamMode::Localization,
            track_enabled,
            track_failures,
        );
        cache.record(&resp);
        bus.write_relocalization_response(&resp);
    };

    let mut next_tick = Instant::now();
    while !stop_flag.load(Ordering::Relaxed) {
        if stop_file_path.as_ref().is_some_and(|p| p.exists()) {
            break;
        }

        // 1. Drain IMU stream with strict frame contract validation.
        bus.drain_imu(|raw| {
            let validation = validate_imu_frame(Some(raw.header.frame_id.as_str()));
            if validation != ImuFrameValidation::Accepted {
                imu_frame_input.reject(validation);
                let rejected = imu_frame_input.rejected_frames();
                if rejected == 1 || rejected % 100 == 0 {
                    eprintln!(
                        "feedImu rejected: {} frame_id={} rejected={rejected}",
                        imu_frame_input.last_rejection_reason, raw.header.frame_id
                    );
                }
                return;
            }
            imu_frame_input.accept();
            imu_input_rate.mark(mono_s());
            let sample = to_imu_sample(&raw);
            let s = backend.feed_imu(&sample);
            if !s.ok {
                eprintln!("feedImu: {}", s.message);
            }
        });

        // 2. Drain LiDAR stream (latest frame only).
        bus.drain_lidar(|raw| {
            lidar_input_rate.mark(mono_s());
            let frame = to_lidar_frame(&raw);
            if !cli.cloud_snapshot_dir.is_empty() && lidar_scan_snapshot_period_s > 0.0 {
                let first_snapshot = last_lidar_scan_snapshot_stamp_s < 0.0;
                let new_frame = (frame.stamp_s - last_lidar_scan_snapshot_stamp_s).abs() > 1.0e-6;
                let frame_dt_s = if first_snapshot {
                    lidar_scan_snapshot_period_s
                } else {
                    frame.stamp_s - last_lidar_scan_snapshot_stamp_s
                };
                if new_frame
                    && (first_snapshot || frame_dt_s >= lidar_scan_snapshot_period_s * 0.9)
                {
                    last_lidar_scan_snapshot_stamp_s = frame.stamp_s;
                    let snap_path = Path::new(&cli.cloud_snapshot_dir).join("lidar_scan.bin");
                    write_cloud_snapshot_atomic(
                        &snap_path,
                        frame.stamp_s,
                        &frame.frame_id,
                        &frame.points,
                    );
                }
            }
            let s = backend.feed_lidar(&frame);
            if !s.ok {
                eprintln!("feedLidar: {}", s.message);
            }
        });

        // 3. Drain odom prior.
        bus.drain_odom_prior(|raw| {
            let sample = to_odom_sample(&raw);
            let s = backend.feed_visual_odom(&sample);
            if !s.ok {
                eprintln!("feedOdomPrior: {}", s.message);
            }
        });

        // 4. Drain typed SlamMapSnapshotRequest (/slam/map_command).
        bus.drain_map_snapshot_requests(|request| {
            let runtime_session = product_session_id();
            let reject = |bus: &ZenohSlamBus, backend: &dyn SlamBackend, reason: &str| {
                let out = backend.outputs();
                let ack = snapshot_ack(&request, false, reason, &out);
                bus.write_map_snapshot_ack(&ack);
            };
            if request.output_path.is_empty() {
                reject(&bus, backend.as_ref(), "missing_output_path");
                return;
            }
            if runtime_mode != SlamMode::Mapping || odometry_only {
                reject(&bus, backend.as_ref(), "mapping_mode_required");
                return;
            }
            if !runtime_session.is_empty()
                && !request.product_session_id.is_empty()
                && request.product_session_id != runtime_session
            {
                reject(&bus, backend.as_ref(), "product_session_mismatch");
                return;
            }
            if !request.save_patches {
                reject(&bus, backend.as_ref(), "save_without_patches_unsupported");
                return;
            }
            if pending_map_snapshot.is_some() {
                reject(&bus, backend.as_ref(), "map_snapshot_in_progress");
                return;
            }
            let cmd_st = backend.start_save_map_async(&request.output_path);
            if !cmd_st.ok {
                reject(&bus, backend.as_ref(), &cmd_st.message);
                return;
            }
            if backend.save_map_async_in_flight() {
                let captured = backend.outputs();
                pending_map_snapshot = Some(PendingMapSnapshot {
                    request_id: request.request_id,
                    map_id: request.map_id,
                    product_session_id: request.product_session_id,
                    output_path: request.output_path,
                    source_epoch: captured.source_epoch,
                    observation_sequence: captured.observation_sequence,
                    stamp_s: captured.stamp_s,
                    state: captured.state,
                    reason: captured.reason,
                });
                return;
            }
            let out = backend.outputs();
            if cmd_st.ok && bus.has_saved_map_subscribers() {
                if let Some(cloud) = out.saved_map_cloud_map.as_ref() {
                    bus.write_saved_map(&to_dds_cloud(cloud));
                }
            }
            let ack = snapshot_ack(&request, cmd_st.ok, &cmd_st.message, &out);
            bus.write_map_snapshot_ack(&ack);
        });

        // 5. Drain typed RelocalizationRequest (/slam/relocalization/request).
        bus.drain_relocalization_requests(|request| {
            let action = normalized_relocalization_action(&request.action);
            if action == "query_status" {
                let out = backend.outputs();
                let resp = relocalization_response(
                    &request,
                    true,
                    "status",
                    &out,
                    runtime_mode == SlamMode::Localization,
                    tracking.enabled,
                    tracking.failures,
                );
                bus.write_relocalization_response(&resp);
                return;
            }
            if pending_map_load
                .as_ref()
                .is_some_and(|pending| pending.owns(&request.request_id))
                || manual_relocalization.owns(&request.request_id)
            {
                return;
            }
            if let Some(cached) = recent_reloc_responses.get(&request.request_id) {
                bus.write_relocalization_response(cached);
                return;
            }
            if pending_map_load.is_some() || backend.load_map_async_in_flight() {
                let out = backend.outputs();
                let resp = relocalization_response(
                    &request,
                    false,
                    "map_load_in_progress",
                    &out,
                    runtime_mode == SlamMode::Localization,
                    tracking.enabled,
                    tracking.failures,
                );
                recent_reloc_responses.record(&resp);
                bus.write_relocalization_response(&resp);
                return;
            }
            if is_slam_mode_command(&action) {
                if action == "start_localization" || action == "restore_mapping" {
                    if pending_map_snapshot.is_some() || backend.save_map_async_in_flight() {
                        let out = backend.outputs();
                        let resp = relocalization_response(
                            &request,
                            false,
                            "map_snapshot_in_progress",
                            &out,
                            runtime_mode == SlamMode::Localization,
                            tracking.enabled,
                            tracking.failures,
                        );
                        recent_reloc_responses.record(&resp);
                        bus.write_relocalization_response(&resp);
                        return;
                    }
                    if request.map_path.is_empty() {
                        let out = backend.outputs();
                        let resp = relocalization_response(
                            &request,
                            false,
                            "missing_map_path",
                            &out,
                            runtime_mode == SlamMode::Localization,
                            tracking.enabled,
                            tracking.failures,
                        );
                        recent_reloc_responses.record(&resp);
                        bus.write_relocalization_response(&resp);
                        return;
                    }
                    if manual_relocalization.pending() || backend.relocalize_async_in_flight() {
                        let cancelled = manual_relocalization.cancel(backend.as_mut());
                        let out = backend.outputs();
                        if let Some(c) = cancelled.as_ref() {
                            write_manual_reply(
                                &bus,
                                &mut recent_reloc_responses,
                                c,
                                &out,
                                runtime_mode,
                                tracking.enabled,
                                tracking.failures,
                            );
                        }
                    }
                    let load_st = backend.start_load_map_async(&request.map_path);
                    if !load_st.ok {
                        let out = backend.outputs();
                        let resp = relocalization_response(
                            &request,
                            false,
                            &load_st.message,
                            &out,
                            runtime_mode == SlamMode::Localization,
                            tracking.enabled,
                            tracking.failures,
                        );
                        recent_reloc_responses.record(&resp);
                        bus.write_relocalization_response(&resp);
                        return;
                    }
                    if backend.load_map_async_in_flight() {
                        pending_map_load = Some(PendingMapLoad { request, action });
                        return;
                    }
                    let mode_st = if action == "restore_mapping" {
                        backend.restore_mapping_loaded(&request.map_path)
                    } else {
                        backend.set_mode(SlamMode::Localization, "")
                    };
                    if mode_st.ok {
                        runtime_mode = SlamMode::Localization;
                        resume_after_alignment = action == "restore_mapping";
                        odometry_only = false;
                        tracking.reset_for_mode(
                            true,
                            &request.map_path,
                            request
                                .has_initial_pose
                                .then(|| pose_from_dds(&request.initial_pose)),
                            &cli.track_against_map_seed_file,
                        );
                    }
                    let out = backend.outputs();
                    let resp = relocalization_response(
                        &request,
                        mode_st.ok,
                        &mode_st.message,
                        &out,
                        runtime_mode == SlamMode::Localization,
                        tracking.enabled,
                        tracking.failures,
                    );
                    recent_reloc_responses.record(&resp);
                    bus.write_relocalization_response(&resp);
                    return;
                }
                let mut mode_state = SlamModeRuntimeState {
                    runtime_mode,
                    resume_after_alignment,
                    odometry_only,
                };
                let mode_result = execute_slam_mode_command(
                    backend.as_mut(),
                    &mut manual_relocalization,
                    &mut mode_state,
                    &action,
                    &request.map_path,
                    pending_map_snapshot.is_some(),
                    !tracking.path.is_empty(),
                );
                runtime_mode = mode_state.runtime_mode;
                resume_after_alignment = mode_state.resume_after_alignment;
                odometry_only = mode_state.odometry_only;
                if mode_result.reset_map_tracking {
                    let target_path =
                        if action == "start_localization" || action == "restore_mapping" {
                            request.map_path.as_str()
                        } else {
                            ""
                        };
                    tracking.reset_for_mode(
                        runtime_mode == SlamMode::Localization,
                        target_path,
                        request
                            .has_initial_pose
                            .then(|| pose_from_dds(&request.initial_pose)),
                        &cli.track_against_map_seed_file,
                    );
                }
                let out = backend.outputs();
                if let Some(cancelled) = mode_result.cancelled_relocalization.as_ref() {
                    write_manual_reply(
                        &bus,
                        &mut recent_reloc_responses,
                        cancelled,
                        &out,
                        runtime_mode,
                        tracking.enabled,
                        tracking.failures,
                    );
                }
                let resp = relocalization_response(
                    &request,
                    mode_result.status.ok,
                    &mode_result.status.message,
                    &out,
                    runtime_mode == SlamMode::Localization,
                    tracking.enabled,
                    tracking.failures,
                );
                recent_reloc_responses.record(&resp);
                bus.write_relocalization_response(&resp);
                return;
            }
            // Let explicit user relocalization/map requests preempt an idle background
            // track_against_map worker (e.g. a 30s global BBS3D search) instead of
            // rejecting the operator click with async_relocalization_in_progress.
            if !manual_relocalization.pending()
                && backend.relocalize_async_in_flight()
                && matches!(
                    action.as_str(),
                    "seeded_relocalize" | "global_relocalize" | "track_against_map" | "load_map"
                )
            {
                backend.cancel_relocalize_async();
            }
            if manual_relocalization.pending() || backend.relocalize_async_in_flight() {
                let out = backend.outputs();
                let resp = relocalization_response(
                    &request,
                    false,
                    "async_relocalization_in_progress",
                    &out,
                    runtime_mode == SlamMode::Localization,
                    tracking.enabled,
                    tracking.failures,
                );
                recent_reloc_responses.record(&resp);
                bus.write_relocalization_response(&resp);
                return;
            }
            if action == "track_against_map" {
                if runtime_mode != SlamMode::Localization {
                    let out = backend.outputs();
                    let resp = relocalization_response(
                        &request,
                        false,
                        "localization_mode_required",
                        &out,
                        false,
                        false,
                        0,
                    );
                    recent_reloc_responses.record(&resp);
                    bus.write_relocalization_response(&resp);
                    return;
                }
                if !request.map_path.is_empty() {
                    let load_st = backend.start_load_map_async(&request.map_path);
                    if !load_st.ok {
                        let out = backend.outputs();
                        let resp = relocalization_response(
                            &request,
                            false,
                            &load_st.message,
                            &out,
                            false,
                            false,
                            0,
                        );
                        recent_reloc_responses.record(&resp);
                        bus.write_relocalization_response(&resp);
                        return;
                    }
                    if backend.load_map_async_in_flight() {
                        pending_map_load = Some(PendingMapLoad { request, action });
                        return;
                    }
                }
                tracking.reset_for_track_request(
                    &request.map_path,
                    request
                        .has_initial_pose
                        .then(|| pose_from_dds(&request.initial_pose)),
                    &cli.track_against_map_seed_file,
                );
                let out = backend.outputs();
                let resp = relocalization_response(
                    &request,
                    true,
                    "track_against_map_started",
                    &out,
                    true,
                    true,
                    tracking.failures,
                );
                recent_reloc_responses.record(&resp);
                bus.write_relocalization_response(&resp);
                return;
            }
            if action != "load_map"
                && action != "seeded_relocalize"
                && action != "global_relocalize"
            {
                let out = backend.outputs();
                let resp = relocalization_response(
                    &request,
                    false,
                    "unsupported_relocalization_action",
                    &out,
                    false,
                    false,
                    0,
                );
                recent_reloc_responses.record(&resp);
                bus.write_relocalization_response(&resp);
                return;
            }
            if action == "load_map" && request.map_path.is_empty() {
                let out = backend.outputs();
                let resp = relocalization_response(
                    &request,
                    false,
                    "missing_map_path",
                    &out,
                    false,
                    false,
                    0,
                );
                recent_reloc_responses.record(&resp);
                bus.write_relocalization_response(&resp);
                return;
            }
            if (action == "seeded_relocalize" || action == "global_relocalize")
                && runtime_mode != SlamMode::Localization
            {
                let out = backend.outputs();
                let resp = relocalization_response(
                    &request,
                    false,
                    "localization_mode_required",
                    &out,
                    false,
                    false,
                    0,
                );
                recent_reloc_responses.record(&resp);
                bus.write_relocalization_response(&resp);
                return;
            }
            if action == "seeded_relocalize" && !request.has_initial_pose {
                let out = backend.outputs();
                let resp = relocalization_response(
                    &request,
                    false,
                    "missing_initial_pose",
                    &out,
                    false,
                    false,
                    0,
                );
                recent_reloc_responses.record(&resp);
                bus.write_relocalization_response(&resp);
                return;
            }

            let command_status: Status = if action == "load_map" {
                let st = backend.start_load_map_async(&request.map_path);
                if st.ok && backend.load_map_async_in_flight() {
                    pending_map_load = Some(PendingMapLoad { request, action });
                    return;
                }
                if st.ok {
                    tracking.set_loaded_map(&request.map_path, &cli.track_against_map_seed_file);
                }
                st
            } else {
                if !request.map_path.is_empty() {
                    let load_st = backend.start_load_map_async(&request.map_path);
                    if !load_st.ok {
                        let out = backend.outputs();
                        let resp = relocalization_response(
                            &request,
                            false,
                            &load_st.message,
                            &out,
                            false,
                            false,
                            0,
                        );
                        recent_reloc_responses.record(&resp);
                        bus.write_relocalization_response(&resp);
                        return;
                    }
                    if backend.load_map_async_in_flight() {
                        pending_map_load = Some(PendingMapLoad { request, action });
                        return;
                    }
                    tracking.set_loaded_map(&request.map_path, &cli.track_against_map_seed_file);
                }
                let guess = if action == "global_relocalize" {
                    None
                } else {
                    Some(pose_from_dds(&request.initial_pose))
                };
                let search = if action == "global_relocalize" {
                    RelocalizationSearch::Global
                } else {
                    RelocalizationSearch::Automatic
                };
                let st = manual_relocalization.start(
                    backend.as_mut(),
                    RelocalizationRequestIdentity {
                        request_id: request.request_id.clone(),
                        action: action.clone(),
                        engine: request.engine.clone(),
                    },
                    guess.as_ref(),
                    search,
                );
                if st.ok {
                    return;
                }
                st
            };

            let out = backend.outputs();
            let resp = relocalization_response(
                &request,
                command_status.ok,
                &command_status.message,
                &out,
                runtime_mode == SlamMode::Localization,
                tracking.enabled,
                tracking.failures,
            );
            recent_reloc_responses.record(&resp);
            bus.write_relocalization_response(&resp);
        });

        // 6. Tick backend and poll async completions.
        let tick_st = backend.tick();
        if !tick_st.ok {
            eprintln!("tick: {}", tick_st.message);
        }

        if pending_map_load.is_some() {
            if let Some(load_st) = backend.poll_load_map_async() {
                if let Some(pending) = pending_map_load.take() {
                    let req = pending.request;
                    let action = pending.action;
                    if !load_st.ok {
                        let out = backend.outputs();
                        let resp = relocalization_response(
                            &req,
                            false,
                            &load_st.message,
                            &out,
                            runtime_mode == SlamMode::Localization,
                            tracking.enabled,
                            tracking.failures,
                        );
                        recent_reloc_responses.record(&resp);
                        bus.write_relocalization_response(&resp);
                    } else if action == "start_localization" || action == "restore_mapping" {
                        let mode_st = if action == "restore_mapping" {
                            backend.restore_mapping_loaded(&req.map_path)
                        } else {
                            backend.set_mode(SlamMode::Localization, "")
                        };
                        if mode_st.ok {
                            runtime_mode = SlamMode::Localization;
                            resume_after_alignment = action == "restore_mapping";
                            odometry_only = false;
                            tracking.reset_for_mode(
                                true,
                                &req.map_path,
                                req.has_initial_pose
                                    .then(|| pose_from_dds(&req.initial_pose)),
                                &cli.track_against_map_seed_file,
                            );
                        }
                        let out = backend.outputs();
                        let resp = relocalization_response(
                            &req,
                            mode_st.ok,
                            &mode_st.message,
                            &out,
                            runtime_mode == SlamMode::Localization,
                            tracking.enabled,
                            tracking.failures,
                        );
                        recent_reloc_responses.record(&resp);
                        bus.write_relocalization_response(&resp);
                    } else if action == "load_map" {
                        tracking.set_loaded_map(&req.map_path, &cli.track_against_map_seed_file);
                        let out = backend.outputs();
                        let resp = relocalization_response(
                            &req,
                            true,
                            &load_st.message,
                            &out,
                            runtime_mode == SlamMode::Localization,
                            tracking.enabled,
                            tracking.failures,
                        );
                        recent_reloc_responses.record(&resp);
                        bus.write_relocalization_response(&resp);
                    } else if action == "track_against_map" {
                        tracking.reset_for_track_request(
                            &req.map_path,
                            req.has_initial_pose
                                .then(|| pose_from_dds(&req.initial_pose)),
                            &cli.track_against_map_seed_file,
                        );
                        let out = backend.outputs();
                        let resp = relocalization_response(
                            &req,
                            true,
                            "track_against_map_started",
                            &out,
                            true,
                            true,
                            tracking.failures,
                        );
                        recent_reloc_responses.record(&resp);
                        bus.write_relocalization_response(&resp);
                    } else {
                        tracking.set_loaded_map(&req.map_path, &cli.track_against_map_seed_file);
                        let guess = if action == "global_relocalize" {
                            None
                        } else {
                            Some(pose_from_dds(&req.initial_pose))
                        };
                        let search = if action == "global_relocalize" {
                            RelocalizationSearch::Global
                        } else {
                            RelocalizationSearch::Automatic
                        };
                        let st = manual_relocalization.start(
                            backend.as_mut(),
                            RelocalizationRequestIdentity {
                                request_id: req.request_id.clone(),
                                action: action.clone(),
                                engine: req.engine.clone(),
                            },
                            guess.as_ref(),
                            search,
                        );
                        if !st.ok {
                            let out = backend.outputs();
                            let resp = relocalization_response(
                                &req,
                                false,
                                &st.message,
                                &out,
                                runtime_mode == SlamMode::Localization,
                                tracking.enabled,
                                tracking.failures,
                            );
                            recent_reloc_responses.record(&resp);
                            bus.write_relocalization_response(&resp);
                        }
                    }
                }
            }
        }

        if pending_map_snapshot.is_some() {
            if let Some(completed) = backend.poll_save_map_async() {
                if let Some(pending) = pending_map_snapshot.take() {
                    let out = backend.outputs();
                    if completed.ok && bus.has_saved_map_subscribers() {
                        if let Some(cloud) = out.saved_map_cloud_map.as_ref() {
                            bus.write_saved_map(&to_dds_cloud(cloud));
                        }
                    }
                    let ack =
                        finish_pending_snapshot(pending, completed.ok, &completed.message, &out);
                    bus.write_map_snapshot_ack(&ack);
                }
            }
        }

        slam_tick_rate.mark(mono_s());
        let mut out = backend.outputs();

        if let Some(completed) = manual_relocalization.poll(backend.as_mut()) {
            out = backend.outputs();
            if completed.status.ok {
                tracking.enabled = repeat_track_against_map;
                tracking.failures = 0;
                tracking.successes += 1;
                tracking.last_success_s = mono_s();
                tracking.last_attempt_s = tracking.last_success_s;
                tracking.last_scan_s = -1.0;
                tracking.seed = None;
                tracking.seed_explicit = false;
                if !tracking.path.is_empty() {
                    save_track_seed(
                        &cli.track_against_map_seed_file,
                        &tracking.path,
                        out.relocalization_map_body,
                    );
                }
            }
            write_manual_reply(
                &bus,
                &mut recent_reloc_responses,
                &completed,
                &out,
                runtime_mode,
                tracking.enabled,
                tracking.failures,
            );
        }

        // 7. Periodic / startup track-against-map scheduler.
        if tracking.enabled && !manual_relocalization.pending() && pending_map_load.is_none() {
            let t = mono_s();
            if let Some(completed) = backend.poll_relocalize_async() {
                if completed.ok {
                    tracking.seed = None;
                    tracking.seed_explicit = false;
                    tracking.failures = 0;
                    tracking.successes += 1;
                    tracking.last_success_s = t;
                    if !repeat_track_against_map {
                        tracking.enabled = false;
                    }
                } else if is_track_against_map_input_wait(&completed.message) {
                    tracking.waits += 1;
                    eprintln!("track_against_map waiting: {}", completed.message);
                } else {
                    tracking.failures += 1;
                    tracking.rejections += 1;
                    eprintln!("track_against_map: {}", completed.message);
                    if should_discard_track_seed(
                        tracking.seed_explicit,
                        tracking.successes,
                        tracking.failures,
                    ) {
                        if tracking.seed.take().is_some() {
                            eprintln!(
                                "track_against_map degraded after repeated localization failures; discarded saved seed"
                            );
                        }
                    } else if tracking.failures > TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
                        && tracking.failures % 10 == 0
                    {
                        eprintln!(
                            "track_against_map still degraded after {} consecutive failures; retrying",
                            tracking.failures
                        );
                    }
                }
                out = backend.outputs();
                if completed.ok && !tracking.path.is_empty() {
                    save_track_seed(
                        &cli.track_against_map_seed_file,
                        &tracking.path,
                        out.relocalization_map_body,
                    );
                }
            }
            if tracking.attempt_due(t, track_against_map_period_s) {
                tracking.last_attempt_s = t;
                if backend.relocalize_async_in_flight() {
                    tracking.waits += 1;
                    eprintln!("track_against_map waiting: async_relocalization_in_progress");
                } else if out.observation_sequence == 0 {
                    tracking.waits += 1;
                    eprintln!("track_against_map waiting: registered_cloud_unavailable");
                } else if (out.stamp_s - tracking.last_scan_s).abs() <= 1.0e-6 {
                    tracking.waits += 1;
                    eprintln!("track_against_map waiting: registered_cloud_stale");
                } else if let Some(search) = map_tracking_search(
                    &out,
                    tracking.seed.is_some(),
                    tracking.seed_explicit,
                    tracking.failures,
                ) {
                    tracking.last_scan_s = out.stamp_s;
                    tracking.attempts += 1;
                    let recovery_seed = if tracking.seed.is_none()
                        && search == RelocalizationSearch::Automatic
                    {
                        stationary_recovery_seed(&out, tracking.failures)
                    } else {
                        None
                    };
                    let effective_seed = tracking.seed.or(recovery_seed);
                    let start_st =
                        backend.start_relocalize_async(effective_seed.as_ref(), search);
                    if !start_st.ok && is_track_against_map_input_wait(&start_st.message) {
                        tracking.waits += 1;
                        eprintln!("track_against_map waiting: {}", start_st.message);
                    } else if !start_st.ok {
                        tracking.failures += 1;
                        tracking.rejections += 1;
                        eprintln!("track_against_map: {}", start_st.message);
                        if should_discard_track_seed(
                            tracking.seed_explicit,
                            tracking.successes,
                            tracking.failures,
                        ) {
                            tracking.seed = None;
                        }
                    } else if recovery_seed.is_some() {
                        eprintln!(
                            "track_against_map stationary recovery start failures={} scan_sequence={} stamp={:.6}",
                            tracking.failures, out.observation_sequence, out.stamp_s
                        );
                    } else {
                        eprintln!(
                            "track_against_map async start scan_sequence={} stamp={:.6}",
                            out.observation_sequence, out.stamp_s
                        );
                    }
                } else {
                    tracking.last_scan_s = out.stamp_s;
                    tracking.waits += 1;
                    eprintln!("track_against_map waiting: initial_pose_required");
                }
            }
        }

        travel_distance.update(&out);

        if resume_after_alignment
            && matches!(out.relocalization_state.as_str(), "completed" | "localized")
            && out.map_odom_tf.is_some()
        {
            let resumed = backend.set_mode(SlamMode::Mapping, "");
            if resumed.ok {
                let _ = backend.pause_mapping(false);
                runtime_mode = SlamMode::Mapping;
                resume_after_alignment = false;
                tracking.enabled = false;
                out = backend.outputs();
            }
        }

        // 8. Map geometry snapshot / applied handshake.
        bus.drain_geometry_applied(|ack| {
            backend.acknowledge_map_geometry(
                ack.reset_epoch,
                ack.graph_revision,
                ack.success,
                &ack.message,
            );
        });
        if let Some(geometry) = backend.map_geometry_snapshot() {
            bus.write_geometry_snapshot(&geometry);
        }

        // 9. Publish outputs over Zenoh.
        let tracking_status_t = mono_s();
        let tracking_status = tracking.status(
            tracking_status_t,
            track_against_map_period_s,
            backend.relocalize_async_in_flight(),
        );
        let health = projected_health(&out, &tracking_status);

        if let Some(tf) = out.map_odom_tf.as_ref() {
            bus.write_tf(&to_dds_tf_message(tf, out.stamp_s));
        }
        if let Some(odom_pose) = out.odometry_odom_body.as_ref() {
            if (out.stamp_s - last_odometry_stamp_s).abs() > 1.0e-6 {
                if let Some(odom_msg) = to_dds_odom(
                    odom_pose,
                    out.stamp_s,
                    out.odometry_twist_body,
                    "odom",
                    "body",
                ) {
                    last_odometry_stamp_s = out.stamp_s;
                    bus.write_odom(&odom_msg);
                }
            }
        }
        if let Some(scan_state) = out.state_estimation_at_scan.as_ref() {
            let scan_stamp = if out.scan_end_s > 0.0 && out.scan_end_s.is_finite() {
                out.scan_end_s
            } else {
                out.stamp_s
            };
            if (scan_stamp - last_state_estimation_stamp_s).abs() > 1.0e-6 {
                if let Some(state_msg) = to_dds_odom(
                    scan_state,
                    scan_stamp,
                    out.odometry_twist_body,
                    "odom",
                    "body",
                ) {
                    last_state_estimation_stamp_s = scan_stamp;
                    bus.write_state(&state_msg);
                }
            }
        }

        let mut packed_registered_cloud: Option<msg::PointCloud2> = None;
        if let Some(reg_cloud) = out.registered_cloud_body.as_ref() {
            if (reg_cloud.stamp_s - last_registered_cloud_stamp_s).abs() > 1.0e-6 {
                last_registered_cloud_stamp_s = reg_cloud.stamp_s;
                let packed = to_dds_cloud(reg_cloud);
                bus.write_registered(&packed);
                packed_registered_cloud = Some(packed);
            }
        }

        let observation_is_new = out.source_epoch > last_map_observation_epoch
            || (out.source_epoch == last_map_observation_epoch
                && out.observation_sequence > last_map_observation_sequence);
        if out.source_epoch > 0 && out.observation_sequence > 0 && observation_is_new {
            if let Some(mut observation) = to_dds_map_observation(
                &out,
                &cli.body_sensor,
                runtime_mode,
                &health,
                packed_registered_cloud,
            ) {
                if tracking.path != observation_reference_path {
                    observation_reference_path = tracking.path.clone();
                    let (ref_id, ref_epoch) = read_reference_map_epoch(&tracking.path);
                    observation_reference_id = ref_id;
                    observation_reference_epoch = ref_epoch;
                }
                if observation.pose_state != "MAPPING" {
                    observation.reference_map_id = observation_reference_id.clone();
                    observation.reference_map_content_epoch = observation_reference_epoch;
                }
                bus.write_map_observation(&observation);
                last_map_observation_epoch = out.source_epoch;
                last_map_observation_sequence = out.observation_sequence;
            }
        }

        if let Some(map_cloud) = out.map_cloud_map.as_ref() {
            if (map_cloud.stamp_s - last_map_cloud_stamp_s).abs() > 1.0e-6 {
                last_map_cloud_stamp_s = map_cloud.stamp_s;
                if bus.has_map_subscribers() {
                    bus.write_map(&to_dds_cloud(map_cloud));
                }
                processed_scan_rate.mark(mono_s());
            }
        }

        if let Some(global_cloud) = out.global_map_cloud.as_ref() {
            if last_global_dds_epoch != out.source_epoch
                || last_global_dds_revision != out.global_map_revision
            {
                if bus.has_global_map_subscribers() {
                    bus.write_global_map(&to_dds_cloud(global_cloud));
                }
                last_global_dds_epoch = out.source_epoch;
                last_global_dds_revision = out.global_map_revision;
            }
        }

        // 10. Optional binary cloud snapshots.
        if let Some(snap_period) = cloud_snapshot_period {
            if !cli.cloud_snapshot_dir.is_empty()
                && interval_due(&mut last_cloud_snapshot_at, Instant::now(), snap_period)
            {
                let base = Path::new(&cli.cloud_snapshot_dir);
                if let Some(c) = out.registered_cloud_body.as_ref() {
                    if (last_registered_snapshot_epoch != out.source_epoch
                        || last_registered_snapshot_stamp_s != c.stamp_s)
                        && write_cloud_snapshot_atomic(
                            &base.join("registered_cloud.bin"),
                            c.stamp_s,
                            &c.frame_id,
                            &c.points,
                        )
                    {
                        last_registered_snapshot_epoch = out.source_epoch;
                        last_registered_snapshot_stamp_s = c.stamp_s;
                    }
                }
                if let Some(c) = out.map_cloud_map.as_ref() {
                    if (last_map_snapshot_epoch != out.source_epoch
                        || last_map_snapshot_stamp_s != c.stamp_s)
                        && write_cloud_snapshot_atomic(
                            &base.join("map_cloud.bin"),
                            c.stamp_s,
                            &c.frame_id,
                            &c.points,
                        )
                    {
                        last_map_snapshot_epoch = out.source_epoch;
                        last_map_snapshot_stamp_s = c.stamp_s;
                    }
                }
                if let Some(c) = out.saved_map_cloud_map.as_ref() {
                    if (last_saved_snapshot_epoch != out.source_epoch
                        || last_saved_snapshot_revision != out.saved_map_revision)
                        && write_cloud_snapshot_atomic(
                            &base.join("saved_map_cloud.bin"),
                            c.stamp_s,
                            &c.frame_id,
                            &c.points,
                        )
                    {
                        last_saved_snapshot_epoch = out.source_epoch;
                        last_saved_snapshot_revision = out.saved_map_revision;
                    }
                }
                if let Some(c) = out.global_map_cloud.as_ref() {
                    if last_global_snapshot_epoch != out.source_epoch
                        || last_global_snapshot_revision != out.global_map_revision
                    {
                        let meta_json = global_mapping_json(&out);
                        if write_cloud_snapshot_atomic(
                            &base.join("global_map_cloud.bin"),
                            c.stamp_s,
                            &c.frame_id,
                            &c.points,
                        ) && write_bytes_atomic(
                            &base.join("global_map_cloud.meta.json"),
                            meta_json.as_bytes(),
                            "global_map_metadata",
                        ) {
                            last_global_snapshot_epoch = out.source_epoch;
                            last_global_snapshot_revision = out.global_map_revision;
                        }
                    }
                }
            }
        }

        // 11. Quality, health, atomic slam.status.json, and periodic diagnostics log.
        let mode_label = if odometry_only {
            "odometry"
        } else {
            runtime_mode.as_str()
        };
        out.mode = mode_label.to_owned();
        bus.write_quality(projected_localization_quality(&out, &health) as f32);
        bus.write_health(health_json(&out, &tracking_status, &imu_frame_input));

        if let Some(status_period) = status_json_period {
            if !cli.status_json_path.is_empty()
                && interval_due(&mut last_status_json_at, Instant::now(), status_period)
            {
                let rates = RuntimeRates {
                    status_target_hz: cli.status_json_hz,
                    imu_input_hz: imu_input_rate.hz(),
                    lidar_input_hz: lidar_input_rate.hz(),
                    slam_tick_hz: slam_tick_rate.hz(),
                    processed_scan_hz: processed_scan_rate.hz(),
                };
                let snapshot = status_snapshot_json(
                    &out,
                    &slam_config.backend,
                    mode_label,
                    &rates,
                    &tracking_status,
                    &imu_frame_input,
                    &cli.body_sensor,
                    &travel_distance,
                );
                let _ = write_text_atomic(&cli.status_json_path, &snapshot);
            }
        }

        if let Some(log_period) = log_status_period {
            if interval_due(&mut last_log_at, Instant::now(), log_period) {
                let reg_pts = out
                    .registered_cloud_body
                    .as_ref()
                    .map_or(0, |c| c.points.len());
                let map_pts = out.map_cloud_map.as_ref().map_or(0, |c| c.points.len());
                let pose = out.odometry_odom_body.unwrap_or_default();
                eprintln!(
                    "slam_status state={} reason={} quality={:.3} lidar_hz={:.1} imu_hz={:.1} \
imu_buffer={} lidar_buffer={} \
imu_batch={} drops_lidar={} drops_imu={} registered_points={} map_points={} odom={} \
odom_prior={} prior_age={:.3} prior_error_xy={:.3} prior_map_points={} \
x={:.3} y={:.3} z={:.3} stamp={:.3}",
                    out.state.as_str(),
                    out.reason,
                    out.localization_quality,
                    lidar_input_rate.hz(),
                    imu_input_rate.hz(),
                    out.imu_buffer,
                    out.lidar_buffer,
                    out.imu_batch,
                    out.dropped_lidar_frames,
                    out.dropped_imu_frames,
                    reg_pts,
                    map_pts,
                    i32::from(out.odometry_odom_body.is_some()),
                    i32::from(out.odom_prior_active),
                    out.odom_prior_age_s,
                    out.odom_prior_error_xy_m,
                    out.odom_prior_map_points,
                    pose.x,
                    pose.y,
                    pose.z,
                    out.stamp_s
                );
            }
        }

        next_tick += period;
        let steady_now = Instant::now();
        if next_tick > steady_now {
            let sleep_dur = next_tick.saturating_duration_since(steady_now);
            thread::sleep(sleep_dur);
        } else {
            next_tick = steady_now;
        }
    }

    Ok(())
}
