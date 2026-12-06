//! Runtime rate accounting, map-tracking health projection, and atomic `slam.status.json` serialization.

use std::fmt::Write as FmtWrite;
use std::time::{Duration, Instant};

use crate::distance::TravelDistance;
use crate::frames::{compose_poses, resolve_map_frames};
use crate::imu_frame_contract::{imu_frame_rejection_reason, ImuFrameValidation, IMU_FRAME_ID};
use crate::json_escape::json_escape;
use crate::ltlio_geometry_json::ltlio_geometry_json;
use crate::map_tracking_health::{
    project_map_tracking_health, MapTrackingHealthInput, MapTrackingHealthProjection,
};
use crate::types::{
    ElevatorStatus, GnssFusionHealth, LtlioLidarUpdateDiagnostics, Pose3d, RelocalizationSearch,
    SlamOutputs, SlamState, Transform3d,
};

use super::dds_convert::projected_localization_quality;
use super::{
    env_or_empty, now_seconds, product_session_id, runtime_instance_id,
    TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT, TRACK_AGAINST_MAP_ONGOING_DEGRADED_FAILURE_COUNT,
};

// ============================================================================
// Runtime Tracking, IMU Contract Counters & Rate Tracking
// ============================================================================

#[derive(Clone, Copy, Debug, Default)]
pub struct RuntimeMapTrackingStatus {
    pub enabled: bool,
    pub period_s: f64,
    pub consecutive_failures: i32,
    pub attempts: u64,
    pub successes: u64,
    pub rejections: u64,
    pub waits: u64,
    pub last_success_age_s: f64,
    pub async_in_flight: bool,
}

#[derive(Clone, Debug, Default)]
pub struct ImuFrameInputStatus {
    pub accepted_frames: u64,
    pub rejected_missing: u64,
    pub rejected_mismatch: u64,
    pub last_rejection_reason: String,
}

impl ImuFrameInputStatus {
    pub fn accept(&mut self) {
        self.accepted_frames += 1;
    }

    pub fn reject(&mut self, validation: ImuFrameValidation) {
        self.last_rejection_reason = imu_frame_rejection_reason(validation).to_owned();
        match validation {
            ImuFrameValidation::Missing => self.rejected_missing += 1,
            ImuFrameValidation::Mismatch => self.rejected_mismatch += 1,
            ImuFrameValidation::Accepted => {}
        }
    }

    pub fn rejected_frames(&self) -> u64 {
        self.rejected_missing + self.rejected_mismatch
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RuntimeRates {
    pub status_target_hz: f64,
    pub imu_input_hz: f64,
    pub lidar_input_hz: f64,
    pub slam_tick_hz: f64,
    pub processed_scan_hz: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct RateCounter {
    pub(super) window_start_s: f64,
    pub(super) count: u64,
    pub(super) hz: f64,
}

pub(super) fn interval_due(last: &mut Option<Instant>, now: Instant, period: Duration) -> bool {
    if last.is_none_or(|prev| now.saturating_duration_since(prev) >= period) {
        *last = Some(now);
        true
    } else {
        false
    }
}

impl RateCounter {
    pub fn mark(&mut self, t: f64) {
        if !t.is_finite() || t <= 0.0 {
            return;
        }
        if self.window_start_s <= 0.0 || t < self.window_start_s {
            self.window_start_s = t;
            self.count = 1;
            return;
        }
        self.count += 1;
        let span_s = t - self.window_start_s;
        if span_s >= 1.0 {
            self.hz = (self.count as f64) / span_s;
            self.count = 0;
            self.window_start_s = t;
        }
    }

    pub fn hz(&self) -> f64 {
        self.hz
    }
}

pub(super) fn is_stationary_for_recovery(out: &SlamOutputs) -> bool {
    let Some(twist) = out.odometry_twist_body.as_ref() else {
        return false;
    };
    let lin = twist.vx.hypot(twist.vy).hypot(twist.vz);
    let ang = twist.wx.hypot(twist.wy).hypot(twist.wz);
    let vel = out
        .ltlio_velocity_x
        .hypot(out.ltlio_velocity_y)
        .hypot(out.ltlio_velocity_z);
    lin.is_finite()
        && ang.is_finite()
        && vel.is_finite()
        && lin <= 0.08
        && ang <= 0.10
        && vel <= 0.08
}

pub(super) fn stationary_recovery_seed(out: &SlamOutputs, consecutive_failures: i32) -> Option<Pose3d> {
    if consecutive_failures < TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
        || !is_stationary_for_recovery(out)
    {
        return None;
    }
    if !matches!(
        out.last_relocalization_message.as_str(),
        "relocalization_translation_jump_rejected" | "relocalization_yaw_jump_rejected"
    ) {
        return None;
    }
    let tf = out.map_odom_tf.as_ref()?;
    let odom_body = out.state_estimation_at_scan.or(out.odometry_odom_body)?;
    let guess = compose_poses(&tf.pose, &odom_body);
    guess.is_finite().then_some(guess)
}

pub(super) fn map_tracking_search(
    out: &SlamOutputs,
    has_seed: bool,
    explicit_seed: bool,
    consecutive_failures: i32,
) -> Option<RelocalizationSearch> {
    // Active map tracking stays local while moving so symmetric bays never trigger mid-motion jumps.
    // Once repeated failures have already degraded tracking and twist confirms the robot is stopped,
    // allow stationary Global BBS3D recovery to break permanent jump/divergence deadlocks.
    if out.map_odom_tf.is_some() && out.state != SlamState::Lost {
        if consecutive_failures >= TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT * 2
            && is_stationary_for_recovery(out)
            && out.global_relocalization_supported
        {
            return Some(RelocalizationSearch::Global);
        }
        return Some(RelocalizationSearch::Automatic);
    }
    let seed_limit = if explicit_seed && has_seed {
        TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT * 3
    } else {
        TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
    };
    if consecutive_failures < seed_limit && (has_seed || out.map_odom_tf.is_some()) {
        return Some(RelocalizationSearch::Automatic);
    }
    if out.global_relocalization_supported {
        return Some(RelocalizationSearch::Global);
    }
    None
}

pub(super) fn should_discard_track_seed(explicit_seed: bool, successes: u64, consecutive_failures: i32) -> bool {
    consecutive_failures == TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
        && !(explicit_seed && successes == 0)
}

pub(super) fn projected_health(
    out: &SlamOutputs,
    tracking: &RuntimeMapTrackingStatus,
) -> MapTrackingHealthProjection {
    project_map_tracking_health(
        out.state,
        out.confidence,
        &out.reason,
        &MapTrackingHealthInput {
            enabled: tracking.enabled,
            period_s: tracking.period_s,
            consecutive_failures: tracking.consecutive_failures,
            successes: tracking.successes,
            last_success_age_s: tracking.last_success_age_s,
            degraded_failure_count: if tracking.successes > 0 {
                TRACK_AGAINST_MAP_ONGOING_DEGRADED_FAILURE_COUNT
            } else {
                TRACK_AGAINST_MAP_DEGRADED_FAILURE_COUNT
            },
            transport_active: out.elevator.active,
        },
    )
}

// ============================================================================
// JSON Formatters (Exact wire/snapshot schema parity with cyclone_runtime.cpp)
// ============================================================================

fn finite_json_number(value: f64) -> String {
    if value.is_finite() {
        format!("{value}")
    } else {
        "null".to_owned()
    }
}

fn push_f64(out: &mut String, value: f64) {
    if value.is_finite() {
        let _ = write!(out, "{value}");
    } else {
        out.push_str("null");
    }
}

fn imu_frame_input_json(status: &ImuFrameInputStatus) -> String {
    format!(
        "{{\"expected_frame_id\":\"{}\",\"accepted_frames\":{},\"rejected_missing\":{},\"rejected_mismatch\":{},\"last_rejection_reason\":\"{}\"}}",
        IMU_FRAME_ID,
        status.accepted_frames,
        status.rejected_missing,
        status.rejected_mismatch,
        json_escape(&status.last_rejection_reason)
    )
}

fn map_odom_tf_json(map_odom_tf: Option<&Transform3d>, stamp_s: f64) -> String {
    let Some(tf) = map_odom_tf else {
        return "null".to_owned();
    };
    let mut s = String::with_capacity(192);
    let _ = write!(
        s,
        "{{\"valid\":true,\"frame_id\":\"{}\",\"child_frame_id\":\"{}\",\"tx\":",
        json_escape(&tf.frame_id),
        json_escape(&tf.child_frame_id),
    );
    push_f64(&mut s, tf.pose.x);
    s.push_str(",\"ty\":");
    push_f64(&mut s, tf.pose.y);
    s.push_str(",\"tz\":");
    push_f64(&mut s, tf.pose.z);
    s.push_str(",\"qx\":");
    push_f64(&mut s, tf.pose.qx);
    s.push_str(",\"qy\":");
    push_f64(&mut s, tf.pose.qy);
    s.push_str(",\"qz\":");
    push_f64(&mut s, tf.pose.qz);
    s.push_str(",\"qw\":");
    push_f64(&mut s, tf.pose.qw);
    s.push_str(",\"ts\":");
    push_f64(&mut s, stamp_s);
    s.push('}');
    s
}

pub(super) fn pose_json(pose: &Pose3d) -> String {
    let mut s = String::with_capacity(128);
    s.push_str("{\"x\":");
    push_f64(&mut s, pose.x);
    s.push_str(",\"y\":");
    push_f64(&mut s, pose.y);
    s.push_str(",\"z\":");
    push_f64(&mut s, pose.z);
    s.push_str(",\"qx\":");
    push_f64(&mut s, pose.qx);
    s.push_str(",\"qy\":");
    push_f64(&mut s, pose.qy);
    s.push_str(",\"qz\":");
    push_f64(&mut s, pose.qz);
    s.push_str(",\"qw\":");
    push_f64(&mut s, pose.qw);
    s.push('}');
    s
}

fn simulation_identity_json() -> String {
    if env_or_empty("LINGTU_ENV") != "sim" {
        return String::new();
    }
    let session_id = product_session_id();
    format!(
        "\"native_product\":{{\"product\":\"{}\",\"product_session_id\":\"{}\"}},",
        json_escape(&env_or_empty("LINGTU_PRODUCT")),
        json_escape(&session_id)
    )
}

fn gnss_fusion_health_json(health: &GnssFusionHealth) -> String {
    format!(
        "{{\"enabled\":{},\"alignment_locked\":{},\"last_fix_type\":\"{}\",\"last_gnss_age_s\":{},\"last_residual_m\":{},\"relock_count\":{}}}",
        health.enabled,
        health.alignment_locked,
        json_escape(&health.last_fix_type),
        finite_json_number(health.last_gnss_age_s),
        finite_json_number(health.last_residual_m),
        health.relock_count
    )
}

fn elevator_json(value: &ElevatorStatus) -> String {
    format!(
        "{{\"mode\":\"{}\",\"phase\":\"{}\",\"active\":{},\"height_m\":{},\"velocity_mps\":{},\"acceleration_mps2\":{},\"range_quantile_m\":{},\"velocity_variance\":{},\"entries\":{},\"exits\":{}}}",
        json_escape(&value.mode),
        json_escape(&value.phase),
        value.active,
        finite_json_number(value.height_m),
        finite_json_number(value.velocity_mps),
        finite_json_number(value.acceleration_mps2),
        finite_json_number(value.range_quantile_m),
        finite_json_number(value.velocity_variance),
        value.entries,
        value.exits
    )
}

pub fn ltlio_lidar_update_json(diag: &LtlioLidarUpdateDiagnostics) -> String {
    format!(
        "{{\"attempted\":{},\"accepted\":{},\"attempt_sequence\":{},\"rejection_reason\":\"{}\",\"previous_rejection_reason\":\"{}\",\"consecutive_rejections\":{},\"downsampled_points\":{},\"effective_points\":{},\"candidate\":{{\"translation_m\":{},\"rotation_rad\":{},\"velocity_mps\":{},\"velocity_delta_mps\":{}}},\"thresholds\":{{\"max_translation_m\":{},\"max_rotation_rad\":{},\"max_velocity_mps\":{},\"max_velocity_delta_mps\":{}}},\"information_ldlt\":{{\"evaluated\":{},\"decomposition_success\":{},\"positive\":{}}},\"candidate_covariance\":{{\"evaluated\":{},\"finite\":{},\"positive_diagonal\":{}}},\"posterior_covariance\":{{\"evaluated\":{},\"finite\":{},\"positive_diagonal\":{}}}}}",
        diag.attempted,
        diag.accepted,
        diag.attempt_sequence,
        json_escape(&diag.rejection_reason),
        json_escape(&diag.previous_rejection_reason),
        diag.consecutive_rejections,
        diag.downsampled_points,
        diag.effective_points,
        finite_json_number(diag.candidate_translation_m),
        finite_json_number(diag.candidate_rotation_rad),
        finite_json_number(diag.candidate_velocity_mps),
        finite_json_number(diag.candidate_velocity_delta_mps),
        finite_json_number(diag.max_update_translation_m),
        finite_json_number(diag.max_update_rotation_rad),
        finite_json_number(diag.max_update_velocity_mps),
        finite_json_number(diag.max_update_velocity_delta_mps),
        diag.information_ldlt_evaluated,
        diag.information_ldlt_decomposition_success,
        diag.information_ldlt_positive,
        diag.candidate_covariance_evaluated,
        diag.candidate_covariance_finite,
        diag.candidate_covariance_positive_diagonal,
        diag.posterior_covariance_evaluated,
        diag.posterior_covariance_finite,
        diag.posterior_covariance_positive_diagonal
    )
}

pub fn global_mapping_json(out: &SlamOutputs) -> String {
    let (frame_id, stamp_s, points) = match out.global_map_cloud.as_ref() {
        Some(c) => (c.frame_id.as_str(), c.stamp_s, c.points.len()),
        None => ("", 0.0, 0),
    };
    format!(
        "{{\"state\":\"{}\",\"revision\":{},\"source_epoch\":{},\"keyframes\":{},\"registered_keyframes\":{},\"rejected_keyframes\":{},\"dropped_frames\":{},\"loops\":{},\"optimizations\":{},\"optimization_failures\":{},\"busy\":{},\"frame_id\":\"{}\",\"stamp_s\":{},\"points\":{}}}",
        json_escape(&out.global_map_state),
        out.global_map_revision,
        out.source_epoch,
        out.global_map_keyframes,
        out.global_map_registered_keyframes,
        out.global_map_rejected_keyframes,
        out.global_map_dropped_frames,
        out.global_map_loops,
        out.global_map_optimizations,
        out.global_map_optimization_failures,
        out.global_map_busy,
        json_escape(frame_id),
        finite_json_number(stamp_s),
        points
    )
}

fn relocalization_progress_json(out: &SlamOutputs) -> String {
    let p = &out.relocalization_progress;
    format!(
        "{{\"active\":{},\"phase\":\"{}\",\"progress\":{},\"attempt\":{},\"elapsed_s\":{}}}",
        p.active,
        json_escape(&p.phase),
        finite_json_number(p.progress.clamp(0.0, 1.0)),
        p.attempt,
        finite_json_number(p.elapsed_s.max(0.0))
    )
}

pub fn health_json(
    out: &SlamOutputs,
    tracking: &RuntimeMapTrackingStatus,
    imu_frame_input: &ImuFrameInputStatus,
) -> String {
    let health = projected_health(out, tracking);
    let tf_json = map_odom_tf_json(out.map_odom_tf.as_ref(), out.stamp_s);
    format!(
        "{{\"runtime_instance_id\":\"{}\",\"mode\":\"{}\",\"map_loaded\":{},\"state\":\"{}\",\"ts\":{},\"confidence\":{},\"map_frame_jump_sequence\":{},\"source_epoch\":{},\"backend\":\"cpp_cyclone_slam\",\"implementation\":\"rust_zenoh_slam\",\"reason\":\"{}\",\"map_odom_tf\":{},\"track_against_map\":{{\"enabled\":{},\"consecutive_failures\":{},\"successes\":{},\"last_success_age_s\":{},\"stale_after_s\":{},\"degraded\":{}}},\"relocalization_supported\":{},\"saved_map_relocalization_supported\":{},\"relocalization_state\":\"{}\",\"relocalization_progress\":{},\"last_relocalization_message\":\"{}\",\"relocalization_quality\":{},\"relocalization_refine_input_points\":{},\"relocalization_refine_evaluated_points\":{},\"relocalization_min_inliers\":{},\"relocalization_min_evaluated_points\":{},\"relocalization_refine_support_ratio\":{},\"relocalization_refine_overlap_inlier_ratio\":{},\"odom_prior_enabled\":{},\"odom_prior_active\":{},\"odom_prior_age_s\":{},\"odom_prior_error_xy_m\":{},\"odom_prior_map_points\":{},\"imu_input\":{}}}",
        json_escape(runtime_instance_id()),
        json_escape(&out.mode),
        out.map_loaded,
        health.state.as_str(),
        finite_json_number(out.stamp_s),
        finite_json_number(health.confidence),
        out.map_frame_jump_sequence,
        out.source_epoch,
        json_escape(&health.reason),
        tf_json,
        tracking.enabled,
        tracking.consecutive_failures,
        tracking.successes,
        finite_json_number(tracking.last_success_age_s),
        finite_json_number(health.stale_after_s),
        health.degraded,
        out.relocalization_supported,
        out.saved_map_relocalization_supported,
        json_escape(&out.relocalization_state),
        relocalization_progress_json(out),
        json_escape(&out.last_relocalization_message),
        finite_json_number(out.relocalization_quality),
        out.relocalization_refine_input_points,
        out.relocalization_refine_evaluated_points,
        out.relocalization_min_inliers,
        out.relocalization_min_evaluated_points,
        finite_json_number(out.relocalization_refine_support_ratio),
        finite_json_number(out.relocalization_refine_overlap_inlier_ratio),
        out.odom_prior_enabled,
        out.odom_prior_active,
        finite_json_number(out.odom_prior_age_s),
        finite_json_number(out.odom_prior_error_xy_m),
        out.odom_prior_map_points,
        imu_frame_input_json(imu_frame_input)
    )
}

#[allow(clippy::too_many_arguments)]
pub fn status_snapshot_json(
    out: &SlamOutputs,
    backend: &str,
    mode: &str,
    rates: &RuntimeRates,
    tracking: &RuntimeMapTrackingStatus,
    imu_frame_input: &ImuFrameInputStatus,
    body_sensor: &Pose3d,
    distance: &TravelDistance,
) -> String {
    let health = projected_health(out, tracking);
    let localization_quality = projected_localization_quality(out, &health);
    let registered_points = out
        .registered_cloud_body
        .as_ref()
        .map_or(0, |c| c.points.len());
    let map_points = out.map_cloud_map.as_ref().map_or(0, |c| c.points.len());
    let saved_map_points = out
        .saved_map_cloud_map
        .as_ref()
        .map_or(out.saved_map_points as usize, |c| c.points.len());
    let registered_cloud_frame_id = out
        .registered_cloud_body
        .as_ref()
        .map_or("", |c| c.frame_id.as_str());
    let map_cloud_frame_id = out
        .map_cloud_map
        .as_ref()
        .map_or("", |c| c.frame_id.as_str());
    let saved_map_cloud_frame_id = if let Some(c) = out.saved_map_cloud_map.as_ref() {
        c.frame_id.as_str()
    } else if out.saved_map_points > 0 {
        out.map_odom_tf
            .as_ref()
            .map_or("", |tf| tf.frame_id.as_str())
    } else {
        ""
    };
    let pose = out.odometry_odom_body.unwrap_or_default();
    let frames = resolve_map_frames(out, body_sensor);
    let map_odometry_json = match (frames.body, out.odometry_twist_body) {
        (Some(body), Some(twist)) => {
            let dist_str = match distance.meters() {
                Some(m) => finite_json_number(m),
                None => "null".to_owned(),
            };
            format!(
                "{{\"frame_id\":\"map\",\"child_frame_id\":\"body\",\"pose\":{},\"twist\":{{\"vx\":{},\"vy\":{},\"vz\":{},\"wx\":{},\"wy\":{},\"wz\":{}}},\"session_distance_m\":{},\"session_distance_source\":\"slam_odom\"}}",
                pose_json(&body),
                finite_json_number(twist.vx),
                finite_json_number(twist.vy),
                finite_json_number(twist.vz),
                finite_json_number(twist.wx),
                finite_json_number(twist.wy),
                finite_json_number(twist.wz),
                dist_str
            )
        }
        _ => "null".to_owned(),
    };
    let map_scan_json = match (
        frames.scan_body,
        frames.scan_lidar,
        out.registered_cloud_body.as_ref(),
    ) {
        (Some(sb), Some(sl), Some(rc)) => format!(
            "{{\"stamp_s\":{},\"frame_id\":\"map\",\"child_frame_id\":\"body\",\"pose\":{},\"sensor_origin\":{}}}",
            finite_json_number(rc.stamp_s),
            pose_json(&sb),
            pose_json(&sl)
        ),
        _ => "null".to_owned(),
    };
    let state_estimation_at_scan_json = match out.state_estimation_at_scan {
        Some(se) => {
            let se_stamp = out
                .registered_cloud_body
                .as_ref()
                .map_or(out.stamp_s, |c| c.stamp_s);
            format!(
                "{{\"stamp_s\":{},\"frame_id\":\"odom\",\"child_frame_id\":\"body\",\"pose\":{}}}",
                finite_json_number(se_stamp),
                pose_json(&se)
            )
        }
        None => "null".to_owned(),
    };
    let relocalization_map_body_json = out
        .relocalization_map_body
        .as_ref()
        .map_or_else(|| "null".to_owned(), pose_json);
    let tf_json = map_odom_tf_json(out.map_odom_tf.as_ref(), out.stamp_s);

    format!(
        "{{\"schema_version\":\"lingtu.slam.status_snapshot.v1\",\
\"runtime_instance_id\":\"{}\",\
\"source\":\"cpp_cyclone_slam\",\
\"implementation\":\"rust_zenoh_slam\",\
{}\
\"backend\":\"{}\",\
\"mode\":\"{}\",\
\"state\":\"{}\",\
\"reason\":\"{}\",\
\"alive\":{},\
\"has_odom\":{},\
\"snapshot_written_at_s\":{},\
\"stamp_s\":{},\
\"confidence\":{},\
\"localization_quality\":{},\
\"odom_prior_enabled\":{},\
\"odom_prior_active\":{},\
\"odom_prior_age_s\":{},\
\"odom_prior_error_xy_m\":{},\
\"odom_prior_map_points\":{},\
\"ltlio_velocity\":{{\"x\":{},\"y\":{},\"z\":{}}},\
\"ltlio_degeneracy\":{},\
\"ltlio_lidar_update\":{},\
\"elevator\":{},\
\"status_target_hz\":{},\
\"imu_input\":{},\
\"imu_input_hz\":{},\
\"lidar_input_hz\":{},\
\"slam_tick_hz\":{},\
\"processed_scan_hz\":{},\
\"registered_points\":{},\
\"observation_sequence\":{},\
\"source_epoch\":{},\
\"map_points\":{},\
\"saved_map_points\":{},\
\"global_mapping\":{},\
\"registered_cloud_frame_id\":\"{}\",\
\"map_cloud_frame_id\":\"{}\",\
\"saved_map_cloud_frame_id\":\"{}\",\
\"imu_buffer\":{},\
\"lidar_buffer\":{},\
\"imu_batch\":{},\
\"scan_start_s\":{},\
\"scan_end_s\":{},\
\"last_imu_s\":{},\
\"sync_wait_count\":{},\
\"imu_rollback_count\":{},\
\"lidar_rollback_count\":{},\
\"dropped_lidar_frames\":{},\
\"dropped_imu_frames\":{},\
\"map_loaded\":{},\
\"map_frame_jump\":{},\
\"map_frame_jump_sequence\":{},\
\"relocalization_supported\":{},\
\"saved_map_relocalization_supported\":{},\
\"track_against_map\":{{\"enabled\":{},\"period_s\":{},\"consecutive_failures\":{},\"attempts\":{},\"successes\":{},\"rejections\":{},\"waits\":{},\"last_success_age_s\":{},\"async_in_flight\":{},\"stale_after_s\":{},\"degraded\":{}}},\
\"relocalization_state\":\"{}\",\
\"relocalization_progress\":{},\
\"last_relocalization_message\":\"{}\",\
\"relocalization_quality\":{},\
\"relocalization_map_body\":{},\
\"relocalization_refine_backend\":\"{}\",\
\"relocalization_refine_iterations\":{},\
\"relocalization_refine_inliers\":{},\
\"relocalization_refine_input_points\":{},\
\"relocalization_refine_evaluated_points\":{},\
\"relocalization_min_inliers\":{},\
\"relocalization_min_evaluated_points\":{},\
\"relocalization_refine_support_ratio\":{},\
\"relocalization_refine_overlap_inlier_ratio\":{},\
\"relocalization_refine_converged\":{},\
\"relocalization_refine_pos_cov_trace\":{},\
\"scene_mode\":\"{}\",\
\"gnss_fusion_health\":{},\
\"map_odom_tf\":{},\
\"map_odometry\":{},\
\"map_scan_pose\":{},\
\"state_estimation_at_scan\":{},\
\"odometry\":{{\"frame_id\":\"odom\",\"child_frame_id\":\"body\",\"pose\":{}}}}}",
        json_escape(runtime_instance_id()),
        simulation_identity_json(),
        json_escape(backend),
        json_escape(mode),
        health.state.as_str(),
        json_escape(&health.reason),
        out.alive,
        out.odometry_odom_body.is_some(),
        finite_json_number(now_seconds()),
        finite_json_number(out.stamp_s),
        finite_json_number(health.confidence),
        finite_json_number(localization_quality),
        out.odom_prior_enabled,
        out.odom_prior_active,
        finite_json_number(out.odom_prior_age_s),
        finite_json_number(out.odom_prior_error_xy_m),
        out.odom_prior_map_points,
        finite_json_number(out.ltlio_velocity_x),
        finite_json_number(out.ltlio_velocity_y),
        finite_json_number(out.ltlio_velocity_z),
        ltlio_geometry_json(out),
        ltlio_lidar_update_json(&out.ltlio_lidar_update),
        elevator_json(&out.elevator),
        finite_json_number(rates.status_target_hz),
        imu_frame_input_json(imu_frame_input),
        finite_json_number(rates.imu_input_hz),
        finite_json_number(rates.lidar_input_hz),
        finite_json_number(rates.slam_tick_hz),
        finite_json_number(rates.processed_scan_hz),
        registered_points,
        out.observation_sequence,
        out.source_epoch,
        map_points,
        saved_map_points,
        global_mapping_json(out),
        json_escape(registered_cloud_frame_id),
        json_escape(map_cloud_frame_id),
        json_escape(saved_map_cloud_frame_id),
        out.imu_buffer,
        out.lidar_buffer,
        out.imu_batch,
        finite_json_number(out.scan_start_s),
        finite_json_number(out.scan_end_s),
        finite_json_number(out.last_imu_s),
        out.sync_wait_count,
        out.imu_rollback_count,
        out.lidar_rollback_count,
        out.dropped_lidar_frames,
        out.dropped_imu_frames,
        out.map_loaded,
        out.map_frame_jump,
        out.map_frame_jump_sequence,
        out.relocalization_supported,
        out.saved_map_relocalization_supported,
        tracking.enabled,
        finite_json_number(tracking.period_s),
        tracking.consecutive_failures,
        tracking.attempts,
        tracking.successes,
        tracking.rejections,
        tracking.waits,
        finite_json_number(tracking.last_success_age_s),
        tracking.async_in_flight,
        finite_json_number(health.stale_after_s),
        health.degraded,
        json_escape(&out.relocalization_state),
        relocalization_progress_json(out),
        json_escape(&out.last_relocalization_message),
        finite_json_number(out.relocalization_quality),
        relocalization_map_body_json,
        json_escape(&out.relocalization_refine_backend),
        out.relocalization_refine_iterations,
        out.relocalization_refine_inliers,
        out.relocalization_refine_input_points,
        out.relocalization_refine_evaluated_points,
        out.relocalization_min_inliers,
        out.relocalization_min_evaluated_points,
        finite_json_number(out.relocalization_refine_support_ratio),
        finite_json_number(out.relocalization_refine_overlap_inlier_ratio),
        out.relocalization_refine_converged,
        finite_json_number(out.relocalization_refine_pos_cov_trace),
        json_escape(&out.scene_mode),
        gnss_fusion_health_json(&out.gnss_fusion_health),
        tf_json,
        map_odometry_json,
        map_scan_json,
        state_estimation_at_scan_json,
        pose_json(&pose),
    )
}
