use lingtu_slam_core::math::row_major_to_mat3;

use crate::ltlio_frontend::LtlioFrontendConfig;
use crate::native_relocalizer::NativeRelocalizerConfig;
use crate::online_loop::OnlineMappingConfig;
use crate::profile::YamlValue;
use crate::relocalization_gate::RelocalizationGateConfig;

use super::BackendRuntimeParams;

pub(super) fn yaml_f64(doc: &YamlValue, key: &str) -> Option<f64> {
    doc.get(key).and_then(YamlValue::as_f64)
}

pub(super) fn yaml_bool(doc: &YamlValue, key: &str) -> Option<bool> {
    doc.get(key).and_then(YamlValue::as_bool)
}

pub(super) fn yaml_i64(doc: &YamlValue, key: &str) -> Option<i64> {
    doc.get(key).and_then(YamlValue::as_i64)
}

pub(super) fn yaml_str<'a>(doc: &'a YamlValue, key: &str) -> Option<&'a str> {
    doc.get(key).and_then(YamlValue::as_str)
}

pub(super) fn yaml_vec_f64(doc: &YamlValue, key: &str, expected: usize) -> Option<Vec<f64>> {
    let seq = doc.get(key)?.as_seq()?;
    if seq.len() != expected {
        return None;
    }
    let mut out = Vec::with_capacity(expected);
    for item in seq {
        out.push(item.as_f64()?);
    }
    Some(out)
}

pub(super) fn parse_profile_configs(
    doc: &YamlValue,
) -> (
    LtlioFrontendConfig,
    OnlineMappingConfig,
    NativeRelocalizerConfig,
    RelocalizationGateConfig,
    RelocalizationGateConfig,
    BackendRuntimeParams,
) {
    let mut fe = LtlioFrontendConfig::default();
    let mut om = OnlineMappingConfig::default();
    let mut reloc = NativeRelocalizerConfig::default();
    let mut rt = BackendRuntimeParams::default();
    let mut gate = RelocalizationGateConfig {
        max_fitness: 0.5,
        min_inliers: 30,
        min_evaluated_points: 100,
        max_pos_cov_trace: 1.0,
        ..RelocalizationGateConfig::default()
    };
    let mut track_gate = RelocalizationGateConfig {
        max_fitness: 0.5,
        min_inliers: 30,
        min_evaluated_points: 100,
        max_pos_cov_trace: 1.0,
        max_alignment_translation_m: 0.60,
        max_alignment_yaw_rad: 8.0_f64.to_radians(),
        max_alignment_tilt_rad: 5.0_f64.to_radians(),
        require_alignment_degeneracy_metrics: true,
    };

    if let Some(v) = yaml_i64(doc, "imu_init_num") {
        fe.imu.imu_init_samples = v.max(1) as usize;
    }
    if let Some(v) = yaml_i64(doc, "max_imu_buffer") {
        fe.imu.buffer_capacity = v.max(64) as usize;
    }
    if let Some(v) = yaml_i64(doc, "max_lidar_buffer") {
        rt.max_lidar_buffer = v.max(1) as usize;
    }
    if let Some(v) = yaml_f64(doc, "acc_scale") {
        if v > 0.0 && v.is_finite() {
            fe.imu.acc_scale = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "time_diff_lidar_to_imu") {
        if v.is_finite() {
            fe.time_diff_lidar_to_imu = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "imu_static_acc_thresh") {
        fe.imu.static_acc_thresh = v.max(0.0);
    }
    if let Some(v) = yaml_f64(doc, "imu_static_gyro_thresh") {
        fe.imu.static_gyro_thresh = v.max(0.0);
    }
    if let Some(r) = yaml_vec_f64(doc, "navigation_body_from_imu_rotation", 9) {
        let mut arr = [0.0_f64; 9];
        arr.copy_from_slice(&r);
        rt.r_bi = row_major_to_mat3(&arr);
    }
    if let Some(t) = yaml_vec_f64(doc, "navigation_body_from_imu_translation", 3) {
        rt.t_bi = [t[0], t[1], t[2]];
    }
    if let Some(v) = yaml_f64(doc, "na") {
        fe.imu.noise.acc_noise_var = v * v;
    }
    if let Some(v) = yaml_f64(doc, "ng") {
        fe.imu.noise.gyro_noise_var = v * v;
    }
    if let Some(v) = yaml_f64(doc, "nba") {
        fe.imu.noise.acc_bias_rw_var = v * v;
    }
    if let Some(v) = yaml_f64(doc, "nbg") {
        fe.imu.noise.gyro_bias_rw_var = v * v;
    }

    if let Some(r) = yaml_vec_f64(doc, "imu_from_lidar_rotation", 9)
        .or_else(|| yaml_vec_f64(doc, "extrinsic_R", 9))
        .or_else(|| yaml_vec_f64(doc, "r_il", 9))
    {
        fe.imu_from_lidar_rotation.copy_from_slice(&r);
    }
    if let Some(t) = yaml_vec_f64(doc, "imu_from_lidar_translation", 3)
        .or_else(|| yaml_vec_f64(doc, "extrinsic_T", 3))
        .or_else(|| yaml_vec_f64(doc, "t_il", 3))
    {
        fe.imu_from_lidar_translation.copy_from_slice(&t);
    }

    if let Some(v) = yaml_f64(doc, "blind").or_else(|| yaml_f64(doc, "lidar_min_range")) {
        fe.blind_m = v.max(0.0);
    }
    if let Some(v) = yaml_f64(doc, "max_range").or_else(|| yaml_f64(doc, "lidar_max_range")) {
        fe.max_range_m = v.max(fe.blind_m);
    }
    if let Some(v) = yaml_i64(doc, "point_filter_num").or_else(|| yaml_i64(doc, "lidar_filter_num"))
    {
        fe.point_filter_num = v.max(1) as i32;
    }
    if let Some(v) = yaml_f64(doc, "scan_resolution") {
        fe.scan_resolution = v;
    }
    if let Some(v) = yaml_f64(doc, "map_resolution") {
        if v > 0.0 {
            fe.map_resolution = v;
            fe.ikd_map.default_map_resolution = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "det_range") {
        if v > 0.0 {
            fe.det_range_m = v;
            fe.ikd_map.local_map_detect_range = v;
        }
    }
    if let Some(v) = yaml_i64(doc, "max_iteration").or_else(|| yaml_i64(doc, "ieskf_max_iter")) {
        fe.max_iterations = v.max(1) as usize;
    }
    if let Some(v) = yaml_bool(doc, "use_pose6_lidar_update") {
        fe.use_pose6_update = v;
    }
    if let Some(v) = yaml_f64(doc, "lidar_cov_inv") {
        if v > 0.0 && v.is_finite() {
            fe.lidar_prior_scale = 1.0 / v;
        }
    }
    if let Some(v) = yaml_f64(doc, "lidar_prior_scale") {
        if v > 0.0 && v.is_finite() {
            fe.lidar_prior_scale = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "stationary_thresh") {
        if v >= 0.0 && v.is_finite() {
            fe.stationary_insert_thresh_m = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "hybrid_point_weight") {
        if v > 0.0 && v.is_finite() {
            fe.hybrid_point_weight = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "hybrid_point_initial_threshold_m") {
        if v > 0.0 && v.is_finite() {
            fe.hybrid_point_initial_threshold_m = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "plane_fit_rmse_threshold") {
        if v > 0.0 {
            fe.plane_fit_rmse_threshold = v;
        }
    }
    if let Some(v) = yaml_bool(doc, "voxel_map_enabled") {
        fe.voxel_map_enabled = v;
    }
    if let Some(v) = yaml_f64(doc, "voxel_map_root_size_m") {
        if v > 0.0 {
            fe.voxel_map_root_size_m = v;
        }
    }
    if let Some(v) = yaml_i64(doc, "voxel_map_max_layer") {
        if (1..=5).contains(&v) {
            fe.voxel_map_max_layer = v as i32;
        }
    }
    if let Some(v) = yaml_i64(doc, "voxel_map_max_points_per_cell") {
        if v >= 6 {
            fe.voxel_map_max_points_per_cell = v as usize;
        }
    }
    if let Some(v) = yaml_f64(doc, "lidar_range_sigma_m") {
        if v >= 0.0 {
            fe.lidar_range_sigma_m = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "lidar_angle_sigma_deg") {
        if v >= 0.0 {
            fe.lidar_angle_sigma_deg = v;
        }
    }
    if let Some(v) = yaml_bool(doc, "ieskf_rematch_every_iter") {
        fe.ieskf_rematch_every_iter = v;
    }
    if let Some(v) = yaml_i64(doc, "knn").or_else(|| yaml_i64(doc, "near_search_num")) {
        fe.knn = v.max(4) as i32;
        fe.ikd_map.knn = fe.knn;
    }
    if let Some(v) = yaml_i64(doc, "zupt_min_static_frames") {
        fe.zupt_min_static_frames = v.max(1) as usize;
    }
    if let Some(v) = yaml_f64(doc, "zupt_sigma_v") {
        if v > 0.0 {
            fe.zupt_vel_sigma_mps = v;
        }
    }
    if let Some(v) = yaml_bool(doc, "scale_aware_sampling_enabled") {
        fe.scale_aware_sampling_enabled = v;
    }
    if let Some(v) = yaml_bool(doc, "hybrid_enabled") {
        fe.hybrid_enabled = v;
    }
    if let Some(v) = yaml_bool(doc, "correspondence_pruning_enabled") {
        fe.correspondence_pruning_enabled = v;
    }
    if let Some(v) = yaml_f64(doc, "max_update_translation_m") {
        if v >= 0.0 && v.is_finite() {
            fe.max_update_translation_m = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "max_update_rotation_rad") {
        if v >= 0.0 && v.is_finite() {
            fe.max_update_rotation_rad = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "max_update_velocity_mps") {
        if v >= 0.0 && v.is_finite() {
            fe.max_update_velocity_mps = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "max_update_velocity_delta_mps") {
        if v >= 0.0 && v.is_finite() {
            fe.max_update_velocity_delta_mps = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "ltlio_max_pos_cov_trace") {
        if v >= 0.0 && v.is_finite() {
            fe.max_pos_cov_trace = v;
        }
    }
    if let Some(mode) = yaml_str(doc, "elevator_mode") {
        if matches!(mode, "off" | "manual" | "auto") {
            fe.elevator_mode = mode.to_owned();
        }
    }
    if let Some(entry) = doc.get("elevator_entry") {
        if let Some(v) = yaml_f64(entry, "range_m") {
            fe.door_config.dist_threshold = v;
        }
        if let Some(v) = yaml_f64(entry, "hold_s") {
            fe.door_config.time_threshold = v;
        }
        if let Some(v) = yaml_f64(entry, "motion_m") {
            fe.door_config.entry_motion_m = v;
        }
        if let Some(v) = yaml_f64(entry, "cooldown_s") {
            fe.door_config.cooldown_time = v;
        }
        if let Some(v) = yaml_f64(entry, "filter_percent") {
            fe.door_config.filter_percent = v;
        }
    }

    if let Some(v) = yaml_f64(doc, "relocalization_max_fitness") {
        gate.max_fitness = v;
        track_gate.max_fitness = v;
    }
    if let Some(v) = yaml_i64(doc, "relocalization_min_inliers") {
        gate.min_inliers = v.max(0) as i32;
        track_gate.min_inliers = v.max(0) as i32;
    }
    if let Some(v) = yaml_i64(doc, "relocalization_min_evaluated_points") {
        gate.min_evaluated_points = v.max(0) as i32;
        track_gate.min_evaluated_points = v.max(0) as i32;
    }
    if let Some(v) = yaml_f64(doc, "relocalization_max_pos_cov_trace") {
        gate.max_pos_cov_trace = v;
        track_gate.max_pos_cov_trace = v;
    }
    if let Some(v) = yaml_f64(doc, "track_against_map_max_translation_m") {
        track_gate.max_alignment_translation_m = v;
    }
    if let Some(v) = yaml_f64(doc, "track_against_map_max_yaw_deg") {
        track_gate.max_alignment_yaw_rad = v.to_radians();
    }
    if let Some(v) = yaml_f64(doc, "track_against_map_max_tilt_deg") {
        track_gate.max_alignment_tilt_rad = v.to_radians();
    }

    if let Some(v) = yaml_f64(doc, "rough_map_resolution") {
        reloc.map_icp.rough_map_resolution = v;
    }
    if let Some(v) = yaml_f64(doc, "rough_scan_resolution") {
        reloc.map_icp.rough_scan_resolution = v;
    }
    if let Some(v) = yaml_f64(doc, "refine_map_resolution") {
        reloc.map_icp.refine_map_resolution = v;
    }
    if let Some(v) = yaml_f64(doc, "refine_scan_resolution") {
        reloc.map_icp.refine_scan_resolution = v;
    }
    if let Some(v) = yaml_f64(doc, "refine_score_thresh") {
        reloc.map_icp.refine_score_thresh = v;
    }

    if let Some(v) = yaml_f64(doc, "relocalization_map_bounds_margin_m") {
        if v >= 0.0 && v.is_finite() {
            rt.map_bounds_margin_m = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "patch_min_translation_m") {
        if v > 0.0 && v.is_finite() {
            om.keyframe_distance_m = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "patch_min_rotation_rad") {
        if v > 0.0 && v.is_finite() {
            om.keyframe_angle_rad = v;
        }
    }
    if let Some(v) = yaml_f64(doc, "patch_min_interval_s") {
        if v >= 0.0 && v.is_finite() {
            om.keyframe_min_interval_s = v;
        }
    }

    if let Some(sec) = doc.get("online_mapping") {
        if let Some(v) = yaml_bool(sec, "enabled") {
            om.enabled = v;
        }
        if let Some(v) = yaml_f64(sec, "keyframe_distance_m") {
            om.keyframe_distance_m = v.max(0.01);
        }
        if let Some(v) = yaml_f64(sec, "keyframe_angle_rad") {
            om.keyframe_angle_rad = v.max(0.01);
        }
        if let Some(v) = yaml_f64(sec, "preview_voxel_m") {
            if v > 0.0 {
                om.preview_voxel_m = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "radius_m") {
            if v > 0.0 {
                om.online_config.radius_m = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "min_time_s") {
            if v >= 0.0 {
                om.online_config.min_time_s = v;
            }
        }
        if let Some(v) = yaml_i64(sec, "submap_half_window") {
            om.online_config.submap_half_window = v.clamp(0, 100) as i32;
        }
        if let Some(v) = yaml_f64(sec, "voxel_m") {
            if v > 0.0 {
                om.online_config.voxel_m = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "max_fitness") {
            if v > 0.0 {
                om.online_config.max_fitness = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "correspondence_m") {
            if v > 0.0 {
                om.online_config.correspondence_m = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "inlier_distance_m") {
            if v > 0.0 {
                om.online_config.inlier_distance_m = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "min_overlap") {
            if v > 0.0 && v <= 1.0 {
                om.online_config.min_overlap = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "translation_sigma_m") {
            if v > 0.0 {
                om.online_config.translation_sigma_m = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "rotation_sigma_rad") {
            if v > 0.0 {
                om.online_config.rotation_sigma_rad = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "huber_k") {
            if v > 0.0 {
                om.online_config.huber_k = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "confirm_distance_m") {
            if v > 0.0 {
                om.online_config.confirm_distance_m = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "consistency_m") {
            if v > 0.0 {
                om.online_config.consistency_m = v;
            }
        }
        if let Some(v) = yaml_f64(sec, "consistency_rad") {
            if v > 0.0 {
                om.online_config.consistency_rad = v;
            }
        }
        if let Some(var) = yaml_vec_f64(sec, "odom_variance", 6) {
            if var.iter().all(|v| v.is_finite() && *v > 0.0) {
                om.online_config.odom_variance.copy_from_slice(&var);
            }
        }
    }

    (fe, om, reloc, gate, track_gate, rt)
}
