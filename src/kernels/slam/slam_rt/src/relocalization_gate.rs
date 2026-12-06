#![forbid(unsafe_code)]

//! Saved-map relocalization acceptance gate ported from
//! `src/localization/slam/cpp/relocalization_gate.hpp`.

use std::f64::consts::PI;

use crate::types::Pose3d;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RelocalizationGateConfig {
    pub max_fitness: f64,
    pub min_inliers: i32,
    pub min_evaluated_points: i32,
    pub max_pos_cov_trace: f64,
    pub max_alignment_translation_m: f64,
    pub max_alignment_yaw_rad: f64,
    /// `map` and `odom` are gravity-aligned frames; non-planar `map->odom`
    /// transforms are invalid registration results and are rejected on both
    /// initial relocalization and periodic alignment updates.
    pub max_alignment_tilt_rad: f64,
    pub require_alignment_degeneracy_metrics: bool,
}

impl Default for RelocalizationGateConfig {
    fn default() -> Self {
        Self {
            max_fitness: 0.5,
            min_inliers: 30,
            min_evaluated_points: 30,
            max_pos_cov_trace: 1.0,
            max_alignment_translation_m: 1.0,
            max_alignment_yaw_rad: 0.261_799_387_799_149_4,
            max_alignment_tilt_rad: 0.087_266_462_599_716_47,
            require_alignment_degeneracy_metrics: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RelocalizationGateInput {
    pub converged: bool,
    pub fitness: f64,
    pub inliers: i32,
    pub evaluated_points: i32,
    pub pos_cov_trace: f64,
    pub alignment_update: bool,
    pub current_map_odom: Pose3d,
    pub candidate_map_odom: Pose3d,
    /// Optional body poses in `map` frame; when provided, translation jump checks
    /// measure physical body displacement instead of lever-arm `map->odom` origin shift.
    pub current_map_body: Option<Pose3d>,
    pub candidate_map_body: Option<Pose3d>,
}

impl Default for RelocalizationGateInput {
    fn default() -> Self {
        Self {
            converged: false,
            fitness: -1.0,
            inliers: -1,
            evaluated_points: -1,
            pos_cov_trace: -1.0,
            alignment_update: false,
            current_map_odom: Pose3d::default(),
            candidate_map_odom: Pose3d::default(),
            current_map_body: None,
            candidate_map_body: None,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct RelocalizationGateDecision {
    pub accepted: bool,
    pub reason: String,
    pub correction_translation_m: f64,
    pub correction_yaw_rad: f64,
    pub alignment_tilt_rad: f64,
}

fn pose_yaw(pose: &Pose3d) -> f64 {
    let norm =
        (pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz + pose.qw * pose.qw).sqrt();
    if !norm.is_finite() || norm <= 1e-12 {
        return 0.0;
    }
    let x = pose.qx / norm;
    let y = pose.qy / norm;
    let z = pose.qz / norm;
    let w = pose.qw / norm;
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

fn pose_tilt(pose: &Pose3d) -> f64 {
    let norm =
        (pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz + pose.qw * pose.qw).sqrt();
    if !norm.is_finite() || norm <= 1e-12 {
        return f64::INFINITY;
    }
    let x = pose.qx / norm;
    let y = pose.qy / norm;
    let rotated_z_dot_world_z = (1.0 - 2.0 * (x * x + y * y)).clamp(-1.0, 1.0);
    rotated_z_dot_world_z.acos()
}

fn angle_distance(lhs: f64, rhs: f64) -> f64 {
    let mut delta = (lhs - rhs) % (2.0 * PI);
    if delta > PI {
        delta -= 2.0 * PI;
    } else if delta < -PI {
        delta += 2.0 * PI;
    }
    delta.abs()
}

pub fn evaluate_relocalization_gate(
    config: &RelocalizationGateConfig,
    input: &RelocalizationGateInput,
) -> RelocalizationGateDecision {
    let mut decision = RelocalizationGateDecision::default();
    if !input.converged {
        decision.reason = "relocalization_not_converged".to_owned();
        return decision;
    }
    if !input.fitness.is_finite()
        || input.fitness < 0.0
        || input.fitness > config.max_fitness.max(0.0)
    {
        decision.reason = "relocalization_fitness_rejected".to_owned();
        return decision;
    }
    if input.inliers >= 0 && input.inliers < config.min_inliers.max(0) {
        decision.reason = "relocalization_inliers_rejected".to_owned();
        return decision;
    }
    let min_evaluated_points = config.min_evaluated_points.max(0);
    if input.evaluated_points < 0 && min_evaluated_points > 0 {
        decision.reason = "relocalization_evaluated_points_unavailable".to_owned();
        return decision;
    }
    if input.evaluated_points >= 0 && input.evaluated_points < min_evaluated_points {
        decision.reason = "relocalization_evaluated_points_rejected".to_owned();
        return decision;
    }
    if input.pos_cov_trace.is_nan()
        || (input.pos_cov_trace >= 0.0
            && (!input.pos_cov_trace.is_finite()
                || input.pos_cov_trace > config.max_pos_cov_trace.max(0.0)))
    {
        decision.reason = "relocalization_covariance_rejected".to_owned();
        return decision;
    }
    if !input.candidate_map_odom.is_finite() {
        decision.reason = "relocalization_transform_invalid".to_owned();
        return decision;
    }
    decision.alignment_tilt_rad = pose_tilt(&input.candidate_map_odom);
    if !decision.alignment_tilt_rad.is_finite() {
        decision.reason = "relocalization_transform_invalid".to_owned();
        return decision;
    }
    if decision.alignment_tilt_rad > config.max_alignment_tilt_rad.max(0.0) {
        decision.reason = "relocalization_tilt_rejected".to_owned();
        return decision;
    }
    if config.require_alignment_degeneracy_metrics
        && (input.inliers < 0 || input.evaluated_points < 0 || input.pos_cov_trace < 0.0)
    {
        decision.reason = "relocalization_degeneracy_metrics_unavailable".to_owned();
        return decision;
    }
    if !input.alignment_update {
        decision.accepted = true;
        decision.reason = "accepted".to_owned();
        return decision;
    }
    if !input.current_map_odom.is_finite() {
        decision.reason = "relocalization_current_transform_invalid".to_owned();
        return decision;
    }
    let (ref_pos, cand_pos) = match (input.current_map_body, input.candidate_map_body) {
        (Some(cur), Some(cand)) if cur.is_finite() && cand.is_finite() => (cur, cand),
        _ => (input.current_map_odom, input.candidate_map_odom),
    };
    let dx = cand_pos.x - ref_pos.x;
    let dy = cand_pos.y - ref_pos.y;
    let dz = cand_pos.z - ref_pos.z;
    decision.correction_translation_m = (dx * dx + dy * dy + dz * dz).sqrt();
    decision.correction_yaw_rad = angle_distance(
        pose_yaw(&input.candidate_map_odom),
        pose_yaw(&input.current_map_odom),
    );
    if decision.correction_translation_m > config.max_alignment_translation_m.max(0.0) {
        decision.reason = "relocalization_translation_jump_rejected".to_owned();
        return decision;
    }
    if decision.correction_yaw_rad > config.max_alignment_yaw_rad.max(0.0) {
        decision.reason = "relocalization_yaw_jump_rejected".to_owned();
        return decision;
    }
    decision.accepted = true;
    decision.reason = "accepted".to_owned();
    decision
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_pose(x: f64, yaw: f64, roll: f64, pitch: f64) -> Pose3d {
        let cr = (roll * 0.5).cos();
        let sr = (roll * 0.5).sin();
        let cp = (pitch * 0.5).cos();
        let sp = (pitch * 0.5).sin();
        let cy = (yaw * 0.5).cos();
        let sy = (yaw * 0.5).sin();
        Pose3d {
            x,
            y: 0.0,
            z: 0.0,
            qx: sr * cp * cy - cr * sp * sy,
            qy: cr * sp * cy + sr * cp * sy,
            qz: cr * cp * sy - sr * sp * cy,
            qw: cr * cp * cy + sr * sp * sy,
        }
    }

    #[test]
    fn matches_cpp_relocalization_gate_contract() {
        let config = RelocalizationGateConfig::default();
        let mut initial = RelocalizationGateInput {
            converged: true,
            fitness: 0.1,
            inliers: 100,
            evaluated_points: 100,
            pos_cov_trace: 0.05,
            candidate_map_odom: make_pose(5.0, 1.0, 0.0, 0.0),
            ..RelocalizationGateInput::default()
        };
        assert!(evaluate_relocalization_gate(&config, &initial).accepted);

        initial.candidate_map_odom = make_pose(5.0, 1.0, 0.2, 0.0);
        assert_eq!(
            evaluate_relocalization_gate(&config, &initial).reason,
            "relocalization_tilt_rejected"
        );
        initial.candidate_map_odom = make_pose(5.0, 1.0, 0.0, 0.2);
        assert_eq!(
            evaluate_relocalization_gate(&config, &initial).reason,
            "relocalization_tilt_rejected"
        );
        initial.candidate_map_odom = make_pose(5.0, 1.0, 0.0, 0.0);
        initial.inliers = -1;
        initial.evaluated_points = -1;
        initial.pos_cov_trace = -1.0;
        assert_eq!(
            evaluate_relocalization_gate(&config, &initial).reason,
            "relocalization_evaluated_points_unavailable"
        );

        let mut update = RelocalizationGateInput {
            converged: true,
            fitness: 0.1,
            inliers: 100,
            evaluated_points: 100,
            pos_cov_trace: 0.05,
            alignment_update: true,
            current_map_odom: make_pose(0.0, 0.0, 0.0, 0.0),
            candidate_map_odom: make_pose(0.2, 0.05, 0.0, 0.0),
            current_map_body: None,
            candidate_map_body: None,
        };
        assert!(evaluate_relocalization_gate(&config, &update).accepted);

        update.candidate_map_odom = make_pose(0.2, 0.05, 0.1, 0.0);
        assert_eq!(
            evaluate_relocalization_gate(&config, &update).reason,
            "relocalization_tilt_rejected"
        );
        update.candidate_map_odom = make_pose(0.2, 0.05, 0.0, 0.0);

        update.inliers = -1;
        update.evaluated_points = -1;
        update.pos_cov_trace = -1.0;
        assert_eq!(
            evaluate_relocalization_gate(&config, &update).reason,
            "relocalization_evaluated_points_unavailable"
        );

        update.inliers = 10;
        update.evaluated_points = 100;
        update.pos_cov_trace = 0.05;
        assert_eq!(
            evaluate_relocalization_gate(&config, &update).reason,
            "relocalization_inliers_rejected"
        );

        update.inliers = 100;
        update.evaluated_points = 10;
        assert_eq!(
            evaluate_relocalization_gate(&config, &update).reason,
            "relocalization_evaluated_points_rejected"
        );

        update.evaluated_points = 100;
        update.pos_cov_trace = 2.0;
        assert_eq!(
            evaluate_relocalization_gate(&config, &update).reason,
            "relocalization_covariance_rejected"
        );

        update.pos_cov_trace = 0.05;
        update.evaluated_points = -1;
        let no_degeneracy_config = RelocalizationGateConfig {
            require_alignment_degeneracy_metrics: false,
            ..config
        };
        assert_eq!(
            evaluate_relocalization_gate(&no_degeneracy_config, &update).reason,
            "relocalization_evaluated_points_unavailable"
        );

        update.evaluated_points = 100;
        update.candidate_map_odom = make_pose(2.0, 0.0, 0.0, 0.0);
        assert_eq!(
            evaluate_relocalization_gate(&config, &update).reason,
            "relocalization_translation_jump_rejected"
        );

        update.candidate_map_odom = make_pose(0.1, 0.5, 0.0, 0.0);
        assert_eq!(
            evaluate_relocalization_gate(&config, &update).reason,
            "relocalization_yaw_jump_rejected"
        );
    }

    // Small yaw drift correction far from odom origin must not fail lever-arm map->odom shift.
    #[test]
    fn alignment_gate_uses_body_displacement() {
        let config = RelocalizationGateConfig {
            max_alignment_translation_m: 0.60,
            max_alignment_yaw_rad: 8.0_f64.to_radians(),
            ..RelocalizationGateConfig::default()
        };
        // Robot at x = 50 m in odom; 1 deg yaw correction shifts map->odom origin by ~0.87 m
        // while physical robot body displacement in map is 0.05 m.
        let dyaw = 1.0_f64.to_radians();
        let mut cand_map_odom = make_pose(0.0, dyaw, 0.0, 0.0);
        cand_map_odom.y = -50.0 * dyaw.sin();
        let input = RelocalizationGateInput {
            converged: true,
            fitness: 0.02,
            inliers: 100,
            evaluated_points: 100,
            pos_cov_trace: 0.05,
            alignment_update: true,
            current_map_odom: make_pose(0.0, 0.0, 0.0, 0.0),
            candidate_map_odom: cand_map_odom,
            current_map_body: Some(make_pose(50.0, 0.0, 0.0, 0.0)),
            candidate_map_body: Some(make_pose(50.05, dyaw, 0.0, 0.0)),
        };
        let decision = evaluate_relocalization_gate(&config, &input);
        assert!(decision.accepted, "unexpected reject: {}", decision.reason);
        assert!((decision.correction_translation_m - 0.05).abs() < 1e-6);

        let big_body_jump = RelocalizationGateInput {
            candidate_map_body: Some(make_pose(50.8, dyaw, 0.0, 0.0)),
            ..input
        };
        assert_eq!(
            evaluate_relocalization_gate(&config, &big_body_jump).reason,
            "relocalization_translation_jump_rejected"
        );
    }
}
