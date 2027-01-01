//! Stateless runtime adapter binding `lingtu_nav_core::teleop_avoid` to
//! `NavdConfig`, `NavScene`, and `GeofenceStore`.

use lingtu_nav_core::control::LtNavTwist;
use lingtu_nav_core::esdf_3d::LocalEsdf3d;
use lingtu_nav_core::mppi_3d::Mppi3dController;
use lingtu_nav_core::scan_grid::ScanGridView;
pub use lingtu_nav_core::teleop_avoid::{
    TeleopAvoidConfig, TeleopAvoidOutcome, TeleopAvoidPlanner,
};
use lingtu_nav_core::teleop_avoid::TeleopScene;

use crate::geofence::GeofenceStore;
use crate::navd::{NavScene, NavdConfig};

struct NavSceneAdapter<'a, S: NavScene>(&'a mut S, &'a GeofenceStore);

impl<S: NavScene> TeleopScene for NavSceneAdapter<'_, S> {
    fn map_generation(&self) -> u64 {
        self.0.map_generation()
    }

    fn no_go_revision(&self) -> u64 {
        self.1.no_go_revision()
    }

    fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.0.with_predicted_grid_view(
            robot_pos,
            robot_yaw,
            self.1,
            allow_boundary_departure,
            mono_s,
            f,
        )
    }
}

pub fn teleop_avoid_config(cfg: &NavdConfig, task_speed_limit: Option<f64>) -> TeleopAvoidConfig {
    let safety = cfg.base_safety_config(true, task_speed_limit);
    let sm = cfg.smoother_config();
    TeleopAvoidConfig {
        enabled: cfg.teleop_local_planner && cfg.check_obstacle,
        tick_hz: cfg.tick_hz,
        max_speed_mps: safety.max_speed_mps,
        max_vx_mps: safety.max_vx_mps,
        max_vy_mps: safety.max_vy_mps,
        max_yaw_rate_rad_s: safety.max_yaw_rate,
        min_motion_speed_mps: safety.min_motion_speed_mps,
        recovery_translation_speed_mps: cfg.recovery_translation_speed_mps,
        max_accel_mps2: cfg.max_accel_mps2,
        max_yaw_accel_rad_s2: cfg.max_yaw_accel_rad_s2,
        linear_decel_mps2: sm.x.deceleration.min(sm.y.deceleration),
        yaw_decel_rad_s2: sm.yaw.deceleration,
        heading_align_enter_rad: cfg.heading_align_enter_rad,
        heading_align_exit_rad: cfg.heading_align_exit_rad,
        goal_height_tolerance_m: cfg.goal_height_tolerance_m,
        support_height_m: cfg.effective_support_height_m(),
        turn_half_extents_m: cfg.turn_half_extents_m,
        actuator: cfg.mppi_config(cfg.goal_reached_m, None).actuator,
    }
}

#[allow(clippy::too_many_arguments)]
pub fn assist_nav_scene_pitched<S: NavScene>(
    planner: &mut TeleopAvoidPlanner,
    op_cmd: LtNavTwist,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    measured: LtNavTwist,
    measured_valid: bool,
    mono_s: f64,
    cfg: &NavdConfig,
    scene: &mut S,
    geofence: &GeofenceStore,
    task_speed_limit: Option<f64>,
    mppi: &mut Mppi3dController,
    esdf: &mut LocalEsdf3d,
) -> TeleopAvoidOutcome {
    let teleop_cfg = teleop_avoid_config(cfg, task_speed_limit);
    let mut adapter = NavSceneAdapter(scene, geofence);
    planner.assist_pitched_with_config(
        op_cmd, pos, yaw, pose_pitch, measured, measured_valid, mono_s, &teleop_cfg, &mut adapter,
        mppi, esdf,
    )
}

#[cfg(test)]
mod tests;
