//! Pure-Rust navigation daemon core components:
//! - `NavdConfig`: CLI and environment configuration (`navd::config`)
//! - `OperatorAuthority`: lease-based teleop claim/hold/release + deadman/freshness gating
//! - `ObstacleScene3D`: 3D `LocalObstacleMap` + `ScanGrid` + `evaluate_final_safety_with_grid`
//! - `GlobalPlanWorker`: async background `PlannerSession` (TopoNav3D + `.nav/` cache)
//! - `ExecutionGrid`: A* corridor planner over live `ExplorationExecutionGrid` (`navd::execution_grid`)
//! - `ActiveRoute`: active waypoint polyline and heading-alignment state

use std::collections::{HashMap, VecDeque};
#[cfg(test)]
use std::f64::consts::PI;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering as AtomicOrdering};
use std::sync::mpsc::{self, Receiver, Sender, SyncSender};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use lingtu_map_core_rs::terrain_semantics::{CombinedTerrainSemantics, TerrainCostParams};
use lingtu_toponav::planner::{LtTopoExternalBlockedRegion, LtTopoPlannerConfig};
#[cfg(test)]
use lingtu_toponav::session::default_planner_config;
use lingtu_toponav::session::{
    MapIdentity as TopoMapIdentity, ObservedClearColumn, PlanRequest as TopoPlanRequest,
    PlanResult as TopoPlanResult, PlannerSession, TemporaryOverlay,
};
use lingtu_toponav::{LtTopoMetricRegion, LtTopoPoint, LtTopoPose};
use lingtu_nav_client::client::now_header;
use lingtu_nav_core::control::{
    evaluate_final_safety_with_grid_pitched, linear_speed, LtNavCmdSafetyDecision,
    LtNavFinalEvalInput, LtNavFinalSafetyParams, LtNavTwist,
};
use lingtu_nav_core::dyn_astar::{search_pool_size, DynAStar, LT_SCAN_ASTAR_SUCCESS};
use lingtu_nav_core::local_map::{LocalMapConfig, LocalMapMeta, LocalObstacleMap};
use lingtu_nav_core::motion_layer::{
    LtMotionLayerConfig, LtSensorOrigin, MotionLayer, DYNAMIC_PREDICTION_HORIZON_S,
};
use lingtu_nav_core::nav_fsm::NavOverlay;
use lingtu_nav_core::scan_grid::{
    BodyProfile3d, LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid, ScanGridView,
};
use lingtu_nav_core::surface_classify::{LocalSurfaceClassifier, LocalSurfaceConfig};
use lingtu_nav_sensors::transform::RigidTransform;
use lingtu_zenoh_bus::generated::{enums, messages as msg};

use crate::geofence::GeofenceStore;

mod config;
mod execution_grid;
mod gates;
mod scene;
#[cfg(test)]
mod tests;

pub use config::*;
pub use execution_grid::*;
pub use gates::*;
pub use scene::*;

pub const SEGMENT_CMD_EXECUTE: i32 = 1;
pub const SEGMENT_CMD_CANCEL: i32 = 2;
pub const SEGMENT_STATE_ACCEPTED: i32 = 1;
pub const SEGMENT_STATE_EXECUTING: i32 = 2;
pub const SEGMENT_STATE_REACHED: i32 = 3;
pub const SEGMENT_STATE_FAILED: i32 = 4;
pub const SEGMENT_STATE_CANCELLED: i32 = 5;
pub const SEGMENT_STATE_STALE_BINDING: i32 = 6;

pub fn parse_control_mode(raw: &str) -> Result<i32, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "autonomy" | "autonomous" | "nav" => Ok(enums::NavigationControlMode::AUTONOMY),
        "teleop" => Ok(enums::NavigationControlMode::TELEOP),
        "teleop_avoid" => Ok(enums::NavigationControlMode::TELEOP_AVOID),
        _ => Err(format!("invalid control mode '{raw}': expects autonomy, teleop, or teleop_avoid")),
    }
}

pub fn control_mode_name(mode: i32) -> &'static str {
    match mode {
        enums::NavigationControlMode::AUTONOMY => "autonomy",
        enums::NavigationControlMode::TELEOP => "teleop",
        enums::NavigationControlMode::TELEOP_AVOID => "teleop_avoid",
        _ => "unknown",
    }
}

/// Physical RC (`yunzhuo:*`) unconditionally outranks software teleop clients (`web:*`, API).
pub fn operator_source_priority(source_id: &str) -> u8 {
    let lower = source_id.trim().to_ascii_lowercase();
    if lower.starts_with("yunzhuo:") || lower == "yunzhuo" { 2 } else { 1 }
}

#[derive(Default)]
pub struct OperatorAuthority {
    pub active_source_id: String,
    pub active_source_epoch: u64,
    pub has_authority: bool,
    pub holding: bool,
    pub lease_deadline_s: f64,
    pub last_sample_seq: u64,
    pub admitted_seq: u64,
    pub last_sample_at_s: f64,
    pub sample_budget_s: f64,
    pub has_sample: bool,
    pub sample_deadman: bool,
    pub sample_manual_mode: bool,
    pub sample_twist: LtNavTwist,
    pub authority_reason: String,
    pub input_gate_reason: String,
}

impl OperatorAuthority {
    pub fn handle_control(
        &mut self,
        req: &msg::OperatorMotionControl,
        now_s: f64,
        control_mode: i32,
        allow_autonomy_takeover: bool,
        estop: bool,
        final_output_seq: u64,
    ) -> msg::OperatorMotionAck {
        if self.has_authority && now_s > self.lease_deadline_s {
            self.clear("lease_expired");
        }
        let (accepted, reason) = if req.source_id.trim().is_empty() {
            (false, "empty_source_id".to_owned())
        } else {
            match req.action {
                enums::OperatorMotionAction::CLAIM => {
                    if estop {
                        (false, "estop_active".to_owned())
                    } else if control_mode == enums::NavigationControlMode::AUTONOMY && !allow_autonomy_takeover {
                        (false, "autonomy_takeover_disabled".to_owned())
                    } else {
                        let active_lease = self.has_authority && now_s < self.lease_deadline_s;
                        let same_source = self.active_source_id == req.source_id;
                        let (req_prio, active_prio) = (
                            operator_source_priority(&req.source_id),
                            operator_source_priority(&self.active_source_id),
                        );
                        let explicit_takeover = req.reason == "takeover" || req.request_id.contains(":takeover:");
                        let peer_handoff = !same_source && req_prio == active_prio && (self.is_stationary(now_s) || explicit_takeover);
                        let higher_prio = !same_source && req_prio > active_prio;
                        let blocked = active_lease
                            && ((same_source && req.source_epoch < self.active_source_epoch)
                                || (!same_source && !higher_prio && !peer_handoff));
                        if blocked {
                            (false, format!("authority_held_by:{}", self.active_source_id))
                        } else {
                            let ttl_ms = if req.lease_ttl_ms == 0 { 1500 } else { req.lease_ttl_ms.clamp(100, 60_000) };
                            if !self.has_authority || !same_source || self.active_source_epoch != req.source_epoch {
                                self.clear_sample();
                            }
                            self.active_source_id = req.source_id.clone();
                            self.active_source_epoch = req.source_epoch;
                            self.has_authority = true;
                            self.holding = false;
                            self.lease_deadline_s = now_s + (ttl_ms as f64) * 1e-3;
                            self.admitted_seq = req.source_sequence;
                            let claim_reason = if active_lease && higher_prio { "preempted_by_higher_priority" } else { "claimed" };
                            self.authority_reason = claim_reason.to_owned();
                            (true, claim_reason.to_owned())
                        }
                    }
                }
                enums::OperatorMotionAction::HOLD => {
                    if self.matches_active(&req.source_id, req.source_epoch) {
                        self.holding = true;
                        self.sample_twist = LtNavTwist::default();
                        if req.lease_ttl_ms > 0 {
                            self.lease_deadline_s = now_s + (req.lease_ttl_ms.clamp(100, 60_000) as f64) * 1e-3;
                        }
                        self.admitted_seq = req.source_sequence;
                        self.authority_reason = "holding".to_owned();
                        (true, "holding".to_owned())
                    } else if !self.has_authority && req.lease_ttl_ms == 0 {
                        self.admitted_seq = req.source_sequence;
                        (true, "hold_no_motion".to_owned())
                    } else if !self.has_authority {
                        (false, "lease_expired".to_owned())
                    } else {
                        (false, "not_authority_owner".to_owned())
                    }
                }
                enums::OperatorMotionAction::RELEASE => {
                    if !self.has_authority || self.matches_active(&req.source_id, req.source_epoch) {
                        self.clear("released");
                        self.admitted_seq = req.source_sequence;
                        (true, "released".to_owned())
                    } else {
                        (false, "not_authority_owner".to_owned())
                    }
                }
                _ => (false, "unknown_operator_action".to_owned()),
            }
        };
        msg::OperatorMotionAck {
            header: now_header("map"),
            source_id: req.source_id.clone(),
            source_epoch: req.source_epoch,
            source_sequence: req.source_sequence,
            request_id: req.request_id.clone(),
            action: req.action,
            accepted,
            reason,
            accepted_sequence: self.admitted_seq,
            final_output_sequence: final_output_seq,
        }
    }

    pub fn handle_sample(
        &mut self,
        sample: &msg::OperatorMotionSample,
        now_s: f64,
        default_budget_s: f64,
        estop: bool,
    ) {
        if estop
            || !self.matches_active(&sample.source_id, sample.source_epoch)
            || (sample.source_sequence < self.last_sample_seq && self.has_sample)
        {
            return;
        }
        let (vx, vy, wz) = (sample.velocity.linear.x, sample.velocity.linear.y, sample.velocity.angular.z);
        if !(vx.is_finite() && vy.is_finite() && wz.is_finite()) {
            return;
        }
        self.last_sample_seq = sample.source_sequence;
        self.last_sample_at_s = now_s;
        self.sample_budget_s = if sample.freshness_budget_ms > 0 {
            (sample.freshness_budget_ms as f64 * 1e-3).clamp(0.05, 5.0)
        } else {
            default_budget_s.max(0.1)
        };
        self.has_sample = true;
        self.sample_deadman = sample.deadman;
        self.sample_manual_mode = sample.manual_mode;
        self.sample_twist = LtNavTwist { vx, vy, wz };
        if now_s < self.lease_deadline_s {
            self.lease_deadline_s = self.lease_deadline_s.max(now_s + self.sample_budget_s + 0.5);
        }
    }

    fn clear_sample(&mut self) {
        self.has_sample = false;
        self.last_sample_seq = 0;
        self.last_sample_at_s = 0.0;
        self.sample_deadman = false;
        self.sample_manual_mode = false;
        self.sample_twist = LtNavTwist::default();
    }

    pub fn clear(&mut self, reason: &str) {
        self.has_authority = false;
        self.holding = false;
        self.clear_sample();
        self.authority_reason = reason.to_owned();
        self.input_gate_reason = reason.to_owned();
    }

    pub fn evaluate(&mut self, now_s: f64) -> Option<(LtNavTwist, bool)> {
        if !self.has_authority {
            self.input_gate_reason = "no_authority".to_owned();
            return None;
        }
        if now_s > self.lease_deadline_s {
            self.clear("lease_expired");
            return None;
        }
        let reason = if self.holding {
            "holding"
        } else if !self.has_sample {
            "waiting_sample"
        } else if now_s - self.last_sample_at_s > self.sample_budget_s {
            "sample_stale"
        } else if !self.sample_deadman {
            "deadman_released"
        } else {
            self.input_gate_reason = "active".to_owned();
            return Some((self.sample_twist, self.sample_manual_mode));
        };
        self.input_gate_reason = reason.to_owned();
        Some((LtNavTwist::default(), false))
    }

    pub fn status_msg(
        &self,
        teleop_out: LtNavTwist,
        final_out: LtNavTwist,
        final_output_seq: u64,
    ) -> msg::OperatorMotionStatus {
        msg::OperatorMotionStatus {
            header: now_header("map"),
            active_source_id: self.active_source_id.clone(),
            active_source_epoch: self.active_source_epoch,
            has_active_authority: self.has_authority,
            holding: self.holding,
            has_active_sample: self.has_sample,
            last_sample_sequence: self.last_sample_seq,
            admitted_sequence: self.admitted_seq,
            final_output_sequence: final_output_seq,
            authority_reason: self.authority_reason.clone(),
            input_gate_reason: self.input_gate_reason.clone(),
            teleop_output: twist_to_msg(teleop_out),
            final_cmd_vel: twist_to_msg(final_out),
        }
    }

    fn is_stationary(&self, now_s: f64) -> bool {
        self.holding
            || !self.has_sample
            || !self.sample_deadman
            || (now_s - self.last_sample_at_s > self.sample_budget_s)
            || (self.sample_twist.vx.abs() <= 1e-6 && self.sample_twist.vy.abs() <= 1e-6 && self.sample_twist.wz.abs() <= 1e-6)
    }

    fn matches_active(&self, source_id: &str, source_epoch: u64) -> bool {
        self.has_authority && self.active_source_id == source_id && self.active_source_epoch == source_epoch
    }
}

#[derive(Clone, Debug, Default)]
pub struct ActiveRoute {
    pub waypoints: Vec<[f64; 3]>,
    pub aligning_heading: bool,
    pub last_heading_error_rad: f64,
}

pub fn flatten_path_xyz(pts: &[[f64; 3]]) -> Vec<f64> {
    let mut flat = Vec::with_capacity(pts.len() * 3);
    for p in pts {
        flat.extend_from_slice(p);
    }
    flat
}

impl ActiveRoute {
    pub fn set_path(&mut self, waypoints: Vec<[f64; 3]>) {
        self.waypoints = waypoints;
        self.aligning_heading = false;
        self.last_heading_error_rad = 0.0;
    }

    pub fn clear(&mut self) {
        self.waypoints.clear();
        self.aligning_heading = false;
        self.last_heading_error_rad = 0.0;
    }

    pub fn has_path(&self) -> bool { !self.waypoints.is_empty() }
    pub fn waypoints_flat_xyz(&self) -> Vec<f64> { flatten_path_xyz(&self.waypoints) }
}

pub use lingtu_nav_client::client::{
    now_boottime_ns, optional_yaw_from_quat, read_host_boot_id, yaw_from_quat,
};
pub use lingtu_nav_core::scan_grid::normalize_angle;

#[inline]
pub fn twist_to_msg(t: LtNavTwist) -> msg::Twist {
    msg::Twist {
        linear: msg::Vector3 { x: t.vx, y: t.vy, z: 0.0 },
        angular: msg::Vector3 { x: 0.0, y: 0.0, z: t.wz },
    }
}

pub fn build_path_msg(points: &[[f64; 3]], frame_id: &str) -> msg::Path {
    let header = now_header(frame_id);
    let poses = points
        .iter()
        .map(|p| msg::PoseStamped {
            header: header.clone(),
            pose: msg::Pose {
                position: msg::Point { x: p[0], y: p[1], z: p[2] },
                orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
        })
        .collect();
    msg::Path { header, poses }
}

pub fn load_estop_latch(path: Option<&Path>) -> bool {
    path.is_some_and(Path::exists)
}

pub(crate) fn sync_parent_dir(path: &Path) {
    #[cfg(unix)]
    if let Some(parent) = path.parent() {
        if let Ok(dir) = fs::File::open(parent) {
            let _ = dir.sync_all();
        }
    }
    #[cfg(not(unix))]
    let _ = path;
}

pub fn save_estop_latch(path: Option<&Path>, active: bool) {
    let Some(p) = path else { return };
    if active {
        if let Some(parent) = p.parent() {
            if let Err(err) = fs::create_dir_all(parent) {
                eprintln!("navd: failed to create estop latch dir {}: {err}", parent.display());
                return;
            }
        }
        let tmp = p.with_extension("tmp");
        let write_res = (|| -> std::io::Result<()> {
            use std::io::Write;
            let mut f = fs::File::create(&tmp)?;
            f.write_all(b"estop=1\n")?;
            f.sync_data()?;
            fs::rename(&tmp, p)
        })();
        if let Err(err) = write_res {
            eprintln!("navd: failed to persist estop latch {}: {err}", p.display());
            let _ = fs::remove_file(&tmp);
            return;
        }
        sync_parent_dir(p);
    } else if p.exists() {
        if let Err(err) = fs::remove_file(p) {
            eprintln!("navd: failed to clear estop latch {}: {err}", p.display());
            return;
        }
        sync_parent_dir(p);
    }
}

#[allow(clippy::too_many_arguments)]
pub fn build_final_eval_input(
    cfg: &NavdConfig,
    control_mode: i32,
    has_route: bool,
    operator_takeover: bool,
    manual_mode: bool,
    has_no_go: bool,
    cmd: LtNavTwist,
    measured: LtNavTwist,
    measured_valid: bool,
    pose: Option<([f64; 3], f64)>,
    task_speed_limit: Option<f64>,
    recovery_escaping: bool,
) -> LtNavFinalEvalInput {
    let is_autonomy = control_mode == enums::NavigationControlMode::AUTONOMY;
    let base_safety = cfg.base_safety_config(!is_autonomy || operator_takeover, task_speed_limit);
    let sm = cfg.smoother_config();
    let (pose_pos, pose_yaw, has_pose) = pose.map_or(([0.0; 3], 0.0, 0), |(p, y)| (p, y, 1));
    LtNavFinalEvalInput {
        params: LtNavFinalSafetyParams {
            active_max_speed_mps: base_safety.max_speed_mps,
            teleop_cmd_max_age_s: if is_autonomy && !operator_takeover {
                cfg.teleop_cmd_max_age_s.min(0.20)
            } else {
                cfg.teleop_cmd_max_age_s
            },
            tick_hz: cfg.tick_hz,
            smoother_x_decel: sm.x.deceleration,
            smoother_y_decel: sm.y.deceleration,
            is_autonomy: u8::from(is_autonomy),
            has_route: u8::from(has_route),
            operator_takeover: u8::from(operator_takeover),
            is_scan_backend: 1,
            check_obstacle: u8::from(cfg.check_obstacle),
            has_no_go_regions: u8::from(has_no_go),
            manual_mode: u8::from(manual_mode),
            teleop_local_planner: u8::from(cfg.teleop_local_planner),
            enforce_autonomy_braking: 0,
        },
        base_safety,
        command: cmd,
        measured,
        pose_pos,
        pose_yaw,
        yaw_decel: sm.yaw.deceleration,
        recovery_translation_speed_mps: cfg.recovery_translation_speed_mps,
        has_pose,
        measured_velocity_valid: u8::from(measured_valid),
        recovery_escaping: u8::from(recovery_escaping),
        _pad: [0; 5],
    }
}

pub fn fsm_overlay_to_topo(ov: &NavOverlay) -> TemporaryOverlay {
    TemporaryOverlay {
        revision: ov.revision,
        frame_epoch: ov.frame_epoch,
        obstacle_generation: ov.obstacle_generation,
        blocked_regions: ov
            .blocked_regions
            .iter()
            .map(|r| LtTopoExternalBlockedRegion {
                center: LtTopoPoint { x: r.center_x, y: r.center_y, z: r.center_z },
                radius_xy_m: r.radius_xy_m,
                min_z: r.min_z,
                max_z: r.max_z,
            })
            .collect(),
    }
}

pub fn topo_pose(pos: [f64; 3], yaw: f64) -> LtTopoPose {
    LtTopoPose { point: LtTopoPoint { x: pos[0], y: pos[1], z: pos[2] }, yaw, has_yaw: 1 }
}

pub fn is_tf_jump(prev: &RigidTransform, next: &RigidTransform) -> bool {
    is_tf_jump_at_body(prev, next, None)
}

pub use lingtu_nav_sensors::transform::{is_tf_jump_at_body, is_tf_jump_thresh};
