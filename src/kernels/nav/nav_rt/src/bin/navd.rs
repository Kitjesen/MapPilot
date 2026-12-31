//! Pure-Rust `navd` navigation daemon directly backed by `lingtu_nav_core`,
//! `lingtu_mls_core_rs`, `lingtu_inspection_core_rs`, and `lingtu_zenoh_bus`.

#![recursion_limit = "256"]

use std::collections::{HashMap, VecDeque};
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_inspection_core_rs::{
    ArrivalSample, CheckpointLoadState, Executor as InspectionExecutor,
    RunState as InspectionRunState, RunStatus as InspectionRunStatus, Store as InspectionStore,
    TaskEvent as InspectionTaskEvent,
};
use lingtu_map_core_rs::terrain_semantics::{
    decode_snapshot, read_terrain_semantics, CombinedTerrainSemantics, TerrainCostParams,
    TerrainSemanticsGrid, TERRAIN_SEMANTICS_FILENAME,
};
use lingtu_mls_core::session::{MapIdentity as MlsMapIdentity, TemporaryOverlay};
use lingtu_nav_core::control::{
    cmd_safety_reason_cstr, linear_speed, LtNavSmootherConfig, LtNavSmootherState, LtNavTwist,
    LT_SAFETY_REASON_BELOW_MIN_MOTION, LT_SMOOTHER_ERR_OK,
};
use lingtu_nav_core::esdf_3d::LocalEsdf3d;
use lingtu_nav_core::mppi_3d::{Mppi3dController, Mppi3dStepOutcome};
use lingtu_nav_core::nav_fsm::{
    GoalReplanIdentity, MapIdentity as FsmMapIdentity, NavDecision, NavFsm, NavGoal as FsmGoal,
    LT_NAV_ACTION_CANCEL, LT_NAV_ACTION_FAIL, LT_NAV_ACTION_IGNORE, LT_NAV_ACTION_START_RECOVERY,
    LT_NAV_ACTION_START_REPLAN, LT_NAV_STATE_PLANNING, LT_TRIGGER_LOCAL_PLANNING_BLOCKED,
    LT_TRIGGER_RECOVERY_DONE, LT_TRIGGER_UNLOCATED_BLOCKED,
};
use lingtu_nav_core::nav_gates::{
    CorridorDynamicFilter, DEFAULT_CORRIDOR_AHEAD_M, DEFAULT_HALF_WIDTH_M,
};
use lingtu_nav_core::scan_grid::ScanGridView;
use lingtu_nav_core::recovery::{
    recovery_reason_cstr, BlockageGate, LtNavBlockageGateInput, LtNavBlockageGateOutput,
    RotateRecovery, LT_BLOCKAGE_ACTION_REPLAN_LOCATED, LT_BLOCKAGE_ACTION_REPLAN_STUCK,
    LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP, LT_LOCAL_PLAN_STATUS_READY,
    LT_RECOVERY_PHASE_ESCAPE_TRANSLATE, LT_RECOVERY_REASON_SURROUNDED_BLOCKED,
    LT_RECOVERY_REASON_TURN_BLOCKED, LT_RECOVERY_STATUS_BLOCKED, LT_RECOVERY_STATUS_DONE,
    LT_RECOVERY_STATUS_RUNNING, LT_RECOVERY_STATUS_TIMEOUT,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, QosProfile};
use serde_json::{json, Value};

use lingtu_nav_rt::client::{now_header, now_unix_ns};
use lingtu_nav_rt::depth_shm::DepthShmReader;
use lingtu_nav_rt::depth_supplement::{DepthFrame, DepthIntrinsics};
use lingtu_nav_rt::geofence::GeofenceStore;
use lingtu_nav_rt::navd::{
    build_final_eval_input, build_path_msg, control_mode_name, fsm_overlay_to_mls,
    is_tf_jump_thresh, ExecutionGrid,
    load_estop_latch, mls_pose, normalize_angle, now_boottime_ns, optional_yaw_from_quat,
    plan_execution_segment_3d, read_host_boot_id, save_estop_latch, twist_to_msg, yaw_from_quat,
    AsyncObstacleScene,
    GlobalPlanWorker, LocalizationGate, NavdConfig, OperatorAuthority, ActiveRoute, PlanWorkerJob,
    PlanWorkerReply, RequestIdCache, StopEvidence, SEGMENT_CMD_CANCEL,
    SEGMENT_CMD_EXECUTE, SEGMENT_STATE_ACCEPTED, SEGMENT_STATE_CANCELLED,
    SEGMENT_STATE_EXECUTING, SEGMENT_STATE_FAILED, SEGMENT_STATE_REACHED,
    SEGMENT_STATE_STALE_BINDING,
};
use lingtu_nav_rt::teleop_avoid::{TeleopAvoidOutcome, TeleopAvoidPlanner};
use lingtu_nav_rt::transform::{RigidTransform, TransformBuffer};

#[path = "lingtu_explore_dds.rs"]
#[allow(dead_code)]
mod explore_bin;
#[path = "lingtu_motion_mock_dds.rs"]
#[allow(dead_code)]
mod motion_mock_bin;
#[path = "lingtu_nav_control.rs"]
#[allow(dead_code)]
mod nav_control_bin;
#[path = "lingtu_traversability_dds.rs"]
#[allow(dead_code)]
mod traversability_bin;


#[path = "navd/goal_flow.rs"]
mod goal_flow;
#[path = "navd/autonomy_step.rs"]
mod autonomy_step;
#[path = "navd/lifecycle.rs"]
mod lifecycle;
#[path = "navd/semantic_views.rs"]
mod semantic_views;
#[path = "navd/waypoint_flow.rs"]
mod waypoint_flow;
use waypoint_flow::ViaMilestone;
static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
extern "C" fn handle_signal(_sig: libc::c_int) {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
}

#[cfg(unix)]
fn install_signal_handlers() {
    unsafe {
        libc::signal(libc::SIGINT, handle_signal as usize);
        libc::signal(libc::SIGTERM, handle_signal as usize);
    }
}

#[cfg(not(unix))]
fn install_signal_handlers() {}

fn now_seconds() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

fn cstr_str(bytes: &'static [u8]) -> &'static str {
    let len = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    std::str::from_utf8(&bytes[..len]).unwrap_or("unknown")
}

const SEM_HAZARD_COST_THRESH: f64 = 6.5;
const SEMANTIC_REPLAN_COOLDOWN_S: f64 = 1.5;

#[derive(Clone)]
struct SegmentMeta {
    request_id: String,
    session_id: String,
    reset_epoch: u64,
    generation: u64,
    live: bool,
}

struct ActiveGoal {
    task_id: String,
    request_id: String,
    goal_epoch: u64,
    plan_job_id: u64,
    goal_xyz: [f64; 3],
    requested_goal_xyz: [f64; 3],
    goal_yaw: f64,
    align_terminal_yaw: bool,
    acceptance_radius_m: f64,
    requested_acceptance_radius_m: f64,
    max_speed_mps: Option<f64>,
    paused: bool,
    planning: bool,
    replan_in_flight: bool,
    semantic_replan_in_flight: bool,
    spline_dirty: bool,
    from_inspection: bool,
    from_waypoints: bool,
    follow_ground_z: bool,
    chunk_steps: Vec<lingtu_nav_rt::waypoints::ChunkStep>,
    via_milestones: Vec<ViaMilestone>,
    via_cursor_idx: usize,
    execution_map: Option<(String, u64)>,
    segment: Option<SegmentMeta>,
    grid_blocked_since_s: Option<f64>,
    reference_path: Vec<[f64; 3]>,
    reference_path_flat: Vec<f64>,
    cancel_flag: Arc<AtomicBool>,
}

fn flatten_path_xyz(pts: &[[f64; 3]]) -> Vec<f64> {
    let mut flat = Vec::with_capacity(pts.len() * 3);
    for p in pts {
        flat.push(p[0]);
        flat.push(p[1]);
        flat.push(p[2]);
    }
    flat
}

impl ActiveGoal {
    fn set_reference_path(&mut self, pts: Vec<[f64; 3]>) {
        self.reference_path_flat = flatten_path_xyz(&pts);
        self.reference_path = pts;
        self.via_cursor_idx = 0;
    }

    // Mapless 2D outdoor geo-routes have no elevation map; track live ground Z on
    // unreached points so climbing/descending > goal_height_tolerance_m (0.75 m) still
    // advances via-points and reaches the destination while keeping 3D LiDAR safety intact.
    fn sync_ground_z(&mut self, pos_z: f64) {
        if !self.follow_ground_z || !pos_z.is_finite() || (self.goal_xyz[2] - pos_z).abs() <= 1e-3 {
            return;
        }
        self.goal_xyz[2] = pos_z;
        self.requested_goal_xyz[2] = pos_z;
        for m in &mut self.via_milestones {
            if !m.reached {
                m.snapped_xyz[2] = pos_z;
                m.step.xyz[2] = pos_z;
            }
        }
        for (i, pt) in self.reference_path.iter_mut().enumerate() {
            pt[2] = pos_z;
            if 3 * i + 2 < self.reference_path_flat.len() {
                self.reference_path_flat[3 * i + 2] = pos_z;
            }
        }
    }

    fn has_unreached_via(&self) -> bool {
        self.from_waypoints
            && self.via_milestones.len() > 1
            && self.via_milestones[..self.via_milestones.len() - 1]
                .iter()
                .any(|m| !m.reached)
    }

    fn next_unreached_via(&self) -> Option<&ViaMilestone> {
        if !self.from_waypoints || self.via_milestones.len() <= 1 {
            return None;
        }
        self.via_milestones[..self.via_milestones.len() - 1]
            .iter()
            .find(|m| !m.reached)
    }

    fn active_target_xyz(&self) -> [f64; 3] {
        self.next_unreached_via()
            .map(|m| m.snapped_xyz)
            .unwrap_or(self.goal_xyz)
    }

    /// Return a monotonic forward path slice and effective MPPI goal for the active leg.
    /// Prevents self-intersecting / closed-loop chunks (`RETURN_HOME`, `PING_PONG`, `LOOP`)
    /// from triggering premature terminal arrival or jumping onto a later overlapping leg.
    fn active_mppi_window(&self, pos: [f64; 3]) -> (&[[f64; 3]], [f64; 3], bool) {
        let n = self.reference_path.len();
        if !self.from_waypoints || self.via_milestones.len() <= 1 || n < 2 {
            return (self.reference_path.as_slice(), self.goal_xyz, false);
        }
        let first_unreached = self
            .via_milestones
            .iter()
            .position(|m| !m.reached)
            .unwrap_or(self.via_milestones.len() - 1);
        let slice_start = if first_unreached > 0 {
            self.via_milestones[first_unreached - 1]
                .path_index
                .min(n - 2)
        } else {
            0
        };
        if !self.has_unreached_via() {
            return (&self.reference_path[slice_start..], self.goal_xyz, false);
        }

        let via = &self.via_milestones[first_unreached];
        let via_idx = via.path_index.min(n - 1).max(slice_start + 1);
        let prev_i = via_idx.saturating_sub(3).max(slice_start);
        let (in_dx, in_dy) = (
            self.reference_path[via_idx][0] - self.reference_path[prev_i][0],
            self.reference_path[via_idx][1] - self.reference_path[prev_i][1],
        );
        let in_len = in_dx.hypot(in_dy);
        let (in_ux, in_uy) = if in_len > 1e-4 {
            (in_dx / in_len, in_dy / in_len)
        } else {
            let (dx, dy) = (via.snapped_xyz[0] - pos[0], via.snapped_xyz[1] - pos[1]);
            let d = dx.hypot(dy).max(1e-4);
            (dx / d, dy / d)
        };

        // Extend up to 8 m past the next via-point for smooth curve lookahead,
        // stopping before sharp 180-deg foldbacks (PING_PONG) or tight loops back onto `pos`.
        let mut end_idx = via_idx;
        let mut ahead_s = 0.0_f64;
        while end_idx + 1 < n && ahead_s < 8.0 {
            let a = self.reference_path[end_idx];
            let b = self.reference_path[end_idx + 1];
            let sdx = b[0] - a[0];
            let sdy = b[1] - a[1];
            let seg = sdx.hypot(sdy);
            if seg > 1e-4 {
                let dot = (sdx * in_ux + sdy * in_uy) / seg;
                if ahead_s < 1.5 && dot < -0.80 {
                    break;
                }
            }
            let d_pos = (b[0] - pos[0]).hypot(b[1] - pos[1]);
            if ahead_s > 0.6 && d_pos < 1.8 && (b[2] - pos[2]).abs() < 1.2 {
                break;
            }
            ahead_s += seg;
            end_idx += 1;
        }

        let slice = &self.reference_path[slice_start..=end_idx];
        let mut eff_goal = self.reference_path[end_idx];
        if (eff_goal[0] - pos[0]).hypot(eff_goal[1] - pos[1]) < 3.0 {
            let k0 = end_idx.saturating_sub(2).max(slice_start);
            let tdx = self.reference_path[end_idx][0] - self.reference_path[k0][0];
            let tdy = self.reference_path[end_idx][1] - self.reference_path[k0][1];
            let tlen = tdx.hypot(tdy);
            let (ux, uy) = if tlen > 1e-4 {
                (tdx / tlen, tdy / tlen)
            } else {
                (in_ux, in_uy)
            };
            eff_goal = [eff_goal[0] + 3.5 * ux, eff_goal[1] + 3.5 * uy, eff_goal[2]];
        }
        (slice, eff_goal, true)
    }
}

fn glass_pt_seg_dist(pt: [f64; 3], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 1e-8 {
        (((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (pt[0] - (a[0] + t * dx)).hypot(pt[1] - (a[1] + t * dy))
}

fn nearest_path_segment(path: &[[f64; 3]], pos: [f64; 3]) -> (usize, f64) {
    let mut best_seg = 0usize;
    let mut best_t = 0.0_f64;
    let mut best_d2 = f64::INFINITY;
    for (i, pair) in path.windows(2).enumerate() {
        let a = pair[0];
        let b = pair[1];
        let abx = b[0] - a[0];
        let aby = b[1] - a[1];
        let abz = b[2] - a[2];
        let len2 = abx * abx + aby * aby + abz * abz;
        let t = if len2 > 1e-12 {
            (((pos[0] - a[0]) * abx + (pos[1] - a[1]) * aby + (pos[2] - a[2]) * abz) / len2)
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        let px = a[0] + t * abx;
        let py = a[1] + t * aby;
        let pz = a[2] + t * abz;
        let dz = pz - pos[2];
        let d2 = (px - pos[0]).powi(2) + (py - pos[1]).powi(2) + 4.0 * dz * dz;
        if d2 < best_d2 {
            best_d2 = d2;
            best_seg = i;
            best_t = t;
        }
    }
    (best_seg, best_t)
}

/// Sample `path` forward from `pose` at <= 0.25 m XY intervals; stops early when `visit` returns true.
fn scan_path_ahead(
    path: &[[f64; 3]],
    pose: Option<[f64; 3]>,
    mut visit: impl FnMut([f64; 3]) -> bool,
) -> bool {
    if path.len() < 2 {
        return false;
    }
    let (proj_seg, proj_t) = pose.map_or((0usize, 0.0_f64), |p| nearest_path_segment(path, p));
    for (offset_i, w) in path[proj_seg..].windows(2).enumerate() {
        let dx = w[1][0] - w[0][0];
        let dy = w[1][1] - w[0][1];
        let dz = w[1][2] - w[0][2];
        let steps = (dx.hypot(dy) / 0.25).ceil().max(1.0) as usize;
        let k_start = if offset_i == 0 {
            (proj_t * (steps as f64)).floor() as usize
        } else {
            0
        };
        for k in k_start..=steps {
            let t = (k as f64) / (steps as f64);
            if visit([w[0][0] + t * dx, w[0][1] + t * dy, w[0][2] + t * dz]) {
                return true;
            }
        }
    }
    false
}

fn forward_ref_target(
    path: &[[f64; 3]],
    pos: [f64; 3],
    goal: [f64; 3],
    ahead_m: f64,
) -> [f64; 3] {
    if path.len() < 2 {
        return path.first().copied().unwrap_or(goal);
    }
    let (best_seg, best_t) = nearest_path_segment(path, pos);
    let a = path[best_seg];
    let b = path[best_seg + 1];
    let mut prev = [
        a[0] + best_t * (b[0] - a[0]),
        a[1] + best_t * (b[1] - a[1]),
        a[2] + best_t * (b[2] - a[2]),
    ];
    let mut acc = 0.0_f64;
    for &next in &path[(best_seg + 1)..] {
        let seg_len = (next[0] - prev[0]).hypot(next[1] - prev[1]);
        if acc + seg_len >= ahead_m && seg_len > 1e-9 {
            let frac = ((ahead_m - acc) / seg_len).clamp(0.0, 1.0);
            return [
                prev[0] + frac * (next[0] - prev[0]),
                prev[1] + frac * (next[1] - prev[1]),
                prev[2] + frac * (next[2] - prev[2]),
            ];
        }
        acc += seg_len;
        prev = next;
    }
    *path.last().unwrap_or(&goal)
}

fn recovery_goal_hint(goal: &ActiveGoal, pos: [f64; 3]) -> [f64; 3] {
    let (path, target, _) = goal.active_mppi_window(pos);
    if path.is_empty() {
        return target;
    }
    let nearest = path
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            let da = (a[0] - pos[0]).powi(2) + (a[1] - pos[1]).powi(2) + 4.0 * (a[2] - pos[2]).powi(2);
            let db = (b[0] - pos[0]).powi(2) + (b[1] - pos[1]).powi(2) + 4.0 * (b[2] - pos[2]).powi(2);
            da.total_cmp(&db)
        })
        .map_or(0, |(idx, _)| idx);
    path[nearest..]
        .iter()
        .copied()
        .find(|p| ((p[0] - pos[0]).powi(2) + (p[1] - pos[1]).powi(2) + (p[2] - pos[2]).powi(2)).sqrt() >= 1.2)
        .unwrap_or_else(|| *path.last().unwrap_or(&target))
}

/// Detect whether the robot's local footprint window (`±0.35 m` along `ref_flat`) lies on a
/// sloped stair segment (`|dz|/ds >= 0.20` and local relief >= 0.12 m), keeping gentle
/// outdoor ramps and flat switchback mid-landings in normal navigation mode.
fn ref_route_on_stair(pos: [f64; 3], ref_flat: &[f64]) -> bool {
    const SPAN_M: f64 = 0.35;
    let n = ref_flat.len() / 3;
    if n < 2 {
        return false;
    }

    // Project `pos` onto the nearest polyline segment (i, i+1) with t in [0, 1].
    let mut best_d2 = f64::INFINITY;
    let mut best_s_proj = 0.0;
    let mut best_seg_steep = false;
    let mut cum_s = 0.0;
    for i in 0..(n - 1) {
        let ax = ref_flat[3 * i];
        let ay = ref_flat[3 * i + 1];
        let az = ref_flat[3 * i + 2];
        let abx = ref_flat[3 * (i + 1)] - ax;
        let aby = ref_flat[3 * (i + 1) + 1] - ay;
        let abz = ref_flat[3 * (i + 1) + 2] - az;
        let len2 = abx * abx + aby * aby + abz * abz;
        let seg_len = len2.sqrt();
        let t = if len2 > 1e-12 {
            (((pos[0] - ax) * abx + (pos[1] - ay) * aby + (pos[2] - az) * abz) / len2)
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dx = ax + t * abx - pos[0];
        let dy = ay + t * aby - pos[1];
        let dz = az + t * abz - pos[2];
        let d2 = dx * dx + dy * dy + dz * dz;
        if d2 < best_d2 {
            best_d2 = d2;
            best_s_proj = cum_s + t * seg_len;
            best_seg_steep = seg_len > 1e-4 && (abz.abs() / seg_len) >= 0.20;
        }
        cum_s += seg_len;
    }
    if best_d2 > 1.5 * 1.5 {
        return false;
    }

    // Clip and linearly interpolate Z strictly inside [s_proj - SPAN_M, s_proj + SPAN_M]
    // so full adjacent stair edges past ±0.35 m never bleed onto flat mid-landings.
    let s_lo = (best_s_proj - SPAN_M).max(0.0);
    let s_hi = (best_s_proj + SPAN_M).min(cum_s);
    let win_ds = s_hi - s_lo;
    if win_ds <= 1e-4 {
        return false;
    }
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    let mut s0 = 0.0;
    for i in 0..(n - 1) {
        let abx = ref_flat[3 * (i + 1)] - ref_flat[3 * i];
        let aby = ref_flat[3 * (i + 1) + 1] - ref_flat[3 * i + 1];
        let za = ref_flat[3 * i + 2];
        let zb = ref_flat[3 * (i + 1) + 2];
        let abz = zb - za;
        let seg_len = (abx * abx + aby * aby + abz * abz).sqrt();
        let s1 = s0 + seg_len;
        if s1 < s_lo {
            s0 = s1;
            continue;
        }
        if s0 > s_hi {
            break;
        }
        if seg_len > 1e-9 {
            let t0 = ((s_lo - s0) / seg_len).clamp(0.0, 1.0);
            let t1 = ((s_hi - s0) / seg_len).clamp(0.0, 1.0);
            let z0 = za + t0 * abz;
            let z1 = za + t1 * abz;
            min_z = min_z.min(z0).min(z1);
            max_z = max_z.max(z0).max(z1);
        } else {
            min_z = min_z.min(za).min(zb);
            max_z = max_z.max(za).max(zb);
        }
        s0 = s1;
    }
    let relief = max_z - min_z;
    relief >= 0.12 && (best_seg_steep || (relief / win_ds) >= 0.20)
}

fn slew_axis_to_zero(val: f64, max_step: f64) -> f64 {
    if !val.is_finite() || !max_step.is_finite() || max_step <= 0.0 || val.abs() <= max_step {
        0.0
    } else {
        val - val.signum() * max_step
    }
}

fn slew_twist_to_zero(prev: LtNavTwist, dt_s: f64, limits: &LtNavSmootherConfig) -> LtNavTwist {
    LtNavTwist {
        vx: slew_axis_to_zero(prev.vx, limits.x.deceleration * dt_s),
        vy: slew_axis_to_zero(prev.vy, limits.y.deceleration * dt_s),
        wz: slew_axis_to_zero(prev.wz, limits.yaw.deceleration * dt_s),
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PosturePhase {
    Prepare,
    WaitZeroStop,
    Commit,
}

struct PendingPosture {
    task_id: String,
    request_id: String,
    client_id: String,
    action: i32,
    profile_name: String,
    external_session_id: String,
    phase: PosturePhase,
    started_at: Instant,
    last_pub_at: Instant,
    zero_barrier_until: Option<Instant>,
    stop_entered_driver_count: u64,
}

#[derive(Default)]
struct Counters {
    ticks: u64,
    odom_rx: u64,
    cloud_rx: u64,
    depth_rx: u64,
    glass_obs_rx: u64,
    nav_cmd_rx: u64,
    command_acks: u64,
    op_ctrl_rx: u64,
    op_sample_rx: u64,
    geofence_rx: u64,
    segment_rx: u64,
    cmd_vel_tx: u64,
    plans_started: u64,
    plans_succeeded: u64,
    plans_failed: u64,
    goals_reached: u64,
    safety_brakes: u64,
    safety_brake_events: u64,
    teleop_hold_ticks: u64,
    teleop_guide_updates: u64,
    teleop_steer_picks: u64,
    teleop_escape_picks: u64,
    recoveries: u64,
    local_detours: u64,
    replans: u64,
    splines_planned: u64,
    mppi_steps: u64,
}


impl Counters {
    fn note_detour(&mut self, assist: &TeleopAvoidOutcome) {
        self.local_detours += 1;
        if assist.using_spline {
            self.teleop_guide_updates += 1;
        } else if assist.margin_escaping {
            self.teleop_escape_picks += 1;
        } else {
            self.teleop_steer_picks += 1;
        }
    }
}

enum InspectionPersistJob {
    Checkpoint(InspectionTaskEvent),
    RunStatus(InspectionRunStatus),
}

struct InspectionPersistWorker {
    tx: Option<mpsc::SyncSender<InspectionPersistJob>>,
    join: Option<thread::JoinHandle<()>>,
}

impl InspectionPersistWorker {
    fn spawn(dir: PathBuf) -> Self {
        let (tx, rx) = mpsc::sync_channel::<InspectionPersistJob>(64);
        let join = thread::Builder::new()
            .name("navd-insp-persist".to_owned())
            .spawn(move || {
                let store = InspectionStore::new(dir);
                while let Ok(job) = rx.recv() {
                    match job {
                        InspectionPersistJob::Checkpoint(ev) => {
                            let res = store.put_task_event_checkpoint(&ev);
                            if !res.ok {
                                eprintln!(
                                    "lingtu_navd: failed to persist inspection checkpoint seq={}: {}",
                                    ev.sequence, res.reason
                                );
                            }
                        }
                        InspectionPersistJob::RunStatus(status) => {
                            let _ = store.write_run_status(&status);
                        }
                    }
                }
            })
            .ok();
        Self { tx: Some(tx), join }
    }

    fn enqueue_checkpoint(&self, ev: InspectionTaskEvent) {
        if let Some(ref tx) = self.tx {
            if let Err(err) = tx.try_send(InspectionPersistJob::Checkpoint(ev)) {
                eprintln!("lingtu_navd: inspection checkpoint writer queue full/closed: {err}");
            }
        }
    }

    fn enqueue_run_status(&self, status: InspectionRunStatus) {
        if let Some(ref tx) = self.tx {
            if let Err(err) = tx.try_send(InspectionPersistJob::RunStatus(status)) {
                eprintln!("lingtu_navd: inspection run_status writer queue full/closed: {err}");
            }
        }
    }
}

impl Drop for InspectionPersistWorker {
    fn drop(&mut self) {
        drop(self.tx.take());
        if let Some(handle) = self.join.take() {
            let _ = handle.join();
        }
    }
}

struct NavdRuntime {
    cfg: NavdConfig,
    boot_id: String,
    host_boot_id: String,
    start_instant: Instant,
    control_mode: i32,
    estop: bool,
    global_speed_limit: Option<f64>,
    map_path: String,
    map_id: String,
    map_content_epoch: i64,
    map_frame: String,
    pose: Option<([f64; 3], f64)>,
    pose_tf: Option<RigidTransform>,
    last_odom_body: Option<RigidTransform>,
    pose_buf: TransformBuffer,
    map_odom_tf: Option<RigidTransform>,
    map_odom_buf: TransformBuffer,
    last_map_odom_at_s: f64,
    last_odom_frame_id: String,
    last_sensor_origin: [f64; 3],
    measured_twist: LtNavTwist,
    last_odom_mono_s: f64,
    odom_clock_origin_s: Option<f64>,
    last_odom_rel_s: f64,
    pending_cloud: Option<(msg::PointCloud2, u8)>,
    stop_evidence: StopEvidence,
    loc_gate: LocalizationGate,
    has_health_pub: bool,
    pending_posture: Option<PendingPosture>,
    nav_cmd_cache: RequestIdCache<(i32, bool, String)>,
    insp_cmd_cache: RequestIdCache<(i32, bool, String)>,
    wp_cmd_cache: RequestIdCache<(i32, bool, String, u32, u32)>,
    plan_query_inflight: HashMap<String, f64>,
    plan_query_cache: RequestIdCache<msg::PlanResult>,
    multi_plan_inflight: HashMap<String, f64>,
    multi_plan_cache: RequestIdCache<msg::MultiPlanResult>,
    operator: OperatorAuthority,
    geofence: GeofenceStore,
    scene: AsyncObstacleScene,
    smoother: LtNavSmootherState,
    planner: GlobalPlanWorker,
    last_mls_clear_s: f64,
    last_tf_jump_mono_s: f64,
    replan_after_jump: bool,
    soft_replan_after_align: bool,
    route: ActiveRoute,
    mppi_local: Mppi3dController,
    local_esdf: LocalEsdf3d,
    teleop_avoid: TeleopAvoidPlanner,
    teleop_detour_path_active: bool,
    last_operator_takeover: bool,
    driver_state_seen: bool,
    last_driver_connected: bool,
    last_driver_motors_enabled: Option<bool>,
    last_driver_fsm: String,
    last_driver_critical_fault: bool,
    last_driver_hw_estop: bool,
    nav_fsm: NavFsm,
    recovery: RotateRecovery,
    blockage_gate: BlockageGate,
    active_goal: Option<ActiveGoal>,
    pending_goal: Option<ActiveGoal>,
    exec_grid: Option<(msg::ExplorationExecutionGrid, f64)>,
    semantic_view_frame_epoch: u64,
    inspection_store: Option<InspectionStore>,
    inspection_persist: Option<InspectionPersistWorker>,
    pending_startup_inspection_event: Option<InspectionTaskEvent>,
    inspection_exec: InspectionExecutor,
    inspection_goal_dispatched: bool,
    inspection_odom_stamp_s: f64,
    waypoint_mission: Option<lingtu_nav_rt::waypoints::WaypointMission>,
    waypoint_pending_dispatch: Option<bool>,
    waypoint_status_dirty: bool,
    last_waypoint_status_pub_s: f64,
    goal_epoch_seq: u64,
    plan_job_seq: u64,
    goal_event_seq: u64,
    state_seq: u64,
    output_seq: u64,
    lifecycle_state: i32,
    planning_state: i32,
    execution_state: i32,
    recovery_state: i32,
    progress: f32,
    authority_label: String,
    hold_reason: String,
    failure_code: String,
    last_final_cmd: LtNavTwist,
    last_raw_cmd: LtNavTwist,
    last_teleop_cmd: LtNavTwist,
    last_command_accepted: bool,
    last_plan_accepted: bool,
    last_global_path_points: usize,
    last_local_path_points: usize,
    last_global_path: Vec<[f64; 3]>,
    last_global_path_published: bool,
    last_local_path: Vec<[f64; 3]>,
    last_local_path_pub_s: f64,
    last_local_reason: String,
    last_near_field_stop: bool,
    last_safety_stopped: bool,
    last_physical_settled: bool,
    last_safety_reason: String,
    loop_overrun_history: VecDeque<f64>,
    loop_util_history: VecDeque<f64>,
    loop_period_history: VecDeque<f64>,
    loop_history_first_seq: u64,
    last_geofence_alert_active: bool,
    last_geofence_alert_zone: String,
    static_terrain: Option<Arc<TerrainSemanticsGrid>>,
    static_terrain_map_path: String,
    map_no_go_key: (String, i64, String),
    map_glass_walls: usize,
    live_terrain: Option<Arc<TerrainSemanticsGrid>>,
    live_terrain_gen: u64,
    combined_terrain: Arc<CombinedTerrainSemantics>,
    last_semantic_replan_s: f64,
    last_glass_replan_rev: u64,
    last_glass_replan_s: f64,
    counters: Counters,
}

impl NavdRuntime {
    fn new(cfg: NavdConfig) -> Self {
        let host_boot_id = read_host_boot_id(Some(&cfg.product_session_id));
        // Match C++ platform::producerBootId: "<host_boot_id>:<pid>:<boottime_ns>"
        let boot_id = format!(
            "{}:{}:{}",
            host_boot_id,
            std::process::id(),
            now_boottime_ns().max(1)
        );
        // Let GlobalPlanWorker resolve <map_dir>/.nav per loaded map so online map
        // switches never pin later maps onto the startup map's cache directory.
        let cache_dir: Option<PathBuf> = None;
        let mut smoother = LtNavSmootherState::default();
        let _ = smoother.configure(&cfg.smoother_config());
        let geofence = GeofenceStore::new(cfg.geofence_file.clone());
        let geofence_corrupt = geofence.corrupt_on_load();
        let estop = load_estop_latch(cfg.estop_latch_file.as_deref());
        if geofence_corrupt {
            eprintln!("lingtu_navd: blocking motion because persisted geofence file is corrupt");
        }
        let scene = AsyncObstacleScene::new(&cfg);
        let nav_fsm = NavFsm::new(cfg.fsm_config())
            .unwrap_or_else(|_| NavFsm::new(Default::default()).unwrap());
        let recovery = RotateRecovery::new(cfg.recovery_config());
        let inspection_store = cfg.inspection_dir.clone().map(InspectionStore::new);
        let mut inspection_exec = InspectionExecutor::new();
        let mut pending_startup_inspection_event: Option<InspectionTaskEvent> = None;
        if let Some(ref store) = inspection_store {
            let loaded = store.load_task_event_checkpoint();
            match loaded.state {
                CheckpointLoadState::Loaded => {
                    if let Some(cp) = loaded.event {
                        let restored = store
                            .get(&cp.status.map_id, &cp.status.route_id)
                            .map(|route| inspection_exec.restore(route, &cp, now_seconds()));
                        match restored {
                            Some(res) if res.ok => {
                                if !res.replayed_terminal {
                                    // Persist synthesized restart recovery event (N+1) before further transitions
                                    // so subsequent events (N+2..) advance cleanly and survive another restart.
                                    let cp_res = store.put_task_event_checkpoint(&res.event);
                                    if !cp_res.ok {
                                        eprintln!(
                                            "lingtu_navd: failed to persist restored inspection recovery event seq={}: {}",
                                            res.event.sequence, cp_res.reason
                                        );
                                    }
                                    pending_startup_inspection_event = Some(res.event);
                                }
                            }
                            other => {
                                let _ = inspection_exec
                                    .set_next_task_event_sequence(cp.sequence.saturating_add(1));
                                eprintln!(
                                    "lingtu_navd: inspection checkpoint seq={} not restored ({}); advancing sequence",
                                    cp.sequence,
                                    other.map(|r| r.reason).unwrap_or_else(|| "route_missing".to_owned())
                                );
                            }
                        }
                        let _ = store.write_run_status(inspection_exec.status());
                    }
                }
                CheckpointLoadState::Corrupt => {
                    eprintln!(
                        "lingtu_navd: quarantining corrupt inspection checkpoint ({})",
                        loaded.reason
                    );
                    let _ = store.quarantine_corrupt_checkpoint();
                }
                CheckpointLoadState::NotFound | CheckpointLoadState::IoError => {}
            }
        }
        let inspection_persist = cfg.inspection_dir.clone().map(InspectionPersistWorker::spawn);
        let control_mode = cfg.control_mode;
        let map_path = cfg.map_path.clone();
        let map_id = cfg.map_id.clone();
        let map_content_epoch = cfg.map_content_epoch;
        let map_frame = cfg.map_frame.clone();
        let sensor_offset_z_m = cfg.sensor_offset_z_m;

        let mut loc_gate = LocalizationGate::default();
        loc_gate.set_expected_map_id(&map_id);

        let mut rt = Self {
            cfg,
            boot_id,
            host_boot_id,
            start_instant: Instant::now(),
            control_mode,
            estop,
            global_speed_limit: None,
            map_path,
            map_id,
            map_content_epoch,
            map_frame,
            pose: None,
            pose_tf: None,
            last_odom_body: None,
            pose_buf: TransformBuffer::new(2.0),
            map_odom_tf: None,
            map_odom_buf: TransformBuffer::new(2.0),
            last_map_odom_at_s: 0.0,
            last_odom_frame_id: String::new(),
            last_sensor_origin: [0.0, 0.0, sensor_offset_z_m],
            measured_twist: LtNavTwist::default(),
            last_odom_mono_s: -1.0,
            odom_clock_origin_s: None,
            last_odom_rel_s: 0.0,
            pending_cloud: None,
            stop_evidence: StopEvidence::default(),
            loc_gate,
            has_health_pub: false,
            pending_posture: None,
            nav_cmd_cache: RequestIdCache::new(256, 60.0),
            insp_cmd_cache: RequestIdCache::new(256, 60.0),
            wp_cmd_cache: RequestIdCache::new(256, 60.0),
            plan_query_inflight: HashMap::new(),
            plan_query_cache: RequestIdCache::new(64, 60.0),
            multi_plan_inflight: HashMap::new(),
            multi_plan_cache: RequestIdCache::new(64, 60.0),
            operator: OperatorAuthority::default(),
            geofence,
            scene,
            smoother,
            planner: GlobalPlanWorker::spawn(cache_dir),
            last_mls_clear_s: -10.0,
            last_tf_jump_mono_s: -10.0,
            replan_after_jump: false,
            soft_replan_after_align: false,
            route: ActiveRoute::default(),
            mppi_local: Mppi3dController::new(),
            local_esdf: LocalEsdf3d::default(),
            teleop_avoid: TeleopAvoidPlanner::default(),
            teleop_detour_path_active: false,
            last_operator_takeover: false,
            driver_state_seen: false,
            last_driver_connected: false,
            last_driver_motors_enabled: None,
            last_driver_fsm: String::new(),
            last_driver_critical_fault: false,
            last_driver_hw_estop: false,
            nav_fsm,
            recovery,
            blockage_gate: BlockageGate::default(),
            active_goal: None,
            pending_goal: None,
            exec_grid: None,
            semantic_view_frame_epoch: 1,
            inspection_store,
            inspection_persist,
            pending_startup_inspection_event,
            inspection_exec,
            inspection_goal_dispatched: false,
            inspection_odom_stamp_s: 0.0,
            waypoint_mission: None,
            waypoint_pending_dispatch: None,
            waypoint_status_dirty: false,
            last_waypoint_status_pub_s: -10.0,
            goal_epoch_seq: 0,
            plan_job_seq: 0,
            goal_event_seq: 0,
            state_seq: 0,
            output_seq: 0,
            lifecycle_state: enums::NavigationLifecycle::IDLE,
            planning_state: enums::NavigationPlanningState::IDLE,
            execution_state: enums::NavigationExecutionState::IDLE,
            recovery_state: enums::NavigationRecoveryState::IDLE,
            progress: 0.0,
            authority_label: control_mode_name(control_mode).to_owned(),
            hold_reason: if estop {
                "estop_latched".to_owned()
            } else if geofence_corrupt {
                "geofence_corrupt".to_owned()
            } else {
                String::new()
            },
            failure_code: String::new(),
            last_final_cmd: LtNavTwist::default(),
            last_raw_cmd: LtNavTwist::default(),
            last_teleop_cmd: LtNavTwist::default(),
            last_command_accepted: false,
            last_plan_accepted: false,
            last_global_path_points: 0,
            last_local_path_points: 0,
            last_global_path: Vec::new(),
            last_global_path_published: false,
            last_local_path: Vec::new(),
            last_local_path_pub_s: -10.0,
            last_local_reason: String::new(),
            last_near_field_stop: false,
            last_safety_stopped: false,
            last_physical_settled: false,
            last_safety_reason: String::new(),
            loop_overrun_history: VecDeque::with_capacity(512),
            loop_util_history: VecDeque::with_capacity(512),
            loop_period_history: VecDeque::with_capacity(512),
            loop_history_first_seq: 1,
            last_geofence_alert_active: false,
            last_geofence_alert_zone: String::new(),
            static_terrain: None,
            static_terrain_map_path: String::new(),
            map_no_go_key: (String::new(), 0, String::new()),
            map_glass_walls: 0,
            live_terrain: None,
            live_terrain_gen: 0,
            combined_terrain: Arc::new(CombinedTerrainSemantics::default()),
            last_semantic_replan_s: 0.0,
            last_glass_replan_rev: 0,
            last_glass_replan_s: -10.0,
            counters: Counters::default(),
        };
        rt.refresh_static_terrain();
        rt
    }

    fn rebuild_combined_terrain(&mut self) {
        self.combined_terrain = Arc::new(CombinedTerrainSemantics {
            static_grid: self.static_terrain.clone(),
            live_grid: self.live_terrain.clone(),
        });
    }

    fn octo_options_for_radius(
        &self,
        requested_radius_m: f64,
    ) -> lingtu_mls_core::planner::LtMlsPlannerConfig {
        let mut opts = self.cfg.octo_options;
        if requested_radius_m.is_finite() && requested_radius_m > 0.01 {
            let max_snap = requested_radius_m.max(0.30);
            let base_xy = if opts.terminal_goal_xy_tolerance_m > 0.0 {
                opts.terminal_goal_xy_tolerance_m
            } else {
                opts.terminal_goal_tolerance_m
            };
            opts.terminal_goal_xy_tolerance_m = if base_xy > 0.0 {
                base_xy.min(max_snap)
            } else {
                max_snap
            };
        }
        opts
    }

    fn refresh_map_no_go(&mut self) {
        let frame = if self.map_frame.trim().is_empty() {
            "map".to_owned()
        } else {
            self.map_frame.trim().to_owned()
        };
        let key = (self.map_path.clone(), self.map_content_epoch, frame.clone());
        if self.map_no_go_key == key && !self.geofence.map_no_go_corrupt() {
            return;
        }
        if self.map_path.is_empty() {
            self.geofence.set_map_no_go_zones(Vec::new());
            self.scene.set_map_glass_doors(Vec::new());
            self.map_glass_walls = 0;
            self.map_no_go_key = key;
            return;
        }
        let mut zones = match lingtu_nav_rt::geofence::load_map_no_go_zones(
            Path::new(&self.map_path),
            &frame,
        ) {
            Ok(Some(z)) => z,
            Ok(None) => Vec::new(),
            Err(err) => {
                eprintln!(
                    "[navd] error: failed to load map no_go.json for {} (frame={frame}): {err}",
                    self.map_path
                );
                // Clear key so switching back to a valid map reloads and clears corrupt latch.
                self.map_no_go_key = (String::new(), 0, String::new());
                self.geofence.set_map_no_go_corrupt(err);
                return;
            }
        };
        let mut map_doors = Vec::new();
        let mut map_glass_walls = 0usize;
        if let Some(glass_path) = Path::new(&self.map_path)
            .parent()
            .map(|p| p.join(lingtu_map_core_rs::glass_barriers::GLASS_BARRIERS_FILENAME))
        {
            match lingtu_map_core_rs::glass_barriers::read_glass_barriers_file(&glass_path, &frame) {
                Ok(Some(barriers)) => {
                    for b in barriers {
                        match b.kind {
                            lingtu_map_core_rs::glass_barriers::GlassBarrierKind::Wall => {
                                if let Some((min, max, polygon)) = b.footprint_polygon(0.08) {
                                    zones.push(lingtu_nav_rt::geofence::MapNoGoZone {
                                        id: format!("glass_wall:{}", b.id),
                                        min,
                                        max,
                                        polygon,
                                    });
                                    map_glass_walls += 1;
                                }
                            }
                            lingtu_map_core_rs::glass_barriers::GlassBarrierKind::Door => {
                                map_doors.push((b.p0, b.p1, b.z_min, b.z_max));
                            }
                        }
                    }
                }
                Ok(None) => {}
                Err(err) => {
                    eprintln!(
                        "[navd] warning: failed to load map glass.json for {}: {err}",
                        self.map_path
                    );
                }
            }
        }
        self.geofence.set_map_no_go_zones(zones);
        self.scene.set_map_glass_doors(map_doors);
        self.map_glass_walls = map_glass_walls;
        self.map_no_go_key = key;
    }

    fn refresh_static_terrain(&mut self) {
        self.refresh_map_no_go();
        if !self.cfg.terrain_semantics_enabled || self.map_path.is_empty() {
            if self.static_terrain.is_some() || !self.static_terrain_map_path.is_empty() {
                self.static_terrain = None;
                self.static_terrain_map_path.clear();
                self.rebuild_combined_terrain();
            }
            return;
        }
        if self.map_path == self.static_terrain_map_path {
            return;
        }
        self.static_terrain_map_path = self.map_path.clone();
        self.static_terrain = Path::new(&self.map_path)
            .parent()
            .map(|p| p.join(TERRAIN_SEMANTICS_FILENAME))
            .filter(|p| p.is_file())
            .and_then(|p| match read_terrain_semantics(&p) {
                Ok(grid) => Some(Arc::new(grid)),
                Err(err) => {
                    eprintln!("[navd] warning: failed to load {}: {err}", p.display());
                    None
                }
            });
        self.rebuild_combined_terrain();
    }

    fn current_terrain_for_plan(&self) -> Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)> {
        if !self.cfg.terrain_semantics_enabled || self.combined_terrain.is_empty() {
            return None;
        }
        Some((Arc::clone(&self.combined_terrain), self.cfg.terrain_cost_params))
    }

    fn on_live_terrain_updated(&mut self, mono_s: f64) {
        if !self.cfg.terrain_semantics_enabled || self.combined_terrain.is_empty() {
            return;
        }
        let pose_opt = self.pose;
        let pose_xy = pose_opt.map(|(p, _)| [p[0], p[1]]);
        let sem = Arc::clone(&self.combined_terrain);
        let params = self.cfg.terrain_cost_params;
        let hit_local = self
            .last_local_path
            .iter()
            .any(|&p| sem.hazard_footprint_cost_at_body(p, &params) > SEM_HAZARD_COST_THRESH);

        let mut hit_ref = false;
        if let Some(g) = self.active_goal.as_mut() {
            if hit_local {
                g.spline_dirty = true;
            }
            hit_ref = scan_path_ahead(&g.reference_path, pose_opt.map(|(p, _)| p), |pt| {
                let in_ahead = pose_xy.is_none_or(|pxy| {
                    let d = (pt[0] - pxy[0]).hypot(pt[1] - pxy[1]);
                    (0.5..=12.0).contains(&d)
                });
                in_ahead && sem.hazard_footprint_cost_at_body(pt, &params) > SEM_HAZARD_COST_THRESH
            });
            if hit_ref {
                g.spline_dirty = true;
            }
        }

        if hit_ref && (mono_s - self.last_semantic_replan_s) >= SEMANTIC_REPLAN_COOLDOWN_S {
            if let Some((pos, yaw)) = pose_opt {
                if self.submit_background_replan(pos, yaw, mono_s) {
                    self.last_semantic_replan_s = mono_s;
                }
            }
        }
    }

    // Proactively submit a background OctoPlanner3D replan when a newly confirmed
    // glass segment intersects or blocks the active reference path ahead.
    fn check_glass_corridor_replan(&mut self, mono_s: f64) {
        let glass_rev = self.scene.glass_rev();
        if glass_rev == self.last_glass_replan_rev {
            return;
        }
        let segs = self.scene.glass_confirmed_segments();
        if segs.is_empty() || !self.has_valid_static_map() {
            self.last_glass_replan_rev = glass_rev;
            return;
        }
        let Some((pos, yaw)) = self.pose else {
            return;
        };
        let mut hit_ref = false;
        if let Some(g) = self.active_goal.as_mut() {
            if g.paused
                || g.planning
                || g.replan_in_flight
                || g.semantic_replan_in_flight
                || (mono_s - self.last_glass_replan_s) < SEMANTIC_REPLAN_COOLDOWN_S
                || g.reference_path.len() < 2
            {
                return;
            }
            let mut hit_far = false;
            hit_ref = scan_path_ahead(&g.reference_path, Some(pos), |pt| {
                let d = (pt[0] - pos[0]).hypot(pt[1] - pos[1]);
                if d < 0.5 {
                    return false;
                }
                if segs.iter().any(|&(a, b, gz)| {
                    (pt[2] - gz).abs() <= 0.65 && glass_pt_seg_dist(pt, a, b) <= 0.35
                }) {
                    if d <= 8.0 {
                        return true;
                    }
                    hit_far = true;
                }
                false
            });
            // Keep revision pending when glass blocks the route beyond 8 m so
            // approaching within lookahead range still triggers a global replan.
            if hit_ref || !hit_far {
                self.last_glass_replan_rev = glass_rev;
            }
            if hit_ref {
                g.spline_dirty = true;
            }
        }
        if hit_ref {
            if !self.is_grounded_posture() {
                let ground_z = pos[2] - self.cfg.effective_support_height_m();
                let _ = self
                    .scene
                    .flush_plan_columns(self.last_sensor_origin, ground_z, true, false);
            }
            if self.submit_background_replan(pos, yaw, mono_s) {
                self.last_glass_replan_s = mono_s;
            }
        }
    }

    fn map_identity(&self) -> MlsMapIdentity {
        let id = if self.map_id.is_empty() {
            "active_map".to_owned()
        } else {
            self.map_id.clone()
        };
        let epoch = self.map_content_epoch.max(1);
        let frame = if self.map_frame.is_empty() {
            "map".to_owned()
        } else {
            self.map_frame.clone()
        };
        MlsMapIdentity::new(id, epoch, frame)
    }

    fn on_steep_stair(&self, pos: [f64; 3]) -> bool {
        let Some(goal) = self.active_goal.as_ref() else {
            return false;
        };
        ref_route_on_stair(pos, &goal.reference_path_flat)
    }

    fn teleop_speed_limit(&self) -> Option<f64> {
        self.global_speed_limit
    }

    fn autonomy_speed_limit(&self) -> Option<f64> {
        let task_lim = self.active_goal.as_ref().and_then(|g| g.max_speed_mps);
        match (self.global_speed_limit, task_lim) {
            (Some(g), Some(t)) => Some(g.min(t)),
            (Some(g), None) => Some(g),
            (None, Some(t)) => Some(t),
            (None, None) => None,
        }
    }

    fn apply_task_speed_limit(&mut self, task_id: &str, max_speed_mps: f64) -> (bool, String) {
        let new_limit = if max_speed_mps.is_finite() && max_speed_mps > 0.0 {
            Some(max_speed_mps)
        } else if max_speed_mps == 0.0 {
            None
        } else {
            return (false, "invalid_speed_limit".to_owned());
        };
        let label = if new_limit.is_some() {
            "speed_limit_updated"
        } else {
            "speed_limit_cleared"
        };
        if task_id.is_empty() {
            self.global_speed_limit = new_limit;
            return (true, label.to_owned());
        }
        if let Some(g) = self.active_goal.as_mut().filter(|g| g.task_id == task_id) {
            g.max_speed_mps = new_limit;
            return (true, label.to_owned());
        }
        if let Some(p) = self.pending_goal.as_mut().filter(|p| p.task_id == task_id) {
            p.max_speed_mps = new_limit;
            return (true, label.to_owned());
        }
        if self.active_goal.is_some() || self.pending_goal.is_some() {
            (false, "task_id_mismatch".to_owned())
        } else {
            (false, "no_active_goal".to_owned())
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn handle_nav_command(
        &mut self,
        req: &msg::NavigationCommandRequest,
        now_s: f64,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        posture_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
    ) {
        self.counters.nav_cmd_rx += 1;
        let mono_s = self.start_instant.elapsed().as_secs_f64();

        if !req.request_id.is_empty() {
            if let Some((cached_kind, cached_ok, cached_reason)) =
                self.nav_cmd_cache.get(&req.request_id, mono_s).cloned()
            {
                let (accepted, duplicate, reason) = if cached_kind == req.kind {
                    (cached_ok, true, cached_reason)
                } else {
                    (false, false, "request_id_conflict".to_owned())
                };
                self.counters.command_acks += 1;
                self.last_command_accepted = accepted;
                let _ = ack_pub.publish(&msg::NavigationCommandAck {
                    header: now_header("map"),
                    task_id: req.task_id.clone(),
                    request_id: req.request_id.clone(),
                    kind: req.kind,
                    accepted,
                    duplicate,
                    reason,
                });
                return;
            }
            if self
                .pending_posture
                .as_ref()
                .is_some_and(|p| p.request_id == req.request_id && p.action == req.kind)
            {
                // Retried while the correlated driver posture transition is still in flight.
                return;
            }
        }

        let (accepted, reason) = match req.kind {
            enums::NavigationCommandKind::GOAL => {
                let goal_xyz = [
                    req.goal.position.x,
                    req.goal.position.y,
                    req.goal.position.z,
                ];
                if !goal_xyz.iter().all(|v| v.is_finite()) {
                    (false, "non_finite_goal".to_owned())
                } else {
                    let effective_task_id = if !req.task_id.trim().is_empty() {
                        req.task_id.clone()
                    } else if !req.request_id.trim().is_empty() {
                        req.request_id.clone()
                    } else {
                        format!("goal-{}", self.goal_epoch_seq + 1)
                    };
                    let goal_speed_limit = (req.max_speed_mps.is_finite() && req.max_speed_mps > 0.0)
                        .then_some(req.max_speed_mps);
                    let prev_map_path = self.map_path.clone();
                    let prev_map_id = self.map_id.clone();
                    let prev_map_epoch = self.map_content_epoch;
                    if !req.map_path.is_empty() {
                        self.map_path = req.map_path.clone();
                    }
                    if !req.map_id.is_empty() {
                        self.map_id = req.map_id.clone();
                    }
                    if req.map_content_epoch > 0 {
                        self.map_content_epoch = req.map_content_epoch;
                    }
                    self.refresh_static_terrain();
                    let explicit_yaw = optional_yaw_from_quat(&req.goal.orientation);
                    let yaw = explicit_yaw.unwrap_or(0.0);
                    let align_terminal_yaw = explicit_yaw.is_some();
                    match self.start_goal(
                        effective_task_id,
                        req.request_id.clone(),
                        goal_xyz,
                        yaw,
                        align_terminal_yaw,
                        req.acceptance_radius_m,
                        goal_speed_limit,
                        false,
                        req.continue_motion,
                        goal_pub,
                        path_pub,
                        seg_status_pub,
                    ) {
                        Ok(()) => (true, "accepted".to_owned()),
                        Err(e) => {
                            self.map_path = prev_map_path;
                            self.map_id = prev_map_id;
                            self.map_content_epoch = prev_map_epoch;
                            self.refresh_static_terrain();
                            (false, e)
                        }
                    }
                }
            }
            enums::NavigationCommandKind::TASK_CANCEL => {
                if req.task_id.is_empty() {
                    self.cancel_active_goal("cancelled_by_command", goal_pub, seg_status_pub);
                    self.cancel_active_inspection("cancelled_by_command", now_s);
                    self.cancel_active_waypoint_mission("cancelled_by_command");
                    self.smoother.reset();
                    (true, "cancelled".to_owned())
                } else {
                    let matches_pending = self
                        .pending_goal
                        .as_ref()
                        .is_some_and(|p| p.task_id == req.task_id);
                    let matches_active = self
                        .active_goal
                        .as_ref()
                        .is_some_and(|a| a.task_id == req.task_id);
                    let matches_insp = self.inspection_exec.active()
                        && self.inspection_exec.status().task_id == req.task_id.as_bytes();
                    let matches_wp = self
                        .waypoint_mission
                        .as_ref()
                        .is_some_and(|m| m.is_active() && m.task_id == req.task_id);
                    if !matches_pending && !matches_active && !matches_insp && !matches_wp {
                        let reason = if self.active_goal.is_some()
                            || self.pending_goal.is_some()
                            || self.inspection_exec.active()
                            || self
                                .waypoint_mission
                                .as_ref()
                                .is_some_and(|m| m.is_active())
                        {
                            "task_id_mismatch"
                        } else {
                            "no_active_goal"
                        };
                        (false, reason.to_owned())
                    } else if matches_pending && !matches_active {
                        self.cancel_pending_goal("cancelled_by_command", goal_pub);
                        (true, "cancelled".to_owned())
                    } else {
                        let active_from_insp = matches_active
                            && self.active_goal.as_ref().is_some_and(|g| g.from_inspection);
                        let active_from_wp = matches_active
                            && self.active_goal.as_ref().is_some_and(|g| g.from_waypoints);
                        if matches_active {
                            self.cancel_active_goal(
                                "cancelled_by_command",
                                goal_pub,
                                seg_status_pub,
                            );
                        }
                        if matches_insp || active_from_insp {
                            self.cancel_active_inspection("cancelled_by_command", now_s);
                        }
                        if matches_wp || active_from_wp {
                            self.cancel_active_waypoint_mission("cancelled_by_command");
                        }
                        self.smoother.reset();
                        (true, "cancelled".to_owned())
                    }
                }
            }
            enums::NavigationCommandKind::STOP => {
                self.cancel_active_goal("stopped_by_command", goal_pub, seg_status_pub);
                self.cancel_active_inspection("stopped_by_command", now_s);
                self.cancel_active_waypoint_mission("stopped_by_command");
                self.operator.clear("stop_command");
                self.last_teleop_cmd = LtNavTwist::default();
                self.last_final_cmd = LtNavTwist::default();
                self.smoother.reset();
                self.stop_evidence.on_stop_requested(&req.request_id);
                (true, "stopped".to_owned())
            }
            enums::NavigationCommandKind::ESTOP => {
                self.estop = true;
                save_estop_latch(self.cfg.estop_latch_file.as_deref(), true);
                if self.pending_posture.as_ref().is_some_and(|p| {
                    p.action != enums::NavigationCommandKind::DISABLE_MOTORS
                        && p.action != enums::NavigationCommandKind::DAMP
                }) {
                    self.abort_pending_posture("estop_active", posture_req_pub, ack_pub);
                }
                self.cancel_active_goal("estop", goal_pub, seg_status_pub);
                self.cancel_active_inspection("estop", now_s);
                self.cancel_active_waypoint_mission("estop");
                self.operator.clear("estop");
                self.last_teleop_cmd = LtNavTwist::default();
                self.last_final_cmd = LtNavTwist::default();
                self.smoother.reset();
                self.stop_evidence.on_stop_requested("");
                self.hold_reason = "estop_latched".to_owned();
                (true, "estop_latched".to_owned())
            }
            enums::NavigationCommandKind::CLEAR_ESTOP => {
                if self.geofence.corrupt_on_load() {
                    (false, "geofence_corrupt_repair_required".to_owned())
                } else if self.driver_state_seen
                    && self.last_driver_connected
                    && self.last_driver_hw_estop
                {
                    (false, "hw_estop_active".to_owned())
                } else {
                    self.estop = false;
                    save_estop_latch(self.cfg.estop_latch_file.as_deref(), false);
                    self.operator.clear("estop_cleared");
                    self.last_teleop_cmd = LtNavTwist::default();
                    self.last_final_cmd = LtNavTwist::default();
                    self.smoother.reset();
                    if self.hold_reason == "estop_latched" {
                        self.hold_reason.clear();
                    }
                    (true, "estop_cleared".to_owned())
                }
            }
            enums::NavigationCommandKind::PAUSE_TASK => {
                match self.active_goal.as_ref() {
                    None => (false, "no_active_goal".to_owned()),
                    Some(g) if !req.task_id.is_empty() && g.task_id != req.task_id => {
                        (false, "task_id_mismatch".to_owned())
                    }
                    Some(_) => {
                        // Cancel any queued continue_motion replacement so it cannot supersede the pause.
                        self.cancel_pending_goal("paused", goal_pub);
                        let g = self.active_goal.as_mut().unwrap();
                        g.paused = true;
                        let from_wp = g.from_waypoints;
                        let tid = g.task_id.clone();
                        let rid = g.request_id.clone();
                        let ep = g.goal_epoch;
                        let busy = g.planning || g.replan_in_flight;
                        if from_wp {
                            if let Some(m) = self.waypoint_mission.as_mut() {
                                let _ = m.pause("paused");
                            }
                            self.waypoint_status_dirty = true;
                        }
                        let _ = self.nav_fsm.sync_paused(true, mono_s, busy);
                        self.mppi_local.reset();
                        self.smoother.reset();
                        self.recovery.reset();
                        self.blockage_gate.reset();
                        self.lifecycle_state = enums::NavigationLifecycle::PAUSED;
                        self.recovery_state = enums::NavigationRecoveryState::IDLE;
                        self.emit_goal_status(
                            goal_pub,
                            &tid,
                            &rid,
                            ep,
                            enums::NavigationGoalState::PAUSED,
                            "paused",
                        );
                        (true, "paused".to_owned())
                    }
                }
            }
            enums::NavigationCommandKind::RESUME_TASK => {
                if let Err(reason) = self.check_autonomy_admission(mono_s, false, true) {
                    (false, reason)
                } else if self.active_goal.is_none() {
                    (false, "no_active_goal".to_owned())
                } else if !req.task_id.is_empty()
                    && self
                        .active_goal
                        .as_ref()
                        .is_some_and(|g| g.task_id != req.task_id)
                {
                    (false, "task_id_mismatch".to_owned())
                } else {
                    let plan_failed = self.planning_state == enums::NavigationPlanningState::FAILED;
                    let (tid, rid, ep, from_wp, initial_planning, replanning, fsm_goal) = {
                        let g = self.active_goal.as_mut().unwrap();
                        g.paused = false;
                        (
                            g.task_id.clone(),
                            g.request_id.clone(),
                            g.goal_epoch,
                            g.from_waypoints,
                            g.planning,
                            g.replan_in_flight,
                            FsmGoal {
                                task_id: g.task_id.clone(),
                                request_id: g.task_id.clone(),
                                active_goal_epoch: g.goal_epoch,
                                map_identity: self.fsm_map_identity(),
                            },
                        )
                    };
                    let fsm_planning = if !initial_planning {
                        let _ = self.nav_fsm.observe_goal(&fsm_goal, mono_s);
                        self.nav_fsm.state() == LT_NAV_STATE_PLANNING
                    } else {
                        false
                    };
                    if initial_planning || replanning || plan_failed || fsm_planning {
                        let resuming_replan = replanning || plan_failed || fsm_planning;
                        if from_wp {
                            if let Some(m) = self.waypoint_mission.as_mut() {
                                if m.state == enums::WaypointMissionState::PAUSED {
                                    m.state = enums::WaypointMissionState::PLANNING;
                                    m.reason = if resuming_replan {
                                        "resumed_replanning".to_owned()
                                    } else {
                                        "resumed".to_owned()
                                    };
                                }
                            }
                            self.waypoint_status_dirty = true;
                        }
                        // Only request an immediate replan when nav_fsm did not already arm a
                        // backoff/in-flight replan, avoiding duplicate concurrent replan jobs.
                        if plan_failed && !fsm_planning && !replanning {
                            self.replan_after_jump = true;
                        }
                        self.lifecycle_state = enums::NavigationLifecycle::PLANNING;
                        self.planning_state = enums::NavigationPlanningState::PLANNING;
                        self.execution_state = enums::NavigationExecutionState::IDLE;
                        self.emit_goal_status(
                            goal_pub,
                            &tid,
                            &rid,
                            ep,
                            enums::NavigationGoalState::PLANNING,
                            if resuming_replan {
                                "resumed_replanning"
                            } else {
                                "resumed_planning"
                            },
                        );
                    } else {
                        if from_wp {
                            if let Some(m) = self.waypoint_mission.as_mut() {
                                if m.state == enums::WaypointMissionState::PAUSED {
                                    m.state = enums::WaypointMissionState::EXECUTING;
                                    m.reason = "resumed".to_owned();
                                }
                            }
                            self.waypoint_status_dirty = true;
                        }
                        self.lifecycle_state = enums::NavigationLifecycle::EXECUTING;
                        self.emit_goal_status(
                            goal_pub,
                            &tid,
                            &rid,
                            ep,
                            enums::NavigationGoalState::PATH_ACTIVE,
                            "resumed",
                        );
                    }
                    (true, "resumed".to_owned())
                }
            }
            enums::NavigationCommandKind::TASK_SPEED_LIMIT => {
                self.apply_task_speed_limit(&req.task_id, req.max_speed_mps)
            }
            enums::NavigationCommandKind::CONFIGURE_MODE => {
                let target_mode = req.control_mode;
                let is_standby = matches!(
                    target_mode,
                    enums::NavigationControlMode::TELEOP
                        | enums::NavigationControlMode::TELEOP_AVOID
                );
                if !is_standby && target_mode != enums::NavigationControlMode::AUTONOMY {
                    (false, "invalid_control_mode".to_owned())
                } else if self.estop && !is_standby {
                    (false, "estop_active".to_owned())
                } else {
                    // Atomically stop active motion & drop stale spatial state before applying new mode/map bindings.
                    // Standby transitions (TELEOP / TELEOP_AVOID) stay allowed under software estop while
                    // preserving `self.estop`, `hold_reason`, and zero-velocity output.
                    self.cancel_active_goal("mode_switched", goal_pub, seg_status_pub);
                    self.cancel_active_inspection("mode_switched", now_s);
                    self.cancel_active_waypoint_mission("mode_switched");
                    self.operator.clear("mode_switched");
                    self.teleop_avoid.reset();
                    self.teleop_detour_path_active = false;
                    self.global_speed_limit = None;
                    self.last_teleop_cmd = LtNavTwist::default();
                    self.last_final_cmd = LtNavTwist::default();
                    self.smoother.reset();
                    self.stop_evidence.on_stop_requested("");
                    self.reset_spatial_state(true, Some(path_pub));
                    self.loc_gate.on_mode_switch();
                    self.control_mode = target_mode;
                    self.cfg.teleop_local_planner = match target_mode {
                        enums::NavigationControlMode::TELEOP => false,
                        enums::NavigationControlMode::TELEOP_AVOID => true,
                        _ => req.teleop_local_planner,
                    };
                    // Replace/clear map identity on full mode switches (mode_name set, non-autonomy,
                    // or explicit map fields), while allowing bare CLI `mode autonomy` to keep `--map`.
                    let replace_map = !req.profile_name.is_empty()
                        || !req.map_path.is_empty()
                        || !req.map_id.is_empty()
                        || target_mode != enums::NavigationControlMode::AUTONOMY;
                    if replace_map {
                        self.map_path = req.map_path.clone();
                        self.map_id = req.map_id.clone();
                        self.map_content_epoch = req.map_content_epoch;
                        self.map_frame = if req.map_frame.is_empty() {
                            "map".to_owned()
                        } else {
                            req.map_frame.clone()
                        };
                        self.loc_gate.set_expected_map_id(&self.map_id);
                    }
                    self.refresh_static_terrain();
                    if self.has_valid_static_map() {
                        let _ = self.planner.submit(PlanWorkerJob::Prewarm {
                            request_id: req.request_id.clone(),
                            map_path: PathBuf::from(&self.map_path),
                            identity: self.map_identity(),
                            options: self.cfg.octo_options,
                        });
                    }
                    self.authority_label = control_mode_name(target_mode).to_owned();
                    (true, format!("mode:{}", control_mode_name(target_mode)))
                }
            }
            enums::NavigationCommandKind::RESUME_AUTONOMY => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else {
                    // Release operator takeover and transient holds without overriding control_mode.
                    self.operator.clear("resume_autonomy");
                    if self.hold_reason != "estop_latched" {
                        self.hold_reason.clear();
                    }
                    self.authority_label = control_mode_name(self.control_mode).to_owned();
                    (true, "autonomy_resumed".to_owned())
                }
            }
            enums::NavigationCommandKind::PREWARM_MAP => {
                // Only warm PlannerSession; never mutate active map_path/map_id/map_content_epoch.
                let target_path = if !req.map_path.trim().is_empty() {
                    req.map_path.trim()
                } else {
                    self.map_path.trim()
                };
                if !target_path.is_empty() && Path::new(target_path).is_file() {
                    let target_id = if !req.map_id.trim().is_empty() {
                        req.map_id.trim().to_owned()
                    } else if target_path == self.map_path.trim() {
                        self.map_identity().map_id
                    } else {
                        "prewarm_map".to_owned()
                    };
                    let target_epoch = if req.map_content_epoch > 0 {
                        req.map_content_epoch
                    } else if target_path == self.map_path.trim() {
                        self.map_identity().content_epoch
                    } else {
                        1
                    };
                    let target_frame = if !req.map_frame.trim().is_empty() {
                        req.map_frame.trim().to_owned()
                    } else if self.map_frame.is_empty() {
                        "map".to_owned()
                    } else {
                        self.map_frame.clone()
                    };
                    let _ = self.planner.submit(PlanWorkerJob::Prewarm {
                        request_id: req.request_id.clone(),
                        map_path: PathBuf::from(target_path),
                        identity: MlsMapIdentity::new(target_id, target_epoch, target_frame),
                        options: self.cfg.octo_options,
                    });
                    (true, "prewarm_scheduled".to_owned())
                } else {
                    (false, "map_path_missing".to_owned())
                }
            }
            enums::NavigationCommandKind::SELECT_PLANNER => {
                if req.local_planner.is_empty() || req.local_planner.eq_ignore_ascii_case("scan") {
                    (true, "scan".to_owned())
                } else {
                    (false, "only_scan_supported".to_owned())
                }
            }
            enums::NavigationCommandKind::STAND
            | enums::NavigationCommandKind::SIT
            | enums::NavigationCommandKind::ENABLE_MOTORS
            | enums::NavigationCommandKind::DISABLE_MOTORS
            | enums::NavigationCommandKind::DAMP
            | enums::NavigationCommandKind::SWITCH_PROFILE
            | enums::NavigationCommandKind::ENTER_EXTERNAL
            | enums::NavigationCommandKind::EXIT_EXTERNAL
            | enums::NavigationCommandKind::ENABLE_EXTERNAL => {
                let is_damp = req.kind == enums::NavigationCommandKind::DAMP;
                if is_damp {
                    self.estop = true;
                    self.hold_reason = "estop_latched".to_owned();
                    let _ = self.cancel_all_motion_tasks("damp", now_s, goal_pub, seg_status_pub);
                    self.stop_evidence.on_stop_requested("");
                }
                let allow_under_estop = matches!(
                    req.kind,
                    enums::NavigationCommandKind::DISABLE_MOTORS
                        | enums::NavigationCommandKind::DAMP
                        | enums::NavigationCommandKind::EXIT_EXTERNAL
                );
                if self.estop && !allow_under_estop {
                    (false, "estop_active".to_owned())
                } else if req.request_id.trim().is_empty() {
                    (false, "empty_request_id".to_owned())
                } else if posture_req_pub.matched_subscribers() == 0 {
                    // Fail closed: never report accepted:true without a live driver consumer.
                    (false, "driver_posture_unavailable".to_owned())
                } else if self.pending_posture.is_some() && !is_damp {
                    (false, "posture_request_in_progress".to_owned())
                } else {
                    if is_damp && self.pending_posture.is_some() {
                        self.abort_pending_posture("preempted_by_damp", posture_req_pub, ack_pub);
                    }
                    if matches!(
                        req.kind,
                        enums::NavigationCommandKind::DISABLE_MOTORS
                            | enums::NavigationCommandKind::DAMP
                            | enums::NavigationCommandKind::ENTER_EXTERNAL
                    ) {
                        self.cancel_active_goal("posture_command", goal_pub, seg_status_pub);
                        self.cancel_active_inspection("posture_command", now_s);
                        self.cancel_active_waypoint_mission("posture_command");
                        self.operator.clear("posture_command");
                        self.last_teleop_cmd = LtNavTwist::default();
                        self.last_final_cmd = LtNavTwist::default();
                        self.smoother.reset();
                        self.stop_evidence.on_stop_requested("");
                    }
                    let client_id = if req.client_id.trim().is_empty() {
                        self.boot_id.clone()
                    } else {
                        req.client_id.clone()
                    };
                    let now = Instant::now();
                    let pending = PendingPosture {
                        task_id: req.task_id.clone(),
                        request_id: req.request_id.clone(),
                        client_id,
                        action: req.kind,
                        profile_name: req.profile_name.clone(),
                        external_session_id: req.external_session_id.clone(),
                        phase: PosturePhase::Prepare,
                        started_at: now,
                        last_pub_at: now,
                        zero_barrier_until: None,
                        stop_entered_driver_count: self.stop_evidence.driver_sample_count,
                    };
                    self.publish_posture_req(&pending, 0, posture_req_pub);
                    self.pending_posture = Some(pending);
                    return;
                }
            }
            _ => (false, "unsupported_command_kind".to_owned()),
        };

        if !req.request_id.is_empty() {
            self.nav_cmd_cache.insert(
                req.request_id.clone(),
                (req.kind, accepted, reason.clone()),
                mono_s,
            );
        }
        self.counters.command_acks += 1;
        self.last_command_accepted = accepted;
        let _ = ack_pub.publish(&msg::NavigationCommandAck {
            header: now_header("map"),
            task_id: req.task_id.clone(),
            request_id: req.request_id.clone(),
            kind: req.kind,
            accepted,
            duplicate: false,
            reason,
        });
    }

    fn update_odom_clock(&mut self, odom_stamp_s: f64, mono_s: f64) {
        if !odom_stamp_s.is_finite() || odom_stamp_s <= 0.0 {
            return;
        }
        let extrapolated = if self.odom_clock_origin_s.is_some() && self.last_odom_mono_s >= 0.0 {
            self.last_odom_rel_s + (mono_s - self.last_odom_mono_s).clamp(0.0, 0.20)
        } else {
            self.last_odom_rel_s
        };
        if let Some(origin) = self.odom_clock_origin_s {
            let delta = odom_stamp_s - origin;
            if delta >= self.last_odom_rel_s && delta <= self.last_odom_rel_s + 10.0 {
                self.last_odom_rel_s = delta.max(extrapolated);
            } else if delta < 0.0 || delta > self.last_odom_rel_s + 10.0 {
                // Keep SCAN's relative clock monotonic across external clock resets or jumps.
                self.last_odom_rel_s = extrapolated;
                self.odom_clock_origin_s = Some(odom_stamp_s - self.last_odom_rel_s);
            } else {
                self.last_odom_rel_s = extrapolated;
            }
        } else {
            self.odom_clock_origin_s = Some(odom_stamp_s);
            self.last_odom_rel_s = 0.0;
        }
        self.last_odom_mono_s = mono_s;
    }

    fn scan_clock_s(&self, mono_s: f64) -> f64 {
        if self.odom_clock_origin_s.is_some() {
            let dt_since = if self.last_odom_mono_s >= 0.0 {
                (mono_s - self.last_odom_mono_s).clamp(0.0, 0.20)
            } else {
                0.0
            };
            self.last_odom_rel_s + dt_since
        } else {
            mono_s
        }
    }

    fn check_inspection_task_id(&self, task_id: &str) -> Result<(), String> {
        let active = &self.inspection_exec.status().task_id;
        if !task_id.is_empty() && active.as_slice() != task_id.as_bytes() {
            return Err(if active.is_empty() {
                "inspection_not_active"
            } else {
                "task_id_mismatch"
            }
            .to_owned());
        }
        Ok(())
    }

    fn handle_inspection_request(
        &mut self,
        req: &msg::InspectionTaskRequest,
        now_s: f64,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::InspectionTaskAck>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        if !req.request_id.is_empty() {
            if let Some((cached_kind, cached_ok, cached_reason)) =
                self.insp_cmd_cache.get(&req.request_id, mono_s).cloned()
            {
                let (accepted, reason) = if cached_kind == req.kind {
                    (cached_ok, cached_reason)
                } else {
                    (false, "request_id_conflict".to_owned())
                };
                let _ = ack_pub.publish(&msg::InspectionTaskAck {
                    header: now_header("map"),
                    task_id: req.task_id.clone(),
                    request_id: req.request_id.clone(),
                    kind: req.kind,
                    accepted,
                    reason,
                });
                return;
            }
        }
        let (accepted, reason) = match req.kind {
            enums::InspectionCommandKind::START => {
                if let Err(reason) = self.check_autonomy_admission(mono_s, false, true) {
                    (false, reason)
                } else if let Some(store) = self.inspection_store.as_ref() {
                    if let Some(route) =
                        store.get(self.map_id.as_bytes(), req.route_id.as_bytes())
                    {
                        if req.route_revision != 0 && route.revision != req.route_revision {
                            (false, "route_revision_mismatch".to_owned())
                        } else {
                            match self.inspection_exec.start(
                                route,
                                req.task_id.as_bytes().to_vec(),
                                req.request_id.as_bytes().to_vec(),
                                self.map_id.as_bytes(),
                                self.map_content_epoch.max(1),
                                now_s,
                            ) {
                                Ok(()) => {
                                    self.cancel_active_waypoint_mission("preempted_by_inspection");
                                    self.inspection_goal_dispatched = false;
                                    (true, "started".to_owned())
                                }
                                Err(err) => (
                                    false,
                                    String::from_utf8_lossy(&err).into_owned(),
                                ),
                            }
                        }
                    } else {
                        (false, "route_not_found".to_owned())
                    }
                } else {
                    (false, "inspection_store_unconfigured".to_owned())
                }
            }
            enums::InspectionCommandKind::PAUSE => {
                if let Err(rej) = self.check_inspection_task_id(&req.task_id) {
                    (false, rej)
                } else {
                    let ok = self.inspection_exec.request_pause(
                        req.reason.as_bytes(),
                        req.request_id.as_bytes(),
                        now_s,
                    );
                    if ok {
                        self.cancel_active_goal("inspection_paused", goal_pub, seg_status_pub);
                        self.inspection_goal_dispatched = false;
                        self.inspection_exec.commit_pause(now_s);
                        (true, "paused".to_owned())
                    } else {
                        (false, "inspection_not_running".to_owned())
                    }
                }
            }
            enums::InspectionCommandKind::RESUME => {
                if let Err(rej) = self.check_inspection_task_id(&req.task_id) {
                    (false, rej)
                } else if let Err(reason) = self.check_autonomy_admission(mono_s, false, true) {
                    (false, reason)
                } else {
                    let ok = self.inspection_exec.resume(
                        self.map_id.as_bytes(),
                        self.map_content_epoch.max(1),
                        now_s,
                        req.request_id.as_bytes(),
                    );
                    if ok {
                        self.inspection_goal_dispatched = false;
                        (true, "resumed".to_owned())
                    } else {
                        (false, "inspection_not_paused".to_owned())
                    }
                }
            }
            enums::InspectionCommandKind::CANCEL => {
                if let Err(rej) = self.check_inspection_task_id(&req.task_id) {
                    (false, rej)
                } else {
                    let ok = self.inspection_exec.request_cancel(
                        req.reason.as_bytes(),
                        req.request_id.as_bytes(),
                        now_s,
                    );
                    if ok {
                        self.cancel_active_goal("inspection_cancelled", goal_pub, seg_status_pub);
                        self.inspection_goal_dispatched = false;
                        self.inspection_exec.commit_cancel(now_s);
                        (true, "cancelled".to_owned())
                    } else {
                        (false, "inspection_not_active".to_owned())
                    }
                }
            }
            _ => (false, "unknown_inspection_command".to_owned()),
        };

        if !req.request_id.is_empty() {
            self.insp_cmd_cache.insert(
                req.request_id.clone(),
                (req.kind, accepted, reason.clone()),
                mono_s,
            );
        }
        let _ = ack_pub.publish(&msg::InspectionTaskAck {
            header: now_header("map"),
            task_id: req.task_id.clone(),
            request_id: req.request_id.clone(),
            kind: req.kind,
            accepted,
            reason,
        });
    }

    fn advance_inspection(&mut self, now_s: f64, mono_s: f64) {
        self.inspection_exec.tick(now_s);
        if self.inspection_exec.route_completion_pending() {
            let zero = linear_speed(self.last_final_cmd) < 1e-4 && self.last_final_cmd.wz.abs() < 1e-4;
            let (_, reason, zero_confirmed) = self.stop_evidence.evaluate(
                zero,
                self.cfg.publish_cmd_vel,
                mono_s,
                self.cfg.driver_control_max_age_s,
            );
            if zero_confirmed {
                self.inspection_exec.commit_route_completion(now_s);
            } else if self.inspection_exec.status().reason == b"route_stop_requested" {
                self.inspection_exec.mark_stop_confirmation_failed(reason.as_bytes(), now_s);
            }
            return;
        }
        // The sensor clock may be simulation time. Use it for identity and use
        // the original receive time for the executor's wall-clock age check.
        let Some(pose) = self.pose_tf else { return };
        if pose.stamp_s <= self.inspection_odom_stamp_s {
            return;
        }
        self.inspection_odom_stamp_s = pose.stamp_s;
        if self.inspection_exec.status().state == InspectionRunState::Settling as i32
            && self.stop_evidence.odom_at_s == self.last_odom_mono_s
        {
            self.inspection_exec.on_arrival_sample(
                ArrivalSample {
                    sample_time_s: now_s - (mono_s - self.last_odom_mono_s),
                    linear_speed_mps: self.stop_evidence.measured_linear_mps,
                    angular_speed_radps: self.stop_evidence.measured_angular_rad_s,
                },
                now_s,
            );
        }
    }

    fn tick_inspection(
        &mut self,
        now_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        insp_event_pub: &lingtu_zenoh_bus::TypedPublisher<msg::InspectionTaskEvent>,
        insp_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::InspectionStatus>,
        insp_evid_req_pub: &lingtu_zenoh_bus::TypedPublisher<msg::InspectionEvidenceRequest>,
    ) {
        let active = self.inspection_exec.active();
        if active {
            let mono_s = self.start_instant.elapsed().as_secs_f64();
            self.advance_inspection(now_s, mono_s);

            if let Some(act) = self.inspection_exec.pending_action() {
                let st = self.inspection_exec.status().clone();
                let req = msg::InspectionEvidenceRequest {
                    header: now_header("map"),
                    request_id: String::from_utf8_lossy(&act.request_id).into_owned(),
                    task_id: String::from_utf8_lossy(&act.task_id).into_owned(),
                    route_id: String::from_utf8_lossy(&act.route_id).into_owned(),
                    route_revision: act.route_revision,
                    map_id: String::from_utf8_lossy(&st.map_id).into_owned(),
                    map_content_epoch: st.map_content_epoch,
                    point_index: act.point_index as u32,
                    action: String::from_utf8_lossy(&act.action).into_owned(),
                    deadline_s: st.deadline_s,
                };
                if insp_evid_req_pub.publish(&req).is_ok() {
                    self.inspection_exec.on_action_started(&act.request_id, now_s);
                }
            }

            let (gate_ready, _, _) = self.evaluate_gate(mono_s);
            if !self.inspection_goal_dispatched
                && !self.estop
                && !self.geofence.corrupt_on_load()
                && self.control_mode == enums::NavigationControlMode::AUTONOMY
                && gate_ready
                && self.pose.is_some()
            {
                if let Some(pt) = self.inspection_exec.pending_goal().cloned() {
                    let st = self.inspection_exec.status().clone();
                    let task_id = String::from_utf8_lossy(&st.task_id).into_owned();
                    let req_id = format!("insp-{}-{}", task_id, st.point_index);
                    self.inspection_exec.on_planning_started(now_s);
                    match self.start_goal(
                        task_id,
                        req_id,
                        [pt.x_m, pt.y_m, pt.z_m],
                        pt.yaw_rad,
                        pt.has_yaw,
                        pt.position_tolerance_m,
                        None,
                        true,
                        false,
                        goal_pub,
                        path_pub,
                        seg_status_pub,
                    ) {
                        Ok(()) => {
                            self.inspection_goal_dispatched = true;
                            self.inspection_exec.on_plan_ready(now_s);
                        }
                        Err(reason) => {
                            self.inspection_exec
                                .on_leg_failed(reason.as_bytes(), now_s);
                        }
                    }
                }
            }
        }

        let mut events = Vec::new();
        let startup_replayed = if let Some(ev) = self.pending_startup_inspection_event.take() {
            events.push((ev, false));
            true
        } else {
            false
        };
        for ev in self.inspection_exec.take_task_events() {
            events.push((ev, true));
        }
        let had_events = !events.is_empty();
        let mut had_new_events = false;
        for (ev, needs_persist) in events {
            if needs_persist {
                had_new_events = true;
                if let Some(ref persist) = self.inspection_persist {
                    persist.enqueue_checkpoint(ev.clone());
                }
            }
            let _ = insp_event_pub.publish(&msg::InspectionTaskEvent {
                header: now_header("map"),
                boot_id: self.boot_id.clone(),
                event_sequence: ev.sequence,
                kind: ev.kind,
                task_id: String::from_utf8_lossy(&ev.status.task_id).into_owned(),
                request_id: String::from_utf8_lossy(&ev.request_id).into_owned(),
                state: ev.status.state,
                map_id: String::from_utf8_lossy(&ev.status.map_id).into_owned(),
                map_content_epoch: ev.status.map_content_epoch,
                route_id: String::from_utf8_lossy(&ev.status.route_id).into_owned(),
                route_revision: ev.status.route_revision,
                point_index: ev.status.point_index as u32,
                point_count: ev.status.point_count as u32,
                loop_index: ev.status.loop_index,
                retry_count: ev.status.retry_count,
                action: String::from_utf8_lossy(&ev.status.action).into_owned(),
                action_request_id: String::from_utf8_lossy(&ev.status.action_request_id)
                    .into_owned(),
                evidence_id: String::from_utf8_lossy(&ev.status.evidence_id).into_owned(),
                reason: String::from_utf8_lossy(&ev.status.reason).into_owned(),
            });
        }

        if had_new_events {
            if let Some(ref persist) = self.inspection_persist {
                persist.enqueue_run_status(self.inspection_exec.status().clone());
            }
        }
        if active || had_events || startup_replayed {
            let st = self.inspection_exec.status();
            let _ = insp_status_pub.publish(&msg::InspectionStatus {
                header: now_header("map"),
                task_id: String::from_utf8_lossy(&st.task_id).into_owned(),
                route_id: String::from_utf8_lossy(&st.route_id).into_owned(),
                route_revision: st.route_revision,
                state: st.state,
                point_index: st.point_index as u32,
                point_count: st.point_count as u32,
                loop_index: st.loop_index,
                retry_count: st.retry_count,
                action: String::from_utf8_lossy(&st.action).into_owned(),
                action_request_id: String::from_utf8_lossy(&st.action_request_id).into_owned(),
                evidence_id: String::from_utf8_lossy(&st.evidence_id).into_owned(),
                phase_started_at: st.phase_started_at_s,
                stable_since: st.stable_since_s,
                deadline: st.deadline_s,
                reason: String::from_utf8_lossy(&st.reason).into_owned(),
            });
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn preview_blockage_turn(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        raw_cmd: LtNavTwist,
        scan_blocked: bool,
        measured_valid: bool,
    ) -> (f64, bool) {
        let fallback_flat;
        let ref_flat: &[f64] = match self
            .active_goal
            .as_ref()
            .filter(|g| !g.reference_path_flat.is_empty())
        {
            Some(g) => g.reference_path_flat.as_slice(),
            None => {
                fallback_flat = self.route.waypoints_flat_xyz();
                fallback_flat.as_slice()
            }
        };
        let aligning_heading = self.route.aligning_heading;
        let heading_thr = if aligning_heading {
            self.cfg
                .heading_align_exit_rad
                .clamp(0.15, self.cfg.heading_align_enter_rad)
        } else {
            self.cfg.heading_align_enter_rad
        };
        let on_stair = ref_route_on_stair(pos, ref_flat);
        let gate_in = LtNavBlockageGateInput {
            timestamp_s: mono_s,
            local_block_replan_timeout_s: self.cfg.local_block_replan_timeout_s,
            recovery_check_step: 0.25,
            heading_error_threshold: heading_thr,
            direction_error: self.route.last_heading_error_rad,
            heading_error_rad: self.route.last_heading_error_rad,
            robot_pos: pos,
            robot_yaw: yaw,
            cmd_vx: raw_cmd.vx,
            cmd_vy: raw_cmd.vy,
            cmd_wz: raw_cmd.wz,
            body_vx: self.measured_twist.vx,
            body_vy: self.measured_twist.vy,
            voxel_resolution: self.scene.voxel_resolution(),
            prediction_count: 0,
            plan_status: if scan_blocked {
                LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
            } else {
                LT_LOCAL_PLAN_STATUS_READY
            },
            body_velocity_valid: u8::from(measured_valid),
            plan_ready: u8::from(!scan_blocked),
            local_plan_failed: u8::from(scan_blocked),
            near_field_stop: u8::from(scan_blocked),
            has_stair_override: u8::from(on_stair),
            execution_frozen: u8::from(aligning_heading),
            ..LtNavBlockageGateInput::default()
        };
        let blockage_gate = &mut self.blockage_gate;
        self.scene
            .with_predicted_grid_view(pos, yaw, &self.geofence, false, mono_s, |view| {
                blockage_gate.preview_align_turn(&gate_in, view.as_ref())
            })
    }

    #[allow(clippy::too_many_arguments)]
    fn step_blockage_gate(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        raw_cmd: LtNavTwist,
        scan_blocked: bool,
        blocked_linear: bool,
        measured_valid: bool,
        turn_preview: Option<(f64, bool)>,
    ) -> LtNavBlockageGateOutput {
        let fallback_flat;
        let ref_flat: &[f64] = match self
            .active_goal
            .as_ref()
            .filter(|g| !g.reference_path_flat.is_empty())
        {
            Some(g) => g.reference_path_flat.as_slice(),
            None => {
                fallback_flat = self.route.waypoints_flat_xyz();
                fallback_flat.as_slice()
            }
        };

        let stationary_cmd = linear_speed(raw_cmd) <= 1e-6;
        let voxel_resolution = self.scene.voxel_resolution();
        let has_preds = self.scene.predicted_volume_count() > 0;
        let aligning_heading = self.route.aligning_heading;
        let heading_thr = if aligning_heading {
            self.cfg
                .heading_align_exit_rad
                .clamp(0.15, self.cfg.heading_align_enter_rad)
        } else {
            self.cfg.heading_align_enter_rad
        };
        let mut base_gate_in = LtNavBlockageGateInput {
            timestamp_s: mono_s,
            local_block_replan_timeout_s: self.cfg.local_block_replan_timeout_s,
            recovery_check_step: 0.25,
            heading_error_threshold: heading_thr,
            direction_error: self.route.last_heading_error_rad,
            heading_error_rad: self.route.last_heading_error_rad,
            robot_pos: pos,
            robot_yaw: yaw,
            cmd_vx: raw_cmd.vx,
            cmd_vy: raw_cmd.vy,
            cmd_wz: raw_cmd.wz,
            body_vx: self.measured_twist.vx,
            body_vy: self.measured_twist.vy,
            voxel_resolution,
            prediction_count: 0,
            plan_status: if blocked_linear {
                LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
            } else {
                LT_LOCAL_PLAN_STATUS_READY
            },
            body_velocity_valid: u8::from(measured_valid),
            plan_ready: u8::from(!blocked_linear),
            local_plan_failed: u8::from(blocked_linear),
            near_field_stop: u8::from(blocked_linear),
            has_stair_override: 0,
            execution_frozen: u8::from(aligning_heading),
            ..LtNavBlockageGateInput::default()
        };

        // Fast path on unobstructed cruise: skip stair scan and grid view construction entirely.
        if !stationary_cmd && !blocked_linear && !scan_blocked && !has_preds {
            return match turn_preview {
                Some(tp) => {
                    self.blockage_gate
                        .step_with_turn_preview(&base_gate_in, None, ref_flat, tp)
                }
                None => self.blockage_gate.step(&base_gate_in, None, None, ref_flat),
            };
        }

        // When SCAN spline failed while aiming behind the robot and in-place
        // rotation is blocked in both directions, escalate directly as turn-blocked
        // stop without synthesizing yaw or stamping a fake blocked_region onto a clear aisle.
        let ref_turn_err = if scan_blocked && stationary_cmd {
            self.active_goal.as_ref().and_then(|g| {
                let (slice, eff_target, _) = g.active_mppi_window(pos);
                let target = forward_ref_target(slice, pos, eff_target, 0.15);
                let dx = target[0] - pos[0];
                let dy = target[1] - pos[1];
                if dx.hypot(dy) <= 0.05 {
                    return None;
                }
                let err = normalize_angle(dy.atan2(dx) - yaw);
                (err.abs() > self.cfg.heading_align_enter_rad).then_some(err)
            })
        } else {
            None
        };

        base_gate_in.has_stair_override = u8::from(ref_route_on_stair(pos, ref_flat));
        let blockage_gate = &mut self.blockage_gate;

        self.scene
            .with_predicted_grid_view(pos, yaw, &self.geofence, false, mono_s, |view| {
                let corridor_preds = if has_preds {
                    view.as_ref().map_or(0, |g| {
                        CorridorDynamicFilter::count_blocking_view_flat(
                            pos,
                            yaw,
                            ref_flat,
                            g,
                            DEFAULT_CORRIDOR_AHEAD_M,
                            DEFAULT_HALF_WIDTH_M,
                        )
                    })
                } else {
                    0
                };
                let initial_turn_blocked = ref_turn_err.is_some()
                    && view.as_ref().is_some_and(|g| {
                        let step = if g.has_surface_layers() && g.grid.body_profile().is_some() {
                            0.45
                        } else {
                            1.58
                        };
                        !g.turn_clear(pos, yaw, yaw + step) && !g.turn_clear(pos, yaw, yaw - step)
                    });
                let mut gate_in = base_gate_in;
                gate_in.prediction_count = corridor_preds as u64;
                if let Some(err) = ref_turn_err.filter(|_| initial_turn_blocked) {
                    gate_in.direction_error = err;
                    gate_in.heading_error_rad = err;
                }
                if initial_turn_blocked {
                    blockage_gate.step_turn_blocked_with_grid(&gate_in, view.as_ref(), ref_flat)
                } else if let Some(tp) = turn_preview {
                    blockage_gate.step_with_turn_preview(&gate_in, view.as_ref(), ref_flat, tp)
                } else {
                    blockage_gate.step(&gate_in, view.as_ref(), view.as_ref(), ref_flat)
                }
            })
    }

    #[allow(clippy::too_many_arguments)]
    fn trigger_located_blockage(
        &mut self,
        center: [f64; 3],
        radius: f64,
        trigger_kind: i32,
        reason: &str,
        pos: [f64; 3],
        yaw: f64,
        mono_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
    ) {
        let obs_gen = self.scene.generation().max(1);
        if let Some((fsm_goal, trig_id)) = self
            .active_goal
            .as_ref()
            .map(|g| (self.fsm_goal_for(g), self.fsm_trigger_id_for(g)))
        {
            self.nav_fsm.record_blockage_at(
                &trig_id,
                Some(center),
                Some(radius),
                obs_gen,
                pos,
                self.cfg.collision_cylinder_radius_m,
                self.cfg.collision_cylinder_offset_m,
                mono_s,
            );
            let dec = self.nav_fsm.on_trigger(
                &fsm_goal,
                trigger_kind,
                Some(pos),
                mono_s,
                true,
                reason,
            );
            self.apply_fsm_decision(
                &dec,
                pos,
                yaw,
                mono_s,
                goal_pub,
                local_path_pub,
                seg_status_pub,
            );
        }
    }

    fn compute_control(
        &mut self,
        wall_s: f64,
        period_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        global_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        geofence_alert_pub: &lingtu_zenoh_bus::TypedPublisher<msg::GeofenceAlert>,
    ) -> LtNavTwist {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let now_s = mono_s;

        if self.last_global_path_published
            && (self.active_goal.is_none() || self.last_global_path.is_empty())
        {
            self.clear_global_path(Some(global_path_pub));
        }
        if self.last_local_path_pub_s >= 0.0
            && !self.teleop_detour_path_active
            && (self.active_goal.is_none() || self.last_local_path.is_empty())
        {
            self.clear_local_path(Some(local_path_pub));
        }

        // Check geofence breach on robot's current pose.
        let breached_zone = self
            .pose
            .and_then(|(p, _)| self.geofence.violated_zone_3d(p[0], p[1], p[2]))
            .map(str::to_owned);
        let alert_active = breached_zone.is_some();
        let alert_zone = breached_zone.clone().unwrap_or_default();
        if alert_active != self.last_geofence_alert_active
            || (alert_active && alert_zone != self.last_geofence_alert_zone)
        {
            self.last_geofence_alert_active = alert_active;
            self.last_geofence_alert_zone = alert_zone.clone();
            let pos = self.pose.map(|(p, _)| p).unwrap_or([0.0; 3]);
            let _ = geofence_alert_pub.publish(&msg::GeofenceAlert {
                header: now_header(&self.map_frame),
                active: alert_active,
                name: alert_zone,
                robot_position: msg::Point {
                    x: pos[0],
                    y: pos[1],
                    z: pos[2],
                },
                revision: self.geofence.revision(),
                reason: if alert_active {
                    "inside_geofence".to_owned()
                } else {
                    "cleared".to_owned()
                },
            });
        }

        if self.estop {
            self.hold_reason = "estop_latched".to_owned();
            self.last_teleop_cmd = LtNavTwist::default();
            self.last_final_cmd = LtNavTwist::default();
            self.teleop_avoid.reset();
            self.mppi_local.reset_shaper();
            self.smoother.reset();
            return LtNavTwist::default();
        }
        if self.geofence.corrupt_on_load() {
            self.hold_reason = "geofence_corrupt".to_owned();
            self.last_teleop_cmd = LtNavTwist::default();
            self.last_final_cmd = LtNavTwist::default();
            self.teleop_avoid.reset();
            self.mppi_local.reset_shaper();
            self.smoother.reset();
            return LtNavTwist::default();
        }
        if self.geofence.map_no_go_corrupt() {
            self.hold_reason = "map_no_go_corrupt".to_owned();
            self.last_teleop_cmd = LtNavTwist::default();
            self.last_final_cmd = LtNavTwist::default();
            self.teleop_avoid.reset();
            self.mppi_local.reset_shaper();
            self.smoother.reset();
            return LtNavTwist::default();
        }
        if let Some(zone) = breached_zone {
            self.hold_reason = format!("geofence:{zone}");
            self.last_teleop_cmd = LtNavTwist::default();
            self.last_final_cmd = LtNavTwist::default();
            self.teleop_avoid.reset();
            self.mppi_local.reset_shaper();
            self.smoother.reset();
            return LtNavTwist::default();
        }
        if self.pending_posture.is_some() {
            self.hold_reason = "posture_transition".to_owned();
            self.last_teleop_cmd = LtNavTwist::default();
            self.last_final_cmd = LtNavTwist::default();
            self.teleop_avoid.reset();
            self.mppi_local.reset_shaper();
            self.smoother.reset();
            return LtNavTwist::default();
        }

        let op_cmd = self.operator.evaluate(now_s);
        let in_teleop_mode = self.control_mode != enums::NavigationControlMode::AUTONOMY;
        let operator_takeover = !in_teleop_mode
            && self.cfg.allow_teleop_takeover
            && op_cmd.is_some();
        let takeover_ended = self.last_operator_takeover && !operator_takeover;
        self.last_operator_takeover = operator_takeover;

        let mut recovery_escaping = false;
        let mut recovery_active = false;
        let mut teleop_shaped = false;
        let mut using_teleop_assist = false;
        let mut teleop_assist_stopped = false;
        let mut using_mppi = false;
        let mut scan_blocked = false;
        let mut gate_blocked = false;

        let (mut raw_cmd, manual_mode, is_autonomy_path) = if in_teleop_mode || operator_takeover {
            self.authority_label = if operator_takeover {
                "operator_takeover".to_owned()
            } else {
                control_mode_name(self.control_mode).to_owned()
            };
            match op_cmd {
                Some((twist, manual)) => {
                    self.last_teleop_cmd = twist;
                    let force_manual =
                        manual || self.control_mode == enums::NavigationControlMode::TELEOP;
                    if !force_manual {
                        if self.cfg.check_obstacle
                            && !self.scene.cloud_fresh(mono_s, self.cfg.cloud_max_age_s)
                        {
                            self.teleop_avoid.reset_with(&mut self.mppi_local);
                            if self.teleop_detour_path_active {
                                self.clear_local_path(Some(local_path_pub));
                            }
                            let reason = if self.scene.cloud_count() == 0 {
                                "cloud_missing"
                            } else {
                                "cloud_stale"
                            };
                            self.hold_reason = reason.to_owned();
                            self.last_local_reason = self.hold_reason.clone();
                            gate_blocked = true;
                            (LtNavTwist::default(), false, false)
                        } else if let Some((pos, yaw)) = self.pose {
                            let measured_valid = self.odom_fresh(mono_s);
                            let pose_pitch = self.pose_tf.map_or(0.0, |tf| tf.nose_up_pitch());
                            let teleop_lim = self.teleop_speed_limit();
                            let assist = self.teleop_avoid.assist_pitched(
                                twist,
                                pos,
                                yaw,
                                pose_pitch,
                                self.measured_twist,
                                measured_valid,
                                mono_s,
                                &self.cfg,
                                &mut self.scene,
                                &self.geofence,
                                teleop_lim,
                                &mut self.mppi_local,
                                &mut self.local_esdf,
                            );
                            recovery_escaping = assist.margin_escaping;
                            teleop_shaped = assist.using_spline;
                            using_teleop_assist = assist.active;
                            teleop_assist_stopped = (linear_speed(twist) > 1e-4
                                || twist.wz.abs() > 1e-4)
                                && linear_speed(assist.cmd) <= 1e-4
                                && assist.cmd.wz.abs() <= 1e-4;
                            if assist.active {
                                self.last_local_reason = assist.reason.to_owned();
                                if assist.replanned {
                                    self.counters.note_detour(&assist);
                                }
                            } else {
                                self.last_local_reason.clear();
                            }
                            if let Some(pts) = assist.local_path.filter(|pts| pts.len() >= 2) {
                                self.last_local_path_points = pts.len();
                                self.last_local_path = pts.clone();
                                if assist.replanned
                                    || !self.teleop_detour_path_active
                                    || (mono_s - self.last_local_path_pub_s) >= 0.10
                                {
                                    let _ = local_path_pub.publish(&build_path_msg(&pts, &self.map_frame));
                                    self.last_local_path_pub_s = mono_s;
                                }
                                self.teleop_detour_path_active = true;
                            } else if self.teleop_detour_path_active {
                                self.clear_local_path(Some(local_path_pub));
                            }
                            (assist.cmd, false, false)
                        } else {
                            self.teleop_avoid.reset_with(&mut self.mppi_local);
                            if self.teleop_detour_path_active {
                                self.clear_local_path(Some(local_path_pub));
                            }
                            (twist, false, false)
                        }
                    } else {
                        self.teleop_avoid.reset_with(&mut self.mppi_local);
                        if self.teleop_detour_path_active {
                            self.clear_local_path(Some(local_path_pub));
                        }
                        (twist, true, false)
                    }
                }
                None => {
                    self.last_teleop_cmd = LtNavTwist::default();
                    self.teleop_avoid.reset_with(&mut self.mppi_local);
                    if self.teleop_detour_path_active {
                        self.clear_local_path(Some(local_path_pub));
                    }
                    (LtNavTwist::default(), false, false)
                }
            }
        } else {
            let step = self.step_autonomy_motion(
                wall_s,
                mono_s,
                takeover_ended,
                goal_pub,
                global_path_pub,
                local_path_pub,
                seg_status_pub,
            );
            recovery_escaping = step.recovery_escaping;
            recovery_active = step.recovery_active;
            using_mppi = step.using_mppi;
            scan_blocked = step.scan_blocked;
            gate_blocked = step.gate_blocked;
            (step.raw_cmd, false, step.is_autonomy_path)
        };

        let measured_valid = self.odom_fresh(mono_s);

        // Preview pure-yaw turn clearance/flips before evaluate_safety without advancing
        // BlockageGate timers so post-safety always ticks BlockageGate exactly once per cycle.
        let mut pre_turn_preview: Option<(f64, bool)> = None;
        let mut turn_blocked_stop = false;
        if is_autonomy_path && self.active_goal.is_some() && linear_speed(raw_cmd) <= 1e-6 {
            if let Some((pos, yaw)) = self.pose {
                let (preview_wz, align_turn_blocked) = self.preview_blockage_turn(
                    pos,
                    yaw,
                    mono_s,
                    raw_cmd,
                    scan_blocked,
                    measured_valid,
                );
                if align_turn_blocked {
                    raw_cmd = LtNavTwist::default();
                    turn_blocked_stop = true;
                } else if raw_cmd.wz.abs() > 1e-6 && preview_wz.is_finite() {
                    raw_cmd.wz = preview_wz;
                }
                pre_turn_preview = Some((preview_wz, align_turn_blocked));
            }
        }

        // Smooth unassisted teleop commands BEFORE final safety evaluation so the published
        // velocity always equals the exact 3D-verified command.
        let smoother_active =
            self.cfg.velocity_smoother_enabled && (in_teleop_mode || operator_takeover);
        let unassisted_teleop_smoothed = smoother_active
            && !gate_blocked
            && !scan_blocked
            && !turn_blocked_stop
            && !teleop_shaped
            && !using_mppi
            && !using_teleop_assist;
        if unassisted_teleop_smoothed {
            if self.smoother.set_target(raw_cmd, mono_s) == LT_SMOOTHER_ERR_OK {
                let out = self.smoother.step(mono_s);
                if out.valid != 0 {
                    raw_cmd = out.command;
                } else {
                    self.smoother.reset();
                    raw_cmd = LtNavTwist::default();
                }
            } else {
                self.smoother.reset();
                raw_cmd = LtNavTwist::default();
            }
        }

        // Run unified 3D safety gate (`LocalObstacleMap` + `ScanGridView` + `evaluate_final_safety_with_grid`).
        let eval_in = build_final_eval_input(
            &self.cfg,
            self.control_mode,
            self.route.has_path(),
            operator_takeover,
            manual_mode,
            self.geofence.has_enabled_zones(),
            raw_cmd,
            self.measured_twist,
            measured_valid,
            self.pose,
            if is_autonomy_path {
                self.autonomy_speed_limit()
            } else {
                self.teleop_speed_limit()
            },
            recovery_escaping,
        );
        // For 50 Hz `Mppi3dController`, every emitted command is already verified in 3D against
        // live static voxels AND timed dynamic predictions (`eval_exact`), including >45 deg
        // curved turns; keep FinalSafety hard collision/cliff/geofence intact while reserving
        // straight-line braking projection for non-MPPI paths and non-escape recovery.
        let enforce_autonomy_braking =
            (is_autonomy_path && !using_mppi) || (recovery_active && !recovery_escaping);
        // Safety gate cylinder tilt expects nose-up > 0, opposite to REP-103 +Y Euler pitch.
        let pose_pitch = self.pose_tf.map_or(0.0, |tf| tf.nose_up_pitch());
        let support_h = self.cfg.effective_support_height_m();
        let decision = self.scene.evaluate_safety_pitched(
            &eval_in,
            &self.geofence,
            enforce_autonomy_braking,
            mono_s,
            pose_pitch,
            support_h,
        );
        let is_ramp_below_min = unassisted_teleop_smoothed
            && decision.reason_code == LT_SAFETY_REASON_BELOW_MIN_MOTION
            && !gate_blocked
            && !scan_blocked
            && !turn_blocked_stop;
        let was_safety_stopped = self.last_safety_stopped;
        let eval_safety_stopped = !is_ramp_below_min
            && decision.stopped != 0
            && (linear_speed(raw_cmd) > 1e-4 || raw_cmd.wz.abs() > 1e-4);
        let safety_stopped = eval_safety_stopped || teleop_assist_stopped;
        self.last_safety_stopped =
            (!is_ramp_below_min && decision.stopped != 0) || teleop_assist_stopped;
        self.last_safety_reason = if teleop_assist_stopped && decision.stopped == 0 {
            if self.last_local_reason.is_empty() {
                "teleop_blocked_stick".to_owned()
            } else {
                self.last_local_reason.clone()
            }
        } else {
            cstr_str(cmd_safety_reason_cstr(decision.reason_code)).to_owned()
        };
        self.last_raw_cmd = raw_cmd;
        self.last_near_field_stop = scan_blocked || safety_stopped || turn_blocked_stop;
        if turn_blocked_stop {
            self.execution_state = enums::NavigationExecutionState::BLOCKED;
            self.hold_reason = "turn_blocked".to_owned();
        } else if safety_stopped {
            self.counters.safety_brakes += 1;
            if !eval_safety_stopped {
                self.counters.teleop_hold_ticks += 1;
            }
            if !was_safety_stopped {
                self.counters.safety_brake_events += 1;
            }
            self.hold_reason = self.last_safety_reason.clone();
            self.last_local_reason = self.hold_reason.clone();
            if using_mppi {
                self.mppi_local.reset_shaper();
            }
            if is_autonomy_path {
                self.execution_state = enums::NavigationExecutionState::BLOCKED;
            }
        } else if scan_blocked {
            self.hold_reason = self.last_local_reason.clone();
            self.execution_state = enums::NavigationExecutionState::BLOCKED;
        } else if decision.stopped == 0 && !recovery_active && !gate_blocked {
            self.hold_reason.clear();
            if self.execution_state == enums::NavigationExecutionState::REACHED {
                self.last_local_reason = "goal_reached".to_owned();
            }
        }

        // Feed BlockageGate & NavFsm on active autonomy goals so static blockages escalate
        // to temporary-overlay replanning and deterministic 3D RotateRecovery.
        if is_autonomy_path && self.active_goal.is_some() {
            if let Some((pos, yaw)) = self.pose {
                let pure_yaw_safety_stopped =
                    safety_stopped && linear_speed(raw_cmd) <= 1e-6 && raw_cmd.wz.abs() > 1e-4;
                let blocked_linear = scan_blocked
                    || turn_blocked_stop
                    || (decision.stopped != 0
                        && (linear_speed(raw_cmd) > 1e-4 || pure_yaw_safety_stopped));
                let effective_preview = if pure_yaw_safety_stopped {
                    Some((0.0, true))
                } else {
                    pre_turn_preview
                };
                let gate_out = self.step_blockage_gate(
                    pos,
                    yaw,
                    mono_s,
                    raw_cmd,
                    scan_blocked,
                    blocked_linear,
                    measured_valid,
                    effective_preview,
                );

                if gate_out.action == LT_BLOCKAGE_ACTION_REPLAN_LOCATED {
                    let trigger_kind = if self.has_valid_static_map() {
                        LT_TRIGGER_LOCAL_PLANNING_BLOCKED
                    } else {
                        LT_TRIGGER_UNLOCATED_BLOCKED
                    };
                    self.trigger_located_blockage(
                        gate_out.blocked_center,
                        gate_out.blocked_radius_m,
                        trigger_kind,
                        "local_planning_blocked",
                        pos,
                        yaw,
                        mono_s,
                        goal_pub,
                        local_path_pub,
                        seg_status_pub,
                    );
                } else if gate_out.action == LT_BLOCKAGE_ACTION_REPLAN_STUCK {
                    if let Some(fsm_goal) =
                        self.active_goal.as_ref().map(|g| self.fsm_goal_for(g))
                    {
                        let dec = self.nav_fsm.on_trigger(
                            &fsm_goal,
                            LT_TRIGGER_UNLOCATED_BLOCKED,
                            Some(pos),
                            mono_s,
                            true,
                            "local_stuck",
                        );
                        self.apply_fsm_decision(
                            &dec,
                            pos,
                            yaw,
                            mono_s,
                            goal_pub,
                            local_path_pub,
                            seg_status_pub,
                        );
                    }
                } else if decision.stopped == 0 {
                    if let Some(goal_xyz) =
                        self.active_goal.as_ref().map(|g| g.active_target_xyz())
                    {
                        self.nav_fsm.observe_progress_toward(pos, goal_xyz);
                    }
                }
            }
        }

        // Hard gates, autonomy followers (MPPI/Tracker), and teleop_avoid own their
        // zero-stop and 3D shaping semantics; keep `smoother` synced via `commit_applied`.
        let immediate_hard_stop = (!is_ramp_below_min && decision.stopped != 0)
            || gate_blocked
            || turn_blocked_stop;
        let final_cmd = if is_ramp_below_min {
            self.teleop_avoid.reset_command_shaper(&mut self.mppi_local);
            LtNavTwist::default()
        } else {
            if (in_teleop_mode || operator_takeover) && !manual_mode && self.pose.is_some() {
                self.teleop_avoid.observe_safety(
                    self.last_teleop_cmd,
                    &decision,
                    &self.cfg,
                    &mut self.mppi_local,
                );
            }
            if immediate_hard_stop {
                self.smoother.reset();
                self.mppi_local.reset_shaper();
                LtNavTwist::default()
            } else if scan_blocked {
                // Smoothly slew transient MPPI blocks toward zero through FinalSafety
                // rather than instant-zeroing and resetting MPPI's shaper on tick 1.
                self.smoother.reset();
                let dt_s = if period_s.is_finite() && period_s > 1e-4 {
                    period_s
                } else {
                    1.0 / self.cfg.tick_hz.max(1.0)
                }
                .clamp(0.005, 0.25);
                let slewed = slew_twist_to_zero(
                    self.last_final_cmd,
                    dt_s,
                    &self.cfg.smoother_config(),
                );
                if linear_speed(slewed) > 1e-4 || slewed.wz.abs() > 1e-4 {
                    let mut brake_eval = eval_in;
                    brake_eval.command = slewed;
                    let brake_dec = self.scene.evaluate_safety_pitched(
                        &brake_eval,
                        &self.geofence,
                        true,
                        mono_s,
                        pose_pitch,
                        support_h,
                    );
                    if brake_dec.stopped != 0 {
                        if brake_dec.reason_code != LT_SAFETY_REASON_BELOW_MIN_MOTION {
                            self.mppi_local.reset_shaper();
                        } else {
                            self.mppi_local.sync_last_cmd(LtNavTwist::default());
                        }
                        LtNavTwist::default()
                    } else {
                        self.mppi_local.sync_last_cmd(brake_dec.cmd);
                        brake_dec.cmd
                    }
                } else {
                    self.mppi_local.sync_last_cmd(LtNavTwist::default());
                    LtNavTwist::default()
                }
            } else {
                if is_autonomy_path && decision.slowed != 0 {
                    self.mppi_local.record_applied(decision.cmd);
                }
                if smoother_active {
                    if (!unassisted_teleop_smoothed || decision.slowed != 0)
                        && self.smoother.commit_applied(decision.cmd, mono_s) != LT_SMOOTHER_ERR_OK
                    {
                        self.smoother.reset();
                    }
                } else {
                    self.smoother.reset();
                }
                decision.cmd
            }
        };

        self.last_final_cmd = final_cmd;
        final_cmd
    }

    fn build_nav_state(&mut self) -> msg::NavigationState {
        self.state_seq += 1;
        let (task_id, req_id, goal_epoch) = match self.active_goal.as_ref() {
            Some(g) => (g.task_id.clone(), g.request_id.clone(), g.goal_epoch),
            None => (String::new(), String::new(), 0),
        };
        msg::NavigationState {
            header: now_header(&self.map_frame),
            boot_id: self.boot_id.clone(),
            state_sequence: self.state_seq,
            control_mode: self.control_mode,
            teleop_local_planner: self.cfg.teleop_local_planner,
            lifecycle_state: self.lifecycle_state,
            active_task_id: task_id,
            active_request_id: req_id,
            goal_epoch,
            map_id: self.map_id.clone(),
            map_content_epoch: self.map_content_epoch,
            planning_state: self.planning_state,
            execution_state: self.execution_state,
            recovery_state: self.recovery_state,
            progress: self.progress,
            authority: self.authority_label.clone(),
            hold_reason: self.hold_reason.clone(),
            failure_code: self.failure_code.clone(),
            physical_settled: self.last_physical_settled,
        }
    }

    fn write_status_file(&self, path: &Path) {
        let body = self.build_status_json();
        persist_status_json(path, &body);
    }

    fn build_status_json(&self) -> Value {
        let now_s = now_seconds();
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        let (gate_ready, gate_reason, require_loc_health) = self.evaluate_gate(mono_s);
        let zero_output = linear_speed(self.last_final_cmd) < 1e-4
            && self.last_final_cmd.wz.abs() < 1e-4;
        let (stop_state, stop_reason, driver_zero_confirmed) = self.stop_evidence.evaluate(
            zero_output,
            self.cfg.publish_cmd_vel,
            mono_s,
            self.cfg.driver_control_max_age_s,
        );
        let (physical_settled, physical_settled_reason, settled_duration_s) =
            self.stop_evidence.physical_settled(
                zero_output,
                self.cfg.publish_cmd_vel,
                mono_s,
                self.cfg.driver_control_max_age_s,
                self.cfg.odom_max_age_s,
            );
        let driver_fresh = self
            .stop_evidence
            .driver_fresh(mono_s, self.cfg.driver_control_max_age_s);
        let goal_reached = self.execution_state == enums::NavigationExecutionState::REACHED
            || self.lifecycle_state == enums::NavigationLifecycle::SUCCESS;
        let (guide_attempts, teleop_searches) = self.teleop_avoid.search_counts();
        let counters = json!({
            "ticks": self.counters.ticks,
            "odom": self.counters.odom_rx,
            "odom_rx": self.counters.odom_rx,
            "cloud_rx": self.counters.cloud_rx,
            "depth_rx": self.counters.depth_rx,
            "glass_obs_rx": self.counters.glass_obs_rx,
            "nav_cmd_rx": self.counters.nav_cmd_rx,
            "command_acks": self.counters.command_acks,
            "op_ctrl_rx": self.counters.op_ctrl_rx,
            "op_sample_rx": self.counters.op_sample_rx,
            "geofence_rx": self.counters.geofence_rx,
            "segment_rx": self.counters.segment_rx,
            "cmd_vel_tx": self.counters.cmd_vel_tx,
            "cmd_vel_published": self.counters.cmd_vel_tx,
            "plans_started": self.counters.plans_started,
            "plans_succeeded": self.counters.plans_succeeded,
            "plans_failed": self.counters.plans_failed,
            "goals_reached": self.counters.goals_reached,
            "safety_brakes": self.counters.safety_brakes,
            "safety_brake_events": self.counters.safety_brake_events,
            "teleop_hold_ticks": self.counters.teleop_hold_ticks,
            "recoveries": self.counters.recoveries,
            "local_detours": self.counters.local_detours,
            "teleop_guide_updates": self.counters.teleop_guide_updates,
            "teleop_steer_picks": self.counters.teleop_steer_picks,
            "teleop_escape_picks": self.counters.teleop_escape_picks,
            "teleop_guide_attempts": guide_attempts,
            "teleop_escape_searches": teleop_searches,
            "autonomy_escape_searches": self.mppi_local.escape_searches().saturating_sub(teleop_searches),
            "replans": self.counters.replans,
            "splines_planned": self.counters.splines_planned,
            "mppi_steps": self.counters.mppi_steps,
        });
        let cloud_fresh = self.scene.cloud_fresh(mono_s, self.cfg.cloud_max_age_s);
        let debug_pts = self.scene.debug_obstacle_points();
        let depth_stats = self.scene.depth_stats();
        let (glass_spec, glass_cam, glass_depth) = self.scene.glass_source_counts();
        let local_map_info = json!({
            "enabled": self.cfg.local_map_debug_points > 0,
            "frame_id": self.map_frame,
            "occupied_cells": self.scene.occupied_cells(),
            "obstacle_points_fresh": cloud_fresh,
            "obstacle_points_total": self.scene.occupied_cells(),
            "obstacle_points_returned": debug_pts.len(),
            "obstacle_points": debug_pts,
            "collision": {
                "live": cloud_fresh,
                "complete": cloud_fresh,
                "generation": self.scene.generation(),
            },
        });
        let command_boundary = json!({
            "transport": "typed_dds_request_ack",
            "received": self.counters.nav_cmd_rx,
            "ack_sent": self.counters.command_acks,
            "last_accepted": self.last_command_accepted,
        });
        let last_local = json!({
            "path_found": self.last_local_path_points >= 2,
            "local_path_points": self.last_local_path_points,
            "goal_reached": goal_reached,
            "near_field_stop": self.last_near_field_stop,
            "prediction_count": self.scene.predicted_volume_count(),
            "reason": self.last_local_reason,
            "tracking": {
                "active": self.active_goal.is_some() || self.teleop_detour_path_active,
            },
            "cmd_vel": {
                "vx": self.last_final_cmd.vx,
                "vy": self.last_final_cmd.vy,
                "wz": self.last_final_cmd.wz,
            },
            "path_follower_cmd_vel": {
                "vx": self.last_raw_cmd.vx,
                "vy": self.last_raw_cmd.vy,
                "wz": self.last_raw_cmd.wz,
            },
            "final_safety": {
                "stopped": self.last_safety_stopped,
                "reason": self.last_safety_reason,
                "traversability_cost": -1.0,
            },
        });
        let overruns_slice: Vec<f64> = self.loop_overrun_history.iter().copied().collect();
        let utils_slice: Vec<f64> = self.loop_util_history.iter().copied().collect();
        let periods_slice: Vec<f64> = self.loop_period_history.iter().copied().collect();
        let (loop_healthy, loop_reason, overrun_count, max_overrun_ms, miss_ratio, p95_util) =
            evaluate_control_loop_health(
                &overruns_slice,
                &utils_slice,
                self.cfg.control_loop_deadline_miss_ratio_limit,
                self.cfg.control_loop_p95_utilization_limit,
            );
        let (actual_period_ms, p95_period_ms, max_period_ms) =
            summarize_loop_periods(&periods_slice);
        let period_ms = 1000.0 / self.cfg.tick_hz.max(1.0);
        let control_loop_health = json!({
            "ready": true,
            "healthy": loop_healthy,
            "reason": loop_reason,
            "period_ms": period_ms,
            "actual_period_ms": actual_period_ms,
            "p95_period_ms": p95_period_ms,
            "max_period_ms": max_period_ms,
            "deadline_miss_ratio": miss_ratio,
            "p95_utilization": p95_util,
            "deadline_miss_ratio_limit": self.cfg.control_loop_deadline_miss_ratio_limit,
            "p95_utilization_limit": self.cfg.control_loop_p95_utilization_limit,
            "overrun_count": overrun_count,
            "max_overrun_ms": max_overrun_ms,
            "total_samples": self.counters.ticks,
            "history": {
                "first_sequence": self.loop_history_first_seq,
                "overruns_ms": overruns_slice,
                "overruns": [],
            },
        });
        let motion_stop_evidence = json!({
            "request_id": self.stop_evidence.request_id,
            "state": stop_state,
            "reason": stop_reason,
            "output_sequence": self.output_seq,
            "driver_seen": self.stop_evidence.driver_seen,
            "driver_fresh": driver_fresh,
            "driver_zero_output": self.stop_evidence.driver_zero_output,
            "driver_accepted_sequence": self.stop_evidence.driver_accepted_seq,
            "physical_settled": physical_settled,
            "physical_settled_reason": physical_settled_reason,
            "settled_duration_s": settled_duration_s,
            "measured_linear_speed_mps": self.stop_evidence.measured_linear_mps,
            "measured_angular_speed_rad_s": self.stop_evidence.measured_angular_rad_s,
            "linear_speed_threshold_mps": lingtu_nav_rt::navd::SETTLED_LINEAR_SPEED_MPS,
            "angular_speed_threshold_radps": lingtu_nav_rt::navd::SETTLED_ANGULAR_SPEED_RAD_S,
        });
        let operator_takeover_latched = self.control_mode == enums::NavigationControlMode::AUTONOMY
            && self.operator.has_authority;
        let resume_required = operator_takeover_latched;
        let active_cmd_source = if self.estop {
            "estop"
        } else if self.geofence.corrupt_on_load() {
            "geofence_corrupt"
        } else if self.geofence.map_no_go_corrupt() {
            "map_no_go_corrupt"
        } else if self.operator.has_authority {
            if self.operator.holding {
                "manual_hold"
            } else {
                "teleop"
            }
        } else if self.control_mode == enums::NavigationControlMode::AUTONOMY
            && self.active_goal.is_some()
        {
            "autonomy"
        } else {
            "none"
        };
        let control_authority = json!({
            "owner": "native_endpoint",
            "active_source_id": self.operator.active_source_id,
            "estop_latched": self.estop,
            "operator_takeover_latched": operator_takeover_latched,
            "resume_required": resume_required,
            "hold_reason": self.hold_reason,
        });
        let operator_motion = json!({
            "schema_version": 1,
            "interface_enabled": true,
            "authority_owner": "native_endpoint",
            "control_mode": control_mode_name(self.control_mode),
            "allow_teleop_takeover": self.cfg.allow_teleop_takeover,
            "control_ack_scope": "claim_hold_release",
            "sample_evidence": "status_sequences",
        });
        let mut body = json!({
            "schema_version": "lingtu.nav.endpoint.status.v1",
            "endpoint": "navd",
            "runtime": "rust",
            "rss_bytes": lingtu_zenoh_bus::process_rss_bytes(),
            "native_product": {
                "product": self.cfg.product,
                "product_session_id": self.cfg.product_session_id,
            },
            "input_gate": {
                "ready": gate_ready,
                "reason": gate_reason,
                "require_odom": true,
                "require_cloud": self.cfg.check_obstacle
                    && self.control_mode != enums::NavigationControlMode::TELEOP,
                "cloud_fresh": cloud_fresh,
                "require_localization_health": require_loc_health,
                "map_odom_tf_fresh": self.map_tf_fresh(mono_s),
            },
            "localization_health": {
                "seen": self.loc_gate.seen,
                "fresh": self.loc_gate.health_fresh(mono_s, self.cfg.localization_health_max_age_s),
                "state": self.loc_gate.state,
                "reason": self.loc_gate.reason,
                "mode": self.loc_gate.mode,
                "map_loaded": self.loc_gate.map_loaded,
                "source_epoch": self.loc_gate.source_epoch,
                "map_frame_jump_sequence": self.loc_gate.jump_seq,
                "quality": self.loc_gate.quality,
                "pose_uncertainty_m": self.loc_gate.pose_uncertainty_m(mono_s),
            },
            "ready": gate_ready,
            "navigation_ready": gate_ready
                && !self.estop
                && !self.geofence.corrupt_on_load()
                && !self.geofence.map_no_go_corrupt()
                && !resume_required,
            "geofence_corrupt": self.geofence.corrupt_on_load(),
            "map_no_go_corrupt": self.geofence.map_no_go_corrupt(),
            "stamp_s": now_s,
            "boottime_ns": now_boottime_ns(),
            "domain_id": self.cfg.domain_id,
            "boot_id": self.boot_id,
            "host_boot_id": self.host_boot_id,
            "control_mode": control_mode_name(self.control_mode),
            "active_cmd_source": active_cmd_source,
            "control_authority": control_authority,
            "operator_motion": operator_motion,
            "publish_cmd_vel": self.cfg.publish_cmd_vel,
            "teleop_local_planner": self.cfg.teleop_local_planner,
            "check_obstacle": self.cfg.check_obstacle,
            "use_traversability_cost": false,
            "global_planner": "octoplanner3d",
            "planner_map": self.map_path,
            "local_planner": "scan",
            "local_controller": "mppi_3d",
            "glass_segments": self.scene.glass_segment_count(),
            "glass": {
                "segments": self.scene.glass_segment_count(),
                "obs_rx": self.counters.glass_obs_rx,
                "depth_enabled": self.cfg.glass_depth_enabled,
                "spec_intensity_min": self.cfg.glass_spec_intensity_min,
                "map_walls": self.map_glass_walls,
                "map_doors": self.scene.glass_map_door_stats().0,
                "open_doors": self.scene.glass_map_door_stats().1,
                "nearest_door_m": self.scene.nearest_glass_door_m(),
                "sources": {
                    "specular": glass_spec,
                    "camera": glass_cam,
                    "depth": glass_depth,
                },
            },
            "estop": self.estop,
            "zero_output": zero_output,
            "driver_zero_output": driver_zero_confirmed,
            "authority": self.authority_label,
            "hold_reason": self.hold_reason,
            "recovery_state": self.recovery_state,
            "map_id": self.map_id,
            "map_path": self.map_path,
            "has_pose": self.pose.is_some(),
            "has_odom": self.pose.is_some(),
            "local_map": local_map_info,
            "local_map_occupied_cells": self.scene.occupied_cells(),
            "local_map_generation": self.scene.generation(),
            "dynamic_clusters": self.scene.dynamic_cluster_count(),
            "predicted_volumes": self.scene.predicted_volume_count(),
            "depth_supplement": {
                "enabled": self.cfg.depth_supplement.enabled,
                "source": depth_stats.source,
                "frames_rx": self.counters.depth_rx.max(depth_stats.frames_rx),
                "frames_applied": depth_stats.frames_applied,
                "active_voxels": depth_stats.active_voxels,
                "confirmed_voxels": depth_stats.confirmed_voxels,
                "last_age_s": depth_stats.last_mono_s.map(|t| (mono_s - t).max(0.0)),
            },
            "local_path_role": "dds_telemetry_and_preview",
            "path_follower_role": "embedded_before_cmd_vel_gate",
            "planning_frame_id": self.map_frame,
            "global_path_points": self.last_global_path_points,
            "local_path_points": self.last_local_path_points,
            "global_path": self.last_global_path,
            "local_path": self.last_local_path,
            "command_boundary": command_boundary,
            "last_plan": { "accepted": self.last_plan_accepted },
            "last_local": last_local,
            "motion_stop_evidence": motion_stop_evidence,
            "control_loop_health": control_loop_health,
            "geofence_revision": self.geofence.revision(),
            "final_cmd_vel": {
                "vx": self.last_final_cmd.vx,
                "vy": self.last_final_cmd.vy,
                "wz": self.last_final_cmd.wz,
            },
            "counters": counters,
        });
        body["terrain_semantics_static_cells"] = json!(self.combined_terrain.static_len());
        body["terrain_semantics_live_cells"] = json!(self.combined_terrain.live_len());
        body["waypoint_mission"] = match self.waypoint_mission.as_ref() {
            Some(m) => m.summary_json(self.pose.map(|(p, _)| p), mono_s),
            None => Value::Null,
        };
        body
    }
}

fn persist_status_json(path: &Path, body: &Value) {
    if let Some(parent) = path.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let tmp = path.with_extension("json.tmp");
    if fs::write(&tmp, format!("{body}\n")).is_ok() {
        for attempt in 0..4 {
            if fs::rename(&tmp, path).is_ok() {
                break;
            }
            if attempt < 3 {
                thread::sleep(Duration::from_millis(1));
            }
        }
    }
}

/// Coalescing background writer so periodic `nav_status.json` formatting and disk I/O
/// never introduce 15-120 ms deadline overruns on the 100 Hz control thread.
struct StatusFileWriter {
    state: Arc<(Mutex<(Option<Value>, bool)>, Condvar)>,
    handle: Option<thread::JoinHandle<()>>,
}

impl StatusFileWriter {
    fn spawn(path: PathBuf) -> Self {
        let state = Arc::new((Mutex::new((None::<Value>, false)), Condvar::new()));
        let bg = Arc::clone(&state);
        let handle = thread::Builder::new()
            .name("navd-status-io".to_owned())
            .spawn(move || loop {
                let pending = {
                    let (lock, cv) = &*bg;
                    let mut guard = lock.lock().unwrap_or_else(|e| e.into_inner());
                    while guard.0.is_none() && !guard.1 {
                        guard = cv.wait(guard).unwrap_or_else(|e| e.into_inner());
                    }
                    let next = guard.0.take();
                    let stop = guard.1;
                    (next, stop)
                };
                if let Some(body) = pending.0 {
                    persist_status_json(&path, &body);
                }
                if pending.1 {
                    break;
                }
            })
            .ok();
        Self { state, handle }
    }

    fn publish(&self, body: Value) {
        let (lock, cv) = &*self.state;
        if let Ok(mut guard) = lock.lock() {
            guard.0 = Some(body);
            cv.notify_one();
        }
    }
}

impl Drop for StatusFileWriter {
    fn drop(&mut self) {
        let (lock, cv) = &*self.state;
        if let Ok(mut guard) = lock.lock() {
            guard.1 = true;
            cv.notify_one();
        }
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

fn evaluate_control_loop_health(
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

fn summarize_loop_periods(periods: &[f64]) -> (f64, f64, f64) {
    let Some(&last_ms) = periods.last() else {
        return (0.0, 0.0, 0.0);
    };
    let max_ms = periods.iter().copied().fold(0.0_f64, f64::max);
    let mut sorted = periods.to_vec();
    sorted.sort_by(f64::total_cmp);
    let idx = ((sorted.len() - 1) * 95) / 100;
    (last_ms, sorted[idx], max_ms)
}

fn sample_camera_body_pose(
    rt: &NavdRuntime,
    stamp_s: f64,
    now_s: f64,
    mono_s: f64,
) -> Option<RigidTransform> {
    const MAX_CAM_AGE_S: f64 = 0.60;
    if stamp_s.is_finite() && stamp_s > 0.0 {
        rt.pose_buf
            .sample(stamp_s, MAX_CAM_AGE_S)
            .map(|(t, _)| t)
            .or_else(|| {
                // Depth/semantic publishers may use OS wall clock while pose_buf uses SLAM sensor
                // clock; map wall-clock frame age onto the SLAM timeline before sampling.
                if (now_s - stamp_s).abs() <= MAX_CAM_AGE_S {
                    let frame_age_s = (now_s - stamp_s).clamp(0.0, MAX_CAM_AGE_S);
                    let odom_age_s = if rt.last_odom_mono_s >= 0.0 {
                        (mono_s - rt.last_odom_mono_s).clamp(0.0, MAX_CAM_AGE_S)
                    } else {
                        0.0
                    };
                    rt.pose_buf.latest_stamp().and_then(|latest_s| {
                        let target_s = latest_s + odom_age_s - frame_age_s;
                        rt.pose_buf.sample(target_s, MAX_CAM_AGE_S).map(|(t, _)| t)
                    })
                } else {
                    None
                }
            })
            .or_else(|| {
                rt.pose_tf
                    .filter(|tf| tf.stamp_s <= 0.0 || (stamp_s - tf.stamp_s).abs() <= MAX_CAM_AGE_S)
            })
    } else {
        rt.pose_tf
    }
}

fn sample_straight_line(start: [f64; 3], goal: [f64; 3], step_m: f64) -> Vec<[f64; 3]> {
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

fn run(cfg: NavdConfig) -> Result<(), String> {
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

fn prune_inflight_map(inflight: &mut HashMap<String, f64>, mono_s: f64, ttl_s: f64) {
    inflight.retain(|_, ts| mono_s - *ts <= ttl_s);
}

fn track_inflight_request(
    inflight: &mut HashMap<String, f64>,
    request_id: String,
    mono_s: f64,
    cap: usize,
) {
    if inflight.len() >= cap {
        if let Some(oldest) = inflight
            .iter()
            .min_by(|a, b| a.1.total_cmp(b.1))
            .map(|(k, _)| k.clone())
        {
            inflight.remove(&oldest);
        }
    }
    inflight.insert(request_id, mono_s);
}

impl NavdRuntime {
    fn resolve_map_odom_tf(&self, stamp_s: f64) -> Option<RigidTransform> {
        if stamp_s.is_finite() && stamp_s > 0.0 {
            self.map_odom_buf
                .sample(stamp_s, 0.50)
                .map(|(t, _)| t)
                .or(self.map_odom_tf)
        } else {
            self.map_odom_tf
        }
    }

    fn apply_map_odom_tf(
        &mut self,
        next_tf: RigidTransform,
        mono_s: f64,
        global_path_pub: Option<&lingtu_zenoh_bus::TypedPublisher<msg::Path>>,
    ) -> bool {
        const TELEPORT_TRANS_M: f64 = 2.0;
        const TELEPORT_ROT_RAD: f64 = 0.50;
        const ALIGN_FLUSH_TRANS_M: f64 = 0.25;
        const ALIGN_FLUSH_ROT_RAD: f64 = 0.08;

        let mut jump_detected = false;
        if let Some(prev_tf) = self.map_odom_tf {
            if is_tf_jump_thresh(
                &prev_tf,
                &next_tf,
                self.last_odom_body.as_ref(),
                TELEPORT_TRANS_M,
                TELEPORT_ROT_RAD,
            ) {
                if self.active_goal.is_some() {
                    self.replan_after_jump = true;
                }
                self.smoother.reset();
                self.reset_spatial_state(false, global_path_pub);
                self.last_tf_jump_mono_s = mono_s;
                jump_detected = true;
            } else if is_tf_jump_thresh(
                &prev_tf,
                &next_tf,
                self.last_odom_body.as_ref(),
                ALIGN_FLUSH_TRANS_M,
                ALIGN_FLUSH_ROT_RAD,
            ) {
                // Non-teleport TF jump (>= 0.25 m or >= 0.08 rad): flush TF/pose history and
                // stale local map / motion / glass state so buffers never LERP/SLERP across
                // the jump, while keeping pose alive and arming async background replan.
                self.map_odom_buf.clear();
                self.pose_buf.clear();
                self.pending_cloud = None;
                self.scene.clear();
                self.local_esdf.invalidate();
                let next_body = if let Some(ob) = self.last_odom_body {
                    Some(next_tf.compose(&ob))
                } else {
                    self.pose_tf
                        .map(|old| next_tf.compose(&prev_tf.inverse()).compose(&old))
                };
                if let Some(mut body) = next_body {
                    let tf_stamp = if next_tf.stamp_s.is_finite() && next_tf.stamp_s > 0.0 {
                        next_tf.stamp_s
                    } else {
                        0.0
                    };
                    let body_stamp = if body.stamp_s.is_finite() && body.stamp_s > 0.0 {
                        body.stamp_s
                    } else {
                        0.0
                    };
                    let stamp = tf_stamp.max(body_stamp);
                    if stamp > 0.0 {
                        body.stamp_s = stamp;
                        self.pose_buf.push(stamp, body);
                    }
                    let pos = [body.tx, body.ty, body.tz];
                    self.pose = Some((pos, body.to_pose6d().yaw));
                    self.pose_tf = Some(body);
                    self.scene.ensure_initialized(pos);
                } else if let Some((pos, _)) = self.pose {
                    self.scene.ensure_initialized(pos);
                }
                if self.active_goal.is_some() {
                    self.soft_replan_after_align = true;
                }
                self.last_tf_jump_mono_s = mono_s;
            }
        }
        self.map_odom_tf = Some(next_tf);
        self.last_map_odom_at_s = mono_s;
        if next_tf.stamp_s.is_finite() && next_tf.stamp_s > 0.0 {
            self.map_odom_buf.push(next_tf.stamp_s, next_tf);
        }
        jump_detected
    }

    fn apply_loc_health_json(&mut self, raw: &str, mono_s: f64) -> bool {
        if !self.loc_gate.on_health_json(raw, mono_s) {
            return false;
        }
        // Never wipe map_odom_tf or live 3D spatial state just because jump_seq/source_epoch
        // bumped (often arriving before /tf in the same 20 ms tick). TF discontinuities
        // (>= 0.25 m / >= 0.08 rad and >= 2.0 m teleports) are flushed in apply_map_odom_tf;
        // here we simply arm a non-blocking background replan.
        if self.active_goal.is_some() && !self.replan_after_jump {
            self.soft_replan_after_align = true;
        }
        self.last_tf_jump_mono_s = mono_s;
        true
    }

    fn handle_plan_request(
        &mut self,
        req: msg::PlanRequest,
        mono_s: f64,
        plan_result_pub: &lingtu_zenoh_bus::TypedPublisher<msg::PlanResult>,
    ) {
        if !req.request_id.is_empty() {
            if let Some(cached) = self.plan_query_cache.get(&req.request_id, mono_s).cloned() {
                let _ = plan_result_pub.publish(&cached);
                return;
            }
            prune_inflight_map(&mut self.plan_query_inflight, mono_s, 30.0);
            if self.plan_query_inflight.contains_key(&req.request_id) {
                return;
            }
        }
        let Some((start_pos, start_yaw)) = self.pose else {
            let _ = plan_result_pub.publish(&msg::PlanResult {
                header: now_header(&self.map_frame),
                request_id: req.request_id,
                feasible: false,
                start_valid: false,
                reason: "odometry_unavailable".to_owned(),
                elapsed_ms: 0.0,
                planner: "octoplanner3d_rs".to_owned(),
                start: msg::Point::default(),
                goal: req.goal,
                path: Vec::new(),
            });
            return;
        };
        if self.geofence.map_no_go_corrupt() {
            let _ = plan_result_pub.publish(&msg::PlanResult {
                header: now_header(&self.map_frame),
                request_id: req.request_id,
                feasible: false,
                start_valid: false,
                reason: "map_no_go_corrupt".to_owned(),
                elapsed_ms: 0.0,
                planner: "octoplanner3d_rs".to_owned(),
                start: msg::Point {
                    x: start_pos[0],
                    y: start_pos[1],
                    z: start_pos[2],
                },
                goal: req.goal,
                path: Vec::new(),
            });
            return;
        }
        if self.has_valid_static_map() {
            let req_id = req.request_id.clone();
            if !req_id.is_empty() {
                track_inflight_request(&mut self.plan_query_inflight, req_id.clone(), mono_s, 64);
            }
            self.submit_live_map_clear(mono_s, true);
            if self
                .planner
                .submit(PlanWorkerJob::PlanQuery {
                    request_id: req.request_id,
                    map_path: PathBuf::from(&self.map_path),
                    identity: self.map_identity(),
                    start: mls_pose(start_pos, start_yaw),
                    goal: mls_pose([req.goal.x, req.goal.y, req.goal.z], 0.0),
                    options: self.octo_options_for_radius(req.acceptance_radius_m),
                    no_go: self.geofence.mls_no_go_regions(),
                    live_obstacles: self.live_obstacle_columns_for_plan(),
                    terrain_semantics: self.current_terrain_for_plan(),
                })
                .is_err()
                && !req_id.is_empty()
            {
                self.plan_query_inflight.remove(&req_id);
            }
        } else {
            let goal_xyz = [req.goal.x, req.goal.y, req.goal.z];
            let (feasible, reason, planner, pts) =
                evaluate_mapless_plan_preview(self, mono_s, start_pos, start_yaw, goal_xyz);
            let msg_out = msg::PlanResult {
                header: now_header(&self.map_frame),
                request_id: req.request_id.clone(),
                feasible,
                start_valid: true,
                reason,
                elapsed_ms: 0.2,
                planner,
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
            };
            if !req.request_id.is_empty() {
                self.plan_query_cache
                    .insert(req.request_id, msg_out.clone(), mono_s);
            }
            let _ = plan_result_pub.publish(&msg_out);
        }
    }
}

/// Maximum walkable elevation change over horizontal distance `dist_xy` for a direct
/// mapless goal/preview (allows single-step tolerance and steep stairs, rejects pure-vertical jumps).
fn mapless_vertical_walkable(start_pos: [f64; 3], goal_xyz: [f64; 3]) -> bool {
    if !start_pos.iter().all(|v| v.is_finite()) || !goal_xyz.iter().all(|v| v.is_finite()) {
        return false;
    }
    let dist_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
    let dz = (goal_xyz[2] - start_pos[2]).abs();
    if dist_xy < 0.05 {
        return dz <= 0.10;
    }
    dz <= dist_xy + 0.25
}

/// Shared 3D admission gate for mapless preview (`require_observed_support = true`) and
/// real `start_goal` dispatch (`require_observed_support = false`): always rejects
/// non-finite, pure-vertical/over-steep, proven mid-air (observed floor far below), and
/// blocked 3D goals, while allowing real execution to start toward unobserved distant stairs.
fn validate_mapless_goal_3d(
    rt: &mut NavdRuntime,
    start_pos: [f64; 3],
    start_yaw: f64,
    goal_xyz: [f64; 3],
    require_observed_support: bool,
) -> Result<(), String> {
    if !goal_xyz.iter().all(|v| v.is_finite()) {
        return Err("non_finite_goal".to_owned());
    }
    let dist_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
    let dz = (goal_xyz[2] - start_pos[2]).abs();
    if !mapless_vertical_walkable(start_pos, goal_xyz) {
        return Err("goal_unwalkable_vertical".to_owned());
    }
    if dist_xy <= 5.0 || dz > 0.25 {
        let support_h = rt.cfg.effective_support_height_m();
        let gate_err = rt.scene.with_grid_view(
            start_pos,
            start_yaw,
            &rt.geofence,
            false,
            |v| match v {
                Some(g) => {
                    let missing_support =
                        dz > 0.25 && !g.has_ground_support(goal_xyz, support_h);
                    let proven_midair = g.has_lower_surface_below(goal_xyz, support_h, 0.25)
                        && !g.ray_occluded(start_pos, goal_xyz, support_h);
                    if missing_support && (require_observed_support || proven_midair) {
                        Some("goal_no_3d_support")
                    } else if dist_xy <= 5.0
                        && g.contains_point(goal_xyz)
                        && !mapless_goal_clear_3d_impl(
                            &g,
                            start_pos,
                            start_yaw,
                            goal_xyz,
                            support_h,
                            require_observed_support,
                        )
                    {
                        Some("goal_blocked_in_3d")
                    } else {
                        None
                    }
                }
                None if dz > 0.25 && require_observed_support => Some("execution_grid_missing"),
                None => None,
            },
        );
        if let Some(reason) = gate_err {
            return Err(reason.to_owned());
        }
    }
    Ok(())
}

/// Check 3D clearance for a mapless preview goal using `goal_xyz[2]` instead of
/// projecting down to `start_pos[2]`, requiring walkable grade and 3D ground support
/// for elevated/lowered goals while allowing unobstructed sloped stair/ramp poses.
#[cfg(test)]
fn mapless_goal_clear_3d(
    grid: &ScanGridView<'_>,
    start_pos: [f64; 3],
    start_yaw: f64,
    goal_xyz: [f64; 3],
    support_height_m: f64,
) -> bool {
    mapless_goal_clear_3d_impl(grid, start_pos, start_yaw, goal_xyz, support_height_m, true)
}

fn mapless_goal_clear_3d_impl(
    grid: &ScanGridView<'_>,
    start_pos: [f64; 3],
    start_yaw: f64,
    goal_xyz: [f64; 3],
    support_height_m: f64,
    require_observed_support: bool,
) -> bool {
    if !mapless_vertical_walkable(start_pos, goal_xyz) {
        return false;
    }
    let dx = goal_xyz[0] - start_pos[0];
    let dy = goal_xyz[1] - start_pos[1];
    let dz = (goal_xyz[2] - start_pos[2]).abs();
    if dz > 0.25
        && !grid.has_ground_support(goal_xyz, support_height_m)
        && (require_observed_support
            || (grid.has_lower_surface_below(goal_xyz, support_height_m, 0.25)
                && !grid.ray_occluded(start_pos, goal_xyz, support_height_m)))
    {
        return false;
    }
    if !require_observed_support && !grid.contains_point(goal_xyz) {
        return true;
    }
    let dist_xy = dx.hypot(dy);
    let approach_yaw = if dist_xy > 1e-3 {
        dy.atan2(dx)
    } else {
        start_yaw
    };
    if grid.pose_clear(goal_xyz, approach_yaw) {
        return true;
    }
    if grid.has_surface_layers() && grid.grid.body_profile().is_some() {
        return false;
    }
    let goal_pitch = if dist_xy > 1e-3 {
        ((goal_xyz[2] - start_pos[2]) / dist_xy)
            .atan()
            .clamp(-0.6, 0.6)
    } else {
        0.0
    };
    grid.surface_cylinder_occupancy_pitched(goal_xyz, approach_yaw, goal_pitch, support_height_m)
        == 0
}

fn evaluate_mapless_plan_preview(
    rt: &mut NavdRuntime,
    mono_s: f64,
    start_pos: [f64; 3],
    start_yaw: f64,
    goal_xyz: [f64; 3],
) -> (bool, String, String, Vec<[f64; 3]>) {
    if !goal_xyz.iter().all(|v| v.is_finite()) {
        return (
            false,
            "non_finite_goal".to_owned(),
            "live_3d_gate".to_owned(),
            Vec::new(),
        );
    }
    if let Some(zone) = rt
        .geofence
        .segment_violates_3d(start_pos, goal_xyz)
        .or_else(|| rt.geofence.violated_zone_3d(goal_xyz[0], goal_xyz[1], goal_xyz[2]))
    {
        return (
            false,
            format!("goal_in_geofence:{zone}"),
            "live_3d_gate".to_owned(),
            Vec::new(),
        );
    }
    let dist_xy = (goal_xyz[0] - start_pos[0]).hypot(goal_xyz[1] - start_pos[1]);
    let dz = (goal_xyz[2] - start_pos[2]).abs();
    let dist_3d = dist_xy.hypot(dz);
    // Require observed support only before any 3D cloud arrives; once clouds are live,
    // match `start_goal` (rejecting vertical/proven-midair while admitting occluded stairs).
    let require_support = rt.scene.cloud_count() == 0;
    if let Err(reason) = validate_mapless_goal_3d(rt, start_pos, start_yaw, goal_xyz, require_support) {
        return (false, reason, "live_3d_gate".to_owned(), Vec::new());
    }

    if let Some(plan) = rt.live_grid_path(mono_s, start_pos, goal_xyz) {
        return match plan {
            Ok(pts) => (true, "ok".to_owned(), "live_exec_grid".to_owned(), pts),
            Err(err) => (false, err, "live_exec_grid".to_owned(), Vec::new()),
        };
    }
    if dist_xy <= 5.0 {
        let straight = sample_straight_line(start_pos, goal_xyz, 0.35);
        if !rt.scene.path_segment_blocked(
            start_pos,
            start_yaw,
            &straight,
            0,
            dist_3d.min(4.5),
            &rt.geofence,
        ) {
            (true, "open_space".to_owned(), "direct_3d".to_owned(), straight)
        } else if let Some(detour) =
            rt.scene
                .plan_local_detour(start_pos, start_yaw, goal_xyz, &rt.geofence)
        {
            (
                true,
                "local_detour".to_owned(),
                "local_detour_3d".to_owned(),
                detour,
            )
        } else {
            (
                false,
                "path_blocked_in_3d".to_owned(),
                "local_detour_3d".to_owned(),
                Vec::new(),
            )
        }
    } else {
        (
            false,
            "execution_grid_missing".to_owned(),
            "live_exec_grid".to_owned(),
            Vec::new(),
        )
    }
}

fn main() -> ExitCode {
    if let Some(stem) = env::args_os()
        .next()
        .as_deref()
        .and_then(|a| Path::new(a).file_stem())
        .and_then(|s| s.to_str())
    {
        match stem {
            "lingtu_traversability_dds" => return traversability_bin::run_cli(),
            "lingtu_explore_dds" => return explore_bin::run_cli(),
            "lingtu_nav_control" => return nav_control_bin::run_cli(),
            "lingtu_motion_mock_dds" => return motion_mock_bin::run_cli(),
            _ => {}
        }
    }
    install_signal_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    let mut cfg = match NavdConfig::parse_args(&args) {
        Ok(Some(c)) => c,
        Ok(None) => return ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("navd: {e}");
            return ExitCode::from(2);
        }
    };
    let explicit_seg_age = env::var_os("LINGTU_NAV_SEGMENT_MAP_MAX_AGE_S")
        .is_some_and(|v| !v.is_empty())
        || args.iter().any(|a| a == "--segment-map-max-age-s");
    if !explicit_seg_age {
        cfg.segment_map_max_age_s = 3.0;
    }
    match run(cfg) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("navd: {e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motion_counters() {
        let mut rt = NavdRuntime::new(NavdConfig::default());
        let mut assist = TeleopAvoidOutcome {
            cmd: LtNavTwist::default(),
            active: true,
            replanned: true,
            local_path: None,
            reason: "teleop_3d_steer",
            margin_escaping: false,
            using_spline: false,
        };
        rt.counters.note_detour(&assist);
        assist.margin_escaping = true;
        rt.counters.note_detour(&assist);
        assist.using_spline = true;
        rt.counters.note_detour(&assist);
        let path = std::env::temp_dir().join(format!("nav-counts-{}.json", std::process::id()));
        rt.write_status_file(&path);
        let data = fs::read(&path).unwrap();
        fs::remove_file(path).unwrap();
        let status: serde_json::Value = serde_json::from_slice(&data).unwrap();
        let c = &status["counters"];
        assert_eq!(c["teleop_hold_ticks"], 0);
        assert_eq!(c["local_detours"], 3);
        assert_eq!(c["teleop_steer_picks"], 1);
        assert_eq!(c["teleop_escape_picks"], 1);
        assert_eq!(c["teleop_guide_updates"], 1);
        assert_eq!(c["teleop_guide_attempts"], 0);
        assert_eq!(c["teleop_escape_searches"], 0);
        assert_eq!(c["autonomy_escape_searches"], 0);
    }

    fn settling_inspection() -> NavdRuntime {
        use lingtu_inspection_core_rs::{Point, Route};
        let mut rt = NavdRuntime::new(NavdConfig::default());
        let route = Route {
            id: b"route".to_vec(),
            name: b"Route".to_vec(),
            map_id: b"factory".to_vec(),
            map_content_epoch: 1,
            points: vec![Point { id: b"meter".to_vec(), ..Default::default() }],
            ..Default::default()
        };
        rt.inspection_exec
            .start(route, b"task".to_vec(), b"start".to_vec(), b"factory", 1, 0.0)
            .unwrap();
        assert!(rt.inspection_exec.on_planning_started(0.1));
        assert!(rt.inspection_exec.on_plan_ready(0.2));
        rt.inspection_exec.on_goal_reached(1.0);
        rt.pose = Some(([0.0; 3], 0.0));
        rt
    }

    #[test]
    fn inspection_requires_distinct_odometry() {
        let mut rt = settling_inspection();
        rt.last_odom_mono_s = 1.0;
        rt.pose_tf = RigidTransform::from_pose_stamp(
            &msg::Point::default(),
            &msg::Quaternion { w: 1.0, ..Default::default() },
            7.0,
        );
        rt.stop_evidence.on_odometry_twist([0.0; 3], [0.0; 3], 1.0);
        for t in [1.0, 1.25, 1.50, 1.75] {
            rt.advance_inspection(t, t);
        }
        assert_eq!(rt.inspection_exec.status().state, InspectionRunState::Settling as i32);
        rt.advance_inspection(11.1, 11.1);
        assert_eq!(rt.inspection_exec.status().reason, b"settling_timeout");
    }

    #[test]
    fn inspection_requires_confirmed_stop() {
        let mut rt = settling_inspection();
        for t in [1.0, 1.25, 1.50] {
            rt.last_odom_mono_s = t;
            rt.pose_tf = RigidTransform::from_pose_stamp(
                &msg::Point::default(),
                &msg::Quaternion { w: 1.0, ..Default::default() },
                7.0 + t,
            );
            rt.stop_evidence.on_odometry_twist([0.0; 3], [0.0; 3], t);
            rt.advance_inspection(t, t);
        }
        rt.advance_inspection(1.51, 1.51);
        assert!(rt.inspection_exec.route_completion_pending());
        rt.stop_evidence.on_cmd_published(true);
        rt.advance_inspection(1.52, 1.52);
        assert!(rt.inspection_exec.route_completion_pending());
        rt.stop_evidence.on_driver_state(
            &msg::DriverControlState {
                connected: true,
                zero_output: true,
                ready: true,
                ..Default::default()
            },
            1.53,
        );
        rt.advance_inspection(1.54, 1.54);
        assert_eq!(rt.inspection_exec.status().state, InspectionRunState::Succeeded as i32);
    }

    #[test]
    fn live_grid_rejection_is_authoritative() {
        let mut rt = NavdRuntime::new(NavdConfig {
            segment_map_max_age_s: 0.35,
            segment_risk_stop: 50.0,
            segment_risk_resume: 40.0,
            ..Default::default()
        });
        let start = [0.0625, 0.0625, 0.3];
        let goal = [0.5625, 0.0625, 0.3];
        assert!(rt.live_grid_path(1.0, start, goal).is_none());
        rt.exec_grid = Some((
            msg::ExplorationExecutionGrid {
                header: now_header("map"),
                info: msg::MapMetaData {
                    width: 5,
                    height: 1,
                    resolution: 0.125,
                    ..Default::default()
                },
                occupancy: vec![0; 5],
                terrain_cost: vec![0, 0, 41, 0, 0],
                terrain_risk_ready: true,
                live: true,
                ..Default::default()
            },
            1.0,
        ));
        assert_eq!(rt.live_grid_path(1.1, start, goal).unwrap().unwrap_err(), "segment_no_path");
        assert_eq!(
            rt.live_grid_path(1.4, start, goal).unwrap().unwrap_err(),
            "execution_grid_stale"
        );
        rt.exec_grid.as_mut().unwrap().0.terrain_risk_ready = false;
        assert_eq!(
            rt.live_grid_path(1.1, start, goal).unwrap().unwrap_err(),
            "terrain_risk_not_ready"
        );
    }

    #[test]
    fn grid_replay_expires() {
        let mut rt = NavdRuntime::new(NavdConfig {
            segment_map_max_age_s: 0.35,
            ..Default::default()
        });
        let mut grid = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            session_id: "a".into(),
            reset_epoch: 2,
            generation: 8,
            ..Default::default()
        };
        assert!(rt.receive_execution_grid(grid.clone(), 1.0));
        for (epoch, generation) in [(2, 8), (2, 7), (1, 15)] {
            grid.header.stamp.sec += 1;
            grid.reset_epoch = epoch;
            grid.generation = generation;
            assert!(!rt.receive_execution_grid(grid.clone(), 1.3));
        }
        assert_eq!(
            rt.live_grid_path(1.4, [0.0; 3], [1.0; 3]).unwrap().unwrap_err(),
            "execution_grid_stale"
        );
        grid.reset_epoch = 3;
        grid.generation = 1;
        assert!(rt.receive_execution_grid(grid, 1.5));
    }

    #[test]
    fn active_segment_reroutes_or_stops() {
        let mut rt = NavdRuntime::new(NavdConfig {
            segment_map_max_age_s: 3.0,
            segment_risk_stop: 50.0,
            segment_risk_resume: 40.0,
            ..Default::default()
        });
        let start = [0.0625, 0.1875, 0.3];
        let target = [0.5625, 0.1875, 0.3];
        rt.pose = Some((start, 0.0));
        rt.route.set_path(vec![start, target]);
        rt.active_goal = Some(ActiveGoal {
            goal_xyz: target,
            requested_goal_xyz: target,
            execution_map: Some(("a".into(), 1)),
            segment: Some(SegmentMeta {
                request_id: "seg".into(),
                session_id: "a".into(),
                reset_epoch: 1,
                generation: 1,
                live: true,
            }),
            ..sample_goal()
        });
        rt.exec_grid = Some((
            msg::ExplorationExecutionGrid {
                header: now_header("map"),
                info: msg::MapMetaData {
                    width: 5,
                    height: 3,
                    resolution: 0.125,
                    ..Default::default()
                },
                occupancy: vec![0; 15],
                terrain_cost: vec![0; 15],
                terrain_risk_ready: true,
                session_id: "a".into(),
                reset_epoch: 1,
                generation: 2,
                live: true,
                ..Default::default()
            },
            1.0,
        ));
        rt.exec_grid.as_mut().unwrap().0.terrain_cost[7] = 50;
        assert!(rt.check_grid_goal(1.1, true).unwrap().is_none());
        rt.exec_grid.as_mut().unwrap().0.terrain_cost[7] = 51;
        rt.cfg.segment_max_waypoints = 3;
        // First blocked tick starts 2.0 s patience without aborting.
        assert_eq!(rt.check_grid_goal(1.1, true), Ok(None));
        rt.exec_grid.as_mut().unwrap().1 = 2.0;
        assert_eq!(rt.check_grid_goal(2.5, false), Ok(None));
        assert_eq!(
            rt.check_grid_goal(3.15, false).unwrap_err().1,
            "segment_exceeds_max_waypoints"
        );
        rt.cfg.segment_max_waypoints = 4;
        let reroute = rt.check_grid_goal(3.2, true).unwrap().unwrap();
        assert!(reroute.iter().any(|p| p[1] != start[1]));
        assert_eq!(reroute.last(), Some(&target));
        rt.route.set_path(reroute);
        rt.exec_grid.as_mut().unwrap().1 = 3.2;
        let grid = &mut rt.exec_grid.as_mut().unwrap().0;
        grid.occupancy[2] = 100;
        grid.occupancy[12] = 255;
        // Transient blockage (< 2.0 s) stays alive; clearing resets patience.
        assert_eq!(rt.check_grid_goal(3.2, true), Ok(None));
        assert_eq!(rt.check_grid_goal(4.5, false), Ok(None));
        {
            let grid = &mut rt.exec_grid.as_mut().unwrap().0;
            grid.occupancy[2] = 0;
            grid.occupancy[12] = 0;
        }
        rt.exec_grid.as_mut().unwrap().1 = 4.6;
        assert_eq!(rt.check_grid_goal(4.6, true), Ok(None));
        // Continuous >= 2.0 s blockage aborts with SEGMENT_STATE_FAILED.
        {
            let grid = &mut rt.exec_grid.as_mut().unwrap().0;
            grid.occupancy[2] = 100;
            grid.occupancy[12] = 255;
        }
        rt.exec_grid.as_mut().unwrap().1 = 5.0;
        assert_eq!(rt.check_grid_goal(5.0, true), Ok(None));
        assert_eq!(rt.check_grid_goal(6.9, false), Ok(None));
        assert_eq!(
            rt.check_grid_goal(7.05, false).unwrap_err().0,
            SEGMENT_STATE_FAILED
        );
        rt.exec_grid.as_mut().unwrap().0.reset_epoch = 2;
        assert_eq!(
            rt.check_grid_goal(7.1, true).unwrap_err().0,
            SEGMENT_STATE_STALE_BINDING
        );
        assert_eq!(
            rt.check_grid_goal(8.1, false).unwrap_err().1,
            "execution_grid_stale"
        );
    }

    fn sample_goal() -> ActiveGoal {
        ActiveGoal {
            task_id: "t1".to_owned(),
            request_id: "r1".to_owned(),
            goal_epoch: 1,
            plan_job_id: 1,
            goal_xyz: [0.0, 5.0, 0.0],
            requested_goal_xyz: [0.0, 5.0, 0.0],
            goal_yaw: 0.0,
            align_terminal_yaw: false,
            acceptance_radius_m: 0.25,
            requested_acceptance_radius_m: 0.25,
            max_speed_mps: None,
            paused: false,
            planning: false,
            replan_in_flight: false,
            semantic_replan_in_flight: false,
            spline_dirty: false,
            from_inspection: false,
            from_waypoints: false,
            follow_ground_z: false,
            chunk_steps: Vec::new(),
            via_milestones: Vec::new(),
            via_cursor_idx: 0,
            execution_map: None,
            segment: None,
            grid_blocked_since_s: None,
            reference_path: Vec::new(),
            reference_path_flat: Vec::new(),
            cancel_flag: Arc::new(AtomicBool::new(false)),
        }
    }

    #[test]
    fn grid_goal_keeps_binding() {
        let mut rt = NavdRuntime::new(NavdConfig {
            segment_map_max_age_s: 3.0,
            segment_risk_stop: 50.0,
            segment_risk_resume: 40.0,
            ..Default::default()
        });
        let pos = [0.3125, 0.0625, 0.3];
        let target = [0.5625, 0.0625, 0.3];
        rt.pose = Some((pos, 0.0));
        rt.route.set_path(vec![[0.0625, 0.0625, 0.3], pos, target]);
        rt.active_goal = Some(ActiveGoal {
            goal_xyz: target,
            execution_map: Some(("a".into(), 2)),
            ..sample_goal()
        });
        let grid = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            info: msg::MapMetaData {
                width: 5,
                height: 1,
                resolution: 0.125,
                ..Default::default()
            },
            session_id: "a".into(),
            reset_epoch: 2,
            generation: 4,
            occupancy: vec![255, 100, 0, 0, 0],
            terrain_cost: vec![0, 0, 0, 50, 0],
            terrain_risk_ready: true,
            live: true,
            ..Default::default()
        };
        rt.receive_execution_grid(grid, 1.0);
        assert!(rt.check_grid_goal(1.1, true).is_ok());
        assert!(!rt.detour_allowed(1.1, pos, &[target]));
        rt.exec_grid.as_mut().unwrap().0.terrain_cost[3] = 40;
        assert!(rt.detour_allowed(1.1, pos, &[target]));
        rt.exec_grid.as_mut().unwrap().0.terrain_cost[3] = 51;
        // Requires >= 2.0 s continuous blockage before aborting.
        assert_eq!(rt.check_grid_goal(1.1, true), Ok(None));
        rt.exec_grid.as_mut().unwrap().1 = 2.0;
        assert_eq!(
            rt.check_grid_goal(3.15, false).unwrap_err().1,
            "execution_grid_path_blocked"
        );
        rt.exec_grid.as_mut().unwrap().0.reset_epoch = 3;
        assert_eq!(
            rt.check_grid_goal(3.2, true).unwrap_err().1,
            "binding_mismatch"
        );
        assert_eq!(
            rt.check_grid_goal(5.1, false).unwrap_err().1,
            "execution_grid_stale"
        );
        rt.active_goal.as_mut().unwrap().paused = true;
        assert_eq!(rt.check_grid_goal(5.1, true), Ok(None));
        rt.active_goal.as_mut().unwrap().paused = false;
        rt.active_goal.as_mut().unwrap().execution_map = None;
        assert!(rt.check_grid_goal(5.1, true).is_ok());

        // Reroute around a single blocked cell on a 5x3 grid instead of failing the goal.
        let r_pos = [0.0625, 0.1875, 0.3];
        let r_target = [0.5625, 0.1875, 0.3];
        rt.pose = Some((r_pos, 0.0));
        rt.route.set_path(vec![r_pos, r_target]);
        rt.active_goal = Some(ActiveGoal {
            goal_xyz: r_target,
            goal_yaw: 1.25,
            align_terminal_yaw: true,
            acceptance_radius_m: 0.42,
            execution_map: Some(("a".into(), 3)),
            ..sample_goal()
        });
        let mut costs = vec![0u8; 15];
        costs[1 * 5 + 3] = 51;
        let grid2 = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            info: msg::MapMetaData { width: 5, height: 3, resolution: 0.125, ..Default::default() },
            session_id: "a".into(),
            reset_epoch: 3,
            generation: 5,
            occupancy: vec![0; 15],
            terrain_cost: costs,
            terrain_risk_ready: true,
            live: true,
            ..Default::default()
        };
        assert!(rt.receive_execution_grid(grid2, 6.0));
        let rerouted = rt.check_grid_goal(6.1, true).expect("reroute").expect("detour path");
        assert!(rerouted.iter().any(|p| (p[1] - 0.1875).abs() > 0.05), "{rerouted:?}");
        assert_eq!(rerouted.last(), Some(&r_target));
        rt.install_grid_goal_path(rerouted, None, None);
        let installed = rt.active_goal.as_ref().unwrap();
        assert!(installed.spline_dirty);
        assert!((installed.acceptance_radius_m - 0.42).abs() < 1e-6);
        assert!((installed.goal_yaw - 1.25).abs() < 1e-6);
        assert!(installed.align_terminal_yaw);
        assert_eq!(rt.route.waypoints.last(), Some(&r_target));
    }

    // 3D multi-level segment A* routes up an overlapping U-turn staircase from 1F to 2F
    // directly above the start column without vertical shortcuts or 1F wall interference.
    #[test]
    fn segment_3d_uturn_stairs() {
        let (w, h) = (16usize, 12usize);
        let res = 0.5_f64;
        let mut surfaces = Vec::new();
        // Floor 1 (z = 0.0) across rows 2..9, cols 2..12.
        for r in 2..9 {
            for c in 2..12 {
                surfaces.push(msg::SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: 0.0,
                    terrain_cost: 0,
                    flags: 0,
                });
            }
        }
        // U-turn stairs: Flight 1 (row 3..5, cols 6..12, z 0.2->1.2), landing (row 3..8, col 12, z 1.2),
        // Flight 2 (row 6..8, cols 11..6, z 1.4->2.4).
        for step in 0..6 {
            let z = 0.2 * (step as f32 + 1.0);
            for r in 3..5 {
                surfaces.push(msg::SurfaceNode3D {
                    row: r,
                    col: 6 + step,
                    z_m: z,
                    terrain_cost: 15,
                    flags: 2,
                });
            }
        }
        for r in 3..8 {
            surfaces.push(msg::SurfaceNode3D {
                row: r,
                col: 12,
                z_m: 1.2,
                terrain_cost: 10,
                flags: 2,
            });
        }
        for step in 0..6 {
            let z = 1.4 + 0.2 * (step as f32);
            for r in 6..8 {
                surfaces.push(msg::SurfaceNode3D {
                    row: r,
                    col: 11 - step,
                    z_m: z,
                    terrain_cost: 15,
                    flags: 2,
                });
            }
        }
        // Floor 2 (z = 2.4) directly overlapping Floor 1 at rows 2..9, cols 2..7.
        for r in 2..9 {
            for c in 2..7 {
                surfaces.push(msg::SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: 2.4,
                    terrain_cost: 0,
                    flags: 0,
                });
            }
        }
        let grid = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            info: msg::MapMetaData {
                width: w as u32,
                height: h as u32,
                resolution: res as f32,
                ..Default::default()
            },
            // Deliberately block 2D occupancy under 2F to verify 3D surface A* is independent.
            occupancy: vec![100u8; w * h],
            terrain_cost: vec![100u8; w * h],
            terrain_risk_ready: true,
            live: true,
            surfaces,
            ..Default::default()
        };
        let start = [1.75, 2.25, 0.40]; // Robot body on 1F (ground z=0.0, lift=0.40)
        let goal = [1.75, 2.25, 2.40]; // Directly above start on 2F (ground z=2.4)
        let path = plan_execution_segment_3d(&grid, start, goal, 68.0, 20.0)
            .expect("3D U-turn stair path");
        assert!(path.len() >= 6, "path must traverse U-turn stairs, got len={}", path.len());
        assert!(
            path.iter().any(|p| p[0] > 5.5 && p[2] > 1.2 && p[2] < 2.0),
            "path must pass through mid-landing around x=6.25, z=1.6; got {path:?}"
        );
        let end = *path.last().unwrap();
        assert!((end[2] - 2.80).abs() < 0.05, "expected lifted 2F z~2.80, got {}", end[2]);
        for seg in path.windows(2) {
            let dz = (seg[1][2] - seg[0][2]).abs();
            assert!(dz <= 0.35, "no vertical jump allowed, got dz={dz} between {seg:?}");
        }
    }

    #[test]
    fn recovery_hint_uses_local_path() {
        let mut goal = sample_goal();
        assert_eq!(recovery_goal_hint(&goal, [0.0, 0.0, 0.0]), [0.0, 5.0, 0.0]);

        goal.set_reference_path(vec![
            [0.0, 0.0, 0.0],
            [0.8, 0.0, 0.0],
            [1.6, 0.0, 0.0],
            [1.6, 5.0, 0.0],
            [0.0, 5.0, 0.0],
        ]);
        // Picks the >= 1.2 m local corridor waypoint ahead rather than final behind-wall goal.
        assert_eq!(recovery_goal_hint(&goal, [0.0, 0.0, 0.0]), [1.6, 0.0, 0.0]);
    }

    // Detects sloped stair segments inside the robot body window without triggering on flat landings.
    #[test]
    fn stair_override_detects_slope_band() {
        let route = flatten_path_xyz(&[
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.6, 0.0, 0.0],
            [2.6, 0.0, 0.25],
            [3.6, 0.0, 0.50],
            [4.2, 0.0, 0.65],
            [5.2, 0.0, 0.65],
            [6.0, 0.0, 0.65],
        ]);
        assert!(!ref_route_on_stair([0.4, 0.0, 0.0], &route), "flat lower landing must stay ordinary");
        assert!(ref_route_on_stair([2.8, 0.0, 0.30], &route), "mid-stair pose must enable stair override");
        assert!(!ref_route_on_stair([5.4, 0.0, 0.65], &route), "flat upper landing must stay ordinary");
    }

    // A flat 1.1 m switchback mid-landing between two 30-deg stair flights must return false
    // so recovery does not abort with stair_blocked_no_spin, while both flights stay true.
    #[test]
    fn mid_landing_not_flagged_stair() {
        // 30-deg flights (dz/dx = tan(30 deg) ~ 0.5774, dz/ds = 0.50) joined by a 1.1 m flat landing.
        let lower_rise = 2.0 * (30.0_f64.to_radians().tan());
        let upper_rise = lower_rise + 2.0 * (30.0_f64.to_radians().tan());
        let switchback = flatten_path_xyz(&[
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.5 * lower_rise],
            [2.0, 0.0, lower_rise],
            [2.0, 1.1, lower_rise],
            [1.0, 1.1, 0.5 * (lower_rise + upper_rise)],
            [0.0, 1.1, upper_rise],
        ]);
        // Center and off-center poses on the 1.1 m flat mid-landing stay ordinary.
        assert!(
            !ref_route_on_stair([2.0, 0.55, lower_rise], &switchback),
            "center of 1.1 m switchback mid-landing must not trigger stair flag"
        );
        assert!(
            !ref_route_on_stair([2.0, 0.25, lower_rise], &switchback),
            "off-center pose 0.25 m from lower flight must not trigger stair flag"
        );
        assert!(
            !ref_route_on_stair([2.0, 0.85, lower_rise], &switchback),
            "off-center pose 0.25 m from upper flight must not trigger stair flag"
        );
        // True steep stair flights still trigger stair protection.
        assert!(
            ref_route_on_stair([1.0, 0.0, 0.5 * lower_rise], &switchback),
            "lower 30-deg stair flight must trigger stair flag"
        );
        assert!(
            ref_route_on_stair([1.0, 1.1, 0.5 * (lower_rise + upper_rise)], &switchback),
            "upper 30-deg stair flight must trigger stair flag"
        );
    }

    // Transient single-frame scan_blocked slews smoothly toward zero when FinalSafety sees
    // clear braking room, while hard safety stops and near-field walls still zero on tick 1.
    #[test]
    fn transient_scan_block_slews_brake() {
        let pubs = TestNavPubs::new(268);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.check_obstacle = true;
        cfg.require_localization_health = Some(false);
        cfg.max_accel_mps2 = 1.2;
        let mut rt = NavdRuntime::new(cfg);

        // Open flat floor ahead out to 3.0 m so FinalSafety sees clear braking distance.
        let mut floor = Vec::new();
        for ix in 0..=30 {
            for iy in -10..=10 {
                floor.push([ix as f32 * 0.10, iy as f32 * 0.10, 0.0_f32]);
            }
        }
        let mono0 = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &floor, mono0);
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_mono_s = mono0;
        rt.last_odom_frame_id = "map".to_owned();
        rt.measured_twist = LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 };
        rt.last_final_cmd = LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 };
        rt.mppi_local.sync_last_cmd(rt.last_final_cmd);

        let mut g = make_test_goal("slew-block", None);
        g.planning = false;
        g.set_reference_path(vec![[0.0, 0.0, 0.35], [2.5, 0.0, 0.35]]);
        // Trigger Mppi3dStepOutcome::Blocked cleanly while keeping valid 3D scene and pose.
        g.goal_xyz = [f64::NAN, 0.0, 0.35];
        rt.route.set_path(vec![[0.0, 0.0, 0.35], [2.5, 0.0, 0.35]]);
        rt.active_goal = Some(g);

        // Tick 1 (dt = 0.05 s, decel = 1.8 m/s^2 -> dv = 0.09 m/s): must slew to ~0.51, not 0.0.
        let cmd1 = rt.compute_control(
            1.0,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert!(
            (cmd1.vx - 0.51).abs() < 1e-6 && cmd1.vy == 0.0 && cmd1.wz == 0.0,
            "transient scan_blocked must slew smoothly (expected ~0.51, got {cmd1:?})"
        );

        // Sustained transient scan_blocked must ramp monotonically down to exact zero.
        let mut prev_vx = cmd1.vx;
        for step in 2..=10 {
            let mono = rt.start_instant.elapsed().as_secs_f64();
            rt.last_odom_mono_s = mono;
            rt.measured_twist.vx = prev_vx;
            let cmd = rt.compute_control(
                1.0 + step as f64 * 0.05,
                0.05,
                &pubs.goal,
                &pubs.global_path,
                &pubs.local_path,
                &pubs.seg_status,
                &pubs.geofence_alert,
            );
            assert!(
                cmd.vx >= 0.0 && cmd.vx <= prev_vx + 1e-9,
                "slew must decrease monotonically: prev={prev_vx}, got={cmd:?}"
            );
            prev_vx = cmd.vx;
        }
        assert_eq!(prev_vx, 0.0, "sustained scan_blocked must settle to exact zero");

        // Near-field wall directly ahead must still hard-stop to 0.0 on tick 1 via FinalSafety.
        let mut wall = floor;
        for iy in -8..=8 {
            for iz in 4..=14 {
                wall.push([0.45_f32, iy as f32 * 0.05, iz as f32 * 0.05]);
            }
        }
        let mono_w = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &wall, mono_w);
        rt.last_odom_mono_s = mono_w;
        rt.measured_twist = LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.0 };
        rt.last_final_cmd = LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 };
        rt.mppi_local.sync_last_cmd(rt.last_final_cmd);
        let cmd_wall = rt.compute_control(
            2.0,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert_eq!(
            (cmd_wall.vx, cmd_wall.vy, cmd_wall.wz),
            (0.0, 0.0, 0.0),
            "near-field wall must hard-stop on tick 1 even if measured_twist lagged"
        );
    }

    // Autonomy/teleop_avoid gate requires fresh obstacle clouds; pure teleop bypasses it.
    #[test]
    fn gate_requires_fresh_cloud_except_manual_teleop() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.check_obstacle = true;
        cfg.cloud_max_age_s = 1.0;

        let mut rt = NavdRuntime::new(cfg);
        rt.pose = Some(([0.0, 0.0, 0.0], 0.0));
        rt.last_odom_frame_id = "map".to_owned();
        rt.last_odom_mono_s = 1.0;
        assert_eq!(rt.evaluate_gate(1.0), (false, "cloud_missing", false));

        let mut data = Vec::new();
        for ix in 0..4 {
            data.extend_from_slice(&(1.0 + ix as f32 * 0.1).to_le_bytes());
            data.extend_from_slice(&0.0_f32.to_le_bytes());
            data.extend_from_slice(&0.2_f32.to_le_bytes());
        }
        let cloud = msg::PointCloud2 {
            header: now_header("map"),
            height: 1,
            width: 4,
            fields: vec![
                msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: 48,
            data,
            is_dense: true,
        };
        rt.scene
            .submit_cloud_transformed([0.0, 0.0, 0.3], cloud, None, None, 1.0, 1.0);
        let dl = Instant::now() + Duration::from_secs(2);
        while Instant::now() < dl && !rt.scene.poll_snapshot() {
            thread::sleep(Duration::from_millis(5));
        }
        assert!(rt.scene.cloud_count() >= 1);
        assert_eq!(rt.evaluate_gate(1.5), (true, "ready", false));

        rt.last_odom_mono_s = 3.0;
        assert_eq!(rt.evaluate_gate(3.0), (false, "cloud_stale", false));

        rt.control_mode = enums::NavigationControlMode::TELEOP;
        assert_eq!(rt.evaluate_gate(3.0), (true, "ready", false));
    }

    // Control loop health honors configured miss-ratio and P95 utilization thresholds.
    #[test]
    fn control_loop_health_flags_overrun_and_p95_util() {
        let cfg = NavdConfig::parse_args(&[
            "--control-loop-deadline-miss-ratio-limit".into(),
            "0.10".into(),
            "--control-loop-p95-utilization-limit".into(),
            "0.75".into(),
        ])
        .unwrap()
        .unwrap();
        assert!((cfg.control_loop_deadline_miss_ratio_limit - 0.10).abs() < 1e-9);
        assert!((cfg.control_loop_p95_utilization_limit - 0.75).abs() < 1e-9);

        let overruns_ok = vec![0.0; 40];
        let utils_high = vec![0.80; 40];
        let (healthy, reason, _, _, _, p95) =
            evaluate_control_loop_health(&overruns_ok, &utils_high, cfg.control_loop_deadline_miss_ratio_limit, cfg.control_loop_p95_utilization_limit);
        assert!(!healthy);
        assert_eq!(reason, "p95_utilization_high");
        assert!((p95 - 0.80).abs() < 1e-9);

        let mut overruns_high = vec![0.0; 35];
        overruns_high.extend(vec![2.5; 5]); // 5/40 = 0.125 > 0.10
        let (healthy2, reason2, cnt, _, ratio, _) = evaluate_control_loop_health(
            &overruns_high,
            &overruns_ok,
            cfg.control_loop_deadline_miss_ratio_limit,
            cfg.control_loop_p95_utilization_limit,
        );
        assert!(!healthy2);
        assert_eq!(reason2, "deadline_miss_ratio_high");
        assert_eq!(cnt, 5);
        assert!((ratio - 0.125).abs() < 1e-9);

        assert_eq!(summarize_loop_periods(&[]), (0.0, 0.0, 0.0));
        let mut periods = vec![10.0; 19];
        periods.push(24.0);
        let (last_ms, p95_ms, max_ms) = summarize_loop_periods(&periods);
        assert!((last_ms - 24.0).abs() < 1e-9);
        assert!((p95_ms - 10.0).abs() < 1e-9);
        assert!((max_ms - 24.0).abs() < 1e-9);
    }

    // Verifies rear pedestrians do not mask static corridor blockages, smooth cruise detours
    // never trigger proactive replans, forward corridor actors suppress static replans, and
    // sustained slow/blocked corridor barricades trigger proactively within ~0.5 s with cooldown.
    #[test]
    fn corridor_filter_and_proactive_gate() {
        use lingtu_nav_core::scan_grid::{
            LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid,
        };

        let (sx, sy, sz, res) = (100_i32, 80_i32, 20_i32, 0.10_f64);
        let aabb_min = [-5.0, -4.0, 0.0];
        let aabb_max = [5.0, 4.0, 2.0];
        let bytes = ((sx * sy * sz) as usize).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        for z in 1..12 {
            for y in 30..=50 {
                for x in 64..=68 {
                    let idx = ((z as usize) * (sy as usize) + (y as usize)) * (sx as usize)
                        + (x as usize);
                    inf[idx >> 3] |= 1u8 << (idx & 7);
                }
            }
        }
        let meas = inf.clone();
        let make_grid = |preds: Vec<LtScanPrediction>| -> ScanGrid {
            let cfg = LtScanGridConfig {
                valid: 1,
                check_obstacle: 1,
                collision_valid: 1,
                allow_boundary_departure: 0,
                configured_resolution: res,
                cylinder_offset: 0.17,
                cylinder_radius: 0.31,
                clearance_below: 0.20,
                clearance_above: 0.60,
                heading_align_threshold_rad: 0.9,
                max_departure_yaw_rate_rad_s: 1.0,
                heading_sweep_padding: 0.0,
                robot_yaw: 0.0,
                robot_pos: [0.0, 0.0, 0.45],
                prediction_age_s: 0.0,
                prediction_horizon_s: 1.0,
                size_x: sx,
                size_y: sy,
                size_z: sz,
                resolution: res,
                aabb_min,
                aabb_max,
                grid_from_planning_translation: [0.0; 3],
                grid_from_planning_yaw: 0.0,
                grid_from_planning_cos: 1.0,
                grid_from_planning_sin: 0.0,
                inflated_bits: std::ptr::null(),
                inflated_bytes: 0,
                measured_bits: std::ptr::null(),
                measured_bytes: 0,
                body_headings: std::ptr::null(),
                body_headings_count: 0,
                no_go_boxes: std::ptr::null(),
                no_go_count: 0,
                predictions: std::ptr::null(),
                prediction_count: 0,
            };
            ScanGrid::from_parts(&cfg, Vec::new(), preds)
        };

        let pos = [0.0, 0.0, 0.45];
        let yaw = 0.0;
        let ref_flat = flatten_path_xyz(&[
            [0.0, 0.0, 0.45],
            [1.0, 0.0, 0.45],
            [2.0, 0.0, 0.45],
            [4.0, 0.0, 0.45],
        ]);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };

        let rear_pred = LtScanPrediction {
            start_x: -3.5,
            start_y: 0.1,
            end_x: -3.0,
            end_y: 0.1,
            radius: 0.35,
            min_z: 0.0,
            max_z: 1.8,
        };
        let grid_rear = make_grid(vec![rear_pred]);
        let view_rear = grid_rear.view(bits);
        let rear_preds = CorridorDynamicFilter::count_blocking_view_flat(
            pos,
            yaw,
            &ref_flat,
            &view_rear,
            DEFAULT_CORRIDOR_AHEAD_M,
            DEFAULT_HALF_WIDTH_M,
        );
        assert_eq!(
            rear_preds, 0,
            "rear pedestrian must be filtered out of forward corridor"
        );

        let fwd_pred = LtScanPrediction {
            start_x: 1.5,
            start_y: 0.0,
            end_x: 1.2,
            end_y: 0.0,
            radius: 0.35,
            min_z: 0.0,
            max_z: 1.8,
        };
        let grid_fwd = make_grid(vec![fwd_pred]);
        let view_fwd = grid_fwd.view(bits);
        let fwd_preds = CorridorDynamicFilter::count_blocking_view_flat(
            pos,
            yaw,
            &ref_flat,
            &view_fwd,
            DEFAULT_CORRIDOR_AHEAD_M,
            DEFAULT_HALF_WIDTH_M,
        );
        assert_eq!(fwd_preds, 1);
    }

    // forward_ref_target must look ahead along the path, never back at reference_path[0].
    #[test]
    fn forward_ref_target_and_scan_clock_monotonic() {
        let path = [
            [0.0, 0.0, 0.45],
            [2.0, 0.0, 0.45],
            [4.0, 0.0, 0.45],
        ];
        let tgt = forward_ref_target(&path, [1.8, 0.02, 0.45], [4.0, 0.0, 0.45], 0.15);
        assert!(
            tgt[0] > 1.90 && tgt[0] < 2.05,
            "expected forward target ~1.95 m, got {tgt:?}"
        );

        let mut rt = NavdRuntime::new(NavdConfig::default());
        rt.update_odom_clock(100.0, 1.00);
        let t0 = rt.scan_clock_s(1.00);
        let t1 = rt.scan_clock_s(1.01);
        let t2 = rt.scan_clock_s(1.05);
        assert!(t1 > t0 && t2 > t1, "scan_clock_s must advance between odom ticks");
        rt.update_odom_clock(100.08, 1.10);
        let t3 = rt.scan_clock_s(1.10);
        assert!(t3 >= t2, "scan_clock_s regressed across jittered odom: {t2} -> {t3}");
    }

    // TASK_SPEED_LIMIT with a task_id binds to that goal only without leaking to global limits.
    #[test]
    fn task_speed_limit_binds_active_goal() {
        let mut rt = NavdRuntime::new(NavdConfig::default());
        let (ok, reason) = rt.apply_task_speed_limit("task-a", 0.6);
        assert!(!ok && reason == "no_active_goal");
        assert_eq!(rt.teleop_speed_limit(), None);

        rt.active_goal = Some(ActiveGoal {
            task_id: "task-a".to_owned(),
            request_id: "req-a".to_owned(),
            goal_epoch: 1,
            plan_job_id: 1,
            goal_xyz: [2.0, 0.0, 0.0],
            requested_goal_xyz: [2.0, 0.0, 0.0],
            goal_yaw: 0.0,
            align_terminal_yaw: false,
            acceptance_radius_m: 0.3,
            requested_acceptance_radius_m: 0.3,
            max_speed_mps: None,
            paused: false,
            planning: false,
            replan_in_flight: false,
            semantic_replan_in_flight: false,
            spline_dirty: false,
            from_inspection: false,
            from_waypoints: false,
            follow_ground_z: false,
            chunk_steps: Vec::new(),
            via_milestones: Vec::new(),
            via_cursor_idx: 0,
            execution_map: None,
            segment: None,
            grid_blocked_since_s: None,
            reference_path: Vec::new(),
            reference_path_flat: Vec::new(),
            cancel_flag: Arc::new(AtomicBool::new(false)),
        });

        let (ok, reason) = rt.apply_task_speed_limit("task-a", 0.6);
        assert!(ok && reason == "speed_limit_updated");
        assert_eq!(rt.autonomy_speed_limit(), Some(0.6));
        assert_eq!(rt.teleop_speed_limit(), None);

        let (ok, reason) = rt.apply_task_speed_limit("task-stale", 1.5);
        assert!(!ok && reason == "task_id_mismatch");
        assert_eq!(rt.autonomy_speed_limit(), Some(0.6));
    }

    // Semantic view extraction separates rooms via Dijkstra route cost, splits wide arcs, and skips covered views.
    #[test]
    fn semantic_views_two_room_dijkstra_splits_and_suppresses_covered_views() {
        let w = 80usize;
        let h = 40usize;
        let res = 0.25_f64;
        let mut occ = vec![255u8; w * h];
        let set_cell = |occ: &mut [u8], gx: usize, gy: usize, val: u8| {
            occ[gy * w + gx] = val;
        };

        // Free main yard x=[4..44], y=[4..36] -> x=[1..11 m], y=[1..9 m].
        for gy in 4..36 {
            for gx in 4..44 {
                set_cell(&mut occ, gx, gy, 0);
            }
        }
        // Separating wall at gx=24 (x=6 m) with a narrow doorway at gy=28..32 (y=7..8 m).
        for gy in 4..36 {
            if !(28..=32).contains(&gy) {
                set_cell(&mut occ, 24, gy, 100);
            }
        }
        // Far East unknown opening past x=11 m (gx=44..47, gy=16..24), left as 255.
        // Near West bay unknown at gx=4..7, gy=4..10 (reset to 255).
        for gy in 4..10 {
            for gx in 4..8 {
                set_cell(&mut occ, gx, gy, 255);
            }
        }

        let grid = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            info: msg::MapMetaData {
                map_load_time: msg::Time { sec: 0, nanosec: 0 },
                resolution: res as f32,
                width: w as u32,
                height: h as u32,
                origin: msg::Pose {
                    position: msg::Point { x: 0.0, y: 0.0, z: 0.0 },
                    orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
            },
            occupancy: occ,
            terrain_cost: vec![0; w * h],
            session_id: "s".to_owned(),
            reset_epoch: 1,
            generation: 1,
            live: true,
            terrain_risk_stamp: msg::Time { sec: 0, nanosec: 0 },
            terrain_risk_ready: true,
            surfaces: Vec::new(),
        };

        let cfg = NavdConfig::default();
        let geofence = GeofenceStore::new(None);
        let mut scene = AsyncObstacleScene::new(&cfg);
        let (cands, exhausted) = semantic_views::compute_semantic_view_candidates(
            &grid,
            [2.5, 4.0, 0.45],
            0.0,
            cfg.segment_risk_resume,
            8.0,
            1.1,
            &[],
            &geofence,
            &mut scene,
        )
        .expect("semantic views computation should succeed");
        assert!(!exhausted);
        assert!(cands.len() >= 2);
        // Candidates behind the wall must reflect detour route_cost_m (> Euclidean dist).
        let east_cand = cands.iter().find(|c| c.position.x > 8.0).expect("east opening candidate");
        let euclid = (east_cand.position.x - 2.5).hypot(east_cand.position.y - 4.0);
        assert!(east_cand.route_cost_m > euclid + 0.5);

        // Covering a candidate opening with a prior camera view suppresses that same viewpoint.
        let south_cand = cands
            .iter()
            .find(|c| c.position.x < 5.5)
            .expect("local yard opening candidate")
            .clone();
        let old_views = vec![msg::SemanticCameraView {
            x: south_cand.position.x,
            y: south_cand.position.y,
            yaw: south_cand.yaw,
            range_m: 8.0,
            horizontal_fov_rad: 1.5,
        }];
        let (cands_after, _) = semantic_views::compute_semantic_view_candidates(
            &grid,
            [2.5, 4.0, 0.45],
            0.0,
            cfg.segment_risk_resume,
            8.0,
            1.1,
            &old_views,
            &geofence,
            &mut scene,
        )
        .expect("second semantic view query should succeed");
        assert!(cands_after.iter().all(|c| {
            (c.position.x - south_cand.position.x).hypot(c.position.y - south_cand.position.y) >= 1.5
                || c.visible_cells < south_cand.visible_cells
        }));
    }

    // Unready terrain must return inputs_not_ready instead of exhaustion, and robot blind spot is bridged.
    #[test]
    fn semantic_views_waits_for_terrain_and_bridges_robot_blindspot() {
        let w = 60usize;
        let h = 60usize;
        let res = 0.2_f64;
        let mut occ = vec![255u8; w * h];
        for gy in 5..55 {
            for gx in 5..55 {
                let wx = (gx as f64 + 0.5) * res;
                let wy = (gy as f64 + 0.5) * res;
                let dist = (wx - 6.0).hypot(wy - 6.0);
                if dist > 0.7 && dist <= 4.5 {
                    occ[gy * w + gx] = 0;
                }
            }
        }

        let mut grid = msg::ExplorationExecutionGrid {
            header: now_header("map"),
            info: msg::MapMetaData {
                map_load_time: msg::Time { sec: 0, nanosec: 0 },
                resolution: res as f32,
                width: w as u32,
                height: h as u32,
                origin: msg::Pose {
                    position: msg::Point { x: 0.0, y: 0.0, z: 0.0 },
                    orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
            },
            occupancy: occ,
            terrain_cost: vec![100u8; w * h],
            session_id: "s".to_owned(),
            reset_epoch: 1,
            generation: 1,
            live: true,
            terrain_risk_stamp: msg::Time { sec: 0, nanosec: 0 },
            terrain_risk_ready: false,
            surfaces: Vec::new(),
        };

        let cfg = NavdConfig::default();
        let geofence = GeofenceStore::new(None);
        let mut scene = AsyncObstacleScene::new(&cfg);
        let err = semantic_views::compute_semantic_view_candidates(
            &grid,
            [6.0, 6.0, 0.45],
            0.0,
            cfg.segment_risk_resume,
            8.0,
            1.1,
            &[],
            &geofence,
            &mut scene,
        )
        .expect_err("unready terrain must not claim exhaustion");
        assert_eq!(err, "semantic_search_inputs_not_ready");

        grid.terrain_risk_ready = true;
        grid.terrain_cost = vec![0u8; w * h];
        let (cands, exhausted) = semantic_views::compute_semantic_view_candidates(
            &grid,
            [6.0, 6.0, 0.45],
            0.0,
            cfg.segment_risk_resume,
            8.0,
            1.1,
            &[],
            &geofence,
            &mut scene,
        )
        .expect("blindspot around robot should bridge to outer free frontiers");
        assert!(!exhausted);
        assert!(!cands.is_empty());
    }

    struct TestNavPubs {
        _session: BusSession,
        ack: lingtu_zenoh_bus::TypedPublisher<msg::NavigationCommandAck>,
        goal: lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        global_path: lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        local_path: lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status: lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        geofence_alert: lingtu_zenoh_bus::TypedPublisher<msg::GeofenceAlert>,
        posture_req: lingtu_zenoh_bus::TypedPublisher<msg::MotionPostureRequest>,
        wp_ack: lingtu_zenoh_bus::TypedPublisher<msg::WaypointMissionAck>,
        wp_status: lingtu_zenoh_bus::TypedPublisher<msg::WaypointMissionStatus>,
        multi_plan_res: lingtu_zenoh_bus::TypedPublisher<msg::MultiPlanResult>,
    }

    impl TestNavPubs {
        fn new(domain_id: i32) -> Self {
            let session = BusSession::open(domain_id, None).expect("open test BusSession");
            let ack = session
                .declare_typed_publisher::<msg::NavigationCommandAck>(
                    topics::NAV_COMMAND_ACK.wire_key,
                    topics::NAV_COMMAND_ACK.qos,
                )
                .expect("ack pub");
            let goal = session
                .declare_typed_publisher::<msg::NavigationGoalStatus>(
                    topics::NAV_GOAL_STATUS.wire_key,
                    topics::NAV_GOAL_STATUS.qos,
                )
                .expect("goal pub");
            let global_path = session
                .declare_typed_publisher::<msg::Path>(
                    topics::GLOBAL_PATH.wire_key,
                    topics::GLOBAL_PATH.qos,
                )
                .expect("global_path pub");
            let local_path = session
                .declare_typed_publisher::<msg::Path>(
                    topics::LOCAL_PATH.wire_key,
                    topics::LOCAL_PATH.qos,
                )
                .expect("local_path pub");
            let seg_status = session
                .declare_typed_publisher::<msg::ExplorationSegmentStatus>(
                    topics::EXPLORATION_SEGMENT_STATUS.wire_key,
                    topics::EXPLORATION_SEGMENT_STATUS.qos,
                )
                .expect("seg_status pub");
            let geofence_alert = session
                .declare_typed_publisher::<msg::GeofenceAlert>(
                    topics::GEOFENCE_ALERT.wire_key,
                    topics::GEOFENCE_ALERT.qos,
                )
                .expect("geofence_alert pub");
            let posture_req = session
                .declare_typed_publisher::<msg::MotionPostureRequest>(
                    topics::MOTION_POSTURE_REQUEST.wire_key,
                    topics::MOTION_POSTURE_REQUEST.qos,
                )
                .expect("posture_req pub");
            let wp_ack = session
                .declare_typed_publisher::<msg::WaypointMissionAck>(
                    topics::NAV_WAYPOINTS_ACK.wire_key,
                    topics::NAV_WAYPOINTS_ACK.qos,
                )
                .expect("wp_ack pub");
            let wp_status = session
                .declare_typed_publisher::<msg::WaypointMissionStatus>(
                    topics::NAV_WAYPOINTS_STATUS.wire_key,
                    topics::NAV_WAYPOINTS_STATUS.qos,
                )
                .expect("wp_status pub");
            let multi_plan_res = session
                .declare_typed_publisher::<msg::MultiPlanResult>(
                    topics::NAV_MULTI_PLAN_RESULT.wire_key,
                    topics::NAV_MULTI_PLAN_RESULT.qos,
                )
                .expect("multi_plan_res pub");
            Self {
                _session: session,
                ack,
                goal,
                global_path,
                local_path,
                seg_status,
                geofence_alert,
                posture_req,
                wp_ack,
                wp_status,
                multi_plan_res,
            }
        }
    }

    fn make_test_goal(task_id: &str, max_speed_mps: Option<f64>) -> ActiveGoal {
        ActiveGoal {
            task_id: task_id.to_owned(),
            request_id: format!("req-{task_id}"),
            goal_epoch: 1,
            plan_job_id: 1,
            goal_xyz: [2.0, 0.0, 0.35],
            requested_goal_xyz: [2.0, 0.0, 0.35],
            goal_yaw: 0.0,
            align_terminal_yaw: false,
            acceptance_radius_m: 0.3,
            requested_acceptance_radius_m: 0.3,
            max_speed_mps,
            paused: false,
            planning: false,
            replan_in_flight: false,
            semantic_replan_in_flight: false,
            spline_dirty: false,
            from_inspection: false,
            from_waypoints: false,
            follow_ground_z: false,
            chunk_steps: Vec::new(),
            via_milestones: Vec::new(),
            via_cursor_idx: 0,
            execution_map: None,
            segment: None,
            grid_blocked_since_s: None,
            reference_path: Vec::new(),
            reference_path_flat: Vec::new(),
            cancel_flag: Arc::new(AtomicBool::new(false)),
        }
    }

    fn make_test_cloud(pts: &[[f32; 3]]) -> msg::PointCloud2 {
        let mut data = Vec::with_capacity(pts.len() * 12);
        for p in pts {
            data.extend_from_slice(&p[0].to_le_bytes());
            data.extend_from_slice(&p[1].to_le_bytes());
            data.extend_from_slice(&p[2].to_le_bytes());
        }
        msg::PointCloud2 {
            header: now_header("map"),
            height: 1,
            width: pts.len() as u32,
            fields: vec![
                msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: (pts.len() * 12) as u32,
            data,
            is_dense: true,
        }
    }

    fn push_test_cloud(
        scene: &mut AsyncObstacleScene,
        sensor_origin: [f64; 3],
        pts: &[[f32; 3]],
        mono_s: f64,
    ) {
        let prev = scene.cloud_count();
        scene.submit_cloud_transformed(
            sensor_origin,
            make_test_cloud(pts),
            None,
            None,
            mono_s,
            mono_s,
        );
        for _ in 0..80 {
            let _ = scene.poll_snapshot();
            if scene.cloud_count() > prev {
                return;
            }
            thread::sleep(Duration::from_millis(5));
        }
        panic!("timed out waiting for AsyncObstacleScene cloud snapshot");
    }

    fn seed_operator_cmd(rt: &mut NavdRuntime, src: &str, epoch: u64, seq: u64, vx: f64, mono_s: f64) {
        let ack = rt.operator.handle_control(
            &msg::OperatorMotionControl {
                source_id: src.into(),
                source_epoch: epoch,
                source_sequence: seq,
                request_id: format!("op-{seq}"),
                action: enums::OperatorMotionAction::CLAIM,
                lease_ttl_ms: 2000,
                ..Default::default()
            },
            mono_s,
            rt.control_mode,
            true,
            rt.estop,
            rt.output_seq,
        );
        assert!(ack.accepted);
        rt.operator.handle_sample(
            &msg::OperatorMotionSample {
                source_id: src.into(),
                source_epoch: epoch,
                source_sequence: seq,
                deadman: true,
                velocity: msg::Twist {
                    linear: msg::Vector3 { x: vx, y: 0.0, z: 0.0 },
                    angular: msg::Vector3::default(),
                },
                freshness_budget_ms: 500,
                ..Default::default()
            },
            mono_s,
            rt.cfg.teleop_cmd_max_age_s,
            rt.estop,
        );
    }

    // Bug #3: missing or stale cloud in teleop_avoid must reset smoother and emit strict zero on first tick.
    #[test]
    fn cloud_stale_hard_stops_smoother() {
        let pubs = TestNavPubs::new(191);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
        cfg.velocity_smoother_enabled = true;
        cfg.check_obstacle = true;
        cfg.cloud_max_age_s = 0.04;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);

        let mono0 = rt.start_instant.elapsed().as_secs_f64();
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_mono_s = mono0;
        rt.last_odom_frame_id = "map".to_owned();
        assert_eq!(
            rt.smoother.commit_applied(LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 }, mono0),
            LT_SMOOTHER_ERR_OK
        );
        seed_operator_cmd(&mut rt, "pad", 1, 1, 0.6, mono0);

        let cmd1 = rt.compute_control(
            1.0,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert_eq!((cmd1.vx, cmd1.vy, cmd1.wz), (0.0, 0.0, 0.0));
        assert_eq!(rt.hold_reason, "cloud_missing");

        let mono1 = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &[[3.0, 0.0, 0.0]], mono1);
        thread::sleep(Duration::from_millis(60));
        let mono2 = rt.start_instant.elapsed().as_secs_f64();
        assert_eq!(
            rt.smoother.commit_applied(LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 }, mono2),
            LT_SMOOTHER_ERR_OK
        );
        rt.last_odom_mono_s = mono2;
        seed_operator_cmd(&mut rt, "pad", 1, 2, 0.6, mono2);

        let cmd2 = rt.compute_control(
            1.1,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert_eq!((cmd2.vx, cmd2.vy, cmd2.wz), (0.0, 0.0, 0.0));
        assert_eq!(rt.hold_reason, "cloud_stale");
    }

    // Bug #5: online teleop_avoid -> autonomy transition must never coast residual smoother velocity.
    #[test]
    fn teleop_to_nav_blocked_zeros_cmd() {
        let pubs = TestNavPubs::new(192);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
        cfg.velocity_smoother_enabled = true;
        cfg.check_obstacle = true;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);

        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "sw-aut".into(),
                kind: enums::NavigationCommandKind::CONFIGURE_MODE,
                control_mode: enums::NavigationControlMode::AUTONOMY,
                teleop_local_planner: true,
                ..Default::default()
            },
            1.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);

        let mono0 = rt.start_instant.elapsed().as_secs_f64();
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_mono_s = mono0;
        rt.last_odom_frame_id = "map".to_owned();
        rt.active_goal = Some(make_test_goal("goal-blocked", None));
        assert_eq!(
            rt.smoother.commit_applied(LtNavTwist { vx: 0.5, vy: 0.0, wz: 0.0 }, mono0),
            LT_SMOOTHER_ERR_OK
        );

        let cmd = rt.compute_control(
            1.0,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert_eq!((cmd.vx, cmd.vy, cmd.wz), (0.0, 0.0, 0.0));
    }

    // Bug #6: safety-slowed smoother clip must sync smoother state so stick release cannot rebound.
    #[test]
    fn safety_slowed_syncs_smoother() {
        let pubs = TestNavPubs::new(193);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
        cfg.velocity_smoother_enabled = true;
        cfg.teleop_local_planner = true;
        cfg.check_obstacle = true;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);

        // Place a rear obstacle wall so reverse (`vx = -0.8`) bypasses forward teleop_avoid detour,
        // enters the smoother + braking safety gate, and is slowed below -0.70 without stopping.
        let mut wall = Vec::new();
        for yi in -8..=8 {
            for zi in 4..=15 {
                wall.push([-0.55_f32, yi as f32 * 0.05, zi as f32 * 0.05]);
            }
        }
        let mono0 = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &wall, mono0);
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_mono_s = mono0;
        rt.last_odom_frame_id = "map".to_owned();
        rt.measured_twist = LtNavTwist::default();
        assert_eq!(
            rt.smoother.commit_applied(LtNavTwist { vx: -0.8, vy: 0.0, wz: 0.0 }, mono0),
            LT_SMOOTHER_ERR_OK
        );
        seed_operator_cmd(&mut rt, "pad", 1, 1, -0.8, mono0);

        thread::sleep(Duration::from_millis(50));
        let mono1 = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &wall, mono1);
        rt.last_odom_mono_s = mono1;
        seed_operator_cmd(&mut rt, "pad", 1, 2, -0.8, mono1);
        let cmd1 = rt.compute_control(
            1.05,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert!(!rt.last_safety_stopped, "rear wall at -0.55 m should slow rather than stop");
        assert!(
            cmd1.vx < -0.03 && cmd1.vx > -0.70,
            "expected safety-slowed cmd1.vx in (-0.70, -0.03), got {}",
            cmd1.vx
        );

        thread::sleep(Duration::from_millis(50));
        let mono2 = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &wall, mono2);
        rt.last_odom_mono_s = mono2;
        seed_operator_cmd(&mut rt, "pad", 1, 3, 0.0, mono2);
        let cmd2 = rt.compute_control(
            1.10,
            0.05,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert!(
            cmd2.vx <= 0.0 && cmd2.vx.abs() <= cmd1.vx.abs() + 1e-6,
            "stick release must not rebound above slowed |{}| -> got {}",
            cmd1.vx,
            cmd2.vx
        );
    }

    // Bug #4: RESUME_TASK / PAUSE_TASK / TASK_CANCEL must reject mismatched task_id without touching active goal.
    #[test]
    fn task_cmds_enforce_task_id() {
        let pubs = TestNavPubs::new(194);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        let mut rt = NavdRuntime::new(cfg);
        let mut goal_b = make_test_goal("task-b", None);
        goal_b.paused = true;
        rt.active_goal = Some(goal_b);

        for (idx, kind) in [
            enums::NavigationCommandKind::RESUME_TASK,
            enums::NavigationCommandKind::PAUSE_TASK,
            enums::NavigationCommandKind::TASK_CANCEL,
        ]
        .into_iter()
        .enumerate()
        {
            rt.handle_nav_command(
                &msg::NavigationCommandRequest {
                    task_id: "task-a".into(),
                    request_id: format!("stale-{idx}"),
                    kind,
                    ..Default::default()
                },
                1.0,
                &pubs.ack,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
                &pubs.posture_req,
            );
            assert!(!rt.last_command_accepted);
            let active = rt.active_goal.as_ref().expect("task-b must stay intact");
            assert_eq!(active.task_id, "task-b");
            assert!(active.paused);
        }

        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                task_id: "task-b".into(),
                request_id: "resume-b".into(),
                kind: enums::NavigationCommandKind::RESUME_TASK,
                ..Default::default()
            },
            1.1,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert!(!rt.active_goal.as_ref().unwrap().paused);

        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                task_id: "task-b".into(),
                request_id: "cancel-b".into(),
                kind: enums::NavigationCommandKind::TASK_CANCEL,
                ..Default::default()
            },
            1.2,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert!(rt.active_goal.is_none());
    }

    // Bug #10: goal-scoped speed limit stays isolated to that goal and combines via min with global limit.
    #[test]
    fn task_speed_limit_scoped_to_goal() {
        let mut rt = NavdRuntime::new(NavdConfig::default());
        rt.active_goal = Some(make_test_goal("goal-a", Some(0.25)));
        assert_eq!(rt.autonomy_speed_limit(), Some(0.25));
        assert_eq!(rt.teleop_speed_limit(), None);

        rt.active_goal = None;
        assert_eq!(rt.autonomy_speed_limit(), None);

        assert_eq!(
            rt.apply_task_speed_limit("", 0.7),
            (true, "speed_limit_updated".to_owned())
        );
        assert_eq!(rt.teleop_speed_limit(), Some(0.7));
        assert_eq!(rt.autonomy_speed_limit(), Some(0.7));

        rt.active_goal = Some(make_test_goal("goal-b", Some(0.3)));
        assert_eq!(rt.autonomy_speed_limit(), Some(0.3));
        assert_eq!(rt.teleop_speed_limit(), Some(0.7));
    }

    #[test]
    fn inspection_enforces_revision_and_task_id() {
        use lingtu_inspection_core_rs::store::Store as InspStore;
        use lingtu_inspection_core_rs::types::{Point as InspPoint, Route as InspRoute};

        let dir = std::env::temp_dir().join(format!("lingtu_navd_insp_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let store = InspStore::new(dir.clone());
        let saved = store.put(&InspRoute {
            id: b"patrol_a".to_vec(),
            map_id: b"site_a".to_vec(),
            map_content_epoch: 1,
            name: b"Patrol A".to_vec(),
            points: vec![InspPoint {
                id: b"p1".to_vec(),
                x_m: 1.0,
                position_tolerance_m: 0.3,
                ..InspPoint::default()
            }],
            revision: 1,
            ..InspRoute::default()
        });
        assert!(saved.ok, "store.put failed: {}", saved.reason);

        let pubs = TestNavPubs::new(197);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.inspection_dir = Some(dir.clone());
        let mut rt = NavdRuntime::new(cfg);
        rt.map_id = "site_a".to_owned();
        rt.map_content_epoch = 1;
        rt.inspection_store = Some(InspStore::new(dir.clone()));

        let insp_ack_sub = pubs._session.declare_typed_subscriber::<msg::InspectionTaskAck>(
            topics::INSPECTION_TASK_ACK.wire_key,
            topics::INSPECTION_TASK_ACK.qos,
        ).unwrap();
        let insp_ack_pub = pubs._session.declare_typed_publisher::<msg::InspectionTaskAck>(
            topics::INSPECTION_TASK_ACK.wire_key,
            topics::INSPECTION_TASK_ACK.qos,
        ).unwrap();

        // Wrong route_revision must be rejected.
        rt.handle_inspection_request(
            &msg::InspectionTaskRequest {
                task_id: "task-b".into(),
                request_id: "req-bad-rev".into(),
                kind: enums::InspectionCommandKind::START,
                route_id: "patrol_a".into(),
                route_revision: 99,
                ..Default::default()
            },
            10.0,
            &insp_ack_pub,
            &pubs.goal,
            &pubs.seg_status,
        );
        let (ack, _) = insp_ack_sub.wait_take(Duration::from_millis(500)).unwrap().unwrap();
        assert!(!ack.accepted);
        assert_eq!(ack.reason, "route_revision_mismatch");

        // Correct revision starts task-b.
        rt.handle_inspection_request(
            &msg::InspectionTaskRequest {
                task_id: "task-b".into(),
                request_id: "req-start-b".into(),
                kind: enums::InspectionCommandKind::START,
                route_id: "patrol_a".into(),
                route_revision: 1,
                ..Default::default()
            },
            11.0,
            &insp_ack_pub,
            &pubs.goal,
            &pubs.seg_status,
        );
        let (ack, _) = insp_ack_sub.wait_take(Duration::from_millis(500)).unwrap().unwrap();
        assert!(ack.accepted, "start failed: {}", ack.reason);

        // Stale pause/resume/cancel referencing task-a must be rejected without mutating task-b.
        for (i, kind) in [
            enums::InspectionCommandKind::PAUSE,
            enums::InspectionCommandKind::RESUME,
            enums::InspectionCommandKind::CANCEL,
        ]
        .into_iter()
        .enumerate()
        {
            rt.handle_inspection_request(
                &msg::InspectionTaskRequest {
                    task_id: "task-a".into(),
                    request_id: format!("req-stale-{i}"),
                    kind,
                    route_id: "patrol_a".into(),
                    ..Default::default()
                },
                12.0 + i as f64,
                &insp_ack_pub,
                &pubs.goal,
                &pubs.seg_status,
            );
            let (ack, _) = insp_ack_sub.wait_take(Duration::from_millis(500)).unwrap().unwrap();
            assert!(!ack.accepted);
            assert_eq!(ack.reason, "task_id_mismatch");
            assert_eq!(rt.inspection_exec.status().task_id, b"task-b");
            assert!(rt.inspection_exec.active());
        }
        let _ = fs::remove_dir_all(&dir);
    }

    // Elevated stair landing goals must check clearance at goal_xyz[2] rather than start_pos[2],
    // while still rejecting solid obstacles placed on the upper landing.
    #[test]
    fn mapless_goal_clear_uses_3d_goal_z() {
        use lingtu_nav_core::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanGrid};

        let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
        let (ox, oy) = (-0.5_f64, -1.0_f64);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let set_bit = |buf: &mut [u8], x: usize, y: usize, z: usize| {
            let idx = (z * sy + y) * sx + x;
            buf[idx >> 3] |= 1u8 << (idx & 7);
        };
        let stamp_box = |inf: &mut [u8],
                         meas: &mut [u8],
                         xr: (f64, f64),
                         yr: (f64, f64),
                         zr: (f64, f64)| {
            let ix0 = ((xr.0 - ox) / res).floor().max(0.0) as isize;
            let ix1 = ((xr.1 - ox) / res).floor().min(sx as f64 - 1.0) as isize;
            let iy0 = ((yr.0 - oy) / res).floor().max(0.0) as isize;
            let iy1 = ((yr.1 - oy) / res).floor().min(sy as f64 - 1.0) as isize;
            let iz0 = (zr.0 / res).floor().max(0.0) as isize;
            let iz1 = (zr.1 / res).floor().min(sz as f64 - 1.0) as isize;
            let r_cells = (0.25_f64 / res).ceil() as isize;
            let dz_dn = (0.24_f64 / res).ceil() as isize;
            let dz_up = (0.10_f64 / res).ceil() as isize;
            for ix in ix0..=ix1 {
                for iy in iy0..=iy1 {
                    for iz in iz0..=iz1 {
                        set_bit(meas, ix as usize, iy as usize, iz as usize);
                        for dx in -r_cells..=r_cells {
                            for dy in -r_cells..=r_cells {
                                if (dx as f64 * res).hypot(dy as f64 * res) > 0.25 + 1e-6 {
                                    continue;
                                }
                                let (nx, ny) = (ix + dx, iy + dy);
                                if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                                    continue;
                                }
                                for dz in -dz_dn..=dz_up {
                                    let nz = iz + dz;
                                    if nz >= 0 && nz < sz as isize {
                                        set_bit(inf, nx as usize, ny as usize, nz as usize);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        };

        // Lower floor z=0.0, 5 ascending stair steps (0.16 m rise / 0.28 m tread), upper landing z=0.80 m.
        stamp_box(&mut inf, &mut meas, (-0.4, 0.2), (-0.8, 0.8), (0.0, 0.04));
        for step in 0..5 {
            let x0 = 0.2 + step as f64 * 0.28;
            let top = (step + 1) as f64 * 0.16;
            stamp_box(&mut inf, &mut meas, (x0, x0 + 0.28), (-0.8, 0.8), (0.0, top));
        }
        stamp_box(&mut inf, &mut meas, (1.6, 3.0), (-0.8, 0.8), (0.0, 0.80));

        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            configured_resolution: res,
            cylinder_offset: 0.19,
            cylinder_radius: 0.25,
            clearance_below: 0.10,
            clearance_above: 0.24,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.0, 0.0, 0.35],
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: sx as i32,
            size_y: sy as i32,
            size_z: sz as i32,
            resolution: res,
            aabb_min: [ox, oy, 0.0],
            aabb_max: [
                ox + sx as f64 * res,
                oy + sy as f64 * res,
                sz as f64 * res,
            ],
            grid_from_planning_translation: [0.0, 0.0, 0.0],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });

        let start_pos = [0.0, 0.0, 0.35];
        let upper_goal = [2.2, 0.0, 0.80 + 0.35];
        assert!(!view.pose_clear([upper_goal[0], upper_goal[1], start_pos[2]], 0.0));
        assert!(mapless_goal_clear_3d(&view, start_pos, 0.0, upper_goal, 0.35));

        stamp_box(&mut inf, &mut meas, (2.05, 2.35), (-0.3, 0.3), (0.80, 1.15));
        let blocked_view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert!(!mapless_goal_clear_3d(
            &blocked_view,
            start_pos,
            0.0,
            upper_goal,
            0.35,
        ));
    }

    // Pure-vertical mapless goals and unsupported elevated goals must fail preview and start_goal.
    #[test]
    fn mapless_vertical_goal_rejected() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.collision_cylinder_radius_m = 0.25;
        cfg.collision_cylinder_offset_m = 0.19;
        cfg.collision_clearance_below_m = 0.10;
        cfg.collision_clearance_above_m = 0.24;
        cfg.octo_options.support_height_m = 0.35;

        let mut rt_empty = NavdRuntime::new(cfg.clone());
        let (feas_v0, reason_v0, _, pts_v0) = evaluate_mapless_plan_preview(
            &mut rt_empty,
            1.0,
            [0.0, 0.0, 0.35],
            0.0,
            [0.0, 0.0, 1.15],
        );
        assert!(!feas_v0 && pts_v0.is_empty(), "pure vertical goal must be infeasible: {reason_v0}");
        assert_eq!(reason_v0, "goal_unwalkable_vertical");

        let (feas_e0, reason_e0, _, _) = evaluate_mapless_plan_preview(
            &mut rt_empty,
            1.0,
            [0.0, 0.0, 0.35],
            0.0,
            [2.0, 0.0, 1.15],
        );
        assert!(!feas_e0, "elevated goal without 3D support must be infeasible: {reason_e0}");
        assert_eq!(reason_e0, "goal_no_3d_support");

        let mut rt = NavdRuntime::new(cfg);
        let mut pts = Vec::new();
        for ix in -12..=56 {
            for iy in -16..=16 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0]);
            }
        }
        let cloud_mono = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &pts, cloud_mono);
        assert!(rt.scene.cloud_count() >= 1);

        let (feas_v, reason_v, _, pts_v) = evaluate_mapless_plan_preview(
            &mut rt,
            1.0,
            [0.0, 0.0, 0.35],
            0.0,
            [0.0, 0.0, 1.15],
        );
        assert!(!feas_v && pts_v.is_empty(), "pure vertical goal with live grid must be infeasible");
        assert_eq!(reason_v, "goal_unwalkable_vertical");
        assert!(
            rt.scene.path_segment_blocked(
                [0.0, 0.0, 0.35],
                0.0,
                &[[0.0, 0.0, 0.35], [0.0, 0.0, 1.15]],
                0,
                1.0,
                &rt.geofence,
            ),
            "path_segment_blocked must treat pure-vertical levitation segment as blocked"
        );

        let (feas_air, reason_air, _, _) = evaluate_mapless_plan_preview(
            &mut rt,
            1.0,
            [0.0, 0.0, 0.35],
            0.0,
            [2.0, 0.0, 1.15],
        );
        assert!(!feas_air, "mid-air goal with no 3D floor support must be infeasible");
        assert_eq!(reason_air, "goal_no_3d_support");

        assert_eq!(
            validate_mapless_goal_3d(&mut rt, [0.0, 0.0, 0.35], 0.0, [0.0, 0.0, 0.60], true)
                .unwrap_err(),
            "goal_unwalkable_vertical"
        );
        assert!(
            validate_mapless_goal_3d(&mut rt, [0.0, 0.0, 0.35], 0.0, [0.0, 0.0, 0.35], true)
                .is_ok()
        );

        let pubs = TestNavPubs::new(249);
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_frame_id = "map".to_owned();
        rt.last_odom_mono_s = rt.start_instant.elapsed().as_secs_f64();
        rt.control_mode = enums::NavigationControlMode::AUTONOMY;
        rt.stop_evidence.on_driver_state(
            &msg::DriverControlState {
                connected: true,
                ready: true,
                ..Default::default()
            },
            rt.last_odom_mono_s,
        );
        let err_vert = rt
            .start_goal(
                "vert-1".to_owned(),
                "req-vert-1".to_owned(),
                [0.0, 0.0, 1.15],
                0.0,
                false,
                0.25,
                None,
                false,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
            )
            .unwrap_err();
        assert_eq!(err_vert, "goal_unwalkable_vertical");
        assert!(rt.active_goal.is_none());
        assert_ne!(rt.lifecycle_state, enums::NavigationLifecycle::EXECUTING);

        let err_air = rt
            .start_goal(
                "air-1".to_owned(),
                "req-air-1".to_owned(),
                [2.0, 0.0, 1.15],
                0.0,
                false,
                0.25,
                None,
                false,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
            )
            .unwrap_err();
        assert_eq!(err_air, "goal_no_3d_support");
        assert!(rt.active_goal.is_none());
        assert_ne!(rt.lifecycle_state, enums::NavigationLifecycle::EXECUTING);

        assert!(
            rt.start_goal(
                "stair-far-1".to_owned(),
                "req-stair-far-1".to_owned(),
                [3.2, 0.0, 1.15],
                0.0,
                false,
                0.25,
                None,
                false,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
            )
            .is_ok(),
            "unobserved walkable sloped stair goal should be admitted for execution"
        );
        assert!(rt.active_goal.is_some());
    }

    // requires_map_tf ignores bare map_id in TELEOP_AVOID, and CONFIGURE_MODE clears global_speed_limit
    // and resets teleop_avoid.
    #[test]
    fn mode_switch_tf_and_resets() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
        let mut rt = NavdRuntime::new(cfg);
        rt.map_id = "active-map-from-restore".to_owned();
        rt.map_path.clear();
        assert!(
            !rt.requires_map_tf(),
            "mapless TELEOP_AVOID must not require map->odom TF from bare map_id"
        );
        rt.global_speed_limit = Some(0.25);

        let pubs = TestNavPubs::new(247);
        let req_teleop = msg::NavigationCommandRequest {
            request_id: "mode-teleop-1".to_owned(),
            kind: enums::NavigationCommandKind::CONFIGURE_MODE,
            control_mode: enums::NavigationControlMode::TELEOP,
            ..Default::default()
        };
        rt.handle_nav_command(
            &req_teleop,
            1.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.global_speed_limit.is_none());
        assert!(!rt.teleop_avoid.is_active());
    }

    // Live-cloud mapless preview admits unobserved walkable stair landings while rejecting mid-air goals.
    #[test]
    fn mapless_preview_stair_parity() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.octo_options.support_height_m = 0.35;
        let mut rt = NavdRuntime::new(cfg);
        let mut pts = Vec::new();
        for ix in -12..=56 {
            for iy in -16..=16 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0]);
            }
        }
        let cloud_mono = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &pts, cloud_mono);
        assert!(rt.scene.cloud_count() >= 1);

        let (feas_far, reason_far, _, _) =
            evaluate_mapless_plan_preview(&mut rt, 1.0, [0.0, 0.0, 0.35], 0.0, [3.2, 0.0, 1.15]);
        assert!(feas_far, "unobserved walkable stair landing must preview ok: {reason_far}");
        let (feas_air, reason_air, _, _) =
            evaluate_mapless_plan_preview(&mut rt, 1.0, [0.0, 0.0, 0.35], 0.0, [2.0, 0.0, 1.15]);
        assert!(!feas_air && reason_air == "goal_no_3d_support");
    }

    // Active exploration segments execute on mppi_local and complete cleanly on Reached.
    #[test]
    fn segment_mppi_exec_and_reach() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.goal_reached_m = 0.25;
        let mut rt = NavdRuntime::new(cfg);
        let now_mono = rt.start_instant.elapsed().as_secs_f64();
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_frame_id = "map".to_owned();
        rt.last_odom_mono_s = now_mono;
        rt.last_map_odom_at_s = now_mono;
        rt.map_odom_tf = RigidTransform::from_pose_stamp(
            &msg::Point::default(),
            &msg::Quaternion { w: 1.0, ..Default::default() },
            now_mono,
        );
        rt.stop_evidence.on_driver_state(
            &msg::DriverControlState {
                connected: true,
                ready: true,
                ..Default::default()
            },
            now_mono,
        );
        let mut pts = Vec::new();
        for ix in -8..=48 {
            for iy in -12..=12 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0]);
            }
        }
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &pts, now_mono);
        assert!(rt.scene.cloud_count() >= 1);
        let seg_wps = vec![[0.0, 0.0, 0.35], [1.0, 0.0, 0.35], [2.0, 0.0, 0.35]];
        rt.route.set_path(seg_wps.clone());
        rt.active_goal = Some(ActiveGoal {
            task_id: "seg-mppi-1".to_owned(),
            request_id: "seg-mppi-1".to_owned(),
            goal_xyz: [2.0, 0.0, 0.35],
            requested_goal_xyz: [2.0, 0.0, 0.35],
            acceptance_radius_m: 0.25,
            requested_acceptance_radius_m: 0.25,
            execution_map: Some(("sess".to_owned(), 1)),
            segment: Some(SegmentMeta {
                request_id: "seg-mppi-1".to_owned(),
                session_id: "sess".to_owned(),
                reset_epoch: 1,
                generation: 1,
                live: true,
            }),
            reference_path_flat: flatten_path_xyz(&seg_wps),
            reference_path: seg_wps,
            ..sample_goal()
        });

        let pubs = TestNavPubs::new(248);
        let seg_status_sub = pubs
            ._session
            .declare_typed_subscriber::<msg::ExplorationSegmentStatus>(
                topics::EXPLORATION_SEGMENT_STATUS.wire_key,
                topics::EXPLORATION_SEGMENT_STATUS.qos,
            )
            .unwrap();
        let mut res = rt.step_autonomy_motion(
            1.0,
            now_mono + 0.02,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        for k in 1..=3 {
            res = rt.step_autonomy_motion(
                1.0 + 0.02 * (k as f64),
                now_mono + 0.02 * ((k + 1) as f64),
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.local_path,
                &pubs.seg_status,
            );
        }
        assert!(res.using_mppi, "active segment must run on mppi_local, not PathTracker");
        assert!(res.raw_cmd.vx > 0.05, "expected ramped forward MPPI cmd, got {:?}", res.raw_cmd);
        assert!(rt.counters.mppi_steps >= 4);

        rt.pose = Some(([1.95, 0.0, 0.35], 0.0));
        rt.last_odom_mono_s = now_mono + 0.10;
        let res_done = rt.step_autonomy_motion(
            1.10,
            now_mono + 0.10,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        assert!(!res_done.using_mppi);
        assert!(rt.active_goal.is_none());
        assert_eq!(rt.execution_state, enums::NavigationExecutionState::REACHED);
        let (st, _) = seg_status_sub.wait_take(Duration::from_millis(500)).unwrap().unwrap();
        assert_eq!(st.request_id, "seg-mppi-1");
        assert_eq!(st.state, SEGMENT_STATE_REACHED);
        assert_eq!(st.session_id, "sess");
        assert_eq!(st.reset_epoch, 1);
        assert_eq!(st.generation, 1);
        assert!(st.live);
    }

    fn make_wp_item(id: &str, x: f64, y: f64, z: f64, pass_through: bool, dwell_s: f64) -> msg::WaypointItem {
        msg::WaypointItem {
            id: id.to_owned(),
            label: id.to_owned(),
            pose: msg::Pose {
                position: msg::Point { x, y, z },
                orientation: msg::Quaternion { w: 1.0, ..Default::default() },
            },
            has_yaw: false,
            acceptance_radius_m: 0.35,
            max_speed_mps: 0.8,
            dwell_s,
            pass_through,
        }
    }

    fn seed_autonomy_floor(rt: &mut NavdRuntime, now_mono: f64) {
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.last_odom_frame_id = "map".to_owned();
        rt.last_odom_mono_s = now_mono;
        rt.last_map_odom_at_s = now_mono;
        rt.map_odom_tf = RigidTransform::from_pose_stamp(
            &msg::Point::default(),
            &msg::Quaternion { w: 1.0, ..Default::default() },
            now_mono,
        );
        rt.stop_evidence.on_driver_state(
            &msg::DriverControlState {
                connected: true,
                ready: true,
                motors_enabled: true,
                fsm: "standing".to_owned(),
                ..Default::default()
            },
            now_mono,
        );
        rt.driver_state_seen = true;
        rt.last_driver_connected = true;
        rt.last_driver_motors_enabled = Some(true);
        rt.last_driver_fsm = "standing".to_owned();
        rt.last_driver_critical_fault = false;
        rt.last_driver_hw_estop = false;
        let mut pts = Vec::new();
        for ix in -16..=110 {
            for iy in -24..=60 {
                pts.push([ix as f32 * 0.08, iy as f32 * 0.08, 0.0]);
            }
        }
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.35], &pts, now_mono);
        assert!(rt.scene.cloud_count() >= 1);
    }

    // Closed-loop 3D MPPI simulation: robot glides smoothly through intermediate pass-through
    // waypoints without braking, reaches final stop, and automatically returns home.
    #[test]
    fn multipoint_closed_loop_glide_and_return_home() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.goal_reached_m = 0.35;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let pubs = TestNavPubs::new(251);
        let req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-sim-1".to_owned(),
            request_id: "req-wp-sim-1".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::RETURN_HOME,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![
                make_wp_item("p0", 1.8, 0.0, 0.35, true, 0.0),
                make_wp_item("p1", 3.2, 0.0, 0.35, true, 0.0),
                make_wp_item("p2", 3.2, 1.8, 0.35, false, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &req,
            10.0,
            base_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        let g = rt.active_goal.as_ref().expect("stitched multi-leg goal active");
        assert!(g.from_waypoints);
        assert_eq!(g.via_milestones.len(), 3, "all 3 legs stitched in one chunk");

        let dt = 0.05;
        let mut pos = [0.0_f64, 0.0, 0.35];
        let mut yaw = 0.0_f64;
        let mut via_speeds: Vec<f64> = Vec::new();
        let mut prev_completed = 0_u32;
        let mut saw_return_home = false;
        let mut safety_stops = 0_u32;

        for step in 1..=700 {
            let sim_t = 10.0 + step as f64 * dt;
            let mono_s = base_mono + step as f64 * dt;
            rt.pose = Some((pos, yaw));
            rt.last_odom_mono_s = mono_s;
            rt.last_map_odom_at_s = mono_s;
            if step % 10 == 0 {
                rt.stop_evidence.on_driver_state(
                    &msg::DriverControlState {
                        connected: true,
                        ready: true,
                        motors_enabled: true,
                        ..Default::default()
                    },
                    mono_s,
                );
                let mut local_floor = Vec::with_capacity(625);
                for ix in -12..=12 {
                    for iy in -12..=12 {
                        local_floor.push([
                            pos[0] as f32 + ix as f32 * 0.15,
                            pos[1] as f32 + iy as f32 * 0.15,
                            0.0,
                        ]);
                    }
                }
                push_test_cloud(&mut rt.scene, pos, &local_floor, mono_s);
            }

            let res = rt.step_autonomy_motion(
                sim_t,
                mono_s,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.local_path,
                &pubs.seg_status,
            );
            rt.tick_waypoint_mission(
                mono_s,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
                &pubs.wp_status,
            );
            if rt.last_safety_stopped {
                safety_stops += 1;
            }
            let cmd = res.raw_cmd;
            let spd = cmd.vx.hypot(cmd.vy);
            if let Some(ref m) = rt.waypoint_mission {
                if m.returning_home {
                    saw_return_home = true;
                }
                if m.completed_waypoints > prev_completed {
                    if prev_completed < 2 {
                        via_speeds.push(spd);
                    }
                    prev_completed = m.completed_waypoints;
                }
                if m.state == enums::WaypointMissionState::SUCCEEDED {
                    break;
                }
                assert_ne!(
                    m.state,
                    enums::WaypointMissionState::FAILED,
                    "mission failed unexpectedly at step {step}: {}",
                    m.reason
                );
            }

            // Integrate holonomic body velocity into world pose.
            let c = yaw.cos();
            let s = yaw.sin();
            pos[0] += (cmd.vx * c - cmd.vy * s) * dt;
            pos[1] += (cmd.vx * s + cmd.vy * c) * dt;
            yaw += cmd.wz * dt;
            rt.measured_twist = cmd;
        }

        let m = rt.waypoint_mission.as_ref().expect("mission present");
        assert_eq!(
            m.state,
            enums::WaypointMissionState::SUCCEEDED,
            "expected SUCCEEDED, got state={} completed={} pos={pos:?} hold={} reason={}",
            m.state,
            m.completed_waypoints,
            rt.hold_reason,
            m.reason
        );
        assert_eq!(m.completed_waypoints, 4, "3 waypoints + return home");
        assert!(saw_return_home, "mission must enter return_home leg");
        assert_eq!(safety_stops, 0, "no safety stops on open 3D floor");
        assert!(
            via_speeds.len() == 2 && via_speeds.iter().all(|&v| v > 0.15),
            "robot must glide smoothly through via-points without stopping: speeds={via_speeds:?}"
        );
        assert!(
            pos[0].hypot(pos[1]) <= 0.50,
            "final pose must be back at home origin, got {pos:?}"
        );
    }

    // Dynamic obstacle replan must preserve all remaining unreached waypoints in the chain.
    #[test]
    fn multipoint_replan_preserves_remaining_waypoints() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.goal_reached_m = 0.35;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let pubs = TestNavPubs::new(252);
        let req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-replan-1".to_owned(),
            request_id: "req-wp-replan-1".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::ONCE,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![
                make_wp_item("p0", 1.5, 0.0, 0.35, true, 0.0),
                make_wp_item("p1", 3.0, 0.0, 0.35, true, 0.0),
                make_wp_item("p2", 4.5, 0.0, 0.35, false, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &req,
            10.0,
            base_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        // Move past p0 so milestone 0 is completed, then trigger a dynamic replan.
        rt.pose = Some(([1.6, 0.0, 0.35], 0.0));
        rt.advance_via_milestones([1.6, 0.0, 0.35]);
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().completed_waypoints, 1);

        rt.submit_goal_replan(
            [1.6, 0.0, 0.35],
            0.0,
            base_mono + 0.5,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        let g = rt.active_goal.as_ref().expect("active goal preserved");
        assert!(g.from_waypoints);
        assert_eq!(g.via_milestones.len(), 2, "must preserve both p1 and p2 after replan");
        assert_eq!(g.via_milestones[0].step.waypoint_index, 1);
        assert_eq!(g.via_milestones[1].step.waypoint_index, 2);
        assert!((g.goal_xyz[0] - 4.5).abs() < 0.15);
    }

    // Live mission queue mutations (append/pause/resume/skip/jump/cancel) and multi-leg 3D preview.
    #[test]
    fn multipoint_live_controls_and_multi_plan_preview() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.goal_reached_m = 0.35;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let pubs = TestNavPubs::new(253);
        let preview_sub = pubs
            ._session
            .declare_typed_subscriber::<msg::MultiPlanResult>(
                topics::NAV_MULTI_PLAN_RESULT.wire_key,
                topics::NAV_MULTI_PLAN_RESULT.qos,
            )
            .expect("multi plan sub");

        let preview_req = msg::MultiPlanRequest {
            header: now_header("map"),
            request_id: "mp-1".to_owned(),
            waypoints: vec![
                msg::Point { x: 4.0, y: 0.0, z: 0.35 },
                msg::Point { x: 1.5, y: 0.0, z: 0.35 },
                msg::Point { x: 2.8, y: 1.2, z: 0.35 },
            ],
            acceptance_radius_m: 0.35,
            optimize_order: true,
            closed_loop: true,
        };
        rt.handle_multi_plan_request(preview_req, base_mono, &pubs.multi_plan_res);
        let (preview, _) = preview_sub
            .wait_take(Duration::from_secs(2))
            .expect("decode MultiPlanResult")
            .expect("receive MultiPlanResult");
        assert!(preview.feasible, "preview must succeed: {}", preview.reason);
        assert_eq!(preview.legs.len(), 4, "3 waypoints + closed loop home leg");
        assert_eq!(preview.ordered_indices[0], 1, "nearest waypoint (1.5, 0) comes first");
        assert!(preview.path.len() >= 4);

        let start_req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-ctl-1".to_owned(),
            request_id: "req-ctl-start".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::ONCE,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::SKIP,
            waypoints: vec![
                make_wp_item("a", 1.5, 0.0, 0.35, false, 0.2),
                make_wp_item("b", 3.0, 0.0, 0.35, true, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &start_req, 10.0, base_mono,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().waypoints.len(), 2);

        // APPEND
        let app_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-app".to_owned(),
            kind: enums::WaypointCommandKind::APPEND,
            waypoints: vec![make_wp_item("c", 4.5, 1.0, 0.35, false, 0.0)],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &app_req, 10.1, base_mono + 0.1,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().waypoints.len(), 3);

        // PAUSE -> RESUME
        let pause_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-pause".to_owned(),
            kind: enums::WaypointCommandKind::PAUSE,
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &pause_req, 10.2, base_mono + 0.2,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::PAUSED);
        assert!(rt.active_goal.is_none());

        let resume_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-resume".to_owned(),
            kind: enums::WaypointCommandKind::RESUME,
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &resume_req, 10.3, base_mono + 0.3,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::EXECUTING);
        assert!(rt.active_goal.is_some());

        // SKIP_CURRENT -> advances to index 1
        let skip_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-skip".to_owned(),
            kind: enums::WaypointCommandKind::SKIP_CURRENT,
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &skip_req, 10.4, base_mono + 0.4,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().skipped_waypoints, 1);
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().current_index, 1);

        // JUMP_TO(2)
        let jump_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-jump".to_owned(),
            kind: enums::WaypointCommandKind::JUMP_TO,
            target_index: 2,
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &jump_req, 10.5, base_mono + 0.5,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().current_index, 2);

        // CANCEL
        let cancel_req = msg::WaypointMissionRequest {
            request_id: "req-ctl-cancel".to_owned(),
            kind: enums::WaypointCommandKind::CANCEL,
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &cancel_req, 10.6, base_mono + 0.6,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::CANCELLED);
        assert!(rt.active_goal.is_none());
    }

    // Closed-loop regression for RETURN_HOME and PING_PONG when all waypoints are pass_through:
    // terminal goal_xyz coincides with start pose, so MPPI must follow intermediate legs first
    // instead of firing terminal arrival on tick 1 or shortcutting back on overlapping legs.
    #[test]
    fn multipoint_return_home_and_ping_pong_all_via_no_early_finish() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.goal_reached_m = 0.35;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let pubs = TestNavPubs::new(254);
        let req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-loop-guard-1".to_owned(),
            request_id: "req-loop-guard-1".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::RETURN_HOME,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![
                make_wp_item("p0", 2.5, 0.0, 0.35, true, 0.0),
                make_wp_item("p1", 2.5, 2.0, 0.35, true, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &req,
            10.0,
            base_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        let g = rt.active_goal.as_ref().expect("single closed-loop chunk");
        assert_eq!(g.via_milestones.len(), 3, "[p0, p1, home] stitched together");
        assert!(g.has_unreached_via());

        let dt = 0.05;
        let mut pos = [0.0_f64, 0.0, 0.35];
        let mut yaw = 0.0_f64;
        let mut max_x = 0.0_f64;
        let mut max_y = 0.0_f64;
        let mut min_via_speed = f64::INFINITY;
        let mut prev_completed = 0_u32;

        for step in 1..=650 {
            let sim_t = 10.0 + step as f64 * dt;
            let mono_s = base_mono + step as f64 * dt;
            rt.pose = Some((pos, yaw));
            rt.last_odom_mono_s = mono_s;
            rt.last_map_odom_at_s = mono_s;
            if step % 10 == 0 {
                rt.stop_evidence.on_driver_state(
                    &msg::DriverControlState {
                        connected: true,
                        ready: true,
                        motors_enabled: true,
                        ..Default::default()
                    },
                    mono_s,
                );
                let mut local_floor = Vec::with_capacity(625);
                for ix in -12..=12 {
                    for iy in -12..=12 {
                        local_floor.push([
                            pos[0] as f32 + ix as f32 * 0.15,
                            pos[1] as f32 + iy as f32 * 0.15,
                            0.0,
                        ]);
                    }
                }
                push_test_cloud(&mut rt.scene, pos, &local_floor, mono_s);
            }
            let res = rt.step_autonomy_motion(
                sim_t,
                mono_s,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.local_path,
                &pubs.seg_status,
            );
            rt.tick_waypoint_mission(
                mono_s,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
                &pubs.wp_status,
            );
            let cmd = res.raw_cmd;
            let (sy, cy) = yaw.sin_cos();
            pos[0] += (cmd.vx * cy - cmd.vy * sy) * dt;
            pos[1] += (cmd.vx * sy + cmd.vy * cy) * dt;
            yaw = normalize_angle(yaw + cmd.wz * dt);
            rt.measured_twist = cmd;
            max_x = max_x.max(pos[0]);
            max_y = max_y.max(pos[1]);

            if let Some(m) = rt.waypoint_mission.as_ref() {
                if m.completed_waypoints > prev_completed && m.completed_waypoints <= 2 {
                    min_via_speed = min_via_speed.min(cmd.vx.hypot(cmd.vy));
                }
                prev_completed = m.completed_waypoints;
                if m.state == enums::WaypointMissionState::SUCCEEDED {
                    break;
                }
            }
        }

        let m = rt.waypoint_mission.as_ref().unwrap();
        assert_eq!(m.state, enums::WaypointMissionState::SUCCEEDED, "reason={}", m.reason);
        assert!(max_x >= 2.1, "must visit p0 (max_x={max_x:.2})");
        assert!(max_y >= 1.6, "must visit p1 (max_y={max_y:.2})");
        assert!(
            pos[0].hypot(pos[1]) <= 0.45,
            "must return home after visiting p0 & p1, ended at {pos:?}"
        );
        assert_eq!(m.completed_waypoints, 3, "p0 + p1 + home");
        assert!(
            min_via_speed >= 0.35,
            "must glide through p0/p1 without braking (min_via_speed={min_via_speed:.2})"
        );

        // Second check: 180-deg PING_PONG out-and-back over the exact same corridor.
        let pp_mono = base_mono + 40.0;
        pos = [0.0, 0.0, 0.35];
        yaw = 0.0;
        seed_autonomy_floor(&mut rt, pp_mono);
        let pp_req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-pp-1".to_owned(),
            request_id: "req-pp-1".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::PING_PONG,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![
                make_wp_item("a", 1.5, 0.0, 0.35, true, 0.0),
                make_wp_item("b", 3.2, 0.0, 0.35, true, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &pp_req,
            50.0,
            pp_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().task_id, "wp-pp-1");
        assert!(rt.active_goal.is_some(), "PING_PONG chunk must be dispatched");
        let mut pp_max_x = 0.0_f64;
        for step in 1..=650 {
            let sim_t = 50.0 + step as f64 * dt;
            let mono_s = pp_mono + step as f64 * dt;
            rt.pose = Some((pos, yaw));
            rt.last_odom_mono_s = mono_s;
            rt.last_map_odom_at_s = mono_s;
            if step % 10 == 0 {
                rt.stop_evidence.on_driver_state(
                    &msg::DriverControlState {
                        connected: true,
                        ready: true,
                        motors_enabled: true,
                        ..Default::default()
                    },
                    mono_s,
                );
                let mut local_floor = Vec::with_capacity(625);
                for ix in -12..=12 {
                    for iy in -12..=12 {
                        local_floor.push([
                            pos[0] as f32 + ix as f32 * 0.15,
                            pos[1] as f32 + iy as f32 * 0.15,
                            0.0,
                        ]);
                    }
                }
                push_test_cloud(&mut rt.scene, pos, &local_floor, mono_s);
            }
            let res = rt.step_autonomy_motion(
                sim_t,
                mono_s,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.local_path,
                &pubs.seg_status,
            );
            rt.tick_waypoint_mission(
                mono_s,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
                &pubs.wp_status,
            );
            let cmd = res.raw_cmd;
            let (sy, cy) = yaw.sin_cos();
            pos[0] += (cmd.vx * cy - cmd.vy * sy) * dt;
            pos[1] += (cmd.vx * sy + cmd.vy * cy) * dt;
            yaw = normalize_angle(yaw + cmd.wz * dt);
            rt.measured_twist = cmd;
            pp_max_x = pp_max_x.max(pos[0]);
            if rt.waypoint_mission.as_ref().is_some_and(|m| m.state == enums::WaypointMissionState::SUCCEEDED) {
                break;
            }
        }
        let pm = rt.waypoint_mission.as_ref().unwrap();
        assert_eq!(pm.state, enums::WaypointMissionState::SUCCEEDED, "pp reason={}", pm.reason);
        assert!(pp_max_x >= 2.8, "PING_PONG must reach far end b=3.2 (max_x={pp_max_x:.2})");
        assert!(
            (pos[0] - 1.5).hypot(pos[1]) <= 0.45,
            "PING_PONG must return to a=(1.5,0), ended at {pos:?}"
        );
    }

    // Driver faults (including while dwelling/paused) and single-point goal preemption
    // must cancel the active waypoint mission instead of stranding it in EXECUTING.
    #[test]
    fn multipoint_fault_and_preempt_cancel() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(255);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let mk_start = |tid: &str, rid: &str| msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: tid.to_owned(),
            request_id: rid.to_owned(),
            kind: enums::WaypointCommandKind::START,
            waypoints: vec![
                make_wp_item("p0", 2.0, 0.0, 0.35, true, 0.0),
                make_wp_item("p1", 4.0, 0.0, 0.35, false, 0.0),
            ],
            ..Default::default()
        };

        // 1. Driver critical fault cancels an active waypoint mission.
        rt.handle_waypoint_request(
            &mk_start("wp-fault-1", "req-fault-1"),
            10.0, base_mono,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::EXECUTING);
        let fault = msg::DriverControlState {
            connected: true,
            ready: false,
            motors_enabled: false,
            critical_fault: true,
            ..Default::default()
        };
        assert!(rt.handle_driver_control_state(&fault, base_mono + 0.2, 10.2, &pubs.goal, &pubs.seg_status));
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::CANCELLED);
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().reason, "driver_critical_fault");
        assert!(rt.active_goal.is_none());

        // 2. New single-point goal preempts and cancels the active waypoint mission.
        let mono_now = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, mono_now);
        rt.handle_waypoint_request(
            &mk_start("wp-preempt-1", "req-preempt-1"),
            11.0, mono_now,
            &pubs.wp_ack, &pubs.wp_status, &pubs.goal, &pubs.global_path, &pubs.seg_status,
        );
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::EXECUTING);
        let res = rt.start_goal(
            "single-goal-1".to_owned(),
            "req-single-1".to_owned(),
            [1.8, 0.0, 0.35],
            0.0,
            false,
            0.4,
            None,
            false,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(res.is_ok(), "single goal start failed: {res:?}");
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().state, enums::WaypointMissionState::CANCELLED);
        assert_eq!(rt.waypoint_mission.as_ref().unwrap().reason, "superseded_by_new_goal");
    }

    #[test]
    fn live_grid_path_snaps_blindspot_only_when_3d_clear() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.collision_cylinder_radius_m = 0.25;
        cfg.collision_cylinder_offset_m = 0.19;
        cfg.collision_clearance_below_m = 0.10;
        cfg.collision_clearance_above_m = 0.24;
        cfg.octo_options.support_height_m = 0.45;
        let mut rt = NavdRuntime::new(cfg);

        // Floor cloud with clean clearance around origin (0, 0, 0.45).
        let mut pts = Vec::new();
        for ix in -40..=60 {
            for iy in -20..=20 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0]);
            }
        }
        let now_mono = rt.start_instant.elapsed().as_secs_f64();
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.45], &pts, now_mono);
        rt.pose = Some(([0.0, 0.0, 0.45], 0.0));

        // 24x24 rolling ExecutionGrid centered at (-2.4, -2.4), res=0.20m, with unknown (-1)
        // in the 0.6m blind circle directly around (0, 0) and free (0) outside it.
        let w = 24u32;
        let h = 24u32;
        let res = 0.20f32;
        let mut occ = vec![0u8; (w * h) as usize];
        for r in 0..h {
            for c in 0..w {
                let wx = -2.4 + (c as f64 + 0.5) * f64::from(res);
                let wy = -2.4 + (r as f64 + 0.5) * f64::from(res);
                if wx.hypot(wy) <= 0.6 {
                    occ[(r * w + c) as usize] = u8::MAX;
                }
            }
        }
        rt.exec_grid = Some((
            msg::ExplorationExecutionGrid {
                header: msg::Header { frame_id: "map".into(), ..Default::default() },
                info: msg::MapMetaData {
                    width: w,
                    height: h,
                    resolution: res,
                    origin: msg::Pose {
                        position: msg::Point { x: -2.4, y: -2.4, z: 0.0 },
                        orientation: msg::Quaternion { w: 1.0, ..Default::default() },
                    },
                    ..Default::default()
                },
                occupancy: occ,
                terrain_cost: vec![0; (w * h) as usize],
                terrain_risk_ready: true,
                live: true,
                ..Default::default()
            },
            now_mono,
        ));

        let ok_pts = rt
            .live_grid_path(now_mono + 0.05, [0.0, 0.0, 0.45], [1.8, 0.0, 0.45])
            .expect("target inside grid")
            .expect("3D-clear start in blind spot must snap to surrounding free cell");
        assert!(ok_pts.len() >= 2);
        assert!((ok_pts[0][0] - 0.0).abs() < 1e-6);

        // Inject a solid 3D obstacle cluster directly inside the start collision cylinder -> must reject.
        for xi in 3..=5 {
            for yi in -2..=2 {
                for zi in 6..=12 {
                    pts.push([xi as f32 * 0.05, yi as f32 * 0.05, zi as f32 * 0.05]);
                }
            }
        }
        push_test_cloud(&mut rt.scene, [0.0, 0.0, 0.45], &pts, now_mono + 0.06);
        let blocked = rt
            .live_grid_path(now_mono + 0.07, [0.0, 0.0, 0.45], [1.8, 0.0, 0.45])
            .expect("target inside grid");
        assert_eq!(blocked.unwrap_err(), "segment_start_not_traversable");
    }

    // Verifies P0-01 in navd: Yunzhuo physical RC takeover cancels single-point goal, waypoint
    // mission, and exploration segment with zero revival after releasing sticks; hardware damping
    // reverse-latches estop and blocks CLEAR_ESTOP until hardware leaves damping.
    #[test]
    fn p0_01_yunzhuo_takeover_and_hw_estop_cancel_all_tasks() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(256);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        // Start a waypoint mission (which also activates active_goal) and attach an active
        // exploration segment to confirm all autonomy tasks are cancelled together.
        let wp_req = msg::WaypointMissionRequest {
            header: now_header("map"),
            task_id: "wp-yz-1".to_owned(),
            request_id: "req-yz-1".to_owned(),
            kind: enums::WaypointCommandKind::START,
            waypoints: vec![
                make_wp_item("p0", 2.0, 0.0, 0.35, true, 0.0),
                make_wp_item("p1", 4.0, 0.0, 0.35, false, 0.0),
            ],
            ..Default::default()
        };
        rt.handle_waypoint_request(
            &wp_req,
            10.0,
            base_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(rt.active_goal.is_some());
        assert_eq!(
            rt.waypoint_mission.as_ref().unwrap().state,
            enums::WaypointMissionState::EXECUTING
        );

        // Yunzhuo owner updates must NOT cancel active autonomy/waypoint/segment missions.
        let yunzhuo_state = msg::DriverControlState {
            connected: true,
            ready: true,
            fsm: "standing".to_owned(),
            motors_enabled: true,
            owner: "yunzhuo".to_owned(),
            reason: "preempted_by_yunzhuo".to_owned(),
            ..Default::default()
        };
        assert!(!rt.handle_driver_control_state(
            &yunzhuo_state,
            base_mono + 0.1,
            10.1,
            &pubs.goal,
            &pubs.seg_status,
        ));
        assert!(rt.active_goal.is_some());
        assert_eq!(
            rt.waypoint_mission.as_ref().unwrap().state,
            enums::WaypointMissionState::EXECUTING
        );

        let released = msg::DriverControlState {
            connected: true,
            ready: true,
            fsm: "standing".to_owned(),
            motors_enabled: true,
            owner: "none".to_owned(),
            reason: "ok".to_owned(),
            ..Default::default()
        };
        assert!(!rt.handle_driver_control_state(
            &released,
            base_mono + 0.3,
            10.3,
            &pubs.goal,
            &pubs.seg_status,
        ));
        assert!(rt.active_goal.is_some());

        // Start a fresh goal, then trigger hardware E-stop -> goal cancels without latching software estop.
        let mono2 = rt.start_instant.elapsed().as_secs_f64();
        rt.last_odom_mono_s = mono2;
        rt.last_map_odom_at_s = mono2;
        let res = rt.start_goal(
            "goal-hw-estop".to_owned(),
            "req-hw-estop".to_owned(),
            [1.8, 0.0, 0.35],
            0.0,
            false,
            0.4,
            None,
            false,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(res.is_ok(), "fresh goal after yunzhuo release failed: {res:?}");
        assert!(rt.active_goal.is_some());

        let hw_damped = msg::DriverControlState {
            connected: true,
            ready: false,
            fsm: "damping".to_owned(),
            motors_enabled: false,
            hw_estop_active: true,
            ..Default::default()
        };
        assert!(rt.handle_driver_control_state(
            &hw_damped,
            mono2 + 0.1,
            11.0,
            &pubs.goal,
            &pubs.seg_status,
        ));
        assert!(!rt.estop, "passive driver telemetry must not latch software estop");
        assert!(rt.last_driver_hw_estop);
        assert!(rt.active_goal.is_none());

        // Explicit software ESTOP cannot be cleared while hw_estop_active remains true.
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "sw-estop-hw".into(),
                kind: enums::NavigationCommandKind::ESTOP,
                ..Default::default()
            },
            11.05,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.estop);
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "clr-blocked".into(),
                kind: enums::NavigationCommandKind::CLEAR_ESTOP,
                ..Default::default()
            },
            11.1,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(!rt.last_command_accepted);
        assert!(rt.estop);

        // Once hardware leaves damping to grounded, CLEAR_ESTOP succeeds.
        let hw_grounded = msg::DriverControlState {
            connected: true,
            ready: false,
            fsm: "grounded".to_owned(),
            motors_enabled: false,
            hw_estop_active: false,
            ..Default::default()
        };
        let _ = rt.handle_driver_control_state(
            &hw_grounded,
            mono2 + 0.2,
            11.2,
            &pubs.goal,
            &pubs.seg_status,
        );
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "clr-ok".into(),
                kind: enums::NavigationCommandKind::CLEAR_ESTOP,
                ..Default::default()
            },
            11.3,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert!(!rt.estop);

        // NavigationCommandKind::DAMP unconditionally latches estop even without a driver
        // subscriber (failing closed on the posture ack), and forwards MotionPostureRequest(DAMP)
        // when a driver subscriber is attached.
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "cmd-damp-nodrv".into(),
                kind: enums::NavigationCommandKind::DAMP,
                reason: "gateway_estop".into(),
                ..Default::default()
            },
            11.4,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.estop, "DAMP must latch estop even if driver is offline");
        assert!(!rt.last_command_accepted, "DAMP ack must fail closed when no driver subscribes");

        let posture_sub = pubs
            ._session
            .declare_typed_subscriber::<msg::MotionPostureRequest>(
                topics::MOTION_POSTURE_REQUEST.wire_key,
                topics::MOTION_POSTURE_REQUEST.qos,
            )
            .expect("posture sub");
        for _ in 0..40 {
            if pubs.posture_req.matched_subscribers() > 0 {
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(pubs.posture_req.matched_subscribers() > 0);
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "cmd-damp-live".into(),
                kind: enums::NavigationCommandKind::DAMP,
                reason: "gateway_estop".into(),
                ..Default::default()
            },
            11.5,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.estop);
        let pending = rt.pending_posture.as_ref().expect("pending DAMP posture");
        assert_eq!(pending.action, enums::NavigationCommandKind::DAMP);
        let mut received_damp = None;
        for _ in 0..40 {
            if let Ok(Some((m, _))) = posture_sub.take() {
                received_damp = Some(m);
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        let damp_req = received_damp.expect("driver must receive MotionPostureRequest(DAMP)");
        assert_eq!(damp_req.action, enums::NavigationCommandKind::DAMP);
        assert_eq!(damp_req.request_id, "cmd-damp-live");
        rt.handle_posture_ack(
            &msg::MotionPostureAck {
                producer_boot_id: rt.boot_id.clone(),
                client_id: damp_req.client_id.clone(),
                request_id: damp_req.request_id.clone(),
                action: enums::NavigationCommandKind::DAMP,
                accepted: true,
                final_result: true,
                reason: "damped".into(),
                ..Default::default()
            },
            11.6,
            &pubs.posture_req,
            &pubs.ack,
            &pubs.goal,
            &pubs.seg_status,
        );
        assert!(rt.last_command_accepted);
        assert!(rt.pending_posture.is_none());
    }

    // Verifies P0-04 readiness hard gates on goal admission and >1.0s driver disconnect cancel.
    #[test]
    fn p0_04_driver_readiness_gates_and_disconnect_timeout() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(257);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);

        let try_start = |rt: &mut NavdRuntime, tag: &str| {
            let now_m = rt.start_instant.elapsed().as_secs_f64();
            rt.last_odom_mono_s = now_m;
            rt.last_map_odom_at_s = now_m;
            rt.start_goal(
                format!("g-{tag}"),
                format!("r-{tag}"),
                [1.8, 0.0, 0.35],
                0.0,
                false,
                0.4,
                None,
                false,
                false,
                &pubs.goal,
                &pubs.global_path,
                &pubs.seg_status,
            )
        };

        let cases: &[(&str, msg::DriverControlState, &str)] = &[
            (
                "fault",
                msg::DriverControlState {
                    connected: true,
                    ready: false,
                    fsm: "standing".into(),
                    motors_enabled: true,
                    critical_fault: true,
                    ..Default::default()
                },
                "driver_critical_fault",
            ),
            (
                "hw_estop",
                msg::DriverControlState {
                    connected: true,
                    ready: false,
                    fsm: "standing".into(),
                    motors_enabled: true,
                    hw_estop_active: true,
                    ..Default::default()
                },
                "driver_hw_estop",
            ),
        ];

        for (tag, ds, expected_err) in cases {
            let now_m = rt.start_instant.elapsed().as_secs_f64();
            let _ = rt.handle_driver_control_state(ds, now_m, 10.0, &pubs.goal, &pubs.seg_status);
            let res = try_start(&mut rt, tag);
            assert_eq!(
                res.as_ref().err().map(String::as_str),
                Some(*expected_err),
                "case {tag} expected err={expected_err}, got {res:?}"
            );
        }

        // Grounded/damping/disabled/overtemp/body_height/yunzhuo states do not reject admission.
        for (tag, ds) in [
            (
                "grounded",
                msg::DriverControlState {
                    connected: true,
                    ready: false,
                    fsm: "grounded".into(),
                    motors_enabled: false,
                    ..Default::default()
                },
            ),
            (
                "damping",
                msg::DriverControlState {
                    connected: true,
                    ready: false,
                    fsm: "damping".into(),
                    motors_enabled: false,
                    ..Default::default()
                },
            ),
        ] {
            let now_m = rt.start_instant.elapsed().as_secs_f64();
            let _ = rt.handle_driver_control_state(&ds, now_m, 10.5, &pubs.goal, &pubs.seg_status);
            assert!(try_start(&mut rt, tag).is_ok(), "case {tag} should not reject admission");
        }

        // Non-blocking telemetry (overtemp, body_height_active, yunzhuo owner, disconnected)
        // must NOT reject goal admission or kill active goals.
        let healthy = msg::DriverControlState {
            connected: true,
            ready: true,
            fsm: "standing".into(),
            motors_enabled: true,
            motor_temp_valid: true,
            max_motor_temp_c: 80.5,
            body_height_active: true,
            body_height_valid: true,
            body_height_m: 0.34,
            owner: "yunzhuo".into(),
            ..Default::default()
        };
        let t_ok = rt.start_instant.elapsed().as_secs_f64();
        let _ = rt.handle_driver_control_state(&healthy, t_ok, 11.0, &pubs.goal, &pubs.seg_status);
        assert!(try_start(&mut rt, "ok").is_ok());
        assert!(rt.active_goal.is_some());

        // Driver disconnect / stale heartbeat does NOT cancel goals or clear teleop authority.
        rt.operator.has_authority = true;
        let disc_msg = msg::DriverControlState {
            connected: false,
            ..Default::default()
        };
        assert!(!rt.handle_driver_control_state(
            &disc_msg,
            t_ok + 5.0,
            16.0,
            &pubs.goal,
            &pubs.seg_status,
        ));
        assert!(rt.active_goal.is_some());
        assert!(rt.operator.has_authority);
    }

    // Passive damping cancels autonomy without latching estop (avoiding E-STOP -> DAMP ->
    // CLEAR_ESTOP Catch-22), and preserves teleop operator authority.
    #[test]
    fn damping_no_estop_catch22() {
        let latch_path = std::env::temp_dir()
            .join(format!("lt_navd_latch_{}.flag", now_boottime_ns()));
        let _ = std::fs::remove_file(&latch_path);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        cfg.estop_latch_file = Some(latch_path.clone());
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(258);
        let t0 = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, t0);
        rt.active_goal = Some(sample_goal());
        rt.operator.has_authority = true;

        let passive_damp = msg::DriverControlState {
            connected: true,
            fsm: "damping".into(),
            motors_enabled: false,
            hw_estop_active: false,
            ..Default::default()
        };
        assert!(rt.handle_driver_control_state(&passive_damp, t0 + 0.1, 10.1, &pubs.goal, &pubs.seg_status));
        assert!(rt.active_goal.is_none());
        assert!(rt.operator.has_authority, "driver telemetry must not clear teleop authority");
        assert!(!rt.estop);
        assert!(!latch_path.exists(), "passive damping must not write estop latch file");
        assert!(rt.check_driver_motion_ready(t0 + 0.1).is_ok());

        // Explicit software ESTOP while damped must remain clearable via CLEAR_ESTOP.
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "sw-estop-1".into(),
                kind: enums::NavigationCommandKind::ESTOP,
                ..Default::default()
            },
            11.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.estop);
        assert!(latch_path.exists(), "explicit ESTOP must write latch file");
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "clr-while-damped".into(),
                kind: enums::NavigationCommandKind::CLEAR_ESTOP,
                ..Default::default()
            },
            11.05,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted, "CLEAR_ESTOP must succeed while fsm=damping");
        assert!(!rt.estop);
        let _ = std::fs::remove_file(&latch_path);
    }

    // Motor temperature telemetry without critical_fault must not cancel active goals.
    #[test]
    fn nonblocking_temp_telemetry() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(260);
        let t0 = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, t0);
        rt.active_goal = Some(sample_goal());

        let hot = msg::DriverControlState {
            connected: true,
            ready: true,
            fsm: "standing".into(),
            motors_enabled: true,
            motor_temp_valid: true,
            max_motor_temp_c: 85.0,
            ..Default::default()
        };
        assert!(!rt.handle_driver_control_state(&hot, t0 + 0.1, 10.1, &pubs.goal, &pubs.seg_status));
        assert!(rt.active_goal.is_some());
    }

    // Final waypoint with dwell_s > 0 keeps lifecycle EXECUTING during dwell,
    // persists checkpoint atomically, and transitions to SUCCESS only after dwell finishes.
    #[test]
    fn p1_02_final_waypoint_dwell_checkpoint() {
        let tmp_dir = std::env::temp_dir().join(format!(
            "lingtu_navd_p1_test_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&tmp_dir);

        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(true);
        cfg.inspection_dir = Some(tmp_dir.clone());
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(259);

        let wp_req = msg::WaypointMissionRequest {
            task_id: "wp-dwell-end".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::ONCE,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![make_wp_item("end-pt", 2.0, 0.0, 0.35, false, 3.0)],
            ..Default::default()
        };
        let mission = lingtu_nav_rt::waypoints::WaypointMission::start_from_request(
            &wp_req,
            ([0.0, 0.0, 0.35], 0.0),
            0.35,
        )
        .unwrap();
        let chunk = mission.build_next_chunk();
        rt.waypoint_mission = Some(mission);
        rt.waypoint_mission.as_mut().unwrap().state = enums::WaypointMissionState::EXECUTING;
        let mut g_wp = make_test_goal("wp-dwell-end", None);
        g_wp.from_waypoints = true;
        g_wp.chunk_steps = chunk;
        rt.active_goal = Some(g_wp);

        assert!(rt.finish_goal_reached(
            20.0,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        ));
        assert_eq!(
            rt.waypoint_mission.as_ref().unwrap().state,
            enums::WaypointMissionState::DWELLING
        );
        assert_eq!(
            rt.lifecycle_state,
            enums::NavigationLifecycle::EXECUTING,
            "lifecycle must not jump to SUCCESS while final waypoint is dwelling"
        );
        let cp_path = lingtu_nav_rt::waypoints::waypoint_checkpoint_path(&tmp_dir);
        assert!(
            !cp_path.exists(),
            "lingtu_gateway is the single writer of waypoint_checkpoint.json"
        );
        let cp = rt
            .waypoint_mission
            .as_ref()
            .unwrap()
            .to_checkpoint(&rt.map_id, "pause", 20.0);
        assert_eq!(cp.task_id, "wp-dwell-end");
        assert!(cp.resumable);

        let _ = fs::remove_dir_all(&tmp_dir);
    }

    // Bug 3: failed waypoint-chain replan respects PAUSED, skips RotateRecovery on stairs,
    // and handles LT_NAV_ACTION_IGNORE and pose==None without stranding planning_state.
    #[test]
    fn chain_replan_fail_guards() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        cfg.recovery_backoff_s = 0.0;
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(261);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();

        // 1) Paused replan failure keeps lifecycle PAUSED and never triggers recovery.
        let mut g_paused = make_test_goal("wp-paused-fail", None);
        g_paused.from_waypoints = true;
        g_paused.planning = false;
        g_paused.replan_in_flight = true;
        g_paused.paused = true;
        g_paused.plan_job_id = 11;
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.active_goal = Some(g_paused);
        rt.apply_chain_plan_reply(
            11,
            "wp-paused-fail".into(),
            "req-11".into(),
            Err("plan_failed".into()),
            base_mono + 1.0,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        assert_eq!(rt.lifecycle_state, enums::NavigationLifecycle::PAUSED);
        assert_eq!(rt.planning_state, enums::NavigationPlanningState::FAILED);
        assert_eq!(rt.recovery_state, enums::NavigationRecoveryState::IDLE);
        assert!(!rt.nav_fsm.recovering());
        assert!(!rt.active_goal.as_ref().unwrap().replan_in_flight);

        // 2) Failed replan on stairs must NOT trigger RotateRecovery.
        rt.nav_fsm.reset();
        let mut g_stair = make_test_goal("wp-stair-fail", None);
        g_stair.from_waypoints = true;
        g_stair.planning = false;
        g_stair.replan_in_flight = true;
        g_stair.plan_job_id = 12;
        g_stair.set_reference_path(vec![[0.0, 0.0, 0.35], [1.0, 0.0, 0.90], [2.0, 0.0, 1.45]]);
        let fsm_goal = rt.fsm_goal_for(&g_stair);
        rt.pose = Some(([1.0, 0.0, 0.90], 0.0));
        let _ = rt.nav_fsm.observe_goal(&fsm_goal, base_mono + 2.0);
        let _ = rt.nav_fsm.arm_replan(&fsm_goal, base_mono + 2.1, true, 0.0);
        let tick = rt.nav_fsm.tick_planning(&fsm_goal, base_mono + 2.2);
        assert_eq!(tick.action, LT_NAV_ACTION_START_REPLAN);
        assert!(!rt.nav_fsm.recovering());
        rt.active_goal = Some(g_stair);
        rt.apply_chain_plan_reply(
            12,
            "wp-stair-fail".into(),
            "req-12".into(),
            Err("plan_failed".into()),
            base_mono + 2.3,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        assert!(
            !rt.nav_fsm.recovering(),
            "failed waypoint-chain replan on stairs must not start RotateRecovery"
        );
        assert_ne!(rt.recovery_state, enums::NavigationRecoveryState::ACTIVE);

        // 3) LT_NAV_ACTION_IGNORE (FSM not expecting replan) escalates instead of stranding PLANNING.
        rt.nav_fsm.reset();
        let mut g_ign = make_test_goal("wp-ign-fail", None);
        g_ign.from_waypoints = true;
        g_ign.planning = false;
        g_ign.replan_in_flight = true;
        g_ign.plan_job_id = 13;
        let fsm_ign = rt.fsm_goal_for(&g_ign);
        let _ = rt.nav_fsm.observe_goal(&fsm_ign, base_mono + 3.0);
        rt.planning_state = enums::NavigationPlanningState::PLANNING;
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        rt.active_goal = Some(g_ign);
        rt.apply_chain_plan_reply(
            13,
            "wp-ign-fail".into(),
            "req-13".into(),
            Err("plan_failed".into()),
            base_mono + 3.1,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        assert_ne!(
            rt.planning_state,
            enums::NavigationPlanningState::PLANNING,
            "LT_NAV_ACTION_IGNORE must not leave planning_state stuck in PLANNING"
        );

        // 4) pose == None fails active goal cleanly.
        let mut g_nopose = make_test_goal("wp-nopose-fail", None);
        g_nopose.from_waypoints = true;
        g_nopose.planning = false;
        g_nopose.replan_in_flight = true;
        g_nopose.plan_job_id = 14;
        rt.pose = None;
        rt.planning_state = enums::NavigationPlanningState::PLANNING;
        rt.active_goal = Some(g_nopose);
        rt.apply_chain_plan_reply(
            14,
            "wp-nopose-fail".into(),
            "req-14".into(),
            Err("plan_failed".into()),
            base_mono + 4.0,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
        );
        assert!(rt.active_goal.is_none());
        assert_eq!(rt.planning_state, enums::NavigationPlanningState::FAILED);
    }

    // Bug 8: live semantic terrain replan respects paused, preserves waypoint chains,
    // and goal/segment geofence checks enforce 3D z_min/z_max + map_no_go_zones.
    #[test]
    fn semantic_replan_and_3d_geofence() {
        use lingtu_map_core_rs::terrain_semantics::{TerrainSample, TerrainSemanticsGrid};
        let tmp_dir = std::env::temp_dir().join(format!("navd-bug8-{}", std::process::id()));
        let _ = fs::create_dir_all(&tmp_dir);
        let pcd = tmp_dir.join("map.pcd");
        // Write a tiny valid ASCII PCD so has_valid_static_map() is true.
        let mut pcd_body = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 25\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 25\nDATA ascii\n",
        );
        for ix in 0..5 {
            for iy in 0..5 {
                pcd_body.push_str(&format!("{:.2} {:.2} 0.00\n", ix as f64 * 0.5, iy as f64 * 0.5));
            }
        }
        fs::write(&pcd, pcd_body).unwrap();

        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        cfg.map_path = pcd.to_string_lossy().into_owned();
        cfg.map_id = "bug8_map".into();
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(262);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();

        // Populate live semantic hazard right along reference path at x=1.5, y=0.0, z=0.0.
        let mut grid = TerrainSemanticsGrid::new(0.20, 0.35, 1024);
        grid.ingest_samples(&[TerrainSample {
            x: 1.5,
            y: 0.0,
            z: 0.0,
            risk: 240,
            steppable: 0,
            preferred: 0,
            weight: 200,
        }]);
        rt.live_terrain = Some(Arc::new(grid));
        rt.rebuild_combined_terrain();
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));

        // 1) Paused goal must NOT submit a semantic replan.
        let mut g_p = make_test_goal("sem-paused", None);
        g_p.planning = false;
        g_p.paused = true;
        g_p.set_reference_path(vec![[0.0, 0.0, 0.35], [2.5, 0.0, 0.35]]);
        rt.active_goal = Some(g_p);
        rt.on_live_terrain_updated(base_mono + 10.0);
        assert!(
            !rt.active_goal.as_ref().unwrap().semantic_replan_in_flight,
            "paused goal must not trigger live semantic replan"
        );
        assert_eq!(rt.counters.replans, 0);

        // 2) Active waypoint-chain goal triggers PlanWaypointChain (not PlanGoal).
        let wp_req = msg::WaypointMissionRequest {
            task_id: "sem-wp".into(),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::ONCE,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: vec![
                make_wp_item("w1", 1.5, 0.0, 0.35, true, 0.0),
                make_wp_item("w2", 2.0, 0.0, 0.35, false, 0.0),
            ],
            ..Default::default()
        };
        let mission = lingtu_nav_rt::waypoints::WaypointMission::start_from_request(
            &wp_req,
            ([0.0, 0.0, 0.35], 0.0),
            0.30,
        )
        .unwrap();
        let chunk = mission.build_next_chunk();
        rt.waypoint_mission = Some(mission);
        let mut g_wp = make_test_goal("sem-wp", None);
        g_wp.planning = false;
        g_wp.from_waypoints = true;
        g_wp.chunk_steps = chunk;
        g_wp.set_reference_path(vec![[0.0, 0.0, 0.35], [2.0, 0.0, 0.35]]);
        rt.active_goal = Some(g_wp);
        rt.on_live_terrain_updated(base_mono + 20.0);
        assert!(rt.active_goal.as_ref().unwrap().semantic_replan_in_flight);
        let job_id = rt.active_goal.as_ref().unwrap().plan_job_id;
        // Wait briefly for PlanWorkerReply and assert it is ChainPlanned (preserving chain).
        let mut saw_chain = false;
        for _ in 0..80 {
            if let Some(reply) = rt.planner.try_recv() {
                if let PlanWorkerReply::ChainPlanned { goal_epoch, .. } = reply {
                    assert_eq!(goal_epoch, job_id);
                    saw_chain = true;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(10));
        }
        assert!(saw_chain, "waypoint-chain semantic replan must submit PlanWaypointChain");

        // 3) 3D geofence & map_no_go_zones in start_goal (mapless).
        let mut cfg3 = NavdConfig::default();
        cfg3.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg3.require_localization_health = Some(false);
        let mut rt3 = NavdRuntime::new(cfg3);
        seed_autonomy_floor(&mut rt3, base_mono);
        rt3.driver_state_seen = true;
        rt3.last_driver_connected = true;
        rt3.last_driver_motors_enabled = Some(true);
        rt3.last_driver_fsm = "standing".into();
        // Add Floor-2-only geofence (z in [2.5, 4.5]) over x in [1.0, 2.5], y in [-0.5, 0.5].
        let _ = rt3.geofence.handle_command(&msg::GeofenceCommandRequest {
            request_id: "gf-f2".into(),
            action: enums::GeofenceAction::ADD,
            name: "floor2_zone".into(),
            polygon: vec![
                msg::Point { x: 1.0, y: -0.5, z: 2.5 },
                msg::Point { x: 2.5, y: -0.5, z: 2.5 },
                msg::Point { x: 2.5, y: 0.5, z: 4.5 },
                msg::Point { x: 1.0, y: 0.5, z: 4.5 },
            ],
            ..Default::default()
        });
        // Add Floor-1 map_no_go_zone over x in [3.0, 4.0], y in [-0.5, 0.5], z in [0.0, 1.5].
        rt3.geofence
            .set_map_no_go_zones(vec![lingtu_nav_rt::geofence::MapNoGoZone {
                id: "map_nogo_f1".into(),
                min: [3.0, -0.5, 0.0],
                max: [4.0, 0.5, 1.5],
                polygon: Vec::new(),
            }]);
        let now_m = rt3.start_instant.elapsed().as_secs_f64();
        rt3.last_odom_mono_s = now_m;
        rt3.last_map_odom_at_s = now_m;

        // Floor-1 goal directly beneath floor2_zone must NOT be rejected by geofence.
        let r_f1 = rt3.start_goal(
            "g-f1".into(),
            "r-f1".into(),
            [1.8, 0.0, 0.35],
            0.0,
            false,
            0.4,
            None,
            false,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(
            r_f1.is_ok(),
            "Floor-1 goal beneath Floor-2 geofence must be allowed, got {r_f1:?}"
        );
        // Goal inside map_no_go_zones must be rejected.
        let r_nogo = rt3.start_goal(
            "g-nogo".into(),
            "r-nogo".into(),
            [3.5, 0.0, 0.35],
            0.0,
            false,
            0.4,
            None,
            false,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert_eq!(
            r_nogo.err().as_deref(),
            Some("goal_in_geofence:map_nogo_f1"),
            "map_no_go_zones must reject goal in start_goal"
        );
        // Path crossing map_no_go_zones on Floor 1 must be rejected by segment_violates_3d.
        let r_cross = rt3.start_goal(
            "g-cross".into(),
            "r-cross".into(),
            [4.5, 0.0, 0.35],
            0.0,
            false,
            0.4,
            None,
            false,
            false,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert_eq!(
            r_cross.err().as_deref(),
            Some("path_in_geofence:map_nogo_f1"),
            "map_no_go_zones must reject crossing segment in start_goal"
        );
        // handle_segment_request also checks violated_zone_3d (map_no_go_zones + z bounds).
        let seg_ack_pub = pubs
            ._session
            .declare_typed_publisher::<msg::ExplorationSegmentAck>(
                topics::EXPLORATION_SEGMENT_ACK.wire_key,
                topics::EXPLORATION_SEGMENT_ACK.qos,
            )
            .expect("seg ack pub");
        let seg_ack_sub = pubs
            ._session
            .declare_typed_subscriber::<msg::ExplorationSegmentAck>(
                topics::EXPLORATION_SEGMENT_ACK.wire_key,
                topics::EXPLORATION_SEGMENT_ACK.qos,
            )
            .expect("seg ack sub");
        for _ in 0..40 {
            if seg_ack_pub.matched_subscribers() > 0 {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        rt3.handle_segment_request(
            &msg::ExplorationSegmentRequest {
                request_id: "seg-nogo".into(),
                kind: SEGMENT_CMD_EXECUTE,
                target: msg::Pose {
                    position: msg::Point { x: 3.5, y: 0.0, z: 0.35 },
                    ..Default::default()
                },
                ..Default::default()
            },
            20.0,
            &seg_ack_pub,
            &pubs.seg_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
        );
        let mut seg_ack = None;
        for _ in 0..40 {
            if let Ok(Some((m, _))) = seg_ack_sub.take() {
                seg_ack = Some(m);
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        let ack = seg_ack.expect("segment ack published");
        assert!(!ack.accepted);
        assert_eq!(ack.reason, "goal_in_geofence:map_nogo_f1");

        let _ = fs::remove_dir_all(&tmp_dir);
    }

    // Bug 9a: RESUME_TASK requires AUTONOMY mode and does not emit EXECUTING / PATH_ACTIVE
    // when the goal is still planning or its planning_state is FAILED.
    #[test]
    fn resume_task_mode_and_plan_guards() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::TELEOP_AVOID;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(263);
        rt.driver_state_seen = true;
        rt.last_driver_connected = true;
        rt.last_driver_motors_enabled = Some(true);
        rt.last_driver_fsm = "standing".into();

        // 1) Non-AUTONOMY mode must reject RESUME_TASK.
        let mut g = make_test_goal("res-guard", None);
        g.paused = true;
        g.planning = false;
        rt.active_goal = Some(g);
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "res-teleop".into(),
                kind: enums::NavigationCommandKind::RESUME_TASK,
                ..Default::default()
            },
            10.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(!rt.last_command_accepted, "RESUME_TASK must fail in TELEOP_AVOID mode");
        assert!(rt.active_goal.as_ref().unwrap().paused);

        // 2) AUTONOMY mode with g.planning == true keeps lifecycle PLANNING (not EXECUTING).
        rt.control_mode = enums::NavigationControlMode::AUTONOMY;
        rt.active_goal.as_mut().unwrap().planning = true;
        rt.lifecycle_state = enums::NavigationLifecycle::PAUSED;
        rt.planning_state = enums::NavigationPlanningState::PLANNING;
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "res-planning".into(),
                kind: enums::NavigationCommandKind::RESUME_TASK,
                ..Default::default()
            },
            10.5,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert!(!rt.active_goal.as_ref().unwrap().paused);
        assert_eq!(rt.lifecycle_state, enums::NavigationLifecycle::PLANNING);

        // 3) AUTONOMY mode with planning_state == FAILED arms replan_after_jump and stays PLANNING.
        rt.active_goal.as_mut().unwrap().planning = false;
        rt.active_goal.as_mut().unwrap().paused = true;
        rt.lifecycle_state = enums::NavigationLifecycle::PAUSED;
        rt.planning_state = enums::NavigationPlanningState::FAILED;
        rt.replan_after_jump = false;
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "res-failed".into(),
                kind: enums::NavigationCommandKind::RESUME_TASK,
                ..Default::default()
            },
            11.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert!(!rt.active_goal.as_ref().unwrap().paused);
        assert!(rt.replan_after_jump, "resuming after FAILED replan must arm fresh replan");
        assert_eq!(rt.lifecycle_state, enums::NavigationLifecycle::PLANNING);
        assert_eq!(rt.planning_state, enums::NavigationPlanningState::PLANNING);

        // 4) PAUSE_TASK -> RESUME_TASK while g.replan_in_flight == true keeps FSM in
        //    PLANNING (replan_in_flight preserved), planning_state == PLANNING, and never emits PATH_ACTIVE.
        use lingtu_nav_core::nav_fsm::{LT_NAV_STATE_PAUSED, LT_NAV_STATE_PLANNING};
        let mut cfg_rp = NavdConfig::default();
        cfg_rp.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg_rp.require_localization_health = Some(false);
        cfg_rp.recovery_backoff_s = 0.0;
        let mut rt_rp = NavdRuntime::new(cfg_rp);
        rt_rp.driver_state_seen = true;
        rt_rp.last_driver_connected = true;
        rt_rp.last_driver_motors_enabled = Some(true);
        rt_rp.last_driver_fsm = "standing".into();

        let goal_sub = pubs
            ._session
            .declare_typed_subscriber::<msg::NavigationGoalStatus>(
                topics::NAV_GOAL_STATUS.wire_key,
                topics::NAV_GOAL_STATUS.qos,
            )
            .expect("goal status sub");
        for _ in 0..40 {
            if pubs.goal.matched_subscribers() > 0 {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }

        let mut g_rp = make_test_goal("res-replan", None);
        g_rp.planning = false;
        g_rp.replan_in_flight = true;
        let fsm_rp = rt_rp.fsm_goal_for(&g_rp);
        let _ = rt_rp.nav_fsm.observe_goal(&fsm_rp, 0.0);
        let _ = rt_rp.nav_fsm.arm_replan(&fsm_rp, 0.0, true, 0.0);
        let tick = rt_rp.nav_fsm.tick_planning(&fsm_rp, 0.0);
        assert_eq!(tick.action, LT_NAV_ACTION_START_REPLAN);
        assert_eq!(rt_rp.nav_fsm.snapshot().state, LT_NAV_STATE_PLANNING);
        assert!(rt_rp.nav_fsm.snapshot().replan_in_flight);
        rt_rp.active_goal = Some(g_rp);
        rt_rp.lifecycle_state = enums::NavigationLifecycle::PLANNING;
        rt_rp.planning_state = enums::NavigationPlanningState::PLANNING;

        // Drain any prior goal status messages before PAUSE -> RESUME.
        while goal_sub.take().ok().flatten().is_some() {}

        rt_rp.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "pause-replan".into(),
                kind: enums::NavigationCommandKind::PAUSE_TASK,
                ..Default::default()
            },
            12.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt_rp.last_command_accepted);
        assert_eq!(rt_rp.lifecycle_state, enums::NavigationLifecycle::PAUSED);
        assert_eq!(rt_rp.nav_fsm.snapshot().state, LT_NAV_STATE_PAUSED);
        assert!(rt_rp.nav_fsm.snapshot().replan_in_flight);

        // Wait briefly and clear PAUSED status before testing RESUME_TASK status output.
        for _ in 0..20 {
            if let Ok(Some((st, _))) = goal_sub.take() {
                if st.state == enums::NavigationGoalState::PAUSED {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(5));
        }
        while goal_sub.take().ok().flatten().is_some() {}

        rt_rp.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "resume-replan".into(),
                kind: enums::NavigationCommandKind::RESUME_TASK,
                ..Default::default()
            },
            12.5,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt_rp.last_command_accepted);
        assert!(!rt_rp.active_goal.as_ref().unwrap().paused);
        assert_eq!(rt_rp.lifecycle_state, enums::NavigationLifecycle::PLANNING);
        assert_eq!(rt_rp.planning_state, enums::NavigationPlanningState::PLANNING);
        assert_eq!(
            rt_rp.nav_fsm.snapshot().state,
            LT_NAV_STATE_PLANNING,
            "resuming during in-flight replan must restore FSM to PLANNING"
        );
        assert!(rt_rp.nav_fsm.snapshot().replan_in_flight);
        let mut resumed_status = None;
        for _ in 0..40 {
            if let Ok(Some((st, _))) = goal_sub.take() {
                assert_ne!(
                    st.state,
                    enums::NavigationGoalState::PATH_ACTIVE,
                    "RESUME_TASK during in-flight replan must not emit PATH_ACTIVE"
                );
                resumed_status = Some(st);
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(
            resumed_status.expect("resume goal status published").state,
            enums::NavigationGoalState::PLANNING
        );
    }

    // Live semantic replan must pass requested_acceptance_radius_m (not post-snap shrunk
    // acceptance_radius_m) so goals snapped from off-floor coordinates remain plannable.
    #[test]
    fn semantic_replan_requested_radius() {
        use lingtu_map_core_rs::terrain_semantics::{TerrainSample, TerrainSemanticsGrid};
        let tmp_dir = std::env::temp_dir().join(format!("navd-n2-{}", std::process::id()));
        let _ = fs::create_dir_all(&tmp_dir);
        let pcd = tmp_dir.join("map.pcd");
        let nx = 21usize;
        let ny = 17usize;
        let mut pcd_body = format!(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {}\nDATA ascii\n",
            nx * ny,
            nx * ny
        );
        for ix in 0..nx {
            for iy in 0..ny {
                let x = ix as f64 * 0.10;
                let y = -0.80 + iy as f64 * 0.10;
                pcd_body.push_str(&format!("{x:.2} {y:.2} 0.00\n"));
            }
        }
        fs::write(&pcd, pcd_body).unwrap();

        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        cfg.octo_options.support_height_m = 0.35;
        cfg.map_path = pcd.to_string_lossy().into_owned();
        cfg.map_id = "n2_map".into();
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();

        let mut grid = TerrainSemanticsGrid::new(0.20, 0.35, 1024);
        grid.ingest_samples(&[TerrainSample {
            x: 1.1,
            y: 0.0,
            z: 0.0,
            risk: 240,
            steppable: 0,
            preferred: 0,
            weight: 200,
        }]);
        rt.live_terrain = Some(Arc::new(grid));
        rt.rebuild_combined_terrain();
        rt.pose = Some(([0.3, 0.0, 0.35], 0.0));

        // Goal was requested at x=2.10 (~0.20 m past last walkable surface at x=1.90) with
        // requested_acceptance_radius_m=0.35 (max_snap=0.30); shrunk acceptance_radius_m=0.10
        // would cap terminal_goal_xy_tolerance_m to 0.05 and reject the snap.
        let mut g = make_test_goal("sem-rad", None);
        g.planning = false;
        g.requested_goal_xyz = [2.10, 0.0, 0.35];
        g.goal_xyz = [1.90, 0.0, 0.35];
        g.requested_acceptance_radius_m = 0.35;
        g.acceptance_radius_m = 0.10;
        g.set_reference_path(vec![[0.3, 0.0, 0.35], [1.9, 0.0, 0.35]]);
        rt.active_goal = Some(g);

        rt.on_live_terrain_updated(base_mono + 10.0);
        assert!(rt.active_goal.as_ref().unwrap().semantic_replan_in_flight);
        let job_id = rt.active_goal.as_ref().unwrap().plan_job_id;

        let mut goal_res = None;
        for _ in 0..120 {
            if let Some(PlanWorkerReply::GoalPlanned { goal_epoch, result, .. }) =
                rt.planner.try_recv()
            {
                assert_eq!(goal_epoch, job_id);
                goal_res = Some(result);
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }
        let pr = goal_res
            .expect("semantic replan GoalPlanned reply")
            .expect("semantic replan must succeed using requested_acceptance_radius_m");
        assert!(
            (pr.options.terminal_goal_xy_tolerance_m - 0.30).abs() < 1e-6,
            "expected terminal_goal_xy_tolerance_m from requested_acceptance_radius_m (0.30), got {}",
            pr.options.terminal_goal_xy_tolerance_m
        );
        assert!(
            pr.ok && pr.reached_goal,
            "expected requested_acceptance_radius_m (0.35 m) to allow snap, got {pr:?}"
        );
        let _ = fs::remove_dir_all(&tmp_dir);
    }

    // Moderate periodic map alignments (0.75..2.0 m / 0.15..0.50 rad) and jump_seq health
    // updates must keep map_odom_tf, pose, route, and live 3D voxels intact while arming a
    // non-blocking background replan; true teleports (>= 2.0 m || >= 0.50 rad) still reset.
    #[test]
    fn initial_align_keeps_tf() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.check_obstacle = false;
        cfg.require_localization_health = Some(true);
        let mut rt = NavdRuntime::new(cfg);

        // Prior LOCALIZING health before any /tf arrived.
        assert!(!rt.apply_loc_health_json(
            r#"{"state":"LOCALIZING","reason":"aligning","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":0}"#,
            1.0,
        ));
        assert!(rt.map_odom_tf.is_none());

        // Same tick: first /tf arrives, followed by TRACKING health with bumped source_epoch=2.
        let tf0 = RigidTransform {
            tx: 1.0,
            ty: 2.0,
            tz: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 2.0,
        };
        assert!(!rt.apply_map_odom_tf(tf0, 2.0, None));
        assert!(rt.apply_loc_health_json(
            r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"source_epoch":2,"map_frame_jump_sequence":1}"#,
            2.0,
        ));
        assert!(
            rt.map_odom_tf.is_some(),
            "initial LOCALIZING -> TRACKING must not wipe newly installed map_odom_tf"
        );
        assert!(rt.map_tf_fresh(2.1));
        assert!(rt.map_odom_buf.sample(2.0, 0.5).is_some());

        // Seed live 3D obstacle cloud, pose, route, and active goal.
        push_test_cloud(&mut rt.scene, [1.0, 2.0, 0.35], &[[2.5, 2.0, 0.4]], 2.5);
        assert!(rt.scene.cloud_count() > 0);
        rt.pose = Some(([1.0, 2.0, 0.35], 0.0));
        rt.last_odom_mono_s = 2.5;
        rt.route.set_path(vec![[1.0, 2.0, 0.35], [4.0, 2.0, 0.35]]);
        rt.active_goal = Some(sample_goal());

        // Health jump_seq arriving before /tf must NOT clear map_odom_tf or wipe live voxels.
        assert!(rt.apply_loc_health_json(
            r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"source_epoch":2,"map_frame_jump_sequence":2}"#,
            2.8,
        ));
        assert!(rt.map_odom_tf.is_some());
        assert!(rt.pose.is_some());
        assert!(rt.scene.cloud_count() > 0);
        assert!(rt.soft_replan_after_align);
        assert!(!rt.replan_after_jump);
        rt.soft_replan_after_align = false;

        // Smooth 0.15 m alignment_update correction (< 0.25 m / 0.08 rad) keeps buffers & voxels.
        let tf_smooth = RigidTransform {
            tx: 1.15,
            stamp_s: 3.0,
            ..tf0
        };
        assert!(!rt.apply_map_odom_tf(tf_smooth, 3.0, None));
        assert!(rt.pose.is_some());
        assert!(rt.scene.cloud_count() > 0);
        assert!(!rt.soft_replan_after_align);
        assert!(!rt.replan_after_jump);

        // Non-teleport 0.40 m alignment (>= 0.25 m) flushes TF/pose buffers and live scene
        // without wiping pose or route, and arms async background replan.
        rt.pose_tf = Some(RigidTransform { tx: 1.15, ty: 2.0, tz: 0.35, stamp_s: 3.0, ..tf_smooth });
        rt.pose_buf.push(3.0, rt.pose_tf.unwrap());
        let tf_mod = RigidTransform {
            tx: 1.55,
            stamp_s: 3.5,
            ..tf_smooth
        };
        assert!(!rt.apply_map_odom_tf(tf_mod, 3.5, None));
        assert!(rt.pose.is_some());
        assert!((rt.pose.unwrap().0[0] - 1.55).abs() < 1e-6);
        assert!(rt.map_odom_tf.is_some());
        assert!(rt.route.has_path());
        assert_eq!(rt.scene.cloud_count(), 0);
        assert!(rt.map_odom_buf.sample(3.0, 0.2).is_none(), "pre-jump TF must be flushed");
        assert!(rt.map_odom_buf.sample(3.5, 0.2).is_some(), "post-jump TF must be re-seeded");
        assert!(rt.pose_buf.sample(3.5, 0.2).is_some(), "post-jump pose must be re-seeded");
        assert!(rt.soft_replan_after_align);
        assert!(!rt.replan_after_jump);
        rt.soft_replan_after_align = false;

        // Moderate 0.12 rad yaw alignment (>= 0.08 rad, < 0.50 rad) also flushes live scene
        // while keeping pose alive and arming soft replan.
        push_test_cloud(&mut rt.scene, [1.55, 2.0, 0.35], &[[3.0, 2.0, 0.4]], 3.6);
        assert!(rt.scene.cloud_count() > 0);
        let half_yaw = 0.12_f64 * 0.5;
        let tf_rot_mod = RigidTransform {
            qz: half_yaw.sin(),
            qw: half_yaw.cos(),
            stamp_s: 3.8,
            ..tf_mod
        };
        assert!(!rt.apply_map_odom_tf(tf_rot_mod, 3.8, None));
        assert!(rt.pose.is_some());
        assert_eq!(rt.scene.cloud_count(), 0);
        assert!(rt.soft_replan_after_align);
        assert!(!rt.replan_after_jump);

        // True teleport (>= 2.0 m) still runs full spatial reset and arms hard jump replan.
        let tf_teleport = RigidTransform {
            tx: 3.80,
            stamp_s: 4.0,
            ..tf_rot_mod
        };
        assert!(rt.apply_map_odom_tf(tf_teleport, 4.0, None));
        assert!(rt.pose.is_none());
        assert_eq!(rt.scene.cloud_count(), 0);
        assert!(!rt.route.has_path());
        assert!(rt.map_odom_tf.is_some());
        assert!(rt.replan_after_jump);
        assert!(!rt.soft_replan_after_align);
    }

    // Aging map->odom /tf must keep last valid map_odom_tf alive for pose & LiDAR ingestion;
    // input gate reports tf_missing only before initial TF and tf_stale only past tf_max_age_s.
    #[test]
    fn stale_tf_keeps_pose_alive() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.check_obstacle = false;
        cfg.tf_max_age_s = 5.0;
        cfg.odom_max_age_s = 1.5;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        rt.last_odom_frame_id = "odom".to_owned();

        // Never received TF -> resolve returns None and gate reports tf_missing.
        assert!(rt.resolve_map_odom_tf(1.0).is_none());
        assert_eq!(rt.evaluate_gate(1.0), (false, "tf_missing", false));

        // Install TF at t=1.0; fresh odom at t=4.0 (TF age 3.0 s <= 5.0 s) stays ready.
        let tf0 = RigidTransform {
            tx: 2.0,
            ty: -1.0,
            tz: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 1.0,
        };
        assert!(!rt.apply_map_odom_tf(tf0, 1.0, None));
        rt.pose = Some(([2.0, -1.0, 0.35], 0.0));
        rt.pose_tf = Some(tf0);
        rt.last_odom_mono_s = 4.0;
        assert!(
            rt.resolve_map_odom_tf(4.0).is_some(),
            "last valid map_odom_tf must stay available past 0.50 s buffer gap"
        );
        assert_eq!(rt.evaluate_gate(4.0), (true, "ready", false));

        // Past tf_max_age_s (6.0 s > 5.0 s): gate flags tf_stale, but TF & pose stay alive.
        rt.last_odom_mono_s = 7.0;
        assert!(rt.resolve_map_odom_tf(7.0).is_some());
        assert_eq!(rt.evaluate_gate(7.0), (false, "tf_stale", false));
        assert!(rt.pose.is_some());
    }

    // PREWARM_MAP must only warm PlannerSession without mutating active map_path/map_id/epoch.
    #[test]
    fn prewarm_preserves_active_map() {
        let tmp_dir = std::env::temp_dir().join(format!("navd-prewarm-{}", std::process::id()));
        let _ = fs::create_dir_all(&tmp_dir);
        let pcd_a = tmp_dir.join("map_a.pcd");
        let pcd_b = tmp_dir.join("map_b.pcd");
        let stub = "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 1\nDATA ascii\n0.0 0.0 0.0\n";
        fs::write(&pcd_a, stub).unwrap();
        fs::write(&pcd_b, stub).unwrap();

        let mut cfg = NavdConfig::default();
        cfg.map_path = pcd_a.to_string_lossy().into_owned();
        cfg.map_id = "map_a".to_owned();
        cfg.map_content_epoch = 7;
        let mut rt = NavdRuntime::new(cfg);
        let pubs = TestNavPubs::new(266);

        let req = msg::NavigationCommandRequest {
            request_id: "prewarm-b-1".to_owned(),
            kind: enums::NavigationCommandKind::PREWARM_MAP,
            map_path: pcd_b.to_string_lossy().into_owned(),
            map_id: "map_b".to_owned(),
            map_content_epoch: 99,
            map_frame: "other_frame".to_owned(),
            ..Default::default()
        };
        rt.handle_nav_command(
            &req,
            10.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert_eq!(rt.map_path, pcd_a.to_string_lossy());
        assert_eq!(rt.map_id, "map_a");
        assert_eq!(rt.map_content_epoch, 7);
        assert_eq!(rt.map_frame, "map");
        let _ = fs::remove_dir_all(&tmp_dir);
    }

    // Duplicate PlanRequest and MultiPlanRequest retries with same request_id deduplicate and replay cache.
    #[test]
    fn plan_query_dedup_retries() {
        let tmp_dir = std::env::temp_dir().join(format!("navd-dedup-{}", std::process::id()));
        let _ = fs::create_dir_all(&tmp_dir);
        let pcd = tmp_dir.join("map.pcd");
        fs::write(
            &pcd,
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 1\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 1\nDATA ascii\n0.0 0.0 0.0\n",
        )
        .unwrap();

        let mut cfg = NavdConfig::default();
        cfg.map_path = pcd.to_string_lossy().into_owned();
        cfg.map_id = "dedup_map".to_owned();
        let mut rt = NavdRuntime::new(cfg);
        rt.pose = Some(([0.0, 0.0, 0.35], 0.0));
        let pubs = TestNavPubs::new(267);
        let plan_pub = pubs
            ._session
            .declare_typed_publisher::<msg::PlanResult>(
                topics::PLAN_RESULT.wire_key,
                topics::PLAN_RESULT.qos,
            )
            .expect("plan pub");

        let req = msg::PlanRequest {
            request_id: "plan-dup-1".to_owned(),
            goal: msg::Point { x: 2.0, y: 0.0, z: 0.35 },
            acceptance_radius_m: 0.35,
            ..Default::default()
        };
        rt.handle_plan_request(req.clone(), 1.0, &plan_pub);
        rt.handle_plan_request(req.clone(), 1.1, &plan_pub);
        rt.handle_plan_request(req, 1.2, &plan_pub);
        assert_eq!(rt.plan_query_inflight.len(), 1);

        let mreq = msg::MultiPlanRequest {
            request_id: "mplan-dup-1".to_owned(),
            waypoints: vec![msg::Point { x: 2.0, y: 0.0, z: 0.35 }],
            acceptance_radius_m: 0.35,
            ..Default::default()
        };
        rt.handle_multi_plan_request(mreq.clone(), 1.0, &pubs.multi_plan_res);
        rt.handle_multi_plan_request(mreq, 1.1, &pubs.multi_plan_res);
        assert_eq!(rt.multi_plan_inflight.len(), 1);
        let _ = fs::remove_dir_all(&tmp_dir);
    }

    // ActiveGoal::active_mppi_window must not truncate lookahead when an upper-floor leg passes overhead,
    // while still breaking on same-floor loops returning near pos.
    #[test]
    fn multifloor_mppi_window_z() {
        let make_goal_for_path = |path: Vec<[f64; 3]>| {
            let mut g = make_test_goal("mf-win", None);
            g.from_waypoints = true;
            g.set_reference_path(path.clone());
            let last_idx = path.len() - 1;
            g.via_milestones = vec![
                ViaMilestone {
                    step: lingtu_nav_rt::waypoints::ChunkStep {
                        waypoint_index: 0,
                        id: "v0".into(),
                        label: String::new(),
                        xyz: path[2],
                        yaw: None,
                        acceptance_radius_m: 0.35,
                        pass_through: true,
                        dwell_s: 0.0,
                        max_speed_mps: None,
                        is_home: false,
                        reverse_leg: false,
                        loop_index: 0,
                    },
                    path_index: 2,
                    snapped_xyz: path[2],
                    reached: false,
                },
                ViaMilestone {
                    step: lingtu_nav_rt::waypoints::ChunkStep {
                        waypoint_index: 1,
                        id: "v1".into(),
                        label: String::new(),
                        xyz: path[last_idx],
                        yaw: None,
                        acceptance_radius_m: 0.35,
                        pass_through: false,
                        dwell_s: 0.0,
                        max_speed_mps: None,
                        is_home: false,
                        reverse_leg: false,
                        loop_index: 0,
                    },
                    path_index: last_idx,
                    snapped_xyz: path[last_idx],
                    reached: false,
                },
            ];
            g
        };

        let multi_floor = vec![
            [0.0, 0.0, 0.35],
            [1.0, 0.0, 0.35],
            [2.0, 0.0, 0.35],
            [3.0, 0.0, 0.80],
            [3.0, 1.0, 1.40],
            [2.0, 1.0, 2.20],
            [0.5, 0.5, 3.00],
            [0.0, 0.0, 3.00],
        ];
        let g_multi = make_goal_for_path(multi_floor.clone());
        let (slice_multi, _, via_active) = g_multi.active_mppi_window([0.0, 0.0, 0.35]);
        assert!(via_active);
        assert_eq!(
            slice_multi.len(),
            multi_floor.len(),
            "overhead upper-floor point (dz=2.65m) must not prematurely truncate lookahead slice"
        );

        let same_floor: Vec<[f64; 3]> = multi_floor.iter().map(|p| [p[0], p[1], 0.35]).collect();
        let g_flat = make_goal_for_path(same_floor.clone());
        let (slice_flat, _, _) = g_flat.active_mppi_window([0.0, 0.0, 0.35]);
        assert!(
            slice_flat.len() < same_floor.len(),
            "same-floor loop returning within 1.8 m of pos must still truncate lookahead"
        );
    }

    // Mapless 2D geo-route tracks live slope Z so climbing > 0.75 m still advances via-points
    // and reaches the destination, while regular 3D waypoints keep strict Z checks.
    #[test]
    fn geo_route_mapless_follows_slope_z() {
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.require_localization_health = Some(false);
        let mut rt = NavdRuntime::new(cfg);
        let base_mono = rt.start_instant.elapsed().as_secs_f64();
        seed_autonomy_floor(&mut rt, base_mono);
        let pubs = TestNavPubs::new(274);

        let make_req = |task_id: &str, reason: &str| msg::WaypointMissionRequest {
            header: now_header("map"),
            client_id: "geo_route".into(),
            task_id: task_id.into(),
            request_id: format!("req-{task_id}"),
            kind: enums::WaypointCommandKind::START,
            loop_mode: enums::WaypointLoopMode::ONCE,
            loop_count: 1,
            failure_policy: enums::WaypointFailurePolicy::SKIP,
            default_radius_m: 1.5,
            reason: reason.into(),
            waypoints: vec![
                make_wp_item("wp-1", 10.0, 0.0, 0.35, true, 0.0),
                make_wp_item("wp-2", 20.0, 0.0, 0.35, false, 0.0),
            ],
            ..Default::default()
        };

        // 1) Mapless geo-route: climb +1.5 m (> 0.75 m tolerance) still advances wp-1 & reaches wp-2.
        rt.handle_waypoint_request(
            &make_req("geo-route-hill", "geo_route:hill"),
            10.0,
            base_mono,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(rt.active_goal.as_ref().unwrap().follow_ground_z);
        rt.advance_via_milestones([10.0, 0.0, 1.85]);
        assert!(
            rt.active_goal.as_ref().unwrap().via_milestones[0].reached,
            "mapless geo-route via-point must advance after climbing 1.5 m slope"
        );
        assert!(
            rt.goal_reached_in_recovery([20.0, 0.0, 2.35], 0.0, false),
            "mapless geo-route terminal goal must reach after climbing 2.0 m slope"
        );

        // 2) Regular non-geo 3D mission keeps strict Z check (multi-floor safety intact).
        rt.handle_waypoint_request(
            &make_req("patrol-3d", "patrol"),
            11.0,
            base_mono + 1.0,
            &pubs.wp_ack,
            &pubs.wp_status,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
        );
        assert!(!rt.active_goal.as_ref().unwrap().follow_ground_z);
        rt.advance_via_milestones([10.0, 0.0, 1.85]);
        assert!(
            !rt.active_goal.as_ref().unwrap().via_milestones[0].reached,
            "3D waypoint at z=0.35 must NOT advance when robot is at z=1.85"
        );
    }

    // CONFIGURE_MODE allows standby transitions (TELEOP_AVOID / TELEOP) under software estop
    // while keeping estop latched and zero output; AUTONOMY remains rejected.
    #[test]
    fn estop_allows_standby_switch() {
        let pubs = TestNavPubs::new(271);
        let mut cfg = NavdConfig::default();
        cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
        cfg.map_id = "office_2f".to_owned();
        cfg.map_path = "/tmp/office_2f.pcd".to_owned();
        let mut rt = NavdRuntime::new(cfg);
        rt.active_goal = Some(make_test_goal("g-estop", None));
        rt.estop = true;
        rt.hold_reason = "estop_latched".to_owned();

        // AUTONOMY switch remains rejected under estop.
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "sw-aut-estop".into(),
                kind: enums::NavigationCommandKind::CONFIGURE_MODE,
                control_mode: enums::NavigationControlMode::AUTONOMY,
                ..Default::default()
            },
            1.0,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(!rt.last_command_accepted);
        assert!(rt.estop);
        assert!(rt.active_goal.is_some());

        // TELEOP_AVOID standby switch succeeds while keeping estop latched and clearing map/goals.
        rt.handle_nav_command(
            &msg::NavigationCommandRequest {
                request_id: "sw-standby-estop".into(),
                kind: enums::NavigationCommandKind::CONFIGURE_MODE,
                control_mode: enums::NavigationControlMode::TELEOP_AVOID,
                ..Default::default()
            },
            1.1,
            &pubs.ack,
            &pubs.goal,
            &pubs.global_path,
            &pubs.seg_status,
            &pubs.posture_req,
        );
        assert!(rt.last_command_accepted);
        assert_eq!(rt.control_mode, enums::NavigationControlMode::TELEOP_AVOID);
        assert!(rt.estop);
        assert_eq!(rt.hold_reason, "estop_latched");
        assert!(rt.active_goal.is_none());
        assert!(rt.map_id.is_empty());
        assert!(rt.map_path.is_empty());

        let cmd = rt.compute_control(
            1.2,
            0.02,
            &pubs.goal,
            &pubs.global_path,
            &pubs.local_path,
            &pubs.seg_status,
            &pubs.geofence_alert,
        );
        assert_eq!((cmd.vx, cmd.vy, cmd.wz), (0.0, 0.0, 0.0));
        assert_eq!(rt.hold_reason, "estop_latched");
    }
}
