//! Deterministic 100-scenario adversarial closed-loop invariant fuzz gate.
//!
//! Exercises the full Rust navigation stack (`LocalObstacleMap`, `LocalEsdf3d`,
//! `Mppi3dController`, `BlockageGate`, `NavFsm`, `RotateRecovery`, `DynAStar`,
//! `CorridorDynamicFilter`, proactive static-corridor replan, and 50 Hz
//! `evaluate_final_safety_with_grid`) under realistic quadruped RL dynamics
//! (`vx_deadband = 0.08`, `vy_deadband = 0.16`, `vy_gain = 0.45`,
//! `wz_deadband = 0.35`, first-order lag `tau = 0.10 s`) and 10 Hz LiDAR
//! boundary speckle noise across 10 adversarial families (10 seeds each).

use std::f64::consts::PI;

use lingtu_nav_core::body::{LtNavBodyPart, LtNavVec3, LT_NAV_SHAPE_BOX};
use lingtu_nav_core::control::{
    evaluate_final_safety_with_grid, linear_speed, LtNavCmdSafetyConfig, LtNavFinalEvalInput,
    LtNavFinalSafetyParams, LtNavTwist,
};
use lingtu_nav_core::dyn_astar::{DynAStar, LT_SCAN_ASTAR_SUCCESS};
use lingtu_nav_core::esdf_3d::LocalEsdf3d;
use lingtu_nav_core::local_map::{LocalMapConfig, LocalObstacleMap};
use lingtu_nav_core::mppi_3d::{Mppi3dConfig, Mppi3dController, Mppi3dStepOutcome};
use lingtu_nav_core::nav_fsm::{
    GoalReplanIdentity, LtNavFsmConfig, MapIdentity, NavFsm, NavGoal, LT_NAV_ACTION_FAIL,
    LT_NAV_ACTION_START_RECOVERY, LT_NAV_ACTION_START_REPLAN, LT_NAV_STATE_CONTROLLING,
    LT_NAV_STATE_PLANNING, LT_NAV_STATE_RECOVERING, LT_TRIGGER_LOCAL_PLANNING_BLOCKED,
    LT_TRIGGER_RECOVERY_DONE, LT_TRIGGER_UNLOCATED_BLOCKED,
};
use lingtu_nav_core::nav_gates::{
    ActuatorModel, CorridorDynamicFilter, DEFAULT_CORRIDOR_AHEAD_M, DEFAULT_HALF_WIDTH_M,
};
use lingtu_nav_core::recovery::{
    recovery_reason_cstr, BlockageGate, LtNavBlockageGateInput, LtNavRecoveryConfig,
    RotateRecovery, LT_BLOCKAGE_ACTION_REPLAN_LOCATED, LT_BLOCKAGE_ACTION_REPLAN_STUCK,
    LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP, LT_LOCAL_PLAN_STATUS_BLOCKED,
    LT_LOCAL_PLAN_STATUS_READY, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE, LT_RECOVERY_STATUS_RUNNING,
};
use lingtu_nav_core::scan_grid::{
    normalize_angle, LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanBody, ScanGrid,
    ScanGridView,
};

type Box3 = ([f64; 3], [f64; 3]);

const CYL_RAD: f64 = 0.31;
const CYL_OFF: f64 = 0.17;
const CLR_BELOW: f64 = 0.06;
const CLR_ABOVE: f64 = 0.35;
const ROBOT_Z: f64 = 0.43;
const DT_S: f64 = 0.02;

// Realistic quadruped RL policy deadbands, lateral attenuation, and lag.
const RL_VX_DEADBAND: f64 = 0.08;
const RL_VY_DEADBAND: f64 = 0.16;
const RL_VY_GAIN: f64 = 0.45;
const RL_WZ_DEADBAND: f64 = 0.35;
const RL_TAU_S: f64 = 0.10;
const PHYS_RAD: f64 = 0.28;

// ============================================================================
// Pure-std SplitMix64 PRNG
// ============================================================================

#[derive(Clone, Copy)]
struct SplitMix64(u64);

impl SplitMix64 {
    fn new(seed: u64) -> Self {
        Self(seed)
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / ((1u64 << 53) as f64))
    }

    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }
}

// ============================================================================
// Proactive static-corridor replan gate (mirrors bin/navd.rs)
// ============================================================================

#[derive(Clone, Copy)]
struct ProactiveGate {
    last_probe_s: f64,
    block_since_s: Option<f64>,
    last_trigger_s: f64,
}

impl Default for ProactiveGate {
    fn default() -> Self {
        Self {
            last_probe_s: -10.0,
            block_since_s: None,
            last_trigger_s: -10.0,
        }
    }
}

impl ProactiveGate {
    const PROBE_PERIOD_S: f64 = 0.50;
    const COOLDOWN_S: f64 = 1.50;
    const SUSTAINED_S: f64 = 0.45;
    const SLOW_SPEED_MPS: f64 = 0.30;
    const MAX_BLOCK_CENTER_M: f64 = 2.60;
    const MAX_BLOCK_FRONT_M: f64 = 1.80;
    const MIN_GOAL_DIST_M: f64 = 1.20;

    fn clear_pending(&mut self) {
        self.block_since_s = None;
    }

    fn note_replan(&mut self, now_s: f64) {
        self.block_since_s = None;
        self.last_trigger_s = now_s;
        self.last_probe_s = now_s;
    }

    #[allow(clippy::too_many_arguments)]
    fn check(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        ref_flat: &[f64],
        d_goal_xy: f64,
        speed_mps: f64,
        local_blocked: bool,
        active_yaw_align: bool,
        now_s: f64,
        view: &ScanGridView<'_>,
    ) -> Option<([f64; 3], f64)> {
        if d_goal_xy <= Self::MIN_GOAL_DIST_M
            || (!local_blocked && (speed_mps >= Self::SLOW_SPEED_MPS || active_yaw_align))
            || now_s - self.last_trigger_s < Self::COOLDOWN_S
        {
            self.block_since_s = None;
            return None;
        }
        if now_s >= self.last_probe_s && now_s - self.last_probe_s < Self::PROBE_PERIOD_S {
            return None;
        }
        self.last_probe_s = now_s;

        let corridor_preds = CorridorDynamicFilter::count_blocking_view_flat(
            pos,
            yaw,
            ref_flat,
            view,
            DEFAULT_CORRIDOR_AHEAD_M,
            DEFAULT_HALF_WIDTH_M,
        );
        if corridor_preds > 0 {
            self.block_since_s = None;
            return None;
        }
        let Some((center, radius)) = view.blocked_reference_span(pos, ref_flat, 0.05) else {
            self.block_since_s = None;
            return None;
        };
        let center_dist = (center[0] - pos[0]).hypot(center[1] - pos[1]);
        let front_dist = (center_dist - radius).max(0.0);
        if center_dist > Self::MAX_BLOCK_CENTER_M && front_dist > Self::MAX_BLOCK_FRONT_M {
            self.block_since_s = None;
            return None;
        }
        let since = match self.block_since_s {
            Some(t) if now_s >= t => t,
            _ => {
                self.block_since_s = Some(now_s);
                now_s
            }
        };
        if now_s - since >= Self::SUSTAINED_S {
            self.note_replan(now_s);
            Some((center, radius))
        } else {
            None
        }
    }
}

// ============================================================================
// Analytic 3D LiDAR Raycaster + Collision Audit
// ============================================================================

#[inline]
fn ray_aabb_hit(origin: [f64; 3], dir: [f64; 3], bmin: [f64; 3], bmax: [f64; 3]) -> Option<f64> {
    let mut tmin = 0.0_f64;
    let mut tmax = 6.0_f64;
    for k in 0..3 {
        if dir[k].abs() < 1e-12 {
            if origin[k] < bmin[k] || origin[k] > bmax[k] {
                return None;
            }
        } else {
            let inv = 1.0 / dir[k];
            let mut t0 = (bmin[k] - origin[k]) * inv;
            let mut t1 = (bmax[k] - origin[k]) * inv;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
            }
            tmin = tmin.max(t0);
            tmax = tmax.min(t1);
            if tmax < tmin {
                return None;
            }
        }
    }
    if tmin > 0.20 {
        Some(tmin)
    } else {
        None
    }
}

/// Analytic 10 Hz multi-ring 3D LiDAR scan with true ray occlusion and boundary speckle.
fn synthetic_lidar_scan(
    sensor: [f64; 3],
    boxes: &[Box3],
    rng: &mut SplitMix64,
    speckle_m: f64,
    drop_prob: f64,
    out_xyzh: &mut Vec<f32>,
) {
    out_xyzh.clear();
    const AZ_STEPS: usize = 180;
    const Z_LEVELS: [f64; 4] = [0.22, 0.42, 0.62, 0.82];
    const MAX_RANGE: f64 = 5.5;

    for ia in 0..AZ_STEPS {
        let ang = (ia as f64) * (2.0 * PI / AZ_STEPS as f64) + rng.range(-0.008, 0.008);
        let (sa, ca) = ang.sin_cos();
        for &zt in &Z_LEVELS {
            let dz_raw = zt - sensor[2];
            // Normalize direction at reference horizontal range 2.0 m so beams hit walls cleanly.
            let len = (4.0 + dz_raw * dz_raw).sqrt();
            let dir = [2.0 * ca / len, 2.0 * sa / len, dz_raw / len];
            let mut best_t = MAX_RANGE;
            let mut hit = false;
            for &(bmin, bmax) in boxes {
                if let Some(t) = ray_aabb_hit(sensor, dir, bmin, bmax) {
                    if t < best_t {
                        best_t = t;
                        hit = true;
                    }
                }
            }
            if hit && rng.unit() >= drop_prob {
                let noisy_t = (best_t + rng.range(-speckle_m, speckle_m)).max(0.22);
                let wx = sensor[0] + dir[0] * noisy_t;
                let wy = sensor[1] + dir[1] * noisy_t;
                let wz = sensor[2] + dir[2] * noisy_t;
                out_xyzh.push(wx as f32);
                out_xyzh.push(wy as f32);
                out_xyzh.push(wz as f32);
                out_xyzh.push(wz.max(0.0) as f32);
            }
        }
    }

    // Coarse ground returns keep free rays grounded without bloating scan cost.
    let gx0 = (sensor[0] / 0.35).floor() as i32 - 8;
    let gy0 = (sensor[1] / 0.35).floor() as i32 - 8;
    for ix in gx0..=(gx0 + 16) {
        for iy in gy0..=(gy0 + 16) {
            let wx = ix as f64 * 0.35;
            let wy = iy as f64 * 0.35;
            if (wx - sensor[0]).hypot(wy - sensor[1]) <= 4.5 {
                out_xyzh.push(wx as f32);
                out_xyzh.push(wy as f32);
                out_xyzh.push(0.0);
                out_xyzh.push(0.0);
            }
        }
    }
}

fn twin_cyl_hits_boxes(pos: [f64; 3], yaw: f64, boxes: &[Box3], rad: f64) -> bool {
    let (sy, cy) = yaw.sin_cos();
    for sign in [-1.0_f64, 1.0_f64] {
        let cx = pos[0] + sign * CYL_OFF * cy;
        let cy_w = pos[1] + sign * CYL_OFF * sy;
        for &(bmin, bmax) in boxes {
            if pos[2] + CLR_ABOVE < bmin[2] || pos[2] - CLR_BELOW > bmax[2] {
                continue;
            }
            let nx = cx.clamp(bmin[0], bmax[0]);
            let ny = cy_w.clamp(bmin[1], bmax[1]);
            if (cx - nx).hypot(cy_w - ny) < rad {
                return true;
            }
        }
    }
    false
}

fn simplify_path(raw: &[[f64; 3]], step_m: f64) -> Vec<[f64; 3]> {
    if raw.len() <= 2 {
        return raw.to_vec();
    }
    let mut sm = raw.to_vec();
    for _ in 0..2 {
        let prev = sm.clone();
        for i in 1..(sm.len() - 1) {
            sm[i][0] = 0.25 * prev[i - 1][0] + 0.50 * prev[i][0] + 0.25 * prev[i + 1][0];
            sm[i][1] = 0.25 * prev[i - 1][1] + 0.50 * prev[i][1] + 0.25 * prev[i + 1][1];
            sm[i][2] = 0.25 * prev[i - 1][2] + 0.50 * prev[i][2] + 0.25 * prev[i + 1][2];
        }
    }
    let mut out = vec![sm[0]];
    for p in sm.iter().skip(1) {
        let last = *out.last().unwrap();
        if (p[0] - last[0]).hypot(p[1] - last[1]) >= step_m {
            out.push(*p);
        }
    }
    if let Some(&end) = sm.last() {
        let last = *out.last().unwrap();
        if (end[0] - last[0]).hypot(end[1] - last[1]) > 0.05 {
            out.push(end);
        }
    }
    out
}

fn flatten_route(path: &[[f64; 3]]) -> Vec<f64> {
    let mut flat = Vec::with_capacity(path.len() * 3);
    for p in path {
        flat.extend_from_slice(p);
    }
    flat
}

// ============================================================================
// Dynamic Actor & Closed-Loop Harness
// ============================================================================

#[derive(Clone, Copy)]
struct DynActor {
    pos: [f64; 2],
    vel: [f64; 2],
    radius: f64,
    min_z: f64,
    max_z: f64,
    active: bool,
}

impl DynActor {
    fn to_prediction(self, horizon_s: f64) -> LtScanPrediction {
        LtScanPrediction {
            start_x: self.pos[0],
            start_y: self.pos[1],
            end_x: self.pos[0] + self.vel[0] * horizon_s,
            end_y: self.pos[1] + self.vel[1] * horizon_s,
            radius: self.radius + CYL_RAD,
            min_z: self.min_z - CLR_ABOVE,
            max_z: self.max_z + CLR_BELOW,
        }
    }
}

#[derive(Clone, Copy)]
struct DelayedBarricade {
    box3: Box3,
    trigger_min_x: f64,
    trigger_max_y: f64,
}

#[derive(Clone, Copy)]
struct SlamJump {
    trigger_min_x: f64,
    dist_m: f64,
    yaw_rad: f64,
}

struct ScenarioCfg {
    start_pos: [f64; 3],
    start_yaw: f64,
    goal: [f64; 3],
    goal_yaw: Option<f64>,
    align_terminal_yaw: bool,
    acc_rad: f64,
    h_tol: f64,
    ref_path: Vec<[f64; 3]>,
    /// Prior architectural floorplan boxes known to global DynAStar.
    map_boxes: Vec<Box3>,
    /// All true physical static boxes seen by 10 Hz LiDAR (includes unmapped barricades).
    world_boxes: Vec<Box3>,
    /// Optional box indices subject to single-tick LiDAR erosion flicker (Family 5).
    flicker_box_idx: Option<usize>,
    /// Optional second unmapped barricade spawned mid-run (Family 7).
    delayed_barricade: Option<DelayedBarricade>,
    /// Optional sudden SLAM localization pose + yaw jump mid-dodge (Family 8).
    slam_jump: Option<SlamJump>,
    /// Optional asymmetric 3D robot body (Family 3).
    body_parts: Option<Vec<LtNavBodyPart>>,
    cyl_rad: f64,
    cyl_off: f64,
    /// Optional spin-drift vector [dx_per_rad, dy_per_rad] during pure terminal rotation.
    spin_drift_per_rad: [f64; 2],
    max_time_s: f64,
    max_speed: f64,
    enable_proactive_replan: bool,
}

#[derive(Debug, Default)]
struct SimReport {
    reached: bool,
    failed: bool,
    elapsed_s: f64,
    collisions: u32,
    wall_collisions: u32,
    actor_collisions: u32,
    min_actor_sep: f64,
    replans: u32,
    recoveries: u32,
    escalations: u32,
    barricades_spawned: u32,
    jumps_injected: u32,
    max_static_stall_s: f64,
    max_consec_deadband_ticks: u32,
    terminal_entries: u32,
    final_dist_xy: f64,
}

fn run_fuzz_scenario<F>(cfg: ScenarioCfg, seed: u64, actor_fn: F) -> SimReport
where
    F: Fn(f64) -> Vec<DynActor>,
{
    let mut rng = SplitMix64::new(seed);
    let cyl_rad = cfg.cyl_rad;
    let cyl_off = cfg.cyl_off;
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 160,
        size_y: 160,
        size_z: 48,
        max_ray_range_m: 5.5,
        min_range_m: 0.20,
        inflation_radius_m: cyl_rad,
        inflate_z_min_m: -CLR_ABOVE,
        inflate_z_max_m: CLR_BELOW,
        roll_slide_m: 0.15,
    };
    let mut local_map = LocalObstacleMap::new(lm_cfg).expect("valid LocalMapConfig");
    let bitmap_bytes = local_map.meta().bitmap_bytes;
    let mut inf_bits = vec![0u8; bitmap_bytes];
    let mut meas_bits = vec![0u8; bitmap_bytes];
    let mut esdf = LocalEsdf3d::default();
    let mut ctrl = Mppi3dController::new();
    let mppi_cfg = Mppi3dConfig {
        max_speed_mps: cfg.max_speed,
        min_speed_mps: 0.05,
        max_lateral_mps: 0.28,
        max_accel_mps2: 1.0,
        max_yaw_rate_rad_s: 1.05,
        max_yaw_accel_rad_s2: 2.8,
        acceptance_radius_m: cfg.acc_rad,
        height_tolerance_m: cfg.h_tol,
        actuator: ActuatorModel::quadruped_default(),
        ..Mppi3dConfig::default()
    };
    let mut gate = BlockageGate::default();
    let mut proactive = ProactiveGate::default();
    let mut fsm = NavFsm::new(LtNavFsmConfig {
        backoff_s: 0.25,
        progress_reset_m: 0.60,
        max_recoveries: 6,
        _pad: 0,
    })
    .expect("valid NavFsmConfig");
    let mut recovery = RotateRecovery::new(LtNavRecoveryConfig {
        rotate_speed: 0.72,
        rotate_angle: PI,
        timeout_s: 12.0,
        check_step: 0.22,
        translation_speed: 0.34,
        min_translation_speed: 0.22,
        min_rotate_speed: 0.42,
        escape_distance_m: 0.42,
        early_exit_angle_rad: 0.55,
        escape_timeout_s: 4.5,
    });
    recovery.set_goal_hint(Some(cfg.goal));

    let mut astar = DynAStar::new();
    astar.init_pool([90, 90, 12]);

    let nav_goal = NavGoal {
        task_id: "fuzz".to_string(),
        request_id: "req".to_string(),
        active_goal_epoch: 1,
        map_identity: MapIdentity {
            map_id: "fuzz_map".to_string(),
            content_epoch: 1,
            frame_id: "map".to_string(),
        },
    };
    let trig_id = GoalReplanIdentity {
        task_id: "fuzz".to_string(),
        request_id: "req".to_string(),
        map_identity: nav_goal.map_identity.clone(),
    };
    let _ = fsm.observe_goal(&nav_goal, 0.0);

    let mut pos = cfg.start_pos;
    let mut yaw = cfg.start_yaw;
    let mut vel = LtNavTwist::default();
    let mut ref_path = cfg.ref_path;
    let mut route_flat = flatten_route(&ref_path);
    let mut world_boxes = cfg.world_boxes;
    let mut barricade_spawned = false;
    let mut jump_injected = false;
    let mut scan_buf = Vec::with_capacity(8000);
    let mut scan_boxes_scratch = Vec::with_capacity(world_boxes.len() + 1);
    let mut grid: Option<ScanGrid> = None;

    // Warm up 3 initial scans before motion starts (matches real boot / MuJoCo bridge).
    for _ in 0..3 {
        let sensor = [pos[0], pos[1], pos[2] + 0.12];
        synthetic_lidar_scan(sensor, &world_boxes, &mut rng, 0.012, 0.04, &mut scan_buf);
        local_map.update(sensor, &scan_buf);
    }

    let build_grid = |local_map: &LocalObstacleMap,
                      inf_bits: &mut Vec<u8>,
                      meas_bits: &mut Vec<u8>,
                      pos: [f64; 3],
                      yaw: f64,
                      preds: Vec<LtScanPrediction>,
                      body_parts: &Option<Vec<LtNavBodyPart>>|
     -> ScanGrid {
        let meta = local_map.meta();
        inf_bits.resize(meta.bitmap_bytes, 0);
        meas_bits.resize(meta.bitmap_bytes, 0);
        local_map.pack_inflated(inf_bits);
        local_map.pack_measured(meas_bits);
        let horizon = if preds.is_empty() { 0.0 } else { 1.0 };
        let scan_cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            configured_resolution: meta.resolution_m,
            cylinder_offset: cyl_off,
            cylinder_radius: cyl_rad,
            clearance_below: CLR_BELOW,
            clearance_above: CLR_ABOVE,
            heading_align_threshold_rad: 0.7854,
            max_departure_yaw_rate_rad_s: mppi_cfg.max_yaw_rate_rad_s,
            heading_sweep_padding: 0.0,
            robot_yaw: yaw,
            robot_pos: pos,
            prediction_age_s: 0.0,
            prediction_horizon_s: horizon,
            size_x: meta.size_x as i32,
            size_y: meta.size_y as i32,
            size_z: meta.size_z as i32,
            resolution: meta.resolution_m,
            aabb_min: meta.min_xyz,
            aabb_max: meta.max_xyz,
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
        let body = body_parts
            .as_ref()
            .and_then(|parts| ScanBody::new(parts.clone(), 0.02, 0.02));
        ScanGrid::from_parts(&scan_cfg, Vec::new(), Vec::new(), preds, body, None)
    };

    let mut report = SimReport {
        min_actor_sep: f64::INFINITY,
        ..SimReport::default()
    };

    let total_ticks = (cfg.max_time_s / DT_S).round() as usize;
    let mut stall_anchor_pos = pos;
    let mut stall_anchor_yaw = yaw;
    let mut stall_anchor_t = 0.0_f64;
    let mut in_terminal_prev = false;
    let mut total_spin_drift = [0.0_f64; 2];
    let mut consec_deadband = 0u32;

    for tick in 0..total_ticks {
        let now_s = tick as f64 * DT_S;
        let actors = actor_fn(now_s);
        if !barricade_spawned {
            if let Some(db) = cfg.delayed_barricade {
                if pos[0] >= db.trigger_min_x
                    && pos[1] <= db.trigger_max_y
                    && pos[0] + 1.0 < db.box3.0[0]
                {
                    world_boxes.push(db.box3);
                    barricade_spawned = true;
                    report.barricades_spawned += 1;
                }
            }
        }
        // Inject SLAM localization pose + yaw jump on an inter-scan tick so
        // controller & safety gate must survive both stale grid and next-scan slide.
        if !jump_injected {
            if let Some(sj) = cfg.slam_jump {
                if pos[0] >= sj.trigger_min_x && tick % 5 == 2 {
                    let base_ang = rng.range(0.0, 2.0 * PI);
                    let jumped_yaw = normalize_angle(yaw + sj.yaw_rad);
                    for pass in 0..2 {
                        for k in 0..24 {
                            let ang = base_ang + (k as f64) * (2.0 * PI / 24.0);
                            let cand = [
                                pos[0] + sj.dist_m * ang.cos(),
                                pos[1] + sj.dist_m * ang.sin(),
                                pos[2],
                            ];
                            // First pass keeps jump lateral/rearward so dodge still completes.
                            if pass == 0 && cand[0] > pos[0] + 0.25 {
                                continue;
                            }
                            let clear_walls = !twin_cyl_hits_boxes(
                                cand,
                                jumped_yaw,
                                &world_boxes,
                                PHYS_RAD + 0.16,
                            );
                            let clear_actors = actors.iter().filter(|a| a.active).all(|a| {
                                let (sy2, cy2) = jumped_yaw.sin_cos();
                                let df = (cand[0] + CYL_OFF * cy2 - a.pos[0])
                                    .hypot(cand[1] + CYL_OFF * sy2 - a.pos[1]);
                                let dr = (cand[0] - CYL_OFF * cy2 - a.pos[0])
                                    .hypot(cand[1] - CYL_OFF * sy2 - a.pos[1]);
                                df.min(dr) >= PHYS_RAD + a.radius + 0.30
                            });
                            if clear_walls && clear_actors {
                                pos = cand;
                                yaw = jumped_yaw;
                                jump_injected = true;
                                report.jumps_injected += 1;
                                break;
                            }
                        }
                        if jump_injected {
                            break;
                        }
                    }
                }
            }
        }
        let preds: Vec<LtScanPrediction> = actors
            .iter()
            .filter(|a| a.active)
            .map(|a| a.to_prediction(1.0))
            .collect();

        // 10 Hz LiDAR update with boundary speckle (and single-tick erosion flicker in Family 5).
        if tick % 5 == 0 {
            let sensor = [pos[0], pos[1], pos[2] + 0.12];
            scan_boxes_scratch.clear();
            let flicker_now = cfg.flicker_box_idx.is_some() && (tick / 5) % 4 == 2;
            for (idx, &b) in world_boxes.iter().enumerate() {
                if flicker_now && cfg.flicker_box_idx == Some(idx) {
                    // Single-tick LiDAR voxel erosion: recede wall face by 12 cm for one 10 Hz tick.
                    scan_boxes_scratch.push((
                        [b.0[0] + 0.12, b.0[1], b.0[2]],
                        [b.1[0] + 0.12, b.1[1], b.1[2]],
                    ));
                } else {
                    scan_boxes_scratch.push(b);
                }
            }
            synthetic_lidar_scan(
                sensor,
                &scan_boxes_scratch,
                &mut rng,
                0.015,
                0.05,
                &mut scan_buf,
            );
            local_map.update(sensor, &scan_buf);
            grid = Some(build_grid(
                &local_map,
                &mut inf_bits,
                &mut meas_bits,
                pos,
                yaw,
                preds.clone(),
                &cfg.body_parts,
            ));
        } else if let Some(g) = grid.as_mut() {
            let horizon = if preds.is_empty() { 0.0 } else { 1.0 };
            g.update_dynamic_state(pos, yaw, true, 0.0, horizon, &preds);
        }

        let map_gen = local_map.meta().generation;
        {
            let bits = ScanBitmaps {
                inflated: &inf_bits,
                measured: &meas_bits,
            };
            let gv = grid.as_ref().unwrap().view(bits);
            let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, CYL_OFF);
            esdf.update_if_needed_for_z_range(&gv, pos, z_lo, z_hi, map_gen, 0);
        }

        fsm.observe_progress(pos);
        fsm.prune_expired_blockages(now_s, 30.0);
        let fsm_state = fsm.snapshot().state;

        let mut cmd = LtNavTwist::default();
        let mut corridor_dyn_blocking = false;
        let mut is_controlling_tick = false;

        if fsm_state == LT_NAV_STATE_RECOVERING {
            let rstep = {
                let bits = ScanBitmaps {
                    inflated: &inf_bits,
                    measured: &meas_bits,
                };
                let gv = grid.as_ref().unwrap().view(bits);
                recovery.step(Some(&gv), pos, yaw, mppi_cfg.max_yaw_rate_rad_s, now_s, 0.35)
            };
            if rstep.status == LT_RECOVERY_STATUS_RUNNING {
                let escaping = rstep.phase == LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
                let (safe_cmd, stopped) = eval_safety(
                    grid.as_ref().unwrap(),
                    &inf_bits,
                    &meas_bits,
                    &mppi_cfg,
                    rstep.cmd,
                    vel,
                    pos,
                    yaw,
                    false,
                    escaping,
                );
                cmd = if stopped { LtNavTwist::default() } else { safe_cmd };
            } else {
                let bytes = recovery_reason_cstr(rstep.reason_code);
                let reason = std::str::from_utf8(&bytes[..bytes.len().saturating_sub(1)])
                    .unwrap_or("recovery_done");
                ctrl.reset();
                gate.reset();
                proactive.clear_pending();
                let _ = fsm.on_trigger(
                    &nav_goal,
                    LT_TRIGGER_RECOVERY_DONE,
                    Some(pos),
                    now_s,
                    true,
                    reason,
                );
            }
            stall_anchor_pos = pos;
            stall_anchor_yaw = yaw;
            stall_anchor_t = now_s;
        } else if fsm_state == LT_NAV_STATE_PLANNING {
            let dec = fsm.tick_planning(&nav_goal, now_s);
            if dec.action == LT_NAV_ACTION_START_REPLAN {
                let ok = {
                    let overlay = fsm.build_overlay(1, map_gen);
                    let bits = ScanBitmaps {
                        inflated: &inf_bits,
                        measured: &meas_bits,
                    };
                    let gv = grid.as_ref().unwrap().view(bits);
                    let pad_xy = CYL_RAD + 0.05;
                    let rc = astar.search_fn(
                        0.18,
                        pos,
                        cfg.goal,
                        |p, pyaw| {
                            for &(bmin, bmax) in &cfg.map_boxes {
                                if p[0] >= bmin[0] - pad_xy
                                    && p[0] <= bmax[0] + pad_xy
                                    && p[1] >= bmin[1] - pad_xy
                                    && p[1] <= bmax[1] + pad_xy
                                    && p[2] + CLR_ABOVE >= bmin[2]
                                    && p[2] - CLR_BELOW <= bmax[2]
                                {
                                    return 1;
                                }
                            }
                            for br in &overlay.blocked_regions {
                                if p[2] >= br.min_z
                                    && p[2] <= br.max_z
                                    && (p[0] - br.center_x).hypot(p[1] - br.center_y)
                                        <= br.radius_xy_m + pad_xy * 0.65
                                {
                                    return 1;
                                }
                            }
                            if gv.cylinder_occupancy(p, pyaw) > 0 {
                                return 1;
                            }
                            0
                        },
                        None,
                    );
                    if rc == LT_SCAN_ASTAR_SUCCESS && astar.path().len() >= 2 {
                        ref_path = simplify_path(astar.path(), 0.25);
                        route_flat = flatten_route(&ref_path);
                        report.replans += 1;
                        true
                    } else {
                        false
                    }
                };
                let done_dec = fsm.on_plan_done(&nav_goal, now_s, ok);
                if ok {
                    ctrl.reset();
                    gate.reset();
                    proactive.clear_pending();
                } else if done_dec.action == LT_NAV_ACTION_START_RECOVERY {
                    report.recoveries += 1;
                    report.escalations += 1;
                    recovery.set_goal_hint(Some(cfg.goal));
                } else if done_dec.action == LT_NAV_ACTION_FAIL {
                    report.failed = true;
                    report.escalations += 1;
                    report.elapsed_s = now_s;
                    break;
                }
            }
            stall_anchor_pos = pos;
            stall_anchor_yaw = yaw;
            stall_anchor_t = now_s;
        } else if fsm_state == LT_NAV_STATE_CONTROLLING {
            is_controlling_tick = true;
            let outcome = {
                let bits = ScanBitmaps {
                    inflated: &inf_bits,
                    measured: &meas_bits,
                };
                let gv = grid.as_ref().unwrap().view(bits);
                corridor_dyn_blocking = CorridorDynamicFilter::count_blocking_view_flat(
                    pos,
                    yaw,
                    &route_flat,
                    &gv,
                    DEFAULT_CORRIDOR_AHEAD_M,
                    DEFAULT_HALF_WIDTH_M,
                ) > 0;
                ctrl.step(
                    pos,
                    yaw,
                    vel,
                    &ref_path,
                    cfg.goal,
                    cfg.goal_yaw,
                    cfg.align_terminal_yaw,
                    now_s,
                    &mppi_cfg,
                    &gv,
                    &esdf,
                )
            };

            let d_goal_xy = (cfg.goal[0] - pos[0]).hypot(cfg.goal[1] - pos[1]);
            let d_goal_z = (cfg.goal[2] - pos[2]).abs();
            let (mut raw_cmd, plan_status, exec_frozen, yaw_err, margin_esc) = match outcome {
                Mppi3dStepOutcome::Reached => {
                    report.reached = true;
                    report.elapsed_s = now_s;
                    break;
                }
                Mppi3dStepOutcome::Command {
                    twist,
                    execution_frozen,
                    yaw_error_rad,
                    margin_escaping,
                    ..
                } => (
                    twist,
                    LT_LOCAL_PLAN_STATUS_READY,
                    execution_frozen,
                    yaw_error_rad,
                    margin_escaping,
                ),
                Mppi3dStepOutcome::Blocked(_) => (
                    LtNavTwist::default(),
                    LT_LOCAL_PLAN_STATUS_BLOCKED,
                    false,
                    ctrl.last_yaw_error_rad(),
                    false,
                ),
            };

            // Track terminal alignment entries for boundary chatter check (Family 3).
            let in_terminal_now = cfg.align_terminal_yaw
                && exec_frozen
                && linear_speed(raw_cmd) <= 1e-6
                && d_goal_xy <= cfg.acc_rad + 0.25
                && d_goal_z <= cfg.h_tol + 0.15;
            if in_terminal_now && !in_terminal_prev {
                report.terminal_entries += 1;
            }
            in_terminal_prev = in_terminal_now;

            let corridor_pred_cnt = u64::from(corridor_dyn_blocking);
            let bg_in = LtNavBlockageGateInput {
                timestamp_s: now_s,
                local_block_replan_timeout_s: 0.70,
                recovery_check_step: 0.22,
                heading_error_threshold: mppi_cfg.heading_align_enter_rad,
                direction_error: yaw_err,
                heading_error_rad: yaw_err,
                robot_pos: pos,
                robot_yaw: yaw,
                cmd_vx: raw_cmd.vx,
                cmd_vy: raw_cmd.vy,
                cmd_wz: raw_cmd.wz,
                body_vx: vel.vx,
                body_vy: vel.vy,
                voxel_resolution: 0.05,
                prediction_count: corridor_pred_cnt,
                plan_status,
                body_velocity_valid: 1,
                plan_ready: u8::from(plan_status == LT_LOCAL_PLAN_STATUS_READY),
                local_plan_failed: u8::from(plan_status != LT_LOCAL_PLAN_STATUS_READY),
                near_field_stop: 0,
                has_stair_override: 0,
                stair_ordinary: 1,
                execution_frozen: u8::from(exec_frozen),
                awaiting_trajectory: 0,
                has_reference_route: u8::from(!ref_path.is_empty()),
                _pad: [0; 3],
            };
            let bg_out = {
                let bits = ScanBitmaps {
                    inflated: &inf_bits,
                    measured: &meas_bits,
                };
                let gv = grid.as_ref().unwrap().view(bits);
                gate.step(&bg_in, Some(&gv), Some(&gv), &route_flat)
            };
            raw_cmd.wz = bg_out.cmd_wz;

            let stop_confirmed = vel.vx.hypot(vel.vy) < 0.14;
            if bg_out.action == LT_BLOCKAGE_ACTION_REPLAN_LOCATED {
                report.escalations += 1;
                proactive.note_replan(now_s);
                fsm.record_blockage_at(
                    &trig_id,
                    Some(bg_out.blocked_center),
                    Some(bg_out.blocked_radius_m.max(0.55)),
                    map_gen,
                    pos,
                    CYL_RAD,
                    CYL_OFF,
                    now_s,
                );
                let dec = fsm.on_trigger(
                    &nav_goal,
                    LT_TRIGGER_LOCAL_PLANNING_BLOCKED,
                    Some(pos),
                    now_s,
                    stop_confirmed,
                    "located_blockage",
                );
                if dec.action == LT_NAV_ACTION_START_RECOVERY {
                    report.recoveries += 1;
                    recovery.set_goal_hint(Some(cfg.goal));
                } else if dec.action == LT_NAV_ACTION_FAIL {
                    report.failed = true;
                    report.elapsed_s = now_s;
                    break;
                }
                ctrl.reset_shaper();
            } else if bg_out.action == LT_BLOCKAGE_ACTION_REPLAN_STUCK {
                report.escalations += 1;
                proactive.note_replan(now_s);
                let dec = fsm.on_trigger(
                    &nav_goal,
                    LT_TRIGGER_UNLOCATED_BLOCKED,
                    Some(pos),
                    now_s,
                    true,
                    "stuck_recovery",
                );
                if dec.action == LT_NAV_ACTION_START_RECOVERY {
                    report.recoveries += 1;
                    recovery.set_goal_hint(Some(cfg.goal));
                } else if dec.action == LT_NAV_ACTION_FAIL {
                    report.failed = true;
                    report.elapsed_s = now_s;
                    break;
                }
                ctrl.reset_shaper();
            } else if bg_out.action == LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP {
                ctrl.reset_shaper();
            } else {
                // Proactive static-corridor replan (mirrors production bin/navd.rs).
                let proactive_hit = if cfg.enable_proactive_replan {
                    let eff_spd = linear_speed(raw_cmd).max(vel.vx.hypot(vel.vy));
                    let active_yaw_align = exec_frozen && raw_cmd.wz.abs() >= 0.30;
                    let local_blocked = plan_status != LT_LOCAL_PLAN_STATUS_READY
                        || ctrl.consecutive_blocked() > 0;
                    let bits = ScanBitmaps {
                        inflated: &inf_bits,
                        measured: &meas_bits,
                    };
                    let gv = grid.as_ref().unwrap().view(bits);
                    proactive.check(
                        pos,
                        yaw,
                        &route_flat,
                        d_goal_xy,
                        eff_spd,
                        local_blocked,
                        active_yaw_align,
                        now_s,
                        &gv,
                    )
                } else {
                    None
                };

                if let Some((center, radius)) = proactive_hit {
                    report.escalations += 1;
                    gate.clear_blocked_timer();
                    fsm.record_blockage_at(
                        &trig_id,
                        Some(center),
                        Some(radius.max(0.55)),
                        map_gen,
                        pos,
                        CYL_RAD,
                        CYL_OFF,
                        now_s,
                    );
                    let dec = fsm.on_trigger(
                        &nav_goal,
                        LT_TRIGGER_LOCAL_PLANNING_BLOCKED,
                        Some(pos),
                        now_s,
                        true,
                        "proactive_static_blockage",
                    );
                    if dec.action == LT_NAV_ACTION_START_RECOVERY {
                        report.recoveries += 1;
                        recovery.set_goal_hint(Some(cfg.goal));
                    } else if dec.action == LT_NAV_ACTION_FAIL {
                        report.failed = true;
                        report.elapsed_s = now_s;
                        break;
                    }
                    ctrl.reset_shaper();
                } else if plan_status == LT_LOCAL_PLAN_STATUS_READY {
                    let enforce = !margin_esc
                        && (ctrl.consecutive_blocked() > 0
                            || ctrl.last_yaw_error_rad().abs() > mppi_cfg.heading_align_enter_rad);
                    let (safe_cmd, stopped) = eval_safety(
                        grid.as_ref().unwrap(),
                        &inf_bits,
                        &meas_bits,
                        &mppi_cfg,
                        raw_cmd,
                        vel,
                        pos,
                        yaw,
                        enforce,
                        false,
                    );
                    if stopped {
                        ctrl.reset_shaper();
                    } else {
                        cmd = safe_cmd;
                    }
                } else {
                    ctrl.reset_shaper();
                }
            }
        } else {
            report.failed = true;
            report.elapsed_s = now_s;
            break;
        }

        // Detect sub-deadband command hang: non-zero command trapped under RL deadband with zero vel.
        let cmd_nonzero =
            cmd.vx.abs() > 1e-3 || cmd.vy.abs() > 1e-3 || cmd.wz.abs() > 1e-3;
        let walking = cmd.vx.abs() >= RL_VX_DEADBAND || cmd.vy.abs() >= RL_VY_DEADBAND;
        let eff_vx = if cmd.vx.abs() < RL_VX_DEADBAND {
            0.0
        } else {
            cmd.vx
        };
        let eff_vy = if cmd.vy.abs() < RL_VY_DEADBAND {
            0.0
        } else {
            cmd.vy * RL_VY_GAIN
        };
        let eff_wz = if !walking && cmd.wz.abs() < RL_WZ_DEADBAND {
            0.0
        } else {
            cmd.wz
        };
        if cmd_nonzero && eff_vx == 0.0 && eff_vy == 0.0 && eff_wz == 0.0 {
            consec_deadband += 1;
            report.max_consec_deadband_ticks =
                report.max_consec_deadband_ticks.max(consec_deadband);
        } else {
            consec_deadband = 0;
        }

        // First-order RL actuation lag (tau = 0.10 s).
        let alpha = DT_S / (RL_TAU_S + DT_S);
        vel.vx += alpha * (eff_vx - vel.vx);
        vel.vy += alpha * (eff_vy - vel.vy);
        vel.wz += alpha * (eff_wz - vel.wz);

        let (sy, cy) = yaw.sin_cos();
        pos[0] += (cy * vel.vx - sy * vel.vy) * DT_S;
        pos[1] += (sy * vel.vx + cy * vel.vy) * DT_S;
        let dyaw = vel.wz * DT_S;
        yaw = normalize_angle(yaw + dyaw);

        // Apply bounded spin drift during pure in-place terminal turning (Family 3).
        if !walking && vel.wz.abs() > 0.20 {
            let drift_norm = total_spin_drift[0].hypot(total_spin_drift[1]);
            if drift_norm < 0.045 {
                let dx = cfg.spin_drift_per_rad[0] * dyaw.abs();
                let dy = cfg.spin_drift_per_rad[1] * dyaw.abs();
                pos[0] += dx;
                pos[1] += dy;
                total_spin_drift[0] += dx;
                total_spin_drift[1] += dy;
            }
        }

        // Track continuous static stall duration while CONTROLLING without corridor dynamic actor.
        if is_controlling_tick {
            if corridor_dyn_blocking {
                stall_anchor_pos = pos;
                stall_anchor_yaw = yaw;
                stall_anchor_t = now_s;
            } else {
                let moved = (pos[0] - stall_anchor_pos[0]).hypot(pos[1] - stall_anchor_pos[1]);
                let turned = normalize_angle(yaw - stall_anchor_yaw).abs();
                if moved >= 0.14 || turned >= 0.25 {
                    stall_anchor_pos = pos;
                    stall_anchor_yaw = yaw;
                    stall_anchor_t = now_s;
                } else {
                    report.max_static_stall_s =
                        report.max_static_stall_s.max(now_s - stall_anchor_t);
                }
            }
        }

        // Exact physical collision audit against static walls + active dynamic actors.
        if cfg.body_parts.is_none() && twin_cyl_hits_boxes(pos, yaw, &world_boxes, PHYS_RAD) {
            report.collisions += 1;
            report.wall_collisions += 1;
        }
        for a in &actors {
            if !a.active {
                continue;
            }
            let (sy2, cy2) = yaw.sin_cos();
            let df = (pos[0] + CYL_OFF * cy2 - a.pos[0]).hypot(pos[1] + CYL_OFF * sy2 - a.pos[1]);
            let dr = (pos[0] - CYL_OFF * cy2 - a.pos[0]).hypot(pos[1] - CYL_OFF * sy2 - a.pos[1]);
            let sep = df.min(dr);
            report.min_actor_sep = report.min_actor_sep.min(sep);
            if sep < PHYS_RAD + a.radius {
                report.collisions += 1;
                report.actor_collisions += 1;
            }
        }
        report.elapsed_s = now_s;
    }

    report.final_dist_xy = (cfg.goal[0] - pos[0]).hypot(cfg.goal[1] - pos[1]);
    report
}

#[allow(clippy::too_many_arguments)]
fn eval_safety(
    grid: &ScanGrid,
    inf_bits: &[u8],
    meas_bits: &[u8],
    mppi_cfg: &Mppi3dConfig,
    raw_cmd: LtNavTwist,
    vel: LtNavTwist,
    pos: [f64; 3],
    yaw: f64,
    enforce_brake: bool,
    recovery_escaping: bool,
) -> (LtNavTwist, bool) {
    let bits = ScanBitmaps {
        inflated: inf_bits,
        measured: meas_bits,
    };
    let gv = grid.view(bits);
    let eval_in = LtNavFinalEvalInput {
        params: LtNavFinalSafetyParams {
            active_max_speed_mps: mppi_cfg.max_speed_mps,
            teleop_cmd_max_age_s: 0.25,
            tick_hz: 50.0,
            smoother_x_decel: 1.5,
            smoother_y_decel: 1.5,
            is_autonomy: u8::from(!enforce_brake),
            has_route: 1,
            operator_takeover: u8::from(enforce_brake),
            is_scan_backend: 1,
            check_obstacle: 1,
            has_no_go_regions: 0,
            manual_mode: 0,
            teleop_local_planner: u8::from(enforce_brake),
        },
        base_safety: LtNavCmdSafetyConfig {
            max_speed_mps: mppi_cfg.max_speed_mps,
            max_yaw_rate: mppi_cfg.max_yaw_rate_rad_s,
            min_motion_speed_mps: 0.03,
            max_vx_mps: mppi_cfg.max_speed_mps,
            max_vy_mps: mppi_cfg.max_lateral_mps,
        },
        command: raw_cmd,
        measured: vel,
        pose_pos: pos,
        pose_yaw: yaw,
        yaw_decel: 3.0,
        recovery_translation_speed_mps: 0.35,
        has_pose: 1,
        measured_velocity_valid: 1,
        recovery_escaping: u8::from(recovery_escaping),
        _pad: [0; 5],
    };
    let dec = evaluate_final_safety_with_grid(&eval_in, Some(&gv));
    (dec.cmd, dec.stopped != 0)
}

fn dual_aisle_scene(rng: &mut SplitMix64, west_x: f64) -> (Vec<Box3>, Vec<Box3>, [f64; 3], [f64; 3], Vec<[f64; 3]>) {
    let outer_hy = rng.range(2.35, 2.75);
    let island_hy = rng.range(0.45, 0.62);
    let north_y = 0.5 * (island_hy + outer_hy);
    let barricade_x = rng.range(2.85, 3.75);
    let start_x = rng.range(1.10, 1.85);
    let start_pos = [start_x, north_y + rng.range(-0.12, 0.12), ROBOT_Z];
    let goal = [5.40, 0.0, ROBOT_Z];

    let map_boxes = vec![
        ([west_x - 0.30, outer_hy, 0.0], [6.60, outer_hy + 0.30, 1.5]),
        ([west_x - 0.30, -outer_hy - 0.30, 0.0], [6.60, -outer_hy, 1.5]),
        ([west_x - 0.30, -outer_hy, 0.0], [west_x, outer_hy, 1.5]),
        ([6.30, -outer_hy, 0.0], [6.60, outer_hy, 1.5]),
        ([1.05, -island_hy, 0.0], [4.35, island_hy, 1.4]),
    ];
    let mut world_boxes = map_boxes.clone();
    // Unmapped full-width barricade sealing the North Aisle.
    world_boxes.push((
        [barricade_x - 0.14, island_hy, 0.15],
        [barricade_x + 0.14, outer_hy, 0.95],
    ));
    let ref_path = vec![
        start_pos,
        [5.40, north_y, ROBOT_Z],
        goal,
    ];
    (map_boxes, world_boxes, start_pos, goal, ref_path)
}

// ============================================================================
// Family 1: Barricade Reroute (10 randomized seeds)
// ============================================================================

// Random corridor widths and unmapped North-Aisle barricade positions must
// proactively reroute via the South Aisle with zero collisions, stall <= 2.2 s,
// and 100% reach across all 10 seeds.
#[test]
fn fuzz_barricade_reroute() {
    for idx in 0..10u64 {
        let seed = 0x1001_0000 + idx * 7919;
        let mut rng = SplitMix64::new(seed);
        let (map_boxes, world_boxes, start_pos, goal, ref_path) = dual_aisle_scene(&mut rng, -1.20);
        let cfg = ScenarioCfg {
            start_pos,
            start_yaw: rng.range(-0.18, 0.18),
            goal,
            goal_yaw: Some(0.0),
            align_terminal_yaw: false,
            acc_rad: 0.32,
            h_tol: 0.35,
            ref_path,
            map_boxes,
            world_boxes,
            flicker_box_idx: None,
            delayed_barricade: None,
            slam_jump: None,
            body_parts: None,
            cyl_rad: CYL_RAD,
            cyl_off: CYL_OFF,
            spin_drift_per_rad: [0.0, 0.0],
            max_time_s: 36.0,
            max_speed: 0.78,
            enable_proactive_replan: true,
        };
        let rep = run_fuzz_scenario(cfg, seed ^ 0x55AA, |_| Vec::new());
        assert!(
            rep.reached,
            "barricade_reroute seed#{idx} did not reach: {rep:?}"
        );
        assert_eq!(
            rep.collisions, 0,
            "barricade_reroute seed#{idx} collided: {rep:?}"
        );
        assert!(
            rep.replans >= 1,
            "barricade_reroute seed#{idx} must reroute via DynAStar: {rep:?}"
        );
        assert!(
            rep.max_static_stall_s <= 2.2,
            "barricade_reroute seed#{idx} stalled {:.2}s > 2.2s: {rep:?}",
            rep.max_static_stall_s
        );
    }
}

// ============================================================================
// Family 2: Barricade With Rear Pedestrian (10 randomized seeds)
// ============================================================================

// Static barricade ahead + pedestrian continuously pacing 2.5..5.5 m behind the
// robot must NOT paralyze BlockageGate or ProgressChecker; robot must reroute
// and reach with zero collisions across all 10 seeds.
#[test]
fn fuzz_rear_pedestrian_barricade() {
    for idx in 0..10u64 {
        let seed = 0x2002_0000 + idx * 7919;
        let mut rng = SplitMix64::new(seed);
        // Extended West bay allows rear pedestrian to pace 2.5..5.5 m behind robot
        // while staying clear of the x ~ 0.1 South-Aisle turnaround lane.
        let (map_boxes, world_boxes, start_pos, goal, ref_path) = dual_aisle_scene(&mut rng, -4.60);
        let rear_base_x = rng.range(-3.20, -2.00);
        let rear_y = start_pos[1] + rng.range(-0.20, 0.20);
        let pace_amp = rng.range(0.35, 0.75);
        let pace_freq = rng.range(0.9, 1.5);

        let cfg = ScenarioCfg {
            start_pos,
            start_yaw: rng.range(-0.15, 0.15),
            goal,
            goal_yaw: Some(0.0),
            align_terminal_yaw: false,
            acc_rad: 0.32,
            h_tol: 0.35,
            ref_path,
            map_boxes,
            world_boxes,
            flicker_box_idx: None,
            delayed_barricade: None,
            slam_jump: None,
            body_parts: None,
            cyl_rad: CYL_RAD,
            cyl_off: CYL_OFF,
            spin_drift_per_rad: [0.0, 0.0],
            max_time_s: 38.0,
            max_speed: 0.78,
            enable_proactive_replan: true,
        };
        let rep = run_fuzz_scenario(cfg, seed ^ 0xA5A5, move |t| {
            let px = rear_base_x + pace_amp * (pace_freq * t).sin();
            let vx = pace_amp * pace_freq * (pace_freq * t).cos();
            vec![DynActor {
                pos: [px, rear_y],
                vel: [vx, 0.0],
                radius: 0.24,
                min_z: 0.0,
                max_z: 1.70,
                active: true,
            }]
        });
        assert!(
            rep.reached,
            "barricade_with_rear_pedestrian seed#{idx} did not reach: {rep:?}"
        );
        assert_eq!(
            rep.collisions, 0,
            "barricade_with_rear_pedestrian seed#{idx} collided: {rep:?}"
        );
        assert!(
            rep.replans >= 1,
            "barricade_with_rear_pedestrian seed#{idx} failed to reroute: {rep:?}"
        );
        assert!(
            rep.max_static_stall_s <= 2.2,
            "barricade_with_rear_pedestrian seed#{idx} stalled {:.2}s > 2.2s: {rep:?}",
            rep.max_static_stall_s
        );
    }
}

// ============================================================================
// Family 3: Terminal Sidewall & Spin Drift (10 randomized seeds)
// ============================================================================

// Random terminal yaw targets + 2-4 cm spin drift + side walls across both
// twin-cylinder (5 seeds) and asymmetric ScanBody (5 seeds) must reach 100%
// with zero deadband hang and zero boundary chatter.
#[test]
fn fuzz_terminal_sidewall_drift() {
    for idx in 0..10u64 {
        let seed = 0x3003_0000 + idx * 7919;
        let mut rng = SplitMix64::new(seed);
        let asymmetric = idx >= 5;
        let acc_rad = rng.range(0.24, 0.30);
        let start_yaw = rng.range(-0.15, 0.15);

        let (goal_yaw, world_boxes, body_parts) = if asymmetric {
            // Asymmetric body with forward equipment boom; front-left or front-right pillar
            // blocks shortest sweep so GoalChecker must flip cleanly the opposite way.
            let side = if idx % 2 == 0 { 1.0 } else { -1.0 };
            let target_yaw = normalize_angle(start_yaw + side * rng.range(1.75, 2.65));
            let pillar = if side > 0.0 {
                ([0.36, 0.22, 0.15], [0.54, 0.42, 0.95])
            } else {
                ([0.36, -0.42, 0.15], [0.54, -0.22, 0.95])
            };
            let parts = vec![
                LtNavBodyPart {
                    center: LtNavVec3 { x: 0.0, y: 0.0, z: 0.0 },
                    rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                    half_size: LtNavVec3 { x: 0.18, y: 0.14, z: 0.10 },
                    radius_m: 0.0,
                    half_length_m: 0.0,
                    shape: LT_NAV_SHAPE_BOX,
                    support_contact: 0,
                },
                LtNavBodyPart {
                    center: LtNavVec3 { x: 0.40, y: 0.0, z: 0.02 },
                    rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                    half_size: LtNavVec3 { x: 0.14, y: 0.08, z: 0.08 },
                    radius_m: 0.0,
                    half_length_m: 0.0,
                    shape: LT_NAV_SHAPE_BOX,
                    support_contact: 0,
                },
            ];
            (target_yaw, vec![pillar], Some(parts))
        } else {
            // Twin-cylinder next to a randomized side wall at 0.54..0.72 m lateral offset.
            let target_yaw = rng.range(-PI + 0.15, PI - 0.15);
            let wall_side = if idx % 2 == 0 { 1.0 } else { -1.0 };
            let wall_dist = rng.range(0.56, 0.72);
            let wall = if wall_side > 0.0 {
                ([-1.2, wall_dist, 0.15], [1.4, wall_dist + 0.20, 0.95])
            } else {
                ([-1.2, -wall_dist - 0.20, 0.15], [1.4, -wall_dist, 0.95])
            };
            (target_yaw, vec![wall], None)
        };

        // Start inside acc_rad near the outer rim so 2-4 cm spin drift pushes d_goal > acc_rad.
        let start_offset = acc_rad - rng.range(0.015, 0.035);
        let goal = [start_offset, 0.0, ROBOT_Z];
        // Drift strictly outward away from goal along -X so spin pushes robot outside acc_rad.
        let drift_total = rng.range(0.02, 0.04);
        let turn_span = normalize_angle(goal_yaw - start_yaw).abs().max(0.5);
        let drift_per_rad = [-drift_total / turn_span, 0.0];

        let cfg = ScenarioCfg {
            start_pos: [0.0, 0.0, ROBOT_Z],
            start_yaw,
            goal,
            goal_yaw: Some(goal_yaw),
            align_terminal_yaw: true,
            acc_rad,
            h_tol: 0.35,
            ref_path: vec![[0.0, 0.0, ROBOT_Z], goal],
            map_boxes: world_boxes.clone(),
            world_boxes,
            flicker_box_idx: None,
            delayed_barricade: None,
            slam_jump: None,
            body_parts,
            cyl_rad: if asymmetric { 0.18 } else { CYL_RAD },
            cyl_off: if asymmetric { 0.0 } else { CYL_OFF },
            spin_drift_per_rad: drift_per_rad,
            max_time_s: 10.0,
            max_speed: 0.70,
            enable_proactive_replan: false,
        };
        let rep = run_fuzz_scenario(cfg, seed ^ 0x33CC, |_| Vec::new());
        assert!(
            rep.reached,
            "terminal_sidewall_and_drift seed#{idx} (asym={asymmetric}) did not reach: {rep:?}"
        );
        assert_eq!(
            rep.collisions, 0,
            "terminal_sidewall_and_drift seed#{idx} collided: {rep:?}"
        );
        assert!(
            rep.max_consec_deadband_ticks <= 12,
            "terminal_sidewall_and_drift seed#{idx} hung in RL deadband ({} ticks): {rep:?}",
            rep.max_consec_deadband_ticks
        );
        assert!(
            rep.terminal_entries <= 1,
            "terminal_sidewall_and_drift seed#{idx} chattered across acc_rad: {rep:?}"
        );
    }
}

// ============================================================================
// Family 4: Near-Goal Rim & Multi-Floor Separation (10 randomized seeds)
// ============================================================================

// Obstacles 1-5 cm outside acc_rad (5 seeds) and vertically stacked multi-floor
// goals outside h_tol (5 seeds) must escalate 100% with zero silent freeze.
#[test]
fn fuzz_rim_and_multifloor() {
    for idx in 0..10u64 {
        let seed = 0x4004_0000 + idx * 7919;
        let mut rng = SplitMix64::new(seed);
        let multifloor = idx >= 5;
        let acc_rad = rng.range(0.24, 0.34);

        let cfg = if multifloor {
            // Robot stands directly underneath a goal on another floor inside a sealed room.
            let dz = rng.range(1.6, 3.2);
            let gx = rng.range(-0.10, 0.10);
            let gy = rng.range(-0.10, 0.10);
            let room = vec![
                ([-1.4, 1.3, 0.0], [1.4, 1.5, 1.5]),
                ([-1.4, -1.5, 0.0], [1.4, -1.3, 1.5]),
                ([1.3, -1.4, 0.0], [1.5, 1.4, 1.5]),
                ([-1.5, -1.4, 0.0], [-1.3, 1.4, 1.5]),
            ];
            let goal = [gx, gy, ROBOT_Z + dz];
            ScenarioCfg {
                start_pos: [0.0, 0.0, ROBOT_Z],
                start_yaw: rng.range(-PI, PI),
                goal,
                goal_yaw: Some(0.0),
                align_terminal_yaw: false,
                acc_rad,
                h_tol: 0.45,
                ref_path: vec![[0.0, 0.0, ROBOT_Z], goal],
                map_boxes: room.clone(),
                world_boxes: room,
                flicker_box_idx: None,
                delayed_barricade: None,
                slam_jump: None,
                body_parts: None,
                cyl_rad: CYL_RAD,
                cyl_off: CYL_OFF,
                spin_drift_per_rad: [0.0, 0.0],
                max_time_s: 8.0,
                max_speed: 0.72,
                enable_proactive_replan: false,
            }
        } else {
            // Solid wall 1-5 cm outside acc_rad sealing a dead-end corridor before goal.
            let goal_x = rng.range(1.70, 2.30);
            let rim_gap = rng.range(0.01, 0.05);
            let wall_front_x = goal_x - acc_rad - rim_gap;
            let corr = vec![
                ([-0.8, 0.90, 0.0], [goal_x + 0.6, 1.15, 1.5]),
                ([-0.8, -1.15, 0.0], [goal_x + 0.6, -0.90, 1.5]),
                ([-1.0, -1.15, 0.0], [-0.8, 1.15, 1.5]),
                ([wall_front_x, -1.15, 0.15], [wall_front_x + 0.25, 1.15, 1.2]),
            ];
            let goal = [goal_x, 0.0, ROBOT_Z];
            ScenarioCfg {
                start_pos: [0.0, 0.0, ROBOT_Z],
                start_yaw: rng.range(-0.12, 0.12),
                goal,
                goal_yaw: Some(0.0),
                align_terminal_yaw: false,
                acc_rad,
                h_tol: 0.35,
                ref_path: vec![[0.0, 0.0, ROBOT_Z], goal],
                map_boxes: corr.clone(),
                world_boxes: corr,
                flicker_box_idx: None,
                delayed_barricade: None,
                slam_jump: None,
                body_parts: None,
                cyl_rad: CYL_RAD,
                cyl_off: CYL_OFF,
                spin_drift_per_rad: [0.0, 0.0],
                max_time_s: 10.0,
                max_speed: 0.72,
                enable_proactive_replan: false,
            }
        };

        let rep = run_fuzz_scenario(cfg, seed ^ 0x44DD, |_| Vec::new());
        assert!(
            !rep.reached,
            "near_goal_rim_and_multifloor seed#{idx} (mf={multifloor}) falsely reported reached: {rep:?}"
        );
        assert_eq!(
            rep.collisions, 0,
            "near_goal_rim_and_multifloor seed#{idx} collided: {rep:?}"
        );
        assert!(
            rep.escalations >= 1,
            "near_goal_rim_and_multifloor seed#{idx} (mf={multifloor}) silently froze without escalating: {rep:?}"
        );
    }
}

// ============================================================================
// Family 5: 10 Hz LiDAR Voxel Erosion Flicker Dead-End (10 randomized seeds)
// ============================================================================

// Single-tick 10 Hz voxel erosion flicker at a dead-end wall must NOT reset
// BlockageGate into paralysis; escalation must fire smoothly on all 10 seeds.
#[test]
fn fuzz_lidar_flicker_deadend() {
    for idx in 0..10u64 {
        let seed = 0x5005_0000 + idx * 7919;
        let mut rng = SplitMix64::new(seed);
        let half_w = rng.range(0.58, 0.78);
        let wall_x = rng.range(1.35, 2.05);
        let goal = [wall_x + 1.60, 0.0, ROBOT_Z];

        let map_boxes = vec![
            ([-1.0, half_w, 0.0], [wall_x + 2.0, half_w + 0.25, 1.5]),
            ([-1.0, -half_w - 0.25, 0.0], [wall_x + 2.0, -half_w, 1.5]),
            ([-1.25, -half_w, 0.0], [-1.0, half_w, 1.5]),
        ];
        let mut world_boxes = map_boxes.clone();
        let flicker_idx = world_boxes.len();
        world_boxes.push(([wall_x, -half_w, 0.15], [wall_x + 0.22, half_w, 1.05]));

        let cfg = ScenarioCfg {
            start_pos: [0.0, rng.range(-0.08, 0.08), ROBOT_Z],
            start_yaw: rng.range(-0.12, 0.12),
            goal,
            goal_yaw: Some(0.0),
            align_terminal_yaw: false,
            acc_rad: 0.28,
            h_tol: 0.35,
            ref_path: vec![[0.0, 0.0, ROBOT_Z], goal],
            map_boxes,
            world_boxes,
            flicker_box_idx: Some(flicker_idx),
            delayed_barricade: None,
            slam_jump: None,
            body_parts: None,
            cyl_rad: CYL_RAD,
            cyl_off: CYL_OFF,
            spin_drift_per_rad: [0.0, 0.0],
            max_time_s: 10.0,
            max_speed: 0.72,
            // Test BlockageGate + ProgressChecker flicker resilience directly.
            enable_proactive_replan: false,
        };
        let rep = run_fuzz_scenario(cfg, seed ^ 0x55EE, |_| Vec::new());
        assert_eq!(
            rep.collisions, 0,
            "lidar_voxel_flicker_deadend seed#{idx} collided: {rep:?}"
        );
        assert!(
            rep.escalations >= 1,
            "lidar_voxel_flicker_deadend seed#{idx} paralyzed by voxel flicker: {rep:?}"
        );
        assert!(
            rep.max_static_stall_s <= 3.5,
            "lidar_voxel_flicker_deadend seed#{idx} took {:.2}s to escalate under flicker: {rep:?}",
            rep.max_static_stall_s
        );
    }
}

// ============================================================================
// Family 6: Bilateral Tight Rack Slot + Oncoming Corridor Actor (10 seeds)
// ============================================================================

// Trapped nose-first inside a tight bilateral rack slot + oncoming corridor
// pedestrian in the main aisle must escape cleanly, dodge the actor with zero
// collisions, and reach the delivery goal on all 10 seeds.
#[test]
fn fuzz_tight_slot_oncoming() {
    let mut total_recoveries = 0u32;
    for idx in 0..10u64 {
        let seed = 0x6006_0000 + idx * 7919;
        let mut rng = SplitMix64::new(seed);
        let slot_hw = rng.range(0.50, 0.56);
        let back_x = rng.range(0.92, 1.05);
        let ped_speed = rng.range(0.58, 0.78);
        let ped_y = rng.range(1.90, 2.20);
        let ped_t0 = rng.range(6.8, 8.8);

        let boxes = vec![
            // Outer warehouse walls: x in [-2.15, 6.20], y in [-1.20, 3.15] (2.15 m main aisle)
            ([-2.15, 3.15, 0.0], [6.20, 3.40, 1.5]),
            ([-2.15, -1.30, 0.0], [6.20, -1.05, 1.5]),
            ([-2.25, -1.20, 0.0], [-1.95, 3.25, 1.5]),
            ([6.05, -1.20, 0.0], [6.30, 3.25, 1.5]),
            // Bilateral picking bay racks + closed east back wall
            ([-0.20, -1.05, 0.0], [back_x + 0.50, -slot_hw, 1.4]),
            ([-0.20, slot_hw, 0.0], [3.50, 1.00, 1.4]),
            ([back_x, -slot_hw, 0.0], [back_x + 0.50, slot_hw, 1.4]),
        ];
        let start_pos = [0.25, rng.range(-0.04, 0.04), ROBOT_Z];
        let goal = [4.95, 2.05, ROBOT_Z];
        let ref_path = vec![
            start_pos,
            [-1.10, 0.0, ROBOT_Z],
            [-1.10, 2.05, ROBOT_Z],
            goal,
        ];

        let cfg = ScenarioCfg {
            start_pos,
            start_yaw: rng.range(-0.10, 0.10),
            goal,
            goal_yaw: Some(0.0),
            align_terminal_yaw: true,
            acc_rad: 0.34,
            h_tol: 0.35,
            ref_path,
            map_boxes: boxes.clone(),
            world_boxes: boxes,
            flicker_box_idx: None,
            delayed_barricade: None,
            slam_jump: None,
            body_parts: None,
            cyl_rad: CYL_RAD,
            cyl_off: CYL_OFF,
            spin_drift_per_rad: [0.0, 0.0],
            max_time_s: 34.0,
            max_speed: 0.78,
            enable_proactive_replan: true,
        };
        let rep = run_fuzz_scenario(cfg, seed ^ 0x66FF, move |t| {
            let px = 4.65 - ped_speed * (t - ped_t0).max(0.0);
            let active = t >= ped_t0 && px > -0.35;
            vec![DynActor {
                pos: [px, ped_y],
                vel: [-ped_speed, 0.0],
                radius: 0.22,
                min_z: 0.0,
                max_z: 1.70,
                active,
            }]
        });
        assert!(
            rep.reached,
            "tight_slot_and_oncoming_actor seed#{idx} did not reach: {rep:?}"
        );
        assert_eq!(
            rep.collisions, 0,
            "tight_slot_and_oncoming_actor seed#{idx} collided (min_sep={:.3}): {rep:?}",
            rep.min_actor_sep
        );
        total_recoveries += rep.recoveries;
        assert!(
            rep.recoveries >= 1 || rep.max_static_stall_s <= 4.0,
            "tight_slot_and_oncoming_actor seed#{idx} stalled without slot recovery or MPPI backout: {rep:?}"
        );
    }
    assert!(
        total_recoveries >= 1,
        "tight_slot_and_oncoming_actor family must exercise RotateRecovery on tightest slots"
    );
}

// ============================================================================
// Family 7: Double Barricade Reroute via Middle Cross-Passage (10 seeds)
// ============================================================================

// Unmapped Barricade #1 seals North Aisle -> robot reroutes into South Aisle ->
// unmapped Barricade #2 spawns mid-way on South Aisle -> robot MUST reroute a
// second time via the middle cross-passage and reach goal with 0 collisions.
#[test]
fn fuzz_double_barricade_reroute() {
    let run_seed = |idx: u64| {
        let seed = 0x7007_0000 + idx * 7919;
        let mut rng = SplitMix64::new(seed);
        let outer_hy = rng.range(2.35, 2.65);
        let island_hy = rng.range(0.46, 0.58);
        let north_y = 0.5 * (island_hy + outer_hy);
        let cp_x0 = rng.range(2.95, 3.25);
        let cp_w = rng.range(1.50, 1.72);
        let cp_x1 = cp_x0 + cp_w;
        let bar1_x = rng.range(1.75, 2.15);
        let bar2_x = rng.range(cp_x1 + 0.35, cp_x1 + 0.70);
        let east_island_x1 = bar2_x + 0.55;
        let east_wall_x = east_island_x1 + 1.55;
        let start_x = rng.range(0.35, 0.65);
        let start_pos = [start_x, north_y + rng.range(-0.10, 0.10), ROBOT_Z];
        let goal = [east_island_x1 + 0.78, -0.55, ROBOT_Z];

        let map_boxes = vec![
            ([-1.95, outer_hy, 0.0], [east_wall_x + 0.25, outer_hy + 0.30, 1.5]),
            ([-1.95, -outer_hy - 0.30, 0.0], [east_wall_x + 0.25, -outer_hy, 1.5]),
            ([-1.95, -outer_hy, 0.0], [-1.65, outer_hy, 1.5]),
            ([east_wall_x, -outer_hy, 0.0], [east_wall_x + 0.25, outer_hy, 1.5]),
            ([0.20, -island_hy, 0.0], [cp_x0, island_hy, 1.4]),
            ([cp_x1, -island_hy, 0.0], [east_island_x1, island_hy, 1.4]),
        ];
        let mut world_boxes = map_boxes.clone();
        // Barricade #1: unmapped full-width barrier sealing North Aisle west of cross-passage.
        world_boxes.push((
            [bar1_x - 0.14, island_hy, 0.15],
            [bar1_x + 0.14, outer_hy, 0.95],
        ));
        // Barricade #2: unmapped barrier appearing mid-way on South Aisle east of cross-passage.
        let bar2 = DelayedBarricade {
            box3: (
                [bar2_x - 0.14, -outer_hy, 0.15],
                [bar2_x + 0.14, -island_hy, 0.95],
            ),
            trigger_min_x: 0.75,
            trigger_max_y: -0.45,
        };
        let ref_path = vec![start_pos, [goal[0], north_y, ROBOT_Z], goal];

        let cfg = ScenarioCfg {
            start_pos,
            start_yaw: rng.range(-0.15, 0.15),
            goal,
            goal_yaw: Some(0.0),
            align_terminal_yaw: false,
            acc_rad: 0.34,
            h_tol: 0.35,
            ref_path,
            map_boxes,
            world_boxes,
            flicker_box_idx: None,
            delayed_barricade: Some(bar2),
            slam_jump: None,
            body_parts: None,
            cyl_rad: CYL_RAD,
            cyl_off: CYL_OFF,
            spin_drift_per_rad: [0.0, 0.0],
            max_time_s: 58.0,
            max_speed: 0.80,
            enable_proactive_replan: true,
        };
        let rep = run_fuzz_scenario(cfg, seed ^ 0x7711, |_| Vec::new());
        assert!(
            rep.reached,
            "double_barricade_reroute seed#{idx} did not reach: {rep:?}"
        );
        assert_eq!(
            rep.collisions, 0,
            "double_barricade_reroute seed#{idx} collided: {rep:?}"
        );
        assert_eq!(
            rep.barricades_spawned, 1,
            "double_barricade_reroute seed#{idx} never spawned Barricade #2: {rep:?}"
        );
        assert!(
            rep.replans >= 2,
            "double_barricade_reroute seed#{idx} must reroute >= 2 times: {rep:?}"
        );
        assert!(
            rep.max_static_stall_s <= 2.8,
            "double_barricade_reroute seed#{idx} stalled {:.2}s: {rep:?}",
            rep.max_static_stall_s
        );
    };
    std::thread::scope(|s| {
        let h1 = s.spawn(|| (0..5u64).for_each(&run_seed));
        let h2 = s.spawn(|| (5..10u64).for_each(&run_seed));
        h1.join().unwrap();
        h2.join().unwrap();
    });
}

// ============================================================================
// Family 8: SLAM Pose + Yaw Jump Mid-Dodge (10 randomized seeds)
// ============================================================================

// Sudden 0.45..0.65 m localization pose jump + 0.25 rad yaw jump while actively
// dodging a static pillar (5 seeds) or crossing pedestrian (5 seeds) must
// recover cleanly without safety deadlock or collision and reach goal 100%.
#[test]
fn fuzz_slam_jump_mid_dodge() {
    for idx in 0..10u64 {
        let seed = 0x8008_0000 + idx * 7919;
        let mut rng = SplitMix64::new(seed);
        let crossing_ped = idx >= 5;
        let half_w = rng.range(1.30, 1.55);
        let jump_dist = rng.range(0.45, 0.65);
        let jump_yaw = if idx % 2 == 0 { 0.25 } else { -0.25 };

        let mut map_boxes = vec![
            ([-1.50, half_w, 0.0], [7.20, half_w + 0.25, 1.5]),
            ([-1.50, -half_w - 0.25, 0.0], [7.20, -half_w, 1.5]),
            ([-1.75, -half_w, 0.0], [-1.50, half_w, 1.5]),
            ([7.00, -half_w, 0.0], [7.25, half_w, 1.5]),
        ];
        let mut world_boxes = map_boxes.clone();

        let obs_x = rng.range(2.55, 3.15);
        let trigger_x = obs_x - rng.range(0.90, 1.25);
        let ped_dir = if idx % 2 == 0 { 1.0 } else { -1.0 };
        let ped_speed = rng.range(0.45, 0.65);
        let ped_t0 = rng.range(1.2, 1.9);

        if !crossing_ped {
            let py = rng.range(-0.18, 0.18);
            let ph = rng.range(0.22, 0.28);
            let pillar = ([obs_x - ph, py - ph, 0.0], [obs_x + ph, py + ph, 1.3]);
            map_boxes.push(pillar);
            world_boxes.push(pillar);
        }

        let start_pos = [0.0, rng.range(-0.10, 0.10), ROBOT_Z];
        let goal = [5.85, rng.range(-0.15, 0.15), ROBOT_Z];
        let cfg = ScenarioCfg {
            start_pos,
            start_yaw: rng.range(-0.12, 0.12),
            goal,
            goal_yaw: Some(0.0),
            align_terminal_yaw: false,
            acc_rad: 0.32,
            h_tol: 0.35,
            ref_path: vec![start_pos, goal],
            map_boxes,
            world_boxes,
            flicker_box_idx: None,
            delayed_barricade: None,
            slam_jump: Some(SlamJump {
                trigger_min_x: trigger_x,
                dist_m: jump_dist,
                yaw_rad: jump_yaw,
            }),
            body_parts: None,
            cyl_rad: CYL_RAD,
            cyl_off: CYL_OFF,
            spin_drift_per_rad: [0.0, 0.0],
            max_time_s: 28.0,
            max_speed: 0.76,
            enable_proactive_replan: true,
        };

        let rep = run_fuzz_scenario(cfg, seed ^ 0x8822, move |t| {
            if !crossing_ped {
                return Vec::new();
            }
            let py = -ped_dir * 1.15 + ped_dir * ped_speed * (t - ped_t0).max(0.0);
            let active = t >= ped_t0 && py.abs() <= half_w - 0.15;
            vec![DynActor {
                pos: [obs_x, py],
                vel: [0.0, ped_dir * ped_speed],
                radius: 0.22,
                min_z: 0.0,
                max_z: 1.70,
                active,
            }]
        });
        assert_eq!(
            rep.jumps_injected, 1,
            "slam_jump_mid_dodge seed#{idx} (ped={crossing_ped}) never injected jump: {rep:?}"
        );
        assert!(
            rep.reached,
            "slam_jump_mid_dodge seed#{idx} (ped={crossing_ped}) did not reach: {rep:?}"
        );
        assert_eq!(
            rep.collisions, 0,
            "slam_jump_mid_dodge seed#{idx} (ped={crossing_ped}) collided: {rep:?}"
        );
        assert!(
            !rep.failed && rep.max_static_stall_s <= 3.0,
            "slam_jump_mid_dodge seed#{idx} (ped={crossing_ped}) deadlocked/stalled: {rep:?}"
        );
    }
}

// ============================================================================
// Family 9: Opposing Crowd in Tight 1.5..1.8 m Corridor (10 randomized seeds)
// ============================================================================

// Two opposing pedestrians moving at randomized speeds and lateral offsets
// inside a tight 1.5..1.8 m corridor must achieve 0 physical collisions and
// 100% reach across all 10 seeds.
#[test]
fn fuzz_opposing_crowd_tight_corridor() {
    for idx in 0..10u64 {
        let seed = 0x9009_0000 + idx * 7919;
        let mut rng = SplitMix64::new(seed);
        let width = rng.range(1.50, 1.80);
        let half_w = 0.5 * width;

        let x1_0 = rng.range(4.0, 5.0);
        let v1 = rng.range(0.48, 0.78);
        let s1 = if idx % 2 == 0 { 1.0 } else { -1.0 };
        let y_hi = (half_w - 0.24).max(0.32);
        let y1 = s1 * rng.range(0.28, y_hi);
        let r1 = rng.range(0.18, 0.22);

        let x2_0 = x1_0 + rng.range(2.8, 4.0);
        let v2 = (v1 + rng.range(-0.16, 0.10)).clamp(0.45, 0.82);
        let s2 = if idx % 3 == 0 { s1 } else { -s1 };
        let y2 = s2 * rng.range(0.28, y_hi);
        let r2 = rng.range(0.18, 0.22);

        let boxes = vec![
            ([-1.60, half_w, 0.0], [8.20, half_w + 0.25, 1.5]),
            ([-1.60, -half_w - 0.25, 0.0], [8.20, -half_w, 1.5]),
            ([-1.85, -half_w, 0.0], [-1.60, half_w, 1.5]),
            ([8.00, -half_w, 0.0], [8.25, half_w, 1.5]),
        ];
        let start_pos = [0.0, rng.range(-0.10, 0.10), ROBOT_Z];
        let goal = [6.60, rng.range(-0.10, 0.10), ROBOT_Z];
        let cfg = ScenarioCfg {
            start_pos,
            start_yaw: rng.range(-0.10, 0.10),
            goal,
            goal_yaw: Some(0.0),
            align_terminal_yaw: false,
            acc_rad: 0.32,
            h_tol: 0.35,
            ref_path: vec![start_pos, goal],
            map_boxes: boxes.clone(),
            world_boxes: boxes,
            flicker_box_idx: None,
            delayed_barricade: None,
            slam_jump: None,
            body_parts: None,
            cyl_rad: CYL_RAD,
            cyl_off: CYL_OFF,
            spin_drift_per_rad: [0.0, 0.0],
            max_time_s: 32.0,
            max_speed: 0.76,
            enable_proactive_replan: true,
        };
        let rep = run_fuzz_scenario(cfg, seed ^ 0x9933, move |t| {
            let p1x = x1_0 - v1 * t;
            let p2x = x2_0 - v2 * t;
            vec![
                DynActor {
                    pos: [p1x, y1],
                    vel: [-v1, 0.0],
                    radius: r1,
                    min_z: 0.0,
                    max_z: 1.70,
                    active: p1x > -1.0 && p1x < 7.8,
                },
                DynActor {
                    pos: [p2x, y2],
                    vel: [-v2, 0.0],
                    radius: r2,
                    min_z: 0.0,
                    max_z: 1.70,
                    active: p2x > -1.0 && p2x < 7.8,
                },
            ]
        });
        assert!(
            rep.reached,
            "opposing_crowd_tight_corridor seed#{idx} (W={width:.2}) did not reach: {rep:?}"
        );
        assert_eq!(
            rep.collisions, 0,
            "opposing_crowd_tight_corridor seed#{idx} (W={width:.2}, min_sep={:.3}) collided: {rep:?}",
            rep.min_actor_sep
        );
        assert!(
            rep.min_actor_sep < 1.2,
            "opposing_crowd_tight_corridor seed#{idx} never engaged opposing crowd (min_sep={:.3}): {rep:?}",
            rep.min_actor_sep
        );
    }
}

// ============================================================================
// Family 10: Ultra-Narrow 0.86..0.96 m Doorway at Angled Offset (10 seeds)
// ============================================================================

// Randomized 0.86..0.96 m doorway at angled lateral offset (±0.35 m) under RL
// lateral deadband and 10 Hz boundary voxel speckle must pass with 0 collisions,
// 0 doorway stall, and 100% reach across all 10 seeds.
#[test]
fn fuzz_ultra_narrow_doorway() {
    for idx in 0..10u64 {
        let seed = 0xA00A_0000 + idx * 7919;
        let mut rng = SplitMix64::new(seed);
        let door_w = rng.range(0.86, 0.96);
        let half_door = 0.5 * door_w;
        let door_x = rng.range(1.75, 2.35);
        let wall_thick = rng.range(0.18, 0.24);
        let side = if idx % 2 == 0 { 1.0 } else { -1.0 };
        let door_y = side * rng.range(0.15, 0.35);

        let boxes = vec![
            ([-1.40, 1.85, 0.0], [5.40, 2.10, 1.5]),
            ([-1.40, -2.10, 0.0], [5.40, -1.85, 1.5]),
            ([-1.65, -1.85, 0.0], [-1.40, 1.85, 1.5]),
            ([5.15, -1.85, 0.0], [5.40, 1.85, 1.5]),
            // North & South doorway jambs
            ([door_x, door_y + half_door, 0.0], [door_x + wall_thick, 1.85, 1.5]),
            ([door_x, -1.85, 0.0], [door_x + wall_thick, door_y - half_door, 1.5]),
        ];
        let start_pos = [0.0, rng.range(-0.08, 0.08), ROBOT_Z];
        let goal = [door_x + 2.05, door_y - side * rng.range(0.10, 0.25), ROBOT_Z];
        let ref_path = vec![
            start_pos,
            [door_x + 0.5 * wall_thick, door_y, ROBOT_Z],
            goal,
        ];

        let cfg = ScenarioCfg {
            start_pos,
            start_yaw: rng.range(-0.22, 0.22),
            goal,
            goal_yaw: Some(0.0),
            align_terminal_yaw: false,
            acc_rad: 0.32,
            h_tol: 0.35,
            ref_path,
            map_boxes: boxes.clone(),
            world_boxes: boxes,
            flicker_box_idx: None,
            delayed_barricade: None,
            slam_jump: None,
            body_parts: None,
            cyl_rad: CYL_RAD,
            cyl_off: CYL_OFF,
            spin_drift_per_rad: [0.0, 0.0],
            max_time_s: 22.0,
            max_speed: 0.72,
            enable_proactive_replan: false,
        };
        let rep = run_fuzz_scenario(cfg, seed ^ 0xAA44, |_| Vec::new());
        assert!(
            rep.reached,
            "ultra_narrow_doorway seed#{idx} (W={door_w:.3}, y={door_y:.2}) did not reach: {rep:?}"
        );
        assert_eq!(
            rep.collisions, 0,
            "ultra_narrow_doorway seed#{idx} (W={door_w:.3}, y={door_y:.2}) collided: {rep:?}"
        );
        assert!(
            rep.max_static_stall_s <= 2.2,
            "ultra_narrow_doorway seed#{idx} (W={door_w:.3}, y={door_y:.2}) stalled {:.2}s: {rep:?}",
            rep.max_static_stall_s
        );
        assert!(
            rep.max_consec_deadband_ticks <= 20,
            "ultra_narrow_doorway seed#{idx} hung in RL deadband ({} ticks): {rep:?}",
            rep.max_consec_deadband_ticks
        );
    }
}

// ============================================================================
// Family 11: Centered Oncoming Pedestrian in Tight 1.55..1.75 m Corridor (10 seeds)
// ============================================================================

// A centered oncoming pedestrian inside a tight 1.55..1.75 m corridor where strict
// forward/shoulder rollouts cannot pass must trigger strict reverse-yield rather than
// relaxed_dyn head-on charging: 0 physical collisions and 100% reach across 10 seeds.
#[test]
fn fuzz_centered_oncoming_tight_corridor() {
    for idx in 0..10u64 {
        let seed = 0xB00B_0000 + idx * 7919;
        let mut rng = SplitMix64::new(seed);
        let width = rng.range(1.55, 1.75);
        let half_w = 0.5 * width;
        let ped_x0 = rng.range(3.6, 4.4);
        let ped_v = rng.range(0.55, 0.80);
        let ped_y = rng.range(-0.10, 0.10);
        let ped_r = rng.range(0.20, 0.24);

        // Include a wider bay behind x < -0.6 so strict reverse-yield can pull aside cleanly.
        let boxes = vec![
            ([-0.60, half_w, 0.0], [7.60, half_w + 0.25, 1.5]),
            ([-0.60, -half_w - 0.25, 0.0], [7.60, -half_w, 1.5]),
            ([-3.20, 1.65, 0.0], [-0.60, 1.90, 1.5]),
            ([-3.20, -1.90, 0.0], [-0.60, -1.65, 1.5]),
            ([-3.45, -1.90, 0.0], [-3.20, 1.90, 1.5]),
            ([7.40, -half_w, 0.0], [7.65, half_w, 1.5]),
        ];
        let start_pos = [0.20, rng.range(-0.08, 0.08), ROBOT_Z];
        let goal = [6.20, rng.range(-0.08, 0.08), ROBOT_Z];
        let cfg = ScenarioCfg {
            start_pos,
            start_yaw: rng.range(-0.08, 0.08),
            goal,
            goal_yaw: Some(0.0),
            align_terminal_yaw: false,
            acc_rad: 0.32,
            h_tol: 0.35,
            ref_path: vec![start_pos, goal],
            map_boxes: boxes.clone(),
            world_boxes: boxes,
            flicker_box_idx: None,
            delayed_barricade: None,
            slam_jump: None,
            body_parts: None,
            cyl_rad: CYL_RAD,
            cyl_off: CYL_OFF,
            spin_drift_per_rad: [0.0, 0.0],
            max_time_s: 34.0,
            max_speed: 0.74,
            enable_proactive_replan: false,
        };
        let rep = run_fuzz_scenario(cfg, seed ^ 0xBB55, move |t| {
            let px = ped_x0 - ped_v * t;
            vec![DynActor {
                pos: [px, ped_y],
                vel: [-ped_v, 0.0],
                radius: ped_r,
                min_z: 0.0,
                max_z: 1.70,
                active: px > -2.8 && px < 7.2,
            }]
        });
        assert!(
            rep.reached,
            "centered_oncoming_tight_corridor seed#{idx} (W={width:.2}) did not reach: {rep:?}"
        );
        assert_eq!(
            rep.collisions, 0,
            "centered_oncoming_tight_corridor seed#{idx} (W={width:.2}, min_sep={:.3}) collided: {rep:?}",
            rep.min_actor_sep
        );
    }
}
