//! Active goal tracking, path-ahead geometry, posture slewing, counters, and inspection persistence.

use super::*;

#[derive(Clone)]
pub(super) struct SegmentMeta {
    pub(super) request_id: String,
    pub(super) session_id: String,
    pub(super) reset_epoch: u64,
    pub(super) generation: u64,
    pub(super) live: bool,
}

pub(super) struct ActiveGoal {
    pub(super) task_id: String,
    pub(super) request_id: String,
    pub(super) goal_epoch: u64,
    pub(super) plan_job_id: u64,
    pub(super) goal_xyz: [f64; 3],
    pub(super) requested_goal_xyz: [f64; 3],
    pub(super) goal_yaw: f64,
    pub(super) align_terminal_yaw: bool,
    pub(super) acceptance_radius_m: f64,
    pub(super) requested_acceptance_radius_m: f64,
    pub(super) max_speed_mps: Option<f64>,
    pub(super) paused: bool,
    pub(super) planning: bool,
    pub(super) replan_in_flight: bool,
    pub(super) semantic_replan_in_flight: bool,
    pub(super) spline_dirty: bool,
    pub(super) from_inspection: bool,
    pub(super) from_waypoints: bool,
    pub(super) follow_ground_z: bool,
    pub(super) chunk_steps: Vec<lingtu_nav_rt::waypoints::ChunkStep>,
    pub(super) via_milestones: Vec<ViaMilestone>,
    pub(super) via_cursor_idx: usize,
    pub(super) execution_map: Option<(String, u64)>,
    pub(super) segment: Option<SegmentMeta>,
    pub(super) grid_blocked_since_s: Option<f64>,
    pub(super) reference_path: Vec<[f64; 3]>,
    pub(super) reference_path_flat: Vec<f64>,
    pub(super) cancel_flag: Arc<AtomicBool>,
}

pub(super) fn flatten_path_xyz(pts: &[[f64; 3]]) -> Vec<f64> {
    let mut flat = Vec::with_capacity(pts.len() * 3);
    for p in pts {
        flat.push(p[0]);
        flat.push(p[1]);
        flat.push(p[2]);
    }
    flat
}

impl ActiveGoal {
    pub(super) fn set_reference_path(&mut self, pts: Vec<[f64; 3]>) {
        self.reference_path_flat = flatten_path_xyz(&pts);
        self.reference_path = pts;
        self.via_cursor_idx = 0;
    }

    // Mapless 2D outdoor geo-routes have no elevation map; track live ground Z on
    // unreached points so climbing/descending > goal_height_tolerance_m (0.75 m) still
    // advances via-points and reaches the destination while keeping 3D LiDAR safety intact.
    pub(super) fn sync_ground_z(&mut self, pos_z: f64) {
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

    pub(super) fn has_unreached_via(&self) -> bool {
        self.from_waypoints
            && self.via_milestones.len() > 1
            && self.via_milestones[..self.via_milestones.len() - 1]
                .iter()
                .any(|m| !m.reached)
    }

    pub(super) fn next_unreached_via(&self) -> Option<&ViaMilestone> {
        if !self.from_waypoints || self.via_milestones.len() <= 1 {
            return None;
        }
        self.via_milestones[..self.via_milestones.len() - 1]
            .iter()
            .find(|m| !m.reached)
    }

    pub(super) fn active_target_xyz(&self) -> [f64; 3] {
        self.next_unreached_via()
            .map(|m| m.snapped_xyz)
            .unwrap_or(self.goal_xyz)
    }

    /// Return a monotonic forward path slice and effective MPPI goal for the active leg.
    /// Prevents self-intersecting / closed-loop chunks (`RETURN_HOME`, `PING_PONG`, `LOOP`)
    /// from triggering premature terminal arrival or jumping onto a later overlapping leg.
    pub(super) fn active_mppi_window(&self, pos: [f64; 3]) -> (&[[f64; 3]], [f64; 3], bool) {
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

pub(super) fn glass_pt_seg_dist(pt: [f64; 3], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 1e-8 {
        (((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (pt[0] - (a[0] + t * dx)).hypot(pt[1] - (a[1] + t * dy))
}

pub(super) fn nearest_path_segment(path: &[[f64; 3]], pos: [f64; 3]) -> (usize, f64) {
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
pub(super) fn scan_path_ahead(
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

pub(super) fn forward_ref_target(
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

pub(super) fn recovery_goal_hint(goal: &ActiveGoal, pos: [f64; 3]) -> [f64; 3] {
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
pub(super) fn ref_route_on_stair(pos: [f64; 3], ref_flat: &[f64]) -> bool {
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

/// Determine whether the active 3D reference route requires a stair locomotion profile
/// (`stairs_up` / `stairs_down`) within the current footprint or 1.50 m lookahead window.
pub(super) fn stair_profile_requirement(pos: [f64; 3], ref_flat: &[f64]) -> Option<&'static str> {
    const BACK_M: f64 = 0.35;
    const AHEAD_M: f64 = 1.50;
    let n = ref_flat.len() / 3;
    if n < 2 {
        return None;
    }
    let mut best_d2 = f64::INFINITY;
    let mut best_s_proj = 0.0;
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
        }
        cum_s += seg_len;
    }
    if best_d2 > 1.5 * 1.5 {
        return None;
    }
    let s_lo = (best_s_proj - BACK_M).max(0.0);
    let s_hi = (best_s_proj + AHEAD_M).min(cum_s);
    if s_hi - s_lo <= 1e-4 {
        return None;
    }
    let mut s0 = 0.0;
    let mut steep_dz = 0.0;
    let mut max_steep_len = 0.0;
    for i in 0..(n - 1) {
        let abx = ref_flat[3 * (i + 1)] - ref_flat[3 * i];
        let aby = ref_flat[3 * (i + 1) + 1] - ref_flat[3 * i + 1];
        let abz = ref_flat[3 * (i + 1) + 2] - ref_flat[3 * i + 2];
        let seg_len = (abx * abx + aby * aby + abz * abz).sqrt();
        let s1 = s0 + seg_len;
        if s1 < s_lo {
            s0 = s1;
            continue;
        }
        if s0 > s_hi {
            break;
        }
        if seg_len > 1e-6 && (abz.abs() / seg_len) >= 0.20 {
            let ov_lo = s_lo.max(s0);
            let ov_hi = s_hi.min(s1);
            let ov = (ov_hi - ov_lo).max(0.0);
            if ov > 1e-4 {
                steep_dz += abz * (ov / seg_len);
                max_steep_len += ov;
            }
        }
        s0 = s1;
    }
    if (ref_route_on_stair(pos, ref_flat) || max_steep_len >= 0.30) && steep_dz.abs() >= 0.12 {
        Some(if steep_dz > 0.0 {
            "stairs_up"
        } else {
            "stairs_down"
        })
    } else {
        None
    }
}

pub(super) fn slew_axis_to_zero(val: f64, max_step: f64) -> f64 {
    if !val.is_finite() || !max_step.is_finite() || max_step <= 0.0 || val.abs() <= max_step {
        0.0
    } else {
        val - val.signum() * max_step
    }
}

pub(super) fn slew_twist_to_zero(prev: LtNavTwist, dt_s: f64, limits: &LtNavSmootherConfig) -> LtNavTwist {
    LtNavTwist {
        vx: slew_axis_to_zero(prev.vx, limits.x.deceleration * dt_s),
        vy: slew_axis_to_zero(prev.vy, limits.y.deceleration * dt_s),
        wz: slew_axis_to_zero(prev.wz, limits.yaw.deceleration * dt_s),
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum PosturePhase {
    Prepare,
    WaitZeroStop,
    Commit,
}

pub(super) struct PendingPosture {
    pub(super) task_id: String,
    pub(super) request_id: String,
    pub(super) client_id: String,
    pub(super) action: i32,
    pub(super) profile_name: String,
    pub(super) external_session_id: String,
    pub(super) phase: PosturePhase,
    pub(super) started_at: Instant,
    pub(super) last_pub_at: Instant,
    pub(super) zero_barrier_until: Option<Instant>,
    pub(super) stop_entered_driver_count: u64,
}

#[derive(Default)]
pub(super) struct Counters {
    pub(super) ticks: u64,
    pub(super) odom_rx: u64,
    pub(super) cloud_rx: u64,
    pub(super) depth_rx: u64,
    pub(super) glass_obs_rx: u64,
    pub(super) nav_cmd_rx: u64,
    pub(super) command_acks: u64,
    pub(super) op_ctrl_rx: u64,
    pub(super) op_sample_rx: u64,
    pub(super) geofence_rx: u64,
    pub(super) segment_rx: u64,
    pub(super) cmd_vel_tx: u64,
    pub(super) plans_started: u64,
    pub(super) plans_succeeded: u64,
    pub(super) plans_failed: u64,
    pub(super) goals_reached: u64,
    pub(super) safety_brakes: u64,
    pub(super) safety_brake_events: u64,
    pub(super) teleop_hold_ticks: u64,
    pub(super) teleop_guide_updates: u64,
    pub(super) teleop_steer_picks: u64,
    pub(super) teleop_escape_picks: u64,
    pub(super) recoveries: u64,
    pub(super) local_detours: u64,
    pub(super) replans: u64,
    pub(super) splines_planned: u64,
    pub(super) mppi_steps: u64,
}


impl Counters {
    pub(super) fn note_detour(&mut self, assist: &TeleopAvoidOutcome) {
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

pub(super) enum InspectionPersistJob {
    Checkpoint(InspectionTaskEvent),
    RunStatus(InspectionRunStatus),
}

pub(super) struct InspectionPersistWorker {
    pub(super) tx: Option<mpsc::SyncSender<InspectionPersistJob>>,
    pub(super) join: Option<thread::JoinHandle<()>>,
}

impl InspectionPersistWorker {
    pub(super) fn spawn(dir: PathBuf) -> Self {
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

    pub(super) fn enqueue_checkpoint(&self, ev: InspectionTaskEvent) {
        if let Some(ref tx) = self.tx {
            if let Err(err) = tx.try_send(InspectionPersistJob::Checkpoint(ev)) {
                eprintln!("lingtu_navd: inspection checkpoint writer queue full/closed: {err}");
            }
        }
    }

    pub(super) fn enqueue_run_status(&self, status: InspectionRunStatus) {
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
