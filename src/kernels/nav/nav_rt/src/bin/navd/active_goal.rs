//! Active goal tracking, path-ahead geometry, posture slewing, and inspection persistence.

use super::*;

#[derive(Clone)]
pub(super) struct SegmentMeta {
    pub(super) request_id: String,
    pub(super) session_id: String,
    pub(super) reset_epoch: u64,
    pub(super) generation: u64,
    pub(super) live: bool,
}

#[derive(Default)]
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
    pub(super) chunk_steps: Vec<lingtu_nav_mission::ChunkStep>,
    pub(super) via_milestones: Vec<ViaMilestone>,
    pub(super) via_cursor_idx: usize,
    pub(super) execution_map: Option<(String, u64)>,
    pub(super) segment: Option<SegmentMeta>,
    pub(super) grid_blocked_since_s: Option<f64>,
    pub(super) reference_path: Vec<[f64; 3]>,
    pub(super) reference_path_flat: Vec<f64>,
    pub(super) cancel_flag: Arc<AtomicBool>,
}

impl ActiveGoal {
    pub(super) fn new(task_id: String, request_id: String, goal_xyz: [f64; 3], acceptance_radius_m: f64) -> Self {
        Self {
            task_id, request_id, goal_xyz, requested_goal_xyz: goal_xyz,
            acceptance_radius_m, requested_acceptance_radius_m: acceptance_radius_m,
            spline_dirty: true, ..Default::default()
        }
    }

    pub(super) fn set_reference_path(&mut self, pts: Vec<[f64; 3]>) {
        self.reference_path_flat = flatten_path_xyz(&pts);
        self.reference_path = pts;
        self.via_cursor_idx = 0;
    }

    // Mapless 2D outdoor geo-routes have no elevation map; track live ground Z on unreached points.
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

    pub(super) fn next_unreached_via(&self) -> Option<&ViaMilestone> {
        if !self.from_waypoints || self.via_milestones.len() <= 1 {
            return None;
        }
        self.via_milestones[..self.via_milestones.len() - 1].iter().find(|m| !m.reached)
    }

    pub(super) fn has_unreached_via(&self) -> bool { self.next_unreached_via().is_some() }

    pub(super) fn active_target_xyz(&self) -> [f64; 3] {
        self.next_unreached_via().map_or(self.goal_xyz, |m| m.snapped_xyz)
    }

    pub(super) fn incoming_tangent_xy(&self, lo: usize, via_idx: usize) -> Option<(f64, f64)> {
        let prev_i = via_idx.saturating_sub(3).max(lo);
        let (dx, dy) = (
            self.reference_path[via_idx][0] - self.reference_path[prev_i][0],
            self.reference_path[via_idx][1] - self.reference_path[prev_i][1],
        );
        let len = dx.hypot(dy);
        (len > 1e-4).then(|| (dx / len, dy / len))
    }

    pub(super) fn scan_non_reversing_ahead(
        &self,
        start_idx: usize,
        in_dir: (f64, f64),
        min_dot: f64,
        max_dist_for_dot: f64,
        mut should_continue: impl FnMut([f64; 3], f64, usize) -> bool,
    ) -> usize {
        let n = self.reference_path.len();
        let mut idx = start_idx.min(n.saturating_sub(1));
        let mut ahead_s = 0.0_f64;
        while idx + 1 < n {
            let (a, b) = (self.reference_path[idx], self.reference_path[idx + 1]);
            let (sdx, sdy) = (b[0] - a[0], b[1] - a[1]);
            let seg = sdx.hypot(sdy);
            if seg > 1e-4 && ahead_s < max_dist_for_dot && (sdx * in_dir.0 + sdy * in_dir.1) / seg < min_dot {
                break;
            }
            if !should_continue(b, ahead_s, idx) { break; }
            ahead_s += seg;
            idx += 1;
        }
        idx
    }

    /// Return a monotonic forward path slice and effective MPPI goal for the active leg.
    pub(super) fn active_mppi_window(&self, pos: [f64; 3]) -> (&[[f64; 3]], [f64; 3], bool) {
        let n = self.reference_path.len();
        if !self.from_waypoints || self.via_milestones.len() <= 1 || n < 2 {
            return (self.reference_path.as_slice(), self.goal_xyz, false);
        }
        let first_unreached = self.via_milestones.iter().position(|m| !m.reached).unwrap_or(self.via_milestones.len() - 1);
        let slice_start = if first_unreached > 0 { self.via_milestones[first_unreached - 1].path_index.min(n - 2) } else { 0 };
        if !self.has_unreached_via() {
            return (&self.reference_path[slice_start..], self.goal_xyz, false);
        }
        let via = &self.via_milestones[first_unreached];
        let via_idx = via.path_index.min(n - 1).max(slice_start + 1);
        let in_dir = self.incoming_tangent_xy(slice_start, via_idx).unwrap_or_else(|| {
            let (dx, dy) = (via.snapped_xyz[0] - pos[0], via.snapped_xyz[1] - pos[1]);
            let d = dx.hypot(dy).max(1e-4);
            (dx / d, dy / d)
        });
        let end_idx = self.scan_non_reversing_ahead(via_idx, in_dir, -0.80, 1.5, |b, ahead_s, _| {
            ahead_s < 8.0 && !(ahead_s > 0.6 && (b[0] - pos[0]).hypot(b[1] - pos[1]) < 1.8 && (b[2] - pos[2]).abs() < 1.2)
        });
        let slice = &self.reference_path[slice_start..=end_idx];
        let mut eff_goal = self.reference_path[end_idx];
        if (eff_goal[0] - pos[0]).hypot(eff_goal[1] - pos[1]) < 3.0 {
            let k0 = end_idx.saturating_sub(2).max(slice_start);
            let (tdx, tdy) = (self.reference_path[end_idx][0] - self.reference_path[k0][0], self.reference_path[end_idx][1] - self.reference_path[k0][1]);
            let tlen = tdx.hypot(tdy);
            let (ux, uy) = if tlen > 1e-4 { (tdx / tlen, tdy / tlen) } else { in_dir };
            eff_goal = [eff_goal[0] + 3.5 * ux, eff_goal[1] + 3.5 * uy, eff_goal[2]];
        }
        (slice, eff_goal, true)
    }
}

pub(super) fn glass_pt_seg_dist(pt: [f64; 3], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 1e-8 { (((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    (pt[0] - (a[0] + t * dx)).hypot(pt[1] - (a[1] + t * dy))
}

pub(super) fn pt_hits_glass(pt: [f64; 3], segs: &[([f64; 2], [f64; 2], f64)]) -> bool {
    segs.iter().any(|&(a, b, gz)| (pt[2] - gz).abs() <= 0.65 && glass_pt_seg_dist(pt, a, b) <= 0.35)
}

pub(super) fn scan_segment(
    a: [f64; 3],
    b: [f64; 3],
    step_m: f64,
    first_frac: Option<f64>,
    visit: &mut impl FnMut([f64; 3]) -> bool,
) -> bool {
    let (dx, dy, dz) = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    let steps = (dx.hypot(dy) / step_m).ceil().max(1.0) as usize;
    let k_start = first_frac.map_or(1, |f| (f * steps as f64).floor() as usize);
    (k_start..=steps).any(|k| {
        let t = k as f64 / steps as f64;
        visit([a[0] + t * dx, a[1] + t * dy, a[2] + t * dz])
    })
}

pub(super) fn nearest_path_segment(path: &[[f64; 3]], pos: [f64; 3]) -> (usize, f64) {
    let (mut best_seg, mut best_t, mut best_d2) = (0usize, 0.0_f64, f64::INFINITY);
    for (i, pair) in path.windows(2).enumerate() {
        let (a, b) = (pair[0], pair[1]);
        let (abx, aby, abz) = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        let len2 = abx * abx + aby * aby + abz * abz;
        let t = if len2 > 1e-12 {
            (((pos[0] - a[0]) * abx + (pos[1] - a[1]) * aby + (pos[2] - a[2]) * abz) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dz = a[2] + t * abz - pos[2];
        let d2 = (a[0] + t * abx - pos[0]).powi(2) + (a[1] + t * aby - pos[1]).powi(2) + 4.0 * dz * dz;
        if d2 < best_d2 {
            (best_d2, best_seg, best_t) = (d2, i, t);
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
    path[proj_seg..].windows(2).enumerate().any(|(offset_i, w)| {
        scan_segment(w[0], w[1], 0.25, Some(if offset_i == 0 { proj_t } else { 0.0 }), &mut visit)
    })
}

pub(super) fn forward_ref_target(path: &[[f64; 3]], pos: [f64; 3], goal: [f64; 3], ahead_m: f64) -> [f64; 3] {
    if path.len() < 2 {
        return path.first().copied().unwrap_or(goal);
    }
    let (best_seg, best_t) = nearest_path_segment(path, pos);
    let (a, b) = (path[best_seg], path[best_seg + 1]);
    let mut prev = [a[0] + best_t * (b[0] - a[0]), a[1] + best_t * (b[1] - a[1]), a[2] + best_t * (b[2] - a[2])];
    let mut acc = 0.0_f64;
    for &next in &path[(best_seg + 1)..] {
        let seg_len = (next[0] - prev[0]).hypot(next[1] - prev[1]);
        if acc + seg_len >= ahead_m && seg_len > 1e-9 {
            let f = ((ahead_m - acc) / seg_len).clamp(0.0, 1.0);
            return [prev[0] + f * (next[0] - prev[0]), prev[1] + f * (next[1] - prev[1]), prev[2] + f * (next[2] - prev[2])];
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
    let d_w = |p: &[f64; 3]| (p[0] - pos[0]).powi(2) + (p[1] - pos[1]).powi(2) + 4.0 * (p[2] - pos[2]).powi(2);
    let nearest = path.iter().enumerate().min_by(|(_, a), (_, b)| d_w(a).total_cmp(&d_w(b))).map_or(0, |(i, _)| i);
    path[nearest..]
        .iter()
        .copied()
        .find(|p| ((p[0] - pos[0]).powi(2) + (p[1] - pos[1]).powi(2) + (p[2] - pos[2]).powi(2)).sqrt() >= 1.2)
        .unwrap_or_else(|| *path.last().unwrap_or(&target))
}

struct StairWindow {
    on_stair: bool,
    steep_dz: f64,
    steep_len: f64,
}

fn project_stair_window(pos: [f64; 3], ref_flat: &[f64], ahead_m: f64) -> Option<StairWindow> {
    const FOOT_SPAN_M: f64 = 0.35;
    let n = ref_flat.len() / 3;
    if n < 2 {
        return None;
    }
    let (mut best_d2, mut best_s_proj, mut best_seg_steep, mut cum_s) = (f64::INFINITY, 0.0, false, 0.0);
    for i in 0..(n - 1) {
        let (ax, ay, az) = (ref_flat[3 * i], ref_flat[3 * i + 1], ref_flat[3 * i + 2]);
        let (abx, aby, abz) = (ref_flat[3 * i + 3] - ax, ref_flat[3 * i + 4] - ay, ref_flat[3 * i + 5] - az);
        let len2 = abx * abx + aby * aby + abz * abz;
        let seg_len = len2.sqrt();
        let t = if len2 > 1e-12 {
            (((pos[0] - ax) * abx + (pos[1] - ay) * aby + (pos[2] - az) * abz) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let d2 = (ax + t * abx - pos[0]).powi(2) + (ay + t * aby - pos[1]).powi(2) + (az + t * abz - pos[2]).powi(2);
        if d2 < best_d2 {
            best_d2 = d2;
            best_s_proj = cum_s + t * seg_len;
            best_seg_steep = seg_len > 1e-4 && (abz.abs() / seg_len) >= 0.20;
        }
        cum_s += seg_len;
    }
    if best_d2 > 2.25 {
        return None;
    }
    let s_lo = (best_s_proj - FOOT_SPAN_M).max(0.0);
    let foot_hi = (best_s_proj + FOOT_SPAN_M).min(cum_s);
    let s_hi = (best_s_proj + ahead_m).min(cum_s);
    let foot_ds = foot_hi - s_lo;
    if s_hi - s_lo <= 1e-4 {
        return None;
    }
    let (mut min_z, mut max_z, mut steep_dz, mut steep_len, mut s0) = (f64::INFINITY, f64::NEG_INFINITY, 0.0, 0.0, 0.0);
    for i in 0..(n - 1) {
        let (abx, aby) = (ref_flat[3 * i + 3] - ref_flat[3 * i], ref_flat[3 * i + 4] - ref_flat[3 * i + 1]);
        let (za, zb) = (ref_flat[3 * i + 2], ref_flat[3 * i + 5]);
        let abz = zb - za;
        let seg_len = (abx * abx + aby * aby + abz * abz).sqrt();
        let s1 = s0 + seg_len;
        if s1 < s_lo { s0 = s1; continue; }
        if s0 > s_hi { break; }
        if s0 <= foot_hi {
            let (z0, z1) = if seg_len > 1e-9 {
                (za + ((s_lo - s0) / seg_len).clamp(0.0, 1.0) * abz, za + ((foot_hi - s0) / seg_len).clamp(0.0, 1.0) * abz)
            } else {
                (za, zb)
            };
            min_z = min_z.min(z0).min(z1);
            max_z = max_z.max(z0).max(z1);
        }
        if seg_len > 1e-6 && (abz.abs() / seg_len) >= 0.20 {
            let ov = (s_hi.min(s1) - s_lo.max(s0)).max(0.0);
            if ov > 1e-4 {
                steep_dz += abz * (ov / seg_len);
                steep_len += ov;
            }
        }
        s0 = s1;
    }
    let relief = max_z - min_z;
    let on_stair = foot_ds > 1e-4 && relief >= 0.12 && (best_seg_steep || (relief / foot_ds) >= 0.20);
    Some(StairWindow { on_stair, steep_dz, steep_len })
}

pub(super) fn ref_route_on_stair(pos: [f64; 3], ref_flat: &[f64]) -> bool {
    project_stair_window(pos, ref_flat, 0.35).is_some_and(|w| w.on_stair)
}

pub(super) fn stair_profile_requirement(pos: [f64; 3], ref_flat: &[f64]) -> Option<&'static str> {
    let w = project_stair_window(pos, ref_flat, 1.50)?;
    ((w.on_stair || w.steep_len >= 0.30) && w.steep_dz.abs() >= 0.12)
        .then_some(if w.steep_dz > 0.0 { "stairs_up" } else { "stairs_down" })
}

#[inline]
pub(super) fn is_zero_twist(t: LtNavTwist) -> bool {
    linear_speed(t) < 1e-4 && t.wz.abs() < 1e-4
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
pub(super) enum PosturePhase { Prepare, WaitZeroStop, Commit }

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
                                eprintln!("lingtu_navd: failed to persist inspection checkpoint seq={}: {}", ev.sequence, res.reason);
                            }
                        }
                        InspectionPersistJob::RunStatus(status) => { let _ = store.write_run_status(&status); }
                    }
                }
            })
            .ok();
        Self { tx: Some(tx), join }
    }

    fn send(&self, job: InspectionPersistJob, label: &str) {
        if let Some(Err(err)) = self.tx.as_ref().map(|tx| tx.try_send(job)) {
            eprintln!("lingtu_navd: inspection {label} writer queue full/closed: {err}");
        }
    }

    pub(super) fn enqueue_checkpoint(&self, ev: InspectionTaskEvent) {
        self.send(InspectionPersistJob::Checkpoint(ev), "checkpoint");
    }

    pub(super) fn enqueue_run_status(&self, status: InspectionRunStatus) {
        self.send(InspectionPersistJob::RunStatus(status), "run_status");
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
