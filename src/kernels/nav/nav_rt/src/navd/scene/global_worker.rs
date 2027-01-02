//! Async TopoNav3D global planner worker (single-goal, waypoint chain, multi-query).

use super::*;
use lingtu_nav_mission::{optimize_waypoint_order, ChunkStep};

fn densify_leg_points(raw: &[[f64; 3]], max_step_m: f64) -> Vec<[f64; 3]> {
    if raw.len() < 2 || max_step_m <= 0.05 {
        return raw.to_vec();
    }
    let mut out = Vec::with_capacity(raw.len() * 2);
    out.push(raw[0]);
    for w in raw.windows(2) {
        let (a, b) = (w[0], w[1]);
        let dist = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
        if dist > max_step_m {
            let steps = (dist / max_step_m).ceil() as usize;
            for k in 1..steps {
                let t = k as f64 / steps as f64;
                out.push([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])]);
            }
        }
        out.push(b);
    }
    out
}

pub fn topo_plan_failure_reason(pr: &TopoPlanResult, fallback: &str) -> String {
    if !pr.failure_reason.is_empty() {
        pr.failure_reason.clone()
    } else if pr.ok && !pr.reached_goal {
        "goal_unreachable".to_owned()
    } else {
        fallback.to_owned()
    }
}

pub fn append_stitched_leg(stitched: &mut Vec<[f64; 3]>, leg_pts: &[[f64; 3]]) -> (u32, u32) {
    if leg_pts.is_empty() {
        return (stitched.len() as u32, 0);
    }
    let skip_first = stitched.last().is_some_and(|prev| {
        (prev[0] - leg_pts[0][0]).hypot(prev[1] - leg_pts[0][1]) < 0.03
            && (prev[2] - leg_pts[0][2]).abs() < 0.03
    });
    let slice = if skip_first && leg_pts.len() > 1 { &leg_pts[1..] } else { leg_pts };
    let start_i = stitched.len() as u32;
    stitched.extend_from_slice(slice);
    (start_i, slice.len() as u32)
}

fn append_stitched_topo_leg(stitched: &mut Vec<[f64; 3]>, raw_path: &[LtTopoPose]) -> (u32, u32, f64) {
    let raw_pts: Vec<[f64; 3]> = raw_path.iter().map(|p| [p.point.x, p.point.y, p.point.z]).collect();
    let leg_pts = densify_leg_points(&raw_pts, 0.50);
    let leg_dist: f64 = leg_pts
        .windows(2)
        .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]).hypot(w[1][2] - w[0][2]))
        .sum();
    let (start_i, path_count) = append_stitched_leg(stitched, &leg_pts);
    (start_i, path_count, leg_dist)
}

fn sync_and_prepare<F: Fn() -> bool>(
    session: &PlannerSession,
    fixed_cache_dir: &Option<PathBuf>,
    common: &PlanCommon,
    is_cancelled: &F,
) -> Vec<LtTopoMetricRegion> {
    if fixed_cache_dir.is_none() {
        session.set_cache_dir(common.map_path.parent().map(|p| p.join(".nav")));
    }
    let _ = session.prepare(&common.map_path, &common.identity, &common.options, is_cancelled);
    if is_cancelled() || common.live_obstacles.is_empty() {
        return Vec::new();
    }
    session.filter_live_obstacles_to_aabbs(
        &common.identity.map_id, common.identity.content_epoch, common.start.point,
        &common.options, &common.live_obstacles, 128,
    )
}

#[allow(clippy::too_many_arguments)]
fn run_common_plan<F: Fn() -> bool>(
    session: &PlannerSession,
    common: &PlanCommon,
    start: LtTopoPose,
    goal: LtTopoPose,
    options: LtTopoPlannerConfig,
    temporary_overlay: TemporaryOverlay,
    live_aabbs: &[LtTopoMetricRegion],
    is_cancelled: &F,
) -> Result<TopoPlanResult, String> {
    let req = TopoPlanRequest { start, goal, options, temporary_overlay };
    let res = match common.terrain_semantics.as_ref() {
        Some((sem, params)) if !sem.is_empty() => {
            let cost_scale = |xyz: [f64; 3]| sem.hazard_footprint_cost_at_surface(xyz, params) as f32;
            session.run_with_live_and_cost_scale(
                &common.map_path, &common.identity, &req, &common.no_go, live_aabbs, Some(&cost_scale), is_cancelled,
            )
        }
        _ => session.run_with_live_and_cost_scale(
            &common.map_path, &common.identity, &req, &common.no_go, live_aabbs, None, is_cancelled,
        ),
    };
    res.map_err(|e| e.0)
}

fn topo_pose_opt_yaw(xyz: [f64; 3], yaw: Option<f64>) -> LtTopoPose {
    LtTopoPose { point: LtTopoPoint { x: xyz[0], y: xyz[1], z: xyz[2] }, yaw: yaw.unwrap_or(0.0), has_yaw: u8::from(yaw.is_some()) }
}

pub struct LegStepErr {
    pub reason: String,
    pub start_invalid: bool,
    pub abort_all: bool,
}

/// Shared stitched polyline leg-by-leg chain planner (static TopoNav3D & mapless waypoint chains).
pub fn plan_chain_steps<S, F>(
    chunk: &[ChunkStep],
    failure_policy: i32,
    mut state: S,
    mut plan_leg: F,
) -> Result<ChainPlanOutcome, String>
where
    F: FnMut(&mut S, &mut Vec<[f64; 3]>, &ChunkStep) -> Result<(ChunkStep, [f64; 3]), (String, bool)>,
{
    let t0 = std::time::Instant::now();
    let (mut stitched, mut milestones, mut skipped) = (Vec::new(), Vec::new(), Vec::new());
    let can_skip = failure_policy == enums::WaypointFailurePolicy::SKIP;
    for (idx, step) in chunk.iter().enumerate() {
        match plan_leg(&mut state, &mut stitched, step) {
            Ok((eff_step, snapped_xyz)) => milestones.push(ChainMilestone {
                step: eff_step, path_index: stitched.len().saturating_sub(1), snapped_xyz,
            }),
            Err((err, true)) => return Err(err),
            Err((err, false)) => {
                if can_skip && !step.is_home && idx + 1 < chunk.len() {
                    skipped.push(step.clone());
                    continue;
                }
                if milestones.is_empty() { return Err(err); }
                break;
            }
        }
    }
    if stitched.is_empty() || milestones.is_empty() {
        return Err("empty_chain_path".to_owned());
    }
    Ok(ChainPlanOutcome { path: stitched, milestones, skipped, elapsed_ms: t0.elapsed().as_secs_f64() * 1e3 })
}

/// Shared ordered multi-leg preview planner (static TopoNav3D & mapless multi-plan RPCs).
pub fn plan_multi_legs<S, F>(
    start_xyz: [f64; 3],
    waypoints: &[[f64; 3]],
    optimize_order: bool,
    closed_loop: bool,
    mut state: S,
    mut plan_leg: F,
) -> MultiQueryOutcome
where
    F: FnMut(&mut S, &mut Vec<[f64; 3]>, usize, [f64; 3]) -> Result<(u32, u32, f64), LegStepErr>,
{
    let t0 = std::time::Instant::now();
    let order: Vec<usize> = if optimize_order && waypoints.len() >= 2 {
        optimize_waypoint_order(start_xyz, waypoints, closed_loop)
    } else {
        (0..waypoints.len()).collect()
    };
    let mut targets: Vec<[f64; 3]> = order.iter().map(|&i| waypoints[i]).collect();
    if closed_loop && !targets.is_empty() { targets.push(start_xyz); }
    let (mut stitched, mut legs) = (Vec::new(), Vec::with_capacity(targets.len()));
    let (mut all_feasible, mut start_valid, mut first_fail_reason, mut total_distance_m) =
        (!targets.is_empty(), true, String::new(), 0.0);

    for (leg_idx, &tgt) in targets.iter().enumerate() {
        match plan_leg(&mut state, &mut stitched, leg_idx, tgt) {
            Ok((path_start_index, path_count, distance_m)) => {
                total_distance_m += distance_m;
                legs.push(msg::MultiPlanLeg {
                    leg_index: leg_idx as u32, feasible: true, reason: "ok".to_owned(),
                    distance_m, path_start_index, path_count,
                });
            }
            Err(err) => {
                if leg_idx == 0 && err.start_invalid { start_valid = false; }
                all_feasible = false;
                if first_fail_reason.is_empty() { first_fail_reason = format!("leg_{leg_idx}:{}", err.reason); }
                legs.push(msg::MultiPlanLeg {
                    leg_index: leg_idx as u32, feasible: false, reason: err.reason,
                    distance_m: 0.0, path_start_index: stitched.len() as u32, path_count: 0,
                });
                if err.abort_all { break; }
            }
        }
    }
    MultiQueryOutcome {
        feasible: all_feasible,
        start_valid,
        reason: if all_feasible { "ok".to_owned() } else if first_fail_reason.is_empty() { "empty_waypoints".to_owned() } else { first_fail_reason },
        elapsed_ms: t0.elapsed().as_secs_f64() * 1e3,
        total_distance_m,
        ordered_indices: order.into_iter().map(|i| i as u32).collect(),
        legs,
        path: stitched,
    }
}

pub struct PlanCommon {
    pub map_path: PathBuf,
    pub identity: TopoMapIdentity,
    pub start: LtTopoPose,
    pub options: LtTopoPlannerConfig,
    pub no_go: Vec<LtTopoMetricRegion>,
    pub live_obstacles: Vec<[f64; 4]>,
    pub terrain_semantics: Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)>,
}

#[derive(Clone, Debug)]
pub struct ChainMilestone {
    pub step: ChunkStep,
    pub path_index: usize,
    pub snapped_xyz: [f64; 3],
}

#[derive(Clone, Debug)]
pub struct ChainPlanOutcome {
    pub path: Vec<[f64; 3]>,
    pub milestones: Vec<ChainMilestone>,
    pub skipped: Vec<ChunkStep>,
    pub elapsed_ms: f64,
}

#[derive(Clone, Debug)]
pub struct MultiQueryOutcome {
    pub feasible: bool,
    pub start_valid: bool,
    pub reason: String,
    pub elapsed_ms: f64,
    pub total_distance_m: f64,
    pub ordered_indices: Vec<u32>,
    pub legs: Vec<msg::MultiPlanLeg>,
    pub path: Vec<[f64; 3]>,
}

pub enum PlanWorkerJob {
    Prewarm { request_id: String, map_path: PathBuf, identity: TopoMapIdentity, options: LtTopoPlannerConfig },
    ClearObserved { map_id: String, content_epoch: i64, columns: Vec<ObservedClearColumn> },
    PlanGoal {
        goal_epoch: u64, task_id: String, request_id: String, common: PlanCommon,
        goal: LtTopoPose, temporary_overlay: TemporaryOverlay, cancel: Arc<AtomicBool>,
    },
    PlanWaypointChain {
        goal_epoch: u64, task_id: String, request_id: String, common: PlanCommon,
        chunk: Vec<ChunkStep>, failure_policy: i32, temporary_overlay: TemporaryOverlay, cancel: Arc<AtomicBool>,
    },
    PlanQuery { request_id: String, common: PlanCommon, goal: LtTopoPose },
    PlanMultiQuery { request_id: String, common: PlanCommon, waypoints: Vec<[f64; 3]>, optimize_order: bool, closed_loop: bool },
    Shutdown,
}

pub enum PlanWorkerReply {
    Prewarmed { request_id: String, ok: bool, reason: String },
    GoalPlanned { goal_epoch: u64, task_id: String, request_id: String, result: Result<TopoPlanResult, String> },
    ChainPlanned { goal_epoch: u64, task_id: String, request_id: String, result: Result<ChainPlanOutcome, String> },
    QueryPlanned { request_id: String, start: [f64; 3], goal: [f64; 3], result: Result<TopoPlanResult, String> },
    MultiQueryPlanned { request_id: String, start: [f64; 3], result: Result<MultiQueryOutcome, String> },
}

const PLAN_QUERY_BUDGET: Duration = Duration::from_secs(10);
const PLAN_MULTI_QUERY_BUDGET: Duration = Duration::from_secs(20);
const MAX_COALESCED_CLEAR_COLUMNS: usize = 16_384;

#[derive(Default)]
pub(super) struct PlanJobQueue {
    shutdown: bool,
    high: VecDeque<PlanWorkerJob>,
    normal: VecDeque<PlanWorkerJob>,
    clear: Option<(String, i64, Vec<ObservedClearColumn>)>,
}

impl PlanJobQueue {
    fn is_empty(&self) -> bool {
        !self.shutdown && self.high.is_empty() && self.normal.is_empty() && self.clear.is_none()
    }

    pub(super) fn push(&mut self, job: PlanWorkerJob) {
        match job {
            PlanWorkerJob::Shutdown => self.shutdown = true,
            PlanWorkerJob::PlanGoal { .. } | PlanWorkerJob::PlanWaypointChain { .. } => self.high.push_back(job),
            PlanWorkerJob::Prewarm { .. } | PlanWorkerJob::PlanQuery { .. } | PlanWorkerJob::PlanMultiQuery { .. } => {
                self.normal.push_back(job);
            }
            PlanWorkerJob::ClearObserved { map_id, content_epoch, mut columns } => {
                if columns.is_empty() { return; }
                match &mut self.clear {
                    Some((cur_id, cur_epoch, cur_cols)) if *cur_id == map_id && *cur_epoch == content_epoch => {
                        let room = MAX_COALESCED_CLEAR_COLUMNS.saturating_sub(cur_cols.len());
                        if room > 0 {
                            let take = columns.len().min(room);
                            cur_cols.extend(columns.drain(..take));
                        }
                    }
                    slot => {
                        columns.truncate(MAX_COALESCED_CLEAR_COLUMNS);
                        *slot = Some((map_id, content_epoch, columns));
                    }
                }
            }
        }
    }

    pub(super) fn pop_next(&mut self) -> Option<PlanWorkerJob> {
        if self.shutdown {
            self.shutdown = false;
            return Some(PlanWorkerJob::Shutdown);
        }
        if let Some(idx) = self.normal.iter().position(|j| matches!(j, PlanWorkerJob::Prewarm { .. })) {
            return self.normal.remove(idx);
        }
        if let Some((map_id, content_epoch, columns)) = self.clear.take() {
            return Some(PlanWorkerJob::ClearObserved { map_id, content_epoch, columns });
        }
        self.high.pop_front().or_else(|| self.normal.pop_front())
    }
}

pub struct GlobalPlanWorker {
    tx: Sender<PlanWorkerJob>,
    rx: Receiver<PlanWorkerReply>,
    join: Option<JoinHandle<()>>,
}

impl GlobalPlanWorker {
    pub fn spawn(cache_dir: Option<PathBuf>) -> Self {
        let (job_tx, job_rx) = mpsc::channel::<PlanWorkerJob>();
        let (rep_tx, rep_rx) = mpsc::channel::<PlanWorkerReply>();
        let join = thread::spawn(move || {
            let fixed_cache_dir = cache_dir.clone();
            let session = PlannerSession::new(cache_dir);
            let mut pending = PlanJobQueue::default();
            loop {
                if pending.is_empty() {
                    match job_rx.recv() {
                        Ok(job) => pending.push(job),
                        Err(_) => break,
                    }
                }
                while let Ok(job) = job_rx.try_recv() { pending.push(job); }
                let Some(job) = pending.pop_next() else { continue };
                match job {
                    PlanWorkerJob::Prewarm { request_id, map_path, identity, options } => {
                        if fixed_cache_dir.is_none() {
                            session.set_cache_dir(map_path.parent().map(|p| p.join(".nav")));
                        }
                        let (ok, reason) = match session.prepare(&map_path, &identity, &options, || false) {
                            Ok(true) => (true, "prewarmed".to_owned()),
                            Ok(false) => (false, "cancelled".to_owned()),
                            Err(e) => (false, e.0),
                        };
                        let _ = rep_tx.send(PlanWorkerReply::Prewarmed { request_id, ok, reason });
                    }
                    PlanWorkerJob::ClearObserved { map_id, content_epoch, columns } => {
                        let _ = session.clear_observed(&map_id, content_epoch, &columns);
                    }
                    PlanWorkerJob::PlanGoal { goal_epoch, task_id, request_id, common, goal, temporary_overlay, cancel } => {
                        let is_cancelled = || cancel.load(AtomicOrdering::Relaxed);
                        let live_aabbs = sync_and_prepare(&session, &fixed_cache_dir, &common, &is_cancelled);
                        let result = run_common_plan(
                            &session, &common, common.start, goal, common.options, temporary_overlay, &live_aabbs, &is_cancelled,
                        );
                        let _ = rep_tx.send(PlanWorkerReply::GoalPlanned { goal_epoch, task_id, request_id, result });
                    }
                    PlanWorkerJob::PlanQuery { request_id, common, goal } => {
                        let deadline = std::time::Instant::now() + PLAN_QUERY_BUDGET;
                        let is_cancelled = || std::time::Instant::now() >= deadline;
                        let live_aabbs = sync_and_prepare(&session, &fixed_cache_dir, &common, &is_cancelled);
                        let result = if is_cancelled() {
                            Err("plan_query_timeout".to_owned())
                        } else {
                            run_common_plan(
                                &session, &common, common.start, goal, common.options,
                                TemporaryOverlay::default(), &live_aabbs, &is_cancelled,
                            )
                        };
                        let _ = rep_tx.send(PlanWorkerReply::QueryPlanned {
                            request_id,
                            start: [common.start.point.x, common.start.point.y, common.start.point.z],
                            goal: [goal.point.x, goal.point.y, goal.point.z],
                            result,
                        });
                    }
                    PlanWorkerJob::PlanWaypointChain { goal_epoch, task_id, request_id, common, chunk, failure_policy, temporary_overlay, cancel } => {
                        let is_cancelled = || cancel.load(AtomicOrdering::Relaxed);
                        let live_aabbs = sync_and_prepare(&session, &fixed_cache_dir, &common, &is_cancelled);
                        let result = plan_chain_steps(&chunk, failure_policy, common.start, |cur, stitched, step| {
                            if is_cancelled() { return Err(("cancelled".to_owned(), true)); }
                            let mut opts = common.options;
                            let r = step.acceptance_radius_m.clamp(0.05, 5.0);
                            opts.terminal_goal_tolerance_m = r;
                            opts.terminal_goal_xy_tolerance_m = r;
                            match run_common_plan(
                                &session, &common, *cur, topo_pose_opt_yaw(step.xyz, step.yaw),
                                opts, temporary_overlay.clone(), &live_aabbs, &is_cancelled,
                            ) {
                                Ok(pr) if pr.ok && pr.reached_goal && !pr.path.is_empty() => {
                                    let _ = append_stitched_topo_leg(stitched, &pr.path);
                                    let snapped = *stitched.last().unwrap_or(&step.xyz);
                                    *cur = LtTopoPose {
                                        point: LtTopoPoint { x: snapped[0], y: snapped[1], z: snapped[2] },
                                        yaw: step.yaw.unwrap_or(cur.yaw),
                                        has_yaw: u8::from(step.yaw.is_some()),
                                    };
                                    Ok((step.clone(), snapped))
                                }
                                Ok(pr) => Err((topo_plan_failure_reason(&pr, "plan_failed"), false)),
                                Err(e) => Err((e, false)),
                            }
                        });
                        let _ = rep_tx.send(PlanWorkerReply::ChainPlanned { goal_epoch, task_id, request_id, result });
                    }
                    PlanWorkerJob::PlanMultiQuery { request_id, common, waypoints, optimize_order, closed_loop } => {
                        let deadline = std::time::Instant::now() + PLAN_MULTI_QUERY_BUDGET;
                        let is_cancelled = || std::time::Instant::now() >= deadline;
                        let live_aabbs = sync_and_prepare(&session, &fixed_cache_dir, &common, &is_cancelled);
                        let start_xyz = [common.start.point.x, common.start.point.y, common.start.point.z];
                        let outcome = plan_multi_legs(start_xyz, &waypoints, optimize_order, closed_loop, common.start, |cur, stitched, leg_idx, tgt| {
                            let goal = topo_pose_opt_yaw(tgt, None);
                            let leg_res = if is_cancelled() {
                                Err("plan_query_timeout".to_owned())
                            } else {
                                run_common_plan(
                                    &session, &common, *cur, goal, common.options,
                                    TemporaryOverlay::default(), &live_aabbs, &is_cancelled,
                                )
                            };
                            let (reason, start_invalid) = match leg_res {
                                Ok(pr) => {
                                    let bad_start = leg_idx == 0
                                        && (pr.meta.endpoint_failure == lingtu_toponav::planner::LT_TOPO_ENDPOINT_FAIL_START_SNAP
                                            || pr.meta.start_raw_outside_bounds != 0);
                                    if pr.ok && pr.reached_goal && !pr.path.is_empty() {
                                        let res = append_stitched_topo_leg(stitched, &pr.path);
                                        *cur = topo_pose_opt_yaw(*stitched.last().unwrap_or(&tgt), None);
                                        return Ok(res);
                                    }
                                    (topo_plan_failure_reason(&pr, "empty_path"), bad_start)
                                }
                                Err(e) => (e.clone(), leg_idx == 0 && e != "plan_query_timeout"),
                            };
                            *cur = goal;
                            Err(LegStepErr { abort_all: reason == "plan_query_timeout", reason, start_invalid })
                        });
                        let _ = rep_tx.send(PlanWorkerReply::MultiQueryPlanned { request_id, start: start_xyz, result: Ok(outcome) });
                    }
                    PlanWorkerJob::Shutdown => break,
                }
            }
        });
        Self { tx: job_tx, rx: rep_rx, join: Some(join) }
    }

    pub fn submit(&self, job: PlanWorkerJob) -> Result<(), String> {
        self.tx.send(job).map_err(|_| "planner worker disconnected".to_owned())
    }

    pub fn try_recv(&self) -> Option<PlanWorkerReply> { self.rx.try_recv().ok() }
}

impl Drop for GlobalPlanWorker {
    fn drop(&mut self) {
        let _ = self.tx.send(PlanWorkerJob::Shutdown);
        if let Some(j) = self.join.take() { let _ = j.join(); }
    }
}
