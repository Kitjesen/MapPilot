//! Async 3D MLS global planner worker (single-goal, waypoint chain, multi-query).

use super::*;

// ============================================================================
// Async 3D MLS Global Planner Worker
// ============================================================================

use crate::waypoints::{optimize_waypoint_order, ChunkStep};

fn densify_leg_points(raw: &[[f64; 3]], max_step_m: f64) -> Vec<[f64; 3]> {
    if raw.len() < 2 || max_step_m <= 0.05 {
        return raw.to_vec();
    }
    let mut out = Vec::with_capacity(raw.len() * 2);
    out.push(raw[0]);
    for w in raw.windows(2) {
        let a = w[0];
        let b = w[1];
        let dist = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
        if dist > max_step_m {
            let steps = (dist / max_step_m).ceil() as usize;
            for k in 1..steps {
                let t = k as f64 / steps as f64;
                out.push([
                    a[0] + t * (b[0] - a[0]),
                    a[1] + t * (b[1] - a[1]),
                    a[2] + t * (b[2] - a[2]),
                ]);
            }
        }
        out.push(b);
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn run_mls_plan<F: Fn() -> bool>(
    session: &PlannerSession,
    map_path: &Path,
    identity: &MlsMapIdentity,
    req: &MlsPlanRequest,
    no_go: &[LtMlsMetricRegion],
    live_aabbs: &[LtMlsMetricRegion],
    terrain_semantics: Option<&(Arc<CombinedTerrainSemantics>, TerrainCostParams)>,
    is_cancelled: F,
) -> Result<MlsPlanResult, String> {
    let res = match terrain_semantics {
        Some((sem, params)) if !sem.is_empty() => {
            let cost_scale =
                |xyz: [f64; 3]| sem.hazard_footprint_cost_at_surface(xyz, params) as f32;
            session.run_with_live_and_cost_scale(
                map_path,
                identity,
                req,
                no_go,
                live_aabbs,
                Some(&cost_scale),
                is_cancelled,
            )
        }
        _ => session.run_with_live_and_cost_scale(
            map_path,
            identity,
            req,
            no_go,
            live_aabbs,
            None,
            is_cancelled,
        ),
    };
    res.map_err(|e| e.0)
}

pub fn append_stitched_leg(stitched: &mut Vec<[f64; 3]>, leg_pts: &[[f64; 3]]) -> (u32, u32) {
    if leg_pts.is_empty() {
        return (stitched.len() as u32, 0);
    }
    let skip_first = stitched.last().is_some_and(|prev| {
        let first = leg_pts[0];
        (prev[0] - first[0]).hypot(prev[1] - first[1]) < 0.03
            && (prev[2] - first[2]).abs() < 0.03
    });
    let slice = if skip_first && leg_pts.len() > 1 {
        &leg_pts[1..]
    } else {
        leg_pts
    };
    let start_i = stitched.len() as u32;
    stitched.extend_from_slice(slice);
    (start_i, slice.len() as u32)
}

fn append_stitched_mls_leg(stitched: &mut Vec<[f64; 3]>, raw_path: &[LtMlsPose]) -> (u32, u32, f64) {
    let raw_pts: Vec<[f64; 3]> = raw_path
        .iter()
        .map(|p| [p.point.x, p.point.y, p.point.z])
        .collect();
    let leg_pts = densify_leg_points(&raw_pts, 0.50);
    let leg_dist: f64 = leg_pts
        .windows(2)
        .map(|w| {
            let dx = w[1][0] - w[0][0];
            let dy = w[1][1] - w[0][1];
            let dz = w[1][2] - w[0][2];
            (dx * dx + dy * dy + dz * dz).sqrt()
        })
        .sum();
    let (start_i, path_count) = append_stitched_leg(stitched, &leg_pts);
    (start_i, path_count, leg_dist)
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
    Prewarm {
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        options: LtMlsPlannerConfig,
    },
    ClearObserved {
        map_id: String,
        content_epoch: i64,
        columns: Vec<ObservedClearColumn>,
    },
    PlanGoal {
        goal_epoch: u64,
        task_id: String,
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        start: LtMlsPose,
        goal: LtMlsPose,
        options: LtMlsPlannerConfig,
        no_go: Vec<LtMlsMetricRegion>,
        temporary_overlay: TemporaryOverlay,
        live_obstacles: Vec<[f64; 4]>,
        terrain_semantics: Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)>,
        cancel: Arc<AtomicBool>,
    },
    PlanWaypointChain {
        goal_epoch: u64,
        task_id: String,
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        start: LtMlsPose,
        chunk: Vec<ChunkStep>,
        failure_policy: i32,
        base_options: LtMlsPlannerConfig,
        no_go: Vec<LtMlsMetricRegion>,
        temporary_overlay: TemporaryOverlay,
        live_obstacles: Vec<[f64; 4]>,
        terrain_semantics: Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)>,
        cancel: Arc<AtomicBool>,
    },
    PlanQuery {
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        start: LtMlsPose,
        goal: LtMlsPose,
        options: LtMlsPlannerConfig,
        no_go: Vec<LtMlsMetricRegion>,
        live_obstacles: Vec<[f64; 4]>,
        terrain_semantics: Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)>,
    },
    PlanMultiQuery {
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        start: LtMlsPose,
        waypoints: Vec<[f64; 3]>,
        optimize_order: bool,
        closed_loop: bool,
        options: LtMlsPlannerConfig,
        no_go: Vec<LtMlsMetricRegion>,
        live_obstacles: Vec<[f64; 4]>,
        terrain_semantics: Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams)>,
    },
    Shutdown,
}

pub enum PlanWorkerReply {
    Prewarmed {
        request_id: String,
        ok: bool,
        reason: String,
    },
    GoalPlanned {
        goal_epoch: u64,
        task_id: String,
        request_id: String,
        result: Result<MlsPlanResult, String>,
    },
    ChainPlanned {
        goal_epoch: u64,
        task_id: String,
        request_id: String,
        result: Result<ChainPlanOutcome, String>,
    },
    QueryPlanned {
        request_id: String,
        start: [f64; 3],
        goal: [f64; 3],
        result: Result<MlsPlanResult, String>,
    },
    MultiQueryPlanned {
        request_id: String,
        start: [f64; 3],
        result: Result<MultiQueryOutcome, String>,
    },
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
            PlanWorkerJob::PlanGoal { .. } | PlanWorkerJob::PlanWaypointChain { .. } => {
                self.high.push_back(job);
            }
            PlanWorkerJob::Prewarm { .. }
            | PlanWorkerJob::PlanQuery { .. }
            | PlanWorkerJob::PlanMultiQuery { .. } => {
                self.normal.push_back(job);
            }
            PlanWorkerJob::ClearObserved {
                map_id,
                content_epoch,
                mut columns,
            } => {
                if columns.is_empty() {
                    return;
                }
                match &mut self.clear {
                    Some((cur_id, cur_epoch, cur_cols))
                        if *cur_id == map_id && *cur_epoch == content_epoch =>
                    {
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
        // Prepare target map before applying ClearObserved so startup/map-switch
        // clears are not silently dropped before the session loads that map.
        if let Some(idx) = self
            .normal
            .iter()
            .position(|j| matches!(j, PlanWorkerJob::Prewarm { .. }))
        {
            return self.normal.remove(idx);
        }
        // Apply pending ray-cleared static columns before running any replan or query.
        if let Some((map_id, content_epoch, columns)) = self.clear.take() {
            return Some(PlanWorkerJob::ClearObserved {
                map_id,
                content_epoch,
                columns,
            });
        }
        if let Some(job) = self.high.pop_front() {
            return Some(job);
        }
        self.normal.pop_front()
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
        let build_live_aabbs =
            |session: &PlannerSession,
             identity: &MlsMapIdentity,
             start: LtMlsPose,
             options: &LtMlsPlannerConfig,
             live_obstacles: &[[f64; 4]]|
             -> Vec<LtMlsMetricRegion> {
                if live_obstacles.is_empty() {
                    return Vec::new();
                }
                session.filter_live_obstacles_to_aabbs(
                    &identity.map_id,
                    identity.content_epoch,
                    start.point,
                    options,
                    live_obstacles,
                    128,
                )
            };
        let join = thread::spawn(move || {
            let fixed_cache_dir = cache_dir.clone();
            let session = PlannerSession::new(cache_dir);
            let sync_cache_dir = |map_path: &Path| {
                if fixed_cache_dir.is_none() {
                    session.set_cache_dir(map_path.parent().map(|p| p.join(".nav")));
                }
            };
            let mut pending = PlanJobQueue::default();
            loop {
                if pending.is_empty() {
                    match job_rx.recv() {
                        Ok(job) => pending.push(job),
                        Err(_) => break,
                    }
                }
                while let Ok(job) = job_rx.try_recv() {
                    pending.push(job);
                }
                let Some(job) = pending.pop_next() else {
                    continue;
                };
                match job {
                    PlanWorkerJob::Prewarm {
                        request_id,
                        map_path,
                        identity,
                        options,
                    } => {
                        sync_cache_dir(&map_path);
                        let res = session.prepare(&map_path, &identity, &options, || false);
                        let (ok, reason) = match res {
                            Ok(true) => (true, "prewarmed".to_owned()),
                            Ok(false) => (false, "cancelled".to_owned()),
                            Err(e) => (false, e.0),
                        };
                        let _ = rep_tx.send(PlanWorkerReply::Prewarmed {
                            request_id,
                            ok,
                            reason,
                        });
                    }
                    PlanWorkerJob::ClearObserved {
                        map_id,
                        content_epoch,
                        columns,
                    } => {
                        let _ = session.clear_observed(&map_id, content_epoch, &columns);
                    }
                    PlanWorkerJob::PlanGoal {
                        goal_epoch,
                        task_id,
                        request_id,
                        map_path,
                        identity,
                        start,
                        goal,
                        options,
                        no_go,
                        temporary_overlay,
                        live_obstacles,
                        terrain_semantics,
                        cancel,
                    } => {
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, || {
                            cancel.load(AtomicOrdering::Relaxed)
                        });
                        let live_aabbs = build_live_aabbs(
                            &session,
                            &identity,
                            start,
                            &options,
                            &live_obstacles,
                        );
                        let req = MlsPlanRequest {
                            start,
                            goal,
                            options,
                            temporary_overlay,
                        };
                        let result = run_mls_plan(
                            &session,
                            &map_path,
                            &identity,
                            &req,
                            &no_go,
                            &live_aabbs,
                            terrain_semantics.as_ref(),
                            || cancel.load(AtomicOrdering::Relaxed),
                        );
                        let _ = rep_tx.send(PlanWorkerReply::GoalPlanned {
                            goal_epoch,
                            task_id,
                            request_id,
                            result,
                        });
                    }
                    PlanWorkerJob::PlanQuery {
                        request_id,
                        map_path,
                        identity,
                        start,
                        goal,
                        options,
                        no_go,
                        live_obstacles,
                        terrain_semantics,
                    } => {
                        let deadline = std::time::Instant::now() + PLAN_QUERY_BUDGET;
                        let is_cancelled = || std::time::Instant::now() >= deadline;
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, is_cancelled);
                        let result = if is_cancelled() {
                            Err("plan_query_timeout".to_owned())
                        } else {
                            let live_aabbs = build_live_aabbs(
                                &session,
                                &identity,
                                start,
                                &options,
                                &live_obstacles,
                            );
                            let req = MlsPlanRequest {
                                start,
                                goal,
                                options,
                                temporary_overlay: TemporaryOverlay::default(),
                            };
                            run_mls_plan(
                                &session,
                                &map_path,
                                &identity,
                                &req,
                                &no_go,
                                &live_aabbs,
                                terrain_semantics.as_ref(),
                                is_cancelled,
                            )
                        };
                        let _ = rep_tx.send(PlanWorkerReply::QueryPlanned {
                            request_id,
                            start: [start.point.x, start.point.y, start.point.z],
                            goal: [goal.point.x, goal.point.y, goal.point.z],
                            result,
                        });
                    }
                    PlanWorkerJob::PlanWaypointChain {
                        goal_epoch,
                        task_id,
                        request_id,
                        map_path,
                        identity,
                        start,
                        chunk,
                        failure_policy,
                        base_options,
                        no_go,
                        temporary_overlay,
                        live_obstacles,
                        terrain_semantics,
                        cancel,
                    } => {
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &base_options, || {
                            cancel.load(AtomicOrdering::Relaxed)
                        });
                        let live_aabbs = build_live_aabbs(
                            &session,
                            &identity,
                            start,
                            &base_options,
                            &live_obstacles,
                        );
                        let t0 = std::time::Instant::now();
                        let mut cur = start;
                        let mut stitched: Vec<[f64; 3]> = Vec::new();
                        let mut milestones: Vec<ChainMilestone> = Vec::new();
                        let mut skipped: Vec<ChunkStep> = Vec::new();
                        let mut fail_reason: Option<String> = None;
                        let can_skip = failure_policy == enums::WaypointFailurePolicy::SKIP;

                        for (idx, step) in chunk.iter().enumerate() {
                            if cancel.load(AtomicOrdering::Relaxed) {
                                fail_reason = Some("cancelled".to_owned());
                                break;
                            }
                            let mut opts = base_options;
                            let r = step.acceptance_radius_m.clamp(0.05, 5.0);
                            opts.terminal_goal_tolerance_m = r;
                            opts.terminal_goal_xy_tolerance_m = r;
                            let goal = LtMlsPose {
                                point: LtMlsPoint {
                                    x: step.xyz[0],
                                    y: step.xyz[1],
                                    z: step.xyz[2],
                                },
                                yaw: step.yaw.unwrap_or(0.0),
                                has_yaw: u8::from(step.yaw.is_some()),
                            };
                            let req = MlsPlanRequest {
                                start: cur,
                                goal,
                                options: opts,
                                temporary_overlay: temporary_overlay.clone(),
                            };
                            let leg_res = run_mls_plan(
                                &session,
                                &map_path,
                                &identity,
                                &req,
                                &no_go,
                                &live_aabbs,
                                terrain_semantics.as_ref(),
                                || cancel.load(AtomicOrdering::Relaxed),
                            );
                            match leg_res {
                                Ok(pr) if pr.ok && pr.reached_goal && !pr.path.is_empty() => {
                                    let _ = append_stitched_mls_leg(&mut stitched, &pr.path);
                                    let snapped = *stitched.last().unwrap_or(&step.xyz);
                                    milestones.push(ChainMilestone {
                                        step: step.clone(),
                                        path_index: stitched.len().saturating_sub(1),
                                        snapped_xyz: snapped,
                                    });
                                    cur = LtMlsPose {
                                        point: LtMlsPoint {
                                            x: snapped[0],
                                            y: snapped[1],
                                            z: snapped[2],
                                        },
                                        yaw: step.yaw.unwrap_or(cur.yaw),
                                        has_yaw: u8::from(step.yaw.is_some()),
                                    };
                                }
                                Ok(pr) => {
                                    let reason = if !pr.failure_reason.is_empty() {
                                        pr.failure_reason
                                    } else if pr.ok && !pr.reached_goal {
                                        "goal_unreachable".to_owned()
                                    } else {
                                        "plan_failed".to_owned()
                                    };
                                    if can_skip && !step.is_home && idx + 1 < chunk.len() {
                                        skipped.push(step.clone());
                                        continue;
                                    }
                                    if milestones.is_empty() {
                                        fail_reason = Some(reason);
                                    }
                                    break;
                                }
                                Err(e) => {
                                    if can_skip && !step.is_home && idx + 1 < chunk.len() {
                                        skipped.push(step.clone());
                                        continue;
                                    }
                                    if milestones.is_empty() {
                                        fail_reason = Some(e);
                                    }
                                    break;
                                }
                            }
                        }
                        let result = if let Some(err) = fail_reason {
                            Err(err)
                        } else if stitched.is_empty() || milestones.is_empty() {
                            Err("empty_chain_path".to_owned())
                        } else {
                            Ok(ChainPlanOutcome {
                                path: stitched,
                                milestones,
                                skipped,
                                elapsed_ms: t0.elapsed().as_secs_f64() * 1e3,
                            })
                        };
                        let _ = rep_tx.send(PlanWorkerReply::ChainPlanned {
                            goal_epoch,
                            task_id,
                            request_id,
                            result,
                        });
                    }
                    PlanWorkerJob::PlanMultiQuery {
                        request_id,
                        map_path,
                        identity,
                        start,
                        waypoints,
                        optimize_order,
                        closed_loop,
                        options,
                        no_go,
                        live_obstacles,
                        terrain_semantics,
                    } => {
                        let t0 = std::time::Instant::now();
                        let deadline = t0 + PLAN_MULTI_QUERY_BUDGET;
                        let is_cancelled = || std::time::Instant::now() >= deadline;
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, is_cancelled);
                        let live_aabbs = if is_cancelled() {
                            Vec::new()
                        } else {
                            build_live_aabbs(
                                &session,
                                &identity,
                                start,
                                &options,
                                &live_obstacles,
                            )
                        };
                        let start_xyz = [start.point.x, start.point.y, start.point.z];
                        let order: Vec<usize> = if optimize_order && waypoints.len() >= 2 {
                            optimize_waypoint_order(start_xyz, &waypoints, closed_loop)
                        } else {
                            (0..waypoints.len()).collect()
                        };
                        let mut targets: Vec<[f64; 3]> =
                            order.iter().map(|&i| waypoints[i]).collect();
                        if closed_loop && !targets.is_empty() {
                            targets.push(start_xyz);
                        }
                        let mut cur = start;
                        let mut stitched: Vec<[f64; 3]> = Vec::new();
                        let mut legs: Vec<msg::MultiPlanLeg> = Vec::with_capacity(targets.len());
                        let mut all_feasible = !targets.is_empty();
                        let mut start_valid = true;
                        let mut first_fail_reason = String::new();
                        let mut total_distance_m = 0.0;

                        for (leg_idx, tgt) in targets.iter().enumerate() {
                            if is_cancelled() {
                                all_feasible = false;
                                if first_fail_reason.is_empty() {
                                    first_fail_reason = format!("leg_{leg_idx}:plan_query_timeout");
                                }
                                legs.push(msg::MultiPlanLeg {
                                    leg_index: leg_idx as u32,
                                    feasible: false,
                                    reason: "plan_query_timeout".to_owned(),
                                    distance_m: 0.0,
                                    path_start_index: stitched.len() as u32,
                                    path_count: 0,
                                });
                                break;
                            }
                            let goal = LtMlsPose {
                                point: LtMlsPoint {
                                    x: tgt[0],
                                    y: tgt[1],
                                    z: tgt[2],
                                },
                                yaw: 0.0,
                                has_yaw: 0,
                            };
                            let req = MlsPlanRequest {
                                start: cur,
                                goal,
                                options,
                                temporary_overlay: TemporaryOverlay::default(),
                            };
                            let leg_res = run_mls_plan(
                                &session,
                                &map_path,
                                &identity,
                                &req,
                                &no_go,
                                &live_aabbs,
                                terrain_semantics.as_ref(),
                                is_cancelled,
                            );
                            match leg_res {
                                Ok(pr) => {
                                    if leg_idx == 0 {
                                        start_valid = pr.meta.endpoint_failure
                                            != lingtu_mls_core::planner::LT_MLS_ENDPOINT_FAIL_START_SNAP
                                            && pr.meta.start_raw_outside_bounds == 0;
                                    }
                                    let ok = pr.ok && pr.reached_goal && !pr.path.is_empty();
                                    if ok {
                                        let (start_i, path_count, leg_dist) =
                                            append_stitched_mls_leg(&mut stitched, &pr.path);
                                        total_distance_m += leg_dist;
                                        legs.push(msg::MultiPlanLeg {
                                            leg_index: leg_idx as u32,
                                            feasible: true,
                                            reason: "ok".to_owned(),
                                            distance_m: leg_dist,
                                            path_start_index: start_i,
                                            path_count,
                                        });
                                        let snapped = *stitched.last().unwrap_or(tgt);
                                        cur = LtMlsPose {
                                            point: LtMlsPoint {
                                                x: snapped[0],
                                                y: snapped[1],
                                                z: snapped[2],
                                            },
                                            yaw: 0.0,
                                            has_yaw: 0,
                                        };
                                    } else {
                                        all_feasible = false;
                                        let reason = if !pr.failure_reason.is_empty() {
                                            pr.failure_reason
                                        } else if pr.ok && !pr.reached_goal {
                                            "goal_unreachable".to_owned()
                                        } else {
                                            "empty_path".to_owned()
                                        };
                                        if first_fail_reason.is_empty() {
                                            first_fail_reason = format!("leg_{leg_idx}:{reason}");
                                        }
                                        legs.push(msg::MultiPlanLeg {
                                            leg_index: leg_idx as u32,
                                            feasible: false,
                                            reason,
                                            distance_m: 0.0,
                                            path_start_index: stitched.len() as u32,
                                            path_count: 0,
                                        });
                                        cur = goal;
                                    }
                                }
                                Err(e) => {
                                    all_feasible = false;
                                    if leg_idx == 0 {
                                        start_valid = false;
                                    }
                                    if first_fail_reason.is_empty() {
                                        first_fail_reason = format!("leg_{leg_idx}:{e}");
                                    }
                                    legs.push(msg::MultiPlanLeg {
                                        leg_index: leg_idx as u32,
                                        feasible: false,
                                        reason: e,
                                        distance_m: 0.0,
                                        path_start_index: stitched.len() as u32,
                                        path_count: 0,
                                    });
                                    cur = goal;
                                }
                            }
                        }

                        let outcome = MultiQueryOutcome {
                            feasible: all_feasible,
                            start_valid,
                            reason: if all_feasible {
                                "ok".to_owned()
                            } else if first_fail_reason.is_empty() {
                                "empty_waypoints".to_owned()
                            } else {
                                first_fail_reason
                            },
                            elapsed_ms: t0.elapsed().as_secs_f64() * 1e3,
                            total_distance_m,
                            ordered_indices: order.into_iter().map(|i| i as u32).collect(),
                            legs,
                            path: stitched,
                        };
                        let _ = rep_tx.send(PlanWorkerReply::MultiQueryPlanned {
                            request_id,
                            start: start_xyz,
                            result: Ok(outcome),
                        });
                    }
                    PlanWorkerJob::Shutdown => break,
                }
            }
        });
        Self {
            tx: job_tx,
            rx: rep_rx,
            join: Some(join),
        }
    }

    pub fn submit(&self, job: PlanWorkerJob) -> Result<(), String> {
        self.tx
            .send(job)
            .map_err(|_| "planner worker disconnected".to_owned())
    }

    pub fn try_recv(&self) -> Option<PlanWorkerReply> {
        self.rx.try_recv().ok()
    }
}

impl Drop for GlobalPlanWorker {
    fn drop(&mut self) {
        let _ = self.tx.send(PlanWorkerJob::Shutdown);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}
