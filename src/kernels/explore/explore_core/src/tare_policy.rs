use std::collections::HashSet;
use std::f64::consts::PI;
use std::hash::{BuildHasher, Hasher};
use std::time::{Duration, Instant};

use crate::frontier::{
    cell_to_world, has_free_line_of_sight, mix64, world_to_cell, FrontierCache, GridView,
    LtExploreCell, LtExplorePose2D, CELL_UNKNOWN,
};
use crate::keypose_graph::{KeyposeGraph, LtExploreKeyposeConfig};

const GEOMETRY_TOLERANCE: f64 = 1e-9;

// Fast deterministic non-cryptographic hasher for u64 grid keys (zero external crates).
#[derive(Clone, Default)]
struct U64IdentityHasher(u64);

impl Hasher for U64IdentityHasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.0
    }
    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        let mut h = self.0;
        for &b in bytes {
            h = h.wrapping_mul(0x9e37_79b9_7f4a_7c15).wrapping_add(b as u64);
        }
        self.0 = h;
    }
    #[inline]
    fn write_u64(&mut self, i: u64) {
        self.0 = mix64(i);
    }
}

#[derive(Clone, Copy, Default)]
struct U64BuildHasher;

impl BuildHasher for U64BuildHasher {
    type Hasher = U64IdentityHasher;
    #[inline]
    fn build_hasher(&self) -> Self::Hasher {
        U64IdentityHasher(0)
    }
}

type FastU64Set = HashSet<u64, U64BuildHasher>;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtExploreTareConfig {
    pub min_frontier_size: i32,
    pub sensor_range_m: f64,
    pub sensor_horizontal_fov_rad: f64,
    pub sensor_yaw_offset_rad: f64,
    pub candidate_radius_m: f64,
    pub min_goal_distance_m: f64,
    pub novelty_radius_m: f64,
    pub max_candidates: i32,
    pub coverage_resolution_m: f64,
    pub local_route_radius_m: f64,
    pub return_home_distance_m: f64,
    pub keypose_min_distance_m: f64,
    pub keypose_connect_distance_m: f64,
    pub gain_weight: f64,
    pub travel_weight: f64,
    pub momentum_weight: f64,
    pub directed_progress_weight: f64,
    pub revisit_weight: f64,
    pub max_plan_time_ms: f64,
    pub route_2opt_iterations: i32,
    pub max_grid_cells: usize,
    pub max_frontier_cells: usize,
    pub max_frontier_clusters: usize,
    pub max_coverage_cells: usize,
    pub max_known_map_candidate_samples: usize,
    pub max_known_map_gain_checks_per_candidate: usize,
    pub max_known_map_visibility_checks: usize,
    pub max_keyposes: usize,
    pub max_keypose_edges: usize,
    pub max_keypose_neighbor_links: usize,
    pub max_route_targets: usize,
    pub known_map_require_line_of_sight: u8,
    pub return_home_when_done: u8,
}

impl Default for LtExploreTareConfig {
    fn default() -> Self {
        Self {
            min_frontier_size: 3,
            sensor_range_m: 5.0,
            sensor_horizontal_fov_rad: 2.0 * PI,
            sensor_yaw_offset_rad: 0.0,
            candidate_radius_m: 2.5,
            min_goal_distance_m: 0.8,
            novelty_radius_m: 1.0,
            max_candidates: 16,
            coverage_resolution_m: 0.5,
            local_route_radius_m: 12.0,
            return_home_distance_m: 0.75,
            keypose_min_distance_m: 0.75,
            keypose_connect_distance_m: 6.0,
            gain_weight: 1.0,
            travel_weight: 0.20,
            momentum_weight: 2.0,
            directed_progress_weight: 4.0,
            revisit_weight: 3.0,
            max_plan_time_ms: 100.0,
            route_2opt_iterations: 4,
            max_grid_cells: 1_000_000,
            max_frontier_cells: 200_000,
            max_frontier_clusters: 512,
            max_coverage_cells: 500_000,
            max_known_map_candidate_samples: 128,
            max_known_map_gain_checks_per_candidate: 2048,
            max_known_map_visibility_checks: 20_000,
            max_keyposes: 4096,
            max_keypose_edges: 16384,
            max_keypose_neighbor_links: 6,
            max_route_targets: 32,
            known_map_require_line_of_sight: 1,
            return_home_when_done: 1,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtExploreCandidate {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
    pub score: f64,
    pub distance_m: f64,
    pub frontier_size: i32,
    pub covered_frontier_cells: i32,
    pub route_cost_m: f64,
    pub revisit_penalty: f64,
    pub cluster_id: u64,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ExploreMapIdentity {
    pub frame_id: String,
    pub session_id: String,
    pub map_id: String,
    pub map_content_epoch: i64,
    pub reset_epoch: u64,
    pub generation: u64,
    pub live: bool,
}

impl ExploreMapIdentity {
    pub fn valid(&self) -> bool {
        if self.frame_id.is_empty() || self.reset_epoch == 0 || self.generation == 0 {
            return false;
        }
        if self.live {
            !self.session_id.is_empty()
        } else {
            !self.map_id.is_empty() && self.map_content_epoch > 0
        }
    }

    pub fn same_source(&self, other: &Self) -> bool {
        self.frame_id == other.frame_id
            && self.session_id == other.session_id
            && self.map_id == other.map_id
            && self.map_content_epoch == other.map_content_epoch
            && self.live == other.live
    }
}

#[derive(Clone, Copy, Debug)]
pub struct DirectedTarget {
    pub x: f64,
    pub y: f64,
}

pub struct ExploreInput<'a> {
    pub exploration_grid: GridView<'a>,
    pub live_observation_grid: Option<GridView<'a>>,
    pub robot_pose: LtExplorePose2D,
    pub visited_goals: &'a [LtExplorePose2D],
    pub stamp_s: f64,
    pub map_frame: &'a str,
    pub directed_target: Option<DirectedTarget>,
    pub directed_intent_revision: u64,
    pub map: ExploreMapIdentity,
}

#[derive(Clone, Debug)]
pub struct ExploreDiagnostics {
    pub phase: &'static str,
    pub frame_id: String,
    pub session_id: String,
    pub map_id: String,
    pub map_content_epoch: i64,
    pub reset_epoch: u64,
    pub generation: u64,
    pub accepted_generation: u64,
    pub accepted_intent_revision: u64,
    pub reachable_free_cells: usize,
    pub frontier_cells: usize,
    pub frontier_clusters: usize,
    pub keypose_nodes: usize,
    pub keypose_edges: usize,
    pub covered_cells: usize,
    pub covered_reachable_cells: usize,
    pub uncovered_reachable_cells: usize,
    pub route_targets: usize,
    pub reset_count: usize,
    pub coverage_ratio: f64,
    pub route_length_m: f64,
    pub planning_time_ms: f64,
    pub state_committed: bool,
}

impl Default for ExploreDiagnostics {
    fn default() -> Self {
        Self {
            phase: "idle",
            frame_id: String::new(),
            session_id: String::new(),
            map_id: String::new(),
            map_content_epoch: 0,
            reset_epoch: 0,
            generation: 0,
            accepted_generation: 0,
            accepted_intent_revision: 0,
            reachable_free_cells: 0,
            frontier_cells: 0,
            frontier_clusters: 0,
            keypose_nodes: 0,
            keypose_edges: 0,
            covered_cells: 0,
            covered_reachable_cells: 0,
            uncovered_reachable_cells: 0,
            route_targets: 0,
            reset_count: 0,
            coverage_ratio: 0.0,
            route_length_m: 0.0,
            planning_time_ms: 0.0,
            state_committed: false,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct ExploreDecision {
    pub has_goal: bool,
    pub done: bool,
    pub goal_x: f64,
    pub goal_y: f64,
    pub goal_z: f64,
    pub goal_yaw: f64,
    pub reason: &'static str,
    pub candidates: Vec<LtExploreCandidate>,
    pub route: Vec<LtExplorePose2D>,
    pub diagnostics: ExploreDiagnostics,
}

#[inline]
pub(crate) fn angle_delta(lhs: f64, rhs: f64) -> f64 {
    let mut delta = (lhs - rhs + PI) % (2.0 * PI);
    if delta < 0.0 {
        delta += 2.0 * PI;
    }
    delta - PI
}

#[inline]
fn pose_distance(lhs: LtExplorePose2D, rhs: LtExplorePose2D) -> f64 {
    (lhs.x - rhs.x).hypot(lhs.y - rhs.y)
}

#[inline]
fn finite_pose(pose: LtExplorePose2D) -> bool {
    pose.x.is_finite() && pose.y.is_finite() && pose.yaw.is_finite()
}

#[inline]
fn finite_directed_target(target: DirectedTarget) -> bool {
    target.x.is_finite() && target.y.is_finite()
}

#[inline]
fn directed_progress_to_target(
    robot: LtExplorePose2D,
    target: DirectedTarget,
    candidate_x: f64,
    candidate_y: f64,
    minimum_scale_m: f64,
) -> f64 {
    let robot_distance = (target.x - robot.x).hypot(target.y - robot.y);
    let candidate_distance = (target.x - candidate_x).hypot(target.y - candidate_y);
    let scale = robot_distance.max(minimum_scale_m);
    ((robot_distance - candidate_distance) / scale).clamp(-1.0, 1.0)
}

#[inline]
fn coverage_key(x: f64, y: f64, resolution_m: f64) -> u64 {
    let qx = (x / resolution_m).floor() as i64;
    let qy = (y / resolution_m).floor() as i64;
    (((qx as u32) as u64) << 32) | ((qy as u32) as u64)
}

#[inline]
fn known_coverage_key(row: i32, col: i32) -> u64 {
    (((row as u32) as u64) << 32) | ((col as u32) as u64)
}

#[inline]
fn recently_visited(x: f64, y: f64, visited: &[LtExplorePose2D], radius_m: f64) -> bool {
    if visited.is_empty() || radius_m <= 0.0 {
        return false;
    }
    let radius_sq = radius_m * radius_m;
    let radius_sq_lo = radius_sq * (1.0 - 1e-12);
    let radius_sq_hi = radius_sq * (1.0 + 1e-12);
    for pose in visited {
        let dx = x - pose.x;
        let dy = y - pose.y;
        let d2 = dx * dx + dy * dy;
        if d2 < radius_sq_lo {
            return true;
        }
        if d2 <= radius_sq_hi && dx.hypot(dy) < radius_m {
            return true;
        }
    }
    false
}

struct ObserverFovContext {
    observer: LtExplorePose2D,
    range_sq: f64,
    sensor_yaw: f64,
    half_fov: f64,
    cos_yaw: f64,
    sin_yaw: f64,
    cos_half_fov: f64,
    cos_half_fov_sq: f64,
    full_fov: bool,
    require_los: bool,
}

impl ObserverFovContext {
    fn new(observer: LtExplorePose2D, config: &LtExploreTareConfig) -> Self {
        let sensor_yaw = observer.yaw + config.sensor_yaw_offset_rad;
        let half_fov = config.sensor_horizontal_fov_rad * 0.5 + GEOMETRY_TOLERANCE;
        let cos_half_fov = half_fov.cos();
        Self {
            observer,
            range_sq: config.sensor_range_m * config.sensor_range_m,
            sensor_yaw,
            half_fov,
            cos_yaw: sensor_yaw.cos(),
            sin_yaw: sensor_yaw.sin(),
            cos_half_fov,
            cos_half_fov_sq: cos_half_fov * cos_half_fov,
            full_fov: config.sensor_horizontal_fov_rad >= 2.0 * PI - GEOMETRY_TOLERANCE
                || half_fov >= PI,
            require_los: config.known_map_require_line_of_sight != 0,
        }
    }

    #[inline]
    fn within_fov(&self, dx: f64, dy: f64, d2: f64) -> bool {
        if self.full_fov || d2 <= GEOMETRY_TOLERANCE {
            return true;
        }
        let dot = dx * self.cos_yaw + dy * self.sin_yaw;
        let band = 1e-12 * d2;
        if self.cos_half_fov >= 0.0 {
            if dot < 0.0 {
                if dot * dot > band || self.cos_half_fov > 2e-6 {
                    return false;
                }
            } else {
                let diff = dot * dot - self.cos_half_fov_sq * d2;
                if diff > band {
                    return true;
                }
                if diff < -band {
                    return false;
                }
            }
        } else if dot >= 0.0 {
            if dot * dot > band || self.cos_half_fov < -2e-6 {
                return true;
            }
        } else {
            let diff = dot * dot - self.cos_half_fov_sq * d2;
            if diff < -band {
                return true;
            }
            if diff > band {
                return false;
            }
        }
        angle_delta(dy.atan2(dx), self.sensor_yaw).abs() <= self.half_fov
    }

    #[inline]
    fn cell_visible(&self, grid: &GridView<'_>, row: i32, col: i32) -> bool {
        let (x, y) = cell_to_world(grid, row, col);
        let dx = x - self.observer.x;
        let dy = y - self.observer.y;
        let distance_squared = dx * dx + dy * dy;
        if distance_squared > self.range_sq || !self.within_fov(dx, dy, distance_squared) {
            return false;
        }
        if !self.require_los {
            return true;
        }
        has_free_line_of_sight(
            grid,
            self.observer,
            LtExplorePose2D { x, y, yaw: 0.0 },
        )
    }
}

struct CoverageChanges<'a> {
    accepted: &'a FastU64Set,
    reset: bool,
    added: FastU64Set,
}

impl<'a> CoverageChanges<'a> {
    fn new(accepted: &'a FastU64Set, reset: bool) -> Self {
        Self {
            accepted,
            reset,
            added: FastU64Set::default(),
        }
    }

    #[inline]
    fn contains(&self, key: u64) -> bool {
        self.added.contains(&key) || (!self.reset && self.accepted.contains(&key))
    }

    #[inline]
    fn size(&self) -> usize {
        (if self.reset { 0 } else { self.accepted.len() }) + self.added.len()
    }

    #[inline]
    fn record(&mut self, key: u64, max_cells: usize) -> bool {
        if self.contains(key) {
            return true;
        }
        if self.size() >= max_cells {
            return false;
        }
        self.added.insert(key);
        true
    }

    fn into_added(self) -> (bool, FastU64Set) {
        (self.reset, self.added)
    }
}

fn route_length(robot: LtExplorePose2D, route: &[LtExplorePose2D]) -> f64 {
    let mut length = 0.0;
    let mut current = robot;
    for &target in route {
        length += pose_distance(current, target);
        current = target;
    }
    length
}

fn build_route_order(
    candidates: &[LtExploreCandidate],
    config: &LtExploreTareConfig,
) -> (Vec<usize>, bool) {
    let mut pool = Vec::with_capacity(candidates.len());
    for (index, candidate) in candidates.iter().enumerate() {
        if candidate.route_cost_m <= config.local_route_radius_m {
            pool.push(index);
        }
    }
    let local_phase = !pool.is_empty();
    if pool.is_empty() {
        for index in 0..candidates.len() {
            pool.push(index);
        }
    }
    if pool.len() > config.max_route_targets {
        pool.truncate(config.max_route_targets);
    }
    if pool.is_empty() {
        return (Vec::new(), local_phase);
    }

    let mut order = Vec::with_capacity(pool.len());
    order.push(pool.remove(0));
    while !pool.is_empty() {
        let current = candidates[*order.last().unwrap()];
        let mut best_pos = 0;
        let mut best_cost = f64::INFINITY;
        for (pos, &idx) in pool.iter().enumerate() {
            let cand = candidates[idx];
            let dist = (cand.x - current.x).hypot(cand.y - current.y);
            let cost = dist - 0.02 * cand.score.max(0.0);
            if pos == 0 || cost < best_cost {
                best_cost = cost;
                best_pos = pos;
            }
        }
        order.push(pool.remove(best_pos));
    }

    let segment_cost = |lhs: usize, rhs: usize| -> f64 {
        (candidates[lhs].x - candidates[rhs].x).hypot(candidates[lhs].y - candidates[rhs].y)
    };
    let max_iters = config.route_2opt_iterations.max(0) as usize;
    for _ in 0..max_iters {
        if order.len() <= 3 {
            break;
        }
        let mut improved = false;
        for first in 1..(order.len() - 2) {
            for second in (first + 1)..(order.len() - 1) {
                let before = segment_cost(order[first - 1], order[first])
                    + segment_cost(order[second], order[second + 1]);
                let after = segment_cost(order[first - 1], order[second])
                    + segment_cost(order[first], order[second + 1]);
                if after + 1e-6 < before {
                    order[first..=second].reverse();
                    improved = true;
                }
            }
        }
        if !improved {
            break;
        }
    }

    (order, local_phase)
}

struct CachedFrontierCell {
    x: f64,
    y: f64,
    covered: bool,
}

enum KeyposeWork<'a> {
    Borrowed(&'a KeyposeGraph),
    Owned(KeyposeGraph),
}

impl<'a> KeyposeWork<'a> {
    #[inline]
    fn as_ref(&self) -> &KeyposeGraph {
        match self {
            Self::Borrowed(g) => g,
            Self::Owned(g) => g,
        }
    }
}

pub struct TarePolicy {
    config: LtExploreTareConfig,
    keyposes: KeyposeGraph,
    frontier_cache: FrontierCache,
    identity: Option<ExploreMapIdentity>,
    coverage: FastU64Set,
    selected_goals: Vec<LtExplorePose2D>,
    accepted_generation: u64,
    accepted_intent_revision: u64,
    reset_count: usize,
    last: ExploreDiagnostics,
}

impl TarePolicy {
    pub fn validate_config(config: &LtExploreTareConfig) -> Result<LtExploreKeyposeConfig, &'static str> {
        let keypose_cfg = LtExploreKeyposeConfig {
            min_node_distance_m: config.keypose_min_distance_m,
            connect_distance_m: config.keypose_connect_distance_m,
            max_nodes: config.max_keyposes,
            max_edges: config.max_keypose_edges,
            max_neighbor_links: config.max_keypose_neighbor_links,
        };
        KeyposeGraph::validate_config(&keypose_cfg)?;
        if config.min_frontier_size < 1
            || !config.sensor_range_m.is_finite()
            || !(config.sensor_range_m > 0.0)
            || !config.sensor_horizontal_fov_rad.is_finite()
            || !(config.sensor_horizontal_fov_rad > 0.0)
            || config.sensor_horizontal_fov_rad > 2.0 * PI
            || !config.sensor_yaw_offset_rad.is_finite()
            || !(config.candidate_radius_m > 0.0)
            || !(config.min_goal_distance_m >= 0.0)
            || !(config.novelty_radius_m >= 0.0)
            || !config.directed_progress_weight.is_finite()
            || config.directed_progress_weight < 0.0
            || !(config.local_route_radius_m > 0.0)
            || !(config.return_home_distance_m >= 0.0)
            || !(config.coverage_resolution_m > 0.0)
            || !(config.max_plan_time_ms > 0.0)
            || config.max_candidates < 1
            || config.max_grid_cells == 0
            || config.max_frontier_cells == 0
            || config.max_frontier_clusters == 0
            || config.max_coverage_cells == 0
            || config.max_known_map_candidate_samples == 0
            || config.max_known_map_gain_checks_per_candidate == 0
            || config.max_known_map_visibility_checks == 0
            || config.max_route_targets == 0
        {
            return Err("invalid TARE policy configuration");
        }
        Ok(keypose_cfg)
    }

    pub fn new(config: LtExploreTareConfig) -> Result<Self, &'static str> {
        let keypose_cfg = Self::validate_config(&config)?;
        let keyposes = KeyposeGraph::new(keypose_cfg)?;
        Ok(Self {
            config,
            keyposes,
            frontier_cache: FrontierCache::new(),
            identity: None,
            coverage: FastU64Set::default(),
            selected_goals: Vec::new(),
            accepted_generation: 0,
            accepted_intent_revision: 0,
            reset_count: 0,
            last: ExploreDiagnostics::default(),
        })
    }

    pub fn configure(&mut self, config: LtExploreTareConfig) -> Result<(), &'static str> {
        let keypose_cfg = Self::validate_config(&config)?;
        self.keyposes = KeyposeGraph::new(keypose_cfg)?;
        self.config = config;
        self.reset();
        Ok(())
    }

    pub fn name() -> &'static str {
        "tare_hierarchical"
    }

    pub fn reset(&mut self) {
        self.identity = None;
        self.accepted_generation = 0;
        self.accepted_intent_revision = 0;
        self.coverage.clear();
        self.selected_goals.clear();
        self.keyposes.reset();
        self.frontier_cache.clear();
        self.reset_count += 1;
        self.last = ExploreDiagnostics {
            reset_count: self.reset_count,
            ..ExploreDiagnostics::default()
        };
    }

    pub fn diagnostics(&self) -> &ExploreDiagnostics {
        &self.last
    }

    pub fn plan<F>(&mut self, input: &ExploreInput<'_>, mut external_cancel: F) -> ExploreDecision
    where
        F: FnMut() -> bool,
    {
        let started = Instant::now();
        let budget = Duration::try_from_secs_f64((self.config.max_plan_time_ms * 1e-3).max(0.0))
            .unwrap_or_else(|_| Duration::from_secs(3600));
        let deadline = started.checked_add(budget);
        let mut cancelled = || {
            external_cancel() || deadline.is_some_and(|dl| Instant::now() >= dl)
        };

        let mut decision = ExploreDecision::default();
        decision.diagnostics.frame_id = input.map.frame_id.clone();
        decision.diagnostics.session_id = input.map.session_id.clone();
        decision.diagnostics.map_id = input.map.map_id.clone();
        decision.diagnostics.map_content_epoch = input.map.map_content_epoch;
        decision.diagnostics.reset_epoch = input.map.reset_epoch;
        decision.diagnostics.generation = input.map.generation;
        decision.diagnostics.accepted_generation = self.accepted_generation;
        decision.diagnostics.accepted_intent_revision = self.accepted_intent_revision;
        decision.diagnostics.reset_count = self.reset_count;

        let finish_without_commit = |mut decision: ExploreDecision, reason: &'static str| {
            decision.reason = reason;
            decision.diagnostics.phase = "rejected";
            decision.diagnostics.planning_time_ms = started.elapsed().as_secs_f64() * 1000.0;
            decision
        };

        if !input.map.valid() {
            return finish_without_commit(decision, "invalid_map_identity");
        }
        if input.map_frame.is_empty() || input.map_frame != input.map.frame_id {
            return finish_without_commit(decision, "map_frame_mismatch");
        }
        if !self.frontier_cache.matches_validated_grid(&input.exploration_grid)
            && !input.exploration_grid.contract_valid()
        {
            return finish_without_commit(decision, "invalid_grid_contract");
        }
        if input.exploration_grid.cells.len() > self.config.max_grid_cells {
            return finish_without_commit(decision, "resource_limit_grid_cells");
        }
        if !input.map.live {
            if let Some(obs) = &input.live_observation_grid {
                if !obs.contract_valid() {
                    return finish_without_commit(decision, "invalid_observation_grid_contract");
                }
                if obs.cells.len() > self.config.max_grid_cells {
                    return finish_without_commit(
                        decision,
                        "resource_limit_observation_grid_cells",
                    );
                }
            }
        }
        if !finite_pose(input.robot_pose) || !input.stamp_s.is_finite() || input.stamp_s < 0.0 {
            return finish_without_commit(decision, "invalid_robot_pose_or_stamp");
        }
        if let Some(target) = input.directed_target {
            if !finite_directed_target(target) {
                return finish_without_commit(decision, "invalid_directed_target");
            }
        }
        if cancelled() {
            return finish_without_commit(decision, "cancelled");
        }

        let mut reset = false;
        match &self.identity {
            None => reset = true,
            Some(prev) if !prev.same_source(&input.map) => reset = true,
            Some(prev) if input.map.reset_epoch < prev.reset_epoch => {
                return finish_without_commit(decision, "stale_reset_epoch");
            }
            Some(prev) if input.map.reset_epoch > prev.reset_epoch => {
                reset = true;
            }
            Some(_)
                if input.map.generation < self.accepted_generation
                    || (input.map.generation == self.accepted_generation
                        && input.directed_intent_revision == self.accepted_intent_revision) =>
            {
                return finish_without_commit(decision, "stale_map_generation");
            }
            Some(_) => {}
        }

        let mut keyposes = if reset {
            KeyposeWork::Owned(
                KeyposeGraph::new(self.keyposes.config()).expect("validated keypose config"),
            )
        } else if self.keyposes.would_add_node(input.robot_pose) {
            KeyposeWork::Owned(self.keyposes.clone())
        } else {
            KeyposeWork::Borrowed(&self.keyposes)
        };
        let active_selected_goals: &[LtExplorePose2D] = if reset {
            &[]
        } else {
            &self.selected_goals
        };
        let mut pushed_goal: Option<LtExplorePose2D> = None;
        let reset_count = self.reset_count + usize::from(reset);
        let mut coverage = CoverageChanges::new(&self.coverage, reset);

        let analysis = self.frontier_cache.analyze(
            &input.exploration_grid,
            input.robot_pose,
            self.config.min_frontier_size,
            self.config.max_frontier_cells,
            self.config.max_frontier_clusters,
            &mut cancelled,
        );
        decision.diagnostics.reachable_free_cells = analysis.reachable_free_cells;
        decision.diagnostics.frontier_cells = analysis.frontier_cells;
        decision.diagnostics.frontier_clusters = analysis.clusters.len();
        if !analysis.valid {
            let reason = if analysis.reason.is_empty() {
                "frontier_analysis_failed"
            } else {
                analysis.reason
            };
            return finish_without_commit(decision, reason);
        }

        if let KeyposeWork::Owned(ref mut kp) = keyposes {
            if let Err(keypose_reason) = kp.update(
                input.robot_pose,
                &input.exploration_grid,
                input.map.generation,
                &mut cancelled,
            ) {
                let reason = if keypose_reason.is_empty() {
                    "keypose_update_failed"
                } else {
                    keypose_reason
                };
                return finish_without_commit(decision, reason);
            }
        } else if cancelled() {
            return finish_without_commit(decision, "cancelled");
        }

        let grid = &input.exploration_grid;
        let mut known_coverage_complete = false;
        if !input.map.live {
            if let Some(observation) = &input.live_observation_grid {
                for row in 0..grid.height {
                    for col in 0..grid.width {
                        let position = grid.index(row, col);
                        if analysis.reachable[position] == 0 {
                            continue;
                        }
                        let (x, y) = cell_to_world(grid, row, col);
                        let Some(obs_cell) = world_to_cell(observation, x, y) else {
                            continue;
                        };
                        if observation.at(obs_cell.row, obs_cell.col) == CELL_UNKNOWN {
                            continue;
                        }
                        if !coverage.record(
                            known_coverage_key(row, col),
                            self.config.max_coverage_cells,
                        ) {
                            return finish_without_commit(decision, "resource_limit_coverage_cells");
                        }
                    }
                    if (row & 31) == 0 && cancelled() {
                        return finish_without_commit(decision, "cancelled");
                    }
                }
            } else {
                if !coverage.record(
                    known_coverage_key(analysis.robot_cell.row, analysis.robot_cell.col),
                    self.config.max_coverage_cells,
                ) {
                    return finish_without_commit(decision, "resource_limit_coverage_cells");
                }
                let max_span = grid.width.max(grid.height) as f64;
                let sensor_radius_cells = (self.config.sensor_range_m / grid.resolution)
                    .ceil()
                    .min(max_span)
                    .max(1.0) as i32;
                let min_row = (analysis.robot_cell.row - sensor_radius_cells).max(0);
                let max_row = (analysis.robot_cell.row + sensor_radius_cells).min(grid.height - 1);
                let min_col = (analysis.robot_cell.col - sensor_radius_cells).max(0);
                let max_col = (analysis.robot_cell.col + sensor_radius_cells).min(grid.width - 1);
                let sensor_rows = (max_row - min_row + 1) as usize;
                let sensor_cols = (max_col - min_col + 1) as usize;
                let sensor_area = sensor_rows * sensor_cols;
                let visibility_stride = sensor_area
                    .div_ceil(self.config.max_known_map_visibility_checks)
                    .max(1);
                let visibility_offset =
                    (mix64(input.map.generation) as usize) % visibility_stride;
                let robot_fov = ObserverFovContext::new(input.robot_pose, &self.config);
                let mut visibility_iterations: usize = 0;
                let mut flat = visibility_offset;
                while flat < sensor_area {
                    let row = min_row + (flat / sensor_cols) as i32;
                    let col = min_col + (flat % sensor_cols) as i32;
                    let position = grid.index(row, col);
                    if analysis.reachable[position] != 0
                        && robot_fov.cell_visible(grid, row, col)
                        && !coverage.record(
                            known_coverage_key(row, col),
                            self.config.max_coverage_cells,
                        )
                    {
                        return finish_without_commit(decision, "resource_limit_coverage_cells");
                    }
                    visibility_iterations += 1;
                    if (visibility_iterations & 1023) == 0 && cancelled() {
                        return finish_without_commit(decision, "cancelled");
                    }
                    flat += visibility_stride;
                }
            }

            let mut covered_reachable: usize = 0;
            for row in 0..grid.height {
                for col in 0..grid.width {
                    let position = grid.index(row, col);
                    if analysis.reachable[position] != 0
                        && coverage.contains(known_coverage_key(row, col))
                    {
                        covered_reachable += 1;
                    }
                }
                if (row & 63) == 0 && cancelled() {
                    return finish_without_commit(decision, "cancelled");
                }
            }
            decision.diagnostics.covered_reachable_cells = covered_reachable;
            decision.diagnostics.uncovered_reachable_cells =
                analysis.reachable_free_cells - covered_reachable;
            decision.diagnostics.coverage_ratio = if analysis.reachable_free_cells == 0 {
                1.0
            } else {
                (covered_reachable as f64) / (analysis.reachable_free_cells as f64)
            };
            known_coverage_complete = decision.diagnostics.uncovered_reachable_cells == 0;
        }

        let mut candidates = Vec::with_capacity(if input.map.live {
            analysis.clusters.len()
        } else {
            self.config.max_known_map_candidate_samples
        });
        let mut cluster_cells: Vec<CachedFrontierCell> = Vec::new();
        let max_span = grid.width.max(grid.height) as f64;
        let radius_cells = (self.config.candidate_radius_m / grid.resolution)
            .ceil()
            .min(max_span)
            .max(1.0) as i32;
        let sensor_range_squared = self.config.sensor_range_m * self.config.sensor_range_m;

        if input.map.live {
            let sensor_range = self.config.sensor_range_m;
            let (robot_sin_yaw, robot_cos_yaw) = input.robot_pose.yaw.sin_cos();
            for cluster in &analysis.clusters {
                cluster_cells.clear();
                cluster_cells.reserve(cluster.cells.len());
                let mut min_fx = f64::INFINITY;
                let mut max_fx = f64::NEG_INFINITY;
                let mut min_fy = f64::INFINITY;
                let mut max_fy = f64::NEG_INFINITY;
                let mut total_covered: i32 = 0;
                for &frontier_cell in &cluster.cells {
                    let (frontier_x, frontier_y) =
                        cell_to_world(grid, frontier_cell.row, frontier_cell.col);
                    min_fx = min_fx.min(frontier_x);
                    max_fx = max_fx.max(frontier_x);
                    min_fy = min_fy.min(frontier_y);
                    max_fy = max_fy.max(frontier_y);
                    let covered = coverage.contains(coverage_key(
                        frontier_x,
                        frontier_y,
                        self.config.coverage_resolution_m,
                    ));
                    if covered {
                        total_covered += 1;
                    }
                    cluster_cells.push(CachedFrontierCell {
                        x: frontier_x,
                        y: frontier_y,
                        covered,
                    });
                }
                // Sort cluster cells along their longer axis so each candidate only visits
                // the slice within `+-sensor_range` on that axis.
                let sort_by_x = (max_fx - min_fx) >= (max_fy - min_fy);
                if sort_by_x {
                    cluster_cells.sort_unstable_by(|a, b| a.x.total_cmp(&b.x));
                } else {
                    cluster_cells.sort_unstable_by(|a, b| a.y.total_cmp(&b.y));
                }
                let total_cluster_cells = cluster_cells.len() as i32;
                let (centroid_x, centroid_y) =
                    cell_to_world(grid, cluster.centroid.row, cluster.centroid.col);
                let mut found = false;
                let mut best = LtExploreCandidate::default();
                let min_row = (cluster.centroid.row - radius_cells).max(0);
                let max_row = (cluster.centroid.row + radius_cells).min(grid.height - 1);
                let min_col = (cluster.centroid.col - radius_cells).max(0);
                let max_col = (cluster.centroid.col + radius_cells).min(grid.width - 1);
                for row in min_row..=max_row {
                    let (_, y) = cell_to_world(grid, row, min_col);
                    let near_dy = (min_fy - y).max(0.0).max(y - max_fy);
                    if near_dy * near_dy > sensor_range_squared {
                        continue;
                    }
                    let y_slice = if !sort_by_x {
                        let lo = cluster_cells.partition_point(|c| c.y < y - sensor_range);
                        let hi = cluster_cells.partition_point(|c| c.y <= y + sensor_range);
                        &cluster_cells[lo..hi]
                    } else {
                        &cluster_cells[..]
                    };
                    if y_slice.is_empty() {
                        continue;
                    }
                    let far_dy = (y - min_fy).abs().max((max_fy - y).abs());
                    let far_dy_sq = far_dy * far_dy;
                    let near_dy_sq = near_dy * near_dy;
                    let row_off = (row as usize) * (grid.width as usize);
                    for col in min_col..=max_col {
                        let position = row_off + (col as usize);
                        let route_cost = analysis.travel_distance_m[position];
                        if analysis.reachable[position] == 0
                            || !route_cost.is_finite()
                            || route_cost < self.config.min_goal_distance_m
                        {
                            continue;
                        }
                        let x = grid.origin_x + (col as f64 + 0.5) * grid.resolution;
                        if recently_visited(x, y, input.visited_goals, self.config.novelty_radius_m)
                            || recently_visited(
                                x,
                                y,
                                active_selected_goals,
                                self.config.novelty_radius_m,
                            )
                        {
                            continue;
                        }

                        // Exact O(1) AABB reject/accept against sensor circle before slice scan.
                        let near_dx = (min_fx - x).max(0.0).max(x - max_fx);
                        if near_dx * near_dx + near_dy_sq > sensor_range_squared {
                            continue;
                        }
                        let far_dx = (x - min_fx).abs().max((max_fx - x).abs());
                        let (visible_frontier, already_covered) =
                            if far_dx * far_dx + far_dy_sq <= sensor_range_squared {
                                (total_cluster_cells, total_covered)
                            } else {
                                let slice = if sort_by_x {
                                    let lo = y_slice.partition_point(|c| c.x < x - sensor_range);
                                    let hi = y_slice.partition_point(|c| c.x <= x + sensor_range);
                                    &y_slice[lo..hi]
                                } else {
                                    y_slice
                                };
                                if total_covered == 0 {
                                    let mut vis: i32 = 0;
                                    for frontier_cell in slice {
                                        let dx = frontier_cell.x - x;
                                        let dy = frontier_cell.y - y;
                                        if dx * dx + dy * dy <= sensor_range_squared {
                                            vis += 1;
                                        }
                                    }
                                    (vis, 0)
                                } else {
                                    let mut vis: i32 = 0;
                                    let mut cov: i32 = 0;
                                    for frontier_cell in slice {
                                        let dx = frontier_cell.x - x;
                                        let dy = frontier_cell.y - y;
                                        if dx * dx + dy * dy <= sensor_range_squared {
                                            vis += 1;
                                            if frontier_cell.covered {
                                                cov += 1;
                                            }
                                        }
                                    }
                                    (vis, cov)
                                }
                            };
                        if visible_frontier <= 0 {
                            continue;
                        }

                        let rdx = x - input.robot_pose.x;
                        let rdy = y - input.robot_pose.y;
                        let dist_m = rdx.hypot(rdy);
                        let cos_delta = if dist_m > 0.0 {
                            ((rdx * robot_cos_yaw + rdy * robot_sin_yaw) / dist_m).clamp(-1.0, 1.0)
                        } else {
                            robot_cos_yaw
                        };
                        let momentum = (1.0 + cos_delta) * 0.5;
                        let revisit_penalty =
                            (already_covered as f64) / (visible_frontier as f64);
                        let gain = (visible_frontier - already_covered) as f64;
                        let mut score = self.config.gain_weight * gain
                            - self.config.travel_weight * route_cost
                            + self.config.momentum_weight * momentum
                            - self.config.revisit_weight * revisit_penalty;
                        if let Some(target) = input.directed_target {
                            if self.config.directed_progress_weight > 0.0 {
                                score += self.config.directed_progress_weight
                                    * directed_progress_to_target(
                                        input.robot_pose,
                                        target,
                                        x,
                                        y,
                                        grid.resolution,
                                    );
                            }
                        }

                        if !found || score > best.score {
                            best = LtExploreCandidate {
                                x,
                                y,
                                z: 0.0,
                                yaw: (centroid_y - y).atan2(centroid_x - x),
                                score,
                                distance_m: dist_m,
                                frontier_size: cluster.cells.len() as i32,
                                covered_frontier_cells: visible_frontier,
                                route_cost_m: route_cost,
                                revisit_penalty,
                                cluster_id: cluster.id,
                            };
                            found = true;
                        }
                    }
                }
                if found {
                    candidates.push(best);
                }
                if cancelled() {
                    return finish_without_commit(decision, "cancelled");
                }
            }
        } else if !known_coverage_complete {
            let mut viewpoint_samples =
                Vec::with_capacity(self.config.max_known_map_candidate_samples);
            let mut eligible_viewpoints: usize = 0;
            for row in 0..grid.height {
                for col in 0..grid.width {
                    let position = grid.index(row, col);
                    if analysis.reachable[position] == 0
                        || coverage.contains(known_coverage_key(row, col))
                        || !analysis.travel_distance_m[position].is_finite()
                        || analysis.travel_distance_m[position] < self.config.min_goal_distance_m
                    {
                        continue;
                    }
                    eligible_viewpoints += 1;
                    if viewpoint_samples.len() < self.config.max_known_map_candidate_samples {
                        viewpoint_samples.push(LtExploreCell { row, col });
                        continue;
                    }
                    let sample_hash = mix64((position as u64) ^ input.map.generation);
                    let replacement = (sample_hash % (eligible_viewpoints as u64)) as usize;
                    if replacement < viewpoint_samples.len() {
                        viewpoint_samples[replacement] = LtExploreCell { row, col };
                    }
                }
                if (row & 31) == 0 && cancelled() {
                    return finish_without_commit(decision, "cancelled");
                }
            }

            let gain_radius_cells = (self.config.sensor_range_m / grid.resolution)
                .ceil()
                .min(max_span)
                .max(1.0) as i32;
            for sample in viewpoint_samples {
                let sample_position = grid.index(sample.row, sample.col);
                let (x, y) = cell_to_world(grid, sample.row, sample.col);
                if recently_visited(x, y, input.visited_goals, self.config.novelty_radius_m)
                    || recently_visited(
                        x,
                        y,
                        active_selected_goals,
                        self.config.novelty_radius_m,
                    )
                {
                    continue;
                }
                let heading = (y - input.robot_pose.y).atan2(x - input.robot_pose.x);
                let viewpoint = LtExplorePose2D { x, y, yaw: heading };
                let viewpoint_fov = ObserverFovContext::new(viewpoint, &self.config);
                let min_gain_row = (sample.row - gain_radius_cells).max(0);
                let max_gain_row = (sample.row + gain_radius_cells).min(grid.height - 1);
                let min_gain_col = (sample.col - gain_radius_cells).max(0);
                let max_gain_col = (sample.col + gain_radius_cells).min(grid.width - 1);
                let gain_rows = (max_gain_row - min_gain_row + 1) as usize;
                let gain_cols = (max_gain_col - min_gain_col + 1) as usize;
                let gain_area = gain_rows * gain_cols;
                let gain_stride = gain_area
                    .div_ceil(self.config.max_known_map_gain_checks_per_candidate)
                    .max(1);
                let gain_offset =
                    (mix64((sample_position as u64) ^ input.map.generation) as usize) % gain_stride;
                let mut visible_uncovered: i32 = 1;
                let mut gain_iterations: usize = 0;
                let mut flat = gain_offset;
                while flat < gain_area {
                    let row = min_gain_row + (flat / gain_cols) as i32;
                    let col = min_gain_col + (flat % gain_cols) as i32;
                    if row != sample.row || col != sample.col {
                        let position = grid.index(row, col);
                        if analysis.reachable[position] != 0
                            && !coverage.contains(known_coverage_key(row, col))
                            && viewpoint_fov.cell_visible(grid, row, col)
                        {
                            visible_uncovered += 1;
                        }
                        gain_iterations += 1;
                        if (gain_iterations & 255) == 0 && cancelled() {
                            return finish_without_commit(decision, "cancelled");
                        }
                    }
                    flat += gain_stride;
                }

                let route_cost = analysis.travel_distance_m[sample_position];
                let momentum = (1.0 + angle_delta(heading, input.robot_pose.yaw).cos()) * 0.5;
                let mut score = self.config.gain_weight * (visible_uncovered as f64)
                    - self.config.travel_weight * route_cost
                    + self.config.momentum_weight * momentum;
                if let Some(target) = input.directed_target {
                    if self.config.directed_progress_weight > 0.0 {
                        score += self.config.directed_progress_weight
                            * directed_progress_to_target(
                                input.robot_pose,
                                target,
                                x,
                                y,
                                grid.resolution,
                            );
                    }
                }

                candidates.push(LtExploreCandidate {
                    x,
                    y,
                    z: 0.0,
                    yaw: heading,
                    score,
                    distance_m: (x - input.robot_pose.x).hypot(y - input.robot_pose.y),
                    frontier_size: visible_uncovered,
                    covered_frontier_cells: 0,
                    route_cost_m: route_cost,
                    revisit_penalty: 0.0,
                    cluster_id: known_coverage_key(sample.row, sample.col),
                });
                if cancelled() {
                    return finish_without_commit(decision, "cancelled");
                }
            }
        }

        candidates.sort_by(|lhs, rhs| {
            if lhs.score != rhs.score {
                rhs.score.total_cmp(&lhs.score)
            } else if lhs.route_cost_m != rhs.route_cost_m {
                lhs.route_cost_m.total_cmp(&rhs.route_cost_m)
            } else {
                lhs.cluster_id.cmp(&rhs.cluster_id)
            }
        });
        candidates.truncate(self.config.max_candidates as usize);
        decision.candidates = candidates.clone();

        let exploration_complete = if input.map.live {
            analysis.clusters.is_empty()
        } else {
            known_coverage_complete
        };
        if exploration_complete {
            let home = keyposes.as_ref().home();
            if self.config.return_home_when_done == 0
                || home.is_none()
                || pose_distance(input.robot_pose, home.unwrap())
                    <= self.config.return_home_distance_m
            {
                decision.done = true;
                decision.reason = "exploration_complete";
                decision.diagnostics.phase = "complete";
            } else {
                decision.route = keyposes.as_ref().route_home();
                if decision.route.len() < 2 {
                    return finish_without_commit(decision, "return_route_unavailable");
                }
                let skip_r = 0.35_f64.max(
                    self.config
                        .return_home_distance_m
                        .min(self.config.min_goal_distance_m),
                );
                let target_wp = decision
                    .route
                    .iter()
                    .skip(1)
                    .find(|wp| pose_distance(input.robot_pose, **wp) > skip_r)
                    .copied()
                    .unwrap_or(*decision.route.last().unwrap());
                decision.has_goal = true;
                decision.goal_x = target_wp.x;
                decision.goal_y = target_wp.y;
                decision.goal_z = 0.0;
                decision.goal_yaw = target_wp.yaw;
                decision.reason = "returning_home";
                decision.diagnostics.phase = "return_home";
            }
        } else if candidates.is_empty() {
            decision.reason = "no_reachable_viewpoint";
            decision.diagnostics.phase = "blocked";
        } else {
            let (order, local_phase) = build_route_order(&candidates, &self.config);
            for index in order {
                decision.route.push(LtExplorePose2D {
                    x: candidates[index].x,
                    y: candidates[index].y,
                    yaw: candidates[index].yaw,
                });
            }
            if decision.route.is_empty() {
                return finish_without_commit(decision, "route_construction_failed");
            }
            decision.has_goal = true;
            decision.goal_x = decision.route[0].x;
            decision.goal_y = decision.route[0].y;
            decision.goal_z = 0.0;
            decision.goal_yaw = decision.route[0].yaw;
            decision.reason = if local_phase {
                "selected_local_coverage"
            } else {
                "selected_global_route"
            };
            decision.diagnostics.phase = if local_phase {
                "local_coverage"
            } else {
                "global_route"
            };
            pushed_goal = Some(decision.route[0]);
        }

        if input.map.live {
            let cover_radius_cells = (self.config.sensor_range_m / grid.resolution)
                .ceil()
                .min(max_span)
                .max(1.0) as i32
                + 1;
            let min_row = (analysis.robot_cell.row - cover_radius_cells).max(0);
            let max_row = (analysis.robot_cell.row + cover_radius_cells).min(grid.height - 1);
            let min_col = (analysis.robot_cell.col - cover_radius_cells).max(0);
            let max_col = (analysis.robot_cell.col + cover_radius_cells).min(grid.width - 1);
            let range_sq_lo = sensor_range_squared * (1.0 - 1e-12);
            let range_sq_hi = sensor_range_squared * (1.0 + 1e-12);
            for row in min_row..=max_row {
                for col in min_col..=max_col {
                    let position = grid.index(row, col);
                    if analysis.reachable[position] == 0 {
                        continue;
                    }
                    let (x, y) = cell_to_world(grid, row, col);
                    let dx = x - input.robot_pose.x;
                    let dy = y - input.robot_pose.y;
                    let d2 = dx * dx + dy * dy;
                    if d2 > range_sq_hi
                        || (d2 > range_sq_lo && dx.hypot(dy) > self.config.sensor_range_m)
                    {
                        continue;
                    }
                    let key = coverage_key(x, y, self.config.coverage_resolution_m);
                    if !coverage.record(key, self.config.max_coverage_cells) {
                        return finish_without_commit(decision, "resource_limit_coverage_cells");
                    }
                }
                if (row & 31) == 0 && cancelled() {
                    return finish_without_commit(decision, "cancelled");
                }
            }
        }

        let graph_stats = keyposes.as_ref().stats();
        decision.diagnostics.keypose_nodes = graph_stats.nodes;
        decision.diagnostics.keypose_edges = graph_stats.edges;
        decision.diagnostics.covered_cells = coverage.size();
        decision.diagnostics.route_targets = decision.route.len();
        decision.diagnostics.route_length_m = route_length(input.robot_pose, &decision.route);
        decision.diagnostics.reset_count = reset_count;
        decision.diagnostics.accepted_generation = input.map.generation;
        decision.diagnostics.accepted_intent_revision = input.directed_intent_revision;
        decision.diagnostics.state_committed = true;
        decision.diagnostics.planning_time_ms = started.elapsed().as_secs_f64() * 1000.0;

        let (should_reset_cov, added_cov) = coverage.into_added();
        if should_reset_cov {
            self.coverage.clear();
        }
        self.coverage.reserve(added_cov.len());
        for key in added_cov {
            self.coverage.insert(key);
        }
        if let KeyposeWork::Owned(kp) = keyposes {
            self.keyposes = kp;
        }
        self.identity = Some(input.map.clone());
        if reset {
            self.selected_goals.clear();
        }
        if let Some(goal) = pushed_goal {
            self.selected_goals.push(goal);
            let max_history = self.config.max_route_targets.saturating_mul(8);
            if self.selected_goals.len() > max_history {
                let excess = self.selected_goals.len() - max_history;
                self.selected_goals.drain(0..excess);
            }
        }
        self.accepted_generation = input.map.generation;
        self.accepted_intent_revision = input.directed_intent_revision;
        self.reset_count = reset_count;
        self.last = decision.diagnostics.clone();
        decision
    }
}
