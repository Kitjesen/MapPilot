use std::collections::HashSet;
use std::f64::consts::PI;
use std::hash::{BuildHasher, Hasher};
use std::time::{Duration, Instant};

use crate::frontier::{
    cell_to_world, has_free_line_of_sight, has_free_line_of_sight_cells, mix64, world_to_cell,
    FrontierCache, GridView, LtExploreCell, LtExplorePose2D, CELL_OCCUPIED, CELL_UNKNOWN,
};
use crate::keypose_graph::{KeyposeGraph, LtExploreKeyposeConfig};
use crate::surface3d::{
    align_stair_pose, analyze_surfaces_3d, build_surface_columns, filter_same_floor_first,
    has_surface_los, LtExplorePose3D, SurfaceAnalysis3D, SurfaceNode3D, SAME_FLOOR_DZ_M,
    SURFACE_FLAG_FRONTIER, SURFACE_FLAG_STAIR,
};

const GEOMETRY_TOLERANCE: f64 = 1e-9;
const DEFAULT_SURFACE_RISK_LIMIT: u8 = 68;
const DEFAULT_SURFACE_MAX_STEP_M: f64 = 0.28;
const VERTICAL_CLIMB_WEIGHT: f64 = 1.5;
pub const DEFAULT_SEGMENT_MAX_DISTANCE_M: f64 = 12.0;

/// Keep single-hop 3D surface path targets safely below `navd`'s `segment_max_distance_m`
/// contract even on switchback staircases where straight-line distance is much shorter.
#[inline]
pub fn max_3d_segment_path_m(segment_max_distance_m: f64) -> f64 {
    let hi = (segment_max_distance_m * 0.85).max(0.2);
    let lo = 1.5_f64.min(hi);
    (segment_max_distance_m - 2.0).clamp(lo, hi)
}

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
    pub surface_max_step_m: f64,
    pub segment_max_distance_m: f64,
    pub known_map_require_line_of_sight: u8,
    pub return_home_when_done: u8,
    pub surface_risk_limit: u8,
    pub same_floor_first: u8,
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
            max_grid_cells: 16_777_216,
            max_frontier_cells: 200_000,
            max_frontier_clusters: 512,
            max_coverage_cells: 500_000,
            max_known_map_candidate_samples: 128,
            max_known_map_gain_checks_per_candidate: 2048,
            max_known_map_visibility_checks: 20_000,
            max_keyposes: 4096,
            max_keypose_edges: 32768,
            max_keypose_neighbor_links: 6,
            max_route_targets: 32,
            surface_max_step_m: DEFAULT_SURFACE_MAX_STEP_M,
            segment_max_distance_m: DEFAULT_SEGMENT_MAX_DISTANCE_M,
            known_map_require_line_of_sight: 1,
            return_home_when_done: 1,
            surface_risk_limit: DEFAULT_SURFACE_RISK_LIMIT,
            same_floor_first: 1,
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
    pub robot_z: f64,
    pub surfaces_3d: &'a [SurfaceNode3D],
    pub visited_goals: &'a [LtExplorePose3D],
    pub failed_goals: &'a [LtExplorePose3D],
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
    pub far_goal: Option<LtExplorePose3D>,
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
    let step_distance = (candidate_x - robot.x).hypot(candidate_y - robot.y);
    let progress_m = robot_distance - candidate_distance;
    // Distance-independent alignment keeps long-range checkpoints effective (e.g. 500 m+),
    // while local reach rewards deeper forward steps and penalizes overshooting close targets.
    let alignment = (progress_m / step_distance.max(minimum_scale_m)).clamp(-1.0, 1.0);
    let reach_scale = robot_distance.min(10.0).max(minimum_scale_m);
    let reach = (progress_m / reach_scale).clamp(-1.0, 1.0);
    0.6 * alignment + 0.4 * reach
}

#[inline]
fn effective_frontier_gain(unvisited_cells: f64, resolution_m: f64) -> f64 {
    2.0 * (unvisited_cells.max(0.0) * resolution_m).ln_1p()
}

#[inline]
fn effective_area_gain(uncovered_cells: f64, stride: usize, resolution_m: f64) -> f64 {
    2.0 * (uncovered_cells.max(0.0) * (stride as f64) * resolution_m * resolution_m).ln_1p()
}

#[inline(always)]
fn fast_floor_i64(x: f64) -> i64 {
    let i = x as i64;
    i - i64::from(x < (i as f64))
}

#[inline]
fn coverage_key(x: f64, y: f64, resolution_m: f64) -> u64 {
    let qx = fast_floor_i64(x / resolution_m);
    let qy = fast_floor_i64(y / resolution_m);
    (((qx as u32) as u64) << 32) | ((qy as u32) as u64)
}

// 3D coverage key uses 0.9 m half-shifted vertical bands so 0.0 / 1.8 / 3.6 m floors
// sit centered (+-0.45 m drift margin) and mid-stair steps occupy separate bands.
#[inline]
fn coverage_key_3d(x: f64, y: f64, z: f64, resolution_m: f64) -> u64 {
    let qx = fast_floor_i64(x / resolution_m);
    let qy = fast_floor_i64(y / resolution_m);
    let qz = fast_floor_i64((z + 0.45) / 0.9);
    mix64(qx as u64) ^ mix64((qy as u64).rotate_left(21)) ^ mix64((qz as u64).rotate_left(42))
}

#[inline]
fn pose_dist_3d(lhs: LtExplorePose3D, rhs: LtExplorePose3D) -> f64 {
    (lhs.x - rhs.x).hypot(lhs.y - rhs.y).hypot(lhs.z - rhs.z)
}

#[inline]
fn recently_visited_3d(
    x: f64,
    y: f64,
    z: f64,
    visited: &[LtExplorePose3D],
    radius_m: f64,
) -> bool {
    if visited.is_empty() || radius_m <= 0.0 {
        return false;
    }
    let r_sq = radius_m * radius_m;
    for pose in visited {
        if (z - pose.z).abs() > SAME_FLOOR_DZ_M {
            continue;
        }
        let dx = x - pose.x;
        let dy = y - pose.y;
        if dx * dx + dy * dy < r_sq {
            return true;
        }
    }
    false
}

fn visited_with_surface_los(
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    grid: &GridView<'_>,
    centroid_idx: usize,
    visited: &[LtExplorePose3D],
    radius_m: f64,
    risk_limit: u8,
    max_step_m: f64,
) -> bool {
    if visited.is_empty() || radius_m <= 0.0 {
        return false;
    }
    let cn = nodes[centroid_idx];
    let (cx, cy) = cell_to_world(grid, cn.row, cn.col);
    let cz = f64::from(cn.z_m);
    let r_sq = radius_m * radius_m;
    let w = grid.width as usize;
    for pose in visited {
        if (cz - pose.z).abs() > SAME_FLOOR_DZ_M {
            continue;
        }
        let dx = cx - pose.x;
        let dy = cy - pose.y;
        if dx * dx + dy * dy >= r_sq {
            continue;
        }
        let Some(vc) = world_to_cell(grid, pose.x, pose.y) else {
            continue;
        };
        let mut best_vi: Option<(f64, usize)> = None;
        for &vi in &cols[(vc.row as usize) * w + (vc.col as usize)] {
            let vn = nodes[vi];
            if vn.terrain_cost > risk_limit {
                continue;
            }
            let dz = (f64::from(vn.z_m) - pose.z).abs();
            if dz <= SAME_FLOOR_DZ_M && best_vi.is_none_or(|(bd, _)| dz < bd) {
                best_vi = Some((dz, vi));
            }
        }
        if let Some((_, vi)) = best_vi {
            if has_surface_los(nodes, cols, grid, vi, centroid_idx, risk_limit, max_step_m) {
                return true;
            }
        }
    }
    false
}

#[inline]
fn known_coverage_key(row: i32, col: i32) -> u64 {
    (((row as u32) as u64) << 32) | ((col as u32) as u64)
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
    robot_pose: LtExplorePose2D,
    grid: &GridView<'_>,
    keyposes: &KeyposeGraph,
    use_3d: bool,
    has_directed_target: bool,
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
    let k = pool.len();
    if k <= 1 {
        return (pool, local_phase);
    }

    // Wall-aware symmetric distance matrix between pooled candidates:
    // direct free-space LOS uses Euclidean distance; blocked pairs use KeyposeGraph
    // geodesic distance bounded above by the collision-free detour via the robot.
    let poses: Vec<LtExplorePose2D> = pool
        .iter()
        .map(|&idx| LtExplorePose2D {
            x: candidates[idx].x,
            y: candidates[idx].y,
            yaw: candidates[idx].yaw,
        })
        .collect();
    let mut pair_cost = vec![0.0_f64; k * k];
    let mut anchors: Option<Vec<Option<(usize, f64)>>> = None;
    let mut kp_dists: Vec<Option<Vec<f64>>> = vec![None; k];
    let use_keyposes = keyposes.stats().nodes >= 2;

    for i in 0..k {
        for j in (i + 1)..k {
            let euclid_xy = (poses[i].x - poses[j].x).hypot(poses[i].y - poses[j].y);
            let dz = if use_3d {
                (candidates[pool[i]].z - candidates[pool[j]].z).abs()
            } else {
                0.0
            };
            let euclid_3d = euclid_xy.hypot(dz) + VERTICAL_CLIMB_WEIGHT * dz;
            let same_layer = !use_3d || dz <= SAME_FLOOR_DZ_M;
            let cost = if same_layer && has_free_line_of_sight(grid, poses[i], poses[j]) {
                euclid_3d
            } else {
                let mut est = (candidates[pool[i]].route_cost_m + candidates[pool[j]].route_cost_m)
                    .max(euclid_3d);
                if use_keyposes {
                    let anc = anchors.get_or_insert_with(|| {
                        pool.iter()
                            .enumerate()
                            .map(|(slot, &idx)| {
                                if use_3d {
                                    keyposes.nearest_node_3d(
                                        LtExplorePose3D {
                                            x: candidates[idx].x,
                                            y: candidates[idx].y,
                                            z: candidates[idx].z,
                                            yaw: candidates[idx].yaw,
                                        },
                                        grid,
                                    )
                                } else {
                                    keyposes.nearest_visible_node(poses[slot], grid)
                                }
                            })
                            .collect()
                    });
                    if let (Some((ni, di)), Some((nj, dj))) = (anc[i], anc[j]) {
                        let dists = kp_dists[i]
                            .get_or_insert_with(|| keyposes.shortest_distances_from(ni));
                        let kp_d = dists[nj];
                        if kp_d.is_finite() {
                            est = est.min((di + kp_d + dj).max(euclid_3d));
                        }
                    }
                }
                est
            };
            pair_cost[i * k + j] = cost;
            pair_cost[j * k + i] = cost;
        }
    }

    let (robot_sin, robot_cos) = robot_pose.yaw.sin_cos();
    let start_cost: Vec<f64> = pool
        .iter()
        .map(|&idx| {
            let cand = candidates[idx];
            let rdx = cand.x - robot_pose.x;
            let rdy = cand.y - robot_pose.y;
            let dist_m = rdx.hypot(rdy);
            let cos_delta = if dist_m > 1e-6 {
                ((rdx * robot_cos + rdy * robot_sin) / dist_m).clamp(-1.0, 1.0)
            } else {
                1.0
            };
            let turn_m = if config.momentum_weight > 0.0 {
                (1.0 - (1.0 + cos_delta) * 0.5) * (0.5 * config.momentum_weight).min(1.5)
            } else {
                0.0
            };
            let revisit_m = if config.revisit_weight > 0.0 {
                cand.revisit_penalty * (0.5 * config.revisit_weight).min(2.0)
            } else {
                0.0
            };
            let gain_tie_m = 0.05 * cand.score.max(0.0).min(20.0);
            cand.route_cost_m + turn_m + revisit_m - gain_tie_m
        })
        .collect();

    let lock_first = has_directed_target || !(config.travel_weight > 0.0);
    let max_iters = config.route_2opt_iterations.max(0) as usize;
    let start_count = if lock_first { 1 } else { k };

    let mut best_order: Vec<usize> = Vec::new();
    let mut best_total = f64::INFINITY;
    let mut visited_slot = vec![false; k];
    let mut order = Vec::with_capacity(k);

    for start_slot in 0..start_count {
        visited_slot.fill(false);
        order.clear();
        order.push(start_slot);
        visited_slot[start_slot] = true;
        while order.len() < k {
            let cur = *order.last().unwrap();
            let mut next_slot = 0;
            let mut next_cost = f64::INFINITY;
            for slot in 0..k {
                if visited_slot[slot] {
                    continue;
                }
                let cost = pair_cost[cur * k + slot];
                if cost < next_cost {
                    next_cost = cost;
                    next_slot = slot;
                }
            }
            order.push(next_slot);
            visited_slot[next_slot] = true;
        }

        // Open-end 2-opt: optimizes the full path from virtual depot (robot) unless
        // directed exploration locks the top candidate as order[0].
        let first_min = usize::from(lock_first);
        for _ in 0..max_iters {
            let mut improved = false;
            for first in first_min..(k - 1) {
                for second in (first + 1)..k {
                    let prev_before = if first == 0 {
                        start_cost[order[0]]
                    } else {
                        pair_cost[order[first - 1] * k + order[first]]
                    };
                    let prev_after = if first == 0 {
                        start_cost[order[second]]
                    } else {
                        pair_cost[order[first - 1] * k + order[second]]
                    };
                    let next_before = if second + 1 == k {
                        0.0
                    } else {
                        pair_cost[order[second] * k + order[second + 1]]
                    };
                    let next_after = if second + 1 == k {
                        0.0
                    } else {
                        pair_cost[order[first] * k + order[second + 1]]
                    };
                    if prev_after + next_after + 1e-6 < prev_before + next_before {
                        order[first..=second].reverse();
                        improved = true;
                    }
                }
            }
            if !improved {
                break;
            }
        }

        let mut total = start_cost[order[0]];
        for w in order.windows(2) {
            total += pair_cost[w[0] * k + w[1]];
        }
        if best_order.is_empty() || total + 1e-6 < best_total {
            best_total = total;
            best_order.clone_from(&order);
        }
    }

    (best_order.into_iter().map(|s| pool[s]).collect(), local_phase)
}

struct CachedFrontierCell {
    x: f64,
    y: f64,
    row: i32,
    col: i32,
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

#[derive(Clone, Copy, Debug)]
struct GlobalFrontier {
    pose: LtExplorePose3D,
    anchor_node: usize,
    frontier_size: i32,
    seen_gen: u64,
}

pub const MAX_GLOBAL_FRONTIERS: usize = 1024;

#[inline]
fn in_window_interior(grid: &GridView<'_>, x: f64, y: f64, margin_m: f64) -> bool {
    let min_x = grid.origin_x + margin_m;
    let max_x = grid.origin_x + (grid.width as f64) * grid.resolution - margin_m;
    let min_y = grid.origin_y + margin_m;
    let max_y = grid.origin_y + (grid.height as f64) * grid.resolution - margin_m;
    x >= min_x && x <= max_x && y >= min_y && y <= max_y
}

fn surface_3d_locally_reachable(
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    surf: &SurfaceAnalysis3D,
    grid: &GridView<'_>,
    x: f64,
    y: f64,
    z: f64,
    radius_m: f64,
) -> bool {
    let Some(center) = world_to_cell(grid, x, y) else {
        return false;
    };
    let r_cells = (radius_m / grid.resolution).ceil().max(1.0) as i32;
    let r_sq = radius_m * radius_m;
    let w = grid.width as usize;
    let min_r = (center.row - r_cells).max(0);
    let max_r = (center.row + r_cells).min(grid.height - 1);
    let min_c = (center.col - r_cells).max(0);
    let max_c = (center.col + r_cells).min(grid.width - 1);
    for row in min_r..=max_r {
        for col in min_c..=max_c {
            let (wx, wy) = cell_to_world(grid, row, col);
            let dx = wx - x;
            let dy = wy - y;
            if dx * dx + dy * dy > r_sq {
                continue;
            }
            for &ni in &cols[(row as usize) * w + (col as usize)] {
                if surf.travel_m[ni].is_finite()
                    && (f64::from(nodes[ni].z_m) - z).abs() <= SAME_FLOOR_DZ_M
                {
                    return true;
                }
            }
        }
    }
    false
}

/// Check whether any observed 3D surface near `(x, y, z)` still carries a frontier flag.
/// Returns `(has_same_floor_obs, has_same_floor_frontier)`.
fn surface_3d_window_status(
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    grid: &GridView<'_>,
    x: f64,
    y: f64,
    z: f64,
    radius_m: f64,
    risk_limit: u8,
) -> (bool, bool) {
    let Some(center) = world_to_cell(grid, x, y) else {
        return (false, true);
    };
    let r_cells = (radius_m / grid.resolution).ceil().max(1.0) as i32;
    if center.row < r_cells
        || center.row + r_cells >= grid.height
        || center.col < r_cells
        || center.col + r_cells >= grid.width
    {
        return (false, true);
    }
    let r_sq = radius_m * radius_m;
    let w = grid.width as usize;
    let mut has_obs = false;
    let min_r = (center.row - r_cells).max(0);
    let max_r = (center.row + r_cells).min(grid.height - 1);
    let min_c = (center.col - r_cells).max(0);
    let max_c = (center.col + r_cells).min(grid.width - 1);
    for row in min_r..=max_r {
        for col in min_c..=max_c {
            let (wx, wy) = cell_to_world(grid, row, col);
            let dx = wx - x;
            let dy = wy - y;
            if dx * dx + dy * dy > r_sq {
                continue;
            }
            for &ni in &cols[(row as usize) * w + (col as usize)] {
                let n = nodes[ni];
                if (f64::from(n.z_m) - z).abs() <= SAME_FLOOR_DZ_M {
                    has_obs = true;
                    if n.terrain_cost <= risk_limit
                        && (n.flags & SURFACE_FLAG_FRONTIER) != 0
                    {
                        return (true, true);
                    }
                }
            }
        }
    }
    (has_obs, false)
}

/// Walk backward along the 3D surface shortest-path tree so the returned waypoint's actual
/// 3D geometric surface path length stays within `max_path_m` (avoiding `segment_exceeds_max_distance`)
/// and skips any blacklisted poses in `blocked`.
fn step_node_within_path_limit(
    nodes: &[SurfaceNode3D],
    surf: &SurfaceAnalysis3D,
    grid: &GridView<'_>,
    target_idx: usize,
    fallback_yaw: f64,
    max_path_m: f64,
    blocked: &[LtExplorePose3D],
    block_r: f64,
) -> Option<LtExplorePose3D> {
    let mut cur = target_idx;
    let mut next_idx = target_idx;
    let mut guard = 0usize;
    let node_blocked = |idx: usize| -> bool {
        if blocked.is_empty() {
            return false;
        }
        let (wx, wy) = cell_to_world(grid, nodes[idx].row, nodes[idx].col);
        recently_visited_3d(wx, wy, f64::from(nodes[idx].z_m), blocked, block_r)
    };
    while cur < surf.path_len_m.len()
        && (surf.path_len_m[cur] > max_path_m || node_blocked(cur))
        && surf.parent[cur] != usize::MAX
        && surf.parent[cur] != surf.start_idx
        && guard < nodes.len()
    {
        next_idx = cur;
        cur = surf.parent[cur];
        guard += 1;
    }
    if cur >= surf.path_len_m.len() || node_blocked(cur) {
        return None;
    }
    let (wx, wy) = cell_to_world(grid, nodes[cur].row, nodes[cur].col);
    let wz = f64::from(nodes[cur].z_m);
    let yaw = if next_idx != cur {
        let (nx, ny) = cell_to_world(grid, nodes[next_idx].row, nodes[next_idx].col);
        if (nx - wx).hypot(ny - wy) > 1e-6 {
            (ny - wy).atan2(nx - wx)
        } else {
            fallback_yaw
        }
    } else {
        fallback_yaw
    };
    Some(LtExplorePose3D {
        x: wx,
        y: wy,
        z: wz,
        yaw,
    })
}

/// Local stair elevation gradient along the robot's current heading (`z_ahead - z_behind`),
/// used to distinguish ascending vs descending mid-stair commitment without being fooled by
/// another floor's deck in the same horizontal half-plane.
fn stair_heading_dz(
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    grid: &GridView<'_>,
    robot: LtExplorePose2D,
    ref_ground_z: f64,
    risk_limit: u8,
) -> f64 {
    let Some(center) = world_to_cell(grid, robot.x, robot.y) else {
        return 0.0;
    };
    let (sy, cy) = robot.yaw.sin_cos();
    let r_cells = (1.0 / grid.resolution).ceil().max(1.0) as i32;
    let w = grid.width as usize;
    let min_r = (center.row - r_cells).max(0);
    let max_r = (center.row + r_cells).min(grid.height - 1);
    let min_c = (center.col - r_cells).max(0);
    let max_c = (center.col + r_cells).min(grid.width - 1);
    let (mut ahead_sum, mut ahead_cnt) = (0.0_f64, 0usize);
    let (mut behind_sum, mut behind_cnt) = (0.0_f64, 0usize);
    for row in min_r..=max_r {
        for col in min_c..=max_c {
            let (wx, wy) = cell_to_world(grid, row, col);
            let dx = wx - robot.x;
            let dy = wy - robot.y;
            let along = dx * cy + dy * sy;
            let lat = (-dx * sy + dy * cy).abs();
            if lat > 0.55 || along.abs() < 0.25 || along.abs() > 0.95 {
                continue;
            }
            // Pick one node per column on the robot's stair sheet so an underlying floor
            // slab at the same (row, col) cannot dilute or invert the local stair gradient.
            let mut col_best: Option<(f64, bool, f64)> = None;
            for &ni in &cols[(row as usize) * w + (col as usize)] {
                let n = nodes[ni];
                if n.terrain_cost > risk_limit {
                    continue;
                }
                let nz = f64::from(n.z_m);
                let dz = (nz - ref_ground_z).abs();
                if dz > 0.65 {
                    continue;
                }
                let is_stair = (n.flags & SURFACE_FLAG_STAIR) != 0;
                let better = match col_best {
                    None => true,
                    Some((bdz, b_stair, _)) => {
                        if (dz - bdz).abs() <= 0.05 {
                            (is_stair && !b_stair) || (is_stair == b_stair && dz < bdz)
                        } else {
                            dz < bdz
                        }
                    }
                };
                if better {
                    col_best = Some((dz, is_stair, nz));
                }
            }
            if let Some((_, _, nz)) = col_best {
                if along > 0.0 {
                    ahead_sum += nz;
                    ahead_cnt += 1;
                } else {
                    behind_sum += nz;
                    behind_cnt += 1;
                }
            }
        }
    }
    if ahead_cnt > 0 && behind_cnt > 0 {
        ahead_sum / (ahead_cnt as f64) - behind_sum / (behind_cnt as f64)
    } else if ahead_cnt > 0 {
        ahead_sum / (ahead_cnt as f64) - ref_ground_z
    } else {
        0.0
    }
}

/// RAEM dual-path target selector along a 3D keypose route: prefers the furthest non-blacklisted
/// waypoint with reachable 3D surface support within `max_path_m`; if stairwell occlusion breaks
/// support, falls back to the closest non-blacklisted reachable 3D surface bridge, or `None`
/// when every forward-progress route node is blacklisted.
#[allow(clippy::too_many_arguments)]
fn pick_route_target_3d(
    path: &[LtExplorePose3D],
    robot: LtExplorePose3D,
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    surf: &SurfaceAnalysis3D,
    grid: &GridView<'_>,
    skip_r: f64,
    max_path_m: f64,
    blocked: &[LtExplorePose3D],
    block_r: f64,
) -> Option<LtExplorePose3D> {
    let is_blocked = |p: LtExplorePose3D| -> bool {
        recently_visited_3d(p.x, p.y, p.z, blocked, block_r)
    };
    let find_reachable_near = |wp: LtExplorePose3D, max_path_m: f64| -> Option<(usize, LtExplorePose3D)> {
        if is_blocked(wp) {
            return None;
        }
        let c = world_to_cell(grid, wp.x, wp.y)?;
        let r_cells = (0.8 / grid.resolution).ceil().max(1.0) as i32;
        let w = grid.width as usize;
        let mut best: Option<(f64, usize, LtExplorePose3D)> = None;
        for dr in -r_cells..=r_cells {
            let nr = c.row + dr;
            if nr < 0 || nr >= grid.height {
                continue;
            }
            for dc in -r_cells..=r_cells {
                let nc = c.col + dc;
                if nc < 0 || nc >= grid.width {
                    continue;
                }
                for &ni in &cols[(nr as usize) * w + (nc as usize)] {
                    if !surf.travel_m[ni].is_finite() || surf.path_len_m[ni] > max_path_m {
                        continue;
                    }
                    let sz = f64::from(nodes[ni].z_m);
                    // Accept both ground-Z and body-Z keypose waypoints (matching navd).
                    if sz <= wp.z + 0.35 && wp.z - sz <= 0.75 {
                        let (wx, wy) = cell_to_world(grid, nodes[ni].row, nodes[ni].col);
                        let cand = LtExplorePose3D {
                            x: wx,
                            y: wy,
                            z: sz,
                            yaw: wp.yaw,
                        };
                        if is_blocked(cand) {
                            continue;
                        }
                        let dxy = (wx - wp.x).hypot(wy - wp.y);
                        if best.is_none_or(|(bd, _, _)| dxy < bd) {
                            best = Some((dxy, ni, cand));
                        }
                    }
                }
            }
        }
        best.map(|(_, ni, p)| (ni, p))
    };

    if let Some((_, snapped)) = path
        .iter()
        .skip(1)
        .filter(|&&wp| pose_dist_3d(robot, wp) > skip_r && !is_blocked(wp))
        .filter_map(|&wp| find_reachable_near(wp, max_path_m))
        .last()
    {
        return Some(snapped);
    }

    // If all reachable keyposes along the route are farther than `max_path_m` in 3D surface
    // path length (e.g. sparse cross-floor keyposes), step along the 3D shortest path.
    for &wp in path.iter().skip(1) {
        if pose_dist_3d(robot, wp) <= skip_r || is_blocked(wp) {
            continue;
        }
        if let Some((ni, p)) = find_reachable_near(wp, f64::INFINITY) {
            if let Some(stepped) = step_node_within_path_limit(
                nodes, surf, grid, ni, p.yaw, max_path_m, blocked, block_r,
            ) {
                if pose_dist_3d(robot, stepped) > skip_r {
                    return Some(stepped);
                }
            }
        }
    }

    let next_kp = path
        .iter()
        .skip(1)
        .find(|&&wp| pose_dist_3d(robot, wp) > skip_r && !is_blocked(wp))
        .copied()?;

    // Dual-path fallback: bridge temporary stairwell gap via closest reachable 3D surface node
    // within navd's 3D segment path-length budget.
    let mut best_bridge: Option<(f64, LtExplorePose3D)> = None;
    let kp_dist = pose_dist_3d(robot, next_kp);
    for (idx, n) in nodes.iter().enumerate() {
        if !surf.travel_m[idx].is_finite()
            || surf.travel_m[idx] < skip_r
            || surf.path_len_m[idx] > max_path_m
        {
            continue;
        }
        let (wx, wy) = cell_to_world(grid, n.row, n.col);
        let wz = f64::from(n.z_m);
        let cand = LtExplorePose3D {
            x: wx,
            y: wy,
            z: wz,
            yaw: (next_kp.y - wy).atan2(next_kp.x - wx),
        };
        if is_blocked(cand) {
            continue;
        }
        let d_to_kp = pose_dist_3d(cand, next_kp);
        if d_to_kp + 0.15 < kp_dist && best_bridge.is_none_or(|(bd, _)| d_to_kp < bd) {
            best_bridge = Some((d_to_kp, cand));
        }
    }
    Some(best_bridge.map(|(_, p)| p).unwrap_or(next_kp))
}

fn grid_has_unknown_near(grid: &GridView<'_>, cell: LtExploreCell, radius_m: f64) -> bool {
    let r_cells = (radius_m / grid.resolution).ceil().max(1.0) as i32;
    // If the check neighborhood extends past the rolling-window edge, keep the frontier
    // until we actually observe its surrounding area inside the window.
    if cell.row < r_cells
        || cell.row + r_cells >= grid.height
        || cell.col < r_cells
        || cell.col + r_cells >= grid.width
    {
        return true;
    }
    let r_sq = radius_m * radius_m;
    let (cx, cy) = cell_to_world(grid, cell.row, cell.col);
    for row in (cell.row - r_cells)..=(cell.row + r_cells) {
        for col in (cell.col - r_cells)..=(cell.col + r_cells) {
            if grid.at(row, col) != CELL_UNKNOWN {
                continue;
            }
            let (wx, wy) = cell_to_world(grid, row, col);
            let dx = wx - cx;
            let dy = wy - cy;
            if dx * dx + dy * dy <= r_sq {
                return true;
            }
        }
    }
    false
}

pub struct TarePolicy {
    config: LtExploreTareConfig,
    keyposes: KeyposeGraph,
    frontier_cache: FrontierCache,
    identity: Option<ExploreMapIdentity>,
    coverage: FastU64Set,
    selected_goals: Vec<LtExplorePose3D>,
    global_frontiers: Vec<GlobalFrontier>,
    segment_path_override_m: Option<f64>,
    seen_3d: bool,
    returning_home: bool,
    resource_exhausted: bool,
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
            || !config.surface_max_step_m.is_finite()
            || !(config.surface_max_step_m > 0.0)
            || !config.segment_max_distance_m.is_finite()
            || !(config.segment_max_distance_m > 0.0)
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
            global_frontiers: Vec::new(),
            segment_path_override_m: None,
            seen_3d: false,
            returning_home: false,
            resource_exhausted: false,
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
        self.global_frontiers.clear();
        self.segment_path_override_m = None;
        self.seen_3d = false;
        self.returning_home = false;
        self.resource_exhausted = false;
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

    pub fn pop_last_selected_goal(&mut self) {
        self.selected_goals.pop();
    }

    /// Undo a matching temporary goal selection (e.g. on a non-permanent segment failure)
    /// so the viewpoint can retry up to the failure threshold before blacklisting.
    pub fn remove_selected_goal(&mut self, pose: LtExplorePose3D) -> bool {
        const MATCH_XY_M: f64 = 0.35;
        if let Some(pos) = self.selected_goals.iter().rposition(|g| {
            (g.x - pose.x).hypot(g.y - pose.y) <= MATCH_XY_M
                && (g.z - pose.z).abs() <= SAME_FLOOR_DZ_M
        }) {
            self.selected_goals.remove(pos);
            true
        } else {
            false
        }
    }

    #[inline]
    pub fn effective_segment_path_m(&self) -> f64 {
        self.segment_path_override_m
            .unwrap_or_else(|| max_3d_segment_path_m(self.config.segment_max_distance_m))
    }

    #[inline]
    pub fn has_shrunk_budget(&self) -> bool {
        self.segment_path_override_m.is_some()
    }

    pub fn shrink_segment_budget(&mut self) -> f64 {
        let base = max_3d_segment_path_m(self.config.segment_max_distance_m);
        let floor = 1.5_f64.min(base);
        let next = (self.effective_segment_path_m() * 0.75).max(floor);
        self.segment_path_override_m = Some(next);
        next
    }

    pub fn reset_segment_budget(&mut self) {
        self.segment_path_override_m = None;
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
        if !finite_pose(input.robot_pose)
            || !input.robot_z.is_finite()
            || !input.stamp_s.is_finite()
            || input.stamp_s < 0.0
        {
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

        let has_surfaces_3d = input.map.live && !input.surfaces_3d.is_empty();
        let use_3d = has_surfaces_3d || (input.map.live && !reset && self.seen_3d);
        let mut next_resource_exhausted = !reset && self.resource_exhausted;
        let robot_3d = LtExplorePose3D {
            x: input.robot_pose.x,
            y: input.robot_pose.y,
            z: input.robot_z,
            yaw: input.robot_pose.yaw,
        };
        let mut keyposes = if reset {
            KeyposeWork::Owned(
                KeyposeGraph::new(self.keyposes.config()).expect("validated keypose config"),
            )
        } else if !next_resource_exhausted
            && ((use_3d && self.keyposes.would_add_node_3d(robot_3d))
                || (!use_3d && self.keyposes.would_add_node(input.robot_pose)))
        {
            KeyposeWork::Owned(self.keyposes.clone())
        } else {
            KeyposeWork::Borrowed(&self.keyposes)
        };
        let active_selected_goals: &[LtExplorePose3D] = if reset {
            &[]
        } else {
            &self.selected_goals
        };
        let mut pushed_goal: Option<LtExplorePose3D> = None;
        let reset_count = self.reset_count + usize::from(reset);
        let mut coverage = CoverageChanges::new(&self.coverage, reset);

        let surface_cols_3d = if has_surfaces_3d {
            build_surface_columns(
                input.surfaces_3d,
                input.exploration_grid.width,
                input.exploration_grid.height,
            )
        } else {
            Vec::new()
        };
        let surface_3d = if has_surfaces_3d {
            analyze_surfaces_3d(
                input.surfaces_3d,
                &surface_cols_3d,
                &input.exploration_grid,
                robot_3d,
                self.config.surface_risk_limit,
                self.config.surface_max_step_m,
                self.config.min_frontier_size,
            )
        } else {
            SurfaceAnalysis3D::default()
        };

        // Keep 3D dimensionality stable: once a live session uses 3D surfaces, never silently
        // degrade into 2D `z=0` fallback or contaminate 3D keypose/coverage history.
        if use_3d && !surface_3d.valid {
            return finish_without_commit(decision, "surface_3d_unavailable");
        }
        let ref_ground_z = if use_3d {
            surface_3d.start_z_m
        } else {
            input.robot_z
        };
        let robot_ground_3d = LtExplorePose3D {
            x: input.robot_pose.x,
            y: input.robot_pose.y,
            z: ref_ground_z,
            yaw: input.robot_pose.yaw,
        };
        let max_path_m = if reset {
            max_3d_segment_path_m(self.config.segment_max_distance_m)
        } else {
            self.effective_segment_path_m()
        };

        let analysis = self.frontier_cache.analyze(
            &input.exploration_grid,
            input.robot_pose,
            self.config.min_frontier_size,
            self.config.max_frontier_cells,
            self.config.max_frontier_clusters,
            &mut cancelled,
        );
        if use_3d && surface_3d.valid {
            decision.diagnostics.reachable_free_cells = surface_3d.reachable_nodes;
            decision.diagnostics.frontier_cells = surface_3d.frontier_nodes;
            decision.diagnostics.frontier_clusters = surface_3d.clusters.len();
        } else {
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
        }

        if let KeyposeWork::Owned(ref mut kp) = keyposes {
            let kp_res = if use_3d {
                kp.update_3d_with_ground(
                    robot_3d,
                    ref_ground_z,
                    &input.exploration_grid,
                    input.map.generation,
                    &mut cancelled,
                )
            } else {
                kp.update(
                    input.robot_pose,
                    &input.exploration_grid,
                    input.map.generation,
                    &mut cancelled,
                )
            };
            if let Err(keypose_reason) = kp_res {
                if matches!(
                    keypose_reason,
                    "resource_limit_keypose_nodes" | "resource_limit_keypose_edges"
                ) {
                    next_resource_exhausted = true;
                } else {
                    let reason = if keypose_reason.is_empty() {
                        "keypose_update_failed"
                    } else {
                        keypose_reason
                    };
                    return finish_without_commit(decision, reason);
                }
            }
        } else if cancelled() {
            return finish_without_commit(decision, "cancelled");
        }

        let grid = &input.exploration_grid;
        let mut known_coverage_complete = false;
        if !input.map.live {
            if !next_resource_exhausted {
                if let Some(observation) = &input.live_observation_grid {
                    'obs_cov: for row in 0..grid.height {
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
                                next_resource_exhausted = true;
                                break 'obs_cov;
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
                        next_resource_exhausted = true;
                    }
                    let max_span = grid.width.max(grid.height) as f64;
                    let sensor_radius_cells = (self.config.sensor_range_m / grid.resolution)
                        .ceil()
                        .min(max_span)
                        .max(1.0) as i32;
                    let min_row = (analysis.robot_cell.row - sensor_radius_cells).max(0);
                    let max_row =
                        (analysis.robot_cell.row + sensor_radius_cells).min(grid.height - 1);
                    let min_col = (analysis.robot_cell.col - sensor_radius_cells).max(0);
                    let max_col =
                        (analysis.robot_cell.col + sensor_radius_cells).min(grid.width - 1);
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
                    while flat < sensor_area && !next_resource_exhausted {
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
                            next_resource_exhausted = true;
                            break;
                        }
                        visibility_iterations += 1;
                        if (visibility_iterations & 1023) == 0 && cancelled() {
                            return finish_without_commit(decision, "cancelled");
                        }
                        flat += visibility_stride;
                    }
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
        let mut raw_3d_candidates: Vec<LtExploreCandidate> = Vec::new();
        let mut active_3d_clusters: usize = 0;
        let mut uncovered_active_3d_clusters: usize = 0;
        let on_stair = use_3d
            && surface_3d.valid
            && (input.surfaces_3d[surface_3d.start_idx].flags & SURFACE_FLAG_STAIR) != 0;

        if use_3d && surface_3d.valid {
            let (robot_sin_yaw, robot_cos_yaw) = input.robot_pose.yaw.sin_cos();
            let w_usize = grid.width as usize;
            // Only skip flat residual lip shadows inspected right beside them with surface LOS
            // (tightened from candidate_radius_m so adjacent room doorways stay explorable).
            let lip_done_r = self.config.novelty_radius_m.min(1.25);
            for cluster in &surface_3d.clusters {
                let cn = input.surfaces_3d[cluster.centroid_idx];
                let (centroid_x, centroid_y) = cell_to_world(grid, cn.row, cn.col);
                let centroid_z = f64::from(cn.z_m);
                let mut total_covered: i32 = 0;
                let mut has_stair = false;
                for &ni in &cluster.node_indices {
                    let n = input.surfaces_3d[ni];
                    if (n.flags & SURFACE_FLAG_STAIR) != 0 {
                        has_stair = true;
                    }
                    let (fx, fy) = cell_to_world(grid, n.row, n.col);
                    if coverage.contains(coverage_key_3d(
                        fx,
                        fy,
                        f64::from(n.z_m),
                        self.config.coverage_resolution_m,
                    )) {
                        total_covered += 1;
                    }
                }
                let total_cluster_cells = cluster.node_indices.len() as i32;
                // Skip un-clearable flat handrail/stairwell-lip shadow clusters once every cell
                // is LOS-covered and a goal right beside it had surface LOS to the centroid.
                if !has_stair
                    && total_covered == total_cluster_cells
                    && visited_with_surface_los(
                        input.surfaces_3d,
                        &surface_cols_3d,
                        grid,
                        cluster.centroid_idx,
                        input.visited_goals,
                        lip_done_r,
                        self.config.surface_risk_limit,
                        self.config.surface_max_step_m,
                    )
                {
                    continue;
                }
                active_3d_clusters += 1;
                if total_covered < total_cluster_cells
                    && total_cluster_cells >= self.config.min_frontier_size
                {
                    uncovered_active_3d_clusters += 1;
                }
                let mut found = false;
                let mut best = LtExploreCandidate::default();

                let min_row = (cn.row - radius_cells).max(0);
                let max_row = (cn.row + radius_cells).min(grid.height - 1);
                let min_col = (cn.col - radius_cells).max(0);
                let max_col = (cn.col + radius_cells).min(grid.width - 1);
                for row in min_row..=max_row {
                    for col in min_col..=max_col {
                        for &ni in &surface_cols_3d[(row as usize) * w_usize + (col as usize)] {
                            let route_cost = surface_3d.travel_m[ni];
                            if !route_cost.is_finite()
                                || route_cost < self.config.min_goal_distance_m
                            {
                                continue;
                            }
                            let n = input.surfaces_3d[ni];
                            let nz = f64::from(n.z_m);
                            if (nz - centroid_z).abs() > 0.60
                                || !has_surface_los(
                                    input.surfaces_3d,
                                    &surface_cols_3d,
                                    grid,
                                    ni,
                                    cluster.centroid_idx,
                                    self.config.surface_risk_limit,
                                    self.config.surface_max_step_m,
                                )
                            {
                                continue;
                            }
                            let (nx, ny) = cell_to_world(grid, n.row, n.col);
                            let default_yaw = if (centroid_x - nx).hypot(centroid_y - ny) > 1e-6 {
                                (centroid_y - ny).atan2(centroid_x - nx)
                            } else {
                                (ny - input.robot_pose.y).atan2(nx - input.robot_pose.x)
                            };
                            let aligned = align_stair_pose(
                                input.surfaces_3d,
                                &surface_cols_3d,
                                grid,
                                ni,
                                default_yaw,
                                self.config.surface_risk_limit,
                            );
                            if recently_visited_3d(
                                aligned.x,
                                aligned.y,
                                aligned.z,
                                input.visited_goals,
                                self.config.novelty_radius_m,
                            ) || recently_visited_3d(
                                aligned.x,
                                aligned.y,
                                aligned.z,
                                input.failed_goals,
                                self.config.novelty_radius_m,
                            ) || recently_visited_3d(
                                aligned.x,
                                aligned.y,
                                aligned.z,
                                active_selected_goals,
                                self.config.novelty_radius_m,
                            ) {
                                continue;
                            }
                            let cdx = centroid_x - aligned.x;
                            let cdy = centroid_y - aligned.y;
                            if cdx * cdx + cdy * cdy > sensor_range_squared {
                                continue;
                            }
                            let rdx = aligned.x - input.robot_pose.x;
                            let rdy = aligned.y - input.robot_pose.y;
                            let rdz = aligned.z - ref_ground_z;
                            let dist_m = rdx.hypot(rdy).hypot(rdz);
                            let dist_xy = rdx.hypot(rdy);
                            let cos_delta = if dist_xy > 1e-6 {
                                ((rdx * robot_cos_yaw + rdy * robot_sin_yaw) / dist_xy)
                                    .clamp(-1.0, 1.0)
                            } else {
                                robot_cos_yaw
                            };
                            let momentum = (1.0 + cos_delta) * 0.5;
                            let directed_term = if let Some(target) = input.directed_target {
                                if self.config.directed_progress_weight > 0.0 {
                                    self.config.directed_progress_weight
                                        * directed_progress_to_target(
                                            input.robot_pose,
                                            target,
                                            aligned.x,
                                            aligned.y,
                                            grid.resolution,
                                        )
                                } else {
                                    0.0
                                }
                            } else {
                                0.0
                            };
                            let revisit_penalty =
                                (total_covered as f64) / (total_cluster_cells.max(1) as f64);
                            let gain = effective_frontier_gain(
                                (total_cluster_cells - total_covered).max(0) as f64,
                                grid.resolution,
                            );
                            let effective_cost = route_cost + VERTICAL_CLIMB_WEIGHT * rdz.abs();
                            let terrain_penalty = 0.015 * f64::from(n.terrain_cost);
                            let score = self.config.gain_weight * gain
                                - self.config.travel_weight * effective_cost
                                + self.config.momentum_weight * momentum
                                - self.config.revisit_weight * revisit_penalty
                                - terrain_penalty
                                + directed_term;
                            if !found || score > best.score {
                                best = LtExploreCandidate {
                                    x: aligned.x,
                                    y: aligned.y,
                                    z: aligned.z,
                                    yaw: aligned.yaw,
                                    score,
                                    distance_m: dist_m,
                                    frontier_size: total_cluster_cells,
                                    covered_frontier_cells: total_cluster_cells,
                                    route_cost_m: route_cost,
                                    revisit_penalty,
                                    cluster_id: cluster.id,
                                };
                                found = true;
                            }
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
            // Preserve all pre-filter, pre-truncation 3D candidates for global frontier memory
            // so cross-floor branches survive same_floor_first / on_stair / max_candidates gates.
            raw_3d_candidates.clone_from(&candidates);
            raw_3d_candidates.sort_by(|lhs, rhs| {
                if lhs.score != rhs.score {
                    rhs.score.total_cmp(&lhs.score)
                } else if lhs.route_cost_m != rhs.route_cost_m {
                    lhs.route_cost_m.total_cmp(&rhs.route_cost_m)
                } else {
                    lhs.cluster_id.cmp(&rhs.cluster_id)
                }
            });
            if input.directed_target.is_none() {
                if on_stair {
                    // Mid-stair climb/descent commitment driven by local stair elevation gradient
                    // along current heading (`z_ahead - z_behind`), avoiding false flips from
                    // upper/lower floor decks that happen to lie in the same horizontal half-plane.
                    let dz_heading = stair_heading_dz(
                        input.surfaces_3d,
                        &surface_cols_3d,
                        grid,
                        input.robot_pose,
                        ref_ground_z,
                        self.config.surface_risk_limit,
                    );
                    if dz_heading > 0.06
                        && candidates.iter().any(|c| c.z > ref_ground_z + 0.15)
                    {
                        candidates.retain(|c| c.z > ref_ground_z + 0.15);
                    } else if dz_heading < -0.06
                        && candidates.iter().any(|c| c.z < ref_ground_z - 0.15)
                    {
                        candidates.retain(|c| c.z < ref_ground_z - 0.15);
                    }
                } else if self.config.same_floor_first != 0 {
                    candidates = filter_same_floor_first(candidates, ref_ground_z, None);
                }
            }
        } else if input.map.live {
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
                        row: frontier_cell.row,
                        col: frontier_cell.col,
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
                        if recently_visited_3d(
                            x,
                            y,
                            0.0,
                            input.visited_goals,
                            self.config.novelty_radius_m,
                        ) || recently_visited_3d(
                            x,
                            y,
                            0.0,
                            input.failed_goals,
                            self.config.novelty_radius_m,
                        ) || recently_visited_3d(
                            x,
                            y,
                            0.0,
                            active_selected_goals,
                            self.config.novelty_radius_m,
                        ) {
                            continue;
                        }

                        // Exact O(1) AABB reject/accept against sensor circle before slice scan.
                        let near_dx = (min_fx - x).max(0.0).max(x - max_fx);
                        if near_dx * near_dx + near_dy_sq > sensor_range_squared {
                            continue;
                        }
                        let far_dx = (x - min_fx).abs().max((max_fx - x).abs());
                        let range_slice = if far_dx * far_dx + far_dy_sq <= sensor_range_squared {
                            &cluster_cells[..]
                        } else if sort_by_x {
                            let lo = y_slice.partition_point(|c| c.x < x - sensor_range);
                            let hi = y_slice.partition_point(|c| c.x <= x + sensor_range);
                            &y_slice[lo..hi]
                        } else {
                            y_slice
                        };
                        let (raw_visible, raw_covered) =
                            if far_dx * far_dx + far_dy_sq <= sensor_range_squared {
                                (total_cluster_cells, total_covered)
                            } else if total_covered == 0 {
                                let mut vis: i32 = 0;
                                for frontier_cell in range_slice {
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
                                for frontier_cell in range_slice {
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
                            };
                        if raw_visible <= 0 {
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
                        let directed_term = if let Some(target) = input.directed_target {
                            if self.config.directed_progress_weight > 0.0 {
                                self.config.directed_progress_weight
                                    * directed_progress_to_target(
                                        input.robot_pose,
                                        target,
                                        x,
                                        y,
                                        grid.resolution,
                                    )
                            } else {
                                0.0
                            }
                        } else {
                            0.0
                        };

                        // Exact upper bound before tracing LOS rays: prunes dominated viewpoints.
                        let max_uncovered = (raw_visible - raw_covered).max(0) as f64;
                        let upper_score = self.config.gain_weight
                            * effective_frontier_gain(max_uncovered, grid.resolution)
                            - self.config.travel_weight * route_cost
                            + self.config.momentum_weight * momentum
                            + directed_term;
                        if found && upper_score <= best.score {
                            continue;
                        }

                        let cand_yaw = if (centroid_x - x).hypot(centroid_y - y) > 1e-6 {
                            (centroid_y - y).atan2(centroid_x - x)
                        } else {
                            rdy.atan2(rdx)
                        };
                        let cand_pose = LtExplorePose2D {
                            x,
                            y,
                            yaw: cand_yaw,
                        };
                        let cand_fov = ObserverFovContext::new(cand_pose, &self.config);
                        let cand_cell = LtExploreCell { row, col };
                        let los_stride = range_slice.len().div_ceil(48).max(1);
                        let mut los_vis: i32 = 0;
                        let mut los_cov: i32 = 0;
                        for frontier_cell in range_slice.iter().step_by(los_stride) {
                            let dx = frontier_cell.x - x;
                            let dy = frontier_cell.y - y;
                            let d2 = dx * dx + dy * dy;
                            if d2 > sensor_range_squared || !cand_fov.within_fov(dx, dy, d2) {
                                continue;
                            }
                            if has_free_line_of_sight_cells(
                                grid,
                                cand_cell,
                                LtExploreCell {
                                    row: frontier_cell.row,
                                    col: frontier_cell.col,
                                },
                            ) {
                                los_vis += 1;
                                if frontier_cell.covered {
                                    los_cov += 1;
                                }
                            }
                        }
                        if los_vis <= 0 {
                            continue;
                        }
                        let visible_frontier = (los_vis * los_stride as i32).min(raw_visible);
                        let already_covered = (los_cov * los_stride as i32).min(visible_frontier);

                        let revisit_penalty =
                            (already_covered as f64) / (visible_frontier as f64);
                        let gain = effective_frontier_gain(
                            (visible_frontier - already_covered) as f64,
                            grid.resolution,
                        );
                        let score = self.config.gain_weight * gain
                            - self.config.travel_weight * route_cost
                            + self.config.momentum_weight * momentum
                            - self.config.revisit_weight * revisit_penalty
                            + directed_term;

                        if !found || score > best.score {
                            best = LtExploreCandidate {
                                x,
                                y,
                                z: 0.0,
                                yaw: cand_yaw,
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
                if recently_visited_3d(
                    x,
                    y,
                    0.0,
                    input.visited_goals,
                    self.config.novelty_radius_m,
                ) || recently_visited_3d(
                    x,
                    y,
                    0.0,
                    input.failed_goals,
                    self.config.novelty_radius_m,
                ) || recently_visited_3d(
                    x,
                    y,
                    0.0,
                    active_selected_goals,
                    self.config.novelty_radius_m,
                ) {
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
                let area_gain = effective_area_gain(
                    visible_uncovered as f64,
                    gain_stride,
                    grid.resolution,
                );
                let mut score = self.config.gain_weight * area_gain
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

        // Maintain bounded global unexplored-frontier memory for rolling-window exploration:
        // prune explored/visited entries inside the active window, retain out-of-window branches,
        // and anchor newly seen candidates to the KeyposeGraph for dead-end relocation.
        let mut work_frontiers = if reset {
            Vec::new()
        } else {
            self.global_frontiers.clone()
        };
        if input.map.live {
            let kp_ref = keyposes.as_ref();
            let kp_nodes = kp_ref.stats().nodes;
            let clear_r = (self.config.sensor_range_m * 0.6).max(2.0 * grid.resolution);
            let merge_r = (self.config.novelty_radius_m * 2.0).max(2.0);
            let merge_r_sq = merge_r * merge_r;
            work_frontiers.retain(|gf| {
                if gf.anchor_node >= kp_nodes {
                    return false;
                }
                if recently_visited_3d(
                    gf.pose.x,
                    gf.pose.y,
                    if use_3d { gf.pose.z } else { 0.0 },
                    input.visited_goals,
                    self.config.novelty_radius_m,
                ) || recently_visited_3d(
                    gf.pose.x,
                    gf.pose.y,
                    if use_3d { gf.pose.z } else { 0.0 },
                    input.failed_goals,
                    self.config.novelty_radius_m,
                ) {
                    return false;
                }
                if use_3d && surface_3d.valid {
                    // If a remembered 3D frontier sits inside the live rolling window on the
                    // locally reachable sheet yet produced zero unvisited local candidates across
                    // all floors, it is dead/sub-threshold/visited and must be pruned to prevent
                    // in-window ping-pong loops.
                    if in_window_interior(grid, gf.pose.x, gf.pose.y, 1.0)
                        && surface_3d_locally_reachable(
                            input.surfaces_3d,
                            &surface_cols_3d,
                            &surface_3d,
                            grid,
                            gf.pose.x,
                            gf.pose.y,
                            gf.pose.z,
                            1.5,
                        )
                    {
                        let still_live = raw_3d_candidates.iter().any(|c| {
                            let dx = c.x - gf.pose.x;
                            let dy = c.y - gf.pose.y;
                            dx * dx + dy * dy <= merge_r_sq
                                && (c.z - gf.pose.z).abs() <= SAME_FLOOR_DZ_M
                        });
                        if !still_live {
                            return false;
                        }
                    }
                    let (has_obs, has_fr) = surface_3d_window_status(
                        input.surfaces_3d,
                        &surface_cols_3d,
                        grid,
                        gf.pose.x,
                        gf.pose.y,
                        gf.pose.z,
                        clear_r,
                        self.config.surface_risk_limit,
                    );
                    if has_obs && !has_fr {
                        return false;
                    }
                    return true;
                }
                if coverage.contains(coverage_key(
                    gf.pose.x,
                    gf.pose.y,
                    self.config.coverage_resolution_m,
                )) {
                    return false;
                }
                if let Some(cell) = world_to_cell(grid, gf.pose.x, gf.pose.y) {
                    if grid.at(cell.row, cell.col) == CELL_OCCUPIED
                        || !grid_has_unknown_near(grid, cell, clear_r)
                    {
                        return false;
                    }
                }
                true
            });
            if kp_nodes > 0 {
                let robot_anchor = if use_3d {
                    kp_ref
                        .nearest_node_3d(robot_ground_3d, grid)
                        .map(|(idx, _)| idx)
                        .unwrap_or(kp_nodes - 1)
                } else {
                    kp_nodes - 1
                };
                if use_3d {
                    // Upgrade any previously cross-floor anchored frontier once a same-floor
                    // keypose exists (comparing surface ground_z to avoid body-Z skew).
                    for gf in &mut work_frontiers {
                        let on_same_floor = kp_ref
                            .node_ground_z(gf.anchor_node)
                            .is_some_and(|az| (az - gf.pose.z).abs() <= SAME_FLOOR_DZ_M);
                        if !on_same_floor {
                            if let Some((idx, _)) = kp_ref.same_floor_node_3d(gf.pose, grid) {
                                gf.anchor_node = idx;
                            }
                        }
                    }
                }
                let memory_candidates: &[LtExploreCandidate] = if use_3d && surface_3d.valid {
                    &raw_3d_candidates
                } else {
                    &candidates
                };
                for cand in memory_candidates {
                    if let Some(existing) = work_frontiers.iter_mut().find(|gf| {
                        let dx = gf.pose.x - cand.x;
                        let dy = gf.pose.y - cand.y;
                        let dz = (gf.pose.z - cand.z).abs();
                        dx * dx + dy * dy <= merge_r_sq && (!use_3d || dz <= SAME_FLOOR_DZ_M)
                    }) {
                        existing.seen_gen = input.map.generation;
                        existing.frontier_size = existing.frontier_size.max(cand.frontier_size);
                        if use_3d {
                            if let Some((idx, _)) = kp_ref.same_floor_node_3d(existing.pose, grid) {
                                existing.anchor_node = idx;
                            } else if let (Some(old_z), Some(new_z)) = (
                                kp_ref.node_ground_z(existing.anchor_node),
                                kp_ref.node_ground_z(robot_anchor),
                            ) {
                                if (new_z - existing.pose.z).abs() + 1e-6
                                    < (old_z - existing.pose.z).abs()
                                {
                                    existing.anchor_node = robot_anchor;
                                }
                            }
                        }
                        continue;
                    }
                    let pose = LtExplorePose3D {
                        x: cand.x,
                        y: cand.y,
                        z: cand.z,
                        yaw: cand.yaw,
                    };
                    let anchor_node = if use_3d {
                        // Prefer a same-floor keypose; before any keypose exists on `pose.z`'s
                        // floor, anchor to the robot's current keypose that actually has 3D
                        // surface reachability to `pose`, not a lower-floor keypose below a slab.
                        kp_ref
                            .same_floor_node_3d(pose, grid)
                            .map(|(idx, _)| idx)
                            .unwrap_or(robot_anchor)
                    } else {
                        kp_ref
                            .nearest_visible_node(pose.to_2d(), grid)
                            .map(|(idx, _)| idx)
                            .unwrap_or(kp_nodes - 1)
                    };
                    let entry = GlobalFrontier {
                        pose,
                        anchor_node,
                        frontier_size: cand.frontier_size,
                        seen_gen: input.map.generation,
                    };
                    if work_frontiers.len() < MAX_GLOBAL_FRONTIERS {
                        work_frontiers.push(entry);
                    } else if let Some((idx, victim)) = work_frontiers
                        .iter()
                        .enumerate()
                        .min_by_key(|(_, gf)| (gf.frontier_size, gf.seen_gen))
                    {
                        if (entry.frontier_size, entry.seen_gen)
                            > (victim.frontier_size, victim.seen_gen)
                        {
                            work_frontiers[idx] = entry;
                        }
                    }
                }
            }
        }

        // Same-floor-first across global memory: if local 3D candidates are all cross-floor
        // while an out-of-window (or wall-separated) frontier still remains on the current floor
        // and the robot is not already mid-stair, relocate to finish the current floor first.
        if use_3d
            && surface_3d.valid
            && self.config.same_floor_first != 0
            && !on_stair
            && input.directed_target.is_none()
            && !candidates.is_empty()
            && candidates
                .iter()
                .all(|c| (c.z - ref_ground_z).abs() > SAME_FLOOR_DZ_M)
            && work_frontiers.iter().any(|gf| {
                (gf.pose.z - ref_ground_z).abs() <= SAME_FLOOR_DZ_M
                    && (!in_window_interior(grid, gf.pose.x, gf.pose.y, 1.0)
                        || !surface_3d_locally_reachable(
                            input.surfaces_3d,
                            &surface_cols_3d,
                            &surface_3d,
                            grid,
                            gf.pose.x,
                            gf.pose.y,
                            gf.pose.z,
                            1.5,
                        ))
            })
        {
            candidates.clear();
        }

        // Keep returning_home latched across tiny/covered residual lip flicker, but unlatch
        // and resume exploration if a genuinely uncovered reachable frontier appears during return.
        let has_new_uncovered_frontier = if use_3d && surface_3d.valid {
            raw_3d_candidates.iter().any(|c| {
                c.frontier_size >= self.config.min_frontier_size && c.revisit_penalty < 1.0 - 1e-9
            })
        } else if input.map.live {
            candidates.iter().any(|c| {
                c.frontier_size >= self.config.min_frontier_size && c.revisit_penalty < 1.0 - 1e-9
            })
        } else {
            false
        };
        let mut next_returning_home = if next_resource_exhausted {
            true
        } else if reset
            || input.directed_target.is_some()
            || has_new_uncovered_frontier
            || uncovered_active_3d_clusters > 0
        {
            false
        } else {
            self.returning_home
        };

        let route_block_r = self
            .config
            .novelty_radius_m
            .min((self.config.keypose_min_distance_m * 0.9).max(0.45))
            .max(0.35);

        // If local live frontiers are exhausted, attempt KeyposeGraph relocation back to any
        // out-of-window remembered frontier before declaring completion and returning home.
        let mut relocated_global = false;
        if input.map.live
            && !next_returning_home
            && candidates.is_empty()
            && !work_frontiers.is_empty()
        {
            let kp_ref = keyposes.as_ref();
            let kp_nodes = kp_ref.stats().nodes;
            if kp_nodes > 0 {
                let start_node = if use_3d {
                    kp_ref
                        .nearest_node_3d(robot_ground_3d, grid)
                        .map(|(idx, _)| idx)
                        .unwrap_or(kp_nodes - 1)
                } else {
                    kp_ref
                        .nearest_visible_node(input.robot_pose, grid)
                        .map(|(idx, _)| idx)
                        .unwrap_or(kp_nodes - 1)
                };
                let kp_dists = kp_ref.shortest_distances_from(start_node);
                let prefer_same_floor = use_3d
                    && self.config.same_floor_first != 0
                    && !on_stair
                    && input.directed_target.is_none()
                    && work_frontiers.iter().any(|gf| {
                        (gf.pose.z - ref_ground_z).abs() <= SAME_FLOOR_DZ_M
                            && kp_dists
                                .get(gf.anchor_node)
                                .copied()
                                .unwrap_or(f64::INFINITY)
                                .is_finite()
                    });
                let mut best_idx: Option<usize> = None;
                let mut best_cost = f64::INFINITY;
                for (idx, gf) in work_frontiers.iter().enumerate() {
                    if prefer_same_floor && (gf.pose.z - ref_ground_z).abs() > SAME_FLOOR_DZ_M {
                        continue;
                    }
                    let gdist = kp_dists.get(gf.anchor_node).copied().unwrap_or(f64::INFINITY);
                    if !gdist.is_finite() {
                        continue;
                    }
                    let mut cost = gdist;
                    if let Some(target) = input.directed_target {
                        if self.config.directed_progress_weight > 0.0 {
                            let prog = directed_progress_to_target(
                                input.robot_pose,
                                target,
                                gf.pose.x,
                                gf.pose.y,
                                grid.resolution,
                            );
                            cost -= self.config.directed_progress_weight * prog;
                        }
                    }
                    if cost < best_cost {
                        best_cost = cost;
                        best_idx = Some(idx);
                    }
                }
                if let Some(idx) = best_idx {
                    let gf = work_frontiers[idx];
                    let skip_r = 0.35_f64.max(
                        self.config
                            .return_home_distance_m
                            .min(self.config.min_goal_distance_m),
                    );
                    if use_3d && surface_3d.valid {
                        let mut path_3d = kp_ref.shortest_path_3d(start_node, gf.anchor_node);
                        if path_3d.is_empty() {
                            path_3d.push(robot_3d);
                        }
                        if path_3d.last().is_none_or(|p| {
                            pose_dist_3d(*p, gf.pose) > self.config.min_goal_distance_m * 0.5
                        }) {
                            path_3d.push(gf.pose);
                        }
                        if let Some(target_wp) = pick_route_target_3d(
                            &path_3d,
                            robot_3d,
                            input.surfaces_3d,
                            &surface_cols_3d,
                            &surface_3d,
                            grid,
                            skip_r,
                            max_path_m,
                            input.failed_goals,
                            route_block_r,
                        ) {
                            decision.route = path_3d.iter().map(|p| p.to_2d()).collect();
                            decision.has_goal = true;
                            decision.goal_x = target_wp.x;
                            decision.goal_y = target_wp.y;
                            decision.goal_z = target_wp.z;
                            decision.goal_yaw = target_wp.yaw;
                            if pose_dist_3d(target_wp, gf.pose) > self.config.novelty_radius_m {
                                decision.far_goal = Some(gf.pose);
                            }
                            decision.reason = "relocating_to_global_frontier";
                            decision.diagnostics.phase = "global_route";
                            relocated_global = true;
                        }
                    } else {
                        let mut path = kp_ref.shortest_path(start_node, gf.anchor_node);
                        if path.is_empty() {
                            path.push(input.robot_pose);
                        }
                        let gf2 = gf.pose.to_2d();
                        if path.last().is_none_or(|p| {
                            pose_distance(*p, gf2) > self.config.min_goal_distance_m * 0.5
                        }) {
                            path.push(gf2);
                        }
                        let in_grid_wp = path
                            .iter()
                            .skip(1)
                            .filter(|wp| {
                                pose_distance(input.robot_pose, **wp) > skip_r
                                    && !recently_visited_3d(
                                        wp.x,
                                        wp.y,
                                        0.0,
                                        input.failed_goals,
                                        route_block_r,
                                    )
                                    && world_to_cell(grid, wp.x, wp.y).is_some_and(|c| {
                                        analysis.reachable[grid.index(c.row, c.col)] != 0
                                    })
                            })
                            .last()
                            .copied();
                        let target_wp = in_grid_wp.or_else(|| {
                            path.iter()
                                .skip(1)
                                .find(|wp| {
                                    pose_distance(input.robot_pose, **wp) > skip_r
                                        && !recently_visited_3d(
                                            wp.x,
                                            wp.y,
                                            0.0,
                                            input.failed_goals,
                                            route_block_r,
                                        )
                                })
                                .copied()
                        });
                        if let Some(target_wp) = target_wp {
                            decision.route = path;
                            decision.has_goal = true;
                            decision.goal_x = target_wp.x;
                            decision.goal_y = target_wp.y;
                            decision.goal_z = 0.0;
                            decision.goal_yaw = target_wp.yaw;
                            if pose_distance(target_wp, gf2) > self.config.novelty_radius_m {
                                decision.far_goal = Some(LtExplorePose3D {
                                    x: gf2.x,
                                    y: gf2.y,
                                    z: 0.0,
                                    yaw: gf2.yaw,
                                });
                            }
                            decision.reason = "relocating_to_global_frontier";
                            decision.diagnostics.phase = "global_route";
                            relocated_global = true;
                        }
                    }
                } else {
                    work_frontiers.clear();
                }
            }
        }

        let apply_complete_or_return =
            |decision: &mut ExploreDecision,
             next_returning_home: &mut bool,
             resource_exhausted: bool|
             -> Result<(), &'static str> {
                let kp_ref = keyposes.as_ref();
                let at_home = if use_3d {
                    kp_ref
                        .home_3d()
                        .is_none_or(|h| pose_dist_3d(robot_3d, h) <= self.config.return_home_distance_m)
                } else {
                    kp_ref.home().is_none_or(|h| {
                        pose_distance(input.robot_pose, h) <= self.config.return_home_distance_m
                    })
                };
                decision.has_goal = false;
                decision.done = false;
                decision.far_goal = None;
                decision.route.clear();
                if self.config.return_home_when_done == 0 || at_home {
                    *next_returning_home = false;
                    decision.done = true;
                    decision.reason = "exploration_complete";
                    decision.diagnostics.phase = "complete";
                    return Ok(());
                }
                *next_returning_home = true;
                let skip_r = 0.35_f64.max(
                    self.config
                        .return_home_distance_m
                        .min(self.config.min_goal_distance_m),
                );
                let kp_nodes = kp_ref.stats().nodes;
                if use_3d {
                    let mut route_3d = if resource_exhausted && kp_nodes > 0 {
                        let start_node = kp_ref
                            .nearest_node_3d(robot_ground_3d, grid)
                            .map(|(i, _)| i)
                            .unwrap_or(kp_nodes - 1);
                        kp_ref.shortest_path_3d(start_node, 0)
                    } else {
                        kp_ref.route_home_3d()
                    };
                    if route_3d.len() == 1 {
                        route_3d.insert(0, robot_3d);
                    }
                    if route_3d.len() < 2 {
                        return Err("return_route_unavailable");
                    }
                    let target_wp = if surface_3d.valid {
                        pick_route_target_3d(
                            &route_3d,
                            robot_3d,
                            input.surfaces_3d,
                            &surface_cols_3d,
                            &surface_3d,
                            grid,
                            skip_r,
                            max_path_m,
                            input.failed_goals,
                            route_block_r,
                        )
                    } else {
                        route_3d
                            .iter()
                            .skip(1)
                            .find(|&&wp| {
                                pose_dist_3d(robot_3d, wp) > skip_r
                                    && !recently_visited_3d(
                                        wp.x,
                                        wp.y,
                                        wp.z,
                                        input.failed_goals,
                                        route_block_r,
                                    )
                            })
                            .copied()
                    };
                    decision.route = route_3d.iter().map(|p| p.to_2d()).collect();
                    if let Some(target_wp) = target_wp {
                        decision.has_goal = true;
                        decision.goal_x = target_wp.x;
                        decision.goal_y = target_wp.y;
                        decision.goal_z = target_wp.z;
                        decision.goal_yaw = target_wp.yaw;
                        decision.reason = "returning_home";
                        decision.diagnostics.phase = "return_home";
                    } else {
                        decision.reason = "return_route_blocked";
                        decision.diagnostics.phase = "blocked";
                    }
                } else {
                    let mut route = if resource_exhausted && kp_nodes > 0 {
                        let start_node = kp_ref
                            .nearest_visible_node(input.robot_pose, grid)
                            .or_else(|| {
                                kp_ref.nearest_node_3d(
                                    LtExplorePose3D {
                                        x: input.robot_pose.x,
                                        y: input.robot_pose.y,
                                        z: 0.0,
                                        yaw: input.robot_pose.yaw,
                                    },
                                    grid,
                                )
                            })
                            .map(|(i, _)| i)
                            .unwrap_or(kp_nodes - 1);
                        kp_ref.shortest_path(start_node, 0)
                    } else {
                        kp_ref.route_home()
                    };
                    if route.len() == 1 {
                        route.insert(0, input.robot_pose);
                    }
                    if route.len() < 2 {
                        return Err("return_route_unavailable");
                    }
                    decision.route = route;
                    let target_wp = decision
                        .route
                        .iter()
                        .skip(1)
                        .find(|&&wp| {
                            pose_distance(input.robot_pose, wp) > skip_r
                                && !recently_visited_3d(
                                    wp.x,
                                    wp.y,
                                    0.0,
                                    input.failed_goals,
                                    route_block_r,
                                )
                        })
                        .copied();
                    if let Some(target_wp) = target_wp {
                        decision.has_goal = true;
                        decision.goal_x = target_wp.x;
                        decision.goal_y = target_wp.y;
                        decision.goal_z = 0.0;
                        decision.goal_yaw = target_wp.yaw;
                        decision.reason = "returning_home";
                        decision.diagnostics.phase = "return_home";
                    } else {
                        decision.reason = "return_route_blocked";
                        decision.diagnostics.phase = "blocked";
                    }
                }
                Ok(())
            };

        let exploration_complete = if next_returning_home || next_resource_exhausted {
            true
        } else if use_3d && surface_3d.valid {
            !relocated_global && active_3d_clusters == 0 && work_frontiers.is_empty()
        } else if input.map.live {
            analysis.clusters.is_empty() && !relocated_global
        } else {
            known_coverage_complete
        };
        if relocated_global {
            // Decision already populated with KeyposeGraph relocation route above.
        } else if exploration_complete {
            if let Err(err) = apply_complete_or_return(
                &mut decision,
                &mut next_returning_home,
                next_resource_exhausted,
            ) {
                return finish_without_commit(decision, err);
            }
        } else if candidates.is_empty() {
            decision.reason = "no_reachable_viewpoint";
            decision.diagnostics.phase = "blocked";
        } else {
            let (order, local_phase) = build_route_order(
                &candidates,
                input.robot_pose,
                grid,
                keyposes.as_ref(),
                use_3d,
                input.directed_target.is_some(),
                &self.config,
            );
            let first_idx = order.first().copied();
            for index in order {
                decision.route.push(LtExplorePose2D {
                    x: candidates[index].x,
                    y: candidates[index].y,
                    yaw: candidates[index].yaw,
                });
            }
            let Some(first_idx) = first_idx else {
                return finish_without_commit(decision, "route_construction_failed");
            };
            let first_cand = candidates[first_idx];
            // Step local 3D targets whose actual 3D surface path exceeds `max_path_m`
            // (e.g. switchback staircases) to an intermediate node within navd's limit.
            let orig_pose = LtExplorePose3D {
                x: first_cand.x,
                y: first_cand.y,
                z: if use_3d { first_cand.z } else { 0.0 },
                yaw: first_cand.yaw,
            };
            let mut goal_pose = orig_pose;
            let mut stepped_short = false;
            if use_3d && surface_3d.valid {
                if let Some(c) = world_to_cell(grid, first_cand.x, first_cand.y) {
                    let w_u = grid.width as usize;
                    if let Some(&ni) = surface_cols_3d[(c.row as usize) * w_u + (c.col as usize)]
                        .iter()
                        .filter(|&&i| {
                            surface_3d.travel_m[i].is_finite()
                                && (f64::from(input.surfaces_3d[i].z_m) - first_cand.z).abs()
                                    <= 0.45
                        })
                        .min_by(|&&a, &&b| {
                            (f64::from(input.surfaces_3d[a].z_m) - first_cand.z)
                                .abs()
                                .total_cmp(&(f64::from(input.surfaces_3d[b].z_m) - first_cand.z).abs())
                        })
                    {
                        if surface_3d.path_len_m[ni] > max_path_m {
                            if let Some(stepped) = step_node_within_path_limit(
                                input.surfaces_3d,
                                &surface_3d,
                                grid,
                                ni,
                                first_cand.yaw,
                                max_path_m,
                                &[],
                                0.0,
                            ) {
                                goal_pose = stepped;
                                stepped_short = true;
                            }
                        }
                    }
                }
            }
            decision.has_goal = true;
            decision.goal_x = goal_pose.x;
            decision.goal_y = goal_pose.y;
            decision.goal_z = goal_pose.z;
            decision.goal_yaw = goal_pose.yaw;
            if stepped_short {
                decision.far_goal = Some(orig_pose);
            }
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
            if !stepped_short {
                pushed_goal = Some(goal_pose);
            }
        }

        let mut live_coverage_exhausted = false;
        if !next_resource_exhausted && use_3d && surface_3d.valid {
            let robot_fov = ObserverFovContext::new(input.robot_pose, &self.config);
            let range_sq_hi = sensor_range_squared * (1.0 + 1e-12);
            for (idx, n) in input.surfaces_3d.iter().enumerate() {
                if !surface_3d.travel_m[idx].is_finite() {
                    continue;
                }
                let wz = f64::from(n.z_m);
                if (wz - ref_ground_z).abs() > SAME_FLOOR_DZ_M {
                    continue;
                }
                let (wx, wy) = cell_to_world(grid, n.row, n.col);
                let dx = wx - input.robot_pose.x;
                let dy = wy - input.robot_pose.y;
                let d2 = dx * dx + dy * dy;
                if d2 > range_sq_hi || !robot_fov.within_fov(dx, dy, d2) {
                    continue;
                }
                let key = coverage_key_3d(wx, wy, wz, self.config.coverage_resolution_m);
                if coverage.contains(key) {
                    continue;
                }
                if !has_surface_los(
                    input.surfaces_3d,
                    &surface_cols_3d,
                    grid,
                    surface_3d.start_idx,
                    idx,
                    self.config.surface_risk_limit,
                    self.config.surface_max_step_m,
                ) {
                    continue;
                }
                if !coverage.record(key, self.config.max_coverage_cells) {
                    next_resource_exhausted = true;
                    live_coverage_exhausted = true;
                    break;
                }
            }
        } else if !next_resource_exhausted && input.map.live {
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
            let los_origin = if world_to_cell(grid, input.robot_pose.x, input.robot_pose.y)
                .is_some_and(|c| grid.is_free(c.row, c.col))
            {
                input.robot_pose
            } else {
                let (sx, sy) = cell_to_world(grid, analysis.robot_cell.row, analysis.robot_cell.col);
                LtExplorePose2D {
                    x: sx,
                    y: sy,
                    yaw: input.robot_pose.yaw,
                }
            };
            let robot_fov = ObserverFovContext::new(los_origin, &self.config);
            let los_origin_cell = world_to_cell(grid, los_origin.x, los_origin.y);
            'live_cov: for row in min_row..=max_row {
                for col in min_col..=max_col {
                    let position = grid.index(row, col);
                    if analysis.reachable[position] == 0 {
                        continue;
                    }
                    let (x, y) = cell_to_world(grid, row, col);
                    let dx = x - los_origin.x;
                    let dy = y - los_origin.y;
                    let d2 = dx * dx + dy * dy;
                    if d2 > range_sq_hi
                        || (d2 > range_sq_lo && dx.hypot(dy) > self.config.sensor_range_m)
                    {
                        continue;
                    }
                    let key = coverage_key(x, y, self.config.coverage_resolution_m);
                    if coverage.contains(key) {
                        continue;
                    }
                    if !robot_fov.within_fov(dx, dy, d2)
                        || !los_origin_cell.is_some_and(|orig| {
                            has_free_line_of_sight_cells(grid, orig, LtExploreCell { row, col })
                        })
                    {
                        continue;
                    }
                    if !coverage.record(key, self.config.max_coverage_cells) {
                        next_resource_exhausted = true;
                        live_coverage_exhausted = true;
                        break 'live_cov;
                    }
                }
                if (row & 31) == 0 && cancelled() {
                    return finish_without_commit(decision, "cancelled");
                }
            }
        }
        if live_coverage_exhausted && !decision.done && !next_returning_home {
            pushed_goal = None;
            if let Err(err) = apply_complete_or_return(
                &mut decision,
                &mut next_returning_home,
                next_resource_exhausted,
            ) {
                return finish_without_commit(decision, err);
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
        self.seen_3d = if reset {
            has_surfaces_3d
        } else {
            self.seen_3d || has_surfaces_3d
        };
        self.returning_home = next_returning_home;
        self.resource_exhausted = next_resource_exhausted;
        self.global_frontiers = work_frontiers;
        if reset {
            self.selected_goals.clear();
            self.segment_path_override_m = None;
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frontier::CELL_FREE;

    fn make_frontier_grid(width: i32, height: i32) -> Vec<i8> {
        let mut cells = vec![CELL_FREE; (width as usize) * (height as usize)];
        for r in 0..height {
            cells[(r * width + (width - 1)) as usize] = CELL_UNKNOWN;
        }
        cells
    }

    fn live_id(generation: u64) -> ExploreMapIdentity {
        ExploreMapIdentity {
            frame_id: "map".into(),
            session_id: "test".into(),
            map_id: String::new(),
            map_content_epoch: 0,
            reset_epoch: 1,
            generation,
            live: true,
        }
    }

    // Hitting max_keyposes keeps the existing graph intact and cleanly transitions into
    // returning_home all the way back to home (or completes immediately if return_home=0).
    #[test]
    fn max_keyposes_returns_home() {
        let cells = make_frontier_grid(20, 10);
        let grid = GridView {
            width: 20,
            height: 10,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut cfg = LtExploreTareConfig::default();
        cfg.max_keyposes = 3;
        cfg.keypose_min_distance_m = 1.0;
        cfg.keypose_connect_distance_m = 2.5;
        cfg.return_home_when_done = 1;
        cfg.return_home_distance_m = 0.75;
        let mut policy = TarePolicy::new(cfg).unwrap();

        let mk_in = |x: f64, gen: u64| ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D { x, y: 4.5, yaw: 0.0 },
            robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
            stamp_s: gen as f64,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: live_id(gen),
        };

        // Add 3 keyposes: (1.5, 4.5), (3.5, 4.5), (5.5, 4.5).
        assert!(policy.plan(&mk_in(1.5, 1), || false).diagnostics.state_committed);
        assert!(policy.plan(&mk_in(3.5, 2), || false).diagnostics.state_committed);
        let d3 = policy.plan(&mk_in(5.5, 3), || false);
        assert!(d3.diagnostics.state_committed);
        assert_eq!(d3.diagnostics.keypose_nodes, 3);

        // 4th move hits max_keyposes -> transitions cleanly to returning_home without deadlock.
        let d4 = policy.plan(&mk_in(7.5, 4), || false);
        assert!(d4.diagnostics.state_committed);
        assert_eq!(d4.reason, "returning_home");
        assert_eq!(d4.diagnostics.phase, "return_home");
        assert_eq!(d4.diagnostics.keypose_nodes, 3);
        assert!(d4.has_goal && d4.goal_x < 7.5, "expected return waypoint < 7.5, got {}", d4.goal_x);

        // Walking back toward home stays latched in returning_home and progresses to node 1/0.
        let d5 = policy.plan(&mk_in(5.5, 5), || false);
        assert!(d5.diagnostics.state_committed);
        assert_eq!(d5.reason, "returning_home");
        assert!(d5.has_goal && d5.goal_x < 5.5, "expected progress home < 5.5, got {}", d5.goal_x);

        // Reaching home completes cleanly.
        let d6 = policy.plan(&mk_in(1.6, 6), || false);
        assert!(d6.diagnostics.state_committed);
        assert!(d6.done);
        assert_eq!(d6.reason, "exploration_complete");

        // With return_home_when_done == 0, hitting max_keyposes finishes immediately.
        cfg.return_home_when_done = 0;
        let mut p2 = TarePolicy::new(cfg).unwrap();
        let _ = p2.plan(&mk_in(1.5, 1), || false);
        let _ = p2.plan(&mk_in(3.5, 2), || false);
        let _ = p2.plan(&mk_in(5.5, 3), || false);
        let done_dec = p2.plan(&mk_in(7.5, 4), || false);
        assert!(done_dec.diagnostics.state_committed);
        assert!(done_dec.done);
        assert_eq!(done_dec.reason, "exploration_complete");
    }

    // Default max_grid_cells matches 4096x4096 saved occupancy maps, and saturating
    // optional keypose neighbor links never latches returning_home prematurely.
    #[test]
    fn outdoor_grid_and_edge_cap() {
        assert_eq!(LtExploreTareConfig::default().max_grid_cells, 16_777_216);

        let cells = make_frontier_grid(30, 12);
        let grid = GridView {
            width: 30,
            height: 12,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut cfg = LtExploreTareConfig::default();
        cfg.max_keyposes = 10;
        cfg.max_keypose_edges = 13; // 9 backbone + only 4 optional cross-links
        cfg.max_keypose_neighbor_links = 6;
        cfg.keypose_min_distance_m = 1.0;
        cfg.keypose_connect_distance_m = 6.0;
        cfg.return_home_when_done = 1;
        let mut policy = TarePolicy::new(cfg).unwrap();

        for i in 0..10 {
            let x = 1.5 + (i as f64) * 1.2;
            let gen = (i + 1) as u64;
            let dec = policy.plan(
                &ExploreInput {
                    exploration_grid: grid,
                    live_observation_grid: None,
                    robot_pose: LtExplorePose2D { x, y: 5.5, yaw: 0.0 },
                    robot_z: 0.0,
                    surfaces_3d: &[],
                    visited_goals: &[],
                    failed_goals: &[],
                    stamp_s: gen as f64,
                    map_frame: "map",
                    directed_target: None,
                    directed_intent_revision: 0,
                    map: live_id(gen),
                },
                || false,
            );
            assert!(dec.diagnostics.state_committed);
            assert_eq!(dec.diagnostics.keypose_nodes, i + 1);
            assert_ne!(
                dec.reason, "returning_home",
                "optional link cap must not abort to RTH at node {}",
                i + 1
            );
            assert!(dec.has_goal);
        }
        assert_eq!(policy.diagnostics().keypose_edges, 13);
    }
}
