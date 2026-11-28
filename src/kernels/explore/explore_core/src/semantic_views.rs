use std::cmp::Ordering;
use std::f64::consts::PI;
use std::time::Instant;

use crate::frontier::{
    cell_to_world, has_free_line_of_sight, world_to_cell, GridView, LtExplorePose2D, CELL_FREE,
    CELL_UNKNOWN,
};
use crate::tare_policy::{
    ExploreDiagnostics, ExploreInput, ExploreMapIdentity, LtExploreCandidate, LtExploreTareConfig,
    TarePolicy,
};

const MAXIMUM_VIEWS: usize = 256;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtExploreCameraView {
    pub pose: LtExplorePose2D,
    pub range_m: f64,
    pub horizontal_fov_rad: f64,
}

#[derive(Clone, Debug, Default)]
pub struct SemanticViewProposals {
    pub map_valid: bool,
    pub map: ExploreMapIdentity,
    pub candidates: Vec<LtExploreCandidate>,
    pub diagnostics: ExploreDiagnostics,
    pub reason: &'static str,
    pub geometry_exhausted: bool,
}

#[inline]
fn ieee_remainder(x: f64, y: f64) -> f64 {
    if !x.is_finite() || !y.is_finite() || y == 0.0 {
        return f64::NAN;
    }
    x - (x / y).round_ties_even() * y
}

fn rejected(reason: &'static str) -> SemanticViewProposals {
    let mut result = SemanticViewProposals::default();
    result.reason = reason;
    result.diagnostics.phase = "rejected";
    result
}

struct CameraFovMatcher {
    yaw: f64,
    half_fov: f64,
    cos_yaw: f64,
    sin_yaw: f64,
    cos_half_fov: f64,
    cos_half_fov_sq: f64,
    full_circle: bool,
    origin_in_fov: bool,
}

impl CameraFovMatcher {
    fn new(pose_yaw: f64, horizontal_fov_rad: f64) -> Self {
        let half_fov = horizontal_fov_rad * 0.5;
        let cos_half_fov = half_fov.cos();
        Self {
            yaw: pose_yaw,
            half_fov,
            cos_yaw: pose_yaw.cos(),
            sin_yaw: pose_yaw.sin(),
            cos_half_fov,
            cos_half_fov_sq: cos_half_fov * cos_half_fov,
            full_circle: half_fov >= PI,
            origin_in_fov: ieee_remainder(-pose_yaw, 2.0 * PI).abs() <= half_fov,
        }
    }

    #[inline]
    fn contains(&self, dx: f64, dy: f64, d2: f64) -> bool {
        if self.full_circle {
            return true;
        }
        if dx == 0.0 && dy == 0.0 {
            return self.origin_in_fov;
        }
        if d2 == 0.0 || !d2.is_finite() {
            return ieee_remainder(dy.atan2(dx) - self.yaw, 2.0 * PI).abs() <= self.half_fov;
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
        ieee_remainder(dy.atan2(dx) - self.yaw, 2.0 * PI).abs() <= self.half_fov
    }
}

fn turning_view<F>(
    grid: &GridView<'_>,
    observed: &GridView<'_>,
    robot_pose: LtExplorePose2D,
    config: &LtExploreTareConfig,
    cancel: &mut F,
) -> Option<LtExploreCandidate>
where
    F: FnMut() -> bool,
{
    let robot_cell = world_to_cell(grid, robot_pose.x, robot_pose.y)?;
    if grid.at(robot_cell.row, robot_cell.col) != CELL_FREE {
        return None;
    }
    let bound = |coordinate: f64, origin: f64, size: i32| -> i32 {
        ((coordinate - origin) / grid.resolution)
            .floor()
            .clamp(0.0, (size - 1) as f64) as i32
    };
    let min_row = bound(robot_pose.y - config.sensor_range_m, grid.origin_y, grid.height);
    let max_row = bound(robot_pose.y + config.sensor_range_m, grid.origin_y, grid.height);
    let min_col = bound(robot_pose.x - config.sensor_range_m, grid.origin_x, grid.width);
    let max_col = bound(robot_pose.x + config.sensor_range_m, grid.origin_x, grid.width);
    let columns = (max_col - min_col + 1) as usize;
    let area = (max_row - min_row + 1) as usize * columns;
    let stride = area
        .div_ceil(config.max_known_map_gain_checks_per_candidate)
        .max(1);
    let range_sq = config.sensor_range_m * config.sensor_range_m;
    let range_sq_lo = range_sq * (1.0 - 1e-12);
    let range_sq_hi = range_sq * (1.0 + 1e-12);
    let mut bearings = Vec::new();
    let mut flat = 0usize;
    while flat < area {
        if cancel() {
            return None;
        }
        let row = min_row + (flat / columns) as i32;
        let col = min_col + (flat % columns) as i32;
        let idx = grid.index(row, col);
        if grid.cells[idx] == CELL_FREE && observed.cells[idx] != CELL_FREE {
            let (x, y) = cell_to_world(grid, row, col);
            let dx = x - robot_pose.x;
            let dy = y - robot_pose.y;
            let d2 = dx * dx + dy * dy;
            if d2 <= range_sq_hi && d2 >= 1e-18 * (1.0 - 1e-12) {
                let mut ok = true;
                if d2 > range_sq_lo || d2 < 1e-18 * (1.0 + 1e-12) {
                    let dist = dx.hypot(dy);
                    if dist > config.sensor_range_m || dist < 1e-9 {
                        ok = false;
                    }
                }
                if ok
                    && has_free_line_of_sight(
                        grid,
                        robot_pose,
                        LtExplorePose2D { x, y, yaw: 0.0 },
                    )
                {
                    bearings.push(dy.atan2(dx));
                }
            }
        }
        flat += stride;
    }
    if bearings.is_empty() {
        return None;
    }
    bearings.sort_by(|a, b| a.total_cmp(b));

    let n = bearings.len();
    let mut best_count = 0usize;
    let mut end = 0usize;
    let mut heading = robot_pose.yaw;
    let mut best_turn = 2.0 * PI;
    for first in 0..n {
        while end < first + n
            && bearings[end % n] + (if end >= n { 2.0 * PI } else { 0.0 }) - bearings[first]
                <= config.sensor_horizontal_fov_rad
        {
            end += 1;
        }
        let last = bearings[(end - 1) % n] + (if end - 1 >= n { 2.0 * PI } else { 0.0 });
        let yaw = ieee_remainder(
            (bearings[first] + last) * 0.5 - config.sensor_yaw_offset_rad,
            2.0 * PI,
        );
        let turn = ieee_remainder(yaw - robot_pose.yaw, 2.0 * PI).abs();
        let count = end - first;
        if count > best_count || (count == best_count && turn < best_turn) {
            best_count = count;
            heading = yaw;
            best_turn = turn;
        }
    }

    Some(LtExploreCandidate {
        x: robot_pose.x,
        y: robot_pose.y,
        z: 0.0,
        yaw: heading,
        score: config.gain_weight * (best_count as f64)
            + config.momentum_weight * (1.0 + best_turn.cos()) * 0.5,
        distance_m: 0.0,
        frontier_size: best_count as i32,
        covered_frontier_cells: 0,
        route_cost_m: 0.0,
        revisit_penalty: 0.0,
        cluster_id: 0,
    })
}

#[inline]
fn clamp_min(value: f64, limit: i32) -> i32 {
    if value <= 0.0 {
        0
    } else if value >= (limit as f64) {
        limit
    } else {
        value as i32
    }
}

#[inline]
fn clamp_max(value: f64, max_inclusive: i32) -> i32 {
    if value < 0.0 {
        -1
    } else if value >= (max_inclusive as f64) {
        max_inclusive
    } else {
        value as i32
    }
}

pub fn propose_semantic_views<F>(
    input: &ExploreInput<'_>,
    reference_heights_m: &[f64],
    history_map: &ExploreMapIdentity,
    history_views: &[LtExploreCameraView],
    mut config: LtExploreTareConfig,
    mut external_cancel: F,
) -> Result<SemanticViewProposals, &'static str>
where
    F: FnMut() -> bool,
{
    let started = Instant::now();
    let elapsed_ms = || started.elapsed().as_secs_f64() * 1000.0;
    let mut cancelled = || external_cancel() || elapsed_ms() >= config.max_plan_time_ms;

    if !input.map.valid() || input.map.live || input.map_frame != input.map.frame_id {
        return Ok(rejected("semantic_search_requires_saved_map"));
    }
    if !history_map.valid()
        || !history_map.same_source(&input.map)
        || history_map.reset_epoch != input.map.reset_epoch
    {
        return Ok(rejected("semantic_search_history_map_mismatch"));
    }

    let source = &input.exploration_grid;
    if source.width <= 0
        || source.height <= 0
        || !source.resolution.is_finite()
        || source.resolution <= 0.0
        || !source.origin_x.is_finite()
        || !source.origin_y.is_finite()
        || (source.width as usize) > config.max_grid_cells / (source.height as usize)
        || (source.width as usize)
            .checked_mul(source.height as usize)
            != Some(source.cells.len())
        || reference_heights_m.len() != source.cells.len()
    {
        return Ok(rejected("invalid_semantic_search_grid"));
    }
    if history_views.len() > MAXIMUM_VIEWS {
        return Ok(rejected("semantic_search_view_limit"));
    }

    let mut query_cells = source.cells.to_vec();
    for i in 0..query_cells.len() {
        if !reference_heights_m[i].is_finite() && query_cells[i] == CELL_FREE {
            query_cells[i] = CELL_UNKNOWN;
        }
    }
    let query_grid = GridView {
        width: source.width,
        height: source.height,
        resolution: source.resolution,
        origin_x: source.origin_x,
        origin_y: source.origin_y,
        cells: &query_cells,
    };

    let mut obs_cells = vec![CELL_UNKNOWN; query_cells.len()];
    for view in history_views {
        if !view.pose.x.is_finite()
            || !view.pose.y.is_finite()
            || !view.pose.yaw.is_finite()
            || !view.range_m.is_finite()
            || view.range_m <= 0.0
            || !view.horizontal_fov_rad.is_finite()
            || view.horizontal_fov_rad <= 0.0
            || view.horizontal_fov_rad > 2.0 * PI
        {
            return Ok(rejected("invalid_camera_search_view"));
        }
        let Some(view_cell) = world_to_cell(&query_grid, view.pose.x, view.pose.y) else {
            continue;
        };
        if query_grid.at(view_cell.row, view_cell.col) != CELL_FREE {
            continue;
        }

        let min_row = clamp_min(
            ((view.pose.y - view.range_m - source.origin_y) / source.resolution).floor() - 1.0,
            source.height,
        );
        let max_row = clamp_max(
            ((view.pose.y + view.range_m - source.origin_y) / source.resolution).ceil() + 1.0,
            source.height - 1,
        );
        let min_col = clamp_min(
            ((view.pose.x - view.range_m - source.origin_x) / source.resolution).floor() - 1.0,
            source.width,
        );
        let max_col = clamp_max(
            ((view.pose.x + view.range_m - source.origin_x) / source.resolution).ceil() + 1.0,
            source.width - 1,
        );
        let range_sq = view.range_m * view.range_m;
        let range_sq_lo = range_sq * (1.0 - 1e-12);
        let range_sq_hi = range_sq * (1.0 + 1e-12);
        let fov = CameraFovMatcher::new(view.pose.yaw, view.horizontal_fov_rad);

        for row in min_row..=max_row {
            if cancelled() {
                return Ok(rejected("cancelled"));
            }
            let cell_y = source.origin_y + (row as f64 + 0.5) * source.resolution;
            let dy = cell_y - view.pose.y;
            let dy_sq = dy * dy;
            if dy_sq > range_sq_hi {
                continue;
            }
            let row_offset = (row as usize) * (source.width as usize);
            for col in min_col..=max_col {
                let index = row_offset + (col as usize);
                if query_cells[index] != CELL_FREE || obs_cells[index] == CELL_FREE {
                    continue;
                }
                let x = source.origin_x + (col as f64 + 0.5) * source.resolution;
                let dx = x - view.pose.x;
                let d2 = dx * dx + dy_sq;
                if d2 > range_sq_hi
                    || (d2 > range_sq_lo && dx.hypot(dy) > view.range_m)
                    || !fov.contains(dx, dy, d2)
                    || !has_free_line_of_sight(
                        &query_grid,
                        view.pose,
                        LtExplorePose2D {
                            x,
                            y: cell_y,
                            yaw: 0.0,
                        },
                    )
                {
                    continue;
                }
                obs_cells[index] = CELL_FREE;
            }
        }
    }

    if cancelled() {
        return Ok(rejected("cancelled"));
    }

    let obs_grid = GridView {
        width: source.width,
        height: source.height,
        resolution: source.resolution,
        origin_x: source.origin_x,
        origin_y: source.origin_y,
        cells: &obs_cells,
    };
    config.return_home_when_done = 0;
    let mut policy = TarePolicy::new(config)?;
    let turning = turning_view(&query_grid, &obs_grid, input.robot_pose, &config, &mut cancelled);
    if cancelled() {
        return Ok(rejected("cancelled"));
    }

    let query_input = ExploreInput {
        exploration_grid: query_grid,
        live_observation_grid: Some(obs_grid),
        robot_pose: input.robot_pose,
        visited_goals: &[],
        stamp_s: input.stamp_s,
        map_frame: input.map_frame,
        directed_target: input.directed_target,
        directed_intent_revision: input.directed_intent_revision,
        map: input.map.clone(),
    };
    let decision = policy.plan(&query_input, &mut cancelled);
    if !decision.diagnostics.state_committed {
        return Ok(rejected(decision.reason));
    }

    let mut result = SemanticViewProposals {
        map_valid: true,
        map: input.map.clone(),
        candidates: decision.candidates,
        diagnostics: decision.diagnostics,
        reason: decision.reason,
        geometry_exhausted: decision.done,
    };

    if let Some(turn_cand) = turning {
        if !result.geometry_exhausted {
            result.candidates.push(turn_cand);
            result
                .candidates
                .sort_by(|a, b| b.score.partial_cmp(&a.score).unwrap_or(Ordering::Equal));
            result.candidates.truncate(config.max_candidates as usize);
            if !decision.has_goal {
                result.reason = "selected_camera_turn";
                result.diagnostics.phase = "camera_turn";
            }
        }
    }

    for candidate in &mut result.candidates {
        if let Some(cell) = world_to_cell(source, candidate.x, candidate.y) {
            candidate.z = reference_heights_m[source.index(cell.row, cell.col)];
        }
    }
    if result.geometry_exhausted {
        result.reason = "camera_search_geometry_covered";
    }
    result.diagnostics.state_committed = false;
    result.diagnostics.planning_time_ms = elapsed_ms();
    Ok(result)
}
