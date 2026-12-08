//! Single-source-of-truth OctoPlanner3D planning session, `.nav/` disk cache,
//! temporary-overlay validation, live obstacle clearing, and slice projection.

use std::fmt;
use std::time::{Instant, UNIX_EPOCH};

use crate::planner::{
    LtMlsExternalBlockedRegion, LtMlsPlanMeta, LtMlsPlannerConfig,
    LT_MLS_SLICE_CANCELLED, LT_MLS_SLICE_GRID_LIMIT, LT_MLS_SLICE_OK,
};
use crate::route_check::{LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use crate::{
    GraphConfig, PlannerState, SurfaceConfig, LT_MLS_QUERY_BUDGET, LT_MLS_QUERY_CANCELLED,
    LT_MLS_QUERY_EDGE_SEARCH, LT_MLS_QUERY_ENDPOINT_ATTACH, LT_MLS_QUERY_GOAL_ATTACH,
    LT_MLS_QUERY_ROUTE_GEOMETRY, LT_MLS_QUERY_START_ATTACH,
};


mod config;
mod runner;
#[cfg(test)]
mod tests;

pub use config::*;
pub use runner::{run_plan_once, PlannerSession};

pub const MAX_TEMPORARY_BLOCKED_REGIONS: usize = 64;
pub const MAX_TEMPORARY_OVERLAY_RASTER_CELLS: f64 = 500_000.0;
pub const DEFAULT_SLICE_MAX_CELLS: u64 = 250_000;
pub const PREPARATION_PROFILE_LEN: usize = 13;

const METRIC_TOLERANCE_EPSILON_M: f64 = 1e-6;
const DEFAULT_MAX_ITERATIONS: i32 = 500_000;
const DEFAULT_ROBOT_RADIUS_FALLBACK_M: f64 = 0.20;
const DEFAULT_FLOOR_CHANGE_PENALTY: f64 = 4.0;
const DEFAULT_MAX_STEP_HEIGHT_M: f64 = 0.23;
const DEFAULT_SAME_FLOOR_Z_TOLERANCE_M: f64 = 0.75;
const DEFAULT_OBSTACLE_CLEARANCE_WEIGHT: f64 = 0.5;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SessionError(pub String);

impl fmt::Display for SessionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for SessionError {}

/// Stable identity of a saved map asset.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MapIdentity {
    pub map_id: String,
    pub content_epoch: i64,
    pub frame_id: String,
}

impl MapIdentity {
    pub fn new(
        map_id: impl Into<String>,
        content_epoch: i64,
        frame_id: impl Into<String>,
    ) -> Self {
        Self {
            map_id: map_id.into(),
            content_epoch,
            frame_id: frame_id.into(),
        }
    }

    pub fn is_valid(&self) -> bool {
        !self.map_id.is_empty() && self.content_epoch > 0 && !self.frame_id.is_empty()
    }

    /// A map is identified by `map_id` and `content_epoch`; `frame_id` is a label.
    pub fn same_map(&self, other: &Self) -> bool {
        self.map_id == other.map_id && self.content_epoch == other.content_epoch
    }
}

/// Request-scoped temporary blockage cylinders overlaying an immutable map.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TemporaryOverlay {
    pub revision: u64,
    pub frame_epoch: u64,
    pub obstacle_generation: u64,
    pub blocked_regions: Vec<LtMlsExternalBlockedRegion>,
}

impl TemporaryOverlay {
    pub fn is_empty(&self) -> bool {
        self.blocked_regions.is_empty()
    }
}

/// Global planning request consumed by [`PlannerSession::run`] and [`run_plan_once`].
#[derive(Clone, Debug)]
pub struct PlanRequest {
    pub start: LtMlsPose,
    pub goal: LtMlsPose,
    pub options: LtMlsPlannerConfig,
    pub temporary_overlay: TemporaryOverlay,
}

impl Default for PlanRequest {
    fn default() -> Self {
        Self {
            start: LtMlsPose::default(),
            goal: LtMlsPose::default(),
            options: default_planner_config(),
            temporary_overlay: TemporaryOverlay::default(),
        }
    }
}

/// Result of a global route query.
#[derive(Clone, Debug)]
pub struct PlanResult {
    pub ok: bool,
    pub reached_goal: bool,
    pub cancelled: bool,
    pub failure_reason: String,
    pub path: Vec<LtMlsPose>,
    pub goal_error_m: f64,
    pub goal_xy_error_m: f64,
    pub goal_z_error_m: f64,
    pub elapsed_ms: f64,
    pub options: LtMlsPlannerConfig,
    pub meta: LtMlsPlanMeta,
    pub rust_fallback: bool,
    pub rust_failure_kind: &'static str,
    pub rust_failure: String,
    pub rust_failure_stage: &'static str,
    pub rust_query_failures: u32,
    pub rust_geometry_rejections: u32,
    pub rust_other_failures: u32,
    pub overlay_revision: u64,
    pub overlay_frame_epoch: u64,
    pub overlay_obstacle_generation: u64,
}

/// Result of a 2D height-slice traversability projection.
#[derive(Clone, Debug)]
pub struct ProjectionResult {
    pub available: bool,
    pub reason: String,
    pub resolution: f64,
    pub rows: i32,
    pub cols: i32,
    pub origin: LtMlsPoint,
    pub reference_z: f64,
    pub cells: Vec<u8>,
}

/// World-frame cleared column passed to [`PlannerSession::clear_observed`].
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMlsObservedClearColumn {
    pub x: f64,
    pub y: f64,
    pub floor_z: f64,
    pub clear_min_z: f64,
    pub clear_max_z: f64,
}

pub type ObservedClearColumn = LtMlsObservedClearColumn;

/// Result of non-blocking in-memory obstacle clearing.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMlsLiveClearResult {
    pub cleared_cells: u64,
    pub resolution_m: f64,
    pub applied: u8,
    pub _pad: [u8; 7],
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LiveClearResult {
    pub applied: bool,
    pub cleared_cells: u64,
    pub resolution_m: f64,
}

/// Session lifecycle counters exposed for observability and benchmarks.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LtMlsSessionStats {
    pub map_load_count: u64,
    pub prepare_count: u64,
    pub cache_load_count: u64,
}

pub type SessionStats = LtMlsSessionStats;

