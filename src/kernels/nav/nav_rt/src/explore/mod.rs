//! Pure-Rust exploration control, run lifecycle, goal/segment state machines,
//! input validation, and saved occupancy grid loading for `lingtu_explore_dds`.

use std::collections::HashSet;
use std::fs;
use std::path::Path;

use lingtu_explore_core_rs::{
    ExploreMapIdentity, GridView, LtExplorePose2D, CELL_FREE, CELL_OCCUPIED, CELL_UNKNOWN,
};
use lingtu_map_core_rs::grids::decode_occupancy_npz;
use lingtu_zenoh_bus::generated::enums;


mod commands;
mod control;
mod lifecycle;
mod snapshot;

pub use commands::*;
pub use control::*;
pub use lifecycle::*;
pub use snapshot::*;

pub const MAX_DIRECTED_TTL_S: f64 = 3600.0;
pub const MAX_COORD_M: f64 = 1_000_000.0;
pub const MOTION_STOP_RESERVE: usize = 4;
pub const SEGMENT_CMD_EXECUTE: i32 = 1;
pub const SEGMENT_CMD_CANCEL: i32 = 2;
pub const SEGMENT_STATE_ACCEPTED: i32 = 1;
pub const SEGMENT_STATE_EXECUTING: i32 = 2;
pub const SEGMENT_STATE_REACHED: i32 = 3;
pub const SEGMENT_STATE_FAILED: i32 = 4;
pub const SEGMENT_STATE_CANCELLED: i32 = 5;
pub const SEGMENT_STATE_STALE_BINDING: i32 = 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Route {
    Map,
    Live,
}

impl Route {
    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "map" => Some(Self::Map),
            "live" => Some(Self::Live),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Map => "map",
            Self::Live => "live",
        }
    }

    pub fn uses_live_segment(self) -> bool {
        self == Self::Live
    }
}

pub fn valid_run_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= 128
        && id.bytes().all(|b| b.is_ascii_graphic())
}

pub fn canonical_route_map_id(route: Route, map_id: &str, content_epoch: i64) -> bool {
    match route {
        Route::Live => map_id.is_empty() && content_epoch == 0,
        Route::Map => !map_id.is_empty() && content_epoch > 0,
    }
}

#[allow(clippy::too_many_arguments)]
pub fn canonical_snapshot_binding(
    route: Route,
    expected_session: &str,
    expected_map_id: &str,
    expected_epoch: i64,
    snap_session: &str,
    snap_live: bool,
    snap_map_id: &str,
    snap_epoch: i64,
) -> bool {
    !expected_session.is_empty()
        && snap_session == expected_session
        && snap_live == route.uses_live_segment()
        && canonical_route_map_id(route, expected_map_id, expected_epoch)
        && canonical_route_map_id(route, snap_map_id, snap_epoch)
        && snap_map_id == expected_map_id
        && snap_epoch == expected_epoch
}

pub fn same_map_epoch(a: &ExploreMapIdentity, b: &ExploreMapIdentity) -> bool {
    a.same_source(b) && a.reset_epoch == b.reset_epoch
}

pub fn is_terminal_run_state(state: i32) -> bool {
    matches!(
        state,
        enums::ExplorationRunState::COMPLETED
            | enums::ExplorationRunState::CANCELLED
            | enums::ExplorationRunState::FAILED
    )
}

pub fn is_known_goal_state(state: i32) -> bool {
    matches!(
        state,
        enums::NavigationGoalState::PLANNING
            | enums::NavigationGoalState::PATH_ACTIVE
            | enums::NavigationGoalState::FAILED
            | enums::NavigationGoalState::REACHED
            | enums::NavigationGoalState::CANCELLED
            | enums::NavigationGoalState::PAUSED
    )
}

pub fn goal_state_name(state: i32) -> &'static str {
    match state {
        enums::NavigationGoalState::PLANNING => "planning",
        enums::NavigationGoalState::PATH_ACTIVE => "path_active",
        enums::NavigationGoalState::FAILED => "failed",
        enums::NavigationGoalState::REACHED => "reached",
        enums::NavigationGoalState::CANCELLED => "cancelled",
        enums::NavigationGoalState::PAUSED => "paused",
        _ => "unknown",
    }
}

pub fn is_terminal_segment_state(state: i32) -> bool {
    matches!(
        state,
        SEGMENT_STATE_REACHED
            | SEGMENT_STATE_FAILED
            | SEGMENT_STATE_CANCELLED
            | SEGMENT_STATE_STALE_BINDING
    )
}

// ============================================================================
// Owned Grid & Input Gate (TF / Odometry / ExplorationGrid / Saved Occupancy)
// ============================================================================

