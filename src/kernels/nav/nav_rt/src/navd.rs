//! Pure-Rust navigation daemon core components:
//! - `NavdConfig`: CLI and environment configuration compatible with `navd`
//! - `OperatorAuthority`: lease-based teleop claim/hold/release + deadman/freshness gating
//! - `ObstacleScene3D`: 3D `LocalObstacleMap` + `ScanGrid` + `evaluate_final_safety_with_grid`
//! - `GlobalPlanWorker`: async background `PlannerSession` (OctoPlanner3D + `.nav/` cache)
//! - `RollingSegmentPlanner`: A* corridor planner over live `ExplorationExecutionGrid`
//! - `PathTracker`: lookahead & heading-align path follower with smooth deceleration

use std::collections::{HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering as AtomicOrdering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};


use lingtu_mls_core::planner::LtMlsPlannerConfig;
use lingtu_mls_core::{LtMlsMetricRegion, LtMlsPose};
use lingtu_mls_core::session::{
    MapIdentity as MlsMapIdentity, ObservedClearColumn,
    PlanRequest as MlsPlanRequest, PlanResult as MlsPlanResult, PlannerSession, TemporaryOverlay,
    MAX_TEMPORARY_BLOCKED_REGIONS,
};
use lingtu_nav_core::control::{
    apply_braking_scale, evaluate_final_safety_with_grid, linear_speed, LtNavCmdSafetyDecision, LtNavFinalEvalInput, LtNavTwist, LT_SAFETY_REASON_CMD_LIMITED,
};
use lingtu_nav_core::dyn_astar::{DynAStar, LT_SCAN_ASTAR_SUCCESS};
use lingtu_nav_core::local_map::{LocalMapConfig, LocalMapMeta, LocalObstacleMap};
use lingtu_nav_core::motion_layer::{
    LtMotionLayerConfig, LtSensorOrigin, MotionLayer, DYNAMIC_PREDICTION_HORIZON_S,
};
use lingtu_nav_core::plan_manage::search_pool_size;
use lingtu_nav_core::scan_grid::{
    LtScanGridConfig, LtScanNoGoBox, LtScanPrediction, ScanBitmaps, ScanGrid, ScanGridView,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg};

use crate::depth_supplement::{DepthFrame, DepthIntrinsics, DepthStats};
use crate::geofence::GeofenceStore;
use crate::scan_local::{ScanLocalPlanner, ScanPlanOutcome};
use crate::traversability::RigidTransform;


mod authority;
mod config;
mod gates;
mod scene;
mod tracker;
#[cfg(test)]
mod tests;

pub use authority::*;
pub use config::*;
pub use gates::*;
pub use scene::*;
pub use tracker::*;
pub const SEGMENT_CMD_EXECUTE: i32 = 1;
pub const SEGMENT_CMD_CANCEL: i32 = 2;
pub const SEGMENT_STATE_ACCEPTED: i32 = 1;
pub const SEGMENT_STATE_EXECUTING: i32 = 2;
pub const SEGMENT_STATE_REACHED: i32 = 3;
pub const SEGMENT_STATE_FAILED: i32 = 4;
pub const SEGMENT_STATE_CANCELLED: i32 = 5;
pub const SEGMENT_STATE_STALE_BINDING: i32 = 6;

pub fn control_mode_name(mode: i32) -> &'static str {
    match mode {
        enums::NavigationControlMode::AUTONOMY => "autonomy",
        enums::NavigationControlMode::TELEOP => "teleop",
        enums::NavigationControlMode::TELEOP_AVOID => "teleop_avoid",
        _ => "unknown",
    }
}

