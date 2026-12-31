//! Online 3D MLS route query and session surface.
//!
//! Consumes a prebuilt `.nav/` cache artifact (falling back to [`crate::offline`]
//! on cold miss) and serves bounded A* / ALT queries, ground elevation queries,
//! request-scoped temporary obstacle overlays, and in-memory live ray clearing.

pub use crate::ground_query::{GroundQueryFailure, LtMlsGroundConfig};
pub use crate::planner::{LtMlsExternalBlockedRegion, LtMlsPlanMeta, LtMlsPlannerConfig};
pub use crate::query::{QueryError, QueryStage};
pub use crate::route_check::{LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
pub use crate::session::{
    default_planner_config, preparation_profile, run_plan_once, sanitize_planner_config,
    validate_temporary_overlay, LiveClearResult, MapIdentity, ObservedClearColumn, PlanRequest,
    PlanResult, PlannerSession, SessionError, SessionStats, TemporaryOverlay,
};
