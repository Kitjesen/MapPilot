//! Pure-Rust deterministic person-following core without Python or middleware dependencies.

#![forbid(unsafe_code)]

pub mod byte_track;
pub mod candidates;
pub mod codec;
pub mod counting;
pub mod engine;
pub mod motion;
pub mod person_tracker;
pub mod projection;
pub mod tasks;
pub mod types;

#[cfg(test)]
mod tests;

pub use engine::FollowEngine;
pub use motion::{
    wrap_angle, BreadcrumbTrail, FollowGoalPolicy, LostTargetSearch, SearchAction,
    StandoffHysteresis, StandoffState, TrailGoal,
};
pub use person_tracker::PersonTracker;
pub use types::*;
