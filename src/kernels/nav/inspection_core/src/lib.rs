//! LingTu zero-dependency Rust inspection mission executor, task-event outbox,
//! and filesystem route/checkpoint store (`lingtu_inspection_core_rs`).
//!
//! Conforms to `src/kernels/CONTRACT.md`:
//! - `std`-only, zero external crates (`staticlib` + `rlib`)
//! - `#[forbid(unsafe_code)]` on all domain, validation, codec, and store modules
//! - Non-unwinding `extern "C"` boundary with ABI version and struct-size probes

#[forbid(unsafe_code)]
pub mod executor;
#[forbid(unsafe_code)]
pub mod store;
#[forbid(unsafe_code)]
pub mod types;

pub mod ffi;
pub mod store_c_api;

#[cfg(test)]
mod tests;

pub use executor::{
    reconcile_task_event_after_restart, Executor, TaskEventOutbox, ACTION_TIMEOUT_S,
    ARRIVAL_FUTURE_TOLERANCE_S, ARRIVAL_MAX_SAMPLE_GAP_S, ARRIVAL_SAMPLE_MAX_AGE_S,
    OUTBOX_DEFAULT_CAPACITY, OUTBOX_DEFAULT_FLUSH_LIMIT, SETTLING_TIMEOUT_S,
    STABLE_ANGULAR_SPEED_RADPS, STABLE_DURATION_S, STABLE_LINEAR_SPEED_MPS, STABLE_SAMPLE_COUNT,
};
pub use store::{
    atomic_publish_file, route_list_to_json, route_to_json, run_status_to_json,
    task_event_to_json, CheckpointLoadResult, CheckpointLoadState, Store, StoreResult,
};
pub use types::*;
