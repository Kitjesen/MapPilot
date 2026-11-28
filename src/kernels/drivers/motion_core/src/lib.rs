//! LingTu zero-dependency Rust motion driver safety core (`lingtu_motion_core_rs`).
//!
//! Exposes a non-unwinding `extern "C"` ABI following `src/kernels/CONTRACT.md`:
//! - `std`-only (zero external crates)
//! - `#![forbid(unsafe_code)]` across every domain module
//! - `catch_unwind` + entry pointer validation on every FFI entrypoint
//! - ABI version, struct-size probes, opaque RAII handles, and `lt_motion_last_error`

pub mod common;
pub mod config;
pub mod core;
pub mod freshness;
pub mod posture;
pub mod profile_switch;
pub mod status;
pub mod writer_gate;

mod ffi;
pub use ffi::*;

pub const LT_MOTION_CORE_ABI_VERSION: u32 = 1;

#[cfg(test)]
mod tests;
