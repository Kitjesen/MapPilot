//! LingTu pure-Rust motion driver safety kernel and runtime (`lingtu_motion_core_rs`).
//!
//! Domain safety modules (`common`, `config`, `core`, `posture`, `status`)
//! remain `#![forbid(unsafe_code)]`.
//! `runtime` implements the unified `lingtu_driver` daemon (Zenoh bus, DOSO
//! Brainstem gRPC adapter, Unitree Go2 adapter, and real-time control loop).

pub mod common;
pub mod config;
pub mod core;
pub mod posture;
pub mod profile_switch;
pub mod runtime;
pub mod status;

#[cfg(test)]
mod tests;
