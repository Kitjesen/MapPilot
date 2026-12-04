//! LingTu pure-Rust motion driver safety kernel and runtime (`lingtu_motion_core_rs`).
//!
//! Domain safety modules (`common`, `config`, `core`, `freshness`, `posture`,
//! `profile_switch`, `status`, `writer_gate`) remain `#![forbid(unsafe_code)]`.
//! `runtime` implements the unified `lingtu_driver` daemon (Zenoh bus, DOSO
//! Brainstem gRPC adapter, Unitree Go2 adapter, and real-time control loop).

pub mod common;
pub mod config;
pub mod core;
pub mod freshness;
pub mod posture;
pub mod profile_switch;
pub mod runtime;
pub mod status;
pub mod writer_gate;

#[cfg(test)]
mod tests;
