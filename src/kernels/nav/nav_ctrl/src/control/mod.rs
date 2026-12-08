//! Deterministic navigation control-stack kernels:
//! - `VelocitySmoother` (axis validation, zero-crossing deceleration guarantee, deadband, timeouts)
//! - `SplineFollower` (SCAN closed-loop B-spline path follower built on `lingtu_nav_geom::bspline`)
//! - `CommandSafety` & `FinalSafety` decision math (limits, deadband, braking scale, direct yaw clamp)
//!
//! Matches C++ `tracking/smoother.cpp`, `tracking/follower.cpp` (+ `closed_loop_controller.cpp`),
//! `endpoint/nav/safety/command.cpp`, and `endpoint/nav/control/final.cpp` 100%.


mod follower;
mod safety;
mod smoother;
#[cfg(test)]
mod tests;

pub use follower::*;
pub use safety::*;
pub use smoother::*;

const SMOOTHER_EPSILON: f64 = 1e-9;
const FOLLOWER_MAX_YAW_RATE_LIMIT: f64 = 1.0;
const FOLLOWER_SPEED_EPSILON: f64 = 1e-4;
const DIRECT_YAW_MAX_GAP_S: f64 = 0.2;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtNavTwist {
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
}

#[inline(always)]
fn finite_twist(t: LtNavTwist) -> bool {
    t.vx.is_finite() && t.vy.is_finite() && t.wz.is_finite()
}

#[inline(always)]
pub fn linear_speed(cmd: LtNavTwist) -> f64 {
    cmd.vx.hypot(cmd.vy)
}

