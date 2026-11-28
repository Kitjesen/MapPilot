# `src/nav/cpp/navigation`

`lingtu_nav_navigation` executes an admitted 3D global route or assisted-teleop
motion intent in the `map` frame through local SCAN planning and B-spline tracking.
It outputs pre-safety `ExecutionOutput` (`cmd_vel`, tracking diagnostics, local
preview paths, stair profile transitions, and local blockage evidence); endpoint
`FinalControl` and `lingtu-driver` own final command arbitration and hardware output.

## Files

| File | Responsibility |
| --- | --- |
| `route.hpp` | `Route` value activated from global planning (3D waypoints, stair segments, body geometry, support height metadata, terminal tolerances). |
| `executor.hpp` / `executor.cpp` | `Executor` lifecycle, map-frame reference projection, kinematic estimation, SCAN `LocalPlanRequest` assembly, spline tracking handoff, and thin RAII integration of Rust `lingtu_nav_core::recovery::BlockageGate` (pure-yaw alignment clearance gate and static local-blockage replan escalation). |
| `recovery.hpp` / `recovery.cpp` | Thin C++ RAII shim over Rust `lingtu_nav_core::recovery::RotateRecovery` (two-phase 3D recovery: `EscapeTranslate` + deadband-safe `Rotate`). |
| `teleop_intent.cpp` | `Executor::tickIntent` assisted-teleop corridor anchoring and off-center rejoin. |
| `stairs.hpp` / `stairs.cpp` | Stair segment matching (`resolveStairSegments`), landing approach/traversal/restore state machine (`StairTraversal`), local path width gating, and landing reference adaptation (`adaptStairReference`). |

## Key Invariants

- **Single coordinate frame (`map`)**: Global routes, `ExecutionObservation::collision`, robot kinematics, SCAN spline trajectories, and diagnostic previews share `map` coordinates. Frame-epoch changes (`observation.frame_epoch`) discard stale references and active splines immediately.
- **3D geometry ownership**: `Executor` consumes only 3D waypoints, 3D `LocalCollisionMapView`, and optional 3D `collision::Body` / `NoGoRegion` / `PredictionView` inputs; 2D traversability grids do not enter `Executor`.
- **Position-only task arrival**: `atGoal()` checks planar distance (`goalToleranceM` / `goal_reached_m`) and vertical distance (`goal_height_tolerance_m`) against `requestedGoal` (when set) or `route.back()`, without synthesizing terminal yaw turns.
- **Stair profile safety**: `StairTraversal` stops the full footprint on the entry landing before requesting a gait switch, holds motion until driver read-back confirms readiness, enforces tread lateral bounds on local paths, and retains active stair restoration across route cancellations until the footprint clears onto a landing.
- **Three-layer closed-loop 3D recovery (Rust `lingtu_nav_core` ABI v7)**:
  1. **Blockage escalation & memory (`recovery::BlockageGate` + `nav_fsm::NavFsm`)**: Static `NearFieldStop` (once decelerated below `0.1 m/s`) and dual-walled pure-yaw `local_turn_blocked` accumulate `local_block_replan_timeout_s` only when `prediction_count == 0` (preserving pedestrian holds); single-sided walls on large (`> 1.5 rad`) pure-yaw turns flip monotonically to the clear opposite arc. Located blockages (including near-start deferred blockages) count toward 3 replans before escalating to `Recovering`, retain `blocked_regions_` across retries `1..max-1`, re-anchor progress after recovery so backup displacement is not miscounted as forward progress, and enforce `>= 1.0 s` backoff on `recovery_surrounded_blocked`.
  2. **Two-phase 3D recovery (`recovery::RotateRecovery` + `scan_grid::ScanGridView`)**:
     - *Phase A (`EscapeTranslate`)* triggers when `±90°` turn clearance is blocked, `!poseClear`, forward `0.48 m` is blocked, or retrying. Probes 8 directions (non-forward `-X` / `±150°` / `±90°` first, preferring open `0.70 m` / `0.48 m` runway over shorter steps) via `ScanGridView::escape_clear` (zero-margin physical clearance + inflated destination occupancy covering cliff/pit negative obstacles + dynamic-prediction veto). Completes the initial `escape_distance_m` (`0.35 m`) before early turn exit, extends smoothly up to `>= 3.0 m` in deep narrow corridors until `90°` turn opens, and finishes straight (`escape_recovery_done`) rather than wedging diagonally if turning remains blocked.
     - *Phase B (`Rotate`)* picks the wider clear arc, enforces the locomotion yaw deadband floor (`min_rotate_speed = 0.35 rad/s`), checks `<= 0.25 rad` sub-stepped `turn_clear` every tick, and exits early only once rotated `>= 0.60 rad` (`0.45 rad` after `>= 0.20 m` escape) with `forward_clear(0.60)`.
  3. **Final 3D safety gate (`control::evaluate_final_safety_with_grid` via endpoint `FinalControl`)**: Routes recovery through `FinalMode::kAutonomyRecovery` — enforces 3D braking on translation, allows `try_recovery_margin_escape` only when near-stationary or aligned low-speed with stopping distance `<= 0.48 m` and `boundary_departure_free && cylinder_occupancy == 0` (preserving zero-margin, cliff/pit, no-go, and dynamic-prediction checks), and keeps pure-yaw rotation recovery free of teleop reaction-time attenuation.
