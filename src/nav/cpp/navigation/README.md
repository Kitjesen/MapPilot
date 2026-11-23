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
| `executor.hpp` / `executor.cpp` | `Executor` lifecycle, map-frame reference projection, kinematic estimation, SCAN `LocalPlanRequest` assembly, spline tracking handoff, and bounded local-blockage replan signaling. |
| `teleop_intent.cpp` | `Executor::tickIntent` assisted-teleop corridor anchoring and off-center rejoin. |
| `stairs.hpp` / `stairs.cpp` | Stair segment matching (`resolveStairSegments`), landing approach/traversal/restore state machine (`StairTraversal`), local path width gating, and landing reference adaptation (`adaptStairReference`). |

## Key Invariants

- **Single coordinate frame (`map`)**: Global routes, `ExecutionObservation::collision`, robot kinematics, SCAN spline trajectories, and diagnostic previews share `map` coordinates. Frame-epoch changes (`observation.frame_epoch`) discard stale references and active splines immediately.
- **3D geometry ownership**: `Executor` consumes only 3D waypoints, 3D `LocalCollisionMapView`, and optional 3D `collision::Body` / `NoGoRegion` / `PredictionView` inputs; 2D traversability grids do not enter `Executor`.
- **Position-only task arrival**: `atGoal()` checks planar distance (`goalToleranceM` / `goal_reached_m`) and vertical distance (`goal_height_tolerance_m`) against `requestedGoal` (when set) or `route.back()`, without synthesizing terminal yaw turns.
- **Stair profile safety**: `StairTraversal` stops the full footprint on the entry landing before requesting a gait switch, holds motion until driver read-back confirms readiness, enforces tread lateral bounds on local paths, and retains active stair restoration across route cancellations until the footprint clears onto a landing.
