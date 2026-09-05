# SCAN local planner

This directory contains LingTu's ROS-free port of
[wuyi2121/SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) pinned to
commit `348e8a590a50a5a6bbab8d8c6dcfd171f009be26`.

The algorithm sources live under [`upstream/`](upstream/UPSTREAM.md). The
documented LingTu adaptations are measured-position reference reanchoring and
explicit Follower execution-phase feedback. Continuous replans retain the old
spline's velocity/acceleration at its executed phase; only new references and
recovery use measured velocity with zero acceleration. The initializer,
Projected DynAStar, rebound optimizer, B-spline math and controller equations
remain upstream code. The adapted FSM's spline output and scheduling are not
claimed to be identical to the upstream ROS execution.

This is the port's equivalence contract, not a claim that a passing unit suite
proves every upstream execution or robot behavior. Upstream differential
results, MuJoCo runs, and field measurements are separate evidence.

The integration boundaries are:

- `grid.*` exposes Mapd's complete inflated bitmap through the official
  `GridMap::getInflateOccupancy()` query. It does not build, inflate, score, or
  smooth another map.
- `backend.*` converts `LocalPlanRequest` odometry and Route/MotionIntent into
  official FSM inputs, then converts the emitted B-spline message into
  `SplineTarget`.
- `task.*` owns one serialized worker with the upstream timer
  semantics: the FSM callback runs at 100 Hz and the future-collision callback
  runs independently at 20 Hz. The last published trajectory remains active
  until the FSM publishes a replacement or an emergency stop, matching the
  official controller/topic behavior.
- `tracking/follower.*` adapts `SplineTarget` to the official closed-loop
  controller. CMU `PathTarget` continues through its separate path follower.

The SCAN core contains no DDS, Product, freshness, final-control, Route cost,
partial-path, virtual-boundary, custom slope, or fallback logic. Endpoint input
readiness owns `local_collision_stale`; an expired collision layer is not
reported as an official `no_path` result.

Mapd uses the upstream map profile: `0.05 m`, `200 x 200 x 100`, `5 m` rays,
`p_hit=0.85`, `p_miss=0.30`, `p_min=0.12`, `p_max=0.98`, and `p_occ=0.80`.
Inflation is maintained incrementally when occupancy changes. The SCAN profile
disables time-based occupancy decay: cells clear only through ray misses or a
rolling-window eviction, as in the pinned upstream GridMap. Thunder replaces
the upstream robot geometry with its configured twin-cylinder radius and
offset. The ring buffer and packed collision bitmap only reduce memory moves
and DDS payload; they preserve the logical GridMap result. Product speed limits
may be lower than the upstream launch defaults; they are explicit runtime
inputs and do not change the SCAN equations.

`nav` and `teleop_avoid` select `scan` by default and run the SCAN FSM and
controller at 100 Hz; future-collision checks run at the upstream 20 Hz.
`cmu` remains an explicit backend option and is not deleted or used as a silent
fallback.

## Goal-to-motion flow

```text
saved map + goal -> OctoPlanner3D -> complete map-frame Route
                                           |
LiDAR + pose -> Mapd -> inflated bitmap ----+--> SCAN FSM / PlannerManager
                                                    |
                                      committed timed B-spline
                                                    |
live map-frame body pose ----------------------> Follower
                                                    |
                                      body-frame vx / vy / wz
                                                    |
                                           FinalControl -> Driver
```

The full Route supplies the upstream `REFERENCE_PATH` input, not direct motor
commands. SCAN selects a local target, constructs its polynomial/B-spline seed,
uses Projected DynAStar around colliding seed segments, runs rebound optimization
and checks/reallocates trajectory time before publishing a complete spline.
Teleop avoidance supplies a local reference derived from the operator intent
instead of a global Route; it uses the same SCAN planning/tracking pipeline.

The worker schedules a 100 Hz FSM callback and a separate 20 Hz future-collision
callback. These are two timer deadlines on one serialized owner, not two workers
or a new task per tick. A 100 Hz FSM does not mean 100 optimizations per second:
only the relevant FSM states plan. The endpoint Follower runs at 100 Hz and keeps
tracking the committed spline until replacement, pause or stop. Long computation
can delay a callback; the configured frequency is not measured deadline evidence.

At each Follower tick, the controller evaluates the spline's reference position
and velocity at its executed phase, adds proportional position-error feedback,
rotates the resulting world/map velocity into body coordinates, and applies the
resolved axis limits. A large heading error freezes translation and execution
phase while turning. New trajectory IDs start at phase zero. The spline is a
fixed timed curve, not a curve translated to the robot on every display frame.

## Motion limit ownership

[`runtime/config/build.cpp`](../../../endpoint/nav/runtime/config/build.cpp)
resolves the existing Product/RunPlan parameters before constructing SCAN:

| Parameter | Effective use |
| --- | --- |
| `path_follower_max_speed_mps` | Reference-speed budget, capped by the resolved SCAN controller capability |
| `path_follower_max_accel_mps2` | SCAN trajectory acceleration constraint; not a per-tick command slew limiter |
| `scan_follower.max_vx_mps / max_vy_mps` | Body-axis controller limits, each capped by the active mode's final speed limit |
| `scan_follower.max_yaw_rate_rad_s` | Controller yaw limit, capped by the active mode's final yaw limit |

The active final boundary remains unchanged: autonomy uses the path-follower
Product limits; teleop avoidance uses the teleop limits. Thus the current
`teleop_avoid` profile resolves to 0.5 m/s reference/forward maximum and retains
the stricter 0.35 m/s lateral maximum. Its Product explicitly declares the
previous SCAN trajectory acceleration of 0.5 m/s², avoiding the generic 1.0 m/s²
default when configuration is wired through. Executor and status use the same resolved
reference-speed budget. CMU's parameter mapping is unchanged.

The final safety boundary is retained, but normal SCAN commands no longer rely
on it to remove the mismatch between a 0.75 m/s controller and a 0.5 m/s Product.
No generic smoother, new heading threshold, gain change or tracking-error freeze
was added. Upstream heading freeze/release and feedback saturation can still
produce tracking transients. Configuration/Follower regression tests do not
prove that Thunder's physical tracking peak or turn oscillations are eliminated.

## Input lifetime and scheduling

`Task::update()` borrows caller views only during the call. Task takes one
immutable copy when the reference generation changes; input and timer work
share that copy. The endpoint's immutable collision storage is shared when
available; borrowed bitmaps are copied once per map epoch/generation. Neither
100 Hz FSM nor 20 Hz collision callbacks copy the full reference route.

Mapd rebuilds the exported collision bitmap only when its collision generation
changes (including a sliding-window change). Repeated observations still
advance timestamp/sequence, so content reuse does not conceal a dead sensor.
Resetting the map epoch clears the snapshot before it can be reused. Returning
Mapd snapshots and DDS serialization still copy bytes; this is not an end-to-end
zero-copy claim.

Configuration of the CMU path library stops at the Planner facade. SCAN Task
has no path-library argument and obtains its parameters at construction.
