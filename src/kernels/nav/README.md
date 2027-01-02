# Native 3D Navigation & Planning Stack (`src/kernels/nav/`)

Pure-Rust, ROS-free 3D navigation and planning stack for quadruped robots. All
online planning, 3D collision checking, trajectory optimization, recovery, and
motion arbitration run natively inside `navd` over typed Zenoh/XCDR1 topics.

## 4-Layer Architecture & Acyclic Crate DAG

```text
  Saved map (.pcd + .nav cache)          Live LiDAR + Depth + Odom/TF + Glass
               │                                          │
               ▼                                          ▼
  [1] Global Planner (toponav)          [2] 3D Sensors, Geometry & Local Scene
      Multi-level surface graph              nav_sensors: TransformBuffer, DepthSupplement,
      ALT / A* + no-go / block overlays                   DepthShmReader, GlassBarrierTracker
               │                             nav_geom:    BodyProfile3d, ScanGrid
               │  3D map-frame polyline      nav_local:   LocalObstacleMap,
               │                                          LocalSurfaceClassifier,
               │                                          LocalEsdf3d, MotionLayer, DynAStar
               └──────────────┬───────────────────────────┘
                              ▼
               [3] 3D Local Control, Teleop Avoid & FSM (nav_ctrl)
                   Mppi3dController   (sampled 3D rollout over ScanGrid + ESDF + MotionLayer)
                   TeleopAvoidPlanner (assisted obstacle/cliff avoidance in teleop_avoid)
                   NavFsm             (blockage tracking, backoff, background replan, budget)
                   RotateRecovery     (atomic EscapeTranslate / Rotate with 0.50 m forward-open check)
                   LtNavSmoother + evaluate_final_safety_with_grid_pitched
                              │
                              ▼
               [4] Runtime Daemons & Operator Tools (Independent Binaries)
                   nav_rt (navd only):  OperatorAuthority, freshness gates, Unified ActiveGoal,
                                        GeofenceStore, declarative NavdConfig
                   nav_mission:         WaypointMission planning, ordering & checkpoints
                   traversability_rt:   lingtu_traversability_dds (3D rolling traversability)
                   explore_rt:          lingtu_explore_dds (in ../explore/explore_rt/)
                   nav_client:          lingtu_nav_control CLI + C ABI shared library
                   operator_keyboard:   low-latency native WASD Zenoh keyboard teleop
                              │
                              ▼
                   /nav/cmd_vel  ──►  lingtu_driver  ──►  Robot Hardware
```

Crate dependency direction (strictly acyclic — `nav_rt` has zero dependency on `explore_rt`, `traversability_rt`, `operator_keyboard`, or `sim_adapters`):

```text
nav_geom ◄── nav_local ◄── nav_ctrl ◄── nav_core (facade)
                                              ▲
nav_sensors ──┬───────────────────────────────┼── nav_rt (navd only)
              ├──► traversability_rt (bin)    │
              └──► explore_rt (../explore/)   │
nav_mission ──────────────────────────────────┤
toponav ─────┬────────────────────────────────┤
             └──► traversability_rt (bin)     │
inspection_core ──────────────────────────────┤
nav_client (CLI + C ABI) ──┬──────────────────┴──► operator_keyboard (bin)
                           └──► explore_rt (../explore/)
```

## Crate Ownership

| Crate | Path | Responsibility | Does Not Own |
| --- | --- | --- | --- |
| `lingtu_toponav` | [`toponav/`](toponav/Cargo.toml) | Split into `toponav::offline` (`.pcd` + `poses.txt` trajectory prior -> `.nav/` cache compiler, invoked by `toponav3d_headless --prebuild` and automatically on `SaveMap` commit in `maps_rt`) and online search (`toponav::planner`, `toponav::session`: ALT/A* global route search, ground query, no-go & temporary blockage overlays) | Live sensor fusion, local velocity control, Zenoh I/O |
| `lingtu_nav_sensors` | [`nav_sensors/`](nav_sensors/Cargo.toml) | `transform` (`RigidTransform`, `TransformBuffer`, `is_tf_jump_at_body`, `is_tf_jump_thresh`), `depth_shm` (`DepthShmReader`), `depth_supplement` (`DepthSupplementFilter`, `DepthFrame`, `DepthIntrinsics`), `glass_barrier` (`GlassBarrierTracker`) | Voxel maps, planning, motion arbitration |
| `lingtu_nav_geom` | [`nav_geom/`](nav_geom/Cargo.toml) | `BodyProfile3d` (quadruped upper/lower body, 4-wheel support, stair pitch) and `scan_grid/` (`LtScanGridConfig`, `grid`, `view`, `view_braking`, `support_cache`, `obb`: pure-Rust 3D occupancy, braking sweep, sub-voxel `hit_bounds`, dropoff checks) | Map lifecycle, trajectory optimization |
| `lingtu_nav_local` | [`nav_local/`](nav_local/Cargo.toml) | `local_map/` (`hit_bounds`, `bitops`, `raycast`, `roll`, `pack`: rolling 3D voxel ring + lazy inflation), `LocalSurfaceClassifier` (support/stairs/cliffs), `LocalEsdf3d` (lazy Z-band EDT), `MotionLayer` (dynamic velocity prediction), `DynAStar` | Global map storage, final command output |
| `lingtu_nav_ctrl` | [`nav_ctrl/`](nav_ctrl/Cargo.toml) | `Mppi3dController` (3D trajectory rollout & actuator-lag-aware shaper), `teleop_avoid` (`TeleopAvoidPlanner` assisted obstacle/cliff avoidance), `control` (`LtNavSmoother` + final pitched 3D safety gate), `NavFsm`, `RotateRecovery`, `nav_gates` | Zenoh transport, operator leases |
| `lingtu_nav_core` | [`nav_core/`](nav_core/Cargo.toml) | Thin compatibility facade re-exporting `nav_geom`, `nav_local`, `nav_ctrl` | New logic |
| `lingtu_nav_mission` | [`nav_mission/`](nav_mission/Cargo.toml) | Multi-point `WaypointMission` execution model, route ordering optimization, dwell/loop/return-home policies, and atomic checkpoint persistence | Live sensors, Zenoh runtime transport, velocity control |
| `lingtu_nav_rt` | [`nav_rt/`](nav_rt/Cargo.toml) | Sole `navd` daemon (`bin/navd/` control loop, active goal, commands, lifecycle, mapless, status; `navd/` config, gates, execution grid, async scene), `GeofenceStore`, thin `teleop_avoid` scene adapter | Exploration/traversability daemons, CLI tools, mock simulators, sensor drivers, hardware motor framing (`lingtu_driver`) |
| `lingtu_traversability_rt` | [`traversability_rt/`](traversability_rt/Cargo.toml) | Standalone `lingtu_traversability_dds` binary + Zenoh 3D rolling traversability & exploration snapshot runtime | `navd` motion arbitration |
| `lingtu_explore_rt` | [`../explore/explore_rt/`](../explore/explore_rt/Cargo.toml) | Standalone `lingtu_explore_dds` binary + Zenoh exploration control state machine | `navd` motion arbitration |
| `lingtu_operator_keyboard` | [`operator_keyboard/`](operator_keyboard/Cargo.toml) | Standalone native Rust WASD keyboard teleop binary over direct Zenoh bus | Autonomy planning or safety gates |
| `lingtu_nav_client` | [`nav_client/`](nav_client/Cargo.toml) | Pure-Rust Zenoh client, `lingtu_nav_control` CLI binary, and C ABI bridge for Host/Python adapters | Navigation state or arbitration |
| `lingtu_inspection_core_rs` | [`inspection_core/`](inspection_core/Cargo.toml) | Inspection route state machine, persistence, and C ABI (`cdylib` `liblingtu_inspection`) | Motion planning or safety |

## Tick-by-Tick Execution Flow (`navd`)

1. **Sensor Ingest (`nav_sensors` + `navd/scene/`)**: Ingest map-frame LiDAR clouds + optional depth supplement + glass barrier segments into `LocalObstacleMap`, update `MotionLayer` dynamic clusters, run `LocalSurfaceClassifier` directly over `u128` Z-columns (lazy inflation buffers stay 0 bytes on all classified 3D surface and empty scenes), and expose zero-copy `ScanGridView` + borrowed sub-voxel `hit_bounds`.
2. **Authority & Gates (`bin/navd/lifecycle.rs`, `navd/gates.rs`, `navd.rs`)**: Enforce E-STOP latch, physical RC preemption over Web/Autonomy (`navd.rs`), input freshness (`odom`, `TF`, `cloud`, `localization` via `LocalizationGate`), and `AUTONOMY` driver fault gating (`check_driver_motion_ready`: blocks on `driver_hw_estop`/`driver_critical_fault` once `/driver/control_state` has been observed; `navd/gates.rs` owns `StopEvidence`, `RequestIdCache`, and `LocalizationGate`, where `driver_control_max_age_s = 1.0 s` governs stop confirmation and status `driver_fresh`). Fail closed to zero velocity on any active E-STOP, geofence breach, or stale/faulted autonomy input gate.
3. **Global Plan (`GlobalPlanWorker` -> `toponav`)**: Run asynchronously off the control tick; output a map-frame 3D polyline cached on disk under `.nav/` and re-planned on bounded `NavFsm` blockage triggers with temporary overlays.
4. **Local Execution (`bin/navd/autonomy_step.rs`)**:
   - Normal following: update lazy Z-band `LocalEsdf3d` -> step `Mppi3dController` over `ScanGridView + LocalEsdf3d + MotionLayer`.
   - Recovery: step `RotateRecovery` against the exact same 3D `ScanGridView` (no 2D fallback).
   - Teleop assist (`teleop_avoid` mode): step `nav_ctrl::teleop_avoid::TeleopAvoidPlanner` over the same `ObstacleScene3D` + `Mppi3dController`.
5. **Final Safety (`nav_ctrl::control`)**: Run `LtNavSmoother` + `evaluate_final_safety_with_grid_pitched` on the candidate twist before publishing `/nav/cmd_vel`.

## Lean Safety & Contract Test Policy

Tests in `src/kernels/nav/` target **invariant and motion-safety coverage** rather than exhaustive micro-scenario permutations:

- **Global (`toponav`)**: multi-floor column separation, vertical jump rejection, wall-tunnel prevention, dynamic door clearing, stair PCD routing, no-go offset.
- **Sensors (`nav_sensors`)**: TF ring buffer interpolation & body-frame jump detection, depth SHM framing, depth-never-erases-lidar, glass barrier tracking.
- **3D Geometry (`nav_geom`)**: no-go braking, stair vs obstacle box discrimination, stair-side dropoff rejection, pinhole vs cliff, overhang `hit_bounds`.
- **3D Local (`nav_local`)**: floor/overhang/ray-clear invariants, rolling ring parity, sub-voxel `hit_bounds`, multi-level decks, 3D ESDF accuracy + overhang clearance, moving vs static separation.
- **Control & Safety (`nav_ctrl`)**: MPPI determinism, static/dynamic obstacle evasion, overhang vs high lintel, multi-floor & stair tracking, actuator-lag braking safety, smoother zero-cross, final safety gates, FSM backoff & recovery, teleop cliff stop.
- **Runtime (`nav_rt`, `traversability_rt`, `explore_rt`)**: E-STOP & RC preemption, driver fault/damping handling, stale-cloud hard stop, localization gate, `nav_invariants_fuzz` property checks, and `traversability_e2e` full-stack smoke.

```bash
cargo test -p lingtu_toponav -p lingtu_nav_sensors -p lingtu_nav_geom -p lingtu_nav_local -p lingtu_nav_ctrl -p lingtu_nav_core -p lingtu_nav_mission -p lingtu_inspection_core_rs -p lingtu_nav_client -p lingtu_nav_rt -p lingtu_traversability_rt -p lingtu_explore_rt -p lingtu_operator_keyboard
```
