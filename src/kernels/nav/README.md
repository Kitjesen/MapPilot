# Native 3D Navigation & Planning Stack (`src/kernels/nav/`)

Pure-Rust, ROS-free 3D navigation and planning stack for quadruped robots. All
online planning, 3D collision checking, trajectory optimization, recovery, and
motion arbitration run natively inside `navd` over typed Zenoh/XCDR1 topics.

## 5-Layer Architecture & Acyclic Crate DAG

```text
  Saved map (.pcd + .mls cache)          Live LiDAR + Depth + Odom/TF + Glass
               │                                          │
               ▼                                          ▼
  [1] Global Planner (mls_core)          [2] 3D Local Geometry & Scene
      Multi-level surface graph              nav_geom:  BodyProfile3d, ScanGrid
      ALT / A* + no-go / block overlays      nav_local: LocalObstacleMap,
               │                                        LocalSurfaceClassifier,
               │  3D map-frame polyline                 LocalEsdf3d, MotionLayer,
               │                                        DynAStar
               └──────────────┬───────────────────────────┘
                              ▼
               [3] 3D Local Control & FSM (nav_ctrl)
                   Mppi3dController  (sampled 3D rollout over ScanGrid + ESDF + MotionLayer)
                   NavFsm            (blockage tracking, backoff, background replan, budget)
                   RotateRecovery    (2-phase turn-first + collision-checked escape)
                   LtNavSmoother + evaluate_final_safety_with_grid_pitched
                              │
                              ▼
               [4] Runtime Daemon & Motion Authority (nav_rt / navd)
                   OperatorAuthority (HW RC / E-STOP > Web lease > Autonomy)
                   Freshness & Readiness Gates (odom / TF / cloud / loc / driver)
                   Unified ActiveGoal (single goal / waypoints / exploration / inspection)
                   TeleopAvoidPlanner (assisted obstacle/cliff avoidance in teleop_avoid)
                              │
                              ▼
                   /nav/cmd_vel  ──►  lingtu-driver  ──►  Robot Hardware
```

Crate dependency direction (strictly acyclic):

```text
nav_geom ◄── nav_local ◄── nav_ctrl ◄── nav_core (facade)
                                              ▲
mls_core ─────────────────────────────────────┼── nav_rt (navd + aux daemons)
inspection_core ──────────────────────────────┤
nav_client (Zenoh client + C ABI) ────────────┘
```

## Crate Ownership

| Crate | Path | Responsibility | Does Not Own |
| --- | --- | --- | --- |
| `lingtu_mls_core` | `mls_core/` | Split into `mls_core::offline` (`.pcd` + `poses.txt` trajectory prior -> `.nav/` cache compiler, invoked by `octoplanner3d_headless --prebuild` and automatically on `SaveMap` commit in `maps_rt`) and `mls_core::online` (`PlannerSession`, ALT/A* global route search, ground query, no-go & temporary blockage overlays) | Live sensor fusion, local velocity control, Zenoh I/O |
| `lingtu_nav_geom` | `nav_geom/` | `BodyProfile3d` (quadruped upper/lower body, 4-wheel support, stair pitch) and `scan_grid/` (`grid`, `view`, `view_braking`, `support_cache`, `obb`: 3D occupancy, braking sweep, sub-voxel `hit_bounds`, dropoff checks) | Map lifecycle, trajectory optimization |
| `lingtu_nav_local` | `nav_local/` | `local_map/` (`hit_bounds`, `bitops`, `raycast`, `roll`, `pack`: rolling 3D voxel ring + lazy inflation), `LocalSurfaceClassifier` (support/stairs/cliffs), `LocalEsdf3d` (lazy Z-band EDT), `MotionLayer` (dynamic velocity prediction), `DynAStar` | Global map storage, final command output |
| `lingtu_nav_ctrl` | `nav_ctrl/` | `Mppi3dController` (3D trajectory rollout & actuator-lag-aware shaper), `control` (`LtNavSmoother` + final pitched 3D safety gate), `NavFsm`, `RotateRecovery`, `nav_gates` | Zenoh transport, operator leases |
| `lingtu_nav_core` | `nav_core/` | Thin compatibility facade re-exporting `nav_geom`, `nav_local`, `nav_ctrl` | New logic |
| `lingtu_nav_rt` | `nav_rt/` | `navd` daemon (`bin/navd/{active_goal,autonomy_step,commands,control_tick,goal_flow,lifecycle,loop_run,mapless,semantic_views,status,waypoint_flow}`, `navd/scene/{mod,grid_cache,global_worker,async_scene}`, `navd/gates`), `TeleopAvoidPlanner`, `GlassBarrierTracker`, `DepthSupplement`, `GeofenceStore`, plus `lingtu_explore_dds` & `lingtu_traversability_dds` | Hardware motor framing (`lingtu-driver`) |
| `lingtu_nav_client` | `nav_client/` | Pure-Rust Zenoh client and C ABI bridge for Host/Python adapters | Navigation state or arbitration |
| `lingtu_inspection_core_rs` | `inspection_core/` | Inspection route state machine and persistence | Motion planning or safety |

## Tick-by-Tick Execution Flow (`navd`)

1. **Sensor Ingest (`navd/scene/`)**: Ingest map-frame LiDAR clouds + optional depth supplement + glass barrier segments into `LocalObstacleMap`, update `MotionLayer` dynamic clusters, run `LocalSurfaceClassifier` directly over `u128` Z-columns (lazy inflation buffers stay 0 bytes on all classified 3D surface and empty scenes), and expose zero-copy `ScanGridView` + borrowed sub-voxel `hit_bounds`.
2. **Authority & Gates (`navd/gates.rs`)**: Enforce E-STOP latch, physical RC preemption over Web/Autonomy, and input freshness (`odom`, `TF`, `cloud`, `localization`, `driver`). Fail closed to zero velocity on any stale or faulted gate.
3. **Global Plan (`GlobalPlanWorker` -> `mls_core`)**: Run asynchronously off the control tick; output a map-frame 3D polyline cached on disk under `.nav/` and re-planned on bounded `NavFsm` blockage triggers with temporary overlays.
4. **Local Execution (`bin/navd/autonomy_step.rs`)**:
   - Normal following: update lazy Z-band `LocalEsdf3d` -> step `Mppi3dController` over `ScanGridView + LocalEsdf3d + MotionLayer`.
   - Recovery: step `RotateRecovery` against the exact same 3D `ScanGridView` (no 2D fallback).
   - Teleop assist (`teleop_avoid` mode): step `TeleopAvoidPlanner` over the same `ObstacleScene3D` + `Mppi3dController`.
5. **Final Safety (`nav_ctrl::control`)**: Run `LtNavSmoother` + `evaluate_final_safety_with_grid_pitched` on the candidate twist before publishing `/nav/cmd_vel`.

## Lean Safety & Contract Test Policy

Tests in `src/kernels/nav/` target **invariant and motion-safety coverage** rather than exhaustive micro-scenario permutations:

- **Global (`mls_core`)**: multi-floor column separation, vertical jump rejection, wall-tunnel prevention, dynamic door clearing, stair PCD routing, no-go offset.
- **3D Geometry (`nav_geom`)**: no-go braking, stair vs obstacle box discrimination, stair-side dropoff rejection, pinhole vs cliff, overhang `hit_bounds`.
- **3D Local (`nav_local`)**: floor/overhang/ray-clear invariants, rolling ring parity, sub-voxel `hit_bounds`, multi-level decks, 3D ESDF accuracy + overhang clearance, moving vs static separation.
- **Control & Safety (`nav_ctrl`)**: MPPI determinism, static/dynamic obstacle evasion, overhang vs high lintel, multi-floor & stair tracking, actuator-lag braking safety, smoother zero-cross, final safety gates, FSM backoff & recovery.
- **Runtime (`nav_rt`)**: E-STOP & RC preemption, driver readiness & disconnect timeout, stale-cloud hard stop, localization gate, depth-never-erases-lidar, teleop cliff stop, and core `navd_e2e` full-stack smoke.

```bash
cargo test -p lingtu_mls_core -p lingtu_nav_geom -p lingtu_nav_local -p lingtu_nav_ctrl -p lingtu_nav_rt --lib --bins
```
