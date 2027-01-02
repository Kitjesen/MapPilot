# Runtime

**Status:** Current runtime modes, field ownership, and native dataflow contract
**Audience:** Product, Host, native endpoint, Gateway, and deployment maintainers
**Runs on:** Primarily `env=real`; lifecycle semantics also apply to `env=sim`

This page defines LingTu's resident-stack runtime, field service ownership, and
native execution pipeline. Declarations in [`config/system/`](../config/system/README.md)
remain authoritative.

## Modes and profiles

| Mode | Runtime intent |
| --- | --- |
| `teleop` | Direct operator control through `navd` limits and final output gates |
| `teleop_avoid` | Default standby; SLAM `odometry` mode, live 3D collision data, and native local avoidance |
| `map` | Live SLAM mapping and transactional `SaveMap` |
| `explore` | Autonomous exploration (live mapping without `--map`, or saved-map coverage with `--map`) |
| `nav` | Saved-map localization, global/local 3D planning, tracking, and control |

Startup hardware assembly (`standard`, `camera`, `semantic` profiles under
`config/system/profiles/`) stays resident via `lingtu up` (`lt-stack.target`),
and runtime mode transitions execute online through `RuntimeModeController`
(`lingtu mode` / `/api/v1/mode`) without restarting services.
`tracking` and `inspection` are tasks/skills inside `nav` (enabled by the
`camera` / `semantic` profile), not separate top-level modes.

The primary delivery path is:

```text
map mode -> durable SaveMap -> online mode switch -> nav mode with that map
  -> localization ready -> goal -> autonomous motion -> terminal result/stop
```

## Lifecycle

```text
lingtu up (Profile + RobotConfig + env=real)
  -> ProductControl compiles private RunPlan snapshot & stages /run/lingtu/session.env
  -> SystemdRunner starts resident lt-stack.target (lt-*.service + lt-host.service)
  -> online transitions: lingtu mode <mode> / POST /api/v1/mode/switch -> RuntimeModeController
  -> shutdown: lingtu down -> confirmed zero stop + teardown
```

- `src/lingtu/control.py`: public lifecycle CLI (`up`, `mode`, `status`, `down`).
- `src/lingtu/mode_controller.py`: shared online 5-mode controller (`real` and `sim`).
- `src/lingtu/real/switch.py` & `systemd.py`: field transaction, readiness, and rollback.
- `src/lingtu/run_plan.py`: internal immutable execution snapshot (not a public operator input).

Direct `systemctl` is a service-level diagnostic, not a second lifecycle API.

## Field owners

| Owner | Canonical source | Owns |
| --- | --- | --- |
| LiDAR/IMU | `src/kernels/drivers/livox_lidar/` | MID-360 / MID-360S ingestion and typed Zenoh publication |
| SLAM | `src/kernels/slam/slam_rt/` | Odometry/mapping/localization (`slamd`), status, snapshot, and relocalization (`slamctl`) |
| Maps | `src/kernels/maps/maps_rt/` | Live layers, scene, transactional `SaveMap` + `.nav/` prebuild, and saved-map lifecycle (`mapd`, `lingtu-mapctl`) |
| Traversability | `src/kernels/nav/traversability_rt/` | Unique `/nav/traversability` control-risk writer (`lingtu_traversability_dds`) |
| Navigation | `src/kernels/nav/nav_rt/` and `src/kernels/nav/toponav/` | Goal lifecycle, 3D planning, tracking, and final command arbitration (`navd`) |
| Exploration | `src/kernels/explore/explore_rt/` | Autonomous frontier/TARE exploration coordinator (`lingtu_explore_dds`) |
| Driver | `src/kernels/drivers/motion_core/` | Unique robot hardware writer (`lingtu_driver`) |
| Gateway / Host | `src/kernels/gateway/gateway_rt/` · `src/gateway/` | `lt-host.service` defaults to pure-Rust `lingtu_gateway` (`LINGTU_GATEWAY_IMPL=rust`) on port `5050`; optional Python AI sidecar (`lt-agent.service`) serves local semantic/Agent tasks on HTTP `5051` / gRPC `5053` |

## Native dataflow

```text
MID-360 / IMU (+ Depth / Glass)
  -> livox_sdk2_stream -> slamd -> odometry + /slam/registered_cloud + MapObservation
  -> mapd (live map / SaveMap) & navd (direct 3D LocalObstacleMap / ScanGrid)
  -> navd (TopoNav3D + Mppi3dController + final pitched 3D safety)
  -> rt/nav/cmd_vel -> lingtu_driver -> RobotConfig hardware adapter
```

`navd` is the field navigation state authority and final logical command
writer. In `nav` and `teleop_avoid`, `navd` builds its rolling 3D
`LocalObstacleMap` and `ScanGrid` directly from `/slam/registered_cloud`, depth
SHM, and glass observations (`loop_run.rs`); it does not require
`/nav/traversability` or a 2D costmap override.

`lingtu_driver` is the unique hardware writer. `config/system/envs/real.yaml`
sets `enable_robot_driver: false` for Host/Gateway, uses the retained config
key `cpp_slam_status` for pure-Rust `slamd` status, and declares
`command_output_mode=endpoint_only` + `hardware_control_boundary=driver`.

## Command modes

- **Teleop (`teleop`)**: operator lease + deadman + body-frame samples -> `navd` limits & final gates -> `rt/nav/cmd_vel` -> `lingtu_driver`.
- **Teleop with avoidance (`teleop_avoid`)**: `requires_map: false`, SLAM `odometry` mode (`start-odometry`), operator samples + `navd`'s live 3D `LocalObstacleMap`/`ScanGrid` -> `TeleopAvoidPlanner` -> final gates -> `rt/nav/cmd_vel`. Zero output when no valid local path exists.
- **Autonomous (`nav` / `explore`)**: typed goal -> `ActiveGoal` + exact `MapIdentity` -> `toponav` global route -> `Mppi3dController` -> `LtNavSmoother` + `evaluate_final_safety_with_grid_pitched` -> `rt/nav/cmd_vel`.

`NavigationCommandAck`, `NavigationGoalStatus`, and `NavigationState` carry
distinct semantics; correlate terminal results by `request_id`.

### Route, trajectory and motion conditions

| Stage | Required evidence | Handling a failure |
| --- | --- | --- |
| Global preview/search | Current map pose, matching map, valid target, supported connected 3D route | Restore localization/map binding, correct target, or inspect map |
| Goal admission | Active session, exact identity, no E-STOP, driver fault check | Restore reported session, authority, or map condition |
| Local trajectory | Measured state, reference, fresh `/slam/registered_cloud` & TF, feasible 3D rollout | Restore inputs or run bounded recovery before replacement replan |
| Nonzero command | Active route, fresh autonomy gates, authority, pitched 3D final safety | Remain stopped while any condition fails |

Native `navd` recovery and gating invariants (`src/kernels/nav/nav_ctrl/`, `nav_rt/`):

1. **Blockage & replan ceilings (`NavFsm`)**: Dynamic-obstacle predictions hold
   up to `4.0 s` (`recovery.rs` / `nav_gates.rs`) before escalating. Static
   blockage records temporary `blocked_regions_` and triggers replans with
   bounded ceilings (`FAILED_REPLANS_BEFORE_RECOVERY = 2`, `max_recoveries = 3`
   -> `"recovery_retries_exhausted"`, `MAX_CONSECUTIVE_FAILED_REPLANS = 3` ->
   `"replan_retries_exhausted"`, `MAX_STAGNANT_REPLANS = 8`), using a `0.5 s`
   backoff (`SURROUNDED_RECOVERY_HOLD_S = 0.15 s` floor).
2. **Atomic 3D recovery (`RotateRecovery`)**: Each recovery attempt selects
   either `EscapeTranslate` (completing on `ESCAPE_DONE` without chaining into
   rotation) or in-place `Rotate` (falling back to `EscapeTranslate` if blocked,
   early exit when `0.50 m` forward is open).
3. **Final pitched 3D safety**: `LtNavSmoother` +
   `evaluate_final_safety_with_grid_pitched` (`nav_ctrl/src/control.rs`) enforces
   3D braking, cliff/dropoff, no-go, and dynamic constraints (`recovery_escaping`
   context during recovery).
4. **Driver & takeover gates (`bin/navd/lifecycle.rs`, `control_tick.rs`, `autonomy_step.rs`)**:
   - `check_driver_motion_ready` blocks `AUTONOMY` on `driver_hw_estop` or
     `driver_critical_fault` once `/driver/control_state` has been observed;
     `driver_control_max_age_s = 1.0 s` governs `StopEvidence` and `driver_fresh`.
   - Active operator `CLAIM` immediately enters `operator_takeover` (zero velocity
     until deadman sample); `RELEASE`, `RESUME_AUTONOMY`, or `lease_expired`
     ends takeover and triggers `nav_fsm` replan on an unpaused `active_goal`
     (send explicit `PAUSE`, `CANCEL`, or `ESTOP` to keep autonomy stopped).

Measured obstacle evidence stays in memory without mutating saved `map.pcd` or
`.nav/` artifacts. Detailed crate DAGs live in
[`src/kernels/nav/README.md`](../src/kernels/nav/README.md).

## Maps and localization

Canonical saved maps live at `<map-root>/<map-id>/` with two identity fields:
`map_id` and positive numeric `content_epoch` (`map_content_epoch` on wire).
Active maps reject overwrite, delete, rename, rebuild, and voxel edits with
`active_map_conflict`.

| Artifact | Role |
| --- | --- |
| `map.pcd`, `metadata.json` | Required canonical source cloud and metadata |
| `.nav/` | Prebuilt `toponav` multi-level 3D surface graph cache (generated at `SaveMap` commit; `octomap.ot` retained only for legacy/compat consumers) |
| `poses.txt`, `scan_origin.txt`, `patches/` | Saved-ray trajectory/keyframes for cleanup and `.nav/` prebuild |
| `depth/`, `calibration.json` | 16-bit millimeter depth keyframes and self-contained extrinsics/intrinsics |
| `georef.json`, `gnss.csv` | Outdoor WGS-84/ENU georeferencing and GNSS priors |
| `occupancy.npz` | Default save output for saved-map exploration |

`SaveMap` runs transactionally (`mapd save_map` -> SLAM snapshot -> PGO ->
DUFOMap `prune` & `map_audit` -> `toponav3d_headless --prebuild` -> atomic swap).
See [`docs/map-pipeline.md`](map-pipeline.md).

## Topics, transport, and frames

Field processes use pure-Rust Zenoh 1.x + SHM (`lingtu_zenoh_bus`, OMG XCDR1).
Canonical topic definitions live in `src/message/topics/` (Python view:
`message.topics.TOPICS`; frames: `runtime.tf.frames`). Saved maps and global
paths use `map`; local sensing and control use `body` / `odom`.

`/nav/state` publishes immediately on any state change and refreshes unchanged
state every `0.1 s` (`10 Hz`, `loop_run.rs`). Plan previews use
`lingtu_nav_client_preview_plan` over `liblingtu_nav_client` **ABI 15**
(`nav_client_c_api.rs`).

## Stable commands

```bash
scripts/lingtu up --robot unitree/go2 --env real --profile standard
scripts/lingtu status --robot unitree/go2 --env real --json
scripts/lingtu mode map
scripts/lingtu mode nav --map building_a
scripts/lingtu down --robot unitree/go2 --env real
```

Field procedures and recovery runbooks live in [Operations](operations.md);
qualification levels live in [Testing](testing.md).
