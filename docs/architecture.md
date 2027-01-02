# Architecture

**Status:** Current system boundary contract
**Audience:** Contributors, integrators, and architecture reviewers
**Runs on:** Repository-wide; applies to `env=real` and `env=sim`

This page defines system ownership, dependency direction, and vocabulary.
[`config/system/`](../config/system/README.md) is authoritative
for Products and environments; typed schemas are authoritative for wire data;
[`config/architecture_layers.yaml`](../config/architecture_layers.yaml)
enforces package direction.

The staged task-interface proposal defines shared semantics above existing domain
executors without replacing the ownership rules on this page or claiming new
deployed capabilities. The first Follow lifecycle is implemented and locally
tested; native simulation and field qualification remain open. Shared
observation input to Follow is implemented while the remaining Agent/memory
migration stays scoped to follow-up work; local contract tests are not evidence
of field readiness. For the current instruction/Agent split, skill ownership,
model call paths and code-reading order, use the
[Decision code guide](../src/decision/README.md).

## Fixed vocabulary

| Term | Exact meaning |
| --- | --- |
| `env` | Outer runtime environment; public values are exactly `real` and `sim` |
| `Profile` | Startup hardware assembly (`standard`, `camera`, `semantic` under `config/system/profiles/`) launched once via `lingtu up` |
| `Mode` | Online zero-restart operating state (`teleop`, `teleop_avoid`, `map`, `nav`, `explore` under `config/system/modes/`) switched via `RuntimeModeController` |
| `Product` | Immutable, env-independent operating-mode declaration (`config/system/products/`) |
| `RunPlan` | Internal immutable execution snapshot produced for ProductControl; not a public lifecycle object |
| `ProductControl` | Only public owner of a complete Product lifecycle transaction in one fixed env |
| `Host` | Managed Python process containing Gateway, Agent, adapters, and selected Modules |
| `Module` | Typed in-process Host runtime unit |
| `DDS` | Native typed cross-process data plane (implemented over Zenoh 1.x + SHM + OMG XCDR1 via `lingtu_zenoh_bus`; legacy `dds` names retained) |
| `RobotConfig` | Static physical robot, device, and calibration data (`config/robots/<vendor>/<model>/robot.yaml`) used by `real` |
| `Endpoint` | Concrete HTTP, DDS/Zenoh, or native-service access point |

Host module assembly is internal. DDS does not own Product policy.
RobotConfig does not select a runtime mode. An Endpoint is not an env.

## System model

```text
ProductControl request (RobotConfig + Product + env(real | sim))
                 -> internal execution snapshot (RunPlan)
                 -> real: SystemdRunner
                 -> sim: direct-child runner

Host
  -> typed Modules, Ports, and Wires

native processes
  <-> typed DDS
```

ProductControl resolves a Product once. CLI, Gateway, runners, and Host consume
the resulting private execution snapshot. `product_session_id` identifies the run; snapshot paths,
native launch IDs, PIDs, and boot IDs stay private to their runtime boundary.

## Control plane

The public control path is request -> ProductControl -> execution:

1. Product YAML declares capabilities, logical roles, topics, and Host modules.
2. Environment YAML maps roles to implementations, process control, and transport.
3. ProductControl resolves the selected declarations into one private immutable
   execution snapshot without starting processes.
4. `lingtu.control` exposes `up`, `mode`, `status`, and `down`; the selected runner
   executes the compiled `RunPlan` and `RuntimeModeController` owns online mode switches.

ProductControl owns the mutation lock, staged state, readiness, rollback, and
current-run record. `scripts/lingtu` is a thin adapter to
`python -m lingtu.control`.

`lingtu/assembly/graph/` owns declaration loading, variant resolution, and
process contracts. Generic `runtime/` does not import Product assembly.
Real and simulation share request/report semantics, while each owns its process
operations, identity evidence, and rollback.

## Host and Module model

[`src/runtime/host.py`](../src/runtime/host.py) contains Host's internal module
construction and lifecycle implementation. `HostBuilder` is an implementation
helper, not another operating mode or scheduler. Product callers use
ProductControl; Host startup uses the resolved configuration.
[`src/runtime/registry.py`](../src/runtime/registry.py) is the normal
backend and capability registration boundary.

The Module lifecycle is `setup -> start -> stop`. Typed Ports and
Wires describe in-process relationships; transports begin only at an explicit
process, hardware, simulator, or external API seam.

Gateway, Agent, and MCP submit intent and project facts. They do not own Product
lifecycle, map state, planning, or hardware. `gateway/navigation/` owns HTTP
navigation commands and state projection; `gateway/maps/` owns saved-map HTTP
operations and mapd transport. Native owners still execute those operations,
and ProductControl alone activates a map. See the
[Gateway owner map](../src/gateway/README.md) and
[Host lifecycle](../src/runtime/README.md).

## Process and data plane

Use direct calls inside one pure-Rust service under `src/kernels/`. Use typed
Zenoh 1.x + SHM (`lingtu_zenoh_bus`, OMG XCDR1) between native Product processes;
historical `dds` contract names are retained, and CycloneDDS is linked only inside
`lingtu_driver --features go2` for Unitree's `unitree_sdk2`. Use shared memory for
declared high-volume same-host payloads such as camera frames.

ROS 2, LCM, and Gazebo belong only to explicit compatibility, replay, or
diagnostic adapters. Product runtime source is ROS-free. A compatibility
surface cannot silently become the Product data plane.

Scene and Console prefer the configured WHEP endpoint and retain Gateway
JPEG-over-WebSocket as the fallback. Gateway proxies SDP negotiation and session
deletion, never the video payload. Raw color SHM has one native camera owner;
`lingtu_camera_webrtc` consumes it without opening another camera device.
Native media publishing uses pure-Rust `lingtu_whep` (`src/kernels/media/whep_server`,
`str0m` + Zenoh, zero GStreamer); external H.264 feeds can also publish through
go2rtc WHEP.
go2rtc is an optional machine-level external media sidecar outside ProductControl;
it is not part of any Product, RunPlan, or Product readiness gate. If WHEP is
unavailable, each view falls directly back to JPEG. A connected peer is not
treated as a live camera until the browser decodes a frame. Source changes and
view closure release the old peer; missing initial frames or frozen video trigger
reconnection. Display rotation comes from RobotConfig.
The native media executable is a foreground development path until its actual
board encoder and readiness are qualified for ProductControl ownership. Direct
shared-source WebRTC, TURN fallback, and optional SFU distribution require
separate public-network, SFU, and board-performance qualification.

## Dependency direction

High layers may depend on lower layers only; all Host Modules depend on
`src/runtime/`. Waypoint and path dispatch are message flow, not package
dependencies. Reuse existing factories, registries, and runtime messages before
importing a concrete backend across an owner boundary.

Exact package-to-package forbidden import roots and composition exceptions are
machine-enforced in [`config/architecture_layers.yaml`](../config/architecture_layers.yaml)
and checked by `python tools/validate/validate_architecture_boundaries.py`.

## Functional ownership

| Source owner | Responsibility |
| --- | --- |
| `src/runtime/` | Host Module framework, internal assembly, shared contracts, messages, and registry |
| `src/lingtu/` | ProductControl lifecycle, `RuntimeModeController`, internal resolution, and real/sim process control |
| `src/nav/` | Python navigation command/skill facade and native client adapters (planning/control live in `src/kernels/nav/`) |
| `src/kernels/maps/` | Pure-Rust live map services (`mapd`), saved-map lifecycle (`lingtu-mapctl`), and DUFOMap `prune` |
| `src/localization/` | Python localization status & `slamctl` adapters (LTLIO/PGO live in `src/kernels/slam/`) |
| `src/drivers/` | Physical and simulation device I/O adapters (native drivers live in `src/kernels/drivers/`) |
| `src/perception/` | Detection, TensorRT wrappers, tracking, scene graph, and reconstruction (hot kernels in `src/kernels/perception/`) |
| `src/decision/` | Goal resolution, semantic planning, and agent task orchestration |
| `src/memory/` | Semantic, episodic, spatial, and temporal memory |
| `src/gateway/` | Python Host REST, SSE, WebSocket, MCP, validation, and status projection (native field gateway in `src/kernels/gateway/`) |
| `src/message/` · `src/transport/` · `src/diagnostics/` | Wire topic/IDL contracts, `lingtu_zenoh_bus` Python ctypes client, and field readiness checks |
| `src/kernels/` | Pure-Rust workspace ([`Cargo.toml`](../Cargo.toml), [`src/kernels/README.md`](../src/kernels/README.md)) owning real-time field hot paths |

Semantic memory is a read/query layer around native map identity. It may keep
objects, places, relations, and observation history, but it does not duplicate
occupancy, collision geometry, elevation, traversability, or saved-map
lifecycle. Store details and current gaps live in [Memory](../src/memory/README.md).

See [`src/README.md`](../src/README.md) and [`src/kernels/README.md`](../src/kernels/README.md)
for the complete directory and workspace crate maps.

### Localization layout

Localization has one production numerical core and several deliberately
bounded collaborators. The directory names describe ownership and lifetime;
they are not competing estimators:

| Path | Boundary | Lifetime | Responsibility |
| --- | --- | --- | --- |
| `src/kernels/slam/lidar_frontend/` | Rust crate (`lingtu_slam_core`) | per `slamd` process | LTLIO ESKF, deskew, ikd-tree, localizability, 3D-BBS, planar ICP |
| `src/kernels/slam/slam_rt/` | Rust runtime (`slamd`, `slamctl`) | resident field process | Zenoh transport, lifecycle, status, map/odom, save/load, relocalization |
| `src/kernels/slam/map_opt_core/` | Rust crate (`rlib`, linked by `slamd`/`mapd`) | online worker / save-time job | keyframe graph, loop verification, PGO, map-bundle optimization and PCD/pose I/O |
| `src/localization/adapters/` | Python adapter | Host process | normalized localization status and native `slamctl` calls |

The production call path is `drivers -> slam_rt (slamd) -> lidar_frontend / map_opt_core`;
`slam_rt` owns Zenoh I/O, relocalization, and Product lifecycle while `lidar_frontend`
and `map_opt_core` own the pure-Rust numerical kernels.

Use [`src/localization/README.md`](../src/localization/README.md) for the
directory-level contract and reading order. Do not add a second `slam2`,
`elevator_lio`, or generic `localization_core` tree to make a new feature fit;
extend the owning boundary and its existing interface.

## Navigation, map, and command ownership

High-level intent moves through typed navigation commands. A goal is not a
motor command.

```text
intent -> goal lifecycle -> global plan -> local plan -> tracking
       -> native final safety -> rt/nav/cmd_vel -> lingtu-driver
```

`navd` owns final navigation arbitration. Standalone traversability owns the
control-risk grid. `mapd` owns live map state and persistent map operations.
Only `lingtu-driver` may forward a checked command to the RobotConfig-selected
hardware adapter.

Python map or planning code may support development and simulation; it cannot
compete with field owners.

### Global and local planning

Product selects planners and declares their configuration. ProductControl
resolves those inputs once and starts the resulting runtime; its internal
execution snapshot preserves the selected values. Neither layer
implements search, selects a local target, or edits a generated trajectory.

| Owner | Inputs and responsibility | Output |
| --- | --- | --- |
| Global planner | Saved 3D map, current map pose, final goal, global search settings | Ordered map-frame XYZ route points and route-search result |
| Goal lifecycle | Request identity, current map identity, global-search completion and persistent execution blockage | Activate/replace/cancel a Route or request another global search |
| Executor | Activated Route, measured pose/velocity, execution state | Local reference/objective and execution feedback |
| Local planner | Reference, measured state, live collision/prediction data and its own settings | Executable local path or B-spline, or typed pending/blocked result |
| Follower and final control | Executable local result, measured state, speed limits and motion authority | Checked body velocity for the driver |

The global-to-local contract is one identified map-frame reference polyline,
not a sequence of goals. LocalPlanner selects its local target, trajectory, and detours;
pose updates do not create routes. Persistent blockage can request one bounded
replacement through the goal lifecycle; a blockage located on the route is passed
to that search as a request-scoped temporary overlay. Global search does not inspect
LocalPlanner's private failures, and local planning does not rewrite the saved map.

`LocalPlanner` names the module. SCAN is its sole local planner algorithm. The
execution layer depends on the module interface.

See [runtime conditions and parameters](runtime.md#route-trajectory-and-motion-conditions)
and the [native compute kernels](../src/kernels/README.md).

## Motion authority

Native `navd` owns motion authority. Web, SDK, and CLI submit typed requests;
they do not publish final robot velocity. Its operator source lease admits one
external source, while its control state selects autonomous or operator motion.
FinalControl applies shaping and safety to that source's candidate command.
Only `lingtu-driver` forwards the resulting command through the selected robot
adapter.

Claim reserves an operator source; it does not interrupt a task by itself.
Deliberate operator motion pauses the ordinary single-goal task and retains its
destination and task identity. After operator input is active, holding sends
zero but retains the source lease. Releasing or expiring that lease leaves
motion held. Closing an unused Claim by Hold, Release, or expiry releases only
source permission; it does not publish velocity zero or interrupt autonomy.
TaskResume
is the explicit request to release that hold and continue the same task; the
generic control-resume request only releases the hold and does not continue a
paused task. Estop is latched and clearing it does not replay old commands.

The standalone `navd` operator sample age limit defaults to 0.35 s
(`config/system/settings/teleop.yaml` configures `cmd_max_age_s: 0.60` for
shared Products); native `navd` defaults `lease_ttl_ms` to 1500 ms and clamps
explicit leases to `[100, 60_000]` ms (`src/kernels/nav/nav_rt/src/navd.rs`). Valid incoming samples renew the source
lease. The web session requests 1 s and sends held input every 20 ms, so these
limits do not cap the length of a teleoperation session. Lease expiry and
command freshness are different facts.

Once a task is paused, its coordinator does not publish steady velocity zeros.
The endpoint owns the current operator output and its no-output zero fallback;
stop confirmation still owns zero output while the handoff is pending. Explicit
task continuation resets local tracking and reprojects the retained 3D route
from the measured pose, preserving its goal and execution settings.

Control source, task state, and stop evidence are separate facts. A safety veto
can send zero while the source still owns control. Operator zero publication
does not prove physical rest. The autonomous stop transaction also requires
driver acknowledgement and measured stationary odometry; teleop uses its
declared driver-acknowledgement policy. Stop confirmation advances on ordinary
endpoint ticks: pending evidence keeps output zero while commands and sensors
continue to be processed. A pause request acknowledgement is not a confirmed
PAUSED event.

## Directory names

| Path | Responsibility |
| --- | --- |
| `config/system/` | Product and real/sim declarations used by ProductControl |
| `src/runtime/` | Shared Python Host Module framework and internal assembly |
| `src/kernels/nav/nav_rt/src/bin/navd.rs` and `navd/` | navd composition, control loop, and goal/task coordination |

RunPlan is the private resolved configuration; HostBuilder is Host's internal
construction helper. Neither is an additional task scheduler or user-facing
operating mode. DDS/platform runtime files keep their transport-specific meaning.

## Topics, frames, schemas, and IDs

Topic declarations live in [`src/message/topics/`](../src/message/topics/);
Python uses the generated `message.topics.TOPICS` view. Frame names and transform
rules live in [`src/runtime/tf/frames.py`](../src/runtime/tf/frames.py).
Native cross-process truth comes from the owning IDL/schema and runtime graph.
Wire integer values belong to `src/message/idl/constants.idl`; Python and Rust
(`src/kernels/transport/zenoh_bus/src/generated/enums.rs`) enums are generated.
Robot mounting values belong only to RobotConfig.
`diagnostics/runtime_contract.py` projects diagnostics; it does not redefine
these sources. Compatibility topic aliases live in `runtime/adapters/topics.py`.
`message/catalog.py` is the shared catalogue reader for generation and wiring;
reading a communication contract does not load Product/Env configuration.

Topic literals belong only in the canonical catalog, generated binding code,
or explicit compatibility mappings. Do not duplicate them in business logic.

Saved maps and global paths use the `map` frame. Local sensing and control use
the declared `body` or `odom` contract. `base_link == body` is a compatibility
alias; ROS TF is not the Product data plane.

Native SLAM resolves map/body/scan poses in `src/kernels/slam/slam_rt/src/frames.rs`.
Its status export supplies Host with `map_odometry` (map pose, body twist) and
`map_scan_pose` (scan pose, physical ray origin). Host adapters and the browser
consume these values without composing independently received TF and odometry.
Raw odometry and TF remain native algorithm inputs and diagnostic data. The
Gateway frame tree is a diagnostic mirror, not another localization authority.

Use identifiers by meaning, not by string shape. `product_session_id`,
`request_id`, `task_id`, `operation_id`, map identity, and simulation
`session_id` have different owners and lifetimes.

## Simulation boundary

Root `sim/` is a simulation workspace and Python namespace. `env=sim` is an
outer Product runtime value. The workspace can contain offline tools or
component tests that do not constitute a Product run.

MuJoCo owns simulation clock and physical truth. RobotSimUE owns presentation
and render sensors. Adapters translate contracts and cannot become a second
clock, pose, or configuration authority. See [Simulation](./simulation.md).

## Repository and install layout

`src/` owns source ([`src/README.md`](../src/README.md)), `sim/` owns simulation
composition ([`sim/README.md`](../sim/README.md)), `config/system/` owns
profiles/modes/products/env mappings ([`config/system/README.md`](../config/system/README.md)),
and `config/robots/` owns robot calibration ([`config/robots/README.md`](../config/robots/README.md)).
Build and install staging (`build/ -> install/ -> dist/` and `/opt/lingtu/current`)
are documented in [`scripts/build/README.md`](../scripts/build/README.md) and
[`scripts/deploy/README.md`](../scripts/deploy/README.md).

Do not create a tracked root `bin/` or root `real/` tree. Current operational
behavior is detailed in [Runtime](./runtime.md); evidence and open work belong
in [Testing](./testing.md) and [Roadmap](./roadmap.md).
