# Architecture

**Status:** Current system boundary contract
**Audience:** Contributors, integrators, and architecture reviewers
**Runs on:** Repository-wide; applies to `env=real` and `env=sim`

This page defines system ownership, dependency direction, and vocabulary.
[`config/runtime/`](../config/runtime/README.md) is authoritative
for Products and environments; typed schemas are authoritative for wire data;
[`config/architecture_layers.yaml`](../config/architecture_layers.yaml)
enforces package direction.

## Fixed vocabulary

| Term | Exact meaning |
| --- | --- |
| `env` | Outer runtime environment; public values are exactly `real` and `sim` |
| Product | Immutable, env-independent operating-mode declaration |
| RunPlan | Internal immutable execution snapshot produced for ProductControl; not a public lifecycle object |
| ProductControl | Only public owner of a complete Product lifecycle transaction in one fixed env |
| Host | Managed Python process containing Gateway, Agent, adapters, and selected Modules |
| Blueprint | Construction and wiring of Modules inside one Host |
| Module | Typed in-process Host runtime unit |
| DDS | Native typed cross-process data plane |
| RobotConfig | Static physical robot, device, and calibration data used by `real` |
| Endpoint | Concrete HTTP, DDS, or native-service access point |

Blueprint is not a process orchestrator. DDS does not own Product policy.
RobotConfig does not select a runtime mode. An Endpoint is not an env.

## System model

```text
ProductControl request (RobotConfig + Product + env(real | sim))
                 -> internal execution snapshot (RunPlan)
                 -> real: SystemdRunner
                 -> sim: direct-child runner

Host
  -> Blueprint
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
4. `lingtu.control` exposes `switch`, `status`, and `stop`; the selected runner
   executes that snapshot.

ProductControl owns the mutation lock, staged state, readiness, rollback, and
current-run record. `scripts/lingtu` is a thin adapter to
`python -m lingtu.control`.

`lingtu/assembly/graph/` owns declaration loading, variant resolution, and
process contracts. Generic `runtime/` does not import Product assembly.
Real and simulation share request/report semantics, while each owns its process
operations, identity evidence, and rollback.

## Host and Module model

[`src/runtime/blueprint.py`](../src/runtime/blueprint.py) constructs one Host
graph. [`src/runtime/registry.py`](../src/runtime/registry.py) is the normal
backend and capability registration boundary.

The Module lifecycle is `preflight -> setup -> start -> stop`. Typed Ports and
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

Use direct calls inside one C++ service. Use typed CycloneDDS between native
Product processes. Use shared memory for declared high-volume same-host
payloads such as camera frames.

ROS 2, LCM, and Gazebo belong only to explicit compatibility, replay, or
diagnostic adapters. Product runtime source is ROS-free. A compatibility
surface cannot silently become the Product data plane.

The camera Web path is go2rtc WHEP with Gateway JPEG-over-WebSocket fallback.
go2rtc is an optional sidecar outside ProductControl and Product readiness.

## Dependency direction

```text
All Modules -> runtime foundations, contracts, messages, registry, utilities

nav/        must not import perception/, decision/, drivers/, gateway/
perception/ must not import nav/, decision/, drivers/, gateway/
decision/   consumes perception through runtime messages
drivers/    must not import nav/ or semantic code except lazy registration
gateway/    must not import nav/, semantic/, or drivers/
```

Waypoint and path dispatch are message flow, not package dependencies. Reuse
existing factories, registries, and runtime messages before importing a
concrete backend across an owner boundary.

## Functional ownership

| Source owner | Responsibility |
| --- | --- |
| `src/runtime/` | Module framework, Blueprint, shared contracts, messages, registry, and graph utilities |
| `src/lingtu/` | ProductControl lifecycle, internal resolution, and real/sim process control |
| `src/nav/` | Navigation command surface and native planning, tracking, safety, and control |
| `src/maps/` | Live map services, map packages, artifacts, and saved-map lifecycle |
| `src/localization/` | SLAM, localization, relocalization, and normalized status |
| `src/drivers/` | Physical and simulation device I/O |
| `src/perception/` | Detection, tracking, reconstruction, and scene products |
| `src/decision/` | Goal resolution, semantic planning, and visual-servo intent |
| `src/memory/` | Semantic, episodic, spatial, and temporal memory |
| `src/gateway/` | REST, SSE, WebSocket, MCP, validation, and status projection |

Semantic memory is a read/query layer around native map identity. It may keep
objects, places, relations, and observation history, but it does not duplicate
occupancy, collision geometry, elevation, traversability, or saved-map
lifecycle. The design and current implementation audit are in
[Persistent semantic mapping](research/semantic-map.md).

Hot-path native code stays with the functional owner under its `cpp/` tree.
The package structure is described in [`src/README.md`](../src/README.md).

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
replacement through the goal lifecycle. Global search does not inspect LocalPlanner's
private failures, and local planning does not rewrite the saved map.

`LocalPlanner` names the module. SCAN is its default algorithm; CMU remains an
explicit alternative. The execution layer depends on the module interface.

See [runtime conditions and parameters](runtime.md#route-trajectory-and-motion-conditions)
and the [native navigation interfaces](../src/nav/cpp/README.md).

## Topics, frames, schemas, and IDs

Topic declarations live in [`src/message/topics/`](../src/message/topics/);
Python uses the generated `message.topics.TOPICS` view. Frame names and transform
rules live in [`src/runtime/tf/frames.py`](../src/runtime/tf/frames.py).
Native cross-process truth comes from the owning IDL/schema and runtime graph.
Wire integer values belong to `src/message/idl/constants.idl`; Python and C++
enums are generated. Robot mounting values belong only to RobotConfig.
`diagnostics/runtime_contract.py` projects diagnostics; it does not redefine
these sources. Compatibility topic aliases live in `runtime/adapters/topics.py`.
`message/catalog.py` is the shared catalogue reader for generation and wiring;
reading a communication contract does not load Product/Env configuration.

Topic literals belong only in the canonical catalog, generated binding code,
or explicit compatibility mappings. Do not duplicate them in business logic.

Saved maps and global paths use the `map` frame. Local sensing and control use
the declared `body` or `odom` contract. `base_link == body` is a compatibility
alias; ROS TF is not the Product data plane.

Native SLAM resolves map/body/scan poses in `src/localization/slam/cpp/frames.hpp`.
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

`src/` owns source, `sim/` owns simulation composition, and
`config/runtime/envs/{real,sim}.yaml` owns environment mapping.

| Path | Meaning |
| --- | --- |
| `src/` | Functional-owner source tree |
| `sim/` | Simulation workspace; not a third public env |
| `config/runtime/envs/` | `real` and `sim` implementation mappings |
| `build/`, `install/`, `dist/` | Compile, install-stage, and release outputs |

Generated artifacts move through:

```text
build/ -> install/<platform>-<arch>/<config>/ -> dist/
```

The install prefix contains `bin/`, `lib/`, `etc/lingtu/`, and
`share/lingtu/`. The production root is
`/opt/lingtu/current/{bin,lib,etc/lingtu,share/lingtu}`.

Do not create a tracked root `bin/` or root `real/` tree. Repository placement
details live in [`src/README.md`](../src/README.md),
[`sim/README.md`](../sim/README.md), and
[`scripts/README.md`](../scripts/README.md).

## Sources of truth

| Subject | Authority |
| --- | --- |
| Product and env | `config/runtime/` |
| Product control | `src/lingtu/` |
| Host graph | `src/runtime/` |
| Robot, device, calibration | `config/robots/` and `config/devices.yaml` |
| Native algorithms and services | Their owning `src/<owner>/cpp/` tree |
| Simulation | `sim/` |
| REST and MCP | `src/gateway/{navigation,maps,routes}/` and Module `@skill` methods |
| Topics, payloads, wire enums | `src/message/topics/`, `src/message/idl/` |
| Frames and physical calibration | `src/runtime/tf/frames.py`, RobotConfig |

Current operational behavior is detailed in [Runtime](./runtime.md). Evidence
and open work belong in [Testing](./testing.md) and [Roadmap](./roadmap.md),
not in this contract.
