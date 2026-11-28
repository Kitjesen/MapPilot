# LingTu Native Navigation

This directory is the portable C++ source and CMake entry point for LingTu
navigation algorithms (planning, trajectory, tracking, and route execution).
The live Zenoh endpoint daemons (`navd`, `lingtu_traversability_dds`,
`lingtu_explore_dds`, `lingtu_nav_control`, `lingtu_motion_mock_dds`) and C ABI
client (`liblingtu_nav_client`) live in pure Rust under
[`src/kernels/nav/nav_rt/`](../../kernels/nav/nav_rt/).

## Ownership

This tree owns:

- global-route planner adapters;
- local planning with the SCAN backend;
- path and exact B-spline tracking;
- route execution and local recovery;
- small platform-specific runtime utilities.

It does not own SLAM, live map state, traversability generation, Product
lifecycle, or robot actuation. Those remain with their native processes and
connect to `navd` through typed DDS. Inside `navd`, planner and controller calls
are direct C++ calls rather than additional processes or DDS nodes.

## Runtime flow

In autonomy mode, the typed `SelectPlanner` command selects SCAN while idle.
`endpoint/nav/app/planner.cpp` loads the candidate on a worker; the endpoint
confirms stopping before replacing the Executor, input requirements and reported
configuration together. Stop/estop cancels adoption, and late candidates are
discarded. SCAN keeps its 100 Hz clock. Public callers use
`POST /api/v1/navigation/planner` or `robot.navigation.select_planner("scan")`.
This does not switch the Product or SLAM mode.

```text
route generation (event-driven)
  goal + localization + validated saved map
                  |
                  v
          Global Planner
                  |
          verified map-frame route

route execution (continuous)
  admitted route -----------+
  assisted-teleop intent ---+--> Executor
  odometry -----------------+        |
                                      v
                            Local Planner (SCAN)
                         + collision/traversability evidence
                                      |
                            path or exact B-spline
                                      |
                                      v
                                  Follower
                                      |
                            pre-safety body Twist
                                      |
                                      v
                     endpoint safety + motion authority
                                      |
                                      v
                                /nav/cmd_vel
                                      |
                                      v
                                 driver -> robot
```

`Executor` does not compute a global route and does not publish a robot
command. It executes an admitted route or assisted-teleop intent through local
planning and tracking. `Follower` produces body-frame velocity intent
(`vx`, `vy`, `wz`), not joint positions, wheel speeds, or motor torques.

Global and local planning are separate contracts with different rates and map
ownership. Global planning runs when a goal needs a route through the saved
map. Local planning runs continuously while Executor executes that route, or
directly from an assisted-teleop intent that requires no global route. They may
run in the same native process and use direct C++ calls; separation does not
require an extra DDS boundary.

## Source layout

| Directory | Responsibility |
| --- | --- |
| `planning/global/` | Global planner contract and OctoPlanner3D/FAR adapters |
| `planning/local/` | Local planner facade and the SCAN backend |
| `navigation/` | Route slicing, frame conversion, recovery state and private candidate search, Planner-to-Follower sequencing |
| `planning/rolling/` | Portable observed-free rolling-map prefix planning and revalidation |
| `trajectory/` | Shared uniform B-spline representation and exact evaluation |
| `tracking/` | Geometric-path and exact B-spline tracking; bounded velocity shaping |
| `platform/` | Small platform-specific runtime utilities |
| [`../../kernels/nav/nav_rt/`](../../kernels/nav/nav_rt/) | Pure-Rust Zenoh daemons (`navd`, `lingtu_traversability_dds`, `lingtu_explore_dds`, `lingtu_nav_control`, `lingtu_motion_mock_dds`) and C ABI v15 client (`liblingtu_nav_client`) |
| [`../../../tests/nav/`](../../../tests/nav/) | Navigation tests; portable native algorithm checks live under `cpp/` |

The dependency direction is:

```text
nav_rt (Rust) -> lingtu_nav_core / lingtu_mls_core / lingtu_zenoh_bus
navigation (C++) -> planning + tracking -> trajectory + portable nav types
```

Planning code must not depend on DDS or Product lifecycle. Tracking code must
not select planners. Endpoint code orchestrates transport and safety but must
not contain planner or follower algorithms.

## Core interfaces

### Global planning

[`planning/global/contract.hpp`](planning/global/contract.hpp) defines the
backend-neutral request and result contract. The normal field backend is
OctoPlanner3D. Map artifact validation and asynchronous goal
identity checks belong to `endpoint/nav/input/active/` and
`endpoint/nav/app/goal/`, not to the planner interface.

### Local planning

[`planning/local/planner.hpp`](planning/local/planner.hpp) exposes one
`nav_kernel::LocalPlanner`. SCAN is its only algorithm.

SCAN consumes `LocalPlanRequest`, including the objective, robot state, local
environment, identity, and clock. Its executable target is an exact
planning-frame `SplineTarget`. The follower evaluates that B-spline at the
execution clock and converts control to body velocity. Recovery can still
submit a geometric polyline to the path follower.

SCAN preview geometry is sampled from the spline on demand; it is not a second
executable result. Assisted teleop uses the selected backend as well: CMU
returns a geometric path and SCAN returns an exact B-spline, without switching
between them implicitly. See
[`planning/local/scan/README.md`](planning/local/scan/README.md).

### Map, route, and trajectory ownership

| Data | Owner | Consumers |
| --- | --- | --- |
| Live occupied/inflated grid | Mapd in `src/maps/` | Navd receives a complete bitmap; SCAN queries it without rebuilding or inflating it |
| Activated global Route | Executor | SCAN receives a stable complete map-frame reference; CMU receives a bounded odom-frame segment |
| Reference/map snapshots for asynchronous SCAN | `planning/local/scan/task.*` | One serialized worker shares immutable snapshots across timer callbacks |
| SCAN FSM and generated B-spline | `planning/local/scan/upstream/` through `backend.*` | Follower tracks the published trajectory; preview geometry is telemetry |
| Final body velocity | Endpoint FinalControl | Driver is the only robot command forwarder |

These are data owners, not new processes. SCAN Task contains both timer
schedules on one worker: 100 Hz FSM, 20 Hz collision checking. Follower runs
from the endpoint control tick (`nav` and `teleop_avoid`: 100 Hz). A timer
callback does not create a new thread or a new navigation goal.

A reference generation changes when the intended route is replaced, not on
every pose sample. A collision generation changes with collision content or
window position; new observation timestamps still advance when content stays
unchanged. A new trajectory ID denotes a newly published spline, not every
control tick. These three identities must not be substituted for each other.

### Tracking

[`tracking/follower.hpp`](tracking/follower.hpp) exposes the `Follower` control
boundary. Callers submit either a geometric path or an exact B-spline through
the same `follow` concept. Algorithm state remains private to `Follower`.
The existing `LocalPlan` target selects the path or spline implementation directly;
there is no second target variant, factory registry, or dynamic algorithm map.

The functional result is a pre-safety body-frame `Twist`. Heading error,
distance-to-end, turn scaling, and acceleration decisions are controller
diagnostics; they are not alternative robot command outputs.

### Navigation execution

[`navigation/executor.hpp`](navigation/executor.hpp) exposes:

- `setRoute()` and `clear()` for an admitted global route;
- one `tick(const ExecutionInput&)` entry for route execution or
  local-planner-assisted teleoperation;
- one `ExecutionOutput` containing local telemetry and pre-safety velocity.

Normal autonomy always uses local planning before following. Goal completion,
terminal yaw alignment, verified two-phase 3D recovery (escape translation +
deadband-safe rotation), and fail-closed stopping are the intentional
exceptions. See [`navigation/README.md`](navigation/README.md).

The endpoint retains an accepted goal through ordinary local obstruction via a
three-layer recovery loop: `Executor`/`NavFsm` blockage escalation and
`blocked_regions_` retention (3 replans -> `Recovering`, preserving discovered
dead ends across retries `1..max-1` and re-anchoring after backup), two-phase
3D `RotateRecovery` (`EscapeTranslate` + deadband-safe `Rotate`), and
`FinalControl` (`FinalMode::kAutonomyRecovery`) 3D safety gating. Recovery
completion requests a stopped global replacement search; a no-path replacement
holds zero output and retries after 0.5 s (`>= 1.0 s` on
`recovery_surrounded_blocked`), with one search in flight, without exhausting a
lifetime retry allowance. A successful replacement returns to Executor and
local tracking. Pause suspends this cycle; cancel and explicit interruption
retain their own handling. See the [runtime contract](../../../docs/runtime.md)
for task and motion boundaries.

## Product and Host boundary

Both `real` and `sim` Products select the native navigation endpoint as the
autonomy owner. The Product chain is C++
`navd -> Executor -> Planner/Follower -> command boundary -> DDS command output`.

The Python Host submits typed commands through the native client and presents
skills, status, and inspection capabilities. It does not
run a second planner, follower, safety mux, or motion writer.

## Build and test

### Windows x64

Windows navigation uses the MSVC ABI exclusively. MinGW, MSYS2 `clang64`, and
ambient Conda compilers are unsupported because they can select incompatible
runtime and GoogleTest libraries. Use the Visual Studio preset even when those
tools are present in `PATH`:

```powershell
cmake --preset windows-x64-nav-portable --fresh
cmake --build --preset windows-x64-nav-portable
ctest --preset windows-x64-nav-portable
```

### Linux x64

```bash
cmake --preset linux-x64-nav-portable
cmake --build --preset linux-x64-nav-portable
ctest --preset linux-x64-nav-portable
```

### Linux aarch64 target

The aarch64 preset is native-on-target; it is not a cross-compilation preset.

```bash
cmake --preset linux-aarch64-nav-portable
cmake --build --preset linux-aarch64-nav-portable
ctest --preset linux-aarch64-nav-portable
```

Endpoint dependencies, CycloneDDS SDK setup, deployment, and field validation
belong in the build and endpoint guides rather than this component overview.

## Detailed references

- [Product runtime and navigation contract](../../../docs/runtime.md)
- [Architecture](../../../docs/architecture.md)
- [Native build guide](../../../docs/getting-started.md)
- [Navigation execution](navigation/README.md)
- [SCAN backend](planning/local/scan/README.md)
- [OctoPlanner3D backend](planning/global/octoplanner/README.md)
