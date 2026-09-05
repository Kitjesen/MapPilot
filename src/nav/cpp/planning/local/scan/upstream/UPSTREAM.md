# SCAN-Planner upstream

- Repository: https://github.com/wuyi2121/SCAN-Planner
- Commit: `348e8a590a50a5a6bbab8d8c6dcfd171f009be26`
- License: Apache-2.0
- License copy: [`LICENSE`](LICENSE)

Except for the measured-state reanchoring below, the runtime has a parity contract:
with the same valid
sensor/odometry/reference events, effective parameters and callback order, it
must produce the same inflated occupancy queries, DynAStar path, optimized
control points, B-spline, FSM transitions and closed-loop velocity command as
the pinned commit. Other behavioral changes require explicit scope and evidence.

## Intentional LingTu difference: measured reference starts

`SCANReplanFSM` starts `REFERENCE_PATH` replanning from the latest supplied
odometry position. Continuous replans retain the previous spline's velocity
and acceleration at the current execution time, preserving upstream derivative
continuity instead of injecting instantaneous gait-induced velocity into each
new command. New references and recovery start with measured velocity and zero
acceleration because odometry supplies no measured acceleration.
It uses the existing polynomial initializer rather
than the old-spline reuse branch, which samples the old planned position and
derivatives regardless of the new start arguments. The global reference remains
unchanged; the existing target selection, collision checks, optimizer, spline
equations and closed-loop controller are retained.

This is a user-requested behavior change, not output-equivalent to the pinned
reference-mode FSM. It prevents repeated replans from starting farther ahead
when the physical robot lags or slips off the previous trajectory. Tests in
`tests/nav/cpp/test_scan_planner.cpp` check the actual emitted spline and its
preview against stopped, moving and laterally oscillating measured states, and
verify derivative continuity across consecutive replans. The start is the odometry
snapshot used for planning, not a promise that it equals the robot pose later
when the asynchronous result is displayed. Simulation clock alignment remains
a separate requirement, supplied by the adapter as described below.

## Execution time and computation budget

The formal MuJoCo feeder supplies physical simulation time to the SCAN Task,
PlannerManager and Follower. While that clock is unchanged, neither queued
snapshot age nor optimizer wall time advances the trajectory clock. Real runs
retain steady-time progression. This replaces ROS clock injection at the
adapter boundary; it does not alter spline or control equations.

The Follower also returns the last executed spline ID and phase through
`PlanClock::trajectoryProgress`. The SCAN adapter accepts it only for the
matching active spline. Both FSM timers anchor `local_data_.start_time_` to that
phase instead of extrapolating past delayed installation, heading freezes or
Endpoint holds. A repeated snapshot does not advance execution. New IDs start
at phase zero in the controller; feedback for a replaced ID is ignored.
This explicit feedback is a LingTu scheduling adaptation, not a feature claimed
to exist in the pinned ROS implementation. Search, optimization and controller
equations are unchanged.

DynAStar keeps its separate steady-clock 0.2-second computation budget. A paused
simulation must not disable the search deadline. Endpoint sensor freshness,
Driver freshness and final-control timeouts also remain on wall/steady time.

## Preserved core

The corresponding upstream algorithm and its L-BFGS dependency are retained
together under this directory for:

- projected `DynAStar`;
- polynomial initialization and rebound/L-BFGS optimization;
- uniform B-spline evaluation and time reallocation;
- `PlannerManager` and the six-state replanning FSM;
- the 100 Hz FSM/controller and 20 Hz future-collision callback semantics;
- the official closed-loop controller equations.

Apart from that documented FSM difference, LingTu changes are limited to replacing ROS values and
callbacks with ordinary C++ values, injecting the same clock, adding the
LingTu namespace, and C++17/MSVC portability. Invalid transport input is
rejected before it reaches this core; parity is defined for inputs accepted by
the official SCAN callback contracts.

`plan_env/grid_map.*` is the explicit map query seam. Mapd owns the official
raycast, log-odds and incremental-inflation semantics, then exposes the same
logical inflated grid through `GridMap::getInflateOccupancy()`. Four storage
optimizations are permitted because they do not change a logical cell result:

- a ring index replaces whole-grid memory moves when the window slides;
- one-bit occupancy storage replaces one byte per inflated cell on DDS;
- wider per-frame vote counters avoid signed overflow;
- per-frame bit sets replace the upstream `char` ray tags and their wraparound.

The SCAN Mapd profile disables generic time decay, so occupancy changes only
from ray evidence or rolling-window eviction. AStar node-pool reuse is likewise
an allocation optimization; node generation tags preserve the same search
state and ordering.

Thunder's measured cylinder radius/offset are explicit robot inputs. The
algorithm defaults remain the official Go2 values. RViz visualization, the Go2
gait publisher, the kinematic simulator, the open-loop controller and the
unused gradient-descent optimizer are not part of the official closed-loop
planning path and are intentionally not built into `navd`.
