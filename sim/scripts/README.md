# Simulation scripts

Product simulation uses native DDS processes. New acceptance work belongs in
the native MuJoCo entrypoints below, not in a second Python navigation stack.

## Contents

- `mujoco/` is the tracked, stable Product/native acceptance surface.
- `factory_demo/`, when present locally, is a generated demo workspace rather
  than a Python package or stable command surface.
- Runtime verdict construction belongs to `sim/runtime/qualification/`; do not
  recreate a parallel `scripts/qualification/` implementation.

## Product acceptance

- `mujoco/product_acceptance.py` — Product-level MuJoCo acceptance.
- `mujoco/native_navigation_acceptance.py` — native SLAM, traversability,
  navigation, driver command, and optional video evidence.
- `mujoco/native_control_mode_acceptance.py` — autonomy, teleop, and
  teleop-avoid control-mode acceptance.
- `mujoco/inspection_native_acceptance.py` — inspection Product acceptance.
- `mujoco/explore_native_acceptance.py` — explore Product acceptance.
- `mujoco/map_native_acceptance.py` — native saved-map acceptance.
- `mujoco/teleop_native_acceptance.py` — native teleop acceptance.
- `mujoco/teleop_avoid_native_acceptance.py` — native assisted teleop acceptance.

## Sensors, mapping, and evidence

- `mujoco/native_dds_sensors.py` — MuJoCo sensor feed over typed DDS.
- `mujoco/continuous_mapping_quality_gate.py` — continuous native mapping check;
  consumes a map already saved through SDK/Gateway -> mapd and never invokes
  `slamctl save-map` directly.
- `mujoco/saved_map_relocalization.py` — native saved-map relocalization.
- `mujoco/sunrise_mapping.py` — remote continuous-mapping `run` and `sweep` entrypoints.
- `mujoco/continuous_walk.py` — Thunder V4 continuous-walk qualification.
- `mujoco/native_recording_acceptance.py` — native recording acceptance.
- `mujoco/native_navigation_video.py` — native navigation evidence video.

Offline navigation comparison lives at
`python -m sim.evaluation.navigation_replay`; it is evaluation, not a Product
acceptance launcher.

MCAP recording and replay are diagnostic tools. They do not add Products or
own Product lifecycle.

## Diagnostics and setup

- `python -m sim.diagnostics` — summarize current gate reports, or run one
  simulation Product through `ProductControl` before collecting the reports.
- `python -m sim.diagnostics.dimos_gap` — read-only gap view over the current
  native gate set.
- `python -m sim.diagnostics.gazebo_tf` — read-only Gazebo/TF contract smoke.
- `scripts/sim/setup_linux_validation_host.sh` — ROS-free Linux native
  validation setup.

The formal feeder publishes `mujoco_feeder.live.json` in its Product session
directory. `step_timings` aggregates all completed sensor ticks since the previous
publication attempt: sample/substep/policy-update counts, current simulation time,
and per-tick `mean_ms`/`max_ms`. The stages are data-lock acquisition, policy update
(observation, inference, and control writes), dynamics (torque refresh and MuJoCo
step), and state read. `wall` covers the full tick; `thread_cpu` covers only the
calling thread, not inference workers. Stage wall times include scheduling waits,
so they identify where a delay occurs, not necessarily which process causes it.

The existing `physics_ms` is the latest full feeder step, not pure `mj_step`
time. `viewer_ms` belongs to the separate viewer thread; do not add it to tick
time. These diagnostics do not alter simulation time, sensor timestamps, control
rates, or navigation acceptance thresholds.

## MuJoCo navigation clock and validation

The MuJoCo RunPlan selects `LINGTU_NAV_EXECUTION_CLOCK=simulation`. The formal
feeder sends `engine.sim_time` in the existing IMU record pipe; the native
publisher emits `/sim/clock` (`rt/sim/clock`) using the existing DDS `Time` type.
Sensor timestamps keep their existing wall-time contract. SCAN and Follower
consume physical time without extrapolating it while the simulator is slow.
Real runs keep steady time. Raw teleop does not require this trajectory clock.

Navd checks clock delivery age using the existing odometry freshness budget in
steady time. Missing/stale time pauses planned motion; a physics-clock reset
requires a new Product run so an old spline cannot resume in the new world.
Driver, sensor and final-control timeouts are not paused. AStar's computation
budget remains 0.2 steady seconds.

Validate in this order, without changing navigation acceptance thresholds:

1. Native regressions: held/advancing physical clock in Task and Follower; DDS
   zero/repeated/invalid samples; missing/stale/reset clock at the input gate;
   real clock behavior, CMU and SCAN regression suites.
2. Short formal `nav + scan` run with truth localization: straight and corner
   segments, then slow physics to approximately 0.5 real-time factor. Compare
   physical time, spline/reference motion and actual robot motion. A pause
   must not advance the reference by wall time, and lost clock/Driver delivery
   must still stop motion. Use feeder `step_timings` to locate any slow stage.
3. Long-range industrial-park run: Thunder's formal model and policy, start
   `(3,4)`, goal `(56,32)`, at least 50 m actual travel, `REACHED`, error at most
   0.5 m, no entity contacts and final zero-command acknowledgement. Display
   live cloud, global Route, committed SCAN spline and actual trail together.

A green preview represents the committed spline, not a line redrawn from the
robot each render frame. Compare its start with the measured planning-start
snapshot; compare tracking with the reference at the physical execution time.
Do not treat unit tests or a preview image as evidence that the long run passed.

Formal goal reports include `tracking`, computed from the reference and measured
position captured by the same Follower step in `last_local.tracking`. This is
time-aligned position error: a robot on the path but behind its scheduled target
still has nonzero error. Heading lookahead and later feeder poses are not used.
Repeated samples at the same physical execution time and trajectory ID count
once; absent valid evidence is reported as unavailable, never zero error.
Status snapshots are not a 100 Hz control-period measurement.

`runtime_evidence` records the RunPlan-selected artifacts, execution clock,
simulation settings, source revision and dirty state. File timestamps and the
source revision do not attest to the binary's build revision; retain the actual
build output when validating a run. The formal MuJoCo runner rejects a RunPlan
that does not select the simulation clock.

## Boundary

These scripts prove simulation behavior only. They do not prove S100P field
readiness or authorize physical motion.
