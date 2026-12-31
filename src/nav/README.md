# Navigation

`src/nav/` contains LingTu's navigation command surface, while native
navigation, local/global planning, and exploration execution live in pure-Rust
crates under `src/kernels/nav/` and `src/kernels/explore/explore_core/`.
Current `real` and `sim` Products use the same native endpoint shape.

```text
Gateway / Agent / CLI
  -> NavSkills
  -> GoalService
  -> native command adapter
  -> navd
       -> global planning
       -> local planning
       -> route tracking
       -> safety and motion authority
  -> /nav/cmd_vel
  -> driver
```

Python does not run a second navigation planner or motion-control chain.

## Ownership

Host-side Python owns:

- typed goal, cancel, stop, teleop, exploration, and inspection commands;
- Agent/MCP navigation skills;
- inspection service facade;
- native client adapters;
- status and telemetry presentation outside this package.

Native Rust `navd` (`src/kernels/nav/nav_rt/`) owns:

- saved-map goal admission and 3D MLS global planning (`mls_core`);
- unified `ActiveGoal` execution covering single-goal, multi-point waypoint
  missions, exploration segments, and inspection checkpoints;
- 3D local perception and planning (`LocalObstacleMap`, `LocalSurfaceClassifier`,
  `LocalEsdf3d`, `MotionLayer`, `ScanGrid`) driving `Mppi3dController`;
- recovery (`RotateRecovery`), geofence, glass/depth fusion, and freshness gates;
- final velocity shaping (`LtNavSmoother`), pitched 3D final safety, motion
  authority, E-stop, and `/nav/cmd_vel` output.

Map storage and live map state remain under `src/maps/`. SLAM,
traversability, and the robot driver remain separate native processes connected
to `navd` through typed DDS.

## Package layout

| Area | Responsibility |
| --- | --- |
| `commands/` | Host Module that forwards typed navigation commands to `navd`. |
| `services/` | Low-rate goal admission, task bookkeeping, and frame helpers. |
| `skills/` | Agent/MCP command and status surface. |
| `inspection/` | Python inspection facade; execution is native. |
| `adapters/native/` | Native command, operator-motion, exploration, and inspection clients. |

Native navigation crates live under `src/kernels/nav/` (`mls_core`,
`nav_geom`, `nav_local`, `nav_ctrl`, `nav_core`, `inspection_core`,
`nav_client`, `nav_rt`) and exploration core under
`src/kernels/explore/explore_core/`. See
[`src/kernels/nav/README.md`](../kernels/nav/README.md) for the crate DAG,
tick-by-tick pipeline, and lean safety-test contract.

Local motion execution uses `Mppi3dController` over `ScanGrid` + `LocalEsdf3d`
+ `MotionLayer`, with `RotateRecovery` for collision-checked escape and
`LtNavSmoother` + `evaluate_final_safety_with_grid_pitched` as the final 3D
safety gate.

## Product rules

- A goal is intent, not a motor command. It must pass through `navd` planning,
  tracking, safety, and authority before reaching the driver.
- `mls_core` (OctoPlanner3D) is the saved-map 3D global planner; it does not
  silently fall back to a 2D occupancy grid.
- Local avoidance, recovery, and final safety share the same 3D `ScanGrid`
  geometry and quadruped `BodyProfile3d`.
- `real` and `sim` differ in endpoints and devices, not in navigation
  ownership. Both use native `navd` rather than a Python planning substitute.
- `/nav/global_path` and `/nav/local_path` are telemetry. Internal planner-to-
  tracker handoff is a direct in-process Rust call inside `navd`.
- Only the driver forwards the final checked command to robot hardware.

Recovery uses the same 3-D collision queries and selected body as LocalPlanner.
Explicit compound bodies query measured occupancy; the legacy cylinder path
uses its matching inflated map. Neither path authorizes motion through a 2-D
projection or adds a second inflation. Candidate retries use current geometry
without a separate map-generation barrier. The endpoint owns input freshness
and final checked output; Recovery owns only its bounded candidate search and
execution progress.

The input gate resumes on the first valid sample. The retired
`--input-recovery-frames` and `LINGTU_NAV_INPUT_RECOVERY_FRAMES` settings had
no effect on that rule and have been removed from native launch and MuJoCo
acceptance configuration.

Finding a collision-free path does not prove that the selected locomotion
policy can execute it. Record the robot, policy, body part set and measured
motion for each MuJoCo trial; do not apply historical 4998-controller results
to the current Thunder v39 model61128. Current failures and validation levels
are tracked in [the testing guide](../../docs/testing.md).

For an active route, intermittent `Ready` / `Pending` / `Blocked` local plans
must not erase the observation that a commanded robot has made no progress.
The existing two-second no-progress trigger can therefore enter recovery even
when planning alternates between success and failure. Recovery still needs a
collision-checked action; a dynamic obstacle overlapping the body can rule out
every candidate.

Missing or stale motion inputs hold execution until current data is available.
Valid position, required transforms, local collision data and driver state are
admitted on the current tick without a second multi-frame recovery counter.
An auxiliary health message is not an independent readiness barrier; a current
explicit LOST or catastrophic localization report still holds motion. Scheduler
recovery releases its own temporary hold without taking operator authority or
discarding the route. Explicit pause, takeover and E-stop remain independent.

## References

- [Short file index](FILES.md)
- [Native compute kernels](../kernels/README.md)
- [Native runtime (`nav_rt`)](../kernels/nav/nav_rt/Cargo.toml)
- [Architecture and ownership](../../docs/architecture.md)
- [Product runtime and native dataflow](../../docs/runtime.md)

## Verification

Python tests cover the retained Host command and facade surfaces under
`tests/nav/`; exploration contract and wiring tests live under
`tests/runtime/`, `tests/contracts/`, and `tests/sim/`. Native planner,
tracker, endpoint, and safety tests are run via Cargo across the pure-Rust
crates under [`src/kernels/nav/`](../kernels/README.md).
