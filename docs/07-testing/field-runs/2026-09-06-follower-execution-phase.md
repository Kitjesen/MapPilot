# Follower execution-phase correction

Scope: native tests and formal MuJoCo truth localization, not field motion.
Worktree: `codex/scan-nav-integration`. No policy, MJCF, controller gains,
collision thresholds or DDS wire changes.

## Confirmed defects

1. Follower starts a received spline at zero and can freeze its execution phase.
   SCAN inferred progress from planning time and a delayed freeze boolean.
   The clocks could disagree after installation delay, turns or control holds.
   A regression reproduced trajectory ID 1 being replaced by ID 2 when only
   0.1 seconds had actually been executed, although the outer clock had advanced
   by roughly three seconds.
2. `Executor::pauseLinearMotion()` paused the planner/controller but retained
   the previous expected-motion stall interval. After a commanded hold, the
   Executor entered `recovery_translation_active` instead of resuming tracking.

## Changes

- `4380676e`: Follower owns the executed spline ID/phase and exposes a small
  value through `trajectoryProgress()`. Executor passes it in `PlanClock`;
  Task copies that scalar feedback with its existing immutable-input snapshot.
  SCAN accepts only a matching spline ID. Both FSM timers use the reported
  phase for local trajectory timing, derivative handoff and collision checking.
  No phase is extrapolated from the age of a repeated feedback snapshot.
- `109db7c1`: commanded pauses clear expected-motion stall history, retaining
  the active route and spline. Genuine blocked-motion recovery stays enabled.

The explicit progress feedback is a documented LingTu scheduling adaptation,
not a claim of identical upstream ROS scheduling. Controller equations and
map-to-body velocity rotation remain unchanged. New spline IDs still start at
phase zero; reset/epoch transitions discard the old Follower progress.

## Native evidence

- Follower: 30 passed, including path/spline control, frame rotation, heading
  freeze, pause/resume, new-ID zero phase and reset.
- SCAN: 17 passed, including the previously failing clock case, two derivative
  handoffs and rejection of replaced-ID feedback.
- Task: 13 passed.
- Existing Executor suite: 61 passed before the pause correction.
- Pause correction: 4 targeted Executor tests passed, including the red/green
  pause regression, normal recovery, TF correction and epoch reset.
- Release `navd` rebuilt from this worktree. Existing upstream MSVC warnings
  remain; no new controller warnings were introduced.

These tests do not establish that the previously observed 49.5 cm physical
tracking peak has been eliminated.

## Long-route validation

This run predates the motion-limit wiring follow-up below and is not dynamic
evidence for that follow-up.

Artifacts: `artifacts/scan_nav_clock/follower_long01/`.
Formal `ProductControl` runs `nav + scan` with MuJoCo truth localization, the
Thunder policy, industrial-park spawn from RunPlan and the same-source saved map.
Goal: `(56, 32, 0.3)`. Gates: at least 50 m traveled and net displacement,
goal error at most 0.5 m, zero entity contacts, 98% input readiness and terminal
`zero_applied` acknowledgement. Runtime limit: 420 seconds.

Result: **passed** (`ok=true`, no blockers).

| Evidence | Result |
| --- | ---: |
| Traveled XY distance | 64.366 m |
| Net XY displacement | 60.174 m |
| Final XY goal error | 0.297 m |
| Input ready fraction | 98.0044% |
| Entity contact steps | 0 |
| Paired tracking samples | 727 |
| XY tracking RMSE | 5.30 cm |
| XY tracking p95 | 6.81 cm |
| XY tracking sampled peak | 30.45 cm |
| Maximum absolute roll / pitch | 0.219 / 0.087 rad |

The goal reached its terminal reached state, feeder acknowledged
`zero_applied` with `terminal_ack=true`, and ProductControl was verified stopped
after the run. The full route exceeded the previously reported 29.3 m failure
distance and completed without a posture-limit exit.

Tracking values are paired reference/measurement values from individual
Follower steps, sampled via native status snapshots; they are **not** a complete
100 Hz peak trace or proof of deadline compliance. One successful long run does
not establish repeatability or eliminate the remaining 30.45 cm sampled peak.
No field-motion readiness claim follows from this MuJoCo result.

Reproduction uses the existing acceptance entry:

```powershell
$env:PYTHONPATH='src;.'
& 'D:/inovxio/brain/lingtu/.venv/Scripts/python.exe' `
  sim/scripts/mujoco/native_navigation_acceptance.py `
  --product-map artifacts/scan_nav_long/same_source_map `
  --manifest artifacts/scan_nav_clock/long_manifest.json `
  --out-dir artifacts/scan_nav_clock/follower_long02
```

Use a fresh output directory and a stopped sim Product. The local manifest has
the goal, limits and gates documented above; its spawn/height are not overrides.

## Motion-limit wiring follow-up

Three separately committed fixes, without changing SCAN controller equations:

- `5d090c3b`: pass configured speed/acceleration into SCAN planning instead of
  leaving `scan.maxVelocity/maxAcceleration` at unrelated defaults.
- `6dbe4b18`: resolve SCAN controller axis/yaw limits against the existing final
  command boundary, and share the effective reference-speed budget with the
  planner, Executor and status. The teleop-avoid profile resolves to 0.5 m/s
  forward, retaining the lower 0.35 m/s lateral limit. FinalControl is unchanged.
- `80cbec62`: explicitly retain the former 0.5 m/s² SCAN trajectory acceleration
  in the teleop-avoid Product, avoiding the generic 1.0 m/s² compiler default
  when the newly connected parameter takes effect. CMU still uses its own
  unchanged follower profile.

Red/green evidence: the config test first rejected the unchanged planner
default after configuring 0.4 m/s and 0.3 m/s². A second test exercised a real
Follower spline and found downstream speed/yaw clipping, then passed after
limit resolution. Product compilation initially produced acceleration 1.0,
then passed with the explicit 0.5 declaration.

Release navd and selected native test executables were rebuilt in this worktree.
The selected CTest run was 65 passed / 1 failed. The remaining failure was
`CmuTeleop.RollsPastBoxWithPhysicalClearance`: lateral return error 14.2718 m
against 0.25 m and heading 0.794406 rad against 0.35 rad. This test and its
planner/Follower/Executor dependencies are unchanged from pre-follow-up
`25e27e40`; it does not link the modified Endpoint config builder. Its thresholds
were not changed. Initial missing test executables were built before this run.

Python native-nav config tests: 26 passed. The broader config/motion selection
was 38 passed / 2 failed: `test_motion.py` still expected goal tolerance 0.35
instead of the existing nav Product's 0.15, and absence of the existing
`LINGTU_NAV_SCAN_FINISH_DISTANCE_M` environment entry. The failing tests and
their nav Product/compiler inputs were unchanged by this follow-up.
Ruff on the touched Python test and `git diff --check` passed.

No new MuJoCo or field run was performed. In particular, the earlier autonomous
run already had matching 0.75 m/s caps; fixing teleop/config wiring is not evidence
that its 30.45 cm physical tracking peak has been removed.

## Repeated long run after motion-limit wiring

`follower_long02` ran the same formal ProductControl entry, manifest, saved map,
truth localization and windowed Thunder simulation at `de667f91`.

| Evidence | Result |
| --- | ---: |
| Acceptance | Passed; no blockers |
| Traveled / net XY distance | 63.862 / 60.030 m |
| Final XY goal error | 0.0974 m |
| Input ready fraction | 98.3112% |
| Entity contact steps | 0 |
| Paired tracking samples | 694 |
| XY tracking RMSE / p95 / sampled peak | 4.04 / 5.95 / 30.26 cm |
| Maximum absolute roll / pitch | 0.238 / 0.176 rad |
| Initial global planning | 27.604 s; 8 Route points |

The goal lifecycle reported `REACHED`; shutdown acknowledged `zero_applied`,
`terminal_ack=true`, and ProductControl was subsequently stopped. This is native
MuJoCo motion evidence, not field or SLAM validation. The same original gates
were used; passing navigation does not certify smoothness or 100 Hz deadlines.

At the sampled tracking peak (simulation time 182.490 s, spline 63, phase
1.205 s), the input gate was ready and FinalControl accepted the command without
clipping. Follower commanded body velocity `(0.731821, -0.164128)` m/s, while the
paired measured velocity was `(0.633643, 0.191976)` m/s. Thus the measured lateral
motion opposed the correction at that instant and the commanded XY norm had
already reached 0.75 m/s. This is evidence of tracking lag, not proof of a
coordinate-transform defect or an incorrect controller gain. The status samples
are not a complete control-rate trace.

## Global costmap preparation optimization

`a1bc1b39` moves the spherical-radius rejection before map/set queries in the
two global costmap builders. It also removes repeated bounds queries for cells
that must already belong to the bounds-checked `traversable_cells_` set. No
cost formula, cell radius, collision rule, search branch or SCAN code changed.

A standalone replay used the map, start, goal and effective options from
`follower_long02`. Temporary stage probes were removed before the final build.

| Measured stage | Before | After |
| --- | ---: | ---: |
| Preblocked costmap | 5.029 s | 0.739 s |
| Obstacle-clearance costmap | 2.497 s | 0.523 s |
| Entire standalone plan | 25.709 s | 22.034 s |

The exact request, constraints and all 8 output points were compared equal;
both searches used 64,482 iterations and 95 raw waypoints. Costmap cell counts
also remained 5,701 and 81,737 respectively. These are individual local timings,
not a p95 benchmark or a guarantee of end-to-end speedup under GUI/sensor load.

Release navd and the headless planner were rebuilt. The existing
`octoplanner3d_no_air_climb_smoke` and `octoplanner3d_queue_node_compare_smoke`
both passed, covering ground support, body clearance, static-map boundaries,
temporary overlays, cancellation, same-floor constraints and queue ordering.
Replay artifacts are `artifacts/scan_nav_clock/global_before.json` and
`global_after_cost_order.json`.

### Remaining timing gap

For `follower_long02`, the final 600-cycle health window reported 130 deadline
misses (21.67%), work p95 25.12 ms and maximum 67.67 ms for a 10 ms period. The
window was explicitly unhealthy (`deadline_miss_ratio_high`). Navigation
acceptance does not currently gate that metric, so its passing result must not
be described as a 100 Hz timing pass.

The sampled outer `runtime` bucket correlated with snapshot overruns; stale
`motion_update_last` measurements did not. These fields overlap or retain prior
measurements and must not be added together as a per-cycle CPU budget. Before
changing scheduling, measure the inner `advance_runtime` stages on the same
overrun cycles, separating elapsed wall time from actual CPU work. No scheduling
or timer change was made from these inconclusive aggregate correlations.

## Long run with the global optimization

`follower_long03` used rebuilt navd at `a1bc1b39`, the same Product/map/goal,
windowed viewer and original thresholds. The only source modification during
this run was this evidence document; the acceptance script changes below were
made after shutdown.

| Evidence | Result |
| --- | ---: |
| Goal lifecycle | REACHED |
| Traveled / net XY distance | 63.842 / 60.060 m |
| Final XY goal error | 0.1349 m |
| Input ready fraction | **96.5846% — below 98%** |
| Entity contact steps | 0 |
| Paired tracking samples | 1,107 |
| XY tracking RMSE / p95 / sampled peak | 4.26 / 7.90 / 29.19 cm |
| Maximum absolute roll / pitch | 0.270 / 0.109 rad |
| Initial global planning under runtime load | 30.968 s |
| Final stop | `zero_applied`, `terminal_ack=true` |

**Overall acceptance failed** with `input_not_continuously_ready`, despite
physical arrival and verified stopping. ProductControl was confirmed stopped.
The standalone optimization did not produce a measured end-to-end global
latency improvement in this loaded run; no repeatable latency claim is made.

Of 1,259 observations, 43 were not ready:

- 26 reported `local_collision_stale` (18 during PATH_ACTIVE, 8 during PLANNING).
- 15 contained no navigation status; the existing reader returns an empty object
  on read/parse failure. The artifacts cannot identify which failure occurred.
- 1 reported `recovering` during PLANNING.
- 1 reported `driver_control_rejected` at the REACHED terminal sample.

Among the available non-ready statuses, odometry/TF/localization age peaked at
46.799 ms and Driver age at 46.333 ms. The observed primary stale input was the
collision map, not pose. This does not yet distinguish delayed Mapd processing,
LiDAR publication or DDS delivery. No freshness thresholds were changed.

The last timing window remained unhealthy: 80/600 deadline misses (13.33%),
work p95 18.15 ms and maximum 536.14 ms. The aggregate trace does not isolate
the cause of that maximum.

The acceptance runner now records `input_readiness` counts by reason alongside
the unchanged `ready_fraction`. Missing statuses remain in the denominator and
remain failures. Two regression cases first failed before the helper existed;
all 7 targeted readiness/goal/tracking tests then passed. Reanalysis of the
recorded samples exactly reproduced the original failed ratio; it did not
rewrite or upgrade the physical run report. See
`follower_long03/input_readiness_reanalysis.json`.

Next focused work is to time LiDAR publication → Mapd completion → Navd collision
receipt, distinguish missing status reads from true unready input, and measure
inner runtime stages on missed control cycles. The remaining ~30 cm tracking
peak needs plant/command response analysis after that delivery timing is stable.
Do not relax gates or retune official SCAN equations to mask these failures.
