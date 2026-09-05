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
