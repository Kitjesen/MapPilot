# SCAN replan continuity correction — 2026-09-06

## Scope

Native MuJoCo simulation only: formal ProductControl/RunPlan, Thunder V4,
`policy_1119.onnx`, truth localization, same-source IndustrialPark map,
OctoPlanner3D and SCAN. Start XY `(3,4)`, goal XY `(6,4)`.
This is a short diagnostic, not the 50 m navigation or field-motion acceptance.
No policy weights, MJCF, DDS contract, safety thresholds or CMU changes.

## Confirmed defects and correction

The measured-start integration replaced both the replan position and its
derivatives: `startVel = odomVel`, `startAcc = 0`. This removed the upstream
derivative continuity. A deterministic regression with lateral measured
velocity `0.55 m/s` showed the emitted spline inheriting that lateral velocity,
even though the previous spline's lateral velocity was zero. Body oscillation
could therefore become a new commanded lateral movement on each replan.

Continuous `REFERENCE_PATH` replans now retain the previous spline's velocity
and acceleration at the current planning execution time, while the new position
still comes from odometry. First references and recovery still use measured
velocity. The existing polynomial initializer, optimizer and controller remain
unchanged. This is a correction to LingTu's documented measured-position
adaptation, not a claim of full upstream output parity.

A separate MuJoCo adapter bug confused body-local free-joint angular `qvel`
with world angular velocity. The no-named-IMU fallback double-rotated it, and
`RobotState.angular_velocity` exposed it without the declared world rotation.
Both are corrected. The current Thunder run has named, body-aligned IMU sensors;
the fallback error is **not established as the cause of its tracking drift**.
See [MuJoCo free-joint conventions](https://mujoco.readthedocs.io/en/stable/overview.html#floating-objects).

Live feeder evidence now includes the last policy-input physical timestamp,
body command, gyro and projected gravity, plus the Driver output sequence and
observed world velocity. Policy and Driver snapshots can differ by an inference
period; they must not be treated as a same-timestamp pair without alignment.

## Evidence

Artifacts are local under `artifacts/scan_nav_clock/<run>/`, each with
`report.json`, `samples.json`, `run_plan.json` and process logs.
Tracking error uses reference and measured position captured in the same
Follower step; the diagnostic samples are not a full 100 Hz error trace.

| Run | Replan derivatives | Max XY tracking error | Goal error | Result |
| --- | --- | ---: | ---: | --- |
| `straight02` | instantaneous odometry | 49.5 cm | 22.7 cm | Reached; ready gate failed |
| `straight03` | instantaneous odometry | 9.6 cm | 10.0 cm | Reached; ready gate failed |
| `straight04` | instantaneous odometry | 25.6 cm | 7.4 cm | Short diagnostic passed |
| `straight05` | continuous previous spline | 16.7 cm | 3.7 cm | Reached; ready gate failed |
| `straight06` | continuous previous spline | 8.3 cm | 10.1 cm | Short diagnostic passed |

Both corrected runs had zero entity contacts and confirmed terminal
`zero_applied`. Their traveled distances were 3.171 m and 3.075 m.
`straight05` readiness was 76/78: one missing nav JSON snapshot during
`PATH_ACTIVE`, and one Driver timeout snapshot after `REACHED`.
`straight06` readiness was 85/86. The 98% gate was not lowered or redefined.

The baseline itself varies significantly. Two corrected runs demonstrate that
the integration still executes and reaches the goal; they do not establish
elimination of all intermittent oscillation or quantify a reliable percentage
improvement over baseline.

Verification: SCAN planner 14 passed (including first measured-state planning
and two successive position reanchors with derivative checks); MuJoCo runtime
156 passed / 2 skipped; formal feeder 94 passed; targeted Ruff and diff checks
passed. Release navd was rebuilt from this integration worktree. Existing
upstream MSVC warnings in polynomial/plan-container/L-BFGS headers remain.

## Remaining

- Repeat the original long route and its failing turn; short straight runs do
  not prove that case fixed.
- Resolve the missing-status snapshot and distinguish terminal lifecycle
  snapshots from motion readiness without weakening acceptance.
- Control-loop deadline misses and physical policy response still need their
  own timing evidence; the 49.5 cm peak cannot be attributed solely to the
  corrected replan defect.
