# Testing and Evidence

**Status:** Current validation and claim policy
**Audience:** Developers, release engineers, simulation users, and field operators
**Runs on:** Local development, native simulation, target compute, and physical robots

Choose a test for the claim being made. Before running it, state which failure
it can reveal and what changes if it fails.

## Evidence levels

| Level | Proves | Does not prove |
| --- | --- | --- |
| Local contract | Named schema, algorithm, ownership, or failure behavior | Cross-process timing, physics, or robot behavior |
| Native simulation | Named component/Product on that simulator and platform | Field calibration, networking, or physical safety |
| Field no-motion | Release identity, ownership, freshness, readiness, stop barriers | Locomotion |
| Supervised field motion | Recorded bounded scenario on the named robot | Other maps, speeds, environments, or releases |

A running process is not readiness; a component pass is not a Product pass.
Windows and Linux/WSL require independent evidence. Simulation never proves
physical motion safety.

## Local checks

Use the affected unit/contract test first, then only relevant checks:

| Change | Check |
| --- | --- |
| Documentation and Web guide links | `python -m pytest tests/docs/test_documentation_navigation.py -q` |
| Documentation structure and local links | `python tools/validate/validate_docs.py` |
| Generated API inventory | `python tools/docs/extract_api_docs.py --check` |
| Package ownership/imports | `python tools/validate/validate_architecture_boundaries.py` |
| Topic contracts | `python tools/validate/validate_topics.py` |

Native changes also need the owning build/tests. Mock results do not replace a
failed native build. Component test locations are indexed in
[tests/README.md](../tests/README.md).

The [official point-cloud regression](../tools/bench/README.md) retains pinned
OctoPlanner3D PCD inputs, fixed routes, missing-evidence/obstacle/support
rejections, and native path verification. Run it when changing saved-point
conversion or global planning. It is offline algorithm evidence; its inferred
free-space fixture does not qualify field map construction or robot motion.

## Product acceptance

Qualify the [delivery workflow](roadmap.md#first-delivery-scope) through one
ProductControl transaction and its recorded identity:

```text
ProductControl switch (Product + robot + env)
  -> product_session_id
  -> declared processes/streams -> readiness -> scenario
  -> terminal zero -> cleanup and rollback evidence
```

A dry run, manual process assembly, or separate component runs cannot satisfy
this gate. Save completion, fresh localization after restart, goal outcome,
and stopped output must belong to the workflow being claimed.

## Simulation gates

Record platform, Product/component scope, package/session, scenario, clock or
generation, localization provider, and artifacts. The default `teleop_avoid`
component manifest uses simulated LiDAR/IMU through native Fast-LIO2, Mapd,
SCAN, final arbitration, and the MuJoCo driver. Explicit
`mujoco_navigation_fixture` truth pose/ground isolates navigation; it cannot
qualify Fast-LIO2, raw sensor-to-map behavior, or real robot calibration.

Observe final commands, odometry, physical motion, and terminal zero, not just
a planned path. RobotSimUE adds presentation/render-sensor evidence; Editor
runs do not qualify Shipping builds. Real MID-360 data is required for new
field terrain or hardware-specific claims. See [Simulation](simulation.md).

## Field no-motion order

1. Resolve the exact Product and confirm target, release, network, map, and
   calibration identity.
2. Start through ProductControl; check unique process/topic owners and fresh
   sensors, localization, map, navigation, and driver state.
3. Prove stop barriers and zero output; record the result before motion.

```bash
bash scripts/lingtu status
PYTHONPATH=src python -m diagnostics.field.doctor --non-motion --json --strict
PYTHONPATH=src python -m diagnostics.field.soak --duration 120 --interval 2 --json --strict
```

Executable procedures live under `scripts/gates/field/`; deployment and
recovery instructions are in [Operations](operations.md).

## Supervised motion

Use a separately approved bounded scenario after no-motion gates pass. The
operator needs the map, route, speed bounds, clearance, stop mechanism, and
terminal condition. Record final zero output and driver acknowledgement.
An API ACK proves admission, not actuator behavior.

## Evidence record

Store logs, JSON, MCAP, images, and reports in `artifacts/` or an external
store. Include revision/release, Product/robot/env, Product session, platform,
scenario/map/configuration, commands, observed result, PASS/FAIL/BLOCKED, and
the remaining blocker. Link the bundle from the release, issue, or review.
When diagnosing a lifecycle transaction, the internal execution snapshot may
also be recorded; it is evidence for that ProductControl run, not a separate
acceptance stage.
Existing field handoffs retain their date and scope; they do not supersede
current configuration or substitute for a fresh acceptance run.

Keep each run in its own directory. Put build intermediates and test caches
in `build/`; archive completed evidence bundles outside the checkout without
separating reports from their data. Do not discard the only copy of a map,
model, calibration, or referenced field result. See the
[artifact storage policy](../artifacts/README.md).

## Current claim boundary

The repository has local contracts and selected native simulation gates.
Autonomous field readiness requires fresh target, no-motion, fault-injection,
and supervised-motion evidence for each claimed robot and release. Remaining
gates are in [Roadmap](roadmap.md).
