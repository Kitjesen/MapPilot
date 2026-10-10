# Roadmap

**Status:** Active product roadmap
**Audience:** Product, runtime, release, simulation, and field maintainers
**Runs on:** Planning across local, simulation, release, and supported real-robot targets

This page contains only remaining cross-domain work. Shipped behavior belongs
in the owning code, configuration, and current documentation.

## First delivery scope

Prioritize the shared workflow **mapping -> durable map save/reload ->
localization -> autonomous navigation**, with safe task termination. This is
a delivery priority, not a new Product: `map` and `nav` retain their existing
declarations and ProductControl remains the lifecycle owner.

Do not narrow robot support during this work. Keep model-specific RobotConfig,
calibration, sensor bindings, and motion adapters with their existing owners.
Qualify each selected robot and platform separately; passing the shared local
contracts does not establish field readiness for any robot.

The reference workflow must demonstrate:

1. Start the `map` Product through ProductControl and establish native sensor,
   SLAM, map, and command readiness.
2. Complete a durable map-save operation and retain its map identity and
   artifacts. An admitted save request alone is not completion.
3. Stop and restart without relying on the previous process's in-memory map or
   pose. Select the saved map through ProductControl and establish valid
   localization before admitting autonomous motion.
4. Execute a navigation goal through the declared three-dimensional planning,
   collision/support checks, final command arbitration, and robot driver.
5. Observe the goal's terminal result and stopped output. Cancellation,
   localization loss, and failed startup must preserve the existing stop and
   lifecycle recovery contracts.

Build/install tooling, diagnostics, the operator interface, and focused tests
are part of delivering this workflow. Other supported Products and selectable
backends retain their contracts; unrelated research and optional features do
not become prerequisites for the first delivery.

Directory changes follow the [development rules](development.md#product-focused-simplification).
Keep source, reproducible build outputs, deployed artifacts, and irreplaceable
field evidence distinct. A clean checkout must be sufficient to build and
package the declared workflow using documented dependencies and inputs.

## Fixed boundaries

Keep ProductControl, Host/Blueprint, native DDS, and robot adapters within the
[architecture contract](architecture.md). Productization does not change
supported robots, 3-D motion safety, or the separate real/sim process owners.

## Active work

| Priority | Work | Completion gate |
| --- | --- | --- |
| P0 | Shared mapping-to-navigation delivery | The first-delivery workflow passes durable save/reload, fresh localization, goal execution, terminal zero, and lifecycle recovery; evidence identifies the robot and platform |
| P0 | Native MuJoCo qualification for `map` and `nav` | The reference workflow passes lifecycle, scenario, terminal-zero, cleanup, rollback, and repeatability on each claimed platform; preserve regression coverage for other supported Products |
| P0 | Canonical native release | `install/.../{bin,lib,etc,share}` passes package, install, activation, and rollback without production references to `build/` |
| P0 | Stable mapping/no-map `teleop_avoid` | Native sensor-to-command flow survives representative free-space, obstacle, stop, cleanup, and repeatability scenarios |
| P0 | Physical command safety on each claimed target | Fresh provenance, no-motion, fault injection, bounded supervised motion, terminal zero, and driver ACK pass on the named target |
| P1 | Dynamic-obstacle clearing and resource bounds | Labelled replay and long MID-360 runs meet residual, thin-obstacle, reset, CPU, memory, and DDS-volume limits |
| P1 | Motion and collision-aware path smoothing | Ramp, reversal, rotation, emergency zero, and safety ordering pass with an explicit path-smoother failure policy |
| P1 | Typed native map control/query | Persistent field operations no longer require a competing Python map-management path |
| P1 | Online global mapping backend | Resolve rejected-keyframe coverage, verify corrected save/reload, measure paced ARM performance, then complete supervised mapping/navigation; follow [the mapping execution plan](../src/localization/opt/NEXT_STEPS.md) |
| P2 | Route, following, and docking Products | Each has an explicit Product, typed lifecycle, safety boundary, simulation evidence, and physical evidence where applicable |
| P2 | Cross-language schema stability | DDS and shared-memory payloads carry explicit version, frame, timestamp, bounds, and compatibility tests |

## Execution order

Build the selected native artifacts, resolve a fresh Product session, then
qualify the workflow and its stop/rollback behavior on each claimed platform.
Package the Linux field release before target no-motion checks and supervised
motion. Follow [Testing](testing.md) for the evidence at each stage.

## Batch deployment — pending (2026-10-10)

These items are planned, not implemented or accepted by the deployment review.
Reuse the existing per-robot release installer, rollback and ProductControl.
Keep the initial batch delivery small enough to verify on named targets.

- [ ] P0: Separate model defaults from per-unit identity, sensor bindings,
  network configuration and measured calibration. Resolve one effective
  RobotConfig; preserve per-unit data across software upgrades. The current
  Go2 profile includes one unit's ID, camera serial and raised-mount evidence.
- [ ] P0: Make the management page reachable after installation and reboot,
  with an explicit standby/mode state. Preserve ProductControl as the only
  Product lifecycle owner and require an explicit task to start motion.
- [ ] P0: Assign a stable management address to each robot, using a static
  address or DHCP reservation. Record its robot ID and access endpoint. Keep
  vendor-internal sensor/control networks separate from management addressing;
  isolated internal networks may reuse their existing addresses.
- [ ] P0: Verify two robots concurrently on the intended network. Establish
  DDS/interface isolation under each vendor's driver contract and demonstrate
  that telemetry and commands belong to the selected robot.
- [ ] P1: Add a target inventory and batch result collection around the existing
  installer. Record requested/actual release, success, failure and skipped
  targets; support retrying failed targets without rebuilding on every robot.
- [ ] P1: Record staged rollout and per-unit rollback outcomes. Start with one
  target and expand only after its checks pass; retain manual intervention
  information when the existing rollback cannot finish.
- [ ] P0: Complete the current-release field workflow on Go2/NX: new mapping,
  durable save, prune, saved-ray OctoMap build, restart/reload, localization,
  supervised navigation and terminal stop. Repeat qualification on each other
  claimed robot/platform rather than copying Go2 evidence.

Existing offline production-pipeline checks and field stationary checks are
documented in [navigation preflight](operations/navigation-preflight-20260927.md),
[Go2 deployment](operations/go2-deploy-20260929.md) and
[the navigation incident](operations/go2-navigation-incident-20260929.md).
They do not close the full field workflow: the recorded incident start still
failed global planning and a separate local collision failure remained under
investigation. The October UI fixture checks add frontend evidence only.

## Map-bound places

The [memory guide](../src/memory/README.md) describes two current stores:
`TaggedLocationStore` for `/locations` and the mapd-backed `PlaceCatalog` for
`/places`. Basic locations still depend on an optional Host Module absent from
standard `map/nav`.

Consolidate map-bound persistence under mapd while retaining Python name/alias
interpretation. Acceptance must cover Web create/list, semantic resolution,
and checked navigation using the same identity, with semantic planning off for
basic location operations. Cover same-name places on two maps, restart/reload,
map changes, and I/O failures. Preserve stable IDs, migrate existing records
before removing their owner, and keep unbound/stale records non-executable.
Consolidate repeated map queries and adapters before adding caches or stores.

## Semantic navigation integration

Semantic planning is selected by `inspection`, not standard `nav`; `tracking`
excludes `SemanticPlannerModule`. Existing local task/recovery/grounding tests
do not establish physical target search or verification.

| Remaining work | Owning reference |
| --- | --- |
| Recorded-image/model acceptance, visibility-aware viewpoints, frontier input, native/field acceptance | [Navigation review](../research/semantic/navigation_review.md) |
| Three-point inspection, native recovery, observation viewpoints, terminal motion evidence | [Inspection plan](../research/semantic/inspection_motion_plan.md) |
| Detector/ReID assembly, time-aligned target coordinates, shared observations, offline speech | [Edge integration](../research/semantic/edge_follow_patrol_integration.md) |

Keep these optional capabilities within existing camera, lifecycle, and motion
owners; they are not prerequisites for the first shared delivery.

## Terrain research threshold

Do not add PCA ground segmentation merely because another project uses it.

Only clean-room implement the necessary portion if representative real MID-360
data shows that the current terrain core repeatedly misclassifies slopes,
stairs, or mixed cells and the failure changes motion safety.

The acceptance set must compare the current terrain owner and the candidate on
the same labelled data, including thin obstacles, reset behavior, CPU, memory,
and latency on each claimed target platform. Simulation alone cannot trigger adoption.

## Release and license gates

FAST_LIO, ikd-Tree, and IKFoM provenance and license obligations require an
explicit release decision. Replacing one container does not establish a
closed-source distribution boundary.

Before commercial distribution, choose one complete path:

- authorization covering the relevant copyright chain;
- a reviewed GPL-compliant distribution boundary; or
- a clean-room replacement of the affected SLAM core.

This is an engineering release gate, not legal advice.

## Non-goals

- Do not make ROS 2 the Product API.
- Do not expose planner backend internals to Gateway or Web.
- Do not add a second Product lifecycle, map hot path, field planner, or command
  writer.
- Do not duplicate algorithms under root `real/` and `sim/` trees.
- Do not add a custom transport framework before the typed schema boundary is
  stable.

## Claim discipline

Unit tests do not prove a Product. WSL does not prove Windows-native behavior.
Simulation does not prove physical motion safety. A roadmap item closes only when
its named evidence gate passes and the owning contract is updated.
