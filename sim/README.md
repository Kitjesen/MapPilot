# LingTu Simulation

Status: current repository contract. Dated capability evidence lives in
[`ARCHITECTURE.md`](ARCHITECTURE.md) and does not prove field behavior unless a
field-run document records the same behavior on a robot.

`sim/` contains LingTu's hardware-free simulation platform and validation
surfaces. **MuJoCo** is the sole simulation clock and physics authority: it owns
dynamics, contacts, ray-casting, body/joint state, inertial streams, and truth
snapshots. **Unreal Engine 5** is the high-fidelity Visual Runtime: it follows
immutable MuJoCo truth snapshots and owns presentation plus render sensors only.
No UE Actor transform is written back as simulation truth.

Thunder V4's current controller is CTS MoE v39 on ordinary terrain and stairs.
The [controller selection guide](packages/controllers/doso/thunder_v4/README.md)
owns the single default, model source and runtime binding contract. Historical
locomotion results retain their original policy identities.

## Brainstem speed tracking

With the `sim-mujoco` and `thunder` extras and a Brainstem checkout prepared
with `dart pub get`, run this diagnostic from the LingTu root.

```sh
python -m sim.scripts.mujoco.brainstem_speed_tracking \
  --brainstem-root ../brainstem --out-dir build/brainstem-tracking
```

The default uses the deployed walking gains and feeds measured MuJoCo lateral
speed back into the policy reference. The loopback Dart simulation service
returns the joint targets and gains that drive MuJoCo. Select `--mode direct`
for the open-loop baseline or `--gains reference` for the training gains.
Use a different output directory for each run.
`tracking.csv` records the desired, sent, policy-observed, and measured body
velocities alongside MuJoCo odometry and contact counts. Repeat
`--segment SECONDS VX VY WZ` for a custom sequence. Durations use 0.1 s
increments, linear velocities use m/s, and yaw rate uses rad/s.

## Sensor selection and viewing

The robot-selection step now includes a sensor-configuration drawer, without a
third wizard step. It presents the selected rig's actual declarations, mount
frames, enable state and sample rate. See
[sensor selection](../docs/design/sensor-selection.md) for authoring boundaries,
original illustrations, verification and the remaining navigation gates.

## Local visual asset library

Current product work: the selected Factory Environment Collection production-line
site is being integrated for inspection. The
[factory README](tools/worlds/factory_environment_collection/README.md) records
loading measurements, completed UI work, source-bay intake and the remaining
physics/navigation/evidence gates. A home background is not a drivable world.

Versioned industrial visual candidates are archived in [`library/`](library/README.md).
The read-only category/search/GLB viewer starts with
`node sim/tools/assets/library_preview/server.cjs 63426` from the repository root.
It reuses the existing asset-review catalog format; library admission is not UE
import, collision, or simulation qualification.

## Full Pipeline

```text
Authoring/Import & Asset Conditioning
  -> Versioned Packages/Catalog
  -> deterministic SessionCompiler/ResolvedSessionBundle
  -> SessionRuntime (Physics/Control/Visual/Sensor/Scenario Modules)
  -> DDS/SHM/Pixel Streaming Adapters
  -> Recorder/Replay/Episode/Qualification
  -> Cook/Distribution/Operations
```

Product integration keeps the core LingTu contract intact: `lingtu.assembly`
resolves Product + fixed `env` once into one immutable RunPlan, and
ProductControl owns staging, readiness, rollback, and current-plan commit. A
simulation RunPlan carries the already-resolved Physics, Visual, Sensor,
Control, Transport, and optional Scenario plans at one staged bundle path. The
plans share the `session_id` declared by `session.yaml`. CLI, systemd, Host, and
SessionRuntime must not resolve the Product or compile the bundle independently.
`RunAllocation` contains only runtime facts.

| Surface | Role | Current status |
| --- | --- | --- |
| MuJoCo 4.0.x (Python 3.11+) / 3.10.0 compatibility line (Python 3.10) | Physics authority and sensor raycast backend | 4.0.1 validated for Python acceptance; legacy 3.10 native/runtime artifacts remain separate |
| G4 — RobotSimUE / UE 5.8.1 Editor | Visual Runtime and render-sensor backend | Pass: live 21-body contract, real RGB/depth frames, and inspected 1920x1080 hero render; Cook/package remains G9 |
| RGB/depth render streams | 640x480@30 camera SHM streams | Same-run Editor evidence active; not Cook/distribution proof |
| Native typed DDS sensors | IMU, truth odom, Mid360 Adapter surfaces | Pass in one coordinated SessionRuntime run; Mid360 emits field-preserving native typed frames |
| ScenarioRuntime | Deterministic evaluator and Coordinator dispatcher contract | Deterministic pedestrian vertical slice passes through MuJoCo kinematic proxy, raycast/readback truth, and UE VisualPlan materialization; behavior timeline authoring, animated crowd assets, vehicles, and scale qualification remain open |
| G7 — ProductControl/RunPlan | Resolved Physics, Visual, Sensor, Control, Transport, and optional Scenario bundle | Pass: `tests/lingtu/assembly/test_simulation.py` passes all 27 tests |
| SimStudio | Optional local developer application in `tools/simstudio/`; not a ProductControl Product | Package Library, guided Robot/World archive intake, Session Composer, Run Monitor, Replay Browser, and FactoryPark 2D editing |
| Catalog/import | Deterministic package query, intake, qualification, and promotion | Content-addressed archive inspection plus guided Robot/World import and promotion APIs pass; package update/remove/quarantine administration, license-policy enforcement, generic asset dependency management, and production URDF/DCC wiring remain open |
| Recorder/replay/episode | Evidence and closure chain | Full truth/command JSONL recording, content hashes, Episode closure, UE-only timestamp replay, bounded SimStudio controls, validated pageable timeline/frame browsing, and content-addressed Camera SHM RGB/depth payload capture/replay pass; typed-DDS sensor payload capture, Studio-triggered visual replay, and formal qualification verdicts remain open |
| Pixel Streaming | Human presentation/input Adapter | Qualification pending |
| Cook/stage/package/DLC/Pak | Distribution and operations chain | Trusted Windows policy, preflight, deterministic dry-run, atomic release design, and tests pass; actual Shipping Cook and packaged smoke remain unproven |

Scene publication deliberately separates mutable authoring state from runtime
content. A `SceneDraft` is revision-controlled and may be edited; publishing
one exact revision creates a new versioned `WorldPackage`, refreshes the live
Studio Catalog without restarting the service, and can be selected immediately
for a new Session. The published MuJoCo collision graph remains authoritative
and geometry-preserving. Its schema-validated world visual projection now lets
RobotSimUE transactionally materialize runtime-mode box and cylinder entities
without duplicating level-baked content; UE collision stays disabled because
MuJoCo owns contact truth.

The first published-world end-to-end proof is
`build/simstudio-e2e/live-runs/robot-yard-safety-live-v2`: 21 accepted Thunder
body bindings, Visual `ACTIVE`, real RGB/depth first frames,
and a 1920x1080 capture containing the FactoryPark level, Thunder, and the
published safety-zone entities. This run intentionally used the
`visual-applied` gate; IMU, Mid360, and truth odometry publishers were not
launched and are not claimed by this artifact.

The first plan-driven mixed-robot visual proof is
`build/simstudio-e2e/thunder-omni-open-field-hf-v1/live-runs-v2/thunder-omni-live-v2`:
one composed MuJoCo scene with ThunderV4 and OmniCart, 25 streamed dynamic
entities, 23 applied UE body bindings, Visual `ACTIVE`, and real 640x480 RGB/depth
first frames for both robot instances. The inspected 1920x1080 first-frame PNG
has SHA-256
`432aa8e6f20a51b0f7b7cd63e4e0168b2c5406de7dd94736f33d68482d86aed7`.
This is a plan-driven multi-robot Editor/runtime proof; OmniCart still uses its
declared primitive visual projection rather than a production PBR asset.

Current Editor same-run evidence is in
`build/live-runs-open-field-hf/thunderv4-openfield-hf-same-session-20260807-d`:
21 applied MuJoCo-to-UE body bindings, Physics/Control/Visual/Sensors all
`ACTIVE`, real RGB/depth SHM frames, typed DDS IMU/truth odom, and 20 Mid360
clouds. The session closes as `STOPPED` with episode status `SUCCEEDED` at
MuJoCo time 1.9 s. Treat this as passing Editor/runtime evidence; Cook and
packaged-distribution proof remain separate gates.

Fresh full-recording evidence is in
`build/motion-replay-qa-20260809-a/runs/thunder-replay-source-v3`: 121
generation-stamped truth frames and accepted commands close as `SUCCEEDED`.
The same recording was then presented by RobotSimUE without launching Physics
at `build/motion-replay-qa-20260809-a/replays/thunder-visual-replay-v1` (121
frames presented, zero dropped, four captured UE frames).

SimStudio exposes committed recordings through run-owned, path-free timeline
and frame read models. The Replay Browser lists VALID/INVALID recordings,
pages at most 200 frame summaries per request, scrubs by frame index, and
invalidates cached details when `recording_id` or `session_id` changes.
It does not launch RobotSimUE replay; the verified UE-only replay above remains
a separate runtime/CLI capability.

The first real Camera SHM payload recording proof is
`build/simstudio-payload-e2e-v4/artifacts/runs/a01908c096c146c3b6861db12c73de34`:
five generation-stamped truth frames contain eight RGB/depth references and
6,144,000 referenced bytes. All eight payloads pass content-addressed SHA-256
validation and deterministic replay with zero dropped samples. The compiled
depth wire contract is `16UC1`, `depth_scale=0.001`, while retaining the
requested metric `32FC1` encoding in SensorPlan provenance. SimStudio's public
frame projection removes the internal blob path.

The second robot control proof is in
`build/omni-cart-control-20260809-b/runs/omni-cart-forward-v1`: the analytic
differential-drive ControllerPackage advances OmniCart 0.755987 m in 2 s through
two named MuJoCo wheel actuators, with Physics and Control both `ACTIVE` and the
Episode closed as `SUCCEEDED`.

Inspected UE presentation evidence is
`build/unreal-open-field-hf/final-hf8/OpenField_HF_1920x1080.png`: 1920x1080,
21 body bindings, 21 visual links, 105 VisualOnly props, zero material compile
errors, and SHA-256 `827fc3bf342ba49e0a16510119485c43e72812949d7874faf94db1666dc1c9fd`.

See [`roadmap.md`](../docs/roadmap.md) for the current roadmap.
See [`ARCHITECTURE.md`](ARCHITECTURE.md) for the detailed architecture,
authority matrix, migration tree, and delivery gates.

Simulation can validate software wiring and algorithm contracts. It does not
prove field readiness by itself. Claims about a physical deployment require
field runtime evidence.

## Stable Root Contract

Each stable root is self-documenting. Open its README for contents, entrypoints,
and the boundary it must not cross.

| Path | Owns |
| --- | --- |
| [`packages/`](packages/README.md) | Versioned Robot, Controller, Sensor, SensorRig, World, Scenario, and Payload manifests with their package-owned assets. |
| [`sessions/`](sessions/README.md) | Product-selected presets, example SessionSpecs, and game-selection declarations. |
| [`catalog/`](catalog/README.md) | Package discovery, import/promotion, Session composition, and deterministic plan compilation. |
| [`contracts/`](contracts/README.md) | Simulation timebase rules and versioned JSON Schemas. |
| [`runtime/`](runtime/README.md) | Physics, control, sensors, scenario, visual, recording, replay, qualification, and process coordination. |
| [`adapters/`](adapters/README.md) | Typed DDS, camera SHM, Gazebo compatibility, and other protocol seams. |
| [`compat/`](compat/README.md) | The legacy in-process Python engine, fallback sensors, direct-engine scenes, and reference assets. |
| [`diagnostics/`](diagnostics/README.md) | Read-only simulation diagnostics and gap reports. |
| [`evaluation/`](evaluation/README.md) | Offline SLAM/replay evaluation, research data, and package qualification records. |
| [`distribution/`](distribution/README.md) | Windows cook, stage, package, smoke, and release policy. |
| [`tools/`](tools/README.md) | Offline asset/world authoring, planning visualization, game-selection helpers, sensor stream simulation, and toolchains. |
| [`scripts/`](scripts/README.md) | Stable MuJoCo Product/native acceptance entrypoints. |
| [`tests/sim/`](../tests/README.md) | Simulation unit, contract, integration, and platform-boundary regression tests. |

`sim/runtime/physics/` plus `sim/runtime/coordinator/` is the canonical generic
MuJoCo Runtime path. `sim/scripts/mujoco/*` retains product acceptance and
legacy/field-architecture simulation gates; it is not a second generic Runtime.
Top-level MuJoCo compatibility wrappers are retired; dated field notes may keep
their historical command text as evidence.

`sim/packages/` is the only catalog root. Package-owned MJCF, meshes, policies,
world XML, generated terrain, and scan-pattern assets stay with their manifests.
Direct-engine showcase assets that are not catalog packages live under
`sim/compat/`; SessionSpecs live under `sim/sessions/`.

## Runtime Paths

### Resolved Session Runtime

The generic runtime path starts from one resolved SessionBundle. Run-specific
PIDs, logs, ports, and shared-memory names remain in `RunAllocation`:

The coordinator command below is a **Physics smoke test with zero actuator
output**. It does not load the selected policy. Policy execution uses the
separate [controlled runner](runtime/coordinator/controlled_run.py).

```powershell
python -m sim.catalog resolve `
  sim/sessions/examples/thunder_omni_contract/session.yaml `
  --repo-root . --output-dir build/runtime-session

python -m sim.runtime.coordinator build/runtime-session `
  --repo-root . `
  --run-root build/runtime-runs `
  --mujoco-host build/mujoco-runtime-win-dsdk/Release/lingtu_mujoco_headless.exe `
  --steps 5 --reset
```

This path composes the world, ThunderV4, and OmniCart into one `mjModel` and
drives `READY -> RUNNING -> PAUSED -> STOPPED`. Its output is
`session.runtime.json`. On Windows, RobotSimUE validates the same SessionBundle
and consumes immutable, generation-stamped body snapshots through the Session
mailbox. Controller policy execution, full native-DDS Product qualification,
Cooked delivery, and packaged smoke remain separate gates.

Formal Windows live launcher:

```powershell
python -m sim.runtime.coordinator.live_visual `
  build/session-bundles/thunderv4-unreal `
  --unreal-editor "D:\Program Files\Epic Games\UE_5.8\Engine\Binaries\Win64\UnrealEditor.exe" `
  --mujoco-host build/mujoco-runtime-physics-win/Release/lingtu_mujoco_headless.exe `
  --run-root build/live-runs `
  --run-id thunderv4-ue-live-proof-YYYYMMDD `
  --gate visual-applied
```

### MuJoCo simulation evidence

```bash
python sim/scripts/mujoco/native_dds_sensors.py --lidar-backend mujoco_lidar
```

This standalone sensor runner feeds MuJoCo MID-360/IMU records through the
native DDS sensor boundary. It is an input diagnostic, not a complete
ProductControl acceptance. It is separate from the generic SessionRuntime
Mid360 pipeline and does not close the G5 same-coordinated-run DDS gate.
The only Product backend selector is `mujoco`; `mujoco_native` and
`mujoco_host` are retired.

For the current SCAN local-planner component:

```bash
PYTHONPATH=src:. python sim/scripts/mujoco/native_navigation_acceptance.py \
  --manifest config/acceptance/mujoco/local_scan.json \
  --mode motion \
  --out-dir artifacts/mujoco_local_scan
```

This manifest isolates navigation using truth localization. It exercises
SCAN, path following, and the simulated driver; it does not qualify LTLIO,
the full Product lifecycle, or a field robot. `local_cmu.json` is the separate
CMU component comparison.

For the existing 59.94 m native navigation scenario:

```bash
PYTHONPATH=src:. python sim/scripts/mujoco/native_navigation_acceptance.py \
  --manifest config/acceptance/mujoco/industrial_park_60m.json \
  --mode motion \
  --record-video \
  --out-dir artifacts/mujoco_native_nav_60m
```

`industrial_park_60m.json` explicitly selects CMU. It requires native LTLIO
localization, physical rolling LiDAR, goal arrival, and at least 50 m of path
length, net XY displacement, and goal-distance reduction. Its result must not
be described as SCAN qualification. A direct runner result is component
evidence; Product acceptance additionally requires the exact RunPlan and the
[ProductControl wrapper](#products-in-envsim) below.

The wrapper checks the manifest against the RunPlan, including the selected
local planner. `scan_goal.json` is a native test fixture without a
`product_contract` and cannot be passed to `product_acceptance.py`.

#### Navigation with a Brainstem profile from the robot

Use a prepared Brainstem source checkout with its Dart packages and Python
gRPC stubs. Copy the active profile JSON and its ONNX file into the test assets,
keeping the profile's relative `modelPath` valid. For the Sunrise profile pair,
select **W5 model89999** for flat routes and **CTS v39 model61128** for stairs.
Run one profile per manifest.

In a copy of the native DDS navigation manifest, set
`paths.sensor_runner` to `sim/scripts/mujoco/brainstem_navigation_sensors.py`
and select policy drive. Keep the packaged CTS path in `paths.policy` for
MuJoCo engine initialization. During this run, Brainstem loads the selected
profile's ONNX and supplies the actual joint targets and gains.

```bash
export LINGTU_MUJOCO_BRAINSTEM_ROOT=/path/to/brainstem
export LINGTU_MUJOCO_BRAINSTEM_PROFILE=/path/to/test-assets/profile.json
# Set these if Dart or the ONNX Runtime library needs an explicit path.
export LINGTU_MUJOCO_BRAINSTEM_DART=/path/to/dart
export LINGTU_MUJOCO_BRAINSTEM_ONNXRUNTIME=/path/to/libonnxruntime.so
PYTHONPATH=src:. python sim/scripts/mujoco/native_navigation_acceptance.py \
  --manifest /path/to/profile-navigation.json --mode motion \
  --out-dir artifacts/brainstem_navigation
```

The runner applies the Brainstem profile's sixteen initial joint angles at the
manifest spawn, completes Brainstem's StandUp in MuJoCo, and then forwards
checked native DDS velocity commands to the loopback Brainstem service.
`brainstem-run.json` records the selected model and stance.
`brainstem-commands.jsonl` records each control tick's native command,
WalkChecked dispatch, policy command, joint targets, and gains. The default
sensor runner continues to use the packaged CTS controller for policy drive.

The command below is a Linux/WSL component-diagnostic compatibility path. If it
is used from a Windows shell, keep high-rate native status/log files on WSL
ext4:

```powershell
$env:PYTHONPATH = "src;."
python sim/scripts/mujoco/native_navigation_acceptance.py `
  --manifest config/acceptance/mujoco/industrial_park_60m.json `
  --mode motion `
  --out-dir '\\wsl.localhost\Ubuntu\tmp\lingtu_native_nav_60m'
```

Those children are Linux/CycloneDDS binaries. Running them from PowerShell is
Linux evidence and must never be labeled Windows-native Product evidence.
Windows-native parity for all Products is the active P0 target and requires a
RunPlan whose selected native artifacts are PE/DLL-only, including a verified
LTLIO `slamd.exe`; declared Python feeder/Host processes remain
interpreter-owned. The Windows `/mnt/<drive>` mount is a 9p path and is too slow
for high-rate status snapshots, so this compatibility path should use a
`\\wsl.localhost\<distro>\...` output directory. The runner performs a bounded
WSL preflight and reports `wsl_runtime_unavailable` before starting workers; it
never turns a missing native runtime into a passing result.

For interactive assisted teleoperation with local obstacle avoidance:

```powershell
$env:PYTHONPATH = "src;."
python -m lingtu.control switch teleop_avoid `
  --env sim `
  --backend mujoco `
  --robot doso/thunder_v4 `
  --local-planner scan `
  --viewer
```

ProductControl owns the process graph and opens the MuJoCo viewer. Focus the
viewer, hold `Shift` as the deadman, and use `W/S` for forward/reverse, `A/D`
for lateral intent, `Q/E` for yaw, `M` for manual escape, `Space` to command
zero, and `Esc` to exit. This Product defaults to native LTLIO using
simulated LiDAR and IMU; Mapd supplies the local collision map. An explicitly
selected truth-localization diagnostic bypasses that estimator and only
validates the downstream navigation chain. The native endpoint owns
LocalPlanner, Follower, final motion arbitration, and `/nav/cmd_vel`. The
Thunder policy and MuJoCo driver do not validate Go2 SDK2 execution.

`sim/packages/controllers/doso/thunder_v4/locomotion/keyboard.py` is an explicit
legacy comparison tool. It requires `--policy-path` to select a retained
4998/1119 model, for example:

```powershell
python sim/packages/controllers/doso/thunder_v4/locomotion/keyboard.py `
  --policy-path sim/packages/controllers/doso/thunder_v4/locomotion/policy/policy_4998.onnx `
  --keyboard
```

It bypasses LingTu planning and does not select the current CTS default or
prove local avoidance.

Use [`docs/simulation.md`](../docs/simulation.md)
for the exact claim boundary. The current native-DDS navigation component gate
measures the simulated map/plan/local-follow/final-DDS-command/control loop; it
does not prove the ProductControl transaction, field fault handling, or
physical locomotion.

### Products In `env=sim`

ProductControl resolves a Product inside `env=sim`; the backend is internal
environment implementation configuration, not a Product or Endpoint:

```bash
python -m lingtu.control switch teleop_avoid --robot doso/thunder_v4 --env sim --dry-run --json
python -m sim.scripts.mujoco.product_acceptance \
  --run-plan <published-teleop-avoid-run-plan.json> \
  --runner sim/scripts/mujoco/teleop_avoid_native_acceptance.py \
  --manifest config/acceptance/mujoco/teleop_avoid.json \
  --state-root <isolated-product-state-dir> --dry-run --json
```

Component scripts remain development tools; they do not select a Product
deployment environment.

The Product acceptance catalog is explicit about claim scope:

| Product | Gate scope | Verified now | Deliberately not claimed |
| --- | --- | --- | --- |
| `teleop` | Component | Typed operator lifecycle, Driver command/ACK, and terminal-zero component contracts | Exact ProductControl switch/current/ledger/readiness/stop/cleanup/rollback |
| `teleop_avoid` | Component | Eight named local-avoidance scenario contracts | Exact Product lifecycle and the complete matrix under that lifecycle |
| `map` | Component | Attached exact-session sensing, RGB-D, SaveMap, and nonempty-PCD contracts | Exact Product switch/stop/rollback and Product promotion |
| `explore` (`live`, `map`) | Component | Route-specific SLAM/exploration/planning contracts | Exact attached Product lifecycle, repeatability, and Product promotion |
| `nav` | Component | Bound 59.94 m scenario, planning/following, and terminal-zero contracts | A current exact Product run, repeated >=50 m evidence, and rollback |
| `tracking` | Component | Stable simulated person ID, exact target selection, VisualServo map-goal request, and visual stop | Native goal execution, continuous following motion, exact Product lifecycle, and field evidence |
| `inspection` | Component | Attached task/ACK/status/RGB/report/recording contracts | Exact Product switch/stop/rollback, long-duration/fault, and field evidence |

Every currently selected MuJoCo manifest is `component`; the exact Product PASS
count is zero. `component` means the Product is cataloged and its native
subchain is measured without overstating the missing lifecycle. Windows and
Linux/WSL require separate exact Product reports; a WSL run does not promote
Windows.

### Offline Unity Import

Unity is not a simulation runtime backend. The former launcher, ROS 2 relay,
RViz view, runtime contract, and evidence surface have been removed. Existing
Unity semantic exports can be converted offline with
`lingtu-maps-import-unity`; this does not start a simulator or prove Product
runtime behavior.

## LiDAR And IMU

The product-style simulation backend is `mujoco_lidar`. It produces MuJoCo
ray-cast XYZI hit points for mapping, costmaps, obstacle checks, and SLAM-style
validation. MuJoCo remains the authority for LiDAR raycasts, IMU primitives,
and truth odometry; render cameras belong to RobotSimUE.

Current status:

| Stream | Status | Claim boundary |
| --- | --- | --- |
| RGB/depth | Same-run Editor evidence active at 640x480@30 through camera SHM with basis `real_rendered_frame_to_camera_shm`. | Not Cook/distribution proof. |
| IMU | Native typed DDS stream is `ACTIVE` in the canonical coordinated run. | Editor/runtime same-session proof; not physical IMU evidence. |
| Truth odometry | Native typed DDS stream is `ACTIVE`; truth odom remains validation data and is not estimator input by default. | Editor/runtime same-session proof; not an estimated odometry claim. |
| Mid360 | Pattern cursor -> MuJoCo raycast -> typed `Mid360FrameSample` -> native publisher produced 20 clouds while preserving `offset_time_ns`, `reflectivity`, `tag`, and `line`. | Same coordinated-run G5 proof; not physical LiDAR evidence. |

Key rules:

- Use `mujoco_lidar` for product-style simulated LiDAR.
- `ray_caster_lidar` is a fallback/compatibility backend.
- Simulated LiDAR scan timing, IMU sampling, and publish time must come from a
  single simulated hardware clock model for LTLIO-style validation.
- Ground-truth or odometry-prior shortcuts are diagnostics only and must not be
  presented as production localization.

Relevant scripts:

```bash
python sim/scripts/mujoco/native_dds_sensors.py --lidar-backend mujoco_lidar
python sim/scripts/mujoco/native_navigation_acceptance.py --mode motion
python sim/scripts/mujoco/record_thunderv4_mid360_policy.py
```

## Map Validation

Saved-map gates must distinguish raw scans, live map products, saved maps, and
filtered navigation slices.

Important artifacts:

| Artifact | Meaning |
| --- | --- |
| `map.pcd` | saved point cloud used by navigation |
| `patches/*.pcd` | keyframe or scan patches |
| `poses.txt` | patch poses |
| `trajectory.txt` | per-keyframe odometry path written by native save-map |
| `occupancy.npz` | 2D occupancy/cost artifact |
| `octomap.ot` | OctoPlanner3D artifact |

Useful gates:

```bash
PYTHONPATH=src:. python sim/scripts/mujoco/saved_map_quality_gate.py \
  --pcd path/to/map.pcd \
  --json-out artifacts/mujoco_saved_map_quality/report.json

PYTHONPATH=src:. python -m sim.scripts.mujoco.saved_map_relocalization \
  --map-pcd path/to/map.pcd \
  --preflight-only \
  --strict
```

Runtime tracking and motion are validated separately through
`mujoco/native_navigation_acceptance.py`; the removed Python combined
plan/tracking gate is not a Product runtime path.

### Continuous Mapping Quality Gate (3–5 min)

Short endpoint motion gates are necessary but not sufficient for sim radar
mapping acceptance. Use the continuous gate when claiming long-run stability:

```bash
PYTHONPATH=src:. python sim/scripts/mujoco/continuous_mapping_quality_gate.py \
  --world industrial_park \
  --duration 180 \
  --domain-id 231 \
  --drive-profile box_explore \
  --saved-map-dir /path/to/mapd/saved/map \
  --run-dir artifacts/mujoco_continuous_mapping_gate_<timestamp>
```

The gate orchestrates one isolated native DDS session (bridge + SLAM runtime +
periodic status sampling), but it does not save maps. Supply a map directory
already produced through the public SDK/Gateway -> native `mapd save_map` chain.
The directory must contain `map.pcd` and `trajectory.txt` from the matching run;
the trajectory time join rejects unrelated captures. The gate fails unless
bridge, continuity, scale convergence, and saved-map quality all pass.

Sunrise remote runner:

```bash
python -m sim.scripts.mujoco.sunrise_mapping run \
  --host "$LINGTU_SIM_HOST" \
  --duration 180 \
  --domain-id 231
```

Set `LINGTU_SIM_HOST=FIELD_COMPUTE_HOST` before using the remote runner.

Keep isolated `--domain-id` in **`200–232`**. Production robot SLAM uses domain
`0`. See
[the maintained evidence policy](../docs/testing.md)
for the first 180 s verdict matrix and remaining scale-drift blocker.

When a top-down map looks thick, smeared, or duplicated, inspect these in order:

1. LiDAR hit geometry in the sensor frame.
2. LiDAR/IMU timestamps and scan-end timing.
3. LiDAR-to-body extrinsics.
4. SLAM odometry motion versus MuJoCo ground-truth motion.
5. Saved-map patch poses and their `patches/*.pcd` inputs.
6. Height slice filters used for 2D occupancy preview.

## Motion Modes

`MujocoDriverModule` supports two drive modes:

| Mode | Purpose |
| --- | --- |
| `policy` | Uses the ONNX gait policy and MuJoCo contacts |
| `kinematic` | Applies `cmd_vel` directly to the floating base for deterministic headless tests |

Kinematic mode is useful for route-level software validation:

```bash
python sim/scripts/mujoco/native_navigation_acceptance.py --help
```

It does not prove gait stability. For policy motion:

```bash
PYTHONPATH=src:. python sim/scripts/mujoco/native_navigation_acceptance.py --help
```

## Planning And Replay Gates

Replay/deviation gate:

```bash
PYTHONPATH=src:. python -m sim.evaluation.navigation_replay \
  --json-out artifacts/navigation_replay_deviation/report.json
```

Run server aggregate gates with `python -m sim.diagnostics`. Treat
aggregate reports as simulation readiness only unless they reference real
field evidence.

## Scenes

Catalog-owned MuJoCo scenes live with their WorldPackages; direct-engine
showcases live under `sim/compat/engine/worlds/`:

| Scene | Purpose |
| --- | --- |
| `packages/worlds/open_field/physics/open_field.xml` | Flat basic validation |
| `packages/worlds/building/physics/building_scene.xml` | Indoor room/corridor validation |
| `compat/engine/worlds/factory_scene.xml` | Direct-engine industrial obstacle validation |
| `compat/engine/worlds/thunderv4_stair_showcase.xml` | Direct-engine stair showcase |

Dense local industrial scenes are preferred for LiDAR visibility and saved-map
quality checks. Sparse scenes can produce low hit counts and misleading videos.

## Tests

Fast contract tests:

```bash
python -m pytest tests/sim/test_mujoco_saved_map_quality_gate.py -q
python -m pytest tests/sim/test_continuous_mapping_quality_gate.py -q
python -m pytest tests/sim/test_mujoco_native_navigation_acceptance.py -q
```

Broader Product acceptance tests:

```bash
python -m pytest tests/sim/test_mujoco_product_acceptance.py -q
```

The broader suite may require MuJoCo assets, ONNX Runtime, policy checkpoints,
and optional external packages.

## Claim Boundaries

- Simulation can prove Module wiring, map artifact shape, and controlled
  algorithm behavior.
- Simulation cannot prove real MID-360 timing, real IMU noise, Thunder gait
  stability, physical calibration, or field safety.
- Product simulation uses the same native navigation endpoint shape as `real`.
