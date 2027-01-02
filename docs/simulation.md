# Simulation

**Status:** Current simulation architecture and usage contract
**Audience:** Simulation, Product, native runtime, and qualification maintainers
**Runs on:** `env=sim` on Windows x64 and Linux/WSL x86_64

Use simulation to exercise the same mapping -> durable save -> localization ->
navigation -> safe stop workflow without field hardware. Simulation evidence
does not prove MID-360 timing, physical calibration, gait stability, or field
motion safety. Windows-native and Linux/WSL results are separate evidence.

Thunder V4's single default controller package is `thunderv4_cts_moe@1.0.0`
(`policy_locomotion_v0_0_14v_m1001.onnx`), which resolves both ordinary terrain
and stair aliases without model switching.
See [Thunder controller selection](../sim/packages/controllers/doso/thunder_v4/README.md)
for the maintained configuration interface and historical baselines (`4998`,
`1119`, `v39 model61128`).

## Prerequisites & environment setup

Pull Git LFS assets (MuJoCo meshes and ONNX policies) and install the locked
**Python 3.11+** environment first (`mujoco` and `onnxruntime` extras require
`python_version >= 3.11`):

```bash
git lfs pull
uv sync --locked --python 3.11 --extra dev --extra sim-recording
```

## Offline semantic task-flow check

Verify the deterministic LLM task-decomposition and SceneGraph grounding chain
without launching MuJoCo:

```bash
uv run --locked python -m sim.evaluation.task_flow --json
```

The fixture grounds `先去会议室，然后找到桌子旁边的箱子` against a `building`
SceneGraph without starting a remote LLM, Product process, or motion.

## Click a navigation goal in MuJoCo

Stage the 4 native simulation/navigation binaries first (`build_mujoco_native_dds`,
`build_slam_core`, `build_mapd`, `build_nav_endpoint` — see [`sim/README.md`](../sim/README.md)),
then start mapping, save the map, and switch online to `nav`:

```bash
uv run --locked python -m lingtu.control up --robot doso/thunder_v4 --env sim --backend mujoco --profile standard --viewer
uv run --locked python -m lingtu.control mode map
uv run --locked python -m lingtu.control status --robot doso/thunder_v4 --env sim --json
uv run --locked python -m lingtu.control mode nav --map MAP_NAME
```

Wait for the selected map, fresh localization, navigation inputs, and control
loop to be ready. Left-click a ground surface in the MuJoCo window. The viewer
submits the map-space goal through the running Gateway; an orange marker or
accepted request does not prove arrival. Missing surfaces, robot-body picks,
stale localization, and mismatched Product sessions are rejected.

Cancel a navigation task through the operator stop action. End the resident
stack through `lingtu.control`, then verify terminal zero in the run evidence:

```bash
uv run --locked python -m lingtu.sdk.cli --host 127.0.0.1 --port 5050 stop
uv run --locked python -m lingtu.control down --robot doso/thunder_v4 --env sim
```

After a failed online mode switch, inspect `status` before retrying;
`RuntimeModeController` falls back safely to stationary `teleop_avoid`. Normal
MuJoCo navigation uses synthetic IMU and LiDAR with native LTLIO. Truth
odometry remains evaluation evidence rather than estimator input. The
interactive point-navigation viewer currently supports Windows; headless runs
remain available on supported simulation hosts.

### Headless MuJoCo acceptance runners

All scenario manifests, flags, and result criteria live in
[`sim/scripts/README.md`](../sim/scripts/README.md). Each run requires a fresh
`--out-dir` and a saved map whose `source_profile` matches the scene:

| Runner / Manifest | Localization | What it verifies |
| --- | --- | --- |
| `native_navigation_acceptance` (`scan_click.json`) | Native LTLIO | Gateway goal submission, arrival, collision checks, terminal stop, cleanup |
| `native_navigation_acceptance` (`scan_sequence.json`) | MuJoCo truth | Navigation chain isolation (`A → B → A` in one session; `goal` Z = 0.45 m, `goal_world` ground Z = 0.0 m) |
| `rgbd_goal_acceptance` (`--case clear \| obstacle`) | MuJoCo truth | Rendered RGB-D depth projection into native navigation (`--prepare-only` skips motion) |
| `rgbd_follow_acceptance` (`--engine trilock`) | MuJoCo truth | Continuous rendered RGB-D person following (requires `--extra perception` for `ultralytics`/`torch`) |

```bash
# Example: truth-odom A->B->A navigation sequence
uv run --locked python -m sim.scripts.mujoco.native_navigation_acceptance \
  --manifest config/acceptance/mujoco/scan_sequence.json \
  --product-map <saved-factory-map-dir> --out-dir build/scan-sequence-new-run --no-viewer

# Example: TriLock RGB-D person-following smoke & full run
uv run --locked python -m sim.scripts.mujoco.rgbd_follow_acceptance --smoke --engine trilock --out-dir build/rgbd-follow-short-new
uv run --locked python -m sim.scripts.mujoco.rgbd_follow_acceptance --engine trilock --out-dir build/rgbd-follow-long-new
```

**Component boundaries:**
- Keep LTLIO click runs (`scan_click.json`) separate from truth-odom component
  gates (`scan_sequence.json`, `rgbd_goal_acceptance`, `rgbd_follow_acceptance`);
  truth fixtures do not qualify SLAM or field localization.
- Full Gateway inspection is not qualified on Windows (`mapd` serves
  `rt/maps/query` over Zenoh `Queryable` on all platforms, while native camera
  recording control remains Linux-only).
- CPU MuJoCo-LiDAR filters self-hits using visual meshes (excluding supported
  sensor housings) and renders headless RGB-D snapshots asynchronously without
  blocking the physics step; simulated returns are approximations, not field
  calibration.

## Canonical chain

```text
Packages -> Catalog / SessionCompiler -> ResolvedSessionBundle
         -> SessionRuntime -> Physics / Control / Visual / Sensor / Scenario
         -> DDS / SHM adapters -> Recording / Replay / Qualification
```

[`sim/ARCHITECTURE.md`](../sim/ARCHITECTURE.md) owns detailed interfaces and
authority. This page keeps only stable operator paths and evidence boundaries.

## Workspace ownership

| Root | Owns |
| --- | --- |
| `sim/packages/` | Versioned robot, controller, sensor, world, and scenario assets |
| `sim/sessions/` | Session specifications and Product presets |
| `sim/catalog/` | Resolution and deterministic compilation |
| `sim/runtime/` | Physics, control, sensors, visual runtime, recording, and qualification |
| `sim/adapters/` | Typed DDS, camera SHM, and explicit compatibility seams |
| `sim/evaluation/` | Offline evaluation data and reports |
| `sim/distribution/` | Windows cook, staging, packaging, and release operations |
| `sim/scripts/mujoco/` | Stable Product and native acceptance entrypoints |

Open each root's README through [`sim/README.md`](../sim/README.md) for its full
catalog. `sim/packages/` is the only Catalog root; compatibility assets are not
silently promoted into it.

## Compilation and identity

ProductControl resolves Product plus `env=sim` once. Its internal execution
snapshot carries the selected Physics, Visual, Sensor, Control, Transport, and
optional Scenario plans. SessionCompiler produces module-specific plans sharing one `session_id`;
`RunAllocation` contains only PIDs, ports, DDS domains, shared-memory names, and
log paths. A reset changes `reset_generation`, invalidating older commands and
samples.

## Authority

One contact-coupled session has one MuJoCo model and data instance. MuJoCo owns
clock, dynamics, contacts, raycasts, body state, IMU, truth odometry, and
MID-360 firing. RobotSimUE follows immutable snapshots and owns presentation,
RGB, depth, and segmentation. UE transforms never become physics truth.

Recorder output is evidence, not simulation truth. A simulation command sink
never forwards to a field hardware driver.

## Adapter rules

DDS and SHM adapters translate typed contracts; they do not advance time,
infer poses, mutate packages, or become configuration owners. MID-360 adapters
preserve `offset_time_ns`, `reflectivity`, `tag`, and `line`. Evidence identifies
the session, allocation, reset generation, and observed stream.

## Worlds and scenarios

A WorldPackage owns static physics and visual facets. A ScenarioPackage owns
dynamic actors, events, stop conditions, and qualification criteria. Both
facets describe one physics scene; visual collision or query results cannot
feed back as navigation or qualification truth.

## Product integration

```text
ProductControl request (Product + env=sim)
  -> internal execution snapshot
  -> direct-child supervision
  -> ResolvedSessionBundle -> readiness / rollback / cleanup
```

Preview resolution without starting processes (requires the 4 native simulation
binaries staged under `build/`, see [`sim/README.md`](../sim/README.md)):

```bash
uv run --locked python -m lingtu.control up \
  --robot doso/thunder_v4 --env sim --backend mujoco --profile standard --dry-run --json
```

A component script does not select or qualify a Product. A WSL result does not
promote Windows-native status, and no simulation result promotes field status.

## Runtime stream and frame contract

```text
sensor source -> endpoint adapter -> native SLAM -> map and terrain
              -> global and local planning -> checked command boundary
```

The canonical frame chain is `map -> odom -> body -> lidar_link`.
`odom -> body` must come from live odometry or an equivalent relayed state.
Runtime inspection endpoints include:

```bash
curl -fsS http://127.0.0.1:5050/api/v1/diagnostics/runtime-contract
curl -fsS http://127.0.0.1:5050/api/v1/runtime/dataflow
curl -fsS http://127.0.0.1:5050/api/v1/navigation/status
```

## Stable component commands

Resolve and run the generic coordinator without starting a Product:

This is a **Physics smoke test with zero actuator output**; it does not load
the selected policy. For policy execution, see the separate
[controlled runner](../sim/runtime/coordinator/controlled_run.py).

Build `lingtu_mujoco_headless` first (see [`sim/runtime/physics/README.md`](../sim/runtime/physics/README.md)),
then resolve and run:

```bash
uv run --locked python -m sim.catalog resolve \
  sim/sessions/examples/thunder_omni_contract/session.yaml \
  --repo-root . --output-dir build/runtime-session
uv run --locked python -m sim.runtime.coordinator build/runtime-session \
  --repo-root . --run-root build/runtime-runs \
  --mujoco-host <path-to-lingtu_mujoco_headless> \
  --steps 5 --reset
```

The stable Product gate requires an exact internal execution snapshot, runner,
and manifest rather than a Product name. Use the maintained target commands in
[`sim/scripts/README.md`](../sim/scripts/README.md); do not reconstruct an
acceptance invocation from an old report.

## Verification

Use [Testing](./testing.md) to select the narrowest gate. A Product report needs
the exact internal execution snapshot and saved-map identities, readiness, terminal task state,
final zero acknowledgement, cleanup, and rollback result. Do not infer these
from process liveness or a component PASS.
