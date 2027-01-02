# LingTu Simulation (`sim/`)

`sim/` contains LingTu's hardware-free simulation platform, worlds, packages,
and MuJoCo acceptance runners. **MuJoCo** is the sole simulation clock and
physics authority (dynamics, contacts, ray-casting, inertial streams, and truth
snapshots); **Unreal Engine 5** (`RobotSimUE`) is an optional visual follower
and render-sensor runtime that never writes transforms back as physics truth.

Detailed architecture, authority matrix, and dated delivery-gate records live
in [`ARCHITECTURE.md`](ARCHITECTURE.md). Claim boundaries live in
[`docs/simulation.md`](../docs/simulation.md) and [`docs/testing.md`](../docs/testing.md).
Thunder V4's default gait controller package is `thunderv4_cts_moe@1.0.0`
(`policy_locomotion_v0_0_14v_m1001.onnx`); see
[`packages/controllers/doso/thunder_v4/README.md`](packages/controllers/doso/thunder_v4/README.md).

## Quick Start

Prerequisites: Git LFS (`git lfs pull` for MuJoCo meshes and ONNX models),
**Python 3.11+** (`mujoco` and `onnxruntime` extras require `>=3.11`), and the
4 native simulation/navigation binaries staged under `build/`:

```bash
# 1. Pull LFS assets and install Python 3.11 simulation environment
git lfs pull
uv sync --locked --python 3.11 --extra dev --extra sim-mujoco

# 2. Stage native Zenoh/MuJoCo + SLAM + mapd + navd binaries (Linux; use *_windows.ps1 on Windows)
bash scripts/build/build_mujoco_native_dds.sh
bash scripts/build/build_slam_core.sh
bash scripts/build/build_mapd.sh
bash scripts/build/build_nav_endpoint.sh

# 3. Preview ProductControl simulation plan (requires staged native binaries above)
uv run --locked python -m lingtu.control up \
  --profile standard --robot doso/thunder_v4 --env sim --backend mujoco --dry-run --json

# 4. Interactive MuJoCo assisted teleop (hold Shift + W/A/S/D/Q/E, Space hold, Esc exit)
uv run --locked python -m lingtu.control up \
  --profile standard --env sim --backend mujoco --robot doso/thunder_v4 --viewer
uv run --locked python -m lingtu.control mode teleop_avoid

# SCAN local-planner MuJoCo component acceptance (truth localization)
PYTHONPATH=src:. uv run --locked python sim/scripts/mujoco/native_navigation_acceptance.py \
  --manifest config/acceptance/mujoco/local_scan.json \
  --mode motion \
  --out-dir artifacts/mujoco_local_scan

# Fast simulation contract tests
uv run --locked python -m pytest tests/sim/test_mujoco_saved_map_quality_gate.py \
  tests/sim/test_continuous_mapping_quality_gate.py \
  tests/sim/test_mujoco_native_navigation_acceptance.py -q
```

Use isolated `--domain-id` in `200–232` when running long continuous mapping
gates (`continuous_mapping_quality_gate.py`); production robots use domain `0`.

## Stable Root Contract

Each subdirectory owns one simulation concern and carries its own `README.md`:

| Path | Owns |
| --- | --- |
| [`packages/`](packages/README.md) | Versioned Robot, Controller, Sensor, SensorRig, World, Scenario, and Payload manifests with package-owned assets. |
| [`sessions/`](sessions/README.md) | Product-selected presets and example `SessionSpec` declarations. |
| [`catalog/`](catalog/README.md) | Package discovery, import/promotion, session composition, and deterministic `SessionBundle` compilation. |
| [`contracts/`](contracts/README.md) | Simulation timebase rules and versioned JSON Schemas. |
| [`runtime/`](runtime/README.md) | Physics (`MuJoCo`), control, sensors, scenario, visual (`RobotSimUE`), recording, replay, qualification, and coordinator. |
| [`adapters/`](adapters/README.md) | Camera SHM and Python-side simulation protocol seams. Pure-Rust Zenoh/DDS MuJoCo bridges live in [`src/kernels/sim/`](../src/kernels/sim/README.md). |
| [`compat/`](compat/README.md) | Legacy in-process Python engine, fallback sensors, and direct-engine showcase worlds. |
| [`diagnostics/`](diagnostics/README.md) | Read-only simulation diagnostics (`python -m sim.diagnostics`). |
| [`evaluation/`](evaluation/README.md) | Offline SLAM/replay evaluation, dataset boundaries, and package qualification records. |
| [`distribution/`](distribution/README.md) | Windows cook, stage, package, smoke, and release policy. |
| [`library/`](library/README.md) | Versioned local industrial visual asset archive (admission is not UE import or collision qualification). |
| [`tools/`](tools/README.md) | Offline asset/world authoring, planning visualization, and sensor stream helpers. |
| [`scripts/`](scripts/README.md) | MuJoCo component and product acceptance runners (`sim/scripts/mujoco/`). |

Optional local visual authoring UI (`SimStudio`) lives in
[`tools/simstudio/`](../tools/simstudio/README.md); simulation regression tests
live in `tests/sim/` (indexed in [`tests/README.md`](../tests/README.md)).

## Runtime & Sensor Modes

- **Generic SessionRuntime (`sim/runtime/coordinator/`)**: Resolves a
  `SessionSpec` via `python -m sim.catalog resolve` into one `SessionBundle` and
  runs MuJoCo physics + optional `RobotSimUE` visual presentation.
- **Native Zenoh/DDS MuJoCo bridges (`src/kernels/sim/sim_adapters/`)**: Feed
  `mujoco_lidar` ray-cast MID-360 clouds, IMU, and truth odometry over the same
  typed Zenoh/XCDR1 bus used in `env=real`. Build with
  `scripts/build/build_mujoco_native_dds.sh` (Linux) or
  `scripts/build/build_mujoco_native_dds_windows.ps1` (Windows).
- **Drive modes**: `policy` (ONNX gait policy + MuJoCo contacts) and `kinematic`
  (direct base velocity for fast route-level software checks; does not prove gait
  stability).
- **Saved-map artifacts**: Navigation consumes `map.pcd` + compiled `.nav/`
  TopoNav3D graph cache (plus `patches/*.pcd`, `poses.txt`, `trajectory.txt`,
  and `occupancy.npz` for inspection/preview). Validate with
  `sim/scripts/mujoco/saved_map_quality_gate.py` and
  `sim/scripts/mujoco/saved_map_relocalization.py`.

## Key Worlds

| Scene | Purpose |
| --- | --- |
| `packages/worlds/open_field/physics/open_field.xml` | Flat baseline validation |
| `packages/worlds/building/physics/building_scene.xml` | Indoor rooms and corridors |
| `compat/engine/worlds/factory_scene.xml` | Direct-engine industrial obstacles |
| `compat/engine/worlds/thunderv4_stair_showcase.xml` | Direct-engine stair showcase |

## Claim Boundaries

- Simulation validates module wiring, typed Zenoh/DDS contracts, map artifact
  shapes, and controlled algorithm behavior.
- Simulation does **not** prove physical MID-360 timing, real IMU noise, gait
  stability on hardware, calibration, or field motion safety.
- Linux/WSL component runs and Windows-native runs are recorded separately; a
  component runner pass is not full ProductControl lifecycle or field acceptance.
