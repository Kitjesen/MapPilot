# LingTu

<p align="center">
  <img src="docs/assets/lingtu-logo-v3.png" alt="LingTu" width="180">
</p>

<p align="center">
  <strong>ROS-free pure-Rust 3D navigation stack with Python orchestration, Web console, and MuJoCo simulation for quadruped robots.</strong>
</p>

<p align="center">
  <a href="https://github.com/Kitjesen/MapPilot/actions/workflows/test-python.yml"><img src="https://github.com/Kitjesen/MapPilot/actions/workflows/test-python.yml/badge.svg?branch=main" alt="Python Tests and Lint"></a>
  <a href="https://github.com/Kitjesen/MapPilot/actions/workflows/nav-core-tests.yml"><img src="https://github.com/Kitjesen/MapPilot/actions/workflows/nav-core-tests.yml/badge.svg?branch=main" alt="Navigation Native Tests"></a>
  <a href="https://github.com/Kitjesen/MapPilot/actions/workflows/frontend-tests.yml"><img src="https://github.com/Kitjesen/MapPilot/actions/workflows/frontend-tests.yml/badge.svg?branch=main" alt="Frontend Tests"></a>
  <img src="https://img.shields.io/badge/field%20core-ROS--free-00A67E" alt="ROS-free field core">
  <img src="https://img.shields.io/badge/transport-Zenoh%201.x%20%2B%20SHM-18232B" alt="Zenoh 1.x + SHM">
</p>

<p align="center">
  <a href="#quick-start">Quick Start</a> ·
  <a href="#repository-map">Repo Map</a> ·
  <a href="#architecture">Architecture</a> ·
  <a href="#key-capabilities">Capabilities</a> ·
  <a href="#operator-console">Console</a> ·
  <a href="#global-planning-results">Planning</a> ·
  <a href="#verification--support-matrix">Verification</a> ·
  <a href="docs/README.md">Docs</a>
</p>

LingTu runs LiDAR, SLAM, map services, 3D traversability, global/local 3D
planning, motion control, person following, recording, WebRTC streaming,
gateway, and robot drivers as **native Rust services (`src/kernels/`) over
pure-Rust Zenoh 1.x + SHM (`lingtu_zenoh_bus`, OMG XCDR1), without a ROS
runtime**. Python owns `ProductControl`, Host module wiring, and Agent/MCP
skills; the React/Three.js Web console (`web/`) owns operator 3D maps, goals,
glass barriers, and live telemetry.

The shared product workflow is **mapping → save/audit/reload → localization →
autonomous 3D navigation → safe stop**, with hardware-priority takeover and
zero-restart online mode switching (`teleop`, `teleop_avoid`, `map`, `nav`,
`explore`) over a single resident stack (`lingtu up` on port `5050`, startup
profiles `standard` / `camera` / `semantic`). Supported robot models in
[`config/robots/`](config/robots/README.md) are `doso/thunder_v4` (`real` &
`sim`), `unitree/go2` (`real`), and `paxini/tora_double_one_x` (URDF &
navigation envelope).

Field qualification is in progress. [Product scope](docs/product.md),
[Testing](docs/testing.md), and the
[current roadmap](docs/roadmap.md#current-delivery-cycle) strictly separate
local/simulation checks from physical robot qualification.

## Quick start

Choose your track (see [Getting started](docs/getting-started.md) for prerequisites; `git lfs pull` is required for MuJoCo meshes/ONNX models, and Python `3.11+` is required for `sim-mujoco`/`onnxruntime`):

### 1. 60-second zero-build verification (works on a fresh clone)

```bash
uv sync --locked --python 3.11 --extra dev
uv run --locked python tools/validate/validate_docs.py
uv run --locked python tools/validate/validate_architecture_boundaries.py
uv run --locked python -m lingtu.control up \
  --robot unitree/go2 --env real --profile standard --dry-run --json
```

For MuJoCo simulation (`--env sim`), pull LFS assets, install `--extra sim-mujoco`, and stage the 4 native build scripts (`build_mujoco_native_dds`, `build_slam_core`, `build_mapd`, `build_nav_endpoint`) before running `--env sim --dry-run` or `--viewer` — see [`sim/README.md`](sim/README.md).

### 2. Real robot lifecycle (resident stack on port `5050`)

```bash
# Uses the Python lifecycle CLI (`scripts/lingtu` or installed `lingtu` entrypoint)
scripts/lingtu up --profile standard --robot unitree/go2 --env real
scripts/lingtu status
scripts/lingtu mode map          # teleop | teleop_avoid | map | nav | explore
scripts/lingtu down
```

### 3. Native Rust workspace (`src/kernels/`)

```bash
# Run core 3D navigation & planning unit tests
cargo test --release -p lingtu_toponav -p lingtu_nav_sensors -p lingtu_nav_geom \
  -p lingtu_nav_local -p lingtu_nav_ctrl -p lingtu_nav_core -p lingtu_nav_mission \
  -p lingtu_inspection_core_rs -p lingtu_nav_rt -p lingtu_traversability_rt -p lingtu_explore_rt

# Run person-following unit tests & 16-scenario stress evaluation
cargo test -p lingtu_follow_core -p lingtu_follow_rt
cargo run --release -p lingtu_follow_core --example follow_eval
```

### 4. Web operator console (`web/`)

```bash
npm --prefix web ci && npm --prefix web run dev
# Connects to localhost:5050 by default; set ROBOT_HOST=<ip>:5050 for a remote robot
```

## Repository map

| Area | Directory | Purpose |
| --- | --- | --- |
| **Core runtime** | [`src/`](src/README.md) | Flat functional-owner layout: Python Host/ProductControl/Gateway/Agent/SDK + pure-Rust kernels |
| **Native Rust** | [`src/kernels/`](src/kernels/README.md) | Root Cargo workspace ([`Cargo.toml`](Cargo.toml)) owning all real-time field hot paths |
| **Configuration** | [`config/`](config/README.md) | Robot calibration (`robots/`), startup `profiles/`, online `modes/`, `products/`, `settings/`, `envs/`, `architecture_layers.yaml` |
| **Simulation** | [`sim/`](sim/README.md) | Hardware-free MuJoCo physics + UE5 visual simulation workspace, asset packages, and acceptance runners |
| **Operator UI** | [`web/`](web/README.md) | React + Three.js operator console (3D maps, routes, glass barriers, WHEP video, inspection) |
| **External SDKs** | [`sdk/`](sdk/README.md) | Python, C++17, Rust, and gRPC (`proto/`) client libraries targeting Gateway |
| **Build & Deploy** | [`scripts/`](scripts/README.md) · [`docker/`](docker/README.md) | Shell/PowerShell build, OTA release packaging, systemd installation, field gates, and Linux build containers |
| **Tools & Tests** | [`tools/`](tools/README.md) · [`tests/`](tests/README.md) | Calibration, static contract validators, inference export, SimStudio, and Python/contract test suites |
| **Docs & Assets** | [`docs/`](docs/README.md) · [`datasets/`](datasets/README.md) · [`paper/`](paper/README.md) · [`artifacts/`](artifacts/README.md) | Maintained handbook, operations/research notes, dataset manifests, archived experiment snapshots, and local output staging |

## Architecture

```text
LiDAR / IMU / Depth (+ GNSS) ──► slamd (LTLIO + 1° M-detector) ──► mapd (live voxels + SaveMap/audit)
                                             │                                    │
                                             ▼                                    ▼
Operator goal / Mode API ──► navd (TopoNav3D global + ScanGrid / ESDF / MotionLayer / Mppi3dController)
                                             │
                                             ▼
                             Final 3D pitched safety + arbitration ──► lingtu_driver ──► Robot / MuJoCo
```

All real-time field services live in pure-Rust crates under [`src/kernels/`](src/kernels/README.md) (machine SSOT: [`Cargo.toml`](Cargo.toml)):

| Domain | Group Index | Key Services / Crates |
| --- | --- | --- |
| **Transport** | [`src/kernels/transport/`](src/kernels/transport/README.md) | `lingtu_zenoh_bus` (Zenoh 1.x + SHM + OMG XCDR1), `lingtu_dds_probe` |
| **SLAM & Maps** | [`slam/`](src/kernels/slam/README.md) · [`maps/`](src/kernels/maps/README.md) | `slamd`, `slamctl`, `mapd`, `lingtu-mapctl`, `prune` (DUFOMap) |
| **3D Navigation & Explore** | [`nav/`](src/kernels/nav/README.md) · [`explore/`](src/kernels/explore/README.md) | `navd` (`toponav`, `nav_sensors`, `nav_geom`, `nav_local`, `nav_ctrl`, `nav_mission`), `lingtu_traversability_dds`, `lingtu_explore_dds`, `lingtu_nav_control`, `lingtu_operator_keyboard` |
| **Perception & Follow** | [`perception/`](src/kernels/perception/README.md) | `lingtu_follow_core` + `lingtu_follow_rt` (TriLock + TensorRT), `surfaced`, `lingtu_vision_core` (PyO3) |
| **Drivers, Media & Record** | [`drivers/`](src/kernels/drivers/README.md) · [`media/`](src/kernels/media/README.md) · [`recording/`](src/kernels/recording/README.md) | `lingtu_driver` (`doso` / `--features go2`), `livox_sdk2_stream`, `lingtu_gnss_dds`, `lingtu_camera_dds`, `lingtu_whep`, `lingtu_recorder` |
| **Gateway, AI, Calib & Sim** | [`gateway/`](src/kernels/gateway/README.md) · [`decision/`](src/kernels/decision/README.md) · [`calibration/`](src/kernels/calibration/README.md) · [`sim/`](src/kernels/sim/README.md) | `lingtu_gateway`, `lingtu_pointcloud_codec`, `lingtu_cloud_ai`, `camera_lidar_optimizer`, `lingtu_sim_adapters` |

Python (`src/lingtu/`, `src/gateway/`, `src/decision/`, `src/runtime/`) owns `ProductControl`, `RuntimeModeController`, Host module graphs, and Agent/MCP skills. Native `navd` owns final motion arbitration; `CycloneDDS` (`libddsc`) is linked only inside `lingtu_driver --features go2` for Unitree's `unitree_sdk2`. See [Architecture](docs/architecture.md) and [Runtime](docs/runtime.md).

## Key capabilities

- **4-Stage Map Pipeline** ([Map pipeline](docs/map-pipeline.md)): Online LTLIO + spherical dynamic filtering (`slamd`), live voxel ghost clearing & PGO save audit (`mapd`), automatic `.nav/` surface-graph prebuild, and isolated offline repair via [`pcd-map-surgeon`](https://github.com/Kitjesen/pcd-map-surgeon).
- **Modular 3D Navigation (`src/kernels/nav/`)** ([Navigation stack](src/kernels/nav/README.md)): Multi-level 3D surface routing (`toponav`) paired with 3D `ScanGrid`, lazy `LocalEsdf3d`, `MotionLayer`, `Mppi3dController`, online `flat ↔ stairs` gait switching, and pitched final safety gates.
- **TriLock Person Following & Glass Barriers** ([TriLock](src/kernels/perception/follow_core/README.md)): Pure-Rust 3D depth projection, ByteTrack+CMC, Tri-Zone DINOv2/VLM identity gating with batched TensorRT, plus `glass.json` semantic barriers and near-field depth supplementation.
- **Pure-Rust Gateway, Video & Recording**: Native `lingtu_gateway`, `lingtu_whep` (`str0m` + Zenoh, zero GStreamer), and lossless depth/MCAP recording (`lingtu_recorder`).

## Operator console

Live captures of the React + Three.js operator console ([`web/`](web/README.md))
rendering a 5.55M-point GrandTour SLAM/PGO `.pcd` (`grandtour_campus`, 424k-point
WebGL LOD) over a local read-only Gateway fixture with simulated navigation
telemetry (UI/WebGL preview, not a live physical robot run).

| 3D navigation console | Map library & 3D editor |
| --- | --- |
| ![LingTu 3D navigation console showing live pose, GrandTour point cloud, and volumetric 3D route ribbon](docs/assets/demo/console-scene.png)<br>**3D scene view** · live pose, volumetric global/local route ribbons, online mode switch & E-Stop | ![LingTu map library and 3D point cloud editor showing 424k-point elevation preview and map tools](docs/assets/demo/console-map.png)<br>**Map library** · 424k-point elevation preview, cleanup/readiness status, crop/clean/no-go/patch & inspection tools |

## Global planning results

![Current 3D navigation and planning pipeline: SaveMap + DUFOMap to 3D surface graph (.nav/), TopoNav3D global routing, and ScanGrid/ESDF/MPPI local execution](docs/assets/planning/pipeline.svg)

The diagram above shows the current production 3D pipeline: `SaveMap` +
`DUFOMap` cleanup precompiles a multi-level 3D surface graph (`.nav/`) for
`TopoNav3D` global routing, executed locally by `ScanGrid`, lazy
`LocalEsdf3d`, `MotionLayer`, and `Mppi3dController` with `glass.json`
barriers. The six figures below remain the frozen **2026-10-16 0.2 m OctoMap
`modeled_surface_free` offline geometry baseline** on pinned upstream PCDs
(body-sweep checks pass on all returned segments; independent voxel-edge slope
diagnostics still report `valid=false` — full methodology, coordinates, and
caveats in [`docs/assets/planning/README.md`](docs/assets/planning/README.md)).
Green: planned route; blue: start; magenta: goal. Click any figure for the
vector PDF.

| 3D point cloud and route | X–Z elevation |
| --- | --- |
| [![Building cross-building route in 3D](docs/assets/planning/building-cross-3d.png)](docs/assets/planning/building-cross-3d.pdf)<br>**Building · cross-building** | [![Building cross-building route projected onto X–Z](docs/assets/planning/building-cross-xz.png)](docs/assets/planning/building-cross-xz.pdf)<br>89.78 m route · Z: 0.5–13.9 m |
| [![Building ascent route in 3D](docs/assets/planning/building-stairs-3d.png)](docs/assets/planning/building-stairs-3d.pdf)<br>**Building · ascent** | [![Building ascent route projected onto X–Z](docs/assets/planning/building-stairs-xz.png)](docs/assets/planning/building-stairs-xz.pdf)<br>38.37 m route · Z: 0.5–13.9 m |
| [![Plaza crossing route in 3D](docs/assets/planning/plaza-3d.png)](docs/assets/planning/plaza-3d.pdf)<br>**Plaza · crossing** | [![Plaza crossing route projected onto X–Z](docs/assets/planning/plaza-xz.png)](docs/assets/planning/plaza-xz.pdf)<br>20.36 m route · Z: 0.4–0.6 m |

## Verification & support matrix

Evidence levels follow [Testing](docs/testing.md#evidence-levels). Local or MuJoCo passes do not substitute for Linux/Jetson ARM64 or physical robot qualification.

| Robot / Surface | Env & OS | Build / Verification Entry | Current Evidence Level |
| --- | --- | --- | --- |
| **Core Rust nav/map/explore & Python/Web CI** | Local Linux/Windows | GitHub Actions badges (`nav-core-tests.yml` covers 19 nav/map/explore crates; `test-python.yml`; `frontend-tests.yml`) & [`tests/README.md`](tests/README.md) | **Local contract** (passing on `main`) |
| **Real-PCD 3D planner regression** | Offline Linux/Windows | [`tools/bench/official_global_planner.py`](tools/bench/README.md#reproduce-official-global-planner) (7 pinned cases on `building2_9.pcd` & `plaza3_10.pcd`) | **Local contract** (passing on `main`) |
| **`doso/thunder_v4` (flat/obstacle/follow)** | `env=sim` (MuJoCo, Windows & Linux/WSL) | [`sim/scripts/README.md`](sim/scripts/README.md) (`local_scan.json`, `scan_sequence.json`, `rgbd_follow_acceptance.py` — truth-odom component gates) | **Native sim component** (separate from LTLIO Product & UE5 Cook gates in [`sim/ARCHITECTURE.md`](sim/ARCHITECTURE.md)) |
| **`doso/thunder_v4` (stairs & full DDS Product)** | `env=sim` (MuJoCo) | [`docs/testing.md#mujoco-stair-regression`](docs/testing.md#mujoco-stair-regression) | **Unqualified / in progress** (tracked in [Roadmap](docs/roadmap.md#current-delivery-cycle)) |
| **`unitree/go2` & `doso/thunder_v4` (hardware)** | `env=real` (Linux ARM64 / Orin NX) | [`docs/operations.md`](docs/operations.md) & [`docs/testing.md#field-no-motion-order`](docs/testing.md#field-no-motion-order) | **Field qualification pending** (tracked in [Roadmap](docs/roadmap.md#current-delivery-cycle)) |
| **`paxini/tora_double_one_x`** | Config/envelope only | [`config/robots/`](config/robots/README.md) | **Config & URDF envelope only** |

## Documentation index

| Task | Guide |
| --- | --- |
| Map, save/reload, navigate, take over, or stop | [Operations](docs/operations.md) · [Map pipeline](docs/map-pipeline.md) |
| Native 3D navigation & workspace crate maps | [Navigation stack](src/kernels/nav/README.md) · [Rust workspace](src/kernels/README.md) |
| System boundaries, API, and development | [Architecture](docs/architecture.md) · [API](docs/api.md) · [Development](docs/development.md) |
| MuJoCo simulation and evidence levels | [Simulation](docs/simulation.md) · [Testing](docs/testing.md) |
| Active delivery queue and field gates | [Roadmap](docs/roadmap.md#current-delivery-cycle) |

[All documentation](docs/README.md) · [System declarations](config/system/README.md) · [Source layout](src/README.md) · [Robots](config/robots/README.md) · [Build](scripts/build/README.md) · [Deploy](scripts/deploy/README.md)

## References

| Project | Role |
| --- | --- |
| FAST-LIO2 | Reference for the LingTu LTLIO frontend; original notices are retained. |
| Zenoh 1.x | Pure-Rust native cross-process transport (SHM + OMG XCDR1 via `lingtu_zenoh_bus`). |
| M-detector / Dynablox | Spherical online dynamic filtering in `slamd` and ever-free / open-sky ghost clearing. |
| TopoNav3D / OctoMap (legacy compat), DUFOMap | 3D planning benchmarks, legacy compatibility occupancy exports, and save-time cleanup. |
| [pcd-map-surgeon](https://github.com/Kitjesen/pcd-map-surgeon) | Isolated stage-3 `.pcd` repair, depth back-projection fusion, and blind quality gate. |
| Livox SDK2 / livox_ros_driver2, CycloneDDS | Sensor integration and Unitree `unitree_sdk2` (`go2`) compatibility. |
| TARE / CMU exploration stack | Exploration reference and compatibility target. |
| str0m | Pure-Rust WebRTC/WHEP server (`lingtu_whep`, zero GStreamer). |
| MobileCLIP / CLIP, YOLO-World / YOLOE, DINOv2 | Registry-selected semantic perception and person-following backends. |
| MuJoCo, ROS 2 Humble | Physics simulation; explicit ROS compatibility and replay paths. |

## Project License

A project-level license has not yet been declared. Vendored and third-party
components retain their own notices and licenses; do not assume a license for
the complete checkout.
