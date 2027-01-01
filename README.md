# LingTu

<p align="center">
  <img src="docs/assets/lingtu-logo-v3.png" alt="LingTu" width="180">
</p>

<p align="center">
  <strong>ROS-free pure-Rust 3D navigation for quadruped robots.</strong>
</p>

<p align="center">
  <a href="https://github.com/Kitjesen/MapPilot/actions/workflows/test-python.yml"><img src="https://github.com/Kitjesen/MapPilot/actions/workflows/test-python.yml/badge.svg?branch=main" alt="Python Tests and Lint"></a>
  <a href="https://github.com/Kitjesen/MapPilot/actions/workflows/nav-core-tests.yml"><img src="https://github.com/Kitjesen/MapPilot/actions/workflows/nav-core-tests.yml/badge.svg?branch=main" alt="Navigation Native Tests"></a>
  <a href="https://github.com/Kitjesen/MapPilot/actions/workflows/frontend-tests.yml"><img src="https://github.com/Kitjesen/MapPilot/actions/workflows/frontend-tests.yml/badge.svg?branch=main" alt="Frontend Tests"></a>
  <img src="https://img.shields.io/badge/field%20core-ROS--free-00A67E" alt="ROS-free field core">
  <img src="https://img.shields.io/badge/transport-Zenoh%201.x%20%2B%20SHM-18232B" alt="Zenoh 1.x + SHM">
</p>

<p align="center">
  <a href="#key-capabilities">Capabilities</a> ·
  <a href="#mapping-and-navigation-interface">Demo</a> ·
  <a href="#global-planning-results">Planning</a> ·
  <a href="#verification-status">Verification</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#architecture">Architecture</a> ·
  <a href="docs/roadmap.md#current-delivery-cycle">Roadmap</a>
</p>

LingTu runs LiDAR, SLAM, map services, terrain traversability, 3D planning,
motion control, recording, media streaming, gateway, and robot drivers as
**native Rust services (`src/kernels/`) over pure-Rust Zenoh 1.x + SHM
(`lingtu_zenoh_bus`, OMG XCDR1), without a ROS runtime**. Python provides the
Host orchestration layer, task reasoning, and external REST/MCP APIs; LingTu's
Web console handles 3D maps, glass barriers, goals, and live telemetry. ROS
adapters are retained for explicit compatibility and replay only.

The core product workflow is **mapping → save/audit/reload → localization →
autonomous 3D navigation → safe stop**, with hardware-priority takeover and
online zero-restart mode switching (`teleop`, `teleop_avoid`, `map`, `nav`,
`explore`) over a single resident startup stack (`lingtu up` on port `5050`,
profiles `standard` / `camera` / `semantic`). Multi-point waypoints,
`tracking`, and `inspection` execute as tasks inside `nav` on the same native
navigation core (`navd`).

Field qualification is in progress. [Product scope](docs/product.md),
[Testing](docs/testing.md), and the
[current roadmap](docs/roadmap.md#current-delivery-cycle) strictly separate
local/simulation verification from physical robot qualification.

## Key capabilities

- **4-Stage Map Pipeline** ([Map pipeline](docs/map-pipeline.md)):
  - *Capture*: `slamd` online `1°` spherical M-detector dynamic filtering + `mapd` live voxel ghost clearing; indoor/outdoor (`scene_type`) capture bundling `calibration.json`, lossless 16-bit TUM `depth/*.png` keyframes, and outdoor GNSS (`gnss.csv`, RFC 7946 `trajectory.geojson`, `georef.json` + PGO).
  - *Save & Self-Audit*: `SaveMap` commits PGO-aligned maps, runs pure-Rust automatic audit (`map_audit.json`, isolated floating-ghost cleanup with safe rollback), and prebuilds offline `.nav/` multi-level surface caches.
  - *Isolated Offline Repair*: Abnormal maps or depth-fusion / glass-labeling jobs hand off cleanly to [`pcd-map-surgeon`](https://github.com/Kitjesen/pcd-map-surgeon) without bloating online navigation code.
- **Modular 5-Layer 3D Navigation (`src/kernels/nav/`)** ([Navigation stack](src/kernels/nav/README.md)):
  - *Global*: `mls_core` builds multi-level 3D surface graphs (floors, ramps, switchback stairs) with online ALT/A* routing, metric wall-clearance gating, and no-go / temporary-block overlays.
  - *Local & Control*: `nav_geom` + `nav_local` + `nav_ctrl` run 3D `ScanGrid` + lazy Z-band `LocalEsdf3d` + `MotionLayer` + `Mppi3dController` with 2D XY scanline / Z-bitmask OBB pre-filtering (`2.3–3.7 ms` per step in `--release`), real Mid-360 grazing-floor support continuity, orthogonal cross-traffic yield, switchback landing escape recovery, and online `flat ↔ stairs` gait switching.
- **Semantic Glass Barriers & Depth Supplement**:
  - `glass.json` semantic layer with camera/depth/specular confirmation, openable door state tracking, and `wall ↔ door` switching in the 3D Web console, alongside optional near-field 16-bit depth supplementation.
- **Native Gateway & Low-Latency Video**:
  - Pure-Rust `lingtu_gateway` and `lingtu_whep` (`str0m` + Zenoh, zero GStreamer), plus lossless `gray16le / ffv1` depth recording and MCAP export (`lingtu_recorder`).

## Mapping and navigation interface

**903 room and corridor · field point cloud**

![903 room and corridor: 3,836,924 saved field points in the offline map viewer](docs/assets/demo/903-cloud.png)

3,836,924 saved XYZ points, captured with the native mapping pipeline.
The viewer clips display height to reveal the room and corridor structure.

**LingTu navigation console · goal and route preview**

![LingTu navigation console with a selected 3D goal, route preview and start control](docs/assets/demo/navigation.png)

Select a 3D goal, inspect its route, toggle `glass.json` barriers, then start
navigation. This historical screenshot shows LingTu's Web components with a
mock Gateway and synthetic test cloud.

| Recorded UI & field-map check | Input | Result |
| --- | --- | --- |
| Field map save · Sep 30 | 903 native capture | 3,836,924 saved points from 605 patch/pose records |
| Product map viewer · Oct 15 | Real 903 PCD through local Gateway routes; test MapClient | 8/8 browser cases; 500,000 display samples; no write requests |
| Navigation UI · Oct 9 | Web components with mock Gateway | 4/4 interaction cases; preview/cancel sends no motion goal; Start sends one |

[Screenshots and test records](docs/assets/demo/README.md)

## Global planning results

![Global planning pipeline: source PCD to 3D occupancy map, native search and path diagnostics](docs/assets/planning/pipeline.svg)

Point clouds are compiled into a 3D multi-level surface graph (`mls_core`,
supporting offline `.nav/` cache prebuild at `SaveMap` time). Start/goal
coordinates and robot geometry feed native 3D ALT/A* search with body
clearance, support, step, slope, and edge-sweep verification.

Offline routes generated on the pinned upstream Building and Plaza sample point
clouds (published gallery figures recorded 2026-10-16; all 7 official real-PCD
regression cases including occupied/unsupported negative goal rejections pass
on current `main`). Green: planned route; blue: start; magenta: goal. Click
any figure for the vector PDF.

| 3D point cloud and route | X–Z elevation |
| --- | --- |
| [![Building cross-building route in 3D](docs/assets/planning/building-cross-3d.png)](docs/assets/planning/building-cross-3d.pdf)<br>**Building · cross-building** | [![Building cross-building route projected onto X–Z](docs/assets/planning/building-cross-xz.png)](docs/assets/planning/building-cross-xz.pdf)<br>89.78 m route · Z: 0.5–13.9 m |
| [![Building ascent route in 3D](docs/assets/planning/building-stairs-3d.png)](docs/assets/planning/building-stairs-3d.pdf)<br>**Building · ascent** | [![Building ascent route projected onto X–Z](docs/assets/planning/building-stairs-xz.png)](docs/assets/planning/building-stairs-xz.pdf)<br>38.37 m route · Z: 0.5–13.9 m |
| [![Plaza crossing route in 3D](docs/assets/planning/plaza-3d.png)](docs/assets/planning/plaza-3d.pdf)<br>**Plaza · crossing** | [![Plaza crossing route projected onto X–Z](docs/assets/planning/plaza-xz.png)](docs/assets/planning/plaza-xz.pdf)<br>20.36 m route · Z: 0.4–0.6 m |

## Verification status

Evidence levels follow [Testing](docs/testing.md#evidence-levels). Passing
local or MuJoCo tests does not substitute for Linux/Jetson ARM64 or physical
robot qualification.

| Layer | Scope | Latest verified status (`main`) |
| --- | --- | --- |
| **Native Rust unit tests** (`--release`) | `lingtu_mls_core`, `lingtu_nav_geom`, `lingtu_nav_local`, `lingtu_nav_ctrl`, `lingtu_nav_rt` | Pass (`176` + geom + `119` + `146` + `165` tests, 0 failures) |
| **Official real-PCD planner benchmark** | 7 pinned cases on `building2_9.pcd` & `plaza3_10.pcd` (incl. negative goals) | Pass (`7/7`, `ok=true`) |
| **Multi-process native + MuJoCo RL acceptance** (Windows `--release`, ray-cast Mid-360) | `navigation.json` (7-process LTLIO + `mapd` + traversability + `navd` + `driver_bridge` + RL), `stairs_pcd.json`, `nav_3d_course.json`, `local_scan_pedestrian.json` | Pass (`4/4`, `entity_contacts=0`, 3-core isolated 100 Hz `deadline_miss_ratio=0.39%`) |
| **Python runtime & sim contracts** | `tests/sim/test_mujoco_native_navigation_acceptance.py` (`271`), `test_mujoco_runtime.py`, `test_native_dds_publisher_lifecycle.py` | Pass (0 failures) |
| **Linux / Jetson ARM64 & physical robots** | On-board release build, end-to-end factory inspection, supervised field motion | Pending qualification (tracked in [Roadmap](docs/roadmap.md#current-delivery-cycle)) |

## Quick start

Follow the [installation and first-run guide](docs/getting-started.md) for full
Python, Rust, Web, and MuJoCo setup.

```bash
# 1. Install locked Python environment and inspect the lifecycle CLI (no hardware side effects)
uv sync --locked --extra dev
uv run --locked python -m lingtu.control --help

# 2. Dry-run startup plan for simulation (profile: standard, default mode: teleop_avoid)
uv run --locked python -m lingtu.control up \
  --robot doso/thunder_v4 --env sim --backend mujoco --profile standard --dry-run --json

# 3. Online runtime lifecycle (once resident stack is up on port 5050)
lingtu status
lingtu mode map          # teleop | teleop_avoid | map | nav | explore
lingtu down

# 4. Run core native Rust navigation tests
cargo test --release -p lingtu_mls_core -p lingtu_nav_geom -p lingtu_nav_local -p lingtu_nav_ctrl -p lingtu_nav_rt --lib
```

| Task | Guide |
| --- | --- |
| Map, save/reload, navigate, take over or stop | [Operations](docs/operations.md) |
| Four-stage map acquisition, save audit, repair & fusion | [Map pipeline](docs/map-pipeline.md) |
| Native 5-layer 3D navigation crate architecture | [Navigation stack](src/kernels/nav/README.md) |
| Integrate REST / MCP / SDK clients or develop modules | [API](docs/api.md) · [Development](docs/development.md) |
| Run MuJoCo simulation and interpret evidence levels | [Simulation](docs/simulation.md) · [Testing](docs/testing.md) |
| Review current delivery queue and remaining field gates | [Roadmap](docs/roadmap.md#current-delivery-cycle) |

[All documentation](docs/README.md) · [System declarations](config/system/README.md) ·
[Source layout](src/README.md) · [Robots](config/robots/README.md) ·
[Build](scripts/build/README.md) · [Deploy](scripts/deploy/README.md)

## Architecture

```text
LiDAR / IMU / Depth (+ GNSS) ──► slamd (LTLIO + 1° M-detector) ──► mapd (live voxels + SaveMap/audit)
                                             │                                    │
                                             ▼                                    ▼
Operator goal / Mode API ──► navd (mls_core global + ScanGrid / ESDF / MotionLayer / Mppi3dController)
                                             │
                                             ▼
                             Final 3D pitched safety + arbitration ──► lingtu_driver ──► Robot / MuJoCo
```

Pure-Rust workspace crates under `src/kernels/` own the real-time field hot
paths:

| Domain | Crates / binaries (`src/kernels/`) |
| --- | --- |
| **Transport** | `transport/zenoh_bus` (`lingtu_zenoh_bus`: typed Zenoh 1.x + SHM + OMG XCDR1) |
| **SLAM & Maps** | `slam/{lidar_frontend,map_opt_core,slam_rt}` (`slamd`), `maps/{map_core,map_dufo,map_io,map_occ,maps_rt}` (`mapd`, `lingtu-mapctl`) |
| **3D Navigation** | `nav/{mls_core,nav_geom,nav_local,nav_ctrl,nav_core,nav_rt,nav_client,inspection_core}` (`navd`, `octoplanner3d_headless`, `lingtu_traversability_dds`, `lingtu_nav_control`) |
| **Explore & Record** | `explore/explore_core` (`lingtu_explore_dds`), `recording/{recording_core,recording_cli}` (`lingtu_recorder`) |
| **Drivers, Media & Gateway** | `drivers/{livox_lidar,gnss,motion_core}`, `media/{camera_rt,whep_server}` (`lingtu_whep`), `gateway/{gateway_rt,pointcloud_codec}` (`lingtu_gateway`) |

Python (`src/lingtu/`, `src/gateway/`, `src/decision/`, `src/runtime/`) owns
`ProductControl`, `RuntimeModeController`, Host module graphs, Agent/MCP skills,
and external APIs. Native navigation owns final motion arbitration. See
[Architecture](docs/architecture.md) and [Runtime](docs/runtime.md).

The public environments are `real` and `sim`; `RobotConfig` selects static
hardware, devices, and calibration. The [robot catalog](config/robots/README.md)
contains `doso/thunder_v4` (`real` & `sim`), `unitree/go2` (`real`), and
`paxini/tora_double_one_x` (URDF & navigation envelope). Field releases target
native Linux binaries over Zenoh/SHM (`CycloneDDS` / `libddsc` is linked only
inside `lingtu_driver --features go2` for Unitree's external `unitree_sdk2`).

## References

| Project | Role |
| --- | --- |
| FAST-LIO2 | Reference for the LingTu LTLIO frontend; original notices are retained. |
| Zenoh 1.x | Pure-Rust native cross-process transport (SHM + OMG XCDR1 via `lingtu_zenoh_bus`). |
| M-detector / Dynablox | Spherical online dynamic filtering in `slamd` and ever-free / open-sky ghost clearing. |
| OctoPlanner3D / OctoMap, DUFOMap | 3D planning benchmarks, occupancy maps, and save-time cleanup. |
| [pcd-map-surgeon](https://github.com/Kitjesen/pcd-map-surgeon) | Isolated stage-3 `.pcd` repair, depth back-projection fusion, and blind quality gate. |
| Livox SDK2 / livox_ros_driver2, CycloneDDS | Sensor integration and Unitree `unitree_sdk2` (`go2`) compatibility. |
| TARE / CMU exploration stack | Exploration reference and compatibility target. |
| str0m | Pure-Rust WebRTC/WHEP server (`lingtu_whep`, zero GStreamer). |
| MobileCLIP / CLIP, YOLO-World / YOLOE, Grounding DINO | Registry-selected semantic perception backends. |
| MuJoCo, ROS 2 Humble | Physics simulation; explicit ROS compatibility and replay paths. |
| [DimOS](https://github.com/dimensionalOS/dimos) | Multi-level surface graph and runtime validation inspiration. |

## Project License

A project-level license has not yet been declared. Vendored and third-party
components retain their own notices and licenses; do not assume a license for
the complete checkout.
