# Raspberry Pi 5 Deployment

**Status:** Pre-hardware operational runbook (no Raspberry Pi 5 on-device benchmark or field qualification has been run yet)
**Audience:** Field operators and embedded build/release engineers
**Runs on:** Raspberry Pi 5 (4-core ARM64 Cortex-A76, 8 GiB RAM, 64-bit Linux, no CUDA), `env=real`

This page covers building the pure-Rust field binaries for `aarch64`, applying the 4-core/8 GiB environment overrides in [`config/system/envs/rpi5.env`](../../config/system/envs/rpi5.env), and verifying target-board acceptance gates. Daily mapping, navigation, takeover, and stop procedures stay in [Operations](../operations.md); general release packaging lives in [Deployment](../../scripts/deploy/README.md).

## 1. Architecture and Profile Compatibility

| Profile | On Raspberry Pi 5 | Notes |
| --- | --- | --- |
| [`standard`](../../config/system/profiles/standard.yaml) | Pure-Rust runtime, zero CUDA, zero Python Host | Runs `livox_sdk2_stream`, `slamd`, `mapd`, `prune`, `lingtu_traversability_dds`, `navd`, `lingtu_explore_dds`, `lingtu_driver`, and `lingtu_gateway` (`LINGTU_GATEWAY_IMPL=rust`). |
| [`camera`](../../config/system/profiles/camera.yaml) | Capture/preview only; no local GPU/TensorRT | Requires the robot's camera capture SDK. Software video encoding (`x264` via `config/video.env.example`) competes with navigation on 4 cores; keep preview optional and offload heavy vision. |
| [`semantic`](../../config/system/profiles/semantic.yaml) | Requires remote inference services | No CUDA or TensorRT on-board. Offload detection and VLM calls via `--vision-service-url` (`LINGTU_VISION_URL`) and `--vlm-url` (`LINGTU_VLM_URL`, plus `--vlm-model` / `LINGTU_VLM_MODEL` and `LINGTU_VLM_API_KEY`), or point `--agent-upstream` (`LINGTU_AGENT_UPSTREAM_URL`) at a remote semantic sidecar. |

Robot geometry, device interfaces, and sensor extrinsics continue to come from the selected `RobotConfig` under `config/robots/<vendor>/<model>/robot.yaml`. `lingtu_driver` builds in pure Rust for `doso`; targeting Unitree Go2 (`--features go2`) still requires Unitree's ARM64 `unitree_sdk2` / `libddsc` runtime.

## 2. Build (`aarch64-unknown-linux-gnu`)

The workspace `[profile.field]` enables ThinLTO, single-CGU codegen, and symbol stripping.

### Cross-compile from an `x86_64` Linux host

```bash
rustup target add aarch64-unknown-linux-gnu
sudo apt-get install -y gcc-aarch64-linux-gnu
CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc \
  cargo build --profile field --target aarch64-unknown-linux-gnu
```

### Native build on Raspberry Pi 5 (64-bit ARM64 Linux)

```bash
cargo build --profile field --target aarch64-unknown-linux-gnu
```

If ThinLTO linking approaches the 8 GiB RAM ceiling during an on-device build, limit cargo parallelism (for example `-j 2`). Stage the resulting executables from `target/aarch64-unknown-linux-gnu/field/` into `/opt/lingtu/current/bin/` as part of the target release layout (see [Deployment](../../scripts/deploy/README.md)).

## 3. Install `/etc/lingtu/stack.env`

[`config/system/envs/rpi5.env`](../../config/system/envs/rpi5.env) sets verified runtime variables read by the Rust daemons and systemd units:

| Variable | Value | Purpose |
| --- | --- | --- |
| `LINGTU_GATEWAY_IMPL` | `rust` | Selects `lingtu_gateway` in `lt-host.service` (no Python Host). |
| `LINGTU_SLAM_THREADS` | `1` | Caps `slamd` frontend worker pool (`lidar_frontend`). |
| `LINGTU_NAV_THREADS` | `1` | Caps `navd` local-planning worker pool (`nav_local`). |
| `LINGTU_MAP_THREADS` | `1` | Caps `mapd` rolling-occupancy worker pool (`map_occ`). |
| `LINGTU_TOPO_THREADS` | `1` | Caps `toponav` surface-closing fan-out. |
| `LINGTU_GATEWAY_WORKER_THREADS` | `2` | Caps `lingtu_gateway` Tokio multi-thread runtime workers. |
| `LINGTU_ZENOH_SHM_POOL_MB` | `4` | Caps per-process Zenoh POSIX SHM pool size (units keep `LimitMEMLOCK=256M`). |
| `LINGTU_SLAM_ONLINE_DUFO` | `0` | Disables the background online DUFO worker during mapping; save-time `prune` still cleans saved maps. |
| `LINGTU_SLAM_MAX_PATCH_SNAPSHOTS` | `1500` | Caps retained full SLAM keyframe patch clouds (down from `3000` in `config/system/settings/slam.yaml`) via dyadic eviction. `OnlineBackend` voxel-filtered loop-closure frames (`filtered_point_bytes`) still grow linearly with keyframes. |
| `LINGTU_TRAVERSABILITY_TICK_HZ` | `20` | Lowers `lt-terrain.service` loop rate from `50 Hz`. |
| `LINGTU_TRAVERSABILITY_PUBLISH_HZ` | `5` | Lowers `/nav/traversability` publish rate from `10 Hz`. |
| `LINGTU_TRAVERSABILITY_TERRAIN_MAP_HZ` | `2` | Lowers slow terrain-map cadence from `5 Hz`. |

### Fresh board installation

```bash
sudo install -d -m 0755 /etc/lingtu
sudo install -m 0640 -o root -g lingtu \
  /opt/lingtu/current/config/system/envs/rpi5.env /etc/lingtu/stack.env
sudo systemctl daemon-reload
```

If `/etc/lingtu/stack.env` already exists with robot-specific entries (such as `LINGTU_ROBOT` or sensor paths), merge the lines from `rpi5.env` rather than overwriting the file.

### Precedence with `/run/lingtu/session.env`

Installed `lt-*.service` units load `EnvironmentFile=-/etc/lingtu/stack.env` before `EnvironmentFile=-/run/lingtu/session.env`. When launching from a compiled RunPlan (or pre-baked `profile.json`) via `lingtu up --robot <vendor>/<model> --gateway-impl rust` or `scripts/lingtu up --robot <vendor>/<model> --gateway-impl rust`, `session.env` writes both the resolved `RobotConfig` (geometry, device interfaces, sensor extrinsics) and 6–8 core thread defaults (`LINGTU_SLAM_THREADS=3`, `LINGTU_NAV_THREADS=3`, `LINGTU_MAP_THREADS=2`), which shadow earlier `stack.env` values.

- **Never re-source `/etc/lingtu/stack.env` in a systemd drop-in after `session.env`**: if `stack.env` contains robot-specific calibration or `LINGTU_ROBOT` entries, reloading the whole file would silently override the active RunPlan's `RobotConfig` on those units.
- If `/etc/lingtu/stack.env` provides the complete robot environment with matching `LINGTU_ROBOT` and no pre-baked `profile.json`, the native Rust CLI (`lingtu up`) preserves those `stack.env` robot settings without rewriting thread defaults into `session.env`.
- Otherwise (including all `scripts/lingtu` / `python -m lingtu.control` launches and pre-baked or live-compiled RunPlans), place **only** the Raspberry Pi 5 thread caps in a dedicated `/etc/lingtu/rpi5-resources.env` file:

```dotenv
LINGTU_SLAM_THREADS=1
LINGTU_NAV_THREADS=1
LINGTU_MAP_THREADS=1
LINGTU_TOPO_THREADS=1
```

and load that file from a systemd drop-in under `/etc/systemd/system/lt-{slam,nav,maps,terrain}.service.d/99-rpi5.conf`:

```ini
[Service]
EnvironmentFile=-/etc/lingtu/rpi5-resources.env
```

Then run `sudo systemctl daemon-reload`.

- **`LINGTU_GATEWAY_IMPL` and `stack.env` precedence by entrypoint:**
  - **`scripts/lingtu` / `python -m lingtu.control`**: `--gateway-impl` > invoking shell `LINGTU_GATEWAY_IMPL` > `/etc/lingtu/stack.env` > default `rust` (`src/lingtu/real/switch.py` reads `LINGTU_GATEWAY_IMPL` from `/etc/lingtu/stack.env` when unset in CLI/shell and writes the resolved value plus compiled RunPlan environment into `/run/lingtu/session.env`).
  - **Native Rust CLI (`lingtu up`)**: `--gateway-impl` > invoking shell `LINGTU_GATEWAY_IMPL` > default `rust`. It always writes `LINGTU_GATEWAY_IMPL` into `/run/lingtu/session.env` without reading `LINGTU_GATEWAY_IMPL` from `/etc/lingtu/stack.env`, and uses `/etc/lingtu/stack.env` for the full robot environment when `LINGTU_ROBOT` matches and no pre-baked `profile.json` exists.
- The remaining variables in `rpi5.env` (`LINGTU_GATEWAY_WORKER_THREADS`, `LINGTU_ZENOH_SHM_POOL_MB`, `LINGTU_SLAM_ONLINE_DUFO`, `LINGTU_SLAM_MAX_PATCH_SNAPSHOTS`, `LINGTU_TRAVERSABILITY_*`) are not rewritten by `session.env`.

Start the Raspberry Pi 5 stack with `--gateway-impl rust` passed explicitly (either entrypoint):

```bash
lingtu up --profile standard --robot <vendor>/<model> --gateway-impl rust
# or, when using the Python control CLI:
scripts/lingtu up --profile standard --robot <vendor>/<model> --gateway-impl rust
```

For `camera` / `semantic` offload, export remote endpoints (for example `LINGTU_VISION_URL`, `LINGTU_VLM_URL`, `LINGTU_VLM_MODEL`) in `/etc/lingtu/gateway.env` and keep API keys out of Git and documentation. Switch modes and shut down only via `lingtu mode` / `lingtu status` / `lingtu down` (see [Operations](../operations.md)).

## 4. 60-Minute Target-Board Acceptance Gates (Pre-Hardware Estimates)

> **Claim boundary:** The gates below are **pre-hardware design estimates**, not measured Raspberry Pi 5 results. Follow the evidence order in [Testing](../testing.md) — field no-motion first, then supervised field motion — on an actively cooled 8 GiB Raspberry Pi 5 before treating this target as qualified.

Run a sustained 60-minute session exercising `teleop_avoid`, `map` (including save), and `nav`/`explore` on the target board with live LiDAR/IMU traffic (or recorded field replay on an isolated domain for no-motion soak):

| Metric | Target gate | Source / Check |
| --- | --- | --- |
| `navd` control-loop work P95 | `<= 9 ms` (`period_ms * p95_utilization`, 100 Hz / 10 ms period) | `GET /api/v1/navigation/dds_snapshot` -> `nav_endpoint.control_loop_health.{period_ms, p95_utilization}` (note `p95_period_ms` is tick period, not work time; issue `21103` warns above 85% / 8.5 ms) |
| `navd` deadline miss ratio | `<= 5%` | `GET /api/v1/navigation/dds_snapshot` -> `nav_endpoint.control_loop_health.deadline_miss_ratio` (matches issue `21102` threshold `0.05`) |
| `slamd` odometry / scan rate | `10 Hz` sustained | `/tmp/lingtu_slam_status.json`, `diagnostics.field.runtime_evidence` |
| Peak stack RSS | `<= 6 GiB` (on 8 GiB RAM board) | `VmHWM` / `VmRSS` across `lt-*.service` PIDs, `free -m`, and `OnlineBackend` `filtered_point_bytes` (`max_patch_snapshots` caps full archive patches, while filtered loop-closure frames still grow linearly with keyframes; leaves `>= 2 GiB` for kernel/SHM and save-time `prune`) |
| Stop confirmation & thermals | `motion_stop_evidence.state = CONFIRMED`; no throttling (`vcgencmd get_throttled` == `0x0`) | Mode switch / `lingtu down` barrier and `vcgencmd get_throttled` |

Record board revision, OS/kernel version, cooling setup, RobotConfig, release commit, and raw telemetry artifacts alongside any pass/fail result.
