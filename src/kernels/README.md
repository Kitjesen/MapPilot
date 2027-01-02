# Compute Kernels & Native Rust Workspace (`src/kernels/`)

`src/kernels/` houses LingTu's **39-crate** Rust workspace defined in root
[`Cargo.toml`](../../Cargo.toml) (`38` crates in `default-members`; `vision_core`
is excluded from `default-members` because its default `pyo3/extension-module`
feature omits `libpython` at link time).

Python domains (`src/lingtu/`, `src/gateway/`, `src/perception/`, `src/decision/`,
`src/nav/`) own Host wiring, ports, semantic APIs, and fallbacks; pure-Rust
compute kernels and native field daemons live here.

## Domain Map (13 Groups, 39 Workspace Crates)

| Group | Crates | Key Binaries / Outputs |
| --- | --- | --- |
| [`calibration/`](calibration/README.md) | `camera_lidar_optimizer` | C ABI (`cdylib` / `staticlib`) |
| [`decision/`](decision/README.md) | `cloud_ai` | `rlib` |
| [`drivers/`](drivers/README.md) | `gnss`, `livox_lidar`, `motion_core` | `lingtu_gnss_dds`, `livox_sdk2_stream`, `lingtu_driver` |
| [`explore/`](explore/README.md) | `explore_core`, `explore_rt` | `lingtu_explore_dds` |
| [`gateway/`](gateway/README.md) | `gateway_rt`, `pointcloud_codec` | `lingtu_gateway`, `lingtu`, `cdylib` codec |
| [`maps/`](maps/README.md) | `map_io`, `map_dufo`, `map_occ`, `map_core`, `maps_rt` | `mapd`, `lingtu-mapctl`, `prune` |
| [`media/`](media/README.md) | `camera_rt`, `whep_server` | `lingtu_camera_dds`, `lingtu_video_enc`, `lingtu_camera_webrtc`, `lingtu_whep` |
| [`nav/`](nav/README.md) | `toponav`, `nav_sensors`, `nav_geom`, `nav_local`, `nav_ctrl`, `nav_core`, `nav_mission`, `inspection_core`, `nav_client`, `nav_rt`, `traversability_rt`, `operator_keyboard` | `navd` (`nav_rt`), `lingtu_traversability_dds` (`traversability_rt`), `lingtu_nav_control` + C ABI (`nav_client`), C ABI (`inspection_core`), `lingtu_operator_keyboard`, `toponav3d_headless` |
| [`perception/`](perception/README.md) | `follow_core`, `follow_rt`, `surface_rt`, `vision_core` | `surfaced`, PyO3 `lingtu_vision_core` |
| [`recording/`](recording/README.md) | `recording_core`, `recording_cli` | `lingtu_recorder`, `lingtu_dds_player`, `ltplay` |
| [`sim/`](sim/README.md) | `sim_adapters` | 8 MuJoCo/mock Zenoh binaries (incl. `lingtu_motion_mock_dds`) |
| [`slam/`](slam/README.md) | `lidar_frontend`, `map_opt_core`, `slam_rt` | `slamd`, `slamctl` (`map_opt_core` is `rlib`-only, linked by `slamd`/`mapd`) |
| [`transport/`](transport/README.md) | `zenoh_bus` | `rlib`, `cdylib`, `lingtu_dds_probe` |

Supporting files in this root: [`CONTRACT.md`](CONTRACT.md) (ABI, fixture, and
boundary rules) and [`catalog.py`](catalog.py) (Python-facing kernel migration
catalog `KERNEL_TARGETS`). Root [`Cargo.toml`](../../Cargo.toml) is the sole
source of truth for workspace membership.

## Build & Test

```bash
# Run default workspace tests (38 default-members; excludes PyO3 vision_core)
CARGO_TARGET_DIR=build/cargo-target cargo test

# Build & install Python vision_core extension into build/kernels/
bash scripts/build/build_python_kernels.sh

# Run vision_core unit tests (without extension-module so libpython links)
CARGO_TARGET_DIR=build/cargo-target cargo test --manifest-path src/kernels/perception/vision_core/Cargo.toml --no-default-features

# Build core native field services via Makefile
make build-rust

# Build production binaries with cross-crate ThinLTO + single-CGU codegen
cargo build --profile field
```

## Boundary & Inheritance Notes

- Keep Python Module lifecycle, HostBuilder wiring, and deployment scripts out
  of `src/kernels/`. Cross-process boundaries use typed Zenoh/XCDR1 contracts;
  in-process Python boundaries use C ABI (`cdylib`) or PyO3 (`vision_core`,
  which retains a small Python loader seam beside its Rust source).
- All 39 workspace crates inherit `version` and `edition` from
  `[workspace.package]` in root [`Cargo.toml`](../../Cargo.toml), and most
  inherit shared external crates from `[workspace.dependencies]`
  (`transport/zenoh_bus/Cargo.toml` keeps its own Zenoh feature-unification
  dependency block).
