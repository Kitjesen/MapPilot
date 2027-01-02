# Native Hardware Drivers (`src/kernels/drivers/`)

Pure-Rust field sensor and robot motion drivers publishing/subscribing over `lingtu_zenoh_bus`.

## Crates

| Crate | Path | Binaries / Artifacts | Owns |
| --- | --- | --- | --- |
| `lingtu_motion_core_rs` | [`motion_core/`](motion_core/Cargo.toml) | `lingtu_driver` | Sole hardware motion command writer: Brainstem gRPC (`doso`) and Unitree SDK2 (`--features go2`, the only crate linking CycloneDDS) |
| `lingtu_livox_lidar` | [`livox_lidar/`](livox_lidar/Cargo.toml) | `livox_sdk2_stream` | Livox MID-360 / MID-360S SDK2 Zenoh & LTU1 streamer |
| `lingtu_gnss_dds` | [`gnss/`](gnss/Cargo.toml) | `lingtu_gnss_dds` | NMEA-0183 serial GNSS to Zenoh publisher |

## Build & Test

```bash
LINGTU_DRIVER_BACKEND=go2 bash scripts/build/build_driver.sh
bash scripts/build/build_livox_sdk2_stream.sh
bash scripts/build/build_gnss_dds.sh
cargo test -p lingtu_motion_core_rs -p lingtu_livox_lidar -p lingtu_gnss_dds
```
