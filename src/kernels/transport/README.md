# Native Zenoh + SHM Transport (`src/kernels/transport/`)

Pure-Rust cross-process data plane (`lingtu_zenoh_bus`) over Zenoh 1.x + shared memory + OMG XCDR1 framing, preserving historical `dds` topic names and contracts.

## Crates

| Crate | Path | Binaries / Artifacts | Owns |
| --- | --- | --- | --- |
| `lingtu_zenoh_bus` | [`zenoh_bus/`](zenoh_bus/Cargo.toml) | `rlib` / `cdylib`, `lingtu_dds_probe` | Typed Zenoh/XCDR1 pub/sub, `LTCSHM01` camera SHM reader/writer, QoS profiles (`src/qos.rs`), generated topic/enum tables (`src/generated/`), C ABI consumed by [`src/transport/zenoh_client.py`](../../transport/zenoh_client.py) |

## Build & Test

```bash
bash scripts/build/build_dds_probe.sh
cargo test -p lingtu_zenoh_bus
```
