# Native Gateway & Point-Cloud Codec (`src/kernels/gateway/`)

Pure-Rust Gateway HTTP/WS/SSE server, operator CLI, and point-cloud wire codec.

## Crates

| Crate | Path | Binaries / Artifacts | Owns |
| --- | --- | --- | --- |
| `lingtu_gateway` | [`gateway_rt/`](gateway_rt/Cargo.toml) | `lingtu_gateway`, `lingtu` | Native Rust HTTP/WS/SSE API gateway (port `5050`), Zenoh telemetry bridge, live person-following host (`lingtu_follow_rt`), and native field CLI (`lingtu`) |
| `lingtu_pointcloud_codec` | [`pointcloud_codec/`](pointcloud_codec/Cargo.toml) | `rlib` / `cdylib` | PCLD v1/v2 wire codec and `LtCloudSceneCache` voxel accumulation C ABI |

## Relationship to Python `src/gateway/` and `src/lingtu/control.py`

- **Pure-Rust `lingtu_gateway`** serves the high-throughput native HTTP/WS/SSE runtime on field targets (and embeds `lingtu_follow_rt` + `lingtu_cloud_ai`), avoiding Python GIL overhead on point-cloud, camera, and follow streams.
- **Python `src/gateway/` + `src/lingtu/control.py`** own the Host module graph, `ProductControl` / `RunPlan` compilation (`up`/`mode`/`status`/`down`), MCP/Agent skill composition, and development/simulation Host orchestration.
- **CLI packaging boundary**: Both `pyproject.toml` (`lingtu.control:main`) and `gateway_rt` define a `lingtu` entrypoint; native field installs stage `lingtu_gateway` while `scripts/lingtu` invokes `python -m lingtu.control` (mutually exclusive per deployment target — do not place both on the same `PATH` without explicit precedence).

## Build & Test

```bash
bash scripts/build/build_gateway_rt.sh
cargo test -p lingtu_gateway -p lingtu_pointcloud_codec
```
