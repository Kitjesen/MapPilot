# Docker Development & Build Environments (`docker/`)

Container definitions for Linux/ARM64 native builds and development workflows.

| File | Purpose |
| --- | --- |
| [`Dockerfile`](Dockerfile) | Full Linux native build image (Rust + Python + camera/driver build deps) |
| [`Dockerfile.dev`](Dockerfile.dev) | Interactive Linux developer container image referenced by `docker-compose.dev.yml` |
| [`docker-compose.dev.yml`](docker-compose.dev.yml) | Local development compose stack mounting the workspace at `/ws` |

See [`scripts/build/README.md`](../scripts/build/README.md) and [`scripts/deploy/README.md`](../scripts/deploy/README.md) for host-side build and release packaging rules. Native field transport uses Zenoh 1.x + SHM (`lingtu_zenoh_bus`); CycloneDDS is needed only when building `lingtu_driver --features go2`.
