# Native Perception Kernels (`src/kernels/perception/`)

Pure-Rust person-following, surface semantics, and zero-copy Python perception kernels.

## Crates

| Crate | Path | Binaries / Artifacts | Owns |
| --- | --- | --- | --- |
| `lingtu_follow_core` | [`follow_core/`](follow_core/README.md) | `rlib` (`#![forbid(unsafe_code)]`) | Deterministic TriLock person-following engine, 3D depth projection, ByteTrack+CMC, NV12/letterbox/DINO/JPEG codecs |
| `lingtu_follow_rt` | [`follow_rt/`](follow_rt/Cargo.toml) | `rlib` | Live RGB-D SHM/Zenoh intake, TensorRT FFI (`yolo_trt`/`dino_trt`), remote HTTP vision/VLM clients (hosted by `lingtu_gateway`) |
| `lingtu_surface_rt` | [`surface_rt/`](surface_rt/Cargo.toml) | `surfaced` | Surface semantics perception daemon |
| `lingtu_vision_core` | [`vision_core/`](vision_core/README.md) | PyO3 `cdylib` + `rlib` (`#![forbid(unsafe_code)]`) | Zero-copy `PyBuffer` bindings for Python Host perception (`loader.py` bridges into `src/perception/`) |

> **Workspace note**: `vision_core` is excluded from `default-members` in root [`Cargo.toml`](../../../Cargo.toml) because its `pyo3/extension-module` feature omits `libpython` at link time. Build it with `bash scripts/build/build_python_kernels.sh` or test with `--no-default-features`.
> **Layering note**: `follow_rt` depends on `lingtu_cloud_ai` (`../decision/cloud_ai/`) for optional remote VLM adjudication via trait boundary.

## Build & Test

```bash
bash scripts/build/build_surfaced.sh
cargo test -p lingtu_follow_core -p lingtu_follow_rt -p lingtu_surface_rt
cargo test --manifest-path src/kernels/perception/vision_core/Cargo.toml --no-default-features
```
