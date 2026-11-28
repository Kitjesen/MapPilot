# LingTu Point Cloud Codec, Scene Cache, Viewer & Sim Pack Kernel

Portable zero-dependency (`std`-only) Rust `cdylib` + `rlib` kernel (`lingtu_pointcloud_codec`, ABI v3) for Gateway live point-cloud streams, stateful voxel scene accumulation, viewer raster/semantic transforms, and MuJoCo/Sim binary point-cloud packing/unpacking.

## Module Layout

All pure compute submodules enforce `#![forbid(unsafe_code)]`; panic-free `extern "C"` symbols live exclusively in `src/ffi.rs`.

- `src/lib.rs`: crate root, ABI version constant (`3`), public re-exports, and C ABI integration tests.
- `src/codec.rs`: PCLD v1/v2 wire encoder & decoder (`lingtu_encode_pointcloud_v1`, `lingtu_encode_pointcloud_v1_f64`, `lingtu_encode_pointcloud_v2`, `lingtu_decode_pointcloud`, `lingtu_free_buffer`).
- `src/scene_cache.rs`: stateful `LtCloudSceneCache` (`lt_scene_cache_*`) plus O(N) stateless voxel downsampling and 63-bit biased key packing (`lt_voxel_downsample_f32`/`f64`, `lt_pack_voxel_keys_f32`/`f64`).
- `src/viewer_ops.rs`: Gateway `cloud_viewer` hot paths — `lt_grid_downsample_factor`, `lt_downsample_min_observed_z_f32`, `lt_occupancy_grid_downsample_{f32,i8,f64}`, and `lt_semantic_colors_rgb_i32`.
- `src/sim_pack.rs`: MuJoCo/Sim binary point-cloud packers & unpacker — `lt_pack_pointcloud2_xyzitr` (24-byte/pt `<fffffH` + 2-byte pad), `lt_pack_livox_custom_points` (19-byte/pt `<IfffBBB`), and `lt_unpack_pointcloud2_xyz_strided` (arbitrary `point_step` & XYZ offsets with optional finite-row filtering).
- `src/ffi.rs`: `catch_unwind` + null/bounds/`checked_mul` wrappers and struct-size probes matching `include/lingtu/pointcloud_codec.h`.

Python still owns Gateway HTTP/WebSocket fan-out, async queues, and pure-Python/NumPy fallbacks when the native library is absent or disabled (`LINGTU_POINTCLOUD_CODEC_DISABLE=1` or `LINGTU_DISABLE_NATIVE_CODEC=1`).

## Build & Test

```bash
cargo build --manifest-path src/kernels/gateway/pointcloud_codec/Cargo.toml --release
cargo test --manifest-path src/kernels/gateway/pointcloud_codec/Cargo.toml --release
```

At runtime, callers discover the release library via `runtime.utils.binary_codec.load_pointcloud_codec_cdll()` under `target/release/` (`lingtu_pointcloud_codec.dll`, `liblingtu_pointcloud_codec.so`, `liblingtu_pointcloud_codec.dylib`), or from `LINGTU_POINTCLOUD_CODEC_LIB` when set.
