# Reconstruction — 3D Volumetric & Scene Asset Pipeline

Online RGB-D voxel reconstruction, semantic cloud labeling, map 3D scene asset builders (`.glb` / `.splat`), and offline reconstruction server backends.

## Online Modules (Robot Host)

- **`reconstruction_module.py`** — Streaming RGB-D voxel/TSDF reconstruction Module with dynamic-object masking.
- **`color_projector.py`** — RGB-D back-projection onto 63-bit world voxels (Rust-accelerated via `lingtu_vision_core`).
- **`semantic_labeler.py`** — Nearest-object semantic labeling for point clouds (Rust-accelerated via `lingtu_vision_core`).
- **`taxonomy.py`** — Versioned semantic class taxonomy loader and uint16 encoder.
- **`ply_writer.py`** — Zero-dependency binary little-endian PLY writer.
- **`dataset_recorder_module.py`** — On-robot RGB-D keyframe recorder (`transforms.json`).
- **`keyframe_exporter_module.py`** — Keyframe selector and HTTP uploader for `server/recon_server.py`.
- **`dataset_io.py`** — Readers/exporters for `transforms.json`, TUM, and COLMAP datasets.

## Map 3D Scene Assets & Offline 3DGS

- **`structural_mesh.py`** — Public `map.pcd -> scene.glb` builder and `scene_manifest.json` updater (1-hop Rust via `lingtu_vision_core`; lazy pure-Python fallback in **`_structural_mesh_py.py`**).
- **`splat_io.py`** — 32-byte WebGL `.splat` packer/reader and 1-hop Rust `.ply -> .splat` converter (`lingtu_vision_core`).
- **`video_scene_pipeline.py`** — Offline GPU video/keyframe 3DGS pipeline with Sim(3) Umeyama-ICP metric alignment.

## Offline Server & CLI

- **`server/`** — Standalone FastAPI reconstruction server (`recon_server.py`) and pluggable backends (`tsdf`, `open3d`, `nerfstudio`, `gsfusion`, `video_gs`).
- CLI tools live under `tools/reconstruction/` (`reconstruct_local.py`, `reconstruct_scene.py`, `bag_reader.py`).
- Unit and parity tests live under `tests/perception/reconstruction/` and `tests/perception/test_vision_core_parity.py`.
