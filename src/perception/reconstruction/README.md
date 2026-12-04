# Reconstruction — 3D Volumetric & Scene Asset Pipeline

Offline map 3D scene asset builders (`.glb` / `.splat`), dataset I/O, and offline reconstruction server backends.

## Dataset & Point Cloud Utilities

- **`ply_writer.py`** — Zero-dependency binary little-endian PLY writer.
- **`dataset_io.py`** — Readers/exporters for `transforms.json`, TUM, and COLMAP datasets.

## Map 3D Scene Assets & Offline 3DGS

- **`structural_mesh.py`** — Public `map.pcd -> scene.glb` builder and `scene_manifest.json` updater (1-hop Rust via `lingtu_vision_core`; lazy pure-Python fallback in **`_structural_mesh_py.py`**).
- **`splat_io.py`** — 32-byte WebGL `.splat` packer/reader and 1-hop Rust `.ply -> .splat` converter (`lingtu_vision_core`).
- **`video_scene_pipeline.py`** — Offline GPU video/keyframe 3DGS pipeline with Sim(3) Umeyama-ICP metric alignment.

## Offline Server & CLI

- **`server/`** — Standalone FastAPI reconstruction server (`recon_server.py`) and pluggable backends (`tsdf`, `open3d`, `nerfstudio`, `gsfusion`, `video_gs`).
- CLI tools live under `tools/reconstruction/` (`reconstruct_local.py`, `reconstruct_scene.py`, `bag_reader.py`).
- Unit and parity tests live under `tests/perception/reconstruction/` and `tests/perception/test_vision_core_parity.py`.
