# Reconstruction — Map 3D Scene Asset Builders

Live Rust-backed map 3D scene asset wrappers (`lingtu_vision_core`) used by Gateway and offline reconstruction tools:

- **`structural_mesh.py`** — Public `map.pcd -> scene.glb` builder and `scene_manifest.json` updater (1-hop Rust via `lingtu_vision_core`; lazy pure-Python fallback in **`_structural_mesh_py.py`**).
- **`splat_io.py`** — 32-byte WebGL `.splat` packer/reader and 1-hop Rust `.ply -> .splat` converter (`lingtu_vision_core`).

Offline reconstruction pipelines (`video_scene_pipeline.py`, `dataset_io.py`, `ply_writer.py`, `server/`, `reconstruct_local.py`, `reconstruct_scene.py`, `bag_reader.py`) live under `tools/reconstruction/`.
