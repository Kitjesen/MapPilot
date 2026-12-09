# LingTu Real2Sim (`real2sim_mj41`)

Reusable Real2Sim pipeline combining **Agentic RSR** (Stage 1 frozen metric references, Stage 2 closed-loop visual-metric evaluation, Stage 3 static & contact physics probing) with **MuJoCo 4.1.0 Google Filament PBR** (`<material><layer role="rgb|normal|orm"/></material>`) and **LingTu World Package (`lingtu.sim.world-package.v1`)** export.

## Module Layout

| File | Responsibility |
| --- | --- |
| `contracts.py` | Shared dataclasses (`SceneBlueprint`, `AssetBundle`, `ColliderBundle`, `EvalSummary`, `Stage3Report`, `RenderOptions`, `VideoFrameSpec`) |
| `stage1_ingest.py` | SemanticKITTI-05 and generic ASCII/binary `.pcd` ingestion into frozen 4-view references, `heightfield.npz`, `building_points.npy`, and `SceneBlueprint` |
| `pbr_materials.py` | Procedural 512x512 multi-channel PBR textures (albedo + normal + ORM) and MuJoCo 4.1.0 Filament lighting/material XML emitters |
| `architecture_fit.py` | Arbitrary-angle RANSAC/PCA oriented building footprint extraction, vertical UV-mapped facade walls, overhanging gabled/hipped roofs, and UV-mapped terrain meshes |
| `assets_procedural.py` | Sculpted curved 3D vehicle meshes (sedan/SUV/hatchback), multi-branch botanical trees, irregular leafy hedges, and Round 0 / Round 2 / Round 3 scene asset assembly |
| `filament_renderer.py` | Subprocess-isolated MuJoCo 4.1.0 Filament PBR renderer (strictly 1 `ModelScene` per `mjrf.Context` on OpenGL) plus classic `mujoco.Renderer` metric depth capture |
| `colliders.py` | Exact float32 `<hfield>` terrain collider, multi-layer overhang 3D box colliders, obstacle OBBs/walls/cylinders, and Stage 3 physics verification (`check_static`, corridor clearance, 4-foot stance, overhang clearance) |
| `evaluator_masked.py` | Wrapper around unmodified upstream `real2sim.stage2.evaluator.evaluate_bundle` plus visible-surface masked depth MAE and foreground silhouette IoU |
| `world_package_export.py` | Portable LingTu World Package exporter (`world.package.yaml`, `visual/world.visual-projection.json`, `provenance/world.provenance.json`, relative-path MJCF + staged assets) |
| `pipeline.py` | Full Stage 1 -> Stage 2 (Round 0/2/3) -> Stage 3 -> World Package export -> quadruped locomotion smoke test -> showcase PNG & flythrough MP4 |

## Usage

Run with the MuJoCo 4.1.0 Python environment:

```powershell
python -m sim.tools.worlds.real2sim_mj41.pipeline `
  --source D:\inovxio\datasets\lingtu_bench\group_c\kth_dynamicmap\05\pcd `
  --work-dir build\real2sim_kitti05
```

Generic `.pcd` point cloud (single file or directory):

```powershell
python -m sim.tools.worlds.real2sim_mj41.pipeline `
  --source path\to\scan.pcd `
  --mode generic `
  --work-dir build\real2sim_custom `
  --skip-video
```

## Verification

```powershell
python -m unittest tests/sim/test_real2sim_mj41.py -v
```
