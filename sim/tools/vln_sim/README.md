# LingTu Pure-Simulation VLN Data Engine (`sim/tools/vln_sim`)

Offline simulation-to-VLN data generation toolkit built on LingTu's existing
MuJoCo 4.1.0 Filament renderer, `OctoPlanner3D` (`lingtu_mls_core`), and
Thunder V4 locomotion policy.

## Package Layout and Ownership

| Subpackage | Responsibility |
| --- | --- |
| `contracts.py` | Frozen dataclasses and portable JSON schemas shared across all stages. |
| `planner/` | Generic MJCF (`contype=1`) -> binary PCD v0.7 sampler and batch `octoplanner3d_headless` client. |
| `mutator/` | 7-axis runtime `SceneMutator` (ground/micro-terrain, obstacles + adversarial detours, doors/glass, lighting, semantic sync). |
| `crowd/` | Deterministic multi-actor ORCA/social-force pedestrian schedules (`mocap` poses). |
| `gait/` | Headless Thunder V4 6-DoF torso gait-jitter waveform bank and velocity-indexed lookup. |
| `renderer/` | Subprocess-isolated MuJoCo 4.1 Filament batch renderer (1 `ModelScene` per worker + `os._exit(0)`) and ISP optical degradation. |
| `pipeline/` | End-to-end episode generation, Z-buffered `apos`/`opos` auto-labeling, instruction synthesis, and sharded dataset export. |

## Invariants

- Kept strictly outside `src/` so `config/architecture_layers.yaml` and real-robot Python 3.10 runtime compatibility remain intact.
- All serialized paths use POSIX `/` separators for seamless transfer from Windows dev machines to Linux GPU training clusters.
- Filament render workers strictly follow 1 `mjrf.Context` + 1 `ModelScene` per subprocess and exit via `os._exit(0)`.
