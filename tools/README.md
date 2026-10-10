# Tools

Developer and operator tools that support the shared **mapping -> map
save/reload -> localization -> autonomous navigation** workflow live here.
Start with the task below; optional authoring and research tools are listed
separately.

Product lifecycle belongs to `python -m lingtu.control` and the thin
[`scripts/lingtu`](../scripts/lingtu) adapter. Build, installation, robot checkout
sync, and release version sync belong under [`scripts/`](../scripts/README.md).
Runtime implementations belong under `src/`.

## Find a tool by task

| Task | Directory | Starting point |
| --- | --- | --- |
| Calibrate sensors and apply measured results | `calibration/` | [Calibration guide](calibration/README.md), `apply_calibration.py`, `verify.py` |
| Capture, convert, or evaluate SLAM recordings | `datasets/` | `capture_slam_status_jsonl.py`, `normalized_lidar_imu_to_ltu1.py`, `inspection_localization_readiness.py` |
| Inspect field inputs and navigation evidence | `diagnostics/` | `navigation_motion_evidence.py`; native probes and mapping replay are built by their owning components |
| Check saved-map pruning | `maps/` | `prune_check.sh`; `erasor2_check.sh` is its compatibility alias, and `dufomap_offline.py` is an optional external comparison |
| Prepare robot hardware or a simulation model | `robot/` | `setup_network.sh`, `scaffold_robot.py`; Go2 mounting assets stay with their hardware instructions |
| Validate configuration and repository contracts | `validate/` | `validate_config.py`, `validate_topics.py`, `validate_architecture_boundaries.py`, `validate_real_deployment.py` |
| View Gateway or SLAM streams | `visualization/` | `rerun_gateway_live.py`, `run_rerun_mapping.py` |

Saving/loading maps and starting navigation use ProductControl and the
[operator workflow](../docs/operations.md), not a separate tool-owned lifecycle.
The robot scaffolder creates a simulation model skeleton; it does not calibrate
hardware or qualify a new robot for autonomous motion.

```bash
# Validate the selected robot's configuration structure
python tools/validate/validate_config.py config/robots/unitree/go2/robot.yaml

# Inspect calibration application options, then verify existing configuration
python tools/calibration/apply_calibration.py --help
python tools/calibration/verify.py

# Inspect the navigation evidence collector without connecting to a robot
python tools/diagnostics/navigation_motion_evidence.py --help

# Inspect the simulation model scaffolder
python tools/robot/scaffold_robot.py --help
```

## Specialized development tools

| Directory or file | Purpose |
| --- | --- |
| [`simstudio/`](simstudio/README.md) | Optional local scene authoring and run inspection; start with `python -m tools.simstudio`. |
| `perception/` | Optional BPU model export/conversion and camera preview. |
| `reconstruction/` | Offline reconstruction from recorded data; see `reconstruct_local.py --help`. |
| [`bench/`](bench/README.md) | Official point-cloud global-planner regression and Camera-LiDAR Rust optimizer C ABI checks. |
| `docs/` | API documentation generation and Codex rollout export. |
| [`generate_topic_contracts.py`](generate_topic_contracts.py) | Generate shared Python/C++/IDL contracts from canonical message sources. |

These tools are not all prerequisites for the first delivery. Keep their
dependencies and output out of the default robot runtime.

## Keeping this directory useful

- Put a reusable tool beside the tools for its task. Keep only shared contract
  generation at the tools root; robot helpers belong under `robot/`.
- Keep build/deploy operations under `scripts/` and runtime behavior under
  `src/`; tools must not become a second Product lifecycle owner.
- Keep dated, machine-specific experiment launchers and retained investigation
  material outside this maintained tree. Reproducible output belongs under
  `build/` or the command's declared output directory; bytecode stays untracked.
- Preserve calibration inputs, field recordings, and models when retiring a
  tool. Retained upstream tools keep their license and source information.
- Update callers, tests, and this index together when an entrypoint moves.

Selected diagnostics may be installed for manual field use. Nothing in this
directory is itself a systemd service entrypoint.
