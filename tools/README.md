# Tools (`tools/`)

Developer, validation, calibration, packaging, and offline analysis tools
supporting LingTu's mapping, localization, navigation, and SDK workflows.

Product lifecycle belongs to `python -m lingtu.control` and
[`scripts/lingtu`](../scripts/lingtu). Build, deployment, and systemd units
belong under [`scripts/`](../scripts/README.md). Runtime implementations belong
under [`src/`](../src/README.md).

## Find a tool by task

| Task | Directory | Starting point |
| --- | --- | --- |
| Validate configuration, topics, docs, and layer rules | `validate/` | `validate_config.py`, `validate_topics.py`, `validate_architecture_boundaries.py`, `validate_docs.py`, `validate_real_deployment.py` |
| Calibrate sensors and verify results | [`calibration/`](calibration/README.md) | `apply_calibration.py`, `verify.py` |
| Inspect field/navigation evidence & local agent console | `diagnostics/` | `navigation_motion_evidence.py`, `elevator_parity.py`, `agent_console.py` |
| Check saved-map pruning | `maps/` | `prune_check.sh` |
| Prepare robot network, geometry, or simulation scaffolds | `robot/` | `setup_network.sh`, `scaffold_robot.py`, `export_navigation_bodies.py` |
| Package Python SDK or validate gRPC protos | `sdk/` | `package_python.py`, `proto.py`, `observe.py` |
| View saved maps, Gateway, or SLAM streams | [`visualization/`](visualization/README.md) | `map.html`, `rerun_gateway_live.py`, `run_rerun_mapping.py` |
| Run offline planner / vision benchmarks | [`bench/`](bench/README.md) | `toponav_regression.py`, `official_global_planner.py`, `follow_camera.py` |
| Generate shared topic contracts | [`generate_topic_contracts.py`](generate_topic_contracts.py) | Regenerates Python (`src/message/`), Rust (`zenoh_bus/src/generated/`), and IDL topic views |

```bash
# Validate robot configuration, architecture boundaries, topics, and docs
python tools/validate/validate_config.py config/robots/unitree/go2/robot.yaml
python tools/validate/validate_architecture_boundaries.py
python tools/validate/validate_topics.py
python tools/validate/validate_docs.py

# Verify calibration inputs
python tools/calibration/verify.py
```

## Optional & specialized tools

| Directory | Purpose |
| --- | --- |
| [`simstudio/`](simstudio/README.md) | Optional local scene authoring and run inspection (`python -m tools.simstudio`). |
| [`inference/`](inference/README.md) | Optional GPU vision inference service (`follow_service.py`), Qwen VLM chat helper (`qwen_chat.py`), and YOLO/DINO ONNX exporters (`export_follow.py`, `export_dino.py`). |
| `perception/` | Optional YOLO11n camera preview helper (`yolo11n_preview.py`). |
| `reconstruction/` | Offline scene reconstruction from recorded bags/video (`reconstruct_local.py --help`). |
| `docs/` | [`extract_api_docs.py`](docs/extract_api_docs.py) regenerates `docs/api.md`; `build_global_planner_pdf.py` and `export_codex_thread.py`. |
| `assets/` | Robot authoring geometry assets (`assets/robots/`). |
| `upstream/` | Upstream integration helpers (`hermes.py`). |

## Real model connection checks

Run `python -m tools.diagnostics.agent_console` from the repository root and
open `http://127.0.0.1:4326/` (build `web/` first with `npm run build`). It runs
the Gateway and Agent modules locally against `config/system/models.yaml`
without starting robot, map, or motion services.

## Maintenance rules

- Keep shared contract generators at `tools/` root and task tools in their
  owning subdirectory; never duplicate ProductControl lifecycle here.
- Reproducible outputs belong under `build/` or the caller's `--out-dir`.
- Nothing under `tools/` is a systemd service entrypoint.
