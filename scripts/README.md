# Scripts (`scripts/`)

`scripts/` contains durable Shell and PowerShell entrypoints. It is not a
Python package; Product implementation, diagnostics, acceptance logic, and
offline utilities live with their owning packages under `src/` and `tools/`.

## Product lifecycle

Use the installed `lingtu` command or the repository wrapper:

```bash
scripts/lingtu up --profile standard --robot unitree/go2 --env real
scripts/lingtu mode teleop --robot unitree/go2 --env real
scripts/lingtu status --robot unitree/go2 --env real
scripts/lingtu down --robot unitree/go2 --env real
```

`scripts/lingtu` delegates directly to `python -m lingtu.control`. It does not
contain Product policy, Gateway calls, map operations, diagnostics, recording,
or systemd logic.

## Directory map

| Path | Contents |
| --- | --- |
| [`build/`](build/README.md) | Native Rust/C++ component build scripts and build metadata (`cmake/`, `provenance/`) |
| [`deploy/`](deploy/README.md) | Release packaging, robot installation, fleet provisioning, and systemd units |
| `dev/` | Local developer workspace helpers (`workspace.ps1`) |
| `gates/field/` | Stable P0 field Shell gate procedures |
| `sim/` | Stable simulation Shell and PowerShell entrypoints (`run_simstudio.ps1`, `package_windows.ps1`, `setup_linux_validation_host.sh`) |

Root helper scripts retained here for compatibility:

- `fast_vision_server.py`: GPU vision HTTP inference server kept at `scripts/`
  because CI workflows and `vision_core` launchers reference this path directly
  (see also [`tools/inference/README.md`](../tools/inference/README.md)).
- `amap_workbench.py`, `operator-wasd.ps1`, `test_fast.ps1`: local developer
  convenience wrappers.

Developer-only and offline utilities live under [`tools/`](../tools/README.md)
and [`tests/`](../tests/README.md).

## Common entrypoints

```bash
# Build core native field services (see scripts/build/README.md for per-component Linux/Windows scripts)
LINGTU_DRIVER_BACKEND=go2 make build-rust    # or doso
LINGTU_DRIVER_BACKEND=go2 make build         # full native build + camera adapters

# Install systemd units (field-cpp is the retained service-catalog target name) and sync release metadata
bash scripts/deploy/thunder/install_services.sh field-cpp
bash scripts/deploy/sync_versions.sh --check
pwsh scripts/deploy/sync_robot.ps1 -TargetHost <host> -TargetUser <user>

# Optional product-scoped checkout helper (prefer `scripts/lingtu up` + `mode` for resident-stack operation)
bash scripts/deploy/deploy_robot.sh teleop_avoid

# Run explicit diagnostics and repository validators
PYTHONPATH=src python -m diagnostics.field.dds_readiness --topics rt/driver/odometry rt/slam/odometry --json artifacts/real_runtime/dds_readiness.json
PYTHONPATH=src python -m diagnostics.field.runtime_evidence --duration-sec 20 --json
python tools/validate/validate_architecture_boundaries.py
python tools/validate/validate_topics.py
python tools/validate/validate_docs.py
```

Add a new script only when it is a stable build, deploy, P0 field, or
simulation Shell/PowerShell entrypoint. Python modules belong in their owning
package and run with `python -m`.
