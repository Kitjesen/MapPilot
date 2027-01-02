# LingTu Test And Acceptance Map (`tests/`)

`tests/` is the canonical home for repository-owned Python tests and contract
gates. Rust crate unit/integration tests live beside each crate under
`src/kernels/` (`cargo test`); Web tests live under `web/tests/` and
`tools/simstudio/ui/tests/`.

For validation levels, promotion rules, and claim boundaries (local contract vs
MuJoCo simulation vs field no-motion vs supervised field motion), see
[`docs/testing.md`](../docs/testing.md).

## Directory map

| Directory | Covers |
| --- | --- |
| `contracts/` | Architecture layer boundaries, `src/` layout contract, topic/schema contracts |
| `docs/` | Markdown links, navigation indexes, and documentation consistency |
| `lingtu/` | `ProductControl`, RunPlan compilation, profiles/modes, `RuntimeModeController`, SDK |
| `runtime/` | Host Modules, typed `In`/`Out` ports, registry, runtime graph & route contracts |
| `gateway/` | REST/SSE/WebSocket routes, MCP, auth, command receipts, projections |
| `nav/` | Navigation commands, goals, skills, and native adapter contracts |
| `perception/`, `decision/`, `memory/` | Detector/DINO/TriLock parity, semantic planning, memory stores |
| `drivers/`, `localization/` | Robot/sensor adapters and SLAM/localization Host bridges |
| `diagnostics/`, `deploy/`, `scripts/`, `tools/` | Field diagnostics, release packaging, script utilities, developer tools |
| `kernels/` | Python-facing bindings and parity tests for `src/kernels/` |
| `integration/`, `sim/` | Cross-domain integration and MuJoCo acceptance/diagnostic tests |
| `fixtures/` | Shared test fixtures |

## Fast Local Checks

```bash
# Python architecture, layout, docs, and runtime graph contracts
python tools/validate/validate_architecture_boundaries.py
python tools/validate/validate_topics.py
python tools/validate/validate_docs.py
python -m pytest tests/docs/ tests/contracts/ tests/runtime/test_runtime_graph_contract.py -q

# Rust workspace unit & contract tests (38 default-members; target-dir set in .cargo/config.toml)
cargo test

# Web unit tests, lint, dataflow contract smoke, typecheck, and build
npm --prefix web test && npm --prefix web run lint && npm --prefix web run smoke:dataflow-ui && npm --prefix web run build
```

## Field No-Motion & Gateway Diagnostics

Field acceptance never requires inspecting `ros2 topic`; use `scripts/lingtu status`,
Gateway diagnostic routes, and read-only `diagnostics.field` modules:

```bash
export LINGTU_GATEWAY_URL=http://ROBOT_IP_OR_HOSTNAME:5050
curl "$LINGTU_GATEWAY_URL/api/v1/runtime/dataflow/topic?topic=odometry"

PYTHONPATH=src python -m diagnostics.field.dds_readiness \
  --topics rt/driver/odometry rt/slam/odometry \
  --json artifacts/real_runtime/dds_readiness.json
PYTHONPATH=src python -m diagnostics.field.runtime_evidence \
  --duration-sec 20 \
  --json-out artifacts/real_runtime/report.json
```

`diagnostics.field.runtime_evidence` is read-only, but must run during an
operator-controlled session on the target robot to produce real-platform
evidence.

## Simulation & Script Checks

```bash
uv run --locked python -m sim.diagnostics --host-preflight --json-out -
uv run --locked python -m pytest tests/sim/test_sim_diagnostics.py -q
```

- `tests/scripts/test_*.py`: pytest-collected script utility tests.
- `tests/scripts/smoke/*.py`: manual real-robot / Gateway smoke scripts (not pytest).
- `tests/scripts/*.sh`: manual shell helpers; read before running on hardware.
