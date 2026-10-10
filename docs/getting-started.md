# Getting Started

**Status:** Current setup and first-run guide
**Audience:** New contributors, simulation users, and field operators
**Runs on:** Local development, `env=sim`, and `env=real`

Start here to prepare a checkout and resolve a Product. The first delivery path
is mapping -> durable map save -> saved-map localization -> autonomous
navigation -> safe stop. Simulation and field runs use the same Product names,
but their evidence is separate.

## Prerequisites

- Git, Python 3.10 or newer, and [uv](https://docs.astral.sh/uv/).
- CMake and a supported C++ compiler for native components.
- Rust stable with Cargo for the pose-graph kernel.
- Node.js 24 and npm for the Web application.
- MuJoCo for native simulation.
- Target SDKs and CycloneDDS only on hosts that build or run those targets.

Install the locked Python environment and inspect the lifecycle CLI:

```bash
uv sync --locked --extra dev
uv run --locked python -m lingtu.control --help
```

These commands do not connect to hardware or request motion.

## Windows native development

Windows x64 is the primary local development workflow. Use PowerShell 7,
Visual Studio 2022 C++ Build Tools, Windows SDK, CMake 3.27 or newer, and the
MSVC Rust target. A new checkout needs:

```powershell
git lfs install
git lfs pull
git submodule update --init --recursive
uv sync --locked --extra dev
npm --prefix web ci
npm --prefix web run build
```

Then follow the [native build instructions](../scripts/build/README.md#windows-native-development-and-simulation).
Python and Web setup alone does not build `slamd`, `mapd`, or `navd`.
Robot releases still target Linux `aarch64`; Windows is a development and
simulation target, not an implicit cross-compile host.

## Choose Product and environment

The shared delivery workflow uses two Products:

| Product | Role | Saved map required |
| --- | --- | --- |
| `map` | Build the live map and expose durable save | No |
| `nav` | Reload a selected map, localize, plan, and navigate | Yes |

Other declared Products remain supported: `teleop`, `teleop_avoid`, `explore`,
`tracking`, and `inspection`. Their capabilities and process roles live in
[`config/runtime/`](../config/runtime/README.md).

Public environment values are exactly `real` and `sim`. A Product is
independent of the environment; ProductControl is the single entry that
resolves the selected mode, robot, and environment before starting anything.
The immutable execution snapshot used by the runner is internal and is not a
separate operator step.

## Preview a Product

Resolve both workflow Products before starting processes:

```bash
uv run --locked python -m lingtu.control switch map \
  --robot doso/thunder_v4 --env sim --dry-run --json
uv run --locked python -m lingtu.control switch nav \
  --robot doso/thunder_v4 --env sim --map MAP_NAME --dry-run --json
```

A dry run proves Product, RobotConfig, map selection, and environment resolution.
It does not prove that a process can start, that localization is valid, or that
motion is safe.

## Run in simulation

Follow [Simulation](./simulation.md) for the complete mapping-to-navigation
path, MuJoCo prerequisites, and evidence boundaries. ProductControl remains the
only lifecycle entry:

```bash
uv run --locked python -m lingtu.control status \
  --robot doso/thunder_v4 --env sim --json
uv run --locked python -m lingtu.control stop \
  --robot doso/thunder_v4 --env sim
```

## Inspect a field target without motion

Run read-only checks on the robot or target compute before any switch:

```bash
python -m lingtu.control status --robot unitree/go2 --env real --json
PYTHONPATH=src python -m diagnostics.field.doctor --non-motion --json --strict
```

Robot profiles are examples, not a support restriction. Use the actual
RobotConfig and follow [Operations](./operations.md) for mapping, save/reload,
navigation, stop, and recovery. A field switch can affect a physical system.

## Build and output layout

Generated artifacts have one direction:

```text
source/CMake -> build/<component>/...
cmake --install -> install/<platform>-<arch>/<config>/
release assembly -> dist/
```

Production services run from an installed release, never a developer `build/`
tree. Build and package a Linux field release with:

```bash
LINGTU_DRIVER_BACKEND=go2 make build BUILD_TYPE=Release
bash scripts/deploy/package_native_release.sh vX.Y.Z dist
```

Use `LINGTU_DRIVER_BACKEND=doso` for Thunder. Platform prerequisites and
component commands live in [`scripts/build/README.md`](../scripts/build/README.md);
installation and rollout live in [`scripts/deploy/README.md`](../scripts/deploy/README.md).

## Repository orientation

| Path | Owns |
| --- | --- |
| `src/` | Product runtime and domain implementations |
| `config/` | Products, environments, robots, devices, and architecture rules |
| `sim/` | Simulation packages, sessions, runtime, and qualification |
| `scripts/` | Stable build, deploy, and field entrypoints |
| `tools/` | Offline authoring, calibration, diagnostics, and validation |
| `tests/` | Runtime and repository contracts |
| `web/` | Operator application |

Read [Architecture](./architecture.md) before changing ownership and
[Development](./development.md) before editing code.
