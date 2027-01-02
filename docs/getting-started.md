# Getting Started

**Status:** Current setup and first-run guide
**Audience:** New contributors and first-time simulation or robot installers
**Runs on:** Local development, `env=sim`, and `env=real`

Use this page once to prepare the software, select a robot and operating mode,
and reach the first startup. For daily mapping, navigation, and recovery, use
[Operations](operations.md). [Product scope](product.md) describes what the
system is intended to deliver and what still needs qualification.

## Prerequisites

- Git + Git LFS (`git lfs install && git lfs pull` to fetch MuJoCo meshes and ONNX models on Linux, macOS, and Windows).
- Python 3.10+ and [uv](https://docs.astral.sh/uv/) (**Python 3.11+ required** for `--extra sim-mujoco`, `--extra sim-recording`, and `onnxruntime`).
- Rust/Cargo as the primary native build toolchain for `src/kernels/` services.
- CMake and the platform's C++ toolchain when building retained camera capture adapters.
- Node.js 24 and npm when building the Web application.
- MuJoCo and the simulation extras when running simulation.
- Selected robot/device SDKs on hosts that need them (CycloneDDS is linked only inside `lingtu_driver --features go2` for Unitree's `unitree_sdk2`).

Field LiDAR, SLAM, map, terrain, navigation, recording, media (`lingtu_whep`),
native gateway, and driver services are built with Rust/Cargo; the preparation
scripts select the pinned tools. Native prerequisites are maintained in
[Build](../scripts/build/README.md).

From the repository root, install the locked development environment and
inspect the lifecycle CLI:

```bash
uv sync --locked --extra dev
uv run --locked python -m lingtu.control --help
```

These commands do not connect to hardware or request motion.

## Windows native development

For Windows x64 development, use the Rust/Cargo toolchain, PowerShell 7,
Visual Studio 2022 C++ Build Tools, Windows SDK, and CMake 3.27 or newer (for
retained C++ camera capture adapters).
A new checkout needs:

```powershell
git lfs install
git lfs pull
git submodule update --init --recursive
npm --prefix web ci
npm --prefix web run build
```

Then follow the [native build instructions](../scripts/build/README.md#windows-native-development-and-simulation).
Python and Web setup alone does not build `slamd`, `mapd`, or `navd`.
Robot releases use the declared Linux target platform and architecture.
Windows is a development and simulation target, not an implicit cross-compile host.

### Verify the checkout used for a Windows run

Use one integration checkout for the whole run. Open a shell at its root and
call its own `.venv\Scripts\python.exe`. After switching branches, rebuild
the Web app and any changed native executables in that checkout. Existing
processes keep running the code they loaded at startup.

```powershell
.\scripts\dev\workspace.ps1
.\scripts\dev\workspace.ps1 -Source src/decision/tasks/visual_dialogue.py
```

The first command shows the checkout, its Python package, the process
listening on port 5050 and the configured Web directory. Supply `-Port` to
inspect a different local endpoint. The second also compares one file in
each checked-out branch, including uncommitted edits. Both commands are
read-only.

Hand off a change by its committed revision. Use
`git branch -a --contains <commit>` to see which local or fetched branches include that commit.
A cherry-picked or rewritten fix can have a different revision. Compare the
file contents before reimplementing it. For shared branches, merge the source
branch into the integration checkout so Git retains the relationship.

## Select the robot and mode

Startup profiles (`standard`, `camera`, `semantic`) stay resident via
`lingtu up`, while the five online modes (`teleop`, `teleop_avoid`, `map`,
`nav`, `explore`) switch via `lingtu mode` (`tracking` and `inspection` run as
tasks/skills inside `nav`). Full mode specs live in
[`docs/runtime.md`](runtime.md) and [`config/system/`](../config/system/README.md).

Public environment values are exactly `real` and `sim`. Select the robot
configuration under `config/robots/<vendor>/<model>/robot.yaml` (examples use
`doso/thunder_v4` in simulation and `unitree/go2` on a robot; a declared config
or mode is not a field qualification claim).

## Preview startup

Zero-build resolution check (works on a fresh clone without compiled binaries):

```bash
uv run --locked python -m lingtu.control up \
  --robot unitree/go2 --env real --profile standard --dry-run --json
```

For simulation (`--env sim`), first stage the 4 native build scripts
(`build_mujoco_native_dds`, `build_slam_core`, `build_mapd`,
`build_nav_endpoint` — see [`sim/README.md`](../sim/README.md)), then preview:

```bash
uv run --locked python -m lingtu.control up \
  --robot doso/thunder_v4 --env sim --backend mujoco --profile standard --dry-run --json
```

This previews the `standard` assembly and its initial `teleop_avoid` mode.
The `mode` commands below send requests to the running Gateway.

## Run in simulation

Follow [Simulation](simulation.md) to install its extras and build the required
native roles. Start the stack with the MuJoCo viewer, then enter mapping mode:

```bash
uv run --locked python -m lingtu.control up \
  --robot doso/thunder_v4 --env sim --backend mujoco --profile standard --viewer
uv run --locked python -m lingtu.control mode map
```

The `standard` profile exposes the local Gateway at `http://127.0.0.1:5050`.
If the simulation uses another address, pass `--gateway URL` to `mode`.
After saving a map, replace `MAP_NAME` with its name to enter navigation mode:

```bash
uv run --locked python -m lingtu.control mode nav --map MAP_NAME
```

Use the simulation guide for save/reload, goal submission, stop, and the
headless workflow. Simulation evidence and physical robot evidence stay
separate.

## Build and output layout

Native prerequisites, commands, and the `build/` to `install/` layout are
maintained in [Build](../scripts/build/README.md). Linux release assembly into
`dist/`, target installation, the layout transition, and rollback are maintained
in [Deployment](../scripts/deploy/README.md).

## First robot installation

Build or obtain a release for the selected Linux target, then follow the
[deployment instructions](../scripts/deploy/README.md) to install its versioned
files, locked Python runtime, machine configuration, and service catalog. Production
services run from `/opt/lingtu/current`, not from a developer `build/` tree.
Installing or replacing a release can restart an existing Product; save any
needed mapping session and keep the robot stationary before installation.

Do not reproduce release activation as an independent `systemctl start`
sequence. The installer and ProductControl handle the declared lifecycle.

### Enable Web mode switching

The persistent stack (`lt-stack.target`) launches once with the selected hardware
profile (`standard`, `camera`, or `semantic`) and stays resident. `lt-host.service`
(defaulting to pure-Rust `lingtu_gateway` via `LINGTU_GATEWAY_IMPL=rust`) serves
the operator Web UI, Gateway API, and online mode switching directly on port
`5050` (`/api/v1/mode`). External public gRPC (when enabled) uses port `5052`,
while the optional Python AI sidecar (`lt-agent.service`) listens locally on
HTTP `5051` and gRPC `5053`.

After the release and Python runtime are installed:

```bash
sudo systemctl enable --now lt-stack.target
curl http://127.0.0.1:5050/api/v1/mode
```

Open `http://<robot>:5050/` to view runtime state and switch between `teleop`,
`teleop_avoid`, `map`, `nav`, and `explore` online without restarting services.
The deployed machine configuration owns addresses, ports, and credentials.
For operational Web controls, continue with
[Web mapping and navigation switches](operations.md#web-mapping-and-navigation-switches).

For the local simulation startup and Gateway address, see
[Run in simulation](#run-in-simulation).

## Continue with the first session

On the installed target, follow [the session operations](operations.md#before-each-session)
for read-only release, device, and readiness checks, then the mapping workflow
in [Operations](operations.md#build-save-and-reload-a-map). Use the configured
absolute `LINGTU_PYTHON` path for that release. Resolve reported issues before
switching modes; installation success is not motion readiness.

For the evidence required before physical motion, use [Testing](testing.md).
For source ownership and repository layout, use [Architecture](architecture.md);
for code changes, use [Development](development.md).
