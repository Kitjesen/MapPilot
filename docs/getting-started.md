# Getting Started

**Status:** Current setup and first-run guide
**Audience:** New contributors and first-time simulation or robot installers
**Runs on:** Local development, `env=sim`, and `env=real`

Use this page once to prepare the software, select a robot and operating mode,
and reach the first startup. For daily mapping, navigation, and recovery, use
[Operations](operations.md). [Product scope](product.md) describes what the
system is intended to deliver and what still needs qualification.

## Prerequisites

- Git, Python 3.10 or newer, and [uv](https://docs.astral.sh/uv/).
- CMake and the platform's C++ toolchain when building native components.
- Node.js 24 and npm when building the Web application.
- MuJoCo and the simulation extras when running simulation.
- CycloneDDS and the selected robot/device SDKs on the hosts that need them.

The current native SLAM backend uses GTSAM and PCL. Preparing the current video
runtime also builds its WebRTC plugin with Rust/Cargo; the preparation scripts
select the pinned tools. Native prerequisites are maintained in
[Build](../scripts/build/README.md).

From the repository root, install the locked development environment and
inspect the lifecycle CLI:

```bash
uv sync --locked --extra dev
uv run --locked python -m lingtu.control --help
```

These commands do not connect to hardware or request motion.

## Windows native development

For Windows x64 development, use PowerShell 7,
Visual Studio 2022 C++ Build Tools, Windows SDK, and CMake 3.27 or newer.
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
read-only. In the browser, **Settings → General → Web build** identifies the
source when Vite started or built the page. It only describes the Web app.

Hand off a change by its committed revision. Use
`git branch -a --contains <commit>` to see which local or fetched branches include that commit.
A cherry-picked or rewritten fix can have a different revision. Compare the
file contents before reimplementing it. For shared branches, merge the source
branch into the integration checkout so Git retains the relationship.

## Select the robot and mode

The shared delivery workflow uses two Products:

| Product | Role | Saved map required |
| --- | --- | --- |
| `map` | Build the live map and expose durable save | No |
| `nav` | Reload a selected map, localize, plan, and navigate | Yes |

Other declared Products are `teleop`, `teleop_avoid`, `explore`, `tracking`, and
`inspection`. A declared mode is not a field acceptance claim. Their
capabilities and process roles live in
[`config/system/`](../config/system/README.md); delivery boundaries live in
[Product scope](product.md).

Public environment values are exactly `real` and `sim`. A Product is
independent of the environment; ProductControl is the single entry that
resolves the selected mode, robot, and environment before starting anything.
Select the robot configuration under `config/robots/<vendor>/<model>/robot.yaml`.
It supplies geometry, devices, network interfaces, and calibration.
The examples use `doso/thunder_v4` in simulation and `unitree/go2` on a robot;
they do not establish qualification for every robot or narrow support to Go2.
Internal assembly and the execution snapshot need no separate operator action.

## Preview startup

Resolve the simulation startup plan before starting any processes:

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

`lt-control` serves the persistent operator Web/API entry on port `5050` and
the loopback lifecycle transport on `5051`. The Product Host serves runtime
HTTP on `5053`, as declared in `config/system/envs/real.yaml`. The entry streams
runtime HTTP, SSE and WebSockets to Host and keeps the Web and lifecycle APIs
available when the Product is stopped. Existing gRPC uses port `5052`.
CLI lifecycle readiness queries use the Host endpoint from the RunPlan directly.
Set the actual robot in `/etc/lingtu/control.env`:

```ini
LINGTU_ROBOT=unitree/go2
# Use only when this deployment includes the camera Product variant:
# LINGTU_CONTROL_VARIANT=camera
```

For an upgrade from a release where Host owns port `5050`, stop the old Product
through ProductControl while the robot is stationary before enabling this entry.
Generate a new RunPlan on the next start so Host uses its declared `5053` port.
After the release and Python runtime are installed:

```bash
sudo bash /opt/lingtu/current/scripts/deploy/thunder/install_catalog_service.sh control
sudo systemctl enable --now lt-control.service
curl http://127.0.0.1:5051/status
curl http://127.0.0.1:5050/api/v1/product-control
```

Open `http://<robot>:5050/` before starting a Product or after stopping one.
This starts the management entry. ProductControl starts the requested Product
when an operator submits a switch.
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
