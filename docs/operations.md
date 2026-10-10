# Operations

**Status:** Current deployment, release, and robot operations guide
**Audience:** Release engineers, field operators, and robot maintainers
**Runs on:** Linux field releases and supported robot targets

ProductControl owns `switch`, `status`, and `stop`. The primary operating path
is mapping -> durable map save -> saved-map localization -> autonomous
navigation -> safe stop. Use the actual RobotConfig for the deployed platform;
the examples use Go2 without narrowing product support to that robot.
The operator lifecycle is the single `switch / status / stop` path; individual
services are diagnostics only.

Go2-specific network and handoff details live in
[Go2/NX operations](operations/go2-offline-mapping.md).

## Production layout

```text
/opt/lingtu/
  current -> releases/<version>/
  releases/<version>/{bin,lib,etc/lingtu,share/lingtu}
  config/
  logs/

/var/lib/lingtu/maps/
```

Services execute from `/opt/lingtu/current`. Mutable machine configuration,
credentials, logs, and saved maps stay outside the immutable release.

## Build, package, install

Build and package on a Linux host with the target toolchain:

```bash
LINGTU_DRIVER_BACKEND=go2 make build BUILD_TYPE=Release
bash scripts/deploy/package_native_release.sh vX.Y.Z dist
```

Use `LINGTU_DRIVER_BACKEND=doso` for Thunder. Transfer, extract, and install the
package on the target:

```bash
sudo bash /tmp/lingtu-X.Y.Z-aarch64-native-release/install_nav.sh
```

The installer stages a versioned release, switches `current`, and rolls back on
failure. Exact packaging, catalog installation, and rollout requirements are
owned by [`scripts/deploy/README.md`](../scripts/deploy/README.md).

## Install and activate

On the first installation, configure the Python runtime and install the unit
catalog before switching a Product:

```bash
export LINGTU_PYTHON=/ABSOLUTE/PATH/TO/LINGTU_VENV/bin/python
bash /opt/lingtu/current/scripts/deploy/thunder/install_services.sh field-cpp
bash /opt/lingtu/current/scripts/lingtu \
  switch map --robot unitree/go2 --env real
```

The installer may reapply an already active Product through ProductControl. Do
not replace that transaction with a hand-written `systemctl start` sequence.

## Canonical-layout transition

The temporary dual-layout release sequence and its rollback window are defined
in [`scripts/deploy/README.md`](../scripts/deploy/README.md).
Current units execute the canonical install tree; legacy copies exist only for
the documented transition.

## Product operations

Use one robot and environment throughout the workflow:

```bash
# 1. Start mapping and confirm the resolved Product is current.
bash scripts/lingtu switch map --robot unitree/go2 --env real
bash scripts/lingtu status --robot unitree/go2 --env real --json

# 2. After the durable save succeeds, activate that exact map for localization.
bash scripts/lingtu switch nav --robot unitree/go2 --env real --map MAP_NAME
bash scripts/lingtu status --robot unitree/go2 --env real --json

# 3. Activate emergency stop without replacing the Product.
python -m lingtu.sdk.cli --host 127.0.0.1 --port 5050 stop

# 4. End the Product through the lifecycle owner.
bash scripts/lingtu stop --robot unitree/go2 --env real
```

Save the map through the Web mapping control or the Gateway SDK. A save request
is only admission; wait for the durable operation state `SUCCEEDED`, then verify
that the saved map appears with its exact identity. The `nav` switch must reload
that identity and reach valid localization and navigation readiness before an
operator submits a goal. A goal acknowledgement is not arrival evidence.

The Scene navigation control has two target-entry modes. **单点** keeps one
target draft; each click replaces the previous draft and automatically previews
its path. The operator checks that path and clicks **开始导航** to submit the
goal. Planning and failure feedback stay beside that action, while coordinates,
speed, and arrival tolerance are available in details. **连续点** appends numbered points to a local route
draft in click order. The operator may move points up or down, delete one, or
clear the draft. A continuous route requires at least two points; use **单点**
for one destination. The draft is bound to the active map ID and content epoch,
so a map identity change clears it instead of submitting points in the wrong map.
The numbered connector between draft points shows edit order, not a planned
path. Continuous mode does not preview every leg before start. The native
executor plans each leg when that point becomes current.

Scene has no separate route-save action. The first **开始路线** after creating
or editing a draft saves one persistent route snapshot and starts it as one
native inspection task. A later start of the unchanged draft may reuse that
saved revision. One `task_id` covers the complete ordered route. Native
navigation advances between points; Web does not submit the next point itself.
The single-target speed selector does not set route speed; continuous execution
uses the active runtime's path-following limit. Pause, resume, and cancel
address that same task. The start response only acknowledges admission; use the
task status to confirm progress and the terminal result. An executing route
snapshot is read-only. This workflow still requires the validation level
appropriate to the target platform; its presence in Web does not constitute
MuJoCo or field-motion acceptance.

ProductControl stops conflicting motion, stages map/session state, starts the
resolved runtime in dependency order, checks readiness, and commits only on
success. The execution snapshot used for that transaction is internal.
Native processes remain observable with `systemctl` and `journalctl`, but those
tools do not own Product startup or rollback.

### Stop and recovery

Use `stop` after a completed task, an operator cancellation, or any uncertain
state. Confirm that status no longer reports an active Product and that the
driver has acknowledged terminal zero before treating the robot as stopped.

If a switch fails, inspect ProductControl's report and current status first. It
either restores the previous committed Product or leaves no committed Product;
do not guess by starting individual units. After a reboot or service restart,
run the no-motion checks again and select the saved map explicitly. Never rely
on an old in-memory map or localization state.

If navigation reports `motion.permission=HELD` with
`localization_not_tracking`, the robot is withholding autonomous commands while
saved-map localization recovers. Local escape motion also waits for valid
localization. Check `motion.stop_confirmation` for physical stop evidence; a
held command alone does not prove that the robot has stopped. The active task
can still be cancelled. Task resume does not repair this localization hold.

Executing external navigation goals allow 30 seconds for localization recovery. Recovery
before that deadline resumes checked execution; otherwise the goal ends with
`localization_recovery_timeout:<initial blocker>` after stop confirmation. New
goals remain blocked until localization is valid. If automatic recovery keeps
failing, inspect `/api/v1/localization/status` and verify the active map and
robot pose before using the existing relocalization interface. Do not repeatedly
resubmit a navigation goal or raise correction limits to clear the symptom.

## Web mapping and navigation switches

The operator flow is **Start mapping -> accumulate map -> save map -> use this
map for navigation**. Loading a map ends the mapping session, so save recent
scans before confirming. The Web control submits lifecycle requests; it does
not bypass localization, planner, collision, or motion gates.

The optional loopback transport is `lt-control.service`. Configure its fixed
robot in `/etc/lingtu/control.env`:

```ini
LINGTU_ROBOT=unitree/go2
# Optional for deployments that explicitly include the camera variant:
# LINGTU_CONTROL_VARIANT=camera
```

Install and inspect it without switching a Product:

```bash
sudo bash /opt/lingtu/current/scripts/deploy/thunder/install_catalog_service.sh control
sudo systemctl enable --now lt-control.service
curl http://127.0.0.1:5051/status
```

Gateway forwards the Product-control routes; the service listens on loopback.
After a disconnect, query the retained request ID before retrying. An interrupted
request requires a fresh status check. Receipts in `/run/lingtu` do not survive
a reboot.

## Service roles

The selected Product and environment declare the required units. `lt-lidar`, `lt-slam`, `lt-maps`,
`lt-terrain`, `lt-nav`, and `lt-driver` own the native sensor-to-motion chain;
`lt-host` owns Gateway and managed Python modules. `lt-control` is an optional
transport, not a Product process. See
[`src/lingtu/README.md`](../src/lingtu/README.md) for lifecycle ownership and
[`src/README.md`](../src/README.md) for component owners.
这些服务可按各自角色独立观测，但当前 RunPlan 与 ProductControl 统一拥有；
RunPlan 只是内部运行快照，不是操作入口；
不要绕过 ProductControl 单独启动、重启或切换 Product。

## No-motion diagnosis

These checks can reveal a wrong release, missing device, stale stream, map
identity mismatch, or an unready process without requesting motion:

```bash
bash scripts/lingtu status --robot unitree/go2 --env real --json
PYTHONPATH=src python -m diagnostics.field.doctor --non-motion --json --strict
PYTHONPATH=src python -m diagnostics.field.soak \
  --duration 120 --interval 2 --json --strict
```

Use the status report to choose relevant logs, for example:

```bash
journalctl -u lt-slam.service -n 80 --no-pager
journalctl -u lt-nav.service -n 80 --no-pager
journalctl -u lt-driver.service -n 80 --no-pager
```

For saved-map navigation, `TRACKING` alone is insufficient. Verify exact map
identity, valid `map -> odom`, fresh odometry, navigation readiness, zero
barriers, and driver state.

## Recording and replay

Record native DDS without a camera, then inspect or dry-run the result:

```bash
/opt/lingtu/current/bin/lingtu_recorder record \
  --output-dir SESSION_DIR --dds on --camera off
/opt/lingtu/current/bin/lingtu_recorder status
/opt/lingtu/current/bin/lingtu_dds_player SESSION_DIR/dds/sensors.mcap --info
/opt/lingtu/current/bin/lingtu_dds_player \
  SESSION_DIR/dds/sensors.mcap --dry-run
```

Recording does not authorize motion. Recording and replay provide evidence;
neither owns Product lifecycle. DDS recordings use MCAP profile `lingtu.dds.v1`; the final
`.mcap` is published only after clean closure, while an interrupted session
keeps its temporary file for inspection. Implementation details live in
[`src/native/recording/README.md`](../src/native/recording/README.md).

## Robot and credential boundaries

Addresses, interfaces, devices, geometry, and calibration come from RobotConfig
and machine configuration. Preserve these boundaries for every supported robot.
Never store credentials in documentation, Product YAML, or release defaults.

## Go2 connection and debug records

Current Go2 connection topology, SSH paths, calibration status, and dated field
evidence live with the robot profile and field handoff:

- [Go2 RobotConfig notes](../config/robots/unitree/go2/README.md)
- [Go2/NX operations](operations/go2-offline-mapping.md)

The dated records in `docs/operations/` preserve operational context. They are
not current operating instructions or proof that this release passed field
motion acceptance; the Go2/NX handoff is their index.

## MuJoCo SCAN clock debugging status

SCAN implementation notes and simulation-specific acceptance commands live in
[`src/nav/cpp/planning/local/scan/README.md`](../src/nav/cpp/planning/local/scan/README.md)
and [`sim/scripts/README.md`](../sim/scripts/README.md). Dated simulation results
do not belong in the field runbook and do not constitute field evidence.

## Motion boundary

Field motion is a separately supervised action after no-motion gates pass.
Gateway, Web, MCP, and semantic code submit intent; native navigation retains
final arbitration, and `lingtu-driver` is the only hardware command writer.
Stop evidence requires terminal zero output and driver acknowledgement. Follow
[Testing](./testing.md) before any motion-capable procedure.

## 动态避障的运动证据采集

The read-only evidence collector and its output semantics are maintained with
the diagnostics tools. Run it only alongside an already authorized field test:

```powershell
python tools/diagnostics/navigation_motion_evidence.py --platform go2-nx --url http://127.0.0.1:15052 --seconds 30 --output build/dynamic-avoidance-run-01
```

Use a new output directory. The collector does not request control or submit a
goal; driver acknowledgement alone does not prove physical motion or clearance.

## 导航控制周期与后台点云处理

`navd` owns the control deadline and final arbitration. Background motion-cloud
processing keeps only the newest pending frame and cannot reintroduce results
from an older map or coordinate epoch. Inspect `control_loop_health.work_ms` for
the main loop and the separate `timing_ms` fields for background work. A 20 Hz
simulation result cannot qualify the 100 Hz field configuration.
