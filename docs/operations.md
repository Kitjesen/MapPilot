# Operations

**Status:** Current field mapping, navigation, and recovery runbook
**Audience:** Field operators and robot maintainers
**Runs on:** Linux field releases and supported robot targets

This page covers an already installed robot: **build a map -> save and clean
it -> reload and localize -> navigate -> stop or continue after intervention**.
For first installation, read [Getting started](getting-started.md); release
packaging, installation, and rollback are owned by
[Deployment](../scripts/deploy/README.md). Product scope and acceptance are
owned by [Product scope](product.md) and [Testing](testing.md).

Use the actual RobotConfig throughout. The commands below use `unitree/go2` as
an example, not a claim that other profiles have passed field tests. Commands
run on the robot computer from the installed `/opt/lingtu/current` release.
Use the configured absolute `LINGTU_PYTHON` interpreter for Python commands.
For simulation, use [Simulation](simulation.md) instead of this Linux runbook.

## Before each session

Keep the robot stationary while switching modes. Check the current mode, map,
and release before starting; save any mapping session that must be retained
before a switch, restart, or shutdown:

```bash
bash /opt/lingtu/current/scripts/lingtu status --robot unitree/go2 --env real --json
```

There is no separate `contract` or `motion` preflight approval before ordinary
use. `lingtu up` starts the resident stack (`lt-stack.target`, with
`lt-host.service` defaulting to pure-Rust `lingtu_gateway` via
`LINGTU_GATEWAY_IMPL=rust`) and `RuntimeModeController` handles online mode and
map handover; navigation owns goal admission and motion gates.
Endpoint startup does not clear a stop or authorize motion.
The systemd Host probe uses `startup_state`, not aggregate data/motion readiness.
Generic status-file probes preserve `ready` and `status` as observations; they
do not infer initialization failure from runtime values such as `ready=false`
or `status=error`. File availability and configured freshness checks remain.
The ordinary systemd startup path does not run DDS sample-count probes. Map
activation and localization handover still use their owning lifecycle steps.

Use diagnostics when investigating a problem, not as a required startup step:

```bash
PYTHONPATH=/opt/lingtu/current/src "$LINGTU_PYTHON" -m diagnostics.field.dds_readiness --json
```

Use `diagnostics.field.dds_readiness` when sampling live bus traffic and
`diagnostics.field.runtime_evidence` to capture bounded Gateway/runtime
evidence. Neither tool acquires control or publishes motion. Engineering
acceptance remains in [Testing](testing.md#field-no-motion-order).

Choose reports by the question being investigated:

| Question | Source |
| --- | --- |
| Which Product and processes are running? | `lingtu status` |
| Why did a task stop or reject a target? | Navigation status and the native command result |
| Are services, files and communication available? | Optional `diagnostics.field.dds_readiness` and `diagnostics.field.runtime_evidence` reports |
| Does this release/platform meet acceptance criteria? | The explicit procedures in `docs/testing.md` |

In the diagnostic driver section, `ok` and `blockers` describe service/status
availability. `motion.connected`, `motion.ready` and `motion.control` preserve
the driver's report without recomputing motion permission. A successful service
report does not mean the robot can move. The full diagnostic inventory can
include services outside the selected Product; it is not a Product startup gate.

`lingtu.control` owns `up`, `mode`, `status`, and `down`. Web submits the
same mode and lifecycle requests via `RuntimeModeController`; `systemctl` and
`journalctl` are diagnostic tools, not an alternative startup sequence.

### Navigation health issue codes

`GET /api/v1/health` and `GET /api/v1/metrics` expose motion-affecting
navigation issues with a stable `code`, `impact`, `severity`, and `reason`.
Diagnostic-only observations are returned in `advisories`. The impact describes
the runtime consequence and keeps diagnostic observations separate from motion
gates.

| Code | Situation | Impact | Runtime consequence |
| --- | --- | --- | --- |
| `21001` | `motion_update_over_period`: latest async obstacle job exceeded control period | `diagnostic_only` | Keeps existing snapshot; inspect overrun and input freshness |
| `21002` | `motion_processing_failed`: obstacle worker frame failed | `motion_degrading` | Reuses prior snapshot; input gate holds zero once stale |
| `21101` | `consecutive_deadline_misses`: consecutive control-loop overruns | `motion_degrading` | Emits loop warning without triggering E-stop alone |
| `21102` | `deadline_miss_ratio_high`: rolling overrun ratio exceeded limit | `motion_degrading` | Admission or recovery checks may reject the current window |
| `21103` | `p95_utilization_high`: control-loop P95 utilization exceeded limit | `motion_degrading` | Inspect control thread work and CPU contention |
| `21104` | `control_loop_unhealthy`: control-loop fault with unspecified cause | `motion_degrading` | Check native timing history and raw `reason` |
| `21201` | `input_gate_not_ready`: navigation input missing, stale, or invalid | `motion_hold` | Final output holds zero until inputs recover |
| `21301` | `resume_required`: takeover or recovery confirmation incomplete | `motion_hold` | Complete the active recovery transaction before continuing |
| `21401` | `estop_latched`: software E-stop latched | `motion_blocking` | Blocks new motion until E-stop release completes |
| `22001` | `battery_low`: battery below return threshold (`<= 25%`) | `mission_preempt` | Pause or end mission and return to charge |
| `22002` | `battery_critical`: battery critically low (`<= 12%`) | `motion_blocking` | Blocks autonomous tasks; stop safely and charge |
| `22101` | `motor_temp_high`: peak motor temperature high (`>= 70 °C`) | `motion_degrading` | Reduce load or pause to cool |
| `22102` | `motor_temp_critical`: peak motor temperature critical (`>= 85 °C`) | `motion_blocking` | Stop, sit down, and cool immediately |
| `23001` | `disk_space_low`: data/recording free space low (`< min(10 GiB, 20%)`) | `diagnostic_only` | Clean or archive old recordings before disk fills |
| `23002` | `disk_space_critical`: data/recording free space critical (`< min(6 GiB, 15%)`) | `motion_degrading` | Free disk space immediately to prevent write failures |
| `24001` | `driver_hw_estop`: chassis hardware E-stop active | `motion_blocking` | Reset hardware E-stop and verify stance before moving |
| `24002` | `driver_tilt_fault`: body roll/pitch limit exceeded | `motion_blocking` | Verify clearance before posture recovery |
| `24003` | `driver_critical_fault`: chassis critical hardware fault | `motion_blocking` | Diagnose and clear hardware fault before moving |
| `25001` | `runtime_drift_detected`: resident daemon state drifted or restarted | `motion_hold` | Wait for reconciler convergence or call `/api/v1/mode/reconcile` |
| `25002` | `runtime_reconcile_failed`: automatic state reconciliation failed | `motion_degrading` | Check reconciler error and service logs before resuming |

`motion_update_last` is a completed worker-job duration. It is not the current
control-thread work duration and it does not directly set `overrun_ms`. A slow
worker result becomes a motion concern when the resulting obstacle or collision
input also becomes stale. The control loop health fields and the input gate are
therefore reported as separate issues.
Native release packaging uses `scripts/deploy/package_native_release.sh`; see
[Deployment](../scripts/deploy/README.md) for matching target build inputs.

## Build, save, and reload a map

### 1. Start mapping

In the Scene floating controls, choose **开始建图**, or use:

```bash
bash /opt/lingtu/current/scripts/lingtu mode map
bash /opt/lingtu/current/scripts/lingtu status --robot unitree/go2 --env real --json
```

Wait for mapping readiness before moving. Open **遥控** in the Scene controls
to collect the area; **累计地图** shows the scans collected in this session.
Mapping uses direct checked teleoperation, so the operator must actively avoid
obstacles. It is not autonomous navigation around the room.

### 2. Save and inspect

Stop manual input, keep the robot stationary, and use **保存地图**. Choose a
name that does not overwrite a map needed by an active session. The default
**保存点云后自动后台处理** first archives the point cloud, then processes it in the
background. Clear the checkbox to defer processing until **开始处理** is clicked.
`source_saved=true` confirms the archive; `SUCCEEDED` confirms the processed map
was committed. An accepted request alone confirms neither. Keep the capture
session running until the archive is confirmed; do not power off during file
writes. Saving does not activate a map.

The save transaction processes source data, builds navigation artifacts
(including `.nav/` navigation graph cache), validates them, and commits the saved version. Dynamic
object cleanup is configured inside that transaction; there is no separate Web
**清理地图** action. Check the save result's cleanup summary: missing trajectory
data, an unavailable tool, or a cleanup failure can leave this step skipped or
failed even when non-required cleanup allows the save to succeed. Do not treat
`SUCCEEDED` as proof that all dynamic objects were removed.

Use **保存记录** to find previous saves after refreshing the page, inspect their
stage/reason, download the archived PCD, or explicitly process/retry/cancel a task.
Processing failure preserves the archive. Successful tasks also retain it;
archives are separate from loadable maps. File names, pre-cleaning
backups and retry retention belong to [Maps](../src/kernels/maps/README.md).

Use **查看完整地图** or **已存地图** to inspect the result. Cropping or editing a
saved map is a separate maintenance operation and can invalidate derived
navigation artifacts; rebuild and check readiness before using it. It is not
an extra required step after every save. Map processing details belong to
[Maps](../src/kernels/maps/README.md).

The saved artifact is the input for subsequent localization and planning.
Display height filtering and layer visibility do not change that artifact or
the planner's three-dimensional map. Preserve the saved source data when
investigating a gap; a visually empty patch is not evidence that it is free.

### 3. Load for navigation

In **已存地图**, check that the selected map shows **导航数据齐全** and has no
activation blocker, then choose **使用此地图导航**, or switch explicitly:

```bash
bash /opt/lingtu/current/scripts/lingtu mode nav --map MAP_NAME
bash /opt/lingtu/current/scripts/lingtu status --robot unitree/go2 --env real --json
```

Use the exact saved-map name. Loading ends the current mapping session; save
recent scans first. Wait for that map to be active, a valid map-frame robot
pose, fresh localization, and navigation readiness before selecting a goal.
Loading a saved point cloud for display is not this activation step.

The switch dialog can use automatic localization or a specified map-frame
initial pose (`x/y/z/yaw`). If the automatic result is unavailable or incorrect,
keep the robot stationary and use the supported initial-pose or global
relocalization controls before sending a goal. A seed helps localization; it
is not a substitute for a confirmed pose.

An active map cannot be overwritten, deleted, renamed, or rebuilt. Save a new
map or switch away before modifying the old one. After a reboot, select the
saved map explicitly and repeat the readiness checks; an old display or
in-memory pose is not a newly localized session.

## Navigate

**单点** keeps one draft destination. Each click replaces the draft and
automatically previews a path; check the path and click **开始导航** to submit
motion. **同层选点** uses the current body height. For a different three-dimensional
surface, choose **三维表面** or hold Alt while clicking, then check the target
height. A preview does not move the robot or prove that it will arrive.

**连续点** appends numbered points in click order. Reorder or delete points
before starting; use at least two points, or choose **单点** for one destination.
The connector shows edit order, not a planned route. **开始路线** saves the
current route snapshot and starts one native task; navigation plans each leg
when it becomes current. Web does not submit the next point itself. The active
map identity binds the draft, and changing maps clears it. An executing route
snapshot is read-only.

Use task status for progress, arrival, and the final outcome. Start, pause,
resume, and cancellation acknowledgements mean that a request was accepted;
wait for the corresponding robot state. The task card provides **暂停**,
**继续导航**, and cancellation for a single navigation task; the continuous
route card provides its own **暂停**, **恢复**, and **取消路线** controls.

When a mode switch requires a stop, the Gateway waits for `navd` to report
`motion_stop_evidence.state = CONFIRMED` for that STOP's `request_id` before
reconfiguring the map or localization service. If confirmation times out,
check the navigation status file and the driver's zero-output feedback before
retrying. This confirms driver output. Physical rest requires separate motion
feedback from the robot.

Configured motion budgets live in [`config/system/settings/limits.yaml`](../config/system/settings/limits.yaml)
and [`config/system/products/nav.yaml`](../config/system/products/nav.yaml) (inspect live
effective bounds via `lingtu status` rather than assuming defaults):

- Shared base (`limits.yaml`): `1.0 m/s` per X/Y axis (`sqrt(2) ≈ 1.414 m/s`
  norm budget), `0.5 m/s²` ordinary translation acceleration, `4.0 rad/s²` yaw
  acceleration, `4.0 m/s²` configured braking deceleration.
- `nav` mode (`products/nav.yaml`): `1.0 m/s` max speed, `0.75 m/s²` translation
  acceleration, `1.0 rad/s` max yaw rate.
- Recovery (`recovery.yaml` / `navd/config.rs`): `0.50 m/s` translation and
  `0.85 rad/s` rotation.

These are configured command/trajectory bounds, not measured physical stopping
distances; hardware driver limits remain in RobotConfig.

### Manual takeover during navigation

Open **人工接管** from the fixed toolbar at the top right of the Scene map
while `nav` mode is active (labelled **遥控** in teleop/mapping modes; remains
available when the top-left dock is collapsed). Select **遥控限速** inside the
bar before moving (turning capped at `1.0 rad/s`).

**Current `navd` authority behavior** (see [`docs/architecture.md`](architecture.md#motion-authority)):
opening the panel and claiming operator authority immediately enters
`operator_takeover` (publishing zero until deadman input). Holding stops motion
while retaining the lease. Releasing the source or letting the lease expire
ends `operator_takeover` and allows `navd` to replan/continue an unpaused
autonomous goal — click **暂停**, **取消任务**, or **停止** explicitly if you
want autonomy to remain stopped after closing takeover.

For **键盘**, hold W/S to move forward/back, A/D to move sideways, or Q/E to
turn. Shift requests slower motion; Space holds and Esc exits the panel. Fresh
input is required after focus returns; an old held key is not replayed.

The input selector chooses **键盘** or **手柄**; they cannot send commands at the
same time. For a USB/Bluetooth gamepad connected to the browser computer, select
the device, release L1/LB and center its sticks first. Hold **L1/LB** while using
the left stick for forward/lateral movement and the right stick for turning.
Release the shoulder button or center the sticks to hold. A disconnected
gamepad, hidden page, lost focus, or input-mode change clears the previous
intent. Restore focus, release L1/LB and center the sticks before moving again.
The existing speed selector and native final motion limits still apply.

Only the browser's `standard` gamepad mapping is supported; an unknown layout is
shown as unavailable rather than assigned guessed controls. Browser permission
and device support must be checked on the operator computer. Local callback
tests do not establish compatibility with a physical gamepad or field motion.

Go2's factory handheld remote is a separate vendor control path. It is not yet
routed through this panel or the native operator-input protocol. Its supported
handoff requires disabling competing firmware joystick motion while preserving
the intended stop behavior and obtaining usable remote input after that change.
See the [driver control boundary](../src/drivers/real/README.md).
Do not treat factory motion outside LingTu as a tested navigation takeover.

## Stop and recovery

Choose the action for the situation; stopping motion and shutting down the
Product are different operations:

| Action | Effect and next step |
| --- | --- |
| Task **暂停** | Retains the task. Wait for paused/stop confirmation; **继续导航** resumes the single navigation task. |
| Exit manual input (`RELEASE`) | Releases the manual authority lease and ends `operator_takeover`. Current `navd` replans/continues an unpaused goal unless explicit **暂停** (`PAUSE`), **取消** (`CANCEL`), or **停止** (`ESTOP`) was issued. |
| **解除控制暂停** (`RESUME_AUTONOMY`) | Clears `operator` authority / control hold after confirmation. Current `navd` resumes any unpaused goal (explicitly paused tasks still require **继续导航**). |
| Cancel the task | Requests a terminal cancellation. Wait for the final cancelled state and stop confirmation. |
| Web **停止** or SDK `stop` | Requests software emergency stop. **解除急停** releases its latch only after confirmation; it does not replay the old task. |
| ProductControl `down` | Stops the resident stack and its managed processes. Save needed mapping data first. |

For emergency stop without changing the Product, or to end the session:

```bash
PYTHONPATH=/opt/lingtu/current/src "$LINGTU_PYTHON" -m lingtu.sdk.cli --host 127.0.0.1 --port 5050 stop
bash /opt/lingtu/current/scripts/lingtu down --robot unitree/go2 --env real
```

Confirm terminal zero output and driver acknowledgement, and check the robot's
physical motion before treating it as stopped. A `HELD` command or a successful
request alone does not confirm physical settling. Use task pause/cancel for normal task control;
ending a completed task does not require shutting down the whole Product.

If a mode switch fails, inspect `/api/v1/mode` and `lingtu status` first;
`RuntimeModeController` falls back safely to stationary `teleop_avoid`. Do not
guess by restarting individual systemd units.

If navigation reports `motion.permission=HELD` with
`localization_not_tracking`, the robot is withholding autonomous commands while
saved-map localization recovers. Local escape motion also waits for valid
localization. Check the current motion observation separately from
`motion.stop_confirmation`: a confirmed stop command alone does not prove
physical settling. Inspect the
current task before deciding whether continuation or a new goal is needed;
task resume does not repair missing localization. If recovery does not restore
a valid pose, inspect `/api/v1/localization/status`, verify the active map and
robot position, and use the existing relocalization interface. Do not repeatedly
submit the same goal or raise correction limits to hide the problem.

## App closure and reconnection

The robot owns motion and task execution. A client can disappear without sending
a final message. The following behavior applies to App closure, backgrounding,
power loss and network loss.

| Situation | Robot behavior | Reconnection behavior |
| --- | --- | --- |
| Active manual control disappears | Native sample freshness expires and the operator lease is reclaimed. In current `navd`, lease expiry clears `operator_takeover`; send explicit Pause/Cancel/E-stop if an autonomous task must stay paused after disconnect. | Previous stick and key input is cleared. New physical input is required. |
| A viewer closes during autonomous navigation or inspection | The robot retains the task and continues normal execution and safety checks. | Read current robot and task status. Opening the interface sends no task-start command. |
| A task was explicitly paused before disconnect | The autonomous task remains paused. | Explicit task resume continues the retained task. |
| A mode-switch request was accepted before the App closed | `RuntimeModeController` completes or falls back to `teleop_avoid` independently of the client. | Query `/api/v1/mode` or `lingtu status` before retrying. |
| The previous request cannot be found | Reconnecting does not resubmit the request. | Read current state first. |
| The user explicitly pauses, cancels or stops | Execute the selected operation and retain its outcome. | Restore actual task, mode, and stop state. |

On connection, the Web selects the workspace for the robot's current Product.
An explicit saved-map or workspace link takes precedence on initial connection.
An old successful receipt does not select a workspace for an obsolete Product.
Subsequent polls of the same Product session leave the user's workspace choice
alone. The existing native timeouts and leases determine manual input expiry.

Full stack shutdown (`lingtu down`) stops the resident Host and Gateway on port
`5050` together with the managed native services. While the stack is running,
runtime mode switches happen online through `/api/v1/mode` without stopping
the Web/API entry. Starting the stack again with `lingtu up` restores the
default `teleop_avoid` mode and Web subscriptions. Unexpected disconnections
retain the existing reconnect behavior. An SDK or CLI can enter navigation with
a known saved-map name via `lingtu mode nav --map MAP_NAME` or `POST /api/v1/mode/switch`.
Local tests cover manual input expiry, passive
disconnects, retained operation results and workspace restoration. Forced App
termination and network loss still require platform-level validation.

## Web mapping and navigation switches

Web mode switching runs directly on the persistent Host/Gateway (`lt-host.service`)
on port `5050` through `/api/v1/mode`, configured at
[first installation](getting-started.md#enable-web-mode-switching).
`RuntimeModeController` executes online mode switches (`GET /api/v1/mode`,
`POST /api/v1/mode/switch`, `POST /api/v1/mode/stop`) and preserves motion-safety
gates, while the native navigation/driver chain owns motion checks.
After a disconnect, query the retained request ID or current mode status before
retrying. Receipts in `/run/lingtu` do not survive a reboot.

## No-motion diagnosis

These checks can reveal a wrong release, missing device, stale stream, map
identity mismatch, or an unready process without requesting motion:

```bash
bash /opt/lingtu/current/scripts/lingtu status --robot unitree/go2 --env real --json
PYTHONPATH=/opt/lingtu/current/src "$LINGTU_PYTHON" -m diagnostics.field.runtime_evidence \
  --duration-sec 20 --json
```

Use the status report to choose relevant logs, for example:

```bash
journalctl -u lt-slam.service -n 80 --no-pager
journalctl -u lt-nav.service -n 80 --no-pager
journalctl -u lt-driver.service -n 80 --no-pager
```

The selected mode and profile declare the required services. For service owners
and native dataflow, use [Runtime](runtime.md); do not start or restart
individual services to bypass a failed mode switch.

## Recording and replay

In Web, open **操作 → 数据流与录制** (**实时 / 录制 / 历史回看**) to inspect live
stream rates/video, start/stop capture sessions, export TAR archives, or scrub
saved timelines and A/B comparisons (read-only; historical media is labelled
**录制回看 · 非实时**). An always-on **黑匣子** (blackbox, disabled via
`LINGTU_BLACKBOX_ENABLED=0`) retains rolling `nav-debug-v1` windows and
auto-saves `incident_<UTC>_<kind>` snapshots on nav/E-stop/driver/SLAM faults;
click **保存刚才** to capture the last 2 minutes. Full stream catalog, depth
codec, and MCAP format details live in
[`src/kernels/recording/README.md`](../src/kernels/recording/README.md#always-on-blackbox).

For terminal operation, record native DDS without a camera, then inspect or
dry-run the result:

```bash
/opt/lingtu/current/bin/lingtu_recorder topics --json
/opt/lingtu/current/bin/lingtu_recorder record \
  --output-dir SESSION_DIR --dds on --camera off \
  --dds-topic /imu/raw --dds-topic /lidar/raw_frame \
  --dds-topic /robot/joint_states --dds-topic /slam/odometry
/opt/lingtu/current/bin/lingtu_recorder status SESSION_DIR
/opt/lingtu/current/bin/lingtu_dds_player --info SESSION_DIR/dds/sensors.mcap --json
/opt/lingtu/current/bin/lingtu_dds_player \
  SESSION_DIR/dds/sensors.mcap --dry-run --json
```

Load the installed native command environment once in an operator shell, then
use the short command:

```bash
source /opt/lingtu/current/scripts/deploy/thunder/runtime-env.sh
ltplay SESSION_DIR
ltplay SESSION_ID -r 2
ltplay --info SESSION_DIR --json
ltplay --series SESSION_DIR --topic /robot/joint_states \
  --field 'position_rad[0]' --start 0 --end 5 --max-points 2000 --json
```

`ltplay` accepts a session directory, MCAP file or bare session ID. Bare IDs use
`LINGTU_RECORDING_ROOT` or `~/data/lingtu/recordings`. The default remains
isolated domain 84 and rate 1. When raw IMU/LiDAR inputs are present, the short
entry replays those inputs by default; otherwise it replays recorded sensor
streams for inspection. Explicit `--topic` overrides this choice, for example
`ltplay SESSION_DIR --topic /robot/joint_states`. The established
`lingtu_dds_player` retains its prior default selection. The two names compile
the same player implementation.

Recording does not authorize motion. Recording and replay provide evidence;
neither owns Product lifecycle. Web's offline check does not launch timed
playback or fully decode the semantic fields of every message. The native
player republishes selected sensor streams; commands, task requests and motion
mode switches are record-only. Configure downstream consumers for the replay
domain and recorded timestamps. Web's numeric timeline is a read-only viewer;
automatic replacement of live Product inputs is separate from this interface.

DDS recordings use MCAP profile `lingtu.dds.v1`; the final
`.mcap` is published only after clean closure, while an interrupted session
keeps its temporary file for inspection. Implementation details live in
[`src/kernels/recording/README.md`](../src/kernels/recording/README.md).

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

For supervised motion and evidence collection, follow
[Testing](testing.md#supervised-motion). Native navigation retains final motion
arbitration and the driver is the only hardware command writer. A source or
simulation pass does not establish that the installed release has passed on
the current robot, map, or route.
