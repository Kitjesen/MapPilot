# API

**Status:** Current generated interface reference
**Audience:** SDK, Web, MCP, Gateway, and integration developers
**Runs on:** One LingTu Host in `env=real` or `env=sim`

This file combines the maintained integration contract with inventories
generated from source. Do not hand-edit the method or route tables; run
`python tools/docs/extract_api_docs.py`.

## Conversation search and live text (2026-11-12)

`GET /api/v1/agent/conversations/search?q=text&archived=false` searches user and
assistant message bodies in the selected archive view. `q` is 1–200 characters
(whitespace-only queries return no results). The response is `{results: [...]}`
with at most 30 matches, each containing `conversation_id`, `title`, `message_id`,
`seq`, `role` and a plain-text `snippet`. Tool output and model-internal records
are excluded. Selecting a match reads existing history; it never submits a turn.

The existing `agent_message` SSE event retains the persisted message identity:
`conversation_id`, `id`, `turn_id`, `seq`, `revision`, `role`, `text`, `kind`,
`created_at` and `metadata`. Streaming assistant messages use
`metadata.status="streaming"`; each event contains the complete text accumulated
for that message, not an append-only fragment. Later revisions replace earlier
ones. Final/cancelled/failed state comes from the persisted turn and message;
GET snapshots remain the recovery source after missing events or reconnecting.
This does not introduce a second task owner or replay accepted requests.

A generated plan is an assistant message with `kind="plan"` and
`metadata.plan={title, summary?, steps:[{title, detail?}]}` (1–12 steps).
`text` retains the full draft Markdown for copying, export, search and sharing.
A completed plan turn means draft generation ended; it does not execute or
approve steps and carries no execution-state or permission fields.

`POST /api/v1/agent/conversations/{id}/fork` accepts `{message_id}` for a
terminal assistant reply and returns the new conversation metadata (HTTP 201).
The new conversation contains public user/assistant history and uploaded
attachments through that reply, excluding unfinished or later turns. Its
optional `forked_from` metadata contains `conversation_id`, `message_id`,
`title` and `seq`. It has no copied run, queue, pending approval or share link.
Forking does not submit a model request, replay tools or restore physical state.
The source conversation, including its draft and active work, is unchanged.

Map and selection context keep the existing `map_context` submission contract.
The composer exposes inclusion controls; an accepted request keeps its original
context on retry, even if the map, selection or draft controls subsequently change.

## Robot observation tools (2026-11-12)

`GET /api/v1/robot/capabilities` describes the selected observation sources;
`GET /api/v1/robot/sensors/{sensor}` reads imu, joints, motors or voltages.
Configured sources are not proof of live data. Preserve source clocks and units.
`open_sensor_monitor(sensor)` opens an available sensor card, or `catalog` for
source discovery and browser display settings. It does not record or configure devices.
Joint/motor/voltage CSV exports contain browser polling samples; durable IMU
records and native DDS/MCAP capture retain their separate owners.
Conversation tools also expose camera snapshots, bounded LiDAR previews, native
navigation diagnostics and operator-approved Host Python analysis. Python is not
a security sandbox and is forbidden in read-only mode. See
[Decision README](../src/decision/README.md) and [Runtime](runtime.md) for adapter and execution semantics.

Live IMU monitoring uses `GET /api/v1/robot/imu/live?after=sequence`.
`/api/v1/robot/imu/records` starts or lists durable monitoring records;
`/{id}/stop`, `/{id}` and `/{id}/download?format=csv|jsonl` stop, review
and export exactly that record. Closing a browser does not stop recording.
These are adapter observations; native DDS MCAP capture remains separate.

## Navigation goal semantics (2026-11-08)

`navigation.go()` and `go_to_click()` accept keyword-only `z`, `task_id`,
`request_id`, `acceptance_radius_m`, `max_speed_mps` and `client_id`.
Ordinary navigation completes on XYZ position and does not execute a final-yaw
alignment. Existing SDK, HTTP and gRPC Pose yaw fields remain pose metadata;
passing zero or another yaw does not request an additional terminal turn.
Intermediate explicit pose-route headings and teleop angular commands retain
their movement semantics.

`navigation.pause(task_id)`, `resume(task_id)`, `cancel(task_id=...)` and
`set_speed_limit(task_id, max_speed_mps)` submit task-scoped commands. An accepted
receipt is admission only. Observe the task to confirm execution, pause or
cancellation; a client timeout neither cancels nor reissues movement.

## Integration boundaries

| Surface | Endpoint | Owner |
| --- | --- | --- |
| REST and SSE | `http://<host>:5050` | Gateway routes and projections |
| MCP | `http://<host>:8090/mcp` | `@skill` methods discovered in the Host |
| Python SDK/CLI | `lingtu-sdk` and `lingtu.sdk` | Typed client facade |
| C++ SDK | `sdk/cpp`, `LingTu::SDK` | C++17 facade over the shared Rust communication core |
| Rust SDK | `sdk/rust` | HTTP/JSON, binary downloads, SSE and WebSocket client |
| SDK live feeds and teleop | `ws://<host>:5050` or `wss://<host>:5050` | Gateway preview routes and native motion owner |
| Camera Web media | Scene and Console: WHEP, with JPEG WebSocket fallback | Native media endpoint or optional go2rtc; Gateway signalling |

`LingTuClient` and `AsyncLingTuClient` group operations into domain clients:
`navigation`, `map`, `tasks`, `observations`, and `system`. The historical
`localization` entry remains available for compatibility. Domain clients share
one Gateway address, credentials and request timeout. Await asynchronous
methods. Existing flat methods remain supported delegates. See the
[Python SDK guide](../src/lingtu/README.md#remote-python-sdk) for classes
and examples. Navigation cancellation and software emergency stop retain
their separate `navigation.cancel()` and `system.emergency_stop()` meanings.
Standalone installation, multi-language examples and public gRPC source are
documented in [SDK](../sdk/README.md). Python map methods include source
archiving/processing, reoptimization, OctoMap downloads, 3D no-go regions
and source/voxel editing. `robot.events()` subscribes to Gateway SSE.

Python and C++ expose `watch_cloud()`, `watch_scan()`, `watch_camera()` and
`teleop()`. Rust exposes the same routes through `websocket(channel, media_token)`
and `teleop(client_id)`. Python live sessions require the optional
`lingtu-sdk[websocket]` extra. HTTP, downloads and SSE use its standard library.
The camera Bearer viewer token is separate from the Gateway API key.

Each explicit teleop velocity sample requests and consumes a fresh input window.
Python and C++ call `move()` and Rust calls `move_once()`. The returned
`ingress_ack` preserves `stage=gateway_queue_accepted` and the separate
`final_cmd_vel_confirmed` and `motor_confirmed` evidence. `hold()` releases
the deadman. Closing a session lets the Gateway hold and release its owner.

Temporal memory accepts compatible query vectors through
`search_memory_embedding()`. Text `search_memory()` reports unsupported until
the backend declares a matching observation and text encoder. The temporal
store currently lacks model/checkpoint identity for historical vectors.

Gateway submits typed intent and projects runtime facts. It does not
own Product lifecycle, maps, planning, final motion, or hardware.

Camera signalling uses `GET /api/v1/webrtc/status`, `POST /api/v1/webrtc/whep`
and DELETE on the returned session `Location`. Status includes `backend`,
`ice_servers` and `rotation_degrees` from RobotConfig. Set `LINGTU_WEBRTC_URL`
to the full native WHEP URL (for example `http://127.0.0.1:9090/whep/endpoint`);
otherwise Gateway uses `LINGTU_GO2RTC_URL` (default `http://127.0.0.1:1984`).
`LINGTU_WEBRTC_ICE_SERVERS` is a JSON list in the browser RTCIceServer format.
It configures browser traversal; the selected media server also needs its own
reachable ICE candidates and TURN configuration. A signalling HTTP URL alone
does not make the video transport reachable. Gateway does not start the media
process, and never forwards encoded video. See [Runtime](runtime.md) and [Operations](operations.md).

Product lifecycle uses `lingtu` / `python -m lingtu.control`, not REST
service orchestration assembled by a client.
Web mode switches use the separate loopback ProductControl transport:
`GET /api/v1/product-control` returns current session/operation;
`POST /api/v1/product-control/switch` accepts `request_id`, `product`
(`map` or `nav`), `map_name` (required for nav), and
`expected_product_session_id` (empty only when no Product is running).
`GET /api/v1/product-control/operations/{request_id}` retrieves the receipt.
`POST /api/v1/product-control/stop` accepts `request_id` and the exact
`expected_product_session_id`, then runs the existing ProductControl stop.
SDK `system.product_status()`, `switch_product()`, `stop_product()` and `product_operation()`
use this transport. Keep the returned operation identity while a switch
restarts the Host, then query its retained result. The switch accepts the
expected current Product session and an optional map-frame initial pose.
A Product stop can also stop Gateway. Supply a stable request ID before
submission. A disconnected reply leaves the result unconfirmed. The
independent control service retains the result for lookup when Gateway
returns or through its local control transport.
Gateway only forwards these requests. A 202 response is admission, not
completion. Query until `succeeded`, `failed`, or `interrupted`; reconnects
must query the original ID, not create another switch. A successful switch
does not authorize robot motion. See [Operations](./operations.md#web-mapping-and-navigation-switches).
Python clients and CLI support an explicit HTTPS `base_url` / `--base-url`.
Certificate verification remains enabled for HTTPS and WSS. C++/Rust WSS
currently uses WebPKI roots and has no caller-supplied private CA option.
SDK `navigation.goal_status(request_id)` reconciles an uncertain goal reply.
`system.resume_motion()` releases native hold and preserves the original receipt.
Python `stop_recording(expected_session_id=...)`, C++ `stop_recording(session_id)`
and Rust `stop_recording_session(session_id)` carry native session matching.

External map integrations operate on the canonical map identity
`map_id + content_epoch` and maintained artifact contracts. They must
not invent version directories or bypass ProductControl activation.

Live-mapping saves are durable operations. A successful admission is not a completed
save: poll `GET /api/v1/maps/operations/{operation_id}` and inspect
`operation.state`. A client wait timeout or a lost status response leaves the
outcome unconfirmed; continue querying that operation instead of submitting
another save. A `SUCCEEDED` detail includes the available
`operation.processing.optimization` and `operation.processing.cleanup`
summaries (`performed`, `success`, `reason_code`). Optimization can successfully
skip when measurement constraints are insufficient, so save success does not
imply completed optimization or navigation readiness. Lightweight operation
lists omit these summaries; fetch the individual detail. A same-name save may
replace an inactive map; active-map changes are rejected. Saves do not activate
a map or switch Product.

`POST /api/v1/maps/operations/{operation_id}/reoptimize` with a new `request_id`
starts a separate operation from the archived scans. The response identifies
the new operation; `source_operation_id` points to the original save. Reuse the
same request ID after an uncertain submission. This explicitly realigns scans,
including captures already optimized online, and rebuilds navigation artifacts.
It requires a complete patch bundle and an inactive target map. Original scans
and the previous map remain available if processing fails. Unlike ordinary
saving, an optimization skip is not reported as successful reoptimization.

`GET /map/viewer?map=MAP_ID` returns a 307 redirect to `/?tab=map&map=MAP_ID`;
without `map` it opens the product map library. The redirect does not activate
a map or invoke ProductControl. The previous independent Gateway HTML viewer
is removed.

The library previews any saved map through `GET /api/v1/maps/{name}/pcd`,
which streams the original native artifact and returns `Cache-Control: no-store`.
`X-Lingtu-Map-Id`, `X-Lingtu-Content-Epoch`, and `X-Lingtu-Frame-Id` come from
the native artifact metadata. The viewer rejects missing or mismatched identity
and reloads after content-version, Product-session, or explicit refresh changes.
Preview neither changes the saved data nor activates the selected map.
The separate `/points` endpoint remains bound to the active live scene.

`GET /api/v1/maps/{name}/octomap` streams the saved full-probability
`octomap.ot` with the same artifact identity headers. Its occupied-voxel
display does not classify undrawn space as free or unknown.

## Active navigation task speed limit

`POST /api/v1/navigation/tasks/{task_id}/speed-limit` accepts the active control
owner's request. The body contains `client_id`, a distinct `request_id` and
`max_speed_mps`. An optional body `task_id` must match the route.

```json
{"client_id": "web", "request_id": "speed-1", "max_speed_mps": 0.3}
```

The native endpoint accepts a finite positive limit up to its configured
navigation maximum for the retained active task, including a paused task.
A task still awaiting its first route, an unrelated task and a completed task
return a rejection. A pending terminal transaction also rejects the update.

A 202 response includes the correlated native ACK with kind `10` and reason
`task_speed_limit_updated`. The route and task identity remain active, and an
in-flight global replan retains the latest limit. SCAN uses its existing speed
transition to generate the changed trajectory. The ACK confirms that the limit
was updated. Actual speed and tracking still come from runtime telemetry, so
`execution_confirmed` and `final_output_confirmed` remain false in this response.

## Saved point-cloud subset editing

`POST /api/v1/maps/{name}/save_as` forwards to native mapd's
`save_edited_source`. This synchronous source-edit operation is separate
from the live-mapping save-operation API above. Its JSON body contains:

| Field | Contract |
| --- | --- |
| `name` | New target map name, different from the source. |
| `expected_source_content_epoch` | Positive integer from the source artifact. |
| `operations` | Ordered list of subset edits, or empty to copy the source. |
| `operations[].operation` | `delete_inside` or `keep_inside`. |
| `operations[].bounds` | Finite map-frame `min_x`, `min_y`, `min_z`, `max_x`, `max_y`, `max_z`; each minimum must not exceed its maximum. Units: metres. |

All box faces are inclusive. Native mapd applies each operation to the
remaining complete source XYZ cloud; Web display sampling does not limit
the saved edit. It preserves retained coordinates without downsampling,
rejects an empty result, and leaves the source unchanged. A changed source
returns `source_epoch_mismatch`; reload before editing again. An existing
unrelated target returns `target_exists`.

Success returns the target `map_id`, new `content_epoch`, `source_map_id`,
`source_content_epoch`, `frame_id`, `point_count`, `removed_points`,
`saved_rays_preserved`, `build_options`, and `activation_ready=false`.
A complete measured-ray bundle (poses, patches, manifest, scan origin) is
retained unchanged; incomplete evidence and old derived artifacts are not
copied. Source save success does not mean the navigation artifacts exist.

If the save response is lost, keep the target name, source identity/epoch,
and exact ordered operations. Resubmit that identical request to confirm
the result. mapd returns the existing result with `replayed=true` only
while the target remains invalidated with reason `edited_source` and its
stored edit matches. It does not re-edit or overwrite that target. This
confirmation is checked before rereading the source, so later source
changes do not prevent confirmation of the saved snapshot. After rebuild
replaces the invalidated metadata, this request no longer confirms it;
inspect the target through the existing map queries instead.

Then call `POST /api/v1/maps/{target}/build_octomap` with the returned
`build_options` as its JSON body. Accepted option keys are `resolution`,
`frame_id`, `source_profile`, `data_source`, `slam_source`,
`localization_source`, and `mapping_source`. With no body, the builder
inherits the saved target metadata. A failed build leaves the source
available; retry the build rather than saving another copy. A successful
build commits a new content epoch, so reload the target artifact identity.
Neither operation activates the map; activation remains ProductControl's
responsibility. Deleting points does not establish observed free space,
ground support, route feasibility, or permission to move.

For a new navigation resolution, copy the source with `operations: []`
and build the target with the returned options and requested `resolution`.
The Web offers 0.05, 0.06, 0.10 and 0.20 m. The build uses the copied
source and available measured rays to rebuild the navigation OctoMap.
The response includes `resolution` and `frame_id`; metadata retains the
source map identity. Activate the target through ProductControl to use it.
The separate live local collision layer retains its sensor-profile resolution.

## Natural-language Agent task lifecycle

`POST /api/v1/instruction` and MCP `send_instruction` prefer the loaded
`AgentPlannerModule`. Admission returns an Agent `run_id`, `state` and
`executor=agent`; `execution_confirmed=false` and `motor_confirmed=false`
make explicit that admission is not task or motion success. A Host without
Agent retains the existing semantic instruction-stream fallback.

The instruction body accepts `text`, optional `run_id`, `control_only`
(default `false`), `request_id`, and `client_id`. MCP `send_instruction`
accepts the same text, optional run identity, and `control_only` constraint.
The Agent owner recognizes complete control utterances before starting a new
model task. Responses identify `operation=start/query/keep/cancel/pause/resume`.
Queries and keep requests return the original instruction and a `task_status`
snapshot, including `found`, without replacing the current run. An idle query
returns `state=idle` and no run; it is not task admission.

Use `control_only=true` when the caller may query or end an existing task but
must not start a new one. The Web client uses it while its motion status is
missing/stale or it still holds an active task. A non-control instruction then
returns `accepted=false`, `reason=motion_start_blocked`, and does not start or
publish a task. This request constraint grants no motion permission; ordinary
starts retain the server's existing motion checks. Unsupported pause/resume
returns `unsupported_control`. A new task while the current task is active is
rejected with `task_active`; cancellation/failure without stop confirmation
returns `stop_unconfirmed`. End the old task, wait for confirmation, and submit
the new task explicitly. A rejected receipt may reference the current run;
the presence of `run_id` must not override `accepted=false`.
Rejected command receipts use HTTP 409; Web clients read `reason` from the
error body instead of replacing it with a generic transport error.

Read the current Host run with `GET /api/v1/agent/runs/{run_id}`. The
endpoint intentionally retains only the current run: a different or expired
identity returns `found=false` and `reason=not_current`. Cancel with
`POST /api/v1/agent/runs/{run_id}/cancel`, retaining the original ID.
Cancellation is scoped to that run, so retrying an old cancellation cannot
cancel a newer Agent task. Admission of cancellation still does not confirm
that native child motion has stopped. Current-run status retains the owned
domain reference and reports `stop_confirmed` separately from Agent state.
After cancellation, keep reading while `stop_confirmed=false`; a confirmed
native/domain terminal event, or no submitted motion, can confirm task stop.
This does not measure the robot's physical velocity or certify physical rest.
Cancelling an already completed Agent run is rejected as `task_not_running`
and preserves its completed result.
Status also includes the original `instruction`, `failure_reason`, model
`summary` and `navigation` details. The summary is diagnostic model text,
not execution evidence. While waiting for a model before domain submission,
`navigation` is null. Agent chat events carry `run_id`; clients must keep
messages and query responses bound to that identity when tasks change.

The Agent rejects `done(success=true)` for execution-oriented instructions
unless an owned execution tool was attempted and its domain result succeeded.
Explicit pure status queries are informational and do not require motion.
A sustained owned Follow wait is outside the finite Agent reasoning/action
budget. Model calls retain their per-call timeout, while ordinary navigation
and find actions retain the Agent task deadline. Agent reads the terminal
status of the same `follow_task_id`; cancellation remains explicit and scoped.
`TaskPlan` remains a separate typed decomposition model; the Agent run is not
yet a durable, restart-recoverable Mission executor.

## Follow task lifecycle

The Web conversation in the `tracking` Product exposes `follow_person(description)`.
It calls `VisualServo.start_follow` directly; no SemanticPlanner is required.
The reply carries `run_id`, `follow_task_id`, `product_session_id`, and the current
phase. Follow admission is not evidence of person selection or robot movement.
Later turns use `get_agent_status` to query the same Follow through `navigation`,
or `cancel_agent_task(run_id)` to cancel it. Ordinary conversation leaves it
running. The direct phrases `跟随状态`, `停止跟随`, and `stop following` also work.
Existing conversation permissions and Gateway motion admission still apply.
The conversation creates the existing Follow with `require_confirmation=true`.
No follow waypoint may be dispatched until the operator confirms a person,
including in Full access mode. Read-only chat cannot prepare this task; default
chat uses the person-confirmation card instead of a second generic approval.

`GET /api/v1/follow/{follow_task_id}/selection?product_session_id=...` returns a
retained JPEG frame, its dimensions, observation sequence and candidate boxes.
`refresh=true` captures a new matching observation and invalidates the old one.
The configured vision LLM reviews the complete scene once per retained frame.
Candidate `kind` is `person`, `non_person` or `unknown`; non-person boxes are
hidden, while unknown/unreviewed candidates cannot be confirmed. Missing model
access, timeout or malformed output never implies a positive verdict. This is
semantic filtering, not a single-frame liveness guarantee.

`POST /api/v1/follow/{follow_task_id}/confirm` takes `follow_task_id`,
`product_session_id`, `target_id`, `observation_sequence`, `request_id` and
`client_id`. The route applies the existing motion guard and command journal;
VisualServo checks the exact task, retained frame, review verdict and current
observation before binding the chosen target. The method is not an Agent/MCP
skill: the model cannot approve its own recommendation. Existing direct Follow
callers retain their behavior unless they request confirmation.
Model-driven execution uses the Agents SDK providers, including Kimi.
Codex App Server forwards registered LingTu tools through its native dynamic
tools and the same dispatcher; real-account end-to-end verification remains
pending. ACP does not yet forward LingTu tool definitions or handlers.
The explicit query/cancel phrases are handled before model dispatch.

Follow is an owned execution rather than a stream of anonymous visual-servo
commands. Start it with `POST /api/v1/visual_servo` using `mode=follow` and a
`target` description or explicit `target_id`. A successful receipt returns both
`follow_task_id` and `product_session_id`; retain both values for every later
operation. The same owner methods are available to MCP as `start_follow`,
`get_follow_task`, and `cancel_follow_task`.

Query one execution with
`GET /api/v1/follow/{follow_task_id}?product_session_id=...`. The returned
`state` and `terminal` describe the Follow execution; `details` contains the
current visual and native-navigation projection. A missing task or a task from
another Product run returns `found=false` with `follow_task_not_found` or
`product_session_mismatch`. Clients must not substitute the current Follow ID
when retrying an operation for an older task.

Cancel with `POST /api/v1/follow/{follow_task_id}/cancel`, passing the original
`product_session_id` plus optional `reason`, `request_id`, and `client_id`.
Admission acknowledges a cancellation request; query the task until
`terminal=true` for the outcome backed by its native child tasks. Cancelling an
old or already terminal Follow never cancels navigation owned by a newer one.
The legacy `mode=stop` command remains available for non-Follow visual search.
When Follow is active it requires the same explicit task and Product-session
reference and never falls back to a global visual-servo stop.

The synchronous `LingTuClient` and `AsyncLingTuClient` expose the same
`follow.start`, `follow.task`, and `follow.cancel` operations. Await methods
on the asynchronous client. The start
receipt exposes `follow_task_id` and `product_session_id` directly:

```python
run = robot.tasks.start_follow(target_id="track_7")
# Use an ID from current perception, after the Product and calibration are ready.
if run.accepted:
    view = robot.tasks.get_follow_task(run.follow_task_id, run.product_session_id)
    receipt = robot.tasks.cancel_follow_task(run.follow_task_id, run.product_session_id)
```

Existing flat SDK methods remain supported. `follow_person(target_id)`
delegates to `follow.start`. `stop_following`
requires both original IDs and delegates to scoped cancellation; it no longer
sends an anonymous stop. Cancellation admission still does not prove native
children have stopped; query the returned task until its actual terminal state.

For a real Follow Product with operator video, select `tracking --variant camera`.
The default `tracking/standard` keeps the existing perception/Follow graph and
does not start the preview encoder. Native simulation supports `standard` only.

## Generation

```bash
python tools/docs/extract_api_docs.py
python tools/docs/extract_api_docs.py --check
```

## Navigation status

Local planner selection uses `POST /api/v1/navigation/planner` with
`{"name":"scan","request_id":"planner-1","client_id":"sdk"}`.
The synchronous and asynchronous SDKs expose `robot.navigation.select_planner(name)`.
End the current task and release operator control first. The native endpoint
prepares SCAN off the control thread, confirms stop, and replaces its local
planner and follower configuration without restarting navd. Only SCAN is
selectable, and it requires the existing 100 Hz loop. Pending selection rejects
new motion tasks; stop/estop cancels the selection. A successful kind-19 ACK
means `planner_selected` or `planner_unchanged`, not readiness for motion.
Use the normal navigation status to check required map/localization inputs.
The new client and endpoint DDS contract must be deployed together.

`GET /api/v1/navigation/status` and SSE `navigation_status` expose one root-level
v3 contract. It answers four independent questions:
Implementation lives in `src/gateway/navigation/`: `routes.py` registers the
HTTP surface, `status.py` evaluates admission and publishes SSE, `projection.py`
projects the public axes, and `tasks.py` handles exact task/request queries.

| Axis | Meaning |
| --- | --- |
| `task` | Current task phase: `IDLE`, planning, execution, recovery, explicit pause, or a terminal result |
| `goal_admission` | Whether a new or replacement goal can be accepted |
| `control` | Whether autonomy, the operator, or nobody owns control |
| `motion` | Permission, observed motion, and stop-confirmation evidence |

The task lifecycle is `IDLE -> PLANNING -> EXECUTING <-> RECOVERING`, with
explicit `PAUSED` and terminal `SUCCESS`, `FAILED`, or `CANCELLED` branches.
E-stop and InputGate holds change control or motion; they do not fake a task
pause. An operator source Claim only reserves that source. Deliberate operator
motion requests a native pause that retains the ordinary navigation destination;
the task becomes PAUSED only after its stop confirmation. Release keeps it
paused. Its TaskResume request releases the takeover hold and continues the same
task; generic motion resume releases only the hold. HTTP pause/resume receipts
acknowledge the request, while native task events confirm execution.
Closing a Claim that never admitted operator input releases only that source's
permission. It does not insert a stop into an autonomous route. Such Hold/Release
receipts have `source_accepted=true` and `final_output_sequence=0`; they do not
confirm a velocity publication or a physical stop. After actual takeover, the
normal zero-output barrier still applies before the source is released.
`QUIET` is only a fresh odometry observation and is not equivalent
to `CONFIRMED`. Missing or stale evidence projects to `UNKNOWN`.

There is no `operator_state` wrapper or second rich navigation status. Full
blockers live at `/api/v1/readiness`, paths at `/api/v1/path`, native evidence at
`/api/v1/navigation/dds_snapshot`, and exact terminal evidence at
`/api/v1/navigation/tasks/{task_id}`.

## Single targets and waypoint routes

Scene exposes two target-entry modes: **单点** and **连续点**. The saved-map
viewer keeps the existing single-target behavior. In **单点**, clicking A, B,
then C before confirmation leaves C selected; it does not enqueue A or B.
Scene automatically requests a candidate/path preview after target selection or
an edit to its planning parameters. Candidate/path previews do not command
motion. Clicking **开始导航** submits one
external goal. A later accepted external goal replaces the current single
goal; while planning is busy, the native pending slot keeps only the latest
accepted goal. `planning_queued` is this single pending slot, not a FIFO.
An active inspection task owns its route and rejects unrelated external goals.

In **连续点**, Scene keeps an ordered route draft in browser memory, bound
to the active `map_id + content_epoch`. Each map click appends one numbered
`x/y/z` point. The operator can move points up or down, delete a point, or
clear the draft. Continuous mode requires at least two points; use **单点** for
one destination. A map identity change clears the draft. The numbered connector is
an editing aid, not a planned path. Scene does not preview every leg before
start; the native executor plans each leg when that point becomes current.
Scene has no separate save action. The first
start after creating or editing a draft calls the existing route save API once,
then immediately submits that saved revision once through
`POST /api/v1/inspection/tasks`. There is no new queue endpoint and no Web or
Python waypoint executor. The persisted route remains in the route list, and an
unchanged draft may reuse that route revision after the task terminates. The
running route snapshot is not editable. The single-target speed setting does not
configure this route; execution uses the active runtime path-following limit.

After an ordinary Scene remount or full-page reload, re-entering **连续点** queries
the active map's task projection and restores controls only when exactly one nonterminal task
exists. It does not guess among multiple tasks. A disconnect preserves an already
known `task_id`, disables its controls, and resumes polling it after reconnect.
Gateway or native endpoint restart recovery remains bounded by the task projection:
clients neither synthesize task state nor restart a route automatically.

Routes may also be edited and saved in the inspection workbench. The native
inspection executor advances points after arrival and configured point
actions. One `task_id` identifies the whole task; `request_id` identifies
each start/pause/resume/cancel command. Clients display status and submit
commands; they do not advance points. Pause/resume preserves the current
point, and cancellation ends the task through the existing stop handshake.
A successful start/control response acknowledges submission, not execution
or completion. Query the identified task for the native result.

Routes support finite `loop_count` rounds and `loop_interval_s` between
rounds. Native `WAITING_NEXT_LOOP` emits no goal during the interval.
After an endpoint restart, unfinished work returns paused and requires
explicit resume. The saved map and route revision must still match.
An optional final point without an action is the standby destination;
reaching it does not prove charging. Pause the task for manual charging
and resume when ready. There is no automatic charging interface yet.

Evidence completeness and equipment condition are separate report fields.
`acceptance` describes capture/history integrity; `inspection_result`
describes normal, anomaly, inconclusive, pending review or not inspected.
Ordinary photo capture never proves equipment normal. Visual actions
`capture:indicator_on/off/green/red/yellow` and `capture:door_open/closed`
compare a visible observation against the selected expectation. The action
uses one exact suffix, for example `capture:indicator_green`.
The existing `vision_service_url` selects the shared image-capable service;
an absent service or ambiguous image leaves the finding inconclusive and
does not discard the photo. Configure a viewpoint with one identifiable
target and validate recognition on recorded equipment images.
`POST /api/v1/inspection/evidence/{evidence_id}/review` records a human
`normal`, `anomaly` or `inconclusive` finding with an optional note. It
retains the original capture/model result and never changes task motion.

The Python SDK's `TaskClient` groups task operations under `robot.tasks`.
`inspection_route()`, `save_inspection_route()` and `delete_inspection_route()`
manage stored routes with their map epoch and revision. `inspection_tasks()`
discovers retained tasks. `list_inspection_evidence()`, `inspection_evidence()`,
`review_inspection_evidence()` and the two evidence download methods expose
the existing evidence store and its verified artifacts.
Inspection uses `inspection_routes`, `start_inspection`, `inspection_task`,
`pause_inspection`, `resume_inspection`, `cancel_inspection`, and
`inspection_report`; AsyncLingTuClient delegates
the same operations. The CLI exposes the corresponding `inspection-*`
commands. The former `batch_go` Python waypoint loop has been removed.
Use a stored native route instead; `navigation.go` and
`navigation.wait_until_arrived` remain
available for single-goal navigation.

```python
from lingtu.sdk import LingTuClient

robot = LingTuClient("robot-host")
routes = robot.tasks.inspection_routes()
# Select an existing route from routes before starting it.
result = robot.tasks.start_inspection("saved-route-id")
if result.ok and result.task_id:
    status = robot.tasks.inspection_task(result.task_id)
```

## Navigation health issues

`GET /api/v1/health` includes an `issues` array for motion-affecting navigation
facts and an `advisories` array for diagnostic-only observations. Each item has
a numeric `code`, a stable `name`, `source`, `reason`, `impact`, `severity`,
`message`, and `operator_action`. See [Operations](operations.md). `motion_blocking` and `motion_hold`
describe a command-path effect, `motion_degrading` describes a degraded timing
condition, and `diagnostic_only` is observable without changing motion
permission. Code `21001` is returned in `advisories` and does not by itself
hold or block the robot.

## MCP tools

This inventory is generated from `@skill` decorators. The Host exposes
the selected Modules' methods through MCP JSON-RPC on port 8090.
Agent discovery uses the same descriptors, then applies its own tool filtering
and task-owned motion handlers; the static inventory is not an availability guarantee.
Parameterized declarations add parameter descriptions, optional object output schemas,
and `readOnlyHint`. Input types, required arguments and defaults come from Python signatures.
MCP object results include `structuredContent` and JSON text. Agent function tools receive
output/behavior descriptions and JSON-encoded object results. These hints do not grant
motion permission or turn an admission receipt into a completed task.
See [the runtime contract](../src/runtime/README.md#skill-contract) and the
[MCP tool specification](https://modelcontextprotocol.io/specification/2025-11-25/server/tools).

## src/decision/modules/agent_planner.py
_AgentPlannerModule - multi-turn agent loop for complex instructions._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `run_agent_task` | `AgentPlannerModule` | `instruction: str` | `str` | Admit one task only after the previous task has relinquished motion. |
| `cancel_agent_task` | `AgentPlannerModule` | `run_id: str` | `str` | Cancel only the specified Agent task; the result does not prove physical stopping. |
| `get_agent_status` | `AgentPlannerModule` | — | `str` | Report loop state separately from verified motion and its native task. |
| `plan_search` | `AgentPlannerModule` | `target: str`, `snapshot_id: str`, `site: str`, `run_id: str`, `other_snapshot_id: str`, `other_site: str` | `dict` | Plan a search from recorded visits and past attempts without moving or confirming a target. |

## src/decision/modules/semantic_planner/ownership.py
_SemanticPlannerModule mixin: ownership._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `get_planner_status` | `_OwnershipMixin` | — | `str` | Return current semantic planner state and counters. |
| `get_scene_objects` | `_OwnershipMixin` | — | `str` | Read objects from the latest scene graph as a JSON array of label, confidence and position. This is cached perception, not proof of a freshly confirmed target or an executable goal. |
| `decompose_task` | `_OwnershipMixin` | `instruction: str` | `str` | Parse an instruction into a symbolic task plan without grounding or motion. status=parsed returns task_plan.v1; status=needs_llm returns a prompt, not a completed model request. A parsed plan still needs scene grounding with resolve_task_step and explicit execution. |
| `resolve_task_step` | `_OwnershipMixin` | `task_plan: str` | `str` | Ground the active symbolic task step against the current scene and map identity. Pass JSON from decompose_task or a validated task_plan.v1. This returns a candidate only; it neither checks an executable route nor publishes motion. Waiting, invalid or needs_llm results are not successful execution. |

## src/decision/modules/visual_servo.py
_Visual servo Module._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `start_follow` | `VisualServoModule` | `description: str`, `target_id: str`, `request_id: str`, `client_id: str`, `require_confirmation: bool` | `dict` | Start following one visually described person or an existing tracker identity. Provide description or target_id. accepted=true is only admission, not successful following. Unbound references such as me or him require a visual description or a selected target_id. Retain follow_task_id and product_session_id from the receipt and query get_follow_task; use cancel_follow_task with the same pair to stop this task. |
| `get_follow_task` | `VisualServoModule` | `follow_task_id: str`, `product_session_id: str` | `dict` | Query one Follow execution using the exact follow_task_id and product_session_id from start_follow. When found=true, inspect phase for tracking progress and terminal/result/reason for completion. found=false is unknown, not success. Only the last 64 Host executions are retained; no restart recovery. |
| `cancel_follow_task` | `VisualServoModule` | `follow_task_id: str`, `product_session_id: str`, `reason: str`, `request_id: str`, `client_id: str` | `dict` | Request cancellation of exactly the referenced Follow execution. accepted=true acknowledges the request; it does not prove motion has stopped. Query get_follow_task with the same IDs until terminal=true, after owned native children terminate. |
| `find_object` | `VisualServoModule` | `target: str` | `str` | Find and approach a visual target. This returns a command result, not proof that the target was reached. Use get_servo_status for the current state. |
| `follow_person` | `VisualServoModule` | `description: str`, `request_id: str`, `client_id: str` | `dict` | Start an Agent-owned continuous follow task. accepted=true means the task was admitted. Use the returned task reference and get_follow_task to inspect execution. |
| `stop_servo` | `VisualServoModule` | `follow_task_id: str`, `product_session_id: str` | `dict` | Request cancellation of a visual task. The response confirms the cancellation request. Query the task or servo status until the terminal state is reported. |
| `get_servo_status` | `VisualServoModule` | — | `dict` | Read the current visual task, target, navigation state, and machine-readable reason. |

## src/gateway/mcp_server.py
_LingTu MCP Server -Model Context Protocol for AI agent control._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `get_health` | `MCPServerModule` | — | `str` | Return full system health: modules, connections, message counts. |
| `list_modules` | `MCPServerModule` | — | `str` | List all deployed modules with layer, port counts, and running state. |
| `get_config` | `MCPServerModule` | — | `str` | Return robot driver limits, geometry, and safety thresholds. |
| `capture_camera` | `MCPServerModule` | — | `dict` | Capture one fresh JPEG from the selected robot camera. Returns an MCP image content block when a frame is available; a configured source without a fresh frame is an explicit failure. |
| `get_camera_status` | `MCPServerModule` | — | `dict` | Read camera and video readiness without opening a stream or changing camera settings. |
| `get_robot_position` | `MCPServerModule` | — | `str` | Return the robot's current position (x, y, z) and yaw in map frame. |
| `get_scene_graph` | `MCPServerModule` | — | `str` | Return the current flat or hierarchical scene graph snapshot. |
| `detect_objects` | `MCPServerModule` | `query: str` | `str` | Search the current scene for objects matching *query* (case-insensitive). |
| `query_memory` | `MCPServerModule` | `query: str`, `snapshot_id: str`, `after: str`, `as_of: float \| None`, `similar_to: str`, `timeline: bool`, `since: float \| None`, `site: str`, `relative: str`, `detail: bool`, `exclude_sites: list[str] \| None`, `all_frames: bool`, `relations: bool` | `str` | Read photos or use timeline to trace changes, optionally by site or snapshot_id. |
| `list_tagged_locations` | `MCPServerModule` | — | `str` | List all named locations tagged by the robot or user. |
| `tag_location` | `MCPServerModule` | `name: str` | `str` | Save the robot's current position under *name* for future navigation. |
| `navigate_to_object` | `MCPServerModule` | `instruction: str` | `str` | Navigate to a described object or place using semantic understanding. |
| `send_instruction` | `MCPServerModule` | `text: str`, `run_id: str`, `control_only: bool` | `str` | Submit a natural-language task to the Agent when it is loaded. Retain run_id and query get_agent_status; cancel_agent_task(run_id) cancels that run only. Admission is not execution success. A Host without Agent uses its semantic instruction stream. |
| `emergency_stop` | `MCPServerModule` | — | `str` | Emergency stop -immediately halts all robot motion. |
| `set_mode` | `MCPServerModule` | `mode: str` | `str` | Set robot operating mode: manual \| autonomous \| estop. |

## src/memory/modules/episodic.py
_EpisodicMemoryModule — 时空情节记忆模块 (Module 模式封装)。_

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `get_recent_observations` | `EpisodicMemoryModule` | `count: int` | `str` | Return the most recent episodic observations (labels + position). |

## src/memory/modules/locations.py
_TaggedLocationsModule — 标签地点记忆模块 (Module 模式封装)。_

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `list_tags` | `TaggedLocationsModule` | — | `str` | List all saved location tags with positions. |
| `go_to_tag` | `TaggedLocationsModule` | `name: str` | `str` | Navigate to a tagged location by name (publishes saved_location if found). |

## src/memory/modules/semantic.py
_SemanticMapperModule -drives RoomObjectKG + TopologySemGraph from live SceneGraph._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `get_room_summary` | `SemanticMapperModule` | — | `str` | Return a text summary of all known rooms and their objects. |
| `query_room_for_object` | `SemanticMapperModule` | `label: str` | `dict` | Return which room types are most likely to contain the given object label. |
| `get_exploration_target` | `SemanticMapperModule` | `instruction: str` | `dict` | Return the best exploration target for a given instruction. |
| `get_semantic_status` | `SemanticMapperModule` | — | `dict` | Return KG + TSG statistics. |

## src/memory/modules/temporal.py
_TemporalMemoryModule — Time-indexed scene memory for temporal queries._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `query_temporal` | `TemporalMemoryModule` | `question: str` | `str` | Answer a natural language question about temporal scene memory. |
| `get_entity_history` | `TemporalMemoryModule` | `label: str` | `str` | Return a formatted summary of all sightings of a specific object label. |

## src/memory/modules/vector.py
_VectorMemoryModule — CLIP embedding + ChromaDB vector search for fuzzy spatial queries._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `query_location` | `VectorMemoryModule` | `text: str` | `str` | Fuzzy search for a location by natural language description. |
| `get_memory_stats` | `VectorMemoryModule` | — | `str` | Return vector memory statistics. |

## src/nav/skills/skills_module.py

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `navigate_to` | `NavSkills` | `x: float`, `y: float`, `yaw: float`, `z: float \| None` | `str` | Submit a navigation goal in the configured planning map frame. This can move the robot. The receipt is admission only: retain request_id and query get_navigation_result for native feedback. A missing or pending result does not establish success. Cancel using the task_id in native status. |
| `stop_navigation` | `NavSkills` | `task_id: str` | `str` | Request a stop of the named navigation task without hardware E-stop. Use task_id from native navigation status, not a request_id. The receipt acknowledges submission; check native status for termination. |
| `cancel_mission` | `NavSkills` | `task_id: str`, `reason: str` | `str` | Request cancellation of a specific native navigation mission. Use task_id from native status, not the submission request_id. An accepted receipt does not establish termination; query native task status afterward. |
| `get_navigation_status` | `NavSkills` | — | `str` | Read canonical native navigation mission status. UNKNOWN means feedback is absent or stale, not that the robot is idle or the task succeeded. Use get_navigation_result(request_id) to associate feedback with this adapter's specific submission. |
| `get_navigation_result` | `NavSkills` | `request_id: str` | `str` | Read native lifecycle feedback for a request submitted by this navigation adapter. Pass request_id from the submission receipt. If found=false, do not infer completion. If found=true, inspect status for the actual native task and outcome. |
| `start_inspection` | `NavSkills` | `route_id: str`, `revision: int` | `str` | Start a stored native inspection route. |
| `navigate_to_deg` | `NavSkills` | `x: float`, `y: float`, `yaw_deg: float`, `z: float \| None` | `str` | Submit a map-frame position goal; yaw is pose metadata in degrees. |
| `is_navigating` | `NavSkills` | — | `str` | Return whether a navigation mission is currently active. |
| `get_navigation_progress` | `NavSkills` | — | `str` | Return a concise progress summary derived from mission status. |


## Gateway REST API

The Gateway serves these generated route registrations on port 5050.
FastAPI's live OpenAPI UI remains available at `/docs`.

Each source file has one complete table; the rows are the route contract.

### src/gateway/maps/locations.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/locations` | List tagged navigation locations | `LocationsResponse` | `get_locations` |
| `POST /api/v1/locations` | Create or update a tagged navigation location | `LocationOperationResponse` | `post_location` |
| `DELETE /api/v1/locations/{name}` | Delete a tagged navigation location | `LocationOperationResponse` | `delete_location` |
| `PUT /api/v1/locations/{name}` | Update a tagged navigation location | `LocationOperationResponse` | `put_location` |

### src/gateway/mcp_server.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /capabilities` | — | `—` | `capabilities` |
| `GET /health` | — | `—` | `health` |
| `POST /mcp` | — | `—` | `mcp_endpoint` |

### src/gateway/routes/agent_workspace.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/agent/workspaces` | — | `—` | `list_agent_workspaces` |
| `POST /api/v1/agent/workspaces` | — | `—` | `create_agent_workspace` |
| `DELETE /api/v1/agent/workspaces/{workspace_id}` | — | `—` | `delete_agent_workspace` |
| `GET /api/v1/agent/workspaces/{workspace_id}/checkpoints` | — | `—` | `list_agent_checkpoints` |
| `POST /api/v1/agent/workspaces/{workspace_id}/checkpoints` | — | `—` | `create_agent_checkpoint` |
| `POST /api/v1/agent/workspaces/{workspace_id}/checkpoints/{checkpoint_id}/restore` | — | `—` | `restore_agent_checkpoint` |

### src/gateway/routes/body.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `POST /api/v1/motion/motors/disable` | — | `BodyCommandResponse` | `disable_motors` |
| `POST /api/v1/motion/motors/enable` | — | `BodyCommandResponse` | `enable_motors` |
| `POST /api/v1/motion/profile` | — | `BodyCommandResponse` | `switch_profile` |
| `POST /api/v1/motion/sit` | — | `BodyCommandResponse` | `sit` |
| `POST /api/v1/motion/stand` | — | `BodyCommandResponse` | `stand` |
| `POST /api/v1/motion/stop` | — | `ControlCommandResponse` | `stop` |

### src/gateway/routes/camera.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/camera/snapshot` | Camera JPEG snapshot | `—` | `camera_snapshot` |
| `GET /api/v1/camera/status` | Camera frame availability and rates | `—` | `camera_status` |

### src/gateway/routes/commands.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /_AMapService/{path:path}` | Amap JS API 2.0 security proxy | `—` | `proxy_amap_js_service` |
| `GET /api/v1/agent/bots` | — | `—` | `list_bots` |
| `DELETE /api/v1/agent/bots/{bot_id}` | — | `—` | `delete_bot` |
| `PUT /api/v1/agent/bots/{bot_id}` | — | `—` | `save_bot` |
| `DELETE /api/v1/agent/connections/codex` | — | `—` | `disconnect_codex` |
| `GET /api/v1/agent/connections/codex` | — | `—` | `codex_connection_status` |
| `POST /api/v1/agent/connections/codex/login` | — | `—` | `codex_login` |
| `DELETE /api/v1/agent/connections/codex/login/{login_id}` | — | `—` | `cancel_codex_login` |
| `POST /api/v1/agent/connections/codex/login/{login_id}/poll` | — | `—` | `codex_login_status` |
| `PUT /api/v1/agent/connections/default-model` | — | `—` | `set_default_model` |
| `GET /api/v1/agent/connections/keys` | — | `—` | `get_provider_credentials` |
| `PUT /api/v1/agent/connections/provider` | — | `—` | `save_provider_key` |
| `DELETE /api/v1/agent/connections/provider/{provider}` | — | `—` | `delete_provider_key` |
| `POST /api/v1/agent/connections/test` | — | `—` | `test_model_connection` |
| `GET /api/v1/agent/conversations` | — | `—` | `list_conversations` |
| `POST /api/v1/agent/conversations` | — | `—` | `create_conversation` |
| `GET /api/v1/agent/conversations/search` | — | `—` | `search_conversations` |
| `GET /api/v1/agent/conversations/{conversation_id}` | — | `—` | `get_conversation` |
| `PATCH /api/v1/agent/conversations/{conversation_id}` | — | `—` | `update_conversation` |
| `POST /api/v1/agent/conversations/{conversation_id}/approvals/{approval_id}` | — | `—` | `post_conversation_approval` |
| `POST /api/v1/agent/conversations/{conversation_id}/attachments` | — | `—` | `upload_conversation_attachment` |
| `GET /api/v1/agent/conversations/{conversation_id}/attachments/{attachment_id}` | — | `—` | `download_conversation_attachment` |
| `POST /api/v1/agent/conversations/{conversation_id}/fork` | — | `—` | `fork_conversation` |
| `POST /api/v1/agent/conversations/{conversation_id}/messages` | — | `—` | `post_conversation_message` |
| `DELETE /api/v1/agent/conversations/{conversation_id}/queue/{turn_id}` | — | `—` | `cancel_queued_message` |
| `PATCH /api/v1/agent/conversations/{conversation_id}/queue/{turn_id}` | — | `—` | `edit_queued_message` |
| `POST /api/v1/agent/conversations/{conversation_id}/queue/{turn_id}/promote` | — | `—` | `promote_queued_message` |
| `DELETE /api/v1/agent/conversations/{conversation_id}/share` | — | `—` | `revoke_conversation_share` |
| `POST /api/v1/agent/conversations/{conversation_id}/share` | — | `—` | `share_conversation` |
| `GET /api/v1/agent/conversations/{conversation_id}/turns/{turn_id}` | — | `—` | `get_conversation_turn` |
| `POST /api/v1/agent/conversations/{conversation_id}/turns/{turn_id}/cancel` | — | `—` | `cancel_conversation_turn` |
| `GET /api/v1/agent/memory` | — | `—` | `review_memory` |
| `GET /api/v1/agent/options` | — | `—` | `get_conversation_options` |
| `GET /api/v1/agent/providers` | — | `—` | `get_agent_providers` |
| `GET /api/v1/agent/runs/{run_id}` | Read the current Agent run by identity | `—` | `get_agent_run` |
| `POST /api/v1/agent/runs/{run_id}/cancel` | Cancel only the referenced Agent run | `ControlCommandResponse` | `cancel_agent_run` |
| `GET /api/v1/agent/search-plan` | — | `—` | `plan_search` |
| `GET /api/v1/agent/shares/{token}` | — | `—` | `get_shared_conversation` |
| `POST /api/v1/estop/reset` | Explicitly release the native software emergency-stop latch | `ControlCommandResponse` | `post_estop_reset` |
| `POST /api/v1/follow/stop_active` | Stop whichever Follow execution is currently active (mobile reconnect safe) | `ControlCommandResponse` | `stop_active_follow` |
| `GET /api/v1/follow/{follow_task_id}` | Read one Follow execution | `—` | `get_follow_task` |
| `POST /api/v1/follow/{follow_task_id}/cancel` | Cancel one Follow execution | `ControlCommandResponse` | `cancel_follow_task` |
| `POST /api/v1/follow/{follow_task_id}/confirm` | Confirm the person selected by the operator | `—` | `confirm_follow_target` |
| `GET /api/v1/follow/{follow_task_id}/selection` | Read the frame and candidates for operator confirmation | `—` | `get_follow_selection` |
| `GET /api/v1/geography/map-config` | Read browser-safe Amap configuration state | `—` | `get_geography_map_config` |
| `PUT /api/v1/geography/map-config` | Save local Amap JS and Web Service keys | `—` | `put_geography_map_config` |
| `POST /api/v1/geography/poi-search` | Search Amap POIs by keyword | `—` | `post_geography_poi_search` |
| `POST /api/v1/geography/route` | Plan outdoor walking route via Amap | `—` | `post_geography_route` |
| `POST /api/v1/geography/verify` | Verify Amap Web Service key with a lightweight probe | `—` | `post_geography_verify` |
| `POST /api/v1/instruction` | Natural language navigation instruction | `ControlCommandResponse` | `post_instruction` |
| `POST /api/v1/lease` | Acquire/release/renew control lease | `LeaseResponse` | `post_lease` |
| `POST /api/v1/mode` | Switch operating mode | `ControlCommandResponse` | `post_mode` |
| `POST /api/v1/openxnav/start` | Start OpenXNav open-world navigation run | `—` | `post_openxnav_start` |
| `GET /api/v1/openxnav/status` | Inspect active OpenXNav navigation state | `—` | `get_openxnav_status` |
| `POST /api/v1/openxnav/stop` | Stop active OpenXNav navigation run | `—` | `post_openxnav_stop` |
| `POST /api/v1/stop` | Emergency stop | `ControlCommandResponse` | `post_stop` |
| `POST /api/v1/visual_servo` | Set visual servo target | `ControlCommandResponse` | `post_visual_servo` |

### src/gateway/routes/health.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/health` | System health overview | `HealthResponse` | `get_health` |
| `GET /api/v1/metrics` | Operator-facing runtime metrics snapshot | `—` | `get_metrics` |
| `GET /api/v1/readiness` | Client readiness snapshot | `ReadinessResponse` | `api_readiness` |
| `GET /health` | Liveness probe | `LivenessResponse` | `liveness_health` |
| `GET /ready` | Readiness probe | `ReadinessResponse` | `readiness_ready` |

### src/gateway/routes/mode.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/exploration/status` | Current native exploration status and progress | `—` | `explore_status` |
| `GET /api/v1/explore/status` | Current native exploration status and progress | `—` | `explore_status` |
| `GET /api/v1/mode` | Current runtime mode and capabilities | `—` | `mode_status` |
| `POST /api/v1/mode/reconcile` | Trigger desired-vs-observed mode reconciliation | `—` | `mode_reconcile` |
| `POST /api/v1/mode/stop` | Stop active task and return to safe teleop_avoid standby | `—` | `mode_stop` |
| `POST /api/v1/mode/switch` | Switch active runtime mode online | `—` | `mode_switch` |

### src/gateway/routes/sensor_control.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `POST /api/v1/sensors/{sensor_id}/control` | — | `—` | `control_sensor` |

### src/gateway/routes/status.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/localization/status` | Localization status for app and web clients | `LocalizationStatusResponse` | `get_localization_status` |
| `GET /api/v1/scene_graph` | Current scene graph | `SceneGraphResponse` | `get_scene_graph` |
| `GET /api/v1/state` | Full robot state snapshot | `StateResponse` | `get_state` |

### src/gateway/routes/video.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/camera/diagnostics` | Read camera, video pipeline and WHEP diagnostic observations | `—` | `camera_video_diagnostics` |
| `DELETE /api/v1/webrtc/sessions/{resource_path:path}` | Release a video receiver | `—` | `delete_session` |
| `GET /api/v1/webrtc/status` | Probe the selected media endpoint and camera display configuration | `WebRTCStatusResponse` | `media_status` |
| `POST /api/v1/webrtc/whep` | Negotiate a video receiver with the media endpoint | `—` | `offer` |

### src/kernels/gateway/gateway_rt/src/routes/mod.rs

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /_AMapService/{*path}` | — | `—` | `geography::proxy_amap_js_service` |
| `ANY /api/v1/agent` | — | `—` | `realtime::proxy_agent_upstream` |
| `POST /api/v1/agent/connections/test` | — | `—` | `agent::post_agent_connection_test` |
| `GET /api/v1/agent/options` | — | `—` | `agent::get_agent_options` |
| `GET /api/v1/agent/runs/{run_id}` | — | `—` | `agent::get_agent_run` |
| `POST /api/v1/agent/runs/{run_id}/cancel` | — | `—` | `agent::post_agent_run_cancel` |
| `ANY /api/v1/agent/{*path}` | — | `—` | `realtime::proxy_agent_upstream` |
| `GET /api/v1/app/bootstrap` | — | `—` | `health::get_app_bootstrap` |
| `GET /api/v1/app/capabilities` | — | `—` | `health::get_app_capabilities` |
| `GET /api/v1/app/traffic` | — | `—` | `health::get_app_traffic` |
| `GET /api/v1/camera/snapshot` | — | `—` | `realtime::get_camera_snapshot` |
| `GET /api/v1/camera/status` | — | `—` | `realtime::get_camera_status` |
| `GET /api/v1/cloud/ws` | — | `—` | `realtime::ws_cloud` |
| `POST /api/v1/commands/gait` | — | `—` | `commands::post_command_gait` |
| `POST /api/v1/commands/motion` | — | `—` | `commands::post_command_motion` |
| `POST /api/v1/commands/posture` | — | `—` | `commands::post_command_posture` |
| `POST /api/v1/commands/speed` | — | `—` | `commands::post_command_speed` |
| `ANY /api/v1/conversations` | — | `—` | `realtime::proxy_agent_upstream` |
| `ANY /api/v1/conversations/{*path}` | — | `—` | `realtime::proxy_agent_upstream` |
| `GET /api/v1/diagnostic_pack` | — | `—` | `diagnostics::get_diagnostic_pack` |
| `GET /api/v1/diagnostics/field-check` | — | `—` | `diagnostics::handle_field_check` |
| `POST /api/v1/diagnostics/field-check` | — | `—` | `diagnostics::handle_field_check` |
| `GET /api/v1/diagnostics/real-runtime-evidence/latest` | — | `—` | `diagnostics::get_real_runtime_evidence_latest` |
| `GET /api/v1/diagnostics/routecheck/latest` | — | `—` | `diagnostics::get_routecheck_latest` |
| `POST /api/v1/estop/reset` | — | `—` | `safety::post_estop_release` |
| `GET /api/v1/events` | — | `—` | `realtime::sse_events` |
| `POST /api/v1/exploration/pause` | — | `—` | `navigation::post_exploration_pause` |
| `POST /api/v1/exploration/resume` | — | `—` | `navigation::post_exploration_resume` |
| `POST /api/v1/exploration/start` | — | `—` | `navigation::post_exploration_start` |
| `GET /api/v1/exploration/status` | — | `—` | `navigation::get_exploration_status` |
| `POST /api/v1/exploration/stop` | — | `—` | `navigation::post_exploration_stop` |
| `POST /api/v1/explore/directed` | — | `—` | `navigation::post_explore_directed` |
| `POST /api/v1/explore/directed/clear` | — | `—` | `navigation::post_explore_directed_clear` |
| `POST /api/v1/explore/pause` | — | `—` | `navigation::post_exploration_pause` |
| `POST /api/v1/explore/resume` | — | `—` | `navigation::post_exploration_resume` |
| `POST /api/v1/explore/start` | — | `—` | `navigation::post_exploration_start` |
| `GET /api/v1/explore/status` | — | `—` | `navigation::get_exploration_status` |
| `POST /api/v1/explore/stop` | — | `—` | `navigation::post_exploration_stop` |
| `GET /api/v1/follow/status` | — | `—` | `follow::get_follow_status` |
| `POST /api/v1/follow/stop_active` | — | `—` | `follow::post_follow_stop_active` |
| `GET /api/v1/follow/{follow_task_id}` | — | `—` | `follow::get_follow_task` |
| `POST /api/v1/follow/{follow_task_id}/cancel` | — | `—` | `follow::post_follow_cancel` |
| `POST /api/v1/follow/{follow_task_id}/confirm` | — | `—` | `follow::post_follow_confirm` |
| `GET /api/v1/follow/{follow_task_id}/selection` | — | `—` | `follow::get_follow_selection` |
| `GET /api/v1/geography/location` | — | `—` | `diagnostics::get_geography_location` |
| `GET /api/v1/geography/map-config` | — | `—` | `geography::get_geography_map_config` |
| `PUT /api/v1/geography/map-config` | — | `—` | `geography::put_geography_map_config` |
| `POST /api/v1/geography/navigate` | — | `—` | `geography::post_geo_navigate` |
| `POST /api/v1/geography/poi-search` | — | `—` | `geography::post_geography_poi_search` |
| `POST /api/v1/geography/route` | — | `—` | `geography::post_geography_route` |
| `POST /api/v1/geography/verify` | — | `—` | `geography::post_geography_verify` |
| `POST /api/v1/goal` | — | `—` | `navigation::post_nav_goal` |
| `GET /api/v1/health` | — | `—` | `health::get_health` |
| `GET /api/v1/inspection/evidence` | — | `—` | `inspection::get_inspection_evidence` |
| `GET /api/v1/inspection/evidence/{evidence_id}` | — | `—` | `inspection::get_inspection_evidence_detail` |
| `GET /api/v1/inspection/evidence/{evidence_id}/artifacts/{kind}` | — | `—` | `inspection::get_inspection_evidence_artifact` |
| `GET /api/v1/inspection/evidence/{evidence_id}/measurements/{sensor_id}` | — | `—` | `inspection::get_inspection_evidence_measurement` |
| `POST /api/v1/inspection/evidence/{evidence_id}/review` | — | `—` | `inspection::post_inspection_evidence_review` |
| `GET /api/v1/inspection/routes` | — | `—` | `inspection::get_inspection_routes` |
| `POST /api/v1/inspection/routes` | — | `—` | `inspection::post_inspection_route` |
| `DELETE /api/v1/inspection/routes/{route_id}` | — | `—` | `inspection::delete_inspection_route` |
| `GET /api/v1/inspection/routes/{route_id}` | — | `—` | `inspection::get_inspection_route` |
| `PUT /api/v1/inspection/routes/{route_id}` | — | `—` | `inspection::put_inspection_route` |
| `DELETE /api/v1/inspection/schedules` | — | `—` | `inspection::delete_inspection_schedule_query` |
| `GET /api/v1/inspection/schedules` | — | `—` | `inspection::get_inspection_schedules` |
| `POST /api/v1/inspection/schedules` | — | `—` | `inspection::post_inspection_schedule` |
| `DELETE /api/v1/inspection/schedules/{schedule_id}` | — | `—` | `inspection::delete_inspection_schedule` |
| `PUT /api/v1/inspection/schedules/{schedule_id}` | — | `—` | `inspection::put_inspection_schedule` |
| `GET /api/v1/inspection/status` | — | `—` | `inspection::get_inspection_status` |
| `GET /api/v1/inspection/tasks` | — | `—` | `inspection::get_inspection_tasks` |
| `POST /api/v1/inspection/tasks` | — | `—` | `inspection::post_inspection_task` |
| `GET /api/v1/inspection/tasks/{task_id}` | — | `—` | `inspection::get_inspection_task` |
| `POST /api/v1/inspection/tasks/{task_id}/cancel` | — | `—` | `inspection::post_inspection_task_cancel` |
| `POST /api/v1/inspection/tasks/{task_id}/pause` | — | `—` | `inspection::post_inspection_task_pause` |
| `GET /api/v1/inspection/tasks/{task_id}/report` | — | `—` | `inspection::get_inspection_task_report` |
| `POST /api/v1/inspection/tasks/{task_id}/resume` | — | `—` | `inspection::post_inspection_task_resume` |
| `POST /api/v1/instruction` | — | `—` | `agent::post_instruction` |
| `POST /api/v1/lease` | — | `—` | `mode::post_lease` |
| `POST /api/v1/localization/initial-pose` | — | `—` | `localization::post_initial_pose` |
| `POST /api/v1/localization/map-tracking` | — | `—` | `localization::post_map_tracking` |
| `POST /api/v1/localization/relocalizations` | — | `—` | `localization::post_relocalize` |
| `POST /api/v1/localization/relocalize` | — | `—` | `localization::post_relocalize` |
| `POST /api/v1/localization/reset` | — | `—` | `localization::post_localization_reset` |
| `GET /api/v1/localization/status` | — | `—` | `localization::get_localization_status` |
| `GET /api/v1/locations` | — | `—` | `maps::get_locations` |
| `POST /api/v1/locations` | — | `—` | `maps::post_location` |
| `DELETE /api/v1/locations/{name}` | — | `—` | `maps::delete_location` |
| `PUT /api/v1/locations/{name}` | — | `—` | `maps::put_location` |
| `DELETE /api/v1/logs` | — | `—` | `diagnostics::delete_logs` |
| `GET /api/v1/logs` | — | `—` | `diagnostics::get_logs` |
| `POST /api/v1/logs` | — | `—` | `diagnostics::post_logs` |
| `GET /api/v1/logs/export` | — | `—` | `diagnostics::get_logs_export` |
| `GET /api/v1/map/global/points` | — | `—` | `maps::get_global_map_points` |
| `GET /api/v1/map/points` | — | `—` | `maps::get_map_points` |
| `POST /api/v1/map/rename` | — | `—` | `maps::post_rename_map_legacy` |
| `POST /api/v1/map/save` | — | `—` | `maps::post_save_map` |
| `POST /api/v1/map_cloud/reset` | — | `—` | `maps::post_map_cloud_reset` |
| `GET /api/v1/maps` | — | `—` | `maps::get_maps` |
| `GET /api/v1/maps/active` | — | `—` | `maps::get_active_map` |
| `POST /api/v1/maps/import_pcd` | — | `—` | `maps::post_import_pcd` |
| `POST /api/v1/maps/load` | — | `—` | `maps::post_load_map` |
| `GET /api/v1/maps/operations` | — | `—` | `maps::get_map_operations` |
| `GET /api/v1/maps/operations/{operation_id}` | — | `—` | `maps::get_map_operation` |
| `GET /api/v1/maps/operations/{operation_id}/source/pcd` | — | `—` | `maps::get_map_operation_source_pcd` |
| `POST /api/v1/maps/operations/{operation_id}/{action}` | — | `—` | `maps::post_map_operation_action` |
| `POST /api/v1/maps/save` | — | `—` | `maps::post_save_map` |
| `DELETE /api/v1/maps/{name}` | — | `—` | `maps::delete_map` |
| `POST /api/v1/maps/{name}/build_occupancy` | — | `—` | `maps::post_build_occupancy` |
| `POST /api/v1/maps/{name}/build_octomap` | — | `—` | `maps::post_build_octomap` |
| `GET /api/v1/maps/{name}/chunks` | — | `—` | `maps::get_map_chunks` |
| `POST /api/v1/maps/{name}/crop` | — | `—` | `maps::post_crop_map` |
| `POST /api/v1/maps/{name}/edit_preview` | — | `—` | `maps::post_edit_preview` |
| `DELETE /api/v1/maps/{name}/glass` | — | `—` | `maps::delete_map_glass` |
| `GET /api/v1/maps/{name}/glass` | — | `—` | `maps::get_map_glass` |
| `PUT /api/v1/maps/{name}/glass` | — | `—` | `maps::put_map_glass` |
| `DELETE /api/v1/maps/{name}/glass/{barrier_id}` | — | `—` | `maps::delete_map_glass_by_id` |
| `POST /api/v1/maps/{name}/mark_zone` | — | `—` | `maps::post_mark_zone` |
| `GET /api/v1/maps/{name}/minimap` | — | `—` | `maps::get_map_minimap` |
| `DELETE /api/v1/maps/{name}/no_go` | — | `—` | `maps::delete_map_no_go` |
| `GET /api/v1/maps/{name}/no_go` | — | `—` | `maps::get_map_no_go` |
| `PUT /api/v1/maps/{name}/no_go` | — | `—` | `maps::put_map_no_go` |
| `DELETE /api/v1/maps/{name}/no_go/{region_id}` | — | `—` | `maps::delete_map_no_go_by_id` |
| `GET /api/v1/maps/{name}/octomap` | — | `—` | `maps::get_map_octomap` |
| `GET /api/v1/maps/{name}/pcd` | — | `—` | `maps::get_map_pcd` |
| `GET /api/v1/maps/{name}/points` | — | `—` | `maps::get_saved_map_points` |
| `DELETE /api/v1/maps/{name}/pois` | — | `—` | `maps::delete_map_poi_query` |
| `GET /api/v1/maps/{name}/pois` | — | `—` | `maps::get_map_pois` |
| `POST /api/v1/maps/{name}/pois` | — | `—` | `maps::post_map_poi` |
| `DELETE /api/v1/maps/{name}/pois/{poi_id}` | — | `—` | `maps::delete_map_poi_by_id` |
| `GET /api/v1/maps/{name}/preview` | — | `—` | `maps::get_saved_map_preview` |
| `POST /api/v1/maps/{name}/rename` | — | `—` | `maps::post_rename_map` |
| `POST /api/v1/maps/{name}/save_as` | — | `—` | `maps::post_save_as` |
| `GET /api/v1/maps/{name}/scene-assets` | — | `—` | `maps::get_map_scene_assets` |
| `GET /api/v1/maps/{name}/stairs` | — | `—` | `maps::get_map_stairs` |
| `DELETE /api/v1/maps/{name}/stairs/{stair_id}` | — | `—` | `maps::delete_map_stair` |
| `PUT /api/v1/maps/{name}/stairs/{stair_id}` | — | `—` | `maps::put_map_stair` |
| `GET /api/v1/maps/{name}/surface` | — | `—` | `maps::get_map_surface` |
| `POST /api/v1/maps/{name}/validate_plan` | — | `—` | `maps::post_validate_plan` |
| `POST /api/v1/maps/{name}/voxels/edit` | — | `—` | `maps::post_mark_zone` |
| `GET /api/v1/maps/{name}/voxels/edits` | — | `—` | `maps::get_map_voxel_edits` |
| `GET /api/v1/measurements` | — | `—` | `diagnostics::get_measurements` |
| `GET /api/v1/measurements/{id}` | — | `—` | `diagnostics::get_measurement_by_id` |
| `GET /api/v1/metrics` | — | `—` | `health::get_metrics` |
| `GET /api/v1/mode` | — | `—` | `mode::get_mode` |
| `POST /api/v1/mode` | — | `—` | `mode::post_mode_switch` |
| `POST /api/v1/mode/stop` | — | `—` | `mode::post_mode_stop` |
| `POST /api/v1/mode/switch` | — | `—` | `mode::post_mode_switch` |
| `POST /api/v1/motion/motors/disable` | — | `—` | `commands::post_motors_disable` |
| `POST /api/v1/motion/motors/enable` | — | `—` | `commands::post_motors_enable` |
| `POST /api/v1/motion/profile` | — | `—` | `commands::post_command_gait` |
| `POST /api/v1/motion/sit` | — | `—` | `commands::post_motion_sit` |
| `POST /api/v1/motion/stand` | — | `—` | `commands::post_motion_stand` |
| `POST /api/v1/motion/stop` | — | `—` | `safety::post_stop` |
| `POST /api/v1/navigate/click` | — | `—` | `navigation::post_nav_goal` |
| `POST /api/v1/navigation/cancel` | — | `—` | `navigation::post_nav_cancel` |
| `GET /api/v1/navigation/dds_snapshot` | — | `—` | `navigation::get_nav_dds_snapshot` |
| `POST /api/v1/navigation/goal` | — | `—` | `navigation::post_nav_goal` |
| `POST /api/v1/navigation/goal_candidate` | — | `—` | `navigation::post_nav_goal_candidate` |
| `GET /api/v1/navigation/goals/{request_id}` | — | `—` | `navigation::get_nav_goal_status` |
| `POST /api/v1/navigation/plan` | — | `—` | `navigation::post_nav_plan` |
| `POST /api/v1/navigation/plan/multi` | — | `—` | `waypoints::post_nav_plan_multi` |
| `POST /api/v1/navigation/resume` | — | `—` | `navigation::post_nav_resume` |
| `GET /api/v1/navigation/status` | — | `—` | `navigation::get_nav_status` |
| `GET /api/v1/navigation/tasks` | — | `—` | `navigation::get_nav_tasks` |
| `POST /api/v1/navigation/tasks` | — | `—` | `navigation::post_nav_tasks` |
| `GET /api/v1/navigation/tasks/{task_id}` | — | `—` | `navigation::get_nav_task` |
| `POST /api/v1/navigation/tasks/{task_id}/cancel` | — | `—` | `navigation::post_nav_task_cancel` |
| `POST /api/v1/navigation/tasks/{task_id}/pause` | — | `—` | `navigation::post_nav_task_pause` |
| `POST /api/v1/navigation/tasks/{task_id}/resume` | — | `—` | `navigation::post_nav_task_resume` |
| `POST /api/v1/navigation/tasks/{task_id}/speed-limit` | — | `—` | `navigation::post_nav_task_speed_limit` |
| `GET /api/v1/navigation/waypoints` | — | `—` | `waypoints::get_nav_waypoints` |
| `POST /api/v1/navigation/waypoints` | — | `—` | `waypoints::post_nav_waypoints` |
| `POST /api/v1/navigation/waypoints/append` | — | `—` | `waypoints::post_nav_waypoints_append` |
| `POST /api/v1/navigation/waypoints/cancel` | — | `—` | `waypoints::post_nav_waypoints_cancel` |
| `DELETE /api/v1/navigation/waypoints/checkpoint` | — | `—` | `waypoints::delete_nav_waypoints_checkpoint` |
| `GET /api/v1/navigation/waypoints/checkpoint` | — | `—` | `waypoints::get_nav_waypoints_checkpoint` |
| `POST /api/v1/navigation/waypoints/checkpoint/resume` | — | `—` | `waypoints::post_nav_waypoints_resume_checkpoint` |
| `POST /api/v1/navigation/waypoints/heartbeat` | — | `—` | `waypoints::post_nav_waypoints_heartbeat` |
| `POST /api/v1/navigation/waypoints/jump` | — | `—` | `waypoints::post_nav_waypoints_jump` |
| `POST /api/v1/navigation/waypoints/pause` | — | `—` | `waypoints::post_nav_waypoints_pause` |
| `POST /api/v1/navigation/waypoints/resume` | — | `—` | `waypoints::post_nav_waypoints_resume` |
| `POST /api/v1/navigation/waypoints/resume-checkpoint` | — | `—` | `waypoints::post_nav_waypoints_resume_checkpoint` |
| `POST /api/v1/navigation/waypoints/skip` | — | `—` | `waypoints::post_nav_waypoints_skip` |
| `ANY /api/v1/observations` | — | `—` | `realtime::proxy_agent_upstream` |
| `ANY /api/v1/observations/{*path}` | — | `—` | `realtime::proxy_agent_upstream` |
| `POST /api/v1/openxnav/start` | — | `—` | `geography::post_geo_navigate` |
| `GET /api/v1/openxnav/status` | — | `—` | `geography::get_geo_status` |
| `POST /api/v1/openxnav/stop` | — | `—` | `geography::post_geo_stop` |
| `GET /api/v1/path` | — | `—` | `health::get_path` |
| `GET /api/v1/readiness` | — | `—` | `health::get_readiness` |
| `GET /api/v1/realtime/events` | — | `—` | `realtime::sse_events` |
| `GET /api/v1/recordings` | — | `—` | `recordings::get_recordings` |
| `GET /api/v1/recordings/blackbox` | — | `—` | `recordings::get_blackbox_status` |
| `POST /api/v1/recordings/blackbox/save` | — | `—` | `recordings::post_blackbox_save` |
| `POST /api/v1/recordings/blackbox/start` | — | `—` | `recordings::post_blackbox_start` |
| `GET /api/v1/recordings/catalog` | — | `—` | `recordings::get_recordings_catalog` |
| `POST /api/v1/recordings/start` | — | `—` | `recordings::post_recordings_start` |
| `GET /api/v1/recordings/status` | — | `—` | `recordings::get_recordings_status` |
| `POST /api/v1/recordings/stop` | — | `—` | `recordings::post_recordings_stop` |
| `GET /api/v1/recordings/streams` | — | `—` | `recordings::get_recordings_streams` |
| `DELETE /api/v1/recordings/{id}` | — | `—` | `recordings::delete_recording` |
| `GET /api/v1/recordings/{id}` | — | `—` | `recordings::get_recording_detail` |
| `GET /api/v1/recordings/{id}/archive` | — | `—` | `recordings::get_recording_archive` |
| `GET /api/v1/recordings/{id}/camera-frame` | — | `—` | `recordings::get_recording_camera_frame` |
| `GET /api/v1/recordings/{id}/events` | — | `—` | `recordings::get_recording_events` |
| `GET /api/v1/recordings/{id}/files/{*artifact_path}` | — | `—` | `recordings::get_recording_file` |
| `GET /api/v1/recordings/{id}/scene` | — | `—` | `recordings::get_recording_scene` |
| `GET /api/v1/recordings/{id}/scene-info` | — | `—` | `recordings::get_recording_scene_info` |
| `GET /api/v1/recordings/{id}/series` | — | `—` | `recordings::get_recording_series` |
| `GET /api/v1/recordings/{id}/summary` | — | `—` | `recordings::get_recording_summary` |
| `POST /api/v1/recordings/{id}/validate` | — | `—` | `recordings::post_recording_validate` |
| `GET /api/v1/robot/capabilities` | — | `—` | `diagnostics::get_robot_capabilities` |
| `GET /api/v1/robot/imu` | — | `—` | `diagnostics::get_robot_imu` |
| `GET /api/v1/robot/imu/live` | — | `—` | `diagnostics::get_robot_imu` |
| `GET /api/v1/robot/sensors/{sensor_id}` | — | `—` | `diagnostics::get_robot_sensor` |
| `GET /api/v1/runtime/dataflow` | — | `—` | `diagnostics::get_runtime_dataflow` |
| `POST /api/v1/runtime/dataflow/subscribe` | — | `—` | `diagnostics::post_runtime_dataflow_subscribe` |
| `GET /api/v1/runtime/dataflow/topic` | — | `—` | `diagnostics::get_runtime_dataflow_topic` |
| `GET /api/v1/safety` | — | `—` | `safety::get_safety` |
| `POST /api/v1/safety/estop` | — | `—` | `safety::post_estop` |
| `POST /api/v1/safety/estop/release` | — | `—` | `safety::post_estop_release` |
| `GET /api/v1/safety/modes/estop` | — | `—` | `safety::get_safety` |
| `POST /api/v1/safety/modes/estop` | — | `—` | `safety::post_estop` |
| `GET /api/v1/scene_graph` | — | `—` | `health::get_scene_graph` |
| `GET /api/v1/sensors/{sensor_id}` | — | `—` | `diagnostics::get_robot_sensor` |
| `POST /api/v1/sensors/{sensor_id}/control` | — | `—` | `diagnostics::post_sensor_control` |
| `GET /api/v1/services/status` | — | `—` | `health::get_services_status` |
| `GET /api/v1/session` | — | `—` | `health::get_session` |
| `GET /api/v1/slam/maps` | — | `—` | `maps::get_maps` |
| `GET /api/v1/slam/status` | — | `—` | `localization::get_localization_status` |
| `GET /api/v1/state` | — | `—` | `health::get_status` |
| `GET /api/v1/status` | — | `—` | `health::get_status` |
| `POST /api/v1/stop` | — | `—` | `safety::post_estop` |
| `GET /api/v1/teleop/ws` | — | `—` | `commands::ws_teleop` |
| `GET /api/v1/video/status` | — | `—` | `realtime::get_video_status` |
| `POST /api/v1/video/whep` | — | `—` | `realtime::proxy_whep_offer` |
| `DELETE /api/v1/video/whep/{*tail}` | — | `—` | `realtime::proxy_whep_session` |
| `PATCH /api/v1/video/whep/{*tail}` | — | `—` | `realtime::proxy_whep_session` |
| `POST /api/v1/visual_servo` | — | `—` | `follow::post_visual_servo` |
| `GET /api/v1/visual_servo/status` | — | `—` | `follow::get_follow_status` |
| `GET /api/v1/visual_servo/target` | — | `—` | `follow::get_visual_servo_target` |
| `DELETE /api/v1/webrtc/sessions/{*tail}` | — | `—` | `realtime::proxy_whep_session` |
| `PATCH /api/v1/webrtc/sessions/{*tail}` | — | `—` | `realtime::proxy_whep_session` |
| `GET /api/v1/webrtc/status` | — | `—` | `realtime::get_video_status` |
| `POST /api/v1/webrtc/whep` | — | `—` | `realtime::proxy_whep_offer` |
| `GET /health` | — | `—` | `health::get_health` |
| `GET /ready` | — | `—` | `health::get_readiness` |
| `GET /robot/meshes/{filename}` | — | `—` | `serve_robot_mesh` |
| `GET /ws/camera` | — | `—` | `realtime::ws_camera` |
| `GET /ws/cloud` | — | `—` | `realtime::ws_cloud` |
| `GET /ws/events` | — | `—` | `realtime::ws_events` |
| `GET /ws/scan` | — | `—` | `realtime::ws_scan` |
| `GET /ws/teleop` | — | `—` | `commands::ws_teleop` |
