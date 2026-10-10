# LingTu Web Dashboard

Status: current Web dashboard contract.

LingTu Web Dashboard is the operator UI for the robot-side Gateway. Its default job is to supervise repeatable field-inspection missions, expose trustworthy evidence, and support safe takeover or recovery.

The dashboard's contract is the Gateway API. Field status reaches Gateway through HostBus/native ABI; ModulePorts are only an in-Host detail. Operators do not inspect ROS 2 topics directly.

## Inspection-First Product Contract

The primary workflow is task → route → point → evidence → review or reinspection. The Web surface should answer what the robot is doing, whether it is safe, who owns motion, and what the operator must do next. Process names, transports, topics, and tuning belong in advanced diagnostics.

The current verified inspection evidence is route, point, action, timestamp, RGB, pose, and detections. Thermal, gas, acoustic or partial-discharge sensing, trend analysis, automatic reports, and work-order integration are target capabilities; do not present them as delivered until Gateway/runtime contracts and field evidence exist.

Operators may work in strong sunlight, low light, gloves, dust, rain, cold, GPS-denied spaces, weak connectivity, and outside direct sight of the robot. Motion controls therefore require explicit intent, visible control ownership, actionable blockers, and feedback that distinguishes command acceptance from physical outcome.

## Run Locally

```bash
cd web
npm install
npm run dev
```

The Vite dev server listens on `http://localhost:3000`. It proxies `/api`, `/ws`, `/mcp`, and `/map` to `ROBOT_HOST`.

PowerShell example:

```powershell
$env:ROBOT_HOST = 'ROBOT_IP_OR_HOSTNAME:5050'
npm run dev
```

Bash example:

```bash
ROBOT_HOST=ROBOT_IP_OR_HOSTNAME:5050 npm run dev
```

On the robot, Gateway serves the production build from `web/dist` at `http://<robot>:5050/`.

## Typography and Interaction

The console serves Inter for Latin text and Noto Sans SC for Simplified Chinese
from `public/assets/fonts`, including their licenses. Font loading is same-origin and
does not require a public font CDN; local system fonts remain the fallback.
Shared `rem` typography tokens in `src/App.css` use 13 px captions, 14 px labels,
and 15 px body text at the default browser scale. Coordinates and telemetry use
tabular numbers; technical identifiers may use the monospace stack. Scene, map,
and inspection surfaces inherit the same light/dark palette.

Single-point and continuous-point controls show actionable feedback next to the
button. A pending pause, resume, or cancel is a request in progress, not proof of
physical movement or a completed task transition. Keyboard focus remains visible,
and reduced-motion preferences disable decorative transitions and entry effects.

The scene starts with the map itself. Its active map and real/sim context appear
in a small canvas overlay, while connection belongs to the Status inspector.
The inspector follows its content height; Layers contains point counts and path
legends beside the display switches. Normal-state banners and the permanent
map footer are omitted. Actionable disconnect or motion-hold feedback remains
visible inside the canvas even while another inspector tab is open.

## Gateway Contract

The dashboard treats Gateway bootstrap as the contract source:

```text
GET /api/v1/app/bootstrap
GET /api/v1/app/capabilities
GET /api/v1/health
GET /ready
```

`src/services/api.ts` uses bootstrap `links` when available and falls back to the current default paths. Do not add new hardcoded REST paths without also exposing or checking the matching bootstrap link.

Runtime dataflow links report what each product stream can expose through Gateway and ModulePort samples. They are the field inspection surface for "is this data moving?", not a ROS 2 topic browser.

Important current links include:

| Link key | Current purpose |
| --- | --- |
| `events` | SSE telemetry stream |
| `cloud_ws`, `camera_ws` | point cloud and camera WebSocket streams |
| `runtime_dataflow`, `runtime_dataflow_topic`, `runtime_dataflow_subscribe` | Read-only motion-path/topic observability and Gateway SSE subscription plan |
| `visual_servo` | Hot target switch for find/follow/stop inside profiles that load `VisualServoModule` |
| `field_check` | Backend product verdict for field/simulation/non-motion readiness |
| `inspection_acceptance` | Read-only no-motion acceptance summary over saved locations and plan previews |
| `inspection_routes`, `inspection_route_detail` | persisted inspection route list, create/update, detail, and delete |
| `inspection_tasks`, `inspection_task_status`, `inspection_task_pause`, `inspection_task_resume`, `inspection_task_cancel` | one task-addressed inspection lifecycle: submit, read native facts, and request control for that exact task |
| `inspection_status` | native route-store and evidence-worker readiness; not task lifecycle truth |
| `session` | read-only Product and localization status |
| `navigation_status`, `navigation_plan`, `navigation_cancel` | planning and autonomy status |
| `goal`, `stop` | navigation goal and stop command |
| `maps`, `map_save`, `map_points` | map list, current Product map, save, live accumulated cloud JSON points |
| `slam_status`, `localization_relocalize`, `localization_map_tracking` | Native SLAM status, relocalization, and map tracking |
| `routecheck_latest` | latest no-motion route preflight evidence for readiness diagnostics |
| `real_runtime_evidence_latest` | latest real target-platform evidence for explicit field-mode status |

The Dataflow tab uses `runtime_dataflow` only as a read-only view of the declared motion path, Product topics, and currently visible Gateway evidence. It does not orchestrate processes or motion. `runtime_dataflow_topic` inspects one stream, and `runtime_dataflow_subscribe` discovers its filtered Gateway SSE URL. The Product Check strip uses the backend `field_check` verdict instead of recomputing it in the browser. There is no arbitrary ModulePort publish, no arbitrary runtime topic publish, and no motion bypass.

Scene's navigation overlay uses JSON points bound to the active map and live
frame. The independent Maps viewer uses `/api/v1/maps/{name}/pcd` for any saved
map, without activating it or placing the live robot in an unverified frame.

During mapping, Scene offers **遥控**, **保存地图**, and **已存地图**. The map
fills the workspace by default; **视图** holds display controls and **状态**
opens the status/layers/operations sidebar. Measured speed and unavailable or
cached local data remain visible with the sidebar closed. Ordinary mapping
clicks only manipulate the view: no probe marker, diagnostic popover or motion
target is created. Cell probing is available only under the existing
`debug_nav` diagnostics on a fresh local projection. Source context stays inside
the map; detailed data status and interpretation belong to Layers/diagnostics.
Saving waits for
the native save operation to succeed before opening that exact map in Maps.
The whole-map viewer's **已保存** disclosure explains **整图快照**: it covers the saved PCD's
extent, with a bounded point sample, and does not update with subsequent scans.
The map-name selector opens the library; selecting a row closes it. Map
management is under each row's **…** button. The viewer opens in **2D** top
view, with **3D** and fit controls; height/color information is collapsed.
**现场** opens Scene's rolling local map again. Viewing saved maps is also
available in observation mode; save and navigation controls are unavailable there.
There is currently no continuous, unsaved global-map stream. Do not present the
mapd local cloud or local projection as the complete mapping history.

In a navigation session, Scene separates target entry into **单点** and
**连续点** modes. **单点** keeps one target draft: a later click replaces the
draft. Selecting a target automatically previews its path; the main action stays
**开始导航**. Planning status or a short failure reason appears beside that
action, with an explicit retry when needed. Coordinates, speed, and arrival
tolerance are available in details. Preview does not command motion; clicking
**开始导航** submits one external navigation goal. **连续点** keeps an ordered draft in the browser,
bound to the active map ID and content epoch. Map clicks append numbered
`x/y/z` points; the operator can move a point up or down, delete it, or clear
the draft. A continuous route requires at least two points; use **单点** for one
destination. The numbered connector is an editing aid, not a planned path.
Scene does not preview every leg before start; the native executor plans each
leg when that point becomes current.
Changing the active map identity clears that draft.

There is no separate save step in Scene. On the first **开始路线** or after an
edit, Scene saves one native inspection route and immediately submits that
saved revision once. The route remains in the persisted route list; an
unchanged draft may reuse that revision after its task terminates. The native
inspection executor owns point
advancement, arrival handling, and the task result; the browser only follows
the returned `task_id` and sends pause, resume, or cancel commands for that same
task. The single-target speed selector does not configure the route; continuous
execution uses the active runtime's path-following speed limit. A submission
response is an acknowledgement, not route completion. The route snapshot cannot
be edited while its task is running. This interaction contract is not evidence
of MuJoCo or supervised field-motion acceptance.

The console shows the current task, map, localization backend, and readiness.
It does not expose Product lifecycle or copy shell commands. The same console
exposes `visual_servo` find/follow/stop; `find` and `follow`
remain motion-capable commands guarded by Gateway safety policy, while `stop`
only releases visual-servo ownership.

The Inspection tab mounts `InspectionWorkbench`. It lists persisted routes and recently retained tasks, lets the operator explicitly select the task being inspected, loads route revisions, builds routes only from locations bound to the selected map revision, saves or deletes routes, submits a persisted revision as one `task_id`, and shows the bounded native event timeline for that exact task. SSE causes an immediate task refresh but does not itself become task authority. Route editing is no-motion; start and resume are motion-capable; pause and cancel are state-changing controls that reduce or stop motion.

The default inspection view keeps route selection, task selection, confirmed progress, and available task controls together. Route editing, detailed results, evidence, and runtime diagnostics are collapsed until requested; errors and required operator actions remain visible. The global emergency stop remains in the top bar, while the duplicate runtime footer is hidden on this page.

If manual takeover paused a task, the console shows a separate “Release manual control” action. That releases the safety-plane latch only; it never resumes the inspection task implicitly. The operator then submits the selected task's resume command and waits for a native event. A native command rejection is shown as a task conflict, not as a false claim that the endpoint is down.

After an ordinary workspace remount or full-page reload, re-entering **连续点**
queries the active map's task projection to restore route controls. It selects a task
only when exactly one nonterminal task exists; multiple candidates remain
unselected. A disconnect preserves an already known `task_id`, disables its
controls, and resumes polling that same task after reconnect. This recovery is
still bounded by Gateway/native task projection. After a Gateway or endpoint
restart, Scene can recover only a nonterminal task that the projection reports;
it does not synthesize state or start a route automatically. There is not yet a
durable task journal or event replay guarantee. Voice/semantic tour start
submits a task, while pause, resume, and cancel require an explicitly selected
task in the console rather than guessing a global "current tour".

`inspection_acceptance` remains a read-only, no-motion diagnostic contract and the browser must not recompute its PASS/FAIL verdict. The operator workbench currently shows checksum-verified RGB, pose, and detection artifacts. It must label missing, stale, unsupported, or invalid evidence instead of implying that planned thermal, gas, acoustic, partial-discharge, reporting, or work-order capabilities are already available.

## Safety Classes

Read-only UI actions:

- Open dashboard, status cards, topbar, Scene view, Map preview, SLAM status.
- Open the Dataflow tab and inspect runtime stream summary/detail.
- Open the Inspection tab to review route definitions, current mission status, and verified evidence; run the separate read-only acceptance diagnostic.
- SSE `/api/v1/events`, point cloud `/ws/cloud`, camera `/ws/camera`.
- Gateway bootstrap, health, readiness, runtime dataflow, map list, map points, navigation status.

State-changing but no robot motion:

- Save, rename, or delete a map.
- Create, update, or delete an inspection route.
- Pause or cancel an inspection mission; these controls may reduce or stop existing motion but never initiate it.
- Manual or auto relocalization.
- Reset accumulated map cloud.
- Execute a product mode switch that only plans, stops current motion, or cold-restarts services without publishing a navigation goal.
- Send Visual Servo `stop`.

Robot motion capable:

- Send navigation goal from Scene view or slash command.
- Start exploration after safety/session gates pass.
- Start or resume a persisted inspection route revision.
- Teleop or any command that enters autonomous motion.
- Execute a product mode that starts an exploration/navigation behavior, or send Visual Servo `find`/`follow`.

Saved-map preview does not activate a map or relocalize the robot. Product
lifecycle changes remain outside this dashboard and use ProductControl.
Goal and inspection motion controls must remain disabled when Gateway reports
readiness blockers, localization loss, missing odometry, unsupported evidence
actions, or an incompatible control owner.

Command acceptance is not physical outcome confirmation. A command toast reports submitted, rejected, or failed; task state must then be confirmed by the native inspection event stream. In particular, `CANCELLED` is valid only after the native endpoint records its stop evidence.

State-changing communication is limited to Gateway's whitelisted commands, such as goal, stop, map, and SLAM operations. The dashboard must not provide arbitrary publish into ModulePorts or runtime topics.

## Sunrise No-Motion Smoke

Use `NO_PROXY` on sunrise because local Gateway requests can otherwise be routed through the configured HTTP proxy.

```bash
export LINGTU_ROBOT_HOST=ROBOT_IP_OR_HOSTNAME
export GATEWAY_URL="http://${LINGTU_ROBOT_HOST}:5050"
NO_PROXY=127.0.0.1,localhost,"$LINGTU_ROBOT_HOST" \
no_proxy=127.0.0.1,localhost,"$LINGTU_ROBOT_HOST" \
curl -sS "${GATEWAY_URL}/api/v1/app/bootstrap" >/tmp/lingtu_bootstrap.json
```

From this repo, the read-only contract smoke is:

```bash
cd web
GATEWAY_URL=http://ROBOT_IP_OR_HOSTNAME:5050 npm run smoke:gateway
```

If you are running it directly on sunrise, prefer:

```bash
cd ~/data/inovxio/lingtu/web
NO_PROXY=127.0.0.1,localhost \
no_proxy=127.0.0.1,localhost \
GATEWAY_URL=http://127.0.0.1:5050 npm run smoke:gateway
```

## Validate

```bash
cd web
npm run lint
npm run smoke:dataflow-ui
npx tsc -b --pretty false
npm run build
```

`npm run smoke:gateway` is intentionally not part of build because it requires a live Gateway.
`npm run smoke:dataflow-ui` is a dependency-free static contract check for the read-only Dataflow and inspection-acceptance surfaces.

## Source Map

| Path | Purpose |
| --- | --- |
| `src/App.tsx` | top-level tab layout and bootstrapping |
| `src/hooks/useSSE.ts` | bootstrap, capabilities, traffic, and telemetry stream |
| `src/services/api.ts` | centralized REST client and command receipt formatting |
| `src/components/SceneView.tsx` | 3D scene, single-target and continuous-route controls, saved map drawer, map/SLAM actions |
| `src/services/routeDraft.ts` | ordered continuous-route draft operations and one save-then-start submission |
| `src/components/MapView.tsx` | saved map CRUD and point cloud preview |
| `src/components/RobotStatusPanel.tsx` | current Product, environment, readiness, localization, and map status |
| `src/components/SlamStatusPanel.tsx` | read-only native SLAM metrics and relocalization action |
| `src/components/RuntimeDataflowView.tsx` | read-only Product motion/topic observability |
| `src/components/InspectionWorkbench.tsx` | persisted inspection route editing, native mission control, status, and verified evidence review |
| `scripts/gateway-smoke.mjs` | read-only Gateway contract smoke |

## Notes

- Keep command buttons bound to Gateway readiness, session gates, and control ownership.
- Keep no-motion actions explicit and confirmed when they alter robot state.
- Do not send a navigation goal until localization is tracking and `/ready` is 200.
- Treat ROS 2/GZ/simulation topics as adapter details; the dashboard entry point remains the Gateway API.


### Scene workspace controls

The map toolbar toggles the inspector and camera. Closing the inspector gives
its width back to the map; opening the camera also opens the inspector. Layers
provides neutral/height point coloring, which changes rendering only.

Single-goal selection and execution use the same bottom-left task area. Target
settings hold speed, arrival radius and height; **清除目标** removes the draft,
while **取消任务** addresses an already submitted task. **停止** remains fixed
outside the collapsible launcher. Execution state comes from the existing task
endpoint, not from accepting the Start request. In continuous-point mode, click
a numbered list entry to center the view; this does not submit a motion goal.
