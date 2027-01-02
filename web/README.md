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

```bash
ROBOT_HOST=ROBOT_IP_OR_HOSTNAME:5050 npm run dev
# PowerShell: $env:ROBOT_HOST = 'ROBOT_IP_OR_HOSTNAME:5050'; npm run dev
```

On the robot, Gateway serves the production build from `web/dist` at `http://<robot>:5050/`.

## Typography and Interaction

Shared typography tokens (self-hosted Inter + Noto Sans SC under
`public/assets/fonts`, light/dark palette, floating-card dimensions, and
`localStorage` cloud display preferences) are owned by [`DESIGN.md`](DESIGN.md).
Normal-state banners stay omitted while disconnect/motion-hold feedback and
global **停止** remain always reachable.

## Gateway Contract

The dashboard treats Gateway bootstrap as the contract source:

```text
GET /api/v1/app/bootstrap
GET /api/v1/app/capabilities
GET /api/v1/health
GET /ready
```

`src/services/api.ts` uses bootstrap `links` when available and falls back to the current default paths. Do not add new hardcoded REST paths without also exposing or checking the matching bootstrap link.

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

### Workspace surfaces

Scene's navigation overlay uses JSON points bound to the active map and live
frame; the independent Maps viewer (`/?tab=map&map=MAP_ID`) reads any saved
map's native PCD via `/api/v1/maps/{name}/pcd` (binary 500k / ASCII 300k
display budgets, `map_id`/`content_epoch`/`frame_id` headers, aborting stale
requests on switch) without activating it or placing the live robot in an
unverified frame.

- **Scene mapping & navigation**: Workflow controls (**开始建图** / **遥控** /
  **保存地图** / **单点** / **连续点** / **人工接管**) and `navd` authority rules
  are owned by [`docs/operations.md`](../docs/operations.md#build-save-and-reload-a-map).
  **保存路线** persists a draft without motion; **开始路线** submits one saved
  revision to the native inspection executor (the browser tracks the returned
  `task_id` only). Changing the active map clears unsaved drafts; remount/reload
  recovers a nonterminal task only when Gateway projection reports a single
  candidate.
- **Mode switching & Visual Servo**: The console submits online mode switches
  via `/api/v1/mode/switch` (full stack `up`/`down` stays outside the dashboard
  in `scripts/lingtu`) and exposes `visual_servo` `find`/`follow`/`stop`.
- **Inspection workbench** (`MapInspectionPoints.tsx`, `InspectionCalendar.tsx`):
  Manages map-bound persisted routes, submits a revision as one `task_id`, shows
  checksum-verified RGB/pose/detection evidence (labelling missing, stale, or
  unsupported evidence explicitly), and displays the read-only
  `inspection_acceptance` verdict from Gateway without recomputing PASS/FAIL.
- **Display & height controls**: Visual styling, floating-card specs, palette
  presets, and `localStorage` display preferences belong to [`DESIGN.md`](DESIGN.md).
  **高度视图** (**所有高度** / **跟随** / **固定**) and saved-map Z clipping
  change display rendering and picking exclusion only; they never modify source
  PCD, `.nav/` navigation caches, SLAM, or planner collision inputs.
- **Camera preview**: Scene opens WHEP camera preview (`GET /api/v1/webrtc/status`,
  `POST /api/v1/webrtc/whep`) with `/ws/camera` binary JPEG fallback on missing
  initial frames or 3 s stalls; closing the preview releases the WHEP session
  without stopping the camera process or recording.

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
- Execute an online mode switch (`/api/v1/mode/switch`) that stops current motion and reconfigures resident services without publishing a navigation goal.
- Send Visual Servo `stop`.

Robot motion capable:

- Send navigation goal from Scene view or slash command.
- Start exploration after safety/session gates pass.
- Start or resume a persisted inspection route revision.
- Teleop or any command that enters autonomous motion.
- Execute a product mode that starts an exploration/navigation behavior, or send Visual Servo `find`/`follow`.

Saved-map preview does not activate a map or relocalize the robot. Goal and
inspection motion controls remain disabled when Gateway reports readiness
blockers, localization loss, missing odometry, unsupported evidence actions, or
an incompatible control owner. Command acceptance is not physical outcome
confirmation: `CANCELLED` is valid only after the native endpoint records stop
evidence. State-changing communication is restricted to Gateway's whitelisted
commands.

## Robot No-Motion Smoke

Use `NO_PROXY` on the robot host when an HTTP proxy is configured locally:

```bash
export LINGTU_ROBOT_HOST=ROBOT_IP_OR_HOSTNAME
export GATEWAY_URL="http://${LINGTU_ROBOT_HOST}:5050"
NO_PROXY=127.0.0.1,localhost,"$LINGTU_ROBOT_HOST" \
no_proxy=127.0.0.1,localhost,"$LINGTU_ROBOT_HOST" \
curl -sS "${GATEWAY_URL}/api/v1/app/bootstrap" >/tmp/lingtu_bootstrap.json
```

From this repo, run the read-only contract smoke:

```bash
cd web
GATEWAY_URL=http://ROBOT_IP_OR_HOSTNAME:5050 npm run smoke:gateway
```

## Validate

```bash
cd web
npm test
npm run lint
npm run smoke:dataflow-ui
npx tsc -b --pretty false
npm run build
```

`npm run smoke:gateway` is intentionally not part of build because it requires a
live Gateway.

## Source Map

| Path | Purpose |
| --- | --- |
| `src/App.tsx` | top-level tab layout and bootstrapping |
| `src/hooks/useSSE.ts` | bootstrap, capabilities, traffic, and telemetry stream |
| `src/services/api.ts` | centralized REST client and command receipt formatting |
| `src/components/SceneView.tsx` | 3D scene, single-target and continuous-route controls, saved map drawer, map/SLAM actions |
| `src/services/routeDraft.ts` | ordered continuous-route draft operations and one save-then-start submission |
| `src/components/MapView.tsx` | saved map CRUD and point cloud preview (`MapLibrary.tsx`, `MapEditor.tsx`, `PointCloudViewer.tsx`) |
| `src/components/CurrentTaskCard.tsx` | current task progress, pause/resume/cancel, and active status |
| `src/components/LocalizationCard.tsx` | localization status and relocalization controls |
| `src/components/SlamStatusPanel.tsx` | read-only native SLAM metrics and relocalization action |
| `src/components/RuntimeDataflowView.tsx` | read-only Product motion/topic observability |
| `src/components/MapInspectionPoints.tsx` | map-bound inspection points and schedules (`InspectionCalendar.tsx`) |
| `src/components/RecordingPanel.tsx` | live stream telemetry, recording control, and historical playback (`RecordingHistory.tsx`) |
| `src/components/AgentConversation.tsx` | natural-language operator conversation & recipe UI |
| `src/components/GeographicPlanner.tsx` | geographic map search and waypoint planning panel |
| `src/components/TeleopPanel.tsx` | keyboard and gamepad manual takeover controls |
| `scripts/gateway-smoke.mjs` | read-only Gateway contract smoke |

## Local video fixture

`tests/fixtures/video-check.html` and `tests/fixtures/video-check.py` mount
`CameraFeed` against a synthetic SHM source (`lingtu_camera_webrtc`, built via
[`build_camera_video.sh`](../scripts/build/build_camera_video.sh)) plus a blue
`/ws/camera` JPEG fallback to test browser WebRTC negotiation, stall recovery,
and peer teardown without starting a physical camera or Host. Run
`uv run --locked python web/tests/fixtures/video-check.py gateway --help` for
fixture options.
