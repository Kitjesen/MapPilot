# API

**Status:** Current generated interface reference
**Audience:** SDK, Web, MCP, Gateway, and integration developers
**Runs on:** One LingTu Host in `env=real` or `env=sim`

This file combines the maintained integration contract with inventories
generated from source. Do not hand-edit the method or route tables; run
`python tools/docs/extract_api_docs.py`.

## Integration boundaries

| Surface | Endpoint | Owner |
| --- | --- | --- |
| REST and SSE | `http://<host>:5050` | Gateway routes and projections |
| MCP | `http://<host>:8090/mcp` | `@skill` methods discovered in the Host |
| Python SDK/CLI | `lingtu-sdk` and `lingtu.sdk` | Typed client facade |
| Camera Web media | go2rtc WHEP with Gateway JPEG fallback | Optional media sidecar plus Gateway |

Gateway submits typed intent and projects runtime facts. It does not
own Product lifecycle, maps, planning, final motion, or hardware.

Product lifecycle uses `lingtu` / `python -m lingtu.control`, not REST
service orchestration assembled by a client.
Web mode switches use the separate loopback ProductControl transport:
`GET /api/v1/product-control` returns current session/operation;
`POST /api/v1/product-control/switch` accepts `request_id`, `product`
(`map` or `nav`), `map_name` (required for nav), and
`expected_product_session_id` (empty only when no Product is running).
`GET /api/v1/product-control/operations/{request_id}` retrieves the receipt.
Gateway only forwards these requests. A 202 response is admission, not
completion. Query until `succeeded`, `failed`, or `interrupted`; reconnects
must query the original ID, not create another switch. A successful switch
does not authorize robot motion. See [Operations](./operations.md#web-mapping-and-navigation-switches).

External map integrations operate on the canonical map identity
`map_id + content_epoch` and maintained artifact contracts. They must
not invent version directories or bypass ProductControl activation.

Map saves are durable operations. A successful admission is not a completed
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

## Generation

```bash
python tools/docs/extract_api_docs.py
python tools/docs/extract_api_docs.py --check
```

## Navigation status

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
E-stop, takeover, and InputGate holds change control or motion; they do not fake
a task pause. `QUIET` is only a fresh odometry observation and is not equivalent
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

The Python SDK exposes `inspection_routes`, `start_inspection`,
`inspection_task`, `pause_inspection`, `resume_inspection`,
`cancel_inspection`, and `inspection_report`; AsyncLingTuClient delegates
the same operations. The CLI exposes the corresponding `inspection-*`
commands. The former `batch_go` Python waypoint loop has been removed.
Use a stored native route instead; `go` and `wait_until_arrived` remain
available for single-goal navigation.

```python
from lingtu.sdk import LingTuClient

robot = LingTuClient("robot-host")
routes = robot.inspection_routes()
# Select an existing route from routes before starting it.
result = robot.start_inspection("saved-route-id")
if result.ok and result.task_id:
    status = robot.inspection_task(result.task_id)
```

## MCP tools

This inventory is generated from `@skill` decorators. The Host exposes
these methods through MCP JSON-RPC on port 8090 and to the Agent loop.

## src/decision/modules/agent_planner.py
_AgentPlannerModule - multi-turn agent loop for complex instructions._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `run_agent_task` | `AgentPlannerModule` | `instruction: str` | `str` | Replace the current Agent task and return its cancellation identity. |
| `cancel_agent_task` | `AgentPlannerModule` | `run_id: str` | `str` | Cancel only the specified Agent task; the result does not prove physical stopping. |
| `get_agent_status` | `AgentPlannerModule` | — | `str` | Report loop state separately from verified motion and its native task. |

## src/decision/modules/semantic_planner.py
_SemanticPlannerModule - unified semantic planning in one Module._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `send_instruction` | `SemanticPlannerModule` | `text: str` | `str` | Send a natural language navigation instruction to the semantic planner. |
| `get_planner_status` | `SemanticPlannerModule` | — | `str` | Return current semantic planner state and counters. |
| `get_scene_objects` | `SemanticPlannerModule` | — | `str` | Return the latest scene graph objects for facade/API clients. |
| `decompose_task` | `SemanticPlannerModule` | `instruction: str` | `str` | Parse an instruction into a symbolic task plan without scene grounding. |
| `resolve_task_step` | `SemanticPlannerModule` | `task_plan: str` | `str` | Ground the active symbolic task step against the current scene. |

## src/decision/modules/visual_servo.py
_Visual servo Module._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `find_object` | `VisualServoModule` | `target: str` | `str` | Trigger visual find mode for a target object. |
| `follow_person` | `VisualServoModule` | `description: str` | `str` | Trigger person following mode. |
| `stop_servo` | `VisualServoModule` | — | `str` | Stop all visual tracking. |
| `get_servo_status` | `VisualServoModule` | — | `dict` | Return current servo state. |

## src/decision/modules/vla.py
_VLA navigation module._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `vla_navigate` | `VLAModule` | `instruction: str` | `dict` | Send a natural-language navigation instruction to the VLA module. |
| `get_vla_status` | `VLAModule` | — | `dict` | Return current VLA health and metrics. |

## src/explore/tare/module.py
_TAREExplorerModule - connects TARE exploration to LingTu navigation._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `start_tare_exploration` | `TAREExplorerModule` | — | `str` | Send the start signal to the TARE planner. Use this to resume |
| `stop_tare_exploration` | `TAREExplorerModule` | — | `str` | Pause TARE exploration. The planner keeps running but stops |
| `get_tare_status` | `TAREExplorerModule` | — | `str` | Return TARE exploration state: waypoint count, last waypoint age, |

## src/explore/tare/supervisor.py
_ExplorationSupervisorModule — cross-process watchdog for TARE exploration._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `get_exploration_supervisor` | `ExplorationSupervisorModule` | — | `str` | Return the latest exploration supervisor state as JSON. |
| `clear_exploration_fallback` | `ExplorationSupervisorModule` | — | `str` | Reset the fallback_requested flag (use after operator handled). |

## src/gateway/mcp_server.py
_LingTu MCP Server -Model Context Protocol for AI agent control._

| Tool | Module | Parameters | Returns | Description |
| --- | --- | --- | --- | --- |
| `get_health` | `MCPServerModule` | — | `str` | Return full system health: modules, connections, message counts. |
| `list_modules` | `MCPServerModule` | — | `str` | List all deployed modules with layer, port counts, and running state. |
| `get_config` | `MCPServerModule` | — | `str` | Return robot configuration: speed limits, geometry, safety thresholds. |
| `get_robot_position` | `MCPServerModule` | — | `str` | Return the robot's current position (x, y, z) and yaw in map frame. |
| `get_scene_graph` | `MCPServerModule` | — | `str` | Return the current flat or hierarchical scene graph snapshot. |
| `detect_objects` | `MCPServerModule` | `query: str` | `str` | Search the current scene for objects matching *query* (case-insensitive). |
| `query_memory` | `MCPServerModule` | `query: str` | `str` | Search episodic, spatial, and vector memory for past observations. |
| `list_tagged_locations` | `MCPServerModule` | — | `str` | List all named locations tagged by the robot or user. |
| `tag_location` | `MCPServerModule` | `name: str` | `str` | Save the robot's current position under *name* for future navigation. |
| `navigate_to_object` | `MCPServerModule` | `instruction: str` | `str` | Navigate to a described object or place using semantic understanding. |
| `send_instruction` | `MCPServerModule` | `text: str` | `str` | Send a natural language instruction to the semantic planner. |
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
| `navigate_to` | `NavSkills` | `x: float`, `y: float`, `yaw: float`, `z: float \| None` | `str` | Submit a map-frame navigation goal. |
| `stop_navigation` | `NavSkills` | `task_id: str` | `str` | Stop the active navigation mission without invoking hardware E-stop. |
| `cancel_mission` | `NavSkills` | `task_id: str`, `reason: str` | `str` | Cancel the active navigation mission. |
| `get_navigation_status` | `NavSkills` | — | `str` | Return the canonical navigation mission status. |
| `get_navigation_result` | `NavSkills` | `request_id: str` | `str` | Return the native lifecycle result for a request submitted by this adapter. |
| `start_inspection` | `NavSkills` | `route_id: str`, `revision: int` | `str` | Start a stored native inspection route. |
| `navigate_to_deg` | `NavSkills` | `x: float`, `y: float`, `yaw_deg: float`, `z: float \| None` | `str` | Submit a map-frame navigation goal with heading in degrees. |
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

### src/gateway/maps/places.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/places` | List canonical semantic places | `PlaceListResponse` | `get_places` |
| `POST /api/v1/places` | Create or update a canonical semantic place on a native map | `PlaceUpsertResponse` | `post_place` |
| `GET /api/v1/places/resolve` | Resolve a canonical semantic place by name or alias | `PlaceResolveResponse` | `resolve_place` |

### src/gateway/maps/routes.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/map/global/points` | Native online whole-map preview | `—` | `get_global_map_points` |
| `GET /api/v1/map/points` | Map point cloud as JSON (from ikd-tree snapshot) | `MapPointsResponse` | `get_map_points` |
| `POST /api/v1/map/rename` | Rename a saved map | `MapLifecycleResponse` | `rename_map` |
| `POST /api/v1/map/save` | Save current SLAM map | `MapSaveOperationResponse` | `save_map_now` |
| `POST /api/v1/map_cloud/reset` | Clear accumulated map cloud (viz only, SLAM ikd-tree untouched) | `MapLifecycleResponse` | `reset_map_cloud` |
| `GET /api/v1/maps/environment/layers` | Operator-facing environment map layer state | `—` | `get_environment_map_layers` |
| `POST /api/v1/maps/import_pcd` | Import a PCD file into a LingTu map package | `MapLifecycleResponse` | `import_pcd_map` |
| `GET /api/v1/maps/operations` | List durable map-save operations | `MapSaveOperationResponse` | `list_map_operations` |
| `GET /api/v1/maps/operations/{operation_id}` | Get a durable map-save operation | `MapSaveOperationResponse` | `get_map_operation` |
| `POST /api/v1/maps/operations/{operation_id}/cancel` | Cancel a durable map-save operation | `MapSaveOperationResponse` | `cancel_map_operation` |
| `POST /api/v1/maps/operations/{operation_id}/retry` | Retry a failed durable map-save operation | `MapSaveOperationResponse` | `retry_map_operation` |
| `DELETE /api/v1/maps/{name}` | Delete a saved map | `MapLifecycleResponse` | `delete_saved_map` |
| `POST /api/v1/maps/{name}/build_occupancy` | Build a 2D occupancy artifact from a saved map | `MapLifecycleResponse` | `build_saved_map_occupancy` |
| `POST /api/v1/maps/{name}/build_octomap` | Build OctoPlanner3D octomap.ot from saved map.pcd | `MapLifecycleResponse` | `build_saved_map_octomap` |
| `POST /api/v1/maps/{name}/crop` | Crop a saved map point cloud and invalidate derived artifacts | `MapLifecycleResponse` | `crop_saved_map` |
| `POST /api/v1/maps/{name}/mark_zone` | Mark occupied/free/preblocked/traversable zones in the saved OctoMap | `MapLifecycleResponse` | `mark_saved_map_zone` |
| `GET /api/v1/maps/{name}/pcd` | Serve raw PCD file for inline preview | `—` | `get_map_pcd` |
| `GET /api/v1/maps/{name}/points` | Saved map point cloud as JSON | `MapPointsResponse` | `get_saved_map_points` |
| `POST /api/v1/maps/{name}/validate_plan` | Preview a route on the active saved map without publishing a goal | `—` | `validate_saved_map_plan` |
| `POST /api/v1/maps/{name}/voxels/edit` | Edit saved OctoMap voxels for OctoPlanner3D | `MapLifecycleResponse` | `edit_saved_map_voxels` |
| `GET /api/v1/maps/{name}/voxels/edits` | Saved OctoMap voxel edit overlay | `—` | `get_saved_map_voxel_edits` |
| `GET /api/v1/slam/maps` | List maps through native mapd | `MapListResponse` | `slam_maps` |
| `GET /map/viewer` | Interactive 3D map viewer | `—` | `map_viewer` |

### src/gateway/mcp_server.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /capabilities` | — | `—` | `capabilities` |
| `GET /health` | — | `—` | `health` |
| `POST /mcp` | — | `—` | `mcp_endpoint` |

### src/gateway/navigation/diagnostics.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/navigation/dds_snapshot` | Latest navigation data for the native DDS endpoint | `NavigationDdsSnapshotResponse` | `get_navigation_dds_snapshot` |
| `GET /api/v1/path` | Latest planned path | `PathResponse` | `get_path` |

### src/gateway/navigation/routes.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `POST /api/v1/goal` | Send navigation goal | `ControlCommandResponse` | `post_goal` |
| `POST /api/v1/navigate/click` | Navigate to map-viewer click point | `ControlCommandResponse` | `post_navigate_click` |
| `POST /api/v1/navigation/cancel` | Compatibility cancel for the current navigation mission | `ControlCommandResponse` | `post_navigation_cancel` |
| `POST /api/v1/navigation/goal_candidate` | Construct and optionally preview a navigation goal without publishing it | `GoalCandidateResponse` | `post_navigation_goal_candidate` |
| `GET /api/v1/navigation/goals/{request_id}` | Request-correlated native navigation lifecycle status | `NavigationGoalStatusQueryResponse` | `get_navigation_goal_status` |
| `POST /api/v1/navigation/plan` | Preview navigation plan without publishing a goal | `PlanPreviewResponse` | `post_navigation_plan` |
| `POST /api/v1/navigation/resume` | Release a native motion hold without replaying previous motion | `ControlCommandResponse` | `post_navigation_resume` |
| `GET /api/v1/navigation/status` | Public navigation status | `NavigationStatusResponse` | `get_navigation_status` |
| `GET /api/v1/navigation/tasks/{task_id}` | Stable native navigation task lifecycle status | `NavigationTaskStatusQueryResponse` | `get_navigation_task_status` |
| `POST /api/v1/navigation/tasks/{task_id}/cancel` | Request cancellation of one navigation task | `ControlCommandResponse` | `post_navigation_task_cancel` |
| `POST /api/v1/navigation/tasks/{task_id}/pause` | Request a stop-confirmed pause of one navigation task | `ControlCommandResponse` | `post_navigation_task_pause` |
| `POST /api/v1/navigation/tasks/{task_id}/resume` | Request continuation of the same paused navigation task | `ControlCommandResponse` | `post_navigation_task_resume` |

### src/gateway/routes/app.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/app/bootstrap` | App/Web bootstrap snapshot | `AppBootstrapResponse` | `app_bootstrap` |
| `GET /api/v1/app/capabilities` | App/Web API capability manifest | `AppCapabilitiesResponse` | `app_capabilities` |
| `GET /api/v1/app/traffic` | App/Web realtime traffic and client polling policy | `AppTrafficResponse` | `app_traffic` |

### src/gateway/routes/assets.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /robot/meshes/{filename}` | Serve robot STL mesh files | `—` | `serve_robot_mesh` |

### src/gateway/routes/camera.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/camera/snapshot` | Camera JPEG snapshot | `—` | `camera_snapshot` |
| `GET /api/v1/camera/status` | Camera frame availability and rates | `—` | `camera_status` |

### src/gateway/routes/commands.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `POST /api/v1/estop/reset` | Explicitly release the native software emergency-stop latch | `ControlCommandResponse` | `post_estop_reset` |
| `POST /api/v1/instruction` | Natural language navigation instruction | `ControlCommandResponse` | `post_instruction` |
| `POST /api/v1/lease` | Acquire/release/renew control lease | `LeaseResponse` | `post_lease` |
| `POST /api/v1/mode` | Switch operating mode | `ControlCommandResponse` | `post_mode` |
| `POST /api/v1/stop` | Emergency stop | `ControlCommandResponse` | `post_stop` |
| `POST /api/v1/visual_servo` | Set visual servo target | `ControlCommandResponse` | `post_visual_servo` |

### src/gateway/routes/diagnostics.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/diagnostic_pack` | Export diagnostic tarball | `—` | `diagnostic_pack` |
| `POST /api/v1/diagnostics/field-check` | Run read-only product field readiness check | `ProductFieldCheckResponse` | `product_field_check` |
| `GET /api/v1/diagnostics/plugins` | Read registered plugin categories and providers | `—` | `plugin_catalog` |
| `GET /api/v1/diagnostics/real-runtime-evidence/latest` | Read latest Thunder field runtime evidence gate summary | `RealRuntimeEvidenceLatestResponse` | `real_runtime_evidence_latest` |
| `GET /api/v1/diagnostics/routecheck/latest` | Read latest non-motion routecheck summary | `RoutecheckLatestResponse` | `routecheck_latest` |
| `GET /api/v1/diagnostics/runtime-contract` | Read canonical runtime interface contract | `RuntimeContractResponse` | `runtime_contract` |
| `POST /api/v1/inspection/acceptance` | Run read-only inspection acceptance without publishing motion commands | `InspectionAcceptanceResponse` | `inspection_acceptance` |
| `GET /api/v1/runtime/dataflow` | Read-only Product motion and Gateway observability | `RuntimeDataflowResponse` | `get_runtime_dataflow` |
| `POST /api/v1/runtime/dataflow/subscribe` | Create a read-only Gateway SSE subscription plan | `RuntimeDataflowSubscribeResponse` | `post_runtime_dataflow_subscribe` |
| `GET /api/v1/runtime/dataflow/topic` | Inspect one Gateway-observable Product topic | `RuntimeDataflowTopicDetailResponse` | `get_runtime_dataflow_topic` |

### src/gateway/routes/health.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/health` | System health overview | `HealthResponse` | `get_health` |
| `GET /api/v1/metrics` | Operator-facing runtime metrics snapshot | `—` | `get_metrics` |
| `GET /api/v1/readiness` | Client readiness snapshot | `ReadinessResponse` | `api_readiness` |
| `GET /health` | Liveness probe | `LivenessResponse` | `liveness_health` |
| `GET /ready` | Readiness probe | `ReadinessResponse` | `readiness_ready` |

### src/gateway/routes/inspection.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/inspection/evidence` | List recent verified inspection evidence | `—` | `list_inspection_evidence` |
| `GET /api/v1/inspection/evidence/{evidence_id}` | Read one verified inspection evidence manifest | `—` | `get_inspection_evidence` |
| `GET /api/v1/inspection/evidence/{evidence_id}/artifacts/{kind}` | Read one verified inspection evidence artifact | `—` | `get_inspection_evidence_artifact` |
| `GET /api/v1/inspection/routes` | List native inspection routes for a map | `InspectionRouteListResponse` | `list_inspection_routes` |
| `POST /api/v1/inspection/routes` | Create or update a native inspection route | `InspectionRouteResponse` | `put_inspection_route` |
| `DELETE /api/v1/inspection/routes/{route_id}` | Delete one native inspection route | `InspectionCommandResponse` | `delete_inspection_route` |
| `GET /api/v1/inspection/routes/{route_id}` | Read one native inspection route | `InspectionRouteResponse` | `get_inspection_route` |
| `GET /api/v1/inspection/status` | Read native inspection store/status snapshot | `InspectionStatusResponse` | `inspection_status` |
| `GET /api/v1/inspection/tasks` | List retained inspection task projections | `InspectionTaskListResponse` | `list_inspection_tasks` |
| `POST /api/v1/inspection/tasks` | Submit a task-addressed native inspection route | `InspectionTaskCommandResponse` | `start_inspection_task` |
| `GET /api/v1/inspection/tasks/{task_id}` | Read the fact-backed state of one inspection task | `InspectionTaskStatusResponse` | `get_inspection_task` |
| `POST /api/v1/inspection/tasks/{task_id}/cancel` | Request cancellation for one native inspection task | `InspectionTaskCommandResponse` | `cancel_inspection_task` |
| `POST /api/v1/inspection/tasks/{task_id}/pause` | Request pause for one native inspection task | `InspectionTaskCommandResponse` | `pause_inspection_task` |
| `GET /api/v1/inspection/tasks/{task_id}/report` | Read the business result of one inspection task | `InspectionTaskReportResponse` | `get_inspection_task_report` |
| `POST /api/v1/inspection/tasks/{task_id}/resume` | Request resume for one native inspection task | `InspectionTaskCommandResponse` | `resume_inspection_task` |

### src/gateway/routes/operations.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `POST /api/v1/explore/directed` | Set an explicit native TARE exploration direction intent | `DirectedExplorationResponse` | `explore_directed` |
| `POST /api/v1/explore/directed/clear` | Clear the explicit native TARE exploration direction intent | `DirectedExplorationResponse` | `clear_explore_directed` |
| `GET /api/v1/explore/runs` | List recent durable native Explore executions | `ExplorationRunListResponse` | `explore_runs_list` |
| `GET /api/v1/explore/runs/{exploration_run_id}` | Query one durable native Explore execution | `ExplorationRunResponse` | `explore_run_get` |
| `POST /api/v1/explore/start` | Start autonomous frontier exploration | `ExplorationCommandResponse` | `explore_start` |
| `GET /api/v1/explore/status` | Exploration status | `ExplorationStatusResponse` | `explore_status` |
| `POST /api/v1/explore/stop` | Stop autonomous frontier exploration | `ExplorationCommandResponse` | `explore_stop` |
| `POST /api/v1/localization/map-tracking` | Start continuous tracking against the running Product's active map | `LocalizationOperationResponse` | `localization_map_tracking` |
| `POST /api/v1/localization/relocalizations` | Relocalize against the running Product's active map | `LocalizationOperationResponse` | `localization_relocalize` |
| `GET /api/v1/memory/temporal` | Query temporal entity observations | `TemporalMemoryResponse` | `get_temporal_memory` |
| `POST /api/v1/memory/temporal/semantic` | Semantic similarity search over temporal observations | `TemporalMemoryResponse` | `post_temporal_semantic` |
| `POST /api/v1/recordings/start` | Start native MCAP recording | `RecordingOperationResponse` | `recording_start` |
| `GET /api/v1/recordings/status` | Native MCAP recording status | `RecordingStatusResponse` | `recording_status` |
| `POST /api/v1/recordings/stop` | Stop native MCAP recording | `RecordingOperationResponse` | `recording_stop` |
| `GET /api/v1/services/status` | Product service status | `ServiceStatusResponse` | `service_status` |
| `GET /api/v1/slam/status` | SLAM service status | `SlamStatusResponse` | `slam_status` |
| `GET /api/v1/webrtc/go2rtc/status` | Probe the go2rtc sidecar (image transmission fast path) | `Go2RTCStatusResponse` | `get_go2rtc_status` |
| `POST /api/v1/webrtc/whep` | WHEP signalling proxy to go2rtc (image transmission path) | `—` | `post_webrtc_whep` |

### src/gateway/routes/product_control.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/product-control` | — | `—` | `control_status` |
| `GET /api/v1/product-control/operations/{request_id}` | — | `—` | `control_operation` |
| `POST /api/v1/product-control/switch` | — | `—` | `control_switch` |

### src/gateway/routes/realtime.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/events` | SSE event stream | `—` | `sse_events` |

### src/gateway/routes/recordings.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/recordings` | — | `—` | `recording_list` |
| `DELETE /api/v1/recordings/{session_id}` | — | `—` | `recording_remove` |
| `GET /api/v1/recordings/{session_id}` | — | `—` | `recording_detail` |
| `GET /api/v1/recordings/{session_id}/files/{artifact_path:path}` | — | `—` | `recording_artifact` |

### src/gateway/routes/safety.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/safety/modes/estop` | Read emergency-stop state | `SafetyEstopResponse` | `get_safety_estop` |
| `POST /api/v1/safety/modes/estop` | Activate emergency stop | `SafetyEstopResponse` | `post_safety_estop` |

### src/gateway/routes/session.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/session` | Current Product session state and capabilities | `SessionResponse` | `session_get` |

### src/gateway/routes/status.py

| Route | Summary | Response model | Handler |
| --- | --- | --- | --- |
| `GET /api/v1/localization/status` | Localization status for app and web clients | `LocalizationStatusResponse` | `get_localization_status` |
| `GET /api/v1/scene_graph` | Current scene graph | `SceneGraphResponse` | `get_scene_graph` |
| `GET /api/v1/state` | Full robot state snapshot | `StateResponse` | `get_state` |
