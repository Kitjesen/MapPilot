# Gateway Services

Services hold shared Gateway transport, control receipts, and cross-domain
snapshots organized by domain subpackage. Navigation-specific HTTP routes,
command adaptation, task queries, and state projection live in `../navigation/`.
Map APIs, mapd transport, and environment-layer projection live in `../maps/`.
Native navigation, mapd, and SLAM remain the execution owners.

| Package | Scope | Modules |
| --- | --- | --- |
| `agent/` | Agent workspace, conversation/robot tools, instructions, analysis, voice cue bridge | `agent_workspace`, `conversation_tools`, `conversations`, `instructions`, `python_analysis`, `robot_tools`, `voice_cue_bridge` |
| `control/` | Teleop, RC bridge, command idempotency/leases, rate limiting, stop/resume, native control | `commands`, `control_commands`, `control_state`, `native_control`, `rate_limit`, `resume`, `stop`, `teleop`, `yunzhuo_avoid_bridge` |
| `exploration/` | Native DDS exploration runs, status, readiness, and global mapping orchestration | `exploration`, `explore_runs`, `global_mapping`, `native_exploration` |
| `host/` | Gateway bootstrap, lifecycle threads, module refs, event handlers, subscriptions, Uvicorn/Zenoh wiring | `app_bootstrap`, `event_handlers`, `init_state`, `lifecycle`, `module_refs`, `server`, `subscriptions`, `zenoh_bridge` |
| `inspection/` | Inspection boundary, guidance, schedules, reports, and task lifecycle | `inspection_boundary`, `inspection_guidance`, `inspection_report`, `inspection_schedules`, `inspection_task_lifecycle` |
| `recording/` | Mission/stream/media/file recording and blackbox recorder | `blackbox_recorder`, `recording`, `recording_files`, `recording_media`, `recording_streams` |
| `runtime/` | Runtime status, readiness, facts, dataflow observability, session view, safety/health snapshots | `_journal_file`, `health_issues`, `native_status`, `readiness`, `runtime_dataflow`, `runtime_facts`, `runtime_log`, `runtime_status`, `safety_status`, `session_view`, `state_snapshot` |
| `telemetry/` | Odometry, localization cache/status, drift/pose recovery, IMU/body/brainstem/media telemetry, measurements | `body`, `brainstem_telemetry`, `drift`, `geography`, `imu_monitor`, `loc_cache`, `localization_status`, `measurement_preview`, `measurements`, `media_status`, `odometry`, `pose_recovery`, `slam_profile`, `telemetry_normalizers` |
| `viewer/` | Point-cloud viewer, transient scene cache, WebSocket registry, SSE queues, traffic accounting | `cloud_scene_cache`, `cloud_viewer`, `cloud_ws`, `sse`, `traffic`, `viewer_events`, `ws_registry` |

Map state, save coordination, artifact builds, validation, and activation data
belong to the native C++ `mapd` process. Gateway only validates its HTTP seam and
forwards canonical `mapd` v2 actions; it does not host a Python map manager.
