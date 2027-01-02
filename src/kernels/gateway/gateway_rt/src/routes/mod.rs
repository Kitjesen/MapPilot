//! HTTP/SSE/WS router assembly for `lingtu_gateway`.

pub mod agent;
pub mod commands;
pub mod conversations;
pub mod diagnostics;
pub mod follow;
pub mod geography;
pub mod health;
pub mod inspection;
pub mod localization;
pub mod maps;
pub mod mode;
pub mod navigation;
pub mod realtime;
pub mod recordings;
pub mod safety;
pub mod waypoints;

use std::sync::Arc;

use axum::extract::{Path as AxumPath, Request, State};
use axum::middleware::{self, Next};
use axum::response::Response;
use axum::routing::{any, delete, get, post, put};
use axum::Router;

use crate::auth::{auth_middleware, cors_middleware};
use crate::state::GatewayState;
use crate::static_ui::{resolve_robot_mesh_roots, serve_robot_mesh_file};

async fn metrics_middleware(
    State(state): State<Arc<GatewayState>>,
    req: Request,
    next: Next,
) -> Response {
    state.record_http_request();
    next.run(req).await
}

async fn serve_robot_mesh(
    State(state): State<Arc<GatewayState>>,
    AxumPath(filename): AxumPath<String>,
    req: Request,
) -> Response {
    let model = if !state.config.robot_model.is_empty() {
        state.config.robot_model.clone()
    } else {
        state.telemetry.read().joints.robot_model.clone()
    };
    let roots = resolve_robot_mesh_roots(&state.config.robots_dir, &model);
    serve_robot_mesh_file(&roots, &filename, req.method(), req.headers()).await
}

async fn fallback_static(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    state
        .static_ui
        .serve_with_headers(req.method(), req.uri(), req.headers())
        .await
}

pub fn build_router(state: Arc<GatewayState>) -> Router {
    let auth_cfg = Arc::clone(&state.auth);

    Router::new()
        // Health / status / session / readiness / bootstrap
        .route("/health", get(health::get_health))
        .route("/ready", get(health::get_readiness))
        .route("/api/v1/health", get(health::get_health))
        .route("/api/v1/status", get(health::get_status))
        .route("/api/v1/state", get(health::get_status))
        .route("/api/v1/session", get(health::get_session))
        .route("/api/v1/readiness", get(health::get_readiness))
        .route("/api/v1/metrics", get(health::get_metrics))
        .route("/api/v1/app/bootstrap", get(health::get_app_bootstrap))
        .route("/api/v1/app/capabilities", get(health::get_app_capabilities))
        .route("/api/v1/app/traffic", get(health::get_app_traffic))
        .route("/api/v1/path", get(health::get_path))
        .route("/api/v1/scene_graph", get(health::get_scene_graph))
        .route("/api/v1/services/status", get(health::get_services_status))
        // Online mode controller
        .route(
            "/api/v1/mode",
            get(mode::get_mode).post(mode::post_mode_switch),
        )
        .route("/api/v1/mode/switch", post(mode::post_mode_switch))
        .route("/api/v1/mode/stop", post(mode::post_mode_stop))
        .route("/api/v1/lease", post(mode::post_lease))
        // Safety & E-stop
        .route("/api/v1/safety", get(safety::get_safety))
        .route(
            "/api/v1/safety/modes/estop",
            get(safety::get_safety).post(safety::post_estop),
        )
        .route("/api/v1/safety/estop", post(safety::post_estop))
        .route(
            "/api/v1/safety/estop/release",
            post(safety::post_estop_release),
        )
        .route("/api/v1/estop/reset", post(safety::post_estop_release))
        .route("/api/v1/stop", post(safety::post_estop))
        .route("/api/v1/motion/stop", post(safety::post_stop))
        // Teleop WS & body commands
        .route("/api/v1/teleop/ws", get(commands::ws_teleop))
        .route("/ws/teleop", get(commands::ws_teleop))
        .route("/api/v1/commands/motion", post(commands::post_command_motion))
        .route("/api/v1/commands/posture", post(commands::post_command_posture))
        .route("/api/v1/commands/gait", post(commands::post_command_gait))
        .route("/api/v1/commands/speed", post(commands::post_command_speed))
        .route("/api/v1/motion/stand", post(commands::post_motion_stand))
        .route("/api/v1/motion/sit", post(commands::post_motion_sit))
        .route(
            "/api/v1/motion/motors/enable",
            post(commands::post_motors_enable),
        )
        .route(
            "/api/v1/motion/motors/disable",
            post(commands::post_motors_disable),
        )
        .route("/api/v1/motion/profile", post(commands::post_command_gait))
        // Navigation & exploration
        .route("/api/v1/navigation/goal", post(navigation::post_nav_goal))
        .route("/api/v1/goal", post(navigation::post_nav_goal))
        .route("/api/v1/navigate/click", post(navigation::post_nav_goal))
        .route("/api/v1/navigation/cancel", post(navigation::post_nav_cancel))
        .route("/api/v1/navigation/resume", post(navigation::post_nav_resume))
        .route("/api/v1/navigation/status", get(navigation::get_nav_status))
        .route(
            "/api/v1/navigation/dds_snapshot",
            get(navigation::get_nav_dds_snapshot),
        )
        .route("/api/v1/navigation/plan", post(navigation::post_nav_plan))
        .route(
            "/api/v1/navigation/plan/multi",
            post(waypoints::post_nav_plan_multi),
        )
        .route(
            "/api/v1/navigation/waypoints",
            get(waypoints::get_nav_waypoints).post(waypoints::post_nav_waypoints),
        )
        .route(
            "/api/v1/navigation/waypoints/append",
            post(waypoints::post_nav_waypoints_append),
        )
        .route(
            "/api/v1/navigation/waypoints/skip",
            post(waypoints::post_nav_waypoints_skip),
        )
        .route(
            "/api/v1/navigation/waypoints/jump",
            post(waypoints::post_nav_waypoints_jump),
        )
        .route(
            "/api/v1/navigation/waypoints/pause",
            post(waypoints::post_nav_waypoints_pause),
        )
        .route(
            "/api/v1/navigation/waypoints/resume",
            post(waypoints::post_nav_waypoints_resume),
        )
        .route(
            "/api/v1/navigation/waypoints/cancel",
            post(waypoints::post_nav_waypoints_cancel),
        )
        .route(
            "/api/v1/navigation/waypoints/checkpoint",
            get(waypoints::get_nav_waypoints_checkpoint)
                .delete(waypoints::delete_nav_waypoints_checkpoint),
        )
        .route(
            "/api/v1/navigation/waypoints/resume-checkpoint",
            post(waypoints::post_nav_waypoints_resume_checkpoint),
        )
        .route(
            "/api/v1/navigation/waypoints/checkpoint/resume",
            post(waypoints::post_nav_waypoints_resume_checkpoint),
        )
        .route(
            "/api/v1/navigation/waypoints/heartbeat",
            post(waypoints::post_nav_waypoints_heartbeat),
        )
        .route(
            "/api/v1/navigation/goal_candidate",
            post(navigation::post_nav_goal_candidate),
        )
        .route(
            "/api/v1/navigation/tasks",
            get(navigation::get_nav_tasks).post(navigation::post_nav_tasks),
        )
        .route(
            "/api/v1/navigation/tasks/{task_id}",
            get(navigation::get_nav_task),
        )
        .route(
            "/api/v1/navigation/tasks/{task_id}/cancel",
            post(navigation::post_nav_task_cancel),
        )
        .route(
            "/api/v1/navigation/tasks/{task_id}/pause",
            post(navigation::post_nav_task_pause),
        )
        .route(
            "/api/v1/navigation/tasks/{task_id}/resume",
            post(navigation::post_nav_task_resume),
        )
        .route(
            "/api/v1/navigation/tasks/{task_id}/speed-limit",
            post(navigation::post_nav_task_speed_limit),
        )
        .route(
            "/api/v1/navigation/goals/{request_id}",
            get(navigation::get_nav_goal_status),
        )
        .route(
            "/api/v1/exploration/start",
            post(navigation::post_exploration_start),
        )
        .route(
            "/api/v1/exploration/pause",
            post(navigation::post_exploration_pause),
        )
        .route(
            "/api/v1/exploration/resume",
            post(navigation::post_exploration_resume),
        )
        .route(
            "/api/v1/exploration/stop",
            post(navigation::post_exploration_stop),
        )
        .route(
            "/api/v1/exploration/status",
            get(navigation::get_exploration_status),
        )
        .route(
            "/api/v1/explore/start",
            post(navigation::post_exploration_start),
        )
        .route(
            "/api/v1/explore/pause",
            post(navigation::post_exploration_pause),
        )
        .route(
            "/api/v1/explore/resume",
            post(navigation::post_exploration_resume),
        )
        .route(
            "/api/v1/explore/stop",
            post(navigation::post_exploration_stop),
        )
        .route(
            "/api/v1/explore/status",
            get(navigation::get_exploration_status),
        )
        .route(
            "/api/v1/explore/directed",
            post(navigation::post_explore_directed),
        )
        .route(
            "/api/v1/explore/directed/clear",
            post(navigation::post_explore_directed_clear),
        )
        // Maps & POIs
        .route("/api/v1/maps", get(maps::get_maps))
        .route("/api/v1/slam/maps", get(maps::get_maps))
        .route("/api/v1/maps/active", get(maps::get_active_map))
        .route("/api/v1/maps/operations", get(maps::get_map_operations))
        .route(
            "/api/v1/maps/operations/{operation_id}",
            get(maps::get_map_operation),
        )
        .route(
            "/api/v1/maps/operations/{operation_id}/source/pcd",
            get(maps::get_map_operation_source_pcd),
        )
        .route(
            "/api/v1/maps/operations/{operation_id}/{action}",
            post(maps::post_map_operation_action),
        )
        .route("/api/v1/maps/save", post(maps::post_save_map))
        .route("/api/v1/map/save", post(maps::post_save_map))
        .route("/api/v1/maps/load", post(maps::post_load_map))
        .route("/api/v1/maps/import_pcd", post(maps::post_import_pcd))
        .route("/api/v1/map/rename", post(maps::post_rename_map_legacy))
        .route("/api/v1/maps/{name}", delete(maps::delete_map))
        .route("/api/v1/maps/{name}/pcd", get(maps::get_map_pcd))
        .route("/api/v1/maps/{name}/octomap", get(maps::get_map_octomap))
        .route("/api/v1/maps/{name}/points", get(maps::get_saved_map_points))
        .route("/api/v1/maps/{name}/preview", get(maps::get_saved_map_preview))
        .route("/api/v1/maps/{name}/chunks", get(maps::get_map_chunks))
        .route("/api/v1/maps/{name}/surface", get(maps::get_map_surface))
        .route("/api/v1/maps/{name}/minimap", get(maps::get_map_minimap))
        .route("/api/v1/maps/{name}/scene-assets", get(maps::get_map_scene_assets))
        .route(
            "/api/v1/maps/{name}/no_go",
            get(maps::get_map_no_go)
                .put(maps::put_map_no_go)
                .delete(maps::delete_map_no_go),
        )
        .route(
            "/api/v1/maps/{name}/no_go/{region_id}",
            delete(maps::delete_map_no_go_by_id),
        )
        .route(
            "/api/v1/maps/{name}/glass",
            get(maps::get_map_glass)
                .put(maps::put_map_glass)
                .delete(maps::delete_map_glass),
        )
        .route(
            "/api/v1/maps/{name}/glass/{barrier_id}",
            delete(maps::delete_map_glass_by_id),
        )
        .route("/api/v1/maps/{name}/stairs", get(maps::get_map_stairs))
        .route(
            "/api/v1/maps/{name}/stairs/{stair_id}",
            put(maps::put_map_stair).delete(maps::delete_map_stair),
        )
        .route("/api/v1/maps/{name}/rename", post(maps::post_rename_map))
        .route("/api/v1/maps/{name}/crop", post(maps::post_crop_map))
        .route("/api/v1/maps/{name}/mark_zone", post(maps::post_mark_zone))
        .route("/api/v1/maps/{name}/voxels/edit", post(maps::post_mark_zone))
        .route(
            "/api/v1/maps/{name}/voxels/edits",
            get(maps::get_map_voxel_edits),
        )
        .route(
            "/api/v1/maps/{name}/edit_preview",
            post(maps::post_edit_preview),
        )
        .route("/api/v1/maps/{name}/save_as", post(maps::post_save_as))
        .route(
            "/api/v1/maps/{name}/validate_plan",
            post(maps::post_validate_plan),
        )
        .route(
            "/api/v1/maps/{name}/build_occupancy",
            post(maps::post_build_occupancy),
        )
        .route(
            "/api/v1/maps/{name}/build_octomap",
            post(maps::post_build_octomap),
        )
        .route(
            "/api/v1/maps/{name}/pois",
            get(maps::get_map_pois)
                .post(maps::post_map_poi)
                .delete(maps::delete_map_poi_query),
        )
        .route(
            "/api/v1/maps/{name}/pois/{poi_id}",
            delete(maps::delete_map_poi_by_id),
        )
        .route(
            "/api/v1/locations",
            get(maps::get_locations).post(maps::post_location),
        )
        .route(
            "/api/v1/locations/{name}",
            put(maps::put_location).delete(maps::delete_location),
        )
        .route("/api/v1/map/points", get(maps::get_map_points))
        .route(
            "/api/v1/map/global/points",
            get(maps::get_global_map_points),
        )
        .route("/api/v1/map_cloud/reset", post(maps::post_map_cloud_reset))
        // Recordings & blackbox
        .route("/api/v1/recordings", get(recordings::get_recordings))
        .route(
            "/api/v1/recordings/catalog",
            get(recordings::get_recordings_catalog),
        )
        .route(
            "/api/v1/recordings/status",
            get(recordings::get_recordings_status),
        )
        .route(
            "/api/v1/recordings/streams",
            get(recordings::get_recordings_streams),
        )
        .route(
            "/api/v1/recordings/start",
            post(recordings::post_recordings_start),
        )
        .route(
            "/api/v1/recordings/stop",
            post(recordings::post_recordings_stop),
        )
        .route(
            "/api/v1/recordings/blackbox",
            get(recordings::get_blackbox_status),
        )
        .route(
            "/api/v1/recordings/blackbox/start",
            post(recordings::post_blackbox_start),
        )
        .route(
            "/api/v1/recordings/blackbox/save",
            post(recordings::post_blackbox_save),
        )
        .route(
            "/api/v1/recordings/{id}",
            get(recordings::get_recording_detail).delete(recordings::delete_recording),
        )
        .route(
            "/api/v1/recordings/{id}/files/{*artifact_path}",
            get(recordings::get_recording_file),
        )
        .route(
            "/api/v1/recordings/{id}/summary",
            get(recordings::get_recording_summary),
        )
        .route(
            "/api/v1/recordings/{id}/events",
            get(recordings::get_recording_events),
        )
        .route(
            "/api/v1/recordings/{id}/archive",
            get(recordings::get_recording_archive),
        )
        .route(
            "/api/v1/recordings/{id}/validate",
            post(recordings::post_recording_validate),
        )
        .route(
            "/api/v1/recordings/{id}/series",
            get(recordings::get_recording_series),
        )
        .route(
            "/api/v1/recordings/{id}/scene-info",
            get(recordings::get_recording_scene_info),
        )
        .route(
            "/api/v1/recordings/{id}/scene",
            get(recordings::get_recording_scene),
        )
        .route(
            "/api/v1/recordings/{id}/camera-frame",
            get(recordings::get_recording_camera_frame),
        )
        // Inspection routes, tasks, schedules & evidence
        .route(
            "/api/v1/inspection/status",
            get(inspection::get_inspection_status),
        )
        .route(
            "/api/v1/inspection/routes",
            get(inspection::get_inspection_routes).post(inspection::post_inspection_route),
        )
        .route(
            "/api/v1/inspection/routes/{route_id}",
            get(inspection::get_inspection_route)
                .put(inspection::put_inspection_route)
                .delete(inspection::delete_inspection_route),
        )
        .route(
            "/api/v1/inspection/tasks",
            get(inspection::get_inspection_tasks).post(inspection::post_inspection_task),
        )
        .route(
            "/api/v1/inspection/tasks/{task_id}",
            get(inspection::get_inspection_task),
        )
        .route(
            "/api/v1/inspection/tasks/{task_id}/cancel",
            post(inspection::post_inspection_task_cancel),
        )
        .route(
            "/api/v1/inspection/tasks/{task_id}/pause",
            post(inspection::post_inspection_task_pause),
        )
        .route(
            "/api/v1/inspection/tasks/{task_id}/resume",
            post(inspection::post_inspection_task_resume),
        )
        .route(
            "/api/v1/inspection/tasks/{task_id}/report",
            get(inspection::get_inspection_task_report),
        )
        .route(
            "/api/v1/inspection/schedules",
            get(inspection::get_inspection_schedules)
                .post(inspection::post_inspection_schedule)
                .delete(inspection::delete_inspection_schedule_query),
        )
        .route(
            "/api/v1/inspection/schedules/{schedule_id}",
            put(inspection::put_inspection_schedule).delete(inspection::delete_inspection_schedule),
        )
        .route(
            "/api/v1/inspection/evidence",
            get(inspection::get_inspection_evidence),
        )
        .route(
            "/api/v1/inspection/evidence/{evidence_id}",
            get(inspection::get_inspection_evidence_detail),
        )
        .route(
            "/api/v1/inspection/evidence/{evidence_id}/artifacts/{kind}",
            get(inspection::get_inspection_evidence_artifact),
        )
        .route(
            "/api/v1/inspection/evidence/{evidence_id}/measurements/{sensor_id}",
            get(inspection::get_inspection_evidence_measurement),
        )
        .route(
            "/api/v1/inspection/evidence/{evidence_id}/review",
            post(inspection::post_inspection_evidence_review),
        )
        // Robot observations, diagnostics, logs, dataflow, geography & measurements
        .route(
            "/api/v1/robot/capabilities",
            get(diagnostics::get_robot_capabilities),
        )
        .route("/api/v1/robot/imu", get(diagnostics::get_robot_imu))
        .route("/api/v1/robot/imu/live", get(diagnostics::get_robot_imu))
        .route(
            "/api/v1/robot/sensors/{sensor_id}",
            get(diagnostics::get_robot_sensor),
        )
        .route(
            "/api/v1/sensors/{sensor_id}",
            get(diagnostics::get_robot_sensor),
        )
        .route(
            "/api/v1/sensors/{sensor_id}/control",
            post(diagnostics::post_sensor_control),
        )
        .route(
            "/api/v1/diagnostics/field-check",
            get(diagnostics::handle_field_check).post(diagnostics::handle_field_check),
        )
        .route(
            "/api/v1/diagnostics/routecheck/latest",
            get(diagnostics::get_routecheck_latest),
        )
        .route(
            "/api/v1/diagnostics/real-runtime-evidence/latest",
            get(diagnostics::get_real_runtime_evidence_latest),
        )
        .route(
            "/api/v1/diagnostic_pack",
            get(diagnostics::get_diagnostic_pack),
        )
        .route(
            "/api/v1/logs",
            get(diagnostics::get_logs)
                .post(diagnostics::post_logs)
                .delete(diagnostics::delete_logs),
        )
        .route("/api/v1/logs/export", get(diagnostics::get_logs_export))
        .route(
            "/api/v1/runtime/dataflow",
            get(diagnostics::get_runtime_dataflow),
        )
        .route(
            "/api/v1/runtime/dataflow/topic",
            get(diagnostics::get_runtime_dataflow_topic),
        )
        .route(
            "/api/v1/runtime/dataflow/subscribe",
            post(diagnostics::post_runtime_dataflow_subscribe),
        )
        .route(
            "/api/v1/geography/location",
            get(diagnostics::get_geography_location),
        )
        .route(
            "/api/v1/geography/map-config",
            get(geography::get_geography_map_config).put(geography::put_geography_map_config),
        )
        .route(
            "/api/v1/geography/verify",
            post(geography::post_geography_verify),
        )
        .route(
            "/api/v1/geography/poi-search",
            post(geography::post_geography_poi_search),
        )
        .route(
            "/api/v1/geography/route",
            post(geography::post_geography_route),
        )
        .route(
            "/api/v1/geography/navigate",
            post(geography::post_geo_navigate),
        )
        .route("/_AMapService/{*path}", get(geography::proxy_amap_js_service))
        .route("/api/v1/measurements", get(diagnostics::get_measurements))
        .route(
            "/api/v1/measurements/{id}",
            get(diagnostics::get_measurement_by_id),
        )
        // Localization (direct Zenoh RPC to slamd)
        .route(
            "/api/v1/localization/status",
            get(localization::get_localization_status),
        )
        .route(
            "/api/v1/slam/status",
            get(localization::get_localization_status),
        )
        .route(
            "/api/v1/localization/relocalize",
            post(localization::post_relocalize),
        )
        .route(
            "/api/v1/localization/relocalizations",
            post(localization::post_relocalize),
        )
        .route(
            "/api/v1/localization/initial-pose",
            post(localization::post_initial_pose),
        )
        .route(
            "/api/v1/localization/reset",
            post(localization::post_localization_reset),
        )
        .route(
            "/api/v1/localization/map-tracking",
            post(localization::post_map_tracking),
        )
        // Realtime SSE, PCLD cloud WS, camera/video, WHEP proxy
        .route("/api/v1/realtime/events", get(realtime::sse_events))
        .route("/api/v1/events", get(realtime::sse_events))
        .route("/ws/events", get(realtime::ws_events))
        .route("/api/v1/cloud/ws", get(realtime::ws_cloud))
        .route("/ws/cloud", get(realtime::ws_cloud))
        .route("/ws/map_keyframes", get(realtime::ws_map_keyframes))
        .route("/api/v1/map/keyframes/poses", get(realtime::get_keyframe_poses))
        .route("/ws/scan", get(realtime::ws_scan))
        .route("/ws/camera", get(realtime::ws_camera))
        .route("/api/v1/video/status", get(realtime::get_video_status))
        .route("/api/v1/webrtc/status", get(realtime::get_video_status))
        .route("/api/v1/video/whep", post(realtime::proxy_whep_offer))
        .route(
            "/api/v1/video/whep/{*tail}",
            delete(realtime::proxy_whep_session).patch(realtime::proxy_whep_session),
        )
        .route("/api/v1/webrtc/whep", post(realtime::proxy_whep_offer))
        .route(
            "/api/v1/webrtc/sessions/{*tail}",
            delete(realtime::proxy_whep_session).patch(realtime::proxy_whep_session),
        )
        .route("/api/v1/camera/status", get(realtime::get_camera_status))
        .route("/api/v1/camera/snapshot", get(realtime::get_camera_snapshot))
        // Native Rust Cloud AI Agent & Multi-Turn Conversations (falls back to --agent-upstream if configured)
        .route("/api/v1/instruction", post(agent::post_instruction))
        .route("/api/v1/agent/options", get(agent::get_agent_options))
        .route(
            "/api/v1/agent/connections/test",
            post(agent::post_agent_connection_test),
        )
        .route("/api/v1/agent/runs/{run_id}", get(agent::get_agent_run))
        .route(
            "/api/v1/agent/runs/{run_id}/cancel",
            post(agent::post_agent_run_cancel),
        )
        .route(
            "/api/v1/agent/conversations",
            get(conversations::get_list_conversations)
                .post(conversations::post_create_conversation),
        )
        .route(
            "/api/v1/agent/conversations/search",
            get(conversations::get_search_conversations),
        )
        .route(
            "/api/v1/agent/conversations/{conversation_id}",
            get(conversations::get_conversation).patch(conversations::patch_conversation),
        )
        .route(
            "/api/v1/agent/conversations/{conversation_id}/fork",
            post(conversations::post_fork_conversation),
        )
        .route(
            "/api/v1/agent/conversations/{conversation_id}/messages",
            post(conversations::post_conversation_message),
        )
        .route(
            "/api/v1/agent/conversations/{conversation_id}/turns/{turn_id}/cancel",
            post(conversations::post_cancel_conversation_turn),
        )
        .route("/api/v1/agent/memory", get(conversations::get_spatial_memory))
        .route(
            "/api/v1/spatial-memory",
            get(conversations::get_spatial_memory),
        )
        .route(
            "/api/v1/spatial-memory/{site_id}/snapshot",
            get(conversations::get_spatial_memory_snapshot),
        )
        .route(
            "/api/v1/spatial-memory/{site_id}/retire",
            post(conversations::post_retire_spatial_site),
        )
        // Optional semantic AI sidecar reverse proxy for remaining agent routes
        .route("/api/v1/agent", any(realtime::proxy_agent_upstream))
        .route("/api/v1/agent/{*path}", any(realtime::proxy_agent_upstream))
        .route("/api/v1/openxnav/start", post(geography::post_geo_navigate))
        .route("/api/v1/openxnav/stop", post(geography::post_geo_stop))
        .route("/api/v1/openxnav/status", get(geography::get_geo_status))
        .route(
            "/api/v1/conversations",
            get(conversations::get_list_conversations)
                .post(conversations::post_create_conversation),
        )
        .route(
            "/api/v1/conversations/{*path}",
            any(realtime::proxy_agent_upstream),
        )
        .route("/api/v1/observations", get(conversations::get_observations))
        .route(
            "/api/v1/observations/{*path}",
            any(realtime::proxy_agent_upstream),
        )
        // Native Rust Follow / Visual Servo lifecycle
        .route("/api/v1/visual_servo", post(follow::post_visual_servo))
        .route("/api/v1/visual_servo/status", get(follow::get_follow_status))
        .route("/api/v1/visual_servo/target", get(follow::get_visual_servo_target))
        .route("/api/v1/follow/status", get(follow::get_follow_status))
        .route("/api/v1/follow/stop_active", post(follow::post_follow_stop_active))
        .route("/api/v1/follow/{follow_task_id}", get(follow::get_follow_task))
        .route(
            "/api/v1/follow/{follow_task_id}/selection",
            get(follow::get_follow_selection),
        )
        .route(
            "/api/v1/follow/{follow_task_id}/confirm",
            post(follow::post_follow_confirm),
        )
        .route(
            "/api/v1/follow/{follow_task_id}/cancel",
            post(follow::post_follow_cancel),
        )
        // Robot visual URDF/STL meshes
        .route("/robot/meshes/{filename}", get(serve_robot_mesh))
        // Static SPA fallback
        .fallback(fallback_static)
        .layer(middleware::from_fn_with_state(auth_cfg, auth_middleware))
        .layer(middleware::from_fn_with_state(
            Arc::clone(&state),
            metrics_middleware,
        ))
        .layer(middleware::from_fn(cors_middleware))
        .with_state(state)
}
