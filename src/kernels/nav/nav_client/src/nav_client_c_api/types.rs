use super::*;

// ============================================================================
// ABI v15 Struct Definitions (byte-for-byte identical to client_c.h & abi.py)
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CSemanticCameraView {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub range_m: f64,
    pub horizontal_fov_rad: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CSemanticViewCandidate {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
    pub score: f64,
    pub route_cost_m: f64,
    pub visible_cells: u32,
}

#[repr(C)]
pub struct CSemanticViewResult {
    pub timestamp_s: f64,
    pub frame_id: [u8; 32],
    pub request_id: [u8; 128],
    pub boot_id: [u8; 128],
    pub map_id: [u8; 128],
    pub map_content_epoch: i64,
    pub frame_epoch: u64,
    pub reference_z: f64,
    pub available: i32,
    pub geometry_exhausted: i32,
    pub reason: [u8; 256],
    pub candidate_count: u32,
    pub candidates: [CSemanticViewCandidate; SEMANTIC_VIEW_MAX_CANDIDATES],
}

#[repr(C)]
pub struct COperatorMotionStatus {
    pub timestamp_s: f64,
    pub active_source_id: [u8; 129],
    pub active_source_epoch: u64,
    pub has_active_authority: i32,
    pub holding: i32,
    pub has_active_sample: i32,
    pub last_sample_sequence: u64,
    pub admitted_sequence: u64,
    pub final_output_sequence: u64,
    pub authority_reason: [u8; 256],
    pub input_gate_reason: [u8; 128],
    pub received_age_ms: f64,
    pub fresh: i32,
}

#[repr(C)]
pub struct CJointState {
    pub timestamp_s: f64,
    pub robot_model: [u8; 32],
    pub joint_count: u32,
    pub names: [[u8; 64]; JOINT_STATE_MAX_JOINTS],
    pub position: [f64; JOINT_STATE_MAX_JOINTS],
    pub velocity: [f64; JOINT_STATE_MAX_JOINTS],
    pub effort: [f64; JOINT_STATE_MAX_JOINTS],
}

#[repr(C)]
pub struct CNavigationState {
    pub timestamp_s: f64,
    pub frame_id: [u8; 32],
    pub boot_id: [u8; 128],
    pub sequence: u64,
    pub control_mode: i32,
    pub teleop_local_planner: i32,
    pub lifecycle_state: i32,
    pub active_task_id: [u8; 128],
    pub active_request_id: [u8; 128],
    pub goal_epoch: u64,
    pub map_id: [u8; 128],
    pub map_content_epoch: i64,
    pub planning_state: i32,
    pub execution_state: i32,
    pub recovery_state: i32,
    pub progress: f32,
    pub authority: [u8; 32],
    pub hold_reason: [u8; 128],
    pub failure_code: [u8; 128],
}

#[repr(C)]
pub struct CNavigationGoalStatus {
    pub timestamp_s: f64,
    pub frame_id: [u8; 32],
    pub boot_id: [u8; 128],
    pub sequence: u64,
    pub task_id: [u8; 128],
    pub request_id: [u8; 128],
    pub state: i32,
    pub goal_epoch: u64,
    pub reason: [u8; 256],
}

#[repr(C)]
pub struct CNavigationCommandReceipt {
    pub task_id: [u8; 128],
    pub request_id: [u8; 128],
    pub accepted: i32,
    pub kind: i32,
    pub reason: [u8; 256],
    pub endpoint_timestamp_s: f64,
}

#[repr(C)]
pub struct CInspectionTaskEvent {
    pub timestamp_s: f64,
    pub frame_id: [u8; 32],
    pub boot_id: [u8; 128],
    pub event_sequence: u64,
    pub kind: i32,
    pub task_id: [u8; 128],
    pub request_id: [u8; 128],
    pub state: i32,
    pub map_id: [u8; 128],
    pub map_content_epoch: i64,
    pub route_id: [u8; 128],
    pub route_revision: u64,
    pub point_index: u32,
    pub point_count: u32,
    pub loop_index: u32,
    pub retry_count: u32,
    pub action: [u8; 128],
    pub action_request_id: [u8; 128],
    pub evidence_id: [u8; 128],
    pub reason: [u8; 256],
}

#[repr(C)]
pub struct CExplorationCommandReceipt {
    pub accepted: i32,
    pub request_id: [u8; 128],
    pub exploration_run_id: [u8; 128],
    pub reason: [u8; 256],
    pub duplicate: i32,
}

#[repr(C)]
pub struct CExplorationRunEvent {
    pub timestamp_s: f64,
    pub frame_id: [u8; 32],
    pub boot_id: [u8; 128],
    pub event_sequence: u64,
    pub kind: i32,
    pub exploration_run_id: [u8; 128],
    pub start_request_id: [u8; 128],
    pub command_request_id: [u8; 128],
    pub product_session_id: [u8; 128],
    pub state: i32,
    pub route: [u8; 32],
    pub map_id: [u8; 128],
    pub map_content_epoch: i64,
    pub reason: [u8; 256],
    pub motion_stop_confirmed: i32,
    pub motion_stop_reason: [u8; 256],
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CPathPoint {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[repr(C)]
pub struct CPathHeader {
    pub timestamp_s: f64,
    pub frame_id: [u8; 32],
    pub receive_sequence: u64,
    pub point_count: u64,
}

#[repr(C)]
pub struct CPlanResult {
    pub timestamp_s: f64,
    pub frame_id: [u8; 32],
    pub request_id: [u8; 128],
    pub feasible: i32,
    pub start_valid: i32,
    pub reason: [u8; 256],
    pub elapsed_ms: f64,
    pub planner: [u8; 64],
    pub start: CPathPoint,
    pub goal: CPathPoint,
    pub point_count: u64,
}

#[repr(C)]
pub struct CTraversabilityGridHeader {
    pub timestamp_s: f64,
    pub frame_id: [u8; 32],
    pub receive_sequence: u64,
    pub reset_epoch: u64,
    pub width: u32,
    pub height: u32,
    pub resolution: f32,
    pub origin_x: f64,
    pub origin_y: f64,
    pub origin_z: f64,
    pub yaw: f64,
    pub cell_count: u64,
}

#[repr(C)]
pub struct COperatorMotionReceipt {
    pub accepted: i32,
    pub action: i32,
    pub request_id: [u8; 128],
    pub source_id: [u8; 128],
    pub source_epoch: u64,
    pub source_sequence: u64,
    pub accepted_sequence: u64,
    pub final_output_sequence: u64,
    pub endpoint_timestamp_s: f64,
    pub reason: [u8; 256],
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CMapScenePoint {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct CMapSceneGridHeader {
    pub width: u32,
    pub height: u32,
    pub resolution: f32,
    pub origin_x: f64,
    pub origin_y: f64,
    pub origin_z: f64,
    pub origin_qx: f64,
    pub origin_qy: f64,
    pub origin_qz: f64,
    pub origin_qw: f64,
    pub cell_count: u64,
}

#[repr(C)]
pub struct CMapSceneHeader {
    pub timestamp_s: f64,
    pub frame_id: [u8; 32],
    pub producer_boot_id: [u8; 128],
    pub receive_sequence: u64,
    pub reset_epoch: u64,
    pub observation_sequence: u64,
    pub generation: u64,
    pub live: i32,
    pub sensor_x: f64,
    pub sensor_y: f64,
    pub sensor_z: f64,
    pub sensor_qx: f64,
    pub sensor_qy: f64,
    pub sensor_qz: f64,
    pub sensor_qw: f64,
    pub payload_bytes: u64,
    pub live_point_count: u64,
    pub voxel_point_count: u64,
    pub accumulated_point_count: u64,
    pub occupancy: CMapSceneGridHeader,
    pub elevation: CMapSceneGridHeader,
    pub esdf: CMapSceneGridHeader,
    pub surface_projection: CMapSceneGridHeader,
    pub ground_height: CMapSceneGridHeader,
    pub ground_roughness: CMapSceneGridHeader,
    pub ground_support: CMapSceneGridHeader,
}

#[repr(C)]
pub struct CMapSceneBuffers {
    pub live_points: *mut CMapScenePoint,
    pub live_point_capacity: u64,
    pub voxel_points: *mut CMapScenePoint,
    pub voxel_point_capacity: u64,
    pub accumulated_points: *mut CMapScenePoint,
    pub accumulated_point_capacity: u64,
    pub occupancy_cells: *mut f32,
    pub occupancy_cell_capacity: u64,
    pub elevation_cells: *mut f32,
    pub elevation_cell_capacity: u64,
    pub esdf_cells: *mut f32,
    pub esdf_cell_capacity: u64,
    pub surface_projection_cells: *mut f32,
    pub surface_projection_cell_capacity: u64,
    pub ground_height_cells: *mut f32,
    pub ground_height_cell_capacity: u64,
    pub ground_roughness_cells: *mut f32,
    pub ground_roughness_cell_capacity: u64,
    pub ground_support_cells: *mut f32,
    pub ground_support_cell_capacity: u64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CMapSceneHealth {
    pub received_samples: u64,
    pub valid_samples: u64,
    pub stale_samples: u64,
    pub invalid_samples: u64,
    pub capacity_rejections: u64,
    pub replaced_samples: u64,
    pub consumer_buffer_retries: u64,
    pub last_receive_sequence: u64,
    pub last_generation: u64,
    pub last_sample_timestamp_s: f64,
    pub pending: i32,
    pub last_error: [u8; 256],
    pub state_received_samples: u64,
    pub state_valid_samples: u64,
    pub state_stale_samples: u64,
    pub state_invalid_samples: u64,
    pub state_timestamp_s: f64,
    pub state_producer_boot_id: [u8; 128],
    pub state_received: i32,
    pub state_running: i32,
    pub state_live: i32,
    pub state_required_publications_ready: i32,
    pub state_current_generation_published: i32,
    pub state_capacity_limited: i32,
    pub state_reset_epoch: u64,
    pub state_observation_sequence: u64,
    pub state_generation: u64,
    pub state_scene_published_generation: u64,
    pub state_error: [u8; 256],
}

impl Default for CMapSceneHealth {
    fn default() -> Self {
        Self {
            received_samples: 0,
            valid_samples: 0,
            stale_samples: 0,
            invalid_samples: 0,
            capacity_rejections: 0,
            replaced_samples: 0,
            consumer_buffer_retries: 0,
            last_receive_sequence: 0,
            last_generation: 0,
            last_sample_timestamp_s: 0.0,
            pending: 0,
            last_error: [0; 256],
            state_received_samples: 0,
            state_valid_samples: 0,
            state_stale_samples: 0,
            state_invalid_samples: 0,
            state_timestamp_s: 0.0,
            state_producer_boot_id: [0; 128],
            state_received: 0,
            state_running: 0,
            state_live: 0,
            state_required_publications_ready: 0,
            state_current_generation_published: 0,
            state_capacity_limited: 0,
            state_reset_epoch: 0,
            state_observation_sequence: 0,
            state_generation: 0,
            state_scene_published_generation: 0,
            state_error: [0; 256],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CExternalJoint {
    pub q: f64,
    pub dq: f64,
    pub kp: f64,
    pub kd: f64,
    pub tau: f64,
}

#[repr(C)]
pub struct CSlamCommandResponse {
    pub success: i32,
    pub map_loaded: i32,
    pub request_id: [u8; 128],
    pub action: [u8; 64],
    pub engine: [u8; 64],
    pub state: [u8; 64],
    pub message: [u8; 256],
    pub quality: f64,
}

#[repr(C)]
pub struct CExternalState {
    pub session_id: [u8; 129],
    pub selected: u8,
    pub active: u8,
    pub motors_enabled: u8,
    pub fresh: u8,
    pub last_sequence: u64,
    pub joint_count: u32,
    pub reason: [u8; 257],
    pub input_window: u64,
    pub motor_disable_confirmed: u8,
}

