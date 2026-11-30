//! Pure-Rust drop-in C ABI v15 for `liblingtu_nav_client.so` (`.dll`/`.dylib`),
//! replacing C++ `src/nav/cpp/client/client.cpp` + `client_c.cpp` (5,358 lines)
//! directly over `lingtu_zenoh_bus`.

#![allow(clippy::too_many_arguments, clippy::missing_safety_doc)]

use std::cell::RefCell;
use std::collections::{HashMap, VecDeque};
use std::ffi::{c_char, c_int, c_uint, c_void, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr;
use std::slice;
use std::sync::{Condvar, Mutex};
use std::time::{Duration, Instant};

use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher, TypedSubscriber};

use crate::client::{make_request_id, now_header, now_unix_ns, quat_from_yaw};
use crate::navd::{now_boottime_ns, read_host_boot_id, yaw_from_quat};

pub const LINGTU_NAV_CLIENT_ABI_VERSION: u32 = 15;
pub const MAP_SCENE_MAX_POINTS_PER_LAYER: usize = 300_000;
pub const MAP_SCENE_MAX_GRID_CELLS_PER_LAYER: usize = 1_000_000;
pub const TRAVERSABILITY_MAX_CELLS: usize = 1_000_000;
pub const JOINT_STATE_MAX_JOINTS: usize = 12;
pub const SEMANTIC_VIEW_MAX_VIEWS: usize = 256;
pub const SEMANTIC_VIEW_MAX_CANDIDATES: usize = 16;

thread_local! {
    static TLS_LAST_ERROR: RefCell<CString> = RefCell::new(CString::default());
}

fn set_last_error(msg: &str) {
    let cleaned: Vec<u8> = msg.bytes().filter(|&b| b != 0).collect();
    let cstr = CString::new(cleaned).unwrap_or_default();
    TLS_LAST_ERROR.with(|slot| *slot.borrow_mut() = cstr);
}

fn write_fixed<const N: usize>(dst: &mut [u8; N], src: &str) {
    dst.fill(0);
    let bytes = src.as_bytes();
    let len = bytes.len().min(N.saturating_sub(1));
    dst[..len].copy_from_slice(&bytes[..len]);
}

unsafe fn opt_cstr(ptr: *const c_char) -> String {
    if ptr.is_null() {
        String::new()
    } else {
        CStr::from_ptr(ptr).to_string_lossy().into_owned()
    }
}

fn stamp_to_s(stamp: &msg::Time) -> f64 {
    stamp.sec as f64 + (stamp.nanosec as f64) * 1e-9
}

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

// ============================================================================
// Concurrent RPC Reply Demultiplexer (per reply topic)
// ============================================================================

const RPC_DEMUX_MAX_REPLIES: usize = 256;
const RPC_DEMUX_TTL: Duration = Duration::from_secs(30);

struct RpcDemuxState<T> {
    reader_active: bool,
    replies: HashMap<String, (Instant, T)>,
    order: VecDeque<String>,
}

impl<T> Default for RpcDemuxState<T> {
    fn default() -> Self {
        Self {
            reader_active: false,
            replies: HashMap::new(),
            order: VecDeque::new(),
        }
    }
}

struct RpcDemux<T> {
    inner: Mutex<RpcDemuxState<T>>,
    cv: Condvar,
}

impl<T> Default for RpcDemux<T> {
    fn default() -> Self {
        Self {
            inner: Mutex::new(RpcDemuxState::default()),
            cv: Condvar::new(),
        }
    }
}

struct DemuxReaderGuard<'a, T> {
    demux: &'a RpcDemux<T>,
}

impl<T> Drop for DemuxReaderGuard<'_, T> {
    fn drop(&mut self) {
        let mut st = self.demux.inner.lock().unwrap_or_else(|e| e.into_inner());
        st.reader_active = false;
        self.demux.cv.notify_all();
    }
}

enum DemuxTurn<'a, T> {
    Matched(T),
    Reader(DemuxReaderGuard<'a, T>),
    WaitAgain,
}

impl<T> RpcDemux<T> {
    fn prune_locked(st: &mut RpcDemuxState<T>, now: Instant) {
        while let Some(front) = st.order.front() {
            let expired = st
                .replies
                .get(front)
                .is_none_or(|(ts, _)| now.saturating_duration_since(*ts) > RPC_DEMUX_TTL);
            if expired {
                if let Some(k) = st.order.pop_front() {
                    st.replies.remove(&k);
                }
            } else {
                break;
            }
        }
    }

    fn try_pop(&self, req_id: &str) -> Option<T> {
        let mut st = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        Self::prune_locked(&mut st, Instant::now());
        st.replies.remove(req_id).map(|(_, v)| v)
    }

    fn stash(&self, reply_id: String, reply: T) {
        if reply_id.is_empty() {
            return;
        }
        let now = Instant::now();
        let mut st = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        Self::prune_locked(&mut st, now);
        if st.replies.contains_key(&reply_id) {
            st.replies.insert(reply_id, (now, reply));
        } else {
            while st.replies.len() >= RPC_DEMUX_MAX_REPLIES {
                if let Some(old) = st.order.pop_front() {
                    st.replies.remove(&old);
                } else {
                    break;
                }
            }
            st.order.push_back(reply_id.clone());
            st.replies.insert(reply_id, (now, reply));
        }
        self.cv.notify_all();
    }

    fn acquire_or_wait(&self, req_id: &str, max_wait: Duration) -> DemuxTurn<'_, T> {
        let mut st = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        Self::prune_locked(&mut st, Instant::now());
        if let Some((_, reply)) = st.replies.remove(req_id) {
            return DemuxTurn::Matched(reply);
        }
        if !st.reader_active {
            st.reader_active = true;
            return DemuxTurn::Reader(DemuxReaderGuard { demux: self });
        }
        let (mut st, _) = self
            .cv
            .wait_timeout(st, max_wait.max(Duration::from_millis(1)))
            .unwrap_or_else(|e| e.into_inner());
        if let Some((_, reply)) = st.replies.remove(req_id) {
            return DemuxTurn::Matched(reply);
        }
        DemuxTurn::WaitAgain
    }

    #[allow(clippy::too_many_arguments)]
    fn exchange<PubFn, WaitFn, TakeFn, IdFn>(
        &self,
        req_id: &str,
        timeout: Duration,
        retry_interval: Duration,
        poll_slice: Duration,
        mut publish: PubFn,
        mut wait_take: WaitFn,
        mut try_take: TakeFn,
        reply_id: IdFn,
        timeout_err: String,
    ) -> Result<T, String>
    where
        PubFn: FnMut() -> Result<(), String>,
        WaitFn: FnMut(Duration) -> Result<Option<T>, String>,
        TakeFn: FnMut() -> Result<Option<T>, String>,
        IdFn: Fn(&T) -> &str,
    {
        let deadline = Instant::now() + timeout;
        let mut next_pub = Instant::now();
        while Instant::now() < deadline {
            let now = Instant::now();
            if now >= next_pub {
                publish()?;
                next_pub = now + retry_interval;
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                break;
            }
            let until_pub = next_pub
                .saturating_duration_since(Instant::now())
                .max(Duration::from_millis(1));
            let slice = poll_slice.min(remaining).min(until_pub);
            match self.acquire_or_wait(req_id, slice) {
                DemuxTurn::Matched(reply) => return Ok(reply),
                DemuxTurn::WaitAgain => {}
                DemuxTurn::Reader(_guard) => {
                    let mut matched = None;
                    if let Some(reply) = wait_take(slice)? {
                        let rid = reply_id(&reply).to_owned();
                        if rid == req_id {
                            matched = Some(reply);
                        } else {
                            self.stash(rid, reply);
                        }
                    }
                    while let Some(extra) = try_take()? {
                        let rid = reply_id(&extra).to_owned();
                        if matched.is_none() && rid == req_id {
                            matched = Some(extra);
                        } else {
                            self.stash(rid, extra);
                        }
                    }
                    if let Some(reply) = matched {
                        return Ok(reply);
                    }
                }
            }
        }
        if let Some(reply) = self.try_pop(req_id) {
            return Ok(reply);
        }
        Err(timeout_err)
    }
}

// ============================================================================
// Process-local Zenoh Client Session
// ============================================================================

struct NavClientHandle {
    _session: BusSession,
    boot_id: String,
    host_boot_id: String,
    nav_cmd_pub: TypedPublisher<msg::NavigationCommandRequest>,
    nav_ack_sub: TypedSubscriber<msg::NavigationCommandAck>,
    nav_ack_demux: RpcDemux<msg::NavigationCommandAck>,
    nav_state_sub: TypedSubscriber<msg::NavigationState>,
    goal_status_sub: TypedSubscriber<msg::NavigationGoalStatus>,
    plan_req_pub: TypedPublisher<msg::PlanRequest>,
    plan_res_sub: TypedSubscriber<msg::PlanResult>,
    plan_res_demux: RpcDemux<msg::PlanResult>,
    sem_req_pub: TypedPublisher<msg::SemanticViewRequest>,
    sem_res_sub: TypedSubscriber<msg::SemanticViewResult>,
    sem_res_demux: RpcDemux<msg::SemanticViewResult>,
    slam_req_pub: TypedPublisher<msg::RelocalizationRequest>,
    slam_res_sub: TypedSubscriber<msg::RelocalizationResponse>,
    slam_res_demux: RpcDemux<msg::RelocalizationResponse>,
    ext_cmd_pub: TypedPublisher<msg::ExternalCommand>,
    ext_state_sub: TypedSubscriber<msg::ExternalControlState>,
    exp_cmd_pub: TypedPublisher<msg::ExplorationCommandRequest>,
    exp_ack_sub: TypedSubscriber<msg::ExplorationCommandAck>,
    exp_ack_demux: RpcDemux<msg::ExplorationCommandAck>,
    exp_event_sub: TypedSubscriber<msg::ExplorationRunEvent>,
    insp_req_pub: TypedPublisher<msg::InspectionTaskRequest>,
    insp_ack_sub: TypedSubscriber<msg::InspectionTaskAck>,
    insp_ack_demux: RpcDemux<msg::InspectionTaskAck>,
    insp_event_sub: TypedSubscriber<msg::InspectionTaskEvent>,
    op_ctrl_pub: TypedPublisher<msg::OperatorMotionControl>,
    op_sample_pub: TypedPublisher<msg::OperatorMotionSample>,
    op_ack_sub: TypedSubscriber<msg::OperatorMotionAck>,
    op_ack_demux: RpcDemux<msg::OperatorMotionAck>,
    op_status_sub: TypedSubscriber<msg::OperatorMotionStatus>,
    global_path_sub: TypedSubscriber<msg::Path>,
    local_path_sub: TypedSubscriber<msg::Path>,
    trav_sub: TypedSubscriber<msg::OccupancyGrid>,
    joint_sub: TypedSubscriber<msg::JointState>,
    map_scene_sub: TypedSubscriber<msg::MapScene>,
    map_state_sub: TypedSubscriber<msg::MapRuntimeState>,
    state: Mutex<CachedState>,
}

#[derive(Default)]
struct CachedState {
    seq: u64,
    latest_nav_state: Option<msg::NavigationState>,
    latest_op_status: Option<(msg::OperatorMotionStatus, Instant)>,
    latest_ext_state: Option<msg::ExternalControlState>,
    goal_queue: VecDeque<msg::NavigationGoalStatus>,
    goal_by_req: HashMap<String, msg::NavigationGoalStatus>,
    goal_by_task: HashMap<String, msg::NavigationGoalStatus>,
    pending_plans: HashMap<String, msg::PlanResult>,
    pending_global_path: Option<(u64, msg::Path)>,
    pending_local_path: Option<(u64, msg::Path)>,
    pending_trav: Option<(u64, msg::OccupancyGrid)>,
    pending_scene: Option<(u64, msg::MapScene)>,
    scene_health: CMapSceneHealth,
}

impl NavClientHandle {
    fn open(domain_id: i32) -> Result<Self, String> {
        let session = BusSession::open(domain_id, None)?;
        let boot_id = format!("nav-client-rs-{}-{}", std::process::id(), now_unix_ns());
        let host_boot_id = read_host_boot_id(None);
        Ok(Self {
            nav_cmd_pub: session.declare_typed_publisher(
                topics::NAV_COMMAND_REQUEST.wire_key,
                topics::NAV_COMMAND_REQUEST.qos,
            )?,
            nav_ack_sub: session.declare_typed_subscriber(
                topics::NAV_COMMAND_ACK.wire_key,
                topics::NAV_COMMAND_ACK.qos,
            )?,
            nav_ack_demux: RpcDemux::default(),
            nav_state_sub: session.declare_typed_subscriber(
                topics::NAV_STATE.wire_key,
                topics::NAV_STATE.qos,
            )?,
            goal_status_sub: session.declare_typed_subscriber(
                topics::NAV_GOAL_STATUS.wire_key,
                topics::NAV_GOAL_STATUS.qos,
            )?,
            plan_req_pub: session.declare_typed_publisher(
                topics::PLAN_REQUEST.wire_key,
                topics::PLAN_REQUEST.qos,
            )?,
            plan_res_sub: session.declare_typed_subscriber(
                topics::PLAN_RESULT.wire_key,
                topics::PLAN_RESULT.qos,
            )?,
            plan_res_demux: RpcDemux::default(),
            sem_req_pub: session.declare_typed_publisher(
                topics::SEMANTIC_VIEW_REQUEST.wire_key,
                topics::SEMANTIC_VIEW_REQUEST.qos,
            )?,
            sem_res_sub: session.declare_typed_subscriber(
                topics::SEMANTIC_VIEW_RESULT.wire_key,
                topics::SEMANTIC_VIEW_RESULT.qos,
            )?,
            sem_res_demux: RpcDemux::default(),
            slam_req_pub: session.declare_typed_publisher(
                topics::SLAM_RELOCALIZATION_REQUEST.wire_key,
                topics::SLAM_RELOCALIZATION_REQUEST.qos,
            )?,
            slam_res_sub: session.declare_typed_subscriber(
                topics::SLAM_RELOCALIZATION_RESPONSE.wire_key,
                topics::SLAM_RELOCALIZATION_RESPONSE.qos,
            )?,
            slam_res_demux: RpcDemux::default(),
            ext_cmd_pub: session.declare_typed_publisher(
                topics::EXTERNAL_COMMAND.wire_key,
                topics::EXTERNAL_COMMAND.qos,
            )?,
            ext_state_sub: session.declare_typed_subscriber(
                topics::EXTERNAL_CONTROL_STATE.wire_key,
                topics::EXTERNAL_CONTROL_STATE.qos,
            )?,
            exp_cmd_pub: session.declare_typed_publisher(
                topics::EXPLORATION_COMMAND.wire_key,
                topics::EXPLORATION_COMMAND.qos,
            )?,
            exp_ack_sub: session.declare_typed_subscriber(
                topics::EXPLORATION_ACK.wire_key,
                topics::EXPLORATION_ACK.qos,
            )?,
            exp_ack_demux: RpcDemux::default(),
            exp_event_sub: session.declare_typed_subscriber(
                topics::EXPLORATION_RUN_EVENT.wire_key,
                topics::EXPLORATION_RUN_EVENT.qos,
            )?,
            insp_req_pub: session.declare_typed_publisher(
                topics::INSPECTION_TASK_REQUEST.wire_key,
                topics::INSPECTION_TASK_REQUEST.qos,
            )?,
            insp_ack_sub: session.declare_typed_subscriber(
                topics::INSPECTION_TASK_ACK.wire_key,
                topics::INSPECTION_TASK_ACK.qos,
            )?,
            insp_ack_demux: RpcDemux::default(),
            insp_event_sub: session.declare_typed_subscriber(
                topics::INSPECTION_TASK_EVENT.wire_key,
                topics::INSPECTION_TASK_EVENT.qos,
            )?,
            op_ctrl_pub: session.declare_typed_publisher(
                topics::OPERATOR_MOTION_CONTROL.wire_key,
                topics::OPERATOR_MOTION_CONTROL.qos,
            )?,
            op_sample_pub: session.declare_typed_publisher(
                topics::OPERATOR_MOTION_SAMPLE.wire_key,
                topics::OPERATOR_MOTION_SAMPLE.qos,
            )?,
            op_ack_sub: session.declare_typed_subscriber(
                topics::OPERATOR_MOTION_ACK.wire_key,
                topics::OPERATOR_MOTION_ACK.qos,
            )?,
            op_ack_demux: RpcDemux::default(),
            op_status_sub: session.declare_typed_subscriber(
                topics::OPERATOR_MOTION_STATUS.wire_key,
                topics::OPERATOR_MOTION_STATUS.qos,
            )?,
            global_path_sub: session.declare_typed_subscriber(
                topics::GLOBAL_PATH.wire_key,
                topics::GLOBAL_PATH.qos,
            )?,
            local_path_sub: session.declare_typed_subscriber(
                topics::LOCAL_PATH.wire_key,
                topics::LOCAL_PATH.qos,
            )?,
            trav_sub: session.declare_typed_subscriber(
                topics::TRAVERSABILITY.wire_key,
                topics::TRAVERSABILITY.qos,
            )?,
            joint_sub: session.declare_typed_subscriber(
                topics::ROBOT_JOINT_STATES.wire_key,
                topics::ROBOT_JOINT_STATES.qos,
            )?,
            map_scene_sub: session.declare_typed_subscriber(
                topics::MAPS_SCENE.wire_key,
                topics::MAPS_SCENE.qos,
            )?,
            map_state_sub: session.declare_typed_subscriber(
                topics::MAPS_STATE.wire_key,
                topics::MAPS_STATE.qos,
            )?,
            _session: session,
            boot_id,
            host_boot_id,
            state: Mutex::new(CachedState::default()),
        })
    }

    fn send_nav_cmd(
        &self,
        mut req: msg::NavigationCommandRequest,
        timeout_ms: c_int,
    ) -> Result<msg::NavigationCommandAck, String> {
        if req.request_id.is_empty() {
            req.request_id = make_request_id("nav");
        }
        if req.client_id.is_empty() {
            req.client_id = self.boot_id.clone();
        }
        req.header = now_header("map");
        let req_id = req.request_id.clone();
        self.nav_ack_demux.exchange(
            &req_id,
            Duration::from_millis(timeout_ms.max(1) as u64),
            Duration::from_millis(120),
            Duration::from_millis(20),
            || self.nav_cmd_pub.publish(&req),
            |w| self.nav_ack_sub.wait_take(w).map(|o| o.map(|(m, _)| m)),
            || self.nav_ack_sub.take().map(|o| o.map(|(m, _)| m)),
            |ack| ack.request_id.as_str(),
            format!("navigation command timed out (request_id={req_id})"),
        )
    }

    fn send_explore_cmd(
        &self,
        mut req: msg::ExplorationCommandRequest,
        timeout_ms: c_int,
    ) -> Result<msg::ExplorationCommandAck, String> {
        if req.request_id.is_empty() {
            req.request_id = make_request_id("exp");
        }
        req.header = now_header("map");
        let req_id = req.request_id.clone();
        self.exp_ack_demux.exchange(
            &req_id,
            Duration::from_millis(timeout_ms.max(1) as u64),
            Duration::from_millis(120),
            Duration::from_millis(20),
            || self.exp_cmd_pub.publish(&req),
            |w| self.exp_ack_sub.wait_take(w).map(|o| o.map(|(m, _)| m)),
            || self.exp_ack_sub.take().map(|o| o.map(|(m, _)| m)),
            |ack| ack.request_id.as_str(),
            format!("exploration command timed out (request_id={req_id})"),
        )
    }

    fn send_inspection_cmd(
        &self,
        mut req: msg::InspectionTaskRequest,
        timeout_ms: c_int,
    ) -> Result<msg::InspectionTaskAck, String> {
        if req.request_id.is_empty() {
            req.request_id = make_request_id("insp");
        }
        req.header = now_header("map");
        let req_id = req.request_id.clone();
        self.insp_ack_demux.exchange(
            &req_id,
            Duration::from_millis(timeout_ms.max(1) as u64),
            Duration::from_millis(120),
            Duration::from_millis(20),
            || self.insp_req_pub.publish(&req),
            |w| self.insp_ack_sub.wait_take(w).map(|o| o.map(|(m, _)| m)),
            || self.insp_ack_sub.take().map(|o| o.map(|(m, _)| m)),
            |ack| ack.request_id.as_str(),
            format!("inspection command timed out (request_id={req_id})"),
        )
    }

    fn send_op_ctrl(
        &self,
        mut req: msg::OperatorMotionControl,
        timeout_ms: c_int,
    ) -> Result<msg::OperatorMotionAck, String> {
        if req.request_id.is_empty() {
            req.request_id = make_request_id("op");
        }
        req.header = now_header("map");
        let deadline = Instant::now() + Duration::from_millis(timeout_ms.max(1) as u64);
        let mut next_pub = Instant::now();
        while Instant::now() < deadline {
            let now = Instant::now();
            if now >= next_pub {
                self.op_ctrl_pub.publish(&req)?;
                next_pub = now + Duration::from_millis(100);
            }
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                break;
            }
            let until_pub = next_pub
                .saturating_duration_since(Instant::now())
                .max(Duration::from_millis(1));
            let slice = Duration::from_millis(15).min(remaining).min(until_pub);
            match self.op_ack_demux.acquire_or_wait(&req.request_id, slice) {
                DemuxTurn::Matched(ack) => return Ok(ack),
                DemuxTurn::WaitAgain => {}
                DemuxTurn::Reader(_guard) => {
                    let mut matched = None;
                    if let Some((ack, _)) = self.op_ack_sub.wait_take(slice)? {
                        if ack.request_id == req.request_id {
                            matched = Some(ack);
                        } else {
                            self.op_ack_demux.stash(ack.request_id.clone(), ack);
                        }
                    }
                    while let Some((extra, _)) = self.op_ack_sub.take()? {
                        if matched.is_none() && extra.request_id == req.request_id {
                            matched = Some(extra);
                        } else {
                            self.op_ack_demux.stash(extra.request_id.clone(), extra);
                        }
                    }
                    if let Some(ack) = matched {
                        return Ok(ack);
                    }
                }
            }
        }
        if let Some(ack) = self.op_ack_demux.try_pop(&req.request_id) {
            return Ok(ack);
        }
        Err(format!("operator motion control timed out (request_id={})", req.request_id))
    }

    fn drain_goal_statuses(&self, st: &mut CachedState) {
        while let Ok(Some((gs, _))) = self.goal_status_sub.take() {
            if !gs.request_id.is_empty() {
                st.goal_by_req.insert(gs.request_id.clone(), gs.clone());
            }
            if !gs.task_id.is_empty() {
                st.goal_by_task.insert(gs.task_id.clone(), gs.clone());
            }
            st.goal_queue.push_back(gs);
            if st.goal_queue.len() > 256 {
                st.goal_queue.pop_front();
            }
        }
    }
}

fn fill_nav_receipt(dst: &mut CNavigationCommandReceipt, ack: &msg::NavigationCommandAck) {
    write_fixed(&mut dst.task_id, &ack.task_id);
    write_fixed(&mut dst.request_id, &ack.request_id);
    dst.accepted = i32::from(ack.accepted);
    dst.kind = ack.kind;
    write_fixed(&mut dst.reason, &ack.reason);
    dst.endpoint_timestamp_s = stamp_to_s(&ack.header.stamp);
}

fn fill_explore_receipt(dst: &mut CExplorationCommandReceipt, ack: &msg::ExplorationCommandAck) {
    dst.accepted = i32::from(ack.accepted);
    write_fixed(&mut dst.request_id, &ack.request_id);
    write_fixed(&mut dst.exploration_run_id, &ack.exploration_run_id);
    write_fixed(&mut dst.reason, &ack.reason);
    dst.duplicate = i32::from(ack.duplicate);
}

fn fill_op_receipt(dst: &mut COperatorMotionReceipt, ack: &msg::OperatorMotionAck) {
    dst.accepted = i32::from(ack.accepted);
    dst.action = ack.action;
    write_fixed(&mut dst.request_id, &ack.request_id);
    write_fixed(&mut dst.source_id, &ack.source_id);
    dst.source_epoch = ack.source_epoch;
    dst.source_sequence = ack.source_sequence;
    dst.accepted_sequence = ack.accepted_sequence;
    dst.final_output_sequence = ack.final_output_sequence;
    dst.endpoint_timestamp_s = stamp_to_s(&ack.header.stamp);
    write_fixed(&mut dst.reason, &ack.reason);
}

fn fill_goal_status(dst: &mut CNavigationGoalStatus, gs: &msg::NavigationGoalStatus) {
    dst.timestamp_s = stamp_to_s(&gs.header.stamp);
    write_fixed(&mut dst.frame_id, &gs.header.frame_id);
    write_fixed(&mut dst.boot_id, &gs.boot_id);
    dst.sequence = gs.event_sequence;
    write_fixed(&mut dst.task_id, &gs.task_id);
    write_fixed(&mut dst.request_id, &gs.request_id);
    dst.state = gs.state;
    dst.goal_epoch = gs.goal_epoch;
    write_fixed(&mut dst.reason, &gs.reason);
}

unsafe fn with_handle<F>(handle: *mut c_void, f: F) -> c_int
where
    F: FnOnce(&NavClientHandle) -> Result<c_int, String>,
{
    if handle.is_null() {
        set_last_error("null navigation client handle");
        return -1;
    }
    let client = &*(handle as *const NavClientHandle);
    match catch_unwind(AssertUnwindSafe(|| f(client))) {
        Ok(Ok(code)) => code,
        Ok(Err(e)) => {
            set_last_error(&e);
            -1
        }
        Err(_) => {
            set_last_error("panic in native navigation client");
            -1
        }
    }
}

struct CloudXyziLayout {
    ox: usize,
    oy: usize,
    oz: usize,
    oi: Option<usize>,
    step: usize,
    count: usize,
    packed_le_xyzi: bool,
}

fn cloud_xyzi_layout(cloud: &msg::PointCloud2) -> Option<CloudXyziLayout> {
    let mut ox = None;
    let mut oy = None;
    let mut oz = None;
    let mut oi = None;
    for f in &cloud.fields {
        match f.name.as_str() {
            "x" => ox = Some(f.offset as usize),
            "y" => oy = Some(f.offset as usize),
            "z" => oz = Some(f.offset as usize),
            "intensity" | "i" => oi = Some(f.offset as usize),
            _ => {}
        }
    }
    let (ox, oy, oz) = (ox?, oy?, oz?);
    let step = cloud.point_step as usize;
    if step < 12 || cloud.data.is_empty() {
        return None;
    }
    let count = (cloud.data.len() / step).min(MAP_SCENE_MAX_POINTS_PER_LAYER);
    if count == 0 {
        return None;
    }
    let packed_le_xyzi = cfg!(target_endian = "little")
        && !cloud.is_bigendian
        && step == 16
        && ox == 0
        && oy == 4
        && oz == 8
        && oi == Some(12);
    Some(CloudXyziLayout {
        ox,
        oy,
        oz,
        oi,
        step,
        count,
        packed_le_xyzi,
    })
}

/// # Safety
/// Caller must ensure `dst` points to a writable buffer of at least `layout.count` elements.
unsafe fn write_cloud_xyzi(
    cloud: &msg::PointCloud2,
    layout: &CloudXyziLayout,
    dst: *mut CMapScenePoint,
) {
    if layout.count == 0 || dst.is_null() {
        return;
    }
    if layout.packed_le_xyzi {
        ptr::copy_nonoverlapping(
            cloud.data.as_ptr(),
            dst.cast::<u8>(),
            layout.count * std::mem::size_of::<CMapScenePoint>(),
        );
        return;
    }
    let rf = |off: usize| -> f32 {
        if off + 4 <= cloud.data.len() {
            f32::from_le_bytes([
                cloud.data[off],
                cloud.data[off + 1],
                cloud.data[off + 2],
                cloud.data[off + 3],
            ])
        } else {
            0.0
        }
    };
    let out = slice::from_raw_parts_mut(dst, layout.count);
    for (i, slot) in out.iter_mut().enumerate() {
        let base = i * layout.step;
        *slot = CMapScenePoint {
            x: rf(base + layout.ox),
            y: rf(base + layout.oy),
            z: rf(base + layout.oz),
            intensity: layout.oi.map(|o| rf(base + o)).unwrap_or(0.0),
        };
    }
}

fn grid_header_from_msg(g: &msg::MapGrid) -> CMapSceneGridHeader {
    let count = g.data.len().min(MAP_SCENE_MAX_GRID_CELLS_PER_LAYER) as u64;
    CMapSceneGridHeader {
        width: g.info.width,
        height: g.info.height,
        resolution: g.info.resolution,
        origin_x: g.info.origin.position.x,
        origin_y: g.info.origin.position.y,
        origin_z: g.info.origin.position.z,
        origin_qx: g.info.origin.orientation.x,
        origin_qy: g.info.origin.orientation.y,
        origin_qz: g.info.origin.orientation.z,
        origin_qw: g.info.origin.orientation.w,
        cell_count: count,
    }
}

// ============================================================================
// Core Lifecycle Exports
// ============================================================================

#[no_mangle]
pub extern "C" fn lingtu_nav_client_abi_version() -> u32 {
    LINGTU_NAV_CLIENT_ABI_VERSION
}

#[no_mangle]
pub extern "C" fn lingtu_nav_client_create(domain_id: c_int) -> *mut c_void {
    catch_unwind(AssertUnwindSafe(|| match NavClientHandle::open(domain_id) {
        Ok(h) => {
            set_last_error("");
            Box::into_raw(Box::new(h)) as *mut c_void
        }
        Err(e) => {
            set_last_error(&e);
            ptr::null_mut()
        }
    }))
    .unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_destroy(handle: *mut c_void) {
    if handle.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| {
        drop(Box::from_raw(handle as *mut NavClientHandle));
    }));
}

#[no_mangle]
pub extern "C" fn lingtu_nav_client_last_error(_handle: *mut c_void) -> *const c_char {
    TLS_LAST_ERROR.with(|slot| slot.borrow().as_ptr())
}

// ============================================================================
// Navigation Command Exports
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_start_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    map_id: *const c_char,
    map_content_epoch: i64,
    max_speed_mps: f64,
    acceptance_radius_m: f64,
    continue_motion: c_int,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::GOAL;
        req.task_id = opt_cstr(task_id);
        req.request_id = opt_cstr(request_id);
        req.goal = msg::Pose {
            position: msg::Point { x, y, z },
            orientation: quat_from_yaw(if yaw.is_finite() { yaw } else { 0.0 }),
        };
        req.map_id = opt_cstr(map_id);
        req.map_content_epoch = map_content_epoch;
        req.max_speed_mps = max_speed_mps;
        req.acceptance_radius_m = acceptance_radius_m;
        req.continue_motion = continue_motion != 0;
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_preview_plan(
    handle: *mut c_void,
    request_id: *const c_char,
    x: f64,
    y: f64,
    z: f64,
    acceptance_radius_m: f64,
    timeout_ms: c_int,
    result: *mut CPlanResult,
    points: *mut CPathPoint,
    point_capacity: u64,
) -> c_int {
    with_handle(handle, |c| {
        if result.is_null() {
            return Err("result pointer is null".to_owned());
        }
        let req_id = opt_cstr(request_id);
        if req_id.is_empty() {
            return Err("request_id is required".to_owned());
        }

        let cached = {
            let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
            st.pending_plans.remove(&req_id)
        };
        let pr = match cached {
            Some(found) => found,
            None => {
                let req = msg::PlanRequest {
                    header: now_header("map"),
                    request_id: req_id.clone(),
                    goal: msg::Point { x, y, z },
                    acceptance_radius_m,
                };
                c.plan_res_demux.exchange(
                    &req_id,
                    Duration::from_millis(timeout_ms.max(1) as u64),
                    Duration::from_millis(150),
                    Duration::from_millis(20),
                    || c.plan_req_pub.publish(&req),
                    |w| c.plan_res_sub.wait_take(w).map(|o| o.map(|(m, _)| m)),
                    || c.plan_res_sub.take().map(|o| o.map(|(m, _)| m)),
                    |res| res.request_id.as_str(),
                    format!("plan preview timed out (request_id={req_id})"),
                )?
            }
        };

        let dst = &mut *result;
        dst.timestamp_s = stamp_to_s(&pr.header.stamp);
        write_fixed(&mut dst.frame_id, &pr.header.frame_id);
        write_fixed(&mut dst.request_id, &pr.request_id);
        dst.feasible = i32::from(pr.feasible);
        dst.start_valid = i32::from(pr.start_valid);
        write_fixed(&mut dst.reason, &pr.reason);
        dst.elapsed_ms = pr.elapsed_ms;
        write_fixed(&mut dst.planner, &pr.planner);
        dst.start = CPathPoint {
            x: pr.start.x,
            y: pr.start.y,
            z: pr.start.z,
        };
        dst.goal = CPathPoint {
            x: pr.goal.x,
            y: pr.goal.y,
            z: pr.goal.z,
        };
        dst.point_count = pr.path.len() as u64;

        if pr.path.is_empty() {
            return Ok(1);
        }
        if points.is_null() || (point_capacity as usize) < pr.path.len() {
            let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
            st.pending_plans.insert(req_id, pr);
            return Ok(2);
        }
        let out_slice = slice::from_raw_parts_mut(points, pr.path.len());
        for (dst_p, src_p) in out_slice.iter_mut().zip(pr.path.iter()) {
            *dst_p = CPathPoint {
                x: src_p.x,
                y: src_p.y,
                z: src_p.z,
            };
        }
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_query_semantic_views(
    handle: *mut c_void,
    boot_id: *const c_char,
    map_id: *const c_char,
    map_content_epoch: i64,
    frame_id: *const c_char,
    frame_epoch: u64,
    reference_z: f64,
    camera_range_m: f64,
    camera_horizontal_fov_rad: f64,
    views: *const CSemanticCameraView,
    view_count: u32,
    timeout_ms: c_int,
    result: *mut CSemanticViewResult,
) -> c_int {
    with_handle(handle, |c| {
        if result.is_null() {
            return Err("result pointer is null".to_owned());
        }
        if view_count as usize > SEMANTIC_VIEW_MAX_VIEWS {
            return Err("view_count exceeds limit".to_owned());
        }
        let req_id = make_request_id("semview");
        let mut msg_views = Vec::with_capacity(view_count as usize);
        if view_count > 0 && !views.is_null() {
            for v in slice::from_raw_parts(views, view_count as usize) {
                msg_views.push(msg::SemanticCameraView {
                    x: v.x,
                    y: v.y,
                    yaw: v.yaw,
                    range_m: v.range_m,
                    horizontal_fov_rad: v.horizontal_fov_rad,
                });
            }
        }
        let req = msg::SemanticViewRequest {
            header: now_header(&opt_cstr(frame_id)),
            request_id: req_id.clone(),
            boot_id: opt_cstr(boot_id),
            map_id: opt_cstr(map_id),
            map_content_epoch,
            frame_epoch,
            reference_z,
            camera_range_m,
            camera_horizontal_fov_rad,
            views: msg_views,
        };
        let res = c.sem_res_demux.exchange(
            &req_id,
            Duration::from_millis(timeout_ms.max(1) as u64),
            Duration::from_millis(150),
            Duration::from_millis(20),
            || c.sem_req_pub.publish(&req),
            |w| c.sem_res_sub.wait_take(w).map(|o| o.map(|(m, _)| m)),
            || c.sem_res_sub.take().map(|o| o.map(|(m, _)| m)),
            |r| r.request_id.as_str(),
            format!("semantic view query timed out (request_id={req_id})"),
        )?;
        let dst = &mut *result;
        dst.timestamp_s = stamp_to_s(&res.header.stamp);
        write_fixed(&mut dst.frame_id, &res.header.frame_id);
        write_fixed(&mut dst.request_id, &res.request_id);
        write_fixed(&mut dst.boot_id, &res.boot_id);
        write_fixed(&mut dst.map_id, &res.map_id);
        dst.map_content_epoch = res.map_content_epoch;
        dst.frame_epoch = res.frame_epoch;
        dst.reference_z = res.reference_z;
        dst.available = i32::from(res.available);
        dst.geometry_exhausted = i32::from(res.geometry_exhausted);
        write_fixed(&mut dst.reason, &res.reason);
        let n = res.candidates.len().min(SEMANTIC_VIEW_MAX_CANDIDATES);
        dst.candidate_count = n as u32;
        for (slot, cand) in dst.candidates[..n].iter_mut().zip(res.candidates.iter()) {
            *slot = CSemanticViewCandidate {
                x: cand.position.x,
                y: cand.position.y,
                z: cand.position.z,
                yaw: cand.yaw,
                score: cand.score,
                route_cost_m: cand.route_cost_m,
                visible_cells: cand.visible_cells,
            };
        }
        Ok(0)
    })
}

unsafe fn task_lifecycle_cmd(
    handle: *mut c_void,
    kind: i32,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = kind;
        req.task_id = opt_cstr(task_id);
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_cancel_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    task_lifecycle_cmd(
        handle,
        enums::NavigationCommandKind::TASK_CANCEL,
        task_id,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_pause_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    task_lifecycle_cmd(
        handle,
        enums::NavigationCommandKind::PAUSE_TASK,
        task_id,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_resume_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    task_lifecycle_cmd(
        handle,
        enums::NavigationCommandKind::RESUME_TASK,
        task_id,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_select_planner(
    handle: *mut c_void,
    name: *const c_char,
    request_id: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::SELECT_PLANNER;
        req.local_planner = opt_cstr(name);
        req.request_id = opt_cstr(request_id);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_configure_mode(
    handle: *mut c_void,
    control_mode: i32,
    teleop_local_planner: i32,
    map_path: *const c_char,
    map_id: *const c_char,
    map_content_epoch: i64,
    map_frame: *const c_char,
    mode_name: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::CONFIGURE_MODE;
        req.control_mode = control_mode;
        req.teleop_local_planner = teleop_local_planner != 0;
        req.map_path = opt_cstr(map_path);
        req.map_id = opt_cstr(map_id);
        req.map_content_epoch = map_content_epoch;
        req.map_frame = opt_cstr(map_frame);
        req.profile_name = opt_cstr(mode_name);
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_prewarm_map(
    handle: *mut c_void,
    map_path: *const c_char,
    map_id: *const c_char,
    map_content_epoch: i64,
    map_frame: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::PREWARM_MAP;
        req.map_path = opt_cstr(map_path);
        req.map_id = opt_cstr(map_id);
        req.map_content_epoch = map_content_epoch;
        req.map_frame = opt_cstr(map_frame);
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_slam_command(
    handle: *mut c_void,
    action: *const c_char,
    map_path: *const c_char,
    has_initial_pose: i32,
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    timeout_ms: c_int,
    request_id: *const c_char,
    response: *mut CSlamCommandResponse,
) -> c_int {
    with_handle(handle, |c| {
        if response.is_null() {
            return Err("response pointer is null".to_owned());
        }
        let mut req_id = opt_cstr(request_id);
        if req_id.is_empty() {
            req_id = make_request_id("slam");
        }
        let req = msg::RelocalizationRequest {
            request_id: req_id.clone(),
            action: opt_cstr(action),
            engine: String::new(),
            map_path: opt_cstr(map_path),
            has_initial_pose: has_initial_pose != 0,
            initial_pose: msg::Pose {
                position: msg::Point { x, y, z },
                orientation: quat_from_yaw(yaw),
            },
            timeout_s: (timeout_ms.max(100) as f64) * 1e-3,
        };
        let resp = c.slam_res_demux.exchange(
            &req_id,
            Duration::from_millis(timeout_ms.max(100) as u64),
            Duration::from_millis(200),
            Duration::from_millis(25),
            || c.slam_req_pub.publish(&req),
            |w| c.slam_res_sub.wait_take(w).map(|o| o.map(|(m, _)| m)),
            || c.slam_res_sub.take().map(|o| o.map(|(m, _)| m)),
            |r| r.request_id.as_str(),
            format!("slam command timed out (request_id={req_id})"),
        )?;
        let dst = &mut *response;
        dst.success = i32::from(resp.success);
        dst.map_loaded = i32::from(resp.map_loaded);
        write_fixed(&mut dst.request_id, &resp.request_id);
        write_fixed(&mut dst.action, &resp.action);
        write_fixed(&mut dst.engine, &resp.engine);
        write_fixed(&mut dst.state, &resp.state);
        write_fixed(&mut dst.message, &resp.message);
        dst.quality = resp.quality;
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_set_task_speed_limit(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    max_speed_mps: f64,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::TASK_SPEED_LIMIT;
        req.task_id = opt_cstr(task_id);
        req.request_id = opt_cstr(request_id);
        req.max_speed_mps = max_speed_mps;
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

unsafe fn simple_reason_cmd(
    handle: *mut c_void,
    kind: i32,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    with_handle(handle, |c| {
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = kind;
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        if ack.accepted {
            Ok(0)
        } else {
            Err(if ack.reason.is_empty() {
                "command rejected".to_owned()
            } else {
                ack.reason
            })
        }
    })
}

unsafe fn reason_receipt_cmd(
    handle: *mut c_void,
    kind: i32,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = kind;
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_stop(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    simple_reason_cmd(handle, enums::NavigationCommandKind::STOP, request_id, reason, timeout_ms)
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_estop(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    simple_reason_cmd(handle, enums::NavigationCommandKind::ESTOP, request_id, reason, timeout_ms)
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_clear_estop(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    simple_reason_cmd(
        handle,
        enums::NavigationCommandKind::CLEAR_ESTOP,
        request_id,
        reason,
        timeout_ms,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_resume_autonomy(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    simple_reason_cmd(
        handle,
        enums::NavigationCommandKind::RESUME_AUTONOMY,
        request_id,
        reason,
        timeout_ms,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_resume_autonomy_with_receipt(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    reason_receipt_cmd(
        handle,
        enums::NavigationCommandKind::RESUME_AUTONOMY,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_stand(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    reason_receipt_cmd(
        handle,
        enums::NavigationCommandKind::STAND,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_sit(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    reason_receipt_cmd(
        handle,
        enums::NavigationCommandKind::SIT,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_enable_motors(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    reason_receipt_cmd(
        handle,
        enums::NavigationCommandKind::ENABLE_MOTORS,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_disable_motors(
    handle: *mut c_void,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    reason_receipt_cmd(
        handle,
        enums::NavigationCommandKind::DISABLE_MOTORS,
        request_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_switch_profile(
    handle: *mut c_void,
    request_id: *const c_char,
    name: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = enums::NavigationCommandKind::SWITCH_PROFILE;
        req.request_id = opt_cstr(request_id);
        req.profile_name = opt_cstr(name);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_external_control(
    handle: *mut c_void,
    kind: i32,
    session_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CNavigationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::NavigationCommandRequest::default();
        req.kind = kind;
        req.external_session_id = opt_cstr(session_id);
        req.request_id = opt_cstr(request_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_nav_cmd(req, timeout_ms)?;
        fill_nav_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_external_frame(
    handle: *mut c_void,
    session_id: *const c_char,
    sequence: u64,
    input_window: u64,
    joints: *const CExternalJoint,
    count: u32,
) -> c_int {
    with_handle(handle, |c| {
        if joints.is_null() || count != 16 {
            return Err("external_frame requires 16 joints".to_owned());
        }
        let raw = slice::from_raw_parts(joints, 16);
        let mut out_joints: [msg::ExternalJointCommand; 16] = Default::default();
        for (dst, src) in out_joints.iter_mut().zip(raw.iter()) {
            *dst = msg::ExternalJointCommand {
                q: src.q,
                dq: src.dq,
                kp: src.kp,
                kd: src.kd,
                tau: src.tau,
            };
        }
        let cmd = msg::ExternalCommand {
            host_boot_id: c.host_boot_id.clone(),
            session_id: opt_cstr(session_id),
            frame_sequence: sequence,
            source_boottime_ns: now_boottime_ns(),
            input_window,
            heartbeat: false,
            joints: out_joints,
        };
        c.ext_cmd_pub.publish(&cmd)?;
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_external_heartbeat(
    handle: *mut c_void,
    session_id: *const c_char,
) -> c_int {
    with_handle(handle, |c| {
        let cmd = msg::ExternalCommand {
            host_boot_id: c.host_boot_id.clone(),
            session_id: opt_cstr(session_id),
            frame_sequence: 0,
            source_boottime_ns: now_boottime_ns(),
            input_window: 0,
            heartbeat: true,
            joints: Default::default(),
        };
        c.ext_cmd_pub.publish(&cmd)?;
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_external_status(
    handle: *mut c_void,
    state: *mut CExternalState,
) -> c_int {
    with_handle(handle, |c| {
        if state.is_null() {
            return Err("state pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        while let Ok(Some((es, _))) = c.ext_state_sub.take() {
            st.latest_ext_state = Some(es);
        }
        let Some(ref es) = st.latest_ext_state else {
            return Ok(0);
        };
        let dst = &mut *state;
        write_fixed(&mut dst.session_id, &es.session_id);
        dst.selected = u8::from(es.selected);
        dst.active = u8::from(es.active);
        dst.motors_enabled = u8::from(es.motors_enabled);
        dst.fresh = u8::from(es.fresh);
        dst.last_sequence = es.last_sequence;
        dst.joint_count = es.joint_count;
        write_fixed(&mut dst.reason, &es.reason);
        dst.input_window = es.input_window;
        dst.motor_disable_confirmed = u8::from(es.motor_disable_confirmed);
        Ok(1)
    })
}

// ============================================================================
// Exploration & Inspection Command Exports
// ============================================================================

unsafe fn simple_explore_cmd(
    handle: *mut c_void,
    kind: i32,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::ExplorationCommandRequest::default();
        req.kind = kind;
        req.request_id = opt_cstr(request_id);
        req.exploration_run_id = opt_cstr(exploration_run_id);
        req.product_session_id = opt_cstr(product_session_id);
        req.reason = opt_cstr(reason);
        let ack = c.send_explore_cmd(req, timeout_ms)?;
        fill_explore_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_start_exploration(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    simple_explore_cmd(
        handle,
        enums::ExplorationCommandKind::START,
        request_id,
        exploration_run_id,
        product_session_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_pause_exploration(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    simple_explore_cmd(
        handle,
        enums::ExplorationCommandKind::PAUSE,
        request_id,
        exploration_run_id,
        product_session_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_resume_exploration(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    simple_explore_cmd(
        handle,
        enums::ExplorationCommandKind::RESUME,
        request_id,
        exploration_run_id,
        product_session_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_stop_exploration(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    simple_explore_cmd(
        handle,
        enums::ExplorationCommandKind::STOP,
        request_id,
        exploration_run_id,
        product_session_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_set_directed_exploration_target(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    x: f64,
    y: f64,
    ttl_s: f64,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::ExplorationCommandRequest::default();
        req.kind = enums::ExplorationCommandKind::SET_DIRECTED_TARGET;
        req.request_id = opt_cstr(request_id);
        req.exploration_run_id = opt_cstr(exploration_run_id);
        req.product_session_id = opt_cstr(product_session_id);
        req.has_directed_target = true;
        req.directed_target_x = x;
        req.directed_target_y = y;
        req.directed_target_ttl_s = ttl_s;
        req.reason = opt_cstr(reason);
        let ack = c.send_explore_cmd(req, timeout_ms)?;
        fill_explore_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_clear_directed_exploration_target(
    handle: *mut c_void,
    request_id: *const c_char,
    exploration_run_id: *const c_char,
    product_session_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    simple_explore_cmd(
        handle,
        enums::ExplorationCommandKind::CLEAR_DIRECTED_TARGET,
        request_id,
        exploration_run_id,
        product_session_id,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_configure_exploration_route(
    handle: *mut c_void,
    request_id: *const c_char,
    route: *const c_char,
    product_session_id: *const c_char,
    map_id: *const c_char,
    map_content_epoch: i64,
    map_frame: *const c_char,
    occupancy_path: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut CExplorationCommandReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let mut req = msg::ExplorationCommandRequest::default();
        req.kind = enums::ExplorationCommandKind::CONFIGURE_ROUTE;
        req.request_id = opt_cstr(request_id);
        req.route = opt_cstr(route);
        req.product_session_id = opt_cstr(product_session_id);
        req.map_id = opt_cstr(map_id);
        req.map_content_epoch = map_content_epoch;
        req.map_frame = opt_cstr(map_frame);
        req.occupancy_path = opt_cstr(occupancy_path);
        req.reason = opt_cstr(reason);
        let ack = c.send_explore_cmd(req, timeout_ms)?;
        fill_explore_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_start_inspection_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    route_id: *const c_char,
    route_revision: u64,
    timeout_ms: c_int,
) -> c_int {
    with_handle(handle, |c| {
        let req = msg::InspectionTaskRequest {
            header: now_header("map"),
            task_id: opt_cstr(task_id),
            request_id: opt_cstr(request_id),
            kind: enums::InspectionCommandKind::START,
            route_id: opt_cstr(route_id),
            route_revision,
            reason: String::new(),
        };
        let ack = c.send_inspection_cmd(req, timeout_ms)?;
        if ack.accepted {
            Ok(0)
        } else {
            Err(ack.reason)
        }
    })
}

unsafe fn inspection_lifecycle_cmd(
    handle: *mut c_void,
    kind: i32,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    with_handle(handle, |c| {
        let req = msg::InspectionTaskRequest {
            header: now_header("map"),
            task_id: opt_cstr(task_id),
            request_id: opt_cstr(request_id),
            kind,
            route_id: String::new(),
            route_revision: 0,
            reason: opt_cstr(reason),
        };
        let ack = c.send_inspection_cmd(req, timeout_ms)?;
        if ack.accepted {
            Ok(0)
        } else {
            Err(ack.reason)
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_pause_inspection_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    inspection_lifecycle_cmd(
        handle,
        enums::InspectionCommandKind::PAUSE,
        task_id,
        request_id,
        reason,
        timeout_ms,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_resume_inspection_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    inspection_lifecycle_cmd(
        handle,
        enums::InspectionCommandKind::RESUME,
        task_id,
        request_id,
        reason,
        timeout_ms,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_cancel_inspection_task(
    handle: *mut c_void,
    task_id: *const c_char,
    request_id: *const c_char,
    reason: *const c_char,
    timeout_ms: c_int,
) -> c_int {
    inspection_lifecycle_cmd(
        handle,
        enums::InspectionCommandKind::CANCEL,
        task_id,
        request_id,
        reason,
        timeout_ms,
    )
}

// ============================================================================
// Operator Motion Exports
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_operator_motion_claim(
    handle: *mut c_void,
    request_id: *const c_char,
    source_id: *const c_char,
    source_epoch: u64,
    sequence: u64,
    lease_ttl_ms: c_uint,
    timeout_ms: c_int,
    receipt: *mut COperatorMotionReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let req = msg::OperatorMotionControl {
            header: now_header("map"),
            source_id: opt_cstr(source_id),
            source_epoch,
            source_sequence: sequence,
            request_id: opt_cstr(request_id),
            action: enums::OperatorMotionAction::CLAIM,
            lease_ttl_ms,
            reason: "claim".to_owned(),
        };
        let ack = c.send_op_ctrl(req, timeout_ms)?;
        fill_op_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_operator_motion_sample(
    handle: *mut c_void,
    request_id: *const c_char,
    source_id: *const c_char,
    source_epoch: u64,
    sequence: u64,
    deadman: c_int,
    manual_mode: c_int,
    vx: f64,
    vy: f64,
    wz: f64,
    freshness_budget_ms: c_uint,
    _timeout_ms: c_int,
) -> c_int {
    with_handle(handle, |c| {
        let sample = msg::OperatorMotionSample {
            header: now_header("map"),
            source_id: opt_cstr(source_id),
            source_epoch,
            source_sequence: sequence,
            request_id: opt_cstr(request_id),
            deadman: deadman != 0,
            manual_mode: manual_mode != 0,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: vx, y: vy, z: 0.0 },
                angular: msg::Vector3 { x: 0.0, y: 0.0, z: wz },
            },
            freshness_budget_ms,
            source_stamp_ns: now_unix_ns(),
        };
        c.op_sample_pub.publish(&sample)?;
        Ok(0)
    })
}

unsafe fn op_reason_ctrl(
    handle: *mut c_void,
    action: i32,
    request_id: *const c_char,
    source_id: *const c_char,
    source_epoch: u64,
    sequence: u64,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut COperatorMotionReceipt,
) -> c_int {
    with_handle(handle, |c| {
        if receipt.is_null() {
            return Err("receipt pointer is null".to_owned());
        }
        let req = msg::OperatorMotionControl {
            header: now_header("map"),
            source_id: opt_cstr(source_id),
            source_epoch,
            source_sequence: sequence,
            request_id: opt_cstr(request_id),
            action,
            lease_ttl_ms: 0,
            reason: opt_cstr(reason),
        };
        let ack = c.send_op_ctrl(req, timeout_ms)?;
        fill_op_receipt(&mut *receipt, &ack);
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_operator_motion_hold(
    handle: *mut c_void,
    request_id: *const c_char,
    source_id: *const c_char,
    source_epoch: u64,
    sequence: u64,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut COperatorMotionReceipt,
) -> c_int {
    op_reason_ctrl(
        handle,
        enums::OperatorMotionAction::HOLD,
        request_id,
        source_id,
        source_epoch,
        sequence,
        reason,
        timeout_ms,
        receipt,
    )
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_operator_motion_release(
    handle: *mut c_void,
    request_id: *const c_char,
    source_id: *const c_char,
    source_epoch: u64,
    sequence: u64,
    reason: *const c_char,
    timeout_ms: c_int,
    receipt: *mut COperatorMotionReceipt,
) -> c_int {
    op_reason_ctrl(
        handle,
        enums::OperatorMotionAction::RELEASE,
        request_id,
        source_id,
        source_epoch,
        sequence,
        reason,
        timeout_ms,
        receipt,
    )
}

// ============================================================================
// Telemetry & Event Reader Exports
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_read_navigation_state(
    handle: *mut c_void,
    state: *mut CNavigationState,
) -> c_int {
    with_handle(handle, |c| {
        if state.is_null() {
            return Err("state pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((ns, _, _)) = c.nav_state_sub.take_latest()? {
            st.latest_nav_state = Some(ns);
        }
        let Some(ref ns) = st.latest_nav_state else {
            return Ok(0);
        };
        let dst = &mut *state;
        dst.timestamp_s = stamp_to_s(&ns.header.stamp);
        write_fixed(&mut dst.frame_id, &ns.header.frame_id);
        write_fixed(&mut dst.boot_id, &ns.boot_id);
        dst.sequence = ns.state_sequence;
        dst.control_mode = ns.control_mode;
        dst.teleop_local_planner = i32::from(ns.teleop_local_planner);
        dst.lifecycle_state = ns.lifecycle_state;
        write_fixed(&mut dst.active_task_id, &ns.active_task_id);
        write_fixed(&mut dst.active_request_id, &ns.active_request_id);
        dst.goal_epoch = ns.goal_epoch;
        write_fixed(&mut dst.map_id, &ns.map_id);
        dst.map_content_epoch = ns.map_content_epoch;
        dst.planning_state = ns.planning_state;
        dst.execution_state = ns.execution_state;
        dst.recovery_state = ns.recovery_state;
        dst.progress = ns.progress;
        write_fixed(&mut dst.authority, &ns.authority);
        write_fixed(&mut dst.hold_reason, &ns.hold_reason);
        write_fixed(&mut dst.failure_code, &ns.failure_code);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_read_operator_motion_status(
    handle: *mut c_void,
    max_age_ms: u32,
    state: *mut COperatorMotionStatus,
) -> c_int {
    with_handle(handle, |c| {
        if state.is_null() {
            return Err("state pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((os, _, _)) = c.op_status_sub.take_latest()? {
            st.latest_op_status = Some((os, Instant::now()));
        }
        let Some((ref os, recv_at)) = st.latest_op_status else {
            return Ok(0);
        };
        let age_ms = recv_at.elapsed().as_secs_f64() * 1000.0;
        let dst = &mut *state;
        dst.timestamp_s = stamp_to_s(&os.header.stamp).max(1.0);
        write_fixed(&mut dst.active_source_id, &os.active_source_id);
        dst.active_source_epoch = os.active_source_epoch;
        dst.has_active_authority = i32::from(os.has_active_authority);
        dst.holding = i32::from(os.holding);
        dst.has_active_sample = i32::from(os.has_active_sample);
        dst.last_sample_sequence = os.last_sample_sequence;
        dst.admitted_sequence = os.admitted_sequence;
        dst.final_output_sequence = os.final_output_sequence;
        write_fixed(&mut dst.authority_reason, &os.authority_reason);
        write_fixed(&mut dst.input_gate_reason, &os.input_gate_reason);
        dst.received_age_ms = age_ms;
        dst.fresh = i32::from(age_ms <= max_age_ms as f64);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_navigation_goal_status(
    handle: *mut c_void,
    status: *mut CNavigationGoalStatus,
) -> c_int {
    with_handle(handle, |c| {
        if status.is_null() {
            return Err("status pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        c.drain_goal_statuses(&mut st);
        let Some(gs) = st.goal_queue.pop_front() else {
            return Ok(0);
        };
        fill_goal_status(&mut *status, &gs);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_get_navigation_goal_status(
    handle: *mut c_void,
    request_id: *const c_char,
    status: *mut CNavigationGoalStatus,
) -> c_int {
    with_handle(handle, |c| {
        if status.is_null() {
            return Err("status pointer is null".to_owned());
        }
        let key = opt_cstr(request_id);
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        c.drain_goal_statuses(&mut st);
        let Some(gs) = st.goal_by_req.get(&key) else {
            return Ok(0);
        };
        fill_goal_status(&mut *status, gs);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_get_navigation_task_status(
    handle: *mut c_void,
    task_id: *const c_char,
    status: *mut CNavigationGoalStatus,
) -> c_int {
    with_handle(handle, |c| {
        if status.is_null() {
            return Err("status pointer is null".to_owned());
        }
        let key = opt_cstr(task_id);
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        c.drain_goal_statuses(&mut st);
        let Some(gs) = st.goal_by_task.get(&key) else {
            return Ok(0);
        };
        fill_goal_status(&mut *status, gs);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_inspection_task_event(
    handle: *mut c_void,
    event: *mut CInspectionTaskEvent,
) -> c_int {
    with_handle(handle, |c| {
        if event.is_null() {
            return Err("event pointer is null".to_owned());
        }
        let Some((ev, _)) = c.insp_event_sub.take()? else {
            return Ok(0);
        };
        let dst = &mut *event;
        dst.timestamp_s = stamp_to_s(&ev.header.stamp);
        write_fixed(&mut dst.frame_id, &ev.header.frame_id);
        write_fixed(&mut dst.boot_id, &ev.boot_id);
        dst.event_sequence = ev.event_sequence;
        dst.kind = ev.kind;
        write_fixed(&mut dst.task_id, &ev.task_id);
        write_fixed(&mut dst.request_id, &ev.request_id);
        dst.state = ev.state;
        write_fixed(&mut dst.map_id, &ev.map_id);
        dst.map_content_epoch = ev.map_content_epoch;
        write_fixed(&mut dst.route_id, &ev.route_id);
        dst.route_revision = ev.route_revision;
        dst.point_index = ev.point_index;
        dst.point_count = ev.point_count;
        dst.loop_index = ev.loop_index;
        dst.retry_count = ev.retry_count;
        write_fixed(&mut dst.action, &ev.action);
        write_fixed(&mut dst.action_request_id, &ev.action_request_id);
        write_fixed(&mut dst.evidence_id, &ev.evidence_id);
        write_fixed(&mut dst.reason, &ev.reason);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_exploration_run_event(
    handle: *mut c_void,
    event: *mut CExplorationRunEvent,
) -> c_int {
    with_handle(handle, |c| {
        if event.is_null() {
            return Err("event pointer is null".to_owned());
        }
        let Some((ev, _)) = c.exp_event_sub.take()? else {
            return Ok(0);
        };
        let dst = &mut *event;
        dst.timestamp_s = ev.timestamp_s;
        write_fixed(&mut dst.frame_id, &ev.frame_id);
        write_fixed(&mut dst.boot_id, &ev.boot_id);
        dst.event_sequence = ev.event_sequence;
        dst.kind = ev.kind;
        write_fixed(&mut dst.exploration_run_id, &ev.exploration_run_id);
        write_fixed(&mut dst.start_request_id, &ev.start_request_id);
        write_fixed(&mut dst.command_request_id, &ev.command_request_id);
        write_fixed(&mut dst.product_session_id, &ev.product_session_id);
        dst.state = ev.state;
        write_fixed(&mut dst.route, &ev.route);
        write_fixed(&mut dst.map_id, &ev.map_id);
        dst.map_content_epoch = ev.map_content_epoch;
        write_fixed(&mut dst.reason, &ev.reason);
        dst.motion_stop_confirmed = i32::from(ev.motion_stop_confirmed);
        write_fixed(&mut dst.motion_stop_reason, &ev.motion_stop_reason);
        Ok(1)
    })
}

unsafe fn take_path_impl(
    c: &NavClientHandle,
    is_global: bool,
    header: *mut CPathHeader,
    points: *mut CPathPoint,
    point_capacity: u64,
) -> Result<c_int, String> {
    if header.is_null() {
        return Err("header pointer is null".to_owned());
    }
    let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
    let sub = if is_global {
        &c.global_path_sub
    } else {
        &c.local_path_sub
    };
    // Keep a probed snapshot intact during the follow-up copy call so newly arriving
    // paths cannot change point_count between probe and copy.
    let has_pending = if is_global {
        st.pending_global_path.is_some()
    } else {
        st.pending_local_path.is_some()
    };
    if !has_pending || points.is_null() {
        if let Some((p, _, drained)) = sub.take_latest()? {
            st.seq += drained as u64;
            let seq = st.seq;
            if is_global {
                st.pending_global_path = Some((seq, p));
            } else {
                st.pending_local_path = Some((seq, p));
            }
        }
    }
    let slot = if is_global {
        &mut st.pending_global_path
    } else {
        &mut st.pending_local_path
    };
    let Some((seq, ref path)) = *slot else {
        return Ok(0);
    };
    let dst = &mut *header;
    dst.timestamp_s = stamp_to_s(&path.header.stamp);
    write_fixed(&mut dst.frame_id, &path.header.frame_id);
    dst.receive_sequence = seq;
    dst.point_count = path.poses.len() as u64;

    if path.poses.is_empty() {
        *slot = None;
        return Ok(1);
    }
    if points.is_null() || (point_capacity as usize) < path.poses.len() {
        return Ok(2);
    }
    let out = slice::from_raw_parts_mut(points, path.poses.len());
    for (dp, sp) in out.iter_mut().zip(path.poses.iter()) {
        *dp = CPathPoint {
            x: sp.pose.position.x,
            y: sp.pose.position.y,
            z: sp.pose.position.z,
        };
    }
    *slot = None;
    Ok(1)
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_global_path(
    handle: *mut c_void,
    header: *mut CPathHeader,
    points: *mut CPathPoint,
    point_capacity: u64,
) -> c_int {
    with_handle(handle, |c| {
        take_path_impl(c, true, header, points, point_capacity)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_local_path(
    handle: *mut c_void,
    header: *mut CPathHeader,
    points: *mut CPathPoint,
    point_capacity: u64,
) -> c_int {
    with_handle(handle, |c| {
        take_path_impl(c, false, header, points, point_capacity)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_traversability_grid(
    handle: *mut c_void,
    header: *mut CTraversabilityGridHeader,
    cells: *mut u8,
    cell_capacity: u64,
) -> c_int {
    with_handle(handle, |c| {
        if header.is_null() {
            return Err("header pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if st.pending_trav.is_none() || cells.is_null() {
            if let Some((g, _, drained)) = c.trav_sub.take_latest()? {
                if g.data.len() <= TRAVERSABILITY_MAX_CELLS {
                    st.seq += drained as u64;
                    st.pending_trav = Some((st.seq, g));
                }
            }
        }
        let Some((seq, ref g)) = st.pending_trav else {
            return Ok(0);
        };
        let count = g.data.len();
        let dst = &mut *header;
        dst.timestamp_s = stamp_to_s(&g.header.stamp);
        write_fixed(&mut dst.frame_id, &g.header.frame_id);
        dst.receive_sequence = seq;
        dst.reset_epoch = 0;
        dst.width = g.info.width;
        dst.height = g.info.height;
        dst.resolution = g.info.resolution;
        dst.origin_x = g.info.origin.position.x;
        dst.origin_y = g.info.origin.position.y;
        dst.origin_z = g.info.origin.position.z;
        dst.yaw = yaw_from_quat(&g.info.origin.orientation);
        dst.cell_count = count as u64;

        if cells.is_null() || (cell_capacity as usize) < count {
            return Ok(2);
        }
        if count > 0 {
            ptr::copy_nonoverlapping(g.data.as_ptr().cast::<u8>(), cells, count);
        }
        st.pending_trav = None;
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_joint_state(
    handle: *mut c_void,
    state: *mut CJointState,
) -> c_int {
    with_handle(handle, |c| {
        if state.is_null() {
            return Err("state pointer is null".to_owned());
        }
        let Some((js, _, _)) = c.joint_sub.take_latest()? else {
            return Ok(0);
        };
        let n = js
            .names
            .len()
            .min(js.position.len())
            .min(JOINT_STATE_MAX_JOINTS);
        if n == 0 {
            return Ok(0);
        }
        let dst = &mut *state;
        dst.timestamp_s = stamp_to_s(&js.header.stamp);
        write_fixed(&mut dst.robot_model, &js.robot_model);
        dst.joint_count = n as u32;
        for i in 0..n {
            write_fixed(&mut dst.names[i], &js.names[i]);
            dst.position[i] = js.position[i];
            dst.velocity[i] = js.velocity.get(i).copied().unwrap_or(0.0);
            dst.effort[i] = js.effort.get(i).copied().unwrap_or(0.0);
        }
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_map_scene(
    handle: *mut c_void,
    header: *mut CMapSceneHeader,
    buffers: *const CMapSceneBuffers,
) -> c_int {
    with_handle(handle, |c| {
        if header.is_null() {
            return Err("header pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if st.pending_scene.is_none() || buffers.is_null() {
            if let Some((sc, _, drained)) = c.map_scene_sub.take_latest()? {
                let drained_u64 = drained as u64;
                st.scene_health.received_samples += drained_u64;
                st.scene_health.valid_samples += drained_u64;
                let prior_pending = u64::from(st.pending_scene.is_some());
                st.scene_health.replaced_samples += prior_pending + drained_u64.saturating_sub(1);
                st.seq += drained_u64;
                st.scene_health.last_receive_sequence = st.seq;
                st.scene_health.last_generation = sc.generation;
                st.scene_health.last_sample_timestamp_s = stamp_to_s(&sc.header.stamp);
                st.scene_health.pending = 1;
                st.pending_scene = Some((st.seq, sc));
            }
        }
        let Some((seq, ref sc)) = st.pending_scene else {
            return Ok(0);
        };

        let live_layout = cloud_xyzi_layout(&sc.live_cloud.cloud);
        let voxel_layout = cloud_xyzi_layout(&sc.voxel_cloud.cloud);
        let accum_layout = cloud_xyzi_layout(&sc.accumulated_cloud.cloud);
        let live_count = live_layout.as_ref().map_or(0, |l| l.count);
        let voxel_count = voxel_layout.as_ref().map_or(0, |l| l.count);
        let accum_count = accum_layout.as_ref().map_or(0, |l| l.count);

        let dst = &mut *header;
        dst.timestamp_s = stamp_to_s(&sc.header.stamp);
        write_fixed(&mut dst.frame_id, &sc.header.frame_id);
        write_fixed(&mut dst.producer_boot_id, &sc.producer_boot_id);
        dst.receive_sequence = seq;
        dst.reset_epoch = sc.reset_epoch;
        dst.observation_sequence = sc.observation_sequence;
        dst.generation = sc.generation;
        dst.live = i32::from(sc.live);
        dst.sensor_x = sc.map_sensor.position.x;
        dst.sensor_y = sc.map_sensor.position.y;
        dst.sensor_z = sc.map_sensor.position.z;
        dst.sensor_qx = sc.map_sensor.orientation.x;
        dst.sensor_qy = sc.map_sensor.orientation.y;
        dst.sensor_qz = sc.map_sensor.orientation.z;
        dst.sensor_qw = sc.map_sensor.orientation.w;
        dst.live_point_count = live_count as u64;
        dst.voxel_point_count = voxel_count as u64;
        dst.accumulated_point_count = accum_count as u64;
        dst.occupancy = grid_header_from_msg(&sc.occupancy);
        dst.elevation = grid_header_from_msg(&sc.elevation);
        dst.esdf = grid_header_from_msg(&sc.esdf);
        dst.surface_projection = grid_header_from_msg(&sc.surface_projection);
        dst.ground_height = grid_header_from_msg(&sc.ground_height);
        dst.ground_roughness = grid_header_from_msg(&sc.ground_roughness);
        dst.ground_support = grid_header_from_msg(&sc.ground_support);
        dst.payload_bytes = ((live_count + voxel_count + accum_count) * 16
            + (dst.occupancy.cell_count
                + dst.elevation.cell_count
                + dst.esdf.cell_count
                + dst.surface_projection.cell_count
                + dst.ground_height.cell_count
                + dst.ground_roughness.cell_count
                + dst.ground_support.cell_count) as usize
                * 4) as u64;

        let needs_buffers = dst.payload_bytes > 0;
        if !needs_buffers {
            st.pending_scene = None;
            st.scene_health.pending = 0;
            return Ok(1);
        }
        if buffers.is_null() {
            return Ok(2);
        }
        let b = &*buffers;
        let fits = (live_count == 0
            || (!b.live_points.is_null() && b.live_point_capacity as usize >= live_count))
            && (voxel_count == 0
                || (!b.voxel_points.is_null()
                    && b.voxel_point_capacity as usize >= voxel_count))
            && (accum_count == 0
                || (!b.accumulated_points.is_null()
                    && b.accumulated_point_capacity as usize >= accum_count))
            && (dst.occupancy.cell_count == 0
                || (!b.occupancy_cells.is_null()
                    && b.occupancy_cell_capacity >= dst.occupancy.cell_count))
            && (dst.elevation.cell_count == 0
                || (!b.elevation_cells.is_null()
                    && b.elevation_cell_capacity >= dst.elevation.cell_count))
            && (dst.esdf.cell_count == 0
                || (!b.esdf_cells.is_null() && b.esdf_cell_capacity >= dst.esdf.cell_count))
            && (dst.surface_projection.cell_count == 0
                || (!b.surface_projection_cells.is_null()
                    && b.surface_projection_cell_capacity >= dst.surface_projection.cell_count))
            && (dst.ground_height.cell_count == 0
                || (!b.ground_height_cells.is_null()
                    && b.ground_height_cell_capacity >= dst.ground_height.cell_count))
            && (dst.ground_roughness.cell_count == 0
                || (!b.ground_roughness_cells.is_null()
                    && b.ground_roughness_cell_capacity >= dst.ground_roughness.cell_count))
            && (dst.ground_support.cell_count == 0
                || (!b.ground_support_cells.is_null()
                    && b.ground_support_cell_capacity >= dst.ground_support.cell_count));
        if !fits {
            st.scene_health.consumer_buffer_retries += 1;
            return Ok(2);
        }

        if let Some(ref layout) = live_layout {
            write_cloud_xyzi(&sc.live_cloud.cloud, layout, b.live_points);
        }
        if let Some(ref layout) = voxel_layout {
            write_cloud_xyzi(&sc.voxel_cloud.cloud, layout, b.voxel_points);
        }
        if let Some(ref layout) = accum_layout {
            write_cloud_xyzi(&sc.accumulated_cloud.cloud, layout, b.accumulated_points);
        }
        let copy_grid = |src: &[f32], dst_ptr: *mut f32, cnt: u64| {
            let n = (cnt as usize).min(src.len());
            if n > 0 && !dst_ptr.is_null() {
                ptr::copy_nonoverlapping(src.as_ptr(), dst_ptr, n);
            }
        };
        copy_grid(&sc.occupancy.data, b.occupancy_cells, dst.occupancy.cell_count);
        copy_grid(&sc.elevation.data, b.elevation_cells, dst.elevation.cell_count);
        copy_grid(&sc.esdf.data, b.esdf_cells, dst.esdf.cell_count);
        copy_grid(
            &sc.surface_projection.data,
            b.surface_projection_cells,
            dst.surface_projection.cell_count,
        );
        copy_grid(
            &sc.ground_height.data,
            b.ground_height_cells,
            dst.ground_height.cell_count,
        );
        copy_grid(
            &sc.ground_roughness.data,
            b.ground_roughness_cells,
            dst.ground_roughness.cell_count,
        );
        copy_grid(
            &sc.ground_support.data,
            b.ground_support_cells,
            dst.ground_support.cell_count,
        );

        st.pending_scene = None;
        st.scene_health.pending = 0;
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_read_map_scene_health(
    handle: *mut c_void,
    health: *mut CMapSceneHealth,
) -> c_int {
    with_handle(handle, |c| {
        if health.is_null() {
            return Err("health pointer is null".to_owned());
        }
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((ms, _, drained)) = c.map_state_sub.take_latest()? {
            let drained_u64 = drained as u64;
            st.scene_health.state_received_samples += drained_u64;
            st.scene_health.state_valid_samples += drained_u64;
            st.scene_health.state_timestamp_s = stamp_to_s(&ms.header.stamp);
            write_fixed(&mut st.scene_health.state_producer_boot_id, &ms.producer_boot_id);
            st.scene_health.state_received = 1;
            st.scene_health.state_running = i32::from(ms.running);
            st.scene_health.state_live = i32::from(ms.live);
            st.scene_health.state_required_publications_ready =
                i32::from(ms.required_publications_ready);
            st.scene_health.state_current_generation_published =
                i32::from(ms.current_generation_published);
            st.scene_health.state_capacity_limited = i32::from(ms.capacity_limited);
            st.scene_health.state_reset_epoch = ms.reset_epoch;
            st.scene_health.state_observation_sequence = ms.observation_sequence;
            st.scene_health.state_generation = ms.generation;
            st.scene_health.state_scene_published_generation = ms.scene_published_generation;
            let err_str = if !ms.engine_error.is_empty() {
                &ms.engine_error
            } else if !ms.input_error.is_empty() {
                &ms.input_error
            } else {
                &ms.output_error
            };
            write_fixed(&mut st.scene_health.state_error, err_str);
        }
        *health = st.scene_health;
        Ok(0)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{mpsc, Arc};
    use std::thread;

    #[test]
    fn rpc_demux_concurrent_no_steal() {
        let demux = Arc::new(RpcDemux::<(String, u32)>::default());
        let (tx, rx) = mpsc::channel::<(String, u32)>();
        let _keep_tx = tx.clone();
        let rx = Arc::new(Mutex::new(rx));

        // Deliver replies in reverse order after a brief delay so the first thread
        // to claim reader receives replies belonging to other concurrent callers.
        let producer = thread::spawn(move || {
            thread::sleep(Duration::from_millis(30));
            for i in (0..4u32).rev() {
                tx.send((format!("req-{i}"), i * 10)).unwrap();
            }
        });

        let mut handles = Vec::new();
        for i in 0..4u32 {
            let d = Arc::clone(&demux);
            let r = Arc::clone(&rx);
            handles.push(thread::spawn(move || {
                let req_id = format!("req-{i}");
                let res = d
                    .exchange(
                        &req_id,
                        Duration::from_secs(2),
                        Duration::from_millis(100),
                        Duration::from_millis(20),
                        || Ok(()),
                        |w| {
                            let guard = r.lock().unwrap();
                            match guard.recv_timeout(w) {
                                Ok(v) => Ok(Some(v)),
                                Err(mpsc::RecvTimeoutError::Timeout) => Ok(None),
                                Err(e) => Err(e.to_string()),
                            }
                        },
                        || {
                            let guard = r.lock().unwrap();
                            match guard.try_recv() {
                                Ok(v) => Ok(Some(v)),
                                Err(mpsc::TryRecvError::Empty) => Ok(None),
                                Err(e) => Err(e.to_string()),
                            }
                        },
                        |item| item.0.as_str(),
                        format!("timeout {req_id}"),
                    )
                    .expect("expected matching demuxed reply");
                assert_eq!(res.0, req_id);
                assert_eq!(res.1, i * 10);
            }));
        }

        producer.join().unwrap();
        for h in handles {
            h.join().unwrap();
        }
    }
}
