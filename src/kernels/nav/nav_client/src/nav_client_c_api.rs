//! Pure-Rust drop-in C ABI v15 for `liblingtu_nav_client.so` (`.dll`/`.dylib`),
//! replacing C++ `src/nav/cpp/client/client.cpp` + `client_c.cpp` (5,358 lines)
//! directly over `lingtu_zenoh_bus`.

#![allow(clippy::too_many_arguments, clippy::missing_safety_doc)]

use std::cell::RefCell;
use std::collections::{HashMap, VecDeque};
use std::ffi::{c_char, c_int, c_void, CStr, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr;
use std::slice;
use std::sync::{Condvar, Mutex};
use std::time::{Duration, Instant};

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher, TypedSubscriber};

use crate::client::{make_request_id, now_header, now_unix_ns, read_host_boot_id};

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


mod commands;
mod demux;
mod explore_inspect;
mod readers;
mod types;

pub use commands::*;
pub use explore_inspect::*;
pub use readers::*;

use demux::*;
pub use types::*;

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

