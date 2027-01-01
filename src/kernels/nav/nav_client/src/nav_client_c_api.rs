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

use crate::client::{
    make_request_id, now_boottime_ns, now_header, now_unix_ns, quat_from_yaw, read_host_boot_id,
    yaw_from_quat,
};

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

pub(crate) fn write_fixed<const N: usize>(dst: &mut [u8; N], src: &str) {
    dst.fill(0);
    let bytes = src.as_bytes();
    let len = bytes.len().min(N.saturating_sub(1));
    dst[..len].copy_from_slice(&bytes[..len]);
}

unsafe fn opt_cstr(ptr: *const c_char) -> String {
    if ptr.is_null() { String::new() } else { CStr::from_ptr(ptr).to_string_lossy().into_owned() }
}

pub(crate) fn stamp_to_s(stamp: &msg::Time) -> f64 {
    stamp.sec as f64 + (stamp.nanosec as f64) * 1e-9
}

macro_rules! c_fill_fields {
    ($dst:expr, $src:expr; $($tt:tt)*) => { c_fill_fields!(@item $dst, $src; $($tt)*); };
    (@item $dst:expr, $src:expr;) => {};
    (@item $dst:expr, $src:expr; header, $($rest:tt)*) => {
        $dst.timestamp_s = stamp_to_s(&$src.header.stamp);
        write_fixed(&mut $dst.frame_id, &$src.header.frame_id);
        c_fill_fields!(@item $dst, $src; $($rest)*);
    };
    (@item $dst:expr, $src:expr; str: [$($f:ident),* $(,)?], $($rest:tt)*) => {
        $(write_fixed(&mut $dst.$f, &$src.$f);)*
        c_fill_fields!(@item $dst, $src; $($rest)*);
    };
    (@item $dst:expr, $src:expr; copy: [$($f:ident),* $(,)?], $($rest:tt)*) => {
        $($dst.$f = $src.$f;)*
        c_fill_fields!(@item $dst, $src; $($rest)*);
    };
    (@item $dst:expr, $src:expr; bool_i32: [$($f:ident),* $(,)?], $($rest:tt)*) => {
        $($dst.$f = i32::from($src.$f);)*
        c_fill_fields!(@item $dst, $src; $($rest)*);
    };
    (@item $dst:expr, $src:expr; bool_u8: [$($f:ident),* $(,)?], $($rest:tt)*) => {
        $($dst.$f = u8::from($src.$f);)*
        c_fill_fields!(@item $dst, $src; $($rest)*);
    };
    (@item $dst:expr, $src:expr; map($f_fn:expr): [$($f:ident),* $(,)?], $($rest:tt)*) => {
        $($dst.$f = $f_fn(&$src.$f);)*
        c_fill_fields!(@item $dst, $src; $($rest)*);
    };
    (@item $dst:expr, $src:expr; str $f:ident = $e:expr, $($rest:tt)*) => {
        write_fixed(&mut $dst.$f, $e);
        c_fill_fields!(@item $dst, $src; $($rest)*);
    };
    (@item $dst:expr, $src:expr; $f:ident = $e:expr, $($rest:tt)*) => {
        $dst.$f = $e;
        c_fill_fields!(@item $dst, $src; $($rest)*);
    };
}

macro_rules! set_cstrs {
    ($r:expr; $($f:ident $(= $src:ident)?),* $(,)?) => { $(set_cstrs!(@one $r, $f $(= $src)?);)* };
    (@one $r:expr, $f:ident) => { $r.$f = opt_cstr($f); };
    (@one $r:expr, $f:ident = $src:ident) => { $r.$f = opt_cstr($src); };
}

mod demux;
mod types;

use demux::*;
pub use types::*;

// ============================================================================
// Process-local Zenoh Client Session
// ============================================================================

struct NavClientHandle {
    _session: BusSession,
    boot_id: String,
    host_boot_id: String,
    nav_rpc: RpcChannel<msg::NavigationCommandRequest, msg::NavigationCommandAck>,
    plan_rpc: RpcChannel<msg::PlanRequest, msg::PlanResult>,
    sem_rpc: RpcChannel<msg::SemanticViewRequest, msg::SemanticViewResult>,
    slam_rpc: RpcChannel<msg::RelocalizationRequest, msg::RelocalizationResponse>,
    exp_rpc: RpcChannel<msg::ExplorationCommandRequest, msg::ExplorationCommandAck>,
    insp_rpc: RpcChannel<msg::InspectionTaskRequest, msg::InspectionTaskAck>,
    op_rpc: RpcChannel<msg::OperatorMotionControl, msg::OperatorMotionAck>,
    nav_state_sub: TypedSubscriber<msg::NavigationState>,
    goal_status_sub: TypedSubscriber<msg::NavigationGoalStatus>,
    ext_cmd_pub: TypedPublisher<msg::ExternalCommand>,
    ext_state_sub: TypedSubscriber<msg::ExternalControlState>,
    exp_event_sub: TypedSubscriber<msg::ExplorationRunEvent>,
    insp_event_sub: TypedSubscriber<msg::InspectionTaskEvent>,
    op_sample_pub: TypedPublisher<msg::OperatorMotionSample>,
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
        macro_rules! pub_ { ($t:expr) => { session.declare_typed_publisher($t.wire_key, $t.qos)? }; }
        macro_rules! sub { ($t:expr) => { session.declare_typed_subscriber($t.wire_key, $t.qos)? }; }
        macro_rules! rpc {
            ($req:expr, $ack:expr, $retry:expr, $slice:expr, $min_to:expr, $label:expr) => {
                RpcChannel::open(&session, $req, $ack, $retry, $slice, $min_to, $label)?
            };
        }
        Ok(Self {
            nav_rpc: rpc!(topics::NAV_COMMAND_REQUEST, topics::NAV_COMMAND_ACK, 120, 20, 1, "navigation command"),
            plan_rpc: rpc!(topics::PLAN_REQUEST, topics::PLAN_RESULT, 150, 20, 1, "plan preview"),
            sem_rpc: rpc!(topics::SEMANTIC_VIEW_REQUEST, topics::SEMANTIC_VIEW_RESULT, 150, 20, 1, "semantic view query"),
            slam_rpc: rpc!(topics::SLAM_RELOCALIZATION_REQUEST, topics::SLAM_RELOCALIZATION_RESPONSE, 200, 25, 100, "slam command"),
            exp_rpc: rpc!(topics::EXPLORATION_COMMAND, topics::EXPLORATION_ACK, 120, 20, 1, "exploration command"),
            insp_rpc: rpc!(topics::INSPECTION_TASK_REQUEST, topics::INSPECTION_TASK_ACK, 120, 20, 1, "inspection command"),
            op_rpc: rpc!(topics::OPERATOR_MOTION_CONTROL, topics::OPERATOR_MOTION_ACK, 100, 15, 1, "operator motion control"),
            nav_state_sub: sub!(topics::NAV_STATE),
            goal_status_sub: sub!(topics::NAV_GOAL_STATUS),
            ext_cmd_pub: pub_!(topics::EXTERNAL_COMMAND),
            ext_state_sub: sub!(topics::EXTERNAL_CONTROL_STATE),
            exp_event_sub: sub!(topics::EXPLORATION_RUN_EVENT),
            insp_event_sub: sub!(topics::INSPECTION_TASK_EVENT),
            op_sample_pub: pub_!(topics::OPERATOR_MOTION_SAMPLE),
            op_status_sub: sub!(topics::OPERATOR_MOTION_STATUS),
            global_path_sub: sub!(topics::GLOBAL_PATH),
            local_path_sub: sub!(topics::LOCAL_PATH),
            trav_sub: sub!(topics::TRAVERSABILITY),
            joint_sub: sub!(topics::ROBOT_JOINT_STATES),
            map_scene_sub: sub!(topics::MAPS_SCENE),
            map_state_sub: sub!(topics::MAPS_STATE),
            _session: session,
            boot_id,
            host_boot_id,
            state: Mutex::new(CachedState::default()),
        })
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
pub extern "C" fn lingtu_nav_client_abi_version() -> u32 { LINGTU_NAV_CLIENT_ABI_VERSION }

#[no_mangle]
pub extern "C" fn lingtu_nav_client_create(domain_id: c_int) -> *mut c_void {
    catch_unwind(AssertUnwindSafe(|| match NavClientHandle::open(domain_id) {
        Ok(h) => { set_last_error(""); Box::into_raw(Box::new(h)) as *mut c_void }
        Err(e) => { set_last_error(&e); ptr::null_mut() }
    }))
    .unwrap_or(ptr::null_mut())
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_destroy(handle: *mut c_void) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| drop(Box::from_raw(handle as *mut NavClientHandle))));
    }
}

#[no_mangle]
pub extern "C" fn lingtu_nav_client_last_error(_handle: *mut c_void) -> *const c_char {
    TLS_LAST_ERROR.with(|slot| slot.borrow().as_ptr())
}

// ============================================================================
// Declarative RPC Command Export Macro
// ============================================================================

macro_rules! c_rpc_export {
    (@receipt $rpc:ident, $req_ty:ty, $receipt_ty:ty, $fill:ident;
     $($fn_name:ident($($arg:ident: $ty:ty),* $(,)?) |$r:ident| $body:block);* $(;)?) => {
        $(
            #[no_mangle]
            pub unsafe extern "C" fn $fn_name(
                handle: *mut c_void, $($arg: $ty,)* timeout_ms: c_int, receipt: *mut $receipt_ty,
            ) -> c_int {
                with_out_ptr(handle, receipt, "receipt", |c, dst| {
                    let mut $r = <$req_ty>::default();
                    $body
                    let ack = c.$rpc.send($r, &c.boot_id, timeout_ms)?;
                    $fill(dst, &ack);
                    Ok(0)
                })
            }
        )*
    };
    (@receipt_variants $rpc:ident, $req_ty:ty, $receipt_ty:ty, $fill:ident, $($enum_mod:ident)::+,
     ($($arg:ident: $ty:ty),* $(,)?) |$r:ident, $kind:ident| $body:block => {}) => {};
    (@receipt_variants $rpc:ident, $req_ty:ty, $receipt_ty:ty, $fill:ident, $($enum_mod:ident)::+,
     ($($arg:ident: $ty:ty),* $(,)?) |$r:ident, $kind:ident| $body:block => {
         $fn_name:ident => $variant:ident $(, $($rest:tt)*)?
     }) => {
        c_rpc_export!(@receipt $rpc, $req_ty, $receipt_ty, $fill;
            $fn_name($($arg: $ty),*) |$r| { let $kind = $($enum_mod)::+::$variant; $body });
        c_rpc_export!(@receipt_variants $rpc, $req_ty, $receipt_ty, $fill, $($enum_mod)::+,
            ($($arg: $ty),*) |$r, $kind| $body => { $($($rest)*)? });
    };
    (@ack $rpc:ident, $req_ty:ty, $fallback:expr;
     $($fn_name:ident($($arg:ident: $ty:ty),* $(,)?) |$r:ident| $body:block);* $(;)?) => {
        $(
            #[no_mangle]
            pub unsafe extern "C" fn $fn_name(
                handle: *mut c_void, $($arg: $ty,)* timeout_ms: c_int,
            ) -> c_int {
                with_handle(handle, |c| {
                    let mut $r = <$req_ty>::default();
                    $body
                    let ack = c.$rpc.send($r, &c.boot_id, timeout_ms)?;
                    if ack.accepted {
                        Ok(0)
                    } else {
                        Err(if ack.reason.is_empty() { $fallback.to_owned() } else { ack.reason })
                    }
                })
            }
        )*
    };
    (@ack_variants $rpc:ident, $req_ty:ty, $fallback:expr, $($enum_mod:ident)::+,
     ($($arg:ident: $ty:ty),* $(,)?) |$r:ident, $kind:ident| $body:block => {}) => {};
    (@ack_variants $rpc:ident, $req_ty:ty, $fallback:expr, $($enum_mod:ident)::+,
     ($($arg:ident: $ty:ty),* $(,)?) |$r:ident, $kind:ident| $body:block => {
         $fn_name:ident => $variant:ident $(, $($rest:tt)*)?
     }) => {
        c_rpc_export!(@ack $rpc, $req_ty, $fallback;
            $fn_name($($arg: $ty),*) |$r| { let $kind = $($enum_mod)::+::$variant; $body });
        c_rpc_export!(@ack_variants $rpc, $req_ty, $fallback, $($enum_mod)::+,
            ($($arg: $ty),*) |$r, $kind| $body => { $($($rest)*)? });
    };
}

// ============================================================================
// Navigation, Exploration, Inspection & Operator Motion Command Exports
// ============================================================================

c_rpc_export! {
    @receipt nav_rpc, msg::NavigationCommandRequest, CNavigationCommandReceipt, fill_nav_receipt;
    lingtu_nav_client_start_task(
        task_id: *const c_char, request_id: *const c_char, x: f64, y: f64, z: f64, yaw: f64,
        map_id: *const c_char, map_content_epoch: i64, max_speed_mps: f64,
        acceptance_radius_m: f64, continue_motion: c_int,
    ) |r| {
        r.kind = enums::NavigationCommandKind::GOAL;
        set_cstrs!(r; task_id, request_id, map_id);
        r.goal = msg::Pose {
            position: msg::Point { x, y, z },
            orientation: if yaw.is_finite() { quat_from_yaw(yaw) } else { msg::Quaternion::default() },
        };
        r.map_content_epoch = map_content_epoch;
        r.max_speed_mps = max_speed_mps;
        r.acceptance_radius_m = acceptance_radius_m;
        r.continue_motion = continue_motion != 0;
    };
    lingtu_nav_client_select_planner(name: *const c_char, request_id: *const c_char) |r| {
        r.kind = enums::NavigationCommandKind::SELECT_PLANNER;
        set_cstrs!(r; local_planner = name, request_id);
    };
    lingtu_nav_client_configure_mode(
        control_mode: i32, teleop_local_planner: i32, map_path: *const c_char,
        map_id: *const c_char, map_content_epoch: i64, map_frame: *const c_char,
        mode_name: *const c_char, request_id: *const c_char, reason: *const c_char,
    ) |r| {
        r.kind = enums::NavigationCommandKind::CONFIGURE_MODE;
        r.control_mode = control_mode;
        r.teleop_local_planner = teleop_local_planner != 0;
        r.map_content_epoch = map_content_epoch;
        set_cstrs!(r; map_path, map_id, map_frame, profile_name = mode_name, request_id, reason);
    };
    lingtu_nav_client_prewarm_map(
        map_path: *const c_char, map_id: *const c_char, map_content_epoch: i64,
        map_frame: *const c_char, request_id: *const c_char, reason: *const c_char,
    ) |r| {
        r.kind = enums::NavigationCommandKind::PREWARM_MAP;
        r.map_content_epoch = map_content_epoch;
        set_cstrs!(r; map_path, map_id, map_frame, request_id, reason);
    };
    lingtu_nav_client_set_task_speed_limit(
        task_id: *const c_char, request_id: *const c_char, max_speed_mps: f64,
    ) |r| {
        r.kind = enums::NavigationCommandKind::TASK_SPEED_LIMIT;
        set_cstrs!(r; task_id, request_id);
        r.max_speed_mps = max_speed_mps;
    };
    lingtu_nav_client_switch_profile(
        request_id: *const c_char, name: *const c_char, reason: *const c_char,
    ) |r| {
        r.kind = enums::NavigationCommandKind::SWITCH_PROFILE;
        set_cstrs!(r; request_id, profile_name = name, reason);
    };
    lingtu_nav_client_external_control(
        kind: i32, session_id: *const c_char, request_id: *const c_char, reason: *const c_char,
    ) |r| {
        r.kind = kind;
        set_cstrs!(r; external_session_id = session_id, request_id, reason);
    };
}

c_rpc_export!(
    @receipt_variants nav_rpc, msg::NavigationCommandRequest, CNavigationCommandReceipt, fill_nav_receipt,
    enums::NavigationCommandKind,
    (task_id: *const c_char, request_id: *const c_char, reason: *const c_char) |r, kind| {
        r.kind = kind; set_cstrs!(r; task_id, request_id, reason);
    } => {
        lingtu_nav_client_cancel_task => TASK_CANCEL,
        lingtu_nav_client_pause_task => PAUSE_TASK,
        lingtu_nav_client_resume_task => RESUME_TASK,
    }
);

c_rpc_export!(
    @ack_variants nav_rpc, msg::NavigationCommandRequest, "command rejected",
    enums::NavigationCommandKind,
    (request_id: *const c_char, reason: *const c_char) |r, kind| {
        r.kind = kind; set_cstrs!(r; request_id, reason);
    } => {
        lingtu_nav_client_stop => STOP,
        lingtu_nav_client_estop => ESTOP,
        lingtu_nav_client_clear_estop => CLEAR_ESTOP,
        lingtu_nav_client_resume_autonomy => RESUME_AUTONOMY,
    }
);

c_rpc_export!(
    @receipt_variants nav_rpc, msg::NavigationCommandRequest, CNavigationCommandReceipt, fill_nav_receipt,
    enums::NavigationCommandKind,
    (request_id: *const c_char, reason: *const c_char) |r, kind| {
        r.kind = kind; set_cstrs!(r; request_id, reason);
    } => {
        lingtu_nav_client_resume_autonomy_with_receipt => RESUME_AUTONOMY,
        lingtu_nav_client_stand => STAND,
        lingtu_nav_client_sit => SIT,
        lingtu_nav_client_enable_motors => ENABLE_MOTORS,
        lingtu_nav_client_disable_motors => DISABLE_MOTORS,
    }
);

c_rpc_export!(
    @receipt_variants exp_rpc, msg::ExplorationCommandRequest, CExplorationCommandReceipt, fill_explore_receipt,
    enums::ExplorationCommandKind,
    (request_id: *const c_char, exploration_run_id: *const c_char, product_session_id: *const c_char, reason: *const c_char)
    |r, kind| {
        r.kind = kind; set_cstrs!(r; request_id, exploration_run_id, product_session_id, reason);
    } => {
        lingtu_nav_client_start_exploration => START,
        lingtu_nav_client_pause_exploration => PAUSE,
        lingtu_nav_client_resume_exploration => RESUME,
        lingtu_nav_client_stop_exploration => STOP,
        lingtu_nav_client_clear_directed_exploration_target => CLEAR_DIRECTED_TARGET,
    }
);

c_rpc_export! {
    @receipt exp_rpc, msg::ExplorationCommandRequest, CExplorationCommandReceipt, fill_explore_receipt;
    lingtu_nav_client_set_directed_exploration_target(
        request_id: *const c_char, exploration_run_id: *const c_char, x: f64, y: f64, ttl_s: f64,
        product_session_id: *const c_char, reason: *const c_char,
    ) |r| {
        r.kind = enums::ExplorationCommandKind::SET_DIRECTED_TARGET;
        set_cstrs!(r; request_id, exploration_run_id, product_session_id, reason);
        r.has_directed_target = true; r.directed_target_x = x; r.directed_target_y = y; r.directed_target_ttl_s = ttl_s;
    };
    lingtu_nav_client_configure_exploration_route(
        request_id: *const c_char, route: *const c_char, product_session_id: *const c_char,
        map_id: *const c_char, map_content_epoch: i64, map_frame: *const c_char,
        occupancy_path: *const c_char, reason: *const c_char,
    ) |r| {
        r.kind = enums::ExplorationCommandKind::CONFIGURE_ROUTE;
        r.map_content_epoch = map_content_epoch;
        set_cstrs!(r; request_id, route, product_session_id, map_id, map_frame, occupancy_path, reason);
    };
}

c_rpc_export! {
    @ack insp_rpc, msg::InspectionTaskRequest, "";
    lingtu_nav_client_start_inspection_task(
        task_id: *const c_char, request_id: *const c_char, route_id: *const c_char, route_revision: u64,
    ) |r| {
        r.kind = enums::InspectionCommandKind::START;
        set_cstrs!(r; task_id, request_id, route_id);
        r.route_revision = route_revision;
    };
}

c_rpc_export!(
    @ack_variants insp_rpc, msg::InspectionTaskRequest, "",
    enums::InspectionCommandKind,
    (task_id: *const c_char, request_id: *const c_char, reason: *const c_char) |r, kind| {
        r.kind = kind; set_cstrs!(r; task_id, request_id, reason);
    } => {
        lingtu_nav_client_pause_inspection_task => PAUSE,
        lingtu_nav_client_resume_inspection_task => RESUME,
        lingtu_nav_client_cancel_inspection_task => CANCEL,
    }
);

c_rpc_export! {
    @receipt op_rpc, msg::OperatorMotionControl, COperatorMotionReceipt, fill_op_receipt;
    lingtu_nav_client_operator_motion_claim(
        request_id: *const c_char, source_id: *const c_char, source_epoch: u64,
        sequence: u64, lease_ttl_ms: c_uint,
    ) |r| {
        r.action = enums::OperatorMotionAction::CLAIM;
        set_cstrs!(r; request_id, source_id);
        r.source_epoch = source_epoch; r.source_sequence = sequence;
        r.lease_ttl_ms = lease_ttl_ms; r.reason = "claim".to_owned();
    };
}

c_rpc_export!(
    @receipt_variants op_rpc, msg::OperatorMotionControl, COperatorMotionReceipt, fill_op_receipt,
    enums::OperatorMotionAction,
    (request_id: *const c_char, source_id: *const c_char, source_epoch: u64, sequence: u64, reason: *const c_char)
    |r, action| {
        r.action = action; set_cstrs!(r; request_id, source_id, reason);
        r.source_epoch = source_epoch; r.source_sequence = sequence;
    } => {
        lingtu_nav_client_operator_motion_hold => HOLD,
        lingtu_nav_client_operator_motion_release => RELEASE,
    }
);

// ============================================================================
// Query & Streaming Publisher Exports
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_preview_plan(
    handle: *mut c_void, request_id: *const c_char, x: f64, y: f64, z: f64,
    acceptance_radius_m: f64, timeout_ms: c_int, result: *mut CPlanResult,
    points: *mut CPathPoint, point_capacity: u64,
) -> c_int {
    with_out_ptr(handle, result, "result", |c, dst| {
        let req_id = opt_cstr(request_id);
        if req_id.is_empty() {
            return Err("request_id is required".to_owned());
        }
        let cached = c.state.lock().unwrap_or_else(|e| e.into_inner()).pending_plans.remove(&req_id);
        let pr = match cached {
            Some(found) => found,
            None => {
                let req = msg::PlanRequest {
                    header: now_header("map"),
                    request_id: req_id.clone(),
                    goal: msg::Point { x, y, z },
                    acceptance_radius_m,
                };
                c.plan_rpc.call(&req, &req_id, timeout_ms)?
            }
        };
        c_fill_fields!(dst, pr;
            header, str: [request_id, reason, planner], copy: [elapsed_ms], bool_i32: [feasible, start_valid],
            start = CPathPoint { x: pr.start.x, y: pr.start.y, z: pr.start.z },
            goal = CPathPoint { x: pr.goal.x, y: pr.goal.y, z: pr.goal.z },
            point_count = pr.path.len() as u64,
        );
        if pr.path.is_empty() {
            return Ok(1);
        }
        if points.is_null() || (point_capacity as usize) < pr.path.len() {
            c.state.lock().unwrap_or_else(|e| e.into_inner()).pending_plans.insert(req_id, pr);
            return Ok(2);
        }
        for (dp, sp) in slice::from_raw_parts_mut(points, pr.path.len()).iter_mut().zip(&pr.path) {
            *dp = CPathPoint { x: sp.x, y: sp.y, z: sp.z };
        }
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_query_semantic_views(
    handle: *mut c_void, boot_id: *const c_char, map_id: *const c_char, map_content_epoch: i64,
    frame_id: *const c_char, frame_epoch: u64, reference_z: f64, camera_range_m: f64,
    camera_horizontal_fov_rad: f64, views: *const CSemanticCameraView, view_count: u32,
    timeout_ms: c_int, result: *mut CSemanticViewResult,
) -> c_int {
    with_out_ptr(handle, result, "result", |c, dst| {
        if view_count as usize > SEMANTIC_VIEW_MAX_VIEWS {
            return Err("view_count exceeds limit".to_owned());
        }
        let req_id = make_request_id("semview");
        let msg_views = if view_count > 0 && !views.is_null() {
            slice::from_raw_parts(views, view_count as usize)
                .iter()
                .map(|v| msg::SemanticCameraView {
                    x: v.x, y: v.y, yaw: v.yaw, range_m: v.range_m, horizontal_fov_rad: v.horizontal_fov_rad,
                })
                .collect()
        } else {
            Vec::new()
        };
        let req = msg::SemanticViewRequest {
            header: now_header(&opt_cstr(frame_id)), request_id: req_id.clone(),
            boot_id: opt_cstr(boot_id), map_id: opt_cstr(map_id), map_content_epoch,
            frame_epoch, reference_z, camera_range_m, camera_horizontal_fov_rad, views: msg_views,
        };
        let res = c.sem_rpc.call(&req, &req_id, timeout_ms)?;
        let n = res.candidates.len().min(SEMANTIC_VIEW_MAX_CANDIDATES);
        c_fill_fields!(dst, res;
            header, str: [request_id, boot_id, map_id, reason],
            copy: [map_content_epoch, frame_epoch, reference_z],
            bool_i32: [available, geometry_exhausted], candidate_count = n as u32,
        );
        for (slot, cand) in dst.candidates[..n].iter_mut().zip(&res.candidates) {
            *slot = CSemanticViewCandidate {
                x: cand.position.x, y: cand.position.y, z: cand.position.z,
                yaw: cand.yaw, score: cand.score, route_cost_m: cand.route_cost_m,
                visible_cells: cand.visible_cells,
            };
        }
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_slam_command(
    handle: *mut c_void, action: *const c_char, map_path: *const c_char, has_initial_pose: i32,
    x: f64, y: f64, z: f64, yaw: f64, timeout_ms: c_int, request_id: *const c_char,
    response: *mut CSlamCommandResponse,
) -> c_int {
    with_out_ptr(handle, response, "response", |c, dst| {
        let mut req_id = opt_cstr(request_id);
        if req_id.is_empty() {
            req_id = make_request_id("slam");
        }
        let action_str = opt_cstr(action);
        let engine = match action_str.as_str() {
            "global_relocalize" | "global-relocalize" => "bbs3d_gicp",
            "relocalize" | "seeded_relocalize" | "relocalize-saved-map" | "relocalize_saved_map" => "seeded_gicp",
            _ => "",
        };
        let req = msg::RelocalizationRequest {
            request_id: req_id.clone(), action: action_str, engine: engine.to_owned(),
            map_path: opt_cstr(map_path), has_initial_pose: has_initial_pose != 0,
            initial_pose: msg::Pose { position: msg::Point { x, y, z }, orientation: quat_from_yaw(yaw) },
            timeout_s: (timeout_ms.max(100) as f64) * 1e-3,
        };
        let resp = c.slam_rpc.call(&req, &req_id, timeout_ms)?;
        c_fill_fields!(dst, resp;
            str: [request_id, action, engine, state, message], copy: [quality], bool_i32: [success, map_loaded],
        );
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_external_frame(
    handle: *mut c_void, session_id: *const c_char, sequence: u64, input_window: u64,
    joints: *const CExternalJoint, count: u32,
) -> c_int {
    with_handle(handle, |c| {
        if joints.is_null() || count != 16 {
            return Err("external_frame requires 16 joints".to_owned());
        }
        let mut out_joints: [msg::ExternalJointCommand; 16] = Default::default();
        for (dst, src) in out_joints.iter_mut().zip(slice::from_raw_parts(joints, 16)) {
            *dst = msg::ExternalJointCommand { q: src.q, dq: src.dq, kp: src.kp, kd: src.kd, tau: src.tau };
        }
        c.ext_cmd_pub.publish(&msg::ExternalCommand {
            host_boot_id: c.host_boot_id.clone(), session_id: opt_cstr(session_id),
            frame_sequence: sequence, source_boottime_ns: now_boottime_ns(),
            input_window, heartbeat: false, joints: out_joints,
        })?;
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_external_heartbeat(
    handle: *mut c_void, session_id: *const c_char,
) -> c_int {
    with_handle(handle, |c| {
        c.ext_cmd_pub.publish(&msg::ExternalCommand {
            host_boot_id: c.host_boot_id.clone(), session_id: opt_cstr(session_id),
            frame_sequence: 0, source_boottime_ns: now_boottime_ns(),
            input_window: 0, heartbeat: true, joints: Default::default(),
        })?;
        Ok(0)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_operator_motion_sample(
    handle: *mut c_void, request_id: *const c_char, source_id: *const c_char, source_epoch: u64,
    sequence: u64, deadman: c_int, manual_mode: c_int, vx: f64, vy: f64, wz: f64,
    freshness_budget_ms: c_uint, _timeout_ms: c_int,
) -> c_int {
    with_handle(handle, |c| {
        c.op_sample_pub.publish(&msg::OperatorMotionSample {
            header: now_header("map"), source_id: opt_cstr(source_id), source_epoch,
            source_sequence: sequence, request_id: opt_cstr(request_id),
            deadman: deadman != 0, manual_mode: manual_mode != 0,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: vx, y: vy, z: 0.0 },
                angular: msg::Vector3 { x: 0.0, y: 0.0, z: wz },
            },
            freshness_budget_ms, source_stamp_ns: now_unix_ns(),
        })?;
        Ok(0)
    })
}

// ============================================================================
// Telemetry & Event Reader Exports
// ============================================================================

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_external_status(
    handle: *mut c_void, state: *mut CExternalState,
) -> c_int {
    with_out_ptr(handle, state, "state", |c, dst| {
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        while let Ok(Some((es, _))) = c.ext_state_sub.take() {
            st.latest_ext_state = Some(es);
        }
        let Some(ref es) = st.latest_ext_state else { return Ok(0); };
        c_fill_fields!(dst, es;
            str: [session_id, reason], copy: [last_sequence, joint_count, input_window],
            bool_u8: [selected, active, motors_enabled, fresh, motor_disable_confirmed],
        );
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_read_navigation_state(
    handle: *mut c_void, state: *mut CNavigationState,
) -> c_int {
    with_out_ptr(handle, state, "state", |c, dst| {
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((ns, _, _)) = c.nav_state_sub.take_latest()? {
            st.latest_nav_state = Some(ns);
        }
        let Some(ref ns) = st.latest_nav_state else { return Ok(0); };
        c_fill_fields!(dst, ns;
            header,
            str: [boot_id, active_task_id, active_request_id, map_id, authority, hold_reason, failure_code],
            copy: [control_mode, lifecycle_state, goal_epoch, map_content_epoch, planning_state, execution_state, recovery_state, progress],
            bool_i32: [teleop_local_planner], sequence = ns.state_sequence,
        );
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_read_operator_motion_status(
    handle: *mut c_void, max_age_ms: u32, state: *mut COperatorMotionStatus,
) -> c_int {
    with_out_ptr(handle, state, "state", |c, dst| {
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((os, _, _)) = c.op_status_sub.take_latest()? {
            st.latest_op_status = Some((os, Instant::now()));
        }
        let Some((ref os, recv_at)) = st.latest_op_status else { return Ok(0); };
        let age_ms = recv_at.elapsed().as_secs_f64() * 1000.0;
        c_fill_fields!(dst, os;
            str: [active_source_id, authority_reason, input_gate_reason],
            copy: [active_source_epoch, last_sample_sequence, admitted_sequence, final_output_sequence],
            bool_i32: [has_active_authority, holding, has_active_sample],
            timestamp_s = stamp_to_s(&os.header.stamp).max(1.0),
            received_age_ms = age_ms, fresh = i32::from(age_ms <= max_age_ms as f64),
        );
        Ok(1)
    })
}

unsafe fn read_goal_status(
    handle: *mut c_void,
    status: *mut CNavigationGoalStatus,
    pick: impl FnOnce(&mut CachedState) -> Option<msg::NavigationGoalStatus>,
) -> c_int {
    with_out_ptr(handle, status, "status", |c, dst| {
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        c.drain_goal_statuses(&mut st);
        let Some(gs) = pick(&mut st) else { return Ok(0); };
        fill_goal_status(dst, &gs);
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_navigation_goal_status(
    handle: *mut c_void, status: *mut CNavigationGoalStatus,
) -> c_int {
    read_goal_status(handle, status, |st| st.goal_queue.pop_front())
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_get_navigation_goal_status(
    handle: *mut c_void, request_id: *const c_char, status: *mut CNavigationGoalStatus,
) -> c_int {
    let key = opt_cstr(request_id);
    read_goal_status(handle, status, |st| st.goal_by_req.get(&key).cloned())
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_get_navigation_task_status(
    handle: *mut c_void, task_id: *const c_char, status: *mut CNavigationGoalStatus,
) -> c_int {
    let key = opt_cstr(task_id);
    read_goal_status(handle, status, |st| st.goal_by_task.get(&key).cloned())
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_inspection_task_event(
    handle: *mut c_void, event: *mut CInspectionTaskEvent,
) -> c_int {
    with_out_ptr(handle, event, "event", |c, dst| {
        let Some((ev, _)) = c.insp_event_sub.take()? else { return Ok(0); };
        c_fill_fields!(dst, ev;
            header,
            str: [boot_id, task_id, request_id, map_id, route_id, action, action_request_id, evidence_id, reason],
            copy: [event_sequence, kind, state, map_content_epoch, route_revision, point_index, point_count, loop_index, retry_count],
        );
        Ok(1)
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_exploration_run_event(
    handle: *mut c_void, event: *mut CExplorationRunEvent,
) -> c_int {
    with_out_ptr(handle, event, "event", |c, dst| {
        let Some((ev, _)) = c.exp_event_sub.take()? else { return Ok(0); };
        c_fill_fields!(dst, ev;
            str: [frame_id, boot_id, exploration_run_id, start_request_id, command_request_id, product_session_id, route, map_id, reason, motion_stop_reason],
            copy: [timestamp_s, event_sequence, kind, state, map_content_epoch],
            bool_i32: [motion_stop_confirmed],
        );
        Ok(1)
    })
}

unsafe fn take_path_impl(
    handle: *mut c_void, is_global: bool, header: *mut CPathHeader,
    points: *mut CPathPoint, point_capacity: u64,
) -> c_int {
    with_out_ptr(handle, header, "header", |c, dst| {
        let st = &mut *c.state.lock().unwrap_or_else(|e| e.into_inner());
        let (sub, slot) = if is_global {
            (&c.global_path_sub, &mut st.pending_global_path)
        } else {
            (&c.local_path_sub, &mut st.pending_local_path)
        };
        poll_pending_slot(sub, &mut st.seq, slot, &mut (), points.is_null(), |_, _, _, _, _| true, |_, seq, path| {
            c_fill_fields!(dst, path; header, receive_sequence = seq, point_count = path.poses.len() as u64,);
            if path.poses.is_empty() {
                return true;
            }
            if points.is_null() || (point_capacity as usize) < path.poses.len() {
                return false;
            }
            for (dp, sp) in slice::from_raw_parts_mut(points, path.poses.len()).iter_mut().zip(&path.poses) {
                *dp = CPathPoint { x: sp.pose.position.x, y: sp.pose.position.y, z: sp.pose.position.z };
            }
            true
        })
    })
}

macro_rules! export_path_takes {
    ($($fn_name:ident => $is_global:expr),* $(,)?) => {
        $(
            #[no_mangle]
            pub unsafe extern "C" fn $fn_name(
                handle: *mut c_void, header: *mut CPathHeader, points: *mut CPathPoint, point_capacity: u64,
            ) -> c_int {
                take_path_impl(handle, $is_global, header, points, point_capacity)
            }
        )*
    };
}

export_path_takes!(
    lingtu_nav_client_take_global_path => true,
    lingtu_nav_client_take_local_path => false,
);

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_traversability_grid(
    handle: *mut c_void, header: *mut CTraversabilityGridHeader, cells: *mut u8, cell_capacity: u64,
) -> c_int {
    with_out_ptr(handle, header, "header", |c, dst| {
        let st = &mut *c.state.lock().unwrap_or_else(|e| e.into_inner());
        poll_pending_slot(
            &c.trav_sub, &mut st.seq, &mut st.pending_trav, &mut (), cells.is_null(),
            |_, g, _, _, _| g.data.len() <= TRAVERSABILITY_MAX_CELLS,
            |_, seq, g| {
                let count = g.data.len();
                c_fill_fields!(dst, g;
                    header, receive_sequence = seq, reset_epoch = 0,
                    width = g.info.width, height = g.info.height, resolution = g.info.resolution,
                    origin_x = g.info.origin.position.x, origin_y = g.info.origin.position.y,
                    origin_z = g.info.origin.position.z, yaw = yaw_from_quat(&g.info.origin.orientation),
                    cell_count = count as u64,
                );
                if cells.is_null() || (cell_capacity as usize) < count {
                    return false;
                }
                if count > 0 {
                    ptr::copy_nonoverlapping(g.data.as_ptr().cast::<u8>(), cells, count);
                }
                true
            },
        )
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_take_joint_state(
    handle: *mut c_void, state: *mut CJointState,
) -> c_int {
    with_out_ptr(handle, state, "state", |c, dst| {
        let Some((js, _, _)) = c.joint_sub.take_latest()? else { return Ok(0); };
        let n = js.names.len().min(js.position.len()).min(JOINT_STATE_MAX_JOINTS);
        if n == 0 {
            return Ok(0);
        }
        c_fill_fields!(dst, js;
            str: [robot_model], timestamp_s = stamp_to_s(&js.header.stamp), joint_count = n as u32,
        );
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
    handle: *mut c_void, header: *mut CMapSceneHeader, buffers: *const CMapSceneBuffers,
) -> c_int {
    with_out_ptr(handle, header, "header", |c, dst| {
        let st = &mut *c.state.lock().unwrap_or_else(|e| e.into_inner());
        poll_pending_slot(
            &c.map_scene_sub, &mut st.seq, &mut st.pending_scene, &mut st.scene_health, buffers.is_null(),
            |health, sc, drained_u64, had_prior, next_seq| {
                health.received_samples += drained_u64;
                health.valid_samples += drained_u64;
                health.replaced_samples += u64::from(had_prior) + drained_u64.saturating_sub(1);
                health.last_receive_sequence = next_seq;
                health.last_generation = sc.generation;
                health.last_sample_timestamp_s = stamp_to_s(&sc.header.stamp);
                health.pending = 1;
                true
            },
            |health, seq, sc| {
                let (live_l, voxel_l, accum_l) = (
                    cloud_xyzi_layout(&sc.live_cloud.cloud),
                    cloud_xyzi_layout(&sc.voxel_cloud.cloud),
                    cloud_xyzi_layout(&sc.accumulated_cloud.cloud),
                );
                let (live_n, voxel_n, accum_n) = (
                    live_l.as_ref().map_or(0, |l| l.count),
                    voxel_l.as_ref().map_or(0, |l| l.count),
                    accum_l.as_ref().map_or(0, |l| l.count),
                );
                c_fill_fields!(dst, sc;
                    header, str: [producer_boot_id], copy: [reset_epoch, observation_sequence, generation],
                    bool_i32: [live],
                    map(grid_header_from_msg): [occupancy, elevation, esdf, surface_projection, ground_height, ground_roughness, ground_support],
                    receive_sequence = seq,
                    sensor_x = sc.map_sensor.position.x, sensor_y = sc.map_sensor.position.y,
                    sensor_z = sc.map_sensor.position.z, sensor_qx = sc.map_sensor.orientation.x,
                    sensor_qy = sc.map_sensor.orientation.y, sensor_qz = sc.map_sensor.orientation.z,
                    sensor_qw = sc.map_sensor.orientation.w,
                    live_point_count = live_n as u64, voxel_point_count = voxel_n as u64,
                    accumulated_point_count = accum_n as u64,
                );
                let grid_cells: u64 = [
                    dst.occupancy, dst.elevation, dst.esdf, dst.surface_projection,
                    dst.ground_height, dst.ground_roughness, dst.ground_support,
                ].iter().map(|g| g.cell_count).sum();
                dst.payload_bytes = ((live_n + voxel_n + accum_n) * 16 + grid_cells as usize * 4) as u64;
                if dst.payload_bytes == 0 {
                    health.pending = 0;
                    return true;
                }
                let Some(b) = buffers.as_ref() else { return false; };
                let grids: [(&[f32], *mut f32, u64, u64); 7] = [
                    (&sc.occupancy.data, b.occupancy_cells, b.occupancy_cell_capacity, dst.occupancy.cell_count),
                    (&sc.elevation.data, b.elevation_cells, b.elevation_cell_capacity, dst.elevation.cell_count),
                    (&sc.esdf.data, b.esdf_cells, b.esdf_cell_capacity, dst.esdf.cell_count),
                    (&sc.surface_projection.data, b.surface_projection_cells, b.surface_projection_cell_capacity, dst.surface_projection.cell_count),
                    (&sc.ground_height.data, b.ground_height_cells, b.ground_height_cell_capacity, dst.ground_height.cell_count),
                    (&sc.ground_roughness.data, b.ground_roughness_cells, b.ground_roughness_cell_capacity, dst.ground_roughness.cell_count),
                    (&sc.ground_support.data, b.ground_support_cells, b.ground_support_cell_capacity, dst.ground_support.cell_count),
                ];
                let clouds = [
                    (&sc.live_cloud.cloud, &live_l, b.live_points, b.live_point_capacity, live_n),
                    (&sc.voxel_cloud.cloud, &voxel_l, b.voxel_points, b.voxel_point_capacity, voxel_n),
                    (&sc.accumulated_cloud.cloud, &accum_l, b.accumulated_points, b.accumulated_point_capacity, accum_n),
                ];
                if !clouds.iter().all(|&(_, _, p, cap, cnt)| cnt == 0 || (!p.is_null() && cap as usize >= cnt))
                    || !grids.iter().all(|&(_, p, cap, cnt)| cnt == 0 || (!p.is_null() && cap >= cnt))
                {
                    health.consumer_buffer_retries += 1;
                    return false;
                }
                for &(cloud, layout, dst_ptr, _, _) in &clouds {
                    if let Some(ref layout) = layout {
                        write_cloud_xyzi(cloud, layout, dst_ptr);
                    }
                }
                for &(src, dst_ptr, _, cnt) in &grids {
                    let n = (cnt as usize).min(src.len());
                    if n > 0 && !dst_ptr.is_null() {
                        ptr::copy_nonoverlapping(src.as_ptr(), dst_ptr, n);
                    }
                }
                health.pending = 0;
                true
            },
        )
    })
}

#[no_mangle]
pub unsafe extern "C" fn lingtu_nav_client_read_map_scene_health(
    handle: *mut c_void, health: *mut CMapSceneHealth,
) -> c_int {
    with_out_ptr(handle, health, "health", |c, dst| {
        let mut st = c.state.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((ms, _, drained)) = c.map_state_sub.take_latest()? {
            let drained_u64 = drained as u64;
            let err_str = [&ms.engine_error, &ms.input_error, &ms.output_error]
                .into_iter().find(|s| !s.is_empty()).map_or("", String::as_str);
            let h = &mut st.scene_health;
            h.state_received_samples += drained_u64;
            h.state_valid_samples += drained_u64;
            c_fill_fields!(h, ms;
                state_timestamp_s = stamp_to_s(&ms.header.stamp),
                str state_producer_boot_id = &ms.producer_boot_id,
                state_received = 1, state_running = i32::from(ms.running), state_live = i32::from(ms.live),
                state_required_publications_ready = i32::from(ms.required_publications_ready),
                state_current_generation_published = i32::from(ms.current_generation_published),
                state_capacity_limited = i32::from(ms.capacity_limited),
                state_reset_epoch = ms.reset_epoch, state_observation_sequence = ms.observation_sequence,
                state_generation = ms.generation, state_scene_published_generation = ms.scene_published_generation,
                str state_error = err_str,
            );
        }
        *dst = st.scene_health;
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
