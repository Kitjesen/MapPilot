//! Native multi-point waypoint mission engine: continuous through-waypoint
//! chunking, loop/ping-pong/return-home patrol modes, dynamic append/skip/jump,
//! failure skip/retry handling, and 3D nearest-neighbor + 2-opt order optimization.

use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use lingtu_nav_client::client::{now_header, optional_yaw_from_quat, quat_from_yaw};
use lingtu_zenoh_bus::generated::{enums, messages as msg};
use serde::{Deserialize, Serialize};

pub const WAYPOINT_CHECKPOINT_FILENAME: &str = "waypoint_checkpoint.json";
pub const WAYPOINT_CHECKPOINT_SCHEMA_VERSION: &str = "lingtu.waypoint_checkpoint.v1";
pub const WAYPOINT_RESUME_META_MARKER: &str = "|cp=";
static CHECKPOINT_TMP_SEQ: AtomicU64 = AtomicU64::new(0);

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WaypointResumeMeta {
    pub home_xyz: [f64; 3],
    #[serde(default)]
    pub home_yaw: Option<f64>,
    #[serde(default)]
    pub reverse_leg: bool,
    #[serde(default)]
    pub returning_home: bool,
}

pub fn encode_resume_checkpoint_reason(
    base_reason: &str,
    home_xyz: [f64; 3],
    home_yaw: Option<f64>,
    reverse_leg: bool,
    returning_home: bool,
) -> String {
    let clean_base = base_reason
        .split_once(WAYPOINT_RESUME_META_MARKER)
        .map_or(base_reason, |(b, _)| b)
        .trim();
    let meta = WaypointResumeMeta {
        home_xyz,
        home_yaw: home_yaw.filter(|y| y.is_finite()),
        reverse_leg,
        returning_home,
    };
    let encoded = serde_json::to_string(&meta).unwrap_or_default();
    if encoded.is_empty() {
        clean_base.to_owned()
    } else if clean_base.is_empty() {
        format!("{WAYPOINT_RESUME_META_MARKER}{encoded}")
    } else {
        format!("{clean_base}{WAYPOINT_RESUME_META_MARKER}{encoded}")
    }
}

pub fn parse_resume_checkpoint_reason(reason: &str) -> (String, Option<WaypointResumeMeta>) {
    let Some((base, raw_meta)) = reason.split_once(WAYPOINT_RESUME_META_MARKER) else {
        return (reason.trim().to_owned(), None);
    };
    let meta = serde_json::from_str::<WaypointResumeMeta>(raw_meta.trim()).ok();
    (base.trim().to_owned(), meta)
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WaypointCheckpointItem {
    pub id: String,
    #[serde(default)]
    pub label: String,
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub z: f64,
    #[serde(default)]
    pub yaw: Option<f64>,
    #[serde(default)]
    pub acceptance_radius_m: f64,
    #[serde(default)]
    pub max_speed_mps: f64,
    #[serde(default)]
    pub dwell_s: f64,
    #[serde(default)]
    pub pass_through: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WaypointCheckpoint {
    #[serde(default = "default_checkpoint_schema")]
    pub schema_version: String,
    pub task_id: String,
    #[serde(default)]
    pub map_name: String,
    pub waypoints: Vec<WaypointCheckpointItem>,
    #[serde(default)]
    pub current_index: usize,
    #[serde(default)]
    pub current_loop: u32,
    #[serde(default = "default_loop_mode_once")]
    pub loop_mode: String,
    #[serde(default = "default_loop_count_one")]
    pub loop_count: u32,
    #[serde(default)]
    pub loop_interval_s: f64,
    #[serde(default = "default_failure_policy_stop")]
    pub failure_policy: String,
    #[serde(default)]
    pub max_retries: u32,
    #[serde(default)]
    pub default_speed_mps: Option<f64>,
    #[serde(default)]
    pub default_radius_m: f64,
    #[serde(default)]
    pub reverse_leg: bool,
    #[serde(default)]
    pub returning_home: bool,
    #[serde(default)]
    pub home_xyz: [f64; 3],
    #[serde(default)]
    pub home_yaw: Option<f64>,
    #[serde(default)]
    pub completed_waypoints: u32,
    #[serde(default)]
    pub skipped_waypoints: u32,
    #[serde(default)]
    pub state: String,
    #[serde(default)]
    pub paused: bool,
    #[serde(default)]
    pub resumable: bool,
    #[serde(default = "default_disconnect_policy_continue")]
    pub disconnect_policy: String,
    #[serde(default)]
    pub reason: String,
    #[serde(default)]
    pub updated_at: f64,
}

fn default_checkpoint_schema() -> String {
    WAYPOINT_CHECKPOINT_SCHEMA_VERSION.to_owned()
}
fn default_loop_mode_once() -> String {
    "once".to_owned()
}
fn default_loop_count_one() -> u32 {
    1
}
fn default_failure_policy_stop() -> String {
    "stop".to_owned()
}
fn default_disconnect_policy_continue() -> String {
    "continue".to_owned()
}

pub fn waypoint_checkpoint_path(dir: &Path) -> PathBuf {
    dir.join(WAYPOINT_CHECKPOINT_FILENAME)
}

pub fn save_waypoint_checkpoint_atomic(
    path: &Path,
    checkpoint: &WaypointCheckpoint,
) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create checkpoint dir: {e}"))?;
    }
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let seq = CHECKPOINT_TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let mut tmp_os = path.as_os_str().to_os_string();
    tmp_os.push(format!(".tmp.{}.{nanos}.{seq}", std::process::id()));
    let tmp_path = PathBuf::from(tmp_os);

    let payload = serde_json::to_vec_pretty(checkpoint)
        .map_err(|e| format!("failed to serialize checkpoint: {e}"))?;
    let mut file = File::create(&tmp_path)
        .map_err(|e| format!("failed to create temp checkpoint: {e}"))?;
    if let Err(e) = file
        .write_all(&payload)
        .and_then(|_| file.flush())
        .and_then(|_| file.sync_all())
    {
        drop(file);
        let _ = fs::remove_file(&tmp_path);
        return Err(format!("failed to write temp checkpoint: {e}"));
    }
    drop(file);
    if let Err(e) = fs::rename(&tmp_path, path) {
        let _ = fs::remove_file(&tmp_path);
        return Err(format!("failed to publish checkpoint atomically: {e}"));
    }
    Ok(())
}

pub fn load_waypoint_checkpoint(path: &Path) -> Result<Option<WaypointCheckpoint>, String> {
    match fs::read_to_string(path) {
        Ok(raw) => {
            let cp = serde_json::from_str::<WaypointCheckpoint>(&raw)
                .map_err(|e| format!("corrupt waypoint checkpoint: {e}"))?;
            Ok(Some(cp))
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(format!("failed to read waypoint checkpoint: {e}")),
    }
}

pub fn clear_waypoint_checkpoint(path: &Path) -> Result<(), String> {
    match fs::remove_file(path) {
        Ok(()) => Ok(()),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(format!("failed to remove waypoint checkpoint: {e}")),
    }
}

pub const MAX_WAYPOINTS: usize = 128;
pub const MAX_CHUNK_WAYPOINTS: usize = 16;
const FLOOR_Z_ORDER_WEIGHT: f64 = 2.5;

#[derive(Clone, Debug, PartialEq)]
pub struct WaypointSpec {
    pub id: String,
    pub label: String,
    pub xyz: [f64; 3],
    pub yaw: Option<f64>,
    pub acceptance_radius_m: f64,
    pub max_speed_mps: Option<f64>,
    pub dwell_s: f64,
    pub pass_through: bool,
}

impl WaypointSpec {
    pub fn from_msg(
        item: &msg::WaypointItem,
        fallback_index: usize,
        default_radius_m: f64,
        default_speed_mps: Option<f64>,
    ) -> Result<Self, String> {
        let pos = &item.pose.position;
        if !(pos.x.is_finite() && pos.y.is_finite() && pos.z.is_finite()) {
            return Err(format!("waypoint[{fallback_index}] coordinates must be finite"));
        }
        let yaw = if item.has_yaw {
            optional_yaw_from_quat(&item.pose.orientation)
                .filter(|y| y.is_finite())
                .or(Some(0.0))
        } else {
            None
        };
        if !item.acceptance_radius_m.is_finite() || item.acceptance_radius_m < 0.0 {
            return Err(format!("waypoint[{fallback_index}] acceptance_radius_m invalid"));
        }
        if !item.max_speed_mps.is_finite() || item.max_speed_mps < 0.0 {
            return Err(format!("waypoint[{fallback_index}] max_speed_mps invalid"));
        }
        if !item.dwell_s.is_finite() || item.dwell_s < 0.0 {
            return Err(format!("waypoint[{fallback_index}] dwell_s invalid"));
        }
        let id = {
            let trimmed = item.id.trim();
            if trimmed.is_empty() {
                format!("wp-{}", fallback_index + 1)
            } else {
                trimmed.to_owned()
            }
        };
        let label = item.label.trim().to_owned();
        let acceptance_radius_m = if item.acceptance_radius_m > 0.01 {
            item.acceptance_radius_m.clamp(0.05, 5.0)
        } else {
            default_radius_m.clamp(0.05, 5.0)
        };
        let max_speed_mps = if item.max_speed_mps > 0.01 {
            Some(item.max_speed_mps.clamp(0.05, 5.0))
        } else {
            default_speed_mps
        };
        let dwell_s = item.dwell_s.clamp(0.0, 3600.0);
        // Waypoints requiring a dwell or explicit yaw alignment must stop cleanly.
        let pass_through = item.pass_through && dwell_s <= 0.0 && yaw.is_none();
        Ok(Self {
            id,
            label,
            xyz: [pos.x, pos.y, pos.z],
            yaw,
            acceptance_radius_m,
            max_speed_mps,
            dwell_s,
            pass_through,
        })
    }

    pub fn to_msg(&self) -> msg::WaypointItem {
        let orientation = match self.yaw {
            Some(y) => quat_from_yaw(y),
            None => msg::Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 0.0,
            },
        };
        msg::WaypointItem {
            id: self.id.clone(),
            label: self.label.clone(),
            pose: msg::Pose {
                position: msg::Point {
                    x: self.xyz[0],
                    y: self.xyz[1],
                    z: self.xyz[2],
                },
                orientation,
            },
            has_yaw: self.yaw.is_some(),
            acceptance_radius_m: self.acceptance_radius_m,
            max_speed_mps: self.max_speed_mps.unwrap_or(0.0),
            dwell_s: self.dwell_s,
            pass_through: self.pass_through,
        }
    }
}

/// One step inside a continuous stitched multi-leg planning chunk.
#[derive(Clone, Debug, PartialEq)]
pub struct ChunkStep {
    pub waypoint_index: usize,
    pub is_home: bool,
    pub id: String,
    pub label: String,
    pub xyz: [f64; 3],
    pub yaw: Option<f64>,
    pub acceptance_radius_m: f64,
    pub max_speed_mps: Option<f64>,
    pub dwell_s: f64,
    pub pass_through: bool,
    pub reverse_leg: bool,
    pub loop_index: u32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MissionAction {
    None,
    DispatchChunk { continue_motion: bool },
    Finished,
    Failed(String),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Cursor {
    index: usize,
    reverse_leg: bool,
    returning_home: bool,
    loop_index: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum StepAdvance {
    Next(Cursor),
    WaitNextLoop(Cursor),
    Finished,
}

/// 3D weighted distance prioritizing same-floor continuity during ordering.
#[inline]
fn order_dist_3d(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = (a[2] - b[2]) * FLOOR_Z_ORDER_WEIGHT;
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Order waypoints from `start` via nearest-neighbor + bounded 2-opt refinement.
/// Returns a permutation of `0..pts.len()`.
pub fn optimize_waypoint_order(start: [f64; 3], pts: &[[f64; 3]], closed_loop: bool) -> Vec<usize> {
    let n = pts.len();
    if n <= 1 {
        return (0..n).collect();
    }
    let mut visited = vec![false; n];
    let mut order = Vec::with_capacity(n);
    let mut cur = start;
    for _ in 0..n {
        let mut best_idx = 0usize;
        let mut best_d = f64::INFINITY;
        for (i, &p) in pts.iter().enumerate() {
            if visited[i] {
                continue;
            }
            let d = order_dist_3d(cur, p);
            if d < best_d {
                best_d = d;
                best_idx = i;
            }
        }
        visited[best_idx] = true;
        order.push(best_idx);
        cur = pts[best_idx];
    }

    if n < 3 {
        return order;
    }

    let path_cost = |ord: &[usize]| -> f64 {
        let mut c = order_dist_3d(start, pts[ord[0]]);
        for w in ord.windows(2) {
            c += order_dist_3d(pts[w[0]], pts[w[1]]);
        }
        if closed_loop {
            c += order_dist_3d(pts[ord[ord.len() - 1]], start);
        }
        c
    };

    let mut best_cost = path_cost(&order);
    for _ in 0..64 {
        let mut improved = false;
        for i in 0..n - 1 {
            for j in (i + 1)..n {
                order[i..=j].reverse();
                let cand = path_cost(&order);
                if cand + 1e-6 < best_cost {
                    best_cost = cand;
                    improved = true;
                } else {
                    order[i..=j].reverse();
                }
            }
        }
        if !improved {
            break;
        }
    }
    order
}

/// Authoritative multi-point waypoint mission state machine owned by `navd`.
#[derive(Clone, Debug)]
pub struct WaypointMission {
    pub task_id: String,
    pub state: i32,
    pub loop_mode: i32,
    pub loop_count: u32,
    pub loop_interval_s: f64,
    pub failure_policy: i32,
    pub max_retries: u32,
    pub default_radius_m: f64,
    pub default_speed_mps: Option<f64>,
    pub waypoints: Vec<WaypointSpec>,
    pub home_xyz: [f64; 3],
    pub home_yaw: Option<f64>,
    pub current_index: usize,
    pub reverse_leg: bool,
    pub returning_home: bool,
    pub current_loop: u32,
    pub completed_waypoints: u32,
    pub skipped_waypoints: u32,
    pub retry_count: u32,
    pub reached_in_cycle: bool,
    pub dwell_deadline_s: Option<f64>,
    pub loop_wait_deadline_s: Option<f64>,
    pub reason: String,
}

impl WaypointMission {
    #[allow(clippy::too_many_arguments)]
    pub fn start_from_request(
        req: &msg::WaypointMissionRequest,
        start_pose: ([f64; 3], f64),
        fallback_radius_m: f64,
    ) -> Result<Self, String> {
        if req.waypoints.is_empty() {
            return Err("waypoints_empty".to_owned());
        }
        if req.waypoints.len() > MAX_WAYPOINTS {
            return Err(format!("too_many_waypoints:max_{MAX_WAYPOINTS}"));
        }
        if !matches!(
            req.loop_mode,
            enums::WaypointLoopMode::ONCE
                | enums::WaypointLoopMode::LOOP
                | enums::WaypointLoopMode::PING_PONG
                | enums::WaypointLoopMode::RETURN_HOME
        ) {
            return Err("invalid_loop_mode".to_owned());
        }
        if !matches!(
            req.failure_policy,
            enums::WaypointFailurePolicy::STOP
                | enums::WaypointFailurePolicy::SKIP
                | enums::WaypointFailurePolicy::RETRY
        ) {
            return Err("invalid_failure_policy".to_owned());
        }
        let loop_interval_s = if req.loop_interval_s.is_finite() && req.loop_interval_s >= 0.0 {
            req.loop_interval_s.clamp(0.0, 3600.0)
        } else {
            return Err("invalid_loop_interval_s".to_owned());
        };
        let default_radius_m = if req.default_radius_m.is_finite() && req.default_radius_m > 0.01 {
            req.default_radius_m.clamp(0.05, 5.0)
        } else {
            fallback_radius_m.clamp(0.05, 5.0)
        };
        let default_speed_mps = if req.default_speed_mps.is_finite() && req.default_speed_mps > 0.01
        {
            Some(req.default_speed_mps.clamp(0.05, 5.0))
        } else {
            None
        };

        let mut waypoints = Vec::with_capacity(req.waypoints.len());
        for (i, item) in req.waypoints.iter().enumerate() {
            waypoints.push(WaypointSpec::from_msg(
                item,
                i,
                default_radius_m,
                default_speed_mps,
            )?);
        }
        let start_index = req.target_index as usize;
        if start_index >= waypoints.len() {
            return Err(format!(
                "target_index_out_of_range:{start_index}>={}",
                waypoints.len()
            ));
        }
        if req.optimize_order && start_index == 0 && waypoints.len() >= 2 {
            let pts: Vec<[f64; 3]> = waypoints.iter().map(|w| w.xyz).collect();
            let closed = matches!(
                req.loop_mode,
                enums::WaypointLoopMode::LOOP | enums::WaypointLoopMode::RETURN_HOME
            );
            let order = optimize_waypoint_order(start_pose.0, &pts, closed);
            let reordered: Vec<WaypointSpec> = order.into_iter().map(|i| waypoints[i].clone()).collect();
            waypoints = reordered;
        }

        let task_id = {
            let t = req.task_id.trim();
            if t.is_empty() {
                format!("wp-mission-{}", std::process::id())
            } else {
                t.to_owned()
            }
        };
        let loop_count = match req.loop_mode {
            enums::WaypointLoopMode::ONCE | enums::WaypointLoopMode::RETURN_HOME => 1,
            _ => req.loop_count, // 0 = infinite patrol
        };

        let (clean_reason, resume_meta) = parse_resume_checkpoint_reason(&req.reason);
        let (home_xyz, home_yaw, reverse_leg, returning_home) = match resume_meta {
            Some(meta) => {
                let h_xyz = if meta.home_xyz.iter().all(|v| v.is_finite()) {
                    meta.home_xyz
                } else {
                    start_pose.0
                };
                let h_yaw = meta
                    .home_yaw
                    .filter(|y| y.is_finite())
                    .or(Some(start_pose.1));
                (h_xyz, h_yaw, meta.reverse_leg, meta.returning_home)
            }
            None => (start_pose.0, Some(start_pose.1), false, false),
        };

        Ok(Self {
            task_id,
            state: enums::WaypointMissionState::PLANNING,
            loop_mode: req.loop_mode,
            loop_count,
            loop_interval_s,
            failure_policy: req.failure_policy,
            max_retries: req.max_retries.min(10),
            default_radius_m,
            default_speed_mps,
            waypoints,
            home_xyz,
            home_yaw,
            current_index: start_index,
            reverse_leg,
            returning_home,
            current_loop: 0,
            completed_waypoints: 0,
            skipped_waypoints: 0,
            retry_count: 0,
            reached_in_cycle: false,
            dwell_deadline_s: None,
            loop_wait_deadline_s: None,
            reason: if !clean_reason.is_empty() {
                clean_reason
            } else if start_index > 0 {
                format!("resumed_from_checkpoint_{start_index}")
            } else {
                "mission_started".to_owned()
            },
        })
    }

    pub fn restore_checkpoint_nav_state(
        &mut self,
        home_xyz: [f64; 3],
        home_yaw: Option<f64>,
        reverse_leg: bool,
        returning_home: bool,
    ) {
        if home_xyz.iter().all(|v| v.is_finite()) {
            self.home_xyz = home_xyz;
        }
        if let Some(y) = home_yaw.filter(|v| v.is_finite()) {
            self.home_yaw = Some(y);
        }
        self.reverse_leg = reverse_leg;
        self.returning_home = returning_home;
    }

    pub fn to_checkpoint(
        &self,
        map_name: &str,
        disconnect_policy: &str,
        now_s: f64,
    ) -> WaypointCheckpoint {
        let items: Vec<WaypointCheckpointItem> = self
            .waypoints
            .iter()
            .map(|w| WaypointCheckpointItem {
                id: w.id.clone(),
                label: w.label.clone(),
                x: w.xyz[0],
                y: w.xyz[1],
                z: w.xyz[2],
                yaw: w.yaw,
                acceptance_radius_m: w.acceptance_radius_m,
                max_speed_mps: w.max_speed_mps.unwrap_or(0.0),
                dwell_s: w.dwell_s,
                pass_through: w.pass_through,
            })
            .collect();
        WaypointCheckpoint {
            schema_version: WAYPOINT_CHECKPOINT_SCHEMA_VERSION.to_owned(),
            task_id: self.task_id.clone(),
            map_name: map_name.to_owned(),
            waypoints: items,
            current_index: self.current_index,
            current_loop: self.current_loop,
            loop_mode: loop_mode_name(self.loop_mode).to_owned(),
            loop_count: self.loop_count,
            loop_interval_s: self.loop_interval_s,
            failure_policy: failure_policy_name(self.failure_policy).to_owned(),
            max_retries: self.max_retries,
            default_speed_mps: self.default_speed_mps,
            default_radius_m: self.default_radius_m,
            reverse_leg: self.reverse_leg,
            returning_home: self.returning_home,
            home_xyz: self.home_xyz,
            home_yaw: self.home_yaw,
            completed_waypoints: self.completed_waypoints,
            skipped_waypoints: self.skipped_waypoints,
            state: mission_state_name(self.state).to_owned(),
            paused: self.state == enums::WaypointMissionState::PAUSED,
            resumable: self.is_active(),
            disconnect_policy: if disconnect_policy.trim().is_empty() {
                "continue".to_owned()
            } else {
                disconnect_policy.trim().to_ascii_lowercase()
            },
            reason: self.reason.clone(),
            updated_at: now_s,
        }
    }

    pub fn from_checkpoint(
        cp: &WaypointCheckpoint,
        fallback_radius_m: f64,
    ) -> Result<Self, String> {
        if !cp.resumable {
            return Err("checkpoint_not_resumable".to_owned());
        }
        if cp.waypoints.is_empty() {
            return Err("checkpoint_waypoints_empty".to_owned());
        }
        if cp.waypoints.len() > MAX_WAYPOINTS {
            return Err(format!("too_many_waypoints:max_{MAX_WAYPOINTS}"));
        }
        let loop_mode = match cp.loop_mode.trim().to_ascii_lowercase().as_str() {
            "" | "once" => enums::WaypointLoopMode::ONCE,
            "loop" | "repeat" | "patrol" => enums::WaypointLoopMode::LOOP,
            "ping_pong" | "pingpong" | "shuttle" | "round_trip" => {
                enums::WaypointLoopMode::PING_PONG
            }
            "return_home" | "return" | "home" => enums::WaypointLoopMode::RETURN_HOME,
            _ => return Err("invalid_checkpoint_loop_mode".to_owned()),
        };
        let failure_policy = match cp.failure_policy.trim().to_ascii_lowercase().as_str() {
            "" | "stop" => enums::WaypointFailurePolicy::STOP,
            "skip" => enums::WaypointFailurePolicy::SKIP,
            "retry" => enums::WaypointFailurePolicy::RETRY,
            _ => return Err("invalid_checkpoint_failure_policy".to_owned()),
        };
        let default_radius_m = if cp.default_radius_m.is_finite() && cp.default_radius_m > 0.01 {
            cp.default_radius_m.clamp(0.05, 5.0)
        } else {
            fallback_radius_m.clamp(0.05, 5.0)
        };
        let default_speed_mps = cp
            .default_speed_mps
            .filter(|v| v.is_finite() && *v > 0.01)
            .map(|v| v.clamp(0.05, 5.0));

        let mut waypoints = Vec::with_capacity(cp.waypoints.len());
        for (i, item) in cp.waypoints.iter().enumerate() {
            if !(item.x.is_finite() && item.y.is_finite() && item.z.is_finite()) {
                return Err(format!("checkpoint_waypoint[{i}] coordinates non-finite"));
            }
            let dwell_s = if item.dwell_s.is_finite() && item.dwell_s >= 0.0 {
                item.dwell_s.clamp(0.0, 3600.0)
            } else {
                0.0
            };
            let yaw = item.yaw.filter(|y| y.is_finite());
            let acceptance_radius_m =
                if item.acceptance_radius_m.is_finite() && item.acceptance_radius_m > 0.01 {
                    item.acceptance_radius_m.clamp(0.05, 5.0)
                } else {
                    default_radius_m
                };
            let max_speed_mps = if item.max_speed_mps.is_finite() && item.max_speed_mps > 0.01 {
                Some(item.max_speed_mps.clamp(0.05, 5.0))
            } else {
                default_speed_mps
            };
            let pass_through = item.pass_through && dwell_s <= 0.0 && yaw.is_none();
            waypoints.push(WaypointSpec {
                id: if item.id.trim().is_empty() {
                    format!("wp-{}", i + 1)
                } else {
                    item.id.trim().to_owned()
                },
                label: item.label.trim().to_owned(),
                xyz: [item.x, item.y, item.z],
                yaw,
                acceptance_radius_m,
                max_speed_mps,
                dwell_s,
                pass_through,
            });
        }

        let current_index = cp.current_index.min(waypoints.len().saturating_sub(1));
        Ok(Self {
            task_id: if cp.task_id.trim().is_empty() {
                format!("wp-resumed-{}", std::process::id())
            } else {
                cp.task_id.trim().to_owned()
            },
            state: if cp.paused {
                enums::WaypointMissionState::PAUSED
            } else {
                enums::WaypointMissionState::PLANNING
            },
            loop_mode,
            loop_count: match loop_mode {
                enums::WaypointLoopMode::ONCE | enums::WaypointLoopMode::RETURN_HOME => 1,
                _ => cp.loop_count,
            },
            loop_interval_s: if cp.loop_interval_s.is_finite() && cp.loop_interval_s >= 0.0 {
                cp.loop_interval_s.clamp(0.0, 3600.0)
            } else {
                0.0
            },
            failure_policy,
            max_retries: cp.max_retries.min(10),
            default_radius_m,
            default_speed_mps,
            waypoints,
            home_xyz: cp.home_xyz,
            home_yaw: cp.home_yaw.filter(|y| y.is_finite()),
            current_index,
            reverse_leg: cp.reverse_leg,
            returning_home: cp.returning_home,
            current_loop: cp.current_loop,
            completed_waypoints: cp.completed_waypoints,
            skipped_waypoints: cp.skipped_waypoints,
            retry_count: 0,
            reached_in_cycle: cp.completed_waypoints > 0,
            dwell_deadline_s: None,
            loop_wait_deadline_s: None,
            reason: "resumed_from_checkpoint".to_owned(),
        })
    }

    pub fn is_active(&self) -> bool {
        matches!(
            self.state,
            enums::WaypointMissionState::PLANNING
                | enums::WaypointMissionState::EXECUTING
                | enums::WaypointMissionState::DWELLING
                | enums::WaypointMissionState::PAUSED
                | enums::WaypointMissionState::WAITING_NEXT_LOOP
        )
    }

    pub fn is_running(&self) -> bool {
        matches!(
            self.state,
            enums::WaypointMissionState::PLANNING
                | enums::WaypointMissionState::EXECUTING
                | enums::WaypointMissionState::DWELLING
                | enums::WaypointMissionState::WAITING_NEXT_LOOP
        )
    }

    fn cursor(&self) -> Cursor {
        Cursor {
            index: self.current_index,
            reverse_leg: self.reverse_leg,
            returning_home: self.returning_home,
            loop_index: self.current_loop,
        }
    }

    fn apply_cursor(&mut self, c: Cursor) {
        if c.loop_index != self.current_loop {
            self.reached_in_cycle = false;
        }
        self.current_index = c.index;
        self.reverse_leg = c.reverse_leg;
        self.returning_home = c.returning_home;
        self.current_loop = c.loop_index;
    }

    fn step_after(&self, cur: Cursor) -> StepAdvance {
        let n = self.waypoints.len();
        if n == 0 || cur.returning_home {
            return StepAdvance::Finished;
        }
        let end_of_cycle = |c: Cursor| -> StepAdvance {
            let next_loop = c.loop_index + 1;
            if self.loop_count > 0 && next_loop >= self.loop_count {
                return StepAdvance::Finished;
            }
            let next = Cursor {
                index: 0,
                reverse_leg: false,
                returning_home: false,
                loop_index: next_loop,
            };
            if self.loop_interval_s > 0.0 {
                StepAdvance::WaitNextLoop(next)
            } else {
                StepAdvance::Next(next)
            }
        };

        match self.loop_mode {
            enums::WaypointLoopMode::PING_PONG => {
                if !cur.reverse_leg {
                    if cur.index + 1 < n {
                        StepAdvance::Next(Cursor {
                            index: cur.index + 1,
                            ..cur
                        })
                    } else if n >= 2 {
                        StepAdvance::Next(Cursor {
                            index: n - 2,
                            reverse_leg: true,
                            ..cur
                        })
                    } else {
                        end_of_cycle(cur)
                    }
                } else if cur.index > 0 {
                    StepAdvance::Next(Cursor {
                        index: cur.index - 1,
                        ..cur
                    })
                } else {
                    end_of_cycle(cur)
                }
            }
            enums::WaypointLoopMode::RETURN_HOME => {
                if cur.index + 1 < n {
                    StepAdvance::Next(Cursor {
                        index: cur.index + 1,
                        ..cur
                    })
                } else {
                    StepAdvance::Next(Cursor {
                        index: n.saturating_sub(1),
                        reverse_leg: false,
                        returning_home: true,
                        loop_index: cur.loop_index,
                    })
                }
            }
            enums::WaypointLoopMode::LOOP => {
                if cur.index + 1 < n {
                    StepAdvance::Next(Cursor {
                        index: cur.index + 1,
                        ..cur
                    })
                } else {
                    end_of_cycle(cur)
                }
            }
            _ => {
                if cur.index + 1 < n {
                    StepAdvance::Next(Cursor {
                        index: cur.index + 1,
                        ..cur
                    })
                } else {
                    StepAdvance::Finished
                }
            }
        }
    }

    fn chunk_step_for(&self, cur: Cursor) -> Option<ChunkStep> {
        if cur.returning_home {
            return Some(ChunkStep {
                waypoint_index: self.waypoints.len(),
                is_home: true,
                id: "home".to_owned(),
                label: "起点返航".to_owned(),
                xyz: self.home_xyz,
                yaw: self.home_yaw,
                acceptance_radius_m: self.default_radius_m,
                max_speed_mps: self.default_speed_mps,
                dwell_s: 0.0,
                pass_through: false,
                reverse_leg: false,
                loop_index: cur.loop_index,
            });
        }
        let wp = self.waypoints.get(cur.index)?;
        Some(ChunkStep {
            waypoint_index: cur.index,
            is_home: false,
            id: wp.id.clone(),
            label: wp.label.clone(),
            xyz: wp.xyz,
            yaw: wp.yaw,
            acceptance_radius_m: wp.acceptance_radius_m,
            max_speed_mps: wp.max_speed_mps,
            dwell_s: wp.dwell_s,
            pass_through: wp.pass_through,
            reverse_leg: cur.reverse_leg,
            loop_index: cur.loop_index,
        })
    }

    /// Collect the next continuous through-waypoint chunk starting at the current cursor,
    /// ending at the first stop-point (dwell, yaw alignment, non-pass-through, end-of-mission,
    /// loop-interval boundary, or `MAX_CHUNK_WAYPOINTS`).
    pub fn build_next_chunk(&self) -> Vec<ChunkStep> {
        let mut out = Vec::new();
        let mut cur = self.cursor();
        let mut visited_in_chunk: Vec<(usize, bool)> = Vec::new();
        while out.len() < MAX_CHUNK_WAYPOINTS {
            let Some(mut step) = self.chunk_step_for(cur) else {
                break;
            };
            let adv = self.step_after(cur);
            let is_boundary = matches!(adv, StepAdvance::Finished | StepAdvance::WaitNextLoop(_));
            // Prevent wrapping onto the exact same (index, direction) inside one stitched plan.
            let next_wraps_same = match adv {
                StepAdvance::Next(nc) => {
                    !nc.returning_home
                        && visited_in_chunk.contains(&(nc.index, nc.reverse_leg))
                }
                _ => false,
            };
            let must_stop = !step.pass_through
                || step.dwell_s > 0.0
                || step.yaw.is_some()
                || is_boundary
                || next_wraps_same
                || out.len() + 1 >= MAX_CHUNK_WAYPOINTS;
            if must_stop {
                step.pass_through = false;
            }
            if !cur.returning_home {
                visited_in_chunk.push((cur.index, cur.reverse_leg));
            }
            out.push(step);
            if must_stop {
                break;
            }
            match adv {
                StepAdvance::Next(nc) => cur = nc,
                _ => break,
            }
        }
        out
    }

    /// Advance cursor when the robot smoothly glides past an intermediate via-point.
    pub fn on_via_passed(&mut self, step: &ChunkStep, next_planned: Option<&ChunkStep>) {
        if !self.is_running() {
            return;
        }
        self.completed_waypoints += 1;
        self.retry_count = 0;
        self.reached_in_cycle = true;
        self.reason = format!("passed:{}", step.id);
        if let Some(next_step) = next_planned {
            self.apply_cursor(Cursor {
                index: next_step.waypoint_index,
                reverse_leg: next_step.reverse_leg,
                returning_home: next_step.is_home,
                loop_index: next_step.loop_index,
            });
            return;
        }
        let step_cur = Cursor {
            index: step.waypoint_index,
            reverse_leg: step.reverse_leg,
            returning_home: step.is_home,
            loop_index: step.loop_index,
        };
        if let StepAdvance::Next(next) = self.step_after(step_cur) {
            self.apply_cursor(next);
        }
    }

    /// Record intermediate waypoints skipped inline by the chain planner while keeping
    /// the mission cursor pinned to the first planned milestone (not past unreached ones).
    pub fn record_inline_skips(
        &mut self,
        skipped_steps: &[ChunkStep],
        first_planned: Option<&ChunkStep>,
    ) {
        if skipped_steps.is_empty() {
            return;
        }
        for s in skipped_steps {
            self.skipped_waypoints += 1;
            self.reason = format!("skipped:{}", s.id);
        }
        if let Some(first) = first_planned {
            self.apply_cursor(Cursor {
                index: first.waypoint_index,
                reverse_leg: first.reverse_leg,
                returning_home: first.is_home,
                loop_index: first.loop_index,
            });
        } else if let Some(last) = skipped_steps.last() {
            let last_cur = Cursor {
                index: last.waypoint_index,
                reverse_leg: last.reverse_leg,
                returning_home: last.is_home,
                loop_index: last.loop_index,
            };
            if let StepAdvance::Next(next) = self.step_after(last_cur) {
                self.apply_cursor(next);
            }
        }
    }

    /// Handle arrival at the terminal stop-point of the current chunk.
    pub fn on_terminal_reached(&mut self, terminal: &ChunkStep, mono_s: f64) -> MissionAction {
        if !self.is_running() {
            return MissionAction::None;
        }
        self.completed_waypoints += 1;
        self.retry_count = 0;
        self.reached_in_cycle = true;
        // Sync cursor to the terminal step so dwell / advance is exact even if intermediate
        // via-points were crossed quickly.
        self.current_index = terminal.waypoint_index.min(self.waypoints.len().saturating_sub(1));
        self.reverse_leg = terminal.reverse_leg;
        self.returning_home = terminal.is_home;
        self.current_loop = terminal.loop_index;

        if terminal.dwell_s > 0.0 {
            self.state = enums::WaypointMissionState::DWELLING;
            self.dwell_deadline_s = Some(mono_s + terminal.dwell_s);
            self.reason = format!("dwelling:{}", terminal.id);
            return MissionAction::None;
        }
        self.advance_after_current(mono_s, false)
    }

    /// Handle failure of the current leg/chunk (planning or execution).
    pub fn on_leg_failed(&mut self, reason: &str, mono_s: f64) -> MissionAction {
        if !self.is_running() {
            return MissionAction::None;
        }
        if self.retry_count < self.max_retries
            && matches!(
                self.failure_policy,
                enums::WaypointFailurePolicy::RETRY | enums::WaypointFailurePolicy::SKIP
            )
        {
            self.retry_count += 1;
            self.state = enums::WaypointMissionState::PLANNING;
            self.reason = format!("retry_{}:{reason}", self.retry_count);
            return MissionAction::DispatchChunk {
                continue_motion: false,
            };
        }
        if self.failure_policy == enums::WaypointFailurePolicy::SKIP && !self.returning_home {
            self.skipped_waypoints += 1;
            self.retry_count = 0;
            self.reason = format!("skipped_on_fail:{reason}");
            return self.advance_after_current(mono_s, false);
        }
        self.state = enums::WaypointMissionState::FAILED;
        self.dwell_deadline_s = None;
        self.loop_wait_deadline_s = None;
        self.reason = reason.to_owned();
        MissionAction::Failed(reason.to_owned())
    }

    pub fn tick(&mut self, mono_s: f64) -> MissionAction {
        if self.state == enums::WaypointMissionState::DWELLING {
            if self.dwell_deadline_s.is_some_and(|dl| mono_s >= dl) {
                self.dwell_deadline_s = None;
                return self.advance_after_current(mono_s, false);
            }
        } else if self.state == enums::WaypointMissionState::WAITING_NEXT_LOOP {
            if self.loop_wait_deadline_s.is_some_and(|dl| mono_s >= dl) {
                self.loop_wait_deadline_s = None;
                self.state = enums::WaypointMissionState::PLANNING;
                self.reason = format!("loop_{}_started", self.current_loop + 1);
                return MissionAction::DispatchChunk {
                    continue_motion: false,
                };
            }
        }
        MissionAction::None
    }

    pub fn append_waypoints(&mut self, items: &[msg::WaypointItem]) -> Result<MissionAction, String> {
        if !self.is_active() {
            return Err("waypoint_mission_not_active".to_owned());
        }
        if items.is_empty() {
            return Err("waypoints_empty".to_owned());
        }
        if self.waypoints.len() + items.len() > MAX_WAYPOINTS {
            return Err(format!("too_many_waypoints:max_{MAX_WAYPOINTS}"));
        }
        let base_idx = self.waypoints.len();
        let mut new_wps = Vec::with_capacity(items.len());
        for (i, item) in items.iter().enumerate() {
            new_wps.push(WaypointSpec::from_msg(
                item,
                base_idx + i,
                self.default_radius_m,
                self.default_speed_mps,
            )?);
        }
        self.waypoints.extend(new_wps);
        self.reason = format!("appended_{}_waypoints", items.len());
        // If actively moving on a forward leg, seamlessly extend the stitched path via continue_motion.
        if self.state == enums::WaypointMissionState::EXECUTING && !self.returning_home && !self.reverse_leg {
            Ok(MissionAction::DispatchChunk {
                continue_motion: true,
            })
        } else {
            Ok(MissionAction::None)
        }
    }

    pub fn skip_current(&mut self, reason: &str, mono_s: f64) -> Result<MissionAction, String> {
        if !self.is_active() {
            return Err("waypoint_mission_not_active".to_owned());
        }
        self.dwell_deadline_s = None;
        self.loop_wait_deadline_s = None;
        self.retry_count = 0;
        self.skipped_waypoints += 1;
        let was_paused = self.state == enums::WaypointMissionState::PAUSED;
        let was_executing = self.state == enums::WaypointMissionState::EXECUTING;
        self.reason = if reason.trim().is_empty() {
            "operator_skipped".to_owned()
        } else {
            format!("skipped:{}", reason.trim())
        };
        let action = self.advance_after_current(mono_s, was_executing);
        if was_paused && matches!(action, MissionAction::DispatchChunk { .. }) {
            self.state = enums::WaypointMissionState::PAUSED;
            return Ok(MissionAction::None);
        }
        Ok(action)
    }

    pub fn jump_to(&mut self, target_index: usize, reason: &str) -> Result<MissionAction, String> {
        if !self.is_active() {
            return Err("waypoint_mission_not_active".to_owned());
        }
        if target_index >= self.waypoints.len() {
            return Err(format!(
                "target_index_out_of_range:{target_index}>={}",
                self.waypoints.len()
            ));
        }
        self.dwell_deadline_s = None;
        self.loop_wait_deadline_s = None;
        self.retry_count = 0;
        self.current_index = target_index;
        self.reverse_leg = false;
        self.returning_home = false;
        self.reason = if reason.trim().is_empty() {
            format!("jumped_to_{target_index}")
        } else {
            reason.trim().to_owned()
        };
        if self.state == enums::WaypointMissionState::PAUSED {
            Ok(MissionAction::None)
        } else {
            let cont = self.state == enums::WaypointMissionState::EXECUTING;
            self.state = enums::WaypointMissionState::PLANNING;
            Ok(MissionAction::DispatchChunk {
                continue_motion: cont,
            })
        }
    }

    pub fn pause(&mut self, reason: &str) -> Result<(), String> {
        if !self.is_running() {
            return Err("waypoint_mission_not_running".to_owned());
        }
        self.dwell_deadline_s = None;
        self.loop_wait_deadline_s = None;
        self.state = enums::WaypointMissionState::PAUSED;
        self.reason = if reason.trim().is_empty() {
            "paused".to_owned()
        } else {
            reason.trim().to_owned()
        };
        Ok(())
    }

    pub fn resume(&mut self, reason: &str) -> Result<MissionAction, String> {
        if self.state != enums::WaypointMissionState::PAUSED {
            return Err("waypoint_mission_not_paused".to_owned());
        }
        self.state = enums::WaypointMissionState::PLANNING;
        self.reason = if reason.trim().is_empty() {
            "resumed".to_owned()
        } else {
            reason.trim().to_owned()
        };
        Ok(MissionAction::DispatchChunk {
            continue_motion: false,
        })
    }

    pub fn cancel(&mut self, reason: &str) {
        self.dwell_deadline_s = None;
        self.loop_wait_deadline_s = None;
        self.state = enums::WaypointMissionState::CANCELLED;
        self.reason = if reason.trim().is_empty() {
            "cancelled".to_owned()
        } else {
            reason.trim().to_owned()
        };
    }

    fn advance_after_current(&mut self, mono_s: f64, continue_motion: bool) -> MissionAction {
        let cur = self.cursor();
        match self.step_after(cur) {
            StepAdvance::Next(next) => {
                if next.loop_index != cur.loop_index && !self.reached_in_cycle {
                    self.state = enums::WaypointMissionState::FAILED;
                    self.reason = "all_waypoints_unreachable".to_owned();
                    return MissionAction::Failed(self.reason.clone());
                }
                self.apply_cursor(next);
                self.state = enums::WaypointMissionState::PLANNING;
                MissionAction::DispatchChunk { continue_motion }
            }
            StepAdvance::WaitNextLoop(next) => {
                if !self.reached_in_cycle {
                    self.state = enums::WaypointMissionState::FAILED;
                    self.reason = "all_waypoints_unreachable".to_owned();
                    return MissionAction::Failed(self.reason.clone());
                }
                self.apply_cursor(next);
                self.state = enums::WaypointMissionState::WAITING_NEXT_LOOP;
                self.loop_wait_deadline_s = Some(mono_s + self.loop_interval_s);
                self.reason = "waiting_next_loop".to_owned();
                MissionAction::None
            }
            StepAdvance::Finished => {
                self.state = enums::WaypointMissionState::SUCCEEDED;
                self.dwell_deadline_s = None;
                self.loop_wait_deadline_s = None;
                self.reason = "mission_complete".to_owned();
                MissionAction::Finished
            }
        }
    }

    /// Estimate remaining 3D distance in meters from `robot_pos` through remaining points of this pass.
    pub fn remaining_distance_m(&self, robot_pos: Option<[f64; 3]>) -> f64 {
        if !self.is_active() || self.waypoints.is_empty() {
            return 0.0;
        }
        let mut total = 0.0;
        let mut prev = robot_pos;
        let mut cur = self.cursor();
        for _ in 0..=self.waypoints.len() {
            let Some(step) = self.chunk_step_for(cur) else {
                break;
            };
            if let Some(p) = prev {
                let dx = step.xyz[0] - p[0];
                let dy = step.xyz[1] - p[1];
                let dz = step.xyz[2] - p[2];
                total += (dx * dx + dy * dy + dz * dz).sqrt();
            }
            prev = Some(step.xyz);
            match self.step_after(cur) {
                StepAdvance::Next(nc) if nc.loop_index == cur.loop_index => cur = nc,
                _ => break,
            }
        }
        total
    }

    pub fn status_msg(&self, frame_id: &str, robot_pos: Option<[f64; 3]>, mono_s: f64) -> msg::WaypointMissionStatus {
        let (cur_id, cur_label) = if self.returning_home {
            ("home".to_owned(), "起点返航".to_owned())
        } else if let Some(wp) = self.waypoints.get(self.current_index) {
            (wp.id.clone(), wp.label.clone())
        } else {
            (String::new(), String::new())
        };
        let dwell_remaining_s = self
            .dwell_deadline_s
            .map(|dl| (dl - mono_s).max(0.0))
            .unwrap_or(0.0);
        msg::WaypointMissionStatus {
            header: now_header(frame_id),
            task_id: self.task_id.clone(),
            state: self.state,
            loop_mode: self.loop_mode,
            current_index: self.current_index as u32,
            waypoint_count: self.waypoints.len() as u32,
            completed_waypoints: self.completed_waypoints,
            skipped_waypoints: self.skipped_waypoints,
            current_loop: self.current_loop,
            loop_count: self.loop_count,
            reverse_leg: self.reverse_leg,
            returning_home: self.returning_home,
            remaining_distance_m: self.remaining_distance_m(robot_pos),
            dwell_remaining_s,
            current_waypoint_id: cur_id,
            current_waypoint_label: cur_label,
            reason: self.reason.clone(),
            waypoints: self.waypoints.iter().map(WaypointSpec::to_msg).collect(),
        }
    }

    pub fn summary_json(&self, robot_pos: Option<[f64; 3]>, mono_s: f64) -> serde_json::Value {
        let state_name = mission_state_name(self.state);
        let loop_mode_name = loop_mode_name(self.loop_mode);
        let dwell_remaining_s = self
            .dwell_deadline_s
            .map(|dl| (dl - mono_s).max(0.0))
            .unwrap_or(0.0);
        serde_json::json!({
            "active": self.is_active(),
            "task_id": self.task_id,
            "state": state_name,
            "state_code": self.state,
            "loop_mode": loop_mode_name,
            "current_index": self.current_index,
            "waypoint_count": self.waypoints.len(),
            "completed_waypoints": self.completed_waypoints,
            "skipped_waypoints": self.skipped_waypoints,
            "current_loop": self.current_loop,
            "loop_count": self.loop_count,
            "reverse_leg": self.reverse_leg,
            "returning_home": self.returning_home,
            "remaining_distance_m": self.remaining_distance_m(robot_pos),
            "dwell_remaining_s": dwell_remaining_s,
            "reason": self.reason,
        })
    }
}

pub fn mission_state_name(state: i32) -> &'static str {
    match state {
        enums::WaypointMissionState::PLANNING => "PLANNING",
        enums::WaypointMissionState::EXECUTING => "EXECUTING",
        enums::WaypointMissionState::DWELLING => "DWELLING",
        enums::WaypointMissionState::PAUSED => "PAUSED",
        enums::WaypointMissionState::WAITING_NEXT_LOOP => "WAITING_NEXT_LOOP",
        enums::WaypointMissionState::SUCCEEDED => "SUCCEEDED",
        enums::WaypointMissionState::FAILED => "FAILED",
        enums::WaypointMissionState::CANCELLED => "CANCELLED",
        _ => "IDLE",
    }
}

pub fn loop_mode_name(mode: i32) -> &'static str {
    match mode {
        enums::WaypointLoopMode::LOOP => "loop",
        enums::WaypointLoopMode::PING_PONG => "ping_pong",
        enums::WaypointLoopMode::RETURN_HOME => "return_home",
        _ => "once",
    }
}

pub fn failure_policy_name(policy: i32) -> &'static str {
    match policy {
        enums::WaypointFailurePolicy::SKIP => "skip",
        enums::WaypointFailurePolicy::RETRY => "retry",
        _ => "stop",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mk_wp(id: &str, x: f64, y: f64, z: f64, pass_through: bool, dwell_s: f64) -> msg::WaypointItem {
        msg::WaypointItem {
            id: id.to_owned(),
            label: id.to_owned(),
            pose: msg::Pose {
                position: msg::Point { x, y, z },
                orientation: msg::Quaternion::default(),
            },
            has_yaw: false,
            acceptance_radius_m: 0.4,
            max_speed_mps: 0.0,
            dwell_s,
            pass_through,
        }
    }

    fn mk_req(loop_mode: i32, loop_count: u32, wps: Vec<msg::WaypointItem>) -> msg::WaypointMissionRequest {
        msg::WaypointMissionRequest {
            task_id: "m1".to_owned(),
            kind: enums::WaypointCommandKind::START,
            loop_mode,
            loop_count,
            failure_policy: enums::WaypointFailurePolicy::STOP,
            waypoints: wps,
            ..Default::default()
        }
    }

    #[test]
    fn continuous_chunk_groups_via_points_until_stop() {
        let req = mk_req(
            enums::WaypointLoopMode::ONCE,
            1,
            vec![
                mk_wp("p1", 2.0, 0.0, 0.4, true, 0.0),
                mk_wp("p2", 4.0, 1.0, 0.4, true, 0.0),
                mk_wp("p3", 6.0, 1.0, 0.4, true, 3.0), // dwell forces stop
                mk_wp("p4", 8.0, 0.0, 0.4, true, 0.0),
            ],
        );
        let mut m = WaypointMission::start_from_request(&req, ([0.0, 0.0, 0.4], 0.0), 0.35).unwrap();
        let c1 = m.build_next_chunk();
        assert_eq!(c1.len(), 3);
        assert!(c1[0].pass_through);
        assert!(c1[1].pass_through);
        assert!(!c1[2].pass_through);
        assert_eq!(c1[2].id, "p3");

        // Gliding through p1, p2 advances cursor without stopping.
        m.state = enums::WaypointMissionState::EXECUTING;
        m.on_via_passed(&c1[0], Some(&c1[1]));
        assert_eq!(m.current_index, 1);
        m.on_via_passed(&c1[1], Some(&c1[2]));
        assert_eq!(m.current_index, 2);

        // Reaching p3 starts 3s dwell.
        assert_eq!(m.on_terminal_reached(&c1[2], 10.0), MissionAction::None);
        assert_eq!(m.state, enums::WaypointMissionState::DWELLING);
        assert_eq!(m.tick(12.5), MissionAction::None);
        assert_eq!(
            m.tick(13.1),
            MissionAction::DispatchChunk { continue_motion: false }
        );
        assert_eq!(m.current_index, 3);
        let c2 = m.build_next_chunk();
        assert_eq!(c2.len(), 1);
        assert_eq!(c2[0].id, "p4");
        assert_eq!(m.on_terminal_reached(&c2[0], 20.0), MissionAction::Finished);
        assert_eq!(m.state, enums::WaypointMissionState::SUCCEEDED);
    }

    #[test]
    fn ping_pong_and_return_home_sequences() {
        let wps = vec![
            mk_wp("a", 2.0, 0.0, 0.4, false, 0.0),
            mk_wp("b", 4.0, 0.0, 0.4, false, 0.0),
            mk_wp("c", 6.0, 0.0, 0.4, false, 0.0),
        ];
        // Ping-pong 1 cycle: a -> b -> c -> b -> a
        let mut pp = WaypointMission::start_from_request(
            &mk_req(enums::WaypointLoopMode::PING_PONG, 1, wps.clone()),
            ([0.0, 0.0, 0.4], 0.0),
            0.35,
        )
        .unwrap();
        let mut visited = Vec::new();
        loop {
            let chunk = pp.build_next_chunk();
            assert_eq!(chunk.len(), 1);
            visited.push((chunk[0].id.clone(), chunk[0].reverse_leg));
            pp.state = enums::WaypointMissionState::EXECUTING;
            if pp.on_terminal_reached(&chunk[0], 1.0) == MissionAction::Finished {
                break;
            }
        }
        assert_eq!(
            visited,
            vec![
                ("a".into(), false),
                ("b".into(), false),
                ("c".into(), false),
                ("b".into(), true),
                ("a".into(), true),
            ]
        );

        // Return home: a -> b -> c -> home
        let mut rh = WaypointMission::start_from_request(
            &mk_req(enums::WaypointLoopMode::RETURN_HOME, 1, wps),
            ([0.5, -0.5, 0.4], 0.2),
            0.35,
        )
        .unwrap();
        let mut rh_ids = Vec::new();
        loop {
            let chunk = rh.build_next_chunk();
            rh_ids.push((chunk[0].id.clone(), chunk[0].is_home));
            rh.state = enums::WaypointMissionState::EXECUTING;
            if rh.on_terminal_reached(&chunk[0], 1.0) == MissionAction::Finished {
                break;
            }
        }
        assert_eq!(
            rh_ids,
            vec![
                ("a".into(), false),
                ("b".into(), false),
                ("c".into(), false),
                ("home".into(), true),
            ]
        );
    }

    #[test]
    fn skip_policy_guards_against_all_unreachable_infinite_loop() {
        let mut req = mk_req(
            enums::WaypointLoopMode::LOOP,
            0, // infinite loop
            vec![
                mk_wp("a", 2.0, 0.0, 0.4, false, 0.0),
                mk_wp("b", 4.0, 0.0, 0.4, false, 0.0),
            ],
        );
        req.failure_policy = enums::WaypointFailurePolicy::SKIP;
        let mut m = WaypointMission::start_from_request(&req, ([0.0, 0.0, 0.4], 0.0), 0.35).unwrap();
        assert_eq!(
            m.on_leg_failed("goal_unreachable", 1.0),
            MissionAction::DispatchChunk { continue_motion: false }
        );
        assert_eq!(m.current_index, 1);
        assert_eq!(
            m.on_leg_failed("goal_unreachable", 2.0),
            MissionAction::Failed("all_waypoints_unreachable".to_owned())
        );
        assert_eq!(m.state, enums::WaypointMissionState::FAILED);
    }

    #[test]
    fn dynamic_append_skip_and_jump_preserve_mission_state() {
        let req = mk_req(
            enums::WaypointLoopMode::ONCE,
            1,
            vec![
                mk_wp("p1", 2.0, 0.0, 0.4, true, 0.0),
                mk_wp("p2", 4.0, 0.0, 0.4, true, 0.0),
            ],
        );
        let mut m = WaypointMission::start_from_request(&req, ([0.0, 0.0, 0.4], 0.0), 0.35).unwrap();
        m.state = enums::WaypointMissionState::EXECUTING;

        // Append p3 mid-flight -> requests seamless continue_motion extension.
        assert_eq!(
            m.append_waypoints(&[mk_wp("p3", 6.0, 0.0, 0.4, true, 0.0)]).unwrap(),
            MissionAction::DispatchChunk { continue_motion: true }
        );
        assert_eq!(m.waypoints.len(), 3);

        // Skip p1 -> advances to p2 seamlessly.
        assert_eq!(
            m.skip_current("blocked", 5.0).unwrap(),
            MissionAction::DispatchChunk { continue_motion: true }
        );
        assert_eq!(m.current_index, 1);
        assert_eq!(m.skipped_waypoints, 1);

        // Jump to p3 -> index 2.
        assert_eq!(
            m.jump_to(2, "urgent").unwrap(),
            MissionAction::DispatchChunk { continue_motion: false }
        );
        assert_eq!(m.current_index, 2);
    }

    // Inline skip of a middle waypoint [p0, p1_blocked, p2] must keep cursor at p0,
    // then advance directly from p0 to p2 without regressing onto skipped p1.
    #[test]
    fn inline_skip_middle_preserves_cursor_order() {
        let mut req = mk_req(
            enums::WaypointLoopMode::ONCE,
            1,
            vec![
                mk_wp("p0", 2.0, 0.0, 0.4, true, 0.0),
                mk_wp("p1", 4.0, 0.0, 0.4, true, 0.0),
                mk_wp("p2", 6.0, 0.0, 0.4, false, 0.0),
            ],
        );
        req.failure_policy = enums::WaypointFailurePolicy::SKIP;
        let mut m = WaypointMission::start_from_request(&req, ([0.0, 0.0, 0.4], 0.0), 0.35).unwrap();
        let chunk = m.build_next_chunk();
        assert_eq!(chunk.len(), 3);
        m.state = enums::WaypointMissionState::EXECUTING;

        m.record_inline_skips(&[chunk[1].clone()], Some(&chunk[0]));
        assert_eq!(m.skipped_waypoints, 1);
        assert_eq!(m.current_index, 0, "cursor must stay on unreached p0");

        m.on_via_passed(&chunk[0], Some(&chunk[2]));
        assert_eq!(m.completed_waypoints, 1);
        assert_eq!(m.current_index, 2, "cursor must jump past skipped p1 to p2");
    }

    #[test]
    fn optimize_order_improves_crossed_waypoints() {
        // Scrambled order on a square: (10,0) -> (0,0) -> (10,10) -> (0,10) from origin.
        let pts = [
            [10.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [10.0, 10.0, 0.0],
            [1.0, 10.0, 0.0],
        ];
        let ord = optimize_waypoint_order([0.0, 0.0, 0.0], &pts, false);
        assert_eq!(ord[0], 1); // nearest to origin first
        let mut sorted_cost = order_dist_3d([0.0, 0.0, 0.0], pts[ord[0]]);
        for w in ord.windows(2) {
            sorted_cost += order_dist_3d(pts[w[0]], pts[w[1]]);
        }
        assert!(sorted_cost < 31.0, "expected short tour, got {sorted_cost:.2}");
    }

    #[test]
    fn final_waypoint_dwell_completes_before_finish_or_next_loop() {
        // 1. ONCE mode: last point has dwell_s = 4.0 -> must dwell first, then finish.
        let req_once = mk_req(
            enums::WaypointLoopMode::ONCE,
            1,
            vec![
                mk_wp("p1", 2.0, 0.0, 0.4, true, 0.0),
                mk_wp("p2", 4.0, 0.0, 0.4, false, 4.0),
            ],
        );
        let mut m_once =
            WaypointMission::start_from_request(&req_once, ([0.0, 0.0, 0.4], 0.0), 0.35).unwrap();
        let c1 = m_once.build_next_chunk();
        assert_eq!(c1.len(), 2);
        assert!(!c1[1].pass_through);
        assert!((c1[1].dwell_s - 4.0).abs() < 1e-9);

        m_once.state = enums::WaypointMissionState::EXECUTING;
        assert_eq!(m_once.on_terminal_reached(&c1[1], 10.0), MissionAction::None);
        assert_eq!(m_once.state, enums::WaypointMissionState::DWELLING);
        assert!(m_once.is_active());
        assert_eq!(m_once.tick(13.9), MissionAction::None);
        assert_eq!(m_once.state, enums::WaypointMissionState::DWELLING);
        assert_eq!(m_once.tick(14.0), MissionAction::Finished);
        assert_eq!(m_once.state, enums::WaypointMissionState::SUCCEEDED);

        // 2. LOOP mode (2 cycles): last point dwell_s = 3.0 -> dwells before starting loop 1.
        let req_loop = mk_req(
            enums::WaypointLoopMode::LOOP,
            2,
            vec![
                mk_wp("p1", 2.0, 0.0, 0.4, false, 0.0),
                mk_wp("p2", 4.0, 0.0, 0.4, false, 3.0),
            ],
        );
        let mut m_loop =
            WaypointMission::start_from_request(&req_loop, ([0.0, 0.0, 0.4], 0.0), 0.35).unwrap();
        let l1 = m_loop.build_next_chunk();
        m_loop.state = enums::WaypointMissionState::EXECUTING;
        assert_eq!(
            m_loop.on_terminal_reached(&l1[0], 1.0),
            MissionAction::DispatchChunk {
                continue_motion: false
            }
        );
        let l2 = m_loop.build_next_chunk();
        assert_eq!(l2[0].id, "p2");
        m_loop.state = enums::WaypointMissionState::EXECUTING;
        assert_eq!(m_loop.on_terminal_reached(&l2[0], 5.0), MissionAction::None);
        assert_eq!(m_loop.state, enums::WaypointMissionState::DWELLING);
        assert_eq!(m_loop.current_loop, 0);
        assert_eq!(m_loop.tick(7.5), MissionAction::None);
        assert_eq!(
            m_loop.tick(8.1),
            MissionAction::DispatchChunk {
                continue_motion: false
            }
        );
        assert_eq!(m_loop.current_loop, 1);
        assert_eq!(m_loop.current_index, 0);
    }

    #[test]
    fn waypoint_checkpoint_atomic_roundtrip_and_resume_index() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_wp_cp_test_{}_{}",
            std::process::id(),
            CHECKPOINT_TMP_SEQ.fetch_add(1, Ordering::Relaxed)
        ));
        let cp_path = waypoint_checkpoint_path(&dir);

        let req = mk_req(
            enums::WaypointLoopMode::PING_PONG,
            0, // infinite
            vec![
                mk_wp("a", 1.0, 0.0, 0.4, true, 0.0),
                mk_wp("b", 3.0, 1.0, 0.4, false, 2.0),
                mk_wp("c", 5.0, 2.0, 0.4, false, 5.0),
            ],
        );
        let mut m =
            WaypointMission::start_from_request(&req, ([0.0, 0.0, 0.4], 0.5), 0.35).unwrap();
        m.state = enums::WaypointMissionState::EXECUTING;
        m.current_index = 1;
        m.current_loop = 2;
        m.pause("client_disconnect_pause").unwrap();

        let cp = m.to_checkpoint("warehouse_1", "pause", 1234.5);
        save_waypoint_checkpoint_atomic(&cp_path, &cp).unwrap();

        let loaded = load_waypoint_checkpoint(&cp_path)
            .unwrap()
            .expect("checkpoint should exist");
        assert_eq!(loaded.task_id, "m1");
        assert_eq!(loaded.map_name, "warehouse_1");
        assert_eq!(loaded.waypoints.len(), 3);
        assert_eq!(loaded.current_index, 1);
        assert_eq!(loaded.current_loop, 2);
        assert_eq!(loaded.loop_mode, "ping_pong");
        assert_eq!(loaded.loop_count, 0);
        assert!(loaded.paused);
        assert!(loaded.resumable);
        assert_eq!(loaded.disconnect_policy, "pause");

        let restored = WaypointMission::from_checkpoint(&loaded, 0.35).unwrap();
        assert_eq!(restored.task_id, "m1");
        assert_eq!(restored.current_index, 1);
        assert_eq!(restored.current_loop, 2);
        assert_eq!(restored.loop_mode, enums::WaypointLoopMode::PING_PONG);
        assert_eq!(restored.state, enums::WaypointMissionState::PAUSED);

        // Also verify START with target_index > 0 resumes directly at that waypoint index.
        let mut start_at_2 = mk_req(
            enums::WaypointLoopMode::LOOP,
            3,
            vec![
                mk_wp("a", 1.0, 0.0, 0.4, false, 0.0),
                mk_wp("b", 3.0, 1.0, 0.4, false, 0.0),
                mk_wp("c", 5.0, 2.0, 0.4, false, 0.0),
            ],
        );
        start_at_2.target_index = 2;
        let resumed_start =
            WaypointMission::start_from_request(&start_at_2, ([0.0, 0.0, 0.4], 0.0), 0.35).unwrap();
        assert_eq!(resumed_start.current_index, 2);
        assert_eq!(resumed_start.build_next_chunk()[0].id, "c");

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn resume_checkpoint_preserves_home_and_leg_direction() {
        let mut req = mk_req(
            enums::WaypointLoopMode::PING_PONG,
            2,
            vec![
                mk_wp("a", 1.0, 0.0, 3.5, false, 0.0),
                mk_wp("b", 4.0, 0.0, 3.5, false, 0.0),
                mk_wp("c", 7.0, 0.0, 3.5, false, 0.0),
            ],
        );
        req.target_index = 1;
        req.reason = encode_resume_checkpoint_reason(
            "operator_resume_checkpoint",
            [1.5, -2.0, 3.5],
            Some(0.75),
            true,
            true,
        );
        let m =
            WaypointMission::start_from_request(&req, ([9.0, 9.0, 0.0], -1.0), 0.35).unwrap();
        assert_eq!(m.home_xyz, [1.5, -2.0, 3.5]);
        assert_eq!(m.home_yaw, Some(0.75));
        assert!(m.reverse_leg);
        assert!(m.returning_home);
        assert_eq!(m.reason, "operator_resume_checkpoint");
    }
}
