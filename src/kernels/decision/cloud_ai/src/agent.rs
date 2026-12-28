//! Pure-Rust bounded ReAct tool-calling navigation & inspection agent runtime.
//!
//! Calls `doso-voice-gateway` with `X-Voice-Purpose: nav_plan` for planning and
//! `X-Voice-Purpose: vision` for live camera VLM inspection, executing robot actions
//! directly through `RobotToolExecutor` with zero Python runtime or IPC overhead.

use std::collections::{HashMap, VecDeque};
use std::future::Future;
use std::pin::Pin;
use std::sync::Arc;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use parking_lot::RwLock;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use tokio_util::sync::CancellationToken;
use tracing::{info, warn};

use crate::client::{
    multimodal_user_message, ChatRequest, DosoGatewayClient, DEFAULT_NAV_PURPOSE,
    DEFAULT_VISION_PURPOSE,
};

pub type BoxFuture<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

const MAX_RETAINED_RUNS: usize = 32;
const DEFAULT_MAX_TURNS: usize = 8;

const SYSTEM_PROMPT: &str = "\
你是灵途（LingTu）具身四足机器人导航与巡检决策大脑。\
你可以调用工具查看机器人当前状态、地图兴趣点（POI）、搜索室外真实地点/商铺、规划步行路线、下发室内外连续导航/循环巡逻/往返/返航任务、跳过阻塞点、停止运动、开启视觉跟随、自主探索或调用摄像头视觉检查。\
规则：\
1. 涉及室内已建图地点名称（如厨房、门口、充电桩）时，先调用 list_pois 查询坐标，再调用 navigate_to_poi、navigate_to_pose 或 navigate_waypoints。\
2. 涉及室外街区、店铺、大厦、驿站等外部地点时，先调用 search_place 查询经纬度，再按需调用 plan_walking_route 查看路线或 navigate_geo_route 直接沿步行路线导航。\
3. 用户要求依次去多个地点、途经多点、循环巡逻、往返或最后返回起点时，直接调用 navigate_waypoints 一次下发完整多点任务。\
4. 若急停已触发或用户要求停止，立即调用 stop_robot 并如实反馈。\
5. 需要看清前方环境或确认物体状态时，调用 inspect_camera。\
6. 回复简洁直白，不编造未执行的物理动作。";

/// Native Rust robot capability boundary wired directly onto `GatewayState`.
pub trait RobotToolExecutor: Send + Sync + 'static {
    fn robot_status(&self) -> Value;
    fn list_pois(&self) -> Value;
    fn navigate_to_pose(&self, x: f64, y: f64, yaw: Option<f64>) -> BoxFuture<'_, Result<Value, String>>;
    fn navigate_to_poi(&self, name: &str) -> BoxFuture<'_, Result<Value, String>>;
    fn navigate_waypoints(&self, _args: Value) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async { Err("navigate_waypoints unsupported".to_owned()) })
    }
    fn skip_current_waypoint(&self, _reason: &str) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async { Err("skip_current_waypoint unsupported".to_owned()) })
    }
    fn waypoint_mission_status(&self) -> Value {
        json!({"active": false})
    }
    fn stop_robot(&self, reason: &str) -> BoxFuture<'_, Result<Value, String>>;
    fn start_follow(&self, target: &str) -> BoxFuture<'_, Result<Value, String>>;
    fn stop_follow(&self, reason: &str) -> BoxFuture<'_, Result<Value, String>>;
    fn start_exploration(&self) -> BoxFuture<'_, Result<Value, String>>;
    fn stop_exploration(&self, reason: &str) -> BoxFuture<'_, Result<Value, String>>;
    fn posture_command(&self, posture: &str) -> BoxFuture<'_, Result<Value, String>>;
    fn capture_camera_jpeg(&self) -> BoxFuture<'_, Option<Vec<u8>>>;
    fn search_place(&self, keywords: &str, city: &str) -> BoxFuture<'_, Result<Value, String>> {
        let kw = keywords.to_owned();
        let c = city.to_owned();
        Box::pin(async move {
            let resp = crate::geo::search_pois(&crate::geo::PoiSearchRequest {
                keywords: kw,
                city: c,
                location_gcj02: None,
                bounds_gcj02: None,
                limit: 6,
            })
            .await;
            serde_json::to_value(resp).map_err(|e| e.to_string())
        })
    }
    fn plan_walking_route(
        &self,
        _dest_lng: f64,
        _dest_lat: f64,
        _dest_datum: &str,
        _origin_lng: Option<f64>,
        _origin_lat: Option<f64>,
    ) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async { Err("plan_walking_route unsupported".to_owned()) })
    }
    fn navigate_geo_route(
        &self,
        _dest_lng: f64,
        _dest_lat: f64,
        _dest_name: &str,
        _dest_datum: &str,
    ) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async { Err("navigate_geo_route unsupported".to_owned()) })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AgentRunState {
    Running,
    Completed,
    Cancelled,
    Failed,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AgentStep {
    pub turn: usize,
    pub tool: String,
    pub arguments: Value,
    pub ok: bool,
    pub result: Value,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AgentRunRecord {
    pub run_id: String,
    pub instruction: String,
    pub state: AgentRunState,
    pub reply: String,
    pub error: Option<String>,
    pub provider: Option<String>,
    pub model: Option<String>,
    pub failover: bool,
    pub steps: Vec<AgentStep>,
    pub created_at: f64,
    pub updated_at: f64,
    pub elapsed_ms: u64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SubmitReceipt {
    pub ok: bool,
    pub accepted: bool,
    pub run_id: String,
    pub state: AgentRunState,
    pub instruction: String,
    pub executor: &'static str,
}

struct ActiveRun {
    record: AgentRunRecord,
    cancel: CancellationToken,
}

pub struct RobotAgentRuntime {
    client: Arc<DosoGatewayClient>,
    executor: Arc<dyn RobotToolExecutor>,
    max_turns: usize,
    runs: RwLock<HashMap<String, ActiveRun>>,
    run_order: RwLock<VecDeque<String>>,
}

impl RobotAgentRuntime {
    pub fn new(client: Arc<DosoGatewayClient>, executor: Arc<dyn RobotToolExecutor>) -> Arc<Self> {
        Arc::new(Self {
            client,
            executor,
            max_turns: DEFAULT_MAX_TURNS,
            runs: RwLock::new(HashMap::new()),
            run_order: RwLock::new(VecDeque::new()),
        })
    }

    pub fn gateway_client(&self) -> &Arc<DosoGatewayClient> {
        &self.client
    }

    pub fn submit_instruction(
        self: &Arc<Self>,
        instruction: impl Into<String>,
        requested_run_id: Option<String>,
    ) -> SubmitReceipt {
        let instruction = instruction.into();
        let run_id = requested_run_id
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| format!("agent-{}", uuid::Uuid::new_v4()));
        let now = unix_now_s();
        let cancel = CancellationToken::new();
        let record = AgentRunRecord {
            run_id: run_id.clone(),
            instruction: instruction.clone(),
            state: AgentRunState::Running,
            reply: String::new(),
            error: None,
            provider: None,
            model: None,
            failover: false,
            steps: Vec::new(),
            created_at: now,
            updated_at: now,
            elapsed_ms: 0,
        };

        {
            let mut runs = self.runs.write();
            // Cancel any previous in-flight run so only one physical robot planner drives motion.
            for existing in runs.values() {
                if existing.record.state == AgentRunState::Running {
                    existing.cancel.cancel();
                }
            }
            runs.insert(
                run_id.clone(),
                ActiveRun {
                    record,
                    cancel: cancel.clone(),
                },
            );
            let mut order = self.run_order.write();
            order.push_back(run_id.clone());
            while order.len() > MAX_RETAINED_RUNS {
                if let Some(oldest) = order.pop_front() {
                    runs.remove(&oldest);
                }
            }
        }

        let runtime = Arc::clone(self);
        let run_id_bg = run_id.clone();
        let instr_bg = instruction.clone();
        tokio::spawn(async move {
            runtime.execute_loop(&run_id_bg, &instr_bg, cancel).await;
        });

        SubmitReceipt {
            ok: true,
            accepted: true,
            run_id,
            state: AgentRunState::Running,
            instruction,
            executor: "rust_agent",
        }
    }

    pub fn get_run(&self, run_id: &str) -> Option<AgentRunRecord> {
        self.runs.read().get(run_id).map(|r| r.record.clone())
    }

    pub fn latest_run(&self) -> Option<AgentRunRecord> {
        let last_id = self.run_order.read().back()?.clone();
        self.get_run(&last_id)
    }

    pub fn cancel_run(&self, run_id: &str) -> bool {
        let mut runs = self.runs.write();
        if let Some(entry) = runs.get_mut(run_id) {
            if entry.record.state == AgentRunState::Running {
                entry.cancel.cancel();
                entry.record.state = AgentRunState::Cancelled;
                entry.record.updated_at = unix_now_s();
                return true;
            }
        }
        false
    }

    async fn execute_loop(&self, run_id: &str, instruction: &str, cancel: CancellationToken) {
        let started = Instant::now();
        let status_ctx = self.executor.robot_status();
        let pois_ctx = self.executor.list_pois();

        let mut messages = vec![
            json!({
                "role": "system",
                "content": format!(
                    "{SYSTEM_PROMPT}\n\n当前机器人状态摘要：{status_ctx}\n当前地图 POI：{pois_ctx}"
                )
            }),
            json!({
                "role": "user",
                "content": instruction
            }),
        ];
        let tools = robot_tool_definitions();

        for turn in 1..=self.max_turns {
            if cancel.is_cancelled() {
                self.finish_run(run_id, AgentRunState::Cancelled, None, None, started);
                return;
            }

            let req = ChatRequest {
                model: None,
                messages: messages.clone(),
                tools: tools.clone(),
                temperature: None,
                max_tokens: Some(1024),
                turn_id: Some(format!("{run_id}-t{turn}")),
            };

            let resp = tokio::select! {
                _ = cancel.cancelled() => {
                    self.finish_run(run_id, AgentRunState::Cancelled, None, None, started);
                    return;
                }
                res = self.client.chat(DEFAULT_NAV_PURPOSE, &req) => res,
            };

            let resp = match resp {
                Ok(r) => r,
                Err(err) => {
                    warn!(run_id, turn, error = %err, "rust agent cloud gateway call failed");
                    self.finish_run(
                        run_id,
                        AgentRunState::Failed,
                        None,
                        Some(err.to_string()),
                        started,
                    );
                    return;
                }
            };

            {
                let mut runs = self.runs.write();
                if let Some(entry) = runs.get_mut(run_id) {
                    entry.record.provider = resp.meta.provider.clone();
                    entry.record.model = resp.meta.model.clone();
                    entry.record.failover |= resp.meta.failover;
                    entry.record.updated_at = unix_now_s();
                    entry.record.elapsed_ms = started.elapsed().as_millis() as u64;
                }
            }

            if resp.tool_calls.is_empty() {
                info!(
                    run_id,
                    turn,
                    provider = ?resp.meta.provider,
                    model = ?resp.meta.model,
                    "rust agent run completed"
                );
                self.finish_run(
                    run_id,
                    AgentRunState::Completed,
                    Some(resp.content),
                    None,
                    started,
                );
                return;
            }

            // Record assistant tool_calls turn in conversation history.
            let tc_json: Vec<Value> = resp
                .tool_calls
                .iter()
                .map(|tc| {
                    json!({
                        "id": tc.id,
                        "type": "function",
                        "function": {
                            "name": tc.name,
                            "arguments": tc.arguments,
                        }
                    })
                })
                .collect();
            let mut assistant_msg = json!({
                "role": "assistant",
                "content": if resp.content.is_empty() { Value::Null } else { Value::String(resp.content.clone()) },
                "tool_calls": tc_json,
            });
            if let Some(ref rc) = resp.reasoning_content {
                if let Some(obj) = assistant_msg.as_object_mut() {
                    obj.insert("reasoning_content".to_owned(), Value::String(rc.clone()));
                }
            }
            messages.push(assistant_msg);

            for tc in &resp.tool_calls {
                if cancel.is_cancelled() {
                    self.finish_run(run_id, AgentRunState::Cancelled, None, None, started);
                    return;
                }
                let args: Value =
                    serde_json::from_str(&tc.arguments).unwrap_or_else(|_| json!({}));
                let (ok, tool_val) = match self.dispatch_tool(&tc.name, &args).await {
                    Ok(v) => (true, v),
                    Err(err) => (false, json!({"ok": false, "error": err})),
                };
                {
                    let mut runs = self.runs.write();
                    if let Some(entry) = runs.get_mut(run_id) {
                        entry.record.steps.push(AgentStep {
                            turn,
                            tool: tc.name.clone(),
                            arguments: args,
                            ok,
                            result: tool_val.clone(),
                        });
                        entry.record.updated_at = unix_now_s();
                        entry.record.elapsed_ms = started.elapsed().as_millis() as u64;
                    }
                }
                messages.push(json!({
                    "role": "tool",
                    "tool_call_id": tc.id,
                    "content": tool_val.to_string(),
                }));
            }
        }

        self.finish_run(
            run_id,
            AgentRunState::Failed,
            None,
            Some(format!("agent exceeded max_turns ({})", self.max_turns)),
            started,
        );
    }

    async fn dispatch_tool(&self, name: &str, args: &Value) -> Result<Value, String> {
        match name {
            "get_robot_status" => Ok(self.executor.robot_status()),
            "list_pois" => Ok(self.executor.list_pois()),
            "navigate_to_pose" => {
                let x = args
                    .get("x")
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'x'")?;
                let y = args
                    .get("y")
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'y'")?;
                let yaw = args.get("yaw").and_then(Value::as_f64);
                self.executor.navigate_to_pose(x, y, yaw).await
            }
            "navigate_to_poi" => {
                let poi_name = args
                    .get("name")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or("missing 'name'")?;
                self.executor.navigate_to_poi(poi_name).await
            }
            "navigate_waypoints" => self.executor.navigate_waypoints(args.clone()).await,
            "skip_current_waypoint" => {
                let reason = args
                    .get("reason")
                    .and_then(Value::as_str)
                    .unwrap_or("agent skipped waypoint");
                self.executor.skip_current_waypoint(reason).await
            }
            "get_waypoint_mission_status" => Ok(self.executor.waypoint_mission_status()),
            "stop_robot" => {
                let reason = args
                    .get("reason")
                    .and_then(Value::as_str)
                    .unwrap_or("agent requested stop");
                self.executor.stop_robot(reason).await
            }
            "start_follow" => {
                let target = args
                    .get("target")
                    .and_then(Value::as_str)
                    .unwrap_or("person");
                self.executor.start_follow(target).await
            }
            "stop_follow" => {
                let reason = args
                    .get("reason")
                    .and_then(Value::as_str)
                    .unwrap_or("agent stopped follow");
                self.executor.stop_follow(reason).await
            }
            "start_exploration" => self.executor.start_exploration().await,
            "stop_exploration" => {
                let reason = args
                    .get("reason")
                    .and_then(Value::as_str)
                    .unwrap_or("agent stopped exploration");
                self.executor.stop_exploration(reason).await
            }
            "posture_command" => {
                let posture = args
                    .get("posture")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or("missing 'posture'")?;
                self.executor.posture_command(posture).await
            }
            "search_place" => {
                let keywords = args
                    .get("keywords")
                    .or_else(|| args.get("query"))
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or("missing 'keywords'")?;
                let city = args.get("city").and_then(Value::as_str).unwrap_or("");
                self.executor.search_place(keywords, city).await
            }
            "plan_walking_route" => {
                let dest_lng = args
                    .get("dest_lng")
                    .or_else(|| args.get("longitude"))
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'dest_lng'")?;
                let dest_lat = args
                    .get("dest_lat")
                    .or_else(|| args.get("latitude"))
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'dest_lat'")?;
                let dest_datum = args
                    .get("dest_datum")
                    .and_then(Value::as_str)
                    .unwrap_or("GCJ02");
                let origin_lng = args.get("origin_lng").and_then(Value::as_f64);
                let origin_lat = args.get("origin_lat").and_then(Value::as_f64);
                self.executor
                    .plan_walking_route(dest_lng, dest_lat, dest_datum, origin_lng, origin_lat)
                    .await
            }
            "navigate_geo_route" => {
                let dest_lng = args
                    .get("dest_lng")
                    .or_else(|| args.get("longitude"))
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'dest_lng'")?;
                let dest_lat = args
                    .get("dest_lat")
                    .or_else(|| args.get("latitude"))
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'dest_lat'")?;
                let dest_name = args.get("dest_name").and_then(Value::as_str).unwrap_or("");
                let dest_datum = args
                    .get("dest_datum")
                    .and_then(Value::as_str)
                    .unwrap_or("GCJ02");
                self.executor
                    .navigate_geo_route(dest_lng, dest_lat, dest_name, dest_datum)
                    .await
            }
            "inspect_camera" => {
                let question = args
                    .get("question")
                    .and_then(Value::as_str)
                    .unwrap_or("简要描述前方画面中的障碍物、门和关键物体。");
                let Some(jpeg) = self.executor.capture_camera_jpeg().await else {
                    return Err("camera frame unavailable".to_owned());
                };
                let req = ChatRequest {
                    model: None,
                    messages: vec![multimodal_user_message(question, &jpeg)],
                    tools: vec![],
                    temperature: None,
                    max_tokens: Some(256),
                    turn_id: None,
                };
                let resp = self
                    .client
                    .chat(DEFAULT_VISION_PURPOSE, &req)
                    .await
                    .map_err(|e| e.to_string())?;
                Ok(json!({
                    "ok": true,
                    "description": resp.content,
                    "provider": resp.meta.provider,
                    "model": resp.meta.model,
                }))
            }
            other => Err(format!("unknown tool '{other}'")),
        }
    }

    fn finish_run(
        &self,
        run_id: &str,
        state: AgentRunState,
        reply: Option<String>,
        error: Option<String>,
        started: Instant,
    ) {
        let mut runs = self.runs.write();
        if let Some(entry) = runs.get_mut(run_id) {
            // Preserve explicit cancellation if it happened concurrently.
            if entry.record.state != AgentRunState::Cancelled {
                entry.record.state = state;
            }
            if let Some(r) = reply {
                entry.record.reply = r;
            }
            if let Some(e) = error {
                entry.record.error = Some(e);
            }
            entry.record.updated_at = unix_now_s();
            entry.record.elapsed_ms = started.elapsed().as_millis() as u64;
        }
    }
}

fn unix_now_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs_f64()
}

fn robot_tool_definitions() -> Vec<Value> {
    vec![
        json!({
            "type": "function",
            "function": {
                "name": "get_robot_status",
                "description": "获取机器人当前位姿、导航状态、急停与电量摘要。",
                "parameters": { "type": "object", "properties": {} }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "list_pois",
                "description": "列出当前活动地图中已保存的所有兴趣点名称及坐标。",
                "parameters": { "type": "object", "properties": {} }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "navigate_to_poi",
                "description": "按兴趣点名称导航至对应位置。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "name": { "type": "string", "description": "地图中的兴趣点名称" }
                    },
                    "required": ["name"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "navigate_to_pose",
                "description": "导航至地图坐标系中的指定 (x, y, yaw) 目标点。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "x": { "type": "number" },
                        "y": { "type": "number" },
                        "yaw": { "type": "number" }
                    },
                    "required": ["x", "y"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "navigate_waypoints",
                "description": "下发多点连续导航、循环巡逻、往返折返或返航任务，支持混合指定兴趣点名称(poi)或坐标(x,y)。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "targets": {
                            "type": "array",
                            "description": "按顺序经过的目标列表，每项可填 poi 名称或 (x, y) 坐标",
                            "items": {
                                "type": "object",
                                "properties": {
                                    "poi": { "type": "string" },
                                    "x": { "type": "number" },
                                    "y": { "type": "number" },
                                    "z": { "type": "number" },
                                    "yaw": { "type": "number" },
                                    "dwell_s": { "type": "number", "description": "到点停留秒数，0 表示连续过点不刹车" },
                                    "pass_through": { "type": "boolean" }
                                }
                            }
                        },
                        "loop_mode": {
                            "type": "string",
                            "enum": ["once", "loop", "ping_pong", "return_home"]
                        },
                        "loop_count": { "type": "integer", "description": "循环次数，0 表示无限巡逻" },
                        "optimize_order": { "type": "boolean", "description": "是否按最短路径自动重排点序" },
                        "failure_policy": { "type": "string", "enum": ["stop", "skip", "retry"] }
                    },
                    "required": ["targets"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "skip_current_waypoint",
                "description": "在多点导航执行中跳过当前目标点，继续前往下一个点。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "reason": { "type": "string" }
                    }
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "get_waypoint_mission_status",
                "description": "查询当前多点导航任务的进度、剩余距离和点位状态。",
                "parameters": { "type": "object", "properties": {} }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "search_place",
                "description": "查询外部城市地图中的真实店铺、建筑或地标，返回名称、地址与 GCJ02 经纬度。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "keywords": { "type": "string", "description": "店铺或地点关键词" },
                        "city": { "type": "string", "description": "可选城市名称，如 上海" }
                    },
                    "required": ["keywords"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "plan_walking_route",
                "description": "规划从当前卫星定位（或指定起点）到目标经纬度的步行路线，返回距离、耗时与逐段指引。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "dest_lng": { "type": "number" },
                        "dest_lat": { "type": "number" },
                        "dest_datum": { "type": "string", "enum": ["GCJ02", "WGS84"] },
                        "origin_lng": { "type": "number" },
                        "origin_lat": { "type": "number" }
                    },
                    "required": ["dest_lng", "dest_lat"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "navigate_geo_route",
                "description": "规划室外步行路线并直接转为局部连续航点任务下发给底层避障导航执行。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "dest_lng": { "type": "number" },
                        "dest_lat": { "type": "number" },
                        "dest_name": { "type": "string" },
                        "dest_datum": { "type": "string", "enum": ["GCJ02", "WGS84"] }
                    },
                    "required": ["dest_lng", "dest_lat"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "stop_robot",
                "description": "立即停止当前导航、跟随或探索动作。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "reason": { "type": "string" }
                    }
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "start_follow",
                "description": "开启视觉人物跟随。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "target": { "type": "string", "description": "跟随目标外观描述，如穿红衣的人" }
                    }
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "stop_follow",
                "description": "停止视觉人物跟随。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "reason": { "type": "string" }
                    }
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "start_exploration",
                "description": "启动自主建图/前沿探索。",
                "parameters": { "type": "object", "properties": {} }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "stop_exploration",
                "description": "停止自主探索。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "reason": { "type": "string" }
                    }
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "posture_command",
                "description": "控制机器人站立或坐下（stand / sit）。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "posture": { "type": "string", "enum": ["stand", "sit"] }
                    },
                    "required": ["posture"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "inspect_camera",
                "description": "抓拍机器人前方画面并调用视觉模型回答环境问题。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "question": { "type": "string", "description": "需要视觉确认的具体问题" }
                    },
                    "required": ["question"]
                }
            }
        }),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::auth::DosoAuthConfig;
    use crate::client::DosoGatewayConfig;
    use axum::http::{HeaderMap, HeaderName, StatusCode};
    use axum::response::IntoResponse;
    use axum::routing::post;
    use axum::{Json, Router};
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::time::Duration;
    use tokio::net::TcpListener;

    struct FakeExecutor {
        dispatched_pois: parking_lot::Mutex<Vec<String>>,
    }

    impl RobotToolExecutor for FakeExecutor {
        fn robot_status(&self) -> Value {
            json!({"pose": [0.0, 0.0, 0.0], "estop": false})
        }
        fn list_pois(&self) -> Value {
            json!([{"name": "厨房", "x": 3.5, "y": -1.2, "yaw": 0.0}])
        }
        fn navigate_to_pose(
            &self,
            x: f64,
            y: f64,
            yaw: Option<f64>,
        ) -> BoxFuture<'_, Result<Value, String>> {
            Box::pin(async move { Ok(json!({"accepted": true, "x": x, "y": y, "yaw": yaw})) })
        }
        fn navigate_to_poi(&self, name: &str) -> BoxFuture<'_, Result<Value, String>> {
            let n = name.to_owned();
            Box::pin(async move {
                self.dispatched_pois.lock().push(n.clone());
                Ok(json!({"accepted": true, "poi": n, "task_id": "goal-kitchen-1"}))
            })
        }
        fn stop_robot(&self, _reason: &str) -> BoxFuture<'_, Result<Value, String>> {
            Box::pin(async { Ok(json!({"stopped": true})) })
        }
        fn start_follow(&self, _target: &str) -> BoxFuture<'_, Result<Value, String>> {
            Box::pin(async { Ok(json!({"following": true})) })
        }
        fn stop_follow(&self, _reason: &str) -> BoxFuture<'_, Result<Value, String>> {
            Box::pin(async { Ok(json!({"stopped": true})) })
        }
        fn start_exploration(&self) -> BoxFuture<'_, Result<Value, String>> {
            Box::pin(async { Ok(json!({"exploring": true})) })
        }
        fn stop_exploration(&self, _reason: &str) -> BoxFuture<'_, Result<Value, String>> {
            Box::pin(async { Ok(json!({"stopped": true})) })
        }
        fn posture_command(&self, posture: &str) -> BoxFuture<'_, Result<Value, String>> {
            let p = posture.to_owned();
            Box::pin(async move { Ok(json!({"posture": p})) })
        }
        fn capture_camera_jpeg(&self) -> BoxFuture<'_, Option<Vec<u8>>> {
            Box::pin(async { Some(vec![0xFF, 0xD8, 0xFF, 0xD9]) })
        }
    }

    #[tokio::test]
    async fn react_agent_routes_nav_plan_and_vision_tools_end_to_end() {
        let nav_turns = Arc::new(AtomicUsize::new(0));
        let nav_turns_bg = Arc::clone(&nav_turns);
        let vision_calls = Arc::new(AtomicUsize::new(0));
        let vision_calls_bg = Arc::clone(&vision_calls);

        let app = Router::new().route(
            "/voice/v1/chat/completions",
            post(move |headers: HeaderMap, Json(_body): Json<Value>| {
                let nav_turns = Arc::clone(&nav_turns_bg);
                let vision_calls = Arc::clone(&vision_calls_bg);
                async move {
                    let purpose = headers["x-voice-purpose"].to_str().unwrap();
                    if purpose == "vision" {
                        vision_calls.fetch_add(1, Ordering::SeqCst);
                        return (
                            StatusCode::OK,
                            [
                                (HeaderName::from_static("x-doso-provider"), "dashscope"),
                                (HeaderName::from_static("x-doso-model"), "qwen3-vl-plus"),
                                (HeaderName::from_static("x-doso-route-purpose"), "vision"),
                                (HeaderName::from_static("x-doso-failover"), "false"),
                            ],
                            Json(json!({
                                "choices": [{
                                    "finish_reason": "stop",
                                    "message": {"role": "assistant", "content": "前方厨房门已关闭。"}
                                }]
                            })),
                        )
                            .into_response();
                    }
                    assert_eq!(purpose, "nav_plan");
                    let step = nav_turns.fetch_add(1, Ordering::SeqCst);
                    let resp_body = match step {
                        0 => json!({
                            "choices": [{
                                "finish_reason": "tool_calls",
                                "message": {
                                    "role": "assistant",
                                    "content": "",
                                    "tool_calls": [
                                        {"id": "c1", "type": "function", "function": {"name": "navigate_to_poi", "arguments": "{\"name\":\"厨房\"}"}},
                                        {"id": "c2", "type": "function", "function": {"name": "inspect_camera", "arguments": "{\"question\":\"门关了吗？\"}"}}
                                    ]
                                }
                            }]
                        }),
                        _ => json!({
                            "choices": [{
                                "finish_reason": "stop",
                                "message": {"role": "assistant", "content": "已下发前往厨房的导航任务，画面显示厨房门已关闭。"}
                            }]
                        }),
                    };
                    (
                        StatusCode::OK,
                        [
                            (HeaderName::from_static("x-doso-provider"), "dashscope"),
                            (HeaderName::from_static("x-doso-model"), "kimi-k3.1-pro"),
                            (HeaderName::from_static("x-doso-route-purpose"), "nav_plan"),
                            (HeaderName::from_static("x-doso-failover"), "false"),
                        ],
                        Json(resp_body),
                    )
                        .into_response()
                }
            }),
        );

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });

        let client = Arc::new(
            DosoGatewayClient::new(DosoGatewayConfig {
                gateway_url: format!("http://{addr}/voice"),
                default_model: "nav_plan".to_owned(),
                default_purpose: "nav_plan".to_owned(),
                timeout: Duration::from_secs(10),
                auth: DosoAuthConfig {
                    device_id: "dog-agent-test".to_owned(),
                    static_token: Some("tok".to_owned()),
                    token_url: None,
                    token_apikey: None,
                    signing_key_path: None,
                },
            })
            .unwrap(),
        );
        let exec = Arc::new(FakeExecutor {
            dispatched_pois: parking_lot::Mutex::new(Vec::new()),
        });
        let runtime = RobotAgentRuntime::new(client, exec.clone());
        let receipt = runtime.submit_instruction("去厨房看看门关了没", None);
        assert!(receipt.accepted);

        let deadline = Instant::now() + Duration::from_secs(5);
        let final_rec = loop {
            let rec = runtime.get_run(&receipt.run_id).unwrap();
            if rec.state != AgentRunState::Running {
                break rec;
            }
            assert!(Instant::now() < deadline, "agent run timed out");
            tokio::time::sleep(Duration::from_millis(20)).await;
        };

        assert_eq!(final_rec.state, AgentRunState::Completed);
        assert_eq!(final_rec.model.as_deref(), Some("kimi-k3.1-pro"));
        assert_eq!(final_rec.steps.len(), 2);
        assert_eq!(exec.dispatched_pois.lock().as_slice(), &["厨房"]);
        assert_eq!(vision_calls.load(Ordering::SeqCst), 1);
        assert!(final_rec.reply.contains("厨房门已关闭"));
    }
}
