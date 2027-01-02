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
    multimodal_user_message, multimodal_user_message_multi, ChatRequest, DosoGatewayClient,
    DEFAULT_NAV_PURPOSE, DEFAULT_VISION_PURPOSE,
};
use crate::spatial_memory::NavTraceLogger;

pub type BoxFuture<'a, T> = Pin<Box<dyn Future<Output = T> + Send + 'a>>;

const MAX_RETAINED_RUNS: usize = 32;
const DEFAULT_MAX_TURNS: usize = 14;

const SYSTEM_PROMPT: &str = "\
你是灵途（LingTu）具身四足机器人导航与巡检决策大脑。\
你可以调用工具查看机器人状态、地图 POI、3D 空间记忆、通过图像像素点激光投影移动与终段贴近、搜索室外地点、规划多点/循环导航、视觉检查、开启跟随或自主探索。\
规则：\
1. 找物体或去某个特征地点时，先调用 query_spatial_memory 检索历史 3D 记忆；有候选点先导航过去复核，没记录再探索或通过 inspect_camera + move_pixel 寻找。\
2. 画面里看到目标后，不要直接凭眼感宣布到达；必须调用 approach_target(u, v, label, description)，由底层 3D 激光测距自动贴近到 0.70–0.95 米安全正面视角；若返回 arrived=false，调用 wait_for_navigation 等到位后，再调用 verify_target_closeup 抓拍近景特写最终确认。\
3. 若回到历史记忆点后 verify_target_closeup 确认目标已被移走或为空，旧记忆会被自动退休（或主动调用 retire_spatial_memory），此时立即用 explore_toward 或 start_exploration 继续寻找。\
4. 沿途发现重要物体、标志或门牌时，可调用 remember_observation(u, v, label, description) 写入持久 3D 记忆。\
5. 涉及已建图 POI 用 list_pois + navigate_to_poi；室外地点用 search_place + navigate_geo_route；多点巡逻用 navigate_waypoints；急停或要求停止时立即调用 stop_robot。\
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
    fn start_follow(
        &self,
        target: &str,
        require_confirmation: bool,
    ) -> BoxFuture<'_, Result<Value, String>>;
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
    /// Compact JSON summary of recent active 3D spatial memory sites for system context.
    fn spatial_memory_summary(&self) -> Value {
        json!({"sites": []})
    }
    /// Query persistent 3D spatial memory; may return `(json_payload, optional_snapshot_jpegs)`.
    fn query_spatial_memory(
        &self,
        _query: &str,
        _top_k: usize,
    ) -> BoxFuture<'_, Result<(Value, Vec<Vec<u8>>), String>> {
        Box::pin(async { Err("query_spatial_memory unsupported".to_owned()) })
    }
    /// Anchor a visible object/landmark at normalized pixel `(u, v)` into 3D spatial memory.
    fn remember_observation(
        &self,
        _u: f64,
        _v: f64,
        _label: &str,
        _description: &str,
    ) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async { Err("remember_observation unsupported".to_owned()) })
    }
    /// Retire a relocated/empty site or record a blocked route failure on a 3D memory site.
    fn retire_spatial_memory(
        &self,
        _site_id: &str,
        _status: &str,
        _reason: &str,
    ) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async { Err("retire_spatial_memory unsupported".to_owned()) })
    }
    /// Project normalized image pixel `(u, v)` via live 3D LiDAR DDA and dispatch a 3D nav goal.
    fn move_pixel(
        &self,
        _u: f64,
        _v: f64,
        _reason: &str,
    ) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async { Err("move_pixel unsupported".to_owned()) })
    }
    /// LiDAR terminal-approach gate: measures exact 3D distance to pixel `(u, v)` and either
    /// confirms arrival (`<= 0.95 m`) or dispatches a safe collision-checked front standoff goal.
    fn approach_target(
        &self,
        _u: f64,
        _v: f64,
        _label: &str,
        _description: &str,
        _standoff_m: Option<f64>,
    ) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async { Err("approach_target unsupported".to_owned()) })
    }
    /// Guide autonomous frontier exploration toward `(x, y)` in map frame for `ttl_s` seconds.
    fn explore_toward(
        &self,
        _x: f64,
        _y: f64,
        _ttl_s: f64,
        _reason: &str,
    ) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async { Err("explore_toward unsupported".to_owned()) })
    }
    /// Wait asynchronously until the active `navd` goal finishes, fails, cancels, or times out.
    fn wait_for_navigation(
        &self,
        _task_id: &str,
        _timeout_s: f64,
    ) -> BoxFuture<'_, Result<Value, String>> {
        Box::pin(async { Err("wait_for_navigation unsupported".to_owned()) })
    }
    /// Load a stored spatial-memory snapshot (JPEG/PNG) for side-by-side closeup verification.
    fn load_spatial_snapshot(&self, _site_id: &str) -> Option<Vec<u8>> {
        None
    }
}

/// Live lifecycle notifications emitted by `RobotAgentRuntime` for multi-turn conversation SSE.
#[derive(Debug, Clone)]
pub enum AgentLifecycleEvent {
    ToolStep(AgentStep),
    Finished(AgentRunRecord),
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
    trace_logger: Option<NavTraceLogger>,
    runs: RwLock<HashMap<String, ActiveRun>>,
    run_order: RwLock<VecDeque<String>>,
}

impl RobotAgentRuntime {
    pub fn new(client: Arc<DosoGatewayClient>, executor: Arc<dyn RobotToolExecutor>) -> Arc<Self> {
        Arc::new(Self {
            client,
            executor,
            max_turns: DEFAULT_MAX_TURNS,
            trace_logger: NavTraceLogger::from_env(),
            runs: RwLock::new(HashMap::new()),
            run_order: RwLock::new(VecDeque::new()),
        })
    }

    pub fn with_trace_logger(
        client: Arc<DosoGatewayClient>,
        executor: Arc<dyn RobotToolExecutor>,
        trace_logger: Option<NavTraceLogger>,
    ) -> Arc<Self> {
        Arc::new(Self {
            client,
            executor,
            max_turns: DEFAULT_MAX_TURNS,
            trace_logger,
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
        self.submit_with_context(instruction, requested_run_id, Vec::new(), None, None)
    }

    /// Submit an instruction with optional multi-turn `(role, text)` history, model override,
    /// and a lifecycle callback used by native Rust `/api/v1/agent/conversations`.
    pub fn submit_with_context(
        self: &Arc<Self>,
        instruction: impl Into<String>,
        requested_run_id: Option<String>,
        prior_history: Vec<(String, String)>,
        model_override: Option<String>,
        on_event: Option<Arc<dyn Fn(AgentLifecycleEvent) + Send + Sync>>,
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
            runtime
                .execute_loop(
                    &run_id_bg,
                    &instr_bg,
                    prior_history,
                    model_override,
                    on_event,
                    cancel,
                )
                .await;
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

    async fn execute_loop(
        &self,
        run_id: &str,
        instruction: &str,
        prior_history: Vec<(String, String)>,
        model_override: Option<String>,
        on_event: Option<Arc<dyn Fn(AgentLifecycleEvent) + Send + Sync>>,
        cancel: CancellationToken,
    ) {
        let started = Instant::now();
        let status_ctx = self.executor.robot_status();
        let pois_ctx = self.executor.list_pois();
        let mem_ctx = self.executor.spatial_memory_summary();

        let mut messages = vec![json!({
            "role": "system",
            "content": format!(
                "{SYSTEM_PROMPT}\n\n当前机器人状态摘要：{status_ctx}\n当前地图 POI：{pois_ctx}\n近期 3D 空间记忆：{mem_ctx}"
            )
        })];
        for (role, text) in prior_history {
            if (role == "user" || role == "assistant") && !text.trim().is_empty() {
                messages.push(json!({ "role": role, "content": text }));
            }
        }
        messages.push(json!({
            "role": "user",
            "content": instruction
        }));
        let tools = robot_tool_definitions();
        let eff_model = model_override
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty() && s != DEFAULT_NAV_PURPOSE);

        for turn in 1..=self.max_turns {
            if cancel.is_cancelled() {
                self.finish_run(run_id, AgentRunState::Cancelled, None, None, started, &on_event);
                return;
            }

            let req = ChatRequest {
                model: eff_model.clone(),
                messages: messages.clone(),
                tools: tools.clone(),
                temperature: None,
                max_tokens: Some(1024),
                turn_id: Some(format!("{run_id}-t{turn}")),
            };

            let resp = tokio::select! {
                _ = cancel.cancelled() => {
                    self.finish_run(run_id, AgentRunState::Cancelled, None, None, started, &on_event);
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
                        &on_event,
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
                    &on_event,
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
                    self.finish_run(run_id, AgentRunState::Cancelled, None, None, started, &on_event);
                    return;
                }
                let args: Value =
                    serde_json::from_str(&tc.arguments).unwrap_or_else(|_| json!({}));
                let (ok, tool_val) = tokio::select! {
                    _ = cancel.cancelled() => {
                        self.finish_run(run_id, AgentRunState::Cancelled, None, None, started, &on_event);
                        return;
                    }
                    res = self.dispatch_tool(&tc.name, &args) => match res {
                        Ok(v) => (true, v),
                        Err(err) => (false, json!({"ok": false, "error": err})),
                    }
                };
                if let Some(ref logger) = self.trace_logger {
                    logger.append_record(
                        run_id,
                        &json!({
                            "event": "tool_step",
                            "run_id": run_id,
                            "instruction": instruction,
                            "turn": turn,
                            "tool": tc.name,
                            "arguments": args,
                            "ok": ok,
                            "result": tool_val,
                            "ts": unix_now_s(),
                        }),
                    );
                }
                let step = AgentStep {
                    turn,
                    tool: tc.name.clone(),
                    arguments: args,
                    ok,
                    result: tool_val.clone(),
                };
                {
                    let mut runs = self.runs.write();
                    if let Some(entry) = runs.get_mut(run_id) {
                        entry.record.steps.push(step.clone());
                        entry.record.updated_at = unix_now_s();
                        entry.record.elapsed_ms = started.elapsed().as_millis() as u64;
                    }
                }
                if let Some(ref cb) = on_event {
                    cb(AgentLifecycleEvent::ToolStep(step));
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
            &on_event,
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
            "follow_person" | "start_follow" => {
                let target = args
                    .get("target")
                    .or_else(|| args.get("description"))
                    .and_then(Value::as_str)
                    .unwrap_or("person");
                let require_confirmation = args
                    .get("require_confirmation")
                    .and_then(Value::as_bool)
                    .unwrap_or(true);
                self.executor
                    .start_follow(target, require_confirmation)
                    .await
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
            "query_spatial_memory" => {
                let query = args
                    .get("query")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim();
                let top_k = args
                    .get("top_k")
                    .and_then(Value::as_u64)
                    .unwrap_or(3)
                    .clamp(1, 5) as usize;
                let (mut val, snaps) = self.executor.query_spatial_memory(query, top_k).await?;
                // When recalled sites carry historical JPEGs, ask the vision model to summarize
                // visual cues across the top thumbnails so the planner can disambiguate candidates.
                if !snaps.is_empty() {
                    let slices: Vec<&[u8]> = snaps.iter().take(3).map(Vec::as_slice).collect();
                    let prompt = format!(
                        "以下按顺序是历史 3D 空间记忆中召回的候选照片。请针对目标“{query}”简短判断每张图是否包含匹配目标以及显著参照物差异（每张一句话）。"
                    );
                    let req = ChatRequest {
                        model: None,
                        messages: vec![multimodal_user_message_multi(&prompt, &slices)],
                        tools: vec![],
                        temperature: None,
                        max_tokens: Some(256),
                        turn_id: None,
                    };
                    if let Ok(vresp) = self.client.chat(DEFAULT_VISION_PURPOSE, &req).await {
                        if let Some(obj) = val.as_object_mut() {
                            obj.insert("visual_memory_review".to_owned(), json!(vresp.content));
                        }
                    }
                }
                Ok(val)
            }
            "remember_observation" => {
                let u = args
                    .get("u")
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'u' in [0,1]")?;
                let v = args
                    .get("v")
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'v' in [0,1]")?;
                let label = args.get("label").and_then(Value::as_str).unwrap_or("");
                let description = args
                    .get("description")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                self.executor
                    .remember_observation(u, v, label, description)
                    .await
            }
            "retire_spatial_memory" => {
                let site_id = args
                    .get("site_id")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or("missing 'site_id'")?;
                let status = args
                    .get("status")
                    .and_then(Value::as_str)
                    .unwrap_or("retired_empty");
                let reason = args
                    .get("reason")
                    .and_then(Value::as_str)
                    .unwrap_or("target_not_present");
                self.executor
                    .retire_spatial_memory(site_id, status, reason)
                    .await
            }
            "move_pixel" => {
                let u = args
                    .get("u")
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'u' in [0,1]")?;
                let v = args
                    .get("v")
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'v' in [0,1]")?;
                let reason = args
                    .get("reason")
                    .and_then(Value::as_str)
                    .unwrap_or("visual_waypoint");
                self.executor.move_pixel(u, v, reason).await
            }
            "approach_target" => {
                let u = args
                    .get("u")
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'u' in [0,1]")?;
                let v = args
                    .get("v")
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'v' in [0,1]")?;
                let label = args.get("label").and_then(Value::as_str).unwrap_or("");
                let description = args
                    .get("description")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let standoff_m = args.get("standoff_m").and_then(Value::as_f64);
                self.executor
                    .approach_target(u, v, label, description, standoff_m)
                    .await
            }
            "explore_toward" => {
                let x = args
                    .get("x")
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'x'")?;
                let y = args
                    .get("y")
                    .and_then(Value::as_f64)
                    .ok_or("missing numeric 'y'")?;
                let ttl_s = args
                    .get("ttl_s")
                    .and_then(Value::as_f64)
                    .unwrap_or(45.0)
                    .clamp(5.0, 300.0);
                let reason = args
                    .get("reason")
                    .and_then(Value::as_str)
                    .unwrap_or("agent_directed_explore");
                self.executor.explore_toward(x, y, ttl_s, reason).await
            }
            "wait_for_navigation" => {
                let task_id = args
                    .get("task_id")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let timeout_s = args
                    .get("timeout_s")
                    .and_then(Value::as_f64)
                    .unwrap_or(30.0)
                    .clamp(1.0, 120.0);
                self.executor.wait_for_navigation(task_id, timeout_s).await
            }
            "verify_target_closeup" => {
                let target = args
                    .get("target")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or("missing 'target' description")?;
                let site_id = args
                    .get("site_id")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty());
                let Some(jpeg) = self.executor.capture_camera_jpeg().await else {
                    return Err("camera frame unavailable for closeup verification".to_owned());
                };
                let ref_snap = site_id.and_then(|sid| self.executor.load_spatial_snapshot(sid));
                let (prompt, msg_val) = if let Some(ref ref_bytes) = ref_snap {
                    let p = format!(
                        "图1是此前记录的目标“{target}”参考照片，图2是机器人到达原位后的当前近景实拍画面。\
                         请对比两张图，判断图2中该目标是否仍在现场且一致。严格只输出一个 JSON 对象，不要 markdown 代码块：\
                         {{\"present\":true/false,\"matches\":true/false,\"empty_or_relocated\":true/false,\
                         \"u\":0.0~1.0或null,\"v\":0.0~1.0或null,\"summary\":\"简短中文结论\"}}。\
                         若图2中原位已空或目标明显搬离，设 empty_or_relocated=true。"
                    );
                    let m = multimodal_user_message_multi(&p, &[ref_bytes.as_slice(), jpeg.as_slice()]);
                    (p, m)
                } else {
                    let p = format!(
                        "请检查当前近景画面是否包含目标“{target}”。严格只输出一个 JSON 对象，不要 markdown 代码块：\
                         {{\"present\":true/false,\"matches\":true/false,\"empty_or_relocated\":true/false,\
                         \"u\":0.0~1.0或null,\"v\":0.0~1.0或null,\"summary\":\"简短中文结论\"}}。\
                         若原位已空或目标明显不在现场，设 empty_or_relocated=true。"
                    );
                    let m = multimodal_user_message(&p, &jpeg);
                    (p, m)
                };
                let _ = prompt;
                let req = ChatRequest {
                    model: None,
                    messages: vec![msg_val],
                    tools: vec![],
                    temperature: Some(0.0),
                    max_tokens: Some(256),
                    turn_id: None,
                };
                let resp = self
                    .client
                    .chat(DEFAULT_VISION_PURPOSE, &req)
                    .await
                    .map_err(|e| e.to_string())?;
                let parsed = parse_json_object_lenient(&resp.content);
                let present = parsed.get("present").and_then(Value::as_bool).unwrap_or(false);
                let matches = parsed.get("matches").and_then(Value::as_bool).unwrap_or(false);
                let empty_or_relocated = parsed
                    .get("empty_or_relocated")
                    .and_then(Value::as_bool)
                    .unwrap_or(!present);
                let summary = parsed
                    .get("summary")
                    .and_then(Value::as_str)
                    .unwrap_or(resp.content.trim())
                    .to_owned();

                // Deterministic dynamic-relocation handling: auto-retire stale spatial site when empty.
                let mut auto_retired = false;
                if empty_or_relocated {
                    if let Some(sid) = site_id {
                        if self
                            .executor
                            .retire_spatial_memory(sid, "retired_empty", &summary)
                            .await
                            .is_ok()
                        {
                            auto_retired = true;
                        }
                    }
                }

                // If visible and matched with pixel coordinates, enforce LiDAR close-approach gate.
                // If the newly projected 3D site diverges from `site_id` (> 1.2 m away, e.g. spotted
                // down a hallway or through glass), auto-retire the stale original `site_id`.
                let mut approach_check: Option<Value> = None;
                let mut relocated_from_site = false;
                if present && matches {
                    if let (Some(u), Some(v)) = (
                        parsed.get("u").and_then(Value::as_f64),
                        parsed.get("v").and_then(Value::as_f64),
                    ) {
                        if let Ok(ap) = self
                            .executor
                            .approach_target(u, v, target, &summary, None)
                            .await
                        {
                            if let Some(sid) = site_id {
                                let new_sid = ap.get("site_id").and_then(Value::as_str);
                                let surf_d = ap
                                    .get("surface_distance_m")
                                    .and_then(Value::as_f64)
                                    .unwrap_or(0.0);
                                if new_sid.is_some_and(|n| n != sid) || surf_d > 2.2 {
                                    relocated_from_site = true;
                                    if !auto_retired
                                        && self
                                            .executor
                                            .retire_spatial_memory(
                                                sid,
                                                "retired_empty",
                                                "target_relocated_away_from_original_site",
                                            )
                                            .await
                                            .is_ok()
                                    {
                                        auto_retired = true;
                                    }
                                }
                            }
                            approach_check = Some(ap);
                        }
                    }
                }
                let confirmed = present
                    && matches
                    && !relocated_from_site
                    && approach_check
                        .as_ref()
                        .and_then(|v| v.get("arrived").and_then(Value::as_bool))
                        .unwrap_or(true);
                Ok(json!({
                    "ok": true,
                    "present": present,
                    "matches": matches,
                    "confirmed": confirmed,
                    "empty_or_relocated": empty_or_relocated || relocated_from_site,
                    "relocated_from_site": relocated_from_site,
                    "used_reference_snapshot": ref_snap.is_some(),
                    "auto_retired_site_id": if auto_retired { site_id } else { None },
                    "approach": approach_check,
                    "summary": summary,
                    "raw": parsed,
                }))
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
        on_event: &Option<Arc<dyn Fn(AgentLifecycleEvent) + Send + Sync>>,
    ) {
        let finished_rec = {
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
                if let Some(ref logger) = self.trace_logger {
                    logger.append_record(
                        run_id,
                        &json!({
                            "event": "run_finished",
                            "run_id": run_id,
                            "instruction": entry.record.instruction,
                            "state": entry.record.state,
                            "reply": entry.record.reply,
                            "error": entry.record.error,
                            "steps": entry.record.steps.len(),
                            "elapsed_ms": entry.record.elapsed_ms,
                            "ts": entry.record.updated_at,
                        }),
                    );
                }
                Some(entry.record.clone())
            } else {
                None
            }
        };
        if let (Some(cb), Some(rec)) = (on_event.as_ref(), finished_rec) {
            cb(AgentLifecycleEvent::Finished(rec));
        }
    }
}

fn parse_json_object_lenient(raw: &str) -> Value {
    let trimmed = raw.trim();
    if let Ok(v) = serde_json::from_str::<Value>(trimmed) {
        if v.is_object() {
            return v;
        }
    }
    if let (Some(s), Some(e)) = (trimmed.find('{'), trimmed.rfind('}')) {
        if e > s {
            if let Ok(v) = serde_json::from_str::<Value>(&trimmed[s..=e]) {
                if v.is_object() {
                    return v;
                }
            }
        }
    }
    json!({"summary": trimmed})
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
                "name": "follow_person",
                "description": "开启视觉人物跟随。默认 require_confirmation=true，由操作员在候选画面卡片中确认目标人员后再开始跟随。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "target": { "type": "string", "description": "跟随目标外观描述，如穿红衣的人（可选，默认 person）" },
                        "description": { "type": "string", "description": "跟随目标外观描述（target 别名）" },
                        "require_confirmation": { "type": "boolean", "description": "是否要求操作员在前端卡片中确认目标，默认 true" }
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
                "name": "query_spatial_memory",
                "description": "检索持久化 3D 空间记忆，返回匹配目标的 3D 坐标、历史观察位姿、过往失败原因及缩略图视觉复核摘要。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "query": { "type": "string", "description": "要找的物体、招牌或场景特征描述" },
                        "top_k": { "type": "integer", "description": "返回最多几条候选（1-5，默认 3）" }
                    },
                    "required": ["query"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "remember_observation",
                "description": "将当前画面中归一化像素 (u, v) 处的物体或招牌经 3D 激光射线投影并存入持久化 3D 空间记忆。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "u": { "type": "number", "description": "归一化水平像素坐标 [0, 1]（左到右）" },
                        "v": { "type": "number", "description": "归一化垂直像素坐标 [0, 1]（上到下）" },
                        "label": { "type": "string", "description": "简短类别或名称" },
                        "description": { "type": "string", "description": "含周边参照物的详细外观描述" }
                    },
                    "required": ["u", "v", "label"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "retire_spatial_memory",
                "description": "当到点复核发现目标已被移走（空了）或路线不可达时，更新或退休对应 3D 记忆站点。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "site_id": { "type": "string" },
                        "status": { "type": "string", "enum": ["retired_empty", "blocked", "active"] },
                        "reason": { "type": "string" }
                    },
                    "required": ["site_id", "reason"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "move_pixel",
                "description": "将当前前视画面中的归一化像素点 (u, v) 经实时 3D 激光射线投影成地图 3D 目标并下发给避障导航移动。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "u": { "type": "number", "description": "归一化水平像素坐标 [0, 1]" },
                        "v": { "type": "number", "description": "归一化垂直像素坐标 [0, 1]" },
                        "reason": { "type": "string" }
                    },
                    "required": ["u", "v"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "approach_target",
                "description": "激光测距终段贴近闸门：对画面 (u, v) 处的目标精确测量 3D 表面距离；若大于 0.95 米则自动规划可达的 0.70 米正面观察点贴近，若已在 0.95 米内则返回 arrived=true。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "u": { "type": "number", "description": "目标中心归一化水平像素坐标 [0, 1]" },
                        "v": { "type": "number", "description": "目标中心归一化垂直像素坐标 [0, 1]" },
                        "label": { "type": "string", "description": "目标名称（同时更新 3D 记忆）" },
                        "description": { "type": "string", "description": "目标及周边参照描述" },
                        "standoff_m": { "type": "number", "description": "可选停靠距离（米，默认 0.70）" }
                    },
                    "required": ["u", "v"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "explore_toward",
                "description": "引导自主探索引擎向地图坐标系 (x, y) 方向优先搜索未知前沿区域。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "x": { "type": "number" },
                        "y": { "type": "number" },
                        "ttl_s": { "type": "number", "description": "定向偏好持续秒数（默认 45）" },
                        "reason": { "type": "string" }
                    },
                    "required": ["x", "y"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "wait_for_navigation",
                "description": "阻塞等待当前底层导航任务到达、失败、被取消或超时，返回最终到达状态与位姿。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "task_id": { "type": "string", "description": "可选导航 task_id" },
                        "timeout_s": { "type": "number", "description": "最长等待秒数（默认 30，最大 120）" }
                    }
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "verify_target_closeup",
                "description": "到达目标附近后抓拍实时画面做结构化视觉复核：若目标已移走/为空且提供 site_id 则自动退休旧记忆；若看到目标则返回是否已在 0.95 米内或自动触发终段贴近。",
                "parameters": {
                    "type": "object",
                    "properties": {
                        "target": { "type": "string", "description": "需要复核的目标完整描述" },
                        "site_id": { "type": "string", "description": "可选：若是从 3D 记忆前往的旧站点，填其 site_id 以便空位自动退休" }
                    },
                    "required": ["target"]
                }
            }
        }),
        json!({
            "type": "function",
            "function": {
                "name": "inspect_camera",
                "description": "抓拍机器人前方画面并调用视觉模型回答环境问题；找物体时可要求返回归一化中心坐标 (u, v)。",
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
        fn start_follow(
            &self,
            _target: &str,
            _require_confirmation: bool,
        ) -> BoxFuture<'_, Result<Value, String>> {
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

    #[tokio::test]
    async fn spatial_memory_and_terminal_approach_loop_writes_trace() {
        let turns = Arc::new(AtomicUsize::new(0));
        let turns_bg = Arc::clone(&turns);
        let vision_calls = Arc::new(AtomicUsize::new(0));
        let vision_calls_bg = Arc::clone(&vision_calls);

        // Serve a Gemini-style `/v1beta/openai/chat/completions` endpoint directly.
        let app = Router::new().route(
            "/v1beta/openai/chat/completions",
            post(move |Json(body): Json<Value>| {
                let turns = Arc::clone(&turns_bg);
                let vision_calls = Arc::clone(&vision_calls_bg);
                async move {
                    assert_eq!(body["model"], "gemini-2.5-flash");
                    // Visual memory review call carries no tools and multimodal content.
                    if body.get("tools").is_none() {
                        vision_calls.fetch_add(1, Ordering::SeqCst);
                        return Json(json!({
                            "choices": [{
                                "finish_reason": "stop",
                                "message": {"role": "assistant", "content": "图1可见粉色花瓶旁的青绿色吧台椅。"}
                            }]
                        }));
                    }
                    let step = turns.fetch_add(1, Ordering::SeqCst);
                    let msg = match step {
                        0 => json!({
                            "role": "assistant",
                            "content": "",
                            "tool_calls": [{
                                "id": "t1",
                                "type": "function",
                                "function": {
                                    "name": "query_spatial_memory",
                                    "arguments": "{\"query\":\"粉色花瓶旁吧台椅\",\"top_k\":2}"
                                }
                            }]
                        }),
                        1 => json!({
                            "role": "assistant",
                            "content": "",
                            "tool_calls": [{
                                "id": "t2",
                                "type": "function",
                                "function": {
                                    "name": "approach_target",
                                    "arguments": "{\"u\":0.5,\"v\":0.5,\"label\":\"吧台椅\",\"description\":\"粉色花瓶旁\"}"
                                }
                            }]
                        }),
                        2 => json!({
                            "role": "assistant",
                            "content": "",
                            "tool_calls": [{
                                "id": "t3",
                                "type": "function",
                                "function": {
                                    "name": "approach_target",
                                    "arguments": "{\"u\":0.5,\"v\":0.5,\"label\":\"吧台椅\"}"
                                }
                            }]
                        }),
                        _ => json!({
                            "role": "assistant",
                            "content": "已通过激光测距贴近至 0.72 米并确认目标。"
                        }),
                    };
                    Json(json!({
                        "choices": [{
                            "finish_reason": if step < 3 { "tool_calls" } else { "stop" },
                            "message": msg
                        }]
                    }))
                }
            }),
        );

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });

        struct SpatialFakeExecutor {
            approaches: AtomicUsize,
        }
        impl RobotToolExecutor for SpatialFakeExecutor {
            fn robot_status(&self) -> Value {
                json!({"pose": [0.0, 0.0, 0.35, 0.0]})
            }
            fn list_pois(&self) -> Value {
                json!([])
            }
            fn navigate_to_pose(&self, x: f64, y: f64, yaw: Option<f64>) -> BoxFuture<'_, Result<Value, String>> {
                Box::pin(async move { Ok(json!({"accepted": true, "x": x, "y": y, "yaw": yaw})) })
            }
            fn navigate_to_poi(&self, _name: &str) -> BoxFuture<'_, Result<Value, String>> {
                Box::pin(async { Ok(json!({"accepted": true})) })
            }
            fn stop_robot(&self, _reason: &str) -> BoxFuture<'_, Result<Value, String>> {
                Box::pin(async { Ok(json!({"stopped": true})) })
            }
            fn start_follow(
                &self,
                _target: &str,
                _require_confirmation: bool,
            ) -> BoxFuture<'_, Result<Value, String>> {
                Box::pin(async { Ok(json!({})) })
            }
            fn stop_follow(&self, _reason: &str) -> BoxFuture<'_, Result<Value, String>> {
                Box::pin(async { Ok(json!({})) })
            }
            fn start_exploration(&self) -> BoxFuture<'_, Result<Value, String>> {
                Box::pin(async { Ok(json!({})) })
            }
            fn stop_exploration(&self, _reason: &str) -> BoxFuture<'_, Result<Value, String>> {
                Box::pin(async { Ok(json!({})) })
            }
            fn posture_command(&self, _posture: &str) -> BoxFuture<'_, Result<Value, String>> {
                Box::pin(async { Ok(json!({})) })
            }
            fn capture_camera_jpeg(&self) -> BoxFuture<'_, Option<Vec<u8>>> {
                Box::pin(async { Some(vec![0xFF, 0xD8, 0xFF, 0xD9]) })
            }
            fn query_spatial_memory(
                &self,
                _query: &str,
                _top_k: usize,
            ) -> BoxFuture<'_, Result<(Value, Vec<Vec<u8>>), String>> {
                Box::pin(async {
                    Ok((
                        json!({"matches": [{"site_id": "site-chair-1", "world_xyz": [2.4, 0.0, 0.6]}]}),
                        vec![vec![0xFF, 0xD8, 0xFF, 0xD9]],
                    ))
                })
            }
            fn approach_target(
                &self,
                _u: f64,
                _v: f64,
                _label: &str,
                _description: &str,
                _standoff_m: Option<f64>,
            ) -> BoxFuture<'_, Result<Value, String>> {
                let n = self.approaches.fetch_add(1, Ordering::SeqCst);
                Box::pin(async move {
                    if n == 0 {
                        Ok(json!({
                            "ok": true,
                            "arrived": false,
                            "action": "approaching",
                            "surface_distance_m": 2.4,
                            "goal_xyz": [1.7, 0.0, 0.35]
                        }))
                    } else {
                        Ok(json!({
                            "ok": true,
                            "arrived": true,
                            "action": "arrived",
                            "surface_distance_m": 0.72
                        }))
                    }
                })
            }
        }

        let trace_dir = std::env::temp_dir().join(format!("lt_trace_{}", uuid::Uuid::new_v4().simple()));
        let client = Arc::new(
            DosoGatewayClient::new(DosoGatewayConfig {
                gateway_url: format!("http://{addr}/v1beta/openai"),
                default_model: "gemini-2.5-flash".to_owned(),
                default_purpose: "nav_plan".to_owned(),
                timeout: Duration::from_secs(10),
                auth: DosoAuthConfig {
                    device_id: "dog-gemini-test".to_owned(),
                    static_token: Some("fake-gemini-key".to_owned()),
                    token_url: None,
                    token_apikey: None,
                    signing_key_path: None,
                },
            })
            .unwrap(),
        );
        let exec = Arc::new(SpatialFakeExecutor {
            approaches: AtomicUsize::new(0),
        });
        let runtime = RobotAgentRuntime::with_trace_logger(
            client,
            exec,
            Some(NavTraceLogger::new(&trace_dir)),
        );
        let receipt = runtime.submit_instruction("去找粉色花瓶旁的吧台椅", Some("run-sp1".to_owned()));

        let deadline = Instant::now() + Duration::from_secs(5);
        let rec = loop {
            let r = runtime.get_run(&receipt.run_id).unwrap();
            if r.state != AgentRunState::Running {
                break r;
            }
            assert!(Instant::now() < deadline, "spatial run timed out");
            tokio::time::sleep(Duration::from_millis(20)).await;
        };
        assert_eq!(rec.state, AgentRunState::Completed);
        assert_eq!(rec.steps.len(), 3);
        assert_eq!(rec.steps[1].result["arrived"], false);
        assert_eq!(rec.steps[2].result["arrived"], true);
        assert_eq!(vision_calls.load(Ordering::SeqCst), 1);

        let trace_text = std::fs::read_to_string(trace_dir.join("run-sp1.jsonl")).unwrap();
        assert_eq!(trace_text.lines().count(), 4); // 3 tool steps + 1 run_finished
        let _ = std::fs::remove_dir_all(&trace_dir);
    }
}
