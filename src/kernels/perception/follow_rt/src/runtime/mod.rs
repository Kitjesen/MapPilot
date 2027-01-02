//! Asynchronous runtime wrapper orchestrating `FollowEngine`, vision/VLM backends, and nav sink.

mod vlm;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_follow_core::{
    FollowAction, FollowConfig, FollowEngine, GoalAdmissionUpdate, ImageBgr, NavGoalUpdate,
    NavStateUpdate, SemanticObservation,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg};
use parking_lot::Mutex;
use serde_json::Value;
use tokio::sync::Semaphore;

use crate::backends::{AppearanceBackend, DetectorBackend, VlmBackend};

/// Sink receiving navigation goal publish/cancel and UI status/termination callbacks from `FollowRuntime`.
pub trait FollowGoalSink: Send + Sync {
    #[allow(
        clippy::too_many_arguments,
        reason = "public navigation sink interface"
    )]
    fn dispatch_goal(
        &self,
        x: f64,
        y: f64,
        z: f64,
        yaw: f64,
        task_id: &str,
        request_id: &str,
        product_session_id: &str,
    ) -> Result<GoalAdmissionUpdate, String>;

    fn cancel_goals(&self, task_ids: &[String], reason: &str, product_session_id: &str);

    fn on_status(&self, _status: Value) {}

    fn on_task_terminated(&self, _follow_task_id: &str, _reason: &str) {}
}

type RecordedGoal = (String, f64, f64, f64, f64);

/// Offline / standalone-test sink that accepts every goal immediately.
#[derive(Default)]
pub struct NoopGoalSink {
    goals: Mutex<Vec<RecordedGoal>>,
    canceled: Mutex<Vec<(Vec<String>, String)>>,
    statuses: Mutex<Vec<Value>>,
    terminated: Mutex<Vec<(String, String)>>,
}

impl NoopGoalSink {
    pub fn recorded_goals(&self) -> Vec<(String, f64, f64, f64, f64)> {
        self.goals.lock().clone()
    }

    pub fn recorded_cancels(&self) -> Vec<(Vec<String>, String)> {
        self.canceled.lock().clone()
    }

    pub fn recorded_statuses(&self) -> Vec<Value> {
        self.statuses.lock().clone()
    }

    pub fn recorded_terminated(&self) -> Vec<(String, String)> {
        self.terminated.lock().clone()
    }
}

impl FollowGoalSink for NoopGoalSink {
    fn dispatch_goal(
        &self,
        x: f64,
        y: f64,
        z: f64,
        yaw: f64,
        task_id: &str,
        request_id: &str,
        _product_session_id: &str,
    ) -> Result<GoalAdmissionUpdate, String> {
        self.goals.lock().push((task_id.to_owned(), x, y, z, yaw));
        Ok(GoalAdmissionUpdate {
            action: "visual_servo".to_owned(),
            task_id: task_id.to_owned(),
            request_id: request_id.to_owned(),
            accepted: true,
            admission_unconfirmed: false,
            state: "accepted".to_owned(),
            reason: "accepted".to_owned(),
        })
    }

    fn cancel_goals(&self, task_ids: &[String], reason: &str, _product_session_id: &str) {
        self.canceled
            .lock()
            .push((task_ids.to_vec(), reason.to_owned()));
    }

    fn on_status(&self, status: Value) {
        self.statuses.lock().push(status);
    }

    fn on_task_terminated(&self, follow_task_id: &str, reason: &str) {
        self.terminated
            .lock()
            .push((follow_task_id.to_owned(), reason.to_owned()));
    }
}

#[derive(Debug, Clone)]
pub struct FollowRuntimeConfig {
    pub follow: FollowConfig,
    pub prompt: String,
    pub confidence: f32,
}

impl Default for FollowRuntimeConfig {
    fn default() -> Self {
        Self {
            follow: FollowConfig::default(),
            prompt: "person".to_owned(),
            confidence: 0.35,
        }
    }
}

pub struct FollowRuntime {
    pub config: FollowRuntimeConfig,
    engine: Mutex<FollowEngine>,
    needs_obs: AtomicBool,
    last_estop_latched: AtomicBool,
    start_mono: Instant,
    detector: Option<Arc<dyn DetectorBackend>>,
    appearance: Option<Arc<dyn AppearanceBackend>>,
    vlm: Option<Arc<dyn VlmBackend>>,
    sink: Arc<dyn FollowGoalSink>,
    vlm_slot: Arc<Semaphore>,
    active_verify: Mutex<Option<(u64, tokio::task::AbortHandle)>>,
    rt_handle: Mutex<Option<tokio::runtime::Handle>>,
    stop_flag: AtomicBool,
}

impl FollowRuntime {
    pub fn new(
        config: FollowRuntimeConfig,
        detector: Option<Arc<dyn DetectorBackend>>,
        appearance: Option<Arc<dyn AppearanceBackend>>,
        vlm: Option<Arc<dyn VlmBackend>>,
        sink: Arc<dyn FollowGoalSink>,
    ) -> Arc<Self> {
        let mut engine = FollowEngine::new(config.follow.clone());
        let det_ready = detector.as_ref().is_some_and(|d| d.ready());
        let has_clip = appearance.as_ref().is_some_and(|a| a.has_clip());
        let has_dino = appearance.as_ref().is_some_and(|a| a.has_dino());
        let has_vlm = vlm.as_ref().is_some_and(|v| v.is_available());
        engine.set_capabilities(det_ready, has_clip, has_dino, has_vlm);
        let initial_needs_obs = engine.needs_observations();

        Arc::new(Self {
            config,
            engine: Mutex::new(engine),
            needs_obs: AtomicBool::new(initial_needs_obs),
            last_estop_latched: AtomicBool::new(false),
            start_mono: Instant::now(),
            detector,
            appearance,
            vlm,
            sink,
            vlm_slot: Arc::new(Semaphore::new(1)),
            active_verify: Mutex::new(None),
            rt_handle: Mutex::new(None),
            stop_flag: AtomicBool::new(false),
        })
    }

    pub(crate) fn with_engine_mut<R>(&self, f: impl FnOnce(&mut FollowEngine) -> R) -> R {
        let mut eng = self.engine.lock();
        let out = f(&mut eng);
        self.needs_obs
            .store(eng.needs_observations(), Ordering::Release);
        out
    }

    pub fn set_runtime_handle(&self, handle: tokio::runtime::Handle) {
        *self.rt_handle.lock() = Some(handle);
    }

    pub fn start_watchdog(self: &Arc<Self>, handle: &tokio::runtime::Handle) {
        self.set_runtime_handle(handle.clone());
        let rt = Arc::clone(self);
        handle.spawn(async move {
            let mut interval = tokio::time::interval(Duration::from_millis(250));
            while !rt.stop_flag.load(Ordering::Relaxed) {
                interval.tick().await;
                rt.tick_watchdog().await;
            }
        });
    }

    pub fn shutdown(&self) {
        self.stop_flag.store(true, Ordering::Relaxed);
        if let Some((_, abort)) = self.active_verify.lock().take() {
            abort.abort();
        }
    }

    fn cancel_stale_verify_task(&self) {
        let Some(active_id) = self.active_verify.lock().as_ref().map(|(id, _)| *id) else {
            return;
        };
        if !self.engine.lock().has_verify_in_flight() {
            let mut slot = self.active_verify.lock();
            if slot.as_ref().is_some_and(|(id, _)| *id == active_id) {
                if let Some((_, abort)) = slot.take() {
                    abort.abort();
                }
            }
        }
    }

    pub fn detector(&self) -> Option<&Arc<dyn DetectorBackend>> {
        self.detector.as_ref()
    }

    pub fn appearance(&self) -> Option<&Arc<dyn AppearanceBackend>> {
        self.appearance.as_ref()
    }

    pub fn product_session_id(&self) -> String {
        self.engine.lock().product_session_id().to_owned()
    }

    pub fn refresh_capabilities(&self) {
        let det_ready = self.detector.as_ref().is_some_and(|d| d.ready());
        let has_clip = self.appearance.as_ref().is_some_and(|a| a.has_clip());
        let has_dino = self.appearance.as_ref().is_some_and(|a| a.has_dino());
        let has_vlm = self.vlm.as_ref().is_some_and(|v| v.is_available());
        self.engine
            .lock()
            .set_capabilities(det_ready, has_clip, has_dino, has_vlm);
    }

    pub fn set_capabilities(
        &self,
        detector_ready: bool,
        has_clip: bool,
        has_dino: bool,
        has_vlm: bool,
    ) {
        self.engine
            .lock()
            .set_capabilities(detector_ready, has_clip, has_dino, has_vlm);
    }

    pub fn detector_ready(&self) -> bool {
        self.engine.lock().detector_ready()
    }

    pub fn can_select_follow_target(&self) -> bool {
        self.engine.lock().can_select_follow_target()
    }

    pub fn needs_observations(&self) -> bool {
        self.needs_obs.load(Ordering::Acquire)
    }

    pub fn is_active_follow(&self) -> bool {
        self.engine.lock().is_active_follow()
    }

    pub fn is_search_active(&self) -> bool {
        self.engine.lock().is_search_active()
    }

    pub fn active_follow_ref(&self) -> Option<(String, String)> {
        self.engine.lock().active_follow_ref()
    }

    pub fn status_json(&self) -> Value {
        let (now_wall, now_mono) = self.now_times();
        self.engine.lock().get_servo_status(now_wall, now_mono)
    }

    pub fn precheck_start_follow(
        &self,
        description: &str,
        target_id: &str,
        request_id: &str,
        client_id: &str,
        require_confirmation: bool,
    ) -> Option<Value> {
        self.engine.lock().precheck_start_follow(
            description,
            target_id,
            request_id,
            client_id,
            require_confirmation,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub async fn start_follow(
        self: &Arc<Self>,
        description: &str,
        target_id: &str,
        request_id: &str,
        client_id: &str,
        require_confirmation: bool,
    ) -> Value {
        let (now_wall, now_mono) = self.now_times();
        let (receipt, actions) = self.with_engine_mut(|eng| {
            eng.start_follow(
                description,
                target_id,
                request_id,
                client_id,
                require_confirmation,
                now_wall,
                now_mono,
            )
        });
        self.execute_actions(actions).await;
        receipt
    }

    pub async fn start_find(self: &Arc<Self>, target: &str) -> (bool, String) {
        let (now_wall, now_mono) = self.now_times();
        let (ok, reason, actions) =
            self.with_engine_mut(|eng| eng.start_find(target, now_wall, now_mono));
        self.execute_actions(actions).await;
        (ok, reason)
    }

    pub async fn stop_servo(
        self: &Arc<Self>,
        follow_task_id: &str,
        product_session_id: &str,
    ) -> Value {
        let (now_wall, now_mono) = self.now_times();
        let (res, actions) = self.with_engine_mut(|eng| {
            eng.stop_servo(follow_task_id, product_session_id, now_wall, now_mono)
        });
        self.execute_actions(actions).await;
        res
    }

    pub fn get_follow_task(&self, follow_task_id: &str, product_session_id: &str) -> Value {
        let (now_wall, now_mono) = self.now_times();
        self.engine
            .lock()
            .get_follow_task(follow_task_id, product_session_id, now_wall, now_mono)
    }

    pub async fn get_follow_selection(
        self: &Arc<Self>,
        follow_task_id: &str,
        product_session_id: &str,
        refresh: bool,
    ) -> Value {
        let (now_wall, now_mono) = self.now_times();
        let (payload, actions) = self.with_engine_mut(|eng| {
            eng.get_follow_selection(
                follow_task_id,
                product_session_id,
                refresh,
                now_wall,
                now_mono,
            )
        });
        self.execute_actions_with_background_vlm(actions).await;
        payload
    }

    pub fn precheck_confirm_follow(
        &self,
        follow_task_id: &str,
        product_session_id: &str,
        target_id: &str,
        observation_sequence: u64,
        request_id: &str,
    ) -> Option<Value> {
        let (now_wall, now_mono) = self.now_times();
        self.engine.lock().precheck_confirm_follow(
            follow_task_id,
            product_session_id,
            target_id,
            observation_sequence,
            request_id,
            now_wall,
            now_mono,
        )
    }

    pub async fn confirm_follow_target(
        self: &Arc<Self>,
        follow_task_id: &str,
        product_session_id: &str,
        target_id: &str,
        observation_sequence: u64,
        request_id: &str,
    ) -> Value {
        let (now_wall, now_mono) = self.now_times();
        let (receipt, actions) = self.with_engine_mut(|eng| {
            eng.confirm_follow_target(
                follow_task_id,
                product_session_id,
                target_id,
                observation_sequence,
                request_id,
                now_wall,
                now_mono,
            )
        });
        self.execute_actions(actions).await;
        receipt
    }

    pub async fn cancel_follow_task(
        self: &Arc<Self>,
        follow_task_id: &str,
        product_session_id: &str,
        reason: &str,
        request_id: &str,
    ) -> Value {
        let (now_wall, now_mono) = self.now_times();
        let (receipt, actions) = self.with_engine_mut(|eng| {
            eng.cancel_follow_task(
                follow_task_id,
                product_session_id,
                reason,
                request_id,
                now_wall,
                now_mono,
            )
        });
        self.execute_actions(actions).await;
        receipt
    }

    pub async fn cancel_for_estop(self: &Arc<Self>, reason: &str) -> Value {
        self.last_estop_latched.store(true, Ordering::Release);
        let (now_wall, now_mono) = self.now_times();
        let (receipt, actions) =
            self.with_engine_mut(|eng| eng.cancel_for_estop(reason, now_wall, now_mono));
        self.execute_actions(actions).await;
        receipt
    }

    pub async fn cancel_for_mode_switch(self: &Arc<Self>, reason: &str) -> bool {
        let (now_wall, now_mono) = self.now_times();
        let (cancelled, actions) =
            self.with_engine_mut(|eng| eng.cancel_for_mode_switch(reason, now_wall, now_mono));
        self.execute_actions(actions).await;
        cancelled
    }

    pub fn on_navigation_state_sync(self: &Arc<Self>, nav: &msg::NavigationState) {
        let estop = is_estop_nav_state(nav);
        let prev_estop = self.last_estop_latched.swap(estop, Ordering::AcqRel);
        if !self.needs_observations() && estop == prev_estop {
            return;
        }
        let (now_wall, now_mono) = self.now_times();
        let update = NavStateUpdate {
            authority: nav.authority.clone(),
            hold_reason: nav.hold_reason.clone(),
        };
        let actions =
            self.with_engine_mut(|eng| eng.on_navigation_state(&update, now_wall, now_mono));
        self.dispatch_sync_actions(actions);
    }

    pub fn on_navigation_goal_status_sync(self: &Arc<Self>, st: &msg::NavigationGoalStatus) {
        let (now_wall, now_mono) = self.now_times();
        let (state_name, terminal) = map_nav_goal_state(st.state);
        if terminal && is_estop_reason(&st.reason) {
            self.last_estop_latched.store(true, Ordering::Release);
        }
        let update = NavGoalUpdate {
            task_id: st.task_id.clone(),
            request_id: st.request_id.clone(),
            state_name: state_name.to_owned(),
            reason: st.reason.clone(),
            terminal,
            ts: now_wall,
        };
        let actions =
            self.with_engine_mut(|eng| eng.on_navigation_goal_status(&update, now_wall, now_mono));
        self.dispatch_sync_actions(actions);
    }

    pub async fn on_observation(
        self: &Arc<Self>,
        mut obs: SemanticObservation,
        bgr: Option<ImageBgr>,
    ) {
        let (now_wall, now_mono) = self.now_times();
        if obs.image.is_none() {
            obs.image = bgr;
        }
        let actions = self.with_engine_mut(|eng| eng.on_observation(obs, now_wall, now_mono));
        self.execute_actions_with_background_vlm(actions).await;
    }

    pub async fn tick_watchdog(self: &Arc<Self>) {
        let (now_wall, now_mono) = self.now_times();
        let actions = self.with_engine_mut(|eng| eng.tick_watchdog(now_wall, now_mono));
        self.execute_actions(actions).await;
    }

    fn now_times(&self) -> (f64, f64) {
        let wall = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs_f64())
            .unwrap_or(0.0);
        let mono = self.start_mono.elapsed().as_secs_f64() + 1.0;
        (wall, mono)
    }

    fn dispatch_sync_actions(self: &Arc<Self>, actions: Vec<FollowAction>) {
        if actions.is_empty() {
            return;
        }
        let handle = self
            .rt_handle
            .lock()
            .clone()
            .or_else(|| tokio::runtime::Handle::try_current().ok());
        if let Some(h) = handle {
            let rt = Arc::clone(self);
            h.spawn(async move {
                rt.execute_actions(actions).await;
            });
            return;
        }
        for act in actions {
            self.run_sync_action_blocking(act);
        }
    }

    async fn execute_actions_with_background_vlm(self: &Arc<Self>, actions: Vec<FollowAction>) {
        self.cancel_stale_verify_task();
        if actions.is_empty() {
            return;
        }
        let handle = self
            .rt_handle
            .lock()
            .clone()
            .or_else(|| tokio::runtime::Handle::try_current().ok());
        for act in actions {
            match act {
                FollowAction::RunVlmVerify { request_id, .. } => {
                    if let Some((_, prev_abort)) = self.active_verify.lock().take() {
                        prev_abort.abort();
                    }
                    if let Some(ref h) = handle {
                        let rt = Arc::clone(self);
                        let jh = h.spawn(async move {
                            rt.run_vlm_action(act).await;
                        });
                        *self.active_verify.lock() = Some((request_id, jh.abort_handle()));
                    }
                }
                vlm_act @ (FollowAction::RunVlmSelect { .. }
                | FollowAction::RunCandidateReview { .. }) => {
                    if let Some(ref h) = handle {
                        let rt = Arc::clone(self);
                        h.spawn(async move {
                            rt.run_vlm_action(vlm_act).await;
                        });
                    }
                }
                sync_act => self.run_sync_action(sync_act).await,
            }
        }
    }

    async fn execute_actions(self: &Arc<Self>, actions: Vec<FollowAction>) {
        self.cancel_stale_verify_task();
        for act in actions {
            match act {
                vlm_act @ (FollowAction::RunVlmSelect { .. }
                | FollowAction::RunVlmVerify { .. }
                | FollowAction::RunCandidateReview { .. }) => {
                    self.run_vlm_action(vlm_act).await;
                }
                sync_act => self.run_sync_action(sync_act).await,
            }
        }
    }

    async fn run_sync_action(self: &Arc<Self>, act: FollowAction) {
        match act {
            FollowAction::PublishGoal {
                x,
                y,
                z,
                yaw,
                task_id,
                request_id,
                product_session_id,
            } => {
                let sink = Arc::clone(&self.sink);
                let tid = task_id.clone();
                let rid = request_id.clone();
                let sid = product_session_id.clone();
                let outcome = tokio::task::spawn_blocking(move || {
                    sink.dispatch_goal(x, y, z, yaw, &tid, &rid, &sid)
                })
                .await
                .unwrap_or_else(|e| Err(format!("goal_dispatch_join_error:{e}")));
                let update = match outcome {
                    Ok(u) => u,
                    Err(err) => GoalAdmissionUpdate {
                        action: "visual_servo".to_owned(),
                        task_id,
                        request_id,
                        accepted: false,
                        admission_unconfirmed: true,
                        state: "unknown".to_owned(),
                        reason: err,
                    },
                };
                if !update.accepted && is_estop_reason(&update.reason) {
                    self.last_estop_latched.store(true, Ordering::Release);
                }
                let (now_wall, now_mono) = self.now_times();
                let follow_ups = self
                    .with_engine_mut(|eng| eng.on_goal_admission(&update, now_wall, now_mono));
                for f in follow_ups {
                    if !matches!(
                        f,
                        FollowAction::PublishGoal { .. }
                            | FollowAction::RunVlmSelect { .. }
                            | FollowAction::RunVlmVerify { .. }
                            | FollowAction::RunCandidateReview { .. }
                    ) {
                        Box::pin(self.run_sync_action(f)).await;
                    }
                }
            }
            FollowAction::CancelGoals {
                task_ids,
                reason,
                product_session_id,
            } => {
                let sink = Arc::clone(&self.sink);
                let _ = tokio::task::spawn_blocking(move || {
                    sink.cancel_goals(&task_ids, &reason, &product_session_id);
                })
                .await;
            }
            FollowAction::PublishStatus(status) => {
                self.sink.on_status(status);
            }
            FollowAction::TaskTerminated {
                follow_task_id,
                reason,
            } => {
                self.sink.on_task_terminated(&follow_task_id, &reason);
            }
            FollowAction::RunVlmSelect { .. }
            | FollowAction::RunVlmVerify { .. }
            | FollowAction::RunCandidateReview { .. } => {}
        }
    }

    fn run_sync_action_blocking(self: &Arc<Self>, act: FollowAction) {
        match act {
            FollowAction::PublishGoal {
                x,
                y,
                z,
                yaw,
                task_id,
                request_id,
                product_session_id,
            } => {
                let outcome = self.sink.dispatch_goal(
                    x,
                    y,
                    z,
                    yaw,
                    &task_id,
                    &request_id,
                    &product_session_id,
                );
                let update = match outcome {
                    Ok(u) => u,
                    Err(err) => GoalAdmissionUpdate {
                        action: "visual_servo".to_owned(),
                        task_id,
                        request_id,
                        accepted: false,
                        admission_unconfirmed: true,
                        state: "unknown".to_owned(),
                        reason: err,
                    },
                };
                if !update.accepted && is_estop_reason(&update.reason) {
                    self.last_estop_latched.store(true, Ordering::Release);
                }
                let (now_wall, now_mono) = self.now_times();
                let follow_ups = self
                    .with_engine_mut(|eng| eng.on_goal_admission(&update, now_wall, now_mono));
                for f in follow_ups {
                    if !matches!(
                        f,
                        FollowAction::PublishGoal { .. }
                            | FollowAction::RunVlmSelect { .. }
                            | FollowAction::RunVlmVerify { .. }
                            | FollowAction::RunCandidateReview { .. }
                    ) {
                        self.run_sync_action_blocking(f);
                    }
                }
            }
            FollowAction::CancelGoals {
                task_ids,
                reason,
                product_session_id,
            } => {
                self.sink
                    .cancel_goals(&task_ids, &reason, &product_session_id);
            }
            FollowAction::PublishStatus(status) => {
                self.sink.on_status(status);
            }
            FollowAction::TaskTerminated {
                follow_task_id,
                reason,
            } => {
                self.sink.on_task_terminated(&follow_task_id, &reason);
            }
            FollowAction::RunVlmSelect { .. }
            | FollowAction::RunVlmVerify { .. }
            | FollowAction::RunCandidateReview { .. } => {}
        }
    }
}

#[inline]
fn is_estop_reason(reason: &str) -> bool {
    let text = reason.trim().to_ascii_lowercase();
    matches!(
        text.as_str(),
        "estop" | "estop_active" | "estop_latched" | "safety_stop"
    ) || text.starts_with("estop_")
}

#[inline]
fn is_estop_nav_state(nav: &msg::NavigationState) -> bool {
    nav.authority.trim().eq_ignore_ascii_case("estop") || is_estop_reason(&nav.hold_reason)
}

pub fn map_nav_goal_state(state: i32) -> (&'static str, bool) {
    match state {
        enums::NavigationGoalState::PLANNING => ("planning", false),
        enums::NavigationGoalState::PATH_ACTIVE => ("path_active", false),
        enums::NavigationGoalState::FAILED => ("failed", true),
        enums::NavigationGoalState::REACHED => ("reached", true),
        enums::NavigationGoalState::CANCELLED => ("cancelled", true),
        enums::NavigationGoalState::PAUSED => ("paused", false),
        _ => ("unknown", false),
    }
}
