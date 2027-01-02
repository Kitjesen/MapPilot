use super::{FollowEngine, FollowSelectionPreview, ServoMode, VerifyFlight};
use crate::candidates::{candidate_geometry_with_dims, parse_vlm_selection_index};
use crate::codec::{crop_bgr, encode_bgr_data_url};
use crate::person_tracker::{is_stable_track_id, CLIP_SELECT_MIN_SIM};
use crate::types::{
    is_person_label, CandidateReview, CandidateSnapshot, Detection3D, FollowAction,
    IdentityVerdict, IdentityZone, ImageBgr, VerifyOutcome,
};
use serde_json::{json, Value};
use std::collections::HashMap;

impl FollowEngine {
    pub(super) fn is_unbound_person_reference(desc: &str) -> bool {
        let cleaned = desc
            .to_lowercase()
            .trim_matches(|c: char| c.is_whitespace() || ".,!?;:，。！？；：".contains(c))
            .to_owned();
        matches!(
            cleaned.as_str(),
            "我" | "本人"
                | "他"
                | "她"
                | "这个人"
                | "那个人"
                | "这位"
                | "那位"
                | "me"
                | "myself"
                | "him"
                | "her"
                | "this person"
                | "that person"
        )
    }

    pub(super) fn is_generic_person_target(&self) -> bool {
        let norm: String = self
            .target_label
            .to_lowercase()
            .split_whitespace()
            .collect::<Vec<_>>()
            .join(" ");
        matches!(
            norm.as_str(),
            "person"
                | "people"
                | "human"
                | "pedestrian"
                | "the visible person"
                | "visible person"
                | "人"
                | "行人"
                | "这个人"
                | "当前可见的人"
        )
    }

    pub fn get_follow_selection(
        &mut self,
        follow_task_id: &str,
        product_session_id: &str,
        refresh: bool,
        now_wall: f64,
        now_mono: f64,
    ) -> (Value, Vec<FollowAction>) {
        let task = self.get_follow_task(follow_task_id, product_session_id, now_wall, now_mono);
        if !task["found"].as_bool().unwrap_or(false)
            || task["terminal"].as_bool().unwrap_or(false)
            || !task["confirmation_required"].as_bool().unwrap_or(false)
        {
            let mut out = serde_json::Map::new();
            for key in [
                "found",
                "reason",
                "state",
                "terminal",
                "confirmation_required",
                "confirmed_target_id",
            ] {
                if let Some(v) = task.get(key) {
                    out.insert(key.to_owned(), v.clone());
                }
            }
            return (Value::Object(out), Vec::new());
        }

        if !self.selection_image_matches()
            || self.last_perception_time <= 0.0
            || now_mono - self.last_perception_time > self.config.lost_timeout_s
        {
            return (
                json!({
                    "found": true,
                    "confirmation_required": true,
                    "reason": "waiting_selection_image",
                }),
                Vec::new(),
            );
        }

        if refresh
            || self
                .selection_preview
                .as_ref()
                .is_some_and(|p| p.generation != self.intent_generation)
        {
            self.selection_preview = None;
        }

        let mut actions = Vec::new();
        if self.selection_preview.is_none() {
            let Some(ref img) = self.latest_bgr else {
                return (
                    json!({
                        "found": true,
                        "confirmation_required": true,
                        "reason": "waiting_selection_image",
                    }),
                    Vec::new(),
                );
            };
            // Populate review evidence lazily when the latest observation arrived while Idle.
            if self.reviews.source_ts() != self.latest_bgr_ts {
                self.reviews.update(
                    &self.latest_detections,
                    Some(img.as_ref()),
                    self.latest_bgr_ts,
                    self.motion_observation_ready,
                    now_mono,
                );
            }
            let w = img.width as f64;
            let h = img.height as f64;
            let img_dims = Some((img.width, img.height));
            let mut candidates: Vec<Value> = Vec::new();
            for det in &self.latest_detections {
                if !is_person_label(&det.label)
                    || det.id.is_empty()
                    || !det.bbox_2d.iter().all(|v| v.is_finite())
                {
                    continue;
                }
                let bx = [
                    det.bbox_2d[0].clamp(0.0, w),
                    det.bbox_2d[1].clamp(0.0, h),
                    det.bbox_2d[2].clamp(0.0, w),
                    det.bbox_2d[3].clamp(0.0, h),
                ];
                if bx[2] <= bx[0] || bx[3] <= bx[1] {
                    continue;
                }
                let geom = candidate_geometry_with_dims(
                    self.latest_observation.as_ref(),
                    img_dims,
                    bx,
                    det.position,
                );
                let mut cand = json!({
                    "target_id": det.id,
                    "bbox": bx,
                    "geometry": geom,
                });
                if let Some(cached) = self.reviews.verdict(&det.id) {
                    if let Some(obj) = cand.as_object_mut() {
                        obj.insert("kind".to_owned(), json!(cached.kind.as_str()));
                        obj.insert("reason".to_owned(), json!(cached.reason));
                        obj.insert("review_source".to_owned(), json!("track_cache"));
                    }
                }
                candidates.push(cand);
            }
            if candidates.is_empty() {
                return (
                    json!({
                        "found": true,
                        "confirmation_required": true,
                        "reason": "target_not_visible",
                    }),
                    Vec::new(),
                );
            }
            let Ok(data_url) = encode_bgr_data_url(&img.data, img.width, img.height, 82) else {
                return (
                    json!({
                        "found": true,
                        "confirmation_required": true,
                        "reason": "selection_image_unavailable",
                    }),
                    Vec::new(),
                );
            };
            let suggested = self.tracker.current_obj_id().unwrap_or("").to_owned();
            let evidence = self.reviews.capture();
            let unreviewed: Vec<Value> = candidates
                .iter()
                .filter(|c| c.get("kind").and_then(Value::as_str) != Some("non_person"))
                .cloned()
                .collect();

            let review_state = if unreviewed.is_empty() {
                "ready"
            } else if self.has_vlm {
                "reviewing"
            } else {
                "unavailable"
            }
            .to_owned();

            if review_state == "unavailable" {
                for cand in &mut candidates {
                    if cand.get("kind").and_then(Value::as_str) != Some("non_person") {
                        if let Some(obj) = cand.as_object_mut() {
                            obj.entry("review_source")
                                .or_insert_with(|| json!("unreviewed"));
                        }
                    }
                }
            } else if review_state == "reviewing" {
                self.last_auto_vlm_launch_mono = now_mono;
                actions.push(FollowAction::RunCandidateReview {
                    generation: self.intent_generation,
                    follow_task_id: follow_task_id.to_owned(),
                    observation_sequence: self.latest_observation_sequence,
                    image_data_url: data_url.clone(),
                    candidates: unreviewed,
                    budget_s: self.config.vlm_verify_timeout_s,
                });
            }

            self.selection_preview = Some(FollowSelectionPreview {
                generation: self.intent_generation,
                observation_sequence: self.latest_observation_sequence,
                source_ts: self.latest_bgr_ts,
                width: img.width,
                height: img.height,
                image: data_url,
                candidates,
                suggested_target_id: suggested,
                review_state,
                evidence,
            });
        }

        let prev = self.selection_preview.as_ref().expect("preview built");
        (
            json!({
                "found": true,
                "confirmation_required": true,
                "generation": prev.generation,
                "observation_sequence": prev.observation_sequence,
                "source_ts": prev.source_ts,
                "width": prev.width,
                "height": prev.height,
                "image": prev.image,
                "candidates": prev.candidates,
                "suggested_target_id": prev.suggested_target_id,
                "review_state": prev.review_state,
            }),
            actions,
        )
    }

    pub fn apply_candidate_review_result(
        &mut self,
        follow_task_id: &str,
        generation: u64,
        observation_sequence: u64,
        reviews: Option<HashMap<String, CandidateReview>>,
        now_mono: f64,
    ) {
        if generation != self.intent_generation || follow_task_id != self.follow_task_id {
            return;
        }
        let Some(ref mut preview) = self.selection_preview else {
            return;
        };
        if preview.generation != generation || preview.observation_sequence != observation_sequence
        {
            return;
        }
        match reviews {
            Some(reviewed) => {
                for cand in &mut preview.candidates {
                    let Some(tid) = cand
                        .get("target_id")
                        .and_then(Value::as_str)
                        .map(str::to_owned)
                    else {
                        continue;
                    };
                    if let Some(rev) = reviewed.get(&tid) {
                        if let Some(obj) = cand.as_object_mut() {
                            obj.insert("kind".to_owned(), json!(rev.kind.as_str()));
                            obj.insert("reason".to_owned(), json!(rev.reason));
                            obj.insert("review_source".to_owned(), json!("model"));
                        }
                    }
                }
                self.reviews
                    .remember(&reviewed, &preview.evidence, now_mono);
                preview.review_state = "ready".to_owned();
            }
            None => {
                preview.review_state = "unavailable".to_owned();
                for cand in &mut preview.candidates {
                    if cand.get("kind").and_then(Value::as_str) != Some("non_person") {
                        if let Some(obj) = cand.as_object_mut() {
                            if !obj.contains_key("kind") {
                                obj.entry("review_source")
                                    .or_insert_with(|| json!("unreviewed"));
                            }
                        }
                    }
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn precheck_confirm_follow(
        &self,
        follow_task_id: &str,
        product_session_id: &str,
        target_id: &str,
        observation_sequence: u64,
        request_id: &str,
        now_wall: f64,
        now_mono: f64,
    ) -> Option<Value> {
        let task_view =
            self.get_follow_task(follow_task_id, product_session_id, now_wall, now_mono);
        if !task_view["found"].as_bool().unwrap_or(false) {
            let reason = task_view["reason"]
                .as_str()
                .unwrap_or("follow_task_not_found");
            return Some(self.follow_receipt(false, request_id, reason, None));
        }
        let task = self.tasks.get(follow_task_id)?;
        if task.state != "running" || task.terminal || follow_task_id != self.follow_task_id {
            return Some(self.follow_receipt(false, request_id, "follow_task_not_active", None));
        }
        if !task.confirmation_required {
            let same = task.confirmed_target_id.as_deref() == Some(target_id);
            return Some(self.follow_receipt(
                same,
                request_id,
                if same {
                    "already_confirmed"
                } else {
                    "target_already_confirmed"
                },
                Some(follow_task_id),
            ));
        }
        let Some(ref preview) = self.selection_preview else {
            return Some(self.follow_receipt(false, request_id, "selection_stale", None));
        };
        if preview.observation_sequence != observation_sequence
            || preview.generation != self.intent_generation
        {
            return Some(self.follow_receipt(false, request_id, "selection_stale", None));
        }
        let matching_cand = preview
            .candidates
            .iter()
            .find(|c| c.get("target_id").and_then(Value::as_str) == Some(target_id));
        let Some(cand) = matching_cand else {
            return Some(self.follow_receipt(false, request_id, "selection_target_invalid", None));
        };
        let rs = preview.review_state.as_str();
        if rs != "ready" && rs != "unavailable" {
            return Some(self.follow_receipt(false, request_id, "person_not_verified", None));
        }
        let cand_kind = cand.get("kind").and_then(Value::as_str);
        if rs == "ready" && cand_kind != Some("person") {
            return Some(self.follow_receipt(false, request_id, "person_not_verified", None));
        }
        if rs == "unavailable" && cand_kind == Some("non_person") {
            return Some(self.follow_receipt(false, request_id, "person_not_verified", None));
        }
        if self.last_perception_time <= 0.0
            || now_mono - self.last_perception_time > self.config.lost_timeout_s
            || !self.selection_image_matches()
        {
            return Some(self.follow_receipt(false, request_id, "waiting_selection_image", None));
        }
        let visible = self
            .reviews
            .filter_detections(&self.latest_detections)
            .into_iter()
            .any(|d| d.id == target_id && is_person_label(&d.label));
        if !visible {
            return Some(self.follow_receipt(false, request_id, "target_not_visible", None));
        }
        None
    }

    #[allow(clippy::too_many_arguments)]
    pub fn confirm_follow_target(
        &mut self,
        follow_task_id: &str,
        product_session_id: &str,
        target_id: &str,
        observation_sequence: u64,
        request_id: &str,
        now_wall: f64,
        now_mono: f64,
    ) -> (Value, Vec<FollowAction>) {
        if let Some(early) = self.precheck_confirm_follow(
            follow_task_id,
            product_session_id,
            target_id,
            observation_sequence,
            request_id,
            now_wall,
            now_mono,
        ) {
            return (early, Vec::new());
        }

        self.intent_generation += 1;
        self.follow_select_running = false;
        self.clear_identity_verification();
        self.tracker.reset();
        self.tracker.set_description(&self.target_label.clone());
        self.target_id = Some(target_id.to_owned());
        self.follow_select_pending = true;
        self.follow_select_method.clear();
        self.last_select_retry_mono = 0.0;
        self.last_select_ids.clear();
        if let Some(task) = self.tasks.get_mut(follow_task_id) {
            task.confirmation_required = false;
            task.confirmed_target_id = Some(target_id.to_owned());
        }
        self.selection_preview = None;

        let mut actions = Vec::new();
        let snaps = self.snapshot_filtered_detections();
        self.tick_follow(&mut actions, false, &snaps, now_wall, now_mono);
        let receipt =
            self.follow_receipt(true, request_id, "target_confirmed", Some(follow_task_id));
        (receipt, actions)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn apply_vlm_select_result(
        &mut self,
        generation: u64,
        description: &str,
        selected_idx: Option<usize>,
        verdict: Option<IdentityVerdict>,
        crops: &[ImageBgr],
        candidates: &[CandidateSnapshot],
        now_wall: f64,
        now_mono: f64,
    ) -> Vec<FollowAction> {
        self.apply_vlm_select_result_with_source(
            generation,
            description,
            selected_idx,
            "vlm",
            verdict,
            crops,
            candidates,
            now_wall,
            now_mono,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn apply_vlm_select_result_with_source(
        &mut self,
        generation: u64,
        description: &str,
        selected_idx: Option<usize>,
        select_source: &str,
        verdict: Option<IdentityVerdict>,
        crops: &[ImageBgr],
        candidates: &[CandidateSnapshot],
        now_wall: f64,
        now_mono: f64,
    ) -> Vec<FollowAction> {
        if generation != self.intent_generation {
            return Vec::new();
        }
        self.follow_select_running = false;

        if self.mode != ServoMode::Follow || self.target_label != description {
            self.follow_select_pending = false;
            return Vec::new();
        }

        let mut actions = Vec::new();
        let defer_retry = |engine: &mut Self, actions: &mut Vec<FollowAction>| {
            engine.follow_select_pending = true;
            engine.follow_select_method = "no_match_yet".to_owned();
            engine.last_select_retry_mono = now_mono;
            engine.last_select_ids = candidates.iter().map(|c| c.id.clone()).collect();
            engine.push_status(actions, true, now_wall, now_mono);
        };

        if let (Some(idx), Some(IdentityVerdict::Match)) = (selected_idx, verdict) {
            if let (Some(cand), Some(crop)) = (candidates.get(idx), crops.get(idx)) {
                let mut lock_obj = cand.clone();
                let mut lock_crop = crop.clone();
                let has_live_obs = self.last_perception_time > 0.0;
                let fresh_window =
                    now_mono - self.last_perception_time <= self.config.lost_timeout_s;
                let mut context_snaps = Vec::new();
                if has_live_obs {
                    if !fresh_window || cand.id.is_empty() {
                        defer_retry(self, &mut actions);
                        return actions;
                    }
                    let filtered = self.reviews.filter_detections(&self.latest_detections);
                    let Some(fresh) = filtered
                        .iter()
                        .copied()
                        .find(|d| d.id == cand.id && is_person_label(&d.label))
                    else {
                        // Never fall back to pre-callback crop/pose when selected target vanished from live frames.
                        defer_retry(self, &mut actions);
                        return actions;
                    };
                    let mut fresh_snap = self.detection_to_snapshot(fresh);
                    if self.selection_image_matches() {
                        if let Some(ref img) = self.latest_bgr {
                            if let Some(fc) = crop_bgr(img, fresh.bbox_2d, 10) {
                                lock_crop = fc;
                            }
                        }
                    }
                    if fresh_snap.dino_feature.is_none() {
                        fresh_snap.dino_feature = lock_obj.dino_feature.clone();
                    }
                    if fresh_snap.clip_feature.is_none() {
                        fresh_snap.clip_feature = lock_obj.clip_feature.clone();
                    }
                    lock_obj = fresh_snap;
                    context_snaps = self.snapshot_filtered_detections();
                }
                self.tracker.lock_target_with_context(
                    &lock_obj,
                    Some(&lock_crop),
                    &context_snaps,
                    now_wall,
                    now_mono,
                );
                if self.follow_reference_crop.is_none() {
                    self.follow_reference_crop = Some(lock_crop);
                }
                self.follow_select_pending = false;
                self.last_select_retry_mono = 0.0;
                self.last_select_ids.clear();
                self.follow_select_method = if select_source.is_empty() {
                    "vlm".to_owned()
                } else {
                    select_source.to_owned()
                };
                self.push_status(&mut actions, true, now_wall, now_mono);
                return actions;
            }
        }

        defer_retry(self, &mut actions);
        actions
    }

    #[allow(clippy::too_many_arguments)]
    pub fn apply_vlm_verify_result(
        &mut self,
        request_id: u64,
        generation: u64,
        description: &str,
        candidate_id: &str,
        source_ts: Option<f64>,
        outcome: VerifyOutcome,
        now_mono: f64,
    ) {
        let Some(ref flight) = self.verify_flight else {
            return;
        };
        if flight.request_id != request_id
            || flight.generation != generation
            || flight.candidate_id != candidate_id
            || ts_key(flight.source_ts) != ts_key(source_ts)
        {
            return;
        }
        let flight = self.verify_flight.take().expect("checked flight");
        if now_mono >= flight.deadline_mono {
            self.tracker.clear_pending_identity_infra();
            self.lost_episode_pause_until = None;
            return;
        }
        if generation != self.intent_generation
            || self.mode != ServoMode::Follow
            || self.target_label != description
        {
            return;
        }
        match outcome {
            VerifyOutcome::Timeout | VerifyOutcome::Unavailable => {
                self.tracker.clear_pending_identity_infra();
                self.lost_episode_pause_until = None;
            }
            VerifyOutcome::Verdict(verdict) => {
                if verdict != IdentityVerdict::Match {
                    self.lost_episode_pause_until = None;
                }
                self.tracker
                    .resolve_identity_at(candidate_id, source_ts, verdict, now_mono);
            }
        }
    }

    pub fn interpret_vlm_select_with_source(
        response: Option<&str>,
        count: usize,
        clip_scores: &[f64],
    ) -> Option<(usize, &'static str)> {
        if let Some(txt) = response {
            if let Some(idx) = parse_vlm_selection_index(txt, count) {
                return Some((idx, "vlm"));
            }
        }
        if !clip_scores.is_empty() {
            let (best_i, &best_s) = clip_scores
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(b.1))?;
            if best_s > CLIP_SELECT_MIN_SIM {
                return Some((best_i, "clip"));
            }
        }
        None
    }

    /// Parse raw VLM number reply (with CLIP fallback) using existing `follow_core` logic.
    pub fn interpret_vlm_select_response(
        response: Option<&str>,
        count: usize,
        clip_scores: &[f64],
    ) -> Option<usize> {
        Self::interpret_vlm_select_with_source(response, count, clip_scores).map(|(i, _)| i)
    }

    pub fn snapshot_filtered_detections(&self) -> Vec<CandidateSnapshot> {
        self.reviews
            .filter_detections(&self.latest_detections)
            .into_iter()
            .map(|d| self.detection_to_snapshot(d))
            .collect()
    }

    fn detection_to_snapshot(&self, d: &Detection3D) -> CandidateSnapshot {
        let ts = if self.latest_observation_source_ts > 0.0 {
            self.latest_observation_source_ts
        } else {
            d.ts
        };
        CandidateSnapshot {
            id: d.id.clone(),
            label: d.label.clone(),
            position: d.position,
            bbox: d.bbox_2d,
            confidence: d.confidence,
            dino_feature: d.dino_feature.clone(),
            clip_feature: None,
            description_score: None,
            ts,
        }
    }

    pub(super) fn single_person_id(&self, now_mono: f64) -> Option<String> {
        if self.last_perception_time <= 0.0
            || now_mono - self.last_perception_time > self.config.lost_timeout_s
        {
            return None;
        }
        let filtered = self.reviews.filter_detections(&self.latest_detections);
        let people: Vec<&Detection3D> = filtered
            .into_iter()
            .filter(|d| is_person_label(&d.label))
            .collect();
        if people.len() != 1 || people[0].id.is_empty() {
            return None;
        }
        Some(people[0].id.clone())
    }

    pub(super) fn selection_image_matches(&self) -> bool {
        self.latest_bgr.is_some()
            && self.latest_bgr_ts > 0.0
            && self.latest_detection_ts > 0.0
            && self.latest_bgr_ts == self.latest_detection_ts
    }

    pub(super) fn try_select_follow_target(
        &mut self,
        actions: &mut Vec<FollowAction>,
        scene_objects: &[CandidateSnapshot],
        matched_bgr: Option<&ImageBgr>,
        single_person_confirmed: bool,
        now_wall: f64,
        now_mono: f64,
    ) {
        let persons: Vec<&CandidateSnapshot> = scene_objects
            .iter()
            .filter(|o| is_person_label(&o.label))
            .collect();
        if persons.is_empty() {
            return;
        }
        if persons.len() == 1
            && single_person_confirmed
            && self.is_generic_person_target()
            && !self.has_vlm
            && self.follow_reference_crop.is_none()
        {
            let crop = matched_bgr.and_then(|img| crop_bgr(img, persons[0].bbox, 10));
            self.tracker.lock_target_with_context(
                persons[0],
                crop.as_ref(),
                scene_objects,
                now_wall,
                now_mono,
            );
            if let Some(c) = crop {
                self.follow_reference_crop = Some(c);
            }
            self.follow_select_pending = false;
            self.last_select_retry_mono = 0.0;
            self.last_select_ids.clear();
            self.follow_select_method = "single".to_owned();
            return;
        }
        let Some(img) = matched_bgr else {
            return;
        };
        let mut crops = Vec::new();
        let mut valid: Vec<CandidateSnapshot> = Vec::new();
        for p in &persons {
            if let Some(c) = crop_bgr(img, p.bbox, 10) {
                crops.push(c);
                valid.push((*p).clone());
            }
        }
        if crops.is_empty() {
            return;
        }

        let clip_scores: Vec<f64> = if valid.iter().all(|c| c.description_score.is_some()) {
            valid
                .iter()
                .map(|c| c.description_score.unwrap_or(0.0))
                .collect()
        } else {
            Vec::new()
        };

        if self.follow_reference_crop.is_none()
            && self.tracker.has_image_selector()
            && !clip_scores.is_empty()
        {
            if let Some((best_i, &best_s)) = clip_scores
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.total_cmp(b.1))
            {
                if best_s > CLIP_SELECT_MIN_SIM {
                    self.tracker.lock_target_with_context(
                        &valid[best_i],
                        Some(&crops[best_i]),
                        scene_objects,
                        now_wall,
                        now_mono,
                    );
                    self.follow_reference_crop = Some(crops[best_i].clone());
                    self.follow_select_pending = false;
                    self.last_select_retry_mono = 0.0;
                    self.last_select_ids.clear();
                    self.follow_select_method = "clip".to_owned();
                    return;
                }
            }
        }

        if self.has_vlm || self.tracker.has_image_selector() {
            if !self.can_launch_auto_vlm(now_mono) {
                return;
            }
            if self.follow_select_method == "no_match_yet" {
                let has_new_id = valid.iter().any(|c| !self.last_select_ids.contains(&c.id));
                let same_id_cooldown = self.config.vlm_min_interval_s * 2.0;
                if !has_new_id && (now_mono - self.last_select_retry_mono) < same_id_cooldown {
                    return;
                }
            }
            self.last_auto_vlm_launch_mono = now_mono;
            self.follow_select_running = true;
            actions.push(FollowAction::RunVlmSelect {
                generation: self.intent_generation,
                description: self.target_label.clone(),
                crops,
                candidates: valid,
                clip_scores,
                reference_crop: self.follow_reference_crop.clone(),
                budget_s: self.config.vlm_verify_timeout_s,
            });
            return;
        }

        if persons.len() == 1 && self.follow_reference_crop.is_none() {
            return;
        }
        self.follow_select_pending = false;
        self.follow_select_method = "unavailable".to_owned();
    }

    fn can_launch_auto_vlm(&self, now_mono: f64) -> bool {
        self.last_auto_vlm_launch_mono <= 0.0
            || (now_mono - self.last_auto_vlm_launch_mono) >= self.config.vlm_min_interval_s
    }

    pub(super) fn expire_verification(&mut self, now_mono: f64) -> bool {
        let mut expired = false;
        if self
            .verify_flight
            .as_ref()
            .is_some_and(|f| now_mono >= f.deadline_mono)
        {
            self.verify_flight = None;
            self.tracker.clear_pending_identity_infra();
            self.lost_episode_pause_until = None;
            expired = true;
        }
        if self.lost_episode_pause_until.is_some_and(|u| now_mono >= u) {
            self.lost_episode_pause_until = None;
        }
        expired
    }

    pub(super) fn start_identity_verification(
        &mut self,
        actions: &mut Vec<FollowAction>,
        now_mono: f64,
    ) {
        if !self.has_vlm || self.verify_flight.is_some() || !self.can_launch_auto_vlm(now_mono) {
            return;
        }
        let Some((cand_id, _, zone, created_mono)) = self.tracker.pending_identity_meta() else {
            return;
        };
        if zone != IdentityZone::Yellow || !is_stable_track_id(cand_id) {
            return;
        }
        if created_mono > 0.0 && (now_mono - created_mono) > self.config.vlm_evidence_max_age_s {
            self.tracker.clear_pending_identity_infra();
            return;
        }
        let Some(cand) = self.tracker.identity_candidate() else {
            return;
        };
        let cand_ts =
            (cand.object.ts.is_finite() && cand.object.ts > 0.0).then_some(cand.object.ts);
        self.next_vlm_request_id += 1;
        let request_id = self.next_vlm_request_id;
        let budget_s = self.config.vlm_verify_timeout_s.max(0.05);
        let deadline_mono = now_mono + budget_s;
        self.last_auto_vlm_launch_mono = now_mono;
        self.verify_flight = Some(VerifyFlight {
            request_id,
            generation: self.intent_generation,
            candidate_id: cand.object.id.clone(),
            source_ts: cand_ts,
            deadline_mono,
        });
        let cand_crops = if cand.crops.is_empty() {
            vec![cand.crop.clone()]
        } else {
            cand.crops.clone()
        };
        actions.push(FollowAction::RunVlmVerify {
            request_id,
            generation: self.intent_generation,
            description: self.target_label.clone(),
            candidate_id: cand.object.id,
            source_ts: cand_ts,
            crop: cand.crop,
            reference_crop: cand.reference_crop,
            reference_crops: cand.reference_crops,
            candidate_crops: cand_crops,
            deadline_mono,
            budget_s,
        });
    }

    pub(super) fn clear_identity_verification(&mut self) {
        self.verify_flight = None;
        self.lost_episode_pause_until = None;
    }
}

#[inline]
fn ts_key(ts: Option<f64>) -> Option<i64> {
    ts.map(|v| (v * 1_000_000.0).round() as i64)
}
