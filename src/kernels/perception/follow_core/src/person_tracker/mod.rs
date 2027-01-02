//! Stateful person tracking, kinematic gating, DINO/CLIP Re-ID, and VLM identity handoff.

mod identity;

use std::collections::{HashMap, HashSet};

use serde_json::{json, Value};
use uuid::Uuid;

pub use crate::types::{cosine_dot, normalize_vec, normalize_vec_in_place};
use crate::types::{is_person_label, CandidateSnapshot, IdentityZone, ImageBgr};

pub const REID_THRESHOLD_SPARSE: f64 = 0.55;
pub const REID_THRESHOLD_DENSE: f64 = 0.70;
pub const MOTION_PREDICT_DT: f64 = 0.3;

pub const APPEARANCE_ALPHA: f64 = 0.1;
const ONE_EURO_MIN_CUTOFF_HZ: f64 = 0.65;
const ONE_EURO_BETA: f64 = 1.8;
// Casiez et al., ACM CHI 2012 standard derivative filter cutoff (Hz).
const ONE_EURO_D_CUTOFF_HZ: f64 = 1.0;
pub const MATCH_DIST_THRESHOLD: f64 = 2.0;
pub const REACQUIRE_CONFIRM_FRAMES: usize = 3;
pub const REACQUIRE_GAP: f64 = 1.0;
pub const TRACK_CONTINUATION_GAP: f64 = 0.5;
pub const MAX_PERSON_SPEED: f64 = 3.0;
pub const POSITION_NOISE: f64 = 0.2;
pub const MAX_VERIFIED_VIEWS: usize = 8;
pub const MAX_REFERENCE_CROPS: usize = 2;
pub const IDENTITY_EVIDENCE_FRAMES: usize = 3;
pub const IDENTITY_RETRY_INTERVAL: f64 = 0.3;
pub const IDENTITY_OTHER_RETRY_MAX: f64 = 1.2;
pub const IDENTITY_SCORE_IMPROVEMENT: f64 = 0.08;
pub const REFERENCE_CROP_DUPLICATE_SIMILARITY: f64 = 0.98;
pub const LOCAL_REACQUIRE_MARGIN: f64 = 0.03;
pub const CLIP_SELECT_MIN_SIM: f64 = 0.2;
pub const MAX_LOCAL_VIEWS: usize = 4;
pub const LOCAL_VIEW_MIN_CONFIDENCE: f64 = 0.75;
pub const LOCAL_VIEW_MAX_DUP_SIM: f64 = 0.95;
pub const LOCAL_VIEW_CONFIRM_HITS: usize = 3;
pub const BACK_VIEW_MIN_TRUSTED_SIM: f64 = 0.35;
pub const BACK_VIEW_MIN_LOCAL_SIM: f64 = 0.85;
pub const DEFAULT_VLM_MIN_SIMILARITY: f64 = 0.45;
pub const VERIFIED_COMMIT_WINDOW_S: f64 = 0.5;
pub const CROWD_OVERLAP_IOU: f64 = 0.15;

/// Persistent cross-frame ID check: synthetic intake fallback `det_*` IDs are non-persistent.
#[inline]
pub fn is_stable_track_id(id: &str) -> bool {
    let trimmed = id.trim();
    !trimmed.is_empty() && !trimmed.starts_with("det_")
}

pub fn normalize_dino(v: &[f32]) -> Result<Vec<f32>, &'static str> {
    if v.is_empty() {
        return Err("empty dino feature");
    }
    if v.len() != 384 {
        return Err("provided DINO appearance feature must have 384 values");
    }
    normalize_vec(v).ok_or("invalid provided DINO appearance feature")
}

fn ema_blend_in_place(dst: &mut Option<Vec<f32>>, src: &[f32], alpha: f64) {
    match dst {
        Some(prev) if prev.len() == src.len() => {
            let a = alpha as f32;
            let b = (1.0 - alpha) as f32;
            for (o, &n) in prev.iter_mut().zip(src.iter()) {
                *o = a * n + b * *o;
            }
            if !normalize_vec_in_place(prev) {
                prev.copy_from_slice(src);
            }
        }
        _ => *dst = Some(src.to_vec()),
    }
}

/// Adaptive 1-Euro smoothing factor scaled by target speed (m/s) and detection confidence.
#[inline]
fn one_euro_alpha(dt: f64, speed_mps: f64, confidence: f64) -> f64 {
    let dt_c = dt.clamp(0.01, 1.0);
    let conf_scale = if confidence.is_finite() {
        confidence.clamp(0.25, 1.0)
    } else {
        1.0
    };
    let cutoff = (ONE_EURO_MIN_CUTOFF_HZ + ONE_EURO_BETA * speed_mps.max(0.0)) * conf_scale;
    let tau = 1.0 / (2.0 * std::f64::consts::PI * cutoff.max(0.1));
    (1.0 / (1.0 + tau / dt_c)).clamp(0.12, 0.46)
}

/// Dynamic Appearance rate (Deep OC-SORT, ICIP 2023): attenuates blurred low-confidence updates.
#[inline]
fn dynamic_app_alpha(confidence: f64) -> f64 {
    if !confidence.is_finite() {
        return APPEARANCE_ALPHA;
    }
    APPEARANCE_ALPHA * ((confidence - 0.55) / 0.45).clamp(0.0, 1.0)
}

#[derive(Debug, Clone)]
pub struct TrackedPerson {
    pub position: Option<[f64; 3]>,
    pub last_raw_pos: Option<[f64; 3]>,
    pub velocity: [f64; 2],
    pub filtered_speed_mps: f64,
    pub last_seen: f64,
    pub last_seen_mono: f64,
    pub last_position_mono: f64,
    pub observation_ts: Option<f64>,
    pub confidence: f64,
    pub appearance: Option<Vec<f32>>,
    pub dino_feat: Option<Vec<f32>>,
    pub dino_reference: Option<Vec<f32>>,
    pub dino_verified_views: Vec<Vec<f32>>,
    pub dino_local_views: Vec<Vec<f32>>,
    pub bbox: Option<[f64; 4]>,
    pub obj_id: Option<String>,
    pub identity_id: String,
}

#[derive(Debug, Clone)]
pub struct PendingIdentity {
    pub object: CandidateSnapshot,
    pub crop: ImageBgr,
    pub reference_crop: ImageBgr,
    pub reference_crops: Vec<ImageBgr>,
    pub crops: Vec<ImageBgr>,
    pub feature: Vec<f32>,
    pub score: f64,
}

#[derive(Debug, Clone, Default)]
struct IdentityRetryState {
    attempts: u32,
    score: f64,
}

#[derive(Debug, Clone, Default)]
pub struct ReidStats {
    pub clip_fallback: u64,
    pub motion_dominant: u64,
    pub lost: u64,
    pub dino_match: u64,
    pub dino_rejected: u64,
    pub track_continuation: u64,
}

#[derive(Debug, Clone)]
pub struct PersonTracker {
    pub follow_distance: f64,
    pub lost_timeout: f64,
    person: Option<TrackedPerson>,
    last_raw_pos_ts: Option<f64>,
    description: String,
    target_selected: bool,
    observation_context_valid: bool,
    context_reacquisition_pending: bool,
    observation_accepted: bool,
    observation_reason: String,
    has_clip: bool,
    has_dino: bool,
    dino_min_similarity: f64,
    dino_vlm_min_similarity: f64,
    dino_margin: f64,
    red_zone_drop: bool,
    auto_vlm_enabled: bool,
    commit_window_s: f64,
    consecutive_id_hits: usize,
    last_identity_zone: IdentityZone,
    current_frame_has_position: bool,
    dino_similarity: Option<f64>,
    dino_event: String,
    reacquire_id: Option<String>,
    reacquire_count: usize,
    reacquire_ts: Option<f64>,
    reacquire_pos: Option<[f64; 3]>,
    reacquire_crops: Vec<ImageBgr>,
    reference_crop: Option<ImageBgr>,
    reference_views: Vec<identity::ReferenceView>,
    pending_identity: Option<PendingIdentity>,
    pending_zone: Option<IdentityZone>,
    pending_created_mono: f64,
    verified_identity: Option<PendingIdentity>,
    verified_reply_mono: Option<f64>,
    verified_last_seen_ts: Option<f64>,
    verified_last_pos: Option<[f64; 3]>,
    pending_verified_commit: bool,
    identity_retry_until: HashMap<String, f64>,
    identity_retry_state: HashMap<String, IdentityRetryState>,
    co_visible_ids: HashMap<String, f64>,
    reid_stats: ReidStats,
}

impl PersonTracker {
    pub fn new(
        follow_distance: f64,
        lost_timeout: f64,
        dino_min_similarity: f64,
        dino_margin: f64,
    ) -> Self {
        Self {
            follow_distance,
            lost_timeout,
            person: None,
            last_raw_pos_ts: None,
            description: String::new(),
            target_selected: false,
            observation_context_valid: false,
            context_reacquisition_pending: false,
            observation_accepted: false,
            observation_reason: String::new(),
            has_clip: false,
            has_dino: false,
            dino_min_similarity,
            dino_vlm_min_similarity: DEFAULT_VLM_MIN_SIMILARITY,
            dino_margin,
            red_zone_drop: false,
            auto_vlm_enabled: true,
            commit_window_s: VERIFIED_COMMIT_WINDOW_S,
            consecutive_id_hits: 0,
            last_identity_zone: IdentityZone::Green,
            current_frame_has_position: false,
            dino_similarity: None,
            dino_event: "disabled".to_owned(),
            reacquire_id: None,
            reacquire_count: 0,
            reacquire_ts: None,
            reacquire_pos: None,
            reacquire_crops: Vec::new(),
            reference_crop: None,
            reference_views: Vec::new(),
            pending_identity: None,
            pending_zone: None,
            pending_created_mono: 0.0,
            verified_identity: None,
            verified_reply_mono: None,
            verified_last_seen_ts: None,
            verified_last_pos: None,
            pending_verified_commit: false,
            identity_retry_until: HashMap::new(),
            identity_retry_state: HashMap::new(),
            co_visible_ids: HashMap::new(),
            reid_stats: ReidStats::default(),
        }
    }

    pub fn set_capabilities(&mut self, has_clip: bool, has_dino: bool) {
        self.has_clip = has_clip;
        self.has_dino = has_dino;
        if has_dino && self.dino_event == "disabled" {
            self.dino_event = "ready".to_owned();
        } else if !has_dino && self.person.is_none() {
            self.dino_event = "disabled".to_owned();
        }
    }

    pub fn set_description(&mut self, description: &str) {
        self.description = description.to_owned();
    }

    pub fn description(&self) -> &str {
        &self.description
    }

    pub fn target_selected(&self) -> bool {
        self.target_selected
    }

    pub fn has_image_selector(&self) -> bool {
        self.has_clip
    }

    pub fn has_dino_encoder(&self) -> bool {
        self.has_dino
    }

    pub fn has_identity_reference(&self) -> bool {
        self.person
            .as_ref()
            .is_some_and(|p| p.dino_reference.is_some())
    }

    pub fn current_bbox(&self) -> Option<[f64; 4]> {
        self.person.as_ref().and_then(|p| p.bbox)
    }

    pub fn last_seen_mono(&self) -> f64 {
        self.person.as_ref().map_or(0.0, |p| p.last_seen_mono)
    }

    pub fn current_obj_id(&self) -> Option<&str> {
        self.person.as_ref().and_then(|p| p.obj_id.as_deref())
    }

    pub fn current_velocity(&self) -> Option<[f64; 2]> {
        self.person.as_ref().map(|p| p.velocity)
    }

    pub fn current_dino_feat(&self) -> Option<&[f32]> {
        self.person.as_ref().and_then(|p| p.dino_feat.as_deref())
    }

    pub fn set_tri_zone_policy(
        &mut self,
        vlm_min_sim: f64,
        commit_window_s: f64,
        red_zone_drop: bool,
    ) {
        if vlm_min_sim.is_finite() {
            self.dino_vlm_min_similarity = vlm_min_sim.clamp(0.0, 1.0);
        }
        if commit_window_s.is_finite() && commit_window_s > 0.0 {
            self.commit_window_s = commit_window_s;
        }
        self.red_zone_drop = red_zone_drop;
    }

    pub fn set_auto_vlm_enabled(&mut self, enabled: bool) {
        self.auto_vlm_enabled = enabled;
        if !enabled && self.red_zone_drop {
            self.pending_identity = None;
            self.pending_zone = None;
        }
    }

    pub fn last_identity_zone(&self) -> IdentityZone {
        self.last_identity_zone
    }

    pub fn pending_identity_meta(&self) -> Option<(&str, Option<f64>, IdentityZone, f64)> {
        let pending = self.pending_identity.as_ref()?;
        let ts = valid_ts(pending.object.ts);
        let zone = self.pending_zone.unwrap_or(IdentityZone::Yellow);
        Some((
            pending.object.id.as_str(),
            ts,
            zone,
            self.pending_created_mono,
        ))
    }

    pub fn current_frame_has_position(&self) -> bool {
        self.current_frame_has_position
    }

    pub fn last_position_mono(&self) -> f64 {
        self.person.as_ref().map_or(0.0, |p| p.last_position_mono)
    }

    pub fn local_view_count(&self) -> usize {
        self.person.as_ref().map_or(0, |p| p.dino_local_views.len())
    }

    pub fn verified_view_count(&self) -> usize {
        self.person
            .as_ref()
            .map_or(0, |p| p.dino_verified_views.len())
    }

    pub fn clear_pending_identity_infra(&mut self) {
        self.pending_identity = None;
        self.pending_zone = None;
        self.pending_created_mono = 0.0;
        self.clear_verified_auth();
        self.reset_reacquire();
    }

    fn clear_verified_auth(&mut self) {
        self.verified_identity = None;
        self.verified_reply_mono = None;
        self.verified_last_seen_ts = None;
        self.verified_last_pos = None;
        self.pending_verified_commit = false;
    }

    pub fn lock_target_with_context(
        &mut self,
        obj: &CandidateSnapshot,
        crop: Option<&ImageBgr>,
        scene_objects: &[CandidateSnapshot],
        now_wall: f64,
        now_mono: f64,
    ) {
        self.lock_target(obj, crop, now_wall, now_mono);
        let persons: Vec<&CandidateSnapshot> = scene_objects
            .iter()
            .filter(|o| is_person_label(&o.label))
            .collect();
        self.remember_co_visible(&persons, obj);
    }

    pub fn lock_target(
        &mut self,
        obj: &CandidateSnapshot,
        crop: Option<&ImageBgr>,
        now_wall: f64,
        now_mono: f64,
    ) {
        let pos = valid_pos(obj.position);
        let appearance = obj.clip_feature.as_deref().and_then(normalize_vec);
        let dino_feat = obj
            .dino_feature
            .as_deref()
            .and_then(|v| normalize_dino(v).ok());

        self.last_raw_pos_ts = pos.and_then(|_| valid_ts(obj.ts));
        self.person = Some(TrackedPerson {
            position: pos,
            last_raw_pos: pos,
            velocity: [0.0, 0.0],
            filtered_speed_mps: 0.0,
            last_seen: now_wall,
            last_seen_mono: now_mono,
            last_position_mono: if pos.is_some() { now_mono } else { 0.0 },
            observation_ts: valid_ts(obj.ts),
            confidence: obj.confidence,
            appearance,
            dino_reference: dino_feat.clone(),
            dino_feat: dino_feat.clone(),
            dino_verified_views: Vec::new(),
            dino_local_views: Vec::new(),
            bbox: Some(obj.bbox),
            obj_id: (!obj.id.trim().is_empty()).then(|| obj.id.trim().to_owned()),
            identity_id: Uuid::new_v4().simple().to_string(),
        });
        self.target_selected = true;
        self.observation_context_valid = true;
        self.context_reacquisition_pending = false;
        self.observation_accepted = true;
        self.observation_reason.clear();
        self.current_frame_has_position = pos.is_some();
        self.consecutive_id_hits = if is_stable_track_id(&obj.id) { 1 } else { 0 };
        self.last_identity_zone = IdentityZone::Green;
        self.reference_crop = crop.cloned();
        self.reference_views.clear();
        self.pending_identity = None;
        self.pending_zone = None;
        self.pending_created_mono = 0.0;
        self.clear_verified_auth();
        self.identity_retry_until.clear();
        self.identity_retry_state.clear();
        self.co_visible_ids.clear();
        self.reset_reacquire();
        self.dino_event = if dino_feat.is_some() {
            "locked".to_owned()
        } else if self.has_dino {
            "ready".to_owned()
        } else {
            "disabled".to_owned()
        };
        self.dino_similarity = dino_feat.as_ref().map(|_| 1.0);
    }

    pub fn update(
        &mut self,
        scene_objects: &[CandidateSnapshot],
        rgb_frame: Option<&ImageBgr>,
        now_wall: f64,
        now_mono: f64,
    ) -> bool {
        self.observation_accepted = false;
        self.observation_reason.clear();
        self.current_frame_has_position = false;
        self.pending_verified_commit = false;
        let persons: Vec<&CandidateSnapshot> = scene_objects
            .iter()
            .filter(|o| is_person_label(&o.label))
            .collect();
        if persons.is_empty() {
            self.reset_reacquire();
            self.pending_identity = None;
            self.pending_zone = None;
            self.pending_created_mono = 0.0;
            self.clear_verified_auth();
            let cur_id = self
                .person
                .as_ref()
                .and_then(|p| p.obj_id.as_deref())
                .unwrap_or("");
            self.identity_retry_until.retain(|k, _| k == cur_id);
            self.identity_retry_state.retain(|k, _| k == cur_id);
            self.dino_similarity = None;
            if self.has_identity_reference() || self.has_dino {
                self.dino_event = "target_absent".to_owned();
            }
            return false;
        }

        let frame_ts = persons
            .iter()
            .filter_map(|p| valid_ts(p.ts))
            .reduce(f64::max);

        // Refresh timestamps of currently visible co-bystanders and expire timed-out ones even when target is hidden.
        if let Some(fts) = frame_ts {
            let cur_id_ref = self
                .person
                .as_ref()
                .and_then(|p| p.obj_id.as_deref())
                .unwrap_or("");
            for p in &persons {
                if is_stable_track_id(&p.id)
                    && p.id != cur_id_ref
                    && self.co_visible_ids.contains_key(&p.id)
                {
                    if let Some(pts) = valid_ts(p.ts) {
                        self.co_visible_ids.insert(p.id.clone(), pts);
                    }
                }
            }
            self.co_visible_ids
                .retain(|_, ts| fts - *ts <= self.lost_timeout);
        }

        let visible_ids: HashSet<&str> = persons.iter().map(|p| p.id.as_str()).collect();
        let visible_ts: HashMap<&str, Option<f64>> = persons
            .iter()
            .map(|p| (p.id.as_str(), valid_ts(p.ts)))
            .collect();
        let cur_id = self
            .person
            .as_ref()
            .and_then(|p| p.obj_id.as_deref())
            .unwrap_or("")
            .to_owned();
        // Prune vanished tracks and expired backoffs (t >= until) so recovered tracks can re-enter Green paths.
        self.identity_retry_until.retain(|k, until| {
            if let Some(&cand_ts) = visible_ts.get(k.as_str()) {
                cand_ts.is_none_or(|t| t < *until)
            } else if k == &cur_id {
                frame_ts.is_none_or(|t| t < *until)
            } else {
                false
            }
        });
        self.identity_retry_state
            .retain(|k, _| visible_ids.contains(k.as_str()) || k == &cur_id);
        if self
            .pending_identity
            .as_ref()
            .is_some_and(|p| !visible_ids.contains(p.object.id.as_str()))
        {
            self.pending_identity = None;
            self.pending_zone = None;
            self.pending_created_mono = 0.0;
            self.reset_reacquire();
        }
        if self
            .verified_identity
            .as_ref()
            .is_some_and(|v| !visible_ids.contains(v.object.id.as_str()))
        {
            self.clear_verified_auth();
        }
        if self
            .verified_reply_mono
            .is_some_and(|rm| now_mono > 0.0 && now_mono - rm > self.commit_window_s)
        {
            self.clear_verified_auth();
        }

        if self.person.is_none() {
            self.observation_reason = "no_locked_target".to_owned();
            return false;
        }

        let Some((matched_idx, precomputed_dino)) = self.match_person(&persons, rgb_frame, now_mono)
        else {
            return false;
        };
        let matched = persons[matched_idx];
        let crowd_overlap = persons.iter().enumerate().any(|(i, p)| {
            i != matched_idx && bbox_iou_f64(p.bbox, matched.bbox) > CROWD_OVERLAP_IOU
        });
        self.observation_accepted = self.update_tracked(
            matched,
            precomputed_dino,
            rgb_frame,
            crowd_overlap,
            now_wall,
            now_mono,
        );
        self.pending_verified_commit = false;
        if self.observation_accepted {
            self.remember_co_visible(&persons, matched);
        }
        self.observation_accepted
    }

    fn adaptive_reid_threshold(n_candidates: usize) -> f64 {
        if n_candidates <= 2 {
            return REID_THRESHOLD_SPARSE;
        }
        if n_candidates >= 5 {
            return REID_THRESHOLD_DENSE;
        }
        let t = ((n_candidates - 2) as f64) / 3.0;
        REID_THRESHOLD_SPARSE + t * (REID_THRESHOLD_DENSE - REID_THRESHOLD_SPARSE)
    }

    fn predict_position(&self, dt: f64) -> Option<[f64; 3]> {
        let person = self.person.as_ref()?;
        let pos = person.position?;
        Some([
            pos[0] + person.velocity[0] * dt,
            pos[1] + person.velocity[1] * dt,
            pos[2],
        ])
    }

    fn position_gap(&self, ts: Option<f64>) -> f64 {
        ts.zip(self.last_raw_pos_ts)
            .map_or(0.0, |(now, last)| (now - last).max(0.0))
    }

    fn near_predicted(&self, position: [f64; 3], source_ts: f64) -> bool {
        if !self.observation_context_valid {
            return false;
        }
        let gap = self.position_gap(valid_ts(source_ts));
        let Some(pred) = self.predict_position(gap.min(MOTION_PREDICT_DT)) else {
            return false;
        };
        let dist = (position[0] - pred[0]).hypot(position[1] - pred[1]);
        dist <= POSITION_NOISE + MAX_PERSON_SPEED * gap
    }

    fn match_person(
        &mut self,
        persons: &[&CandidateSnapshot],
        rgb_frame: Option<&ImageBgr>,
        now_mono: f64,
    ) -> Option<(usize, Option<Vec<f32>>)> {
        if self.has_identity_reference() {
            return self.match_dino(persons, rgb_frame, now_mono);
        }

        let person_obj_id = self
            .person
            .as_ref()
            .and_then(|p| p.obj_id.as_deref())
            .unwrap_or("");
        if !person_obj_id.is_empty() {
            for (idx, p) in persons.iter().enumerate() {
                if p.id == person_obj_id {
                    self.reset_reacquire();
                    self.last_identity_zone = IdentityZone::Green;
                    return Some((idx, None));
                }
            }
        }

        let prev_pos = self.person.as_ref().and_then(|p| p.position);
        let prev_ts = self.person.as_ref().and_then(|p| p.observation_ts);
        let mut motion_candidates: Vec<(f64, usize)> = Vec::new();
        if prev_pos.is_some() {
            for (idx, p) in persons.iter().enumerate() {
                if self.co_visible_ids.contains_key(&p.id) {
                    continue;
                }
                let Some(pos) = valid_pos(p.position) else {
                    continue;
                };
                let ts = valid_ts(p.ts);
                if ts.zip(prev_ts).is_some_and(|(t, prev)| t <= prev) {
                    continue;
                }
                let gap = self.position_gap(ts);
                let Some(pred) = self.predict_position(gap.min(MOTION_PREDICT_DT)) else {
                    continue;
                };
                let dist = (pos[0] - pred[0]).hypot(pos[1] - pred[1]);
                let radius =
                    MATCH_DIST_THRESHOLD + MAX_PERSON_SPEED * (gap - MOTION_PREDICT_DT).max(0.0);
                if dist < radius {
                    motion_candidates.push((dist, idx));
                }
            }
            motion_candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        }

        if person_obj_id.is_empty() && !motion_candidates.is_empty() {
            self.reset_reacquire();
            return if motion_candidates.len() == 1 {
                Some((motion_candidates[0].1, None))
            } else {
                None
            };
        }

        let anon: Vec<usize> = motion_candidates
            .iter()
            .filter_map(|&(_, idx)| persons[idx].id.trim().is_empty().then_some(idx))
            .collect();
        if motion_candidates.len() == 1 && anon.len() == 1 {
            self.reset_reacquire();
            return Some((anon[0], None));
        }

        if rgb_frame.is_some() {
            if let Some(ref target_app) = self.person.as_ref().and_then(|p| p.appearance.clone()) {
                let reid_thr = Self::adaptive_reid_threshold(persons.len());
                let mut best_score = reid_thr;
                let mut best_idx: Option<usize> = None;
                for (idx, p) in persons.iter().enumerate() {
                    if self.co_visible_ids.contains_key(&p.id) {
                        continue;
                    }
                    let Some(feat) = p.clip_feature.as_deref().and_then(normalize_vec) else {
                        continue;
                    };
                    let score = cosine_dot(target_app, &feat);
                    if score > best_score {
                        best_score = score;
                        best_idx = Some(idx);
                    }
                }
                if let Some(idx) = best_idx {
                    if !self.confirm_reacquire(persons[idx], false, None) {
                        return None;
                    }
                    self.reid_stats.clip_fallback += 1;
                    return Some((idx, None));
                }
            }
        }

        self.motion_reacquire(persons, &motion_candidates)
            .map(|idx| (idx, None))
    }

    fn motion_reacquire(
        &mut self,
        persons: &[&CandidateSnapshot],
        motion_candidates: &[(f64, usize)],
    ) -> Option<usize> {
        if motion_candidates.len() != 1 {
            self.reset_reacquire();
            self.reid_stats.lost += 1;
            return None;
        }
        let idx = motion_candidates[0].1;
        let candidate = persons[idx];
        if self.reacquire_id.as_deref() != Some(candidate.id.as_str()) {
            let prev = self.person.as_ref().and_then(|p| p.observation_ts);
            let gap = match (valid_ts(candidate.ts), prev) {
                (Some(t), Some(p)) => (t - p).max(0.0),
                _ => 0.0,
            };
            let near = valid_pos(candidate.position)
                .is_some_and(|pos| self.near_predicted(pos, candidate.ts));
            if near && gap <= TRACK_CONTINUATION_GAP {
                self.reset_reacquire();
                self.reid_stats.track_continuation += 1;
                return Some(idx);
            }
            if !near || gap > REACQUIRE_GAP {
                self.reset_reacquire();
                self.reid_stats.lost += 1;
                return None;
            }
        }
        if !self.confirm_reacquire(candidate, false, None) {
            return None;
        }
        self.reset_reacquire();
        self.reid_stats.motion_dominant += 1;
        Some(idx)
    }

    fn remember_co_visible(&mut self, persons: &[&CandidateSnapshot], target: &CandidateSnapshot) {
        let Some(ts) = valid_ts(target.ts) else {
            return;
        };
        for p in persons {
            if is_stable_track_id(&p.id) && p.id != target.id {
                self.co_visible_ids.insert(p.id.clone(), ts);
            }
        }
        self.co_visible_ids.remove(&target.id);
        self.co_visible_ids
            .retain(|_, v| ts - *v <= self.lost_timeout);
    }

    fn update_kinematics(
        &mut self,
        np: [f64; 3],
        obs_ts: Option<f64>,
        confidence: f64,
        dino_active: bool,
    ) -> bool {
        let old_smoothed = self.person.as_ref().and_then(|p| p.position);
        let old_raw = self
            .person
            .as_ref()
            .and_then(|p| p.last_raw_pos)
            .or(old_smoothed);
        if let Some(os) = old_smoothed {
            let mut after_gap = false;
            let mut pos_dt = 0.067_f64;
            if let (Some(ts), Some(pts), Some(oraw)) = (obs_ts, self.last_raw_pos_ts, old_raw) {
                let dt = ts - pts;
                if (np[0] - oraw[0]).hypot(np[1] - oraw[1]) > MAX_PERSON_SPEED * dt + POSITION_NOISE
                {
                    self.observation_reason = "position_rejected".to_owned();
                    if dino_active || self.has_dino {
                        self.dino_event = "position_rejected".to_owned();
                    }
                    return false;
                }
                pos_dt = dt;
                after_gap = dt > REACQUIRE_GAP;
                if let Some(ref mut p) = self.person {
                    if after_gap {
                        p.velocity = [0.0, 0.0];
                        p.filtered_speed_mps = 0.0;
                    } else {
                        // Clamp minimum dt and speed so burst sensor timestamps cannot explode velocity.
                        let dt_vel = dt.max(0.05);
                        let mut ivx = (np[0] - oraw[0]) / dt_vel;
                        let mut ivy = (np[1] - oraw[1]) / dt_vel;
                        let ispd = ivx.hypot(ivy);
                        if ispd > MAX_PERSON_SPEED {
                            let s = MAX_PERSON_SPEED / ispd;
                            ivx *= s;
                            ivy *= s;
                        }
                        p.velocity = [
                            ivx * 0.3 + p.velocity[0] * 0.7,
                            ivy * 0.3 + p.velocity[1] * 0.7,
                        ];
                        // One Euro derivative low-pass filter guards cutoff against transient jitter spikes.
                        let tau_d = 1.0 / (2.0 * std::f64::consts::PI * ONE_EURO_D_CUTOFF_HZ);
                        let alpha_d =
                            (1.0 / (1.0 + tau_d / pos_dt.clamp(0.01, 1.0))).clamp(0.05, 0.70);
                        p.filtered_speed_mps = alpha_d * ispd.min(MAX_PERSON_SPEED)
                            + (1.0 - alpha_d) * p.filtered_speed_mps;
                    }
                }
            }
            let speed = self.person.as_ref().map_or(0.0, |p| p.filtered_speed_mps);
            let a = if after_gap || !self.observation_context_valid {
                1.0
            } else {
                one_euro_alpha(pos_dt, speed, confidence)
            };
            if let Some(ref mut p) = self.person {
                p.position = Some([
                    a * np[0] + (1.0 - a) * os[0],
                    a * np[1] + (1.0 - a) * os[1],
                    a * np[2] + (1.0 - a) * os[2],
                ]);
            }
        } else if let Some(ref mut p) = self.person {
            p.position = Some(np);
            p.velocity = [0.0, 0.0];
            p.filtered_speed_mps = 0.0;
        }
        if let Some(ref mut p) = self.person {
            p.last_raw_pos = Some(np);
            self.last_raw_pos_ts = obs_ts;
        }
        true
    }

    fn update_appearance_features(
        &mut self,
        obj: &CandidateSnapshot,
        fresh_dino: Option<&[f32]>,
        verified_commit: bool,
        crowd_overlap: bool,
        dino_active: bool,
    ) {
        let allow_blend = verified_commit || (!crowd_overlap && obj.confidence >= 0.55);
        let app_alpha = if verified_commit {
            APPEARANCE_ALPHA
        } else {
            dynamic_app_alpha(obj.confidence)
        };
        let person = self.person.as_mut().expect("person exists");

        if !dino_active {
            if let Some(clip_feat) = obj.clip_feature.as_deref().and_then(normalize_vec) {
                if person.appearance.is_none() {
                    person.appearance = Some(clip_feat);
                } else if allow_blend && app_alpha > 0.0 {
                    ema_blend_in_place(&mut person.appearance, &clip_feat, app_alpha);
                }
            }
        }
        if let Some(dino_feat) = fresh_dino {
            if person.dino_feat.is_none() {
                person.dino_feat = Some(dino_feat.to_vec());
            } else if allow_blend && app_alpha > 0.0 {
                ema_blend_in_place(&mut person.dino_feat, dino_feat, app_alpha);
            }
        }
    }

    fn maybe_record_local_view(
        &mut self,
        new_id: &str,
        confidence: f64,
        crowd_overlap: bool,
        fresh_dino: Option<&[f32]>,
    ) {
        // Strict Dual-Memory local_views write gate: stable ID >= 3 consecutive hits, active Green,
        // strong anchor floor, high confidence, no overlap, no pending/backoff, novel angle (< 0.95 dup).
        if !(is_stable_track_id(new_id)
            && self.consecutive_id_hits >= LOCAL_VIEW_CONFIRM_HITS
            && self.last_identity_zone == IdentityZone::Green
            && confidence >= LOCAL_VIEW_MIN_CONFIDENCE
            && !crowd_overlap
            && self.pending_identity.is_none()
            && !self.identity_retry_until.contains_key(new_id))
        {
            return;
        }
        let Some(feat) = fresh_dino else {
            return;
        };
        let Some(ref mut person) = self.person else {
            return;
        };
        let Some(ref anchor) = person.dino_reference else {
            return;
        };
        let anchor_sim = cosine_dot(anchor, feat);
        if anchor_sim < self.dino_min_similarity.max(0.65) {
            return;
        }
        let dup = anchor_sim >= LOCAL_VIEW_MAX_DUP_SIM
            || person
                .dino_verified_views
                .iter()
                .any(|v| cosine_dot(v, feat) >= LOCAL_VIEW_MAX_DUP_SIM)
            || person
                .dino_local_views
                .iter()
                .any(|v| cosine_dot(v, feat) >= LOCAL_VIEW_MAX_DUP_SIM);
        if !dup {
            person.dino_local_views.push(feat.to_vec());
            if person.dino_local_views.len() > MAX_LOCAL_VIEWS {
                person.dino_local_views.remove(0);
            }
        }
    }

    fn update_tracked(
        &mut self,
        obj: &CandidateSnapshot,
        precomputed_dino: Option<Vec<f32>>,
        rgb_frame: Option<&ImageBgr>,
        crowd_overlap: bool,
        now_wall: f64,
        now_mono: f64,
    ) -> bool {
        let obs_ts = valid_ts(obj.ts);
        let prev_ts = self.person.as_ref().and_then(|p| p.observation_ts);
        if let Some(pts) = prev_ts {
            if obs_ts.is_none_or(|t| t <= pts) {
                self.observation_reason = "stale_observation".to_owned();
                return false;
            }
        }

        let new_pos = valid_pos(obj.position);
        let dino_active = self.has_identity_reference();
        if let Some(np) = new_pos {
            if !self.update_kinematics(np, obs_ts, obj.confidence, dino_active) {
                return false;
            }
        }

        let verified_commit = if self.pending_verified_commit {
            self.verified_identity
                .as_ref()
                .filter(|v| v.object.id == obj.id)
                .cloned()
        } else {
            None
        };
        let old_stable_id = self
            .person
            .as_ref()
            .and_then(|p| p.obj_id.as_deref())
            .filter(|id| is_stable_track_id(id))
            .map(str::to_owned);
        let new_id_trimmed = obj.id.trim();
        if is_stable_track_id(new_id_trimmed) {
            if old_stable_id.as_deref() == Some(new_id_trimmed) {
                self.consecutive_id_hits += 1;
            } else {
                self.consecutive_id_hits = 1;
            }
        } else {
            self.consecutive_id_hits = 0;
        }
        self.current_frame_has_position = new_pos.is_some();

        {
            let person = self.person.as_mut().expect("person exists");
            person.last_seen = now_wall;
            person.last_seen_mono = now_mono;
            if new_pos.is_some() {
                person.last_position_mono = now_mono;
            }
            person.observation_ts = obs_ts;
            person.confidence = obj.confidence;
            if !new_id_trimmed.is_empty() {
                person.obj_id = Some(new_id_trimmed.to_owned());
            }
            person.bbox = Some(obj.bbox);
            if let Some(ref verified) = verified_commit {
                let duplicate = person.dino_verified_views.iter().any(|v| {
                    cosine_dot(v, &verified.feature) >= REFERENCE_CROP_DUPLICATE_SIMILARITY
                });
                if !duplicate {
                    person.dino_verified_views.push(verified.feature.clone());
                    if person.dino_verified_views.len() > MAX_VERIFIED_VIEWS {
                        person.dino_verified_views.remove(0);
                    }
                }
                person.dino_feat = Some(verified.feature.clone());
            }
        }

        let fresh_dino_norm = precomputed_dino.or_else(|| {
            obj.dino_feature
                .as_deref()
                .and_then(|v| normalize_dino(v).ok())
        });
        if verified_commit.is_some() {
            if let (Some(frame), Some(feature)) = (rgb_frame, fresh_dino_norm.as_deref()) {
                self.retain_reference_crop(frame, obj.bbox, feature);
            }
        }

        self.update_appearance_features(
            obj,
            fresh_dino_norm.as_deref(),
            verified_commit.is_some(),
            crowd_overlap,
            dino_active,
        );
        self.maybe_record_local_view(
            new_id_trimmed,
            obj.confidence,
            crowd_overlap,
            fresh_dino_norm.as_deref(),
        );

        if verified_commit.is_some() || self.verified_identity.is_some() {
            self.clear_verified_auth();
        }
        self.observation_context_valid = true;
        self.context_reacquisition_pending = false;
        true
    }

    pub fn is_lost(&self, now_mono: f64) -> bool {
        let Some(ref person) = self.person else {
            return true;
        };
        (now_mono - person.last_seen_mono) > self.lost_timeout
    }

    pub fn get_person_position(&self, now_mono: f64) -> Option<[f64; 3]> {
        let person = self.person.as_ref()?;
        if !self.observation_context_valid || self.is_lost(now_mono) {
            return None;
        }
        person.position
    }

    pub fn get_follow_waypoint(
        &self,
        robot_pos: [f64; 3],
        now_mono: f64,
        predict_dt: f64,
    ) -> Option<[f64; 3]> {
        if !self.observation_context_valid || self.is_lost(now_mono) {
            return None;
        }
        let person = self.person.as_ref()?;
        let pos = person.position?;
        let px = pos[0] + person.velocity[0] * predict_dt;
        let py = pos[1] + person.velocity[1] * predict_dt;
        let pz = pos[2];
        let dx = robot_pos[0] - px;
        let dy = robot_pos[1] - py;
        let dist = dx.hypot(dy);
        if dist <= self.follow_distance {
            return Some(robot_pos);
        }
        Some([
            px + (dx / dist) * self.follow_distance,
            py + (dy / dist) * self.follow_distance,
            pz,
        ])
    }

    pub fn status_json(&self) -> Value {
        let Some(ref person) = self.person else {
            return Value::Null;
        };
        let backend = if self.has_dino || person.dino_feat.is_some() {
            "dino"
        } else if self.has_clip {
            "clip"
        } else {
            "none"
        };
        let raw_pos = person.last_raw_pos.or(person.position);
        json!({
            "id": person.obj_id,
            "native_track_id": person.obj_id,
            "identity_id": person.identity_id,
            "position": if self.observation_context_valid { person.position } else { None },
            "velocity": person.velocity,
            "last_seen": person.last_seen,
            "last_seen_mono": person.last_seen_mono,
            "confidence": person.confidence,
            "observation_accepted": self.observation_accepted,
            "observation_reason": self.observation_reason,
            "raw_position": if self.observation_context_valid { raw_pos } else { None },
            "appearance_backend": backend,
            "dino_similarity": self.dino_similarity,
            "dino_event": self.dino_event,
            "identity_zone": self.last_identity_zone.as_str(),
            "local_view_count": person.dino_local_views.len(),
            "has_fresh_position": self.current_frame_has_position,
            "identity_retry_until": self.identity_retry_until,
            "reid_stats": {
                "clip_fallback": self.reid_stats.clip_fallback,
                "motion_dominant": self.reid_stats.motion_dominant,
                "lost": self.reid_stats.lost,
                "dino_match": self.reid_stats.dino_match,
                "dino_rejected": self.reid_stats.dino_rejected,
                "track_continuation": self.reid_stats.track_continuation,
            },
        })
    }

    pub fn reset(&mut self) {
        self.person = None;
        self.last_raw_pos_ts = None;
        self.description.clear();
        self.target_selected = false;
        self.observation_context_valid = false;
        self.context_reacquisition_pending = false;
        self.observation_accepted = false;
        self.observation_reason.clear();
        self.consecutive_id_hits = 0;
        self.current_frame_has_position = false;
        self.last_identity_zone = IdentityZone::Green;
        self.reset_reacquire();
        self.reference_crop = None;
        self.reference_views.clear();
        self.pending_identity = None;
        self.pending_zone = None;
        self.pending_created_mono = 0.0;
        self.clear_verified_auth();
        self.identity_retry_until.clear();
        self.identity_retry_state.clear();
        self.co_visible_ids.clear();
        self.dino_similarity = None;
        self.dino_event = if self.has_dino { "ready" } else { "disabled" }.to_owned();
    }

    pub fn reset_observation_context(&mut self) -> bool {
        let Some(ref mut person) = self.person else {
            return false;
        };
        if person.dino_reference.is_none() {
            return false;
        }
        person.position = None;
        person.last_raw_pos = None;
        self.last_raw_pos_ts = None;
        person.velocity = [0.0, 0.0];
        person.last_seen = 0.0;
        person.last_seen_mono = 0.0;
        person.last_position_mono = 0.0;
        person.observation_ts = None;
        person.confidence = 0.0;
        person.bbox = None;
        person.obj_id = None;
        person.dino_local_views.clear();
        self.observation_context_valid = false;
        self.context_reacquisition_pending = true;
        self.observation_accepted = false;
        self.observation_reason = "observation_context_changed".to_owned();
        self.consecutive_id_hits = 0;
        self.current_frame_has_position = false;
        self.reset_reacquire();
        self.pending_identity = None;
        self.pending_zone = None;
        self.pending_created_mono = 0.0;
        self.clear_verified_auth();
        self.identity_retry_until.clear();
        self.identity_retry_state.clear();
        self.co_visible_ids.clear();
        self.dino_similarity = None;
        self.dino_event = "context_changed".to_owned();
        true
    }
}

#[inline]
fn bbox_iou_f64(a: [f64; 4], b: [f64; 4]) -> f64 {
    let ix1 = a[0].max(b[0]);
    let iy1 = a[1].max(b[1]);
    let ix2 = a[2].min(b[2]);
    let iy2 = a[3].min(b[3]);
    let inter = (ix2 - ix1).max(0.0) * (iy2 - iy1).max(0.0);
    let a1 = (a[2] - a[0]).max(0.0) * (a[3] - a[1]).max(0.0);
    let a2 = (b[2] - b[0]).max(0.0) * (b[3] - b[1]).max(0.0);
    let union = (a1 + a2 - inter).max(1e-6);
    inter / union
}

#[inline]
fn valid_pos(pos: Option<[f64; 3]>) -> Option<[f64; 3]> {
    pos.filter(|p| p.iter().all(|v| v.is_finite()))
}

#[inline]
fn valid_ts(ts: f64) -> Option<f64> {
    (ts.is_finite() && ts > 0.0).then_some(ts)
}
