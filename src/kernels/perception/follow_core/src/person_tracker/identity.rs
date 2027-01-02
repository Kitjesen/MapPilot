//! DINO candidate matching, multi-frame evidence, and VLM verification.

use super::*;
use crate::codec::crop_bgr;
use crate::types::IdentityVerdict;

#[derive(Debug, Clone)]
pub(super) struct ReferenceView {
    image: ImageBgr,
    feature: Vec<f32>,
}

struct DinoCandidate {
    trusted: f64,
    local: f64,
    idx: usize,
    gap: f64,
    feature: Vec<f32>,
}

enum VerifiedCommit {
    Matched,
    SkipCandidate,
    NotMatched,
}

impl PersonTracker {
    fn eligible_dino_indices(
        &self,
        persons: &[&CandidateSnapshot],
    ) -> Vec<(usize, f64, Option<f64>)> {
        let Some(ref person) = self.person else {
            return Vec::new();
        };
        let current_id = person.obj_id.as_deref().unwrap_or("");
        let mut indices: Vec<usize> = (0..persons.len()).collect();
        indices.sort_by_key(|&i| persons[i].id != current_id);

        let mut eligible = Vec::new();
        for idx in indices {
            let cand = persons[idx];
            if cand.id != current_id && self.co_visible_ids.contains_key(&cand.id) {
                continue;
            }
            let ts = valid_ts(cand.ts);
            let prev = person.observation_ts;
            if let (Some(t), Some(p)) = (ts, prev) {
                if t <= p {
                    continue;
                }
            }
            let gap = match (ts, prev) {
                (Some(t), Some(p)) => (t - p).max(0.0),
                _ => 0.0,
            };
            let pos = valid_pos(cand.position);
            if self.observation_context_valid {
                let position_gap = self.position_gap(ts);
                if let (Some(pred), Some(p)) = (
                    self.predict_position(position_gap.min(MOTION_PREDICT_DT)),
                    pos,
                ) {
                    let dist = (p[0] - pred[0]).hypot(p[1] - pred[1]);
                    let radius = MATCH_DIST_THRESHOLD
                        + MAX_PERSON_SPEED * (position_gap - MOTION_PREDICT_DT).max(0.0);
                    if dist >= radius {
                        continue;
                    }
                }
            }
            eligible.push((idx, gap, self.identity_retry_until.get(&cand.id).copied()));
        }
        eligible
    }

    fn retry_evidence_improved(&self, candidate_id: &str, score: f64) -> bool {
        let Some(state) = self.identity_retry_state.get(candidate_id) else {
            return false;
        };
        score >= state.score + IDENTITY_SCORE_IMPROVEMENT
            || (state.score < self.dino_min_similarity && score >= self.dino_min_similarity)
    }

    fn score_dino_feature(&self, feature: &[f32]) -> (f64, f64) {
        let Some(ref person) = self.person else {
            return (f64::NEG_INFINITY, f64::NEG_INFINITY);
        };
        let anchor = person
            .dino_reference
            .as_deref()
            .map_or(f64::NEG_INFINITY, |r| cosine_dot(r, feature));
        let trusted = person
            .dino_verified_views
            .iter()
            .map(|rv| cosine_dot(rv, feature))
            .fold(anchor, f64::max);
        let local = person
            .dino_local_views
            .iter()
            .map(|lv| cosine_dot(lv, feature))
            .fold(f64::NEG_INFINITY, f64::max);
        (trusted, local)
    }

    fn check_verified_commit(
        &mut self,
        auth: &PendingIdentity,
        cand: &CandidateSnapshot,
        ts: Option<f64>,
        feature: &[f32],
        g_thr: f64,
    ) -> VerifiedCommit {
        if auth.object.id != cand.id || (self.red_zone_drop && !is_stable_track_id(&cand.id)) {
            return VerifiedCommit::NotMatched;
        }
        if let (Some(t), Some(vt)) = (ts, valid_ts(auth.object.ts)) {
            if t <= vt {
                return VerifiedCommit::SkipCandidate;
            }
            if let Some(last_ts) = self.verified_last_seen_ts {
                if t - last_ts > self.commit_window_s {
                    self.clear_verified_auth();
                    self.reset_reacquire();
                    return VerifiedCommit::SkipCandidate;
                }
            }
            let ref_ts = self.verified_last_seen_ts.unwrap_or(vt);
            let ref_pos = self
                .verified_last_pos
                .or_else(|| valid_pos(auth.object.position));
            if let (Some(p), Some(vp)) = (valid_pos(cand.position), ref_pos) {
                let step_dt = (t - ref_ts).max(0.0);
                if (p[0] - vp[0]).hypot(p[1] - vp[1]) > MAX_PERSON_SPEED * step_dt + POSITION_NOISE
                {
                    self.clear_verified_auth();
                    self.reset_reacquire();
                    return VerifiedCommit::SkipCandidate;
                }
            }
        }
        // Fresh-frame commit checks similarity strictly against the reviewed sample itself.
        let auth_score = cosine_dot(&auth.feature, feature);
        if auth_score >= g_thr {
            self.pending_verified_commit = true;
            self.last_identity_zone = IdentityZone::Green;
            self.dino_similarity = Some(auth_score);
            self.dino_event = "matched".to_owned();
            return VerifiedCommit::Matched;
        }
        self.verified_last_seen_ts = ts;
        if let Some(cp) = valid_pos(cand.position) {
            self.verified_last_pos = Some(cp);
        }
        VerifiedCommit::NotMatched
    }

    fn select_dino_winner(
        &self,
        persons: &[&CandidateSnapshot],
        candidates: &[DinoCandidate],
        has_frame: bool,
    ) -> (usize, bool) {
        let previous_ts = self.person.as_ref().and_then(|p| p.observation_ts);
        let long_absence = previous_ts.is_some_and(|prev| {
            candidates
                .iter()
                .any(|c| valid_ts(persons[c.idx].ts).is_some_and(|t| t - prev > REACQUIRE_GAP))
        });
        if has_frame
            && candidates.len() > 1
            && long_absence
            && !self.description.is_empty()
            && self.has_clip
        {
            if let Some((best_ds, ci)) = candidates
                .iter()
                .enumerate()
                .filter_map(|(ci, c)| persons[c.idx].description_score.map(|ds| (ds, ci)))
                .max_by(|a, b| a.0.total_cmp(&b.0))
            {
                if best_ds > CLIP_SELECT_MIN_SIM {
                    return (ci, true);
                }
            }
        }
        (0, false)
    }

    #[allow(clippy::too_many_arguments)]
    fn classify_dino_zone(
        &self,
        persons: &[&CandidateSnapshot],
        best_idx: usize,
        best_gap: f64,
        score: f64,
        local_score: f64,
        local_match: bool,
        current_id: &str,
        y_thr: f64,
    ) -> IdentityZone {
        if local_match {
            return IdentityZone::Green;
        }
        let best = persons[best_idx];
        let crowd_overlap = persons
            .iter()
            .enumerate()
            .any(|(i, p)| i != best_idx && bbox_iou_f64(p.bbox, best.bbox) > CROWD_OVERLAP_IOU);
        let continuity_ok = best.id == current_id
            || (best_gap <= TRACK_CONTINUATION_GAP
                && valid_pos(best.position).is_some_and(|p| self.near_predicted(p, best.ts)));
        let back_view_yellow = !self.context_reacquisition_pending
            && score >= BACK_VIEW_MIN_TRUSTED_SIM
            && score < y_thr
            && local_score >= BACK_VIEW_MIN_LOCAL_SIM
            && !crowd_overlap
            && continuity_ok;
        if score >= y_thr || back_view_yellow {
            IdentityZone::Yellow
        } else {
            IdentityZone::Red
        }
    }

    fn clear_pending_and_accept_green(&mut self, cand_id: &str, score: f64, event: &str) {
        self.pending_identity = None;
        self.pending_zone = None;
        self.pending_created_mono = 0.0;
        self.clear_verified_auth();
        self.reset_reacquire();
        self.identity_retry_state.remove(cand_id);
        self.last_identity_zone = IdentityZone::Green;
        self.dino_similarity = Some(score);
        self.dino_event = event.to_owned();
    }

    pub(super) fn match_dino(
        &mut self,
        persons: &[&CandidateSnapshot],
        frame: Option<&ImageBgr>,
        now_mono: f64,
    ) -> Option<(usize, Option<Vec<f32>>)> {
        self.dino_similarity = None;
        self.pending_verified_commit = false;
        let has_precomputed = persons.iter().any(|p| p.dino_feature.is_some());
        if frame.is_none() && !has_precomputed {
            self.pending_identity = None;
            self.pending_zone = None;
            self.pending_created_mono = 0.0;
            self.clear_verified_auth();
            self.reset_reacquire();
            self.last_identity_zone = IdentityZone::Red;
            self.dino_event = "missing_image".to_owned();
            return None;
        }

        let current_id = self
            .person
            .as_ref()
            .and_then(|p| p.obj_id.as_deref())
            .unwrap_or("")
            .to_owned();
        let g_thr = self.dino_min_similarity;
        let m_thr = self.dino_margin.max(LOCAL_REACQUIRE_MARGIN);
        let y_thr = g_thr.min(self.dino_vlm_min_similarity);
        let eligible = self.eligible_dino_indices(persons);
        let awaiting = self.pending_identity.is_some();
        let continuation_allowed = !awaiting
            && self.verified_identity.is_none()
            && !persons.iter().any(|p| p.id == current_id)
            && !self.identity_retry_until.contains_key(&current_id);

        let authorized = self.verified_identity.clone();
        let mut candidates: Vec<DinoCandidate> = Vec::with_capacity(eligible.len());
        let mut continuations: Vec<(f64, usize, usize)> = Vec::new();
        let mut cooling_down = false;

        for (idx, gap, retry_until) in &eligible {
            let cand = persons[*idx];
            let Some(ref raw_feat) = cand.dino_feature else {
                continue;
            };
            let Ok(feature) = normalize_dino(raw_feat) else {
                continue;
            };

            let (trusted_score, local_score) = self.score_dino_feature(&feature);
            let ts = valid_ts(cand.ts);

            if let Some(ref auth) = authorized {
                match self.check_verified_commit(auth, cand, ts, &feature, g_thr) {
                    VerifiedCommit::Matched => return Some((*idx, Some(feature))),
                    VerifiedCommit::SkipCandidate => continue,
                    VerifiedCommit::NotMatched => {}
                }
            }

            if let (Some(t), Some(until)) = (ts, retry_until) {
                if t < *until && !self.retry_evidence_improved(&cand.id, trusted_score) {
                    cooling_down = true;
                    continue;
                }
            }

            if self.observation_context_valid
                && is_stable_track_id(&cand.id)
                && cand.id == current_id
                && *gap <= REACQUIRE_GAP
                && retry_until.is_none()
                && trusted_score >= g_thr
            {
                self.clear_pending_and_accept_green(&cand.id, trusted_score, "matched");
                self.reid_stats.dino_match += 1;
                return Some((*idx, Some(feature)));
            }

            let cand_pos = candidates.len();
            if continuation_allowed
                && is_stable_track_id(&cand.id)
                && retry_until.is_none()
                && *gap <= TRACK_CONTINUATION_GAP
                && trusted_score >= g_thr
                && valid_pos(cand.position).is_some_and(|pos| self.near_predicted(pos, cand.ts))
            {
                continuations.push((trusted_score, *idx, cand_pos));
            }
            candidates.push(DinoCandidate {
                trusted: trusted_score,
                local: local_score,
                idx: *idx,
                gap: *gap,
                feature,
            });
        }

        if !continuations.is_empty() {
            continuations.sort_by(|a, b| b.0.total_cmp(&a.0));
            let unique_or_margin =
                continuations.len() == 1 || (continuations[0].0 - continuations[1].0) >= m_thr;
            if unique_or_margin {
                let (score, idx, cand_pos) = continuations[0];
                let feat = std::mem::take(&mut candidates[cand_pos].feature);
                self.clear_pending_and_accept_green(&persons[idx].id, score, "continued");
                self.reid_stats.track_continuation += 1;
                return Some((idx, Some(feat)));
            }
        }

        candidates.sort_by(|a, b| b.trusted.total_cmp(&a.trusted));
        if candidates.is_empty() {
            self.reset_reacquire();
            self.last_identity_zone = if awaiting {
                IdentityZone::Yellow
            } else {
                IdentityZone::Red
            };
            if self.dino_event != "encode_failed" {
                self.dino_event = if awaiting {
                    "awaiting_identity_verification"
                } else if cooling_down {
                    "verification_backoff"
                } else {
                    "no_candidate"
                }
                .to_owned();
            }
            return None;
        }

        let (win_ci, text_ranked) = self.select_dino_winner(persons, &candidates, frame.is_some());
        let score = candidates[win_ci].trusted;
        self.dino_similarity = Some(score);

        if !text_ranked && candidates.len() > 1 && (score - candidates[1].trusted) < self.dino_margin
        {
            self.reset_reacquire();
            self.last_identity_zone = IdentityZone::Red;
            self.reid_stats.dino_rejected += 1;
            self.dino_event = "ambiguous".to_owned();
            return None;
        }

        let best_idx = candidates[win_ci].idx;
        let best_gap = candidates[win_ci].gap;
        let local_score = candidates[win_ci].local;
        let best = persons[best_idx];
        let best_id = best.id.as_str();
        let second_score = candidates
            .iter()
            .enumerate()
            .filter(|&(ci, _)| ci != win_ci)
            .map(|(_, row)| row.trusted)
            .fold(f64::NEG_INFINITY, f64::max);

        let local_match = !self.context_reacquisition_pending
            && !text_ranked
            && !self.identity_retry_until.contains_key(best_id)
            && (!self.red_zone_drop || is_stable_track_id(best_id))
            && score >= g_thr
            && (candidates.len() == 1 || (score - second_score) >= m_thr);

        if let Some(ref pending) = self.pending_identity {
            if !local_match
                && (best_id == pending.object.id || score < pending.score + self.dino_margin)
            {
                self.last_identity_zone = IdentityZone::Yellow;
                self.dino_event = "awaiting_identity_verification".to_owned();
                return None;
            }
        }

        let zone = self.classify_dino_zone(
            persons,
            best_idx,
            best_gap,
            score,
            local_score,
            local_match,
            &current_id,
            y_thr,
        );

        if self.red_zone_drop {
            if zone == IdentityZone::Red {
                self.last_identity_zone = IdentityZone::Red;
                self.reid_stats.dino_rejected += 1;
                self.dino_event = "red_rejected".to_owned();
                return None;
            }
            if !is_stable_track_id(best_id) {
                self.last_identity_zone = IdentityZone::Red;
                self.dino_event = "unstable_track_id".to_owned();
                return None;
            }
            if zone == IdentityZone::Yellow && !self.auto_vlm_enabled {
                self.last_identity_zone = IdentityZone::Yellow;
                self.dino_event = "yellow_no_vlm".to_owned();
                return None;
            }
        }

        let crop = frame.and_then(|img| crop_bgr(img, best.bbox, 10));
        if !local_match && (frame.is_none() || crop.is_none() || self.reference_crop.is_none()) {
            self.last_identity_zone = zone;
            self.dino_event = "missing_image".to_owned();
            return None;
        }
        let feature = std::mem::take(&mut candidates[win_ci].feature);

        if !self.confirm_reacquire(best, true, crop.as_ref()) {
            self.last_identity_zone = zone;
            self.dino_event = "confirming".to_owned();
            return None;
        }

        if local_match {
            self.clear_pending_and_accept_green(best_id, score, "matched_local");
            self.reid_stats.dino_match += 1;
            return Some((best_idx, Some(feature)));
        }

        let crop = crop.expect("checked non-local crop");
        let ref_crop = self.reference_crop.clone().expect("checked reference crop");
        let crops = std::mem::take(&mut self.reacquire_crops);
        let reference_crops = self
            .reference_views
            .iter()
            .map(|view| view.image.clone())
            .collect();
        self.pending_identity = Some(PendingIdentity {
            object: best.clone(),
            crop,
            reference_crop: ref_crop,
            reference_crops,
            crops,
            feature,
            score,
        });
        self.pending_zone = Some(zone);
        self.pending_created_mono = now_mono;
        self.last_identity_zone = zone;
        self.reset_reacquire();
        self.dino_event = "awaiting_identity_verification".to_owned();
        None
    }

    pub fn identity_candidate(&self) -> Option<PendingIdentity> {
        self.pending_identity.clone()
    }

    pub fn invalidate_reacquisition(&mut self) {
        self.pending_identity = None;
        self.pending_zone = None;
        self.pending_created_mono = 0.0;
        self.clear_verified_auth();
        self.reset_reacquire();
    }

    pub fn resolve_identity(
        &mut self,
        candidate_id: &str,
        source_ts: Option<f64>,
        verdict: IdentityVerdict,
    ) -> bool {
        self.resolve_identity_at(candidate_id, source_ts, verdict, 0.0)
    }

    pub fn resolve_identity_at(
        &mut self,
        candidate_id: &str,
        source_ts: Option<f64>,
        verdict: IdentityVerdict,
        now_mono: f64,
    ) -> bool {
        let Some(pending) = self.pending_identity.take() else {
            return false;
        };
        if pending.object.id != candidate_id || valid_ts(pending.object.ts) != source_ts {
            self.pending_identity = Some(pending);
            return false;
        }
        self.pending_zone = None;
        self.pending_created_mono = 0.0;
        self.reset_reacquire();
        if verdict == IdentityVerdict::Match {
            self.identity_retry_until.remove(candidate_id);
            self.identity_retry_state.remove(candidate_id);
            self.verified_reply_mono = (now_mono.is_finite() && now_mono > 0.0).then_some(now_mono);
            self.verified_last_seen_ts = valid_ts(pending.object.ts);
            self.verified_last_pos = valid_pos(pending.object.position);
            self.verified_identity = Some(pending);
            self.dino_event = "identity_verified".to_owned();
            return true;
        }
        if let Some(ts) = source_ts {
            let attempts = self
                .identity_retry_state
                .get(candidate_id)
                .map_or(0, |s| s.attempts)
                .saturating_add(1)
                .min(3);
            let interval = (IDENTITY_RETRY_INTERVAL * (2_f64.powi((attempts as i32) - 1)))
                .min(IDENTITY_OTHER_RETRY_MAX);
            self.identity_retry_until
                .insert(candidate_id.to_owned(), ts + interval);
            self.identity_retry_state.insert(
                candidate_id.to_owned(),
                IdentityRetryState {
                    attempts,
                    score: pending.score,
                },
            );
        }
        self.dino_event = if verdict == IdentityVerdict::Other {
            "identity_rejected"
        } else {
            "identity_unknown"
        }
        .to_owned();
        false
    }

    pub(super) fn confirm_reacquire(
        &mut self,
        candidate: &CandidateSnapshot,
        force: bool,
        crop: Option<&ImageBgr>,
    ) -> bool {
        let current_id = self
            .person
            .as_ref()
            .and_then(|p| p.obj_id.as_deref())
            .unwrap_or("");
        if !force && (current_id.is_empty() || candidate.id == current_id) {
            self.reset_reacquire();
            return true;
        }
        if candidate.id.trim().is_empty()
            || (self.red_zone_drop && !is_stable_track_id(&candidate.id))
        {
            self.reset_reacquire();
            return false;
        }
        let pos = valid_pos(candidate.position);
        let ts = valid_ts(candidate.ts);
        if self.reacquire_id.as_deref() == Some(candidate.id.as_str()) {
            if let (Some(t), Some(rt)) = (ts, self.reacquire_ts) {
                if t <= rt {
                    return false;
                }
                if let (Some(p), Some(rp)) = (pos, self.reacquire_pos) {
                    let dt = t - rt;
                    if (p[0] - rp[0]).hypot(p[1] - rp[1]) > MAX_PERSON_SPEED * dt + POSITION_NOISE {
                        self.reset_reacquire();
                        return false;
                    }
                }
            }
            self.reacquire_count += 1;
        } else {
            self.reset_reacquire();
            self.reacquire_id = Some(candidate.id.clone());
            self.reacquire_count = 1;
        }
        self.reacquire_ts = ts;
        self.reacquire_pos = pos;
        if let Some(c) = crop {
            self.reacquire_crops.push(c.clone());
            if self.reacquire_crops.len() > IDENTITY_EVIDENCE_FRAMES {
                self.reacquire_crops.remove(0);
            }
        }
        self.reacquire_count >= REACQUIRE_CONFIRM_FRAMES
    }

    pub(super) fn reset_reacquire(&mut self) {
        self.reacquire_id = None;
        self.reacquire_count = 0;
        self.reacquire_ts = None;
        self.reacquire_pos = None;
        self.reacquire_crops.clear();
    }

    pub(super) fn retain_reference_crop(
        &mut self,
        frame: &ImageBgr,
        bbox: [f64; 4],
        feature: &[f32],
    ) {
        let original = self
            .person
            .as_ref()
            .and_then(|p| p.dino_reference.as_deref());
        let views = &mut self.reference_views;
        if original
            .is_some_and(|orig| cosine_dot(feature, orig) >= REFERENCE_CROP_DUPLICATE_SIMILARITY)
            || views
                .iter()
                .any(|v| cosine_dot(feature, &v.feature) >= REFERENCE_CROP_DUPLICATE_SIMILARITY)
        {
            return;
        }
        let Some(image) = crop_bgr(frame, bbox, 10) else {
            return;
        };
        views.push(ReferenceView {
            image,
            feature: feature.to_vec(),
        });
        if views.len() <= MAX_REFERENCE_CROPS {
            return;
        }

        // Keep the pair with maximum separation from each other and the original anchor.
        let mut best_pair = (0, 1);
        let mut best_score = f64::NEG_INFINITY;
        for (left, a) in views.iter().enumerate() {
            for (right, b) in views.iter().enumerate().skip(left + 1) {
                let mut score = 1.0 - cosine_dot(&a.feature, &b.feature);
                if let Some(orig) = original {
                    score += 1.0 - cosine_dot(orig, &a.feature);
                    score += 1.0 - cosine_dot(orig, &b.feature);
                }
                if score > best_score {
                    best_score = score;
                    best_pair = (left, right);
                }
            }
        }
        for i in (0..views.len()).rev() {
            if i != best_pair.0 && i != best_pair.1 {
                views.remove(i);
            }
        }
    }
}
