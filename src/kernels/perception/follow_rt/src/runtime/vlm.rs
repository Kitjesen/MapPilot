//! VLM selection, CLIP-only selection, candidate review, and identity verification.

use std::sync::Arc;
use std::time::{Duration, Instant};

use lingtu_follow_core::candidates::{
    build_person_review_messages, build_verify_candidate_messages, build_vlm_select_messages,
    parse_identity_verdict, parse_person_review,
};
use lingtu_follow_core::engine::cosine_similarity;
use lingtu_follow_core::{FollowAction, FollowEngine, VerifyOutcome};
use serde_json::Value;

use super::FollowRuntime;

impl FollowRuntime {
    async fn chat_with_budget(
        &self,
        budget_s: f64,
        build_messages: impl FnOnce() -> Value + Send + 'static,
    ) -> Option<String> {
        let vlm = self.vlm.as_ref().filter(|v| v.is_available())?;
        tokio::time::timeout(Duration::from_secs_f64(budget_s.max(0.05)), async {
            let _permit = self.vlm_slot.acquire().await.ok()?;
            let msgs = tokio::task::spawn_blocking(build_messages).await.ok()?;
            vlm.chat(msgs, 0.1).await.ok()
        })
        .await
        .ok()
        .flatten()
    }

    pub(crate) async fn run_vlm_action(self: &Arc<Self>, act: FollowAction) {
        match act {
            FollowAction::RunVlmSelect {
                generation,
                description,
                crops,
                mut clip_scores,
                candidates,
                reference_crop,
                budget_s,
            } => {
                let started = Instant::now();
                let total_budget = Duration::from_secs_f64(budget_s.max(0.05));

                if clip_scores.is_empty() && !crops.is_empty() {
                    if let Some(ref app) = self.appearance {
                        if app.has_clip() {
                            if let Ok((Ok(img_feats), Ok(txt_feats))) =
                                tokio::time::timeout(total_budget, async {
                                    let imgs = app.encode_clip_images(&crops).await;
                                    let txts = app
                                        .encode_clip_text(std::slice::from_ref(&description))
                                        .await;
                                    (imgs, txts)
                                })
                                .await
                            {
                                if let Some(txt) = txt_feats.first() {
                                    clip_scores = img_feats
                                        .iter()
                                        .map(|f| cosine_similarity(f, txt))
                                        .collect();
                                }
                            }
                        }
                    }
                }

                let has_vlm = self.vlm.as_ref().is_some_and(|v| v.is_available());
                let raw_reply = if !has_vlm || crops.is_empty() {
                    None
                } else {
                    let rem_s = total_budget
                        .saturating_sub(started.elapsed())
                        .as_secs_f64();
                    if rem_s <= 0.0 {
                        None
                    } else {
                        let desc = description.clone();
                        let crops_for_vlm = crops.clone();
                        let scores_for_vlm = clip_scores.clone();
                        let ref_for_vlm = reference_crop.clone();
                        self.chat_with_budget(rem_s, move || {
                            build_vlm_select_messages(
                                &desc,
                                &crops_for_vlm,
                                &scores_for_vlm,
                                ref_for_vlm.as_ref(),
                            )
                        })
                        .await
                    }
                };

                let selected = FollowEngine::interpret_vlm_select_with_source(
                    raw_reply.as_deref(),
                    crops.len(),
                    &clip_scores,
                );
                let (selected_idx, select_source) = match selected {
                    Some((i, src)) => (Some(i), src),
                    None => (None, if has_vlm { "vlm" } else { "clip" }),
                };
                let verdict = selected_idx.map(|_| lingtu_follow_core::IdentityVerdict::Match);
                let (now_wall, now_mono) = self.now_times();
                let follow_ups = self.with_engine_mut(|eng| {
                    eng.apply_vlm_select_result_with_source(
                        generation,
                        &description,
                        selected_idx,
                        select_source,
                        verdict,
                        &crops,
                        &candidates,
                        now_wall,
                        now_mono,
                    )
                });
                Box::pin(self.execute_actions(follow_ups)).await;
            }
            FollowAction::RunVlmVerify {
                request_id,
                generation,
                description,
                candidate_id,
                source_ts,
                crop,
                reference_crop,
                reference_crops,
                candidate_crops,
                deadline_mono,
                budget_s,
            } => {
                let outcome = if let Some(ref vlm) = self.vlm {
                    if !vlm.is_available() {
                        VerifyOutcome::Unavailable
                    } else {
                        let slot_wait = (deadline_mono - self.now_times().1).clamp(0.0, budget_s);
                        if slot_wait <= 0.0 {
                            VerifyOutcome::Timeout
                        } else if let Ok(Ok(_permit)) = tokio::time::timeout(
                            Duration::from_secs_f64(slot_wait),
                            self.vlm_slot.acquire(),
                        )
                        .await
                        {
                            let desc = description.clone();
                            let built = tokio::task::spawn_blocking(move || {
                                build_verify_candidate_messages(
                                    &desc,
                                    &crop,
                                    Some(&reference_crop),
                                    &reference_crops,
                                    &candidate_crops,
                                )
                            })
                            .await
                            .unwrap_or_else(|_| Err("vlm_verify_encode_failed".to_owned()));
                            match built {
                                Ok(msgs) => {
                                    let rem = (deadline_mono - self.now_times().1).max(0.0);
                                    if rem <= 0.0 {
                                        VerifyOutcome::Timeout
                                    } else {
                                        match tokio::time::timeout(
                                            Duration::from_secs_f64(rem),
                                            vlm.chat(msgs, 0.1),
                                        )
                                        .await
                                        {
                                            Ok(Ok(reply)) => VerifyOutcome::Verdict(
                                                parse_identity_verdict(&reply),
                                            ),
                                            Ok(Err(_)) => VerifyOutcome::Unavailable,
                                            Err(_) => VerifyOutcome::Timeout,
                                        }
                                    }
                                }
                                Err(_) => VerifyOutcome::Unavailable,
                            }
                        } else {
                            VerifyOutcome::Timeout
                        }
                    }
                } else {
                    VerifyOutcome::Unavailable
                };
                let (_w, now_mono) = self.now_times();
                self.with_engine_mut(|eng| {
                    eng.apply_vlm_verify_result(
                        request_id,
                        generation,
                        &description,
                        &candidate_id,
                        source_ts,
                        outcome,
                        now_mono,
                    )
                });
                let mut slot = self.active_verify.lock();
                if slot.as_ref().is_some_and(|(id, _)| *id == request_id) {
                    *slot = None;
                }
            }
            FollowAction::RunCandidateReview {
                generation,
                follow_task_id,
                observation_sequence,
                image_data_url,
                candidates,
                budget_s,
            } => {
                let expected_ids = candidates
                    .iter()
                    .filter_map(|c| {
                        c.get("target_id")
                            .and_then(Value::as_str)
                            .map(str::to_owned)
                    })
                    .collect::<Vec<_>>();
                let reviews = self
                    .chat_with_budget(budget_s, move || {
                        build_person_review_messages(&image_data_url, &candidates)
                    })
                    .await
                    .map(|reply| parse_person_review(&reply, &expected_ids));
                let (_now_wall, now_mono) = self.now_times();
                self.with_engine_mut(|eng| {
                    eng.apply_candidate_review_result(
                        &follow_task_id,
                        generation,
                        observation_sequence,
                        reviews,
                        now_mono,
                    )
                });
            }
            _ => {}
        }
    }
}
