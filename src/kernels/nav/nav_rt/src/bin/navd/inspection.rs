//! Inspection mission request handler and tick state machine.

use super::*;

impl NavdRuntime {
    pub(super) fn handle_inspection_request(
        &mut self,
        req: &msg::InspectionTaskRequest,
        now_s: f64,
        ack_pub: &lingtu_zenoh_bus::TypedPublisher<msg::InspectionTaskAck>,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
    ) {
        let mono_s = self.start_instant.elapsed().as_secs_f64();
        if !req.request_id.is_empty() {
            if let Some((cached_kind, cached_ok, cached_reason)) =
                self.insp_cmd_cache.get(&req.request_id, mono_s).cloned()
            {
                let (accepted, reason) = if cached_kind == req.kind {
                    (cached_ok, cached_reason)
                } else {
                    (false, "request_id_conflict".to_owned())
                };
                let _ = ack_pub.publish(&msg::InspectionTaskAck {
                    header: now_header("map"),
                    task_id: req.task_id.clone(),
                    request_id: req.request_id.clone(),
                    kind: req.kind,
                    accepted,
                    reason,
                });
                return;
            }
        }
        let (accepted, reason) = match req.kind {
            enums::InspectionCommandKind::START => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else if self.control_mode != enums::NavigationControlMode::AUTONOMY {
                    (
                        false,
                        format!(
                            "control_mode_not_autonomy:{}",
                            control_mode_name(self.control_mode)
                        ),
                    )
                } else if let Some(store) = self.inspection_store.as_ref() {
                    if let Some(route) =
                        store.get(self.map_id.as_bytes(), req.route_id.as_bytes())
                    {
                        match self.inspection_exec.start(
                            route,
                            req.task_id.as_bytes().to_vec(),
                            req.request_id.as_bytes().to_vec(),
                            self.map_id.as_bytes(),
                            self.map_content_epoch.max(1),
                            now_s,
                        ) {
                            Ok(()) => {
                                self.inspection_goal_dispatched = false;
                                (true, "started".to_owned())
                            }
                            Err(err) => (
                                false,
                                String::from_utf8_lossy(&err).into_owned(),
                            ),
                        }
                    } else {
                        (false, "route_not_found".to_owned())
                    }
                } else {
                    (false, "inspection_store_unconfigured".to_owned())
                }
            }
            enums::InspectionCommandKind::PAUSE => {
                let ok = self.inspection_exec.request_pause(
                    req.reason.as_bytes(),
                    req.request_id.as_bytes(),
                    now_s,
                );
                if ok {
                    self.cancel_active_goal("inspection_paused", goal_pub);
                    self.inspection_goal_dispatched = false;
                    self.inspection_exec.commit_pause(now_s);
                    (true, "paused".to_owned())
                } else {
                    (false, "inspection_not_running".to_owned())
                }
            }
            enums::InspectionCommandKind::RESUME => {
                if self.estop {
                    (false, "estop_active".to_owned())
                } else if self.control_mode != enums::NavigationControlMode::AUTONOMY {
                    (
                        false,
                        format!(
                            "control_mode_not_autonomy:{}",
                            control_mode_name(self.control_mode)
                        ),
                    )
                } else {
                    let ok = self.inspection_exec.resume(
                        self.map_id.as_bytes(),
                        self.map_content_epoch.max(1),
                        now_s,
                        req.request_id.as_bytes(),
                    );
                    if ok {
                        self.inspection_goal_dispatched = false;
                        (true, "resumed".to_owned())
                    } else {
                        (false, "inspection_not_paused".to_owned())
                    }
                }
            }
            enums::InspectionCommandKind::CANCEL => {
                let ok = self.inspection_exec.request_cancel(
                    req.reason.as_bytes(),
                    req.request_id.as_bytes(),
                    now_s,
                );
                if ok {
                    self.cancel_active_goal("inspection_cancelled", goal_pub);
                    self.inspection_goal_dispatched = false;
                    self.inspection_exec.commit_cancel(now_s);
                    (true, "cancelled".to_owned())
                } else {
                    (false, "inspection_not_active".to_owned())
                }
            }
            _ => (false, "unknown_inspection_command".to_owned()),
        };

        if !req.request_id.is_empty() {
            self.insp_cmd_cache.insert(
                req.request_id.clone(),
                (req.kind, accepted, reason.clone()),
                mono_s,
            );
        }
        let _ = ack_pub.publish(&msg::InspectionTaskAck {
            header: now_header("map"),
            task_id: req.task_id.clone(),
            request_id: req.request_id.clone(),
            kind: req.kind,
            accepted,
            reason,
        });
    }

    pub(super) fn tick_inspection(
        &mut self,
        now_s: f64,
        goal_pub: &lingtu_zenoh_bus::TypedPublisher<msg::NavigationGoalStatus>,
        path_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Path>,
        seg_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::ExplorationSegmentStatus>,
        insp_event_pub: &lingtu_zenoh_bus::TypedPublisher<msg::InspectionTaskEvent>,
        insp_status_pub: &lingtu_zenoh_bus::TypedPublisher<msg::InspectionStatus>,
    ) {
        let active = self.inspection_exec.active();
        if active {
            self.inspection_exec.tick(now_s);

            if self.pose.is_some()
                && self.inspection_exec.status().state == InspectionRunState::Settling as i32
            {
                let sample = ArrivalSample {
                    sample_time_s: now_s,
                    linear_speed_mps: linear_speed(self.measured_twist),
                    angular_speed_radps: self.measured_twist.wz.abs(),
                };
                self.inspection_exec.on_arrival_sample(sample, now_s);
            }

            if !self.inspection_goal_dispatched
                && !self.estop
                && self.control_mode == enums::NavigationControlMode::AUTONOMY
            {
                if let Some(pt) = self.inspection_exec.pending_goal().cloned() {
                    let st = self.inspection_exec.status().clone();
                    let task_id = String::from_utf8_lossy(&st.task_id).into_owned();
                    let req_id = format!("insp-{}-{}", task_id, st.point_index);
                    self.inspection_exec.on_planning_started(now_s);
                    match self.start_goal(
                        task_id,
                        req_id,
                        [pt.x_m, pt.y_m, pt.z_m],
                        pt.yaw_rad,
                        pt.has_yaw,
                        pt.position_tolerance_m,
                        true,
                        false,
                        goal_pub,
                        path_pub,
                        seg_status_pub,
                    ) {
                        Ok(()) => {
                            self.inspection_goal_dispatched = true;
                            self.inspection_exec.on_plan_ready(now_s);
                        }
                        Err(reason) => {
                            self.inspection_exec
                                .on_navigation_failed(reason.as_bytes(), now_s);
                        }
                    }
                }
            }

            if self.inspection_exec.route_completion_pending() {
                self.inspection_exec.commit_route_completion(now_s);
            }
        }

        let events = self.inspection_exec.take_task_events();
        let had_events = !events.is_empty();
        for ev in events {
            let _ = insp_event_pub.publish(&msg::InspectionTaskEvent {
                header: now_header("map"),
                boot_id: self.boot_id.clone(),
                event_sequence: ev.sequence,
                kind: ev.kind,
                task_id: String::from_utf8_lossy(&ev.status.task_id).into_owned(),
                request_id: String::from_utf8_lossy(&ev.request_id).into_owned(),
                state: ev.status.state,
                map_id: String::from_utf8_lossy(&ev.status.map_id).into_owned(),
                map_content_epoch: ev.status.map_content_epoch,
                route_id: String::from_utf8_lossy(&ev.status.route_id).into_owned(),
                route_revision: ev.status.route_revision,
                point_index: ev.status.point_index as u32,
                point_count: ev.status.point_count as u32,
                loop_index: ev.status.loop_index,
                retry_count: ev.status.retry_count,
                action: String::from_utf8_lossy(&ev.status.action).into_owned(),
                action_request_id: String::from_utf8_lossy(&ev.status.action_request_id)
                    .into_owned(),
                evidence_id: String::from_utf8_lossy(&ev.status.evidence_id).into_owned(),
                reason: String::from_utf8_lossy(&ev.status.reason).into_owned(),
            });
        }

        if active || had_events {
            let st = self.inspection_exec.status();
            let _ = insp_status_pub.publish(&msg::InspectionStatus {
                header: now_header("map"),
                task_id: String::from_utf8_lossy(&st.task_id).into_owned(),
                route_id: String::from_utf8_lossy(&st.route_id).into_owned(),
                route_revision: st.route_revision,
                state: st.state,
                point_index: st.point_index as u32,
                point_count: st.point_count as u32,
                loop_index: st.loop_index,
                retry_count: st.retry_count,
                action: String::from_utf8_lossy(&st.action).into_owned(),
                action_request_id: String::from_utf8_lossy(&st.action_request_id).into_owned(),
                evidence_id: String::from_utf8_lossy(&st.evidence_id).into_owned(),
                phase_started_at: st.phase_started_at_s,
                stable_since: st.stable_since_s,
                deadline: st.deadline_s,
                reason: String::from_utf8_lossy(&st.reason).into_owned(),
            });
        }
    }
}
