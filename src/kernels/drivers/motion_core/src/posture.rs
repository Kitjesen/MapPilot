#![forbid(unsafe_code)]

//! Posture, motor-power gate, public profile switch, and external-control state machine.

use std::collections::VecDeque;

use crate::common::{
    BodyAction, BodyResult, BodyState, Capabilities, ControlState, ExternalState, Posture,
    ProfileState, CMD_DAMP, CMD_DISABLE_MOTORS, CMD_ENABLE_EXTERNAL, CMD_ENABLE_MOTORS,
    CMD_ENTER_EXTERNAL, CMD_EXIT_EXTERNAL, CMD_SIT, CMD_STAND, CMD_SWITCH_PROFILE,
    K_DRIVER_MOTION_PRINCIPAL,
};

const MAX_COMPLETED_ACKS: usize = 32;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PostureRequest {
    pub producer_boot_id: String,
    pub client_id: String,
    pub request_id: String,
    pub action: i32,
    pub phase: i32,
    pub profile_name: String,
    pub external_session_id: String,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PostureAck {
    pub request: PostureRequest,
    pub final_result: bool,
    pub accepted: bool,
    pub reason: String,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PostureReply {
    pub ack: PostureAck,
    pub result: Option<BodyResult>,
    pub new_request: bool,
}

pub fn same_posture_request(left: &PostureRequest, right: &PostureRequest) -> bool {
    left.producer_boot_id == right.producer_boot_id
        && left.client_id == right.client_id
        && left.request_id == right.request_id
}

/// Abstract hardware body operations invoked by `PostureControl::request`.
pub trait PostureBody {
    fn capabilities(&self) -> Capabilities;
    fn external_state(&self) -> ExternalState;
    fn external_selected(&self) -> bool;
    fn inspect_control(&mut self) -> BodyResult;
    fn stop(&mut self) -> BodyResult;
    fn act(&mut self, action: BodyAction) -> BodyResult;
    fn motor_power(&mut self, enabled: bool) -> BodyResult;
    fn read_profile(&mut self) -> ProfileState;
    fn switch_profile(&mut self, profile: &str) -> BodyResult;
    fn enter_external(&mut self, session: &str) -> BodyResult;
    fn enable_external(&mut self) -> BodyResult;
    fn exit_external(&mut self) -> BodyResult;
    fn now_ns(&self) -> i64;
    fn aborted(&self) -> bool {
        false
    }
}

#[derive(Clone, Debug, Default)]
pub struct PostureControl {
    pub preparing: Option<PostureRequest>,
    pub completed: VecDeque<PostureAck>,
    pub hold: bool,
    pub accepted_at_ns: i64,
}

impl PostureControl {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn holds_motion(&self) -> bool {
        self.hold
    }

    pub fn observe_control(&mut self, body: &BodyState, ctrl: &ControlState) {
        if !(self.hold && body.fresh && body.observed_at_ns > self.accepted_at_ns) {
            return;
        }
        let hw_estop = ctrl.telemetry.hw_estop_active.unwrap_or(false)
            || ctrl.fsm.eq_ignore_ascii_case("damping");
        let standing_ready = body.posture == Posture::Standing
            && ctrl.connected
            && ctrl.motors_enabled
            && !ctrl.critical_fault
            && !hw_estop;
        if standing_ready {
            self.hold = false;
        }
    }

    fn finish(
        &mut self,
        mut reply: PostureReply,
        motion_changed: bool,
        now_ns: i64,
        reason: impl Into<String>,
        accepted: bool,
    ) -> PostureReply {
        reply.ack.accepted = accepted;
        reply.ack.reason = reason.into();
        if motion_changed {
            self.hold = true;
            self.accepted_at_ns = now_ns;
        }
        if self
            .preparing
            .as_ref()
            .is_some_and(|p| same_posture_request(p, &reply.ack.request))
        {
            self.preparing = None;
        }
        self.completed.push_back(reply.ack.clone());
        if self.completed.len() > MAX_COMPLETED_ACKS {
            self.completed.pop_front();
        }
        reply
    }

    pub fn request(
        &mut self,
        request: &PostureRequest,
        body: &mut dyn PostureBody,
        zero_producer: &str,
        fresh_zero: bool,
    ) -> PostureReply {
        for ack in &self.completed {
            if same_posture_request(&ack.request, request) {
                if ack.request.action != request.action
                    || ack.request.profile_name != request.profile_name
                    || ack.request.external_session_id != request.external_session_id
                {
                    return PostureReply {
                        ack: PostureAck {
                            request: request.clone(),
                            final_result: true,
                            accepted: false,
                            reason: "request_id_conflict".to_string(),
                        },
                        result: None,
                        new_request: false,
                    };
                }
                if request.phase == 2 {
                    let reason = if ack.reason == "posture_action_ack_unknown" {
                        ack.reason.clone()
                    } else if ack.accepted {
                        "posture_already_accepted".to_string()
                    } else {
                        "posture_cancelled".to_string()
                    };
                    return PostureReply {
                        ack: PostureAck {
                            request: request.clone(),
                            final_result: true,
                            accepted: false,
                            reason,
                        },
                        result: None,
                        new_request: false,
                    };
                }
                let mut replay = ack.clone();
                replay.request.phase = request.phase;
                return PostureReply {
                    ack: replay,
                    result: None,
                    new_request: false,
                };
            }
        }

        let new_request = request.phase == 0
            && !self
                .preparing
                .as_ref()
                .is_some_and(|p| same_posture_request(p, request));
        let mut reply = PostureReply {
            ack: PostureAck {
                request: request.clone(),
                final_result: true,
                accepted: false,
                reason: String::new(),
            },
            result: None,
            new_request,
        };

        let enable = request.action == CMD_ENABLE_MOTORS;
        let disable = request.action == CMD_DISABLE_MOTORS;
        let damp_cmd = request.action == CMD_DAMP;
        let profile = request.action == CMD_SWITCH_PROFILE;
        let enter_external = request.action == CMD_ENTER_EXTERNAL;
        let enable_external = request.action == CMD_ENABLE_EXTERNAL;
        let exit_external = request.action == CMD_EXIT_EXTERNAL;

        if request.action != CMD_STAND
            && request.action != CMD_SIT
            && !enable
            && !disable
            && !damp_cmd
            && !profile
            && !enter_external
            && !enable_external
            && !exit_external
        {
            return self.finish(reply, false, 0, "unknown_body_action", false);
        }
        if request.phase == 2 {
            return self.finish(reply, false, 0, "posture_cancelled", false);
        }
        if request.phase != 0 && request.phase != 1 {
            return self.finish(reply, false, 0, "invalid_posture_phase", false);
        }

        if damp_cmd {
            if !body.capabilities().damp {
                return self.finish(reply, false, 0, "damp_unsupported", false);
            }
            let res = body.act(BodyAction::Damp);
            if body.aborted() {
                return reply;
            }
            let transport_ok = res.transport_ok;
            let ok_accepted = res.ok && res.accepted;
            let reason = res.state.reason.clone();
            reply.result = Some(res);
            let now = body.now_ns();
            if !transport_ok {
                return self.finish(reply, true, now, "posture_action_ack_unknown", false);
            }
            if !ok_accepted {
                return self.finish(reply, false, now, reason, false);
            }
            return self.finish(reply, true, now, "motors_damped", true);
        }

        if enter_external || enable_external || exit_external {
            if !body.capabilities().external_control {
                return self.finish(reply, false, 0, "external_control_unsupported", false);
            }
            if request.phase != 0 {
                return self.finish(reply, false, 0, "posture_not_prepared", false);
            }
            if enter_external {
                let previous = body.external_state();
                if body.aborted() {
                    return reply;
                }
                let recovering = previous.fresh
                    && previous.selected
                    && !previous.active
                    && !previous.motors_enabled
                    && previous.motor_disable_confirmed;
                if !recovering {
                    let inspection = body.inspect_control();
                    if body.aborted() {
                        return reply;
                    }
                    let err = if !inspection.ok || !inspection.transport_ok {
                        Some(inspection.state.reason.clone())
                    } else if inspection.state.fsm != "grounded" {
                        Some("external_requires_grounded".to_string())
                    } else if inspection.state.motors_enabled {
                        Some("external_requires_disabled".to_string())
                    } else if inspection.state.lease_valid || inspection.state.owner != "none" {
                        Some("external_control_busy".to_string())
                    } else if inspection.state.critical_fault {
                        Some("critical_motor_fault".to_string())
                    } else {
                        None
                    };
                    reply.result = Some(inspection);
                    if let Some(reason) = err {
                        return self.finish(reply, false, 0, reason, false);
                    }
                }
                let res = body.enter_external(&request.request_id);
                if body.aborted() {
                    return reply;
                }
                reply.result = Some(res);
            } else {
                let ext = body.external_state();
                if body.aborted() {
                    return reply;
                }
                if request.external_session_id.is_empty()
                    || request.external_session_id != ext.session_id
                {
                    return self.finish(reply, false, 0, "external_session_mismatch", false);
                }
                let res = if enable_external {
                    body.enable_external()
                } else {
                    body.exit_external()
                };
                if body.aborted() {
                    return reply;
                }
                reply.result = Some(res);
            }
            let now = body.now_ns();
            let (transport_ok, ok, accepted, reason) = {
                let r = reply.result.as_ref().expect("result set");
                (r.transport_ok, r.ok, r.accepted, r.state.reason.clone())
            };
            if !transport_ok {
                return self.finish(reply, true, now, "posture_action_ack_unknown", false);
            }
            let accepted = ok && accepted;
            return self.finish(reply, accepted, now, reason, accepted);
        }

        if disable && !request.external_session_id.is_empty() {
            let ext = body.external_state();
            if body.aborted() {
                return reply;
            }
            if request.external_session_id != ext.session_id {
                return self.finish(reply, false, 0, "external_session_mismatch", false);
            }
        }
        let external_selected = body.external_selected();
        if body.aborted() {
            return reply;
        }
        if external_selected && !disable {
            return self.finish(reply, false, 0, "external_control_selected", false);
        }
        if enable && !body.capabilities().motor_power {
            return self.finish(reply, false, 0, "motor_power_unsupported", false);
        }
        if disable && !body.capabilities().motor_power && !body.capabilities().damp {
            return self.finish(reply, false, 0, "motor_power_unsupported", false);
        }

        if disable && external_selected {
            let res = body.motor_power(false);
            if body.aborted() {
                return reply;
            }
            let transport_ok = res.transport_ok;
            let ok_accepted = res.ok && res.accepted;
            let reason = res.state.reason.clone();
            reply.result = Some(res);
            if !transport_ok {
                let now = body.now_ns();
                return self.finish(reply, true, now, "posture_action_ack_unknown", false);
            }
            if !ok_accepted {
                let now = body.now_ns();
                return self.finish(reply, false, now, reason, false);
            }
            let observed = body.external_state();
            if body.aborted() {
                return reply;
            }
            let now = body.now_ns();
            if !observed.fresh || observed.motors_enabled || !observed.motor_disable_confirmed {
                return self.finish(reply, true, now, "posture_action_ack_unknown", false);
            }
            return self.finish(reply, true, now, "motors_disabled", true);
        }

        if disable {
            if request.phase != 0 {
                return self.finish(reply, false, 0, "posture_not_prepared", false);
            }
            if !body.capabilities().motor_power && body.capabilities().damp {
                let res = body.act(BodyAction::Damp);
                if body.aborted() {
                    return reply;
                }
                let transport_ok = res.transport_ok;
                let ok_accepted = res.ok && res.accepted;
                let reason = res.state.reason.clone();
                reply.result = Some(res);
                let now = body.now_ns();
                if !transport_ok {
                    return self.finish(reply, true, now, "posture_action_ack_unknown", false);
                }
                if !ok_accepted {
                    return self.finish(reply, false, now, reason, false);
                }
                return self.finish(reply, true, now, "motors_damped", true);
            }
            let inspection = body.inspect_control();
            if body.aborted() {
                return reply;
            }
            let prerequisite_calls = inspection.calls;
            let err = if !inspection.ok || !inspection.transport_ok {
                Some(inspection.state.reason.clone())
            } else if inspection.state.owner != "none"
                && inspection.state.owner_id != K_DRIVER_MOTION_PRINCIPAL
            {
                Some("control_busy".to_string())
            } else {
                None
            };
            reply.result = Some(inspection);
            if let Some(reason) = err {
                return self.finish(reply, false, 0, reason, false);
            }
            let mut res = body.motor_power(false);
            if body.aborted() {
                return reply;
            }
            res.calls += prerequisite_calls;
            let transport_ok = res.transport_ok;
            let ok_accepted = res.ok && res.accepted;
            let reason = res.state.reason.clone();
            reply.result = Some(res);
            if !transport_ok {
                let now = body.now_ns();
                return self.finish(reply, true, now, "posture_action_ack_unknown", false);
            }
            if !ok_accepted {
                let now = body.now_ns();
                return self.finish(reply, false, now, reason, false);
            }
            let observed = body.inspect_control();
            if body.aborted() {
                return reply;
            }
            if let Some(r) = reply.result.as_mut() {
                r.calls += observed.calls;
            }
            let now = body.now_ns();
            if !observed.ok
                || !observed.transport_ok
                || observed.state.motors_enabled
                || observed.state.lease_valid
            {
                return self.finish(reply, true, now, "posture_action_ack_unknown", false);
            }
            if let Some(r) = reply.result.as_mut() {
                r.state = observed.state;
            }
            return self.finish(reply, true, now, "motors_disabled", true);
        }

        if profile {
            if request.phase != 0 {
                return self.finish(reply, false, 0, "posture_not_prepared", false);
            }
            if request.profile_name.is_empty() {
                return self.finish(reply, false, 0, "empty_profile", false);
            }
            let inspection = body.inspect_control();
            if body.aborted() {
                return reply;
            }
            let prerequisite_calls = inspection.calls;
            if !inspection.ok || !inspection.transport_ok {
                let reason = inspection.state.reason.clone();
                reply.result = Some(inspection);
                return self.finish(reply, false, 0, reason, false);
            }
            let observed = body.read_profile();
            if body.aborted() {
                return reply;
            }
            let owner_busy = if observed.requires_disabled {
                inspection.state.lease_valid || inspection.state.owner != "none"
            } else {
                inspection.state.owner != "none"
                    && !(inspection.state.owner == "grpc"
                        && inspection.state.owner_id == K_DRIVER_MOTION_PRINCIPAL)
            };
            let err = if !observed.supported {
                Some("profile_unsupported".to_string())
            } else if !observed.fresh {
                Some("profile_readback_missing".to_string())
            } else if observed.requires_grounded && inspection.state.fsm != "grounded" {
                Some("profile_requires_grounded".to_string())
            } else if !observed.requires_grounded
                && !matches!(
                    inspection.state.fsm.as_str(),
                    "grounded" | "standing" | "walking"
                )
            {
                Some("profile_fsm_not_ready".to_string())
            } else if observed.requires_disabled && inspection.state.motors_enabled {
                Some("profile_requires_disabled".to_string())
            } else if owner_busy {
                Some("profile_control_busy".to_string())
            } else if inspection.state.critical_fault {
                Some("critical_motor_fault".to_string())
            } else {
                None
            };
            reply.result = Some(inspection);
            if let Some(reason) = err {
                return self.finish(reply, false, 0, reason, false);
            }
            if observed.matches_profile(&request.profile_name) {
                return self.finish(reply, false, 0, "profile_already_active", true);
            }
            if !observed.available.iter().any(|p| p == &request.profile_name) {
                return self.finish(reply, false, 0, "profile_not_installed", false);
            }
            let mut res = body.switch_profile(&request.profile_name);
            if body.aborted() {
                return reply;
            }
            res.calls += prerequisite_calls;
            let transport_ok = res.transport_ok;
            let ok_accepted = res.ok && res.accepted;
            let reason = res.state.reason.clone();
            reply.result = Some(res);
            if !transport_ok {
                let now = body.now_ns();
                // SwitchProfile timeout does not mutate physical posture; do not latch hold.
                return self.finish(reply, false, now, "posture_action_ack_unknown", false);
            }
            if !ok_accepted {
                let now = body.now_ns();
                return self.finish(reply, false, now, reason, false);
            }
            let confirmed = body.read_profile();
            if body.aborted() {
                return reply;
            }
            let now = body.now_ns();
            if !confirmed.fresh || !confirmed.matches_profile(&request.profile_name) {
                return self.finish(reply, false, now, "posture_action_ack_unknown", false);
            }
            return self.finish(reply, true, now, "profile_switch_confirmed", true);
        }

        let action = if request.action == CMD_STAND {
            BodyAction::Stand
        } else {
            BodyAction::Sit
        };
        if !enable && !body.capabilities().supports(action) {
            return self.finish(reply, false, 0, "body_action_unsupported", false);
        }

        let mut grounded = false;
        if request.phase == 0 {
            let inspection = body.inspect_control();
            if body.aborted() {
                return reply;
            }
            let mut err: Option<String> = None;
            if inspection.state.reason != "control_inspection_unsupported" {
                if !inspection.ok || !inspection.transport_ok {
                    err = Some(inspection.state.reason.clone());
                } else if !enable
                    && body.capabilities().motor_power
                    && !inspection.state.motors_enabled
                {
                    // Only bodies with explicit motor-power control require enabling before stand/sit.
                    err = Some("motors_disabled".to_string());
                } else if inspection.state.critical_fault {
                    err = Some("critical_motor_fault".to_string());
                } else if inspection.state.owner != "none"
                    && inspection.state.owner_id != K_DRIVER_MOTION_PRINCIPAL
                {
                    err = Some("control_busy".to_string());
                } else if inspection.state.fsm == "transitioning" {
                    err = Some("body_transition_active".to_string());
                } else {
                    grounded = !inspection.state.lease_valid
                        && (matches!(
                            inspection.state.fsm.as_str(),
                            "grounded" | "lying" | "sitting" | "damping"
                        ) || (enable && !inspection.state.motors_enabled));
                }
            }
            reply.result = Some(inspection);
            if let Some(reason) = err {
                return self.finish(reply, false, 0, reason, false);
            }
            if !grounded {
                self.preparing = Some(request.clone());
                reply.ack.final_result = false;
                reply.ack.reason = "stop_required".to_string();
                return reply;
            }
        } else {
            let prepared_ok = self.preparing.as_ref().is_some_and(|p| {
                same_posture_request(p, request)
                    && p.action == request.action
                    && p.profile_name == request.profile_name
                    && p.external_session_id == request.external_session_id
            });
            if !prepared_ok {
                return self.finish(reply, false, 0, "posture_not_prepared", false);
            }
            if !fresh_zero || zero_producer != request.producer_boot_id {
                return self.finish(reply, false, 0, "posture_zero_not_confirmed", false);
            }
            let stopped = body.stop();
            if body.aborted() {
                return reply;
            }
            let confirmed = stopped.confirms_stop();
            reply.result = Some(stopped);
            if !confirmed {
                let now = body.now_ns();
                return self.finish(reply, false, now, "posture_stop_unconfirmed", false);
            }
        }

        // Grounded has no walking lease to stop. Brainstem checks the physical
        // owner and motor gate again when it accepts the posture action.
        let prerequisite_calls = reply.result.as_ref().map_or(0, |r| r.calls);
        let mut res = if enable {
            body.motor_power(true)
        } else {
            body.act(action)
        };
        if body.aborted() {
            return reply;
        }
        res.calls += prerequisite_calls;
        let transport_ok = res.transport_ok;
        let ok_accepted = res.ok && res.accepted;
        let state_reason = res.state.reason.clone();
        reply.result = Some(res);

        if !transport_ok {
            let now = body.now_ns();
            return self.finish(reply, true, now, "posture_action_ack_unknown", false);
        }
        if enable && ok_accepted {
            let observed = body.inspect_control();
            if body.aborted() {
                return reply;
            }
            if let Some(r) = reply.result.as_mut() {
                r.calls += observed.calls;
            }
            let now = body.now_ns();
            if !observed.ok || !observed.transport_ok || !observed.state.motors_enabled {
                return self.finish(reply, true, now, "posture_action_ack_unknown", false);
            }
            if let Some(r) = reply.result.as_mut() {
                r.state = observed.state;
            }
            return self.finish(reply, true, now, "motors_enabled", true);
        }
        let now = body.now_ns();
        let accepted = ok_accepted && transport_ok;
        let reason = if accepted {
            "body_action_accepted".to_string()
        } else {
            state_reason
        };
        // Explicit Brainstem rejection did not mutate physical posture.
        self.finish(reply, accepted, now, reason, accepted)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct TimeoutProfileBody {
        fail_switch_transport: bool,
        stale_readback: bool,
        fail_act_transport: bool,
    }

    impl PostureBody for TimeoutProfileBody {
        fn capabilities(&self) -> Capabilities {
            Capabilities {
                stand: true,
                sit: true,
                recover: false,
                damp: true,
                motor_power: true,
                external_control: false,
                control_lease: false,
            }
        }
        fn external_state(&self) -> ExternalState {
            ExternalState::default()
        }
        fn external_selected(&self) -> bool {
            false
        }
        fn inspect_control(&mut self) -> BodyResult {
            let mut r = BodyResult {
                ok: true,
                transport_ok: true,
                ..BodyResult::default()
            };
            r.state.connected = true;
            r.state.motors_enabled = true;
            r.state.fsm = "standing".to_string();
            r.state.owner = "none".to_string();
            r
        }
        fn stop(&mut self) -> BodyResult {
            BodyResult {
                ok: true,
                transport_ok: true,
                accepted: true,
                stop_confirmed: true,
                ..BodyResult::default()
            }
        }
        fn act(&mut self, _action: BodyAction) -> BodyResult {
            BodyResult {
                ok: !self.fail_act_transport,
                transport_ok: !self.fail_act_transport,
                accepted: !self.fail_act_transport,
                ..BodyResult::default()
            }
        }
        fn motor_power(&mut self, _enabled: bool) -> BodyResult {
            BodyResult::default()
        }
        fn read_profile(&mut self) -> ProfileState {
            ProfileState {
                supported: true,
                fresh: !self.stale_readback,
                current: "ordinary".to_string(),
                available: vec!["ordinary".to_string(), "stairs".to_string()],
                ..ProfileState::default()
            }
        }
        fn switch_profile(&mut self, _profile: &str) -> BodyResult {
            BodyResult {
                ok: !self.fail_switch_transport,
                transport_ok: !self.fail_switch_transport,
                accepted: !self.fail_switch_transport,
                ..BodyResult::default()
            }
        }
        fn enter_external(&mut self, _session: &str) -> BodyResult {
            BodyResult::default()
        }
        fn enable_external(&mut self) -> BodyResult {
            BodyResult::default()
        }
        fn exit_external(&mut self) -> BodyResult {
            BodyResult::default()
        }
        fn now_ns(&self) -> i64 {
            1_000_000_000
        }
    }

    // SwitchProfile transport/readback timeouts must not latch motion hold,
    // while actual posture-mutating Damp timeouts still latch hold.
    #[test]
    fn profile_timeout_no_hold() {
        let mut ctrl = PostureControl::new();
        let mut body = TimeoutProfileBody {
            fail_switch_transport: true,
            stale_readback: false,
            fail_act_transport: false,
        };
        let req = PostureRequest {
            producer_boot_id: "nav".to_string(),
            client_id: "sdk".to_string(),
            request_id: "prof-to-1".to_string(),
            action: CMD_SWITCH_PROFILE,
            phase: 0,
            profile_name: "stairs".to_string(),
            external_session_id: String::new(),
        };
        let r1 = ctrl.request(&req, &mut body, "", false);
        assert!(!r1.ack.accepted);
        assert_eq!(r1.ack.reason, "posture_action_ack_unknown");
        assert!(!ctrl.holds_motion());

        body.fail_switch_transport = false;
        body.stale_readback = false;
        let req2 = PostureRequest {
            request_id: "prof-to-2".to_string(),
            ..req.clone()
        };
        // read_profile returns "ordinary" (mismatch after switch) -> must not latch hold.
        let r2 = ctrl.request(&req2, &mut body, "", false);
        assert!(!r2.ack.accepted);
        assert_eq!(r2.ack.reason, "posture_action_ack_unknown");
        assert!(!ctrl.holds_motion());

        // Posture-mutating Damp timeout still latches hold.
        body.fail_act_transport = true;
        let damp = PostureRequest {
            request_id: "damp-to-1".to_string(),
            action: CMD_DAMP,
            profile_name: String::new(),
            ..req
        };
        let r3 = ctrl.request(&damp, &mut body, "", false);
        assert!(!r3.ack.accepted);
        assert!(ctrl.holds_motion());
    }
}
