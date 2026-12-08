
use lingtu_zenoh_bus::generated::{enums, messages as msg};

use super::*;

#[derive(Clone, Debug)]
pub struct GoalCommandWrite {
    pub task_id: String,
    pub request_id: String,
    pub kind: i32,
    pub target: LtExplorePose2D,
    pub reason: String,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum GoalCommandDeadline {
    StartAck,
    CancelTerminal,
}

pub struct GoalCommandLane {
    retry_s: f64,
    timeout_s: f64,
    task_id: String,
    start_req_id: String,
    target: LtExplorePose2D,
    active: bool,
    cancel_req_id: String,
    cancel_reason: String,
    last_start_write_s: Option<f64>,
    last_cancel_write_s: Option<f64>,
    phase_started_s: f64,
    pending_deadline: Option<GoalCommandDeadline>,
    start_written: bool,
    start_acked: bool,
    cancel_acked: bool,
    deadline_expired: bool,
}

impl GoalCommandLane {
    pub fn new(retry_s: f64, timeout_s: f64) -> Self {
        Self {
            retry_s: retry_s.max(0.05),
            timeout_s: timeout_s.max(0.1),
            task_id: String::new(),
            start_req_id: String::new(),
            target: LtExplorePose2D::default(),
            active: false,
            cancel_req_id: String::new(),
            cancel_reason: String::new(),
            last_start_write_s: None,
            last_cancel_write_s: None,
            phase_started_s: 0.0,
            pending_deadline: None,
            start_written: false,
            start_acked: false,
            cancel_acked: false,
            deadline_expired: false,
        }
    }

    pub fn begin_goal(&mut self, task_id: String, start_req_id: String, target: LtExplorePose2D, now_s: f64) {
        self.task_id = task_id;
        self.start_req_id = start_req_id;
        self.target = target;
        self.active = true;
        self.cancel_req_id.clear();
        self.cancel_reason.clear();
        self.last_start_write_s = None;
        self.last_cancel_write_s = None;
        self.phase_started_s = now_s;
        self.pending_deadline = None;
        self.start_written = false;
        self.start_acked = false;
        self.cancel_acked = false;
        self.deadline_expired = false;
    }

    pub fn request_cancel(&mut self, reason: &str, now_s: f64) -> bool {
        if !self.active {
            return false;
        }
        if !self.cancel_req_id.is_empty() {
            return true;
        }
        if !self.start_written {
            self.finish_goal();
            return false;
        }
        self.cancel_req_id = format!("{}-cancel", self.start_req_id);
        self.cancel_reason = if reason.is_empty() { "cancel".into() } else { reason.to_owned() };
        self.phase_started_s = now_s;
        self.pending_deadline = None;
        self.deadline_expired = false;
        true
    }

    pub fn cancel_req_id(&self) -> &str {
        &self.cancel_req_id
    }

    pub fn finish_goal(&mut self) {
        self.active = false;
        self.task_id.clear();
        self.start_req_id.clear();
        self.cancel_req_id.clear();
        self.cancel_reason.clear();
        self.last_start_write_s = None;
        self.last_cancel_write_s = None;
        self.pending_deadline = None;
        self.start_written = false;
        self.start_acked = false;
        self.cancel_acked = false;
        self.deadline_expired = false;
    }

    pub fn advance(
        &mut self,
        now_s: f64,
        transport_ready: bool,
        acks: &[msg::NavigationCommandAck],
    ) -> Vec<GoalCommandWrite> {
        let mut writes = Vec::new();
        if !self.active {
            return writes;
        }
        for ack in acks {
            if ack.kind == enums::NavigationCommandKind::GOAL
                && ack.task_id == self.task_id
                && ack.request_id == self.start_req_id
            {
                self.start_acked = true;
            } else if ack.kind == enums::NavigationCommandKind::TASK_CANCEL
                && ack.task_id == self.task_id
                && ack.request_id == self.cancel_req_id
            {
                self.cancel_acked = ack.accepted;
            }
        }
        let due = now_s - self.phase_started_s >= self.timeout_s;
        if !self.deadline_expired
            && ((self.cancel_req_id.is_empty() && !self.start_acked && due)
                || (!self.cancel_req_id.is_empty() && due))
        {
            self.deadline_expired = true;
            self.pending_deadline = Some(if self.cancel_req_id.is_empty() {
                GoalCommandDeadline::StartAck
            } else {
                GoalCommandDeadline::CancelTerminal
            });
        }
        if self.deadline_expired || !transport_ready {
            return writes;
        }
        if self.cancel_req_id.is_empty() {
            let start_due = !self.start_acked
                && self.last_start_write_s.is_none_or(|t| now_s - t >= self.retry_s);
            if start_due {
                writes.push(GoalCommandWrite {
                    task_id: self.task_id.clone(),
                    request_id: self.start_req_id.clone(),
                    kind: enums::NavigationCommandKind::GOAL,
                    target: self.target,
                    reason: String::new(),
                });
                self.last_start_write_s = Some(now_s);
            }
        } else {
            let cancel_due = !self.cancel_acked
                && self.last_cancel_write_s.is_none_or(|t| now_s - t >= self.retry_s);
            if cancel_due {
                writes.push(GoalCommandWrite {
                    task_id: self.task_id.clone(),
                    request_id: self.cancel_req_id.clone(),
                    kind: enums::NavigationCommandKind::TASK_CANCEL,
                    target: LtExplorePose2D::default(),
                    reason: self.cancel_reason.clone(),
                });
                self.last_cancel_write_s = Some(now_s);
            }
        }
        writes
    }

    pub fn take_deadline(&mut self) -> Option<GoalCommandDeadline> {
        self.pending_deadline.take()
    }

    pub fn record_write_result(&mut self, request_id: &str, ok: bool) {
        if !self.active {
            return;
        }
        if request_id == self.start_req_id {
            if ok {
                self.start_written = true;
            } else {
                self.last_start_write_s = None;
            }
        } else if !self.cancel_req_id.is_empty() && request_id == self.cancel_req_id && !ok {
            self.last_cancel_write_s = None;
        }
    }
}

#[derive(Clone, Debug)]
pub struct SegmentBinding {
    pub request_id: String,
    pub session_id: String,
    pub reset_epoch: u64,
    pub minimum_generation: u64,
}

impl SegmentBinding {
    pub fn matches(
        &self,
        req_id: &str,
        frame_id: &str,
        session_id: &str,
        reset_epoch: u64,
        generation: u64,
        live: bool,
        expected_exec_gen: u64,
    ) -> bool {
        !self.request_id.is_empty()
            && frame_id == "map"
            && live
            && self.request_id == req_id
            && self.session_id == session_id
            && self.reset_epoch == reset_epoch
            && generation >= self.minimum_generation
            && (expected_exec_gen == 0 || generation == expected_exec_gen)
    }
}

#[derive(Clone, Debug)]
pub struct SegmentReplanBarrier {
    pub map: ExploreMapIdentity,
    pub terminal_generation: u64,
}

impl SegmentReplanBarrier {
    pub fn satisfied(&self, snap: &ExploreMapIdentity) -> bool {
        snap.valid()
            && snap.live
            && same_map_epoch(&self.map, snap)
            && snap.generation > self.terminal_generation
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_odom(frame: &str, stamp_sec: i32, x: f64, y: f64) -> msg::Odometry {
        msg::Odometry {
            header: msg::Header {
                stamp: msg::Time { sec: stamp_sec, nanosec: 0 },
                frame_id: frame.into(),
            },
            child_frame_id: "body".into(),
            pose: msg::PoseWithCovariance {
                pose: msg::Pose {
                    position: msg::Point { x, y, z: 0.0 },
                    orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
                covariance: [0.0; 36],
            },
            twist: msg::TwistWithCovariance::default(),
        }
    }

    // Live odometry and TF with NTP-skewed header stamps stay accepted via monotonic receipt time.
    #[test]
    fn odom_freshness_tolerates_ntp_header_skew() {
        let cfg = InputGateConfig {
            odometry_max_age_s: 0.5,
            transform_max_age_s: 1.0,
            ..InputGateConfig::default()
        };
        let odom = sample_odom("odom", 1_700_000_000, 1.5, -0.5);
        let tf = Rigid2D { x: 2.0, y: 1.0, yaw: 0.0, stamp_s: 1_700_000_000.0 };

        let (pose, recv_s) = map_pose_from_odometry(&odom, 10.0, Some(tf), 9.8, 10.1, &cfg)
            .expect("fresh monotonic receipt must pass despite wall-clock offset");
        assert!((pose.x - 3.5).abs() < 1e-9);
        assert!((pose.y - 0.5).abs() < 1e-9);
        assert!((recv_s - 10.0).abs() < 1e-9);

        // Stale monotonic odometry receipt fails closed.
        assert_eq!(
            map_pose_from_odometry(&odom, 9.0, Some(tf), 10.0, 10.1, &cfg),
            Err("odometry_stale")
        );
        // Stale monotonic TF receipt fails closed.
        assert_eq!(
            map_pose_from_odometry(&odom, 10.0, Some(tf), 8.5, 10.1, &cfg),
            Err("map_odom_transform_stale")
        );
        // Non-positive header stamp is still rejected.
        let zero_odom = sample_odom("map", 0, 1.0, 2.0);
        assert_eq!(
            map_pose_from_odometry(&zero_odom, 10.0, None, 0.0, 10.1, &cfg),
            Err("odometry_stale")
        );
    }
}
