//! Core value types, contracts, and configuration for person following.

use serde::{Deserialize, Serialize};
use serde_json::Value;

pub type BBox2D = [f32; 4];

#[inline]
pub fn is_person_label(label: &str) -> bool {
    let s = label.trim();
    s.eq_ignore_ascii_case("person")
        || s.eq_ignore_ascii_case("people")
        || s.eq_ignore_ascii_case("human")
        || s.eq_ignore_ascii_case("pedestrian")
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RobotPose {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
    pub frame_id: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraIntrinsics {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub depth_scale: f64,
    /// `[k1, k2, p1, p2, k3]` OpenCV plumb-bob distortion coefficients.
    pub dist: [f64; 5],
}

impl CameraIntrinsics {
    pub fn has_distortion(&self) -> bool {
        self.dist.iter().any(|&v| v.abs() > 1e-12)
    }
}

pub type Transform3D = [[f64; 4]; 4];

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Detection2D {
    pub bbox: BBox2D,
    pub score: f32,
    pub label: String,
    pub class_id: i32,
    pub track_id: Option<i64>,
    pub dino_feature: Option<Vec<f32>>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Detection3D {
    pub id: String,
    pub label: String,
    pub confidence: f64,
    pub bbox_2d: [f64; 4],
    pub position: Option<[f64; 3]>,
    pub dino_feature: Option<Vec<f32>>,
    pub ts: f64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ImageBgr {
    pub width: u32,
    pub height: u32,
    /// Tightly packed row-major BGR8 (`width * height * 3` bytes).
    pub data: Vec<u8>,
}

impl ImageBgr {
    pub fn is_valid(&self) -> bool {
        let expected = (self.width as usize)
            .checked_mul(self.height as usize)
            .and_then(|px| px.checked_mul(3));
        self.width > 0 && self.height > 0 && expected.is_some_and(|n| self.data.len() >= n)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum DepthPixels {
    U16(Vec<u16>),
    F32(Vec<f32>),
}

#[derive(Debug, Clone, PartialEq)]
pub struct DepthBuffer {
    pub width: u32,
    pub height: u32,
    pub ts: f64,
    pub scale_m: f64,
    pub range_m: [f64; 2],
    pub pixels: DepthPixels,
}

impl DepthBuffer {
    pub fn is_valid_shape(&self, w: u32, h: u32) -> bool {
        let expected = (w as usize).saturating_mul(h as usize);
        let len = match &self.pixels {
            DepthPixels::U16(v) => v.len(),
            DepthPixels::F32(v) => v.len(),
        };
        self.width == w && self.height == h && w > 0 && h > 0 && len >= expected
    }

    #[inline]
    pub fn depth_m_at(&self, row: usize, col: usize) -> Option<f64> {
        let idx = row.checked_mul(self.width as usize)?.checked_add(col)?;
        let raw = match &self.pixels {
            DepthPixels::U16(v) => *v.get(idx)? as f64,
            DepthPixels::F32(v) => *v.get(idx)? as f64,
        };
        let z = raw * self.scale_m;
        if z.is_finite() && z > 0.0 && z >= self.range_m[0] && z <= self.range_m[1] {
            Some(z)
        } else {
            None
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ObservationStatus {
    Positive,
    Negative,
    Degraded,
    Unavailable,
    Error,
}

impl ObservationStatus {
    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "positive" => Self::Positive,
            "negative" => Self::Negative,
            "degraded" => Self::Degraded,
            "error" => Self::Error,
            _ => Self::Unavailable,
        }
    }

    pub fn is_usable(self) -> bool {
        matches!(self, Self::Positive | Self::Negative | Self::Degraded)
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Positive => "positive",
            Self::Negative => "negative",
            Self::Degraded => "degraded",
            Self::Unavailable => "unavailable",
            Self::Error => "error",
        }
    }
}

#[derive(Debug, Clone)]
pub struct SemanticObservation {
    pub product_session_id: String,
    pub sequence: u64,
    pub source_generation: i64,
    pub map_id: String,
    pub content_epoch: i64,
    pub status: ObservationStatus,
    pub reason: String,
    pub source_ts: f64,
    pub robot_pose: Option<RobotPose>,
    pub map_from_camera: Option<Transform3D>,
    pub camera_info: Option<CameraIntrinsics>,
    pub image: Option<ImageBgr>,
    pub depth: Option<DepthBuffer>,
    pub detections: Vec<Detection3D>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct FollowConfig {
    pub product_session_id: String,
    pub follow_distance: f64,
    pub target_distance: f64,
    pub lost_timeout_s: f64,
    pub goal_rate_hz: f64,
    pub goal_deadband_m: f64,
    pub goal_yaw_deadband_rad: f64,
    pub missing_grace_s: f64,
    pub dino_min_similarity: f64,
    pub dino_margin: f64,
    pub lost_search_enabled: bool,
    pub lost_search_timeout_s: f64,
    pub lost_search_step_rad: f64,
    pub lost_search_max_angle_rad: f64,
    pub lost_search_step_dwell_s: f64,
    pub lost_search_yaw_tol_rad: f64,
    pub task_retention: usize,
    pub dino_vlm_min_similarity: f64,
    pub vlm_verify_timeout_s: f64,
    pub vlm_min_interval_s: f64,
    pub vlm_evidence_max_age_s: f64,
    pub vlm_commit_window_s: f64,
    pub standoff_resume_margin_m: f64,
}

impl Default for FollowConfig {
    fn default() -> Self {
        Self {
            product_session_id: String::new(),
            follow_distance: 1.5,
            target_distance: 1.5,
            lost_timeout_s: 5.0,
            goal_rate_hz: 2.5,
            goal_deadband_m: 0.25,
            goal_yaw_deadband_rad: 10.0_f64.to_radians(),
            missing_grace_s: 0.5,
            dino_min_similarity: 0.65,
            dino_margin: 0.03,
            lost_search_enabled: true,
            lost_search_timeout_s: 8.0,
            lost_search_step_rad: 45.0_f64.to_radians(),
            lost_search_max_angle_rad: 180.0_f64.to_radians(),
            lost_search_step_dwell_s: 2.0,
            lost_search_yaw_tol_rad: 14.0_f64.to_radians(),
            task_retention: 64,
            dino_vlm_min_similarity: 0.45,
            vlm_verify_timeout_s: 2.0,
            vlm_min_interval_s: 1.0,
            vlm_evidence_max_age_s: 0.25,
            vlm_commit_window_s: 0.5,
            standoff_resume_margin_m: 0.25,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReviewKind {
    Person,
    NonPerson,
    Unknown,
}

impl ReviewKind {
    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "person" => Some(Self::Person),
            "non_person" => Some(Self::NonPerson),
            "unknown" => Some(Self::Unknown),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Person => "person",
            Self::NonPerson => "non_person",
            Self::Unknown => "unknown",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CandidateReview {
    pub kind: ReviewKind,
    pub reason: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "UPPERCASE")]
pub enum IdentityVerdict {
    Match,
    Other,
    Unknown,
}

impl IdentityVerdict {
    pub fn parse(response: &str) -> Self {
        match response.trim() {
            "MATCH" => Self::Match,
            "OTHER" => Self::Other,
            _ => Self::Unknown,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Match => "MATCH",
            Self::Other => "OTHER",
            Self::Unknown => "UNKNOWN",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum IdentityZone {
    Green,
    Yellow,
    Red,
}

impl IdentityZone {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Green => "green",
            Self::Yellow => "yellow",
            Self::Red => "red",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VerifyOutcome {
    Verdict(IdentityVerdict),
    Timeout,
    Unavailable,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GoalAdmissionUpdate {
    pub action: String,
    pub task_id: String,
    pub request_id: String,
    pub accepted: bool,
    pub admission_unconfirmed: bool,
    pub state: String,
    pub reason: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NavGoalUpdate {
    pub task_id: String,
    pub request_id: String,
    pub state_name: String,
    pub reason: String,
    pub terminal: bool,
    pub ts: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NavStateUpdate {
    pub authority: String,
    pub hold_reason: String,
}

#[derive(Debug, Clone)]
pub struct CandidateSnapshot {
    pub id: String,
    pub label: String,
    pub position: Option<[f64; 3]>,
    pub bbox: [f64; 4],
    pub confidence: f64,
    pub dino_feature: Option<Vec<f32>>,
    pub clip_feature: Option<Vec<f32>>,
    pub description_score: Option<f64>,
    pub ts: f64,
}

#[derive(Debug, Clone)]
pub enum FollowAction {
    PublishGoal {
        x: f64,
        y: f64,
        z: f64,
        yaw: f64,
        task_id: String,
        request_id: String,
        product_session_id: String,
    },
    CancelGoals {
        task_ids: Vec<String>,
        reason: String,
        product_session_id: String,
    },
    RunVlmSelect {
        generation: u64,
        description: String,
        crops: Vec<ImageBgr>,
        candidates: Vec<CandidateSnapshot>,
        clip_scores: Vec<f64>,
        reference_crop: Option<ImageBgr>,
        budget_s: f64,
    },
    RunVlmVerify {
        request_id: u64,
        generation: u64,
        description: String,
        candidate_id: String,
        source_ts: Option<f64>,
        crop: ImageBgr,
        reference_crop: ImageBgr,
        reference_crops: Vec<ImageBgr>,
        candidate_crops: Vec<ImageBgr>,
        deadline_mono: f64,
        budget_s: f64,
    },
    RunCandidateReview {
        generation: u64,
        follow_task_id: String,
        observation_sequence: u64,
        image_data_url: String,
        candidates: Vec<Value>,
        budget_s: f64,
    },
    PublishStatus(Value),
    TaskTerminated {
        follow_task_id: String,
        reason: String,
    },
}
