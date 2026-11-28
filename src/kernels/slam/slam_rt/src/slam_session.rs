#![forbid(unsafe_code)]

//! High-level SLAM session orchestration (`SlamSession`) and deterministic
//! `ContractBackend`, ported from `src/localization/slam/cpp/slam.{hpp,cpp}`.
//!
//! Owns a `Box<dyn SlamBackend>` alongside online mode-switch transactions,
//! async manual relocalization tracking, travel-distance accumulation, pose
//! history, map-tracking health projection, and resolved map-frame helpers.

use std::collections::VecDeque;

use crate::distance::TravelDistance;
use crate::frames::{compose_poses, resolve_map_frames, MapFrames};
use crate::ltlio_backend::LtlioBackend;
use crate::ltlio_geometry_json::ltlio_geometry_json;
use crate::manual_relocalization::{
    ManualRelocalization, ManualRelocalizationCompletion, RelocalizationRequestIdentity,
};
use crate::map_tracking_health::{project_map_tracking_health, MapTrackingHealthInput};
use crate::mode_switch::{
    execute_slam_mode_command, SlamModeCommandResult, SlamModeRuntimeState,
};
use crate::native_relocalizer::GlobalLocalizer;
use crate::types::{
    new_source_epoch, GnssSample, ImuSample, LidarFrame, OdomSample, Pose3d,
    RelocalizationSearch, SlamBackend, SlamConfig, SlamMode, SlamOutputs, SlamState, Status,
    Transform3d,
};

const DEFAULT_POSE_HISTORY_CAPACITY: usize = 2000;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PoseHistoryEntry {
    pub stamp_s: f64,
    pub odom_body: Pose3d,
    pub map_body: Option<Pose3d>,
}

/// Lightweight deterministic contract backend ported from `ContractBackend` in `slam.cpp`.
#[derive(Default)]
pub struct ContractBackend {
    config: SlamConfig,
    mode: SlamMode,
    outputs: SlamOutputs,
    mapping_paused: bool,
}

impl ContractBackend {
    pub fn new() -> Self {
        let mut outputs = SlamOutputs::default();
        outputs.source_epoch = new_source_epoch();
        Self {
            config: SlamConfig::default(),
            mode: SlamMode::Mapping,
            outputs,
            mapping_paused: false,
        }
    }
}

impl SlamBackend for ContractBackend {
    fn configure(&mut self, config: &SlamConfig) -> Status {
        self.config = config.clone();
        self.outputs.state = SlamState::Initializing;
        self.outputs.alive = true;
        self.outputs.source_epoch = new_source_epoch();
        self.outputs.reason = "configured".to_owned();
        Status::ok("configured")
    }

    fn set_mode(&mut self, mode: SlamMode, map_path: &str) -> Status {
        self.mode = mode;
        if mode == SlamMode::Localization && !map_path.is_empty() {
            let st = self.load_map(map_path);
            if !st.ok {
                return st;
            }
        }
        self.outputs.state = match mode {
            SlamMode::Mapping => SlamState::Mapping,
            SlamMode::Localization => SlamState::Localizing,
        };
        self.outputs.reason = mode.as_str().to_owned();
        Status::ok("mode_set")
    }

    fn pause_mapping(&mut self, paused: bool) -> Status {
        self.mapping_paused = paused;
        Status::ok(if paused {
            "mapping_paused"
        } else {
            "mapping_resumed"
        })
    }

    fn restore_mapping(&mut self, map_path: &str) -> Status {
        let st = self.load_map(map_path);
        if !st.ok {
            return st;
        }
        self.mode = SlamMode::Localization;
        self.outputs.state = SlamState::Localizing;
        Status::ok("mapping_restored_relocalization_required")
    }

    fn feed_imu(&mut self, sample: &ImuSample) -> Status {
        self.outputs.last_imu_s = sample.stamp_s;
        self.outputs.stamp_s = sample.stamp_s;
        Status::ok_default()
    }

    fn feed_lidar(&mut self, frame: &LidarFrame) -> Status {
        self.outputs.stamp_s = frame.stamp_s;
        self.outputs.observation_sequence += 1;
        if self.outputs.odometry_odom_body.is_none() {
            self.outputs.odometry_odom_body = Some(Pose3d::default());
        }
        self.outputs.state_estimation_at_scan = self.outputs.odometry_odom_body;
        if self.outputs.map_odom_tf.is_none() && self.mode == SlamMode::Mapping {
            self.outputs.map_odom_tf = Some(Transform3d {
                frame_id: self.config.map_frame.clone(),
                child_frame_id: self.config.odom_frame.clone(),
                pose: Pose3d::default(),
            });
        }
        if self.mode == SlamMode::Mapping {
            self.outputs.state = SlamState::Mapping;
            self.outputs.confidence = 1.0;
        }
        Status::ok_default()
    }

    fn feed_gnss(&mut self, sample: &GnssSample) -> Status {
        self.outputs.gnss_fusion_health.last_fix_type = sample.fix_type.clone();
        Status::ok_default()
    }

    fn feed_visual_odom(&mut self, _sample: &OdomSample) -> Status {
        Status::ok_default()
    }

    fn set_initial_pose(&mut self, pose: &Pose3d) -> Status {
        self.outputs.map_odom_tf = Some(Transform3d {
            frame_id: self.config.map_frame.clone(),
            child_frame_id: self.config.odom_frame.clone(),
            pose: *pose,
        });
        self.outputs.state = SlamState::Tracking;
        self.outputs.confidence = 1.0;
        Status::ok("initial_pose_set")
    }

    fn relocalize(&mut self, guess: Option<&Pose3d>, _search: RelocalizationSearch) -> Status {
        let pose = guess.copied().unwrap_or_default();
        self.set_initial_pose(&pose)
    }

    fn tick(&mut self) -> Status {
        Status::ok_default()
    }

    fn save_map(&mut self, pcd_path: &str) -> Status {
        if pcd_path.is_empty() {
            return Status::error("empty_map_path");
        }
        Status::ok("saved")
    }

    fn load_map(&mut self, pcd_path: &str) -> Status {
        if pcd_path.is_empty() {
            return Status::error("empty_map_path");
        }
        self.outputs.map_loaded = true;
        self.outputs.saved_map_revision += 1;
        Status::ok("loaded")
    }

    fn outputs(&self) -> SlamOutputs {
        self.outputs.clone()
    }

    fn reset(&mut self) -> Status {
        self.outputs = SlamOutputs::default();
        self.outputs.source_epoch = new_source_epoch();
        self.outputs.state = SlamState::Initializing;
        self.outputs.alive = true;
        Status::ok("reset")
    }
}

/// High-level runtime session owning a `SlamBackend` for `slamd` and tests.
pub struct SlamSession {
    backend: Box<dyn SlamBackend>,
    config: SlamConfig,
    mode_state: SlamModeRuntimeState,
    manual_relocalization: ManualRelocalization,
    travel_distance: TravelDistance,
    map_tracking: MapTrackingHealthInput,
    track_map_path: String,
    last_map_tracking_success_s: Option<f64>,
    pose_history: VecDeque<PoseHistoryEntry>,
    pose_history_capacity: usize,
    body_from_lidar: Pose3d,
}

impl SlamSession {
    pub fn new(backend: Box<dyn SlamBackend>) -> Self {
        Self {
            backend,
            config: SlamConfig::default(),
            mode_state: SlamModeRuntimeState::default(),
            manual_relocalization: ManualRelocalization::new(),
            travel_distance: TravelDistance::new(),
            map_tracking: MapTrackingHealthInput::default(),
            track_map_path: String::new(),
            last_map_tracking_success_s: None,
            pose_history: VecDeque::with_capacity(DEFAULT_POSE_HISTORY_CAPACITY),
            pose_history_capacity: DEFAULT_POSE_HISTORY_CAPACITY,
            body_from_lidar: Pose3d::default(),
        }
    }

    pub fn with_ltlio() -> Self {
        Self::new(Box::new(LtlioBackend::new()))
    }

    pub fn with_ltlio_global_localizer(global_localizer: Box<dyn GlobalLocalizer>) -> Self {
        Self::new(Box::new(LtlioBackend::with_global_localizer(global_localizer)))
    }

    pub fn with_contract_backend() -> Self {
        Self::new(Box::new(ContractBackend::new()))
    }

    pub fn configure(&mut self, config: &SlamConfig) -> Status {
        self.config = config.clone();
        self.backend.configure(config)
    }

    pub fn set_body_from_lidar(&mut self, pose: Pose3d) {
        self.body_from_lidar = pose;
    }

    pub fn set_pose_history_capacity(&mut self, cap: usize) {
        self.pose_history_capacity = cap.max(1);
        while self.pose_history.len() > self.pose_history_capacity {
            self.pose_history.pop_front();
        }
    }

    pub fn set_map_tracking_period_s(&mut self, period_s: f64) {
        if period_s.is_finite() && period_s > 0.0 {
            self.map_tracking.period_s = period_s;
        }
    }

    pub fn backend(&self) -> &dyn SlamBackend {
        self.backend.as_ref()
    }

    pub fn backend_mut(&mut self) -> &mut dyn SlamBackend {
        self.backend.as_mut()
    }

    pub fn mode_state(&self) -> SlamModeRuntimeState {
        self.mode_state
    }

    pub fn track_map_path(&self) -> &str {
        &self.track_map_path
    }

    pub fn travel_distance_m(&self) -> Option<f64> {
        self.travel_distance.meters()
    }

    pub fn pose_history(&self) -> &VecDeque<PoseHistoryEntry> {
        &self.pose_history
    }

    pub fn execute_mode_command(&mut self, action: &str, path: &str) -> SlamModeCommandResult {
        let has_track_map = !self.track_map_path.is_empty();
        let res = execute_slam_mode_command(
            self.backend.as_mut(),
            &mut self.manual_relocalization,
            &mut self.mode_state,
            action,
            path,
            false,
            has_track_map,
        );
        if res.reset_map_tracking {
            self.reset_map_tracking_state(path);
        }
        res
    }

    fn reset_map_tracking_state(&mut self, path: &str) {
        self.map_tracking.consecutive_failures = 0;
        self.map_tracking.successes = 0;
        self.map_tracking.last_success_age_s = -1.0;
        self.last_map_tracking_success_s = None;
        if self.mode_state.runtime_mode == SlamMode::Localization {
            self.track_map_path = path.to_owned();
            self.map_tracking.enabled = !path.is_empty();
        } else {
            self.track_map_path.clear();
            self.map_tracking.enabled = false;
        }
    }

    pub fn start_odometry(&mut self) -> Status {
        self.execute_mode_command("start_odometry", "").status
    }

    pub fn start_mapping(&mut self) -> Status {
        self.execute_mode_command("start_mapping", "").status
    }

    pub fn pause_mapping(&mut self) -> Status {
        self.execute_mode_command("pause_mapping", "").status
    }

    pub fn resume_mapping(&mut self) -> Status {
        self.execute_mode_command("resume_mapping", "").status
    }

    pub fn restore_mapping(&mut self, map_path: &str) -> Status {
        self.execute_mode_command("restore_mapping", map_path).status
    }

    pub fn start_localization(&mut self, map_path: &str) -> Status {
        self.execute_mode_command("start_localization", map_path)
            .status
    }

    pub fn set_elevator(&mut self, active: bool) -> Status {
        self.backend.set_elevator(active)
    }

    pub fn feed_imu(&mut self, sample: &ImuSample) -> Status {
        self.backend.feed_imu(sample)
    }

    pub fn feed_lidar(&mut self, frame: &LidarFrame) -> Status {
        let st = self.backend.feed_lidar(frame);
        let out = self.backend.outputs();
        self.travel_distance.update(&out);
        self.record_pose_history(&out);
        self.map_tracking.transport_active = out.elevator.active;
        if let Some(last_ok) = self.last_map_tracking_success_s {
            if out.stamp_s.is_finite() && out.stamp_s >= last_ok {
                self.map_tracking.last_success_age_s = out.stamp_s - last_ok;
            }
        }
        st
    }

    pub fn feed_gnss(&mut self, sample: &GnssSample) -> Status {
        self.backend.feed_gnss(sample)
    }

    pub fn feed_visual_odom(&mut self, sample: &OdomSample) -> Status {
        self.backend.feed_visual_odom(sample)
    }

    pub fn tick(&mut self) -> Status {
        self.backend.tick()
    }

    pub fn relocalize(
        &mut self,
        guess: Option<&Pose3d>,
        search: RelocalizationSearch,
    ) -> Status {
        let st = self.backend.relocalize(guess, search);
        self.observe_alignment_result(&st);
        st
    }

    pub fn start_manual_relocalization(
        &mut self,
        identity: RelocalizationRequestIdentity,
        guess: Option<&Pose3d>,
        search: RelocalizationSearch,
    ) -> Status {
        self.manual_relocalization
            .start(self.backend.as_mut(), identity, guess, search)
    }

    pub fn poll_manual_relocalization(&mut self) -> Option<ManualRelocalizationCompletion> {
        let completion = self.manual_relocalization.poll(self.backend.as_mut())?;
        self.observe_alignment_result(&completion.status);
        Some(completion)
    }

    fn observe_alignment_result(&mut self, status: &Status) {
        let out = self.backend.outputs();
        if status.ok {
            self.map_tracking.successes += 1;
            self.map_tracking.consecutive_failures = 0;
            self.map_tracking.last_success_age_s = 0.0;
            self.last_map_tracking_success_s = Some(out.stamp_s);
            if self.mode_state.resume_after_alignment {
                let resume_st = self.backend.set_mode(SlamMode::Mapping, "");
                if resume_st.ok {
                    let _ = self.backend.pause_mapping(false);
                    self.mode_state.runtime_mode = SlamMode::Mapping;
                    self.mode_state.resume_after_alignment = false;
                    self.mode_state.odometry_only = false;
                    self.map_tracking.enabled = false;
                }
            }
        } else {
            self.map_tracking.consecutive_failures += 1;
        }
    }

    pub fn save_map(&mut self, pcd_path: &str) -> Status {
        self.backend.save_map(pcd_path)
    }

    pub fn load_map(&mut self, pcd_path: &str) -> Status {
        let st = self.backend.load_map(pcd_path);
        if st.ok {
            self.track_map_path = pcd_path.to_owned();
        }
        st
    }

    pub fn reset(&mut self) -> Status {
        self.pose_history.clear();
        self.backend.reset()
    }

    pub fn outputs(&self) -> SlamOutputs {
        let mut out = self.backend.outputs();
        if self.map_tracking.enabled {
            let proj = project_map_tracking_health(
                out.state,
                out.confidence,
                &out.reason,
                &self.map_tracking,
            );
            out.state = proj.state;
            out.confidence = proj.confidence;
            out.reason = proj.reason;
        }
        out
    }

    pub fn resolved_map_frames(&self) -> MapFrames {
        let out = self.outputs();
        resolve_map_frames(&out, &self.body_from_lidar)
    }

    pub fn geometry_diagnostics_json(&self) -> String {
        ltlio_geometry_json(&self.outputs())
    }

    fn record_pose_history(&mut self, out: &SlamOutputs) {
        let Some(odom_body) = out.odometry_odom_body else {
            return;
        };
        let map_body = out
            .map_odom_tf
            .as_ref()
            .map(|tf| compose_poses(&tf.pose, &odom_body));
        if self.pose_history.len() >= self.pose_history_capacity {
            self.pose_history.pop_front();
        }
        self.pose_history.push_back(PoseHistoryEntry {
            stamp_s: out.stamp_s,
            odom_body,
            map_body,
        });
    }
}
