#![forbid(unsafe_code)]

//! Online SLAM mode-switch transaction logic ported from
//! `src/localization/slam/cpp/mode_switch.hpp`.

use crate::manual_relocalization::{ManualRelocalization, ManualRelocalizationCompletion};
use crate::types::{SlamBackend, SlamMode, Status};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlamModeRuntimeState {
    pub runtime_mode: SlamMode,
    pub resume_after_alignment: bool,
    pub odometry_only: bool,
}

impl Default for SlamModeRuntimeState {
    fn default() -> Self {
        Self {
            runtime_mode: SlamMode::Mapping,
            resume_after_alignment: false,
            odometry_only: false,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SlamModeCommandResult {
    pub status: Status,
    pub cancelled_relocalization: Option<ManualRelocalizationCompletion>,
    pub reset_map_tracking: bool,
}

pub fn is_slam_mode_command(action: &str) -> bool {
    matches!(
        action,
        "pause_mapping"
            | "resume_mapping"
            | "restore_mapping"
            | "start_mapping"
            | "start_localization"
            | "start_odometry"
    )
}

pub fn execute_slam_mode_command(
    backend: &mut dyn SlamBackend,
    manual_relocalization: &mut ManualRelocalization,
    state: &mut SlamModeRuntimeState,
    action: &str,
    path: &str,
    pending_map_snapshot: bool,
    has_track_map_path: bool,
) -> SlamModeCommandResult {
    let mut result = SlamModeCommandResult::default();
    if pending_map_snapshot || backend.save_map_async_in_flight() {
        result.status = Status::error("map_snapshot_in_progress");
        return result;
    }
    if action == "pause_mapping" || action == "resume_mapping" {
        if manual_relocalization.pending() || backend.relocalize_async_in_flight() {
            result.status = Status::error("async_relocalization_in_progress");
            return result;
        }
        result.status = backend.pause_mapping(action == "pause_mapping");
        if result.status.ok && action == "resume_mapping" {
            state.odometry_only = false;
        }
        return result;
    }
    if (action == "restore_mapping" || action == "start_localization") && path.is_empty() {
        result.status = Status::error("missing_map_path");
        return result;
    }
    if manual_relocalization.pending() || backend.relocalize_async_in_flight() {
        // Mode switches preempt in-flight relocalization so leaving localization
        // (including emergency stop_to_standby) cannot be blocked by background
        // track_against_map or a pending manual relocalization worker.
        result.cancelled_relocalization = manual_relocalization.cancel(backend);
    }
    if action == "start_odometry" {
        if state.odometry_only && state.runtime_mode == SlamMode::Mapping && !has_track_map_path {
            result.status = Status::ok("odometry_already_active");
        } else {
            result.status = backend.start_odometry();
            if result.status.ok {
                state.runtime_mode = SlamMode::Mapping;
                state.resume_after_alignment = false;
                state.odometry_only = true;
            }
        }
    } else if action == "restore_mapping" {
        result.status = backend.reset();
        if result.status.ok {
            result.status = backend.restore_mapping(path);
        }
        if result.status.ok {
            state.runtime_mode = SlamMode::Localization;
            state.resume_after_alignment = true;
            state.odometry_only = false;
        }
    } else if action == "start_mapping" {
        result.status = backend.reset();
        if result.status.ok {
            result.status = backend.set_mode(SlamMode::Mapping, "");
        }
        if result.status.ok {
            state.runtime_mode = SlamMode::Mapping;
            state.resume_after_alignment = false;
            state.odometry_only = false;
        }
    } else {
        result.status = backend.set_mode(SlamMode::Localization, path);
        if result.status.ok {
            state.runtime_mode = SlamMode::Localization;
            state.resume_after_alignment = false;
            state.odometry_only = false;
        }
    }
    result.reset_map_tracking = result.status.ok;
    result
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;
    use std::thread::{self, JoinHandle};
    use std::time::{Duration, Instant};

    use super::*;
    use crate::manual_relocalization::{RelocalizationRequestIdentity, CANCELLED_BY_MODE_SWITCH};
    use crate::types::{
        GnssSample, ImuSample, LidarFrame, OdomSample, Pose3d, RelocalizationSearch, SlamConfig,
        SlamOutputs,
    };

    struct ThreadedRelocalizeBackend {
        cancel_flag: Arc<AtomicBool>,
        worker_started: Arc<AtomicBool>,
        worker_finished: Arc<AtomicBool>,
        worker: Option<JoinHandle<()>>,
        in_flight: bool,
        finish_worker_immediately: bool,
        save_in_flight: bool,
        mapping_paused: bool,
        cancel_calls: i32,
        current_mode: SlamMode,
        last_map_path: String,
        completed_result: Option<Status>,
        events: Vec<String>,
    }

    impl Default for ThreadedRelocalizeBackend {
        fn default() -> Self {
            Self {
                cancel_flag: Arc::new(AtomicBool::new(false)),
                worker_started: Arc::new(AtomicBool::new(false)),
                worker_finished: Arc::new(AtomicBool::new(false)),
                worker: None,
                in_flight: false,
                finish_worker_immediately: false,
                save_in_flight: false,
                mapping_paused: false,
                cancel_calls: 0,
                current_mode: SlamMode::Localization,
                last_map_path: String::new(),
                completed_result: None,
                events: Vec::new(),
            }
        }
    }

    impl Drop for ThreadedRelocalizeBackend {
        fn drop(&mut self) {
            self.cancel_relocalize_async();
        }
    }

    impl SlamBackend for ThreadedRelocalizeBackend {
        fn configure(&mut self, _: &SlamConfig) -> Status {
            Status::ok_default()
        }
        fn set_mode(&mut self, mode: SlamMode, map_path: &str) -> Status {
            self.events
                .push(format!("set_mode:{}:{map_path}", mode.as_str()));
            self.current_mode = mode;
            self.last_map_path = map_path.to_owned();
            Status::ok("mode_set")
        }
        fn pause_mapping(&mut self, paused: bool) -> Status {
            self.events.push(
                if paused {
                    "pause_mapping"
                } else {
                    "resume_mapping"
                }
                .to_owned(),
            );
            self.mapping_paused = paused;
            Status::ok(if paused {
                "mapping_paused"
            } else {
                "mapping_resumed"
            })
        }
        fn restore_mapping(&mut self, map_path: &str) -> Status {
            self.events.push(format!("restore_mapping:{map_path}"));
            self.current_mode = SlamMode::Localization;
            self.last_map_path = map_path.to_owned();
            Status::ok("mapping_restored_relocalization_required")
        }
        fn feed_imu(&mut self, _: &ImuSample) -> Status {
            Status::ok_default()
        }
        fn feed_lidar(&mut self, _: &LidarFrame) -> Status {
            Status::ok_default()
        }
        fn feed_gnss(&mut self, _: &GnssSample) -> Status {
            Status::ok_default()
        }
        fn feed_visual_odom(&mut self, _: &OdomSample) -> Status {
            Status::ok_default()
        }
        fn set_initial_pose(&mut self, _: &Pose3d) -> Status {
            Status::ok_default()
        }
        fn relocalize(&mut self, _: Option<&Pose3d>, _: RelocalizationSearch) -> Status {
            Status::ok_default()
        }
        fn start_relocalize_async(
            &mut self,
            _: Option<&Pose3d>,
            _: RelocalizationSearch,
        ) -> Status {
            if self.in_flight {
                return Status::error("async_relocalization_in_progress");
            }
            self.cancel_flag.store(false, Ordering::Release);
            self.worker_started.store(false, Ordering::Release);
            self.worker_finished.store(false, Ordering::Release);
            self.completed_result = None;
            self.in_flight = true;

            let finish_immediately = self.finish_worker_immediately;
            let cancel_flag = Arc::clone(&self.cancel_flag);
            let started = Arc::clone(&self.worker_started);
            let finished = Arc::clone(&self.worker_finished);
            self.worker = Some(thread::spawn(move || {
                started.store(true, Ordering::Release);
                if !finish_immediately {
                    let deadline = Instant::now() + Duration::from_secs(5);
                    while !cancel_flag.load(Ordering::Acquire) && Instant::now() < deadline {
                        thread::sleep(Duration::from_millis(1));
                    }
                }
                finished.store(true, Ordering::Release);
            }));

            while !self.worker_started.load(Ordering::Acquire) {
                thread::sleep(Duration::from_millis(1));
            }
            if finish_immediately {
                while !self.worker_finished.load(Ordering::Acquire) {
                    thread::sleep(Duration::from_millis(1));
                }
                self.completed_result = Some(Status::ok("stale_relocalization_result"));
            }
            Status::ok("async_relocalization_started")
        }
        fn poll_relocalize_async(&mut self) -> Option<Status> {
            if !self.in_flight || !self.worker_finished.load(Ordering::Acquire) {
                return None;
            }
            if let Some(handle) = self.worker.take() {
                let _ = handle.join();
            }
            self.in_flight = false;
            Some(
                self.completed_result
                    .take()
                    .unwrap_or_else(|| Status::ok("relocalized")),
            )
        }
        fn relocalize_async_in_flight(&self) -> bool {
            self.in_flight
        }
        fn cancel_relocalize_async(&mut self) {
            self.cancel_calls += 1;
            self.events.push("cancel_relocalize_async".to_owned());
            if !self.in_flight {
                return;
            }
            self.cancel_flag.store(true, Ordering::Release);
            if let Some(handle) = self.worker.take() {
                let _ = handle.join();
            }
            assert!(self.worker_finished.load(Ordering::Acquire));
            self.in_flight = false;
            self.completed_result = None;
        }
        fn save_map_async_in_flight(&self) -> bool {
            self.save_in_flight
        }
        fn tick(&mut self) -> Status {
            Status::ok_default()
        }
        fn save_map(&mut self, _: &str) -> Status {
            Status::ok_default()
        }
        fn load_map(&mut self, _: &str) -> Status {
            Status::ok_default()
        }
        fn outputs(&self) -> SlamOutputs {
            SlamOutputs::default()
        }
        fn reset(&mut self) -> Status {
            assert!(
                !self.in_flight,
                "reset_called_while_relocalization_in_flight"
            );
            self.events.push("reset".to_owned());
            Status::ok("reset")
        }
    }

    #[test]
    fn background_relocalize_cancelled_by_all_mode_switches() {
        let cases = [
            ("start_mapping", "", SlamMode::Mapping, false, false, false),
            ("start_odometry", "", SlamMode::Mapping, false, true, false),
            (
                "restore_mapping",
                "/tmp/map_restore/map.pcd",
                SlamMode::Localization,
                true,
                false,
                false,
            ),
            (
                "start_localization",
                "/tmp/map_next/map.pcd",
                SlamMode::Localization,
                false,
                false,
                false,
            ),
            ("start_mapping", "", SlamMode::Mapping, false, false, true),
        ];

        for (action, map_path, expected_mode, exp_resume, exp_odom_only, finish_before) in cases {
            assert!(is_slam_mode_command(action));
            let mut backend = ThreadedRelocalizeBackend::default();
            backend.finish_worker_immediately = finish_before;
            let mut manual = ManualRelocalization::new();
            let mut state = SlamModeRuntimeState {
                runtime_mode: SlamMode::Localization,
                resume_after_alignment: false,
                odometry_only: false,
            };

            assert!(
                backend
                    .start_relocalize_async(None, RelocalizationSearch::Global)
                    .ok
            );
            assert!(backend.relocalize_async_in_flight());

            let result = execute_slam_mode_command(
                &mut backend,
                &mut manual,
                &mut state,
                action,
                map_path,
                false,
                true,
            );
            assert!(result.status.ok);
            assert_ne!(result.status.message, "async_relocalization_in_progress");
            assert!(result.cancelled_relocalization.is_none());
            assert!(result.reset_map_tracking);
            assert_eq!(backend.cancel_calls, 1);
            assert!(!backend.relocalize_async_in_flight());
            assert!(backend.poll_relocalize_async().is_none());
            assert_eq!(state.runtime_mode, expected_mode);
            assert_eq!(state.resume_after_alignment, exp_resume);
            assert_eq!(state.odometry_only, exp_odom_only);
            assert_eq!(
                backend.events.first().map(String::as_str),
                Some("cancel_relocalize_async")
            );
        }
    }

    #[test]
    fn manual_relocalize_cancelled_with_reply_on_mode_switch() {
        let mut backend = ThreadedRelocalizeBackend::default();
        let mut manual = ManualRelocalization::new();
        let mut state = SlamModeRuntimeState {
            runtime_mode: SlamMode::Localization,
            resume_after_alignment: false,
            odometry_only: false,
        };

        let req = RelocalizationRequestIdentity {
            request_id: "manual-req-42".to_owned(),
            action: "seeded_relocalize".to_owned(),
            engine: "seeded_gicp".to_owned(),
        };
        let seed = Pose3d::translation(1.5, 0.0, 0.0);
        assert!(
            manual
                .start(
                    &mut backend,
                    req,
                    Some(&seed),
                    RelocalizationSearch::Automatic
                )
                .ok
        );
        assert!(manual.pending() && backend.relocalize_async_in_flight());

        let result = execute_slam_mode_command(
            &mut backend,
            &mut manual,
            &mut state,
            "start_odometry",
            "",
            false,
            true,
        );
        assert!(result.status.ok);
        assert!(result.reset_map_tracking);
        assert_eq!(state.runtime_mode, SlamMode::Mapping);
        assert!(state.odometry_only);
        let cancelled = result.cancelled_relocalization.unwrap();
        assert!(!cancelled.status.ok);
        assert_eq!(cancelled.status.message, CANCELLED_BY_MODE_SWITCH);
        assert_eq!(cancelled.request.request_id, "manual-req-42");
        assert_eq!(cancelled.request.action, "seeded_relocalize");
        assert_eq!(cancelled.request.engine, "seeded_gicp");
        assert!(!manual.pending());
        assert!(!backend.relocalize_async_in_flight());
        assert!(manual.poll(&mut backend).is_none());
    }

    #[test]
    fn save_map_rejection_and_validation_remain_intact() {
        for use_backend_flag in [false, true] {
            let mut backend = ThreadedRelocalizeBackend::default();
            backend.save_in_flight = use_backend_flag;
            let mut manual = ManualRelocalization::new();
            let mut state = SlamModeRuntimeState {
                runtime_mode: SlamMode::Localization,
                resume_after_alignment: false,
                odometry_only: false,
            };

            let req = RelocalizationRequestIdentity {
                request_id: "manual-req-save".to_owned(),
                action: "global_relocalize".to_owned(),
                engine: "bbs3d_gicp".to_owned(),
            };
            assert!(
                manual
                    .start(&mut backend, req, None, RelocalizationSearch::Global)
                    .ok
            );

            let result = execute_slam_mode_command(
                &mut backend,
                &mut manual,
                &mut state,
                "start_mapping",
                "",
                !use_backend_flag,
                true,
            );
            assert!(!result.status.ok);
            assert_eq!(result.status.message, "map_snapshot_in_progress");
            assert!(result.cancelled_relocalization.is_none());
            assert_eq!(backend.cancel_calls, 0);
            assert!(manual.pending() && backend.relocalize_async_in_flight());
            assert!(backend.events.is_empty());
            manual.cancel(&mut backend);
        }

        // Missing map_path rejects before cancelling in-flight relocalization.
        {
            let mut backend = ThreadedRelocalizeBackend::default();
            let mut manual = ManualRelocalization::new();
            let mut state = SlamModeRuntimeState {
                runtime_mode: SlamMode::Localization,
                resume_after_alignment: false,
                odometry_only: false,
            };
            assert!(
                backend
                    .start_relocalize_async(None, RelocalizationSearch::Global)
                    .ok
            );
            let result = execute_slam_mode_command(
                &mut backend,
                &mut manual,
                &mut state,
                "start_localization",
                "",
                false,
                true,
            );
            assert!(!result.status.ok && result.status.message == "missing_map_path");
            assert_eq!(backend.cancel_calls, 0);
            assert!(backend.relocalize_async_in_flight());
        }

        // pause_mapping keeps async relocalization guard.
        {
            let mut backend = ThreadedRelocalizeBackend::default();
            let mut manual = ManualRelocalization::new();
            let mut state = SlamModeRuntimeState {
                runtime_mode: SlamMode::Localization,
                resume_after_alignment: false,
                odometry_only: false,
            };
            assert!(
                backend
                    .start_relocalize_async(None, RelocalizationSearch::Global)
                    .ok
            );
            let result = execute_slam_mode_command(
                &mut backend,
                &mut manual,
                &mut state,
                "pause_mapping",
                "",
                false,
                true,
            );
            assert!(!result.status.ok && result.status.message == "async_relocalization_in_progress");
            assert_eq!(backend.cancel_calls, 0);
            assert!(backend.relocalize_async_in_flight());
        }
    }

    // Verify start_odometry via SlamBackend sets LtlioBackend odometry_only and start_mapping clears it.
    #[test]
    fn start_odometry_sets_backend_flag() {
        let mut backend = crate::ltlio_backend::LtlioBackend::new();
        assert!(backend.configure(&SlamConfig::default()).ok);
        let mut manual = ManualRelocalization::new();
        let mut state = SlamModeRuntimeState::default();

        let res = execute_slam_mode_command(
            &mut backend,
            &mut manual,
            &mut state,
            "start_odometry",
            "",
            false,
            false,
        );
        assert!(res.status.ok);
        assert!(state.odometry_only);
        let out = backend.outputs();
        assert_eq!(out.mode, "odometry");
        assert_eq!(out.global_map_state, "odometry_only");
        assert!(out.map_odom_tf.is_some());

        let res_map = execute_slam_mode_command(
            &mut backend,
            &mut manual,
            &mut state,
            "start_mapping",
            "",
            false,
            false,
        );
        assert!(res_map.status.ok);
        assert!(!state.odometry_only);
        let out_map = backend.outputs();
        assert_eq!(out_map.mode, "mapping");
        assert_ne!(out_map.global_map_state, "odometry_only");
    }
}
