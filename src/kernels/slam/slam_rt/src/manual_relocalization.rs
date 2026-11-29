#![forbid(unsafe_code)]

//! Async manual relocalization request tracker ported from
//! `src/localization/slam/cpp/manual_relocalization.hpp`.

use crate::types::{Pose3d, RelocalizationSearch, SlamBackend, Status};

pub const CANCELLED_BY_MODE_SWITCH: &str = "relocalization_cancelled_by_mode_switch";
pub const CANCELLED_BY_BACKEND_RESET: &str = "relocalization_cancelled_by_backend_reset";

/// Owned request identity kept alive until async registration completes.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RelocalizationRequestIdentity {
    pub request_id: String,
    pub action: String,
    pub engine: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ManualRelocalizationCompletion {
    pub request: RelocalizationRequestIdentity,
    pub status: Status,
}

#[derive(Clone, Debug, Default)]
pub struct ManualRelocalization {
    request: Option<RelocalizationRequestIdentity>,
}

impl ManualRelocalization {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn pending(&self) -> bool {
        self.request.is_some()
    }

    pub fn owns(&self, request_id: &str) -> bool {
        self.request
            .as_ref()
            .is_some_and(|req| req.request_id == request_id)
    }

    pub fn start(
        &mut self,
        backend: &mut dyn SlamBackend,
        request: RelocalizationRequestIdentity,
        guess: Option<&Pose3d>,
        search: RelocalizationSearch,
    ) -> Status {
        if self.pending() || backend.relocalize_async_in_flight() {
            return Status::error("async_relocalization_in_progress");
        }
        let status = backend.start_relocalize_async(guess, search);
        if status.ok {
            self.request = Some(request);
        }
        status
    }

    pub fn poll(&mut self, backend: &mut dyn SlamBackend) -> Option<ManualRelocalizationCompletion> {
        if self.request.is_none() {
            return None;
        }
        if let Some(status) = backend.poll_relocalize_async() {
            let request = self.request.take()?;
            return Some(ManualRelocalizationCompletion { request, status });
        }
        // Backend reset/cancelled the worker out from under us; release the pending request.
        if !backend.relocalize_async_in_flight() {
            let request = self.request.take()?;
            return Some(ManualRelocalizationCompletion {
                request,
                status: Status::error(CANCELLED_BY_BACKEND_RESET),
            });
        }
        None
    }

    pub fn cancel(
        &mut self,
        backend: &mut dyn SlamBackend,
    ) -> Option<ManualRelocalizationCompletion> {
        self.cancel_with_reason(backend, CANCELLED_BY_MODE_SWITCH)
    }

    pub fn cancel_with_reason(
        &mut self,
        backend: &mut dyn SlamBackend,
        reason: impl Into<String>,
    ) -> Option<ManualRelocalizationCompletion> {
        backend.cancel_relocalize_async();
        let request = self.request.take()?;
        Some(ManualRelocalizationCompletion {
            request,
            status: Status::error(reason),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{
        GnssSample, ImuSample, LidarFrame, OdomSample, SlamConfig, SlamMode, SlamOutputs,
    };

    struct MockBackend {
        ticks: i32,
        scans: i32,
        starts: i32,
        cancels: i32,
        in_flight: bool,
        completion: Option<Status>,
        start_status: Status,
        seed: Option<Pose3d>,
        search: RelocalizationSearch,
    }

    impl Default for MockBackend {
        fn default() -> Self {
            Self {
                ticks: 0,
                scans: 0,
                starts: 0,
                cancels: 0,
                in_flight: false,
                completion: None,
                start_status: Status::ok_default(),
                seed: None,
                search: RelocalizationSearch::Automatic,
            }
        }
    }

    impl SlamBackend for MockBackend {
        fn configure(&mut self, _: &SlamConfig) -> Status {
            Status::ok_default()
        }
        fn set_mode(&mut self, _: SlamMode, _: &str) -> Status {
            Status::ok_default()
        }
        fn feed_imu(&mut self, _: &ImuSample) -> Status {
            Status::ok_default()
        }
        fn feed_lidar(&mut self, _: &LidarFrame) -> Status {
            self.scans += 1;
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
            panic!("synchronous registration must not run on the sensor loop");
        }
        fn start_relocalize_async(
            &mut self,
            guess: Option<&Pose3d>,
            mode: RelocalizationSearch,
        ) -> Status {
            self.starts += 1;
            self.seed = guess.copied();
            self.search = mode;
            self.in_flight = self.start_status.ok;
            self.start_status.clone()
        }
        fn poll_relocalize_async(&mut self) -> Option<Status> {
            let result = self.completion.take();
            if result.is_some() {
                self.in_flight = false;
            }
            result
        }
        fn relocalize_async_in_flight(&self) -> bool {
            self.in_flight
        }
        fn cancel_relocalize_async(&mut self) {
            self.cancels += 1;
            self.in_flight = false;
            self.completion = None;
        }
        fn tick(&mut self) -> Status {
            self.ticks += 1;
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
            Status::ok_default()
        }
    }

    #[test]
    fn matches_cpp_manual_relocalization_contract() {
        let mut backend = MockBackend::default();
        let mut manual = ManualRelocalization::new();
        let identity = RelocalizationRequestIdentity {
            request_id: "original-request".to_owned(),
            action: "seeded_relocalize".to_owned(),
            engine: "seeded_gicp".to_owned(),
        };
        let mut seed = Pose3d::default();
        seed.z = 0.35;

        assert!(
            manual
                .start(
                    &mut backend,
                    identity,
                    Some(&seed),
                    RelocalizationSearch::Automatic
                )
                .ok
        );
        let reused = RelocalizationRequestIdentity {
            request_id: "DDS storage reused".to_owned(),
            action: "changed".to_owned(),
            engine: "changed".to_owned(),
        };
        assert!(manual.owns("original-request"));
        assert_eq!(backend.seed.unwrap().z, 0.35);
        assert!(
            !manual
                .start(
                    &mut backend,
                    reused.clone(),
                    Some(&seed),
                    RelocalizationSearch::Automatic
                )
                .ok
        );
        assert_eq!(backend.starts, 1);

        for _ in 0..50 {
            backend.feed_lidar(&LidarFrame::default());
            backend.tick();
            assert!(manual.poll(&mut backend).is_none());
        }
        assert_eq!(backend.scans, 50);
        assert_eq!(backend.ticks, 50);

        backend.completion = Some(Status::ok("seed_verified"));
        let done = manual.poll(&mut backend).unwrap();
        assert!(done.status.ok);
        assert_eq!(done.request.request_id, "original-request");
        assert_eq!(done.request.action, "seeded_relocalize");
        assert_eq!(done.request.engine, "seeded_gicp");
        assert!(!manual.pending());
        assert!(manual.poll(&mut backend).is_none());

        // Periodic tracker owns the native worker.
        backend.in_flight = true;
        assert!(
            !manual
                .start(
                    &mut backend,
                    reused.clone(),
                    None,
                    RelocalizationSearch::Global
                )
                .ok
        );
        backend.completion = Some(Status::ok("periodic"));
        assert!(manual.poll(&mut backend).is_none());
        assert!(backend.completion.is_some());
        backend.poll_relocalize_async();

        assert!(
            manual
                .start(
                    &mut backend,
                    reused.clone(),
                    None,
                    RelocalizationSearch::Global
                )
                .ok
        );
        assert!(backend.seed.is_none());
        assert_eq!(backend.search, RelocalizationSearch::Global);
        backend.completion = Some(Status::error("quality_rejected"));
        let done = manual.poll(&mut backend).unwrap();
        assert!(!done.status.ok && done.status.message == "quality_rejected");

        backend.start_status = Status::error("registered_cloud_unavailable");
        assert!(
            !manual
                .start(&mut backend, reused, None, RelocalizationSearch::Global)
                .ok
        );
        assert!(!manual.pending());

        backend.start_status = Status::ok_default();
        let cancellable = RelocalizationRequestIdentity {
            request_id: "cancel-req".to_owned(),
            action: "global_relocalize".to_owned(),
            engine: "bbs3d_gicp".to_owned(),
        };
        assert!(
            manual
                .start(&mut backend, cancellable, None, RelocalizationSearch::Global)
                .ok
        );
        backend.completion = Some(Status::ok("stale_result"));
        let cancelled = manual.cancel(&mut backend).unwrap();
        assert!(!cancelled.status.ok);
        assert_eq!(cancelled.status.message, CANCELLED_BY_MODE_SWITCH);
        assert_eq!(cancelled.request.request_id, "cancel-req");
        assert!(!manual.pending());
        assert!(!backend.relocalize_async_in_flight());
        assert!(backend.completion.is_none());

        backend.in_flight = true;
        assert!(manual.cancel(&mut backend).is_none());
        assert!(!backend.relocalize_async_in_flight());
    }

    // Verify poll() releases a wedged request when the backend cancels the worker internally.
    #[test]
    fn poll_recovers_after_backend_reset() {
        let mut backend = MockBackend::default();
        let mut manual = ManualRelocalization::new();
        let req = RelocalizationRequestIdentity {
            request_id: "reset-req".to_owned(),
            action: "global_relocalize".to_owned(),
            engine: "bbs3d_gicp".to_owned(),
        };
        assert!(
            manual
                .start(&mut backend, req, None, RelocalizationSearch::Global)
                .ok
        );
        assert!(manual.pending());

        // Simulate reset_frontend_keeping_map() cancelling the worker directly.
        backend.cancel_relocalize_async();
        assert!(!backend.relocalize_async_in_flight());

        let lost = manual.poll(&mut backend).expect("expected reset error");
        assert!(!lost.status.ok);
        assert_eq!(lost.status.message, CANCELLED_BY_BACKEND_RESET);
        assert_eq!(lost.request.request_id, "reset-req");
        assert!(!manual.pending());

        // Subsequent manual relocalization must be accepted immediately.
        let retry = RelocalizationRequestIdentity {
            request_id: "retry-req".to_owned(),
            action: "global_relocalize".to_owned(),
            engine: "bbs3d_gicp".to_owned(),
        };
        assert!(
            manual
                .start(&mut backend, retry, None, RelocalizationSearch::Global)
                .ok
        );
        assert!(manual.pending());
    }
}
