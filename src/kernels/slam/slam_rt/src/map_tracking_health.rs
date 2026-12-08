#![forbid(unsafe_code)]

//! Saved-map tracking health projection ported from
//! `src/localization/slam/cpp/map_tracking_health.hpp`.

use crate::types::SlamState;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MapTrackingHealthInput {
    pub enabled: bool,
    pub period_s: f64,
    pub consecutive_failures: i32,
    pub successes: u64,
    pub last_success_age_s: f64,
    pub degraded_failure_count: i32,
    pub transport_active: bool,
}

impl Default for MapTrackingHealthInput {
    fn default() -> Self {
        Self {
            enabled: false,
            period_s: 5.0,
            consecutive_failures: 0,
            successes: 0,
            last_success_age_s: -1.0,
            degraded_failure_count: 3,
            transport_active: false,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct MapTrackingHealthProjection {
    pub state: SlamState,
    pub confidence: f64,
    pub reason: String,
    pub degraded: bool,
    pub stale_after_s: f64,
}

impl Default for MapTrackingHealthProjection {
    fn default() -> Self {
        Self {
            state: SlamState::Unconfigured,
            confidence: 0.0,
            reason: String::new(),
            degraded: false,
            stale_after_s: 0.0,
        }
    }
}

pub fn project_map_tracking_health(
    backend_state: SlamState,
    backend_confidence: f64,
    backend_reason: &str,
    tracking: &MapTrackingHealthInput,
) -> MapTrackingHealthProjection {
    let failure_limit = tracking.degraded_failure_count.max(1);
    let mut out = MapTrackingHealthProjection {
        state: backend_state,
        confidence: backend_confidence,
        reason: backend_reason.to_owned(),
        degraded: false,
        stale_after_s: 10.0_f64.max((failure_limit as f64) * 1.0_f64.max(tracking.period_s)),
    };
    if !tracking.enabled {
        return out;
    }

    // Never overwrite a backend LIO fault with periodic map-ICP lag reasons so navd can
    // still distinguish LIO frontend degradation from static-map ICP misses.
    let backend_unhealthy = matches!(
        backend_state,
        SlamState::Degraded | SlamState::Lost | SlamState::Failed
    );
    if backend_unhealthy {
        return out;
    }

    if tracking.successes == 0 {
        out.confidence = 0.0;
        if tracking.consecutive_failures >= failure_limit {
            out.state = SlamState::Degraded;
            out.reason = "map_tracking_initial_alignment_failed".to_owned();
            out.degraded = true;
        } else {
            out.state = SlamState::Localizing;
            out.reason = "map_tracking_initial_alignment_pending".to_owned();
        }
        return out;
    }

    if tracking.consecutive_failures >= failure_limit {
        out.state = SlamState::Degraded;
        out.confidence = 0.0;
        out.reason = "map_tracking_repeated_failures".to_owned();
        out.degraded = true;
        return out;
    }

    // Cabin scans intentionally do not match the static building map. Preserve
    // the last alignment while transport is active, without masking actual
    // backend failures or an alignment that has never succeeded.
    if tracking.transport_active {
        return out;
    }
    if tracking.last_success_age_s < 0.0 || tracking.last_success_age_s > out.stale_after_s {
        out.state = SlamState::Degraded;
        out.confidence = 0.0;
        out.reason = "map_tracking_stale".to_owned();
        out.degraded = true;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_cpp_map_tracking_health_contract() {
        let disabled = MapTrackingHealthInput::default();
        let passthrough =
            project_map_tracking_health(SlamState::Tracking, 0.9, "tracking", &disabled);
        assert_eq!(passthrough.state, SlamState::Tracking);
        assert!((passthrough.confidence - 0.9).abs() < 1e-9);

        let pending = MapTrackingHealthInput {
            enabled: true,
            ..MapTrackingHealthInput::default()
        };
        let initial = project_map_tracking_health(SlamState::Tracking, 1.0, "tracking", &pending);
        assert_eq!(initial.state, SlamState::Localizing);
        assert_eq!(initial.confidence, 0.0);

        let repeated = MapTrackingHealthInput {
            consecutive_failures: 3,
            ..pending
        };
        let failed = project_map_tracking_health(SlamState::Tracking, 1.0, "tracking", &repeated);
        assert_eq!(failed.state, SlamState::Degraded);
        assert_eq!(failed.reason, "map_tracking_initial_alignment_failed");
        assert!(failed.degraded);

        let recent = MapTrackingHealthInput {
            successes: 2,
            last_success_age_s: 8.0,
            ..pending
        };
        let healthy = project_map_tracking_health(SlamState::Tracking, 0.8, "tracking", &recent);
        assert_eq!(healthy.state, SlamState::Tracking);
        assert!((healthy.confidence - 0.8).abs() < 1e-9);

        let repeated_after_success = MapTrackingHealthInput {
            consecutive_failures: 3,
            ..recent
        };
        let repeated_result = project_map_tracking_health(
            SlamState::Tracking,
            1.0,
            "tracking",
            &repeated_after_success,
        );
        assert_eq!(repeated_result.state, SlamState::Degraded);
        assert_eq!(repeated_result.reason, "map_tracking_repeated_failures");

        let stale = MapTrackingHealthInput {
            last_success_age_s: 21.0,
            ..recent
        };
        let stale_result =
            project_map_tracking_health(SlamState::Tracking, 1.0, "tracking", &stale);
        assert_eq!(stale_result.state, SlamState::Degraded);
        assert_eq!(stale_result.reason, "map_tracking_stale");
        assert_eq!(stale_result.confidence, 0.0);

        let mut transport = MapTrackingHealthInput {
            transport_active: true,
            last_success_age_s: 120.0,
            ..stale
        };
        let riding = project_map_tracking_health(SlamState::Tracking, 0.8, "tracking", &transport);
        assert_eq!(riding.state, SlamState::Tracking);
        assert!(!riding.degraded);
        assert_eq!(riding.confidence, 0.8);

        let mut failed_transport = MapTrackingHealthInput {
            consecutive_failures: 3,
            ..transport
        };
        assert_eq!(
            project_map_tracking_health(SlamState::Tracking, 0.8, "tracking", &failed_transport)
                .reason,
            "map_tracking_repeated_failures"
        );
        failed_transport.successes = 0;
        failed_transport.consecutive_failures = 0;
        assert_eq!(
            project_map_tracking_health(SlamState::Tracking, 0.8, "tracking", &failed_transport)
                .state,
            SlamState::Localizing
        );

        transport.transport_active = false;
        assert_eq!(
            project_map_tracking_health(SlamState::Tracking, 0.8, "tracking", &transport).reason,
            "map_tracking_stale"
        );
        transport.transport_active = true;
        assert_eq!(
            project_map_tracking_health(SlamState::Lost, 0.0, "backend_lost", &transport).state,
            SlamState::Lost
        );

        let lost = project_map_tracking_health(SlamState::Lost, 0.0, "backend_lost", &stale);
        assert_eq!(lost.state, SlamState::Lost);
        assert_eq!(lost.reason, "backend_lost");

        // Backend LIO Degraded must not be masked as map_tracking_stale or repeated_failures.
        let lio_degraded = project_map_tracking_health(
            SlamState::Degraded,
            0.0,
            "translation_jump_rejected",
            &stale,
        );
        assert_eq!(lio_degraded.state, SlamState::Degraded);
        assert_eq!(lio_degraded.reason, "translation_jump_rejected");

        // Ongoing failure count scales stale_after_s proportionally (6 * 5s = 30s).
        let relaxed = MapTrackingHealthInput {
            degraded_failure_count: 6,
            last_success_age_s: 21.0,
            ..recent
        };
        let relaxed_ok =
            project_map_tracking_health(SlamState::Tracking, 0.9, "tracking", &relaxed);
        assert_eq!(relaxed_ok.state, SlamState::Tracking);
        assert!((relaxed_ok.stale_after_s - 30.0).abs() < 1e-9);
        let relaxed_stale = project_map_tracking_health(
            SlamState::Tracking,
            0.9,
            "tracking",
            &MapTrackingHealthInput {
                last_success_age_s: 31.0,
                ..relaxed
            },
        );
        assert_eq!(relaxed_stale.state, SlamState::Degraded);
        assert_eq!(relaxed_stale.reason, "map_tracking_stale");
    }
}
