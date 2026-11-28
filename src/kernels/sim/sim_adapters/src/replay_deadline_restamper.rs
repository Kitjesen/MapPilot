#![forbid(unsafe_code)]

//! Replay deadline restamper matching `replay_deadline_restamper.hpp`.

use std::time::{Instant, SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone, Default)]
pub struct ReplayDeadlineRestamper {
    cached_source_ns: Option<u64>,
    cached_output_ns: Option<u64>,
}

impl ReplayDeadlineRestamper {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stamp_ns(&mut self, source_timestamp_ns: u64, target_deadline: Instant) -> u64 {
        self.stamp_ns_at(
            source_timestamp_ns,
            target_deadline,
            SystemTime::now(),
            Instant::now(),
        )
    }

    pub fn stamp_ns_at(
        &mut self,
        source_timestamp_ns: u64,
        target_deadline: Instant,
        realtime_now: SystemTime,
        steady_now: Instant,
    ) -> u64 {
        let realtime_now_ns = realtime_now
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos().min(u64::MAX as u128) as u64)
            .unwrap_or(0);

        if self.cached_source_ns == Some(source_timestamp_ns) {
            if let Some(cached) = self.cached_output_ns {
                if cached <= realtime_now_ns {
                    return cached;
                }
            }
        }

        let lateness_ns = if steady_now > target_deadline {
            steady_now
                .duration_since(target_deadline)
                .as_nanos()
                .min(u64::MAX as u128) as u64
        } else {
            0
        };
        let output_ns = realtime_now_ns.saturating_sub(lateness_ns);
        self.cached_source_ns = Some(source_timestamp_ns);
        self.cached_output_ns = Some(output_ns);
        output_ns
    }
}
