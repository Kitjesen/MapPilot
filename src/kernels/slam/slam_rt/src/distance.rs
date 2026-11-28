#![forbid(unsafe_code)]

//! Planar travel distance tracker ported from `src/localization/slam/cpp/distance.hpp`.

use crate::types::{Pose3d, SlamOutputs};

/// Planar travel in continuous SLAM odom, before global map/GNSS corrections.
/// The total belongs to this localization process; a reset only changes its anchor.
#[derive(Clone, Debug, Default)]
pub struct TravelDistance {
    anchor: Option<Pose3d>,
    stamp_s: f64,
    epoch: u64,
    meters: f64,
}

impl TravelDistance {
    pub const MINIMUM_SEGMENT_M: f64 = 0.05;

    pub fn new() -> Self {
        Self::default()
    }

    pub fn update(&mut self, out: &SlamOutputs) {
        let Some(pose) = out.odometry_odom_body else {
            self.anchor = None;
            return;
        };
        if !out.stamp_s.is_finite() || !pose.x.is_finite() || !pose.y.is_finite() {
            self.anchor = None;
            return;
        }
        if let Some(anchor) = self.anchor {
            if self.epoch == out.source_epoch {
                if out.stamp_s == self.stamp_s {
                    return;
                }
                let dt = out.stamp_s - self.stamp_s;
                if dt > 0.0 && dt <= 2.0 {
                    let segment = (pose.x - anchor.x).hypot(pose.y - anchor.y);
                    // Accumulate from a fixed anchor, not each noisy frame. Slow movement
                    // still crosses the threshold; the pending remainder is below 5 cm.
                    if segment >= Self::MINIMUM_SEGMENT_M {
                        self.meters += segment;
                        self.anchor = Some(pose);
                    }
                } else {
                    self.anchor = Some(pose);
                }
            } else {
                self.anchor = Some(pose);
            }
        } else {
            self.anchor = Some(pose);
        }
        self.stamp_s = out.stamp_s;
        self.epoch = out.source_epoch;
    }

    pub fn meters(&self) -> Option<f64> {
        self.anchor.map(|_| self.meters)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::Transform3d;

    #[test]
    fn matches_cpp_travel_distance_contract() {
        let mut distance = TravelDistance::new();
        assert!(distance.meters().is_none());

        let mut out = SlamOutputs {
            source_epoch: 1,
            stamp_s: 1.0,
            odometry_odom_body: Some(Pose3d::default()),
            ..SlamOutputs::default()
        };
        distance.update(&out);
        assert_eq!(distance.meters(), Some(0.0));

        out.stamp_s = 1.1;
        out.odometry_odom_body = Some(Pose3d::translation(0.3, 0.4, 0.5));
        distance.update(&out);
        assert!((distance.meters().unwrap() - 0.5).abs() < 1e-12);
        // Repeated snapshot contributes nothing.
        distance.update(&out);
        assert!((distance.meters().unwrap() - 0.5).abs() < 1e-12);

        // Global corrections, including small loop closures, are not travel.
        out.stamp_s = 1.2;
        out.map_odom_tf = Some(Transform3d {
            frame_id: "map".to_owned(),
            child_frame_id: "odom".to_owned(),
            pose: Pose3d::translation(0.4, 0.0, 0.0),
        });
        distance.update(&out);
        out.stamp_s = 1.3;
        out.map_odom_tf = Some(Transform3d {
            frame_id: "map".to_owned(),
            child_frame_id: "odom".to_owned(),
            pose: Pose3d::translation(10.0, -2.0, 3.0),
        });
        distance.update(&out);
        assert!((distance.meters().unwrap() - 0.5).abs() < 1e-12);

        out.stamp_s = 1.4;
        out.odometry_odom_body = Some(Pose3d::translation(0.3, 0.9, 0.5));
        distance.update(&out);
        assert!((distance.meters().unwrap() - 1.0).abs() < 1e-12);

        // Discontinuities reanchor without inventing a connecting journey.
        out.source_epoch = 2;
        out.odometry_odom_body = Some(Pose3d::translation(100.0, 100.0, 0.0));
        distance.update(&out);
        out.stamp_s = 5.0;
        out.odometry_odom_body = Some(Pose3d::translation(200.0, 200.0, 0.0));
        distance.update(&out);
        out.stamp_s = 2.0;
        out.odometry_odom_body = Some(Pose3d::translation(300.0, 300.0, 0.0));
        distance.update(&out);
        assert!((distance.meters().unwrap() - 1.0).abs() < 1e-12);

        out.odometry_odom_body = None;
        distance.update(&out);
        assert!(distance.meters().is_none());
        out.stamp_s = 2.1;
        out.odometry_odom_body = Some(Pose3d::default());
        distance.update(&out);
        assert!((distance.meters().unwrap() - 1.0).abs() < 1e-12);
        out.stamp_s = 2.2;
        out.odometry_odom_body.as_mut().unwrap().x = f64::NAN;
        distance.update(&out);
        assert!(distance.meters().is_none());

        let mut restarted = TravelDistance::new();
        out.odometry_odom_body = Some(Pose3d::default());
        restarted.update(&out);
        assert_eq!(restarted.meters(), Some(0.0));
    }

    #[test]
    fn suppresses_stationary_jitter_and_preserves_slow_travel() {
        let mut stationary = TravelDistance::new();
        let mut out = SlamOutputs {
            source_epoch: 1,
            stamp_s: 1.0,
            odometry_odom_body: Some(Pose3d::default()),
            ..SlamOutputs::default()
        };
        stationary.update(&out);
        for i in 1..=2000 {
            out.stamp_s = 1.0 + i as f64 * 0.1;
            out.odometry_odom_body = Some(Pose3d::translation(
                0.008 * (i as f64 * 0.7).sin(),
                0.006 * (i as f64 * 0.9).cos(),
                0.0,
            ));
            stationary.update(&out);
        }
        assert_eq!(stationary.meters(), Some(0.0));

        let mut slow = TravelDistance::new();
        out.stamp_s = 1.0;
        out.odometry_odom_body = Some(Pose3d::default());
        slow.update(&out);
        for i in 1..=1000 {
            out.stamp_s = 1.0 + i as f64 * 0.02;
            out.odometry_odom_body.as_mut().unwrap().x = i as f64 * 0.001;
            slow.update(&out);
        }
        assert!(slow.meters().unwrap() > 0.95 && slow.meters().unwrap() <= 1.0);
        for i in 1..=1000 {
            out.stamp_s = 21.0 + i as f64 * 0.02;
            out.odometry_odom_body.as_mut().unwrap().x = 1.0 - i as f64 * 0.001;
            slow.update(&out);
        }
        assert!(slow.meters().unwrap() > 1.9 && slow.meters().unwrap() <= 2.0);

        let before_rotation = slow.meters().unwrap();
        for i in 1..=100 {
            out.stamp_s += 0.1;
            let pose = out.odometry_odom_body.as_mut().unwrap();
            pose.qz = (i as f64 * 0.01).sin();
            pose.qw = (i as f64 * 0.01).cos();
            slow.update(&out);
        }
        assert_eq!(slow.meters(), Some(before_rotation));
    }

    #[test]
    fn discontinuity_clears_uncommitted_segment_without_bridging() {
        for boundary in 0..4 {
            let mut interrupted = TravelDistance::new();
            let mut out = SlamOutputs {
                source_epoch: 1,
                stamp_s: 1.0,
                odometry_odom_body: Some(Pose3d::default()),
                ..SlamOutputs::default()
            };
            interrupted.update(&out);
            out.stamp_s = 1.1;
            out.odometry_odom_body.as_mut().unwrap().x = 0.04;
            interrupted.update(&out);
            assert_eq!(interrupted.meters(), Some(0.0));
            match boundary {
                0 => out.stamp_s += 3.0,
                1 => out.source_epoch += 1,
                2 => out.stamp_s -= 1.0,
                3 => {
                    out.odometry_odom_body = None;
                    interrupted.update(&out);
                    assert!(interrupted.meters().is_none());
                    out.odometry_odom_body = Some(Pose3d::default());
                }
                _ => unreachable!(),
            }
            out.odometry_odom_body.as_mut().unwrap().x = 10.0;
            interrupted.update(&out);
            assert_eq!(interrupted.meters(), Some(0.0));
            out.stamp_s += 0.1;
            out.odometry_odom_body.as_mut().unwrap().x = 10.1;
            interrupted.update(&out);
            assert!((interrupted.meters().unwrap() - 0.1).abs() < 1e-12);
        }
    }
}
