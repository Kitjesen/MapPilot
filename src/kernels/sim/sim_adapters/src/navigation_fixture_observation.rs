#![forbid(unsafe_code)]

//! Navigation fixture pose/scan pairing state (`navigation_fixture_observation.hpp`).

use crate::lidar_types::OdomPrior;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct NavigationFixtureObservation {
    pub sequence: u64,
    pub reset_epoch: u64,
    pub timestamp_ns: u64,
    pub pose: OdomPrior,
}

#[derive(Debug, Clone, Default)]
pub struct NavigationFixtureObservationState {
    has_pose: bool,
    pose_timestamp_ns: u64,
    latest_pose_timestamp_ns: u64,
    reset_epoch: u64,
    sequence: u64,
    pose: OdomPrior,
}

impl NavigationFixtureObservationState {
    pub fn new() -> Self {
        Self::default()
    }

    /// Rotates world-frame free-joint linear velocity into the body frame.
    pub fn body_velocity(pose: &OdomPrior) -> [f64; 3] {
        let (x, y, z, w) = (pose.qx, pose.qy, pose.qz, pose.qw);
        let s = 2.0 / (x * x + y * y + z * z + w * w);
        [
            (1.0 - s * (y * y + z * z)) * pose.vx
                + s * (x * y + w * z) * pose.vy
                + s * (x * z - w * y) * pose.vz,
            s * (x * y - w * z) * pose.vx
                + (1.0 - s * (x * x + z * z)) * pose.vy
                + s * (y * z + w * x) * pose.vz,
            s * (x * z + w * y) * pose.vx
                + s * (y * z - w * x) * pose.vy
                + (1.0 - s * (x * x + y * y)) * pose.vz,
        ]
    }

    /// Records a truth pose; returns whether live odometry should be published
    /// (older captured poses still pair scans without rewinding live odometry).
    pub fn record_pose(&mut self, timestamp_ns: u64, pose: OdomPrior) -> Result<bool, String> {
        if timestamp_ns == 0 || !Self::valid_pose(&pose) {
            self.invalidate();
            return Err("navigation fixture pose is invalid".to_owned());
        }
        self.pose_timestamp_ns = timestamp_ns;
        self.pose = pose;
        self.has_pose = true;
        let publish_live = timestamp_ns > self.latest_pose_timestamp_ns;
        if publish_live {
            self.latest_pose_timestamp_ns = timestamp_ns;
        }
        Ok(publish_live)
    }

    pub fn match_scan(&mut self, timestamp_ns: u64) -> Result<NavigationFixtureObservation, String> {
        if !self.has_pose {
            return Err("navigation fixture scan has no matching pose".to_owned());
        }
        if timestamp_ns == 0 || timestamp_ns != self.pose_timestamp_ns {
            return Err("navigation fixture scan timestamp does not match pose".to_owned());
        }
        if self.sequence == u64::MAX {
            return Err("navigation fixture observation sequence exhausted".to_owned());
        }
        if self.reset_epoch == 0 {
            self.reset_epoch = timestamp_ns;
        }
        self.sequence += 1;
        Ok(NavigationFixtureObservation {
            sequence: self.sequence,
            reset_epoch: self.reset_epoch,
            timestamp_ns,
            pose: self.pose,
        })
    }

    pub fn invalidate(&mut self) {
        self.has_pose = false;
        self.pose_timestamp_ns = 0;
        self.pose = OdomPrior::default();
    }

    fn valid_pose(pose: &OdomPrior) -> bool {
        let values = [
            pose.x, pose.y, pose.z, pose.qx, pose.qy, pose.qz, pose.qw,
        ];
        if !values.iter().all(|v| v.is_finite()) {
            return false;
        }
        let norm = pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz + pose.qw * pose.qw;
        norm.is_finite() && norm > 1e-12
    }
}
