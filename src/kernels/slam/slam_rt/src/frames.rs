#![forbid(unsafe_code)]

//! Pose composition and map-frame resolution ported from
//! `src/localization/slam/cpp/frames.hpp`.

use crate::types::{Pose3d, SlamOutputs};

fn normalize_quat(x: &mut f64, y: &mut f64, z: &mut f64, w: &mut f64) {
    let norm = (*x * *x + *y * *y + *z * *z + *w * *w).sqrt();
    if !norm.is_finite() || norm <= 1e-12 {
        *x = 0.0;
        *y = 0.0;
        *z = 0.0;
        *w = 1.0;
        return;
    }
    *x /= norm;
    *y /= norm;
    *z /= norm;
    *w /= norm;
}

/// Parent<-child poses. Resolve one source snapshot before exporting to consumers.
pub fn compose_poses(lhs: &Pose3d, rhs: &Pose3d) -> Pose3d {
    let mut lx = lhs.qx;
    let mut ly = lhs.qy;
    let mut lz = lhs.qz;
    let mut lw = lhs.qw;
    let mut rx = rhs.qx;
    let mut ry = rhs.qy;
    let mut rz = rhs.qz;
    let mut rw = rhs.qw;
    normalize_quat(&mut lx, &mut ly, &mut lz, &mut lw);
    normalize_quat(&mut rx, &mut ry, &mut rz, &mut rw);

    let tx = 2.0 * (ly * rhs.z - lz * rhs.y);
    let ty = 2.0 * (lz * rhs.x - lx * rhs.z);
    let tz = 2.0 * (lx * rhs.y - ly * rhs.x);

    let mut out = Pose3d {
        x: lhs.x + rhs.x + lw * tx + (ly * tz - lz * ty),
        y: lhs.y + rhs.y + lw * ty + (lz * tx - lx * tz),
        z: lhs.z + rhs.z + lw * tz + (lx * ty - ly * tx),
        qx: lw * rx + lx * rw + ly * rz - lz * ry,
        qy: lw * ry - lx * rz + ly * rw + lz * rx,
        qz: lw * rz + lx * ry - ly * rx + lz * rw,
        qw: lw * rw - lx * rx - ly * ry - lz * rz,
    };
    normalize_quat(&mut out.qx, &mut out.qy, &mut out.qz, &mut out.qw);
    out
}

/// Inverse of a rigid 3D pose `T^{-1} = (R^T, -R^T * t)`.
pub fn inverse_pose(pose: &Pose3d) -> Pose3d {
    let mut qx = pose.qx;
    let mut qy = pose.qy;
    let mut qz = pose.qz;
    let mut qw = pose.qw;
    normalize_quat(&mut qx, &mut qy, &mut qz, &mut qw);
    let ix = -qx;
    let iy = -qy;
    let iz = -qz;
    let iw = qw;
    let tx = 2.0 * (iy * (-pose.z) - iz * (-pose.y));
    let ty = 2.0 * (iz * (-pose.x) - ix * (-pose.z));
    let tz = 2.0 * (ix * (-pose.y) - iy * (-pose.x));
    Pose3d {
        x: -pose.x + iw * tx + (iy * tz - iz * ty),
        y: -pose.y + iw * ty + (iz * tx - ix * tz),
        z: -pose.z + iw * tz + (ix * ty - iy * tx),
        qx: ix,
        qy: iy,
        qz: iz,
        qw: iw,
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MapFrames {
    pub body: Option<Pose3d>,
    pub scan_body: Option<Pose3d>,
    pub scan_lidar: Option<Pose3d>,
}

pub fn resolve_map_frames(out: &SlamOutputs, body_lidar: &Pose3d) -> MapFrames {
    let mut frames = MapFrames::default();
    let Some(map_odom_tf) = &out.map_odom_tf else {
        return frames;
    };
    if let Some(odom_body) = &out.odometry_odom_body {
        frames.body = Some(compose_poses(&map_odom_tf.pose, odom_body));
    }
    if let Some(scan_body_odom) = &out.state_estimation_at_scan {
        let scan_body = compose_poses(&map_odom_tf.pose, scan_body_odom);
        let scan_lidar = compose_poses(&scan_body, body_lidar);
        frames.scan_body = Some(scan_body);
        frames.scan_lidar = Some(scan_lidar);
    }
    frames
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::Transform3d;

    #[test]
    fn matches_cpp_map_frames_contract() {
        let mut out = SlamOutputs::default();
        let odom_body = Pose3d {
            x: 2.0,
            y: 1.0,
            z: 0.5,
            qx: 0.2_f64.sin(),
            qy: 0.0,
            qz: 0.0,
            qw: 0.2_f64.cos(),
        };
        out.odometry_odom_body = Some(odom_body);
        out.state_estimation_at_scan = Some(odom_body);
        let mount = Pose3d::translation(0.16, 0.0, 0.12);

        assert!(resolve_map_frames(&out, &mount).body.is_none());

        let half_sqrt = 0.5_f64.sqrt();
        out.map_odom_tf = Some(Transform3d {
            frame_id: "map".to_owned(),
            child_frame_id: "odom".to_owned(),
            pose: Pose3d {
                x: 10.0,
                y: -2.0,
                z: 3.0,
                qx: 0.0,
                qy: 0.0,
                qz: half_sqrt,
                qw: half_sqrt,
            },
        });

        let frames = resolve_map_frames(&out, &mount);
        let body = frames.body.unwrap();
        let scan_body = frames.scan_body.unwrap();
        let scan_lidar = frames.scan_lidar.unwrap();

        assert!((body.x - 9.0).abs() < 1e-12);
        assert!(body.y.abs() < 1e-12);
        assert!((body.z - 3.5).abs() < 1e-12);
        assert!((body.qx - half_sqrt * 0.2_f64.sin()).abs() < 1e-12);
        assert!((body.qy - half_sqrt * 0.2_f64.sin()).abs() < 1e-12);
        assert_eq!(scan_body, body);

        // The lidar ray starts at the mounted sensor, including the current body tilt.
        assert!((scan_lidar.x - (9.0 + 0.12 * 0.4_f64.sin())).abs() < 1e-12);
        assert!((scan_lidar.y - 0.16).abs() < 1e-12);
        assert!((scan_lidar.z - (3.5 + 0.12 * 0.4_f64.cos())).abs() < 1e-12);

        out.map_odom_tf.as_mut().unwrap().pose.x += 1.0;
        let frames = resolve_map_frames(&out, &mount);
        assert!((frames.body.unwrap().x - 10.0).abs() < 1e-12);
        assert!((frames.scan_body.unwrap().x - 10.0).abs() < 1e-12);

        out.map_odom_tf = None;
        let frames = resolve_map_frames(&out, &mount);
        assert!(frames.body.is_none() && frames.scan_body.is_none() && frames.scan_lidar.is_none());
    }

    #[test]
    fn degenerate_quaternion_normalizes_to_identity() {
        let degenerate = Pose3d {
            x: 1.0,
            y: 2.0,
            z: 3.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 0.0,
        };
        let composed = compose_poses(&degenerate, &Pose3d::translation(4.0, 5.0, 6.0));
        assert!((composed.x - 5.0).abs() < 1e-12);
        assert!((composed.y - 7.0).abs() < 1e-12);
        assert!((composed.z - 9.0).abs() < 1e-12);
        assert_eq!(composed.qw, 1.0);
    }
}
