#![forbid(unsafe_code)]

//! Truth status snapshot JSON formatting for explicit MuJoCo navigation fixtures.

use crate::lidar_types::OdomPrior;
use crate::navigation_fixture_observation::NavigationFixtureObservationState;

pub fn truth_status_snapshot(
    timestamp_ns: u64,
    pose: &OdomPrior,
    runtime_id: &str,
    source_epoch: u64,
    sequence: u64,
) -> String {
    let stamp_s = (timestamp_ns as f64) / 1_000_000_000.0;
    let velocity = if pose.has_velocity != 0 {
        NavigationFixtureObservationState::body_velocity(pose)
    } else {
        [0.0, 0.0, 0.0]
    };
    let (wx, wy, wz) = if pose.has_angular_velocity != 0 {
        (pose.wx, pose.wy, pose.wz)
    } else {
        (0.0, 0.0, 0.0)
    };
    format!(
        "{{\"schema_version\":\"lingtu.slam.status_snapshot.v1\",\
\"backend\":\"mujoco_truth\",\"source\":\"mujoco_truth\",\
\"runtime_instance_id\":\"{runtime_id}\",\
\"source_epoch\":{source_epoch},\"observation_sequence\":{sequence},\
\"stamp_s\":{stamp_s},\"state\":\"TRACKING\",\
\"mode\":\"localization\",\"alive\":true,\"has_odom\":true,\
\"localization_quality\":1,\"saved_map_relocalization_supported\":false,\
\"registered_cloud_frame_id\":\"body\",\"map_cloud_frame_id\":\"map\",\
\"map_odom_tf\":{{\"valid\":true,\"frame_id\":\"map\",\"child_frame_id\":\"odom\",\
\"stamp_s\":{stamp_s},\"tx\":0,\"ty\":0,\"tz\":0,\"qx\":0,\"qy\":0,\"qz\":0,\"qw\":1}},\
\"map_odometry\":{{\"frame_id\":\"map\",\"child_frame_id\":\"body\",\"pose\":{{\
\"x\":{x},\"y\":{y},\"z\":{z},\"qx\":{qx},\"qy\":{qy},\"qz\":{qz},\"qw\":{qw}\
}},\"twist\":{{\"vx\":{vx},\"vy\":{vy},\"vz\":{vz},\"wx\":{wx},\"wy\":{wy},\"wz\":{wz}}}}}}}",
        x = pose.x,
        y = pose.y,
        z = pose.z,
        qx = pose.qx,
        qy = pose.qy,
        qz = pose.qz,
        qw = pose.qw,
        vx = velocity[0],
        vy = velocity[1],
        vz = velocity[2],
    )
}
