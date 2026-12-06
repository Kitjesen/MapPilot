//! XCDR1 / Zenoh message conversions for LiDAR, IMU, odometry, TF, and map observations.

use lingtu_zenoh_bus::generated::messages as msg;

use crate::frames::resolve_map_frames;
use crate::map_tracking_health::MapTrackingHealthProjection;
use crate::types::{
    BodyTwist, Cloud, ImuSample, LidarFrame, OdomSample, PointXyzit, Pose3d, SlamMode,
    SlamOutputs, SlamState, Transform3d,
};

use super::{fill_header, stamp_seconds};

// ============================================================================
// Message Conversions
// ============================================================================

pub fn to_lidar_frame(raw: &msg::LivoxFrame) -> LidarFrame {
    let stamp_s = if raw.timebase > 0 {
        (raw.timebase as f64) * 1.0e-9
    } else {
        stamp_seconds(&raw.header.stamp)
    };
    let frame_id = if !raw.header.frame_id.is_empty() {
        raw.header.frame_id.clone()
    } else {
        "livox_frame".to_owned()
    };
    let mut points = Vec::with_capacity(raw.points.len());
    for src in &raw.points {
        points.push(PointXyzit {
            x: src.x,
            y: src.y,
            z: src.z,
            intensity: src.reflectivity as f32,
            offset_time_ns: src.offset_time as i64,
            line: src.line,
            tag: src.tag,
        });
    }
    LidarFrame {
        stamp_s,
        frame_id,
        points,
    }
}

pub fn to_imu_sample(raw: &msg::Imu) -> ImuSample {
    ImuSample {
        stamp_s: stamp_seconds(&raw.header.stamp),
        qx: raw.orientation.x,
        qy: raw.orientation.y,
        qz: raw.orientation.z,
        qw: raw.orientation.w,
        gx: raw.angular_velocity.x,
        gy: raw.angular_velocity.y,
        gz: raw.angular_velocity.z,
        ax: raw.linear_acceleration.x,
        ay: raw.linear_acceleration.y,
        az: raw.linear_acceleration.z,
    }
}

pub fn to_odom_sample(raw: &msg::Odometry) -> OdomSample {
    let vx = raw.twist.twist.linear.x;
    let vy = raw.twist.twist.linear.y;
    let vz = raw.twist.twist.linear.z;
    OdomSample {
        stamp_s: stamp_seconds(&raw.header.stamp),
        odom_body: Pose3d {
            x: raw.pose.pose.position.x,
            y: raw.pose.pose.position.y,
            z: raw.pose.pose.position.z,
            qx: raw.pose.pose.orientation.x,
            qy: raw.pose.pose.orientation.y,
            qz: raw.pose.pose.orientation.z,
            qw: raw.pose.pose.orientation.w,
        },
        has_velocity: vx.is_finite() && vy.is_finite() && vz.is_finite(),
        vx,
        vy,
        vz,
    }
}

pub fn to_dds_pose(pose: &Pose3d) -> msg::Pose {
    msg::Pose {
        position: msg::Point {
            x: pose.x,
            y: pose.y,
            z: pose.z,
        },
        orientation: msg::Quaternion {
            x: pose.qx,
            y: pose.qy,
            z: pose.qz,
            w: pose.qw,
        },
    }
}

pub fn pose_from_dds(pose: &msg::Pose) -> Pose3d {
    Pose3d {
        x: pose.position.x,
        y: pose.position.y,
        z: pose.position.z,
        qx: pose.orientation.x,
        qy: pose.orientation.y,
        qz: pose.orientation.z,
        qw: pose.orientation.w,
    }
}

pub fn to_dds_odom(
    pose: &Pose3d,
    stamp_s: f64,
    twist_body: Option<BodyTwist>,
    frame_id: &str,
    child_frame_id: &str,
) -> Option<msg::Odometry> {
    // A pose without a synchronized twist is diagnostic only; never invent stationary velocity.
    let twist = twist_body?;
    Some(msg::Odometry {
        header: fill_header(stamp_s, frame_id),
        child_frame_id: child_frame_id.to_owned(),
        pose: msg::PoseWithCovariance {
            pose: to_dds_pose(pose),
            covariance: [0.0; 36],
        },
        twist: msg::TwistWithCovariance {
            twist: msg::Twist {
                linear: msg::Vector3 {
                    x: twist.vx,
                    y: twist.vy,
                    z: twist.vz,
                },
                angular: msg::Vector3 {
                    x: twist.wx,
                    y: twist.wy,
                    z: twist.wz,
                },
            },
            covariance: [0.0; 36],
        },
    })
}

pub fn to_dds_tf_message(transform: &Transform3d, stamp_s: f64) -> msg::TFMessage {
    msg::TFMessage {
        transforms: vec![msg::TransformStamped {
            header: fill_header(stamp_s, &transform.frame_id),
            child_frame_id: transform.child_frame_id.clone(),
            transform: msg::Transform {
                translation: msg::Vector3 {
                    x: transform.pose.x,
                    y: transform.pose.y,
                    z: transform.pose.z,
                },
                rotation: msg::Quaternion {
                    x: transform.pose.qx,
                    y: transform.pose.qy,
                    z: transform.pose.qz,
                    w: transform.pose.qw,
                },
            },
        }],
    }
}

fn default_point_fields() -> Vec<msg::PointField> {
    vec![
        msg::PointField {
            name: "x".to_owned(),
            offset: 0,
            datatype: 7,
            count: 1,
        },
        msg::PointField {
            name: "y".to_owned(),
            offset: 4,
            datatype: 7,
            count: 1,
        },
        msg::PointField {
            name: "z".to_owned(),
            offset: 8,
            datatype: 7,
            count: 1,
        },
        msg::PointField {
            name: "intensity".to_owned(),
            offset: 12,
            datatype: 7,
            count: 1,
        },
    ]
}

pub fn to_dds_cloud(cloud: &Cloud) -> msg::PointCloud2 {
    const POINT_STEP: u32 = 16;
    let width = cloud.points.len() as u32;
    let row_step = POINT_STEP.saturating_mul(width);
    let mut data = Vec::with_capacity(row_step as usize);
    for p in &cloud.points {
        data.extend_from_slice(&p.x.to_le_bytes());
        data.extend_from_slice(&p.y.to_le_bytes());
        data.extend_from_slice(&p.z.to_le_bytes());
        data.extend_from_slice(&p.intensity.to_le_bytes());
    }
    msg::PointCloud2 {
        header: fill_header(cloud.stamp_s, &cloud.frame_id),
        height: 1,
        width,
        fields: default_point_fields(),
        is_bigendian: false,
        point_step: POINT_STEP,
        row_step,
        data,
        is_dense: false,
    }
}

pub(super) fn projected_localization_quality(out: &SlamOutputs, health: &MapTrackingHealthProjection) -> f64 {
    if health.degraded || health.state == SlamState::Localizing {
        0.0
    } else {
        out.localization_quality
    }
}

pub fn to_dds_map_observation(
    out: &SlamOutputs,
    body_sensor: &Pose3d,
    mode: SlamMode,
    health: &MapTrackingHealthProjection,
    prepacked_scan: Option<msg::PointCloud2>,
) -> Option<msg::MapObservation> {
    if out.elevator.active || out.source_epoch == 0 || out.observation_sequence == 0 {
        return None;
    }
    let scan_cloud = out.registered_cloud_body.as_ref()?;
    let map_odom_tf = out.map_odom_tf.as_ref()?;
    out.state_estimation_at_scan?;

    let frames = resolve_map_frames(out, body_sensor);
    let map_body = frames.scan_body?;
    let map_sensor = frames.scan_lidar?;

    let map_frame = if map_odom_tf.frame_id.is_empty() {
        "map"
    } else {
        map_odom_tf.frame_id.as_str()
    };
    let sensor_frame = if scan_cloud.frame_id.is_empty() {
        "body"
    } else {
        scan_cloud.frame_id.as_str()
    };
    let pose_state = if mode == SlamMode::Mapping && health.state == SlamState::Tracking {
        "MAPPING"
    } else {
        health.state.as_str()
    };
    let mut scan = prepacked_scan.unwrap_or_else(|| to_dds_cloud(scan_cloud));
    scan.header.frame_id = sensor_frame.to_owned();

    Some(msg::MapObservation {
        header: fill_header(scan_cloud.stamp_s, map_frame),
        observation_sequence: out.observation_sequence,
        reset_epoch: out.source_epoch,
        reference_map_id: String::new(),
        reference_map_content_epoch: 0,
        sensor_frame: sensor_frame.to_owned(),
        map_sensor: msg::Transform {
            translation: msg::Vector3 {
                x: map_body.x,
                y: map_body.y,
                z: map_body.z,
            },
            rotation: msg::Quaternion {
                x: map_body.qx,
                y: map_body.qy,
                z: map_body.qz,
                w: map_body.qw,
            },
        },
        sensor_origin: msg::Vector3 {
            x: map_sensor.x,
            y: map_sensor.y,
            z: map_sensor.z,
        },
        scan,
        pose_confidence: health.confidence as f32,
        localization_quality: projected_localization_quality(out, health) as f32,
        pose_state: pose_state.to_owned(),
        pose_reason: health.reason.clone(),
    })
}
