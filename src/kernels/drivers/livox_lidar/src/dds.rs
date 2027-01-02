#![forbid(unsafe_code)]

//! Pure-Rust Zenoh LiDAR / IMU / Navigation-Fixture publisher matching
//! the retired C++ `src/drivers/real/lidar/native/dds_module.cpp`.

use std::env;
use std::sync::Arc;
use std::time::Instant;

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, CdrWriter, QosProfile, TypedPublisher};

use crate::wire::{ImuSample, LidarPoint, NavigationFixtureObservationState, OdomPrior};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DdsOutput {
    All,
    Lidar,
    Imu,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NavigationFixtureMapIdentity {
    pub map_id: String,
    pub content_epoch: i64,
    pub frame_id: String,
}

pub struct LidarDdsModule {
    lidar_frame: String,
    imu_frame: String,
    navigation_fixture: bool,
    navigation_fixture_map_identity: Option<NavigationFixtureMapIdentity>,
    output: DdsOutput,
    publish_raw_packets: bool,
    diagnostics_enabled: bool,
    map_frame: String,
    odom_frame: String,
    body_frame: String,
    observation_state: NavigationFixtureObservationState,
    _session: Arc<BusSession>,
    lidar_writer: Option<TypedPublisher<msg::LivoxFrame>>,
    raw_packet_writer: Option<TypedPublisher<msg::LivoxFrame>>,
    imu_writer: Option<TypedPublisher<msg::Imu>>,
    odom_prior_writer: Option<TypedPublisher<msg::Odometry>>,
    slam_odom_writer: Option<TypedPublisher<msg::Odometry>>,
    tf_writer: Option<TypedPublisher<msg::TFMessage>>,
    registered_cloud_writer: Option<TypedPublisher<msg::PointCloud2>>,
    localization_health_writer: Option<TypedPublisher<msg::Text>>,
    map_observation_writer: Option<TypedPublisher<msg::MapObservation>>,
}

impl LidarDdsModule {
    pub fn new(
        domain_id: i32,
        lidar_frame: String,
        imu_frame: String,
        navigation_fixture: bool,
        output: DdsOutput,
        publish_raw_packets: bool,
        navigation_fixture_map_identity: Option<NavigationFixtureMapIdentity>,
    ) -> Result<Self, String> {
        let session = Arc::new(BusSession::open(domain_id, None)?);
        Self::with_session(
            session,
            lidar_frame,
            imu_frame,
            navigation_fixture,
            output,
            publish_raw_packets,
            navigation_fixture_map_identity,
        )
    }

    pub fn with_session(
        session: Arc<BusSession>,
        lidar_frame: String,
        imu_frame: String,
        navigation_fixture: bool,
        output: DdsOutput,
        publish_raw_packets: bool,
        navigation_fixture_map_identity: Option<NavigationFixtureMapIdentity>,
    ) -> Result<Self, String> {
        if navigation_fixture && output == DdsOutput::Imu {
            return Err("navigation fixture requires lidar DDS output".to_owned());
        }
        let diagnostics_enabled = env::var("LINGTU_LIVOX_DDS_WRITE_DIAGNOSTICS")
            .map(|v| v == "1")
            .unwrap_or(false);
        let map_frame = navigation_fixture_map_identity
            .as_ref()
            .map(|id| id.frame_id.clone())
            .unwrap_or_else(|| "map".to_owned());

        let mut lidar_writer = None;
        let mut raw_packet_writer = None;
        let mut odom_prior_writer = None;
        let mut imu_writer = None;
        let mut slam_odom_writer = None;
        let mut tf_writer = None;
        let mut registered_cloud_writer = None;
        let mut localization_health_writer = None;
        let mut map_observation_writer = None;

        if output != DdsOutput::Imu {
            lidar_writer = Some(session.declare_typed_publisher::<msg::LivoxFrame>(
                topics::LIDAR_SCAN.wire_key,
                topics::LIDAR_SCAN.qos,
            )?);
            if publish_raw_packets {
                raw_packet_writer = Some(session.declare_typed_publisher::<msg::LivoxFrame>(
                    topics::RAW_LIDAR_PACKET.wire_key,
                    topics::RAW_LIDAR_PACKET.qos,
                )?);
            }
            odom_prior_writer = Some(session.declare_typed_publisher::<msg::Odometry>(
                topics::ODOM_PRIOR.wire_key,
                QosProfile::SensorStream,
            )?);
            if diagnostics_enabled {
                log_writer_qos("raw_frame", session.shm_enabled());
                if publish_raw_packets {
                    log_writer_qos("raw_packet", session.shm_enabled());
                }
            }
        }
        if output != DdsOutput::Lidar {
            imu_writer = Some(session.declare_typed_publisher::<msg::Imu>(
                topics::IMU.wire_key,
                QosProfile::SensorStream,
            )?);
        }
        if navigation_fixture {
            slam_odom_writer = Some(session.declare_typed_publisher::<msg::Odometry>(
                topics::ODOMETRY.wire_key,
                topics::ODOMETRY.qos,
            )?);
            tf_writer = Some(session.declare_typed_publisher::<msg::TFMessage>(
                topics::TF.wire_key,
                topics::TF.qos,
            )?);
            registered_cloud_writer = Some(session.declare_typed_publisher::<msg::PointCloud2>(
                topics::REGISTERED_CLOUD.wire_key,
                topics::REGISTERED_CLOUD.qos,
            )?);
            localization_health_writer = Some(session.declare_typed_publisher::<msg::Text>(
                topics::LOCALIZATION_HEALTH.wire_key,
                topics::LOCALIZATION_HEALTH.qos,
            )?);
            map_observation_writer = Some(session.declare_typed_publisher::<msg::MapObservation>(
                topics::MAP_OBSERVATION.wire_key,
                topics::MAP_OBSERVATION.qos,
            )?);
        }

        Ok(Self {
            lidar_frame,
            imu_frame,
            navigation_fixture,
            navigation_fixture_map_identity,
            output,
            publish_raw_packets,
            diagnostics_enabled,
            map_frame,
            odom_frame: "odom".to_owned(),
            body_frame: "body".to_owned(),
            observation_state: NavigationFixtureObservationState::new(),
            _session: session,
            lidar_writer,
            raw_packet_writer,
            imu_writer,
            odom_prior_writer,
            slam_odom_writer,
            tf_writer,
            registered_cloud_writer,
            localization_health_writer,
            map_observation_writer,
        })
    }

    pub fn publish_cloud(
        &self,
        lidar_id: u8,
        timestamp_ns: u64,
        points: &[LidarPoint],
    ) -> Result<(), String> {
        self.require_lidar()?;
        let writer = self
            .lidar_writer
            .as_ref()
            .ok_or_else(|| "lidar writer unavailable".to_owned())?;
        self.publish_cloud_to(writer, "raw_frame", lidar_id, timestamp_ns, points)
    }

    pub fn publish_raw_packet(
        &self,
        lidar_id: u8,
        timestamp_ns: u64,
        points: &[LidarPoint],
    ) -> Result<(), String> {
        self.require_lidar()?;
        if !self.publish_raw_packets {
            return Ok(());
        }
        let writer = self
            .raw_packet_writer
            .as_ref()
            .ok_or_else(|| "raw packet writer unavailable".to_owned())?;
        self.publish_cloud_to(writer, "raw_packet", lidar_id, timestamp_ns, points)
    }

    pub fn publish_imu(&self, timestamp_ns: u64, imu: &ImuSample) -> Result<(), String> {
        if self.output == DdsOutput::Lidar {
            return Err("IMU publishing is disabled".to_owned());
        }
        let writer = self
            .imu_writer
            .as_ref()
            .ok_or_else(|| "IMU writer unavailable".to_owned())?;
        let mut m = msg::Imu {
            header: make_header(timestamp_ns, &self.imu_frame),
            ..msg::Imu::default()
        };
        m.orientation.w = 1.0;
        m.angular_velocity.x = imu.gyro_x as f64;
        m.angular_velocity.y = imu.gyro_y as f64;
        m.angular_velocity.z = imu.gyro_z as f64;
        m.linear_acceleration.x = imu.acc_x as f64;
        m.linear_acceleration.y = imu.acc_y as f64;
        m.linear_acceleration.z = imu.acc_z as f64;
        writer
            .publish(&m)
            .map_err(|e| format!("zenoh_publish(imu): {e}"))
    }

    pub fn publish_odom_prior(
        &mut self,
        timestamp_ns: u64,
        prior: &OdomPrior,
    ) -> Result<(), String> {
        self.require_lidar()?;
        if self.navigation_fixture && !self.observation_state.record_pose(timestamp_ns, *prior)? {
            return Ok(());
        }
        let mut odom = self.build_odometry(timestamp_ns, prior);
        self.odom_prior_writer
            .as_ref()
            .ok_or_else(|| "odom_prior writer unavailable".to_owned())?
            .publish(&odom)
            .map_err(|e| format!("zenoh_publish(odom_prior): {e}"))?;

        if !self.navigation_fixture {
            return Ok(());
        }

        if prior.has_velocity != 0 {
            let body_vel = NavigationFixtureObservationState::body_velocity(prior);
            odom.twist.twist.linear.x = body_vel[0];
            odom.twist.twist.linear.y = body_vel[1];
            odom.twist.twist.linear.z = body_vel[2];
        }
        self.slam_odom_writer
            .as_ref()
            .ok_or_else(|| "slam_odom writer unavailable".to_owned())?
            .publish(&odom)
            .map_err(|e| format!("zenoh_publish(slam_odom): {e}"))?;

        let mut tf_entry = msg::TransformStamped {
            header: make_header(timestamp_ns, &self.map_frame),
            child_frame_id: self.odom_frame.clone(),
            transform: msg::Transform::default(),
        };
        tf_entry.transform.rotation.w = 1.0;
        let tf = msg::TFMessage {
            transforms: vec![tf_entry],
        };
        self.tf_writer
            .as_ref()
            .ok_or_else(|| "tf writer unavailable".to_owned())?
            .publish(&tf)
            .map_err(|e| format!("zenoh_publish(tf): {e}"))?;

        let health = msg::Text {
            data: format!(
                "{{\"state\":\"TRACKING\",\"ts\":{},\"source\":\"mujoco_navigation_fixture\"}}",
                (timestamp_ns as f64) / 1_000_000_000.0
            ),
        };
        self.localization_health_writer
            .as_ref()
            .ok_or_else(|| "localization_health writer unavailable".to_owned())?
            .publish(&health)
            .map_err(|e| format!("zenoh_publish(localization_health): {e}"))?;
        Ok(())
    }

    pub fn publish_registered_cloud(
        &mut self,
        timestamp_ns: u64,
        points: &[LidarPoint],
        sensor_origin_world: Option<[f64; 3]>,
    ) -> Result<(), String> {
        self.require_lidar()?;
        if !self.navigation_fixture {
            return Err("registered cloud publishing requires navigation fixture mode".to_owned());
        }
        let observation = self.observation_state.match_scan(timestamp_ns)?;
        const POINT_STEP: u32 = 16;
        let width = points.len() as u32;
        let row_step = POINT_STEP * width;
        let mut data = vec![0u8; row_step as usize];
        for (pt, dst) in points.iter().zip(data.chunks_exact_mut(16)) {
            let w0 = (pt.x.to_bits() as u64) | ((pt.y.to_bits() as u64) << 32);
            let w1 = (pt.z.to_bits() as u64) | ((pt.intensity.to_bits() as u64) << 32);
            dst[0..8].copy_from_slice(&w0.to_le_bytes());
            dst[8..16].copy_from_slice(&w1.to_le_bytes());
        }
        let cloud = msg::PointCloud2 {
            header: make_header(timestamp_ns, &self.body_frame),
            height: 1,
            width,
            fields: vec![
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
            ],
            is_bigendian: false,
            point_step: POINT_STEP,
            row_step,
            data,
            is_dense: false,
        };
        self.registered_cloud_writer
            .as_ref()
            .ok_or_else(|| "registered_cloud writer unavailable".to_owned())?
            .publish(&cloud)
            .map_err(|e| format!("zenoh_publish(registered_cloud): {e}"))?;

        let origin = sensor_origin_world
            .unwrap_or([observation.pose.x, observation.pose.y, observation.pose.z]);
        let (reference_map_id, reference_map_content_epoch) =
            match &self.navigation_fixture_map_identity {
                Some(id) => (id.map_id.clone(), id.content_epoch),
                None => (String::new(), 0),
            };
        let map_obs = msg::MapObservation {
            header: make_header(timestamp_ns, &self.map_frame),
            observation_sequence: observation.sequence,
            reset_epoch: observation.reset_epoch,
            reference_map_id,
            reference_map_content_epoch,
            sensor_frame: self.body_frame.clone(),
            map_sensor: msg::Transform {
                translation: msg::Vector3 {
                    x: observation.pose.x,
                    y: observation.pose.y,
                    z: observation.pose.z,
                },
                rotation: msg::Quaternion {
                    x: observation.pose.qx,
                    y: observation.pose.qy,
                    z: observation.pose.qz,
                    w: observation.pose.qw,
                },
            },
            sensor_origin: msg::Vector3 {
                x: origin[0],
                y: origin[1],
                z: origin[2],
            },
            scan: cloud,
            pose_confidence: 1.0,
            localization_quality: 1.0,
            pose_state: "TRACKING".to_owned(),
            pose_reason: "mujoco_navigation_fixture".to_owned(),
        };
        self.map_observation_writer
            .as_ref()
            .ok_or_else(|| "map_observation writer unavailable".to_owned())?
            .publish(&map_obs)
            .map_err(|e| format!("zenoh_publish(map_observation): {e}"))
    }

    fn require_lidar(&self) -> Result<(), String> {
        if self.output == DdsOutput::Imu {
            return Err("lidar publishing is disabled".to_owned());
        }
        Ok(())
    }

    fn build_odometry(&self, timestamp_ns: u64, prior: &OdomPrior) -> msg::Odometry {
        let mut m = msg::Odometry {
            header: make_header(timestamp_ns, &self.odom_frame),
            child_frame_id: self.body_frame.clone(),
            ..msg::Odometry::default()
        };
        m.pose.pose.position.x = prior.x;
        m.pose.pose.position.y = prior.y;
        m.pose.pose.position.z = prior.z;
        m.pose.pose.orientation.x = prior.qx;
        m.pose.pose.orientation.y = prior.qy;
        m.pose.pose.orientation.z = prior.qz;
        m.pose.pose.orientation.w = prior.qw;
        if prior.has_velocity != 0 {
            m.twist.twist.linear.x = prior.vx;
            m.twist.twist.linear.y = prior.vy;
            m.twist.twist.linear.z = prior.vz;
        }
        if prior.has_angular_velocity != 0 {
            m.twist.twist.angular.x = prior.wx;
            m.twist.twist.angular.y = prior.wy;
            m.twist.twist.angular.z = prior.wz;
        }
        m
    }

    fn publish_cloud_to(
        &self,
        writer: &TypedPublisher<msg::LivoxFrame>,
        stream: &str,
        lidar_id: u8,
        timestamp_ns: u64,
        points: &[LidarPoint],
    ) -> Result<(), String> {
        let encoded_len = livox_frame_cdr_len(&self.lidar_frame, points.len());
        let publish_fn = || {
            writer
                .raw()
                .publish_in_place(encoded_len, timestamp_ns, |slot| {
                    let mut w = CdrWriter::from_slice(&mut slot[..encoded_len]);
                    encode_livox_frame_into(
                        &mut w,
                        timestamp_ns,
                        &self.lidar_frame,
                        lidar_id,
                        points,
                    );
                })
                .map(|_| ())
        };
        if !self.diagnostics_enabled {
            return publish_fn().map_err(|e| format!("zenoh_publish(livox): {e}"));
        }
        let started = Instant::now();
        let res = publish_fn();
        let duration_ms = started.elapsed().as_secs_f64() * 1000.0;
        let matched = writer.matched_subscribers();
        let point_count = points.len();
        let payload_bytes = (point_count as u64) * 24;
        let (rc, err_name) = match &res {
            Ok(()) => (0, "OK".to_owned()),
            Err(e) => (-1, e.clone()),
        };
        eprintln!(
            "{{\"event\":\"livox_dds_write\",\"stream\":\"{stream}\",\
\"rc\":{rc},\"rc_name\":\"{err_name}\",\"duration_ms\":{duration_ms:.6},\
\"point_count\":{point_count},\"payload_bytes\":{payload_bytes},\
\"publication_matched_query_rc\":0,\"publication_matched_query_rc_name\":\"OK\",\
\"publication_matched_current_count\":{matched}}}"
        );
        res.map_err(|e| format!("zenoh_publish(livox): {e}"))
    }
}

/// Exact O(1) XCDR1 encoded byte length for a `LivoxFrame` (including 4-byte CDR header).
#[inline]
pub fn livox_frame_cdr_len(frame_id: &str, point_count: usize) -> usize {
    let after_str = 12 + frame_id.len() + 1;
    let header_payload = ((after_str + 7) & !7) + 20;
    let pts_bytes = if point_count == 0 {
        0
    } else {
        point_count * 20 - 1
    };
    4 + header_payload + pts_bytes
}

pub fn encode_livox_frame_into(
    w: &mut CdrWriter<'_>,
    timestamp_ns: u64,
    frame_id: &str,
    lidar_id: u8,
    points: &[LidarPoint],
) {
    w.write_i32((timestamp_ns / 1_000_000_000) as i32);
    w.write_u32((timestamp_ns % 1_000_000_000) as u32);
    w.write_str(frame_id);
    w.write_u64(timestamp_ns);
    w.write_u32(points.len() as u32);
    w.write_u8_array(&[lidar_id, 0, 0, 0]);
    w.write_u32(points.len() as u32);
    if points.is_empty() {
        return;
    }
    let total = points.len() * 20 - 1;
    w.write_with_len(total, |dst| {
        let last_idx = points.len() - 1;
        for (pt, chunk) in points[..last_idx].iter().zip(dst.chunks_exact_mut(20)) {
            let w0 = (pt.offset_time_ns as u64) | ((pt.x.to_bits() as u64) << 32);
            let w1 = (pt.y.to_bits() as u64) | ((pt.z.to_bits() as u64) << 32);
            let w2 = ((pt.intensity as u8) as u32)
                | ((pt.tag as u32) << 8)
                | ((pt.line as u32) << 16);
            chunk[0..8].copy_from_slice(&w0.to_le_bytes());
            chunk[8..16].copy_from_slice(&w1.to_le_bytes());
            chunk[16..20].copy_from_slice(&w2.to_le_bytes());
        }
        let last = &points[last_idx];
        let tail = &mut dst[last_idx * 20..];
        let w0 = (last.offset_time_ns as u64) | ((last.x.to_bits() as u64) << 32);
        let w1 = (last.y.to_bits() as u64) | ((last.z.to_bits() as u64) << 32);
        tail[0..8].copy_from_slice(&w0.to_le_bytes());
        tail[8..16].copy_from_slice(&w1.to_le_bytes());
        tail[16] = last.intensity as u8;
        tail[17] = last.tag;
        tail[18] = last.line;
    });
}

fn make_header(timestamp_ns: u64, frame_id: &str) -> msg::Header {
    msg::Header {
        stamp: msg::Time {
            sec: (timestamp_ns / 1_000_000_000) as i32,
            nanosec: (timestamp_ns % 1_000_000_000) as u32,
        },
        frame_id: frame_id.to_owned(),
    }
}

fn log_writer_qos(stream: &str, shm_enabled: bool) {
    eprintln!(
        "{{\"event\":\"livox_dds_writer_qos\",\"stream\":\"{stream}\",\
\"profile\":\"RawLidarStream\",\"transport\":\"zenoh\",\
\"shm_enabled\":{shm_enabled},\"get_qos_rc\":0,\"get_qos_rc_name\":\"OK\",\
\"reliability\":\"BEST_EFFORT\",\"durability\":\"VOLATILE\",\
\"history\":\"KEEP_LAST\",\"depth\":1,\"lifespan_ms\":-1,\
\"resource_limits\":{{\"present\":false,\"max_samples\":-1,\
\"max_instances\":-1,\"max_samples_per_instance\":-1}}}}"
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_zenoh_bus::{CdrDecode, CdrEncode};

    #[test]
    fn direct_livox_cdr_matches_generated_codec() {
        let points = vec![
            LidarPoint {
                x: 1.25,
                y: -2.5,
                z: 0.75,
                intensity: 120.0,
                offset_time_ns: 1_000,
                tag: 16,
                line: 3,
                flags: 0,
            },
            LidarPoint {
                x: -0.5,
                y: 4.0,
                z: 1.5,
                intensity: 42.0,
                offset_time_ns: 2_500,
                tag: 0,
                line: 0,
                flags: 0,
            },
        ];
        let ts = 1_700_000_000_123_456_789_u64;
        let lidar_id = 9_u8;
        let expected_struct = msg::LivoxFrame {
            header: make_header(ts, "lidar_link"),
            timebase: ts,
            point_num: points.len() as u32,
            lidar_id,
            rsvd: [0u8; 3],
            points: points
                .iter()
                .map(|pt| msg::LivoxPoint {
                    offset_time: pt.offset_time_ns,
                    x: pt.x,
                    y: pt.y,
                    z: pt.z,
                    reflectivity: pt.intensity as u8,
                    tag: pt.tag,
                    line: pt.line,
                })
                .collect(),
        };
        let expected_bytes = expected_struct.encode_cdr();

        let mut counter = CdrWriter::new_counter();
        encode_livox_frame_into(&mut counter, ts, "lidar_link", lidar_id, &points);
        assert_eq!(counter.len(), expected_bytes.len());

        let mut direct_bytes = vec![0u8; counter.len()];
        let mut w = CdrWriter::from_slice(&mut direct_bytes);
        encode_livox_frame_into(&mut w, ts, "lidar_link", lidar_id, &points);
        assert_eq!(direct_bytes, expected_bytes);
        assert_eq!(msg::LivoxFrame::decode_cdr(&direct_bytes).unwrap(), expected_struct);
    }
}
