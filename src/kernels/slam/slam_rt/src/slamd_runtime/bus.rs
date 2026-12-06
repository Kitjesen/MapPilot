//! Zenoh pub/sub session wiring, catch-up subscriber draining, and map-epoch inspection.

use std::fs;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, CdrDecode, TypedPublisher, TypedSubscriber};

use crate::types::MapGeometrySnapshot;

use super::dds_convert::to_dds_pose;
use super::{SENSOR_STREAM_BATCH_SAMPLES, SENSOR_STREAM_MAX_SAMPLES};

// ============================================================================
// Zenoh Bus Endpoints
// ============================================================================

pub(super) fn log_zenoh_err(res: Result<(), String>, what: &str) {
    if let Err(err) = res {
        eprintln!("{what}: {err}");
    }
}

pub(super) fn drain_subscriber<T: CdrDecode, F: FnMut(T)>(
    reader: &TypedSubscriber<T>,
    label: &str,
    max_samples: usize,
    mut handler: F,
) {
    for _ in 0..max_samples.max(1) {
        match reader.take() {
            Ok(Some((value, _))) => handler(value),
            Ok(None) => break,
            Err(err) => {
                eprintln!("zenoh take({label}): {err}");
                break;
            }
        }
    }
}

pub(super) fn drain_latest_subscriber<T: CdrDecode, F: FnMut(T)>(
    reader: &TypedSubscriber<T>,
    label: &str,
    max_samples: usize,
    mut handler: F,
) {
    let mut latest: Option<T> = None;
    for _ in 0..max_samples.max(1) {
        match reader.take() {
            Ok(Some((value, _))) => latest = Some(value),
            Ok(None) => break,
            Err(err) => {
                eprintln!("zenoh take({label}): {err}");
                break;
            }
        }
    }
    if let Some(value) = latest {
        handler(value);
    }
}

pub(super) struct ZenohSlamBus {
    pub(super) _session: BusSession,
    pub(super) lidar_reader: TypedSubscriber<msg::LivoxFrame>,
    pub(super) imu_reader: TypedSubscriber<msg::Imu>,
    pub(super) odom_prior_reader: TypedSubscriber<msg::Odometry>,
    pub(super) map_snapshot_request_reader: TypedSubscriber<msg::SlamMapSnapshotRequest>,
    pub(super) geometry_applied_reader: TypedSubscriber<msg::SlamMapGeometryApplied>,
    pub(super) relocalization_request_reader: TypedSubscriber<msg::RelocalizationRequest>,
    pub(super) geometry_snapshot_writer: TypedPublisher<msg::SlamMapGeometrySnapshot>,
    pub(super) geometry_published_epoch: u64,
    pub(super) geometry_published_revision: u64,
    pub(super) geometry_published_at: Option<Instant>,
    pub(super) tf_writer: TypedPublisher<msg::TFMessage>,
    pub(super) odom_writer: TypedPublisher<msg::Odometry>,
    pub(super) state_writer: TypedPublisher<msg::Odometry>,
    pub(super) registered_writer: TypedPublisher<msg::PointCloud2>,
    pub(super) map_observation_writer: TypedPublisher<msg::MapObservation>,
    pub(super) map_writer: TypedPublisher<msg::PointCloud2>,
    pub(super) global_map_writer: TypedPublisher<msg::PointCloud2>,
    pub(super) saved_map_writer: TypedPublisher<msg::PointCloud2>,
    pub(super) map_snapshot_ack_writer: TypedPublisher<msg::SlamMapSnapshotAck>,
    pub(super) relocalization_response_writer: TypedPublisher<msg::RelocalizationResponse>,
    pub(super) quality_writer: TypedPublisher<msg::Float32>,
    pub(super) health_writer: TypedPublisher<msg::Text>,
}

impl ZenohSlamBus {
    pub(super) fn open(domain_id: i32) -> Result<Self, String> {
        let session = BusSession::open(domain_id, None)
            .map_err(|e| format!("zenoh session open failed: {e}"))?;
        let lidar_reader = session.declare_typed_subscriber::<msg::LivoxFrame>(
            topics::LIDAR_SCAN.wire_key,
            topics::LIDAR_SCAN.qos,
        )?;
        let imu_reader = session.declare_typed_subscriber::<msg::Imu>(
            topics::IMU.wire_key,
            topics::IMU.qos,
        )?;
        let odom_prior_reader = session.declare_typed_subscriber::<msg::Odometry>(
            topics::ODOM_PRIOR.wire_key,
            topics::ODOM_PRIOR.qos,
        )?;
        let map_snapshot_request_reader = session
            .declare_typed_subscriber::<msg::SlamMapSnapshotRequest>(
                topics::SLAM_MAP_SNAPSHOT_REQUEST.wire_key,
                topics::SLAM_MAP_SNAPSHOT_REQUEST.qos,
            )?;
        let geometry_applied_reader = session
            .declare_typed_subscriber::<msg::SlamMapGeometryApplied>(
                topics::MAP_GEOMETRY_APPLIED.wire_key,
                topics::MAP_GEOMETRY_APPLIED.qos,
            )?;
        let relocalization_request_reader = session
            .declare_typed_subscriber::<msg::RelocalizationRequest>(
                topics::SLAM_RELOCALIZATION_REQUEST.wire_key,
                topics::SLAM_RELOCALIZATION_REQUEST.qos,
            )?;

        let geometry_snapshot_writer = session
            .declare_typed_publisher::<msg::SlamMapGeometrySnapshot>(
                topics::MAP_GEOMETRY_SNAPSHOT.wire_key,
                topics::MAP_GEOMETRY_SNAPSHOT.qos,
            )?;
        let tf_writer = session
            .declare_typed_publisher::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos)?;
        let odom_writer = session.declare_typed_publisher::<msg::Odometry>(
            topics::ODOMETRY.wire_key,
            topics::ODOMETRY.qos,
        )?;
        let state_writer = session.declare_typed_publisher::<msg::Odometry>(
            topics::STATE_ESTIMATION_AT_SCAN.wire_key,
            topics::STATE_ESTIMATION_AT_SCAN.qos,
        )?;
        let registered_writer = session.declare_typed_publisher::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )?;
        let map_observation_writer = session.declare_typed_publisher::<msg::MapObservation>(
            topics::MAP_OBSERVATION.wire_key,
            topics::MAP_OBSERVATION.qos,
        )?;
        let map_writer = session.declare_typed_publisher::<msg::PointCloud2>(
            topics::MAP_CLOUD.wire_key,
            topics::MAP_CLOUD.qos,
        )?;
        let global_map_writer = session.declare_typed_publisher::<msg::PointCloud2>(
            topics::CUMULATIVE_MAP_CLOUD.wire_key,
            topics::CUMULATIVE_MAP_CLOUD.qos,
        )?;
        let saved_map_writer = session.declare_typed_publisher::<msg::PointCloud2>(
            topics::SAVED_MAP_CLOUD.wire_key,
            topics::SAVED_MAP_CLOUD.qos,
        )?;
        let map_snapshot_ack_writer = session.declare_typed_publisher::<msg::SlamMapSnapshotAck>(
            topics::SLAM_MAP_SNAPSHOT_ACK.wire_key,
            topics::SLAM_MAP_SNAPSHOT_ACK.qos,
        )?;
        let relocalization_response_writer = session
            .declare_typed_publisher::<msg::RelocalizationResponse>(
                topics::SLAM_RELOCALIZATION_RESPONSE.wire_key,
                topics::SLAM_RELOCALIZATION_RESPONSE.qos,
            )?;
        let quality_writer = session.declare_typed_publisher::<msg::Float32>(
            topics::LOCALIZATION_QUALITY.wire_key,
            topics::LOCALIZATION_QUALITY.qos,
        )?;
        let health_writer = session.declare_typed_publisher::<msg::Text>(
            topics::LOCALIZATION_HEALTH.wire_key,
            topics::LOCALIZATION_HEALTH.qos,
        )?;

        Ok(Self {
            _session: session,
            lidar_reader,
            imu_reader,
            odom_prior_reader,
            map_snapshot_request_reader,
            geometry_applied_reader,
            relocalization_request_reader,
            geometry_snapshot_writer,
            geometry_published_epoch: 0,
            geometry_published_revision: 0,
            geometry_published_at: None,
            tf_writer,
            odom_writer,
            state_writer,
            registered_writer,
            map_observation_writer,
            map_writer,
            global_map_writer,
            saved_map_writer,
            map_snapshot_ack_writer,
            relocalization_response_writer,
            quality_writer,
            health_writer,
        })
    }

    pub(super) fn drain_imu(&self, handler: impl FnMut(msg::Imu)) {
        drain_subscriber(&self.imu_reader, "imu", SENSOR_STREAM_MAX_SAMPLES, handler);
    }

    pub(super) fn drain_lidar(&self, handler: impl FnMut(msg::LivoxFrame)) {
        drain_latest_subscriber(
            &self.lidar_reader,
            "lidar",
            SENSOR_STREAM_MAX_SAMPLES,
            handler,
        );
    }

    pub(super) fn drain_odom_prior(&self, handler: impl FnMut(msg::Odometry)) {
        drain_subscriber(
            &self.odom_prior_reader,
            "odom_prior",
            SENSOR_STREAM_MAX_SAMPLES,
            handler,
        );
    }

    pub(super) fn drain_map_snapshot_requests(&self, handler: impl FnMut(msg::SlamMapSnapshotRequest)) {
        drain_subscriber(
            &self.map_snapshot_request_reader,
            "map_snapshot_request",
            SENSOR_STREAM_BATCH_SAMPLES,
            handler,
        );
    }

    pub(super) fn drain_geometry_applied(&self, handler: impl FnMut(msg::SlamMapGeometryApplied)) {
        drain_subscriber(
            &self.geometry_applied_reader,
            "geometry_applied",
            SENSOR_STREAM_BATCH_SAMPLES,
            handler,
        );
    }

    pub(super) fn drain_relocalization_requests(&self, handler: impl FnMut(msg::RelocalizationRequest)) {
        drain_subscriber(
            &self.relocalization_request_reader,
            "relocalization_request",
            SENSOR_STREAM_BATCH_SAMPLES,
            handler,
        );
    }

    pub(super) fn write_geometry_snapshot(&mut self, snapshot: &MapGeometrySnapshot) {
        let now = Instant::now();
        if self.geometry_published_epoch == snapshot.reset_epoch
            && self.geometry_published_revision == snapshot.graph_revision
            && self
                .geometry_published_at
                .is_some_and(|t| now.saturating_duration_since(t) < Duration::from_secs(1))
        {
            return;
        }
        let message = msg::SlamMapGeometrySnapshot {
            reset_epoch: snapshot.reset_epoch,
            graph_revision: snapshot.graph_revision,
            captured_sequence: snapshot.captured_sequence,
            frame_id: snapshot.frame_id.clone(),
            frozen_dir: snapshot.frozen_dir.clone(),
            keyframe_count: snapshot.keyframe_count,
            captured_stamp_ns: snapshot.captured_stamp_ns,
            map_body: to_dds_pose(&snapshot.map_body),
            sensor_origin_z_m: snapshot.sensor_origin_z_m,
        };
        match self.geometry_snapshot_writer.publish(&message) {
            Ok(()) => {
                self.geometry_published_epoch = snapshot.reset_epoch;
                self.geometry_published_revision = snapshot.graph_revision;
                self.geometry_published_at = Some(now);
            }
            Err(err) => eprintln!("zenoh publish(geometry_snapshot): {err}"),
        }
    }

    pub(super) fn write_tf(&self, msg: &msg::TFMessage) {
        log_zenoh_err(self.tf_writer.publish(msg), "zenoh publish(tf)");
    }

    pub(super) fn write_odom(&self, msg: &msg::Odometry) {
        log_zenoh_err(self.odom_writer.publish(msg), "zenoh publish(odom)");
    }

    pub(super) fn write_state(&self, msg: &msg::Odometry) {
        log_zenoh_err(self.state_writer.publish(msg), "zenoh publish(state)");
    }

    pub(super) fn write_registered(&self, msg: &msg::PointCloud2) {
        log_zenoh_err(
            self.registered_writer.publish(msg),
            "zenoh publish(registered_cloud)",
        );
    }

    pub(super) fn write_map_observation(&self, msg: &msg::MapObservation) {
        log_zenoh_err(
            self.map_observation_writer.publish(msg),
            "zenoh publish(map_observation)",
        );
    }

    pub(super) fn write_map(&self, msg: &msg::PointCloud2) {
        log_zenoh_err(self.map_writer.publish(msg), "zenoh publish(map_cloud)");
    }

    pub(super) fn has_map_subscribers(&self) -> bool {
        self.map_writer.matched_subscribers() > 0
    }

    pub(super) fn write_global_map(&self, msg: &msg::PointCloud2) {
        log_zenoh_err(
            self.global_map_writer.publish(msg),
            "zenoh publish(cumulative_map_cloud)",
        );
    }

    pub(super) fn has_global_map_subscribers(&self) -> bool {
        self.global_map_writer.matched_subscribers() > 0
    }

    pub(super) fn write_saved_map(&self, msg: &msg::PointCloud2) {
        log_zenoh_err(
            self.saved_map_writer.publish(msg),
            "zenoh publish(saved_map_cloud)",
        );
    }

    pub(super) fn has_saved_map_subscribers(&self) -> bool {
        self.saved_map_writer.matched_subscribers() > 0
    }

    pub(super) fn write_map_snapshot_ack(&self, ack: &msg::SlamMapSnapshotAck) {
        log_zenoh_err(
            self.map_snapshot_ack_writer.publish(ack),
            "zenoh publish(map_snapshot_ack)",
        );
    }

    pub(super) fn write_relocalization_response(&self, resp: &msg::RelocalizationResponse) {
        log_zenoh_err(
            self.relocalization_response_writer.publish(resp),
            "zenoh publish(relocalization_response)",
        );
    }

    pub(super) fn write_quality(&self, quality: f32) {
        log_zenoh_err(
            self.quality_writer.publish(&msg::Float32 { data: quality }),
            "zenoh publish(quality)",
        );
    }

    pub(super) fn write_health(&self, health: String) {
        log_zenoh_err(
            self.health_writer.publish(&msg::Text { data: health }),
            "zenoh publish(health)",
        );
    }
}

pub(super) fn read_reference_map_epoch(map_path: &str) -> (String, i64) {
    if map_path.is_empty() {
        return (String::new(), 0);
    }
    let mut dir = PathBuf::from(map_path);
    if !dir.is_dir() {
        if let Some(parent) = dir.parent() {
            dir = parent.to_path_buf();
        }
    }
    let epoch_file = dir.join(".content_epoch");
    let Ok(raw) = fs::read_to_string(&epoch_file) else {
        return (String::new(), 0);
    };
    let Ok(epoch) = raw.trim().parse::<i64>() else {
        return (String::new(), 0);
    };
    if epoch <= 0 {
        return (String::new(), 0);
    }
    let map_id = dir
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("")
        .to_owned();
    (map_id, epoch)
}
