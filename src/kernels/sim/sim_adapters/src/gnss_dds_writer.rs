#![forbid(unsafe_code)]

//! Zenoh publisher for canonical `GnssFix` and `GnssStatus` messages (`gnss_dds_writer.cpp`).

use std::sync::Arc;

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher};

use crate::gnss_protocol::GnssRecord;

pub struct GnssDdsWriter {
    _session: Arc<BusSession>,
    fix_writer: TypedPublisher<msg::GnssFix>,
    status_writer: TypedPublisher<msg::GnssStatus>,
}

impl GnssDdsWriter {
    pub fn new(domain_id: i32) -> Result<Self, String> {
        Self::with_session(Arc::new(BusSession::open(domain_id, None)?))
    }

    pub fn with_session(session: Arc<BusSession>) -> Result<Self, String> {
        let fix_writer = session
            .declare_typed_publisher::<msg::GnssFix>(topics::GNSS_FIX.wire_key, topics::GNSS_FIX.qos)?;
        let status_writer = session.declare_typed_publisher::<msg::GnssStatus>(
            topics::GNSS_STATUS.wire_key,
            topics::GNSS_STATUS.qos,
        )?;
        Ok(Self {
            _session: session,
            fix_writer,
            status_writer,
        })
    }

    pub fn write(&self, r: &GnssRecord) -> Result<(), String> {
        let header = msg::Header {
            stamp: msg::Time {
                sec: (r.timestamp_ns / 1_000_000_000) as i32,
                nanosec: (r.timestamp_ns % 1_000_000_000) as u32,
            },
            frame_id: r.frame_id.clone(),
        };
        let fix = msg::GnssFix {
            header: header.clone(),
            latitude: r.latitude,
            longitude: r.longitude,
            altitude: r.altitude,
            fix_type: r.fix_type,
            position_covariance: r.position_covariance,
            num_sat: r.num_sat,
            num_sat_used: r.num_sat_used,
            hdop: r.hdop,
            rtcm_age_s: r.rtcm_age_s,
        };
        let status = msg::GnssStatus {
            header,
            device: "simulation".to_owned(),
            fix_type: r.fix_type,
            link_ok: true,
            rtk: false,
            num_sat: r.num_sat,
            num_sat_used: r.num_sat_used,
            hdop: r.hdop,
            rtcm_age_s: r.rtcm_age_s,
            error: if r.fix_type == 0 {
                "simulation_no_fix".to_owned()
            } else {
                String::new()
            },
        };
        self.fix_writer
            .publish(&fix)
            .map_err(|e| format!("publish(gnss fix): {e}"))?;
        self.status_writer
            .publish(&status)
            .map_err(|e| format!("publish(gnss status): {e}"))?;
        Ok(())
    }
}
