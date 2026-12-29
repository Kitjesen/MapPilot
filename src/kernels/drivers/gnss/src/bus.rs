//! Zenoh bus publisher wrapper for `GnssFix`, `GnssStatus`, and optional `Odometry`.

use lingtu_zenoh_bus::generated::messages::{
    GnssFix, GnssHeading, GnssStatus, Header, Odometry, Time,
};
use lingtu_zenoh_bus::generated::topics;
use lingtu_zenoh_bus::{BusSession, QosProfile, TypedPublisher};

use crate::config::Config;
use crate::nmea::{heading_deg_to_enu_yaw_rad, is_rtk_fix, FixSample, HeadingSample};
use crate::state::{covariance_for, lla_to_enu, now_seconds, Status};

pub fn qos_for_wire_topic(wire_key: &str) -> QosProfile {
    topics::ALL_TOPICS
        .iter()
        .find(|c| c.wire_key == wire_key || c.topic == wire_key)
        .map(|c| c.qos)
        .unwrap_or(QosProfile::Default)
}

pub fn make_header(mut stamp_s: f64, frame_id: &str) -> Header {
    if stamp_s <= 0.0 {
        stamp_s = now_seconds();
    }
    let sec = stamp_s as i32;
    let frac = (stamp_s - (sec as f64)).max(0.0);
    Header {
        stamp: Time {
            sec,
            nanosec: (frac * 1e9) as u32,
        },
        frame_id: frame_id.to_owned(),
    }
}

pub fn to_status_msg(
    fix: &FixSample,
    cfg: &Config,
    device: &str,
    error: &str,
    stamp_s: f64,
) -> GnssStatus {
    GnssStatus {
        header: make_header(stamp_s, &cfg.frame_id),
        device: device.to_owned(),
        fix_type: fix.fix_type,
        link_ok: error != "nmea_timeout" && !error.starts_with("serial"),
        rtk: is_rtk_fix(fix.fix_type),
        num_sat: fix.num_sat.max(0) as u32,
        num_sat_used: fix.num_sat_used.max(0) as u32,
        hdop: fix.hdop.unwrap_or(99.9),
        rtcm_age_s: fix.rtcm_age_s.unwrap_or(99.9),
        error: error.to_owned(),
    }
}

pub fn to_fix_msg(fix: &FixSample, cfg: &Config, stamp_s: f64) -> (GnssFix, [f64; 9]) {
    let covariance = covariance_for(fix);
    let msg = GnssFix {
        header: make_header(stamp_s, &cfg.frame_id),
        latitude: fix.latitude_deg.unwrap_or(0.0),
        longitude: fix.longitude_deg.unwrap_or(0.0),
        altitude: fix.altitude_m.unwrap_or(0.0),
        fix_type: fix.fix_type,
        position_covariance: covariance,
        num_sat: fix.num_sat.max(0) as u32,
        num_sat_used: fix.num_sat_used.max(0) as u32,
        hdop: fix.hdop.unwrap_or(99.9),
        rtcm_age_s: fix.rtcm_age_s.unwrap_or(99.9),
    };
    (msg, covariance)
}

pub fn to_odom_msg(
    fix: &FixSample,
    cfg: &Config,
    covariance: &[f64; 9],
    stamp_s: f64,
) -> Odometry {
    let origin = cfg.origin.expect("origin required when publishing GNSS odom");
    let enu = lla_to_enu(fix, &origin);
    let mut msg = Odometry {
        header: make_header(stamp_s, &cfg.map_frame_id),
        child_frame_id: cfg.frame_id.clone(),
        ..Default::default()
    };
    msg.pose.pose.position.x = enu.east;
    msg.pose.pose.position.y = enu.north;
    msg.pose.pose.position.z = enu.up;
    msg.pose.pose.orientation.w = 1.0;
    msg.pose.covariance[0] = covariance[0];
    msg.pose.covariance[7] = covariance[4];
    msg.pose.covariance[14] = covariance[8];
    msg
}

pub fn to_heading_msg(
    heading: &HeadingSample,
    fix: &FixSample,
    cfg: &Config,
    stamp_s: f64,
) -> GnssHeading {
    let default_std_deg = match heading.heading_fix_type {
        4 => 0.4,
        5 => 3.0,
        _ => 15.0,
    };
    let std_deg = heading
        .heading_std_deg
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(default_std_deg)
        .max(0.05);
    GnssHeading {
        header: make_header(stamp_s, &cfg.frame_id),
        yaw_enu_rad: heading_deg_to_enu_yaw_rad(heading.heading_deg, cfg.baseline_yaw_offset_deg),
        yaw_std_rad: std_deg.to_radians(),
        heading_deg: heading.heading_deg,
        pitch_rad: heading.pitch_deg.to_radians(),
        baseline_m: heading.baseline_m,
        heading_fix_type: heading.heading_fix_type,
        num_sat: heading.num_sat.max(0) as u32,
        num_sat_used: heading.num_sat_used.max(0) as u32,
        rtcm_age_s: fix.rtcm_age_s.unwrap_or(99.9),
        valid: heading.valid,
    }
}

pub struct GnssBus {
    config: Config,
    // Declared before `_session` so publishers undeclare before the session closes.
    fix_writer: TypedPublisher<GnssFix>,
    heading_writer: TypedPublisher<GnssHeading>,
    status_writer: TypedPublisher<GnssStatus>,
    odom_writer: TypedPublisher<Odometry>,
    _session: BusSession,
}

impl GnssBus {
    pub fn open(config: Config) -> Result<Self, String> {
        let session = BusSession::open(config.domain_id, None)?;
        let fix_writer = session.declare_typed_publisher(
            &config.fix_topic,
            qos_for_wire_topic(&config.fix_topic),
        )?;
        let heading_writer = session.declare_typed_publisher(
            &config.heading_topic,
            qos_for_wire_topic(&config.heading_topic),
        )?;
        let status_writer = session.declare_typed_publisher(
            &config.status_topic,
            qos_for_wire_topic(&config.status_topic),
        )?;
        let odom_writer = session.declare_typed_publisher(
            &config.odom_topic,
            qos_for_wire_topic(&config.odom_topic),
        )?;
        Ok(Self {
            config,
            fix_writer,
            heading_writer,
            status_writer,
            odom_writer,
            _session: session,
        })
    }

    pub fn publish_heading(
        &self,
        heading: &HeadingSample,
        fix: &FixSample,
        stamp_s: f64,
        status: &mut Status,
    ) {
        let msg = to_heading_msg(heading, fix, &self.config, stamp_s);
        if let Err(err) = self.heading_writer.publish(&msg) {
            eprintln!("zenoh_publish(gnss_heading): {err}");
        }
        status.headings += 1;
        status.update_heading(
            msg.yaw_enu_rad,
            msg.heading_deg,
            msg.baseline_m,
            msg.heading_fix_type,
            msg.valid,
            stamp_s,
        );
    }

    pub fn publish_status(
        &self,
        fix: &FixSample,
        device: &str,
        error: &str,
        stamp_s: f64,
        status: &mut Status,
    ) {
        let msg = to_status_msg(fix, &self.config, device, error, stamp_s);
        if let Err(err) = self.status_writer.publish(&msg) {
            eprintln!("zenoh_publish(gnss_status): {err}");
        }
        status.statuses += 1;
        status.update(fix, error, stamp_s);
    }

    pub fn publish_fix(&self, fix: &FixSample, stamp_s: f64, status: &mut Status) -> [f64; 9] {
        let (msg, covariance) = to_fix_msg(fix, &self.config, stamp_s);
        if let Err(err) = self.fix_writer.publish(&msg) {
            eprintln!("zenoh_publish(gnss_fix): {err}");
        }
        status.fixes += 1;
        covariance
    }

    pub fn publish_odom(
        &self,
        fix: &FixSample,
        covariance: &[f64; 9],
        stamp_s: f64,
        status: &mut Status,
    ) {
        let msg = to_odom_msg(fix, &self.config, covariance, stamp_s);
        if let Err(err) = self.odom_writer.publish(&msg) {
            eprintln!("zenoh_publish(gnss_odom): {err}");
        }
        status.odometry += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nmea::NmeaParser;
    use crate::state::Origin;
    use lingtu_zenoh_bus::{CdrDecode, CdrEncode};
    use std::time::Duration;

    // Verifies topic QoS resolution and XCDR1 round-trip for GnssFix, GnssStatus, and Odometry.
    #[test]
    fn qos_and_cdr_roundtrip() {
        assert_eq!(qos_for_wire_topic("rt/gnss/fix"), QosProfile::HighFreqState);
        assert_eq!(qos_for_wire_topic("rt/gnss/status"), QosProfile::SystemStatus);
        assert_eq!(qos_for_wire_topic("rt/gnss/odom"), QosProfile::HighFreqState);
        assert_eq!(qos_for_wire_topic("rt/unknown/topic"), QosProfile::Default);

        let mut parser = NmeaParser::new();
        assert!(parser.parse_line(
            "$GNGGA,123519,4807.038,N,01131.000,E,4,12,0.7,545.4,M,46.9,M,0.8,0000*7F"
        ));
        let mut cfg = Config::default();
        cfg.origin = Some(Origin {
            latitude_deg: 48.1173,
            longitude_deg: 11.516666666666667,
            altitude_m: 500.0,
        });

        let (fix_msg, cov) = to_fix_msg(parser.state(), &cfg, 1_794_110_400.125);
        let decoded_fix = GnssFix::decode_cdr(&fix_msg.encode_cdr()).unwrap();
        assert_eq!(decoded_fix, fix_msg);
        assert_eq!(decoded_fix.header.stamp.sec, 1_794_110_400);
        assert_eq!(decoded_fix.header.stamp.nanosec, 125_000_000);
        assert_eq!(decoded_fix.header.frame_id, "gnss_antenna");
        assert_eq!(decoded_fix.fix_type, 4);

        let status_msg = to_status_msg(parser.state(), &cfg, "/dev/wtrtk980", "", 1_794_110_400.125);
        let decoded_status = GnssStatus::decode_cdr(&status_msg.encode_cdr()).unwrap();
        assert_eq!(decoded_status, status_msg);
        assert!(decoded_status.link_ok);
        assert!(decoded_status.rtk);

        let odom_msg = to_odom_msg(parser.state(), &cfg, &cov, 1_794_110_400.125);
        let decoded_odom = Odometry::decode_cdr(&odom_msg.encode_cdr()).unwrap();
        assert_eq!(decoded_odom, odom_msg);
        assert_eq!(decoded_odom.header.frame_id, "map");
        assert_eq!(decoded_odom.child_frame_id, "gnss_antenna");
        assert_eq!(decoded_odom.pose.pose.orientation.w, 1.0);
        assert_eq!(decoded_odom.pose.covariance[0], cov[0]);
        assert_eq!(decoded_odom.pose.covariance[7], cov[4]);
        assert_eq!(decoded_odom.pose.covariance[14], cov[8]);
    }

    // Verifies live Zenoh loopback delivery for GnssFix, GnssStatus, and Odometry.
    #[test]
    fn zenoh_loopback_publish() {
        let domain_id = 197;
        let cfg = Config {
            domain_id,
            publish_odom: true,
            origin: Some(Origin {
                latitude_deg: 48.1173,
                longitude_deg: 11.516666666666667,
                altitude_m: 500.0,
            }),
            ..Default::default()
        };
        let sub_session = BusSession::open(domain_id, None).unwrap();
        let fix_sub = sub_session
            .declare_typed_subscriber::<GnssFix>(&cfg.fix_topic, qos_for_wire_topic(&cfg.fix_topic))
            .unwrap();
        let heading_sub = sub_session
            .declare_typed_subscriber::<GnssHeading>(
                &cfg.heading_topic,
                qos_for_wire_topic(&cfg.heading_topic),
            )
            .unwrap();
        let status_sub = sub_session
            .declare_typed_subscriber::<GnssStatus>(
                &cfg.status_topic,
                qos_for_wire_topic(&cfg.status_topic),
            )
            .unwrap();
        let odom_sub = sub_session
            .declare_typed_subscriber::<Odometry>(
                &cfg.odom_topic,
                qos_for_wire_topic(&cfg.odom_topic),
            )
            .unwrap();

        let bus = GnssBus::open(cfg).unwrap();
        // Wait for Zenoh local peer liveliness discovery before best-effort publishes.
        let deadline = std::time::Instant::now() + Duration::from_secs(3);
        while std::time::Instant::now() < deadline {
            if fix_sub.matched_publishers() > 0
                && heading_sub.matched_publishers() > 0
                && status_sub.matched_publishers() > 0
                && odom_sub.matched_publishers() > 0
            {
                break;
            }
            std::thread::sleep(Duration::from_millis(25));
        }

        let mut parser = NmeaParser::new();
        assert!(parser.parse_line(
            "$GNGGA,123519,4807.038,N,01131.000,E,4,12,0.7,545.4,M,46.9,M,0.5,0000*72"
        ));
        let uh_body = "#UNIHEADINGA,97,GPS,FINE,2190,365174000,0,0,18,12;SOL_COMPUTED,NARROW_INT,0.450,90.0000,0.5000,0.0000,0.2500,0.4000,\"0000\",24,20,20,18,0,01,0,33";
        let uh_crc = crate::nmea::unicore_crc32(&uh_body.as_bytes()[1..]);
        let uh_line = format!("{uh_body}*{uh_crc:08x}");
        assert!(parser.parse_line(&uh_line));
        let mut status = Status::default();
        let stamp_s = 1_794_110_400.25;
        bus.publish_status(parser.state(), "/dev/test", "", stamp_s, &mut status);
        let cov = bus.publish_fix(parser.state(), stamp_s, &mut status);
        bus.publish_heading(parser.heading(), parser.state(), stamp_s, &mut status);
        bus.publish_odom(parser.state(), &cov, stamp_s, &mut status);
        assert_eq!(status.statuses, 1);
        assert_eq!(status.fixes, 1);
        assert_eq!(status.headings, 1);
        assert_eq!(status.odometry, 1);

        let (rx_status, _) = status_sub
            .wait_take(Duration::from_secs(2))
            .unwrap()
            .expect("expected GnssStatus sample");
        assert_eq!(rx_status.device, "/dev/test");
        assert!(rx_status.rtk);

        let (rx_fix, _) = fix_sub
            .wait_take(Duration::from_secs(2))
            .unwrap()
            .expect("expected GnssFix sample");
        assert!((rx_fix.latitude - 48.1173).abs() < 1e-10);
        assert_eq!(rx_fix.fix_type, 4);

        let (rx_hdg, _) = heading_sub
            .wait_take(Duration::from_secs(2))
            .unwrap()
            .expect("expected GnssHeading sample");
        assert!(rx_hdg.valid);
        assert!(rx_hdg.yaw_enu_rad.abs() < 1e-9);

        let (rx_odom, _) = odom_sub
            .wait_take(Duration::from_secs(2))
            .unwrap()
            .expect("expected Odometry sample");
        assert_eq!(rx_odom.header.frame_id, "map");
        assert!((rx_odom.pose.pose.position.z - 45.4).abs() < 1e-6);
    }
}
