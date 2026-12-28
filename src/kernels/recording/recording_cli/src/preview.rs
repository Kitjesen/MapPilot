//! Shared offline readers for recorded DDS history: JSON formatting, numeric
//! field previews and the time-ordered MCAP view used by series and scene.

use std::collections::BTreeMap;
use std::ops::Range;
use std::path::Path;

use lingtu_recording_core_rs::mcap::{read_mcap_file, McapChannel, ParsedMcap};
use lingtu_recording_core_rs::mcap_session::MCAP_PROFILE;
use lingtu_zenoh_bus::generated::messages as msg;
use lingtu_zenoh_bus::{CdrDecode, CdrReader, CdrResult};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct QueryError {
    pub code: &'static str,
    pub message: String,
}

impl QueryError {
    pub fn new(code: &'static str, message: impl Into<String>) -> Self {
        Self { code, message: message.into() }
    }

    pub fn json(&self) -> String {
        format!(
            "{{\"version\":1,\"ok\":false,\"error\":{{\"code\":{},\"message\":{}}}}}",
            json_quote(self.code),
            json_quote(&self.message)
        )
    }
}

/// Quote like the native player: whole UTF-8 prefix of at most 1024 bytes,
/// control bytes as `\u00XX`.
pub fn json_quote(value: &str) -> String {
    let mut length = value.len().min(1024);
    while !value.is_char_boundary(length) {
        length -= 1;
    }
    let mut out = String::with_capacity(length + 2);
    out.push('"');
    for c in value[..length].chars() {
        match c {
            '"' | '\\' => {
                out.push('\\');
                out.push(c);
            }
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// C++ `std::setprecision(12)` (`%.12g`) formatting; non-finite becomes null.
pub fn json_number(value: f64) -> String {
    if !value.is_finite() {
        return "null".into();
    }
    if value == 0.0 {
        return if value.is_sign_negative() { "-0" } else { "0" }.into();
    }
    let scientific = format!("{value:.11e}");
    let (mantissa, exponent) = scientific.split_once('e').unwrap_or((&scientific, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    if (-4..12).contains(&exponent) {
        trim_fraction(&format!("{:.*}", (11 - exponent) as usize, value)).to_owned()
    } else {
        let sign = if exponent < 0 { '-' } else { '+' };
        format!("{}e{sign}{:02}", trim_fraction(mantissa), exponent.abs())
    }
}

fn trim_fraction(text: &str) -> &str {
    if text.contains('.') {
        text.trim_end_matches('0').trim_end_matches('.')
    } else {
        text
    }
}

/// Values pass through the 12-digit JSON preview in the native contract.
pub fn preview_value(value: f64) -> f64 {
    json_number(value).parse().unwrap_or(value)
}

#[derive(Clone, Debug, Default)]
pub struct NumericPreview {
    pub frame_id: String,
    pub values: Vec<(String, Option<f64>)>,
}

impl NumericPreview {
    fn num(&mut self, path: impl Into<String>, value: f64) {
        self.values.push((path.into(), value.is_finite().then_some(value)));
    }

    fn header(&mut self, header: &msg::Header) {
        self.frame_id = header.frame_id.clone();
        self.num("stamp_sec", f64::from(header.stamp.sec));
        self.num("stamp_nanosec", f64::from(header.stamp.nanosec));
    }

    fn xyz(&mut self, prefix: &str, x: f64, y: f64, z: f64) {
        self.num(format!("{prefix}.x"), x);
        self.num(format!("{prefix}.y"), y);
        self.num(format!("{prefix}.z"), z);
    }

    fn quaternion(&mut self, prefix: &str, q: &msg::Quaternion) {
        self.xyz(prefix, q.x, q.y, q.z);
        self.num(format!("{prefix}.w"), q.w);
    }

    fn pose(&mut self, prefix: &str, pose: &msg::Pose) {
        let p = &pose.position;
        self.xyz(&format!("{prefix}.position"), p.x, p.y, p.z);
        self.quaternion(&format!("{prefix}.orientation"), &pose.orientation);
    }

    fn twist(&mut self, twist: &msg::Twist) {
        let (l, a) = (&twist.linear, &twist.angular);
        self.xyz("twist.linear", l.x, l.y, l.z);
        self.xyz("twist.angular", a.x, a.y, a.z);
    }

    fn sequence(&mut self, name: &str, values: &[f64]) {
        for (index, value) in values.iter().take(32).enumerate() {
            self.num(format!("{name}[{index}]"), *value);
        }
    }
}

/// Numeric fields of one recorded payload, in the native preview order.
/// Types without a numeric chart contract yield no values.
pub fn numeric_preview(idl_type: &str, data: &[u8]) -> CdrResult<NumericPreview> {
    let mut out = NumericPreview::default();
    if data.len() <= 4 {
        return Err(lingtu_zenoh_bus::CdrError("CDR payload is empty".into()));
    }
    match idl_type {
        "lingtu.dds.Imu" => {
            let s = msg::Imu::decode_cdr(data)?;
            out.header(&s.header);
            out.quaternion("orientation", &s.orientation);
            let (w, a) = (&s.angular_velocity, &s.linear_acceleration);
            out.xyz("angular_velocity_rad_s", w.x, w.y, w.z);
            out.xyz("linear_acceleration_m_s2", a.x, a.y, a.z);
        }
        "lingtu.dds.Odometry" => {
            let s = msg::Odometry::decode_cdr(data)?;
            out.header(&s.header);
            out.pose("pose", &s.pose.pose);
            out.twist(&s.twist.twist);
        }
        "lingtu.dds.JointState" => {
            let s = msg::JointState::decode_cdr(data)?;
            out.header(&s.header);
            out.num("joint_count", s.names.len() as f64);
            out.sequence("position_rad", &s.position);
            out.sequence("velocity_rad_s", &s.velocity);
            out.sequence("estimated_torque_nm", &s.effort);
        }
        "lingtu.dds.FinalVelocityCommand" => {
            let s = msg::FinalVelocityCommand::decode_cdr(data)?;
            out.num("output_seq", s.output_seq as f64);
            out.num("source_wall_ns", s.source_wall_ns as f64);
            out.twist(&s.twist);
        }
        "lingtu.dds.DriverControlState" => {
            out.header(&msg::DriverControlState::decode_cdr(data)?.header);
        }
        "lingtu.dds.NavigationState" => {
            let s = msg::NavigationState::decode_cdr(data)?;
            out.header(&s.header);
            out.num("control_mode", f64::from(s.control_mode));
            out.num("lifecycle_state", f64::from(s.lifecycle_state));
            out.num("planning_state", f64::from(s.planning_state));
            out.num("execution_state", f64::from(s.execution_state));
            out.num("recovery_state", f64::from(s.recovery_state));
            out.num("progress", f64::from(s.progress));
        }
        "lingtu.dds.Float32" => out.num("data", f64::from(msg::Float32::decode_cdr(data)?.data)),
        "lingtu.dds.Text" => {
            msg::Text::decode_cdr(data)?;
        }
        "lingtu.dds.Path" => {
            let s = msg::Path::decode_cdr(data)?;
            out.header(&s.header);
            out.num("pose_count", s.poses.len() as f64);
            if let (Some(first), Some(last)) = (s.poses.first(), s.poses.last()) {
                out.pose("start", &first.pose);
                out.pose("end", &last.pose);
            }
        }
        "lingtu.dds.GnssFix" => {
            let s = msg::GnssFix::decode_cdr(data)?;
            out.header(&s.header);
            out.num("latitude", s.latitude);
            out.num("longitude", s.longitude);
            out.num("altitude_m", s.altitude);
            out.num("fix_type", f64::from(s.fix_type));
            out.num("satellites", f64::from(s.num_sat));
            out.num("satellites_used", f64::from(s.num_sat_used));
            out.num("hdop", s.hdop);
            out.num("rtcm_age_s", s.rtcm_age_s);
        }
        "lingtu.dds.GnssHeading" => {
            let s = msg::GnssHeading::decode_cdr(data)?;
            out.header(&s.header);
            out.num("yaw_enu_rad", s.yaw_enu_rad);
            out.num("yaw_std_rad", s.yaw_std_rad);
            out.num("heading_deg", s.heading_deg);
            out.num("pitch_rad", s.pitch_rad);
            out.num("baseline_m", s.baseline_m);
            out.num("heading_fix_type", f64::from(s.heading_fix_type));
            out.num("satellites", f64::from(s.num_sat));
            out.num("satellites_used", f64::from(s.num_sat_used));
            out.num("rtcm_age_s", s.rtcm_age_s);
            out.num("valid", f64::from(u8::from(s.valid)));
        }
        "lingtu.dds.GnssStatus" => {
            let s = msg::GnssStatus::decode_cdr(data)?;
            out.header(&s.header);
            out.num("fix_type", f64::from(s.fix_type));
            out.num("link_ok", f64::from(u8::from(s.link_ok)));
            out.num("rtk", f64::from(u8::from(s.rtk)));
            out.num("satellites", f64::from(s.num_sat));
            out.num("satellites_used", f64::from(s.num_sat_used));
            out.num("hdop", s.hdop);
            out.num("rtcm_age_s", s.rtcm_age_s);
        }
        "lingtu.dds.CameraInfo" => {
            let s = msg::CameraInfo::decode_cdr(data)?;
            out.header(&s.header);
            out.num("width", f64::from(s.width));
            out.num("height", f64::from(s.height));
            out.num("depth_scale", s.depth_scale);
            out.num("fx", s.k[0]);
            out.num("fy", s.k[4]);
            out.num("cx", s.k[2]);
            out.num("cy", s.k[5]);
        }
        // Large payloads: read only the leading metadata, never the arrays.
        "lingtu.dds.PointCloud2" | "lingtu.dds.Image" | "lingtu.dds.LivoxFrame"
        | "lingtu.dds.MapObservation" => {
            let mut r = CdrReader::new(data)?;
            out.header(&msg::Header::decode_cdr_from(&mut r)?);
            match idl_type {
                "lingtu.dds.LivoxFrame" => {
                    out.num("timebase", r.read_u64()? as f64);
                    out.num("point_count", f64::from(r.read_u32()?));
                }
                "lingtu.dds.MapObservation" => {
                    out.num("observation_sequence", r.read_u64()? as f64);
                    out.num("reset_epoch", r.read_u64()? as f64);
                }
                _ => {
                    let height = r.read_u32()?;
                    let width = r.read_u32()?;
                    out.num("height", f64::from(height));
                    out.num("width", f64::from(width));
                    if idl_type == "lingtu.dds.PointCloud2" {
                        out.num("point_count", (u64::from(height) * u64::from(width)) as f64);
                    }
                }
            }
        }
        _ => {
            CdrReader::new(data)?;
        }
    }
    Ok(out)
}

pub fn numeric_field_unit(path: &str) -> &'static str {
    if path.starts_with("linear_acceleration_m_s2") {
        "m/s²"
    } else if path.starts_with("angular_velocity_rad_s")
        || path.starts_with("velocity_rad_s[")
        || path.starts_with("twist.angular.")
    {
        "rad/s"
    } else if path.starts_with("position_rad[")
        || path == "yaw_enu_rad"
        || path == "yaw_std_rad"
        || path == "pitch_rad"
    {
        "rad"
    } else if path.starts_with("estimated_torque_nm[") {
        "N·m"
    } else if path.starts_with("twist.linear.") {
        "m/s"
    } else if path.starts_with("pose.position.")
        || path.starts_with("start.position.")
        || path.starts_with("end.position.")
        || path == "altitude_m"
        || path == "baseline_m"
    {
        "m"
    } else if path == "latitude" || path == "longitude" || path == "heading_deg" {
        "deg"
    } else if path == "stamp_sec" || path == "rtcm_age_s" {
        "s"
    } else if path == "stamp_nanosec" || path == "source_wall_ns" {
        "ns"
    } else {
        ""
    }
}

/// A lingtu.dds.v1 MCAP with messages in stable log-time order.
pub struct Recording {
    pub parsed: ParsedMcap,
    pub start_ns: u64,
    pub duration_s: f64,
    pub counts: BTreeMap<u16, u64>,
}

impl Recording {
    pub fn open(path: &Path) -> Option<Self> {
        let mut parsed = read_mcap_file(path).ok()?;
        if parsed.header.profile != MCAP_PROFILE {
            return None;
        }
        parsed.messages.sort_by_key(|m| m.log_time);
        let start_ns = parsed.messages.first().map_or(0, |m| m.log_time);
        let end_ns = parsed.messages.last().map_or(0, |m| m.log_time);
        let mut counts = BTreeMap::new();
        for message in &parsed.messages {
            *counts.entry(message.channel_id).or_insert(0) += 1;
        }
        Some(Self {
            parsed,
            start_ns,
            duration_s: (end_ns - start_ns) as f64 / 1e9,
            counts,
        })
    }

    pub fn channel_matches(&self, channel: &McapChannel, idl_type: &str) -> bool {
        channel.message_encoding == "cdr"
            && channel.metadata.get("lingtu.idl_type").map(String::as_str) == Some(idl_type)
            && self
                .parsed
                .schemas
                .get(&channel.schema_id)
                .is_some_and(|s| s.encoding == "omgidl" && s.name == idl_type)
    }

    pub fn offset_ns(&self, seconds: f64) -> u64 {
        self.start_ns + (seconds * 1e9).round() as u64
    }

    /// Message indices with log time in `[start_s, end_s]` from the origin.
    pub fn window(&self, start_s: f64, end_s: f64) -> Range<usize> {
        let (begin, end) = (self.offset_ns(start_s), self.offset_ns(end_s) + 1);
        let messages = &self.parsed.messages;
        messages.partition_point(|m| m.log_time < begin)..messages.partition_point(|m| m.log_time < end)
    }

    pub fn seconds(&self, log_time: u64) -> f64 {
        (log_time - self.start_ns) as f64 / 1e9
    }
}

/// Upper median of positive intervals times five, as the native reader does.
pub fn gap_threshold(mut periods: Vec<f64>) -> f64 {
    if periods.is_empty() {
        return 0.0;
    }
    let middle = periods.len() / 2;
    periods.select_nth_unstable_by(middle, f64::total_cmp);
    periods[middle] * 5.0
}
