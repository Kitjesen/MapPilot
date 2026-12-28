//! NMEA-0183 (`GGA`/`RMC`/`GST`/`HDT`) and Unicore UM982 (`#UNIHEADINGA`/`$KSXT`) parser.

use std::f64::consts::PI;

#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FixType {
    NoFix = 0,
    Single = 1,
    Dgps = 2,
    Pps = 3,
    RtkFixed = 4,
    RtkFloat = 5,
    Estimated = 6,
    Manual = 7,
    Simulation = 8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParseEvent {
    None,
    Fix,
    Heading,
    FixAndHeading,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct FixSample {
    pub has_fix: bool,
    pub fix_type: i32,
    pub num_sat: i32,
    pub num_sat_used: i32,
    pub latitude_deg: Option<f64>,
    pub longitude_deg: Option<f64>,
    pub altitude_m: Option<f64>,
    pub geoid_sep_m: Option<f64>,
    pub hdop: Option<f64>,
    pub lat_std_m: Option<f64>,
    pub lon_std_m: Option<f64>,
    pub alt_std_m: Option<f64>,
    pub rtcm_age_s: Option<f64>,
    pub speed_knots: Option<f64>,
    pub course_deg: Option<f64>,
    pub timestamp_utc: Option<String>,
    pub date_utc: Option<String>,
    pub last_sentence: String,
    pub last_gga: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct HeadingSample {
    pub valid: bool,
    pub heading_deg: f64,
    pub pitch_deg: f64,
    pub baseline_m: f64,
    pub heading_std_deg: Option<f64>,
    pub pitch_std_deg: Option<f64>,
    pub heading_fix_type: i32,
    pub num_sat: i32,
    pub num_sat_used: i32,
    pub sol_stat: String,
    pub pos_type: String,
    pub last_sentence: String,
}

pub fn is_rtk_fix(fix_type: i32) -> bool {
    fix_type == FixType::RtkFixed as i32 || fix_type == FixType::RtkFloat as i32
}

/// Convert True-North clockwise heading (`heading_deg`, 0=N, 90=E) and baseline mounting
/// offset (`baseline_yaw_offset_deg`) into right-handed ENU yaw (`0=E (+X), +pi/2=N (+Y)`).
pub fn heading_deg_to_enu_yaw_rad(heading_deg: f64, baseline_yaw_offset_deg: f64) -> f64 {
    let adjusted_deg = heading_deg + baseline_yaw_offset_deg;
    let raw = (0.5 * PI) - adjusted_deg.to_radians();
    wrap_pi(raw)
}

pub fn wrap_pi(mut angle: f64) -> f64 {
    angle = (angle + PI).rem_euclid(2.0 * PI) - PI;
    if angle <= -PI {
        angle + 2.0 * PI
    } else {
        angle
    }
}

/// Reflected CRC-32 (`0xEDB88320`) used by NovAtel / Unicore UM982 ASCII logs (`#UNIHEADINGA`).
pub fn unicore_crc32(data: &[u8]) -> u32 {
    let mut crc = 0u32;
    for &byte in data {
        let mut temp = (crc ^ u32::from(byte)) & 0xFF;
        for _ in 0..8 {
            if (temp & 1) != 0 {
                temp = (temp >> 1) ^ 0xEDB8_8320;
            } else {
                temp >>= 1;
            }
        }
        crc = (crc >> 8) ^ temp;
    }
    crc
}

fn parse_f64(value: &str) -> Option<f64> {
    let trimmed = value.trim();
    if trimmed.is_empty() {
        return None;
    }
    trimmed.parse::<f64>().ok().filter(|v| v.is_finite())
}

fn parse_i32_or_zero(value: &str) -> i32 {
    let trimmed = value.trim();
    if trimmed.is_empty() {
        return 0;
    }
    trimmed.parse::<i32>().unwrap_or(0)
}

/// Converts an NMEA `ddmm.mmmm` / `dddmm.mmmm` coordinate and hemisphere (`N`/`S`/`E`/`W`)
/// into signed decimal degrees, rejecting invalid hemispheres, negative values,
/// minutes >= 60, and out-of-range coordinates.
pub fn nmea_coord_to_decimal(value: &str, hemisphere: &str) -> Option<f64> {
    let raw = parse_f64(value)?;
    if raw < 0.0 || raw >= 18_100.0 {
        return None;
    }
    let (neg, max_deg) = match hemisphere.trim() {
        "N" | "n" => (false, 90.0),
        "S" | "s" => (true, 90.0),
        "E" | "e" => (false, 180.0),
        "W" | "w" => (true, 180.0),
        _ => return None,
    };
    let degrees = (raw / 100.0).floor();
    let minutes = raw - degrees * 100.0;
    if !(0.0..60.0).contains(&minutes) {
        return None;
    }
    let decimal = degrees + minutes / 60.0;
    if decimal > max_deg {
        return None;
    }
    Some(if neg { -decimal } else { decimal })
}

fn parse_nmea_lat(value: &str, hemisphere: &str) -> Option<f64> {
    matches!(hemisphere.trim(), "N" | "n" | "S" | "s")
        .then(|| nmea_coord_to_decimal(value, hemisphere))
        .flatten()
}

fn parse_nmea_lon(value: &str, hemisphere: &str) -> Option<f64> {
    matches!(hemisphere.trim(), "E" | "e" | "W" | "w")
        .then(|| nmea_coord_to_decimal(value, hemisphere))
        .flatten()
}

fn split_nmea_fields(sentence: &str) -> Vec<&str> {
    let mut parts: Vec<&str> = sentence.split(',').collect();
    if sentence.ends_with(',') {
        parts.pop();
    }
    parts
}

fn map_unicore_pos_type(pos_type: &str) -> i32 {
    match pos_type.trim().to_ascii_uppercase().as_str() {
        "NARROW_INT" | "NARROWFIX" | "WIDE_INT" | "L1_INT" | "INS_RTKFIXED" => {
            FixType::RtkFixed as i32
        }
        "NARROW_FLOAT" | "NARROWFLOAT" | "L1_FLOAT" | "IONOFREE_FLOAT" | "INS_RTKFLOAT" => {
            FixType::RtkFloat as i32
        }
        "PSRDIFF" | "WAAS" | "SBAS" => FixType::Dgps as i32,
        "SINGLE" | "PSR" => FixType::Single as i32,
        _ => FixType::NoFix as i32,
    }
}

fn map_ksxt_quality(code: i32) -> i32 {
    match code {
        3 => FixType::RtkFixed as i32,
        2 => FixType::RtkFloat as i32,
        1 => FixType::Single as i32,
        _ => FixType::NoFix as i32,
    }
}

fn parse_gga(parts: &[&str], raw: &str, state: &mut FixSample) {
    if parts.len() > 1 && !parts[1].is_empty() {
        state.timestamp_utc = Some(parts[1].to_owned());
    }
    if parts.len() > 6 {
        state.latitude_deg = parse_nmea_lat(parts[2], parts[3]);
        state.longitude_deg = parse_nmea_lon(parts[4], parts[5]);
        state.fix_type = parse_i32_or_zero(parts[6]);
    }
    if parts.len() > 7 {
        state.num_sat = parse_i32_or_zero(parts[7]);
        state.num_sat_used = state.num_sat;
    }
    if parts.len() > 8 {
        state.hdop = parse_f64(parts[8]);
    }
    if parts.len() > 9 {
        state.altitude_m = parse_f64(parts[9]);
    }
    if parts.len() > 11 {
        state.geoid_sep_m = parse_f64(parts[11]);
    }
    if parts.len() > 13 {
        state.rtcm_age_s = parse_f64(parts[13]);
    }
    state.last_gga = Some(raw.to_owned());
}

fn parse_rmc(parts: &[&str], state: &mut FixSample) {
    if parts.len() > 1 && !parts[1].is_empty() {
        state.timestamp_utc = Some(parts[1].to_owned());
    }
    if parts.len() > 2 {
        if parts[2] != "A" {
            state.fix_type = 0;
        } else if state.fix_type == 0 {
            state.fix_type = 1;
        }
    }
    if parts.len() > 6 {
        state.latitude_deg = parse_nmea_lat(parts[3], parts[4]);
        state.longitude_deg = parse_nmea_lon(parts[5], parts[6]);
    }
    if parts.len() > 7 {
        state.speed_knots = parse_f64(parts[7]);
    }
    if parts.len() > 8 {
        state.course_deg = parse_f64(parts[8]);
    }
    if parts.len() > 9 && !parts[9].is_empty() {
        state.date_utc = Some(parts[9].to_owned());
    }
}

fn parse_gst(parts: &[&str], state: &mut FixSample) -> bool {
    if parts.len() < 9 {
        return false;
    }
    let lat_std = parse_f64(parts[6]);
    let lon_std = parse_f64(parts[7]);
    let alt_std = parse_f64(parts[8]);
    if lat_std.is_none() && lon_std.is_none() && alt_std.is_none() {
        return false;
    }
    state.lat_std_m = lat_std.filter(|v| *v >= 0.0);
    state.lon_std_m = lon_std.filter(|v| *v >= 0.0);
    state.alt_std_m = alt_std.filter(|v| *v >= 0.0);
    true
}

fn parse_hdt(parts: &[&str], raw: &str, fix: &FixSample, heading: &mut HeadingSample) -> bool {
    if parts.len() < 3 || !parts[2].eq_ignore_ascii_case("T") {
        return false;
    }
    let Some(hdg) = parse_f64(parts[1]) else {
        heading.valid = false;
        heading.heading_fix_type = FixType::NoFix as i32;
        heading.last_sentence = raw.to_owned();
        return true;
    };
    heading.valid = true;
    heading.heading_deg = hdg.rem_euclid(360.0);
    heading.heading_fix_type = if fix.fix_type > 0 {
        fix.fix_type
    } else {
        FixType::Single as i32
    };
    heading.sol_stat = "HDT".to_owned();
    heading.pos_type = "HDT".to_owned();
    heading.last_sentence = raw.to_owned();
    true
}

fn parse_ksxt(parts: &[&str], raw: &str, state: &mut FixSample, heading: &mut HeadingSample) -> bool {
    // Unicore $KSXT: time, lon, lat, alt, heading, pitch, track, vel, roll, pos_qual, hdg_qual, ...
    if parts.len() < 12 {
        return false;
    }
    if !parts[1].is_empty() {
        state.timestamp_utc = Some(parts[1].to_owned());
    }
    state.longitude_deg = parse_f64(parts[2]).filter(|v| v.abs() <= 180.0);
    state.latitude_deg = parse_f64(parts[3]).filter(|v| v.abs() <= 90.0);
    state.altitude_m = parse_f64(parts[4]);
    let pos_qual = map_ksxt_quality(parse_i32_or_zero(parts[10]));
    state.fix_type = pos_qual;
    if parts.len() > 13 {
        let master_sats = parse_i32_or_zero(parts[13]);
        if master_sats > 0 {
            state.num_sat = master_sats;
            state.num_sat_used = master_sats;
        }
    }
    state.has_fix =
        state.fix_type > 0 && state.latitude_deg.is_some() && state.longitude_deg.is_some();
    state.last_sentence = raw.to_owned();

    let hdg_qual = map_ksxt_quality(parse_i32_or_zero(parts[11]));
    let hdg_opt = parse_f64(parts[5]);
    let pitch_opt = parse_f64(parts[6]);
    heading.heading_fix_type = hdg_qual;
    heading.valid = hdg_qual > 0 && hdg_opt.is_some();
    if let Some(hdg) = hdg_opt {
        heading.heading_deg = hdg.rem_euclid(360.0);
    }
    if let Some(pitch) = pitch_opt {
        heading.pitch_deg = pitch;
    }
    if parts.len() > 12 {
        heading.num_sat_used = parse_i32_or_zero(parts[12]);
        heading.num_sat = heading.num_sat_used;
    }
    heading.sol_stat = if heading.valid {
        "SOL_COMPUTED".to_owned()
    } else {
        "INVALID".to_owned()
    };
    heading.pos_type = match hdg_qual {
        4 => "NARROW_INT".to_owned(),
        5 => "NARROW_FLOAT".to_owned(),
        1 => "SINGLE".to_owned(),
        _ => "NONE".to_owned(),
    };
    heading.last_sentence = raw.to_owned();
    true
}

fn parse_uniheadinga(raw: &str, heading: &mut HeadingSample) -> bool {
    let trimmed = raw.trim();
    if !trimmed.starts_with("#UNIHEADINGA,") && !trimmed.starts_with("#HEADINGA,") {
        return false;
    }
    let body_with_header = match trimmed.rfind('*') {
        Some(star) => {
            let crc_hex = trimmed[star + 1..].trim();
            if crc_hex.len() != 8 || !crc_hex.bytes().all(|b| b.is_ascii_hexdigit()) {
                return false;
            }
            let Ok(expected) = u32::from_str_radix(crc_hex, 16) else {
                return false;
            };
            let computed = unicore_crc32(&trimmed.as_bytes()[1..star]);
            if computed != expected {
                return false;
            }
            &trimmed[..star]
        }
        None => trimmed,
    };

    let Some(semi) = body_with_header.find(';') else {
        return false;
    };
    let parts = split_nmea_fields(&body_with_header[semi + 1..]);
    if parts.len() < 8 {
        return false;
    }

    let sol_stat = parts[0].trim().to_ascii_uppercase();
    let pos_type = parts[1].trim().to_ascii_uppercase();
    let length = parse_f64(parts[2]).unwrap_or(0.0);
    let hdg_opt = parse_f64(parts[3]);
    let pitch = parse_f64(parts[4]).unwrap_or(0.0);

    // Locate quoted station_id to handle 0, 1, or 2 reserved slots across UM982 firmware revisions.
    let stn_idx = parts
        .iter()
        .enumerate()
        .skip(5)
        .find(|(_, f)| f.trim().starts_with('"'))
        .map(|(idx, _)| idx);

    let (hdg_std, pitch_std) = match stn_idx {
        Some(idx) if idx >= 7 => (parse_f64(parts[idx - 2]), parse_f64(parts[idx - 1])),
        _ => (parse_f64(parts[6]), parse_f64(parts[7])),
    };

    let fix_type = map_unicore_pos_type(&pos_type);
    let sol_ok = matches!(sol_stat.as_str(), "SOL_COMPUTED" | "FINE" | "NARROW");
    heading.sol_stat = sol_stat;
    heading.pos_type = pos_type;
    heading.baseline_m = length.max(0.0);
    heading.pitch_deg = pitch;
    heading.heading_std_deg = hdg_std.filter(|v| *v > 0.0);
    heading.pitch_std_deg = pitch_std.filter(|v| *v > 0.0);
    heading.heading_fix_type = if sol_ok {
        fix_type
    } else {
        FixType::NoFix as i32
    };
    heading.valid = sol_ok && fix_type > 0 && hdg_opt.is_some();
    if let Some(hdg) = hdg_opt {
        heading.heading_deg = hdg.rem_euclid(360.0);
    }
    if let Some(idx) = stn_idx {
        if parts.len() > idx + 2 {
            heading.num_sat = parse_i32_or_zero(parts[idx + 1]);
            heading.num_sat_used = parse_i32_or_zero(parts[idx + 2]);
        }
    }
    heading.last_sentence = raw.to_owned();
    true
}

#[derive(Debug, Clone, Default)]
pub struct NmeaParser {
    state: FixSample,
    heading: HeadingSample,
}

impl NmeaParser {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn state(&self) -> &FixSample {
        &self.state
    }

    pub fn heading(&self) -> &HeadingSample {
        &self.heading
    }

    pub fn parse_line(&mut self, raw: &str) -> bool {
        self.parse_line_event(raw) != ParseEvent::None
    }

    pub fn parse_line_event(&mut self, raw: &str) -> ParseEvent {
        if raw.starts_with('#') {
            return if parse_uniheadinga(raw, &mut self.heading) {
                ParseEvent::Heading
            } else {
                ParseEvent::None
            };
        }
        if !raw.starts_with('$') {
            return ParseEvent::None;
        }
        let sentence = match raw.find('*') {
            Some(idx) => {
                let cksum_bytes = raw[idx + 1..].trim().as_bytes();
                if cksum_bytes.len() < 2
                    || !cksum_bytes[0].is_ascii_hexdigit()
                    || !cksum_bytes[1].is_ascii_hexdigit()
                {
                    return ParseEvent::None;
                }
                let Ok(cksum_hex) = std::str::from_utf8(&cksum_bytes[..2]) else {
                    return ParseEvent::None;
                };
                let Ok(expected) = u8::from_str_radix(cksum_hex, 16) else {
                    return ParseEvent::None;
                };
                let computed = raw.as_bytes()[1..idx]
                    .iter()
                    .fold(0u8, |acc, &b| acc ^ b);
                if computed != expected {
                    return ParseEvent::None;
                }
                &raw[..idx]
            }
            None => raw,
        };
        let parts = split_nmea_fields(sentence);
        let Some(talker) = parts.first() else {
            return ParseEvent::None;
        };
        let bytes = talker.as_bytes();
        if bytes.len() < 4 {
            return ParseEvent::None;
        }
        if talker.eq_ignore_ascii_case("$KSXT") {
            return if parse_ksxt(&parts, raw, &mut self.state, &mut self.heading) {
                ParseEvent::FixAndHeading
            } else {
                ParseEvent::None
            };
        }
        match &bytes[bytes.len() - 3..] {
            b"GGA" => {
                parse_gga(&parts, raw, &mut self.state);
                self.state.has_fix = self.state.fix_type > 0
                    && self.state.latitude_deg.is_some()
                    && self.state.longitude_deg.is_some();
                self.state.last_sentence = raw.to_owned();
                ParseEvent::Fix
            }
            b"RMC" => {
                parse_rmc(&parts, &mut self.state);
                self.state.has_fix = self.state.fix_type > 0
                    && self.state.latitude_deg.is_some()
                    && self.state.longitude_deg.is_some();
                self.state.last_sentence = raw.to_owned();
                ParseEvent::Fix
            }
            b"GST" => {
                if parse_gst(&parts, &mut self.state) {
                    ParseEvent::None // GST enriches covariance for the next/current GGA without emitting a duplicate fix.
                } else {
                    ParseEvent::None
                }
            }
            b"HDT" => {
                if parse_hdt(&parts, raw, &self.state, &mut self.heading) {
                    ParseEvent::Heading
                } else {
                    ParseEvent::None
                }
            }
            _ => ParseEvent::None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn append_nmea_checksum(body: &str) -> String {
        let sum = body.as_bytes()[1..].iter().fold(0u8, |acc, &b| acc ^ b);
        format!("{body}*{sum:02X}")
    }

    fn append_unicore_crc(body: &str) -> String {
        let crc = unicore_crc32(&body.as_bytes()[1..]);
        format!("{body}*{crc:08x}")
    }

    // Covers N/S/E/W decimal conversion and malformed coordinate inputs.
    #[test]
    fn coord_conversion() {
        let lat_n = nmea_coord_to_decimal("4807.038", "N").unwrap();
        assert!((lat_n - 48.1173).abs() < 1e-10);
        let lon_e = nmea_coord_to_decimal("01131.000", "E").unwrap();
        assert!((lon_e - 11.516666666666667).abs() < 1e-10);
        let lat_s = nmea_coord_to_decimal("3351.408", "S").unwrap();
        assert!((lat_s + 33.8568).abs() < 1e-10);
        let lon_w = nmea_coord_to_decimal("12225.164", "W").unwrap();
        assert!((lon_w + 122.4194).abs() < 1e-10);
        assert!(nmea_coord_to_decimal("", "N").is_none());
        assert!(nmea_coord_to_decimal("4807.038", "").is_none());
        assert!(nmea_coord_to_decimal("4807.038abc", "N").is_none());
    }

    // Verifies GGA/RMC/GST parsing, RTK fix retention, void clearing, and GSA ignore.
    #[test]
    fn parse_gga_and_rmc() {
        let mut parser = NmeaParser::new();
        assert!(!parser.parse_line(""));
        assert!(!parser.parse_line("not-nmea"));
        assert!(!parser.parse_line("$GPGSA,A,3,04,05,,09,12,,,24,,,,,2.5,1.3,2.1*39"));

        // GST updates real error stds without triggering a duplicate fix emit.
        assert!(!parser.parse_line(
            "$GPGST,172814.0,0.006,0.023,0.020,273.6,0.023,0.020,0.031*6A"
        ));
        assert!((parser.state().lat_std_m.unwrap() - 0.023).abs() < 1e-9);
        assert!((parser.state().lon_std_m.unwrap() - 0.020).abs() < 1e-9);
        assert!((parser.state().alt_std_m.unwrap() - 0.031).abs() < 1e-9);

        // Corrupt checksum must be rejected.
        assert!(!parser.parse_line(
            "$GNGGA,123519,4807.038,N,01131.000,E,4,12,0.7,545.4,M,46.9,M,1.2,0000*47"
        ));

        let gga = "$GNGGA,123519,4807.038,N,01131.000,E,4,12,0.7,545.4,M,46.9,M,1.2,0000*74";
        assert!(parser.parse_line(gga));
        let s = parser.state();
        assert!(s.has_fix);
        assert_eq!(s.fix_type, 4);
        assert!(is_rtk_fix(s.fix_type));
        assert_eq!(s.num_sat, 12);
        assert_eq!(s.num_sat_used, 12);
        assert!((s.latitude_deg.unwrap() - 48.1173).abs() < 1e-10);
        assert!((s.longitude_deg.unwrap() - 11.516666666666667).abs() < 1e-10);
        assert!((s.hdop.unwrap() - 0.7).abs() < 1e-10);
        assert!((s.altitude_m.unwrap() - 545.4).abs() < 1e-10);
        assert!((s.geoid_sep_m.unwrap() - 46.9).abs() < 1e-10);
        assert!((s.rtcm_age_s.unwrap() - 1.2).abs() < 1e-10);
        assert_eq!(s.timestamp_utc.as_deref(), Some("123519"));
        assert_eq!(s.last_sentence, gga);
        assert_eq!(s.last_gga.as_deref(), Some(gga));

        // Active RMC keeps existing RTK fix_type (> 0).
        let rmc_active = "$GNRMC,123520,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*7E";
        assert!(parser.parse_line(rmc_active));
        assert!(parser.state().has_fix);
        assert_eq!(parser.state().fix_type, 4);
        assert!((parser.state().speed_knots.unwrap() - 22.4).abs() < 1e-10);
        assert!((parser.state().course_deg.unwrap() - 84.4).abs() < 1e-10);
        assert_eq!(parser.state().date_utc.as_deref(), Some("230394"));

        // Void RMC clears fix_type and has_fix.
        assert!(parser.parse_line("$GNRMC,123521,V,4807.038,N,01131.000,E,0,0,081126,,,"));
        assert!(!parser.state().has_fix);
        assert_eq!(parser.state().fix_type, 0);

        // Active RMC after no-fix sets fix_type to Single (1).
        assert!(parser.parse_line(rmc_active));
        assert!(parser.state().has_fix);
        assert_eq!(parser.state().fix_type, 1);
        assert!(!is_rtk_fix(parser.state().fix_type));
    }

    // Verifies UM982 #UNIHEADINGA (CRC32 + baseline length + heading/std), $KSXT, and $GPHDT.
    #[test]
    fn parse_um982_heading_protocols() {
        let mut parser = NmeaParser::new();

        // Real-format UM982 #UNIHEADINGA with standard reserved field + CRC-32.
        let body = "#UNIHEADINGA,97,GPS,FINE,2190,365174000,0,0,18,12;SOL_COMPUTED,NARROW_INT,0.4520,90.0000,1.2500,0.0000,0.2800,0.5200,\"0000\",28,22,22,19,0,01,0,33";
        let valid_line = append_unicore_crc(body);
        assert_eq!(parser.parse_line_event(&valid_line), ParseEvent::Heading);
        let h = parser.heading();
        assert!(h.valid);
        assert_eq!(h.heading_fix_type, FixType::RtkFixed as i32);
        assert!((h.baseline_m - 0.452).abs() < 1e-6);
        assert!((h.heading_deg - 90.0).abs() < 1e-6);
        assert!((h.pitch_deg - 1.25).abs() < 1e-6);
        assert!((h.heading_std_deg.unwrap() - 0.28).abs() < 1e-6);
        assert!((h.pitch_std_deg.unwrap() - 0.52).abs() < 1e-6);
        assert_eq!(h.num_sat, 28);
        assert_eq!(h.num_sat_used, 22);

        // Corrupt CRC-32 must be rejected without clobbering heading state.
        let corrupt = format!("{body}*deadbeef");
        assert_eq!(parser.parse_line_event(&corrupt), ParseEvent::None);
        assert!(parser.heading().valid);

        // Insufficient obs clears validity.
        let ins_body = "#UNIHEADINGA,97,GPS,FINE,2190,365174000,0,0,18,12;INSUFFICIENT_OBS,NONE,0.000,0,0.0000,0.0000,0.0000,0.0000,\"\",0,0,0,0,0,00,0,0";
        let ins_line = append_unicore_crc(ins_body);
        assert_eq!(parser.parse_line_event(&ins_line), ParseEvent::Heading);
        assert!(!parser.heading().valid);
        assert_eq!(parser.heading().heading_fix_type, FixType::NoFix as i32);

        // Unicore $KSXT unified fix + heading sentence.
        let ksxt = append_nmea_checksum(
            "$KSXT,20261228023000.00,121.50821000,31.30412000,12.5000,45.00,0.50,44.20,1.200,0.00,3,3,18,24,0.1,0.2,0.0,0.5,0.5,0.0,0,0",
        );
        assert_eq!(parser.parse_line_event(&ksxt), ParseEvent::FixAndHeading);
        assert!(parser.state().has_fix);
        assert_eq!(parser.state().fix_type, FixType::RtkFixed as i32);
        assert!((parser.state().latitude_deg.unwrap() - 31.30412).abs() < 1e-7);
        assert!((parser.state().longitude_deg.unwrap() - 121.50821).abs() < 1e-7);
        assert!(parser.heading().valid);
        assert_eq!(parser.heading().heading_fix_type, FixType::RtkFixed as i32);
        assert!((parser.heading().heading_deg - 45.0).abs() < 1e-6);

        // Standard $GPHDT true heading.
        let hdt = append_nmea_checksum("$GPHDT,180.0,T");
        assert_eq!(parser.parse_line_event(&hdt), ParseEvent::Heading);
        assert!(parser.heading().valid);
        assert!((parser.heading().heading_deg - 180.0).abs() < 1e-6);
    }

    // Verifies True-North CW heading -> ENU CCW yaw across mounting baseline offsets.
    #[test]
    fn heading_to_enu_yaw_signs() {
        // Longitudinal baseline ANT1(rear)->ANT2(front): offset = 0 deg.
        assert!((heading_deg_to_enu_yaw_rad(0.0, 0.0) - 0.5 * PI).abs() < 1e-9); // North -> +Y
        assert!(heading_deg_to_enu_yaw_rad(90.0, 0.0).abs() < 1e-9); // East -> +X
        assert!((heading_deg_to_enu_yaw_rad(180.0, 0.0) + 0.5 * PI).abs() < 1e-9); // South -> -Y
        assert!((heading_deg_to_enu_yaw_rad(270.0, 0.0).abs() - PI).abs() < 1e-9); // West -> -X

        // Reversed baseline ANT1(front)->ANT2(rear): offset = 180 deg.
        assert!((heading_deg_to_enu_yaw_rad(180.0, 180.0) - 0.5 * PI).abs() < 1e-9);
        // Lateral baseline ANT1(left)->ANT2(right): offset = -90 deg.
        assert!((heading_deg_to_enu_yaw_rad(90.0, -90.0) - 0.5 * PI).abs() < 1e-9);
    }

    // Ensures multibyte UTF-8 talker prefixes do not panic on byte slicing.
    #[test]
    fn non_ascii_talker() {
        let mut parser = NmeaParser::new();
        assert!(!parser.parse_line("$\u{00e9}\u{00e9},1,2,3"));
        assert!(!parser.parse_line("$GG,1,2"));
    }

    // Rejects invalid hemispheres, minutes >= 60, negative/overflow coords, and OOB KSXT lat/lon.
    #[test]
    fn rejects_corrupt_coords() {
        assert!(nmea_coord_to_decimal("4807.038", "X").is_none());
        assert!(nmea_coord_to_decimal("-4807.038", "N").is_none());
        assert!(nmea_coord_to_decimal("4860.000", "N").is_none());
        assert!(nmea_coord_to_decimal("9100.000", "N").is_none());
        assert!(nmea_coord_to_decimal("18100.000", "E").is_none());
        assert!(nmea_coord_to_decimal("1e15", "N").is_none());

        let mut parser = NmeaParser::new();
        // Swapped E hemisphere in latitude field must not set has_fix.
        let bad_gga = append_nmea_checksum(
            "$GNGGA,123519,12000.000,E,01131.000,E,4,12,0.7,545.4,M,46.9,M,1.2,0000",
        );
        assert!(parser.parse_line(&bad_gga));
        assert!(!parser.state().has_fix);
        assert!(parser.state().latitude_deg.is_none());

        // Out-of-range KSXT lat/lon must not produce a valid fix.
        let bad_ksxt = append_nmea_checksum(
            "$KSXT,20261228023000.00,999.0,120.0,12.5,45.0,0.5,44.2,1.2,0.0,3,3,18,24,0.1,0.2,0.0,0.5,0.5,0.0,0,0",
        );
        assert_eq!(parser.parse_line_event(&bad_ksxt), ParseEvent::FixAndHeading);
        assert!(!parser.state().has_fix);
        assert!(parser.state().latitude_deg.is_none());
        assert!(parser.state().longitude_deg.is_none());
    }
}
