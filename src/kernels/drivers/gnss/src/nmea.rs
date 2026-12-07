//! NMEA-0183 GGA/RMC parsing and fix sample types for WTRTK-980 GNSS receivers.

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

#[derive(Debug, Clone, PartialEq, Default)]
pub struct FixSample {
    pub has_fix: bool,
    pub fix_type: i32,
    pub num_sat: i32,
    pub num_sat_used: i32,
    pub latitude_deg: Option<f64>,
    pub longitude_deg: Option<f64>,
    pub altitude_m: Option<f64>,
    pub hdop: Option<f64>,
    pub rtcm_age_s: Option<f64>,
    pub speed_knots: Option<f64>,
    pub course_deg: Option<f64>,
    pub timestamp_utc: Option<String>,
    pub date_utc: Option<String>,
    pub last_sentence: String,
}

pub fn is_rtk_fix(fix_type: i32) -> bool {
    fix_type == FixType::RtkFixed as i32 || fix_type == FixType::RtkFloat as i32
}

fn parse_f64(value: &str) -> Option<f64> {
    if value.is_empty() {
        return None;
    }
    value.parse::<f64>().ok()
}

fn parse_i32_or_zero(value: &str) -> i32 {
    if value.is_empty() {
        return 0;
    }
    value.parse::<i32>().unwrap_or(0)
}

/// Converts an NMEA `ddmm.mmmm` / `dddmm.mmmm` coordinate and hemisphere (`N`/`S`/`E`/`W`)
/// into signed decimal degrees.
pub fn nmea_coord_to_decimal(value: &str, hemisphere: &str) -> Option<f64> {
    let raw = parse_f64(value)?;
    if hemisphere.is_empty() {
        return None;
    }
    let degrees = (raw / 100.0) as i32;
    let minutes = raw - (degrees as f64) * 100.0;
    let mut decimal = (degrees as f64) + minutes / 60.0;
    if hemisphere == "S" || hemisphere == "W" {
        decimal = -decimal;
    }
    Some(decimal)
}

fn split_nmea_fields(sentence: &str) -> Vec<&str> {
    let mut parts: Vec<&str> = sentence.split(',').collect();
    // Match C++ std::getline(ss, item, ',') which drops a single empty field after a trailing comma.
    if sentence.ends_with(',') {
        parts.pop();
    }
    parts
}

fn parse_gga(parts: &[&str], state: &mut FixSample) {
    if parts.len() > 1 && !parts[1].is_empty() {
        state.timestamp_utc = Some(parts[1].to_owned());
    }
    if parts.len() > 6 {
        state.latitude_deg = nmea_coord_to_decimal(parts[2], parts[3]);
        state.longitude_deg = nmea_coord_to_decimal(parts[4], parts[5]);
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
    if parts.len() > 13 {
        state.rtcm_age_s = parse_f64(parts[13]);
    }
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
        state.latitude_deg = nmea_coord_to_decimal(parts[3], parts[4]);
        state.longitude_deg = nmea_coord_to_decimal(parts[5], parts[6]);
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

#[derive(Debug, Clone, Default)]
pub struct NmeaParser {
    state: FixSample,
}

impl NmeaParser {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn state(&self) -> &FixSample {
        &self.state
    }

    pub fn parse_line(&mut self, raw: &str) -> bool {
        if !raw.starts_with('$') {
            return false;
        }
        let sentence = match raw.find('*') {
            Some(idx) => {
                let cksum_bytes = raw[idx + 1..].trim().as_bytes();
                if cksum_bytes.len() < 2
                    || !cksum_bytes[0].is_ascii_hexdigit()
                    || !cksum_bytes[1].is_ascii_hexdigit()
                {
                    return false;
                }
                let Ok(cksum_hex) = std::str::from_utf8(&cksum_bytes[..2]) else {
                    return false;
                };
                let Ok(expected) = u8::from_str_radix(cksum_hex, 16) else {
                    return false;
                };
                let computed = raw.as_bytes()[1..idx]
                    .iter()
                    .fold(0u8, |acc, &b| acc ^ b);
                if computed != expected {
                    return false;
                }
                &raw[..idx]
            }
            None => raw,
        };
        let parts = split_nmea_fields(sentence);
        let Some(talker) = parts.first() else {
            return false;
        };
        let bytes = talker.as_bytes();
        if bytes.len() < 4 {
            return false;
        }
        match &bytes[bytes.len() - 3..] {
            b"GGA" => parse_gga(&parts, &mut self.state),
            b"RMC" => parse_rmc(&parts, &mut self.state),
            _ => return false,
        }

        self.state.has_fix = self.state.fix_type > 0
            && self.state.latitude_deg.is_some()
            && self.state.longitude_deg.is_some();
        self.state.last_sentence = raw.to_owned();
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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

    // Verifies GGA/RMC parsing, RTK fix retention, void clearing, and GSA/GST ignore.
    #[test]
    fn parse_gga_and_rmc() {
        let mut parser = NmeaParser::new();
        assert!(!parser.parse_line(""));
        assert!(!parser.parse_line("not-nmea"));
        assert!(!parser.parse_line("$GPGSA,A,3,04,05,,09,12,,,24,,,,,2.5,1.3,2.1*39"));
        assert!(!parser.parse_line("$GPGST,172814.0,0.006,0.023,0.020,273.6,0.023,0.020,0.031*6A"));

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
        assert!((s.rtcm_age_s.unwrap() - 1.2).abs() < 1e-10);
        assert_eq!(s.timestamp_utc.as_deref(), Some("123519"));
        assert_eq!(s.last_sentence, gga);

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

    // Ensures multibyte UTF-8 talker prefixes do not panic on byte slicing.
    #[test]
    fn non_ascii_talker() {
        let mut parser = NmeaParser::new();
        assert!(!parser.parse_line("$\u{00e9}\u{00e9},1,2,3"));
        assert!(!parser.parse_line("$GG,1,2"));
    }
}
