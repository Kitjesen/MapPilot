//! GNSS runtime status, ENU/covariance math, and atomic status JSON snapshot writer.

use std::fmt::Write as _;
use std::fs::{self, File};
use std::io::Write as _;
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

use crate::nmea::FixSample;

const WGS84_A: f64 = 6_378_137.0;
const WGS84_F: f64 = 1.0 / 298.257_223_563;
const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Origin {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub altitude_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Location {
    pub lat: f64,
    pub lon: f64,
    pub fix_type: i32,
    pub ts: f64,
    pub accuracy_m: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeadingSnapshot {
    pub yaw_enu_rad: f64,
    pub heading_deg: f64,
    pub baseline_m: f64,
    pub fix_type: i32,
    pub ts: f64,
    pub valid: bool,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Status {
    pub nmea_lines: u64,
    pub fixes: u64,
    pub headings: u64,
    pub statuses: u64,
    pub odometry: u64,
    pub ntrip_bytes: u64,
    pub last_ts: f64,
    pub last_fix_type: i32,
    pub device: String,
    pub last_error: String,
    pub location: Option<Location>,
    pub heading: Option<HeadingSnapshot>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Enu {
    pub east: f64,
    pub north: f64,
    pub up: f64,
}

impl Status {
    pub fn update(&mut self, fix: &FixSample, error: &str, stamp_s: f64) {
        self.last_fix_type = fix.fix_type;
        self.last_ts = stamp_s;
        self.last_error = error.to_owned();
        self.location = None;
        if error == "nmea_timeout" || error.starts_with("serial") {
            self.heading = None;
        }
        if error.is_empty() && fix.has_fix && (1..=8).contains(&fix.fix_type) {
            if let (Some(lat), Some(lon)) = (fix.latitude_deg, fix.longitude_deg) {
                if lat.is_finite() && lat.abs() <= 90.0 && lon.is_finite() && lon.abs() <= 180.0 {
                    let accuracy_m = match (fix.lon_std_m, fix.lat_std_m) {
                        (Some(sx), Some(sy)) if sx.is_finite() && sy.is_finite() => {
                            Some(sx.hypot(sy))
                        }
                        _ => None,
                    };
                    self.location = Some(Location {
                        lat,
                        lon,
                        fix_type: fix.fix_type,
                        ts: stamp_s,
                        accuracy_m,
                    });
                }
            }
        }
    }

    pub fn update_heading(
        &mut self,
        yaw_enu_rad: f64,
        heading_deg: f64,
        baseline_m: f64,
        fix_type: i32,
        valid: bool,
        stamp_s: f64,
    ) {
        if valid
            && yaw_enu_rad.is_finite()
            && heading_deg.is_finite()
            && baseline_m.is_finite()
            && stamp_s.is_finite()
        {
            self.heading = Some(HeadingSnapshot {
                yaw_enu_rad,
                heading_deg,
                baseline_m,
                fix_type,
                ts: stamp_s,
                valid: true,
            });
        } else {
            self.heading = None;
        }
    }
}

pub fn now_seconds() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

pub fn covariance_for(fix: &FixSample) -> [f64; 9] {
    // Prefer real NMEA GST standard deviations when available, floored by physical
    // receiver limits so zero/corrupt GST fields never produce infinite weights.
    if let (Some(sx), Some(sy)) = (fix.lon_std_m, fix.lat_std_m) {
        if sx.is_finite() && sy.is_finite() && (sx > 0.0 || sy > 0.0) {
            let min_var = match fix.fix_type {
                4 => 0.0001, // 1 cm RTK Fixed floor
                5 => 0.01,   // 10 cm RTK Float floor
                2 => 0.25,   // 0.5 m DGPS floor
                _ => 1.0,    // 1 m Single floor
            };
            let var_e = (sx * sx).max(min_var);
            let var_n = (sy * sy).max(min_var);
            let var_u = fix
                .alt_std_m
                .filter(|v| v.is_finite() && *v > 0.0)
                .map(|sz| (sz * sz).max(min_var * 2.0))
                .unwrap_or_else(|| (var_e + var_n).max(min_var * 2.0));
            return [var_e, 0.0, 0.0, 0.0, var_n, 0.0, 0.0, 0.0, var_u];
        }
    }

    let mut horizontal_var = 9.0;
    if let Some(hdop) = fix.hdop {
        horizontal_var = (hdop * hdop).max(0.0004);
    }
    if fix.fix_type == 4 {
        horizontal_var = horizontal_var.min(0.0004);
    } else if fix.fix_type == 5 {
        horizontal_var = horizontal_var.min(0.04);
    }
    let vertical_var = (horizontal_var * 2.0).max(0.0004);
    [
        horizontal_var,
        0.0,
        0.0,
        0.0,
        horizontal_var,
        0.0,
        0.0,
        0.0,
        vertical_var,
    ]
}

/// Convert WGS-84 geodetic `(lat_deg, lon_deg, alt_m)` to ECEF `(x, y, z)` in meters.
pub fn lla_to_ecef(lat_deg: f64, lon_deg: f64, alt_m: f64) -> [f64; 3] {
    let lat = lat_deg.to_radians();
    let lon = lon_deg.to_radians();
    let (slat, clat) = lat.sin_cos();
    let (slon, clon) = lon.sin_cos();
    let n = WGS84_A / (1.0 - WGS84_E2 * slat * slat).sqrt();
    [
        (n + alt_m) * clat * clon,
        (n + alt_m) * clat * slon,
        (n * (1.0 - WGS84_E2) + alt_m) * slat,
    ]
}

/// Exact WGS-84 ellipsoidal LLA -> ECEF -> ENU conversion relative to `origin`.
pub fn lla_to_enu_coords(lat_deg: f64, lon_deg: f64, alt_m: f64, origin: &Origin) -> Enu {
    let p = lla_to_ecef(lat_deg, lon_deg, alt_m);
    let p0 = lla_to_ecef(origin.latitude_deg, origin.longitude_deg, origin.altitude_m);
    let dx = p[0] - p0[0];
    let dy = p[1] - p0[1];
    let dz = p[2] - p0[2];

    let lat0 = origin.latitude_deg.to_radians();
    let lon0 = origin.longitude_deg.to_radians();
    let (slat, clat) = lat0.sin_cos();
    let (slon, clon) = lon0.sin_cos();

    Enu {
        east: -slon * dx + clon * dy,
        north: -slat * clon * dx - slat * slon * dy + clat * dz,
        up: clat * clon * dx + clat * slon * dy + slat * dz,
    }
}

/// Exact inverse WGS-84 ENU -> ECEF -> LLA conversion matching `sim/runtime/sensors/gnss.py`.
pub fn enu_to_lla_coords(enu: Enu, origin: &Origin) -> (f64, f64, f64) {
    let p0 = lla_to_ecef(origin.latitude_deg, origin.longitude_deg, origin.altitude_m);
    let lat0 = origin.latitude_deg.to_radians();
    let lon0 = origin.longitude_deg.to_radians();
    let (slat, clat) = lat0.sin_cos();
    let (slon, clon) = lon0.sin_cos();

    let x = p0[0] - slon * enu.east - slat * clon * enu.north + clat * clon * enu.up;
    let y = p0[1] + clon * enu.east - slat * slon * enu.north + clat * slon * enu.up;
    let z = p0[2] + clat * enu.north + slat * enu.up;

    let p = x.hypot(y);
    if p < 1e-8 {
        let lat = if z >= 0.0 { 90.0 } else { -90.0 };
        let alt = z.abs() - WGS84_A * (1.0 - WGS84_E2).sqrt();
        return (lat, origin.longitude_deg, alt);
    }
    let mut lat = z.atan2(p * (1.0 - WGS84_E2));
    for _ in 0..12 {
        let s = lat.sin();
        let n = WGS84_A / (1.0 - WGS84_E2 * s * s).sqrt();
        lat = (z + WGS84_E2 * n * s).atan2(p);
    }
    let (s, c) = lat.sin_cos();
    let n = WGS84_A / (1.0 - WGS84_E2 * s * s).sqrt();
    let alt = p * c + z * s - n * (1.0 - WGS84_E2 * s * s);
    (lat.to_degrees(), y.atan2(x).to_degrees(), alt)
}

pub fn lla_to_enu(fix: &FixSample, origin: &Origin) -> Enu {
    let lat = fix.latitude_deg.unwrap_or(origin.latitude_deg);
    let lon = fix.longitude_deg.unwrap_or(origin.longitude_deg);
    let alt = fix.altitude_m.unwrap_or(origin.altitude_m);
    lla_to_enu_coords(lat, lon, alt, origin)
}

fn push_json_str_utf8(out: &mut String, value: &str) {
    out.push('"');
    for ch in value.chars() {
        match ch {
            '"' | '\\' => {
                out.push('\\');
                out.push(ch);
            }
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u00{:02x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

fn push_json_f64(out: &mut String, value: f64) {
    if value.is_finite() {
        let _ = write!(out, "{value}");
    } else {
        out.push_str("null");
    }
}

pub fn format_status_json(status: &Status) -> String {
    let mut out = String::with_capacity(256);
    out.push_str("{\"schema\":\"lingtu.gnss_dds_status.v1\",\"status\":\"");
    out.push_str(if status.last_error.is_empty() {
        "running"
    } else {
        "error"
    });
    out.push_str("\",\"device\":");
    push_json_str_utf8(&mut out, &status.device);
    let _ = write!(
        out,
        ",\"nmea_lines\":{},\"fixes\":{},\"headings\":{},\"statuses\":{},\"odometry\":{},\"ntrip_bytes\":{},\"last_fix_type\":{},\"last_ts\":",
        status.nmea_lines,
        status.fixes,
        status.headings,
        status.statuses,
        status.odometry,
        status.ntrip_bytes,
        status.last_fix_type,
    );
    push_json_f64(&mut out, status.last_ts);
    out.push_str(",\"last_error\":");
    push_json_str_utf8(&mut out, &status.last_error);
    out.push_str(",\"location\":");
    if let Some(loc) = status.location {
        out.push_str("{\"lat\":");
        push_json_f64(&mut out, loc.lat);
        out.push_str(",\"lon\":");
        push_json_f64(&mut out, loc.lon);
        let _ = write!(out, ",\"fix_type\":{},\"ts\":", loc.fix_type);
        push_json_f64(&mut out, loc.ts);
        out.push_str(",\"accuracy_m\":");
        match loc.accuracy_m {
            Some(acc) => push_json_f64(&mut out, acc),
            None => out.push_str("null"),
        }
        out.push('}');
    } else {
        out.push_str("null");
    }
    out.push_str(",\"heading\":");
    if let Some(h) = status.heading {
        out.push_str("{\"yaw_enu_rad\":");
        push_json_f64(&mut out, h.yaw_enu_rad);
        out.push_str(",\"heading_deg\":");
        push_json_f64(&mut out, h.heading_deg);
        out.push_str(",\"baseline_m\":");
        push_json_f64(&mut out, h.baseline_m);
        let _ = write!(out, ",\"fix_type\":{},\"ts\":", h.fix_type);
        push_json_f64(&mut out, h.ts);
        out.push_str(if h.valid {
            ",\"valid\":true}"
        } else {
            ",\"valid\":false}"
        });
    } else {
        out.push_str("null");
    }
    out.push_str("}\n");
    out
}

pub fn write_status_file(path: &str, status: &Status) {
    if path.is_empty() {
        return;
    }
    let tmp = format!("{path}.tmp");
    let write_res = (|| -> std::io::Result<()> {
        if let Some(parent) = Path::new(path).parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)?;
            }
        }
        let payload = format_status_json(status);
        let mut file = File::create(&tmp)?;
        file.write_all(payload.as_bytes())?;
        file.flush()?;
        drop(file);
        fs::rename(&tmp, path)?;
        Ok(())
    })();

    if let Err(err) = write_res {
        let _ = fs::remove_file(&tmp);
        eprintln!("GNSS status write failed: {err}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nmea::NmeaParser;
    #[cfg(unix)]
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    #[cfg(unix)]
    use std::sync::Arc;
    #[cfg(unix)]
    use std::thread;

    fn extract_json_f64(json: &str, key: &str) -> f64 {
        let needle = format!("\"{key}\":");
        let start = json.find(&needle).unwrap() + needle.len();
        let rest = &json[start..];
        let end = rest.find([',', '}']).unwrap_or(rest.len());
        rest[..end].parse::<f64>().unwrap()
    }

    // Verifies heading snapshot and ntrip_bytes serialization and stale/invalid clearing.
    #[test]
    fn heading_and_ntrip_snapshot() {
        let mut status = Status {
            device: "/dev/rtk".to_owned(),
            ntrip_bytes: 4096,
            headings: 7,
            ..Default::default()
        };
        status.update_heading(1.5707963267948966, 0.0, 0.327, 4, true, 1_794_110_400.5);
        let json = format_status_json(&status);
        assert!(json.contains("\"headings\":7"));
        assert!(json.contains("\"ntrip_bytes\":4096"));
        assert!((extract_json_f64(&json, "yaw_enu_rad") - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert!((extract_json_f64(&json, "baseline_m") - 0.327).abs() < 1e-9);
        assert!(json.contains("\"valid\":true}"));

        status.update_heading(0.0, 90.0, 0.327, 0, false, 1_794_110_401.0);
        assert!(status.heading.is_none());
        assert!(format_status_json(&status).contains("\"heading\":null"));
    }

    // Mirrors the retired C++ test_snapshot.cpp status JSON and atomic rename contract.
    #[test]
    fn status_snapshot_atomic() {
        let mut parser = NmeaParser::new();
        let fixed = "$GNGGA,123519,4807.038,N,01131.000,E,4,12,0.7,545.4,M,46.9,M,,";
        assert!(parser.parse_line(fixed));

        let mut status = Status {
            device: "/dev/test".to_owned(),
            ..Default::default()
        };
        status.update(parser.state(), "", 1_794_110_400.125);
        let loc = status.location.expect("valid fix populates location");
        assert!((loc.lat - 48.1173).abs() < 1e-10);
        assert!((loc.lon - 11.516666666666667).abs() < 1e-10);
        assert_eq!(loc.fix_type, 4);
        assert!(loc.accuracy_m.is_none());
        status.last_ts += 1.0;
        assert_eq!(status.location.unwrap().ts, 1_794_110_400.125);

        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let path = std::env::temp_dir().join(format!("lingtu_gnss_snapshot_{stamp}.json"));
        let path_str = path.to_str().unwrap().to_owned();
        let tmp_path = Path::new(&format!("{path_str}.tmp")).to_path_buf();

        write_status_file(&path_str, &status);
        let valid = fs::read_to_string(&path).unwrap();
        assert_eq!(extract_json_f64(&valid, "lat"), loc.lat);
        assert_eq!(extract_json_f64(&valid, "lon"), loc.lon);
        assert!(valid.contains("\"ts\":1794110400.125"));
        assert!(valid.contains("\"accuracy_m\":null"));

        assert!(parser.parse_line("$GNGGA,123520,,,,,0,0,99.9,,,,,,"));
        status.update(parser.state(), "no_fix", 1_794_110_401.0);
        assert!(status.location.is_none());

        assert!(parser.parse_line(fixed));
        status.update(parser.state(), "", 1_794_110_402.0);
        assert!(parser.parse_line("$GNRMC,123521,V,4807.038,N,01131.000,E,0,0,081126,,,"));
        assert!(!parser.state().has_fix);
        status.update(parser.state(), "no_fix", 1_794_110_403.0);
        assert!(status.location.is_none());

        assert!(parser.parse_line(fixed));
        status.update(parser.state(), "", 1_794_110_404.0);
        status.update(&FixSample::default(), "nmea_timeout", 1_794_110_405.0);
        assert!(status.location.is_none());

        status.update(parser.state(), "", 1_794_110_406.0);
        status.update(&FixSample::default(), "serial \"error\"\n", 1_794_110_407.0);
        assert!(status.location.is_none());
        write_status_file(&path_str, &status);
        let invalid = fs::read_to_string(&path).unwrap();
        assert!(invalid.contains("\"location\":null"));
        assert!(invalid.contains("serial \\\"error\\\"\\u000a"));
        assert!(!tmp_path.exists());

        let mut invalid_fix = parser.state().clone();
        invalid_fix.latitude_deg = Some(f64::NAN);
        status.update(&invalid_fix, "", 1_794_110_408.0);
        assert!(status.location.is_none());
        invalid_fix.latitude_deg = Some(91.0);
        status.update(&invalid_fix, "", 1_794_110_408.0);
        assert!(status.location.is_none());

        let mut valid_status = Status {
            device: "/dev/test".to_owned(),
            ..Default::default()
        };
        valid_status.update(parser.state(), "", 1_794_110_400.125);
        valid_status.last_ts += 1.0;
        let mut invalid_status = Status {
            device: "/dev/test".to_owned(),
            ..Default::default()
        };
        invalid_status.update(&FixSample::default(), "serial \"error\"\n", 1_794_110_407.0);

        write_status_file(&path_str, &valid_status);
        assert_eq!(fs::read_to_string(&path).unwrap(), valid);
        write_status_file(&path_str, &invalid_status);
        assert_eq!(fs::read_to_string(&path).unwrap(), invalid);

        #[cfg(unix)]
        {
            let done = Arc::new(AtomicBool::new(false));
            let reads = Arc::new(AtomicUsize::new(0));
            let done_r = Arc::clone(&done);
            let reads_r = Arc::clone(&reads);
            let path_r = path.clone();
            let valid_r = valid.clone();
            let invalid_r = invalid.clone();
            let reader = thread::spawn(move || {
                while !done_r.load(Ordering::Relaxed) {
                    let snapshot = fs::read_to_string(&path_r).unwrap();
                    assert!(snapshot == valid_r || snapshot == invalid_r);
                    reads_r.fetch_add(1, Ordering::Relaxed);
                }
            });
            for i in 0..200 {
                write_status_file(&path_str, if i % 2 == 1 { &valid_status } else { &invalid_status });
            }
            done.store(true, Ordering::Relaxed);
            reader.join().unwrap();
            assert!(reads.load(Ordering::Relaxed) > 0);
        }
        assert!(!tmp_path.exists());

        // Write failure when `.tmp` is a directory preserves the previous snapshot.
        let before_failure = fs::read_to_string(&path).unwrap();
        fs::create_dir(&tmp_path).unwrap();
        write_status_file(&path_str, &valid_status);
        assert_eq!(fs::read_to_string(&path).unwrap(), before_failure);
        let _ = fs::remove_file(&path);
        let _ = fs::remove_dir(&tmp_path);
    }

    // Checks RTK/single covariance bounds and flat-earth ENU conversion.
    #[test]
    fn covariance_and_enu() {
        let rtk_fixed = FixSample {
            has_fix: true,
            fix_type: 4,
            hdop: Some(0.7),
            latitude_deg: Some(48.1173),
            longitude_deg: Some(11.516666666666667),
            altitude_m: Some(545.4),
            ..Default::default()
        };
        let cov = covariance_for(&rtk_fixed);
        assert!((cov[0] - 0.0004).abs() < 1e-12);
        assert!((cov[4] - 0.0004).abs() < 1e-12);
        assert!((cov[8] - 0.0008).abs() < 1e-12);

        let rtk_float = FixSample {
            fix_type: 5,
            hdop: Some(1.5),
            ..rtk_fixed.clone()
        };
        let cov_float = covariance_for(&rtk_float);
        assert!((cov_float[0] - 0.04).abs() < 1e-12);
        assert!((cov_float[8] - 0.08).abs() < 1e-12);

        let single_no_hdop = FixSample {
            fix_type: 1,
            hdop: None,
            ..Default::default()
        };
        let cov_single = covariance_for(&single_no_hdop);
        assert!((cov_single[0] - 9.0).abs() < 1e-12);
        assert!((cov_single[8] - 18.0).abs() < 1e-12);

        let origin = Origin {
            latitude_deg: 31.304120,
            longitude_deg: 121.508210,
            altitude_m: 10.0,
        };
        let target = Enu {
            east: 1200.0,
            north: -450.0,
            up: 18.5,
        };
        let (lat, lon, alt) = enu_to_lla_coords(target, &origin);
        let roundtrip = lla_to_enu_coords(lat, lon, alt, &origin);
        assert!((roundtrip.east - target.east).abs() < 1e-6);
        assert!((roundtrip.north - target.north).abs() < 1e-6);
        assert!((roundtrip.up - target.up).abs() < 1e-6);

        // GST real error stds override coarse HDOP estimate with safe RTK floor.
        let gst_fix = FixSample {
            has_fix: true,
            fix_type: 4,
            lon_std_m: Some(0.018),
            lat_std_m: Some(0.024),
            alt_std_m: Some(0.040),
            ..rtk_fixed
        };
        let cov_gst = covariance_for(&gst_fix);
        assert!((cov_gst[0] - 0.018 * 0.018).abs() < 1e-12);
        assert!((cov_gst[4] - 0.024 * 0.024).abs() < 1e-12);
        assert!((cov_gst[8] - 0.040 * 0.040).abs() < 1e-12);
    }
}
