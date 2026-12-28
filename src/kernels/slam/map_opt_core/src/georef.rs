//! WGS-84 georeference (`georef.json`), 4-DoF ENU <-> map alignment, and GNSS keyframe prior I/O.
//!
//! Zero external dependencies (`std` only) so `map_opt_core`, `slam_rt`, and `maps_rt` share a
//! single canonical implementation of WGS-84 ellipsoidal projection and robust 4-DoF alignment.

use std::f64::consts::PI;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;

use crate::map::json_escape;
use crate::pgo::{
    LtMapOptGnssPrior, LT_MAP_OPT_KERNEL_CAUCHY, LT_MAP_OPT_KERNEL_HUBER,
};
use crate::se3::{pose_rpy, LtMapOptPose};

const WGS84_A: f64 = 6_378_137.0;
const WGS84_F: f64 = 1.0 / 298.257_223_563;
const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);

pub const GEOREF_FILENAME: &str = "georef.json";
pub const GNSS_PRIORS_FILENAME: &str = "gnss_priors.txt";

#[inline]
pub fn wrap_pi(mut angle: f64) -> f64 {
    angle = (angle + PI).rem_euclid(2.0 * PI) - PI;
    if angle <= -PI {
        angle + 2.0 * PI
    } else {
        angle
    }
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

/// Exact WGS-84 ellipsoidal LLA -> ECEF -> ENU relative to `(origin_lat, origin_lon, origin_alt)`.
pub fn lla_to_enu(
    lat_deg: f64,
    lon_deg: f64,
    alt_m: f64,
    origin_lat_deg: f64,
    origin_lon_deg: f64,
    origin_alt_m: f64,
) -> [f64; 3] {
    let p = lla_to_ecef(lat_deg, lon_deg, alt_m);
    let p0 = lla_to_ecef(origin_lat_deg, origin_lon_deg, origin_alt_m);
    let dx = p[0] - p0[0];
    let dy = p[1] - p0[1];
    let dz = p[2] - p0[2];

    let lat0 = origin_lat_deg.to_radians();
    let lon0 = origin_lon_deg.to_radians();
    let (slat, clat) = lat0.sin_cos();
    let (slon, clon) = lon0.sin_cos();

    [
        -slon * dx + clon * dy,
        -slat * clon * dx - slat * slon * dy + clat * dz,
        clat * clon * dx + clat * slon * dy + slat * dz,
    ]
}

/// Exact inverse WGS-84 ENU -> ECEF -> LLA matching `sim/runtime/sensors/gnss.py`.
pub fn enu_to_lla(
    enu: [f64; 3],
    origin_lat_deg: f64,
    origin_lon_deg: f64,
    origin_alt_m: f64,
) -> (f64, f64, f64) {
    let p0 = lla_to_ecef(origin_lat_deg, origin_lon_deg, origin_alt_m);
    let lat0 = origin_lat_deg.to_radians();
    let lon0 = origin_lon_deg.to_radians();
    let (slat, clat) = lat0.sin_cos();
    let (slon, clon) = lon0.sin_cos();

    let x = p0[0] - slon * enu[0] - slat * clon * enu[1] + clat * clon * enu[2];
    let y = p0[1] + clon * enu[0] - slat * slon * enu[1] + clat * slon * enu[2];
    let z = p0[2] + clat * enu[1] + slat * enu[2];

    let p = x.hypot(y);
    if p < 1e-8 {
        let lat = if z >= 0.0 { 90.0 } else { -90.0 };
        let alt = z.abs() - WGS84_A * (1.0 - WGS84_E2).sqrt();
        return (lat, origin_lon_deg, alt);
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

/// Persistent map georeference linking WGS-84 ENU at `(origin_lat, origin_lon, origin_alt)`
/// to the saved `map` frame via 4-DoF rigid transform:
/// `p_map = R_z(yaw_enu_to_map_rad) * p_enu + t_enu_to_map_m`
/// `yaw_map = wrap_pi(yaw_enu + yaw_enu_to_map_rad)`
#[derive(Clone, Debug, PartialEq)]
pub struct MapGeoRef {
    pub schema: String,
    pub datum: String,
    pub origin_lat_deg: f64,
    pub origin_lon_deg: f64,
    pub origin_alt_m: f64,
    pub t_enu_to_map_m: [f64; 3],
    pub yaw_enu_to_map_rad: f64,
    pub source: String,
    pub rms_m: f64,
    pub sample_count: usize,
    pub locked: bool,
}

impl Default for MapGeoRef {
    fn default() -> Self {
        Self {
            schema: "lingtu.map_georef.v1".to_owned(),
            datum: "WGS84".to_owned(),
            origin_lat_deg: 0.0,
            origin_lon_deg: 0.0,
            origin_alt_m: 0.0,
            t_enu_to_map_m: [0.0; 3],
            yaw_enu_to_map_rad: 0.0,
            source: "uninitialized".to_owned(),
            rms_m: 0.0,
            sample_count: 0,
            locked: false,
        }
    }
}

impl MapGeoRef {
    pub fn is_valid(&self) -> bool {
        self.origin_lat_deg.is_finite()
            && self.origin_lat_deg.abs() <= 90.0
            && self.origin_lon_deg.is_finite()
            && self.origin_lon_deg.abs() <= 180.0
            && self.origin_alt_m.is_finite()
            && self.t_enu_to_map_m.iter().all(|v| v.is_finite())
            && self.yaw_enu_to_map_rad.is_finite()
            && self.rms_m.is_finite()
    }

    pub fn enu_to_map_point(&self, p_enu: [f64; 3]) -> [f64; 3] {
        let (s, c) = self.yaw_enu_to_map_rad.sin_cos();
        [
            c * p_enu[0] - s * p_enu[1] + self.t_enu_to_map_m[0],
            s * p_enu[0] + c * p_enu[1] + self.t_enu_to_map_m[1],
            p_enu[2] + self.t_enu_to_map_m[2],
        ]
    }

    pub fn map_to_enu_point(&self, p_map: [f64; 3]) -> [f64; 3] {
        let dx = p_map[0] - self.t_enu_to_map_m[0];
        let dy = p_map[1] - self.t_enu_to_map_m[1];
        let dz = p_map[2] - self.t_enu_to_map_m[2];
        let (s, c) = self.yaw_enu_to_map_rad.sin_cos();
        [c * dx + s * dy, -s * dx + c * dy, dz]
    }

    pub fn enu_to_map_yaw(&self, yaw_enu_rad: f64) -> f64 {
        wrap_pi(yaw_enu_rad + self.yaw_enu_to_map_rad)
    }

    pub fn map_to_enu_yaw(&self, yaw_map_rad: f64) -> f64 {
        wrap_pi(yaw_map_rad - self.yaw_enu_to_map_rad)
    }

    pub fn lla_to_map_point(&self, lat_deg: f64, lon_deg: f64, alt_m: f64) -> [f64; 3] {
        let enu = lla_to_enu(
            lat_deg,
            lon_deg,
            alt_m,
            self.origin_lat_deg,
            self.origin_lon_deg,
            self.origin_alt_m,
        );
        self.enu_to_map_point(enu)
    }

    pub fn map_to_lla_point(&self, p_map: [f64; 3]) -> (f64, f64, f64) {
        let enu = self.map_to_enu_point(p_map);
        enu_to_lla(enu, self.origin_lat_deg, self.origin_lon_deg, self.origin_alt_m)
    }
}

/// Keyframe-aligned GNSS observation stored in `gnss_priors.txt` (in ENU relative to `georef.json` origin).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssKeyframePrior {
    pub node_index: usize,
    pub enu_xyz: [f64; 3],
    pub pos_info: [f64; 3],
    pub has_yaw: bool,
    pub yaw_enu_rad: f64,
    pub yaw_info: f64,
    pub fix_type: i32,
}

impl GnssKeyframePrior {
    /// Project this ENU prior into `map` coordinates as a robust 4-DoF PGO unary prior.
    pub fn to_map_pgo_prior(&self, georef: &MapGeoRef, cauchy_delta: f64) -> LtMapOptGnssPrior {
        let pos_map = georef.enu_to_map_point(self.enu_xyz);
        let (s, c) = georef.yaw_enu_to_map_rad.sin_cos();
        // Conservative diagonal rotation of horizontal information.
        let info_x = c * c * self.pos_info[0] + s * s * self.pos_info[1];
        let info_y = s * s * self.pos_info[0] + c * c * self.pos_info[1];
        let info_z = self.pos_info[2];
        LtMapOptGnssPrior {
            node_index: self.node_index,
            position_xyz: pos_map,
            position_info: [info_x, info_y, info_z],
            yaw_rad: if self.has_yaw {
                georef.enu_to_map_yaw(self.yaw_enu_rad)
            } else {
                0.0
            },
            yaw_info: if self.has_yaw { self.yaw_info } else { 0.0 },
            robust_kernel: if cauchy_delta > 0.0 {
                LT_MAP_OPT_KERNEL_CAUCHY
            } else {
                LT_MAP_OPT_KERNEL_HUBER
            },
            _pad: 0,
            robust_delta: if cauchy_delta > 0.0 {
                cauchy_delta
            } else {
                2.5
            },
        }
    }
}

/// Robust IRLS 4-DoF rigid alignment estimating `T_map_enu = (yaw, t)` from matched keyframe
/// map poses and ENU GNSS priors (supports both dual-antenna heading and trajectory-only SVD).
///
/// Returns `(yaw_enu_to_map_rad, t_enu_to_map_m, weighted_rms_m)` when well-conditioned.
pub fn estimate_4dof_enu_to_map(
    map_poses: &[LtMapOptPose],
    priors: &[GnssKeyframePrior],
) -> Option<(f64, [f64; 3], f64)> {
    let valid: Vec<&GnssKeyframePrior> = priors
        .iter()
        .filter(|p| {
            p.node_index < map_poses.len()
                && p.enu_xyz.iter().all(|v| v.is_finite())
                && p.pos_info[0] > 0.0
                && p.pos_info[1] > 0.0
        })
        .collect();
    if valid.is_empty() {
        return None;
    }

    // Collect direct dual-antenna heading observations (`yaw_map - yaw_enu`).
    let mut heading_sin = 0.0;
    let mut heading_cos = 0.0;
    let mut heading_w_sum = 0.0;
    for p in &valid {
        if p.has_yaw && p.yaw_info > 0.0 && p.yaw_enu_rad.is_finite() {
            let map_yaw = pose_rpy(map_poses[p.node_index])[2];
            let dyaw = wrap_pi(map_yaw - p.yaw_enu_rad);
            let w = p.yaw_info.min(1.0e4);
            heading_sin += w * dyaw.sin();
            heading_cos += w * dyaw.cos();
            heading_w_sum += w;
        }
    }

    // Check spatial baseline span across ENU priors for trajectory-based yaw observability.
    let mut enu_mean = [0.0; 3];
    for p in &valid {
        for k in 0..3 {
            enu_mean[k] += p.enu_xyz[k];
        }
    }
    for v in &mut enu_mean {
        *v /= valid.len() as f64;
    }
    let mut max_span_sq = 0.0_f64;
    for p in &valid {
        let dx = p.enu_xyz[0] - enu_mean[0];
        let dy = p.enu_xyz[1] - enu_mean[1];
        max_span_sq = max_span_sq.max(dx * dx + dy * dy);
    }

    // Single stationary sample only locks yaw if dual-antenna heading is available.
    if heading_w_sum <= 0.0 && (valid.len() < 2 || max_span_sq < 4.0) {
        return None;
    }

    let mut weights: Vec<f64> = valid
        .iter()
        .map(|p| (0.5 * (p.pos_info[0] + p.pos_info[1])).clamp(1e-3, 1e4))
        .collect();

    let mut yaw = if heading_w_sum > 0.0 {
        heading_sin.atan2(heading_cos)
    } else {
        0.0
    };
    let mut t = [0.0; 3];

    // 8 IRLS Cauchy iterations suppress multipath outliers without needing a separate RANSAC pass.
    for iter in 0..8 {
        let w_sum: f64 = weights.iter().sum();
        if w_sum <= 1e-12 {
            return None;
        }
        let mut c_enu = [0.0; 3];
        let mut c_map = [0.0; 3];
        for (p, &w) in valid.iter().zip(weights.iter()) {
            let mp = map_poses[p.node_index];
            c_enu[0] += w * p.enu_xyz[0];
            c_enu[1] += w * p.enu_xyz[1];
            c_enu[2] += w * p.enu_xyz[2];
            c_map[0] += w * mp.x;
            c_map[1] += w * mp.y;
            c_map[2] += w * mp.z;
        }
        for k in 0..3 {
            c_enu[k] /= w_sum;
            c_map[k] /= w_sum;
        }

        // Solve 2D rotation via closed-form planar Kabsch, optionally fused with dual-antenna yaw.
        let mut s_num = 0.0;
        let mut c_den = 0.0;
        for (p, &w) in valid.iter().zip(weights.iter()) {
            let mp = map_poses[p.node_index];
            let ex = p.enu_xyz[0] - c_enu[0];
            let ey = p.enu_xyz[1] - c_enu[1];
            let mx = mp.x - c_map[0];
            let my = mp.y - c_map[1];
            c_den += w * (ex * mx + ey * my);
            s_num += w * (ex * my - ey * mx);
        }

        let mut h_sin = 0.0;
        let mut h_cos = 0.0;
        for (p, &w_pos) in valid.iter().zip(weights.iter()) {
            if p.has_yaw && p.yaw_info > 0.0 && p.yaw_enu_rad.is_finite() {
                let map_yaw = pose_rpy(map_poses[p.node_index])[2];
                let dyaw = wrap_pi(map_yaw - p.yaw_enu_rad);
                let err_yaw = wrap_pi(dyaw - yaw);
                let rob = if iter == 0 {
                    1.0
                } else {
                    1.0 / (1.0 + (err_yaw / 0.08).powi(2))
                };
                // Weight heading proportionally to baseline span so both channels stay balanced.
                let wh = (p.yaw_info.min(1e3) * rob) * (1.0 + 0.05 * (w_pos / w_sum));
                h_sin += wh * dyaw.sin();
                h_cos += wh * dyaw.cos();
            }
        }

        let total_sin = s_num + h_sin;
        let total_cos = c_den + h_cos;
        if total_sin.hypot(total_cos) > 1e-9 {
            yaw = total_sin.atan2(total_cos);
        }
        let (sy, cy) = yaw.sin_cos();
        t = [
            c_map[0] - (cy * c_enu[0] - sy * c_enu[1]),
            c_map[1] - (sy * c_enu[0] + cy * c_enu[1]),
            c_map[2] - c_enu[2],
        ];

        // Update Cauchy IRLS weights from 2D residual scale (delta = 0.5 m).
        let delta_m = 0.5;
        for (idx, p) in valid.iter().enumerate() {
            let mp = map_poses[p.node_index];
            let px = cy * p.enu_xyz[0] - sy * p.enu_xyz[1] + t[0];
            let py = sy * p.enu_xyz[0] + cy * p.enu_xyz[1] + t[1];
            let r_xy = (px - mp.x).hypot(py - mp.y);
            let base_w = (0.5 * (p.pos_info[0] + p.pos_info[1])).clamp(1e-3, 1e4);
            let cauchy = 1.0 / (1.0 + (r_xy / delta_m).powi(2));
            weights[idx] = base_w * cauchy;
        }
    }

    // Solve vertical datum offset `t[2]` independently with `info_z`-weighted Cauchy IRLS so
    // vertical multipath spikes with clean XY never pull `t[2]` through 2D weights.
    let mut tz_samples: Vec<(f64, f64)> = valid
        .iter()
        .map(|p| {
            let dz = map_poses[p.node_index].z - p.enu_xyz[2];
            let wz = p.pos_info[2].clamp(1e-4, 1e4);
            (dz, wz)
        })
        .collect();
    tz_samples.sort_by(|a, b| a.0.total_cmp(&b.0));
    let total_wz: f64 = tz_samples.iter().map(|&(_, w)| w).sum();
    if total_wz > 1e-12 {
        let mut acc_w = 0.0;
        let mut tz = t[2];
        for &(dz, w) in &tz_samples {
            acc_w += w;
            if acc_w >= 0.5 * total_wz {
                tz = dz;
                break;
            }
        }
        let delta_z = 0.5;
        for _ in 0..8 {
            let mut num = 0.0;
            let mut den = 0.0;
            for &(dz, wz) in &tz_samples {
                let rz = dz - tz;
                let rob = wz / (1.0 + (rz / delta_z).powi(2));
                num += rob * dz;
                den += rob;
            }
            if den > 1e-12 {
                tz = num / den;
            }
        }
        t[2] = tz;
    }

    let (sy, cy) = yaw.sin_cos();
    let mut inlier_sq_sum = 0.0;
    let mut inlier_count = 0usize;
    let mut all_sq_sum = 0.0;
    let mut w_tot = 0.0;
    for (p, &w) in valid.iter().zip(weights.iter()) {
        let mp = map_poses[p.node_index];
        let px = cy * p.enu_xyz[0] - sy * p.enu_xyz[1] + t[0];
        let py = sy * p.enu_xyz[0] + cy * p.enu_xyz[1] + t[1];
        let pz = p.enu_xyz[2] + t[2];
        let r2 = (px - mp.x).powi(2) + (py - mp.y).powi(2) + 0.25 * (pz - mp.z).powi(2);
        if r2.sqrt() <= 1.0 {
            inlier_sq_sum += r2;
            inlier_count += 1;
        }
        all_sq_sum += w * r2;
        w_tot += w;
    }
    let rms_m = if inlier_count > 0 {
        (inlier_sq_sum / (inlier_count as f64)).sqrt()
    } else if w_tot > 1e-12 {
        (all_sq_sum / w_tot).sqrt()
    } else {
        0.0
    };
    Some((wrap_pi(yaw), t, rms_m))
}

pub fn write_georef_json(path: &Path, georef: &MapGeoRef) -> Result<(), String> {
    if !georef.is_valid() {
        return Err("cannot write invalid MapGeoRef".to_owned());
    }
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create georef parent dir: {e}"))?;
        }
    }
    let tmp = path.with_extension("json.tmp");
    let res = (|| -> std::io::Result<()> {
        let file = File::create(&tmp)?;
        let mut out = BufWriter::new(file);
        writeln!(out, "{{")?;
        writeln!(out, "  \"schema\": \"{}\",", json_escape(&georef.schema))?;
        writeln!(out, "  \"datum\": \"{}\",", json_escape(&georef.datum))?;
        writeln!(out, "  \"origin_lat_deg\": {:.10},", georef.origin_lat_deg)?;
        writeln!(out, "  \"origin_lon_deg\": {:.10},", georef.origin_lon_deg)?;
        writeln!(out, "  \"origin_alt_m\": {:.6},", georef.origin_alt_m)?;
        writeln!(
            out,
            "  \"t_enu_to_map_m\": [{:.6}, {:.6}, {:.6}],",
            georef.t_enu_to_map_m[0], georef.t_enu_to_map_m[1], georef.t_enu_to_map_m[2]
        )?;
        writeln!(
            out,
            "  \"yaw_enu_to_map_rad\": {:.9},",
            georef.yaw_enu_to_map_rad
        )?;
        writeln!(out, "  \"source\": \"{}\",", json_escape(&georef.source))?;
        writeln!(out, "  \"rms_m\": {:.6},", georef.rms_m)?;
        writeln!(out, "  \"sample_count\": {},", georef.sample_count)?;
        writeln!(
            out,
            "  \"locked\": {}",
            if georef.locked { "true" } else { "false" }
        )?;
        writeln!(out, "}}")?;
        out.flush()?;
        Ok(())
    })();
    if let Err(err) = res {
        let _ = fs::remove_file(&tmp);
        return Err(format!("failed to write georef.json: {err}"));
    }
    fs::rename(&tmp, path).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        format!("failed to commit georef.json: {e}")
    })
}

fn find_json_value<'a>(text: &'a str, key: &str) -> Option<&'a str> {
    let needle = format!("\"{key}\"");
    let pos = text.find(&needle)?;
    let rest = &text[pos + needle.len()..];
    let colon = rest.find(':')?;
    Some(rest[colon + 1..].trim_start())
}

fn parse_json_f64(text: &str, key: &str) -> Result<f64, String> {
    let rest = find_json_value(text, key).ok_or_else(|| format!("missing key {key}"))?;
    let end = rest.find([',', '}', '\n', '\r']).unwrap_or(rest.len());
    rest[..end]
        .trim()
        .parse::<f64>()
        .map_err(|e| format!("invalid float for {key}: {e}"))
}

fn parse_json_usize(text: &str, key: &str) -> Result<usize, String> {
    let rest = find_json_value(text, key).ok_or_else(|| format!("missing key {key}"))?;
    let end = rest.find([',', '}', '\n', '\r']).unwrap_or(rest.len());
    rest[..end]
        .trim()
        .parse::<usize>()
        .map_err(|e| format!("invalid usize for {key}: {e}"))
}

fn parse_json_bool(text: &str, key: &str) -> Result<bool, String> {
    let rest = find_json_value(text, key).ok_or_else(|| format!("missing key {key}"))?;
    if rest.starts_with("true") {
        Ok(true)
    } else if rest.starts_with("false") {
        Ok(false)
    } else {
        Err(format!("invalid bool for {key}"))
    }
}

fn parse_json_string(text: &str, key: &str) -> Result<String, String> {
    let rest = find_json_value(text, key).ok_or_else(|| format!("missing key {key}"))?;
    let Some(stripped) = rest.strip_prefix('"') else {
        return Err(format!("expected string for {key}"));
    };
    let end = stripped
        .find('"')
        .ok_or_else(|| format!("unterminated string for {key}"))?;
    Ok(stripped[..end].to_owned())
}

fn parse_json_vec3(text: &str, key: &str) -> Result<[f64; 3], String> {
    let rest = find_json_value(text, key).ok_or_else(|| format!("missing key {key}"))?;
    let Some(stripped) = rest.strip_prefix('[') else {
        return Err(format!("expected array for {key}"));
    };
    let end = stripped
        .find(']')
        .ok_or_else(|| format!("unterminated array for {key}"))?;
    let parts: Vec<&str> = stripped[..end].split(',').collect();
    if parts.len() != 3 {
        return Err(format!("expected 3 numbers for {key}"));
    }
    let mut out = [0.0; 3];
    for i in 0..3 {
        out[i] = parts[i]
            .trim()
            .parse::<f64>()
            .map_err(|e| format!("invalid vec3 element {i} for {key}: {e}"))?;
    }
    Ok(out)
}

pub fn read_georef_json(path: &Path) -> Result<MapGeoRef, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("read georef.json failed: {e}"))?;
    let georef = MapGeoRef {
        schema: parse_json_string(&text, "schema")
            .unwrap_or_else(|_| "lingtu.map_georef.v1".to_owned()),
        datum: parse_json_string(&text, "datum").unwrap_or_else(|_| "WGS84".to_owned()),
        origin_lat_deg: parse_json_f64(&text, "origin_lat_deg")?,
        origin_lon_deg: parse_json_f64(&text, "origin_lon_deg")?,
        origin_alt_m: parse_json_f64(&text, "origin_alt_m")?,
        t_enu_to_map_m: parse_json_vec3(&text, "t_enu_to_map_m")?,
        yaw_enu_to_map_rad: parse_json_f64(&text, "yaw_enu_to_map_rad")?,
        source: parse_json_string(&text, "source").unwrap_or_else(|_| "unknown".to_owned()),
        rms_m: parse_json_f64(&text, "rms_m").unwrap_or(0.0),
        sample_count: parse_json_usize(&text, "sample_count").unwrap_or(0),
        locked: parse_json_bool(&text, "locked").unwrap_or(false),
    };
    if !georef.is_valid() {
        return Err("georef.json contains non-finite or out-of-range coordinates".to_owned());
    }
    Ok(georef)
}

pub fn write_gnss_priors_txt(path: &Path, priors: &[GnssKeyframePrior]) -> Result<(), String> {
    let file =
        File::create(path).map_err(|e| format!("failed to create gnss_priors.txt: {e}"))?;
    let mut out = BufWriter::new(file);
    writeln!(
        out,
        "# node_index enu_x enu_y enu_z info_x info_y info_z has_yaw yaw_enu_rad yaw_info fix_type"
    )
    .map_err(|e| format!("write gnss_priors header: {e}"))?;
    for p in priors {
        writeln!(
            out,
            "{} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {} {:.9} {:.6} {}",
            p.node_index,
            p.enu_xyz[0],
            p.enu_xyz[1],
            p.enu_xyz[2],
            p.pos_info[0],
            p.pos_info[1],
            p.pos_info[2],
            u8::from(p.has_yaw),
            p.yaw_enu_rad,
            p.yaw_info,
            p.fix_type
        )
        .map_err(|e| format!("write gnss_priors row: {e}"))?;
    }
    out.flush()
        .map_err(|e| format!("flush gnss_priors.txt: {e}"))
}

pub fn read_gnss_priors_txt(path: &Path) -> Result<Vec<GnssKeyframePrior>, String> {
    let text =
        fs::read_to_string(path).map_err(|e| format!("failed to read gnss_priors.txt: {e}"))?;
    let mut out = Vec::new();
    for (line_no, raw) in text.lines().enumerate() {
        let line = match raw.find('#') {
            Some(idx) => raw[..idx].trim(),
            None => raw.trim(),
        };
        if line.is_empty() {
            continue;
        }
        let cols: Vec<&str> = line.split_whitespace().collect();
        if cols.len() < 11 {
            return Err(format!(
                "invalid gnss_priors.txt line {}: expected 11 fields, got {}",
                line_no + 1,
                cols.len()
            ));
        }
        let parse_f = |c: &str| -> Result<f64, String> {
            c.parse::<f64>()
                .ok()
                .filter(|v| v.is_finite())
                .ok_or_else(|| format!("non-finite float '{c}' on line {}", line_no + 1))
        };
        out.push(GnssKeyframePrior {
            node_index: cols[0]
                .parse::<usize>()
                .map_err(|e| format!("bad node_index on line {}: {e}", line_no + 1))?,
            enu_xyz: [parse_f(cols[1])?, parse_f(cols[2])?, parse_f(cols[3])?],
            pos_info: [parse_f(cols[4])?, parse_f(cols[5])?, parse_f(cols[6])?],
            has_yaw: cols[7] != "0",
            yaw_enu_rad: parse_f(cols[8])?,
            yaw_info: parse_f(cols[9])?,
            fix_type: cols[10]
                .parse::<i32>()
                .map_err(|e| format!("bad fix_type on line {}: {e}", line_no + 1))?,
        });
    }
    Ok(out)
}
