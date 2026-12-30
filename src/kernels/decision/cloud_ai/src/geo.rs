//! Pure-Rust geographic coordinate transforms, unified Amap/OSM POI & walking route
//! client, `amap.json` credential store, `/_AMapService` security proxy, and
//! route-to-map waypoint projection for native `navd` execution.
//!
//! Reuses `crate::http_client::send_buffered` (hyper + tokio-rustls) with zero
//! extra dependencies.

use std::f64::consts::PI;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Duration;

use bytes::Bytes;
use http::header::{self, HeaderName, HeaderValue};
use http::{Method, StatusCode};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::http_client::{send_buffered, HttpEndpoint};

const EARTH_A: f64 = 6_378_245.0;
const EARTH_EE: f64 = 0.00669342162296594323;
const WGS84_A: f64 = 6_378_137.0;
const WGS84_F: f64 = 1.0 / 298.257_223_563;
const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);
const USER_AGENT: &str = "LingTuNav/1.0 (+https://github.com/lingtu)";

// ---------------------------------------------------------------------------
// Coordinate transforms (WGS-84 <-> GCJ-02 <-> ENU <-> map)
// ---------------------------------------------------------------------------

fn out_of_china(lng: f64, lat: f64) -> bool {
    !(72.004..=137.8347).contains(&lng) || !(0.8293..=55.8271).contains(&lat)
}

fn gcj_delta(lng: f64, lat: f64) -> (f64, f64) {
    let x = lng - 105.0;
    let y = lat - 35.0;
    let mut dlat = -100.0
        + 2.0 * x
        + 3.0 * y
        + 0.2 * y * y
        + 0.1 * x * y
        + 0.2 * x.abs().sqrt()
        + (20.0 * (6.0 * x * PI).sin() + 20.0 * (2.0 * x * PI).sin()) * 2.0 / 3.0
        + (20.0 * (y * PI).sin() + 40.0 * (y / 3.0 * PI).sin()) * 2.0 / 3.0
        + (160.0 * (y / 12.0 * PI).sin() + 320.0 * (y * PI / 30.0).sin()) * 2.0 / 3.0;
    let mut dlng = 300.0
        + x
        + 2.0 * y
        + 0.1 * x * x
        + 0.1 * x * y
        + 0.1 * x.abs().sqrt()
        + (20.0 * (6.0 * x * PI).sin() + 20.0 * (2.0 * x * PI).sin()) * 2.0 / 3.0
        + (20.0 * (x * PI).sin() + 40.0 * (x / 3.0 * PI).sin()) * 2.0 / 3.0
        + (150.0 * (x / 12.0 * PI).sin() + 300.0 * (x / 30.0 * PI).sin()) * 2.0 / 3.0;
    let rad_lat = lat.to_radians();
    let sin_lat = rad_lat.sin();
    let magic = 1.0 - EARTH_EE * sin_lat * sin_lat;
    let sqrt_magic = magic.sqrt();
    dlat = (dlat * 180.0) / ((EARTH_A * (1.0 - EARTH_EE)) / (magic * sqrt_magic) * PI);
    dlng = (dlng * 180.0) / (EARTH_A / sqrt_magic * rad_lat.cos() * PI);
    (dlng, dlat)
}

/// Convert WGS-84 `(lng, lat)` degrees to GCJ-02 `(lng, lat)` degrees.
pub fn wgs84_to_gcj02(lng: f64, lat: f64) -> (f64, f64) {
    if out_of_china(lng, lat) {
        return (lng, lat);
    }
    let (dlng, dlat) = gcj_delta(lng, lat);
    (lng + dlng, lat + dlat)
}

/// Invert GCJ-02 `(lng, lat)` degrees to WGS-84 (`< 0.05 m` residual).
pub fn gcj02_to_wgs84(lng: f64, lat: f64) -> (f64, f64) {
    if out_of_china(lng, lat) {
        return (lng, lat);
    }
    let (mut w_lng, mut w_lat) = (lng, lat);
    for _ in 0..4 {
        let (g_lng, g_lat) = wgs84_to_gcj02(w_lng, w_lat);
        w_lng += lng - g_lng;
        w_lat += lat - g_lat;
    }
    (w_lng, w_lat)
}

fn lla_to_ecef(lat_deg: f64, lon_deg: f64, alt_m: f64) -> [f64; 3] {
    let (slat, clat) = lat_deg.to_radians().sin_cos();
    let (slon, clon) = lon_deg.to_radians().sin_cos();
    let n = WGS84_A / (1.0 - WGS84_E2 * slat * slat).sqrt();
    [
        (n + alt_m) * clat * clon,
        (n + alt_m) * clat * slon,
        (n * (1.0 - WGS84_E2) + alt_m) * slat,
    ]
}

/// Exact ellipsoidal WGS-84 `(lat, lon, alt)` -> ENU meters relative to origin.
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
    let (dx, dy, dz) = (p[0] - p0[0], p[1] - p0[1], p[2] - p0[2]);
    let (slat, clat) = origin_lat_deg.to_radians().sin_cos();
    let (slon, clon) = origin_lon_deg.to_radians().sin_cos();
    [
        -slon * dx + clon * dy,
        -slat * clon * dx - slat * slon * dy + clat * dz,
        clat * clon * dx + clat * slon * dy + slat * dz,
    ]
}

/// Wrap an angle in radians to `(-pi, pi]`.
pub fn wrap_pi(mut angle: f64) -> f64 {
    angle = (angle + PI).rem_euclid(2.0 * PI) - PI;
    if angle <= -PI {
        angle + 2.0 * PI
    } else {
        angle
    }
}

/// 4-DoF rigid transform linking WGS-84 ENU at `(origin_lat_deg, origin_lon_deg)` to `map` frame:
/// `p_map = R_z(yaw_enu_to_map_rad) * p_enu + t_enu_to_map_m`.
/// Matches `lingtu_map_opt_core::georef::MapGeoRef` (`georef.json`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GeoAnchor {
    pub origin_lat_deg: f64,
    pub origin_lon_deg: f64,
    #[serde(default)]
    pub origin_alt_m: f64,
    #[serde(default)]
    pub t_enu_to_map_m: [f64; 3],
    #[serde(default)]
    pub yaw_enu_to_map_rad: f64,
    #[serde(default)]
    pub locked: bool,
    #[serde(default)]
    pub source: String,
}

impl GeoAnchor {
    /// Load `georef.json` written by `slamd` / `mapd` when present and valid.
    pub fn load_georef_json(path: &Path) -> Option<Self> {
        let raw = fs::read_to_string(path).ok()?;
        let anchor: Self = serde_json::from_str(raw.trim_start_matches('\u{feff}')).ok()?;
        if anchor.is_valid() {
            Some(anchor)
        } else {
            None
        }
    }

    /// Construct a live mapless anchor (`map = ENU`, matching `slamd`'s `mapless_auto_anchor`)
    /// centered at the robot's current WGS-84 GNSS reading and local `map` pose.
    pub fn from_live_gnss(lat_deg: f64, lon_deg: f64, robot_map_xyz: [f64; 3]) -> Option<Self> {
        Self::from_live_gnss_with_yaw(lat_deg, lon_deg, robot_map_xyz, 0.0, "live_gnss_enu")
    }

    /// Construct a live mapless anchor aligned with a known `yaw_enu_to_map_rad` rotation
    /// (`wrap_pi(robot_map_yaw - gnss_yaw_enu_rad)` when dual-antenna heading is locked).
    pub fn from_live_gnss_with_yaw(
        lat_deg: f64,
        lon_deg: f64,
        robot_map_xyz: [f64; 3],
        yaw_enu_to_map_rad: f64,
        source: &str,
    ) -> Option<Self> {
        let anchor = Self {
            origin_lat_deg: lat_deg,
            origin_lon_deg: lon_deg,
            origin_alt_m: 0.0,
            t_enu_to_map_m: robot_map_xyz,
            yaw_enu_to_map_rad: wrap_pi(yaw_enu_to_map_rad),
            locked: true,
            source: source.to_owned(),
        };
        anchor.is_valid().then_some(anchor)
    }

    pub fn is_valid(&self) -> bool {
        self.origin_lat_deg.is_finite()
            && self.origin_lat_deg.abs() <= 90.0
            && self.origin_lon_deg.is_finite()
            && self.origin_lon_deg.abs() <= 180.0
            && self.origin_alt_m.is_finite()
            && self.t_enu_to_map_m.iter().all(|v| v.is_finite())
            && self.yaw_enu_to_map_rad.is_finite()
    }

    /// Project a GCJ-02 `(lng, lat)` coordinate into `map`-frame `(x, y, z)` meters.
    pub fn gcj02_to_map_xyz(&self, gcj_lng: f64, gcj_lat: f64, z_m: f64) -> [f64; 3] {
        let (w_lng, w_lat) = gcj02_to_wgs84(gcj_lng, gcj_lat);
        self.wgs84_to_map_xyz(w_lng, w_lat, z_m)
    }

    /// Project a WGS-84 `(lng, lat)` coordinate into `map`-frame `(x, y, z)` meters.
    pub fn wgs84_to_map_xyz(&self, wgs_lng: f64, wgs_lat: f64, z_m: f64) -> [f64; 3] {
        let enu = lla_to_enu(
            wgs_lat,
            wgs_lng,
            self.origin_alt_m,
            self.origin_lat_deg,
            self.origin_lon_deg,
            self.origin_alt_m,
        );
        let (s, c) = self.yaw_enu_to_map_rad.sin_cos();
        [
            c * enu[0] - s * enu[1] + self.t_enu_to_map_m[0],
            s * enu[0] + c * enu[1] + self.t_enu_to_map_m[1],
            z_m,
        ]
    }
}

/// Resample a GCJ-02 walking-route polyline into bounded `map`-frame waypoints suitable for
/// `navd`'s native `WaypointMissionCommand` (`pass_through: true` on intermediate waypoints).
pub fn resample_route_to_map_waypoints(
    polyline_gcj02: &[[f64; 2]],
    anchor: &GeoAnchor,
    robot_z_m: f64,
    spacing_m: f64,
    max_waypoints: usize,
) -> Vec<[f64; 3]> {
    if polyline_gcj02.is_empty() || max_waypoints == 0 {
        return Vec::new();
    }
    let raw: Vec<[f64; 3]> = polyline_gcj02
        .iter()
        .map(|pt| anchor.gcj02_to_map_xyz(pt[0], pt[1], robot_z_m))
        .collect();
    if raw.len() == 1 || max_waypoints == 1 {
        return vec![*raw.last().unwrap()];
    }

    // Compute total route length so long multi-km routes automatically widen spacing to stay
    // within `max_waypoints` (<= 128) without truncating the destination.
    let mut total_len = 0.0;
    for w in raw.windows(2) {
        total_len += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
    }
    let min_step = if max_waypoints > 2 {
        total_len / ((max_waypoints - 2) as f64)
    } else {
        total_len
    };
    let step_m = spacing_m.max(2.0).max(min_step);

    // Skip the origin point itself (robot is already near raw[0]); emit intermediate points
    // every `step_m` or at sharp turns (> 30 deg), and always finish with the exact destination.
    let mut out: Vec<[f64; 3]> = Vec::new();
    let mut last_kept = raw[0];
    let mut accum = 0.0;
    for idx in 1..raw.len() - 1 {
        let cur = raw[idx];
        let prev = raw[idx - 1];
        let next = raw[idx + 1];
        let seg = (cur[0] - prev[0]).hypot(cur[1] - prev[1]);
        accum += seg;

        let sharp_turn = {
            let v1 = (cur[0] - prev[0], cur[1] - prev[1]);
            let v2 = (next[0] - cur[0], next[1] - cur[1]);
            let n1 = v1.0.hypot(v1.1);
            let n2 = v2.0.hypot(v2.1);
            if n1 > 0.5 && n2 > 0.5 {
                let cos_a = ((v1.0 * v2.0 + v1.1 * v2.1) / (n1 * n2)).clamp(-1.0, 1.0);
                cos_a < 0.866 // > 30 degrees
            } else {
                false
            }
        };

        let dist_from_last = (cur[0] - last_kept[0]).hypot(cur[1] - last_kept[1]);
        if (accum >= step_m || (sharp_turn && dist_from_last >= 2.5))
            && out.len() + 1 < max_waypoints
        {
            out.push(cur);
            last_kept = cur;
            accum = 0.0;
        }
    }

    let dest = *raw.last().unwrap();
    let dest_too_close = out
        .last()
        .is_some_and(|p| (dest[0] - p[0]).hypot(dest[1] - p[1]) < 1.0);
    if dest_too_close {
        if let Some(last) = out.last_mut() {
            *last = dest;
        }
    } else {
        out.push(dest);
    }
    out
}

// ---------------------------------------------------------------------------
// Unified `amap.json` credential store (single Rust source of truth)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Default)]
pub struct AmapSecrets {
    pub file_invalid: bool,
    pub key: String,
    pub security_code: String,
    pub web_key: String,
    pub proxy_url: String,
    pub proxy_token: String,
    pub service_host: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct AmapPublicConfig {
    pub state: String,
    pub key: Option<String>,
    pub has_key: bool,
    pub has_security_code: bool,
    pub has_web_key: bool,
    pub service_host: String,
}

fn env_nonempty(names: &[&str]) -> Option<String> {
    for name in names {
        if let Ok(val) = std::env::var(name) {
            let trimmed = val.trim();
            if !trimmed.is_empty() {
                return Some(trimmed.to_owned());
            }
        }
    }
    None
}

pub fn amap_config_path() -> PathBuf {
    if let Some(override_path) = env_nonempty(&["LINGTU_AMAP_CONFIG"]) {
        return PathBuf::from(override_path);
    }
    if cfg!(windows) {
        env_nonempty(&["LOCALAPPDATA"])
            .or_else(|| env_nonempty(&["USERPROFILE", "HOME"]))
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("."))
            .join("LingTu")
            .join("amap.json")
    } else {
        PathBuf::from("/etc/lingtu/amap.json")
    }
}

struct AmapFileData {
    invalid: bool,
    key: String,
    security_code: String,
    web_key: String,
    proxy_url: String,
    proxy_token: String,
    service_host: String,
}

fn read_amap_file() -> AmapFileData {
    let path = amap_config_path();
    let raw = match fs::read_to_string(&path) {
        Ok(s) => s,
        Err(err) if err.kind() == std::io::ErrorKind::NotFound => {
            return AmapFileData {
                invalid: false,
                key: String::new(),
                security_code: String::new(),
                web_key: String::new(),
                proxy_url: String::new(),
                proxy_token: String::new(),
                service_host: String::new(),
            };
        }
        Err(_) => {
            return AmapFileData {
                invalid: true,
                key: String::new(),
                security_code: String::new(),
                web_key: String::new(),
                proxy_url: String::new(),
                proxy_token: String::new(),
                service_host: String::new(),
            };
        }
    };
    let Ok(Value::Object(obj)) = serde_json::from_str::<Value>(raw.trim_start_matches('\u{feff}'))
    else {
        return AmapFileData {
            invalid: true,
            key: String::new(),
            security_code: String::new(),
            web_key: String::new(),
            proxy_url: String::new(),
            proxy_token: String::new(),
            service_host: String::new(),
        };
    };
    let field = |k: &str| {
        obj.get(k)
            .and_then(Value::as_str)
            .map(|s| s.trim().to_owned())
            .unwrap_or_default()
    };
    AmapFileData {
        invalid: false,
        key: field("key"),
        security_code: field("security_code"),
        web_key: field("web_key"),
        proxy_url: field("proxy_url").trim_end_matches('/').to_owned(),
        proxy_token: field("proxy_token"),
        service_host: field("service_host").trim_end_matches('/').to_owned(),
    }
}

pub fn read_amap_secrets() -> AmapSecrets {
    let f = read_amap_file();
    let key = env_nonempty(&["LINGTU_AMAP_KEY"]).unwrap_or(f.key);
    let security_code = env_nonempty(&["LINGTU_AMAP_SECURITY_CODE"]).unwrap_or(f.security_code);
    let web_key = env_nonempty(&["AMAP_WEB_KEY", "AMAP_API_KEY"]).unwrap_or(f.web_key);
    let proxy_url = env_nonempty(&["AMAP_BASE_URL", "LINGTU_GEO_PROXY_URL"])
        .unwrap_or(f.proxy_url)
        .trim_end_matches('/')
        .to_owned();
    let proxy_token = env_nonempty(&["LINGTU_GEO_PROXY_TOKEN"]).unwrap_or(f.proxy_token);
    let service_host = env_nonempty(&["LINGTU_AMAP_SERVICE_HOST"])
        .unwrap_or(f.service_host)
        .trim_end_matches('/')
        .to_owned();
    AmapSecrets {
        file_invalid: f.invalid,
        key,
        security_code,
        web_key,
        proxy_url,
        proxy_token,
        service_host,
    }
}

fn effective_service_host(s: &AmapSecrets) -> String {
    if !s.service_host.is_empty() {
        return s.service_host.clone();
    }
    if s.security_code.is_empty()
        && !s.proxy_url.is_empty()
        && s.proxy_url != "https://restapi.amap.com"
    {
        return format!("{}/_AMapService", s.proxy_url.trim_end_matches('/'));
    }
    "/_AMapService".to_owned()
}

pub fn load_amap_config() -> AmapPublicConfig {
    let s = read_amap_secrets();
    let service_host = effective_service_host(&s);
    let external_js_proxy = service_host.starts_with("http://") || service_host.starts_with("https://");
    let has_rest_auth = !s.web_key.is_empty()
        || (!s.proxy_token.is_empty() && !s.proxy_url.is_empty() && s.proxy_url != "https://restapi.amap.com");
    let state = if !s.key.is_empty() && (!s.security_code.is_empty() || external_js_proxy) {
        "configured"
    } else if !s.key.is_empty() || !s.security_code.is_empty() || has_rest_auth {
        "incomplete"
    } else if s.file_invalid {
        "invalid"
    } else {
        "missing"
    };
    AmapPublicConfig {
        state: state.to_owned(),
        key: (state == "configured").then_some(s.key.clone()),
        has_key: !s.key.is_empty(),
        has_security_code: !s.security_code.is_empty() || external_js_proxy,
        has_web_key: has_rest_auth,
        service_host,
    }
}

pub fn save_amap_config(
    key: Option<&str>,
    security_code: Option<&str>,
    web_key: Option<&str>,
) -> Result<AmapPublicConfig, String> {
    let mut existing = read_amap_file();
    let apply = |dst: &mut String, name: &str, val: Option<&str>| -> Result<(), String> {
        if let Some(raw) = val {
            if raw.contains('\r') || raw.contains('\n') || raw.contains('\0') {
                return Err(format!("invalid characters in {name}"));
            }
            let trimmed = raw.trim();
            if !trimmed.is_empty() {
                *dst = trimmed.to_owned();
            }
        }
        Ok(())
    };
    apply(&mut existing.key, "key", key)?;
    apply(&mut existing.security_code, "security_code", security_code)?;
    apply(&mut existing.web_key, "web_key", web_key)?;

    let path = amap_config_path();
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create amap config dir: {e}"))?;
        }
    }
    let mut doc = serde_json::Map::new();
    doc.insert("key".to_owned(), json!(existing.key));
    doc.insert("security_code".to_owned(), json!(existing.security_code));
    doc.insert("web_key".to_owned(), json!(existing.web_key));
    if !existing.proxy_url.is_empty() {
        doc.insert("proxy_url".to_owned(), json!(existing.proxy_url));
    }
    if !existing.proxy_token.is_empty() {
        doc.insert("proxy_token".to_owned(), json!(existing.proxy_token));
    }
    if !existing.service_host.is_empty() {
        doc.insert("service_host".to_owned(), json!(existing.service_host));
    }
    let payload = serde_json::to_string_pretty(&Value::Object(doc))
        .map_err(|e| format!("failed to serialize amap config: {e}"))?;
    let tmp = path.with_extension("json.tmp");
    fs::write(&tmp, format!("{payload}\n"))
        .map_err(|e| format!("failed to write amap config temp file: {e}"))?;
    fs::rename(&tmp, &path).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        format!("failed to commit amap config: {e}")
    })?;
    Ok(load_amap_config())
}

// ---------------------------------------------------------------------------
// URL query encoding + HTTP helper
// ---------------------------------------------------------------------------

fn url_encode_component(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for b in raw.as_bytes() {
        match b {
            b'A'..=b'Z' | b'a'..=b'z' | b'0'..=b'9' | b'-' | b'_' | b'.' | b'~' => {
                out.push(*b as char);
            }
            _ => {
                out.push_str(&format!("%{:02X}", b));
            }
        }
    }
    out
}

fn encode_query(params: &[(&str, String)]) -> String {
    params
        .iter()
        .map(|(k, v)| format!("{}={}", url_encode_component(k), url_encode_component(v)))
        .collect::<Vec<_>>()
        .join("&")
}

fn is_local_host(host: &str) -> bool {
    let h = host.trim_matches(['[', ']']).to_ascii_lowercase();
    matches!(h.as_str(), "127.0.0.1" | "localhost" | "::1")
}

fn amap_base_and_auth(explicit_web_key: Option<&str>) -> (String, String, String, bool) {
    let secrets = read_amap_secrets();
    let base = if !secrets.proxy_url.is_empty() {
        secrets.proxy_url.clone()
    } else {
        "https://restapi.amap.com".to_owned()
    };
    let explicit = explicit_web_key
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned);
    let using_cloud_proxy = explicit.is_none()
        && !secrets.proxy_token.is_empty()
        && base != "https://restapi.amap.com";
    let api_key = if using_cloud_proxy {
        String::new()
    } else {
        explicit.unwrap_or(secrets.web_key)
    };
    let proxy_token = if using_cloud_proxy {
        secrets.proxy_token
    } else {
        String::new()
    };
    let local = HttpEndpoint::parse(&base)
        .map(|ep| is_local_host(&ep.host))
        .unwrap_or(false);
    (base, api_key, proxy_token, local)
}

fn friendly_amap_error(info: &str) -> String {
    match info.trim().to_ascii_uppercase().as_str() {
        "INVALID_USER_KEY" => "Key 无效".to_owned(),
        "USERKEY_PLAT_NOMATCH" => "Key 类型不对，请填 Web服务 Key".to_owned(),
        "INVALID_USER_SCODE" => "安全密钥不匹配".to_owned(),
        "INVALID_USER_DOMAIN" => "域名白名单限制".to_owned(),
        "INVALID_USER_IP" => "IP 白名单限制".to_owned(),
        "DAILY_QUERY_OVER_LIMIT" | "USER_DAILY_QUERY_OVER_LIMIT" => "今日额度已用完".to_owned(),
        "INSUFFICIENT_PRIVILEGES" => "权限不足".to_owned(),
        "ACCESS_TOO_FREQUENT" | "CUQPS_HAS_EXCEEDED_THE_LIMIT" => "请求过于频繁".to_owned(),
        other if other.is_empty() => "高德接口返回异常".to_owned(),
        _ => info.to_owned(),
    }
}

fn is_fallback_code(info: &str) -> bool {
    matches!(
        info.trim().to_ascii_uppercase().as_str(),
        "DAILY_QUERY_OVER_LIMIT"
            | "USER_DAILY_QUERY_OVER_LIMIT"
            | "INSUFFICIENT_PRIVILEGES"
            | "CUQPS_HAS_EXCEEDED_THE_LIMIT"
            | "ACCESS_TOO_FREQUENT"
    )
}

async fn http_get_json(url: &str, timeout: Duration) -> Result<(StatusCode, Value), String> {
    http_get_json_with_token(url, "", timeout).await
}

async fn http_get_json_with_token(
    url: &str,
    bearer_token: &str,
    timeout: Duration,
) -> Result<(StatusCode, Value), String> {
    let ep = HttpEndpoint::parse(url)?;
    let mut headers: Vec<(HeaderName, HeaderValue)> = vec![
        (header::ACCEPT, HeaderValue::from_static("application/json")),
        (header::USER_AGENT, HeaderValue::from_static(USER_AGENT)),
    ];
    if !bearer_token.is_empty() {
        let auth_val = HeaderValue::from_str(&format!("Bearer {bearer_token}"))
            .map_err(|e| format!("invalid_proxy_token:{e}"))?;
        headers.push((header::AUTHORIZATION, auth_val));
    }
    let resp = send_buffered(&ep, Method::GET, "", &headers, Bytes::new(), timeout).await?;
    let parsed: Value = serde_json::from_slice(&resp.body)
        .map_err(|e| format!("invalid_json_response:{e}"))?;
    Ok((resp.status, parsed))
}

// ---------------------------------------------------------------------------
// Public Geo APIs (Verify, POI Search, Walking Route, /_AMapService Proxy)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PoiItem {
    pub poi_id: String,
    pub name: String,
    pub address: String,
    pub cityname: String,
    pub adname: String,
    pub longitude: f64,
    pub latitude: f64,
    pub datum: String,
}

#[derive(Debug, Clone, Default)]
pub struct PoiSearchRequest {
    pub keywords: String,
    pub city: String,
    pub location_gcj02: Option<(f64, f64)>,
    pub bounds_gcj02: Option<[f64; 4]>,
    pub limit: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PoiSearchResponse {
    pub ok: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    pub pois: Vec<PoiItem>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RouteStepItem {
    pub instruction: String,
    pub road_name: String,
    pub distance_m: f64,
    pub duration_s: f64,
    pub walk_type: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WalkingRouteResponse {
    pub ok: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub distance_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub duration_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub origin_gcj02: Option<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub destination_gcj02: Option<[f64; 2]>,
    #[serde(default)]
    pub polyline_gcj02: Vec<[f64; 2]>,
    #[serde(default)]
    pub steps: Vec<RouteStepItem>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub code: Option<String>,
}

pub async fn verify_amap_web_key(explicit_web_key: Option<&str>) -> Value {
    let (base, api_key, proxy_token, is_local) = amap_base_and_auth(explicit_web_key);
    if api_key.is_empty() && proxy_token.is_empty() && !is_local {
        return json!({"ok": false, "error": "未配置算路 Key"});
    }
    let mut params = vec![
        ("keywords", "咖啡".to_owned()),
        ("city", "上海".to_owned()),
        ("offset", "1".to_owned()),
        ("output", "json".to_owned()),
    ];
    if !api_key.is_empty() {
        params.push(("key", api_key));
    }
    let url = format!("{base}/v3/place/text?{}", encode_query(&params));
    match http_get_json_with_token(&url, &proxy_token, Duration::from_secs(6)).await {
        Ok((status, data)) => {
            let ok_flag = data.get("status").and_then(Value::as_str).unwrap_or("") == "1";
            if status.is_success() && ok_flag {
                let count = data
                    .get("pois")
                    .and_then(Value::as_array)
                    .map(|a| a.len())
                    .unwrap_or(0);
                json!({"ok": true, "sample_count": count})
            } else {
                let raw = data
                    .get("info")
                    .and_then(Value::as_str)
                    .map(str::to_owned)
                    .unwrap_or_else(|| format!("HTTP {}", status.as_u16()));
                json!({"ok": false, "error": friendly_amap_error(&raw), "code": raw})
            }
        }
        Err(err) => json!({"ok": false, "error": format!("网络请求失败：{err}")}),
    }
}

async fn search_osm_pois(req: &PoiSearchRequest) -> PoiSearchResponse {
    let base = env_nonempty(&["OSM_NOMINATIM_URL"])
        .unwrap_or_else(|| "https://nominatim.openstreetmap.org".to_owned())
        .trim_end_matches('/')
        .to_owned();
    let limit = req.limit.clamp(1, 15).to_string();

    async fn query_once(
        base: &str,
        q: &str,
        limit: &str,
        bounds: Option<[f64; 4]>,
    ) -> Result<Vec<Value>, String> {
        let mut params = vec![
            ("q", q.to_owned()),
            ("format", "jsonv2".to_owned()),
            ("limit", limit.to_owned()),
            ("accept-language", "zh-CN".to_owned()),
            ("countrycodes", "cn".to_owned()),
            ("addressdetails", "1".to_owned()),
        ];
        if let Some([min_lng, min_lat, max_lng, max_lat]) = bounds {
            let (w_min_lng, w_min_lat) = gcj02_to_wgs84(min_lng, min_lat);
            let (w_max_lng, w_max_lat) = gcj02_to_wgs84(max_lng, max_lat);
            params.push((
                "viewbox",
                format!("{w_min_lng:.6},{w_max_lat:.6},{w_max_lng:.6},{w_min_lat:.6}"),
            ));
            params.push(("bounded", "1".to_owned()));
        }
        let url = format!("{base}/search?{}", encode_query(&params));
        let (status, val) = http_get_json(&url, Duration::from_secs(7)).await?;
        if !status.is_success() {
            return Ok(Vec::new());
        }
        Ok(val.as_array().cloned().unwrap_or_default())
    }

    let mut items = match query_once(&base, &req.keywords, &limit, req.bounds_gcj02).await {
        Ok(v) => v,
        Err(err) => {
            return PoiSearchResponse {
                ok: false,
                source: Some("osm".to_owned()),
                pois: Vec::new(),
                error: Some(format!("搜索失败：{err}")),
            };
        }
    };
    if items.is_empty() && !req.city.trim().is_empty() {
        let combined = format!("{} {}", req.keywords, req.city.trim());
        items = query_once(&base, &combined, &limit, None)
            .await
            .unwrap_or_default();
    }
    if items.is_empty() && req.bounds_gcj02.is_some() {
        items = query_once(&base, &req.keywords, &limit, None)
            .await
            .unwrap_or_default();
    }

    let mut pois = Vec::with_capacity(items.len());
    for item in items {
        let Some(w_lng) = item
            .get("lon")
            .and_then(|v| v.as_str().and_then(|s| s.parse::<f64>().ok()).or_else(|| v.as_f64()))
        else {
            continue;
        };
        let Some(w_lat) = item
            .get("lat")
            .and_then(|v| v.as_str().and_then(|s| s.parse::<f64>().ok()).or_else(|| v.as_f64()))
        else {
            continue;
        };
        let (g_lng, g_lat) = wgs84_to_gcj02(w_lng, w_lat);
        let addr = item.get("address").and_then(Value::as_object);
        let road = addr
            .and_then(|a| a.get("road").or_else(|| a.get("suburb")))
            .and_then(Value::as_str)
            .unwrap_or("");
        let district = addr
            .and_then(|a| a.get("city_district").or_else(|| a.get("county")))
            .and_then(Value::as_str)
            .unwrap_or("");
        let cityname = addr
            .and_then(|a| a.get("city").or_else(|| a.get("state")))
            .and_then(Value::as_str)
            .unwrap_or(req.city.as_str());
        let display = item
            .get("display_name")
            .and_then(Value::as_str)
            .unwrap_or("");
        let short_addr = [district, road]
            .into_iter()
            .filter(|s| !s.is_empty())
            .collect::<Vec<_>>()
            .join(" ");
        let name = item
            .get("name")
            .and_then(Value::as_str)
            .filter(|s| !s.trim().is_empty())
            .unwrap_or_else(|| display.split(',').next().unwrap_or(""))
            .trim()
            .to_owned();
        let poi_id = item
            .get("osm_id")
            .or_else(|| item.get("place_id"))
            .map(|v| v.to_string().trim_matches('"').to_owned())
            .unwrap_or_default();
        pois.push(PoiItem {
            poi_id,
            name,
            address: if short_addr.is_empty() {
                display.to_owned()
            } else {
                short_addr
            },
            cityname: cityname.to_owned(),
            adname: district.to_owned(),
            longitude: g_lng,
            latitude: g_lat,
            datum: "GCJ02".to_owned(),
        });
    }

    PoiSearchResponse {
        ok: true,
        source: Some("osm".to_owned()),
        pois,
        error: None,
    }
}

pub async fn search_pois(req: &PoiSearchRequest) -> PoiSearchResponse {
    let q = req.keywords.trim();
    if q.is_empty() {
        return PoiSearchResponse {
            ok: false,
            source: None,
            pois: Vec::new(),
            error: Some("请输入搜索关键词".to_owned()),
        };
    }
    let (base, api_key, proxy_token, is_local) = amap_base_and_auth(None);
    if api_key.is_empty() && proxy_token.is_empty() && !is_local {
        return search_osm_pois(req).await;
    }

    let mut params = vec![
        ("keywords", q.to_owned()),
        ("offset", req.limit.clamp(1, 20).to_string()),
        ("extensions", "base".to_owned()),
        ("output", "json".to_owned()),
    ];
    if !req.city.trim().is_empty() {
        params.push(("city", req.city.trim().to_owned()));
    }
    if !api_key.is_empty() {
        params.push(("key", api_key));
    }

    let url = format!("{base}/v3/place/text?{}", encode_query(&params));
    let (status, data) = match http_get_json_with_token(&url, &proxy_token, Duration::from_secs(6)).await {
        Ok(res) => res,
        Err(err) => {
            if !is_local {
                return search_osm_pois(req).await;
            }
            return PoiSearchResponse {
                ok: false,
                source: Some("amap".to_owned()),
                pois: Vec::new(),
                error: Some(format!("搜索失败：{err}")),
            };
        }
    };

    let ok_flag = data.get("status").and_then(Value::as_str).unwrap_or("") == "1";
    if !status.is_success() || !ok_flag {
        let raw_info = data
            .get("info")
            .and_then(Value::as_str)
            .map(str::to_owned)
            .unwrap_or_else(|| format!("HTTP {}", status.as_u16()));
        if !is_local && is_fallback_code(&raw_info) {
            return search_osm_pois(req).await;
        }
        return PoiSearchResponse {
            ok: false,
            source: Some("amap".to_owned()),
            pois: Vec::new(),
            error: Some(friendly_amap_error(&raw_info)),
        };
    }

    let mut pois = Vec::new();
    if let Some(arr) = data.get("pois").and_then(Value::as_array) {
        for item in arr {
            let loc = item.get("location").and_then(Value::as_str).unwrap_or("");
            let Some((ls, bs)) = loc.split_once(',') else {
                continue;
            };
            let (Ok(lng), Ok(lat)) = (ls.trim().parse::<f64>(), bs.trim().parse::<f64>()) else {
                continue;
            };
            let get_str = |k: &str| {
                item.get(k)
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_owned()
            };
            pois.push(PoiItem {
                poi_id: get_str("id"),
                name: get_str("name"),
                address: get_str("address"),
                cityname: get_str("cityname"),
                adname: get_str("adname"),
                longitude: lng,
                latitude: lat,
                datum: "GCJ02".to_owned(),
            });
        }
    }
    PoiSearchResponse {
        ok: true,
        source: Some("amap".to_owned()),
        pois,
        error: None,
    }
}

fn format_osrm_step_zh(step: &Value) -> String {
    let man = step.get("maneuver").and_then(Value::as_object);
    let m_type = man
        .and_then(|m| m.get("type"))
        .and_then(Value::as_str)
        .unwrap_or("");
    let modifier = man
        .and_then(|m| m.get("modifier"))
        .and_then(Value::as_str)
        .unwrap_or("");
    let road = step
        .get("name")
        .and_then(Value::as_str)
        .unwrap_or("")
        .trim();
    let mod_zh = match modifier {
        "left" => "左转",
        "slight left" => "向左前方",
        "sharp left" => "向左后方",
        "right" => "右转",
        "slight right" => "向右前方",
        "sharp right" => "向右后方",
        "uturn" => "掉头",
        "straight" => "直行",
        _ => "",
    };
    if m_type == "arrive" {
        return "到达目的地".to_owned();
    }
    if m_type == "depart" {
        return if road.is_empty() {
            "沿当前道路出发".to_owned()
        } else {
            format!("沿{road}出发")
        };
    }
    if !road.is_empty() && !mod_zh.is_empty() {
        return format!("{mod_zh}进入{road}");
    }
    if !road.is_empty() {
        return format!("沿{road}步行");
    }
    if !mod_zh.is_empty() {
        mod_zh.to_owned()
    } else {
        "沿道路前行".to_owned()
    }
}

async fn plan_osm_walking_route(
    o_lng_gcj: f64,
    o_lat_gcj: f64,
    d_lng_gcj: f64,
    d_lat_gcj: f64,
) -> WalkingRouteResponse {
    let (wo_lng, wo_lat) = gcj02_to_wgs84(o_lng_gcj, o_lat_gcj);
    let (wd_lng, wd_lat) = gcj02_to_wgs84(d_lng_gcj, d_lat_gcj);
    let router = env_nonempty(&["OSM_ROUTER_URL"])
        .unwrap_or_else(|| "https://routing.openstreetmap.de/routed-foot".to_owned())
        .trim_end_matches('/')
        .to_owned();
    let url = format!(
        "{router}/route/v1/foot/{wo_lng:.6},{wo_lat:.6};{wd_lng:.6},{wd_lat:.6}?overview=full&geometries=geojson&steps=true"
    );
    let (status, data) = match http_get_json(&url, Duration::from_secs(8)).await {
        Ok(r) => r,
        Err(err) => {
            return WalkingRouteResponse {
                ok: false,
                source: Some("osm".to_owned()),
                distance_m: None,
                duration_s: None,
                origin_gcj02: None,
                destination_gcj02: None,
                polyline_gcj02: Vec::new(),
                steps: Vec::new(),
                error: Some(format!("路线请求失败：{err}")),
                code: None,
            };
        }
    };
    let ok_code = data.get("code").and_then(Value::as_str).unwrap_or("") == "Ok";
    let route0 = data
        .get("routes")
        .and_then(Value::as_array)
        .and_then(|a| a.first());
    let Some(r0) = route0.filter(|_| status.is_success() && ok_code) else {
        return WalkingRouteResponse {
            ok: false,
            source: Some("osm".to_owned()),
            distance_m: None,
            duration_s: None,
            origin_gcj02: None,
            destination_gcj02: None,
            polyline_gcj02: Vec::new(),
            steps: Vec::new(),
            error: Some("未找到可行步行路线".to_owned()),
            code: None,
        };
    };

    let mut polyline_gcj02: Vec<[f64; 2]> = Vec::new();
    if let Some(coords) = r0
        .get("geometry")
        .and_then(|g| g.get("coordinates"))
        .and_then(Value::as_array)
    {
        for pt in coords {
            let Some(arr) = pt.as_array() else { continue };
            let (Some(lon), Some(lat)) = (
                arr.first().and_then(Value::as_f64),
                arr.get(1).and_then(Value::as_f64),
            ) else {
                continue;
            };
            let (glng, glat) = wgs84_to_gcj02(lon, lat);
            let cand = [glng, glat];
            if polyline_gcj02.last() != Some(&cand) {
                polyline_gcj02.push(cand);
            }
        }
    }

    let mut steps = Vec::new();
    if let Some(legs) = r0.get("legs").and_then(Value::as_array) {
        for leg in legs {
            if let Some(raw_steps) = leg.get("steps").and_then(Value::as_array) {
                for st in raw_steps {
                    let dist_m = st.get("distance").and_then(Value::as_f64).unwrap_or(0.0);
                    let dur_s = st.get("duration").and_then(Value::as_f64).unwrap_or(0.0);
                    let is_arrive = st
                        .get("maneuver")
                        .and_then(|m| m.get("type"))
                        .and_then(Value::as_str)
                        == Some("arrive");
                    if dist_m <= 0.5 && !is_arrive {
                        continue;
                    }
                    steps.push(RouteStepItem {
                        instruction: format_osrm_step_zh(st),
                        road_name: st
                            .get("name")
                            .and_then(Value::as_str)
                            .unwrap_or("")
                            .to_owned(),
                        distance_m: dist_m,
                        duration_s: dur_s,
                        walk_type: "0".to_owned(),
                    });
                }
            }
        }
    }

    WalkingRouteResponse {
        ok: true,
        source: Some("osm".to_owned()),
        distance_m: Some(r0.get("distance").and_then(Value::as_f64).unwrap_or(0.0)),
        duration_s: Some(r0.get("duration").and_then(Value::as_f64).unwrap_or(0.0)),
        origin_gcj02: Some([o_lng_gcj, o_lat_gcj]),
        destination_gcj02: Some([d_lng_gcj, d_lat_gcj]),
        polyline_gcj02,
        steps,
        error: None,
        code: None,
    }
}

fn parse_f64_field(v: Option<&Value>) -> f64 {
    match v {
        Some(Value::Number(n)) => n.as_f64().unwrap_or(0.0),
        Some(Value::String(s)) => s.trim().parse::<f64>().unwrap_or(0.0),
        _ => 0.0,
    }
}

pub async fn plan_walking_route(
    origin_lng: f64,
    origin_lat: f64,
    origin_datum: &str,
    dest_lng: f64,
    dest_lat: f64,
    dest_datum: &str,
) -> WalkingRouteResponse {
    if ![origin_lng, origin_lat, dest_lng, dest_lat]
        .iter()
        .all(|v| v.is_finite())
    {
        return WalkingRouteResponse {
            ok: false,
            source: None,
            distance_m: None,
            duration_s: None,
            origin_gcj02: None,
            destination_gcj02: None,
            polyline_gcj02: Vec::new(),
            steps: Vec::new(),
            error: Some("invalid_coordinates".to_owned()),
            code: None,
        };
    }

    let (o_lng, o_lat) = if origin_datum.eq_ignore_ascii_case("WGS84") {
        wgs84_to_gcj02(origin_lng, origin_lat)
    } else {
        (origin_lng, origin_lat)
    };
    let (d_lng, d_lat) = if dest_datum.eq_ignore_ascii_case("WGS84") {
        wgs84_to_gcj02(dest_lng, dest_lat)
    } else {
        (dest_lng, dest_lat)
    };

    let (base, api_key, proxy_token, is_local) = amap_base_and_auth(None);
    if api_key.is_empty() && proxy_token.is_empty() && !is_local {
        return plan_osm_walking_route(o_lng, o_lat, d_lng, d_lat).await;
    }

    let mut params = vec![
        ("origin", format!("{o_lng:.6},{o_lat:.6}")),
        ("destination", format!("{d_lng:.6},{d_lat:.6}")),
        ("output", "json".to_owned()),
    ];
    if !api_key.is_empty() {
        params.push(("key", api_key));
    }

    let url = format!("{base}/v3/direction/walking?{}", encode_query(&params));
    let (status, data) = match http_get_json_with_token(&url, &proxy_token, Duration::from_secs(6)).await {
        Ok(r) => r,
        Err(err) => {
            if !is_local {
                return plan_osm_walking_route(o_lng, o_lat, d_lng, d_lat).await;
            }
            return WalkingRouteResponse {
                ok: false,
                source: Some("amap".to_owned()),
                distance_m: None,
                duration_s: None,
                origin_gcj02: None,
                destination_gcj02: None,
                polyline_gcj02: Vec::new(),
                steps: Vec::new(),
                error: Some(format!("route_request_failed:{err}")),
                code: None,
            };
        }
    };

    let ok_flag = data.get("status").and_then(Value::as_str).unwrap_or("") == "1";
    if !status.is_success() || !ok_flag {
        let raw_info = data
            .get("info")
            .and_then(Value::as_str)
            .map(str::to_owned)
            .unwrap_or_else(|| format!("HTTP {}", status.as_u16()));
        if !is_local && is_fallback_code(&raw_info) {
            return plan_osm_walking_route(o_lng, o_lat, d_lng, d_lat).await;
        }
        return WalkingRouteResponse {
            ok: false,
            source: Some("amap".to_owned()),
            distance_m: None,
            duration_s: None,
            origin_gcj02: None,
            destination_gcj02: None,
            polyline_gcj02: Vec::new(),
            steps: Vec::new(),
            error: Some(friendly_amap_error(&raw_info)),
            code: Some(raw_info),
        };
    }

    parse_amap_walking_response(&data, o_lng, o_lat, d_lng, d_lat)
}

fn parse_amap_walking_response(
    data: &Value,
    o_lng: f64,
    o_lat: f64,
    d_lng: f64,
    d_lat: f64,
) -> WalkingRouteResponse {
    let Some(path0) = data
        .get("route")
        .and_then(|r| r.get("paths"))
        .and_then(Value::as_array)
        .and_then(|a| a.first())
    else {
        return WalkingRouteResponse {
            ok: false,
            source: Some("amap".to_owned()),
            distance_m: None,
            duration_s: None,
            origin_gcj02: None,
            destination_gcj02: None,
            polyline_gcj02: Vec::new(),
            steps: Vec::new(),
            error: Some("no_route_found".to_owned()),
            code: None,
        };
    };

    let mut polyline_gcj02: Vec<[f64; 2]> = Vec::new();
    let mut steps = Vec::new();
    if let Some(raw_steps) = path0.get("steps").and_then(Value::as_array) {
        for st in raw_steps {
            let poly_str = st
                .get("polyline")
                .and_then(Value::as_str)
                .or_else(|| {
                    st.get("cost")
                        .and_then(|c| c.get("navi"))
                        .and_then(|n| n.get("polyline"))
                        .and_then(Value::as_str)
                })
                .unwrap_or("");
            for tok in poly_str.split(';') {
                let Some((ls, bs)) = tok.trim().split_once(',') else {
                    continue;
                };
                if let (Ok(lng), Ok(lat)) = (ls.trim().parse::<f64>(), bs.trim().parse::<f64>()) {
                    let pt = [lng, lat];
                    if polyline_gcj02.last() != Some(&pt) {
                        polyline_gcj02.push(pt);
                    }
                }
            }
            let walk_type = st
                .get("walk_type")
                .or_else(|| st.get("navi").and_then(|n| n.get("walk_type")))
                .or_else(|| {
                    st.get("cost")
                        .and_then(|c| c.get("navi"))
                        .and_then(|n| n.get("walk_type"))
                })
                .map(|v| match v {
                    Value::String(s) => s.clone(),
                    other => other.to_string(),
                })
                .unwrap_or_else(|| "0".to_owned());
            let dur_s = parse_f64_field(
                st.get("duration")
                    .or_else(|| st.get("cost").and_then(|c| c.get("duration"))),
            );
            let step_dist = parse_f64_field(
                st.get("distance").or_else(|| st.get("step_distance")),
            );
            let road_name = st
                .get("road_name")
                .and_then(Value::as_str)
                .or_else(|| st.get("road").and_then(Value::as_str))
                .unwrap_or("")
                .to_owned();
            steps.push(RouteStepItem {
                instruction: st
                    .get("instruction")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_owned(),
                road_name,
                distance_m: step_dist,
                duration_s: dur_s,
                walk_type,
            });
        }
    }

    let dist_m = parse_f64_field(path0.get("distance"));
    let dur_s = parse_f64_field(
        path0
            .get("cost")
            .and_then(|c| c.get("duration"))
            .or_else(|| path0.get("duration")),
    );

    WalkingRouteResponse {
        ok: true,
        source: Some("amap".to_owned()),
        distance_m: Some(dist_m),
        duration_s: Some(dur_s),
        origin_gcj02: Some([o_lng, o_lat]),
        destination_gcj02: Some([d_lng, d_lat]),
        polyline_gcj02,
        steps,
        error: None,
        code: None,
    }
}

/// Forward Amap JS API 2.0 `/_AMapService/*` requests while injecting `jscode` server-side.
pub async fn proxy_amap_service(
    path_tail: &str,
    query_string: &str,
) -> (StatusCode, Bytes, String) {
    let clean = path_tail.trim_start_matches('/');
    if clean.is_empty()
        || clean.contains('\\')
        || clean.contains('\0')
        || clean.split('/').any(|seg| seg == "..")
    {
        return (
            StatusCode::BAD_REQUEST,
            Bytes::from_static(br#"{"status":"0","info":"INVALID_PATH"}"#),
            "application/json".to_owned(),
        );
    }

    let secrets = read_amap_secrets();
    let url = if !secrets.security_code.is_empty() {
        let host = if clean.starts_with("v4/map/styles") {
            "https://webapi.amap.com"
        } else if clean.starts_with("v3/vectormap") {
            "https://fmap01.amap.com"
        } else {
            "https://restapi.amap.com"
        };
        let filtered_query: Vec<&str> = query_string
            .split('&')
            .filter(|part| !part.is_empty() && !part.starts_with("jscode="))
            .collect();
        let mut qs = filtered_query.join("&");
        if !qs.is_empty() {
            qs.push('&');
        }
        qs.push_str("jscode=");
        qs.push_str(&url_encode_component(&secrets.security_code));
        format!("{host}/{clean}?{qs}")
    } else if !secrets.proxy_url.is_empty() && secrets.proxy_url != "https://restapi.amap.com" {
        let base = secrets.proxy_url.trim_end_matches('/');
        if query_string.is_empty() {
            format!("{base}/_AMapService/{clean}")
        } else {
            format!("{base}/_AMapService/{clean}?{query_string}")
        }
    } else {
        return (
            StatusCode::SERVICE_UNAVAILABLE,
            Bytes::from_static(br#"{"status":"0","info":"AMAP_SECURITY_CODE_UNCONFIGURED"}"#),
            "application/json".to_owned(),
        );
    };
    let Ok(ep) = HttpEndpoint::parse(&url) else {
        return (
            StatusCode::BAD_REQUEST,
            Bytes::from_static(br#"{"status":"0","info":"INVALID_URL"}"#),
            "application/json".to_owned(),
        );
    };
    let headers = vec![(header::USER_AGENT, HeaderValue::from_static(USER_AGENT))];
    match send_buffered(
        &ep,
        Method::GET,
        "",
        &headers,
        Bytes::new(),
        Duration::from_secs(8),
    )
    .await
    {
        Ok(resp) => {
            let ct = resp
                .headers
                .get(header::CONTENT_TYPE)
                .and_then(|v| v.to_str().ok())
                .unwrap_or("application/octet-stream")
                .to_owned();
            (resp.status, resp.body, ct)
        }
        Err(err) => (
            StatusCode::BAD_GATEWAY,
            Bytes::from(json!({"status": "0", "info": format!("PROXY_ERROR:{err}")}).to_string()),
            "application/json".to_owned(),
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wgs84_gcj02_roundtrip_and_outside_china_identity() {
        let (lng, lat) = (121.5092, 31.3025);
        let (glng, glat) = wgs84_to_gcj02(lng, lat);
        assert!((glng - lng).abs() > 0.001);
        assert!((glat - lat).abs() > 0.001);

        let (wlng, wlat) = gcj02_to_wgs84(glng, glat);
        assert!((wlng - lng).abs() < 1e-6);
        assert!((wlat - lat).abs() < 1e-6);

        assert_eq!(wgs84_to_gcj02(-122.4194, 37.7749), (-122.4194, 37.7749));
    }

    #[test]
    fn resample_route_preserves_turns_and_caps_waypoints() {
        let anchor = GeoAnchor::from_live_gnss(31.3025, 121.5092, [0.0, 0.0, 0.35]).unwrap();
        let (o_lng, o_lat) = wgs84_to_gcj02(121.5092, 31.3025);
        // L-shaped ~150 m east then ~100 m north
        let poly: Vec<[f64; 2]> = (0..=15)
            .map(|i| [o_lng + (i as f64) * 0.00010, o_lat])
            .chain((1..=10).map(|j| [o_lng + 0.00150, o_lat + (j as f64) * 0.00009]))
            .collect();

        let wps = resample_route_to_map_waypoints(&poly, &anchor, 0.35, 25.0, 16);
        assert!(wps.len() >= 3 && wps.len() <= 16);
        let last = wps.last().unwrap();
        let expected_dest = anchor.gcj02_to_map_xyz(poly.last().unwrap()[0], poly.last().unwrap()[1], 0.35);
        assert!((last[0] - expected_dest[0]).hypot(last[1] - expected_dest[1]) < 0.05);
    }

    #[test]
    fn live_gnss_yaw_aligns_enu_to_map() {
        // Robot booted facing due North (gnss_yaw_enu = +pi/2, map_yaw = 0) -> yaw_enu_to_map = -pi/2.
        let yaw_enu_to_map = wrap_pi(0.0 - std::f64::consts::FRAC_PI_2);
        let anchor = GeoAnchor::from_live_gnss_with_yaw(
            31.3025,
            121.5092,
            [1.0, 2.0, 0.35],
            yaw_enu_to_map,
            "live_gnss_dual_antenna",
        )
        .unwrap();
        // Point ~111 m due North must project ahead (+X in map frame).
        let north_pt = anchor.wgs84_to_map_xyz(121.5092, 31.3035, 0.35);
        assert!((north_pt[0] - 1.0) > 100.0 && (north_pt[1] - 2.0).abs() < 1.0);
        // Point ~95 m due East must project right (-Y in right-handed FLU map frame).
        let east_pt = anchor.wgs84_to_map_xyz(121.5102, 31.3025, 0.35);
        assert!((east_pt[0] - 1.0).abs() < 1.0 && (east_pt[1] - 2.0) < -80.0);
    }

    #[test]
    fn parse_amap_v3_walking_and_array_road() {
        let raw = json!({
            "status": "1",
            "info": "ok",
            "route": {
                "paths": [{
                    "distance": "120",
                    "duration": "96",
                    "steps": [
                        {
                            "instruction": "沿大学路向东步行80米",
                            "road": "大学路",
                            "distance": "80",
                            "duration": "64",
                            "walk_type": "0",
                            "polyline": "121.5100,31.3020;121.5108,31.3020"
                        },
                        {
                            "instruction": "右转步行40米",
                            "road": [],
                            "distance": "40",
                            "duration": "32",
                            "walk_type": "1",
                            "polyline": "121.5108,31.3020;121.5108,31.3016"
                        }
                    ]
                }]
            }
        });
        let res = parse_amap_walking_response(&raw, 121.5100, 31.3020, 121.5108, 31.3016);
        assert!(res.ok);
        assert_eq!(res.distance_m, Some(120.0));
        assert_eq!(res.duration_s, Some(96.0));
        assert_eq!(res.polyline_gcj02.len(), 3);
        assert_eq!(res.steps.len(), 2);
        assert_eq!(res.steps[0].road_name, "大学路");
        assert_eq!(res.steps[0].distance_m, 80.0);
        assert_eq!(res.steps[0].duration_s, 64.0);
        assert_eq!(res.steps[1].road_name, "");
        assert_eq!(res.steps[1].walk_type, "1");
    }

    #[tokio::test]
    async fn proxy_rejects_path_traversal() {
        let (st, _, _) = proxy_amap_service("../etc/passwd", "x=1").await;
        assert_eq!(st, StatusCode::BAD_REQUEST);
    }

    #[test]
    fn cloud_proxy_config_requires_no_local_amap_secrets() {
        let s = AmapSecrets {
            file_invalid: false,
            key: "public-js-key".to_owned(),
            security_code: String::new(),
            web_key: String::new(),
            proxy_url: "https://geo.dosorobotics.com".to_owned(),
            proxy_token: "ltgeo_device_token".to_owned(),
            service_host: String::new(),
        };
        assert_eq!(
            effective_service_host(&s),
            "https://geo.dosorobotics.com/_AMapService"
        );
    }
}
