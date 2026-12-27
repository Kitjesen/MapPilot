//! Polygon geofence (no-go zone) management, persistence, and geometric queries.

use std::collections::{BTreeMap, VecDeque};
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};

use lingtu_mls_core::{LtMlsMetricRegion, LtMlsPoint};
use lingtu_nav_core::scan_grid::LtScanNoGoBox;
use lingtu_zenoh_bus::generated::{enums, messages as msg};
use serde::{Deserialize, Serialize};

use crate::client::now_header;

const EPS: f64 = 1e-9;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct GeofenceZone {
    pub name: String,
    pub enabled: bool,
    pub polygon: Vec<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_max: Option<f64>,
}

impl GeofenceZone {
    pub fn contains(&self, x: f64, y: f64) -> bool {
        if !self.enabled || self.polygon.len() < 3 {
            return false;
        }
        if let Some((lo, hi)) = self.aabb_2d() {
            if x < lo[0] - EPS || x > hi[0] + EPS || y < lo[1] - EPS || y > hi[1] + EPS {
                return false;
            }
        }
        point_in_polygon(x, y, &self.polygon)
    }

    pub fn contains_3d(&self, x: f64, y: f64, z: f64) -> bool {
        if !self.z_contains(z) {
            return false;
        }
        self.contains(x, y)
    }

    fn z_contains(&self, z: f64) -> bool {
        if let (Some(lo), Some(hi)) = (self.z_min, self.z_max) {
            if !z.is_finite() || z < lo - EPS || z > hi + EPS {
                return false;
            }
        }
        true
    }

    fn z_segment_overlaps(&self, za: f64, zb: f64) -> bool {
        if let (Some(lo), Some(hi)) = (self.z_min, self.z_max) {
            if !za.is_finite() || !zb.is_finite() {
                return false;
            }
            let seg_lo = za.min(zb);
            let seg_hi = za.max(zb);
            if seg_hi < lo - EPS || seg_lo > hi + EPS {
                return false;
            }
        }
        true
    }

    pub fn aabb_2d(&self) -> Option<([f64; 2], [f64; 2])> {
        polygon_aabb_2d(&self.polygon)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct MapNoGoZone {
    pub id: String,
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub polygon: Vec<[f64; 2]>,
}

impl MapNoGoZone {
    pub fn contains_3d(&self, x: f64, y: f64, z: f64) -> bool {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return false;
        }
        if x < self.min[0] - EPS
            || x > self.max[0] + EPS
            || y < self.min[1] - EPS
            || y > self.max[1] + EPS
            || z < self.min[2] - EPS
            || z > self.max[2] + EPS
        {
            return false;
        }
        if self.polygon.len() >= 3 {
            point_in_polygon(x, y, &self.polygon)
        } else {
            true
        }
    }

    pub fn segment_intersects_3d(&self, a: [f64; 3], b: [f64; 3]) -> bool {
        let mut t0 = 0.0_f64;
        let mut t1 = 1.0_f64;
        for axis in 0..3 {
            let lo = self.min[axis] - EPS;
            let hi = self.max[axis] + EPS;
            let d = b[axis] - a[axis];
            if d.abs() <= EPS {
                if a[axis] < lo || a[axis] > hi {
                    return false;
                }
            } else {
                let mut u0 = (lo - a[axis]) / d;
                let mut u1 = (hi - a[axis]) / d;
                if u0 > u1 {
                    std::mem::swap(&mut u0, &mut u1);
                }
                t0 = t0.max(u0);
                t1 = t1.min(u1);
                if t0 > t1 {
                    return false;
                }
            }
        }
        if self.polygon.len() < 3 {
            return true;
        }
        let pa = [a[0] + t0 * (b[0] - a[0]), a[1] + t0 * (b[1] - a[1])];
        let pb = [a[0] + t1 * (b[0] - a[0]), a[1] + t1 * (b[1] - a[1])];
        point_in_polygon(pa[0], pa[1], &self.polygon)
            || point_in_polygon(pb[0], pb[1], &self.polygon)
            || segment_intersects_polygon(pa, pb, &self.polygon)
    }

    fn as_metric_region(&self) -> LtMlsMetricRegion {
        LtMlsMetricRegion {
            min: LtMlsPoint {
                x: self.min[0],
                y: self.min[1],
                z: self.min[2],
            },
            max: LtMlsPoint {
                x: self.max[0],
                y: self.max[1],
                z: self.max[2],
            },
        }
    }
}

fn polygon_aabb_2d(poly: &[[f64; 2]]) -> Option<([f64; 2], [f64; 2])> {
    if poly.is_empty() {
        return None;
    }
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &[px, py] in poly {
        min_x = min_x.min(px);
        min_y = min_y.min(py);
        max_x = max_x.max(px);
        max_y = max_y.max(py);
    }
    if min_x.is_finite() && max_x.is_finite() && min_y.is_finite() && max_y.is_finite() {
        Some(([min_x, min_y], [max_x, max_y]))
    } else {
        None
    }
}

#[derive(Serialize, Deserialize)]
struct GeofenceFileDoc {
    revision: u64,
    zones: Vec<GeofenceZone>,
}

#[derive(Deserialize)]
struct MapNoGoRegionDoc {
    #[serde(default)]
    id: String,
    min: [f64; 3],
    max: [f64; 3],
    #[serde(default, alias = "points")]
    polygon: Option<Vec<[f64; 2]>>,
}

#[derive(Deserialize)]
struct MapNoGoDoc {
    schema: String,
    frame_id: String,
    regions: Vec<MapNoGoRegionDoc>,
}

pub fn load_map_no_go_zones(
    map_path: &Path,
    expected_frame: &str,
) -> Result<Option<Vec<MapNoGoZone>>, String> {
    let dir = match map_path.parent() {
        Some(d) if !d.as_os_str().is_empty() => d,
        _ => Path::new("."),
    };
    let no_go_path = dir.join("no_go.json");
    match fs::metadata(&no_go_path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(format!("stat no_go.json: {e}")),
        Ok(m) if !m.is_file() => return Err("no_go.json is not a regular file".to_owned()),
        Ok(_) => {}
    }
    let text = fs::read_to_string(&no_go_path).map_err(|e| format!("read no_go.json: {e}"))?;
    let doc: MapNoGoDoc =
        serde_json::from_str(&text).map_err(|e| format!("parse no_go.json: {e}"))?;
    let req_frame = if expected_frame.trim().is_empty() {
        "map"
    } else {
        expected_frame.trim()
    };
    if doc.schema != "lingtu.no_go.v1" || doc.frame_id != req_frame {
        return Err(format!(
            "no_go.json requires schema lingtu.no_go.v1 in frame {req_frame}"
        ));
    }
    let mut out = Vec::with_capacity(doc.regions.len());
    for (idx, r) in doc.regions.into_iter().enumerate() {
        if !(0..3).all(|i| r.min[i].is_finite() && r.max[i].is_finite() && r.min[i] < r.max[i]) {
            return Err("no_go.json region bounds must be finite with min < max".to_owned());
        }
        let polygon = match r.polygon {
            Some(pts) if !pts.is_empty() => {
                if pts.len() < 3 {
                    return Err("no_go.json polygon requires at least 3 vertices".to_owned());
                }
                if pts.iter().any(|p| !p[0].is_finite() || !p[1].is_finite()) {
                    return Err("no_go.json polygon vertices must be finite".to_owned());
                }
                pts
            }
            _ => Vec::new(),
        };
        let id = if r.id.trim().is_empty() {
            format!("no_go_{idx}")
        } else {
            r.id.trim().to_owned()
        };
        out.push(MapNoGoZone {
            id,
            min: r.min,
            max: r.max,
            polygon,
        });
    }
    Ok(Some(out))
}

pub struct GeofenceStore {
    zones: BTreeMap<String, GeofenceZone>,
    revision: u64,
    map_no_go: Vec<LtMlsMetricRegion>,
    map_no_go_zones: Vec<MapNoGoZone>,
    map_no_go_rev: u64,
    map_no_go_corrupt: bool,
    map_no_go_error: String,
    persist_path: Option<PathBuf>,
    corrupt_on_load: bool,
    recent_acks: VecDeque<(String, msg::GeofenceCommandAck)>,
}

impl GeofenceStore {
    pub fn new(persist_path: Option<PathBuf>) -> Self {
        let mut store = Self {
            zones: BTreeMap::new(),
            revision: 0,
            map_no_go: Vec::new(),
            map_no_go_zones: Vec::new(),
            map_no_go_rev: 0,
            map_no_go_corrupt: false,
            map_no_go_error: String::new(),
            persist_path,
            corrupt_on_load: false,
            recent_acks: VecDeque::new(),
        };
        store.load_if_exists();
        store
    }

    pub fn corrupt_on_load(&self) -> bool {
        self.corrupt_on_load
    }

    pub fn map_no_go_corrupt(&self) -> bool {
        self.map_no_go_corrupt
    }

    pub fn map_no_go_error(&self) -> &str {
        &self.map_no_go_error
    }

    pub fn set_map_no_go_corrupt(&mut self, err: String) {
        if !self.map_no_go_zones.is_empty() {
            self.map_no_go.clear();
            self.map_no_go_zones.clear();
            self.map_no_go_rev = self.map_no_go_rev.wrapping_add(1);
        }
        self.map_no_go_corrupt = true;
        self.map_no_go_error = err;
    }

    pub fn revision(&self) -> u64 {
        self.revision
    }

    pub fn no_go_revision(&self) -> u64 {
        self.revision.wrapping_add(self.map_no_go_rev)
    }

    pub fn set_map_no_go(&mut self, regions: Vec<LtMlsMetricRegion>) {
        let zones = regions
            .into_iter()
            .enumerate()
            .map(|(idx, r)| MapNoGoZone {
                id: format!("no_go_{idx}"),
                min: [r.min.x, r.min.y, r.min.z],
                max: [r.max.x, r.max.y, r.max.z],
                polygon: Vec::new(),
            })
            .collect();
        self.set_map_no_go_zones(zones);
    }

    pub fn set_map_no_go_zones(&mut self, zones: Vec<MapNoGoZone>) {
        self.map_no_go_corrupt = false;
        self.map_no_go_error.clear();
        if self.map_no_go_zones != zones {
            self.map_no_go = zones.iter().map(MapNoGoZone::as_metric_region).collect();
            self.map_no_go_zones = zones;
            self.map_no_go_rev = self.map_no_go_rev.wrapping_add(1);
        }
    }

    pub fn has_enabled_zones(&self) -> bool {
        self.zones.values().any(|z| z.enabled && z.polygon.len() >= 3)
            || !self.map_no_go_zones.is_empty()
    }

    pub fn summaries(&self) -> Vec<msg::GeofenceZoneSummary> {
        self.zones
            .values()
            .map(|z| msg::GeofenceZoneSummary {
                name: z.name.clone(),
                enabled: z.enabled,
                vertex_count: z.polygon.len() as u32,
            })
            .collect()
    }

    pub fn violated_zone(&self, x: f64, y: f64) -> Option<&str> {
        for z in self.zones.values() {
            if z.contains(x, y) {
                return Some(z.name.as_str());
            }
        }
        None
    }

    pub fn violated_zone_3d(&self, x: f64, y: f64, z: f64) -> Option<&str> {
        for zone in self.zones.values() {
            if zone.contains_3d(x, y, z) {
                return Some(zone.name.as_str());
            }
        }
        for zone in &self.map_no_go_zones {
            if zone.contains_3d(x, y, z) {
                return Some(zone.id.as_str());
            }
        }
        None
    }

    pub fn segment_violates(&self, a: [f64; 2], b: [f64; 2]) -> Option<&str> {
        for z in self.zones.values() {
            if !z.enabled || z.polygon.len() < 3 {
                continue;
            }
            if let Some((lo, hi)) = z.aabb_2d() {
                if a[0].max(b[0]) < lo[0] - EPS
                    || a[0].min(b[0]) > hi[0] + EPS
                    || a[1].max(b[1]) < lo[1] - EPS
                    || a[1].min(b[1]) > hi[1] + EPS
                {
                    continue;
                }
            }
            if z.contains(a[0], a[1])
                || z.contains(b[0], b[1])
                || segment_intersects_polygon(a, b, &z.polygon)
            {
                return Some(z.name.as_str());
            }
        }
        None
    }

    pub fn segment_violates_3d(&self, a: [f64; 3], b: [f64; 3]) -> Option<&str> {
        for z in self.zones.values() {
            if !z.enabled || z.polygon.len() < 3 || !z.z_segment_overlaps(a[2], b[2]) {
                continue;
            }
            if let Some((lo, hi)) = z.aabb_2d() {
                if a[0].max(b[0]) < lo[0] - EPS
                    || a[0].min(b[0]) > hi[0] + EPS
                    || a[1].max(b[1]) < lo[1] - EPS
                    || a[1].min(b[1]) > hi[1] + EPS
                {
                    continue;
                }
            }
            if z.contains(a[0], a[1])
                || z.contains(b[0], b[1])
                || segment_intersects_polygon([a[0], a[1]], [b[0], b[1]], &z.polygon)
            {
                return Some(z.name.as_str());
            }
        }
        for z in &self.map_no_go_zones {
            if z.segment_intersects_3d(a, b) {
                return Some(z.id.as_str());
            }
        }
        None
    }

    pub fn scan_no_go_boxes(&self) -> Vec<LtScanNoGoBox> {
        let mut boxes: Vec<LtScanNoGoBox> = self
            .zones
            .values()
            .filter(|z| z.enabled && z.polygon.len() >= 3)
            .filter_map(|z| {
                let (lo, hi) = z.aabb_2d()?;
                Some(LtScanNoGoBox {
                    min: [lo[0], lo[1], z.z_min.unwrap_or(-1e3)],
                    max: [hi[0], hi[1], z.z_max.unwrap_or(1e3)],
                })
            })
            .collect();
        boxes.extend(self.map_no_go.iter().map(|r| LtScanNoGoBox {
            min: [r.min.x, r.min.y, r.min.z],
            max: [r.max.x, r.max.y, r.max.z],
        }));
        boxes
    }

    pub fn mls_no_go_regions(&self) -> Vec<LtMlsMetricRegion> {
        let mut regions: Vec<LtMlsMetricRegion> = self
            .zones
            .values()
            .filter(|z| z.enabled && z.polygon.len() >= 3)
            .filter_map(|z| {
                let (lo, hi) = z.aabb_2d()?;
                Some(LtMlsMetricRegion {
                    min: LtMlsPoint {
                        x: lo[0],
                        y: lo[1],
                        z: z.z_min.unwrap_or(-1e3),
                    },
                    max: LtMlsPoint {
                        x: hi[0],
                        y: hi[1],
                        z: z.z_max.unwrap_or(1e3),
                    },
                })
            })
            .collect();
        regions.extend_from_slice(&self.map_no_go);
        regions
    }

    pub fn handle_command(&mut self, req: &msg::GeofenceCommandRequest) -> msg::GeofenceCommandAck {
        if !req.request_id.is_empty() {
            if let Some((_, cached)) = self
                .recent_acks
                .iter()
                .rev()
                .find(|(id, _)| id == &req.request_id)
            {
                return cached.clone();
            }
        }
        let name = req.name.trim();
        let (accepted, reason) = match req.action {
            enums::GeofenceAction::ADD => {
                if name.is_empty() {
                    (false, "empty_zone_name".to_owned())
                } else if req.polygon.len() < 3 {
                    (false, "polygon_requires_at_least_3_vertices".to_owned())
                } else if req
                    .polygon
                    .iter()
                    .any(|p| !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite())
                {
                    (false, "non_finite_polygon_vertex".to_owned())
                } else {
                    let polygon: Vec<[f64; 2]> =
                        req.polygon.iter().map(|p| [p.x, p.y]).collect();
                    let mut p_z_min = f64::INFINITY;
                    let mut p_z_max = f64::NEG_INFINITY;
                    let mut has_nonzero_z = false;
                    for p in &req.polygon {
                        p_z_min = p_z_min.min(p.z);
                        p_z_max = p_z_max.max(p.z);
                        if p.z.abs() > EPS {
                            has_nonzero_z = true;
                        }
                    }
                    let (z_min, z_max) = if has_nonzero_z && p_z_min.is_finite() && p_z_max.is_finite() {
                        if p_z_max - p_z_min > EPS {
                            (Some(p_z_min), Some(p_z_max))
                        } else {
                            (Some(p_z_min - 0.5), Some(p_z_max + 2.0))
                        }
                    } else {
                        (None, None)
                    };
                    let prev_zone = self.zones.insert(
                        name.to_owned(),
                        GeofenceZone {
                            name: name.to_owned(),
                            enabled: true,
                            polygon,
                            z_min,
                            z_max,
                        },
                    );
                    self.revision += 1;
                    if let Err(err) = self.save() {
                        self.revision -= 1;
                        if let Some(old) = prev_zone {
                            self.zones.insert(name.to_owned(), old);
                        } else {
                            self.zones.remove(name);
                        }
                        (false, format!("geofence_persist_failed:{err}"))
                    } else {
                        self.corrupt_on_load = false;
                        (true, "added".to_owned())
                    }
                }
            }
            enums::GeofenceAction::REMOVE => {
                if name.is_empty() {
                    (false, "empty_zone_name".to_owned())
                } else if let Some(removed) = self.zones.remove(name) {
                    self.revision += 1;
                    if let Err(err) = self.save() {
                        self.revision -= 1;
                        self.zones.insert(name.to_owned(), removed);
                        (false, format!("geofence_persist_failed:{err}"))
                    } else {
                        self.corrupt_on_load = false;
                        (true, "removed".to_owned())
                    }
                } else {
                    (false, "zone_not_found".to_owned())
                }
            }
            enums::GeofenceAction::CLEAR => {
                if !self.zones.is_empty() || self.corrupt_on_load {
                    let prev = std::mem::take(&mut self.zones);
                    self.revision += 1;
                    if let Err(err) = self.save() {
                        self.revision -= 1;
                        self.zones = prev;
                        (false, format!("geofence_persist_failed:{err}"))
                    } else {
                        self.corrupt_on_load = false;
                        (true, "cleared".to_owned())
                    }
                } else {
                    (true, "cleared".to_owned())
                }
            }
            enums::GeofenceAction::ENABLE => {
                if let Some(z) = self.zones.get_mut(name) {
                    let prev = z.enabled;
                    z.enabled = true;
                    self.revision += 1;
                    if let Err(err) = self.save() {
                        self.revision -= 1;
                        if let Some(z2) = self.zones.get_mut(name) {
                            z2.enabled = prev;
                        }
                        (false, format!("geofence_persist_failed:{err}"))
                    } else {
                        self.corrupt_on_load = false;
                        (true, "enabled".to_owned())
                    }
                } else {
                    (false, "zone_not_found".to_owned())
                }
            }
            enums::GeofenceAction::DISABLE => {
                if let Some(z) = self.zones.get_mut(name) {
                    let prev = z.enabled;
                    z.enabled = false;
                    self.revision += 1;
                    if let Err(err) = self.save() {
                        self.revision -= 1;
                        if let Some(z2) = self.zones.get_mut(name) {
                            z2.enabled = prev;
                        }
                        (false, format!("geofence_persist_failed:{err}"))
                    } else {
                        self.corrupt_on_load = false;
                        (true, "disabled".to_owned())
                    }
                } else {
                    (false, "zone_not_found".to_owned())
                }
            }
            enums::GeofenceAction::LIST => (true, "ok".to_owned()),
            _ => (false, "unknown_geofence_action".to_owned()),
        };

        let ack = msg::GeofenceCommandAck {
            header: now_header("map"),
            request_id: req.request_id.clone(),
            action: req.action,
            accepted,
            reason,
            revision: self.revision,
            zones: self.summaries(),
        };
        if !req.request_id.is_empty() {
            self.recent_acks
                .push_back((req.request_id.clone(), ack.clone()));
            if self.recent_acks.len() > 32 {
                self.recent_acks.pop_front();
            }
        }
        ack
    }

    fn load_if_exists(&mut self) {
        let Some(path) = self.persist_path.as_ref() else {
            return;
        };
        if !path.exists() {
            return;
        }
        let raw = match fs::read_to_string(path) {
            Ok(s) => s,
            Err(err) => {
                self.corrupt_on_load = true;
                eprintln!(
                    "geofence: failed to read persisted file {}: {err}",
                    path.display()
                );
                return;
            }
        };
        match serde_json::from_str::<GeofenceFileDoc>(&raw) {
            Ok(doc) => {
                self.revision = doc.revision;
                for z in doc.zones {
                    if !z.name.is_empty() && z.polygon.len() >= 3 {
                        self.zones.insert(z.name.clone(), z);
                    }
                }
            }
            Err(err) => {
                // Corrupt or power-loss truncated geofence file must fail closed, not fail open.
                self.corrupt_on_load = true;
                eprintln!(
                    "geofence: corrupt persisted file {} ({err}); failing closed until cleared/rewritten",
                    path.display()
                );
            }
        }
    }

    fn save(&self) -> Result<(), String> {
        let Some(path) = self.persist_path.as_ref() else {
            return Ok(());
        };
        write_geofence_file(path, self.revision, &self.zones)
    }
}

fn sync_parent_dir(path: &Path) {
    #[cfg(unix)]
    if let Some(parent) = path.parent() {
        if let Ok(dir) = File::open(parent) {
            let _ = dir.sync_all();
        }
    }
    #[cfg(not(unix))]
    let _ = path;
}

fn write_geofence_file(
    path: &Path,
    revision: u64,
    zones: &BTreeMap<String, GeofenceZone>,
) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).map_err(|e| format!("create_dir_all: {e}"))?;
    }
    let doc = GeofenceFileDoc {
        revision,
        zones: zones.values().cloned().collect(),
    };
    let text = serde_json::to_string_pretty(&doc).map_err(|e| format!("serialize: {e}"))?;
    let tmp = path.with_extension("json.tmp");
    {
        let mut f = File::create(&tmp).map_err(|e| format!("create tmp: {e}"))?;
        f.write_all(text.as_bytes())
            .map_err(|e| format!("write tmp: {e}"))?;
        f.sync_data().map_err(|e| format!("sync tmp: {e}"))?;
    }
    fs::rename(&tmp, path).map_err(|e| format!("rename: {e}"))?;
    sync_parent_dir(path);
    Ok(())
}

pub fn point_in_polygon(x: f64, y: f64, poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let [xi, yi] = poly[i];
        let [xj, yj] = poly[j];
        if point_on_segment([x, y], [xi, yi], [xj, yj]) {
            return true;
        }
        let intersects = ((yi > y) != (yj > y))
            && (x < (xj - xi) * (y - yi) / (yj - yi) + xi);
        if intersects {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn point_on_segment(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> bool {
    let cross = (p[0] - a[0]) * (b[1] - a[1]) - (p[1] - a[1]) * (b[0] - a[0]);
    if cross.abs() > EPS {
        return false;
    }
    let min_x = a[0].min(b[0]) - EPS;
    let max_x = a[0].max(b[0]) + EPS;
    let min_y = a[1].min(b[1]) - EPS;
    let max_y = a[1].max(b[1]) + EPS;
    p[0] >= min_x && p[0] <= max_x && p[1] >= min_y && p[1] <= max_y
}

fn orient(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn segments_intersect(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    if (o1 > EPS && o2 < -EPS || o1 < -EPS && o2 > EPS)
        && (o3 > EPS && o4 < -EPS || o3 < -EPS && o4 > EPS)
    {
        return true;
    }
    point_on_segment(c, a, b)
        || point_on_segment(d, a, b)
        || point_on_segment(a, c, d)
        || point_on_segment(b, c, d)
}

fn segment_intersects_polygon(a: [f64; 2], b: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    for i in 0..n {
        let j = (i + 1) % n;
        if segments_intersect(a, b, poly[i], poly[j]) {
            return true;
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polygon_containment_and_crud() {
        let mut store = GeofenceStore::new(None);
        let square = vec![
            msg::Point { x: 1.0, y: 1.0, z: 0.0 },
            msg::Point { x: 3.0, y: 1.0, z: 0.0 },
            msg::Point { x: 3.0, y: 3.0, z: 0.0 },
            msg::Point { x: 1.0, y: 3.0, z: 0.0 },
        ];
        let add = store.handle_command(&msg::GeofenceCommandRequest {
            request_id: "r1".into(),
            action: enums::GeofenceAction::ADD,
            name: "keepout".into(),
            polygon: square,
            ..Default::default()
        });
        assert!(add.accepted);
        assert_eq!(add.revision, 1);
        assert_eq!(store.violated_zone(2.0, 2.0), Some("keepout"));
        assert_eq!(store.violated_zone(0.0, 0.0), None);
        assert_eq!(store.segment_violates([0.0, 2.0], [4.0, 2.0]), Some("keepout"));

        let dis = store.handle_command(&msg::GeofenceCommandRequest {
            request_id: "r2".into(),
            action: enums::GeofenceAction::DISABLE,
            name: "keepout".into(),
            ..Default::default()
        });
        assert!(dis.accepted);
        assert_eq!(store.violated_zone(2.0, 2.0), None);

        let rm = store.handle_command(&msg::GeofenceCommandRequest {
            request_id: "r3".into(),
            action: enums::GeofenceAction::REMOVE,
            name: "keepout".into(),
            ..Default::default()
        });
        assert!(rm.accepted);
        assert!(rm.zones.is_empty());
    }

    #[test]
    fn duplicate_request_id_is_idempotent() {
        let mut store = GeofenceStore::new(None);
        let square = vec![
            msg::Point { x: 8.0, y: 8.0, z: 0.0 },
            msg::Point { x: 9.0, y: 8.0, z: 0.0 },
            msg::Point { x: 9.0, y: 9.0, z: 0.0 },
            msg::Point { x: 8.0, y: 9.0, z: 0.0 },
        ];
        let add = store.handle_command(&msg::GeofenceCommandRequest {
            request_id: "add-1".into(),
            action: enums::GeofenceAction::ADD,
            name: "zone_a".into(),
            polygon: square,
            ..Default::default()
        });
        assert!(add.accepted);
        assert_eq!(add.revision, 1);

        let rm_req = msg::GeofenceCommandRequest {
            request_id: "rm-1".into(),
            action: enums::GeofenceAction::REMOVE,
            name: "zone_a".into(),
            ..Default::default()
        };
        let first = store.handle_command(&rm_req);
        let retry = store.handle_command(&rm_req);
        for ack in [first, retry] {
            assert!(ack.accepted);
            assert_eq!(ack.reason, "removed");
            assert_eq!(ack.revision, 2);
            assert!(ack.zones.is_empty());
        }
    }

    #[test]
    fn map_no_go_polygon_respects_concave_shape_and_floor_z_bounds() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_geofence_poly_test_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let no_go_json = r#"{
            "schema": "lingtu.no_go.v1",
            "frame_id": "map",
            "regions": [{
                "id": "floor2_l_shape",
                "min": [0.0, 0.0, 2.5],
                "max": [4.0, 4.0, 5.0],
                "polygon": [[0.0, 0.0], [4.0, 0.0], [4.0, 1.0], [1.0, 1.0], [1.0, 4.0], [0.0, 4.0]]
            }]
        }"#;
        fs::write(dir.join("no_go.json"), no_go_json).unwrap();
        let zones = load_map_no_go_zones(&dir.join("map.pcd"), "map")
            .unwrap()
            .unwrap();
        assert_eq!(zones.len(), 1);
        assert_eq!(zones[0].polygon.len(), 6);

        let mut store = GeofenceStore::new(None);
        store.set_map_no_go_zones(zones);

        // Inside L-shape on floor 2 -> blocked.
        assert_eq!(store.violated_zone_3d(0.5, 3.0, 3.5), Some("floor2_l_shape"));
        // Inside AABB [0..4, 0..4] but in concave cutout outside polygon -> allowed.
        assert_eq!(store.violated_zone_3d(3.0, 3.0, 3.5), None);
        // Same (x, y) as polygon interior, but on floor 1 (z=0.5) -> allowed.
        assert_eq!(store.violated_zone_3d(0.5, 3.0, 0.5), None);
        // Segment across concave cutout staying outside polygon -> allowed.
        assert_eq!(store.segment_violates_3d([2.0, 2.0, 3.5], [3.5, 3.5, 3.5]), None);
        // Segment crossing arm of L-shape on floor 2 -> blocked.
        assert_eq!(
            store.segment_violates_3d([0.5, 2.5, 3.5], [2.5, 2.5, 3.5]),
            Some("floor2_l_shape")
        );
        // Same segment on floor 1 -> allowed.
        assert_eq!(store.segment_violates_3d([0.5, 2.5, 0.5], [2.5, 2.5, 0.5]), None);

        // GeofenceZone with non-zero Z binds finite Z bounds instead of [-1000, 1000].
        let add = store.handle_command(&msg::GeofenceCommandRequest {
            request_id: "z-poly-1".into(),
            action: enums::GeofenceAction::ADD,
            name: "floor2_zone".into(),
            polygon: vec![
                msg::Point { x: 10.0, y: 0.0, z: 3.5 },
                msg::Point { x: 12.0, y: 0.0, z: 3.5 },
                msg::Point { x: 12.0, y: 2.0, z: 3.5 },
            ],
            ..Default::default()
        });
        assert!(add.accepted);
        let boxes = store.scan_no_go_boxes();
        let f2 = boxes.iter().find(|b| (b.min[0] - 10.0).abs() < 1e-9).unwrap();
        assert!((f2.min[2] - 3.0).abs() < 1e-9);
        assert!((f2.max[2] - 5.5).abs() < 1e-9);
        assert_eq!(store.violated_zone_3d(11.0, 0.5, 0.5), None);
        assert_eq!(store.violated_zone_3d(11.0, 0.5, 3.8), Some("floor2_zone"));

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn corrupt_nogo_fails_closed() {
        let dir = std::env::temp_dir().join(format!("lingtu_nogo_corrupt_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let map_pcd = dir.join("map.pcd");
        assert!(load_map_no_go_zones(&map_pcd, "map").unwrap().is_none());

        fs::write(dir.join("no_go.json"), "{not-json").unwrap();
        assert!(load_map_no_go_zones(&map_pcd, "map").is_err());

        fs::write(
            dir.join("no_go.json"),
            r#"{"schema":"lingtu.no_go.v1","frame_id":"odom","regions":[]}"#,
        )
        .unwrap();
        assert!(load_map_no_go_zones(&map_pcd, "map").is_err());
        assert!(load_map_no_go_zones(&map_pcd, "odom").unwrap().is_some());

        let mut store = GeofenceStore::new(None);
        store.set_map_no_go_corrupt("bad".to_owned());
        assert!(store.map_no_go_corrupt());
        store.set_map_no_go_zones(Vec::new());
        assert!(!store.map_no_go_corrupt());
        let _ = fs::remove_dir_all(&dir);
    }
}
