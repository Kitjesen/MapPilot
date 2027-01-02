//! Polygon geofence (no-go zone) management, persistence, and geometric queries.

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};

use lingtu_toponav::{LtTopoMetricRegion, LtTopoPoint};
use lingtu_nav_core::scan_grid::LtScanNoGoBox;
use lingtu_zenoh_bus::generated::{enums, messages as msg};
use serde::{Deserialize, Serialize};

use lingtu_nav_client::client::now_header;

use crate::navd::{sync_parent_dir, RequestIdCache};

const EPS: f64 = 1e-9;

fn prism_contains_3d(
    min_xy: [f64; 2],
    max_xy: [f64; 2],
    z_bounds: Option<(f64, f64)>,
    poly: &[[f64; 2]],
    p: [f64; 3],
) -> bool {
    if !p[0].is_finite() || !p[1].is_finite() {
        return false;
    }
    if let Some((zlo, zhi)) = z_bounds {
        if !p[2].is_finite() || p[2] < zlo - EPS || p[2] > zhi + EPS {
            return false;
        }
    }
    if p[0] < min_xy[0] - EPS
        || p[0] > max_xy[0] + EPS
        || p[1] < min_xy[1] - EPS
        || p[1] > max_xy[1] + EPS
    {
        return false;
    }
    poly.len() < 3 || point_in_polygon(p[0], p[1], poly)
}

fn prism_segment_intersects_3d(
    min_xy: [f64; 2],
    max_xy: [f64; 2],
    z_bounds: Option<(f64, f64)>,
    poly: &[[f64; 2]],
    a: [f64; 3],
    b: [f64; 3],
) -> bool {
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    for (axis, bounds) in [Some((min_xy[0], max_xy[0])), Some((min_xy[1], max_xy[1])), z_bounds]
        .into_iter()
        .enumerate()
    {
        let Some((lo, hi)) = bounds else { continue };
        if !a[axis].is_finite() || !b[axis].is_finite() {
            return false;
        }
        let (lo, hi, d) = (lo - EPS, hi + EPS, b[axis] - a[axis]);
        if d.abs() <= EPS {
            if a[axis] < lo || a[axis] > hi {
                return false;
            }
        } else {
            let (mut u0, mut u1) = ((lo - a[axis]) / d, (hi - a[axis]) / d);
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
    if poly.len() < 3 {
        return true;
    }
    let pa = [a[0] + t0 * (b[0] - a[0]), a[1] + t0 * (b[1] - a[1])];
    let pb = [a[0] + t1 * (b[0] - a[0]), a[1] + t1 * (b[1] - a[1])];
    point_in_polygon(pa[0], pa[1], poly)
        || point_in_polygon(pb[0], pb[1], poly)
        || segment_intersects_polygon(pa, pb, poly)
}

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
        self.enabled && self.polygon.len() >= 3
            && self.aabb_2d().is_some_and(|(lo, hi)| prism_contains_3d(lo, hi, None, &self.polygon, [x, y, 0.0]))
    }

    pub fn contains_3d(&self, x: f64, y: f64, z: f64) -> bool {
        self.enabled && self.polygon.len() >= 3
            && self.aabb_2d().is_some_and(|(lo, hi)| prism_contains_3d(lo, hi, self.z_min.zip(self.z_max), &self.polygon, [x, y, z]))
    }

    pub fn segment_intersects_3d(&self, a: [f64; 3], b: [f64; 3]) -> bool {
        self.enabled && self.polygon.len() >= 3
            && self.aabb_2d().is_some_and(|(lo, hi)| prism_segment_intersects_3d(lo, hi, self.z_min.zip(self.z_max), &self.polygon, a, b))
    }

    pub fn aabb_2d(&self) -> Option<([f64; 2], [f64; 2])> { polygon_aabb_2d(&self.polygon) }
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
        prism_contains_3d([self.min[0], self.min[1]], [self.max[0], self.max[1]], Some((self.min[2], self.max[2])), &self.polygon, [x, y, z])
    }

    pub fn segment_intersects_3d(&self, a: [f64; 3], b: [f64; 3]) -> bool {
        prism_segment_intersects_3d([self.min[0], self.min[1]], [self.max[0], self.max[1]], Some((self.min[2], self.max[2])), &self.polygon, a, b)
    }

    fn as_metric_region(&self) -> LtTopoMetricRegion {
        LtTopoMetricRegion {
            min: LtTopoPoint { x: self.min[0], y: self.min[1], z: self.min[2] },
            max: LtTopoPoint { x: self.max[0], y: self.max[1], z: self.max[2] },
        }
    }
}

fn polygon_aabb_2d(poly: &[[f64; 2]]) -> Option<([f64; 2], [f64; 2])> {
    if poly.is_empty() { return None; }
    let (mut min_x, mut min_y, mut max_x, mut max_y) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for &[px, py] in poly {
        min_x = min_x.min(px); min_y = min_y.min(py);
        max_x = max_x.max(px); max_y = max_y.max(py);
    }
    (min_x.is_finite() && max_x.is_finite() && min_y.is_finite() && max_y.is_finite())
        .then_some(([min_x, min_y], [max_x, max_y]))
}

#[derive(Serialize, Deserialize)]
struct GeofenceFileDoc { revision: u64, zones: Vec<GeofenceZone> }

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
struct MapNoGoDoc { schema: String, frame_id: String, regions: Vec<MapNoGoRegionDoc> }

pub fn load_map_no_go_zones(map_path: &Path, expected_frame: &str) -> Result<Option<Vec<MapNoGoZone>>, String> {
    let dir = map_path.parent().filter(|d| !d.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let no_go_path = dir.join("no_go.json");
    match fs::metadata(&no_go_path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(format!("stat no_go.json: {e}")),
        Ok(m) if !m.is_file() => return Err("no_go.json is not a regular file".to_owned()),
        Ok(_) => {}
    }
    let text = fs::read_to_string(&no_go_path).map_err(|e| format!("read no_go.json: {e}"))?;
    let doc: MapNoGoDoc = serde_json::from_str(&text).map_err(|e| format!("parse no_go.json: {e}"))?;
    let req_frame = if expected_frame.trim().is_empty() { "map" } else { expected_frame.trim() };
    if doc.schema != "lingtu.no_go.v1" || doc.frame_id != req_frame {
        return Err(format!("no_go.json requires schema lingtu.no_go.v1 in frame {req_frame}"));
    }
    let mut out = Vec::with_capacity(doc.regions.len());
    for (idx, r) in doc.regions.into_iter().enumerate() {
        if !(0..3).all(|i| r.min[i].is_finite() && r.max[i].is_finite() && r.min[i] < r.max[i]) {
            return Err("no_go.json region bounds must be finite with min < max".to_owned());
        }
        let polygon = match r.polygon {
            Some(pts) if !pts.is_empty() => {
                if pts.len() < 3 { return Err("no_go.json polygon requires at least 3 vertices".to_owned()); }
                if pts.iter().any(|p| !p[0].is_finite() || !p[1].is_finite()) {
                    return Err("no_go.json polygon vertices must be finite".to_owned());
                }
                pts
            }
            _ => Vec::new(),
        };
        let id = if r.id.trim().is_empty() { format!("no_go_{idx}") } else { r.id.trim().to_owned() };
        out.push(MapNoGoZone { id, min: r.min, max: r.max, polygon });
    }
    Ok(Some(out))
}

pub struct GeofenceStore {
    zones: BTreeMap<String, GeofenceZone>,
    revision: u64,
    map_no_go: Vec<LtTopoMetricRegion>,
    map_no_go_zones: Vec<MapNoGoZone>,
    map_no_go_rev: u64,
    map_no_go_corrupt: bool,
    persist_path: Option<PathBuf>,
    corrupt_on_load: bool,
    recent_acks: RequestIdCache<msg::GeofenceCommandAck>,
}

impl GeofenceStore {
    pub fn new(persist_path: Option<PathBuf>) -> Self {
        let mut store = Self {
            zones: BTreeMap::new(), revision: 0, map_no_go: Vec::new(), map_no_go_zones: Vec::new(),
            map_no_go_rev: 0, map_no_go_corrupt: false, persist_path, corrupt_on_load: false,
            recent_acks: RequestIdCache::new(32, 1.0),
        };
        store.load_if_exists();
        store
    }

    pub fn corrupt_on_load(&self) -> bool { self.corrupt_on_load }
    pub fn map_no_go_corrupt(&self) -> bool { self.map_no_go_corrupt }
    pub fn revision(&self) -> u64 { self.revision }
    pub fn no_go_revision(&self) -> u64 { self.revision.wrapping_add(self.map_no_go_rev) }

    pub fn set_map_no_go_corrupt(&mut self) {
        if !self.map_no_go_zones.is_empty() {
            self.map_no_go.clear();
            self.map_no_go_zones.clear();
            self.map_no_go_rev = self.map_no_go_rev.wrapping_add(1);
        }
        self.map_no_go_corrupt = true;
    }

    pub fn set_map_no_go_zones(&mut self, zones: Vec<MapNoGoZone>) {
        self.map_no_go_corrupt = false;
        if self.map_no_go_zones != zones {
            self.map_no_go = zones.iter().map(MapNoGoZone::as_metric_region).collect();
            self.map_no_go_zones = zones;
            self.map_no_go_rev = self.map_no_go_rev.wrapping_add(1);
        }
    }

    pub fn has_enabled_zones(&self) -> bool {
        self.zones.values().any(|z| z.enabled && z.polygon.len() >= 3) || !self.map_no_go_zones.is_empty()
    }

    pub fn summaries(&self) -> Vec<msg::GeofenceZoneSummary> {
        self.zones.values().map(|z| msg::GeofenceZoneSummary {
            name: z.name.clone(), enabled: z.enabled, vertex_count: z.polygon.len() as u32,
        }).collect()
    }

    pub fn violated_zone(&self, x: f64, y: f64) -> Option<&str> {
        self.zones.values().find(|z| z.contains(x, y)).map(|z| z.name.as_str())
    }

    pub fn violated_zone_3d(&self, x: f64, y: f64, z: f64) -> Option<&str> {
        self.zones.values().find(|zone| zone.contains_3d(x, y, z)).map(|zone| zone.name.as_str())
            .or_else(|| self.map_no_go_zones.iter().find(|zone| zone.contains_3d(x, y, z)).map(|zone| zone.id.as_str()))
    }

    pub fn segment_violates_3d(&self, a: [f64; 3], b: [f64; 3]) -> Option<&str> {
        self.zones.values().find(|z| z.segment_intersects_3d(a, b)).map(|z| z.name.as_str())
            .or_else(|| self.map_no_go_zones.iter().find(|z| z.segment_intersects_3d(a, b)).map(|z| z.id.as_str()))
    }

    fn enabled_zone_aabbs(&self) -> impl Iterator<Item = ([f64; 3], [f64; 3])> + '_ {
        self.zones.values().filter(|z| z.enabled && z.polygon.len() >= 3).filter_map(|z| {
            let (lo, hi) = z.aabb_2d()?;
            Some(([lo[0], lo[1], z.z_min.unwrap_or(-1e3)], [hi[0], hi[1], z.z_max.unwrap_or(1e3)]))
        })
    }

    pub fn scan_no_go_boxes(&self) -> Vec<LtScanNoGoBox> {
        self.enabled_zone_aabbs()
            .map(|(min, max)| LtScanNoGoBox { min, max })
            .chain(self.map_no_go.iter().map(|r| LtScanNoGoBox {
                min: [r.min.x, r.min.y, r.min.z], max: [r.max.x, r.max.y, r.max.z],
            }))
            .collect()
    }

    pub fn topo_no_go_regions(&self) -> Vec<LtTopoMetricRegion> {
        self.enabled_zone_aabbs()
            .map(|(min, max)| LtTopoMetricRegion {
                min: LtTopoPoint { x: min[0], y: min[1], z: min[2] },
                max: LtTopoPoint { x: max[0], y: max[1], z: max[2] },
            })
            .chain(self.map_no_go.iter().copied())
            .collect()
    }

    fn commit_persist(&mut self, ok_label: &str, rollback: impl FnOnce(&mut Self)) -> (bool, String) {
        self.revision += 1;
        if let Err(err) = self.save() {
            self.revision -= 1;
            rollback(self);
            (false, format!("geofence_persist_failed:{err}"))
        } else {
            self.corrupt_on_load = false;
            (true, ok_label.to_owned())
        }
    }

    pub fn handle_command(&mut self, req: &msg::GeofenceCommandRequest) -> msg::GeofenceCommandAck {
        if let Some(cached) = self.recent_acks.get(&req.request_id, 0.0) {
            return cached.clone();
        }
        let name = req.name.trim();
        let (accepted, reason) = match req.action {
            enums::GeofenceAction::ADD => {
                if name.is_empty() {
                    (false, "empty_zone_name".to_owned())
                } else if req.polygon.len() < 3 {
                    (false, "polygon_requires_at_least_3_vertices".to_owned())
                } else if req.polygon.iter().any(|p| !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite())) {
                    (false, "non_finite_polygon_vertex".to_owned())
                } else {
                    let polygon: Vec<[f64; 2]> = req.polygon.iter().map(|p| [p.x, p.y]).collect();
                    let (mut p_z_min, mut p_z_max, mut has_nz) = (f64::INFINITY, f64::NEG_INFINITY, false);
                    for p in &req.polygon {
                        p_z_min = p_z_min.min(p.z);
                        p_z_max = p_z_max.max(p.z);
                        has_nz |= p.z.abs() > EPS;
                    }
                    let (z_min, z_max) = if has_nz && p_z_min.is_finite() && p_z_max.is_finite() {
                        if p_z_max - p_z_min > EPS { (Some(p_z_min), Some(p_z_max)) } else { (Some(p_z_min - 0.5), Some(p_z_max + 2.0)) }
                    } else {
                        (None, None)
                    };
                    let prev_zone = self.zones.insert(name.to_owned(), GeofenceZone {
                        name: name.to_owned(), enabled: true, polygon, z_min, z_max,
                    });
                    self.commit_persist("added", |s| {
                        if let Some(old) = prev_zone { s.zones.insert(name.to_owned(), old); } else { s.zones.remove(name); }
                    })
                }
            }
            enums::GeofenceAction::REMOVE => {
                if name.is_empty() { (false, "empty_zone_name".to_owned()) }
                else if let Some(removed) = self.zones.remove(name) {
                    self.commit_persist("removed", |s| { s.zones.insert(name.to_owned(), removed); })
                } else { (false, "zone_not_found".to_owned()) }
            }
            enums::GeofenceAction::CLEAR => {
                if !self.zones.is_empty() || self.corrupt_on_load {
                    let prev = std::mem::take(&mut self.zones);
                    self.commit_persist("cleared", |s| s.zones = prev)
                } else { (true, "cleared".to_owned()) }
            }
            enums::GeofenceAction::ENABLE | enums::GeofenceAction::DISABLE => {
                let enable = req.action == enums::GeofenceAction::ENABLE;
                if let Some(z) = self.zones.get_mut(name) {
                    let prev = z.enabled;
                    z.enabled = enable;
                    self.commit_persist(if enable { "enabled" } else { "disabled" }, |s| {
                        if let Some(z2) = s.zones.get_mut(name) { z2.enabled = prev; }
                    })
                } else { (false, "zone_not_found".to_owned()) }
            }
            enums::GeofenceAction::LIST => (true, "ok".to_owned()),
            _ => (false, "unknown_geofence_action".to_owned()),
        };

        let ack = msg::GeofenceCommandAck {
            header: now_header("map"), request_id: req.request_id.clone(), action: req.action,
            accepted, reason, revision: self.revision, zones: self.summaries(),
        };
        self.recent_acks.insert(req.request_id.clone(), ack.clone(), 0.0);
        ack
    }

    fn load_if_exists(&mut self) {
        let Some(path) = self.persist_path.as_ref().filter(|p| p.exists()) else { return };
        let raw = match fs::read_to_string(path) {
            Ok(s) => s,
            Err(err) => {
                self.corrupt_on_load = true;
                eprintln!("geofence: failed to read persisted file {}: {err}", path.display());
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
                self.corrupt_on_load = true;
                eprintln!("geofence: corrupt persisted file {} ({err}); failing closed until cleared/rewritten", path.display());
            }
        }
    }

    fn save(&self) -> Result<(), String> {
        let Some(path) = self.persist_path.as_ref() else { return Ok(()) };
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).map_err(|e| format!("create_dir_all: {e}"))?;
        }
        let doc = GeofenceFileDoc { revision: self.revision, zones: self.zones.values().cloned().collect() };
        let text = serde_json::to_string_pretty(&doc).map_err(|e| format!("serialize: {e}"))?;
        let tmp = path.with_extension("json.tmp");
        {
            let mut f = File::create(&tmp).map_err(|e| format!("create tmp: {e}"))?;
            f.write_all(text.as_bytes()).map_err(|e| format!("write tmp: {e}"))?;
            f.sync_data().map_err(|e| format!("sync tmp: {e}"))?;
        }
        fs::rename(&tmp, path).map_err(|e| format!("rename: {e}"))?;
        sync_parent_dir(path);
        Ok(())
    }
}

pub fn point_in_polygon(x: f64, y: f64, poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    if n < 3 { return false; }
    let (mut inside, mut j) = (false, n - 1);
    for i in 0..n {
        let ([xi, yi], [xj, yj]) = (poly[i], poly[j]);
        if point_on_segment([x, y], [xi, yi], [xj, yj]) { return true; }
        if ((yi > y) != (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn point_on_segment(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> bool {
    ((p[0] - a[0]) * (b[1] - a[1]) - (p[1] - a[1]) * (b[0] - a[0])).abs() <= EPS
        && p[0] >= a[0].min(b[0]) - EPS && p[0] <= a[0].max(b[0]) + EPS
        && p[1] >= a[1].min(b[1]) - EPS && p[1] <= a[1].max(b[1]) + EPS
}

fn orient(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn segments_intersect(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let (o1, o2, o3, o4) = (orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b));
    ((o1 > EPS && o2 < -EPS || o1 < -EPS && o2 > EPS) && (o3 > EPS && o4 < -EPS || o3 < -EPS && o4 > EPS))
        || point_on_segment(c, a, b) || point_on_segment(d, a, b)
        || point_on_segment(a, c, d) || point_on_segment(b, c, d)
}

fn segment_intersects_polygon(a: [f64; 2], b: [f64; 2], poly: &[[f64; 2]]) -> bool {
    (0..poly.len()).any(|i| segments_intersect(a, b, poly[i], poly[(i + 1) % poly.len()]))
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
        assert_eq!(store.segment_violates_3d([0.0, 2.0, 0.0], [4.0, 2.0, 0.0]), Some("keepout"));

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
        store.set_map_no_go_corrupt();
        assert!(store.map_no_go_corrupt());
        store.set_map_no_go_zones(Vec::new());
        assert!(!store.map_no_go_corrupt());
        let _ = fs::remove_dir_all(&dir);
    }
}
