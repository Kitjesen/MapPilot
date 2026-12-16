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
}

impl GeofenceZone {
    pub fn contains(&self, x: f64, y: f64) -> bool {
        if !self.enabled || self.polygon.len() < 3 {
            return false;
        }
        point_in_polygon(x, y, &self.polygon)
    }

    pub fn aabb_2d(&self) -> Option<([f64; 2], [f64; 2])> {
        if self.polygon.is_empty() {
            return None;
        }
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for &[px, py] in &self.polygon {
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
}

#[derive(Serialize, Deserialize)]
struct GeofenceFileDoc {
    revision: u64,
    zones: Vec<GeofenceZone>,
}

#[derive(Deserialize)]
struct MapNoGoRegionDoc {
    min: [f64; 3],
    max: [f64; 3],
}

#[derive(Deserialize)]
struct MapNoGoDoc {
    schema: String,
    frame_id: String,
    regions: Vec<MapNoGoRegionDoc>,
}

pub fn load_map_no_go_regions(map_path: &Path) -> Result<Vec<LtMlsMetricRegion>, String> {
    let dir = match map_path.parent() {
        Some(d) if !d.as_os_str().is_empty() => d,
        _ => Path::new("."),
    };
    let no_go_path = dir.join("no_go.json");
    if !no_go_path.is_file() {
        return Ok(Vec::new());
    }
    let text = fs::read_to_string(&no_go_path).map_err(|e| format!("read no_go.json: {e}"))?;
    let doc: MapNoGoDoc =
        serde_json::from_str(&text).map_err(|e| format!("parse no_go.json: {e}"))?;
    if doc.schema != "lingtu.no_go.v1" || doc.frame_id != "map" {
        return Err("no_go.json requires schema lingtu.no_go.v1 in frame map".to_owned());
    }
    let mut out = Vec::with_capacity(doc.regions.len());
    for r in doc.regions {
        if !(0..3).all(|i| r.min[i].is_finite() && r.max[i].is_finite() && r.min[i] < r.max[i]) {
            return Err("no_go.json region bounds must be finite with min < max".to_owned());
        }
        out.push(LtMlsMetricRegion {
            min: LtMlsPoint { x: r.min[0], y: r.min[1], z: r.min[2] },
            max: LtMlsPoint { x: r.max[0], y: r.max[1], z: r.max[2] },
        });
    }
    Ok(out)
}

pub struct GeofenceStore {
    zones: BTreeMap<String, GeofenceZone>,
    revision: u64,
    map_no_go: Vec<LtMlsMetricRegion>,
    map_no_go_rev: u64,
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
            map_no_go_rev: 0,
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

    pub fn revision(&self) -> u64 {
        self.revision
    }

    pub fn no_go_revision(&self) -> u64 {
        self.revision.wrapping_add(self.map_no_go_rev)
    }

    pub fn set_map_no_go(&mut self, regions: Vec<LtMlsMetricRegion>) {
        let same = self.map_no_go.len() == regions.len()
            && self.map_no_go.iter().zip(regions.iter()).all(|(a, b)| {
                a.min.x == b.min.x
                    && a.min.y == b.min.y
                    && a.min.z == b.min.z
                    && a.max.x == b.max.x
                    && a.max.y == b.max.y
                    && a.max.z == b.max.z
            });
        if !same {
            self.map_no_go = regions;
            self.map_no_go_rev = self.map_no_go_rev.wrapping_add(1);
        }
    }

    pub fn has_enabled_zones(&self) -> bool {
        self.zones.values().any(|z| z.enabled && z.polygon.len() >= 3)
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

    pub fn segment_violates(&self, a: [f64; 2], b: [f64; 2]) -> Option<&str> {
        for z in self.zones.values() {
            if !z.enabled || z.polygon.len() < 3 {
                continue;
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

    pub fn scan_no_go_boxes(&self) -> Vec<LtScanNoGoBox> {
        let mut boxes: Vec<LtScanNoGoBox> = self
            .zones
            .values()
            .filter(|z| z.enabled && z.polygon.len() >= 3)
            .filter_map(|z| {
                let (lo, hi) = z.aabb_2d()?;
                Some(LtScanNoGoBox {
                    min: [lo[0], lo[1], -1e3],
                    max: [hi[0], hi[1], 1e3],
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
                        z: -1e3,
                    },
                    max: LtMlsPoint {
                        x: hi[0],
                        y: hi[1],
                        z: 1e3,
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
                    .any(|p| !p.x.is_finite() || !p.y.is_finite())
                {
                    (false, "non_finite_polygon_vertex".to_owned())
                } else {
                    let polygon: Vec<[f64; 2]> =
                        req.polygon.iter().map(|p| [p.x, p.y]).collect();
                    let prev_zone = self.zones.insert(
                        name.to_owned(),
                        GeofenceZone {
                            name: name.to_owned(),
                            enabled: true,
                            polygon,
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
}
