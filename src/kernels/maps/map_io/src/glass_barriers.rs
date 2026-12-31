#![forbid(unsafe_code)]

//! Map-owned semantic glass layer (`glass.json`, schema `lingtu.glass.v1`).
//!
//! Stores confirmed transparent barriers alongside `map.pcd`, `no_go.json`, and
//! `stairs.json` without welding openable glass doors into static point clouds:
//! - `kind == "wall"`: fixed glass wall (permanent global + local non-traversable barrier).
//! - `kind == "door"`: openable glass door (default closed in local tracker, dynamically
//!   opened/closed via live camera verification when approaching the doorway).

use std::collections::HashSet;
use std::fs::{self, File};
use std::io::Write;
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};

use crate::common::{format_f64_json, json_escape_into, parse_json, MapError, MapResult};

pub const GLASS_BARRIERS_FILENAME: &str = "glass.json";
pub const GLASS_BARRIERS_SCHEMA: &str = "lingtu.glass.v1";
const MAX_GLASS_FILE_BYTES: u64 = 4 * 1024 * 1024;
static TMP_GLASS_SEQ: AtomicU64 = AtomicU64::new(1);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GlassBarrierKind {
    Wall,
    Door,
}

impl GlassBarrierKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Wall => "wall",
            Self::Door => "door",
        }
    }

    pub fn parse(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "wall" | "glass_wall" => Some(Self::Wall),
            "door" | "glass_door" => Some(Self::Door),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct GlassBarrierRecord {
    pub id: String,
    pub kind: GlassBarrierKind,
    pub p0: [f64; 2],
    pub p1: [f64; 2],
    pub z_min: f64,
    pub z_max: f64,
    pub source: String,
}

impl GlassBarrierRecord {
    /// Oriented 4-vertex XY footprint polygon and 3D AABB for converting a fixed
    /// glass wall into a planner/geofence no-go polygon without mutating `map.pcd`.
    pub fn footprint_polygon(&self, half_thickness_m: f64) -> Option<([f64; 3], [f64; 3], Vec<[f64; 2]>)> {
        let dx = self.p1[0] - self.p0[0];
        let dy = self.p1[1] - self.p0[1];
        let len = dx.hypot(dy);
        if !len.is_finite() || len < 0.10 || !half_thickness_m.is_finite() || half_thickness_m <= 0.0 {
            return None;
        }
        let nx = (-dy / len) * half_thickness_m;
        let ny = (dx / len) * half_thickness_m;
        let poly = vec![
            [self.p0[0] + nx, self.p0[1] + ny],
            [self.p1[0] + nx, self.p1[1] + ny],
            [self.p1[0] - nx, self.p1[1] - ny],
            [self.p0[0] - nx, self.p0[1] - ny],
        ];
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for &[x, y] in &poly {
            min_x = min_x.min(x);
            max_x = max_x.max(x);
            min_y = min_y.min(y);
            max_y = max_y.max(y);
        }
        Some((
            [min_x, min_y, self.z_min],
            [max_x, max_y, self.z_max],
            poly,
        ))
    }
}

pub fn validate_glass_barrier(b: &GlassBarrierRecord) -> MapResult<()> {
    if b.id.trim().is_empty() || b.id.len() > 128 {
        return Err(MapError::invalid_arg("glass barrier id must be non-empty"));
    }
    if ![b.p0[0], b.p0[1], b.p1[0], b.p1[1], b.z_min, b.z_max]
        .iter()
        .all(|v| v.is_finite())
    {
        return Err(MapError::invalid_arg("glass barrier coordinates must be finite"));
    }
    let len = (b.p1[0] - b.p0[0]).hypot(b.p1[1] - b.p0[1]);
    if !(0.10..=50.0).contains(&len) {
        return Err(MapError::invalid_arg("glass barrier horizontal length out of range"));
    }
    if b.z_max <= b.z_min || (b.z_max - b.z_min) > 10.0 {
        return Err(MapError::invalid_arg("glass barrier z bounds invalid"));
    }
    Ok(())
}

pub fn parse_glass_barriers_json_for_frame(
    text: &str,
    expected_frame: &str,
) -> MapResult<Vec<GlassBarrierRecord>> {
    let val = parse_json(text)?;
    let obj = val.as_object("glass document")?;
    let schema = obj
        .get("schema")
        .ok_or_else(|| MapError::invalid_arg("glass.json missing schema"))?
        .as_str("schema")?;
    if schema != GLASS_BARRIERS_SCHEMA {
        return Err(MapError::invalid_arg(format!(
            "glass.json requires schema {GLASS_BARRIERS_SCHEMA}"
        )));
    }
    let req_frame = if expected_frame.trim().is_empty() {
        "map"
    } else {
        expected_frame.trim()
    };
    let frame = obj
        .get("frame_id")
        .ok_or_else(|| MapError::invalid_arg("glass.json missing frame_id"))?
        .as_str("frame_id")?;
    if frame != req_frame {
        return Err(MapError::invalid_arg(format!(
            "glass.json frame_id '{frame}' does not match expected '{req_frame}'"
        )));
    }
    let arr = obj
        .get("barriers")
        .ok_or_else(|| MapError::invalid_arg("glass.json missing barriers"))?
        .as_array("barriers")?;
    let mut out = Vec::with_capacity(arr.len());
    let mut ids = HashSet::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        let entry = item.as_object("glass barrier")?;
        let id = match entry.get("id") {
            Some(v) => v.as_str("id")?.trim().to_owned(),
            None => format!("glass_{idx}"),
        };
        let kind_str = entry
            .get("kind")
            .ok_or_else(|| MapError::invalid_arg("glass barrier missing kind"))?
            .as_str("kind")?;
        let kind = GlassBarrierKind::parse(kind_str).ok_or_else(|| {
            MapError::invalid_arg(format!("unsupported glass barrier kind '{kind_str}'"))
        })?;
        let p0_arr = entry
            .get("p0")
            .ok_or_else(|| MapError::invalid_arg("glass barrier missing p0"))?
            .as_array("p0")?;
        let p1_arr = entry
            .get("p1")
            .ok_or_else(|| MapError::invalid_arg("glass barrier missing p1"))?
            .as_array("p1")?;
        if p0_arr.len() != 2 || p1_arr.len() != 2 {
            return Err(MapError::invalid_arg("glass barrier p0/p1 need two coordinates"));
        }
        let p0 = [p0_arr[0].as_f64("p0[0]")?, p0_arr[1].as_f64("p0[1]")?];
        let p1 = [p1_arr[0].as_f64("p1[0]")?, p1_arr[1].as_f64("p1[1]")?];
        let z_min = entry
            .get("z_min")
            .ok_or_else(|| MapError::invalid_arg("glass barrier missing z_min"))?
            .as_f64("z_min")?;
        let z_max = entry
            .get("z_max")
            .ok_or_else(|| MapError::invalid_arg("glass barrier missing z_max"))?
            .as_f64("z_max")?;
        let source = match entry.get("source") {
            Some(v) => v.as_str("source")?.trim().to_owned(),
            None => "manual".to_owned(),
        };
        let rec = GlassBarrierRecord {
            id,
            kind,
            p0,
            p1,
            z_min,
            z_max,
            source,
        };
        validate_glass_barrier(&rec)?;
        if !ids.insert(rec.id.clone()) {
            return Err(MapError::invalid_arg("duplicate glass barrier id"));
        }
        out.push(rec);
    }
    Ok(out)
}

pub fn serialize_glass_barriers_json_with_frame(
    barriers: &[GlassBarrierRecord],
    frame_id: &str,
) -> String {
    let frame = if frame_id.trim().is_empty() {
        "map"
    } else {
        frame_id.trim()
    };
    let mut out = String::with_capacity(128 + barriers.len() * 140);
    out.push_str("{\n  \"schema\": \"");
    out.push_str(GLASS_BARRIERS_SCHEMA);
    out.push_str("\",\n  \"frame_id\": ");
    json_escape_into(frame, &mut out);
    out.push_str(",\n  \"barriers\": [");
    for (idx, b) in barriers.iter().enumerate() {
        if idx > 0 {
            out.push(',');
        }
        out.push_str("\n    {\"id\": ");
        json_escape_into(&b.id, &mut out);
        out.push_str(", \"kind\": \"");
        out.push_str(b.kind.as_str());
        out.push_str("\", \"p0\": [");
        format_f64_json(b.p0[0], &mut out);
        out.push_str(", ");
        format_f64_json(b.p0[1], &mut out);
        out.push_str("], \"p1\": [");
        format_f64_json(b.p1[0], &mut out);
        out.push_str(", ");
        format_f64_json(b.p1[1], &mut out);
        out.push_str("], \"z_min\": ");
        format_f64_json(b.z_min, &mut out);
        out.push_str(", \"z_max\": ");
        format_f64_json(b.z_max, &mut out);
        out.push_str(", \"source\": ");
        json_escape_into(if b.source.is_empty() { "manual" } else { &b.source }, &mut out);
        out.push('}');
    }
    if !barriers.is_empty() {
        out.push_str("\n  ");
    }
    out.push_str("]\n}\n");
    out
}

pub fn read_glass_barriers_file(
    path: &Path,
    expected_frame: &str,
) -> Result<Option<Vec<GlassBarrierRecord>>, String> {
    let meta = match fs::metadata(path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(format!("stat glass.json: {e}")),
        Ok(m) => m,
    };
    if !meta.is_file() {
        return Err("glass.json is not a regular file".to_owned());
    }
    if meta.len() > MAX_GLASS_FILE_BYTES {
        return Err("glass.json exceeds size limit".to_owned());
    }
    let text = fs::read_to_string(path).map_err(|e| format!("read glass.json: {e}"))?;
    parse_glass_barriers_json_for_frame(&text, expected_frame)
        .map(Some)
        .map_err(|e| e.message)
}

pub fn write_glass_barriers_atomic(
    path: &Path,
    barriers: &[GlassBarrierRecord],
    frame_id: &str,
) -> Result<(), String> {
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    fs::create_dir_all(parent).map_err(|e| format!("create glass.json dir: {e}"))?;
    let text = serialize_glass_barriers_json_with_frame(barriers, frame_id);
    let seq = TMP_GLASS_SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp = parent.join(format!(".glass.json.tmp.{}.{seq}", std::process::id()));
    let mut f = File::create(&tmp).map_err(|e| format!("create temp glass.json: {e}"))?;
    f.write_all(text.as_bytes())
        .and_then(|_| f.sync_all())
        .map_err(|e| {
            let _ = fs::remove_file(&tmp);
            format!("write temp glass.json: {e}")
        })?;
    drop(f);
    #[cfg(windows)]
    if path.exists() {
        let _ = fs::remove_file(path);
    }
    fs::rename(&tmp, path).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        format!("commit glass.json: {e}")
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn glass_json_roundtrip_wall_and_door() {
        let records = vec![
            GlassBarrierRecord {
                id: "glass_0".into(),
                kind: GlassBarrierKind::Wall,
                p0: [1.52, -0.25],
                p1: [1.48, 0.68],
                z_min: 0.1,
                z_max: 1.8,
                source: "rgbd".into(),
            },
            GlassBarrierRecord {
                id: "glass_1".into(),
                kind: GlassBarrierKind::Door,
                p0: [3.0, 1.0],
                p1: [3.0, 2.0],
                z_min: 0.05,
                z_max: 2.0,
                source: "fused".into(),
            },
        ];
        let json = serialize_glass_barriers_json_with_frame(&records, "map");
        let parsed = parse_glass_barriers_json_for_frame(&json, "map").unwrap();
        assert_eq!(parsed, records);

        let (lo, hi, poly) = records[0].footprint_polygon(0.08).unwrap();
        assert_eq!(poly.len(), 4);
        assert!(lo[0] < 1.48 && hi[0] > 1.52);
        assert!((lo[2] - 0.1).abs() < 1e-9 && (hi[2] - 1.8).abs() < 1e-9);
    }

    #[test]
    fn glass_json_rejects_bad_schema_or_duplicate_id() {
        let bad = r#"{"schema":"wrong","frame_id":"map","barriers":[]}"#;
        assert!(parse_glass_barriers_json_for_frame(bad, "map").is_err());

        let dup = r#"{"schema":"lingtu.glass.v1","frame_id":"map","barriers":[
            {"id":"g1","kind":"wall","p0":[0,0],"p1":[1,0],"z_min":0,"z_max":1},
            {"id":"g1","kind":"door","p0":[2,0],"p1":[3,0],"z_min":0,"z_max":1}
        ]}"#;
        assert!(parse_glass_barriers_json_for_frame(dup, "map").is_err());
    }
}
