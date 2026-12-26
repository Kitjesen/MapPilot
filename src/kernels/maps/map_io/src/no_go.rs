#![forbid(unsafe_code)]

use std::collections::HashSet;

use crate::common::{format_f64_json, json_escape_into, parse_json, MapError, MapResult};

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapNoGoBox {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

#[derive(Clone, Debug, PartialEq)]
pub struct NoGoRegion {
    pub id: String,
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub label: String,
    pub kind: String,
    pub polygon: Vec<[f64; 2]>,
}

#[inline]
pub fn intersects_aabb(region: &LtMapNoGoBox, min: [f64; 3], max: [f64; 3]) -> bool {
    for axis in 0..3 {
        if max[axis] < region.min[axis] || min[axis] > region.max[axis] {
            return false;
        }
    }
    true
}

#[inline]
pub fn segment_intersects(
    region: &LtMapNoGoBox,
    from: [f64; 3],
    to: [f64; 3],
    margin: [f64; 3],
) -> bool {
    let mut enter = 0.0_f64;
    let mut leave = 1.0_f64;
    for axis in 0..3 {
        let minimum = region.min[axis] - margin[axis];
        let maximum = region.max[axis] + margin[axis];
        let delta = to[axis] - from[axis];
        if delta == 0.0 {
            if from[axis] < minimum || from[axis] > maximum {
                return false;
            }
            continue;
        }
        let mut first = (minimum - from[axis]) / delta;
        let mut last = (maximum - from[axis]) / delta;
        if first > last {
            std::mem::swap(&mut first, &mut last);
        }
        if first > enter {
            enter = first;
        }
        if last < leave {
            leave = last;
        }
        if enter > leave {
            return false;
        }
    }
    true
}

#[inline]
pub fn swept_cylinder_intersects(
    region: &LtMapNoGoBox,
    from: [f64; 3],
    to: [f64; 3],
    radius: f64,
    below: f64,
    above: f64,
) -> bool {
    let mut enter = 0.0_f64;
    let mut leave = 1.0_f64;
    let dz = to[2] - from[2];
    if dz == 0.0 {
        if from[2] + above < region.min[2] || from[2] - below > region.max[2] {
            return false;
        }
    } else {
        let mut first = (region.min[2] - above - from[2]) / dz;
        let mut last = (region.max[2] + below - from[2]) / dz;
        if first > last {
            std::mem::swap(&mut first, &mut last);
        }
        enter = enter.max(first);
        leave = leave.min(last);
        if enter > leave {
            return false;
        }
    }

    let a = [
        from[0] + enter * (to[0] - from[0]),
        from[1] + enter * (to[1] - from[1]),
        0.0,
    ];
    let b = [
        from[0] + leave * (to[0] - from[0]),
        from[1] + leave * (to[1] - from[1]),
        0.0,
    ];
    let flat = LtMapNoGoBox {
        min: [region.min[0], region.min[1], -1.0],
        max: [region.max[0], region.max[1], 1.0],
    };
    if segment_intersects(&flat, a, b, [0.0; 3]) {
        return true;
    }

    let radius2 = radius * radius;
    for p in [a, b] {
        let dx = p[0] - p[0].clamp(region.min[0], region.max[0]);
        let dy = p[1] - p[1].clamp(region.min[1], region.max[1]);
        if dx * dx + dy * dy <= radius2 {
            return true;
        }
    }

    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let length2 = dx * dx + dy * dy;
    for x in [region.min[0], region.max[0]] {
        for y in [region.min[1], region.max[1]] {
            let t = if length2 > 0.0 {
                (((x - a[0]) * dx + (y - a[1]) * dy) / length2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let ex = x - a[0] - t * dx;
            let ey = y - a[1] - t * dy;
            if ex * ex + ey * ey <= radius2 {
                return true;
            }
        }
    }
    false
}

#[inline]
pub fn any_swept_cylinder_intersects(
    regions: &[LtMapNoGoBox],
    from: [f64; 3],
    to: [f64; 3],
    radius: f64,
    below: f64,
    above: f64,
) -> bool {
    regions
        .iter()
        .any(|r| swept_cylinder_intersects(r, from, to, radius, below, above))
}

pub fn validate_no_go_polygon(polygon: &[[f64; 2]]) -> MapResult<()> {
    if polygon.is_empty() {
        return Ok(());
    }
    if polygon.len() < 3 || polygon.len() > 128 {
        return Err(MapError::invalid_arg(
            "no-go polygon must have between 3 and 128 vertices",
        ));
    }
    for &[x, y] in polygon {
        if !x.is_finite() || !y.is_finite() {
            return Err(MapError::invalid_arg(
                "no-go polygon vertices must be finite",
            ));
        }
    }
    Ok(())
}

pub fn validate_no_go_region(
    id: &str,
    label: &str,
    kind: &str,
    min: [f64; 3],
    max: [f64; 3],
) -> MapResult<()> {
    if label.len() > 512 || (kind != "no_go" && kind != "glass") {
        return Err(MapError::invalid_arg("invalid region label or kind"));
    }
    if id.is_empty()
        || id.len() > 128
        || !id
            .bytes()
            .all(|ch| ch.is_ascii_alphanumeric() || ch == b'_' || ch == b'-')
    {
        return Err(MapError::invalid_arg(
            "region id must use letters, digits, '_' or '-'",
        ));
    }
    for axis in 0..3 {
        if !min[axis].is_finite() || !max[axis].is_finite() || min[axis] >= max[axis] {
            return Err(MapError::invalid_arg(
                "no-go bounds must be finite with min below max on every axis",
            ));
        }
    }
    Ok(())
}

pub fn parse_no_go_regions_json(text: &str) -> MapResult<Vec<NoGoRegion>> {
    parse_no_go_regions_json_for_frame(text, "map")
}

pub fn parse_no_go_regions_json_for_frame(
    text: &str,
    expected_frame_id: &str,
) -> MapResult<Vec<NoGoRegion>> {
    let expected = if expected_frame_id.is_empty() {
        "map"
    } else {
        expected_frame_id
    };
    let doc = parse_json(text)?;
    let obj = doc.as_object("no-go document")?;
    let schema = obj
        .get("schema")
        .ok_or_else(|| MapError::invalid_arg("no-go document missing schema"))?
        .as_str("schema")?;
    let frame_id = obj
        .get("frame_id")
        .ok_or_else(|| MapError::invalid_arg("no-go document missing frame_id"))?
        .as_str("frame_id")?;
    if schema != "lingtu.no_go.v1" || frame_id != expected {
        return Err(MapError::invalid_arg(format!(
            "no-go document requires lingtu.no_go.v1 in frame {expected}"
        )));
    }
    let arr = obj
        .get("regions")
        .ok_or_else(|| MapError::invalid_arg("no-go document missing regions"))?
        .as_array("regions")?;
    let mut regions = Vec::with_capacity(arr.len());
    let mut ids = HashSet::with_capacity(arr.len());
    for item in arr {
        let entry = item.as_object("region")?;
        let id = entry
            .get("id")
            .ok_or_else(|| MapError::invalid_arg("region missing id"))?
            .as_str("region id")?
            .to_string();
        let label = match entry.get("label") {
            Some(v) => v.as_str("label")?.to_string(),
            None => String::new(),
        };
        let kind = match entry.get("kind") {
            Some(v) => v.as_str("kind")?.to_string(),
            None => "no_go".to_string(),
        };
        let mut min = [0.0_f64; 3];
        let mut max = [0.0_f64; 3];
        for (field, dst) in [("min", &mut min), ("max", &mut max)] {
            let vals = entry
                .get(field)
                .ok_or_else(|| MapError::invalid_arg(format!("no-go missing {field}")))?
                .as_array(field)?;
            if vals.len() != 3 {
                return Err(MapError::invalid_arg(
                    "no-go coordinates need three values",
                ));
            }
            for axis in 0..3 {
                dst[axis] = vals[axis].as_f64("no-go coordinate")?;
            }
        }
        let polygon = match entry.get("polygon").or_else(|| entry.get("points")) {
            Some(v) => {
                let pts = v.as_array("polygon")?;
                let mut poly = Vec::with_capacity(pts.len());
                for pt in pts {
                    let pair = match pt.as_array("polygon vertex") {
                        Ok(coords) if coords.len() >= 2 => [
                            coords[0].as_f64("polygon vertex x")?,
                            coords[1].as_f64("polygon vertex y")?,
                        ],
                        Ok(_) => {
                            return Err(MapError::invalid_arg(
                                "no-go polygon vertex needs at least two coordinates",
                            ));
                        }
                        Err(_) => {
                            let pobj = pt.as_object("polygon vertex")?;
                            let x = pobj
                                .get("x")
                                .ok_or_else(|| MapError::invalid_arg("polygon vertex missing x"))?
                                .as_f64("polygon vertex x")?;
                            let y = pobj
                                .get("y")
                                .ok_or_else(|| MapError::invalid_arg("polygon vertex missing y"))?
                                .as_f64("polygon vertex y")?;
                            [x, y]
                        }
                    };
                    poly.push(pair);
                }
                poly
            }
            None => Vec::new(),
        };
        validate_no_go_region(&id, &label, &kind, min, max)?;
        validate_no_go_polygon(&polygon)?;
        if !ids.insert(id.clone()) {
            return Err(MapError::invalid_arg("duplicate no-go region id"));
        }
        regions.push(NoGoRegion {
            id,
            min,
            max,
            label,
            kind,
            polygon,
        });
    }
    Ok(regions)
}

pub fn serialize_no_go_regions_json(regions: &[NoGoRegion]) -> String {
    serialize_no_go_regions_json_with_frame(regions, "map")
}

pub fn serialize_no_go_regions_json_with_frame(regions: &[NoGoRegion], frame_id: &str) -> String {
    let frame = if frame_id.is_empty() { "map" } else { frame_id };
    let mut out = String::with_capacity(64 + regions.len() * 128);
    out.push_str("{\"schema\":\"lingtu.no_go.v1\",\"frame_id\":");
    json_escape_into(frame, &mut out);
    out.push_str(",\"regions\":[");
    for (i, region) in regions.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str("{\"id\":");
        json_escape_into(&region.id, &mut out);
        out.push_str(",\"label\":");
        json_escape_into(&region.label, &mut out);
        out.push_str(",\"kind\":");
        json_escape_into(&region.kind, &mut out);
        out.push_str(",\"min\":[");
        for axis in 0..3 {
            if axis > 0 {
                out.push(',');
            }
            format_f64_json(region.min[axis], &mut out);
        }
        out.push_str("],\"max\":[");
        for axis in 0..3 {
            if axis > 0 {
                out.push(',');
            }
            format_f64_json(region.max[axis], &mut out);
        }
        out.push(']');
        if !region.polygon.is_empty() {
            out.push_str(",\"polygon\":[");
            for (vi, &[px, py]) in region.polygon.iter().enumerate() {
                if vi > 0 {
                    out.push(',');
                }
                out.push('[');
                format_f64_json(px, &mut out);
                out.push(',');
                format_f64_json(py, &mut out);
                out.push(']');
            }
            out.push(']');
        }
        out.push('}');
    }
    out.push_str("]}");
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    // Verifies frame-matched serialization/parsing and rejection of mismatched frames.
    #[test]
    fn no_go_frame_roundtrip() {
        let regions = vec![NoGoRegion {
            id: "z_odom".into(),
            min: [0.0, 0.0, -0.5],
            max: [1.0, 1.0, 1.5],
            label: "Ramp".into(),
            kind: "no_go".into(),
            polygon: Vec::new(),
        }];
        let json = serialize_no_go_regions_json_with_frame(&regions, "odom");
        let parsed = parse_no_go_regions_json_for_frame(&json, "odom").expect("odom parse");
        assert_eq!(parsed, regions);
        assert!(parse_no_go_regions_json(&json).is_err());
        assert!(parse_no_go_regions_json_for_frame(&json, "map").is_err());
    }
}
