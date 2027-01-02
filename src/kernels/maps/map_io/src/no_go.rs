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

#[inline(always)]
fn segment_2d_intersects_aabb(
    ax: f64,
    ay: f64,
    dx: f64,
    dy: f64,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
) -> bool {
    let mut enter = 0.0_f64;
    let mut leave = 1.0_f64;
    if dx == 0.0 {
        if ax < min_x || ax > max_x {
            return false;
        }
    } else {
        let mut first = (min_x - ax) / dx;
        let mut last = (max_x - ax) / dx;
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
    if dy == 0.0 {
        if ay < min_y || ay > max_y {
            return false;
        }
    } else {
        let mut first = (min_y - ay) / dy;
        let mut last = (max_y - ay) / dy;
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

#[inline(always)]
fn swept_2d_exact(
    region: &LtMapNoGoBox,
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    r: f64,
    radius2: f64,
) -> bool {
    let rx0 = region.min[0];
    let rx1 = region.max[0];
    let ry0 = region.min[1];
    let ry1 = region.max[1];

    // Exact AABB rejection on the 2D clipped segment without adding `r` to bounds.
    let (seg_min_x, seg_max_x) = if ax <= bx { (ax, bx) } else { (bx, ax) };
    if rx0 - seg_max_x > r || seg_min_x - rx1 > r {
        return false;
    }
    let (seg_min_y, seg_max_y) = if ay <= by { (ay, by) } else { (by, ay) };
    if ry0 - seg_max_y > r || seg_min_y - ry1 > r {
        return false;
    }

    let dx = bx - ax;
    let dy = by - ay;
    // Fast Minkowski-box rejection: any point within L2 distance `r` of `R` lies inside
    // `R` inflated by `r` in L_inf (1e-12 safety pad guards against 1-ULP boundary rounding).
    let r_pad = r + r * 1.0e-12 + 1.0e-15;
    if !segment_2d_intersects_aabb(ax, ay, dx, dy, rx0 - r_pad, rx1 + r_pad, ry0 - r_pad, ry1 + r_pad)
    {
        return false;
    }
    // Fast interior/arm acceptance: hitting the uninflated box or its flat side slabs is exact.
    if segment_2d_intersects_aabb(ax, ay, dx, dy, rx0, rx1, ry0, ry1) {
        return true;
    }

    for (px, py) in [(ax, ay), (bx, by)] {
        let ex = px - px.clamp(rx0, rx1);
        let ey = py - py.clamp(ry0, ry1);
        if ex * ex + ey * ey <= radius2 {
            return true;
        }
    }

    let length2 = dx * dx + dy * dy;
    let inv_len2 = if length2 > 0.0 { 1.0 / length2 } else { 0.0 };
    for x in [rx0, rx1] {
        let ux = x - ax;
        for y in [ry0, ry1] {
            let uy = y - ay;
            let t = if length2 > 0.0 {
                ((ux * dx + uy * dy) * inv_len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let ex = ux - t * dx;
            let ey = uy - t * dy;
            if ex * ex + ey * ey <= radius2 {
                return true;
            }
        }
    }
    false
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
    let r = radius.abs();
    let (seg_min_x, seg_max_x) = if from[0] <= to[0] {
        (from[0], to[0])
    } else {
        (to[0], from[0])
    };
    if region.min[0] - seg_max_x > r || seg_min_x - region.max[0] > r {
        return false;
    }
    let (seg_min_y, seg_max_y) = if from[1] <= to[1] {
        (from[1], to[1])
    } else {
        (to[1], from[1])
    };
    if region.min[1] - seg_max_y > r || seg_min_y - region.max[1] > r {
        return false;
    }

    let dz = to[2] - from[2];
    if dz == 0.0 {
        if from[2] + above < region.min[2] || from[2] - below > region.max[2] {
            return false;
        }
        return swept_2d_exact(region, from[0], from[1], to[0], to[1], r, radius * radius);
    }

    let mut enter = 0.0_f64;
    let mut leave = 1.0_f64;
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

    let dx = to[0] - from[0];
    let dy = to[1] - from[1];
    let ax = from[0] + enter * dx;
    let ay = from[1] + enter * dy;
    let bx = from[0] + leave * dx;
    let by = from[1] + leave * dy;
    swept_2d_exact(region, ax, ay, bx, by, r, radius * radius)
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
    if regions.is_empty() {
        return false;
    }
    let r = radius.abs();
    let radius2 = radius * radius;
    let r_pad = r + r * 1.0e-12 + 1.0e-15;
    let (seg_min_x, seg_max_x) = if from[0] <= to[0] {
        (from[0], to[0])
    } else {
        (to[0], from[0])
    };
    let (seg_min_y, seg_max_y) = if from[1] <= to[1] {
        (from[1], to[1])
    } else {
        (to[1], from[1])
    };
    let (seg_min_z, seg_max_z) = if from[2] <= to[2] {
        (from[2], to[2])
    } else {
        (to[2], from[2])
    };
    let z_lo = seg_min_z - below;
    let z_hi = seg_max_z + above;
    let dx = to[0] - from[0];
    let dy = to[1] - from[1];
    let dz = to[2] - from[2];

    if dz == 0.0 {
        // Hoist 2D reciprocals once for horizontal segments (the overwhelmingly common case).
        let inv_dx = if dx != 0.0 { 1.0 / dx } else { 0.0 };
        let inv_dy = if dy != 0.0 { 1.0 / dy } else { 0.0 };
        let length2 = dx * dx + dy * dy;
        let inv_len2 = if length2 > 0.0 { 1.0 / length2 } else { 0.0 };
        let ax = from[0];
        let ay = from[1];
        let bx = to[0];
        let by = to[1];
        for region in regions {
            if region.min[1] - seg_max_y > r
                || seg_min_y - region.max[1] > r
                || region.min[0] - seg_max_x > r
                || seg_min_x - region.max[0] > r
                || z_hi < region.min[2]
                || z_lo > region.max[2]
            {
                continue;
            }
            let rx0 = region.min[0];
            let rx1 = region.max[0];
            let ry0 = region.min[1];
            let ry1 = region.max[1];
            // Compute 2D slab interval against expanded box `[rx0 - r_pad, rx1 + r_pad] x ...`
            // using hoisted `inv_dx` / `inv_dy` (zero divisions per box).
            let mut enter = 0.0_f64;
            let mut leave = 1.0_f64;
            if dx != 0.0 {
                let mut t0 = (rx0 - r_pad - ax) * inv_dx;
                let mut t1 = (rx1 + r_pad - ax) * inv_dx;
                if t0 > t1 {
                    std::mem::swap(&mut t0, &mut t1);
                }
                enter = enter.max(t0);
                leave = leave.min(t1);
                if enter > leave {
                    continue;
                }
            }
            if dy != 0.0 {
                let mut t0 = (ry0 - r_pad - ay) * inv_dy;
                let mut t1 = (ry1 + r_pad - ay) * inv_dy;
                if t0 > t1 {
                    std::mem::swap(&mut t0, &mut t1);
                }
                enter = enter.max(t0);
                leave = leave.min(t1);
                if enter > leave {
                    continue;
                }
            }
            // Fast accept on uninflated box using hoisted reciprocals.
            let mut c_enter = 0.0_f64;
            let mut c_leave = 1.0_f64;
            let mut hit_core = true;
            if dx == 0.0 {
                if ax < rx0 || ax > rx1 {
                    hit_core = false;
                }
            } else {
                let mut t0 = (rx0 - ax) * inv_dx;
                let mut t1 = (rx1 - ax) * inv_dx;
                if t0 > t1 {
                    std::mem::swap(&mut t0, &mut t1);
                }
                c_enter = c_enter.max(t0);
                c_leave = c_leave.min(t1);
                if c_enter > c_leave {
                    hit_core = false;
                }
            }
            if hit_core {
                if dy == 0.0 {
                    if ay < ry0 || ay > ry1 {
                        hit_core = false;
                    }
                } else {
                    let mut t0 = (ry0 - ay) * inv_dy;
                    let mut t1 = (ry1 - ay) * inv_dy;
                    if t0 > t1 {
                        std::mem::swap(&mut t0, &mut t1);
                    }
                    c_enter = c_enter.max(t0);
                    c_leave = c_leave.min(t1);
                    if c_enter > c_leave {
                        hit_core = false;
                    }
                }
            }
            if hit_core {
                return true;
            }
            for (px, py) in [(ax, ay), (bx, by)] {
                let ex = px - px.clamp(rx0, rx1);
                let ey = py - py.clamp(ry0, ry1);
                if ex * ex + ey * ey <= radius2 {
                    return true;
                }
            }
            for x in [rx0, rx1] {
                let ux = x - ax;
                for y in [ry0, ry1] {
                    let uy = y - ay;
                    let t = if length2 > 0.0 {
                        ((ux * dx + uy * dy) * inv_len2).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let ex = ux - t * dx;
                    let ey = uy - t * dy;
                    if ex * ex + ey * ey <= radius2 {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    let inv_dz = 1.0 / dz;
    for region in regions {
        if region.min[1] - seg_max_y > r
            || seg_min_y - region.max[1] > r
            || region.min[0] - seg_max_x > r
            || seg_min_x - region.max[0] > r
            || z_hi < region.min[2]
            || z_lo > region.max[2]
        {
            continue;
        }
        let mut first = (region.min[2] - above - from[2]) * inv_dz;
        let mut last = (region.max[2] + below - from[2]) * inv_dz;
        if first > last {
            std::mem::swap(&mut first, &mut last);
        }
        let enter = 0.0_f64.max(first);
        let leave = 1.0_f64.min(last);
        if enter > leave {
            continue;
        }
        let ax = from[0] + enter * dx;
        let ay = from[1] + enter * dy;
        let bx = from[0] + leave * dx;
        let by = from[1] + leave * dy;
        if swept_2d_exact(region, ax, ay, bx, by, r, radius2) {
            return true;
        }
    }
    false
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
