#![forbid(unsafe_code)]

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use lingtu_map_io::common::{
    format_f64_json, json_escape_into, parse_json, JsonVal, LtMapBounds, LtMapPointXyz, MapError,
    MapResult,
};

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapStairSurface {
    pub s_min: f64,
    pub s_max: f64,
    pub lateral_min: f64,
    pub lateral_max: f64,
    pub surface_z: f64,
    pub observed_points: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapStairRecognitionOptions {
    pub resolution_m: f64,
    pub height_tolerance_m: f64,
    pub min_tread_depth_m: f64,
    pub min_width_m: f64,
    pub min_rise_m: f64,
    pub max_rise_m: f64,
}

impl Default for LtMapStairRecognitionOptions {
    fn default() -> Self {
        Self {
            resolution_m: 0.05,
            height_tolerance_m: 0.025,
            min_tread_depth_m: 0.12,
            min_width_m: 0.30,
            min_rise_m: 0.06,
            max_rise_m: 0.30,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapStairGeometryHeader {
    pub recognized: u8,
    pub _pad: [u8; 3],
    pub origin: LtMapPointXyz,
    pub lower: LtMapPointXyz,
    pub upper: LtMapPointXyz,
    pub axis_x: f64,
    pub axis_y: f64,
    pub width_m: f64,
    pub mean_rise_m: f64,
    pub mean_run_m: f64,
    pub surface_count: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct StairGeometry {
    pub recognized: bool,
    pub reason: String,
    pub origin: LtMapPointXyz,
    pub axis_x: f64,
    pub axis_y: f64,
    pub lower: LtMapPointXyz,
    pub upper: LtMapPointXyz,
    pub surfaces: Vec<LtMapStairSurface>,
    pub width_m: f64,
    pub mean_rise_m: f64,
    pub mean_run_m: f64,
}

impl Default for StairGeometry {
    fn default() -> Self {
        Self {
            recognized: false,
            reason: "insufficient_geometry".to_string(),
            origin: LtMapPointXyz::default(),
            axis_x: 1.0,
            axis_y: 0.0,
            lower: LtMapPointXyz::default(),
            upper: LtMapPointXyz::default(),
            surfaces: Vec::new(),
            width_m: 0.0,
            mean_rise_m: 0.0,
            mean_run_m: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StairPoint {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct StairAnnotation {
    pub id: String,
    pub name: String,
    pub frame_id: String,
    pub content_epoch: i64,
    pub minimum: StairPoint,
    pub maximum: StairPoint,
    pub lower: StairPoint,
    pub upper: StairPoint,
    pub geometry: StairGeometry,
}

#[derive(Clone, Copy, Debug, Default)]
struct Sample {
    s: f64,
    t: f64,
    z: f64,
}

#[derive(Clone, Debug)]
struct SurfaceCell {
    cell: (i32, i32),
    mean: Sample,
    s_min: f64,
    s_max: f64,
    t_min: f64,
    t_max: f64,
    count: usize,
    horizontal: bool,
    visited: bool,
}

#[inline]
fn point_finite(p: LtMapPointXyz) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

fn median_height(nodes: &[SurfaceCell], indices: &[usize]) -> f64 {
    let mut heights: Vec<f64> = indices.iter().map(|&i| nodes[i].mean.z).collect();
    let mid = heights.len() / 2;
    let (_, median, _) = heights.select_nth_unstable_by(mid, f64::total_cmp);
    *median
}

fn is_horizontal(nodes: &[SurfaceCell], input: &[usize], tolerance: f64) -> bool {
    if input.len() < 5 {
        return false;
    }
    let height = median_height(nodes, input);
    let mut neighbors = Vec::with_capacity(input.len());
    for &idx in input {
        if (nodes[idx].mean.z - height).abs() <= 0.5 * tolerance {
            neighbors.push(idx);
        }
    }
    if neighbors.len() < 5 {
        return false;
    }
    let n = neighbors.len() as f64;
    let mut mean_s = 0.0;
    let mut mean_t = 0.0;
    let mut mean_z = 0.0;
    for &idx in &neighbors {
        mean_s += nodes[idx].mean.s;
        mean_t += nodes[idx].mean.t;
        mean_z += nodes[idx].mean.z;
    }
    mean_s /= n;
    mean_t /= n;
    mean_z /= n;

    let mut ss = 0.0;
    let mut tt = 0.0;
    let mut st = 0.0;
    let mut sz = 0.0;
    let mut tz = 0.0;
    for &idx in &neighbors {
        let s = nodes[idx].mean.s - mean_s;
        let t = nodes[idx].mean.t - mean_t;
        let z = nodes[idx].mean.z - mean_z;
        ss += s * s;
        tt += t * t;
        st += s * t;
        sz += s * z;
        tz += t * z;
    }
    let determinant = ss * tt - st * st;
    if determinant <= 1e-12 {
        return false;
    }
    let a = (sz * tt - tz * st) / determinant;
    let b = (tz * ss - sz * st) / determinant;
    if a.hypot(b) > 0.12 {
        return false;
    }
    let mut residual = 0.0;
    for &idx in &neighbors {
        let dz = nodes[idx].mean.z
            - mean_z
            - a * (nodes[idx].mean.s - mean_s)
            - b * (nodes[idx].mean.t - mean_t);
        residual += dz * dz;
    }
    (residual / n).sqrt() <= tolerance
}

#[inline]
pub fn stair_surface_contains(
    surface: &LtMapStairSurface,
    s: f64,
    t: f64,
    z: f64,
    horizontal_tolerance: f64,
    vertical_tolerance: f64,
) -> bool {
    s >= surface.s_min - horizontal_tolerance
        && s <= surface.s_max + horizontal_tolerance
        && t >= surface.lateral_min - horizontal_tolerance
        && t <= surface.lateral_max + horizontal_tolerance
        && (z - surface.surface_z).abs() <= vertical_tolerance
}

#[inline]
fn follows(
    previous: &LtMapStairSurface,
    next: &LtMapStairSurface,
    options: &LtMapStairRecognitionOptions,
    landing_transition: bool,
) -> bool {
    let rise = next.surface_z - previous.surface_z;
    let gap = next.s_min - previous.s_max;
    let lateral_overlap =
        previous.lateral_max.min(next.lateral_max) - previous.lateral_min.max(next.lateral_min);
    let minimum = if landing_transition {
        options.height_tolerance_m
    } else {
        options.min_rise_m - options.height_tolerance_m
    };
    rise >= minimum
        && rise <= options.max_rise_m + options.height_tolerance_m
        && next.s_max > previous.s_max + options.resolution_m
        && next.s_min > previous.s_min + options.resolution_m
        && gap >= -2.0 * options.resolution_m
        && gap <= 2.5 * options.resolution_m
        && lateral_overlap >= options.min_width_m
}

pub fn recognize_stair_geometry(
    points: &[LtMapPointXyz],
    bounds: &LtMapBounds,
    lower: LtMapPointXyz,
    upper: LtMapPointXyz,
    options: &LtMapStairRecognitionOptions,
) -> StairGeometry {
    let mut result = StairGeometry {
        origin: lower,
        lower,
        upper,
        ..StairGeometry::default()
    };
    let length = ((upper.x - lower.x) as f64).hypot((upper.y - lower.y) as f64);
    if !point_finite(lower)
        || !point_finite(upper)
        || length < options.resolution_m
        || upper.z <= lower.z
        || !options.resolution_m.is_finite()
        || options.resolution_m <= 0.0
        || !options.height_tolerance_m.is_finite()
        || options.height_tolerance_m <= 0.0
        || options.min_rise_m <= 2.0 * options.height_tolerance_m
        || options.max_rise_m < options.min_rise_m
    {
        result.reason = "invalid_stair_region".to_string();
        return result;
    }

    result.axis_x = (upper.x - lower.x) as f64 / length;
    result.axis_y = (upper.y - lower.y) as f64 / length;
    let resolution = options.resolution_m;

    let mut columns: BTreeMap<(i32, i32), Vec<Sample>> = BTreeMap::new();
    for &pt in points {
        if !point_finite(pt) {
            continue;
        }
        if bounds.enabled != 0 && !bounds.contains_point(pt) {
            continue;
        }
        let dx = (pt.x - lower.x) as f64;
        let dy = (pt.y - lower.y) as f64;
        let sample = Sample {
            s: dx * result.axis_x + dy * result.axis_y,
            t: -dx * result.axis_y + dy * result.axis_x,
            z: pt.z as f64,
        };
        let cell = (
            (sample.s / resolution).floor() as i32,
            (sample.t / resolution).floor() as i32,
        );
        columns.entry(cell).or_default().push(sample);
    }

    let mut nodes: Vec<SurfaceCell> = Vec::new();
    let mut cells: BTreeMap<(i32, i32), Vec<usize>> = BTreeMap::new();
    for (cell, mut samples) in columns {
        samples.sort_by(|a, b| a.z.total_cmp(&b.z));
        let mut begin = 0usize;
        while begin < samples.len() {
            let mut end = begin + 1;
            while end < samples.len()
                && samples[end].z - samples[begin].z <= 2.0 * options.height_tolerance_m
            {
                end += 1;
            }
            let count = end - begin;
            let mut mean_s = 0.0;
            let mut mean_t = 0.0;
            let mut mean_z = 0.0;
            let mut s_min = samples[begin].s;
            let mut s_max = samples[begin].s;
            let mut t_min = samples[begin].t;
            let mut t_max = samples[begin].t;
            for sample in &samples[begin..end] {
                mean_s += sample.s;
                mean_t += sample.t;
                mean_z += sample.z;
                s_min = s_min.min(sample.s);
                s_max = s_max.max(sample.s);
                t_min = t_min.min(sample.t);
                t_max = t_max.max(sample.t);
            }
            let denom = count as f64;
            let idx = nodes.len();
            cells.entry(cell).or_default().push(idx);
            nodes.push(SurfaceCell {
                cell,
                mean: Sample {
                    s: mean_s / denom,
                    t: mean_t / denom,
                    z: mean_z / denom,
                },
                s_min,
                s_max,
                t_min,
                t_max,
                count,
                horizontal: false,
                visited: false,
            });
            begin = end;
        }
    }

    let find_neighbors = |nodes: &[SurfaceCell], index: usize| -> Vec<usize> {
        let mut output = Vec::new();
        let node = &nodes[index];
        let ext_tol = 1.6 * resolution;
        for ds in -2..=2 {
            for dt in -2..=2 {
                let Some(candidates) = cells.get(&(node.cell.0 + ds, node.cell.1 + dt)) else {
                    continue;
                };
                let mut best = usize::MAX;
                let mut distance = options.height_tolerance_m;
                for &candidate in candidates {
                    let other = &nodes[candidate];
                    if other.s_min - node.s_max > ext_tol
                        || node.s_min - other.s_max > ext_tol
                        || other.t_min - node.t_max > ext_tol
                        || node.t_min - other.t_max > ext_tol
                    {
                        continue;
                    }
                    let dz = (other.mean.z - node.mean.z).abs();
                    if dz <= distance {
                        distance = dz;
                        best = candidate;
                    }
                }
                if best != usize::MAX {
                    output.push(best);
                }
            }
        }
        output
    };

    let mut horiz_flags = vec![false; nodes.len()];
    for i in 0..nodes.len() {
        let local = find_neighbors(&nodes, i);
        horiz_flags[i] = !local.is_empty()
            && (nodes[i].mean.z - median_height(&nodes, &local)).abs()
                <= 0.5 * options.height_tolerance_m
            && is_horizontal(&nodes, &local, options.height_tolerance_m);
    }
    for (node, flag) in nodes.iter_mut().zip(horiz_flags) {
        node.horizontal = flag;
    }

    let mut patches: Vec<LtMapStairSurface> = Vec::new();
    for start in 0..nodes.len() {
        if !nodes[start].horizontal || nodes[start].visited {
            continue;
        }
        let mut pending = VecDeque::new();
        pending.push_back(start);
        nodes[start].visited = true;
        let first_z = nodes[start].mean.z;
        let mut patch = LtMapStairSurface {
            s_min: nodes[start].s_min,
            s_max: nodes[start].s_max,
            lateral_min: nodes[start].t_min,
            lateral_max: nodes[start].t_max,
            surface_z: 0.0,
            observed_points: 0,
        };
        let mut component_indices = Vec::new();
        let mut sum_z = 0.0;
        while let Some(index) = pending.pop_front() {
            component_indices.push(index);
            let node = &nodes[index];
            patch.s_min = patch.s_min.min(node.s_min);
            patch.s_max = patch.s_max.max(node.s_max);
            patch.lateral_min = patch.lateral_min.min(node.t_min);
            patch.lateral_max = patch.lateral_max.max(node.t_max);
            patch.observed_points += node.count;
            sum_z += node.mean.z;

            let adj_list = find_neighbors(&nodes, index);
            for adjacent in adj_list {
                if nodes[adjacent].horizontal
                    && !nodes[adjacent].visited
                    && (nodes[adjacent].mean.z - first_z).abs() <= options.height_tolerance_m
                {
                    nodes[adjacent].visited = true;
                    pending.push_back(adjacent);
                }
            }
        }
        patch.surface_z = sum_z / component_indices.len() as f64;
        let depth = patch.s_max - patch.s_min;
        let width = patch.lateral_max - patch.lateral_min;
        if depth >= options.min_tread_depth_m
            && width >= options.min_width_m
            && (component_indices.len() as f64) * resolution * resolution >= 0.5 * depth * width
            && is_horizontal(&nodes, &component_indices, options.height_tolerance_m)
        {
            let mut boundary = BTreeSet::new();
            for &index in &component_indices {
                for adjacent in find_neighbors(&nodes, index) {
                    if !nodes[adjacent].horizontal
                        && (nodes[adjacent].mean.z - patch.surface_z).abs()
                            <= options.height_tolerance_m
                    {
                        boundary.insert(adjacent);
                    }
                }
            }
            for index in boundary {
                let node = &nodes[index];
                patch.s_min = patch.s_min.min(node.s_min);
                patch.s_max = patch.s_max.max(node.s_max);
                patch.lateral_min = patch.lateral_min.min(node.t_min);
                patch.lateral_max = patch.lateral_max.max(node.t_max);
                patch.observed_points += node.count;
            }
            patches.push(patch);
        }
    }

    if patches.len() < 3 {
        return result;
    }
    patches.sort_by(|a, b| a.surface_z.total_cmp(&b.surface_z));

    let mut parent = vec![-1_i32; patches.len()];
    let mut chain_size = vec![0_i32; patches.len()];
    let mut stair_risers = vec![0_i32; patches.len()];
    let mut end = -1_i32;

    for i in 0..patches.len() {
        if stair_surface_contains(
            &patches[i],
            0.0,
            0.0,
            lower.z as f64,
            2.0 * resolution,
            2.0 * options.height_tolerance_m,
        ) {
            chain_size[i] = 1;
        }
        let is_upper_landing = stair_surface_contains(
            &patches[i],
            length,
            0.0,
            upper.z as f64,
            2.0 * resolution,
            2.0 * options.height_tolerance_m,
        );
        for j in 0..i {
            let landing_transition = chain_size[j] == 1 || is_upper_landing;
            if chain_size[j] > 0
                && chain_size[j] + 1 > chain_size[i]
                && follows(&patches[j], &patches[i], options, landing_transition)
            {
                chain_size[i] = chain_size[j] + 1;
                parent[i] = j as i32;
                let riser_inc = if patches[i].surface_z - patches[j].surface_z
                    >= options.min_rise_m - options.height_tolerance_m
                {
                    1
                } else {
                    0
                };
                stair_risers[i] = stair_risers[j] + riser_inc;
            }
        }
        if chain_size[i] >= 3
            && stair_risers[i] >= 2
            && is_upper_landing
            && (end < 0 || chain_size[i] > chain_size[end as usize])
        {
            end = i as i32;
        }
    }

    if end < 0 {
        result.reason = "no_tread_chain".to_string();
        return result;
    }

    let mut cur = end;
    while cur >= 0 {
        result.surfaces.push(patches[cur as usize]);
        cur = parent[cur as usize];
    }
    result.surfaces.reverse();

    let mut lateral_min = f64::NEG_INFINITY;
    let mut lateral_max = f64::INFINITY;
    for patch in &result.surfaces {
        lateral_min = lateral_min.max(patch.lateral_min);
        lateral_max = lateral_max.min(patch.lateral_max);
    }
    result.width_m = (lateral_max - lateral_min).max(0.0);
    if result.width_m < options.min_width_m {
        result.surfaces.clear();
        result.reason = "no_tread_chain".to_string();
        return result;
    }
    result.lower.z = result.surfaces.first().unwrap().surface_z as f32;
    result.upper.z = result.surfaces.last().unwrap().surface_z as f32;
    result.mean_rise_m =
        (result.upper.z - result.lower.z) as f64 / (result.surfaces.len() - 1) as f64;
    let mut run = 0.0;
    for s in &result.surfaces[1..result.surfaces.len() - 1] {
        run += s.s_max - s.s_min;
    }
    result.mean_run_m = run / (result.surfaces.len() - 2) as f64;
    result.recognized = true;
    result.reason = "stairs".to_string();
    result
}

// ============================================================================
// Stair Annotation Validation, JSON Codec & POI TSV Reader
// ============================================================================

pub fn validate_stair_annotation(
    name: &str,
    frame_id: &str,
    content_epoch: i64,
    minimum: StairPoint,
    maximum: StairPoint,
    lower: StairPoint,
    upper: StairPoint,
) -> MapResult<()> {
    if content_epoch <= 0 {
        return Err(MapError::invalid_arg(
            "stair content_epoch must be a positive integer",
        ));
    }
    if name.is_empty()
        || frame_id.is_empty()
        || frame_id.bytes().any(|b| matches!(b, b'\t' | b'\r' | b'\n'))
    {
        return Err(MapError::invalid_arg(
            "stair name and frame_id are required",
        ));
    }
    for p in [minimum, maximum, lower, upper] {
        if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
            return Err(MapError::invalid_arg("stair coordinate must be finite"));
        }
    }
    if !(minimum.x < maximum.x && minimum.y < maximum.y && minimum.z < maximum.z) {
        return Err(MapError::invalid_arg(
            "stair bounds min must be below max on every axis",
        ));
    }
    if !(lower.z < upper.z) {
        return Err(MapError::invalid_arg(
            "stair upper entry must be higher than lower entry",
        ));
    }
    Ok(())
}

fn stair_field<'a>(obj: &'a BTreeMap<String, JsonVal>, key: &str) -> MapResult<&'a JsonVal> {
    obj.get(key)
        .ok_or_else(|| MapError::invalid_arg(format!("stair field is required: {key}")))
}

fn stair_number(obj: &BTreeMap<String, JsonVal>, key: &str) -> MapResult<f64> {
    stair_field(obj, key)?
        .as_f64(&format!("stair coordinate {key}"))
        .map_err(|_| MapError::invalid_arg(format!("stair coordinate must be finite: {key}")))
}

fn stair_point_from_json(val: &JsonVal) -> MapResult<StairPoint> {
    let obj = val.as_object("stair point")?;
    Ok(StairPoint {
        x: stair_number(obj, "x")?,
        y: stair_number(obj, "y")?,
        z: stair_number(obj, "z")?,
    })
}

fn geometry_point_from_json(val: &JsonVal) -> MapResult<LtMapPointXyz> {
    let p = stair_point_from_json(val)?;
    Ok(LtMapPointXyz {
        x: p.x as f32,
        y: p.y as f32,
        z: p.z as f32,
    })
}

fn geometry_from_json(val: &JsonVal) -> MapResult<StairGeometry> {
    let obj = val.as_object("stair geometry")?;
    let recognized = stair_field(obj, "recognized")?.as_bool("recognized")?;
    let reason = stair_field(obj, "reason")?
        .as_str("geometry reason")?
        .to_string();
    let mut g = StairGeometry {
        recognized,
        reason,
        ..StairGeometry::default()
    };
    if !g.recognized {
        return Ok(g);
    }
    g.origin = geometry_point_from_json(stair_field(obj, "origin")?)?;
    g.lower = geometry_point_from_json(stair_field(obj, "lower")?)?;
    g.upper = geometry_point_from_json(stair_field(obj, "upper")?)?;
    g.axis_x = stair_number(obj, "axis_x")?;
    g.axis_y = stair_number(obj, "axis_y")?;
    g.width_m = stair_number(obj, "width_m")?;
    g.mean_rise_m = stair_number(obj, "mean_rise_m")?;
    g.mean_run_m = stair_number(obj, "mean_run_m")?;
    for row in stair_field(obj, "surfaces")?.as_array("stair surfaces")? {
        let s = row.as_object("stair surface")?;
        g.surfaces.push(LtMapStairSurface {
            s_min: stair_number(s, "s_min")?,
            s_max: stair_number(s, "s_max")?,
            lateral_min: stair_number(s, "lateral_min")?,
            lateral_max: stair_number(s, "lateral_max")?,
            surface_z: stair_number(s, "surface_z")?,
            observed_points: stair_field(s, "observed_points")?.as_u64("observed points")? as usize,
        });
    }
    Ok(g)
}

pub fn stair_from_json_val(
    id: &str,
    val: &JsonVal,
    read_geometry: bool,
) -> MapResult<StairAnnotation> {
    let obj = val.as_object("stair annotation")?;
    let bounds = stair_field(obj, "bounds")?.as_object("stair bounds")?;
    let name = stair_field(obj, "name")?.as_str("stair name")?.to_string();
    let frame_id = stair_field(obj, "frame_id")?
        .as_str("stair frame_id")?
        .to_string();
    let epoch = stair_number(obj, "content_epoch")?;
    if epoch <= 0.0 || epoch.floor() != epoch || epoch >= 9223372036854775808.0 {
        return Err(MapError::invalid_arg(
            "stair content_epoch must be a positive integer",
        ));
    }
    let content_epoch = epoch as i64;
    let minimum = stair_point_from_json(stair_field(bounds, "min")?)?;
    let maximum = stair_point_from_json(stair_field(bounds, "max")?)?;
    let lower = stair_point_from_json(stair_field(obj, "lower")?)?;
    let upper = stair_point_from_json(stair_field(obj, "upper")?)?;
    validate_stair_annotation(&name, &frame_id, content_epoch, minimum, maximum, lower, upper)?;
    let geometry = if read_geometry {
        match obj.get("geometry") {
            Some(gval) => geometry_from_json(gval)?,
            None => StairGeometry::default(),
        }
    } else {
        StairGeometry::default()
    };
    Ok(StairAnnotation {
        id: id.to_string(),
        name,
        frame_id,
        content_epoch,
        minimum,
        maximum,
        lower,
        upper,
        geometry,
    })
}

pub fn parse_stair_tsv(content: &str) -> MapResult<Vec<StairAnnotation>> {
    let mut stairs = Vec::new();
    for raw_line in content.lines() {
        let line = raw_line.strip_suffix('\r').unwrap_or(raw_line);
        // Match C++ getline(row, field, '\t') semantics.
        let mut fields: Vec<&str> = line.split('\t').collect();
        if line.ends_with('\t') {
            fields.pop();
        }
        if fields.len() != 8 {
            return Err(MapError::format("POI store is corrupt"));
        }
        let tags = match parse_json(fields[7]) {
            Ok(v) => v,
            Err(_) => continue,
        };
        let Some(tags_obj) = (match &tags {
            JsonVal::Object(m) => Some(m),
            _ => None,
        }) else {
            continue;
        };
        let is_stair = matches!(
            tags_obj.get("schema_version"),
            Some(JsonVal::String(s)) if s == "lingtu.stair.v1"
        );
        if !is_stair {
            continue;
        }
        let value = stair_field(tags_obj, "stair")?;
        let val_obj = value.as_object("stair annotation")?;
        let id = stair_field(val_obj, "id")?.as_str("stair id")?;
        let stair = stair_from_json_val(id, value, true)?;
        if fields[0] != format!("stair:{id}") || fields[1] != stair.frame_id {
            return Err(MapError::format("stair storage identity is inconsistent"));
        }
        stairs.push(stair);
    }
    Ok(stairs)
}

fn push_stair_point_json(p: StairPoint, out: &mut String) {
    out.push_str("{\"x\":");
    format_f64_json(p.x, out);
    out.push_str(",\"y\":");
    format_f64_json(p.y, out);
    out.push_str(",\"z\":");
    format_f64_json(p.z, out);
    out.push('}');
}

fn push_point_xyz_json(p: LtMapPointXyz, out: &mut String) {
    push_stair_point_json(
        StairPoint {
            x: p.x as f64,
            y: p.y as f64,
            z: p.z as f64,
        },
        out,
    );
}

pub fn serialize_stair_json(stair: &StairAnnotation) -> String {
    use std::fmt::Write;
    let mut out = String::with_capacity(256 + stair.geometry.surfaces.len() * 128);
    out.push_str("{\"id\":");
    json_escape_into(&stair.id, &mut out);
    out.push_str(",\"name\":");
    json_escape_into(&stair.name, &mut out);
    out.push_str(",\"frame_id\":");
    json_escape_into(&stair.frame_id, &mut out);
    let _ = write!(out, ",\"content_epoch\":{}", stair.content_epoch);
    out.push_str(",\"bounds\":{\"min\":");
    push_stair_point_json(stair.minimum, &mut out);
    out.push_str(",\"max\":");
    push_stair_point_json(stair.maximum, &mut out);
    out.push_str("},\"lower\":");
    push_stair_point_json(stair.lower, &mut out);
    out.push_str(",\"upper\":");
    push_stair_point_json(stair.upper, &mut out);
    out.push_str(",\"geometry\":{\"recognized\":");
    out.push_str(if stair.geometry.recognized {
        "true"
    } else {
        "false"
    });
    out.push_str(",\"reason\":");
    json_escape_into(&stair.geometry.reason, &mut out);
    if stair.geometry.recognized {
        out.push_str(",\"origin\":");
        push_point_xyz_json(stair.geometry.origin, &mut out);
        out.push_str(",\"lower\":");
        push_point_xyz_json(stair.geometry.lower, &mut out);
        out.push_str(",\"upper\":");
        push_point_xyz_json(stair.geometry.upper, &mut out);
        out.push_str(",\"axis_x\":");
        format_f64_json(stair.geometry.axis_x, &mut out);
        out.push_str(",\"axis_y\":");
        format_f64_json(stair.geometry.axis_y, &mut out);
        out.push_str(",\"width_m\":");
        format_f64_json(stair.geometry.width_m, &mut out);
        out.push_str(",\"mean_rise_m\":");
        format_f64_json(stair.geometry.mean_rise_m, &mut out);
        out.push_str(",\"mean_run_m\":");
        format_f64_json(stair.geometry.mean_run_m, &mut out);
        out.push_str(",\"surfaces\":[");
        for (i, t) in stair.geometry.surfaces.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str("{\"s_min\":");
            format_f64_json(t.s_min, &mut out);
            out.push_str(",\"s_max\":");
            format_f64_json(t.s_max, &mut out);
            out.push_str(",\"lateral_min\":");
            format_f64_json(t.lateral_min, &mut out);
            out.push_str(",\"lateral_max\":");
            format_f64_json(t.lateral_max, &mut out);
            out.push_str(",\"surface_z\":");
            format_f64_json(t.surface_z, &mut out);
            let _ = write!(out, ",\"observed_points\":{}}}", t.observed_points);
        }
        out.push(']');
    }
    out.push_str("}}");
    out
}
