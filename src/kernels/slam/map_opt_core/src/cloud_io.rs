//! Portable PCD (ASCII / binary) and canonical LingTu `poses.txt` I/O.
//!
//! Matches `src/localization/map_optimization/cloud_io.cpp` and `graph.cpp`
//! streaming PCD / pose serialization byte-for-byte.
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

use std::ffi::OsStr;
use std::fs::{self, File};
use std::io::{BufRead, BufReader, BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Component, Path, PathBuf};

use crate::pose_math::{normalize_pose, square, RigidTransform};
use crate::se3::{LtMapOptPoint, LtMapOptPose};

#[derive(Clone, Debug, PartialEq)]
pub struct Keyframe {
    pub patch_name: String,
    pub pose: LtMapOptPose,
}

#[derive(Clone, Debug)]
struct PcdField {
    name: String,
    size: usize,
    kind: char,
    offset: usize,
}

#[derive(Clone, Debug)]
struct PcdHeader {
    fields: Vec<PcdField>,
    points: usize,
    point_step: usize,
    data: String,
}

fn parse_finite_f64(token: &str) -> Option<f64> {
    let value: f64 = token.parse().ok()?;
    value.is_finite().then_some(value)
}

/// Validates a basename-only `.pcd` filename without directory components.
pub fn is_valid_patch_basename(name: &str) -> bool {
    if name.is_empty() || name == "." || name == ".." {
        return false;
    }
    if name.contains('/') || name.contains('\\') {
        return false;
    }
    let path = Path::new(name);
    let mut comps = path.components();
    matches!(comps.next(), Some(Component::Normal(_)))
        && comps.next().is_none()
        && path.extension() == Some(OsStr::new("pcd"))
}

fn parse_pose_tokens(tokens: &[&str]) -> Result<Keyframe, &'static str> {
    if tokens.len() != 8 {
        return Err("invalid_pose_row");
    }
    let patch_name = tokens[0];
    if !is_valid_patch_basename(patch_name) {
        return Err("invalid_patch_name");
    }
    let mut values = [0.0_f64; 7];
    for (slot, tok) in values.iter_mut().zip(&tokens[1..8]) {
        *slot = parse_finite_f64(tok).ok_or("invalid_pose_row")?;
    }
    // Canonical LingTu saved-map format: patch_name x y z qw qx qy qz.
    let raw = LtMapOptPose {
        x: values[0],
        y: values[1],
        z: values[2],
        qw: values[3],
        qx: values[4],
        qy: values[5],
        qz: values[6],
    };
    let qnorm = (square(raw.qw) + square(raw.qx) + square(raw.qy) + square(raw.qz)).sqrt();
    if !qnorm.is_finite() || !(0.9..=1.1).contains(&qnorm) {
        return Err("invalid_pose_quaternion");
    }
    Ok(Keyframe {
        patch_name: patch_name.to_string(),
        pose: normalize_pose(raw),
    })
}

fn read_pcd_header<R: BufRead>(reader: &mut R) -> Result<PcdHeader, String> {
    let mut names: Vec<String> = Vec::new();
    let mut sizes: Vec<i64> = Vec::new();
    let mut counts: Vec<i64> = Vec::new();
    let mut types: Vec<String> = Vec::new();
    let mut points: usize = 0;
    let mut data = String::new();

    let mut line_bytes = Vec::new();
    loop {
        line_bytes.clear();
        let n = reader
            .read_until(b'\n', &mut line_bytes)
            .map_err(|e| format!("failed reading pcd header: {e}"))?;
        if n == 0 {
            break;
        }
        while matches!(line_bytes.last(), Some(b'\n' | b'\r')) {
            line_bytes.pop();
        }
        let line = String::from_utf8_lossy(&line_bytes);
        let tokens: Vec<&str> = line.split_ascii_whitespace().collect();
        if tokens.is_empty() {
            continue;
        }
        let key = tokens[0].to_ascii_lowercase();
        match key.as_str() {
            "fields" => {
                names = tokens[1..].iter().map(|s| (*s).to_string()).collect();
            }
            "size" => {
                sizes = tokens[1..]
                    .iter()
                    .map(|s| s.parse::<i64>().unwrap_or(4))
                    .collect();
            }
            "type" => {
                types = tokens[1..].iter().map(|s| (*s).to_string()).collect();
            }
            "count" => {
                counts = tokens[1..]
                    .iter()
                    .map(|s| s.parse::<i64>().unwrap_or(1))
                    .collect();
            }
            "points" if tokens.len() >= 2 => {
                points = tokens[1]
                    .parse::<usize>()
                    .map_err(|_| format!("invalid pcd POINTS value: {}", tokens[1]))?;
            }
            "width" if points == 0 && tokens.len() >= 2 => {
                points = tokens[1]
                    .parse::<usize>()
                    .map_err(|_| format!("invalid pcd WIDTH value: {}", tokens[1]))?;
            }
            "data" if tokens.len() >= 2 => {
                data = tokens[1].to_ascii_lowercase();
                break;
            }
            _ => {}
        }
    }

    if names.is_empty() {
        names = vec!["x".to_string(), "y".to_string(), "z".to_string()];
    }
    if sizes.len() < names.len() {
        sizes.resize(names.len(), 4);
    }
    if types.len() < names.len() {
        types.resize(names.len(), "F".to_string());
    }
    if counts.len() < names.len() {
        counts.resize(names.len(), 1);
    }

    let mut fields = Vec::with_capacity(names.len());
    let mut offset = 0usize;
    for i in 0..names.len() {
        let size = if sizes[i] <= 0 { 4 } else { sizes[i] as usize };
        let count = if counts[i] <= 0 { 1 } else { counts[i] as usize };
        let kind = types[i].chars().next().unwrap_or('F');
        let field_bytes = size
            .checked_mul(count)
            .ok_or_else(|| "pcd field size overflow".to_string())?;
        let next_offset = offset
            .checked_add(field_bytes)
            .ok_or_else(|| "pcd point step overflow".to_string())?;
        fields.push(PcdField {
            name: names[i].to_ascii_lowercase(),
            size,
            kind,
            offset,
        });
        offset = next_offset;
    }
    if data.is_empty() {
        return Err("pcd DATA line missing".to_string());
    }
    Ok(PcdHeader {
        fields,
        points,
        point_step: offset,
        data,
    })
}

fn find_field<'a>(header: &'a PcdHeader, name: &str) -> Option<(usize, &'a PcdField)> {
    header
        .fields
        .iter()
        .enumerate()
        .find(|(_, f)| f.name == name)
}

#[inline]
fn read_binary_scalar(row: &[u8], field: Option<&PcdField>) -> f64 {
    let Some(f) = field else {
        return 0.0;
    };
    let end = match f.offset.checked_add(f.size) {
        Some(e) if e <= row.len() => e,
        _ => return 0.0,
    };
    let bytes = &row[f.offset..end];
    match (f.kind, f.size) {
        ('F', 4) => f32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]) as f64,
        ('F', 8) => f64::from_le_bytes([
            bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
        ]),
        ('I', 4) => i32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]) as f64,
        ('U', 4) => u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]) as f64,
        _ => 0.0,
    }
}

/// Reads an ASCII or binary `.pcd` cloud into `(x, y, z, intensity)` points.
pub fn read_point_cloud(path: &Path) -> Result<Vec<LtMapOptPoint>, String> {
    let file = File::open(path).map_err(|_| format!("failed to open pcd: {}", path.display()))?;
    let mut reader = BufReader::new(file);
    let header = read_pcd_header(&mut reader)?;

    let (ix, fx) = find_field(&header, "x")
        .ok_or_else(|| format!("pcd missing x/y/z fields: {}", path.display()))?;
    let (iy, fy) = find_field(&header, "y")
        .ok_or_else(|| format!("pcd missing x/y/z fields: {}", path.display()))?;
    let (iz, fz) = find_field(&header, "z")
        .ok_or_else(|| format!("pcd missing x/y/z fields: {}", path.display()))?;
    let fi_pair = find_field(&header, "intensity");

    if header.data == "ascii" {
        let mut points = Vec::with_capacity(header.points);
        let ii = fi_pair.map(|(idx, _)| idx);
        let mut line = String::new();
        loop {
            line.clear();
            let n = reader
                .read_line(&mut line)
                .map_err(|e| format!("failed reading ascii pcd {}: {e}", path.display()))?;
            if n == 0 {
                break;
            }
            let tokens: Vec<&str> = line.split_ascii_whitespace().collect();
            if tokens.len() < header.fields.len() {
                continue;
            }
            let parse_col = |col: usize| -> f32 {
                parse_finite_f64(tokens[col]).unwrap_or(0.0) as f32
            };
            points.push(LtMapOptPoint {
                x: parse_col(ix),
                y: parse_col(iy),
                z: parse_col(iz),
                intensity: ii.map_or(0.0, parse_col),
            });
        }
        return Ok(points);
    }

    if header.data != "binary" {
        return Err(format!("unsupported pcd DATA mode: {}", header.data));
    }
    if header.points == 0 {
        return Ok(Vec::new());
    }
    let total_bytes = if header.point_step == 0 {
        return Err(format!("invalid binary pcd size: {}", path.display()));
    } else {
        header
            .points
            .checked_mul(header.point_step)
            .ok_or_else(|| format!("invalid binary pcd size: {}", path.display()))?
    };

    let mut buffer = vec![0u8; total_bytes];
    reader
        .read_exact(&mut buffer)
        .map_err(|_| format!("truncated binary pcd: {}", path.display()))?;

    let fi = fi_pair.map(|(_, f)| f);
    let mut points = Vec::with_capacity(header.points);
    for i in 0..header.points {
        let start = i * header.point_step;
        let row = &buffer[start..start + header.point_step];
        points.push(LtMapOptPoint {
            x: read_binary_scalar(row, Some(fx)) as f32,
            y: read_binary_scalar(row, Some(fy)) as f32,
            z: read_binary_scalar(row, Some(fz)) as f32,
            intensity: read_binary_scalar(row, fi) as f32,
        });
    }
    Ok(points)
}

/// Returns all regular `.pcd` files in `directory`, sorted lexicographically by path.
pub fn sorted_point_cloud_files(directory: &Path) -> Vec<PathBuf> {
    let Ok(entries) = fs::read_dir(directory) else {
        return Vec::new();
    };
    let mut patches = Vec::new();
    for entry in entries.flatten() {
        let path = entry.path();
        let is_file = fs::metadata(&path).map(|m| m.is_file()).unwrap_or(false);
        if is_file && path.extension() == Some(OsStr::new("pcd")) {
            patches.push(path);
        }
    }
    patches.sort();
    patches
}

/// Reads canonical `poses.txt` rows (`patch_name x y z qw qx qy qz`).
pub fn read_poses(path: &Path) -> Result<Vec<Keyframe>, String> {
    let file = File::open(path).map_err(|_| "failed to open poses.txt".to_string())?;
    let reader = BufReader::new(file);
    let mut poses = Vec::new();
    for line_res in reader.lines() {
        let raw = line_res.map_err(|e| format!("failed reading poses.txt: {e}"))?;
        let trimmed_comment = match raw.find('#') {
            Some(pos) => &raw[..pos],
            None => raw.as_str(),
        };
        let tokens: Vec<&str> = trimmed_comment.split_ascii_whitespace().collect();
        if tokens.is_empty() {
            continue;
        }
        let kf = parse_pose_tokens(&tokens).map_err(|code| format!("{code}: {trimmed_comment}"))?;
        poses.push(kf);
    }
    if poses.is_empty() {
        return Err("poses.txt has no poses".to_string());
    }
    Ok(poses)
}

/// Writes `poses.txt` rows with full double precision.
pub fn write_poses(path: &Path, poses: &[Keyframe]) -> Result<(), String> {
    let file =
        File::create(path).map_err(|_| format!("failed to write poses: {}", path.display()))?;
    let mut out = BufWriter::new(file);
    for kf in poses {
        if !kf.patch_name.is_empty() {
            write!(out, "{} ", kf.patch_name)
                .map_err(|_| format!("failed to write poses: {}", path.display()))?;
        }
        let p = kf.pose;
        writeln!(
            out,
            "{} {} {} {} {} {} {}",
            p.x, p.y, p.z, p.qw, p.qx, p.qy, p.qz
        )
        .map_err(|_| format!("failed to write poses: {}", path.display()))?;
    }
    out.flush()
        .map_err(|_| format!("failed to write poses: {}", path.display()))
}

/// Fixed-width binary PCD header allowing streaming writes followed by in-place count patching.
pub fn make_pcd_header(point_count: usize) -> String {
    let pad = |value: usize| -> String {
        let mut text = value.to_string();
        if text.len() < 20 {
            text.extend(std::iter::repeat(' ').take(20 - text.len()));
        }
        text
    };
    format!(
        "# .PCD v0.7 - Point Cloud Data file format\n\
         VERSION 0.7\n\
         FIELDS x y z intensity\n\
         SIZE 4 4 4 4\n\
         TYPE F F F F\n\
         COUNT 1 1 1 1\n\
         WIDTH {}\n\
         HEIGHT 1\n\
         VIEWPOINT 0 0 0 1 0 0 0\n\
         POINTS {}\n\
         DATA binary\n",
        pad(point_count),
        pad(point_count)
    )
}

fn write_points_le<W: Write>(out: &mut W, points: &[LtMapOptPoint]) -> std::io::Result<()> {
    let mut buf = Vec::with_capacity(points.len().min(4096) * 16);
    for chunk in points.chunks(4096) {
        buf.clear();
        for p in chunk {
            buf.extend_from_slice(&p.x.to_le_bytes());
            buf.extend_from_slice(&p.y.to_le_bytes());
            buf.extend_from_slice(&p.z.to_le_bytes());
            buf.extend_from_slice(&p.intensity.to_le_bytes());
        }
        out.write_all(&buf)?;
    }
    Ok(())
}

/// Writes a binary `x y z intensity` PCD file.
pub fn write_pcd_binary(path: &Path, points: &[LtMapOptPoint]) -> Result<(), String> {
    let file =
        File::create(path).map_err(|_| format!("failed to write pcd: {}", path.display()))?;
    let mut out = BufWriter::new(file);
    let header = make_pcd_header(points.len());
    out.write_all(header.as_bytes())
        .and_then(|_| write_points_le(&mut out, points))
        .and_then(|_| out.flush())
        .map_err(|_| format!("failed while writing pcd: {}", path.display()))
}

/// Streams each keyframe patch transformed into the map frame into a single binary `map.pcd`.
pub fn write_transformed_map_pcd(
    output_path: &Path,
    patches_dir: &Path,
    keyframes: &[Keyframe],
) -> Result<(), String> {
    let file = File::create(output_path)
        .map_err(|_| format!("failed to write pcd: {}", output_path.display()))?;
    let mut out = BufWriter::new(file);
    let placeholder = make_pcd_header(0);
    out.write_all(placeholder.as_bytes())
        .map_err(|_| format!("failed while writing pcd: {}", output_path.display()))?;

    let mut transformed = Vec::new();
    let mut total_points = 0usize;
    for kf in keyframes {
        let points = read_point_cloud(&patches_dir.join(&kf.patch_name))?;
        if points.is_empty() {
            continue;
        }
        let tf = RigidTransform::from_pose(kf.pose);
        transformed.clear();
        transformed.reserve(points.len());
        for &p in &points {
            transformed.push(tf.apply_point(p));
        }
        write_points_le(&mut out, &transformed)
            .map_err(|_| format!("failed while writing pcd: {}", output_path.display()))?;
        total_points = total_points
            .checked_add(points.len())
            .ok_or_else(|| "total map point count overflow".to_string())?;
    }

    let final_header = make_pcd_header(total_points);
    if final_header.len() != placeholder.len() {
        return Err("pcd header size changed during streaming".to_string());
    }
    out.flush()
        .map_err(|_| format!("failed while writing pcd: {}", output_path.display()))?;
    let mut file = out
        .into_inner()
        .map_err(|_| format!("failed while writing pcd: {}", output_path.display()))?;
    file.seek(SeekFrom::Start(0))
        .and_then(|_| file.write_all(final_header.as_bytes()))
        .and_then(|_| file.flush())
        .map_err(|_| format!("failed while writing pcd: {}", output_path.display()))
}

/// Streams in-memory body-frame keyframe clouds transformed into map frame directly into `map.pcd`
/// without re-reading `patches/*.pcd` back from disk.
pub fn write_transformed_clouds_pcd(
    output_path: &Path,
    clouds: &[(&[LtMapOptPoint], LtMapOptPose)],
) -> Result<(), String> {
    let total_points: usize = clouds
        .iter()
        .try_fold(0usize, |acc, (pts, _)| acc.checked_add(pts.len()))
        .ok_or_else(|| "total map point count overflow".to_string())?;
    let file = File::create(output_path)
        .map_err(|_| format!("failed to write pcd: {}", output_path.display()))?;
    let mut out = BufWriter::with_capacity(256 * 1024, file);
    let header = make_pcd_header(total_points);
    out.write_all(header.as_bytes())
        .map_err(|_| format!("failed while writing pcd: {}", output_path.display()))?;

    let mut transformed = Vec::new();
    for &(points, pose) in clouds {
        if points.is_empty() {
            continue;
        }
        let tf = RigidTransform::from_pose(pose);
        transformed.clear();
        transformed.reserve(points.len());
        for &p in points {
            transformed.push(tf.apply_point(p));
        }
        write_points_le(&mut out, &transformed)
            .map_err(|_| format!("failed while writing pcd: {}", output_path.display()))?;
    }
    out.flush()
        .map_err(|_| format!("failed while writing pcd: {}", output_path.display()))
}
