//! Dependency-free PCD v0.7 reader and direct voxelizer.
//!
//! Supports `ascii`, `binary` (with trailing PCL page padding), and
//! `binary_compressed` (LZF field-major) point clouds, matching the format
//! contract of `src/maps/cpp/io/pcd.cpp`.

use std::fmt;
use std::path::Path;

use crate::fast_grid::{fast_map_with_capacity, FastHashMap};
use crate::{LtMlsPoint, SurfaceCell};

const MAX_FIELDS: usize = 256;
const MAX_SCALARS: usize = 65_536;
const MAX_STRIDE_BYTES: usize = 1_048_576;
const MAX_COORD_ABS: f64 = 2000.0;
// 21-bit signed coordinate range [-1_048_576, 1_048_575] fits inside 63 bits with
// exact lexicographic `(x, y, z)` sort order and leaves `u64::MAX` as sentinel.
const PACK_BIAS: i64 = 1 << 20;
const PACK_MASK: u64 = (1 << 21) - 1;
const PARALLEL_POINT_THRESHOLD: usize = 100_000;
const MAX_PCD_THREADS: usize = 8;

#[inline]
fn can_pack_resolution(resolution: f64) -> bool {
    (MAX_COORD_ABS / resolution).ceil() + 2.0 < PACK_BIAS as f64
}

#[inline]
fn pack_cell(cx: i32, cy: i32, cz: i32) -> u64 {
    let ux = (i64::from(cx) + PACK_BIAS) as u64;
    let uy = (i64::from(cy) + PACK_BIAS) as u64;
    let uz = (i64::from(cz) + PACK_BIAS) as u64;
    (ux << 42) | (uy << 21) | uz
}

#[inline]
fn unpack_cell(key: u64) -> SurfaceCell {
    let cx = (((key >> 42) & PACK_MASK) as i64 - PACK_BIAS) as i32;
    let cy = (((key >> 21) & PACK_MASK) as i64 - PACK_BIAS) as i32;
    let cz = ((key & PACK_MASK) as i64 - PACK_BIAS) as i32;
    SurfaceCell::new(cx, cy, cz)
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PcdError(pub String);

impl fmt::Display for PcdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for PcdError {}

/// Axis-aligned metric bounding box of the finite points in a PCD map.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MetricBounds {
    pub min: LtMlsPoint,
    pub max: LtMlsPoint,
}

/// Voxelized point cloud and metric bounds produced directly from a PCD file.
#[derive(Clone, Debug, PartialEq)]
pub struct PcdVoxelMap {
    pub occupied: Vec<SurfaceCell>,
    /// Maximum observed point Z (meters) inside each voxel, 1:1 aligned with `occupied`.
    pub occupied_z: Vec<f32>,
    pub bounds: MetricBounds,
    pub point_count: usize,
}

#[derive(Clone, Copy)]
struct VoxelStats {
    count: u32,
    max_z: f32,
}

impl VoxelStats {
    #[inline]
    fn add_point(&mut self, z: f32) {
        self.count = self.count.saturating_add(1);
        if z > self.max_z {
            self.max_z = z;
        }
    }

    #[inline]
    fn merge(&mut self, other: Self) {
        self.count = self.count.saturating_add(other.count);
        if other.max_z > self.max_z {
            self.max_z = other.max_z;
        }
    }
}

#[derive(Default)]
struct PcdHeader {
    fields: Vec<String>,
    sizes: Vec<usize>,
    types: Vec<String>,
    counts: Vec<usize>,
    data: String,
    points: usize,
    width: usize,
    height: usize,
    fields_declared: bool,
    sizes_declared: bool,
    types_declared: bool,
    counts_declared: bool,
    points_declared: bool,
    width_declared: bool,
    height_declared: bool,
}

#[derive(Clone, Copy)]
enum CoordType {
    F32,
    F64,
}

struct ScalarLayout {
    byte_stride: usize,
    x_scalar: usize,
    y_scalar: usize,
    z_scalar: usize,
    x_byte: usize,
    y_byte: usize,
    z_byte: usize,
    x_type: CoordType,
    y_type: CoordType,
    z_type: CoordType,
}

struct PackedVoxelAccumulator {
    resolution: f64,
    counts: FastHashMap<u64, VoxelStats>,
    last_key: u64,
    last_stats: VoxelStats,
    min: [f64; 3],
    max: [f64; 3],
    point_count: usize,
}

impl PackedVoxelAccumulator {
    fn new(resolution: f64, capacity_hint: usize) -> Self {
        Self {
            resolution,
            counts: fast_map_with_capacity((capacity_hint / 8).clamp(64, 4_000_000)),
            last_key: u64::MAX,
            last_stats: VoxelStats {
                count: 0,
                max_z: f32::NEG_INFINITY,
            },
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
            point_count: 0,
        }
    }

    #[inline]
    fn push(&mut self, x: f64, y: f64, z: f64) {
        if !(x.is_finite()
            && y.is_finite()
            && z.is_finite()
            && x.abs() < MAX_COORD_ABS
            && y.abs() < MAX_COORD_ABS
            && z.abs() < MAX_COORD_ABS)
        {
            return;
        }
        self.point_count += 1;
        self.min[0] = self.min[0].min(x);
        self.min[1] = self.min[1].min(y);
        self.min[2] = self.min[2].min(z);
        self.max[0] = self.max[0].max(x);
        self.max[1] = self.max[1].max(y);
        self.max[2] = self.max[2].max(z);
        // Preserve exact IEEE-754 division indexing (never multiply by 1/resolution).
        let cx = (x / self.resolution).floor() as i32;
        let cy = (y / self.resolution).floor() as i32;
        let cz = (z / self.resolution - 0.5).floor() as i32;
        let key = pack_cell(cx, cy, cz);
        let zf = z as f32;
        if key == self.last_key {
            self.last_stats.add_point(zf);
        } else {
            if self.last_key != u64::MAX {
                self.counts
                    .entry(self.last_key)
                    .and_modify(|e| e.merge(self.last_stats))
                    .or_insert(self.last_stats);
            }
            self.last_key = key;
            self.last_stats = VoxelStats {
                count: 1,
                max_z: zf,
            };
        }
    }

    fn flush(&mut self) {
        if self.last_key != u64::MAX {
            self.counts
                .entry(self.last_key)
                .and_modify(|e| e.merge(self.last_stats))
                .or_insert(self.last_stats);
            self.last_key = u64::MAX;
            self.last_stats = VoxelStats {
                count: 0,
                max_z: f32::NEG_INFINITY,
            };
        }
    }

    fn merge_from(&mut self, mut other: Self) {
        self.flush();
        other.flush();
        if other.point_count == 0 {
            return;
        }
        self.point_count += other.point_count;
        for axis in 0..3 {
            self.min[axis] = self.min[axis].min(other.min[axis]);
            self.max[axis] = self.max[axis].max(other.max[axis]);
        }
        if other.counts.len() > self.counts.len() {
            std::mem::swap(&mut self.counts, &mut other.counts);
        }
        for (key, stats) in other.counts {
            self.counts
                .entry(key)
                .and_modify(|e| e.merge(stats))
                .or_insert(stats);
        }
    }

    fn finish(mut self) -> PcdVoxelMap {
        self.flush();
        let mut runs: Vec<(u64, VoxelStats)> = self.counts.into_iter().collect();
        runs.sort_unstable_by_key(|&(key, _)| key);
        // `uz` stays inside `[2, 2^21 - 2]`, so `key ± 1` stays in the same `(cx, cy)` column.
        let mut occupied = Vec::with_capacity(runs.len());
        let mut occupied_z = Vec::with_capacity(runs.len());
        for i in 0..runs.len() {
            let (key, stats) = runs[i];
            let count = stats.count;
            let col = key >> 21;
            let has_below = i > 0 && runs[i - 1].0 + 1 == key;
            let has_above = i + 1 < runs.len() && runs[i + 1].0 == key + 1;
            let has_dense_below = has_below
                && (u64::from(count) * 20 < u64::from(runs[i - 1].1.count)
                    || (count <= 3
                        && runs[i - 1].1.count >= 12
                        && u64::from(count) * 10 <= u64::from(runs[i - 1].1.count)));
            if has_dense_below && !has_above {
                continue;
            }
            // Drop isolated 1-3pt floating noise voxels above a dense floor (no cz±1 vertical neighbor),
            // or isolated 2-cell sparse streaks (total <= 3 pts, unconnected above) over a dense floor.
            let mut sparse_noise = false;
            if count <= 3 && !has_below && !has_above {
                let mut j = i;
                while j > 0 {
                    j -= 1;
                    let (pk, ps) = runs[j];
                    if (pk >> 21) != col || key - pk > 5 {
                        break;
                    }
                    if ps.count >= 10 && u64::from(count) * 8 <= u64::from(ps.count) {
                        sparse_noise = true;
                        break;
                    }
                }
            } else if count <= 2 {
                // Floating 2-cell sparse streak disconnected from both floor below and ceiling/wall above.
                if !has_below
                    && has_above
                    && runs[i + 1].1.count <= 2
                    && count + runs[i + 1].1.count <= 3
                {
                    let has_above2 = i + 2 < runs.len() && runs[i + 2].0 == key + 2;
                    if !has_above2 {
                        let pair_pts = u64::from(count + runs[i + 1].1.count);
                        let mut j = i;
                        while j > 0 {
                            j -= 1;
                            let (pk, ps) = runs[j];
                            if (pk >> 21) != col || key - pk > 5 {
                                break;
                            }
                            if ps.count >= 15 && pair_pts * 10 <= u64::from(ps.count) {
                                sparse_noise = true;
                                break;
                            }
                        }
                    }
                } else if has_below
                    && !has_above
                    && runs[i - 1].1.count <= 2
                    && count + runs[i - 1].1.count <= 3
                {
                    let has_below2 = i >= 2 && runs[i - 2].0 + 1 == runs[i - 1].0;
                    if !has_below2 {
                        let pair_pts = u64::from(count + runs[i - 1].1.count);
                        let mut j = i - 1;
                        while j > 0 {
                            j -= 1;
                            let (pk, ps) = runs[j];
                            if (pk >> 21) != col || key - pk > 5 {
                                break;
                            }
                            if ps.count >= 15 && pair_pts * 10 <= u64::from(ps.count) {
                                sparse_noise = true;
                                break;
                            }
                        }
                    }
                }
            }
            if sparse_noise {
                continue;
            }
            occupied.push(unpack_cell(key));
            occupied_z.push(stats.max_z);
        }
        let bounds = if self.point_count == 0 {
            MetricBounds::default()
        } else {
            MetricBounds {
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
        };
        PcdVoxelMap {
            occupied,
            occupied_z,
            bounds,
            point_count: self.point_count,
        }
    }
}

struct VoxelAccumulator {
    resolution: f64,
    counts: FastHashMap<SurfaceCell, VoxelStats>,
    min: [f64; 3],
    max: [f64; 3],
    point_count: usize,
}

impl VoxelAccumulator {
    fn new(resolution: f64, capacity_hint: usize) -> Self {
        Self {
            resolution,
            // Typically 5-15 LiDAR points land in each 0.20 m voxel.
            counts: fast_map_with_capacity((capacity_hint / 8).clamp(64, 4_000_000)),
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
            point_count: 0,
        }
    }

    #[inline]
    fn push(&mut self, x: f64, y: f64, z: f64) {
        if !(x.is_finite()
            && y.is_finite()
            && z.is_finite()
            && x.abs() < MAX_COORD_ABS
            && y.abs() < MAX_COORD_ABS
            && z.abs() < MAX_COORD_ABS)
        {
            return;
        }
        self.point_count += 1;
        self.min[0] = self.min[0].min(x);
        self.min[1] = self.min[1].min(y);
        self.min[2] = self.min[2].min(z);
        self.max[0] = self.max[0].max(x);
        self.max[1] = self.max[1].max(y);
        self.max[2] = self.max[2].max(z);
        let cell = SurfaceCell::new(
            (x / self.resolution).floor() as i32,
            (y / self.resolution).floor() as i32,
            // Center each voxel's top surface `(cz + 1) * resolution` on the
            // sampled point height so flat surfaces at `z = k * resolution`
            // (including `z = 0.0`) land in `cz = k - 1` with exact
            // `ground_z = k * resolution` and zero upward bias.
            (z / self.resolution - 0.5).floor() as i32,
        );
        let zf = z as f32;
        self.counts
            .entry(cell)
            .and_modify(|e| e.add_point(zf))
            .or_insert(VoxelStats {
                count: 1,
                max_z: zf,
            });
    }

    fn finish(self) -> PcdVoxelMap {
        let mut runs: Vec<(SurfaceCell, VoxelStats)> = self.counts.into_iter().collect();
        runs.sort_unstable_by_key(|&(cell, _)| cell);
        // Drop lone Gaussian-tail cap voxels one layer above a dense surface
        // (< 5% of the hits directly below, with nothing occupied above them).
        // Vertical walls continue into `cz + 2`, and sparse/synthetic clouds
        // (< 21 hits per voxel) are untouched.
        let mut occupied = Vec::with_capacity(runs.len());
        let mut occupied_z = Vec::with_capacity(runs.len());
        for i in 0..runs.len() {
            let (cell, stats) = runs[i];
            let count = stats.count;
            let has_below = i > 0
                && runs[i - 1].0.x == cell.x
                && runs[i - 1].0.y == cell.y
                && runs[i - 1].0.z + 1 == cell.z;
            let has_above = i + 1 < runs.len()
                && runs[i + 1].0.x == cell.x
                && runs[i + 1].0.y == cell.y
                && runs[i + 1].0.z == cell.z + 1;
            let has_dense_below = has_below
                && (u64::from(count) * 20 < u64::from(runs[i - 1].1.count)
                    || (count <= 3
                        && runs[i - 1].1.count >= 12
                        && u64::from(count) * 10 <= u64::from(runs[i - 1].1.count)));
            if has_dense_below && !has_above {
                continue;
            }
            let mut sparse_noise = false;
            if count <= 3 && !has_below && !has_above {
                let mut j = i;
                while j > 0 {
                    j -= 1;
                    let (pc_cell, ps) = runs[j];
                    if pc_cell.x != cell.x || pc_cell.y != cell.y || cell.z - pc_cell.z > 5 {
                        break;
                    }
                    if ps.count >= 10 && u64::from(count) * 8 <= u64::from(ps.count) {
                        sparse_noise = true;
                        break;
                    }
                }
            } else if count <= 2 {
                if !has_below
                    && has_above
                    && runs[i + 1].1.count <= 2
                    && count + runs[i + 1].1.count <= 3
                {
                    let has_above2 = i + 2 < runs.len()
                        && runs[i + 2].0.x == cell.x
                        && runs[i + 2].0.y == cell.y
                        && runs[i + 2].0.z == cell.z + 2;
                    if !has_above2 {
                        let pair_pts = u64::from(count + runs[i + 1].1.count);
                        let mut j = i;
                        while j > 0 {
                            j -= 1;
                            let (pc_cell, ps) = runs[j];
                            if pc_cell.x != cell.x || pc_cell.y != cell.y || cell.z - pc_cell.z > 5
                            {
                                break;
                            }
                            if ps.count >= 15 && pair_pts * 10 <= u64::from(ps.count) {
                                sparse_noise = true;
                                break;
                            }
                        }
                    }
                } else if has_below
                    && !has_above
                    && runs[i - 1].1.count <= 2
                    && count + runs[i - 1].1.count <= 3
                {
                    let has_below2 = i >= 2
                        && runs[i - 2].0.x == cell.x
                        && runs[i - 2].0.y == cell.y
                        && runs[i - 2].0.z + 1 == runs[i - 1].0.z;
                    if !has_below2 {
                        let pair_pts = u64::from(count + runs[i - 1].1.count);
                        let mut j = i - 1;
                        while j > 0 {
                            j -= 1;
                            let (pc_cell, ps) = runs[j];
                            if pc_cell.x != cell.x || pc_cell.y != cell.y || cell.z - pc_cell.z > 5
                            {
                                break;
                            }
                            if ps.count >= 15 && pair_pts * 10 <= u64::from(ps.count) {
                                sparse_noise = true;
                                break;
                            }
                        }
                    }
                }
            }
            if sparse_noise {
                continue;
            }
            occupied.push(cell);
            occupied_z.push(stats.max_z);
        }
        let bounds = if self.point_count == 0 {
            MetricBounds::default()
        } else {
            MetricBounds {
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
        };
        PcdVoxelMap {
            occupied,
            occupied_z,
            bounds,
            point_count: self.point_count,
        }
    }
}

fn err(msg: impl Into<String>) -> PcdError {
    PcdError(msg.into())
}

fn parse_positive_usize(value: &str) -> Result<usize, PcdError> {
    let parsed = value
        .parse::<usize>()
        .map_err(|_| err(format!("invalid positive integer in PCD header: {value}")))?;
    if parsed == 0 {
        return Err(err("PCD header expects a positive integer"));
    }
    Ok(parsed)
}

fn parse_header(bytes: &[u8]) -> Result<(PcdHeader, usize), PcdError> {
    let mut header = PcdHeader::default();
    let mut cursor = 0usize;
    while cursor < bytes.len() {
        let line_end = bytes[cursor..]
            .iter()
            .position(|&b| b == b'\n')
            .map(|offset| cursor + offset)
            .unwrap_or(bytes.len());
        let mut raw_line = &bytes[cursor..line_end];
        cursor = if line_end < bytes.len() {
            line_end + 1
        } else {
            bytes.len()
        };
        if raw_line.last() == Some(&b'\r') {
            raw_line = &raw_line[..raw_line.len() - 1];
        }
        let line = std::str::from_utf8(raw_line)
            .map_err(|_| err("PCD header contains non-UTF-8 bytes"))?;
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let parts: Vec<&str> = trimmed.split_whitespace().collect();
        if parts.is_empty() {
            continue;
        }
        match parts[0].to_ascii_uppercase().as_str() {
            "FIELDS" => {
                if header.fields_declared || parts.len() <= 1 {
                    return Err(err("PCD FIELDS declaration is invalid or duplicated"));
                }
                header.fields_declared = true;
                header.fields = parts[1..].iter().map(|s| s.to_string()).collect();
            }
            "SIZE" => {
                if header.sizes_declared || parts.len() <= 1 {
                    return Err(err("PCD SIZE declaration is invalid or duplicated"));
                }
                header.sizes_declared = true;
                header.sizes = parts[1..]
                    .iter()
                    .map(|s| parse_positive_usize(s))
                    .collect::<Result<_, _>>()?;
            }
            "TYPE" => {
                if header.types_declared || parts.len() <= 1 {
                    return Err(err("PCD TYPE declaration is invalid or duplicated"));
                }
                header.types_declared = true;
                header.types = parts[1..].iter().map(|s| s.to_ascii_uppercase()).collect();
            }
            "COUNT" => {
                if header.counts_declared || parts.len() <= 1 {
                    return Err(err("PCD COUNT declaration is invalid or duplicated"));
                }
                header.counts_declared = true;
                header.counts = parts[1..]
                    .iter()
                    .map(|s| parse_positive_usize(s))
                    .collect::<Result<_, _>>()?;
            }
            "POINTS" => {
                if header.points_declared || parts.len() != 2 {
                    return Err(err("PCD POINTS declaration is invalid or duplicated"));
                }
                header.points = parts[1]
                    .parse::<usize>()
                    .map_err(|_| err("PCD POINTS contains an invalid integer"))?;
                header.points_declared = true;
            }
            "WIDTH" => {
                if header.width_declared || parts.len() != 2 {
                    return Err(err("PCD WIDTH declaration is invalid or duplicated"));
                }
                header.width = parts[1]
                    .parse::<usize>()
                    .map_err(|_| err("PCD WIDTH contains an invalid integer"))?;
                header.width_declared = true;
            }
            "HEIGHT" => {
                if header.height_declared || parts.len() != 2 {
                    return Err(err("PCD HEIGHT declaration is invalid or duplicated"));
                }
                header.height = parts[1]
                    .parse::<usize>()
                    .map_err(|_| err("PCD HEIGHT contains an invalid integer"))?;
                header.height_declared = true;
            }
            "DATA" => {
                if !header.data.is_empty() || parts.len() != 2 {
                    return Err(err("PCD DATA declaration is invalid or duplicated"));
                }
                header.data = parts[1].to_ascii_lowercase();
                break;
            }
            _ => {}
        }
    }

    if header.width_declared != header.height_declared {
        return Err(err("PCD WIDTH and HEIGHT must be declared together"));
    }
    if header.width_declared {
        let dims = header
            .width
            .checked_mul(header.height)
            .ok_or_else(|| err("PCD WIDTH x HEIGHT overflows point count"))?;
        if header.points_declared && header.points != dims {
            return Err(err("PCD POINTS does not match WIDTH x HEIGHT"));
        }
        if !header.points_declared {
            header.points = dims;
            header.points_declared = true;
        }
    }
    if header.data.is_empty() {
        return Err(err("PCD missing DATA declaration"));
    }
    Ok((header, cursor))
}

fn build_layout(header: &PcdHeader) -> Result<ScalarLayout, PcdError> {
    if header.fields.is_empty() {
        return Err(err("PCD missing FIELDS"));
    }
    if header.fields.len() > MAX_FIELDS {
        return Err(err("PCD has too many fields"));
    }
    let field_count = header.fields.len();
    let sizes = if header.sizes.is_empty() {
        vec![4usize; field_count]
    } else {
        header.sizes.clone()
    };
    let types = if header.types.is_empty() {
        vec!["F".to_string(); field_count]
    } else {
        header.types.clone()
    };
    let counts = if header.counts.is_empty() {
        vec![1usize; field_count]
    } else {
        header.counts.clone()
    };
    if sizes.len() != field_count || types.len() != field_count || counts.len() != field_count {
        return Err(err("PCD FIELDS/SIZE/TYPE/COUNT length mismatch"));
    }

    let mut scalar = 0usize;
    let mut byte_offset = 0usize;
    let mut x_info: Option<(usize, usize, CoordType)> = None;
    let mut y_info: Option<(usize, usize, CoordType)> = None;
    let mut z_info: Option<(usize, usize, CoordType)> = None;

    for i in 0..field_count {
        let field = header.fields[i].to_ascii_lowercase();
        let count = counts[i];
        let size = sizes[i];
        let ty = types[i].as_str();
        let valid_type_size = match ty {
            "F" => size == 4 || size == 8,
            "I" | "U" => matches!(size, 1 | 2 | 4 | 8),
            _ => false,
        };
        if count == 0 || size == 0 || !valid_type_size {
            return Err(err("PCD field layout is invalid"));
        }
        let field_bytes = size
            .checked_mul(count)
            .ok_or_else(|| err("PCD field byte size overflow"))?;
        if count > MAX_SCALARS
            || scalar > MAX_SCALARS - count
            || byte_offset > MAX_STRIDE_BYTES.saturating_sub(field_bytes)
        {
            return Err(err("PCD field layout exceeds parser limits"));
        }
        if matches!(field.as_str(), "x" | "y" | "z") {
            let coord_type = match (count, ty, size) {
                (1, "F", 4) => CoordType::F32,
                (1, "F", 8) => CoordType::F64,
                _ => return Err(err("PCD x/y/z fields must be scalar float32 or float64")),
            };
            let target = match field.as_str() {
                "x" => &mut x_info,
                "y" => &mut y_info,
                _ => &mut z_info,
            };
            if target.is_some() {
                return Err(err(format!("PCD contains duplicate {field} field")));
            }
            *target = Some((scalar, byte_offset, coord_type));
        }
        scalar += count;
        byte_offset += field_bytes;
    }

    let (x_scalar, x_byte, x_type) = x_info.ok_or_else(|| err("PCD missing x field"))?;
    let (y_scalar, y_byte, y_type) = y_info.ok_or_else(|| err("PCD missing y field"))?;
    let (z_scalar, z_byte, z_type) = z_info.ok_or_else(|| err("PCD missing z field"))?;

    Ok(ScalarLayout {
        byte_stride: byte_offset,
        x_scalar,
        y_scalar,
        z_scalar,
        x_byte,
        y_byte,
        z_byte,
        x_type,
        y_type,
        z_type,
    })
}

#[inline]
fn read_coord(bytes: &[u8], offset: usize, ty: CoordType) -> f64 {
    match ty {
        CoordType::F32 => f32::from_le_bytes([
            bytes[offset],
            bytes[offset + 1],
            bytes[offset + 2],
            bytes[offset + 3],
        ]) as f64,
        CoordType::F64 => f64::from_le_bytes([
            bytes[offset],
            bytes[offset + 1],
            bytes[offset + 2],
            bytes[offset + 3],
            bytes[offset + 4],
            bytes[offset + 5],
            bytes[offset + 6],
            bytes[offset + 7],
        ]),
    }
}

#[inline]
fn coord_size(ty: CoordType) -> usize {
    match ty {
        CoordType::F32 => 4,
        CoordType::F64 => 8,
    }
}

fn parse_ascii_lines(text: &str, layout: &ScalarLayout, mut push: impl FnMut(f64, f64, f64)) {
    let max_idx = layout.x_scalar.max(layout.y_scalar).max(layout.z_scalar);
    // Common fast path: x, y, z are the first three columns (indices 0, 1, 2).
    if layout.x_scalar == 0 && layout.y_scalar == 1 && layout.z_scalar == 2 {
        for line in text.lines() {
            let mut it = line.split_ascii_whitespace();
            let (Some(sx), Some(sy), Some(sz)) = (it.next(), it.next(), it.next()) else {
                continue;
            };
            if let (Ok(x), Ok(y), Ok(z)) = (sx.parse::<f64>(), sy.parse::<f64>(), sz.parse::<f64>())
            {
                push(x, y, z);
            }
        }
        return;
    }
    let mut values = Vec::with_capacity(max_idx + 1);
    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        values.clear();
        let mut parsed_ok = true;
        for token in trimmed.split_ascii_whitespace() {
            if let Ok(v) = token.parse::<f64>() {
                values.push(v);
                if values.len() > max_idx {
                    break;
                }
            } else {
                parsed_ok = false;
                break;
            }
        }
        if !parsed_ok || values.len() <= max_idx {
            continue;
        }
        push(
            values[layout.x_scalar],
            values[layout.y_scalar],
            values[layout.z_scalar],
        );
    }
}

fn load_ascii(
    payload: &[u8],
    header: &PcdHeader,
    layout: &ScalarLayout,
    resolution: f64,
) -> Result<PcdVoxelMap, PcdError> {
    let text = std::str::from_utf8(payload)
        .map_err(|_| err("PCD ascii payload contains non-UTF-8 bytes"))?;
    if !can_pack_resolution(resolution) {
        let mut acc = VoxelAccumulator::new(resolution, header.points);
        parse_ascii_lines(text, layout, |x, y, z| acc.push(x, y, z));
        return Ok(acc.finish());
    }
    let est_points = if header.points > 0 {
        header.points
    } else {
        payload.len() / 24
    };
    let threads = pcd_worker_count(est_points);
    if threads <= 1 || payload.len() < 1_048_576 {
        let mut acc = PackedVoxelAccumulator::new(resolution, est_points);
        parse_ascii_lines(text, layout, |x, y, z| acc.push(x, y, z));
        return Ok(acc.finish());
    }

    // Split UTF-8 payload strictly on ASCII '\n' byte boundaries across workers.
    let bytes = text.as_bytes();
    let mut cuts = Vec::with_capacity(threads + 1);
    cuts.push(0usize);
    let step = bytes.len() / threads;
    for t in 1..threads {
        let target = t * step;
        let prev = *cuts.last().unwrap();
        if target <= prev || target >= bytes.len() {
            continue;
        }
        if let Some(rel) = bytes[target..].iter().position(|&b| b == b'\n') {
            let cut = target + rel + 1;
            if cut > prev && cut < bytes.len() {
                cuts.push(cut);
            }
        }
    }
    cuts.push(bytes.len());

    let partials: Vec<PackedVoxelAccumulator> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(cuts.len().saturating_sub(1));
        for w in cuts.windows(2) {
            let chunk = &text[w[0]..w[1]];
            let chunk_hint = est_points / (cuts.len() - 1).max(1);
            handles.push(scope.spawn(move || {
                let mut acc = PackedVoxelAccumulator::new(resolution, chunk_hint);
                parse_ascii_lines(chunk, layout, |x, y, z| acc.push(x, y, z));
                acc
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("PCD ascii worker panicked"))
            .collect()
    });
    let mut iter = partials.into_iter();
    let mut merged = iter
        .next()
        .unwrap_or_else(|| PackedVoxelAccumulator::new(resolution, 0));
    for part in iter {
        merged.merge_from(part);
    }
    Ok(merged.finish())
}

fn pcd_worker_count(point_count: usize) -> usize {
    if point_count < PARALLEL_POINT_THRESHOLD {
        return 1;
    }
    std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(MAX_PCD_THREADS)
        .min(point_count / 50_000)
        .max(1)
}

fn load_binary(
    payload: &[u8],
    header: &PcdHeader,
    layout: &ScalarLayout,
    resolution: f64,
) -> Result<PcdVoxelMap, PcdError> {
    if layout.byte_stride == 0 {
        return Err(err("PCD binary stride is invalid"));
    }
    let available = payload.len() / layout.byte_stride;
    // PCL's binary writer pads the file to a page boundary after the declared
    // points, so trailing bytes are ignored once POINTS bounds the payload.
    let point_count = if header.points_declared {
        if header.points > available {
            return Err(err("PCD binary payload does not match declared point count"));
        }
        header.points
    } else {
        if payload.len() % layout.byte_stride != 0 {
            return Err(err("PCD binary payload does not match its stride"));
        }
        available
    };
    if !can_pack_resolution(resolution) {
        let mut acc = VoxelAccumulator::new(resolution, point_count);
        for i in 0..point_count {
            let base = i * layout.byte_stride;
            let x = read_coord(payload, base + layout.x_byte, layout.x_type);
            let y = read_coord(payload, base + layout.y_byte, layout.y_type);
            let z = read_coord(payload, base + layout.z_byte, layout.z_type);
            acc.push(x, y, z);
        }
        return Ok(acc.finish());
    }

    let threads = pcd_worker_count(point_count);
    let stride = layout.byte_stride;
    let (xb, yb, zb) = (layout.x_byte, layout.y_byte, layout.z_byte);
    let (xt, yt, zt) = (layout.x_type, layout.y_type, layout.z_type);
    if threads <= 1 {
        let mut acc = PackedVoxelAccumulator::new(resolution, point_count);
        for i in 0..point_count {
            let base = i * stride;
            acc.push(
                read_coord(payload, base + xb, xt),
                read_coord(payload, base + yb, yt),
                read_coord(payload, base + zb, zt),
            );
        }
        return Ok(acc.finish());
    }

    let chunk_pts = (point_count + threads - 1) / threads;
    let partials: Vec<PackedVoxelAccumulator> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(threads);
        for t in 0..threads {
            let start = t * chunk_pts;
            if start >= point_count {
                break;
            }
            let end = (start + chunk_pts).min(point_count);
            handles.push(scope.spawn(move || {
                let mut acc = PackedVoxelAccumulator::new(resolution, end - start);
                for i in start..end {
                    let base = i * stride;
                    acc.push(
                        read_coord(payload, base + xb, xt),
                        read_coord(payload, base + yb, yt),
                        read_coord(payload, base + zb, zt),
                    );
                }
                acc
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("PCD binary worker panicked"))
            .collect()
    });
    let mut iter = partials.into_iter();
    let mut merged = iter
        .next()
        .unwrap_or_else(|| PackedVoxelAccumulator::new(resolution, 0));
    for part in iter {
        merged.merge_from(part);
    }
    Ok(merged.finish())
}

// LZF decompression as used by PCL (liblzf format).
fn lzf_decompress(input: &[u8], out_size: usize) -> Result<Vec<u8>, PcdError> {
    let mut out = Vec::with_capacity(out_size);
    let mut ip = 0usize;
    while ip < input.len() {
        let control = input[ip] as usize;
        ip += 1;
        if control < 32 {
            let length = control + 1;
            if ip + length > input.len() || out.len() + length > out_size {
                return Err(err("PCD binary_compressed literal run out of bounds"));
            }
            out.extend_from_slice(&input[ip..ip + length]);
            ip += length;
            continue;
        }
        let mut length = control >> 5;
        if length == 7 {
            if ip >= input.len() {
                return Err(err("PCD binary_compressed length byte truncated"));
            }
            length += input[ip] as usize;
            ip += 1;
        }
        if ip >= input.len() {
            return Err(err("PCD binary_compressed offset byte truncated"));
        }
        let back = ((control & 0x1f) << 8) + input[ip] as usize + 1;
        ip += 1;
        length += 2;
        if back > out.len() || out.len() + length > out_size {
            return Err(err("PCD binary_compressed back-reference out of bounds"));
        }
        if back >= length {
            let start = out.len() - back;
            out.extend_from_within(start..start + length);
        } else if back == 1 {
            let byte = out[out.len() - 1];
            out.resize(out.len() + length, byte);
        } else {
            for _ in 0..length {
                let byte = out[out.len() - back];
                out.push(byte);
            }
        }
    }
    if out.len() != out_size {
        return Err(err("PCD binary_compressed decompressed size mismatch"));
    }
    Ok(out)
}

fn load_binary_compressed(
    payload: &[u8],
    header: &PcdHeader,
    layout: &ScalarLayout,
    resolution: f64,
) -> Result<PcdVoxelMap, PcdError> {
    if payload.len() < 8 {
        return Err(err("PCD binary_compressed header is truncated"));
    }
    let compressed_size =
        u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]) as usize;
    let uncompressed_size =
        u32::from_le_bytes([payload[4], payload[5], payload[6], payload[7]]) as usize;
    let point_count = if header.points_declared {
        header.points
    } else {
        0
    };
    let expected = point_count
        .checked_mul(layout.byte_stride)
        .ok_or_else(|| err("PCD binary_compressed point count overflow"))?;
    if uncompressed_size != expected {
        return Err(err(
            "PCD binary_compressed size does not match its fields and point count",
        ));
    }
    if compressed_size > payload.len() - 8 {
        return Err(err("PCD binary_compressed payload is truncated"));
    }
    let data = lzf_decompress(&payload[8..8 + compressed_size], uncompressed_size)?;
    let x_base = point_count * layout.x_byte;
    let y_base = point_count * layout.y_byte;
    let z_base = point_count * layout.z_byte;
    let x_step = coord_size(layout.x_type);
    let y_step = coord_size(layout.y_type);
    let z_step = coord_size(layout.z_type);

    if !can_pack_resolution(resolution) {
        let mut acc = VoxelAccumulator::new(resolution, point_count);
        for i in 0..point_count {
            let x = read_coord(&data, x_base + i * x_step, layout.x_type);
            let y = read_coord(&data, y_base + i * y_step, layout.y_type);
            let z = read_coord(&data, z_base + i * z_step, layout.z_type);
            acc.push(x, y, z);
        }
        return Ok(acc.finish());
    }

    let threads = pcd_worker_count(point_count);
    let (xt, yt, zt) = (layout.x_type, layout.y_type, layout.z_type);
    if threads <= 1 {
        let mut acc = PackedVoxelAccumulator::new(resolution, point_count);
        for i in 0..point_count {
            acc.push(
                read_coord(&data, x_base + i * x_step, xt),
                read_coord(&data, y_base + i * y_step, yt),
                read_coord(&data, z_base + i * z_step, zt),
            );
        }
        return Ok(acc.finish());
    }

    let data_ref = data.as_slice();
    let chunk_pts = (point_count + threads - 1) / threads;
    let partials: Vec<PackedVoxelAccumulator> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(threads);
        for t in 0..threads {
            let start = t * chunk_pts;
            if start >= point_count {
                break;
            }
            let end = (start + chunk_pts).min(point_count);
            handles.push(scope.spawn(move || {
                let mut acc = PackedVoxelAccumulator::new(resolution, end - start);
                for i in start..end {
                    acc.push(
                        read_coord(data_ref, x_base + i * x_step, xt),
                        read_coord(data_ref, y_base + i * y_step, yt),
                        read_coord(data_ref, z_base + i * z_step, zt),
                    );
                }
                acc
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("PCD compressed worker panicked"))
            .collect()
    });
    let mut iter = partials.into_iter();
    let mut merged = iter
        .next()
        .unwrap_or_else(|| PackedVoxelAccumulator::new(resolution, 0));
    for part in iter {
        merged.merge_from(part);
    }
    Ok(merged.finish())
}

/// Parse a PCD buffer and voxelize all finite points directly into sorted,
/// deduplicated integer cells at `resolution` meters.
pub fn load_pcd_voxels_from_bytes(bytes: &[u8], resolution: f64) -> Result<PcdVoxelMap, PcdError> {
    if !resolution.is_finite() || resolution <= 0.0 {
        return Err(err("PCD voxelization resolution must be positive and finite"));
    }
    let (header, data_offset) = parse_header(bytes)?;
    let layout = build_layout(&header)?;
    let payload = &bytes[data_offset..];
    match header.data.as_str() {
        "ascii" => load_ascii(payload, &header, &layout, resolution),
        "binary" => load_binary(payload, &header, &layout, resolution),
        "binary_compressed" => load_binary_compressed(payload, &header, &layout, resolution),
        other => Err(err(format!("unsupported PCD DATA format: {other}"))),
    }
}

/// Read a PCD file from disk and voxelize it directly into integer cells.
pub fn load_pcd_voxels_from_path(
    path: impl AsRef<Path>,
    resolution: f64,
) -> Result<PcdVoxelMap, PcdError> {
    let bytes = std::fs::read(path.as_ref())
        .map_err(|e| err(format!("failed to read PCD {:?}: {e}", path.as_ref())))?;
    load_pcd_voxels_from_bytes(&bytes, resolution)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ascii_pcd_parses_filters_and_voxelizes() {
        let pcd = b"# comment\n\
VERSION 0.7\n\
FIELDS intensity x y z\n\
SIZE 4 4 4 4\n\
TYPE F F F F\n\
COUNT 1 1 1 1\n\
WIDTH 6\n\
HEIGHT 1\n\
POINTS 6\n\
DATA ascii\n\
10.0 0.05 0.15 0.01\n\
11.0 0.12 0.08 -0.02\n\
12.0 0.19 0.02 0.19\n\
14.0 0.45 -0.10 1.25\n\
16.0 nan 0.0 0.0\n\
18.0 2500.0 0.0 0.0\n";
        let map = load_pcd_voxels_from_bytes(pcd, 0.20).unwrap();
        assert_eq!(map.point_count, 4);
        assert_eq!(
            map.occupied,
            vec![
                SurfaceCell::new(0, 0, -1),
                SurfaceCell::new(0, 0, 0),
                SurfaceCell::new(2, -1, 5),
            ]
        );
        assert!((map.bounds.min.x - 0.05).abs() < 1e-6);
        assert!((map.bounds.max.x - 0.45).abs() < 1e-6);
        assert!((map.bounds.min.y - (-0.10)).abs() < 1e-6);
        assert!((map.bounds.max.z - 1.25).abs() < 1e-6);
    }

    #[test]
    fn binary_pcd_handles_extra_fields_and_pcl_page_padding() {
        let mut bytes = Vec::from(
            b"VERSION 0.7\n\
FIELDS z y x intensity\n\
SIZE 4 4 4 4\n\
TYPE F F F F\n\
COUNT 1 1 1 1\n\
WIDTH 2\n\
HEIGHT 1\n\
POINTS 2\n\
DATA binary\n"
                .as_slice(),
        );
        for &(z, y, x, intensity) in &[(0.1f32, 0.25f32, -0.05f32, 1.0f32), (2.4, -0.5, 1.05, 2.0)]
        {
            bytes.extend_from_slice(&z.to_le_bytes());
            bytes.extend_from_slice(&y.to_le_bytes());
            bytes.extend_from_slice(&x.to_le_bytes());
            bytes.extend_from_slice(&intensity.to_le_bytes());
        }
        // Trailing page padding emitted by PCL binary writer.
        bytes.extend_from_slice(&[0u8; 37]);

        let map = load_pcd_voxels_from_bytes(&bytes, 0.20).unwrap();
        assert_eq!(map.point_count, 2);
        assert_eq!(
            map.occupied,
            vec![SurfaceCell::new(-1, 1, 0), SurfaceCell::new(5, -3, 11)]
        );
    }

    #[test]
    fn z_quantization_aligns_flat_floor_stairs_and_multifloor() {
        let pcd = b"VERSION 0.7\n\
FIELDS x y z\n\
SIZE 4 4 4\n\
TYPE F F F\n\
COUNT 1 1 1\n\
DATA ascii\n\
0.10 0.10 -0.04\n\
0.10 0.10 0.00\n\
0.10 0.10 0.04\n\
0.30 0.10 0.10\n\
0.50 0.10 0.20\n\
0.70 0.10 0.40\n\
0.10 0.10 1.80\n\
0.10 0.10 3.60\n";
        let res = 0.20;
        let map = load_pcd_voxels_from_bytes(pcd, res).unwrap();
        assert_eq!(
            map.occupied,
            vec![
                // Noisy z=0.0 floor stays in one layer cz=-1 (top = 0.00 m),
                // stacked below floor 2 (cz=8, top = 1.80 m) and floor 3 (cz=17, top = 3.60 m).
                SurfaceCell::new(0, 0, -1),
                SurfaceCell::new(0, 0, 8),
                SurfaceCell::new(0, 0, 17),
                // Wall/curb hit at z=0.10 separates cleanly into cz=0 above the floor.
                SurfaceCell::new(1, 0, 0),
                // Stair treads at z=0.20 and z=0.40 align to cz=0 (top 0.20) and cz=1 (top 0.40).
                SurfaceCell::new(2, 0, 0),
                SurfaceCell::new(3, 0, 1),
            ]
        );
    }

    #[test]
    fn suppresses_sparse_lidar_noise_cap_above_dense_surface_while_keeping_walls() {
        let mut pcd = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
        );
        // Column (0, 0): dense lower floor (400 hits at z=0.03 -> cz=-1) + 2 noise-tail hits (z=0.11 -> cz=0),
        // stacked under dense upper floor (500 hits at z=3.60 -> cz=17) + 1 noise-tail hit (z=3.703 -> cz=18).
        for _ in 0..400 {
            pcd.push_str("0.10 0.10 0.03\n");
        }
        pcd.push_str("0.10 0.10 0.11\n0.10 0.10 0.114\n");
        for _ in 0..500 {
            pcd.push_str("0.10 0.10 3.60\n");
        }
        pcd.push_str("0.10 0.10 3.703\n");
        // Column (1, 0): dense floor + real vertical wall (1 hit in cz=0 AND 1 hit in cz=1) -> must stay!
        for _ in 0..400 {
            pcd.push_str("0.30 0.10 0.00\n");
        }
        pcd.push_str("0.30 0.10 0.12\n0.30 0.10 0.32\n");
        // Column (2, 0): dense floor + real low curb (25 hits in cz=0 = 6.25% >= 5%) -> must stay!
        for _ in 0..400 {
            pcd.push_str("0.50 0.10 0.00\n");
        }
        for _ in 0..25 {
            pcd.push_str("0.50 0.10 0.14\n");
        }
        // Column (3, 0): sparse synthetic cloud (4 hits in cz=-1, 1 hit in cz=0) -> must stay!
        for _ in 0..4 {
            pcd.push_str("0.70 0.10 0.00\n");
        }
        pcd.push_str("0.70 0.10 0.12\n");

        let map = load_pcd_voxels_from_bytes(pcd.as_bytes(), 0.20).unwrap();
        assert_eq!(
            map.occupied,
            vec![
                SurfaceCell::new(0, 0, -1),
                SurfaceCell::new(0, 0, 17),
                SurfaceCell::new(1, 0, -1),
                SurfaceCell::new(1, 0, 0),
                SurfaceCell::new(1, 0, 1),
                SurfaceCell::new(2, 0, -1),
                SurfaceCell::new(2, 0, 0),
                SurfaceCell::new(3, 0, -1),
                SurfaceCell::new(3, 0, 0),
            ]
        );
    }

    #[test]
    fn binary_compressed_lzf_decodes_literals_and_overlapping_backrefs() {
        // 3 identical points in field-major layout: [x0,x1,x2][y0,y1,y2][z0,z1,z2] = 36 bytes.
        let mut raw = Vec::new();
        for &v in &[1.0f32, 1.0, 1.0, 2.0, 2.0, 2.0, 0.5, 0.5, 0.5] {
            raw.extend_from_slice(&v.to_le_bytes());
        }
        // Encode with LZF: 4-byte literal (x0) + 8-byte backref (x1,x2, dist=4) + ...
        let mut compressed = Vec::new();
        for chunk in 0..3 {
            let base = chunk * 12;
            compressed.push(3u8); // literal run of 4 bytes
            compressed.extend_from_slice(&raw[base..base + 4]);
            // backref: length=8 => (len-2)=6 => top 3 bits = 6 << 5, back=4 => (back-1)=3
            compressed.push((6u8 << 5) | 0u8);
            compressed.push(3u8);
        }
        let mut bytes = Vec::from(
            b"VERSION 0.7\n\
FIELDS x y z\n\
SIZE 4 4 4\n\
TYPE F F F\n\
COUNT 1 1 1\n\
WIDTH 3\n\
HEIGHT 1\n\
POINTS 3\n\
DATA binary_compressed\n"
                .as_slice(),
        );
        bytes.extend_from_slice(&(compressed.len() as u32).to_le_bytes());
        bytes.extend_from_slice(&(raw.len() as u32).to_le_bytes());
        bytes.extend_from_slice(&compressed);

        let map = load_pcd_voxels_from_bytes(&bytes, 0.20).unwrap();
        assert_eq!(map.point_count, 3);
        assert_eq!(map.occupied, vec![SurfaceCell::new(5, 10, 2)]);
    }

    #[test]
    fn malformed_pcd_is_rejected() {
        assert!(load_pcd_voxels_from_bytes(b"DATA binary\n", 0.20).is_err());
        assert!(load_pcd_voxels_from_bytes(
            b"FIELDS x y\nSIZE 4 4\nTYPE F F\nPOINTS 0\nDATA ascii\n",
            0.20
        )
        .is_err());
        assert!(load_pcd_voxels_from_bytes(
            b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 2\nDATA binary\nshort",
            0.20
        )
        .is_err());
        assert!(load_pcd_voxels_from_bytes(
            b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 1\nDATA binary\n123456789012",
            0.0
        )
        .is_err());
    }

    #[test]
    fn voxelization_matches_division_indexing_and_snapped_bounds() {
        for &res in &[0.05_f64, 0.10, 0.20] {
            let coords = [
                -2.80_f64, -1.40, -0.70, -0.30, 0.00, 0.15, 0.30, 0.35, 0.60, 0.70, 1.20, 1.40,
                2.40, 2.80,
            ];
            let mut pcd = String::from(
                "VERSION 0.7\nFIELDS x y z\nSIZE 8 8 8\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
            );
            for &v in &coords {
                pcd.push_str(&format!("{v:.2} {v:.2} 0.00\n"));
            }
            let map = load_pcd_voxels_from_bytes(pcd.as_bytes(), res).unwrap();
            let mut expected: Vec<SurfaceCell> = coords
                .iter()
                .map(|&v| {
                    SurfaceCell::new(
                        (v / res).floor() as i32,
                        (v / res).floor() as i32,
                        (0.0_f64 / res - 0.5).floor() as i32,
                    )
                })
                .collect();
            expected.sort_unstable();
            expected.dedup();
            assert_eq!(map.occupied, expected, "resolution={res}");

            // Every occupied voxel center must stay inside division-snapped bounds.
            let min_x = (map.bounds.min.x / res).floor() * res;
            let max_x = ((map.bounds.max.x / res).floor() + 1.0) * res;
            let min_z = (map.bounds.min.z / res - 0.5).floor() * res;
            let max_z = ((map.bounds.max.z / res - 0.5).floor() + 1.0) * res;
            for cell in &map.occupied {
                let cx = (cell.x as f64 + 0.5) * res;
                let cz = (cell.z as f64 + 0.5) * res;
                assert!(
                    cx >= min_x && cx < max_x,
                    "res={res} cell={cell:?} center x={cx} outside [{min_x}, {max_x})"
                );
                assert!(
                    cz >= min_z && cz < max_z,
                    "res={res} cell={cell:?} center z={cz} outside [{min_z}, {max_z})"
                );
            }
        }
        // Regression for r=0.10, max_x=0.30 where 0.30*10.0=3.0 disagreed with floor(0.30/0.10)=2.
        let pcd = b"VERSION 0.7\nFIELDS x y z\nSIZE 8 8 8\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n\
0.05 0.05 0.00\n\
0.30 0.30 0.00\n";
        let map = load_pcd_voxels_from_bytes(pcd, 0.10).unwrap();
        assert_eq!(
            map.occupied,
            vec![SurfaceCell::new(0, 0, -1), SurfaceCell::new(2, 2, -1)]
        );
    }

    #[test]
    fn parallel_packed_binary_and_unpacked_fallback_match_scalar_accumulator() {
        // Build 120,000 points (> PARALLEL_POINT_THRESHOLD) with repeated runs and
        // multi-floor Z layers so parallel packed binary matches scalar bit-for-bit.
        let n = 120_000usize;
        let mut pcd = format!(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA binary\n"
        )
        .into_bytes();
        let mut scalar = VoxelAccumulator::new(0.20, n);
        for i in 0..n {
            let group = i / 6;
            let x = ((group % 80) as f32) * 0.20 + 0.05;
            let y = (((group / 80) % 50) as f32) * 0.20 - 5.0;
            let z = if group % 7 == 0 { 3.60_f32 } else { 0.00_f32 };
            pcd.extend_from_slice(&x.to_le_bytes());
            pcd.extend_from_slice(&y.to_le_bytes());
            pcd.extend_from_slice(&z.to_le_bytes());
            scalar.push(x as f64, y as f64, z as f64);
        }
        let expected = scalar.finish();
        let got = load_pcd_voxels_from_bytes(&pcd, 0.20).expect("parallel packed binary");
        assert_eq!(got.point_count, expected.point_count);
        assert_eq!(got.bounds, expected.bounds);
        assert_eq!(got.occupied, expected.occupied);

        // Resolution < 0.002 exercises the unpacked SurfaceCell fallback cleanly.
        let tiny_pcd = b"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n\
1500.0 0.0 0.0\n\
-1500.0 0.0 0.0\n";
        assert!(!can_pack_resolution(0.001));
        let fallback = load_pcd_voxels_from_bytes(tiny_pcd, 0.001).expect("unpacked fallback");
        assert_eq!(fallback.point_count, 2);
        assert_eq!(fallback.occupied.len(), 2);
    }

    // Isolated 1-3pt floating noise voxels above a dense floor are dropped while
    // vertically connected obstacles and dense overhangs remain intact.
    #[test]
    fn drops_isolated_floating_speckles_keeps_real_obstacles() {
        let mut pts = Vec::new();
        // Column (0, 0): dense floor at cz=-3 (z=-0.41, 30 pts) + 2-pt floating speckle at cz=-1 (z=-0.01).
        for i in 0..30 {
            pts.push((0.05 + (i % 5) as f64 * 0.01, 0.05, -0.41));
        }
        pts.push((0.08, 0.08, -0.01));
        pts.push((0.09, 0.08, -0.01));

        // Column (1, 0): dense floor at cz=-3 (30 pts) + dense 6-pt table edge at cz=-1 (kept).
        for i in 0..30 {
            pts.push((0.25 + (i % 5) as f64 * 0.01, 0.05, -0.41));
        }
        for i in 0..6 {
            pts.push((0.25 + i as f64 * 0.01, 0.08, -0.01));
        }

        // Column (2, 0): dense floor at cz=-3 (30 pts) + connected post at cz=-2 & cz=-1 (2 pts each -> 4 pts total, kept).
        for i in 0..30 {
            pts.push((0.45 + (i % 5) as f64 * 0.01, 0.05, -0.41));
        }
        pts.push((0.48, 0.08, -0.21));
        pts.push((0.49, 0.08, -0.21));
        pts.push((0.48, 0.08, -0.01));
        pts.push((0.49, 0.08, -0.01));

        // Column (3, 0): dense floor at cz=-3 (35 pts) + 2-pt floor-bleed cap at cz=-2 (dropped).
        for i in 0..35 {
            pts.push((0.65 + (i % 5) as f64 * 0.01, 0.05, -0.41));
        }
        pts.push((0.68, 0.08, -0.21));
        pts.push((0.69, 0.08, -0.21));

        // Column (4, 0): dense floor at cz=-3 (50 pts) + floating 2-cell 1+1 sparse noise streak at cz=0 & cz=1 (dropped).
        for i in 0..50 {
            pts.push((0.85 + (i % 5) as f64 * 0.01, 0.05, -0.41));
        }
        pts.push((0.88, 0.08, 0.19));
        pts.push((0.88, 0.08, 0.39));

        let mut pcd = format!(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {}\nHEIGHT 1\nPOINTS {}\nDATA ascii\n",
            pts.len(),
            pts.len()
        );
        let mut scalar = VoxelAccumulator::new(0.20, pts.len());
        for &(x, y, z) in &pts {
            pcd.push_str(&format!("{x:.3} {y:.3} {z:.3}\n"));
            scalar.push(x, y, z);
        }
        let packed = load_pcd_voxels_from_bytes(pcd.as_bytes(), 0.20).expect("packed load");
        let unpacked = scalar.finish();
        assert_eq!(packed.occupied, unpacked.occupied);

        assert!(packed.occupied.contains(&SurfaceCell::new(0, 0, -3)));
        assert!(
            !packed.occupied.contains(&SurfaceCell::new(0, 0, -1)),
            "isolated 2-pt speckle above dense floor must be pruned"
        );
        assert!(
            packed.occupied.contains(&SurfaceCell::new(1, 0, -1)),
            "dense 6-pt overhang must be kept"
        );
        assert!(
            packed.occupied.contains(&SurfaceCell::new(2, 0, -2))
                && packed.occupied.contains(&SurfaceCell::new(2, 0, -1)),
            "vertically connected 4-pt post must be kept"
        );
        assert!(
            !packed.occupied.contains(&SurfaceCell::new(3, 0, -2)),
            "2-pt floor-bleed cap above 35-pt floor must be pruned"
        );
        assert!(
            !packed.occupied.contains(&SurfaceCell::new(4, 0, 0))
                && !packed.occupied.contains(&SurfaceCell::new(4, 0, 1)),
            "floating 2-cell 1+1 sparse noise streak above 50-pt floor must be pruned"
        );
    }

    // Parallel line-sharded ASCII PCD (>1 MB, >100k pts) matches scalar accumulator bit-for-bit.
    #[test]
    fn parallel_ascii_pcd_matches_scalar() {
        let n = 105_000usize;
        let mut pcd = String::with_capacity(n * 22 + 128);
        pcd.push_str(&format!(
            "VERSION 0.7\nFIELDS X Y Z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA ascii\n"
        ));
        let mut scalar = VoxelAccumulator::new(0.20, n);
        for i in 0..n {
            let g = i / 5;
            let x = (((g % 90) as i32) * 20 + 5) as f64 / 100.0;
            let y = ((((g / 90) % 60) as i32) * 20 - 400) as f64 / 100.0;
            let z = if g % 9 == 0 { 2.4 } else { 0.0 };
            use std::fmt::Write;
            let _ = writeln!(pcd, "{x:.2} {y:.2} {z:.2}");
            scalar.push(x, y, z);
        }
        assert!(pcd.len() > 1_048_576);
        let expected = scalar.finish();
        let got = load_pcd_voxels_from_bytes(pcd.as_bytes(), 0.20).expect("parallel ascii");
        assert_eq!(got.point_count, expected.point_count);
        assert_eq!(got.bounds, expected.bounds);
        assert_eq!(got.occupied, expected.occupied);
    }
}
