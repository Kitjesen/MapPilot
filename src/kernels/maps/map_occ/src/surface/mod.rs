#![forbid(unsafe_code)]

//! Pure-Rust 3D surface index and bounded-hole support completion kernel.
//!
//! Adapted from LingTu's C++ `SurfaceIndex` (see `src/maps/SURFACE_NOTICE`):
//! ingests 3D point clouds or multi-resolution voxel spans into compressed
//! per-column sorted height levels and 8x8 XY bitmask acceleration blocks,
//! extracts headroom-cleared surfaces, fills bounded planar holes with exact
//! 2D squared Euclidean distance checks and optional known-free exclusion,
//! and supports deterministic binary serialization and JSON preview output.

use lingtu_map_io::common::{
    fast_map_with_capacity, fast_set_with_capacity, FastHashMap, FastHashSet, MapError, MapResult,
};


mod build;
mod query;
#[cfg(test)]
mod tests;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct LtMapSurfaceCell {
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LtMapSurfaceVoxelSpan {
    pub x0: i32,
    pub y0: i32,
    pub z0: i32,
    pub span: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapSurfaceBuildOptions {
    pub resolution: f64,
    pub headroom: f64,
    pub radius: f64,
    pub max_hole_area_m2: f64,
    pub max_slope: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapSurfaceStats {
    pub observed_surfaces: usize,
    pub inferred_surfaces: usize,
    pub bounded_holes: usize,
    pub filled_holes: usize,
    pub free_rejected: usize,
    pub resolution: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapSurfacePreviewOptions {
    pub headroom_m: f64,
    pub radius_m: f64,
    pub max_hole_area_m2: f64,
    pub max_slope: f64,
    pub content_epoch: i64,
    pub max_points: usize,
}

const DEFAULT_PREVIEW_MAX_POINTS: usize = 30_000;
const COORD_LIMIT_F64: f64 = (i32::MAX - 2) as f64;
const COORD_MIN_F64: f64 = (i32::MIN + 2) as f64;

#[inline(always)]
fn pack_xy(x: i32, y: i32) -> u64 {
    ((x as u32 as u64) << 32) | (y as u32 as u64)
}

#[inline(always)]
fn block_coord(cell: i32) -> i32 {
    cell >> 3
}

/// Compact CSR storage of sorted unique Z levels per `(x, y)` column.
#[derive(Clone, Debug, Default)]
struct ColumnStore {
    index: FastHashMap<u64, u32>,
    coords: Vec<(i32, i32)>,
    ranges: Vec<(u32, u32)>,
    z_values: Vec<i32>,
}

impl ColumnStore {
    #[inline]
    fn get(&self, x: i32, y: i32) -> Option<&[i32]> {
        let &col_id = self.index.get(&pack_xy(x, y))?;
        let (off, len) = self.ranges[col_id as usize];
        let start = off as usize;
        Some(&self.z_values[start..start + len as usize])
    }

    #[inline]
    fn column_count(&self) -> usize {
        self.coords.len()
    }

    fn iter(&self) -> impl Iterator<Item = (i32, i32, &[i32])> + '_ {
        self.coords
            .iter()
            .zip(self.ranges.iter())
            .map(|(&(x, y), &(off, len))| {
                let start = off as usize;
                (x, y, &self.z_values[start..start + len as usize])
            })
    }

    fn from_entries(
        index: FastHashMap<u64, u32>,
        coords: Vec<(i32, i32)>,
        counts: &[u32],
        entries: &[(u32, i32)],
    ) -> MapResult<Self> {
        let num_cols = coords.len();
        let mut offsets = Vec::with_capacity(num_cols + 1);
        let mut total: usize = 0;
        offsets.push(0u32);
        for &c in counts {
            total = total
                .checked_add(c as usize)
                .ok_or_else(|| MapError::overflow("surface column storage overflow"))?;
            if total > u32::MAX as usize {
                return Err(MapError::overflow("surface column storage exceeds u32"));
            }
            offsets.push(total as u32);
        }

        let mut raw_z = vec![0i32; total];
        let mut write_pos = offsets[..num_cols].to_vec();
        for &(col_id, z) in entries {
            let slot = &mut write_pos[col_id as usize];
            raw_z[*slot as usize] = z;
            *slot += 1;
        }

        let mut ranges = Vec::with_capacity(num_cols);
        let mut write_cursor: usize = 0;
        for c in 0..num_cols {
            let start = offsets[c] as usize;
            let end = offsets[c + 1] as usize;
            let slice = &mut raw_z[start..end];
            slice.sort_unstable();
            let mut prev = 0i32;
            let mut len = 0usize;
            for i in 0..slice.len() {
                let v = slice[i];
                if len == 0 || v != prev {
                    prev = v;
                    slice[len] = v;
                    len += 1;
                }
            }
            if write_cursor != start {
                raw_z.copy_within(start..start + len, write_cursor);
            }
            ranges.push((write_cursor as u32, len as u32));
            write_cursor += len;
        }
        raw_z.truncate(write_cursor);

        Ok(Self {
            index,
            coords,
            ranges,
            z_values: raw_z,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct OccupiedLevel {
    z: i32,
    xy: u64,
}

#[derive(Clone, Copy, Debug)]
struct BoundaryPoint {
    x: f64,
    y: f64,
    z: f64,
}

#[derive(Clone, Copy, Debug, Default)]
struct FittedPlane {
    x: f64,
    y: f64,
    z: f64,
    rms: f64,
    valid: bool,
}

impl FittedPlane {
    #[inline(always)]
    fn at(&self, px: f64, py: f64) -> f64 {
        self.x * px + self.y * py + self.z
    }
}

// Least-squares plane fit relative to hole center; requires 2D XY spread.
fn fit_plane(points: &[BoundaryPoint]) -> FittedPlane {
    if points.len() < 3 {
        return FittedPlane::default();
    }
    let mut mx = 0.0;
    let mut my = 0.0;
    let mut mz = 0.0;
    for p in points {
        mx += p.x;
        my += p.y;
        mz += p.z;
    }
    let n = points.len() as f64;
    mx /= n;
    my /= n;
    mz /= n;

    let mut xx = 0.0;
    let mut yy = 0.0;
    let mut xy = 0.0;
    let mut xz = 0.0;
    let mut yz = 0.0;
    for p in points {
        let x = p.x - mx;
        let y = p.y - my;
        let z = p.z - mz;
        xx += x * x;
        yy += y * y;
        xy += x * y;
        xz += x * z;
        yz += y * z;
    }
    let eigen_min = (xx + yy - (xx - yy).hypot(2.0 * xy)) / (2.0 * n);
    if eigen_min < 1e-5 {
        return FittedPlane::default();
    }
    let det = xx * yy - xy * xy;
    if det == 0.0 || !det.is_finite() {
        return FittedPlane::default();
    }
    let px = (xz * yy - yz * xy) / det;
    let py = (yz * xx - xz * xy) / det;
    let pz = mz - px * mx - py * my;

    let mut residual = 0.0;
    for p in points {
        let d = p.z - (px * p.x + py * p.y + pz);
        residual += d * d;
    }
    FittedPlane {
        x: px,
        y: py,
        z: pz,
        rms: (residual / n).sqrt(),
        valid: true,
    }
}

#[derive(Default)]
struct EdtScratch {
    row_sq: Vec<i64>,
    dist_sq: Vec<i64>,
    features: Vec<usize>,
    v: Vec<usize>,
    z: Vec<f64>,
}

// Exact 2D separable squared Euclidean distance transform from `rim` over
// `[ox, ox + rw) x [oy, oy + rh)`. Populates `dist_sq` for interior coordinates.
fn compute_exact_rim_dist_sq(
    rim: &[[i32; 2]],
    ox: i32,
    oy: i32,
    rw: usize,
    rh: usize,
    scratch: &mut EdtScratch,
) {
    let area = rw * rh;
    let inf = (rw as i64) * (rw as i64) + (rh as i64) * (rh as i64) + 1;
    scratch.row_sq.clear();
    scratch.row_sq.resize(area, inf);
    scratch.dist_sq.clear();
    scratch.dist_sq.resize(area, inf);

    for q in rim {
        let rx = (q[0] - ox) as usize;
        let ry = (q[1] - oy) as usize;
        scratch.row_sq[ry * rw + rx] = 0;
    }

    for ry in 0..rh {
        let row = &mut scratch.row_sq[ry * rw..(ry + 1) * rw];
        let mut last: isize = -1;
        for (rx, cell) in row.iter_mut().enumerate() {
            if *cell == 0 {
                last = rx as isize;
            } else if last >= 0 {
                let dx = rx as i64 - last as i64;
                *cell = dx * dx;
            }
        }
        last = -1;
        for rx in (0..rw).rev() {
            if row[rx] == 0 {
                last = rx as isize;
            } else if last >= 0 {
                let dx = last as i64 - rx as i64;
                let d2 = dx * dx;
                if d2 < row[rx] {
                    row[rx] = d2;
                }
            }
        }
    }

    if scratch.v.len() < rh {
        scratch.v.resize(rh, 0);
    }
    if scratch.z.len() < rh + 1 {
        scratch.z.resize(rh + 1, 0.0);
    }

    for rx in 1..(rw - 1) {
        scratch.features.clear();
        for ry in 0..rh {
            if scratch.row_sq[ry * rw + rx] < inf {
                scratch.features.push(ry);
            }
        }
        if scratch.features.is_empty() {
            continue;
        }
        let mut k: usize = 0;
        scratch.v[0] = scratch.features[0];
        scratch.z[0] = f64::NEG_INFINITY;
        scratch.z[1] = f64::INFINITY;
        for &q in &scratch.features[1..] {
            let fq = scratch.row_sq[q * rw + rx];
            let mut s;
            loop {
                let vk = scratch.v[k];
                let fvk = scratch.row_sq[vk * rw + rx];
                s = (fq - fvk) as f64 / (2.0 * (q as i64 - vk as i64) as f64)
                    + 0.5 * (q + vk) as f64;
                if s <= scratch.z[k] && k > 0 {
                    k -= 1;
                } else {
                    break;
                }
            }
            k += 1;
            scratch.v[k] = q;
            scratch.z[k] = s;
            scratch.z[k + 1] = f64::INFINITY;
        }
        k = 0;
        for ry in 1..(rh - 1) {
            let dry = ry as f64;
            while scratch.z[k + 1] < dry {
                k += 1;
            }
            let vk = scratch.v[k];
            let dy = ry as i64 - vk as i64;
            scratch.dist_sq[ry * rw + rx] = dy * dy + scratch.row_sq[vk * rw + rx];
        }
    }
}

#[inline]
fn direct_min_rim_dist_sq(p: [i32; 2], rim: &[[i32; 2]]) -> i64 {
    let mut best = i64::MAX;
    for q in rim {
        let dx = (p[0] - q[0]) as i64;
        let dy = (p[1] - q[1]) as i64;
        let d2 = dx * dx + dy * dy;
        if d2 < best {
            best = d2;
        }
    }
    best
}

struct FreeEvidence {
    aligned: Vec<(u32, FastHashSet<(i32, i32, i32)>)>,
    unaligned: Vec<LtMapSurfaceVoxelSpan>,
}

impl FreeEvidence {
    fn from_spans(
        spans: &[LtMapSurfaceVoxelSpan],
        min_x: i32,
        max_x: i32,
        min_y: i32,
        max_y: i32,
        min_z: i32,
        max_z: i32,
    ) -> Self {
        let mut by_shift: [Option<FastHashSet<(i32, i32, i32)>>; 31] =
            std::array::from_fn(|_| None);
        let mut unaligned = Vec::new();
        for &b in spans {
            let span = b.span;
            if span <= 0 {
                continue;
            }
            let x1 = b.x0 as i64 + span as i64 - 1;
            let y1 = b.y0 as i64 + span as i64 - 1;
            let z1 = b.z0 as i64 + span as i64 - 1;
            if b.x0 as i64 > max_x as i64
                || x1 < min_x as i64
                || b.y0 as i64 > max_y as i64
                || y1 < min_y as i64
                || b.z0 as i64 > max_z as i64
                || z1 < min_z as i64
            {
                continue;
            }
            let mask = span - 1;
            if (span & mask) == 0 && (b.x0 & mask) == 0 && (b.y0 & mask) == 0 && (b.z0 & mask) == 0
            {
                let shift = span.trailing_zeros();
                let set = by_shift[shift as usize].get_or_insert_with(|| fast_set_with_capacity(64));
                set.insert((b.x0 >> shift, b.y0 >> shift, b.z0 >> shift));
            } else {
                unaligned.push(b);
            }
        }
        let mut aligned = Vec::new();
        for (shift, slot) in by_shift.into_iter().enumerate() {
            if let Some(set) = slot {
                aligned.push((shift as u32, set));
            }
        }
        Self { aligned, unaligned }
    }

    #[inline]
    fn is_known_free(&self, x: i32, y: i32, z: i32) -> bool {
        for (shift, set) in &self.aligned {
            if set.contains(&(x >> shift, y >> shift, z >> shift)) {
                return true;
            }
        }
        for b in &self.unaligned {
            if x >= b.x0
                && (x as i64) < (b.x0 as i64) + (b.span as i64)
                && y >= b.y0
                && (y as i64) < (b.y0 as i64) + (b.span as i64)
                && z >= b.z0
                && (z as i64) < (b.z0 as i64) + (b.span as i64)
            {
                return true;
            }
        }
        false
    }
}

struct ObservedBand {
    z: i32,
    min_x: i32,
    max_x: i32,
    min_y: i32,
    max_y: i32,
    cells: Vec<(i32, i32)>,
}

/// Immutable observed occupancy and inferred hole-completed surface support.
#[derive(Clone, Debug)]
pub struct SurfaceIndex {
    occupied: ColumnStore,
    inferred: ColumnStore,
    blocks: FastHashMap<u64, Vec<OccupiedLevel>>,
    observed_surfaces: usize,
    inferred_surfaces: usize,
    resolution: f64,
    bounded_holes: usize,
    filled_holes: usize,
    free_rejected: usize,
}

fn validate_build_options(options: &LtMapSurfaceBuildOptions) -> MapResult<()> {
    if !options.resolution.is_finite() || options.resolution <= 0.0 {
        return Err(MapError::invalid_arg("surface resolution must be positive"));
    }
    if !options.headroom.is_finite() || options.headroom < 0.0 {
        return Err(MapError::invalid_arg("surface headroom must be non-negative"));
    }
    if !options.radius.is_finite() || options.radius < 0.0 {
        return Err(MapError::invalid_arg("surface radius must be non-negative"));
    }
    if !options.max_hole_area_m2.is_finite() || options.max_hole_area_m2 < 0.0 {
        return Err(MapError::invalid_arg(
            "surface max_hole_area_m2 must be non-negative",
        ));
    }
    if !options.max_slope.is_finite() || options.max_slope < 0.0 {
        return Err(MapError::invalid_arg("surface max_slope must be non-negative"));
    }
    Ok(())
}

