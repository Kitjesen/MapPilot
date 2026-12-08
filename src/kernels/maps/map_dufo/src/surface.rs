#![forbid(unsafe_code)]

//! Pure-Rust 3D surface index and bounded-hole support completion kernel.
//!
//! Adapted from LingTu's C++ `SurfaceIndex` (see `src/maps/SURFACE_NOTICE`):
//! ingests 3D point clouds or multi-resolution voxel spans into compressed
//! per-column sorted height levels and 8x8 XY bitmask acceleration blocks,
//! extracts headroom-cleared surfaces, fills bounded planar holes with exact
//! 2D squared Euclidean distance checks and optional known-free exclusion,
//! and supports deterministic binary serialization and JSON preview output.

use std::fmt::Write as _;

use lingtu_map_io::common::{
    fast_map_with_capacity, fast_set_with_capacity, format_f64_json, json_escape_into,
    FastHashMap, FastHashSet, LtMapPointXyz, MapError, MapResult,
};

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

impl SurfaceIndex {
    /// Build a `SurfaceIndex` directly from a 3D point cloud (zero-OctoMap path).
    pub fn build_from_points(
        points: &[LtMapPointXyz],
        options: &LtMapSurfaceBuildOptions,
    ) -> MapResult<Self> {
        validate_build_options(options)?;
        let inv = 1.0 / options.resolution;

        // Small direct-mapped voxel dedup cache removes spatial repeats before hashing.
        const CACHE_LEN: usize = 4096;
        let mut cache = vec![(0u64, 0i32, false); CACHE_LEN];
        let est_cols = (points.len() / 16).clamp(64, 1 << 18);
        let mut col_map: FastHashMap<u64, u32> = fast_map_with_capacity(est_cols);
        let mut col_coords: Vec<(i32, i32)> = Vec::with_capacity(est_cols);
        let mut col_counts: Vec<u32> = Vec::with_capacity(est_cols);
        let mut entries: Vec<(u32, i32)> = Vec::with_capacity((points.len() / 4).min(1 << 20));

        for pt in points {
            let px = pt.x as f64;
            let py = pt.y as f64;
            let pz = pt.z as f64;
            if !px.is_finite() || !py.is_finite() || !pz.is_finite() {
                continue;
            }
            let fx = (px * inv).floor();
            let fy = (py * inv).floor();
            let fz = (pz * inv).floor();
            if !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fx)
                || !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fy)
                || !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fz)
            {
                continue;
            }
            let x = fx as i32;
            let y = fy as i32;
            let z = fz as i32;
            let xy = pack_xy(x, y);
            let h = (xy.wrapping_mul(0x9e37_79b9_7f4a_7c15)
                ^ (z as u32 as u64).wrapping_mul(0x517c_c1b7_2722_0a95))
                >> 52;
            let slot = &mut cache[h as usize];
            if slot.2 && slot.0 == xy && slot.1 == z {
                continue;
            }
            *slot = (xy, z, true);

            let col_id = match col_map.get(&xy) {
                Some(&id) => id,
                None => {
                    let id = col_coords.len() as u32;
                    col_map.insert(xy, id);
                    col_coords.push((x, y));
                    col_counts.push(0);
                    id
                }
            };
            col_counts[col_id as usize] += 1;
            entries.push((col_id, z));
        }

        let occupied = ColumnStore::from_entries(col_map, col_coords, &col_counts, &entries)?;
        Self::build_from_occupied(occupied, &[], options)
    }

    /// Build a `SurfaceIndex` from occupied voxel spans and optional known-free spans.
    pub fn build_from_voxels(
        occupied_spans: &[LtMapSurfaceVoxelSpan],
        free_spans: &[LtMapSurfaceVoxelSpan],
        options: &LtMapSurfaceBuildOptions,
    ) -> MapResult<Self> {
        validate_build_options(options)?;
        for b in occupied_spans {
            if b.span <= 0 {
                return Err(MapError::invalid_arg("occupied voxel span must be positive"));
            }
            let _ = b
                .x0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("occupied span x overflow"))?;
            let _ = b
                .y0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("occupied span y overflow"))?;
            let _ = b
                .z0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("occupied span z overflow"))?;
        }
        for b in free_spans {
            if b.span <= 0 {
                return Err(MapError::invalid_arg("free voxel span must be positive"));
            }
            let _ = b
                .x0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("free span x overflow"))?;
            let _ = b
                .y0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("free span y overflow"))?;
            let _ = b
                .z0
                .checked_add(b.span)
                .ok_or_else(|| MapError::overflow("free span z overflow"))?;
        }

        let est_cols = occupied_spans.len().clamp(64, 1 << 18);
        let mut col_map: FastHashMap<u64, u32> = fast_map_with_capacity(est_cols);
        let mut col_coords: Vec<(i32, i32)> = Vec::with_capacity(est_cols);
        let mut col_counts: Vec<u32> = Vec::with_capacity(est_cols);
        let mut entries: Vec<(u32, i32)> = Vec::with_capacity(occupied_spans.len());

        for b in occupied_spans {
            if b.span == 1 {
                let xy = pack_xy(b.x0, b.y0);
                let col_id = match col_map.get(&xy) {
                    Some(&id) => id,
                    None => {
                        let id = col_coords.len() as u32;
                        col_map.insert(xy, id);
                        col_coords.push((b.x0, b.y0));
                        col_counts.push(0);
                        id
                    }
                };
                col_counts[col_id as usize] += 1;
                entries.push((col_id, b.z0));
            } else {
                for x in b.x0..(b.x0 + b.span) {
                    for y in b.y0..(b.y0 + b.span) {
                        let xy = pack_xy(x, y);
                        let col_id = match col_map.get(&xy) {
                            Some(&id) => id,
                            None => {
                                let id = col_coords.len() as u32;
                                col_map.insert(xy, id);
                                col_coords.push((x, y));
                                col_counts.push(0);
                                id
                            }
                        };
                        col_counts[col_id as usize] += b.span as u32;
                        for z in b.z0..(b.z0 + b.span) {
                            entries.push((col_id, z));
                        }
                    }
                }
            }
        }

        let occupied = ColumnStore::from_entries(col_map, col_coords, &col_counts, &entries)?;
        Self::build_from_occupied(occupied, free_spans, options)
    }

    fn build_from_occupied(
        occupied: ColumnStore,
        free_spans: &[LtMapSurfaceVoxelSpan],
        options: &LtMapSurfaceBuildOptions,
    ) -> MapResult<Self> {
        let resolution = options.resolution;
        let clearance_f = (options.headroom / resolution).ceil();
        let clearance = if clearance_f >= i32::MAX as f64 {
            i32::MAX as i64
        } else {
            clearance_f as i64
        };

        let mut blocks: FastHashMap<u64, Vec<OccupiedLevel>> =
            fast_map_with_capacity((occupied.column_count() / 32).max(16));
        let mut observed_by_z: FastHashMap<i32, Vec<(i32, i32)>> = fast_map_with_capacity(64);
        let mut observed_surfaces = 0usize;

        for (x, y, column) in occupied.iter() {
            let bx = block_coord(x);
            let by = block_coord(y);
            let bit = (((y & 7) << 3) | (x & 7)) as u32;
            let xy_mask = 1u64 << bit;
            let block_levels = blocks.entry(pack_xy(bx, by)).or_default();
            for i in 0..column.len() {
                let z = column[i];
                block_levels.push(OccupiedLevel { z, xy: xy_mask });
                if i + 1 == column.len() || (column[i + 1] as i64 - z as i64) > clearance {
                    observed_by_z.entry(z).or_default().push((x, y));
                    observed_surfaces += 1;
                }
            }
        }

        for levels in blocks.values_mut() {
            levels.sort_unstable_by_key(|l| l.z);
            let mut size = 0usize;
            for i in 0..levels.len() {
                let level = levels[i];
                if size > 0 && levels[size - 1].z == level.z {
                    levels[size - 1].xy |= level.xy;
                } else {
                    levels[size] = level;
                    size += 1;
                }
            }
            levels.truncate(size);
        }

        let mut index = Self {
            occupied,
            inferred: ColumnStore::default(),
            blocks,
            observed_surfaces,
            inferred_surfaces: 0,
            resolution,
            bounded_holes: 0,
            filled_holes: 0,
            free_rejected: 0,
        };

        if options.radius <= 0.0 || options.max_hole_area_m2 <= 0.0 || observed_by_z.is_empty() {
            return Ok(index);
        }

        let max_cells = (options.max_hole_area_m2 / (resolution * resolution) + 1e-7)
            .floor()
            .max(0.0) as usize;
        if max_cells == 0 {
            return Ok(index);
        }

        let mut bands: Vec<ObservedBand> = Vec::with_capacity(observed_by_z.len());
        let mut global_min_x = i32::MAX;
        let mut global_max_x = i32::MIN;
        let mut global_min_y = i32::MAX;
        let mut global_max_y = i32::MIN;
        for (bz, cells) in observed_by_z {
            if cells.is_empty() {
                continue;
            }
            let mut min_x = cells[0].0;
            let mut max_x = min_x;
            let mut min_y = cells[0].1;
            let mut max_y = min_y;
            for &(cx, cy) in &cells[1..] {
                if cx < min_x { min_x = cx; }
                if cx > max_x { max_x = cx; }
                if cy < min_y { min_y = cy; }
                if cy > max_y { max_y = cy; }
            }
            if min_x < global_min_x { global_min_x = min_x; }
            if max_x > global_max_x { global_max_x = max_x; }
            if min_y < global_min_y { global_min_y = min_y; }
            if max_y > global_max_y { global_max_y = max_y; }
            bands.push(ObservedBand {
                z: bz,
                min_x,
                max_x,
                min_y,
                max_y,
                cells,
            });
        }
        if bands.is_empty() {
            return Ok(index);
        }
        bands.sort_unstable_by_key(|b| b.z);

        let z_first = bands.first().unwrap().z;
        let z_last = bands.last().unwrap().z;
        let free_evidence = if free_spans.is_empty() {
            None
        } else {
            Some(FreeEvidence::from_spans(
                free_spans,
                global_min_x,
                global_max_x,
                global_min_y,
                global_max_y,
                z_first,
                z_last,
            ))
        };

        let band = ((options.radius * options.max_slope / resolution).ceil() as i64)
            .saturating_add(1);
        let max_span = 2.0 * options.radius + 1e-7;

        // Merge active [z - band, z + band] intervals clamped to observed Z range.
        let mut active_intervals: Vec<(i32, i32)> = Vec::with_capacity(bands.len());
        for b in &bands {
            let lo_z = (z_first as i64).max(b.z as i64 - band) as i32;
            let hi_z = (z_last as i64).min(b.z as i64 + band) as i32;
            if let Some(last) = active_intervals.last_mut() {
                if (lo_z as i64) <= (last.1 as i64) + 1 {
                    if hi_z > last.1 {
                        last.1 = hi_z;
                    }
                    continue;
                }
            }
            active_intervals.push((lo_z, hi_z));
        }

        let mut grid_val: Vec<i32> = Vec::new();
        // Combined generation state: `slice_occ = 2*g` means observed in slice `g`,
        // `slice_vis = 2*g + 1` means visited empty cell in slice `g`.
        let mut cell_state: Vec<u32> = Vec::new();
        let mut rim_gen: Vec<u32> = Vec::new();
        let mut slice_occ: u32 = 0;
        let mut hole_gen: u32 = 0;

        let mut hole: Vec<[i32; 2]> = Vec::new();
        let mut rim: Vec<[i32; 2]> = Vec::new();
        let mut boundary: Vec<BoundaryPoint> = Vec::new();
        let mut edt_scratch = EdtScratch::default();

        let mut inf_map: FastHashMap<u64, u32> = fast_map_with_capacity(64);
        let mut inf_coords: Vec<(i32, i32)> = Vec::new();
        let mut inf_counts: Vec<u32> = Vec::new();
        let mut inf_entries: Vec<(u32, i32)> = Vec::new();

        let mut lo = 0usize;
        let mut hi = 0usize;
        for (interval_start, interval_end) in active_intervals {
            for z in interval_start..=interval_end {
                while lo < bands.len() && (bands[lo].z as i64) < (z as i64) - band {
                    lo += 1;
                }
                if hi < lo {
                    hi = lo;
                }
                while hi < bands.len() && (bands[hi].z as i64) <= (z as i64) + band {
                    hi += 1;
                }
                if lo >= hi {
                    continue;
                }

                let min_sz = bands[lo].z;
                let max_sz = bands[hi - 1].z;
                if min_sz == max_sz && z != min_sz {
                    continue;
                }
                if (z as i64) < (min_sz as i64) - 1 || (z as i64) > (max_sz as i64) + 1 {
                    continue;
                }

                let mut min_x = bands[lo].min_x;
                let mut max_x = bands[lo].max_x;
                let mut min_y = bands[lo].min_y;
                let mut max_y = bands[lo].max_y;
                for b in &bands[lo + 1..hi] {
                    if b.min_x < min_x { min_x = b.min_x; }
                    if b.max_x > max_x { max_x = b.max_x; }
                    if b.min_y < min_y { min_y = b.min_y; }
                    if b.max_y > max_y { max_y = b.max_y; }
                }
                min_x -= 1;
                min_y -= 1;
                max_x += 1;
                max_y += 1;
                let cols = (max_x as i64 - min_x as i64 + 1) as usize;
                let rows = (max_y as i64 - min_y as i64 + 1) as usize;
                let grid_size = cols
                    .checked_mul(rows)
                    .ok_or_else(|| MapError::overflow("surface slice grid size overflow"))?;

                if grid_val.len() < grid_size {
                    grid_val.resize(grid_size, 0);
                    cell_state.resize(grid_size, 0);
                    rim_gen.resize(grid_size, 0);
                }
                if slice_occ >= u32::MAX - 2 {
                    cell_state.fill(0);
                    slice_occ = 2;
                } else {
                    slice_occ += 2;
                }
                let slice_vis = slice_occ + 1;

                for b in &bands[lo..hi] {
                    let pz = b.z;
                    let abs_dz = (pz as i64 - z as i64).abs();
                    for &(px, py) in &b.cells {
                        let idx = (py - min_y) as usize * cols + (px - min_x) as usize;
                        if cell_state[idx] != slice_occ {
                            cell_state[idx] = slice_occ;
                            grid_val[idx] = pz;
                        } else if abs_dz < (grid_val[idx] as i64 - z as i64).abs() {
                            grid_val[idx] = pz;
                        }
                    }
                }

                for sy in 0..rows {
                    let row_base = sy * cols;
                    for sx in 0..cols {
                        let start_idx = row_base + sx;
                        if cell_state[start_idx] >= slice_occ {
                            continue;
                        }
                        hole.clear();
                        rim.clear();
                        hole.push([sx as i32, sy as i32]);
                        cell_state[start_idx] = slice_vis;

                        hole_gen = hole_gen.wrapping_add(1);
                        if hole_gen == 0 {
                            rim_gen.fill(0);
                            hole_gen = 1;
                        }

                        let mut outside =
                            sx == 0 || sy == 0 || sx + 1 == cols || sy + 1 == rows;
                        let mut reject = outside || hole.len() > max_cells;
                        let mut low_x = sx as i32;
                        let mut high_x = sx as i32;
                        let mut low_y = sy as i32;
                        let mut high_y = sy as i32;

                        let mut next = 0usize;
                        while next < hole.len() && !reject {
                            let [cx_i, cy_i] = hole[next];
                            next += 1;
                            if cx_i < low_x { low_x = cx_i; }
                            if cx_i > high_x { high_x = cx_i; }
                            if cy_i < low_y { low_y = cy_i; }
                            if cy_i > high_y { high_y = cy_i; }
                            let cx = cx_i as usize;
                            let cy = cy_i as usize;
                            if cx == 0 || cy == 0 || cx + 1 == cols || cy + 1 == rows {
                                outside = true;
                            }
                            if outside
                                || hole.len() > max_cells
                                || (high_x - low_x + 1) as f64 * resolution > max_span
                                || (high_y - low_y + 1) as f64 * resolution > max_span
                            {
                                reject = true;
                            }
                            let neighbors = [
                                (cx.wrapping_sub(1), cy, cx > 0),
                                (cx + 1, cy, cx + 1 < cols),
                                (cx, cy.wrapping_sub(1), cy > 0),
                                (cx, cy + 1, cy + 1 < rows),
                            ];
                            for (nx, ny, in_bounds) in neighbors {
                                if !in_bounds {
                                    continue;
                                }
                                let ni = ny * cols + nx;
                                let st = cell_state[ni];
                                if st == slice_occ {
                                    if !reject && rim_gen[ni] != hole_gen {
                                        rim_gen[ni] = hole_gen;
                                        rim.push([nx as i32, ny as i32]);
                                    }
                                } else if st < slice_occ {
                                    cell_state[ni] = slice_vis;
                                    hole.push([nx as i32, ny as i32]);
                                }
                            }
                        }

                        // Drain rejected/exterior component so it is marked visited in this slice.
                        if reject {
                            while next < hole.len() {
                                let [cx_i, cy_i] = hole[next];
                                next += 1;
                                let cx = cx_i as usize;
                                let cy = cy_i as usize;
                                let row_off = cy * cols;
                                if cx > 0 {
                                    let ni = row_off + cx - 1;
                                    if cell_state[ni] < slice_occ {
                                        cell_state[ni] = slice_vis;
                                        hole.push([(cx - 1) as i32, cy_i]);
                                    }
                                }
                                if cx + 1 < cols {
                                    let ni = row_off + cx + 1;
                                    if cell_state[ni] < slice_occ {
                                        cell_state[ni] = slice_vis;
                                        hole.push([(cx + 1) as i32, cy_i]);
                                    }
                                }
                                if cy > 0 {
                                    let ni = row_off - cols + cx;
                                    if cell_state[ni] < slice_occ {
                                        cell_state[ni] = slice_vis;
                                        hole.push([cx_i, (cy - 1) as i32]);
                                    }
                                }
                                if cy + 1 < rows {
                                    let ni = row_off + cols + cx;
                                    if cell_state[ni] < slice_occ {
                                        cell_state[ni] = slice_vis;
                                        hole.push([cx_i, (cy + 1) as i32]);
                                    }
                                }
                            }
                            continue;
                        }

                        if outside
                            || hole.len() > max_cells
                            || (high_x - low_x + 1) as f64 * resolution > max_span
                            || (high_y - low_y + 1) as f64 * resolution > max_span
                        {
                            continue;
                        }

                        rim.sort_unstable();
                        let center_x = 0.5 * (low_x + high_x) as f64;
                        let center_y = 0.5 * (low_y + high_y) as f64;
                        boundary.clear();
                        boundary.reserve(rim.len());
                        for p in &rim {
                            let idx = (p[1] as usize) * cols + (p[0] as usize);
                            boundary.push(BoundaryPoint {
                                x: (p[0] as f64 - center_x) * resolution,
                                y: (p[1] as f64 - center_y) * resolution,
                                z: (grid_val[idx] as f64 + 0.5) * resolution,
                            });
                        }

                        let plane = fit_plane(&boundary);
                        if !plane.valid
                            || plane.x.hypot(plane.y) > options.max_slope + 1e-7
                            || plane.rms > 0.35 * resolution
                        {
                            continue;
                        }
                        if boundary
                            .iter()
                            .any(|p| (p.z - plane.at(p.x, p.y)).abs() > 0.6 * resolution)
                        {
                            continue;
                        }

                        let ox = low_x - 1;
                        let oy = low_y - 1;
                        let rw = (high_x - low_x + 3) as usize;
                        let rh = (high_y - low_y + 3) as usize;
                        let use_edt = hole.len() * rim.len() > rw * rh * 2;
                        let mut edt_ready = false;
                        let mut matched = false;
                        let mut filled = false;

                        for &p in &hole {
                            let fitted = plane.at(
                                (p[0] as f64 - center_x) * resolution,
                                (p[1] as f64 - center_y) * resolution,
                            );
                            let level = (fitted / resolution + 1e-7).floor() as i32;
                            if level != z {
                                continue;
                            }
                            matched = true;
                            if use_edt && !edt_ready {
                                compute_exact_rim_dist_sq(
                                    &rim,
                                    ox,
                                    oy,
                                    rw,
                                    rh,
                                    &mut edt_scratch,
                                );
                                edt_ready = true;
                            }
                            let min_d2 = if use_edt {
                                edt_scratch.dist_sq
                                    [(p[1] - oy) as usize * rw + (p[0] - ox) as usize]
                            } else {
                                direct_min_rim_dist_sq(p, &rim)
                            };
                            if (min_d2 as f64).sqrt() * resolution > options.radius + 1e-7 {
                                continue;
                            }
                            let wx = p[0] + min_x;
                            let wy = p[1] + min_y;
                            if let Some(ref free) = free_evidence {
                                if free.is_known_free(wx, wy, level) {
                                    index.free_rejected += 1;
                                    continue;
                                }
                            }
                            if index.occupied(wx, wy, level, level)
                                || !index.headroom_free(wx, wy, level, clearance)
                            {
                                continue;
                            }
                            let xy = pack_xy(wx, wy);
                            let col_id = match inf_map.get(&xy) {
                                Some(&id) => id,
                                None => {
                                    let id = inf_coords.len() as u32;
                                    inf_map.insert(xy, id);
                                    inf_coords.push((wx, wy));
                                    inf_counts.push(0);
                                    id
                                }
                            };
                            inf_counts[col_id as usize] += 1;
                            inf_entries.push((col_id, level));
                            filled = true;
                        }

                        if matched {
                            index.bounded_holes += 1;
                        }
                        if filled {
                            index.filled_holes += 1;
                        }
                    }
                }
            }
        }

        if !inf_entries.is_empty() {
            let inferred =
                ColumnStore::from_entries(inf_map, inf_coords, &inf_counts, &inf_entries)?;
            index.inferred_surfaces = inferred.z_values.len();
            index.inferred = inferred;
        }
        Ok(index)
    }

    #[inline]
    pub fn resolution(&self) -> f64 {
        self.resolution
    }

    #[inline]
    pub fn observed_surfaces(&self) -> usize {
        self.observed_surfaces
    }

    #[inline]
    pub fn inferred_surfaces(&self) -> usize {
        self.inferred_surfaces
    }

    #[inline]
    pub fn stats(&self) -> LtMapSurfaceStats {
        LtMapSurfaceStats {
            observed_surfaces: self.observed_surfaces,
            inferred_surfaces: self.inferred_surfaces,
            bounded_holes: self.bounded_holes,
            filled_holes: self.filled_holes,
            free_rejected: self.free_rejected,
            resolution: self.resolution,
        }
    }

    pub fn below(&self, x: i32, y: i32, z: i32) -> Option<i32> {
        let levels = self.occupied.get(x, y)?;
        let pos = levels.partition_point(|&v| v < z);
        if pos == 0 {
            None
        } else {
            Some(levels[pos - 1])
        }
    }

    pub fn occupied(&self, x: i32, y: i32, min_z: i32, max_z: i32) -> bool {
        let Some(levels) = self.occupied.get(x, y) else {
            return false;
        };
        let pos = levels.partition_point(|&v| v < min_z);
        pos < levels.len() && levels[pos] <= max_z
    }

    pub fn inferred(&self, x: i32, y: i32, min_z: i32, max_z: i32) -> bool {
        let Some(levels) = self.inferred.get(x, y) else {
            return false;
        };
        let pos = levels.partition_point(|&v| v < min_z);
        pos < levels.len() && levels[pos] <= max_z
    }

    #[inline]
    fn headroom_free(&self, x: i32, y: i32, z: i32, clearance: i64) -> bool {
        if clearance <= 0 || z == i32::MAX {
            return true;
        }
        let min_z = z + 1;
        let max_z = (z as i64 + clearance).min(i32::MAX as i64) as i32;
        !self.occupied(x, y, min_z, max_z)
    }

    pub fn region_occupied(
        &self,
        min_x: i32,
        min_y: i32,
        max_x: i32,
        max_y: i32,
        min_z: i32,
        max_z: i32,
    ) -> bool {
        if min_x > max_x || min_y > max_y || min_z > max_z {
            return false;
        }
        let bx0 = block_coord(min_x);
        let bx1 = block_coord(max_x);
        let by0 = block_coord(min_y);
        let by1 = block_coord(max_y);
        for bx in bx0..=bx1 {
            let x0 = (min_x as i64 - (bx as i64) * 8).max(0) as u32;
            let x1 = (max_x as i64 - (bx as i64) * 8).min(7) as u32;
            let row = ((1u64 << (x1 - x0 + 1)) - 1) << x0;
            for by in by0..=by1 {
                let Some(levels) = self.blocks.get(&pack_xy(bx, by)) else {
                    continue;
                };
                let mut idx = levels.partition_point(|l| l.z < min_z);
                if idx >= levels.len() || levels[idx].z > max_z {
                    continue;
                }
                let y0 = (min_y as i64 - (by as i64) * 8).max(0) as u32;
                let y1 = (max_y as i64 - (by as i64) * 8).min(7) as u32;
                let mut mask = 0u64;
                for ry in y0..=y1 {
                    mask |= row << (8 * ry);
                }
                while idx < levels.len() && levels[idx].z <= max_z {
                    if (levels[idx].xy & mask) != 0 {
                        return true;
                    }
                    idx += 1;
                }
            }
        }
        false
    }

    pub fn height(&self, expected: [f64; 3], tolerance: f64) -> MapResult<Option<f64>> {
        if !expected[0].is_finite()
            || !expected[1].is_finite()
            || !expected[2].is_finite()
            || !tolerance.is_finite()
            || tolerance < 0.0
        {
            return Err(MapError::invalid_arg(
                "surface height query requires finite coordinates and non-negative tolerance",
            ));
        }
        let fx = (expected[0] / self.resolution).floor();
        let fy = (expected[1] / self.resolution).floor();
        let flow = ((expected[2] - tolerance) / self.resolution).floor() - 1.0;
        let fhigh = ((expected[2] + tolerance) / self.resolution).floor();
        if !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fx)
            || !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fy)
            || !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&flow)
            || !(COORD_MIN_F64..=COORD_LIMIT_F64).contains(&fhigh)
        {
            return Ok(None);
        }
        let x = fx as i32;
        let y = fy as i32;
        let low = flow as i32;
        let high = fhigh as i32;

        let mut result: Option<f64> = None;
        for (columns, is_occupied) in [(&self.occupied, true), (&self.inferred, false)] {
            let Some(levels) = columns.get(x, y) else {
                continue;
            };
            let mut i = levels.partition_point(|&v| v < low);
            while i < levels.len() && levels[i] <= high {
                if is_occupied && i + 1 < levels.len() && levels[i + 1] == levels[i] + 1 {
                    i += 1;
                    continue;
                }
                let lo_m = levels[i] as f64 * self.resolution;
                let hi_m = (levels[i] as i64 + 1) as f64 * self.resolution;
                let z = expected[2].clamp(lo_m, hi_m);
                if (z - expected[2]).abs() > tolerance + 1e-7 {
                    i += 1;
                    continue;
                }
                if z == expected[2] {
                    return Ok(Some(z));
                }
                match result {
                    None => result = Some(z),
                    Some(prev) if (z - expected[2]).abs() < (prev - expected[2]).abs() => {
                        result = Some(z);
                    }
                    _ => {}
                }
                i += 1;
            }
        }
        Ok(result)
    }

    pub fn surfaces(&self, headroom: f64) -> MapResult<Vec<LtMapSurfaceCell>> {
        if !headroom.is_finite() || headroom < 0.0 {
            return Err(MapError::invalid_arg("surface headroom must be non-negative"));
        }
        let clearance_f = (headroom / self.resolution).ceil();
        let clearance = if clearance_f >= i32::MAX as f64 {
            i32::MAX as i64
        } else {
            clearance_f as i64
        };
        let mut points = Vec::with_capacity(self.observed_surfaces + self.inferred_surfaces);
        for (x, y, levels) in self.occupied.iter() {
            for i in 0..levels.len() {
                if i + 1 == levels.len() || (levels[i + 1] as i64 - levels[i] as i64) > clearance {
                    points.push(LtMapSurfaceCell { x, y, z: levels[i] });
                }
            }
        }
        for (x, y, levels) in self.inferred.iter() {
            for &z in levels {
                points.push(LtMapSurfaceCell { x, y, z });
            }
        }
        points.sort_unstable();
        points.dedup();
        Ok(points)
    }

    pub fn inferred_points(&self) -> Vec<LtMapSurfaceCell> {
        let mut points = Vec::with_capacity(self.inferred_surfaces);
        for (x, y, levels) in self.inferred.iter() {
            for &z in levels {
                points.push(LtMapSurfaceCell { x, y, z });
            }
        }
        points.sort_unstable();
        points
    }

    /// Encode using the exact `SurfaceIndex::write` / `BinaryWriter` little-endian layout.
    pub fn encode_binary(&self) -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(&self.resolution.to_le_bytes());
        out.extend_from_slice(&(self.observed_surfaces as u64).to_le_bytes());
        out.extend_from_slice(&(self.inferred_surfaces as u64).to_le_bytes());
        out.extend_from_slice(&(self.bounded_holes as u64).to_le_bytes());
        out.extend_from_slice(&(self.filled_holes as u64).to_le_bytes());
        out.extend_from_slice(&(self.free_rejected as u64).to_le_bytes());

        for columns in [&self.occupied, &self.inferred] {
            let mut order: Vec<usize> = (0..columns.coords.len()).collect();
            order.sort_unstable_by_key(|&i| columns.coords[i]);
            out.extend_from_slice(&(order.len() as u64).to_le_bytes());
            for i in order {
                let (x, y) = columns.coords[i];
                let (off, len) = columns.ranges[i];
                let start = off as usize;
                let levels = &columns.z_values[start..start + len as usize];
                out.extend_from_slice(&x.to_le_bytes());
                out.extend_from_slice(&y.to_le_bytes());
                out.extend_from_slice(&(levels.len() as u64).to_le_bytes());
                for &z in levels {
                    out.extend_from_slice(&z.to_le_bytes());
                }
            }
        }

        let mut block_keys: Vec<(i32, i32, u64)> = self
            .blocks
            .keys()
            .map(|&k| ((k >> 32) as u32 as i32, k as u32 as i32, k))
            .collect();
        block_keys.sort_unstable_by_key(|&(bx, by, _)| (bx, by));
        out.extend_from_slice(&(block_keys.len() as u64).to_le_bytes());
        for (bx, by, key) in block_keys {
            let levels = &self.blocks[&key];
            out.extend_from_slice(&bx.to_le_bytes());
            out.extend_from_slice(&by.to_le_bytes());
            out.extend_from_slice(&(levels.len() as u64).to_le_bytes());
            for l in levels {
                out.extend_from_slice(&l.z.to_le_bytes());
                out.extend_from_slice(&l.xy.to_le_bytes());
            }
        }
        out
    }

    /// Decode from the exact `SurfaceIndex::write` / `BinaryReader` little-endian layout.
    pub fn decode_binary(bytes: &[u8]) -> MapResult<Self> {
        let mut pos = 0usize;
        let read_u64 = |pos: &mut usize| -> MapResult<u64> {
            let slice = bytes
                .get(*pos..*pos + 8)
                .ok_or_else(|| MapError::format("truncated prepared surface"))?;
            *pos += 8;
            Ok(u64::from_le_bytes(slice.try_into().unwrap()))
        };
        let read_f64 = |pos: &mut usize| -> MapResult<f64> {
            let slice = bytes
                .get(*pos..*pos + 8)
                .ok_or_else(|| MapError::format("truncated prepared surface"))?;
            *pos += 8;
            Ok(f64::from_le_bytes(slice.try_into().unwrap()))
        };
        let read_i32 = |pos: &mut usize| -> MapResult<i32> {
            let slice = bytes
                .get(*pos..*pos + 4)
                .ok_or_else(|| MapError::format("truncated prepared surface"))?;
            *pos += 4;
            Ok(i32::from_le_bytes(slice.try_into().unwrap()))
        };
        let read_count = |pos: &mut usize, min_bytes: usize| -> MapResult<usize> {
            let count = read_u64(pos)?;
            let remaining = bytes.len() - *pos;
            if count > (remaining / min_bytes) as u64 {
                return Err(MapError::format("truncated prepared surface"));
            }
            Ok(count as usize)
        };

        let resolution = read_f64(&mut pos)?;
        if !resolution.is_finite() || resolution <= 0.0 {
            return Err(MapError::format("invalid prepared surface resolution"));
        }
        let observed_surfaces = read_u64(&mut pos)? as usize;
        let inferred_surfaces = read_u64(&mut pos)? as usize;
        let bounded_holes = read_u64(&mut pos)? as usize;
        let filled_holes = read_u64(&mut pos)? as usize;
        let free_rejected = read_u64(&mut pos)? as usize;

        let mut read_columns = || -> MapResult<ColumnStore> {
            let count = read_count(&mut pos, 16)?;
            let mut index = fast_map_with_capacity(count);
            let mut coords = Vec::with_capacity(count);
            let mut ranges = Vec::with_capacity(count);
            let mut z_values = Vec::new();
            for _ in 0..count {
                let x = read_i32(&mut pos)?;
                let y = read_i32(&mut pos)?;
                let len = read_count(&mut pos, 4)?;
                let start = z_values.len();
                if start + len > u32::MAX as usize {
                    return Err(MapError::overflow("prepared surface columns overflow"));
                }
                z_values.reserve(len);
                let mut prev: Option<i32> = None;
                for _ in 0..len {
                    let z = read_i32(&mut pos)?;
                    if let Some(p) = prev {
                        if z < p {
                            return Err(MapError::format("invalid prepared surface columns"));
                        }
                    }
                    prev = Some(z);
                    z_values.push(z);
                }
                let id = coords.len() as u32;
                if index.insert(pack_xy(x, y), id).is_some() {
                    return Err(MapError::format("invalid prepared surface columns"));
                }
                coords.push((x, y));
                ranges.push((start as u32, len as u32));
            }
            Ok(ColumnStore {
                index,
                coords,
                ranges,
                z_values,
            })
        };

        let occupied = read_columns()?;
        let inferred = read_columns()?;

        let block_count = read_count(&mut pos, 16)?;
        let mut blocks = fast_map_with_capacity(block_count);
        for _ in 0..block_count {
            let bx = read_i32(&mut pos)?;
            let by = read_i32(&mut pos)?;
            let level_count = read_count(&mut pos, 12)?;
            let mut levels: Vec<OccupiedLevel> = Vec::with_capacity(level_count);
            for _ in 0..level_count {
                let z = read_i32(&mut pos)?;
                let xy = read_u64(&mut pos)?;
                if let Some(last) = levels.last() {
                    if z <= last.z {
                        return Err(MapError::format("invalid prepared occupancy levels"));
                    }
                }
                levels.push(OccupiedLevel { z, xy });
            }
            if blocks.insert(pack_xy(bx, by), levels).is_some() {
                return Err(MapError::format("duplicate prepared occupancy block"));
            }
        }

        if pos != bytes.len() {
            return Err(MapError::format("unexpected trailing bytes in prepared surface"));
        }

        Ok(Self {
            occupied,
            inferred,
            blocks,
            observed_surfaces,
            inferred_surfaces,
            resolution,
            bounded_holes,
            filled_holes,
            free_rejected,
        })
    }

    /// Serialize a `lingtu.surface_map.v1` JSON preview response matching `GetSurfaceMapJson`.
    pub fn preview_json(
        &self,
        map_id: &str,
        source: &str,
        frame_id: &str,
        options: &LtMapSurfacePreviewOptions,
    ) -> MapResult<String> {
        if !options.headroom_m.is_finite()
            || options.headroom_m <= 0.0
            || !options.radius_m.is_finite()
            || options.radius_m < 0.0
            || !options.max_hole_area_m2.is_finite()
            || options.max_hole_area_m2 < 0.0
            || !options.max_slope.is_finite()
            || options.max_slope < 0.0
        {
            return Err(MapError::invalid_arg("invalid surface preview parameters"));
        }
        let max_points = if options.max_points == 0 {
            DEFAULT_PREVIEW_MAX_POINTS
        } else {
            options.max_points
        };
        let all_surfaces = self.surfaces(options.headroom_m)?;
        let observed: Vec<LtMapSurfaceCell> = all_surfaces
            .into_iter()
            .filter(|c| !self.inferred(c.x, c.y, c.z, c.z))
            .collect();
        let inferred = self.inferred_points();
        let resolution = self.resolution;
        let inferred_area = inferred.len() as f64 * resolution * resolution;
        let sampled = observed.len() > max_points || inferred.len() > max_points;

        let mut out = String::with_capacity(
            512 + (observed.len().min(max_points) + inferred.len().min(max_points)) * 24,
        );
        out.push_str("{\"success\":true,\"action\":\"get_surface_map\",\"schema\":\"lingtu.surface_map.v1\",\"map_id\":");
        json_escape_into(map_id, &mut out);
        let _ = write!(out, ",\"content_epoch\":{},\"source\":", options.content_epoch);
        json_escape_into(source, &mut out);
        out.push_str(",\"frame_id\":");
        json_escape_into(frame_id, &mut out);
        out.push_str(",\"resolution\":");
        format_f64_json(resolution, &mut out);
        out.push_str(",\"options\":{\"headroom_m\":");
        format_f64_json(options.headroom_m, &mut out);
        out.push_str(",\"radius_m\":");
        format_f64_json(options.radius_m, &mut out);
        out.push_str(",\"max_hole_area_m2\":");
        format_f64_json(options.max_hole_area_m2, &mut out);
        out.push_str(",\"max_slope\":");
        format_f64_json(options.max_slope, &mut out);
        let _ = write!(
            out,
            "}},\"observed_count\":{},\"inferred_count\":{},\"inferred_area_m2\":",
            observed.len(),
            inferred.len()
        );
        format_f64_json(inferred_area, &mut out);
        let _ = write!(
            out,
            ",\"sampled\":{},\"stats\":{{\"bounded_hole_slices\":{},\"filled_hole_slices\":{},\"free_rejected\":{}}}",
            if sampled { "true" } else { "false" },
            self.bounded_holes,
            self.filled_holes,
            self.free_rejected
        );

        let write_cells = |out: &mut String, key: &str, cells: &[LtMapSurfaceCell]| {
            out.push_str(",\"");
            out.push_str(key);
            out.push_str("\":[");
            let count = cells.len().min(max_points);
            for i in 0..count {
                if i > 0 {
                    out.push(',');
                }
                let c = cells[i * cells.len() / count];
                format_f64_json((c.x as f64 + 0.5) * resolution, out);
                out.push(',');
                format_f64_json((c.y as f64 + 0.5) * resolution, out);
                out.push(',');
                format_f64_json((c.z as f64 + 1.0) * resolution, out);
            }
            out.push(']');
        };
        write_cells(&mut out, "observed_xyz", &observed);
        write_cells(&mut out, "inferred_xyz", &inferred);
        out.push('}');
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_map_io::common::{parse_json, LT_MAP_ERR_FORMAT, LT_MAP_ERR_INVALID_ARG};

    fn voxel_center(x: i32, y: i32, z: i32, res: f64) -> LtMapPointXyz {
        LtMapPointXyz {
            x: ((x as f64 + 0.5) * res) as f32,
            y: ((y as f64 + 0.5) * res) as f32,
            z: ((z as f64 + 0.5) * res) as f32,
        }
    }

    fn flat_floor_points(res: f64, hole_half: i32, half_extent: i32) -> Vec<LtMapPointXyz> {
        let mut pts = Vec::new();
        for x in -half_extent..=half_extent {
            for y in -half_extent..=half_extent {
                if x.abs() > hole_half || y.abs() > hole_half {
                    pts.push(voxel_center(x, y, -1, res));
                }
            }
        }
        pts
    }

    fn default_opts(resolution: f64, radius: f64) -> LtMapSurfaceBuildOptions {
        LtMapSurfaceBuildOptions {
            resolution,
            headroom: 0.6,
            radius,
            max_hole_area_m2: 0.25,
            max_slope: 0.6,
        }
    }

    #[test]
    fn flat_hole_completion_and_queries() {
        let pts = flat_floor_points(0.05, 1, 12);
        let raw = SurfaceIndex::build_from_points(&pts, &default_opts(0.05, 0.0)).unwrap();
        let filled = SurfaceIndex::build_from_points(&pts, &default_opts(0.05, 0.2)).unwrap();

        assert_eq!(raw.observed_surfaces(), 616);
        assert_eq!(raw.inferred_surfaces(), 0);
        assert_eq!(filled.observed_surfaces(), 616);
        assert_eq!(filled.inferred_surfaces(), 9);
        assert!(filled.inferred(0, 0, -1, -1));
        assert!(!filled.occupied(0, 0, -1, -1));
        assert!(!filled.inferred(13, 0, -1, -1));
        assert_eq!(filled.height([0.025, 0.025, 0.0], 0.05).unwrap(), Some(0.0));
        assert_eq!(raw.height([0.025, 0.025, 0.0], 0.05).unwrap(), None);
        assert_eq!(filled.below(2, 2, 0), Some(-1));
        assert_eq!(filled.below(2, 2, -1), None);
        assert!(filled.region_occupied(-2, -2, 2, 2, -1, -1));
        assert!(!filled.region_occupied(-1, -1, 1, 1, -1, -1));
        assert_eq!(filled.surfaces(0.6).unwrap().len(), 625);
        assert_eq!(filled.inferred_points().len(), 9);
    }

    #[test]
    fn open_slot_area_and_radius_limits() {
        // Open gap connected to outer boundary must never be filled.
        let mut open_pts = Vec::new();
        for x in -12i32..=12 {
            for y in -12i32..=12 {
                if (x.abs() <= 1 && y <= 1) || (x.abs() <= 1 && y.abs() <= 1) {
                    continue;
                }
                open_pts.push(voxel_center(x, y, -1, 0.05));
            }
        }
        let open = SurfaceIndex::build_from_points(&open_pts, &default_opts(0.05, 0.2)).unwrap();
        assert!(!open.inferred(0, 0, -1, -1));

        // Area and radius caps reject oversized holes.
        let flat = flat_floor_points(0.1, 1, 12);
        let area_capped = SurfaceIndex::build_from_points(
            &flat,
            &LtMapSurfaceBuildOptions {
                resolution: 0.1,
                headroom: 0.6,
                radius: 0.3,
                max_hole_area_m2: 0.04,
                max_slope: 0.6,
            },
        )
        .unwrap();
        assert_eq!(area_capped.inferred_surfaces(), 0);

        let radius_capped = SurfaceIndex::build_from_points(
            &flat,
            &LtMapSurfaceBuildOptions {
                resolution: 0.1,
                headroom: 0.6,
                radius: 0.05,
                max_hole_area_m2: 0.16,
                max_slope: 0.6,
            },
        )
        .unwrap();
        assert_eq!(radius_capped.inferred_surfaces(), 0);
    }

    #[test]
    fn multi_level_surfaces_slope_and_step() {
        let mut stacked = flat_floor_points(0.05, 1, 12);
        for x in -12i32..=12 {
            for y in -12i32..=12 {
                if x.abs() > 1 || y.abs() > 1 {
                    stacked.push(voxel_center(x, y, 39, 0.05));
                }
            }
        }
        let layers = SurfaceIndex::build_from_points(&stacked, &default_opts(0.05, 0.2)).unwrap();
        assert!(layers.inferred(0, 0, -1, -1));
        assert!(layers.inferred(0, 0, 39, 39));
        assert!(!layers.inferred(0, 0, 10, 30));

        // Sloped ramp crossing multiple Z bins.
        let mut ramp_pts = Vec::new();
        for x in -12i32..=12 {
            for y in -12i32..=12 {
                if x.abs() <= 1 && y.abs() <= 1 {
                    continue;
                }
                let z = ((1.0 + 0.3 * (x as f64 + 0.5) * 0.05 + 0.15 * (y as f64 + 0.5) * 0.05)
                    / 0.05)
                    .floor() as i32;
                ramp_pts.push(voxel_center(x, y, z, 0.05));
            }
        }
        let ramp = SurfaceIndex::build_from_points(&ramp_pts, &default_opts(0.05, 0.2)).unwrap();
        let h = ramp.height([0.025, 0.025, 1.02], 0.06).unwrap();
        assert!(h.is_some() && (h.unwrap() - 1.02).abs() < 0.06);
        assert!(ramp.inferred_surfaces() > 0);

        // Step discontinuity must not be bridged.
        let mut step_pts = Vec::new();
        for x in -10i32..=10 {
            for y in -10i32..=10 {
                if x.abs() <= 1 && y.abs() <= 1 {
                    continue;
                }
                step_pts.push(voxel_center(x, y, if x < 0 { -1 } else { 3 }, 0.1));
            }
        }
        let step = SurfaceIndex::build_from_points(&step_pts, &default_opts(0.1, 0.3)).unwrap();
        assert_eq!(step.inferred_surfaces(), 0);
    }

    #[test]
    fn known_free_evidence_coarse_spans_and_headroom() {
        let mut occ = Vec::new();
        for x in -12i32..=12 {
            for y in -12i32..=12 {
                if x.abs() > 1 || y.abs() > 1 {
                    occ.push(LtMapSurfaceVoxelSpan { x0: x, y0: y, z0: -1, span: 1 });
                    occ.push(LtMapSurfaceVoxelSpan { x0: x, y0: y, z0: 39, span: 1 });
                }
            }
        }
        // Free air above ground does not suppress ground; free voxel at upper floor suppresses only upper floor.
        let free = vec![
            LtMapSurfaceVoxelSpan { x0: 0, y0: 0, z0: 4, span: 1 },
            LtMapSurfaceVoxelSpan { x0: 0, y0: 0, z0: 38, span: 2 }, // aligned coarse span covering z=38,39
        ];
        let idx = SurfaceIndex::build_from_voxels(&occ, &free, &default_opts(0.05, 0.2)).unwrap();
        assert!(idx.inferred(0, 0, -1, -1));
        assert!(!idx.inferred(0, 0, 39, 39));
        assert!(idx.stats().free_rejected > 0);

        // Occupied headroom above (0, 0, -1) blocks inference at lower floor.
        let mut blocked_occ = occ;
        blocked_occ.push(LtMapSurfaceVoxelSpan { x0: 0, y0: 0, z0: 5, span: 1 });
        let blocked =
            SurfaceIndex::build_from_voxels(&blocked_occ, &[], &default_opts(0.05, 0.2)).unwrap();
        assert!(!blocked.inferred(0, 0, -1, -1));

        // Coarse occupied span expands every constituent cell.
        let coarse = SurfaceIndex::build_from_voxels(
            &[LtMapSurfaceVoxelSpan { x0: -2, y0: -2, z0: -2, span: 2 }],
            &[],
            &default_opts(0.1, 0.0),
        )
        .unwrap();
        assert!(coarse.occupied(-2, -2, -2, -2));
        assert!(coarse.occupied(-1, -1, -1, -1));
        assert!(!coarse.occupied(0, 0, -1, -1));
        assert!(coarse.region_occupied(-1, -1, -1, -1, -1, -1));
    }

    #[test]
    fn large_hole_edt_diagonal_threshold() {
        let make_two_floor = |pillar: Option<(i32, i32)>| {
            let mut pts = Vec::new();
            for x in -14i32..=14 {
                for y in -14i32..=14 {
                    if x.abs() <= 4 && y.abs() <= 4 && pillar != Some((x, y)) {
                        continue;
                    }
                    pts.push(voxel_center(x, y, -1, 0.05));
                    pts.push(voxel_center(x, y, 119, 0.05));
                }
            }
            pts
        };

        let square = make_two_floor(None);
        let opts = |r: f64| LtMapSurfaceBuildOptions {
            resolution: 0.05,
            headroom: 0.6,
            radius: r,
            max_hole_area_m2: 1.0,
            max_slope: 0.6,
        };
        let full = SurfaceIndex::build_from_points(&square, &opts(0.25)).unwrap();
        assert!(full.inferred(0, 0, -1, -1) && full.inferred(0, 0, 119, 119));
        assert!(!full.inferred(0, 0, 10, 100));
        assert_eq!(full.inferred_surfaces(), 162);

        let tight = SurfaceIndex::build_from_points(&square, &opts(0.23)).unwrap();
        assert!(!tight.inferred(0, 0, -1, -1) && tight.inferred(1, 0, -1, -1));
        assert_eq!(tight.inferred_surfaces(), 160);

        // sqrt(4^2 + 2^2) * 0.05 = 0.2236 <= 0.225; sqrt(4^2 + 3^2) * 0.05 = 0.25 > 0.225.
        let diag_in = SurfaceIndex::build_from_points(&make_two_floor(Some((4, 2))), &opts(0.225))
            .unwrap();
        assert!(diag_in.inferred(0, 0, -1, -1) && diag_in.inferred(0, 0, 119, 119));
        assert_eq!(diag_in.inferred_surfaces(), 160);

        let diag_out =
            SurfaceIndex::build_from_points(&make_two_floor(Some((4, 3))), &opts(0.225)).unwrap();
        assert!(!diag_out.inferred(0, 0, -1, -1) && !diag_out.inferred(0, 0, 119, 119));
        assert_eq!(diag_out.inferred_surfaces(), 158);
    }

    #[test]
    fn binary_roundtrip_and_corrupt_rejection() {
        let pts = flat_floor_points(0.05, 1, 8);
        let original = SurfaceIndex::build_from_points(&pts, &default_opts(0.05, 0.2)).unwrap();
        let bytes = original.encode_binary();
        let decoded = SurfaceIndex::decode_binary(&bytes).unwrap();

        assert_eq!(decoded.stats(), original.stats());
        assert_eq!(decoded.surfaces(0.6).unwrap(), original.surfaces(0.6).unwrap());
        assert_eq!(decoded.inferred_points(), original.inferred_points());
        assert_eq!(
            decoded.height([0.025, 0.025, 0.0], 0.05).unwrap(),
            original.height([0.025, 0.025, 0.0], 0.05).unwrap()
        );
        assert!(decoded.region_occupied(-3, -3, 3, 3, -1, -1));

        // Truncated payload and invalid resolution must fail cleanly.
        assert_eq!(
            SurfaceIndex::decode_binary(&bytes[..16]).unwrap_err().code,
            LT_MAP_ERR_FORMAT
        );
        let mut bad_res = bytes.clone();
        bad_res[..8].copy_from_slice(&(-1.0f64).to_le_bytes());
        assert_eq!(
            SurfaceIndex::decode_binary(&bad_res).unwrap_err().code,
            LT_MAP_ERR_FORMAT
        );
    }

    #[test]
    fn preview_json_output_and_sampling() {
        let mut pts = Vec::new();
        for z in [-1, 19] {
            for x in -5..=5 {
                for y in -5..=5 {
                    if x != 0 || y != 0 {
                        pts.push(voxel_center(x, y, z, 0.1));
                    }
                }
            }
        }
        let idx = SurfaceIndex::build_from_points(&pts, &default_opts(0.1, 0.2)).unwrap();
        let preview_opts = LtMapSurfacePreviewOptions {
            headroom_m: 0.6,
            radius_m: 0.2,
            max_hole_area_m2: 0.25,
            max_slope: 0.6,
            content_epoch: 42,
            max_points: 100,
        };
        let json = idx
            .preview_json("room\"903", "pcd", "map", &preview_opts)
            .unwrap();
        let parsed = parse_json(&json).unwrap();
        let obj = parsed.as_object("root").unwrap();
        assert_eq!(obj["success"].as_bool("success").unwrap(), true);
        assert_eq!(obj["schema"].as_str("schema").unwrap(), "lingtu.surface_map.v1");
        assert_eq!(obj["map_id"].as_str("map_id").unwrap(), "room\"903");
        assert_eq!(obj["content_epoch"].as_u64("epoch").unwrap(), 42);
        assert_eq!(obj["observed_count"].as_u64("obs").unwrap(), 240);
        assert_eq!(obj["inferred_count"].as_u64("inf").unwrap(), 2);
        assert_eq!(obj["sampled"].as_bool("sampled").unwrap(), true);
        assert_eq!(obj["observed_xyz"].as_array("obs_xyz").unwrap().len(), 300);
        assert_eq!(obj["inferred_xyz"].as_array("inf_xyz").unwrap().len(), 6);
    }

    #[test]
    fn invalid_input_rejection_and_empty_cloud() {
        let bad_res = default_opts(0.0, 0.2);
        assert_eq!(
            SurfaceIndex::build_from_points(&[], &bad_res).unwrap_err().code,
            LT_MAP_ERR_INVALID_ARG
        );
        let mut nan_opts = default_opts(0.1, f64::NAN);
        assert_eq!(
            SurfaceIndex::build_from_points(&[], &nan_opts).unwrap_err().code,
            LT_MAP_ERR_INVALID_ARG
        );
        nan_opts.radius = 0.2;
        nan_opts.max_slope = -0.1;
        assert_eq!(
            SurfaceIndex::build_from_points(&[], &nan_opts).unwrap_err().code,
            LT_MAP_ERR_INVALID_ARG
        );
        assert_eq!(
            SurfaceIndex::build_from_voxels(
                &[LtMapSurfaceVoxelSpan { x0: 0, y0: 0, z0: 0, span: 0 }],
                &[],
                &default_opts(0.1, 0.2),
            )
            .unwrap_err()
            .code,
            LT_MAP_ERR_INVALID_ARG
        );

        // Empty cloud and non-finite points produce a valid empty index.
        let pts = [LtMapPointXyz {
            x: f32::NAN,
            y: f32::INFINITY,
            z: 0.0,
        }];
        let empty = SurfaceIndex::build_from_points(&pts, &default_opts(0.1, 0.2)).unwrap();
        assert_eq!(empty.observed_surfaces(), 0);
        assert_eq!(empty.inferred_surfaces(), 0);
        assert_eq!(empty.height([0.0, 0.0, 0.0], 0.1).unwrap(), None);
        assert!(empty.height([0.0, 0.0, 0.0], -0.1).is_err());
        assert!(empty.surfaces(-0.1).is_err());
        assert!(!empty.region_occupied(5, 5, 1, 1, 0, 1));
    }
}
