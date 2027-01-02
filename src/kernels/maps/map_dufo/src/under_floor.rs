#![forbid(unsafe_code)]

//! Save-time removal of below-floor returns whose ray would have to pass
//! *through* an observed floor slab (specular floor reflections, multipath),
//! plus strictly below-floor multi-view ghost cluster completion and isolated
//! deep single-voxel outliers.
//!
//! A real return can only descend below floor level through an opening, or
//! pass under a slab beneath its bottom face. Complementary tests enforce this
//! against floor evidence pooled across all keyframes:
//! - Grazing rays: the stretch where the ray is less than `SLAB_M` below the
//!   floor must run beneath area-dense floor evidence (2D quadrant spread plus
//!   immediate 3x3 coverage over the sample point, rejecting balcony edges and
//!   1D rails/gratings/nosings) that lies strictly above the ray.
//! - Steep rays (where the slab stretch is shorter than `SAMPLE_START_M`):
//!   the crossing point must lie inside a 5x5 (`0.5 x 0.5 m`) floor patch
//!   where forward cells (`along > 0.10 m`) lie strictly above the descending
//!   ray and any missing cell (at most 3) is either 4-cardinal surrounded in
//!   7x7, or (for moderate `<= 30 deg` specular rays where grazing did not run)
//!   lies strictly on the outer ring outside the 3x3 center and forward ray
//!   corridor.
//! - Multi-view ghost cluster completion: strictly below-floor 3D components
//!   (`0.30 m` grid, bounded locally by each cell's candidate floor height with
//!   a 2-cell ring of real kept map voxels) where at least `50%` (and `>= 5`)
//!   of 0.1 m voxels were already proven behind solid floor by Pass 3 complete
//!   co-located ghosts whose rays happened to cross a glossy no-return tile.
//! - Isolated deep outliers: surviving points >1.0 m below the local floor
//!   within 15 m of the sensor, with zero other kept 0.1 m voxels within
//!   0.35 m AND at least 3 Pass-3 reflection ghost voxels within 2.0 m, are
//!   removed without touching outdoor downhill embankments/ditches or any
//!   structure at or above floor level.
//!
//! Operates directly on the already-transformed `map.pcd` slices (`frame_spans`)
//! verified against the DUFOMap scan pass, avoiding redundant patch I/O.

use std::collections::VecDeque;

use lingtu_map_io::common::{
    fast_floor_i64, fast_map_with_capacity, fast_set_with_capacity, FastHashMap,
};
use crate::dufo::{LtMapDufoPointXyzi, LtMapDufoPose, PoseTransform};

/// Points at least this far below the local floor are candidates.
const MARGIN_M: f64 = 0.20;
/// Lower bound of a floor slab's thickness. Below this depth a real ray may
/// legally continue under an overhang (stairwell, atrium).
const SLAB_M: f64 = 0.08;
const VOXEL_M: f64 = 0.10;
/// Bounds voxel indices to +/-100 km so neighborhood offsets never overflow `i32`
/// and 21-bit packed voxel keys stay lossless.
const MAX_CELL: i32 = 1_000_000;
const CELL_BIAS: i64 = 1 << 20;
/// Horizontal ring around the sensor used for local floor plane fitting.
const RING_MIN_M: f64 = 0.6;
const RING_MAX_M: f64 = 4.0;
/// Extended floor evidence radius for level floor frames (tilt <= `LEVEL_TILT_RAD`).
const EVIDENCE_MAX_M: f64 = 10.0;
const LEVEL_TILT_RAD: f64 = 0.0524; // 3 deg
const SEED_BAND_M: f64 = 0.15;
const INLIER_BAND_M: f64 = 0.06;
const MIN_FLOOR_POINTS: usize = 100;
const MAX_FLOOR_RMS_M: f64 = 0.03;
const MAX_FLOOR_OFFSET_M: f64 = 0.08;
const MAX_FLOOR_TILT_RAD: f64 = 0.1745; // 10 deg
/// Maximum plane-extrapolated height shift accepted on level-tilt frames.
const MAX_PLANE_SHIFT_M: f64 = 0.30;
const MAX_PLANE_CROSS_SHIFT_M: f64 = 0.35;
/// Grazing samples start past the crossing so the support disk never reaches
/// the floor *before* the crossing (pit rim, stair nosing).
const SAMPLE_START_M: f64 = 0.30;
const SAMPLE_STEP_M: f64 = 0.05;
const SUPPORT_RADIUS_M: f64 = 0.30;
const MIN_SUPPORT_VOXELS: usize = 14;
const MIN_QUAD_VOXELS: usize = 2;
const MIN_QUADS: usize = 3;
/// Minimum occupied cells in the immediate 3x3 over a grazing sample point;
/// prevents rays flying parallel to a balcony edge from grabbing slab evidence
/// purely off to one side.
const MIN_CENTER_CELLS: usize = 4;
/// Search window when re-anchoring floor height at a distant crossing.
const LOCAL_HEIGHT_TOL_M: f64 = 0.25;
const HEIGHT_TOL_M: f64 = 0.10;
const MIN_SAMPLES: usize = 2;
const MIN_COVER: f64 = 0.75;
const MIN_FLOOR_FRAMES: usize = 5;
/// Half-width in 0.1 m voxels of the solid patch checked for steep rays (5x5 = 0.5 m).
const INTERIOR_HALF_CELLS: i32 = 2;
const INTERIOR_MAX_HOLES: usize = 3;
const INTERIOR_BELOW_TOL_M: f64 = 0.06;
const INTERIOR_ABOVE_TOL_M: f64 = 0.08;
/// Forward distance past crossing before enforcing ray-above-floor clearance;
/// avoids rejecting flat floor voxels right at the crossing from 1-2 cm z noise.
const INTERIOR_FWD_CLEAR_M: f64 = 0.10;
/// Maximum ray descent slope (`tan(30 deg)`) eligible for the moderate-steep
/// forward-corridor interior check (bridges 13..30 deg specular reflections
/// while excluding near-vertical rays through narrow floor gratings).
const MAX_STEEP_FWD_SLOPE: f64 = 0.577_350_269_189_625_7;
const STEEP_FWD_MIN_ALONG_M: f64 = -0.05;
const STEEP_FWD_MAX_PERP_M: f64 = 0.15;
/// Strictly below-floor connected-component consensus: completes mirror-ghost
/// sheets whose rays crossed a glossy no-return floor patch when >=50% (and >=5)
/// of 0.1 m voxels in the component were already proven by Pass 3.
const CC_CELL_M: f64 = 0.30;
const CC_FLOOR_GAP_M: f64 = 0.18;
const CC_RING_CELLS: i32 = 2;
const CC_MIN_REM_VOXELS: usize = 5;
const CC_MIN_REM_FRAC: f64 = 0.50;
/// Caps Pass-4A neighborhood ceiling map so multi-floor / outdoor slopes never explode.
const CC_MAX_NBR_CELLS: usize = 262_144;
/// Strictly below-floor isolated deep outlier cleanup thresholds: removes lone
/// single-voxel spikes (>1.0 m below local floor, within 15 m of the observing
/// sensor, with zero other kept 0.1 m voxels within 0.35 m) ONLY when a Pass-3
/// reflection ghost cluster (>= 3 distinct 0.1 m Pass-3 voxels within 2.0 m)
/// sits nearby, so sparse outdoor downhill embankments/ditches stay intact.
const DEEP_ISOLATED_M: f64 = 1.0;
const DEEP_ISOLATED_MAX_RANGE_M: f64 = 15.0;
const DEEP_ISOLATED_RADIUS_M: f64 = 0.35;
const DEEP_ISOLATED_MAX_VOXELS: usize = 1;
const DEEP_ISOLATED_GHOST_RADIUS_M: f64 = 2.0;
const DEEP_ISOLATED_MIN_NEAR_GHOSTS: usize = 3;
/// Temporary mask marker for points removed by Pass 3/4A so Pass 4B's neighbor
/// check reads the pre-under-floor kept cloud and never cascades.
const MASK_PENDING: u8 = 2;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct UnderFloorStats {
    pub evaluated: bool,
    pub skip_reason: String,
    pub frames: usize,
    pub floor_frames: usize,
    pub sensor_height_m: f64,
    pub candidates: u64,
    pub removed: u64,
}

#[derive(Clone, Copy)]
struct FloorPlane {
    sx: f64,
    sy: f64,
    a: f64,
    b: f64,
    /// Floor height at the sensor's XY.
    c: f64,
    tilt: f64,
}

impl FloorPlane {
    #[inline]
    fn z_at(&self, x: f64, y: f64) -> f64 {
        self.a * (x - self.sx) + self.b * (y - self.sy) + self.c
    }

    /// Reference floor height used to select candidate below-floor points on
    /// gentle upward slopes without clipping downward ramps.
    #[inline]
    fn candidate_floor_z(&self, x: f64, y: f64) -> f64 {
        if self.tilt <= LEVEL_TILT_RAD {
            self.z_at(x, y)
                .clamp(self.c - MAX_PLANE_SHIFT_M, self.c + MAX_PLANE_SHIFT_M)
                .max(self.c)
        } else {
            self.c
        }
    }
}

/// Multi-view floor evidence: one representative height per 0.1 m voxel,
/// stored in a flat CSR array indexed by packed `(ix, iy)` column.
struct FloorEvidence {
    columns: FastHashMap<u64, (u32, u32)>,
    zs: Vec<f32>,
}

impl FloorEvidence {
    /// Deterministic merge of worker-local first-seen voxel records in ascending
    /// frame-chunk order so the resulting evidence is bit-identical for any thread count.
    fn from_ordered_chunks(chunks: Vec<Vec<(u64, i32, i32, f32)>>) -> Self {
        let total: usize = chunks.iter().map(Vec::len).sum();
        let mut seen = fast_set_with_capacity::<u64>(total.min(1 << 20));
        let col_cap = (total / 2).clamp(64, 1 << 19);
        let mut col_ids: FastHashMap<u64, u32> = fast_map_with_capacity(col_cap);
        let mut col_keys: Vec<u64> = Vec::with_capacity(col_cap);
        let mut col_counts: Vec<u32> = Vec::with_capacity(col_cap);
        let mut dedup: Vec<(u32, f32)> = Vec::with_capacity(total);
        for chunk in chunks {
            for (vk, ix, iy, z) in chunk {
                if seen.insert(vk) {
                    let key = pack_xy(ix, iy);
                    let cid = match col_ids.get(&key) {
                        Some(&id) => id,
                        None => {
                            let id = col_keys.len() as u32;
                            col_ids.insert(key, id);
                            col_keys.push(key);
                            col_counts.push(0);
                            id
                        }
                    };
                    col_counts[cid as usize] += 1;
                    dedup.push((cid, z));
                }
            }
        }
        let mut columns: FastHashMap<u64, (u32, u32)> = fast_map_with_capacity(col_keys.len());
        let mut col_write: Vec<u32> = Vec::with_capacity(col_keys.len());
        let mut cursor = 0u32;
        for (&key, &len) in col_keys.iter().zip(col_counts.iter()) {
            columns.insert(key, (cursor, len));
            col_write.push(cursor);
            cursor += len;
        }
        let mut zs = vec![0.0_f32; dedup.len()];
        for (cid, z) in dedup {
            let slot = &mut col_write[cid as usize];
            zs[*slot as usize] = z;
            *slot += 1;
        }
        Self { columns, zs }
    }

    #[inline(always)]
    fn col(&self, key: u64) -> Option<&[f32]> {
        let &(start, len) = self.columns.get(&key)?;
        Some(&self.zs[start as usize..(start + len) as usize])
    }

    /// Median height of 2D-spread floor evidence within `SUPPORT_RADIUS_M` of
    /// `(x, y)` and within `LOCAL_HEIGHT_TOL_M` of `near`.
    fn local_height(&self, x: f64, y: f64, near: f64) -> Option<f64> {
        if !x.is_finite() || !y.is_finite() || !near.is_finite() {
            return None;
        }
        let r = SUPPORT_RADIUS_M;
        let r2 = r * r;
        let (x0, x1) = (cell(x - r)?, cell(x + r)?);
        let (y0, y1) = (cell(y - r)?, cell(y + r)?);
        let mut zs = Vec::with_capacity(32);
        let mut quads = [0usize; 4];
        for ix in x0..=x1 {
            let cx = (ix as f64 + 0.5) * VOXEL_M - x;
            let cx2 = cx * cx;
            if cx2 > r2 {
                continue;
            }
            let qx = usize::from(cx < 0.0);
            for iy in y0..=y1 {
                let cy = (iy as f64 + 0.5) * VOXEL_M - y;
                if cx2 + cy * cy > r2 {
                    continue;
                }
                let q = qx | (usize::from(cy < 0.0) << 1);
                if let Some(col) = self.col(pack_xy(ix, iy)) {
                    for &z in col {
                        let zd = z as f64;
                        if (zd - near).abs() < LOCAL_HEIGHT_TOL_M {
                            zs.push(zd);
                            quads[q] += 1;
                        }
                    }
                }
            }
        }
        let filled_quads = quads.iter().filter(|&&c| c >= MIN_QUAD_VOXELS).count();
        if zs.len() < MIN_SUPPORT_VOXELS || filled_quads < MIN_QUADS {
            return None;
        }
        let mid = zs.len() / 2;
        zs.select_nth_unstable_by(mid, f64::total_cmp);
        Some(zs[mid])
    }

    /// True if floor evidence within `SUPPORT_RADIUS_M` and height `(lo, hi)` is
    /// area-dense across `MIN_QUADS` quadrants AND covers at least
    /// `MIN_CENTER_CELLS` cells in the immediate 3x3 directly over `(x, y)`.
    fn solid(&self, x: f64, y: f64, lo: f64, hi: f64) -> bool {
        if !x.is_finite() || !y.is_finite() || !lo.is_finite() || !hi.is_finite() {
            return false;
        }
        let r = SUPPORT_RADIUS_M;
        let r2 = r * r;
        let (Some(cx0), Some(cy0)) = (cell(x), cell(y)) else {
            return false;
        };
        let (Some(x0), Some(x1)) = (cell(x - r), cell(x + r)) else {
            return false;
        };
        let (Some(y0), Some(y1)) = (cell(y - r), cell(y + r)) else {
            return false;
        };
        let mut count = 0usize;
        let mut quads = [0usize; 4];
        let mut center_cells = 0usize;
        for ix in x0..=x1 {
            let cx = (ix as f64 + 0.5) * VOXEL_M - x;
            let cx2 = cx * cx;
            if cx2 > r2 {
                continue;
            }
            let qx = usize::from(cx < 0.0);
            let in_c3x = (ix - cx0).abs() <= 1;
            for iy in y0..=y1 {
                let cy = (iy as f64 + 0.5) * VOXEL_M - y;
                if cx2 + cy * cy > r2 {
                    continue;
                }
                let q = qx | (usize::from(cy < 0.0) << 1);
                if let Some(col) = self.col(pack_xy(ix, iy)) {
                    let mut hit_cell = false;
                    for &z in col {
                        let zd = z as f64;
                        if zd > lo && zd < hi {
                            count += 1;
                            quads[q] += 1;
                            hit_cell = true;
                        }
                    }
                    if hit_cell && in_c3x && (iy - cy0).abs() <= 1 {
                        center_cells += 1;
                    }
                }
            }
        }
        count >= MIN_SUPPORT_VOXELS
            && center_cells >= MIN_CENTER_CELLS
            && quads.iter().filter(|&&c| c >= MIN_QUAD_VOXELS).count() >= MIN_QUADS
    }

    /// True iff `(fx, fy)` lies inside a solid 5x5 (`0.5 x 0.5 m`) floor slab at
    /// height `h` with forward cells (`along > INTERIOR_FWD_CLEAR_M`) strictly
    /// above the descending ray. Up to `INTERIOR_MAX_HOLES` missing 0.1 m cells
    /// are tolerated when either:
    /// - every missing cell is 4-cardinal surrounded by valid floor in 7x7, or
    /// - `allow_forward` holds (`band < 0.35 m` and `slope <= 30 deg`) and every
    ///   missing cell sits on the outer 5x5 ring outside the 3x3 center and the
    ///   forward ray corridor (`along > -0.05 m`, `|perp| <= 0.15 m`).
    #[allow(clippy::too_many_arguments)]
    fn surrounded_interior(
        &self,
        fx: f64,
        fy: f64,
        h: f64,
        slope: f64,
        ux: f64,
        uy: f64,
        allow_forward: bool,
    ) -> bool {
        let (Some(cx), Some(cy)) = (cell(fx), cell(fy)) else {
            return false;
        };
        let hi = h + INTERIOR_ABOVE_TOL_M;
        let cell_ok = |dx: i32, dy: i32| -> bool {
            let Some(col) = self.col(pack_xy(cx + dx, cy + dy)) else {
                return false;
            };
            let px = (cx + dx) as f64 * VOXEL_M + 0.5 * VOXEL_M;
            let py = (cy + dy) as f64 * VOXEL_M + 0.5 * VOXEL_M;
            let along = (px - fx) * ux + (py - fy) * uy;
            let lo = if along > INTERIOR_FWD_CLEAR_M {
                (h - INTERIOR_BELOW_TOL_M).max(h - along * slope)
            } else {
                h - INTERIOR_BELOW_TOL_M
            };
            col.iter().any(|&z| {
                let zd = z as f64;
                zd > lo && zd < hi
            })
        };

        let mut holes = [(0i32, 0i32); INTERIOR_MAX_HOLES];
        let mut hole_count = 0usize;
        for dx in -INTERIOR_HALF_CELLS..=INTERIOR_HALF_CELLS {
            for dy in -INTERIOR_HALF_CELLS..=INTERIOR_HALF_CELLS {
                if !cell_ok(dx, dy) {
                    if hole_count >= INTERIOR_MAX_HOLES {
                        return false;
                    }
                    holes[hole_count] = (dx, dy);
                    hole_count += 1;
                }
            }
        }
        let all_surrounded = holes[..hole_count].iter().all(|&(hx, hy)| {
            cell_ok(hx - 1, hy)
                && cell_ok(hx + 1, hy)
                && cell_ok(hx, hy - 1)
                && cell_ok(hx, hy + 1)
        });
        if all_surrounded {
            return true;
        }
        if !allow_forward {
            return false;
        }
        holes[..hole_count].iter().all(|&(hx, hy)| {
            if hx.abs() < INTERIOR_HALF_CELLS && hy.abs() < INTERIOR_HALF_CELLS {
                return false;
            }
            let px = (cx + hx) as f64 * VOXEL_M + 0.5 * VOXEL_M;
            let py = (cy + hy) as f64 * VOXEL_M + 0.5 * VOXEL_M;
            let along = (px - fx) * ux + (py - fy) * uy;
            let perp = (-(px - fx) * uy + (py - fy) * ux).abs();
            !(along > STEEP_FWD_MIN_ALONG_M && perp <= STEEP_FWD_MAX_PERP_M)
        })
    }
}

#[inline(always)]
fn quant_cell(v: f64, step: f64) -> Option<i32> {
    if !v.is_finite() {
        return None;
    }
    let q = v / step;
    if q.abs() > MAX_CELL as f64 {
        return None;
    }
    Some(fast_floor_i64(q) as i32)
}

#[inline]
fn cell(v: f64) -> Option<i32> {
    quant_cell(v, VOXEL_M)
}

#[inline]
fn cc_cell(v: f64) -> Option<i32> {
    quant_cell(v, CC_CELL_M)
}

#[inline]
fn coarse_cell(v: f64) -> Option<i32> {
    quant_cell(v, DEEP_ISOLATED_RADIUS_M)
}

#[inline]
fn ghost_cell(v: f64) -> Option<i32> {
    quant_cell(v, DEEP_ISOLATED_GHOST_RADIUS_M)
}

#[inline]
fn pack_xy(ix: i32, iy: i32) -> u64 {
    ((ix as u32 as u64) << 32) | (iy as u32 as u64)
}

#[inline]
fn pack_voxel(ix: i32, iy: i32, iz: i32) -> u64 {
    (((ix as i64 + CELL_BIAS) as u64) << 42)
        | (((iy as i64 + CELL_BIAS) as u64) << 21)
        | ((iz as i64 + CELL_BIAS) as u64)
}

#[inline]
fn unpack_voxel(vk: u64) -> (i32, i32, i32) {
    const MASK21: u64 = (1 << 21) - 1;
    let ix = ((vk >> 42) & MASK21) as i64 - CELL_BIAS;
    let iy = ((vk >> 21) & MASK21) as i64 - CELL_BIAS;
    let iz = (vk & MASK21) as i64 - CELL_BIAS;
    (ix as i32, iy as i32, iz as i32)
}

#[inline]
fn finite_pt(p: &LtMapDufoPointXyzi) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

fn resolve_threads(requested: usize, frames: usize) -> usize {
    let base = if requested > 0 {
        requested.clamp(1, 32)
    } else {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(4)
            .clamp(2, 12)
    };
    base.min(frames.max(1))
}

/// Partition `0..frame_spans.len()` into up to `parts` contiguous non-empty
/// frame ranges balanced by point count.
fn partition_frames(frame_spans: &[(usize, usize)], parts: usize) -> Vec<(usize, usize)> {
    let n = frame_spans.len();
    if n == 0 {
        return Vec::new();
    }
    let parts = parts.clamp(1, n);
    let total_pts = frame_spans.last().map(|s| s.1).unwrap_or(0);
    if parts == 1 || total_pts == 0 {
        return vec![(0, n)];
    }
    let mut ranges = Vec::with_capacity(parts);
    let mut start = 0usize;
    for k in 1..parts {
        let target_pts = (total_pts * k) / parts;
        let mut end = start + 1;
        while end < n - (parts - k) && frame_spans[end - 1].1 < target_pts {
            end += 1;
        }
        ranges.push((start, end));
        start = end;
    }
    ranges.push((start, n));
    ranges
}

/// Marks below-floor returns that pass through an observed floor slab.
///
/// `frame_spans[i] = (start, end)` locates keyframe `i`'s transformed world
/// points inside `source`, matching `poses[i]`. Already-marked indices in
/// `mask` (e.g., from DUFOMap) are skipped so `stats.removed` reports net
/// additional removals.
pub fn mark_under_floor(
    poses: &[LtMapDufoPose],
    sensor_origin: [f32; 3],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
) -> UnderFloorStats {
    mark_under_floor_threads(poses, sensor_origin, frame_spans, source, mask, 0)
}

pub(crate) fn mark_under_floor_threads(
    poses: &[LtMapDufoPose],
    sensor_origin: [f32; 3],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
    num_threads: usize,
) -> UnderFloorStats {
    let mut stats = UnderFloorStats {
        frames: poses.len(),
        ..UnderFloorStats::default()
    };
    if poses.len() != frame_spans.len() || source.len() != mask.len() {
        stats.skip_reason = "map_patch_mismatch".into();
        return stats;
    }
    let mut expected_start = 0usize;
    for &(start, end) in frame_spans {
        if start != expected_start || end < start || end > source.len() {
            stats.skip_reason = "map_patch_mismatch".into();
            return stats;
        }
        expected_start = end;
    }
    if expected_start != source.len() {
        stats.skip_reason = "map_patch_mismatch".into();
        return stats;
    }
    if !sensor_origin.iter().all(|v| v.is_finite()) {
        stats.skip_reason = "invalid_sensor_origin".into();
        return stats;
    }

    let sensors: Vec<Option<[f64; 3]>> = poses
        .iter()
        .map(|pose| {
            let norm2 = pose.qw * pose.qw
                + pose.qx * pose.qx
                + pose.qy * pose.qy
                + pose.qz * pose.qz;
            if !pose.tx.is_finite()
                || !pose.ty.is_finite()
                || !pose.tz.is_finite()
                || !norm2.is_finite()
                || norm2 < 1e-12
            {
                return None;
            }
            let s = PoseTransform::from_pose(pose).apply_xyz(
                sensor_origin[0],
                sensor_origin[1],
                sensor_origin[2],
            );
            let sd = [s[0] as f64, s[1] as f64, s[2] as f64];
            sd.iter().all(|v| v.is_finite()).then_some(sd)
        })
        .collect();

    let worker_count = resolve_threads(num_threads, poses.len());
    let chunks = partition_frames(frame_spans, worker_count);

    // Pass 1: median sensor height above the local floor across all keyframes.
    let mut heights: Vec<f64> = if chunks.len() <= 1 {
        let mut zs_scratch = Vec::with_capacity(512);
        frame_spans
            .iter()
            .enumerate()
            .filter_map(|(i, &(start, end))| {
                raw_sensor_height(sensors[i]?, &source[start..end], &mut zs_scratch)
            })
            .collect()
    } else {
        std::thread::scope(|scope| {
            let handles: Vec<_> = chunks
                .iter()
                .map(|&(f0, f1)| {
                    let spans_ref = &frame_spans[f0..f1];
                    let sensors_ref = &sensors[f0..f1];
                    scope.spawn(move || {
                        let mut local = Vec::with_capacity(spans_ref.len());
                        let mut zs_scratch = Vec::with_capacity(512);
                        for (k, &(start, end)) in spans_ref.iter().enumerate() {
                            if let Some(s) = sensors_ref[k] {
                                if let Some(h) =
                                    raw_sensor_height(s, &source[start..end], &mut zs_scratch)
                                {
                                    local.push(h);
                                }
                            }
                        }
                        local
                    })
                })
                .collect();
            let mut all = Vec::with_capacity(poses.len());
            for h in handles {
                all.extend(h.join().unwrap());
            }
            all
        })
    };
    if heights.len() < MIN_FLOOR_FRAMES {
        stats.skip_reason = "insufficient_floor_frames".into();
        return stats;
    }
    let mid = heights.len() / 2;
    heights.select_nth_unstable_by(mid, f64::total_cmp);
    let sensor_height = heights[mid];
    if !sensor_height.is_finite() {
        stats.skip_reason = "insufficient_floor_frames".into();
        return stats;
    }
    stats.sensor_height_m = sensor_height;

    // Pass 2: seeded floor plane per keyframe and deterministic multi-view floor evidence.
    let (planes, evidence) = build_planes_and_evidence(
        &sensors,
        frame_spans,
        source,
        sensor_height,
        &chunks,
    );
    stats.floor_frames = planes.iter().filter(|p| p.is_some()).count();

    // Pass 3: test below-floor candidates of keyframes with a trusted floor.
    let (candidates, slab_removed, removed_cands, surv_cands) = eval_slab_candidates(
        &sensors,
        &planes,
        frame_spans,
        source,
        mask,
        &evidence,
        &chunks,
    );
    stats.candidates = candidates;
    stats.removed = slab_removed;

    // Pass 4: single parallel scan over `source` serving both strictly-below-floor
    // multi-view ghost cluster completion (4A) and lone deep spike cleanup (4B).
    let (post_removed, pending_4a) =
        mark_post_pass(&removed_cands, &surv_cands, source, mask, &chunks);
    stats.removed += post_removed;

    // Finalize only Pass-3/4A pending indices (`MASK_PENDING` -> 1).
    for c in &removed_cands {
        mask[c.idx] = 1;
    }
    for idx in pending_4a {
        mask[idx] = 1;
    }

    stats.evaluated = true;
    stats
}

fn build_planes_and_evidence(
    sensors: &[Option<[f64; 3]>],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    sensor_height: f64,
    chunks: &[(usize, usize)],
) -> (Vec<Option<FloorPlane>>, FloorEvidence) {
    let run_chunk = |f0: usize, f1: usize| {
        let mut local_planes = Vec::with_capacity(f1 - f0);
        let mut local_seen = fast_set_with_capacity::<u64>(1 << 14);
        let mut local_entries: Vec<(u64, i32, i32, f32)> = Vec::with_capacity(1 << 14);
        let mut seed_scratch = Vec::with_capacity(512);
        let mut inlier_scratch = Vec::with_capacity(512);
        let r_min_sq = RING_MIN_M * RING_MIN_M;
        for i in f0..f1 {
            let Some(s) = sensors[i] else {
                local_planes.push(None);
                continue;
            };
            let (start, end) = frame_spans[i];
            let world = &source[start..end];
            let plane = fit_floor(
                s,
                s[2] - sensor_height,
                world,
                &mut seed_scratch,
                &mut inlier_scratch,
            );
            if let Some(pl) = plane {
                let r_max = if pl.tilt <= LEVEL_TILT_RAD {
                    EVIDENCE_MAX_M
                } else {
                    RING_MAX_M
                };
                let r_max_sq = r_max * r_max;
                let max_dz = r_max * pl.a.hypot(pl.b) + INLIER_BAND_M + 1e-3;
                let ez_lo = (pl.c - max_dz) as f32;
                let ez_hi = (pl.c + max_dz) as f32;
                let er_bound = (r_max + 1e-3) as f32;
                let sx_f32 = s[0] as f32;
                let sy_f32 = s[1] as f32;
                for p in world {
                    if !(p.z > ez_lo
                        && p.z < ez_hi
                        && (p.x - sx_f32).abs() < er_bound
                        && (p.y - sy_f32).abs() < er_bound)
                    {
                        continue;
                    }
                    if !finite_pt(p) {
                        continue;
                    }
                    let (px, py, pz) = (p.x as f64, p.y as f64, p.z as f64);
                    let dx = px - s[0];
                    let dy = py - s[1];
                    let d2 = dx * dx + dy * dy;
                    if d2 > r_min_sq
                        && d2 < r_max_sq
                        && (pz - pl.z_at(px, py)).abs() < INLIER_BAND_M
                    {
                        if let (Some(ix), Some(iy), Some(iz)) = (cell(px), cell(py), cell(pz)) {
                            let vk = pack_voxel(ix, iy, iz);
                            if local_seen.insert(vk) {
                                local_entries.push((vk, ix, iy, p.z));
                            }
                        }
                    }
                }
            }
            local_planes.push(plane);
        }
        (local_planes, local_entries)
    };

    if chunks.len() <= 1 {
        let (planes, entries) = run_chunk(0, frame_spans.len());
        return (planes, FloorEvidence::from_ordered_chunks(vec![entries]));
    }

    let results: Vec<_> = std::thread::scope(|scope| {
        let handles: Vec<_> = chunks
            .iter()
            .map(|&(f0, f1)| scope.spawn(move || run_chunk(f0, f1)))
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });
    let mut planes = Vec::with_capacity(frame_spans.len());
    let mut ordered_entries = Vec::with_capacity(results.len());
    for (pl, ent) in results {
        planes.extend(pl);
        ordered_entries.push(ent);
    }
    (planes, FloorEvidence::from_ordered_chunks(ordered_entries))
}

struct SlabCandidate {
    idx: usize,
    p: [f64; 3],
    h_ref: f64,
    range_sq: f64,
}

fn eval_slab_candidates(
    sensors: &[Option<[f64; 3]>],
    planes: &[Option<FloorPlane>],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
    evidence: &FloorEvidence,
    chunks: &[(usize, usize)],
) -> (u64, u64, Vec<SlabCandidate>, Vec<SlabCandidate>) {
    let run_chunk = |f0: usize, f1: usize, mask_slice: &mut [u8], base_pt: usize| {
        let mut cands = 0u64;
        let mut removed = 0u64;
        let mut rem_list = Vec::new();
        let mut surv_list = Vec::new();
        for i in f0..f1 {
            let (Some(s), Some(pl)) = (sensors[i], planes[i]) else {
                continue;
            };
            let (start, end) = frame_spans[i];
            let cand_ceil_f32 = (if pl.tilt <= LEVEL_TILT_RAD {
                pl.c + MAX_PLANE_SHIFT_M
            } else {
                pl.c
            } - MARGIN_M
                + 1e-2) as f32;
            for (j, q) in source[start..end].iter().enumerate() {
                let idx = start + j;
                let local_idx = idx - base_pt;
                if !(q.z < cand_ceil_f32) || mask_slice[local_idx] != 0 || !finite_pt(q) {
                    continue;
                }
                let p = [q.x as f64, q.y as f64, q.z as f64];
                let cand_floor = pl.candidate_floor_z(p[0], p[1]);
                if p[2] >= cand_floor - MARGIN_M {
                    continue;
                }
                cands += 1;
                let (hit, h_ref) = passes_through_slab(s, p, &pl, evidence);
                let (sdx, sdy, sdz) = (p[0] - s[0], p[1] - s[1], p[2] - s[2]);
                let rec = SlabCandidate {
                    idx,
                    p,
                    h_ref,
                    range_sq: sdx * sdx + sdy * sdy + sdz * sdz,
                };
                if hit {
                    mask_slice[local_idx] = MASK_PENDING;
                    removed += 1;
                    rem_list.push(rec);
                } else {
                    surv_list.push(rec);
                }
            }
        }
        (cands, removed, rem_list, surv_list)
    };

    if chunks.len() <= 1 {
        return run_chunk(0, frame_spans.len(), mask, 0);
    }

    // Split `mask` into disjoint contiguous mutable slices matching each chunk's point span.
    let mut slices: Vec<(usize, usize, usize, &mut [u8])> = Vec::with_capacity(chunks.len());
    let mut rest = mask;
    let mut cursor = 0usize;
    for &(f0, f1) in chunks {
        let pt_start = frame_spans[f0].0;
        let pt_end = frame_spans[f1 - 1].1;
        let len = pt_end - pt_start;
        debug_assert_eq!(cursor, pt_start);
        let (head, tail) = rest.split_at_mut(len);
        slices.push((f0, f1, pt_start, head));
        rest = tail;
        cursor = pt_end;
    }

    let results: Vec<_> = std::thread::scope(|scope| {
        let handles: Vec<_> = slices
            .into_iter()
            .map(|(f0, f1, base_pt, mslice)| {
                scope.spawn(move || run_chunk(f0, f1, mslice, base_pt))
            })
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });

    let mut total_cands = 0u64;
    let mut total_removed = 0u64;
    let mut all_rem = Vec::new();
    let mut all_surv = Vec::new();
    for (c, r, rl, sl) in results {
        total_cands += c;
        total_removed += r;
        all_rem.extend(rl);
        all_surv.extend(sl);
    }
    (total_cands, total_removed, all_rem, all_surv)
}

/// Runs strictly-below-floor connected-component ghost completion (Pass 4A) and
/// lone deep outlier cleanup (Pass 4B) using one shared parallel scan of `source`.
fn mark_post_pass(
    removed_cands: &[SlabCandidate],
    surv_cands: &[SlabCandidate],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
    chunks: &[(usize, usize)],
) -> (u64, Vec<usize>) {
    if surv_cands.is_empty() {
        return (0, Vec::new());
    }

    // Build Pass-4A local floor cutoffs (`nbr_ceil`) seeded ONLY from Pass-3 `removed_cands`
    // (never all `surv_cands`, which span entire lower floors / outdoor slopes).
    // Also collect deduplicated 0.1 m Pass-3 voxels whenever >= `DEEP_ISOLATED_MIN_NEAR_GHOSTS`
    // so Pass 4B can require a nearby Pass-3 reflection cluster before pruning lone deep points.
    let need_rem_vox = removed_cands.len() >= DEEP_ISOLATED_MIN_NEAR_GHOSTS;
    let run_cc = removed_cands.len() >= CC_MIN_REM_VOXELS;
    let mut rem_vox10 = fast_set_with_capacity::<u64>(if need_rem_vox {
        removed_cands.len().min(1 << 16)
    } else {
        0
    });
    let mut kept_vox10 = fast_set_with_capacity::<u64>(if run_cc {
        removed_cands.len().min(1 << 16)
    } else {
        0
    });
    let mut nbr_ceil: FastHashMap<u64, f64> = fast_map_with_capacity(if run_cc {
        (removed_cands.len().min(1 << 14)) * 4
    } else {
        0
    });
    let mut cc_max_z = f64::NEG_INFINITY;
    let mut cc_min_gx = i32::MAX;
    let mut cc_max_gx = i32::MIN;
    let mut cc_min_gy = i32::MAX;
    let mut cc_max_gy = i32::MIN;

    if need_rem_vox {
        let mut cell_ceil: FastHashMap<u64, f64> = fast_map_with_capacity(if run_cc {
            removed_cands.len().min(1 << 14)
        } else {
            0
        });
        for c in removed_cands {
            if let (Some(ix), Some(iy), Some(iz)) = (cell(c.p[0]), cell(c.p[1]), cell(c.p[2])) {
                rem_vox10.insert(pack_voxel(ix, iy, iz));
            }
            if run_cc {
                if let (Some(gx), Some(gy), Some(gz)) =
                    (cc_cell(c.p[0]), cc_cell(c.p[1]), cc_cell(c.p[2]))
                {
                    let ck = pack_voxel(gx, gy, gz);
                    let lim = c.h_ref - CC_FLOOR_GAP_M;
                    cell_ceil
                        .entry(ck)
                        .and_modify(|v| *v = v.min(lim))
                        .or_insert(lim);
                }
            }
        }
        if run_cc && rem_vox10.len() >= CC_MIN_REM_VOXELS && !cell_ceil.is_empty() {
            // Pick a deterministic halo radius that bounds `nbr_ceil` <= `CC_MAX_NBR_CELLS`.
            let halo_r = if cell_ceil.len().saturating_mul(125) <= CC_MAX_NBR_CELLS {
                CC_RING_CELLS
            } else if cell_ceil.len().saturating_mul(27) <= CC_MAX_NBR_CELLS {
                1
            } else if cell_ceil.len() <= CC_MAX_NBR_CELLS {
                0
            } else {
                -1
            };
            if halo_r >= 0 {
                for (&ck, &lim) in &cell_ceil {
                    cc_max_z = cc_max_z.max(lim);
                    let (gx, gy, gz) = unpack_voxel(ck);
                    for ox in -halo_r..=halo_r {
                        for oy in -halo_r..=halo_r {
                            for oz in -halo_r..=halo_r {
                                let (nx, ny, nz) = (gx + ox, gy + oy, gz + oz);
                                if nx.abs() > MAX_CELL
                                    || ny.abs() > MAX_CELL
                                    || nz.abs() > MAX_CELL
                                {
                                    continue;
                                }
                                if nx < cc_min_gx { cc_min_gx = nx; }
                                if nx > cc_max_gx { cc_max_gx = nx; }
                                if ny < cc_min_gy { cc_min_gy = ny; }
                                if ny > cc_max_gy { cc_max_gy = ny; }
                                let nb = pack_voxel(nx, ny, nz);
                                nbr_ceil
                                    .entry(nb)
                                    .and_modify(|v| *v = v.min(lim))
                                    .or_insert(lim);
                            }
                        }
                    }
                }
            }
        }
    }

    let do_cc = !nbr_ceil.is_empty();
    let (cc_x_lo, cc_x_hi, cc_y_lo, cc_y_hi) = if do_cc {
        (
            (cc_min_gx as f64 * CC_CELL_M - 1e-3) as f32,
            ((cc_max_gx + 1) as f64 * CC_CELL_M + 1e-3) as f32,
            (cc_min_gy as f64 * CC_CELL_M - 1e-3) as f32,
            ((cc_max_gy + 1) as f64 * CC_CELL_M + 1e-3) as f32,
        )
    } else {
        (f32::INFINITY, f32::NEG_INFINITY, f32::INFINITY, f32::NEG_INFINITY)
    };
    if do_cc {
        for c in surv_cands {
            if c.p[0] < cc_x_lo as f64
                || c.p[0] > cc_x_hi as f64
                || c.p[1] < cc_y_lo as f64
                || c.p[1] > cc_y_hi as f64
            {
                continue;
            }
            if let (Some(gx), Some(gy), Some(gz)) =
                (cc_cell(c.p[0]), cc_cell(c.p[1]), cc_cell(c.p[2]))
            {
                if nbr_ceil.contains_key(&pack_voxel(gx, gy, gz)) {
                    if let (Some(ix), Some(iy), Some(iz)) =
                        (cell(c.p[0]), cell(c.p[1]), cell(c.p[2]))
                    {
                        let vk = pack_voxel(ix, iy, iz);
                        if !rem_vox10.contains(&vk) {
                            kept_vox10.insert(vk);
                        }
                    }
                }
            }
        }
    }

    // Build Pass-4B deep-outlier coarse neighborhood table (range-gated <= 15 m from sensor
    // and gated to survivors within 2.0 m of a Pass-3 reflection ghost cluster so sparse
    // outdoor downhill embankments/ditches whose rays never crossed a floor slab stay intact).
    let deep_max_r2 = DEEP_ISOLATED_MAX_RANGE_M * DEEP_ISOLATED_MAX_RANGE_M;
    let ghost_r2 = DEEP_ISOLATED_GHOST_RADIUS_M * DEEP_ISOLATED_GHOST_RADIUS_M;
    let deep: Vec<&SlabCandidate> = if rem_vox10.len() >= DEEP_ISOLATED_MIN_NEAR_GHOSTS {
        let mut rem_grid: FastHashMap<u64, Vec<[f64; 3]>> =
            fast_map_with_capacity((rem_vox10.len() / 8).clamp(16, 1 << 14));
        let (mut r_min_x, mut r_max_x) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut r_min_y, mut r_max_y) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut r_min_z, mut r_max_z) = (f64::INFINITY, f64::NEG_INFINITY);
        for &vk in &rem_vox10 {
            let (ix, iy, iz) = unpack_voxel(vk);
            let p = [
                (ix as f64 + 0.5) * VOXEL_M,
                (iy as f64 + 0.5) * VOXEL_M,
                (iz as f64 + 0.5) * VOXEL_M,
            ];
            r_min_x = r_min_x.min(p[0]);
            r_max_x = r_max_x.max(p[0]);
            r_min_y = r_min_y.min(p[1]);
            r_max_y = r_max_y.max(p[1]);
            r_min_z = r_min_z.min(p[2]);
            r_max_z = r_max_z.max(p[2]);
            if let (Some(gx), Some(gy), Some(gz)) =
                (ghost_cell(p[0]), ghost_cell(p[1]), ghost_cell(p[2]))
            {
                rem_grid.entry(pack_voxel(gx, gy, gz)).or_default().push(p);
            }
        }
        let pad = DEEP_ISOLATED_GHOST_RADIUS_M + 1e-6;
        let near_ghost_cluster = |p: [f64; 3]| -> bool {
            if p[0] < r_min_x - pad
                || p[0] > r_max_x + pad
                || p[1] < r_min_y - pad
                || p[1] > r_max_y + pad
                || p[2] < r_min_z - pad
                || p[2] > r_max_z + pad
            {
                return false;
            }
            let (Some(gx), Some(gy), Some(gz)) =
                (ghost_cell(p[0]), ghost_cell(p[1]), ghost_cell(p[2]))
            else {
                return false;
            };
            let mut near = 0usize;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let (nx, ny, nz) = (gx + dx, gy + dy, gz + dz);
                        if nx.abs() > MAX_CELL || ny.abs() > MAX_CELL || nz.abs() > MAX_CELL {
                            continue;
                        }
                        if let Some(pts) = rem_grid.get(&pack_voxel(nx, ny, nz)) {
                            for gp in pts {
                                let ddx = gp[0] - p[0];
                                let ddy = gp[1] - p[1];
                                let ddz = gp[2] - p[2];
                                if ddx * ddx + ddy * ddy + ddz * ddz <= ghost_r2 {
                                    near += 1;
                                    if near >= DEEP_ISOLATED_MIN_NEAR_GHOSTS {
                                        return true;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            false
        };
        surv_cands
            .iter()
            .filter(|c| {
                c.h_ref - c.p[2] > DEEP_ISOLATED_M
                    && c.range_sq <= deep_max_r2
                    && near_ghost_cluster(c.p)
            })
            .collect()
    } else {
        Vec::new()
    };
    let mut deep_min_x = f64::INFINITY;
    let mut deep_max_x = f64::NEG_INFINITY;
    let mut deep_min_y = f64::INFINITY;
    let mut deep_max_y = f64::NEG_INFINITY;
    let mut deep_min_z = f64::INFINITY;
    let mut deep_max_z = f64::NEG_INFINITY;
    let mut center_coarse = fast_set_with_capacity::<u64>(deep.len().min(1 << 14));
    let mut needed_coarse = fast_set_with_capacity::<u64>(deep.len().min(1 << 15) * 4);
    for c in &deep {
        deep_min_x = deep_min_x.min(c.p[0]);
        deep_max_x = deep_max_x.max(c.p[0]);
        deep_min_y = deep_min_y.min(c.p[1]);
        deep_max_y = deep_max_y.max(c.p[1]);
        deep_min_z = deep_min_z.min(c.p[2]);
        deep_max_z = deep_max_z.max(c.p[2]);
        let (Some(gx), Some(gy), Some(gz)) = (
            coarse_cell(c.p[0]),
            coarse_cell(c.p[1]),
            coarse_cell(c.p[2]),
        ) else {
            continue;
        };
        if !center_coarse.insert(pack_voxel(gx, gy, gz)) {
            continue;
        }
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let (nx, ny, nz) = (gx + dx, gy + dy, gz + dz);
                    if nx.abs() <= MAX_CELL && ny.abs() <= MAX_CELL && nz.abs() <= MAX_CELL {
                        needed_coarse.insert(pack_voxel(nx, ny, nz));
                    }
                }
            }
        }
    }

    let do_iso = !needed_coarse.is_empty();
    if !do_cc && !do_iso {
        return (0, Vec::new());
    }

    let iso_pad = 2.0 * DEEP_ISOLATED_RADIUS_M + 1e-3;
    let iso_x_lo = (deep_min_x - iso_pad) as f32;
    let iso_x_hi = (deep_max_x + iso_pad) as f32;
    let iso_y_lo = (deep_min_y - iso_pad) as f32;
    let iso_y_hi = (deep_max_y + iso_pad) as f32;
    let iso_z_lo = (deep_min_z - DEEP_ISOLATED_RADIUS_M - 1e-3) as f32;
    let iso_z_hi = (deep_max_z + DEEP_ISOLATED_RADIUS_M + 1e-3) as f32;
    let cc_z_hi = (cc_max_z + 1e-3) as f32;
    let scan_z_hi = if do_cc && do_iso {
        cc_z_hi.max(iso_z_hi)
    } else if do_cc {
        cc_z_hi
    } else {
        iso_z_hi
    };

    // Single parallel scan of `source` gathering pre-UF kept 0.1 m voxels for both 4A and 4B.
    let mask_ref: &[u8] = mask;
    let collect_chunk = |pt_start: usize, pt_end: usize| {
        let mut local_cc_kept = fast_set_with_capacity::<u64>(if do_cc { 1024 } else { 0 });
        let mut local_iso_seen = fast_set_with_capacity::<u64>(if do_iso { 1024 } else { 0 });
        let mut local_iso_vox: Vec<(u64, u64, [f32; 3])> = Vec::new();
        for idx in pt_start..pt_end {
            // Check Z upper bound before loading `mask_ref[idx]` (>99% of points skip).
            let q = &source[idx];
            if !(q.z <= scan_z_hi) {
                continue;
            }
            let in_cc_xy = do_cc
                && q.x >= cc_x_lo
                && q.x <= cc_x_hi
                && q.y >= cc_y_lo
                && q.y <= cc_y_hi
                && q.z <= cc_z_hi;
            let in_iso_box = do_iso
                && q.z >= iso_z_lo
                && q.z <= iso_z_hi
                && q.x >= iso_x_lo
                && q.x <= iso_x_hi
                && q.y >= iso_y_lo
                && q.y <= iso_y_hi;
            if !in_cc_xy && !in_iso_box {
                continue;
            }
            // `mask == 1` is prior DUFOMap removal; `0` is kept; `MASK_PENDING` is Pass 3.
            let m = mask_ref[idx];
            if m == 1 || !finite_pt(q) {
                continue;
            }
            let (px, py, pz) = (q.x as f64, q.y as f64, q.z as f64);
            let mut cached_v10: Option<u64> = None;

            if in_cc_xy && m == 0 {
                if let (Some(gx), Some(gy), Some(gz)) = (cc_cell(px), cc_cell(py), cc_cell(pz)) {
                    if let Some(&lim) = nbr_ceil.get(&pack_voxel(gx, gy, gz)) {
                        if pz < lim {
                            if let (Some(ix), Some(iy), Some(iz)) = (cell(px), cell(py), cell(pz)) {
                                let vk = pack_voxel(ix, iy, iz);
                                cached_v10 = Some(vk);
                                if !rem_vox10.contains(&vk) {
                                    local_cc_kept.insert(vk);
                                }
                            }
                        }
                    }
                }
            }
            // Treat `MASK_PENDING` points as pre-UF neighbors for 4B so isolated
            // cleanup never cascades from Pass-3 removals.
            if in_iso_box {
                if let (Some(gx), Some(gy), Some(gz)) =
                    (coarse_cell(px), coarse_cell(py), coarse_cell(pz))
                {
                    let ck = pack_voxel(gx, gy, gz);
                    if needed_coarse.contains(&ck) {
                        let vk_opt = cached_v10.or_else(|| {
                            Some(pack_voxel(cell(px)?, cell(py)?, cell(pz)?))
                        });
                        if let Some(vk) = vk_opt {
                            if local_iso_seen.insert(vk) {
                                local_iso_vox.push((ck, vk, [q.x, q.y, q.z]));
                            }
                        }
                    }
                }
            }
        }
        (local_cc_kept, local_iso_vox)
    };

    let pt_ranges: Vec<(usize, usize)> = if chunks.len() <= 1 {
        vec![(0, source.len())]
    } else {
        let n_parts = chunks.len();
        let step = source.len().div_ceil(n_parts);
        (0..n_parts)
            .map(|k| ((k * step).min(source.len()), ((k + 1) * step).min(source.len())))
            .filter(|&(a, b)| a < b)
            .collect()
    };

    let scan_chunks: Vec<_> = if pt_ranges.len() <= 1 {
        vec![collect_chunk(0, source.len())]
    } else {
        std::thread::scope(|scope| {
            let handles: Vec<_> = pt_ranges
                .iter()
                .map(|&(a, b)| scope.spawn(move || collect_chunk(a, b)))
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        })
    };

    let mut global_iso_seen = fast_set_with_capacity::<u64>(if do_iso { 1024 } else { 0 });
    let mut coarse_vox: FastHashMap<u64, Vec<[f32; 3]>> =
        fast_map_with_capacity(if do_iso { needed_coarse.len().min(1 << 15) } else { 0 });
    for (cc_set, iso_vec) in scan_chunks {
        if do_cc {
            kept_vox10.extend(cc_set);
        }
        if do_iso {
            for (ck, vk, pt) in iso_vec {
                if global_iso_seen.insert(vk) {
                    coarse_vox.entry(ck).or_default().push(pt);
                }
            }
        }
    }

    let mut total_added = 0u64;
    let mut pending_4a = Vec::new();

    // Pass 4A: 26-neighbor connected components on `CC_CELL_M` grid strictly below floor.
    if do_cc {
        let mut cell_rem: FastHashMap<u64, usize> =
            fast_map_with_capacity(rem_vox10.len().min(1 << 14));
        let mut cell_kept: FastHashMap<u64, usize> =
            fast_map_with_capacity(kept_vox10.len().min(1 << 15));
        let to_cc_key = |vk: u64| -> Option<u64> {
            let (ix, iy, iz) = unpack_voxel(vk);
            let gx = cc_cell((ix as f64 + 0.5) * VOXEL_M)?;
            let gy = cc_cell((iy as f64 + 0.5) * VOXEL_M)?;
            let gz = cc_cell((iz as f64 + 0.5) * VOXEL_M)?;
            Some(pack_voxel(gx, gy, gz))
        };
        for &vk in &rem_vox10 {
            if let Some(ck) = to_cc_key(vk) {
                *cell_rem.entry(ck).or_insert(0) += 1;
            }
        }
        for &vk in &kept_vox10 {
            if let Some(ck) = to_cc_key(vk) {
                *cell_kept.entry(ck).or_insert(0) += 1;
            }
        }

        let mut visited = fast_set_with_capacity::<u64>(cell_rem.len() + cell_kept.len());
        let mut ghost_cells = fast_set_with_capacity::<u64>(cell_rem.len());
        let mut queue = VecDeque::new();
        let mut comp = Vec::new();

        for &seed in cell_rem.keys() {
            if !visited.insert(seed) {
                continue;
            }
            queue.clear();
            comp.clear();
            queue.push_back(seed);
            let mut tot_r = 0usize;
            let mut tot_k = 0usize;
            while let Some(cur) = queue.pop_front() {
                comp.push(cur);
                tot_r += cell_rem.get(&cur).copied().unwrap_or(0);
                tot_k += cell_kept.get(&cur).copied().unwrap_or(0);
                let (gx, gy, gz) = unpack_voxel(cur);
                for ox in -1..=1 {
                    for oy in -1..=1 {
                        for oz in -1..=1 {
                            if ox == 0 && oy == 0 && oz == 0 {
                                continue;
                            }
                            let (nx, ny, nz) = (gx + ox, gy + oy, gz + oz);
                            if nx.abs() > MAX_CELL || ny.abs() > MAX_CELL || nz.abs() > MAX_CELL {
                                continue;
                            }
                            let nb = pack_voxel(nx, ny, nz);
                            if (cell_rem.contains_key(&nb) || cell_kept.contains_key(&nb))
                                && visited.insert(nb)
                            {
                                queue.push_back(nb);
                            }
                        }
                    }
                }
            }
            if tot_r >= CC_MIN_REM_VOXELS
                && (tot_r as f64) >= CC_MIN_REM_FRAC * (tot_r + tot_k) as f64
            {
                ghost_cells.extend(comp.iter().copied());
            }
        }

        if !ghost_cells.is_empty() {
            for c in surv_cands {
                if c.p[0] < cc_x_lo as f64
                    || c.p[0] > cc_x_hi as f64
                    || c.p[1] < cc_y_lo as f64
                    || c.p[1] > cc_y_hi as f64
                {
                    continue;
                }
                if let (Some(gx), Some(gy), Some(gz)) =
                    (cc_cell(c.p[0]), cc_cell(c.p[1]), cc_cell(c.p[2]))
                {
                    if ghost_cells.contains(&pack_voxel(gx, gy, gz)) && mask[c.idx] == 0 {
                        mask[c.idx] = MASK_PENDING;
                        pending_4a.push(c.idx);
                        total_added += 1;
                    }
                }
            }
        }
    }

    // Pass 4B: lone deep single-voxel spike cleanup on remaining unmarked survivors.
    if do_iso {
        let r2 = DEEP_ISOLATED_RADIUS_M * DEEP_ISOLATED_RADIUS_M;
        let is_isolated = |c: &SlabCandidate| -> bool {
            let (Some(gx), Some(gy), Some(gz)) = (
                coarse_cell(c.p[0]),
                coarse_cell(c.p[1]),
                coarse_cell(c.p[2]),
            ) else {
                return false;
            };
            let mut count = 0usize;
            if let Some(pts) = coarse_vox.get(&pack_voxel(gx, gy, gz)) {
                for pt in pts {
                    let ddx = pt[0] as f64 - c.p[0];
                    let ddy = pt[1] as f64 - c.p[1];
                    let ddz = pt[2] as f64 - c.p[2];
                    if ddx * ddx + ddy * ddy + ddz * ddz <= r2 {
                        count += 1;
                        if count > DEEP_ISOLATED_MAX_VOXELS {
                            return false;
                        }
                    }
                }
            }
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        if let Some(pts) = coarse_vox.get(&pack_voxel(gx + dx, gy + dy, gz + dz)) {
                            for pt in pts {
                                let ddx = pt[0] as f64 - c.p[0];
                                let ddy = pt[1] as f64 - c.p[1];
                                let ddz = pt[2] as f64 - c.p[2];
                                if ddx * ddx + ddy * ddy + ddz * ddz <= r2 {
                                    count += 1;
                                    if count > DEEP_ISOLATED_MAX_VOXELS {
                                        return false;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            count <= DEEP_ISOLATED_MAX_VOXELS
        };

        let remaining_deep: Vec<&SlabCandidate> =
            deep.into_iter().filter(|c| mask[c.idx] == 0).collect();
        let to_remove: Vec<usize> = if chunks.len() <= 1 || remaining_deep.len() < 256 {
            remaining_deep
                .iter()
                .filter(|c| is_isolated(c))
                .map(|c| c.idx)
                .collect()
        } else {
            let step = remaining_deep.len().div_ceil(chunks.len());
            std::thread::scope(|scope| {
                let handles: Vec<_> = remaining_deep
                    .chunks(step)
                    .map(|sub| {
                        scope.spawn(move || {
                            sub.iter()
                                .filter(|c| is_isolated(c))
                                .map(|c| c.idx)
                                .collect::<Vec<usize>>()
                        })
                    })
                    .collect();
                let mut out = Vec::new();
                for h in handles {
                    out.extend(h.join().unwrap());
                }
                out
            })
        };

        for idx in to_remove {
            mask[idx] = 1;
            total_added += 1;
        }
    }

    (total_added, pending_4a)
}

/// Sensor height above the median of the lowest fifth of ring points. Robust
/// across a bundle (median over keyframes), not per single keyframe.
fn raw_sensor_height(
    s: [f64; 3],
    world: &[LtMapDufoPointXyzi],
    zs: &mut Vec<f64>,
) -> Option<f64> {
    let r_min_sq = RING_MIN_M * RING_MIN_M;
    let r_max_sq = RING_MAX_M * RING_MAX_M;
    let sx_f32 = s[0] as f32;
    let sy_f32 = s[1] as f32;
    let r_bound = (RING_MAX_M + 1e-3) as f32;
    zs.clear();
    for p in world {
        if !((p.x - sx_f32).abs() < r_bound && (p.y - sy_f32).abs() < r_bound) {
            continue;
        }
        if !finite_pt(p) {
            continue;
        }
        let dx = p.x as f64 - s[0];
        let dy = p.y as f64 - s[1];
        let d2 = dx * dx + dy * dy;
        if d2 > r_min_sq && d2 < r_max_sq {
            zs.push(p.z as f64);
        }
    }
    if zs.len() < 2 * MIN_FLOOR_POINTS {
        return None;
    }
    let k = (zs.len() / 5) / 2;
    zs.select_nth_unstable_by(k, f64::total_cmp);
    let h = s[2] - zs[k];
    h.is_finite().then_some(h)
}

/// Least-squares floor plane around the expected height, refit on inliers.
/// Returns `None` where the keyframe does not stand on a broad planar floor.
fn fit_floor(
    s: [f64; 3],
    expected: f64,
    world: &[LtMapDufoPointXyzi],
    seed: &mut Vec<[f64; 3]>,
    inliers: &mut Vec<[f64; 3]>,
) -> Option<FloorPlane> {
    if !expected.is_finite() {
        return None;
    }
    let r_min_sq = RING_MIN_M * RING_MIN_M;
    let r_max_sq = RING_MAX_M * RING_MAX_M;
    let sx_f32 = s[0] as f32;
    let sy_f32 = s[1] as f32;
    let r_bound = (RING_MAX_M + 1e-3) as f32;
    let z_lo = (expected - SEED_BAND_M - 1e-3) as f32;
    let z_hi = (expected + SEED_BAND_M + 1e-3) as f32;
    seed.clear();
    for p in world {
        if !(p.z > z_lo
            && p.z < z_hi
            && (p.x - sx_f32).abs() < r_bound
            && (p.y - sy_f32).abs() < r_bound)
        {
            continue;
        }
        if !finite_pt(p) {
            continue;
        }
        let (dx, dy, pz) = (p.x as f64 - s[0], p.y as f64 - s[1], p.z as f64);
        let d2 = dx * dx + dy * dy;
        if d2 > r_min_sq && d2 < r_max_sq && (pz - expected).abs() < SEED_BAND_M {
            seed.push([dx, dy, pz]);
        }
    }
    let (a, b, c) = solve_plane(seed)?;
    inliers.clear();
    for &p in seed.iter() {
        if (p[2] - (a * p[0] + b * p[1] + c)).abs() < INLIER_BAND_M {
            inliers.push(p);
        }
    }
    let (a, b, c) = solve_plane(inliers)?;
    let rms = (inliers
        .iter()
        .map(|p| (p[2] - (a * p[0] + b * p[1] + c)).powi(2))
        .sum::<f64>()
        / inliers.len() as f64)
        .sqrt();
    let tilt = a.hypot(b).atan();
    if !rms.is_finite()
        || !tilt.is_finite()
        || rms > MAX_FLOOR_RMS_M
        || (c - expected).abs() > MAX_FLOOR_OFFSET_M
        || tilt > MAX_FLOOR_TILT_RAD
    {
        return None;
    }
    Some(FloorPlane {
        sx: s[0],
        sy: s[1],
        a,
        b,
        c,
        tilt,
    })
}

/// z = a*x + b*y + c through local (sensor-relative) XY.
fn solve_plane(pts: &[[f64; 3]]) -> Option<(f64, f64, f64)> {
    if pts.len() < MIN_FLOOR_POINTS {
        return None;
    }
    let (mut sxx, mut sxy, mut syy, mut sx, mut sy) = (0.0, 0.0, 0.0, 0.0, 0.0);
    let (mut sxz, mut syz, mut sz) = (0.0, 0.0, 0.0);
    for p in pts {
        sxx += p[0] * p[0];
        sxy += p[0] * p[1];
        syy += p[1] * p[1];
        sx += p[0];
        sy += p[1];
        sxz += p[0] * p[2];
        syz += p[1] * p[2];
        sz += p[2];
    }
    let n = pts.len() as f64;
    let m = [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]];
    let r = [sxz, syz, sz];
    let det3 = |m: &[[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det3(&m);
    if !d.is_finite() || d.abs() < 1e-9 {
        return None;
    }
    let mut out = [0.0; 3];
    for (k, o) in out.iter_mut().enumerate() {
        let mut mk = m;
        for row in 0..3 {
            mk[row][k] = r[row];
        }
        let val = det3(&mk) / d;
        if !val.is_finite() {
            return None;
        }
        *o = val;
    }
    Some((out[0], out[1], out[2]))
}

/// Returns `(removed, ref_floor_height)` for a below-floor candidate.
///
/// Re-anchors the floor height at the crossing so gentle floor slope or drift
/// across a large hall does not shift the slab intersection. On level-tilt
/// frames where the flat crossing misses floor evidence (e.g. a 1-3 deg sloped
/// hall), falls back to intersecting the fitted local floor plane.
fn passes_through_slab(
    s: [f64; 3],
    p: [f64; 3],
    pl: &FloorPlane,
    ev: &FloorEvidence,
) -> (bool, f64) {
    let hf = pl.c;
    let mut from_plane = false;
    let mut anchored = crossing(s, p, hf)
        .and_then(|(fx0, fy0)| ev.local_height(fx0, fy0, hf).map(|h0| (fx0, fy0, h0)));
    if anchored.is_none() && pl.tilt <= LEVEL_TILT_RAD {
        if let Some((fxp, fyp, z_exp)) = plane_crossing(s, p, pl) {
            if (z_exp - hf).abs() <= MAX_PLANE_CROSS_SHIFT_M {
                anchored = ev.local_height(fxp, fyp, z_exp).map(|h0| (fxp, fyp, h0));
                from_plane = anchored.is_some();
            }
        }
    }
    let Some((fx0, fy0, mut h)) = anchored else {
        return (false, hf);
    };
    // On gentle slopes where observed floor at the *flat* crossing differs from
    // `hf`, secant-interpolate the ray/floor intersection and re-anchor once so
    // `h` matches the true crossing height rather than floating above/below it.
    // Skip when `anchored` came from `plane_crossing`, where the ray height is
    // already `z_exp` rather than `hf`.
    if !from_plane && (h - hf).abs() > 0.04 {
        let denom = s[2] - 2.0 * hf + h;
        if denom > 1e-6 {
            let ratio = (s[2] - hf) / denom;
            if (0.25..=2.0).contains(&ratio) {
                let fxs = s[0] + ratio * (fx0 - s[0]);
                let fys = s[1] + ratio * (fy0 - s[1]);
                let hs = hf + ratio * (h - hf);
                if let Some(h2) = ev.local_height(fxs, fys, hs) {
                    h = h2;
                }
            }
        }
    }
    if p[2] >= h - MARGIN_M {
        return (false, h);
    }
    let Some((fx, fy)) = crossing(s, p, h) else {
        return (false, h);
    };
    let (dx, dy) = (p[0] - fx, p[1] - fy);
    let dxy = dx.hypot(dy);
    if dxy < 1e-6 {
        return (false, h);
    }
    let slope = (h - p[2]) / dxy;
    let (ux, uy) = (dx / dxy, dy / dxy);

    // 1. Grazing slab-band check.
    let band = (SLAB_M / slope).min(dxy);
    if band >= SAMPLE_START_M + SAMPLE_STEP_M {
        let (mut samples, mut covered) = (0usize, 0usize);
        let mut d = SAMPLE_START_M;
        while d <= band + 1e-9 {
            samples += 1;
            if ev.solid(fx + d * ux, fy + d * uy, h - d * slope, h + HEIGHT_TOL_M) {
                covered += 1;
            }
            d += SAMPLE_STEP_M;
        }
        if samples >= MIN_SAMPLES && covered as f64 >= MIN_COVER * samples as f64 {
            return (true, h);
        }
    }

    // 2. Steep interior-floor check: 5x5 solid patch with surrounded-hole guard
    //    (plus outer-ring forward-corridor allowance for 13..30 deg specular rays).
    let allow_forward =
        band < SAMPLE_START_M + SAMPLE_STEP_M && slope <= MAX_STEEP_FWD_SLOPE;
    (
        ev.surrounded_interior(fx, fy, h, slope, ux, uy, allow_forward),
        h,
    )
}

/// XY where the sensor->point ray crosses horizontal height `z`.
fn crossing(s: [f64; 3], p: [f64; 3], z: f64) -> Option<(f64, f64)> {
    if s[2] <= z || p[2] >= z {
        return None;
    }
    let t = (s[2] - z) / (s[2] - p[2]);
    Some((s[0] + t * (p[0] - s[0]), s[1] + t * (p[1] - s[1])))
}

/// Intersection of the sensor->point ray with the fitted floor plane `pl`.
fn plane_crossing(s: [f64; 3], p: [f64; 3], pl: &FloorPlane) -> Option<(f64, f64, f64)> {
    if s[2] <= pl.c {
        return None;
    }
    let denom = (s[2] - p[2]) + pl.a * (p[0] - s[0]) + pl.b * (p[1] - s[1]);
    if !denom.is_finite() || denom.abs() < 1e-6 {
        return None;
    }
    let t = (s[2] - pl.c) / denom;
    if !(0.0 < t && t < 1.0) {
        return None;
    }
    let fx = s[0] + t * (p[0] - s[0]);
    let fy = s[1] + t * (p[1] - s[1]);
    Some((fx, fy, pl.z_at(fx, fy)))
}

#[cfg(test)]
mod tests {
    use super::*;

    const SENSOR_Z: f64 = 0.55;

    fn pt(p: [f64; 3]) -> LtMapDufoPointXyzi {
        LtMapDufoPointXyzi {
            x: p[0] as f32,
            y: p[1] as f32,
            z: p[2] as f32,
            intensity: 1.0,
        }
    }

    fn pose(x: f64, y: f64) -> LtMapDufoPose {
        LtMapDufoPose {
            tx: x,
            ty: y,
            ..LtMapDufoPose::default()
        }
    }

    /// Dense floor samples (5 cm grid) within `r_max` where `floor` holds.
    fn floor_ring(robot: [f64; 2], floor: &dyn Fn(f64, f64) -> Option<f64>) -> Vec<[f64; 3]> {
        let mut out = Vec::new();
        let n = (RING_MAX_M / 0.05) as i32;
        for ix in -n..=n {
            for iy in -n..=n {
                let (x, y) = (robot[0] + ix as f64 * 0.05, robot[1] + iy as f64 * 0.05);
                let d = (x - robot[0]).hypot(y - robot[1]);
                if d > RING_MIN_M + 0.01 && d < RING_MAX_M - 0.01 {
                    if let Some(z) = floor(x, y) {
                        out.push([x, y, z]);
                    }
                }
            }
        }
        out
    }

    type SynthFrame = ([f64; 2], Vec<[f64; 3]>, Vec<[f64; 3]>);

    fn run_with_sensor(
        sensor_z: f64,
        frames: Vec<SynthFrame>,
    ) -> (UnderFloorStats, Vec<Vec<bool>>) {
        let poses: Vec<LtMapDufoPose> = frames.iter().map(|f| pose(f.0[0], f.0[1])).collect();
        let mut source = Vec::new();
        let mut spans = Vec::with_capacity(frames.len());
        for (_, floor, extra) in &frames {
            let start = source.len();
            source.extend(floor.iter().chain(extra.iter()).map(|p| pt(*p)));
            spans.push((start, source.len()));
        }
        let mut mask = vec![0u8; source.len()];
        let stats = mark_under_floor(&poses, [0.0, 0.0, sensor_z as f32], &spans, &source, &mut mask);
        let mut removed = Vec::new();
        for (i, (_, floor, extra)) in frames.iter().enumerate() {
            let start = spans[i].0 + floor.len();
            removed.push((0..extra.len()).map(|k| mask[start + k] == 1).collect());
        }
        (stats, removed)
    }

    fn run(frames: Vec<SynthFrame>) -> (UnderFloorStats, Vec<Vec<bool>>) {
        run_with_sensor(SENSOR_Z, frames)
    }

    fn robots(x0: f64, x1: f64, y: f64) -> Vec<[f64; 2]> {
        let n = ((x1 - x0) / 0.5).round() as i32;
        (0..=n).map(|k| [x0 + k as f64 * 0.5, y]).collect()
    }

    fn removed_count(removed: Vec<Vec<bool>>) -> (usize, usize) {
        let flat: Vec<bool> = removed.into_iter().flatten().collect();
        (flat.iter().filter(|&&b| b).count(), flat.len())
    }

    #[test]
    fn mirror_ghosts_behind_floor_are_removed() {
        let floor = |x: f64, _: f64| (x < 12.0).then_some(0.0);
        let frames = robots(0.0, 10.0, 0.0)
            .into_iter()
            .map(|r| {
                let s = [r[0], r[1], SENSOR_Z];
                let mut ghosts = Vec::new();
                for az in -6..=6 {
                    for el in 3..=10 {
                        let (a, e) = ((az as f64 * 4.0).to_radians(), -(el as f64).to_radians());
                        let d = [e.cos() * a.cos(), e.cos() * a.sin(), e.sin()];
                        let t_floor = -s[2] / d[2];
                        let fx = s[0] + t_floor * d[0];
                        if fx >= 12.0 {
                            continue;
                        }
                        let len = t_floor + (12.0 - fx) / d[0];
                        let g = [s[0] + len * d[0], s[1] + len * d[1], s[2] + len * d[2]];
                        if g[2] < -(MARGIN_M + 0.05) {
                            ghosts.push(g);
                        }
                    }
                }
                (r, floor_ring(r, &floor), ghosts)
            })
            .collect();
        let (stats, removed) = run(frames);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let (hit, total) = removed_count(removed);
        assert!(total > 200, "only {total} ghosts generated");
        assert!(hit as f64 >= 0.9 * total as f64, "removed {hit}/{total}");
    }

    #[test]
    fn steep_mirror_ghosts_from_elevated_sensor_are_removed() {
        // Elevated sensor (1.55 m, like test6): steep -15..-35 deg rays have slab
        // stretches shorter than SAMPLE_START_M and rely on the 5x5 interior check.
        let sensor_z = 1.55;
        let floor = |x: f64, _: f64| (x < 12.0).then_some(0.0);
        let frames = robots(0.0, 10.0, 0.0)
            .into_iter()
            .map(|r| {
                let s = [r[0], r[1], sensor_z];
                let mut ghosts = Vec::new();
                for az in -4..=4 {
                    for el in [15, 20, 25, 30, 35] {
                        let (a, e) = ((az as f64 * 5.0).to_radians(), -(el as f64).to_radians());
                        let d = [e.cos() * a.cos(), e.cos() * a.sin(), e.sin()];
                        let t_floor = -s[2] / d[2];
                        let fx = s[0] + t_floor * d[0];
                        if fx >= 9.5 || fx <= 1.0 {
                            continue;
                        }
                        let len = t_floor + 2.5;
                        ghosts.push([s[0] + len * d[0], s[1] + len * d[1], s[2] + len * d[2]]);
                    }
                }
                (r, floor_ring(r, &floor), ghosts)
            })
            .collect();
        let (stats, removed) = run_with_sensor(sensor_z, frames);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let (hit, total) = removed_count(removed);
        assert!(total > 100, "only {total} steep ghosts generated");
        assert!(hit as f64 >= 0.9 * total as f64, "removed {hit}/{total}");
    }

    #[test]
    fn steep_rays_skimming_balcony_edge_are_kept() {
        // Upper slab covers y <= 0; open atrium for y > 0 with lower floor at z = -1.8.
        // Steep rays from the upper floor pass 5..25 cm past y = 0 into the atrium.
        let floor = |_: f64, y: f64| (y <= 0.0).then_some(0.0);
        let frames = robots(0.0, 6.0, -0.8)
            .into_iter()
            .map(|r| {
                let s = [r[0], r[1], SENSOR_Z];
                let mut real = Vec::new();
                for ix in -10..=10 {
                    for iy in 1..=25 {
                        // Crossing sits 0.05..1.25 m past the balcony edge y = 0.
                        let fy = iy as f64 * 0.05;
                        let fx = r[0] + ix as f64 * 0.15;
                        let t = s[2] / (s[2] + 1.8);
                        let px = s[0] + (fx - s[0]) / t;
                        let py = s[1] + (fy - s[1]) / t;
                        real.push([px, py, -1.8]);
                    }
                }
                (r, floor_ring(r, &floor), real)
            })
            .collect();
        let (stats, removed) = run(frames);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let (hit, total) = removed_count(removed);
        assert!(total > 1000);
        assert_eq!(hit, 0, "removed {hit}/{total} real lower-floor points past balcony edge");
    }

    #[test]
    fn pit_returns_are_kept() {
        let in_pit = |x: f64, y: f64| x > 4.5 && x < 7.5 && y.abs() < 1.5;
        let floor = move |x: f64, y: f64| (!in_pit(x, y)).then_some(0.0);
        for depth in [0.3f64, 0.6] {
            let frames = robots(0.0, 4.0, 0.0)
                .into_iter()
                .chain(robots(4.0, 8.0, -2.0))
                .map(|r| {
                    let s = [r[0], r[1], SENSOR_Z];
                    let mut real = Vec::new();
                    for ix in 1..60 {
                        for iy in -29..=29 {
                            let p = [4.5 + ix as f64 * 0.05, iy as f64 * 0.05, -depth];
                            let t = s[2] / (s[2] - p[2]);
                            if in_pit(s[0] + t * (p[0] - s[0]), s[1] + t * (p[1] - s[1])) {
                                real.push(p);
                            }
                        }
                    }
                    (r, floor_ring(r, &floor), real)
                })
                .collect();
            let (stats, removed) = run(frames);
            assert!(stats.evaluated, "{}", stats.skip_reason);
            let (hit, total) = removed_count(removed);
            assert!(total > 500, "{depth} m pit: only {total} points");
            assert_eq!(hit, 0, "{depth} m pit: removed {hit}/{total} real points");
        }
    }

    #[test]
    fn ramp_down_returns_are_kept() {
        for deg in [5.0f64, 15.0] {
            let ramp_z = move |x: f64| -((x - 9.0).max(0.0) * deg.to_radians().tan()).min(1.5);
            let floor = move |x: f64, _: f64| Some(ramp_z(x));
            let frames = robots(4.5, 8.5, 0.0)
                .into_iter()
                .map(|r| {
                    let s = [r[0], r[1], SENSOR_Z];
                    let mut real = Vec::new();
                    for ix in 0..=300 {
                        for iy in -10..=10 {
                            let (x, y) = (9.0 + ix as f64 * 0.05, iy as f64 * 0.1);
                            let p = [x, y, ramp_z(x)];
                            let z_edge = s[2] + (9.0 - s[0]) / (x - s[0]) * (p[2] - s[2]);
                            if p[2] < -MARGIN_M && z_edge > 0.0 {
                                real.push(p);
                            }
                        }
                    }
                    (r, floor_ring(r, &floor), real)
                })
                .collect();
            let (stats, removed) = run(frames);
            assert!(stats.evaluated, "{}", stats.skip_reason);
            let (hit, total) = removed_count(removed);
            assert!(total > 500, "{deg} deg: only {total} points");
            assert_eq!(hit, 0, "{deg} deg ramp: removed {hit}/{total} real points");
        }
    }

    #[test]
    fn view_under_thin_overhang_is_kept() {
        let in_open = |x: f64, y: f64| x > 4.5 && x < 7.5 && y.abs() < 1.5;
        let floor = move |x: f64, y: f64| (!in_open(x, y)).then_some(0.0);
        let frames = robots(0.0, 4.0, 0.0)
            .into_iter()
            .map(|r| {
                let s = [r[0], r[1], SENSOR_Z];
                let mut real = Vec::new();
                for ix in 0..=200 {
                    for iy in -40..=40 {
                        let p = [4.0 + ix as f64 * 0.05, iy as f64 * 0.05, -0.5];
                        let at = |z: f64| {
                            let t = (s[2] - z) / (s[2] - p[2]);
                            (s[0] + t * (p[0] - s[0]), s[1] + t * (p[1] - s[1]))
                        };
                        let (a, b) = (at(0.0), at(-0.10));
                        if in_open(a.0, a.1) && in_open(b.0, b.1) {
                            real.push(p);
                        }
                    }
                }
                (r, floor_ring(r, &floor), real)
            })
            .collect();
        let (stats, removed) = run(frames);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let (hit, total) = removed_count(removed);
        assert!(total > 500);
        assert_eq!(hit, 0, "removed {hit}/{total} real points under the overhang");
    }

    #[test]
    fn mismatched_spans_are_left_untouched() {
        let poses = vec![pose(0.0, 0.0); 6];
        let source = vec![pt([9.0, 9.0, 9.0]); 12];
        let spans = vec![(0, 1); 6];
        let mut mask = vec![0u8; source.len()];
        let stats = mark_under_floor(&poses, [0.0, 0.0, 0.55], &spans, &source, &mut mask);
        assert!(!stats.evaluated);
        assert_eq!(stats.skip_reason, "map_patch_mismatch");
        assert!(mask.iter().all(|&m| m == 0));
    }

    // Yaw-rotated poses with non-zero calibrated sensor offset remove mirror ghosts
    // identically while keeping real pit returns.
    #[test]
    fn rotated_poses_match_identity() {
        let sensor_origin = [0.24_f32, -0.05, SENSOR_Z as f32];
        let in_pit = |x: f64, y: f64| x > 5.0 && x < 7.0 && y.abs() < 1.2;
        let floor = move |x: f64, y: f64| (!in_pit(x, y) && x < 12.0).then_some(0.0);
        let mut poses = Vec::new();
        let mut source = Vec::new();
        let mut spans = Vec::new();
        let mut ghost_idx = Vec::new();
        let mut pit_idx = Vec::new();
        for (k, r) in robots(0.0, 4.5, 0.0).into_iter().enumerate() {
            let yaw = (k as f64 * 0.45).sin() * 1.4;
            let p = LtMapDufoPose {
                tx: r[0],
                ty: r[1],
                tz: 0.0,
                qw: (yaw * 0.5).cos(),
                qx: 0.0,
                qy: 0.0,
                qz: (yaw * 0.5).sin(),
            };
            let s32 = PoseTransform::from_pose(&p).apply_xyz(
                sensor_origin[0],
                sensor_origin[1],
                sensor_origin[2],
            );
            let s = [s32[0] as f64, s32[1] as f64, s32[2] as f64];
            let start = source.len();
            for fp in floor_ring([s[0], s[1]], &floor) {
                source.push(pt(fp));
            }
            // Mirror ghosts reflected across solid floor at y = 2.0 (outside pit).
            for el in [5, 7, 9] {
                let e = -(el as f64).to_radians();
                let (dx, dy, dz) = (e.cos() * 0.85, e.cos() * 0.52, e.sin());
                let t_f = -s[2] / dz;
                let fx = s[0] + t_f * dx;
                let fy = s[1] + t_f * dy;
                if fx < 4.0 && fy > 1.5 {
                    let len = t_f + 3.5;
                    let g = [s[0] + len * dx, s[1] + len * dy, s[2] + len * dz];
                    if g[2] < -(MARGIN_M + 0.1) {
                        ghost_idx.push(source.len());
                        source.push(pt(g));
                    }
                }
            }
            // Real pit points at z = -0.5.
            for ix in 1..39 {
                for iy in -22..=22 {
                    let q = [5.0 + ix as f64 * 0.05, iy as f64 * 0.05, -0.5];
                    let t = s[2] / (s[2] - q[2]);
                    if in_pit(s[0] + t * (q[0] - s[0]), s[1] + t * (q[1] - s[1])) {
                        pit_idx.push(source.len());
                        source.push(pt(q));
                    }
                }
            }
            spans.push((start, source.len()));
            poses.push(p);
        }
        let mut mask = vec![0u8; source.len()];
        let stats = mark_under_floor(&poses, sensor_origin, &spans, &source, &mut mask);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let g_hit = ghost_idx.iter().filter(|&&i| mask[i] == 1).count();
        let p_hit = pit_idx.iter().filter(|&&i| mask[i] == 1).count();
        assert!(!ghost_idx.is_empty());
        assert_eq!(g_hit, ghost_idx.len(), "removed {g_hit}/{}", ghost_idx.len());
        assert!(!pit_idx.is_empty());
        assert_eq!(p_hit, 0, "removed {p_hit}/{} real pit points", pit_idx.len());
    }

    // NaN/Inf/huge coordinates and invalid poses or sensor_origin never panic,
    // never produce non-finite stats, and leave non-finite points unmarked.
    #[test]
    fn non_finite_points_and_poses_safe() {
        let floor = |_: f64, _: f64| Some(0.0);
        let mut poses = Vec::new();
        let mut source = Vec::new();
        let mut spans = Vec::new();
        let mut bad_idx = Vec::new();
        let mut ghost_idx = Vec::new();
        for (i, r) in robots(0.0, 5.0, 0.0).into_iter().enumerate() {
            let start = source.len();
            for fp in floor_ring(r, &floor) {
                source.push(pt(fp));
            }
            // Inject NaN, +Inf, -Inf, and huge coordinates that would overflow i32 cells.
            for bad in [
                LtMapDufoPointXyzi { x: r[0] as f32 + 1.0, y: 0.0, z: f32::NAN, intensity: 1.0 },
                LtMapDufoPointXyzi { x: r[0] as f32 + 1.0, y: 0.0, z: f32::NEG_INFINITY, intensity: 1.0 },
                LtMapDufoPointXyzi { x: f32::INFINITY, y: 0.0, z: -1.0, intensity: 1.0 },
                LtMapDufoPointXyzi { x: 1e12, y: -1e12, z: -5.0, intensity: 1.0 },
            ] {
                bad_idx.push(source.len());
                source.push(bad);
            }
            if (2..=6).contains(&i) {
                let s = [r[0], r[1], SENSOR_Z];
                let e = -8.0_f64.to_radians();
                let len = -s[2] / e.sin() + 3.0;
                let g = [s[0] + len * e.cos(), s[1], s[2] + len * e.sin()];
                ghost_idx.push(source.len());
                source.push(pt(g));
            }
            spans.push((start, source.len()));
            // Make frame 0 carry a non-finite pose and frame 1 a zero-norm quaternion.
            let p = if i == 0 {
                LtMapDufoPose { tx: f64::NAN, ..pose(r[0], r[1]) }
            } else if i == 1 {
                LtMapDufoPose { qw: 0.0, ..pose(r[0], r[1]) }
            } else {
                pose(r[0], r[1])
            };
            poses.push(p);
        }

        // Invalid sensor origin must fail cleanly without panicking.
        let mut bad_origin_mask = vec![0u8; source.len()];
        let s_bad = mark_under_floor(
            &poses,
            [f32::NAN, 0.0, 0.55],
            &spans,
            &source,
            &mut bad_origin_mask,
        );
        assert!(!s_bad.evaluated);
        assert_eq!(s_bad.skip_reason, "invalid_sensor_origin");
        assert!(s_bad.sensor_height_m.is_finite());

        let mut mask = vec![0u8; source.len()];
        let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        assert!(stats.sensor_height_m.is_finite());
        for &i in &bad_idx {
            assert_eq!(mask[i], 0, "non-finite/overflow point at {i} was marked");
        }
        let g_hit = ghost_idx.iter().filter(|&&i| mask[i] == 1).count();
        assert_eq!(g_hit, ghost_idx.len(), "removed {g_hit}/{}", ghost_idx.len());
    }

    // Gently sloped hall (+/-2 deg): real floor points stay untouched while
    // specular ghosts behind the sloped floor are removed via plane fallback.
    #[test]
    fn sloped_hall_ghosts_removed() {
        for slope_deg in [2.0_f64, -2.0_f64] {
            let k = slope_deg.to_radians().tan();
            let floor = move |x: f64, _: f64| (x < 16.0).then_some(x * k);
            let mut poses = Vec::new();
            let mut source = Vec::new();
            let mut spans = Vec::new();
            let mut floor_indices = Vec::new();
            let mut ghost_indices = Vec::new();
            let mut plane_fallback_ghosts = Vec::new();
            for r in robots(0.0, 10.0, 0.0) {
                let rz = r[0] * k;
                let s = [r[0], r[1], rz + SENSOR_Z];
                let start = source.len();
                // Floor samples on 0.10 m grid (realistic ring density) + corridor ceiling
                // at +2.5 m so raw_sensor_height's lowest fifth targets the floor near robot.
                let n = (RING_MAX_M / 0.10) as i32;
                for ix in -n..=n {
                    for iy in -n..=n {
                        let (x, y) = (
                            r[0] + (ix as f64 + 0.5) * 0.10,
                            r[1] + (iy as f64 + 0.5) * 0.10,
                        );
                        let d = (x - r[0]).hypot(y - r[1]);
                        if d > RING_MIN_M + 0.01 && d < RING_MAX_M - 0.01 {
                            if let Some(z) = floor(x, y) {
                                floor_indices.push(source.len());
                                source.push(pt([x, y, z]));
                                // Ceiling + mid-wall clutter above floor (~67% non-floor points).
                                source.push(pt([x, y, z + 2.5]));
                                source.push(pt([x, y, z + 1.5]));
                            }
                        }
                    }
                }
                // Extra real distant floor samples along the slope (out to x = 14 m).
                for ix in 0..=80 {
                    let x = r[0] + 4.0 + ix as f64 * 0.05;
                    if x < 14.0 {
                        floor_indices.push(source.len());
                        source.push(pt([x, 0.0, x * k]));
                    }
                }
                // Mirror ghosts 0.35..0.90 m below the sloped floor ahead of the robot.
                for az in -3..=3 {
                    for el in [5, 7, 9] {
                        let (a, e) = ((az as f64 * 4.0).to_radians(), -(el as f64).to_radians());
                        let d = [e.cos() * a.cos(), e.cos() * a.sin(), e.sin()];
                        let denom = -d[2] + k * d[0];
                        if denom <= 1e-4 {
                            continue;
                        }
                        let t_f = (s[2] - r[0] * k) / denom;
                        let fx = s[0] + t_f * d[0];
                        if fx <= r[0] + 1.0 || fx >= 11.5 {
                            continue;
                        }
                        let len = t_f + 4.5;
                        let g = [s[0] + len * d[0], s[1] + len * d[1], s[2] + len * d[2]];
                        if g[2] < g[0] * k - (MARGIN_M + 0.1) {
                            ghost_indices.push(source.len());
                            source.push(pt(g));
                        }
                    }
                }
                // Upward-slope ghosts with `p.z > pl.c` force `plane_crossing` fallback
                // (flat `crossing(s, p, pl.c)` returns `None`) and verify secant is skipped.
                if slope_deg > 0.0 && r[0] <= 3.0 {
                    let e = -2.0_f64.to_radians();
                    let d = [e.cos(), 0.0, e.sin()];
                    let t_f = (s[2] - rz) / (-d[2] + k * d[0]);
                    let len = t_f + 6.0;
                    let g = [s[0] + len * d[0], s[1], s[2] + len * d[2]];
                    assert!(g[2] > rz, "expected ghost above local pl.c={rz}, got {}", g[2]);
                    plane_fallback_ghosts.push(source.len());
                    source.push(pt(g));
                }
                spans.push((start, source.len()));
                poses.push(LtMapDufoPose { tz: rz, ..pose(r[0], r[1]) });
            }
            let mut mask = vec![0u8; source.len()];
            let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
            assert!(stats.evaluated, "{slope_deg} deg: {}", stats.skip_reason);
            assert_eq!(stats.floor_frames, poses.len(), "{slope_deg} deg: sh={}", stats.sensor_height_m);
            let fp = floor_indices.iter().filter(|&&i| mask[i] == 1).count();
            let hit = ghost_indices.iter().filter(|&&i| mask[i] == 1).count();
            assert_eq!(fp, 0, "{slope_deg} deg: removed {fp} real sloped floor points");
            assert!(ghost_indices.len() > 100);
            assert!(
                hit as f64 >= 0.9 * ghost_indices.len() as f64,
                "{slope_deg} deg: removed {hit}/{}",
                ghost_indices.len()
            );
            if slope_deg > 0.0 {
                let pf_hit = plane_fallback_ghosts.iter().filter(|&&i| mask[i] == 1).count();
                assert!(!plane_fallback_ghosts.is_empty());
                assert_eq!(
                    pf_hit,
                    plane_fallback_ghosts.len(),
                    "plane_crossing ghosts removed {pf_hit}/{}",
                    plane_fallback_ghosts.len()
                );
            }
        }
    }

    // Equally-spaced 3-story building (z = 0, 1.8, 3.6 m) where floor 1 is the
    // exact mirror reflection of floor 3 across floor 2: real lower-floor points
    // seen through the stairwell opening must never be removed.
    #[test]
    fn three_story_building_kept() {
        let in_opening = |x: f64, y: f64| x > 4.0 && x < 7.0 && y > 0.5 && y < 3.5;
        let mut poses = Vec::new();
        let mut source = Vec::new();
        let mut spans = Vec::new();
        let mut real_lower_idx = Vec::new();

        for &fz in &[0.0_f64, 1.8, 3.6] {
            let floor_fn = move |x: f64, y: f64| {
                if fz > 0.0 && in_opening(x, y) {
                    None
                } else {
                    Some(fz)
                }
            };
            for r in robots(0.5, 3.5, 2.0) {
                let s = [r[0], r[1], fz + SENSOR_Z];
                let start = source.len();
                for fp in floor_ring(r, &floor_fn) {
                    source.push(pt(fp));
                }
                // From floors 2 & 3, cast real rays through the opening onto lower floors.
                if fz > 0.0 {
                    for &lz in &[0.0_f64, 1.8] {
                        if lz >= fz {
                            continue;
                        }
                        for ix in 2..58 {
                            for iy in 2..58 {
                                let p = [4.0 + ix as f64 * 0.05, 0.5 + iy as f64 * 0.05, lz];
                                let t = (s[2] - fz) / (s[2] - p[2]);
                                let fx = s[0] + t * (p[0] - s[0]);
                                let fy = s[1] + t * (p[1] - s[1]);
                                let t_bot = (s[2] - (fz - 0.10)) / (s[2] - p[2]);
                                let bx = s[0] + t_bot * (p[0] - s[0]);
                                let by = s[1] + t_bot * (p[1] - s[1]);
                                if in_opening(fx, fy) && in_opening(bx, by) {
                                    real_lower_idx.push(source.len());
                                    source.push(pt(p));
                                }
                            }
                        }
                    }
                }
                spans.push((start, source.len()));
                poses.push(LtMapDufoPose { tz: fz, ..pose(r[0], r[1]) });
            }
        }
        let mut mask = vec![0u8; source.len()];
        let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let fp = real_lower_idx.iter().filter(|&&i| mask[i] == 1).count();
        assert!(real_lower_idx.len() > 1000);
        assert_eq!(fp, 0, "removed {fp}/{} real multi-story points", real_lower_idx.len());
    }

    // Steep ghost crossing a solid 5x5 floor patch with an isolated surrounded
    // 1-voxel scanline hole is removed; crossing a balcony edge is kept.
    #[test]
    fn surrounded_hole_removes_steep() {
        let sensor_z = 1.55;
        // Single 0.1 m missing voxel strictly surrounded by solid floor at (5.05, 0.05).
        let floor = |x: f64, y: f64| {
            let in_hole = (x - 5.05).abs() < 0.05 && (y - 0.05).abs() < 0.05;
            (!in_hole && x < 12.0).then_some(0.0)
        };
        let frames = robots(1.0, 8.0, 0.0)
            .into_iter()
            .map(|r| {
                let s = [r[0], r[1], sensor_z];
                let mut ghosts = Vec::new();
                // Steep ray crossing right through the surrounded 10 cm scanline hole.
                if r[0] < 3.5 {
                    let (fx, fy) = (5.05, 0.05);
                    let dx = fx - s[0];
                    let dy = fy - s[1];
                    let t_ext = 1.5;
                    ghosts.push([s[0] + t_ext * dx, s[1] + t_ext * dy, s[2] - t_ext * sensor_z]);
                }
                (r, floor_ring(r, &floor), ghosts)
            })
            .collect();
        let (stats, removed) = run_with_sensor(sensor_z, frames);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let (hit, total) = removed_count(removed);
        assert!(total >= 5);
        assert_eq!(hit, total, "removed {hit}/{total} steep ghosts through surrounded hole");
    }

    // Lone deep outlier (>1 m below floor, 0 neighbors within 0.35 m) next to a Pass-3
    // reflection ghost cluster is removed even when its own ray crossed a glossy void,
    // while a sparse real lower surface and an outdoor lone point far from ghosts stay intact.
    #[test]
    fn isolated_deep_spike_removed() {
        // Solid indoor floor for x < 4.5 and y > 0.7 (up to x < 7.0); open air beyond x >= 4.5, y <= 0.7.
        let floor = |x: f64, y: f64| (x < 4.5 || (x < 7.0 && y > 0.7)).then_some(0.0);
        let mut frames = Vec::new();
        for (k, r) in robots(0.0, 4.0, 0.0).into_iter().enumerate() {
            let mut extra = Vec::new();
            if k == 8 {
                // Robot at (4.0, 0.0): ray to (14.0, 0.0, -2.5) crosses z = 0 at (5.8, 0.0)
                // inside the glossy strip (isolating Pass 4B from Pass 3), within 2.0 m of
                // the Pass-3 ghost cluster below -> removed.
                extra.push([14.0, 0.0, -2.5]);
                // Sparse real lower surface (3 voxels spaced 0.15 m apart at z = -2.5) -> kept.
                extra.push([14.0, 3.0, -2.5]);
                extra.push([14.15, 3.0, -2.5]);
                extra.push([14.0, 3.15, -2.5]);
                // Lone outdoor downhill point within 15 m but > 2.0 m from any Pass-3 ghost -> kept.
                extra.push([14.0, -4.5, -2.5]);
            }
            frames.push((r, floor_ring(r, &floor), extra));
        }
        // Adjacent Pass-3 reflection cluster behind solid floor (y > 0.7) within 1.65 m of spike.
        let r_ghost = [4.0, 2.0];
        let ghost_cluster = vec![
            [13.2, 1.4, -2.2],
            [13.4, 1.4, -2.2],
            [13.2, 1.4, -2.4],
            [13.4, 1.4, -2.4],
        ];
        frames.push((r_ghost, floor_ring(r_ghost, &floor), ghost_cluster));
        let (stats, removed) = run(frames);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        assert!(removed[9].iter().all(|&b| b), "seed Pass-3 cluster must be removed: {:?}", removed[9]);
        let flags = &removed[8];
        assert_eq!(flags, &vec![true, false, false, false, false]);
    }

    // Multi-thread execution produces bit-exact identical mask and stats for 1/2/4/8 threads.
    #[test]
    fn multithread_matches_single() {
        let floor = |x: f64, y: f64| (!(x > 6.0 && x < 8.0 && y.abs() < 1.0) && x < 12.0).then_some(0.0);
        let mut poses = Vec::new();
        let mut source = Vec::new();
        let mut spans = Vec::new();
        for (k, r) in robots(0.0, 8.0, 0.0).into_iter().enumerate() {
            let s = [r[0], r[1], SENSOR_Z];
            let start = source.len();
            for fp in floor_ring(r, &floor) {
                source.push(pt(fp));
            }
            for el in [4, 7, 18] {
                let e = -(el as f64).to_radians();
                let len = -s[2] / e.sin() + 3.0;
                source.push(pt([s[0] + len * e.cos(), s[1] + 1.5, s[2] + len * e.sin()]));
            }
            if k == 3 {
                source.push(pt([15.0, 4.0, -3.0]));
            }
            spans.push((start, source.len()));
            poses.push(pose(r[0], r[1]));
        }

        let mut base_mask = vec![0u8; source.len()];
        // Pre-mark some indices (simulating prior DUFOMap removals).
        for i in (0..base_mask.len()).step_by(97) {
            base_mask[i] = 1;
        }
        let mut mask_1 = base_mask.clone();
        let stats_1 = mark_under_floor_threads(
            &poses,
            [0.0, 0.0, SENSOR_Z as f32],
            &spans,
            &source,
            &mut mask_1,
            1,
        );
        assert!(stats_1.evaluated && stats_1.removed > 0);
        for threads in [2usize, 4, 8] {
            let mut mask_t = base_mask.clone();
            let stats_t = mark_under_floor_threads(
                &poses,
                [0.0, 0.0, SENSOR_Z as f32],
                &spans,
                &source,
                &mut mask_t,
                threads,
            );
            assert_eq!(stats_t, stats_1, "stats mismatch for threads={threads}");
            assert_eq!(mask_t, mask_1, "mask mismatch for threads={threads}");
        }
    }

    // Moderate-steep (~19 deg) specular rays crossing 20 cm beside a glossy void
    // (1 non-surrounded edge hole in 5x5, solid 3x3 center & forward corridor) are removed.
    #[test]
    fn steep_forward_beside_void_removes() {
        let sensor_z = 1.55;
        // Solid floor for y <= 0.20; glossy void for y > 0.20 (10-20 cm north of crossings).
        let floor = |x: f64, y: f64| (x < 12.0 && y <= 0.20).then_some(0.0);
        let frames = robots(0.0, 6.0, 0.0)
            .into_iter()
            .map(|r| {
                let s = [r[0], r[1], sensor_z];
                let mut ghosts = Vec::new();
                // ~19 deg ray heading +X along y = 0.05 (so y = 0.25 at dy = +2 is empty).
                if r[0] <= 3.0 {
                    let e = -19.0_f64.to_radians();
                    let t_f = -s[2] / e.sin();
                    let len = t_f + 1.5;
                    ghosts.push([s[0] + len * e.cos(), 0.05, s[2] + len * e.sin()]);
                }
                (r, floor_ring(r, &floor), ghosts)
            })
            .collect();
        let (stats, removed) = run_with_sensor(sensor_z, frames);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let (hit, total) = removed_count(removed);
        assert!(total >= 5);
        assert_eq!(hit, total, "removed {hit}/{total} moderate-steep ghosts beside void");
    }

    // Hanging mirror-wall cluster where some views cross solid floor (Pass 3) and
    // other views cross a glossy no-return floor patch (Pass 4A) is completed cleanly.
    #[test]
    fn ghost_cluster_propagates_across_void() {
        // Glossy void in x in [4.0, 7.0], y in [-1.5, 1.5]; solid floor around it.
        let in_void = |x: f64, y: f64| x > 4.0 && x < 7.0 && y.abs() < 1.5;
        let floor = move |x: f64, y: f64| (!in_void(x, y) && x < 12.0).then_some(0.0);
        let mut poses = Vec::new();
        let mut source = Vec::new();
        let mut spans = Vec::new();
        let mut void_ghost_idx = Vec::new();
        let mut solid_ghost_idx = Vec::new();

        // Views from y = 0 (rays cross the glossy void) and y = 2.6 (rays cross solid floor)
        // both observe the same hanging mirror-wall column at x = 9.0, y = 0.0, z in [-1.0, -0.4].
        let path: Vec<[f64; 2]> = robots(0.0, 3.0, 0.0)
            .into_iter()
            .chain(robots(0.0, 3.0, 2.6))
            .collect();
        for r in path {
            let s = [r[0], r[1], SENSOR_Z];
            let start = source.len();
            for fp in floor_ring(r, &floor) {
                source.push(pt(fp));
            }
            for iz in 0..7 {
                for iy in -2..=2 {
                    let g = [9.0, iy as f64 * 0.08, -0.45 - iz as f64 * 0.09];
                    let t = s[2] / (s[2] - g[2]);
                    let fx = s[0] + t * (g[0] - s[0]);
                    let fy = s[1] + t * (g[1] - s[1]);
                    if in_void(fx, fy) {
                        void_ghost_idx.push(source.len());
                    } else if fy > 1.7 {
                        solid_ghost_idx.push(source.len());
                    }
                    source.push(pt(g));
                }
            }
            spans.push((start, source.len()));
            poses.push(pose(r[0], r[1]));
        }
        let mut mask = vec![0u8; source.len()];
        let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        assert!(!solid_ghost_idx.is_empty() && !void_ghost_idx.is_empty());
        let void_hit = void_ghost_idx.iter().filter(|&&i| mask[i] == 1).count();
        assert_eq!(
            void_hit,
            void_ghost_idx.len(),
            "Pass 4A completed {void_hit}/{} void-crossing mirror ghosts",
            void_ghost_idx.len()
        );
    }

    // Real open pit sitting near a Pass-3-proven mirror ghost cluster must stay 100% intact.
    #[test]
    fn real_pit_near_ghost_cluster_kept() {
        let in_pit = |x: f64, y: f64| x > 4.5 && x < 7.0 && y > -1.2 && y < 1.2;
        let floor = move |x: f64, y: f64| (!in_pit(x, y) && x < 12.0).then_some(0.0);
        let mut poses = Vec::new();
        let mut source = Vec::new();
        let mut spans = Vec::new();
        let mut pit_idx = Vec::new();
        let mut ghost_idx = Vec::new();

        for r in robots(0.0, 4.0, 0.0) {
            let s = [r[0], r[1], SENSOR_Z];
            let start = source.len();
            for fp in floor_ring(r, &floor) {
                source.push(pt(fp));
            }
            // Real pit returns at z = -0.6 m through the opening.
            for ix in 2..46 {
                for iy in -20..=20 {
                    let q = [4.5 + ix as f64 * 0.05, iy as f64 * 0.05, -0.6];
                    let t = s[2] / (s[2] - q[2]);
                    if in_pit(s[0] + t * (q[0] - s[0]), s[1] + t * (q[1] - s[1])) {
                        pit_idx.push(source.len());
                        source.push(pt(q));
                    }
                }
            }
            // Mirror ghost sheet behind solid floor at y = 2.5 m (1.3 m away from pit).
            for iz in 0..6 {
                let g = [6.0, 2.5, -0.40 - iz as f64 * 0.10];
                ghost_idx.push(source.len());
                source.push(pt(g));
            }
            spans.push((start, source.len()));
            poses.push(pose(r[0], r[1]));
        }
        let mut mask = vec![0u8; source.len()];
        let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let pit_fp = pit_idx.iter().filter(|&&i| mask[i] == 1).count();
        let g_hit = ghost_idx.iter().filter(|&&i| mask[i] == 1).count();
        assert!(!pit_idx.is_empty());
        assert_eq!(pit_fp, 0, "removed {pit_fp}/{} real pit points", pit_idx.len());
        assert!(g_hit as f64 >= 0.8 * ghost_idx.len() as f64, "removed {g_hit}/{}", ghost_idx.len());
    }

    // Sparse downhill outdoor embankment/ditch points (both near <=15 m without nearby
    // Pass-3 reflection ghosts and distant >15 m) are preserved by Pass 4B, while a near
    // lone deep mirror dot within 2.0 m of a Pass-3 reflection cluster is still removed.
    #[test]
    fn distant_embankment_kept() {
        let floor = |x: f64, y: f64| (x < 4.5 || (x < 7.0 && y > 0.7)).then_some(0.0);
        let mut frames = Vec::new();
        for (k, r) in robots(0.0, 4.0, 0.0).into_iter().enumerate() {
            let mut extra = Vec::new();
            if k == 8 {
                // Near (<= 15 m) lone mirror dot within 2.0 m of Pass-3 cluster -> removed.
                extra.push([14.0, 0.0, -2.5]);
                // Near (<= 15 m) lone outdoor ditch point with no nearby Pass-3 ghost -> kept.
                extra.push([12.0, -4.0, -2.0]);
                // Distant (> 15 m) downhill outdoor embankment -> kept.
                extra.push([26.0, 0.0, -4.0]);
            }
            frames.push((r, floor_ring(r, &floor), extra));
        }
        let r_ghost = [4.0, 2.0];
        let ghost_cluster = vec![
            [13.2, 1.4, -2.2],
            [13.4, 1.4, -2.2],
            [13.2, 1.4, -2.4],
            [13.4, 1.4, -2.4],
        ];
        frames.push((r_ghost, floor_ring(r_ghost, &floor), ghost_cluster));
        let (stats, removed) = run(frames);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        assert!(removed[9].iter().all(|&b| b));
        assert_eq!(removed[8], vec![true, false, false]);
    }

    // Pure outdoor road edge with zero Pass-3 floor reflections must preserve 100% of
    // sparse downhill embankment/ditch points even within 15 m of the sensor.
    #[test]
    fn outdoor_embankment_kept() {
        let floor = |x: f64, _: f64| (x < 4.5).then_some(0.0);
        let mut frames = Vec::new();
        for (k, r) in robots(0.0, 4.0, 0.0).into_iter().enumerate() {
            let mut extra = Vec::new();
            if k == 8 {
                // Sparse downhill ditch/embankment points at 4..12 m range (> 0.35 m apart).
                extra.push([8.0, 0.0, -1.3]);
                extra.push([10.0, -1.5, -1.8]);
                extra.push([12.5, 1.2, -2.4]);
                extra.push([14.0, 0.0, -3.1]);
            }
            frames.push((r, floor_ring(r, &floor), extra));
        }
        let (stats, removed) = run(frames);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        assert_eq!(stats.removed, 0);
        assert_eq!(removed[8], vec![false, false, false, false]);
    }

    // Large multi-floor / outdoor slope survivor clouds do not explode Pass-4A `nbr_ceil`
    // and stay 100% preserved while small Pass-3 ghost clusters are still completed.
    #[test]
    fn many_survivors_fast_4a() {
        // Terrace floor ends at x = 4.5; outdoor downhill slope starts at x = 20 in open air.
        let floor = |x: f64, y: f64| (x < 4.5 && y.abs() < 6.0).then_some(0.0);
        let mut poses = Vec::new();
        let mut source = Vec::new();
        let mut spans = Vec::new();
        let mut slope_idx = Vec::new();
        let mut ghost_idx = Vec::new();

        for (k, r) in robots(0.0, 3.5, 0.0).into_iter().enumerate() {
            let start = source.len();
            for fp in floor_ring(r, &floor) {
                source.push(pt(fp));
            }
            // Small Pass-3 mirror ghost cluster behind solid terrace floor (crossings at x < 3.5).
            for iz in 0..8 {
                let g = [2.5, 1.8, -0.45 - iz as f64 * 0.09];
                ghost_idx.push(source.len());
                source.push(pt(g));
            }
            // 40,000 wide-spread outdoor downhill points (120 m x 120 m slope past terrace edge).
            if k == 4 {
                for ix in 0..200 {
                    for iy in 0..200 {
                        let px = 20.0 + ix as f64 * 0.6;
                        let py = -60.0 + iy as f64 * 0.6;
                        let pz = -1.5 - (ix as f64) * 0.02;
                        slope_idx.push(source.len());
                        source.push(pt([px, py, pz]));
                    }
                }
            }
            spans.push((start, source.len()));
            poses.push(pose(r[0], r[1]));
        }
        let mut mask = vec![0u8; source.len()];
        let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let slope_removed = slope_idx.iter().filter(|&&i| mask[i] == 1).count();
        let ghost_removed = ghost_idx.iter().filter(|&&i| mask[i] == 1).count();
        assert_eq!(slope_removed, 0, "slope points falsely removed: {slope_removed}");
        assert!(ghost_removed >= ghost_idx.len() / 2);
    }

    // 180-deg switchback stairwell beneath an upper floor opening plus NaN/Inf points:
    // upper/lower stair treads, mid-landing, and lower floor stay 100% intact while
    // specular mirror ghosts behind the solid upper floor slab are removed.
    #[test]
    fn stress_switchback_stairwell_and_nan_chaos() {
        let in_well = |x: f64, y: f64| x >= 4.2 && x <= 8.6 && y.abs() <= 1.6;
        let upper_floor = move |x: f64, y: f64| (!in_well(x, y) && x >= -1.0 && x <= 10.0 && y.abs() <= 5.0).then_some(4.0);
        let lower_floor = |x: f64, y: f64| (x >= -1.0 && x <= 10.0 && y.abs() <= 5.0).then_some(0.0);

        let mut poses = Vec::new();
        let mut source = Vec::new();
        let mut spans = Vec::new();
        let mut stair_idx = Vec::new();
        let mut lower_idx = Vec::new();
        let mut ghost_idx = Vec::new();

        // Precompute switchback stair treads (upper flight z: 4->2, mid-landing z=2, lower flight z: 2->0).
        let mut stair_pts = Vec::new();
        for step in 0..10 {
            let sx = 4.4 + step as f64 * 0.28;
            let sz = 3.8 - step as f64 * 0.20;
            for iy in 0..8 {
                stair_pts.push([sx, 0.25 + iy as f64 * 0.14, sz]);
            }
        }
        for ix in 0..8 {
            for iy in -10..=10 {
                stair_pts.push([7.2 + ix as f64 * 0.15, iy as f64 * 0.13, 2.0]);
            }
        }
        for step in 0..10 {
            let sx = 7.0 - step as f64 * 0.28;
            let sz = 1.8 - step as f64 * 0.18;
            for iy in 0..8 {
                stair_pts.push([sx, -0.25 - iy as f64 * 0.14, sz]);
            }
        }

        // Upper floor robot frames observing upper slab, stair treads through the well,
        // specular ghosts behind the solid upper slab, and injected NaN/Inf points.
        for (k, r) in robots(0.5, 4.0, -2.2).into_iter().chain(robots(0.5, 3.8, 0.8)).enumerate() {
            let start = source.len();
            let s = [r[0], r[1], 4.0 + SENSOR_Z];
            for fp in floor_ring(r, &upper_floor) {
                source.push(pt(fp));
            }
            for &sp in &stair_pts {
                // Only add stair points whose ray from sensor passes through the open stairwell.
                let t = (s[2] - 4.0) / (s[2] - sp[2]);
                let fx = s[0] + t * (sp[0] - s[0]);
                let fy = s[1] + t * (sp[1] - s[1]);
                if in_well(fx, fy) {
                    stair_idx.push(source.len());
                    source.push(pt(sp));
                }
            }
            if r[1] < 0.0 {
                // Specular ghost sheet directly beneath solid upper floor at x=2.0, y=-2.5.
                for iz in 0..6 {
                    ghost_idx.push(source.len());
                    source.push(pt([2.0, -2.5, 3.3 - iz as f64 * 0.10]));
                }
            }
            if k == 2 {
                source.push(LtMapDufoPointXyzi { x: f32::NAN, y: 0.0, z: -1.0, intensity: 1.0 });
                source.push(LtMapDufoPointXyzi { x: 1.0, y: f32::INFINITY, z: 2.0, intensity: 1.0 });
            }
            spans.push((start, source.len()));
            poses.push(LtMapDufoPose { tz: 4.0, ..pose(r[0], r[1]) });
        }
        // Lower floor frames walking under the 2F slab.
        for r in robots(0.5, 4.0, -2.2) {
            let start = source.len();
            for fp in floor_ring(r, &lower_floor) {
                lower_idx.push(source.len());
                source.push(pt(fp));
            }
            spans.push((start, source.len()));
            poses.push(LtMapDufoPose { tz: 0.0, ..pose(r[0], r[1]) });
        }

        let mut mask = vec![0u8; source.len()];
        let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let stair_fp = stair_idx.iter().filter(|&&i| mask[i] == 1).count();
        let lower_fp = lower_idx.iter().filter(|&&i| mask[i] == 1).count();
        let ghost_hit = ghost_idx.iter().filter(|&&i| mask[i] == 1).count();
        assert!(!stair_idx.is_empty() && !lower_idx.is_empty() && !ghost_idx.is_empty());
        assert_eq!(stair_fp, 0, "switchback stair treads falsely removed: {stair_fp}/{}", stair_idx.len());
        assert_eq!(lower_fp, 0, "lower floor points falsely removed: {lower_fp}/{}", lower_idx.len());
        assert!(
            ghost_hit * 5 >= ghost_idx.len() * 4,
            "expected >=80% solid-slab ghosts removed, got {ghost_hit}/{}",
            ghost_idx.len()
        );
    }
}
