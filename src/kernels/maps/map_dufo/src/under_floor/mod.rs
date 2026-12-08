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
//!   with zero other kept 0.1 m voxels within 0.35 m are removed without
//!   touching any structure at or above floor level.
//!
//! Operates directly on the already-transformed `map.pcd` slices (`frame_spans`)
//! verified against the DUFOMap scan pass, avoiding redundant patch I/O.

use lingtu_map_io::common::{fast_map_with_capacity, fast_set_with_capacity, FastHashMap};
use crate::dufo::LtMapDufoPointXyzi;


mod floor_fit;
mod pipeline;
#[cfg(test)]
mod tests;

pub use pipeline::mark_under_floor;
pub(crate) use pipeline::mark_under_floor_threads;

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
/// Strictly below-floor isolated deep outlier cleanup thresholds: removes lone
/// single-voxel spikes (>1.0 m below local floor with zero other kept 0.1 m
/// voxels within 0.35 m) without touching sparse real lower-floor surfaces.
const DEEP_ISOLATED_M: f64 = 1.0;
const DEEP_ISOLATED_RADIUS_M: f64 = 0.35;
const DEEP_ISOLATED_MAX_VOXELS: usize = 1;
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
/// grouped by packed `(ix, iy)` column.
struct FloorEvidence {
    columns: FastHashMap<u64, Vec<f32>>,
}

impl FloorEvidence {
    /// Deterministic merge of worker-local first-seen voxel records in ascending
    /// frame-chunk order so the resulting evidence is bit-identical for any thread count.
    fn from_ordered_chunks(chunks: Vec<Vec<(u64, i32, i32, f32)>>) -> Self {
        let total: usize = chunks.iter().map(Vec::len).sum();
        let mut seen = fast_set_with_capacity::<u64>(total.min(1 << 20));
        let mut columns: FastHashMap<u64, Vec<f32>> =
            fast_map_with_capacity((total / 2).clamp(64, 1 << 19));
        for chunk in chunks {
            for (vk, ix, iy, z) in chunk {
                if seen.insert(vk) {
                    columns.entry(pack_xy(ix, iy)).or_default().push(z);
                }
            }
        }
        Self { columns }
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
                if let Some(col) = self.columns.get(&pack_xy(ix, iy)) {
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
                if let Some(col) = self.columns.get(&pack_xy(ix, iy)) {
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
            let Some(col) = self.columns.get(&pack_xy(cx + dx, cy + dy)) else {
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

#[inline]
fn quant_cell(v: f64, step: f64) -> Option<i32> {
    if !v.is_finite() {
        return None;
    }
    let q = (v / step).floor();
    if q.abs() > MAX_CELL as f64 {
        return None;
    }
    Some(q as i32)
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
