use std::sync::Arc;

use crate::fast_grid::ColumnGrid;
#[cfg(test)]
use crate::fast_grid::{fast_set_with_capacity, FastHashSet};
use crate::{PlannerState, SurfaceCell};

#[cfg(test)]
const EPSILON: f64 = 1e-6;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMlsPoint {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl LtMlsPoint {
    #[cfg(test)]
    fn interpolate(self, to: Self, t: f64) -> Self {
        Self {
            x: self.x + t * (to.x - self.x),
            y: self.y + t * (to.y - self.y),
            z: self.z + t * (to.z - self.z),
        }
    }

    pub(crate) fn finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsMetricRegion {
    pub min: LtMlsPoint,
    pub max: LtMlsPoint,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsPose {
    pub point: LtMlsPoint,
    pub yaw: f64,
    pub has_yaw: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsMetricConfig {
    pub resolution: f64,
    pub robot_radius: f64,
    pub below: f64,
    pub above: f64,
    pub support_height: f64,
    pub support_tolerance: f64,
    pub max_step: f64,
    pub max_slope: f64,
    pub min: LtMlsPoint,
    pub max: LtMlsPoint,
    pub support_depth_cells: i32,
    pub support_patch_radius_cells: i32,
    pub support_patch_min_samples: i32,
    pub ground_support: u8,
    pub direct_support_only: u8,
    /// Apply the production planner's special handling to the first route point.
    pub actual_start: u8,
    pub body_offset: f64,
    pub start: LtMlsPose,
    pub start_exemption: u8,
    pub goal_tolerance: f64,
    pub goal_xy_tolerance: f64,
    pub goal_z_tolerance: f64,
    /// Nonzero skips body collision in downstream consumers; policy checks remain active.
    pub skip_body_collision: u8,
}

/// Precomputed 64-bit Z-occupancy bitmasks dilated over 5x5 (r<=2) and 7x7 (r<=3) XY
/// neighborhoods plus 8x8 world-aligned tile OR summaries for O(1) open-floor certification.
pub(crate) struct OccZMask {
    pub(crate) min_x: i32,
    pub(crate) min_y: i32,
    pub(crate) width: usize,
    pub(crate) height: usize,
    pub(crate) min_z: i32,
    pub(crate) max_z: i32,
    /// Bit `(z - min_z)` is 1 iff `(x, y, z)` itself is occupied.
    pub(crate) raw: Vec<u64>,
    /// Bit `(z - min_z)` is 1 iff any occupied cell in `[x-1..=x+1] x [y-1..=y+1]` sits at `z`.
    pub(crate) dilated1: Vec<u64>,
    /// Bit `(z - min_z)` is 1 iff any occupied cell in `[x-2..=x+2] x [y-2..=y+2]` sits at `z`.
    pub(crate) dilated2: Vec<u64>,
    /// Bit `(z - min_z)` is 1 iff any occupied cell in `[x-3..=x+3] x [y-3..=y+3]` sits at `z`.
    pub(crate) dilated3: Vec<u64>,
    pub(crate) tile_x0: i32,
    pub(crate) tile_y0: i32,
    pub(crate) tile_w: usize,
    /// Bitwise OR of `dilated2` across all cells in world 8x8 tile `(tx, ty)`.
    pub(crate) tile_d2: Vec<u64>,
    /// Bitwise OR of `dilated3` across all cells in world 8x8 tile `(tx, ty)`.
    pub(crate) tile_d3: Vec<u64>,
}

impl OccZMask {
    #[inline]
    pub(crate) fn tile_clear(&self, tx: i32, ty: i32, band_mask: u64, r_cells: i32) -> bool {
        if r_cells > 3 {
            return false;
        }
        let x0 = tx << 3;
        let y0 = ty << 3;
        let occ_x1 = self.min_x + self.width as i32;
        let occ_y1 = self.min_y + self.height as i32;
        // Tile completely disjoint from the occupied bounding box (including dilation halo).
        if x0 + 7 < self.min_x - r_cells
            || x0 >= occ_x1 + r_cells
            || y0 + 7 < self.min_y - r_cells
            || y0 >= occ_y1 + r_cells
        {
            return true;
        }
        // Only use the tile OR summary when all 64 cells of `(tx, ty)` lie strictly inside the
        // occupied grid (boundary tiles fall back to exact per-cell checks).
        if x0 < self.min_x || x0 + 8 > occ_x1 || y0 < self.min_y || y0 + 8 > occ_y1 {
            return false;
        }
        let itx = (tx - self.tile_x0) as usize;
        let ity = (ty - self.tile_y0) as usize;
        let tslot = ity * self.tile_w + itx;
        if r_cells <= 2 {
            (self.tile_d2[tslot] & band_mask) == 0
        } else {
            (self.tile_d3[tslot] & band_mask) == 0
        }
    }

    fn from_occupied(occupied: &ColumnGrid<i32>) -> Option<Self> {
        let ColumnGrid::Dense {
            min_x,
            min_y,
            width,
            height,
            starts,
            lens,
            values,
        } = occupied
        else {
            return None;
        };
        let width = *width;
        let height = *height;
        if width == 0 || height == 0 || values.is_empty() {
            return None;
        }
        let mut min_z = i32::MAX;
        let mut max_z = i32::MIN;
        for &z in values {
            if z < min_z {
                min_z = z;
            }
            if z > max_z {
                max_z = z;
            }
        }
        if i64::from(max_z) - i64::from(min_z) >= 64 {
            return None;
        }
        let n = width * height;
        let mut raw = vec![0u64; n];
        for slot in 0..n {
            let len = lens[slot] as usize;
            if len == 0 {
                continue;
            }
            let start = starts[slot] as usize;
            let mut m = 0u64;
            for &z in &values[start..start + len] {
                m |= 1u64 << (z - min_z);
            }
            raw[slot] = m;
        }

        let dilate1 = |src: &[u64]| -> Vec<u64> {
            let mut horiz = vec![0u64; n];
            for y in 0..height {
                let row = y * width;
                for x in 0..width {
                    let mut m = src[row + x];
                    if x > 0 {
                        m |= src[row + x - 1];
                    }
                    if x + 1 < width {
                        m |= src[row + x + 1];
                    }
                    horiz[row + x] = m;
                }
            }
            let mut out = vec![0u64; n];
            for y in 0..height {
                let dst_row = y * width;
                let y0 = y.saturating_sub(1);
                let y1 = (y + 1).min(height - 1);
                for yy in y0..=y1 {
                    let src_row = yy * width;
                    for x in 0..width {
                        out[dst_row + x] |= horiz[src_row + x];
                    }
                }
            }
            out
        };

        let dilated1 = dilate1(&raw);
        let dilated2 = dilate1(&dilated1);
        let dilated3 = dilate1(&dilated2);
        let min_x = *min_x;
        let min_y = *min_y;
        let tile_x0 = min_x.div_euclid(8);
        let tile_y0 = min_y.div_euclid(8);
        let tile_x1 = (min_x + width as i32 - 1).div_euclid(8);
        let tile_y1 = (min_y + height as i32 - 1).div_euclid(8);
        let tile_w = (tile_x1 - tile_x0 + 1) as usize;
        let tile_h = (tile_y1 - tile_y0 + 1) as usize;
        let mut tile_d2 = vec![0u64; tile_w * tile_h];
        let mut tile_d3 = vec![0u64; tile_w * tile_h];
        for y in 0..height {
            let ity = ((min_y + y as i32).div_euclid(8) - tile_y0) as usize;
            let trow = ity * tile_w;
            let row = y * width;
            for x in 0..width {
                let itx = ((min_x + x as i32).div_euclid(8) - tile_x0) as usize;
                let tslot = trow + itx;
                let slot = row + x;
                tile_d2[tslot] |= dilated2[slot];
                tile_d3[tslot] |= dilated3[slot];
            }
        }
        Some(Self {
            min_x,
            min_y,
            width,
            height,
            min_z,
            max_z,
            raw,
            dilated1,
            dilated2,
            dilated3,
            tile_x0,
            tile_y0,
            tile_w,
            tile_d2,
            tile_d3,
        })
    }
}

pub(crate) struct Index {
    occupied: ColumnGrid<i32>,
    surface: Arc<ColumnGrid<(i32, u32)>>,
    occ_z_mask: Option<OccZMask>,
}

impl Index {
    pub(crate) fn from_grids(
        occupied: ColumnGrid<i32>,
        surface: Arc<ColumnGrid<(i32, u32)>>,
    ) -> Self {
        let occ_z_mask = OccZMask::from_occupied(&occupied);
        Self {
            occupied,
            surface,
            occ_z_mask,
        }
    }

    pub(crate) fn into_occupied(self) -> ColumnGrid<i32> {
        self.occupied
    }

    pub(crate) fn new(state: &PlannerState) -> Self {
        let surface = if let Some(qs) = state.query_surface.get() {
            Arc::clone(qs.columns_arc())
        } else {
            let mut surf_cells = Vec::with_capacity(
                state.artifact.surface.observed.len() + state.artifact.surface.inferred.len(),
            );
            surf_cells.extend_from_slice(&state.artifact.surface.observed);
            surf_cells.extend_from_slice(&state.artifact.surface.inferred);
            surf_cells.sort_unstable();
            surf_cells.dedup();
            Arc::new(ColumnGrid::from_sorted_indexed(&surf_cells))
        };
        let occupied = ColumnGrid::from_sorted_z(&state.occupied);
        let occ_z_mask = OccZMask::from_occupied(&occupied);
        Self {
            occupied,
            surface,
            occ_z_mask,
        }
    }

    #[inline]
    pub(crate) fn surface_entries(&self, x: i32, y: i32) -> Option<&[(i32, u32)]> {
        self.surface.get(x, y)
    }

    #[inline]
    pub(crate) fn occupied_levels(&self, x: i32, y: i32) -> Option<&[i32]> {
        self.occupied.get(x, y)
    }

    #[inline]
    pub(crate) fn occupied_grid(&self) -> &ColumnGrid<i32> {
        &self.occupied
    }

    #[inline]
    pub(crate) fn occ_z_mask(&self) -> Option<&OccZMask> {
        self.occ_z_mask.as_ref()
    }

    #[inline]
    pub(crate) fn is_occupied(&self, cell: SurfaceCell) -> bool {
        self.occupied.contains_z(cell.x, cell.y, cell.z)
    }
}

#[cfg(test)]
pub(crate) struct Checker<'a> {
    config: LtMlsMetricConfig,
    occupied: &'a ColumnGrid<i32>,
    surface: &'a ColumnGrid<(i32, u32)>,
    regions: &'a [LtMlsMetricRegion],
    preblocked: FastHashSet<SurfaceCell>,
}

#[cfg(test)]
impl Checker<'_> {
    pub(crate) fn cell(&self, point: LtMlsPoint) -> SurfaceCell {
        let r = self.config.resolution;
        SurfaceCell::new(
            (point.x / r).floor() as i32,
            (point.y / r).floor() as i32,
            (point.z / r).floor() as i32,
        )
    }

    fn body_extent(&self) -> (f64, f64) {
        let c = self.config;
        if c.below > 0.0 || c.above > 0.0 {
            (c.below, c.above)
        } else {
            (c.resolution, c.resolution)
        }
    }

    fn inside(&self, point: LtMlsPoint) -> bool {
        let c = self.config;
        point.x >= c.min.x
            && point.x < c.max.x
            && point.y >= c.min.y
            && point.y < c.max.y
            && point.z >= c.min.z
            && point.z < c.max.z
    }

    fn preblocked_at(&self, point: LtMlsPoint) -> bool {
        if self.preblocked.is_empty() {
            return false;
        }
        let c = self.config;
        let (below, above) = self.body_extent();
        let radius = c.robot_radius + c.body_offset;
        let low = self.cell(LtMlsPoint {
            x: point.x - radius,
            y: point.y - radius,
            z: point.z - below,
        });
        let high = self.cell(LtMlsPoint {
            x: point.x + radius,
            y: point.y + radius,
            z: point.z + above,
        });
        (low.x..=high.x).any(|x| {
            (low.y..=high.y).any(|y| {
                (low.z..=high.z).any(|z| self.preblocked.contains(&SurfaceCell::new(x, y, z)))
            })
        })
    }

    /// Selects the closest admissible standing surface in the point's column.
    pub(crate) fn column_surface(&self, point: LtMlsPoint) -> Option<SurfaceCell> {
        if !point.finite() {
            return None;
        }
        let c = self.config;
        let cell = self.cell(point);
        let nominal_height = if c.support_height > 0.0 {
            c.support_height
        } else {
            0.5 * c.resolution
        };
        let expected_ground = point.z - nominal_height;
        let window = c
            .support_tolerance
            .max(c.resolution)
            .max(0.5 * nominal_height);
        self.surface
            .get(cell.x, cell.y)?
            .iter()
            .copied()
            .filter_map(|(z, _)| {
                let bottom = z as f64 * c.resolution;
                let top = (z as f64 + 1.0) * c.resolution;
                if c.support_height > 0.0 {
                    if top >= point.z - EPSILON {
                        return None;
                    }
                } else if bottom >= point.z - EPSILON {
                    return None;
                }
                let delta = (bottom - expected_ground)
                    .max(expected_ground - top)
                    .max(0.0);
                (delta <= window + EPSILON).then_some((delta, z))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, z)| SurfaceCell::new(cell.x, cell.y, z))
    }

    /// Exact metric step and slope between two stances.
    pub(crate) fn step_and_slope_allowed(&self, from: LtMlsPoint, to: LtMlsPoint) -> bool {
        let c = self.config;
        let rise = (to.z - from.z).abs();
        let horizontal = (to.x - from.x).hypot(to.y - from.y);
        if c.max_step > 0.0 && rise > c.max_step + EPSILON {
            return false;
        }
        if rise <= EPSILON {
            return true;
        }
        if horizontal > EPSILON
            && (c.max_slope <= 0.0 || rise <= c.max_slope * horizontal + EPSILON)
        {
            return true;
        }
        if c.ground_support != 0 && horizontal > EPSILON {
            return self
                .column_surface(from)
                .zip(self.column_surface(to))
                .is_some_and(|(a, b)| a.z == b.z);
        }
        false
    }

    /// Straight-line center occupancy check used only when snapping an
    /// off-column start or goal so endpoint attachment cannot jump through a wall.
    pub(crate) fn endpoint_line_clear(&self, from: LtMlsPoint, to: LtMlsPoint) -> bool {
        let length = (to.x - from.x).hypot(to.y - from.y).hypot(to.z - from.z);
        let step = 0.5 * self.config.resolution.max(1e-3);
        let samples = (length / step).ceil().max(1.0) as usize;
        for i in 1..samples {
            let t = i as f64 / samples as f64;
            let point = from.interpolate(to, t);
            let cell = self.cell(point);
            if self.occupied.contains_z(cell.x, cell.y, cell.z) {
                return false;
            }
        }
        true
    }

    /// Policy admission for a segment on the prepared surface: map bounds,
    /// no-go regions and temporary blocked cells.
    pub(crate) fn segment_allowed(&self, from: LtMlsPoint, to: LtMlsPoint) -> bool {
        if !from.finite() || !to.finite() || !self.inside(from) || !self.inside(to) {
            return false;
        }
        let c = self.config;
        let (below, above) = self.body_extent();
        let radius = c.robot_radius + c.body_offset;
        if self
            .regions
            .iter()
            .any(|region| no_go(*region, from, to, radius, below, above))
        {
            return false;
        }
        if self.preblocked.is_empty() {
            return true;
        }
        let length = (to.x - from.x).hypot(to.y - from.y).hypot(to.z - from.z);
        if length <= EPSILON {
            return !self.preblocked_at(from);
        }
        let step = 0.5 * c.resolution.max(1e-3);
        let samples = (length / step).ceil().max(1.0) as usize;
        (0..=samples).all(|i| {
            let t = i as f64 / samples as f64;
            !self.preblocked_at(from.interpolate(to, t))
        })
    }

    /// Policy admission for a stance on the prepared surface.
    pub(crate) fn stance_allowed(&self, point: LtMlsPoint) -> bool {
        self.segment_allowed(point, point)
    }
}

pub(crate) fn no_go(
    region: LtMlsMetricRegion,
    from: LtMlsPoint,
    to: LtMlsPoint,
    radius: f64,
    below: f64,
    above: f64,
) -> bool {
    let mut enter: f64 = 0.0;
    let mut leave: f64 = 1.0;
    let dz = to.z - from.z;
    if dz == 0.0 {
        if from.z + above < region.min.z || from.z - below > region.max.z {
            return false;
        }
    } else {
        let first = (region.min.z - above - from.z) / dz;
        let last = (region.max.z + below - from.z) / dz;
        enter = enter.max(first.min(last));
        leave = leave.min(first.max(last));
        if enter > leave {
            return false;
        }
    }
    let a = [
        from.x + enter * (to.x - from.x),
        from.y + enter * (to.y - from.y),
    ];
    let b = [
        from.x + leave * (to.x - from.x),
        from.y + leave * (to.y - from.y),
    ];
    let minimum = [region.min.x, region.min.y];
    let maximum = [region.max.x, region.max.y];
    let (mut first, mut last) = (0.0_f64, 1.0_f64);
    let mut intersects = true;
    for axis in 0..2 {
        let delta = b[axis] - a[axis];
        if delta == 0.0 {
            if a[axis] < minimum[axis] || a[axis] > maximum[axis] {
                intersects = false;
                break;
            }
        } else {
            let p = (minimum[axis] - a[axis]) / delta;
            let q = (maximum[axis] - a[axis]) / delta;
            first = first.max(p.min(q));
            last = last.min(p.max(q));
            if first > last {
                intersects = false;
                break;
            }
        }
    }
    if intersects {
        return true;
    }
    let radius2 = radius * radius;
    for p in [a, b] {
        let dx = p[0] - p[0].clamp(region.min.x, region.max.x);
        let dy = p[1] - p[1].clamp(region.min.y, region.max.y);
        if dx * dx + dy * dy <= radius2 {
            return true;
        }
    }
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let length2 = dx * dx + dy * dy;
    for x in [region.min.x, region.max.x] {
        for y in [region.min.y, region.max.y] {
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

#[cfg(test)]
pub(crate) fn prepare<'a>(
    state: &'a PlannerState,
    config: LtMlsMetricConfig,
    regions: &'a [LtMlsMetricRegion],
    preblocked: &[SurfaceCell],
) -> Result<Checker<'a>, ()> {
    let valid_config = config.resolution.is_finite()
        && config.resolution > 0.0
        && [
            config.robot_radius,
            config.below,
            config.above,
            config.support_height,
            config.support_tolerance,
            config.max_step,
            config.max_slope,
            config.body_offset,
        ]
        .iter()
        .all(|v| v.is_finite() && *v >= 0.0)
        && config.min.finite()
        && config.max.finite()
        && config.min.x < config.max.x
        && config.min.y < config.max.y
        && config.min.z < config.max.z
        && config.support_depth_cells >= 0
        && config.support_patch_radius_cells >= 0
        && config.support_patch_min_samples >= 0
        && config.start.point.finite()
        && [
            config.goal_tolerance,
            config.goal_xy_tolerance,
            config.goal_z_tolerance,
        ]
        .iter()
        .all(|v| !v.is_nan() && *v >= 0.0)
        && (config.start.has_yaw == 0 || config.start.yaw.is_finite())
        && regions.iter().all(|r| {
            r.min.finite()
                && r.max.finite()
                && r.min.x <= r.max.x
                && r.min.y <= r.max.y
                && r.min.z <= r.max.z
        });
    if !valid_config {
        return Err(());
    }
    let index = state.geometry_index.get_or_init(|| Index::new(state));
    let mut preblocked_set = if preblocked.is_empty() {
        FastHashSet::default()
    } else {
        let mut set = fast_set_with_capacity(preblocked.len());
        set.extend(preblocked.iter().copied());
        set
    };
    let _ = &mut preblocked_set;
    Ok(Checker {
        config,
        occupied: &index.occupied,
        surface: &index.surface,
        regions,
        preblocked: preblocked_set,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{GraphConfig, SurfaceConfig};

    fn point(x: f64, y: f64, z: f64) -> LtMlsPoint {
        LtMlsPoint { x, y, z }
    }

    fn config() -> LtMlsMetricConfig {
        LtMlsMetricConfig {
            resolution: 0.2,
            robot_radius: 0.15,
            below: 0.1,
            above: 0.3,
            support_height: 0.35,
            support_tolerance: 0.05,
            max_step: 0.3,
            max_slope: 0.5,
            min: point(-2.0, -2.0, -1.0),
            max: point(4.0, 2.0, 4.0),
            ground_support: 1,
            ..LtMlsMetricConfig::default()
        }
    }

    fn state(occupied: Vec<SurfaceCell>) -> PlannerState {
        PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 0,
                ..SurfaceConfig::default()
            },
            GraphConfig::default(),
        )
    }

    #[test]
    fn column_surface_selects_floor_below_body_and_rejects_body_height_obstacles() {
        let state = state(vec![SurfaceCell::new(0, 0, 0), SurfaceCell::new(0, 0, 10)]);
        let checker = prepare(&state, config(), &[], &[]).unwrap();
        // Nominal, crouched and drifted body heights select the lower floor (top = 0.2).
        for z in [0.40, 0.55, 0.70] {
            assert_eq!(
                checker.column_surface(point(0.1, 0.1, z)),
                Some(SurfaceCell::new(0, 0, 0))
            );
        }
        assert_eq!(
            checker.column_surface(point(0.1, 0.1, 2.55)),
            Some(SurfaceCell::new(0, 0, 10))
        );
        // Surface top at body height is a torso obstacle, not standing ground.
        assert_eq!(checker.column_surface(point(0.1, 0.1, 0.2)), None);
        // Floating air well above the floor does not fabricate support.
        assert_eq!(checker.column_surface(point(0.1, 0.1, 1.0)), None);
        assert_eq!(checker.column_surface(point(0.3, 0.1, 0.55)), None);
    }

    #[test]
    fn column_surface_supports_zero_support_height() {
        let state = state(vec![SurfaceCell::new(0, 0, 0)]);
        let mut c = config();
        c.support_height = 0.0;
        let checker = prepare(&state, c, &[], &[]).unwrap();
        assert_eq!(
            checker.column_surface(point(0.1, 0.1, 0.2)),
            Some(SurfaceCell::new(0, 0, 0))
        );
        assert_eq!(
            checker.column_surface(point(0.1, 0.1, 0.3)),
            Some(SurfaceCell::new(0, 0, 0))
        );
    }

    #[test]
    fn stance_and_segment_policy_reject_no_go_and_blocked_cells() {
        let state = state((0..6).map(|x| SurfaceCell::new(x, 0, 0)).collect());
        let a = point(0.1, 0.1, 0.55);
        let b = point(1.1, 0.1, 0.55);
        let checker = prepare(&state, config(), &[], &[]).unwrap();
        assert!(checker.stance_allowed(a));
        assert!(checker.segment_allowed(a, b));

        let region = [LtMlsMetricRegion {
            min: point(0.55, 0.0, 0.2),
            max: point(0.70, 0.2, 1.0),
        }];
        let checker = prepare(&state, config(), &region, &[]).unwrap();
        assert!(checker.stance_allowed(a));
        assert!(checker.stance_allowed(b));
        assert!(!checker.segment_allowed(a, b));

        let blocked = [checker.cell(point(0.6, 0.1, 0.55))];
        let checker = prepare(&state, config(), &[], &blocked).unwrap();
        assert!(checker.stance_allowed(a));
        assert!(checker.stance_allowed(b));
        assert!(!checker.segment_allowed(a, b));
    }

    #[test]
    fn step_and_slope_and_endpoint_line_clear_enforce_kinematics_and_walls() {
        let mut cells: Vec<_> = (0..6).map(|x| SurfaceCell::new(x, 0, 0)).collect();
        cells.push(SurfaceCell::new(2, 0, 3));
        let state = state(cells);
        let checker = prepare(&state, config(), &[], &[]).unwrap();
        assert!(checker.step_and_slope_allowed(point(0.1, 0.1, 0.55), point(1.1, 0.1, 0.55)));
        assert!(!checker.step_and_slope_allowed(point(0.1, 0.1, 0.55), point(0.3, 0.1, 1.0)));
        // Same-floor height drift does not masquerade as terrain slope.
        assert!(checker.step_and_slope_allowed(point(0.1, 0.1, 0.50), point(0.15, 0.1, 0.70)));
        assert!(!checker.endpoint_line_clear(point(0.1, 0.1, 0.7), point(0.9, 0.1, 0.7)));
        assert!(checker.endpoint_line_clear(point(0.1, 0.1, 0.5), point(0.3, 0.1, 0.5)));
    }

    #[test]
    fn metric_checker_preserves_f64_precision_on_grid_boundaries() {
        let cells: Vec<_> = (9..=24).map(|x| SurfaceCell::new(x, 0, 0)).collect();
        let state = state(cells);
        let c = LtMlsMetricConfig {
            resolution: 0.10,
            robot_radius: 0.0,
            below: 0.05,
            above: 0.30,
            support_height: 0.35,
            support_tolerance: 0.05,
            max_step: 0.30,
            max_slope: 0.5,
            min: point(0.90, 0.0, 0.0),
            max: point(2.50, 0.5, 2.0),
            ground_support: 1,
            ..LtMlsMetricConfig::default()
        };
        // Preblocked cell in column 8 sits just outside min.x = 0.90; with zero
        // radius, a stance/segment starting at x = 0.90 must not spill into col 8.
        let blocked = [SurfaceCell::new(8, 0, 4)];
        let checker = prepare(&state, c, &[], &blocked).unwrap();

        // f64 -> f32 -> f64 previously turned 0.90 into 0.899999976, failing inside() and shifting to col 8.
        assert!(checker.stance_allowed(point(0.90, 0.05, 0.45)));
        assert!(checker.segment_allowed(point(0.90, 0.05, 0.45), point(1.80, 0.05, 0.45)));
        for &(x, expected_col) in &[(0.90_f64, 9), (1.30, 13), (1.80, 18)] {
            assert_eq!(((x as f32 as f64) / 0.10).floor() as i32, expected_col - 1);
            assert_eq!(
                checker.column_surface(point(x, 0.05, 0.45)),
                Some(SurfaceCell::new(expected_col, 0, 0)),
                "x={x} should stay in column {expected_col}"
            );
        }
    }
}
