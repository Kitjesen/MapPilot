use std::sync::Arc;

use crate::fast_grid::ColumnGrid;
use crate::PlannerState;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMlsPoint {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl LtMlsPoint {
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

pub(crate) struct Index {
    occupied: ColumnGrid<i32>,
    surface: Arc<ColumnGrid<(i32, u32)>>,
}

impl Index {
    pub(crate) fn from_grids(
        occupied: ColumnGrid<i32>,
        surface: Arc<ColumnGrid<(i32, u32)>>,
    ) -> Self {
        Self { occupied, surface }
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
        Self { occupied, surface }
    }

    #[inline]
    pub(crate) fn surface_entries(&self, x: i32, y: i32) -> Option<&[(i32, u32)]> {
        self.surface.get(x, y)
    }

    #[inline]
    pub(crate) fn occupied_levels(&self, x: i32, y: i32) -> Option<&[i32]> {
        self.occupied.get(x, y)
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
