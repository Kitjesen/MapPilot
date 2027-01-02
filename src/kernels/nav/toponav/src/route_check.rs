use std::sync::Arc;

use crate::fast_grid::ColumnGrid;
use crate::PlannerState;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtTopoPoint {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl LtTopoPoint {
    pub(crate) fn finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    #[inline]
    pub(crate) fn dist_xy(self, other: Self) -> f64 {
        (other.x - self.x).hypot(other.y - self.y)
    }

    #[inline]
    pub(crate) fn dist_3d(self, other: Self) -> f64 {
        (other.x - self.x).hypot(other.y - self.y).hypot(other.z - self.z)
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtTopoMetricRegion {
    pub min: LtTopoPoint,
    pub max: LtTopoPoint,
}

impl LtTopoMetricRegion {
    #[inline]
    pub(crate) fn is_valid(self) -> bool {
        self.min.finite()
            && self.max.finite()
            && self.min.x <= self.max.x
            && self.min.y <= self.max.y
            && self.min.z <= self.max.z
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtTopoPose {
    pub point: LtTopoPoint,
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
        let surface = Arc::clone(state.query_surface().columns_arc());
        let occupied = ColumnGrid::from_sorted_z(&state.occupied);
        Self { occupied, surface }
    }

    #[inline]
    pub(crate) fn surface_entries(&self, x: i32, y: i32) -> Option<&[(i32, u32)]> {
        self.surface.get(x, y)
    }

    #[inline(always)]
    pub(crate) fn any_surface_entry(
        &self,
        x: i32,
        y: i32,
        f: impl FnMut(i32, u32) -> bool,
    ) -> bool {
        self.surface.any_entry(x, y, f)
    }

    #[inline]
    pub(crate) fn occupied_levels(&self, x: i32, y: i32) -> Option<&[i32]> {
        self.occupied.get(x, y)
    }
}
