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
        let surface = Arc::clone(state.query_surface().columns_arc());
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
