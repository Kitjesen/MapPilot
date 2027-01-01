//! Live rolling segment 3D surface A* planner over `ExplorationExecutionGrid`.

use lingtu_explore_core_rs::{
    build_surface_columns, plan_surface_path_3d, surface_path_clear_3d, GridView, SurfaceNode3D,
    DEFAULT_SURFACE_MAX_STEP_M,
};
use lingtu_zenoh_bus::generated::messages as msg;

/// Both thresholds and terrain costs use the RunPlan's 0..=100 cost scale.
pub struct ExecutionGrid<'a> {
    grid: &'a msg::ExplorationExecutionGrid,
    limit: f64,
}

impl<'a> ExecutionGrid<'a> {
    pub fn new(grid: &'a msg::ExplorationExecutionGrid, limit: f64) -> Result<Self, &'static str> {
        if !grid.live || grid.header.frame_id != "map" {
            return Err("binding_mismatch");
        }
        let info = &grid.info;
        let cells = info.width as usize * info.height as usize;
        if cells == 0
            || grid.occupancy.len() != cells
            || !info.resolution.is_finite()
            || info.resolution <= 0.0
            || !info.origin.position.x.is_finite()
            || !info.origin.position.y.is_finite()
        {
            return Err("invalid_execution_grid");
        }
        if !grid.terrain_risk_ready { return Err("terrain_risk_not_ready"); }
        if grid.terrain_cost.len() != cells { return Err("terrain_cost_grid_invalid"); }
        Ok(Self { grid, limit })
    }

    pub fn is_free(&self, idx: usize) -> bool {
        self.grid.occupancy[idx] == 0 && f64::from(self.grid.terrain_cost[idx]) <= self.limit
    }

    pub fn contains(&self, x: f64, y: f64) -> bool { self.cell(x, y).is_some() }

    fn cell_center(&self, bx: usize, by: usize, z: f64) -> [f64; 3] {
        let res = f64::from(self.grid.info.resolution);
        [self.grid.info.origin.position.x + (bx as f64 + 0.5) * res, self.grid.info.origin.position.y + (by as f64 + 0.5) * res, z]
    }

    /// Return `pos` if free, else snap to nearest free cell center within `max_cells` preserving `pos[2]`.
    pub fn snap_free_near(&self, pos: [f64; 3], max_cells: isize) -> Option<[f64; 3]> {
        let (cx, cy) = self.cell(pos[0], pos[1])?;
        let max_d2 = max_cells * max_cells;
        if !self.grid.surfaces.is_empty() {
            let valid_surf = |s: &msg::SurfaceNode3D| {
                s.z_m.is_finite() && f64::from(s.terrain_cost) <= self.limit
                    && f64::from(s.z_m) <= pos[2] + 0.35 && pos[2] - f64::from(s.z_m) <= 0.75
            };
            if self.grid.surfaces.iter().any(|s| s.col == cx as i32 && s.row == cy as i32 && valid_surf(s)) {
                return Some(pos);
            }
            let mut best: Option<(isize, f64, usize, usize)> = None;
            for s in &self.grid.surfaces {
                if !valid_surf(s) { continue; }
                let (dx, dy) = (s.col as isize - cx as isize, s.row as isize - cy as isize);
                let d2 = dx * dx + dy * dy;
                if d2 > max_d2 { continue; }
                let dz = (pos[2] - f64::from(s.z_m)).abs();
                if best.is_none_or(|b| d2 < b.0 || (d2 == b.0 && dz < b.1)) {
                    best = Some((d2, dz, s.col as usize, s.row as usize));
                }
            }
            return best.map(|(_, _, bx, by)| self.cell_center(bx, by, pos[2]));
        }
        let (w, h) = (self.grid.info.width as usize, self.grid.info.height as usize);
        if self.is_free(cy * w + cx) { return Some(pos); }
        let mut best: Option<(isize, usize, usize)> = None;
        for dy in -max_cells..=max_cells {
            for dx in -max_cells..=max_cells {
                let d2 = dx * dx + dy * dy;
                let (nx, ny) = (cx as isize + dx, cy as isize + dy);
                if d2 == 0 || d2 > max_d2 || nx < 0 || ny < 0 || nx >= w as isize || ny >= h as isize {
                    continue;
                }
                let (ux, uy) = (nx as usize, ny as usize);
                if self.is_free(uy * w + ux) && best.is_none_or(|b| d2 < b.0) {
                    best = Some((d2, ux, uy));
                }
            }
        }
        best.map(|(_, bx, by)| self.cell_center(bx, by, pos[2]))
    }

    fn cell(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let info = &self.grid.info;
        let col = ((x - info.origin.position.x) / f64::from(info.resolution)).floor();
        let row = ((y - info.origin.position.y) / f64::from(info.resolution)).floor();
        (col >= 0.0 && col < f64::from(info.width) && row >= 0.0 && row < f64::from(info.height))
            .then_some((col as usize, row as usize))
    }

    pub fn path_clear(&self, start: [f64; 3], path: &[[f64; 3]]) -> bool {
        let Some(risk_u8) = risk_limit_u8(self.limit) else { return false };
        let cells = vec![0i8; self.grid.occupancy.len()];
        let (view, nodes, cols) = surface_view(self.grid, &cells, start[2]);
        surface_path_clear_3d(&nodes, &cols, &view, start, path, risk_u8, DEFAULT_SURFACE_MAX_STEP_M)
    }
}

fn risk_limit_u8(limit: f64) -> Option<u8> {
    (limit.is_finite() && limit >= 0.0).then(|| limit.min(255.0).floor() as u8)
}

fn surface_view<'a>(
    grid: &msg::ExplorationExecutionGrid,
    cells: &'a [i8],
    fallback_z: f64,
) -> (GridView<'a>, Vec<SurfaceNode3D>, Vec<Vec<usize>>) {
    let view = GridView {
        width: grid.info.width as i32,
        height: grid.info.height as i32,
        resolution: f64::from(grid.info.resolution),
        origin_x: grid.info.origin.position.x,
        origin_y: grid.info.origin.position.y,
        cells,
    };
    let nodes: Vec<SurfaceNode3D> = if grid.surfaces.is_empty() {
        let (w, h, z_m) = (grid.info.width as usize, grid.info.height as usize, fallback_z as f32);
        (0..h).flat_map(|r| (0..w).filter_map(move |c| {
            let idx = r * w + c;
            (grid.occupancy[idx] == 0).then_some(SurfaceNode3D {
                row: r as i32, col: c as i32, z_m, terrain_cost: grid.terrain_cost[idx], flags: 0,
            })
        })).collect()
    } else {
        grid.surfaces.iter().map(|s| SurfaceNode3D {
            row: s.row, col: s.col, z_m: s.z_m, terrain_cost: s.terrain_cost, flags: 0,
        }).collect()
    };
    let cols = build_surface_columns(&nodes, view.width, view.height);
    (view, nodes, cols)
}

pub fn plan_execution_segment(
    grid: &msg::ExplorationExecutionGrid,
    start_xyz: [f64; 3],
    target_xy: [f64; 2],
    risk_limit: f64,
    max_distance_m: f64,
) -> Result<Vec<[f64; 3]>, String> {
    plan_execution_segment_3d(grid, start_xyz, [target_xy[0], target_xy[1], start_xyz[2]], risk_limit, max_distance_m)
}

pub fn plan_execution_segment_3d(
    grid: &msg::ExplorationExecutionGrid,
    start_xyz: [f64; 3],
    target_xyz: [f64; 3],
    risk_limit: f64,
    max_distance_m: f64,
) -> Result<Vec<[f64; 3]>, String> {
    let exec = ExecutionGrid::new(grid, risk_limit)?;
    let risk_u8 = risk_limit_u8(exec.limit).ok_or_else(|| "segment_start_not_traversable".to_owned())?;
    if grid.surfaces.is_empty() {
        let w = grid.info.width as usize;
        exec.cell(start_xyz[0], start_xyz[1]).filter(|&(x, y)| exec.is_free(y * w + x))
            .ok_or_else(|| "segment_start_not_traversable".to_owned())?;
        exec.cell(target_xyz[0], target_xyz[1]).filter(|&(x, y)| exec.is_free(y * w + x))
            .ok_or_else(|| "segment_target_not_traversable".to_owned())?;
    }
    let cells = vec![0i8; grid.occupancy.len()];
    let (view, nodes, cols) = surface_view(grid, &cells, start_xyz[2]);
    let mut out = plan_surface_path_3d(
        &nodes, &cols, &view, start_xyz, target_xyz, risk_u8, DEFAULT_SURFACE_MAX_STEP_M, max_distance_m,
    ).map_err(str::to_owned)?;
    if grid.surfaces.is_empty() {
        for p in &mut out { p[2] = start_xyz[2]; }
    }
    Ok(out)
}
