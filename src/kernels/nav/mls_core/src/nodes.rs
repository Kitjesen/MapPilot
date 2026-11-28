use crate::adjacency::CsrAdjacency;
use crate::corridor::OrderedF32;
use crate::fast_grid::{fast_map_with_capacity, ColumnGrid, FastHashMap};
use crate::surfaces::neighbors;
#[cfg(test)]
use crate::surfaces::squared_distance;
use crate::{GraphConfig, SurfaceCell};

/// Computes surface-graph distance to physical walls and drop-offs.
///
/// When `occupied_clearance` is supplied (`(occupied_columns, body_clearance_cells)`),
/// any neighbor column with an occupied voxel at body height
/// `(cell.z + 1)..=(cell.z + body_clearance_cells)` is immediately a physical wall
/// (even for thin 1-cell partitions). Otherwise, a missing same-layer neighbor is
/// treated as a wall/drop-off unless the same floor layer resumes within 4 cells
/// (ignoring unrelated upper/lower floor decks such as 2F ceilings above 1F shadows).
pub(crate) fn wall_distances_grid_with_occupied(
    cells: &[SurfaceCell],
    adjacency: &CsrAdjacency,
    columns: &ColumnGrid<(i32, u32)>,
    step_cells: i32,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
) -> Vec<f32> {
    let mut distance = vec![f32::INFINITY; cells.len()];
    let mut queue = std::collections::BinaryHeap::<std::cmp::Reverse<(OrderedF32, u32)>>::new();
    for (index, &cell) in cells.iter().enumerate() {
        if real_wall_adjacent_grid(cell, columns, step_cells, occupied_clearance) {
            distance[index] = 0.0;
            queue.push(std::cmp::Reverse((OrderedF32(0.0), index as u32)));
        }
    }
    if queue.is_empty() {
        return vec![0.0; cells.len()];
    }
    while let Some(std::cmp::Reverse((OrderedF32(cost), current_u32))) = queue.pop() {
        let current = current_u32 as usize;
        if cost > distance[current] + 1e-6 {
            continue;
        }
        for &(next_u32, edge_cost) in adjacency.neighbors(current) {
            let next = next_u32 as usize;
            let next_cost = cost + edge_cost;
            if next_cost + 1e-6 < distance[next] {
                distance[next] = next_cost;
                queue.push(std::cmp::Reverse((OrderedF32(next_cost), next_u32)));
            }
        }
    }
    distance
}

fn real_wall_adjacent_grid(
    cell: SurfaceCell,
    columns: &ColumnGrid<(i32, u32)>,
    step_cells: i32,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
) -> bool {
    for (neighbor_x, neighbor_y) in neighbors(cell.x, cell.y) {
        if columns
            .get(neighbor_x, neighbor_y)
            .is_some_and(|levels| levels.iter().any(|&(z, _)| (z - cell.z).abs() <= step_cells))
        {
            continue;
        }
        if let Some((occupied, clearance_cells)) = occupied_clearance {
            let band_hi = cell.z + clearance_cells.max(1);
            if occupied
                .get(neighbor_x, neighbor_y)
                .is_some_and(|zs| zs.iter().any(|&oz| oz > cell.z && oz <= band_hi))
            {
                return true;
            }
        }
        let direction = (neighbor_x - cell.x, neighbor_y - cell.y);
        let mut resumes_same_layer = false;
        for distance in 2..=4 {
            let Some(levels) = columns.get(
                cell.x + direction.0 * distance,
                cell.y + direction.1 * distance,
            ) else {
                continue;
            };
            if levels
                .iter()
                .any(|&(z, _)| (z - cell.z).abs() <= step_cells)
            {
                resumes_same_layer = true;
                break;
            }
            // Without occupied geometry, another surface at an incompatible height
            // (e.g. wall cap or step-up cliff) stops the floor-shadow scan.
            if occupied_clearance.is_none() {
                return true;
            }
        }
        if !resumes_same_layer {
            return true;
        }
    }
    // Also mark concave pit/cliff corners whose diagonal neighbor is a real drop-off
    // (missing floor that does not resume within 4 cells along the diagonal).
    for (dx, dy) in [(1, 1), (1, -1), (-1, 1), (-1, -1)] {
        let nx = cell.x + dx;
        let ny = cell.y + dy;
        if columns
            .get(nx, ny)
            .is_some_and(|levels| levels.iter().any(|&(z, _)| (z - cell.z).abs() <= step_cells))
        {
            continue;
        }
        let mut resumes_same_layer = false;
        for distance in 2..=4 {
            let Some(levels) = columns.get(cell.x + dx * distance, cell.y + dy * distance) else {
                continue;
            };
            if levels
                .iter()
                .any(|&(z, _)| (z - cell.z).abs() <= step_cells)
            {
                resumes_same_layer = true;
                break;
            }
        }
        if !resumes_same_layer {
            return true;
        }
    }
    false
}

pub(crate) fn place_nodes_with_forced(
    cells: &[SurfaceCell],
    adjacency: &CsrAdjacency,
    wall: &[f32],
    config: GraphConfig,
    forced_cells: &[SurfaceCell],
) -> Vec<usize> {
    let spacing = config.node_spacing_cells.max(1) as i64;
    let clearance = config.wall_clearance_cells.max(0) as f32;
    let mut nodes = forced_cells
        .iter()
        .filter_map(|cell| cells.binary_search(cell).ok())
        .collect::<Vec<_>>();
    nodes.sort_unstable();
    nodes.dedup();

    let mut is_selected = vec![false; cells.len()];
    for &idx in &nodes {
        is_selected[idx] = true;
    }

    if spacing == 1 {
        // Distinct integer XYZ cells already have squared distance at least one.
        for index in 0..cells.len() {
            if !is_selected[index] && wall[index] + 1e-6 >= clearance {
                is_selected[index] = true;
                nodes.push(index);
            }
        }
    } else {
        let min_dist_sq = spacing * spacing;
        let reach = (spacing - 1) as i32;
        let mut placed_cols: FastHashMap<(i32, i32), Vec<i32>> =
            fast_map_with_capacity(cells.len() / 4 + 16);
        for &idx in &nodes {
            let c = cells[idx];
            placed_cols.entry((c.x, c.y)).or_default().push(c.z);
        }
        let far_from_placed = |placed: &FastHashMap<(i32, i32), Vec<i32>>, c: SurfaceCell| {
            for dx in -reach..=reach {
                let dx2 = i64::from(dx) * i64::from(dx);
                for dy in -reach..=reach {
                    let xy2 = dx2 + i64::from(dy) * i64::from(dy);
                    if xy2 >= min_dist_sq {
                        continue;
                    }
                    let Some(zs) = placed.get(&(c.x + dx, c.y + dy)) else {
                        continue;
                    };
                    for &oz in zs {
                        if dx == 0 && dy == 0 && oz != c.z {
                            continue;
                        }
                        let dz = i64::from(c.z) - i64::from(oz);
                        if xy2 + dz * dz < min_dist_sq {
                            return false;
                        }
                    }
                }
            }
            true
        };
        let mut candidates: Vec<usize> = (0..cells.len())
            .filter(|&index| {
                !is_selected[index]
                    && wall[index] + 1e-6 >= clearance
                    && far_from_placed(&placed_cols, cells[index])
            })
            .collect();
        candidates.sort_unstable_by(|&a, &b| {
            wall[b].total_cmp(&wall[a]).then(cells[a].cmp(&cells[b]))
        });
        for index in candidates {
            let c = cells[index];
            if far_from_placed(&placed_cols, c) {
                nodes.push(index);
                is_selected[index] = true;
                placed_cols.entry((c.x, c.y)).or_default().push(c.z);
            }
        }
    }

    let mut seen = vec![false; cells.len()];
    let mut component = Vec::new();
    let mut stack = Vec::new();
    for seed in 0..cells.len() {
        if seen[seed] {
            continue;
        }
        component.clear();
        stack.clear();
        stack.push(seed);
        seen[seed] = true;
        let mut has_selected = false;
        while let Some(current) = stack.pop() {
            if is_selected[current] {
                has_selected = true;
            }
            component.push(current);
            for &(next_u32, _) in adjacency.neighbors(current) {
                let next = next_u32 as usize;
                if !seen[next] {
                    seen[next] = true;
                    stack.push(next);
                }
            }
        }
        if !has_selected {
            if let Some(&best) = component
                .iter()
                .max_by(|&&a, &&b| wall[a].total_cmp(&wall[b]).then(cells[b].cmp(&cells[a])))
            {
                nodes.push(best);
                is_selected[best] = true;
            }
        }
    }
    nodes.sort_unstable();
    nodes
}

#[cfg(test)]
mod tests {
    use super::*;

    fn general_placement(
        cells: &[SurfaceCell],
        adjacency: &CsrAdjacency,
        wall: &[f32],
        config: GraphConfig,
        forced: &[SurfaceCell],
    ) -> Vec<usize> {
        let spacing = i64::from(config.node_spacing_cells.max(1));
        let mut nodes = forced
            .iter()
            .filter_map(|cell| cells.binary_search(cell).ok())
            .collect::<Vec<_>>();
        nodes.sort_unstable();
        nodes.dedup();
        let far = |nodes: &[usize], index: usize| {
            nodes.iter().all(|&other| {
                let same_column = cells[index].x == cells[other].x
                    && cells[index].y == cells[other].y
                    && cells[index].z != cells[other].z;
                same_column || squared_distance(cells[index], cells[other]) >= spacing * spacing
            })
        };
        let mut candidates = (0..cells.len())
            .filter(|&index| {
                wall[index] + 1e-6 >= config.wall_clearance_cells.max(0) as f32
                    && far(&nodes, index)
            })
            .collect::<Vec<_>>();
        candidates.sort_by(|&a, &b| wall[b].total_cmp(&wall[a]).then(cells[a].cmp(&cells[b])));
        for index in candidates {
            if far(&nodes, index) {
                nodes.push(index);
            }
        }
        let mut seen = vec![false; cells.len()];
        for seed in 0..cells.len() {
            if seen[seed] {
                continue;
            }
            let mut component = Vec::new();
            let mut stack = vec![seed];
            seen[seed] = true;
            while let Some(current) = stack.pop() {
                component.push(current);
                for &(next_u32, _) in adjacency.neighbors(current) {
                    let next = next_u32 as usize;
                    if !seen[next] {
                        seen[next] = true;
                        stack.push(next);
                    }
                }
            }
            if !component.iter().any(|index| nodes.contains(index)) {
                if let Some(&best) = component
                    .iter()
                    .max_by(|&&a, &&b| wall[a].total_cmp(&wall[b]).then(cells[b].cmp(&cells[a])))
                {
                    nodes.push(best);
                }
            }
        }
        nodes.sort_unstable();
        nodes
    }

    #[test]
    fn placement_matches_general_selection() {
        for levels in [&[0][..], &[0, 1, 5][..]] {
            let mut cells = Vec::new();
            for x in 0..8 {
                for y in 0..5 {
                    for &z in levels {
                        cells.push(SurfaceCell::new(x, y, z));
                    }
                }
            }
            cells.push(SurfaceCell::new(20, 0, 0));
            let wall = (0..cells.len())
                .map(|index| (index % 4) as f32)
                .collect::<Vec<_>>();
            let forced = [cells[0], cells[0], cells[5], SurfaceCell::new(100, 100, 0)];
            for spacing in [1, 2, 3] {
                for clearance in [0, 2, 9] {
                    let config = GraphConfig {
                        node_spacing_cells: spacing,
                        wall_clearance_cells: clearance,
                        max_link_cells: 1,
                        ..GraphConfig::default()
                    };
                    let adjacency = crate::adjacency::build_adjacency(&cells, config);
                    assert_eq!(
                        place_nodes_with_forced(&cells, &adjacency, &wall, config, &forced),
                        general_placement(&cells, &adjacency, &wall, config, &forced),
                        "spacing={spacing} clearance={clearance} layers={levels:?}",
                    );
                }
            }
        }
    }

    #[test]
    fn occupied_wall_distance_ignores_lidar_floor_shadows_and_marks_solid_walls() {
        // 7x7 floor at z=0 with:
        // - a 1-cell LiDAR floor shadow at (3, 3) directly under a 2F ceiling at z=10
        // - a thin 1-cell solid partition wall at (2, 3, 1..=3) (no floor surface at (2, 3))
        let mut cells = Vec::new();
        for x in 0..7 {
            for y in 0..7 {
                if (x == 3 && y == 3) || (x == 2 && y == 3) {
                    continue;
                }
                cells.push(SurfaceCell::new(x, y, 0));
            }
        }
        cells.push(SurfaceCell::new(3, 3, 10));
        cells.sort_unstable();

        let config = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            wall_clearance_cells: 1,
            ..GraphConfig::default()
        };
        let columns = ColumnGrid::from_sorted_indexed(&cells);
        let adjacency = crate::adjacency::build_adjacency_with_columns(&cells, &columns, config);

        let mut occupied_cells = cells.clone();
        for z in 1..=3 {
            occupied_cells.push(SurfaceCell::new(2, 3, z));
        }
        occupied_cells.sort_unstable();
        occupied_cells.dedup();
        let occupied = ColumnGrid::from_sorted_z(&occupied_cells);

        let wall =
            wall_distances_grid_with_occupied(&cells, &adjacency, &columns, 1, Some((&occupied, 3)));
        let next_to_shadow = columns.find_index(SurfaceCell::new(4, 3, 0)).unwrap();
        let next_to_solid = columns.find_index(SurfaceCell::new(1, 3, 0)).unwrap();
        let outer_edge = columns.find_index(SurfaceCell::new(6, 3, 0)).unwrap();
        assert!(
            wall[next_to_shadow] >= 1.0,
            "LiDAR floor shadow under 2F ceiling must not erode neighbor: wall={}",
            wall[next_to_shadow]
        );
        assert_eq!(wall[next_to_solid], 0.0, "solid body-height wall must have wall=0");
        assert_eq!(wall[outer_edge], 0.0, "outer cliff edge must still have wall=0");
    }
}
