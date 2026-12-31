use std::collections::HashSet;
use super::*;

fn graph_route(
    graph: &SurfaceGraph,
    start: SurfaceCell,
    goal: SurfaceCell,
) -> Option<Vec<SurfaceCell>> {
    graph_route_limited(graph, start, goal, None, None)
}

fn graph_route_limited(
    graph: &SurfaceGraph,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: Option<i32>,
    max_iterations: Option<usize>,
) -> Option<Vec<SurfaceCell>> {
    graph_route_limited_avoiding(graph, start, goal, max_snap_cells, max_iterations, &[])
}

fn graph_route_limited_avoiding(
    graph: &SurfaceGraph,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: Option<i32>,
    max_iterations: Option<usize>,
    blocked_cells: &[SurfaceCell],
) -> Option<Vec<SurfaceCell>> {
    graph_route_limited_avoiding_with_config(
        graph,
        start,
        goal,
        max_snap_cells,
        max_iterations,
        blocked_cells,
        GraphConfig::default(),
    )
}

fn graph_route_limited_avoiding_with_config(
    graph: &SurfaceGraph,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: Option<i32>,
    max_iterations: Option<usize>,
    blocked_cells: &[SurfaceCell],
    config: GraphConfig,
) -> Option<Vec<SurfaceCell>> {
    let mut cells = graph.nodes.iter().map(|node| node.cell).collect::<Vec<_>>();
    cells.extend(
        graph
            .edges
            .iter()
            .flat_map(|edge| graph.edge_corridor(edge).iter())
            .copied(),
    );
    let state = PlannerState::from_graph(cells, Vec::new(), graph.clone(), config);
    let blocked = blocked_cells.iter().copied().collect::<HashSet<_>>();
    let blocked_aabbs: Vec<[i32; 6]> = blocked_cells
        .iter()
        .map(|c| [c.x, c.x, c.y, c.y, c.z, c.z])
        .collect();
    let mut path = query::plan_with_blocked(
        &state,
        start,
        goal,
        max_snap_cells.unwrap_or(i32::MAX),
        max_iterations.unwrap_or(usize::MAX),
        &blocked_aabbs,
        |from, to, kind| {
            if kind == 3 {
                return 1;
            }
            if blocked.contains(&from) || blocked.contains(&to) {
                return 0;
            }
            if kind != 0 && from.x == to.x && from.y == to.y && from.z != to.z {
                return 0;
            }
            if kind != 0 {
                let rise = (to.z - from.z).unsigned_abs() as f32;
                let run = ((to.x - from.x) as f32).hypot((to.y - from.y) as f32);
                if config.max_step_cells > 0 && rise > config.max_step_cells as f32 {
                    return 0;
                }
                if config.max_slope > 0.0 && rise > config.max_slope * run {
                    return 0;
                }
            }
            1
        },
    )
    .ok()?;
    if path.first() != Some(&start) {
        path.insert(0, start);
    }
    if path.last() != Some(&goal) {
        path.push(goal);
    }
    Some(path)
}


#[test]
fn preserves_multiple_heights_in_one_column() {
    let occupied = [
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(0, 0, 3),
        SurfaceCell::new(1, 0, 0),
        SurfaceCell::new(1, 0, 3),
    ];
    let map = extract_surfaces(
        &occupied,
        SurfaceConfig {
            clearance_cells: 1,
            ..SurfaceConfig::default()
        },
    );
    assert!(map.observed.contains(&SurfaceCell::new(0, 0, 0)));
    assert!(map.observed.contains(&SurfaceCell::new(0, 0, 3)));
    assert!(map.observed.contains(&SurfaceCell::new(1, 0, 0)));
    assert!(map.observed.contains(&SurfaceCell::new(1, 0, 3)));
}


#[test]
fn graph_route_returns_endpoint_cells() {
    let cells: Vec<_> = (0..12).map(|x| SurfaceCell::new(x, 0, 0)).collect();
    let graph = edges::build_graph(
        &cells,
        GraphConfig {
            node_spacing_cells: 3,
            max_link_cells: 1,
            ..GraphConfig::default()
        },
    );
    let route = graph_route(
        &graph,
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(11, 0, 0),
    )
    .expect("graph route");
    assert_eq!(route.first(), Some(&SurfaceCell::new(0, 0, 0)));
    assert_eq!(route.last(), Some(&SurfaceCell::new(11, 0, 0)));
}

#[test]
fn endpoint_attachment_rejects_a_vertical_jump() {
    let graph = SurfaceGraph {
        nodes: vec![
            Node {
                id: 0,
                cell: SurfaceCell::new(0, 0, 2),
            },
            Node {
                id: 1,
                cell: SurfaceCell::new(2, 0, 2),
            },
        ],
        edges: vec![Edge {
            a: 0,
            b: 1,
            cost: 1.0,
            corridor_offset: 0,
            corridor_len: 1,
        }],
        corridor_pool: vec![SurfaceCell::new(1, 0, 2)],
    };
    assert!(graph_route_limited_avoiding_with_config(
        &graph,
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(2, 0, 2),
        Some(3),
        Some(100),
        &[],
        GraphConfig {
            max_step_cells: 1,
            ..GraphConfig::default()
        },
    )
    .is_none());
}


#[test]
fn geometry_blocked_corridor_uses_rust_detour() {
    let graph = SurfaceGraph {
        nodes: vec![
            Node {
                id: 0,
                cell: SurfaceCell::new(0, 0, 0),
            },
            Node {
                id: 1,
                cell: SurfaceCell::new(2, 0, 0),
            },
            Node {
                id: 2,
                cell: SurfaceCell::new(1, 1, 0),
            },
        ],
        edges: vec![
            Edge {
                a: 0,
                b: 1,
                cost: 1.0,
                corridor_offset: 0,
                corridor_len: 1,
            },
            Edge {
                a: 0,
                b: 2,
                cost: 2.0,
                corridor_offset: 1,
                corridor_len: 2,
            },
            Edge {
                a: 2,
                b: 1,
                cost: 2.0,
                corridor_offset: 3,
                corridor_len: 1,
            },
        ],
        corridor_pool: vec![
            SurfaceCell::new(1, 0, 0),
            SurfaceCell::new(0, 1, 0),
            SurfaceCell::new(1, 1, 0),
            SurfaceCell::new(2, 1, 0),
        ],
    };
    let route = graph_route_limited_avoiding_with_config(
        &graph,
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(2, 0, 0),
        Some(0),
        Some(20),
        &[SurfaceCell::new(1, 0, 0)],
        GraphConfig::default(),
    )
    .expect("detour route");
    assert!(route.contains(&SurfaceCell::new(1, 1, 0)));
    assert_eq!(route.first(), Some(&SurfaceCell::new(0, 0, 0)));
    assert_eq!(route.last(), Some(&SurfaceCell::new(2, 0, 0)));
}

#[test]
fn graph_does_not_bridge_separate_surface_components() {
    let mut cells = Vec::new();
    for x in 0..3 {
        for y in 0..3 {
            cells.push(SurfaceCell::new(x, y, 0));
            cells.push(SurfaceCell::new(x + 10, y, 0));
        }
    }
    let graph = edges::build_graph(
        &cells,
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 1,
            ..GraphConfig::default()
        },
    );
    assert!(graph.edges.iter().all(|edge| {
        let a = graph.nodes[edge.a as usize].cell;
        let b = graph.nodes[edge.b as usize].cell;
        (a.x - b.x).abs() < 5
    }));
}

// Clearing confirmed static door obstacles with live floor support unlocks a
// previously sealed corridor while leaving already-open floor a fast no-op.
#[test]
fn clear_observed_unlocks_door() {
    let mut occupied = Vec::new();
    for x in 0..=20 {
        for y in 0..=10 {
            occupied.push(SurfaceCell::new(x, y, 0));
        }
    }
    // Seal the corridor at x = 10 across full y span, heights z = 1..=5.
    for y in 0..=10 {
        for z in 1..=5 {
            occupied.push(SurfaceCell::new(10, y, z));
        }
    }
    let surface_cfg = SurfaceConfig {
        clearance_cells: 4,
        closing_passes: 0,
        closing_radius_cells: 0.0,
    };
    let graph_cfg = GraphConfig {
        node_spacing_cells: 1,
        max_link_cells: 2,
        wall_clearance_cells: 1,
        wall_buffer_cells: 1,
        wall_buffer_weight: 0.0,
        step_penalty_weight: 0.0,
        max_slope: 0.0,
        max_step_cells: 1,
        horizontal_hop_cells: 1,
    };
    let mut state = PlannerState::new(occupied, Vec::new(), surface_cfg, graph_cfg);

    // Before clearing: corridor is sealed, no route crosses x = 10.
    let q_cfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.20,
        body_height: 0.80,
        max_step: 0.25,
        max_slope: 0.0,
        z_tolerance: 0.40,
        max_snap_cells: 2,
        max_iterations: 50_000,
        smooth: 0,
    };
    let start = LtMlsPose {
        point: LtMlsPoint { x: 0.5, y: 1.0, z: 0.20 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let goal = LtMlsPose {
        point: LtMlsPoint { x: 3.5, y: 1.0, z: 0.20 },
        yaw: 0.0,
        has_yaw: 0,
    };
    assert!(state.query_ground(start, goal, q_cfg, &[], || false).is_err());

    // Already-open floor and empty pit/void columns produce a zero-change fast no-op
    // (live clearing must never fabricate floor over pits or cliffs).
    let (noop_changed, noop_rep) = state
        .clear_observed_columns(&[(3, 5, 0, 1, 5), (4, 5, 0, 1, 5), (3, 15, 0, 1, 5)])
        .expect("noop clear");
    assert_eq!(noop_changed, 0);
    assert!(noop_rep.is_none());

    // Clear a 5-cell wide doorway at x = 10, y = 3..=7 even when live floor is not
    // directly hit (ring-gap i32::MIN sentinel), because static floor exists under door.
    let door_cols: Vec<_> = (3..=7).map(|y| (10, y, i32::MIN, 1, 5)).collect();
    let (cleared, report) = state
        .clear_observed_columns(&door_cols)
        .expect("door clear");
    assert!(cleared >= 25);
    assert!(report.is_some());

    // After clearing: global ground query succeeds straight through the doorway.
    let route = state
        .query_ground(start, goal, q_cfg, &[], || false)
        .expect("route through opened door");
    assert!(route.len() >= 2);
}


// Regression: live ray clearing on a lower floor must unlock removed vertical doors
// while never erasing overhanging upper-floor slabs or open-riser stair treads above it.
#[test]
fn clear_observed_preserves_multifloor_and_stairs() {
    let mut occupied = Vec::new();
    // 1F floor at z = 0 (x in 0..=20, y in 0..=8).
    for x in 0..=20 {
        for y in 0..=8 {
            occupied.push(SurfaceCell::new(x, y, 0));
        }
    }
    // 2F overhanging floor slab at z = 6 (x in 10..=20, y in 0..=8).
    for x in 10..=20 {
        for y in 0..=8 {
            occupied.push(SurfaceCell::new(x, y, 6));
        }
    }
    // Open-riser staircase ascending from 1F (x=4, z=1) to 2F (x=9, z=6), y in 2..=6.
    // Step 1 touches 1F directly; step 2 has a riser touching step 1; steps 3..6 overhang 1F.
    for (i, z) in (1..=6).enumerate() {
        let x = 4 + i as i32;
        for y in 2..=6 {
            occupied.push(SurfaceCell::new(x, y, z));
            if z == 2 {
                occupied.push(SurfaceCell::new(x, y, 1));
            }
        }
    }
    // Removed static door on 1F at x = 2, y in 0..=8, z in 1..=5.
    for y in 0..=8 {
        for z in 1..=5 {
            occupied.push(SurfaceCell::new(2, y, z));
        }
    }

    let surface_cfg = SurfaceConfig {
        clearance_cells: 4,
        closing_passes: 0,
        closing_radius_cells: 0.0,
    };
    let graph_cfg = GraphConfig {
        node_spacing_cells: 1,
        max_link_cells: 2,
        wall_clearance_cells: 1,
        wall_buffer_cells: 1,
        wall_buffer_weight: 0.0,
        step_penalty_weight: 0.0,
        max_slope: 1.5,
        max_step_cells: 1,
        horizontal_hop_cells: 1,
    };
    let mut state = PlannerState::new(occupied, Vec::new(), surface_cfg, graph_cfg);

    // Clear 1F rays z = 1..=6 across the closed door, under the entire staircase, and under 2F.
    let mut cols = Vec::new();
    for x in 2..=15 {
        for y in 2..=6 {
            cols.push((x, y, 0, 1, 6));
        }
    }
    let (cleared, report) = state.clear_observed_columns(&cols).expect("clear multifloor");
    assert!(cleared >= 25, "closed 1F door must still clear, cleared={cleared}");
    assert!(report.is_some());

    let q_cfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.20,
        body_height: 0.80,
        max_step: 0.25,
        max_slope: 1.5,
        z_tolerance: 0.40,
        max_snap_cells: 2,
        max_iterations: 50_000,
        smooth: 0,
    };
    let p1 = LtMlsPose {
        point: LtMlsPoint { x: 0.3, y: 0.9, z: 0.20 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let p2 = LtMlsPose {
        point: LtMlsPoint { x: 3.1, y: 0.9, z: 1.40 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let up = state
        .query_ground(p1, p2, q_cfg, &[], || false)
        .expect("1F -> 2F route must survive live clearing under stairs and 2F slab");
    let down = state
        .query_ground(p2, p1, q_cfg, &[], || false)
        .expect("2F -> 1F route must survive live clearing under stairs and 2F slab");
    assert!(up.len() >= 2 && down.len() >= 2);
}

// --- Regression suites migrated from retired C++ test_mls_backend,
//     test_grid_and_geometry, and test_route_smoothing ---

fn planner_state_from_cells(
    occupied: Vec<SurfaceCell>,
    known_free: Vec<SurfaceCell>,
    cfg: &planner::LtMlsPlannerConfig,
    resolution: f64,
) -> (PlannerState, Option<LtMlsMetricRegion>) {
    let (sc, gc) = planner::derive_surface_and_graph_config(cfg, resolution).unwrap();
    let state = PlannerState::new(
        occupied,
        known_free,
        SurfaceConfig {
            clearance_cells: sc.clearance_cells,
            closing_passes: sc.closing_passes,
            closing_radius_cells: sc.closing_radius_cells,
        },
        GraphConfig {
            node_spacing_cells: gc.node_spacing_cells,
            max_link_cells: gc.max_link_cells,
            wall_clearance_cells: gc.wall_clearance_cells,
            wall_buffer_cells: gc.wall_buffer_cells,
            wall_buffer_weight: gc.wall_buffer_weight,
            step_penalty_weight: gc.step_penalty_weight,
            max_slope: gc.max_slope,
            max_step_cells: gc.max_step_cells,
            horizontal_hop_cells: gc.horizontal_hop_cells,
        },
    );
    let bounds = planner::compute_metric_bounds(&state, cfg, resolution);
    (state, bounds)
}

fn pt_pose(x: f64, y: f64, z: f64) -> LtMlsPose {
    LtMlsPose {
        point: LtMlsPoint { x, y, z },
        yaw: 0.0,
        has_yaw: 0,
    }
}

// Verifies off-surface endpoint snap cannot tunnel a diagonal wall seam or graze beyond robot_radius.
#[test]
fn snap_blocks_diagonal_wall_tunnel() {
    let mut occupied = Vec::new();
    for x in 0..=8 {
        for y in 0..=8 {
            if x + y <= 7 {
                occupied.push(SurfaceCell::new(x, y, 0));
            } else if x + y == 8 {
                for z in 1..=3 {
                    occupied.push(SurfaceCell::new(x, y, z));
                }
            }
        }
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            closing_passes: 0,
            closing_radius_cells: 0.0,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 2,
            wall_clearance_cells: 0,
            max_step_cells: 2,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        },
    );
    let cfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.20,
        body_height: 0.60,
        max_step: 0.40,
        max_slope: 0.0,
        z_tolerance: 0.40,
        max_snap_cells: 3,
        max_iterations: 20_000,
        smooth: 1,
    };
    let start = pt_pose(0.30, 0.30, 0.20);
    // Goal at off-surface cell (4, 5) sits behind diagonal wall seam (4, 4)-(3, 5).
    let diag_err = state
        .query_ground(start, pt_pose(0.90, 1.10, 0.20), cfg, &[], || false)
        .expect_err("endpoint snap must not tunnel diagonal wall seam");
    assert!(matches!(
        diag_err.error,
        QueryError::GoalUnreachable | QueryError::Exhausted
    ));

    // Straight wall barrier: goal placed 1 cell behind wall (1.30, 0.90) must fail snap clearance.
    let mut flat_wall = Vec::new();
    for x in 0..=7 {
        for y in 0..=8 {
            if x <= 4 {
                flat_wall.push(SurfaceCell::new(x, y, 0));
            } else if x == 5 {
                for z in 1..=3 {
                    flat_wall.push(SurfaceCell::new(x, y, z));
                }
            }
        }
    }
    let flat_state = PlannerState::new(
        flat_wall,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            closing_passes: 0,
            closing_radius_cells: 0.0,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 2,
            wall_clearance_cells: 0,
            max_step_cells: 2,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        },
    );
    let wall_err = flat_state
        .query_ground(start, pt_pose(1.30, 0.90, 0.20), cfg, &[], || false)
        .expect_err("endpoint snap must not punch through straight wall");
    assert!(matches!(
        wall_err.error,
        QueryError::GoalUnreachable | QueryError::Exhausted
    ));
}

fn prod_planner_cfg(thunder_v4: bool) -> crate::planner::LtMlsPlannerConfig {
    let mut cfg = crate::session::default_planner_config();
    if thunder_v4 {
        cfg.robot_radius = 0.31;
        cfg.support_height_m = 0.56;
        cfg.body_clearance_below_m = 0.50;
        cfg.body_clearance_above_m = 0.24;
    } else {
        cfg.robot_radius = 0.25;
        cfg.support_height_m = 0.36;
        cfg.body_clearance_below_m = 0.32;
        cfg.body_clearance_above_m = 0.27;
    }
    cfg.max_step_height = 0.23;
    cfg.max_slope = 0.0;
    cfg.search_resolution_m = 0.20;
    cfg.surface_closing_radius_m = 0.20;
    cfg.snap_search_radius_cells = 4;
    crate::session::sanitize_planner_config(&cfg)
}

fn build_pcd_state(pcd: &str, cfg: &crate::planner::LtMlsPlannerConfig, res: f64) -> PlannerState {
    let (sc, gc, step_limit_m, clearance_m, _wall_clearance_cells) =
        crate::planner::derive_pcd_surface_and_graph_config(cfg, res).expect("pcd config");
    PlannerState::from_pcd_bytes_with_metric(
        pcd.as_bytes(),
        res,
        SurfaceConfig {
            clearance_cells: sc.clearance_cells,
            closing_passes: sc.closing_passes,
            closing_radius_cells: sc.closing_radius_cells,
        },
        GraphConfig {
            node_spacing_cells: gc.node_spacing_cells,
            max_link_cells: gc.max_link_cells,
            wall_clearance_cells: gc.wall_clearance_cells,
            wall_buffer_cells: gc.wall_buffer_cells,
            wall_buffer_weight: gc.wall_buffer_weight,
            step_penalty_weight: gc.step_penalty_weight,
            max_slope: gc.max_slope,
            max_step_cells: gc.max_step_cells,
            horizontal_hop_cells: gc.horizontal_hop_cells,
        },
        step_limit_m,
        clearance_m,
    )
    .expect("build pcd state")
}

fn ascii_pcd_from_points(pts: &[(f64, f64, f64)]) -> String {
    let mut s = String::from(
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
    );
    for &(x, y, z) in pts {
        use std::fmt::Write;
        let _ = writeln!(s, "{x:.4} {y:.4} {z:.4}");
    }
    s
}

#[allow(clippy::too_many_arguments)]
fn synth_stair_points(
    rise: f64,
    run: f64,
    n_steps: usize,
    width: f64,
    z_offset: f64,
    yaw_deg: f64,
    wall_offset: f64,
    noise_sigma: f64,
) -> (Vec<(f64, f64, f64)>, (f64, f64, f64), (f64, f64, f64)) {
    let spacing = 0.05;
    let hw = width * 0.5;
    let stair_len = n_steps as f64 * run;
    let top_z = z_offset + n_steps as f64 * rise;
    let mut raw = Vec::new();
    let mut rng: u64 = 0x9e37_79b9_7f4a_7c15;
    let mut next_noise = || -> f64 {
        if noise_sigma <= 0.0 {
            return 0.0;
        }
        // Deterministic Box-Muller-free triangular approx clamped to +-1.2*sigma (~3 cm at 2.5 cm).
        let mut sum = 0.0;
        for _ in 0..3 {
            rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let u = ((rng >> 33) as f64) / ((1u64 << 31) as f64) - 0.5;
            sum += u;
        }
        (sum * 2.0 * noise_sigma).clamp(-0.03, 0.03)
    };
    let mut add_rect = |raw: &mut Vec<(f64, f64, f64)>, x0: f64, x1: f64, y0: f64, y1: f64, z: f64| {
        let nx = (((x1 - x0) / spacing).round() as usize).max(1);
        let ny = (((y1 - y0) / spacing).round() as usize).max(1);
        for ix in 0..=nx {
            let x = x0 + (x1 - x0) * ix as f64 / nx as f64;
            for iy in 0..=ny {
                let y = y0 + (y1 - y0) * iy as f64 / ny as f64;
                raw.push((x, y, z + next_noise()));
            }
        }
    };
    add_rect(&mut raw, -2.0, 0.0, -hw - 0.5, hw + 0.5, z_offset);
    add_rect(&mut raw, stair_len, stair_len + 2.0, -hw - 0.5, hw + 0.5, top_z);
    for i in 0..n_steps {
        let x0 = i as f64 * run;
        let x1 = (i + 1) as f64 * run;
        let z_prev = z_offset + i as f64 * rise;
        let z_top = z_offset + (i + 1) as f64 * rise;
        add_rect(&mut raw, x0, x1, -hw, hw, z_top);
        let ny = ((width / spacing).round() as usize).max(1);
        let nz = ((rise / spacing).round() as usize).max(2);
        for iy in 0..=ny {
            let y = -hw + width * iy as f64 / ny as f64;
            for iz in 1..nz {
                raw.push((x0, y, z_prev + rise * iz as f64 / nz as f64));
            }
        }
    }
    let nx = ((stair_len / spacing).round() as usize).max(1);
    for side in [-1.0_f64, 1.0] {
        let wy = side * (hw + wall_offset);
        for ix in 0..=nx {
            let x = stair_len * ix as f64 / nx as f64;
            let base_z = z_offset + (x / stair_len) * (top_z - z_offset);
            for iz in 0..=20 {
                raw.push((x, wy, base_z + iz as f64 * spacing));
            }
        }
    }
    let rad = yaw_deg.to_radians();
    let (c, s) = (rad.cos(), rad.sin());
    let rot = |(x, y, z): (f64, f64, f64)| (x * c - y * s, x * s + y * c, z);
    let pts = raw.into_iter().map(rot).collect();
    (pts, rot((-1.2, 0.0, z_offset)), rot((stair_len + 1.2, 0.0, top_z)))
}


// Rotated 30/45 deg CN indoor stair (0.175/0.26, w=1.2 m, handrail, 2.5 cm noise) passes
// under both Thunder V4 (r=0.31) and Go2 (r=0.25) production options.
#[test]
fn pcd_rotated_noisy_stair_plans() {
    let res = 0.20;
    for yaw_deg in [30.0, 45.0] {
        let (pts, sf, gf) = synth_stair_points(0.175, 0.26, 10, 1.2, 0.0, yaw_deg, 0.08, 0.025);
        let pcd = ascii_pcd_from_points(&pts);
        for thunder_v4 in [true, false] {
            let cfg = prod_planner_cfg(thunder_v4);
            let state = build_pcd_state(&pcd, &cfg, res);
            let bounds = crate::planner::compute_metric_bounds(&state, &cfg, res);
            let start = LtMlsPose {
                point: LtMlsPoint { x: sf.0, y: sf.1, z: sf.2 + cfg.support_height_m },
                yaw: 0.0,
                has_yaw: 0,
            };
            let goal = LtMlsPose {
                point: LtMlsPoint { x: gf.0, y: gf.1, z: gf.2 + cfg.support_height_m },
                yaw: 0.0,
                has_yaw: 0,
            };
            let (path, meta) =
                crate::planner::plan_route(&state, &cfg, res, bounds, start, goal, &[], &[], || false)
                    .expect("plan_route");
            assert_eq!(
                meta.outcome,
                crate::planner::LT_MLS_OUTCOME_FOUND,
                "yaw={yaw_deg} thunder_v4={thunder_v4} failed: stage={}",
                meta.failure_stage
            );
            assert!(path.len() >= 2);
        }
    }
}

// P2-4: plan_route pads no_go_regions by body_offset_m (matching verify.rs / ScanGrid::no_go_pose)
// without narrowing physical doorways or axial ext_regions.
#[test]
fn nogo_respects_body_offset() {
    let res = 0.20;
    let mut occupied = Vec::new();
    for x in -10_i32..=10 {
        for y in -10_i32..=10 {
            occupied.push(SurfaceCell::new(x, y, 0));
        }
    }
    let mut cfg = session::default_planner_config();
    cfg.robot_radius = 0.25;
    cfg.body_offset_m = 0.19;
    cfg.support_height_m = 0.35;
    cfg.body_clearance_below_m = 0.10;
    cfg.body_clearance_above_m = 0.24;
    let (state, bounds) = planner_state_from_cells(occupied, Vec::new(), &cfg, res);
    let no_go = [LtMlsMetricRegion {
        min: LtMlsPoint { x: -0.20, y: -0.20, z: 0.0 },
        max: LtMlsPoint { x: 0.20, y: 0.20, z: 1.0 },
    }];
    let reach = cfg.robot_radius + cfg.body_offset_m;

    // Planned route around the centered no-go box must stay clear by full robot_radius + body_offset_m.
    let (route, meta) = planner::plan_route(
        &state,
        &cfg,
        res,
        bounds,
        pt_pose(-1.40, 0.0, 0.20 + cfg.support_height_m),
        pt_pose(1.40, 0.0, 0.20 + cfg.support_height_m),
        &no_go,
        &[],
        || false,
    )
    .expect("plan_route succeeds");
    assert_eq!(meta.outcome, planner::LT_MLS_OUTCOME_FOUND);
    for wp in &route {
        let dx = (no_go[0].min.x - wp.point.x).max(0.0).max(wp.point.x - no_go[0].max.x);
        let dy = (no_go[0].min.y - wp.point.y).max(0.0).max(wp.point.y - no_go[0].max.y);
        assert!(
            dx.max(dy) >= reach - 1e-4,
            "waypoint {:?} breached robot_radius + body_offset_m ({reach:.2}) of no-go zone",
            wp.point
        );
    }

    // Start pose at 0.35 m from no-go box (> robot_radius 0.25, < reach 0.44) must fail start attach.
    let (blocked_route, blocked_meta) = planner::plan_route(
        &state,
        &cfg,
        res,
        bounds,
        pt_pose(-0.55, 0.0, 0.20 + cfg.support_height_m),
        pt_pose(1.40, 0.0, 0.20 + cfg.support_height_m),
        &no_go,
        &[],
        || false,
    )
    .expect("plan_route returns blocked meta");
    assert!(blocked_route.is_empty());
    assert_eq!(blocked_meta.outcome, planner::LT_MLS_OUTCOME_EXHAUSTED);
    assert_eq!(
        blocked_meta.start_failure,
        planner::LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY
    );
}

// Offline prebuild compiles (map.pcd + poses.txt) into .nav/ cache while trimming
// stationary crouch endpoints and preserving stacked 2-floor stairs across blind gaps,
// then online PlannerSession serves Floor 1 -> Floor 2 with a warm cache hit.
#[test]
fn offline_prebuild_and_stacked_stair_poses() {
    use std::fmt::Write as _;
    let tmp = std::env::temp_dir().join(format!(
        "lingtu_mls_offline_stair_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).unwrap();

    // Build a stacked two-floor U-turn stairwell with enclosing side walls:
    // - Floor 1 slab at z = 0.00 (x in [0, 2.2], y in [-0.7, 0.7])
    // - Enclosed flight rising z = 0.00 -> 1.60 along x in [2.2, 5.0], y in [-0.6, 0.6],
    //   with side walls at y = +-0.72 and a 0.56 m blind tread gap (steps 4 & 5) bridged by poses.txt
    // - Mid landing at z = 1.60 (x in [5.0, 6.4], y in [-0.7, 2.1])
    // - Upper corridor at z = 1.60 (x in [0, 5.0], y in [0.9, 2.1]) returning to a
    //   stacked Floor 2 slab directly above Floor 1 (x in [0, 2.2], y in [-0.7, 0.9], z = 1.60)
    let mut pts: Vec<[f32; 3]> = Vec::new();
    let mut add_rect = |x0: f32, x1: f32, y0: f32, y1: f32, z: f32| {
        let mut x = x0;
        while x <= x1 + 1e-4 {
            let mut y = y0;
            while y <= y1 + 1e-4 {
                pts.push([x, y, z]);
                y += 0.08;
            }
            x += 0.08;
        }
    };
    add_rect(0.0, 2.2, -0.7, 0.7, 0.0);
    // 10 stair steps (0.28 m tread, 0.16 m rise), intentionally omitting steps 4 & 5 as blind gap.
    for step in 0..10 {
        if step == 4 || step == 5 {
            continue;
        }
        let x0 = 2.2 + step as f32 * 0.28;
        let z = (step + 1) as f32 * 0.16;
        add_rect(x0, x0 + 0.26, -0.6, 0.6, z);
    }
    add_rect(5.0, 6.4, -0.7, 2.1, 1.60);
    add_rect(0.0, 5.0, 0.9, 2.1, 1.60);
    add_rect(0.0, 2.2, -0.7, 0.9, 1.60); // Floor 2 stacked directly above Floor 1
    // Enclosing stairwell side walls along the flight so the corridor width is bounded.
    let mut wx = 2.2_f32;
    while wx <= 5.0 + 1e-4 {
        let wz_base = ((wx - 2.2) / 2.8).clamp(0.0, 1.0) * 1.60;
        let mut dz = 0.0_f32;
        while dz <= 1.20 + 1e-4 {
            pts.push([wx, -0.72, wz_base + dz]);
            pts.push([wx, 0.72, wz_base + dz]);
            dz += 0.10;
        }
        wx += 0.10;
    }

    let mut pcd = format!(
        "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {}\nDATA ascii\n",
        pts.len(),
        pts.len()
    );
    for [x, y, z] in &pts {
        let _ = writeln!(pcd, "{x:.3} {y:.3} {z:.3}");
    }
    let map_path = tmp.join("map.pcd");
    std::fs::write(&map_path, pcd).unwrap();

    // Sibling poses.txt with stationary crouch->stand start (0.15 -> 0.45 m) that must be trimmed,
    // followed by a continuous walk across Floor 1 -> blind stair flight -> landing -> Floor 2.
    let mut poses = String::new();
    let mut idx = 0usize;
    let mut push_pose = |x: f64, y: f64, z: f64| {
        let _ = writeln!(poses, "{idx:06}.pcd {x:.3} {y:.3} {z:.3} 1 0 0 0");
        idx += 1;
    };
    push_pose(0.40, 0.0, 0.15); // stationary crouch frame
    push_pose(0.41, 0.0, 0.30); // standing up
    push_pose(0.42, 0.0, 0.45); // standing height (sensor_h = 0.45)
    for k in 0..=8 {
        push_pose(0.5 + k as f64 * 0.21, 0.0, 0.45);
    }
    for step in 0..10 {
        let x = 2.2 + (step as f64 + 0.5) * 0.28;
        let z = (step + 1) as f64 * 0.16 + 0.45;
        push_pose(x, 0.0, z);
    }
    push_pose(5.2, 0.0, 2.05);
    for k in 1..=6 {
        push_pose(5.6, k as f64 * 0.25, 2.05);
    }
    for k in 1..=12 {
        push_pose(5.6 - k as f64 * 0.40, 1.50, 2.05);
    }
    for k in 1..=6 {
        push_pose(0.80, 1.50 - k as f64 * 0.25, 2.05);
    }
    std::fs::write(tmp.join("poses.txt"), poses).unwrap();

    let id = crate::online::MapIdentity::new("stair_site", 1, "map");
    let mut cfg = crate::online::default_planner_config();
    cfg.support_height_m = 0.45;
    cfg.robot_radius = 0.25;
    cfg.max_step_height = 0.25;
    cfg.surface_closing_radius_m = 0.0; // Direct support + poses.txt only

    let report = crate::offline::compile_map_to_cache(&map_path, &id, &cfg, None, true)
        .expect("offline compile succeeds");
    assert!(!report.cache_hit);
    assert!(report.cache_path.is_file());
    assert!(report.trajectory_poses < idx, "stationary crouch frames must be trimmed");
    assert!(report.inferred_surfaces > 0, "trajectory must bridge blind stair treads");

    // Online session must hit the prebuilt cache without rebuilding from PCD and route
    // Floor 1 (0.6, 0.0, 0.45) -> stacked Floor 2 directly overhead (0.6, 0.0, 2.05).
    let session = crate::online::PlannerSession::new(Some(tmp.join(".nav")));
    let req = crate::online::PlanRequest {
        start: pt_pose(0.6, 0.0, 0.45),
        goal: pt_pose(0.6, 0.0, 2.05),
        options: cfg,
        temporary_overlay: crate::online::TemporaryOverlay::default(),
    };
    let res = session
        .run(&map_path, &id, &req, &[], || false)
        .expect("online plan succeeds");
    assert!(
        res.ok && res.reached_goal,
        "expected Floor 1 -> Floor 2 route (report={report:?}): {res:?}"
    );
    let stats = session.stats();
    assert_eq!(stats.map_load_count, 0, "must use offline prebuilt cache");
    assert_eq!(stats.cache_load_count, 1, "must record warm cache hit");

    let _ = std::fs::remove_dir_all(&tmp);
}

