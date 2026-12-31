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
fn sparse_nodes_preserve_same_column_surfaces() {
    let lower = SurfaceCell::new(0, 0, 0);
    let upper = SurfaceCell::new(0, 0, 2);
    let cells = [lower, upper, SurfaceCell::new(2, 0, 1)];
    let graph = edges::build_graph(
        &cells,
        GraphConfig {
            node_spacing_cells: 3,
            max_link_cells: 2,
            max_slope: 0.7,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        },
    );
    assert!(graph.nodes.iter().any(|node| node.cell == lower));
    assert!(graph.nodes.iter().any(|node| node.cell == upper));
    let route = graph_route(&graph, lower, upper).unwrap();
    assert_eq!(route.first(), Some(&lower));
    assert_eq!(route.last(), Some(&upper));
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
fn column_queries_preserve_layers_after_update() {
    let occupied = vec![
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(0, 0, 10),
        SurfaceCell::new(0, 0, 30),
        SurfaceCell::new(1, 0, 50),
    ];
    let mut state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig::default(),
        GraphConfig::default(),
    );
    for pass in 0..2 {
        let index = route_check::Index::new(&state);
        for x in -1..=2 {
            for z in -1..=52 {
                let surface = &state.artifact.surface;
                let expected = surface
                    .observed
                    .iter()
                    .chain(&surface.inferred)
                    .filter(|cell| cell.x == x && cell.y == 0 && cell.z <= z)
                    .map(|cell| cell.z)
                    .max();
                let found = index.surface_entries(x, 0).and_then(|entries| {
                    let end = entries.partition_point(|&(sz, _)| sz <= z);
                    end.checked_sub(1).map(|pos| entries[pos].0)
                });
                assert_eq!(found, expected);
            }
        }
        if pass == 0 {
            state
                .update_region(
                    RegionBounds::new(0, 0, 0, 0, 8, 14),
                    &[SurfaceCell::new(0, 0, 12)],
                    &[],
                )
                .unwrap();
        }
    }
}

#[test]
fn endpoint_attachment_adds_a_surface_lead_in() {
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
        ],
        edges: vec![Edge {
            a: 0,
            b: 1,
            cost: 1.0,
            corridor_offset: 0,
            corridor_len: 1,
        }],
        corridor_pool: vec![SurfaceCell::new(1, 0, 0)],
    };
    let route = graph_route_limited(
        &graph,
        SurfaceCell::new(0, 1, 0),
        SurfaceCell::new(2, 1, 0),
        Some(2),
        Some(100),
    )
    .expect("endpoint connectors");
    assert_eq!(route.first(), Some(&SurfaceCell::new(0, 1, 0)));
    assert_eq!(route.last(), Some(&SurfaceCell::new(2, 1, 0)));
    assert!(route.contains(&SurfaceCell::new(0, 0, 0)));
    assert!(route.contains(&SurfaceCell::new(2, 0, 0)));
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
fn endpoint_attachment_uses_graph_step_limits() {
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
    let config = GraphConfig {
        max_step_cells: 2,
        max_slope: 2.0,
        ..GraphConfig::default()
    };
    assert!(graph_route_limited_avoiding_with_config(
        &graph,
        SurfaceCell::new(0, 1, 0),
        SurfaceCell::new(2, 1, 2),
        Some(3),
        Some(100),
        &[],
        config,
    )
    .is_some());
    assert!(graph_route_limited_avoiding_with_config(
        &graph,
        SurfaceCell::new(0, 1, 0),
        SurfaceCell::new(2, 1, 2),
        Some(3),
        Some(100),
        &[],
        GraphConfig {
            max_step_cells: 1,
            max_slope: 2.0,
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
fn graph_respects_slope_with_a_longer_hop() {
    let cells = [
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(1, 0, 1),
        SurfaceCell::new(2, 0, 1),
    ];
    let graph_config = GraphConfig {
        node_spacing_cells: 1,
        max_link_cells: 1,
        max_slope: 0.5,
        horizontal_hop_cells: 2,
        ..GraphConfig::default()
    };
    let links = adjacency::build_adjacency(&cells, graph_config);
    assert!(links.neighbors(0).iter().all(|(index, _)| *index != 1));
    assert!(links.neighbors(0).iter().any(|(index, _)| *index == 2));
}

#[test]
fn graph_longer_hop_does_not_jump_a_wall_or_gap() {
    let cells = [SurfaceCell::new(0, 0, 0), SurfaceCell::new(2, 0, 0)];
    let graph_config = GraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 1,
        horizontal_hop_cells: 2,
        ..GraphConfig::default()
    };
    let links = adjacency::build_adjacency(&cells, graph_config);
    assert!(links.neighbors(0).is_empty());
    assert!(links.neighbors(1).is_empty());
}

#[test]
fn fills_a_small_bounded_hole_per_height() {
    let mut occupied = Vec::new();
    for y in 0..3 {
        for x in 0..3 {
            if x != 1 || y != 1 {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
    }
    let map = extract_surfaces(
        &occupied,
        SurfaceConfig {
            clearance_cells: 1,
            closing_passes: 1,
            ..SurfaceConfig::default()
        },
    );
    assert_eq!(map.inferred, vec![SurfaceCell::new(1, 1, 0)]);
}

#[test]
fn leaves_open_holes_unknown() {
    let occupied = [SurfaceCell::new(0, 0, 0), SurfaceCell::new(1, 0, 0)];
    let map = extract_surfaces(
        &occupied,
        SurfaceConfig {
            clearance_cells: 1,
            closing_passes: 1,
            ..SurfaceConfig::default()
        },
    );
    assert!(map.inferred.is_empty());
}

#[test]
fn closing_respects_known_free_and_headroom() {
    let mut occupied = Vec::new();
    for y in 0..3 {
        for x in 0..3 {
            if x != 1 || y != 1 {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
    }
    let known_free = [SurfaceCell::new(1, 1, 0)];
    let map = extract_surfaces_with_free(
        &occupied,
        &known_free,
        SurfaceConfig {
            clearance_cells: 1,
            closing_passes: 1,
            ..SurfaceConfig::default()
        },
    );
    assert!(map.inferred.is_empty());
    assert_eq!(map.observed.len(), occupied.len());

    occupied.push(SurfaceCell::new(1, 1, 1));
    let map = extract_surfaces(
        &occupied,
        SurfaceConfig {
            clearance_cells: 1,
            closing_passes: 1,
            ..SurfaceConfig::default()
        },
    );
    assert!(map.inferred.is_empty());
}

#[test]
fn respects_fractional_closing_radius() {
    let mut occupied = Vec::new();
    for y in 0..6 {
        for x in 0..6 {
            if x == 0 || x == 5 || y == 0 || y == 5 {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
    }
    let map = extract_surfaces(
        &occupied,
        SurfaceConfig {
            clearance_cells: 1,
            closing_radius_cells: 1.5,
            ..SurfaceConfig::default()
        },
    );
    assert!(map.inferred.contains(&SurfaceCell::new(1, 1, 0)));
}

#[test]
fn builds_sparse_nodes_and_deduplicated_edges() {
    let cells = [
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(1, 0, 0),
        SurfaceCell::new(2, 0, 0),
        SurfaceCell::new(3, 0, 0),
    ];
    let graph = edges::build_graph(
        &cells,
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 4,
            ..GraphConfig::default()
        },
    );
    assert_eq!(graph.nodes.len(), 2);
    assert_eq!(graph.edges.len(), 1);
    assert!(graph.edges[0].corridor_len >= 2);
}

#[test]
fn corridors_follow_surface_predecessors() {
    let cells: Vec<_> = (0..12).map(|x| SurfaceCell::new(x, 0, 0)).collect();
    let graph = edges::build_graph(
        &cells,
        GraphConfig {
            node_spacing_cells: 3,
            max_link_cells: 1,
            ..GraphConfig::default()
        },
    );
    assert!(graph.nodes.len() >= 3);
    assert!(!graph.edges.is_empty());
    assert!(graph.edges.iter().any(|edge| edge.corridor_len > 2));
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

#[test]
fn planner_state_owns_source_and_artifact_together() {
    let occupied = (0..4)
        .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
        .collect::<Vec<_>>();
    let mut state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig::default(),
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 1,
            ..GraphConfig::default()
        },
    );
    let report = state
        .update_region(RegionBounds::new(1, 1, 1, 1, 0, 0), &[], &[])
        .unwrap();
    let expected = PlannerState::new(
        state.occupied().to_vec(),
        Vec::new(),
        state.surface_config,
        state.graph_config,
    );
    assert!(report.graph_rebuilt_globally);
    assert!(report.route_replan_required);
    assert_eq!(state.artifact, expected.artifact);
    let start = SurfaceCell::new(0, 0, 0);
    let goal = SurfaceCell::new(3, 2, 0);
    let route = graph_route(&state.artifact.graph, start, goal).unwrap();
    assert_eq!(
        route,
        graph_route(&expected.artifact.graph, start, goal).unwrap()
    );
    assert!(state
        .occupied()
        .iter()
        .all(|cell| *cell != SurfaceCell::new(1, 1, 0)));
    assert!(state
        .artifact()
        .surface
        .observed
        .contains(&SurfaceCell::new(0, 0, 0)));
}

#[test]
fn surface_and_cached_graph_artifacts_reject_source_updates() {
    let observed = vec![SurfaceCell::new(0, 0, 0), SurfaceCell::new(2, 0, 0)];
    let inferred = vec![SurfaceCell::new(1, 0, 0)];
    let config = GraphConfig::default();
    let surface = PlannerState::from_surface(observed.clone(), inferred.clone(), config);
    let restored =
        PlannerState::from_graph(observed, inferred, surface.artifact.graph.clone(), config);
    for mut state in [surface, restored] {
        let before = state.artifact.clone();
        assert!(state
            .update_region(RegionBounds::new(0, 0, 0, 0, 0, 0), &[], &[])
            .is_err());
        assert_eq!(state.artifact, before);
    }
}

#[test]
fn planner_state_builds_graph_from_surface_config() {
    let occupied = (0..12)
        .map(|x| SurfaceCell::new(x, 0, 0))
        .collect::<Vec<_>>();
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 1,
            closing_passes: 1,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 3,
            max_link_cells: 1,
            ..GraphConfig::default()
        },
    );
    assert!(state.artifact().graph.nodes.len() >= 3);
    assert!(!state.artifact().graph.edges.is_empty());
}

#[test]
fn update_tall_columns() {
    let mut occupied = (0..24)
        .flat_map(|x| (0..5).map(move |y| SurfaceCell::new(x, y, 0)))
        .collect::<Vec<_>>();
    occupied.extend((1..=100).map(|z| SurfaceCell::new(12, 2, z)));
    let surface_config = SurfaceConfig {
        clearance_cells: 8,
        ..SurfaceConfig::default()
    };
    for z in [1, 40, 99] {
        let mut state = PlannerState::new(
            occupied.clone(),
            Vec::new(),
            surface_config,
            GraphConfig::default(),
        );
        state.update_region(RegionBounds::new(12, 12, 2, 2, z, z), &[], &[]).unwrap();
        let full = PlannerState::new(
            state.occupied().to_vec(),
            Vec::new(),
            surface_config,
            GraphConfig::default(),
        );
        assert_eq!(
            state.artifact().surface,
            full.artifact().surface,
            "truncated wall at edit height {z}"
        );
    }
}

#[test]
fn update_closing_context() {
    let surface_config = SurfaceConfig {
        clearance_cells: 3,
        closing_passes: 2,
        ..SurfaceConfig::default()
    };
    let occupied = (0..24)
        .flat_map(|x| {
            (0..12).flat_map(move |y| {
                [0, 12].into_iter().filter_map(move |z| {
                    let hole = (10..=11).contains(&x) && (5..=6).contains(&y);
                    (!hole).then_some(SurfaceCell::new(x, y, z))
                })
            })
        })
        .collect::<Vec<_>>();
    let mut state =
        PlannerState::new(occupied, Vec::new(), surface_config, GraphConfig::default());
    for cell in [SurfaceCell::new(8, 4, 0), SurfaceCell::new(14, 7, 12)] {
        state.update_region(
            RegionBounds::new(cell.x, cell.x, cell.y, cell.y, cell.z, cell.z),
            &[],
            &[],
        ).unwrap();
        let full =
            extract_surfaces(state.occupied(), surface_config);
        assert_eq!(state.artifact().surface, full);
    }
}

#[test]
fn update_source_states() {
    let hole = SurfaceCell::new(4, 4, 0);
    let occupied = (0..9)
        .flat_map(|x| (0..9).map(move |y| SurfaceCell::new(x, y, 0)))
        .filter(|cell| *cell != hole)
        .collect::<Vec<_>>();
    let surface_config = SurfaceConfig {
        closing_passes: 1,
        ..SurfaceConfig::default()
    };
    let mut state =
        PlannerState::new(occupied, Vec::new(), surface_config, GraphConfig::default());
    let region = RegionBounds::new(4, 4, 4, 4, 0, 0);
    for (occupied, free) in [
        (vec![], vec![hole]),
        (vec![], vec![]),
        (vec![hole], vec![]),
        (vec![], vec![]),
    ] {
        state.update_region(region, &occupied, &free).unwrap();
        assert_eq!(state.occupied().contains(&hole), occupied.contains(&hole));
        let full =
            extract_surfaces(state.occupied(), surface_config);
        assert_eq!(state.artifact().surface, full);
    }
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

// Regression: when clear_min_z drops onto the static floor layer (e.g. grounded/crouched pose)
// with floor_z == i32::MIN, clearing must never erase the floor voxel itself.
#[test]
fn clear_observed_preserves_floor_voxel() {
    let mut occupied = Vec::new();
    for x in 0..=8 {
        for y in 0..=8 {
            occupied.push(SurfaceCell::new(x, y, -3));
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

    let cols: Vec<_> = (2..=6)
        .flat_map(|x| (2..=6).map(move |y| (x, y, i32::MIN, -3, 1)))
        .collect();
    let (cleared, report) = state
        .clear_observed_columns(&cols)
        .expect("floor-level clear");
    assert_eq!(cleared, 0, "static floor voxel must not be cleared");
    assert!(report.is_none());

    let q_cfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.20,
        body_height: 0.80,
        max_step: 0.25,
        max_slope: 0.0,
        z_tolerance: 0.40,
        max_snap_cells: 2,
        max_iterations: 20_000,
        smooth: 0,
    };
    let start = LtMlsPose {
        point: LtMlsPoint { x: 0.5, y: 0.8, z: -0.40 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let goal = LtMlsPose {
        point: LtMlsPoint { x: 1.3, y: 0.8, z: -0.40 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let route = state
        .query_ground(start, goal, q_cfg, &[], || false)
        .expect("floor remains routable");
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

// A 70 cm opening is passable but tight. When available, the second door has room to turn.
#[test]
fn smoothing_keeps_wide_door() {
    let mut cfg = session::default_planner_config();
    cfg.robot_radius = 0.31;
    cfg.body_offset_m = 0.17;
    cfg.body_clearance_below_m = 0.20;
    cfg.body_clearance_above_m = 0.40;
    cfg.support_height_m = 0.40;
    cfg.support_height_tolerance_m = 0.05;
    cfg.obstacle_clearance_radius_cells = 4;
    cfg.obstacle_clearance_weight = 3.0;
    let start = pt_pose(0.7, 0.05, 0.4);
    let goal = pt_pose(5.3, 0.05, 0.4);
    for wide in [false, true] {
        let mut cells = Vec::new();
        for x in 0_i32..=60 {
            for y in -15_i32..=32 {
                cells.push(SurfaceCell::new(x, y, -1));
                if (x - 30).abs() <= 2 && y.abs() > 3 && !(wide && (y - 16).abs() <= 7) {
                    cells.extend((0..10).map(|z| SurfaceCell::new(x, y, z)));
                }
            }
        }
        let (state, bounds) = planner_state_from_cells(cells, Vec::new(), &cfg, 0.10);
        let (route, _) =
            planner::plan_route(&state, &cfg, 0.10, bounds, start, goal, &[], &[], || false).unwrap();
        let crossing = route.windows(2).find_map(|pair| {
            let (a, b) = (pair[0].point, pair[1].point);
            (a.x <= 3.0 && b.x > 3.0).then(|| a.y + (b.y - a.y) * (3.0 - a.x) / (b.x - a.x))
        }).expect("the soft preference must leave a valid route through the wall");
        let door = if wide { 0.90..2.40 } else { -0.30..0.40 };
        assert!(door.contains(&crossing), "wide={wide}, route crossed at y={crossing:.3}");
    }
}

// Migrated from test_mls_backend::runMlsBackendChecks (wall clearance & exact multiples)
// and runSurfaceRepair (stacked floors, grazing free rays, narrow slots, exact headroom).
#[test]
fn surface_repair_and_headroom() {
    let mut cfg = session::default_planner_config();
    cfg.body_collision = 0;
    cfg.robot_radius = 0.25;
    cfg.body_offset_m = 0.40;
    assert_eq!(planner::derive_surface_and_graph_config(&cfg, 0.20).unwrap().1.wall_clearance_cells, 1);
    cfg.body_collision = 1;
    assert_eq!(planner::derive_surface_and_graph_config(&cfg, 0.20).unwrap().1.wall_clearance_cells, 1);
    cfg.robot_radius = 0.15;
    assert_eq!(planner::derive_surface_and_graph_config(&cfg, 0.20).unwrap().1.wall_clearance_cells, 0);

    // Stacked floors z = -1, 39 with a 3x3 hole around (0, 0).
    let mut occupied = Vec::new();
    for z in [-1_i32, 39] {
        for x in -20_i32..=20 {
            for y in -20_i32..=20 {
                if x.abs() > 1 || y.abs() > 1 {
                    occupied.push(SurfaceCell::new(x, y, z));
                }
            }
        }
    }
    let base_free = vec![SurfaceCell::new(-40, -40, -20), SurfaceCell::new(40, 40, 60)];
    let mut scfg = session::default_planner_config();
    scfg.body_collision = 1;
    scfg.robot_radius = 0.10;
    scfg.body_clearance_below_m = 0.10;
    scfg.body_clearance_above_m = 0.25;
    scfg.support_height_m = 0.35;
    scfg.support_height_tolerance_m = 0.05;
    scfg.direct_support_only = 0;
    scfg.surface_closing_radius_m = 0.0;

    let (raw, raw_b) = planner_state_from_cells(occupied.clone(), base_free.clone(), &scfg, 0.05);
    assert!(!raw.artifact().surface.inferred.contains(&SurfaceCell::new(0, 0, -1)));
    assert!(!planner::has_surface_support(&raw, &scfg, 0.05, raw_b, LtMlsPoint { x: 0.025, y: 0.025, z: 0.35 }));

    scfg.surface_closing_radius_m = 0.20;
    let (rep, rep_b) = planner_state_from_cells(occupied.clone(), base_free.clone(), &scfg, 0.05);
    assert!(rep.artifact().surface.inferred.contains(&SurfaceCell::new(0, 0, -1)));
    assert!(rep.artifact().surface.inferred.contains(&SurfaceCell::new(0, 0, 39)));
    assert!(!rep.artifact().surface.inferred.contains(&SurfaceCell::new(22, 0, -1)));
    assert!(planner::has_surface_support(&rep, &scfg, 0.05, rep_b, LtMlsPoint { x: 0.025, y: 0.025, z: 0.35 }));
    assert!(planner::has_surface_support(&rep, &scfg, 0.05, rep_b, LtMlsPoint { x: 0.025, y: 0.025, z: 2.35 }));
    assert!(!planner::has_surface_support(&rep, &scfg, 0.05, rep_b, LtMlsPoint { x: 0.025, y: 0.025, z: 1.35 }));

    // Grazing known_free ray in the hole must not block morphological closing.
    let mut grazing = base_free.clone();
    grazing.push(SurfaceCell::new(0, 0, -1));
    let (gr, gr_b) = planner_state_from_cells(occupied.clone(), grazing, &scfg, 0.05);
    assert!(gr.artifact().surface.inferred.contains(&SurfaceCell::new(0, 0, -1)));
    assert!(planner::has_surface_support(&gr, &scfg, 0.05, gr_b, LtMlsPoint { x: 0.025, y: 0.025, z: 0.35 }));

    // Headroom obstacle at z=6 blocks inferred surface repair.
    let mut obstructed = occupied.clone();
    obstructed.push(SurfaceCell::new(0, 0, 6));
    let (obs_st, _) = planner_state_from_cells(obstructed, base_free.clone(), &scfg, 0.05);
    assert!(!obs_st.artifact().surface.inferred.contains(&SurfaceCell::new(0, 0, -1)));

    // Exact multiple body_h = 0.55 at res = 0.05 -> 11 clearance cells: z=11 clear, z=10 blocked.
    let mut exact = scfg;
    exact.support_height_m = 0.35;
    exact.body_clearance_above_m = 0.20;
    exact.surface_closing_radius_m = 0.0;
    exact.direct_support_only = 1;
    let base_floor: Vec<_> = (-12..=12)
        .flat_map(|x| (-12..=12).map(move |y| SurfaceCell::new(x, y, -1)))
        .collect();
    let mut clear_ceil = base_floor.clone();
    clear_ceil.push(SurfaceCell::new(0, 0, 11));
    let (cs, cb) = planner_state_from_cells(clear_ceil, base_free.clone(), &exact, 0.05);
    assert!(planner::has_surface_support(&cs, &exact, 0.05, cb, LtMlsPoint { x: 0.025, y: 0.025, z: 0.35 }));
    let mut low_ceil = base_floor;
    low_ceil.push(SurfaceCell::new(0, 0, 10));
    let (ls, lb) = planner_state_from_cells(low_ceil, base_free, &exact, 0.05);
    assert!(!planner::has_surface_support(&ls, &exact, 0.05, lb, LtMlsPoint { x: 0.025, y: 0.025, z: 0.35 }));

    // 20 cm closing radius must not bridge an 85 cm gap.
    let gap: Vec<_> = (-20_i32..=20)
        .flat_map(|x| (-20_i32..=20).filter(move |_| x.abs() > 8).map(move |y| SurfaceCell::new(x, y, -1)))
        .collect();
    let (gs, _) = planner_state_from_cells(gap, Vec::new(), &scfg, 0.05);
    assert!(!gs.artifact().surface.inferred.contains(&SurfaceCell::new(0, 0, -1)));
}

// Migrated from test_mls_backend::runSurfaceRouteChecks (wall, gap, no-go, stairs, doorway crack).
#[test]
fn surface_routes_and_doorways() {
    let build_scene = |wall: bool, gap: bool, stairs: bool| -> Vec<SurfaceCell> {
        let mut occ = Vec::new();
        for x in -20_i32..20 {
            for y in -8_i32..8 {
                let floor = if stairs { ((x + 8) / 4).clamp(0, 6) - 1 } else { -1 };
                if !(gap && x == 0) {
                    occ.push(SurfaceCell::new(x, y, floor));
                }
                if wall && x == 0 {
                    for z in -1..20 {
                        occ.push(SurfaceCell::new(x, y, z));
                    }
                }
            }
        }
        occ
    };
    let mut cfg = session::default_planner_config();
    cfg.body_collision = 1;
    cfg.robot_radius = 0.32;
    cfg.body_clearance_below_m = 0.05;
    cfg.body_clearance_above_m = 0.35;
    cfg.support_height_m = 0.435;
    cfg.support_height_tolerance_m = 0.10;
    cfg.max_step_height = 0.45;
    cfg.max_slope = 0.70;
    cfg.ground_support = 1;
    cfg.direct_support_only = 1;
    cfg.surface_closing_radius_m = 0.0;

    let plan_scene = |occ: Vec<SurfaceCell>, a: LtMlsPose, b: LtMlsPose, nogo: &[LtMlsMetricRegion]| {
        let (st, bounds) = planner_state_from_cells(occ, Vec::new(), &cfg, 0.10);
        let (poses, _) = planner::plan_route(&st, &cfg, 0.10, bounds, a, b, nogo, &[], || false).unwrap();
        assert!(poses.iter().all(|p| planner::has_surface_support(&st, &cfg, 0.10, bounds, p.point)));
        poses
    };

    let floor = build_scene(false, false, false);
    let a = pt_pose(-0.85, 0.05, 0.385);
    let b = pt_pose(0.85, 0.05, 0.385);
    assert!(!plan_scene(floor.clone(), a, b, &[]).is_empty());
    assert!(plan_scene(build_scene(true, false, false), a, b, &[]).is_empty());
    assert!(plan_scene(build_scene(false, true, false), a, b, &[]).is_empty());

    let detour_box = [LtMlsMetricRegion {
        min: LtMlsPoint { x: -0.1, y: -0.1, z: 0.2 },
        max: LtMlsPoint { x: 0.1, y: 0.2, z: 0.6 },
    }];
    assert!(plan_scene(floor.clone(), a, b, &detour_box).len() > 2);
    let barrier = [LtMlsMetricRegion {
        min: LtMlsPoint { x: -0.1, y: -2.0, z: 0.2 },
        max: LtMlsPoint { x: 0.1, y: 2.0, z: 0.6 },
    }];
    assert!(plan_scene(floor.clone(), a, b, &barrier).is_empty());
    let upper = [LtMlsMetricRegion {
        min: LtMlsPoint { x: -0.1, y: -0.1, z: 2.0 },
        max: LtMlsPoint { x: 0.1, y: 0.2, z: 3.0 },
    }];
    assert!(!plan_scene(floor, a, b, &upper).is_empty());
    assert!(!plan_scene(build_scene(false, false, true), pt_pose(-1.15, 0.05, 0.385), pt_pose(1.05, 0.05, 0.785), &[]).is_empty());

    // Hard global wall clearance: 2-cell crack blocked, 3-cell doorway + inward snap pass.
    let opening = |y_min: i32, y_max: i32| -> Vec<SurfaceCell> {
        let mut occ = Vec::new();
        for x in 0..=14 {
            for y in 0..=8 {
                occ.push(SurfaceCell::new(x, y, -1));
                if x == 7 && (y < y_min || y > y_max) {
                    for z in 0..=4 {
                        occ.push(SurfaceCell::new(x, y, z));
                    }
                }
            }
        }
        occ
    };
    let mut ccfg = session::default_planner_config();
    ccfg.body_collision = 0;
    ccfg.robot_radius = 0.25;
    ccfg.body_clearance_below_m = 0.05;
    ccfg.body_clearance_above_m = 0.35;
    ccfg.support_height_m = 0.35;
    ccfg.support_height_tolerance_m = 0.05;
    ccfg.search_resolution_m = 0.20;
    ccfg.surface_closing_radius_m = 0.0;
    ccfg.direct_support_only = 1;
    ccfg.obstacle_clearance_weight = 0.0;
    ccfg.snap_search_radius_cells = 4;

    let plan_open = |world: Vec<SurfaceCell>, s: LtMlsPose, g: LtMlsPose| {
        let (st, bounds) = planner_state_from_cells(world, Vec::new(), &ccfg, 0.20);
        planner::plan_route(&st, &ccfg, 0.20, bounds, s, g, &[], &[], || false).unwrap().0
    };
    assert!(plan_open(opening(4, 5), pt_pose(0.5, 0.9, 0.35), pt_pose(2.5, 0.9, 0.35)).is_empty());
    assert!(!plan_open(opening(4, 6), pt_pose(0.5, 0.9, 0.35), pt_pose(2.5, 0.9, 0.35)).is_empty());
    assert!(!plan_open(opening(4, 6), pt_pose(0.1, 0.9, 0.35), pt_pose(2.9, 0.9, 0.35)).is_empty());
}

// Migrated from test_grid_and_geometry (missing-ground gap, L-shaped floor, layer isolation, steps).
#[test]
fn grid_geometry_and_steps() {
    let mut cfg = session::default_planner_config();
    cfg.body_collision = 0;
    cfg.surface_closing_radius_m = 0.0;
    cfg.search_resolution_m = 0.0;
    cfg.robot_radius = 0.32;
    cfg.body_clearance_below_m = 0.05;
    cfg.body_clearance_above_m = 0.35;
    cfg.support_height_m = 0.435;
    cfg.support_height_tolerance_m = 0.10;
    cfg.max_slope = 0.5773502691896257;
    cfg.ground_support = 1;
    cfg.direct_support_only = 1;
    cfg.snap_search_radius_cells = 24;
    cfg.obstacle_clearance_radius_cells = 0;

    // 1. Supported start must not attach across an 80 cm missing-ground gap.
    for gap in [true, false] {
        let mut cells = Vec::new();
        for x in -6..=35 {
            for y in -6..=6 {
                if !gap || x <= 5 || x >= 14 {
                    cells.push(SurfaceCell::new(x, y, 0));
                }
            }
        }
        let (st, bounds) = planner_state_from_cells(cells, Vec::new(), &cfg, 0.10);
        let start = pt_pose(0.05, 0.05, 0.535);
        let goal = pt_pose(2.25, 0.05, 0.535);
        assert!(planner::has_surface_support(&st, &cfg, 0.10, bounds, start.point));
        assert!(planner::has_surface_support(&st, &cfg, 0.10, bounds, goal.point));
        let (poses, _) = planner::plan_route(&st, &cfg, 0.10, bounds, start, goal, &[], &[], || false).unwrap();
        assert_eq!(poses.is_empty(), gap);
    }

    // 2. Route stays supported inside an L-shaped floor.
    let mut l_cells = Vec::new();
    for x in -10..=10 {
        for y in -10..=10 {
            if y <= 0 || x <= -3 {
                l_cells.push(SurfaceCell::new(x, y, 0));
            }
        }
    }
    let mut l_cfg = cfg;
    l_cfg.robot_radius = 0.01;
    l_cfg.body_clearance_below_m = 0.05;
    l_cfg.body_clearance_above_m = 0.05;
    l_cfg.support_height_m = 0.40;
    l_cfg.support_height_tolerance_m = 0.05;
    l_cfg.snap_search_radius_cells = 0;
    let (l_st, l_b) = planner_state_from_cells(l_cells, Vec::new(), &l_cfg, 0.10);
    let (l_path, _) = planner::plan_route(
        &l_st, &l_cfg, 0.10, l_b, pt_pose(0.45, -0.25, 0.50), pt_pose(-0.55, 0.65, 0.50), &[], &[], || false,
    ).unwrap();
    assert!(!l_path.is_empty());
    assert!(l_path.iter().all(|p| planner::has_surface_support(&l_st, &l_cfg, 0.10, l_b, p.point)));

    // 3. Temporary obstacle and no-go region preserve vertical layer isolation.
    let mut two_cfg = cfg;
    two_cfg.robot_radius = 0.155;
    two_cfg.support_height_m = 0.35;
    two_cfg.support_height_tolerance_m = 0.05;
    two_cfg.body_clearance_below_m = 0.10;
    two_cfg.body_clearance_above_m = 0.10;
    let bh = planner::body_height(&two_cfg, 0.05);
    let ext = LtMlsMetricRegion {
        min: LtMlsPoint { x: -0.075, y: -0.075, z: 0.0 },
        max: LtMlsPoint { x: 0.125, y: 0.125, z: 0.05 },
    };
    let low_pt = LtMlsPoint { x: 0.025, y: 0.025, z: 0.025 - two_cfg.support_height_m };
    let high_pt = LtMlsPoint { x: 0.025, y: 0.025, z: 1.025 - two_cfg.support_height_m };
    assert!(ground_query::region_blocks_segment(ext, low_pt, low_pt, two_cfg.robot_radius, bh));
    assert!(!ground_query::region_blocks_segment(ext, high_pt, high_pt, two_cfg.robot_radius, bh));
    let nogo = LtMlsMetricRegion {
        min: LtMlsPoint { x: -0.05, y: -0.05, z: -0.05 },
        max: LtMlsPoint { x: 0.05, y: 0.05, z: 0.10 },
    };
    assert!(ground_query::region_blocks_segment(
        nogo,
        LtMlsPoint { x: -0.2, y: 0.0, z: 0.025 - two_cfg.support_height_m },
        LtMlsPoint { x: 0.2, y: 0.0, z: 0.025 - two_cfg.support_height_m },
        0.155,
        bh,
    ));
    assert!(!ground_query::region_blocks_segment(
        nogo,
        LtMlsPoint { x: -0.2, y: 0.0, z: 1.025 - two_cfg.support_height_m },
        LtMlsPoint { x: 0.2, y: 0.0, z: 1.025 - two_cfg.support_height_m },
        0.155,
        bh,
    ));

    // 4. 20 cm step passes up/down at max_step=0.25, blocks on drop/gap/wall or max_step=0.15.
    let step_map = |drop_gap: bool, unknown_gap: bool, wall: bool| -> Vec<SurfaceCell> {
        let mut cells = Vec::new();
        for x in -16..=16 {
            for y in -8..=8 {
                let missing = (-1..=1).contains(&x);
                if unknown_gap && missing {
                    continue;
                }
                let floor = if drop_gap && missing { -15 } else if x < 0 { -7 } else { -3 };
                cells.push(SurfaceCell::new(x, y, floor));
                if wall && x == 0 {
                    for z in -2..=9 {
                        cells.push(SurfaceCell::new(x, y, z));
                    }
                }
            }
        }
        cells
    };
    let mut step_cfg = two_cfg;
    step_cfg.max_step_height = 0.25;
    step_cfg.max_slope = 0.0;
    step_cfg.snap_search_radius_cells = 0;
    step_cfg.max_iterations = 5000;
    let (st, bounds) = planner_state_from_cells(step_map(false, false, false), Vec::new(), &step_cfg, 0.05);
    let lower = pt_pose(-0.225, 0.025, 0.05);
    let upper = pt_pose(0.225, 0.025, 0.25);
    for (s, g) in [(lower, upper), (upper, lower)] {
        let (path, meta) = planner::plan_route(&st, &step_cfg, 0.05, bounds, s, g, &[], &[], || false).unwrap();
        assert!(!path.is_empty() && meta.used_surface_graph != 0);
        assert!(path.windows(2).all(|w| planner::metric_connection_within_limits(&st, &step_cfg, 0.05, w[0].point, w[1].point)));
    }
    for blocked in [step_map(true, false, false), step_map(false, true, false), step_map(false, false, true)] {
        let (bs, bb) = planner_state_from_cells(blocked, Vec::new(), &step_cfg, 0.05);
        assert!(planner::plan_route(&bs, &step_cfg, 0.05, bb, lower, upper, &[], &[], || false).unwrap().0.is_empty());
    }
    step_cfg.max_step_height = 0.15;
    let (ls, lb) = planner_state_from_cells(step_map(false, false, false), Vec::new(), &step_cfg, 0.05);
    assert!(planner::plan_route(&ls, &step_cfg, 0.05, lb, lower, upper, &[], &[], || false).unwrap().0.is_empty());
}

// Migrated from test_grid_and_geometry (PCD snapped bounds, IEEE high_z/low_z/negative bounds slice).
// Verifies solid body-height pillars set cardinal wall=0 while keeping diagonal & doorway wall >= 1.
#[test]
fn solid_pillar_wall_clearance() {
    let mut occupied = Vec::new();
    for x in -4_i32..=12 {
        for y in -4_i32..=4 {
            let is_pillar = x == 0 && y == 0;
            let is_door_wall = x == 8 && y.abs() > 1;
            if is_pillar || is_door_wall {
                for z in 1..=3 {
                    occupied.push(SurfaceCell::new(x, y, z));
                }
            } else {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 2,
            wall_clearance_cells: 1,
            wall_buffer_cells: 2,
            ..GraphConfig::default()
        },
    );
    let qs = state.query_surface.get().expect("query_surface initialized");
    for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
        assert_eq!(
            qs.wall_dist(SurfaceCell::new(dx, dy, 0)),
            Some(0.0),
            "cardinal floor neighbor ({dx}, {dy}) of solid pillar must have wall=0"
        );
    }
    let expected_diag = std::f32::consts::FRAC_1_SQRT_2 - 0.5;
    for (dx, dy) in [(1, 1), (1, -1), (-1, 1), (-1, -1)] {
        let wall = qs.wall_dist(SurfaceCell::new(dx, dy, 0)).unwrap_or(0.0);
        assert!(
            (wall - expected_diag).abs() < 1e-4,
            "diagonal floor neighbor ({dx}, {dy}) of isolated pillar must carry exact corner seed {expected_diag}, got {wall}"
        );
    }
    let door_wall = qs.wall_dist(SurfaceCell::new(8, 0, 0)).unwrap_or(0.0);
    assert!(
        door_wall >= 1.0,
        "3-cell doorway center must keep wall >= 1.0, got {door_wall}"
    );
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

// Verifies Thunder V4 geometry (radius 0.31, offset 0.17) clears a 1.0 m doorway and tight live edge.
#[test]
fn thunder_doorway_plan_route() {
    let mut occupied = Vec::new();
    for x in -6_i32..=6 {
        for y in -4_i32..=4 {
            if x == 0 && y.abs() > 2 {
                for z in 1..=3 {
                    occupied.push(SurfaceCell::new(x, y, z));
                }
            } else {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
    }
    let mut cfg = session::default_planner_config();
    cfg.body_collision = 0;
    cfg.robot_radius = 0.31;
    cfg.body_offset_m = 0.17;
    cfg.support_height_m = 0.35;
    cfg.body_clearance_above_m = 0.35;
    cfg.body_clearance_below_m = 0.05;

    let (state, bounds) = planner_state_from_cells(occupied, Vec::new(), &cfg, 0.20);
    let ext = [planner::LtMlsExternalBlockedRegion {
        center: LtMlsPoint { x: 0.10, y: 0.55, z: 0.45 },
        radius_xy_m: 0.10,
        min_z: 0.25,
        max_z: 0.85,
    }];
    let (route, meta) = planner::plan_route(
        &state,
        &cfg,
        0.20,
        bounds,
        pt_pose(-0.90, 0.10, 0.55),
        pt_pose(0.90, 0.10, 0.55),
        &[],
        &ext,
        || false,
    )
    .expect("plan_route succeeds");
    assert_eq!(meta.outcome, planner::LT_MLS_OUTCOME_FOUND, "doorway route must succeed");
    assert!(route.len() >= 2);
}

// Verifies incremental wall patching on a large floor matches a full rebuild within the
// clearance+buffer band across both obstacle insertion and removal while keeping adjacency lazy.
#[test]
fn wall_patch_matches_full_rebuild() {
    let mut occupied = Vec::new();
    for x in 0..80 {
        for y in 0..80 {
            occupied.push(SurfaceCell::new(x, y, 0));
        }
    }
    let scfg = SurfaceConfig {
        clearance_cells: 3,
        ..SurfaceConfig::default()
    };
    let gcfg = GraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 2,
        wall_clearance_cells: 2,
        wall_buffer_cells: 2,
        wall_buffer_weight: 0.5,
        max_step_cells: 2,
        horizontal_hop_cells: 2,
        ..GraphConfig::default()
    };
    let mut state = PlannerState::new(occupied, Vec::new(), scfg, gcfg);
    // Insert a 2x2 pillar in the center, then remove part of it via two consecutive updates.
    let reg = RegionBounds::new(40, 41, 40, 41, 0, 3);
    let mut pillar = Vec::new();
    for x in 40..=41 {
        for y in 40..=41 {
            for z in 0..=3 {
                pillar.push(SurfaceCell::new(x, y, z));
            }
        }
    }
    state.update_region(reg, &pillar, &[]).expect("insert pillar");
    let qcfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.25,
        body_height: 0.60,
        ..LtMlsGroundConfig::default()
    };
    let _ = state
        .query_ground(
            pt_pose(2.0, 2.0, 0.20),
            pt_pose(14.0, 14.0, 0.20),
            qcfg,
            &[],
            || false,
        )
        .expect("route around inserted pillar");
    let qs_after_add = state.query_surface.get().expect("rebuilt surface");
    let full_after_add = PlannerState::new(state.occupied().to_vec(), Vec::new(), scfg, gcfg);
    let qs_full_add = full_after_add.query_surface.get().unwrap();
    let band = (gcfg.wall_clearance_cells + gcfg.wall_buffer_cells) as f32;
    for x in 0..80 {
        for y in 0..80 {
            let c = SurfaceCell::new(x, y, 0);
            let got = qs_after_add.wall_dist(c);
            let exp = qs_full_add.wall_dist(c);
            assert_eq!(got.is_some(), exp.is_some(), "surface presence mismatch at {c:?}");
            if let (Some(g), Some(e)) = (got, exp) {
                if e <= band + 1e-3 || g <= band + 1e-3 {
                    assert!(
                        (g - e).abs() < 1e-4,
                        "wall distance mismatch at {c:?}: patched={g}, full={e}"
                    );
                }
            }
        }
    }
    // Remove pillar and verify wall distances clear back to match a fresh rebuild.
    let floor_only = vec![
        SurfaceCell::new(40, 40, 0),
        SurfaceCell::new(40, 41, 0),
        SurfaceCell::new(41, 40, 0),
        SurfaceCell::new(41, 41, 0),
    ];
    state
        .update_region(reg, &floor_only, &[])
        .expect("remove pillar");
    let _ = state
        .query_ground(
            pt_pose(2.0, 2.0, 0.20),
            pt_pose(14.0, 14.0, 0.20),
            qcfg,
            &[],
            || false,
        )
        .expect("route after removing pillar");
    let qs_after_rm = state.query_surface.get().expect("rebuilt surface");
    let full_after_rm = PlannerState::new(state.occupied().to_vec(), Vec::new(), scfg, gcfg);
    let qs_full_rm = full_after_rm.query_surface.get().unwrap();
    for x in 0..80 {
        for y in 0..80 {
            let c = SurfaceCell::new(x, y, 0);
            if let (Some(g), Some(e)) = (qs_after_rm.wall_dist(c), qs_full_rm.wall_dist(c)) {
                if e <= band + 1e-3 || g <= band + 1e-3 {
                    assert!(
                        (g - e).abs() < 1e-4,
                        "wall distance mismatch after removal at {c:?}: patched={g}, full={e}"
                    );
                }
            }
        }
    }
}

// Verifies overlapping XY updates on two separate floors keep 1F dirty/overlay wall distances exact.
#[test]
fn wall_patch_multistory_xy_overlap() {
    let mut occupied = Vec::new();
    for x in 0..80 {
        for y in 0..80 {
            occupied.push(SurfaceCell::new(x, y, 0));
            occupied.push(SurfaceCell::new(x, y, 15));
        }
    }
    // Initial 2x2 pillar on 1F plus a permanent wall nearby so wall distances are finite.
    for x in 40..=41 {
        for y in 40..=41 {
            for z in 1..=3 {
                occupied.push(SurfaceCell::new(x, y, z));
            }
        }
    }
    for y in 36..=45 {
        for z in 1..=3 {
            occupied.push(SurfaceCell::new(43, y, z));
        }
    }
    let scfg = SurfaceConfig {
        clearance_cells: 3,
        ..SurfaceConfig::default()
    };
    let gcfg = GraphConfig {
        node_spacing_cells: 1,
        max_link_cells: 2,
        wall_clearance_cells: 1,
        wall_buffer_cells: 2,
        wall_buffer_weight: 0.5,
        max_slope: 0.7,
        max_step_cells: 2,
        horizontal_hop_cells: 2,
        ..GraphConfig::default()
    };
    let mut state = PlannerState::new(occupied, Vec::new(), scfg, gcfg);
    let qcfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.31,
        body_height: 0.60,
        ..LtMlsGroundConfig::default()
    };
    let _ = state
        .query_ground(
            pt_pose(2.0, 2.0, 0.20),
            pt_pose(14.0, 14.0, 0.20),
            qcfg,
            &[],
            || false,
        )
        .expect("initial 1F route");

    // 1) Clear the 1F pillar (adds new 1F floor cells into overlay and marks 1F dirty).
    let reg_1f = RegionBounds::new(40, 41, 40, 41, 0, 3);
    let floor_1f = vec![
        SurfaceCell::new(40, 40, 0),
        SurfaceCell::new(40, 41, 0),
        SurfaceCell::new(41, 40, 0),
        SurfaceCell::new(41, 41, 0),
    ];
    state.update_region(reg_1f, &floor_1f, &[]).expect("clear 1F pillar");

    // 2) Add a wider obstacle directly above on 2F whose XY graph_window encloses 1F's wall_pad.
    let reg_2f = RegionBounds::new(38, 43, 38, 43, 15, 18);
    let mut block_2f = Vec::new();
    for x in 38..=43 {
        for y in 38..=43 {
            for z in 15..=18 {
                block_2f.push(SurfaceCell::new(x, y, z));
            }
        }
    }
    state.update_region(reg_2f, &block_2f, &[]).expect("add 2F block");

    let _ = state
        .query_ground(
            pt_pose(2.0, 2.0, 0.20),
            pt_pose(14.0, 14.0, 0.20),
            qcfg,
            &[],
            || false,
        )
        .expect("post-update 1F route");
    let qs_patched = state.query_surface.get().expect("rebuilt query surface");
    let full = PlannerState::new(state.occupied().to_vec(), Vec::new(), scfg, gcfg);
    let qs_full = full.query_surface.get().expect("full query surface");
    let band = (gcfg.wall_clearance_cells + gcfg.wall_buffer_cells) as f32;
    for z in [0, 15] {
        for x in 30..=52 {
            for y in 30..=52 {
                let c = SurfaceCell::new(x, y, z);
                let got = qs_patched.wall_dist(c);
                let exp = qs_full.wall_dist(c);
                assert_eq!(got.is_some(), exp.is_some(), "presence mismatch at {c:?}");
                if let (Some(g), Some(e)) = (got, exp) {
                    if e <= band + 1e-3 || g <= band + 1e-3 || !g.is_finite() {
                        assert!(
                            (g - e).abs() < 1e-4,
                            "wall distance mismatch at {c:?}: patched={g}, full={e}"
                        );
                    }
                }
            }
        }
    }
}

// Verifies clearing an obstacle on a staircase updates adjacent lower/upper treads identically to a full rebuild.
#[test]
fn wall_patch_stairs_clear_parity() {
    let mut occupied = Vec::new();
    // Large flat surrounding deck so incremental patch stays well below the 50% full-rebuild cutoff.
    for x in 0..80 {
        for y in 0..80 {
            if !(20..=35).contains(&x) || !(35..=44).contains(&y) {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
    }
    // 16-step staircase rising +1 cell Z per +1 cell X across x=20..=35, y=35..=44.
    for x in 20..=35 {
        let z = x - 20;
        for y in 35..=44 {
            occupied.push(SurfaceCell::new(x, y, z));
        }
    }
    // Initial obstacle sitting across mid-stair tread x=28 (z=8, obstacle voxels z=9..=11).
    for y in 38..=41 {
        for z in 9..=11 {
            occupied.push(SurfaceCell::new(28, y, z));
        }
    }
    let scfg = SurfaceConfig {
        clearance_cells: 3,
        ..SurfaceConfig::default()
    };
    let gcfg = GraphConfig {
        node_spacing_cells: 1,
        max_link_cells: 2,
        wall_clearance_cells: 1,
        wall_buffer_cells: 2,
        wall_buffer_weight: 0.5,
        max_slope: 1.1,
        max_step_cells: 2,
        horizontal_hop_cells: 2,
        ..GraphConfig::default()
    };
    let mut state = PlannerState::new(occupied, Vec::new(), scfg, gcfg);
    let qcfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.31,
        body_height: 0.60,
        max_slope: 1.1,
        max_step: 0.40,
        ..LtMlsGroundConfig::default()
    };
    let _ = state
        .query_ground(
            pt_pose(2.0, 2.0, 0.20),
            pt_pose(14.0, 14.0, 0.20),
            qcfg,
            &[],
            || false,
        )
        .expect("initial query");

    // Clear obstacle voxels above tread x=28 (z=8).
    let clear_reg = RegionBounds::new(28, 28, 38, 41, 8, 11);
    let tread_only: Vec<SurfaceCell> = (38..=41).map(|y| SurfaceCell::new(28, y, 8)).collect();
    state
        .update_region(clear_reg, &tread_only, &[])
        .expect("clear stair obstacle");

    let _ = state
        .query_ground(
            pt_pose(2.0, 2.0, 0.20),
            pt_pose(14.0, 14.0, 0.20),
            qcfg,
            &[],
            || false,
        )
        .expect("post-clear query");
    let qs_patched = state.query_surface.get().expect("rebuilt surface");
    let full = PlannerState::new(state.occupied().to_vec(), Vec::new(), scfg, gcfg);
    let qs_full = full.query_surface.get().expect("full surface");
    let band = (gcfg.wall_clearance_cells + gcfg.wall_buffer_cells) as f32;
    for x in 20..=35 {
        let z = x - 20;
        for y in 35..=44 {
            let c = SurfaceCell::new(x, y, z);
            let got = qs_patched.wall_dist(c);
            let exp = qs_full.wall_dist(c);
            assert_eq!(got.is_some(), exp.is_some(), "presence mismatch at {c:?}");
            if let (Some(g), Some(e)) = (got, exp) {
                if e <= band + 1e-3 || g <= band + 1e-3 || !g.is_finite() {
                    assert!(
                        (g - e).abs() < 1e-4,
                        "stair wall distance mismatch at {c:?}: patched={g}, full={e}"
                    );
                }
            }
        }
    }
}

// Bounded interior `update_region` patches both `query_surface` and `geometry_index`
// in-place so the immediate post-update query runs with zero cold cache rebuild.
#[test]
fn update_region_keeps_caches_hot() {
    let scfg = SurfaceConfig {
        clearance_cells: 3,
        closing_passes: 0,
        closing_radius_cells: 0.0,
    };
    let gcfg = GraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 3,
        wall_clearance_cells: 0,
        wall_buffer_cells: 2,
        wall_buffer_weight: 0.5,
        step_penalty_weight: 0.0,
        max_slope: 0.0,
        max_step_cells: 2,
        horizontal_hop_cells: 1,
    };
    let mut occ = Vec::new();
    for x in 0..60 {
        for y in 0..60 {
            occ.push(SurfaceCell::new(x, y, 0));
        }
    }
    let mut state = PlannerState::new(occ, Vec::new(), scfg, gcfg);
    assert!(state.query_surface.get().is_some());
    assert!(state.geometry_index.get().is_some());

    let reg = RegionBounds::new(28, 30, 28, 30, 0, 4);
    let mut pillar = Vec::new();
    for x in 28..=30 {
        for y in 28..=30 {
            for z in 0..=4 {
                pillar.push(SurfaceCell::new(x, y, z));
            }
        }
    }
    let rep = state.update_region(reg, &pillar, &[]).expect("add pillar");
    assert!(rep.graph_rebuilt_globally);
    assert!(
        state.query_surface.get().is_some(),
        "query_surface must remain eagerly populated after update_region"
    );
    assert!(
        state.geometry_index.get().is_some(),
        "geometry_index must remain eagerly populated after update_region"
    );
    let idx = state.geometry_index.get().unwrap();
    assert_eq!(idx.occupied_levels(29, 29), Some(&[0, 1, 2, 3, 4][..]));

    // Clear pillar back to floor and confirm occupied & surface caches stay hot and exact.
    let mut floor = Vec::new();
    for x in 28..=30 {
        for y in 28..=30 {
            floor.push(SurfaceCell::new(x, y, 0));
        }
    }
    let rep2 = state.update_region(reg, &floor, &[]).expect("clear pillar");
    assert!(rep2.graph_rebuilt_globally);
    assert!(state.query_surface.get().is_some());
    assert!(state.geometry_index.get().is_some());
    assert_eq!(
        state.geometry_index.get().unwrap().occupied_levels(29, 29),
        Some(&[0][..])
    );
}

// Sealing a narrow corridor splits one connected component into two, and clearing it
// re-merges both components; incremental `CsrNodeLinks` + perimeter-BFS must match exact reachability.
#[test]
fn incremental_patch_handles_split_and_remerge() {
    let scfg = SurfaceConfig {
        clearance_cells: 3,
        closing_passes: 0,
        closing_radius_cells: 0.0,
    };
    let gcfg = GraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 2,
        wall_clearance_cells: 0,
        wall_buffer_cells: 1,
        wall_buffer_weight: 0.5,
        step_penalty_weight: 0.0,
        max_slope: 0.0,
        max_step_cells: 2,
        horizontal_hop_cells: 1,
    };
    // Build a 40x8 corridor framed by solid side walls so blocking x=19..21 splits it completely.
    let mut occ = Vec::new();
    for x in 0..40 {
        for y in 0..8 {
            occ.push(SurfaceCell::new(x, y, 0));
            if y == 0 || y == 7 {
                for z in 1..=4 {
                    occ.push(SurfaceCell::new(x, y, z));
                }
            }
        }
    }
    let mut state = PlannerState::new(occ, Vec::new(), scfg, gcfg);
    let qcfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.15,
        body_height: 0.60,
        max_step: 0.40,
        max_slope: 0.70,
        z_tolerance: 0.40,
        max_snap_cells: 3,
        max_iterations: 100_000,
        smooth: 0,
    };
    let mk_pose = |x: f64, y: f64| LtMlsPose {
        point: LtMlsPoint { x, y, z: 0.20 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let start = mk_pose(0.7, 0.8);
    let goal = mk_pose(7.3, 0.8);
    assert!(state.query_ground(start, goal, qcfg, &[], || false).is_ok());

    // Seal the corridor across x=19..=21, y=1..=6 -> must split components and fail reachability.
    let reg = RegionBounds::new(19, 21, 1, 6, 0, 4);
    let mut seal = Vec::new();
    for x in 19..=21 {
        for y in 1..=6 {
            for z in 0..=4 {
                seal.push(SurfaceCell::new(x, y, z));
            }
        }
    }
    let _ = state.update_region(reg, &seal, &[]).expect("seal corridor");
    assert!(
        state.query_ground(start, goal, qcfg, &[], || false).is_err(),
        "sealed corridor must be unreachable after incremental component split"
    );

    // Clear the wall back to floor -> must re-merge components and restore reachability.
    let mut open = Vec::new();
    for x in 19..=21 {
        for y in 1..=6 {
            open.push(SurfaceCell::new(x, y, 0));
        }
    }
    let _ = state.update_region(reg, &open, &[]).expect("reopen corridor");
    assert!(
        state.query_ground(start, goal, qcfg, &[], || false).is_ok(),
        "reopened corridor must restore reachability after incremental component merge"
    );
}

// Sparse ColumnGrid (>4M bbox area, e.g. large mines/caves) must keep query_surface
// and geometry_index hot across local update_region edits without cold rebuilds.
#[test]
fn sparse_grid_patch_keeps_cache() {
    let scfg = SurfaceConfig {
        clearance_cells: 3,
        closing_passes: 0,
        closing_radius_cells: 0.0,
    };
    let gcfg = GraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 3,
        wall_clearance_cells: 0,
        wall_buffer_cells: 2,
        wall_buffer_weight: 0.5,
        step_penalty_weight: 0.0,
        max_slope: 0.70,
        max_step_cells: 2,
        horizontal_hop_cells: 2,
    };
    let mut occ = Vec::new();
    for x in 0..30 {
        for y in 0..8 {
            occ.push(SurfaceCell::new(x, y, 0));
            if y == 0 || y == 7 {
                for z in 1..=4 {
                    occ.push(SurfaceCell::new(x, y, z));
                }
            }
        }
    }
    // Distant anchor forces XY bbox area (5000 x 5000 = 25M) > MAX_DENSE_GRID_AREA (16M).
    occ.push(SurfaceCell::new(5000, 5000, 0));
    let mut state = PlannerState::new(occ, Vec::new(), scfg, gcfg);
    assert!(state.query_surface.get().is_some());
    assert!(state.geometry_index.get().is_some());

    let qcfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.15,
        body_height: 0.60,
        max_step: 0.40,
        max_slope: 0.70,
        z_tolerance: 0.40,
        max_snap_cells: 3,
        max_iterations: 100_000,
        smooth: 0,
    };
    let mk = |x: f64, y: f64| LtMlsPose {
        point: LtMlsPoint { x, y, z: 0.20 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let start = mk(0.7, 0.8);
    let goal = mk(5.3, 0.8);
    assert!(state.query_ground(start, goal, qcfg, &[], || false).is_ok());

    // Seal mid-corridor and verify caches stay warm in-place (no cold rebuild needed).
    let reg = RegionBounds::new(14, 16, 1, 6, 0, 4);
    let mut seal = Vec::new();
    for x in 14..=16 {
        for y in 1..=6 {
            for z in 0..=4 {
                seal.push(SurfaceCell::new(x, y, z));
            }
        }
    }
    let _ = state.update_region(reg, &seal, &[]).expect("seal sparse");
    assert!(state.query_surface.get().is_some(), "sparse query_surface must stay patched");
    assert!(state.geometry_index.get().is_some(), "sparse geometry_index must stay patched");
    assert!(state.query_ground(start, goal, qcfg, &[], || false).is_err());

    let mut open = Vec::new();
    for x in 14..=16 {
        for y in 1..=6 {
            open.push(SurfaceCell::new(x, y, 0));
        }
    }
    let _ = state.update_region(reg, &open, &[]).expect("reopen sparse");
    assert!(state.query_surface.get().is_some());
    assert!(state.query_ground(start, goal, qcfg, &[], || false).is_ok());
}

// Slack-bounded incremental ALT patching must preserve shortest-path optimality when a
// blocked doorway forces a detour and then reopens a shorter shortcut.
#[test]
fn slack_alt_matches_fresh_build() {
    let scfg = SurfaceConfig {
        clearance_cells: 3,
        closing_passes: 0,
        closing_radius_cells: 0.0,
    };
    let gcfg = GraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 3,
        wall_clearance_cells: 0,
        wall_buffer_cells: 1,
        wall_buffer_weight: 0.25,
        step_penalty_weight: 0.0,
        max_slope: 0.70,
        max_step_cells: 2,
        horizontal_hop_cells: 2,
    };
    let build_occ = |door_closed: bool| -> Vec<SurfaceCell> {
        let mut occ = Vec::new();
        for x in 0..60 {
            for y in 0..24 {
                occ.push(SurfaceCell::new(x, y, 0));
                let border = x == 0 || x == 59 || y == 0 || y == 23;
                let divider = x == 30 && y >= 7 && y <= 18;
                let door = door_closed && x == 30 && y >= 1 && y <= 6;
                if border || divider || door {
                    for z in 1..=4 {
                        occ.push(SurfaceCell::new(x, y, z));
                    }
                }
            }
        }
        occ
    };
    let route_len = |route: &[LtMlsPose]| -> f64 {
        route
            .windows(2)
            .map(|w| {
                let (a, b) = (w[0].point, w[1].point);
                (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z)
            })
            .sum()
    };
    let qcfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.15,
        body_height: 0.60,
        max_step: 0.40,
        max_slope: 0.70,
        z_tolerance: 0.40,
        max_snap_cells: 3,
        max_iterations: 200_000,
        smooth: 0,
    };
    let mk = |x: f64, y: f64| LtMlsPose {
        point: LtMlsPoint { x, y, z: 0.20 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let start = mk(1.0, 0.7);
    let goal = mk(10.8, 0.7);

    // Warm ALT on the initially open doorway.
    let mut state = PlannerState::new(build_occ(false), Vec::new(), scfg, gcfg);
    let init_route = state.query_ground(start, goal, qcfg, &[], || false).expect("open");
    let init_len = route_len(&init_route);

    // Close the doorway incrementally and compare against a fresh build.
    let reg = RegionBounds::new(29, 31, 1, 6, 0, 4);
    let mut wall = Vec::new();
    for x in 29..=31 {
        for y in 1..=6 {
            wall.push(SurfaceCell::new(x, y, 0));
            if x == 30 {
                for z in 1..=4 {
                    wall.push(SurfaceCell::new(x, y, z));
                }
            }
        }
    }
    let _ = state.update_region(reg, &wall, &[]).expect("close door");
    let detour_route = state.query_ground(start, goal, qcfg, &[], || false).expect("detour");
    let fresh_closed = PlannerState::new(build_occ(true), Vec::new(), scfg, gcfg);
    let fresh_detour = fresh_closed
        .query_ground(start, goal, qcfg, &[], || false)
        .expect("fresh detour");
    assert!(route_len(&detour_route) > init_len + 1.0, "closed door must force detour");
    assert!(
        (route_len(&detour_route) - route_len(&fresh_detour)).abs() <= 0.45,
        "patched detour len {:.3} diverged from fresh {:.3}",
        route_len(&detour_route),
        route_len(&fresh_detour)
    );

    // Reopen the doorway (creates a shorter shortcut across existing ALT potentials -> slack path).
    let mut floor = Vec::new();
    for x in 29..=31 {
        for y in 1..=6 {
            floor.push(SurfaceCell::new(x, y, 0));
        }
    }
    let _ = state.update_region(reg, &floor, &[]).expect("reopen door");
    let reopened = state.query_ground(start, goal, qcfg, &[], || false).expect("reopen");
    assert!(
        (route_len(&reopened) - init_len).abs() <= 0.45,
        "slack-patched ALT shortcut len {:.3} diverged from fresh open len {:.3}",
        route_len(&reopened),
        init_len
    );
}

// Multi-tread stairs inside robot_radius must pass smoothing chords and off-center snaps.
#[test]
fn stair_smoothing_clears_treads() {
    let scfg = SurfaceConfig {
        clearance_cells: 4,
        closing_passes: 0,
        closing_radius_cells: 0.0,
    };
    let gcfg = GraphConfig {
        node_spacing_cells: 1,
        max_link_cells: 1,
        wall_clearance_cells: 1,
        wall_buffer_cells: 2,
        wall_buffer_weight: 0.5,
        step_penalty_weight: 4.0,
        max_slope: 0.0,
        max_step_cells: 1,
        horizontal_hop_cells: 1,
    };
    let mut occ = Vec::new();
    for x in 0..=26 {
        let floor_z = if x <= 8 {
            0
        } else if x >= 16 {
            8
        } else {
            x - 8
        };
        for y in 0..=10 {
            for z in 0..=floor_z {
                occ.push(SurfaceCell::new(x, y, z));
            }
            if y == 0 || y == 10 {
                for dz in 1..=5 {
                    occ.push(SurfaceCell::new(x, y, floor_z + dz));
                }
            }
        }
    }
    let state = PlannerState::new(occ, Vec::new(), scfg, gcfg);
    let base_cfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.31,
        body_height: 0.74,
        max_step: 0.23,
        max_slope: 0.0,
        z_tolerance: 0.45,
        max_snap_cells: 4,
        max_iterations: 200_000,
        smooth: 0,
    };
    let smooth_cfg = LtMlsGroundConfig {
        smooth: 1,
        ..base_cfg
    };
    let route_len = |route: &[LtMlsPose]| -> f64 {
        route
            .windows(2)
            .map(|w| {
                let (a, b) = (w[0].point, w[1].point);
                (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z)
            })
            .sum()
    };
    // Diagonal start->goal across the wide 45 deg (1 cell/cell) staircase requires chord smoothing.
    let start = LtMlsPose {
        point: LtMlsPoint { x: 0.9, y: 0.7, z: 0.2 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let goal = LtMlsPose {
        point: LtMlsPoint { x: 4.5, y: 1.5, z: 1.8 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let raw = state
        .query_ground(start, goal, base_cfg, &[], || false)
        .expect("raw stair route");
    let smoothed = state
        .query_ground(start, goal, smooth_cfg, &[], || false)
        .expect("smoothed stair route");
    assert!(
        route_len(&smoothed) < route_len(&raw) - 0.05,
        "stair smoothing must shorten diagonal stair route: raw={:.3} smooth={:.3}",
        route_len(&raw),
        route_len(&smoothed)
    );
}

// A sheer 0.40 m box (2 cells above flat floor with no bridging step) stays blocked by
// prepared wall clearance and soft wall-buffer cost so string-pulling never clips the box.
#[test]
fn box_blocks_two_hop_disk() {
    let scfg = SurfaceConfig {
        clearance_cells: 4,
        closing_passes: 0,
        closing_radius_cells: 0.0,
    };
    let gcfg = GraphConfig {
        node_spacing_cells: 1,
        max_link_cells: 1,
        wall_clearance_cells: 1,
        wall_buffer_cells: 2,
        wall_buffer_weight: 0.5,
        step_penalty_weight: 4.0,
        max_slope: 0.0,
        max_step_cells: 1,
        horizontal_hop_cells: 1,
    };
    let mut occ = Vec::new();
    for x in 0..=20 {
        for y in 0..=12 {
            occ.push(SurfaceCell::new(x, y, 0));
            // Solid 0.40 m box at x in 9..=11, y in 5..=7 (top surface at z=2, no z=1 step).
            if (9..=11).contains(&x) && (5..=7).contains(&y) {
                occ.push(SurfaceCell::new(x, y, 1));
                occ.push(SurfaceCell::new(x, y, 2));
            }
        }
    }
    let state = PlannerState::new(occ, Vec::new(), scfg, gcfg);
    let qcfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.31,
        body_height: 0.74,
        max_step: 0.23,
        max_slope: 0.0,
        z_tolerance: 0.45,
        max_snap_cells: 4,
        max_iterations: 200_000,
        smooth: 1,
    };
    let start = LtMlsPose {
        point: LtMlsPoint { x: 0.9, y: 1.3, z: 0.2 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let goal = LtMlsPose {
        point: LtMlsPoint { x: 3.3, y: 1.3, z: 0.2 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let route = state
        .query_ground(start, goal, qcfg, &[], || false)
        .expect("route around 0.40 m box");
    // Box AABB is x in [1.80, 2.40], y in [1.00, 1.60]. Every point must stay clear of it.
    for pose in &route {
        let dx = (1.80 - pose.point.x).max(0.0).max(pose.point.x - 2.40);
        let dy = (1.00 - pose.point.y).max(0.0).max(pose.point.y - 1.60);
        let dist = dx.hypot(dy);
        assert!(
            dist >= 0.28,
            "smoothed route clipped 0.40 m sheer box at {:?} (dist={dist:.3} m)",
            pose.point
        );
    }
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

// Z-datum phase sweep (0.00..0.18 m) across 0.20..0.23 m risers must pass 100% at res=0.20.
#[test]
fn pcd_stair_z_phase_sweep() {
    let cfg = prod_planner_cfg(true);
    let res = 0.20;
    for rise in [0.20, 0.21, 0.22, 0.23] {
        for phase_cm in [0, 3, 6, 9, 12, 15, 18] {
            let z_off = phase_cm as f64 * 0.01;
            let (pts, sf, gf) = synth_stair_points(rise, 0.28, 10, 1.5, z_off, 0.0, 0.05, 0.0);
            let pcd = ascii_pcd_from_points(&pts);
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
                "rise={rise:.2} z_off={z_off:.2} failed: stage={}",
                meta.failure_stage
            );
            assert!(path.len() >= 2);
            assert!((path.last().unwrap().point.z - goal.point.z).abs() <= 0.25);
        }
    }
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

// Wall-adjacent and off-edge raw-PCD/body-Z goals snap cleanly while cross-floor Z is rejected.
#[test]
fn endpoint_z_snap_and_cross_floor() {
    let cfg = prod_planner_cfg(true);
    let res = 0.20;
    let (pts, sf, gf) = synth_stair_points(0.15, 0.30, 10, 2.0, 0.0, 0.0, 0.05, 0.0);
    let pcd = ascii_pcd_from_points(&pts);
    let state = build_pcd_state(&pcd, &cfg, res);
    let bounds = crate::planner::compute_metric_bounds(&state, &cfg, res);
    let sh = cfg.support_height_m;
    let start = LtMlsPose {
        point: LtMlsPoint { x: sf.0, y: sf.1, z: sf.2 + sh },
        yaw: 0.0,
        has_yaw: 0,
    };
    let ok_goals = [
        ("edge raw PCD Z", LtMlsPoint { x: gf.0, y: 1.45, z: gf.2 }),
        ("mid-stair wall raw Z", LtMlsPoint { x: 1.65, y: 0.85, z: 0.90 }),
        ("mid-stair wall body Z", LtMlsPoint { x: 1.65, y: 0.85, z: 0.90 + sh }),
        ("slightly off-edge body Z", LtMlsPoint { x: gf.0, y: 1.55, z: gf.2 + sh }),
    ];
    for (label, gp) in ok_goals {
        let goal = LtMlsPose { point: gp, yaw: 0.0, has_yaw: 0 };
        let (path, meta) =
            crate::planner::plan_route(&state, &cfg, res, bounds, start, goal, &[], &[], || false)
                .expect("plan_route");
        assert_eq!(
            meta.outcome,
            crate::planner::LT_MLS_OUTCOME_FOUND,
            "{label} must attach cleanly, got stage={}",
            meta.failure_stage
        );
        assert!(path.len() >= 2);
    }
    // Cross-floor Z (1F Z at 2F XY) must still be rejected.
    for bad_z in [0.0, sh] {
        let bad_goal = LtMlsPose {
            point: LtMlsPoint { x: gf.0, y: gf.1, z: bad_z },
            yaw: 0.0,
            has_yaw: 0,
        };
        let (_, meta) =
            crate::planner::plan_route(&state, &cfg, res, bounds, start, bad_goal, &[], &[], || false)
                .expect("plan_route");
        assert_eq!(
            meta.outcome,
            crate::planner::LT_MLS_OUTCOME_EXHAUSTED,
            "cross-floor z={bad_z} must be rejected"
        );
        assert_eq!(meta.endpoint_failure, crate::planner::LT_MLS_ENDPOINT_FAIL_GOAL_SNAP);
    }
}

// Negative motion-safety + v5 cache parity: 0.35 m and 0.40 m PCD boxes/curbs must never be
// climbed or clipped, goals atop a 0.40 m box must fail, and v5 cache preserves exact parity.
#[test]
fn pcd_high_box_rejected_and_cached() {
    let cfg = prod_planner_cfg(true);
    let res = 0.20;
    let sh = cfg.support_height_m;

    // A) Full-width 0.35 m and 0.40 m curbs across a corridor must block traversal.
    for curb_h in [0.35_f64, 0.40] {
        let mut pts = Vec::new();
        for ix in 0..=80 {
            let x = ix as f64 * 0.05;
            for iy in 0..=40 {
                let y = iy as f64 * 0.05;
                pts.push((x, y, 0.0));
                if (1.80..=2.20).contains(&x) {
                    for iz in 1..=8 {
                        let z = curb_h * iz as f64 / 8.0;
                        pts.push((x, y, z));
                    }
                }
            }
        }
        let state = build_pcd_state(&ascii_pcd_from_points(&pts), &cfg, res);
        let bounds = crate::planner::compute_metric_bounds(&state, &cfg, res);
        let start = LtMlsPose { point: LtMlsPoint { x: 0.8, y: 1.0, z: sh }, yaw: 0.0, has_yaw: 0 };
        let goal = LtMlsPose { point: LtMlsPoint { x: 3.2, y: 1.0, z: sh }, yaw: 0.0, has_yaw: 0 };
        let (_, meta) =
            crate::planner::plan_route(&state, &cfg, res, bounds, start, goal, &[], &[], || false)
                .expect("plan_route");
        assert_eq!(
            meta.outcome,
            crate::planner::LT_MLS_OUTCOME_EXHAUSTED,
            "full-width {curb_h:.2} m curb must not be climbed"
        );
    }

    // B) Mid-corridor 0.40 m PCD box [1.80, 2.40] x [1.00, 1.60]: must route around with clearance.
    let mut box_pts = Vec::new();
    for ix in 0..=84 {
        let x = ix as f64 * 0.05;
        for iy in 0..=52 {
            let y = iy as f64 * 0.05;
            box_pts.push((x, y, 0.0));
            if (1.80..=2.40).contains(&x) && (1.00..=1.60).contains(&y) {
                for iz in 1..=8 {
                    box_pts.push((x, y, 0.40 * iz as f64 / 8.0));
                }
            }
        }
    }
    let state = build_pcd_state(&ascii_pcd_from_points(&box_pts), &cfg, res);
    let bounds = crate::planner::compute_metric_bounds(&state, &cfg, res);
    let start = LtMlsPose { point: LtMlsPoint { x: 0.8, y: 1.3, z: sh }, yaw: 0.0, has_yaw: 0 };
    let goal = LtMlsPose { point: LtMlsPoint { x: 3.4, y: 1.3, z: sh }, yaw: 0.0, has_yaw: 0 };
    let (route, meta) =
        crate::planner::plan_route(&state, &cfg, res, bounds, start, goal, &[], &[], || false)
            .expect("detour plan");
    assert_eq!(meta.outcome, crate::planner::LT_MLS_OUTCOME_FOUND);
    for p in &route {
        let dx = (1.80 - p.point.x).max(0.0).max(p.point.x - 2.40);
        let dy = (1.00 - p.point.y).max(0.0).max(p.point.y - 1.60);
        let dist = dx.hypot(dy);
        assert!(
            dist >= 0.25,
            "route clipped 0.40 m PCD box at {:?} (dist={dist:.3} m)",
            p.point
        );
        assert!(
            (p.point.z - sh).abs() <= 0.05,
            "route climbed onto 0.40 m box: z={:.3}",
            p.point.z
        );
    }
    // Goal placed on top of the 0.40 m box must fail instead of snapping to the floor.
    let top_goal =
        LtMlsPose { point: LtMlsPoint { x: 2.10, y: 1.30, z: 0.40 + sh }, yaw: 0.0, has_yaw: 0 };
    let (_, top_meta) =
        crate::planner::plan_route(&state, &cfg, res, bounds, start, top_goal, &[], &[], || false)
            .expect("box top plan");
    assert_eq!(
        top_meta.outcome,
        crate::planner::LT_MLS_OUTCOME_EXHAUSTED,
        "goal atop 0.40 m box must be rejected"
    );

    // C) v5 cache round-trip preserves occupied_z, metric_step_limit_m, and exact route parity.
    let cache_path = std::env::temp_dir().join(format!(
        "lingtu_mls_v5_box_{}.bin",
        std::process::id()
    ));
    let profile = crate::session::preparation_profile(&cfg);
    let cmeta = crate::CacheMeta {
        map_id: "box_v5",
        content_epoch: 1,
        frame_id: "map",
        source_file_size: 42,
        source_mtime_ns: 99,
        profile: &profile,
        traj_present_tag: 0,
        traj_file_size: 0,
        traj_mtime_ns: 0,
        traj_prior_enabled: true,
        voxel_resolution_override_m: 0.0,
    };
    crate::cache::save_to_file(&state, 3, &cache_path, &cmeta).expect("save v5 cache");
    let (restored, rev) = crate::cache::load_from_file(&cache_path, &cmeta).expect("load v5 cache");
    let _ = std::fs::remove_file(&cache_path);
    assert_eq!(rev, 3);
    assert_eq!(restored.occupied_z, state.occupied_z);
    assert_eq!(restored.metric_step_limit_m, state.metric_step_limit_m);
    assert!(!restored.query_surface.get().unwrap().has_materialized_adjacency());
    let (r_route, r_meta) =
        crate::planner::plan_route(&restored, &cfg, res, bounds, start, goal, &[], &[], || false)
            .expect("cached detour");
    assert_eq!(r_meta.outcome, crate::planner::LT_MLS_OUTCOME_FOUND);
    assert_eq!(r_route.len(), route.len());
    let (_, r_top_meta) =
        crate::planner::plan_route(&restored, &cfg, res, bounds, start, top_goal, &[], &[], || false)
            .expect("cached box top");
    assert_eq!(r_top_meta.outcome, crate::planner::LT_MLS_OUTCOME_EXHAUSTED);
}

// Flat-floor voxel max_z jitter with max_slope enabled must not reject wall-adjacent hops.
#[test]
fn flat_jitter_with_slope_limit() {
    let res = 0.20;
    let mut cfg = prod_planner_cfg(false);
    cfg.max_slope = 0.577;
    let mut pts = Vec::new();
    for ix in 0..=20 {
        for iy in 0..=10 {
            let x = ix as f64 * 0.20 + 0.10;
            let y = iy as f64 * 0.20 + 0.10;
            // Alternate 0.00 m and -0.10 m within the same cz = -1 floor layer.
            let z = if (ix + iy) % 2 == 0 { -0.02 } else { -0.12 };
            pts.push((x, y, z));
        }
    }
    let state = build_pcd_state(&ascii_pcd_from_points(&pts), &cfg, res);
    let bounds = crate::planner::compute_metric_bounds(&state, &cfg, res);
    let start = LtMlsPose { point: LtMlsPoint { x: 0.45, y: 0.95, z: 0.0 }, yaw: 0.0, has_yaw: 0 };
    let goal = LtMlsPose { point: LtMlsPoint { x: 3.65, y: 0.95, z: 0.0 }, yaw: 0.0, has_yaw: 0 };
    let (route, meta) =
        crate::planner::plan_route(&state, &cfg, res, bounds, start, goal, &[], &[], || false)
            .expect("plan flat jitter");
    assert_eq!(meta.outcome, crate::planner::LT_MLS_OUTCOME_FOUND);
    assert!(route.len() >= 2);
}

// Incremental patch updates sparse_alt, interpolates inferred surface_z, and round-trips cache.
#[test]
fn patch_invalidates_and_saves() {
    let res = 0.20;
    let cfg = prod_planner_cfg(false);
    let mut pts = Vec::new();
    for ix in 0..=20 {
        for iy in 0..=10 {
            pts.push((ix as f64 * 0.20 + 0.10, iy as f64 * 0.20 + 0.10, -0.02));
        }
    }
    let mut state = build_pcd_state(&ascii_pcd_from_points(&pts), &cfg, res);
    let bounds = crate::planner::compute_metric_bounds(&state, &cfg, res);
    let start = LtMlsPose { point: LtMlsPoint { x: 0.45, y: 1.05, z: 0.0 }, yaw: 0.0, has_yaw: 0 };
    let goal = LtMlsPose { point: LtMlsPoint { x: 3.65, y: 1.05, z: 0.0 }, yaw: 0.0, has_yaw: 0 };
    let (_, m0) =
        crate::planner::plan_route(&state, &cfg, res, bounds, start, goal, &[], &[], || false)
            .expect("initial plan");
    assert_eq!(m0.outcome, crate::planner::LT_MLS_OUTCOME_FOUND);

    // Punch a 1-cell hole that closing fills as inferred, forcing a rebuild.
    let region = RegionBounds::new(10, 10, 5, 5, -2, 2);
    let rep = state.update_region(region, &[], &[]).expect("patch hole");
    assert!(rep.route_replan_required);
    let (route_p, mp) =
        crate::planner::plan_route(&state, &cfg, res, bounds, start, goal, &[], &[], || false)
            .expect("patched plan");
    assert_eq!(mp.outcome, crate::planner::LT_MLS_OUTCOME_FOUND);

    let qs = state.query_surface.get().expect("query surface");
    let hole_cell = SurfaceCell::new(10, 5, -1);
    if let Some(hz) = qs.surface_z_for_cell(hole_cell) {
        assert!((hz - (-0.02)).abs() < 0.03, "expected interpolated surface_z near -0.02, got {hz}");
    }

    let cache_path = std::env::temp_dir().join(format!("lingtu_mls_patch_{}.bin", std::process::id()));
    let profile = crate::session::preparation_profile(&cfg);
    let cmeta = crate::CacheMeta {
        map_id: "patch_rt",
        content_epoch: 2,
        frame_id: "map",
        source_file_size: 11,
        source_mtime_ns: 22,
        profile: &profile,
        traj_present_tag: 0,
        traj_file_size: 0,
        traj_mtime_ns: 0,
        traj_prior_enabled: true,
        voxel_resolution_override_m: 0.0,
    };
    crate::cache::save_to_file(&state, 4, &cache_path, &cmeta).expect("save patched cache");
    let (restored, rev) = crate::cache::load_from_file(&cache_path, &cmeta).expect("load patched cache");
    let _ = std::fs::remove_file(&cache_path);
    assert_eq!(rev, 4);
    let (r_route, rm) =
        crate::planner::plan_route(&restored, &cfg, res, bounds, start, goal, &[], &[], || false)
            .expect("reloaded plan");
    assert_eq!(rm.outcome, crate::planner::LT_MLS_OUTCOME_FOUND);
    assert_eq!(r_route.len(), route_p.len());
}

// P1-5: 0.09 m -> 0.31 m (0.22 m real step across cz=-1 -> cz=+1) must output real metric Z,
// not quantized 0.00 m -> 0.40 m (0.40 m phantom jump).
#[test]
fn metric_waypoint_z_no_phantom_jump() {
    let res = 0.20;
    let cfg = prod_planner_cfg(true);
    let sh = cfg.support_height_m;
    let mut pts = Vec::new();
    for ix in 0..=80 {
        let x = ix as f64 * 0.05;
        let z = if x < 2.0 { 0.09 } else { 0.31 };
        for iy in 0..=40 {
            let y = iy as f64 * 0.05;
            pts.push((x, y, z));
        }
    }
    let state = build_pcd_state(&ascii_pcd_from_points(&pts), &cfg, res);
    let bounds = crate::planner::compute_metric_bounds(&state, &cfg, res);

    // Unsmoothed ground query outputs real metric elevations (~0.09 -> ~0.31), never 0.00 -> 0.40.
    let gcfg = LtMlsGroundConfig {
        resolution: res,
        robot_radius: cfg.robot_radius,
        body_height: 0.70,
        max_step: cfg.max_step_height,
        max_slope: cfg.max_slope,
        z_tolerance: 0.75,
        max_snap_cells: 6,
        max_iterations: 50_000,
        smooth: 0,
    };
    let raw = state
        .query_ground(
            LtMlsPose { point: LtMlsPoint { x: 0.6, y: 1.0, z: 0.09 }, yaw: 0.0, has_yaw: 0 },
            LtMlsPose { point: LtMlsPoint { x: 3.4, y: 1.0, z: 0.31 }, yaw: 0.0, has_yaw: 0 },
            gcfg,
            &[],
            || false,
        )
        .expect("0.22 m metric step must be traversable");
    assert!((raw.first().unwrap().point.z - 0.09).abs() < 0.02);
    assert!((raw.last().unwrap().point.z - 0.31).abs() < 0.02);
    for w in raw.windows(2) {
        let dz = (w[1].point.z - w[0].point.z).abs();
        assert!(dz <= 0.235, "raw waypoint phantom jump dz={dz:.3} ({:?} -> {:?})", w[0].point, w[1].point);
    }

    // Smoothed lifted plan_route keeps exact metric elevation + support_height_m.
    let start = LtMlsPose { point: LtMlsPoint { x: 0.6, y: 1.0, z: 0.09 + sh }, yaw: 0.0, has_yaw: 0 };
    let goal = LtMlsPose { point: LtMlsPoint { x: 3.4, y: 1.0, z: 0.31 + sh }, yaw: 0.0, has_yaw: 0 };
    let (route, meta) =
        crate::planner::plan_route(&state, &cfg, res, bounds, start, goal, &[], &[], || false)
            .expect("plan_route");
    assert_eq!(meta.outcome, crate::planner::LT_MLS_OUTCOME_FOUND);
    assert!((route.first().unwrap().point.z - (0.09 + sh)).abs() < 0.02);
    assert!((route.last().unwrap().point.z - (0.31 + sh)).abs() < 0.02);
    for w in route.windows(2) {
        let dz = (w[1].point.z - w[0].point.z).abs();
        assert!(dz <= 0.235, "smoothed waypoint phantom jump dz={dz:.3} ({:?} -> {:?})", w[0].point, w[1].point);
    }
}

// P1-2: clear_observed preserves real metric floor_z (0.125 m vs 0.425 m curb stays rejected),
// and apply_incremental_patch refreshes surface_z when an inferred cell receives observed Z.
#[test]
fn clear_observed_keeps_metric_floor_z() {
    let cfg = prod_planner_cfg(true);
    let sh = cfg.support_height_m;
    let res = 0.20;
    let mut pts = Vec::new();
    for ix in 0..=80 {
        let x = ix as f64 * 0.05;
        for iy in 0..=40 {
            let y = iy as f64 * 0.05;
            if x < 1.6 {
                pts.push((x, y, 0.125));
            } else if x < 2.0 {
                // Transient obstacle occluded the static floor in [1.6, 2.0).
                for iz in 0..=8 {
                    pts.push((x, y, 0.40 + iz as f64 * 0.08));
                }
            } else {
                // 0.425 m curb: 0.425 - 0.125 = 0.300 m > 0.26 m limit (must stay rejected).
                pts.push((x, y, 0.425));
            }
        }
    }
    let pcd_path = std::env::temp_dir().join(format!(
        "lingtu_mls_p12_clear_{}.pcd",
        std::process::id()
    ));
    std::fs::write(&pcd_path, ascii_pcd_from_points(&pts)).expect("write temp pcd");
    let id = crate::session::MapIdentity {
        map_id: "p12_clear".to_string(),
        content_epoch: 1,
        frame_id: "map".to_string(),
    };
    let session = crate::session::PlannerSession::new(None);
    let mut req = crate::session::PlanRequest {
        start: LtMlsPose { point: LtMlsPoint { x: 0.6, y: 1.0, z: 0.125 + sh }, yaw: 0.0, has_yaw: 0 },
        goal: LtMlsPose { point: LtMlsPoint { x: 3.4, y: 1.0, z: 0.425 + sh }, yaw: 0.0, has_yaw: 0 },
        options: cfg,
        temporary_overlay: Default::default(),
    };
    let before = session.run(&pcd_path, &id, &req, &[], || false).expect("before plan");
    assert!(!before.ok, "blocked curb corridor must fail before clearing");

    let mut clear_cols = Vec::new();
    for ix in 8..=9 {
        for iy in 0..=10 {
            clear_cols.push(crate::session::ObservedClearColumn {
                x: ix as f64 * res + 0.5 * res,
                y: iy as f64 * res + 0.5 * res,
                floor_z: 0.125,
                clear_min_z: 0.35,
                clear_max_z: 1.15,
            });
        }
    }
    let cleared = session.clear_observed(&id.map_id, id.content_epoch, &clear_cols);
    assert!(cleared.applied && cleared.cleared_cells > 0);
    // Goal across the 0.300 m curb must still be rejected (floor kept 0.125 m, not quantized 0.200 m).
    let after = session.run(&pcd_path, &id, &req, &[], || false).expect("after curb plan");
    assert!(!after.ok, "0.300 m curb must remain rejected after clear_observed");
    // Cleared 0.125 m region itself must now be reachable.
    req.goal.point = LtMlsPoint { x: 1.70, y: 1.0, z: 0.125 + sh };
    let cleared_ok = session.run(&pcd_path, &id, &req, &[], || false).expect("cleared floor plan");
    assert!(cleared_ok.ok, "cleared floor must be reachable");
    let _ = std::fs::remove_file(&pcd_path);

    // Part B: existing inferred surface cell transitioning to observed updates surface_z in-place.
    let mut hole_pts = Vec::new();
    for ix in 0..=20 {
        for iy in 0..=10 {
            if ix == 10 && iy == 5 {
                continue;
            }
            hole_pts.push((ix as f64 * res + 0.10, iy as f64 * res + 0.10, 0.18));
        }
    }
    let mut state = build_pcd_state(&ascii_pcd_from_points(&hole_pts), &prod_planner_cfg(false), res);
    let hole = SurfaceCell::new(10, 5, 0);
    let before_z = state.query_surface.get().unwrap().surface_z_for_cell(hole).expect("inferred cell");
    assert!((before_z - 0.18).abs() < 0.02);
    let rep = state
        .update_region_with_z(
            RegionBounds::new(10, 10, 5, 5, 0, 0),
            &[hole],
            Some(&[0.115_f32]),
            &[],
        )
        .expect("refresh inferred cell");
    assert!(rep.route_replan_required);
    let after_z = state
        .query_surface()
        .surface_z_for_cell(hole)
        .expect("observed cell");
    assert!((after_z - 0.115).abs() < 1e-4, "expected refreshed observed z=0.115, got {after_z}");
}

// P1-3: unsupported lower-floor clicks must never snap upward +0.40 m onto a raised platform,
// and PlannerSession::run reached_goal must enforce terminal_goal_z_tolerance_m.
#[test]
fn off_surface_rejects_upward_platform() {
    let cfg = prod_planner_cfg(true);
    let sh = cfg.support_height_m;
    let res = 0.20;
    let mut pts = Vec::new();
    for ix in 40..=80 {
        let x = ix as f64 * 0.05; // raised 0.40 m platform at x in [2.0, 4.0]
        for iy in 0..=40 {
            let y = iy as f64 * 0.05;
            pts.push((x, y, 0.40));
        }
    }
    let state = build_pcd_state(&ascii_pcd_from_points(&pts), &cfg, res);
    let bounds = crate::planner::compute_metric_bounds(&state, &cfg, res);

    // Goal in unsupported void at z = 0.00 + sh, 0.15 m off the 0.40 m platform edge -> rejected.
    let plat_pose = LtMlsPose { point: LtMlsPoint { x: 3.0, y: 1.0, z: 0.40 + sh }, yaw: 0.0, has_yaw: 0 };
    let void_low = LtMlsPose { point: LtMlsPoint { x: 1.85, y: 1.0, z: 0.00 + sh }, yaw: 0.0, has_yaw: 0 };
    let (_, g_meta) =
        crate::planner::plan_route(&state, &cfg, res, bounds, plat_pose, void_low, &[], &[], || false)
            .expect("void goal plan");
    assert_eq!(g_meta.outcome, crate::planner::LT_MLS_OUTCOME_EXHAUSTED);
    assert_eq!(g_meta.endpoint_failure, crate::planner::LT_MLS_ENDPOINT_FAIL_GOAL_SNAP);

    // Symmetric unsupported start 0.40 m below the platform edge -> rejected.
    let (_, s_meta) =
        crate::planner::plan_route(&state, &cfg, res, bounds, void_low, plat_pose, &[], &[], || false)
            .expect("void start plan");
    assert_eq!(s_meta.outcome, crate::planner::LT_MLS_OUTCOME_EXHAUSTED);
    assert_eq!(s_meta.endpoint_failure, crate::planner::LT_MLS_ENDPOINT_FAIL_START_SNAP);

    // Session reached_goal must enforce terminal_goal_z_tolerance_m alongside XY tolerance.
    let mut floor_pts = Vec::new();
    for ix in 0..=40 {
        for iy in 0..=20 {
            floor_pts.push((ix as f64 * 0.05, iy as f64 * 0.05, 0.0));
        }
    }
    let pcd_path = std::env::temp_dir().join(format!(
        "lingtu_mls_p13_ztol_{}.pcd",
        std::process::id()
    ));
    std::fs::write(&pcd_path, ascii_pcd_from_points(&floor_pts)).expect("write floor pcd");
    let id = crate::session::MapIdentity {
        map_id: "p13_ztol".to_string(),
        content_epoch: 1,
        frame_id: "map".to_string(),
    };
    let session = crate::session::PlannerSession::new(None);
    let mut loose_cfg = cfg;
    loose_cfg.terminal_goal_z_tolerance_m = 0.75;
    let mut req = crate::session::PlanRequest {
        start: LtMlsPose { point: LtMlsPoint { x: 0.5, y: 0.5, z: sh }, yaw: 0.0, has_yaw: 0 },
        // Wall-adjacent raw-PCD goal at z=0.0 lifts to z=sh (0.35 m Z error).
        goal: LtMlsPose { point: LtMlsPoint { x: 1.95, y: 0.5, z: 0.0 }, yaw: 0.0, has_yaw: 0 },
        options: loose_cfg,
        temporary_overlay: Default::default(),
    };
    let loose_res = session.run(&pcd_path, &id, &req, &[], || false).expect("loose z plan");
    assert!(loose_res.ok && loose_res.reached_goal, "z_err={:.3} should fit 0.75 tol", loose_res.goal_z_error_m);

    req.options.terminal_goal_z_tolerance_m = 0.20;
    let tight_res = session.run(&pcd_path, &id, &req, &[], || false).expect("tight z plan");
    assert!(tight_res.ok, "plan still succeeds");
    assert!(tight_res.goal_z_error_m > 0.20, "expected z_err > 0.20, got {:.3}", tight_res.goal_z_error_m);
    assert!(!tight_res.reached_goal, "reached_goal must be false when goal_z_error_m > terminal_goal_z_tolerance_m");
    let _ = std::fs::remove_file(&pcd_path);
}

// P1-4: at coarse resolution (0.40 m > 0.26 m metric step limit), 0.21 m and 0.56 m surfaces
// share cz=0 (dz==0) yet differ by 0.35 m and must be rejected in graph, detour, and smoothing.
#[test]
fn coarse_res_rejects_same_layer_curb() {
    let res = 0.40;
    let cfg = prod_planner_cfg(true);
    let sh = cfg.support_height_m;

    // A) Full-width same-layer 0.35 m curb (0.21 m -> 0.56 m, both cz=0 at res=0.40 m).
    let mut pts = Vec::new();
    for ix in 0..=48 {
        let x = ix as f64 * 0.10;
        let z = if x < 2.4 { 0.21 } else { 0.56 };
        for iy in 0..=24 {
            let y = iy as f64 * 0.10;
            pts.push((x, y, z));
        }
    }
    let pcd = ascii_pcd_from_points(&pts);
    let state = build_pcd_state(&pcd, &cfg, res);
    assert!(
        state.query_surface.get().unwrap().checked_flat_metric_edges(),
        "coarse res=0.40 > limit=0.26 must activate flat metric edge checks"
    );
    let bounds = crate::planner::compute_metric_bounds(&state, &cfg, res);
    let start = LtMlsPose { point: LtMlsPoint { x: 0.8, y: 1.2, z: 0.21 + sh }, yaw: 0.0, has_yaw: 0 };
    let goal = LtMlsPose { point: LtMlsPoint { x: 4.0, y: 1.2, z: 0.56 + sh }, yaw: 0.0, has_yaw: 0 };
    let (_, meta) =
        crate::planner::plan_route(&state, &cfg, res, bounds, start, goal, &[], &[], || false)
            .expect("coarse curb plan");
    assert_eq!(
        meta.outcome,
        crate::planner::LT_MLS_OUTCOME_EXHAUSTED,
        "same-layer 0.35 m curb at res=0.40 must not be traversed"
    );

    // B) Mid-corridor partial 0.56 m island on 0.21 m floor at res=0.40: detour around, never smooth across.
    let mut box_pts = Vec::new();
    for ix in 0..=64 {
        let x = ix as f64 * 0.10;
        for iy in 0..=48 {
            let y = iy as f64 * 0.10;
            let on_island = (2.4..=3.6).contains(&x) && (1.6..=3.2).contains(&y);
            box_pts.push((x, y, if on_island { 0.56 } else { 0.21 }));
        }
    }
    let box_state = build_pcd_state(&ascii_pcd_from_points(&box_pts), &cfg, res);
    let box_bounds = crate::planner::compute_metric_bounds(&box_state, &cfg, res);
    let b_start = LtMlsPose { point: LtMlsPoint { x: 0.8, y: 2.4, z: 0.21 + sh }, yaw: 0.0, has_yaw: 0 };
    let b_goal = LtMlsPose { point: LtMlsPoint { x: 5.6, y: 2.4, z: 0.21 + sh }, yaw: 0.0, has_yaw: 0 };
    let (detour, d_meta) = crate::planner::plan_route(
        &box_state,
        &cfg,
        res,
        box_bounds,
        b_start,
        b_goal,
        &[],
        &[],
        || false,
    )
    .expect("coarse island detour");
    assert_eq!(d_meta.outcome, crate::planner::LT_MLS_OUTCOME_FOUND);
    assert!(detour.len() > 2, "must detour around same-layer 0.35 m island");
    for wp in &detour {
        let on_island = (2.4..=3.6).contains(&wp.point.x) && (1.6..=3.2).contains(&wp.point.y);
        assert!(!on_island, "smoothed detour crossed same-layer 0.35 m island at {:?}", wp.point);
        assert!((wp.point.z - (0.21 + sh)).abs() < 0.05, "unexpected elevation {:?}", wp.point);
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

#[test]
#[ignore]
fn bench_lane2_mls() {
    use std::hint::black_box;
    use std::time::Instant;

    let scfg = SurfaceConfig {
        clearance_cells: 4,
        closing_passes: 0,
        closing_radius_cells: 0.0,
    };
    let gcfg = GraphConfig {
        node_spacing_cells: 3,
        max_link_cells: 6,
        wall_clearance_cells: 1,
        wall_buffer_cells: 2,
        wall_buffer_weight: 0.5,
        step_penalty_weight: 4.0,
        max_slope: 0.0,
        max_step_cells: 1,
        horizontal_hop_cells: 1,
    };

    // 160x160 two-floor building with perimeter + interior walls (~65k occupied cells).
    let mut occ = Vec::with_capacity(70_000);
    for x in 0..160 {
        for y in 0..160 {
            occ.push(SurfaceCell::new(x, y, 0));
            if x >= 80 {
                occ.push(SurfaceCell::new(x, y, 12));
            }
            if x == 0 || y == 0 || x == 159 || y == 159 || (x == 80 && (y < 60 || y > 100)) {
                for z in 1..=6 {
                    occ.push(SurfaceCell::new(x, y, z));
                }
            }
        }
    }
    let mut state = PlannerState::new(occ.clone(), Vec::new(), scfg, gcfg);
    let qcfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.31,
        body_height: 0.74,
        max_step: 0.23,
        max_slope: 0.0,
        z_tolerance: 0.45,
        max_snap_cells: 4,
        max_iterations: 200_000,
        smooth: 1,
    };
    let start = LtMlsPose {
        point: LtMlsPoint { x: 1.5, y: 16.0, z: 0.2 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let goal = LtMlsPose {
        point: LtMlsPoint { x: 30.5, y: 16.0, z: 0.2 },
        yaw: 0.0,
        has_yaw: 0,
    };
    let _ = state.query_ground(start, goal, qcfg, &[], || false).expect("warmup");

    // 1. Incremental update_region (10 small 5x5 dynamic-obstacle patches with active geometry_index).
    let t0 = Instant::now();
    for iter in 0..10 {
        let bx = 30 + (iter % 5) * 6;
        let by = 40 + (iter / 5) * 6;
        let region = RegionBounds::new(bx, bx + 4, by, by + 4, 0, 8);
        let mut repl = Vec::new();
        for x in bx..=bx + 4 {
            for y in by..=by + 4 {
                repl.push(SurfaceCell::new(x, y, 0));
                if iter % 2 == 0 && x == bx + 2 && y == by + 2 {
                    for z in 1..=4 {
                        repl.push(SurfaceCell::new(x, y, z));
                    }
                }
            }
        }
        let rep = state.update_region(region, &repl, &[]).expect("update_region");
        black_box(rep.surface_cells_rebuilt);
    }
    let update_ms = t0.elapsed().as_secs_f64() * 1e3 / 10.0;

    // 2. Cache save + load round-trip on 160x160 state.
    let cache_path = std::env::temp_dir().join(format!("lingtu_bench_mls_{}.bin", std::process::id()));
    let profile = [0.20_f64, 0.31, 0.74, 0.23];
    let cmeta = CacheMeta {
        map_id: "bench_160",
        content_epoch: 1,
        frame_id: "map",
        source_file_size: 1024,
        source_mtime_ns: 99,
        profile: &profile,
        traj_present_tag: 0,
        traj_file_size: 0,
        traj_mtime_ns: 0,
        traj_prior_enabled: true,
        voxel_resolution_override_m: 0.0,
    };
    let t_save = Instant::now();
    for _ in 0..5 {
        crate::cache::save_to_file(&state, 1, &cache_path, &cmeta).expect("save cache");
    }
    let cache_save_ms = t_save.elapsed().as_secs_f64() * 1e3 / 5.0;
    let t_load = Instant::now();
    for _ in 0..5 {
        let (loaded, _) = crate::cache::load_from_file(&cache_path, &cmeta).expect("load cache");
        black_box(loaded.artifact.graph.nodes.len());
    }
    let cache_load_ms = t_load.elapsed().as_secs_f64() * 1e3 / 5.0;
    let _ = std::fs::remove_file(&cache_path);

    // 3. Long straight corridor ground_query smoothing (collinear pruning stress).
    let gcfg_dense = GraphConfig {
        node_spacing_cells: 1,
        max_link_cells: 1,
        ..gcfg
    };
    let mut corr = Vec::with_capacity(600 * 7);
    for x in 0..600 {
        for y in 0..7 {
            corr.push(SurfaceCell::new(x, y, 0));
            if y == 0 || y == 6 {
                for z in 1..=4 {
                    corr.push(SurfaceCell::new(x, y, z));
                }
            }
        }
    }
    let corr_state = PlannerState::new(corr, Vec::new(), scfg, gcfg_dense);
    let cs = LtMlsPose { point: LtMlsPoint { x: 0.7, y: 0.7, z: 0.2 }, yaw: 0.0, has_yaw: 0 };
    let cg = LtMlsPose { point: LtMlsPoint { x: 119.1, y: 0.7, z: 0.2 }, yaw: 0.0, has_yaw: 0 };
    let _ = corr_state.query_ground(cs, cg, qcfg, &[], || false).expect("corr warmup");
    let t_corr = Instant::now();
    for _ in 0..10 {
        let r = corr_state.query_ground(cs, cg, qcfg, &[], || false).expect("corr route");
        black_box(r.len());
    }
    let corr_smooth_ms = t_corr.elapsed().as_secs_f64() * 1e3 / 10.0;

    println!(
        "[LANE2_BENCH mls_core] update_region_5x5={update_ms:.3}ms | cache_save={cache_save_ms:.3}ms | cache_load={cache_load_ms:.3}ms | corr_smooth_600={corr_smooth_ms:.3}ms"
    );
}

// 1.10 m narrow 45-deg rotated stairwell with a 1-cell tread hole and max_slope=0.65
// must remain globally routable (and live mapped stair hits must not block it).
#[test]
fn narrow_45deg_stair_hole_and_slope() {
    let theta = std::f64::consts::FRAC_PI_4;
    let (st, ct) = theta.sin_cos();
    let to_world = |u: f64, v: f64, z: f64| -> [f64; 3] {
        [u * ct - v * st, u * st + v * ct, z]
    };

    let mut pts = Vec::<[f64; 3]>::new();
    let mut push_pt = |u: f64, v: f64, z: f64| pts.push(to_world(u, v, z));

    // Lower landing u in [-2.0, 0.0], 8 steps (16 cm x 28 cm) in [0.0, 2.24], upper landing [2.24, 4.24].
    // Narrow 1.15 m clear width between solid side walls at v = +/-0.62 m.
    let mut u = -2.0_f64;
    while u <= 4.24 {
        let z_floor = if u < 0.0 {
            0.0
        } else if u < 2.24 {
            ((u / 0.28).floor() + 1.0) * 0.16
        } else {
            8.0 * 0.16
        };
        let mut v = -0.58_f64;
        while v <= 0.58 {
            // Punch a 1-cell LiDAR shadow hole on Step 4 centerline (u in [0.88, 1.04], v in [-0.08, 0.08]).
            let in_hole = (0.88..=1.04).contains(&u) && v.abs() <= 0.08;
            if !in_hole {
                push_pt(u, v, z_floor);
            }
            v += 0.06;
        }
        // Solid stairwell side walls.
        for &wv in &[-0.64_f64, 0.64] {
            for iz in 0..8 {
                push_pt(u, wv, z_floor + (iz as f64) * 0.12);
            }
        }
        u += 0.06;
    }

    let mut pcd = format!(
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {}\nHEIGHT 1\nPOINTS {}\nDATA ascii\n",
        pts.len(),
        pts.len()
    );
    for p in &pts {
        pcd.push_str(&format!("{:.4} {:.4} {:.4}\n", p[0], p[1], p[2]));
    }
    let dir = std::env::temp_dir().join(format!("lingtu_mls_narrow45_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let map_path = dir.join("map.pcd");
    std::fs::write(&map_path, pcd).unwrap();

    let mut cfg = session::default_planner_config();
    cfg.robot_radius = 0.25;
    cfg.body_offset_m = 0.19;
    cfg.body_clearance_below_m = 0.10;
    cfg.body_clearance_above_m = 0.24;
    cfg.support_height_m = 0.35;
    cfg.support_height_tolerance_m = 0.05;
    cfg.search_resolution_m = 0.40;
    cfg.surface_closing_radius_m = 0.20;
    cfg.max_step_height = 0.25;
    cfg.max_slope = 0.65;

    let session = session::PlannerSession::new(None);
    let id = session::MapIdentity::new("narrow45", 1, "map");
    assert!(session.prepare(&map_path, &id, &cfg, || false).unwrap());

    let start_w = to_world(-1.0, 0.0, 0.35);
    let goal_w = to_world(3.2, 0.0, 8.0 * 0.16 + 0.35);
    let start = pt_pose(start_w[0], start_w[1], start_w[2]);
    let goal = pt_pose(goal_w[0], goal_w[1], goal_w[2]);

    // Simulated live scan hits on mapped Steps 2-3 must be suppressed as known static surface.
    let s2 = to_world(0.42, 0.0, 0.32);
    let s3 = to_world(0.70, 0.0, 0.48);
    let live_cols = [[s2[0], s2[1], 0.24, 0.34], [s3[0], s3[1], 0.38, 0.50]];
    let live_aabbs = session.filter_live_obstacles_to_aabbs(
        &id.map_id,
        id.content_epoch,
        start.point,
        &cfg,
        &live_cols,
        64,
    );
    assert!(
        live_aabbs.is_empty(),
        "live hits on mapped stair treads must not become blocked AABBs: {live_aabbs:?}"
    );

    let req = session::PlanRequest {
        start,
        goal,
        options: cfg,
        temporary_overlay: session::TemporaryOverlay::default(),
    };
    let res = session
        .run_with_live_and_cost_scale(&map_path, &id, &req, &[], &live_aabbs, None, || false)
        .unwrap();
    let _ = std::fs::remove_dir_all(&dir);
    assert!(
        res.ok && res.reached_goal && !res.path.is_empty(),
        "narrow 45-deg stair with 1-cell hole and max_slope=0.65 must plan: {res:?}"
    );
}

// Narrow 0.80 m walled staircase passes via soft boundary penalty even when wall_clearance_cells
// exceeds half the stair width, while a flat 2-cell wall crack stays blocked.
#[test]
fn narrow_walled_stair_soft_clearance() {
    let res = 0.10;
    let mut occupied = Vec::new();
    // Lower room (x in 0..16, y in -12..=12, z=0), narrow 0.80 m walled stair (x in 16..40,
    // y in -3..=3 -> 0.70 m interior width, walls at y = +/-4), upper room (x in 40..56, z=12).
    for x in 0..56 {
        let (y_lo, y_hi, z) = if x < 16 {
            (-12, 12, 0)
        } else if x < 40 {
            let step = (x - 16) / 2; // 12 steps, 0.10 m rise per 0.20 m run (slope 0.50)
            (-3, 3, step)
        } else {
            (-12, 12, 12)
        };
        for y in y_lo..=y_hi {
            occupied.push(SurfaceCell::new(x, y, z));
        }
        if (16..40).contains(&x) {
            for wy in [-4, 4] {
                for dz in 0..=8 {
                    occupied.push(SurfaceCell::new(x, wy, z + dz));
                }
            }
        }
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 6,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 2,
            wall_clearance_cells: 3, // 0.30 m: would seal every cell of a 0.70 m stairwell!
            wall_buffer_cells: 3,
            wall_buffer_weight: 1.5,
            step_penalty_weight: 0.2,
            max_slope: 0.65,
            max_step_cells: 2,
            horizontal_hop_cells: 2,
        },
    );
    let cfg = LtMlsGroundConfig {
        resolution: res,
        robot_radius: 0.30,
        body_height: 0.60,
        max_step: 0.24,
        max_slope: 0.65,
        z_tolerance: 0.40,
        max_snap_cells: 6,
        max_iterations: 100_000,
        smooth: 1,
    };
    let route = state
        .query_ground(
            pt_pose(0.60, 0.0, 0.10),
            pt_pose(4.80, 0.0, 1.30),
            cfg,
            &[],
            || false,
        )
        .expect("narrow walled stair must remain traversable under soft wall penalty");
    assert!((route.first().unwrap().point.z - 0.10).abs() < 1e-4);
    assert!((route.last().unwrap().point.z - 1.30).abs() < 1e-4);
    // Mid-stair waypoints should stay centered away from the side walls (y = +/-0.40 m).
    for wp in &route {
        if (1.80..=3.80).contains(&wp.point.x) {
            assert!(
                wp.point.y.abs() <= 0.25,
                "soft wall penalty should keep stair path centered, got y={:.3}",
                wp.point.y
            );
        }
    }

    // Flat room with a 2-cell crack at wall_clearance_cells=1 must stay blocked.
    let mut flat = Vec::new();
    for x in 0..=12 {
        for y in 0..=8 {
            flat.push(SurfaceCell::new(x, y, 0));
            if x == 6 && !(4..=5).contains(&y) {
                for z in 1..=4 {
                    flat.push(SurfaceCell::new(x, y, z));
                }
            }
        }
    }
    let flat_state = PlannerState::new(
        flat,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            wall_clearance_cells: 1,
            max_step_cells: 1,
            horizontal_hop_cells: 1,
            ..GraphConfig::default()
        },
    );
    let flat_cfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.20,
        body_height: 0.60,
        max_snap_cells: 2,
        ..LtMlsGroundConfig::default()
    };
    assert!(
        flat_state
            .query_ground(
                pt_pose(0.50, 0.90, 0.20),
                pt_pose(2.10, 0.90, 0.20),
                flat_cfg,
                &[],
                || false,
            )
            .is_err(),
        "flat 2-cell wall crack must stay blocked"
    );
}

// Cross-Z stair gap bridge heals 1..=2 missing tread cells (<= 0.55 m) with clear headroom,
// rejects overhead-blocked gaps, and rejects wide gaps (>= 0.70 m).
#[test]
fn cross_z_stair_gap_bridge() {
    let build_stair_with_gap = |gap_cells: i32, block_overhead: bool| -> PlannerState {
        let mut occupied = Vec::new();
        // Lower floor x in 0..=5 at z=0, step at x=6 z=1, gap of `gap_cells` missing x columns,
        // upper steps resuming with dz = gap_cells + 1 (1 voxel rise per cell).
        let after_x = 7 + gap_cells;
        let after_z = 1 + gap_cells + 1;
        for y in 0..=5 {
            for x in 0..=5 {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
            occupied.push(SurfaceCell::new(6, y, 1));
            if block_overhead {
                // Low beam directly over the gap at headroom height.
                for gx in 7..after_x {
                    occupied.push(SurfaceCell::new(gx, y, 3));
                }
            }
            for x in after_x..=(after_x + 5) {
                occupied.push(SurfaceCell::new(x, y, after_z));
            }
        }
        PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 3,
                closing_passes: 1,
                closing_radius_cells: 1.0,
            },
            GraphConfig {
                node_spacing_cells: 1,
                max_link_cells: 1,
                wall_clearance_cells: 0,
                max_slope: 0.0,
                max_step_cells: 1,
                horizontal_hop_cells: 1,
                ..GraphConfig::default()
            },
        )
    };
    let cfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.15,
        body_height: 0.60,
        max_step: 0.25,
        max_slope: 0.0,
        z_tolerance: 0.40,
        max_snap_cells: 2,
        max_iterations: 50_000,
        smooth: 1,
    };

    // 1-cell (0.20 m) and 2-cell (0.40 m <= 0.55 m) missing cross-Z stair treads bridge cleanly.
    for gap in [1, 2] {
        let state = build_stair_with_gap(gap, false);
        assert!(
            !state.artifact().surface.inferred.is_empty(),
            "gap={gap} must infer bridged stair tread cells"
        );
        let goal_x = (7 + gap + 3) as f64 * 0.20 + 0.10;
        let goal_z = (1 + gap + 2) as f64 * 0.20;
        let route = state
            .query_ground(
                pt_pose(0.50, 0.50, 0.20),
                pt_pose(goal_x, 0.50, goal_z),
                cfg,
                &[],
                || false,
            )
            .unwrap_or_else(|e| panic!("gap={gap} cross-Z stair must pass: {e:?}"));
        assert!(route.len() >= 2);
    }

    // Overhead obstacle above the 1-cell gap prevents bridging.
    let blocked = build_stair_with_gap(1, true);
    assert!(
        blocked
            .query_ground(
                pt_pose(0.50, 0.50, 0.20),
                pt_pose(2.30, 0.50, 0.80),
                cfg,
                &[],
                || false,
            )
            .is_err(),
        "overhead obstacle must block cross-Z bridge"
    );

    // 4-cell (0.80 m > 0.70 m) wide gap must stay rejected.
    let wide = build_stair_with_gap(4, false);
    assert!(
        wide.query_ground(
            pt_pose(0.50, 0.50, 0.20),
            pt_pose(2.90, 0.50, 1.40),
            cfg,
            &[],
            || false,
        )
        .is_err(),
        "0.80 m wide gap must remain rejected"
    );
}

// Isolated < 4-cell surface specks are pruned from both surface and graph, while >= 4-cell
// islands remain intact.
#[test]
fn prunes_tiny_isolated_specks() {
    let mut occupied = Vec::new();
    // Main 10x10 walkable floor.
    for x in 0..10 {
        for y in 0..10 {
            occupied.push(SurfaceCell::new(x, y, 0));
        }
    }
    // Valid 2x2 (4-cell) raised platform.
    for x in 20..22 {
        for y in 0..2 {
            occupied.push(SurfaceCell::new(x, y, 10));
        }
    }
    // 1-cell, 2-cell, and 3-cell floating specks (tree leaves / roof noise).
    for k in 0..10 {
        occupied.push(SurfaceCell::new(30 + k * 4, 0, 12)); // 1-cell
        occupied.push(SurfaceCell::new(30 + k * 4, 5, 14)); // 2-cell
        occupied.push(SurfaceCell::new(31 + k * 4, 5, 14));
        occupied.push(SurfaceCell::new(30 + k * 4, 10, 16)); // 3-cell
        occupied.push(SurfaceCell::new(31 + k * 4, 10, 16));
        occupied.push(SurfaceCell::new(32 + k * 4, 10, 16));
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 1,
            wall_clearance_cells: 0,
            max_step_cells: 1,
            horizontal_hop_cells: 1,
            ..GraphConfig::default()
        },
    );
    let art = state.artifact();
    assert_eq!(art.surface.observed.len(), 104, "100 main + 4 balcony; all <4 specks pruned");
    assert!(art.surface.observed.iter().all(|c| c.x < 25));
    assert!(art.graph.nodes.iter().all(|n| n.cell.x < 25));
    assert!(
        art.graph.nodes.iter().any(|n| n.cell.x >= 20 && n.cell.z == 10),
        "4-cell balcony must retain a graph node"
    );
    // Zero degree-0 junk nodes on the main floor.
    let mut deg = vec![0usize; art.graph.nodes.len()];
    for e in &art.graph.edges {
        deg[e.a as usize] += 1;
        deg[e.b as usize] += 1;
    }
    let main_deg0 = art
        .graph
        .nodes
        .iter()
        .enumerate()
        .filter(|(i, n)| n.cell.z == 0 && deg[*i] == 0)
        .count();
    assert_eq!(main_deg0, 0, "main floor must have zero isolated degree-0 nodes");
}

// stride=2 (search_resolution_m=0.40) preserves connectivity across narrow 1-cell corridors,
// thin partitions, and narrow walled stairs without fragmenting components.
#[test]
fn stride2_keeps_narrow_stair() {
    let mut occupied = Vec::new();
    // Room A (x=0..8, y=0..8, z=0), thin 1-cell wall at x=8 with 1-cell narrow corridor at y=4
    // leading into a narrow 1-cell stair (x=8..14, y=4, z=0..6), into Room B (x=14..22, y=0..8, z=6).
    for x in 0..8 {
        for y in 0..8 {
            occupied.push(SurfaceCell::new(x, y, 0));
        }
    }
    for y in 0..8 {
        if y != 4 {
            for z in 1..=5 {
                occupied.push(SurfaceCell::new(8, y, z));
            }
        }
    }
    for step in 0..=6 {
        let x = 8 + step;
        occupied.push(SurfaceCell::new(x, 4, step));
        for wy in [3, 5] {
            for dz in 0..=5 {
                occupied.push(SurfaceCell::new(x, wy, step + dz));
            }
        }
    }
    for x in 15..22 {
        for y in 0..8 {
            occupied.push(SurfaceCell::new(x, y, 6));
        }
    }
    let cfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.20,
        body_height: 0.60,
        max_step: 0.25,
        max_slope: 0.0,
        z_tolerance: 0.40,
        max_snap_cells: 3,
        max_iterations: 50_000,
        smooth: 1,
    };
    for stride in [1, 2] {
        let state = PlannerState::new(
            occupied.clone(),
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: stride,
                max_link_cells: 1,
                wall_clearance_cells: 1,
                wall_buffer_cells: 1,
                wall_buffer_weight: 0.5,
                max_slope: 0.0,
                max_step_cells: 1,
                horizontal_hop_cells: 1,
                ..GraphConfig::default()
            },
        );
        let route = state
            .query_ground(
                pt_pose(0.70, 0.90, 0.20),
                pt_pose(3.90, 0.90, 1.40),
                cfg,
                &[],
                || false,
            )
            .unwrap_or_else(|e| panic!("stride={stride} narrow corridor+stair must pass: {e:?}"));
        assert!((route.first().unwrap().point.z - 0.20).abs() < 1e-4);
        assert!((route.last().unwrap().point.z - 1.40).abs() < 1e-4);
    }
}

// ALT landmark table and stair_exempt are pre-warmed during cold construction and
// disk cache reload so query #1 incurs zero cold-build stall.
#[test]
fn prewarm_alt_cold_and_cache() {
    // 68x68 floor => 4624 cells, 66x66 = 4356 interior nodes (>= ALT_MIN_COMP_NODES = 4096).
    let mut pcd = String::from(
        "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 4624\nHEIGHT 1\nPOINTS 4624\nDATA ascii\n",
    );
    for ix in 0..68 {
        for iy in 0..68 {
            pcd.push_str(&format!("{:.2} {:.2} 0.00\n", ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1));
        }
    }
    let state = PlannerState::from_pcd_bytes(
        pcd.as_bytes(),
        0.20,
        SurfaceConfig {
            clearance_cells: 3,
            closing_passes: 0,
            closing_radius_cells: 0.0,
        },
        GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            wall_clearance_cells: 1,
            wall_buffer_cells: 2,
            wall_buffer_weight: 0.5,
            max_step_cells: 1,
            horizontal_hop_cells: 1,
            ..GraphConfig::default()
        },
    )
    .expect("build 40x40 state");

    let qs = state.query_surface.get().expect("cold query_surface");
    assert!(qs.has_warm_landmarks(), "cold build must pre-warm ALT landmarks before query #1");
    assert!(qs.has_warm_stair_exempt(), "cold build must pre-warm stair_exempt");

    let profile = [0.20, 0.20, 0.25, 0.0];
    let meta = crate::cache::CacheMeta {
        map_id: "prewarm_alt",
        content_epoch: 1,
        frame_id: "map",
        source_file_size: pcd.len() as u64,
        source_mtime_ns: 1,
        profile: &profile,
        traj_present_tag: 0,
        traj_file_size: 0,
        traj_mtime_ns: 0,
        traj_prior_enabled: true,
        voxel_resolution_override_m: 0.0,
    };
    let path = std::env::temp_dir().join(format!(
        "lingtu_mls_prewarm_alt_{}_{}.bin",
        std::process::id(),
        state.artifact().graph.nodes.len()
    ));
    crate::cache::save_to_file(&state, 1, &path, &meta).expect("save cache");
    let (restored, _) = crate::cache::load_from_file(&path, &meta).expect("load cache");
    let _ = std::fs::remove_file(&path);

    let rqs = restored.query_surface.get().expect("restored query_surface");
    assert!(rqs.has_warm_landmarks(), "warm cache load must pre-warm ALT landmarks before query #1");
    assert!(rqs.has_warm_stair_exempt(), "warm cache load must pre-warm stair_exempt");

    let gcfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.25,
        body_height: 0.60,
        max_step: 0.25,
        max_slope: 0.0,
        z_tolerance: 0.40,
        max_snap_cells: 3,
        max_iterations: 50_000,
        smooth: 0,
    };
    let route = restored
        .query_ground(pt_pose(0.70, 0.70, 0.0), pt_pose(7.10, 7.10, 0.0), gcfg, &[], || false)
        .expect("route on pre-warmed cache");
    assert!(route.len() >= 2);
}

// Short wall==0 pinch inside a wider ~19% architectural ramp inherits the ramp's full
// vertical span via compute_stair_exempt, while a flat 0.20 m curb stays non-exempt.
#[test]
fn ramp_pinch_stair_exempt() {
    // 0.20 m voxel PCD: lower landing (x=0..8, y=0..8, z=0), ~19% ramp (x=8..38, dz=0.038/cell,
    // total rise 1.14 m) wide enough for wall>=1 except a 4-cell narrow pinch at x=16..20
    // (only 2 cells wide y=3..=4, vertical rise inside pinch = 0.15 m < 0.62 m), upper landing
    // (x=38..46, y=0..8, z=1.14 m), plus a separate flat 0.20 m curb at x=60..70.
    let mut pts = Vec::<[f64; 3]>::new();
    for ix in 0..=46 {
        let (y_lo, y_hi, z) = if ix < 8 {
            (0, 8, 0.0)
        } else if ix <= 38 {
            let z = (ix - 8) as f64 * 0.038;
            if (16..=19).contains(&ix) {
                (3, 4, z)
            } else {
                (1, 7, z)
            }
        } else {
            (0, 8, 30.0 * 0.038)
        };
        for iy in y_lo..=y_hi {
            pts.push([ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1, z]);
        }
    }
    // Flat curb island: lower floor x=60..64 z=0.0, single 0.20 m step x=65..70 z=0.20.
    for ix in 60..=70 {
        let z = if ix < 65 { 0.0 } else { 0.20 };
        for iy in 0..=8 {
            pts.push([ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1, z]);
        }
    }
    let mut pcd = format!(
        "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {}\nHEIGHT 1\nPOINTS {}\nDATA ascii\n",
        pts.len(),
        pts.len()
    );
    for p in &pts {
        pcd.push_str(&format!("{:.4} {:.4} {:.4}\n", p[0], p[1], p[2]));
    }
    let state = PlannerState::from_pcd_bytes_with_step_limit(
        pcd.as_bytes(),
        0.20,
        SurfaceConfig {
            clearance_cells: 3,
            closing_passes: 0,
            closing_radius_cells: 0.0,
        },
        GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 2,
            wall_clearance_cells: 1,
            wall_buffer_cells: 2,
            wall_buffer_weight: 0.5,
            max_step_cells: 2,
            horizontal_hop_cells: 1,
            ..GraphConfig::default()
        },
        0.28,
    )
    .expect("build ramp pinch state");

    let gcfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.25,
        body_height: 0.60,
        max_step: 0.25,
        max_slope: 0.0,
        z_tolerance: 0.40,
        max_snap_cells: 3,
        max_iterations: 50_000,
        smooth: 0,
    };
    let route = state
        .query_ground(
            pt_pose(0.70, 0.90, 0.0),
            pt_pose(8.50, 0.90, 1.14),
            gcfg,
            &[],
            || false,
        )
        .expect("19% ramp with short wall==0 pinch must stay routable");
    assert!(route.len() >= 2);
    // Flat 0.20 m curb edge at x=60 (wall==0 border) must not be exempted as a ramp.
    let curb_border_exempt = state
        .artifact()
        .graph
        .nodes
        .iter()
        .any(|n| n.cell.x == 60 && n.cell.y == 0);
    assert!(!curb_border_exempt, "flat curb outer border must not be exempted");
}

// stride=2 with horizontal_hop_cells=2 and wall_clearance_cells=1 must not spawn
// degree-0 orphan nodes on < MIN_COMPONENT_CELLS pockets separated by a 1-cell crack.
#[test]
fn stride2_no_hop_deg0_orphans() {
    let mut occupied = Vec::new();
    // Main room (x=0..=11, y=0..=11, z=0), 1-cell doorway crack at (12, 5, 0) flanked by
    // solid pillars at (12, 4) and (12, 6) so wall[(12,5)]=0 while (11,5) and (13,5) have
    // wall>=1, into a tiny pocket (x=13..=15, y=4..=6) containing only 2 allowed cells
    // ((13,5) and (14,5)) reachable only via a 2-cell hop blocked by hop_clears_wall.
    for x in 0..=11 {
        for y in 0..=11 {
            occupied.push(SurfaceCell::new(x, y, 0));
        }
    }
    occupied.push(SurfaceCell::new(12, 5, 0));
    for wy in [4, 6] {
        for z in 0..=4 {
            occupied.push(SurfaceCell::new(12, wy, z));
        }
    }
    for x in 13..=15 {
        for y in 4..=6 {
            occupied.push(SurfaceCell::new(x, y, 0));
        }
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            closing_passes: 0,
            closing_radius_cells: 0.0,
        },
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 2,
            wall_clearance_cells: 1,
            wall_buffer_cells: 2,
            wall_buffer_weight: 0.5,
            max_step_cells: 1,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        },
    );
    let g = &state.artifact().graph;
    let mut deg = vec![0usize; g.nodes.len()];
    for e in &g.edges {
        deg[e.a as usize] += 1;
        deg[e.b as usize] += 1;
    }
    let deg0 = deg.iter().filter(|&&d| d == 0).count();
    assert_eq!(deg0, 0, "hop_clears_wall-isolated pocket must not spawn degree-0 orphan nodes");
}

// Metric floor-to-overhang headroom must stay invariant across +0/+5/+10/+15 cm world Z shifts:
// a 0.68 m overhang passes Go2 (0.59 m) and blocks Thunder V4 (0.74 m) at every shift, while
// an 0.80 m soffit passes both at every shift; a 0.35 m curb stays blocked at every shift.
#[test]
fn metric_headroom_z_phase_invariant() {
    let res = 0.20;
    let make_cfg = |sh: f64, above: f64, r: f64| {
        let mut cfg = crate::session::default_planner_config();
        cfg.robot_radius = r;
        cfg.support_height_m = sh;
        cfg.body_clearance_below_m = 0.10;
        cfg.body_clearance_above_m = above;
        cfg.max_step_height = 0.25;
        cfg.max_slope = 0.0;
        cfg.search_resolution_m = 0.40;
        cfg.surface_closing_radius_m = 0.40;
        crate::session::sanitize_planner_config(&cfg)
    };
    let go2 = make_cfg(0.35, 0.24, 0.25); // body_height = 0.59 m
    let v4 = make_cfg(0.39, 0.35, 0.31);  // body_height = 0.74 m

    for (gap_m, go2_expect, v4_expect) in [(0.68_f64, true, false), (0.80_f64, true, true)] {
        for dz in [0.00_f64, 0.05, 0.10, 0.15] {
            let mut pts = Vec::new();
            for ix in 0..=40 {
                let x = ix as f64 * 0.10;
                for iy in 0..=20 {
                    let y = iy as f64 * 0.10;
                    // Punch a 1-cell floor shadow inside the overhang zone to verify
                    // metric hole-closing standability under low ceilings too.
                    let shadow = (19..=20).contains(&ix) && (9..=10).contains(&iy);
                    if !shadow {
                        pts.push((x, y, dz));
                    }
                    if (1.40..=2.60).contains(&x) {
                        pts.push((x, y, dz + gap_m));
                        pts.push((x, y, dz + gap_m + 0.12));
                    }
                }
            }
            let pcd = ascii_pcd_from_points(&pts);
            for (label, cfg, expect_ok) in [("go2", &go2, go2_expect), ("v4", &v4, v4_expect)] {
                let state = build_pcd_state(&pcd, cfg, res);
                let bounds = crate::planner::compute_metric_bounds(&state, cfg, res);
                let start = LtMlsPose {
                    point: LtMlsPoint { x: 0.6, y: 1.0, z: dz + cfg.support_height_m },
                    yaw: 0.0,
                    has_yaw: 0,
                };
                let goal = LtMlsPose {
                    point: LtMlsPoint { x: 3.4, y: 1.0, z: dz + cfg.support_height_m },
                    yaw: 0.0,
                    has_yaw: 0,
                };
                let (_, meta) =
                    crate::planner::plan_route(&state, cfg, res, bounds, start, goal, &[], &[], || false)
                        .expect("plan_route");
                let ok = meta.outcome == crate::planner::LT_MLS_OUTCOME_FOUND;
                assert_eq!(
                    ok, expect_ok,
                    "{label} gap={gap_m:.2}m shift={dz:.2}m: expected ok={expect_ok}, got outcome={}",
                    meta.outcome
                );
            }
        }
    }

    // Verify 0.35 m full-width curb stays strictly blocked across all 4 Z shifts.
    for dz in [0.00_f64, 0.05, 0.10, 0.15] {
        let mut pts = Vec::new();
        for ix in 0..=40 {
            let x = ix as f64 * 0.10;
            for iy in 0..=20 {
                let y = iy as f64 * 0.10;
                pts.push((x, y, dz));
                if (1.80..=2.20).contains(&x) {
                    for k in 1..=7 {
                        pts.push((x, y, dz + 0.35 * k as f64 / 7.0));
                    }
                }
            }
        }
        let state = build_pcd_state(&ascii_pcd_from_points(&pts), &go2, res);
        let bounds = crate::planner::compute_metric_bounds(&state, &go2, res);
        let start = LtMlsPose {
            point: LtMlsPoint { x: 0.6, y: 1.0, z: dz + go2.support_height_m },
            yaw: 0.0,
            has_yaw: 0,
        };
        let goal = LtMlsPose {
            point: LtMlsPoint { x: 3.4, y: 1.0, z: dz + go2.support_height_m },
            yaw: 0.0,
            has_yaw: 0,
        };
        let (_, meta) =
            crate::planner::plan_route(&state, &go2, res, bounds, start, goal, &[], &[], || false)
                .expect("plan_route");
        assert_eq!(
            meta.outcome,
            crate::planner::LT_MLS_OUTCOME_EXHAUSTED,
            "0.35 m curb must remain blocked at shift={dz:.2}m"
        );
    }
}

// End-to-end Thunder V4 (h=0.74 m) check with offline ghost filter: routes under an isolated
// floating ghost blob, while a wall-attached 0.65 m lintel and a 4-leg 0.65 m table stay blocked.
#[test]
fn ghost_cleared_lintel_table_blocked() {
    let res = 0.10;
    let mut cfg = crate::session::default_planner_config();
    cfg.robot_radius = 0.31;
    cfg.support_height_m = 0.39;
    cfg.body_clearance_below_m = 0.05;
    cfg.body_clearance_above_m = 0.35; // body_height = 0.74 m
    cfg.max_step_height = 0.25;
    cfg.max_slope = 0.0;
    cfg.search_resolution_m = 0.40;
    cfg.surface_closing_radius_m = 0.20;
    let cfg = crate::session::sanitize_planner_config(&cfg);
    let (sc, gc, step_limit_m, clearance_m, wall_clearance_cells) =
        crate::planner::derive_pcd_surface_and_graph_config(&cfg, res).unwrap();

    let hallway_traj: Vec<[f64; 3]> = (6..=34)
        .step_by(2)
        .map(|ix| [ix as f64 * 0.10 + 0.05, 1.00, cfg.support_height_m])
        .collect();

    let run_scene = |extra: &[(f64, f64, f64)]| -> bool {
        let mut pts = Vec::new();
        // Enclosed 4.0 x 2.0 m hallway (solid side walls at y=0.05 and y=1.95 so the only path
        // from x=0.6 to x=3.4 passes straight through x=2.0).
        for ix in 0..40 {
            let x = ix as f64 * 0.10 + 0.05;
            for iy in 0..20 {
                let y = iy as f64 * 0.10 + 0.05;
                pts.push((x, y, 0.0));
                if iy == 0 || iy == 19 {
                    for iz in 1..=20 {
                        pts.push((x, y, iz as f64 * 0.10));
                    }
                }
            }
        }
        pts.extend_from_slice(extra);
        let pcd = ascii_pcd_from_points(&pts);
        let mut vmap = crate::pcd::load_pcd_voxels_from_bytes(pcd.as_bytes(), res).unwrap();
        crate::pcd::carve_trajectory_corridor_ghosts(
            &mut vmap,
            res,
            &hallway_traj,
            cfg.support_height_m,
        );
        let state = PlannerState::from_voxel_map_with_metric_and_traj(
            vmap,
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
            wall_clearance_cells,
            &[],
            cfg.support_height_m,
        );
        let bounds = crate::planner::compute_metric_bounds(&state, &cfg, res);
        let start = pt_pose(0.60, 1.00, cfg.support_height_m);
        let goal = pt_pose(3.40, 1.00, cfg.support_height_m);
        let (_, meta) =
            crate::planner::plan_route(&state, &cfg, res, bounds, start, goal, &[], &[], || false)
                .expect("plan_route");
        meta.outcome == crate::planner::LT_MLS_OUTCOME_FOUND
    };

    // (a) Isolated floating ghost spanning hallway center (0.65..1.45 m) -> filtered -> PASSES!
    let mut ghost = Vec::new();
    for ix in 17..=22 {
        for iy in 3..=16 {
            for iz in 0..=16 {
                ghost.push((ix as f64 * 0.10 + 0.05, iy as f64 * 0.10 + 0.05, 0.65 + iz as f64 * 0.05));
            }
        }
    }
    assert!(
        run_scene(&ghost),
        "Thunder V4 must route through hallway after isolated floating ghost is filtered"
    );

    // (b) Wall-attached low lintel/doorframe across full hallway at 0.65 m -> BLOCKED!
    let mut lintel = Vec::new();
    for iy in 0..20 {
        for iz in 13..=40 {
            lintel.push((2.05, iy as f64 * 0.10 + 0.05, iz as f64 * 0.05));
        }
    }
    assert!(
        !run_scene(&lintel),
        "wall-attached 0.65 m low lintel must remain 100% blocked for h=0.74 m"
    );

    // (c) Full-hallway table at 0.65 m with legs touching the floor -> BLOCKED!
    let mut table = Vec::new();
    for ix in 17..=23 {
        for iy in 1..19 {
            table.push((ix as f64 * 0.10 + 0.05, iy as f64 * 0.10 + 0.05, 0.65));
            table.push((ix as f64 * 0.10 + 0.05, iy as f64 * 0.10 + 0.05, 0.72));
        }
    }
    for &lx in &[1.75_f64, 2.35] {
        for &ly in &[0.25_f64, 1.75] {
            for iz in 1..=13 {
                table.push((lx, ly, iz as f64 * 0.05));
            }
        }
    }
    assert!(
        !run_scene(&table),
        "0.65 m table with floor-touching legs must remain 100% blocked for h=0.74 m"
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
