use super::alt::ALT_LANDMARKS;
use super::dense_search::surface_search;
use super::*;
use crate::edges;
use crate::fast_grid::{fast_map_with_capacity, fast_set_with_capacity};
use crate::{Edge, GraphConfig, Node, SurfaceGraph};

#[test]
fn updated_surface_changes_the_next_route() {
    let cells = (0..5).map(|x| SurfaceCell::new(x, 0, 0)).collect();
    let mut state = PlannerState::new(
        cells,
        Vec::new(),
        crate::SurfaceConfig::default(),
        GraphConfig::default(),
    );
    let start = SurfaceCell::new(0, 0, 0);
    let goal = SurfaceCell::new(4, 0, 0);
    assert!(plan(&state, start, goal, 0, 100, false, |_, _, _| 1).is_ok());
    state
        .update_region(crate::RegionBounds::new(2, 2, 0, 0, 0, 0), &[], &[])
        .unwrap();
    assert_eq!(
        plan(&state, start, goal, 0, 100, false, |_, _, _| 1),
        Err(QueryError::Exhausted)
    );
    let added = (2..=5)
        .map(|x| SurfaceCell::new(x, 0, 0))
        .collect::<Vec<_>>();
    state
        .update_region(crate::RegionBounds::new(2, 5, 0, 0, 0, 0), &added, &[])
        .unwrap();
    let restored = plan(
        &state,
        start,
        SurfaceCell::new(5, 0, 0),
        0,
        100,
        false,
        |_, _, _| 1,
    )
    .expect("restored graph reaches the new endpoint");
    assert_eq!(restored.first(), Some(&start));
    assert_eq!(restored.last(), Some(&SurfaceCell::new(5, 0, 0)));
}

fn state(cells: Vec<SurfaceCell>, graph: SurfaceGraph, config: GraphConfig) -> PlannerState {
    PlannerState::from_graph(cells, Vec::new(), graph, config)
}

#[test]
fn prepared_detour_links_match_the_original_order_and_cost() {
    fn original(surface: &Surface, index: usize) -> Vec<(usize, f32)> {
        let from = surface.cells[index];
        let horizontal = surface.config.horizontal_hop_cells.max(1);
        let mut vertical = surface.config.max_link_cells.max(1);
        if surface.config.max_step_cells > 0 {
            vertical = vertical.min(surface.config.max_step_cells);
        }
        let mut links = Vec::new();
        for dz in -vertical..=vertical {
            let required_run = if surface.config.max_slope > 0.0 {
                (dz.unsigned_abs() as f32 / surface.config.max_slope).ceil() as i32
            } else {
                horizontal
            };
            let reach = horizontal
                .max(horizontal.saturating_mul(dz.abs()))
                .max(required_run);
            for dx in -reach..=reach {
                for dy in -reach..=reach {
                    let run = (dx as f32).hypot(dy as f32);
                    if run == 0.0 {
                        continue;
                    }
                    let cell = SurfaceCell::new(from.x + dx, from.y + dy, from.z + dz);
                    let Some(next) = surface.columns.find_index(cell) else {
                        continue;
                    };
                    if surface.connector_within_limits(from, cell) {
                        links.push((next, run.hypot(dz as f32)));
                    }
                }
            }
        }
        links
    }
    let cells = (-4..=4)
        .flat_map(|x| {
            (-4..=4).flat_map(move |y| {
                (-2..=2)
                    .filter(move |&z| (x + y + z) % 5 != 0)
                    .map(move |z| SurfaceCell::new(x, y, z))
            })
        })
        .collect::<Vec<_>>();
    for (vertical, step, horizontal, slope) in [
        (1, 0, 1, 0.0),
        (3, 2, 1, 0.4),
        (4, 3, 2, 0.57735026),
        (4, 4, 2, 0.7),
    ] {
        let config = GraphConfig {
            max_link_cells: vertical,
            max_step_cells: step,
            horizontal_hop_cells: horizontal,
            max_slope: slope,
            ..GraphConfig::default()
        };
        let state = state(cells.clone(), SurfaceGraph::default(), config);
        let surface = Surface::new(&state);
        let mut links = Vec::new();
        for index in (0..surface.cells.len()).step_by(13) {
            surface.detour_links(index, &mut links);
            let got_bits = links
                .iter()
                .map(|&(next, cost)| (next as usize, cost.to_bits()))
                .collect::<Vec<_>>();
            let exp_bits = original(&surface, index)
                .iter()
                .map(|&(next, cost)| (next, cost.to_bits()))
                .collect::<Vec<_>>();
            assert_eq!(got_bits, exp_bits);
        }
    }
}

#[test]
fn farther_snap_can_reach_the_goal() {
    let cells = vec![
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(0, 2, 0),
        SurfaceCell::new(1, 2, 0),
        SurfaceCell::new(2, 2, 0),
        SurfaceCell::new(3, 2, 0),
    ];
    let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
    let goal = SurfaceCell::new(3, 2, 0);
    let route = plan(
        &state,
        SurfaceCell::new(0, 0, 0),
        goal,
        2,
        100,
        false,
        |from, _, kind| i32::from(kind != 2 || from == goal),
    )
    .expect("reachable alternate snap");
    assert_eq!(route.first(), Some(&SurfaceCell::new(0, 2, 0)));
    assert_eq!(route.last(), Some(&SurfaceCell::new(3, 2, 0)));
}

#[test]
fn nearest_entries_avoid_unneeded_connector_checks() {
    let cells = (0..20)
        .flat_map(|x| (0..20).map(move |y| SurfaceCell::new(x, y, 0)))
        .collect::<Vec<_>>();
    let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
    let mut connectors = [0; 2];
    let mut segments = 0;
    let start = SurfaceCell::new(8, 10, 0);
    let goal = SurfaceCell::new(12, 10, 0);
    let route = plan(&state, start, goal, 24, 10000, false, |_, _, kind| {
        if kind == 1 || kind == 2 {
            connectors[(kind - 1) as usize] += 1;
        }
        if kind == 0 {
            segments += 1;
        }
        1
    })
    .expect("nearest entries reach the goal");
    assert_eq!(connectors, [1, 1]);
    assert!(segments < 40, "goal search expanded the surrounding plane");
    assert_eq!(route.first(), Some(&start));
    assert_eq!(route.last(), Some(&goal));
}

#[test]
fn nearest_entry_keeps_the_selected_floor() {
    let cells = [0, 4]
        .into_iter()
        .flat_map(|z| (0..5).map(move |x| SurfaceCell::new(x, 0, z)))
        .collect::<Vec<_>>();
    let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
    let route = plan(
        &state,
        SurfaceCell::new(0, 0, 4),
        SurfaceCell::new(4, 0, 4),
        4,
        100,
        false,
        |_, _, _| 1,
    )
    .expect("upper floor route");
    assert!(route.iter().all(|cell| cell.z == 4));
}

#[test]
fn alternate_entry_can_cancel_the_query() {
    let start = SurfaceCell::new(0, 0, 0);
    let alternate = SurfaceCell::new(0, 2, 0);
    let goal = SurfaceCell::new(1, 2, 0);
    let state = state(
        vec![start, alternate, goal],
        SurfaceGraph::default(),
        GraphConfig::default(),
    );
    let result = plan(&state, start, goal, 2, 100, false, |from, to, kind| {
        if kind == 1 && to == alternate {
            -1
        } else {
            i32::from(kind != 2 || from == goal)
        }
    });
    assert_eq!(result, Err(QueryError::Cancelled));
}

#[test]
fn surface_detour_can_leave_the_endpoint_windows() {
    let cells = vec![
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(-1, 0, 0),
        SurfaceCell::new(-2, 0, 0),
        SurfaceCell::new(-2, 1, 0),
        SurfaceCell::new(-2, 2, 0),
        SurfaceCell::new(-1, 2, 0),
        SurfaceCell::new(0, 2, 0),
        SurfaceCell::new(1, 2, 0),
        SurfaceCell::new(2, 2, 0),
        SurfaceCell::new(2, 1, 0),
        SurfaceCell::new(2, 0, 0),
    ];
    let state = state(
        cells.clone(),
        SurfaceGraph::default(),
        GraphConfig::default(),
    );
    let route = plan(
        &state,
        cells[0],
        *cells.last().unwrap(),
        1,
        100,
        false,
        |_, _, _| 1,
    )
    .expect("route around the closed end of the corridor");
    assert_eq!(route, cells);
}

fn make_graph(nodes: Vec<Node>, raw_edges: Vec<(u32, u32, f32, Vec<SurfaceCell>)>) -> SurfaceGraph {
    let mut edges = Vec::with_capacity(raw_edges.len());
    let mut corridor_pool = Vec::new();
    for (a, b, cost, corridor) in raw_edges {
        let offset = corridor_pool.len() as u32;
        let len = corridor.len() as u32;
        corridor_pool.extend(corridor);
        edges.push(Edge {
            a,
            b,
            cost,
            corridor_offset: offset,
            corridor_len: len,
        });
    }
    SurfaceGraph {
        nodes,
        edges,
        corridor_pool,
    }
}

fn sparse_search_opt(
    state: &PlannerState,
    surface: &Surface,
    starts: &Tree,
    goals: &Tree,
    budget: &mut Budget,
    check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    admitted: &mut FastHashMap<u64, bool>,
) -> Result<Option<Vec<SurfaceCell>>, QueryError> {
    match sparse_search(
        state,
        surface,
        starts,
        goals,
        budget,
        FastEdgePolicy::None,
        check,
        admitted,
    )? {
        SparseOutcome::Found(route) => Ok(Some(route)),
        SparseOutcome::Disjoint | SparseOutcome::Exhausted => Ok(None),
    }
}

#[test]
fn rejected_sparse_edge_uses_surface_detour() {
    let cells = (0..5)
        .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
        .collect::<Vec<_>>();
    let start = SurfaceCell::new(0, 1, 0);
    let goal = SurfaceCell::new(4, 1, 0);
    let graph = make_graph(
        vec![Node { id: 0, cell: start }, Node { id: 1, cell: goal }],
        vec![(
            0,
            1,
            4.0,
            (0..5).map(|x| SurfaceCell::new(x, 1, 0)).collect(),
        )],
    );
    let state = state(cells, graph, GraphConfig::default());
    let blocked = SurfaceCell::new(2, 1, 0);
    let route = plan(&state, start, goal, 0, 200, false, |a, b, kind| {
        if kind == 3 {
            1
        } else {
            i32::from(a != blocked && b != blocked)
        }
    })
    .expect("surface detour");
    assert!(!route.contains(&blocked));
    assert_eq!(route.first(), Some(&start));
    assert_eq!(route.last(), Some(&goal));
    let next = plan(&state, start, goal, 0, 200, false, |_, _, _| 1).expect("fresh query");
    assert!(next.contains(&blocked));
}

fn sparse_fixture(direct_cost: f32) -> (PlannerState, Surface, Tree, Tree) {
    let start = SurfaceCell::new(0, 0, 0);
    let goal = SurfaceCell::new(2, 0, 0);
    let detour = SurfaceCell::new(0, 2, 0);
    let cells = (0..3)
        .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
        .collect();
    let graph = make_graph(
        vec![
            Node { id: 0, cell: start },
            Node { id: 1, cell: goal },
            Node {
                id: 2,
                cell: detour,
            },
        ],
        vec![
            (
                0,
                1,
                direct_cost,
                (0..3).map(|x| SurfaceCell::new(x, 0, 0)).collect(),
            ),
            (
                0,
                2,
                0.1,
                (0..3).map(|y| SurfaceCell::new(0, y, 0)).collect(),
            ),
            (
                2,
                1,
                0.1,
                vec![
                    detour,
                    SurfaceCell::new(1, 2, 0),
                    SurfaceCell::new(2, 2, 0),
                    SurfaceCell::new(2, 1, 0),
                    goal,
                ],
            ),
        ],
    );
    let state = state(cells, graph, GraphConfig::default());
    let surface = Surface::new(&state);
    let endpoint = |cell| {
        let index = surface.columns.find_index(cell).unwrap();
        let mut distance = vec![f32::INFINITY; surface.cells.len()];
        distance[index] = 0.0;
        let mut seeds = fast_set_with_capacity(1);
        seeds.insert(index);
        Tree::Dense {
            distance,
            previous: vec![u32::MAX; surface.cells.len()],
            seeds,
        }
    };
    let starts = endpoint(start);
    let goals = endpoint(goal);
    (state, surface, starts, goals)
}

#[test]
fn sparse_search_uses_declared_edge_costs() {
    let (state, surface, starts, goals) = sparse_fixture(1.0);
    let route = sparse_search_opt(
        &state,
        &surface,
        &starts,
        &goals,
        &mut Budget { remaining: 100 },
        &mut |_, _, _| 1,
        &mut fast_map_with_capacity(16),
    )
    .unwrap()
    .expect("low-cost sparse detour");
    // The longer route costs 0.2. The geometric shortcut costs 1.0.
    assert!(route.contains(&SurfaceCell::new(0, 2, 0)));
}

#[test]
fn sparse_route_reconstructs_imported_node_ids_in_both_directions() {
    let (mut state, _, starts, goals) = sparse_fixture(1.0);
    let graph = &mut state.artifact.graph;
    let ids = [91, 7, 305];
    for node in &mut graph.nodes {
        node.id = ids[node.id as usize];
    }
    for edge in &mut graph.edges {
        edge.a = ids[edge.a as usize];
        edge.b = ids[edge.b as usize];
    }
    let edge = &mut graph.edges[1];
    std::mem::swap(&mut edge.a, &mut edge.b);
    let start_off = edge.corridor_offset as usize;
    let end_off = start_off + edge.corridor_len as usize;
    graph.corridor_pool[start_off..end_off].reverse();
    graph.nodes.swap(0, 2);
    let surface = Surface::new(&state);
    let expected = vec![
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(0, 1, 0),
        SurfaceCell::new(0, 2, 0),
        SurfaceCell::new(1, 2, 0),
        SurfaceCell::new(2, 2, 0),
        SurfaceCell::new(2, 1, 0),
        SurfaceCell::new(2, 0, 0),
    ];
    for (starts, goals, expected) in [
        (&starts, &goals, expected.clone()),
        (&goals, &starts, expected.into_iter().rev().collect()),
    ] {
        let route = sparse_search_opt(
            &state,
            &surface,
            starts,
            goals,
            &mut Budget { remaining: 100 },
            &mut |_, _, _| 1,
            &mut fast_map_with_capacity(16),
        )
        .unwrap()
        .unwrap();
        assert_eq!(route, expected);
    }
}

#[test]
fn sparse_search_routes_around_rejected_edge() {
    let (state, surface, starts, goals) = sparse_fixture(0.01);
    let blocked = SurfaceCell::new(1, 0, 0);
    let route = sparse_search_opt(
        &state,
        &surface,
        &starts,
        &goals,
        &mut Budget { remaining: 100 },
        &mut |a, b, kind| i32::from(kind == 3 || (a != blocked && b != blocked)),
        &mut fast_map_with_capacity(16),
    )
    .unwrap()
    .expect("detour after rejecting the cheapest corridor");
    assert!(route.contains(&SurfaceCell::new(0, 2, 0)));
    assert!(!route.contains(&blocked));
}

#[test]
fn reverse_node_search_uses_the_query_budget_and_cancel() {
    let (state, surface, starts, goals) = sparse_fixture(1.0);
    assert_eq!(
        sparse_search_opt(
            &state,
            &surface,
            &starts,
            &goals,
            &mut Budget { remaining: 0 },
            &mut |_, _, _| 1,
            &mut fast_map_with_capacity(16),
        ),
        Err(QueryError::Budget)
    );
    assert_eq!(
        sparse_search_opt(
            &state,
            &surface,
            &starts,
            &goals,
            &mut Budget { remaining: 100 },
            &mut |_, _, _| -1,
            &mut fast_map_with_capacity(16),
        ),
        Err(QueryError::Cancelled)
    );
}

#[test]
fn equal_cost_sparse_routes_keep_their_cost() {
    let side = 20;
    let cells = (0..side)
        .flat_map(|x| (0..side).map(move |y| SurfaceCell::new(x, y, 0)))
        .collect::<Vec<_>>();
    let nodes = cells
        .iter()
        .enumerate()
        .map(|(id, &cell)| Node {
            id: id as u32,
            cell,
        })
        .collect();
    let mut raw_edges = Vec::new();
    for x in 0..side {
        for y in 0..side {
            for (dx, dy) in [(1, 0), (0, 1)] {
                if x + dx < side && y + dy < side {
                    raw_edges.push((
                        (x * side + y) as u32,
                        ((x + dx) * side + y + dy) as u32,
                        1.0,
                        vec![
                            SurfaceCell::new(x, y, 0),
                            SurfaceCell::new(x + dx, y + dy, 0),
                        ],
                    ));
                }
            }
        }
    }
    let state = state(cells, make_graph(nodes, raw_edges), GraphConfig::default());
    let surface = Surface::new(&state);
    let endpoint = |cell| {
        let index = surface.columns.find_index(cell).unwrap();
        let mut distance = vec![f32::INFINITY; surface.cells.len()];
        distance[index] = 0.0;
        let mut seeds = fast_set_with_capacity(1);
        seeds.insert(index);
        Tree::Dense {
            distance,
            previous: vec![u32::MAX; surface.cells.len()],
            seeds,
        }
    };
    let starts = endpoint(SurfaceCell::new(0, 0, 0));
    let goals = endpoint(SurfaceCell::new(side - 1, side - 1, 0));
    let mut checks = 0;
    let route = sparse_search_opt(
        &state,
        &surface,
        &starts,
        &goals,
        &mut Budget { remaining: 5000 },
        &mut |_, _, kind| {
            if kind == 0 {
                checks += 1;
            }
            1
        },
        &mut fast_map_with_capacity(64),
    )
    .unwrap()
    .expect("equal-cost grid route");
    let cost = route
        .windows(2)
        .map(|pair| (squared_distance(pair[0], pair[1]) as f32).sqrt())
        .sum::<f32>();
    assert_eq!(cost, (2 * (side - 1)) as f32);
    eprintln!("equal-cost grid: cost={cost} checked_edges={checks}");
    assert!(checks < (side * side) as usize);
}

#[test]
fn endpoint_searches_share_the_query_budget() {
    let cells = (0..8).map(|x| SurfaceCell::new(x, 0, 0)).collect();
    let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
    let result = plan(
        &state,
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(7, 0, 0),
        0,
        2,
        false,
        |_, _, _| 1,
    );
    assert_eq!(result, Err(QueryError::Budget));
}

#[test]
fn cancellation_is_distinct_from_exhaustion() {
    let cells = vec![SurfaceCell::new(0, 0, 0)];
    let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
    let result = plan(
        &state,
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(0, 0, 0),
        0,
        20,
        false,
        |_, _, _| -1,
    );
    assert_eq!(result, Err(QueryError::Cancelled));
    let result = plan(
        &state,
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(0, 0, 0),
        0,
        20,
        false,
        |_, _, kind| i32::from(kind == 3),
    );
    assert_eq!(result, Err(QueryError::StartUnreachable));
}

#[test]
fn endpoint_lead_in_obeys_the_graph_wall_distance() {
    let cells = (0..5)
        .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
        .collect::<Vec<_>>();
    let state = state(
        cells,
        SurfaceGraph::default(),
        GraphConfig {
            wall_clearance_cells: 1,
            ..GraphConfig::default()
        },
    );
    let result = plan(
        &state,
        SurfaceCell::new(0, 1, 0),
        SurfaceCell::new(4, 1, 0),
        0,
        100,
        false,
        |_, _, _| 1,
    );
    assert_eq!(result, Err(QueryError::StartUnreachable));
}

#[test]
fn surface_detour_stops_after_reaching_its_goal() {
    let cells = (0..100).map(|x| SurfaceCell::new(x, 0, 0)).collect();
    let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
    let result = plan(
        &state,
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(1, 0, 0),
        0,
        6,
        false,
        |_, _, _| 1,
    )
    .expect("goal reached inside budget");
    assert_eq!(
        result,
        vec![SurfaceCell::new(0, 0, 0), SurfaceCell::new(1, 0, 0)]
    );
}

#[test]
fn checked_detour_connects_an_unequal_xy_stair_step() {
    let start = SurfaceCell::new(0, 0, 0);
    let goal = SurfaceCell::new(1, 2, 1);
    let config = GraphConfig {
        max_link_cells: 1,
        max_step_cells: 1,
        horizontal_hop_cells: 2,
        max_slope: 0.7,
        ..GraphConfig::default()
    };
    let stair = state(vec![start, goal], SurfaceGraph::default(), config);
    let route =
        plan(&stair, start, goal, 0, 20, true, |_, _, _| 1).expect("checked turn connection");
    assert_eq!(route, vec![start, goal]);
    let rejected = plan(&stair, start, goal, 0, 20, true, |_, _, kind| {
        i32::from(kind != 0)
    });
    assert_eq!(rejected, Err(QueryError::Exhausted));
    let limited = state(
        vec![start, goal],
        SurfaceGraph::default(),
        GraphConfig {
            max_slope: 0.4,
            ..config
        },
    );
    assert_eq!(
        plan(&limited, start, goal, 0, 20, true, |_, _, _| 1),
        Err(QueryError::Exhausted)
    );
}

#[test]
fn angled_treads() {
    let start = SurfaceCell::new(0, 0, 0);
    let config = GraphConfig {
        max_link_cells: 5,
        max_step_cells: 5,
        horizontal_hop_cells: 2,
        max_slope: 0.577350269,
        ..GraphConfig::default()
    };
    for goal in [SurfaceCell::new(4, 4, 2), SurfaceCell::new(0, 8, 4)] {
        let stairs = state(vec![start, goal], SurfaceGraph::default(), config);
        for (from, to) in [(start, goal), (goal, start)] {
            assert_eq!(
                plan(&stairs, from, to, 0, 30, true, |_, _, _| 1).unwrap(),
                vec![from, to]
            );
            let mut checks = 0;
            assert_eq!(
                plan(&stairs, from, to, 0, 30, true, |_, _, kind| {
                    if kind == 0 {
                        checks += 1;
                        0
                    } else {
                        1
                    }
                }),
                Err(QueryError::Exhausted)
            );
            assert!(checks > 0);
            assert_eq!(
                plan(&stairs, from, to, 0, 30, false, |_, _, _| 1),
                Err(QueryError::Exhausted)
            );
        }
    }
}

#[test]
fn tall_treads() {
    let start = SurfaceCell::new(0, 0, 0);
    let goal = SurfaceCell::new(4, 0, 2);
    let config = GraphConfig {
        max_link_cells: 5,
        max_step_cells: 5,
        horizontal_hop_cells: 2,
        max_slope: 0.577350269,
        ..GraphConfig::default()
    };
    let ramp = state(vec![start, goal], SurfaceGraph::default(), config);
    for (from, to) in [(start, goal), (goal, start)] {
        let mut checked_segments = Vec::new();
        let route = plan(&ramp, from, to, 0, 30, true, |a, b, kind| {
            if kind == 0 {
                checked_segments.push((a, b));
            }
            1
        })
        .expect("two-cell rise has a four-cell run");
        assert_eq!(route, vec![from, to]);
        assert_eq!(checked_segments, vec![(from, to)]);
    }
    for config in [
        GraphConfig {
            max_slope: 0.4,
            ..config
        },
        GraphConfig {
            max_step_cells: 1,
            ..config
        },
    ] {
        let limited = state(vec![start, goal], SurfaceGraph::default(), config);
        assert_eq!(
            plan(&limited, start, goal, 0, 30, true, |_, _, _| 1),
            Err(QueryError::Exhausted)
        );
    }
    // Wall and missing-support decisions remain with the segment checker.
    for (from, to) in [(start, goal), (goal, start)] {
        let mut rejected = false;
        assert_eq!(
            plan(&ramp, from, to, 0, 30, true, |a, b, kind| {
                if kind == 0 && a != b {
                    rejected = true;
                    0
                } else {
                    1
                }
            }),
            Err(QueryError::Exhausted)
        );
        assert!(rejected);
    }
    assert_eq!(
        plan(&ramp, start, goal, 0, 30, false, |_, _, _| 1),
        Err(QueryError::Exhausted)
    );
    assert_eq!(
        plan(&ramp, start, goal, 0, 2, true, |_, _, _| 1),
        Err(QueryError::Budget)
    );
    assert_eq!(
        plan(&ramp, start, goal, 0, 30, true, |_, _, kind| {
            if kind == 0 {
                -1
            } else {
                1
            }
        }),
        Err(QueryError::Cancelled)
    );
    let flat_goal = SurfaceCell::new(4, 0, 0);
    let flat_gap = state(vec![start, flat_goal], SurfaceGraph::default(), config);
    assert_eq!(
        plan(&flat_gap, start, flat_goal, 0, 30, true, |_, _, _| 1),
        Err(QueryError::Exhausted)
    );
}

#[test]
#[ignore]
fn bench_w6_mls_core() {
    use std::hint::black_box;
    use std::time::Instant;
    use crate::ground_query::{query_ground, LtMlsGroundConfig};
    use crate::route_check::{LtMlsPoint, LtMlsPose};

    fn median_us<F: FnMut()>(warmup: usize, samples: usize, inner_iters: usize, mut f: F) -> f64 {
        for _ in 0..warmup {
            f();
        }
        let mut times = Vec::with_capacity(samples);
        for _ in 0..samples {
            let t0 = Instant::now();
            for _ in 0..inner_iters {
                f();
            }
            times.push(t0.elapsed().as_secs_f64() * 1e6 / (inner_iters as f64));
        }
        times.sort_by(|a, b| a.total_cmp(b));
        times[samples / 2]
    }

    // Synthesize realistic 2-level indoor building: two 140x140 floors (z=0, z=10)
    // with rooms, pillars, and a connecting ramp (~38,000 standable surface cells).
    let mut occupied = Vec::with_capacity(50_000);
    for x in 0..140 {
        for y in 0..140 {
            let is_pillar = (x % 20 == 10 || x % 20 == 11) && (y % 20 == 10 || y % 20 == 11);
            let is_wall = (y == 70 && !(60..=75).contains(&x) && !(15..=25).contains(&x))
                || (x == 70 && !(30..=42).contains(&y) && !(100..=115).contains(&y));
            if is_pillar || is_wall {
                for z in 0..=4 {
                    occupied.push(SurfaceCell::new(x, y, z));
                }
                for z in 10..=14 {
                    occupied.push(SurfaceCell::new(x, y, z));
                }
            } else {
                occupied.push(SurfaceCell::new(x, y, 0));
                if !(120..135).contains(&x) || !(5..25).contains(&y) {
                    occupied.push(SurfaceCell::new(x, y, 10));
                }
            }
        }
    }
    // Connecting ramp from z=0 at y=5 to z=10 at y=25 along x=125..130
    for step in 0..=10 {
        let y0 = 5 + step * 2;
        for x in 124..=131 {
            occupied.push(SurfaceCell::new(x, y0, step));
            occupied.push(SurfaceCell::new(x, y0 + 1, step));
        }
    }

    let surf_cfg = crate::SurfaceConfig {
        clearance_cells: 3,
        closing_passes: 0,
        closing_radius_cells: 0.0,
    };
    let graph_cfg = GraphConfig {
        node_spacing_cells: 3,
        max_link_cells: 2,
        wall_clearance_cells: 1,
        wall_buffer_cells: 2,
        wall_buffer_weight: 0.25,
        step_penalty_weight: 0.5,
        max_slope: 0.8,
        max_step_cells: 1,
        horizontal_hop_cells: 1,
    };
    let pstate = PlannerState::new(occupied, Vec::new(), surf_cfg, graph_cfg);
    let n_cells = pstate.artifact.surface.observed.len();
    let n_nodes = pstate.artifact.graph.nodes.len();
    let n_edges = pstate.artifact.graph.edges.len();

    let res = 0.20;
    let start = LtMlsPose {
        point: LtMlsPoint { x: 5.0 * res, y: 5.0 * res, z: 1.0 * res },
        yaw: 0.0,
        has_yaw: 0,
    };
    let goal_same = LtMlsPose {
        point: LtMlsPoint { x: 132.0 * res, y: 132.0 * res, z: 1.0 * res },
        yaw: 0.0,
        has_yaw: 0,
    };
    let goal_upper = LtMlsPose {
        point: LtMlsPoint { x: 22.0 * res, y: 122.0 * res, z: 11.0 * res },
        yaw: 0.0,
        has_yaw: 0,
    };

    let cfg_raw = LtMlsGroundConfig {
        resolution: res,
        smooth: 0,
        ..LtMlsGroundConfig::default()
    };
    let cfg_smooth = LtMlsGroundConfig {
        resolution: res,
        smooth: 1,
        ..LtMlsGroundConfig::default()
    };

    // Prime lazy Surface + Index
    let r0 = query_ground(&pstate, start, goal_same, cfg_raw, &[], || false).unwrap();
    assert!(r0.len() > 10);
    let r1 = query_ground(&pstate, start, goal_upper, cfg_raw, &[], || false).unwrap();
    assert!(r1.len() > 10);

    let astar_same_us = median_us(5, 7, 50, || {
        let route = query_ground(&pstate, black_box(start), black_box(goal_same), cfg_raw, &[], || false).unwrap();
        black_box(route.len());
    });
    let astar_multi_us = median_us(5, 7, 50, || {
        let route = query_ground(&pstate, black_box(start), black_box(goal_upper), cfg_raw, &[], || false).unwrap();
        black_box(route.len());
    });
    let smooth_same_us = median_us(3, 7, 10, || {
        let route = query_ground(&pstate, black_box(start), black_box(goal_same), cfg_smooth, &[], || false).unwrap();
        black_box(route.len());
    });

    // Also benchmark full dense surface_search fallback directly
    let surface = pstate.query_surface.get().unwrap();
    let sc = SurfaceCell::new(5, 5, 0);
    let gc = SurfaceCell::new(132, 132, 0);
    let si = surface.columns.find_index(sc).unwrap();
    let gi = surface.columns.find_index(gc).unwrap();
    let goal_seeds = [(gi, 0.0_f32)];
    let dense_astar_us = median_us(2, 7, 5, || {
        let mut budget = Budget { remaining: 200_000 };
        let mut admitted: FastHashMap<u64, bool> = fast_map_with_capacity(256);
        let tree = surface_search(
            surface,
            &[(si, 0.0)],
            &[],
            Some(&goal_seeds),
            false,
            &mut budget,
            &mut |_, _, _| 1,
            &mut admitted,
            false,
        )
        .unwrap();
        black_box(tree.distance(gi));
    });

    println!(
        "[W6_BENCH mls_core] cells={n_cells} nodes={n_nodes} edges={n_edges} | sparse_astar_1floor={astar_same_us:.1}us | sparse_astar_2floor={astar_multi_us:.1}us | ground_query_smoothed={smooth_same_us:.1}us | dense_surface_astar={dense_astar_us:.1}us"
    );

    // Fresh-query dense ALT benchmark across 16 diverse cross-room and cross-floor pairs
    // (proving speedup on unseen endpoints, plus reporting one-time ALT build time & RAM).
    let fresh_surface = Surface::new(&pstate);
    let t_alt = Instant::now();
    let alt_tbl = fresh_surface.alt_landmarks();
    let alt_build_ms = t_alt.elapsed().as_secs_f64() * 1e3;
    let alt_mb = (alt_tbl.dist.len() * std::mem::size_of::<[f32; ALT_LANDMARKS]>()) as f64
        / (1024.0 * 1024.0);
    let pairs = [
        (SurfaceCell::new(5, 5, 0), SurfaceCell::new(132, 132, 0)),
        (SurfaceCell::new(5, 132, 0), SurfaceCell::new(132, 5, 0)),
        (SurfaceCell::new(5, 5, 0), SurfaceCell::new(22, 122, 10)),
        (SurfaceCell::new(132, 132, 0), SurfaceCell::new(15, 15, 10)),
        (SurfaceCell::new(15, 120, 0), SurfaceCell::new(120, 15, 0)),
        (SurfaceCell::new(40, 20, 0), SurfaceCell::new(105, 115, 0)),
        (SurfaceCell::new(25, 95, 10), SurfaceCell::new(115, 35, 0)),
        (SurfaceCell::new(90, 90, 0), SurfaceCell::new(20, 20, 10)),
    ];
    let idx_pairs: Vec<(usize, usize)> = pairs
        .iter()
        .filter_map(|&(a, b)| {
            Some((
                fresh_surface.columns.find_index(a)?,
                fresh_surface.columns.find_index(b)?,
            ))
        })
        .collect();
    let mut total_expanded = 0usize;
    let t_fresh = Instant::now();
    for &(s_idx, g_idx) in &idx_pairs {
        let mut budget = Budget { remaining: 200_000 };
        let mut admitted: FastHashMap<u64, bool> = fast_map_with_capacity(64);
        let tree = surface_search(
            &fresh_surface,
            &[(s_idx, 0.0)],
            &[],
            Some(&[(g_idx, 0.0)]),
            false,
            &mut budget,
            &mut |_, _, _| 1,
            &mut admitted,
            false,
        )
        .unwrap();
        assert!(tree.distance(g_idx).is_finite());
        total_expanded += 200_000 - budget.remaining;
    }
    let fresh_avg_us = t_fresh.elapsed().as_secs_f64() * 1e6 / (idx_pairs.len() as f64);
    let avg_exp = total_expanded / idx_pairs.len();
    println!(
        "[W6_BENCH mls_core ALT_FRESH] pairs={} | fresh_dense_avg={fresh_avg_us:.1}us | avg_expanded={avg_exp} | alt_build={alt_build_ms:.2}ms | alt_ram={alt_mb:.2}MB",
        idx_pairs.len()
    );
}

// Codex witness: imported graph with under-metric edges (S-M=0.99994, S-G=1.99998, M-G=1.0)
// must route via exact reverse Dijkstra lower bounds and return optimal S-M-G (1.99994).
#[test]
fn under_metric_graph_returns_optimal_route() {
    let s = SurfaceCell::new(0, 0, 0);
    let m = SurfaceCell::new(1, 0, 0);
    let g = SurfaceCell::new(2, 0, 0);
    let detour = SurfaceCell::new(1, 1, 0);
    let cells = vec![s, m, g, detour];
    let graph = SurfaceGraph {
        nodes: vec![
            Node { id: 0, cell: s },
            Node { id: 1, cell: m },
            Node { id: 2, cell: g },
        ],
        edges: vec![
            Edge { a: 0, b: 1, cost: 0.99994, corridor_offset: 0, corridor_len: 2 },
            Edge { a: 0, b: 2, cost: 1.99998, corridor_offset: 2, corridor_len: 3 },
            Edge { a: 1, b: 2, cost: 1.0, corridor_offset: 5, corridor_len: 2 },
        ],
        corridor_pool: vec![s, m, s, detour, g, m, g],
    };
    let st = state(cells, graph, GraphConfig::default());
    let route = plan(&st, s, g, 0, 100, false, |_, _, _| 1).expect("route");
    assert_eq!(
        route,
        vec![s, m, g],
        "under-metric imported graph must choose optimal S-M-G (1.99994) over S-G (1.99998)"
    );
}

// Prove Bidirectional ALT produces exact optimal costs (matching goal-less Dijkstra)
// across walled multi-room maps AND obeys asymmetric directed `check(u, v, 0)` callbacks.
#[test]
fn bidi_alt_exact_optimality_and_asymmetric_callback() {
    let mut cells = Vec::new();
    for x in 0..32 {
        for y in 0..32 {
            if (x == 15 && !(y == 6 || y == 25)) || (y == 16 && !(x == 6 || x == 25)) {
                continue;
            }
            cells.push(SurfaceCell::new(x, y, 0));
        }
    }
    let cfg = GraphConfig {
        node_spacing_cells: 4,
        wall_clearance_cells: 0,
        wall_buffer_cells: 2,
        wall_buffer_weight: 0.25,
        ..GraphConfig::default()
    };
    let (graph, cache) = edges::build_graph_with_cache(&cells, cfg, &[]);
    let surface = Surface::from_built(cache, &graph, cfg, true);
    assert!(surface.cells.len() >= 512);

    let pairs = [
        (SurfaceCell::new(2, 2, 0), SurfaceCell::new(29, 29, 0)),
        (SurfaceCell::new(2, 29, 0), SurfaceCell::new(29, 2, 0)),
        (SurfaceCell::new(4, 10, 0), SurfaceCell::new(28, 22, 0)),
    ];
    // Reference exact Dijkstra (goals=None) vs Bidirectional ALT (single goal) with asymmetric
    // one-way gate at x=15, y=6 (only x: 14->16 allowed, blocking reverse unless directed check is right).
    let asym_check = |a: SurfaceCell, b: SurfaceCell, kind: u32| -> i32 {
        if kind == 0 && a.y == 6 && a.x == 15 && b.x == 14 {
            return 0; // block westbound through lower door; eastbound 14->15->16 remains open
        }
        if kind == 0 && a.y == 25 && a.x == 14 && b.x == 15 {
            return 0; // block eastbound through upper door
        }
        1
    };
    for &(sc, gc) in &pairs {
        let si = surface.columns.find_index(sc).unwrap();
        let gi = surface.columns.find_index(gc).unwrap();
        let mut b_ref = Budget { remaining: 200_000 };
        let mut adm_ref = fast_map_with_capacity(64);
        let t_ref = surface_search(
            &surface,
            &[(si, 0.0)],
            &[],
            None,
            false,
            &mut b_ref,
            &mut |a, b, k| asym_check(a, b, k),
            &mut adm_ref,
            false,
        )
        .unwrap();
        let mut b_alt = Budget { remaining: 200_000 };
        let mut adm_alt = fast_map_with_capacity(64);
        let t_alt = surface_search(
            &surface,
            &[(si, 0.0)],
            &[],
            Some(&[(gi, 0.0)]),
            false,
            &mut b_alt,
            &mut |a, b, k| asym_check(a, b, k),
            &mut adm_alt,
            false,
        )
        .unwrap();
        let d_ref = t_ref.distance(gi);
        let d_alt = t_alt.distance(gi);
        assert!(
            (d_ref - d_alt).abs() <= 2e-3,
            "bidi ALT cost mismatch for {sc:?}->{gc:?}: ref={d_ref} vs alt={d_alt}"
        );
        let route = t_alt.route(&surface, &[(gi, 0.0)]).unwrap();
        assert_eq!(route.first().copied(), Some(sc));
        assert_eq!(route.last().copied(), Some(gc));
        for w in route.windows(2) {
            assert_eq!(
                asym_check(w[0], w[1], 0),
                1,
                "bidi ALT violated asymmetric edge check {:?}->{:?}",
                w[0],
                w[1]
            );
        }
    }
}
