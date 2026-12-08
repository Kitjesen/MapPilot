use std::collections::{HashMap, HashSet};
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
    let mut path = query::plan(
        &state,
        start,
        goal,
        max_snap_cells.unwrap_or(i32::MAX),
        max_iterations.unwrap_or(usize::MAX),
        false,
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
fn start_boundary() {
    let occupied = (0..26)
        .flat_map(|x| (-8..=8).map(move |y| SurfaceCell::new(x, y, -1)))
        .collect();
    let handle = LtMlsArtifactHandle {
        state: PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 11,
                closing_passes: 4,
                closing_radius_cells: 4.0,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 9,
                max_step_cells: 9,
                horizontal_hop_cells: 2,
                wall_buffer_cells: 8,
                wall_buffer_weight: 2.0,
                ..GraphConfig::default()
            },
        ),
        revision: 1,
    };
    let start = LtMlsPose {
        point: LtMlsPoint {
            x: -0.02,
            y: 0.025,
            z: 0.35,
        },
        ..LtMlsPose::default()
    };
    let goal = LtMlsPose {
        point: LtMlsPoint {
            x: 0.975,
            ..start.point
        },
        ..LtMlsPose::default()
    };
    let geometry = LtMlsGeometry {
        config: LtMlsMetricConfig {
            resolution: 0.05,
            robot_radius: 0.1,
            below: 0.1,
            above: 0.2,
            support_height: 0.35,
            support_tolerance: 0.05,
            max_step: 0.45,
            ground_support: 1,
            actual_start: 1,
            start,
            min: LtMlsPoint {
                x: -0.5,
                y: -0.5,
                z: -0.1,
            },
            max: LtMlsPoint {
                x: 1.55,
                y: 0.55,
                z: 0.85,
            },
            ..LtMlsMetricConfig::default()
        },
        regions: std::ptr::null(),
        regions_len: 0,
        preblocked: std::ptr::null(),
        preblocked_len: 0,
        cancel: None,
        context: std::ptr::null_mut(),
    };
    let checker = unsafe { metric_checker(&handle.state, &geometry) }.unwrap();
    let next_point = LtMlsPoint {
        x: 0.025,
        ..start.point
    };
    assert!(checker.segment_allowed(start.point, next_point));
    assert!(checker.step_and_slope_allowed(start.point, next_point));
    let mut route = LtMlsPoseBuffer::default();
    assert_eq!(
        unsafe {
            lt_mls_artifact_query_metric(&handle, start, goal, 24, 10000, &geometry, &mut route)
        },
        0
    );
    unsafe { lt_mls_free_pose_buffer(&mut route) };
}

#[test]
fn standing_band_endpoints() {
    let occupied = (-16..=16)
        .flat_map(|x| {
            (-8..=8).map(move |y| SurfaceCell::new(x, y, if x < 0 { -7 } else { -3 }))
        })
        .collect();
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 9,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            max_link_cells: 5,
            max_step_cells: 5,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        },
    );
    let handle = LtMlsArtifactHandle { state, revision: 1 };
    let lower = LtMlsPose {
        point: LtMlsPoint {
            x: -0.225_f64 as f32 as f64,
            y: 0.025_f64 as f32 as f64,
            z: 0.025_f64 as f32 as f64,
        },
        ..LtMlsPose::default()
    };
    let upper = LtMlsPose {
        point: LtMlsPoint {
            x: 0.225_f64 as f32 as f64,
            y: 0.025_f64 as f32 as f64,
            z: 0.225_f64 as f32 as f64,
        },
        ..LtMlsPose::default()
    };
    for (start, goal) in [(lower, upper), (upper, lower)] {
        let geometry = LtMlsGeometry {
            config: LtMlsMetricConfig {
                resolution: 0.05,
                robot_radius: 0.155,
                below: 0.1,
                above: 0.1,
                support_height: 0.35,
                support_tolerance: 0.05,
                max_step: 0.25,
                ground_support: 1,
                actual_start: 1,
                start,
                min: LtMlsPoint {
                    x: -1.0,
                    y: -1.0,
                    z: -1.0,
                },
                max: LtMlsPoint {
                    x: 1.0,
                    y: 1.0,
                    z: 1.0,
                },
                ..LtMlsMetricConfig::default()
            },
            regions: std::ptr::null(),
            regions_len: 0,
            preblocked: std::ptr::null(),
            preblocked_len: 0,
            cancel: None,
            context: std::ptr::null_mut(),
        };
        let mut route = LtMlsPoseBuffer::default();
        assert_eq!(
            unsafe {
                lt_mls_artifact_query_metric(
                    &handle, start, goal, 0, 5000, &geometry, &mut route,
                )
            },
            0
        );
        let poses = unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
        assert_eq!(poses.first().unwrap().point, start.point);
        assert_eq!(poses.last().unwrap().point, goal.point);
        assert!(poses.windows(2).all(|p| p[0].point.x != p[1].point.x
            || p[0].point.y != p[1].point.y
            || p[0].point.z == p[1].point.z));
        let checker = unsafe { metric_checker(&handle.state, &geometry) }.unwrap();
        assert!(poses.iter().all(|p| checker.stance_allowed(p.point)));
        assert!(poses.windows(2).all(|w| {
            checker.segment_allowed(w[0].point, w[1].point)
                && checker.step_and_slope_allowed(w[0].point, w[1].point)
        }));
        unsafe { lt_mls_free_pose_buffer(&mut route) };
    }
}

#[test]
fn goal_z_aligns_to_reached_surface_standing_height() {
    let occupied = (0..=20)
        .flat_map(|x| (-4..=4).map(move |y| SurfaceCell::new(x, y, -1)))
        .collect();
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 4,
            ..SurfaceConfig::default()
        },
        GraphConfig::default(),
    );
    let handle = LtMlsArtifactHandle { state, revision: 1 };
    let start = LtMlsPose {
        point: LtMlsPoint {
            x: 0.25,
            y: 0.0,
            z: 0.44,
        },
        ..LtMlsPose::default()
    };
    let goal = LtMlsPose {
        point: LtMlsPoint {
            x: 3.6,
            y: 0.0,
            z: 0.30,
        },
        ..LtMlsPose::default()
    };
    let geometry = LtMlsGeometry {
        config: LtMlsMetricConfig {
            resolution: 0.2,
            robot_radius: 0.4,
            body_offset: 0.25,
            below: 0.25,
            above: 0.35,
            support_height: 0.45,
            support_tolerance: 0.11,
            max_step: 0.45,
            ground_support: 1,
            actual_start: 1,
            start,
            min: LtMlsPoint {
                x: -1.0,
                y: -2.0,
                z: -1.0,
            },
            max: LtMlsPoint {
                x: 5.0,
                y: 2.0,
                z: 2.0,
            },
            ..LtMlsMetricConfig::default()
        },
        regions: std::ptr::null(),
        regions_len: 0,
        preblocked: std::ptr::null(),
        preblocked_len: 0,
        cancel: None,
        context: std::ptr::null_mut(),
    };
    let mut route = LtMlsPoseBuffer::default();
    assert_eq!(
        unsafe {
            lt_mls_artifact_query_metric(&handle, start, goal, 4, 5000, &geometry, &mut route)
        },
        0
    );
    let poses = unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
    let last = poses.last().unwrap().point;
    assert!((last.x - goal.point.x).abs() < 1e-6);
    assert!((last.y - goal.point.y).abs() < 1e-6);
    assert!(
        (last.z - start.point.z).abs() < 1e-6,
        "expected terminal z to align to standing height {}, got {}",
        start.point.z,
        last.z
    );
    unsafe { lt_mls_free_pose_buffer(&mut route) };
}

#[test]
fn standing_height() {
    let mut occupied = Vec::new();
    for x in 0..24 {
        for y in -12..12 {
            let top = ((y as f64 + 0.5) * 55_f64.to_radians().tan()).round() as i32;
            for z in -20..top {
                occupied.push(SurfaceCell::new(x, y, z));
            }
        }
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 16,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            max_link_cells: 9,
            max_step_cells: 9,
            horizontal_hop_cells: 2,
            max_slope: 0.57735026,
            ..GraphConfig::default()
        },
    );
    let handle = LtMlsArtifactHandle { state, revision: 1 };
    for height in [0.535, 0.585] {
        let start = LtMlsPose {
            point: LtMlsPoint {
                x: 0.225,
                y: 0.025,
                z: height,
            },
            yaw: 0.0,
            has_yaw: 1,
        };
        let goal = LtMlsPose {
            point: LtMlsPoint {
                x: 0.975,
                ..start.point
            },
            ..start
        };
        let geometry = LtMlsGeometry {
            config: LtMlsMetricConfig {
                resolution: 0.05,
                robot_radius: 0.32,
                body_offset: 0.23,
                below: 0.05,
                above: 0.35,
                support_height: 0.435,
                support_tolerance: 0.1,
                ground_support: 1,
                actual_start: 1,
                start,
                max_step: 0.45,
                max_slope: 0.577350269,
                min: LtMlsPoint {
                    x: -1.0,
                    y: -1.0,
                    z: -2.0,
                },
                max: LtMlsPoint {
                    x: 3.0,
                    y: 1.0,
                    z: 2.0,
                },
                ..LtMlsMetricConfig::default()
            },
            regions: std::ptr::null(),
            regions_len: 0,
            preblocked: std::ptr::null(),
            preblocked_len: 0,
            cancel: None,
            context: std::ptr::null_mut(),
        };
        let checker = unsafe { metric_checker(&handle.state, &geometry) }.unwrap();
        assert!(checker.stance_allowed(start.point));
        assert!(checker.stance_allowed(goal.point));
        let mut route = LtMlsPoseBuffer::default();
        assert_eq!(
            unsafe {
                lt_mls_artifact_query_metric(
                    &handle, start, goal, 24, 10000, &geometry, &mut route,
                )
            },
            0
        );
        let poses = unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
        assert!(poses.iter().all(|p| checker.stance_allowed(p.point)));
        assert!(poses.windows(2).all(|w| {
            checker.segment_allowed(w[0].point, w[1].point)
                && checker.step_and_slope_allowed(w[0].point, w[1].point)
        }));
        assert!(poses
            .iter()
            .all(|pose| (pose.point.z - height).abs() < 1e-6));
        unsafe { lt_mls_free_pose_buffer(&mut route) };
    }
}

#[test]
fn surface_top_height() {
    for resolution in [0.1, 0.2] {
        for level in [-2, -1, 0, 7] {
            let cells = vec![SurfaceCell::new(0, 0, level), SurfaceCell::new(1, 0, level)];
            let mut state = PlannerState::from_graph(
                cells.clone(),
                Vec::new(),
                SurfaceGraph::default(),
                GraphConfig::default(),
            );
            state.set_geometry(cells, Vec::new(), SurfaceConfig::default());
            let handle = LtMlsArtifactHandle { state, revision: 1 };
            let top = (level + 1) as f64 * resolution;
            let start = LtMlsPose {
                point: LtMlsPoint {
                    x: 0.5 * resolution,
                    y: 0.5 * resolution,
                    z: top + 0.435,
                },
                ..LtMlsPose::default()
            };
            let goal = LtMlsPose {
                point: LtMlsPoint {
                    x: 1.5 * resolution,
                    ..start.point
                },
                ..LtMlsPose::default()
            };
            let geometry = LtMlsGeometry {
                config: LtMlsMetricConfig {
                    resolution,
                    robot_radius: 0.32,
                    body_offset: 0.23,
                    below: 0.05,
                    above: 0.35,
                    support_height: 0.435,
                    support_tolerance: 0.1,
                    ground_support: 1,
                    min: LtMlsPoint {
                        x: -1.0,
                        y: -1.0,
                        z: top - 1.0,
                    },
                    max: LtMlsPoint {
                        x: 2.0,
                        y: 2.0,
                        z: top + 2.0,
                    },
                    ..LtMlsMetricConfig::default()
                },
                regions: std::ptr::null(),
                regions_len: 0,
                preblocked: std::ptr::null(),
                preblocked_len: 0,
                cancel: None,
                context: std::ptr::null_mut(),
            };
            let mut route = LtMlsPoseBuffer::default();
            assert_eq!(
                unsafe {
                    lt_mls_artifact_query_metric(
                        &handle, start, goal, 0, 100, &geometry, &mut route,
                    )
                },
                0
            );
            let route_poses =
                unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
            assert!(route_poses
                .iter()
                .all(|pose| (pose.point.z - top - 0.435).abs() < 1e-12));
            unsafe { lt_mls_free_pose_buffer(&mut route) };
            let mut height = f64::NAN;
            assert_eq!(
                unsafe {
                    lt_mls_artifact_height(
                        &handle,
                        0,
                        0,
                        top - 0.25 * resolution,
                        0.3 * resolution,
                        resolution,
                        &mut height,
                    )
                },
                1
            );
            assert!((height - top).abs() < 1e-12);
            assert_eq!(
                unsafe {
                    lt_mls_artifact_height(
                        &handle,
                        0,
                        0,
                        top - 0.5 * resolution,
                        0.0,
                        resolution,
                        &mut height,
                    )
                },
                1
            );
            assert!((height - top).abs() < 1e-12);
            for (expected, tolerance, accepted) in [
                (top - 1.25 * resolution, 0.3 * resolution, 1),
                (top - 1.5 * resolution, 0.3 * resolution, 0),
                (top + 0.25 * resolution, 0.3 * resolution, 1),
                (top + 0.5 * resolution, 0.3 * resolution, 0),
            ] {
                assert_eq!(
                    unsafe {
                        lt_mls_artifact_height(
                            &handle,
                            0,
                            0,
                            expected,
                            tolerance,
                            resolution,
                            &mut height,
                        )
                    },
                    accepted
                );
                if accepted == 1 {
                    assert!((height - top).abs() < 1e-12);
                }
            }
        }
    }
}

#[test]
fn metric_route_turns_at_vertex_without_pivot() {
    let corners = [
        SurfaceCell::new(-10, 0, 4),
        SurfaceCell::new(0, 0, 4),
        SurfaceCell::new(0, 10, 4),
        SurfaceCell::new(-10, 10, 4),
    ];
    let mut cells = Vec::new();
    let mut edges = Vec::new();
    let mut corridor_pool = Vec::new();
    for (a, b) in [(0, 1), (1, 2), (0, 3), (3, 2)] {
        let from = corners[a];
        let to = corners[b];
        let corridor = (0..=10)
            .map(|i| {
                SurfaceCell::new(
                    from.x + (to.x - from.x) * i / 10,
                    from.y + (to.y - from.y) * i / 10,
                    4,
                )
            })
            .collect::<Vec<_>>();
        cells.extend_from_slice(&corridor);
        let corridor_offset = corridor_pool.len() as u32;
        let corridor_len = corridor.len() as u32;
        corridor_pool.extend_from_slice(&corridor);
        edges.push(Edge {
            a: a as u32,
            b: b as u32,
            cost: 10.0,
            corridor_offset,
            corridor_len,
        });
    }
    let graph = SurfaceGraph {
        nodes: corners
            .iter()
            .enumerate()
            .map(|(i, &cell)| Node { id: i as u32, cell })
            .collect(),
        edges,
        corridor_pool,
    };
    let mut state = PlannerState::from_graph(cells, Vec::new(), graph, GraphConfig::default());
    let original_graph = state.artifact.graph.clone();
    state.set_geometry(
        vec![SurfaceCell::new(3, 3, 4)],
        Vec::new(),
        SurfaceConfig::default(),
    );
    assert_eq!(state.artifact.graph, original_graph);
    let handle = LtMlsArtifactHandle { state, revision: 1 };
    let start = LtMlsPose {
        point: LtMlsPoint {
            x: -0.95,
            y: 0.05,
            z: 0.5,
        },
        ..LtMlsPose::default()
    };
    let goal = LtMlsPose {
        point: LtMlsPoint {
            x: 0.05,
            y: 1.05,
            z: 0.5,
        },
        ..LtMlsPose::default()
    };
    let geometry = LtMlsGeometry {
        config: LtMlsMetricConfig {
            resolution: 0.1,
            robot_radius: 0.05,
            body_offset: 0.4,
            below: 0.05,
            above: 0.35,
            min: LtMlsPoint {
                x: -2.0,
                y: -2.0,
                z: -2.0,
            },
            max: LtMlsPoint {
                x: 4.0,
                y: 4.0,
                z: 4.0,
            },
            ..LtMlsMetricConfig::default()
        },
        regions: std::ptr::null(),
        regions_len: 0,
        preblocked: std::ptr::null(),
        preblocked_len: 0,
        cancel: None,
        context: std::ptr::null_mut(),
    };
    let checker = unsafe { metric_checker(&handle.state, &geometry) }.unwrap();
    let world = |c: SurfaceCell| LtMlsPose {
        point: LtMlsPoint {
            x: (c.x as f64 + 0.5) * 0.1,
            y: (c.y as f64 + 0.5) * 0.1,
            z: 0.5,
        },
        ..LtMlsPose::default()
    };
    let first = query::plan(
        &handle.state,
        corners[0],
        corners[2],
        0,
        2000,
        true,
        |a, b, kind| {
            if kind == 3 {
                1
            } else {
                i32::from(
                    checker.segment_allowed(world(a).point, world(b).point)
                        && checker.step_and_slope_allowed(world(a).point, world(b).point),
                )
            }
        },
    )
    .unwrap();
    let first_poses = first.iter().copied().map(world).collect::<Vec<_>>();
    // A pivot at corner 1 would hit the wall cell; the shorter corner
    // route is kept because vertices are not in-place turns.
    assert!(first_poses.iter().all(|p| checker.stance_allowed(p.point)));
    let mut route = LtMlsPoseBuffer::default();
    let status = unsafe {
        lt_mls_artifact_query_metric(&handle, start, goal, 0, 2000, &geometry, &mut route)
    };
    assert_eq!(status, 0);
    let poses = unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
    assert!(poses
        .iter()
        .any(|p| (p.point.x - 0.05).abs() < 1e-12 && (p.point.y - 0.05).abs() < 1e-12));
    let checker = unsafe { metric_checker(&handle.state, &geometry) }.unwrap();
    assert!(poses.iter().all(|p| checker.stance_allowed(p.point)));
    assert!(poses.windows(2).all(|w| {
        checker.segment_allowed(w[0].point, w[1].point)
            && checker.step_and_slope_allowed(w[0].point, w[1].point)
    }));
    unsafe { lt_mls_free_pose_buffer(&mut route) };
    assert_eq!(
        unsafe {
            lt_mls_artifact_query_metric(&handle, start, goal, 0, 2, &geometry, &mut route)
        },
        2
    );
    assert_eq!(route.len, 0);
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
    let observed = vec![
        SurfaceCell::new(0, 0, 0),
        SurfaceCell::new(0, 0, 10),
        SurfaceCell::new(0, 0, 30),
        SurfaceCell::new(1, 0, 50),
    ];
    let inferred = vec![SurfaceCell::new(0, 0, 5)];
    let mut handle = LtMlsArtifactHandle {
        state: PlannerState::from_surface(observed.clone(), inferred, GraphConfig::default()),
        revision: 1,
    };
    handle
        .state
        .set_geometry(observed, Vec::new(), SurfaceConfig::default());
    for pass in 0..2 {
        for x in -1..=2 {
            for z in -1..=52 {
                let surface = &handle.state.artifact.surface;
                let expected = surface
                    .observed
                    .iter()
                    .chain(&surface.inferred)
                    .filter(|cell| cell.x == x && cell.y == 0 && cell.z <= z)
                    .map(|cell| cell.z)
                    .max();
                let mut found = -999;
                let status = unsafe { lt_mls_artifact_below(&handle, x, 0, z, &mut found) };
                assert_eq!(status, i32::from(expected.is_some()));
                if let Some(expected) = expected {
                    assert_eq!(found, expected);
                }
            }
        }
        if pass == 0 {
            handle.state.update_region(
                RegionBounds::new(0, 0, 0, 0, 8, 14),
                &[SurfaceCell::new(0, 0, 12)],
                &[],
            ).unwrap();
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
fn zero_support_height_and_start_nogo_rejection() {
    let cells: Vec<_> = (0..6).map(|x| SurfaceCell::new(x, 0, 0)).collect();
    let state = PlannerState::from_graph(
        cells.clone(),
        Vec::new(),
        build_graph(&cells, GraphConfig::default()),
        GraphConfig::default(),
    );
    let handle = LtMlsArtifactHandle { state, revision: 1 };
    let start = LtMlsPose {
        point: LtMlsPoint {
            x: 0.1,
            y: 0.1,
            z: 0.2,
        },
        ..LtMlsPose::default()
    };
    let goal = LtMlsPose {
        point: LtMlsPoint {
            x: 0.9,
            y: 0.1,
            z: 0.2,
        },
        ..LtMlsPose::default()
    };
    let mut geometry = LtMlsGeometry {
        config: LtMlsMetricConfig {
            resolution: 0.2,
            robot_radius: 0.15,
            below: 0.1,
            above: 0.2,
            support_height: 0.0,
            ground_support: 1,
            min: LtMlsPoint {
                x: -1.0,
                y: -1.0,
                z: -1.0,
            },
            max: LtMlsPoint {
                x: 2.0,
                y: 2.0,
                z: 2.0,
            },
            ..LtMlsMetricConfig::default()
        },
        regions: std::ptr::null(),
        regions_len: 0,
        preblocked: std::ptr::null(),
        preblocked_len: 0,
        cancel: None,
        context: std::ptr::null_mut(),
    };
    let mut route = LtMlsPoseBuffer::default();
    assert_eq!(
        unsafe {
            lt_mls_artifact_query_metric(&handle, start, goal, 2, 200, &geometry, &mut route)
        },
        0
    );
    unsafe { lt_mls_free_pose_buffer(&mut route) };

    let nogo = [LtMlsMetricRegion {
        min: LtMlsPoint {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        max: LtMlsPoint {
            x: 0.2,
            y: 0.2,
            z: 0.5,
        },
    }];
    geometry.regions = nogo.as_ptr();
    geometry.regions_len = nogo.len() as u64;
    assert_eq!(
        unsafe {
            lt_mls_artifact_query_metric(&handle, start, goal, 4, 200, &geometry, &mut route)
        },
        4
    );
    assert_eq!(route.failure_stage, LT_MLS_QUERY_START_ATTACH);
    unsafe { lt_mls_free_pose_buffer(&mut route) };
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
fn incremental_graph_repairs_edges_inside_window() {
    let cells = (0..12)
        .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
        .collect::<Vec<_>>();
    let config = GraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 1,
        ..GraphConfig::default()
    };
    let mut graph = IncrementalGraph::from_cells(&cells, config);
    let original_edge_ids = graph.edge_ids().collect::<HashSet<_>>();
    let mut updated = cells.clone();
    updated.retain(|cell| cell.x != 5 || cell.y != 1);
    let report = graph.update(&updated, RegionBounds::new(5, 5, 1, 1, 0, 0), config);
    assert!(report.local_repair);
    assert!(report.changed_cells > 0);
    assert!(report.invalidated_edges > 0);
    assert!(graph.cells.contains(&SurfaceCell::new(4, 1, 0)));
    assert!(!graph.cells.contains(&SurfaceCell::new(5, 1, 0)));
    assert!(graph.edge_ids().any(|id| original_edge_ids.contains(&id)));
    assert!(graph.edges_iter().all(|edge| edge.id
        == crate::stable_graph::edge_id(edge.from, edge.to)
        && !edge.corridor.is_empty()));
}

#[test]
fn incremental_graph_preserves_unchanged_node_cells() {
    let cells = (0..24)
        .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
        .collect::<Vec<_>>();
    let config = GraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 1,
        ..GraphConfig::default()
    };
    let mut graph = IncrementalGraph::from_cells(&cells, config);
    let original_ids = graph
        .nodes_iter()
        .map(|node| (node.cell, node.id))
        .collect::<HashMap<_, _>>();
    let original_nodes = graph
        .nodes_iter()
        .map(|node| (node.id, node.cell))
        .collect::<HashMap<_, _>>();
    let outside_edges = graph
        .edges_iter()
        .filter(|edge| {
            let Some(&from) = original_nodes.get(&edge.from) else {
                return false;
            };
            let Some(&to) = original_nodes.get(&edge.to) else {
                return false;
            };
            from.x.max(to.x) <= 5 || from.x.min(to.x) >= 17
        })
        .map(|edge| (edge.id, edge))
        .collect::<Vec<_>>();
    let mut updated = cells.clone();
    updated.retain(|cell| !(cell.x == 11 && cell.y == 1));
    graph.update(&updated, RegionBounds::new(11, 11, 1, 1, 0, 0), config);
    for node in graph.nodes_iter() {
        if let Some(&id) = original_ids.get(&node.cell) {
            assert_eq!(node.id, id, "regional repair changed a stable node id");
        }
    }
    for (id, edge) in outside_edges {
        assert_eq!(
            graph.edge(id),
            Some(edge),
            "regional repair changed an outside edge"
        );
    }
    assert!(
        graph_route_limited(
            &graph.to_surface_graph(),
            SurfaceCell::new(0, 1, 0),
            SurfaceCell::new(23, 1, 0),
            None,
            None,
        )
        .is_some(),
        "regional Voronoi repair dropped a valid boundary route"
    );
}

#[test]
fn incremental_graph_falls_back_when_update_removes_the_local_graph() {
    let cells = (0..4)
        .map(|x| SurfaceCell::new(x, 0, 0))
        .collect::<Vec<_>>();
    let config = GraphConfig {
        node_spacing_cells: 1,
        max_link_cells: 1,
        ..GraphConfig::default()
    };
    let mut graph = IncrementalGraph::from_cells(&cells, config);
    let report = graph.update(&[], RegionBounds::new(0, 3, 0, 0, 0, 0), config);
    assert!(report.global_fallback);
    assert!(!report.local_repair);
    assert!(graph.nodes_empty());
    assert!(graph.edges_empty());
}

#[test]
fn update_region_matches_full_surface_rebuild_and_reuses_nodes() {
    let mut occupied = Vec::new();
    for x in 0..10 {
        for y in 0..3 {
            occupied.push(SurfaceCell::new(x, y, 0));
        }
    }
    let surface_config = SurfaceConfig::default();
    let graph_config = GraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 1,
        ..GraphConfig::default()
    };
    let mut artifact = build_artifact(&occupied, surface_config, graph_config);
    let mut known_free = Vec::new();
    let old_ids: HashMap<SurfaceCell, u32> = artifact
        .graph
        .nodes
        .iter()
        .map(|node| (node.cell, node.id))
        .collect();
    let mut incremental_graph = IncrementalGraph::from_cells(
        &artifact
            .surface
            .observed
            .iter()
            .chain(artifact.surface.inferred.iter())
            .copied()
            .collect::<Vec<_>>(),
        graph_config,
    );

    let report = update_region(
        &mut artifact,
        &mut occupied,
        &mut known_free,
        RegionBounds::new(2, 2, 1, 1, 0, 0),
        &[],
        &[],
        surface_config,
        graph_config,
        &mut incremental_graph,
    );
    let expected = build_artifact(&occupied, surface_config, graph_config);
    assert_eq!(artifact.surface, expected.surface);
    assert!(!report.graph_rebuilt_globally);
    assert!(report.affected_nodes > 0);
    assert!(report.route_replan_required);
    assert!(report.preserved_nodes > 0);
    assert!(report.reused_nodes > 0);
    for node in &artifact.graph.nodes {
        if let Some(&old_id) = old_ids.get(&node.cell) {
            assert_eq!(node.id, old_id);
        }
    }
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
    assert!(state.incremental_graph.is_none());
    let mut eager = PlannerState::new(
        state.occupied.clone(),
        state.known_free.clone(),
        state.surface_config,
        state.graph_config,
    );
    eager.incremental_graph = Some(IncrementalGraph::from_cells(
        &graph_cells(&eager.artifact.surface),
        eager.graph_config,
    ));
    let expected_report = eager
        .update_region(RegionBounds::new(1, 1, 1, 1, 0, 0), &[], &[])
        .unwrap();
    let report = state
        .update_region(RegionBounds::new(1, 1, 1, 1, 0, 0), &[], &[])
        .unwrap();
    assert!(state.incremental_graph.is_some());
    assert_eq!(report, expected_report);
    assert_eq!(state.artifact, eager.artifact);
    let start = SurfaceCell::new(0, 0, 0);
    let goal = SurfaceCell::new(3, 2, 0);
    let route = graph_route(&state.artifact.graph, start, goal).unwrap();
    assert_eq!(
        route,
        graph_route(&eager.artifact.graph, start, goal).unwrap()
    );
    assert!(!report.graph_rebuilt_globally);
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
    for state in [surface, restored] {
        let before = state.artifact.clone();
        let mut handle = LtMlsArtifactHandle { state, revision: 7 };
        assert!(handle
            .state
            .update_region(RegionBounds::new(0, 0, 0, 0, 0, 0), &[], &[])
            .is_err());
        let free = LtMlsCell { x: 0, y: 0, z: 0 };
        let mut report = LtMlsUpdateReport {
            revision: 99,
            ..LtMlsUpdateReport::default()
        };
        let status = unsafe {
            lt_mls_artifact_update(
                &mut handle,
                LtMlsRegion::default(),
                std::ptr::null(),
                0,
                &free,
                1,
                &mut report,
            )
        };
        assert_eq!(status, -2);
        assert_eq!(handle.state.artifact, before);
        assert!(handle.state.incremental_graph.is_none());
        assert_eq!(handle.revision, 7);
        assert_eq!(report.revision, 99);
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
        let full =
            extract_surfaces(state.occupied(), surface_config);
        assert_eq!(
            state.artifact().surface,
            full,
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
        assert_eq!(state.known_free(), free.as_slice());
        assert_eq!(state.occupied().contains(&hole), occupied.contains(&hole));
        let full =
            extract_surfaces(state.occupied(), surface_config);
        assert_eq!(state.artifact().surface, full);
    }
}

#[test]
fn restored_ids() {
    let cells = (0..24)
        .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
        .collect::<Vec<_>>();
    let config = GraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 1,
        ..GraphConfig::default()
    };
    let mut graph = build_graph(&cells, config);
    for node in &mut graph.nodes {
        node.id += 100;
    }
    for edge in &mut graph.edges {
        edge.a += 100;
        edge.b += 100;
    }
    let original_ids = graph
        .nodes
        .iter()
        .map(|node| (node.cell, node.id))
        .collect::<HashMap<_, _>>();
    let mut state = PlannerState::from_graph(cells.clone(), Vec::new(), graph, config);
    assert!(state.incremental_graph.is_none());
    state.set_geometry(cells, Vec::new(), SurfaceConfig::default());
    state.update_region(RegionBounds::new(11, 11, 1, 1, 0, 0), &[], &[]).unwrap();
    assert!(state.incremental_graph.is_some());
    for node in &state.artifact.graph.nodes {
        if let Some(&id) = original_ids.get(&node.cell) {
            assert_eq!(node.id, id);
        }
    }
}

#[test]
fn ffi_create_from_pcd_bounds_and_ground_query() {
    let mut pcd = String::from(
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
    );
    for ix in 0..10 {
        for iy in 0..6 {
            pcd.push_str(&format!(
                "{:.2} {:.2} 0.05\n",
                ix as f64 * 0.2 + 0.1,
                iy as f64 * 0.2 + 0.1
            ));
        }
    }
    let path = std::env::temp_dir().join(format!(
        "lingtu_mls_ffi_test_{}.pcd",
        std::process::id()
    ));
    std::fs::write(&path, pcd.as_bytes()).unwrap();
    let c_path = std::ffi::CString::new(path.to_str().unwrap()).unwrap();
    let surface_cfg = LtMlsConfig {
        clearance_cells: 3,
        closing_passes: 0,
        closing_radius_cells: 0.0,
    };
    let graph_cfg = LtMlsGraphConfig {
        node_spacing_cells: 2,
        max_link_cells: 2,
        wall_clearance_cells: 0,
        wall_buffer_cells: 0,
        wall_buffer_weight: 0.0,
        step_penalty_weight: 0.0,
        max_slope: 0.57735,
        max_step_cells: 2,
        horizontal_hop_cells: 2,
    };
    let mut handle: *mut LtMlsArtifactHandle = std::ptr::null_mut();
    let status = unsafe {
        lt_mls_artifact_create_from_pcd(
            c_path.as_ptr(),
            0.20,
            &surface_cfg,
            &graph_cfg,
            7,
            &mut handle,
        )
    };
    let _ = std::fs::remove_file(&path);
    assert_eq!(status, 0);
    assert!(!handle.is_null());

    let mut bounds = LtMlsMetricRegion::default();
    assert_eq!(unsafe { lt_mls_artifact_bounds(handle, &mut bounds) }, 1);
    assert!((bounds.min.x - 0.1).abs() < 1e-6);
    assert!((bounds.max.x - 1.9).abs() < 1e-6);

    let gcfg = LtMlsGroundConfig {
        robot_radius: 0.15,
        ..LtMlsGroundConfig::default()
    };
    let start = LtMlsPose {
        point: LtMlsPoint {
            x: 0.1,
            y: 0.5,
            z: 0.00,
        },
        yaw: 0.0,
        has_yaw: 0,
    };
    let goal = LtMlsPose {
        point: LtMlsPoint {
            x: 1.9,
            y: 0.5,
            z: 0.00,
        },
        yaw: 1.5,
        has_yaw: 1,
    };
    let mut out = LtMlsPoseBuffer::default();
    let qstatus = unsafe {
        lt_mls_artifact_query_ground(
            handle,
            start,
            goal,
            &gcfg,
            std::ptr::null(),
            0,
            None,
            std::ptr::null_mut(),
            &mut out,
        )
    };
    assert_eq!(qstatus, 0);
    assert_eq!(out.len, 2);
    let poses = unsafe { std::slice::from_raw_parts(out.ptr, out.len as usize) };
    assert!((poses[0].point.z - 0.00).abs() < 1e-6);
    assert!((poses[1].point.z - 0.00).abs() < 1e-6);
    assert_eq!(poses[1].has_yaw, 1);

    // Dynamic blocked region forces a detour via the exact same FFI call.
    let blocked = [LtMlsMetricRegion {
        min: LtMlsPoint {
            x: 0.8,
            y: 0.3,
            z: 0.0,
        },
        max: LtMlsPoint {
            x: 1.2,
            y: 0.7,
            z: 1.0,
        },
    }];
    let qstatus2 = unsafe {
        lt_mls_artifact_query_ground(
            handle,
            start,
            goal,
            &gcfg,
            blocked.as_ptr(),
            blocked.len() as u64,
            None,
            std::ptr::null_mut(),
            &mut out,
        )
    };
    assert_eq!(qstatus2, 0);
    assert!(out.len > 2);

    unsafe {
        lt_mls_free_pose_buffer(&mut out);
        lt_mls_artifact_free(handle);
    }
}

#[test]
fn ffi_cache_save_load_and_column_grid_occupied_lookup() {
    assert_eq!(lt_mls_abi_version(), LT_MLS_ABI_VERSION);
    assert_eq!(LT_MLS_ABI_VERSION, 14);
    let occupied = (0..8)
        .flat_map(|x| (0..6).map(move |y| SurfaceCell::new(x, y, 0)))
        .chain([SurfaceCell::new(3, 3, 5), SurfaceCell::new(3, 3, 10)])
        .collect();
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 2,
            wall_clearance_cells: 1,
            ..GraphConfig::default()
        },
    );
    let handle = LtMlsArtifactHandle { state, revision: 9 };

    // ColumnGrid lookup in lt_mls_artifact_occupied.
    unsafe {
        assert_eq!(lt_mls_artifact_occupied(&handle, 3, 3, 5, 5), 1);
        assert_eq!(lt_mls_artifact_occupied(&handle, 3, 3, 4, 6), 1);
        assert_eq!(lt_mls_artifact_occupied(&handle, 3, 3, 6, 9), 0);
        assert_eq!(lt_mls_artifact_occupied(&handle, 3, 3, 9, 10), 1);
        assert_eq!(lt_mls_artifact_occupied(&handle, 3, 3, 6, 4), 0);
        assert_eq!(lt_mls_artifact_occupied(&handle, 99, 99, -10, 10), 0);
    }

    let cache_path = std::env::temp_dir().join(format!(
        "lingtu_mls_ffi_cache_{}.bin",
        std::process::id()
    ));
    let c_path = std::ffi::CString::new(cache_path.to_str().unwrap()).unwrap();
    let map_id = std::ffi::CString::new("campus_f1").unwrap();
    let frame_id = std::ffi::CString::new("map").unwrap();
    let profile = [0.20_f64, 0.25, 0.45];
    let meta = LtMlsCacheMeta {
        map_id: map_id.as_ptr(),
        content_epoch: 11,
        frame_id: frame_id.as_ptr(),
        source_file_size: 4096,
        source_mtime_ns: 123456789,
        profile: profile.as_ptr(),
        profile_len: profile.len() as u64,
    };
    assert_eq!(
        unsafe { lt_mls_artifact_save_file(&handle, c_path.as_ptr(), &meta) },
        0
    );

    let mut loaded: *mut LtMlsArtifactHandle = std::ptr::null_mut();
    assert_eq!(
        unsafe { lt_mls_artifact_load_file(c_path.as_ptr(), &meta, &mut loaded) },
        0
    );
    assert!(!loaded.is_null());
    unsafe {
        assert_eq!(lt_mls_artifact_occupied(loaded, 3, 3, 5, 5), 1);
        assert_eq!(lt_mls_artifact_occupied(loaded, 3, 3, 6, 9), 0);
        lt_mls_artifact_free(loaded);
    }

    // Mismatch returns 1 and leaves out null.
    let mut wrong_meta = meta;
    wrong_meta.content_epoch = 12;
    loaded = std::ptr::null_mut();
    assert_eq!(
        unsafe { lt_mls_artifact_load_file(c_path.as_ptr(), &wrong_meta, &mut loaded) },
        1
    );
    assert!(loaded.is_null());

    let _ = std::fs::remove_file(&cache_path);
}

#[test]
fn metric_query_accepts_exact_f64_min_bound_at_point_nine() {
    let occupied: Vec<_> = (9..=20)
        .flat_map(|x| (-2..=2).map(move |y| SurfaceCell::new(x, y, 0)))
        .collect();
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 5,
            ..SurfaceConfig::default()
        },
        GraphConfig::default(),
    );
    let handle = LtMlsArtifactHandle { state, revision: 1 };
    let start = LtMlsPose {
        point: LtMlsPoint {
            x: 0.90,
            y: 0.05,
            z: 0.45,
        },
        ..LtMlsPose::default()
    };
    let goal = LtMlsPose {
        point: LtMlsPoint {
            x: 1.90,
            y: 0.05,
            z: 0.45,
        },
        ..LtMlsPose::default()
    };
    let geometry = LtMlsGeometry {
        config: LtMlsMetricConfig {
            resolution: 0.10,
            robot_radius: 0.05,
            below: 0.05,
            above: 0.30,
            support_height: 0.35,
            support_tolerance: 0.05,
            max_step: 0.30,
            ground_support: 1,
            actual_start: 1,
            start,
            min: LtMlsPoint {
                x: 0.90,
                y: -0.20,
                z: 0.0,
            },
            max: LtMlsPoint {
                x: 2.10,
                y: 0.30,
                z: 2.0,
            },
            ..LtMlsMetricConfig::default()
        },
        regions: std::ptr::null(),
        regions_len: 0,
        preblocked: std::ptr::null(),
        preblocked_len: 0,
        cancel: None,
        context: std::ptr::null_mut(),
    };
    let mut route = LtMlsPoseBuffer::default();
    let status = unsafe {
        lt_mls_artifact_query_metric(&handle, start, goal, 0, 5000, &geometry, &mut route)
    };
    assert_eq!(status, 0);
    let poses = unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
    assert_eq!(poses.first().unwrap().point.x, 0.90);
    assert_eq!(poses.last().unwrap().point.x, 1.90);
    unsafe { lt_mls_free_pose_buffer(&mut route) };
}

#[test]
fn ffi_project_slice_matches_cell_by_cell_and_o1_geometry_queries() {
    let mut occupied = Vec::new();
    for x in -8..=8 {
        for y in -6..=6 {
            // Leave a 1-cell hole at (0, 0) on lower floor (repaired by closing)
            // and a large unsupported hole in (-6..=-4, -4..=-2).
            let big_hole = (-6..=-4).contains(&x) && (-4..=-2).contains(&y);
            let small_hole = x == 0 && y == 0;
            if !big_hole && !small_hole {
                occupied.push(SurfaceCell::new(x, y, -1));
            }
            occupied.push(SurfaceCell::new(x, y, 10));
        }
    }
    // Wall at x = 4, y = -2..=2, z = 0..=2 and overhead block at (-2, 2, 1).
    for y in -2..=2 {
        for z in 0..=2 {
            occupied.push(SurfaceCell::new(4, y, z));
        }
    }
    occupied.push(SurfaceCell::new(-2, 2, 1));

    let state = PlannerState::new(
        occupied.clone(),
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            closing_passes: 1,
            closing_radius_cells: 1.0,
        },
        GraphConfig::default(),
    );
    let handle = LtMlsArtifactHandle { state, revision: 1 };

    // Verify O(1) below, occupied_below, region_occupied, and height against brute force.
    for x in -8..=8 {
        for y in -6..=6 {
            let mut got_occ_below = 0i32;
            let st = unsafe { lt_mls_artifact_occupied_below(&handle, x, y, 5, &mut got_occ_below) };
            let exp_occ_below = occupied
                .iter()
                .filter(|c| c.x == x && c.y == y && c.z < 5)
                .map(|c| c.z)
                .max();
            assert_eq!(st, i32::from(exp_occ_below.is_some()));
            if let Some(v) = exp_occ_below {
                assert_eq!(got_occ_below, v);
            }
        }
    }
    unsafe {
        assert_eq!(
            lt_mls_artifact_region_occupied(
                &handle,
                LtMlsRegion {
                    min_x: 4,
                    max_x: 4,
                    min_y: 0,
                    max_y: 0,
                    min_z: 1,
                    max_z: 2
                }
            ),
            1
        );
        assert_eq!(
            lt_mls_artifact_region_occupied(
                &handle,
                LtMlsRegion {
                    min_x: -6,
                    max_x: -5,
                    min_y: -4,
                    max_y: -3,
                    min_z: -1,
                    max_z: 5
                }
            ),
            0
        );
    }

    let res = 0.20_f64;
    let rows = 13i32;
    let cols = 17i32;
    for &(ground_support, body_collision, ref_z_cell, low_z, high_z) in &[
        (1u8, 1u8, 0i32, 0i32, 2i32),
        (1u8, 0u8, 0i32, 0i32, 2i32),
        (0u8, 1u8, 0i32, 1i32, 2i32), // ref_z_cell outside [low_z, high_z]
        (0u8, 0u8, 1i32, 0i32, 2i32),
    ] {
        let cfg = LtMlsSliceConfig {
            min_x: -8,
            min_y: -6,
            ref_z_cell,
            low_z,
            high_z,
            rows,
            cols,
            resolution: res,
            robot_radius: 0.25,
            expected_ground: 0.0,
            support_tolerance: 0.20,
            ground_support,
            body_collision,
        };
        let mut batched = vec![99u8; (rows * cols) as usize];
        let status = unsafe {
            lt_mls_artifact_project_slice(
                &handle,
                &cfg,
                None,
                std::ptr::null_mut(),
                batched.as_mut_ptr(),
                batched.len() as u64,
            )
        };
        assert_eq!(status, 0);

        // Reference cell-by-cell projection via lt_mls_artifact_occupied + lt_mls_artifact_height.
        let radius_cells = ((cfg.robot_radius / res - 1e-9).ceil() as i32).max(0);
        let radius_sq = cfg.robot_radius * cfg.robot_radius;
        let mut expected = vec![0u8; (rows * cols) as usize];
        for row in 0..rows {
            for col in 0..cols {
                let x = cfg.min_x + col;
                let y = cfg.min_y + row;
                let mut h = 0.0;
                let supported = ground_support == 0
                    || unsafe {
                        lt_mls_artifact_height(
                            &handle,
                            x,
                            y,
                            cfg.expected_ground,
                            cfg.support_tolerance,
                            res,
                            &mut h,
                        )
                    } == 1;
                let mut blocked =
                    unsafe { lt_mls_artifact_occupied(&handle, x, y, ref_z_cell, ref_z_cell) }
                        != 0;
                if !blocked && body_collision != 0 {
                    'outer: for dx in -radius_cells..=radius_cells {
                        for dy in -radius_cells..=radius_cells {
                            if (dx as f64 * res).powi(2) + (dy as f64 * res).powi(2)
                                > radius_sq + 1e-9
                            {
                                continue;
                            }
                            for gz in low_z..=high_z {
                                if unsafe {
                                    lt_mls_artifact_occupied(&handle, x + dx, y + dy, gz, gz)
                                } != 0
                                {
                                    blocked = true;
                                    break 'outer;
                                }
                            }
                        }
                    }
                }
                expected[(row * cols + col) as usize] = if !blocked && supported {
                    1
                } else if blocked {
                    2
                } else {
                    0
                };
            }
        }
        assert_eq!(
            batched, expected,
            "slice parity mismatch gs={ground_support} bc={body_collision} ref={ref_z_cell}"
        );
    }

    // Cancellation returns 3 cleanly.
    unsafe extern "C" fn always_cancel(_: *mut std::ffi::c_void) -> i32 {
        1
    }
    let cfg = LtMlsSliceConfig {
        min_x: -8,
        min_y: -6,
        ref_z_cell: 0,
        low_z: 0,
        high_z: 2,
        rows,
        cols,
        resolution: res,
        robot_radius: 0.25,
        expected_ground: 0.0,
        support_tolerance: 0.20,
        ground_support: 1,
        body_collision: 1,
    };
    let mut buf = vec![0u8; (rows * cols) as usize];
    let cancelled = unsafe {
        lt_mls_artifact_project_slice(
            &handle,
            &cfg,
            Some(always_cancel),
            std::ptr::null_mut(),
            buf.as_mut_ptr(),
            buf.len() as u64,
        )
    };
    assert_eq!(cancelled, 3);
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

fn dist3(a: LtMlsPoint, b: LtMlsPoint) -> f64 {
    (a.x - b.x).hypot(a.y - b.y).hypot(a.z - b.z)
}

fn polyline_len(route: &[LtMlsPose]) -> f64 {
    route.windows(2).map(|w| dist3(w[0].point, w[1].point)).sum()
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
    let ext = [planner::LtMlsExternalBlockedRegion {
        center: LtMlsPoint { x: 0.025, y: 0.025, z: 0.025 },
        radius_xy_m: 0.10,
        min_z: 0.0,
        max_z: 0.05,
    }];
    assert!(planner::is_external_preblocked_at(&two_cfg, 0.05, &ext, LtMlsPoint { x: 0.025, y: 0.025, z: 0.025 }));
    assert!(!planner::is_external_preblocked_at(&two_cfg, 0.05, &ext, LtMlsPoint { x: 0.025, y: 0.025, z: 1.025 }));
    let nogo = [LtMlsMetricRegion {
        min: LtMlsPoint { x: -0.05, y: -0.05, z: -0.05 },
        max: LtMlsPoint { x: 0.05, y: 0.05, z: 0.10 },
    }];
    assert!(planner::no_go_intersects(&two_cfg, 0.05, &nogo, LtMlsPoint { x: -0.2, y: 0.0, z: 0.025 }, LtMlsPoint { x: 0.2, y: 0.0, z: 0.025 }, 0.155));
    assert!(!planner::no_go_intersects(&two_cfg, 0.05, &nogo, LtMlsPoint { x: -0.2, y: 0.0, z: 1.025 }, LtMlsPoint { x: 0.2, y: 0.0, z: 1.025 }, 0.155));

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
#[test]
fn slice_bounds_and_ieee_edges() {
    // 1. PCD boundary cells at {0.05, 0.15, 0.30} with res=0.10 stay inside bounds & 3x3 slice.
    let mut pcd = String::from(
        "VERSION 0.7\nFIELDS x y z\nSIZE 8 8 8\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
    );
    for x in [0.05, 0.15, 0.30] {
        for y in [0.05, 0.15, 0.30] {
            pcd.push_str(&format!("{x} {y} 0.0\n"));
        }
    }
    let mut cfg = session::default_planner_config();
    cfg.body_collision = 0;
    cfg.ground_support = 1;
    cfg.direct_support_only = 1;
    cfg.surface_closing_radius_m = 0.0;
    cfg.support_height_m = 0.0;
    let (sc, gc) = planner::derive_surface_and_graph_config(&cfg, 0.10).unwrap();
    let st = PlannerState::from_pcd_bytes(
        pcd.as_bytes(),
        0.10,
        SurfaceConfig { clearance_cells: sc.clearance_cells, closing_passes: sc.closing_passes, closing_radius_cells: sc.closing_radius_cells },
        GraphConfig { node_spacing_cells: gc.node_spacing_cells, max_link_cells: gc.max_link_cells, wall_clearance_cells: gc.wall_clearance_cells, wall_buffer_cells: gc.wall_buffer_cells, wall_buffer_weight: gc.wall_buffer_weight, step_penalty_weight: gc.step_penalty_weight, max_slope: gc.max_slope, max_step_cells: gc.max_step_cells, horizontal_hop_cells: gc.horizontal_hop_cells },
    ).unwrap();
    let bounds = planner::compute_metric_bounds(&st, &cfg, 0.10).unwrap();
    assert!((bounds.min.x - 0.0).abs() < 1e-9 && (bounds.max.x - 0.30).abs() < 1e-9);
    assert!((bounds.min.z - (-0.10)).abs() < 1e-9);
    assert_eq!(st.artifact().surface.observed.len(), 9);
    for &cell in &st.artifact().surface.observed {
        assert!(planner::is_inside_metric_bounds(bounds, cell, 0.10));
    }
    let (cells, _, rows, cols, status) =
        planner::project_planning_slice(&st, &cfg, 0.10, Some(bounds), 0.05, 250_000, &[], &[], || false).unwrap();
    assert_eq!((status, rows, cols), (planner::LT_MLS_SLICE_OK, 3, 3));
    assert!(cells.iter().all(|&v| v == 1));

    // 2. IEEE-754 high_z = floor(0.35/0.05 + 1e-9) = 7 and low_z = floor((0.35-0.20)/0.05 + 1e-9) = 3.
    let mut bcells: Vec<_> = (-4..=4).flat_map(|x| (-4..=4).map(move |y| SurfaceCell::new(x, y, -3))).collect();
    bcells.push(SurfaceCell::new(0, 0, 7));
    let mut scfg = session::default_planner_config();
    scfg.body_collision = 1;
    scfg.ground_support = 0;
    scfg.robot_radius = 0.04;
    scfg.support_height_m = 0.35;
    scfg.body_clearance_below_m = 0.05;
    scfg.body_clearance_above_m = 0.35;
    let (hs, hb) = planner_state_from_cells(bcells, Vec::new(), &scfg, 0.05);
    let (hc, horig, _, hcols, hst) =
        planner::project_planning_slice(&hs, &scfg, 0.05, hb, 0.0, 250_000, &[], &[], || false).unwrap();
    assert_eq!(hst, planner::LT_MLS_SLICE_OK);
    let sample = |buf: &[u8], orig: LtMlsPoint, cols: i32, r: f64, x: f64, y: f64| {
        let c = ((x - orig.x) / r).floor() as usize;
        let row = ((y - orig.y) / r).floor() as usize;
        buf[row * cols as usize + c]
    };
    assert_eq!(sample(&hc, horig, hcols, 0.05, 0.125, 0.025), 1);
    assert_eq!(sample(&hc, horig, hcols, 0.05, 0.025, 0.025), 2);

    let mut lcells: Vec<_> = (-4..=4).flat_map(|x| (-4..=4).map(move |y| SurfaceCell::new(x, y, 2))).collect();
    lcells.push(SurfaceCell::new(2, 0, 3));
    scfg.body_clearance_below_m = 0.20;
    let (ls, lb) = planner_state_from_cells(lcells, Vec::new(), &scfg, 0.05);
    let (lc, lorig, _, lcols, lst) =
        planner::project_planning_slice(&ls, &scfg, 0.05, lb, 0.35, 250_000, &[], &[], || false).unwrap();
    assert_eq!(lst, planner::LT_MLS_SLICE_OK);
    assert_eq!(sample(&lc, lorig, lcols, 0.05, 0.025, 0.025), 1);
    assert_eq!(sample(&lc, lorig, lcols, 0.05, 0.125, 0.025), 2);

    // 3. Negative cell bounds (-197..=-160 at res=0.10) preserve exact 38x3 column count.
    let neg: Vec<_> = (-197..=-160).flat_map(|x| (0..=2).map(move |y| SurfaceCell::new(x, y, -1))).collect();
    scfg.body_collision = 0;
    let (ns, nb) = planner_state_from_cells(neg, Vec::new(), &scfg, 0.10);
    let (_, _, nrows, ncols, nst) =
        planner::project_planning_slice(&ns, &scfg, 0.10, nb, 0.05, 250_000, &[], &[], || false).unwrap();
    assert_eq!((nst, ncols, nrows), (planner::LT_MLS_SLICE_OK, 38, 3));
}

// Migrated from test_route_smoothing (wall cost, measured height, step corners, cancellation).
#[test]
fn smoothing_cost_and_endpoints() {
    let flat_clear = |_: LtMlsPose, _: LtMlsPose| true;
    let wall = |a: LtMlsPose, b: LtMlsPose| {
        let count = ((dist3(a.point, b.point) / 0.005).ceil() as i32).max(1);
        for i in 0..=count {
            let t = f64::from(i) / f64::from(count);
            let x = a.point.x + t * (b.point.x - a.point.x);
            let y = a.point.y + t * (b.point.y - a.point.y);
            if x.abs() <= 0.4 && y.abs() <= 0.4 {
                return false;
            }
        }
        true
    };
    let detour = [pt_pose(-1.0, 0.0, 0.35), pt_pose(-1.0, 1.0, 0.35), pt_pose(1.0, 1.0, 0.35), pt_pose(1.0, 0.0, 0.35)];

    let wall_cost = |a: LtMlsPose, b: LtMlsPose| {
        let dx = b.point.x - a.point.x;
        let dy = b.point.y - a.point.y;
        let t = (-(a.point.x * dx + a.point.y * dy) / (dx * dx + dy * dy)).clamp(0.0, 1.0);
        let d = (a.point.x + t * dx).hypot(a.point.y + t * dy);
        dist3(a.point, b.point) + if d < 0.7 { 100.0 } else { 0.0 }
    };
    let pref = smoothing::smooth_route(&detour, flat_clear, Some(|p: LtMlsPose| Some(p.point.z)), || false, Some(wall_cost));
    let pref_cost: f64 = pref.windows(2).map(|w| wall_cost(w[0], w[1])).sum();
    assert!(pref.len() > 2 && pref_cost <= polyline_len(&detour) + 1e-8);

    // Measured flat height is preserved rather than replaced with nominal.
    let measured_flat = [pt_pose(-1.0, 0.0, -0.01), pt_pose(-0.5, 0.0, 0.025), pt_pose(0.5, 0.0, 0.025), pt_pose(1.0, 0.0, -0.01)];
    let mres = smoothing::smooth_route(&measured_flat, flat_clear, Some(|_: LtMlsPose| Some(0.025)), || false, None::<fn(LtMlsPose, LtMlsPose) -> f64>);
    assert!(mres.iter().all(|p| (p.point.z + 0.01).abs() < 1e-8));

    // Endpoint step retains its lower-floor corner.
    let mut final_step = detour;
    final_step[3].point.z = 0.55;
    let step_corner = smoothing::smooth_route(
        &final_step,
        wall,
        Some(|p: LtMlsPose| {
            let z = if p.point.x > 0.5 && p.point.y < 0.1 { 0.55 } else { 0.35 };
            ((p.point.z - z).abs() <= 0.05).then_some(z)
        }),
        || false,
        None::<fn(LtMlsPose, LtMlsPose) -> f64>,
    );
    assert!(step_corner.iter().any(|p| dist3(p.point, final_step[2].point) == 0.0));

    // Endpoint probe, terrain rejection, denied edges, and mid-smooth cancellation.
    let mut measured = detour;
    measured[0].point.z = 0.37;
    measured[3].point.z = 0.37;
    let probe_cancelled = std::cell::Cell::new(false);
    assert!(smoothing::smooth_route(
        &measured,
        wall,
        Some(|p: LtMlsPose| {
            if p.point.x == -1.0 && p.point.y == 0.0 {
                probe_cancelled.set(true);
            }
            Some(p.point.z)
        }),
        || probe_cancelled.get(),
        None::<fn(LtMlsPose, LtMlsPose) -> f64>,
    ).is_empty());

    let mut calls = 0;
    assert!(smoothing::smooth_route(
        &detour,
        wall,
        None::<fn(LtMlsPose) -> Option<f64>>,
        || { calls += 1; calls > 4 },
        None::<fn(LtMlsPose, LtMlsPose) -> f64>,
    ).is_empty());
}

// Migrated from test_route_smoothing (stairs, platform lookahead, ramps, backtrack, turns, planter).
#[test]
fn smoothing_stairs_ramps_and_terrain() {
    let flat_clear = |_: LtMlsPose, _: LtMlsPose| true;
    let no_cost = None::<fn(LtMlsPose, LtMlsPose) -> f64>;

    // Platform height transition preserved; lookahead at x=3.5, 4.0 stays at 0.35.
    let platform = [
        pt_pose(0.0, 0.0, 0.35),
        pt_pose(2.0, 0.0, 0.35),
        pt_pose(4.7, 0.0, 0.35),
        pt_pose(5.1, 0.0, 0.55),
        pt_pose(8.0, 0.0, 0.55),
    ];
    let p_height = |p: LtMlsPose| {
        let z = if p.point.x < 5.0 { 0.35 } else { 0.55 };
        ((p.point.z - z).abs() <= 0.05).then_some(z)
    };
    let p_edge = |a: LtMlsPose, b: LtMlsPose| {
        let (Some(az), Some(bz)) = (p_height(a), p_height(b)) else { return false; };
        (a.point.z - az).abs() < 1e-6
            && (b.point.z - bz).abs() < 1e-6
            && (a.point.z - b.point.z).abs() <= 0.6 * (a.point.x - b.point.x).hypot(a.point.y - b.point.y) + 1e-6
    };
    let preserved = smoothing::smooth_route(&platform, p_edge, Some(p_height), || false, no_cost);
    for turn in [platform[2], platform[3]] {
        assert!(preserved.iter().any(|p| dist3(p.point, turn.point) < 1e-8));
    }
    let interp_z = |route: &[LtMlsPose], x: f64| -> f64 {
        let w = route.windows(2).find(|w| w[1].point.x >= x).unwrap();
        w[0].point.z + (x - w[0].point.x) / (w[1].point.x - w[0].point.x) * (w[1].point.z - w[0].point.z)
    };
    assert!((interp_z(&preserved, 3.5) - 0.35).abs() < 1e-8);
    assert!((interp_z(&preserved, 4.0) - 0.35).abs() < 1e-8);

    // Continuous ramp simplifies to 2 points.
    let ramp = [pt_pose(0.0, 0.0, 0.35), pt_pose(0.5, 0.4, 0.45), pt_pose(1.0, 0.0, 0.55)];
    let ramp_res = smoothing::smooth_route(&ramp, flat_clear, Some(|p: LtMlsPose| Some(0.35 + 0.2 * p.point.x)), || false, no_cost);
    assert_eq!(ramp_res.len(), 2);

    // Voxel-scale horizontal backtrack is removed by surface shortcut.
    let backtrack = [
        pt_pose(0.0, 0.0, 0.35), pt_pose(0.1, 0.0, 0.35), pt_pose(0.05, 0.0, 0.35),
        pt_pose(0.15, 0.0, 0.45), pt_pose(0.1, 0.0, 0.45), pt_pose(0.2, 0.0, 0.45),
        pt_pose(0.25, 0.0, 0.5),
    ];
    let bt_res = smoothing::smooth_route(
        &backtrack,
        flat_clear,
        Some(|p: LtMlsPose| Some(if p.point.x < 0.12 { 0.35 } else if p.point.x < 0.21 { 0.45 } else { 0.5 })),
        || false,
        no_cost,
    );
    assert!(bt_res.windows(2).all(|w| w[1].point.x >= w[0].point.x - 1e-8));
    assert!(polyline_len(&bt_res) < polyline_len(&backtrack) - 0.05);

    // Eight-step staircase treads are not flattened.
    let mut eight_steps = vec![pt_pose(2.0, 0.0, 0.435), pt_pose(3.9, 0.0, 0.435)];
    for step in 0..8 {
        let x = 4.0 + step as f64 * 0.5;
        let z = 0.435 + (step + 1) as f64 * 0.1;
        eight_steps.push(pt_pose(x + 0.1, 0.0, z));
        eight_steps.push(pt_pose(x + 0.4, 0.0, z));
    }
    eight_steps.push(pt_pose(10.0, 0.0, 1.235));
    let step_res = smoothing::smooth_route(
        &eight_steps,
        flat_clear,
        Some(|p: LtMlsPose| {
            let s = (((p.point.x - 4.0) / 0.5).floor() as i32 + 1).clamp(0, 8);
            Some(0.435 + s as f64 * 0.1)
        }),
        || false,
        no_cost,
    );
    assert!((interp_z(&step_res, 3.5) - 0.435).abs() < 1e-8);
    for step in 0..8 {
        assert!((interp_z(&step_res, 4.25 + step as f64 * 0.5) - (0.435 + (step + 1) as f64 * 0.1)).abs() < 1e-8);
    }

    // Missing ground prevents shortcut; 3D stair turn shortens laterally; low planter not climbed.
    let edge_route = [pt_pose(0.0, 0.0, 0.35), pt_pose(1.0, 0.0, 0.35), pt_pose(1.0, 1.0, 0.35), pt_pose(2.0, 1.0, 0.35)];
    let edge_res = smoothing::smooth_route(
        &edge_route,
        flat_clear,
        Some(|p: LtMlsPose| (!(p.point.x > 0.55 && p.point.x < 0.95 && p.point.y > 0.1)).then_some(0.35)),
        || false,
        no_cost,
    );
    assert!(edge_res.len() > 2 && polyline_len(&edge_res) > 2.0_f64.hypot(1.0) + 0.05);

    let stair_turn = [
        pt_pose(0.0, 0.0, 0.35), pt_pose(1.0, 0.0, 0.55), pt_pose(2.0, 0.0, 0.75),
        pt_pose(2.0, 1.0, 0.95), pt_pose(2.0, 2.0, 1.15),
    ];
    let st_res = smoothing::smooth_route(
        &stair_turn,
        flat_clear,
        Some(|p: LtMlsPose| (!(p.point.x < 0.7 && p.point.y > 0.7)).then_some(0.35 + 0.2 * (p.point.x + p.point.y))),
        || false,
        no_cost,
    );
    assert!(polyline_len(&st_res) < polyline_len(&stair_turn) - 0.2);

    let planter = [pt_pose(0.0, 0.0, 0.35), pt_pose(0.0, 1.0, 0.35), pt_pose(2.0, 1.0, 0.35), pt_pose(2.0, 0.0, 0.35)];
    let planter_res = smoothing::smooth_route(
        &planter,
        flat_clear,
        Some(|p: LtMlsPose| Some(if p.point.x > 0.6 && p.point.x < 1.4 && p.point.y < 0.4 { 0.65 } else { 0.35 })),
        || false,
        no_cost,
    );
    assert!(polyline_len(&planter_res) > 2.15);

    // Invalid original edge returns empty.
    assert!(smoothing::smooth_route(&stair_turn, |_, _| false, Some(|p: LtMlsPose| Some(p.point.z)), || false, no_cost).is_empty());
}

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
    for (dx, dy) in [(1, 1), (1, -1), (-1, 1), (-1, -1)] {
        let wall = qs.wall_dist(SurfaceCell::new(dx, dy, 0)).unwrap_or(0.0);
        assert!(
            wall >= 1.0,
            "diagonal floor neighbor ({dx}, {dy}) of isolated pillar must keep wall >= 1.0, got {wall}"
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
    let qs_after_add = state.query_surface.get().expect("patched surface");
    assert!(
        !qs_after_add.has_materialized_adjacency(),
        "incremental wall patch must keep CSR adjacency lazy"
    );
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
    let qs_after_rm = state.query_surface.get().expect("re-patched surface");
    assert!(!qs_after_rm.has_materialized_adjacency());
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

// Parallel packed-u64 dedup matches naive sort+dedup on 120k high-duplication cells
// including out-of-21-bit extreme coordinates.
#[test]
fn parallel_cell_dedup_matches_sort() {
    let mut raw = Vec::with_capacity(120_008);
    for i in 0..120_000_i32 {
        let base = (i / 10) % 200;
        let x = (base % 20) - 10;
        let y = (base / 20) - 5;
        let z = i % 3;
        raw.push(SurfaceCell::new(x, y, z));
    }
    let extreme = [
        SurfaceCell::new(2_000_000, -2_000_000, 5),
        SurfaceCell::new(2_000_000, -2_000_000, 5),
        SurfaceCell::new(-2_000_000, 2_000_000, -7),
    ];
    raw.extend_from_slice(&extreme);

    let mut expected = raw.clone();
    expected.sort_unstable();
    expected.dedup();

    let state = PlannerState::new(raw, Vec::new(), SurfaceConfig::default(), GraphConfig::default());
    assert_eq!(state.occupied(), expected.as_slice());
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
    assert!(!rep.graph_rebuilt_globally);
    assert!(
        state.query_surface.get().is_some(),
        "query_surface must remain eagerly populated after bounded interior update_region"
    );
    assert!(
        state.geometry_index.get().is_some(),
        "geometry_index must remain eagerly populated after bounded interior update_region"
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
    assert!(!rep2.graph_rebuilt_globally);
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
    // Distant anchor forces XY bbox area (3000 x 3000 = 9M) > MAX_DENSE_GRID_AREA (4M).
    occ.push(SurfaceCell::new(3000, 3000, 0));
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
