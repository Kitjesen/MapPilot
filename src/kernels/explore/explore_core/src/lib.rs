//! LingTu zero-dependency Rust autonomous exploration kernel (`lingtu_explore_core_rs`).

#![forbid(unsafe_code)]

pub mod frontier;
pub mod keypose_graph;
pub mod surface3d;
pub mod tare_policy;

pub use frontier::{
    analyze_frontiers, cell_to_world, has_free_line_of_sight, world_to_cell, FrontierAnalysis,
    FrontierCache, FrontierCluster, GridView, LtExploreCell, LtExplorePose2D, CELL_FREE,
    CELL_OCCUPIED, CELL_UNKNOWN,
};
pub use keypose_graph::{
    KeyposeGraph, LtExploreKeyposeConfig, LtExploreKeyposeStats, KEYPOSE_FLOOR_DZ_M,
};
pub use surface3d::{
    align_stair_pose, analyze_surfaces_3d, build_surface_columns, filter_same_floor_first,
    for_each_surface_neighbor, has_diagonal_support, has_surface_los, plan_surface_path_3d,
    surface_path_clear_3d, LtExplorePose3D, SurfaceAnalysis3D, SurfaceCluster3D, SurfaceNode3D,
    DEFAULT_SURFACE_MAX_STEP_M, SAME_FLOOR_DZ_M, SURFACE_FLAG_FRONTIER, SURFACE_FLAG_STAIR,
};
pub use tare_policy::{
    max_3d_segment_path_m, DirectedTarget, ExploreDecision, ExploreDiagnostics, ExploreInput,
    ExploreMapIdentity, LtExploreCandidate, LtExploreTareConfig, TarePolicy,
    DEFAULT_SEGMENT_MAX_DISTANCE_M, MAX_GLOBAL_FRONTIERS,
};

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    fn make_cells(width: i32, height: i32, fill: i8) -> Vec<i8> {
        vec![fill; (width as usize) * (height as usize)]
    }

    fn make_frontier_cells(width: i32, height: i32) -> Vec<i8> {
        let mut cells = make_cells(width, height, CELL_FREE);
        for r in 0..height {
            cells[(r * width + (width - 1)) as usize] = CELL_UNKNOWN;
        }
        cells
    }

    fn make_live_identity(gen: u64, reset_epoch: u64) -> ExploreMapIdentity {
        ExploreMapIdentity {
            frame_id: "map".to_string(),
            session_id: "test-session".to_string(),
            map_id: String::new(),
            map_content_epoch: 0,
            reset_epoch,
            generation: gen,
            live: true,
        }
    }

    fn make_saved_identity(gen: u64) -> ExploreMapIdentity {
        ExploreMapIdentity {
            frame_id: "map".to_string(),
            session_id: "known-session".to_string(),
            map_id: "known-map".to_string(),
            map_content_epoch: 3,
            reset_epoch: 1,
            generation: gen,
            live: false,
        }
    }

    #[test]
    fn frontier_boundary_stability_los_and_clustering() {
        // Float32 resolution metadata boundary stability (0.2f -> 75,75).
        let mut cells = make_cells(150, 150, CELL_UNKNOWN);
        cells[75 * 150 + 75] = CELL_FREE;
        let grid = GridView {
            width: 150,
            height: 150,
            resolution: f64::from(0.2f32),
            origin_x: -15.0,
            origin_y: -15.0,
            cells: &cells,
        };
        let robot_cell = world_to_cell(&grid, 0.0, 0.0).expect("boundary stable");
        assert_eq!(robot_cell, LtExploreCell { row: 75, col: 75 });

        // Diagonal corner-cutting blocked in LOS.
        let mut corner = make_cells(4, 4, CELL_FREE);
        corner[1] = CELL_OCCUPIED;
        corner[4] = CELL_OCCUPIED;
        let corner_grid = GridView {
            width: 4,
            height: 4,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &corner,
        };
        assert!(!has_free_line_of_sight(
            &corner_grid,
            LtExplorePose2D {
                x: 0.5,
                y: 0.5,
                yaw: 0.0,
            },
            LtExplorePose2D {
                x: 1.5,
                y: 1.5,
                yaw: 0.0,
            }
        ));

        // Frontier extraction with two separated clusters.
        let mut fcells = make_cells(16, 10, CELL_FREE);
        for r in 0..10 {
            fcells[(r * 16 + 15) as usize] = CELL_UNKNOWN;
        }
        fcells[5 * 16 + 14] = CELL_OCCUPIED; // Splits right edge into 2 clusters.
        let fgrid = GridView {
            width: 16,
            height: 10,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &fcells,
        };
        let mut never = || false;
        let analysis = analyze_frontiers(
            &fgrid,
            LtExplorePose2D {
                x: 2.5,
                y: 3.5,
                yaw: 0.0,
            },
            2,
            1000,
            100,
            &mut never,
        );
        assert!(analysis.valid);
        assert_eq!(analysis.reason, "ok");
        assert_eq!(analysis.clusters.len(), 2);
        assert_eq!(analysis.frontier_cells, 9);
    }

    #[test]
    fn frontier_resource_limits() {
        let cells = make_frontier_cells(16, 10);
        let grid = GridView {
            width: 16,
            height: 10,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let robot = LtExplorePose2D {
            x: 2.5,
            y: 3.5,
            yaw: 0.0,
        };
        let mut never = || false;
        let limited = analyze_frontiers(&grid, robot, 1, 3, 100, &mut never);
        assert!(!limited.valid);
        assert!(limited.resource_limited);
        assert_eq!(limited.reason, "resource_limit_frontier_cells");

        let ok = analyze_frontiers(&grid, robot, 1, 1000, 100, &mut never);
        assert!(ok.valid);
        assert_eq!(ok.clusters.len(), 1);
        assert_eq!(ok.frontier_cells, 10);
        assert_eq!(ok.reachable[3 * 16 + 2], 1);
        assert_eq!(ok.travel_distance_m[3 * 16 + 2], 0.0);
        assert_eq!(ok.clusters[0].cells.len(), 10);
    }

    #[test]
    fn keypose_graph_loop_closure_and_shortest_path() {
        let cells = make_cells(20, 20, CELL_FREE);
        let grid = GridView {
            width: 20,
            height: 20,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut cfg = LtExploreKeyposeConfig::default();
        cfg.min_node_distance_m = 1.0;
        cfg.connect_distance_m = 3.5;
        let mut graph = KeyposeGraph::new(cfg).unwrap();
        let mut never = || false;

        // Walk in a square back near origin: (1,1) -> (4,1) -> (7,1) -> (7,4) -> (4,4) -> (2,3)
        let waypoints = [
            (1.5, 1.5),
            (4.5, 1.5),
            (7.5, 1.5),
            (7.5, 4.5),
            (4.5, 4.5),
            (2.5, 3.5),
        ];
        for (i, &(x, y)) in waypoints.iter().enumerate() {
            graph
                .update(
                    LtExplorePose2D { x, y, yaw: 0.0 },
                    &grid,
                    (i + 1) as u64,
                    &mut never,
                )
                .unwrap();
        }
        assert_eq!(graph.stats().nodes, 6);
        // Node 5 at (2.5, 3.5) is sqrt(1+4)=2.236m <= 3.5m from node 0 at (1.5, 1.5), so direct loop edge!
        let home_route = graph.route_home();
        assert_eq!(home_route.len(), 2);
        assert_eq!(home_route[0].x, 2.5);
        assert_eq!(home_route[1].x, 1.5);
    }

    #[test]
    fn keypose_graph_limits_and_clone() {
        let mut cells = make_cells(12, 12, CELL_FREE);
        for r in 0..12 {
            cells[r * 12 + 6] = CELL_OCCUPIED;
        }
        let grid = GridView {
            width: 12,
            height: 12,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let cfg = LtExploreKeyposeConfig {
            min_node_distance_m: 1.0,
            connect_distance_m: 8.0,
            max_nodes: 3,
            max_edges: 16,
            max_neighbor_links: 4,
        };
        let mut graph = KeyposeGraph::new(cfg).unwrap();
        let mut never = || false;
        let p0 = LtExplorePose2D { x: 1.5, y: 1.5, yaw: 0.0 };
        let p1 = LtExplorePose2D { x: 3.5, y: 1.5, yaw: 0.0 };
        let p2 = LtExplorePose2D { x: 5.5, y: 1.5, yaw: 0.0 };
        let p3 = LtExplorePose2D { x: 5.5, y: 4.5, yaw: 0.0 };
        graph.update(p0, &grid, 1, &mut never).unwrap();
        graph.update(p1, &grid, 2, &mut never).unwrap();
        graph.update(p2, &grid, 3, &mut never).unwrap();
        let err = graph.update(p3, &grid, 4, &mut never).unwrap_err();
        assert_eq!(err, "resource_limit_keypose_nodes");

        let mut cloned = graph.clone();
        assert_eq!(cloned.route_home().len(), 2); // Direct LOS edge (0 <-> 2)
        cloned.reset();
        assert_eq!(graph.stats().nodes, 3); // Original unaffected by clone reset.
    }

    #[test]
    fn tare_policy_transactional_rollback_and_return_home() {
        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 1.1;
        cfg.max_coverage_cells = 7;
        let mut subject = TarePolicy::new(cfg).unwrap();
        let mut control = TarePolicy::new(cfg).unwrap();
        let fcells = make_frontier_cells(16, 10);
        let grid = GridView {
            width: 16,
            height: 10,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &fcells,
        };

        let first_in = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D {
                x: 2.5,
                y: 3.5,
                yaw: 0.0,
            },
            robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
            stamp_s: 1.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: make_live_identity(1, 1),
        };
        let d1 = subject.plan(&first_in, || false);
        let c1 = control.plan(&first_in, || false);
        assert!(d1.diagnostics.state_committed);
        assert_eq!(d1.diagnostics.covered_cells, 5);
        assert_eq!(c1.diagnostics.covered_cells, 5);

        // Cancellation mid-plan must NOT mutate committed state!
        let fail_in = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D {
                x: 5.5,
                y: 3.5,
                yaw: 0.0,
            },
            robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
            stamp_s: 2.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: make_live_identity(2, 1),
        };
        let failed = subject.plan(&fail_in, || true);
        assert_eq!(failed.reason, "cancelled");
        assert!(!failed.diagnostics.state_committed);
        assert_eq!(subject.diagnostics().accepted_generation, 1);
        assert_eq!(subject.diagnostics().covered_cells, 5);

        // Subsequent valid step matches untouched control policy identically!
        let next_in = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D {
                x: 2.5,
                y: 3.5,
                yaw: 0.0,
            },
            robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
            stamp_s: 3.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: make_live_identity(3, 1),
        };
        let d3 = subject.plan(&next_in, || false);
        let c3 = control.plan(&next_in, || false);
        assert!(d3.diagnostics.state_committed);
        assert_eq!(d3.goal_x, c3.goal_x);
        assert_eq!(d3.goal_y, c3.goal_y);
        assert_eq!(d3.diagnostics.covered_cells, c3.diagnostics.covered_cells);

        // Hitting max_coverage_cells stops inserting and transitions cleanly into returning_home.
        let cap_in = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D {
                x: 5.5,
                y: 3.5,
                yaw: 0.0,
            },
            robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
            stamp_s: 4.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: make_live_identity(4, 1),
        };
        let d4 = subject.plan(&cap_in, || false);
        assert!(d4.diagnostics.state_committed);
        assert_eq!(d4.reason, "returning_home");
        assert_eq!(d4.diagnostics.phase, "return_home");
        assert!(d4.has_goal);
        assert!(!d4.route.is_empty());
        assert!(d4.diagnostics.covered_cells <= 7);

        let home_in = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D {
                x: 2.5,
                y: 3.5,
                yaw: 0.0,
            },
            robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
            stamp_s: 5.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: make_live_identity(5, 1),
        };
        let d5 = subject.plan(&home_in, || false);
        assert!(d5.diagnostics.state_committed);
        assert!(d5.done);
        assert_eq!(d5.reason, "exploration_complete");
    }

    #[test]
    fn tare_policy_directed_known_map_and_2opt_tour() {
        // Known-map LOS occlusion and forward FOV.
        let mut known = make_cells(9, 7, CELL_FREE);
        known[3 * 9 + 4] = CELL_OCCUPIED;
        let kgrid = GridView {
            width: 9,
            height: 7,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &known,
        };
        let mut cfg = LtExploreTareConfig::default();
        cfg.return_home_when_done = 0;
        cfg.sensor_range_m = 5.1;
        cfg.sensor_horizontal_fov_rad = 0.2;
        cfg.known_map_require_line_of_sight = 1;
        let mut policy = TarePolicy::new(cfg).unwrap();
        let dec = policy.plan(
            &ExploreInput {
                exploration_grid: kgrid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 2.5, y: 3.5, yaw: 0.0 },
                robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_saved_identity(1),
            },
            || false,
        );
        assert!(!dec.done);
        assert_eq!(dec.diagnostics.covered_reachable_cells, 2);

        // Directed target progress bias on symmetric frontiers.
        let mut sym = make_cells(21, 11, CELL_FREE);
        for r in 0..11 {
            sym[r * 21] = CELL_UNKNOWN;
            sym[r * 21 + 20] = CELL_UNKNOWN;
        }
        let sgrid = GridView {
            width: 21,
            height: 11,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &sym,
        };
        let mut dcfg = LtExploreTareConfig::default();
        dcfg.travel_weight = 0.0;
        dcfg.momentum_weight = 0.0;
        dcfg.revisit_weight = 0.0;
        dcfg.directed_progress_weight = 10.0;
        let mut dpolicy = TarePolicy::new(dcfg).unwrap();
        let ddec = dpolicy.plan(
            &ExploreInput {
                exploration_grid: sgrid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 10.5, y: 5.5, yaw: 0.0 },
                robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: Some(DirectedTarget { x: 100.0, y: 5.5 }),
                directed_intent_revision: 1,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(ddec.has_goal);
        assert!(ddec.goal_x > 10.5);
        assert_eq!(ddec.diagnostics.accepted_intent_revision, 1);
    }

    #[test]
    fn bench_explore_core_latencies() {
        // 1. Frontier extraction on 200x200 (40,000-cell) multi-room occupancy grid.
        let w = 200;
        let h = 200;
        let mut cells = make_cells(w, h, CELL_FREE);
        for r in 0..h {
            for c in 0..w {
                if r < 10 || r >= h - 10 || c < 10 || c >= w - 10 {
                    cells[(r * w + c) as usize] = CELL_UNKNOWN;
                } else if (c == 70 || c == 130) && !(r >= 90 && r <= 110) {
                    cells[(r * w + c) as usize] = CELL_OCCUPIED;
                }
            }
        }
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.2,
            origin_x: -20.0,
            origin_y: -20.0,
            cells: &cells,
        };
        let robot = LtExplorePose2D {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        };

        let mut never = || false;
        let iters = 10;
        let t0 = Instant::now();
        let mut last_clusters = 0;
        for _ in 0..iters {
            let res = analyze_frontiers(&grid, robot, 3, 200_000, 4096, &mut never);
            assert!(res.valid);
            last_clusters = res.clusters.len();
        }
        let frontier_ms = t0.elapsed().as_secs_f64() * 1000.0 / (iters as f64);

        // 2. KeyposeGraph incremental build (500 nodes) + Dijkstra route_home.
        let mut kp_cfg = LtExploreKeyposeConfig::default();
        kp_cfg.min_node_distance_m = 0.5;
        kp_cfg.connect_distance_m = 3.0;
        let mut graph = KeyposeGraph::new(kp_cfg).unwrap();
        let t_kp = Instant::now();
        for i in 0..500 {
            let row = i / 25;
            let col = if row % 2 == 0 { i % 25 } else { 24 - (i % 25) };
            let x = -12.0 + (col as f64) * 1.0;
            let y = -12.0 + (row as f64) * 1.0;
            // Ensure free cell
            if let Some(c) = world_to_cell(&grid, x, y) {
                if grid.is_free(c.row, c.col) {
                    let _ = graph.update(
                        LtExplorePose2D { x, y, yaw: 0.0 },
                        &grid,
                        (i + 1) as u64,
                        &mut never,
                    );
                }
            }
        }
        let kp_build_ms = t_kp.elapsed().as_secs_f64() * 1000.0;
        let stats = graph.stats();
        let route_iters = 200;
        let t_route = Instant::now();
        let mut route_len = 0;
        for _ in 0..route_iters {
            route_len = graph.route_home().len();
        }
        let kp_route_us = t_route.elapsed().as_secs_f64() * 1_000_000.0 / (route_iters as f64);

        // 3. Full TARE step on 200x200 live grid.
        let mut tare_cfg = LtExploreTareConfig::default();
        tare_cfg.max_plan_time_ms = 5000.0;
        let mut policy = TarePolicy::new(tare_cfg).unwrap();
        let t_tare = Instant::now();
        for step in 1..=iters {
            let inp = ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: robot,
                robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
                stamp_s: step as f64,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(step as u64, 1),
            };
            let dec = policy.plan(&inp, || false);
            assert!(dec.diagnostics.state_committed);
        }
        let tare_ms = t_tare.elapsed().as_secs_f64() * 1000.0 / (iters as f64);

        // 4. Incremental frontier cache parity & latency (1% live LiDAR expansion per tick).
        let mut inc_cells = cells.clone();
        let mut cache = FrontierCache::new();
        let inc_grid0 = GridView {
            width: w,
            height: h,
            resolution: 0.2,
            origin_x: -20.0,
            origin_y: -20.0,
            cells: &inc_cells,
        };
        assert!(cache.analyze(&inc_grid0, robot, 3, 200_000, 4096, &mut never).valid);
        let t_inc = Instant::now();
        let inc_steps = 8usize;
        for s in 0..inc_steps {
            // Reveal a 1-cell band along the top unknown border + a small occupied patch.
            let r = 9 - s as i32;
            for c in 20..180 {
                inc_cells[(r * w + c) as usize] = if c % 37 == 0 {
                    CELL_OCCUPIED
                } else {
                    CELL_FREE
                };
            }
            let g = GridView {
                width: w,
                height: h,
                resolution: 0.2,
                origin_x: -20.0,
                origin_y: -20.0,
                cells: &inc_cells,
            };
            let res = cache.analyze(&g, robot, 3, 200_000, 4096, &mut never);
            assert!(res.valid);
        }
        let frontier_inc_ms = t_inc.elapsed().as_secs_f64() * 1000.0 / (inc_steps as f64);

        println!(
            "[BENCH explore_core] frontier_200x200={frontier_ms:.3}ms frontier_inc={frontier_inc_ms:.3}ms (clusters={last_clusters}) | \
             keypose_build({}n/{}e)={kp_build_ms:.3}ms route_home={kp_route_us:.2}us (hops={route_len}) | \
             tare_step_200x200={tare_ms:.3}ms",
            stats.nodes, stats.edges
        );
    }

    #[test]
    fn frontier_cache_matches_full_analysis_exact() {
        let w = 48;
        let h = 48;
        let mut cells = make_cells(w, h, CELL_UNKNOWN);
        for r in 12..36 {
            for c in 12..36 {
                cells[(r * w + c) as usize] = CELL_FREE;
            }
        }
        // Internal dividing wall with a narrow doorway and diagonal corner block.
        for r in 12..36 {
            cells[(r * w + 24) as usize] = CELL_OCCUPIED;
        }
        cells[(24 * w + 24) as usize] = CELL_FREE;
        cells[(23 * w + 25) as usize] = CELL_OCCUPIED;

        let mut cache = FrontierCache::new();
        let robot = LtExplorePose2D {
            x: 16.5,
            y: 24.5,
            yaw: 0.0,
        };
        let mut never = || false;

        let mut check_parity = |cache: &mut FrontierCache, cells: &[i8], pose: LtExplorePose2D| {
            let g = GridView {
                width: w,
                height: h,
                resolution: 1.0,
                origin_x: 0.0,
                origin_y: 0.0,
                cells,
            };
            let full = analyze_frontiers(&g, pose, 2, 10_000, 256, &mut never);
            let cached = cache.analyze(&g, pose, 2, 10_000, 256, &mut never);
            assert_eq!(cached.valid, full.valid);
            assert_eq!(cached.reason, full.reason);
            assert_eq!(cached.reachable_free_cells, full.reachable_free_cells);
            assert_eq!(cached.frontier_cells, full.frontier_cells);
            assert_eq!(cached.reachable, full.reachable);
            for (i, (&a, &b)) in cached
                .travel_distance_m
                .iter()
                .zip(full.travel_distance_m.iter())
                .enumerate()
            {
                if a.is_infinite() || b.is_infinite() {
                    assert_eq!(a.is_infinite(), b.is_infinite(), "inf mismatch at {i}");
                } else {
                    assert!(
                        (a - b).abs() <= 1e-9,
                        "dist mismatch at {i}: cached={a} full={b}"
                    );
                }
            }
            assert_eq!(cached.clusters.len(), full.clusters.len());
            for (ca, cb) in cached.clusters.iter().zip(full.clusters.iter()) {
                assert_eq!(ca.id, cb.id);
                assert_eq!(ca.centroid, cb.centroid);
                assert_eq!(ca.cells, cb.cells);
            }
        };

        // 1. Cold build + exact cache hit.
        check_parity(&mut cache, &cells, robot);
        check_parity(&mut cache, &cells, robot);

        // 2. Monotone frontier expansion + diagonal corner unlock (`(23, 25)` -> FREE).
        for c in 12..36 {
            cells[(11 * w + c) as usize] = CELL_FREE;
            cells[(10 * w + c) as usize] = if c % 5 == 0 { CELL_OCCUPIED } else { CELL_FREE };
        }
        cells[(23 * w + 25) as usize] = CELL_FREE;
        cells[(20 * w + 24) as usize] = CELL_FREE; // Opens a shortcut through the wall!
        check_parity(&mut cache, &cells, robot);

        // 3. Unknown -> occupied transition that removes frontier cells without adding free cells.
        for r in 12..30 {
            cells[(r * w + 36) as usize] = CELL_OCCUPIED;
        }
        check_parity(&mut cache, &cells, robot);

        // 4. Non-monotone obstacle insertion (previously reachable FREE -> OCCUPIED) falls back cleanly.
        cells[(24 * w + 24) as usize] = CELL_OCCUPIED;
        check_parity(&mut cache, &cells, robot);

        // 5. Robot cell movement triggers cold workspace reuse cleanly.
        check_parity(
            &mut cache,
            &cells,
            LtExplorePose2D {
                x: 28.5,
                y: 24.5,
                yaw: 0.0,
            },
        );
    }

    // Open-end tour picks an on-the-way frontier before a larger distant one along the same corridor.
    #[test]
    fn tare_open_tour() {
        let w = 22;
        let h = 14;
        let mut cells = make_cells(w, h, CELL_FREE);
        // Near side pocket at x ~ 6.5 (4 unknown cells).
        for c in 5..9 {
            cells[(1 * w + c) as usize] = CELL_UNKNOWN;
        }
        // Far large frontier wall at x ~ 20.5 (10 unknown cells).
        for r in 2..12 {
            cells[(r * w + 21) as usize] = CELL_UNKNOWN;
        }
        let grid = GridView {
            width: w,
            height: h,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut cfg = LtExploreTareConfig::default();
        cfg.local_route_radius_m = 30.0;
        cfg.sensor_range_m = 3.5;
        cfg.candidate_radius_m = 2.0;
        let mut policy = TarePolicy::new(cfg).unwrap();
        let dec = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D {
                    x: 2.5,
                    y: 5.5,
                    yaw: 0.0,
                },
                robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(dec.has_goal);
        assert_eq!(dec.route.len(), 2);
        assert!(
            dec.goal_x < 11.0,
            "expected near pocket before far frontier, got goal=({}, {}) route={:?}",
            dec.goal_x,
            dec.goal_y,
            dec.route
        );
        assert!(dec.route[1].x > 14.0);
    }

    // A 500 m directed checkpoint still pulls exploration toward the target over a larger opposite frontier.
    #[test]
    fn tare_directed_pull() {
        let w = 25;
        let h = 22;
        let mut cells = make_cells(w, h, CELL_FREE);
        // Large frontier on the West border (20 cells).
        for r in 1..21 {
            cells[(r * w) as usize] = CELL_UNKNOWN;
        }
        // Smaller frontier on the East border (5 cells).
        for r in 8..13 {
            cells[(r * w + 24) as usize] = CELL_UNKNOWN;
        }
        let grid = GridView {
            width: w,
            height: h,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut policy = TarePolicy::new(LtExploreTareConfig::default()).unwrap();
        let dec = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D {
                    x: 12.5,
                    y: 10.5,
                    yaw: 0.0,
                },
                robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: Some(DirectedTarget { x: 512.5, y: 10.5 }),
                directed_intent_revision: 1,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(dec.has_goal);
        assert!(
            dec.goal_x > 15.0,
            "500m East directed target should beat larger West frontier, got goal_x={}",
            dec.goal_x
        );
    }

    // Live viewpoints and coverage must not see through solid walls.
    #[test]
    fn tare_live_los() {
        let w = 14;
        let h = 12;
        let mut cells = make_cells(w, h, CELL_FREE);
        // Solid dividing wall at col 6 with a bottom doorway at row 1.
        for r in 0..h {
            if r != 1 {
                cells[(r * w + 6) as usize] = CELL_OCCUPIED;
            }
        }
        // Frontier strictly on the East side of the wall (col 9, rows 5..9).
        for r in 5..9 {
            for c in 9..w {
                cells[(r * w + c) as usize] = CELL_UNKNOWN;
            }
        }
        let grid = GridView {
            width: w,
            height: h,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut cfg = LtExploreTareConfig::default();
        cfg.candidate_radius_m = 4.0;
        cfg.sensor_range_m = 4.5;
        let mut policy = TarePolicy::new(cfg).unwrap();
        let dec = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D {
                    x: 4.5,
                    y: 6.5,
                    yaw: 0.0,
                },
                robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(dec.has_goal);
        assert!(
            dec.goal_x > 6.5,
            "viewpoint must be on visible East side of wall (x>6.5), got ({}, {})",
            dec.goal_x,
            dec.goal_y
        );
    }

    // Rolling-window live exploration remembers an unexplored side branch after it rolls out
    // of the local grid and relocates back via KeyposeGraph instead of prematurely completing.
    #[test]
    fn tare_global_relocate() {
        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 3.0;
        cfg.candidate_radius_m = 2.0;
        cfg.keypose_min_distance_m = 2.0;
        cfg.keypose_connect_distance_m = 6.0;
        let mut policy = TarePolicy::new(cfg).unwrap();

        // Step 1: Rolling 12x12 window around (0, 0) sees a North branch at (0, +5) and East at (+5, 0).
        let mut g1_cells = make_cells(12, 12, CELL_FREE);
        for c in 4..8 {
            g1_cells[11 * 12 + c] = CELL_UNKNOWN; // North branch at y ~ +5.5
        }
        for r in 4..8 {
            g1_cells[r * 12 + 11] = CELL_UNKNOWN; // East branch at x ~ +5.5
        }
        let g1 = GridView {
            width: 12,
            height: 12,
            resolution: 1.0,
            origin_x: -6.0,
            origin_y: -6.0,
            cells: &g1_cells,
        };
        let d1 = policy.plan(
            &ExploreInput {
                exploration_grid: g1,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 0.5, y: 0.5, yaw: 0.0 },
                robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(d1.has_goal);

        // Steps 2-4: Robot travels East along corridor while rolling window slides to x in [9.5, 21.5].
        // Keep the physical North branch unknown while it overlaps the window (step 2); by steps 3-4
        // it has rolled completely off the West edge of the rolling window.
        for (step, rx) in [(2u64, 5.5), (3u64, 10.5), (4u64, 15.5)] {
            let mut cells = make_cells(12, 12, CELL_FREE);
            let origin_x = rx - 6.0;
            for col in 0..12 {
                let wx = origin_x + col as f64 + 0.5;
                if (-2.0..=2.0).contains(&wx) {
                    cells[11 * 12 + col] = CELL_UNKNOWN;
                }
            }
            if step < 4 {
                for r in 4..8 {
                    cells[r * 12 + 11] = CELL_UNKNOWN;
                }
            }
            // Step 4 hits a dead end: rolling window [9.5, 21.5] x [-6, 6] has ZERO local frontiers!
            let g = GridView {
                width: 12,
                height: 12,
                resolution: 1.0,
                origin_x,
                origin_y: -6.0,
                cells: &cells,
            };
            let d = policy.plan(
                &ExploreInput {
                    exploration_grid: g,
                    live_observation_grid: None,
                    robot_pose: LtExplorePose2D { x: rx, y: 0.5, yaw: 0.0 },
                    robot_z: 0.0,
            surfaces_3d: &[],
            visited_goals: &[],
            failed_goals: &[],
                    stamp_s: step as f64,
                    map_frame: "map",
                    directed_target: None,
                    directed_intent_revision: 0,
                    map: make_live_identity(step, 1),
                },
                || false,
            );
            if step == 4 {
                assert!(!d.done, "must not declare completion while North branch remains unexplored");
                assert!(d.has_goal);
                assert_eq!(d.reason, "relocating_to_global_frontier");
                assert!(
                    d.goal_x < rx - 1.0,
                    "expected KeyposeGraph backtrack West from x={rx}, got goal=({}, {})",
                    d.goal_x,
                    d.goal_y
                );
            }
        }
    }

    // 3D stacked floors + U-turn stairs: clear 1F first, climb to 2F, then return home down stairs.
    #[test]
    fn tare_3d_floors() {
        let w = 24;
        let h = 16;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let build_scene = |f1_frontier: bool, f2_frontier: bool| -> Vec<SurfaceNode3D> {
            let mut s = Vec::new();
            // Floor 1 (z = 0.0) across rows 2..12, cols 2..18.
            for r in 2..12 {
                for c in 2..18 {
                    let is_fr = f1_frontier && c == 17 && (4..10).contains(&r);
                    s.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: 0.0,
                        terrain_cost: 0,
                        flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                    });
                }
            }
            // U-turn double-flight staircase: Flight 1 (row 4..6, cols 10..17, z 0.2 -> 1.4),
            // landing (rows 4..10, col 17, z 1.4), Flight 2 (rows 8..10, cols 16..10, z 1.6 -> 2.8).
            for step in 0..7 {
                let z = 0.2 * (step as f32 + 1.0);
                for r in 4..6 {
                    s.push(SurfaceNode3D {
                        row: r,
                        col: 10 + step,
                        z_m: z,
                        terrain_cost: 20,
                        flags: SURFACE_FLAG_STAIR,
                    });
                }
            }
            for r in 4..10 {
                s.push(SurfaceNode3D {
                    row: r,
                    col: 17,
                    z_m: 1.4,
                    terrain_cost: 10,
                    flags: SURFACE_FLAG_STAIR,
                });
            }
            for step in 0..7 {
                let z = 1.6 + 0.2 * (step as f32);
                for r in 8..10 {
                    s.push(SurfaceNode3D {
                        row: r,
                        col: 16 - step,
                        z_m: z,
                        terrain_cost: 20,
                        flags: SURFACE_FLAG_STAIR,
                    });
                }
            }
            // Floor 2 (z = 2.8) directly overlapping Floor 1 at rows 2..12, cols 2..10.
            for r in 2..12 {
                for c in 2..11 {
                    let is_fr = f2_frontier && c == 2 && (3..11).contains(&r);
                    s.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: 2.8,
                        terrain_cost: 0,
                        flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                    });
                }
            }
            s
        };

        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 4.0;
        cfg.candidate_radius_m = 2.0;
        cfg.keypose_min_distance_m = 0.75;
        cfg.min_goal_distance_m = 0.5;
        let mut policy = TarePolicy::new(cfg).unwrap();

        // Step 1: Both 1F and 2F have frontiers -> same-floor-first picks 1F (goal_z ~ 0.0).
        let s_both = build_scene(true, true);
        let d1 = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 2.25, y: 2.75, yaw: 0.0 },
                robot_z: 0.0,
                surfaces_3d: &s_both,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(d1.has_goal);
        assert!(
            d1.goal_z.abs() <= SAME_FLOOR_DZ_M,
            "must finish 1F first, got goal_z={}",
            d1.goal_z
        );

        // Step 2: 1F cleared, 2F still has frontier -> climbs stairs / targets 2F (goal_z > 2.0).
        let s_f2 = build_scene(false, true);
        let d2 = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 5.25, y: 2.25, yaw: 0.0 },
                robot_z: 0.0,
                surfaces_3d: &s_f2,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 2.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(2, 1),
            },
            || false,
        );
        assert!(d2.has_goal);
        assert!(
            d2.goal_z > 2.0,
            "once 1F is clear must target 2F, got goal_z={}",
            d2.goal_z
        );

        // Step 3: Walk up the staircase recording 3D keyposes onto 2F, then clear 2F.
        let stair_trail = [
            (7.25, 2.25, 0.8),
            (8.75, 3.25, 1.4),
            (7.25, 4.25, 2.0),
            (5.25, 4.25, 2.8),
            (2.25, 2.75, 2.8), // Directly above home (2.25, 2.75, 0.0)!
        ];
        for (i, &(x, y, z)) in stair_trail.iter().enumerate() {
            let gen = 3 + i as u64;
            let _ = policy.plan(
                &ExploreInput {
                    exploration_grid: grid,
                    live_observation_grid: None,
                    robot_pose: LtExplorePose2D { x, y, yaw: 0.0 },
                    robot_z: z,
                    surfaces_3d: &s_f2,
                    visited_goals: &[],
            failed_goals: &[],
                    stamp_s: gen as f64,
                    map_frame: "map",
                    directed_target: None,
                    directed_intent_revision: 0,
                    map: make_live_identity(gen, 1),
                },
                || false,
            );
        }

        // Step 4: All frontiers cleared while directly above Home on 2F -> must NOT declare
        // at_home (dz=2.8 m) and must route back via stairs (never jumping vertically).
        let s_done = build_scene(false, false);
        let d_home = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 2.25, y: 2.75, yaw: 0.0 },
                robot_z: 2.8,
                surfaces_3d: &s_done,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 10.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(10, 1),
            },
            || false,
        );
        assert!(!d_home.done, "must not treat 2F above home as already home");
        assert!(d_home.has_goal);
        assert_eq!(d_home.reason, "returning_home");
        assert!(
            d_home.route.len() >= 4,
            "return route must follow 3D stair keyposes, got len={}",
            d_home.route.len()
        );
    }

    // RAEM staircase alignment centers laterally in the corridor and aligns yaw along ascent.
    #[test]
    fn tare_stair_align() {
        let w = 12;
        let h = 10;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut nodes = Vec::new();
        for c in 2..9 {
            let z = (c - 2) as f32 * 0.2;
            for r in 4..=6 {
                nodes.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: z,
                    terrain_cost: 20,
                    flags: SURFACE_FLAG_STAIR,
                });
            }
        }
        let cols = build_surface_columns(&nodes, w, h);
        // Query edge cell at row=4 (off-center), col=5 -> must shift toward center row=5 (y=2.75)
        // and align yaw along +X ascent (yaw ~ 0.0).
        let edge_idx = nodes.iter().position(|n| n.row == 4 && n.col == 5).unwrap();
        let aligned = align_stair_pose(&nodes, &cols, &grid, edge_idx, 0.4, 68);
        assert!(
            aligned.y > 2.45 && aligned.y < 3.05,
            "expected lateral centering toward y=2.75, got y={}",
            aligned.y
        );
        assert!(
            aligned.yaw.abs() < 0.25,
            "expected ascent heading alignment near 0 rad, got yaw={}",
            aligned.yaw
        );
    }

    // RAEM coplanar tread BFS must stay inside Flight A and never jump across a U-turn stairwell wall.
    #[test]
    fn stair_tread_bfs() {
        let w = 12;
        let h = 10;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut nodes = Vec::new();
        for c in 2..9 {
            let z_a = (c - 2) as f32 * 0.2;
            let z_b = (8 - c) as f32 * 0.2; // Opposite flight meeting same Z at col=5
            for r in 1..=3 {
                nodes.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: z_a,
                    terrain_cost: 20,
                    flags: SURFACE_FLAG_STAIR,
                });
            }
            // Row 4 is a stairwell divider wall (cost=100).
            nodes.push(SurfaceNode3D {
                row: 4,
                col: c,
                z_m: z_a,
                terrain_cost: 100,
                flags: 0,
            });
            for r in 5..=7 {
                nodes.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: z_b,
                    terrain_cost: 20,
                    flags: SURFACE_FLAG_STAIR,
                });
            }
        }
        let cols = build_surface_columns(&nodes, w, h);
        // Query Flight A edge next to wall (row=3, col=5): must center on Flight A (row=2, y=1.25),
        // not pull across the wall toward Flight B (y=3.25), and keep +X climb heading.
        let edge_idx = nodes.iter().position(|n| n.row == 3 && n.col == 5).unwrap();
        let aligned = align_stair_pose(&nodes, &cols, &grid, edge_idx, 0.2, 68);
        assert!(
            (aligned.y - 1.25).abs() < 0.15,
            "must center on Flight A (y=1.25) without wall jump, got y={}",
            aligned.y
        );
        assert!(
            (aligned.x - 2.75).abs() < 0.15,
            "must stay on single tread col=5 (x=2.75), got x={}",
            aligned.x
        );
        assert!(
            aligned.yaw.abs() < 0.25,
            "must align with Flight A +X ascent, got yaw={}",
            aligned.yaw
        );
    }

    // Floor 1 visited goals must not suppress Floor 2 viewpoints directly above them,
    // and body-Z offset (e.g. +0.44 m above ground) must stay anchored on the floor below.
    #[test]
    fn visited_3d_floors() {
        let w = 16;
        let h = 10;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut nodes = Vec::new();
        for r in 3..=6 {
            for c in 2..14 {
                let flags = if c == 13 { SURFACE_FLAG_FRONTIER } else { 0 };
                nodes.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: 2.8,
                    terrain_cost: 0,
                    flags,
                });
            }
        }
        // Crate 0.44 m above Floor 2 must not steal start anchor from floor under robot (body Z = 3.24).
        nodes.push(SurfaceNode3D {
            row: 5,
            col: 5,
            z_m: 3.24,
            terrain_cost: 0,
            flags: 0,
        });
        let visited_f1 = vec![LtExplorePose3D {
            x: 5.75,
            y: 2.25,
            z: 0.0,
            yaw: 0.0,
        }];
        let mut policy = TarePolicy::new(LtExploreTareConfig::default()).unwrap();
        let dec = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D {
                    x: 1.75,
                    y: 2.25,
                    yaw: 0.0,
                },
                robot_z: 3.24, // body Z = floor 2.8 + 0.44 m leg height
                surfaces_3d: &nodes,
                visited_goals: &visited_f1,
                failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(dec.has_goal, "F1 visited pose must not block F2 above it");
        assert!((dec.goal_z - 2.8).abs() < 0.2, "expected F2 ground_z ~2.8, got {}", dec.goal_z);
    }

    // 1 km defaults + configurable 3D risk limit, max step, and same_floor_first=0 mountain mode.
    #[test]
    fn scale_and_terrain_knobs() {
        let def = LtExploreTareConfig::default();
        assert_eq!(MAX_GLOBAL_FRONTIERS, 1024);
        assert_eq!(def.max_keypose_edges, 32768);
        assert_eq!(LtExploreKeyposeConfig::default().max_edges, 32768);
        assert_eq!(def.surface_risk_limit, 68);
        assert!((def.surface_max_step_m - 0.28).abs() < 1e-9);
        assert_eq!(def.same_floor_first, 1);

        let w = 16;
        let h = 10;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };

        // Rough 0.34 m step + cost=76 ramp: blocked by defaults, reachable when knobs are raised.
        let mut rough = Vec::new();
        for r in 3..=6 {
            for c in 2..=5 {
                rough.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: 0.0,
                    terrain_cost: 0,
                    flags: 0,
                });
            }
            for c in 6..=11 {
                let z = (c - 5) as f32 * 0.34;
                rough.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: z,
                    terrain_cost: 76,
                    flags: if c == 11 { SURFACE_FLAG_FRONTIER } else { 0 },
                });
            }
        }
        let inp = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D { x: 1.75, y: 2.25, yaw: 0.0 },
            robot_z: 0.0,
            surfaces_3d: &rough,
            visited_goals: &[],
            failed_goals: &[],
            stamp_s: 1.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: make_live_identity(1, 1),
        };
        let mut default_pol = TarePolicy::new(LtExploreTareConfig::default()).unwrap();
        assert!(!default_pol.plan(&inp, || false).has_goal);

        let mut rough_cfg = LtExploreTareConfig::default();
        rough_cfg.surface_risk_limit = 80;
        rough_cfg.surface_max_step_m = 0.40;
        let mut rough_pol = TarePolicy::new(rough_cfg).unwrap();
        let dec = rough_pol.plan(&inp, || false);
        assert!(dec.has_goal, "raised risk/step knobs must unlock rough ramp");
        assert!(dec.goal_z > 0.5);

        // Continuous mountain slope: same_floor_first=1 holds robot on z~0, while 0 climbs uphill.
        let mut slope = Vec::new();
        for r in 1..=8 {
            for c in 2..=12 {
                let z = ((c - 2) as f32) * 0.20; // 0.0 -> 2.0 m continuous ascent
                let is_low_fr = c == 2 && (3..=5).contains(&r);
                let is_high_fr = c == 12 && (1..=8).contains(&r);
                slope.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: z,
                    terrain_cost: 10,
                    flags: if is_low_fr || is_high_fr {
                        SURFACE_FLAG_FRONTIER
                    } else {
                        0
                    },
                });
            }
        }
        let slope_in = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D { x: 2.75, y: 2.25, yaw: 0.0 },
            robot_z: 0.6,
            surfaces_3d: &slope,
            visited_goals: &[],
            failed_goals: &[],
            stamp_s: 1.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: make_live_identity(1, 1),
        };
        let mut indoor_cfg = LtExploreTareConfig::default();
        indoor_cfg.travel_weight = 0.0;
        let mut indoor_pol = TarePolicy::new(indoor_cfg).unwrap();
        let d_indoor = indoor_pol.plan(&slope_in, || false);
        assert!(d_indoor.has_goal);
        assert!(
            (d_indoor.goal_z - 0.6).abs() <= SAME_FLOOR_DZ_M,
            "same_floor_first=1 must keep candidate within floor band, got z={}",
            d_indoor.goal_z
        );

        let mut mountain_cfg = indoor_cfg;
        mountain_cfg.same_floor_first = 0;
        let mut mountain_pol = TarePolicy::new(mountain_cfg).unwrap();
        let d_mtn = mountain_pol.plan(&slope_in, || false);
        assert!(d_mtn.has_goal);
        assert!(
            d_mtn.goal_z > 1.35,
            "same_floor_first=0 must allow uphill frontier, got z={}",
            d_mtn.goal_z
        );
    }

    // When global frontier memory exceeds MAX_GLOBAL_FRONTIERS, newer/higher-value branches
    // replace stale smaller branches instead of being silently dropped.
    #[test]
    fn global_frontier_eviction() {
        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 2.5;
        cfg.candidate_radius_m = 1.5;
        cfg.keypose_min_distance_m = 6.0;
        cfg.keypose_connect_distance_m = 6.0;
        cfg.max_plan_time_ms = 5000.0;
        let mut policy = TarePolicy::new(cfg).unwrap();

        let total = MAX_GLOBAL_FRONTIERS + 6;
        let w = 10;
        let h = 12;
        let mut cells = make_cells(w, h, CELL_FREE);
        for c in 3..6 {
            cells[(11 * w + c) as usize] = CELL_UNKNOWN; // 3-cell North branch at y=+5.5
        }
        let mut big_cells = make_cells(w, h, CELL_FREE);
        for c in 1..9 {
            big_cells[(11 * w + c) as usize] = CELL_UNKNOWN; // 8-cell high-value branch
        }

        // Advance 12 m per step (> 10 m window width) so earlier branches roll out of the local
        // window cleanly while viewpoints (y>=4.0) remain outside robot sensor_range_m (2.5 m).
        for step in 1..=total {
            let rx = (step as f64) * 12.0;
            let cur_cells = if step == total { &big_cells } else { &cells };
            let g = GridView {
                width: w,
                height: h,
                resolution: 1.0,
                origin_x: rx - 5.0,
                origin_y: -6.0,
                cells: cur_cells,
            };
            let d = policy.plan(
                &ExploreInput {
                    exploration_grid: g,
                    live_observation_grid: None,
                    robot_pose: LtExplorePose2D { x: rx, y: 0.5, yaw: 0.0 },
                    robot_z: 0.0,
                    surfaces_3d: &[],
                    visited_goals: &[],
            failed_goals: &[],
                    stamp_s: step as f64,
                    map_frame: "map",
                    directed_target: None,
                    directed_intent_revision: 0,
                    map: make_live_identity(step as u64, 1),
                },
                || false,
            );
            assert!(d.diagnostics.state_committed, "step {step} rejected: {}", d.reason);
        }

        // Advance past the newest branch into an empty dead-end rolling window.
        let empty = make_cells(w, h, CELL_FREE);
        let dead_x = ((total + 1) as f64) * 12.0;
        let d_dead = policy.plan(
            &ExploreInput {
                exploration_grid: GridView {
                    width: w,
                    height: h,
                    resolution: 1.0,
                    origin_x: dead_x - 5.0,
                    origin_y: -6.0,
                    cells: &empty,
                },
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: dead_x, y: 0.5, yaw: 0.0 },
                robot_z: 0.0,
                surfaces_3d: &[],
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: (total + 1) as f64,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity((total + 1) as u64, 1),
            },
            || false,
        );
        assert_eq!(d_dead.reason, "relocating_to_global_frontier");
        let last_branch_x = (total as f64) * 12.0;
        assert!(
            d_dead.route.last().is_some_and(|p| (p.x - last_branch_x).abs() <= 4.0),
            "expected relocation to newest high-value branch near x={last_branch_x}, route_end={:?}",
            d_dead.route.last()
        );
    }

    // Mid-stair climb must not abort to chase a Floor 1 sliver beneath the stairs, and a stale
    // in-window Floor 1 global frontier with only a sub-threshold leftover cell must prune instead
    // of blocking Stair 1 ascent.
    #[test]
    fn stair_commit_and_zombie_prune() {
        let w = 24;
        let h = 16;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let build = |f1_full_cluster: bool, f1_stray_cell: bool| -> Vec<SurfaceNode3D> {
            let mut nodes = Vec::new();
            // Floor 1 deck: col 2..12, row 4..10 at z = 0.0 (frontier behind stairs at col 2).
            for r in 4..=10 {
                for c in 2..=12 {
                    let is_fr = (f1_full_cluster && c == 2 && (5..=9).contains(&r))
                        || (f1_stray_cell && c == 2 && r == 7);
                    nodes.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: 0.0,
                        terrain_cost: 0,
                        flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                    });
                }
            }
            // Staircase ascending +X along row 6..=8 from col 6 (z=0.2) to col 12 (z=1.4).
            for (step, c) in (6..=12).enumerate() {
                let z = (step as f32 + 1.0) * 0.2;
                for r in 6..=8 {
                    nodes.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: z,
                        terrain_cost: 20,
                        flags: SURFACE_FLAG_STAIR,
                    });
                }
            }
            // Floor 2 deck: col 13..16, row 5..9 at z = 1.6 with frontier at col 16.
            for r in 5..=9 {
                for c in 13..=16 {
                    nodes.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: 1.6,
                        terrain_cost: 0,
                        flags: if c == 16 { SURFACE_FLAG_FRONTIER } else { 0 },
                    });
                }
            }
            nodes
        };

        // Case 1: Robot already on stair Step 2 (col 7 -> x=3.75, y=3.75, z=0.40) facing +X;
        // even with a Floor 1 cluster at col 2 (|0.0 - 0.4| <= 0.75), it must keep climbing.
        let mut p1 = TarePolicy::new(LtExploreTareConfig::default()).unwrap();
        let s1 = build(true, false);
        let d_stair = p1.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 3.75, y: 3.75, yaw: 0.0 },
                robot_z: 0.84, // stair z=0.40 + 0.44 body offset
                surfaces_3d: &s1,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(d_stair.has_goal);
        assert!(
            d_stair.goal_z > 1.2,
            "mid-stair robot must stay committed upward instead of chasing Floor 1 sliver, got goal_z={}",
            d_stair.goal_z
        );

        // Case 2: Remember a Floor 1 frontier on gen 1 (from col 5), then shrink it to a single
        // sub-threshold stray cell on gen 2; the stale in-window GlobalFrontier must prune and
        // allow Stair 1/2F ascent instead of triggering in-window ping-pong.
        let mut p2 = TarePolicy::new(LtExploreTareConfig::default()).unwrap();
        let d1 = p2.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 2.75, y: 3.75, yaw: std::f64::consts::PI },
                robot_z: 0.44,
                surfaces_3d: &s1,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(d1.has_goal && d1.goal_z < 0.5);

        let s2 = build(false, true);
        let d2 = p2.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 2.75, y: 3.75, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &s2,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 2.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(2, 1),
            },
            || false,
        );
        assert!(d2.has_goal);
        assert!(
            d2.goal_z > 1.2,
            "stale in-window Floor 1 zombie frontier must prune so robot climbs to 2F, got goal_z={} reason={}",
            d2.goal_z,
            d2.reason
        );

        // Case 3: Descending stair (col 10, z=1.0, yaw=PI facing -X downhill) with Floor 2 deck
        // also present in the -X half-plane must stay committed downhill instead of U-turning up.
        let mut s_desc = build(true, false);
        for r in 9..=11 {
            for c in 4..=8 {
                s_desc.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: 1.6,
                    terrain_cost: 0,
                    flags: if c == 4 { SURFACE_FLAG_FRONTIER } else { 0 },
                });
            }
        }
        // Connect Floor 2 south-west deck back to top of stairs at col 13 so it is reachable.
        for c in 8..=13 {
            s_desc.push(SurfaceNode3D {
                row: 9,
                col: c,
                z_m: 1.6,
                terrain_cost: 0,
                flags: 0,
            });
        }
        let mut p3 = TarePolicy::new(LtExploreTareConfig::default()).unwrap();
        let d_desc = p3.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D {
                    x: 5.25,
                    y: 3.75,
                    yaw: std::f64::consts::PI,
                },
                robot_z: 1.44, // stair z=1.00 + 0.44 body offset
                surfaces_3d: &s_desc,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(d_desc.has_goal);
        assert!(
            d_desc.goal_z < 0.5,
            "descending stair robot must stay committed downhill, got goal_z={}",
            d_desc.goal_z
        );

        // Case 4: Un-clearable lip cluster already visited nearby transitions cleanly to
        // returning_home instead of looping forever in blocked.
        let mut p4 = TarePolicy::new(LtExploreTareConfig::default()).unwrap();
        let _ = p4.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 2.25, y: 3.75, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &s1,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        let visited_all = [
            LtExplorePose3D { x: 1.5, y: 3.75, z: 0.0, yaw: 0.0 },
            LtExplorePose3D { x: 8.25, y: 3.75, z: 1.6, yaw: 0.0 },
        ];
        // Scan Floor 2 once (gen 2) so Floor 2 lip cells enter 3D coverage, then verify gen 3
        // completes and transitions cleanly to returning_home instead of looping in blocked.
        let _ = p4.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 7.25, y: 3.75, yaw: 0.0 },
                robot_z: 2.04,
                surfaces_3d: &s1,
                visited_goals: &visited_all,
                failed_goals: &[],
                stamp_s: 2.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(2, 1),
            },
            || false,
        );
        let d_ret = p4.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 7.25, y: 3.75, yaw: std::f64::consts::PI },
                robot_z: 2.04,
                surfaces_3d: &s1,
                visited_goals: &visited_all,
                failed_goals: &[],
                stamp_s: 3.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(3, 1),
            },
            || false,
        );
        assert_eq!(d_ret.diagnostics.phase, "return_home");
        assert_eq!(d_ret.reason, "returning_home");
    }

    // Floor 2 frontiers glimpsed from a staircase must anchor to the staircase (not a Floor 1
    // keypose beneath the slab) and re-anchor onto Floor 2 as soon as a Floor 2 keypose exists.
    #[test]
    fn anchor_3d_no_floor_jump() {
        let w = 36;
        let h = 20;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut kp_cfg = LtExploreKeyposeConfig::default();
        kp_cfg.min_node_distance_m = 0.75;
        kp_cfg.connect_distance_m = 6.0;
        let mut graph = KeyposeGraph::new(kp_cfg).unwrap();
        let mut never = || false;

        // Node 0: F1 start, Node 1: F1 room directly under F2 target, Node 2: stair foot,
        // Node 3: mid-stair (still > SAME_FLOOR_DZ_M below F2 z=1.80).
        let trail = [
            (1.5, 2.0, 0.48),
            (6.67, 5.67, 0.48),
            (2.5, 2.0, 0.48),
            (3.5, 2.0, 0.96),
        ];
        for (i, &(x, y, z)) in trail.iter().enumerate() {
            graph
                .update_3d(
                    LtExplorePose3D { x, y, z, yaw: 0.0 },
                    &grid,
                    (i + 1) as u64,
                    &mut never,
                )
                .unwrap();
        }
        let f2_pose = LtExplorePose3D {
            x: 6.67,
            y: 5.67,
            z: 1.80,
            yaw: 0.0,
        };
        let (idx_stair, _) = graph.nearest_node_3d(f2_pose, &grid).unwrap();
        assert_eq!(
            idx_stair, 3,
            "before F2 keypose exists, must pick stair node 3 over F1 node 1 beneath slab"
        );
        assert!(graph.same_floor_node_3d(f2_pose, &grid).is_none());

        // Add a distant F2 keypose beyond 1.5*connect_distance_m (9.83 m > 9.0 m):
        // must still anchor on Floor 2 and NEVER fall back to Floor 1 beneath the slab.
        graph
            .update_3d(
                LtExplorePose3D {
                    x: 16.5,
                    y: 5.67,
                    z: 2.24,
                    yaw: 0.0,
                },
                &grid,
                5,
                &mut never,
            )
            .unwrap();
        let (idx_f2_far, _) = graph.nearest_node_3d(f2_pose, &grid).unwrap();
        assert_eq!(
            idx_f2_far, 4,
            "once any same-floor F2 keypose exists, must never jump to F1 beneath slab"
        );

        // Add a closer F2 keypose and confirm anchor updates to it.
        graph
            .update_3d(
                LtExplorePose3D {
                    x: 8.0,
                    y: 5.67,
                    z: 2.24,
                    yaw: 0.0,
                },
                &grid,
                6,
                &mut never,
            )
            .unwrap();
        let (idx_f2_near, _) = graph.nearest_node_3d(f2_pose, &grid).unwrap();
        assert_eq!(idx_f2_near, 5);

        // End-to-end TarePolicy: F2 frontier glimpsed on Stair 1 must NOT anchor to an F1 room
        // directly below it, and must re-anchor onto F2 once the robot reaches F2.
        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 3.0;
        cfg.candidate_radius_m = 2.0;
        cfg.min_goal_distance_m = 0.5;
        cfg.keypose_min_distance_m = 0.75;
        let mut policy = TarePolicy::new(cfg).unwrap();

        let build_window = |origin_x: f64, f2_west_fr: bool| -> (GridView<'_>, Vec<SurfaceNode3D>) {
            let g = GridView {
                width: 24,
                height: 20,
                resolution: 0.5,
                origin_x,
                origin_y: 0.0,
                cells: &cells[..(24 * 20)],
            };
            let mut nodes = Vec::new();
            for r in 2..=16 {
                for c in 0..24 {
                    let (wx, wy) = cell_to_world(&g, r, c);
                    if (0.5..=14.5).contains(&wx) && (1.0..=8.5).contains(&wy) {
                        nodes.push(SurfaceNode3D {
                            row: r,
                            col: c,
                            z_m: 0.0,
                            terrain_cost: 0,
                            flags: 0,
                        });
                    }
                    // Stair 1 along y in [1.75, 2.75] (rows 3..=5), x from 2.25..5.75 (8 steps).
                    if (3..=5).contains(&r) && wx >= 2.1 && wx <= 5.9 {
                        let step = ((wx - 2.25) / 0.5).round().clamp(0.0, 7.0) as i32;
                        nodes.push(SurfaceNode3D {
                            row: r,
                            col: c,
                            z_m: (step + 1) as f32 * 0.2,
                            terrain_cost: 20,
                            flags: SURFACE_FLAG_STAIR,
                        });
                    }
                    // Floor 2 deck across x in [6.0, 22.0], y in [1.0, 8.5].
                    if (6.0..=22.0).contains(&wx) && (1.0..=8.5).contains(&wy) {
                        let is_fr = f2_west_fr && (wx - 6.75).abs() < 0.3 && (10..=14).contains(&r);
                        nodes.push(SurfaceNode3D {
                            row: r,
                            col: c,
                            z_m: 1.8,
                            terrain_cost: 0,
                            flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                        });
                    }
                }
            }
            (g, nodes)
        };

        // Gen 1: visit Floor 1 directly beneath the future F2 frontier (6.75, 6.25, 0.48).
        let (g1, s1) = build_window(0.0, true);
        let _ = policy.plan(
            &ExploreInput {
                exploration_grid: g1,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 6.75, y: 6.25, yaw: std::f64::consts::PI },
                robot_z: 0.48,
                surfaces_3d: &s1,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );

        // Gen 2: climb Stair 1 to (3.75, 2.25, 1.04) and glimpse F2 frontier at (6.75, 6.25, 1.8).
        let d_stair = policy.plan(
            &ExploreInput {
                exploration_grid: g1,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 3.75, y: 2.25, yaw: 0.0 },
                robot_z: 1.04,
                surfaces_3d: &s1,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 2.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(2, 1),
            },
            || false,
        );
        assert!(d_stair.has_goal && d_stair.goal_z > 1.2);

        // Gen 3: reach Floor 2 East at (16.25, 6.25, 2.24) where the West F2 frontier rolled out
        // of the local window [10.0, 22.0]; relocation must stay on Floor 2 (upgraded F2 anchor),
        // not backtrack down Stair 1 to Floor 1.
        let (g3, s3) = build_window(10.0, false);
        let d_reloc = policy.plan(
            &ExploreInput {
                exploration_grid: g3,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 16.25, y: 6.25, yaw: 0.0 },
                robot_z: 2.24,
                surfaces_3d: &s3,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 3.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(3, 1),
            },
            || false,
        );
        assert_eq!(d_reloc.reason, "relocating_to_global_frontier");
        assert!(
            d_reloc.goal_z > 1.3,
            "F2 relocation must stay on Floor 2 via upgraded F2 anchor, got goal_z={}",
            d_reloc.goal_z
        );
        assert!(
            d_reloc.route.len() <= 2,
            "upgraded F2 anchor should route directly on Floor 2 instead of detouring via F1, route={:?}",
            d_reloc.route
        );
    }

    // Synthetic 3-floor (0.0 / 1.8 / 3.6 m) building with opposite-direction Stair 1 (+X) and
    // Stair 2 (-X): verifies 1F -> 2F -> 3F sequence, zero cross-floor coverage aliasing, and
    // multi-hop return_home staying <= 9.5 m per 3D surface segment back to 1F Home.
    #[test]
    fn tare_3floor_loop() {
        let w = 32;
        let h = 20;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let build_3f = |f1_fr: bool, f2_fr: bool, f3_fr: bool| -> Vec<SurfaceNode3D> {
            let mut nodes = Vec::new();
            // Floor 1 (z = 0.0) across rows 2..=17, cols 2..=29.
            for r in 2..=17 {
                for c in 2..=29 {
                    let is_fr = f1_fr && c == 2 && (11..=16).contains(&r);
                    nodes.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: 0.0,
                        terrain_cost: 0,
                        flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                    });
                }
            }
            // Stair 1 ascending +X: rows 3..=5, cols 19..=26, z = 0.2..1.6 (over Floor 1).
            for (step, c) in (19..=26).enumerate() {
                let z = (step as f32 + 1.0) * 0.2;
                for r in 3..=5 {
                    nodes.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: z,
                        terrain_cost: 20,
                        flags: SURFACE_FLAG_STAIR,
                    });
                }
            }
            // Floor 2 (z = 1.8) with stairwell cutout above Stair 1.
            for r in 2..=17 {
                for c in 2..=29 {
                    if (3..=5).contains(&r) && (19..=26).contains(&c) {
                        continue;
                    }
                    let is_fr = f2_fr && c == 2 && (11..=16).contains(&r);
                    nodes.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: 1.8,
                        terrain_cost: 0,
                        flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                    });
                }
            }
            // Stair 2 ascending -X: rows 14..=16, cols 12 down to 5, z = 2.0..3.4 (over Floor 2).
            for (step, c) in (5..=12).rev().enumerate() {
                let z = 1.8 + (step as f32 + 1.0) * 0.2;
                for r in 14..=16 {
                    nodes.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: z,
                        terrain_cost: 20,
                        flags: SURFACE_FLAG_STAIR,
                    });
                }
            }
            // Floor 3 (z = 3.6) with stairwell cutout above Stair 2.
            for r in 2..=17 {
                for c in 2..=29 {
                    if (14..=16).contains(&r) && (5..=12).contains(&c) {
                        continue;
                    }
                    let is_fr = f3_fr && c == 2 && (11..=16).contains(&r);
                    nodes.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: 3.6,
                        terrain_cost: 0,
                        flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                    });
                }
            }
            nodes
        };

        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 4.0;
        cfg.candidate_radius_m = 2.0;
        cfg.min_goal_distance_m = 0.5;
        cfg.keypose_min_distance_m = 0.75;
        cfg.return_home_distance_m = 0.75;
        let mut policy = TarePolicy::new(cfg).unwrap();
        let mut gen = 0u64;
        let mut visited: Vec<LtExplorePose3D> = Vec::new();
        let mut step_plan = |pol: &mut TarePolicy,
                             surf: &[SurfaceNode3D],
                             x: f64,
                             y: f64,
                             z: f64,
                             yaw: f64,
                             vis: &[LtExplorePose3D]|
         -> ExploreDecision {
            gen += 1;
            pol.plan(
                &ExploreInput {
                    exploration_grid: grid,
                    live_observation_grid: None,
                    robot_pose: LtExplorePose2D { x, y, yaw },
                    robot_z: z,
                    surfaces_3d: surf,
                    visited_goals: vis,
                    failed_goals: &[],
                    stamp_s: gen as f64,
                    map_frame: "map",
                    directed_target: None,
                    directed_intent_revision: 0,
                    map: make_live_identity(gen, 1),
                },
                || false,
            )
        };

        // 1. All 3 floors active: on 1F near Home, must pick 1F first.
        let s_all = build_3f(true, true, true);
        let home = (2.25, 2.25, 0.44);
        let d1 = step_plan(&mut policy, &s_all, home.0, home.1, home.2, 0.0, &visited);
        assert!(d1.has_goal && d1.goal_z.abs() <= SAME_FLOOR_DZ_M, "expected 1F goal, got z={}", d1.goal_z);

        // Scan 1F West area directly underneath 2F/3F frontiers, then walk East to Stair 1 foot.
        let d_1f_cov = step_plan(&mut policy, &s_all, 2.25, 6.75, 0.44, std::f64::consts::PI, &visited);
        let cov_1f = d_1f_cov.diagnostics.covered_cells;
        visited.push(LtExplorePose3D { x: 2.25, y: 6.75, z: 0.0, yaw: 0.0 });
        let s_23 = build_3f(false, true, true);
        for &(x, y, z) in &[(5.75, 2.25, 0.44), (9.25, 2.25, 0.44)] {
            let _ = step_plan(&mut policy, &s_23, x, y, z, 0.0, &visited);
        }

        // 2. Climb Stair 1 (+X): verify mid-stair upward commitment even with 1F frontier present.
        let d_s1 = step_plan(&mut policy, &s_all, 11.25, 2.25, 1.24, 0.0, &visited); // col 22, z_g=0.8
        assert!(d_s1.has_goal && d_s1.goal_z > 1.0, "Stair 1 +X ascent must commit upward, got z={}", d_s1.goal_z);

        // Arrive on 2F landing (col 27, row 4, z_g=1.8): with 2F and 3F active, must pick 2F first.
        let d_2f = step_plan(&mut policy, &s_23, 13.75, 2.25, 2.24, std::f64::consts::PI, &visited);
        assert!(
            d_2f.has_goal && (d_2f.goal_z - 1.8).abs() <= SAME_FLOOR_DZ_M,
            "on 2F must clear 2F before 3F, got z={}",
            d_2f.goal_z
        );
        // Walk across 2F to West edge directly above 1F visited/covered area, then to Stair 2 foot.
        let _ = step_plan(&mut policy, &s_23, 8.75, 4.75, 2.24, std::f64::consts::PI, &visited);
        let d_2f_cov = step_plan(&mut policy, &s_23, 2.25, 6.75, 2.24, std::f64::consts::PI, &visited);
        assert_eq!(
            d_2f_cov.candidates.first().map(|c| c.revisit_penalty),
            Some(0.0),
            "1F coverage must not alias onto 2F directly above"
        );
        let cov_2f = d_2f_cov.diagnostics.covered_cells;
        assert!(cov_2f > cov_1f, "2F scan must add distinct 3D coverage cells");
        visited.push(LtExplorePose3D { x: 2.25, y: 6.75, z: 1.8, yaw: 0.0 });

        // Scan right beside Stair 2 bottom (col 13, row 15, z_g=1.8): must not pre-cover 3F above.
        let _ = step_plan(&mut policy, &s_23, 6.75, 7.75, 2.24, std::f64::consts::PI, &visited);

        // 3. 2F cleared: ascend opposite-direction Stair 2 (-X, yaw=PI) over 2F deck; must commit
        // upward toward 3F even if a 2F frontier is present behind it.
        let d_s2 = step_plan(&mut policy, &s_23, 4.75, 7.75, 3.04, std::f64::consts::PI, &visited); // col 9, z_g=2.6
        assert!(
            d_s2.has_goal && d_s2.goal_z > 2.8,
            "Stair 2 -X ascent must commit upward to 3F, got z={}",
            d_s2.goal_z
        );

        // Arrive on 3F landing (col 4, row 15, z_g=3.6): 3F West frontier directly above 1F & 2F
        // must have zero revisit penalty (zero cross-floor coverage aliasing from 1F, 2F, or Stair 2).
        let s_3 = build_3f(false, false, true);
        let d_3f = step_plan(&mut policy, &s_3, 2.25, 7.75, 4.04, std::f64::consts::PI, &visited);
        assert!(
            d_3f.has_goal && (d_3f.goal_z - 3.6).abs() <= SAME_FLOOR_DZ_M,
            "on 3F must target 3F frontier, got z={}",
            d_3f.goal_z
        );
        assert_eq!(
            d_3f.candidates.first().map(|c| c.revisit_penalty),
            Some(0.0),
            "1F/2F/Stair 2 coverage must not alias onto 3F (z=3.6)"
        );
        let d_3f_cov = step_plan(&mut policy, &s_3, 2.25, 6.75, 4.04, 0.0, &visited);
        assert!(
            d_3f_cov.diagnostics.covered_cells > cov_2f,
            "3F scan must add distinct 3D coverage cells"
        );
        visited.push(LtExplorePose3D { x: 2.25, y: 6.75, z: 3.6, yaw: 0.0 });

        // Walk to East end of 3F so total 3D surface distance back to 1F Home exceeds 30 m.
        let s_done = build_3f(false, false, false);
        for &(x, y, z) in &[
            (5.75, 5.25, 4.04),
            (9.75, 3.75, 4.04),
            (14.25, 2.25, 4.04),
        ] {
            let _ = step_plan(&mut policy, &s_3, x, y, z, 0.0, &visited);
        }

        // 4. All 3 floors cleared: execute closed-loop multi-hop return_home from 3F East ->
        // Stair 2 -> 2F -> Stair 1 -> 1F -> Home, verifying every hop <= 9.5 m surface path
        // and verifying the returning_home latch ignores transient mid-descent frontiers.
        let cols_done = build_surface_columns(&s_done, w, h);
        let (mut rx, mut ry, mut rz) = (14.25, 2.25, 4.04);
        let mut hops = 0usize;
        let mut saw_2f = false;
        let mut saw_1f = false;
        let mut reached_home = false;
        for step in 0..16 {
            // Re-inject a transient 2F frontier on step 2 to confirm returning_home stays latched.
            let surf_now: &[SurfaceNode3D] = if step == 2 { &s_23 } else { &s_done };
            let dec = step_plan(&mut policy, surf_now, rx, ry, rz, 0.0, &visited);
            if dec.done {
                assert_eq!(dec.reason, "exploration_complete");
                assert!(!dec.has_goal, "completed return_home must not leave a stale goal");
                assert!(dec.route.is_empty(), "completed return_home must not leave a stale route");
                let home_dist = (rx - home.0).hypot(ry - home.1).hypot(rz - home.2);
                assert!(home_dist <= cfg.return_home_distance_m + 1e-6);
                reached_home = true;
                break;
            }
            assert_eq!(dec.reason, "returning_home", "hop {step} broke returning_home latch");
            assert!(dec.has_goal);

            // Verify actual 3D surface path length to this hop's target stays <= 9.5 m.
            let surf = analyze_surfaces_3d(
                &s_done,
                &cols_done,
                &grid,
                LtExplorePose3D { x: rx, y: ry, z: rz, yaw: 0.0 },
                cfg.surface_risk_limit,
                cfg.surface_max_step_m,
                cfg.min_frontier_size,
            );
            let gc = world_to_cell(&grid, dec.goal_x, dec.goal_y).unwrap();
            let hop_len = cols_done[(gc.row as usize) * (w as usize) + (gc.col as usize)]
                .iter()
                .filter(|&&i| (f64::from(s_done[i].z_m) - dec.goal_z).abs() <= 0.35)
                .map(|&i| surf.path_len_m[i])
                .fold(f64::INFINITY, f64::min);
            let max_hop_m = max_3d_segment_path_m(cfg.segment_max_distance_m);
            assert!(
                hop_len <= max_hop_m + 1e-6,
                "return_home hop {step} exceeded {max_hop_m:.2} m 3D surface limit: hop_len={hop_len:.2}m from ({rx:.2},{ry:.2},{rz:.2}) to ({:.2},{:.2},{:.2})",
                dec.goal_x,
                dec.goal_y,
                dec.goal_z
            );
            if (dec.goal_z - 1.8).abs() <= 0.4 {
                saw_2f = true;
            }
            if dec.goal_z <= 0.4 {
                saw_1f = true;
            }
            rx = dec.goal_x;
            ry = dec.goal_y;
            rz = dec.goal_z + 0.44;
            hops += 1;
        }
        assert!(reached_home, "failed to reach 1F Home within 16 return_home hops");
        assert!(hops >= 4, "expected multi-hop 3F->2F->1F descent, got hops={hops}");
        assert!(saw_2f && saw_1f, "expected descent through 2F and 1F (saw_2f={saw_2f}, saw_1f={saw_1f})");
    }

    // P1-01: 3D coverage must not penetrate a wall into an adjacent room, and lip_done_r must
    // not swallow an unvisited room entrance across a wall or 1.8 m away from a corridor goal.
    #[test]
    fn walled_room_cov_and_lip() {
        let w = 24;
        let h = 16;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        // West corridor (cols 2..=7), solid partition wall at col 8 (rows 4..=13),
        // south doorway at rows 2..=3, East room (cols 9..=16) with frontier at col 11.
        let mut nodes = Vec::new();
        for r in 2..=13 {
            for c in 2..=16 {
                if c == 8 && r >= 4 {
                    continue;
                }
                let is_fr = c == 11 && (6..=10).contains(&r);
                nodes.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: 0.0,
                    terrain_cost: 0,
                    flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                });
            }
        }
        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 5.0;
        cfg.candidate_radius_m = 2.5;
        cfg.novelty_radius_m = 1.0;
        let mut policy = TarePolicy::new(cfg).unwrap();

        // Gen 1: robot walks corridor west of the wall at (3.25, 4.25), only 2.5 m straight-line
        // from the East room frontier (5.75, 4.25), reachable via the south doorway.
        let d1 = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 3.25, y: 4.25, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &nodes,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(d1.has_goal);

        // Gen 2: robot visits a corridor goal at (3.75, 4.25) (2.0 m from room frontier, across
        // the wall). Room frontier must have 0% coverage (revisit_penalty == 0.0) and must NOT
        // be skipped by lip_done_r.
        let visited = [LtExplorePose3D { x: 3.75, y: 4.25, z: 0.0, yaw: 0.0 }];
        let d2 = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 3.75, y: 1.25, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &nodes,
                visited_goals: &visited,
                failed_goals: &[],
                stamp_s: 2.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(2, 1),
            },
            || false,
        );
        assert!(d2.has_goal, "walled room entrance must not be swallowed, reason={}", d2.reason);
        assert!(
            d2.goal_x > 4.25,
            "viewpoint must be on the visible East side of wall (x>4.25), got x={}",
            d2.goal_x
        );
        assert_eq!(
            d2.candidates.first().map(|c| c.revisit_penalty),
            Some(0.0),
            "3D coverage must not penetrate partition wall into East room"
        );

        // Open doorway check: even after LOS coverage from a corridor, a visited corridor goal
        // 1.8 m away (< old 2.5 m lip_done_r, > 1.0 m novelty_radius_m) must not skip the doorway.
        let mut open_nodes = Vec::new();
        for r in 2..=13 {
            for c in 2..=14 {
                let is_fr = c == 12 && (6..=10).contains(&r);
                open_nodes.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: 0.0,
                    terrain_cost: 0,
                    flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                });
            }
        }
        let mut p_open = TarePolicy::new(cfg).unwrap();
        let _ = p_open.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 4.25, y: 4.25, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &open_nodes,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        let far_corridor_visit = [LtExplorePose3D { x: 4.45, y: 4.25, z: 0.0, yaw: 0.0 }]; // 1.8 m from x=6.25
        let d_open = p_open.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 3.25, y: 4.25, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &open_nodes,
                visited_goals: &far_corridor_visit,
                failed_goals: &[],
                stamp_s: 2.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(2, 1),
            },
            || false,
        );
        assert!(
            d_open.has_goal && d_open.reason != "returning_home",
            "corridor visit 1.8 m away must not skip open doorway via lip_done_r, got {}",
            d_open.reason
        );
    }

    // P1-02: A 3F frontier glimpsed from 2F must enter global_frontiers BEFORE same_floor_first
    // filtering so it survives rolling out of the 2F window and is visited after 2F completes.
    #[test]
    fn cross_floor_global_mem() {
        let w = 24;
        let h = 16;
        let cells = make_cells(w, h, CELL_FREE);
        let build_window = |origin_x: f64, f2_east_fr: bool, f3_west_fr: bool| -> (GridView<'_>, Vec<SurfaceNode3D>) {
            let g = GridView {
                width: w,
                height: h,
                resolution: 0.5,
                origin_x,
                origin_y: 0.0,
                cells: &cells,
            };
            let mut nodes = Vec::new();
            for r in 2..=13 {
                for c in 0..w {
                    let (wx, wy) = cell_to_world(&g, r, c);
                    // 2F long corridor spanning x in [1.0, 26.0], y in [1.0, 6.5], z = 1.8.
                    if (1.0..=26.0).contains(&wx) && (1.0..=6.5).contains(&wy) {
                        let is_fr = f2_east_fr && (wx - 10.75).abs() < 0.3 && (4..=9).contains(&r);
                        nodes.push(SurfaceNode3D {
                            row: r,
                            col: c,
                            z_m: 1.8,
                            terrain_cost: 0,
                            flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                        });
                    }
                    // Stair 2 ascending -X near West end: x in [2.25..5.75], y in [1.75..2.75].
                    if (3..=5).contains(&r) && wx >= 2.1 && wx <= 5.9 {
                        let step = ((5.75 - wx) / 0.5).round().clamp(0.0, 7.0) as i32;
                        nodes.push(SurfaceNode3D {
                            row: r,
                            col: c,
                            z_m: 1.8 + (step + 1) as f32 * 0.2,
                            terrain_cost: 20,
                            flags: SURFACE_FLAG_STAIR,
                        });
                    }
                    // 3F landing at West end: x in [0.5..2.0], y in [1.0..6.5], z = 3.6.
                    if (0.5..=2.0).contains(&wx) && (1.0..=6.5).contains(&wy) {
                        let is_fr = f3_west_fr && (wx - 1.25).abs() < 0.3 && (4..=10).contains(&r);
                        nodes.push(SurfaceNode3D {
                            row: r,
                            col: c,
                            z_m: 3.6,
                            terrain_cost: 0,
                            flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                        });
                    }
                }
            }
            (g, nodes)
        };

        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 4.5;
        cfg.candidate_radius_m = 2.0;
        cfg.min_goal_distance_m = 0.5;
        cfg.keypose_min_distance_m = 0.75;
        cfg.same_floor_first = 1;
        let mut policy = TarePolicy::new(cfg).unwrap();

        // Gen 1: robot on 2F near Stair 2 sees BOTH 2F East frontier AND 3F West frontier.
        // Same-floor-first must dispatch 2F while preserving 3F in global_frontiers.
        let (g1, s1) = build_window(0.0, true, true);
        let d1 = policy.plan(
            &ExploreInput {
                exploration_grid: g1,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 6.25, y: 2.25, yaw: 0.0 },
                robot_z: 2.24,
                surfaces_3d: &s1,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(d1.has_goal);
        assert!((d1.goal_z - 1.8).abs() <= SAME_FLOOR_DZ_M, "must clear 2F first, got z={}", d1.goal_z);

        // Gen 2-4: walk East along 2F so Stair 2 + 3F roll completely out of the rolling window.
        let visited_2f = [LtExplorePose3D { x: 10.75, y: 3.25, z: 1.8, yaw: 0.0 }];
        for (gen, origin_x, rx) in [(2u64, 6.0, 10.75), (3u64, 12.0, 16.25)] {
            let (g, s) = build_window(origin_x, false, true);
            let _ = policy.plan(
                &ExploreInput {
                    exploration_grid: g,
                    live_observation_grid: None,
                    robot_pose: LtExplorePose2D { x: rx, y: 3.25, yaw: 0.0 },
                    robot_z: 2.24,
                    surfaces_3d: &s,
                    visited_goals: &visited_2f,
                failed_goals: &[],
                    stamp_s: gen as f64,
                    map_frame: "map",
                    directed_target: None,
                    directed_intent_revision: 0,
                    map: make_live_identity(gen, 1),
                },
                || false,
            );
        }

        // Gen 4: 2F East dead-end (window [14, 26], zero local frontiers); must relocate back
        // toward Stair 2 / 3F instead of completing or returning home!
        let (g4, s4) = build_window(14.0, false, false);
        let d_reloc = policy.plan(
            &ExploreInput {
                exploration_grid: g4,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 21.25, y: 3.25, yaw: 0.0 },
                robot_z: 2.24,
                surfaces_3d: &s4,
                visited_goals: &visited_2f,
                failed_goals: &[],
                stamp_s: 4.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(4, 1),
            },
            || false,
        );
        assert!(!d_reloc.done, "must not complete while remembered 3F frontier remains");
        assert_eq!(
            d_reloc.reason, "relocating_to_global_frontier",
            "3F frontier must survive into global_frontiers, got {}",
            d_reloc.reason
        );
        assert!(d_reloc.goal_x < 20.0, "must backtrack West toward Stair 2, got x={}", d_reloc.goal_x);

        // Gen 5: arrive back at Stair 2 foot with 2F clear -> now climbs to 3F!
        let (g5, s5) = build_window(0.0, false, true);
        let d_3f = policy.plan(
            &ExploreInput {
                exploration_grid: g5,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 6.25, y: 2.25, yaw: std::f64::consts::PI },
                robot_z: 2.24,
                surfaces_3d: &s5,
                visited_goals: &visited_2f,
                failed_goals: &[],
                stamp_s: 5.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(5, 1),
            },
            || false,
        );
        assert!(d_3f.has_goal && d_3f.goal_z > 2.8, "must climb to 3F after 2F completes, got z={}", d_3f.goal_z);
    }

    // P1-03: Uncovered clusters excluded by min_goal_distance_m stay blocked (not complete),
    // and a genuinely new uncovered room appearing during returning_home unlatches return.
    #[test]
    fn return_home_unlatch_and_block() {
        let w = 20;
        let h = 14;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let build = |fr_col: Option<i32>| -> Vec<SurfaceNode3D> {
            let mut nodes = Vec::new();
            for r in 3..=10 {
                for c in 2..=16 {
                    let is_fr = fr_col.is_some_and(|fc| c == fc && (5..=8).contains(&r));
                    nodes.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: 0.0,
                        terrain_cost: 0,
                        flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                    });
                }
            }
            nodes
        };

        // Part A: An uncovered cluster whose viewpoints are all < min_goal_distance_m must
        // report blocked, never exploration_complete/returning_home even when visited_goals != [].
        let mut cfg = LtExploreTareConfig::default();
        cfg.min_goal_distance_m = 6.0;
        cfg.candidate_radius_m = 1.5;
        cfg.sensor_range_m = 3.0;
        let mut pol_blk = TarePolicy::new(cfg).unwrap();
        let s_near = build(Some(6));
        let prev_vis = [LtExplorePose3D { x: 7.25, y: 3.25, z: 0.0, yaw: 0.0 }];
        let d_blk = pol_blk.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 2.25, y: 3.25, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &s_near,
                visited_goals: &prev_vis,
                failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(!d_blk.done);
        assert_eq!(d_blk.diagnostics.phase, "blocked");
        assert_eq!(d_blk.reason, "no_reachable_viewpoint");

        // Part B: Latch returning_home when all frontiers clear, then reveal a genuinely new
        // uncovered room frontier during return -> must unlatch returning_home and explore it.
        let mut cfg2 = LtExploreTareConfig::default();
        cfg2.min_goal_distance_m = 0.5;
        cfg2.sensor_range_m = 2.5;
        cfg2.candidate_radius_m = 1.5;
        let mut pol_ret = TarePolicy::new(cfg2).unwrap();
        let s_empty = build(None);
        let _ = pol_ret.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 1.75, y: 3.25, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &build(Some(15)),
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        // Move to East end with zero frontiers -> latches returning_home toward x=1.75.
        let d_ret = pol_ret.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 7.25, y: 3.25, yaw: std::f64::consts::PI },
                robot_z: 0.44,
                surfaces_3d: &s_empty,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 2.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(2, 1),
            },
            || false,
        );
        assert_eq!(d_ret.reason, "returning_home");

        // While returning at x=5.25, a brand-new uncovered side room opens at rows 12..=13
        // (y=6.25..6.75, > 2.5 m sensor_range from previous path along y=3.25). Must unlatch
        // returning_home and resume exploration toward the newly discovered room.
        let mut s_new_room = build(None);
        for r in 11..=13 {
            for c in 9..=12 {
                s_new_room.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: 0.0,
                    terrain_cost: 0,
                    flags: if r == 13 { SURFACE_FLAG_FRONTIER } else { 0 },
                });
            }
        }
        let d_unlatch = pol_ret.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 5.25, y: 3.25, yaw: std::f64::consts::PI },
                robot_z: 0.44,
                surfaces_3d: &s_new_room,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 3.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(3, 1),
            },
            || false,
        );
        assert!(d_unlatch.has_goal);
        assert_ne!(
            d_unlatch.reason, "returning_home",
            "uncovered new frontier during return must unlatch returning_home"
        );
        assert!(d_unlatch.goal_y > 4.5, "must head toward new uncovered room at y~6.75, got y={}", d_unlatch.goal_y);
    }

    // P1-04: Narrow stair viewpoint 1st/2nd failures call remove_selected_goal so the viewpoint
    // genuinely retries up to 3 times before blacklisting in visited_goals.
    #[test]
    fn stair_retry_remove_goal() {
        let w = 16;
        let h = 10;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        // Narrow 1-cell-wide stair entry leading to a compact frontier at col 8.
        let mut nodes = Vec::new();
        for c in 2..=8 {
            let z = if c <= 4 { 0.0 } else { (c - 4) as f32 * 0.2 };
            let flags = if c == 8 {
                SURFACE_FLAG_FRONTIER | SURFACE_FLAG_STAIR
            } else if c > 4 {
                SURFACE_FLAG_STAIR
            } else {
                0
            };
            nodes.push(SurfaceNode3D {
                row: 5,
                col: c,
                z_m: z,
                terrain_cost: 15,
                flags,
            });
        }
        // Extra frontier cells at col 8 rows 4, 6 so cluster size == 3 (min_frontier_size).
        for r in [4, 6] {
            nodes.push(SurfaceNode3D {
                row: r,
                col: 8,
                z_m: 0.8,
                terrain_cost: 15,
                flags: SURFACE_FLAG_FRONTIER | SURFACE_FLAG_STAIR,
            });
        }
        let mut cfg = LtExploreTareConfig::default();
        cfg.candidate_radius_m = 0.45;
        cfg.min_goal_distance_m = 0.5;
        cfg.novelty_radius_m = 1.0;
        let mut policy = TarePolicy::new(cfg).unwrap();

        let run_gen = |pol: &mut TarePolicy, gen: u64, failed: &[LtExplorePose3D]| -> ExploreDecision {
            pol.plan(
                &ExploreInput {
                    exploration_grid: grid,
                    live_observation_grid: None,
                    robot_pose: LtExplorePose2D { x: 1.25, y: 2.75, yaw: 0.0 },
                    robot_z: 0.44,
                    surfaces_3d: &nodes,
                    visited_goals: &[],
                    failed_goals: failed,
                    stamp_s: gen as f64,
                    map_frame: "map",
                    directed_target: None,
                    directed_intent_revision: 0,
                    map: make_live_identity(gen, 1),
                },
                || false,
            )
        };

        let d1 = run_gen(&mut policy, 1, &[]);
        assert!(d1.has_goal);
        let g1 = LtExplorePose3D { x: d1.goal_x, y: d1.goal_y, z: d1.goal_z, yaw: d1.goal_yaw };

        // Strike 1 non-permanent failure: remove_selected_goal unlocks clean retry on gen 2!
        assert!(policy.remove_selected_goal(g1));
        let d2 = run_gen(&mut policy, 2, &[]);
        assert!(d2.has_goal, "narrow stair must retry after 1st failure, got {}", d2.reason);
        assert!((d2.goal_x - g1.x).hypot(d2.goal_y - g1.y) < 0.1);

        // Strike 2 non-permanent failure: still retries on gen 3.
        assert!(policy.remove_selected_goal(g1));
        let d3 = run_gen(&mut policy, 3, &[]);
        assert!(d3.has_goal);

        // Strike 3 blacklists in visited_goals -> gen 4 no longer selects g1.
        let d4 = run_gen(&mut policy, 4, &[g1]);
        assert!(!d4.has_goal, "3rd failure blacklist must exclude stair viewpoint");
    }

    // P1-05: A 9 m switchback with segment_max_distance_m = 8.0 steps short (<= 6.0 m), exposes
    // far_goal, shrinks budget on over-length, and blacklisting intermediate+far breaks loops.
    #[test]
    fn switchback_step_short() {
        let w = 24;
        let h = 16;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        // U-turn switchback: Flight 1 East (row 3, cols 2..=10, 4.0 m), landing (rows 3..=5,
        // col 10, 1.0 m), Flight 2 West (row 5, cols 10 down to 2, 4.0 m) -> ~9.0 m surface path
        // while Euclidean distance from robot (col 2, row 3) to frontier (col 2, row 5) is ~1.5 m.
        let mut nodes = Vec::new();
        for c in 2..=10 {
            nodes.push(SurfaceNode3D {
                row: 3,
                col: c,
                z_m: (c - 2) as f32 * 0.15,
                terrain_cost: 10,
                flags: if c > 2 { SURFACE_FLAG_STAIR } else { 0 },
            });
        }
        nodes.push(SurfaceNode3D {
            row: 4,
            col: 10,
            z_m: 1.2,
            terrain_cost: 10,
            flags: SURFACE_FLAG_STAIR,
        });
        for c in (2..=10).rev() {
            let z = 1.2 + (10 - c) as f32 * 0.15;
            nodes.push(SurfaceNode3D {
                row: 5,
                col: c,
                z_m: z,
                terrain_cost: 10,
                flags: if c == 2 {
                    SURFACE_FLAG_FRONTIER | SURFACE_FLAG_STAIR
                } else {
                    SURFACE_FLAG_STAIR
                },
            });
        }
        for r in [6, 7] {
            nodes.push(SurfaceNode3D {
                row: r,
                col: 2,
                z_m: 2.4,
                terrain_cost: 0,
                flags: SURFACE_FLAG_FRONTIER,
            });
        }
        let cols = build_surface_columns(&nodes, w, h);

        let mut cfg = LtExploreTareConfig::default();
        cfg.segment_max_distance_m = 8.0;
        cfg.candidate_radius_m = 0.6;
        cfg.min_goal_distance_m = 0.5;
        let mut policy = TarePolicy::new(cfg).unwrap();
        let expected_lim = max_3d_segment_path_m(8.0);
        assert!((expected_lim - 6.0).abs() < 1e-9);

        let robot_pose = LtExplorePose2D { x: 1.25, y: 1.75, yaw: 0.0 };
        let d1 = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose,
                robot_z: 0.44,
                surfaces_3d: &nodes,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );
        assert!(d1.has_goal);
        let far = d1.far_goal.expect("9 m switchback under 8 m limit must expose far_goal");
        assert!(far.z > 2.0, "far_goal must point to 2F switchback end, got z={}", far.z);

        let surf = analyze_surfaces_3d(
            &nodes,
            &cols,
            &grid,
            LtExplorePose3D { x: robot_pose.x, y: robot_pose.y, z: 0.44, yaw: 0.0 },
            cfg.surface_risk_limit,
            cfg.surface_max_step_m,
            cfg.min_frontier_size,
        );
        let gc = world_to_cell(&grid, d1.goal_x, d1.goal_y).unwrap();
        let step_len = cols[(gc.row as usize) * (w as usize) + (gc.col as usize)]
            .iter()
            .filter(|&&i| (f64::from(nodes[i].z_m) - d1.goal_z).abs() <= 0.35)
            .map(|&i| surf.path_len_m[i])
            .fold(f64::INFINITY, f64::min);
        assert!(
            step_len <= expected_lim + 1e-6 && step_len < 8.0,
            "stepped-short target must fit <= 6.0 m budget, got {step_len:.2} m"
        );

        // Shrinking segment budget after simulated segment_exceeds_max_distance steps even shorter.
        let shrunk = policy.shrink_segment_budget();
        assert!(shrunk < expected_lim);
        let d2 = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose,
                robot_z: 0.44,
                surfaces_3d: &nodes,
                visited_goals: &[],
            failed_goals: &[],
                stamp_s: 2.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(2, 1),
            },
            || false,
        );
        let gc2 = world_to_cell(&grid, d2.goal_x, d2.goal_y).unwrap();
        let step_len2 = cols[(gc2.row as usize) * (w as usize) + (gc2.col as usize)]
            .iter()
            .filter(|&&i| (f64::from(nodes[i].z_m) - d2.goal_z).abs() <= 0.35)
            .map(|&i| surf.path_len_m[i])
            .fold(f64::INFINITY, f64::min);
        assert!(step_len2 <= shrunk + 1e-6, "shrunk budget must shorten step to <= {shrunk:.2} m, got {step_len2:.2} m");

        // After 3 strikes on stepped-short target, blacklisting both intermediate + far_goal
        // breaks the infinite re-selection loop.
        let mid = LtExplorePose3D { x: d1.goal_x, y: d1.goal_y, z: d1.goal_z, yaw: d1.goal_yaw };
        let d3 = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose,
                robot_z: 0.44,
                surfaces_3d: &nodes,
                visited_goals: &[],
                failed_goals: &[mid, far],
                stamp_s: 3.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(3, 1),
            },
            || false,
        );
        assert!(!d3.has_goal, "blacklisting stepped-short + far_goal must break retry loop");
    }

    // P2-01: Mid-stair keypose with ground_z=0.80 and body robot_z=1.24 must NOT match a 2F
    // frontier at z=1.80 (true dz=1.00 > 0.75), while preserving body Z for home_3d().
    #[test]
    fn keypose_ground_z_floor() {
        let w = 16;
        let h = 10;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut graph = KeyposeGraph::new(LtExploreKeyposeConfig::default()).unwrap();
        let mut never = || false;
        // Node 0: Home on 1F (ground 0.0, body 0.44).
        graph
            .update_3d_with_ground(
                LtExplorePose3D { x: 1.0, y: 2.0, z: 0.44, yaw: 0.0 },
                0.0,
                &grid,
                1,
                &mut never,
            )
            .unwrap();
        // Node 1: Mid-stair (ground 0.80, body 1.24 -> body dz to 1.80 is 0.56 <= 0.75,
        // but true ground dz is 1.00 > 0.75!).
        graph
            .update_3d_with_ground(
                LtExplorePose3D { x: 3.0, y: 2.0, z: 1.24, yaw: 0.0 },
                0.80,
                &grid,
                2,
                &mut never,
            )
            .unwrap();
        let f2_frontier = LtExplorePose3D { x: 5.0, y: 2.0, z: 1.80, yaw: 0.0 };
        assert!(
            graph.same_floor_node_3d(f2_frontier, &grid).is_none(),
            "mid-stair node (ground_z=0.80, body_z=1.24) must not match 2F z=1.80"
        );
        assert!((graph.home_3d().unwrap().z - 0.44).abs() < 1e-9);

        // Node 2: Arrives on 2F (ground 1.80, body 2.24) -> now matches 2F cleanly.
        graph
            .update_3d_with_ground(
                LtExplorePose3D { x: 5.0, y: 2.0, z: 2.24, yaw: 0.0 },
                1.80,
                &grid,
                3,
                &mut never,
            )
            .unwrap();
        assert_eq!(graph.same_floor_node_3d(f2_frontier, &grid).map(|(i, _)| i), Some(2));
    }

    // P1-C: Failed/blacklisted targets exclude candidate viewpoints via novelty check,
    // but never satisfy `lip_done_r` (`visited_with_surface_los`) as if genuinely reached.
    #[test]
    fn failed_goal_not_lip_visit() {
        let w = 20;
        let h = 14;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let mut nodes = Vec::new();
        for r in 3..=10 {
            for c in 2..=14 {
                let is_fr = c == 10 && (6..=8).contains(&r);
                nodes.push(SurfaceNode3D {
                    row: r,
                    col: c,
                    z_m: 0.0,
                    terrain_cost: 0,
                    flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                });
            }
        }

        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 4.0;
        cfg.min_goal_distance_m = 0.5;
        cfg.candidate_radius_m = 0.45;
        cfg.novelty_radius_m = 1.0;
        cfg.return_home_when_done = 0;
        let mut policy = TarePolicy::new(cfg).unwrap();

        // Gen 1: robot observes and 100%-covers the flat cluster at col 10, rows 6..=8.
        let _ = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 3.75, y: 3.75, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &nodes,
                visited_goals: &[],
                failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );

        // Gen 2: a blacklisted/failed goal right at the centroid excludes nearby viewpoints
        // but must NOT satisfy lip_done_r -> stays blocked, never exploration_complete.
        let p_near = LtExplorePose3D { x: 5.25, y: 3.75, z: 0.0, yaw: 0.0 };
        let d_failed = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 2.25, y: 3.75, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &nodes,
                visited_goals: &[],
                failed_goals: &[p_near],
                stamp_s: 2.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(2, 1),
            },
            || false,
        );
        assert!(!d_failed.done, "failed target must not trigger exploration_complete");
        assert!(!d_failed.has_goal, "failed target must still exclude nearby candidate");
        assert_eq!(d_failed.reason, "no_reachable_viewpoint");
        assert_eq!(d_failed.diagnostics.phase, "blocked");

        // Gen 3: once genuinely reached (in visited_goals), lip_done_r skips the covered
        // flat shadow cluster and completes cleanly.
        let d_visited = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 2.25, y: 3.75, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &nodes,
                visited_goals: &[p_near],
                failed_goals: &[],
                stamp_s: 3.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(3, 1),
            },
            || false,
        );
        assert!(d_visited.done, "genuinely reached visit must satisfy lip_done_r");
        assert_eq!(d_visited.reason, "exploration_complete");
    }

    // P1-D: Latched returning_home ignores 100%-covered residual flicker, but unlatches
    // when a real uncovered 3D cluster has momentarily filtered viewpoints (never false complete).
    #[test]
    fn return_home_unlatch_filtered_cluster() {
        let w = 20;
        let h = 14;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let build = |fr_col: Option<i32>, fr_rows: std::ops::RangeInclusive<i32>| -> Vec<SurfaceNode3D> {
            let mut nodes = Vec::new();
            for r in 3..=10 {
                for c in 2..=16 {
                    let is_fr = fr_col.is_some_and(|fc| c == fc && fr_rows.contains(&r));
                    nodes.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: 0.0,
                        terrain_cost: 0,
                        flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                    });
                }
            }
            nodes
        };

        let mut cfg = LtExploreTareConfig::default();
        cfg.sensor_range_m = 1.6;
        cfg.min_goal_distance_m = 4.0;
        cfg.candidate_radius_m = 0.45;
        cfg.return_home_distance_m = 0.75;
        cfg.return_home_when_done = 1;
        cfg.min_frontier_size = 3;
        let mut policy = TarePolicy::new(cfg).unwrap();

        // Gen 1: start at Home (1.75, 3.25) with far East frontier.
        let _ = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 1.75, y: 3.25, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &build(Some(15), 5..=8),
                visited_goals: &[],
                failed_goals: &[],
                stamp_s: 1.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(1, 1),
            },
            || false,
        );

        // Gen 2: arrive at East end (7.25, 3.25) with zero frontiers -> latches returning_home.
        let d_ret = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 7.25, y: 3.25, yaw: std::f64::consts::PI },
                robot_z: 0.44,
                surfaces_3d: &build(None, 5..=8),
                visited_goals: &[],
                failed_goals: &[],
                stamp_s: 2.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(2, 1),
            },
            || false,
        );
        assert_eq!(d_ret.reason, "returning_home");

        // Gen 3: 100%-covered residual cluster flickers near (7.25, 3.25) -> stays returning_home.
        let d_flicker = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 6.25, y: 3.25, yaw: std::f64::consts::PI },
                robot_z: 0.44,
                surfaces_3d: &build(Some(14), 5..=7),
                visited_goals: &[],
                failed_goals: &[],
                stamp_s: 3.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(3, 1),
            },
            || false,
        );
        assert_eq!(d_flicker.reason, "returning_home", "100%-covered flicker must not unlatch");

        // Gen 4: robot reaches Home (at_home=true) while a genuinely uncovered cluster appears
        // at col 7 (x=3.75, uncovered by Gen 1-3) whose viewpoints are all < min_goal_distance_m.
        // Must unlatch returning_home and report blocked, NOT exploration_complete.
        let d_unlatch = policy.plan(
            &ExploreInput {
                exploration_grid: grid,
                live_observation_grid: None,
                robot_pose: LtExplorePose2D { x: 1.75, y: 3.25, yaw: 0.0 },
                robot_z: 0.44,
                surfaces_3d: &build(Some(7), 6..=8),
                visited_goals: &[],
                failed_goals: &[],
                stamp_s: 4.0,
                map_frame: "map",
                directed_target: None,
                directed_intent_revision: 0,
                map: make_live_identity(4, 1),
            },
            || false,
        );
        assert!(!d_unlatch.done, "filtered uncovered cluster must unlatch returning_home");
        assert_eq!(d_unlatch.reason, "no_reachable_viewpoint");
        assert_eq!(d_unlatch.diagnostics.phase, "blocked");
    }

    // P2-A: Return-home skips blacklisted keypose targets, stepping to the nearest non-blacklisted
    // reachable intermediate node, and reports blocked when all return progress nodes are blacklisted.
    #[test]
    fn return_home_skips_blacklisted_node() {
        let w = 20;
        let h = 10;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let build = |with_frontier: bool| -> Vec<SurfaceNode3D> {
            let mut nodes = Vec::new();
            for r in 2..=7 {
                for c in 1..=16 {
                    let is_fr = with_frontier && c == 15 && (3..=5).contains(&r);
                    nodes.push(SurfaceNode3D {
                        row: r,
                        col: c,
                        z_m: 0.0,
                        terrain_cost: 0,
                        flags: if is_fr { SURFACE_FLAG_FRONTIER } else { 0 },
                    });
                }
            }
            nodes
        };

        let mut cfg = LtExploreTareConfig::default();
        cfg.keypose_min_distance_m = 1.0;
        cfg.keypose_connect_distance_m = 2.5;
        cfg.return_home_distance_m = 0.75;
        cfg.min_goal_distance_m = 0.5;
        cfg.novelty_radius_m = 0.8;
        cfg.return_home_when_done = 1;
        let mut policy = TarePolicy::new(cfg).unwrap();

        let s_fr = build(true);
        let s_done = build(false);
        // Gen 1 (Home @ x=1.25) -> Gen 2 (Mid @ x=3.25) -> Gen 3 (East @ x=5.25, done).
        for (gen, rx, surf) in [(1u64, 1.25, &s_fr), (2, 3.25, &s_fr), (3, 5.25, &s_done)] {
            let d = policy.plan(
                &ExploreInput {
                    exploration_grid: grid,
                    live_observation_grid: None,
                    robot_pose: LtExplorePose2D { x: rx, y: 2.25, yaw: 0.0 },
                    robot_z: 0.44,
                    surfaces_3d: surf,
                    visited_goals: &[],
                    failed_goals: &[],
                    stamp_s: gen as f64,
                    map_frame: "map",
                    directed_target: None,
                    directed_intent_revision: 0,
                    map: make_live_identity(gen, 1),
                },
                || false,
            );
            if gen == 3 {
                assert!(d.has_goal);
                assert_eq!(d.reason, "returning_home");
                assert!(d.goal_x < 2.0, "expected return toward Home x~1.25, got x={}", d.goal_x);
                let g_home = LtExplorePose3D {
                    x: d.goal_x,
                    y: d.goal_y,
                    z: d.goal_z,
                    yaw: d.goal_yaw,
                };

                // Gen 4: Home target blacklisted -> skip it and target intermediate keypose x~3.25.
                let d_mid = policy.plan(
                    &ExploreInput {
                        exploration_grid: grid,
                        live_observation_grid: None,
                        robot_pose: LtExplorePose2D { x: 5.25, y: 2.25, yaw: std::f64::consts::PI },
                        robot_z: 0.44,
                        surfaces_3d: &s_done,
                        visited_goals: &[],
                        failed_goals: &[g_home],
                        stamp_s: 4.0,
                        map_frame: "map",
                        directed_target: None,
                        directed_intent_revision: 0,
                        map: make_live_identity(4, 1),
                    },
                    || false,
                );
                assert!(d_mid.has_goal, "must fall back to non-blacklisted intermediate return node");
                assert_eq!(d_mid.reason, "returning_home");
                assert!(
                    (d_mid.goal_x - 3.25).abs() < 0.6,
                    "expected intermediate return keypose near x=3.25, got x={}",
                    d_mid.goal_x
                );
                let g_mid = LtExplorePose3D {
                    x: d_mid.goal_x,
                    y: d_mid.goal_y,
                    z: d_mid.goal_z,
                    yaw: d_mid.goal_yaw,
                };

                // Gen 5: all return progress nodes blacklisted -> report blocked, never loop.
                let d_blk = policy.plan(
                    &ExploreInput {
                        exploration_grid: grid,
                        live_observation_grid: None,
                        robot_pose: LtExplorePose2D { x: 5.25, y: 2.25, yaw: std::f64::consts::PI },
                        robot_z: 0.44,
                        surfaces_3d: &s_done,
                        visited_goals: &[],
                        failed_goals: &[g_home, g_mid],
                        stamp_s: 5.0,
                        map_frame: "map",
                        directed_target: None,
                        directed_intent_revision: 0,
                        map: make_live_identity(5, 1),
                    },
                    || false,
                );
                assert!(!d_blk.has_goal && !d_blk.done, "must report blocked when all return nodes failed");
                assert_eq!(d_blk.diagnostics.phase, "blocked");
                assert_eq!(d_blk.reason, "return_route_blocked");
            }
        }
    }

    // Stacked floors share XY without cross-floor edges; 16x28 cm stairs connect cleanly;
    // missing or vertically separated side cells block diagonal corner cutting in both APIs.
    #[test]
    fn surface_3d_shared_rules_parity() {
        let w = 6;
        let h = 4;
        let cells = make_cells(w, h, CELL_FREE);
        let grid = GridView {
            width: w,
            height: h,
            resolution: 0.28,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };

        // 1. Stacked floors at z=0.0 and z=2.5 (no stairs): unreachable in both Dijkstra and A*.
        let mut stacked = Vec::new();
        for r in 0..2 {
            for c in 0..4 {
                stacked.push(SurfaceNode3D { row: r, col: c, z_m: 0.0, terrain_cost: 0, flags: 0 });
                stacked.push(SurfaceNode3D { row: r, col: c, z_m: 2.5, terrain_cost: 0, flags: 0 });
            }
        }
        let s_cols = build_surface_columns(&stacked, w, h);
        let start = cell_to_world(&grid, 0, 0);
        let goal = cell_to_world(&grid, 0, 3);
        let s_res = analyze_surfaces_3d(
            &stacked,
            &s_cols,
            &grid,
            LtExplorePose3D { x: start.0, y: start.1, z: 0.44, yaw: 0.0 },
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
            1,
        );
        assert!(s_res.valid);
        assert_eq!(s_res.reachable_nodes, 8);
        assert!(
            stacked
                .iter()
                .enumerate()
                .filter(|(_, n)| n.z_m > 1.0)
                .all(|(i, _)| s_res.travel_m[i].is_infinite())
        );
        let same_floor = plan_surface_path_3d(
            &stacked,
            &s_cols,
            &grid,
            [start.0, start.1, 0.44],
            [goal.0, goal.1, 0.44],
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
            5.0,
        )
        .unwrap();
        assert!(same_floor.iter().all(|p| (p[2] - 0.44).abs() < 1e-6));
        assert!(surface_path_clear_3d(
            &stacked,
            &s_cols,
            &grid,
            [start.0, start.1, 0.44],
            &same_floor[1..],
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
        ));
        assert_eq!(
            plan_surface_path_3d(
                &stacked,
                &s_cols,
                &grid,
                [start.0, start.1, 0.44],
                [goal.0, goal.1, 2.94],
                68,
                DEFAULT_SURFACE_MAX_STEP_M,
                5.0,
            )
            .unwrap_err(),
            "segment_no_path"
        );
        assert!(!surface_path_clear_3d(
            &stacked,
            &s_cols,
            &grid,
            [start.0, start.1, 0.44],
            &[[goal.0, goal.1, 2.94]],
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
        ));

        // 2. 16 cm riser x 28 cm tread staircase: climbs cleanly and preserves z_lift = 0.44 m.
        let mut stair = Vec::new();
        for c in 0..6 {
            stair.push(SurfaceNode3D {
                row: 1,
                col: c,
                z_m: c as f32 * 0.16,
                terrain_cost: 10,
                flags: SURFACE_FLAG_STAIR,
            });
        }
        let st_cols = build_surface_columns(&stair, w, h);
        let st0 = cell_to_world(&grid, 1, 0);
        let st5 = cell_to_world(&grid, 1, 5);
        let st_res = analyze_surfaces_3d(
            &stair,
            &st_cols,
            &grid,
            LtExplorePose3D { x: st0.0, y: st0.1, z: 0.44, yaw: 0.0 },
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
            1,
        );
        assert_eq!(st_res.reachable_nodes, 6);
        let st_path = plan_surface_path_3d(
            &stair,
            &st_cols,
            &grid,
            [st0.0, st0.1, 0.44],
            [st5.0, st5.1, f64::from(5.0_f32 * 0.16) + 0.44],
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
            5.0,
        )
        .unwrap();
        assert!((st_path.last().unwrap()[2] - (f64::from(5.0_f32 * 0.16) + 0.44)).abs() < 1e-5);
        assert!(surface_path_clear_3d(
            &stair,
            &st_cols,
            &grid,
            [st0.0, st0.1, 0.44],
            &st_path[1..],
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
        ));

        // 3. Diagonal corner blocking: missing/elevated side cell blocks (0,0)->(1,1) in all 3 APIs.
        let diag = vec![
            SurfaceNode3D { row: 0, col: 0, z_m: 0.0, terrain_cost: 0, flags: 0 },
            SurfaceNode3D { row: 1, col: 1, z_m: 0.0, terrain_cost: 0, flags: 0 },
            SurfaceNode3D { row: 0, col: 1, z_m: 0.0, terrain_cost: 0, flags: 0 },
            SurfaceNode3D { row: 1, col: 0, z_m: 0.6, terrain_cost: 0, flags: 0 },
        ];
        let d_cols = build_surface_columns(&diag, w, h);
        let d0 = cell_to_world(&grid, 0, 0);
        let d1 = cell_to_world(&grid, 1, 1);
        assert!(!has_diagonal_support(
            &diag,
            &d_cols,
            &grid,
            0,
            0,
            0.0,
            1,
            1,
            0.0,
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
        ));
        let d_res = analyze_surfaces_3d(
            &diag,
            &d_cols,
            &grid,
            LtExplorePose3D { x: d0.0, y: d0.1, z: 0.44, yaw: 0.0 },
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
            1,
        );
        assert_eq!(d_res.parent[1], 2);
        assert!((d_res.travel_m[1] - 2.0 * grid.resolution).abs() < 1e-6);
        // A* routes orthogonally through (0,1), never straight across the blocked diagonal.
        let d_path = plan_surface_path_3d(
            &diag,
            &d_cols,
            &grid,
            [d0.0, d0.1, 0.44],
            [d1.0, d1.1, 0.44],
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
            5.0,
        )
        .unwrap();
        let corner = cell_to_world(&grid, 0, 1);
        assert!(d_path.iter().any(|p| (p[0] - corner.0).hypot(p[1] - corner.1) < 1e-6));
        assert!(!surface_path_clear_3d(
            &diag,
            &d_cols,
            &grid,
            [d0.0, d0.1, 0.44],
            &[[d1.0, d1.1, 0.44]],
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
        ));
        // Over-limit direct distance check preserved.
        assert_eq!(
            plan_surface_path_3d(
                &diag,
                &d_cols,
                &grid,
                [d0.0, d0.1, 0.44],
                [d1.0, d1.1, 0.44],
                68,
                DEFAULT_SURFACE_MAX_STEP_M,
                0.1,
            )
            .unwrap_err(),
            "segment_exceeds_max_distance"
        );
    }

    // Reject NaN robot poses, NaN path Z, and NaN/negative max_step_m across 3D surface APIs.
    #[test]
    fn surface3d_rejects_nonfinite() {
        let cells = make_cells(4, 4, CELL_FREE);
        let grid = GridView {
            width: 4,
            height: 4,
            resolution: 0.5,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let nodes = vec![
            SurfaceNode3D { row: 0, col: 0, z_m: 0.0, terrain_cost: 0, flags: SURFACE_FLAG_FRONTIER },
            SurfaceNode3D { row: 0, col: 1, z_m: 0.0, terrain_cost: 0, flags: SURFACE_FLAG_FRONTIER },
            SurfaceNode3D { row: 0, col: 1, z_m: 3.0, terrain_cost: 0, flags: SURFACE_FLAG_FRONTIER },
        ];
        let cols = build_surface_columns(&nodes, 4, 4);
        let p0 = cell_to_world(&grid, 0, 0);
        let p1 = cell_to_world(&grid, 0, 1);

        let nan_pose = analyze_surfaces_3d(
            &nodes,
            &cols,
            &grid,
            LtExplorePose3D { x: f64::NAN, y: p0.1, z: 0.4, yaw: 0.0 },
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
            1,
        );
        assert!(!nan_pose.valid);

        let nan_z_pose = analyze_surfaces_3d(
            &nodes,
            &cols,
            &grid,
            LtExplorePose3D { x: p0.0, y: p0.1, z: f64::NAN, yaw: 0.0 },
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
            1,
        );
        assert!(!nan_z_pose.valid);

        let nan_step = analyze_surfaces_3d(
            &nodes,
            &cols,
            &grid,
            LtExplorePose3D { x: p0.0, y: p0.1, z: 0.4, yaw: 0.0 },
            68,
            f64::NAN,
            1,
        );
        assert!(!nan_step.valid);

        assert!(!surface_path_clear_3d(
            &nodes,
            &cols,
            &grid,
            [p0.0, p0.1, 0.4],
            &[[p1.0, p1.1, f64::NAN]],
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
        ));
        assert!(!surface_path_clear_3d(
            &nodes,
            &cols,
            &grid,
            [p0.0, p0.1, f64::NAN],
            &[[p1.0, p1.1, 0.4]],
            68,
            DEFAULT_SURFACE_MAX_STEP_M,
        ));
        assert!(plan_surface_path_3d(
            &nodes,
            &cols,
            &grid,
            [p0.0, p0.1, 0.4],
            [p1.0, p1.1, 0.4],
            68,
            f64::NAN,
            5.0,
        )
        .is_err());
    }
}
