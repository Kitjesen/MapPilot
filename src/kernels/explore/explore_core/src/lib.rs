//! LingTu zero-dependency Rust autonomous exploration kernel (`lingtu_explore_core_rs`).

#![forbid(unsafe_code)]

pub mod frontier;
pub mod keypose_graph;
pub mod tare_policy;

pub use frontier::{
    analyze_frontiers, cell_to_world, has_free_line_of_sight, world_to_cell, FrontierAnalysis,
    FrontierCache, FrontierCluster, GridView, LtExploreCell, LtExplorePose2D, CELL_FREE,
    CELL_OCCUPIED, CELL_UNKNOWN,
};
pub use keypose_graph::{KeyposeGraph, LtExploreKeyposeConfig, LtExploreKeyposeStats};
pub use tare_policy::{
    DirectedTarget, ExploreDecision, ExploreDiagnostics, ExploreInput, ExploreMapIdentity,
    LtExploreCandidate, LtExploreTareConfig, TarePolicy,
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
            visited_goals: &[],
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

        // Fails on coverage resource limit -> must NOT mutate committed state!
        let fail_in = ExploreInput {
            exploration_grid: grid,
            live_observation_grid: None,
            robot_pose: LtExplorePose2D {
                x: 5.5,
                y: 3.5,
                yaw: 0.0,
            },
            visited_goals: &[],
            stamp_s: 2.0,
            map_frame: "map",
            directed_target: None,
            directed_intent_revision: 0,
            map: make_live_identity(2, 1),
        };
        let failed = subject.plan(&fail_in, || false);
        assert_eq!(failed.reason, "resource_limit_coverage_cells");
        assert!(failed.has_goal);
        assert!(!failed.route.is_empty());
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
            visited_goals: &[],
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
                visited_goals: &[],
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
                visited_goals: &[],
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
                visited_goals: &[],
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
}
