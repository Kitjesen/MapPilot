use super::*;
use lingtu_nav_geom::body::{LtNavBodyPart, LtNavVec3, LT_NAV_SHAPE_BOX};
use lingtu_nav_geom::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanBody, ScanGrid};
use std::time::Instant;

#[test]
fn finite_difference_gradient_parity_all_terms() {
    let cols = 12usize;
    let order = 3usize;
    let mut q = vec![0.0_f64; 3 * cols];
    for i in 0..cols {
        let s = (i as f64) * 0.25;
        q[3 * i] = s;
        q[3 * i + 1] = 0.35 * (s * 1.3).sin();
        q[3 * i + 2] = 0.4 + 0.05 * (s * 0.9).cos();
    }
    let mut ref_pts = vec![0.0_f64; 3 * cols];
    for i in 0..cols {
        let s = (i as f64) * 0.25;
        ref_pts[3 * i] = s + 0.03;
        ref_pts[3 * i + 1] = 0.30 * (s * 1.2).sin();
        ref_pts[3 * i + 2] = 0.4;
    }

    let mut pair_offsets = vec![0i32; cols + 1];
    let mut base_dirs = Vec::new();
    for i in 0..cols {
        pair_offsets[i] = (base_dirs.len() / 6) as i32;
        if (3..9).contains(&i) {
            base_dirs.extend_from_slice(&[
                q[3 * i],
                q[3 * i + 1] - 0.15,
                q[3 * i + 2],
                0.0,
                1.0,
                0.0,
            ]);
        }
    }
    pair_offsets[cols] = (base_dirs.len() / 6) as i32;

    let eps = 1e-6;
    let mut g_smooth = vec![0.0; 3 * cols];
    let _ = calc_smoothness_cost(&q, cols, true, &mut g_smooth);
    for k in 0..(3 * cols) {
        let mut qp = q.clone();
        let mut qm = q.clone();
        qp[k] += eps;
        qm[k] -= eps;
        let mut dummy = vec![0.0; 3 * cols];
        let cp = calc_smoothness_cost(&qp, cols, true, &mut dummy);
        let cm = calc_smoothness_cost(&qm, cols, true, &mut dummy);
        let fd = (cp - cm) / (2.0 * eps);
        assert!((g_smooth[k] - fd).abs() < 1e-4);
    }

    let mut g_feas = vec![0.0; 3 * cols];
    let _ = calc_feasibility_cost(&q, cols, 0.15, 1.0, 1.2, &mut g_feas);
    for k in 0..(3 * cols) {
        let mut qp = q.clone();
        let mut qm = q.clone();
        qp[k] += eps;
        qm[k] -= eps;
        let mut dummy = vec![0.0; 3 * cols];
        let cp = calc_feasibility_cost(&qp, cols, 0.15, 1.0, 1.2, &mut dummy);
        let cm = calc_feasibility_cost(&qm, cols, 0.15, 1.0, 1.2, &mut dummy);
        let fd = (cp - cm) / (2.0 * eps);
        assert!((g_feas[k] - fd).abs() < 1e-3);
    }

    let mut g_dist = vec![0.0; 3 * cols];
    let _ = calc_distance_cost_rebound(
        &q,
        cols,
        order,
        0.5,
        5.0,
        5.0,
        &pair_offsets,
        &base_dirs,
        None,
        None,
        None,
        &ClearanceSource::None,
        &mut g_dist,
    );
    for k in (3 * order)..(3 * (cols - order)) {
        let mut qp = q.clone();
        let mut qm = q.clone();
        qp[k] += eps;
        qm[k] -= eps;
        let mut dummy = vec![0.0; 3 * cols];
        let cp = calc_distance_cost_rebound(
            &qp,
            cols,
            order,
            0.5,
            5.0,
            5.0,
            &pair_offsets,
            &base_dirs,
            None,
            None,
            None,
            &ClearanceSource::None,
            &mut dummy,
        );
        let cm = calc_distance_cost_rebound(
            &qm,
            cols,
            order,
            0.5,
            5.0,
            5.0,
            &pair_offsets,
            &base_dirs,
            None,
            None,
            None,
            &ClearanceSource::None,
            &mut dummy,
        );
        let fd = (cp - cm) / (2.0 * eps);
        assert!((g_dist[k] - fd).abs() < 1e-4);
    }

    let mut g_fit = vec![0.0; 3 * cols];
    let _ = calc_fitness_cost(&q, cols, order, &ref_pts, &mut g_fit);
    for k in 0..(3 * cols) {
        let mut qp = q.clone();
        let mut qm = q.clone();
        qp[k] += eps;
        qm[k] -= eps;
        let mut dummy = vec![0.0; 3 * cols];
        let cp = calc_fitness_cost(&qp, cols, order, &ref_pts, &mut dummy);
        let cm = calc_fitness_cost(&qm, cols, order, &ref_pts, &mut dummy);
        let fd = (cp - cm) / (2.0 * eps);
        assert!((g_fit[k] - fd).abs() < 1e-4);
    }

    let objs = [LtScanOptMovingObj {
        start_x: 1.0,
        start_y: 0.1,
        vel_x: 0.2,
        vel_y: -0.1,
        radius: 0.35,
        min_z: 0.0,
        max_z: 1.5,
    }];
    let mut g_mov = vec![0.0; 3 * cols];
    let _ = calc_moving_obj_cost(&q, cols, order, 0.15, 0.0, 0.5, &objs, &mut g_mov);
    for k in (3 * order)..(3 * (cols - order)) {
        let mut qp = q.clone();
        let mut qm = q.clone();
        qp[k] += eps;
        qm[k] -= eps;
        let mut dummy = vec![0.0; 3 * cols];
        let cp = calc_moving_obj_cost(&qp, cols, order, 0.15, 0.0, 0.5, &objs, &mut dummy);
        let cm = calc_moving_obj_cost(&qm, cols, order, 0.15, 0.0, 0.5, &objs, &mut dummy);
        let fd = (cp - cm) / (2.0 * eps);
        assert!((g_mov[k] - fd).abs() < 1e-4);
    }
}

#[test]
fn bench_outer_lbfgs_rebound_refine_constrained_with_body_grid() {
    // Realistic 160x160x40 (8m x 8m x 2m @ 0.05m) body-mode ScanGrid + pillar obstacle.
    let (sx, sy, sz) = (160i32, 160i32, 40i32);
    let res = 0.05_f64;
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let set_bit = |buf: &mut [u8], x: i32, y: i32, z: i32| {
        let idx = ((z as usize) * (sy as usize) + (y as usize)) * (sx as usize) + (x as usize);
        buf[idx >> 3] |= 1u8 << (idx & 7);
    };
    for z in 4..24 {
        for y in 76..84 {
            for x in 78..82 {
                set_bit(&mut meas, x, y, z);
            }
        }
        for y in 70..90 {
            for x in 72..88 {
                set_bit(&mut inf, x, y, z);
            }
        }
    }

    let cfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: res,
        cylinder_offset: 0.18,
        cylinder_radius: 0.30,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 0.8,
        max_departure_yaw_rate_rad_s: 1.0,
        heading_sweep_padding: 0.0,
        robot_yaw: 0.0,
        robot_pos: [-2.0, 0.0, 0.5],
        prediction_age_s: 0.0,
        prediction_horizon_s: 1.0,
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution: res,
        aabb_min: [-4.0, -4.0, 0.0],
        aabb_max: [4.0, 4.0, 2.0],
        grid_from_planning_translation: [0.0, 0.0, 0.0],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: std::ptr::null(),
        inflated_bytes: 0,
        measured_bits: std::ptr::null(),
        measured_bytes: 0,
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    let parts = [LtNavBodyPart {
        center: LtNavVec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        half_size: LtNavVec3 {
            x: 0.30,
            y: 0.18,
            z: 0.12,
        },
        radius_m: 0.0,
        half_length_m: 0.0,
        shape: LT_NAV_SHAPE_BOX,
        support_contact: 0,
    }];
    let scan_body = ScanBody::new(parts.to_vec(), 0.02, 0.05).expect("valid body");
    let grid = ScanGrid::from_parts(
        &cfg,
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Some(scan_body),
        None,
    );
    let bitmaps = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let view = grid.view(bitmaps);

    let cols = 20usize;
    let order = 3usize;
    let mut init_pts = vec![0.0_f64; 3 * cols];
    for i in 0..cols {
        let s = (i as f64) / ((cols - 1) as f64);
        init_pts[3 * i] = -2.0 + 4.0 * s;
        init_pts[3 * i + 1] = 0.0;
        init_pts[3 * i + 2] = 0.5;
    }
    let empty_offsets = vec![0i32; cols + 1];
    let mut ws = OptWorkspace::new();

    // Benchmark full outer solve_rebound (includes inline DynAStar + L-BFGS + collision check)
    let mut rebound_pts = init_pts.clone();
    let rebound_out = solve_rebound(
        &mut rebound_pts,
        cols,
        order,
        0.2,
        0.4,
        1.5,
        2.5,
        1.0,
        5.0,
        0.1,
        0.8,
        &empty_offsets,
        &[],
        &view,
        AStarBackend::Workspace,
        &mut ws,
    );
    assert_eq!(rebound_out.success, 1, "rebound_out={rebound_out:?}");

    let runs = 50usize;
    let t0 = Instant::now();
    for _ in 0..runs {
        let mut pts = init_pts.clone();
        let o = solve_rebound(
            &mut pts,
            cols,
            order,
            0.2,
            0.4,
            1.5,
            2.5,
            1.0,
            5.0,
            0.1,
            0.8,
            &empty_offsets,
            &[],
            &view,
            AStarBackend::Workspace,
            &mut ws,
        );
        assert_eq!(o.success, 1);
    }
    let rebound_us = t0.elapsed().as_secs_f64() * 1e6 / (runs as f64);

    // Benchmark full outer solve_refine on the collision-free detour
    let t1 = Instant::now();
    for _ in 0..runs {
        let mut pts = rebound_pts.clone();
        let o = solve_refine(
            &mut pts,
            cols,
            order,
            0.2,
            1.5,
            2.5,
            1.0,
            0.1,
            1.0,
            0.8,
            &rebound_pts,
            Some(&view),
            false,
            &mut ws,
        );
        assert_eq!(o.success, 1, "refine_out={o:?}");
    }
    let refine_us = t1.elapsed().as_secs_f64() * 1e6 / (runs as f64);

    // Benchmark full outer solve_constrained (Augmented Lagrangian + physical limits)
    let t2 = Instant::now();
    for _ in 0..runs {
        let mut pts = rebound_pts.clone();
        let o = solve_constrained(
            &mut pts,
            cols,
            order,
            0.35,
            1.5,
            2.5,
            1.0,
            0.1,
            1.0,
            0.8,
            &rebound_pts,
            true,
            0.0,
            1.2,
            0.8,
            Some(&view),
            &mut ws,
        );
        assert_eq!(o.success, 1, "constrained_out={o:?}");
    }
    let constrained_us = t2.elapsed().as_secs_f64() * 1e6 / (runs as f64);

    println!(
        "[bspline_opt full L-BFGS bench] 20-ctrl-pt body-mode: \
         solve_rebound={rebound_us:.1}us, solve_refine={refine_us:.1}us, \
         solve_constrained={constrained_us:.1}us"
    );
}

fn make_init_test_grid(pillars: &[(i32, i32, i32, i32)]) -> (ScanGrid, Vec<u8>, Vec<u8>) {
    let (sx, sy, sz) = (120i32, 80i32, 20i32);
    let res = 0.10_f64;
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let set_bit = |buf: &mut [u8], x: i32, y: i32, z: i32| {
        let idx = ((z as usize) * (sy as usize) + (y as usize)) * (sx as usize) + (x as usize);
        buf[idx >> 3] |= 1u8 << (idx & 7);
    };
    for &(x0, x1, y0, y1) in pillars {
        for z in 2..=8 {
            for y in y0..=y1 {
                for x in x0..=x1 {
                    set_bit(&mut inf, x, y, z);
                    set_bit(&mut meas, x, y, z);
                }
            }
        }
    }
    let cfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 0,
        configured_resolution: res,
        cylinder_offset: 0.0,
        cylinder_radius: 0.05,
        clearance_below: 0.1,
        clearance_above: 0.1,
        heading_align_threshold_rad: 0.8,
        max_departure_yaw_rate_rad_s: 1.0,
        heading_sweep_padding: 0.0,
        robot_yaw: 0.0,
        robot_pos: [-1.0, 0.0, 0.5],
        prediction_age_s: 0.0,
        prediction_horizon_s: 1.0,
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution: res,
        aabb_min: [-2.0, -4.0, 0.0],
        aabb_max: [10.0, 4.0, 2.0],
        grid_from_planning_translation: [0.0, 0.0, 0.0],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: std::ptr::null(),
        inflated_bytes: 0,
        measured_bits: std::ptr::null(),
        measured_bytes: 0,
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), Vec::new(), None, None);
    (grid, inf, meas)
}

#[test]
fn init_control_points_free_single_multi_and_append() {
    let make_line = |cols: usize, step: f64| -> Vec<f64> {
        let mut pts = vec![0.0_f64; 3 * cols];
        for i in 0..cols {
            pts[3 * i] = -1.0 + step * (i as f64);
            pts[3 * i + 1] = 0.0;
            pts[3 * i + 2] = 0.5;
        }
        pts
    };

    // 1. Free chord: zero paths, zero guides.
    {
        let (grid, inf, meas) = make_init_test_grid(&[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let cols = 20usize;
        let pts = make_line(cols, 0.35);
        let mut astar = DynAStar::new();
        astar.init_pool([100, 100, 10]);
        let mut ws = OptWorkspace::new();
        init_control_points(
            &pts,
            &pts,
            cols,
            3,
            true,
            &[],
            &[],
            &view,
            AStarBackend::Direct(&mut astar),
            &mut ws,
        );
        assert_eq!(ws.init_path_offsets(), &[0]);
        assert!(ws.init_path_points().is_empty());
        assert!(ws.init_base_dirs().is_empty());
        assert_eq!(ws.init_pair_offsets(), &vec![0i32; cols + 1]);
        assert_eq!(ws.init_flag_temp(), &vec![0u8; cols]);
    }

    // 2. Single obstacle chord: Direct vs Callback parity + guide validity + flag_first_init=false append.
    {
        let (grid, inf, meas) = make_init_test_grid(&[(30, 36, 37, 42)]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let cols = 20usize;
        let pts = make_line(cols, 0.35);

        let mut astar_direct = DynAStar::new();
        astar_direct.init_pool([100, 100, 10]);
        let mut ws_direct = OptWorkspace::new();
        init_control_points(
            &pts,
            &pts,
            cols,
            3,
            true,
            &[],
            &[],
            &view,
            AStarBackend::Direct(&mut astar_direct),
            &mut ws_direct,
        );

        let mut astar_cb_engine = DynAStar::new();
        astar_cb_engine.init_pool([100, 100, 10]);
        let mut cb = |step: f64, s: [f64; 3], e: [f64; 3], out: &mut Vec<[f64; 3]>| -> i32 {
            let rc = astar_cb_engine.search_with_grid(step, s, e, view, None);
            if rc == LT_SCAN_ASTAR_SUCCESS {
                out.extend_from_slice(astar_cb_engine.path());
            }
            rc
        };
        let mut ws_cb = OptWorkspace::new();
        init_control_points(
            &pts,
            &pts,
            cols,
            3,
            true,
            &[],
            &[],
            &view,
            AStarBackend::Callback(&mut cb),
            &mut ws_cb,
        );

        assert_eq!(ws_direct.init_pair_offsets(), ws_cb.init_pair_offsets());
        assert_eq!(ws_direct.init_base_dirs(), ws_cb.init_base_dirs());
        assert_eq!(ws_direct.init_flag_temp(), ws_cb.init_flag_temp());
        assert_eq!(ws_direct.init_path_offsets(), ws_cb.init_path_offsets());
        assert_eq!(ws_direct.init_path_points(), ws_cb.init_path_points());

        assert_eq!(ws_direct.init_path_offsets().len(), 2);
        assert!(ws_direct.init_path_points().len() >= 2);
        for &pt in ws_direct.init_path_points() {
            assert_eq!(view.cylinder_occupancy(pt, 0.0), 0);
        }
        let first_offsets = ws_direct.init_pair_offsets().to_vec();
        let first_dirs = ws_direct.init_base_dirs().to_vec();
        assert!(!first_dirs.is_empty());
        for col in 0..cols {
            let p0 = first_offsets[col] as usize;
            let p1 = first_offsets[col + 1] as usize;
            for p in p0..p1 {
                let bp = [first_dirs[6 * p], first_dirs[6 * p + 1], first_dirs[6 * p + 2]];
                let dir = [
                    first_dirs[6 * p + 3],
                    first_dirs[6 * p + 4],
                    first_dirs[6 * p + 5],
                ];
                assert!((norm3(dir) - 1.0).abs() < 1e-12);
                if ws_direct.init_flag_temp()[col] != 0 {
                    assert_eq!(view.cylinder_occupancy(bp, 0.0), 0);
                }
            }
        }

        // 3. flag_first_init = false preserves existing guides and appends new guides.
        init_control_points(
            &pts,
            &pts,
            cols,
            3,
            false,
            &first_offsets,
            &first_dirs,
            &view,
            AStarBackend::Direct(&mut astar_direct),
            &mut ws_direct,
        );
        let appended_offsets = ws_direct.init_pair_offsets();
        let appended_dirs = ws_direct.init_base_dirs();
        assert_eq!(appended_dirs.len(), first_dirs.len() * 2);
        for col in 0..cols {
            let old_s = first_offsets[col] as usize;
            let old_e = first_offsets[col + 1] as usize;
            let new_s = appended_offsets[col] as usize;
            let new_e = appended_offsets[col + 1] as usize;
            let old_n = old_e - old_s;
            assert_eq!(new_e - new_s, 2 * old_n);
            if old_n > 0 {
                assert_eq!(
                    &appended_dirs[6 * new_s..6 * (new_s + old_n)],
                    &first_dirs[6 * old_s..6 * old_e]
                );
                assert_eq!(
                    &appended_dirs[6 * (new_s + old_n)..6 * new_e],
                    &first_dirs[6 * old_s..6 * old_e]
                );
            }
        }
    }

    // 4. Multi-obstacle chord: two separate pillars yield two A* paths and guides at both.
    {
        let (grid, inf, meas) =
            make_init_test_grid(&[(25, 29, 38, 41), (42, 46, 38, 41)]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let cols = 24usize;
        let pts = make_line(cols, 0.30);
        let mut astar = DynAStar::new();
        astar.init_pool([100, 100, 10]);
        let mut ws = OptWorkspace::new();
        init_control_points(
            &pts,
            &pts,
            cols,
            3,
            true,
            &[],
            &[],
            &view,
            AStarBackend::Direct(&mut astar),
            &mut ws,
        );
        assert_eq!(ws.init_path_offsets().len(), 3);
        let po = ws.init_pair_offsets();
        assert!((4..=7).any(|c| po[c + 1] > po[c]));
        assert!((10..=13).any(|c| po[c + 1] > po[c]));
    }
}

#[test]
fn init_short_segment_and_rebound_direct_astar_parity() {
    // 1. Short 1-interval obstacle strictly between two free adjacent control points.
    {
        let (grid, inf, meas) = make_init_test_grid(&[(29, 29, 38, 41)]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let cols = 20usize;
        let mut pts = vec![0.0_f64; 3 * cols];
        for i in 0..cols {
            pts[3 * i] = -1.0 + 0.35 * (i as f64);
            pts[3 * i + 2] = 0.5;
        }
        assert_eq!(view.cylinder_occupancy(pt3(&pts, 5), 0.0), 0);
        assert_eq!(view.cylinder_occupancy(pt3(&pts, 6), 0.0), 0);

        let mut astar = DynAStar::new();
        astar.init_pool([100, 100, 10]);
        let mut ws = OptWorkspace::new();
        init_control_points(
            &pts,
            &pts,
            cols,
            3,
            true,
            &[],
            &[],
            &view,
            AStarBackend::Direct(&mut astar),
            &mut ws,
        );
        assert_eq!(ws.init_path_offsets().len(), 2);
        assert_eq!(ws.init_flag_temp()[5], 1);
        let po = ws.init_pair_offsets();
        assert_eq!(po[6] - po[5], 1);
        assert_eq!(po[7] - po[6], 1);
    }

    // 2. solve_rebound with Direct DynAStar matches Callback bit-for-bit.
    {
        let (grid, inf, meas) = make_init_test_grid(&[(30, 36, 37, 42)]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let cols = 20usize;
        let mut init_pts = vec![0.0_f64; 3 * cols];
        for i in 0..cols {
            init_pts[3 * i] = -1.0 + 0.35 * (i as f64);
            init_pts[3 * i + 2] = 0.5;
        }
        let empty_offsets = vec![0i32; cols + 1];

        let mut astar_direct = DynAStar::new();
        astar_direct.init_pool([100, 100, 10]);
        let mut ws_direct = OptWorkspace::new();
        let mut pts_direct = init_pts.clone();
        let out_direct = solve_rebound(
            &mut pts_direct,
            cols,
            3,
            0.25,
            0.35,
            1.5,
            2.5,
            1.0,
            5.0,
            0.1,
            0.8,
            &empty_offsets,
            &[],
            &view,
            AStarBackend::Direct(&mut astar_direct),
            &mut ws_direct,
        );

        let mut astar_cb_engine = DynAStar::new();
        astar_cb_engine.init_pool([100, 100, 10]);
        let mut cb = |step: f64, s: [f64; 3], e: [f64; 3], out: &mut Vec<[f64; 3]>| -> i32 {
            let rc = astar_cb_engine.search_with_grid(step, s, e, view, None);
            if rc == LT_SCAN_ASTAR_SUCCESS {
                out.extend_from_slice(astar_cb_engine.path());
            }
            rc
        };
        let mut ws_cb = OptWorkspace::new();
        let mut pts_cb = init_pts;
        let out_cb = solve_rebound(
            &mut pts_cb,
            cols,
            3,
            0.25,
            0.35,
            1.5,
            2.5,
            1.0,
            5.0,
            0.1,
            0.8,
            &empty_offsets,
            &[],
            &view,
            AStarBackend::Callback(&mut cb),
            &mut ws_cb,
        );

        assert_eq!(out_direct.success, 1, "direct={out_direct:?}");
        assert_eq!(out_cb.success, 1, "cb={out_cb:?}");
        assert_eq!(out_direct.iterations, out_cb.iterations);
        assert!((out_direct.final_cost - out_cb.final_cost).abs() < 1e-12);
        for (a, b) in pts_direct.iter().zip(pts_cb.iter()) {
            assert!((a - b).abs() < 1e-12);
        }
    }
}
