use std::time::Instant;

use crate::body::{
    self, LtNavAabb, LtNavBodyPart, LtNavPose, LtNavPreparedPart, LtNavVec3,
};
use crate::bspline::LtScanBsplineView;
use crate::bspline_opt::{
    LtScanOptReboundInput, LtScanOptSolveConstrainedInput, LtScanOptSolveOutput,
    LtScanOptSolveReboundInput, LtScanOptSolveRefineInput,
};
use crate::control::{
    LtNavCmdSafetyConfig, LtNavCmdSafetyDecision, LtNavFollowerOutput, LtNavFollowerParams,
    LtNavFollowerState, LtNavSmootherConfig, LtNavSmootherOutput, LtNavTwist,
};
use crate::lbfgs;
use crate::motion_layer::{
    LtDynamicCluster, LtMotionCellQuery, LtMotionLayerConfig, LtMotionLayerStats,
    LtPredictedVolume, LtSensorOrigin,
};
use crate::plan_manage::{
    LtScanBoundedSeedInput, LtScanBoundedSeedOutput, LtScanControllerOutput,
    LtScanControllerParams, LtScanControllerState, LtScanDecelerateInput, LtScanDecelerateOutput,
    LtScanReboundPolySeedInput, LtScanRefSeedInput, LtScanRetimeInput, LtScanRetimeOutput,
};
use crate::scan_grid::{LtScanBodyConfig, LtScanClearanceSample, LtScanGridConfig};
use crate::*;

#[test]
fn c_abi_probes_and_null_safety() {
    assert_eq!(lt_nav_core_abi_version(), LT_NAV_CORE_ABI_VERSION);
    assert_eq!(lt_nav_core_abi_version(), 7);
    assert!(lt_nav_recovery_config_size() > 0);
    assert!(lt_nav_recovery_step_size() > 0);
    assert!(lt_nav_blockage_gate_input_size() > 0);
    assert!(lt_nav_blockage_gate_output_size() > 0);
    assert!(lt_nav_fsm_config_size() > 0);
    assert!(lt_nav_fsm_blocked_region_size() > 0);
    assert!(lt_nav_final_eval_input_size() > 0);
    assert!(lt_scan_grid_config_size() > 0);
    assert!(lt_scan_bspline_view_size() > 0);
    assert!(lt_motion_layer_config_size() > 0);
    assert!(lt_motion_layer_stats_size() > 0);
    assert!(lt_motion_cell_query_size() > 0);
    assert!(lt_dynamic_cluster_size() > 0);
    assert!(lt_predicted_volume_size() > 0);
    assert!(lt_scan_opt_rebound_input_size() > 0);
    assert!(lt_scan_opt_refine_input_size() > 0);
    assert!(lt_scan_opt_constrained_input_size() > 0);
    unsafe {
        assert!(lt_scan_grid_create(std::ptr::null()).is_null());
        lt_scan_grid_destroy(std::ptr::null_mut());
        lt_scan_astar_destroy(std::ptr::null_mut());
        lt_motion_layer_destroy(std::ptr::null_mut());
        assert!(lt_motion_layer_clone(std::ptr::null()).is_null());
        assert_eq!(lt_motion_layer_size(std::ptr::null()), 0);
        assert_eq!(
            lt_scan_opt_calc_smoothness_cost(
                std::ptr::null(),
                0,
                1,
                std::ptr::null_mut(),
                std::ptr::null_mut()
            ),
            -1
        );
        assert_eq!(
            lt_scan_grid_cylinder_occupancy(std::ptr::null(), std::ptr::null(), 0.0),
            -1
        );
        assert_eq!(
            lt_scan_bspline_eval_3d(std::ptr::null(), 0.0, std::ptr::null_mut()),
            -1
        );
    }
}

#[test]
fn c_abi_scan_grid_astar_bspline_end_to_end_and_bench() {
    let (sx, sy, sz) = (160i32, 160i32, 40i32);
    let res = 0.05;
    let cell_count = (sx * sy * sz) as usize;
    let bytes = (cell_count + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];

    let set_bit = |buf: &mut [u8], x: i32, y: i32, z: i32| {
        let idx = ((z as usize) * (sy as usize) + (y as usize)) * (sx as usize) + (x as usize);
        buf[idx >> 3] |= 1u8 << (idx & 7);
    };

    for z in 4..24 {
        for y in 72..88 {
            for x in 80..86 {
                set_bit(&mut meas, x, y, z);
            }
        }
        for y in 66..94 {
            for x in 74..92 {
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
        cylinder_radius: 0.40,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 0.8,
        max_departure_yaw_rate_rad_s: 1.0,
        heading_sweep_padding: 0.0,
        robot_yaw: 0.0,
        robot_pos: [-1.5, 0.0, 0.5],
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
        inflated_bits: inf.as_ptr(),
        inflated_bytes: inf.len(),
        measured_bits: meas.as_ptr(),
        measured_bytes: meas.len(),
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };

    unsafe {
        let gh = lt_scan_grid_create(&cfg);
        assert!(!gh.is_null());

        let q_pt = [0.10_f64, 0.75, 0.50];
        let mut hits = [LtScanClearanceSample::default(); 4];
        let hit_count =
            lt_scan_grid_measured_clearance_hits(gh, q_pt.as_ptr(), 0.0, 0.50, hits.as_mut_ptr());
        assert!(hit_count >= 1);

        let iters = 10_000usize;
        let t0 = Instant::now();
        let mut acc_occ = 0i32;
        for _ in 0..iters {
            acc_occ += lt_scan_grid_cylinder_occupancy(gh, q_pt.as_ptr(), 0.0);
        }
        let cyl_ns = t0.elapsed().as_nanos() as f64 / (iters as f64);
        assert_eq!(acc_occ, 0);

        let t1 = Instant::now();
        let mut acc_hits = 0i32;
        for _ in 0..iters {
            acc_hits += lt_scan_grid_measured_clearance_hits(
                gh,
                q_pt.as_ptr(),
                0.0,
                0.50,
                hits.as_mut_ptr(),
            );
        }
        let hits_ns = t1.elapsed().as_nanos() as f64 / (iters as f64);
        assert!(acc_hits >= iters as i32);

        let seg_a = [-1.5_f64, 0.8, 0.5];
        let seg_b = [1.5_f64, 0.8, 0.5];
        let vel = [1.0_f64, 0.0, 0.0];
        let t2 = Instant::now();
        for _ in 0..iters {
            let st = lt_scan_grid_trajectory_occupancy(
                gh,
                seg_a.as_ptr(),
                vel.as_ptr(),
                seg_b.as_ptr(),
                vel.as_ptr(),
                0.0,
                3.0,
                1,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            );
            assert_eq!(st, 0);
        }
        let traj_ns = t2.elapsed().as_nanos() as f64 / (iters as f64);

        let ah = lt_scan_astar_create();
        lt_scan_astar_init_pool(ah, 200, 200, 100);
        let start = [-1.5_f64, 0.0, 0.5];
        let end = [1.5_f64, 0.0, 0.5];
        let astar_iters = 500usize;
        let t3 = Instant::now();
        for _ in 0..astar_iters {
            let rc = lt_scan_astar_search(
                ah,
                res,
                start.as_ptr(),
                end.as_ptr(),
                gh,
                None,
                std::ptr::null(),
                None,
                std::ptr::null(),
            );
            assert_eq!(rc, 0);
        }
        let astar_us = t3.elapsed().as_secs_f64() * 1e6 / (astar_iters as f64);
        let path_len = lt_scan_astar_path_length(ah);
        assert!(path_len > 40);
        let mut path_xyz = vec![0.0_f64; path_len * 3];
        assert_eq!(
            lt_scan_astar_copy_path(ah, path_xyz.as_mut_ptr(), path_len),
            path_len
        );

        let n_way = 16usize;
        let mut way_xyz = Vec::with_capacity(n_way * 3);
        for i in 0..n_way {
            let s = (i as f64) / ((n_way - 1) as f64);
            way_xyz.push(-1.5 + 3.0 * s);
            way_xyz.push(0.6 * (s * std::f64::consts::PI).sin());
            way_xyz.push(0.5);
        }
        let derivs = [1.0_f64, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let cols = n_way + 2;
        let mut ctrl = vec![0.0_f64; cols * 3];
        let h = 0.15;
        assert_eq!(
            lt_scan_bspline_parameterize_3d(
                h,
                way_xyz.as_ptr(),
                n_way,
                derivs.as_ptr(),
                ctrl.as_mut_ptr(),
                ctrl.len(),
            ),
            0
        );
        let deg = 3i32;
        let last_knot = (cols as i32) + deg;
        let mut knots = vec![0.0_f64; (last_knot + 1) as usize];
        for (i, k) in knots.iter_mut().enumerate() {
            *k = ((i as i32 - deg) as f64) * h;
        }
        let view = LtScanBsplineView {
            controls: ctrl.as_ptr(),
            rows: 3,
            cols: cols as i32,
            degree: deg,
            last_knot,
            knots: knots.as_ptr(),
            knots_len: knots.len() as i32,
            interval: h,
            uniform_step: h,
            uniform_knots: 1,
        };
        let mut out_pt = [0.0_f64; 3];
        let t4 = Instant::now();
        for i in 0..iters {
            let u = ((i % 100) as f64) * 0.02;
            assert_eq!(lt_scan_bspline_eval_3d(&view, u, out_pt.as_mut_ptr()), 0);
        }
        let eval_ns = t4.elapsed().as_nanos() as f64 / (iters as f64);

        let t5 = Instant::now();
        let mut r_sum = 0.0;
        for _ in 0..iters {
            r_sum += lt_scan_bspline_dynamic_time_ratio_3d(&view, 1.5, 2.5, 0.0, 0.0, 0, 0.0);
        }
        let ratio_ns = t5.elapsed().as_nanos() as f64 / (iters as f64);
        assert!(r_sum >= iters as f64);

        println!(
            "[nav_core bench] cyl_occ={cyl_ns:.1}ns, clearance_hits={hits_ns:.1}ns, \
             traj_occ={traj_ns:.1}ns, dyn_astar={astar_us:.2}us (len={path_len}, expanded={}), \
             deboor_3d={eval_ns:.1}ns, dyn_time_ratio={ratio_ns:.1}ns",
            lt_scan_astar_expanded_nodes(ah)
        );

        lt_scan_astar_destroy(ah);
        lt_scan_grid_destroy(gh);
    }
}

#[test]
fn c_abi_motion_layer_and_bspline_opt_end_to_end() {
    unsafe {
        let mh = lt_motion_layer_create(std::ptr::null());
        assert!(!mh.is_null());
        let mut cfg = LtMotionLayerConfig::default();
        cfg.voxel_size_m = 0.10;
        cfg.decay_s = 10.0;
        cfg.inflation_radius_m = 0.12;
        cfg.min_hits = 1;
        cfg.free_min_frames = 1;
        cfg.dynamic_min_cells = 3;
        cfg.dynamic_free_min_frames = 2;
        cfg.dynamic_confirm_frames = 3;
        cfg.dynamic_min_speed_mps = 0.2;
        assert_eq!(lt_motion_layer_configure(mh, &cfg), 0);

        let origin = LtSensorOrigin {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            valid: 1,
        };
        let mut free_rays = Vec::new();
        for &tx in &[1.0_f32, 1.1, 1.2] {
            for i in 0..4 {
                let ty = 0.10 * (i as f32);
                free_rays.extend_from_slice(&[3.0, ty * 3.0 / tx, 0.0, 0.4]);
            }
        }
        for s in [0.1, 0.2, 0.3] {
            assert_eq!(
                lt_motion_layer_update_from_scan(
                    mh,
                    &origin,
                    free_rays.as_ptr(),
                    free_rays.len(),
                    s,
                    std::ptr::null(),
                    0
                ),
                0
            );
        }
        for (f, &cx) in [1.0_f32, 1.1, 1.2].iter().enumerate() {
            let c = [
                cx, 0.0, 0.0, 0.4, cx, 0.1, 0.0, 0.4, cx, 0.2, 0.0, 0.4, cx, 0.3, 0.0, 0.4,
            ];
            let stamp = 1.0 + 0.1 * (f as f64);
            assert_eq!(
                lt_motion_layer_update_from_scan(
                    mh,
                    &origin,
                    c.as_ptr(),
                    c.len(),
                    stamp,
                    std::ptr::null(),
                    0
                ),
                0
            );
            let mut cl_buf = [LtDynamicCluster::default(); 8];
            let nc = lt_motion_layer_dynamic_clusters(mh, 8, stamp, cl_buf.as_mut_ptr(), 8);
            if f == 2 {
                assert_eq!(nc, 1);
                assert!(cl_buf[0].vx > 0.5);
            }
        }
        let cloned = lt_motion_layer_clone(mh);
        assert!(!cloned.is_null());
        let mut vols = [LtPredictedVolume::default(); 4];
        assert_eq!(
            lt_motion_layer_predicted_volumes(cloned, 1.2, vols.as_mut_ptr(), 4),
            1
        );
        let mut pred_pts = vec![0.0_f32; 40];
        let np =
            lt_motion_layer_snapshot_predicted_dynamic(cloned, 10, 1.2, pred_pts.as_mut_ptr(), 10);
        assert_eq!(np, 10);
        let mut filt_pts = vec![0.0_f32; 40];
        assert_eq!(
            lt_motion_layer_filter_predicted_cloud(
                pred_pts.as_ptr(),
                pred_pts.len(),
                6,
                filt_pts.as_mut_ptr(),
                10
            ),
            6
        );
        let mut q_cell = LtMotionCellQuery::default();
        assert_eq!(
            lt_motion_layer_query(cloned, 1.2, 0.1, 0.0, 1.2, &mut q_cell),
            0
        );
        assert_eq!(q_cell.state, 2);
        let mut st = LtMotionLayerStats::default();
        assert_eq!(lt_motion_layer_stats(cloned, &mut st), 0);
        assert!(st.obstacle_cells > 0);
        lt_motion_layer_destroy(cloned);
        lt_motion_layer_destroy(mh);

        let cols = 10i32;
        let order = 3i32;
        let n_vars = (3 * (cols - 2 * order)) as usize;
        let mut pts = vec![0.0_f64; (3 * cols) as usize];
        for i in 0..(cols as usize) {
            pts[3 * i] = (i as f64) * 0.2;
            pts[3 * i + 1] = 0.1 * ((i as f64) * 0.5).sin();
            pts[3 * i + 2] = 0.5;
        }
        let offsets = vec![0i32; (cols + 1) as usize];
        let reb_inp = LtScanOptReboundInput {
            points: pts.as_ptr(),
            cols,
            order,
            bspline_interval: 0.15,
            clearance: 0.5,
            max_vel: 1.0,
            max_acc: 2.0,
            lambda1: 10.0,
            lambda2: 5.0,
            new_lambda2: 5.0,
            lambda3: 0.1,
            pair_offsets: offsets.as_ptr(),
            base_dirs: std::ptr::null(),
            base_dirs_len: 0,
            rebound_yaws: std::ptr::null(),
            rebound_preview_yaws: std::ptr::null(),
            rebound_measured: std::ptr::null(),
            grid_handle: std::ptr::null(),
            clearance_cb: None,
            clearance_ctx: std::ptr::null(),
        };
        let mut gs = vec![0.0_f64; (3 * cols) as usize];
        let mut gd = vec![0.0_f64; (3 * cols) as usize];
        let mut gf = vec![0.0_f64; (3 * cols) as usize];
        let mut gvars = vec![0.0_f64; n_vars];
        let mut f_comb = 0.0_f64;
        assert_eq!(
            lt_scan_opt_combine_cost_rebound(
                &reb_inp,
                gs.as_mut_ptr(),
                gd.as_mut_ptr(),
                gf.as_mut_ptr(),
                &mut f_comb,
                gvars.as_mut_ptr(),
                n_vars
            ),
            0
        );
        assert!(f_comb > 0.0);
        assert_eq!(gvars[2], 0.0);
    }
}

#[test]
fn c_abi_create_update_pack_clear_destroy_roundtrip() {
    let cfg = LtLocalMapConfig {
        resolution_m: 0.10,
        size_x: 40,
        size_y: 40,
        size_z: 20,
        max_ray_range_m: 3.0,
        min_range_m: 0.10,
        inflation_radius_m: 0.30,
        inflate_z_min_m: -0.80,
        inflate_z_max_m: -0.20,
        roll_slide_m: 0.20,
    };
    unsafe {
        let h = lt_local_map_create(&cfg);
        assert!(!h.is_null());

        let origin = [0.0f64, 0.0, 0.50];
        let pts: [f32; 8] = [1.5, 0.0, 0.01, 0.0, 1.5, 0.0, 0.45, 0.0];
        let expected_bytes = (40 * 40 * 20 + 7) / 8;
        let mut inf = vec![0u8; expected_bytes];
        let mut meas = vec![0u8; expected_bytes];
        let mut free = vec![0u8; expected_bytes];
        let mut snap = LtLocalMapSnapshot::default();

        let rc_small = lt_local_map_update_and_pack(
            h,
            origin.as_ptr(),
            pts.as_ptr(),
            2,
            inf.as_mut_ptr(),
            expected_bytes - 1,
            std::ptr::null_mut(),
            0,
            std::ptr::null_mut(),
            0,
            &mut snap,
        );
        assert_eq!(rc_small, -2);

        let rc = lt_local_map_update_and_pack(
            h,
            origin.as_ptr(),
            pts.as_ptr(),
            2,
            inf.as_mut_ptr(),
            inf.len(),
            meas.as_mut_ptr(),
            meas.len(),
            free.as_mut_ptr(),
            free.len(),
            &mut snap,
        );
        assert_eq!(rc, 0);
        assert_eq!(snap.size_x, 40);
        assert_eq!(snap.bitmap_bytes, expected_bytes);
        assert_eq!(snap.occupied_cells, 2);
        assert_eq!(snap.hit_bounds_count, 2);
        assert!(snap.inflated_cells > 0);
        assert!(snap.known_free_cells > 0);
        assert!(inf.iter().any(|&b| b != 0));
        assert!(meas.iter().any(|&b| b != 0));
        assert!(free.iter().any(|&b| b != 0));

        let mut bounds = vec![LtHitBounds::default(); snap.hit_bounds_count];
        assert_eq!(lt_local_map_copy_hit_bounds(h, bounds.as_mut_ptr(), 1), -2);
        let copied = lt_local_map_copy_hit_bounds(h, bounds.as_mut_ptr(), bounds.len());
        assert_eq!(copied, 2);
        assert!(bounds.iter().any(|b| (b.min_z - 0.01).abs() < 1e-4));
        assert!(bounds.iter().any(|b| (b.max_z - 0.45).abs() < 1e-4));

        lt_local_map_clear(h);
        let rc2 = lt_local_map_update_and_pack(
            h,
            origin.as_ptr(),
            std::ptr::null(),
            0,
            inf.as_mut_ptr(),
            inf.len(),
            std::ptr::null_mut(),
            0,
            std::ptr::null_mut(),
            0,
            &mut snap,
        );
        assert_eq!(rc2, 0);
        assert_eq!(snap.occupied_cells, 0);
        assert_eq!(snap.inflated_cells, 0);

        assert_eq!(
            lt_local_map_update_and_pack(
                h,
                origin.as_ptr(),
                pts.as_ptr(),
                2,
                inf.as_mut_ptr(),
                inf.len(),
                meas.as_mut_ptr(),
                meas.len(),
                std::ptr::null_mut(),
                0,
                &mut snap,
            ),
            0
        );
        assert_eq!(snap.occupied_cells, 2);
        let clear_box = LtClearBox {
            min_x: 1.3,
            min_y: -0.2,
            min_z: 0.2,
            max_x: 1.7,
            max_y: 0.2,
            max_z: 1.0,
        };
        assert_eq!(lt_local_map_clear_boxes(h, &clear_box, 1), 0);
        assert_eq!(lt_local_map_clear_boxes(h, std::ptr::null(), 0), 0);
        assert_eq!(lt_local_map_clear_boxes(h, std::ptr::null(), 1), -1);
        assert_eq!(
            lt_local_map_update_and_pack(
                h,
                origin.as_ptr(),
                std::ptr::null(),
                0,
                inf.as_mut_ptr(),
                inf.len(),
                meas.as_mut_ptr(),
                meas.len(),
                std::ptr::null_mut(),
                0,
                &mut snap,
            ),
            0
        );
        assert_eq!(snap.occupied_cells, 1);

        lt_local_map_destroy(h);
    }
}

#[test]
fn c_abi_v4_v5_v6_probes_and_null_safety() {
    assert_eq!(lt_nav_core_abi_version(), LT_NAV_CORE_ABI_VERSION);
    assert_eq!(lt_nav_core_abi_version(), 7);
    assert!(lt_nav_body_part_size() > 0);
    assert!(lt_nav_prepared_part_size() > 0);
    assert!(lt_nav_terrain_surface_size() > 0);
    assert!(lt_nav_smoother_config_size() > 0);
    assert!(lt_nav_smoother_state_size() > 0);
    assert!(lt_nav_smoother_output_size() > 0);
    assert!(lt_nav_follower_params_size() > 0);
    assert!(lt_nav_follower_state_size() > 0);
    assert!(lt_nav_follower_output_size() > 0);
    assert!(lt_nav_follower_diagnostics_size() > 0);
    assert!(lt_nav_cmd_safety_config_size() > 0);
    assert!(lt_nav_cmd_safety_decision_size() > 0);
    assert!(lt_nav_final_safety_params_size() > 0);
    assert!(lt_scan_body_config_size() > 0);
    assert!(lt_scan_lbfgs_params_size() > 0);
    assert!(lt_scan_opt_solve_output_size() > 0);
    assert!(lt_scan_opt_solve_refine_input_size() > 0);
    assert!(lt_scan_opt_solve_constrained_input_size() > 0);
    assert!(lt_scan_opt_solve_rebound_input_size() > 0);
    // ABI v6 probes
    assert!(lt_scan_bounded_seed_input_size() > 0);
    assert!(lt_scan_bounded_seed_output_size() > 0);
    assert!(lt_scan_ref_seed_input_size() > 0);
    assert!(lt_scan_retime_input_size() > 0);
    assert!(lt_scan_retime_output_size() > 0);
    assert!(lt_scan_controller_params_size() > 0);
    assert!(lt_scan_controller_state_size() > 0);
    assert!(lt_scan_controller_output_size() > 0);
    assert!(lt_scan_rebound_poly_seed_input_size() > 0);
    assert!(lt_scan_rebound_cont_seed_input_size() > 0);
    assert!(lt_scan_decelerate_input_size() > 0);
    assert!(lt_scan_decelerate_output_size() > 0);

    unsafe {
        assert!(lt_scan_grid_create_with_body(std::ptr::null(), std::ptr::null()).is_null());
        assert_eq!(
            lt_scan_grid_inflate_occupancy_segment(
                std::ptr::null(),
                std::ptr::null(),
                0.0,
                std::ptr::null(),
                0.0
            ),
            -1
        );
        assert_eq!(
            lt_scan_lbfgs_optimize(
                0,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                None,
                None,
                None,
                std::ptr::null_mut(),
                std::ptr::null(),
                std::ptr::null_mut()
            ),
            lbfgs::LBFGSERR_INVALID_N
        );
        lt_scan_lbfgs_workspace_destroy(std::ptr::null_mut());
        lt_scan_opt_workspace_destroy(std::ptr::null_mut());
        assert_eq!(
            lt_scan_opt_solve_refine(
                std::ptr::null_mut(),
                std::ptr::null(),
                std::ptr::null_mut(),
                std::ptr::null_mut()
            ),
            -1
        );
        assert_eq!(
            lt_scan_opt_solve_constrained(
                std::ptr::null_mut(),
                std::ptr::null(),
                std::ptr::null_mut(),
                std::ptr::null_mut()
            ),
            -1
        );
        assert_eq!(
            lt_scan_opt_solve_rebound(
                std::ptr::null_mut(),
                std::ptr::null(),
                std::ptr::null_mut(),
                std::ptr::null_mut()
            ),
            -1
        );
        assert_eq!(
            lt_scan_opt_check_trajectory_collision_free(
                std::ptr::null(),
                std::ptr::null(),
                0.8,
                0,
                std::ptr::null_mut(),
                std::ptr::null_mut()
            ),
            -1
        );
        assert_eq!(
            lt_nav_body_prepare_part(
                std::ptr::null(),
                std::ptr::null(),
                0.0,
                0.0,
                std::ptr::null_mut()
            ),
            -1
        );
        assert!(lt_nav_terrain_create_points(std::ptr::null(), 1, 0.05).is_null());
        assert!(lt_nav_terrain_create_points(std::ptr::null(), 0, 0.0).is_null());
        lt_nav_terrain_destroy(std::ptr::null_mut());
        lt_nav_smoother_destroy(std::ptr::null_mut());
        assert_eq!(
            lt_nav_smoother_step(std::ptr::null_mut(), 0.0, std::ptr::null_mut()),
            -1
        );
        lt_nav_follower_destroy(std::ptr::null_mut());
        assert_eq!(lt_nav_follower_has_trajectory(std::ptr::null()), 0);
        assert_eq!(
            lt_nav_cmd_safety_evaluate(std::ptr::null(), std::ptr::null(), std::ptr::null_mut()),
            -1
        );
        // ABI v6 null safety
        assert_eq!(
            lt_scan_poly_one_segment(
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null(),
                1.0,
                std::ptr::null_mut()
            ),
            -1
        );
        assert_eq!(
            lt_scan_poly_min_snap(
                std::ptr::null(),
                0,
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null(),
                0,
                std::ptr::null_mut(),
                0
            ),
            -1
        );
        assert_eq!(
            lt_scan_seed_reference_durations(
                std::ptr::null(),
                0,
                std::ptr::null(),
                std::ptr::null(),
                1.0,
                1.0,
                std::ptr::null_mut(),
                0
            ),
            -1
        );
        assert_eq!(
            lt_scan_seed_bounded_velocity(std::ptr::null(), std::ptr::null_mut()),
            -1
        );
        assert_eq!(
            lt_scan_seed_apply_linear_z(std::ptr::null_mut(), 1, 0.0, 1.0),
            -1
        );
        assert_eq!(
            lt_scan_seed_apply_reference(
                std::ptr::null(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                0,
                std::ptr::null_mut()
            ),
            -1
        );
        assert_eq!(
            lt_scan_plan_retime(
                std::ptr::null_mut(),
                std::ptr::null(),
                std::ptr::null(),
                0,
                std::ptr::null(),
                0,
                0.1,
                std::ptr::null_mut(),
                0,
                std::ptr::null_mut()
            ),
            -1
        );
        lt_scan_controller_destroy(std::ptr::null_mut());
        assert!(lt_scan_controller_clone(std::ptr::null()).is_null());
        assert_eq!(lt_scan_controller_has_trajectory(std::ptr::null()), 0);
        assert_eq!(
            lt_scan_controller_step(
                std::ptr::null_mut(),
                std::ptr::null(),
                std::ptr::null(),
                std::ptr::null_mut()
            ),
            -1
        );
        assert_eq!(
            lt_scan_plan_rebound_poly_seed(
                std::ptr::null(),
                std::ptr::null_mut(),
                0,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut()
            ),
            -1
        );
        assert_eq!(
            lt_scan_plan_rebound_cont_seed(
                std::ptr::null(),
                std::ptr::null_mut(),
                0,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut()
            ),
            -1
        );
        assert_eq!(
            lt_scan_plan_decelerate(
                std::ptr::null(),
                std::ptr::null_mut(),
                0,
                std::ptr::null_mut()
            ),
            -1
        );
    }
}

#[test]
fn c_abi_v5_body_grid_astar_lbfgs_end_to_end_and_bench() {
    let (sx, sy, sz) = (160i32, 160i32, 40i32);
    let res = 0.05_f64;
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let set_bit = |buf: &mut [u8], x: i32, y: i32, z: i32| {
        let idx = ((z as usize) * (sy as usize) + (y as usize)) * (sx as usize) + (x as usize);
        buf[idx >> 3] |= 1u8 << (idx & 7);
    };
    let mut floor_pts = Vec::new();
    for y in 40..120 {
        for x in 40..120 {
            set_bit(&mut meas, x, y, 4);
            floor_pts.push(LtNavVec3 {
                x: -4.0 + ((x as f64) + 0.5) * res,
                y: -4.0 + ((y as f64) + 0.5) * res,
                z: 0.025,
            });
        }
    }
    for z in 6..28 {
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
    let parts = [
        LtNavBodyPart {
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
            shape: body::LT_NAV_SHAPE_BOX,
            support_contact: 0,
        },
        LtNavBodyPart {
            center: LtNavVec3 {
                x: 0.0,
                y: 0.0,
                z: -0.325,
            },
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            half_size: LtNavVec3 {
                x: 0.25,
                y: 0.15,
                z: 0.15,
            },
            radius_m: 0.0,
            half_length_m: 0.0,
            shape: body::LT_NAV_SHAPE_BOX,
            support_contact: 1,
        },
    ];

    unsafe {
        let th = lt_nav_terrain_create_points(floor_pts.as_ptr(), floor_pts.len(), res);
        assert!(!th.is_null());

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
            aabb_min: [-4.0, -4.0, -0.2],
            aabb_max: [4.0, 4.0, 1.8],
            grid_from_planning_translation: [0.0, 0.0, 0.0],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: inf.as_ptr(),
            inflated_bytes: inf.len(),
            measured_bits: meas.as_ptr(),
            measured_bytes: meas.len(),
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };
        let bcfg = LtScanBodyConfig {
            parts: parts.as_ptr(),
            part_count: parts.len(),
            margin_m: 0.02,
            horizontal_margin_m: 0.04,
            terrain_handle: th,
        };
        let gh = lt_scan_grid_create_with_body(&cfg, &bcfg);
        assert!(!gh.is_null());

        let free_pt = [0.0_f64, 1.0, 0.5];
        let hit_pt = [0.0_f64, 0.0, 0.5];
        assert_eq!(lt_scan_grid_inflated_occupancy(gh, free_pt.as_ptr(), 0.0), 0);
        assert_eq!(lt_scan_grid_inflated_occupancy(gh, hit_pt.as_ptr(), 0.0), 1);

        assert!(
            (lt_scan_grid_braking_scale(gh, free_pt.as_ptr(), 0.0, 1.0, 0.0, 0.0, 0.1, 2.0, 2.0)
                - 1.0)
                .abs()
                < 1e-9
        );
        let approach_pt = [-0.8_f64, 0.0, 0.5];
        assert!(
            lt_scan_grid_braking_scale(gh, approach_pt.as_ptr(), 0.0, 1.5, 0.0, 0.0, 0.1, 1.0, 2.0)
                < 1.0
        );

        let iters = 5_000usize;
        let t_pose = Instant::now();
        for _ in 0..iters {
            assert_eq!(lt_scan_grid_inflated_occupancy(gh, free_pt.as_ptr(), 0.0), 0);
        }
        let pose_ns = t_pose.elapsed().as_nanos() as f64 / (iters as f64);

        let seg_a = [-1.5_f64, 1.0, 0.5];
        let seg_b = [1.5_f64, 1.0, 0.5];
        let t_sweep = Instant::now();
        for _ in 0..500 {
            assert_eq!(
                lt_scan_grid_segment_inflated_occupancy(gh, seg_a.as_ptr(), 0.0, seg_b.as_ptr(), 0.0),
                0
            );
        }
        let sweep_us = t_sweep.elapsed().as_secs_f64() * 1e6 / 500.0;

        let ah = lt_scan_astar_create();
        lt_scan_astar_init_pool(ah, 200, 200, 100);
        let a_start = [-1.5_f64, 0.0, 0.5];
        let a_end = [1.5_f64, 0.0, 0.5];
        let t_astar = Instant::now();
        for _ in 0..200 {
            assert_eq!(
                lt_scan_astar_search(
                    ah,
                    res,
                    a_start.as_ptr(),
                    a_end.as_ptr(),
                    gh,
                    None,
                    std::ptr::null(),
                    None,
                    std::ptr::null(),
                ),
                0
            );
        }
        let astar_us = t_astar.elapsed().as_secs_f64() * 1e6 / 200.0;

        let ws = lt_scan_opt_workspace_create();
        assert!(!ws.is_null());
        let cols = 20i32;
        let mut init_pts = vec![0.0_f64; (3 * cols) as usize];
        for i in 0..(cols as usize) {
            let s = (i as f64) / ((cols - 1) as f64);
            init_pts[3 * i] = -2.0 + 4.0 * s;
            init_pts[3 * i + 1] = 0.0;
            init_pts[3 * i + 2] = 0.5;
        }
        let offsets = vec![0i32; (cols + 1) as usize];
        let reb_inp = LtScanOptSolveReboundInput {
            cols,
            order: 3,
            bspline_interval: 0.2,
            clearance: 0.4,
            max_vel: 1.5,
            max_acc: 2.5,
            lambda1: 1.0,
            lambda2: 5.0,
            lambda3: 0.1,
            heading_preview_time_s: 0.8,
            pair_offsets: offsets.as_ptr(),
            base_dirs: std::ptr::null(),
            base_dirs_len: 0,
            grid_handle: gh,
            astar_cb: None,
            astar_ctx: std::ptr::null_mut(),
        };
        let mut out = LtScanOptSolveOutput::default();
        let mut reb_pts = init_pts.clone();
        assert_eq!(
            lt_scan_opt_solve_rebound(ws, &reb_inp, reb_pts.as_mut_ptr(), &mut out),
            0
        );
        assert_eq!(out.success, 1);

        let t_reb = Instant::now();
        for _ in 0..50 {
            let mut pts = init_pts.clone();
            assert_eq!(
                lt_scan_opt_solve_rebound(ws, &reb_inp, pts.as_mut_ptr(), &mut out),
                0
            );
            assert_eq!(out.success, 1);
        }
        let reb_us = t_reb.elapsed().as_secs_f64() * 1e6 / 50.0;

        let ref_inp = LtScanOptSolveRefineInput {
            cols,
            order: 3,
            bspline_interval: 0.35,
            max_vel: 1.5,
            max_acc: 2.5,
            lambda1: 1.0,
            lambda3: 0.1,
            lambda4: 1.0,
            heading_preview_time_s: 0.8,
            ref_pts: reb_pts.as_ptr(),
            ref_pts_count: cols as usize,
            grid_handle: gh,
            check_full_span: 0,
        };
        let con_inp = LtScanOptSolveConstrainedInput {
            refine: ref_inp,
            use_body_limits: 1,
            body_yaw: 0.0,
            max_body_vx: 1.2,
            max_body_vy: 0.8,
        };
        let t_con = Instant::now();
        for _ in 0..50 {
            let mut pts = reb_pts.clone();
            assert_eq!(
                lt_scan_opt_solve_constrained(ws, &con_inp, pts.as_mut_ptr(), &mut out),
                0
            );
            assert_eq!(out.success, 1);
        }
        let con_us = t_con.elapsed().as_secs_f64() * 1e6 / 50.0;

        println!(
            "[nav_core v5 body-mode bench] body_pose={pose_ns:.1}ns, body_sweep_3m={sweep_us:.2}us, \
             body_dyn_astar={astar_us:.2}us, lbfgs_rebound={reb_us:.1}us, lbfgs_constrained={con_us:.1}us"
        );

        lt_scan_opt_workspace_destroy(ws);
        lt_scan_astar_destroy(ah);
        lt_scan_grid_destroy(gh);
        lt_nav_terrain_destroy(th);
    }
}

#[test]
fn c_abi_v4_body_smoother_follower_safety_end_to_end_and_bench() {
    unsafe {
        let part = LtNavBodyPart {
            center: LtNavVec3 {
                x: 0.2,
                y: -0.1,
                z: 0.1,
            },
            rotation: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, -1.0, 0.0],
            half_size: LtNavVec3 {
                x: 0.10,
                y: 0.10,
                z: 0.025,
            },
            radius_m: 0.10,
            half_length_m: 0.025,
            shape: body::LT_NAV_SHAPE_CYLINDER,
            support_contact: 1,
        };
        assert_eq!(lt_nav_body_validate_part(&part), 0);
        let pose = LtNavPose {
            position: LtNavVec3 {
                x: 1.0,
                y: 2.0,
                z: 0.3,
            },
            yaw: 0.5,
        };
        let mut prepared = LtNavPreparedPart::default();
        assert_eq!(
            lt_nav_body_prepare_part(&part, &pose, 0.02, 0.04, &mut prepared),
            0
        );
        let cell = LtNavAabb {
            center: prepared.center,
            half_size: LtNavVec3 {
                x: 0.025,
                y: 0.025,
                z: 0.025,
            },
        };
        assert_eq!(lt_nav_body_intersects_prepared(&prepared, &cell), 1);

        let iters = 10_000usize;
        let t_body = Instant::now();
        let mut hits = 0i32;
        for _ in 0..iters {
            hits += lt_nav_body_intersects_prepared(&prepared, &cell);
        }
        let body_ns = t_body.elapsed().as_nanos() as f64 / (iters as f64);
        assert_eq!(hits, iters as i32);

        let scfg = LtNavSmootherConfig::default();
        let sh = lt_nav_smoother_create(&scfg);
        assert!(!sh.is_null());
        let target = LtNavTwist {
            vx: 0.8,
            vy: 0.0,
            wz: 0.3,
        };
        let mut sout = LtNavSmootherOutput::default();
        assert_eq!(lt_nav_smoother_set_target(sh, &target, 0.0), 0);
        assert_eq!(lt_nav_smoother_step(sh, 0.0, &mut sout), 0);
        let t_smooth = Instant::now();
        for i in 1..=iters {
            let ts = (i as f64) * 0.01;
            assert_eq!(lt_nav_smoother_set_target(sh, &target, ts), 0);
            assert_eq!(lt_nav_smoother_step(sh, ts, &mut sout), 0);
        }
        let smooth_ns = t_smooth.elapsed().as_nanos() as f64 / (iters as f64);
        assert!((sout.command.vx - 0.8).abs() < 1e-9);
        lt_nav_smoother_destroy(sh);

        let fh = lt_nav_follower_create();
        assert!(!fh.is_null());
        let ctrl = [
            0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 1.0, 0.2, 0.0, 1.5, 0.4, 0.0, 2.0, 0.4, 0.0, 2.5, 0.4,
            0.0,
        ];
        let knots = [-0.6, -0.4, -0.2, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2];
        assert_eq!(
            lt_nav_follower_set_trajectory(
                fh,
                ctrl.as_ptr(),
                6,
                knots.as_ptr(),
                knots.len(),
                3,
                99,
                0.0,
                0.0
            ),
            0
        );
        let fparams = LtNavFollowerParams::default();
        let mut fstate = LtNavFollowerState {
            now_s: 0.0,
            ..LtNavFollowerState::default()
        };
        let mut fout = LtNavFollowerOutput::default();
        let t_follow = Instant::now();
        for i in 0..iters {
            fstate.now_s = (i as f64) * 0.0001;
            assert_eq!(lt_nav_follower_step(fh, &fstate, &fparams, &mut fout), 0);
        }
        let follow_ns = t_follow.elapsed().as_nanos() as f64 / (iters as f64);
        assert!(fout.cmd.vx > 0.0);
        lt_nav_follower_destroy(fh);

        let ccfg = LtNavCmdSafetyConfig::default();
        let raw = LtNavTwist {
            vx: 1.4,
            vy: -0.6,
            wz: 0.4,
        };
        let mut cdec = LtNavCmdSafetyDecision::default();
        let t_safety = Instant::now();
        for _ in 0..iters {
            assert_eq!(lt_nav_cmd_safety_evaluate(&ccfg, &raw, &mut cdec), 0);
            assert_eq!(lt_nav_cmd_safety_apply_braking(&mut cdec, 0, 0.75), 0);
        }
        let safety_ns = t_safety.elapsed().as_nanos() as f64 / (iters as f64);
        assert_eq!(cdec.slowed, 1);

        println!(
            "[nav_core v4 bench] body_intersects={body_ns:.1}ns, smoother_step={smooth_ns:.1}ns, \
             follower_step={follow_ns:.1}ns, cmd_safety+brake={safety_ns:.1}ns"
        );
    }
}

#[test]
fn c_abi_v6_poly_seed_retime_controller_end_to_end() {
    unsafe {
        // 1. minSnapTraj via C ABI
        let segs = 10usize;
        let mut pos = Vec::with_capacity((segs + 1) * 3);
        let mut times = Vec::with_capacity(segs);
        for i in 0..=segs {
            pos.extend_from_slice(&[0.5 * (i as f64), 0.2 * ((i as f64) * 0.4).sin(), 0.5]);
            if i > 0 {
                times.push(0.6);
            }
        }
        let zero3 = [0.0_f64; 3];
        let mut coeffs = vec![0.0_f64; segs * 18];
        assert_eq!(
            lt_scan_poly_min_snap(
                pos.as_ptr(),
                segs + 1,
                zero3.as_ptr(),
                zero3.as_ptr(),
                zero3.as_ptr(),
                zero3.as_ptr(),
                times.as_ptr(),
                segs,
                coeffs.as_mut_ptr(),
                coeffs.len()
            ),
            0
        );
        // c0 of segment 0 must equal pos[0]
        assert!((coeffs[5] - 0.0).abs() < 1e-12);
        assert!((coeffs[17] - 0.5).abs() < 1e-12);

        // 2. Bounded velocity seed + rebound poly seed
        let b_in = LtScanBoundedSeedInput {
            max_vel: 1.0,
            max_acc: 2.0,
            max_jerk: 4.0,
            start: [0.0, 0.0, 0.5],
            start_vel: [0.0; 3],
            start_acc: [0.0; 3],
            target: [5.0, 0.0, 0.5],
            target_vel: [0.0; 3],
            interval_in: 0.4,
        };
        let mut b_out = LtScanBoundedSeedOutput::default();
        assert_eq!(lt_scan_seed_bounded_velocity(&b_in, &mut b_out), 1);
        assert_eq!(b_out.segment_count, 3);

        let poly_in = LtScanReboundPolySeedInput {
            start_pt: [0.0, 0.0, 0.5],
            start_vel: [0.0; 3],
            start_acc: [0.0; 3],
            target_pt: [4.0, 0.0, 0.5],
            target_vel: [0.0; 3],
            max_vel: 1.0,
            max_acc: 2.0,
            max_jerk: 4.0,
            ctrl_pt_dist: 0.3,
            initial_ts: 0.36,
            rand_h: 0.5,
            rand_v: 0.5,
            continuous_failures_count: 0,
            preserve_boundary: 1,
            random_poly_traj: 0,
        };
        let mut pts_buf = vec![0.0_f64; 128 * 3];
        let mut pts_cnt = 0usize;
        let mut derivs = [0.0_f64; 12];
        let mut ts_out = 0.0_f64;
        assert_eq!(
            lt_scan_plan_rebound_poly_seed(
                &poly_in,
                pts_buf.as_mut_ptr(),
                128,
                &mut pts_cnt,
                derivs.as_mut_ptr(),
                &mut ts_out
            ),
            0
        );
        assert!(pts_cnt >= 7);
        assert!(ts_out > 0.0);

        // 3. ClosedLoopController handle create/clone/step/destroy
        let ch = lt_scan_controller_create();
        assert!(!ch.is_null());
        let ctrl_pts = [
            0.0, 0.0, 0.5, 0.5, 0.0, 0.5, 1.0, 0.0, 0.5, 1.5, 0.0, 0.5, 2.0, 0.0, 0.5, 2.5, 0.0,
            0.5,
        ];
        let knots = [-1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0];
        assert_eq!(
            lt_scan_controller_set_trajectory(
                ch,
                ctrl_pts.as_ptr(),
                6,
                knots.as_ptr(),
                knots.len(),
                3,
                7,
                0.0,
                0.0
            ),
            0
        );
        let cloned = lt_scan_controller_clone(ch);
        assert!(!cloned.is_null());
        assert_eq!(lt_scan_controller_trajectory_id(cloned), 7);
        let st = LtScanControllerState {
            position: [0.5, 0.0, 0.5],
            yaw: 0.0,
            now_s: 0.1,
            desired_heading: 0.0,
            desired_yaw_rate: 0.0,
            has_desired_heading: 1,
            has_desired_yaw_rate: 0,
        };
        let pm = LtScanControllerParams::default();
        let mut cout = LtScanControllerOutput::default();
        assert_eq!(lt_scan_controller_step(cloned, &st, &pm, &mut cout), 0);
        assert!(cout.vx > 0.0);
        assert_eq!(cout.execution_frozen, 0);
        lt_scan_controller_destroy(cloned);
        lt_scan_controller_destroy(ch);

        // 4. Retime & Decelerate with empty (free) ScanGrid
        let grid_cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 0,
            collision_valid: 0,
            allow_boundary_departure: 0,
            configured_resolution: 0.1,
            cylinder_offset: 0.18,
            cylinder_radius: 0.3,
            clearance_below: 0.25,
            clearance_above: 0.35,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.0, 0.0, 0.5],
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: 0,
            size_y: 0,
            size_z: 0,
            resolution: 0.1,
            aabb_min: [-5.0, -5.0, -1.0],
            aabb_max: [5.0, 5.0, 2.0],
            grid_from_planning_translation: [0.0; 3],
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
        let gh = lt_scan_grid_create(&grid_cfg);
        assert!(!gh.is_null());

        let dec_in = LtScanDecelerateInput {
            position: [0.0, 0.0, 0.5],
            velocity: [1.5, 0.0, 0.0],
            acceleration: [0.0; 3],
            cruise_time_s: 0.4,
            max_vel: 1.0,
            max_acc: 2.0,
            max_jerk: 4.0,
            max_body_vx: 0.0,
            max_body_vy: 0.0,
            body_yaw: 0.0,
            has_body_yaw: 0,
            grid_handle: gh,
        };
        let mut dec_ctrl = vec![0.0_f64; 64 * 3];
        let mut dec_out = LtScanDecelerateOutput::default();
        assert_eq!(
            lt_scan_plan_decelerate(&dec_in, dec_ctrl.as_mut_ptr(), 64, &mut dec_out),
            1
        );
        assert!(dec_out.cols >= 6);
        assert!(dec_out.transition_end_s > 0.0);

        let rt_in = LtScanRetimeInput {
            start_pt: [0.5, 0.0, 0.5],
            target_pt: [2.0, 0.0, 0.5],
            start_end_derivs: [0.0; 12],
            max_vel: 1.0,
            max_acc: 2.0,
            vel_tolerance: 0.1,
            acc_tolerance: 0.2,
            feasibility_tolerance: 0.05,
            max_body_vx: 0.0,
            max_body_vy: 0.0,
            body_yaw: 0.0,
            has_body_yaw: 0,
            preserve_boundary: 1,
            opt_order: 3,
            opt_max_vel: 1.0,
            opt_max_acc: 2.0,
            opt_lambda1: 1.0,
            opt_lambda3: 0.1,
            opt_lambda4: 1.0,
            opt_heading_preview_time_s: 0.8,
            grid_handle: gh,
        };
        let mut rt_ctrl = vec![0.0_f64; 32 * 3];
        let mut rt_out = LtScanRetimeOutput::default();
        assert_eq!(
            lt_scan_plan_retime(
                std::ptr::null_mut(),
                &rt_in,
                ctrl_pts.as_ptr(),
                6,
                knots.as_ptr(),
                knots.len(),
                0.5,
                rt_ctrl.as_mut_ptr(),
                32,
                &mut rt_out
            ),
            0
        );
        assert_eq!(rt_out.success, 1);

        // Reference seed buffer-too-small retry check
        let planar_ref = [0.0, 0.0, 0.5, 1.0, 0.0, 0.5, 1.0, 2.0, 0.5];
        let seed_pts = [0.0, 0.0, 0.5, 0.5, 0.5, 0.5, 1.0, 2.0, 0.5];
        let ref_in = LtScanRefSeedInput {
            seed_points_xyz: seed_pts.as_ptr(),
            seed_point_count: 3,
            planar_ref_xyz: planar_ref.as_ptr(),
            planar_ref_count: 3,
            guide_samples_xyz: std::ptr::null(),
            guide_sample_count: 0,
            start: [0.0, 0.0, 0.5],
            start_vel: [0.0; 3],
            target: [1.0, 2.0, 0.5],
            spacing: 0.25,
            grid_handle: gh,
            has_planar_ref: 1,
            random_retry: 0,
        };
        let mut iv = 0.3;
        let mut prog = 0.0;
        let mut out_cnt = 0usize;
        assert_eq!(
            lt_scan_seed_apply_reference(
                &ref_in,
                &mut iv,
                &mut prog,
                std::ptr::null_mut(),
                0,
                &mut out_cnt
            ),
            -2
        );
        assert!(out_cnt > 3);
        let mut ref_out = vec![0.0_f64; out_cnt * 3];
        assert_eq!(
            lt_scan_seed_apply_reference(
                &ref_in,
                &mut iv,
                &mut prog,
                ref_out.as_mut_ptr(),
                out_cnt,
                &mut out_cnt
            ),
            1
        );

        lt_scan_grid_destroy(gh);
    }
}
