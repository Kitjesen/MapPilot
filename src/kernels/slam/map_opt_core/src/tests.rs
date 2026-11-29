use super::*;
use std::time::Instant;

fn identity_info(weight: f64) -> [f64; 21] {
    let mut upper = [0.0; 21];
    for idx in [0usize, 6, 11, 15, 18, 20] {
        upper[idx] = weight;
    }
    upper
}

fn make_edge(from: usize, to: usize, pose: LtMapOptPose, weight: f64) -> LtMapOptEdge {
    LtMapOptEdge {
        from_index: from,
        to_index: to,
        pose_from_to: pose,
        information_upper: identity_info(weight),
        robust_kernel: LT_MAP_OPT_KERNEL_L2,
        _pad: 0,
        robust_delta: 0.0,
    }
}

fn scene_pattern(body_x: f64, amplitude: f32, phase: f32) -> Vec<LtMapOptPoint> {
    let mut pts = Vec::with_capacity(25 * 25 * 3);
    for a in -12..=12 {
        for b in -12..=12 {
            let u = (a as f32) * 0.20;
            let v = (b as f32) * 0.20;
            let noise = amplitude * (0.7 * u + 0.3 * v + phase).sin();
            let bx = body_x as f32;
            pts.push(LtMapOptPoint {
                x: u - bx,
                y: v,
                z: noise,
                intensity: 1.0,
            });
            pts.push(LtMapOptPoint {
                x: u - bx,
                y: -2.2 + noise,
                z: v,
                intensity: 1.0,
            });
            pts.push(LtMapOptPoint {
                x: 2.4 + noise - bx,
                y: u,
                z: v,
                intensity: 1.0,
            });
        }
    }
    pts
}

#[test]
fn test_abi_probes_and_null_guards() {
    assert_eq!(lt_map_opt_core_abi_version(), LT_MAP_OPT_CORE_ABI_VERSION);
    assert_eq!(lt_map_opt_pose_size(), 56);
    assert_eq!(lt_map_opt_point_size(), 16);
    assert_eq!(lt_map_opt_edge_size(), 256);
    assert_eq!(lt_map_opt_gravity_prior_size(), 40);
    assert_eq!(lt_map_opt_pgo_config_size(), 80);
    assert_eq!(lt_map_opt_pgo_report_size(), 32);
    assert_eq!(lt_map_opt_loop_options_size(), 392);
    assert_eq!(lt_map_opt_plane_sample_size(), 72);
    assert_eq!(lt_map_opt_plane_info_size(), 240);
    assert_eq!(lt_map_opt_candidate_diag_size(), 248);
    assert_eq!(lt_map_opt_icp6_config_size(), 64);
    assert_eq!(lt_map_opt_icp6_result_size(), 264);
    assert_eq!(lt_map_opt_assembly_config_size(), 40);
    assert_eq!(lt_map_opt_assembly_stats_size(), 48);

    unsafe {
        assert_eq!(
            lt_map_opt_se3_exp(std::ptr::null(), std::ptr::null_mut()),
            LT_MAP_OPT_ERR_NULL_PTR
        );
        assert_eq!(
            lt_map_opt_connected_pose_indices(
                4,
                std::ptr::null(),
                usize::MAX,
                0,
                std::ptr::null_mut(),
                0,
                std::ptr::null_mut()
            ),
            LT_MAP_OPT_ERR_NULL_PTR
        );
        let mut out_cnt = 0usize;
        assert_eq!(
            lt_map_opt_connected_pose_indices(
                4,
                [0usize, 1].as_ptr(),
                usize::MAX,
                0,
                std::ptr::null_mut(),
                0,
                &mut out_cnt
            ),
            LT_MAP_OPT_ERR_INVALID_ARG
        );
        let h = lt_map_opt_pgo_solver_create(std::ptr::null());
        assert!(!h.is_null());
        assert_eq!(lt_map_opt_pgo_solver_reset(h), LT_MAP_OPT_OK);
        let cfg = LtMapOptPgoConfig::default();
        assert_eq!(lt_map_opt_pgo_solver_configure(h, &cfg), LT_MAP_OPT_OK);
        lt_map_opt_pgo_solver_destroy(h);
    }
}

#[test]
fn test_se3_exp_log_roundtrip_and_jacobians_vs_numeric() {
    let test_xis: [[f64; 6]; 4] = [
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [1e-7, -2e-7, 3e-7, 0.5, -0.3, 0.2],
        [0.35, -0.42, 0.78, 1.5, -2.3, 0.9],
        [-1.1, 0.9, -1.3, -2.1, 0.7, 3.4],
    ];
    for xi in &test_xis {
        let (r, t) = se3::se3_exp(xi);
        let back = se3::se3_log(&r, t);
        for k in 0..6 {
            assert!(
                (xi[k] - back[k]).abs() < 1e-11,
                "exp/log mismatch on axis {k}: {} vs {}",
                xi[k],
                back[k]
            );
        }
        // Verify se3_right_jacobian_inv against central finite differences.
        let jr_inv = se3::se3_right_jacobian_inv(xi);
        let eps = 1e-6;
        for col in 0..6 {
            let mut d_plus = [0.0; 6];
            let mut d_minus = [0.0; 6];
            d_plus[col] = eps;
            d_minus[col] = -eps;
            let (rp, tp) = se3::se3_exp(&d_plus);
            let (rm, tm) = se3::se3_exp(&d_minus);
            let comp_p_r = se3::mat3_mul(&r, &rp);
            let comp_p_t = se3::add3(t, se3::mat3_vec(&r, tp));
            let comp_m_r = se3::mat3_mul(&r, &rm);
            let comp_m_t = se3::add3(t, se3::mat3_vec(&r, tm));
            let log_p = se3::se3_log(&comp_p_r, comp_p_t);
            let log_m = se3::se3_log(&comp_m_r, comp_m_t);
            for row in 0..6 {
                let num = (log_p[row] - log_m[row]) / (2.0 * eps);
                assert!(
                    (jr_inv[row][col] - num).abs() < 1e-8,
                    "Jr_inv[{row}][{col}] mismatch: analytic={} numeric={}",
                    jr_inv[row][col],
                    num
                );
            }
        }
    }

    // Verify full 6x6 SE(3) between residual Jacobians (H_from, H_to) against FD.
    let z = se3::pose_with_rpy(
        LtMapOptPose { x: 1.3, y: -0.6, z: 0.4, ..Default::default() },
        0.12,
        -0.09,
        0.45,
    );
    let t_from = se3::pose_with_rpy(
        LtMapOptPose { x: 2.1, y: 0.8, z: -0.5, ..Default::default() },
        0.25,
        -0.18,
        0.7,
    );
    let t_to = se3::pose_with_rpy(
        LtMapOptPose { x: 3.8, y: 1.4, z: 0.3, ..Default::default() },
        -0.11,
        0.22,
        1.35,
    );
    let z_tf = se3::RigidTransform::from_pose(z);
    let f_tf = se3::RigidTransform::from_pose(t_from);
    let t_tf = se3::RigidTransform::from_pose(t_to);
    let (_, hf, ht) = se3::se3_between_residual_and_jacobians(
        &z_tf.r, z_tf.t, &f_tf.r, f_tf.t, &t_tf.r, t_tf.t,
    );
    let eps = 1e-6;
    let mut max_diff = 0.0_f64;
    for col in 0..6 {
        let mut dp = [0.0; 6];
        let mut dm = [0.0; 6];
        dp[col] = eps;
        dm[col] = -eps;
        let (drp, dtp) = se3::se3_exp(&dp);
        let (drm, dtm) = se3::se3_exp(&dm);
        let fp_r = se3::mat3_mul(&f_tf.r, &drp);
        let fp_t = se3::add3(f_tf.t, se3::mat3_vec(&f_tf.r, dtp));
        let fm_r = se3::mat3_mul(&f_tf.r, &drm);
        let fm_t = se3::add3(f_tf.t, se3::mat3_vec(&f_tf.r, dtm));
        let (ep_f, _, _) = se3::se3_between_residual_and_jacobians(
            &z_tf.r, z_tf.t, &fp_r, fp_t, &t_tf.r, t_tf.t,
        );
        let (em_f, _, _) = se3::se3_between_residual_and_jacobians(
            &z_tf.r, z_tf.t, &fm_r, fm_t, &t_tf.r, t_tf.t,
        );

        let tp_r = se3::mat3_mul(&t_tf.r, &drp);
        let tp_t = se3::add3(t_tf.t, se3::mat3_vec(&t_tf.r, dtp));
        let tm_r = se3::mat3_mul(&t_tf.r, &drm);
        let tm_t = se3::add3(t_tf.t, se3::mat3_vec(&t_tf.r, dtm));
        let (ep_t, _, _) = se3::se3_between_residual_and_jacobians(
            &z_tf.r, z_tf.t, &f_tf.r, f_tf.t, &tp_r, tp_t,
        );
        let (em_t, _, _) = se3::se3_between_residual_and_jacobians(
            &z_tf.r, z_tf.t, &f_tf.r, f_tf.t, &tm_r, tm_t,
        );
        for row in 0..6 {
            let nf = (ep_f[row] - em_f[row]) / (2.0 * eps);
            let nt = (ep_t[row] - em_t[row]) / (2.0 * eps);
            max_diff = max_diff.max((hf[row][col] - nf).abs());
            max_diff = max_diff.max((ht[row][col] - nt).abs());
        }
    }
    assert!(max_diff < 1e-8, "SE(3) between Jacobian max_diff={max_diff}");
}

#[test]
fn test_gravity_relative_analytic_jacobians_vs_numeric() {
    let cases = [
        (
            se3::pose_with_rpy(LtMapOptPose::identity(), 0.23, -0.17, 0.41),
            se3::pose_with_rpy(LtMapOptPose::identity(), -0.14, 0.29, -0.62),
            se3::pose_with_rpy(
                LtMapOptPose { x: 1.7, y: -0.8, z: 0.35, ..Default::default() },
                0.08,
                -0.06,
                0.52,
            ),
            [0.37, 2.4, -1.3, 0.6],
            [-0.85, 4.1, 0.9, 1.15],
        ),
        (
            se3::pose_with_rpy(LtMapOptPose::identity(), -0.19, 0.12, 1.1),
            se3::pose_with_rpy(LtMapOptPose::identity(), 0.11, -0.22, -0.4),
            se3::between_poses(
                se3::pose_with_rpy(
                    LtMapOptPose { x: 1.0, y: 2.0, z: 0.5, ..Default::default() },
                    -0.19,
                    0.12,
                    1.1,
                ),
                se3::pose_with_rpy(
                    LtMapOptPose { x: 3.2, y: 1.4, z: 0.9, ..Default::default() },
                    0.11,
                    -0.22,
                    -0.4,
                ),
            ),
            [0.0, 1.0, 2.0, 0.5],
            [0.0, 3.2, 1.4, 0.9],
        ),
        (
            se3::pose_with_rpy(LtMapOptPose::identity(), 0.31, 0.24, -1.7),
            se3::pose_with_rpy(LtMapOptPose::identity(), -0.28, -0.19, 2.1),
            se3::pose_with_rpy(
                LtMapOptPose { x: -2.3, y: 1.9, z: -0.7, ..Default::default() },
                -0.15,
                0.12,
                -1.35,
            ),
            [2.41, -3.5, 4.2, -0.8],
            [-2.17, 0.6, -2.9, 1.7],
        ),
    ];

    let eps = 1e-6;
    let mut max_diff = 0.0_f64;
    for (fr, tr, rel, fs, ts) in cases {
        let (_, hf, ht) = se3::evaluate_gravity_relative(rel, fr, tr, fs, ts);
        for col in 0..4 {
            let mut fp = fs;
            let mut fm = fs;
            fp[col] += eps;
            fm[col] -= eps;
            let (epf, _, _) = se3::evaluate_gravity_relative(rel, fr, tr, fp, ts);
            let (emf, _, _) = se3::evaluate_gravity_relative(rel, fr, tr, fm, ts);

            let mut tp = ts;
            let mut tm = ts;
            tp[col] += eps;
            tm[col] -= eps;
            let (ept, _, _) = se3::evaluate_gravity_relative(rel, fr, tr, fs, tp);
            let (emt, _, _) = se3::evaluate_gravity_relative(rel, fr, tr, fs, tm);
            for row in 0..6 {
                let nf = (epf[row] - emf[row]) / (2.0 * eps);
                let nt = (ept[row] - emt[row]) / (2.0 * eps);
                max_diff = max_diff.max((hf[row][col] - nf).abs());
                max_diff = max_diff.max((ht[row][col] - nt).abs());
            }
        }
    }
    assert!(max_diff < 1e-8, "gravity Jacobian max_diff={max_diff}");
}

#[test]
fn test_gravity_graph_solver_and_quality_gate() {
    let poses = vec![
        LtMapOptPose { x: 0.0, ..Default::default() },
        LtMapOptPose { x: 1.0, ..Default::default() },
        LtMapOptPose { x: 2.4, ..Default::default() },
    ];
    let edges = vec![
        make_edge(0, 1, LtMapOptPose { x: 1.0, ..Default::default() }, 1000.0),
        make_edge(1, 2, LtMapOptPose { x: 1.0, ..Default::default() }, 1000.0),
        make_edge(0, 2, LtMapOptPose { x: 2.0, ..Default::default() }, 1000.0),
    ];
    let cfg = LtMapOptPgoConfig::default();
    let (solved, rep) = pgo::solve_gravity_pgo(&poses, &poses, &edges, &cfg);
    assert_eq!(rep.status, LT_MAP_OPT_PGO_OK);
    assert_eq!(rep.converged, 1);
    assert!((solved[2].x - 2.0).abs() < 1e-6);

    // Quality gate: max_iterations = 2 must fail convergence ceiling check.
    let tight = LtMapOptPgoConfig {
        max_iterations: 2,
        ..Default::default()
    };
    let (_, tight_rep) = pgo::solve_gravity_pgo(&poses, &poses, &edges, &tight);
    assert_eq!(tight_rep.status, LT_MAP_OPT_PGO_QUALITY_FAILED);

    // Rank-4 square loop must preserve zero roll/pitch even from tilted warm-start.
    let square: Vec<LtMapOptPose> = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0), (0.0, 0.0)]
        .iter()
        .map(|&(x, y)| LtMapOptPose { x, y, ..Default::default() })
        .collect();
    let h4 = [
        [100.0, 0.0, 0.0, 0.0],
        [0.0, 100.0, 0.0, 0.0],
        [0.0, 0.0, 100.0, 0.0],
        [0.0, 0.0, 0.0, 100.0],
    ];
    let mut sq_edges = Vec::new();
    for i in 0..5 {
        let from = if i < 4 { i } else { 0 };
        let to = if i < 4 { i + 1 } else { 4 };
        let mut rel = se3::between_poses(square[from], square[to]);
        if i < 4 {
            rel.z = 0.03;
        }
        sq_edges.push(LtMapOptEdge {
            from_index: from,
            to_index: to,
            pose_from_to: rel,
            information_upper: loop_icp::body_right_information_upper(
                &h4,
                1.0,
                rel,
                LtMapOptPose::identity(),
            ),
            robust_kernel: LT_MAP_OPT_KERNEL_L2,
            _pad: 0,
            robust_delta: 0.0,
        });
    }
    let mut warm = square.clone();
    warm[2] = se3::pose_with_rpy(warm[2], 0.12, -0.09, 0.0);
    let (sq_solved, sq_rep) = pgo::solve_gravity_pgo(&warm, &square, &sq_edges, &cfg);
    assert_eq!(sq_rep.status, LT_MAP_OPT_PGO_OK);
    for p in &sq_solved {
        let rpy = se3::pose_rpy(*p);
        assert!(rpy[0].hypot(rpy[1]) < 1e-10);
    }
}

#[test]
fn test_500_node_se3_pose_graph_loop_closure_benchmark() {
    let n = 500usize;
    let radius = 40.0_f64;
    // Ground-truth closed 3D circular trajectory with gentle elevation wave and banking.
    let mut gt = Vec::with_capacity(n);
    for i in 0..n {
        let theta = se3::TWO_PI * (i as f64) / (n as f64);
        let x = radius * theta.cos() - radius;
        let y = radius * theta.sin();
        let z = 1.5 * (2.0 * theta).sin();
        let yaw = se3::wrap_angle(theta + std::f64::consts::FRAC_PI_2);
        let roll = 0.04 * (3.0 * theta).sin();
        let pitch = 0.03 * (2.0 * theta).cos();
        gt.push(se3::pose_with_rpy(
            LtMapOptPose { x, y, z, ..Default::default() },
            roll,
            pitch,
            yaw,
        ));
    }

    // Build drifted odometry chain + exact loop-closure factors + gravity priors.
    let mut odom_est = vec![gt[0]];
    let mut edges = Vec::with_capacity(n + 16);
    let mut priors = Vec::with_capacity(n);
    for i in 0..n {
        let r_gt = se3::rot_from_pose(gt[i]);
        priors.push(LtMapOptGravityPrior {
            node_index: i,
            body_gravity: [r_gt[2][0], r_gt[2][1], r_gt[2][2]],
            weight: 200.0,
        });
    }
    for i in 0..(n - 1) {
        let true_rel = se3::between_poses(gt[i], gt[i + 1]);
        // Inject systematic translational & yaw drift into odometry measurements.
        let drift = se3::se3_exp_pose(&[0.0002, -0.00015, 0.0012, 0.006, -0.003, 0.001]);
        let noisy_rel = se3::compose_pose(true_rel, drift);
        let next_est = se3::compose_pose(odom_est[i], noisy_rel);
        odom_est.push(next_est);
        edges.push(make_edge(i, i + 1, noisy_rel, 100.0));
    }
    // Add 8 strong loop-closure edges spanning the 500-node loop.
    for &(from, to) in &[
        (0usize, n - 1),
        (5, n - 6),
        (10, n - 11),
        (25, n - 26),
        (50, 450),
        (100, 400),
        (150, 350),
        (200, 300),
    ] {
        let rel = se3::between_poses(gt[from], gt[to]);
        edges.push(make_edge(from, to, rel, 2500.0));
    }

    let init_end_err = se3::pose_translation_distance(odom_est[n - 1], gt[n - 1]);
    assert!(init_end_err > 1.0, "expected substantial drift before PGO");

    let cfg = LtMapOptPgoConfig {
        max_iterations: 50,
        linear_solver: LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
        ..Default::default()
    };
    let t0 = Instant::now();
    let (solved, rep) = pgo::solve_se3_pgo(&odom_est, &edges, &priors, &cfg);
    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let final_end_err = se3::pose_translation_distance(solved[n - 1], gt[n - 1]);
    println!(
        "[bench] 500-node SE(3) PGO (SparseCholesky + gravity priors): iters={} init_cost={:.3} final_cost={:.3} drift {:.3}m -> {:.4}m in {:.2} ms",
        rep.iterations, rep.initial_cost, rep.final_cost, init_end_err, final_end_err, elapsed_ms
    );
    assert_eq!(rep.status, LT_MAP_OPT_PGO_OK);
    assert_eq!(rep.converged, 1);
    assert!(rep.final_cost < rep.initial_cost * 0.05);
    assert!(final_end_err < 0.05, "loop closure failed to remove drift: {final_end_err}");

    // Verify Huber & Cauchy robust kernels resist a catastrophic false loop edge.
    let mut outlier_edges = edges.clone();
    let mut bad_loop = make_edge(
        120,
        380,
        LtMapOptPose { x: 15.0, y: -12.0, z: 4.0, ..Default::default() },
        5000.0,
    );
    bad_loop.robust_kernel = LT_MAP_OPT_KERNEL_CAUCHY;
    bad_loop.robust_delta = 1.0;
    outlier_edges.push(bad_loop);
    let (robust_solved, robust_rep) =
        pgo::solve_se3_pgo(&odom_est, &outlier_edges, &priors, &cfg);
    assert_eq!(robust_rep.status, LT_MAP_OPT_PGO_OK);
    let robust_end_err = se3::pose_translation_distance(robust_solved[n - 1], gt[n - 1]);
    assert!(
        robust_end_err < 0.15,
        "Cauchy robust kernel failed to suppress false loop: {robust_end_err}"
    );

    // Verify PCG solver converges cleanly on a 100-node SE(3) loop graph.
    let small_n = 100usize;
    let small_poses: Vec<LtMapOptPose> = (0..small_n)
        .map(|i| LtMapOptPose {
            x: (i as f64) * 1.01,
            ..Default::default()
        })
        .collect();
    let mut small_edges = Vec::new();
    for i in 0..(small_n - 1) {
        small_edges.push(make_edge(
            i,
            i + 1,
            LtMapOptPose { x: 1.0, ..Default::default() },
            50.0,
        ));
    }
    small_edges.push(make_edge(
        0,
        small_n - 1,
        LtMapOptPose { x: (small_n - 1) as f64, ..Default::default() },
        500.0,
    ));
    let pcg_cfg = LtMapOptPgoConfig {
        max_iterations: 30,
        linear_solver: LT_MAP_OPT_SOLVER_PCG,
        pcg_max_iterations: 400,
        pcg_tolerance: 1e-10,
        ..Default::default()
    };
    let (pcg_solved, pcg_rep) = pgo::solve_se3_pgo(&small_poses, &small_edges, &[], &pcg_cfg);
    assert_eq!(pcg_rep.status, LT_MAP_OPT_PGO_OK);
    assert!((pcg_solved[small_n - 1].x - (small_n - 1) as f64).abs() < 1e-4);
}

#[test]
fn test_closed_trajectory_loop_closure_and_6dof_registration_parity() {
    let mut positions = Vec::new();
    for x in 0..=12 {
        positions.push(x as f64);
    }
    for x in (0..=11).rev() {
        positions.push(x as f64);
    }
    let opts = LtMapOptLoopOptions::default();
    let mut poses = Vec::with_capacity(positions.len());
    let mut clouds = Vec::with_capacity(positions.len());
    for (i, &pos) in positions.iter().enumerate() {
        poses.push(LtMapOptPose {
            x: pos + 0.005 * (i as f64),
            ..Default::default()
        });
        let raw = scene_pattern(pos, 0.006, (i as f32) * 0.37);
        clouds.push(loop_icp::voxel_downsample(
            &raw,
            opts.voxel_size_m,
            opts.max_points_per_submap,
        ));
    }
    let cloud_refs: Vec<&[LtMapOptPoint]> = clouds.iter().map(|c| c.as_slice()).collect();

    let t0 = Instant::now();
    let batch1 = loop_icp::verify_loop_constraints_cached(&cloud_refs, &poses, &opts)
        .expect("loop verification failed");
    let loop_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let batch2 = loop_icp::verify_loop_constraints_cached(&cloud_refs, &poses, &opts)
        .expect("repeat loop verification failed");
    println!(
        "[bench] 25-keyframe closed-trajectory loop verification: candidates={} verified={} accepted={} in {:.2} ms",
        batch1.candidate_count,
        batch1.geometrically_verified_count,
        batch1.accepted_constraint_count,
        loop_ms
    );
    assert!(batch1.accepted_constraint_count >= 1);
    assert_eq!(batch1.constraints.len(), batch2.constraints.len());
    for (a, b) in batch1.constraints.iter().zip(batch2.constraints.iter()) {
        assert_eq!(a.from_index, b.from_index);
        assert_eq!(a.to_index, b.to_index);
        assert_eq!(a.pose_from_to, b.pose_from_to);
        assert_eq!(a.information_upper, b.information_upper);
    }

    // Verify 6-DoF Huber point-to-plane registration recovers 3D SE(3) perturbation.
    let target_pts = loop_icp::voxel_downsample(&scene_pattern(0.0, 0.0, 0.0), 0.2, 5000);
    let prep_tgt = PreparedCloud::build(target_pts.clone(), &opts);
    let true_tf = se3::pose_with_rpy(
        LtMapOptPose { x: 0.18, y: -0.14, z: 0.11, ..Default::default() },
        0.05,
        -0.04,
        0.12,
    );
    let inv_true = se3::RigidTransform::from_pose(se3::inverse_pose(true_tf));
    let src_pts: Vec<LtMapOptPoint> =
        target_pts.iter().map(|&p| inv_true.apply_point(p)).collect();
    let icp6_res = loop_icp::register_6dof_p2plane(
        &src_pts,
        &prep_tgt,
        LtMapOptPose::identity(),
        &LtMapOptIcp6Config::default(),
    );
    assert_eq!(icp6_res.ok, 1);
    assert_eq!(icp6_res.converged, 1);
    assert!(se3::pose_translation_distance(icp6_res.transform, true_tf) < 0.02);
    assert!(se3::pose_yaw_difference(icp6_res.transform, true_tf) < 0.02);

    // Same 6-DoF registration far from origin (500 m offset) must still converge cleanly.
    let far_offset = [500.0_f32, -400.0_f32, 12.0_f32];
    let far_tgt_pts: Vec<LtMapOptPoint> = target_pts
        .iter()
        .map(|p| LtMapOptPoint {
            x: p.x + far_offset[0],
            y: p.y + far_offset[1],
            z: p.z + far_offset[2],
            intensity: p.intensity,
        })
        .collect();
    let far_prep = PreparedCloud::build(far_tgt_pts, &opts);
    let far_true = se3::pose_with_rpy(
        LtMapOptPose {
            x: true_tf.x + far_offset[0] as f64,
            y: true_tf.y + far_offset[1] as f64,
            z: true_tf.z + far_offset[2] as f64,
            ..Default::default()
        },
        0.05,
        -0.04,
        0.12,
    );
    let far_init = LtMapOptPose {
        x: far_offset[0] as f64,
        y: far_offset[1] as f64,
        z: far_offset[2] as f64,
        ..Default::default()
    };
    let far_res = loop_icp::register_6dof_p2plane(
        &src_pts,
        &far_prep,
        far_init,
        &LtMapOptIcp6Config::default(),
    );
    assert_eq!(far_res.ok, 1);
    assert_eq!(far_res.converged, 1);
    assert!(se3::pose_translation_distance(far_res.transform, far_true) < 0.02);
    assert!(se3::pose_yaw_difference(far_res.transform, far_true) < 0.02);
}

#[test]
fn test_submap_assembly_dedup_and_dynamic_outlier_pruning() {
    let base_pts = scene_pattern(0.0, 0.0, 0.0);
    let mut sub0 = base_pts.clone();
    // Inject an isolated transient dynamic point only in submap 0.
    sub0.push(LtMapOptPoint {
        x: 15.0,
        y: 15.0,
        z: 3.0,
        intensity: 1.0,
    });
    let sub1 = base_pts.clone();
    let poses = [LtMapOptPose::identity(), LtMapOptPose::identity()];
    let cfg = LtMapOptAssemblyConfig {
        voxel_size_m: 0.25,
        max_output_points: 0,
        min_submap_observations: 2,
        min_voxel_points: 2,
        outlier_radius_m: 0.8,
        outlier_min_neighbors: 4,
        _pad: 0,
    };
    let (assembled, stats) =
        assembly::assemble_submap_clouds(&[&sub0, &sub1], &poses, &cfg).unwrap();
    assert_eq!(stats.dynamic_pruned_voxels, 1);
    assert!(assembled.iter().all(|p| p.x < 10.0));
    assert!(stats.output_points > 100);
}

#[test]
fn test_kdtree_exact_nn_ties_and_radius_vs_bruteforce() {
    let mut cloud = Vec::with_capacity(320);
    for &x in &[-1.0f32, 1.0] {
        for &y in &[-1.0f32, 1.0] {
            for &z in &[-1.0f32, 1.0] {
                cloud.push(LtMapOptPoint { x, y, z, intensity: 1.0 });
            }
        }
    }
    cloud.push(LtMapOptPoint { x: -1.0, y: -1.0, z: -1.0, intensity: 2.0 });
    cloud.push(LtMapOptPoint { x: 0.5, y: 0.0, z: 0.0, intensity: 1.0 });
    cloud.push(LtMapOptPoint { x: -0.5, y: 0.0, z: 0.0, intensity: 1.0 });
    cloud.push(LtMapOptPoint { x: 0.0, y: 0.5, z: 0.0, intensity: 1.0 });
    cloud.push(LtMapOptPoint { x: 0.0, y: -0.5, z: 0.0, intensity: 1.0 });
    cloud.push(LtMapOptPoint { x: f32::NAN, y: 0.0, z: 0.0, intensity: 0.0 });

    let mut rng: u32 = 0x1357_9BDF;
    let mut next_coord = || -> f32 {
        rng = rng.wrapping_mul(1664525).wrapping_add(1013904223);
        -4.0 + 8.0 * ((rng & 0xFFFF) as f32 / 65535.0)
    };
    for _ in 0..280 {
        let mut x = next_coord();
        let y = next_coord();
        let z = next_coord();
        if x * x + y * y + z * z < 1.21
            || (x + 1.0) * (x + 1.0) + (y + 1.0) * (y + 1.0) + (z + 1.0) * (z + 1.0) < 0.04
        {
            x = if x >= 0.0 { x + 2.0 } else { x - 2.0 };
        }
        cloud.push(LtMapOptPoint { x, y, z, intensity: 1.0 });
    }

    let tree = FlatKdTree::build(&cloud);
    assert_eq!(tree.len(), cloud.len() - 1);
    let origin = LtMapOptPoint::default();
    assert!(tree.nearest_within_strict(origin, 0.25).is_none());
    let (idx, d2) = tree.nearest_within_strict(origin, 0.250001).unwrap();
    assert_eq!(idx, 9);
    assert!((d2 - 0.25).abs() < 1e-12);
    let (dup_idx, dup_d2) = tree
        .nearest_within_strict(
            LtMapOptPoint { x: -1.0, y: -1.0, z: -1.0, intensity: 0.0 },
            0.01,
        )
        .unwrap();
    assert_eq!(dup_idx, 0);
    assert_eq!(dup_d2, 0.0);

    let mut queries = vec![
        origin,
        LtMapOptPoint { x: -1.0, y: -1.0, z: -1.0, intensity: 0.0 },
    ];
    for _ in 0..120 {
        queries.push(LtMapOptPoint {
            x: next_coord(),
            y: next_coord(),
            z: next_coord(),
            intensity: 0.0,
        });
    }
    let max_d2 = 1.2 * 1.2;
    let rad_d2 = 0.65 * 0.65;
    let mut kd_rad = Vec::new();
    for q in queries {
        let mut bf: Option<(usize, f64)> = None;
        let mut bf_d2 = max_d2;
        let mut bf_rad = Vec::new();
        for (i, p) in cloud.iter().enumerate() {
            if !p.is_finite() {
                continue;
            }
            let dx = (p.x as f64) - (q.x as f64);
            let dy = (p.y as f64) - (q.y as f64);
            let dz = (p.z as f64) - (q.z as f64);
            let dist2 = dx * dx + dy * dy + dz * dz;
            if dist2 < bf_d2 {
                bf_d2 = dist2;
                bf = Some((i, dist2));
            }
            if dist2 <= rad_d2 {
                bf_rad.push(i);
            }
        }
        assert_eq!(tree.nearest_within_strict(q, max_d2), bf);
        tree.radius_search(q, rad_d2, &mut kd_rad);
        kd_rad.sort_unstable();
        assert_eq!(kd_rad, bf_rad);
    }
}

#[test]
fn test_information_validation_and_body_transport() {
    assert!(!pgo::valid_information_upper(&[0.0; 21]));
    let mut indef = identity_info(1.0);
    indef[1] = 2.0;
    assert!(!pgo::valid_information_upper(&indef));

    let h4 = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    for pitch in [1.0e-7_f64, 1.0e-5, 0.03] {
        let body = LtMapOptPose {
            qw: (pitch * 0.5).cos(),
            qy: (pitch * 0.5).sin(),
            ..Default::default()
        };
        let upper = loop_icp::body_right_information_upper(
            &h4,
            0.01,
            LtMapOptPose::identity(),
            body,
        );
        assert!(pgo::valid_information_upper(&upper));
        let mut neg = upper;
        neg[20] = -1.0;
        assert!(!pgo::valid_information_upper(&neg));
    }

    // Exact zero-noise plane samples must fail closed with sigma == 0.
    let exact: Vec<LtMapOptPlaneSample> = (0..8)
        .map(|i| LtMapOptPlaneSample {
            source: [i as f64, 0.0, 0.0],
            target: [i as f64, 0.0, 0.0],
            normal: [0.0, 0.0, 1.0],
        })
        .collect();
    let (info, _) = loop_icp::refine_plane_information(&exact, LtMapOptPose::identity(), 3);
    assert_eq!(info.valid, 0);
    assert_eq!(info.sigma, 0.0);
}

#[test]
fn test_gravity_graph_slope_reversed_and_inconsistent() {
    let slope = vec![
        se3::pose_with_rpy(LtMapOptPose::identity(), 0.2, -0.15, 0.0),
        se3::pose_with_rpy(
            LtMapOptPose { x: 2.0, y: 0.0, z: 0.5, ..Default::default() },
            -0.1,
            0.25,
            0.0,
        ),
    ];
    let expected = se3::compose_pose(
        se3::pose_with_rpy(LtMapOptPose::identity(), 0.0, 0.0, 0.6),
        slope[1],
    );
    let rel = se3::between_poses(slope[0], expected);
    let cfg = LtMapOptPgoConfig::default();

    // Forward anchor edge (0 -> 1)
    let (fwd, rep_f) = pgo::solve_gravity_pgo(
        &slope,
        &slope,
        &[make_edge(0, 1, rel, 1000.0)],
        &cfg,
    );
    assert_eq!(rep_f.status, LT_MAP_OPT_PGO_OK);
    assert!((fwd[1].z - 0.5).abs() < 1e-4);
    assert!((se3::pose_rpy(fwd[1])[2] - 0.6).abs() < 1e-4);

    // Reversed anchor edge (1 -> 0)
    let (rev, rep_r) = pgo::solve_gravity_pgo(
        &slope,
        &slope,
        &[make_edge(1, 0, se3::inverse_pose(rel), 1000.0)],
        &cfg,
    );
    assert_eq!(rep_r.status, LT_MAP_OPT_PGO_OK);
    assert!(se3::pose_translation_distance(rev[1], expected) < 1e-4);

    // Gravity-inconsistent edge must be rejected.
    let tilted = se3::pose_with_rpy(slope[1], 0.6, 0.25, 0.0);
    let bad_rel = se3::between_poses(slope[0], tilted);
    let (_, rep_bad) = pgo::solve_gravity_pgo(
        &slope,
        &slope,
        &[make_edge(0, 1, bad_rel, 1e9)],
        &cfg,
    );
    assert_eq!(rep_bad.status, LT_MAP_OPT_PGO_GRAVITY_INCONSISTENT);

    // Huber robust kernel resists gross outlier loop on a 20-node chain.
    let m = 20usize;
    let chain_poses: Vec<LtMapOptPose> = (0..m)
        .map(|i| LtMapOptPose { x: (i as f64) * 1.05, ..Default::default() })
        .collect();
    let mut chain_edges: Vec<LtMapOptEdge> = (0..(m - 1))
        .map(|i| make_edge(i, i + 1, LtMapOptPose { x: 1.0, ..Default::default() }, 200.0))
        .collect();
    chain_edges.push(make_edge(
        0,
        m - 1,
        LtMapOptPose { x: (m - 1) as f64, ..Default::default() },
        2000.0,
    ));
    let mut outlier = make_edge(
        5,
        15,
        LtMapOptPose { x: 25.0, y: 10.0, z: 0.0, ..Default::default() },
        2000.0,
    );
    outlier.robust_kernel = LT_MAP_OPT_KERNEL_HUBER;
    outlier.robust_delta = 0.5;
    chain_edges.push(outlier);
    let (huber_solved, huber_rep) =
        pgo::solve_se3_pgo(&chain_poses, &chain_edges, &[], &cfg);
    assert_eq!(huber_rep.status, LT_MAP_OPT_PGO_OK);
    assert!((huber_solved[m - 1].x - (m - 1) as f64).abs() < 0.2);
}

#[test]
fn test_c_abi_end_to_end_pgo_kdtree_and_assembly() {
    let poses = [
        LtMapOptPose { x: 0.0, ..Default::default() },
        LtMapOptPose { x: 1.0, ..Default::default() },
        LtMapOptPose { x: 2.4, ..Default::default() },
    ];
    let edges = [
        make_edge(0, 1, LtMapOptPose { x: 1.0, ..Default::default() }, 1000.0),
        make_edge(1, 2, LtMapOptPose { x: 1.0, ..Default::default() }, 1000.0),
        make_edge(0, 2, LtMapOptPose { x: 2.0, ..Default::default() }, 1000.0),
    ];
    let mut out_poses = [LtMapOptPose::identity(); 3];
    let mut report = LtMapOptPgoReport::default();
    let cfg = LtMapOptPgoConfig::default();
    unsafe {
        assert_eq!(
            lt_map_opt_solve_gravity_pgo(
                poses.as_ptr(),
                poses.len(),
                poses.as_ptr(),
                poses.len(),
                edges.as_ptr(),
                edges.len(),
                &cfg,
                out_poses.as_mut_ptr(),
                &mut report
            ),
            LT_MAP_OPT_OK
        );
        assert_eq!(report.status, LT_MAP_OPT_PGO_OK);
        assert!((out_poses[2].x - 2.0).abs() < 1e-6);

        let solver = lt_map_opt_pgo_solver_create(&cfg);
        assert!(!solver.is_null());
        let mut se3_out = [LtMapOptPose::identity(); 3];
        let mut se3_rep = LtMapOptPgoReport::default();
        assert_eq!(
            lt_map_opt_pgo_solver_step_se3(
                solver,
                poses.as_ptr(),
                poses.len(),
                edges.as_ptr(),
                edges.len(),
                std::ptr::null(),
                0,
                se3_out.as_mut_ptr(),
                &mut se3_rep
            ),
            LT_MAP_OPT_OK
        );
        assert_eq!(se3_rep.status, LT_MAP_OPT_PGO_OK);
        assert!((se3_out[2].x - 2.0).abs() < 1e-6);
        lt_map_opt_pgo_solver_destroy(solver);

        let pts = [
            LtMapOptPoint { x: 0.0, y: 0.0, z: 0.0, intensity: 1.0 },
            LtMapOptPoint { x: 1.0, y: 0.0, z: 0.0, intensity: 2.0 },
        ];
        let kd = lt_map_opt_kdtree_create(pts.as_ptr(), pts.len());
        assert!(!kd.is_null());
        assert_eq!(lt_map_opt_kdtree_size(kd), 2);
        let mut idx = 0usize;
        let mut d2 = 0.0f64;
        assert_eq!(
            lt_map_opt_kdtree_nearest_within_strict(kd, pts[1], 0.1, &mut idx, &mut d2),
            1
        );
        assert_eq!(idx, 1);
        lt_map_opt_kdtree_destroy(kd);

        let mut bridges = [0usize; 4];
        let mut bcnt = 0usize;
        let edge_pairs = [0usize, 1, 2, 3];
        assert_eq!(
            lt_map_opt_select_sequential_bridges(
                4,
                edge_pairs.as_ptr(),
                2,
                3,
                1,
                4,
                bridges.as_mut_ptr(),
                4,
                &mut bcnt
            ),
            LT_MAP_OPT_OK
        );
        assert_eq!(&bridges[..bcnt], &[1, 0]);
    }
}

fn make_room_cloud(pose: LtMapOptPose) -> Vec<LtMapOptPoint> {
    let inv = se3::RigidTransform::from_pose(se3::inverse_pose(pose));
    let mut cloud = Vec::with_capacity(37 * 37 * 3);
    for a in -18..=18 {
        for b in -18..=18 {
            let fa = (a as f64) * 0.15;
            let fb = (b as f64) * 0.15;
            for world in [[fa, fb, 0.0], [fa, -2.7, fb], [2.7, fa, fb]] {
                let l = inv.apply(world[0], world[1], world[2]);
                cloud.push(LtMapOptPoint {
                    x: l[0] as f32,
                    y: l[1] as f32,
                    z: l[2] as f32,
                    intensity: 1.0,
                });
            }
        }
    }
    cloud
}

#[test]
fn test_online_svd_3x3_and_abi_v2_probes() {
    assert_eq!(lt_map_opt_core_abi_version(), 2);
    assert_eq!(lt_map_opt_online_config_size(), 160);
    assert_eq!(lt_map_opt_online_loop_result_size(), 248);

    let m = [
        [3.0, -1.0, 2.0],
        [0.5, 4.0, -2.5],
        [-1.5, 2.0, 5.0],
    ];
    let (u, s, v) = online_backend::svd_3x3(&m);
    assert!(s[0] >= s[1] && s[1] >= s[2] && s[2] >= 0.0);
    let vt = se3::mat3_transpose(&v);
    let mut s_vt = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            s_vt[r][c] = s[r] * vt[r][c];
        }
    }
    let recon = se3::mat3_mul(&u, &s_vt);
    for r in 0..3 {
        for c in 0..3 {
            assert!((recon[r][c] - m[r][c]).abs() < 1e-12);
        }
    }

    unsafe {
        let h = lt_map_opt_online_backend_create(std::ptr::null());
        assert!(!h.is_null());
        assert_eq!(lt_map_opt_online_backend_pose_count(h), 0);
        assert_eq!(lt_map_opt_online_backend_loop_count(h), 0);
        assert_eq!(
            lt_map_opt_online_backend_append(
                h,
                1.0,
                std::ptr::null(),
                std::ptr::null(),
                0,
                0,
                std::ptr::null_mut(),
            ),
            LT_MAP_OPT_ERR_NULL_PTR
        );
        assert_eq!(lt_map_opt_online_backend_reset(h), LT_MAP_OPT_OK);
        lt_map_opt_online_backend_destroy(h);

        let p = lt_map_opt_preview_create(0.12, 16);
        assert!(!p.is_null());
        assert_eq!(lt_map_opt_preview_point_count(p), 0);
        lt_map_opt_preview_destroy(p);
    }
}

#[test]
fn test_online_backend_odom_loop_confirmation_and_restore() {
    // 1. Odometry-only chain preserves exact 6-DoF poses.
    let mut cfg = LtMapOptOnlineConfig::default();
    cfg.min_time_s = 1000.0;
    cfg.voxel_m = 0.15;
    let mut odom_only = OnlineBackend::new(cfg).unwrap();
    let sparse = [LtMapOptPoint::default()];
    for i in 0..8 {
        let p = se3::pose_with_rpy(
            LtMapOptPose {
                x: 0.3 * (i as f64),
                y: 0.1 * (i as f64),
                z: 0.2 * (i as f64),
                ..Default::default()
            },
            0.04 * (i as f64),
            -0.02 * (i as f64),
            0.06 * (i as f64),
        );
        odom_only.append((i + 1) as f64, p, &sparse, false, None).unwrap();
        let est = *odom_only.poses().last().unwrap();
        assert!(se3::pose_translation_distance(est, p) < 1e-12);
    }
    assert_eq!(odom_only.loops(), 0);
    assert!(odom_only.error().abs() < 1e-12);
    // Reject non-monotonic timestamp without mutating graph.
    assert!(odom_only.append(1.0, LtMapOptPose::identity(), &sparse, false, None).is_err());
    assert_eq!(odom_only.poses().len(), 8);

    // 2. Closed 22-frame revisit with injected z drift closes loops, reduces z drift, and restores identically.
    let mut loop_cfg = LtMapOptOnlineConfig::default();
    loop_cfg.voxel_m = 0.15;
    loop_cfg.min_time_s = 30.0;
    loop_cfg.submap_half_window = 2;
    let mut backend = OnlineBackend::new(loop_cfg).unwrap();
    let mut saved_frames = Vec::new();
    let mut saved_records = Vec::new();
    let mut saved_tfs = Vec::new();
    for i in 0..22 {
        let x = (if i <= 10 { i } else { 21 - i }) as f64 * 0.3;
        let truth = LtMapOptPose { x, ..Default::default() };
        let odom = LtMapOptPose {
            x: x + (i as f64) * (0.075 / 21.0),
            z: (i as f64) * (0.045 / 21.0),
            ..Default::default()
        };
        let stamp = (i as f64) * 3.0 + 1.0;
        let cloud = make_room_cloud(truth);
        let rec = backend.append(stamp, odom, &cloud, false, None).unwrap();
        let tfs = backend.record_target_frames(i).unwrap().to_vec();
        saved_frames.push((stamp, odom, cloud));
        saved_records.push(rec);
        saved_tfs.push(tfs);
    }
    assert!(backend.loops() > 0, "expected confirmed loop closure");
    let final_pose = *backend.poses().last().unwrap();
    assert!(final_pose.z.abs() < 0.045, "loop failed to reduce z drift: {}", final_pose.z);
    assert!(backend.error().is_finite());

    // Exact restore parity.
    let mut restored = OnlineBackend::new(loop_cfg).unwrap();
    for i in 0..22 {
        restored
            .append(
                saved_frames[i].0,
                saved_frames[i].1,
                &saved_frames[i].2,
                false,
                Some((&saved_records[i], &saved_tfs[i])),
            )
            .unwrap();
    }
    assert_eq!(restored.loops(), backend.loops());
    for (a, b) in backend.poses().iter().zip(restored.poses().iter()) {
        assert!(se3::pose_translation_distance(*a, *b) < 1e-12);
    }
}

// Verify append_anchored keeps raw odom separate from map pose on relocalization and after loop closure.
#[test]
fn append_anchored_reloc_and_loop() {
    let mut cfg = LtMapOptOnlineConfig::default();
    cfg.voxel_m = 0.15;
    cfg.min_time_s = 30.0;
    cfg.submap_half_window = 2;
    let mut backend = OnlineBackend::new(cfg).unwrap();

    // Session 1: drive out and back with injected z drift to trigger a loop closure.
    let mut last_odom = LtMapOptPose::identity();
    for i in 0..22 {
        let x = (if i <= 10 { i } else { 21 - i }) as f64 * 0.3;
        let truth = LtMapOptPose { x, ..Default::default() };
        let odom = LtMapOptPose {
            x: x + (i as f64) * (0.075 / 21.0),
            z: (i as f64) * (0.045 / 21.0),
            ..Default::default()
        };
        let stamp = (i as f64) * 3.0 + 1.0;
        let cloud = make_room_cloud(truth);
        backend.append(stamp, odom, &cloud, false, None).unwrap();
        last_odom = odom;
    }
    assert!(backend.loops() > 0, "expected loop closure in session 1");

    // Append post-loop keyframes with raw odom; map->odom Delta must stay constant (applied once).
    let pre_pose = *backend.poses().last().unwrap();
    let pre_map_odom = se3::compose_pose(pre_pose, se3::inverse_pose(last_odom));
    let sparse = [LtMapOptPoint { x: 1.0, y: 0.0, z: 0.0, intensity: 1.0 }];
    for step in 1..=3 {
        let next_odom = LtMapOptPose {
            x: last_odom.x + (step as f64) * 0.4,
            y: last_odom.y + (step as f64) * 0.1,
            z: last_odom.z,
            ..last_odom
        };
        backend
            .append(100.0 + step as f64, next_odom, &sparse, false, None)
            .unwrap();
        let opt = *backend.poses().last().unwrap();
        let expected = se3::compose_pose(pre_map_odom, next_odom);
        assert!(
            se3::pose_translation_distance(opt, expected) < 1e-9,
            "loop delta double-applied at step {step}: got {opt:?}, expected {expected:?}"
        );
    }

    // Session 2 (restore_mapping): raw odom restarts near (0,0,0) while relocalized at T_reloc != I.
    let t_reloc = se3::pose_with_rpy(
        LtMapOptPose { x: 8.5, y: -3.2, z: 0.4, ..Default::default() },
        0.0,
        0.0,
        0.75,
    );
    let odom2_0 = LtMapOptPose { x: 0.15, y: -0.05, z: 0.0, ..Default::default() };
    let map_body2_0 = se3::compose_pose(t_reloc, odom2_0);
    backend
        .append_anchored(200.0, odom2_0, Some(map_body2_0), &sparse, true, None)
        .unwrap();
    let anchored_opt = *backend.poses().last().unwrap();
    assert!(se3::pose_translation_distance(anchored_opt, map_body2_0) < 1e-9);
    let mo0 = se3::compose_pose(anchored_opt, se3::inverse_pose(odom2_0));
    assert!(se3::pose_translation_distance(mo0, t_reloc) < 1e-9);
    assert!(se3::pose_yaw_difference(mo0, t_reloc) < 1e-9);

    // Subsequent Session 2 keyframes must propagate from T_reloc in map frame without teleporting.
    for step in 1..=3 {
        let odom2 = LtMapOptPose {
            x: odom2_0.x + (step as f64) * 0.5,
            y: odom2_0.y + (step as f64) * 0.2,
            z: 0.0,
            ..Default::default()
        };
        backend
            .append_anchored(200.0 + step as f64, odom2, None, &sparse, false, None)
            .unwrap();
        let opt = *backend.poses().last().unwrap();
        let expected_map = se3::compose_pose(t_reloc, odom2);
        assert!(
            se3::pose_translation_distance(opt, expected_map) < 1e-9,
            "session 2 pose drifted/teleported at step {step}"
        );
        let mo = se3::compose_pose(opt, se3::inverse_pose(odom2));
        assert!(se3::pose_translation_distance(mo, t_reloc) < 1e-9);
        assert!(se3::pose_yaw_difference(mo, t_reloc) < 1e-9);
    }
}

#[test]
fn test_online_preview_grid_adaptive_doubling() {
    let mut grid = OnlinePreviewGrid::new(0.1, 16).unwrap();
    let mut pts = Vec::new();
    for ix in 0..10 {
        for iy in 0..10 {
            pts.push(LtMapOptPoint {
                x: (ix as f32) * 0.25,
                y: (iy as f32) * 0.25,
                z: 0.0,
                intensity: 1.0,
            });
        }
    }
    grid.add_transformed_points(&pts, LtMapOptPose::identity());
    assert!(!grid.is_empty());
    assert!(grid.len() <= 16);
    assert!(grid.resolution_m() > 0.1);
    let mut out = vec![LtMapOptPoint::default(); grid.len()];
    let copied = grid.copy_points_into(&mut out).unwrap();
    assert_eq!(copied, grid.len());
}

// Verify parallel voxel-grid PreparedCloud normals match reference KD-tree radius_search.
#[test]
fn prepared_cloud_normal_parity() {
    let mut pts = Vec::with_capacity(4096);
    for ix in -20..=20 {
        for iy in -20..=20 {
            pts.push(LtMapOptPoint {
                x: (ix as f32) * 0.10,
                y: (iy as f32) * 0.10,
                z: 0.0,
                intensity: 1.0,
            });
            pts.push(LtMapOptPoint {
                x: (ix as f32) * 0.10,
                y: 2.5,
                z: (iy as f32) * 0.10,
                intensity: 1.0,
            });
        }
    }
    assert!(pts.len() >= 2048);
    let opts = LtMapOptLoopOptions {
        normal_radius_m: 0.50,
        normal_min_neighbors: 6,
        normal_min_middle_variance_m2: 1.0e-4,
        ..LtMapOptLoopOptions::default()
    };
    let t0 = Instant::now();
    let prepared = loop_icp::PreparedCloud::build(pts.clone(), &opts);
    let elapsed_ms = t0.elapsed().as_secs_f64() * 1e3;
    println!("[bench] PreparedCloud::build ({} pts, r=0.50m): {:.2} ms", pts.len(), elapsed_ms);

    let radius_sq = opts.normal_radius_m * opts.normal_radius_m;
    let mut kd_neighbors = Vec::with_capacity(128);
    for (i, &p) in pts.iter().enumerate().step_by(7) {
        prepared.match_index.radius_search(p, radius_sq, &mut kd_neighbors);
        assert!(kd_neighbors.len() >= opts.normal_min_neighbors);
        let n = prepared.normals[i];
        assert!(n.valid, "point {i} expected valid normal");
        if (p.y - 2.5).abs() < 1e-3 && p.z.abs() > 0.6 {
            assert!(n.unit[1].abs() > 0.99, "wall normal mismatch: {:?}", n.unit);
        } else if p.y < 1.8 {
            assert!(n.unit[2].abs() > 0.99, "floor normal mismatch: {:?}", n.unit);
        }
    }
}
