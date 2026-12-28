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
        pgo::solve_gravity_pgo(&chain_poses, &[], &chain_edges, &cfg);
    assert_eq!(huber_rep.status, LT_MAP_OPT_PGO_OK);
    assert!((huber_solved[m - 1].x - (m - 1) as f64).abs() < 0.2);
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
fn test_online_svd_3x3() {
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

#[test]
#[ignore]
fn bench_lane2_map_opt() {
    use std::hint::black_box;

    // 1. voxel_downsample on 200k points.
    let mut pts_200k = Vec::with_capacity(200_000);
    for i in 0..200_000 {
        let x = ((i % 400) as f32) * 0.08 - 16.0;
        let y = (((i / 400) % 400) as f32) * 0.08 - 16.0;
        let z = ((i % 17) as f32) * 0.12;
        pts_200k.push(LtMapOptPoint { x, y, z, intensity: 1.0 });
    }
    let t_vox = Instant::now();
    for _ in 0..5 {
        let ds = loop_icp::voxel_downsample(&pts_200k, 0.2, 100_000);
        black_box(ds.len());
    }
    let vox_ms = t_vox.elapsed().as_secs_f64() * 1e3 / 5.0;

    // 2. OnlinePreviewGrid add + copy_points_into on 80k points.
    let mut grid = OnlinePreviewGrid::new(0.25, 250_000).unwrap();
    let t_add = Instant::now();
    grid.add_transformed_points(&pts_200k[..80_000], LtMapOptPose::identity());
    let prev_add_ms = t_add.elapsed().as_secs_f64() * 1e3;
    let mut out_buf = vec![LtMapOptPoint::default(); grid.len()];
    let t_cp = Instant::now();
    for _ in 0..10 {
        let n = grid.copy_points_into(&mut out_buf).unwrap();
        black_box(n);
    }
    let prev_copy_ms = t_cp.elapsed().as_secs_f64() * 1e3 / 10.0;

    // 3. register_6dof_p2plane (10k source vs 40k target).
    let mut target = Vec::with_capacity(40_000);
    for ix in -50..50 {
        for iy in -50..50 {
            let x = ix as f32 * 0.15;
            let y = iy as f32 * 0.15;
            target.push(LtMapOptPoint { x, y, z: 0.0, intensity: 1.0 });
            target.push(LtMapOptPoint { x, y: -7.5, z: (iy + 50) as f32 * 0.08, intensity: 1.0 });
            target.push(LtMapOptPoint { x: 7.5, y, z: (ix + 50) as f32 * 0.08, intensity: 1.0 });
        }
    }
    let opts = LtMapOptLoopOptions {
        normal_radius_m: 0.50,
        normal_min_neighbors: 6,
        normal_min_middle_variance_m2: 1.0e-4,
        ..Default::default()
    };
    let prepared = loop_icp::PreparedCloud::build(target.clone(), &opts);
    let source: Vec<LtMapOptPoint> = target.iter().step_by(3).copied().collect();
    let init = LtMapOptPose { x: 0.12, y: -0.08, z: 0.05, ..Default::default() };
    let icp_cfg = loop_icp::LtMapOptIcp6Config {
        max_iterations: 15,
        max_correspondence_distance_m: 1.0,
        ..Default::default()
    };
    let t_icp = Instant::now();
    for _ in 0..5 {
        let res = loop_icp::register_6dof_p2plane(&source, &prepared, init, &icp_cfg);
        black_box(res.inliers);
    }
    let icp_ms = t_icp.elapsed().as_secs_f64() * 1e3 / 5.0;

    println!(
        "[LANE2_BENCH map_opt_core] voxel_ds_200k={vox_ms:.2}ms | preview_add_80k={prev_add_ms:.2}ms | preview_copy={prev_copy_ms:.2}ms | icp6_10k={icp_ms:.2}ms"
    );
}

// Analytic gravity-prior Jacobian matches central finite differences on SO(3) to <1e-8.
#[test]
fn gravity_prior_jacobian_fd() {
    let pose = se3::pose_with_rpy(LtMapOptPose::identity(), 0.14, -0.21, 0.65);
    let rot = se3::rot_from_pose(pose);
    let body_up = [0.08, -0.05, 0.9955];
    let n = se3::norm3(body_up);
    let body_up = se3::scale3(body_up, 1.0 / n);

    let (_, jac) = pgo::evaluate_gravity_prior(&rot, body_up);
    let eps = 1e-6;
    for col in 0..3 {
        let mut dp = [0.0; 3];
        let mut dm = [0.0; 3];
        dp[col] = eps;
        dm[col] = -eps;
        let rp = se3::mat3_mul(&rot, &se3::so3_exp(dp));
        let rm = se3::mat3_mul(&rot, &se3::so3_exp(dm));
        let (ep, _) = pgo::evaluate_gravity_prior(&rp, body_up);
        let (em, _) = pgo::evaluate_gravity_prior(&rm, body_up);
        for row in 0..3 {
            let num = (ep[row] - em[row]) / (2.0 * eps);
            assert!(
                (jac[row][col] - num).abs() < 1e-8,
                "gravity jac[{row}][{col}] mismatch: analytic={} numeric={num}",
                jac[row][col]
            );
        }
    }
}

// Synthetic 2-floor map (2F -> stair descent with 3.5 deg pitch bend -> 40 m 1F corridor,
// zero cross-floor loop) levels 1F from 3.5 deg (~2.4 m drop) to <0.2 deg via floor priors.
#[test]
fn level_tilted_two_floor_map() {
    let mut poses = Vec::new();
    // 2F: 20 keyframes along x=0..19, flat z=0.
    for i in 0..20 {
        poses.push(LtMapOptPose {
            x: i as f64,
            y: 0.0,
            z: 0.0,
            ..Default::default()
        });
    }
    // Stairs: 10 keyframes descending -4.0 m while accumulating a 3.5 deg pitch drift.
    let total_bend = 3.5_f64.to_radians();
    let mut cur = *poses.last().unwrap();
    for s in 1..=10 {
        let step_pitch = total_bend / 10.0;
        let rel = se3::pose_with_rpy(
            LtMapOptPose { x: 0.6, y: 0.0, z: -0.4, ..Default::default() },
            0.0,
            -step_pitch,
            0.0,
        );
        cur = se3::compose_pose(cur, rel);
        let _ = s;
        poses.push(cur);
    }
    // 1F: 40 keyframes walking 40 m along the tilted 1F floor (relative step is locally flat).
    for _ in 0..40 {
        let rel = LtMapOptPose { x: 1.0, y: 0.0, z: 0.0, ..Default::default() };
        cur = se3::compose_pose(cur, rel);
        poses.push(cur);
    }

    let f1_start = 30usize;
    let z_span_before = poses[f1_start..]
        .iter()
        .map(|p| p.z)
        .fold(f64::NEG_INFINITY, f64::max)
        - poses[f1_start..]
            .iter()
            .map(|p| p.z)
            .fold(f64::INFINITY, f64::min);
    assert!(z_span_before > 2.0, "expected >2.0 m tilted 1F drop, got {z_span_before:.3}");

    // Floor gravity priors on flat 2F and 1F nodes (body up is [0, 0, 1], stairs excluded).
    let mut priors = Vec::new();
    for i in 1..20 {
        priors.push(LtMapOptGravityPrior {
            node_index: i,
            body_gravity: [0.0, 0.0, 1.0],
            weight: 1.0 / (0.015_f64.powi(2)),
        });
    }
    for i in f1_start..poses.len() {
        priors.push(LtMapOptGravityPrior {
            node_index: i,
            body_gravity: [0.0, 0.0, 1.0],
            weight: 1.0 / (0.015_f64.powi(2)),
        });
    }

    let (solved, rep) = pipeline::level_poses_with_floor_priors(&poses, &[], &priors, 60);
    assert_eq!(rep.status, LT_MAP_OPT_PGO_OK, "6-DoF floor leveling failed: {rep:?}");
    assert_eq!(rep.converged, 1);

    let z_span_after = solved[f1_start..]
        .iter()
        .map(|p| p.z)
        .fold(f64::NEG_INFINITY, f64::max)
        - solved[f1_start..]
            .iter()
            .map(|p| p.z)
            .fold(f64::INFINITY, f64::min);
    let max_f1_tilt_deg = solved[f1_start..]
        .iter()
        .map(|&p| {
            let r = se3::rot_from_pose(p);
            r[2][2].clamp(-1.0, 1.0).acos().to_degrees()
        })
        .fold(0.0_f64, f64::max);
    assert!(
        z_span_after < 0.15,
        "expected leveled 1F Z span <0.15 m (was {z_span_before:.2} m), got {z_span_after:.3} m"
    );
    assert!(
        max_f1_tilt_deg < 0.25,
        "expected leveled 1F tilt <0.25 deg, got {max_f1_tilt_deg:.3} deg"
    );
}

// 6-DoF soft-gravity PGO closes a cross-floor loop across a 3.5 deg stair pitch drift
// where 4-DoF gravity-locked PGO rejects with GRAVITY_INCONSISTENT.
#[test]
fn pgo6dof_closes_tilted_loop() {
    let mut truth = Vec::new();
    for i in 0..10 {
        truth.push(LtMapOptPose { x: i as f64, y: 0.0, z: 0.0, ..Default::default() });
    }
    for i in 1..=5 {
        truth.push(LtMapOptPose { x: 9.0, y: i as f64, z: -0.6 * i as f64, ..Default::default() });
    }
    for i in 1..=9 {
        truth.push(LtMapOptPose { x: 9.0 - i as f64, y: 5.0, z: -3.0, ..Default::default() });
    }
    for i in 1..=5 {
        truth.push(LtMapOptPose { x: 0.0, y: 5.0 - i as f64, z: -3.0 + 0.6 * i as f64, ..Default::default() });
    }

    // Build drifted trajectory with a 3.5 deg pitch error injected during descent (edge 10->11).
    let mut drifted = vec![truth[0]];
    for i in 0..(truth.len() - 1) {
        let mut rel = se3::between_poses(truth[i], truth[i + 1]);
        if i == 10 {
            rel = se3::pose_with_rpy(rel, 0.0, 3.5_f64.to_radians(), 0.0);
        }
        drifted.push(se3::compose_pose(*drifted.last().unwrap(), rel));
    }

    let loop_meas = se3::between_poses(*truth.last().unwrap(), truth[0]);
    let loop_edge = make_edge(drifted.len() - 1, 0, loop_meas, 500.0);
    let mut edges = Vec::new();
    for i in 0..(drifted.len() - 1) {
        let rel = se3::between_poses(drifted[i], drifted[i + 1]);
        let mut info = identity_info(200.0);
        if (10..15).contains(&i) {
            info[0] = 20.0;
            info[6] = 20.0;
        }
        edges.push(LtMapOptEdge {
            from_index: i,
            to_index: i + 1,
            pose_from_to: rel,
            information_upper: info,
            robust_kernel: LT_MAP_OPT_KERNEL_L2,
            _pad: 0,
            robust_delta: 0.0,
        });
    }
    edges.push(loop_edge);

    let priors: Vec<LtMapOptGravityPrior> = (1..drifted.len())
        .map(|idx| LtMapOptGravityPrior {
            node_index: idx,
            body_gravity: [0.0, 0.0, 1.0],
            weight: 100.0,
        })
        .collect();

    let cfg = LtMapOptPgoConfig {
        max_iterations: 80,
        ..LtMapOptPgoConfig::default()
    };
    let (solved, rep) = pgo::solve_6dof_gravity_pgo(&drifted, &edges, &priors, &cfg);
    assert_eq!(rep.status, LT_MAP_OPT_PGO_OK, "6-DoF loop closure failed: {rep:?}");
    let end_err = se3::pose_translation_distance(*solved.last().unwrap(), truth[0]);
    assert!(end_err < 0.05, "expected closed loop error <5 cm, got {end_err:.4} m");
}

// Adversarial: robot initializes on a 3 deg tilted mat (node 0 pitched 3 deg) before
// walking onto a flat 2F loop -> stairs -> 1F loop. Both 2F and 1F must level to <0.35 deg.
#[test]
fn stress_tilted_anchor_node0() {
    let mut poses = Vec::new();
    let tilt0 = 3.0_f64.to_radians();
    // 2F square loop (20x20 m, 80 frames) tilted by node 0's 3 deg initial pitch error.
    let mut cur = se3::pose_with_rpy(LtMapOptPose::identity(), 0.0, tilt0, 0.0);
    poses.push(cur);
    let dirs = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];
    for &(dx, dy) in &dirs {
        for _ in 0..20 {
            let step = LtMapOptPose { x: dx, y: dy, z: 0.0, ..Default::default() };
            cur = se3::compose_pose(cur, step);
            poses.push(cur);
        }
    }
    // Stairs descending 4 m with extra -2 deg pitch drift.
    for _ in 0..10 {
        let rel = se3::pose_with_rpy(
            LtMapOptPose { x: 0.5, y: 0.0, z: -0.4, ..Default::default() },
            0.0,
            -0.2_f64.to_radians(),
            0.0,
        );
        cur = se3::compose_pose(cur, rel);
        poses.push(cur);
    }
    let f1_start = poses.len();
    // 1F square loop (20x20 m, 80 frames).
    for &(dx, dy) in &dirs {
        for _ in 0..20 {
            let step = LtMapOptPose { x: dx, y: dy, z: 0.0, ..Default::default() };
            cur = se3::compose_pose(cur, step);
            poses.push(cur);
        }
    }

    let priors = pipeline::build_floor_gravity_priors(&poses, &[], 1.0 / (0.025_f64.powi(2)));
    assert!(priors.len() >= 140, "expected priors on both 2F and 1F, got {}", priors.len());
    let (solved, rep) = pipeline::level_poses_with_floor_priors(&poses, &[], &priors, 80);
    assert_eq!(rep.status, LT_MAP_OPT_PGO_OK, "status={}", rep.status);

    let f2_zspan = solved[1..80].iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max)
        - solved[1..80].iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let f1_zspan = solved[f1_start..].iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max)
        - solved[f1_start..].iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    assert!(
        f2_zspan < 0.25,
        "2F stayed tilted because node 0 was hard-locked! f2_zspan={f2_zspan:.3} m (raw ~1.05 m)"
    );
    assert!(
        f1_zspan < 0.25,
        "1F stayed tilted under tilted node 0! f1_zspan={f1_zspan:.3} m"
    );
}

// Adversarial: real 5.0 deg ADA straight ramp (15 m long, slope=0.087 < 0.10) between flat 1F
// and flat B1 must NOT be flattened into 0 deg by 1D fallback floor priors.
#[test]
fn stress_ada_ramp_not_flattened() {
    let mut poses = Vec::new();
    // Flat 1F (2D square loop, 40 frames).
    let mut cur = LtMapOptPose::identity();
    poses.push(cur);
    for &(dx, dy) in &[(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)] {
        for _ in 0..10 {
            cur = se3::compose_pose(cur, LtMapOptPose { x: dx, y: dy, z: 0.0, ..Default::default() });
            poses.push(cur);
        }
    }
    // Straight 5.0 deg ramp descending 1.31 m over 15 m (15 frames, pitched -5 deg).
    let ramp_start = poses.len();
    let ramp_pitch = 5.0_f64.to_radians();
    for k in 1..=15 {
        let p = se3::pose_with_rpy(
            LtMapOptPose {
                x: cur.x + (k as f64) * ramp_pitch.cos(),
                y: cur.y,
                z: cur.z - (k as f64) * ramp_pitch.sin(),
                ..Default::default()
            },
            0.0,
            ramp_pitch,
            0.0,
        );
        poses.push(p);
    }
    let ramp_end = poses.len();
    // Synthetic local floor patch on every frame (robot sees flat ramp surface directly under it).
    let flat_patch: Vec<LtMapOptPoint> = (-8..=8)
        .flat_map(|ix| {
            (-8..=8).map(move |iy| LtMapOptPoint {
                x: ix as f32 * 0.2,
                y: iy as f32 * 0.2,
                z: -0.39,
                intensity: 1.0,
            })
        })
        .collect();
    let slices: Vec<&[LtMapOptPoint]> = vec![flat_patch.as_slice(); poses.len()];
    let priors = pipeline::build_floor_gravity_priors(&poses, &slices, 1000.0);
    let ramp_priors = priors
        .iter()
        .filter(|pr| pr.node_index >= ramp_start && pr.node_index < ramp_end)
        .count();
    assert_eq!(
        ramp_priors, 0,
        "real 5 deg ADA ramp received {ramp_priors} flattening gravity priors!"
    );
}

// Adversarial: 3-floor building (3F -> stairs +3 deg -> 2F loop -> stairs -4 deg -> 1F loop)
// with closed loops on every floor must level all 3 floors to <0.25 deg without splitting loops.
#[test]
fn stress_three_floor_switchback_loops() {
    let mut poses = Vec::new();
    let mut cur = LtMapOptPose::identity();
    let dirs = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];

    let mut floor_ranges = Vec::new();
    for (fl, stair_drift_deg) in [(3, 3.0_f64), (2, -4.0_f64), (1, 0.0_f64)] {
        let start = poses.len();
        for &(dx, dy) in &dirs {
            for _ in 0..15 {
                cur = se3::compose_pose(cur, LtMapOptPose { x: dx, y: dy, z: 0.0, ..Default::default() });
                poses.push(cur);
            }
        }
        floor_ranges.push((fl, start, poses.len()));
        if fl > 1 {
            let step_p = (stair_drift_deg / 10.0).to_radians();
            for _ in 0..10 {
                let rel = se3::pose_with_rpy(
                    LtMapOptPose { x: 0.5, y: 0.0, z: -0.4, ..Default::default() },
                    0.0,
                    step_p,
                    0.0,
                );
                cur = se3::compose_pose(cur, rel);
                poses.push(cur);
            }
        }
    }

    let priors = pipeline::build_floor_gravity_priors(&poses, &[], 1.0 / (0.025_f64.powi(2)));
    let (solved, rep) = pipeline::level_poses_with_floor_priors(&poses, &[], &priors, 80);
    assert_eq!(rep.status, LT_MAP_OPT_PGO_OK, "3-floor PGO failed: {rep:?}");

    for &(fl, a, b) in &floor_ranges {
        let zspan = solved[a..b].iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max)
            - solved[a..b].iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        assert!(zspan < 0.15, "floor {fl}F Z span after leveling = {zspan:.3} m");
        let loop_gap = se3::pose_translation_distance(solved[a], solved[b - 1]);
        assert!(loop_gap < 1.15, "floor {fl}F loop split: gap={loop_gap:.3} m");
    }
}

// Adversarial: 6-DoF PGO with Cauchy robust kernel must resist a massive 8 m / 45 deg outlier
// loop closure instead of corrupting the trajectory.
#[test]
fn stress_6dof_pgo_cauchy_rejects_outlier() {
    let mut poses = Vec::new();
    for i in 0..20 {
        poses.push(LtMapOptPose { x: i as f64, y: 0.0, z: 0.0, ..Default::default() });
    }
    let mut edges = Vec::new();
    for i in 0..19 {
        edges.push(make_edge(i, i + 1, LtMapOptPose { x: 1.0, ..Default::default() }, 400.0));
    }
    // Wild false loop closure claiming pose 19 is 8 m off and 45 deg rotated from pose 0.
    let bad_meas = se3::pose_with_rpy(
        LtMapOptPose { x: -11.0, y: 8.0, z: 3.0, ..Default::default() },
        0.4,
        -0.5,
        0.8,
    );
    edges.push(LtMapOptEdge {
        from_index: 19,
        to_index: 0,
        pose_from_to: bad_meas,
        information_upper: identity_info(400.0),
        robust_kernel: LT_MAP_OPT_KERNEL_CAUCHY,
        _pad: 0,
        robust_delta: 1.0,
    });
    let priors: Vec<LtMapOptGravityPrior> = (1..20)
        .map(|i| LtMapOptGravityPrior {
            node_index: i,
            body_gravity: [0.0, 0.0, 1.0],
            weight: 200.0,
        })
        .collect();
    let cfg = LtMapOptPgoConfig {
        max_iterations: 80,
        ..LtMapOptPgoConfig::default()
    };
    let (solved, rep) = pgo::solve_6dof_gravity_pgo(&poses, &edges, &priors, &cfg);
    assert_eq!(rep.status, LT_MAP_OPT_PGO_OK, "Cauchy 6-DoF PGO failed: {rep:?}");
    let drift_end = se3::pose_translation_distance(solved[19], poses[19]);
    assert!(
        drift_end < 0.25,
        "false outlier loop corrupted trajectory by {drift_end:.3} m despite Cauchy kernel"
    );
}

// Adversarial: degenerate/invalid inputs to solve_6dof_gravity_pgo return clean error codes
// with zero panics or NaNs.
#[test]
fn stress_6dof_pgo_invalid_inputs() {
    let p0 = LtMapOptPose::identity();
    let p1 = LtMapOptPose { x: 1.0, ..Default::default() };
    let e01 = make_edge(0, 1, p1, 100.0);
    let cfg = LtMapOptPgoConfig::default();

    // 1. Out-of-bounds node_index in gravity prior.
    let (_, r1) = pgo::solve_6dof_gravity_pgo(
        &[p0, p1],
        &[e01],
        &[LtMapOptGravityPrior { node_index: 5, body_gravity: [0.0, 0.0, 1.0], weight: 10.0 }],
        &cfg,
    );
    assert_eq!(r1.status, LT_MAP_OPT_PGO_INVALID_GRAVITY_REF);

    // 2. Zero-norm / NaN gravity prior.
    let (_, r2) = pgo::solve_6dof_gravity_pgo(
        &[p0, p1],
        &[e01],
        &[LtMapOptGravityPrior { node_index: 1, body_gravity: [0.0, 0.0, 0.0], weight: 10.0 }],
        &cfg,
    );
    assert_eq!(r2.status, LT_MAP_OPT_PGO_INVALID_GRAVITY_REF);

    let (_, r3) = pgo::solve_6dof_gravity_pgo(
        &[p0, p1],
        &[e01],
        &[LtMapOptGravityPrior { node_index: 1, body_gravity: [f64::NAN, 0.0, 1.0], weight: 10.0 }],
        &cfg,
    );
    assert_eq!(r3.status, LT_MAP_OPT_PGO_INVALID_GRAVITY_REF);

    // 3. Disconnected 3-node graph.
    let p2 = LtMapOptPose { x: 2.0, ..Default::default() };
    let (_, r4) = pgo::solve_6dof_gravity_pgo(&[p0, p1, p2], &[e01], &[], &cfg);
    assert_eq!(r4.status, LT_MAP_OPT_PGO_DISCONNECTED);
}

// Open-loop 1 km outdoor traverse with severe yaw drift (>30 m error, ZERO LiDAR loops)
// + 20% urban-canyon multipath outliers (5 m spikes) + heading glitch is straightened to <5 cm RMSE
// by dual-antenna RTK priors and Cauchy robust weighting.
#[test]
fn gnss_pgo_open_loop_1km_drift_and_multipath_rejection() {
    use crate::georef::{
        enu_to_lla, lla_to_enu, read_georef_json, read_gnss_priors_txt, write_georef_json,
        write_gnss_priors_txt, GnssKeyframePrior, MapGeoRef,
    };

    let n = 100usize;
    let step_m = 10.0; // 990 m total open-loop road
    let true_yaw_enu_to_map = 0.62_f64; // ~35.5 deg arbitrary initial startup heading
    let (sy, cy) = true_yaw_enu_to_map.sin_cos();
    let true_t_enu_to_map = [-12.5, 4.2, -0.8];

    // Ground truth trajectory in map frame (straight 990 m along +X with gentle 2 m hill).
    let mut gt_poses = Vec::with_capacity(n);
    for i in 0..n {
        let s = (i as f64) * step_m;
        let z = 2.0 * (s / 300.0).sin();
        gt_poses.push(se3::pose_with_rpy(
            LtMapOptPose { x: s, y: 0.0, z, ..Default::default() },
            0.0,
            0.0,
            0.0,
        ));
    }

    // Drifted LTLIO odometry: 0.25 deg yaw bias per 10 m step -> 25 deg total bend (~210 m error!).
    let yaw_bias_per_step = 0.25_f64.to_radians();
    let mut drifted = vec![gt_poses[0]];
    let mut edges = Vec::with_capacity(n - 1);
    for i in 0..(n - 1) {
        let true_rel = se3::between_poses(gt_poses[i], gt_poses[i + 1]);
        let biased_rel = se3::pose_with_rpy(
            LtMapOptPose { x: true_rel.x, y: true_rel.y, z: true_rel.z, ..Default::default() },
            0.0,
            0.0,
            yaw_bias_per_step,
        );
        drifted.push(se3::compose_pose(drifted[i], biased_rel));
        edges.push(make_edge(i, i + 1, biased_rel, 100.0));
    }
    let pre_err = se3::pose_translation_distance(drifted[n - 1], gt_poses[n - 1]);
    assert!(pre_err > 150.0, "expected severe open-loop drift, got {pre_err:.1} m");

    // Simulate indoor start (nodes 0..15 have NO GNSS) -> outdoor UM982 dual-antenna RTK (15..100),
    // with 20% gross 5 m urban-canyon multipath position jumps and 5% 90 deg heading glitches.
    let mut enu_priors = Vec::new();
    for i in 15..n {
        let gt = gt_poses[i];
        let dx = gt.x - true_t_enu_to_map[0];
        let dy = gt.y - true_t_enu_to_map[1];
        let dz = gt.z - true_t_enu_to_map[2];
        let mut enu = [cy * dx + sy * dy, -sy * dx + cy * dy, dz];
        let mut yaw_enu = crate::georef::wrap_pi(-true_yaw_enu_to_map);

        if i % 5 == 0 {
            // 20% gross multipath position spike (5 m lateral).
            enu[1] += 5.0;
        }
        if i % 20 == 3 {
            // 5% heading glitch (90 deg).
            yaw_enu = crate::georef::wrap_pi(yaw_enu + std::f64::consts::FRAC_PI_2);
        }
        enu_priors.push(GnssKeyframePrior {
            node_index: i,
            enu_xyz: enu,
            pos_info: [2500.0, 2500.0, 250.0], // sigma_xy = 2 cm, sigma_z = 6.3 cm
            has_yaw: true,
            yaw_enu_rad: yaw_enu,
            yaw_info: 1.0 / (0.007_f64.powi(2)), // ~0.4 deg dual-antenna std
            fix_type: 4,
        });
    }

    let base_georef = MapGeoRef {
        origin_lat_deg: 31.304120,
        origin_lon_deg: 121.508210,
        origin_alt_m: 10.0,
        source: "dual_rtk".to_owned(),
        ..Default::default()
    };
    let cfg = LtMapOptPgoConfig {
        max_iterations: 80,
        ..Default::default()
    };
    let (solved, refined_georef, report) = pgo::solve_gravity_pgo_with_gnss_alignment(
        &drifted,
        &drifted,
        &edges,
        &enu_priors,
        base_georef,
        2.0,
        &cfg,
    );
    assert_eq!(report.status, LT_MAP_OPT_PGO_OK, "report={report:?}");
    assert!(refined_georef.locked);
    assert_eq!(solved.len(), n);

    // Verify georeferenced ENU accuracy across the entire 850 m outdoor segment (nodes 15..100):
    // projecting solved map poses into ENU via refined_georef must match true ENU to < 5 cm RMSE
    // despite 210 m open-loop drift, 20% 5 m multipath spikes, and 5% 90 deg heading glitches!
    let mut enu_sq_err = 0.0;
    for i in 15..n {
        let gt = gt_poses[i];
        let dx = gt.x - true_t_enu_to_map[0];
        let dy = gt.y - true_t_enu_to_map[1];
        let dz = gt.z - true_t_enu_to_map[2];
        let true_enu = [cy * dx + sy * dy, -sy * dx + cy * dy, dz];
        let est_enu = refined_georef.map_to_enu_point([solved[i].x, solved[i].y, solved[i].z]);
        let d2 = (est_enu[0] - true_enu[0]).powi(2)
            + (est_enu[1] - true_enu[1]).powi(2)
            + (est_enu[2] - true_enu[2]).powi(2);
        enu_sq_err += d2;
    }
    let enu_rmse = (enu_sq_err / ((n - 15) as f64)).sqrt();
    assert!(
        enu_rmse < 0.05,
        "outdoor 850m georeferenced ENU RMSE too large (pre={pre_err:.1}m, post_enu_rmse={enu_rmse:.4}m)"
    );
    assert!(refined_georef.rms_m < 0.05, "georef rms too high: {}", refined_georef.rms_m);

    // Also test outdoor-native ENU optimization (fix_pose_zero = false): 0..100 directly in ENU -> < 3 cm absolute!
    let mut all_enu_priors = Vec::new();
    for i in 0..n {
        let gt = gt_poses[i];
        let mut p_xyz = [gt.x, gt.y, gt.z];
        let mut yaw_m = 0.0;
        if i > 0 && i % 5 == 0 {
            p_xyz[1] += 5.0; // 20% 5 m multipath spikes
        }
        if i > 0 && i % 20 == 3 {
            yaw_m = std::f64::consts::FRAC_PI_2;
        }
        all_enu_priors.push(pgo::LtMapOptGnssPrior {
            node_index: i,
            position_xyz: p_xyz,
            position_info: [2500.0, 2500.0, 250.0],
            yaw_rad: yaw_m,
            yaw_info: 1.0 / (0.007_f64.powi(2)),
            robust_kernel: pgo::LT_MAP_OPT_KERNEL_HUBER,
            _pad: 0,
            robust_delta: 15.0,
        });
    }
    let (huber_poses, hrep) = pgo::solve_gravity_pgo_with_priors(
        &drifted,
        &drifted,
        &edges,
        &all_enu_priors,
        false,
        &cfg,
    );
    assert_eq!(hrep.status, LT_MAP_OPT_PGO_OK);
    for gp in &mut all_enu_priors {
        gp.robust_kernel = pgo::LT_MAP_OPT_KERNEL_CAUCHY;
        gp.robust_delta = 2.0;
    }
    let (enu_native, erep) = pgo::solve_gravity_pgo_with_priors(
        &huber_poses,
        &drifted,
        &edges,
        &all_enu_priors,
        false,
        &cfg,
    );
    assert_eq!(erep.status, LT_MAP_OPT_PGO_OK);
    let mut abs_sq = 0.0;
    for i in 0..n {
        let e = se3::pose_translation_distance(enu_native[i], gt_poses[i]);
        abs_sq += e * e;
    }
    let abs_rmse = (abs_sq / (n as f64)).sqrt();
    assert!(abs_rmse < 0.03, "ENU-native 1km absolute RMSE too large: {abs_rmse:.4}m");

    // WGS-84 LLA <-> ENU + georef.json / gnss_priors.txt round-trip verification.
    let (lat, lon, alt) = enu_to_lla([340.5, -125.25, 4.75], 31.30412, 121.50821, 10.0);
    let enu_rt = lla_to_enu(lat, lon, alt, 31.30412, 121.50821, 10.0);
    assert!((enu_rt[0] - 340.5).abs() < 1e-6);
    assert!((enu_rt[1] + 125.25).abs() < 1e-6);
    assert!((enu_rt[2] - 4.75).abs() < 1e-6);

    let tmp_dir = std::env::temp_dir().join("lingtu_georef_roundtrip_test");
    let _ = std::fs::create_dir_all(&tmp_dir);
    let gpath = tmp_dir.join("georef.json");
    let ppath = tmp_dir.join("gnss_priors.txt");
    write_georef_json(&gpath, &refined_georef).unwrap();
    write_gnss_priors_txt(&ppath, &enu_priors).unwrap();
    let g_read = read_georef_json(&gpath).unwrap();
    let p_read = read_gnss_priors_txt(&ppath).unwrap();
    assert_eq!(g_read.locked, true);
    assert!((g_read.yaw_enu_to_map_rad - refined_georef.yaw_enu_to_map_rad).abs() < 1e-6);
    assert_eq!(p_read.len(), enu_priors.len());
    let _ = std::fs::remove_dir_all(&tmp_dir);
}

// 6-DoF soft-gravity GNSS PGO eliminates a 0.5 deg initial IMU gravity tilt across an
// outdoor + GPS-denied indoor hall trajectory while rejecting 20% gross multipath spikes.
#[test]
fn gnss_pgo_6dof_removes_initial_imu_tilt() {
    use crate::georef::{GnssKeyframePrior, MapGeoRef};

    let n = 100usize;
    let step_m = 1.0; // 40 m outdoor RTK + 60 m GPS-denied flat indoor hall
    let gt_poses: Vec<LtMapOptPose> = (0..n)
        .map(|i| LtMapOptPose { x: i as f64 * step_m, y: 0.0, z: 0.0, ..Default::default() })
        .collect();

    // Inject 0.50 deg initial IMU pitch tilt at node 0: raw trajectory rises linearly to +0.86 m!
    let tilt_rad = -0.50_f64.to_radians();
    let r_tilt = se3::pose_with_rpy(LtMapOptPose::identity(), 0.0, tilt_rad, 0.0);
    let mut tilted = Vec::with_capacity(n);
    for &p in &gt_poses {
        tilted.push(se3::compose_pose(r_tilt, p));
    }
    let mut edges = Vec::with_capacity(n - 1);
    for i in 0..(n - 1) {
        let rel = se3::between_poses(tilted[i], tilted[i + 1]);
        let mut info = [0.0; 21];
        info[0] = 100_000.0;
        info[6] = 100_000.0;
        info[11] = 100_000.0;
        info[15] = 1_600.0;
        info[18] = 1_600.0;
        info[20] = 1_600.0;
        edges.push(LtMapOptEdge {
            from_index: i,
            to_index: i + 1,
            pose_from_to: rel,
            information_upper: info,
            robust_kernel: LT_MAP_OPT_KERNEL_L2,
            _pad: 0,
            robust_delta: 0.0,
        });
    }

    let z_rmse_raw = (tilted.iter().map(|p| p.z * p.z).sum::<f64>() / n as f64).sqrt();
    assert!(z_rmse_raw > 0.40, "expected tilted raw Z RMSE > 0.40 m, got {z_rmse_raw:.3}");

    // Outdoor GNSS priors only on nodes 0..40 (nodes 40..100 are completely GPS-denied indoor hall),
    // with 20% gross 4 m multipath Z/Y spikes.
    let mut priors = Vec::new();
    for i in 0..40 {
        let mut enu = [gt_poses[i].x, gt_poses[i].y, gt_poses[i].z];
        if i > 0 && i % 5 == 0 {
            enu[1] += 4.0;
            enu[2] += 4.0;
        }
        priors.push(GnssKeyframePrior {
            node_index: i,
            enu_xyz: enu,
            pos_info: [2500.0, 2500.0, 625.0],
            has_yaw: false,
            yaw_enu_rad: 0.0,
            yaw_info: 0.0,
            fix_type: 4,
        });
    }

    let cfg = LtMapOptPgoConfig {
        max_iterations: 80,
        ..Default::default()
    };
    let (solved, georef, rep) = pgo::solve_6dof_gravity_pgo_with_gnss_alignment(
        &tilted,
        &tilted,
        &edges,
        &priors,
        MapGeoRef {
            origin_lat_deg: 48.78,
            origin_lon_deg: 9.17,
            origin_alt_m: 250.0,
            ..Default::default()
        },
        2.0,
        &cfg,
    );
    assert_eq!(rep.status, LT_MAP_OPT_PGO_OK, "6-DoF GNSS PGO failed: {rep:?}");
    let z_rmse_post = (solved
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let enu = georef.map_to_enu_point([p.x, p.y, p.z]);
            (enu[2] - gt_poses[i].z).powi(2)
        })
        .sum::<f64>()
        / n as f64)
        .sqrt();
    assert!(
        z_rmse_post < 0.05,
        "6-DoF GNSS PGO failed to level 0.5 deg IMU tilt across indoor hall: raw={z_rmse_raw:.3}m post={z_rmse_post:.4}m"
    );
}
