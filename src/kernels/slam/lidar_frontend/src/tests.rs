use super::*;
use std::time::Instant;

#[test]
fn deskew_recovers_rigid_world_point_under_rotation_and_translation() {
    // Stationary world point `P_W = [6.0, -2.5, 1.2]`.
    // Robot moves with constant velocity `v = [1.2, -0.4, 0.1]` m/s and yaw rate `wz = 0.5` rad/s
    // over `[0.0, 0.10]` s across 20 IMU intervals.
    let p_w = [6.0_f64, -2.5, 1.2];
    let v_w = [1.2_f64, -0.4, 0.1];
    let wz = 0.5_f64;
    let n_imu = 21usize;
    let mut poses = Vec::with_capacity(n_imu);
    for k in 0..n_imu {
        let t = (k as f64) * 0.005;
        let yaw = wz * t;
        let half = 0.5 * yaw;
        poses.push(LtSlamImuPose {
            offset_time: t,
            q_wxyz: [half.cos(), 0.0, 0.0, half.sin()],
            p: [v_w[0] * t, v_w[1] * t, v_w[2] * t],
            v: v_w,
            gyr: [0.0, 0.0, wz],
            acc: [0.0, 0.0, 0.0],
        });
    }
    let end_pose = poses.last().unwrap();
    let end_state = LtSlamEndState {
        q_wxyz: end_pose.q_wxyz,
        p: end_pose.p,
    };
    let extrinsic = LtSlamExtrinsic {
        r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        t_il: [0.15, -0.02, 0.08],
    };

    // Compute true scan-end LiDAR coordinates of `P_W`.
    let r_end = math::quat_wxyz_to_rot(end_state.q_wxyz).unwrap();
    let p_imu_end = math::mat3_vec(&math::transpose3(&r_end), math::sub3(p_w, end_state.p));
    let expected_le = math::sub3(p_imu_end, extrinsic.t_il);

    // Sample 50 timestamps across `[0.0, 0.10]` s and synthesize raw LiDAR returns.
    let mut pts = Vec::new();
    for j in 0..=50 {
        let t = (j as f64) * 0.002;
        let yaw = wz * t;
        let r_t = math::quat_wxyz_to_rot([0.5_f64.mul_add(yaw, 0.0).cos(), 0.0, 0.0, (0.5 * yaw).sin()]).unwrap();
        let pos_t = [v_w[0] * t, v_w[1] * t, v_w[2] * t];
        let p_imu_t = math::mat3_vec(&math::transpose3(&r_t), math::sub3(p_w, pos_t));
        let p_lid_t = math::sub3(p_imu_t, extrinsic.t_il);
        pts.push(LtSlamPoint {
            x: p_lid_t[0] as f32,
            y: p_lid_t[1] as f32,
            z: p_lid_t[2] as f32,
            intensity: 42.0,
            normal_x: 0.0,
            normal_y: 0.0,
            normal_z: 0.0,
            curvature: (t * 1000.0) as f32,
        });
    }

    deskew::undistort_scan_points(&mut pts, &extrinsic, &poses, &end_state).unwrap();
    for pt in &pts {
        let err = math::norm3([
            (pt.x as f64) - expected_le[0],
            (pt.y as f64) - expected_le[1],
            (pt.z as f64) - expected_le[2],
        ]);
        assert!(err < 5.0e-4, "deskew residual too large: {err}");
    }
}

#[test]
fn scale_voxelizer_matches_genz_pd_and_subset_invariants() {
    let mut cfg = LtSlamScaleVoxelConfig::default();
    cfg.initial_leaf = 0.25;
    let mut vox = ScaleAwareVoxelizer::new(cfg).unwrap();

    let near = [LtSlamPoint {
        x: 3.0,
        y: 0.0,
        z: 0.0,
        intensity: 1.0,
        normal_x: 0.0,
        normal_y: 0.0,
        normal_z: 0.0,
        curvature: 1.0,
    }];
    let mut map_out = vec![LtSlamPoint::default(); 4];
    let mut est_out = vec![LtSlamPoint::default(); 4];
    let s1 = vox
        .process_points(&near, 1.0, 0.0, &mut map_out, &mut est_out)
        .unwrap();
    assert!((s1.scale_indicator - 3.0).abs() < 1e-12);
    assert!((s1.setpoint - 1570.0).abs() < 1e-9);

    let mut far = near;
    far[0].x = 60.0;
    let s2 = vox
        .process_points(&far, 1.1, 0.0, &mut map_out, &mut est_out)
        .unwrap();
    assert!((s2.scale_indicator - 31.5).abs() < 1e-12);
    assert_eq!(s2.setpoint, 4000.0);

    vox.reset();
    let s_reset = vox
        .process_points(&near, 1.0, 0.0, &mut map_out, &mut est_out)
        .unwrap();
    assert_eq!(s_reset.leaf_size, s1.leaf_size);
    assert_eq!(s_reset.setpoint, s1.setpoint);

    let p_cfg = LtSlamAdaptiveVoxelConfig {
        target_points: 1000.0,
        alpha: 2.0,
        min_voxel: 0.02,
        max_voxel: 0.8,
    };
    let next_v = voxelizer::adaptive_voxel_step(0.1, 4000, &p_cfg);
    assert!((next_v - 0.2).abs() < 1e-12);
}

#[test]
fn plane_fit_5pt_and_probability_plane_covariance() {
    let pts_5 = [
        0.0, 0.0, 2.0, //
        0.5, 0.0, 2.0, //
        -0.4, 0.3, 2.0, //
        0.2, -0.5, 2.0, //
        -0.3, -0.2, 2.0,
    ];
    let fit = icp_core::fit_plane_5pt(&pts_5, 0.05).unwrap();
    assert_eq!(fit.valid, 1);
    assert!((fit.normal[2] + 1.0).abs() < 1e-12); // oriented so n · center <= 0
    assert!((fit.d - 2.0).abs() < 1e-12);
    assert!(fit.rmse < 1e-14);

    let mut covs = vec![0.0_f64; 5 * 9];
    for i in 0..5 {
        covs[i * 9] = 0.0016;
        covs[i * 9 + 4] = 0.0016;
        covs[i * 9 + 8] = 0.0016;
    }
    let prob = icp_core::fit_probability_plane(&pts_5, &covs, 5, 0.05).unwrap();
    assert_eq!(prob.support_points, 5);
    assert!((prob.normal[2] + 1.0).abs() < 1e-12);
    assert!((prob.covariance[5 * 6 + 5] - 0.0016 / 5.0).abs() < 1e-14);
}

#[test]
fn voxel_index_and_kdtree_exact_parity_and_planar_icp() {
    let mut pts = Vec::new();
    for ix in 0..10 {
        for iy in 0..8 {
            for iz in 0..5 {
                pts.push((ix as f32) * 0.18);
                pts.push((iy as f32) * 0.21);
                pts.push((iz as f32) * 0.14);
            }
        }
    }
    let n_pts = pts.len() / 3;
    let vox_idx = VoxelNearestIndex::build(&pts, n_pts, 0.25).unwrap();
    let kd = FlatKdTree::build(&pts, n_pts);

    let mut rng = 0x1357_9BDFu32;
    for _ in 0..100 {
        rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let qx = ((rng & 0xFFFF) as f32 / 65535.0) * 2.0 - 0.2;
        rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let qy = ((rng & 0xFFFF) as f32 / 65535.0) * 2.0 - 0.2;
        rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let qz = ((rng & 0xFFFF) as f32 / 65535.0) * 1.0 - 0.2;

        let r_vox = vox_idx.nearest_within(qx, qy, qz, 0.36);
        let r_kd = kd.nearest_within(qx, qy, qz, 0.36);
        assert_eq!(r_vox, r_kd);
    }

    // Planar ICP recovery test
    let true_yaw = 0.006_f32;
    let (sy, cy) = true_yaw.sin_cos();
    let tx = 0.04_f32;
    let ty = -0.03_f32;
    let tz = 0.02_f32;
    // Build `source = T_true^{-1} * target`
    let mut src = Vec::with_capacity(pts.len());
    let mut bmin = [f32::INFINITY; 3];
    let mut bmax = [f32::NEG_INFINITY; 3];
    for c in pts.chunks_exact(3) {
        for k in 0..3 {
            bmin[k] = bmin[k].min(c[k]);
            bmax[k] = bmax[k].max(c[k]);
        }
        let dx = c[0] - tx;
        let dy = c[1] - ty;
        let dz = c[2] - tz;
        src.push(cy * dx + sy * dy);
        src.push(-sy * dx + cy * dy);
        src.push(dz);
    }
    let mut guess = [
        1.0_f32, 0.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0, //
        0.01, 0.0, 0.0, 1.0,
    ];
    let cfg = LtSlamIcpPlanarConfig {
        max_correspondence_distance_m: 0.3,
        max_xy_m: 0.05,
        max_z_m: 0.03,
        max_yaw_rad: 0.008_726_646_259_971_648,
        max_iterations: 10,
        compute_covariance: 1,
        _pad: [0; 3],
    };
    let res = icp_core::align_planar(
        &kd, &src, n_pts, &pts, n_pts, &guess, bmin, bmax, &cfg,
    )
    .unwrap();
    assert_eq!(res.ok, 1);
    guess = res.transform_col_major;
    let pos_err = ((guess[12] - tx).powi(2) + (guess[13] - ty).powi(2) + (guess[14] - tz).powi(2)).sqrt();
    let yaw_est = guess[1].atan2(guess[0]);
    assert!(pos_err < 1.0e-3, "planar ICP pos_err={pos_err}");
    assert!((yaw_est - true_yaw).abs() < 1.0e-4, "planar ICP yaw_err");
}

#[test]
fn bench_mid360_30k_scan_pipeline_latencies() {
    const N_POINTS: usize = 30_000;
    const RUNS: usize = 20;

    // Synthesize realistic 30k-point Mid-360 indoor/outdoor scan + 21 IMU poses (200 Hz over 100 ms).
    let mut raw_timed = Vec::with_capacity(N_POINTS);
    let mut rng = 0xCAFE_BABEu64;
    for i in 0..N_POINTS {
        rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1);
        let az = ((i as f64) * 0.017) + (((rng >> 32) as f64) / (u32::MAX as f64)) * 0.01;
        let el = -0.12 + ((i % 40) as f64) * 0.025;
        let dist = 2.0 + ((i % 250) as f64) * 0.08;
        let (s_az, c_az) = az.sin_cos();
        let (s_el, c_el) = el.sin_cos();
        raw_timed.push(LtSlamRawTimedPoint {
            x: (dist * c_el * c_az) as f32,
            y: (dist * c_el * s_az) as f32,
            z: (dist * s_el) as f32,
            intensity: ((i % 255) as f32) + 1.0,
            offset_ns: ((i as u64) * 100_000_000) / (N_POINTS as u64),
            line: (i % 4) as u8,
            tag: 0x10,
            _pad: [0; 6],
        });
    }

    let mut imu_poses = Vec::with_capacity(21);
    for k in 0..21 {
        let t = (k as f64) * 0.005;
        let yaw = 0.35 * t;
        imu_poses.push(LtSlamImuPose {
            offset_time: t,
            q_wxyz: [(0.5 * yaw).cos(), 0.0, 0.0, (0.5 * yaw).sin()],
            p: [0.8 * t, -0.1 * t, 0.02 * t],
            v: [0.8, -0.1, 0.02],
            gyr: [0.01, -0.02, 0.35],
            acc: [0.05, -0.03, 0.01],
        });
    }
    let end_state = LtSlamEndState {
        q_wxyz: imu_poses[20].q_wxyz,
        p: imu_poses[20].p,
    };
    let extrinsic = LtSlamExtrinsic {
        r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        t_il: [0.11, 0.0, 0.05],
    };
    let deskew_cfg = LtSlamDeskewConfig {
        blind_m: 0.5,
        max_range_m: 60.0,
        stride: 1,
        skip_first: 1,
        check_livox_tag: 1,
        _pad: [0; 2],
    };

    let mut selected = vec![LtSlamPoint::default(); N_POINTS];
    let t0 = Instant::now();
    let mut sel_n = 0;
    for _ in 0..RUNS {
        sel_n = deskew::select_timed_points(&raw_timed, &deskew_cfg, &mut selected).unwrap();
    }
    let select_us = t0.elapsed().as_secs_f64() * 1e6 / (RUNS as f64);

    let mut work_pts = selected[..sel_n].to_vec();
    let t1 = Instant::now();
    for _ in 0..RUNS {
        work_pts.copy_from_slice(&selected[..sel_n]);
        deskew::undistort_scan_points(&mut work_pts, &extrinsic, &imu_poses, &end_state)
            .unwrap();
    }
    let deskew_us = t1.elapsed().as_secs_f64() * 1e6 / (RUNS as f64);

    let mut scale_vox = ScaleAwareVoxelizer::new(LtSlamScaleVoxelConfig::default()).unwrap();
    let mut map_pts = vec![LtSlamPoint::default(); sel_n];
    let mut est_pts = vec![LtSlamPoint::default(); sel_n];
    let t2 = Instant::now();
    let mut last_stats = LtSlamScaleVoxelStats::default();
    for r in 0..RUNS {
        last_stats = scale_vox
            .process_points(
                &work_pts,
                1.0 + (r as f64) * 0.1,
                0.5,
                &mut map_pts,
                &mut est_pts,
            )
            .unwrap();
    }
    let scale_vox_us = t2.elapsed().as_secs_f64() * 1e6 / (RUNS as f64);

    let mut centroid_pts = vec![LtSlamPoint::default(); sel_n];
    let t3 = Instant::now();
    let mut centroid_n = 0;
    for _ in 0..RUNS {
        centroid_n = voxelizer::voxel_centroid_filter(&work_pts, 0.15, 0.5, &mut centroid_pts)
            .unwrap();
    }
    let centroid_us = t3.elapsed().as_secs_f64() * 1e6 / (RUNS as f64);

    // Benchmark 3,000 5-point PCA plane fits + 3,000-point IESKF 6x6 accumulation.
    let n_planes = 3_000usize;
    let mut plane_patches = vec![0.0_f64; n_planes * 15];
    for p in 0..n_planes {
        for k in 0..5 {
            let idx = p * 15 + k * 3;
            plane_patches[idx] = (k as f64) * 0.12 + ((p % 7) as f64) * 0.01;
            plane_patches[idx + 1] = ((k * 3 % 5) as f64) * 0.11;
            plane_patches[idx + 2] = 2.5 + ((k % 2) as f64) * 0.002;
        }
    }
    let t4 = Instant::now();
    let mut valid_planes = 0usize;
    for _ in 0..RUNS {
        valid_planes = 0;
        for chunk in plane_patches.chunks_exact(15) {
            let arr: &[f64; 15] = chunk.try_into().unwrap();
            let fit = icp_core::fit_plane_5pt(arr, 0.05).unwrap();
            valid_planes += fit.valid as usize;
        }
    }
    let plane5_us = t4.elapsed().as_secs_f64() * 1e6 / (RUNS as f64);
    assert_eq!(valid_planes, n_planes);

    println!(
        "\n[lingtu_slam_core 30k Mid-360 Scan Benchmark (avg over {RUNS} runs)]\n  \
         select_timed_points (30k -> {sel_n}): {select_us:.1} us\n  \
         undistort_scan_points ({sel_n} pts, 20 IMU intervals): {deskew_us:.1} us\n  \
         scale_aware_voxelize ({sel_n} -> map {}, est {}): {scale_vox_us:.1} us\n  \
         voxel_centroid_filter ({sel_n} -> {centroid_n}): {centroid_us:.1} us\n  \
         fit_plane_5pt x {n_planes}: {plane5_us:.1} us",
        last_stats.mapping_count, last_stats.estimation_count
    );
}

#[test]
fn normal_equations_6x6_and_outlier_probability_plane() {
    // Verify 1-outlier rejection in `fit_probability_plane` (`6` points, 1 off-plane outlier).
    let pts = [
        -0.4, -0.3, 1.5, //
        0.4, -0.3, 1.5, //
        -0.4, 0.3, 1.5, //
        0.4, 0.3, 1.5, //
        0.0, 0.0, 1.5, //
        0.1, -0.1, 1.85, // 35 cm outlier!
    ];
    let mut covs = vec![0.0_f64; 6 * 9];
    for i in 0..6 {
        covs[i * 9] = 0.001;
        covs[i * 9 + 4] = 0.001;
        covs[i * 9 + 8] = 0.001;
    }
    let plane = icp_core::fit_probability_plane(&pts, &covs, 6, 0.05).unwrap();
    assert_eq!(plane.support_points, 5);
    assert!((plane.center[2] - 1.5).abs() < 1e-12);
    assert!((plane.normal[2] + 1.0).abs() < 1e-12);

    // Verify SE(3) 6x6 point-to-plane & point-to-point Gauss-Newton step recovers small pose offset.
    let r_id = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    let t_off = [0.02, -0.015, 0.01];
    let tgt = [
        1.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, //
        0.0, 0.0, 1.0, //
        2.0, 1.0, 0.0, //
        1.0, 2.0, 0.0, //
        0.0, 1.0, 2.0,
    ];
    let nrms = [
        1.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, //
        0.0, 0.0, 1.0, //
        1.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, //
        0.0, 0.0, 1.0,
    ];
    let mut jtj = [0.0_f64; 36];
    let mut jtr = [0.0_f64; 6];
    let sq_p2pl =
        icp_core::accumulate_p2plane_6x6(&r_id, t_off, &tgt, &tgt, &nrms, None, 6, &mut jtj, &mut jtr)
            .unwrap();
    assert!(sq_p2pl > 0.0);
    let sq_p2pt =
        icp_core::accumulate_p2point_6x6(&r_id, t_off, &tgt, &tgt, 0.5, 6, &mut jtj, &mut jtr)
            .unwrap();
    assert!((sq_p2pt - 6.0 * (0.02 * 0.02 + 0.015 * 0.015 + 0.01 * 0.01)).abs() < 1e-12);

    // Verify IESKF right-perturbation Jacobian `d(n · (R_wb * exp(dtheta) * p_imu)) / d(dtheta)`
    // matches central finite differences to < 1e-9.
    let r_wb_mat = math::quat_wxyz_to_rot([0.92, 0.15, -0.22, 0.28]).unwrap();
    let r_wb_rm = [
        r_wb_mat[0][0], r_wb_mat[0][1], r_wb_mat[0][2],
        r_wb_mat[1][0], r_wb_mat[1][1], r_wb_mat[1][2],
        r_wb_mat[2][0], r_wb_mat[2][1], r_wb_mat[2][2],
    ];
    let n_test = [0.3_f64, -0.5, 0.8124038404635961];
    let p_imu = [1.4_f64, -0.7, 2.1];
    let res = [0.05_f64];
    let rvar = [0.002_f64];
    let mut h_pose = [0.0_f64; 6];
    let mut inv_var = [0.0_f64; 1];
    icp_core::ieskf_pack_and_accumulate_pose6(
        &r_wb_rm,
        0.001,
        &n_test,
        &p_imu,
        &res,
        &rvar,
        1,
        Some(&mut h_pose),
        Some(&mut inv_var),
        &mut jtj,
        &mut jtr,
    )
    .unwrap();
    let eps = 1.0e-5;
    for axis in 0..3 {
        let mut dq_pos = [1.0, 0.0, 0.0, 0.0];
        let mut dq_neg = [1.0, 0.0, 0.0, 0.0];
        dq_pos[axis + 1] = 0.5 * eps;
        dq_neg[axis + 1] = -0.5 * eps;
        let r_pos = math::mat3_mul(&r_wb_mat, &math::quat_wxyz_to_rot(dq_pos).unwrap());
        let r_neg = math::mat3_mul(&r_wb_mat, &math::quat_wxyz_to_rot(dq_neg).unwrap());
        let f_pos = math::dot3(n_test, math::mat3_vec(&r_pos, p_imu));
        let f_neg = math::dot3(n_test, math::mat3_vec(&r_neg, p_imu));
        let fd = (f_pos - f_neg) / (2.0 * eps);
        assert!((h_pose[axis] - fd).abs() < 1.0e-9, "axis {axis}: {} vs {fd}", h_pose[axis]);
    }
}

fn make_ikd_pt(x: f32, y: f32, z: f32) -> LtSlamPoint {
    LtSlamPoint {
        x,
        y,
        z,
        ..LtSlamPoint::default()
    }
}

#[test]
fn spatial_grid_knn_tiebreak_downsample_and_box_delete() {
    // 1. Canonical equidistant tie-break parity (wall/floor corner fixture).
    let center = make_ikd_pt(1.0, 0.0, 1.0);
    let mut corner = vec![center];
    for axis in 0..3 {
        for sign in [-1.0_f32, 1.0_f32] {
            let mut p = center;
            match axis {
                0 => p.x += sign * 0.0625,
                1 => p.y += sign * 0.0625,
                _ => p.z += sign * 0.0625,
            }
            corner.push(p);
        }
    }
    let mut expected: Vec<(f32, f32, f32, f32)> = corner
        .iter()
        .map(|p| {
            let dx = p.x - center.x;
            let dy = p.y - center.y;
            let dz = p.z - center.z;
            (dx * dx + dy * dy + dz * dz, p.x, p.y, p.z)
        })
        .collect();
    expected.sort_by(|a, b| {
        a.0.total_cmp(&b.0)
            .then_with(|| a.1.total_cmp(&b.1))
            .then_with(|| a.2.total_cmp(&b.2))
            .then_with(|| a.3.total_cmp(&b.3))
    });

    let mut store = SpatialPointGrid::new(0.2).unwrap();
    for rot in 0..corner.len() {
        let mut perm = corner.clone();
        perm.rotate_left(rot);
        store.build(&perm);
        let mut out_pts = [LtSlamPoint::default(); 5];
        let mut out_d2 = [0.0_f32; 5];
        let found = store.nearest_search([center.x, center.y, center.z], 5, f64::INFINITY, &mut out_pts, &mut out_d2);
        assert_eq!(found, 5);
        for i in 0..5 {
            assert_eq!((out_d2[i], out_pts[i].x, out_pts[i].y, out_pts[i].z), expected[i]);
        }
    }

    // 2. Voxel downsampling selects canonical nearest-to-voxel-center point independent of order.
    let mut ds_store = SpatialPointGrid::new(0.125).unwrap();
    let v_center = [0.0625_f32, 0.0625, 0.0625];
    let mut voxel_pts = Vec::new();
    for axis in 0..3 {
        for sign in [-1.0_f32, 1.0_f32] {
            let mut p = make_ikd_pt(v_center[0], v_center[1], v_center[2]);
            match axis {
                0 => p.x += sign * 0.03125,
                1 => p.y += sign * 0.03125,
                _ => p.z += sign * 0.03125,
            }
            voxel_pts.push(p);
        }
    }
    let incoming = [make_ikd_pt(0.015625, 0.015625, 0.015625)];
    for rot in 0..voxel_pts.len() {
        let mut perm = voxel_pts.clone();
        perm.rotate_left(rot);
        ds_store.build(&perm);
        ds_store.add_points(&incoming, true);
        let mut snap = vec![LtSlamPoint::default(); 16];
        let n = ds_store.snapshot_into(&mut snap);
        assert_eq!(n, 1);
        assert_eq!((snap[0].x, snap[0].y, snap[0].z), (0.03125, 0.0625, 0.0625));
    }

    // 3. Box deletion and brute-force k-NN parity across dense grid + far tail.
    let mut grid = Vec::new();
    for ix in 0..12 {
        for iy in 0..10 {
            for iz in 0..4 {
                grid.push(make_ikd_pt(ix as f32 * 0.25, iy as f32 * 0.25, iz as f32 * 0.25));
            }
        }
    }
    let mut dyn_store = SpatialPointGrid::new(0.2).unwrap();
    dyn_store.build(&grid);
    assert_eq!(dyn_store.valid_num(), grid.len());

    let tail: Vec<LtSlamPoint> = (0..180)
        .map(|i| make_ikd_pt(20.0 + i as f32 * 0.1, 0.0, 0.0))
        .collect();
    dyn_store.add_points(&tail, false);
    assert_eq!(dyn_store.valid_num(), grid.len() + tail.len());

    let del_box = LtSlamIkdBox {
        vertex_min: [-1.0, -1.0, -1.0],
        vertex_max: [1.3, 10.0, 10.0],
    };
    let deleted = dyn_store.delete_point_boxes(&[del_box]);
    assert!(deleted > 0);
    let mut live = vec![LtSlamPoint::default(); dyn_store.valid_num()];
    let live_n = dyn_store.snapshot_into(&mut live);
    assert_eq!(live_n, dyn_store.valid_num());
    for q in [[0.5_f32, 0.5, 0.2], [2.1, 1.4, 0.6], [25.0, 0.1, 0.0]] {
        let mut got_pts = [LtSlamPoint::default(); 5];
        let mut got_d2 = [0.0_f32; 5];
        let got_n = dyn_store.nearest_search(q, 5, 50.0, &mut got_pts, &mut got_d2);
        let mut ref_cands: Vec<(f32, f32, f32, f32)> = live[..live_n]
            .iter()
            .map(|p| {
                let dx = p.x - q[0];
                let dy = p.y - q[1];
                let dz = p.z - q[2];
                (dx * dx + dy * dy + dz * dz, p.x, p.y, p.z)
            })
            .filter(|c| (c.0 as f64) <= 2500.0)
            .collect();
        ref_cands.sort_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then_with(|| a.1.total_cmp(&b.1))
                .then_with(|| a.2.total_cmp(&b.2))
                .then_with(|| a.3.total_cmp(&b.3))
        });
        ref_cands.truncate(5);
        assert_eq!(got_n, ref_cands.len());
        for i in 0..got_n {
            assert_eq!((got_d2[i], got_pts[i].x, got_pts[i].y, got_pts[i].z), ref_cands[i]);
        }
    }
}

#[test]
fn esekf_so3_log_predict_pose6_full21_and_joseph_parity() {
    // 1. SO(3) Exp/Log round-trip across tiny (1e-9), moderate, and near-pi angles.
    let axis_raw = [1.0_f64, -2.0, 3.0];
    let axis_n = math::norm3(axis_raw);
    let axis = math::scale3(axis_raw, 1.0 / axis_n);
    let base_q = esekf::quat_normalize([0.92, 0.15, -0.22, 0.28]).unwrap();
    let mut s_ref = LtSlamEskfState::default();
    s_ref.q_wxyz = base_q;
    for &angle in &[0.0, 1e-9, -1e-9, 5e-4, 0.3, -0.3, 1.0, std::f64::consts::PI - 1e-7] {
        let mut s_cur = s_ref;
        let dq = esekf::so3_exp_quat(math::scale3(axis, angle));
        s_cur.q_wxyz = esekf::quat_normalize(esekf::quat_mul(base_q, dq)).unwrap();
        let err = esekf::error_state(&s_cur, &s_ref).unwrap();
        let exp_v = math::scale3(axis, angle);
        let diff = math::norm3(math::sub3([err[0], err[1], err[2]], exp_v));
        assert!(diff < 1.0e-10, "SO3 log error at angle {angle}: {diff}");
    }

    // 2. Transport null-direction invariance in `esekf::predict` (matching test_ltlio_elevator_transitions).
    let noise = LtSlamEskfNoise::default();
    let mut base = LtSlamEskfState::default();
    base.in_elevator = 1;
    for i in 0..21 {
        base.cov[i * 21 + i] = 0.01;
    }
    let mut extra = base;
    // Add rank-1 covariance along `BA_z = +1, AZ = -1` (cancels in cabin frame).
    let ba_z = esekf::STATE_BA + 2;
    let az = esekf::STATE_AZ;
    extra.cov[ba_z * 21 + ba_z] += 1.0;
    extra.cov[az * 21 + az] += 1.0;
    extra.cov[ba_z * 21 + az] -= 1.0;
    extra.cov[az * 21 + ba_z] -= 1.0;

    let mut b_cur = base;
    let mut e_cur = extra;
    let mut t = 1.0;
    for &dt in &[0.005, 0.006, 0.004, 0.005] {
        t += dt;
        b_cur = esekf::predict(&b_cur, [0.0, 0.0, 9.80665], [0.0; 3], dt, t, &noise).unwrap();
        e_cur = esekf::predict(&e_cur, [0.0, 0.0, 9.80665], [0.0; 3], dt, t, &noise).unwrap();
        for r in 3..9 {
            for c in 3..9 {
                let delta = (e_cur.cov[r * 21 + c] - b_cur.cov[r * 21 + c]).abs();
                assert!(delta < 1.0e-12, "spurious cabin P/V cov ({r},{c}) = {delta}");
            }
        }
    }

    // 3. Pose6 Woodbury vs Full21 exact Bayesian scalar plane update parity.
    let prior_var = 0.04_f64;
    let meas_var = 0.0025_f64;
    let prior_scale = 0.001_f64;
    let n_planes = 35usize;
    let residual = 0.02_f64;
    let inv_var = icp_core::scaled_plane_information(prior_scale, meas_var);

    let mut prior = LtSlamEskfState::default();
    for i in 0..21 {
        prior.cov[i * 21 + i] = 1.0e-6;
    }
    prior.cov[5 * 21 + 5] = prior_var;

    let mut hth = [0.0_f64; 36];
    let mut htr = [0.0_f64; 6];
    hth[5 * 6 + 5] = (n_planes as f64) * inv_var;
    htr[5] = -(n_planes as f64) * inv_var * residual;

    let mut s_pose6 = prior;
    let mut ux6 = [0.0_f64; 21];
    let mut kx6 = [0.0_f64; 126];
    let mut pi6 = [0.0_f64; 441];
    esekf::pose6_iter_step(&prior, &mut s_pose6, &hth, &htr, prior_scale, &mut ux6, &mut kx6, &mut pi6).unwrap();
    esekf::pose6_finalize_cov(&ux6, &pi6, &kx6, &mut s_pose6.cov).unwrap();

    let mut h_full = vec![0.0_f64; n_planes * 21];
    for r in 0..n_planes {
        h_full[r * 21 + 5] = 1.0;
    }
    let z_full = vec![residual; n_planes];
    let iv_full = vec![inv_var; n_planes];
    let mut s_full = prior;
    let mut ux21 = [0.0_f64; 21];
    let mut p_full = [0.0_f64; 441];
    esekf::full21_iter_step(&prior, &mut s_full, &h_full, &z_full, &iv_full, n_planes, prior_scale, &mut ux21, &mut p_full).unwrap();

    let precision_sum = (n_planes as f64) / meas_var;
    let expected_post_var = 1.0 / (1.0 / prior_var + precision_sum);
    let expected_dz = -residual * precision_sum * expected_post_var;
    assert!((s_pose6.p[2] - expected_dz).abs() < 1.0e-12);
    assert!((s_pose6.cov[5 * 21 + 5] - expected_post_var).abs() < 1.0e-12);
    assert!((s_full.p[2] - expected_dz).abs() < 1.0e-12);
    assert!((p_full[5 * 21 + 5] - expected_post_var).abs() < 1.0e-12);

    // 4. Joseph-form ZUPT update preserves symmetry and matches analytic conditional Gaussian.
    let mut st = LtSlamEskfState::default();
    st.vz = 0.35;
    st.az = -0.12;
    st.in_elevator = 1;
    for i in 0..21 {
        st.cov[i * 21 + i] = 0.04;
    }
    st.cov[esekf::STATE_VZ * 21 + esekf::STATE_VZ] = 0.16;
    st.cov[esekf::STATE_AZ * 21 + esekf::STATE_AZ] = 0.09;
    let mut h_zupt = [0.0_f64; 2 * 21];
    h_zupt[esekf::STATE_VZ] = 1.0;
    h_zupt[21 + esekf::STATE_AZ] = 1.0;
    let r_zupt = [-st.vz, -st.az];
    let r_cov = [1.0e-5, 0.0, 0.0, 1.0e-4];
    esekf::joseph_update(&mut st, 2, &h_zupt, &r_zupt, &r_cov).unwrap();
    assert!(st.vz.abs() < 1.0e-3 && st.az.abs() < 1.0e-3);
    for r in 0..21 {
        for c in 0..21 {
            assert!((st.cov[r * 21 + c] - st.cov[c * 21 + r]).abs() < 1.0e-14);
        }
    }
}

#[test]
fn bench_spatial_grid_100k_and_esekf_latencies() {
    const N_MAP: usize = 100_000;
    const N_INSERT: usize = 2_000;
    const N_KNN: usize = 2_000;

    let mut rng = 0x5EED_1234_ABCD_EF01u64;
    let mut next_f32 = || -> f32 {
        rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((rng >> 40) as f32) / ((1u32 << 24) as f32)
    };

    let mut map_pts = Vec::with_capacity(N_MAP);
    for _ in 0..N_MAP {
        map_pts.push(make_ikd_pt(
            next_f32() * 80.0 - 40.0,
            next_f32() * 80.0 - 40.0,
            next_f32() * 6.0 - 1.0,
        ));
    }
    let mut insert_pts = Vec::with_capacity(N_INSERT);
    for _ in 0..N_INSERT {
        insert_pts.push(make_ikd_pt(
            next_f32() * 80.0 - 40.0,
            next_f32() * 80.0 - 40.0,
            next_f32() * 6.0 - 1.0,
        ));
    }

    let mut store = SpatialPointGrid::new(0.5).unwrap();

    let t_build = Instant::now();
    store.build(&map_pts);
    let build_ms = t_build.elapsed().as_secs_f64() * 1.0e3;
    assert_eq!(store.valid_num(), N_MAP);

    let t_knn = Instant::now();
    let mut out_pts = [LtSlamPoint::default(); 5];
    let mut out_d2 = [0.0_f32; 5];
    let mut total_found = 0usize;
    for q in &insert_pts[..N_KNN] {
        total_found += store.nearest_search([q.x, q.y, q.z], 5, 25.0, &mut out_pts, &mut out_d2);
    }
    let knn_ms = t_knn.elapsed().as_secs_f64() * 1.0e3;
    assert!(total_found >= N_KNN * 4);

    let t_ins = Instant::now();
    store.add_points(&insert_pts, true);
    let ins_ms = t_ins.elapsed().as_secs_f64() * 1.0e3;

    // ESEKF propagation + Pose6 Woodbury step + Joseph update latency over 1000 runs.
    const ESEKF_RUNS: usize = 1_000;
    let noise = LtSlamEskfNoise::default();
    let mut st = LtSlamEskfState::default();
    for i in 0..21 {
        st.cov[i * 21 + i] = 0.01;
    }
    let t_pred = Instant::now();
    for _ in 0..ESEKF_RUNS {
        st = esekf::predict(&st, [0.1, -0.05, 9.81], [0.02, -0.01, 0.15], 0.005, 1.0, &noise).unwrap();
    }
    let pred_us = t_pred.elapsed().as_secs_f64() * 1.0e6 / (ESEKF_RUNS as f64);

    let prior = st;
    let mut hth = [0.0_f64; 36];
    for i in 0..6 {
        hth[i * 6 + i] = 500.0;
    }
    let htr = [0.1, -0.05, 0.02, 0.3, -0.2, 0.4];
    let mut ux = [0.0_f64; 21];
    let mut kx = [0.0_f64; 126];
    let mut pi = [0.0_f64; 441];
    let mut cov_out = [0.0_f64; 441];
    let t_p6 = Instant::now();
    for _ in 0..ESEKF_RUNS {
        let mut sn = prior;
        esekf::pose6_iter_step(&prior, &mut sn, &hth, &htr, 0.001, &mut ux, &mut kx, &mut pi).unwrap();
        esekf::pose6_finalize_cov(&ux, &pi, &kx, &mut cov_out).unwrap();
    }
    let p6_us = t_p6.elapsed().as_secs_f64() * 1.0e6 / (ESEKF_RUNS as f64);

    let mut h_vel = [0.0_f64; 3 * 21];
    h_vel[esekf::STATE_V] = 1.0;
    h_vel[21 + esekf::STATE_V + 1] = 1.0;
    h_vel[42 + esekf::STATE_V + 2] = 1.0;
    let r_vel = [-0.02, 0.01, -0.01];
    let r_cov = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4];
    let t_jos = Instant::now();
    for _ in 0..ESEKF_RUNS {
        let mut sj = prior;
        esekf::joseph_update(&mut sj, 3, &h_vel, &r_vel, &r_cov).unwrap();
    }
    let jos_us = t_jos.elapsed().as_secs_f64() * 1.0e6 / (ESEKF_RUNS as f64);

    println!(
        "\n[lingtu_slam_core Wave-3 SpatialPointGrid 100k & ESEKF Benchmark]\n  \
         SpatialPointGrid Build ({N_MAP} pts): {build_ms:.2} ms\n  \
         SpatialPointGrid 5-NN ({N_KNN} queries in {N_MAP}-pt map): {knn_ms:.2} ms ({:.2} us/query)\n  \
         SpatialPointGrid Add_Points downsample ({N_INSERT} pts): {ins_ms:.2} ms ({:.2} us/pt)\n  \
         ESEKF predict (21-state): {pred_us:.2} us/step\n  \
         ESEKF Pose6 Woodbury + cov finalize: {p6_us:.2} us/step\n  \
         ESEKF Joseph update (M=3, 21-state): {jos_us:.2} us/step",
        knn_ms * 1000.0 / (N_KNN as f64),
        ins_ms * 1000.0 / (N_INSERT as f64),
    );
}

#[test]
fn ikdmap_octree_plane_refresh_pruning_and_hybrid_buckets() {
    let mut cfg = LtSlamIkdMapConfig::default();
    cfg.local_map_cube_len = 10.0;
    cfg.local_map_detect_range = 1.0;
    cfg.local_map_move_threshold = 1.5;
    let mut map = IkdMap::new(cfg).unwrap();
    assert!(map.init(0.01));

    // 1. Two distinct parallel horizontal planes in one 1 m root cell must stay distinct.
    let mut parallel_pts = Vec::new();
    for z in [0.2_f32, 0.8_f32] {
        for ix in 0..3 {
            for iy in 0..3 {
                parallel_pts.push(make_ikd_pt(
                    0.2 + ix as f32 * 0.1,
                    0.2 + iy as f32 * 0.1,
                    z,
                ));
            }
        }
    }
    let mut covs = vec![0.0_f64; parallel_pts.len() * 9];
    for i in 0..parallel_pts.len() {
        covs[i * 9] = 0.0016;
        covs[i * 9 + 4] = 0.0016;
        covs[i * 9 + 8] = 0.0016;
    }
    let add_res = map.add(&parallel_pts, Some(&covs)).unwrap();
    assert_eq!(add_res.was_initial_build, 1);
    assert_eq!(map.valid_num(), 18);
    assert_eq!(map.covariance_count(), 18);

    let q = make_ikd_pt(0.3, 0.3, 0.21);
    let planes = map.plane_candidates_single(&q, &[], 0.05);
    assert_eq!(planes.len(), 2);
    assert!(planes.iter().any(|p| (p.center[2] - 0.2).abs() < 1e-6 && p.support_points == 9));
    assert!(planes.iter().any(|p| (p.center[2] - 0.8).abs() < 1e-6 && p.support_points == 9));
    assert_eq!(map.plane_cache_root_count(), 1);
    assert_eq!(map.point_bucket_count(), 0);

    // 2. Collinear points stay non-planar and lazily allocate hybrid point buckets only when requested.
    map.reset();
    assert_eq!(map.plane_cache_root_count(), 0);
    assert_eq!(map.covariance_count(), 0);
    let line_pts: Vec<LtSlamPoint> = (0..12)
        .map(|i| make_ikd_pt(0.1 + 0.06 * i as f32, 0.2, 0.3))
        .collect();
    map.add(&line_pts, None).unwrap();
    let batch_no_hybrid = map
        .plane_candidates_batch(&[make_ikd_pt(0.2, 0.2, 0.3)], &[], &[0, 0], &[1], 0.05, false)
        .unwrap();
    assert!(batch_no_hybrid.planes.is_empty());
    assert!(batch_no_hybrid.point_buckets.is_empty());
    assert_eq!(map.point_bucket_count(), 0);

    let batch_hybrid = map
        .plane_candidates_batch(&[make_ikd_pt(0.2, 0.2, 0.3)], &[], &[0, 0], &[1], 0.05, true)
        .unwrap();
    assert!(batch_hybrid.planes.is_empty());
    assert!(!batch_hybrid.point_buckets.is_empty());
    assert!(map.point_bucket_count() > 0);

    // 3. Adding a second parallel line matures the cell into a plane and drops point buckets.
    let line_pts_2: Vec<LtSlamPoint> = (0..12)
        .map(|i| make_ikd_pt(0.1 + 0.06 * i as f32, 0.5, 0.3))
        .collect();
    map.add(&line_pts_2, None).unwrap();
    let batch_mature = map
        .plane_candidates_batch(&[make_ikd_pt(0.2, 0.2, 0.3)], &[], &[0, 0], &[1], 0.05, true)
        .unwrap();
    assert!(!batch_mature.planes.is_empty());
    assert!(batch_mature.point_buckets.is_empty());
    assert_eq!(map.point_bucket_count(), 0);

    // 4. Local-cube `remove_far` purges out-of-cube geometry, covariances, and roots.
    let (_, cnt0) = map.remove_far([0.0, 0.0, 0.0]);
    assert_eq!(cnt0, 0);
    let (_, cnt1) = map.remove_far([4.5, 0.0, 0.0]);
    assert_eq!(cnt1, 1);
}

#[test]
fn correspondence_localizability_hybrid_and_batch_esekf_parity() {
    // 1. Localizability: corridor has 1 unobservable longitudinal translation DOF in IMU x.
    let mut corridor_h = Vec::new();
    for axis in [1usize, 1, 2] {
        for a in -3..=3 {
            for b in -3..=3 {
                let mut p = [0.0_f64; 3];
                p[axis] = 2.0;
                p[(axis + 1) % 3] = (a as f64) * 0.5;
                p[(axis + 2) % 3] = (b as f64) * 0.5;
                let mut n = [0.0_f64; 3];
                n[axis] = 1.0;
                let c = math::cross3(p, n);
                corridor_h.extend_from_slice(&[c[0], c[1], c[2], n[0], n[1], n[2]]);
            }
        }
    }
    let n_rows = corridor_h.len() / 6;
    let weights = vec![1.0_f64; n_rows];
    let eye_rm = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    let loc = correspondence::analyze_localizability(&corridor_h, &weights, n_rows, &eye_rm);
    assert_eq!(loc.available, 1);
    assert_eq!(loc.detected, 1);
    assert_eq!(loc.degenerate_dof_count, 1);
    assert_eq!(loc.categories[0], LT_SLAM_LOCALIZABILITY_UNOBSERVABLE);
    assert!(loc.principal_directions[3].abs() > 0.999999);
    assert!(!loc.condition_number.is_finite());

    // 2. Hybrid point gate and coincident rejection.
    let g_id = correspondence::hybrid_point_gate_squared(
        [10.0, 0.0, 0.0],
        [1.0, 0.0, 0.0, 0.0],
        [0.0; 3],
        0.5,
    );
    assert!((g_id - 1.5625).abs() < 1e-15);
    let tgt = LtSlamHybridMapPoint {
        position: [1.0, 2.0, 3.0],
        covariance: [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001],
    };
    let sc = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001];
    match correspondence::linearize_hybrid_point(tgt.position, &tgt, &sc, 0.1, 0.05) {
        correspondence::LinearizeResult::Rejected {
            residual,
            coincident,
        } => {
            assert!(residual.is_finite() && coincident);
        }
        _ => panic!("coincident point must be rejected"),
    }

    // 3. Batch scan-to-map evaluation reproduces exact scalar Bayesian Pose6 + Full21 posterior.
    let mut map = IkdMap::new(LtSlamIkdMapConfig::default()).unwrap();
    map.init(0.01);
    let mut target_pts = Vec::new();
    let mut query_pts = Vec::new();
    for ix in -3..=3 {
        for iy in -2..=2 {
            target_pts.push(make_ikd_pt(ix as f32 * 0.3, iy as f32 * 0.3, 1.0));
            query_pts.push(make_ikd_pt(ix as f32 * 0.3, iy as f32 * 0.3, 1.02));
        }
    }
    map.add(&target_pts, None).unwrap();

    let extrinsic = LtSlamExtrinsic {
        r_il: eye_rm,
        t_il: [0.0; 3],
    };
    let mut cache = ScanMatchCache::new();
    cache.prepare(&query_pts, &extrinsic).unwrap();

    let meas_var = 0.001_f64;
    let mut prior = LtSlamEskfState::default();
    for i in 0..21 {
        prior.cov[i * 21 + i] = 1.0e-6;
    }
    prior.cov[5 * 21 + 5] = 0.04;

    let params = LtSlamMatchParams {
        lidar_prior_scale: meas_var,
        ..Default::default()
    };
    let eval = cache
        .evaluate_and_accumulate_pose6(&mut map, &prior, &params)
        .unwrap();
    assert_eq!(eval.effective_count, 35);
    assert_eq!(eval.plane_match_count, 35);
    assert_eq!(eval.point_match_count, 0);

    let mut s_pose6 = prior;
    let mut ux = [0.0_f64; 21];
    let mut kx = [0.0_f64; 126];
    let mut pi = [0.0_f64; 441];
    esekf::pose6_iter_step(
        &prior,
        &mut s_pose6,
        &eval.hth_rm,
        &eval.htr,
        meas_var,
        &mut ux,
        &mut kx,
        &mut pi,
    )
    .unwrap();
    esekf::pose6_finalize_cov(&ux, &pi, &kx, &mut s_pose6.cov).unwrap();

    let mut s_full = prior;
    let mut ux21 = [0.0_f64; 21];
    let mut p_full = [0.0_f64; 441];
    cache
        .full21_iter_step(&prior, &mut s_full, meas_var, &mut ux21, &mut p_full)
        .unwrap();

    let residual = (1.02_f32 as f64) - 1.0;
    let precision_sum = 35.0 / meas_var;
    let expected_post = 1.0 / (1.0 / 0.04 + precision_sum);
    let expected_dz = -residual * precision_sum * expected_post;
    assert!((s_pose6.p[2] - expected_dz).abs() < 1.0e-10);
    assert!((s_pose6.cov[5 * 21 + 5] - expected_post).abs() < 1.0e-10);
    assert!((s_full.p[2] - expected_dz).abs() < 1.0e-10);
    assert!((p_full[5 * 21 + 5] - expected_post).abs() < 1.0e-10);
}

#[test]
fn bench_ikdmap_3k_scan_to_100k_map_correspondence() {
    const N_MAP_TARGET: usize = 100_000;
    const N_SCAN: usize = 3_000;
    const WARM_RUNS: usize = 20;

    // Synthesize realistic 100k-point structured indoor corridor + rooms map
    // (floor, ceiling, and vertical walls) so probability-plane fitting succeeds across cells.
    let mut map_pts = Vec::with_capacity(N_MAP_TARGET);
    let mut rng = 0x51A0_2026_CAFE_1234u64;
    let mut next_f32 = || -> f32 {
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((rng >> 40) as f32) / ((1u32 << 24) as f32)
    };

    // Floor (z=0), ceiling (z=3.0), two walls (y=-6.0, y=6.0), two end walls (x=-25.0, x=25.0).
    for i in 0..N_MAP_TARGET {
        let noise = (next_f32() - 0.5) * 0.004;
        let pt = match i % 6 {
            0 | 1 => make_ikd_pt(next_f32() * 50.0 - 25.0, next_f32() * 12.0 - 6.0, noise),
            2 => make_ikd_pt(
                next_f32() * 50.0 - 25.0,
                next_f32() * 12.0 - 6.0,
                3.0 + noise,
            ),
            3 => make_ikd_pt(
                next_f32() * 50.0 - 25.0,
                -6.0 + noise,
                next_f32() * 3.0,
            ),
            4 => make_ikd_pt(
                next_f32() * 50.0 - 25.0,
                6.0 + noise,
                next_f32() * 3.0,
            ),
            _ => {
                let wall_x = if (i / 6) % 2 == 0 { -25.0 } else { 25.0 };
                make_ikd_pt(
                    wall_x + noise,
                    next_f32() * 12.0 - 6.0,
                    next_f32() * 3.0,
                )
            }
        };
        map_pts.push(pt);
    }

    let mut map_covs = vec![0.0_f64; map_pts.len() * 9];
    for i in 0..map_pts.len() {
        map_covs[i * 9] = 0.0004;
        map_covs[i * 9 + 4] = 0.0004;
        map_covs[i * 9 + 8] = 0.0004;
    }

    let mut map = IkdMap::new(LtSlamIkdMapConfig::default()).unwrap();
    map.init(0.2);
    let t_build = Instant::now();
    map.add(&map_pts, Some(&map_covs)).unwrap();
    let build_ms = t_build.elapsed().as_secs_f64() * 1e3;

    // Synthesize 3,000-point downsampled LiDAR scan near origin observing floor, ceiling & walls.
    let mut scan_pts = Vec::with_capacity(N_SCAN);
    for i in 0..N_SCAN {
        let jitter = (next_f32() - 0.5) * 0.01;
        let pt = match i % 5 {
            0 | 1 => make_ikd_pt(
                next_f32() * 24.0 - 12.0,
                next_f32() * 11.0 - 5.5,
                0.015 + jitter,
            ),
            2 => make_ikd_pt(
                next_f32() * 24.0 - 12.0,
                next_f32() * 11.0 - 5.5,
                3.01 + jitter,
            ),
            3 => make_ikd_pt(
                next_f32() * 24.0 - 12.0,
                -5.98 + jitter,
                next_f32() * 2.8 + 0.1,
            ),
            _ => make_ikd_pt(
                next_f32() * 24.0 - 12.0,
                6.02 + jitter,
                next_f32() * 2.8 + 0.1,
            ),
        };
        scan_pts.push(pt);
    }

    let extrinsic = LtSlamExtrinsic {
        r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        t_il: [0.11, 0.0, 0.05],
    };
    let mut state = LtSlamEskfState::default();
    for i in 0..21 {
        state.cov[i * 21 + i] = 0.002;
    }
    let mut params = LtSlamMatchParams {
        hybrid_enabled: 1,
        correspondence_pruning_enabled: 1,
        kd_research_en: 1,
        ..Default::default()
    };

    let mut cache = ScanMatchCache::new();
    cache.prepare(&scan_pts, &extrinsic).unwrap();

    // Cold pass: builds & caches all touched 1 m octree roots in parallel.
    let t_cold = Instant::now();
    let cold_eval = cache
        .evaluate_and_accumulate_pose6(&mut map, &state, &params)
        .unwrap();
    let cold_ms = t_cold.elapsed().as_secs_f64() * 1e3;
    let cached_roots = map.plane_cache_root_count();
    assert!(cold_eval.effective_count > 2_000, "expected >2000 matches, got {}", cold_eval.effective_count);

    // Warm passes: steady-state 10 Hz scan-to-map KNN + plane association + HTH accumulation.
    let t_warm = Instant::now();
    let mut last_eval = cold_eval;
    for _ in 0..WARM_RUNS {
        last_eval = cache
            .evaluate_and_accumulate_pose6(&mut map, &state, &params)
            .unwrap();
    }
    let warm_ms = t_warm.elapsed().as_secs_f64() * 1e3 / (WARM_RUNS as f64);

    // Relinearize-only pass (`kd_research_en = 0`).
    params.kd_research_en = 0;
    params.iteration_index = 1;
    state.p[2] = -0.005;
    let t_relin = Instant::now();
    for _ in 0..WARM_RUNS {
        last_eval = cache
            .evaluate_and_accumulate_pose6(&mut map, &state, &params)
            .unwrap();
    }
    let relin_ms = t_relin.elapsed().as_secs_f64() * 1e3 / (WARM_RUNS as f64);

    // 6-DoF Localizability eigensolve on matched rows.
    let eye_rm = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    let t_loc = Instant::now();
    let mut loc = LtSlamLocalizabilityResult::default();
    for _ in 0..WARM_RUNS {
        loc = cache.analyze_localizability(&eye_rm);
    }
    let loc_us = t_loc.elapsed().as_secs_f64() * 1e6 / (WARM_RUNS as f64);
    assert_eq!(loc.available, 1);

    // Incremental `IkdMap::add` with 2,000 new scan points (KNN filter + tree update + dirty roots).
    let t_add = Instant::now();
    let add_inc = map.add(&scan_pts[..2_000], None).unwrap();
    let add_ms = t_add.elapsed().as_secs_f64() * 1e3;

    println!(
        "\n[lingtu_slam_core Wave-5 IkdMap + Batch Correspondence Benchmark (3k scan vs 100k map)]\n  \
         IkdMap initial build (100k pts + covs): {build_ms:.2} ms\n  \
         Batch eval + cold octree plane refresh ({N_SCAN} pts -> {} eff / {} planes / {} pts, {cached_roots} roots): {cold_ms:.2} ms\n  \
         Batch eval + Pose6 HTH warm cache (avg {WARM_RUNS} runs): {warm_ms:.2} ms\n  \
         Relinearize-only + Pose6 HTH ({} eff, avg {WARM_RUNS} runs): {relin_ms:.3} ms\n  \
         Localizability 6x6 eigensolve ({} rows): {loc_us:.1} us\n  \
         IkdMap incremental add (2k pts -> {} submitted): {add_ms:.2} ms",
        cold_eval.effective_count,
        cold_eval.plane_match_count,
        cold_eval.point_match_count,
        last_eval.effective_count,
        last_eval.effective_count,
        add_inc.submitted_count,
    );
}

// Multi-start planar seed verifier: single/4-thread bit-for-bit parity, outside-search rejection, and cancel.
#[test]
fn seed_verify() {
    let mut target = Vec::new();
    for i in 0..45 {
        for j in 0..20 {
            let x = -2.0_f32 + (i as f32) * 0.13;
            let y = -1.6_f32;
            let z = -0.4_f32 + (j as f32) * 0.13;
            target.extend_from_slice(&[x, y, z]);
            let y2 = -1.6_f32 + (i as f32) * 0.098;
            target.extend_from_slice(&[-2.0_f32, y2, z]);
            let yf = -1.6_f32 + (j as f32) * 0.21;
            target.extend_from_slice(&[x, yf, -0.4_f32]);
        }
    }
    let count = target.len() / 3;
    let tree = FlatKdTree::build(&target, count);
    let mut bmin = [f32::INFINITY; 3];
    let mut bmax = [f32::NEG_INFINITY; 3];
    for c in target.chunks_exact(3) {
        for a in 0..3 {
            bmin[a] = bmin[a].min(c[a]);
            bmax[a] = bmax[a].max(c[a]);
        }
    }
    let yaw = 0.05_f32;
    let (cy, sy) = (yaw.cos(), yaw.sin());
    let tx = -0.22_f32;
    let ty = -0.29_f32;
    let tz = 0.04_f32;
    let mut source = Vec::with_capacity(target.len());
    for c in target.chunks_exact(3) {
        let dx = c[0] - tx;
        let dy = c[1] - ty;
        let dz = c[2] - tz;
        source.extend_from_slice(&[cy * dx + sy * dy, -sy * dx + cy * dy, dz]);
    }
    let identity: [f32; 16] = [
        1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
    ];
    let mut cfg = LtSlamIcpSeedConfig {
        correspondence_distance_m: 0.2,
        coarse_distance_m: 0.6,
        max_seed_mse: 0.0144,
        min_overlap_ratio: 0.80,
        max_xy_m: 0.75,
        max_z_m: 0.15,
        max_yaw_rad: std::f64::consts::PI / 12.0,
        coarse_max_iterations: 40,
        fine_max_iterations: 20,
        num_threads: 1,
        _pad: 0,
    };
    let r1 = icp_core::verify_seed_planar(
        &tree, &source, count, &target, count, &identity, bmin, bmax, &cfg, &|| false,
    )
    .unwrap();
    assert_eq!(r1.status, LT_SLAM_SEED_OK);
    assert!((r1.transform_col_major[12] - tx).abs() < 0.03);
    assert!((r1.transform_col_major[13] - ty).abs() < 0.03);
    assert!((r1.transform_col_major[14] - tz).abs() < 0.02);

    cfg.num_threads = 4;
    let r4 = icp_core::verify_seed_planar(
        &tree, &source, count, &target, count, &identity, bmin, bmax, &cfg, &|| false,
    )
    .unwrap();
    assert_eq!(r1.status, r4.status);
    assert_eq!(r1.transform_col_major, r4.transform_col_major);
    assert_eq!(r1.fitness_score, r4.fitness_score);
    assert_eq!(r1.inliers, r4.inliers);
    assert_eq!(r1.evaluated_points, r4.evaluated_points);
    assert_eq!(r1.pos_cov_trace, r4.pos_cov_trace);

    let mut outside = identity;
    outside[12] = tx + 0.9;
    outside[13] = ty;
    outside[14] = tz;
    let r_out = icp_core::verify_seed_planar(
        &tree, &source, count, &target, count, &outside, bmin, bmax, &cfg, &|| false,
    )
    .unwrap();
    assert_eq!(r_out.status, LT_SLAM_SEED_OUTSIDE_SEARCH);

    let r_cancel = icp_core::verify_seed_planar(
        &tree, &source, count, &target, count, &identity, bmin, bmax, &cfg, &|| true,
    )
    .unwrap();
    assert_eq!(r_cancel.status, LT_SLAM_SEED_CANCELLED);
}

// SpatialChunkStore cold write, warm manifest hit, LRU eviction, radius filter, and nearest tile.
#[test]
fn chunk_store_io() {
    let dir = std::env::temp_dir().join(format!(
        "lingtu-slam-chunk-test-{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let pcd = dir.join("map.pcd");
    std::fs::write(&pcd, b"dummy pcd stamp").unwrap();

    let mut pts = Vec::new();
    for tx in 0..5 {
        for i in 0..20 {
            pts.push(LtSlamChunkPoint {
                x: (tx as f32) * 20.0 + (i as f32) * 0.5,
                y: 2.0,
                z: 0.5,
                intensity: i as f32,
            });
        }
    }
    let mut cold = ChunkStore::new(4);
    assert!(cold.try_open_manifest(&pcd, 20.0, 50).unwrap().is_none());
    let (meta, chunked) = cold.build_from_points(&pcd, &pts, 20.0, 50).unwrap();
    assert!(chunked);
    assert_eq!(meta.point_count, 100);
    assert_eq!(cold.total_tile_count(), 5);

    let mut warm = ChunkStore::new(4);
    let warm_meta = warm.try_open_manifest(&pcd, 20.0, 50).unwrap().unwrap();
    assert_eq!(warm_meta.point_count, 100);

    let est = warm.estimate_radius_points(0.0, 2.0, 10.0);
    let mut buf = vec![LtSlamChunkPoint::default(); est];
    let got = warm.load_radius(0.0, 2.0, 10.0, &mut buf).unwrap();
    assert!(got > 0 && got < 100);
    for p in &buf[..got] {
        assert!(((p.x as f64).hypot((p.y as f64) - 2.0)) <= 12.01);
    }

    // Touch all 5 tiles with max_cached_tiles=4 to verify LRU eviction keeps <= 4 cached.
    let mut all = vec![LtSlamChunkPoint::default(); 200];
    let _ = warm.load_radius(45.0, 2.0, 80.0, &mut all).unwrap();
    assert!(warm.cached_tile_count() <= 4);

    let (nx, ny) = warm.nearest_tile_center(82.0, 1.0).unwrap();
    assert!((nx - 90.0).abs() < 1e-6 && (ny - 10.0).abs() < 1e-6);
    let _ = std::fs::remove_dir_all(&dir);
}

// Gravity tilt injection, poses.txt endpoint order, and saved-pose ambiguity rejection.
#[test]
fn reloc_pose_policy() {
    let roll = 0.12_f64;
    let pitch = -0.08_f64;
    let yaw = 0.5_f64;
    let (sr, cr) = (0.5 * roll).sin_cos();
    let (sp, cp) = (0.5 * pitch).sin_cos();
    let (sy, cy) = (0.5 * yaw).sin_cos();
    let odom = LtSlamPose3d {
        x: 1.0,
        y: -2.0,
        z: 0.3,
        qw: cy * cp * cr + sy * sp * sr,
        qx: cy * cp * sr - sy * sp * cr,
        qy: cy * sp * cr + sy * cp * sr,
        qz: sy * cp * cr - cy * sp * sr,
    };
    let guess = LtSlamPose3d {
        x: 5.0,
        y: 6.0,
        z: 0.4,
        qw: 1.0,
        qx: 0.0,
        qy: 0.0,
        qz: 0.0,
    };
    let tilted = reloc_core::with_measured_tilt(&reloc_core::pose_to_matrix(&guess), &odom);
    let (mb, mo) = reloc_core::compose_map_odom(&tilted, &odom);
    assert!((mb.x - 5.0).abs() < 1e-5 && (mb.y - 6.0).abs() < 1e-5);
    assert!(mo.qx.abs() < 1e-5 && mo.qy.abs() < 1e-5);

    let parsed = reloc_core::parse_saved_pose_candidates_str(
        "s0.pcd 1 2 0 1 0 0 0\ns1.pcd 3 4 0 1 0 0 0\ns2.pcd 5 6 0 1 0 0 0\n",
    );
    assert_eq!(parsed.len(), 2);
    assert_eq!(parsed[0].x, 5.0);
    assert_eq!(parsed[1].x, 1.0);

    let c0 = LtSlamSavedCandidateEval {
        map_body_col_major: tilted,
        quality: 0.008,
        status: LT_SLAM_CANDIDATE_OK,
        _pad: [0; 7],
    };
    let mut far = tilted;
    far[12] += 2.0;
    let c1 = LtSlamSavedCandidateEval {
        map_body_col_major: far,
        quality: 0.004,
        status: LT_SLAM_CANDIDATE_OK,
        _pad: [0; 7],
    };
    let amb = reloc_core::select_saved_pose_candidate(&[c0, c1], &odom);
    assert_eq!(amb.status, LT_SLAM_SAVED_SELECT_AMBIGUOUS);

    let mut near = tilted;
    near[12] += 0.1;
    let c2 = LtSlamSavedCandidateEval {
        map_body_col_major: near,
        quality: 0.004,
        status: LT_SLAM_CANDIDATE_OK,
        _pad: [0; 7],
    };
    let picked = reloc_core::select_saved_pose_candidate(&[c0, c2], &odom);
    assert_eq!(picked.status, LT_SLAM_SAVED_SELECT_OK);
    assert_eq!(picked.selected_index, 1);
}

// Elevator door hold/motion/duplicate guards, mode enter/exit covariance, ZUPT continuity, and self-exit FSM.
#[test]
fn elevator_door_and_exit() {
    let mut door = elevator::DoorDetector::new();
    let cfg = LtSlamDoorConfig {
        filter_percent: 0.06,
        dist_threshold: 3.0,
        cooldown_time: 5.0,
        time_threshold: 2.0,
        entry_motion_m: 0.15,
        elevator_enable: 1,
        door_detector_enable: 1,
        _pad: [0; 6],
    };
    let closed_pts = [1.5_f32, 0.0, 0.0, 1.8, 0.0, 0.0, 2.0, 0.0, 0.0];
    let open_pts = [6.0_f32, 0.0, 0.0, 6.5, 0.0, 0.0, 7.0, 0.0, 0.0];

    let o0 = door.process(&closed_pts, 3, 10.0, [0.0; 3], false, false, true, &cfg);
    assert_eq!(o0.trigger_enter, 0);
    assert!((o0.filtered_max_distance - 2.0).abs() < 1e-5);
    // Moving more than entry_motion_m resets the hold start time.
    let o_move = door.process(&closed_pts, 3, 11.5, [0.5, 0.0, 0.0], false, false, true, &cfg);
    assert_eq!(o_move.trigger_enter, 0);
    let o_early = door.process(&closed_pts, 3, 12.5, [0.5, 0.0, 0.0], false, false, true, &cfg);
    assert_eq!(o_early.trigger_enter, 0);
    // Duplicate timestamp must not advance hold.
    let o_dup = door.process(&closed_pts, 3, 12.5, [0.5, 0.0, 0.0], false, false, true, &cfg);
    assert_eq!(o_dup.trigger_enter, 0);
    // 2.0 s hold from t=11.5 completes at t=13.6.
    let o_trig = door.process(&closed_pts, 3, 13.6, [0.5, 0.0, 0.0], false, false, true, &cfg);
    assert_eq!(o_trig.trigger_enter, 1);

    let mut st = LtSlamEskfState::default();
    for i in 0..21 {
        st.cov[i * 21 + i] = 0.25;
    }
    door.mode_enter(&mut st);
    assert_eq!(st.in_elevator, 1);
    assert_eq!(st.z, 0.0);
    assert!((st.cov[18 * 21 + 18] - 1e-4).abs() < 1e-12);
    assert!((st.cov[20 * 21 + 20] - 1e-3).abs() < 1e-12);

    // ZUPT reduces vz/az and carries the world pose delta into world_from_odom.
    st.p = [1.0, 2.0, 0.5];
    st.z = 3.2;
    st.vz = 0.04;
    st.az = -0.02;
    st.cov[18 * 21 + 19] = 0.002;
    st.cov[19 * 21 + 18] = 0.002;
    let z_before = st.p[2] + st.z;
    let mut wo = [
        1.0, 0.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0, //
        0.0, 0.0, 0.0, 1.0,
    ];
    elevator::apply_zupt_z(&mut st, Some(&mut wo)).unwrap();
    assert!(st.vz.abs() < 0.01);
    assert!(st.az.abs() < 0.01);
    let z_after = st.p[2] + st.z;
    assert!((st.z - 3.2).abs() > 1e-4);
    assert!((wo[14] - (z_after - z_before)).abs() < 1e-10);

    // Mode exit folds z into p.z, vz into v.z, and propagates J*P*J^T for v.z + vz.
    let p2_before_exit = st.p[2];
    st.v[2] = 0.1;
    st.vz = 0.4;
    st.z = 3.5;
    st.cov[8 * 21 + 8] = 0.10;
    st.cov[19 * 21 + 19] = 0.05;
    st.cov[8 * 21 + 19] = 0.02;
    st.cov[19 * 21 + 8] = 0.02;
    elevator::mode_exit(&mut st);
    assert_eq!(st.in_elevator, 0);
    assert!((st.p[2] - (p2_before_exit + 3.5)).abs() < 1e-12);
    assert!((st.v[2] - 0.5).abs() < 1e-12);
    assert!((st.cov[8 * 21 + 8] - 0.19).abs() < 1e-12);
    assert!((st.cov[20 * 21 + 20] - 1e-2).abs() < 1e-12);
    // Open scan re-arms automatic entry after exit.
    let o_open = door.process(&open_pts, 3, 20.0, [0.5, 0.0, 0.0], false, false, true, &cfg);
    assert!((o_open.filtered_max_distance - 7.0).abs() < 1e-5);

    // Self-exit 5-phase cycle + IMU continuity invalidation recovery.
    let mut fsm = elevator::SelfExitMachine::new(10);
    let scfg = LtSlamSelfExitConfig {
        waiting_zupt_vz_abs_thresh: 0.1,
        waiting_zupt_az_abs_thresh: 0.1,
        waiting_zupt_period_s: 3.0,
        elevator_enable: 1,
        zupt_enable: 1,
        waiting_zupt_enable: 1,
        self_exit_detector: 1,
        _pad: [0; 4],
    };
    let mut t = 1.0_f64;
    let mut step = |m: &mut elevator::SelfExitMachine, vel_z: f64, az: f64| {
        t += 0.1;
        m.process(
            &LtSlamSelfExitFrame {
                timestamp: t,
                acc_z: az,
                vel_z,
                state_az: az,
                in_elevator: 1,
                _pad: [0; 7],
            },
            &scfg,
        )
    };
    // Fill window while accelerating -> ACCELERATING.
    for i in 0..10 {
        let out = step(&mut fsm, 0.1 * (i as f64), 0.5);
        if i == 9 {
            assert_eq!(out.state, LT_SLAM_ELEV_PHASE_ACCELERATING);
        }
    }
    // Constant speed -> CONSTANT_SPEED.
    let mut last = LtSlamSelfExitOutput::default();
    for _ in 0..10 {
        last = step(&mut fsm, 1.0, 0.0);
    }
    assert_eq!(last.state, LT_SLAM_ELEV_PHASE_CONSTANT_SPEED);
    // Decelerate -> DECELERATING.
    for i in 0..5 {
        last = step(&mut fsm, 1.0 - 0.2 * (i as f64), -0.5);
    }
    assert_eq!(last.state, LT_SLAM_ELEV_PHASE_DECELERATING);
    // Stop -> STOP_CHECK, then hold 1.5 s -> stop_confirmed.
    let mut confirmed = false;
    for _ in 0..30 {
        last = step(&mut fsm, 0.0, 0.0);
        confirmed |= last.stop_confirmed != 0;
    }
    assert_eq!(last.state, LT_SLAM_ELEV_PHASE_STOP_CHECK);
    assert!(confirmed);
    // IMU gap during active ride rebuilds window into STOP_CHECK and re-confirms after 1.5 s.
    let inv = fsm.invalidate_imu_continuity();
    assert_eq!(inv.stop_check_confirmed, 0);
    let mut reconfirmed = false;
    for _ in 0..30 {
        last = step(&mut fsm, 0.0, 0.0);
        reconfirmed |= last.stop_confirmed != 0;
    }
    assert!(reconfirmed);
}

fn feed_self_exit_step(
    fsm: &mut elevator::SelfExitMachine,
    scfg: &LtSlamSelfExitConfig,
    timestamp: f64,
    vel_z: f64,
    state_az: f64,
    acc_z: f64,
) -> LtSlamSelfExitOutput {
    fsm.process(
        &LtSlamSelfExitFrame {
            timestamp,
            acc_z,
            vel_z,
            state_az,
            in_elevator: 1,
            _pad: [0; 7],
        },
        scfg,
    )
}

#[test]
fn waiting_zupt_liftoff_gate() {
    let mut fsm = elevator::SelfExitMachine::new(150);
    let scfg = LtSlamSelfExitConfig {
        waiting_zupt_vz_abs_thresh: 0.10,
        waiting_zupt_az_abs_thresh: 0.10,
        waiting_zupt_period_s: 3.0,
        elevator_enable: 1,
        zupt_enable: 1,
        waiting_zupt_enable: 1,
        self_exit_detector: 1,
        _pad: [0; 4],
    };

    // Genuine quiet waiting inside cabin: must hold >= 0.5 s before triggering once,
    // then wait waiting_zupt_period_s (3.0 s) before triggering again.
    let mut zupt_times = Vec::new();
    for i in 0..80 {
        let t = 22.0 + (i as f64) * 0.05;
        let out = feed_self_exit_step(&mut fsm, &scfg, t, 0.0, 0.0, 0.0);
        if out.apply_waiting_zupt != 0 {
            zupt_times.push(t);
        }
    }
    assert_eq!(zupt_times.len(), 2, "expected 2 waiting ZUPTs: {zupt_times:?}");
    assert!(zupt_times[0] >= 22.5 - 1e-6);
    assert!(zupt_times[1] - zupt_times[0] >= 3.0 - 1e-6);

    // Simulate Office1-style liftoff vibration followed by a momentary zero-crossing
    // shortly after the 3.0 s period expires: quiet hold must reset and block ZUPT.
    fsm.reset();
    for i in 0..20 {
        let t = 22.0 + (i as f64) * 0.05;
        let _ = feed_self_exit_step(&mut fsm, &scfg, t, 0.0, 0.0, 0.0);
    }
    // Liftoff onset excursion at t = 25.06..25.10 s resets hold.
    let _ = feed_self_exit_step(&mut fsm, &scfg, 25.06, -0.077, -0.170, -0.22);
    let _ = feed_self_exit_step(&mut fsm, &scfg, 25.10, -0.055, -0.120, -0.18);
    // Momentary zero-crossing 0.04..0.10 s later must NOT fire waiting_zupt.
    let bounce1 = feed_self_exit_step(&mut fsm, &scfg, 25.14, -0.025, 0.014, 0.01);
    let bounce2 = feed_self_exit_step(&mut fsm, &scfg, 25.16, -0.020, 0.010, 0.01);
    assert_eq!(bounce1.apply_waiting_zupt, 0);
    assert_eq!(bounce2.apply_waiting_zupt, 0);
}

// Verify ScaleAwareVoxelizer handles NaN curvature and signed zeros without panicking.
#[test]
fn voxel_nan_curvature_safe() {
    let mut cfg = LtSlamScaleVoxelConfig::default();
    cfg.initial_leaf = 0.25;
    let mut vox = ScaleAwareVoxelizer::new(cfg).unwrap();

    let pt = |x: f32, y: f32, intensity: f32, curvature: f32| LtSlamPoint {
        x,
        y,
        z: 0.0,
        intensity,
        normal_x: 0.0,
        normal_y: 0.0,
        normal_z: 1.0,
        curvature,
    };
    let pts = [
        pt(2.0, 0.0, 1.0, 5.0),
        pt(2.0, 1.0, 2.0, f32::NAN),
        pt(2.0, 2.0, 3.0, -0.0),
        pt(2.0, 3.0, 4.0, 0.0),
        pt(2.0, 4.0, 5.0, 1.5),
    ];
    let mut map_out = vec![LtSlamPoint::default(); pts.len()];
    let mut est_out = vec![LtSlamPoint::default(); pts.len()];
    let stats = vox.process_points(&pts, 1.0, 0.0, &mut map_out, &mut est_out).unwrap();
    assert_eq!(stats.mapping_count, 5);
    assert_eq!(stats.estimation_count, 5);
    assert!(stats.leaf_size.is_finite());

    let pos_neg0 = est_out[..stats.estimation_count]
        .iter()
        .position(|p| (p.intensity - 3.0).abs() < 1e-6)
        .unwrap();
    let pos_pos0 = est_out[..stats.estimation_count]
        .iter()
        .position(|p| (p.intensity - 4.0).abs() < 1e-6)
        .unwrap();
    assert!(pos_neg0 < pos_pos0, "signed zeros broke insertion tie order");
}

// Verify Pose6 and Full21 match to < 1e-11 under nonzero 3D rotation error and coupled SPD covariance.
#[test]
fn pose6_full21_rot_parity() {
    let prior_scale = 0.001;
    let mut prior = LtSlamEskfState::default();
    prior.q_wxyz = esekf::quat_normalize([0.92, -0.14, 0.25, -0.26]).unwrap();
    prior.p = [1.2, -0.8, 0.5];
    prior.v = [0.3, -0.2, 0.1];
    for i in 0..21 {
        prior.cov[i * 21 + i] = if i < 3 { 0.08 } else if i < 6 { 0.05 } else { 0.02 };
    }
    // Add symmetric positive-definite cross-couplings between R, P, V.
    for (a, b, v) in [(0, 4, 0.015), (1, 3, -0.012), (2, 5, 0.018), (0, 2, 0.01), (3, 7, -0.008)] {
        prior.cov[a * 21 + b] = v;
        prior.cov[b * 21 + a] = v;
    }

    // Offset `s_next` from `prior` with a nontrivial 3D rotation and translation error.
    let mut s_next_init = prior;
    let dq = esekf::so3_exp_quat([0.18, -0.22, 0.14]);
    s_next_init.q_wxyz = esekf::quat_normalize(esekf::quat_mul(prior.q_wxyz, dq)).unwrap();
    s_next_init.p = [prior.p[0] + 0.07, prior.p[1] - 0.05, prior.p[2] + 0.04];

    let n_rows = 12usize;
    let mut h_full = vec![0.0_f64; n_rows * 21];
    let mut z_vec = vec![0.0_f64; n_rows];
    let mut inv_var = vec![0.0_f64; n_rows];
    let mut hth = [0.0_f64; 36];
    let mut htr = [0.0_f64; 6];
    for i in 0..n_rows {
        let a = (i as f64) * 0.45 + 0.2;
        let row = [
            0.7 * a.sin(),
            -0.5 * a.cos(),
            0.4 * (2.0 * a).sin(),
            0.6 * a.cos(),
            0.5 * a.sin(),
            0.62,
        ];
        let z = 0.03 * (a * 1.3).cos() - 0.01;
        let w = prior_scale / (0.0015 + 0.0004 * (i as f64));
        z_vec[i] = z;
        inv_var[i] = w;
        h_full[i * 21..i * 21 + 6].copy_from_slice(&row);
        for r in 0..6 {
            htr[r] += w * row[r] * (-z);
            for c in 0..6 {
                hth[r * 6 + c] += w * row[r] * row[c];
            }
        }
    }

    let mut s_pose6 = s_next_init;
    let mut ux6 = [0.0_f64; 21];
    let mut kx6 = [0.0_f64; 126];
    let mut pi6 = [0.0_f64; 441];
    esekf::pose6_iter_step(
        &prior,
        &mut s_pose6,
        &hth,
        &htr,
        prior_scale,
        &mut ux6,
        &mut kx6,
        &mut pi6,
    )
    .unwrap();
    esekf::pose6_finalize_cov(&ux6, &pi6, &kx6, &mut s_pose6.cov).unwrap();

    let mut s_full = s_next_init;
    let mut ux21 = [0.0_f64; 21];
    let mut p_full = [0.0_f64; 441];
    esekf::full21_iter_step(
        &prior,
        &mut s_full,
        &h_full,
        &z_vec,
        &inv_var,
        n_rows,
        prior_scale,
        &mut ux21,
        &mut p_full,
    )
    .unwrap();

    for i in 0..21 {
        assert!((ux6[i] - ux21[i]).abs() < 1e-11, "ux[{i}] mismatch: {} vs {}", ux6[i], ux21[i]);
    }
    for i in 0..4 {
        assert!(
            (s_pose6.q_wxyz[i] - s_full.q_wxyz[i]).abs() < 1e-11,
            "q[{i}] mismatch: {} vs {}",
            s_pose6.q_wxyz[i],
            s_full.q_wxyz[i]
        );
    }
    for i in 0..3 {
        assert!((s_pose6.p[i] - s_full.p[i]).abs() < 1e-11, "p[{i}] mismatch");
        assert!((s_pose6.v[i] - s_full.v[i]).abs() < 1e-11, "v[{i}] mismatch");
    }
    for r in 0..21 {
        for c in 0..21 {
            let diff = (s_pose6.cov[r * 21 + c] - p_full[r * 21 + c]).abs();
            assert!(diff < 1e-11, "cov[{r},{c}] mismatch: {diff}");
        }
    }
}

#[test]
fn ikdmap_mature_plane_freeze_and_offplane_refresh() {
    let mut map = IkdMap::new(LtSlamIkdMapConfig {
        knn: 5,
        default_map_resolution: 0.05,
        local_map_cube_len: 100.0,
        local_map_detect_range: 20.0,
        ..Default::default()
    })
    .unwrap();
    map.init(0.05);

    // Populate one root cell [0,1)^3 with 50 points >= MATURE_PLANE_SUPPORT (40).
    let mut pts = Vec::with_capacity(50);
    let mut covs = Vec::with_capacity(50 * 9);
    for ix in 0..10 {
        for iy in 0..5 {
            pts.push(make_ikd_pt(0.08 + 0.08 * (ix as f32), 0.1 + 0.16 * (iy as f32), 0.3));
            covs.extend_from_slice(&[0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001]);
        }
    }
    map.add(&pts, Some(&covs)).unwrap();

    let query = make_ikd_pt(0.45, 0.45, 0.31);
    let near = [pts[0], pts[1], pts[2], pts[3], pts[4]];
    let initial = map.plane_candidates_single(&query, &near, 0.05);
    assert_eq!(initial.len(), 1);
    assert_eq!(initial[0].support_points, 50);

    // An on-plane insertion within 2 cm in its own voxel must not dirty or jitter the mature plane.
    let on_plane = [make_ikd_pt(0.87, 0.87, 0.305)];
    let one_cov = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001];
    map.add(&on_plane, Some(&one_cov)).unwrap();
    let after_on = map.plane_candidates_single(&query, &near, 0.05);
    assert_eq!(after_on.len(), 1);
    assert_eq!(after_on[0].support_points, 50);
    assert!((after_on[0].center[2] - initial[0].center[2]).abs() < 1e-12);

    // An off-plane insertion (> 2 cm) in another voxel must mark the root dirty so candidates refresh.
    let off_plane = [make_ikd_pt(0.92, 0.92, 0.34)];
    map.add(&off_plane, Some(&one_cov)).unwrap();
    let after_off = map.plane_candidates_single(&query, &near, 0.05);
    assert_eq!(after_off.len(), 1);
    assert_eq!(after_off[0].support_points, 52);
    assert!(after_off[0].center[2] > initial[0].center[2]);
}

#[test]
fn voxel_centroid_scratch_repeatability() {
    let make = |x: f32, y: f32, z: f32, i: f32| LtSlamPoint {
        x,
        y,
        z,
        intensity: i,
        normal_x: 0.0,
        normal_y: 0.0,
        normal_z: 1.0,
        curvature: i * 0.5,
    };
    let large: Vec<LtSlamPoint> = (0..4000)
        .map(|k| make((k % 40) as f32 * 0.1 + 1.0, (k / 40) as f32 * 0.1, 0.0, k as f32))
        .collect();
    let mut out_large = vec![LtSlamPoint::default(); large.len()];
    let n1 = crate::voxelizer::voxel_centroid_filter(&large, 0.25, 0.1, &mut out_large).unwrap();
    assert!(n1 > 100 && n1 < large.len());

    let small = [
        make(1.02, 1.02, 0.0, 1.0),
        make(1.06, 1.06, 0.0, 3.0),
        make(2.10, 1.05, 0.0, 5.0),
    ];
    let mut out_small = vec![LtSlamPoint::default(); small.len()];
    let ns = crate::voxelizer::voxel_centroid_filter(&small, 0.2, 0.1, &mut out_small).unwrap();
    assert_eq!(ns, 2);
    assert!((out_small[0].x - 1.04).abs() < 1e-5);
    assert!((out_small[0].intensity - 2.0).abs() < 1e-5);

    let mut out_pass = vec![LtSlamPoint::default(); small.len()];
    let np = crate::voxelizer::voxel_centroid_filter(&small, 0.0, 0.1, &mut out_pass).unwrap();
    assert_eq!(np, 3);

    let mut out_large2 = vec![LtSlamPoint::default(); large.len()];
    let n2 = crate::voxelizer::voxel_centroid_filter(&large, 0.25, 0.1, &mut out_large2).unwrap();
    assert_eq!(n1, n2);
    for i in 0..n1 {
        assert_eq!(out_large[i], out_large2[i]);
    }
}

#[test]
fn ikdmap_enforce_point_limit_dirties_mature_plane() {
    let mut map = IkdMap::new(LtSlamIkdMapConfig {
        knn: 5,
        default_map_resolution: 0.05,
        local_map_cube_len: 500.0,
        local_map_detect_range: 20.0,
        max_map_points: 45,
        ..Default::default()
    })
    .unwrap();
    map.init(0.05);

    let mut pts = Vec::with_capacity(45);
    let mut covs = Vec::with_capacity(45 * 9);
    for ix in 0..9 {
        for iy in 0..5 {
            pts.push(make_ikd_pt(0.08 + 0.08 * (ix as f32), 0.1 + 0.16 * (iy as f32), 0.3));
            covs.extend_from_slice(&[0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001]);
        }
    }
    map.add(&pts, Some(&covs)).unwrap();

    let query = make_ikd_pt(0.45, 0.45, 0.31);
    let near = [pts[0], pts[1], pts[2], pts[3], pts[4]];
    let initial = map.plane_candidates_single(&query, &near, 0.05);
    assert_eq!(initial.len(), 1);
    assert_eq!(initial[0].support_points, 45);

    // Move local-map anchor far away, then add 15 distant points so budget pruning
    // deletes 15 points from the mature [0,1)^3 root.
    map.remove_far([50.0, 0.0, 0.0]);
    let mut far_pts = Vec::with_capacity(15);
    let mut far_covs = Vec::with_capacity(15 * 9);
    for k in 0..15 {
        far_pts.push(make_ikd_pt(50.1 + 0.2 * (k as f32), 0.2, 0.3));
        far_covs.extend_from_slice(&[0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001]);
    }
    let add_res = map.add(&far_pts, Some(&far_covs)).unwrap();
    assert_eq!(add_res.pruned_count, 15);

    let refreshed = map.plane_candidates_single(&query, &near, 0.05);
    assert_eq!(refreshed.len(), 1);
    assert!(refreshed[0].support_points < 45);
}

#[test]
fn worker_pool_chunks_parity_and_panic() {
    for len in [0usize, 1, 127, 2000] {
        let mut buf = vec![0usize; len];
        crate::worker_pool::parallel_for_chunks(&mut buf, 128, |start, slice| {
            for (offset, slot) in slice.iter_mut().enumerate() {
                *slot = start + offset + 1;
            }
        });
        for (idx, &val) in buf.iter().enumerate() {
            assert_eq!(val, idx + 1);
        }

        let mut a = vec![0usize; len];
        let mut b = vec![0usize; len];
        crate::worker_pool::parallel_for_chunks2(&mut a, &mut b, 128, |start, sa, sb| {
            for i in 0..sa.len() {
                sa[i] = start + i;
                sb[i] = (start + i) * 3;
            }
        });
        for i in 0..len {
            assert_eq!(a[i], i);
            assert_eq!(b[i], i * 3);
        }
    }

    // Nested dispatch inside a worker falls back cleanly without deadlocking.
    let mut outer = vec![0usize; 600];
    crate::worker_pool::parallel_for_chunks(&mut outer, 128, |start, slice| {
        crate::worker_pool::parallel_for_chunks(slice, 16, |inner_start, inner| {
            for (i, slot) in inner.iter_mut().enumerate() {
                *slot = start + inner_start + i + 7;
            }
        });
    });
    for (idx, &val) in outer.iter().enumerate() {
        assert_eq!(val, idx + 7);
    }

    // Panic inside a chunk propagates cleanly and leaves the pool healthy afterward.
    let mut panic_buf = vec![0usize; 600];
    let err = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        crate::worker_pool::parallel_for_chunks(&mut panic_buf, 128, |start, slice| {
            if start > 0 {
                panic!("intentional test panic");
            }
            slice.fill(1);
        });
    }));
    assert!(err.is_err());

    let mut after = vec![0usize; 600];
    crate::worker_pool::parallel_for_chunks(&mut after, 128, |start, slice| {
        for (i, slot) in slice.iter_mut().enumerate() {
            *slot = start + i;
        }
    });
    for (idx, &val) in after.iter().enumerate() {
        assert_eq!(val, idx);
    }
}

#[test]
fn aniso_cov_and_weighting() {
    // 1. Exact parity against explicit orthonormal tangent basis: R_wl * C_body * R_wl^T.
    let q = esekf::quat_normalize([0.92, -0.18, 0.27, 0.21]).unwrap();
    let r_wb = math::quat_wxyz_to_rot(q).unwrap();
    let r_il = math::quat_wxyz_to_rot(esekf::quat_normalize([0.99, 0.05, -0.09, 0.08]).unwrap()).unwrap();
    let r_wl = math::mat3_mul(&r_wb, &r_il);
    let p_l = [18.4, -7.2, 3.6];
    let r = math::norm3(p_l);
    let sigma_r = 0.08_f64;
    let angle_deg = 0.2_f64;
    let sin_th = angle_deg.to_radians().sin();
    let got = correspondence::anisotropic_world_covariance(p_l, &r_wl, sigma_r, sin_th);

    let d = math::scale3(p_l, 1.0 / r);
    let axis = if d[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let b1_raw = math::cross3(d, axis);
    let b1 = math::scale3(b1_raw, 1.0 / math::norm3(b1_raw));
    let b2 = math::cross3(d, b1);
    let vr = sigma_r * sigma_r;
    let vp = (r * sin_th) * (r * sin_th);
    let dw = math::mat3_vec(&r_wl, d);
    let b1w = math::mat3_vec(&r_wl, b1);
    let b2w = math::mat3_vec(&r_wl, b2);
    for row in 0..3 {
        for col in 0..3 {
            let expected = vr * dw[row] * dw[col] + vp * (b1w[row] * b1w[col] + b2w[row] * b2w[col]);
            assert!((got[row * 3 + col] - expected).abs() < 1.0e-12);
        }
    }

    // 2. Compute map point covariances matches isotropic when (0,0) and scales perpendicularly at range.
    let ext = LtSlamExtrinsic {
        r_il: [r_il[0][0], r_il[0][1], r_il[0][2], r_il[1][0], r_il[1][1], r_il[1][2], r_il[2][0], r_il[2][1], r_il[2][2]],
        t_il: [0.0; 3],
    };
    let mut state = LtSlamEskfState { q_wxyz: q, ..Default::default() };
    for i in 0..21 {
        state.cov[i * 21 + i] = 1.0e-5;
    }
    let pts = [make_ikd_pt(5.0, 0.0, 0.0), make_ikd_pt(50.0, 0.0, 0.0)];
    let mut cov_iso = [0.0_f64; 18];
    let mut cov_zero = [0.0_f64; 18];
    correspondence::compute_map_point_covariances(&pts, &ext, &state, 0.001, &mut cov_iso).unwrap();
    correspondence::compute_map_point_covariances_aniso(&pts, &ext, &state, 0.001, 0.0, 0.0, &mut cov_zero).unwrap();
    for i in 0..18 {
        assert!((cov_iso[i] - cov_zero[i]).abs() < 1.0e-15);
    }

    let mut cov_aniso = [0.0_f64; 18];
    correspondence::compute_map_point_covariances_aniso(&pts, &ext, &state, 0.001, sigma_r, angle_deg, &mut cov_aniso).unwrap();
    // Perpendicular variance on 50m return bounds yaw leverage r^2 / var_perp.
    let c5 = math::row_major_to_mat3(cov_aniso[0..9].try_into().unwrap());
    let c50 = math::row_major_to_mat3(cov_aniso[9..18].try_into().unwrap());
    let ny_w = math::mat3_vec(&r_wl, [0.0, 1.0, 0.0]);
    let var_5 = math::dot3(ny_w, math::mat3_vec(&c5, ny_w));
    let var_50 = math::dot3(ny_w, math::mat3_vec(&c50, ny_w));
    assert!(var_50 > 50.0 * var_5);

    // 3. ScanMatchCache::set_sensor_noise down-weights far grazing returns vs isotropic.
    let mut map = IkdMap::new(LtSlamIkdMapConfig::default()).unwrap();
    assert!(map.init(0.2));
    let mut wall = Vec::new();
    for ix in -1..=1 {
        for iz in -1..=1 {
            wall.push(make_ikd_pt(30.0 + (ix as f32) * 0.25, 2.0, 0.3 + (iz as f32) * 0.25));
        }
    }
    map.add(&wall, None).unwrap();
    let far_q = [make_ikd_pt(30.0, 2.02, 0.3)];
    let id_ext = LtSlamExtrinsic { r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], t_il: [0.0; 3] };
    let id_st = LtSlamEskfState::default();
    let params = LtSlamMatchParams {
        lidar_prior_scale: 0.001,
        plane_fit_rmse_threshold: 0.1,
        ..Default::default()
    };
    let mut cache = correspondence::ScanMatchCache::new();
    cache.prepare(&far_q, &id_ext).unwrap();
    let ev_iso = cache.evaluate_and_accumulate_pose6(&mut map, &id_st, &params).unwrap();
    cache.set_sensor_noise(sigma_r, angle_deg).unwrap();
    let ev_aniso = cache.evaluate_and_accumulate_pose6(&mut map, &id_st, &params).unwrap();
    assert_eq!(ev_iso.effective_count, 1);
    assert_eq!(ev_aniso.effective_count, 1);
    // HTH(4,4) = ny^2 * inv_var; anisotropic perp variance at r=30m (~0.011m^2) << iso precision.
    assert!(ev_aniso.hth_rm[4 * 6 + 4] < 0.2 * ev_iso.hth_rm[4 * 6 + 4]);
}

// Permanent plane freeze at max_points_per_cell, outlier immunity, and zero-IkdTree pose6 scan match.
#[test]
fn voxel_map_plane_fit_and_freeze() {
    let mut map = IkdMap::new(LtSlamIkdMapConfig {
        local_map_cube_len: 100.0,
        ..Default::default()
    })
    .unwrap();
    assert!(map.init(0.2));
    map.enable_voxel_map(VoxelMapConfig {
        root_voxel_size_m: 1.0,
        max_layer: 3,
        min_plane_points: 5,
        update_stride: 5,
        max_points_per_cell: 100,
        plane_fit_rmse_threshold: 0.05,
        hybrid_enabled: false,
        ..Default::default()
    })
    .unwrap();
    assert!(map.is_voxel_map_enabled());

    // Build a 105-point flat floor patch inside [2, 3) x [1, 2) x [0, 1).
    let mut floor = Vec::new();
    for ix in 0..10 {
        for iy in 0..11 {
            if floor.len() == 105 {
                break;
            }
            let mut pt = make_ikd_pt(2.05 + (ix as f32) * 0.09, 1.05 + (iy as f32) * 0.08, 0.02);
            pt.intensity = 42.5;
            floor.push(pt);
        }
    }
    let id_ext = LtSlamExtrinsic {
        r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        t_il: [0.0; 3],
    };
    let mut st = LtSlamEskfState::default();
    for i in 0..21 {
        st.cov[i * 21 + i] = 1.0e-5;
    }
    let mut covs = vec![0.0_f64; floor.len() * 9];
    correspondence::compute_map_point_covariances(&floor, &id_ext, &st, 0.001, &mut covs).unwrap();
    let res = map.add(&floor, Some(&covs)).unwrap();
    assert_eq!(res.submitted_count, 105);
    assert_eq!(map.tree().valid_num(), 0);
    assert_eq!(map.plane_cache_root_count(), 1);
    assert!(map.valid_num() >= 1);
    let mut snap = vec![LtSlamPoint::default(); map.valid_num()];
    let got_snap = map.snapshot_into(&mut snap);
    assert_eq!(got_snap, snap.len());
    assert!((snap[0].intensity - 42.5).abs() < 1e-6);

    // Query near the patch after inserting thick outliers into the same frozen cell:
    // the frozen horizontal normal must remain intact.
    let mut outlier = Vec::new();
    for iz in 1..=10 {
        outlier.push(make_ikd_pt(2.5, 1.5, 0.02 + (iz as f32) * 0.08));
    }
    let mut out_covs = vec![0.0_f64; outlier.len() * 9];
    correspondence::compute_map_point_covariances(&outlier, &id_ext, &st, 0.001, &mut out_covs).unwrap();
    map.add(&outlier, Some(&out_covs)).unwrap();

    let queries = [make_ikd_pt(2.5, 1.5, 0.04), make_ikd_pt(2.3, 1.4, 0.0)];
    let mut cache = correspondence::ScanMatchCache::new();
    cache.prepare(&queries, &id_ext).unwrap();
    let params = LtSlamMatchParams {
        lidar_prior_scale: 0.001,
        plane_fit_rmse_threshold: 0.05,
        ..Default::default()
    };
    let eval = cache.evaluate_and_accumulate_pose6(&mut map, &st, &params).unwrap();
    assert_eq!(eval.effective_count, 2);
    assert_eq!(eval.plane_match_count, 2);
    // Horizontal plane residual jacobian puts full information along tz (index 5,5).
    assert!(eval.hth_rm[5 * 6 + 5] > 1.0);
    assert!(eval.hth_rm[3 * 6 + 3].abs() < 1.0e-8);
    assert!(eval.hth_rm[4 * 6 + 4].abs() < 1.0e-8);
}

// L-corner subdivision across octree layers, boundary face-neighbor lookup, hybrid fallback, and remove_far.
#[test]
fn voxel_map_subdivides_corner_and_boundary_match() {
    let mut vm = VoxelMap::new(VoxelMapConfig {
        root_voxel_size_m: 1.0,
        max_layer: 3,
        min_plane_points: 5,
        update_stride: 5,
        max_points_per_cell: 100,
        map_range_m: 10.0,
        plane_fit_rmse_threshold: 0.05,
        hybrid_enabled: true,
        ..Default::default()
    })
    .unwrap();

    let id_ext = LtSlamExtrinsic {
        r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        t_il: [0.0; 3],
    };
    let st = LtSlamEskfState::default();

    // Orthogonal corner inside [0, 1)^3: floor slab in lower-x/y/z octant + wall in upper-x/z octant + edge scatter.
    let mut corner = Vec::new();
    for ix in 0..4 {
        for iy in 0..4 {
            corner.push(make_ikd_pt(0.08 + (ix as f32) * 0.1, 0.08 + (iy as f32) * 0.1, 0.05));
        }
    }
    for iy in 0..4 {
        for iz in 0..4 {
            corner.push(make_ikd_pt(0.90, 0.55 + (iy as f32) * 0.1, 0.55 + (iz as f32) * 0.1));
        }
    }
    // Sparse pole inside neighbor root [1, 2) x [0, 1) x [0, 1) with <= 5 points (no plane -> hybrid fallback).
    for iz in 0..3 {
        corner.push(make_ikd_pt(1.15, 0.50, 0.15 + (iz as f32) * 0.2));
    }

    let mut covs = vec![0.0_f64; corner.len() * 9];
    correspondence::compute_map_point_covariances(&corner, &id_ext, &st, 0.001, &mut covs).unwrap();
    vm.add(&corner, Some(&covs)).unwrap();
    assert_eq!(vm.root_count(), 2);

    let pose_cov = [[1.0e-5, 0.0, 0.0], [0.0, 1.0e-5, 0.0], [0.0, 0.0, 1.0e-5]];
    let sensor_cov = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001];

    // Query inside empty adjacent root [0, 1) boundary from x = -0.05 (adjacent to floor octant) matches floor plane.
    let boundary_hit = vm.match_plane([0.2, 0.2, -0.02], &pose_cov, &sensor_cov);
    assert!(boundary_hit.is_some());

    // Subdivided upper-x wall inside [0, 1)^3 is still found cleanly.
    let wall_hit = vm.match_plane([0.89, 0.70, 0.70], &pose_cov, &sensor_cov);
    assert!(wall_hit.is_some());

    // Sparse pole yields no plane, falls back cleanly to hybrid point match with exact pruning parity.
    assert!(vm.match_plane([1.15, 0.50, 0.36], &pose_cov, &sensor_cov).is_none());
    let hybrid_pruned = vm.match_hybrid_point([1.15, 0.50, 0.36], 1.0, true).unwrap();
    let hybrid_exact = vm.match_hybrid_point([1.15, 0.50, 0.36], 1.0, false).unwrap();
    assert_eq!(hybrid_pruned.0.position, hybrid_exact.0.position);
    assert_eq!(hybrid_pruned.1, hybrid_exact.1);
    assert_eq!(hybrid_pruned.2, hybrid_exact.2);

    // Sliding map range purge drops distant roots cleanly.
    let removed = vm.remove_far([50.0, 0.0, 0.0]);
    assert_eq!(removed, 2);
    assert_eq!(vm.root_count(), 0);
}

fn make_raw_pt(x: f32, line: u8, tag: u8) -> LtSlamRawTimedPoint {
    LtSlamRawTimedPoint {
        x,
        y: 0.0,
        z: 0.0,
        intensity: tag as f32,
        offset_ns: 1_500_000,
        line,
        tag,
        _pad: [0; 6],
    }
}

// High (0) and medium (1) confidence on Mid-360 bits [5:4], [3:2], [1:0] are kept.
#[test]
fn livox_tag_accepts_high_medium() {
    let mut raw = Vec::new();
    for hi in [0x00_u8, 0x40, 0x80, 0xC0] {
        for ret in [0x00_u8] {
            for spatial in [0x00_u8, 0x04] {
                for edge in [0x00_u8, 0x01] {
                    let tag = hi | ret | spatial | edge;
                    raw.push(make_raw_pt(3.0, (raw.len() % 6) as u8, tag));
                }
            }
        }
    }
    let cfg = LtSlamDeskewConfig {
        skip_first: 0,
        check_livox_tag: 1,
        ..LtSlamDeskewConfig::default()
    };
    let mut out = vec![LtSlamPoint::default(); raw.len()];
    let n = deskew::select_timed_points(&raw, &cfg, &mut out).unwrap();
    assert_eq!(n, raw.len());
    for (src, dst) in raw.iter().zip(out[..n].iter()) {
        assert_eq!(dst.intensity, src.tag as f32);
        assert!((dst.curvature - 1.5).abs() < 1e-6);
    }
}

// Low (2) and reserved (3) confidence on spatial [3:2], edge [1:0], or [5:4] are dropped.
#[test]
fn livox_tag_rejects_low_reserved() {
    let raw: Vec<LtSlamRawTimedPoint> = (0u8..=255)
        .map(|tag| make_raw_pt(4.0, 0, tag))
        .collect();
    let cfg = LtSlamDeskewConfig {
        skip_first: 0,
        check_livox_tag: 1,
        ..LtSlamDeskewConfig::default()
    };
    let mut out = vec![LtSlamPoint::default(); raw.len()];
    let n = deskew::select_timed_points(&raw, &cfg, &mut out).unwrap();

    let kept: Vec<u8> = out[..n].iter().map(|p| p.intensity as u8).collect();
    let expected: Vec<u8> = (0u8..=255)
        .filter(|&t| (t & 0x30) < 0x10 && (t & 0x0C) < 0x08 && (t & 0x03) < 0x02)
        .collect();
    assert_eq!(kept, expected);

    // Explicit checks for multipath (0x10/0x20/0x30), spatial dust/rain (0x08/0x0C), and edge-dragging (0x02/0x03).
    for bad in [0x02_u8, 0x03, 0x08, 0x0C, 0x10, 0x12, 0x13, 0x18, 0x1C, 0x20, 0x30] {
        assert!(!kept.contains(&bad), "tag 0x{bad:02X} must be rejected");
    }

    // Rejected tags and line >= 6 must not advance the stride counter.
    let strided_raw = [
        make_raw_pt(2.0, 6, 0x00), // bad line
        make_raw_pt(2.0, 0, 0x08), // low spatial confidence
        make_raw_pt(2.0, 0, 0x02), // low edge confidence
        make_raw_pt(2.0, 0, 0x00), // valid #1 (dropped by stride=2)
        make_raw_pt(5.0, 1, 0x05), // valid #2 (kept by stride=2)
    ];
    let stride_cfg = LtSlamDeskewConfig {
        stride: 2,
        skip_first: 0,
        check_livox_tag: 1,
        ..LtSlamDeskewConfig::default()
    };
    let mut strided_out = vec![LtSlamPoint::default(); strided_raw.len()];
    let sn = deskew::select_timed_points(&strided_raw, &stride_cfg, &mut strided_out).unwrap();
    assert_eq!(sn, 1);
    assert_eq!(strided_out[0].x, 5.0);
    assert_eq!(strided_out[0].intensity, 0x05 as f32);
}

// Disabling check_livox_tag bypasses all tag and line filters.
#[test]
fn livox_tag_bypass_when_disabled() {
    let raw: Vec<LtSlamRawTimedPoint> = (0u8..=255)
        .map(|tag| make_raw_pt(3.0, 7, tag))
        .collect();
    let cfg = LtSlamDeskewConfig {
        skip_first: 0,
        check_livox_tag: 0,
        ..LtSlamDeskewConfig::default()
    };
    let mut out = vec![LtSlamPoint::default(); raw.len()];
    let n = deskew::select_timed_points(&raw, &cfg, &mut out).unwrap();
    assert_eq!(n, 256);
}

// LtSlamDeskewConfig layout remains compact and stable.
#[test]
fn deskew_config_abi_layout() {
    assert_eq!(std::mem::size_of::<LtSlamDeskewConfig>(), 24);
    assert_eq!(std::mem::align_of::<LtSlamDeskewConfig>(), 8);
    assert_eq!(std::mem::offset_of!(LtSlamDeskewConfig, blind_m), 0);
    assert_eq!(std::mem::offset_of!(LtSlamDeskewConfig, max_range_m), 8);
    assert_eq!(std::mem::offset_of!(LtSlamDeskewConfig, stride), 16);
    assert_eq!(std::mem::offset_of!(LtSlamDeskewConfig, skip_first), 20);
    assert_eq!(std::mem::offset_of!(LtSlamDeskewConfig, check_livox_tag), 21);
    assert_eq!(std::mem::offset_of!(LtSlamDeskewConfig, _pad), 22);
}

#[test]
#[ignore]
fn bench_w6_slam_core() {
    use std::hint::black_box;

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

    const N_RAW: usize = 20_000;
    let mut raw_timed = Vec::with_capacity(N_RAW);
    let mut rng = 0xCAFE_BABE_1234_5678u64;
    let mut next_f32 = || -> f32 {
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((rng >> 40) as f32) / ((1u32 << 24) as f32)
    };
    for i in 0..N_RAW {
        let az = (i as f64) * 0.017 + (next_f32() as f64) * 0.01;
        let el = -0.12 + ((i % 40) as f64) * 0.025;
        let dist = 2.0 + ((i % 250) as f64) * 0.08;
        let (s_az, c_az) = az.sin_cos();
        let (s_el, c_el) = el.sin_cos();
        raw_timed.push(LtSlamRawTimedPoint {
            x: (dist * c_el * c_az) as f32,
            y: (dist * c_el * s_az) as f32,
            z: (dist * s_el) as f32,
            intensity: ((i % 255) as f32) + 1.0,
            offset_ns: ((i as u64) * 100_000_000) / (N_RAW as u64),
            line: (i % 4) as u8,
            tag: 0x10,
            _pad: [0; 6],
        });
    }
    let mut imu_poses = Vec::with_capacity(21);
    for k in 0..21 {
        let t = (k as f64) * 0.005;
        let yaw = 0.35 * t;
        imu_poses.push(LtSlamImuPose {
            offset_time: t,
            q_wxyz: [(0.5 * yaw).cos(), 0.0, 0.0, (0.5 * yaw).sin()],
            p: [0.8 * t, -0.1 * t, 0.02 * t],
            v: [0.8, -0.1, 0.02],
            gyr: [0.01, -0.02, 0.35],
            acc: [0.05, -0.03, 0.01],
        });
    }
    let end_state = LtSlamEndState {
        q_wxyz: imu_poses[20].q_wxyz,
        p: imu_poses[20].p,
    };
    let extrinsic = LtSlamExtrinsic {
        r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        t_il: [0.11, 0.0, 0.05],
    };
    let deskew_cfg = LtSlamDeskewConfig::default();

    let mut selected = vec![LtSlamPoint::default(); N_RAW];
    let mut sel_n = 0;
    let select_us = median_us(2, 7, 20, || {
        sel_n = deskew::select_timed_points(black_box(&raw_timed), &deskew_cfg, &mut selected).unwrap();
        black_box(sel_n);
    });

    let mut work_pts = selected[..sel_n].to_vec();
    let deskew_us = median_us(2, 7, 15, || {
        work_pts.copy_from_slice(&selected[..sel_n]);
        deskew::undistort_scan_points(black_box(&mut work_pts), &extrinsic, &imu_poses, &end_state).unwrap();
        black_box(work_pts[0].x);
    });

    let mut scale_vox = ScaleAwareVoxelizer::new(LtSlamScaleVoxelConfig::default()).unwrap();
    let mut map_pts_out = vec![LtSlamPoint::default(); sel_n];
    let mut est_pts_out = vec![LtSlamPoint::default(); sel_n];
    let mut t_scan = 1.0;
    let vox_us = median_us(3, 7, 10, || {
        t_scan += 0.1;
        let st = scale_vox
            .process_points(black_box(&work_pts), t_scan, 0.5, &mut map_pts_out, &mut est_pts_out)
            .unwrap();
        black_box(st.estimation_count);
    });

    // SpatialPointGrid kNN (3,000 queries on 50k room map)
    const N_MAP: usize = 50_000;
    let mut room_pts = Vec::with_capacity(N_MAP);
    for i in 0..N_MAP {
        let noise = (next_f32() - 0.5) * 0.004;
        let pt = match i % 6 {
            0 | 1 => make_ikd_pt(next_f32() * 40.0 - 20.0, next_f32() * 12.0 - 6.0, noise),
            2 => make_ikd_pt(next_f32() * 40.0 - 20.0, next_f32() * 12.0 - 6.0, 3.0 + noise),
            3 => make_ikd_pt(next_f32() * 40.0 - 20.0, -6.0 + noise, next_f32() * 3.0),
            4 => make_ikd_pt(next_f32() * 40.0 - 20.0, 6.0 + noise, next_f32() * 3.0),
            _ => make_ikd_pt(if (i / 6) % 2 == 0 { -20.0 } else { 20.0 } + noise, next_f32() * 12.0 - 6.0, next_f32() * 3.0),
        };
        room_pts.push(pt);
    }
    let mut spg = SpatialPointGrid::new(0.2).unwrap();
    spg.build(&room_pts);
    let mut scan_3k = Vec::with_capacity(3_000);
    for i in 0..3_000 {
        let j = (next_f32() - 0.5) * 0.01;
        let pt = match i % 5 {
            0 | 1 => make_ikd_pt(next_f32() * 20.0 - 10.0, next_f32() * 10.0 - 5.0, 0.015 + j),
            2 => make_ikd_pt(next_f32() * 20.0 - 10.0, next_f32() * 10.0 - 5.0, 3.01 + j),
            3 => make_ikd_pt(next_f32() * 20.0 - 10.0, -5.98 + j, next_f32() * 2.8 + 0.1),
            _ => make_ikd_pt(next_f32() * 20.0 - 10.0, 6.02 + j, next_f32() * 2.8 + 0.1),
        };
        scan_3k.push(pt);
    }
    let mut out_knn = [LtSlamPoint::default(); 5];
    let mut out_d2 = [0.0f32; 5];
    let spg_knn_us = median_us(2, 7, 5, || {
        let mut hits = 0usize;
        for pt in &scan_3k {
            hits += spg.nearest_search([pt.x, pt.y, pt.z], 5, 2.24, &mut out_knn, &mut out_d2);
        }
        black_box(hits);
    });

    // VoxelMap correspondence + pose6 accumulation (3,000 scan pts against 50k map)
    let mut covs = vec![0.0_f64; room_pts.len() * 9];
    for i in 0..room_pts.len() {
        covs[i * 9] = 0.0004;
        covs[i * 9 + 4] = 0.0004;
        covs[i * 9 + 8] = 0.0004;
    }
    let mut ikd = IkdMap::new(LtSlamIkdMapConfig::default()).unwrap();
    ikd.init(0.2);
    ikd.enable_voxel_map(crate::voxel_map::VoxelMapConfig::default())
        .unwrap();
    ikd.add(&room_pts, Some(&covs)).unwrap();
    let mut state = LtSlamEskfState::default();
    for i in 0..21 {
        state.cov[i * 21 + i] = 0.002;
    }
    let mparams = LtSlamMatchParams {
        kd_research_en: 1,
        ..Default::default()
    };
    let mut scache = ScanMatchCache::new();
    scache.prepare(&scan_3k, &extrinsic).unwrap();
    let ev0 = scache
        .evaluate_and_accumulate_pose6(&mut ikd, &state, &mparams)
        .unwrap();
    assert!(
        ev0.effective_count > 1_000,
        "expected >1000 voxel_map matches, got {}",
        ev0.effective_count
    );
    let vm_corr_us = median_us(3, 7, 10, || {
        let ev = scache.evaluate_and_accumulate_pose6(&mut ikd, &state, &mparams).unwrap();
        black_box(ev.effective_count);
    });
    let loc_us = median_us(3, 7, 20, || {
        let r = scache.analyze_localizability(&[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        assert_eq!(r.available, 1);
        black_box(r.condition_number);
    });

    println!(
        "[W6_BENCH slam_core] select_20k={select_us:.1}us | deskew_20k={deskew_us:.1}us | scale_vox_20k={vox_us:.1}us | spg_knn_3k={spg_knn_us:.1}us | vm_corr_pose6_3k={vm_corr_us:.1}us | localizability_3k={loc_us:.1}us"
    );
}

#[test]
#[ignore]
fn bench_lane2_slam_core() {
    use std::hint::black_box;
    use std::time::Instant;

    // 50k-point room map + 3,000-point scan containing 15% isolated far returns (25..40 m).
    let mut map_pts = Vec::with_capacity(50_000);
    for ix in -50..50 {
        for iy in -50..50 {
            let x = ix as f32 * 0.15;
            let y = iy as f32 * 0.15;
            map_pts.push(make_ikd_pt(x, y, 0.0));
            if ix == -50 || ix == 49 || iy == -50 || iy == 49 {
                for iz in 1..=10 {
                    map_pts.push(make_ikd_pt(x, y, iz as f32 * 0.25));
                }
            }
        }
    }
    let mut covs = vec![0.0_f64; map_pts.len() * 9];
    for i in 0..map_pts.len() {
        covs[i * 9] = 0.0004;
        covs[i * 9 + 4] = 0.0004;
        covs[i * 9 + 8] = 0.0004;
    }
    let mut ikd = IkdMap::new(LtSlamIkdMapConfig {
        default_map_resolution: 0.2,
        local_map_cube_len: 100.0,
        local_map_detect_range: 50.0,
        ..Default::default()
    })
    .unwrap();
    ikd.init(0.2);
    ikd.add(&map_pts, Some(&covs)).unwrap();

    let mut scan_3k = Vec::with_capacity(3_000);
    for i in 0..3_000 {
        if i % 7 == 0 {
            // Isolated distant return outside map envelope.
            let ang = (i as f32) * 0.017;
            let r = 28.0 + (i % 12) as f32;
            scan_3k.push(make_ikd_pt(r * ang.cos(), r * ang.sin(), 1.2));
        } else {
            let p = map_pts[(i * 13) % map_pts.len()];
            scan_3k.push(make_ikd_pt(p.x + 0.01, p.y - 0.01, p.z + 0.005));
        }
    }
    let extrinsic = LtSlamExtrinsic {
        r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        t_il: [0.0; 3],
    };
    let mut state = LtSlamEskfState::default();
    for i in 0..21 {
        state.cov[i * 21 + i] = 0.002;
    }
    let mparams = LtSlamMatchParams {
        hybrid_enabled: 1,
        kd_research_en: 1,
        ..Default::default()
    };
    let mut scache = ScanMatchCache::new();
    scache.prepare(&scan_3k, &extrinsic).unwrap();
    let ev0 = scache.evaluate_and_accumulate_pose6(&mut ikd, &state, &mparams).unwrap();
    black_box(ev0.effective_count);

    let t0 = Instant::now();
    for _ in 0..5 {
        let ev = scache.evaluate_and_accumulate_pose6(&mut ikd, &state, &mparams).unwrap();
        black_box(ev.effective_count);
    }
    let hybrid_corr_ms = t0.elapsed().as_secs_f64() * 1e3 / 5.0;

    println!(
        "[LANE2_BENCH slam_core] hybrid_ikd_corr_3k_outliers={hybrid_corr_ms:.3}ms | effective={}",
        ev0.effective_count
    );
}

