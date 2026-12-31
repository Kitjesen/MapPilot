use super::*;

fn set_bit(buf: &mut [u8], sx: usize, sy: usize, x: usize, y: usize, z: usize) {
    let idx = (z * sy + y) * sx + x;
    buf[idx >> 3] |= 1u8 << (idx & 7);
}

fn make_cfg(sx: i32, sy: i32, sz: i32, res: f64) -> LtScanGridConfig {
    LtScanGridConfig {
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
        robot_pos: [0.0, 0.0, 0.5],
        prediction_age_s: 0.0,
        prediction_horizon_s: 1.0,
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution: res,
        aabb_min: [-2.0, -2.0, 0.0],
        aabb_max: [
            -2.0 + (sx as f64) * res,
            -2.0 + (sy as f64) * res,
            (sz as f64) * res,
        ],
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
    }
}

fn make_test_grid(
    sx: i32,
    sy: i32,
    sz: i32,
    res: f64,
    no_go: &[LtScanNoGoBox],
    preds: &[LtScanPrediction],
) -> ScanGrid {
    let cfg = make_cfg(sx, sy, sz, res);
    ScanGrid::from_parts(&cfg, no_go.to_vec(), preds.to_vec())
}

// No-go regions, predictions, boundary departure, and braking scale.
#[test]
fn no_go_braking() {
    let (sx, sy, sz) = (40usize, 40usize, 20usize);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    set_bit(&mut inf, sx, sy, 21, 20, 5);
    set_bit(&mut inf, sx, sy, 30, 20, 5);

    let no_go = [LtScanNoGoBox {
        min: [-1.5, 1.0, 0.0],
        max: [1.5, 1.8, 1.2],
    }];
    let preds = [LtScanPrediction {
        start_x: 0.5,
        start_y: -1.2,
        end_x: 0.5,
        end_y: 0.2,
        radius: 0.55,
        min_z: 0.1,
        max_z: 1.0,
    }];
    let grid = make_test_grid(40, 40, 20, 0.1, &no_go, &preds);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };

    assert_eq!(grid.cylinder_occupancy(bits, [0.0, 0.8, 0.55], 0.0), 1);
    assert!(grid.timed_prediction_intersects(
        [0.0, -0.2, 0.55],
        0.0,
        [1.0, -0.2, 0.55],
        0.0,
        0.0,
        1.0
    ));
    assert!(!grid.boundary_departure_free(
        bits,
        [0.0, 0.05, 0.55],
        std::f64::consts::PI,
        [-0.35, 0.05, 0.55]
    ));

    let grid_static = make_test_grid(40, 40, 20, 0.1, &[], &[]);
    assert!(grid_static.boundary_departure_free(
        bits,
        [0.0, 0.05, 0.55],
        std::f64::consts::PI,
        [-0.35, 0.05, 0.55]
    ));

    let scale = grid_static.braking_scale(
        bits,
        [0.4, 0.05, 0.55],
        0.0,
        2.0,
        0.0,
        0.0,
        0.05,
        2.0,
        2.0,
    );
    assert!(scale > 0.0 && scale < 1.0);
}

#[test]
fn full_body_clears_24x28_stairs_and_blocks_box() {
    let (sx, sy, sz, res) = (90usize, 60usize, 50usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-0.5, -1.5, 0.0];
    cfg.aabb_max = [4.0, 1.5, 2.5];

    for ix in 0..sx {
        let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
        let step_z = if x < 0.80 {
            0.0
        } else {
            (((x - 0.80) / 0.28).floor() + 1.0) * 0.24
        };
        let iz_top = (step_z / res).round().clamp(0.0, (sz - 1) as f64) as usize;
        for iy in 6..54 {
            set_bit(&mut meas, sx, sy, ix, iy, iz_top);
            set_bit(&mut sup, sx, sy, ix, iy, iz_top);
        }
    }
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        .with_body_profile(BodyProfile3d::default());
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    let SupportQuery::Supported(sp) =
        view.query_4wheel_support_pitched([1.49, 0.0], 0.0, 1.04, 0.0)
    else {
        panic!("24x28 stairs must provide valid 4-wheel support pose");
    };
    assert!(sp.pitch > 0.50, "expected steep stair pitch > 0.50, got {}", sp.pitch);
    assert_eq!(
        view.full_body_occupancy_3d([1.49, 0.0, sp.base_z], 0.0, sp.pitch, sp.roll),
        0,
        "clean 24x28 stairs must clear full-body 3D occupancy"
    );

    // Real obstacle ahead on stair tread inside the robot's front envelope must block.
    let box_ix = ((1.92 - cfg.aabb_min[0]) / res) as usize;
    let box_iz = (1.15 / res) as usize;
    for iy in 26..=34 {
        set_bit(&mut meas, sx, sy, box_ix, iy, box_iz);
        set_bit(&mut obs, sx, sy, box_ix, iy, box_iz);
    }
    let view2 = grid.view(ScanBitmaps { inflated: &inf, measured: &meas }).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        view2.full_body_occupancy_3d([1.49, 0.0, sp.base_z], 0.0, sp.pitch, sp.roll),
        1,
        "obstacle ahead on stair tread must trigger full-body collision"
    );
}


#[test]
fn four_wheel_support_rejects_stair_side_dropoff() {
    let (sx, sy, sz, res) = (60usize, 60usize, 30usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.5, -1.5, -0.50];
    cfg.aabb_max = [1.5, 1.5, 1.00];

    let floor_iz = ((0.0 - cfg.aabb_min[2]) / res) as usize;
    let y_edge = ((0.0 - cfg.aabb_min[1]) / res) as usize;
    for ix in 0..sx {
        for iy in y_edge..sy {
            set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
        }
        for iy in 0..y_edge {
            for iz in 2..=4 {
                set_bit(&mut kf, sx, sy, ix, iy, iz);
            }
        }
    }
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        .with_body_profile(BodyProfile3d::default());
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert!(
        !matches!(
            view.query_4wheel_support_pitched([0.5, 0.05], 0.0, 0.46, 0.0),
            SupportQuery::Supported(_)
        ),
        "right wheels over confirmed air drop-off must reject support"
    );

    kf.fill(0);
    let drop_iz = 1usize;
    for ix in 0..sx {
        for iy in 0..y_edge {
            set_bit(&mut sup, sx, sy, ix, iy, drop_iz);
        }
    }
    let view_lat = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert!(
        !matches!(
            view_lat.query_4wheel_support_pitched([0.5, 0.0], 0.0, 0.46, 0.0),
            SupportQuery::Supported(_)
        ),
        "excessive lateral wheel height step must reject support"
    );
}

// Regression (e): braking_occupancy_full_body aligns with MPPI by bridging an isolated
// 1-voxel noise pinhole when clear Support resumes immediately, while hard-braking on real cliffs.
#[test]
fn braking_pinhole_vs_real_cliff() {
    let (sx, sy, sz, res) = (80usize, 48usize, 32usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.56, -1.92, -1.28];
    cfg.aabb_max = [3.84, 1.92, 1.28];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let fz = grid.axes[2].index(0.04) as usize;
    let start = [0.0, 0.0, 0.04 + profile.support_height_m];

    // 1. Continuous floor with a single 1-voxel noise pinhole at front-wheel x = +0.52 m.
    let mut sup_pin = vec![0u8; bytes];
    let mut kf_pin = vec![0u8; bytes];
    let pin_x = grid.axes[0].index(0.52) as usize;
    let fl_y = grid.axes[1].index(profile.track_half_m) as usize;
    for iy in 4..44 {
        for ix in 4..76 {
            if ix != pin_x || iy != fl_y {
                set_bit(&mut sup_pin, sx, sy, ix, iy, fz);
            }
        }
    }
    for iz in (fz - 5)..=(fz - 4) {
        set_bit(&mut kf_pin, sx, sy, pin_x, fl_y, iz);
    }
    let v_pin = grid.view(bits).with_surface_layers(&sup_pin, &obs, &kf_pin);
    assert_eq!(
        v_pin.braking_occupancy_full_body(
            start, 0.0, 0.0, profile.support_height_m, 0.6, 0.0, 0.0, 0.15, 1.0, 2.0
        ),
        0,
        "isolated 1-voxel noise pinhole with clear Support beyond must not trigger braking whiplash"
    );
    assert!(
        (v_pin.braking_scale_full_body(
            start, 0.0, 0.0, profile.support_height_m, 0.6, 0.0, 0.0, 0.15, 1.0, 2.0
        ) - 1.0)
            .abs()
            < 1e-6
    );

    // 2. Real cliff starting at x = +0.52 m (no continuing support beyond) must hard-brake.
    let mut sup_cliff = vec![0u8; bytes];
    let mut kf_cliff = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..pin_x {
            set_bit(&mut sup_cliff, sx, sy, ix, iy, fz);
        }
        for ix in pin_x..76 {
            for iz in (fz - 5)..=(fz - 4) {
                set_bit(&mut kf_cliff, sx, sy, ix, iy, iz);
            }
        }
    }
    let v_cliff = grid.view(bits).with_surface_layers(&sup_cliff, &obs, &kf_cliff);
    assert_eq!(
        v_cliff.braking_occupancy_full_body(
            start, 0.0, 0.0, profile.support_height_m, 0.6, 0.0, 0.0, 0.15, 1.0, 2.0
        ),
        1,
        "real cliff ahead must strictly hard-brake"
    );
}

// Positive/negative pitched-OBB overhead hit_bounds check mirroring stairs_and_ramp ref[76]:
// valid high overhang clears while low obstacles, boundary hits, missing bounds, overlays,
// and upper-face boundary slips must all remain conservatively blocked.
#[test]
fn pitched_overhang_hit_bounds() {
    let (sx, sy, sz, res) = (48usize, 48usize, 32usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.92, -1.92, 0.0];
    cfg.aabb_max = [1.92, 1.92, 2.56];
    let profile = BodyProfile3d {
        support_height_m: 0.35,
        upper_half_length_m: 0.38,
        upper_half_width_m: 0.18,
        upper_clearance_below_m: 0.10,
        upper_clearance_above_m: 0.24,
        lower_half_length_m: 0.38,
        lower_half_width_m: 0.16,
        wheel_ground_margin_m: 0.06,
        wheelbase_half_m: 0.25,
        track_half_m: 0.14,
        max_step_height_m: 0.25,
        max_climb_pitch_rad: 0.75,
    };
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let iz_floor = grid.axes[2].index(1.16) as usize;
    for iy in 4..44 {
        for ix in 4..44 {
            set_bit(&mut sup, sx, sy, ix, iy, iz_floor);
        }
    }
    // Overhang voxel [1.76, 1.84] directly above pitched front upper corner (x = +0.28 m).
    let ix = grid.axes[0].index(0.28) as usize;
    let iy = grid.axes[1].index(0.0) as usize;
    let iz = grid.axes[2].index(1.80) as usize;
    assert_eq!(iz, 22, "voxel 22 must span [1.76, 1.84]");
    set_bit(&mut obs, sx, sy, ix, iy, iz);
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let base_pos = [0.0, 0.0, 1.485];
    let pitch = 9.0_f64.to_radians(); // at x=0.28 m, pitched upper face z ~= 1.772 m (> 1.76, < 1.827)

    let eval = |g: &ScanGrid| -> i32 {
        let v_raw = g.view(bits).with_surface_layers(&sup, &obs, &kf);
        let v_cols = v_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
        let r = v_raw.full_body_occupancy_3d(base_pos, 0.0, pitch, 0.0);
        let c = v_cols.full_body_occupancy_3d(base_pos, 0.0, pitch, 0.0);
        assert_eq!(r, c, "raw/cols parity mismatch");
        c
    };
    let vx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
    let vy = cfg.aabb_min[1] + (iy as f64 + 0.5) * res;
    let mk_box = |z_lo: f64, z_hi: f64| LtNavAabb {
        center: LtNavVec3 { x: vx, y: vy, z: 0.5 * (z_lo + z_hi) },
        half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.5 * (z_hi - z_lo) },
    };

    // 1. Coarse voxel [1.76, 1.84] without hit_bounds blocks pitched upper body (~1.772 > 1.76).
    assert_eq!(eval(&grid), 1, "coarse overhang without hit_bounds must block");

    // 2. Positive: observed overhang at [1.827, 1.835] clears pitched upper body (~1.772 < 1.827).
    let g_clear = grid.clone().with_hit_bounds(Arc::new(
        NavTerrain::from_hit_bounds(&[mk_box(1.827, 1.835)], res).unwrap(),
    ));
    assert_eq!(eval(&g_clear), 0, "observed high overhang [1.827, 1.835] must clear pitched nose");

    // 3. Negative: real low beam at [1.761, 1.768] (< 1.772) must stay blocked.
    let g_low = grid.clone().with_hit_bounds(Arc::new(
        NavTerrain::from_hit_bounds(&[mk_box(1.761, 1.768)], res).unwrap(),
    ));
    assert_eq!(eval(&g_low), 1, "real low beam inside [1.76, 1.84] must stay blocked");

    // 3b. Negative: grazing boundary hit at [1.771, 1.820] (<= 1.772) must stay blocked.
    let g_bnd = grid.clone().with_hit_bounds(Arc::new(
        NavTerrain::from_hit_bounds(&[mk_box(1.771, 1.820)], res).unwrap(),
    ));
    assert_eq!(eval(&g_bnd), 1, "boundary grazing overhang must stay blocked");

    // 4. Negative: missing/unobserved voxel (NavTerrain has entry elsewhere only) must stay blocked.
    let far_box = LtNavAabb {
        center: LtNavVec3 { x: -1.0, y: -1.0, z: 1.80 },
        half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.01 },
    };
    let g_missing = grid.clone().with_hit_bounds(Arc::new(
        NavTerrain::from_hit_bounds(&[far_box], res).unwrap(),
    ));
    assert_eq!(eval(&g_missing), 1, "missing hit_bounds for occupied voxel must stay blocked");

    // 5. Negative: virtual full-voxel overlay mixed with high LiDAR hit in same cell must stay blocked.
    let full_overlay = LtNavAabb {
        center: LtNavVec3 { x: vx, y: vy, z: 1.80 },
        half_size: LtNavVec3 { x: 0.5 * res, y: 0.5 * res, z: 0.5 * res },
    };
    let g_overlay = grid.clone().with_hit_bounds(Arc::new(
        NavTerrain::from_hit_bounds(&[mk_box(1.827, 1.835), full_overlay], res).unwrap(),
    ));
    assert_eq!(eval(&g_overlay), 1, "full-voxel virtual overlay must never be cleared by high hit");

    // 6. Negative: upper-face boundary-slipped point at z = 1.840 (outside [1.76, 1.84)) must stay blocked.
    let g_upper_slip = grid.clone().with_hit_bounds(Arc::new(
        NavTerrain::from_hit_bounds(&[mk_box(1.840, 1.840)], res).unwrap(),
    ));
    assert_eq!(eval(&g_upper_slip), 1, "upper-face boundary slip must fall back conservatively to blocked");
}

// Mid-360 blind-cone shadow (~0.95 m behind robot with downward-ray upper-air kf and
// continuous far landing) allows short reverse escape, while real drop air, lower pits,
// intervening walls, elevated-slab edge drops, open cliffs, and synthetic kf==0 chasms stay vetoed.
#[test]
fn escape_blind_cone_keeps_cliffs_vetoed() {
    let (sx, sy, sz, res) = (80usize, 48usize, 40usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-3.2, -1.92, -1.60];
    cfg.aabb_max = [3.2, 1.92, 1.60];
    let profile = BodyProfile3d {
        support_height_m: 0.39,
        wheelbase_half_m: 0.384,
        track_half_m: 0.223,
        max_step_height_m: 0.25,
        ..BodyProfile3d::default()
    };
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let iz_fl = grid.axes[2].index(0.04) as usize; // z = +0.04 (iz = 20)
    let pos = [0.0, 0.0, 0.04 + profile.support_height_m];

    let make_scene = |with_far_floor: bool, with_upper_kf: bool| {
        let mut meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let obs = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        for iy in 8..40 {
            for ix in 4..76 {
                let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
                // Floor under robot front & underbody disc [-0.20, +0.60], blind-cone shadow
                // (-1.25, -0.20), and continuous flat landing [-2.40, -1.25].
                if (-0.20..=0.60).contains(&x)
                    || (with_far_floor && (-2.40..=-1.25).contains(&x))
                {
                    set_bit(&mut meas, sx, sy, ix, iy, iz_fl);
                    set_bit(&mut sup, sx, sy, ix, iy, iz_fl);
                }
                if with_upper_kf && (-1.40..=0.0).contains(&x) {
                    for iz in (iz_fl + 3)..=(iz_fl + 6) {
                        set_bit(&mut kf, sx, sy, ix, iy, iz);
                    }
                }
            }
        }
        (meas, sup, obs, kf)
    };

    // 1. Positive: verified Mid-360 blind-cone shadow onto continuous far landing passes.
    let (meas, sup, obs, kf) = make_scene(true, true);
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let v_ok = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    for d in [0.14_f64, 0.22, 0.35] {
        assert!(
            v_ok.escape_clear_supported(pos, 0.0, [-d, 0.0, pos[2]], profile.support_height_m),
            "verified Mid-360 blind-cone shadow must allow -{d} m reverse escape"
        );
    }

    // 2. Negative: open cliff (no far landing) must stay vetoed.
    let (meas_c, sup_c, obs_c, kf_c) = make_scene(false, true);
    let v_cliff = grid
        .view(ScanBitmaps { inflated: &inf, measured: &meas_c })
        .with_surface_layers(&sup_c, &obs_c, &kf_c);
    assert!(
        !v_cliff.escape_clear_supported(pos, 0.0, [-0.22, 0.0, pos[2]], profile.support_height_m),
        "open cliff without far landing must stay vetoed"
    );

    // 3. Negative: downward drop-off kf air inside shadow must veto.
    let (meas_d, sup_d, obs_d, mut kf_d) = make_scene(true, true);
    let ix_gap = grid.axes[0].index(-0.88) as usize;
    for iy in 8..40 {
        set_bit(&mut kf_d, sx, sy, ix_gap, iy, iz_fl - 3);
    }
    let v_drop = grid
        .view(ScanBitmaps { inflated: &inf, measured: &meas_d })
        .with_surface_layers(&sup_d, &obs_d, &kf_d);
    assert!(
        !v_drop.escape_clear_supported(pos, 0.0, [-0.22, 0.0, pos[2]], profile.support_height_m),
        "drop-off kf air below floor plane inside shadow must stay vetoed"
    );

    // 4. Negative: lower pit surface (-0.56 m) inside shadow must veto.
    let (mut meas_p, mut sup_p, obs_p, kf_p) = make_scene(true, true);
    for iy in 8..40 {
        set_bit(&mut meas_p, sx, sy, ix_gap, iy, iz_fl - 7);
        set_bit(&mut sup_p, sx, sy, ix_gap, iy, iz_fl - 7);
    }
    let v_pit = grid
        .view(ScanBitmaps { inflated: &inf, measured: &meas_p })
        .with_surface_layers(&sup_p, &obs_p, &kf_p);
    assert!(
        !v_pit.escape_clear_supported(pos, 0.0, [-0.22, 0.0, pos[2]], profile.support_height_m),
        "lower pit surface inside shadow must stay vetoed"
    );

    // 5. Negative: synthetic kf == 0 wide chasm must stay vetoed.
    let (meas_z, sup_z, obs_z, kf_z) = make_scene(true, false);
    let v_syn = grid
        .view(ScanBitmaps { inflated: &inf, measured: &meas_z })
        .with_surface_layers(&sup_z, &obs_z, &kf_z);
    assert!(
        !v_syn.escape_clear_supported(pos, 0.0, [-0.22, 0.0, pos[2]], profile.support_height_m),
        "synthetic kf==0 wide chasm (> 0.65 m) must stay vetoed"
    );

    // 6. Negative: intervening body-height wall inside shadow must veto.
    let (meas_w, sup_w, mut obs_w, kf_w) = make_scene(true, true);
    for iy in 8..40 {
        for iz in (iz_fl + 3)..=(iz_fl + 6) {
            set_bit(&mut obs_w, sx, sy, ix_gap, iy, iz);
        }
    }
    let v_wall = grid
        .view(ScanBitmaps { inflated: &inf, measured: &meas_w })
        .with_surface_layers(&sup_w, &obs_w, &kf_w);
    assert!(
        !v_wall.escape_clear_supported(pos, 0.0, [-0.22, 0.0, pos[2]], profile.support_height_m),
        "intervening obstacle inside shadow must not bridge to far floor"
    );
}
