use super::*;

fn set_bit(buf: &mut [u8], sx: usize, sy: usize, x: usize, y: usize, z: usize) {
    let idx = (z * sy + y) * sx + x;
    buf[idx >> 3] |= 1u8 << (idx & 7);
}

#[allow(clippy::too_many_arguments)]
fn stamp_voxel_inflated(
    inf: &mut [u8],
    meas: &mut [u8],
    dims: [usize; 3],
    res: f64,
    r_m: f64,
    dz_dn_m: f64,
    dz_up_m: f64,
    ix: isize,
    iy: isize,
    iz: isize,
) {
    let [sx, sy, sz] = dims;
    if ix >= 0
        && ix < sx as isize
        && iy >= 0
        && iy < sy as isize
        && iz >= 0
        && iz < sz as isize
    {
        set_bit(meas, sx, sy, ix as usize, iy as usize, iz as usize);
    }
    let r_cells = (r_m / res).ceil() as isize;
    let dz_dn = (dz_dn_m / res).ceil() as isize;
    let dz_up = (dz_up_m / res).ceil() as isize;
    for dx in -r_cells..=r_cells {
        for dy in -r_cells..=r_cells {
            if (dx as f64 * res).hypot(dy as f64 * res) > r_m + 1e-6 {
                continue;
            }
            let (nx, ny) = (ix + dx, iy + dy);
            if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                continue;
            }
            for dz in -dz_dn..=dz_up {
                let nz = iz + dz;
                if nz >= 0 && nz < sz as isize {
                    set_bit(inf, sx, sy, nx as usize, ny as usize, nz as usize);
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn stamp_pt_inflated(
    inf: &mut [u8],
    meas: &mut [u8],
    dims: [usize; 3],
    origin: [f64; 3],
    res: f64,
    r_m: f64,
    dz_dn_m: f64,
    dz_up_m: f64,
    p: [f64; 3],
) {
    let ix = ((p[0] - origin[0]) / res).floor() as isize;
    let iy = ((p[1] - origin[1]) / res).floor() as isize;
    let iz = ((p[2] - origin[2]) / res).floor() as isize;
    stamp_voxel_inflated(inf, meas, dims, res, r_m, dz_dn_m, dz_up_m, ix, iy, iz);
}

#[allow(clippy::too_many_arguments)]
fn stamp_box_inflated(
    inf: &mut [u8],
    meas: &mut [u8],
    dims: [usize; 3],
    origin: [f64; 3],
    res: f64,
    r_m: f64,
    dz_dn_m: f64,
    dz_up_m: f64,
    xr: (f64, f64),
    yr: (f64, f64),
    zr: (f64, f64),
) {
    let ix0 = ((xr.0 - origin[0]) / res).floor().max(0.0) as isize;
    let ix1 = ((xr.1 - origin[0]) / res).floor().min(dims[0] as f64 - 1.0) as isize;
    let iy0 = ((yr.0 - origin[1]) / res).floor().max(0.0) as isize;
    let iy1 = ((yr.1 - origin[1]) / res).floor().min(dims[1] as f64 - 1.0) as isize;
    let iz0 = ((zr.0 - origin[2]) / res).floor().max(0.0) as isize;
    let iz1 = ((zr.1 - origin[2]) / res).floor().min(dims[2] as f64 - 1.0) as isize;
    for ix in ix0..=ix1 {
        for iy in iy0..=iy1 {
            for iz in iz0..=iz1 {
                stamp_voxel_inflated(inf, meas, dims, res, r_m, dz_dn_m, dz_up_m, ix, iy, iz);
            }
        }
    }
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

// The cloud writer and DDA use floor(world / resolution), even on cell faces.
#[test]
fn cylinder_cell_faces() {
    let grid = make_test_grid(80, 80, 24, 0.05, &[], &[]);
    for center in [[0.27, 0.01, 0.35], [0.27, -1e-18, 0.325]] {
        let off = grid.cylinder_offset;
        let front = [center[0] + off, center[1], center[2]];
        let [x, y, z] = std::array::from_fn(|i| grid.axes[i].index(front[i]) as usize);
        for occupied in [true, false] {
            let mut inflated = vec![0; grid.cell_count.div_ceil(8)];
            let (iy, iz) = match (occupied, center[1] < 0.0) {
                (true, _) => (y, z),
                (false, true) => (y + 1, z),
                (false, false) => (y, z + 1),
            };
            set_bit(&mut inflated, 80, 80, x, iy, iz);
            let bits = ScanBitmaps {
                inflated: &inflated,
                measured: &[],
            };
            let expected = i32::from(occupied);
            assert_eq!(grid.occupied_grid_state(bits, front), expected);
            assert_eq!(
                grid.measured_segment_occupancy(bits, center, 0.0, center, 0.0),
                expected
            );
            assert_eq!(grid.cylinder_occupancy(bits, center, 0.0), expected);
            let plane = grid.flat_occ_z_plane(bits, center[2]).unwrap();
            assert_eq!(plane, z * 80 * 80);
            assert_eq!(
                grid.cylinder_occupancy_flat(&inflated, center[0], center[1], off, 0.0, plane),
                expected
            );
        }
    }
}

// Twin-cylinder occupancy and DDA segment traversal.
#[test]
fn twin_cylinder() {
    let (sx, sy, sz) = (40usize, 40usize, 20usize);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    set_bit(&mut inf, sx, sy, 30, 20, 5);

    let grid = make_test_grid(40, 40, 20, 0.1, &[], &[]);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    assert_eq!(grid.cylinder_occupancy(bits, [0.0, 0.0, 0.55], 0.0), 0);
    assert_eq!(grid.cylinder_occupancy(bits, [0.87, 0.05, 0.55], 0.0), 1);
    assert_eq!(grid.cylinder_occupancy(bits, [10.0, 0.0, 0.55], 0.0), -1);
    assert_eq!(
        grid.segment_inflated_occupancy(bits, [0.2, 0.05, 0.55], 0.0, [1.4, 0.05, 0.55], 0.0),
        1
    );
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

// Gentle ramp columns follow the measured slope floor, while wall columns stay anchored.
#[test]
fn follow_surface_z_ramp_vs_wall() {
    let (sx, sy, sz, res) = (40usize, 40usize, 30usize, 0.05);
    let bytes = (sx * sy * sz).div_ceil(8);
    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    set_bit(&mut meas, sx, sy, 36, 20, 2);
    set_bit(&mut meas, sx, sy, 38, 20, 3);
    set_bit(&mut meas, sx, sy, 39, 20, 4);
    set_bit(&mut meas, sx, sy, 39, 21, 4);
    for z in 9..=14 {
        set_bit(&mut meas, sx, sy, 39, 21, z);
    }
    let grid = make_test_grid(40, 40, 30, res, &[], &[]);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let support_h = 0.40;
    let ref_z = 0.525;
    let ramp_z = grid.follow_surface_z(bits, -0.025, -0.975, ref_z, support_h, 0.15);
    assert!((ramp_z - 0.625).abs() < 1e-6);
    let wall_z = grid.follow_surface_z(bits, -0.025, -0.925, ref_z, support_h, 0.15);
    assert!((wall_z - ref_z).abs() < 1e-6);
}

// Zero prediction_horizon_s must not yield 0/0 = NaN.
#[test]
fn prediction_horizon_zero_no_nan() {
    let mut cfg = make_cfg(40, 40, 20, 0.1);
    cfg.prediction_age_s = 0.0;
    cfg.prediction_horizon_s = 0.0;
    let pred = LtScanPrediction {
        start_x: 0.25,
        start_y: 0.0,
        end_x: 0.25,
        end_y: 0.0,
        radius: 0.30,
        min_z: 0.1,
        max_z: 1.0,
    };
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), vec![pred]);
    assert!(grid.prediction_intersects([0.0, 0.0, 0.5], 0.0, [0.4, 0.0, 0.5], 0.0));
    assert!(grid.timed_prediction_intersects(
        [0.0, 0.0, 0.5],
        0.0,
        [0.4, 0.0, 0.5],
        0.0,
        0.0,
        0.5
    ));
}

// Pitched braking follows rising stair treads without false collision yet stops for walls.
#[test]
fn braking_pitched_follows_stairs() {
    let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let slope = 0.50_f64;
    let pitch = slope.atan();
    for ix in 20..76 {
        let x = -2.0 + (ix as f64 + 0.5) * res;
        let z_floor = (0.20 + slope * (x + 0.50)).max(0.05);
        let iz_floor = (z_floor / res).floor() as usize;
        let iz_inf_top = ((z_floor + 0.20) / res).floor() as usize;
        for iy in 12..28 {
            if iz_floor < sz {
                set_bit(&mut meas, sx, sy, ix, iy, iz_floor);
            }
            for iz in 0..=iz_inf_top.min(sz - 1) {
                set_bit(&mut inf, sx, sy, ix, iy, iz);
            }
        }
    }
    let grid = make_test_grid(sx as i32, sy as i32, sz as i32, res, &[], &[]);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let view = grid.view(bits);
    let pos = [0.0, -1.0, 0.83];
    assert_eq!(view.braking_occupancy(pos, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0), 1);
    assert_eq!(
        view.braking_occupancy_pitched(pos, 0.0, pitch, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
        0
    );
    // Strictly flat fast-path when support_height_m == 0.0 matches braking_scale identically.
    assert_eq!(
        view.braking_scale_pitched(pos, 0.0, 0.02, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
        view.braking_scale(pos, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0)
    );
    // With support_height_m > 0.05, local terrain alignment climbs even at pitch = 0.0.
    assert_eq!(
        view.braking_occupancy_pitched(pos, 0.0, 0.0, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
        0
    );
    assert_eq!(
        view.braking_scale_pitched(pos, 0.0, 0.0, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
        1.0
    );
    let wall_ix = ((0.35 - (-2.0)) / res) as usize;
    for iy in 14..26 {
        for iz in 10..34 {
            set_bit(&mut meas, sx, sy, wall_ix, iy, iz);
            set_bit(&mut inf, sx, sy, wall_ix, iy, iz);
        }
    }
    let view_wall = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert_eq!(
        view_wall.braking_occupancy_pitched(pos, 0.0, pitch, 0.38, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
        1
    );
}

// The front cylinder is two inflated cells inside the buffer. The physical
// wall is in front, and any new contact in the retreat corridor must veto it.
#[test]
fn deep_margin_departure() {
    let mut cfg = make_cfg(80, 80, 24, 0.05);
    cfg.cylinder_offset = 0.19;
    cfg.cylinder_radius = 0.25;
    let grid = ScanGrid::from_parts(&cfg, vec![], vec![]).with_turn_box(Some([0.43, 0.205]));
    let mut inflated = vec![0u8; (80usize * 80 * 24).div_ceil(8)];
    let mut measured = inflated.clone();
    for x in 42..=47 {
        set_bit(&mut inflated, 80, 80, x, 40, 10);
    }
    let from = [0.0, 0.0, 0.525];
    let to = [-0.20, 0.0, 0.525];
    let can_reverse = |measured: &[u8]| {
        grid.view(ScanBitmaps { inflated: &inflated, measured })
            .boundary_departure_free(from, 0.0, to)
    };
    assert!(!can_reverse(&measured));
    set_bit(&mut measured, 80, 80, 47, 40, 10);
    assert!(can_reverse(&measured));
    set_bit(&mut measured, 80, 80, 29, 43, 10);
    assert!(!can_reverse(&measured));
}

// The bumper sweeps a post outside the inflated cylinders' path.
#[test]
fn bumper_braking() {
    let mut cfg = make_cfg(80, 80, 24, 0.05);
    cfg.cylinder_radius = 0.31;
    cfg.cylinder_offset = 0.17;
    let grid = ScanGrid::from_parts(&cfg, vec![], vec![]).with_turn_box(Some([0.55, 0.35]));
    let pos = [0.0, 0.0, 0.5];
    let inflated = vec![0u8; (80usize * 80 * 24).div_ceil(8)];
    let mut measured = inflated.clone();
    set_bit(&mut measured, 80, 80, 52, 46, 10);
    let view = grid.view(ScanBitmaps { inflated: &inflated, measured: &measured });
    assert!(view.turn_clear(pos, 0.0, 0.0));
    let check = |p, vx| {
        view.direct_braking_occupancy(p, 0.0, 0.0, 0.39, vx, 0.0, 0.0, 0.35, 4.0, 4.0)
    };
    let scale = bisect_braking_scale(|s| check(pos, 0.5 * s));
    assert!(scale > 0.0 && scale < 1.0, "bumper scale={scale}");
    assert_eq!(check(pos, -0.5), 0);
    assert!(!view.boundary_departure_free(pos, 0.0, [0.2, 0.0, 0.5]));

    // A buffered initial overlap must allow moving away, never deeper into the post.
    let near = [0.06, 0.0, 0.5];
    assert_eq!(bisect_braking_scale(|s| check(near, 0.5 * s)), 0.0);
    assert!(view.boundary_departure_free(near, 0.0, [-0.14, 0.0, 0.5]));
    assert!(!view.boundary_departure_free(near, 0.0, [0.26, -0.2, 0.5]));
    assert!(!view.boundary_departure_free(near, 0.0, [0.26, 0.0, 0.5]));
}

// Both endpoint boxes are clear; only intermediate yaw sweeps the pillar.
#[test]
fn turn_box_sweep() {
    let (sx, sy, sz) = (81usize, 80usize, 24usize);
    let mut measured = vec![0u8; (sx * sy * sz).div_ceil(8)];
    let inflated = measured.clone();
    let pos = [0.0, 0.0, 0.5];
    let end = std::f64::consts::FRAC_PI_2;
    let far = LtScanPrediction {
        start_x: 1.6,
        start_y: 1.4,
        end_x: 1.6,
        end_y: 1.5,
        radius: 0.5,
        min_z: 0.0,
        max_z: 1.8,
    };
    let grid = make_test_grid(81, 80, 24, 0.05, &[], &[far]).with_turn_box(Some([0.55, 0.35]));
    let empty = grid.view(ScanBitmaps {
        inflated: &inflated,
        measured: &inflated,
    });
    assert!(empty.turn_clear_horizon(pos, 0.0, end, 1.0));
    assert!(!empty.turn_clear([1.65, 0.0, 0.5], 0.0, end));
    set_bit(&mut measured, sx, sy, 48, 48, 10);
    let v = grid.view(ScanBitmaps {
        inflated: &inflated,
        measured: &measured,
    });
    assert!(v.turn_clear(pos, 0.0, 0.0));
    assert!(v.turn_clear(pos, end, end));
    assert!(!v.turn_clear(pos, 0.0, end));
    assert!(!v.turn_clear_horizon(pos, 0.0, end, 1.0));
    // Both endpoint headings miss the post. The braking arc crosses it.
    let turn = |wz, delay| {
        v.direct_braking_occupancy(pos, 0.0, 0.0, 0.39, 0.0, 0.0, wz, delay, 4.0, 2.0)
    };
    assert_eq!(turn(1.0, end - 0.25), 1);
    assert_eq!(turn(0.1, 0.10), 0);
}

// Offset OBB and sub-voxel hit-bounds refinement on turn sweeps.
#[test]
fn offset_obb_and_hit_bounds() {
    let (sx, sy, sz) = (80usize, 80usize, 24usize);
    let mut measured = vec![0u8; (sx * sy * sz).div_ceil(8)];
    let inflated = measured.clone();
    // Voxel (48, 44, 10) -> [0.40..0.45, 0.20..0.25, 0.50..0.55].
    set_bit(&mut measured, sx, sy, 48, 44, 10);
    let obb = ObbBox {
        center: [0.18, 0.0, 0.0],
        half_size: [0.36, 0.10, 0.10],
    };
    let mut grid = make_test_grid(80, 80, 24, 0.05, &[], &[]);
    grid.turn_box = Some(obb);
    assert!(grid.turn_box.is_some_and(|b| b.is_offset_xy()));
    let bits = ScanBitmaps {
        inflated: &inflated,
        measured: &measured,
    };
    let view = grid.view(bits);
    assert!(!view.has_turn_box());
    assert!(view.turn_clear([0.0, 0.0, 0.52], 0.0, 0.0));
    assert!(!view.turn_clear([0.0, 0.0, 0.52], 0.0, 0.25));

    // Hit tucked at the far corner (0.445, 0.245) clears an OBB that only clips (0.41, 0.21).
    let tight = LtNavAabb {
        center: LtNavVec3 { x: 0.445, y: 0.245, z: 0.525 },
        half_size: LtNavVec3 { x: 0.003, y: 0.003, z: 0.005 },
    };
    let terrain = Arc::new(NavTerrain::from_hit_bounds(&[tight], 0.05).unwrap());
    let sym = make_test_grid(80, 80, 24, 0.05, &[], &[])
        .with_turn_box(Some([0.415, 0.215]))
        .with_hit_bounds(terrain);
    assert!(sym.view(bits).turn_clear([0.0, 0.0, 0.52], 0.0, 0.0));
}

// Diagonal escape clears cylinders while bumper clips a post.
#[test]
fn escape_corner_sweep() {
    let (sx, sy, sz) = (80usize, 80usize, 24usize);
    let mut measured = vec![0u8; (sx * sy * sz).div_ceil(8)];
    let inflated = measured.clone();
    set_bit(&mut measured, sx, sy, 51, 49, 10);
    let bits = ScanBitmaps {
        inflated: &inflated,
        measured: &measured,
    };
    let mut cfg = make_cfg(80, 80, 24, 0.05);
    cfg.cylinder_radius = 0.31;
    cfg.cylinder_offset = 0.17;
    let grid = ScanGrid::from_parts(&cfg, vec![], vec![]);
    let pos = [0.0, 0.0, 0.50];
    let toward = [0.10, 0.15, 0.50];
    assert!(grid.view(bits).escape_clear_supported(pos, 0.0, toward, 0.39));
    let boxed = grid.with_turn_box(Some([0.55, 0.35]));
    let view = boxed.view(bits);
    assert!(!view.escape_clear_supported(pos, 0.0, toward, 0.39));
    assert!(view.escape_clear_supported(pos, 0.0, [-0.10, -0.15, 0.50], 0.39));
}

// Ground support vetoes unobserved ledge escapes, and turn_clear_horizon detects closing actors.
#[test]
fn ground_support_and_turn_horizon() {
    let (sx, sy, sz, res) = (60usize, 60usize, 20usize, 0.05);
    let bytes = (sx * sy * sz).div_ceil(8);
    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let x_cliff = ((-0.20 - (-2.0)) / res) as usize;
    for ix in x_cliff..sx {
        for iy in 0..sy {
            set_bit(&mut meas, sx, sy, ix, iy, 2);
        }
    }
    let grid = make_test_grid(sx as i32, sy as i32, sz as i32, res, &[], &[]);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let pos = [0.0, -0.5, 0.50];
    assert!(view.has_ground_support(pos, 0.38));
    assert!(view.escape_clear_supported(pos, 0.0, [0.40, -0.5, 0.50], 0.38));
    assert!(!view.escape_clear_supported(pos, 0.0, [-0.50, -0.5, 0.50], 0.38));

    let empty_meas = vec![0u8; bytes];
    let syn_view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &empty_meas,
    });
    assert!(!syn_view.has_ground_support(pos, 0.38));
    assert!(syn_view.escape_clear_supported(pos, 0.0, [-0.50, -0.5, 0.50], 0.38));

    let closing = [LtScanPrediction {
        start_x: 0.0,
        start_y: 1.10,
        end_x: 0.0,
        end_y: 0.0,
        radius: 0.30,
        min_z: 0.1,
        max_z: 1.0,
    }];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.prediction_horizon_s = 1.2;
    let dyn_grid = ScanGrid::from_parts(&cfg, Vec::new(), closing.to_vec());
    let dyn_view = dyn_grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &empty_meas,
    });
    assert!(dyn_view.turn_clear([0.0, 0.0, 0.5], 0.0, 1.0));
    assert!(!dyn_view.turn_clear_horizon([0.0, 0.0, 0.5], 0.0, 1.0, 1.2));
    let boxed = dyn_grid.with_turn_box(Some([0.55, 0.35]));
    let view = boxed.view(ScanBitmaps {
        inflated: &inf,
        measured: &empty_meas,
    });
    assert!(!view.turn_clear_horizon([0.0, 0.0, 0.5], 0.0, 1.0, 1.2));
}

// blocked_reference_span projects onto active polyline segment and ignores dynamic predictions.
#[test]
fn blocked_span_projection_and_static_only() {
    let (sx, sy, sz, res) = (80usize, 40usize, 20usize, 0.1);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    set_bit(&mut inf, sx, sy, 10, 20, 5);
    set_bit(&mut inf, sx, sy, 50, 20, 5);

    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.0, -2.0, 0.0];
    cfg.aabb_max = [6.0, 2.0, 2.0];
    let ped = [LtScanPrediction {
        start_x: 1.5,
        start_y: 0.05,
        end_x: 1.5,
        end_y: 0.05,
        radius: 0.45,
        min_z: 0.1,
        max_z: 1.0,
    }];
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), ped.to_vec());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let route = [-1.5, 0.05, 0.55, 4.0, 0.05, 0.55];
    let span = view
        .blocked_reference_span([2.0, 0.05, 0.55], &route, 0.1)
        .expect("must detect static blockage on final leg");
    assert!((span.0[0] - 3.0).abs() <= 0.35);

    inf.fill(0);
    set_bit(&mut inf, sx, sy, 10, 20, 5);
    let view_dyn_only = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert!(view_dyn_only
        .blocked_reference_span([0.5, 0.05, 0.55], &route, 0.1)
        .is_none());
}

#[test]
fn full_body_catches_s2_rear_wheel_box_collision() {
    let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-0.5, -1.5, 0.0];
    cfg.aabb_max = [3.5, 1.5, 2.0];
    cfg.cylinder_offset = 0.17;
    cfg.cylinder_radius = 0.31;
    cfg.clearance_below = 0.05;
    cfg.clearance_above = 0.35;

    let ix = ((1.60 - cfg.aabb_min[0]) / res) as usize;
    for iy in 26..=34 {
        for iz in 14..=19 {
            set_bit(&mut meas, sx, sy, ix, iy, iz);
            set_bit(&mut obs, sx, sy, ix, iy, iz);
        }
    }
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        .with_body_profile(BodyProfile3d::default());
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    let pitch = 23.0_f64.to_radians();
    let legacy = view.cylinder_occupancy_pitched(
        [1.95, 0.0, 1.25],
        0.0,
        1.0,
        0.0,
        cfg.cylinder_offset * pitch.sin(),
    );
    assert_eq!(legacy, 0, "legacy floating rear cylinder misses box top at 0.98 m");
    assert_eq!(
        view.full_body_occupancy_3d([1.95, 0.0, 1.25], 0.0, pitch, 0.0),
        1,
        "full 3D lower-body OBB must catch rear-wheel collision with box at 0.98 m"
    );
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
fn full_body_braking_catches_rear_corner_yaw_sweep() {
    let (sx, sy, sz, res) = (60usize, 60usize, 24usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.5, -1.5, -0.10];
    cfg.aabb_max = [1.5, 1.5, 1.10];

    for ix in 0..sx {
        for iy in 0..sy {
            set_bit(&mut sup, sx, sy, ix, iy, 2);
            set_bit(&mut meas, sx, sy, ix, iy, 2);
        }
    }
    let px = ((-0.42 - cfg.aabb_min[0]) / res) as usize;
    let py = ((-0.37 - cfg.aabb_min[1]) / res) as usize;
    for iz in 4..12 {
        set_bit(&mut meas, sx, sy, px, py, iz);
        set_bit(&mut obs, sx, sy, px, py, iz);
    }
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        .with_body_profile(BodyProfile3d::default());
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(view.full_body_occupancy_3d([0.0, 0.0, 0.462], 0.0, 0.0, 0.0), 0);
    assert_eq!(
        view.braking_occupancy_full_body([0.0, 0.0, 0.462], 0.0, 0.0, 0.437, 0.0, 0.0, 1.2, 0.15, 1.5, 1.5),
        1,
        "yaw sweep must catch rear-corner obstacle collision"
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

#[test]
fn four_wheel_support_preserves_pitch_on_occluded_front_tread() {
    let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.0, 0.0];
    cfg.aabb_max = [3.0, 1.0, 2.0];
    cfg.robot_pos = [0.5, 0.0, 0.95];

    let rear_iz = (0.32 / res).floor() as usize;
    for ix in 16..=26 {
        for iy in 8..32 {
            set_bit(&mut sup, sx, sy, ix, iy, rear_iz);
        }
    }
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        .with_body_profile(profile);
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);

    // Without observed front support (only 2 rear wheels), strict 4-wheel support returns
    // Unobserved rather than fabricating support; planners/braking extrapolate along pitch.
    let ref_pitch = 0.45;
    assert_eq!(
        view.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.95, ref_pitch),
        SupportQuery::Unobserved,
        "2-wheel rear-only support with missing front treads must return Unobserved"
    );

    let f_ix0 = grid.axes[0].index(0.80) as usize;
    let f_ix1 = grid.axes[0].index(0.95) as usize;
    let f_iy_l = grid.axes[1].index(0.22) as usize;
    let f_iy_r = grid.axes[1].index(-0.22) as usize;
    for ix in f_ix0..=f_ix1 {
        for &iy in &[f_iy_l, f_iy_r] {
            for iz in 2..=6 {
                set_bit(&mut kf, sx, sy, ix, iy, iz);
            }
        }
    }
    let view_kf = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        view_kf.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.95, ref_pitch),
        SupportQuery::Blocked,
        "confirmed air beneath front wheels must return Blocked"
    );
    assert_eq!(
        view_kf.query_4wheel_support_pitched([2.0, 0.0], 0.0, 0.95, ref_pitch),
        SupportQuery::Unobserved,
        "far unobserved terrain without known_free drop-off must return Unobserved"
    );
}

#[test]
fn four_wheel_support_allows_straddled_24cm_stair_riser() {
    let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.0, 0.0];
    cfg.aabb_max = [3.0, 1.0, 2.0];
    cfg.robot_pos = [0.5, 0.0, 1.037];

    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        .with_body_profile(profile);

    let fx0 = grid.axes[0].index(0.80) as usize;
    let fx1 = grid.axes[0].index(0.95) as usize;
    let rx0 = grid.axes[0].index(0.05) as usize;
    let rx1 = grid.axes[0].index(0.20) as usize;
    let ly = grid.axes[1].index(0.22) as usize;
    let ry = grid.axes[1].index(-0.22) as usize;
    for fx in fx0..=fx1 {
        set_bit(&mut sup, sx, sy, fx, ly, grid.axes[2].index(0.96) as usize);
        set_bit(&mut sup, sx, sy, fx, ry, grid.axes[2].index(0.72) as usize);
    }
    for rx in rx0..=rx1 {
        set_bit(&mut sup, sx, sy, rx, ly, grid.axes[2].index(0.48) as usize);
        set_bit(&mut sup, sx, sy, rx, ry, grid.axes[2].index(0.24) as usize);
    }

    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    match view.query_4wheel_support_pitched([0.50, 0.0], 0.0, 1.037, 0.54) {
        SupportQuery::Supported(sp) => {
            assert_eq!(sp.wheels_observed, 4, "expected all 4 straddled wheels observed");
            assert!(
                sp.roll.abs() > 0.48 && sp.roll.abs() < 0.64,
                "expected straddled 24 cm stair roll around 29 deg, got {}",
                sp.roll
            );
        }
        other => panic!("straddled 24 cm stair riser must be Supported, got {other:?}"),
    }

    sup.fill(0);
    for fx in fx0..=fx1 {
        set_bit(&mut sup, sx, sy, fx, ly, grid.axes[2].index(0.42) as usize);
        set_bit(&mut sup, sx, sy, fx, ry, grid.axes[2].index(0.02) as usize);
    }
    for rx in rx0..=rx1 {
        set_bit(&mut sup, sx, sy, rx, ly, grid.axes[2].index(0.42) as usize);
        set_bit(&mut sup, sx, sy, rx, ry, grid.axes[2].index(0.02) as usize);
    }
    let view_cliff = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        view_cliff.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.65, 0.0),
        SupportQuery::Blocked,
        "40 cm lateral drop-off must still return Blocked"
    );
}

#[test]
fn four_wheel_support_climbs_24x28_risers() {
    let (sx, sy, sz, res) = (90usize, 60usize, 60usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-0.5, -1.5, -0.20];
    cfg.aabb_max = [4.0, 1.5, 2.80];

    for ix in 0..sx {
        let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
        let step_z = if x < 0.80 {
            0.0
        } else {
            (((x - 0.80) / 0.28).floor() + 1.0) * 0.24
        };
        let iz_top = ((step_z + 0.03 - cfg.aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
        for iy in 6..54 {
            set_bit(&mut sup, sx, sy, ix, iy, iz_top);
        }
    }
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        .with_body_profile(profile);
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    let ref_pitch = 34.0_f64.to_radians();
    for k in 0..=16 {
        let x = 1.96 + 0.02 * (k as f64);
        let ref_base_z = (x - 0.80) * (0.24 / 0.28) + profile.support_height_m + 0.03;
        match view.query_4wheel_support_pitched([x, 0.0], 0.0, ref_base_z, ref_pitch) {
            SupportQuery::Supported(sp) => {
                assert_eq!(sp.wheels_observed, 4, "expected 4 wheels on 24x28 stair at x={x:.2}");
                assert!(sp.pitch > 0.45 && sp.pitch <= 0.92, "unexpected pitch {} at x={x:.2}", sp.pitch);
            }
            other => panic!("24x28 stair stride at x={x:.2} must remain Supported, got {other:?}"),
        }
    }

    let drop_ix0 = grid.axes[0].index(2.20) as usize;
    let drop_ix1 = grid.axes[0].index(2.75) as usize;
    let air_iz0 = grid.axes[2].index(0.40) as usize;
    let air_iz1 = grid.axes[2].index(0.85) as usize;
    for ix in drop_ix0..=drop_ix1 {
        for iy in 6..54 {
            for iz in 0..sz {
                let lin = (iz * sy + iy) * sx + ix;
                sup[lin >> 3] &= !(1u8 << (lin & 7));
            }
            for iz in air_iz0..=air_iz1 {
                set_bit(&mut kf, sx, sy, ix, iy, iz);
            }
        }
    }
    let view_drop = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    let base_z = (2.04 - 0.80) * (0.24 / 0.28) + profile.support_height_m + 0.03;
    assert_eq!(
        view_drop.query_4wheel_support_pitched([2.04, 0.0], 0.0, base_z, ref_pitch),
        SupportQuery::Blocked,
        "sheer 0.90 m drop-off beneath front wheels must return Blocked"
    );
}

// Oblique stair entry with 3 observed wheels or 1 elevated front wheel stays supported while full-side cliffs block.
#[test]
fn support_3wheel_oblique_stair_entry() {
    let (sx, sy, sz, res) = (60usize, 40usize, 36usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.0, -0.60];
    cfg.aabb_max = [2.0, 1.0, 1.20];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        .with_body_profile(profile);
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };

    let paint = |buf: &mut [u8], cx: f64, cy: f64, cz: f64| {
        let ix0 = grid.axes[0].index(cx - 0.05) as usize;
        let ix1 = grid.axes[0].index(cx + 0.05) as usize;
        let iy0 = grid.axes[1].index(cy - 0.05) as usize;
        let iy1 = grid.axes[1].index(cy + 0.05) as usize;
        let iz = grid.axes[2].index(cz) as usize;
        for ix in ix0..=ix1 {
            for iy in iy0..=iy1 {
                set_bit(buf, sx, sy, ix, iy, iz);
            }
        }
    };

    let mut sup1 = vec![0u8; bytes];
    paint(&mut sup1, 0.90, 0.22, 0.025);
    paint(&mut sup1, 0.90, -0.22, 0.425);
    paint(&mut sup1, 0.10, -0.22, 0.025);
    let view1 = grid.view(bits).with_surface_layers(&sup1, &obs, &kf);
    assert_eq!(
        view1.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.46, 0.0),
        SupportQuery::Unobserved,
        "3-wheel pose with void under 4th leg must not invent phantom 4th-leg support"
    );

    let mut sup2 = vec![0u8; bytes];
    paint(&mut sup2, 0.90, 0.22, 0.025);
    paint(&mut sup2, 0.90, -0.22, 0.475);
    paint(&mut sup2, 0.10, 0.22, 0.025);
    paint(&mut sup2, 0.10, -0.22, 0.025);
    let view2 = grid.view(bits).with_surface_layers(&sup2, &obs, &kf);
    match view2.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.46, 0.0) {
        SupportQuery::Supported(sp) => {
            assert!(sp.pitch > 0.15 && sp.roll.abs() < 0.55, "unexpected 4-wheel oblique pose: {sp:?}");
        }
        other => panic!("4-wheel oblique stair entry must stay Supported, got {other:?}"),
    }

    let mut sup3 = vec![0u8; bytes];
    paint(&mut sup3, 0.90, 0.22, 0.025);
    paint(&mut sup3, 0.10, 0.22, 0.025);
    paint(&mut sup3, 0.90, -0.22, -0.425);
    paint(&mut sup3, 0.10, -0.22, -0.425);
    let view3 = grid.view(bits).with_surface_layers(&sup3, &obs, &kf);
    assert_eq!(
        view3.query_4wheel_support_pitched([0.50, 0.0], 0.0, 0.46, 0.0),
        SupportQuery::Blocked,
        "full-side cliff drop-off must return Blocked"
    );
}

// Pitched stairs tolerate occluded treads when obstacle_bits are clear, while
// air drop-offs and flat unobserved ledges remain blocked.
#[test]
fn braking_full_body_stair_unobserved() {
    let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.5, -0.50];
    cfg.aabb_max = [3.0, 1.5, 1.50];
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        .with_body_profile(BodyProfile3d::default());
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };

    // Support under robot at x in [-0.60, +0.20], z = 0.0; unobserved beyond x = 0.25.
    let floor_iz = ((0.0 - cfg.aabb_min[2]) / res) as usize;
    for ix in 8..=24 {
        for iy in 10..50 {
            set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
        }
    }
    let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        view.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.45, 0.46, 1.0, 0.0, 0.0, 0.30, 1.0, 3.0),
        0,
        "pitched stair braking check must tolerate unobserved forward tread"
    );
    assert_eq!(
        view.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.0, 0.46, 1.0, 0.0, 0.0, 0.30, 1.0, 3.0),
        0,
        "purely unobserved shadow without known_free drop-off is priced by planner, not hard-braked"
    );

    // Air drop-off ahead (known_free below step height) must still return 1 on both flat and pitched.
    for ix in 25..=45 {
        for iy in 10..50 {
            for iz in 0..=4 {
                set_bit(&mut kf, sx, sy, ix, iy, iz);
            }
        }
    }
    let view_drop = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        view_drop.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.45, 0.46, 1.0, 0.0, 0.0, 0.30, 1.0, 3.0),
        1,
        "air drop-off ahead must remain blocked even when pitched"
    );
    assert_eq!(
        view_drop.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.0, 0.46, 1.0, 0.0, 0.0, 0.30, 1.0, 3.0),
        1,
        "flat air drop-off ahead must remain hard-blocked"
    );
}

// Half-off lateral side cliffs stay Unobserved beyond 0.18 m, while confirmed known_free
// drop-offs hard-block braking even on pitched approaches.
#[test]
fn unobs_side_cliff_cap() {
    let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.5, -0.50];
    cfg.aabb_max = [3.0, 1.5, 1.50];
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        .with_body_profile(BodyProfile3d::default());
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let floor_iz = ((0.0 - cfg.aabb_min[2]) / res) as usize;

    // 1. Support only on y >= 0.0: robot centered on y = 0 has FL+RL observed, FR+RR over cliff.
    let y0 = ((0.0 - cfg.aabb_min[1]) / res) as usize;
    for ix in 0..sx {
        for iy in y0..sy {
            set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
        }
    }
    let view_side = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        view_side.query_4wheel_support_pitched([0.45, 0.0], 0.0, 0.46, 0.0),
        SupportQuery::Unobserved,
        "half-off lateral unobserved cliff beyond 0.18 m must not claim Supported"
    );

    // 2. Pitched slope with confirmed drop-off air beyond x = 0.25 hard-blocks fast braking.
    sup.fill(0);
    for ix in 8..=24 {
        for iy in 10..50 {
            set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
        }
    }
    for ix in 25..=50 {
        for iy in 10..50 {
            for iz in 0..=3 {
                set_bit(&mut kf, sx, sy, ix, iy, iz);
            }
        }
    }
    let view_void = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        view_void.braking_occupancy_full_body([0.0, 0.0, 0.46], 0.0, 0.35, 0.46, 1.6, 0.0, 0.0, 0.30, 1.0, 3.0),
        1,
        "pitched braking into confirmed drop-off void must hard-block"
    );
}

// 1-cell wheel shadow on an elevated thin deck / floating stair over scanned lower-floor air
// stays Supported, while a plane-piercing stairwell opening at that wheel still blocks.
#[test]
fn floating_deck_wheel_shadow() {
    let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.5, -0.10];
    cfg.aabb_max = [3.0, 1.5, 1.90];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let deck_iz = grid.axes[2].index(0.825) as usize;
    // Thin elevated deck at z=0.825 m with lower-floor known_free air underneath (z=0.10..0.60 m),
    // and a localized 3x3 shadow right under the FR wheel (+wheelbase_half, -track_half).
    let fr_ix = grid.axes[0].index(profile.wheelbase_half_m) as usize;
    let fr_iy = grid.axes[1].index(-profile.track_half_m) as usize;
    for ix in 0..sx {
        for iy in 0..sy {
            for iz in 4..=(deck_iz - 4) {
                set_bit(&mut kf, sx, sy, ix, iy, iz);
            }
            if (ix as isize - fr_ix as isize).abs() > 1 || (iy as isize - fr_iy as isize).abs() > 1 {
                set_bit(&mut sup, sx, sy, ix, iy, deck_iz);
            }
        }
    }
    let view_shadow = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        view_shadow.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.80 + profile.support_height_m, 0.0),
        SupportQuery::Unobserved,
        "3x3 void under FR over unpierced under-slab air must not invent phantom 4th leg"
    );
    // 1-cell floating-stair ring gap right over scanned Floor 1 support (0.40 m below)
    // must snap to the adjacent stair tread in the 3x3 tire patch instead of plunging to 1F.
    let mut sup_stair = vec![0u8; bytes];
    let mut kf_stair = vec![0u8; bytes];
    let f1_iz = grid.axes[2].index(0.025) as usize;
    let s4_iz = grid.axes[2].index(0.45) as usize;
    for ix in 0..sx {
        for iy in 0..sy {
            set_bit(&mut sup_stair, sx, sy, ix, iy, f1_iz);
            for iz in (f1_iz + 1)..=(s4_iz - 3) {
                set_bit(&mut kf_stair, sx, sy, ix, iy, iz);
            }
            if ix != fr_ix || iy != fr_iy {
                set_bit(&mut sup_stair, sx, sy, ix, iy, s4_iz);
            }
        }
    }
    let view_s4 = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
    match view_s4.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.45 + profile.support_height_m, 0.0) {
        SupportQuery::Supported(sp) => {
            assert!(
                sp.roll.abs() < 0.05 && (sp.base_z - (0.45 + profile.support_height_m)).abs() < 0.06,
                "1-cell stair shadow over Floor 1 must stay on Step 4, got {sp:?}"
            );
        }
        other => panic!("expected Supported on Step 4 over Floor 1, got {other:?}"),
    }

    // Plane-piercing stairwell opening at FR (known_free at deck_iz) must still block.
    set_bit(&mut kf, sx, sy, fr_ix, fr_iy, deck_iz);
    let view_open = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        view_open.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.80 + profile.support_height_m, 0.0),
        SupportQuery::Blocked,
        "plane-piercing stairwell void at FR must return Blocked"
    );
}

// 3x3 tire-patch neighbor snap must not override plane-piercing known_free at a wheel
// center cell when a solid edge sits 1 cell (0.05 m) away over a real stairwell drop.
#[test]
fn wheel_snap_blocks_pierced_gap() {
    let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.5, -0.10];
    cfg.aabb_max = [3.0, 1.5, 1.90];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let fr_ix = grid.axes[0].index(profile.wheelbase_half_m) as usize;
    let fr_iy = grid.axes[1].index(-profile.track_half_m) as usize;

    // 1) Elevated stair tread at z=0.45 m over scanned Floor 1 (z=0.025 m, 0.425 m below)
    // with solid tread adjacent within 1 cell (0.05 m) of FR and plane-piercing known_free.
    let mut sup_stair = vec![0u8; bytes];
    let mut kf_stair = vec![0u8; bytes];
    let f1_iz = grid.axes[2].index(0.025) as usize;
    let s4_iz = grid.axes[2].index(0.45) as usize;
    for ix in 0..sx {
        for iy in 0..sy {
            set_bit(&mut sup_stair, sx, sy, ix, iy, f1_iz);
            for iz in (f1_iz + 1)..=(s4_iz - 3) {
                set_bit(&mut kf_stair, sx, sy, ix, iy, iz);
            }
            if ix != fr_ix || iy != fr_iy {
                set_bit(&mut sup_stair, sx, sy, ix, iy, s4_iz);
            }
        }
    }
    set_bit(&mut kf_stair, sx, sy, fr_ix, fr_iy, s4_iz);
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup_stair, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let view_raw = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
    let view_fast = view_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
    let ref_z = 0.45 + profile.support_height_m;
    assert_eq!(
        view_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
        SupportQuery::Blocked,
        "1-cell pierced opening adjacent to solid tread must return Blocked"
    );
    assert_eq!(
        view_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
        SupportQuery::Blocked,
        "u128 surface columns must match Blocked on 1-cell pierced opening"
    );

    // 2) Elevated deck over deep void (center column misses completely) with solid edge
    // 1 cell away and plane-piercing known_free at deck_iz must also return Blocked.
    let mut sup_deck = vec![0u8; bytes];
    let mut kf_deck = vec![0u8; bytes];
    let deck_iz = grid.axes[2].index(0.825) as usize;
    for ix in 0..sx {
        for iy in 0..sy {
            for iz in 4..=(deck_iz - 4) {
                set_bit(&mut kf_deck, sx, sy, ix, iy, iz);
            }
            if ix != fr_ix || iy != fr_iy {
                set_bit(&mut sup_deck, sx, sy, ix, iy, deck_iz);
            }
        }
    }
    set_bit(&mut kf_deck, sx, sy, fr_ix, fr_iy, deck_iz);
    let view_deck = grid.view(bits).with_surface_layers(&sup_deck, &obs, &kf_deck);
    assert_eq!(
        view_deck.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.80 + profile.support_height_m, 0.0),
        SupportQuery::Blocked,
        "1-cell pierced deck opening adjacent to solid edge must return Blocked"
    );
}

// Over floating slabs (`obs_under_slab_air`), tread-plane known_free alone must veto 3x3
// neighbor snap even when an oblique ray exits the column before reaching `drop_tol`.
#[test]
fn wheel_snap_shallow_pierced_gap() {
    let (sx, sy, sz, res) = (80usize, 60usize, 40usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.5, -0.10];
    cfg.aabb_max = [3.0, 1.5, 1.90];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let fr_ix = grid.axes[0].index(profile.wheelbase_half_m) as usize;
    let fr_iy = grid.axes[1].index(-profile.track_half_m) as usize;

    // 1) Floating stair tread at z=0.45 m over Floor 1: under-slab known_free exists under
    // observed wheels, while FR column has ONLY tread-plane known_free at s4_iz (no deep kf).
    let mut sup_stair = vec![0u8; bytes];
    let mut kf_stair = vec![0u8; bytes];
    let f1_iz = grid.axes[2].index(0.025) as usize;
    let s4_iz = grid.axes[2].index(0.45) as usize;
    for ix in 0..sx {
        for iy in 0..sy {
            set_bit(&mut sup_stair, sx, sy, ix, iy, f1_iz);
            if ix != fr_ix || iy != fr_iy {
                set_bit(&mut sup_stair, sx, sy, ix, iy, s4_iz);
                for iz in (f1_iz + 1)..=(s4_iz - 3) {
                    set_bit(&mut kf_stair, sx, sy, ix, iy, iz);
                }
            }
        }
    }
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup_stair, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let ref_z = 0.45 + profile.support_height_m;
    // Without tread-plane known_free at FR, grazing shadow still snaps to adjacent tread.
    let view_shadow = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
    assert!(
        matches!(
            view_shadow.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
            SupportQuery::Supported(_)
        ),
        "unpierced 1-cell floating stair shadow must stay Supported"
    );
    // Adding ONLY tread-plane known_free at (fr_ix, fr_iy, s4_iz) must block both paths.
    set_bit(&mut kf_stair, sx, sy, fr_ix, fr_iy, s4_iz);
    let view_raw = grid.view(bits).with_surface_layers(&sup_stair, &obs, &kf_stair);
    let view_fast = view_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
    assert_eq!(
        view_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
        SupportQuery::Blocked,
        "shallow tread-plane known_free at FR must block (raw bitmap)"
    );
    assert_eq!(
        view_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_z, 0.0),
        SupportQuery::Blocked,
        "shallow tread-plane known_free at FR must block (u128 cols)"
    );

    // 2) Floating deck over open void (FR column empty below deck): tread-plane known_free
    // alone at deck_iz with solid deck 1 cell away must block both raw and u128 paths.
    let mut sup_deck = vec![0u8; bytes];
    let mut kf_deck = vec![0u8; bytes];
    let deck_iz = grid.axes[2].index(0.825) as usize;
    for ix in 0..sx {
        for iy in 0..sy {
            if ix != fr_ix || iy != fr_iy {
                set_bit(&mut sup_deck, sx, sy, ix, iy, deck_iz);
                for iz in 4..=(deck_iz - 4) {
                    set_bit(&mut kf_deck, sx, sy, ix, iy, iz);
                }
            }
        }
    }
    set_bit(&mut kf_deck, sx, sy, fr_ix, fr_iy, deck_iz);
    build_z_cols_u128(&sup_deck, sx, sy, sz, &mut sup_cols);
    let view_deck_raw = grid.view(bits).with_surface_layers(&sup_deck, &obs, &kf_deck);
    let view_deck_fast = view_deck_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
    let deck_ref_z = 0.80 + profile.support_height_m;
    assert_eq!(
        view_deck_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, deck_ref_z, 0.0),
        SupportQuery::Blocked,
        "shallow deck-plane known_free at FR must block (raw bitmap)"
    );
    assert_eq!(
        view_deck_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, deck_ref_z, 0.0),
        SupportQuery::Blocked,
        "shallow deck-plane known_free at FR must block (u128 cols)"
    );
}

fn build_discrete_stair_grid(
    add_stairs: bool,
) -> (ScanGrid, Vec<u8>, Vec<u8>, usize, usize, usize, f64) {
    let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let ox = -1.0_f64;
    let oy = -1.0_f64;
    let mut stamp = |x: f64, y: f64, z: f64| {
        stamp_pt_inflated(
            &mut inf,
            &mut meas,
            [sx, sy, sz],
            [ox, oy, 0.0],
            res,
            0.25,
            0.24,
            0.10,
            [x, y, z],
        );
    };
    let stair_z = |x: f64| -> f64 {
        if !add_stairs || x < 0.0 {
            0.025
        } else if x >= 1.40 {
            0.025 + 6.0 * 0.16
        } else {
            let k = (x / 0.28).floor() as usize + 1;
            0.025 + (k as f64) * 0.16
        }
    };
    for ix in 0..sx {
        let x = ox + (ix as f64 + 0.5) * res;
        let z = stair_z(x);
        let prev_z = if ix > 0 { stair_z(x - res) } else { z };
        for iy in 4..36 {
            let y = oy + (iy as f64 + 0.5) * res;
            stamp(x, y, z);
            if z > prev_z + 0.01 {
                let mut rz = prev_z;
                while rz < z {
                    stamp(x, y, rz);
                    rz += res;
                }
            }
        }
    }
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.cylinder_offset = 0.19;
    cfg.cylinder_radius = 0.25;
    cfg.clearance_below = 0.10;
    cfg.clearance_above = 0.24;
    cfg.aabb_min = [ox, oy, 0.0];
    cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
    (grid, inf, meas, sx, sy, sz, res)
}

// Discrete 0.16 m / 0.28 m staircase passes flat approach, mid-stair, cresting, and descent.
#[test]
fn discrete_stairs_positive_cases() {
    let (grid, inf, meas, _, _, _, _) = build_discrete_stair_grid(true);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let h = 0.35;

    // 1. Flat approach at pitch = 0.0: flat braking blocks on rising treads, terrain-aware passes.
    let approach = [-0.20, 0.0, 0.025 + h];
    assert_eq!(view.braking_occupancy(approach, 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0), 1);
    assert_eq!(
        view.braking_occupancy_pitched(approach, 0.0, 0.0, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
        0
    );
    assert_eq!(
        view.braking_scale_pitched(approach, 0.0, 0.0, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
        1.0
    );

    // 2. Mid-stair climb at pitch = 0.50 rad.
    let mid = [0.70, 0.0, 0.025 + 3.0 * 0.16 + h];
    assert_eq!(
        view.braking_occupancy_pitched(mid, 0.0, 0.50, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
        0
    );

    // 3. Cresting from Step 5 (pitch = 0.50) onto the flat upper landing without dipping rear cylinder.
    let crest = [1.26, 0.0, 0.025 + 5.0 * 0.16 + h];
    assert_eq!(
        view.braking_occupancy_pitched(crest, 0.0, 0.50, h, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
        0
    );

    // 4. Descending from the flat upper landing at pitch = 0.0 toward -X.
    let descent = [1.65, 0.0, 0.025 + 6.0 * 0.16 + h];
    assert_eq!(
        view.braking_occupancy_pitched(
            descent,
            std::f64::consts::PI,
            0.0,
            h,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        0
    );
}

// Walls, 0.28 m boxes/curbs, stair-tread obstacles, and +0.45 m low overhangs must still stop.
#[test]
fn discrete_stairs_negative_stops() {
    let h = 0.35;
    let ox = -1.0_f64;
    let oy = -1.0_f64;
    let stamp_box = |inf: &mut [u8],
                     meas: &mut [u8],
                     sx: usize,
                     sy: usize,
                     sz: usize,
                     res: f64,
                     x_range: (f64, f64),
                     y_range: (f64, f64),
                     z_range: (f64, f64)| {
        stamp_box_inflated(
            inf,
            meas,
            [sx, sy, sz],
            [ox, oy, 0.0],
            res,
            0.25,
            0.24,
            0.10,
            x_range,
            y_range,
            z_range,
        );
    };

    // 1. Vertical wall on flat ground.
    let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
    stamp_box(&mut inf, &mut meas, sx, sy, sz, res, (0.30, 0.36), (-0.6, 0.6), (0.025, 1.40));
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let ref_z = 0.025 + h;
    assert!((view.follow_surface_z(0.32, 0.0, ref_z, h, 0.22) - ref_z).abs() < 1e-6);
    assert_eq!(
        view.braking_occupancy_pitched(
            [-0.15, 0.0, ref_z],
            0.0,
            0.0,
            h,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1
    );

    // 2. Solid 0.28 m curb/box on flat ground (exceeds climbable riser).
    let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
    stamp_box(&mut inf, &mut meas, sx, sy, sz, res, (0.30, 0.70), (-0.6, 0.6), (0.025, 0.305));
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert!(
        (view.follow_surface_z(0.45, 0.0, ref_z, h, 0.22) - ref_z).abs() < 1e-6,
        "0.28 m box must not lift follow_surface_z"
    );
    assert_eq!(
        view.braking_occupancy_pitched(
            [-0.15, 0.0, ref_z],
            0.0,
            0.0,
            h,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1
    );

    // 3. Obstacle sitting on Step 2 tread must stop both flat approach and pitched mid-stair.
    let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
    stamp_box(
        &mut inf,
        &mut meas,
        sx,
        sy,
        sz,
        res,
        (0.32, 0.52),
        (-0.4, 0.4),
        (0.025 + 2.0 * 0.16, 0.025 + 2.0 * 0.16 + 0.35),
    );
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let step1_z = 0.025 + 0.16 + h;
    assert!((view.follow_surface_z(0.42, 0.0, step1_z, h, 0.22) - step1_z).abs() < 1e-6);
    assert_eq!(
        view.braking_occupancy_pitched(
            [-0.10, 0.0, ref_z],
            0.0,
            0.0,
            h,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1
    );
    assert_eq!(
        view.braking_occupancy_pitched(
            [0.05, 0.0, step1_z],
            0.0,
            0.50,
            h,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1
    );

    // 4. Low overhang (+0.45 m above stairs) must stop both flat approach and pitched climb.
    let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
    for ix in 25..38 {
        let x = ox + (ix as f64 + 0.5) * res;
        let k = (x / 0.28).floor().max(0.0) + 1.0;
        let z_over = 0.025 + k * 0.16 + 0.45;
        stamp_box(
            &mut inf,
            &mut meas,
            sx,
            sy,
            sz,
            res,
            (x, x),
            (-0.6, 0.6),
            (z_over, z_over + 0.10),
        );
    }
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert!((view.follow_surface_z(0.42, 0.0, step1_z, h, 0.22) - step1_z).abs() < 1e-6);
    assert_eq!(
        view.braking_occupancy_pitched(
            [0.05, 0.0, step1_z],
            0.0,
            0.0,
            h,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1
    );
    assert_eq!(
        view.braking_occupancy_pitched(
            [0.05, 0.0, step1_z],
            0.0,
            0.50,
            h,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1
    );

    // 5. Solid 0.28 m box on the flat upper landing must stop even when robot still holds pose_pitch = 0.50.
    let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
    let landing_floor = 0.025 + 6.0 * 0.16;
    let landing_z = landing_floor + h;
    stamp_box(
        &mut inf,
        &mut meas,
        sx,
        sy,
        sz,
        res,
        (1.72, 2.12),
        (-0.6, 0.6),
        (landing_floor, landing_floor + 0.28),
    );
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert_eq!(
        view.surface_cylinder_occupancy_pitched([1.56, 0.0, landing_z], 0.0, 0.50, h),
        1,
        "pitched cresting pose must not vault a 0.28 m box on the upper landing"
    );
    assert_eq!(
        view.braking_occupancy_pitched(
            [1.45, 0.0, landing_z],
            0.0,
            0.50,
            h,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1,
        "pitched braking on upper landing must stop before a 0.28 m box"
    );
}

// blocked_reference_span stays clear on unobstructed discrete stairs yet flags stair-tread obstacles.
#[test]
fn blocked_span_pitched_stairs() {
    let h = 0.35;
    let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    // Route across lower flat landing -> 6 discrete 0.16/0.28 risers -> upper flat landing.
    let route = [
        -0.60,
        0.0,
        0.025 + h,
        -0.14,
        0.0,
        0.025 + h,
        1.54,
        0.0,
        0.025 + 6.0 * 0.16 + h,
        2.20,
        0.0,
        0.025 + 6.0 * 0.16 + h,
    ];
    let clear = view.blocked_reference_span([-0.50, 0.0, 0.025 + h], &route, 0.05);
    assert!(
        clear.is_none(),
        "unobstructed discrete stairs must not produce a static blocked span, got {clear:?}"
    );

    // Add a real 0.35 m obstacle on Step 2 tread (x in [0.32, 0.52]) -> must report blocked span.
    let dz_dn = (0.24_f64 / res).ceil() as isize;
    let dz_up = (0.10_f64 / res).ceil() as isize;
    for ix in 26..=30 {
        for iy in 14..=26 {
            for iz in 7..=14 {
                stamp_voxel_inflated(
                    &mut inf,
                    &mut meas,
                    [sx, sy, sz],
                    res,
                    0.25,
                    0.24,
                    0.10,
                    ix as isize,
                    iy as isize,
                    iz as isize,
                );
            }
        }
    }
    let blocked_view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let span = blocked_view
        .blocked_reference_span([-0.50, 0.0, 0.025 + h], &route, 0.05)
        .expect("stair-tread obstacle must produce a static blocked span");
    assert!(
        (span.0[0] - 0.42).abs() <= 0.45,
        "expected blocked span centered near obstacle x=0.42, got {span:?}"
    );

    // Low +0.45 m overhang above stairs must also produce a static blocked span.
    let (grid2, mut inf2, mut meas2, sx, sy, sz, res) = build_discrete_stair_grid(true);
    for ix in 26..=36 {
        let x = -1.0 + (ix as f64 + 0.5) * res;
        let k = (x / 0.28).floor().max(0.0) + 1.0;
        let iz_over = ((0.025 + k * 0.16 + 0.45) / res).floor() as usize;
        for iy in 12..=28 {
            if iz_over < sz {
                set_bit(&mut meas2, sx, sy, ix, iy, iz_over);
                for dz in -dz_dn..=dz_up {
                    let nz = iz_over as isize + dz;
                    if nz >= 0 && nz < sz as isize {
                        set_bit(&mut inf2, sx, sy, ix, iy, nz as usize);
                    }
                }
            }
        }
    }
    let over_view = grid2.view(ScanBitmaps {
        inflated: &inf2,
        measured: &meas2,
    });
    assert!(
        over_view
            .blocked_reference_span([-0.50, 0.0, 0.025 + h], &route, 0.05)
            .is_some(),
        "low +0.45 m overhang on stairs must produce a static blocked span"
    );
}

// Stair scan holes beside walls/handrails/next risers still bridge to clear tread neighbors;
// a hole completely enclosed by obstacle columns still returns Blocked.
#[test]
fn stair_hole_beside_wall() {
    let h = 0.35;
    let assert_clear = |got: SurfaceProbe, expected: f64| match got {
        SurfaceProbe::Clear(z) => {
            assert!(
                (z - expected).abs() < 1e-6,
                "expected Clear({expected}), got Clear({z})"
            )
        }
        other => panic!("expected Clear({expected}), got {other:?}"),
    };
    let clear_col = |meas: &mut [u8], sx: usize, sy: usize, sz: usize, ix: usize, iy: usize| {
        for iz in 0..sz {
            let lin = (iz * sy + iy) * sx + ix;
            meas[lin >> 3] &= !(1u8 << (lin & 7));
        }
    };

    // 1. Scan hole at Step 1 (ix=22, iy=20) with solid wall columns 10 cm (iy=22) and 5 cm (iy=21) away.
    let (grid, inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
    clear_col(&mut meas, sx, sy, sz, 22, 20);
    for iz in 3..25 {
        set_bit(&mut meas, sx, sy, 22, 22, iz);
    }
    let ref_z = 0.025 + h;
    let expected_step1 = 0.175 + h;
    let bits1 = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    assert_clear(
        grid.probe_surface_z(bits1, 0.125, 0.0, ref_z, h, 0.22),
        expected_step1,
    );
    assert!(
        (grid.follow_surface_z(bits1, 0.125, 0.0, ref_z, h, 0.22) - expected_step1).abs()
            < 1e-6
    );
    for iz in 3..25 {
        set_bit(&mut meas, sx, sy, 22, 21, iz);
    }
    let bits1_close = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    assert_clear(
        grid.probe_surface_z(bits1_close, 0.125, 0.0, ref_z, h, 0.22),
        expected_step1,
    );

    // 2. Scan-ring hole on Step 2 (ix=30, iy=20) directly before Step 3's riser (ix=31),
    // with a high handrail 10 cm laterally in measured bits and a side wall outside body radius (y >= 0.375 m).
    let (grid2, inf2, mut meas2, sx, sy, sz, _) = build_discrete_stair_grid(true);
    clear_col(&mut meas2, sx, sy, sz, 30, 20);
    let step1_z = 0.175 + h;
    let expected_step2 = 0.325 + h;
    let handrail_iz = ((0.325 + 0.50) / res).floor() as usize;
    set_bit(&mut meas2, sx, sy, 30, 22, handrail_iz);
    let bits2_rail = ScanBitmaps {
        inflated: &inf2,
        measured: &meas2,
    };
    assert_clear(
        grid2.probe_surface_z(bits2_rail, 0.525, 0.0, step1_z, h, 0.22),
        expected_step2,
    );

    let (grid3, mut inf3, mut meas3, sx, sy, sz, _) = build_discrete_stair_grid(true);
    clear_col(&mut meas3, sx, sy, sz, 30, 20);
    // Side wall at y = 0.375 m (iy = 27), inflated 0.25 m leaves robot centerline y = 0.0 clear.
    for ix in 20..42 {
        for iy in 27..=28 {
            for iz in 3..30 {
                stamp_voxel_inflated(
                    &mut inf3,
                    &mut meas3,
                    [sx, sy, sz],
                    res,
                    0.25,
                    0.24,
                    0.10,
                    ix as isize,
                    iy as isize,
                    iz as isize,
                );
            }
        }
    }
    let view3 = grid3.view(ScanBitmaps {
        inflated: &inf3,
        measured: &meas3,
    });
    let pose_at_hole = [0.335, 0.0, 0.325 + h];
    assert_eq!(
        view3.surface_cylinder_occupancy_pitched(pose_at_hole, 0.0, 0.50, h),
        0
    );
    assert_eq!(
        view3.braking_occupancy_pitched(
            pose_at_hole,
            0.0,
            0.50,
            h,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        0
    );

    // 3. Hole completely surrounded by a 5x5 block of 0.40 m obstacle columns must still return Blocked.
    let (flat_grid, mut flat_inf, mut flat_meas, sx, sy, sz, _) =
        build_discrete_stair_grid(false);
    for ix in 28..=32 {
        for iy in 18..=22 {
            if ix == 30 && iy == 20 {
                continue;
            }
            for iz in 0..=8 {
                set_bit(&mut flat_meas, sx, sy, ix, iy, iz);
                set_bit(&mut flat_inf, sx, sy, ix, iy, iz);
            }
        }
    }
    clear_col(&mut flat_meas, sx, sy, sz, 30, 20);
    let flat_bits = ScanBitmaps {
        inflated: &flat_inf,
        measured: &flat_meas,
    };
    assert_eq!(
        flat_grid.probe_surface_z(flat_bits, 0.525, 0.025, ref_z, h, 0.22),
        SurfaceProbe::Blocked
    );
    assert!(
        (flat_grid.follow_surface_z(flat_bits, 0.525, 0.025, ref_z, h, 0.22) - ref_z).abs()
            < 1e-6
    );
}

// Flat upper landing must still brake for obstacles sitting on descending stair treads.
#[test]
fn landing_brakes_on_descent() {
    let h = 0.35;
    let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
    // Build flat upper landing at x in [-1.0, 0.0] at z = 0.345, descending treads at x > 0.0.
    meas.fill(0);
    inf.fill(0);
    for ix in 0..sx {
        let x = -1.0 + (ix as f64 + 0.5) * res;
        let floor_z = if x <= 0.0 {
            0.345
        } else {
            let k = (x / 0.28).floor() + 1.0;
            (0.345 - k * 0.16).max(0.025)
        };
        let iz = ((floor_z / res).floor() as usize).min(sz - 1);
        for iy in 0..sy {
            set_bit(&mut meas, sx, sy, ix, iy, iz);
        }
    }
    // Place a box resting on Step 2 (x in [0.35, 0.55], y in [-0.20, 0.20], z in [0.025, 0.48]),
    // vertically inflated up to z = 0.60 (< flat landing body height 0.695).
    for ix in 27..=31 {
        for iy in 16..=24 {
            for iz in 1..=9 {
                set_bit(&mut meas, sx, sy, ix, iy, iz);
            }
            for iz in 0..=11 {
                set_bit(&mut inf, sx, sy, ix, iy, iz);
            }
        }
    }
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let flat_occ = view.braking_occupancy(
        [-0.15, 0.0, 0.345 + h],
        0.0,
        0.8,
        0.0,
        0.0,
        0.25,
        1.5,
        2.0,
    );
    assert_eq!(
        flat_occ, 0,
        "flat check at landing height should miss lower-tread obstacle"
    );
    let occ = view.braking_occupancy_pitched(
        [-0.15, 0.0, 0.345 + h],
        0.0,
        0.0,
        h,
        0.8,
        0.0,
        0.0,
        0.25,
        1.5,
        2.0,
    );
    assert_ne!(
        occ, 0,
        "descending stair obstacle below flat landing must trigger braking"
    );
}

// Preserve crouched stance Z offset and bridge 2-step 0.30 m wheelbases on discrete stairs.
#[test]
fn stance_z_and_long_wheelbase() {
    let (grid, mut inf, meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
    // Crouched stance: floor at 0.025, actual body Z = 0.325 (center of iz=6), support_h = 0.43.
    // Stamp the front cylinder center for pose [0.05, 0.0, 0.325] (x = 0.24, y = 0.0, z = 0.325).
    let ix_front = ((0.05_f64 + grid.cylinder_offset + 1.0) / res).floor() as usize;
    let iy_front = ((0.0_f64 + 1.0) / res).floor() as usize;
    let iz_obs = (0.325_f64 / res).floor() as usize;
    if iz_obs < sz {
        set_bit(&mut inf, sx, sy, ix_front, iy_front, iz_obs);
    }
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert_ne!(
        view.surface_cylinder_occupancy_pitched([0.05, 0.0, 0.325], 0.0, 0.0, 0.43),
        0,
        "crouched stance must not teleport body Z upward past low obstacle"
    );
    assert_eq!(
        view.surface_cylinder_occupancy_pitched([0.05, 0.0, 0.455], 0.0, 0.0, 0.43),
        0,
        "standing height must clear voxel at crouched body Z"
    );

    // Long wheelbase (0.30 m) on clean discrete stairs must remain collision-free.
    let (mut st_grid, st_inf, st_meas, _, _, _, _) = build_discrete_stair_grid(true);
    st_grid.cylinder_offset = 0.30;
    let st_view = st_grid.view(ScanBitmaps {
        inflated: &st_inf,
        measured: &st_meas,
    });
    let h = 0.35;
    assert_eq!(
        st_view.surface_cylinder_occupancy_pitched([0.335, 0.0, 0.325 + h], 0.0, 0.50, h),
        0,
        "0.30 m wheelbase on clean discrete stairs must not falsely collide"
    );
}

// ray_occluded detects low-box floor shadows while ignoring overhead lintels.
#[test]
fn ray_occluded_sightline() {
    let h = 0.45;
    let (grid, inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
    // Low box at x = 0.50..0.60, y = -0.10..0.10, z = 0.15..0.22 (below body height 0.45).
    let iz_low = (0.20_f64 / res).floor() as usize;
    for ix in 30..=32 {
        for iy in 18..=22 {
            set_bit(&mut meas, sx, sy, ix, iy, iz_low);
        }
    }
    let low_view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert!(
        low_view.ray_occluded([0.0, 0.0, h], [1.2, 0.0, h], h),
        "0.20 m low box must occlude the sensor-to-floor sightline"
    );

    // Overhead lintel at z = 0.58 (above sensor height 0.45) must NOT mask a drop-off.
    let (_, inf2, mut meas2, _, _, _, _) = build_discrete_stair_grid(false);
    let iz_hi = (0.58_f64 / res).floor() as usize;
    if iz_hi < sz {
        for ix in 30..=32 {
            for iy in 18..=22 {
                set_bit(&mut meas2, sx, sy, ix, iy, iz_hi);
            }
        }
    }
    let hi_view = grid.view(ScanBitmaps {
        inflated: &inf2,
        measured: &meas2,
    });
    assert!(
        !hi_view.ray_occluded([0.0, 0.0, h], [1.2, 0.0, h], h),
        "overhead lintel above sensor height must not report floor occlusion"
    );
}

// Thunder V4 (h=0.39, clearance_below=0.05) approaching 0.28 m solid box and Go2 (h=0.35)
// approaching 0.15 m step under 0.675 m low overhead beam must both stop.
#[test]
fn tv4_box_and_step_overhang() {
    let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
    let (ox, oy) = (-1.0_f64, -1.0_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let stamp_box = |inf: &mut [u8],
                     meas: &mut [u8],
                     r_m: f64,
                     dz_dn_m: f64,
                     dz_up_m: f64,
                     xr: (f64, f64),
                     yr: (f64, f64),
                     zr: (f64, f64)| {
        stamp_box_inflated(
            inf,
            meas,
            [sx, sy, sz],
            [ox, oy, 0.0],
            res,
            r_m,
            dz_dn_m,
            dz_up_m,
            xr,
            yr,
            zr,
        );
    };

    // (a) Thunder V4 (h=0.39, clearance_below=0.05) approaching 0.28 m solid box.
    let mut inf_tv4 = vec![0u8; bytes];
    let mut meas_tv4 = vec![0u8; bytes];
    stamp_box(
        &mut inf_tv4,
        &mut meas_tv4,
        0.31,
        0.35,
        0.05,
        (-1.0, 3.9),
        (-0.8, 0.8),
        (0.025, 0.025),
    );
    stamp_box(
        &mut inf_tv4,
        &mut meas_tv4,
        0.31,
        0.35,
        0.05,
        (0.30, 0.70),
        (-0.6, 0.6),
        (0.025, 0.305),
    );
    let mut cfg_tv4 = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg_tv4.cylinder_offset = 0.17;
    cfg_tv4.cylinder_radius = 0.31;
    cfg_tv4.clearance_below = 0.05;
    cfg_tv4.clearance_above = 0.35;
    cfg_tv4.aabb_min = [ox, oy, 0.0];
    cfg_tv4.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
    let grid_tv4 = ScanGrid::from_parts(&cfg_tv4, Vec::new(), Vec::new());
    let view_tv4 = grid_tv4.view(ScanBitmaps {
        inflated: &inf_tv4,
        measured: &meas_tv4,
    });
    let tv4_z = 0.025 + 0.39;
    // Flat torso slice misses the 0.28 m box (0.305 + 0.05 < 0.415), proving why terrain + shin veto is required.
    assert_eq!(
        view_tv4.braking_occupancy([-0.15, 0.0, tv4_z], 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
        0
    );
    assert_eq!(
        view_tv4.surface_cylinder_occupancy_pitched([0.16, 0.0, tv4_z], 0.0, 0.0, 0.39),
        1,
        "SurfaceProbe::Blocked on 0.28 m box must veto surface occupancy"
    );
    assert_eq!(
        view_tv4.braking_occupancy_pitched(
            [-0.15, 0.0, tv4_z],
            0.0,
            0.0,
            0.39,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1,
        "Thunder V4 approaching 0.28 m solid box must stop"
    );
    assert!(
        view_tv4.braking_scale_pitched(
            [0.05, 0.0, tv4_z],
            0.0,
            0.0,
            0.39,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ) <= 1e-6,
        "Thunder V4 next to 0.28 m box must clamp braking scale to zero"
    );

    // (b) Go2 (h=0.35, floor 0.025 m) approaching 0.15 m step (0.175 m) under 0.675 m overhead beam.
    let mut inf_go2 = vec![0u8; bytes];
    let mut meas_go2 = vec![0u8; bytes];
    stamp_box(
        &mut inf_go2,
        &mut meas_go2,
        0.25,
        0.24,
        0.10,
        (-1.0, -0.01),
        (-0.8, 0.8),
        (0.025, 0.025),
    );
    stamp_box(
        &mut inf_go2,
        &mut meas_go2,
        0.25,
        0.24,
        0.10,
        (0.0, 2.0),
        (-0.8, 0.8),
        (0.025, 0.175),
    );
    stamp_box(
        &mut inf_go2,
        &mut meas_go2,
        0.25,
        0.24,
        0.10,
        (0.05, 0.65),
        (-0.8, 0.8),
        (0.675, 0.725),
    );
    let mut cfg_go2 = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg_go2.cylinder_offset = 0.19;
    cfg_go2.cylinder_radius = 0.25;
    cfg_go2.clearance_below = 0.10;
    cfg_go2.clearance_above = 0.24;
    cfg_go2.aabb_min = [ox, oy, 0.0];
    cfg_go2.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
    let grid_go2 = ScanGrid::from_parts(&cfg_go2, Vec::new(), Vec::new());
    let view_go2 = grid_go2.view(ScanBitmaps {
        inflated: &inf_go2,
        measured: &meas_go2,
    });
    let go2_z = 0.025 + 0.35;
    // Flat slice at z=0.375 sits between step inflation (<=0.30) and beam inflation (>=0.40).
    assert_eq!(
        view_go2.braking_occupancy([-0.20, 0.0, go2_z], 0.0, 0.6, 0.0, 0.0, 0.2, 1.5, 2.0),
        0
    );
    assert_eq!(
        view_go2.surface_cylinder_occupancy_pitched([0.0, 0.0, go2_z], 0.0, 0.0, 0.35),
        1,
        "stepping onto 0.15 m riser under 0.675 m beam must be blocked"
    );
    assert_eq!(
        view_go2.braking_occupancy_pitched(
            [-0.20, 0.0, go2_z],
            0.0,
            0.0,
            0.35,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1,
        "Go2 approaching 0.15 m step with 0.675 m low overhead beam must stop"
    );
}

// Moving obstacle (min_z=0.46) hitting pitched front cylinder (0.525) when body center is 0.45.
#[test]
fn pitched_front_pred_hit() {
    let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
    let bytes = (sx * sy * sz).div_ceil(8);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let pred = LtScanPrediction {
        start_x: 0.38,
        start_y: 0.0,
        end_x: 0.20,
        end_y: 0.0,
        radius: 0.35,
        min_z: 0.46,
        max_z: 1.60,
    };
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.cylinder_offset = 0.19;
    cfg.cylinder_radius = 0.25;
    cfg.aabb_min = [-1.0, -1.0, 0.0];
    cfg.aabb_max = [3.0, 1.0, 2.0];
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), vec![pred]);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let start = [0.0, 0.0, 0.45];
    let end = [0.15, 0.0, 0.45];
    let pitch = (0.075_f64 / 0.19).asin(); // z_front = 0.525, z_rear = 0.375
    assert!(!grid.timed_prediction_intersects(start, 0.0, end, 0.0, 0.0, 0.4));
    assert!(grid.timed_prediction_intersects_pitched(
        start,
        0.0,
        [0.375, 0.525],
        end,
        0.0,
        [0.375, 0.525],
        0.0,
        0.4,
    ));
    assert!(grid.prediction_intersects_pitched(
        start,
        0.0,
        [0.375, 0.525],
        end,
        0.0,
        [0.375, 0.525]
    ));
    assert_eq!(
        view.braking_occupancy_pitched(start, 0.0, pitch, 0.0, 0.5, 0.0, 0.0, 0.2, 1.5, 2.0),
        1,
        "pitched braking must detect moving obstacle intersecting front cylinder at z=0.525"
    );

    // Moving obstacle strictly above the pitched front cylinder (min_z=0.60 > 0.525) remains clear.
    let high_pred = LtScanPrediction { min_z: 0.60, ..pred };
    let hi_grid = ScanGrid::from_parts(&cfg, Vec::new(), vec![high_pred]);
    let hi_view = hi_grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert!(!hi_grid.timed_prediction_intersects_pitched(
        start,
        0.0,
        [0.375, 0.525],
        end,
        0.0,
        [0.375, 0.525],
        0.0,
        0.4,
    ));
    assert_eq!(
        hi_view.braking_occupancy_pitched(start, 0.0, pitch, 0.0, 0.5, 0.0, 0.0, 0.2, 1.5, 2.0),
        0
    );
}

// Real 0.23 m discrete risers (0.025 -> 0.255 m, layer 0 -> layer 5) pass on 5 cm grid
// while 0.28 m solid boxes stop strictly across phases.
#[test]
fn riser_23cm_passes_box_28cm_stops() {
    let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
    let (ox, oy) = (-1.0_f64, -1.0_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let stamp_pt = |inf: &mut [u8],
                    meas: &mut [u8],
                    r_m: f64,
                    dz_dn_m: f64,
                    dz_up_m: f64,
                    x: f64,
                    y: f64,
                    z: f64| {
        stamp_pt_inflated(
            inf,
            meas,
            [sx, sy, sz],
            [ox, oy, 0.0],
            res,
            r_m,
            dz_dn_m,
            dz_up_m,
            [x, y, z],
        );
    };

    // 1. Multi-step 0.23 m / 0.28 m discrete stairs starting at 0.025 -> 0.255 (layer 0 -> layer 5).
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let stair_z = |x: f64| -> f64 {
        if x < 0.0 {
            0.025
        } else if x >= 0.84 {
            0.025 + 3.0 * 0.23
        } else {
            let k = (x / 0.28).floor() + 1.0;
            0.025 + k * 0.23
        }
    };
    for ix in 0..sx {
        let x = ox + (ix as f64 + 0.5) * res;
        let z = stair_z(x);
        let prev_z = if ix > 0 { stair_z(x - res) } else { z };
        for iy in 4..36 {
            let y = oy + (iy as f64 + 0.5) * res;
            stamp_pt(&mut inf, &mut meas, 0.25, 0.24, 0.10, x, y, z);
            if z > prev_z + 0.01 {
                let mut rz = prev_z;
                while rz < z {
                    stamp_pt(&mut inf, &mut meas, 0.25, 0.24, 0.10, x, y, rz);
                    rz += res;
                }
            }
        }
    }
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.cylinder_offset = 0.19;
    cfg.cylinder_radius = 0.25;
    cfg.clearance_below = 0.10;
    cfg.clearance_above = 0.24;
    cfg.aabb_min = [ox, oy, 0.0];
    cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let view = grid.view(bits);
    let h = 0.35;
    let ref_z = 0.025 + h;
    assert!(
        matches!(
            grid.probe_surface_z(bits, 0.10, 0.0, ref_z, h, SURFACE_MAX_DZ_M),
            SurfaceProbe::Clear(_)
        ),
        "0.025 -> 0.255 m (layer 0 -> layer 5) riser must resolve Clear"
    );
    assert_eq!(
        view.braking_occupancy_pitched(
            [-0.20, 0.0, ref_z],
            0.0,
            0.0,
            h,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        0,
        "flat approach onto 0.23 m discrete riser must pass"
    );

    // 2. Solid 0.28 m box on z = 0.00 m floor (0.00 -> 0.28, layer 0 -> layer 5 with pos[2] = 0.00 + h) must stop.
    let mut inf_b = vec![0u8; bytes];
    let mut meas_b = vec![0u8; bytes];
    for ix in 0..sx {
        let x = ox + (ix as f64 + 0.5) * res;
        for iy in 4..36 {
            let y = oy + (iy as f64 + 0.5) * res;
            stamp_pt(&mut inf_b, &mut meas_b, 0.25, 0.24, 0.10, x, y, 0.00);
            if (0.15..=0.55).contains(&x) {
                let mut rz = 0.05;
                while rz <= 0.28 + 1e-6 {
                    stamp_pt(&mut inf_b, &mut meas_b, 0.25, 0.24, 0.10, x, y, rz);
                    rz += res;
                }
            }
        }
    }
    let bits_b = ScanBitmaps {
        inflated: &inf_b,
        measured: &meas_b,
    };
    let view_b = grid.view(bits_b);
    assert_eq!(
        grid.probe_surface_z(bits_b, 0.35, 0.0, h, h, SURFACE_MAX_DZ_M),
        SurfaceProbe::Blocked,
        "0.28 m solid box on z=0.00 floor must return Blocked"
    );
    assert_eq!(
        view_b.braking_occupancy_pitched(
            [-0.15, 0.0, h],
            0.0,
            0.0,
            h,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1,
        "0.28 m solid box must stop braking"
    );
}

// Thunder V4 passes 0.16/0.28 stairs (ascent/descent/oblique) while 0.28 m side boxes
// and narrow stepped curbs remain blocked.
#[test]
fn tv4_stairs_clear_and_box_blocked() {
    let (sx, sy, sz, res) = (100usize, 50usize, 40usize, 0.05);
    let (ox, oy) = (-1.0_f64, -1.25_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let stamp_pt = |inf: &mut [u8], meas: &mut [u8], x: f64, y: f64, z: f64| {
        stamp_pt_inflated(
            inf,
            meas,
            [sx, sy, sz],
            [ox, oy, 0.0],
            res,
            0.31,
            0.35,
            0.05,
            [x, y, z],
        );
    };
    let stair_z = |x: f64| -> f64 {
        if x < 0.0 {
            0.025
        } else if x >= 6.0 * 0.28 {
            0.025 + 6.0 * 0.16
        } else {
            0.025 + ((x / 0.28).floor() + 1.0) * 0.16
        }
    };
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    for ix in 0..sx {
        let x = ox + (ix as f64 + 0.5) * res;
        let z = stair_z(x);
        let prev_z = if ix > 0 { stair_z(x - res) } else { z };
        for iy in 2..(sy - 2) {
            let y = oy + (iy as f64 + 0.5) * res;
            stamp_pt(&mut inf, &mut meas, x, y, z);
            if z > prev_z + 0.01 {
                let mut rz = prev_z;
                while rz < z {
                    stamp_pt(&mut inf, &mut meas, x, y, rz);
                    rz += res;
                }
            }
        }
    }
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.cylinder_offset = 0.17;
    cfg.cylinder_radius = 0.31;
    cfg.clearance_below = 0.05;
    cfg.clearance_above = 0.35;
    cfg.aabb_min = [ox, oy, 0.0];
    cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let h = 0.39;

    // Flat approach directly before Step 1 (front cylinder at x = -0.01 within 0.31 m of Step 2).
    assert_eq!(
        view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
        0
    );
    assert_eq!(
        view.braking_occupancy_pitched(
            [-0.18, 0.0, 0.025 + h],
            0.0,
            0.0,
            h,
            0.5,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        0
    );
    // Mid-stair tread, oblique 30-deg approach, and descending approach all stay clear.
    assert_eq!(
        view.surface_cylinder_occupancy_pitched([0.38, 0.0, 0.345 + h], 0.0, 0.45, h),
        0
    );
    assert_eq!(
        view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.52, 0.0, h),
        0
    );
    assert_eq!(
        view.surface_cylinder_occupancy_pitched(
            [-0.18, 0.0, 0.025 + h],
            std::f64::consts::PI,
            0.0,
            h
        ),
        0
    );

    // Place a 0.28 m solid box on the side of the approach (y in [0.225, 0.55]): must block.
    let mut inf_side = inf.clone();
    let mut meas_side = meas.clone();
    for ix in 16..24 {
        let x = ox + (ix as f64 + 0.5) * res;
        for iy in 29..36 {
            let y = oy + (iy as f64 + 0.5) * res;
            for rz in [0.025, 0.075, 0.125, 0.175, 0.225, 0.275, 0.305] {
                stamp_pt(&mut inf_side, &mut meas_side, x, y, rz);
            }
        }
    }
    let side_view = grid.view(ScanBitmaps {
        inflated: &inf_side,
        measured: &meas_side,
    });
    assert_eq!(
        side_view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
        1,
        "0.28 m box beside stairs must still block Thunder V4"
    );

    // Narrow 8 cm chamfered/stepped curb (< 0.20 m from cylinder) rising to 0.305 m must block.
    let mut inf_curb = vec![0u8; bytes];
    let mut meas_curb = vec![0u8; bytes];
    for ix in 0..sx {
        let x = ox + (ix as f64 + 0.5) * res;
        for iy in 2..(sy - 2) {
            let y = oy + (iy as f64 + 0.5) * res;
            stamp_pt(&mut inf_curb, &mut meas_curb, x, y, 0.025);
            if (0.05..0.11).contains(&x) {
                for rz in [0.075, 0.125, 0.175] {
                    stamp_pt(&mut inf_curb, &mut meas_curb, x, y, rz);
                }
            } else if (0.11..0.35).contains(&x) {
                for rz in [0.075, 0.125, 0.175, 0.225, 0.275, 0.305] {
                    stamp_pt(&mut inf_curb, &mut meas_curb, x, y, rz);
                }
            }
        }
    }
    let curb_view = grid.view(ScanBitmaps {
        inflated: &inf_curb,
        measured: &meas_curb,
    });
    assert_eq!(
        curb_view.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
        1,
        "narrow chamfered 0.28 m curb within 0.20 m must remain blocked"
    );

    // Shifted Z frame (grid_from_planning_translation[2]=0.50, aabb_min[2]=0.40) must not
    // bypass shin-layer detection when planning z_shin (0.355) < grid aabb_min[2] (0.40).
    let oz_shift = 0.40_f64;
    let mut inf_sh = vec![0u8; bytes];
    let mut meas_sh = vec![0u8; bytes];
    let stamp_shifted = |inf_b: &mut [u8], meas_b: &mut [u8], x: f64, y: f64, gz: f64| {
        stamp_pt_inflated(
            inf_b,
            meas_b,
            [sx, sy, sz],
            [ox, oy, oz_shift],
            res,
            0.31,
            0.35,
            0.05,
            [x, y, gz],
        );
    };
    for ix in 0..sx {
        let x = ox + (ix as f64 + 0.5) * res;
        for iy in 2..(sy - 2) {
            let y = oy + (iy as f64 + 0.5) * res;
            stamp_shifted(&mut inf_sh, &mut meas_sh, x, y, 0.525); // planning floor 0.025 + 0.50
            if (0.20..=0.55).contains(&x) && (-0.5..=0.5).contains(&y) {
                for gz in [0.575, 0.625, 0.675, 0.725, 0.775, 0.805] {
                    stamp_shifted(&mut inf_sh, &mut meas_sh, x, y, gz);
                }
            }
        }
    }
    let mut cfg_sh = cfg;
    cfg_sh.aabb_min = [ox, oy, oz_shift];
    cfg_sh.aabb_max = [
        ox + sx as f64 * res,
        oy + sy as f64 * res,
        oz_shift + sz as f64 * res,
    ];
    cfg_sh.grid_from_planning_translation = [0.0, 0.0, 0.50];
    let g_sh = ScanGrid::from_parts(&cfg_sh, Vec::new(), Vec::new());
    let v_sh = g_sh.view(ScanBitmaps {
        inflated: &inf_sh,
        measured: &meas_sh,
    });
    assert_eq!(
        v_sh.surface_cylinder_occupancy_pitched([-0.18, 0.0, 0.025 + h], 0.0, 0.0, h),
        1,
        "shifted Z frame must still enforce Thunder V4 shin-layer box veto"
    );
}

// Non-zero grid_from_planning_translation[2] preserves overhead beam checks,
// crouched braking stays crouched across i >= 1, and 10 cm scan-ring gaps bridge cleanly.
#[test]
fn crouch_braking_and_ring_gap() {
    let (grid_base, mut inf, meas, sx, sy, sz, res) = build_discrete_stair_grid(false);
    // Stamp low obstacle at x = 0.55 (front cylinder center for pos.x = 0.36), z = 0.325 (iz = 6).
    let ix_obs = ((0.55_f64 + 1.0) / res).floor() as usize;
    let iy_obs = ((0.0_f64 + 1.0) / res).floor() as usize;
    let iz_obs = (0.325_f64 / res).floor() as usize;
    set_bit(&mut inf, sx, sy, ix_obs, iy_obs, iz_obs);
    set_bit(&mut inf, sx, sy, ix_obs + 1, iy_obs, iz_obs);
    let view = grid_base.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert_eq!(
        view.braking_occupancy_pitched(
            [0.05, 0.0, 0.325],
            0.0,
            0.0,
            0.43,
            0.8,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1,
        "crouched braking must stay at crouched Z across i >= 1 and hit z=0.325 obstacle"
    );
    assert_eq!(
        view.braking_occupancy_pitched(
            [0.05, 0.0, 0.455],
            0.0,
            0.0,
            0.43,
            0.8,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        0,
        "standing braking must clear z=0.325 obstacle"
    );

    // Non-zero grid_from_planning_translation[2] = +0.20 m must still catch 0.675 m low beam.
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.cylinder_offset = 0.19;
    cfg.cylinder_radius = 0.25;
    cfg.clearance_below = 0.10;
    cfg.clearance_above = 0.24;
    cfg.aabb_min = [-1.0, -1.0, 0.0];
    cfg.aabb_max = [
        -1.0 + sx as f64 * res,
        -1.0 + sy as f64 * res,
        sz as f64 * res,
    ];
    cfg.grid_from_planning_translation = [0.0, 0.0, 0.20];
    let g_shift = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
    let mut meas_beam = vec![0u8; meas.len()];
    let inf_beam = vec![0u8; inf.len()];
    for ix in 0..sx {
        for iy in 4..(sy - 4) {
            // Grid floor at z_grid = 0.225 (planning floor = 0.025); step at x >= 0.0 to z_grid = 0.375.
            let x = -1.0 + (ix as f64 + 0.5) * res;
            let gz = if x < 0.0 { 0.225 } else { 0.375 };
            set_bit(&mut meas_beam, sx, sy, ix, iy, (gz / res).floor() as usize);
            if (0.05..=0.65).contains(&x) {
                set_bit(&mut meas_beam, sx, sy, ix, iy, (0.875_f64 / res).floor() as usize);
            }
        }
    }
    let v_shift = g_shift.view(ScanBitmaps {
        inflated: &inf_beam,
        measured: &meas_beam,
    });
    assert_eq!(
        v_shift.braking_occupancy_pitched(
            [-0.20, 0.0, 0.025 + 0.35],
            0.0,
            0.0,
            0.35,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        1,
        "positive grid_from_planning_translation[2] must not shrink overhead headroom check"
    );

    // 10 cm (2-voxel) scan-ring gap on Step 1 must bridge during braking (max_ring = 2).
    let (st_grid, st_inf, mut st_meas, ssx, ssy, ssz, _) = build_discrete_stair_grid(true);
    // Clear two consecutive X columns on Step 1 (ix=21..=22) in measured bits.
    for ix in 21..=22 {
        for iy in 0..ssy {
            for iz in 0..ssz {
                let lin = (iz * ssy + iy) * ssx + ix;
                st_meas[lin >> 3] &= !(1u8 << (lin & 7));
            }
        }
    }
    let st_view = st_grid.view(ScanBitmaps {
        inflated: &st_inf,
        measured: &st_meas,
    });
    assert_eq!(
        st_view.braking_occupancy_pitched(
            [-0.15, 0.0, 0.025 + 0.35],
            0.0,
            0.0,
            0.35,
            0.6,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        0,
        "10 cm scan-ring gap on discrete stairs must bridge cleanly during braking"
    );
}

// Symmetric rear-cylinder 0.23 m riser lift on descent and sloped initial-column departure.
#[test]
fn rear_riser_lift_and_slope_depart() {
    let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
    let (ox, oy) = (-1.0_f64, -1.0_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let stamp_pt = |inf: &mut [u8], meas: &mut [u8], x: f64, y: f64, z: f64| {
        stamp_pt_inflated(
            inf,
            meas,
            [sx, sy, sz],
            [ox, oy, 0.0],
            res,
            0.25,
            0.24,
            0.10,
            [x, y, z],
        );
    };
    // Step 1 at x < 0.0 (z = 0.255), lower floor at x >= 0.0 (z = 0.025).
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    for ix in 0..sx {
        let x = ox + (ix as f64 + 0.5) * res;
        let z = if x < 0.0 { 0.255 } else { 0.025 };
        for iy in 4..36 {
            let y = oy + (iy as f64 + 0.5) * res;
            stamp_pt(&mut inf, &mut meas, x, y, z);
            if (-0.05..0.0).contains(&x) {
                let mut rz = 0.025;
                while rz < 0.255 {
                    stamp_pt(&mut inf, &mut meas, x, y, rz);
                    rz += res;
                }
            }
        }
    }
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.cylinder_offset = 0.19;
    cfg.cylinder_radius = 0.25;
    cfg.clearance_below = 0.10;
    cfg.clearance_above = 0.24;
    cfg.aabb_min = [ox, oy, 0.0];
    cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let h = 0.35;
    // Go2 facing +x just off the 0.23 m step: both cylinders on Floor 0, rear within 0.25 m of riser.
    assert_eq!(
        view.surface_cylinder_occupancy_pitched([0.20, 0.0, 0.025 + h], 0.0, 0.0, h),
        0,
        "symmetric rear-cylinder lift must clear Go2 descending 0.23 m step"
    );
    assert_eq!(
        view.braking_occupancy_pitched(
            [0.20, 0.0, 0.025 + h],
            0.0,
            0.0,
            h,
            0.5,
            0.0,
            0.0,
            0.2,
            1.5,
            2.0
        ),
        0
    );

    // Sloped wall departure where Z steps into (init_ix, init_iy, iz0 + 1) before exiting
    // the outermost wall column laterally along +y.
    let mut inf_s = vec![0u8; bytes];
    let mut meas_s = vec![0u8; bytes];
    for iy in 0..sy {
        let y = oy + (iy as f64 + 0.5) * res;
        let fz = (0.10 + 0.30 * (y + 1.0)).clamp(0.05, 1.20);
        let fiz = (fz / res).floor() as usize;
        for ix in 0..sx {
            set_bit(&mut meas_s, sx, sy, ix, iy, fiz);
        }
    }
    // Outermost inflated wall face ends at iy = 20 (y < 0.05); both cylinders sit at y = 0.005
    // (iy = 20) while sidestepping +y up the ramp so DDA crosses Z before exiting iy = 20.
    for ix in 0..sx {
        for iy in 0..=20 {
            for iz in 0..sz {
                set_bit(&mut inf_s, sx, sy, ix, iy, iz);
            }
        }
    }
    let view_s = grid.view(ScanBitmaps {
        inflated: &inf_s,
        measured: &meas_s,
    });
    let start = [0.0, 0.005, 0.398 + h];
    let end = [0.0, 0.30, 0.49 + h];
    assert!(
        view_s.boundary_departure_free_surface(start, 0.0, 0.0, h, end),
        "sloped departure exiting initial wall column after Z step must succeed"
    );
    assert!(
        !view_s.boundary_departure_free_surface(start, 0.0, 0.0, h, [0.0, 0.005, 0.49 + h]),
        "pure-vertical move inside an occupied wall column must stay blocked"
    );
}

// escape_clear_supported & escape_ground_supported pass 12-deg ramps, near-torso shadows
// bridged by far floor, and 0.30 m occluded floor, while vetoing unobserved cliffs & drops.
#[test]
fn escape_supported_ramp_and_shadow() {
    let (sx, sy, sz, res) = (100usize, 40usize, 40usize, 0.05);
    let (ox, oy) = (-2.0_f64, -1.0_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.cylinder_offset = 0.19;
    cfg.cylinder_radius = 0.25;
    cfg.aabb_min = [ox, oy, 0.0];
    cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
    let h = 0.35;

    // 1. 12-deg ramp (tan ~ 0.213): flat target[2]=pos[2] follows ramp via escape_clear_supported.
    let inf = vec![0u8; bytes];
    let mut meas_ramp = vec![0u8; bytes];
    for ix in 0..sx {
        let x = ox + (ix as f64 + 0.5) * res;
        let fz = (0.45 + 0.213 * x).clamp(0.025, 1.40);
        let fiz = (fz / res).floor() as usize;
        for iy in 4..36 {
            set_bit(&mut meas_ramp, sx, sy, ix, iy, fiz);
        }
    }
    let v_ramp = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas_ramp,
    });
    assert!(
        v_ramp.escape_clear_supported([0.0, 0.0, 0.45 + h], 0.0, [-0.60, 0.0, 0.45 + h], h),
        "12-deg ramp recovery escape with flat target[2] must succeed"
    );

    // 2. Near-torso rear shadow (gap x in (-0.38, -0.04)) bridged by observed floor at x <= -0.40.
    let mut meas_sh = vec![0u8; bytes];
    for ix in 0..sx {
        let x = ox + (ix as f64 + 0.5) * res;
        if x >= -0.04 || x <= -0.40 {
            for iy in 4..36 {
                set_bit(&mut meas_sh, sx, sy, ix, iy, 12); // z = 0.625
            }
        }
    }
    let v_sh = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas_sh,
    });
    let p0 = [0.0, 0.0, 0.625 + h];
    assert!(
        v_sh.escape_ground_supported(p0, [-0.22, 0.0, p0[2]], h),
        "near-torso shadow bridged by same-level floor must allow short reverse escape"
    );

    // 3. Unobserved open cliff (no floor for x < -0.02) must block 0.20 m & 0.25 m probes (no ratchet).
    let mut meas_cliff = vec![0u8; bytes];
    for ix in 0..sx {
        let x = ox + (ix as f64 + 0.5) * res;
        if x >= -0.02 {
            for iy in 4..36 {
                set_bit(&mut meas_cliff, sx, sy, ix, iy, 12);
            }
        }
    }
    let v_cliff = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas_cliff,
    });
    assert!(!v_cliff.escape_ground_supported(p0, [-0.20, 0.0, p0[2]], h));
    assert!(!v_cliff.escape_ground_supported(p0, [-0.25, 0.0, p0[2]], h));
    assert!(!v_cliff.escape_clear_supported(p0, 0.0, [-0.25, 0.0, p0[2]], h));

    // 4. Confirmed lower drop-off (z = 0.125 below x < -0.04) blocks even if far floor exists.
    let mut meas_drop = meas_sh.clone();
    for ix in 0..sx {
        let x = ox + (ix as f64 + 0.5) * res;
        if (-0.38..-0.04).contains(&x) {
            for iy in 4..36 {
                set_bit(&mut meas_drop, sx, sy, ix, iy, 2); // z = 0.125 (0.50 m drop)
            }
        }
    }
    let v_drop = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas_drop,
    });
    assert!(
        !v_drop.escape_ground_supported(p0, [-0.22, 0.0, p0[2]], h),
        "confirmed lower surface below must veto reverse escape"
    );

    // 5. Short-range 0.30 m low-obstacle sightline occlusion is detected by ray_occluded.
    let mut meas_occ = meas_cliff.clone();
    let ix_box = ((-0.15 - ox) / res).floor() as usize;
    let iy_mid = ((0.0 - oy) / res).floor() as usize;
    for iz in 14..=17 {
        set_bit(&mut meas_occ, sx, sy, ix_box, iy_mid, iz);
    }
    let v_occ = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas_occ,
    });
    assert!(v_occ.ray_occluded(p0, [-0.30, 0.0, p0[2]], h));
}

// Surface-layer escape_clear_supported allows short (<=0.50 m) boundary departure away from
// an initial obstacle graze when allow_boundary_departure=1, while vetoing moves into it.
#[test]
fn escape_surface_layer_departure() {
    let (sx, sy, sz, res) = (60usize, 60usize, 24usize, 0.05);
    let (ox, oy) = (-1.5_f64, -1.5_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let profile = BodyProfile3d::default();
    let p0 = [0.0, 0.0, 0.20 + profile.support_height_m];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.allow_boundary_departure = 1;
    cfg.aabb_min = [ox, oy, 0.0];
    cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);

    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let floor_iz = (0.20 / res) as usize;
    for ix in 0..sx {
        for iy in 0..sy {
            set_bit(&mut meas, sx, sy, ix, iy, floor_iz);
            set_bit(&mut sup, sx, sy, ix, iy, floor_iz);
        }
    }
    // Grazing obstacle on the +y flank overlapping the start lower OBB.
    let oix = ((0.15 - ox) / res) as usize;
    let oiy = ((0.20 - oy) / res) as usize;
    for iz in (floor_iz + 2)..(floor_iz + 12) {
        set_bit(&mut obs, sx, sy, oix, oiy, iz);
    }
    let view = grid
        .view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        })
        .with_surface_layers(&sup, &obs, &kf);
    assert_ne!(view.full_body_occupancy_3d(p0, 0.0, 0.0, 0.0), 0);
    assert!(
        view.escape_clear_supported(p0, 0.0, [0.0, -0.45, p0[2]], profile.support_height_m),
        "departing away from grazing obstacle must pass"
    );
    assert!(
        !view.escape_clear_supported(p0, 0.0, [0.0, 0.45, p0[2]], profile.support_height_m),
        "moving toward grazing obstacle must remain blocked"
    );
    // Without allow_boundary_departure, starting in collision stays blocked.
    cfg.allow_boundary_departure = 0;
    let strict = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let strict_view = strict
        .view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        })
        .with_surface_layers(&sup, &obs, &kf);
    assert!(!strict_view.escape_clear_supported(
        p0,
        0.0,
        [0.0, -0.45, p0[2]],
        profile.support_height_m
    ));
}

// blocked_reference_span clears flat approach onto stairs and descending crest while
// keeping 90-deg landing turns from pitching into end walls.
#[test]
fn blocked_span_stair_corners() {
    let h = 0.35;
    let (grid, mut inf, mut meas, sx, sy, sz, res) = build_discrete_stair_grid(true);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });

    // Descending route from upper flat landing (x >= 1.40) down 6 discrete stairs to lower landing.
    let top_z = 0.025 + 6.0 * 0.16 + h;
    let desc_route = [
        2.20,
        0.0,
        top_z,
        1.54,
        0.0,
        top_z,
        -0.14,
        0.0,
        0.025 + h,
        -0.60,
        0.0,
        0.025 + h,
    ];
    assert!(
        view.blocked_reference_span([2.10, 0.0, top_z], &desc_route, 0.05)
            .is_none(),
        "unobstructed descending crest must not trigger a false blocked span"
    );

    // Flat approach onto ascending stairs with Thunder V4 radius (0.31 m) must clear via off+r lookahead.
    let mut tv4_cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    tv4_cfg.cylinder_offset = 0.17;
    tv4_cfg.cylinder_radius = 0.31;
    tv4_cfg.clearance_below = 0.05;
    tv4_cfg.clearance_above = 0.35;
    tv4_cfg.aabb_min = [-1.0, -1.0, 0.0];
    tv4_cfg.aabb_max = [
        -1.0 + sx as f64 * res,
        -1.0 + sy as f64 * res,
        sz as f64 * res,
    ];
    let tv4_grid = ScanGrid::from_parts(&tv4_cfg, Vec::new(), Vec::new());
    let tv4_view = tv4_grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let asc_route = [
        -0.60,
        0.0,
        0.025 + 0.39,
        -0.14,
        0.0,
        0.025 + 0.39,
        1.54,
        0.0,
        0.025 + 6.0 * 0.16 + 0.39,
        2.20,
        0.0,
        0.025 + 6.0 * 0.16 + 0.39,
    ];
    assert!(
        tv4_view
            .blocked_reference_span([-0.55, 0.0, 0.025 + 0.39], &asc_route, 0.05)
            .is_none(),
        "Thunder V4 flat approach onto ascending stairs must not trigger a false blocked span"
    );

    // 90-deg landing turn onto stairs with a real wall directly beyond the turn corner at x = 0.10.
    let ix_wall = ((0.10 - (-1.0)) / res).floor() as usize;
    for iy in 14..=26 {
        for iz in 4..20 {
            set_bit(&mut meas, sx, sy, ix_wall, iy, iz);
            set_bit(&mut inf, sx, sy, ix_wall, iy, iz);
        }
    }
    let turn_view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let turn_route = [
        -0.60,
        0.0,
        0.025 + h,
        -0.05,
        0.0,
        0.025 + h,
        -0.05,
        1.00,
        0.025 + 0.60 + h,
    ];
    assert!(
        turn_view
            .blocked_reference_span([-0.55, 0.0, 0.025 + h], &turn_route, 0.05)
            .is_some(),
        "90-deg landing turn must not project perpendicular stair slope past end wall"
    );
}

// has_lower_surface_below ignores out-of-Z-AABB goals; contains_point reports bounds;
// ascending ray_occluded distinguishes occluded mezzanines from open mid-air.
#[test]
fn lower_surface_z_aabb_and_occluded() {
    let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
    let (ox, oy) = (-1.0_f64, -1.0_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    for ix in 0..sx {
        for iy in 4..36 {
            set_bit(&mut meas, sx, sy, ix, iy, 0); // Floor 1 at z = 0.025
        }
    }
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [ox, oy, 0.0];
    cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res]; // z in [0.0, 2.0]
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let h = 0.35;

    // Open mid-air inside Z AABB: detected as lower surface below and unoccluded.
    assert!(view.contains_point([2.0, 0.0, 1.15]));
    assert!(view.has_lower_surface_below([2.0, 0.0, 1.15], h, 0.25));
    assert!(!view.ray_occluded([0.0, 0.0, 0.35], [2.0, 0.0, 1.15], h));

    // 2nd-floor goal above local Z AABB (expected_floor_z = 2.15 > 2.0): never false-clamps to Floor 1.
    assert!(!view.contains_point([2.0, 0.0, 2.50]));
    assert!(!view.has_lower_surface_below([2.0, 0.0, 2.50], h, 0.25));

    // Mezzanine slab/stair riser occluding upward sightline from [0,0,0.35] to [2.0,0,1.55] (floor 1.20).
    let mut meas_mez = meas.clone();
    let ix_slab = ((1.20 - ox) / res).floor() as usize;
    let iy_mid = ((0.0 - oy) / res).floor() as usize;
    let iz_slab = (0.85_f64 / res).floor() as usize;
    set_bit(&mut meas_mez, sx, sy, ix_slab, iy_mid, iz_slab);
    let v_mez = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas_mez,
    });
    assert!(
        v_mez.ray_occluded([0.0, 0.0, 0.35], [2.0, 0.0, 1.55], h),
        "ascending sightline hitting mezzanine/stair slab must report occluded"
    );
}

// Verify single-pass braking_scale[_pitched], split braking, and u64 column bitset match exact queries.
#[test]
fn fast_braking_matches_bisection() {
    let (sx, sy, sz, res) = (80usize, 80usize, 40usize, 0.05);
    let (ox, oy) = (-2.0_f64, -2.0_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    // Flat floor at iz = 0, plus solid 0.50 m wall at x = 0.85..0.95.
    for ix in 4..76 {
        for iy in 4..76 {
            set_bit(&mut meas, sx, sy, ix, iy, 0);
        }
    }
    let ix_wall = ((0.85 - ox) / res).floor() as usize;
    for ix in ix_wall..=(ix_wall + 1) {
        for iy in 30..50 {
            for iz in 1..16 {
                set_bit(&mut meas, sx, sy, ix, iy, iz);
            }
        }
    }
    for ix in (ix_wall - 5)..=(ix_wall + 6) {
        for iy in 25..55 {
            for iz in 0..22 {
                set_bit(&mut inf, sx, sy, ix, iy, iz);
            }
        }
    }
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [ox, oy, 0.0];
    cfg.aabb_max = [ox + sx as f64 * res, oy + sy as f64 * res, sz as f64 * res];
    cfg.cylinder_offset = 0.18;
    cfg.cylinder_radius = 0.25;
    cfg.clearance_below = 0.20;
    cfg.clearance_above = 0.35;
    let preds = vec![LtScanPrediction {
        start_x: 0.45,
        start_y: 0.90,
        end_x: 0.45,
        end_y: -0.10,
        radius: 0.35,
        min_z: 0.0,
        max_z: 1.5,
    }];
    cfg.prediction_horizon_s = 1.2;

    // 1. Static pitched braking scale must yield a verified-safe scale close to bisection.
    let grid_static = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let s_fast = grid_static.braking_scale_pitched(
        bits,
        [0.0, 0.0, 0.375],
        0.0,
        0.0,
        0.35,
        1.0,
        0.0,
        0.15,
        0.15,
        1.2,
        2.0,
    );
    assert!(
        s_fast > 0.1 && s_fast < 0.95,
        "expected partial scale before wall, got {s_fast}"
    );
    assert_eq!(
        grid_static
            .braking_occupancy_pitched_split(
                bits,
                [0.0, 0.0, 0.375],
                0.0,
                0.0,
                0.35,
                s_fast,
                0.0,
                0.15 * s_fast,
                0.15,
                1.2,
                2.0,
            )
            .0,
        0,
        "returned braking_scale_pitched={s_fast} must be collision-free"
    );
    // Slightly above s_fast must collide (tightness check).
    assert_ne!(
        grid_static
            .braking_occupancy_pitched_split(
                bits,
                [0.0, 0.0, 0.375],
                0.0,
                0.0,
                0.35,
                (s_fast + 0.08).min(1.0),
                0.0,
                0.15 * (s_fast + 0.08).min(1.0),
                0.15,
                1.2,
                2.0,
            )
            .0,
        0,
        "braking_scale_pitched={s_fast} must not be overly conservative"
    );

    // 2. Dynamic + fused split check: static clear on short crawl, dynamic blocked on faster run.
    let grid_dyn = ScanGrid::from_parts(&cfg, Vec::new(), preds);
    let (st_occ, dn_occ) = grid_dyn.braking_occupancy_pitched_split(
        bits,
        [-0.5, 0.0, 0.375],
        0.0,
        0.0,
        0.35,
        0.8,
        0.0,
        0.0,
        0.15,
        1.0,
        2.0,
    );
    let ref_st = grid_static
        .braking_occupancy_pitched_split(
            bits,
            [-0.5, 0.0, 0.375],
            0.0,
            0.0,
            0.35,
            0.8,
            0.0,
            0.0,
            0.15,
            1.0,
            2.0,
        )
        .0;
    let ref_comb = grid_dyn.braking_occupancy_pitched(
        bits,
        [-0.5, 0.0, 0.375],
        0.0,
        0.0,
        0.35,
        0.8,
        0.0,
        0.0,
        0.15,
        1.0,
        2.0,
    );
    assert_eq!(st_occ, ref_st);
    assert_eq!(if st_occ != 0 { st_occ } else { dn_occ }, ref_comb);

    let s_dyn = grid_dyn.braking_scale_pitched(
        bits,
        [-0.5, 0.0, 0.375],
        0.0,
        0.0,
        0.35,
        1.0,
        0.0,
        0.0,
        0.15,
        1.0,
        2.0,
    );
    assert!(
        (0.0..1.0).contains(&s_dyn),
        "dynamic obstacle must reduce scale: {s_dyn}"
    );
    if s_dyn > 0.0 {
        assert_eq!(
            grid_dyn.braking_occupancy_pitched(
                bits,
                [-0.5, 0.0, 0.375],
                0.0,
                0.0,
                0.35,
                s_dyn,
                0.0,
                0.0,
                0.15,
                1.0,
                2.0,
            ),
            0
        );
    }
}

// Column-indexed u128 bitmasks must match raw Z-major bitmap queries bit-for-bit across
// multi-floor slabs, ramps, steps, sparse support, and pitched/rolled full-body OBBs.
#[test]
fn surface_layer_z_cols_exact_parity() {
    let (sx, sy, sz) = (64usize, 48usize, 80usize);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let res = 0.05;
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.6, -1.2, -0.5];
    cfg.aabb_max = [
        -1.6 + sx as f64 * res,
        -1.2 + sy as f64 * res,
        -0.5 + sz as f64 * res,
    ];
    cfg.cylinder_offset = 0.17;
    cfg.cylinder_radius = 0.31;
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
        .with_body_profile(BodyProfile3d::default());
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let set_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
        let lin = iz * plane + iy * sx + ix;
        buf[lin >> 3] |= 1u8 << (lin & 7);
    };
    // Ramp + multi-floor overhang + sparse gap + side obstacle boxes.
    for ix in 4usize..60 {
        let z_ramp = 10 + (ix.saturating_sub(14) / 3).min(24);
        for iy in 6..42 {
            if ix % 7 == 0 && iy % 5 == 0 {
                continue; // sparse floor hole
            }
            set_bit(&mut sup, ix, iy, z_ramp);
            if ix >= 30 && iy >= 20 {
                set_bit(&mut sup, ix, iy, (z_ramp + 36).min(sz - 1)); // upper floor
            }
        }
        for iz in (z_ramp + 2)..(z_ramp + 18).min(sz) {
            set_bit(&mut obs, ix, 6, iz);
            set_bit(&mut obs, ix, 41, iz);
        }
    }
    // Mid-ramp floating obstacle pillar.
    for ix in 34..38 {
        for iy in 22..27 {
            for iz in 20..36 {
                set_bit(&mut obs, ix, iy, iz);
            }
        }
    }
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let raw_view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    let fast_view = raw_view.with_surface_layer_cols(&sup_cols, &obs_cols);

    for ix in (8..56).step_by(3) {
        let x = -1.6 + (ix as f64 + 0.5) * res;
        for iy in (10..38).step_by(4) {
            let y = -1.2 + (iy as f64 + 0.5) * res;
            for &yaw in &[0.0_f64, 0.35, -0.62, 1.48] {
                for &ref_z in &[0.45_f64, 0.72, 1.15, 2.25] {
                    for &pitch in &[0.0_f64, 0.28, -0.22] {
                        let q_raw = raw_view.query_4wheel_support_pitched([x, y], yaw, ref_z, pitch);
                        let q_fast = fast_view.query_4wheel_support_pitched([x, y], yaw, ref_z, pitch);
                        assert_eq!(
                            q_raw, q_fast,
                            "support mismatch at ({x:.2},{y:.2},{ref_z:.2}) yaw={yaw} pitch={pitch}"
                        );
                        let o_raw = raw_view.full_body_occupancy_3d([x, y, ref_z], yaw, pitch, 0.08);
                        let o_fast = fast_view.full_body_occupancy_3d([x, y, ref_z], yaw, pitch, 0.08);
                        assert_eq!(
                            o_raw, o_fast,
                            "obb mismatch at ({x:.2},{y:.2},{ref_z:.2}) yaw={yaw} pitch={pitch}"
                        );
                    }
                }
            }
        }
    }

    // Non-64-aligned plane (53 x 37 = 1961), full 128 Z-layers including bit 127,
    // and exact IEEE-754 half-voxel boundaries (e.g. 0.15 / 0.05 vs 0.15 * 20.0).
    let (nsx, nsy, nsz) = (53usize, 37usize, 128usize);
    let nplane = nsx * nsy;
    let nbytes = (nplane * nsz).div_ceil(8);
    let mut ncfg = make_cfg(nsx as i32, nsy as i32, nsz as i32, res);
    ncfg.aabb_min = [-1.0, -0.9, 0.0];
    ncfg.aabb_max = [
        -1.0 + nsx as f64 * res,
        -0.9 + nsy as f64 * res,
        nsz as f64 * res,
    ];
    let ngrid = ScanGrid::from_parts(&ncfg, Vec::new(), Vec::new())
        .with_body_profile(BodyProfile3d::default());
    let ninf = vec![0u8; nbytes];
    let nmeas = vec![0u8; nbytes];
    let mut nsup = vec![0u8; nbytes];
    let mut nobs = vec![0u8; nbytes];
    let nkf = vec![0u8; nbytes];
    let nset = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
        let lin = iz * nplane + iy * nsx + ix;
        buf[lin >> 3] |= 1u8 << (lin & 7);
    };
    for ix in 2..50 {
        for iy in 2..35 {
            nset(&mut nsup, ix, iy, 2);
            nset(&mut nsup, ix, iy, 3); // adjacent layers for exact half-voxel tiebreak!
            if (ix + iy) % 3 == 0 {
                nset(&mut nsup, ix, iy, 127); // top u128 bit
            }
            if ix == 26 && iy >= 10 && iy <= 26 {
                nset(&mut nobs, ix, iy, 12);
                nset(&mut nobs, ix, iy, 127);
            }
        }
    }
    let mut nsup_cols = Vec::new();
    let mut nobs_cols = Vec::new();
    build_z_cols_u128(&nsup, nsx, nsy, nsz, &mut nsup_cols);
    build_z_cols_u128(&nobs, nsx, nsy, nsz, &mut nobs_cols);
    assert_eq!(nsup_cols.len(), nplane);
    let nraw = ngrid
        .view(ScanBitmaps { inflated: &ninf, measured: &nmeas })
        .with_surface_layers(&nsup, &nobs, &nkf);
    let nfast = nraw.with_surface_layer_cols(&nsup_cols, &nobs_cols);
    let sh = BodyProfile3d::default().support_height_m;
    // Exact half-voxel targets (0.15 m -> 0.15/0.05 - 0.5 = 2.5) and top bit 127 (6.375 m).
    for &floor_z in &[0.15_f64, 0.175, 6.375] {
        let rz = floor_z + sh;
        for ix in (8..44).step_by(5) {
            let x = -1.0 + (ix as f64 + 0.5) * res;
            for iy in (8..30).step_by(5) {
                let y = -0.9 + (iy as f64 + 0.5) * res;
                for &yaw in &[0.0_f64, 0.42] {
                    assert_eq!(
                        nraw.query_4wheel_support_pitched([x, y], yaw, rz, 0.0),
                        nfast.query_4wheel_support_pitched([x, y], yaw, rz, 0.0),
                        "non-aligned half-voxel support mismatch at z={floor_z}"
                    );
                    assert_eq!(
                        nraw.full_body_occupancy_3d([x, y, rz], yaw, 0.12, -0.05),
                        nfast.full_body_occupancy_3d([x, y, rz], yaw, 0.12, -0.05),
                        "non-aligned obb mismatch at z={floor_z}"
                    );
                }
            }
        }
    }

    // sz > 128 must clear column index and cleanly fall back to raw bitmap queries.
    let mut over_cols = vec![1u128; 16];
    build_z_cols_u128(&nsup, 16, 16, 136, &mut over_cols);
    assert!(over_cols.is_empty(), "sz > 128 must not populate truncated u128 columns");
}

// `blocked_reference_span` uses classified obstacle layers when attached (ignoring raw
// inflated tread voxels) while still blocking real obstacles and raw fallback without layers.
#[test]
fn blocked_ref_span_uses_obs_layers() {
    let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.0, -0.20];
    cfg.aabb_max = [3.0, 1.0, 1.80];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let fz = grid.axes[2].index(0.025) as usize;
    for ix in 0..sx {
        for iy in 6..34 {
            set_bit(&mut sup, sx, sy, ix, iy, fz);
        }
    }
    // Raw inflated block at x=1.0 m representing stair tread smear (absent from obstacle_bits).
    let bx = grid.axes[0].index(1.0) as usize;
    for iy in 14..26 {
        for iz in fz..(fz + 10) {
            set_bit(&mut inf, sx, sy, bx, iy, iz);
        }
    }
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let route = [0.0, 0.0, 0.025 + profile.support_height_m, 1.8, 0.0, 0.025 + profile.support_height_m];
    let raw_view = grid.view(bits);
    assert!(
        raw_view.blocked_reference_span([0.0, 0.0, 0.025 + profile.support_height_m], &route, res).is_some(),
        "raw fallback without surface layers must still flag inflated voxels"
    );
    let layer_view = raw_view.with_surface_layers(&sup, &obs, &kf);
    assert!(
        layer_view.blocked_reference_span([0.0, 0.0, 0.025 + profile.support_height_m], &route, res).is_none(),
        "classified clean tread must not trigger blocked_reference_span"
    );
    set_bit(&mut obs, sx, sy, bx, 20, fz + 8);
    let obs_view = raw_view.with_surface_layers(&sup, &obs, &kf);
    assert!(
        obs_view.blocked_reference_span([0.0, 0.0, 0.025 + profile.support_height_m], &route, res).is_some(),
        "real obstacle in obstacle_bits must trigger blocked_reference_span"
    );
}

// Flat approach into a rising stair bridges a short occluded riser shadow when confirmed
// rising support lies ahead, while drop-off air and obstacles strictly stop braking.
#[test]
fn braking_bridges_rising_stair_shadow() {
    let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.0, -0.20];
    cfg.aabb_max = [3.0, 1.0, 1.80];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    let f0 = grid.axes[2].index(0.025) as usize;
    let s1 = grid.axes[2].index(0.225) as usize;
    let s2 = grid.axes[2].index(0.425) as usize;
    for iy in 8..32 {
        for ix in 0..=26 {
            set_bit(&mut sup, sx, sy, ix, iy, f0);
            // Real LiDAR room air directly above the floor (iz = f0 + 1..) must not veto.
            for iz in (f0 + 1)..(f0 + 12) {
                set_bit(&mut kf, sx, sy, ix, iy, iz);
            }
        }
        // Short occluded riser shadow in x in (0.35, 0.55) before rising treads.
        for ix in 31..=38 {
            set_bit(&mut sup, sx, sy, ix, iy, s1);
            for iz in (s1 + 1)..(s1 + 12) {
                set_bit(&mut kf, sx, sy, ix, iy, iz);
            }
        }
        for ix in 39..60 {
            set_bit(&mut sup, sx, sy, ix, iy, s2);
        }
    }
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let start = [0.0, 0.0, 0.025 + profile.support_height_m];
    let v_ok = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert!(v_ok.rising_tread_ahead(start, 0.0, 0.0, 0.60).is_some());
    assert_eq!(
        v_ok.braking_occupancy_full_body(start, 0.0, 0.0, profile.support_height_m, 0.5, 0.0, 0.0, 0.15, 1.0, 2.0),
        0,
        "short occluded shadow ahead of verified rising stair must stay clear"
    );

    // Confirmed known_free drop-off inside the gap must block both helper and braking.
    for iy in 8..32 {
        for iz in (f0 - 4)..=f0 {
            set_bit(&mut kf, sx, sy, 29, iy, iz);
        }
    }
    let v_drop = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert!(v_drop.rising_tread_ahead(start, 0.0, 0.0, 0.60).is_none());
    assert_eq!(
        v_drop.braking_occupancy_full_body(start, 0.0, 0.0, profile.support_height_m, 0.5, 0.0, 0.0, 0.15, 1.0, 2.0),
        1,
        "drop-off known_free in riser gap must remain blocked"
    );

    // Real obstacle voxel on rising tread (x = 0.65 m, inside the true pitched stopping bumper
    // at x = 0.69 m for x_end = 0.20 m, pitch = 0.245 rad) must still stop braking.
    kf.fill(0);
    let wx = grid.axes[0].index(0.65) as usize;
    for iy in 14..26 {
        for iz in s1..(s1 + 12) {
            set_bit(&mut obs, sx, sy, wx, iy, iz);
        }
    }
    let v_wall = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        v_wall.braking_occupancy_full_body(start, 0.0, 0.0, profile.support_height_m, 0.5, 0.0, 0.0, 0.15, 1.0, 2.0),
        1,
        "real obstacle on rising stair must still stop braking"
    );
}

// Ascending Step 1 (+16 cm) must not snap front wheels back to flat floor, and descending
// stairs with open-air known_free above Step -2 must report negative pitch + Supported.
#[test]
fn stair_ascend_pitch_and_descend_support() {
    let (sx, sy, sz, res) = (64usize, 32usize, 32usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.6, -1.28, -0.80];
    cfg.aabb_max = [3.52, 1.28, 1.76];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };

    // 1. Ascending: flat floor x < 0.34 m at z = 0.04, Step 1 x >= 0.34 m at z = 0.20 (+16 cm).
    // Front wheels at x = +wheelbase_half_m (~0.384 m) sit 1 cell onto Step 1.
    let mut sup_up = vec![0u8; bytes];
    let kf_up = vec![0u8; bytes];
    let z0 = grid.axes[2].index(0.04) as usize;
    let z1 = grid.axes[2].index(0.20) as usize;
    for ix in 0..sx {
        let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
        let iz = if wx < 0.34 { z0 } else { z1 };
        for iy in 4..28 {
            set_bit(&mut sup_up, sx, sy, ix, iy, iz);
        }
    }
    let v_up = grid.view(bits).with_surface_layers(&sup_up, &obs, &kf_up);
    let sp_up = match v_up.query_4wheel_support_pitched(
        [0.0, 0.0],
        0.0,
        0.04 + profile.support_height_m,
        0.0,
    ) {
        SupportQuery::Supported(sp) => sp,
        other => panic!("ascending Step 1 must be Supported, got {other:?}"),
    };
    assert!(
        sp_up.pitch > 0.14,
        "3x3 tire-patch search must not snap ascending Step 1 front wheels back to flat: pitch={:.3}",
        sp_up.pitch
    );

    // 2. Descending: flat landing x < 0.16 at z = 0.04, Step -1 [0.16, 0.44) at -0.13,
    // Step -2 [0.44, 0.80) at -0.30, Step -3 x >= 0.80 at -0.47, with downward LiDAR
    // known_free in open air directly above Steps -1..-3.
    let mut sup_dn = vec![0u8; bytes];
    let mut kf_dn = vec![0u8; bytes];
    for ix in 0..sx {
        let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
        let z_s = if wx < 0.16 {
            0.04
        } else if wx < 0.44 {
            -0.13
        } else if wx < 0.80 {
            -0.30
        } else {
            -0.47
        };
        let iz_s = grid.axes[2].index(z_s).clamp(0, sz as i64 - 1) as usize;
        for iy in 4..28 {
            set_bit(&mut sup_dn, sx, sy, ix, iy, iz_s);
            for iz in (iz_s + 1)..(iz_s + 8).min(sz) {
                set_bit(&mut kf_dn, sx, sy, ix, iy, iz);
            }
        }
    }
    let v_dn = grid.view(bits).with_surface_layers(&sup_dn, &obs, &kf_dn);
    let base_dn = [0.0, 0.0, 0.04 + profile.support_height_m];
    let p_dn = v_dn.estimate_forward_pitch(base_dn, 0.0, profile.support_height_m);
    assert!(
        p_dn < -0.15,
        "descending stair crest must estimate negative nose-down pitch, got {p_dn:.3}"
    );
    // Front wheels reaching Step -2 (robot at x = 0.12 -> front wheel x = 0.50 on Step -2)
    // must stay Supported even with ref_pitch = 0.0 and room-air known_free above Step -2.
    let q_dn = v_dn.query_4wheel_support_pitched(
        [0.12, 0.0],
        0.0,
        0.04 + profile.support_height_m,
        0.0,
    );
    assert!(
        matches!(q_dn, SupportQuery::Supported(sp) if sp.pitch < -0.15),
        "descending Step -2 with open-air known_free above tread must stay Supported, got {q_dn:?}"
    );
}

// Sparse outdoor pinholes and rising-ramp room air must not trigger false cliff blocks,
// while real 3x3 pits, full-width trenches, cliffs, and pierced floating decks stay Blocked.
#[test]
fn sparse_pinhole_and_ramp_support() {
    let (sx, sy, sz, res) = (64usize, 48usize, 32usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.56, -1.92, -1.28];
    cfg.aabb_max = [2.56, 1.92, 1.28];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let fz = grid.axes[2].index(0.04) as usize;
    let base_z = 0.04 + profile.support_height_m;

    let make_floor = || {
        let mut sup = vec![0u8; bytes];
        for iy in 4..44 {
            for ix in 4..60 {
                set_bit(&mut sup, sx, sy, ix, iy, fz);
            }
        }
        sup
    };
    let clear_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
        let lin = (iz * sy + iy) * sx + ix;
        buf[lin >> 3] &= !(1u8 << (lin & 7));
    };

    // 1. Clean 1-cell sparse ring gap (no downward drop-off kf) recovers via 3x3 tire patch,
    // while downward drop-off kf below solid ground in a 2x2 void strictly blocks.
    let mut sup = make_floor();
    let mut kf = vec![0u8; bytes];
    let fl_x = grid.axes[0].index(profile.wheelbase_half_m) as usize;
    let fl_y = grid.axes[1].index(profile.track_half_m) as usize;
    clear_bit(&mut sup, fl_x, fl_y, fz);
    let rl_x = grid.axes[0].index(-profile.wheelbase_half_m) as usize;
    let view_clean = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert!(
        matches!(
            view_clean.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Supported(_)
        ),
        "clean 1-cell ring gap without downward drop kf must stay Supported"
    );
    for dy in 0..2 {
        for dx in 0..2 {
            clear_bit(&mut sup, fl_x + dx, fl_y + dy, fz);
            for iz in (fz - 5)..=(fz - 1) {
                set_bit(&mut kf, sx, sy, fl_x + dx, fl_y + dy, iz);
            }
        }
    }
    let view_drop = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        view_drop.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "downward drop-off kf beneath 2x2 hole on solid ground must return Blocked"
    );

    // 2. Rising ramp: front wheels sit +24 cm higher with room-air kf below them, while a
    // lower flat-ground rear wheel has a 1x1 grazing gap; elevated wheel air must not flip
    // the lower flat wheel into floating-slab rejection.
    let mut sup_ramp = vec![0u8; bytes];
    let mut kf_ramp = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..60 {
            let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let iz = if wx >= 0.16 { fz + 3 } else { fz };
            set_bit(&mut sup_ramp, sx, sy, ix, iy, iz);
            if wx >= 0.16 {
                // Normal room air beneath elevated ramp section.
                for kz in (fz - 4)..=(fz - 1) {
                    set_bit(&mut kf_ramp, sx, sy, ix, iy, kz);
                }
            }
        }
    }
    clear_bit(&mut sup_ramp, rl_x, fl_y, fz);
    set_bit(&mut kf_ramp, sx, sy, rl_x, fl_y, fz);
    let v_ramp = grid.view(bits).with_surface_layers(&sup_ramp, &obs, &kf_ramp);
    assert!(
        matches!(
            v_ramp.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Supported(_)
        ),
        "elevated ramp wheel air must not falsely block lower flat-ground wheel"
    );

    // 3. Real 3x3 pit (24x24 cm) with known_free below stays Blocked.
    let mut sup_pit = make_floor();
    let mut kf_pit = vec![0u8; bytes];
    for dy in 0..3 {
        for dx in 0..3 {
            clear_bit(&mut sup_pit, fl_x + dx - 1, fl_y + dy - 1, fz);
            for iz in (fz - 5)..=fz {
                set_bit(&mut kf_pit, sx, sy, fl_x + dx - 1, fl_y + dy - 1, iz);
            }
        }
    }
    let v_pit = grid.view(bits).with_surface_layers(&sup_pit, &obs, &kf_pit);
    assert_eq!(
        v_pit.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "3x3 pit with known_free below must remain Blocked"
    );

    // 4. Real 1-cell full-width trench with observed lower floor and known_free below stays Blocked.
    let mut sup_trench = make_floor();
    let mut meas_trench = vec![0u8; bytes];
    let mut kf_trench = vec![0u8; bytes];
    for iy in 0..sy {
        clear_bit(&mut sup_trench, fl_x, iy, fz);
        set_bit(&mut meas_trench, sx, sy, fl_x, iy, fz - 6);
        for iz in (fz - 5)..=(fz - 1) {
            set_bit(&mut kf_trench, sx, sy, fl_x, iy, iz);
        }
    }
    let bits_trench = ScanBitmaps { inflated: &inf, measured: &meas_trench };
    let v_trench = grid.view(bits_trench).with_surface_layers(&sup_trench, &obs, &kf_trench);
    assert_eq!(
        v_trench.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "1-cell full-width trench with observed trench bottom and known_free below must remain Blocked"
    );

    // 5. Real cliff edge (support terminates at x >= fl_x) stays Blocked.
    let mut sup_cliff = make_floor();
    let mut kf_cliff = vec![0u8; bytes];
    for iy in 0..sy {
        for ix in fl_x..sx {
            clear_bit(&mut sup_cliff, ix, iy, fz);
            for iz in (fz - 6)..=fz {
                set_bit(&mut kf_cliff, sx, sy, ix, iy, iz);
            }
        }
    }
    let v_cliff = grid.view(bits).with_surface_layers(&sup_cliff, &obs, &kf_cliff);
    assert_eq!(
        v_cliff.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "real cliff drop-off must remain Blocked"
    );

    // 6. Floating elevated slab (all observed wheels over multi-cell air) with 1x1 pierced
    // hole stays Blocked.
    let mut sup_deck = make_floor();
    let mut kf_deck = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..60 {
            for iz in (fz - 8)..=(fz - 4) {
                set_bit(&mut kf_deck, sx, sy, ix, iy, iz);
            }
        }
    }
    clear_bit(&mut sup_deck, fl_x, fl_y, fz);
    set_bit(&mut kf_deck, sx, sy, fl_x, fl_y, fz);
    let v_deck = grid.view(bits).with_surface_layers(&sup_deck, &obs, &kf_deck);
    assert_eq!(
        v_deck.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "1x1 pierced opening in floating deck must remain Blocked"
    );
}

// Quantized 8 cm voxel terraces, isolated 1-cell bumps, and 18 deg ramps must yield smooth
// roll/pitch without 0.40-0.57 rad spikes while preserving sharp steps and side curbs.
#[test]
fn quantized_8cm_ramp_smooth_angles() {
    let (sx, sy, sz, res) = (64usize, 48usize, 40usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.56, -1.92, -1.28];
    cfg.aabb_max = [2.56, 1.92, 1.92];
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
    let obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let fz = grid.axes[2].index(0.04) as usize;
    let base_z = 0.04 + profile.support_height_m;
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

    // 1. Flat road with a 1-voxel lateral terrace along y = 0 reports exact physical roll
    // atan(0.08 / 0.28) = 0.278 rad without artificial track widening outside the wheels.
    let mut sup_terrace = vec![0u8; bytes];
    for iy in 4..44 {
        let wy = cfg.aabb_min[1] + (iy as f64 + 0.5) * res;
        let iz = if wy >= 0.0 { fz + 1 } else { fz };
        for ix in 4..60 {
            set_bit(&mut sup_terrace, sx, sy, ix, iy, iz);
        }
    }
    build_z_cols_u128(&sup_terrace, sx, sy, sz, &mut sup_cols);
    let v_raw = grid.view(bits).with_surface_layers(&sup_terrace, &obs, &kf);
    let v_fast = v_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
    let q_t = v_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0);
    assert_eq!(q_t, v_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0));
    match q_t {
        SupportQuery::Supported(sp) => {
            let expected_roll = (0.08_f64 / 0.28).atan();
            assert!(
                (sp.roll - expected_roll).abs() < 0.03 && sp.pitch.abs() < 0.05,
                "1-voxel lateral terrace must match true physical roll {expected_roll:.3}: {sp:?}"
            );
        }
        other => panic!("expected Supported on 1-voxel terrace, got {other:?}"),
    }

    // 2. Isolated 1-cell upward noise bump (+0.16 m) under FL on flat road must be filtered.
    let mut sup_bump = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..60 {
            set_bit(&mut sup_bump, sx, sy, ix, iy, fz);
        }
    }
    let fl_x = grid.axes[0].index(profile.wheelbase_half_m) as usize;
    let fl_y = grid.axes[1].index(profile.track_half_m) as usize;
    let clear_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
        let lin = (iz * sy + iy) * sx + ix;
        buf[lin >> 3] &= !(1u8 << (lin & 7));
    };
    clear_bit(&mut sup_bump, fl_x, fl_y, fz);
    set_bit(&mut sup_bump, sx, sy, fl_x, fl_y, fz + 2);
    let v_bump = grid.view(bits).with_surface_layers(&sup_bump, &obs, &kf);
    match v_bump.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0) {
        SupportQuery::Supported(sp) => {
            assert!(
                sp.roll.abs() < 0.06 && sp.pitch.abs() < 0.06,
                "isolated 1-cell bump must not spike roll/pitch: {sp:?}"
            );
        }
        other => panic!("expected Supported on 1-cell bump, got {other:?}"),
    }

    // 3. Quantized 18 deg continuous ramp (tan = 0.3249, true pitch = 0.314 rad) across
    // all sub-voxel X phases stays smooth without 0.50-0.57 rad spikes.
    let mut sup_ramp = vec![0u8; bytes];
    let slope = 18.0_f64.to_radians().tan();
    for ix in 4..60 {
        let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
        let z_exact = 0.04 + wx * slope;
        let iz = ((z_exact - cfg.aabb_min[2]) / res)
            .floor()
            .clamp(0.0, (sz - 1) as f64) as usize;
        for iy in 4..44 {
            set_bit(&mut sup_ramp, sx, sy, ix, iy, iz);
        }
    }
    build_z_cols_u128(&sup_ramp, sx, sy, sz, &mut sup_cols);
    let vr_raw = grid.view(bits).with_surface_layers(&sup_ramp, &obs, &kf);
    let vr_fast = vr_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
    for k in -5..=5_isize {
        let x = k as f64 * 0.08;
        let rz = 0.04 + x * slope + profile.support_height_m;
        let qr = vr_raw.query_4wheel_support_pitched([x, 0.0], 0.0, rz, 0.0);
        assert_eq!(qr, vr_fast.query_4wheel_support_pitched([x, 0.0], 0.0, rz, 0.0));
        match qr {
            SupportQuery::Supported(sp) => {
                assert!(
                    (0.20..=0.42).contains(&sp.pitch) && sp.roll.abs() < 0.05,
                    "quantized 18 deg ramp spiked at x={x:.2}: {sp:?}"
                );
            }
            other => panic!("expected Supported on 18 deg ramp at x={x:.2}, got {other:?}"),
        }
    }

    // 4. Discrete +0.16 m step keeps exact step pitch and 0.24 m side curb still blocks.
    let mut sup_step = vec![0u8; bytes];
    let mut sup_curb = vec![0u8; bytes];
    for iy in 4..44 {
        let wy = cfg.aabb_min[1] + (iy as f64 + 0.5) * res;
        for ix in 4..60 {
            let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            set_bit(&mut sup_step, sx, sy, ix, iy, if wx >= 0.12 { fz + 2 } else { fz });
            set_bit(&mut sup_curb, sx, sy, ix, iy, if wy >= 0.0 { fz + 3 } else { fz });
        }
    }
    let v_step = grid.view(bits).with_surface_layers(&sup_step, &obs, &kf);
    match v_step.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0) {
        SupportQuery::Supported(sp) => {
            assert!(sp.pitch > 0.25, "discrete 16 cm step pitch must stay sharp: {sp:?}");
        }
        other => panic!("expected Supported on 16 cm step, got {other:?}"),
    }
    let v_curb = grid.view(bits).with_surface_layers(&sup_curb, &obs, &kf);
    assert_eq!(
        v_curb.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "real 24 cm lateral curb must still return Blocked"
    );
}

// 8 cm full-body OBB must clear ankle-height (6-8 cm) noise, +0.63 m overhead trim, and
// side handrails past 0.205 m while strictly blocking >= 20 cm boxes, walls, and +0.48 m beams.
#[test]
fn ankle_and_trim_obb_clearance() {
    let (sx, sy, sz, res) = (64usize, 48usize, 40usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.56, -1.92, -1.28];
    cfg.aabb_max = [2.56, 1.92, 1.92];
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
    let fz = grid.axes[2].index(0.04) as usize;
    for iy in 4..44 {
        for ix in 4..60 {
            set_bit(&mut sup, sx, sy, ix, iy, fz);
        }
    }
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let mut sup_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    // Robot at gz = +0.055 m (base_z = +0.405 m), matching indoor_two_floor lobby geometry.
    let robot = [0.0, -0.015, 0.405];
    let cx = grid.axes[0].index(0.16) as usize;
    let cy = grid.axes[1].index(0.0) as usize;

    let check_obs_grid = |g: &ScanGrid, obs: &[u8], expected: i32, msg: &str| {
        let mut obs_cols = Vec::new();
        build_z_cols_u128(obs, sx, sy, sz, &mut obs_cols);
        let raw = g.view(bits).with_surface_layers(&sup, obs, &kf);
        let fast = raw.with_surface_layer_cols(&sup_cols, &obs_cols);
        let o_raw = raw.full_body_occupancy_3d(robot, 0.0, 0.0, 0.0);
        let o_fast = fast.full_body_occupancy_3d(robot, 0.0, 0.0, 0.0);
        assert_eq!(o_raw, o_fast, "z_cols parity mismatch: {msg}");
        assert_eq!(o_raw, expected, "{msg}");
    };
    let check_obs = |obs: &[u8], expected: i32, msg: &str| {
        check_obs_grid(&grid, obs, expected, msg);
    };

    // 1. Coarse 8 cm obstacle at iz = fz + 1 (z in [0.08, 0.16]) covers up to 16 cm low curb
    // so conservative coarse SAT blocks, while sub-voxel hit_bounds skirting (z <= 0.105) clears.
    let mut obs_ankle = vec![0u8; bytes];
    set_bit(&mut obs_ankle, sx, sy, cx, cy, fz + 1);
    check_obs(&obs_ankle, 1, "coarse 16 cm low curb voxel must not slip under ankle_margin");
    let skirt_hit = LtNavAabb {
        center: LtNavVec3 { x: 0.20, y: 0.04, z: 0.095 },
        half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.01 },
    };
    let grid_skirt = grid.clone().with_hit_bounds(Arc::new(
        NavTerrain::from_hit_bounds(&[skirt_hit], res).unwrap(),
    ));
    check_obs_grid(&grid_skirt, &obs_ankle, 0, "sub-voxel hit_bounds skirting below ankle_margin must clear");

    // 2. Overhead trim in coarse voxel [0.64, 0.72] overlaps 0.645 m coarsely, clears with hit_bounds at 0.68 m.
    let mut obs_trim = vec![0u8; bytes];
    set_bit(&mut obs_trim, sx, sy, cx, cy, fz + 8);
    let trim_hit = LtNavAabb {
        center: LtNavVec3 { x: 0.20, y: 0.04, z: 0.68 },
        half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.01 },
    };
    let grid_trim = grid.clone().with_hit_bounds(Arc::new(
        NavTerrain::from_hit_bounds(&[trim_hit], res).unwrap(),
    ));
    check_obs_grid(&grid_trim, &obs_trim, 0, "hit_bounds overhead trim above upper_clearance_above must clear");

    // 3. Side 2 cm handrail at y = +0.20 m inside coarse voxel [0.16, 0.24] clears with hit_bounds.
    let mut obs_rail = vec![0u8; bytes];
    let rail_y = grid.axes[1].index(0.20) as usize;
    set_bit(&mut obs_rail, sx, sy, cx, rail_y, fz + 6);
    let rail_hit = LtNavAabb {
        center: LtNavVec3 { x: 0.20, y: 0.20, z: 0.52 },
        half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.01 },
    };
    let grid_rail = grid.clone().with_hit_bounds(Arc::new(
        NavTerrain::from_hit_bounds(&[rail_hit], res).unwrap(),
    ));
    check_obs_grid(&grid_rail, &obs_rail, 0, "hit_bounds 2 cm side handrail outside upper_half_width must clear");

    // 4. Real 20 cm box (iz = 18, z = +0.20 m) blocks lower OBB.
    let mut obs_box = vec![0u8; bytes];
    set_bit(&mut obs_box, sx, sy, cx, cy, fz + 2);
    check_obs(&obs_box, 1, "real 20 cm box must block lower OBB");

    // 5. Real +0.48 m low overhang (iz = 22, z = +0.52 m) blocks upper OBB.
    let mut obs_beam = vec![0u8; bytes];
    set_bit(&mut obs_beam, sx, sy, cx, cy, fz + 6);
    check_obs(&obs_beam, 1, "real +0.48 m low overhang beam must block upper OBB");
}

// Sparse 0.40 m outdoor gap with grazing known-free returns Unobserved (and downhill
// recovered sparse road returns Supported), while real 0.50 m drops and cliffs stay Blocked.
#[test]
fn sparse_outdoor_gap_vs_real_drop() {
    let (sx, sy, sz, res) = (64usize, 48usize, 32usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.56, -1.92, -1.28];
    cfg.aabb_max = [2.56, 1.92, 1.28];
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
    let obs = vec![0u8; bytes];
    let fz = grid.axes[2].index(0.04) as usize;
    let base_z = 0.04 + profile.support_height_m;
    let fl_x = grid.axes[0].index(profile.wheelbase_half_m) as usize;
    let fl_y = grid.axes[1].index(profile.track_half_m) as usize;
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

    // 1. Clean 0.40 m (5-cell) outdoor gap without downward drop-off kf returns Unobserved;
    // downward drop-off kf below drop_tol strictly returns Blocked.
    let mut sup_gap = vec![0u8; bytes];
    let kf_empty = vec![0u8; bytes];
    let mut kf_gap = vec![0u8; bytes];
    let meas_empty = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..60 {
            if ix < fl_x - 2 || ix > fl_x + 2 {
                set_bit(&mut sup_gap, sx, sy, ix, iy, fz);
            }
        }
    }
    set_bit(&mut kf_gap, sx, sy, fl_x, fl_y, fz - 4);
    let mut sup_cols = Vec::new();
    build_z_cols_u128(&sup_gap, sx, sy, sz, &mut sup_cols);
    let bits_empty = ScanBitmaps { inflated: &inf, measured: &meas_empty };
    let v_gap_raw = grid.view(bits_empty).with_surface_layers(&sup_gap, &obs, &kf_empty);
    let v_gap_fast = v_gap_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
    let q_gap = v_gap_raw.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0);
    assert_eq!(q_gap, v_gap_fast.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0));
    assert_eq!(
        q_gap,
        SupportQuery::Unobserved,
        "unobserved 0.40 m outdoor gap without downward drop-off kf must return Unobserved"
    );
    let v_kf_drop = grid.view(bits_empty).with_surface_layers(&sup_gap, &obs, &kf_gap);
    assert_eq!(
        v_kf_drop.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "downward drop-off kf below drop_tol inside wide gap must return Blocked"
    );

    // 2. Real 0.50 m drop inside the same 0.40 m gap (observed lower surface at fz - 6)
    // must immediately return Blocked.
    let mut meas_drop = vec![0u8; bytes];
    set_bit(&mut meas_drop, sx, sy, fl_x, fl_y, fz - 6);
    let bits_drop = ScanBitmaps { inflated: &inf, measured: &meas_drop };
    let v_drop = grid
        .view(bits_drop)
        .with_surface_layers(&sup_gap, &obs, &kf_gap)
        .with_surface_layer_cols(&sup_cols, &obs_cols);
    assert_eq!(
        v_drop.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "real 0.50 m observed lower floor inside gap must remain Blocked"
    );

    // 3. Downhill sparse road (-0.16 m) where FL misses center, 3x3 recovers downhill road,
    // and sky-air known-free sits above the recovered road -> Supported.
    let mut sup_dn = vec![0u8; bytes];
    let mut kf_dn = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..60 {
            let iz = if ix >= fl_x - 1 { fz - 2 } else { fz };
            if ix != fl_x || iy != fl_y {
                set_bit(&mut sup_dn, sx, sy, ix, iy, iz);
            }
        }
    }
    for iz in (fz - 1)..=(fz + 6) {
        set_bit(&mut kf_dn, sx, sy, fl_x, fl_y, iz);
    }
    let v_dn = grid.view(bits_empty).with_surface_layers(&sup_dn, &obs, &kf_dn);
    assert!(
        matches!(
            v_dn.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Supported(_)
        ),
        "downhill sparse road with sky air above recovered height must stay Supported"
    );

    // 4. Real cliff (no continuing ground ahead) even with 1 grazing kf cell stays Blocked.
    let mut sup_cliff = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..(fl_x - 1) {
            set_bit(&mut sup_cliff, sx, sy, ix, iy, fz);
        }
    }
    let v_cliff = grid.view(bits_empty).with_surface_layers(&sup_cliff, &obs, &kf_gap);
    assert_eq!(
        v_cliff.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "real cliff edge without continuing road must remain Blocked"
    );
}

// Elevated 1.48 m landing with 1-cell hole and room air underneath [0.92..1.40] stays
// Supported, while stepping past the deck edge where known_free pierces 1.48 m stays Blocked.
#[test]
fn elevated_landing_slab_vs_edge_drop() {
    let (sx, sy, sz, res) = (64usize, 48usize, 40usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.56, -1.92, -0.80];
    cfg.aabb_max = [2.56, 1.92, 2.40];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };

    // Slab voxel at z = 1.48 m (iz = 28 -> center -0.80 + 28.5*0.08 = 1.48 m),
    // room air underneath at [0.92..1.40] (iz = 21..=27) and above at [1.56..1.96].
    let slab_iz = grid.axes[2].index(1.48) as usize;
    let fr_x = grid.axes[0].index(profile.wheelbase_half_m) as usize;
    let fr_y = grid.axes[1].index(-profile.track_half_m) as usize;
    let mut sup = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..=fr_x {
            for iz in (slab_iz - 7)..slab_iz {
                set_bit(&mut kf, sx, sy, ix, iy, iz);
            }
            for iz in (slab_iz + 1)..(slab_iz + 5).min(sz) {
                set_bit(&mut kf, sx, sy, ix, iy, iz);
            }
            if ix != fr_x || iy != fr_y {
                set_bit(&mut sup, sx, sy, ix, iy, slab_iz);
            }
        }
    }
    // Climbing onto 1.48 m landing from ref_z = 1.43 m (5 cm below slab center): FR has
    // center_hit = None, nb3x3 = [1.48, 1.48, 1.48], under-slab air [0.92..1.40] only.
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
    let v_exact = grid
        .view(bits)
        .with_surface_layers(&sup, &obs, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols);
    let v_cache = v_exact.with_support_cache(&cache);
    let ref_base_z = 1.43 + profile.support_height_m;
    assert!(
        matches!(
            v_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, 0.0),
            SupportQuery::Supported(_)
        ),
        "elevated 1.48 m landing with under-slab air [0.92..1.40] must stay Supported (exact)"
    );
    assert!(
        matches!(
            v_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, 0.0),
            SupportQuery::Supported(_)
        ),
        "elevated 1.48 m landing with under-slab air [0.92..1.40] must stay Supported (cache)"
    );

    // Stepping past the deck edge where known_free pierces 1.48 m slab plane -> Blocked.
    let mut kf_edge = kf.clone();
    for iy in 4..44 {
        for ix in (fr_x + 1)..60 {
            for iz in (slab_iz - 7)..=(slab_iz + 2) {
                set_bit(&mut kf_edge, sx, sy, ix, iy, iz);
            }
        }
    }
    set_bit(&mut kf_edge, sx, sy, fr_x, fr_y, slab_iz);
    let cache_edge = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf_edge);
    let v_edge_exact = grid
        .view(bits)
        .with_surface_layers(&sup, &obs, &kf_edge)
        .with_surface_layer_cols(&sup_cols, &obs_cols);
    let v_edge_cache = v_edge_exact.with_support_cache(&cache_edge);
    assert_eq!(
        v_edge_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, 0.0),
        SupportQuery::Blocked,
        "pierced elevated deck opening/edge must stay Blocked (exact)"
    );
    assert_eq!(
        v_edge_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, 0.0),
        SupportQuery::Blocked,
        "pierced elevated deck opening/edge must stay Blocked (cache)"
    );
    assert_eq!(
        v_edge_exact.query_4wheel_support_pitched([0.16, 0.0], 0.0, ref_base_z, 0.0),
        SupportQuery::Blocked,
        "stepping off floating deck edge must stay Blocked (exact)"
    );
    assert_eq!(
        v_edge_cache.query_4wheel_support_pitched([0.16, 0.0], 0.0, ref_base_z, 0.0),
        SupportQuery::Blocked,
        "stepping off floating deck edge must stay Blocked (cache)"
    );
}

// Sparse outdoor/ramp holes (kf=3, lower=false, has_across=true) never falsely block,
// 2-wheel sparse horizon reaches 1.50 m, while lower-floor pits/trenches & cliffs stay Blocked.
#[test]
fn sparse_outdoor_hole_vs_pit_and_cliff() {
    let (sx, sy, sz, res) = (80usize, 48usize, 32usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.56, -1.92, -1.28];
    cfg.aabb_max = [3.84, 1.92, 1.28];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas_empty = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let bits_empty = ScanBitmaps { inflated: &inf, measured: &meas_empty };
    let fz = grid.axes[2].index(0.04) as usize;
    let base_z = 0.04 + profile.support_height_m;
    let fl_x = grid.axes[0].index(profile.wheelbase_half_m) as usize;
    let fl_y = grid.axes[1].index(profile.track_half_m) as usize;
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

    // 1. Clean 1-cell sparse ring gap (no downward drop kf) recovers via 3x3 tire patch -> Supported.
    let mut sup1 = vec![0u8; bytes];
    let kf_none = vec![0u8; bytes];
    let mut kf1 = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..76 {
            if ix != fl_x {
                set_bit(&mut sup1, sx, sy, ix, iy, fz);
            }
        }
    }
    for iz in (fz - 6)..=(fz - 4) {
        set_bit(&mut kf1, sx, sy, fl_x, fl_y, iz);
    }
    let mut sc1 = Vec::new();
    build_z_cols_u128(&sup1, sx, sy, sz, &mut sc1);
    let cache1_clean = SupportSurfaceCache::build(&grid, &sc1, &obs_cols, &kf_none);
    let cache1 = SupportSurfaceCache::build(&grid, &sc1, &obs_cols, &kf1);
    let v1_exact = grid
        .view(bits_empty)
        .with_surface_layers(&sup1, &obs, &kf_none)
        .with_surface_layer_cols(&sc1, &obs_cols);
    let v1_cache = v1_exact.with_support_cache(&cache1_clean);
    assert!(
        matches!(
            v1_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Supported(_)
        ),
        "clean 1-cell ring gap without downward drop kf must be Supported (exact)"
    );
    assert!(
        matches!(
            v1_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
            SupportQuery::Supported(_)
        ),
        "clean 1-cell ring gap without downward drop kf must be Supported (cache)"
    );

    // 2. Wider 3-cell unobserved gap (no downward drop kf) -> Unobserved; with drop kf -> Blocked.
    let mut sup3 = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..76 {
            if ix < fl_x - 1 || ix > fl_x + 1 {
                set_bit(&mut sup3, sx, sy, ix, iy, fz);
            }
        }
    }
    let mut sc3 = Vec::new();
    build_z_cols_u128(&sup3, sx, sy, sz, &mut sc3);
    let cache3 = SupportSurfaceCache::build(&grid, &sc3, &obs_cols, &kf_none);
    let v3_exact = grid
        .view(bits_empty)
        .with_surface_layers(&sup3, &obs, &kf_none)
        .with_surface_layer_cols(&sc3, &obs_cols);
    let v3_cache = v3_exact.with_support_cache(&cache3);
    assert_eq!(
        v3_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Unobserved,
        "3-cell unobserved gap without downward drop kf must be Unobserved (exact)"
    );
    assert_eq!(
        v3_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Unobserved,
        "3-cell unobserved gap without downward drop kf must be Unobserved (cache)"
    );
    let v3_drop = grid
        .view(bits_empty)
        .with_surface_layers(&sup3, &obs, &kf1)
        .with_surface_layer_cols(&sc3, &obs_cols);
    assert_eq!(
        v3_drop.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "3-cell gap with downward drop-off kf must return Blocked"
    );

    // 3. True pit/trench with observed lower floor (lower=true) -> Blocked on both paths.
    let mut meas_pit = vec![0u8; bytes];
    set_bit(&mut meas_pit, sx, sy, fl_x, fl_y, fz - 7);
    let bits_pit = ScanBitmaps { inflated: &inf, measured: &meas_pit };
    let v_pit_exact = grid
        .view(bits_pit)
        .with_surface_layers(&sup1, &obs, &kf1)
        .with_surface_layer_cols(&sc1, &obs_cols);
    let v_pit_cache = v_pit_exact.with_support_cache(&cache1);
    assert_eq!(
        v_pit_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "trench with lower=true must remain Blocked (exact)"
    );
    assert_eq!(
        v_pit_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "trench with lower=true must remain Blocked (cache)"
    );

    // 4. Real cliff (!has_across, even with 3 agreeing neighbors on the cliff lip) -> Blocked.
    let mut sup_cliff = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..fl_x {
            set_bit(&mut sup_cliff, sx, sy, ix, iy, fz);
        }
    }
    let mut sc_cliff = Vec::new();
    build_z_cols_u128(&sup_cliff, sx, sy, sz, &mut sc_cliff);
    let cache_cliff = SupportSurfaceCache::build(&grid, &sc_cliff, &obs_cols, &kf1);
    let v_cliff_exact = grid
        .view(bits_empty)
        .with_surface_layers(&sup_cliff, &obs, &kf1)
        .with_surface_layer_cols(&sc_cliff, &obs_cols);
    let v_cliff_cache = v_cliff_exact.with_support_cache(&cache_cliff);
    assert_eq!(
        v_cliff_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "open cliff edge with !has_across must stay Blocked (exact)"
    );
    assert_eq!(
        v_cliff_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "open cliff edge with !has_across must stay Blocked (cache)"
    );

    // 5. Strict 4-wheel requirement: 2-wheel partial support at 1.30 m stays Unobserved
    // (never fabricates missing rear axle support), and half-off side cliff stays Unobserved.
    let mut sup_hor = vec![0u8; bytes];
    let kf_empty = vec![0u8; bytes];
    let far_x = grid.axes[0].index(1.70) as usize;
    for iy in 4..44 {
        for ix in (far_x - 1)..=(far_x + 2) {
            set_bit(&mut sup_hor, sx, sy, ix, iy, fz);
        }
    }
    let mut sc_hor = Vec::new();
    build_z_cols_u128(&sup_hor, sx, sy, sz, &mut sc_hor);
    let cache_hor = SupportSurfaceCache::build(&grid, &sc_hor, &obs_cols, &kf_empty);
    let v_hor_exact = grid
        .view(bits_empty)
        .with_surface_layers(&sup_hor, &obs, &kf_empty)
        .with_surface_layer_cols(&sc_hor, &obs_cols);
    let v_hor_cache = v_hor_exact.with_support_cache(&cache_hor);
    assert_eq!(
        v_hor_exact.query_4wheel_support_pitched([1.30, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Unobserved,
        "2-wheel partial support without rear wheels must stay Unobserved (exact)"
    );
    assert_eq!(
        v_hor_cache.query_4wheel_support_pitched([1.30, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Unobserved,
        "2-wheel partial support without rear wheels must stay Unobserved (cache)"
    );
    // Half-off side cliff at 1.30 m (only y >= 0 supported -> z_r_side is None) -> Unobserved.
    let mut sup_half = vec![0u8; bytes];
    let y0 = grid.axes[1].index(0.0) as usize;
    for iy in y0..44 {
        for ix in 4..76 {
            set_bit(&mut sup_half, sx, sy, ix, iy, fz);
        }
    }
    let mut sc_half = Vec::new();
    build_z_cols_u128(&sup_half, sx, sy, sz, &mut sc_half);
    let cache_half = SupportSurfaceCache::build(&grid, &sc_half, &obs_cols, &kf_empty);
    let v_half_cache = grid
        .view(bits_empty)
        .with_surface_layers(&sup_half, &obs, &kf_empty)
        .with_surface_layer_cols(&sc_half, &obs_cols)
        .with_support_cache(&cache_half);
    assert_eq!(
        v_half_cache.query_4wheel_support_pitched([1.30, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Unobserved,
        "half-off lateral cliff at 1.30 m must stay Unobserved"
    );

    // 6. Wide 0.50 m stair-slope chasm (`res=0.05`, `kf` in `0..iz_f-6`, no 3x3 neighbors,
    // `deep_drop_air >= 4`, ground across chasm) must return Blocked on both exact and cache paths.
    let (csx, csy, csz, cres) = (120usize, 40usize, 48usize, 0.05_f64);
    let cbytes = (csx * csy * csz).div_ceil(8);
    let mut ccfg = make_cfg(csx as i32, csy as i32, csz as i32, cres);
    ccfg.aabb_min = [-1.0, -1.0, -0.40];
    ccfg.aabb_max = [5.0, 1.0, 2.00];
    let cgrid = ScanGrid::from_parts(&ccfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let cinf = vec![0u8; cbytes];
    let cmeas = vec![0u8; cbytes];
    let cobs = vec![0u8; cbytes];
    let mut csup = vec![0u8; cbytes];
    let mut ckf = vec![0u8; cbytes];
    let cslope = 0.425_f64;
    for ix in 0..csx {
        let wx = ccfg.aabb_min[0] + (ix as f64 + 0.5) * cres;
        let floor_z = (wx.max(0.0) * cslope).min(1.40);
        let iz_f = ((floor_z - ccfg.aabb_min[2]) / cres)
            .floor()
            .clamp(0.0, (csz - 1) as f64) as usize;
        if (0.75..=1.25).contains(&wx) {
            for iy in 0..csy {
                for iz in 0..iz_f.saturating_sub(6) {
                    set_bit(&mut ckf, csx, csy, ix, iy, iz);
                }
            }
        } else {
            for iy in 0..csy {
                set_bit(&mut csup, csx, csy, ix, iy, iz_f);
            }
        }
    }
    let mut csc = Vec::new();
    let mut coc = Vec::new();
    build_z_cols_u128(&csup, csx, csy, csz, &mut csc);
    build_z_cols_u128(&cobs, csx, csy, csz, &mut coc);
    let ccache = SupportSurfaceCache::build(&cgrid, &csc, &coc, &ckf);
    let cbits = ScanBitmaps { inflated: &cinf, measured: &cmeas };
    let cv_exact = cgrid
        .view(cbits)
        .with_surface_layers(&csup, &cobs, &ckf)
        .with_surface_layer_cols(&csc, &coc);
    let cv_cache = cv_exact.with_support_cache(&ccache);
    let qz = 0.75 * cslope + profile.support_height_m;
    assert_eq!(
        cv_exact.query_4wheel_support_pitched([0.75, 0.0], 0.0, qz, cslope.atan()),
        SupportQuery::Blocked,
        "wide 0.50 m stair-slope chasm must return Blocked (exact)"
    );
    assert_eq!(
        cv_cache.query_4wheel_support_pitched([0.75, 0.0], 0.0, qz, cslope.atan()),
        SupportQuery::Blocked,
        "wide 0.50 m stair-slope chasm must return Blocked (cache)"
    );
}

// Verify SupportSurfaceCache + query_4wheel_support_fast + full_body_occupancy_3d_sc parity
// on flat, 18 deg ramp, multi-floor stacked slab, 1-voxel terrace, and isolated bump.
#[test]
fn support_cache_parity_and_perf() {
    let (sx, sy, sz, res) = (100usize, 100usize, 48usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-4.0, -4.0, -1.28];
    cfg.aabb_max = [4.0, 4.0, 2.56];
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
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let fz = grid.axes[2].index(0.04) as usize;
    let f2 = grid.axes[2].index(1.48) as usize;

    // Build a rich combined scene:
    // - x in [-3.2, -1.0]: flat floor + isolated 1-cell upward noise bump at (-2.0, 0.0)
    // - x in [-1.0,  1.2]: 18 deg continuous ramp
    // - x in [ 1.2,  3.2]: multi-floor stacked slab (Floor 1 at fz, Floor 2 at f2)
    // - y >= 2.0: 1-voxel lateral terrace
    // - Obstacle pillar at (0.0, 1.2)
    let mut sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    let slope = 18.0_f64.to_radians().tan();
    for ix in 6..94 {
        let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
        for iy in 6..94 {
            let wy = cfg.aabb_min[1] + (iy as f64 + 0.5) * res;
            if wx < -1.0 {
                let iz = if wy >= 2.0 { fz + 1 } else { fz };
                set_bit(&mut sup, sx, sy, ix, iy, iz);
            } else if wx < 1.2 {
                let z_exact = 0.04 + (wx + 1.0) * slope;
                let iz = ((z_exact - cfg.aabb_min[2]) / res)
                    .floor()
                    .clamp(0.0, (sz - 1) as f64) as usize;
                set_bit(&mut sup, sx, sy, ix, iy, iz);
            } else {
                set_bit(&mut sup, sx, sy, ix, iy, fz);
                set_bit(&mut sup, sx, sy, ix, iy, f2);
                for kz in (fz + 1)..(f2 - 1) {
                    set_bit(&mut kf, sx, sy, ix, iy, kz);
                }
            }
        }
    }
    // Isolated 1-cell upward noise bump at (-2.0 + wb, +tr).
    let bx = grid.axes[0].index(-2.0 + profile.wheelbase_half_m) as usize;
    let by = grid.axes[1].index(profile.track_half_m) as usize;
    let lin_b = (fz * sy + by) * sx + bx;
    sup[lin_b >> 3] &= !(1u8 << (lin_b & 7));
    set_bit(&mut sup, sx, sy, bx, by, fz + 2);
    // Obstacle pillar at (0.0, 1.2).
    let ox = grid.axes[0].index(0.0) as usize;
    let oy = grid.axes[1].index(1.2) as usize;
    for iz in (fz + 4)..(fz + 16) {
        set_bit(&mut obs, sx, sy, ox, oy, iz);
    }

    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

    let t_build = std::time::Instant::now();
    let mut cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
    let build_us = t_build.elapsed().as_micros();
    // Warm steady-state rebuild_into (minimum of 10 runs to filter OS scheduling jitter).
    let mut min_rebuild_us = f64::INFINITY;
    for _ in 0..10 {
        let tr = std::time::Instant::now();
        cache.rebuild_into(&grid, &sup_cols, &obs_cols, &kf);
        min_rebuild_us = min_rebuild_us.min(tr.elapsed().as_nanos() as f64 / 1_000.0);
    }
    let mut kf_tmp = Vec::new();
    let mut min_kf_swar_us = f64::INFINITY;
    for _ in 0..10 {
        let tk = std::time::Instant::now();
        build_z_cols_u128(&kf, sx, sy, sz, &mut kf_tmp);
        min_kf_swar_us = min_kf_swar_us.min(tk.elapsed().as_nanos() as f64 / 1_000.0);
    }

    let v_exact = grid
        .view(bits)
        .with_surface_layers(&sup, &obs, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols);
    let v_fast = v_exact.with_support_cache(&cache);

    let probes: [([f64; 2], f64, f64, f64, &str); 9] = [
        ([-2.5, -0.5], 0.0, 0.04 + profile.support_height_m, 0.0, "flat"),
        ([-2.0, 0.0], 0.0, 0.04 + profile.support_height_m, 0.0, "isolated_bump"),
        ([-2.2, 2.0], 0.0, 0.04 + profile.support_height_m, 0.0, "terrace"),
        ([-0.4, 0.0], 0.0, 0.04 + 0.6 * slope + profile.support_height_m, 0.30, "ramp_18_a"),
        ([0.12, 0.0], 0.0, 0.04 + 1.12 * slope + profile.support_height_m, 0.30, "ramp_18_b"),
        ([0.45, -0.3], 0.25, 0.04 + 1.45 * slope + profile.support_height_m, 0.28, "ramp_yaw"),
        ([2.2, 0.0], 0.0, 0.04 + profile.support_height_m, 0.0, "multi_floor_1f"),
        ([2.2, 0.0], 0.35, 1.48 + profile.support_height_m, 0.0, "multi_floor_2f"),
        ([0.0, 1.2], 0.0, 0.04 + 1.0 * slope + profile.support_height_m, 0.28, "obstacle_pillar"),
    ];
    for (xy, yaw, rz, rp, label) in probes {
        let q_ex = v_exact.query_4wheel_support_pitched(xy, yaw, rz, rp);
        let (syaw, cyaw) = yaw.sin_cos();
        let q_fa = v_fast.query_4wheel_support_fast(xy, cyaw, syaw, rz, rp.sin());
        match (q_ex, q_fa) {
            (SupportQuery::Supported(pe), SupportQueryFast::Supported(pf)) => {
                assert!(
                    (pe.base_z - pf.pose.base_z).abs() < 0.012
                        && (pe.pitch - pf.pose.pitch).abs() < 0.025
                        && (pe.roll - pf.pose.roll).abs() < 0.025,
                    "cache support parity mismatch on {label}: exact={pe:?} fast={:?}",
                    pf.pose
                );
                assert!((pf.pitch_sin - pf.pose.pitch.sin()).abs() < 1e-4);
                assert!((pf.pitch_cos - pf.pose.pitch.cos()).abs() < 1e-4);
                assert!((pf.roll_sin - pf.pose.roll.sin()).abs() < 1e-4);
                assert!((pf.roll_cos - pf.pose.roll.cos()).abs() < 1e-4);
                let o_ex = v_exact.full_body_occupancy_3d([xy[0], xy[1], pe.base_z], yaw, pe.pitch, pe.roll);
                let o_fa = v_fast.full_body_occupancy_3d_sc(
                    [xy[0], xy[1], pe.base_z],
                    cyaw,
                    syaw,
                    pe.pitch.sin(),
                    pe.pitch.cos(),
                    pe.roll.sin(),
                    pe.roll.cos(),
                );
                assert_eq!(o_ex, o_fa, "full_body_occupancy_3d_sc parity mismatch on {label}");
                assert_eq!(
                    v_exact.has_step_deviation(xy, yaw, pe, rz),
                    v_fast.has_step_deviation_sc(xy, cyaw, syaw, pe, rz),
                    "has_step_deviation_sc mismatch on {label}"
                );
            }
            (SupportQuery::Unobserved, SupportQueryFast::Unobserved)
            | (SupportQuery::Blocked, SupportQueryFast::Blocked) => {}
            (a, b) => panic!("query variant mismatch on {label}: exact={a:?} fast={b:?}"),
        }
    }
    // Verify level-pose OBB detects obstacle pillar and clears open space identically.
    assert_eq!(v_fast.full_body_occupancy_3d_sc([0.0, 1.2, 0.55], 1.0, 0.0, 0.0, 1.0, 0.0, 1.0), 1);
    assert_eq!(v_fast.full_body_occupancy_3d_sc([-2.5, -0.5, 0.39], 1.0, 0.0, 0.0, 1.0, 0.0, 1.0), 0);

    // Micro-benchmark timing (min of 5 rounds to filter host OS scheduling jitter).
    let n_iters = 50_000usize;
    let mut sink = 0.0_f64;
    fn bench_min_ns(n_iters: usize, sink: &mut f64, mut f: impl FnMut() -> f64) -> f64 {
        let mut best = f64::INFINITY;
        for _ in 0..5 {
            let t = std::time::Instant::now();
            *sink += f();
            best = best.min(t.elapsed().as_nanos() as f64 / n_iters as f64);
        }
        best
    }
    let sup_ns = bench_min_ns(n_iters, &mut sink, || {
        let mut s = 0.0;
        for i in 0..n_iters {
            let x = -3.1 + (i & 31) as f64 * 0.02;
            let y = -1.2 + ((i >> 5) & 31) as f64 * 0.03;
            if let SupportQueryFast::Supported(pf) =
                v_fast.query_4wheel_support_fast([x, y], 1.0, 0.0, 0.39, 0.0)
            {
                s += pf.pose.base_z;
            }
        }
        s
    });
    let obb_ns = bench_min_ns(n_iters, &mut sink, || {
        let mut s = 0.0;
        for i in 0..n_iters {
            let x = -3.1 + (i & 31) as f64 * 0.02;
            let y = -1.2 + ((i >> 5) & 31) as f64 * 0.03;
            s += v_fast.full_body_occupancy_3d_sc([x, y, 0.39], 1.0, 0.0, 0.0, 1.0, 0.0, 1.0)
                as f64;
        }
        s
    });
    let ramp_ns = bench_min_ns(n_iters, &mut sink, || {
        let mut s = 0.0;
        for i in 0..n_iters {
            let x = -0.6 + (i & 31) as f64 * 0.03;
            let y = -1.0 + ((i >> 5) & 31) as f64 * 0.04;
            let rz = 0.04 + (x + 1.0) * slope + profile.support_height_m;
            if let SupportQueryFast::Supported(pf) =
                v_fast.query_4wheel_support_fast([x, y], 1.0, 0.0, rz, 0.30)
            {
                s += pf.pose.base_z + pf.pitch_sin;
            }
        }
        s
    });
    let both_ns = bench_min_ns(n_iters, &mut sink, || {
        let mut s = 0.0;
        for i in 0..n_iters {
            let x = -3.1 + (i & 31) as f64 * 0.02;
            let y = -1.2 + ((i >> 5) & 31) as f64 * 0.03;
            if let SupportQueryFast::Supported(pf) =
                v_fast.query_4wheel_support_fast([x, y], 1.0, 0.0, 0.39, 0.0)
            {
                let occ = v_fast.full_body_occupancy_3d_sc(
                    [x, y, pf.pose.base_z],
                    1.0,
                    0.0,
                    pf.pitch_sin,
                    pf.pitch_cos,
                    pf.roll_sin,
                    pf.roll_cos,
                );
                s += pf.pose.base_z + occ as f64;
            }
        }
        s
    });
    let n_exact = 5_000usize;
    let t_ex = std::time::Instant::now();
    for i in 0..n_exact {
        let x = -3.1 + (i & 31) as f64 * 0.02;
        let y = -1.2 + ((i >> 5) & 31) as f64 * 0.03;
        if let SupportQuery::Supported(pe) =
            v_exact.query_4wheel_support_pitched([x, y], 0.0, 0.39, 0.0)
        {
            let occ = v_exact.full_body_occupancy_3d([x, y, pe.base_z], 0.0, pe.pitch, pe.roll);
            sink += pe.base_z + occ as f64;
        }
    }
    let exact_ns = t_ex.elapsed().as_nanos() as f64 / n_exact as f64;
    assert!(sink.is_finite());
    eprintln!(
        "[perf] SupportSurfaceCache(100x100x48): build={build_us} us, rebuild_min={min_rebuild_us:.1} us (kf_swar={min_kf_swar_us:.1} us) | fast_sup_flat={sup_ns:.1} ns, fast_obb_flat={obb_ns:.1} ns, fast_sup+obb={both_ns:.1} ns, fast_sup_ramp={ramp_ns:.1} ns vs exact_sup+obb={exact_ns:.1} ns"
    );
    if !cfg!(debug_assertions) {
        assert!(
            sup_ns < 300.0 && ramp_ns < 300.0 && both_ns < 300.0,
            "SupportSurfaceCache fast path exceeded 300 ns budget: flat_sup={sup_ns:.1} ns, obb={obb_ns:.1} ns, ramp_sup={ramp_ns:.1} ns, flat_sup+obb={both_ns:.1} ns (exact={exact_ns:.1} ns, rebuild={min_rebuild_us:.1} us)"
        );
    }

    // Dense outdoor 136x136x56 campus benchmark (matching hdl_campus with dense known_free
    // across empty sky columns, sparse LiDAR ring gaps, and uneven slopes): verify bit-exact
    // parity between `rebuild_into` and `rebuild_into_with_kf_cols` and `< 500 us` in release.
    let (osx, osy, osz, ores) = (136usize, 136usize, 56usize, 0.08_f64);
    let obytes = (osx * osy * osz).div_ceil(8);
    let mut ocfg = make_cfg(osx as i32, osy as i32, osz as i32, ores);
    ocfg.aabb_min = [-5.44, -5.44, -1.60];
    ocfg.aabb_max = [5.44, 5.44, 2.88];
    let ogrid = ScanGrid::from_parts(&ocfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let mut osup = vec![0u8; obytes];
    let mut oobs = vec![0u8; obytes];
    let mut okf = vec![0u8; obytes];
    for iy in 0..osy {
        for ix in 0..osx {
            let dx = ix as isize - 68;
            let dy = iy as isize - 68;
            let r2 = dx * dx + dy * dy;
            // Dense outdoor known_free sky column across the entire 136x136 grid.
            let gz = (20 + ((ix + iy) / 14).min(12)) as usize;
            for kz in (gz + 1)..(gz + 14).min(osz) {
                set_bit(&mut okf, osx, osy, ix, iy, kz);
            }
            // Sparse LiDAR ground rings with realistic 1-cell ring gaps and multi-height steps.
            if r2 <= 54 * 54 && ((ix ^ iy) & 3) != 0 {
                set_bit(&mut osup, osx, osy, ix, iy, gz);
                if (r2 % 37) == 0 && gz + 2 < osz {
                    set_bit(&mut osup, osx, osy, ix, iy, gz + 2);
                }
            }
            if (ix == 40 || ix == 96) && (30..106).contains(&iy) {
                for kz in (gz + 2)..(gz + 12).min(osz) {
                    set_bit(&mut oobs, osx, osy, ix, iy, kz);
                }
            }
        }
    }
    let mut osup_cols = Vec::new();
    let mut oobs_cols = Vec::new();
    let mut okf_cols = Vec::new();
    build_z_cols_u128(&osup, osx, osy, osz, &mut osup_cols);
    build_z_cols_u128(&oobs, osx, osy, osz, &mut oobs_cols);
    build_z_cols_u128(&okf, osx, osy, osz, &mut okf_cols);

    let mut ocache_bits = SupportSurfaceCache::new();
    let mut ocache_cols = SupportSurfaceCache::new();
    ocache_bits.rebuild_into(&ogrid, &osup_cols, &oobs_cols, &okf);
    ocache_cols.rebuild_into_with_kf_cols(&ogrid, &osup_cols, &oobs_cols, &okf_cols);
    assert_eq!(ocache_bits.primary, ocache_cols.primary);
    assert_eq!(ocache_bits.extra_layers, ocache_cols.extra_layers);
    assert_eq!(ocache_bits.extra_spans, ocache_cols.extra_spans);
    assert_eq!(ocache_bits.kf_z_cols, ocache_cols.kf_z_cols);
    assert_eq!(ocache_bits.obs_block4_z, ocache_cols.obs_block4_z);

    let mut min_outdoor_bits_us = f64::INFINITY;
    let mut min_outdoor_cols_us = f64::INFINITY;
    for _ in 0..10 {
        let t0 = std::time::Instant::now();
        ocache_bits.rebuild_into(&ogrid, &osup_cols, &oobs_cols, &okf);
        min_outdoor_bits_us =
            min_outdoor_bits_us.min(t0.elapsed().as_nanos() as f64 / 1_000.0);
        let t1 = std::time::Instant::now();
        ocache_cols.rebuild_into_with_kf_cols(&ogrid, &osup_cols, &oobs_cols, &okf_cols);
        min_outdoor_cols_us =
            min_outdoor_cols_us.min(t1.elapsed().as_nanos() as f64 / 1_000.0);
    }
    eprintln!(
        "[perf] SupportSurfaceCache outdoor(136x136x56, dense_kf): rebuild_into={min_outdoor_bits_us:.1} us, rebuild_into_with_kf_cols={min_outdoor_cols_us:.1} us"
    );
    if !cfg!(debug_assertions) {
        assert!(
            min_outdoor_cols_us < 500.0 && min_outdoor_bits_us < 500.0,
            "136x136x56 dense-kf outdoor SupportSurfaceCache rebuild exceeded 500 us budget: bits={min_outdoor_bits_us:.1} us, cols={min_outdoor_cols_us:.1} us"
        );
    }
}

// Verify L1-tiled 8x8 SWAR `build_z_cols_u128` matches naive bit-by-bit transpose exactly
// across aligned, non-64-aligned, partial-Z, sparse, and dense bitmaps.
#[test]
fn swar_build_z_cols_bit_exact_parity() {
    let ref_transpose = |bits: &[u8], sx: usize, sy: usize, sz: usize| -> Vec<u128> {
        let plane = sx * sy;
        let mut out = vec![0u128; plane];
        for iz in 0..sz {
            let z_bit = 1u128 << iz;
            let off = iz * plane;
            for xy in 0..plane {
                let lin = off + xy;
                if (bits[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                    out[xy] |= z_bit;
                }
            }
        }
        out
    };
    let shapes = [(64usize, 48usize, 80usize), (53, 37, 128), (7, 9, 13), (32, 32, 43)];
    let mut seed = 0x9E37_79B9_7F4A_7C15_u64;
    let mut next_byte = || -> u8 {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 56) as u8
    };
    let mut got = Vec::new();
    for &(sx, sy, sz) in &shapes {
        let bytes = (sx * sy * sz).div_ceil(8);
        // 1. Dense (~50%) pseudo-random bitmap.
        let dense: Vec<u8> = (0..bytes).map(|_| next_byte()).collect();
        build_z_cols_u128(&dense, sx, sy, sz, &mut got);
        assert_eq!(
            got,
            ref_transpose(&dense, sx, sy, sz),
            "SWAR dense transpose mismatch for {sx}x{sy}x{sz}"
        );
        // 2. Sparse (~3%) bitmap.
        let sparse: Vec<u8> = (0..bytes)
            .map(|_| next_byte() & next_byte() & next_byte() & next_byte())
            .collect();
        build_z_cols_u128(&sparse, sx, sy, sz, &mut got);
        assert_eq!(
            got,
            ref_transpose(&sparse, sx, sy, sz),
            "SWAR sparse transpose mismatch for {sx}x{sy}x{sz}"
        );
    }
}

// Narrow 0.80 m stairwell with steep 0.72 rad steps uses track_half lateral offsets
// (avoiding +/-0.24 m wall hits) and exceeds the legacy 0.65 rad pitch cap.
#[test]
fn steep_stair_pitch_and_shadow_decay() {
    let (sx, sy, sz, res) = (80usize, 40usize, 50usize, 0.05_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.0, -0.10];
    cfg.aabb_max = [3.0, 1.0, 2.40];
    let profile = BodyProfile3d {
        track_half_m: 0.14,
        max_climb_pitch_rad: 0.78,
        ..BodyProfile3d::default()
    };
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    // Narrow stairwell: clear floor y in [-0.20, 0.20], side walls at |y| >= 0.22 m,
    // steep 0.20 m / 0.24 m treads (tan = 0.833 -> atan = 0.695 rad, exact 4-voxel risers).
    for ix in 0..sx {
        let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
        let fz = if x < 0.0 {
            0.025
        } else {
            let k = (x / 0.24).floor() + 1.0;
            (0.025 + k * 0.20).min(2.025)
        };
        let iz_f = grid.axes[2].index(fz).clamp(0, sz as i64 - 1) as usize;
        for iy in 0..sy {
            let y = cfg.aabb_min[1] + (iy as f64 + 0.5) * res;
            if y.abs() <= 0.20 {
                set_bit(&mut meas, sx, sy, ix, iy, iz_f);
                set_bit(&mut sup, sx, sy, ix, iy, iz_f);
            } else if y.abs() <= 0.35 {
                for iz in iz_f..(iz_f + 16).min(sz) {
                    set_bit(&mut meas, sx, sy, ix, iy, iz);
                }
            }
        }
    }
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let p_raw = grid.estimate_forward_pitch(
        bits,
        [-0.10, 0.0, 0.025 + profile.support_height_m],
        0.0,
        profile.support_height_m,
    );
    assert!(
        p_raw > 0.66 && p_raw <= 0.78,
        "narrow steep stairwell must use track_half offsets and report pitch in (0.66, 0.78], got {p_raw:.3}"
    );
    let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    let p_ahead = view
        .rising_tread_ahead([-0.10, 0.0, 0.025 + profile.support_height_m], 0.0, 0.72, 1.0)
        .expect("rising_tread_ahead must detect steep rising tread");
    assert!(
        p_ahead > 0.66 && p_ahead <= 0.78,
        "tread_ahead must honor max_climb_pitch_rad up to 0.78, got {p_ahead:.3}"
    );
}

// Surface-layered pose_clear and turn_clear_horizon ignore stair treads in inflated/measured
// bits while still honoring dynamic predictions, obstacle_bits, and Unobserved fallback.
#[test]
fn layer_turn_and_pose_clear() {
    let (sx, sy, sz, res) = (80usize, 80usize, 32usize, 0.05_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.0, -2.0, 0.0];
    cfg.aabb_max = [2.0, 2.0, 1.6];
    cfg.prediction_horizon_s = 1.0;
    let profile = BodyProfile3d::default();
    let pos = [0.0, 0.0, 0.15 + profile.support_height_m];

    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let iz_floor = (0.15 / res) as usize;
    let iz_body = ((pos[2] + 0.05) / res) as usize;
    for ix in 0..sx {
        for iy in 0..sy {
            set_bit(&mut sup, sx, sy, ix, iy, iz_floor);
            set_bit(&mut meas, sx, sy, ix, iy, iz_floor);
            // Raw inflated bit at body height (would block legacy non-layer check).
            set_bit(&mut inf, sx, sy, ix, iy, iz_body);
        }
    }
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };

    // Distant dynamic prediction: surface-layer turn_clear_horizon & pose_clear must pass.
    let far = LtScanPrediction {
        start_x: 1.8,
        start_y: 1.8,
        end_x: 1.8,
        end_y: 1.8,
        radius: 0.25,
        min_z: 0.1,
        max_z: 1.2,
    };
    let g_far = ScanGrid::from_parts(&cfg, Vec::new(), vec![far]).with_body_profile(profile);
    let v_far = g_far.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert!(v_far.pose_clear(pos, 0.0));
    assert!(v_far.turn_clear_horizon(pos, 0.0, 1.0, 1.0));

    // Closing prediction arrives at robot within 1.0 s -> turn_clear passes (t=0), horizon fails.
    let closing = LtScanPrediction {
        start_x: 0.0,
        start_y: 1.1,
        end_x: 0.0,
        end_y: 0.0,
        radius: 0.30,
        min_z: 0.1,
        max_z: 1.2,
    };
    let g_close =
        ScanGrid::from_parts(&cfg, Vec::new(), vec![closing]).with_body_profile(profile);
    let v_close = g_close.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert!(v_close.pose_clear(pos, 0.0));
    assert!(v_close.turn_clear(pos, 0.0, 1.0));
    assert!(!v_close.turn_clear_horizon(pos, 0.0, 1.0, 1.0));

    // Prediction already overlapping at t=0 -> both pose_clear and turn_clear fail.
    let hit_now = LtScanPrediction {
        start_x: 0.0,
        start_y: 0.0,
        end_x: 0.0,
        end_y: 0.0,
        radius: 0.30,
        min_z: 0.1,
        max_z: 1.2,
    };
    let g_hit =
        ScanGrid::from_parts(&cfg, Vec::new(), vec![hit_now]).with_body_profile(profile);
    let v_hit = g_hit.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert!(!v_hit.pose_clear(pos, 0.0));
    assert!(!v_hit.turn_clear(pos, 0.0, 0.5));

    // Unobserved floor (empty sup/kf) preserves Unobserved fallback; obstacle_bits blocks.
    let empty_sup = vec![0u8; bytes];
    let v_unobs = g_far.view(bits).with_surface_layers(&empty_sup, &obs, &kf);
    assert!(v_unobs.pose_clear(pos, 0.0));
    set_bit(&mut obs, sx, sy, 40, 40, iz_body);
    let v_obs = g_far.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert!(!v_obs.pose_clear(pos, 0.0));
}

// Regression (a): on a 35 deg stair climb, full_body_occupancy_3d keeps the upper torso
// anchored at `base_link` (`pos_g`, preserving real nose-front & overhead soffit clearance)
// while centering the lower leg box vertically above the feet without shoving it +12 cm
// forward into the next riser.
#[test]
fn slope_35deg_torso_alignment() {
    let (sx, sy, sz, res) = (100usize, 40usize, 60usize, 0.05_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.0, -0.20];
    cfg.aabb_max = [4.0, 1.0, 2.80];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let pitch = 35.0_f64.to_radians();
    let (sp, cp) = pitch.sin_cos();
    let slope = pitch.tan();
    for ix in 0..sx {
        let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
        let fz = (0.10 + (wx + 0.5) * slope).clamp(0.0, 2.2);
        let iz = grid.axes[2].index(fz).clamp(0, sz as i64 - 1) as usize;
        for iy in 4..36 {
            set_bit(&mut sup, sx, sy, ix, iy, iz);
        }
    }
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let x0 = 1.50;
    let floor0 = 0.10 + (x0 + 0.5) * slope;
    let base_pos = [x0, 0.0, floor0 + profile.support_height_m];
    let ex = [cp, 0.0, sp];
    let ez = [-sp, 0.0, cp];
    let cz_low = 0.5 * (-(profile.support_height_m - profile.wheel_ground_margin_m) - profile.upper_clearance_below_m);

    // 1. Lower-leg obstacle 60 cm ahead of the vertically centered leg box along `ex`
    // (8 cm past the 0.52 m lower front bumper, yet inside the old +12.2 cm forward-shifted
    // lower box) must CLEAR.
    let mut obs_ahead = vec![0u8; bytes];
    let p_ahead = [
        base_pos[0] + 0.60 * ex[0],
        0.0,
        base_pos[2] + cz_low + 0.60 * ex[2],
    ];
    set_bit(
        &mut obs_ahead,
        sx,
        sy,
        grid.axes[0].index(p_ahead[0]) as usize,
        grid.axes[1].index(p_ahead[1]) as usize,
        grid.axes[2].index(p_ahead[2]) as usize,
    );
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&obs_ahead, sx, sy, sz, &mut obs_cols);
    let v_ahead = grid
        .view(bits)
        .with_surface_layers(&sup, &obs_ahead, &kf)
        .with_surface_layer_cols(&[], &obs_cols);
    assert_eq!(
        v_ahead.full_body_occupancy_3d(base_pos, 0.0, pitch, 0.0),
        0,
        "lower obstacle 60 cm ahead along 35 deg ramp must clear without +12 cm forward shift"
    );

    // 2. Low soffit 3 cm inside the true vertical-standing roof (`base_pos + (up_top - 0.03)*ez`)
    // must BLOCK (never silently drop the roof by -7.9 cm on stairs).
    let mut obs_ceil = vec![0u8; bytes];
    let p_ceil = [
        base_pos[0] + (profile.upper_clearance_above_m - 0.03) * ez[0],
        0.0,
        base_pos[2] + (profile.upper_clearance_above_m - 0.03) * ez[2],
    ];
    set_bit(
        &mut obs_ceil,
        sx,
        sy,
        grid.axes[0].index(p_ceil[0]) as usize,
        grid.axes[1].index(p_ceil[1]) as usize,
        grid.axes[2].index(p_ceil[2]) as usize,
    );
    build_z_cols_u128(&obs_ceil, sx, sy, sz, &mut obs_cols);
    let v_ceil = grid
        .view(bits)
        .with_surface_layers(&sup, &obs_ceil, &kf)
        .with_surface_layer_cols(&[], &obs_cols);
    assert_eq!(
        v_ceil.full_body_occupancy_3d(base_pos, 0.0, pitch, 0.0),
        1,
        "low soffit inside vertical-standing upper roof must block"
    );

    // 3. Wall directly ahead of the torso nose (`base_pos + 0.42 * ex`) must BLOCK
    // (never silently shift the torso -25 cm backward away from a front wall).
    let mut obs_hit = vec![0u8; bytes];
    let p_hit = [
        base_pos[0] + 0.42 * ex[0] + 0.10 * ez[0],
        0.0,
        base_pos[2] + 0.42 * ex[2] + 0.10 * ez[2],
    ];
    set_bit(
        &mut obs_hit,
        sx,
        sy,
        grid.axes[0].index(p_hit[0]) as usize,
        grid.axes[1].index(p_hit[1]) as usize,
        grid.axes[2].index(p_hit[2]) as usize,
    );
    build_z_cols_u128(&obs_hit, sx, sy, sz, &mut obs_cols);
    let v_hit = grid
        .view(bits)
        .with_surface_layers(&sup, &obs_hit, &kf)
        .with_surface_layer_cols(&[], &obs_cols);
    assert_eq!(
        v_hit.full_body_occupancy_3d(base_pos, 0.0, pitch, 0.0),
        1,
        "front wall ahead of base_link torso on 35 deg stair must block"
    );
}

// Regression (b): 2 cm handrail hit_bounds clears 6 cm away from body edge, while
// 45 deg yaw XY bounds, Z half-voxel extent, Z OOB guard, and 14 cm curbs stay conservative.
#[test]
fn hit_bounds_handrail_clearance() {
    let (sx, sy, sz, res) = (64usize, 48usize, 32usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.56, -1.92, -0.64];
    cfg.aabb_max = [2.56, 1.92, 1.92];
    let profile = BodyProfile3d::default(); // upper_half_width = 0.31 m
    let grid_coarse =
        ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let fz = grid_coarse.axes[2].index(0.04) as usize;
    for iy in 2..46 {
        for ix in 2..62 {
            set_bit(&mut sup, sx, sy, ix, iy, fz);
        }
    }
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };

    // 2 cm stair handrail at y = 0.39 m (spans [0.38, 0.40]) inside coarse voxel y in [0.32, 0.40].
    // Robot at y = +0.02 has body edge at y = +0.33 m (6 cm away from rail, yet overlaps coarse voxel).
    let mut obs_rail = vec![0u8; bytes];
    let rx = grid_coarse.axes[0].index(0.04) as usize;
    let ry = grid_coarse.axes[1].index(0.36) as usize;
    let rz = grid_coarse.axes[2].index(0.52) as usize;
    set_bit(&mut obs_rail, sx, sy, rx, ry, rz);
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&obs_rail, sx, sy, sz, &mut obs_cols);

    let rail_aabb = LtNavAabb {
        center: LtNavVec3 { x: 0.04, y: 0.39, z: 0.52 },
        half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.02 },
    };
    let grid_hb = grid_coarse.clone().with_hit_bounds(Arc::new(
        NavTerrain::from_hit_bounds(&[rail_aabb], res).unwrap(),
    ));
    let pos_far = [0.0, 0.02, 0.04 + profile.support_height_m];
    // Coarse voxel without hit_bounds conservatively blocks; refined hit_bounds clears 6 cm away.
    assert_eq!(
        grid_coarse
            .view(bits)
            .with_surface_layers(&sup, &obs_rail, &kf)
            .with_surface_layer_cols(&[], &obs_cols)
            .full_body_occupancy_3d(pos_far, 0.0, 0.0, 0.0),
        1,
        "coarse 8 cm voxel overlapping body edge must block without hit_bounds"
    );
    for use_cols in [false, true] {
        let mut v = grid_hb.view(bits).with_surface_layers(&sup, &obs_rail, &kf);
        if use_cols {
            v = v.with_surface_layer_cols(&[], &obs_cols);
        }
        assert_eq!(
            v.full_body_occupancy_3d(pos_far, 0.0, 0.0, 0.0),
            0,
            "2 cm handrail 6 cm away must clear with hit_bounds (use_cols={use_cols})"
        );
        assert_eq!(
            v.full_body_occupancy_3d(pos_far, 0.0, 0.05, 0.0),
            0,
            "2 cm handrail 6 cm away must also clear in pitched SAT with hit_bounds"
        );
        // Moving robot edge to y = 0.385 m (overlapping [0.38, 0.40]) must block.
        let pos_touch = [0.0, 0.075, 0.04 + profile.support_height_m];
        assert_eq!(
            v.full_body_occupancy_3d(pos_touch, 0.0, 0.0, 0.0),
            1,
            "touching 2 cm handrail must still block with hit_bounds"
        );
    }

    // 45 deg yaw conservative XY SAT: coarse voxel center (-0.28, +0.20) has nearest corner
    // (-0.24, +0.16) 2.7 cm INSIDE the rotated torso (projected center dist 0.3394 m > old
    // 0.31 + 0.025 = 0.335 m, inside true 0.31 + 0.04*sqrt(2) = 0.3666 m), whereas (-0.28, +0.28)
    // stays genuinely outside.
    let yaw45 = std::f64::consts::FRAC_PI_4;
    let mut obs45 = vec![0u8; bytes];
    set_bit(
        &mut obs45,
        sx,
        sy,
        grid_coarse.axes[0].index(-0.28) as usize,
        grid_coarse.axes[1].index(0.20) as usize,
        rz,
    );
    build_z_cols_u128(&obs45, sx, sy, sz, &mut obs_cols);
    let v45 = grid_coarse
        .view(bits)
        .with_surface_layers(&sup, &obs45, &kf)
        .with_surface_layer_cols(&[], &obs_cols);
    assert_eq!(
        v45.full_body_occupancy_3d([0.0, 0.0, 0.04 + profile.support_height_m], yaw45, 0.0, 0.0),
        1,
        "45 deg yaw coarse voxel corner must not under-cover by -3.16 cm"
    );
    obs45.fill(0);
    set_bit(
        &mut obs45,
        sx,
        sy,
        grid_coarse.axes[0].index(-0.28) as usize,
        grid_coarse.axes[1].index(0.28) as usize,
        rz,
    );
    build_z_cols_u128(&obs45, sx, sy, sz, &mut obs_cols);
    let v45_out = grid_coarse
        .view(bits)
        .with_surface_layers(&sup, &obs45, &kf)
        .with_surface_layer_cols(&[], &obs_cols);
    assert_eq!(
        v45_out.full_body_occupancy_3d(
            [0.0, 0.0, 0.04 + profile.support_height_m],
            yaw45,
            0.0,
            0.0
        ),
        0,
        "45 deg yaw voxel genuinely outside rotated torso must stay clear"
    );

    // Explicit Z out-of-bounds guard: base_z near aabb_max[2] so upper box exits Z must return -1.
    let empty_obs = vec![0u8; bytes];
    let v_empty = grid_coarse.view(bits).with_surface_layers(&sup, &empty_obs, &kf);
    assert_eq!(
        v_empty.full_body_occupancy_3d([0.0, 0.0, 1.80], 0.0, 0.0, 0.0),
        -1,
        "upper box protruding past aabb_max[2] must return -1 (OOB)"
    );
    assert_eq!(
        v_empty.full_body_occupancy_3d([0.0, 0.0, -0.40], 0.0, 0.0, 0.0),
        -1,
        "lower box protruding below aabb_min[2] must return -1 (OOB)"
    );
}

// Regression (c): SupportSurfaceCache::is_valid_for must invalidate on aabb_min_z,
// resolution, or body_profile changes even when (size_x, size_y, size_z) stay identical.
#[test]
fn support_cache_invalidation() {
    let (sx, sy, sz, res) = (16usize, 16usize, 16usize, 0.08_f64);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-0.64, -0.64, -0.32];
    cfg.aabb_max = [0.64, 0.64, 0.96];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let sup_cols = vec![1u128 << 4; sx * sy];
    let obs_cols = vec![0u128; sx * sy];
    let kf = vec![0u8; (sx * sy * sz).div_ceil(8)];
    let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
    assert!(cache.is_valid_for(&grid));

    // 1. Shift aabb_min_z -> invalid.
    let mut cfg_z = cfg;
    cfg_z.aabb_min[2] += 0.08;
    cfg_z.aabb_max[2] += 0.08;
    let grid_z = ScanGrid::from_parts(&cfg_z, Vec::new(), Vec::new()).with_body_profile(profile);
    assert!(!cache.is_valid_for(&grid_z), "cache must invalidate on aabb_min_z change");

    // 2. Change resolution -> invalid.
    let mut cfg_res = cfg;
    cfg_res.resolution = 0.05;
    cfg_res.aabb_max = [
        cfg_res.aabb_min[0] + sx as f64 * 0.05,
        cfg_res.aabb_min[1] + sy as f64 * 0.05,
        cfg_res.aabb_min[2] + sz as f64 * 0.05,
    ];
    let grid_res =
        ScanGrid::from_parts(&cfg_res, Vec::new(), Vec::new()).with_body_profile(profile);
    assert!(!cache.is_valid_for(&grid_res), "cache must invalidate on resolution change");

    // 3. Change body_profile -> invalid.
    let mut prof2 = profile;
    prof2.max_step_height_m = 0.18;
    let grid_prof = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(prof2);
    assert!(!cache.is_valid_for(&grid_prof), "cache must invalidate on body_profile change");
}

// Regression (d): real cliff with 3 legs on ledge and 1 leg over void is REJECTED
// (both with downward drop-off kf -> Blocked and in -7 deg blind zone kf=0 -> Unobserved,
// never Supported), and 1-leg near_startup is also rejected.
#[test]
fn cliff_3legs_1void_rejected() {
    let (sx, sy, sz, res) = (64usize, 48usize, 32usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.56, -1.92, -1.28];
    cfg.aabb_max = [2.56, 1.92, 1.28];
    cfg.robot_pos = [0.0, 0.0, 0.04 + BodyProfile3d::default().support_height_m];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let fz = grid.axes[2].index(0.04) as usize;
    let base_z = 0.04 + profile.support_height_m;

    // Ledge supports FL, RL, RR while the front-right quadrant (x >= 0.24, y <= -0.08) is void.
    let mut sup = vec![0u8; bytes];
    let mut kf_drop = vec![0u8; bytes];
    let kf_blind = vec![0u8; bytes];
    for iy in 4..44 {
        let wy = cfg.aabb_min[1] + (iy as f64 + 0.5) * res;
        for ix in 4..60 {
            let wx = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            if wx >= 0.24 && wy <= -0.08 {
                for iz in (fz - 6)..=(fz - 4) {
                    set_bit(&mut kf_drop, sx, sy, ix, iy, iz);
                }
            } else {
                set_bit(&mut sup, sx, sy, ix, iy, fz);
            }
        }
    }
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let cache_blind = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf_blind);
    let cache_drop = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf_drop);

    let v_blind = grid
        .view(bits)
        .with_surface_layers(&sup, &obs, &kf_blind)
        .with_surface_layer_cols(&sup_cols, &obs_cols);
    let v_blind_c = v_blind.with_support_cache(&cache_blind);
    assert_eq!(
        v_blind.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Unobserved,
        "3 legs on ledge + 1 leg over blind-zone void must NOT claim Supported (exact)"
    );
    assert_eq!(
        v_blind_c.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Unobserved,
        "3 legs on ledge + 1 leg over blind-zone void must NOT claim Supported (cache)"
    );

    let v_drop = grid
        .view(bits)
        .with_surface_layers(&sup, &obs, &kf_drop)
        .with_surface_layer_cols(&sup_cols, &obs_cols);
    let v_drop_c = v_drop.with_support_cache(&cache_drop);
    assert_eq!(
        v_drop.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "3 legs on ledge + 1 leg over confirmed drop void must return Blocked (exact)"
    );
    assert_eq!(
        v_drop_c.query_4wheel_support_pitched([0.0, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Blocked,
        "3 legs on ledge + 1 leg over confirmed drop void must return Blocked (cache)"
    );

    // 1-leg near_startup check (within 0.18 m of robot_pos): only RL supported -> Unobserved.
    let mut sup_1leg = vec![0u8; bytes];
    let rl_x = grid.axes[0].index(-profile.wheelbase_half_m) as usize;
    let rl_y = grid.axes[1].index(profile.track_half_m) as usize;
    set_bit(&mut sup_1leg, sx, sy, rl_x, rl_y, fz);
    let v_1leg = grid.view(bits).with_surface_layers(&sup_1leg, &obs, &kf_blind);
    assert_eq!(
        v_1leg.query_4wheel_support_pitched([0.05, 0.0], 0.0, base_z, 0.0),
        SupportQuery::Unobserved,
        "1-leg support near startup must never claim Supported"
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

// Combined yaw/pitch/roll 3D SAT parity across cached cols, uncached cols, and raw bitmap,
// plus non-identity grid_from_planning transform and 180-deg inverted orientation check.
#[test]
fn rot_tilt_sat_parity() {
    let (sx, sy, sz, res) = (64usize, 64usize, 48usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.56, -2.56, -0.96];
    cfg.aabb_max = [2.56, 2.56, 2.88];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let sup = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let base_pos = [0.0, 0.0, 0.80];

    // 1. Combined yaw + pitch + roll (positive and negative) 3-way parity.
    for &(yaw, pitch, roll) in &[(0.65_f64, 0.52_f64, 0.30_f64), (-0.80, -0.45, -0.25)] {
        let (syaw, cyaw) = yaw.sin_cos();
        let (sp, cp) = pitch.sin_cos();
        let (sr, cr) = roll.sin_cos();
        let ex = [cp * cyaw, cp * syaw, sp];
        let ey = [-sp * sr * cyaw - cr * syaw, -sp * sr * syaw + cr * cyaw, cp * sr];
        let ez = [-sp * cr * cyaw + sr * syaw, -sp * cr * syaw - sr * cyaw, cp * cr];
        let torso = base_pos;
        let p_in = [
            torso[0] + 0.44 * ex[0] + 0.27 * ey[0] + 0.30 * ez[0],
            torso[1] + 0.44 * ex[1] + 0.27 * ey[1] + 0.30 * ez[1],
            torso[2] + 0.44 * ex[2] + 0.27 * ey[2] + 0.30 * ez[2],
        ];
        let p_out = [
            torso[0] + 0.62 * ex[0] + 0.45 * ey[0] + 0.48 * ez[0],
            torso[1] + 0.62 * ex[1] + 0.45 * ey[1] + 0.48 * ez[1],
            torso[2] + 0.62 * ex[2] + 0.45 * ey[2] + 0.48 * ez[2],
        ];
        for (pt, expected, tag) in [(p_in, 1, "tilted corner hit"), (p_out, 0, "tilted corner clear")] {
            let mut obs = vec![0u8; bytes];
            set_bit(
                &mut obs,
                sx,
                sy,
                grid.axes[0].index(pt[0]) as usize,
                grid.axes[1].index(pt[1]) as usize,
                grid.axes[2].index(pt[2]) as usize,
            );
            let mut obs_cols = Vec::new();
            let sup_cols = vec![0u128; sx * sy];
            build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
            let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
            let v_raw = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
            let v_cols = v_raw.with_surface_layer_cols(&sup_cols, &obs_cols);
            let v_cache = v_cols.with_support_cache(&cache);
            assert_eq!(v_raw.full_body_occupancy_3d(base_pos, yaw, pitch, roll), expected, "{tag} (raw)");
            assert_eq!(v_cols.full_body_occupancy_3d(base_pos, yaw, pitch, roll), expected, "{tag} (cols)");
            assert_eq!(v_cache.full_body_occupancy_3d(base_pos, yaw, pitch, roll), expected, "{tag} (cache)");
        }
    }

    // 2. Non-identity grid_from_planning transform (+90 deg yaw + translation).
    let mut cfg_rot = cfg;
    cfg_rot.grid_from_planning_translation = [0.20, -0.30, 0.10];
    cfg_rot.grid_from_planning_yaw = std::f64::consts::FRAC_PI_2;
    cfg_rot.grid_from_planning_cos = 0.0;
    cfg_rot.grid_from_planning_sin = 1.0;
    let grid_rot = ScanGrid::from_parts(&cfg_rot, Vec::new(), Vec::new()).with_body_profile(profile);
    let mut obs_rot = vec![0u8; bytes];
    // Planning [0, 0, 0.50], yaw = 0 -> grid [0.20, -0.30, 0.60], facing +Y.
    // Voxel at grid [0.20, +0.10, 0.72] sits 40 cm ahead along +Y (inside front nose).
    set_bit(
        &mut obs_rot,
        sx,
        sy,
        grid_rot.axes[0].index(0.20) as usize,
        grid_rot.axes[1].index(0.10) as usize,
        grid_rot.axes[2].index(0.72) as usize,
    );
    let v_rot = grid_rot.view(bits).with_surface_layers(&sup, &obs_rot, &kf);
    assert_eq!(v_rot.full_body_occupancy_3d([0.0, 0.0, 0.50], 0.0, 0.0, 0.0), 1);
    obs_rot.fill(0);
    // Voxel at grid [0.64, -0.30, 0.72] sits 44 cm to +X (lateral > 31 cm half-width -> clear).
    set_bit(
        &mut obs_rot,
        sx,
        sy,
        grid_rot.axes[0].index(0.64) as usize,
        grid_rot.axes[1].index(-0.30) as usize,
        grid_rot.axes[2].index(0.72) as usize,
    );
    let v_rot_clear = grid_rot.view(bits).with_surface_layers(&sup, &obs_rot, &kf);
    assert_eq!(v_rot_clear.full_body_occupancy_3d([0.0, 0.0, 0.50], 0.0, 0.0, 0.0), 0);

    // 3. 180-deg inverted orientation (sp=0, cp=-1) must NOT take upright fast path.
    // With `torso_g = pos_g`, upright `up_obb` spans `[base_z, base_z + 0.35]` whereas
    // inverted `cp=-1` flips `up_obb` to `[base_z - 0.35, base_z]`.
    let mut obs_inv = vec![0u8; bytes];
    let z_inv = base_pos[2] + 0.20;
    set_bit(
        &mut obs_inv,
        sx,
        sy,
        grid.axes[0].index(0.0) as usize,
        grid.axes[1].index(0.0) as usize,
        grid.axes[2].index(z_inv) as usize,
    );
    let mut obs_cols = Vec::new();
    let sup_cols = vec![0u128; sx * sy];
    build_z_cols_u128(&obs_inv, sx, sy, sz, &mut obs_cols);
    let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
    let v_inv = grid
        .view(bits)
        .with_surface_layers(&sup, &obs_inv, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols)
        .with_support_cache(&cache);
    assert_eq!(v_inv.full_body_occupancy_3d_sc(base_pos, 1.0, 0.0, 0.0, 1.0, 0.0, 1.0), 1);
    assert_eq!(
        v_inv.full_body_occupancy_3d_sc(base_pos, 1.0, 0.0, 0.0, -1.0, 0.0, 1.0),
        0,
        "inverted cp=-1 pose must flip up_obb downward instead of taking upright fast path"
    );
}

// Contact-boundary verification: exact X/Z faces, 10 cm low curb on 8 cm grid, 4x4 block &
// 64-bit Z word boundaries, and hit_bounds exact inclusive lower face.
#[test]
fn contact_boundary_precision() {
    let (sx, sy, sz, res) = (48usize, 48usize, 80usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.92, -1.92, -0.64];
    cfg.aabb_max = [1.92, 1.92, 5.76];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let sup = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let sup_cols = vec![0u128; sx * sy];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };

    // 1. Exact X face contact: voxel [0.64, 0.72] vs lower front bumper (hl = 0.52).
    let mut obs = vec![0u8; bytes];
    let ox = grid.axes[0].index(0.68) as usize;
    let oy = grid.axes[1].index(0.0) as usize;
    let oz = grid.axes[2].index(0.32) as usize;
    set_bit(&mut obs, sx, sy, ox, oy, oz);
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
    let v = grid
        .view(bits)
        .with_surface_layers(&sup, &obs, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols)
        .with_support_cache(&cache);
    assert_eq!(v.full_body_occupancy_3d([0.12, 0.0, 0.50], 0.0, 0.0, 0.0), 1, "exact X face contact");
    assert_eq!(v.full_body_occupancy_3d([0.12 - 1e-4, 0.0, 0.50], 0.0, 0.0, 0.0), 0, "0.1 mm X clearance");

    // 2. Exact Z top face contact: voxel [0.96, 1.04] vs upper top (base_z + 0.35).
    obs.fill(0);
    let oz_top = grid.axes[2].index(1.00) as usize;
    set_bit(&mut obs, sx, sy, grid.axes[0].index(0.0) as usize, oy, oz_top);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let cache_z = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
    let vz = grid
        .view(bits)
        .with_surface_layers(&sup, &obs, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols)
        .with_support_cache(&cache_z);
    assert_eq!(vz.full_body_occupancy_3d([0.0, 0.0, 0.61], 0.0, 0.0, 0.0), 1, "exact Z face contact");
    assert_eq!(vz.full_body_occupancy_3d([0.0, 0.0, 0.61 - 1e-4], 0.0, 0.0, 0.0), 0, "0.1 mm Z clearance");

    // 3. Low curb at z in [0.08, 0.16] on 8 cm grid (floor z = 0.04, low_bot = 0.10) must block.
    obs.fill(0);
    set_bit(&mut obs, sx, sy, grid.axes[0].index(0.30) as usize, oy, grid.axes[2].index(0.12) as usize);
    let v_curb = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(
        v_curb.full_body_occupancy_3d([0.0, 0.0, 0.04 + profile.support_height_m], 0.0, 0.0, 0.0),
        1,
        "low curb above wheel_ground_margin must not slip under lower box on 8 cm grid"
    );

    // 4. 4x4 obs_block4_z tile boundary (ix=4, iy=4) + 64-bit Z word boundary (iz=64).
    obs.fill(0);
    let (bx_ix, bx_iy, bx_iz) = (28usize, 28usize, 64usize);
    set_bit(&mut obs, sx, sy, bx_ix, bx_iy, bx_iz);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let cache64 = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
    let v64 = grid
        .view(bits)
        .with_surface_layers(&sup, &obs, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols)
        .with_support_cache(&cache64);
    let pt64 = [
        cfg.aabb_min[0] + (bx_ix as f64 + 0.5) * res,
        cfg.aabb_min[1] + (bx_iy as f64 + 0.5) * res,
        cfg.aabb_min[2] + (bx_iz as f64 + 0.5) * res,
    ];
    assert_eq!(v64.full_body_occupancy_3d(pt64, 0.0, 0.0, 0.0), 1, "iz=64 across u64/u128 boundary");

    // 5. hit_bounds exact inclusive lower face x = 0.64 inside voxel [0.64, 0.72].
    obs.fill(0);
    set_bit(&mut obs, sx, sy, ox, oy, oz);
    let hb_face = LtNavAabb {
        center: LtNavVec3 { x: 0.64, y: 0.04, z: 0.32 },
        half_size: LtNavVec3 { x: 0.002, y: 0.002, z: 0.002 },
    };
    let grid_hb = grid.clone().with_hit_bounds(Arc::new(NavTerrain::from_hit_bounds(&[hb_face], res).unwrap()));
    let v_hb = grid_hb.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(v_hb.full_body_occupancy_3d([0.12, 0.0, 0.50], 0.0, 0.0, 0.0), 1, "hit_bounds inclusive lower face");
    assert_eq!(v_hb.full_body_occupancy_3d([0.10, 0.0, 0.50], 0.0, 0.0, 0.0), 0, "clear before hit_bounds face");
}

// Degenerate geometry safety: zero-thickness hit_bounds, NaN/Inf inputs (including fast-path
// cp=NaN), zero-height upper profile, and sz > 128 raw bitmap fallback.
#[test]
fn degenerate_geom_safety() {
    let (sx, sy, sz, res) = (40usize, 40usize, 32usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.60, -1.60, -0.64];
    cfg.aabb_max = [1.60, 1.60, 1.92];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let sup = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let sup_cols = vec![0u128; sx * sy];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };

    // 1. Zero-thickness point hit_bounds (half_size == 0).
    let mut obs = vec![0u8; bytes];
    let (ox, oy, oz) = (
        grid.axes[0].index(0.52) as usize,
        grid.axes[1].index(0.04) as usize,
        grid.axes[2].index(0.44) as usize,
    );
    set_bit(&mut obs, sx, sy, ox, oy, oz);
    let pt_hit = LtNavAabb {
        center: LtNavVec3 { x: 0.55, y: 0.04, z: 0.44 },
        half_size: LtNavVec3 { x: 0.0, y: 0.0, z: 0.0 },
    };
    let grid_pt = grid.clone().with_hit_bounds(Arc::new(NavTerrain::from_hit_bounds(&[pt_hit], res).unwrap()));
    let v_pt = grid_pt.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(v_pt.full_body_occupancy_3d([0.0, 0.0, 0.50], 0.0, 0.0, 0.0), 0, "point hit 3 cm ahead clears");
    assert_eq!(v_pt.full_body_occupancy_3d([0.04, 0.0, 0.50], 0.0, 0.0, 0.0), 1, "point hit inside box blocks");
    assert_eq!(v_pt.full_body_occupancy_3d([0.04, 0.0, 0.50], 0.0, 0.08, 0.05), 0, "tilted nose lifts clear of 0.55 point");
    assert_eq!(v_pt.full_body_occupancy_3d([0.08, 0.0, 0.50], 0.0, 0.08, 0.05), 1, "point hit inside tilted box blocks");

    // 2. Non-finite inputs must fail closed (-1), including fast-path cp=NaN.
    let obs_empty = vec![0u8; bytes];
    let obs_cols = vec![0u128; sx * sy];
    let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
    let vc = grid
        .view(bits)
        .with_surface_layers(&sup, &obs_empty, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols)
        .with_support_cache(&cache);
    assert_eq!(vc.full_body_occupancy_3d([f64::NAN, 0.0, 0.50], 0.0, 0.0, 0.0), -1);
    assert_eq!(vc.full_body_occupancy_3d([0.0, 0.0, f64::INFINITY], 0.0, 0.0, 0.0), -1);
    assert_eq!(vc.full_body_occupancy_3d([0.0, 0.0, 0.50], f64::NAN, 0.0, 0.0), -1);
    assert_eq!(vc.full_body_occupancy_3d_sc([0.0, 0.0, 0.50], 1.0, 0.0, 0.0, f64::NAN, 0.0, 1.0), -1);
    assert_eq!(vc.full_body_occupancy_3d_sc([0.0, 0.0, 0.50], 1.0, 0.0, 0.0, 1.0, 0.0, f64::INFINITY), -1);

    // 3. Degenerate zero-height upper box: lower box still detects collisions & OOB.
    let mut prof_no_up = profile;
    prof_no_up.upper_clearance_below_m = 0.0;
    prof_no_up.upper_clearance_above_m = 0.0;
    let g_noup = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(prof_no_up);
    let v_noup = g_noup.view(bits).with_surface_layers(&sup, &obs, &kf);
    assert_eq!(v_noup.full_body_occupancy_3d([0.04, 0.0, 0.50], 0.0, 0.0, 0.0), 1);
    assert_eq!(v_noup.full_body_occupancy_3d([0.0, 0.0, -0.50], 0.0, 0.0, 0.0), -1);

    // 4. Tall grid sz = 140 (> 128) forces raw Z-major bitmap fallback with hit_bounds.
    let (sx2, sy2, sz2) = (32usize, 32usize, 140usize);
    let bytes2 = (sx2 * sy2 * sz2).div_ceil(8);
    let mut cfg2 = make_cfg(sx2 as i32, sy2 as i32, sz2 as i32, res);
    cfg2.aabb_min = [-1.28, -1.28, -0.64];
    cfg2.aabb_max = [1.28, 1.28, -0.64 + sz2 as f64 * res];
    let mut obs2 = vec![0u8; bytes2];
    let sup2 = vec![0u8; bytes2];
    let kf2 = vec![0u8; bytes2];
    let inf2 = vec![0u8; bytes2];
    let meas2 = vec![0u8; bytes2];
    let bits2 = ScanBitmaps { inflated: &inf2, measured: &meas2 };
    let g2_base = ScanGrid::from_parts(&cfg2, Vec::new(), Vec::new()).with_body_profile(profile);
    let iz_hi = 130usize;
    let z_hi = cfg2.aabb_min[2] + (iz_hi as f64 + 0.5) * res;
    set_bit(&mut obs2, sx2, sy2, g2_base.axes[0].index(0.52) as usize, g2_base.axes[1].index(0.04) as usize, iz_hi);
    let hb2 = LtNavAabb {
        center: LtNavVec3 { x: 0.55, y: 0.04, z: z_hi },
        half_size: LtNavVec3 { x: 0.005, y: 0.005, z: 0.01 },
    };
    let g2 = g2_base.with_hit_bounds(Arc::new(NavTerrain::from_hit_bounds(&[hb2], res).unwrap()));
    let v2 = g2.view(bits2).with_surface_layers(&sup2, &obs2, &kf2);
    assert_eq!(v2.full_body_occupancy_3d([0.04, 0.0, z_hi], 0.0, 0.0, 0.0), 0, "sz>128 hit_bounds clear");
    assert_eq!(v2.full_body_occupancy_3d([0.08, 0.0, z_hi], 0.0, 0.0, 0.0), 1, "sz>128 hit_bounds hit");
}

// Unknown occupancy & partial-OOB safety: unobserved hit_bounds voxels remain conservatively
// blocked, partial OOB still catches in-bounds obstacles (1 beats -1), and Blocked->Unobserved
// braking transitions hard-stop.
#[test]
fn unknown_occ_and_partial_oob() {
    let (sx, sy, sz, res) = (48usize, 40usize, 32usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.92, -1.60, -0.64];
    cfg.aabb_max = [1.92, 1.60, 1.92];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let sup = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };

    // 1. Obstacle voxel without any hit_bounds sample (e.g. synthetic glass barrier) -> blocked (1).
    let mut obs = vec![0u8; bytes];
    set_bit(
        &mut obs,
        sx,
        sy,
        grid.axes[0].index(0.20) as usize,
        grid.axes[1].index(0.0) as usize,
        grid.axes[2].index(0.50) as usize,
    );
    let unrelated = LtNavAabb {
        center: LtNavVec3 { x: -1.20, y: -1.20, z: 0.50 },
        half_size: LtNavVec3 { x: 0.01, y: 0.01, z: 0.01 },
    };
    let g_unobs_hb = grid.clone().with_hit_bounds(Arc::new(NavTerrain::from_hit_bounds(&[unrelated], res).unwrap()));
    let g_empty_hb = grid.clone().with_hit_bounds(Arc::new(NavTerrain::from_hit_bounds(&[], res).unwrap()));
    for g_test in [&g_unobs_hb, &g_empty_hb] {
        let v = g_test.view(bits).with_surface_layers(&sup, &obs, &kf);
        assert_eq!(v.full_body_occupancy_3d([0.0, 0.0, 0.50], 0.0, 0.0, 0.0), 1, "unobserved hit_bounds must stay blocked");
        assert_eq!(v.full_body_occupancy_3d([0.0, 0.0, 0.50], 0.0, 0.15, 0.0), 1, "unobserved hit_bounds pitched must stay blocked");
    }

    // 2. Partial OOB (upper box pokes 5 cm above aabb_max[2] = 1.92 at base_z = 1.62):
    // empty grid returns -1, but an in-bounds obstacle hitting the upper box MUST return 1.
    let obs_empty = vec![0u8; bytes];
    let v_oob_empty = grid.view(bits).with_surface_layers(&sup, &obs_empty, &kf);
    assert_eq!(v_oob_empty.full_body_occupancy_3d([0.0, 0.0, 1.62], 0.0, 0.0, 0.0), -1);
    let mut obs_up_in = vec![0u8; bytes];
    set_bit(
        &mut obs_up_in,
        sx,
        sy,
        grid.axes[0].index(0.0) as usize,
        grid.axes[1].index(0.0) as usize,
        grid.axes[2].index(1.80) as usize,
    );
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&obs_up_in, sx, sy, sz, &mut obs_cols);
    let v_oob_hit = grid
        .view(bits)
        .with_surface_layers(&sup, &obs_up_in, &kf)
        .with_surface_layer_cols(&[], &obs_cols);
    assert_eq!(
        v_oob_hit.full_body_occupancy_3d([0.0, 0.0, 1.62], 0.0, 0.0, 0.0),
        1,
        "partial up_oob must still catch in-bounds upper obstacle (1 beats -1)"
    );
    // Same for partial low_oob protruding past aabb_max[0] = 1.92 at x = 1.45 (front = 1.97).
    assert_eq!(v_oob_empty.full_body_occupancy_3d([1.45, 0.0, 0.50], 0.0, 0.0, 0.0), -1);
    let mut obs_low_in = vec![0u8; bytes];
    set_bit(
        &mut obs_low_in,
        sx,
        sy,
        grid.axes[0].index(1.20) as usize,
        grid.axes[1].index(0.0) as usize,
        grid.axes[2].index(0.30) as usize,
    );
    let v_low_oob_hit = grid.view(bits).with_surface_layers(&sup, &obs_low_in, &kf);
    assert_eq!(
        v_low_oob_hit.full_body_occupancy_3d([1.45, 0.0, 0.50], 0.0, 0.0, 0.0),
        1,
        "partial low_oob must still catch in-bounds lower obstacle (1 beats -1)"
    );

    // 3. Braking transition Supported -> 1-voxel Blocked edge -> Unobserved blind-zone void
    // must hard-brake (never bridge a cliff into unknown space).
    let fz = grid.axes[2].index(0.04) as usize;
    let edge_x = grid.axes[0].index(0.52) as usize;
    let mut sup_ledge = vec![0u8; bytes];
    let mut kf_edge = vec![0u8; bytes];
    for iy in 4..36 {
        for ix in 4..edge_x {
            set_bit(&mut sup_ledge, sx, sy, ix, iy, fz);
        }
        // Only the 1-voxel cliff rim has kf drop-off; beyond edge_x is blind-zone Unobserved.
        for iz in (fz - 5)..=(fz - 4) {
            set_bit(&mut kf_edge, sx, sy, edge_x, iy, iz);
        }
    }
    let v_blind_cliff = grid.view(bits).with_surface_layers(&sup_ledge, &obs_empty, &kf_edge);
    assert_eq!(
        v_blind_cliff.braking_occupancy_full_body(
            [0.0, 0.0, 0.04 + profile.support_height_m],
            0.0,
            0.0,
            profile.support_height_m,
            0.6,
            0.0,
            0.0,
            0.15,
            1.0,
            2.0,
        ),
        1,
        "Blocked->Unobserved blind-zone cliff must strictly hard-brake"
    );
}

// Surface-layer escape_clear_supported passes 2F slabs over 1F (with rear shadow) and
// 25 cm stairs while vetoing upper-deck edge drops; estimate_forward_pitch prefers
// classified tread_ahead over raw bits.measured STEP_MAX_DZ=0.22 preemption.
#[test]
fn escape_multifloor_and_25cm_pitch() {
    let (sx, sy, sz, res) = (80usize, 48usize, 48usize, 0.05_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.0, -1.2, 0.0];
    cfg.aabb_max = [2.0, 1.2, 2.4];
    let profile = BodyProfile3d {
        support_height_m: 0.35,
        wheelbase_half_m: 0.25,
        track_half_m: 0.14,
        max_step_height_m: 0.25,
        ..BodyProfile3d::default()
    };
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];

    // 1F at z = 0.075 (iz = 1) everywhere; 2F slab at z = 1.475 (iz = 29) for x in [-1.4, 0.4]
    // with a short rear shadow gap in (-0.30, -0.05) and room air underneath (below slab core).
    let iz_1f = 1usize;
    let iz_2f = 29usize;
    for iy in 4..44 {
        for ix in 4..76 {
            let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            set_bit(&mut meas, sx, sy, ix, iy, iz_1f);
            set_bit(&mut sup, sx, sy, ix, iy, iz_1f);
            if (-1.40..=0.40).contains(&x) && !(-0.30..-0.05).contains(&x) {
                set_bit(&mut meas, sx, sy, ix, iy, iz_2f);
                set_bit(&mut sup, sx, sy, ix, iy, iz_2f);
            }
            if (-1.40..=0.40).contains(&x) {
                for iz in (iz_2f - 10)..(iz_2f - 1) {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
    }
    // Deck edge drop-off air at x > 0.40 piercing iz_2f.
    for iy in 4..44 {
        for ix in 4..76 {
            let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            if x > 0.40 {
                for iz in (iz_2f - 6)..=(iz_2f + 2) {
                    set_bit(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
    }
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    let p2f = [0.0, 0.0, 1.475 + profile.support_height_m];
    assert!(
        view.escape_clear_supported(p2f, 0.0, [-0.30, 0.0, p2f[2]], profile.support_height_m),
        "2F slab over 1F with short rear shadow must not be falsely vetoed as a cliff"
    );
    assert!(
        !view.escape_clear_supported(p2f, 0.0, [0.40, 0.0, p2f[2]], profile.support_height_m),
        "stepping off 2F slab edge must remain vetoed"
    );

    // 25 cm stair step (iz = 4 -> 9 -> 14, +0.25 m per step > SURFACE_MAX_DZ_M=0.23):
    // lower raw clutter in `meas` (that yields negative raw pitch) must not preempt
    // classified rising `tread_ahead`.
    let mut meas_st = vec![0u8; bytes];
    let mut sup_st = vec![0u8; bytes];
    let kf_st = vec![0u8; bytes];
    for iy in 6..42 {
        for ix in 4..76 {
            let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let iz_s = if x < 0.25 {
                4
            } else if x < 0.65 {
                9
            } else {
                14
            };
            set_bit(&mut sup_st, sx, sy, ix, iy, iz_s);
            let iz_m = if x < 0.25 {
                4
            } else if x < 0.65 {
                2
            } else {
                1
            };
            set_bit(&mut meas_st, sx, sy, ix, iy, iz_m);
        }
    }
    let bits_st = ScanBitmaps { inflated: &inf, measured: &meas_st };
    let v_st = grid.view(bits_st).with_surface_layers(&sup_st, &obs, &kf_st);
    let p_st = [0.0, 0.0, 0.225 + profile.support_height_m];
    assert!(
        grid.estimate_forward_pitch(bits_st, p_st, 0.0, profile.support_height_m) < -0.08,
        "raw probe fixture should produce negative pitch that previously preempted tread_ahead"
    );
    assert!(
        v_st.escape_clear_supported(p_st, 0.0, [0.35, 0.0, p_st[2]], profile.support_height_m),
        "25 cm stair escape must succeed without 0.23 m follow_surface_endpoint cap"
    );
    let pitch = v_st.estimate_forward_pitch(p_st, 0.0, profile.support_height_m);
    assert!(
        pitch > 0.25,
        "surface-layer estimate_forward_pitch must prefer classified +25 cm tread_ahead, got {pitch:.3}"
    );
}

// Elevated 35 deg switchback stair over sub-stair air compares each observed wheel
// against its own pitched wheel_ref_z instead of the dropped wheel's wheel_ref_z.
#[test]
fn elevated_stair_pitched_slab() {
    let (sx, sy, sz, res) = (64usize, 48usize, 48usize, 0.08_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.56, -1.92, -0.80];
    cfg.aabb_max = [2.56, 1.92, 3.04];
    let profile = BodyProfile3d::default();
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };

    let pitch = 35.0_f64.to_radians();
    let tan_p = pitch.tan();
    let ref_floor_z = 1.40_f64;
    let wb_xy = profile.wheelbase_half_m * pitch.cos();
    let fl_x = grid.axes[0].index(wb_xy) as usize;
    let fl_y = grid.axes[1].index(profile.track_half_m) as usize;

    let mut sup = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    for iy in 4..44 {
        for ix in 4..60 {
            let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            let z = ref_floor_z + x * tan_p;
            let iz = grid.axes[2].index(z);
            if iz >= 6 && (iz as usize) + 2 < sz {
                let iz_u = iz as usize;
                // Open sub-stair room air below the elevated switchback stair.
                for kz in (iz_u - 6)..=(iz_u - 4) {
                    set_bit(&mut kf, sx, sy, ix, iy, kz);
                }
                // 1-cell tread shadow directly at FL wheel center (recovered from 3x3 patch).
                if ix != fl_x || iy != fl_y {
                    set_bit(&mut sup, sx, sy, ix, iy, iz_u);
                }
            }
        }
    }
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let cache = SupportSurfaceCache::build(&grid, &sup_cols, &obs_cols, &kf);
    let v_exact = grid
        .view(bits)
        .with_surface_layers(&sup, &obs, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols);
    let v_cache = v_exact.with_support_cache(&cache);
    let ref_base_z = ref_floor_z + profile.support_height_m;
    assert!(
        matches!(
            v_exact.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, pitch),
            SupportQuery::Supported(_)
        ),
        "35 deg elevated stair over sub-stair air must stay Supported (exact)"
    );
    assert!(
        matches!(
            v_cache.query_4wheel_support_pitched([0.0, 0.0], 0.0, ref_base_z, pitch),
            SupportQuery::Supported(_)
        ),
        "35 deg elevated stair over sub-stair air must stay Supported (cache)"
    );
}

// Dense bridge probes detect a narrow observed floor strip beyond a near-torso shadow
// while still vetoing an actual unobserved drop with no floor beyond the target.
#[test]
fn escape_bridge_dense_floor_strip() {
    let (sx, sy, sz, res) = (80usize, 48usize, 32usize, 0.05_f64);
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-2.0, -1.2, 0.0];
    cfg.aabb_max = [2.0, 1.2, 1.6];
    let profile = BodyProfile3d {
        support_height_m: 0.35,
        wheelbase_half_m: 0.25,
        track_half_m: 0.14,
        max_step_height_m: 0.25,
        ..BodyProfile3d::default()
    };
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
    let inf = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let iz_f = 2usize; // z = 0.125
    // Floor under front wheels at x in [0.15, 0.35] so start_has_floor is true,
    // and a narrow observed floor strip at x = -0.725 (caught by d = dist + 0.36 = 0.71,
    // missed by the previous sparse probes at 0.47, 0.65, 0.85).
    for iy in 6..42 {
        for ix in 4..76 {
            let x = cfg.aabb_min[0] + (ix as f64 + 0.5) * res;
            if (0.15..=0.35).contains(&x) || (-0.75..=-0.70).contains(&x) {
                set_bit(&mut meas, sx, sy, ix, iy, iz_f);
                set_bit(&mut sup, sx, sy, ix, iy, iz_f);
            }
        }
    }
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let view = grid.view(bits).with_surface_layers(&sup, &obs, &kf);
    let pos = [0.0, 0.0, 0.125 + profile.support_height_m];
    assert!(
        view.escape_clear_supported(pos, 0.0, [-0.35, 0.0, pos[2]], profile.support_height_m),
        "dense bridge probe must detect observed floor strip at x=-0.725"
    );
    assert!(
        !view.escape_clear_supported(pos, 0.0, [0.35, 0.0, pos[2]], profile.support_height_m),
        "true unobserved drop with no floor beyond +0.35 must stay vetoed"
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

// Verify ObbColFilter scanline X-range and analytic Z-mask never miss any voxel
// intersecting the 3D OBB under exact 15-axis SAT across yaw/pitch/roll poses.
#[test]
fn obb_col_filter_parity() {
    let res = 0.08_f64;
    let half_res = 0.5 * res;
    let inv_res = 1.0 / res;
    let aabb_min = [-0.80_f64, -0.80, -0.80];
    let n = 20usize;
    let hv = [half_res; 3];
    let half = [0.50_f64, 0.30, 0.22];

    for yaw_deg in [0.0_f64, 23.0, 45.0, 77.0, 125.0, -142.0] {
        let (sy, cy) = yaw_deg.to_radians().sin_cos();
        for pitch_deg in [-32.0_f64, 0.0, 18.0, 35.0] {
            let (sp, cp) = pitch_deg.to_radians().sin_cos();
            for roll_deg in [-18.0_f64, 0.0, 15.0] {
                let (sr, cr) = roll_deg.to_radians().sin_cos();
                let ex = [cy * cp, sy * cp, -sp];
                let ey = [cy * sp * sr - sy * cr, sy * sp * sr + cy * cr, cp * sr];
                let ez = [cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr];
                let obb = Obb3d::new([0.03, -0.02, 0.05], half, ex, ey, ez);
                let flt = ObbColFilter::new(&obb, half_res);
                for iy in 0..n {
                    let cy_v = aabb_min[1] + (iy as f64 + 0.5) * res;
                    let span = flt.row_ix_range(cy_v, aabb_min[0], inv_res, 0, n - 1);
                    for ix in 0..n {
                        let cx_v = aabb_min[0] + (ix as f64 + 0.5) * res;
                        let in_span = span.is_some_and(|(x0, x1)| ix >= x0 && ix <= x1);
                        let zmask = if in_span {
                            flt.col_z_mask(cx_v, cy_v, aabb_min[2], inv_res, 0, n - 1)
                        } else {
                            0
                        };
                        for iz in 0..n {
                            let cz_v = aabb_min[2] + (iz as f64 + 0.5) * res;
                            if obb.intersects_aabb([cx_v, cy_v, cz_v], hv) {
                                assert!(
                                    in_span && (zmask & (1u128 << iz)) != 0,
                                    "ObbColFilter missed SAT hit at ({ix},{iy},{iz}) for yaw={yaw_deg} pitch={pitch_deg} roll={roll_deg} span={span:?} zmask={zmask:#x}"
                                );
                            }
                        }
                    }
                }
            }
        }
    }
}
