use super::geometry::*;
use super::*;

fn make_wheel(spin: f64, tilt: f64) -> LtNavBodyPart {
    let co = spin.cos();
    let si = spin.sin();
    let ct = tilt.cos();
    let st = tilt.sin();
    LtNavBodyPart {
        center: LtNavVec3 {
            x: 0.0,
            y: 0.0,
            z: 0.10,
        },
        rotation: [
            co,
            -si,
            0.0,
            st * si,
            st * co,
            ct,
            -ct * si,
            -ct * co,
            st,
        ],
        half_size: LtNavVec3 {
            x: 0.10,
            y: 0.10,
            z: 0.025,
        },
        radius_m: 0.10,
        half_length_m: 0.025,
        shape: LT_NAV_SHAPE_CYLINDER,
        support_contact: 1,
    }
}

// Wheel bounds ignore spin; the round cylinder leaves its box corner empty.
#[test]
fn wheel_spin() {
    let pose = LtNavPose {
        position: LtNavVec3 {
            x: 1.0,
            y: 2.0,
            z: 3.0,
        },
        yaw: 0.63,
    };
    let reference = part_bounds(&make_wheel(0.0, 0.0), &pose, 0.0, 0.0);
    for &spin in &[0.0, 0.25, PI / 4.0, PI / 2.0, 2.1] {
        let p = make_wheel(spin, 0.0);
        let b = part_bounds(&p, &pose, 0.0, 0.0);
        assert!((b.half_size.x - reference.half_size.x).abs() < 1e-12);
        assert!((b.half_size.y - reference.half_size.y).abs() < 1e-12);
        assert!((b.half_size.z - reference.half_size.z).abs() < 1e-12);
        assert!((primitive_lowest_z(&p, &pose) - 3.0).abs() < 1e-12);
        let empty_corner = LtNavAabb {
            center: LtNavVec3 {
                x: 0.085,
                y: 0.0,
                z: 0.015,
            },
            half_size: LtNavVec3 {
                x: 0.005,
                y: 0.01,
                z: 0.005,
            },
        };
        assert!(!intersects_part(&p, &LtNavPose::default(), &empty_corner, 0.0, 0.0));
        let rim = LtNavAabb {
            center: LtNavVec3 {
                x: 0.10,
                y: 0.0,
                z: 0.10,
            },
            half_size: LtNavVec3::default(),
        };
        assert!(intersects_part(&p, &LtNavPose::default(), &rim, 0.0, 0.0));
    }
}

// Fits the inclined plane and keeps two floors at the same XY apart.
#[test]
fn two_floors() {
    let mut pts = Vec::new();
    for &offset in &[0.13_f64, 1.13_f64] {
        for ix in -20..=20 {
            for iy in -20..=20 {
                let px = (ix as f64 + 0.5) * 0.01;
                let py = (iy as f64 + 0.5) * 0.01;
                pts.push(LtNavVec3 {
                    x: px,
                    y: py,
                    z: offset + 0.08 * px,
                });
            }
        }
    }
    let terrain = NavTerrain::from_points(&pts, 0.05).unwrap();
    let lower = terrain
        .fit_surface(
            LtNavVec3 {
                x: 0.025,
                y: 0.025,
                z: 0.132,
            },
            1.1,
            0.13,
            false,
        )
        .unwrap();
    let upper = terrain
        .fit_surface(
            LtNavVec3 {
                x: 0.025,
                y: 0.025,
                z: 1.132,
            },
            1.1,
            0.13,
            false,
        )
        .unwrap();
    assert!((terrain_surface_height_at(&lower, 0.025, 0.025) - 0.132).abs() < 1e-12);
    assert!((terrain_surface_height_at(&upper, 0.025, 0.025) - 1.132).abs() < 1e-12);
    let lower_cell = LtNavAabb {
        center: LtNavVec3 {
            x: 0.025,
            y: 0.025,
            z: 0.125,
        },
        half_size: LtNavVec3 {
            x: 0.025,
            y: 0.025,
            z: 0.025,
        },
    };
    assert!(terrain.explains(&lower_cell, &lower).is_some());
    assert!(terrain.explains(&lower_cell, &upper).is_none());
}

fn v(x: f64, y: f64, z: f64) -> LtNavVec3 {
    LtNavVec3 { x, y, z }
}

fn plane(offset: f64, slope: f64) -> Vec<LtNavVec3> {
    let mut points = Vec::new();
    for ix in -30..=30 {
        for iy in -30..=30 {
            let px = (ix as f64 + 0.5) * 0.01;
            let py = (iy as f64 + 0.5) * 0.01;
            points.push(v(px, py, offset + slope * px));
        }
    }
    points
}

fn cube_part(shape: i32, center: LtNavVec3, half: f64) -> LtNavBodyPart {
    LtNavBodyPart {
        center,
        rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        half_size: v(half, half, half),
        radius_m: if shape == LT_NAV_SHAPE_SPHERE { half } else { 0.0 },
        half_length_m: 0.0,
        shape,
        support_contact: 0,
    }
}

// World XY margin tightens a slope cell but never pads a level floor.
#[test]
fn slope_margin() {
    let origin = LtNavPose::default();
    let cell = LtNavAabb {
        center: v(0.025, 0.025, 0.125),
        half_size: v(0.025, 0.025, 0.025),
    };
    let part = cube_part(LT_NAV_SHAPE_BOX, v(0.025, 0.025, 0.17), 0.01);
    let slope = NavTerrain::from_points(&plane(0.13, 0.4), 0.05).unwrap();
    let surface = slope
        .fit_surface(v(0.025, 0.025, 0.14), 0.06, 0.13, false)
        .unwrap();
    assert!(slope.explains(&cell, &surface).is_some());
    assert!(terrain_cell_clear(&slope, &part, &origin, 0.0, &cell, &surface, 0.0));
    assert!(!terrain_cell_clear(&slope, &part, &origin, 0.0, &cell, &surface, 0.08));
    let flat = NavTerrain::from_points(&plane(0.13, 0.0), 0.05).unwrap();
    let floor = flat
        .fit_surface(v(0.025, 0.025, 0.13), 0.06, 0.13, false)
        .unwrap();
    assert!(terrain_cell_clear(&flat, &part, &origin, 0.0, &cell, &floor, 0.08));
}

// A measured bump above the fitted plane keeps the cell occupied.
#[test]
fn bump_blocks() {
    let origin = LtNavPose::default();
    let mut points = plane(0.01, 0.0);
    points.push(v(0.025, 0.025, 0.014));
    let terrain = NavTerrain::from_points(&points, 0.05).unwrap();
    let surface = terrain
        .fit_surface(v(0.025, 0.025, 0.01), 0.06, 0.13, false)
        .unwrap();
    let sphere = cube_part(LT_NAV_SHAPE_SPHERE, v(0.025, 0.025, 0.022), 0.01);
    let cell = LtNavAabb {
        center: v(0.025, 0.025, 0.025),
        half_size: v(0.025, 0.025, 0.025),
    };
    let rise = terrain.explains(&cell, &surface).unwrap();
    let clearance = primitive_plane_clearance(&sphere, &origin, &surface, 0.0);
    assert!(clearance > 0.0 && rise > clearance);
    assert!(!terrain_cell_clear(&terrain, &sphere, &origin, 0.0, &cell, &surface, 0.0));
}

// A support contact fits the floor at its own foot height, not the lower layer.
#[test]
fn foot_layer() {
    let origin = LtNavPose::default();
    let mut points = plane(0.0, 0.0);
    points.extend(plane(0.05, 0.0));
    let terrain = NavTerrain::from_points(&points, 0.05).unwrap();
    let mut foot = cube_part(LT_NAV_SHAPE_SPHERE, v(0.025, 0.025, 0.075), 0.025);
    foot.support_contact = 1;
    let surface =
        part_terrain_surface(&terrain, &foot, &origin, 0.0, 0.05, 0.0, 0.0).unwrap();
    assert!((terrain_surface_height_at(&surface, 0.025, 0.025) - 0.05).abs() < 1e-12);
    assert!(primitive_plane_clearance(&foot, &origin, &surface, 0.0).abs() < 1e-12);
}
