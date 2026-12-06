use super::smooth::*;
use super::torso::*;
use super::*;
use crate::{GraphConfig, SurfaceConfig};

fn pt(x: f64, y: f64, z: f64) -> LtMlsPoint {
    LtMlsPoint { x, y, z }
}

fn pose(x: f64, y: f64, z: f64) -> LtMlsPose {
    LtMlsPose {
        point: pt(x, y, z),
        yaw: 0.0,
        has_yaw: 0,
    }
}

#[test]
fn ground_query_outputs_exact_floor_top_without_support_height_lift() {
    // 10x5 flat floor at cell z=0 => floor top is z = 0.20 m.
    let mut occupied = Vec::new();
    for x in 0..10 {
        for y in 0..5 {
            occupied.push(SurfaceCell::new(x, y, 0));
        }
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 2,
            max_slope: 0.57735,
            max_step_cells: 2,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        },
    );
    let cfg = LtMlsGroundConfig::default();
    let route = state
        .query_ground(pose(0.1, 0.5, 0.20), pose(1.9, 0.5, 0.20), cfg, &[], || {
            false
        })
        .expect("flat ground route");
    assert_eq!(route.len(), 2, "smoothed flat floor collapses to endpoints");
    for wp in &route {
        assert!(
            (wp.point.z - 0.20).abs() < 1e-6,
            "expected ground_z=0.20 without support_height lift, got {}",
            wp.point.z
        );
    }
}

#[test]
fn unified_blocked_regions_handle_nogo_and_temp_blockade_dynamically() {
    // 11x7 corridor at z=0 (floor top = 0.20 m) plus second floor at z=15 (top = 3.20 m).
    let mut occupied = Vec::new();
    for x in 0..11 {
        for y in 0..7 {
            occupied.push(SurfaceCell::new(x, y, 0));
            occupied.push(SurfaceCell::new(x, y, 15));
        }
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 2,
            max_slope: 0.57735,
            max_step_cells: 2,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        },
    );
    let cfg = LtMlsGroundConfig {
        robot_radius: 0.15,
        body_height: 0.60,
        ..LtMlsGroundConfig::default()
    };
    let start = pose(0.1, 0.7, 0.20);
    let goal = pose(2.1, 0.7, 0.20);

    // 1) No blocked regions -> straight 2-waypoint route along y=0.7.
    let clear = state
        .query_ground(start, goal, cfg, &[], || false)
        .expect("unblocked route");
    assert_eq!(clear.len(), 2);

    // 2) Add a no_go region + temporary NavFsm blockade in the center band:
    //    forces a clean detour without rebuilding the graph.
    let nogo = LtMlsMetricRegion {
        min: pt(0.8, 0.4, 0.0),
        max: pt(1.4, 1.0, 1.2),
    };
    let detoured = state
        .query_ground(start, goal, cfg, &[nogo], || false)
        .expect("detour around no_go");
    assert!(detoured.len() > 2, "must detour around blocked box");
    for pair in detoured.windows(2) {
        assert!(!region_blocks_segment(
            nogo,
            pair[0].point,
            pair[1].point,
            cfg.robot_radius,
            cfg.body_height,
        ));
    }

    // 3) Same 1st-floor no_go must NOT block the 2nd floor directly above!
    let upper = state
        .query_ground(
            pose(0.1, 0.7, 3.20),
            pose(2.1, 0.7, 3.20),
            cfg,
            &[nogo],
            || false,
        )
        .expect("upper floor unaffected by lower no_go");
    assert_eq!(upper.len(), 2);

    // 4) Blocking the full corridor width exhausts the query; removing the
    //    region immediately restores the straight route with zero rebuild.
    let wall_block = LtMlsMetricRegion {
        min: pt(0.9, -1.0, 0.0),
        max: pt(1.3, 3.0, 1.2),
    };
    assert!(state
        .query_ground(start, goal, cfg, &[nogo, wall_block], || false)
        .is_err());
    let restored = state
        .query_ground(start, goal, cfg, &[], || false)
        .expect("route restored after removing region");
    assert_eq!(restored.len(), 2);
}

#[test]
fn from_pcd_bytes_plans_multifloor_ramp_at_ground_z() {
    // Build an ASCII PCD with two floors connected by a 26.5 deg ramp.
    let mut pcd = String::from(
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
    );
    // Lower floor x in [0, 2.0), y in [0, 1.2), z = 0.00 (cell z=-1 => ground_z=0.00)
    for ix in 0..10 {
        for iy in 0..6 {
            pcd.push_str(&format!("{:.2} {:.2} 0.00\n", ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1));
        }
    }
    // Ramp x in [2.0, 4.4), rising +0.20 every 0.40 m (6 steps -> cell z = 0..=5)
    for step in 0..6 {
        for sub in 0..2 {
            let ix = 10 + step * 2 + sub;
            let z = (step + 1) as f64 * 0.2;
            for iy in 0..6 {
                pcd.push_str(&format!("{:.2} {:.2} {:.2}\n", ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1, z));
            }
        }
    }
    // Upper floor x in [4.4, 6.4), z = 1.20 (cell z=5 => ground_z=1.20)
    for ix in 22..32 {
        for iy in 0..6 {
            pcd.push_str(&format!("{:.2} {:.2} 1.20\n", ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1));
        }
    }
    let state = PlannerState::from_pcd_bytes(
        pcd.as_bytes(),
        0.20,
        SurfaceConfig {
            clearance_cells: 3,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 2,
            max_slope: 0.57735,
            max_step_cells: 2,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        },
    )
    .expect("build directly from PCD bytes");
    assert!(state.bounds().is_some());
    let route = state
        .query_ground(
            pose(0.3, 0.5, 0.00),
            pose(6.1, 0.5, 1.20),
            LtMlsGroundConfig::default(),
            &[],
            || false,
        )
        .expect("direct PCD ramp route");
    assert!((route.first().unwrap().point.z - 0.00).abs() < 1e-6);
    assert!((route.last().unwrap().point.z - 1.20).abs() < 1e-6);
    for pair in route.windows(2) {
        assert!(pair[1].point.z >= pair[0].point.z - 1e-6);
    }
}

#[test]
fn wall_clearance_blocks_two_cell_crack_passes_three_cell_doorway_and_snaps_wall_endpoints() {
    let build_scene = |opening_ys: std::ops::RangeInclusive<i32>| {
        let mut occupied = Vec::new();
        for x in 0..=14 {
            for y in 0..=8 {
                occupied.push(SurfaceCell::new(x, y, 0));
                if x == 7 && !opening_ys.contains(&y) {
                    for z in 1..=4 {
                        occupied.push(SurfaceCell::new(x, y, z));
                    }
                }
            }
        }
        PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 2,
                wall_clearance_cells: 1,
                wall_buffer_cells: 0,
                wall_buffer_weight: 0.0,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        )
    };
    let cfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.20,
        body_height: 0.60,
        max_snap_cells: 4,
        ..LtMlsGroundConfig::default()
    };
    let room_left = pose(0.5, 0.9, 0.20);
    let room_right = pose(2.5, 0.9, 0.20);

    // 2-cell crack (y=4..=5): every cell in the opening is wall-adjacent -> blocked.
    let crack_state = build_scene(4..=5);
    assert!(
        crack_state
            .query_ground(room_left, room_right, cfg, &[], || false)
            .is_err(),
        "2-cell crack must be blocked when wall_clearance_cells=1"
    );

    // 3-cell doorway (y=4..=6): center cell (7, 5) has wall_dist == 1.0 -> passable.
    let door_state = build_scene(4..=6);
    let route = door_state
        .query_ground(room_left, room_right, cfg, &[], || false)
        .expect("3-cell doorway must be passable");
    assert!(route.len() >= 2);

    // Wall-adjacent start (x=0 -> wall_dist=0) and wall-adjacent goal (x=14 -> wall_dist=0)
    // must snap inward instead of failing with StartUnreachable / GoalUnreachable.
    let wall_start = pose(0.1, 0.9, 0.20);
    let wall_goal = pose(2.9, 0.9, 0.20);
    let snapped = door_state
        .query_ground(wall_start, wall_goal, cfg, &[], || false)
        .expect("wall-adjacent start/goal should snap inward");
    assert!(snapped.len() >= 2);
    assert!(
        snapped.last().unwrap().point.x < 2.8,
        "wall-adjacent goal should snap inward away from x=14 boundary, got {}",
        snapped.last().unwrap().point.x
    );
}

#[test]
fn step_limits_and_torso_clearance_handle_ieee754_multiples() {
    // Exact multiples must not under-round via floor, while non-multiples stay bounded.
    let mut cfg = LtMlsGroundConfig {
        resolution: 0.10,
        max_step: 0.30,
        ..LtMlsGroundConfig::default()
    };
    assert_eq!(step_limits(&cfg).1, 3);
    cfg.resolution = 0.05;
    cfg.max_step = 0.35;
    assert_eq!(step_limits(&cfg).1, 7);
    cfg.resolution = 0.20;
    cfg.max_step = 0.45;
    assert_eq!(step_limits(&cfg).1, 2);

    // body_height = 0.55 at res = 0.05 -> 0.55 / 0.05 = 11.000000000000002 -> 11 cells, not 12.
    let build_ceiling = |ceiling_cz: i32| {
        let mut occupied = Vec::new();
        for x in 0..8 {
            for y in 0..5 {
                occupied.push(SurfaceCell::new(x, y, -1));
            }
        }
        occupied.push(SurfaceCell::new(3, 2, ceiling_cz));
        PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 11,
                ..SurfaceConfig::default()
            },
            GraphConfig::default(),
        )
    };
    let body_cfg = LtMlsGroundConfig {
        resolution: 0.05,
        robot_radius: 0.04,
        body_height: 0.55,
        max_step: 0.20,
        ..LtMlsGroundConfig::default()
    };
    let high_state = build_ceiling(11);
    let high_idx = Index::new(&high_state);
    assert!(torso_clear_at(&high_idx, 0.175, 0.125, -1, &body_cfg, 4));
    assert!(line_torso_clear(
        &high_idx,
        pt(0.025, 0.125, 0.0),
        pt(0.325, 0.125, 0.0),
        0.05,
        0.55
    ));

    let low_state = build_ceiling(10);
    let low_idx = Index::new(&low_state);
    assert!(!torso_clear_at(&low_idx, 0.175, 0.125, -1, &body_cfg, 4));
    assert!(!line_torso_clear(
        &low_idx,
        pt(0.025, 0.125, 0.0),
        pt(0.325, 0.125, 0.0),
        0.05,
        0.55
    ));

    // End-to-end smoothed query across a 3-cell (0.30 m) step with max_step=0.30, res=0.10.
    let mut step_occ = Vec::new();
    for x in 0..10 {
        for y in 0..5 {
            step_occ.push(SurfaceCell::new(x, y, if x < 5 { 0 } else { 3 }));
        }
    }
    let step_state = PlannerState::new(
        step_occ,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 5,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 3,
            max_step_cells: 3,
            horizontal_hop_cells: 1,
            ..GraphConfig::default()
        },
    );
    let step_cfg = LtMlsGroundConfig {
        resolution: 0.10,
        robot_radius: 0.08,
        body_height: 0.50,
        max_step: 0.30,
        max_slope: 0.0,
        z_tolerance: 0.30,
        smooth: 1,
        ..LtMlsGroundConfig::default()
    };
    let route = step_state
        .query_ground(
            pose(0.15, 0.25, 0.10),
            pose(0.85, 0.25, 0.40),
            step_cfg,
            &[],
            || false,
        )
        .expect("exact 0.30 m step at res=0.10 must be traversable");
    assert!((route.first().unwrap().point.z - 0.10).abs() < 1e-6);
    assert!((route.last().unwrap().point.z - 0.40).abs() < 1e-6);
}

fn elastic_smooth_3d_reference(
    index: &Index,
    surface: &query::Surface,
    route: Vec<LtMlsPose>,
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
) -> Vec<LtMlsPose> {
    if route.len() < 3 {
        return route;
    }
    let res = config.resolution;
    let (step_tol, _) = step_limits(config);
    let dev_tol = step_tol + 0.5 * res;
    let mut pts = densify_3d(index, surface, &route, config, blocked_regions);
    let mut costs: Vec<f64> = Vec::with_capacity(pts.len() - 1);
    let mut lens: Vec<f64> = Vec::with_capacity(pts.len() - 1);
    for w in pts.windows(2) {
        if let Some(m) =
            chord_metrics(index, surface, w[0].point, w[1].point, config, blocked_regions)
        {
            costs.push(m.cost);
            lens.push(m.len);
        } else {
            let d = (w[1].point.x - w[0].point.x)
                .hypot(w[1].point.y - w[0].point.y)
                .hypot(w[1].point.z - w[0].point.z);
            costs.push(f64::INFINITY);
            lens.push(d);
        }
    }
    for _ in 0..SMOOTH_ITERS {
        let mut moved = false;
        for i in 1..(pts.len() - 1) {
            let (prev, p, next) = (pts[i - 1].point, pts[i].point, pts[i + 1].point);
            let mid_x = 0.5 * (prev.x + next.x);
            let mid_y = 0.5 * (prev.y + next.y);
            let mut dx = SMOOTH_ALPHA * (mid_x - p.x);
            let mut dy = SMOOTH_ALPHA * (mid_y - p.y);
            if let Some((gx, gy)) = wall_push(index, surface, p, res, dev_tol) {
                dx += gx;
                dy += gy;
            }
            let cap = SMOOTH_MAX_STEP_CELLS * res;
            let norm = dx.hypot(dy);
            if norm < CONVERGED_MOVE_M {
                continue;
            }
            if norm > cap {
                dx *= cap / norm;
                dy *= cap / norm;
            }
            let cand_xy = LtMlsPoint {
                x: p.x + dx,
                y: p.y + dy,
                z: p.z,
            };
            let Some(cell) = column_ground_surface(index, cand_xy, res, dev_tol) else {
                continue;
            };
            let surface_z = (cell.z as f64 + 1.0) * res;
            if (surface_z - p.z).abs() > dev_tol + EPS {
                continue;
            }
            let nz = if (prev.z - next.z).abs() <= EPS && (p.z - surface_z).abs() <= EPS {
                surface_z
            } else {
                let z_interp =
                    (1.0 - SMOOTH_ALPHA) * p.z + SMOOTH_ALPHA * 0.5 * (prev.z + next.z);
                z_interp.clamp(surface_z - 0.5 * res, surface_z + 0.5 * res)
            };
            let cand = LtMlsPoint {
                x: cand_xy.x,
                y: cand_xy.y,
                z: nz,
            };
            let Some(m_in) =
                chord_metrics(index, surface, prev, cand, config, blocked_regions)
            else {
                continue;
            };
            let Some(m_out) =
                chord_metrics(index, surface, cand, next, config, blocked_regions)
            else {
                continue;
            };
            if m_in.cost + m_out.cost <= costs[i - 1] + costs[i] - 1e-4
                && m_in.len + m_out.len <= lens[i - 1] + lens[i] + 1e-5
            {
                pts[i].point = cand;
                costs[i - 1] = m_in.cost;
                costs[i] = m_out.cost;
                lens[i - 1] = m_in.len;
                lens[i] = m_out.len;
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
    pts
}

#[test]
fn elastic_smooth_dirty_mask_matches_full_sweep_bit_for_bit() {
    // L-shaped hallway with a central pillar so wall_push and corner pulling both activate.
    let mut occupied = Vec::new();
    for x in 0..20 {
        for y in 0..20 {
            let in_l = y < 8 || x >= 12;
            let pillar = (x == 6 || x == 7) && (y == 3 || y == 4);
            if in_l {
                occupied.push(SurfaceCell::new(x, y, 0));
                if pillar {
                    for z in 1..=4 {
                        occupied.push(SurfaceCell::new(x, y, z));
                    }
                }
            }
        }
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 2,
            wall_clearance_cells: 1,
            wall_buffer_cells: 2,
            wall_buffer_weight: 0.5,
            max_step_cells: 2,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        },
    );
    let raw_cfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.18,
        body_height: 0.60,
        smooth: 0,
        ..LtMlsGroundConfig::default()
    };
    let raw = state
        .query_ground(pose(0.5, 0.7, 0.20), pose(3.3, 3.5, 0.20), raw_cfg, &[], || false)
        .expect("raw L-corridor route");
    let index = state.geometry_index.get().unwrap();
    let surface = state.query_surface.get().unwrap();
    let pulled =
        string_pull_3d(index, surface, &raw, &raw_cfg, &[], &mut || false).expect("pulled");
    let (got, _) = elastic_smooth_3d(index, surface, pulled.clone(), &raw_cfg, &[], &mut || false)
        .expect("dirty elastic");
    let expected = elastic_smooth_3d_reference(index, surface, pulled, &raw_cfg, &[]);
    assert_eq!(got.len(), expected.len());
    for (a, b) in got.iter().zip(&expected) {
        assert_eq!(a.point.x.to_bits(), b.point.x.to_bits());
        assert_eq!(a.point.y.to_bits(), b.point.y.to_bits());
        assert_eq!(a.point.z.to_bits(), b.point.z.to_bits());
    }
}

#[test]
fn unreachable_components_short_circuit_without_materializing_lazy_adjacency() {
    // Two disconnected floors loaded via binary cache (lazy CSR adjacency).
    let mut occupied = Vec::new();
    for x in 0..12 {
        for y in 0..8 {
            occupied.push(SurfaceCell::new(x, y, 0));
            occupied.push(SurfaceCell::new(x, y, 16));
        }
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 2,
            wall_clearance_cells: 0,
            max_step_cells: 2,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        },
    );
    let cache_path = std::env::temp_dir().join(format!(
        "lingtu_mls_comp_sc_{}.bin",
        std::process::id()
    ));
    let profile = [0.20_f64];
    let meta = crate::CacheMeta {
        map_id: "two_floors",
        content_epoch: 1,
        frame_id: "map",
        source_file_size: 100,
        source_mtime_ns: 200,
        profile: &profile,
    };
    crate::cache::save_to_file(&state, 1, &cache_path, &meta).expect("save");
    let (restored, _) = crate::cache::load_from_file(&cache_path, &meta).expect("load");
    let _ = std::fs::remove_file(&cache_path);

    let qs = restored.query_surface.get().expect("cached query_surface");
    assert!(!qs.has_materialized_adjacency());
    let cfg = LtMlsGroundConfig {
        resolution: 0.20,
        max_snap_cells: 2,
        ..LtMlsGroundConfig::default()
    };
    let err = restored
        .query_ground(pose(0.5, 0.7, 0.20), pose(1.9, 0.7, 3.40), cfg, &[], || false)
        .expect_err("disconnected floors must be unreachable");
    assert_eq!(err.error, QueryError::Exhausted);
    assert!(
        !qs.has_materialized_adjacency(),
        "disjoint component short-circuit must skip full-map surface_search"
    );
}

// Verifies goals in the robot_radius margin outside a blocked region snap to a safe clear
// node, goals inside the region core still fail, and boundary-cell endpoints do not self-block.
#[test]
fn goal_snap_clears_blocked_margin() {
    let mut occupied = Vec::new();
    for x in 0..16 {
        for y in 0..9 {
            occupied.push(SurfaceCell::new(x, y, 0));
        }
    }
    // Static wall edge at x = 14, y = 4..=5.
    for y in 4..=5 {
        for z in 1..=3 {
            occupied.push(SurfaceCell::new(14, y, z));
        }
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            clearance_cells: 3,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 2,
            wall_clearance_cells: 1,
            max_step_cells: 2,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        },
    );
    let cfg = LtMlsGroundConfig {
        resolution: 0.20,
        robot_radius: 0.48,
        body_height: 0.80,
        max_step: 0.25,
        max_slope: 0.0,
        z_tolerance: 0.50,
        max_snap_cells: 6,
        max_iterations: 50_000,
        smooth: 1,
    };
    let start = pose(0.50, 0.90, 0.20);
    // Live obstacle box at x in [2.0, 2.4], y in [0.6, 1.0].
    let live_box = LtMlsMetricRegion {
        min: pt(2.0, 0.6, 0.0),
        max: pt(2.4, 1.0, 1.2),
    };
    // Goal at x = 1.65 (outside box, inside 0.48 m margin [1.52..2.88]) snaps to a clear node <= 1.52.
    let snapped = state
        .query_ground(start, pose(1.65, 0.85, 0.20), cfg, &[live_box], || false)
        .expect("margin goal outside obstacle core must snap to safe clear node");
    let end = snapped.last().unwrap().point;
    assert!(
        !region_blocks_segment(live_box, end, end, cfg.robot_radius, cfg.body_height),
        "snapped endpoint {end:?} must stay clear of full robot_radius margin"
    );
    // Goal inside the uninflated box core itself must remain rejected.
    let core_err = state
        .query_ground(start, pose(2.20, 0.80, 0.20), cfg, &[live_box], || false)
        .expect_err("goal inside blocked region core must fail");
    assert_eq!(core_err.error, QueryError::GoalUnreachable);
    // Goal placed slightly inside static boundary cell (14, 4) (x=2.82) snaps out to clear floor.
    let wall_snap = state
        .query_ground(start, pose(2.82, 0.90, 0.20), cfg, &[], || false)
        .expect("boundary cell goal must not self-block in line_torso_clear");
    assert!(wall_snap.last().unwrap().point.x < 2.80);
}

// Codex witness: chord (0,0,0) -> (12,7,0) at res=0.125 must visit and reject missing (4,3,0).
#[test]
fn chord_rejects_missing_support_4_3() {
    let mut occupied = Vec::new();
    for x in 0..=14 {
        for y in 0..=9 {
            if (x, y) != (4, 3) {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
    }
    let state = PlannerState::new(
        occupied,
        Vec::new(),
        SurfaceConfig {
            closing_passes: 0,
            clearance_cells: 2,
            ..SurfaceConfig::default()
        },
        GraphConfig {
            wall_clearance_cells: 0,
            ..GraphConfig::default()
        },
    );
    let cfg = LtMlsGroundConfig {
        resolution: 0.125,
        robot_radius: 0.0,
        body_height: 0.5,
        max_step: 0.25,
        max_slope: 0.0,
        z_tolerance: 0.5,
        max_snap_cells: 0,
        max_iterations: 10_000,
        smooth: 1,
    };
    let index = Index::new(&state);
    let surface = query::Surface::new(&state);
    let a = pt(0.5 * 0.125, 0.5 * 0.125, 0.125);
    let b = pt(12.5 * 0.125, 7.5 * 0.125, 0.125);
    assert!(
        chord_metrics(&index, &surface, a, b, &cfg, &[]).is_none(),
        "chord passing through missing support cell (4,3,0) must be rejected"
    );
}
