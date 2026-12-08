use super::config::*;
use super::runner::*;
use super::*;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

static TEMP_SEQ: AtomicU64 = AtomicU64::new(0);

fn temp_dir(label: &str) -> PathBuf {
    let seq = TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "lingtu_mls_session_{label}_{}_{seq}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn write_ascii_pcd(path: &Path, points: &[[f64; 3]]) {
    let mut out = format!(
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {}\nHEIGHT 1\nPOINTS {}\nDATA ascii\n",
        points.len(),
        points.len()
    );
    for p in points {
        out.push_str(&format!("{} {} {}\n", p[0], p[1], p[2]));
    }
    std::fs::write(path, out).expect("write pcd");
}

fn floor_points(x_half: i32, y_half: i32, wall_x: Option<i32>) -> Vec<[f64; 3]> {
    let mut pts = Vec::new();
    for x in -x_half..=x_half {
        for y in -y_half..=y_half {
            pts.push([(x as f64 + 0.5) * 0.2, (y as f64 + 0.5) * 0.2, 0.0]);
            if wall_x == Some(x) {
                for z in 1..=5 {
                    pts.push([(x as f64 + 0.5) * 0.2, (y as f64 + 0.5) * 0.2, z as f64 * 0.2]);
                }
            }
        }
    }
    pts
}

fn pose(x: f64, y: f64, z: f64) -> LtMlsPose {
    LtMlsPose {
        point: LtMlsPoint { x, y, z },
        yaw: 0.0,
        has_yaw: 0,
    }
}

fn test_cfg() -> LtMlsPlannerConfig {
    let mut cfg = default_planner_config();
    cfg.robot_radius = 0.15;
    cfg.body_clearance_below_m = 0.10;
    cfg.body_clearance_above_m = 0.25;
    cfg.support_height_m = 0.35;
    cfg.support_height_tolerance_m = 0.05;
    cfg.direct_support_only = 1;
    cfg.surface_closing_radius_m = 0.0;
    cfg.max_step_height = 0.45;
    cfg.max_slope = 0.0;
    cfg.max_iterations = 20_000;
    cfg.snap_search_radius_cells = 4;
    cfg.terminal_goal_tolerance_m = 0.20;
    cfg.terminal_goal_xy_tolerance_m = 0.20;
    cfg.terminal_goal_z_tolerance_m = 0.10;
    cfg.obstacle_clearance_radius_cells = 0;
    cfg
}

// Verifies finite/nonnegative clamping and fallback defaults in sanitize_planner_config.
#[test]
fn sanitize_config_clamps_invalid() {
    let raw = LtMlsPlannerConfig {
        surface_closing_radius_m: f64::NAN,
        search_resolution_m: -1.0,
        robot_radius: 0.0,
        body_offset_m: f64::INFINITY,
        body_clearance_below_m: -0.5,
        body_clearance_above_m: f64::NEG_INFINITY,
        terminal_goal_tolerance_m: -2.0,
        terminal_goal_xy_tolerance_m: f64::NAN,
        terminal_goal_z_tolerance_m: -0.1,
        support_height_m: -0.2,
        support_height_tolerance_m: -0.1,
        preblocked_costmap_weight: -1.0,
        floor_change_penalty: f64::NAN,
        max_step_height: -0.5,
        max_slope: f64::NAN,
        same_floor_z_tolerance: -1.0,
        obstacle_clearance_weight: -0.5,
        max_iterations: 0,
        snap_search_radius_cells: -4,
        support_depth_cells: 0,
        support_patch_radius_cells: -2,
        support_patch_min_samples: 99,
        preblocked_costmap_radius_cells: -3,
        obstacle_clearance_radius_cells: -1,
        _reserved: 7,
        body_collision: 3,
        ground_support: 2,
        direct_support_only: 0,
        enable_preblocked_costmap: 9,
        lowest_traversable_only: 0,
        same_floor_preference: 4,
        _pad: [1, 2],
    };
    let s = sanitize_planner_config(&raw);
    assert_eq!(s.surface_closing_radius_m, 0.20);
    assert_eq!(s.search_resolution_m, 0.10);
    assert_eq!(s.robot_radius, 0.20);
    assert_eq!(s.body_offset_m, 0.0);
    assert_eq!(s.body_clearance_below_m, 0.0);
    assert_eq!(s.body_clearance_above_m, 0.0);
    assert_eq!(s.terminal_goal_tolerance_m, 0.5);
    assert_eq!(s.terminal_goal_xy_tolerance_m, 0.5);
    assert_eq!(s.terminal_goal_z_tolerance_m, 0.75);
    assert_eq!(s.support_height_m, 0.0);
    assert_eq!(s.support_height_tolerance_m, 0.0);
    assert_eq!(s.floor_change_penalty, 4.0);
    assert_eq!(s.max_step_height, 0.23);
    assert_eq!(s.same_floor_z_tolerance, 0.75);
    assert_eq!(s.obstacle_clearance_weight, 0.5);
    assert_eq!(s.max_iterations, 500_000);
    assert_eq!(s.snap_search_radius_cells, 0);
    assert_eq!(s.support_depth_cells, 1);
    assert_eq!(s.support_patch_radius_cells, 0);
    assert_eq!(s.support_patch_min_samples, 5);
    assert_eq!(s.preblocked_costmap_radius_cells, 0);
    assert_eq!(s.obstacle_clearance_radius_cells, 0);
    assert_eq!(s.body_collision, 1);
    assert_eq!(s.ground_support, 1);
    assert_eq!(s.enable_preblocked_costmap, 1);
    assert_eq!(s.same_floor_preference, 1);
}

// Cache hits reuse .nav slots, ignore inert legacy fields, separate effective profiles,
// invalidate on epoch/PCD change, and self-heal on corruption.
#[test]
fn session_cache_and_inert_fields() {
    let dir = temp_dir("cache");
    let pcd = dir.join("map.pcd");
    let cache_dir = dir.join(".nav");
    let pts = floor_points(10, 5, None);
    write_ascii_pcd(&pcd, &pts);

    let id = MapIdentity::new("office", 1, "map");
    let cfg = test_cfg();
    let req = PlanRequest {
        start: pose(-1.5, 0.1, 0.35),
        goal: pose(1.5, 0.1, 0.35),
        options: cfg,
        temporary_overlay: TemporaryOverlay::default(),
    };

    let cold = PlannerSession::new(Some(cache_dir.clone()));
    assert!(cold.prepare(&pcd, &id, &cfg, || false).unwrap());
    let first = cold.run(&pcd, &id, &req, &[], || false).unwrap();
    assert!(first.ok && first.reached_goal);
    assert_eq!(cold.stats(), SessionStats { map_load_count: 1, prepare_count: 1, cache_load_count: 0 });

    // Changing inert fields must NOT trigger in-memory rebuild OR disk cache miss.
    let mut inert_cfg = cfg;
    inert_cfg.body_collision = 1;
    inert_cfg.ground_support = 0;
    inert_cfg.support_depth_cells = 9;
    inert_cfg.support_height_tolerance_m = 0.25;
    inert_cfg.support_patch_radius_cells = 3;
    inert_cfg.support_patch_min_samples = 4;
    inert_cfg.enable_preblocked_costmap = 1;
    inert_cfg.preblocked_costmap_radius_cells = 8;
    inert_cfg.preblocked_costmap_weight = 4.0;
    inert_cfg.lowest_traversable_only = 1;
    inert_cfg.max_iterations = 9999;
    inert_cfg.snap_search_radius_cells = 12;
    inert_cfg.same_floor_preference = 1;
    inert_cfg.same_floor_z_tolerance = 1.25;
    assert_eq!(
        preparation_profile(&sanitize_planner_config(&cfg)),
        preparation_profile(&sanitize_planner_config(&inert_cfg))
    );
    assert!(cold.prepare(&pcd, &id, &inert_cfg, || false).unwrap());
    assert_eq!(cold.stats().prepare_count, 1);

    let warm = PlannerSession::new(Some(cache_dir.clone()));
    assert!(warm.prepare(&pcd, &id, &inert_cfg, || false).unwrap());
    assert_eq!(warm.stats(), SessionStats { map_load_count: 0, prepare_count: 1, cache_load_count: 1 });

    // Changing an effective field creates a second slot without clobbering the first.
    let mut alt_cfg = cfg;
    alt_cfg.robot_radius = 0.30;
    let alt = PlannerSession::new(Some(cache_dir.clone()));
    assert!(alt.prepare(&pcd, &id, &alt_cfg, || false).unwrap());
    assert_eq!(alt.stats(), SessionStats { map_load_count: 1, prepare_count: 1, cache_load_count: 0 });
    let warm_orig = PlannerSession::new(Some(cache_dir.clone()));
    assert!(warm_orig.prepare(&pcd, &id, &cfg, || false).unwrap());
    assert_eq!(warm_orig.stats().cache_load_count, 1);

    // Epoch bump invalidates cached slot; truncating slot self-heals on rebuild.
    let id2 = MapIdentity::new("office", 2, "map");
    let bumped = PlannerSession::new(Some(cache_dir.clone()));
    assert!(bumped.prepare(&pcd, &id2, &cfg, || false).unwrap());
    assert_eq!(bumped.stats(), SessionStats { map_load_count: 1, prepare_count: 1, cache_load_count: 0 });

    let slot = profile_slot_path(&cache_dir, &id2, &preparation_profile(&sanitize_planner_config(&cfg)));
    std::fs::write(&slot, b"LTMLS").expect("corrupt slot");
    let healed = PlannerSession::new(Some(cache_dir.clone()));
    assert!(healed.prepare(&pcd, &id2, &cfg, || false).unwrap());
    assert_eq!(healed.stats(), SessionStats { map_load_count: 1, prepare_count: 1, cache_load_count: 0 });
    let post_heal = PlannerSession::new(Some(cache_dir.clone()));
    assert!(post_heal.prepare(&pcd, &id2, &cfg, || false).unwrap());
    assert_eq!(post_heal.stats().cache_load_count, 1);

    // Mutating map.pcd invalidates via source_file_size/mtime.
    let mut pts2 = pts;
    pts2.push([0.1, 0.1, 0.0]);
    write_ascii_pcd(&pcd, &pts2);
    let after_edit = PlannerSession::new(Some(cache_dir));
    assert!(after_edit.prepare(&pcd, &id2, &cfg, || false).unwrap());
    assert_eq!(after_edit.stats().map_load_count, 1);
    assert_eq!(after_edit.stats().cache_load_count, 0);

    let _ = std::fs::remove_dir_all(&dir);
}

// Verifies all temporary overlay validation reasons and endpoint/budget failure reasons.
#[test]
fn session_overlay_and_failures() {
    let dir = temp_dir("errors");
    let pcd = dir.join("map.pcd");
    write_ascii_pcd(&pcd, &floor_points(10, 5, None));
    let id = MapIdentity::new("errs", 1, "map");
    let session = PlannerSession::new(None);
    let cfg = test_cfg();
    let base_reg = LtMlsExternalBlockedRegion {
        center: LtMlsPoint { x: 0.0, y: 0.1, z: 0.35 },
        radius_xy_m: 0.3,
        min_z: -0.2,
        max_z: 1.0,
    };

    // Missing revision / epoch / generation / region limit / invalid region.
    let cases: &[(&str, TemporaryOverlay)] = &[
        ("temporary_overlay_revision_missing", TemporaryOverlay { revision: 0, frame_epoch: 1, obstacle_generation: 1, blocked_regions: vec![base_reg] }),
        ("temporary_overlay_frame_epoch_missing", TemporaryOverlay { revision: 1, frame_epoch: 0, obstacle_generation: 1, blocked_regions: vec![base_reg] }),
        ("temporary_overlay_obstacle_generation_missing", TemporaryOverlay { revision: 1, frame_epoch: 1, obstacle_generation: 0, blocked_regions: vec![base_reg] }),
        ("temporary_overlay_region_limit_exceeded", TemporaryOverlay { revision: 1, frame_epoch: 1, obstacle_generation: 1, blocked_regions: vec![base_reg; MAX_TEMPORARY_BLOCKED_REGIONS + 1] }),
        ("temporary_overlay_region_invalid", TemporaryOverlay { revision: 1, frame_epoch: 1, obstacle_generation: 1, blocked_regions: vec![LtMlsExternalBlockedRegion { radius_xy_m: 0.0, ..base_reg }] }),
    ];
    for (expected, overlay) in cases {
        let req = PlanRequest {
            start: pose(-1.5, 0.1, 0.35),
            goal: pose(1.5, 0.1, 0.35),
            options: cfg,
            temporary_overlay: overlay.clone(),
        };
        let res = session.run(&pcd, &id, &req, &[], || false).unwrap();
        assert!(!res.ok);
        assert_eq!(res.failure_reason, *expected);
    }

    // Raster budget exceeded against huge bounds.
    let huge_bounds = LtMlsMetricRegion {
        min: LtMlsPoint { x: -100.0, y: -100.0, z: -100.0 },
        max: LtMlsPoint { x: 100.0, y: 100.0, z: 100.0 },
    };
    let big_overlay = TemporaryOverlay {
        revision: 1,
        frame_epoch: 1,
        obstacle_generation: 1,
        blocked_regions: vec![LtMlsExternalBlockedRegion {
            center: LtMlsPoint { x: 0.0, y: 0.0, z: 0.0 },
            radius_xy_m: 50.0,
            min_z: -50.0,
            max_z: 50.0,
        }],
    };
    assert_eq!(
        validate_temporary_overlay_for_bounds(0.20, huge_bounds, &big_overlay),
        Some("temporary_overlay_raster_budget_exceeded")
    );

    // Start outside static map.
    let out_start = PlanRequest {
        start: pose(-20.0, 0.1, 0.35),
        goal: pose(1.5, 0.1, 0.35),
        options: cfg,
        temporary_overlay: TemporaryOverlay::default(),
    };
    assert_eq!(
        session.run(&pcd, &id, &out_start, &[], || false).unwrap().failure_reason,
        "start_outside_static_map"
    );

    // Goal outside static map.
    let out_goal = PlanRequest {
        start: pose(-1.5, 0.1, 0.35),
        goal: pose(20.0, 0.1, 0.35),
        options: cfg,
        temporary_overlay: TemporaryOverlay::default(),
    };
    assert_eq!(
        session.run(&pcd, &id, &out_goal, &[], || false).unwrap().failure_reason,
        "goal_outside_static_map"
    );

    // Start inside temporary obstacle.
    let start_blocked = PlanRequest {
        start: pose(-1.5, 0.1, 0.35),
        goal: pose(1.5, 0.1, 0.35),
        options: cfg,
        temporary_overlay: TemporaryOverlay {
            revision: 2,
            frame_epoch: 1,
            obstacle_generation: 1,
            blocked_regions: vec![LtMlsExternalBlockedRegion {
                center: LtMlsPoint { x: -1.5, y: 0.1, z: 0.35 },
                radius_xy_m: 0.3,
                min_z: -0.2,
                max_z: 1.0,
            }],
        },
    };
    assert_eq!(
        session.run(&pcd, &id, &start_blocked, &[], || false).unwrap().failure_reason,
        "start_temporary_obstacle"
    );

    // Iteration limit & cancellation.
    let mut budget_cfg = cfg;
    budget_cfg.max_iterations = 1;
    let budget_req = PlanRequest {
        start: pose(-1.5, 0.1, 0.35),
        goal: pose(1.5, 0.1, 0.35),
        options: budget_cfg,
        temporary_overlay: TemporaryOverlay::default(),
    };
    assert_eq!(
        session.run(&pcd, &id, &budget_req, &[], || false).unwrap().failure_reason,
        "search_iteration_limit"
    );
    let cancel_req = PlanRequest {
        start: pose(-1.5, 0.1, 0.35),
        goal: pose(1.5, 0.1, 0.35),
        options: cfg,
        temporary_overlay: TemporaryOverlay::default(),
    };
    let cancelled = session.run(&pcd, &id, &cancel_req, &[], || true).unwrap();
    assert!(cancelled.cancelled && cancelled.failure_reason == "cancelled");
    // Subsequent call on same session is unaffected (no stored cancel callback).
    let ok = session.run(&pcd, &id, &cancel_req, &[], || false).unwrap();
    assert!(ok.ok && ok.reached_goal);

    // Non-.pcd extension rejected cleanly.
    let ot = dir.join("legacy.ot");
    std::fs::write(&ot, b"# legacy").unwrap();
    assert!(run_plan_once(&ot, &cancel_req, &[], || false).is_err());

    let _ = std::fs::remove_dir_all(&dir);
}

// Live observed clearing unlocks a sealed wall in-memory and leaves disk map untouched.
#[test]
fn session_live_clear_and_project() {
    let dir = temp_dir("clear");
    let pcd = dir.join("map.pcd");
    write_ascii_pcd(&pcd, &floor_points(10, 5, Some(0)));
    let raw_before = std::fs::read(&pcd).unwrap();

    let id = MapIdentity::new("door", 1, "map");
    let cfg = test_cfg();
    let req = PlanRequest {
        start: pose(-1.5, 0.1, 0.35),
        goal: pose(1.5, 0.1, 0.35),
        options: cfg,
        temporary_overlay: TemporaryOverlay::default(),
    };
    let session = PlannerSession::new(None);
    assert!(!session.run(&pcd, &id, &req, &[], || false).unwrap().ok);

    // Wrong map_id is ignored.
    let cols: Vec<ObservedClearColumn> = (-2..=2)
        .map(|y| ObservedClearColumn {
            x: 0.1,
            y: (y as f64 + 0.5) * 0.2,
            floor_z: f64::NAN,
            clear_min_z: 0.2,
            clear_max_z: 1.0,
        })
        .collect();
    assert!(!session.clear_observed("other", 1, &cols).applied);

    let cleared = session.clear_observed("door", 1, &cols);
    assert!(cleared.applied && cleared.cleared_cells >= 20);
    assert!((cleared.resolution_m - 0.20).abs() < 1e-9);

    let replanned = session.run(&pcd, &id, &req, &[], || false).unwrap();
    assert!(replanned.ok && replanned.reached_goal);
    assert_eq!(std::fs::read(&pcd).unwrap(), raw_before);

    // Slice projection + grid limit + cancellation.
    let slice = session.project(&pcd, &id, &cfg, 0.35, 0, &[], || false).unwrap();
    assert!(slice.available && slice.rows > 0 && slice.cols > 0);
    assert_eq!(slice.cells.len(), (slice.rows * slice.cols) as usize);
    let limited = session.project(&pcd, &id, &cfg, 0.35, 4, &[], || false).unwrap();
    assert!(!limited.available && limited.reason == "planning_map_grid_limit");
    let cancelled = session.project(&pcd, &id, &cfg, 0.35, 0, &[], || true).unwrap();
    assert!(!cancelled.available && cancelled.reason == "planning_map_cancelled");

    let _ = std::fs::remove_dir_all(&dir);
}

// Verifies static-wall 3x3 exclusion, start Chebyshev margin, and new obstacle detouring.
#[test]
fn live_overlay_skips_static_walls() {
    let dir = temp_dir("live_overlay");
    let pcd = dir.join("room.pcd");
    // Floor x in [-2.0, 2.2), y in [-1.0, 1.2) with a static wall pillar at gx=5 (x=1.10).
    let mut pts = floor_points(10, 5, None);
    for z in 1..=5 {
        pts.push([1.10, 0.70, z as f64 * 0.2]);
    }
    write_ascii_pcd(&pcd, &pts);

    let session = PlannerSession::new(Some(dir.join(".nav")));
    let id = MapIdentity::new("overlay_room", 1, "map");
    let cfg = test_cfg();
    session.prepare(&pcd, &id, &cfg, || false).unwrap();

    let start_pt = LtMlsPoint { x: -1.5, y: 0.1, z: 0.35 };
    // Live hit within 3x3 (1 cell) of static wall (1.10, 0.70) and hit on start must be skipped.
    let filtered_skip = session.filter_live_obstacles_to_regions(
        "overlay_room",
        1,
        start_pt,
        &cfg,
        &[
            [1.25, 0.72, 0.25, 0.85],
            [-1.45, 0.10, 0.25, 0.85],
        ],
        32,
    );
    assert!(
        filtered_skip.is_empty(),
        "3x3 static neighbors and start overlap must be excluded, got {filtered_skip:?}"
    );

    // New live obstacle in the middle of the corridor at (-0.30, 0.10) emits a region & detours.
    let regions = session.filter_live_obstacles_to_regions(
        "overlay_room",
        1,
        start_pt,
        &cfg,
        &[
            [-0.30, 0.10, 0.25, 0.85],
            [-0.30, 0.30, 0.25, 0.85],
        ],
        32,
    );
    assert!(!regions.is_empty(), "new corridor obstacle must produce temporary region");

    let req = PlanRequest {
        start: pose(-1.5, 0.1, 0.35),
        goal: pose(0.7, 0.1, 0.35),
        options: cfg,
        temporary_overlay: TemporaryOverlay {
            revision: 1,
            frame_epoch: 1,
            obstacle_generation: 1,
            blocked_regions: regions,
        },
    };
    let planned = session.run(&pcd, &id, &req, &[], || false).unwrap();
    assert!(planned.ok && planned.reached_goal, "expected detour route around new live obstacle");
    let min_clear_y = planned
        .path
        .iter()
        .filter(|p| (p.point.x - (-0.30)).abs() <= 0.25)
        .map(|p| (p.point.y - 0.10).abs())
        .fold(f64::INFINITY, f64::min);
    assert!(
        min_clear_y >= 0.25,
        "route must detour around new corridor obstacle (min |dy|={min_clear_y})"
    );

    let _ = std::fs::remove_dir_all(&dir);
}

// Floor near the upper edge of a 0.20 m voxel (e.g. Thunder V4 at -0.39 m in cz=-2)
// must not mask live obstacles at ground_z + 0.22 m (-0.17 m) as static walls.
#[test]
fn live_overlay_keeps_obstacle_on_high_floor() {
    let dir = temp_dir("high_floor_overlay");
    let pcd = dir.join("room.pcd");
    let mut pts = Vec::new();
    for ix in -10..=10 {
        for iy in -5..=5 {
            pts.push([ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1, -0.39]);
        }
    }
    write_ascii_pcd(&pcd, &pts);

    let session = PlannerSession::new(Some(dir.join(".nav")));
    let id = MapIdentity::new("thunder_room", 1, "map");
    let cfg = test_cfg();
    session.prepare(&pcd, &id, &cfg, || false).unwrap();

    let regions = session.filter_live_obstacles_to_regions(
        "thunder_room",
        1,
        LtMlsPoint { x: -1.5, y: 0.1, z: 0.0 },
        &cfg,
        &[[0.30, 0.10, -0.17, 0.35]],
        32,
    );
    assert!(
        !regions.is_empty(),
        "live obstacle at z=-0.17 over floor z=-0.39 must not be masked by static floor"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// Low static walls in cz=-2 over a -0.39 m floor must match static voxels (not leak as live
// obstacles), and elongated live obstacle strips must split into compact <= 0.25 m half-span boxes.
#[test]
fn live_overlay_skips_low_static_wall() {
    let dir = temp_dir("low_static_wall_overlay");
    let pcd = dir.join("room.pcd");
    let mut pts = Vec::new();
    for ix in -10..=10 {
        for iy in -5..=5 {
            pts.push([ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1, -0.39]);
        }
    }
    // Low static baseboard/curb at x=0.50, y=0.10, z=-0.15 -> voxel cz = floor(-0.15/0.2 - 0.5) = -2.
    pts.push([0.50, 0.10, -0.15]);
    write_ascii_pcd(&pcd, &pts);

    let session = PlannerSession::new(Some(dir.join(".nav")));
    let id = MapIdentity::new("curb_room", 1, "map");
    let cfg = test_cfg();
    session.prepare(&pcd, &id, &cfg, || false).unwrap();

    let start = LtMlsPoint { x: -1.5, y: 0.1, z: 0.0 };
    let skipped = session.filter_live_obstacles_to_regions(
        "curb_room",
        1,
        start,
        &cfg,
        &[[0.50, 0.10, -0.15, -0.12]],
        32,
    );
    assert!(
        skipped.is_empty(),
        "static obstacle in cz=-2 must match static map and not leak: {skipped:?}"
    );

    // 1x4 elongated live obstacle strip (0.80 m long) must split into compact regions (<= 0.21 m).
    let strip = session.filter_live_obstacles_to_regions(
        "curb_room",
        1,
        start,
        &cfg,
        &[
            [0.10, -0.70, -0.15, 0.30],
            [0.30, -0.70, -0.15, 0.30],
            [0.50, -0.70, -0.15, 0.30],
            [0.70, -0.70, -0.15, 0.30],
        ],
        32,
    );
    assert!(strip.len() >= 2, "0.80 m strip must split instead of bloating into one square");
    assert!(
        strip.iter().all(|r| r.radius_xy_m <= 0.21),
        "compact live regions must cap half-span <= 0.21 m, got {strip:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}
