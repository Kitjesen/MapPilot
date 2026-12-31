use super::*;
use lingtu_nav_core::scan_grid::build_z_cols_u128;

// Codex P1-1 witness: stair local-detour A* must check pitched front-cylinder Z
// against dynamic predictions (body-center 0.45 m < pred.min_z 0.46 m, front ~0.524 m).
#[test]
fn detour_avoids_pitched_front_dyn() {
    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.05;
    cfg.collision_cylinder_radius_m = 0.25;
    cfg.collision_cylinder_offset_m = 0.19;
    cfg.collision_clearance_below_m = 0.10;
    cfg.collision_clearance_above_m = 0.24;
    cfg.octo_options.support_height_m = 0.35;

    let n_bits = 120 * 80 * 40;
    let bytes = (n_bits + 7) / 8;
    let meta = LocalMapMeta {
        size_x: 120,
        size_y: 80,
        size_z: 40,
        resolution_m: 0.05,
        min_xyz: [-1.0, -2.0, 0.0],
        max_xyz: [5.0, 2.0, 2.0],
        generation: 1,
        occupied_cells: 0,
        inflated_cells: 0,
        known_free_cells: 0,
        bitmap_bytes: bytes,
        hit_bounds_count: 0,
    };
    let mut cache = SceneGridCache::new(&cfg, bytes);
    cache.inflated_bits = Arc::new(vec![0u8; bytes]);
    cache.measured_bits = Arc::new(vec![0u8; bytes]);
    cache.last_prediction_mono_s = 1.0;
    cache.last_motion_stamp_s = 1.0;
    // Dynamic prediction blocking y=0 lane at z in [0.46, 0.90] (above body center 0.45 m,
    // overlapping pitched front cylinder ~0.524 m on a 23-deg stair slope).
    cache.predictions.push(LtScanPrediction {
        start_x: 0.95,
        start_y: -0.15,
        end_x: 1.05,
        end_y: 0.15,
        radius: 0.25,
        min_z: 0.46,
        max_z: 0.90,
    });

    let geofence = GeofenceStore::new(None);
    let start = [0.0, 0.0, 0.45];
    let target = [2.0, 0.0, 1.30];
    let path = cache
        .plan_local_detour_with_budget(
            meta,
            None,
            start,
            0.0,
            target,
            &geofence,
            true,
            1.0,
            4000,
            0.25,
        )
        .expect("detour should route laterally around pitched-front dynamic prediction");
    let max_abs_y = path.iter().map(|p| p[1].abs()).fold(0.0_f64, f64::max);
    assert!(
        max_abs_y > 0.30,
        "stair detour walked through pitched-front dynamic obstacle (max_abs_y={max_abs_y:.3}, path={path:?})"
    );
}

// `path_segment_blocked` checks classified obstacle layers when present so clean treads
// do not replan on raw inflated bits, while real obstacles and raw fallback still block.
#[test]
fn path_segment_uses_obs_layers() {
    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.05;
    cfg.collision_cylinder_radius_m = 0.25;
    cfg.collision_cylinder_offset_m = 0.19;
    cfg.collision_clearance_below_m = 0.10;
    cfg.collision_clearance_above_m = 0.24;
    cfg.octo_options.support_height_m = 0.35;

    let (sx, sy, sz, res) = (80usize, 40usize, 40usize, 0.05_f64);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let meta = LocalMapMeta {
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution_m: res,
        min_xyz: [-1.0, -1.0, -0.20],
        max_xyz: [3.0, 1.0, 1.80],
        generation: 1,
        occupied_cells: 0,
        inflated_cells: 0,
        known_free_cells: 0,
        bitmap_bytes: bytes,
        hit_bounds_count: 0,
    };
    let set_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
        let lin = iz * plane + iy * sx + ix;
        buf[lin >> 3] |= 1u8 << (lin & 7);
    };
    let mut inf = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let fz = ((0.025 - meta.min_xyz[2]) / res).floor() as usize;
    let bx = ((0.90 - meta.min_xyz[0]) / res).floor() as usize;
    for ix in 0..sx {
        for iy in 6..34 {
            set_bit(&mut sup, ix, iy, fz);
        }
    }
    for iy in 14..26 {
        for iz in fz..(fz + 10) {
            set_bit(&mut inf, bx, iy, iz);
        }
    }
    let sh = cfg.body_profile_3d().support_height_m;
    let mut cache = SceneGridCache::new(&cfg, bytes);
    cache.inflated_bits = Arc::new(inf);
    cache.measured_bits = Arc::new(vec![0u8; bytes]);
    let geofence = GeofenceStore::new(None);
    let start = [0.0, 0.0, 0.025 + sh];
    let wps = [[0.0, 0.0, 0.025 + sh], [1.6, 0.0, 0.025 + sh]];

    assert!(
        cache.path_segment_blocked(meta, None, start, 0.0, &wps, 0, 2.0, &geofence, false, 1.0),
        "raw fallback without surface layers must flag inflated voxels"
    );

    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    cache.support_bits = Arc::new(sup);
    cache.obstacle_bits = Arc::new(obs.clone());
    cache.known_free_bits = Arc::new(kf);
    cache.support_z_cols = Arc::new(sup_cols);
    cache.obstacle_z_cols = Arc::new(obs_cols);
    assert!(
        !cache.path_segment_blocked(meta, None, start, 0.0, &wps, 0, 2.0, &geofence, false, 1.0),
        "classified clean tread must not trigger path_segment_blocked"
    );

    set_bit(&mut obs, bx, 20, fz + 8);
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    cache.obstacle_bits = Arc::new(obs);
    cache.obstacle_z_cols = Arc::new(obs_cols);
    assert!(
        cache.path_segment_blocked(meta, None, start, 0.0, &wps, 0, 2.0, &geofence, false, 1.0),
        "real obstacle in obstacle_bits must trigger path_segment_blocked"
    );
}

// Bug 2: confirmed drop-off (`SupportQuery::Blocked`) must remain blocked during
// stair-slope local detours instead of being downgraded to free air, and target
// clearance must check the path approach yaw rather than fixed initial robot_yaw.
#[test]
fn detour_blocks_stair_cliff() {
    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.05;
    cfg.collision_cylinder_radius_m = 0.25;
    cfg.collision_cylinder_offset_m = 0.19;
    cfg.collision_clearance_below_m = 0.10;
    cfg.collision_clearance_above_m = 0.24;
    cfg.octo_options.support_height_m = 0.35;

    let (sx, sy, sz, res) = (120usize, 80usize, 48usize, 0.05_f64);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let meta = LocalMapMeta {
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution_m: res,
        min_xyz: [-1.0, -2.0, -0.40],
        max_xyz: [5.0, 2.0, 2.00],
        generation: 1,
        occupied_cells: 0,
        inflated_cells: 0,
        known_free_cells: 0,
        bitmap_bytes: bytes,
        hit_bounds_count: 0,
    };
    let set_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
        let lin = iz * plane + iy * sx + ix;
        buf[lin >> 3] |= 1u8 << (lin & 7);
    };
    let mut sup = vec![0u8; bytes];
    let obs = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    let slope = 0.425_f64; // rises +0.85 m over 2.0 m -> stair_slope = true
    for ix in 0..sx {
        let wx = meta.min_xyz[0] + (ix as f64 + 0.5) * res;
        let floor_z = (wx.max(0.0) * slope).min(1.40);
        let iz_f = ((floor_z - meta.min_xyz[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
        let in_cliff = (0.75..=1.25).contains(&wx);
        for iy in 0..sy {
            if in_cliff {
                for iz in 0..iz_f.saturating_sub(6) {
                    set_bit(&mut kf, ix, iy, iz);
                }
            } else {
                set_bit(&mut sup, ix, iy, iz_f);
            }
        }
    }
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

    let sh = cfg.body_profile_3d().support_height_m;
    let mut cache = SceneGridCache::new(&cfg, bytes);
    cache.inflated_bits = Arc::new(vec![0u8; bytes]);
    cache.measured_bits = Arc::new(vec![0u8; bytes]);
    cache.support_bits = Arc::new(sup);
    cache.obstacle_bits = Arc::new(obs);
    cache.known_free_bits = Arc::new(kf);
    cache.support_z_cols = Arc::new(sup_cols);
    cache.obstacle_z_cols = Arc::new(obs_cols);

    let geofence = GeofenceStore::new(None);
    let start = [0.0, 0.0, sh];
    let target = [2.0, 0.0, 0.85 + sh];
    let res_blocked = cache.plan_local_detour_with_budget(
        meta, None, start, 0.0, target, &geofence, false, 1.0, 4000, 0.25,
    );
    assert!(
        res_blocked.is_none(),
        "wall-to-wall confirmed cliff on stair slope must not be downgraded to free air: {res_blocked:?}"
    );
}

// Bug 2b: target_occ checks the detour's approach heading instead of initial robot_yaw.
#[test]
fn detour_target_approach_yaw() {
    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.05;
    cfg.collision_cylinder_radius_m = 0.22;
    cfg.collision_cylinder_offset_m = 0.24;
    cfg.lower_body_half_length_m = 0.50;
    cfg.lower_body_half_width_m = 0.22;
    cfg.collision_clearance_below_m = 0.10;
    cfg.collision_clearance_above_m = 0.30;
    cfg.octo_options.support_height_m = 0.35;

    let (sx, sy, sz, res) = (100usize, 100usize, 32usize, 0.05_f64);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let meta = LocalMapMeta {
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution_m: res,
        min_xyz: [-1.5, -1.5, -0.20],
        max_xyz: [3.5, 3.5, 1.40],
        generation: 1,
        occupied_cells: 0,
        inflated_cells: 0,
        known_free_cells: 0,
        bitmap_bytes: bytes,
        hit_bounds_count: 0,
    };
    let set_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
        let lin = iz * plane + iy * sx + ix;
        buf[lin >> 3] |= 1u8 << (lin & 7);
    };
    let mut sup = vec![0u8; bytes];
    let mut obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let fz = ((0.0 - meta.min_xyz[2]) / res).round() as usize;
    for ix in 0..sx {
        for iy in 0..sy {
            set_bit(&mut sup, ix, iy, fz);
        }
    }
    // Narrow +Y corridor (walls at x = +-0.38 for y in [1.10, 2.30]): fits width=0.22
    // along approach yaw +pi/2, but collides with length=0.50 at initial robot_yaw=0.0.
    let wx_l = ((-0.38 - meta.min_xyz[0]) / res).floor() as usize;
    let wx_r = ((0.38 - meta.min_xyz[0]) / res).floor() as usize;
    let wy0 = ((1.10 - meta.min_xyz[1]) / res).floor() as usize;
    let wy1 = ((2.30 - meta.min_xyz[1]) / res).floor() as usize;
    for iy in wy0..=wy1 {
        for iz in (fz + 2)..(fz + 12) {
            set_bit(&mut obs, wx_l, iy, iz);
            set_bit(&mut obs, wx_r, iy, iz);
        }
    }
    // Small obstacle at (0.0, 0.55) so straight shortcut does not fire and A* runs.
    let bx = ((0.0 - meta.min_xyz[0]) / res).floor() as usize;
    let by = ((0.55 - meta.min_xyz[1]) / res).floor() as usize;
    for iz in (fz + 2)..(fz + 12) {
        set_bit(&mut obs, bx, by, iz);
    }

    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let sh = cfg.body_profile_3d().support_height_m;
    let mut cache = SceneGridCache::new(&cfg, bytes);
    cache.inflated_bits = Arc::new(vec![0u8; bytes]);
    cache.measured_bits = Arc::new(vec![0u8; bytes]);
    cache.support_bits = Arc::new(sup);
    cache.obstacle_bits = Arc::new(obs.clone());
    cache.known_free_bits = Arc::new(kf);
    cache.support_z_cols = Arc::new(sup_cols);
    cache.obstacle_z_cols = Arc::new(obs_cols);

    let geofence = GeofenceStore::new(None);
    let start = [0.0, 0.0, sh];
    // Pick target = 1.92 m so it stays > 0.08 m past the last 0.25 m thinned waypoint.
    let target = [0.0, 1.92, sh];
    let path = cache
        .plan_local_detour_with_budget(
            meta, None, start, 0.0, target, &geofence, false, 1.0, 4000, 0.25,
        )
        .expect("detour into +Y corridor should succeed");
    let last = *path.last().unwrap();
    assert!(
        (last[0] - target[0]).hypot(last[1] - target[1]) < 1e-6,
        "target clear at +pi/2 approach yaw (blocked at robot_yaw=0) must append exact target, got {last:?}"
    );

    // Now add a back wall at y = 2.28 (0.36 m past target): clear at yaw=0.0 (width=0.22),
    // blocked at approach yaw +pi/2 (length=0.50). Target must NOT be appended.
    let back_y = ((2.28 - meta.min_xyz[1]) / res).floor() as usize;
    for ix in wx_l..=wx_r {
        for iz in (fz + 2)..(fz + 12) {
            set_bit(&mut obs, ix, back_y, iz);
        }
    }
    let mut obs_cols2 = Vec::new();
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols2);
    cache.obstacle_bits = Arc::new(obs);
    cache.obstacle_z_cols = Arc::new(obs_cols2);
    cache.last_map_gen = u64::MAX;
    if let Some(path2) = cache.plan_local_detour_with_budget(
        meta, None, start, 0.0, target, &geofence, false, 1.0, 4000, 0.25,
    ) {
        let last2 = *path2.last().unwrap();
        assert!(
            (last2[0] - target[0]).hypot(last2[1] - target[1]) > 0.02,
            "target blocked at +pi/2 approach yaw must not append exact target, got {last2:?}"
        );
    }
}

// ObstacleScene3D must keep span_xy a multiple of 8 so LocalObstacleMap fast paths stay enabled.
#[test]
fn span_xy_eight_aligned() {
    for res in [0.04, 0.05, 0.08, 0.10, 0.15, 0.20] {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = res;
        let scene = ObstacleScene3D::new(&cfg);
        let meta = scene.local_map.meta();
        assert_eq!(meta.size_x % 8, 0, "size_x={} not 8-aligned at res={res}", meta.size_x);
        assert_eq!(meta.size_y % 8, 0, "size_y={} not 8-aligned at res={res}", meta.size_y);
        if (res - 0.08).abs() < 1e-9 {
            assert_eq!(meta.size_x, 136);
        }
    }
}

// PlanJobQueue must apply coalesced ClearObserved before PlanGoal/PlanWaypointChain and PlanQuery.
#[test]
fn plan_queue_priority_coalesce() {
    let mut q = PlanJobQueue::default();
    let col = |x: f64| ObservedClearColumn {
        x,
        y: 0.0,
        floor_z: 0.0,
        clear_min_z: 0.1,
        clear_max_z: 1.0,
    };
    let id = MlsMapIdentity::new("m1", 1, "map");
    let opts = default_planner_config();
    let zero_pose = mls_pose([0.0, 0.0, 0.35], 0.0);

    q.push(PlanWorkerJob::ClearObserved {
        map_id: "m1".into(),
        content_epoch: 1,
        columns: vec![col(1.0)],
    });
    q.push(PlanWorkerJob::PlanQuery {
        request_id: "q1".into(),
        map_path: PathBuf::from("m.pcd"),
        identity: id.clone(),
        start: zero_pose,
        goal: zero_pose,
        options: opts,
        no_go: Vec::new(),
        live_obstacles: Vec::new(),
        terrain_semantics: None,
    });
    q.push(PlanWorkerJob::ClearObserved {
        map_id: "m1".into(),
        content_epoch: 1,
        columns: vec![col(2.0), col(3.0)],
    });
    q.push(PlanWorkerJob::PlanGoal {
        goal_epoch: 7,
        task_id: "t1".into(),
        request_id: "g1".into(),
        map_path: PathBuf::from("m.pcd"),
        identity: id,
        start: zero_pose,
        goal: zero_pose,
        options: opts,
        no_go: Vec::new(),
        temporary_overlay: TemporaryOverlay::default(),
        live_obstacles: Vec::new(),
        terrain_semantics: None,
        cancel: Arc::new(AtomicBool::new(false)),
    });

    match q.pop_next() {
        Some(PlanWorkerJob::ClearObserved { columns, .. }) => assert_eq!(columns.len(), 3),
        _ => panic!("expected coalesced ClearObserved first"),
    }
    assert!(matches!(q.pop_next(), Some(PlanWorkerJob::PlanGoal { goal_epoch: 7, .. })));
    assert!(matches!(q.pop_next(), Some(PlanWorkerJob::PlanQuery { ref request_id, .. }) if request_id == "q1"));
    assert!(q.pop_next().is_none());
}

// Startup or map-switch Prewarm must run before queued ClearObserved so cleared columns
// are applied onto the prepared target map instead of being discarded.
#[test]
fn prewarm_runs_before_clear_observed() {
    let mut q = PlanJobQueue::default();
    let col = |x: f64| ObservedClearColumn {
        x,
        y: 0.0,
        floor_z: 0.0,
        clear_min_z: 0.22,
        clear_max_z: 0.99,
    };
    let id = MlsMapIdentity::new("m2", 2, "map");
    let opts = default_planner_config();
    let zero_pose = mls_pose([0.0, 0.0, 0.35], 0.0);

    q.push(PlanWorkerJob::PlanQuery {
        request_id: "q1".into(),
        map_path: PathBuf::from("m2.pcd"),
        identity: id.clone(),
        start: zero_pose,
        goal: zero_pose,
        options: opts,
        no_go: Vec::new(),
        live_obstacles: Vec::new(),
        terrain_semantics: None,
    });
    q.push(PlanWorkerJob::ClearObserved {
        map_id: "m2".into(),
        content_epoch: 2,
        columns: vec![col(1.0)],
    });
    q.push(PlanWorkerJob::Prewarm {
        request_id: "pw1".into(),
        map_path: PathBuf::from("m2.pcd"),
        identity: id.clone(),
        options: opts,
    });
    q.push(PlanWorkerJob::PlanGoal {
        goal_epoch: 9,
        task_id: "t2".into(),
        request_id: "g2".into(),
        map_path: PathBuf::from("m2.pcd"),
        identity: id,
        start: zero_pose,
        goal: zero_pose,
        options: opts,
        no_go: Vec::new(),
        temporary_overlay: TemporaryOverlay::default(),
        live_obstacles: Vec::new(),
        terrain_semantics: None,
        cancel: Arc::new(AtomicBool::new(false)),
    });
    q.push(PlanWorkerJob::ClearObserved {
        map_id: "m2".into(),
        content_epoch: 2,
        columns: vec![col(2.0)],
    });

    assert!(matches!(q.pop_next(), Some(PlanWorkerJob::Prewarm { ref request_id, .. }) if request_id == "pw1"));
    match q.pop_next() {
        Some(PlanWorkerJob::ClearObserved { map_id, content_epoch, columns }) => {
            assert_eq!(map_id, "m2");
            assert_eq!(content_epoch, 2);
            assert_eq!(columns.len(), 2);
        }
        _ => panic!("expected coalesced ClearObserved immediately after Prewarm"),
    }
    assert!(matches!(q.pop_next(), Some(PlanWorkerJob::PlanGoal { goal_epoch: 9, .. })));
    assert!(matches!(q.pop_next(), Some(PlanWorkerJob::PlanQuery { ref request_id, .. }) if request_id == "q1"));
    assert!(q.pop_next().is_none());
}

// SceneGridCache keeps DynAStar unallocated on startup and on unobstructed corridors,
// allocating its search pool lazily only when a corridor obstacle requires A*.
#[test]
fn lazy_dyn_astar_direct_corridor() {
    let cfg = NavdConfig::default();
    let (sx, sy, sz, res) = (80usize, 80usize, 24usize, 0.08_f64);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let meta = LocalMapMeta {
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution_m: res,
        min_xyz: [-1.0, -3.2, -0.20],
        max_xyz: [5.4, 3.2, 1.72],
        generation: 1,
        occupied_cells: 0,
        inflated_cells: 0,
        known_free_cells: 0,
        bitmap_bytes: bytes,
        hit_bounds_count: 0,
    };
    let mut cache = SceneGridCache::new(&cfg, bytes);
    assert!(cache.dyn_astar.is_none());

    let geofence = GeofenceStore::new(None);
    let start = [0.0, 0.0, 0.35];
    let target = [2.0, 0.0, 0.35];
    let direct = cache
        .plan_local_detour_with_budget(
            meta, None, start, 0.0, target, &geofence, false, 1.0, 600, 0.05,
        )
        .expect("open corridor succeeds via direct fast-path");
    assert!(cache.dyn_astar.is_none(), "open corridor must not allocate DynAStar");
    assert!((direct.last().unwrap()[0] - target[0]).abs() < 1e-6);

    // Place an inflated pillar blocking the straight chord around x = 1.0, y = 0.0.
    let mut inf = vec![0u8; bytes];
    let px = ((1.0 - meta.min_xyz[0]) / res).floor() as usize;
    let py = ((0.0 - meta.min_xyz[1]) / res).floor() as usize;
    for ix in (px - 2)..=(px + 2) {
        for iy in (py - 3)..=(py + 3) {
            for iz in 3..12 {
                let lin = iz * plane + iy * sx + ix;
                inf[lin >> 3] |= 1u8 << (lin & 7);
            }
        }
    }
    cache.inflated_bits = Arc::new(inf);
    cache.last_map_gen = u64::MAX;
    let detour = cache
        .plan_local_detour_with_budget(
            meta, None, start, 0.0, target, &geofence, false, 1.0, 1200, 0.10,
        )
        .expect("blocked corridor detours via lazy DynAStar");
    assert!(cache.dyn_astar.is_some(), "blocked corridor must lazily initialize DynAStar");
    assert!(detour.iter().map(|p| p[1].abs()).fold(0.0_f64, f64::max) > 0.15);
}

// Both ObstacleScene3D and AsyncObstacleScene must attach a valid SupportSurfaceCache
// when surface layers are active, and glass overlay points must appear in obs_z_cols
// and SupportSurfaceCache::obs_block4_z.
#[test]
fn support_cache_wired_scenes() {
    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.08;
    cfg.sensor_offset_z_m = 0.35;
    cfg.octo_options.support_height_m = 0.35;

    let mut pts = Vec::new();
    for ix in -12..=18 {
        for iy in -10..=10 {
            pts.push([ix as f32 * 0.08, iy as f32 * 0.08, 0.0]);
        }
    }
    let mut data = Vec::with_capacity(pts.len() * 12);
    for p in &pts {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
    }
    let cloud = msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time { sec: 1, nanosec: 0 },
            frame_id: "map".into(),
        },
        height: 1,
        width: pts.len() as u32,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: (pts.len() * 12) as u32,
        data,
        is_dense: true,
    };

    let pos = [0.0, 0.0, 0.35];
    let geofence = GeofenceStore::new(None);

    // 1. Sync ObstacleScene3D attaches valid SupportSurfaceCache.
    let mut sync_scene = ObstacleScene3D::new(&cfg);
    sync_scene.ingest_cloud(pos, &cloud, 1.0, 1.0);
    sync_scene.with_grid_view(pos, 0.0, &geofence, false, |view| {
        let v = view.expect("sync view");
        assert!(v.has_surface_layers());
        let sc = v.support_cache.expect("sync scene must attach SupportSurfaceCache");
        assert!(sc.is_valid_for(v.grid));
        assert!(sc.obs_block4_z.iter().all(|&b| b == 0), "flat floor has no obstacles");
    });

    // 2. Glass overlay points stamp into obstacle_z_cols and SupportSurfaceCache::obs_block4_z.
    let meta = sync_scene.local_map.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    let mut sup = Vec::new();
    let mut obs = Vec::new();
    let mut kf = Vec::new();
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    let glass_pts = [[1.0, 0.0, 0.35], [1.0, 0.0, 0.45]];
    let has_ov = pack_local_map_with_overlays(
        &mut sync_scene.local_map,
        &mut sync_scene.classifier,
        &mut sync_scene.scratch_raw_meas,
        &mut sync_scene.scratch_meas_cols,
        &mut sync_scene.scratch_kf_cols,
        &mut sync_scene.scratch_rf_cols,
        sync_scene.surface_cfg,
        pos,
        &[],
        &glass_pts,
        &mut inf,
        &mut meas,
        &mut sup,
        &mut obs,
        &mut kf,
        &mut sup_cols,
        &mut obs_cols,
    );
    assert!(has_ov);
    let mut ref_obs_cols = Vec::new();
    let mut ref_sup_cols = Vec::new();
    build_z_cols_u128(&obs, meta.size_x, meta.size_y, meta.size_z, &mut ref_obs_cols);
    build_z_cols_u128(&sup, meta.size_x, meta.size_y, meta.size_z, &mut ref_sup_cols);
    assert_eq!(obs_cols, ref_obs_cols, "glass obs_z_cols must match obstacle_bits");
    assert_eq!(sup_cols, ref_sup_cols, "glass sup_z_cols must match support_bits");
    assert!(obs_cols.iter().any(|&c| c != 0), "glass barrier must populate obs_z_cols");
    let g_grid = sync_scene.grid.cached_grid.as_ref().expect("cached grid");
    let mut g_cache = SupportSurfaceCache::new();
    g_cache.rebuild_into(g_grid, &sup_cols, &obs_cols, &kf);
    assert!(
        g_cache.obs_block4_z.iter().any(|&b| b != 0),
        "glass barrier must appear in SupportSurfaceCache::obs_block4_z"
    );

    // 3. AsyncObstacleScene publishes and attaches valid SupportSurfaceCache.
    let mut async_scene = AsyncObstacleScene::new(&cfg);
    async_scene.submit_cloud_transformed(pos, cloud, None, None, 1.0, 1.0);
    let deadline = std::time::Instant::now() + Duration::from_secs(2);
    while std::time::Instant::now() < deadline && async_scene.last_cloud_mono_s() != Some(1.0) {
        async_scene.poll_snapshot();
        thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(async_scene.last_cloud_mono_s(), Some(1.0));
    async_scene.with_grid_view(pos, 0.0, &geofence, false, |view| {
        let v = view.expect("async view");
        assert!(v.has_surface_layers());
        let sc = v.support_cache.expect("async scene must attach SupportSurfaceCache");
        assert!(sc.is_valid_for(v.grid));
    });
}

// Column extractors must sample at 0.10 m resolution so adjacent 0.10 m indoor MLS cells
// are both populated instead of leaving a 0.20 m checkerboard gap.
#[test]
fn extract_cols_use_ten_cm_res() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let origin = [0.0, 0.0, 0.35];

    let mut pts = Vec::new();
    // Flat floor along corridor + wall at x=2.0 spanning y in [-0.30, 0.30], z in [0.25, 0.75].
    for ix in 4..=40 {
        for iy in -8..=8 {
            pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0_f32]);
        }
    }
    for iy in -6..=6 {
        for iz in 5..=15 {
            pts.push([2.0_f32, iy as f32 * 0.05, iz as f32 * 0.05]);
        }
    }
    let mut data = Vec::with_capacity(pts.len() * 12);
    for p in &pts {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
    }
    let cloud = msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time { sec: 1, nanosec: 0 },
            frame_id: "map".into(),
        },
        height: 1,
        width: pts.len() as u32,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: (pts.len() * 12) as u32,
        data,
        is_dense: true,
    };

    scene.ingest_cloud(origin, &cloud, 1.0, 1.0);

    let obs_cols = scene.live_obstacle_columns();
    let has_obs_y0 = obs_cols.iter().any(|c| (c[0] - 2.05).abs() < 0.06 && (c[1] - 0.05).abs() < 0.02);
    let has_obs_y1 = obs_cols.iter().any(|c| (c[0] - 2.05).abs() < 0.06 && (c[1] - 0.15).abs() < 0.02);
    assert!(
        has_obs_y0 && has_obs_y1,
        "live_obstacle_columns must populate adjacent 0.10 m cells (y=0.05, 0.15): {obs_cols:?}"
    );

    let clear_cols = scene.extract_observed_clear_columns(origin, 0.0);
    let has_clr_x0 = clear_cols.iter().any(|c| (c.x - 0.95).abs() < 0.02 && (c.y - 0.05).abs() < 0.02);
    let has_clr_x1 = clear_cols.iter().any(|c| (c.x - 1.05).abs() < 0.02 && (c.y - 0.05).abs() < 0.02);
    assert!(
        has_clr_x0 && has_clr_x1,
        "extract_observed_clear_columns must populate adjacent 0.10 m cells (x=0.95, 1.05): count={}",
        clear_cols.len()
    );
}
