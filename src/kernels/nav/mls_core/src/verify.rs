//! Single-source-of-truth 3D path verification engine replacing C++ `verify_path.cpp`.
//!
//! Directly validates waypoints, swept segments, start-anchor transitions,
//! surface support, and metric step/slope limits against `PlannerState`.

use std::path::Path;

use crate::planner::{
    self, LtMlsExternalBlockedRegion, LtMlsPlannerConfig,
};
use crate::route_check::{self, LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use crate::session::{
    build_state_from_pcd, default_planner_config, pcd_voxel_resolution, require_pcd_map_path,
    SessionError,
};
use crate::{GraphConfig, PlannerState, SurfaceCell, SurfaceConfig};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TraversabilityFailure {
    None,
    OutsideBounds,
    GroundSupport,
    ExternalPreblockedBody,
    OccupiedBody,
}

impl TraversabilityFailure {
    fn as_str(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::OutsideBounds => "outside_bounds",
            Self::GroundSupport => "ground_support",
            Self::ExternalPreblockedBody => "external_preblocked_body",
            Self::OccupiedBody => "occupied_body",
        }
    }
}

/// Detailed diagnostic for one failing path segment.
#[derive(Clone, Debug)]
pub struct SegmentFailure {
    pub index: usize,
    pub reason: String,
    pub from: LtMlsPose,
    pub to: LtMlsPose,
    pub at: Option<LtMlsPose>,
    pub horizontal_m: f64,
    pub rise_m: f64,
}

/// Full verification report for a path against a prepared 3D surface map.
#[derive(Clone, Debug)]
pub struct Verification {
    pub valid: bool,
    pub route_valid: bool,
    pub route_reason: String,
    pub reason: String,
    pub point_index: usize,
    pub segment_index: usize,
    pub checked_points: usize,
    pub checked_segments: usize,
    pub resolution: f64,
    pub planning_z_resolution: f64,
    pub sweep_valid: bool,
    pub motion_diagnostic_valid: bool,
    pub sweep_failures: Vec<SegmentFailure>,
    pub motion_failures: Vec<SegmentFailure>,
}

impl Default for Verification {
    fn default() -> Self {
        Self {
            valid: false,
            route_valid: false,
            route_reason: "not_checked".to_string(),
            reason: String::new(),
            point_index: 0,
            segment_index: 0,
            checked_points: 0,
            checked_segments: 0,
            resolution: 0.0,
            planning_z_resolution: 0.0,
            sweep_valid: false,
            motion_diagnostic_valid: false,
            sweep_failures: Vec::new(),
            motion_failures: Vec::new(),
        }
    }
}

/// Default verification profile matching legacy `verify_path.cpp`'s `Args()`.
pub fn default_verify_config() -> LtMlsPlannerConfig {
    let mut cfg = default_planner_config();
    cfg.robot_radius = 0.155;
    cfg.body_clearance_below_m = 0.10;
    cfg.body_clearance_above_m = 0.10;
    cfg.ground_support = 1;
    cfg.direct_support_only = 0;
    cfg.support_depth_cells = 2;
    cfg.support_height_m = 0.35;
    cfg.support_height_tolerance_m = 0.05;
    cfg.support_patch_radius_cells = 0;
    cfg.support_patch_min_samples = 0;
    cfg.lowest_traversable_only = 0;
    cfg.max_step_height = 0.45;
    cfg.max_slope = 0.0;
    cfg
}

fn surface_below(index: &route_check::Index, x: i32, y: i32, z: i32) -> Option<i32> {
    let entries = index.surface_entries(x, y)?;
    let end = entries.partition_point(|&(sz, _)| sz <= z);
    end.checked_sub(1).map(|pos| entries[pos].0)
}

#[allow(clippy::too_many_arguments)]
fn point_failure(
    state: &PlannerState,
    index: &route_check::Index,
    bounds: Option<LtMlsMetricRegion>,
    resolution: f64,
    point: LtMlsPoint,
    yaw: f64,
    cfg: &LtMlsPlannerConfig,
    no_go: &[LtMlsMetricRegion],
    ext_regions: &[LtMlsExternalBlockedRegion],
    check_support: bool,
    check_body_collision: bool,
) -> TraversabilityFailure {
    let cell = planner::world_to_grid(point, resolution);
    if !bounds.is_some_and(|b| planner::is_inside_metric_bounds(b, cell, resolution)) {
        return TraversabilityFailure::OutsideBounds;
    }
    let reach = cfg.robot_radius + cfg.body_offset_m;
    if planner::no_go_intersects(cfg, resolution, no_go, point, point, reach)
        || planner::is_external_preblocked_at(cfg, resolution, ext_regions, point)
    {
        return TraversabilityFailure::ExternalPreblockedBody;
    }
    if check_body_collision {
        let r = resolution;
        let explicit_body = cfg.body_clearance_below_m > 0.0 || cfg.body_clearance_above_m > 0.0;
        let below = if explicit_body {
            cfg.body_clearance_below_m.max(0.0)
        } else {
            0.0
        };
        let above = if explicit_body {
            cfg.body_clearance_above_m.max(0.0)
        } else {
            cfg.robot_radius
        };
        let radius_sq = cfg.robot_radius * cfg.robot_radius;
        let signs: &[f64] = if cfg.body_offset_m > 0.0 {
            &[-1.0, 1.0]
        } else {
            &[0.0]
        };
        for &sign in signs {
            let cx = point.x + sign * cfg.body_offset_m * yaw.cos();
            let cy = point.y + sign * cfg.body_offset_m * yaw.sin();
            let gx0 = ((cx - cfg.robot_radius) / r).floor() as i32;
            let gx1 = ((cx + cfg.robot_radius) / r).floor() as i32;
            let gy0 = ((cy - cfg.robot_radius) / r).floor() as i32;
            let gy1 = ((cy + cfg.robot_radius) / r).floor() as i32;
            let gz0 = ((point.z - below) / r).floor() as i32;
            let gz1 = ((point.z + above) / r).floor() as i32;
            for gx in gx0..=gx1 {
                let dx = (f64::from(gx) * r - cx)
                    .max(0.0)
                    .max(cx - f64::from(gx + 1) * r);
                for gy in gy0..=gy1 {
                    let dy = (f64::from(gy) * r - cy)
                        .max(0.0)
                        .max(cy - f64::from(gy + 1) * r);
                    if dx * dx + dy * dy > radius_sq + 1e-9 {
                        continue;
                    }
                    let floor_z = if cfg.ground_support != 0 {
                        surface_below(index, gx, gy, cell.z)
                    } else {
                        None
                    };
                    for gz in gz0..=gz1 {
                        if let Some(fz) = floor_z {
                            if gz <= fz {
                                continue;
                            }
                        }
                        if f64::from(gz + 1) * r <= point.z - below + 1e-6
                            || f64::from(gz) * r >= point.z + above - 1e-6
                        {
                            continue;
                        }
                        if index.is_occupied(SurfaceCell::new(gx, gy, gz)) {
                            return TraversabilityFailure::OccupiedBody;
                        }
                    }
                }
            }
        }
    } else {
        let floor_z = if cfg.ground_support != 0 {
            surface_below(index, cell.x, cell.y, cell.z + 1)
        } else {
            None
        };
        if floor_z.map_or(true, |fz| cell.z > fz) && index.is_occupied(cell) {
            return TraversabilityFailure::OccupiedBody;
        }
    }
    if check_support && !planner::has_surface_support(state, cfg, resolution, bounds, point) {
        return TraversabilityFailure::GroundSupport;
    }
    TraversabilityFailure::None
}

fn segment_yaw(a: LtMlsPoint, b: LtMlsPoint, fallback: f64) -> f64 {
    if (b.x - a.x).hypot(b.y - a.y) > 1e-9 {
        (b.y - a.y).atan2(b.x - a.x)
    } else {
        fallback
    }
}

/// Verify a path against an existing [`PlannerState`] with optional no-go and
/// external blocked regions.
#[allow(clippy::too_many_arguments)]
pub fn verify_state_with_regions(
    state: &PlannerState,
    resolution: f64,
    path: &[LtMlsPose],
    cfg: &LtMlsPlannerConfig,
    no_go: &[LtMlsMetricRegion],
    ext_regions: &[LtMlsExternalBlockedRegion],
    planning_anchor: Option<LtMlsPose>,
) -> Verification {
    let mut result = Verification {
        resolution,
        planning_z_resolution: resolution,
        ..Verification::default()
    };
    if path.is_empty() || !resolution.is_finite() || resolution <= 0.0 {
        result.reason = "empty_path".to_string();
        result.route_reason = result.reason.clone();
        return result;
    }

    let bounds = planner::compute_metric_bounds(state, cfg, resolution);
    let index = state
        .geometry_index
        .get_or_init(|| route_check::Index::new(state));
    let check_body = cfg.body_collision != 0;

    let segment_sweep = |a: LtMlsPose, b: LtMlsPose| -> Result<(), (TraversabilityFailure, LtMlsPose)> {
        let length = (b.point.x - a.point.x)
            .hypot(b.point.y - a.point.y)
            .hypot(b.point.z - a.point.z);
        let fallback = if a.has_yaw != 0 {
            a.yaw
        } else if b.has_yaw != 0 {
            b.yaw
        } else {
            0.0
        };
        let yaw = segment_yaw(a.point, b.point, fallback);
        let samples = ((4.0 * length / resolution).ceil() as i32).max(1);
        for s in 0..=samples {
            let t = f64::from(s) / f64::from(samples);
            let sample = LtMlsPose {
                point: LtMlsPoint {
                    x: a.point.x + t * (b.point.x - a.point.x),
                    y: a.point.y + t * (b.point.y - a.point.y),
                    z: a.point.z + t * (b.point.z - a.point.z),
                },
                yaw,
                has_yaw: 1,
            };
            let failure = point_failure(
                state,
                index,
                bounds,
                resolution,
                sample.point,
                yaw,
                cfg,
                no_go,
                ext_regions,
                false,
                check_body,
            );
            if failure != TraversabilityFailure::None {
                return Err((failure, sample));
            }
        }
        Ok(())
    };

    if let Some(anchor) = planning_anchor {
        let first = path[0];
        let fallback = if anchor.has_yaw != 0 { anchor.yaw } else { 0.0 };
        let yaw = segment_yaw(anchor.point, first.point, fallback);
        let horiz = (first.point.x - anchor.point.x).hypot(first.point.y - anchor.point.y);
        let dz = (first.point.z - anchor.point.z).abs();
        let vertical = dz > 1e-6 && horiz <= 1e-6;
        let anchor_failure = point_failure(
            state,
            index,
            bounds,
            resolution,
            anchor.point,
            yaw,
            cfg,
            no_go,
            ext_regions,
            false,
            check_body,
        );
        if anchor_failure != TraversabilityFailure::None
            || segment_sweep(anchor, first).is_err()
            || vertical
            || !planner::metric_connection_within_limits(
                state,
                cfg,
                resolution,
                anchor.point,
                first.point,
            )
        {
            result.reason = "start_connection_failed".to_string();
            result.route_reason = result.reason.clone();
            result.point_index = 0;
            return result;
        }
    }

    for (i, &point) in path.iter().enumerate() {
        let yaw = if point.has_yaw != 0 {
            point.yaw
        } else if i + 1 < path.len() {
            segment_yaw(point.point, path[i + 1].point, 0.0)
        } else if i > 0 {
            segment_yaw(path[i - 1].point, point.point, 0.0)
        } else {
            0.0
        };
        let failure = point_failure(
            state,
            index,
            bounds,
            resolution,
            point.point,
            yaw,
            cfg,
            no_go,
            ext_regions,
            cfg.ground_support != 0 && i != 0,
            check_body,
        );
        if failure != TraversabilityFailure::None {
            result.reason = format!("point_{}", failure.as_str());
            result.route_reason = result.reason.clone();
            result.point_index = i;
            return result;
        }
        result.checked_points += 1;
    }
    result.route_valid = true;
    result.route_reason = "ok".to_string();

    for i in 0..path.len().saturating_sub(1) {
        let from = path[i];
        let to = path[i + 1];
        let horizontal = (to.point.x - from.point.x).hypot(to.point.y - from.point.y);
        let rise = (to.point.z - from.point.z).abs();
        if let Err((sweep_failure, failed_point)) = segment_sweep(from, to) {
            result.sweep_failures.push(SegmentFailure {
                index: i,
                reason: sweep_failure.as_str().to_string(),
                from,
                to,
                at: Some(failed_point),
                horizontal_m: horizontal,
                rise_m: rise,
            });
        }
        let adjacent = horizontal <= resolution * 1.5;
        let mut motion_ok = true;
        let mut reason = "slope_limit";
        if rise > 1e-6 && horizontal <= 1e-6 {
            motion_ok = false;
            reason = "vertical_transition";
        } else if adjacent {
            if !planner::metric_connection_within_limits(
                state,
                cfg,
                resolution,
                from.point,
                to.point,
            ) {
                motion_ok = false;
                reason = if cfg.max_step_height > 0.0 && rise > cfg.max_step_height + 1e-6 {
                    "step_height_limit"
                } else {
                    "slope_limit"
                };
            }
        } else if cfg.max_slope > 0.0 && rise > cfg.max_slope * horizontal + 1e-6 {
            motion_ok = false;
            reason = "slope_limit";
        }
        if !motion_ok {
            result.motion_failures.push(SegmentFailure {
                index: i,
                reason: reason.to_string(),
                from,
                to,
                at: None,
                horizontal_m: horizontal,
                rise_m: rise,
            });
        }
        result.checked_segments += 1;
    }

    result.sweep_valid = result.sweep_failures.is_empty();
    result.motion_diagnostic_valid = result.motion_failures.is_empty();
    result.valid = result.sweep_valid && result.motion_diagnostic_valid;
    result.reason = if !result.sweep_valid {
        "segment_sweep_failed"
    } else if !result.motion_diagnostic_valid {
        "segment_motion_failed"
    } else {
        "ok"
    }
    .to_string();
    if !result.sweep_valid {
        result.segment_index = result.sweep_failures[0].index;
    } else if !result.motion_diagnostic_valid {
        result.segment_index = result.motion_failures[0].index;
    }
    result
}

/// Verify a path against an existing [`PlannerState`].
pub fn verify_state(
    state: &PlannerState,
    resolution: f64,
    path: &[LtMlsPose],
    cfg: &LtMlsPlannerConfig,
    planning_anchor: Option<LtMlsPose>,
) -> Verification {
    verify_state_with_regions(state, resolution, path, cfg, &[], &[], planning_anchor)
}

/// Build a [`PlannerState`] from occupied cells and verify `path`.
pub fn verify_cells(
    occupied: &[SurfaceCell],
    resolution: f64,
    path: &[LtMlsPose],
    cfg: &LtMlsPlannerConfig,
    planning_anchor: Option<LtMlsPose>,
) -> Result<Verification, SessionError> {
    if occupied.is_empty() || !resolution.is_finite() || resolution <= 0.0 {
        return Err(SessionError(
            "occupied cell map requires non-empty cells and positive resolution".to_string(),
        ));
    }
    let (sc, gc) = planner::derive_surface_and_graph_config(cfg, resolution)
        .map_err(|code| SessionError(format!("invalid MLS surface/graph config: {code}")))?;
    let state = PlannerState::new(
        occupied.to_vec(),
        Vec::new(),
        SurfaceConfig {
            clearance_cells: sc.clearance_cells,
            closing_passes: sc.closing_passes,
            closing_radius_cells: sc.closing_radius_cells,
        },
        GraphConfig {
            node_spacing_cells: gc.node_spacing_cells,
            max_link_cells: gc.max_link_cells,
            wall_clearance_cells: gc.wall_clearance_cells,
            wall_buffer_cells: gc.wall_buffer_cells,
            wall_buffer_weight: gc.wall_buffer_weight,
            step_penalty_weight: gc.step_penalty_weight,
            max_slope: gc.max_slope,
            max_step_cells: gc.max_step_cells,
            horizontal_hop_cells: gc.horizontal_hop_cells,
        },
    );
    Ok(verify_state(&state, resolution, path, cfg, planning_anchor))
}

/// Load a `.pcd` map and verify `path` against it.
pub fn verify_pcd(
    pcd_path: impl AsRef<Path>,
    path: &[LtMlsPose],
    cfg: &LtMlsPlannerConfig,
    planning_anchor: Option<LtMlsPose>,
) -> Result<Verification, SessionError> {
    let pcd_path = pcd_path.as_ref();
    require_pcd_map_path(pcd_path)?;
    let resolution = pcd_voxel_resolution(cfg);
    let state = build_state_from_pcd(pcd_path, cfg, resolution)?;
    Ok(verify_state(&state, resolution, path, cfg, planning_anchor))
}

fn make_self_test_cells(wall: bool) -> Vec<SurfaceCell> {
    let mut occupied = Vec::new();
    for x in -10..=10 {
        for y in -10..=10 {
            occupied.push(SurfaceCell::new(x, y, -7));
        }
    }
    if wall {
        for y in -3..=3 {
            for z in -2..=4 {
                occupied.push(SurfaceCell::new(0, y, z));
            }
        }
    }
    occupied
}

fn pose(x: f64, y: f64, z: f64) -> LtMlsPose {
    LtMlsPose {
        point: LtMlsPoint { x, y, z },
        yaw: 0.0,
        has_yaw: 0,
    }
}

/// Run the full 10-case verification self-test suite, returning failed check names.
pub fn run_self_test_detailed(base_cfg: &LtMlsPlannerConfig) -> Result<(), Vec<&'static str>> {
    const RES: f64 = 0.05;
    let mut cfg = *base_cfg;
    cfg.body_collision = 1;
    cfg.robot_radius = 0.10;
    let mut clear_path = Vec::new();
    let mut blocked_path = Vec::new();
    for x in -8..=7 {
        let wx = (f64::from(x) + 0.5) * RES;
        clear_path.push(pose(wx, 0.325, 0.05));
        blocked_path.push(pose(wx, 0.025, 0.05));
    }
    let clear = verify_cells(&make_self_test_cells(false), RES, &clear_path, &cfg, None)
        .unwrap_or_default();
    let blocked = verify_cells(&make_self_test_cells(true), RES, &blocked_path, &cfg, None)
        .unwrap_or_default();

    let mut ramp = Vec::new();
    for x in -10..=10 {
        for y in -10..=10 {
            ramp.push(SurfaceCell::new(x, y, x - 7));
        }
    }
    cfg.max_slope = 0.57735;
    let mut ramp_path = Vec::new();
    for x in -8..=7 {
        ramp_path.push(pose(
            (f64::from(x) + 0.5) * RES,
            0.025,
            (f64::from(x) + 1.0) * RES,
        ));
    }
    let rising = verify_cells(&ramp, RES, &ramp_path, &cfg, None).unwrap_or_default();
    let shortcut = verify_cells(
        &make_self_test_cells(false),
        RES,
        &[clear_path[0], *clear_path.last().unwrap()],
        &cfg,
        None,
    )
    .unwrap_or_default();

    let mut corner = make_self_test_cells(false);
    for gz in -6..=4 {
        corner.push(SurfaceCell::new(-4, -1, gz));
    }
    cfg.robot_radius = 0.01;
    cfg.body_clearance_below_m = 0.01;
    cfg.body_clearance_above_m = 0.01;
    cfg.ground_support = 0;
    let sparse_clear = verify_cells(
        &make_self_test_cells(false),
        RES,
        &[clear_path[0], *clear_path.last().unwrap()],
        &cfg,
        None,
    )
    .unwrap_or_default();
    let sparse_wall = verify_cells(
        &make_self_test_cells(true),
        RES,
        &[blocked_path[0], *blocked_path.last().unwrap()],
        &cfg,
        None,
    )
    .unwrap_or_default();
    let corner_path = [
        pose(-0.175, -0.075, 0.05),
        pose(-0.175, -0.075, 0.075),
        pose(-0.125, -0.025, 0.075),
    ];
    let hidden = verify_cells(&corner, RES, &corner_path, &cfg, None).unwrap_or_default();

    cfg.robot_radius = 0.10;
    cfg.body_clearance_below_m = 0.01;
    cfg.body_clearance_above_m = 0.01;
    let blocked_anchor = pose(0.025, 0.025, 0.05);
    let bad_entry = verify_cells(
        &make_self_test_cells(true),
        RES,
        &clear_path,
        &cfg,
        Some(blocked_anchor),
    )
    .unwrap_or_default();
    let high_anchor = pose(clear_path[0].point.x, clear_path[0].point.y, 0.10);
    let vertical_entry = verify_cells(
        &make_self_test_cells(false),
        RES,
        &clear_path,
        &cfg,
        Some(high_anchor),
    )
    .unwrap_or_default();
    let free_anchor = pose(clear_path[0].point.x + 0.01, clear_path[0].point.y, 0.05);
    let free_entry = verify_cells(
        &make_self_test_cells(false),
        RES,
        &clear_path,
        &cfg,
        Some(free_anchor),
    )
    .unwrap_or_default();

    let checks: &[(&'static str, bool)] = &[
        ("clear", clear.valid && clear.route_valid),
        ("blocked", !blocked.route_valid),
        (
            "rising",
            rising.route_valid && !rising.valid && !rising.motion_diagnostic_valid,
        ),
        ("sparse_clear", sparse_clear.valid),
        (
            "sparse_wall",
            sparse_wall.route_valid && !sparse_wall.sweep_valid,
        ),
        (
            "hidden",
            hidden.route_valid
                && !hidden.sweep_valid
                && hidden.checked_segments == 2
                && hidden
                    .sweep_failures
                    .first()
                    .is_some_and(|f| f.index == 1 && f.reason == "occupied_body")
                && hidden
                    .motion_failures
                    .first()
                    .is_some_and(|f| f.index == 0)
                && hidden.reason == "segment_sweep_failed",
        ),
        ("shortcut", shortcut.valid),
        (
            "bad_entry",
            !bad_entry.valid && bad_entry.reason == "start_connection_failed",
        ),
        (
            "vertical_entry",
            !vertical_entry.valid && vertical_entry.reason == "start_connection_failed",
        ),
        ("free_entry", free_entry.valid),
    ];

    let failed: Vec<&'static str> = checks
        .iter()
        .filter_map(|&(name, ok)| (!ok).then_some(name))
        .collect();
    if failed.is_empty() {
        Ok(())
    } else {
        Err(failed)
    }
}

/// Run all 10 verification self-test checks (clear, blocked, rising, sparse_clear,
/// sparse_wall, hidden, shortcut, bad_entry, vertical_entry, free_entry).
pub fn run_self_test(base_cfg: &LtMlsPlannerConfig) -> bool {
    run_self_test_detailed(base_cfg).is_ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static VERIFY_SEQ: AtomicU64 = AtomicU64::new(0);

    // Runs all 10 legacy verify_path.cpp self-test cases through Rust PlannerState.
    #[test]
    fn verify_self_test_suite() {
        let base = default_verify_config();
        assert_eq!(run_self_test_detailed(&base), Ok(()));
        assert!(run_self_test(&base));
    }

    // Verifies verify_pcd against a real temp PCD file with clear, wall, no-go, and anchor cases.
    #[test]
    fn verify_pcd_and_policy_checks() {
        let seq = VERIFY_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "lingtu_mls_verify_{}_{seq}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let pcd = dir.join("map.pcd");
        let mut content = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
        );
        for x in -8..=8 {
            for y in -6..=6 {
                content.push_str(&format!("{} {} 0.0\n", (x as f64 + 0.5) * 0.2, (y as f64 + 0.5) * 0.2));
                if x == 0 && (-2..=2).contains(&y) {
                    for z in 1..=3 {
                        content.push_str(&format!(
                            "{} {} {}\n",
                            (x as f64 + 0.5) * 0.2,
                            (y as f64 + 0.5) * 0.2,
                            z as f64 * 0.2
                        ));
                    }
                }
            }
        }
        std::fs::write(&pcd, content).unwrap();

        let mut cfg = default_verify_config();
        cfg.body_collision = 1;
        let clear = [pose(-1.0, 0.9, 0.35), pose(1.0, 0.9, 0.35)];
        let res = verify_pcd(&pcd, &clear, &cfg, None).unwrap();
        assert!(res.valid && res.route_valid && res.checked_points == 2 && res.checked_segments == 1);

        let through_wall = [pose(-1.0, 0.1, 0.35), pose(1.0, 0.1, 0.35)];
        let wall_res = verify_pcd(&pcd, &through_wall, &cfg, None).unwrap();
        assert!(wall_res.route_valid && !wall_res.sweep_valid && wall_res.reason == "segment_sweep_failed");

        // No-go region blocks otherwise clear route.
        let state = build_state_from_pcd(&pcd, &cfg, 0.20).unwrap();
        let nogo = [LtMlsMetricRegion {
            min: LtMlsPoint { x: -0.2, y: 0.7, z: 0.0 },
            max: LtMlsPoint { x: 0.2, y: 1.1, z: 1.0 },
        }];
        let nogo_res = verify_state_with_regions(&state, 0.20, &clear, &cfg, &nogo, &[], None);
        assert!(!nogo_res.valid && !nogo_res.sweep_valid);

        // Non-.pcd rejected.
        let ot = dir.join("map.ot");
        std::fs::write(&ot, b"bad").unwrap();
        assert!(verify_pcd(&ot, &clear, &cfg, None).is_err());

        let _ = std::fs::remove_dir_all(&dir);
    }
}
