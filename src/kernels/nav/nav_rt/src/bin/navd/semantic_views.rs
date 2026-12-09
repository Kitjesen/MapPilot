//! Native `/nav/semantic/views/request` candidate generation on live 3D/exploration maps.

use std::f64::consts::PI;

use lingtu_explore_core_rs::{
    analyze_frontiers, cell_to_world, world_to_cell, GridView, LtExploreCell, LtExplorePose2D,
    CELL_FREE, CELL_OCCUPIED, CELL_UNKNOWN,
};

use super::*;

#[derive(Clone, Debug)]
struct RankedSemanticView {
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    score: f64,
    route_cost_m: f64,
    visible_cells: u32,
}

fn ray_has_obstacle(grid: &GridView<'_>, x0: f64, y0: f64, x1: f64, y1: f64) -> bool {
    let Some(start) = world_to_cell(grid, x0, y0) else {
        return true;
    };
    let Some(end) = world_to_cell(grid, x1, y1) else {
        return true;
    };
    let mut x = start.col;
    let mut y = start.row;
    let dx = (end.col - x).abs();
    let sx = if x < end.col { 1 } else { -1 };
    let dy = -(end.row - y).abs();
    let sy = if y < end.row { 1 } else { -1 };
    let mut err = dx + dy;
    loop {
        if (x != start.col || y != start.row)
            && (x != end.col || y != end.row)
            && (!grid.in_bounds(y, x) || grid.at(y, x) == CELL_OCCUPIED)
        {
            return true;
        }
        if x == end.col && y == end.row {
            return false;
        }
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x += sx;
        }
        if e2 <= dx {
            err += dx;
            y += sy;
        }
    }
}

fn grid_from_execution(
    grid: &msg::ExplorationExecutionGrid,
    risk_stop: f64,
) -> Result<(Vec<i8>, usize, usize, f64, f64, f64), &'static str> {
    let w = grid.info.width as usize;
    let h = grid.info.height as usize;
    let res = grid.info.resolution as f64;
    if w < 3 || h < 3 || !res.is_finite() || res <= 0.0 || grid.occupancy.len() != w * h {
        return Err("invalid_execution_grid");
    }
    let risk_limit = (risk_stop.clamp(0.0, 1.0) * 100.0).round() as u8;
    let has_cost = grid.terrain_cost.len() == w * h;
    let mut cells = Vec::with_capacity(w * h);
    for (idx, &occ) in grid.occupancy.iter().enumerate() {
        let mapped = match occ {
            0 => {
                if has_cost && risk_limit > 0 && grid.terrain_cost[idx] >= risk_limit {
                    CELL_OCCUPIED
                } else {
                    CELL_FREE
                }
            }
            255 => CELL_UNKNOWN,
            _ => CELL_OCCUPIED,
        };
        cells.push(mapped);
    }
    Ok((cells, w, h, res, grid.info.origin.position.x, grid.info.origin.position.y))
}

fn split_wide_clusters(
    clusters: &[lingtu_explore_core_rs::FrontierCluster],
    grid: &GridView<'_>,
    robot_xy: [f64; 2],
    min_cluster_cells: usize,
) -> Vec<Vec<LtExploreCell>> {
    let mut out = Vec::new();
    let sector_w = PI / 4.0;
    for cluster in clusters {
        if cluster.cells.len() <= 14 {
            out.push(cluster.cells.clone());
            continue;
        }
        let mut buckets: [Vec<LtExploreCell>; 8] = std::array::from_fn(|_| Vec::new());
        for &cell in &cluster.cells {
            let (px, py) = cell_to_world(grid, cell.row, cell.col);
            let ang = (py - robot_xy[1]).atan2(px - robot_xy[0]);
            let sec = (((ang + PI) / sector_w).floor() as isize).rem_euclid(8) as usize;
            buckets[sec].push(cell);
        }
        let mut added = false;
        for bucket in buckets {
            if bucket.len() >= min_cluster_cells {
                out.push(bucket);
                added = true;
            }
        }
        if !added {
            out.push(cluster.cells.clone());
        }
    }
    out
}

fn count_visible_unknown_cells(
    grid: &GridView<'_>,
    cand_x: f64,
    cand_y: f64,
    cand_yaw: f64,
    cam_range: f64,
    half_fov: f64,
    old_views: &[msg::SemanticCameraView],
) -> u32 {
    let Some(center_cell) = world_to_cell(grid, cand_x, cand_y) else {
        return 0;
    };
    let r_cells = (cam_range / grid.resolution).ceil() as i32;
    let r_lo = (center_cell.row - r_cells).max(0);
    let r_hi = (center_cell.row + r_cells).min(grid.height - 1);
    let c_lo = (center_cell.col - r_cells).max(0);
    let c_hi = (center_cell.col + r_cells).min(grid.width - 1);
    let mut visible = 0u32;
    for row in r_lo..=r_hi {
        for col in c_lo..=c_hi {
            if grid.at(row, col) != CELL_UNKNOWN {
                continue;
            }
            let (ux, uy) = cell_to_world(grid, row, col);
            let d = (ux - cand_x).hypot(uy - cand_y);
            if !(0.4..=cam_range).contains(&d) {
                continue;
            }
            let ang_err = normalize_angle((uy - cand_y).atan2(ux - cand_x) - cand_yaw).abs();
            if ang_err > half_fov || ray_has_obstacle(grid, cand_x, cand_y, ux, uy) {
                continue;
            }
            let covered = old_views.iter().any(|ov| {
                let ov_range = if ov.range_m.is_finite() && ov.range_m > 0.5 {
                    ov.range_m
                } else {
                    cam_range
                };
                let ov_half = 0.5
                    * if ov.horizontal_fov_rad.is_finite() && ov.horizontal_fov_rad > 0.2 {
                        ov.horizontal_fov_rad
                    } else {
                        2.0 * half_fov
                    };
                let od = (ux - ov.x).hypot(uy - ov.y);
                od <= ov_range
                    && normalize_angle((uy - ov.y).atan2(ux - ov.x) - ov.yaw).abs() <= ov_half
                    && !ray_has_obstacle(grid, ov.x, ov.y, ux, uy)
            });
            if !covered {
                visible += 1;
            }
        }
    }
    visible
}

pub(super) fn compute_semantic_view_candidates(
    grid: &msg::ExplorationExecutionGrid,
    pose_pos: [f64; 3],
    pose_yaw: f64,
    risk_stop: f64,
    camera_range_m: f64,
    camera_horizontal_fov_rad: f64,
    old_views: &[msg::SemanticCameraView],
    geofence: &GeofenceStore,
    scene: &mut AsyncObstacleScene,
) -> Result<(Vec<msg::SemanticViewCandidate>, bool), &'static str> {
    if !grid.terrain_risk_ready {
        eprintln!("[semantic_views] not ready: terrain_risk_ready=false");
        return Err("semantic_search_inputs_not_ready");
    }
    let (mut cells, w, h, res, ox, oy) = grid_from_execution(grid, risk_stop)?;

    // Clear the LiDAR self-filter/downward blind spot under the robot so Dijkstra
    // reaches surrounding free ground without modifying any obstacle cells.
    let rc_opt = {
        let probe_view = GridView {
            width: w as i32,
            height: h as i32,
            resolution: res,
            origin_x: ox,
            origin_y: oy,
            cells: &cells,
        };
        world_to_cell(&probe_view, pose_pos[0], pose_pos[1])
    };
    let blindspot_r = (0.8 / res).ceil() as isize;
    if let Some(rc) = rc_opt {
        for dr in -blindspot_r..=blindspot_r {
            for dc in -blindspot_r..=blindspot_r {
                let nr = rc.row as isize + dr;
                let nc = rc.col as isize + dc;
                if nr >= 0 && nc >= 0 && (nr as usize) < h && (nc as usize) < w {
                    let wx = ox + (nc as f64 + 0.5) * res;
                    let wy = oy + (nr as f64 + 0.5) * res;
                    if (wx - pose_pos[0]).hypot(wy - pose_pos[1]) <= 0.8 {
                        let idx = (nr as usize) * w + (nc as usize);
                        if cells[idx] == CELL_UNKNOWN {
                            cells[idx] = CELL_FREE;
                        }
                    }
                }
            }
        }
    }

    let mut seed_pose = [pose_pos[0], pose_pos[1]];
    if let Some(rc) = rc_opt {
        let ridx = (rc.row as usize) * w + (rc.col as usize);
        if cells[ridx] == CELL_UNKNOWN {
            cells[ridx] = CELL_FREE;
        } else if cells[ridx] == CELL_OCCUPIED {
            let max_ring = (1.6 / res).ceil().clamp(1.0, 8.0) as isize;
            let mut best_dist = f64::INFINITY;
            let mut snapped = None;
            for r in 1..=max_ring {
                for dr in -r..=r {
                    for dc in -r..=r {
                        if dr.abs() != r && dc.abs() != r {
                            continue;
                        }
                        let nr = rc.row as isize + dr;
                        let nc = rc.col as isize + dc;
                        if nr >= 0 && nc >= 0 && (nr as usize) < h && (nc as usize) < w {
                            let idx = (nr as usize) * w + (nc as usize);
                            if cells[idx] == CELL_FREE {
                                let sx = ox + (nc as f64 + 0.5) * res;
                                let sy = oy + (nr as f64 + 0.5) * res;
                                let d = (sx - pose_pos[0]).hypot(sy - pose_pos[1]);
                                if d <= 1.6 && d < best_dist {
                                    best_dist = d;
                                    snapped = Some([sx, sy]);
                                }
                            }
                        }
                    }
                }
                if snapped.is_some() {
                    break;
                }
            }
            if let Some(s) = snapped {
                seed_pose = s;
            }
        }
    }

    let free_count = cells.iter().filter(|&&c| c == CELL_FREE).count();
    if free_count < 16 {
        eprintln!(
            "[semantic_views] not ready: terrain_ready={} free_count={} reachable=0 clusters=0 raw=0 chosen=0",
            grid.terrain_risk_ready, free_count
        );
        return Err("semantic_search_inputs_not_ready");
    }

    let grid_view = GridView {
        width: w as i32,
        height: h as i32,
        resolution: res,
        origin_x: ox,
        origin_y: oy,
        cells: &cells,
    };
    let analysis = analyze_frontiers(
        &grid_view,
        LtExplorePose2D {
            x: seed_pose[0],
            y: seed_pose[1],
            yaw: pose_yaw,
        },
        4,
        8192,
        128,
        &mut || false,
    );
    if !analysis.valid || analysis.reachable_free_cells < 8 {
        eprintln!(
            "[semantic_views] not ready: terrain_ready={} free_count={} valid={} reachable={} clusters={} raw=0 chosen=0",
            grid.terrain_risk_ready,
            free_count,
            analysis.valid,
            analysis.reachable_free_cells,
            analysis.clusters.len()
        );
        return Err("semantic_search_inputs_not_ready");
    }
    if analysis.clusters.is_empty() {
        if analysis.reachable_free_cells >= 25 {
            eprintln!(
                "[semantic_views] exhausted: terrain_ready={} free_count={} reachable={} clusters=0 raw=0 chosen=0",
                grid.terrain_risk_ready, free_count, analysis.reachable_free_cells
            );
            return Ok((Vec::new(), true));
        }
        eprintln!(
            "[semantic_views] not ready: terrain_ready={} free_count={} reachable={} clusters=0 raw=0 chosen=0",
            grid.terrain_risk_ready, free_count, analysis.reachable_free_cells
        );
        return Err("semantic_search_inputs_not_ready");
    }

    let cluster_count = analysis.clusters.len();
    let sub_clusters = split_wide_clusters(&analysis.clusters, &grid_view, [pose_pos[0], pose_pos[1]], 4);
    let cam_range = if camera_range_m.is_finite() {
        camera_range_m.clamp(2.0, 12.0)
    } else {
        8.0
    };
    let half_fov = 0.5
        * if camera_horizontal_fov_rad.is_finite() {
            camera_horizontal_fov_rad.clamp(0.4, 2.5)
        } else {
            1.1
        };

    let mut raw = Vec::new();
    for cluster_cells in sub_clusters {
        let mut sx = 0.0;
        let mut sy = 0.0;
        let mut reach_count = 0usize;
        for &c in &cluster_cells {
            let idx = grid_view.index(c.row, c.col);
            if analysis.reachable[idx] != 0 && analysis.travel_distance_m[idx].is_finite() {
                let (wx, wy) = cell_to_world(&grid_view, c.row, c.col);
                sx += wx;
                sy += wy;
                reach_count += 1;
            }
        }
        if reach_count < 4 {
            continue;
        }
        let mx = sx / (reach_count as f64);
        let my = sy / (reach_count as f64);

        let mut best_cell = None;
        let mut best_err = f64::INFINITY;
        for &c in &cluster_cells {
            let idx = grid_view.index(c.row, c.col);
            if analysis.reachable[idx] == 0 || !analysis.travel_distance_m[idx].is_finite() {
                continue;
            }
            let (wx, wy) = cell_to_world(&grid_view, c.row, c.col);
            let err = (wx - mx).hypot(wy - my);
            if err < best_err {
                best_err = err;
                best_cell = Some((c, wx, wy, analysis.travel_distance_m[idx]));
            }
        }
        let Some((cand_cell, cx, cy, route_cost_m)) = best_cell else {
            continue;
        };
        if !(1.2..=40.0).contains(&route_cost_m) {
            continue;
        }
        if geofence.violated_zone(cx, cy).is_some() {
            continue;
        }

        // Face mean unknown direction around candidate so camera sweeps into unexplored interior.
        let look_cells = (3.0 / res).ceil() as i32;
        let mut ux_sum = 0.0;
        let mut uy_sum = 0.0;
        for rr in (cand_cell.row - look_cells).max(0)..=(cand_cell.row + look_cells).min(grid_view.height - 1) {
            for cc in (cand_cell.col - look_cells).max(0)..=(cand_cell.col + look_cells).min(grid_view.width - 1) {
                if grid_view.at(rr, cc) == CELL_UNKNOWN {
                    let (ux, uy) = cell_to_world(&grid_view, rr, cc);
                    let d = (ux - cx).hypot(uy - cy);
                    if d > 0.1 && d <= 3.0 {
                        ux_sum += (ux - cx) / d;
                        uy_sum += (uy - cy) / d;
                    }
                }
            }
        }
        let cand_yaw = if ux_sum.hypot(uy_sum) > 1e-6 {
            uy_sum.atan2(ux_sum)
        } else {
            (cy - pose_pos[1]).atan2(cx - pose_pos[0])
        };

        if (cx - pose_pos[0]).hypot(cy - pose_pos[1]) <= 5.0 {
            let clear_3d = scene.with_grid_view(pose_pos, pose_yaw, geofence, false, |view| {
                view.is_none_or(|g| g.pose_clear([cx, cy, pose_pos[2]], cand_yaw))
            });
            if !clear_3d {
                continue;
            }
        }

        let visible_cells = count_visible_unknown_cells(
            &grid_view,
            cx,
            cy,
            cand_yaw,
            cam_range,
            half_fov,
            old_views,
        );
        let near_visited = old_views
            .iter()
            .any(|ov| (cx - ov.x).hypot(cy - ov.y) < 2.0);
        if near_visited && visible_cells < 8 {
            continue;
        }

        let score = (visible_cells.max(1) as f64) * (reach_count.min(60) as f64)
            / (1.0 + 0.18 * route_cost_m);
        raw.push(RankedSemanticView {
            x: cx,
            y: cy,
            z: pose_pos[2],
            yaw: cand_yaw,
            score,
            route_cost_m,
            visible_cells,
        });
    }

    raw.sort_by(|a, b| b.score.total_cmp(&a.score));

    // Keep at least 4 local openings (<= 14 m route cost) before filling remaining slots up to 12.
    let mut chosen: Vec<RankedSemanticView> = Vec::new();
    for item in &raw {
        if item.route_cost_m > 14.0 {
            continue;
        }
        if chosen
            .iter()
            .any(|c| (item.x - c.x).hypot(item.y - c.y) < 2.2)
        {
            continue;
        }
        chosen.push(item.clone());
        if chosen.len() >= 4 {
            break;
        }
    }
    for item in &raw {
        if chosen.len() >= 12 {
            break;
        }
        if chosen
            .iter()
            .any(|c| (item.x - c.x).hypot(item.y - c.y) < 2.2)
        {
            continue;
        }
        chosen.push(item.clone());
    }
    chosen.sort_by(|a, b| b.score.total_cmp(&a.score));

    let exhaustion = chosen.is_empty();
    if exhaustion {
        if analysis.reachable_free_cells < 25 {
            eprintln!(
                "[semantic_views] not ready: terrain_ready={} free_count={} reachable={} clusters={} raw={} chosen=0",
                grid.terrain_risk_ready,
                free_count,
                analysis.reachable_free_cells,
                cluster_count,
                raw.len()
            );
            return Err("semantic_search_inputs_not_ready");
        }
        eprintln!(
            "[semantic_views] exhausted: terrain_ready={} free_count={} reachable={} clusters={} raw={} chosen=0",
            grid.terrain_risk_ready,
            free_count,
            analysis.reachable_free_cells,
            cluster_count,
            raw.len()
        );
    }
    let out = chosen
        .into_iter()
        .map(|item| msg::SemanticViewCandidate {
            position: msg::Point {
                x: item.x,
                y: item.y,
                z: item.z,
            },
            yaw: item.yaw,
            score: item.score,
            route_cost_m: item.route_cost_m,
            visible_cells: item.visible_cells,
        })
        .collect();
    Ok((out, exhaustion))
}

impl NavdRuntime {
    pub(super) fn handle_semantic_view_request(
        &mut self,
        req: &msg::SemanticViewRequest,
        mono_s: f64,
        res_pub: &lingtu_zenoh_bus::TypedPublisher<msg::SemanticViewResult>,
    ) {
        let mut reply = msg::SemanticViewResult {
            header: now_header(&self.map_frame),
            request_id: req.request_id.clone(),
            boot_id: self.boot_id.clone(),
            map_id: self.map_id.clone(),
            map_content_epoch: self.map_content_epoch,
            frame_epoch: self.semantic_view_frame_epoch,
            reference_z: self.pose.map(|(p, _)| p[2]).unwrap_or(0.0),
            available: false,
            geometry_exhausted: false,
            reason: String::new(),
            candidates: Vec::new(),
        };

        if !req.boot_id.is_empty() && req.boot_id != self.boot_id {
            reply.reason = "boot_id_mismatch".to_owned();
            let _ = res_pub.publish(&reply);
            return;
        }
        if req.map_id != self.map_id || req.map_content_epoch != self.map_content_epoch {
            reply.reason = "map_identity_mismatch".to_owned();
            let _ = res_pub.publish(&reply);
            return;
        }
        if req.frame_epoch > 0 && req.frame_epoch != self.semantic_view_frame_epoch {
            reply.reason = "frame_epoch_mismatch".to_owned();
            let _ = res_pub.publish(&reply);
            return;
        }
        let Some((pose_pos, pose_yaw)) = self.pose else {
            reply.reason = "semantic_search_inputs_not_ready".to_owned();
            let _ = res_pub.publish(&reply);
            return;
        };
        let max_age_s = self.cfg.segment_map_max_age_s.max(5.0);
        let Some((grid, grid_at)) = self.exec_grid.as_ref() else {
            reply.reason = "semantic_search_inputs_not_ready".to_owned();
            let _ = res_pub.publish(&reply);
            return;
        };
        if mono_s - *grid_at > max_age_s {
            reply.reason = "semantic_search_inputs_not_ready".to_owned();
            let _ = res_pub.publish(&reply);
            return;
        }

        match compute_semantic_view_candidates(
            grid,
            pose_pos,
            pose_yaw,
            self.cfg.segment_risk_stop,
            req.camera_range_m,
            req.camera_horizontal_fov_rad,
            &req.views,
            &self.geofence,
            &mut self.scene,
        ) {
            Ok((candidates, exhausted)) => {
                reply.available = true;
                reply.geometry_exhausted = exhausted;
                reply.reason = if exhausted {
                    "no_reachable_frontiers".to_owned()
                } else {
                    "ok".to_owned()
                };
                reply.candidates = candidates;
            }
            Err(reason) => {
                reply.available = false;
                reply.reason = reason.to_owned();
            }
        }
        let _ = res_pub.publish(&reply);
    }
}
