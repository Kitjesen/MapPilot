use super::*;

fn load_guides_into_scratch(
    sc: &mut OptScratch,
    cols: usize,
    pair_offsets: &[i32],
    base_dirs: &[f64],
) {
    sc.base_points.resize_with(cols, Vec::new);
    sc.directions.resize_with(cols, Vec::new);
    sc.flag_temp.resize(cols, false);
    for i in 0..cols {
        sc.base_points[i].clear();
        sc.directions[i].clear();
        sc.flag_temp[i] = false;
        if i + 1 < pair_offsets.len() {
            let p_start = pair_offsets[i].max(0) as usize;
            let p_end = pair_offsets[i + 1].max(0) as usize;
            for p in p_start..p_end {
                let off = 6 * p;
                if off + 6 > base_dirs.len() {
                    break;
                }
                sc.base_points[i].push([base_dirs[off], base_dirs[off + 1], base_dirs[off + 2]]);
                sc.directions[i].push([
                    base_dirs[off + 3],
                    base_dirs[off + 4],
                    base_dirs[off + 5],
                ]);
            }
        }
    }
    sync_flat_guides(sc, cols);
}

fn sync_flat_guides(sc: &mut OptScratch, cols: usize) {
    sc.flat_pair_offsets.resize(cols + 1, 0);
    sc.flat_base_dirs.clear();
    for i in 0..cols {
        sc.flat_pair_offsets[i] = (sc.flat_base_dirs.len() / 6) as i32;
        let pairs = sc.directions[i].len().min(sc.base_points[i].len());
        for j in 0..pairs {
            let bp = sc.base_points[i][j];
            let dir = sc.directions[i][j];
            sc.flat_base_dirs
                .extend_from_slice(&[bp[0], bp[1], bp[2], dir[0], dir[1], dir[2]]);
        }
    }
    sc.flat_pair_offsets[cols] = (sc.flat_base_dirs.len() / 6) as i32;
}

fn sync_flag_temp_u8(sc: &mut OptScratch, cols: usize) {
    sc.flag_temp_u8.resize(cols, 0);
    for i in 0..cols {
        sc.flag_temp_u8[i] = u8::from(sc.flag_temp.get(i).copied().unwrap_or(false));
    }
}

fn capture_rebound_yaws(
    sc: &mut OptScratch,
    points: &[f64],
    cols: usize,
    interval: f64,
    heading_preview_time_s: f64,
    grid: Option<&ScanGridView<'_>>,
    allow_guided: bool,
) {
    sc.rebound_yaws.resize(cols, 0.0);
    sc.rebound_preview_yaws.resize(cols, 0.0);
    sc.rebound_measured.resize(cols, 0);
    let fixed_heading = grid.is_some_and(|g| g.has_fixed_body_heading());
    let lookahead_cols = if fixed_heading {
        0
    } else {
        preview_col_step(heading_preview_time_s, interval, cols)
    };
    for i in 0..cols {
        let yaw_tangent = estimate_control_point_yaw(points, cols, i);
        sc.rebound_yaws[i] = yaw_tangent;
        sc.rebound_preview_yaws[i] = preview_col_yaw(points, cols, i, lookahead_cols, yaw_tangent);
        let enabled = sc.directions[i].is_empty()
            || (allow_guided
                && grid.is_some_and(|g| g.cylinder_occupancy(pt3(points, i), yaw_tangent) == 0));
        sc.rebound_measured[i] = u8::from(enabled);
    }
}

#[allow(clippy::too_many_arguments)]
fn run_astar_append(
    astar_internal: &mut DynAStar,
    astar_inited: &mut bool,
    cb_path: &mut Vec<[f64; 3]>,
    grid: &ScanGridView<'_>,
    astar: &mut AStarBackend<'_>,
    step_size: f64,
    start: [f64; 3],
    end: [f64; 3],
    pts_out: &mut Vec<[f64; 3]>,
    offsets_out: &mut Vec<usize>,
) -> (i32, usize) {
    match astar {
        AStarBackend::Direct(engine) => {
            let ret = engine.search_with_grid(step_size, start, end, *grid, None);
            if ret != LT_SCAN_ASTAR_SUCCESS {
                return (ret, 0);
            }
            let path = engine.path();
            if path.len() < 2 {
                return (ret, path.len());
            }
            pts_out.extend_from_slice(path);
            offsets_out.push(pts_out.len());
            (ret, path.len())
        }
        AStarBackend::Callback(cb) => {
            cb_path.clear();
            let ret = cb(step_size, start, end, cb_path);
            if ret != LT_SCAN_ASTAR_SUCCESS {
                return (ret, 0);
            }
            if cb_path.len() < 2 {
                return (ret, cb_path.len());
            }
            pts_out.extend_from_slice(cb_path);
            offsets_out.push(pts_out.len());
            (ret, cb_path.len())
        }
        AStarBackend::Workspace => {
            if !*astar_inited {
                astar_internal.init_pool([100, 100, 100]);
                *astar_inited = true;
            }
            let ret = astar_internal.search_with_grid(step_size, start, end, *grid, None);
            if ret != LT_SCAN_ASTAR_SUCCESS {
                return (ret, 0);
            }
            let path = astar_internal.path();
            if path.len() < 2 {
                return (ret, path.len());
            }
            pts_out.extend_from_slice(path);
            offsets_out.push(pts_out.len());
            (ret, path.len())
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn check_collision_and_rebound(
    sc: &mut OptScratch,
    points: &[f64],
    cols: usize,
    order: usize,
    grid: &ScanGridView<'_>,
    astar: &mut AStarBackend<'_>,
    force_stop_type: &Cell<u8>,
    out: &mut LtScanOptSolveOutput,
) -> bool {
    let end_idx = cols - order;
    let resolution = grid.effective_resolution();
    let mut segment_ids: Vec<(usize, usize)> = Vec::new();
    let mut flag_new_obs_valid = false;
    let mut first_occ_pos = [0.0_f64; 3];
    let mut first_occ_state = 0i32;

    let i_end = end_idx - (end_idx - order) / 3;
    let mut i = order.saturating_sub(1);
    while i <= i_end {
        let p_i = pt3(points, i);
        let collision_state = grid.cylinder_occupancy(p_i, estimate_control_point_yaw(points, cols, i));
        let mut occ = collision_state != 0;

        if occ {
            for k in 0..sc.directions[i].len() {
                let diff = sub3(p_i, sc.base_points[i][k]);
                if dot3(diff, sc.directions[i][k]) < resolution {
                    occ = false;
                    break;
                }
            }
        }

        if occ {
            if !flag_new_obs_valid {
                first_occ_pos = p_i;
                first_occ_state = collision_state;
            }
            flag_new_obs_valid = true;

            let mut in_id = 0usize;
            let mut j_back = i as isize - 1;
            while j_back >= 0 {
                let jb = j_back as usize;
                let b_occ = grid.cylinder_occupancy(
                    pt3(points, jb),
                    estimate_control_point_yaw(points, cols, jb),
                ) != 0;
                if !b_occ {
                    in_id = jb;
                    break;
                }
                j_back -= 1;
            }

            let mut out_id = cols;
            let mut j_fwd = i + 1;
            while j_fwd < cols {
                let f_occ = grid.cylinder_occupancy(
                    pt3(points, j_fwd),
                    estimate_control_point_yaw(points, cols, j_fwd),
                ) != 0;
                if !f_occ {
                    out_id = j_fwd;
                    break;
                }
                j_fwd += 1;
            }
            if j_fwd >= cols {
                out.reason_code = LT_SCAN_OPT_REASON_COLLISION_NO_FREE_EXIT;
                out.collision_valid = 1;
                out.collision_position = p_i;
                out.collision_time_s = -1.0;
                out.collision_state = collision_state;
                force_stop_type.set(FORCE_STOP_ERROR);
                return false;
            }

            segment_ids.push((in_id, out_id));
            // Match C++ `i = j + 1;` followed by `for (...; ++i)` increment.
            i = j_fwd + 2;
            continue;
        }
        i += 1;
    }

    if !flag_new_obs_valid {
        return false;
    }

    sc.rebound_path_offsets.clear();
    sc.rebound_path_offsets.push(0);
    sc.rebound_path_pts.clear();
    let mut seg_idx = 0usize;
    while seg_idx < segment_ids.len() {
        let in_pt = pt3(points, segment_ids[seg_idx].0);
        let out_pt = pt3(points, segment_ids[seg_idx].1);
        let (ret, path_len) = run_astar_append(
            &mut sc.astar,
            &mut sc.astar_inited,
            &mut sc.astar_cb_path,
            grid,
            astar,
            resolution,
            in_pt,
            out_pt,
            &mut sc.rebound_path_pts,
            &mut sc.rebound_path_offsets,
        );
        if ret == LT_SCAN_ASTAR_SUCCESS {
            if path_len < 2 {
                segment_ids.remove(seg_idx);
                continue;
            }
            seg_idx += 1;
        } else if ret == LT_SCAN_ASTAR_SEARCH_ERROR && seg_idx + 1 < segment_ids.len() {
            segment_ids[seg_idx].1 = segment_ids[seg_idx + 1].1;
            segment_ids.remove(seg_idx + 1);
        } else {
            segment_ids.remove(seg_idx);
        }
    }

    let mut added_guide = false;
    let path_count = sc.rebound_path_offsets.len().saturating_sub(1);
    for (idx, &(seg_first, seg_second)) in segment_ids.iter().enumerate() {
        if idx >= path_count {
            continue;
        }
        let p_start = sc.rebound_path_offsets[idx];
        let p_end = sc.rebound_path_offsets[idx + 1];
        if p_end < p_start + 2 {
            continue;
        }
        let path = &sc.rebound_path_pts[p_start..p_end];

        // Step 1
        for j in seg_first..=seg_second {
            sc.flag_temp[j] = false;
        }

        // Step 2
        let mut got_intersection_id: isize = -1;
        for j in (seg_first + 1)..seg_second {
            let mut intersection_found = false;
            let ctrl_pts_law = sub3(pt3(points, j + 1), pt3(points, j - 1));
            let mut intersection_point = [0.0_f64; 3];
            let mut astar_id: isize = (path.len() / 2) as isize;
            let p_j = pt3(points, j);
            let mut val = dot3(sub3(path[astar_id as usize], p_j), ctrl_pts_law);
            let last_val = val;

            while astar_id >= 0 && (astar_id as usize) < path.len() {
                let last_astar_id = astar_id as usize;
                if val >= 0.0 {
                    astar_id -= 1;
                } else {
                    astar_id += 1;
                }
                if astar_id < 0 || (astar_id as usize) >= path.len() {
                    break;
                }
                let cur_id = astar_id as usize;
                val = dot3(sub3(path[cur_id], p_j), ctrl_pts_law);

                if val * last_val <= 0.0 && (val.abs() > 0.0 || last_val.abs() > 0.0) {
                    let seg_vec = sub3(path[cur_id], path[last_astar_id]);
                    let denom = dot3(ctrl_pts_law, seg_vec);
                    if denom.abs() < 1e-8 {
                        break;
                    }
                    let t = dot3(ctrl_pts_law, sub3(p_j, path[cur_id])) / denom;
                    intersection_point = [
                        path[cur_id][0] + seg_vec[0] * t,
                        path[cur_id][1] + seg_vec[1] * t,
                        path[cur_id][2] + seg_vec[2] * t,
                    ];
                    intersection_found = true;
                    break;
                }
            }

            if intersection_found {
                let diff = sub3(intersection_point, p_j);
                let length = norm3(diff);
                if length > 1e-5 {
                    let yaw_j = estimate_control_point_yaw(points, cols, j);
                    let mut a = length;
                    while a >= 0.0 {
                        let frac = a / length;
                        let sample_pt = [
                            frac * intersection_point[0] + (1.0 - frac) * p_j[0],
                            frac * intersection_point[1] + (1.0 - frac) * p_j[1],
                            frac * intersection_point[2] + (1.0 - frac) * p_j[2],
                        ];
                        let occ = grid.cylinder_occupancy(sample_pt, yaw_j) != 0;
                        if occ || a < resolution {
                            if occ {
                                a += resolution;
                            }
                            let f2 = a / length;
                            let bp = [
                                f2 * intersection_point[0] + (1.0 - f2) * p_j[0],
                                f2 * intersection_point[1] + (1.0 - f2) * p_j[1],
                                f2 * intersection_point[2] + (1.0 - f2) * p_j[2],
                            ];
                            sc.base_points[j].push(bp);
                            sc.directions[j].push(normalize3(diff));
                            sc.flag_temp[j] = true;
                            got_intersection_id = j as isize;
                            break;
                        }
                        a -= resolution;
                    }
                }
            }
        }

        // Step 3
        if got_intersection_id >= 0 {
            added_guide = true;
            let gid = got_intersection_id as usize;
            for j in (gid + 1)..=seg_second {
                if !sc.flag_temp[j] {
                    if let (Some(&bp), Some(&dir)) =
                        (sc.base_points[j - 1].last(), sc.directions[j - 1].last())
                    {
                        sc.base_points[j].push(bp);
                        sc.directions[j].push(dir);
                    }
                }
            }
            for j in (seg_first..gid).rev() {
                if !sc.flag_temp[j] {
                    if let (Some(&bp), Some(&dir)) =
                        (sc.base_points[j + 1].last(), sc.directions[j + 1].last())
                    {
                        sc.base_points[j].push(bp);
                        sc.directions[j].push(dir);
                    }
                }
            }
        }
    }

    sync_flat_guides(sc, cols);
    if !added_guide {
        let has_any_guide = (order..end_idx).any(|idx| !sc.directions[idx].is_empty());
        if !has_any_guide {
            out.reason_code = LT_SCAN_OPT_REASON_ASTAR_SEARCH_FAILED;
            out.collision_valid = 1;
            out.collision_position = first_occ_pos;
            out.collision_time_s = -1.0;
            out.collision_state = first_occ_state;
            force_stop_type.set(FORCE_STOP_ERROR);
            return false;
        }
    }

    force_stop_type.set(FORCE_STOP_REBOUND);
    true
}

/// Exact port of `BsplineOptimizer::initControlPoints` running chord sampling,
/// segment detection, A* search, obstacle surface back-trace, guide propagation,
/// and guide flattening in one pass inside `OptScratch`.
#[allow(clippy::too_many_arguments)]
fn init_control_points_in_scratch(
    sc: &mut OptScratch,
    init_points: &[f64],
    cps_points: &[f64],
    cols: usize,
    order: usize,
    flag_first_init: bool,
    grid: &ScanGridView<'_>,
    astar: &mut AStarBackend<'_>,
) {
    sc.init_path_offsets.clear();
    sc.init_path_offsets.push(0);
    sc.init_path_pts.clear();

    if flag_first_init {
        sc.base_points.resize_with(cols, Vec::new);
        sc.directions.resize_with(cols, Vec::new);
        sc.flag_temp.resize(cols, false);
        for i in 0..cols {
            sc.base_points[i].clear();
            sc.directions[i].clear();
            sc.flag_temp[i] = false;
        }
    } else {
        if sc.base_points.len() < cols {
            sc.base_points.resize_with(cols, Vec::new);
        }
        if sc.directions.len() < cols {
            sc.directions.resize_with(cols, Vec::new);
        }
        if sc.flag_temp.len() < cols {
            sc.flag_temp.resize(cols, false);
        }
    }

    const ENOUGH_INTERVAL: i32 = 2;
    let resolution = grid.effective_resolution();
    if !resolution.is_finite()
        || resolution <= 0.0
        || cols == 0
        || init_points.len() < 3 * cols
        || cps_points.len() < 3 * cols
    {
        sync_flat_guides(sc, cols);
        sync_flag_temp_u8(sc, cols);
        return;
    }

    let mut in_id: isize = -1;
    let mut out_id: isize = -1;
    let mut segment_ids: Vec<(usize, usize)> = Vec::new();
    let mut same_occ_state_times = ENOUGH_INTERVAL + 1;
    let mut last_occ = false;
    let mut flag_got_start = false;
    let mut flag_got_end = false;
    let mut flag_got_end_maybe = false;

    let cols_i = cols as isize;
    let order_i = order as isize;
    let i_end = cols_i - order_i - (cols_i - 2 * order_i) / 3;
    if order >= 1 && i_end >= order_i && (i_end as usize) < cols {
        for i in order..=(i_end as usize) {
            // Sample each control-point chord at <= resolution/2; global endpoint chord
            // collapses on U-turns or closed loops and can skip interior obstacles.
            let p_prev = pt3(init_points, i - 1);
            let p_cur = pt3(init_points, i);
            let seg_len = norm3(sub3(p_cur, p_prev));
            let steps = ((2.0 * seg_len / resolution).ceil() as usize).max(1);
            let sample_yaw = estimate_segment_yaw(p_prev, p_cur);
            for k in 0..=steps {
                let a = 1.0 - (k as f64) / (steps as f64);
                let sample_pt = [
                    a * p_prev[0] + (1.0 - a) * p_cur[0],
                    a * p_prev[1] + (1.0 - a) * p_cur[1],
                    a * p_prev[2] + (1.0 - a) * p_cur[2],
                ];
                let occ = grid.cylinder_occupancy(sample_pt, sample_yaw) != 0;

                if occ && !last_occ {
                    if same_occ_state_times > ENOUGH_INTERVAL || i == order {
                        in_id = (i as isize) - 1;
                        flag_got_start = true;
                    }
                    same_occ_state_times = 0;
                    flag_got_end_maybe = false;
                } else if !occ && last_occ {
                    out_id = i as isize;
                    flag_got_end_maybe = true;
                    same_occ_state_times = 0;
                } else {
                    same_occ_state_times += 1;
                }

                if flag_got_end_maybe
                    && (same_occ_state_times > ENOUGH_INTERVAL || i == cols - order)
                {
                    flag_got_end_maybe = false;
                    flag_got_end = true;
                }

                last_occ = occ;

                if flag_got_start && flag_got_end {
                    flag_got_start = false;
                    flag_got_end = false;
                    if in_id >= 0 && out_id >= in_id && (out_id as usize) < cols {
                        segment_ids.push((in_id as usize, out_id as usize));
                    }
                }
            }
        }
    }

    for &(seg_in, seg_out) in &segment_ids {
        let (ret, path_len) = run_astar_append(
            &mut sc.astar,
            &mut sc.astar_inited,
            &mut sc.astar_cb_path,
            grid,
            astar,
            resolution,
            pt3(init_points, seg_in),
            pt3(init_points, seg_out),
            &mut sc.init_path_pts,
            &mut sc.init_path_offsets,
        );
        if ret != LT_SCAN_ASTAR_SUCCESS || path_len < 2 {
            sync_flat_guides(sc, cols);
            sync_flag_temp_u8(sc, cols);
            return;
        }
    }

    let path_count = sc.init_path_offsets.len().saturating_sub(1);
    for (idx, &(seg_first, seg_second)) in segment_ids.iter().enumerate() {
        if idx >= path_count {
            continue;
        }
        let p_start = sc.init_path_offsets[idx];
        let p_end = sc.init_path_offsets[idx + 1];
        if p_end < p_start + 2 {
            continue;
        }
        let path = &sc.init_path_pts[p_start..p_end];

        for j in seg_first..=seg_second {
            sc.flag_temp[j] = false;
        }

        let mut got_intersection_id: isize = -1;
        for j in (seg_first + 1)..seg_second {
            let mut intersection_found = false;
            let ctrl_pts_law = sub3(pt3(cps_points, j + 1), pt3(cps_points, j - 1));
            let mut intersection_point = [0.0_f64; 3];
            let mut astar_id: isize = (path.len() / 2) as isize;
            let p_j = pt3(cps_points, j);
            let mut val = dot3(sub3(path[astar_id as usize], p_j), ctrl_pts_law);
            let last_val = val;

            while astar_id >= 0 && (astar_id as usize) < path.len() {
                let last_astar_id = astar_id as usize;
                if val >= 0.0 {
                    astar_id -= 1;
                } else {
                    astar_id += 1;
                }
                if astar_id < 0 || (astar_id as usize) >= path.len() {
                    break;
                }
                let cur_id = astar_id as usize;
                val = dot3(sub3(path[cur_id], p_j), ctrl_pts_law);

                if val * last_val <= 0.0 && (val.abs() > 0.0 || last_val.abs() > 0.0) {
                    let seg_vec = sub3(path[cur_id], path[last_astar_id]);
                    let denom = dot3(ctrl_pts_law, seg_vec);
                    if denom.abs() < 1e-8 {
                        break;
                    }
                    let t = dot3(ctrl_pts_law, sub3(p_j, path[cur_id])) / denom;
                    intersection_point = [
                        path[cur_id][0] + seg_vec[0] * t,
                        path[cur_id][1] + seg_vec[1] * t,
                        path[cur_id][2] + seg_vec[2] * t,
                    ];
                    intersection_found = true;
                    break;
                }
            }

            if intersection_found {
                let diff = sub3(intersection_point, p_j);
                let length = norm3(diff);
                if length > 1e-5 {
                    let yaw_j = estimate_control_point_yaw(cps_points, cols, j);
                    let mut a = length;
                    while a >= 0.0 {
                        let frac = a / length;
                        let sample_pt = [
                            frac * intersection_point[0] + (1.0 - frac) * p_j[0],
                            frac * intersection_point[1] + (1.0 - frac) * p_j[1],
                            frac * intersection_point[2] + (1.0 - frac) * p_j[2],
                        ];
                        let occ = grid.cylinder_occupancy(sample_pt, yaw_j) != 0;
                        if occ || a < resolution {
                            if occ {
                                a += resolution;
                            }
                            let f2 = a / length;
                            let bp = [
                                f2 * intersection_point[0] + (1.0 - f2) * p_j[0],
                                f2 * intersection_point[1] + (1.0 - f2) * p_j[1],
                                f2 * intersection_point[2] + (1.0 - f2) * p_j[2],
                            ];
                            sc.base_points[j].push(bp);
                            sc.directions[j].push(normalize3(diff));
                            sc.flag_temp[j] = true;
                            got_intersection_id = j as isize;
                            break;
                        }
                        a -= resolution;
                    }
                }
            }
        }

        // Corner case: short segment (length == 1)
        if seg_second == seg_first + 1 {
            let p_first = pt3(cps_points, seg_first);
            let p_second = pt3(cps_points, seg_second);
            let ctrl_pts_law = sub3(p_second, p_first);
            let middle_point = [
                0.5 * (p_second[0] + p_first[0]),
                0.5 * (p_second[1] + p_first[1]),
                0.5 * (p_second[2] + p_first[2]),
            ];
            let mut astar_id: isize = (path.len() / 2) as isize;
            let mut val = dot3(sub3(path[astar_id as usize], middle_point), ctrl_pts_law);
            let last_val = val;

            while astar_id >= 0 && (astar_id as usize) < path.len() {
                let last_astar_id = astar_id as usize;
                if val >= 0.0 {
                    astar_id -= 1;
                } else {
                    astar_id += 1;
                }
                if astar_id < 0 || (astar_id as usize) >= path.len() {
                    break;
                }
                let cur_id = astar_id as usize;
                val = dot3(sub3(path[cur_id], middle_point), ctrl_pts_law);

                if val * last_val <= 0.0 && (val.abs() > 0.0 || last_val.abs() > 0.0) {
                    let seg_vec = sub3(path[cur_id], path[last_astar_id]);
                    let denom = dot3(ctrl_pts_law, seg_vec);
                    if denom.abs() < 1e-8 {
                        break;
                    }
                    let t = dot3(ctrl_pts_law, sub3(middle_point, path[cur_id])) / denom;
                    let intersection_point = [
                        path[cur_id][0] + seg_vec[0] * t,
                        path[cur_id][1] + seg_vec[1] * t,
                        path[cur_id][2] + seg_vec[2] * t,
                    ];
                    let diff = sub3(intersection_point, middle_point);
                    if norm3(diff) > 0.01 {
                        sc.flag_temp[seg_first] = true;
                        sc.base_points[seg_first].push(p_first);
                        sc.directions[seg_first].push(normalize3(diff));
                        got_intersection_id = seg_first as isize;
                    }
                    break;
                }
            }
        }

        if got_intersection_id >= 0 {
            let gid = got_intersection_id as usize;
            for j in (gid + 1)..=seg_second {
                if !sc.flag_temp[j] {
                    if let (Some(&bp), Some(&dir)) =
                        (sc.base_points[j - 1].last(), sc.directions[j - 1].last())
                    {
                        sc.base_points[j].push(bp);
                        sc.directions[j].push(dir);
                    }
                }
            }
            for j in (seg_first..gid).rev() {
                if !sc.flag_temp[j] {
                    if let (Some(&bp), Some(&dir)) =
                        (sc.base_points[j + 1].last(), sc.directions[j + 1].last())
                    {
                        sc.base_points[j].push(bp);
                        sc.directions[j].push(dir);
                    }
                }
            }
        }
    }

    sync_flat_guides(sc, cols);
    sync_flag_temp_u8(sc, cols);
}

/// Public entry for `BsplineOptimizer::initControlPoints`, populating `ws`
/// with flattened guides, `flag_temp`, and A* segment paths.
#[allow(clippy::too_many_arguments)]
pub fn init_control_points(
    init_points: &[f64],
    cps_points: &[f64],
    cols: usize,
    order: usize,
    flag_first_init: bool,
    existing_pair_offsets: &[i32],
    existing_base_dirs: &[f64],
    grid: &ScanGridView<'_>,
    mut astar: AStarBackend<'_>,
    ws: &mut OptWorkspace,
) {
    if !flag_first_init {
        load_guides_into_scratch(&mut ws.scratch, cols, existing_pair_offsets, existing_base_dirs);
    }
    init_control_points_in_scratch(
        &mut ws.scratch,
        init_points,
        cps_points,
        cols,
        order,
        flag_first_init,
        grid,
        &mut astar,
    );
}

#[allow(clippy::too_many_arguments)]
fn polish_clearance(
    points_inout: &mut [f64],
    cols: usize,
    order: usize,
    bspline_interval: f64,
    clearance: f64,
    max_vel: f64,
    max_acc: f64,
    lambda1: f64,
    lambda2: f64,
    new_lambda2: f64,
    lambda3: f64,
    heading_preview_time_s: f64,
    grid: &ScanGridView<'_>,
    ws: &mut OptWorkspace,
    out: &mut LtScanOptSolveOutput,
) {
    if clearance <= 0.0 || lambda2 <= 0.0 || cols <= 2 * order {
        return;
    }

    let sc = &mut ws.scratch;
    let fixed_heading = grid.has_fixed_body_heading();
    let lookahead_cols = if fixed_heading {
        0
    } else {
        preview_col_step(heading_preview_time_s, bspline_interval, cols)
    };

    let mut needs_polish = false;
    for i in order..(cols - order) {
        if needs_polish {
            break;
        }
        let yaw_tangent = estimate_control_point_yaw(points_inout, cols, i);
        if grid.cylinder_occupancy(pt3(points_inout, i), yaw_tangent) != 0 {
            continue;
        }
        let yaw_preview = preview_col_yaw(points_inout, cols, i, lookahead_cols, yaw_tangent);
        let stale = i >= sc.rebound_measured.len()
            || sc.rebound_measured[i] == 0
            || i >= sc.rebound_yaws.len()
            || angle_diff(yaw_tangent, sc.rebound_yaws[i]).abs() > 0.15
            || i >= sc.rebound_preview_yaws.len()
            || angle_diff(yaw_preview, sc.rebound_preview_yaws[i]).abs() > 0.15;
        if !stale {
            continue;
        }
        let yaw_count = if angle_diff(yaw_preview, yaw_tangent).abs() > 1e-4 {
            2usize
        } else {
            1usize
        };
        let yaws = [yaw_tangent, yaw_preview];
        for &yaw in &yaws[..yaw_count] {
            let mut hits = [LtScanClearanceSample::default(); 4];
            let hit_count =
                grid.measured_clearance_hits(pt3(points_inout, i), yaw, clearance, &mut hits);
            let n_hits = hit_count.clamp(0, 4) as usize;
            if hits[..n_hits].iter().any(|h| h.distance_m < clearance) {
                needs_polish = true;
                break;
            }
        }
    }
    if !needs_polish {
        return;
    }

    let mut dyn_scale = 1.0_f64;
    if max_vel > 1e-6 && max_acc > 1e-6 && bspline_interval > 1e-6 {
        for i in 0..cols.saturating_sub(1) {
            let v = norm3(sub3(pt3(points_inout, i + 1), pt3(points_inout, i))) / bspline_interval;
            dyn_scale = dyn_scale.max(v / max_vel);
        }
        for i in 0..cols.saturating_sub(2) {
            let p0 = pt3(points_inout, i);
            let p1 = pt3(points_inout, i + 1);
            let p2 = pt3(points_inout, i + 2);
            let acc = [
                p2[0] - 2.0 * p1[0] + p0[0],
                p2[1] - 2.0 * p1[1] + p0[1],
                p2[2] - 2.0 * p1[2] + p0[2],
            ];
            let a = norm3(acc) / (bspline_interval * bspline_interval);
            dyn_scale = dyn_scale.max((a / max_acc).sqrt());
        }
    }
    let polish_interval = bspline_interval * (dyn_scale * 1.15).max(1.0);

    let total_elems = 3 * cols;
    let start_id = order;
    let var_num = 3 * (cols - 2 * order);

    sc.safe_points.resize(total_elems, 0.0);
    sc.safe_points[..total_elems].copy_from_slice(&points_inout[..total_elems]);
    let safe_out = *out;

    capture_rebound_yaws(
        sc,
        points_inout,
        cols,
        polish_interval,
        heading_preview_time_s,
        Some(grid),
        true,
    );

    sc.opt_vars.resize(var_num, 0.0);
    sc.opt_vars[..var_num].copy_from_slice(&points_inout[3 * start_id..3 * start_id + var_num]);

    let mut params = LtScanLbfgsParams::default();
    params.mem_size = 16;
    params.max_iterations = 80;
    params.g_epsilon = 0.01;

    let clearance_src = ClearanceSource::Grid(*grid);
    let (result, _final_cost) = {
        let g_smooth = &mut sc.g_smooth[..total_elems];
        let g_dist = &mut sc.g_dist[..total_elems];
        let g_feas = &mut sc.g_feas[..total_elems];
        let pair_offsets = &sc.flat_pair_offsets;
        let base_dirs = &sc.flat_base_dirs;
        let ry = &sc.rebound_yaws[..cols];
        let rpy = &sc.rebound_preview_yaws[..cols];
        let rm = &sc.rebound_measured[..cols];

        let mut eval = |x: &[f64], grad: &mut [f64]| -> f64 {
            points_inout[3 * start_id..3 * start_id + x.len()].copy_from_slice(x);
            g_smooth.fill(0.0);
            let f_smooth = calc_smoothness_cost(points_inout, cols, true, g_smooth);
            combine_rebound_after_smoothness(
                points_inout,
                cols,
                order,
                polish_interval,
                clearance,
                max_vel,
                max_acc,
                lambda1,
                lambda2,
                new_lambda2,
                lambda3,
                pair_offsets,
                base_dirs,
                Some(ry),
                Some(rpy),
                Some(rm),
                &clearance_src,
                f_smooth,
                g_smooth,
                g_dist,
                g_feas,
                grad,
            )
        };
        lbfgs_optimize::<
            _,
            fn(&[f64], &[f64]) -> f64,
            fn(&[f64], &[f64], f64, f64, f64, f64, i32, i32, i32) -> i32,
        >(&mut sc.opt_vars[..var_num], &params, &mut ws.lbfgs, &mut eval, None, None)
    };

    points_inout[3 * start_id..3 * start_id + var_num].copy_from_slice(&sc.opt_vars[..var_num]);

    build_uniform_cubic_knots(cols, bspline_interval, &mut sc.knots);
    let collision_ok = ok_lbfgs_code(result)
        && check_trajectory_collision_free(
            points_inout,
            cols,
            3,
            cols + 3,
            &sc.knots,
            true,
            bspline_interval,
            heading_preview_time_s,
            false,
            grid,
            &mut sc.vel_ctrl,
            out,
        );
    if !collision_ok {
        points_inout[..total_elems].copy_from_slice(&sc.safe_points[..total_elems]);
        *out = safe_out;
    } else {
        out.optimizer_return_code_valid = 1;
        out.optimizer_return_code = result;
        out.reason_code = LT_SCAN_OPT_REASON_ACCEPTED;
        out.collision_valid = 0;
    }
}

/// Exact port of `BsplineOptimizer::rebound_optimize()` running all outer
/// rebound/restart passes, inline collision rebound checks, A* guide generation,
/// More-Thuente L-BFGS iterations, and soft-clearance polish inside Rust.
#[allow(clippy::too_many_arguments)]
pub fn solve_rebound(
    points_inout: &mut [f64],
    cols: usize,
    order: usize,
    bspline_interval: f64,
    clearance: f64,
    max_vel: f64,
    max_acc: f64,
    lambda1: f64,
    lambda2: f64,
    lambda3: f64,
    heading_preview_time_s: f64,
    init_pair_offsets: &[i32],
    init_base_dirs: &[f64],
    grid: &ScanGridView<'_>,
    mut astar: AStarBackend<'_>,
    ws: &mut OptWorkspace,
) -> LtScanOptSolveOutput {
    const MAX_RESTART_NUMS_SET: i32 = 4;

    let mut out: LtScanOptSolveOutput;
    let total_elems = 3 * cols;
    let start_id = order;
    let end_id = cols.saturating_sub(order);
    let var_num = 3 * end_id.saturating_sub(start_id);

    ws.scratch.g_smooth.resize(total_elems, 0.0);
    ws.scratch.g_dist.resize(total_elems, 0.0);
    ws.scratch.g_feas.resize(total_elems, 0.0);
    load_guides_into_scratch(&mut ws.scratch, cols, init_pair_offsets, init_base_dirs);

    let mut restart_nums = 0i32;
    let mut rebound_times = 0i32;
    let mut new_lambda2 = lambda2;
    let force_stop_type = Cell::new(FORCE_STOP_NONE);
    let mut total_iters = 0i32;

    loop {
        let mut iter_num = 0i32;
        let mut flag_force_return = false;
        let mut flag_occ = false;
        let mut success = false;

        ws.scratch.opt_vars.resize(var_num, 0.0);
        if var_num > 0 {
            ws.scratch.opt_vars[..var_num]
                .copy_from_slice(&points_inout[3 * start_id..3 * start_id + var_num]);
        }

        capture_rebound_yaws(
            &mut ws.scratch,
            points_inout,
            cols,
            bspline_interval,
            heading_preview_time_s,
            Some(grid),
            false,
        );

        let mut params = LtScanLbfgsParams::default();
        params.mem_size = 16;
        params.max_iterations = 200;
        params.g_epsilon = 0.01;

        out = LtScanOptSolveOutput::default();
        let clearance_src = ClearanceSource::Grid(*grid);

        let (result, final_cost) = {
            let sc = &mut ws.scratch;
            let opt_vars_slice = &mut sc.opt_vars;
            // Disjoint borrow: extract opt_vars temporarily so `eval` can access `sc`
            // cleanly when `check_collision_and_rebound` updates guides.
            let mut local_vars = std::mem::take(opt_vars_slice);
            let res = {
                let mut eval = |x: &[f64], grad: &mut [f64]| -> f64 {
                    points_inout[3 * start_id..3 * start_id + x.len()].copy_from_slice(x);
                    force_stop_type.set(FORCE_STOP_NONE);

                    sc.g_smooth[..total_elems].fill(0.0);
                    let f_smoothness = calc_smoothness_cost(
                        points_inout,
                        cols,
                        true,
                        &mut sc.g_smooth[..total_elems],
                    );
                    if iter_num > 3
                        && cols > 2 * order
                        && f_smoothness / ((cols - 2 * order) as f64) < 0.1
                    {
                        let _ = check_collision_and_rebound(
                            sc,
                            points_inout,
                            cols,
                            order,
                            grid,
                            &mut astar,
                            &force_stop_type,
                            &mut out,
                        );
                    }

                    let cost = combine_rebound_after_smoothness(
                        points_inout,
                        cols,
                        order,
                        bspline_interval,
                        clearance,
                        max_vel,
                        max_acc,
                        lambda1,
                        lambda2,
                        new_lambda2,
                        lambda3,
                        &sc.flat_pair_offsets,
                        &sc.flat_base_dirs,
                        Some(&sc.rebound_yaws[..cols]),
                        Some(&sc.rebound_preview_yaws[..cols]),
                        Some(&sc.rebound_measured[..cols]),
                        &clearance_src,
                        f_smoothness,
                        &sc.g_smooth[..total_elems],
                        &mut sc.g_dist[..total_elems],
                        &mut sc.g_feas[..total_elems],
                        grad,
                    );
                    iter_num += 1;
                    total_iters += 1;
                    cost
                };
                let mut progress = |_x: &[f64],
                                    _g: &[f64],
                                    _fx: f64,
                                    _xnorm: f64,
                                    _gnorm: f64,
                                    _step: f64,
                                    _n: i32,
                                    _k: i32,
                                    _ls: i32|
                 -> i32 {
                    let st = force_stop_type.get();
                    i32::from(st == FORCE_STOP_ERROR || st == FORCE_STOP_REBOUND)
                };
                lbfgs_optimize::<_, fn(&[f64], &[f64]) -> f64, _>(
                    &mut local_vars[..var_num],
                    &params,
                    &mut ws.lbfgs,
                    &mut eval,
                    None,
                    Some(&mut progress),
                )
            };
            sc.opt_vars = local_vars;
            res
        };

        out.optimizer_return_code_valid = 1;
        out.optimizer_return_code = result;
        out.final_cost = final_cost;
        out.iterations = total_iters;

        if ok_lbfgs_code(result) {
            if var_num > 0 {
                points_inout[3 * start_id..3 * start_id + var_num]
                    .copy_from_slice(&ws.scratch.opt_vars[..var_num]);
            }

            build_uniform_cubic_knots(cols, bspline_interval, &mut ws.scratch.knots);
            flag_occ = !check_trajectory_collision_free(
                points_inout,
                cols,
                3,
                cols + 3,
                &ws.scratch.knots,
                true,
                bspline_interval,
                heading_preview_time_s,
                false,
                grid,
                &mut ws.scratch.vel_ctrl,
                &mut out,
            );
            if !flag_occ {
                polish_clearance(
                    points_inout,
                    cols,
                    order,
                    bspline_interval,
                    clearance,
                    max_vel,
                    max_acc,
                    lambda1,
                    lambda2,
                    new_lambda2,
                    lambda3,
                    heading_preview_time_s,
                    grid,
                    ws,
                    &mut out,
                );
            } else if restart_nums + 1 >= MAX_RESTART_NUMS_SET
                && out.collision_time_s > bspline_interval
            {
                polish_clearance(
                    points_inout,
                    cols,
                    order,
                    bspline_interval,
                    clearance,
                    max_vel,
                    max_acc,
                    lambda1,
                    lambda2,
                    new_lambda2,
                    lambda3,
                    heading_preview_time_s,
                    grid,
                    ws,
                    &mut out,
                );
                flag_occ = out.collision_valid != 0;
            }

            if flag_occ {
                out.reason_code = if out.collision_time_s <= bspline_interval {
                    LT_SCAN_OPT_REASON_COLLISION_AT_START
                } else {
                    LT_SCAN_OPT_REASON_COLLISION_RESTART_LIMIT
                };
            }

            if !flag_occ {
                success = true;
                out.reason_code = LT_SCAN_OPT_REASON_ACCEPTED;
                out.collision_valid = 0;
            } else {
                restart_nums += 1;
                init_control_points_in_scratch(
                    &mut ws.scratch,
                    points_inout,
                    points_inout,
                    cols,
                    order,
                    false,
                    grid,
                    &mut astar,
                );
                new_lambda2 *= 2.0;
            }
        } else if result == LBFGSERR_CANCELED {
            if out.reason_code == LT_SCAN_OPT_REASON_NOT_RUN {
                out.reason_code = LT_SCAN_OPT_REASON_REBOUND_RESTART_LIMIT;
            }
            flag_force_return = true;
            rebound_times += 1;
        } else {
            out.reason_code = LT_SCAN_OPT_REASON_OPTIMIZER_ERROR;
        }

        out.success = u8::from(success);
        let should_continue = (flag_occ && restart_nums < MAX_RESTART_NUMS_SET)
            || (flag_force_return
                && force_stop_type.get() == FORCE_STOP_REBOUND
                && rebound_times <= 20);
        if !should_continue {
            break;
        }
    }

    out
}

