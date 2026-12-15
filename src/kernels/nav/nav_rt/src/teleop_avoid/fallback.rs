use super::*;

pub(super) fn steering(cmd: LtNavTwist, path: Vec<[f64; 3]>, replanned: bool) -> TeleopAvoidOutcome {
    TeleopAvoidOutcome {
        cmd,
        active: true,
        replanned,
        local_path: Some(path),
        reason: "teleop_3d_steer",
        margin_escaping: false,
        using_spline: false,
    }
}

const MAX_UNOBS_BRIDGE_M: f64 = 0.38;
const MAX_UNOBS_DZ_M: f64 = 0.26;

pub(super) fn passthrough(cmd: LtNavTwist) -> TeleopAvoidOutcome {
    passthrough_with_preview(cmd, None)
}

pub(super) fn passthrough_with_preview(
    cmd: LtNavTwist,
    local_path: Option<Vec<[f64; 3]>>,
) -> TeleopAvoidOutcome {
    TeleopAvoidOutcome {
        cmd,
        active: false,
        replanned: false,
        local_path,
        reason: "",
        margin_escaping: false,
        using_spline: false,
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn passthrough_preview<S: NavScene>(
    scene: &mut S,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    op_cmd: LtNavTwist,
    lookahead_m: f64,
    support_height_m: f64,
    geofence: &GeofenceStore,
    mono_s: f64,
) -> TeleopAvoidOutcome {
    let local_path = if linear_speed(op_cmd) >= MIN_ASSIST_SPEED_MPS {
        scene.with_predicted_grid_view(pos, yaw, geofence, false, mono_s, |view| {
            view.and_then(|g| {
                build_motion_preview(
                    &g,
                    pos,
                    yaw,
                    pose_pitch,
                    op_cmd,
                    None,
                    lookahead_m.clamp(1.0, 1.8),
                    support_height_m,
                )
            })
        })
    } else {
        None
    };
    passthrough_with_preview(op_cmd, local_path)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum TerrainStepStatus {
    Supported,
    Unobserved,
    Blocked,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct TerrainFollowState {
    pub z: f64,
    pub pitch: f64,
    pub roll: f64,
    unobs_dist: f64,
    unobs_dz: f64,
}

impl TerrainFollowState {
    pub fn init(g: &ScanGridView<'_>, pos: [f64; 3], yaw: f64, pose_pitch: f64) -> Self {
        let mut pitch = if pose_pitch.is_finite() { pose_pitch } else { 0.0 };
        let mut roll = 0.0;
        if g.has_surface_layers() && g.grid.body_profile().is_some() {
            if let SupportQuery::Supported(sp) =
                g.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], pitch)
            {
                if sp.wheels_observed >= 3 {
                    pitch = sp.pitch;
                    roll = sp.roll;
                }
            }
        }
        Self {
            z: pos[2],
            pitch,
            roll,
            unobs_dist: 0.0,
            unobs_dz: 0.0,
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn step_terrain_follow(
    g: &ScanGridView<'_>,
    state: &mut TerrainFollowState,
    x: f64,
    y: f64,
    yaw: f64,
    step_xy: f64,
    step_fwd: f64,
    support_height_m: f64,
    max_dz: f64,
) -> TerrainStepStatus {
    let has_layers = g.has_surface_layers() && g.grid.body_profile().is_some();
    let apply_unobs = |st: &mut TerrainFollowState| {
        let bridge_m = g.grid.body_profile().map_or(MAX_UNOBS_BRIDGE_M, |bp| {
            bp.wheelbase_half_m.clamp(0.25, MAX_UNOBS_BRIDGE_M)
        });
        let step_abs = step_xy.max(0.0);
        let rem = (bridge_m - st.unobs_dist).max(0.0);
        if rem > 0.0 {
            let d_eff = if step_abs > 1e-6 {
                step_fwd * (rem.min(step_abs) / step_abs)
            } else {
                step_fwd
            };
            let raw_dz = (d_eff * st.pitch.tan().clamp(-0.85, 0.85)).clamp(-max_dz, max_dz);
            let next_udz = (st.unobs_dz + raw_dz).clamp(-MAX_UNOBS_DZ_M, MAX_UNOBS_DZ_M);
            st.z += next_udz - st.unobs_dz;
            st.unobs_dz = next_udz;
        }
        st.unobs_dist += step_abs;
        if st.unobs_dist >= bridge_m {
            st.pitch = 0.0;
            st.roll = 0.0;
        }
    };

    if has_layers {
        match g.query_4wheel_support_pitched([x, y], yaw, state.z, state.pitch) {
            SupportQuery::Supported(sp) if sp.wheels_observed >= 3 => {
                state.z = sp.base_z;
                state.pitch = sp.pitch;
                state.roll = sp.roll;
                state.unobs_dist = 0.0;
                state.unobs_dz = 0.0;
                TerrainStepStatus::Supported
            }
            SupportQuery::Supported(_) | SupportQuery::Unobserved => {
                apply_unobs(state);
                TerrainStepStatus::Unobserved
            }
            SupportQuery::Blocked => TerrainStepStatus::Blocked,
        }
    } else {
        let (nz, probe) = g.follow_surface_z_probed(
            x,
            y,
            yaw,
            state.z,
            support_height_m,
            max_dz,
            step_fwd,
            state.pitch,
        );
        if probe > 0 {
            state.z = nz;
            state.unobs_dist = 0.0;
            state.unobs_dz = 0.0;
            TerrainStepStatus::Supported
        } else if probe == 0 {
            apply_unobs(state);
            TerrainStepStatus::Unobserved
        } else {
            TerrainStepStatus::Unobserved
        }
    }
}

pub(super) fn surface_z_along_pitched(
    g: &ScanGridView<'_>,
    start: [f64; 3],
    heading: f64,
    target_xy: [f64; 2],
    support_height_m: f64,
    pose_pitch: f64,
) -> f64 {
    let dx = target_xy[0] - start[0];
    let dy = target_xy[1] - start[1];
    let dist = dx.hypot(dy);
    if !dist.is_finite() || dist <= 1e-4 || support_height_m <= 0.05 {
        return start[2];
    }
    let steps = ((dist / 0.35).ceil() as usize).clamp(1, 12);
    let step_xy = dist / (steps as f64);
    let step_fwd = (dx * heading.cos() + dy * heading.sin()) / (steps as f64);
    let max_dz = if g.has_surface_layers() && g.grid.body_profile().is_some() {
        0.28
    } else {
        0.24
    };
    let mut state = TerrainFollowState::init(g, start, heading, pose_pitch);
    for i in 1..=steps {
        let t = (i as f64) / (steps as f64);
        let x = start[0] + t * dx;
        let y = start[1] + t * dy;
        let _ = step_terrain_follow(
            g,
            &mut state,
            x,
            y,
            heading,
            step_xy,
            step_fwd,
            support_height_m,
            max_dz,
        );
    }
    state.z
}

pub(super) fn pose_occ_pitched(g: &ScanGridView<'_>, pos: [f64; 3], yaw: f64, pitch: f64) -> i32 {
    if g.has_surface_layers() && g.grid.body_profile().is_some() {
        return match g.query_4wheel_support_pitched([pos[0], pos[1]], yaw, pos[2], pitch) {
            SupportQuery::Supported(sp) => {
                g.full_body_occupancy_3d([pos[0], pos[1], sp.base_z], yaw, sp.pitch, sp.roll)
            }
            _ => 1,
        };
    }
    if pitch.is_finite() && pitch.abs() > 0.08 {
        let (sy, cy) = yaw.sin_cos();
        g.cylinder_occupancy_pitched(pos, yaw, cy, sy, g.cylinder_offset() * pitch.sin())
    } else {
        g.cylinder_occupancy(pos, yaw)
    }
}

pub(super) fn pose_clear_pitched(g: &ScanGridView<'_>, pos: [f64; 3], yaw: f64, pitch: f64) -> bool {
    if g.has_surface_layers() && g.grid.body_profile().is_some() {
        return g.grid.valid()
            && pos.iter().all(|v| v.is_finite())
            && yaw.is_finite()
            && pose_occ_pitched(g, pos, yaw, pitch) == 0;
    }
    if pitch.is_finite() && pitch.abs() > 0.08 {
        g.grid.valid()
            && pos.iter().all(|v| v.is_finite())
            && yaw.is_finite()
            && pose_occ_pitched(g, pos, yaw, pitch) == 0
    } else {
        g.pose_clear(pos, yaw)
    }
}

fn step_local_pitch(anchor: [f64; 3], next: [f64; 3], base_pitch: f64) -> f64 {
    let span_xy = (next[0] - anchor[0]).hypot(next[1] - anchor[1]);
    let dz = next[2] - anchor[2];
    let step_pitch = if span_xy >= 0.12 && dz.abs() >= 0.08 {
        dz.atan2(span_xy).clamp(-0.80, 0.80)
    } else {
        0.0
    };
    combine_stair_pitch(base_pitch, step_pitch)
}
pub(super) fn ray_is_clear(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    heading: f64,
    pose_pitch: f64,
    dist_m: f64,
    support_height_m: f64,
) -> bool {
    let steps = ((dist_m / LOOKAHEAD_STEP_M).ceil() as usize).max(1);
    let step_m = LOOKAHEAD_STEP_M.min(dist_m / steps as f64);
    let max_dz = 0.22_f64.max((step_m * 0.78 + 0.08).min(0.24));
    let has_layers = g.has_surface_layers() && g.grid.body_profile().is_some();
    let c = heading.cos();
    let s = heading.sin();
    let mut prev2 = pos;
    let mut prev = pos;
    let mut state = TerrainFollowState::init(g, pos, heading, pose_pitch);
    for i in 1..=steps {
        let d = (i as f64) * step_m;
        let nx = pos[0] + d * c;
        let ny = pos[1] + d * s;
        if step_terrain_follow(
            g,
            &mut state,
            nx,
            ny,
            heading,
            step_m,
            step_m,
            support_height_m,
            max_dz,
        ) == TerrainStepStatus::Blocked
        {
            return false;
        }
        let cand = [nx, ny, state.z];
        let occ = if has_layers {
            g.full_body_occupancy_3d(cand, heading, state.pitch, state.roll)
        } else {
            let pitch = step_local_pitch(prev2, cand, state.pitch);
            pose_occ_pitched(g, cand, heading, pitch)
        };
        if occ != 0 || g.prediction_intersects(prev, heading, cand, heading) {
            return false;
        }
        prev2 = prev;
        prev = cand;
    }
    true
}

pub(super) fn arc_is_clear(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    cmd: LtNavTwist,
    dist_m: f64,
    support_height_m: f64,
) -> bool {
    trace_arc_impl(g, pos, yaw, pose_pitch, cmd, None, dist_m, support_height_m, false).0
}

pub(super) fn rejoin_arc_is_clear(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    cmd: LtNavTwist,
    target_yaw: f64,
    dist_m: f64,
    support_height_m: f64,
) -> bool {
    trace_arc_impl(
        g,
        pos,
        yaw,
        pose_pitch,
        cmd,
        Some(target_yaw),
        dist_m,
        support_height_m,
        false,
    )
    .0
}

#[allow(clippy::too_many_arguments)]
fn trace_arc_impl(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    cmd: LtNavTwist,
    target_yaw: Option<f64>,
    dist_m: f64,
    support_height_m: f64,
    collect_pts: bool,
) -> (bool, Vec<[f64; 3]>) {
    let speed = linear_speed(cmd);
    if speed <= 1e-4 {
        return (true, Vec::new());
    }
    let dt = (LOOKAHEAD_STEP_M / speed).clamp(0.04, 0.25);
    let total_t = (dist_m / speed).clamp(0.2, 3.0);
    let steps = ((total_t / dt).ceil() as usize).clamp(1, 32);
    let step_xy = speed * dt;
    let max_dz = 0.22_f64.max((step_xy * 0.78 + 0.08).min(0.24));
    let has_layers = g.has_surface_layers() && g.grid.body_profile().is_some();
    let mut x = pos[0];
    let mut y = pos[1];
    let mut psi = yaw;
    let mut state = TerrainFollowState::init(g, pos, yaw, pose_pitch);
    let mut prev2 = pos;
    let mut pts = if collect_pts {
        let mut v = Vec::with_capacity(steps + 1);
        v.push(pos);
        v
    } else {
        Vec::new()
    };
    for _ in 0..steps {
        let prev = [x, y, state.z];
        let prev_psi = psi;
        let (s, c) = (psi + 0.5 * cmd.wz * dt).sin_cos();
        x += (c * cmd.vx - s * cmd.vy) * dt;
        y += (s * cmd.vx + c * cmd.vy) * dt;
        let dpsi = match target_yaw {
            Some(ty) => {
                let rem = normalize_angle(ty - psi);
                let step = cmd.wz * dt;
                if rem * step <= 0.0 {
                    0.0
                } else if rem.abs() < step.abs() {
                    rem
                } else {
                    step
                }
            }
            None => cmd.wz * dt,
        };
        psi = normalize_angle(psi + dpsi);
        if step_terrain_follow(
            g,
            &mut state,
            x,
            y,
            psi,
            step_xy,
            cmd.vx * dt,
            support_height_m,
            max_dz,
        ) == TerrainStepStatus::Blocked
        {
            return (false, pts);
        }
        let next = [x, y, state.z];
        let occ = if has_layers {
            g.full_body_occupancy_3d(next, psi, state.pitch, state.roll)
        } else {
            let pitch = step_local_pitch(prev2, next, state.pitch);
            pose_occ_pitched(g, next, psi, pitch)
        };
        if occ != 0 || g.prediction_intersects(prev, prev_psi, next, psi) {
            return (false, pts);
        }
        prev2 = prev;
        if collect_pts {
            pts.push(next);
        }
    }
    (true, pts)
}

/// Verifies braking clearance both now and one control step ahead so selected
/// commands do not graze an obstacle corner and trip `measured_blocked` next tick.
#[allow(clippy::too_many_arguments)]
pub(super) fn cmd_braking_safe_pitched(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    support_height_m: f64,
    cmd: LtNavTwist,
    reaction_s: f64,
    step_dt: f64,
    linear_decel: f64,
    yaw_decel: f64,
) -> bool {
    let eff_pitch = if pose_pitch.is_finite() { pose_pitch } else { 0.0 };
    if g.direct_braking_occupancy(
        pos, yaw, eff_pitch, support_height_m, cmd.vx, cmd.vy, cmd.wz, reaction_s, linear_decel,
        yaw_decel,
    ) != 0
    {
        return false;
    }
    if linear_speed(cmd) <= 0.08 {
        return true;
    }
    let (s, c) = (yaw + 0.5 * cmd.wz * step_dt).sin_cos();
    let nx = pos[0] + (c * cmd.vx - s * cmd.vy) * step_dt;
    let ny = pos[1] + (s * cmd.vx + c * cmd.vy) * step_dt;
    let next_yaw = normalize_angle(yaw + cmd.wz * step_dt);
    let nz = if eff_pitch.abs() > 0.08 {
        let step_xy = (nx - pos[0]).hypot(ny - pos[1]);
        let max_dz = 0.22_f64.max((step_xy * 0.78 + 0.08).min(0.24));
        g.follow_surface_z_pitched(
            nx,
            ny,
            next_yaw,
            pos[2],
            support_height_m,
            max_dz,
            cmd.vx * step_dt,
            eff_pitch,
        )
    } else {
        pos[2]
    };
    let next_pos = [nx, ny, nz];
    g.direct_braking_occupancy(
        next_pos, next_yaw, eff_pitch, support_height_m, cmd.vx, cmd.vy, cmd.wz, reaction_s,
        linear_decel, yaw_decel,
    ) == 0
}

/// Keeps full steering `cmd.wz` while binary-searching the largest safe linear
/// speed scale so close-range turns tighten instead of creeping wide into obstacles.
#[allow(clippy::too_many_arguments)]
pub(super) fn fit_braking_linear_speed_pitched(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    support_height_m: f64,
    cmd: LtNavTwist,
    reaction_s: f64,
    step_dt: f64,
    linear_decel: f64,
    yaw_decel: f64,
) -> Option<(LtNavTwist, bool)> {
    if cmd_braking_safe_pitched(
        g, pos, yaw, pose_pitch, support_height_m, cmd, reaction_s, step_dt, linear_decel,
        yaw_decel,
    ) {
        return Some((cmd, false));
    }
    let turn_only = LtNavTwist {
        vx: 0.0,
        vy: 0.0,
        wz: cmd.wz,
    };
    if !cmd_braking_safe_pitched(
        g,
        pos,
        yaw,
        pose_pitch,
        support_height_m,
        turn_only,
        reaction_s,
        step_dt,
        linear_decel,
        yaw_decel,
    ) {
        return None;
    }
    let mut safe = 0.0_f64;
    let mut blocked = 1.0_f64;
    for _ in 0..6 {
        let mid = 0.5 * (safe + blocked);
        let scaled = LtNavTwist {
            vx: cmd.vx * mid,
            vy: cmd.vy * mid,
            wz: cmd.wz,
        };
        if cmd_braking_safe_pitched(
            g,
            pos,
            yaw,
            pose_pitch,
            support_height_m,
            scaled,
            reaction_s,
            step_dt,
            linear_decel,
            yaw_decel,
        ) {
            safe = mid;
        } else {
            blocked = mid;
        }
    }
    Some((
        LtNavTwist {
            vx: cmd.vx * safe,
            vy: cmd.vy * safe,
            wz: cmd.wz,
        },
        true,
    ))
}

pub(super) fn corridor_frame(anchor_pos: [f64; 3], anchor_yaw: f64, pos: [f64; 3]) -> (f64, f64) {
    let c = anchor_yaw.cos();
    let s = anchor_yaw.sin();
    let dx = pos[0] - anchor_pos[0];
    let dy = pos[1] - anchor_pos[1];
    (dx * c + dy * s, -dx * s + dy * c)
}

pub(super) fn corridor_point(
    anchor_pos: [f64; 3],
    anchor_yaw: f64,
    s_along: f64,
    lat: f64,
    z: f64,
) -> [f64; 3] {
    let c = anchor_yaw.cos();
    let s = anchor_yaw.sin();
    [
        anchor_pos[0] + s_along * c - lat * s,
        anchor_pos[1] + s_along * s + lat * c,
        z,
    ]
}

#[allow(clippy::too_many_arguments)]
pub(super) fn collect_virtual_carrots<S: NavScene>(
    scene: &mut S,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    anchor_pos: [f64; 3],
    anchor: f64,
    preferred_side: f64,
    geofence: &GeofenceStore,
    mono_s: f64,
    support_height_m: f64,
) -> Vec<([f64; 3], bool)> {
    let (s_cur, lat_err) = corridor_frame(anchor_pos, anchor, pos);
    let side_sign = if lat_err.abs() > CORRIDOR_REJOIN_TOL_M {
        lat_err.signum()
    } else if preferred_side < 0.0 {
        -1.0
    } else {
        1.0
    };
    let center_dists = [2.6, 1.8, 3.4, 1.4];
    let lateral_dists = [2.4, 1.8, 1.4, 3.0];
    // Interleave near and wide lateral bands so +-0.6 m behind wide obstacles cannot starve outer lanes.
    let corridor_offsets = [
        0.6 * side_sign,
        1.4 * side_sign,
        -0.6 * side_sign,
        -1.4 * side_sign,
        1.0 * side_sign,
        -side_sign,
        2.0 * side_sign,
        -2.0 * side_sign,
    ];
    let local_offsets = [
        0.0,
        0.6 * side_sign,
        1.4 * side_sign,
        -0.6 * side_sign,
        -1.4 * side_sign,
        2.0 * side_sign,
        -2.0 * side_sign,
    ];

    let mut out = Vec::with_capacity(MAX_CARROT_PLANS_PER_TICK);
    let push_if_clear = |g: &ScanGridView<'_>,
                         mut cand: [f64; 3],
                         is_centerline: bool,
                         out: &mut Vec<([f64; 3], bool)>|
     -> bool {
        if out.len() >= MAX_CARROT_PLANS_PER_TICK {
            return false;
        }
        cand[2] = surface_z_along_pitched(g, pos, anchor, [cand[0], cand[1]], support_height_m, pose_pitch);
        if out
            .iter()
            .any(|(p, _)| (p[0] - cand[0]).hypot(p[1] - cand[1]) < 0.20)
        {
            return false;
        }
        if pose_clear_pitched(g, cand, anchor, pose_pitch)
            && !g.prediction_intersects(cand, anchor, cand, anchor)
        {
            out.push((cand, is_centerline));
            return true;
        }
        false
    };

    scene.with_predicted_grid_view(pos, yaw, geofence, false, mono_s, |view| {
        let Some(g) = view else {
            return;
        };
        if lat_err.abs() <= MAX_CORRIDOR_REJOIN_LAT_M {
            let mut center_count = 0usize;
            for &fwd in &center_dists {
                if center_count >= MAX_CENTER_CARROTS {
                    break;
                }
                if push_if_clear(
                    &g,
                    corridor_point(anchor_pos, anchor, s_cur + fwd, 0.0, pos[2]),
                    true,
                    &mut out,
                ) {
                    center_count += 1;
                }
            }
            for &lat in &corridor_offsets {
                if out.len() >= MAX_CARROT_PLANS_PER_TICK {
                    break;
                }
                for &fwd in &lateral_dists {
                    if push_if_clear(
                        &g,
                        corridor_point(anchor_pos, anchor, s_cur + fwd, lat, pos[2]),
                        false,
                        &mut out,
                    ) {
                        break;
                    }
                }
            }
        }
        if out.len() < MAX_CARROT_PLANS_PER_TICK {
            for &lat in &local_offsets {
                if out.len() >= MAX_CARROT_PLANS_PER_TICK {
                    break;
                }
                for &fwd in &lateral_dists {
                    if push_if_clear(
                        &g,
                        corridor_point(pos, anchor, fwd, lat, pos[2]),
                        false,
                        &mut out,
                    ) {
                        break;
                    }
                }
            }
        }
    });
    out
}

pub(super) fn detour_is_forward_feasible(pos: [f64; 3], anchor: f64, path: &[[f64; 3]]) -> bool {
    if path.len() < 2 {
        return false;
    }
    let c = anchor.cos();
    let s = anchor.sin();
    let mut total_len = 0.0;
    let mut look = path[path.len() - 1];
    let mut found_look = false;
    for w in path.windows(2) {
        let seg = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        total_len += seg;
        let dx = w[1][0] - pos[0];
        let dy = w[1][1] - pos[1];
        let fwd = c * dx + s * dy;
        if total_len <= 1.2 && fwd < -MAX_DETOUR_BACKTRACK_M {
            return false;
        }
        if !found_look && total_len >= PATH_LOOKAHEAD_M {
            look = w[1];
            found_look = true;
        }
    }
    let end = path[path.len() - 1];
    let direct = (end[0] - pos[0]).hypot(end[1] - pos[1]);
    if direct < 0.25 || total_len > (direct * 1.9).max(direct + 1.8) {
        return false;
    }
    let init_yaw = (look[1] - pos[1]).atan2(look[0] - pos[0]);
    normalize_angle(init_yaw - anchor).abs() <= MAX_DETOUR_HEADING_RAD
}

pub(super) fn infer_path_side(pos: [f64; 3], anchor: f64, path: &[[f64; 3]]) -> f64 {
    let c = anchor.cos();
    let s = anchor.sin();
    let mut max_lat = 0.0_f64;
    for p in path {
        let dx = p[0] - pos[0];
        let dy = p[1] - pos[1];
        let lat = -s * dx + c * dy;
        if lat.abs() > max_lat.abs() {
            max_lat = lat;
        }
    }
    if max_lat.abs() > 0.10 {
        max_lat.signum()
    } else {
        0.0
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn build_motion_preview(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    cmd: LtNavTwist,
    target_yaw: Option<f64>,
    dist_m: f64,
    support_height_m: f64,
) -> Option<Vec<[f64; 3]>> {
    if linear_speed(cmd) <= 1e-4 {
        return None;
    }
    let (_, pts) = trace_arc_impl(
        g,
        pos,
        yaw,
        pose_pitch,
        cmd,
        target_yaw,
        dist_m,
        support_height_m,
        true,
    );
    (pts.len() >= 2).then_some(pts)
}

#[allow(clippy::too_many_arguments)]
pub(super) fn select_3d_steer_arc(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    braking_pitch: f64,
    arc_pitch: f64,
    anchor_yaw: f64,
    anchor_pos: [f64; 3],
    anchor_clear: bool,
    cmd_speed: f64,
    op_wz: f64,
    preferred_side: f64,
    max_vx: f64,
    max_vy: f64,
    max_wz: f64,
    reaction_s: f64,
    step_dt: f64,
    linear_decel: f64,
    yaw_decel: f64,
    support_height_m: f64,
    previous: Option<LtNavTwist>,
    prev_cmd: Option<LtNavTwist>,
) -> Option<(LtNavTwist, Vec<[f64; 3]>, f64)> {
    let mut candidates: Vec<(LtNavTwist, f64, bool)> = Vec::with_capacity(29);
    for &wz_frac in &[0.15, -0.15, 0.30, -0.30, 0.55, -0.55, 0.80, -0.80, 1.0, -1.0] {
        let wz = (wz_frac * max_wz).clamp(-max_wz, max_wz);
        let side = wz_frac.signum();
        for &vx_scale in &[0.85, 0.45] {
            let vx = (cmd_speed * vx_scale).min(max_vx);
            candidates.push((LtNavTwist { vx, vy: 0.0, wz }, side, false));
        }
    }
    for &side in &[1.0_f64, -1.0_f64] {
        let vx = (cmd_speed * 0.20).min(max_vx);
        let vy = (cmd_speed * 0.45 * side).clamp(-max_vy, max_vy);
        let wz = (0.75 * max_wz * side).clamp(-max_wz, max_wz);
        candidates.push((LtNavTwist { vx, vy, wz }, side, false));
        candidates.push((
            LtNavTwist {
                vx: (cmd_speed * 0.30).min(max_vx),
                vy: (cmd_speed * 0.55 * side).clamp(-max_vy, max_vy),
                wz: 0.0,
            },
            side,
            false,
        ));
        candidates.push((
            LtNavTwist {
                vx: 0.0,
                vy: (cmd_speed * 0.60 * side).clamp(-max_vy, max_vy),
                wz: 0.0,
            },
            side,
            false,
        ));
        candidates.push((
            LtNavTwist {
                vx: 0.0,
                vy: 0.0,
                wz: (0.80 * max_wz * side).clamp(-max_wz, max_wz),
            },
            side,
            true,
        ));
    }

    // When a small correction runs out of room, also score coasting straight
    // through a narrow approach before committing to the opposite curvature.
    if !anchor_clear && previous.is_some_and(|cmd| cmd.vx > 0.0 && cmd.vy == 0.0) {
        let vx = (cmd_speed * 0.85).min(max_vx);
        candidates.push((LtNavTwist { vx, vy: 0.0, wz: 0.0 }, 0.0, false));
    }
    // Recheck the last candidate from the current pose before comparing alternatives.
    if let Some(i) = candidates.iter().position(|(cmd, _, _)| Some(*cmd) == previous) {
        candidates[..=i].rotate_right(1);
    }
    let cur_yaw_err = normalize_angle(anchor_yaw - yaw).abs();
    let (_, cur_lat) = corridor_frame(anchor_pos, anchor_yaw, pos);
    let anc_c = anchor_yaw.cos();
    let anc_s = anchor_yaw.sin();
    let mut best: Option<(f64, LtNavTwist, [[f64; 3]; 21], usize, f64)> = None;
    for (cand, side, is_pivot) in candidates {
        if !cmd_braking_safe_pitched(
            g,
            pos,
            yaw,
            braking_pitch,
            support_height_m,
            cand,
            reaction_s,
            step_dt,
            linear_decel,
            yaw_decel,
        ) {
            continue;
        }

        let (free_dist, end_pos, end_yaw, anchor_fwd, preview_buf, preview_len) = if is_pivot {
            let probe_yaw = normalize_angle(yaw + 0.78 * side);
            if normalize_angle(probe_yaw - anchor_yaw).abs() > MAX_DETOUR_HEADING_RAD {
                continue;
            }
            let mut open = 0.0;
            let mut pts = [[0.0_f64; 3]; 21];
            pts[0] = pos;
            let mut pts_len = 1usize;
            let mut prev = pos;
            let mut state = TerrainFollowState::init(g, pos, probe_yaw, arc_pitch);
            let has_layers = g.has_surface_layers() && g.grid.body_profile().is_some();
            let c = probe_yaw.cos();
            let s = probe_yaw.sin();
            for step in 1..=10 {
                let d = step as f64 * 0.15;
                let nx = pos[0] + d * c;
                let ny = pos[1] + d * s;
                if step_terrain_follow(
                    g,
                    &mut state,
                    nx,
                    ny,
                    probe_yaw,
                    0.15,
                    0.15,
                    support_height_m,
                    0.22,
                ) == TerrainStepStatus::Blocked
                {
                    break;
                }
                let p = [nx, ny, state.z];
                let occ = if has_layers {
                    g.full_body_occupancy_3d(p, probe_yaw, state.pitch, state.roll)
                } else {
                    pose_occ_pitched(g, p, probe_yaw, state.pitch)
                };
                if occ != 0 || g.prediction_intersects(prev, probe_yaw, p, probe_yaw) {
                    break;
                }
                open = d;
                pts[pts_len] = p;
                pts_len += 1;
                prev = p;
            }
            if open < MIN_PIVOT_OPEN_M {
                continue;
            }
            // Pivot scores below forward-moving arcs unless close-range arcs are blocked.
            (open * 0.55, pos, probe_yaw, 0.0, pts, pts_len)
        } else {
            let travel_yaw = normalize_angle(yaw + cand.vy.atan2(cand.vx));
            if normalize_angle(travel_yaw - anchor_yaw).abs() > MAX_DETOUR_HEADING_RAD {
                continue;
            }
            let is_pure_sidestep = cand.vx.abs() < 0.05 && cand.vy.abs() > 0.05;
            let min_dist = if is_pure_sidestep {
                (cmd_speed * 0.65).clamp(0.35, 0.55)
            } else if !anchor_clear && side * preferred_side < 0.0 && op_wz == 0.0
                && g.grid.predictions().is_empty()
            {
                // A static side change needs the same opening as a turn. An arc
                // that barely reaches the preview cutoff can reverse again next tick.
                MIN_PIVOT_OPEN_M
            } else {
                MIN_ARC_FREE_M
            };
            let (dist, end_pos, end_yaw, pts, pts_len, clean_turn_done) =
                rollout_arc_buf(g, pos, yaw, arc_pitch, cand, 1.40, support_height_m);
            let fwd_prog = (end_pos[0] - pos[0]) * anc_c + (end_pos[1] - pos[1]) * anc_s;
            // Accept tight-radius arcs that reach the 1.65 rad cap obstacle-free only when
            // the exit heading still opens into collision-free space along the corridor.
            let clean_tight_turn = clean_turn_done
                && !is_pure_sidestep
                && dist >= 0.30
                && normalize_angle(end_yaw - anchor_yaw).abs() <= MAX_DETOUR_HEADING_RAD
                && ray_is_clear(
                    g,
                    end_pos,
                    end_yaw,
                    arc_pitch,
                    MIN_ARC_FREE_M,
                    support_height_m,
                );
            if fwd_prog < -MAX_DETOUR_BACKTRACK_M
                || (dist < min_dist && !clean_tight_turn)
                || (is_pure_sidestep
                    && !ray_is_clear(g, end_pos, yaw, arc_pitch, MIN_ARC_FREE_M, support_height_m))
            {
                continue;
            }
            (dist, end_pos, end_yaw, fwd_prog, pts, pts_len)
        };

        if Some(cand) == previous {
            return Some((cand, preview_buf[..preview_len].to_vec(), side));
        }
        let fwd_bonus = if is_pivot {
            0.0
        } else {
            0.25 * (cand.vx / cmd_speed.max(0.1)) + 0.30 * (anchor_fwd / 1.40).clamp(-0.5, 1.0)
        };
        let turn_penalty = 0.22 * (cand.wz.abs() / max_wz.max(0.2));
        let side_bonus = if !anchor_clear && preferred_side != 0.0 && (side * preferred_side) > 0.0 {
            0.25
        } else {
            0.0
        };
        let op_yaw_bonus = if op_wz.abs() > 0.08 && (side * op_wz) > 0.0 {
            0.35
        } else {
            0.0
        };
        let anchor_align_bonus = if anchor_clear {
            let end_yaw_err = normalize_angle(anchor_yaw - end_yaw).abs();
            0.55 * (cur_yaw_err - end_yaw_err)
        } else {
            0.0
        };
        let corridor_bonus = if anchor_clear && cur_lat.abs() <= MAX_CORRIDOR_REJOIN_LAT_M {
            let (_, end_lat) = corridor_frame(anchor_pos, anchor_yaw, end_pos);
            0.25 * (cur_lat.abs() - end_lat.abs()).clamp(-0.6, 0.6)
        } else {
            0.0
        };
        let continuity_pen = prev_cmd.map_or(0.0, |prev| {
            0.45 * (cand.vx - prev.vx).abs()
                + 0.35 * (cand.vy - prev.vy).abs()
                + 0.25 * (cand.wz - prev.wz).abs()
        });
        let zero_fwd_pen =
            if arc_pitch.is_finite() && arc_pitch.abs() > 0.08 && (is_pivot || cand.vx.abs() < 0.05)
            {
                0.35
            } else {
                0.0
            };
        let score = free_dist
            + fwd_bonus
            - turn_penalty
            + side_bonus
            + op_yaw_bonus
            + anchor_align_bonus
            + corridor_bonus
            - continuity_pen
            - zero_fwd_pen;

        if best.as_ref().is_none_or(|b| score > b.0) {
            best = Some((score, cand, preview_buf, preview_len, side));
        }
    }

    best.map(|(_, cmd, preview_buf, preview_len, side)| {
        (cmd, preview_buf[..preview_len].to_vec(), side)
    })
}

#[cfg(test)]
pub(super) fn rollout_arc(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    cmd: LtNavTwist,
    max_dist_m: f64,
    support_height_m: f64,
) -> (f64, [f64; 3], f64, Vec<[f64; 3]>) {
    let (dist, end_pos, psi, pts, pts_len, _) =
        rollout_arc_buf(g, pos, yaw, pose_pitch, cmd, max_dist_m, support_height_m);
    (dist, end_pos, psi, pts[..pts_len].to_vec())
}

fn rollout_arc_buf(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    cmd: LtNavTwist,
    max_dist_m: f64,
    support_height_m: f64,
) -> (f64, [f64; 3], f64, [[f64; 3]; 21], usize, bool) {
    let mut pts = [[0.0_f64; 3]; 21];
    pts[0] = pos;
    let speed = linear_speed(cmd);
    if speed <= 1e-4 {
        return (0.0, pos, yaw, pts, 1, false);
    }
    let dt_lin = LOOKAHEAD_STEP_M / speed;
    let dt_ang = if cmd.wz.abs() > 1e-3 {
        0.22 / cmd.wz.abs()
    } else {
        0.50
    };
    let dt = dt_lin.min(dt_ang).clamp(0.04, 0.45);
    let step_xy = speed * dt;
    let max_dz = 0.22_f64.max((step_xy * 0.78 + 0.08).min(0.24));
    let mut x = pos[0];
    let mut y = pos[1];
    let mut state = TerrainFollowState::init(g, pos, yaw, pose_pitch);
    let mut psi = yaw;
    let mut dist = 0.0;
    let mut turned = 0.0;
    let mut prev2 = pos;
    let has_layers = g.has_surface_layers() && g.grid.body_profile().is_some();
    let mut hit_obstacle = false;
    let mut pts_len = 1usize;
    for _ in 0..20 {
        let prev = [x, y, state.z];
        let prev_psi = psi;
        let cutoff = if dist < MIN_ARC_FREE_M { MIN_ARC_FREE_M.min(max_dist_m) } else { max_dist_m };
        let ds = step_xy.min(cutoff - dist);
        let dt = ds / speed;
        let (s, c) = (psi + 0.5 * cmd.wz * dt).sin_cos();
        let dx = (c * cmd.vx - s * cmd.vy) * dt;
        let dy = (s * cmd.vx + c * cmd.vy) * dt;
        x += dx;
        y += dy;
        let dpsi = cmd.wz * dt;
        psi = normalize_angle(psi + dpsi);
        if step_terrain_follow(
            g,
            &mut state,
            x,
            y,
            psi,
            ds,
            cmd.vx * dt,
            support_height_m,
            max_dz,
        ) == TerrainStepStatus::Blocked
        {
            psi = prev_psi;
            hit_obstacle = true;
            break;
        }
        let next = [x, y, state.z];
        let occ = if has_layers {
            g.full_body_occupancy_3d(next, psi, state.pitch, state.roll)
        } else {
            let pitch = step_local_pitch(prev2, next, state.pitch);
            pose_occ_pitched(g, next, psi, pitch)
        };
        if occ != 0 || g.prediction_intersects(prev, prev_psi, next, psi) {
            psi = prev_psi;
            hit_obstacle = true;
            break;
        }
        prev2 = prev;
        dist += ds;
        turned += dpsi.abs();
        pts[pts_len] = next;
        pts_len += 1;
        if dist >= max_dist_m || turned >= 1.65 {
            break;
        }
    }
    let end_pos = pts[pts_len - 1];
    (dist, end_pos, psi, pts, pts_len, !hit_obstacle && turned >= 1.65)
}

#[allow(clippy::too_many_arguments)]
pub(super) fn select_margin_escape(
    g: &ScanGridView<'_>,
    pos: [f64; 3],
    yaw: f64,
    pose_pitch: f64,
    anchor: f64,
    preferred_side: f64,
    previous: Option<u8>,
    measured: LtNavTwist,
    measured_valid: bool,
    recovery_speed_mps: f64,
    min_motion_speed_mps: f64,
    max_vx: f64,
    max_vy: f64,
    reaction_s: f64,
    linear_decel: f64,
    support_height_m: f64,
) -> Option<(u8, LtNavTwist, [f64; 3])> {
    let base_speed = recovery_speed_mps
        .clamp(0.12, 0.30)
        .min(max_vx.max(max_vy));
    if !base_speed.is_finite() || base_speed < min_motion_speed_mps {
        return None;
    }
    let measured_speed = if measured_valid {
        linear_speed(measured)
    } else {
        0.0
    };
    let near_stationary = !measured_valid || (measured_speed <= 0.10 && measured.wz.abs() <= 0.15);
    let c = yaw.cos();
    let s = yaw.sin();
    let anc_c = anchor.cos();
    let anc_s = anchor.sin();

    let mut best: Option<(f64, u8, LtNavTwist, [f64; 3])> = None;
    // Recheck the committed direction against this scan before searching alternatives.
    for k in previous.into_iter().chain((0..12).filter(|&i| Some(i) != previous)) {
        let ang = (k as f64) * std::f64::consts::FRAC_PI_6;
        let mut vx = (base_speed * ang.cos()).clamp(-max_vx, max_vx);
        let mut vy = (base_speed * ang.sin()).clamp(-max_vy, max_vy);
        let mut spd = vx.hypot(vy);
        if spd < min_motion_speed_mps || spd <= 1e-6 {
            continue;
        }
        if spd > recovery_speed_mps && recovery_speed_mps > 0.0 {
            let scale = recovery_speed_mps / spd;
            vx *= scale;
            vy *= scale;
            spd = recovery_speed_mps;
        }
        let align_dot = if measured_speed > 1e-6 {
            (measured.vx * vx + measured.vy * vy) / (measured_speed * spd)
        } else {
            0.0
        };
        let aligned_escape = measured_valid
            && measured_speed <= recovery_speed_mps + 0.10
            && measured.wz.abs() <= 0.15
            && align_dot >= 0.85;
        if !near_stationary && !aligned_escape {
            continue;
        }
        let check_speed = spd.max(measured_speed);
        let stop_time = if linear_decel.is_finite() && linear_decel > 0.0 {
            check_speed / linear_decel
        } else {
            0.0
        };
        if check_speed * (reaction_s + 0.5 * stop_time) > 0.48 {
            continue;
        }
        let proj_dist = (check_speed * (reaction_s + stop_time)).clamp(0.20, 0.48);
        let wvx = c * vx - s * vy;
        let wvy = s * vx + c * vy;
        let ex = pos[0] + wvx * (proj_dist / spd);
        let ey = pos[1] + wvy * (proj_dist / spd);
        let has_layers = g.has_surface_layers() && g.grid.body_profile().is_some();
        let pitched = pose_pitch.is_finite() && pose_pitch.abs() > 0.08;
        let end_pos = if has_layers {
            let ez = match g.query_4wheel_support_pitched([ex, ey], yaw, pos[2], pose_pitch) {
                SupportQuery::Supported(sp) => sp.base_z,
                _ => {
                    if pitched {
                        g.follow_surface_z_pitched(
                            ex,
                            ey,
                            yaw,
                            pos[2],
                            support_height_m,
                            0.24,
                            proj_dist * (vx / spd),
                            pose_pitch,
                        )
                    } else {
                        pos[2]
                    }
                }
            };
            [ex, ey, ez]
        } else if pitched {
            let ez = g.follow_surface_z_pitched(
                ex,
                ey,
                yaw,
                pos[2],
                support_height_m,
                0.24,
                proj_dist * (vx / spd),
                pose_pitch,
            );
            [ex, ey, ez]
        } else {
            let ez = surface_z_along_pitched(g, pos, yaw, [ex, ey], support_height_m, 0.0);
            [ex, ey, ez]
        };
        let path_ok = if has_layers || pitched {
            let t_mid = if pose_occ_pitched(g, pos, yaw, pose_pitch) != 0 {
                0.70
            } else {
                0.50
            };
            let mid_pos = [
                pos[0] + t_mid * (end_pos[0] - pos[0]),
                pos[1] + t_mid * (end_pos[1] - pos[1]),
                pos[2] + t_mid * (end_pos[2] - pos[2]),
            ];
            pose_occ_pitched(g, mid_pos, yaw, pose_pitch) == 0
                && pose_occ_pitched(g, end_pos, yaw, pose_pitch) == 0
        } else if g.has_turn_box() || (end_pos[2] - pos[2]).abs() <= 0.04 {
            g.supported_departure(pos, yaw, 0.0, end_pos, support_height_m)
        } else {
            g.escape_ground_supported(pos, end_pos, support_height_m)
                && g.boundary_departure_free_surface(pos, yaw, 0.0, support_height_m, end_pos)
                && g.surface_cylinder_occupancy_pitched(end_pos, yaw, 0.0, support_height_m) == 0
        };
        if !path_ok
            || g.prediction_intersects_surface(pos, yaw, end_pos, yaw, pose_pitch, support_height_m)
        {
            continue;
        }
        let cmd = LtNavTwist { vx, vy, wz: 0.0 };
        if previous == Some(k) {
            return Some((k, cmd, end_pos));
        }
        let dx = end_pos[0] - pos[0];
        let dy = end_pos[1] - pos[1];
        let fwd_prog = dx * anc_c + dy * anc_s;
        let lat_prog = if preferred_side != 0.0 {
            (-dx * anc_s + dy * anc_c) * preferred_side
        } else {
            0.0
        };
        let open_bonus = if ray_is_clear(g, end_pos, wvy.atan2(wvx), pose_pitch, 0.50, support_height_m) {
            0.40
        } else {
            0.0
        };
        let align_bonus = if measured_speed > 0.05 {
            0.25 * align_dot
        } else {
            0.0
        };
        let score = fwd_prog + 0.55 * lat_prog + open_bonus + align_bonus;
        if best.as_ref().is_none_or(|b| score > b.0) {
            best = Some((score, k, cmd, end_pos));
        }
    }
    best.map(|(_, k, cmd, end_pos)| (k, cmd, end_pos))
}
