use crate::poly_traj::{self, QuinticPolyTraj};
use lingtu_nav_geom::scan_grid::ScanGridView;

use super::{
    add3, cross3, dot3, norm2, norm3, normalize3, scale3, sq_norm3, sub3,
    LtScanBoundedSeedInput, LtScanBoundedSeedOutput,
};

// ============================================================================
// Seed Construction (`seed.cpp`)
// ============================================================================

/// Trapezoidal velocity-profile segment durations along a 3D polyline.
pub fn reference_durations(
    points: &[[f64; 3]],
    start_vel: [f64; 3],
    end_vel: [f64; 3],
    max_vel: f64,
    max_acc: f64,
    times_out: &mut [f64],
) -> bool {
    let count = points.len();
    if count < 2 || times_out.len() < count - 1 {
        return false;
    }
    let segs = count - 1;
    let mut distance = vec![0.0_f64; segs];
    for i in 0..segs {
        distance[i] = norm3(sub3(points[i + 1], points[i]));
    }
    let mut speed = vec![max_vel; count];
    speed[0] = max_vel.min(norm3(start_vel));
    speed[count - 1] = max_vel.min(norm3(end_vel));

    for i in 1..count {
        let reachable = (speed[i - 1] * speed[i - 1] + 2.0 * max_acc * distance[i - 1]).sqrt();
        speed[i] = speed[i].min(reachable);
    }
    for i in (1..count).rev() {
        let reachable = (speed[i] * speed[i] + 2.0 * max_acc * distance[i - 1]).sqrt();
        speed[i - 1] = speed[i - 1].min(reachable);
    }

    for i in 0..segs {
        let peak = max_vel.min(
            (max_acc * distance[i] + 0.5 * (speed[i] * speed[i] + speed[i + 1] * speed[i + 1]))
                .sqrt(),
        );
        let ramps =
            (2.0 * peak * peak - speed[i] * speed[i] - speed[i + 1] * speed[i + 1]) / (2.0 * max_acc);
        let mut t = (2.0 * peak - speed[i] - speed[i + 1]) / max_acc
            + (distance[i] - ramps).max(0.0) / max_vel;
        let nominal = distance[i] / max_vel
            * (if i == 0 { 2.0 } else { 1.0 })
            * (if i + 2 == count { 2.0 } else { 1.0 });
        t = t.max(nominal);
        times_out[i] = t;
    }
    true
}

/// 64-iteration fixed-point ramp + cruise bounded-velocity quintic seed.
pub fn bounded_velocity_seed(
    input: &LtScanBoundedSeedInput,
) -> Option<(LtScanBoundedSeedOutput, QuinticPolyTraj)> {
    let speed = input.max_vel;
    if sq_norm3(input.start_acc) != 0.0
        || norm3(input.start_vel) > speed + 1e-9
        || norm3(input.target_vel) > speed + 1e-9
    {
        return None;
    }

    let ramp_time = |velocity: [f64; 3], cruise_velocity: [f64; 3]| -> f64 {
        let delta = norm3(sub3(cruise_velocity, velocity));
        if delta <= 1e-9 {
            return 0.0;
        }
        (1.5 * delta / input.max_acc).max((6.0 * delta / input.max_jerk).sqrt())
    };

    let mut cruise_velocity = scale3(normalize3(sub3(input.target, input.start)), speed);
    let mut accelerate_time = 0.0_f64;
    let mut brake_time = 0.0_f64;
    let mut cruise_displacement = [0.0_f64; 3];
    let mut converged = false;

    for _ in 0..64 {
        accelerate_time = ramp_time(input.start_vel, cruise_velocity);
        brake_time = ramp_time(input.target_vel, cruise_velocity);
        cruise_displacement = sub3(
            sub3(
                sub3(input.target, input.start),
                scale3(input.start_vel, 0.5 * accelerate_time),
            ),
            scale3(input.target_vel, 0.5 * brake_time),
        );
        if norm3(cruise_displacement) <= 0.5 * speed * (accelerate_time + brake_time) {
            return None;
        }
        let next_velocity = scale3(normalize3(cruise_displacement), speed);
        if norm3(sub3(next_velocity, cruise_velocity)) <= 1e-9 {
            cruise_velocity = next_velocity;
            converged = true;
            break;
        }
        cruise_velocity = scale3(normalize3(add3(cruise_velocity, next_velocity)), speed);
    }
    if !converged {
        return None;
    }

    let cruise_equivalent_time = norm3(cruise_displacement) / speed;
    let cruise_time = cruise_equivalent_time - 0.5 * (accelerate_time + brake_time);
    if cruise_time <= 0.0 {
        return None;
    }

    let cruise_start = add3(
        input.start,
        scale3(add3(input.start_vel, cruise_velocity), 0.5 * accelerate_time),
    );
    let cruise_end = sub3(
        input.target,
        scale3(add3(cruise_velocity, input.target_vel), 0.5 * brake_time),
    );

    let mut out = LtScanBoundedSeedOutput::default();
    let mut traj = QuinticPolyTraj::default();

    let mut append = |p0: [f64; 3], v0: [f64; 3], p1: [f64; 3], v1: [f64; 3], time: f64| {
        if time == 0.0 {
            return;
        }
        let c = poly_traj::compute_quintic_coeffs(p0, v0, [0.0; 3], p1, v1, [0.0; 3], time);
        let idx = out.segment_count as usize;
        if idx < 3 {
            out.segment_times[idx] = time;
            let base = idx * 18;
            for axis in 0..3 {
                out.segment_coeffs[base + axis * 6..base + (axis + 1) * 6]
                    .copy_from_slice(&c[axis]);
            }
            out.segment_count += 1;
        }
        traj.push_segment(c, time);
    };

    append(
        input.start,
        input.start_vel,
        cruise_start,
        cruise_velocity,
        accelerate_time,
    );
    append(
        cruise_start,
        cruise_velocity,
        cruise_end,
        cruise_velocity,
        cruise_time,
    );
    append(
        cruise_end,
        cruise_velocity,
        input.target,
        input.target_vel,
        brake_time,
    );

    let full_ramp_time =
        (1.5 * speed / input.max_acc).max((6.0 * speed / input.max_jerk).sqrt());
    out.duration = accelerate_time + cruise_time + brake_time;
    out.interval = input.interval_in.min(full_ramp_time / 3.0);
    Some((out, traj))
}

/// Interpolate Z linearly along accumulated XY arc length, pinning endpoints.
pub fn apply_linear_z_reference(points: &mut [[f64; 3]], start_z: f64, target_z: f64) {
    let n = points.len();
    if n == 0 {
        return;
    }
    if n == 1 {
        points[0][2] = start_z;
        return;
    }

    let mut acc_xy = vec![0.0_f64; n];
    for i in 1..n {
        acc_xy[i] = acc_xy[i - 1] + norm2(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1]);
    }
    let total_xy = acc_xy[n - 1];
    let denom = (n - 1) as f64;
    for i in 0..n {
        let ratio = if total_xy > 1e-6 {
            acc_xy[i] / total_xy
        } else {
            (i as f64) / denom
        };
        points[i][2] = start_z + ratio * (target_z - start_z);
    }
    points[0][2] = start_z;
    points[n - 1][2] = target_z;
}

/// Output of `apply_reference_seed`.
pub struct ReferenceSeedOutcome {
    pub applied: bool,
    pub reference_progress: f64,
    pub interval: f64,
    pub points: Vec<[f64; 3]>,
}

/// Exact port of `seed::applyReferenceSeed`, preserving collinear pruning,
/// curvature gating, blocked planar detour rejection, chord-clear bend
/// selection, and 3D progress resampling.
#[allow(clippy::too_many_arguments)]
pub fn apply_reference_seed(
    seed_points: &[[f64; 3]],
    interval_in: f64,
    planar_ref: Option<&[[f64; 3]]>,
    has_planar_ref_ptr: bool,
    guide_samples: &[[f64; 3]],
    start: [f64; 3],
    start_vel: [f64; 3],
    target: [f64; 3],
    spacing: f64,
    grid: Option<&ScanGridView<'_>>,
    random_retry: bool,
    reference_progress_in: f64,
) -> ReferenceSeedOutcome {
    let mut ref_prog = reference_progress_in;
    let reject = |prog: f64| ReferenceSeedOutcome {
        applied: false,
        reference_progress: prog,
        interval: interval_in,
        points: Vec::new(),
    };
    if seed_points.len() < 2 {
        return reject(ref_prog);
    }

    let mut guide: Vec<[f64; 3]> = Vec::new();
    if let Some(pref) = planar_ref.filter(|s| s.len() > 1) {
        let mut progress = vec![0.0_f64; pref.len()];
        for i in 1..progress.len() {
            progress[i] = progress[i - 1] + norm3(sub3(pref[i], pref[i - 1]));
        }
        let project = |point: [f64; 3], minimum: f64| -> (f64, [f64; 3]) {
            let mut result = (minimum, *pref.last().unwrap());
            let mut best = f64::INFINITY;
            for i in 1..progress.len() {
                let span = progress[i] - progress[i - 1];
                if span <= 1e-12 || progress[i] < minimum {
                    continue;
                }
                let direction = sub3(pref[i], pref[i - 1]);
                let lower = ((minimum - progress[i - 1]) / span).clamp(0.0, 1.0);
                let fraction =
                    (dot3(sub3(point, pref[i - 1]), direction) / (span * span)).clamp(lower, 1.0);
                let candidate = add3(pref[i - 1], scale3(direction, fraction));
                let dist_sq = sq_norm3(sub3(candidate, point));
                if dist_sq < best - 1e-12 {
                    best = dist_sq;
                    result = (progress[i - 1] + fraction * span, candidate);
                }
            }
            result
        };
        let first = project(start, ref_prog);
        let last = project(target, first.0);
        if last.0 - first.0 <= 1e-9 {
            return reject(ref_prog);
        }
        ref_prog = first.0;
        guide.push(first.1);
        for i in 1..progress.len() {
            if progress[i] > first.0 + 1e-9 && progress[i] < last.0 - 1e-9 {
                guide.push(pref[i]);
            }
        }
        guide.push(last.1);
    } else {
        if guide_samples.len() < 2 {
            return reject(ref_prog);
        }
        guide.extend_from_slice(guide_samples);
    }

    // Prune collinear interior guide samples.
    let mut count = 0usize;
    for i in 0..guide.len() {
        let point = guide[i];
        if count >= 2 {
            let incoming = sub3(guide[count - 1], guide[count - 2]);
            let outgoing = sub3(point, guide[count - 1]);
            if dot3(incoming, outgoing) > 0.0
                && norm3(cross3(incoming, outgoing)) <= 1e-6 * norm3(incoming) * norm3(outgoing)
            {
                guide[count - 1] = point;
                continue;
            }
        }
        guide[count] = point;
        count += 1;
    }
    guide.truncate(count);
    if guide.len() < 2 {
        return reject(ref_prog);
    }

    let mut guide_length = Vec::with_capacity(guide.len());
    guide_length.push(0.0_f64);
    for i in 1..guide.len() {
        let prev = *guide_length.last().unwrap();
        guide_length.push(prev + norm3(sub3(guide[i], guide[i - 1])));
    }
    let mut length = *guide_length.last().unwrap();
    if length <= 1e-9 {
        return reject(ref_prog);
    }

    let mut curved_z = false;
    let mut curved_xy = false;
    let g_front = guide[0];
    let g_back = guide[guide.len() - 1];
    for i in 1..(guide.len() - 1) {
        let ratio = guide_length[i] / length;
        let interp = add3(scale3(g_front, 1.0 - ratio), scale3(g_back, ratio));
        let dev = sub3(guide[i], interp);
        curved_z = curved_z || dev[2].abs() > 1e-5;
        curved_xy = curved_xy || (has_planar_ref_ptr && norm2(dev[0], dev[1]) > 1e-5);
    }
    if !curved_z && !curved_xy {
        return reject(ref_prog);
    }
    if !curved_z && random_retry {
        return reject(ref_prog);
    }

    // Replace endpoints with exact physical start/target after curvature check.
    let start_proj = guide[0];
    guide[0] = start;
    *guide.last_mut().unwrap() = target;

    // Do not pull an active lateral detour back into a blocked planar reference,
    // or snap sideways into a passed bend when the direct chord is already clear.
    if !curved_z && norm2(start[0] - start_proj[0], start[1] - start_proj[1]) > spacing {
        if let Some(g) = grid {
            for i in 0..(guide.len() - 1) {
                let sx = guide[i + 1][0] - guide[i][0];
                let sy = guide[i + 1][1] - guide[i][1];
                if sx * sx + sy * sy <= 1e-12 {
                    continue;
                }
                let yaw = sy.atan2(sx);
                if g.inflate_occupancy_segment(guide[i], yaw, guide[i + 1], yaw) != 0 {
                    return reject(ref_prog);
                }
            }
        }
        let vel_xy_norm = norm2(start_vel[0], start_vel[1]);
        if vel_xy_norm >= 0.1 && guide.len() >= 3 {
            let vdx = start_vel[0] / vel_xy_norm;
            let vdy = start_vel[1] / vel_xy_norm;
            let rjx = guide[1][0] - start[0];
            let rjy = guide[1][1] - start[1];
            let chx = target[0] - start[0];
            let chy = target[1] - start[1];
            let rjn = norm2(rjx, rjy);
            let chn = norm2(chx, chy);
            if rjn > 1e-6 && chn > 1e-6 {
                let rejoin_cos = (vdx * rjx + vdy * rjy) / rjn;
                let chord_cos = (vdx * chx + vdy * chy) / chn;
                let chord_yaw = chy.atan2(chx);
                if rejoin_cos < 0.8660254
                    && rejoin_cos + 0.05 < chord_cos
                    && grid.is_none_or(|g| {
                        g.inflate_occupancy_segment(start, chord_yaw, target, chord_yaw) == 0
                    })
                {
                    return reject(ref_prog);
                }
            }
        }
    }

    for i in 1..guide.len() {
        guide_length[i] = guide_length[i - 1] + norm3(sub3(guide[i], guide[i - 1]));
    }
    length = *guide_length.last().unwrap();

    let mut seed_length = vec![0.0_f64; seed_points.len()];
    for i in 1..seed_points.len() {
        seed_length[i] = seed_length[i - 1] + norm3(sub3(seed_points[i], seed_points[i - 1]));
    }
    let old_intervals = (seed_points.len() - 1) as i32;
    let intervals = old_intervals.max((length / spacing).ceil() as i32);
    let seed_total = *seed_length.last().unwrap();
    let mut result = Vec::with_capacity((intervals + 1) as usize);
    let mut segment = 0usize;
    for sample in 0..=intervals {
        let phase = (sample as f64) * (old_intervals as f64) / (intervals as f64);
        let seed_idx = ((old_intervals - 1).min(phase as i32)).max(0) as usize;
        let fraction = phase - (seed_idx as f64);
        let progress = if seed_total > 1e-9 {
            ((1.0 - fraction) * seed_length[seed_idx] + fraction * seed_length[seed_idx + 1])
                / seed_total
        } else {
            (sample as f64) / (intervals as f64)
        };
        let distance = progress * length;
        while segment + 2 < guide.len() && guide_length[segment + 1] <= distance {
            segment += 1;
        }
        let span = guide_length[segment + 1] - guide_length[segment];
        let along = if span > 1e-12 {
            (distance - guide_length[segment]) / span
        } else {
            0.0
        };
        let pt = add3(
            scale3(guide[segment], 1.0 - along),
            scale3(guide[segment + 1], along),
        );
        result.push(pt);
    }

    ReferenceSeedOutcome {
        applied: true,
        reference_progress: ref_prog,
        interval: interval_in * (old_intervals as f64) / (intervals as f64),
        points: result,
    }
}

