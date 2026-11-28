//! Route validation, shortcutting, densification, elastic smoothing, and
//! collinear pruning migrated from `octoplanner/route_smoothing.cpp`.

use crate::route_check::{LtMlsCancelCheck, LtMlsPoint, LtMlsPose};

const LEVEL_TOLERANCE: f64 = 1e-6;
const MAX_SURFACE_STEP_JUMP: f64 = 0.45;

pub type LtMlsEdgeCheckFn =
    unsafe extern "C" fn(LtMlsPose, LtMlsPose, *mut std::ffi::c_void) -> i32;
pub type LtMlsBodyHeightFn =
    unsafe extern "C" fn(LtMlsPose, *mut f64, *mut std::ffi::c_void) -> i32;
pub type LtMlsEdgeCostFn =
    unsafe extern "C" fn(LtMlsPose, LtMlsPose, *mut std::ffi::c_void) -> f64;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtMlsSmoothCallbacks {
    pub valid: Option<LtMlsEdgeCheckFn>,
    pub height: Option<LtMlsBodyHeightFn>,
    pub cost: Option<LtMlsEdgeCostFn>,
    pub cancel: Option<LtMlsCancelCheck>,
    pub context: *mut std::ffi::c_void,
}

#[inline]
fn distance(a: LtMlsPoint, b: LtMlsPoint) -> f64 {
    (a.x - b.x).hypot(a.y - b.y).hypot(a.z - b.z)
}

#[inline]
fn pose_no_yaw(x: f64, y: f64, z: f64) -> LtMlsPose {
    LtMlsPose {
        point: LtMlsPoint { x, y, z },
        yaw: 0.0,
        has_yaw: 0,
    }
}

fn route_length(points: &[LtMlsPose]) -> f64 {
    points
        .windows(2)
        .map(|w| distance(w[0].point, w[1].point))
        .sum()
}

fn has_backtrack(result: &[LtMlsPose], first: usize, last: usize) -> bool {
    let origin = result[first].point;
    let target = result[last].point;
    let dx = target.x - origin.x;
    let dy = target.y - origin.y;
    let length_xy = dx.hypot(dy);
    if length_xy <= 1e-7 {
        return false;
    }
    let ux = dx / length_xy;
    let uy = dy / length_xy;
    let mut previous = 0.0_f64;
    for p in &result[(first + 1)..=last] {
        let progress = (p.point.x - origin.x) * ux + (p.point.y - origin.y) * uy;
        if progress < previous - 1e-6 {
            return true;
        }
        previous = progress;
    }
    false
}

fn has_lateral_detour(result: &[LtMlsPose], first: usize, last: usize) -> bool {
    let origin = result[first].point;
    let target = result[last].point;
    let dx = target.x - origin.x;
    let dy = target.y - origin.y;
    let length_xy = dx.hypot(dy);
    if length_xy <= 1e-7 {
        return false;
    }
    for p in &result[(first + 1)..last] {
        let cross = ((p.point.x - origin.x) * dy - (p.point.y - origin.y) * dx).abs();
        if cross / length_xy > 1e-4 {
            return true;
        }
    }
    false
}

/// Compact duplicate consecutive poses and check every segment with `valid`.
///
/// Mirrors `global_planner::checkRoute`: leaves `route` unmodified if empty or
/// cancelled before compaction; otherwise replaces `route` with the compacted
/// sequence before checking segments.
pub fn check_route<FV, FC>(route: &mut Vec<LtMlsPose>, mut valid: FV, mut cancel: FC) -> bool
where
    FV: FnMut(LtMlsPose, LtMlsPose) -> bool,
    FC: FnMut() -> bool,
{
    if route.is_empty() || cancel() {
        return false;
    }
    let mut compact = Vec::with_capacity(route.len());
    compact.push(route[0]);
    for i in 1..route.len() {
        if distance(compact.last().unwrap().point, route[i].point) > 1e-7 {
            compact.push(route[i]);
        } else if i + 1 == route.len() {
            let tail = compact.last_mut().unwrap();
            tail.yaw = route[i].yaw;
            tail.has_yaw = route[i].has_yaw;
        }
    }
    *route = compact;
    if route.len() == 1 {
        return valid(route[0], route[0]);
    }
    for i in 1..route.len() {
        if cancel() || !valid(route[i - 1], route[i]) {
            return false;
        }
    }
    true
}

fn sum_path_cost<F: FnMut(LtMlsPose, LtMlsPose) -> f64>(
    cost_fn: &mut F,
    points: &[LtMlsPose],
    first: usize,
    last: usize,
) -> f64 {
    let mut total = 0.0;
    for i in (first + 1)..=last {
        total += cost_fn(points[i - 1], points[i]);
    }
    total
}

/// Shortcutting, densification, 30-pass Laplacian smoothing, and collinear
/// pruning with exact terrain/callback parity to `global_planner::smoothRoute`.
pub fn smooth_route<FV, FH, FCost, FCancel>(
    route: &[LtMlsPose],
    mut valid: FV,
    mut height: Option<FH>,
    mut cancel: FCancel,
    mut cost: Option<FCost>,
) -> Vec<LtMlsPose>
where
    FV: FnMut(LtMlsPose, LtMlsPose) -> bool,
    FH: FnMut(LtMlsPose) -> Option<f64>,
    FCost: FnMut(LtMlsPose, LtMlsPose) -> f64,
    FCancel: FnMut() -> bool,
{
    if cancel() {
        return Vec::new();
    }
    let mut result = route.to_vec();
    if result.len() < 2 {
        return result;
    }
    if !check_route(&mut result, &mut valid, &mut cancel) {
        return Vec::new();
    }

    // Pass 1: greedy furthest-reachable shortcutting + surface-following backtrack removal.
    let mut first = 0usize;
    while first + 2 < result.len() {
        let mut last = result.len() - 1;
        while last > first + 1 {
            if cancel() {
                return Vec::new();
            }
            let a = result[first];
            let b = result[last];
            let mut supported = true;
            let mut first_height: Option<f64> = None;
            let mut changing_height = false;
            let mut follows_height = true;
            if (first == 0 && height.is_some()) || (a.point.z - b.point.z).abs() > LEVEL_TOLERANCE {
                supported = height.is_some();
                let samples = ((distance(a.point, b.point) / 0.1).ceil() as i32).max(1);
                let mut i = 1;
                while i < samples && supported {
                    if cancel() {
                        return Vec::new();
                    }
                    let t = f64::from(i) / f64::from(samples);
                    let point = pose_no_yaw(
                        a.point.x + t * (b.point.x - a.point.x),
                        a.point.y + t * (b.point.y - a.point.y),
                        a.point.z + t * (b.point.z - a.point.z),
                    );
                    let z = height.as_mut().and_then(|f| f(point));
                    supported = z.is_some();
                    if let Some(zv) = z {
                        if let Some(fh) = first_height {
                            changing_height = changing_height || (zv - fh).abs() > LEVEL_TOLERANCE;
                        } else {
                            first_height = Some(zv);
                        }
                        follows_height = follows_height && (zv - point.point.z).abs() <= LEVEL_TOLERANCE;
                        if changing_height && !follows_height {
                            break;
                        }
                    }
                    i += 1;
                }
            }

            // Keep collinear straight-stair profiles intact, while allowing 3D chords
            // to straighten lateral zig-zags and stair landing doglegs when every
            // sampled column stays supported without cliff drops.
            let mut allow_sloped_chord = false;
            if supported
                && changing_height
                && !follows_height
                && height.is_some()
                && (has_backtrack(&result, first, last) || has_lateral_detour(&result, first, last))
            {
                let mut baseline_len = 0.0;
                let mut baseline_rise = 0.0;
                for i in (first + 1)..=last {
                    baseline_len += distance(result[i - 1].point, result[i].point);
                    baseline_rise += (result[i].point.z - result[i - 1].point.z).abs();
                }
                if distance(a.point, b.point) < baseline_len - 1e-5 {
                    if let Some(chord_rise) = chord_surface_continuous(
                        a,
                        b,
                        MAX_SURFACE_STEP_JUMP,
                        height.as_mut(),
                        &mut cancel,
                    ) {
                        if chord_rise <= baseline_rise + 1e-3 {
                            allow_sloped_chord = true;
                        }
                    }
                }
            }

            if !supported || (changing_height && !follows_height && !allow_sloped_chord) {
                last -= 1;
                continue;
            }
            let direct_ok = valid(a, b)
                && match cost.as_mut() {
                    None => true,
                    Some(cost_fn) => {
                        let direct_c = cost_fn(a, b);
                        let mut base_c = 0.0;
                        for i in (first + 1)..=last {
                            base_c += cost_fn(result[i - 1], result[i]);
                        }
                        direct_c <= base_c + 1e-8
                    }
                };
            if direct_ok {
                result.drain((first + 1)..last);
                break;
            }

            // Surface-following shortcut removes voxel-scale horizontal backtracks
            // without relaxing the existing edge, support, or clearance checks.
            let candidate = surface_shortcut(
                &result,
                first,
                last,
                &mut valid,
                height.as_mut(),
                cost.as_mut(),
                &mut cancel,
            );
            if !candidate.is_empty() {
                result.splice((first + 1)..last, candidate[1..(candidate.len() - 1)].iter().copied());
                break;
            }
            last -= 1;
        }
        first += 1;
    }

    // Pass 2: densify flat segments at 0.1 m spacing for corner rounding.
    let mut dense = vec![result[0]];
    for i in 1..result.len() {
        let a = result[i - 1];
        let b = result[i];
        let count = if (a.point.z - b.point.z).abs() > LEVEL_TOLERANCE {
            1
        } else {
            ((distance(a.point, b.point) / 0.1).ceil() as i32).max(1)
        };
        for j in 1..=count {
            if cancel() {
                return Vec::new();
            }
            let t = f64::from(j) / f64::from(count);
            let mut point = if j == count {
                b
            } else {
                pose_no_yaw(
                    a.point.x + t * (b.point.x - a.point.x),
                    a.point.y + t * (b.point.y - a.point.y),
                    a.point.z + t * (b.point.z - a.point.z),
                )
            };
            if j < count {
                if let Some(ref mut height_fn) = height {
                    let Some(z) = height_fn(point) else {
                        dense.clear();
                        break;
                    };
                    point.point.z = z;
                }
            }
            dense.push(point);
        }
        if dense.is_empty() {
            break;
        }
    }
    if !dense.is_empty()
        && route_length(&dense) <= route_length(&result) + 1e-8
        && check_route(&mut dense, &mut valid, &mut cancel)
    {
        let cost_ok = match cost.as_mut() {
            None => true,
            Some(cost_fn) => {
                let dense_c = sum_path_cost(cost_fn, &dense, 0, dense.len() - 1);
                let res_c = sum_path_cost(cost_fn, &result, 0, result.len() - 1);
                dense_c <= res_c + 1e-8
            }
        };
        if cost_ok {
            result = dense;
        }
    }

    // Probe endpoint standing-band levels at most once each.
    let mut first_level = result[0].point.z;
    let mut last_level = result[result.len() - 1].point.z;
    if result.len() > 2 {
        if let Some(ref mut height_fn) = height {
            let mut endpoint_level = |endpoint: LtMlsPose, neighbor_z: f64| -> f64 {
                let mut probe = endpoint;
                probe.point.z = neighbor_z;
                match height_fn(probe) {
                    Some(level) if (level - probe.point.z).abs() <= LEVEL_TOLERANCE => probe.point.z,
                    _ => endpoint.point.z,
                }
            };
            first_level = endpoint_level(result[0], result[1].point.z);
            last_level = endpoint_level(result[result.len() - 1], result[result.len() - 2].point.z);
        }
    }

    // Pass 3: 30-pass dirty-tracked Laplacian smoothing.
    let mut dirty = vec![true; result.len()];
    for _pass in 0..30 {
        let mut moved = false;
        for i in 1..(result.len().saturating_sub(1)) {
            if cancel() {
                return Vec::new();
            }
            if !dirty[i] {
                continue;
            }
            dirty[i] = false;
            let a = result[i - 1];
            let b = result[i + 1];
            let current = result[i];
            let a_level = if i == 1 { first_level } else { a.point.z };
            let b_level = if i + 2 == result.len() {
                last_level
            } else {
                b.point.z
            };
            let flat_triple = (a_level - current.point.z).abs() <= LEVEL_TOLERANCE
                && (b_level - current.point.z).abs() <= LEVEL_TOLERANCE;
            if !flat_triple
                && (height.is_none()
                    || (i == 1 && (first_level - current.point.z).abs() > LEVEL_TOLERANCE)
                    || (i + 2 == result.len()
                        && (last_level - current.point.z).abs() > LEVEL_TOLERANCE)
                    || !has_lateral_detour(&result, i - 1, i + 1))
            {
                continue;
            }
            let alpha = if flat_triple { 0.5 } else { 0.25 };
            let mut point = pose_no_yaw(
                (1.0 - alpha) * current.point.x + alpha * 0.5 * (a.point.x + b.point.x),
                (1.0 - alpha) * current.point.y + alpha * 0.5 * (a.point.y + b.point.y),
                current.point.z,
            );
            if distance(point.point, current.point) < 1e-5 {
                continue;
            }
            if let Some(ref mut height_fn) = height {
                let Some(z) = height_fn(point) else {
                    continue;
                };
                if flat_triple {
                    if (z - current.point.z).abs() > LEVEL_TOLERANCE {
                        continue;
                    }
                } else if (z - current.point.z).abs() > MAX_SURFACE_STEP_JUMP + 1e-6 {
                    continue;
                }
                point.point.z = z;
            }
            let min_gain = if flat_triple { -1e-9 } else { 1e-5 };
            if distance(a.point, point.point) + distance(point.point, b.point)
                > distance(a.point, current.point) + distance(current.point, b.point) - min_gain
            {
                continue;
            }
            if !valid(a, point) || !valid(point, b) {
                continue;
            }
            if !flat_triple
                && (chord_surface_continuous(
                    a,
                    point,
                    MAX_SURFACE_STEP_JUMP,
                    height.as_mut(),
                    &mut cancel,
                )
                .is_none()
                    || chord_surface_continuous(
                        point,
                        b,
                        MAX_SURFACE_STEP_JUMP,
                        height.as_mut(),
                        &mut cancel,
                    )
                    .is_none())
            {
                continue;
            }
            if let Some(ref mut cost_fn) = cost {
                if cost_fn(a, point) + cost_fn(point, b)
                    > cost_fn(a, current) + cost_fn(current, b) + 1e-8
                {
                    continue;
                }
            }
            result[i] = point;
            dirty[i - 1] = true;
            dirty[i] = true;
            dirty[i + 1] = true;
            moved = true;
        }
        if !moved {
            break;
        }
    }

    // Pass 4: collapse redundant near-collinear interior points on flat runs.
    if result.len() > 2 && !cancel() {
        let mut pruned = Vec::with_capacity(result.len());
        pruned.push(result[0]);
        let mut anchor = 0usize;
        for i in 1..(result.len() - 1) {
            if cancel() {
                return Vec::new();
            }
            let a = *pruned.last().unwrap();
            let mid = result[i];
            let b = result[i + 1];
            let a_z = if anchor == 0 { first_level } else { a.point.z };
            let b_z = if i + 2 == result.len() {
                last_level
            } else {
                b.point.z
            };
            let flat_triple = (a_z - mid.point.z).abs() <= LEVEL_TOLERANCE
                && (b_z - mid.point.z).abs() <= LEVEL_TOLERANCE;
            if flat_triple {
                let abx = b.point.x - a.point.x;
                let aby = b.point.y - a.point.y;
                let abz = b.point.z - a.point.z;
                let ab2 = abx * abx + aby * aby + abz * abz;
                let mut collinear = true;
                for p in &result[(anchor + 1)..=i] {
                    let t = if ab2 > 1e-12 {
                        (((p.point.x - a.point.x) * abx
                            + (p.point.y - a.point.y) * aby
                            + (p.point.z - a.point.z) * abz)
                            / ab2)
                            .clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let ex = p.point.x - (a.point.x + t * abx);
                    let ey = p.point.y - (a.point.y + t * aby);
                    let ez = p.point.z - (a.point.z + t * abz);
                    if ex * ex + ey * ey + ez * ez > 1e-4 {
                        collinear = false;
                        break;
                    }
                }
                if collinear
                    && valid(a, b)
                    && match cost.as_mut() {
                        None => true,
                        Some(cost_fn) => {
                            let direct_c = cost_fn(a, b);
                            let mut base_c = 0.0;
                            for k in (anchor + 1)..=(i + 1) {
                                base_c += cost_fn(result[k - 1], result[k]);
                            }
                            direct_c <= base_c + 1e-8
                        }
                    }
                {
                    continue;
                }
            }
            pruned.push(mid);
            anchor = i;
        }
        pruned.push(*result.last().unwrap());
        result = pruned;
    }

    if cancel() {
        Vec::new()
    } else {
        result
    }
}

fn chord_surface_continuous<FH, FC>(
    a: LtMlsPose,
    b: LtMlsPose,
    max_step_jump: f64,
    height: Option<&mut FH>,
    cancel: &mut FC,
) -> Option<f64>
where
    FH: FnMut(LtMlsPose) -> Option<f64>,
    FC: FnMut() -> bool,
{
    let height_fn = height?;
    let seg_len = distance(a.point, b.point);
    let samples = ((seg_len / 0.1).ceil() as i32).max(1);
    let mut prev_z = height_fn(a)?;
    let mut total_rise = 0.0;
    for i in 1..=samples {
        if cancel() {
            return None;
        }
        let t = f64::from(i) / f64::from(samples);
        let point = pose_no_yaw(
            a.point.x + t * (b.point.x - a.point.x),
            a.point.y + t * (b.point.y - a.point.y),
            a.point.z + t * (b.point.z - a.point.z),
        );
        let z = height_fn(point)?;
        let step = (z - prev_z).abs();
        if step > max_step_jump + 1e-6 {
            return None;
        }
        total_rise += step;
        prev_z = z;
    }
    Some(total_rise)
}

fn surface_shortcut<FV, FH, FCost, FCancel>(
    result: &[LtMlsPose],
    first: usize,
    last: usize,
    valid: &mut FV,
    height: Option<&mut FH>,
    cost: Option<&mut FCost>,
    cancel: &mut FCancel,
) -> Vec<LtMlsPose>
where
    FV: FnMut(LtMlsPose, LtMlsPose) -> bool,
    FH: FnMut(LtMlsPose) -> Option<f64>,
    FCost: FnMut(LtMlsPose, LtMlsPose) -> f64,
    FCancel: FnMut() -> bool,
{
    let Some(height_fn) = height else {
        return Vec::new();
    };
    if !has_backtrack(result, first, last) {
        return Vec::new();
    }
    let a = result[first];
    let b = result[last];
    let horizontal = (b.point.x - a.point.x).hypot(b.point.y - a.point.y);
    let samples = ((horizontal / 0.1).ceil() as i32).max(1);
    let mut candidate = Vec::with_capacity(samples as usize + 1);
    candidate.push(a);
    for i in 1..samples {
        if cancel() {
            return Vec::new();
        }
        let t = f64::from(i) / f64::from(samples);
        let source = first + (t * (last - first) as f64).round() as usize;
        let mut point = pose_no_yaw(
            a.point.x + t * (b.point.x - a.point.x),
            a.point.y + t * (b.point.y - a.point.y),
            result[source].point.z,
        );
        let Some(z) = height_fn(point) else {
            return Vec::new();
        };
        point.point.z = z;
        candidate.push(point);
    }
    candidate.push(b);
    for i in 1..candidate.len() {
        if !valid(candidate[i - 1], candidate[i]) {
            return Vec::new();
        }
    }
    let mut baseline_length = 0.0;
    for i in (first + 1)..=last {
        baseline_length += distance(result[i - 1].point, result[i].point);
    }
    if route_length(&candidate) > baseline_length + 1e-8 {
        return Vec::new();
    }
    if let Some(cost_fn) = cost {
        let mut candidate_cost = 0.0;
        for i in 1..candidate.len() {
            candidate_cost += cost_fn(candidate[i - 1], candidate[i]);
        }
        let mut base_cost = 0.0;
        for i in (first + 1)..=last {
            base_cost += cost_fn(result[i - 1], result[i]);
        }
        if candidate_cost > base_cost + 1e-8 {
            return Vec::new();
        }
    }
    candidate
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        lt_mls_check_route, lt_mls_free_pose_buffer, lt_mls_smooth_callbacks_size,
        lt_mls_smooth_route, LtMlsPoseBuffer,
    };

    fn pt(x: f64, y: f64, z: f64) -> LtMlsPose {
        pose_no_yaw(x, y, z)
    }

    #[test]
    fn wall_detour_and_stacked_floor_smoothing() {
        let wall = |a: LtMlsPose, b: LtMlsPose| {
            let count = ((distance(a.point, b.point) / 0.005).ceil() as i32).max(1);
            for i in 0..=count {
                let t = f64::from(i) / f64::from(count);
                let x = a.point.x + t * (b.point.x - a.point.x);
                let y = a.point.y + t * (b.point.y - a.point.y);
                if x.abs() <= 0.4 && y.abs() <= 0.4 {
                    return false;
                }
            }
            true
        };
        let detour = vec![
            pt(-1.0, 0.0, 0.35),
            pt(-1.0, 1.0, 0.35),
            pt(1.0, 1.0, 0.35),
            pt(1.0, 0.0, 0.35),
        ];
        let rounded = smooth_route(
            &detour,
            wall,
            Some(|p: LtMlsPose| Some(p.point.z)),
            || false,
            None::<fn(LtMlsPose, LtMlsPose) -> f64>,
        );
        assert!(!rounded.is_empty());
        assert!(route_length(&rounded) < route_length(&detour) - 0.1);
        assert!(rounded.windows(2).all(|w| wall(w[0], w[1])));

        let upper = vec![
            pt(-1.0, 0.0, 2.35),
            pt(-0.4, 0.2, 2.35),
            pt(1.0, 0.0, 2.35),
        ];
        let upper_res = smooth_route(
            &upper,
            |a, b| (a.point.z - 2.35).abs() < 1e-8 && (b.point.z - 2.35).abs() < 1e-8,
            Some(|p: LtMlsPose| Some(if p.point.z > 1.0 { 2.35 } else { 0.35 })),
            || false,
            None::<fn(LtMlsPose, LtMlsPose) -> f64>,
        );
        assert!(!upper_res.is_empty());
        assert!(upper_res.iter().all(|p| (p.point.z - 2.35).abs() < 1e-8));
    }

    #[test]
    fn endpoint_probe_count_and_transition_short_circuit() {
        let wall = |a: LtMlsPose, b: LtMlsPose| {
            let count = ((distance(a.point, b.point) / 0.005).ceil() as i32).max(1);
            for i in 0..=count {
                let t = f64::from(i) / f64::from(count);
                let x = a.point.x + t * (b.point.x - a.point.x);
                let y = a.point.y + t * (b.point.y - a.point.y);
                if x.abs() <= 0.4 && y.abs() <= 0.4 {
                    return false;
                }
            }
            true
        };
        let measured = vec![
            pt(-1.0, 0.0, 0.37),
            pt(-1.0, 1.0, 0.35),
            pt(1.0, 1.0, 0.35),
            pt(1.0, 0.0, 0.37),
        ];
        let (mut first_probes, mut last_probes) = (0, 0);
        let res = smooth_route(
            &measured,
            wall,
            Some(|p: LtMlsPose| {
                if p.point.x == -1.0 && p.point.y == 0.0 {
                    first_probes += 1;
                }
                if p.point.x == 1.0 && p.point.y == 0.0 {
                    last_probes += 1;
                }
                ((p.point.z - 0.35).abs() <= 0.05).then_some(p.point.z)
            }),
            || false,
            None::<fn(LtMlsPose, LtMlsPose) -> f64>,
        );
        assert!(!res.is_empty());
        assert_eq!(first_probes, 1);
        assert_eq!(last_probes, 1);

        let transition = vec![pt(0.0, 0.0, 0.35), pt(0.5, 0.0, 0.45), pt(1.0, 0.0, 0.55)];
        let mut samples = 0;
        let t_res = smooth_route(
            &transition,
            |_, _| true,
            Some(|p: LtMlsPose| {
                samples += 1;
                Some(if p.point.x < 0.5 { 0.35 } else { 0.55 })
            }),
            || false,
            None::<fn(LtMlsPose, LtMlsPose) -> f64>,
        );
        assert_eq!(t_res.len(), transition.len());
        assert_eq!(samples, 8);
    }

    #[test]
    fn ffi_smoothing_and_null_guards() {
        unsafe extern "C" fn always_ok(_: LtMlsPose, _: LtMlsPose, _: *mut std::ffi::c_void) -> i32 {
            1
        }
        unsafe extern "C" fn flat_height(
            p: LtMlsPose,
            out_z: *mut f64,
            _: *mut std::ffi::c_void,
        ) -> i32 {
            *out_z = p.point.z;
            1
        }
        let mut out = LtMlsPoseBuffer::default();
        assert_eq!(
            unsafe { lt_mls_check_route(std::ptr::null(), 1, Some(always_ok), None, std::ptr::null_mut(), &mut out) },
            -1
        );
        assert_eq!(
            unsafe { lt_mls_smooth_route(std::ptr::null(), 0, std::ptr::null(), &mut out) },
            -1
        );
        let route = [pt(0.0, 0.0, 0.35), pt(0.5, 0.0, 0.35), pt(1.0, 0.0, 0.35)];
        let cb = LtMlsSmoothCallbacks {
            valid: Some(always_ok),
            height: Some(flat_height),
            cost: None,
            cancel: None,
            context: std::ptr::null_mut(),
        };
        assert_eq!(
            unsafe { lt_mls_smooth_route(route.as_ptr(), route.len() as u64, &cb, &mut out) },
            0
        );
        assert_eq!(out.len, 2);
        unsafe { lt_mls_free_pose_buffer(&mut out) };
        assert_eq!(
            lt_mls_smooth_callbacks_size(),
            std::mem::size_of::<LtMlsSmoothCallbacks>() as u64
        );
    }
}
