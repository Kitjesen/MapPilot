//! Fixed-point Q58 3D DDA raycasting and coarse-bucket ray deduplication.

use super::*;

pub(super) const EPS_Q: i64 = 256; // 4 * f64::EPSILON * 2^58
pub(super) const INF_Q: i64 = 1i64 << 62;

#[inline(always)]
pub(super) fn dda_axis_f64(rem: i32, step: i32, dg: f64, frac_pos: f64, frac_neg: f64) -> (f64, f64) {
    if rem > 0 && step != 0 {
        let inv = 1.0 / dg.abs();
        (inv, (if step > 0 { frac_pos } else { frac_neg }) * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    }
}

#[inline(always)]
pub(super) fn dda_axis_q58(rem: i32, t_max: f64, t_delta: f64) -> (i64, i64, i64) {
    const Q58_SCALE: f64 = 288_230_376_151_711_744.0; // 2^58
    const ONE_Q: i64 = 1i64 << 58;
    if rem > 0 {
        let t0 = (t_max * Q58_SCALE + 0.5) as i64;
        let td = if rem == 1 { ONE_Q } else { (t_delta * Q58_SCALE + 0.5) as i64 };
        (t0, td, t0 + (rem as i64) * td)
    } else {
        (INF_Q, 0, INF_Q)
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
pub(super) fn dda_axis_wrap(
    wrap: bool,
    step: i32,
    start_p: usize,
    dim: usize,
    stride: usize,
    t0: i64,
    td: i64,
    dp: isize,
) -> (i64, isize) {
    if wrap {
        let steps = if step > 0 { dim - 1 - start_p } else { start_p } as i64;
        let span = ((dim - 1) * stride) as isize;
        let wdp = if step > 0 { -span } else { span };
        (t0 + steps * td, wdp)
    } else {
        (INF_Q, dp)
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
pub(super) fn trace_q58_loop<const WRAP: bool, const NO_STOP: bool>(
    mask: &mut [u64],
    mut p: usize,
    p_end: usize,
    mut tx: i64,
    mut ty: i64,
    mut tz: i64,
    tdx: i64,
    tdy: i64,
    tdz: i64,
    tx_stop: i64,
    ty_stop: i64,
    tz_stop: i64,
    dp_x: isize,
    dp_y: isize,
    dp_z: isize,
    tx_wrap: i64,
    ty_wrap: i64,
    tz_wrap: i64,
    wrap_dp_x: isize,
    wrap_dp_y: isize,
    wrap_dp_z: isize,
    stop_before_end: bool,
) {
    let wi_mask = mask.len() - 1;
    while p != p_end {
        mask[(p >> 6) & wi_mask] |= 1u64 << (p & 63);
        let (nx, ny, nz) = (tx + tdx, ty + tdy, tz + tdz);
        let thresh = tx.min(ty).min(tz) + EPS_Q;
        let (hx, hy, hz) = (tx <= thresh, ty <= thresh, tz <= thresh);
        let (ddx, ddy, ddz) = if WRAP {
            (
                if tx == tx_wrap { wrap_dp_x } else { dp_x },
                if ty == ty_wrap { wrap_dp_y } else { dp_y },
                if tz == tz_wrap { wrap_dp_z } else { dp_z },
            )
        } else {
            (dp_x, dp_y, dp_z)
        };
        p = p.wrapping_add_signed(
            (if hx { ddx } else { 0 }) + (if hy { ddy } else { 0 }) + (if hz { ddz } else { 0 }),
        );
        if NO_STOP {
            tx = if hx { nx } else { tx };
            ty = if hy { ny } else { ty };
            tz = if hz { nz } else { tz };
        } else {
            tx = if !hx { tx } else if nx == tx_stop { INF_Q } else { nx };
            ty = if !hy { ty } else if ny == ty_stop { INF_Q } else { ny };
            tz = if !hz { tz } else if nz == tz_stop { INF_Q } else { nz };
        }
    }
    if !stop_before_end {
        mask[(p_end >> 6) & wi_mask] |= 1u64 << (p_end & 63);
    }
}

// Branchless 1.58 fixed-point 3D DDA with t_stop elimination on 99.99% of rays.
#[allow(clippy::too_many_arguments)]
#[inline(always)]
pub(super) fn trace_ray_fast(
    mask: &mut [u64],
    sx: usize,
    sy: usize,
    sz: usize,
    plane: usize,
    x0: i32,
    y0: i32,
    z0: i32,
    start_px: usize,
    start_py: usize,
    start_pz: usize,
    start_p: usize,
    frac_pos_x: f64,
    frac_neg_x: f64,
    frac_pos_y: f64,
    frac_neg_y: f64,
    frac_pos_z: f64,
    frac_neg_z: f64,
    x1: i32,
    y1: i32,
    z1: i32,
    p_end: usize,
    dgx: f64,
    dgy: f64,
    dgz: f64,
    stop_before_end: bool,
) {
    let rem_x = (x1 - x0).abs();
    let rem_y = (y1 - y0).abs();
    let rem_z = (z1 - z0).abs();
    let max_steps = rem_x + rem_y + rem_z;
    if max_steps == 0 {
        return;
    }

    let step_x = if dgx > 0.0 { 1 } else if dgx < 0.0 { -1 } else { 0 };
    let step_y = if dgy > 0.0 { 1 } else if dgy < 0.0 { -1 } else { 0 };
    let step_z = if dgz > 0.0 { 1 } else if dgz < 0.0 { -1 } else { 0 };

    let (t_delta_x, t_max_x) = dda_axis_f64(rem_x, step_x, dgx, frac_pos_x, frac_neg_x);
    let (t_delta_y, t_max_y) = dda_axis_f64(rem_y, step_y, dgy, frac_pos_y, frac_neg_y);
    let (t_delta_z, t_max_z) = dda_axis_f64(rem_z, step_z, dgz, frac_pos_z, frac_neg_z);

    let dp_x = step_x as isize;
    let dp_y = (step_y as isize) * (sx as isize);
    let dp_z = (step_z as isize) * (plane as isize);
    let mut p = start_p;

    let axis_wraps = |step: i32, start: usize, rem: i32, dim: usize| {
        if step > 0 {
            start + (rem as usize) >= dim
        } else if step < 0 {
            start < (rem as usize)
        } else {
            false
        }
    };
    let wrap_x = axis_wraps(step_x, start_px, rem_x, sx);
    let wrap_y = axis_wraps(step_y, start_py, rem_y, sy);
    let wrap_z = axis_wraps(step_z, start_pz, rem_z, sz);

    let axis_q_ok = |rem: i32, delta: i32, step: i32, tmax: f64, tdelta: f64| {
        rem == 0
            || (delta.signum() == step
                && (0.0..=2.0).contains(&tmax)
                && (rem == 1 || tdelta <= 2.0))
    };
    if axis_q_ok(rem_x, x1 - x0, step_x, t_max_x, t_delta_x)
        && axis_q_ok(rem_y, y1 - y0, step_y, t_max_y, t_delta_y)
        && axis_q_ok(rem_z, z1 - z0, step_z, t_max_z, t_delta_z)
    {
        let (tx, tdx, tx_stop) = dda_axis_q58(rem_x, t_max_x, t_delta_x);
        let (ty, tdy, ty_stop) = dda_axis_q58(rem_y, t_max_y, t_delta_y);
        let (tz, tdz, tz_stop) = dda_axis_q58(rem_z, t_max_z, t_delta_z);

        // When every axis's exit crossing strictly exceeds every axis's last entry crossing
        // by > EPS_Q, no finished axis can fire before `p == p_end`, eliminating t_stop checks.
        let t_enter_max = (if rem_x > 0 { tx_stop - tdx } else { 0 })
            .max(if rem_y > 0 { ty_stop - tdy } else { 0 })
            .max(if rem_z > 0 { tz_stop - tdz } else { 0 });
        let no_stop = tx_stop.min(ty_stop).min(tz_stop) > t_enter_max + EPS_Q;
        let any_wrap = wrap_x || wrap_y || wrap_z;

        let (tx_wrap, wrap_dp_x) = dda_axis_wrap(wrap_x, step_x, start_px, sx, 1, tx, tdx, dp_x);
        let (ty_wrap, wrap_dp_y) = dda_axis_wrap(wrap_y, step_y, start_py, sy, sx, ty, tdy, dp_y);
        let (tz_wrap, wrap_dp_z) =
            dda_axis_wrap(wrap_z, step_z, start_pz, sz, plane, tz, tdz, dp_z);

        match (any_wrap, no_stop) {
            (false, true) => trace_q58_loop::<false, true>(
                mask, p, p_end, tx, ty, tz, tdx, tdy, tdz, tx_stop, ty_stop, tz_stop, dp_x, dp_y,
                dp_z, tx_wrap, ty_wrap, tz_wrap, wrap_dp_x, wrap_dp_y, wrap_dp_z, stop_before_end,
            ),
            (false, false) => trace_q58_loop::<false, false>(
                mask, p, p_end, tx, ty, tz, tdx, tdy, tdz, tx_stop, ty_stop, tz_stop, dp_x, dp_y,
                dp_z, tx_wrap, ty_wrap, tz_wrap, wrap_dp_x, wrap_dp_y, wrap_dp_z, stop_before_end,
            ),
            (true, true) => trace_q58_loop::<true, true>(
                mask, p, p_end, tx, ty, tz, tdx, tdy, tdz, tx_stop, ty_stop, tz_stop, dp_x, dp_y,
                dp_z, tx_wrap, ty_wrap, tz_wrap, wrap_dp_x, wrap_dp_y, wrap_dp_z, stop_before_end,
            ),
            (true, false) => trace_q58_loop::<true, false>(
                mask, p, p_end, tx, ty, tz, tdx, tdy, tdz, tx_stop, ty_stop, tz_stop, dp_x, dp_y,
                dp_z, tx_wrap, ty_wrap, tz_wrap, wrap_dp_x, wrap_dp_y, wrap_dp_z, stop_before_end,
            ),
        }
        return;
    }

    // Rare degenerate f64 fallback (e.g., sub-voxel boundary rounding).
    const EPS: f64 = 4.0 * f64::EPSILON;
    let mut rx_rem = rem_x;
    let mut ry_rem = rem_y;
    let mut rz_rem = rem_z;
    let mut ftx = t_max_x;
    let mut fty = t_max_y;
    let mut ftz = t_max_z;
    let mut px = start_px;
    let mut py = start_py;
    let mut pz = start_pz;
    for _ in 0..max_steps {
        if p == p_end {
            break;
        }
        mask[p >> 6] |= 1u64 << (p & 63);
        let crossing = ftx.min(fty).min(ftz);
        if !crossing.is_finite() {
            break;
        }
        let thresh = crossing + EPS * crossing.max(1.0);
        if rx_rem > 0 && step_x != 0 && ftx <= thresh {
            if step_x > 0 {
                if px + 1 == sx { px = 0; p -= sx - 1; } else { px += 1; p += 1; }
            } else if px == 0 { px = sx - 1; p += sx - 1; } else { px -= 1; p -= 1; }
            rx_rem -= 1;
            ftx = if rx_rem == 0 { f64::INFINITY } else { ftx + t_delta_x };
        }
        if ry_rem > 0 && step_y != 0 && fty <= thresh {
            if step_y > 0 {
                if py + 1 == sy { py = 0; p -= plane - sx; } else { py += 1; p += sx; }
            } else if py == 0 { py = sy - 1; p += plane - sx; } else { py -= 1; p -= sx; }
            ry_rem -= 1;
            fty = if ry_rem == 0 { f64::INFINITY } else { fty + t_delta_y };
        }
        if rz_rem > 0 && step_z != 0 && ftz <= thresh {
            if step_z > 0 {
                if pz + 1 == sz { pz = 0; p -= (sz - 1) * plane; } else { pz += 1; p += plane; }
            } else if pz == 0 { pz = sz - 1; p += (sz - 1) * plane; } else { pz -= 1; p -= plane; }
            rz_rem -= 1;
            ftz = if rz_rem == 0 { f64::INFINITY } else { ftz + t_delta_z };
        }
    }
    if !stop_before_end {
        mask[p_end >> 6] |= 1u64 << (p_end & 63);
    }
}

// Compact dense clearing rays to one nearest endpoint per 2x2x2 coarse voxel bucket
// (10 cm at 5 cm grid) so front stair treads/edges are never pierced by a farther riser hit.
#[allow(clippy::too_many_arguments)]
pub(super) fn dedup_rays_by_coarse_bucket(
    ox: f64,
    oy: f64,
    oz: f64,
    src: &[RayTarget],
    slots: &mut Vec<u64>,
    gen: &mut u16,
    out: &mut Vec<RayTarget>,
    out_dists: &mut Vec<f32>,
) {
    out.clear();
    out_dists.clear();
    if src.is_empty() {
        return;
    }
    let needed = (src.len().saturating_mul(10) / 7 + 1)
        .next_power_of_two()
        .max(4096);
    if slots.len() < needed {
        slots.resize(needed, 0);
    }
    *gen = gen.wrapping_add(1);
    if *gen == 0 {
        slots.fill(0);
        *gen = 1;
    }
    let mask = slots.len() - 1;
    let gen_hi = (*gen as u64) << 48;
    const GEN_KEY_MASK: u64 = !((1u64 << 18) - 1);
    const IDX_MASK: u64 = (1u64 << 18) - 1;
    for &t in src {
        let bx = ((t.lx as u32) >> 1) as u64;
        let by = ((t.ly as u32) >> 1) as u64;
        let bz = ((t.lz as u32) >> 1) as u64;
        let key30 = (bz << 20) | (by << 10) | bx;
        let gen_key = gen_hi | (key30 << 18);
        let dx = t.ex - ox;
        let dy = t.ey - oy;
        let dz = t.ez - oz;
        let dist_sq = (dx * dx + dy * dy + dz * dz) as f32;
        let h = (key30 as u32).wrapping_mul(0x9e37_79b1);
        let mut idx = ((h ^ (h >> 16)) as usize) & mask;
        loop {
            let sv = slots[idx];
            if (sv >> 48) != (*gen as u64) {
                let out_idx = out.len() as u64;
                slots[idx] = gen_key | out_idx;
                out.push(t);
                out_dists.push(dist_sq);
                break;
            }
            if (sv & GEN_KEY_MASK) == gen_key {
                let oi = (sv & IDX_MASK) as usize;
                if dist_sq < out_dists[oi] {
                    out_dists[oi] = dist_sq;
                    out[oi] = t;
                }
                break;
            }
            idx = (idx + 1) & mask;
        }
    }
}

// Pull back near-horizontal grazing ray endpoints (|elevation| < 15 deg) by 1.5 voxels so
// shallow floor/stair-tread rays do not carve out the surface right in front of the hit point.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
pub(super) fn pullback_grazing_ray(
    ox: f64,
    oy: f64,
    oz: f64,
    target: &RayTarget,
    res: f64,
    orig_x: i32,
    orig_y: i32,
    orig_z: i32,
    sx: usize,
    sy: usize,
    sz: usize,
    rx: usize,
    ry: usize,
    rz: usize,
    plane: usize,
) -> (i32, i32, i32, usize, f64, f64, f64) {
    const GRAZING_MAX_SIN_SQ: f64 = 0.258_819_045_102_520_74 * 0.258_819_045_102_520_74; // sin(15 deg)^2
    let dx = target.ex - ox;
    let dy = target.ey - oy;
    let dz = target.ez - oz;
    let dist_sq = dx * dx + dy * dy + dz * dz;
    let min_dist = if dz.abs() <= 1e-6 { 1.5 } else { 2.5 * res };
    if dist_sq > min_dist * min_dist && dz * dz < GRAZING_MAX_SIN_SQ * dist_sq {
        let dist = dist_sq.sqrt();
        // Pull back 1.5 voxels only on downward floor/tread-grazing rays; level/upward rays
        // use 0.5 voxel pullback so low noise glints right in front of walls still clear.
        let pull_cells = if dz < -0.02 { 1.5 } else { 0.5 };
        let pull = (pull_cells * res).min(0.35 * dist);
        let scale = (dist - pull) / dist;
        let ex = ox + dx * scale;
        let ey = oy + dy * scale;
        let ez = oz + dz * scale;
        let lx = (cell_floor(ex, res) - orig_x).clamp(0, sx as i32 - 1);
        let ly = (cell_floor(ey, res) - orig_y).clamp(0, sy as i32 - 1);
        let lz = (cell_floor(ez, res) - orig_z).clamp(0, sz as i32 - 1);
        let p = wrap_add(rz, lz as usize, sz) * plane
            + wrap_add(ry, ly as usize, sy) * sx
            + wrap_add(rx, lx as usize, sx);
        return (lx, ly, lz, p, ex, ey, ez);
    }
    (target.lx, target.ly, target.lz, target.p as usize, target.ex, target.ey, target.ez)
}

#[allow(clippy::too_many_arguments)]
pub(super) fn trace_rays_batches(
    worker_masks: &mut Vec<Vec<u64>>,
    mask_len: usize,
    n_words: usize,
    z_dirty: &mut [u64],
    sx: usize,
    sy: usize,
    sz: usize,
    rx: usize,
    ry: usize,
    rz: usize,
    plane: usize,
    orig_x: i32,
    orig_y: i32,
    orig_z: i32,
    x0: i32,
    y0: i32,
    z0: i32,
    start_px: usize,
    start_py: usize,
    start_pz: usize,
    start_p: usize,
    ox: f64,
    oy: f64,
    oz: f64,
    res: f64,
    inv_res: f64,
    frac_pos_x: f64,
    frac_neg_x: f64,
    frac_pos_y: f64,
    frac_neg_y: f64,
    frac_pos_z: f64,
    frac_neg_z: f64,
    near_targets: &[RayTarget],
    far_targets: &[RayTarget],
    pullback_grazing: bool,
) {
    let near_len = near_targets.len();
    let total = near_len + far_targets.len();
    if total == 0 {
        return;
    }

    let threads = worker_pool::worker_threads();
    let ray_threads = if mask_len > 16_384 {
        threads.min(4)
    } else {
        threads
    };
    let n_lanes = ray_threads.min(total / 512).max(2).min(ray_threads);
    if total >= 512 && n_lanes > 1 {
        while worker_masks.len() < n_lanes {
            worker_masks.push(vec![0u64; mask_len]);
        }
        let lanes = &mut worker_masks[..n_lanes];
        let min_lz_atom = AtomicI32::new(z0);
        let max_lz_atom = AtomicI32::new(z0);
        let next_ray = AtomicUsize::new(0);
        const RAY_CHUNK: usize = 64;

        // Each worker steals 64-ray batches into its own private L2-hot bitmask (zero atomics
        // inside DDA, zero cache-line bouncing, balanced across near/wall/far ray lengths).
        worker_pool::parallel_for_lanes(lanes, |_, _, lane_mask| {
            let mut local_min = z0;
            let mut local_max = z0;
            let buf = lane_mask.as_mut_slice();
            loop {
                let start = next_ray.fetch_add(RAY_CHUNK, Ordering::Relaxed);
                if start >= total {
                    break;
                }
                let end = (start + RAY_CHUNK).min(total);
                for idx in start..end {
                    let (target, stop_before_end) = if idx < near_len {
                        (&near_targets[idx], true)
                    } else {
                        (&far_targets[idx - near_len], false)
                    };
                    let (lx, ly, lz, p_end, ex, ey, ez) = if stop_before_end && pullback_grazing {
                        pullback_grazing_ray(
                            ox, oy, oz, target, res, orig_x, orig_y, orig_z, sx, sy, sz, rx, ry,
                            rz, plane,
                        )
                    } else {
                        (target.lx, target.ly, target.lz, target.p as usize, target.ex, target.ey, target.ez)
                    };
                    local_min = local_min.min(lz);
                    local_max = local_max.max(lz);
                    trace_ray_fast(
                        buf,
                        sx,
                        sy,
                        sz,
                        plane,
                        x0,
                        y0,
                        z0,
                        start_px,
                        start_py,
                        start_pz,
                        start_p,
                        frac_pos_x,
                        frac_neg_x,
                        frac_pos_y,
                        frac_neg_y,
                        frac_pos_z,
                        frac_neg_z,
                        lx,
                        ly,
                        lz,
                        p_end,
                        (ex - ox) * inv_res,
                        (ey - oy) * inv_res,
                        (ez - oz) * inv_res,
                        stop_before_end,
                    );
                }
            }
            min_lz_atom.fetch_min(local_min, Ordering::Relaxed);
            max_lz_atom.fetch_max(local_max, Ordering::Relaxed);
        });

        let min_lz = min_lz_atom.load(Ordering::Relaxed);
        let max_lz = max_lz_atom.load(Ordering::Relaxed);
        for lz in (min_lz as usize)..=(max_lz as usize) {
            set_bit(z_dirty, wrap_add(rz, lz, sz));
        }

        // Merge lanes 1..threads into lane 0 and clear lanes 1..threads in one parallel pass.
        if (plane & 63) == 0 {
            if let Some((pz0, pz1)) = active_bit_span(z_dirty, sz) {
                worker_pool::parallel_merge_clear_lanes(lanes, plane >> 6, pz0, pz1, z_dirty);
            }
        } else {
            let (first, rest) = lanes.split_at_mut(1);
            let primary = &mut first[0];
            for other in rest.iter_mut() {
                let mut prev = 0usize;
                for pz in 0..sz {
                    if !test_bit(z_dirty, pz) {
                        continue;
                    }
                    let wi0 = ((pz * plane) >> 6).max(prev);
                    let wi1 = (((pz + 1) * plane + 63) >> 6).min(n_words);
                    prev = wi1;
                    for wi in wi0..wi1 {
                        primary[wi] |= other[wi];
                        other[wi] = 0;
                    }
                }
            }
        }
        return;
    }

    let mask = worker_masks[0].as_mut_slice();
    let mut min_lz = z0;
    let mut max_lz = z0;
    for &(targets, stop_before_end) in &[(near_targets, true), (far_targets, false)] {
        for target in targets {
            let (lx, ly, lz, p_end, ex, ey, ez) = if stop_before_end && pullback_grazing {
                pullback_grazing_ray(
                    ox, oy, oz, target, res, orig_x, orig_y, orig_z, sx, sy, sz, rx, ry, rz, plane,
                )
            } else {
                (target.lx, target.ly, target.lz, target.p as usize, target.ex, target.ey, target.ez)
            };
            min_lz = min_lz.min(lz);
            max_lz = max_lz.max(lz);
            trace_ray_fast(
                mask,
                sx,
                sy,
                sz,
                plane,
                x0,
                y0,
                z0,
                start_px,
                start_py,
                start_pz,
                start_p,
                frac_pos_x,
                frac_neg_x,
                frac_pos_y,
                frac_neg_y,
                frac_pos_z,
                frac_neg_z,
                lx,
                ly,
                lz,
                p_end,
                (ex - ox) * inv_res,
                (ey - oy) * inv_res,
                (ez - oz) * inv_res,
                stop_before_end,
            );
        }
    }
    for lz in (min_lz as usize)..=(max_lz as usize) {
        set_bit(z_dirty, wrap_add(rz, lz, sz));
    }
}
