//! Fixed-point Q58 3D DDA raycasting and coarse-bucket ray deduplication.

use std::sync::atomic::{AtomicI32, AtomicUsize, Ordering};

use super::*;

pub(super) const EPS_Q: i64 = 256; // 4 * f64::EPSILON * 2^58
pub(super) const INF_Q: i64 = 1i64 << 62;

pub(super) struct RayCtx {
    pub(super) sx: usize,
    pub(super) sy: usize,
    pub(super) sz: usize,
    pub(super) rx: usize,
    pub(super) ry: usize,
    pub(super) rz: usize,
    pub(super) plane: usize,
    pub(super) orig_x: i32,
    pub(super) orig_y: i32,
    pub(super) orig_z: i32,
    pub(super) x0: i32,
    pub(super) y0: i32,
    pub(super) z0: i32,
    pub(super) start_px: usize,
    pub(super) start_py: usize,
    pub(super) start_pz: usize,
    pub(super) start_p: usize,
    pub(super) ox: f64,
    pub(super) oy: f64,
    pub(super) oz: f64,
    pub(super) res: f64,
    pub(super) inv_res: f64,
    pub(super) frac_pos_x: f64,
    pub(super) frac_neg_x: f64,
    pub(super) frac_pos_y: f64,
    pub(super) frac_neg_y: f64,
    pub(super) frac_pos_z: f64,
    pub(super) frac_neg_z: f64,
}

#[inline(always)]
fn dda_axis_f64(rem: i32, step: i32, dg: f64, frac_pos: f64, frac_neg: f64) -> (f64, f64) {
    if rem > 0 && step != 0 {
        let inv = 1.0 / dg.abs();
        (inv, (if step > 0 { frac_pos } else { frac_neg }) * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    }
}

#[inline(always)]
fn dda_axis_q58(rem: i32, t_max: f64, t_delta: f64) -> (i64, i64, i64) {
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
fn dda_axis_wrap(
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
        (t0 + steps * td, if step > 0 { -span } else { span })
    } else {
        (INF_Q, dp)
    }
}

#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn trace_ray_fast(
    mask: &mut [u64],
    ctx: &RayCtx,
    x1: i32,
    y1: i32,
    z1: i32,
    p_end: usize,
    dgx: f64,
    dgy: f64,
    dgz: f64,
    stop_before_end: bool,
) {
    let rem_x = (x1 - ctx.x0).abs();
    let rem_y = (y1 - ctx.y0).abs();
    let rem_z = (z1 - ctx.z0).abs();
    let max_steps = rem_x + rem_y + rem_z;
    if max_steps == 0 {
        return;
    }

    let step_x = if dgx > 0.0 { 1 } else if dgx < 0.0 { -1 } else { 0 };
    let step_y = if dgy > 0.0 { 1 } else if dgy < 0.0 { -1 } else { 0 };
    let step_z = if dgz > 0.0 { 1 } else if dgz < 0.0 { -1 } else { 0 };

    let (t_delta_x, t_max_x) = dda_axis_f64(rem_x, step_x, dgx, ctx.frac_pos_x, ctx.frac_neg_x);
    let (t_delta_y, t_max_y) = dda_axis_f64(rem_y, step_y, dgy, ctx.frac_pos_y, ctx.frac_neg_y);
    let (t_delta_z, t_max_z) = dda_axis_f64(rem_z, step_z, dgz, ctx.frac_pos_z, ctx.frac_neg_z);

    let dp_x = step_x as isize;
    let dp_y = (step_y as isize) * (ctx.sx as isize);
    let dp_z = (step_z as isize) * (ctx.plane as isize);
    let mut p = ctx.start_p;

    let axis_wraps = |step: i32, start: usize, rem: i32, dim: usize| {
        (step > 0 && start + (rem as usize) >= dim) || (step < 0 && start < (rem as usize))
    };
    let wrap_x = axis_wraps(step_x, ctx.start_px, rem_x, ctx.sx);
    let wrap_y = axis_wraps(step_y, ctx.start_py, rem_y, ctx.sy);
    let wrap_z = axis_wraps(step_z, ctx.start_pz, rem_z, ctx.sz);

    let axis_q_ok = |rem: i32, delta: i32, step: i32, tmax: f64, tdelta: f64| {
        rem == 0
            || (delta.signum() == step
                && (0.0..=2.0).contains(&tmax)
                && (rem == 1 || tdelta <= 2.0))
    };
    if axis_q_ok(rem_x, x1 - ctx.x0, step_x, t_max_x, t_delta_x)
        && axis_q_ok(rem_y, y1 - ctx.y0, step_y, t_max_y, t_delta_y)
        && axis_q_ok(rem_z, z1 - ctx.z0, step_z, t_max_z, t_delta_z)
    {
        let (mut tx, tdx, tx_stop) = dda_axis_q58(rem_x, t_max_x, t_delta_x);
        let (mut ty, tdy, ty_stop) = dda_axis_q58(rem_y, t_max_y, t_delta_y);
        let (mut tz, tdz, tz_stop) = dda_axis_q58(rem_z, t_max_z, t_delta_z);
        let wi_mask = mask.len() - 1;
        let mut cur_wi = (p >> 6) & wi_mask;
        let mut cur_bits = 0u64;
        if !wrap_x && !wrap_y && !wrap_z {
            while p != p_end {
                let wi = (p >> 6) & wi_mask;
                if wi != cur_wi {
                    mask[cur_wi] |= cur_bits;
                    cur_wi = wi;
                    cur_bits = 0;
                }
                cur_bits |= 1u64 << (p & 63);
                let (nx, ny, nz) = (tx + tdx, ty + tdy, tz + tdz);
                let nx_c = if nx == tx_stop { INF_Q } else { nx };
                let ny_c = if ny == ty_stop { INF_Q } else { ny };
                let nz_c = if nz == tz_stop { INF_Q } else { nz };
                let thresh = tx.min(ty).min(tz) + EPS_Q;
                let (hx, hy, hz) = (tx <= thresh, ty <= thresh, tz <= thresh);
                p = p.wrapping_add_signed(
                    (if hx { dp_x } else { 0 })
                        + (if hy { dp_y } else { 0 })
                        + (if hz { dp_z } else { 0 }),
                );
                tx = if hx { nx_c } else { tx };
                ty = if hy { ny_c } else { ty };
                tz = if hz { nz_c } else { tz };
            }
        } else {
            let (tx_wrap, wrap_dp_x) = dda_axis_wrap(wrap_x, step_x, ctx.start_px, ctx.sx, 1, tx, tdx, dp_x);
            let (ty_wrap, wrap_dp_y) = dda_axis_wrap(wrap_y, step_y, ctx.start_py, ctx.sy, ctx.sx, ty, tdy, dp_y);
            let (tz_wrap, wrap_dp_z) = dda_axis_wrap(wrap_z, step_z, ctx.start_pz, ctx.sz, ctx.plane, tz, tdz, dp_z);
            while p != p_end {
                let wi = (p >> 6) & wi_mask;
                if wi != cur_wi {
                    mask[cur_wi] |= cur_bits;
                    cur_wi = wi;
                    cur_bits = 0;
                }
                cur_bits |= 1u64 << (p & 63);
                let (nx, ny, nz) = (tx + tdx, ty + tdy, tz + tdz);
                let nx_c = if nx == tx_stop { INF_Q } else { nx };
                let ny_c = if ny == ty_stop { INF_Q } else { ny };
                let nz_c = if nz == tz_stop { INF_Q } else { nz };
                let thresh = tx.min(ty).min(tz) + EPS_Q;
                let (hx, hy, hz) = (tx <= thresh, ty <= thresh, tz <= thresh);
                let ddx = if tx == tx_wrap { wrap_dp_x } else { dp_x };
                let ddy = if ty == ty_wrap { wrap_dp_y } else { dp_y };
                let ddz = if tz == tz_wrap { wrap_dp_z } else { dp_z };
                p = p.wrapping_add_signed(
                    (if hx { ddx } else { 0 })
                        + (if hy { ddy } else { 0 })
                        + (if hz { ddz } else { 0 }),
                );
                tx = if hx { nx_c } else { tx };
                ty = if hy { ny_c } else { ty };
                tz = if hz { nz_c } else { tz };
            }
        }
        if !stop_before_end {
            let wi = (p_end >> 6) & wi_mask;
            if wi != cur_wi {
                mask[cur_wi] |= cur_bits;
                cur_wi = wi;
                cur_bits = 0;
            }
            cur_bits |= 1u64 << (p_end & 63);
        }
        if cur_bits != 0 {
            mask[cur_wi] |= cur_bits;
        }
        return;
    }

    // Degenerate f64 fallback (e.g. sub-voxel boundary rounding).
    const EPS: f64 = 4.0 * f64::EPSILON;
    let (mut rx_rem, mut ry_rem, mut rz_rem) = (rem_x, rem_y, rem_z);
    let (mut ftx, mut fty, mut ftz) = (t_max_x, t_max_y, t_max_z);
    let (mut px, mut py, mut pz) = (ctx.start_px, ctx.start_py, ctx.start_pz);
    let (sx, sy, sz, plane) = (ctx.sx, ctx.sy, ctx.sz, ctx.plane);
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

// Compact dense clearing rays to one nearest endpoint per 2x2x2 coarse voxel bucket.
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
    let needed = (src.len().saturating_mul(10) / 7 + 1).next_power_of_two().max(4096);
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
        let key30 = ((((t.lz as u32) >> 1) as u64) << 20)
            | ((((t.ly as u32) >> 1) as u64) << 10)
            | (((t.lx as u32) >> 1) as u64);
        let gen_key = gen_hi | (key30 << 18);
        let (dx, dy, dz) = (t.ex - ox, t.ey - oy, t.ez - oz);
        let dist_sq = (dx * dx + dy * dy + dz * dz) as f32;
        let h = (key30 as u32).wrapping_mul(0x9e37_79b1);
        let mut idx = ((h ^ (h >> 16)) as usize) & mask;
        loop {
            let sv = slots[idx];
            if (sv >> 48) != (*gen as u64) {
                slots[idx] = gen_key | (out.len() as u64);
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

#[inline(always)]
fn pullback_grazing_ray(ctx: &RayCtx, target: &RayTarget) -> (i32, i32, i32, usize, f64, f64, f64) {
    const GRAZING_MAX_SIN_SQ: f64 = 0.258_819_045_102_520_74 * 0.258_819_045_102_520_74; // sin(15 deg)^2
    let (dx, dy, dz) = (target.ex - ctx.ox, target.ey - ctx.oy, target.ez - ctx.oz);
    let dist_sq = dx * dx + dy * dy + dz * dz;
    let min_dist = if dz.abs() <= 1e-6 { 1.5 } else { 2.5 * ctx.res };
    if dist_sq > min_dist * min_dist && dz * dz < GRAZING_MAX_SIN_SQ * dist_sq {
        let dist = dist_sq.sqrt();
        let pull_cells = if dz < -0.02 { 1.5 } else { 0.5 };
        let scale = (dist - (pull_cells * ctx.res).min(0.35 * dist)) / dist;
        let (ex, ey, ez) = (ctx.ox + dx * scale, ctx.oy + dy * scale, ctx.oz + dz * scale);
        let lx = (cell_floor(ex, ctx.res) - ctx.orig_x).clamp(0, ctx.sx as i32 - 1);
        let ly = (cell_floor(ey, ctx.res) - ctx.orig_y).clamp(0, ctx.sy as i32 - 1);
        let lz = (cell_floor(ez, ctx.res) - ctx.orig_z).clamp(0, ctx.sz as i32 - 1);
        let p = wrap_add(ctx.rz, lz as usize, ctx.sz) * ctx.plane
            + wrap_add(ctx.ry, ly as usize, ctx.sy) * ctx.sx
            + wrap_add(ctx.rx, lx as usize, ctx.sx);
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
    ctx: &RayCtx,
    near_targets: &[RayTarget],
    far_targets: &[RayTarget],
    pullback_grazing: bool,
) {
    let near_len = near_targets.len();
    let total = near_len + far_targets.len();
    if total == 0 {
        return;
    }

    let trace_one = |buf: &mut [u64], idx: usize, local_min: &mut i32, local_max: &mut i32| {
        let (target, stop_before_end) = if idx < near_len {
            (&near_targets[idx], true)
        } else {
            (&far_targets[idx - near_len], false)
        };
        let (lx, ly, lz, p_end, ex, ey, ez) = if stop_before_end && pullback_grazing {
            pullback_grazing_ray(ctx, target)
        } else {
            (target.lx, target.ly, target.lz, target.p as usize, target.ex, target.ey, target.ez)
        };
        *local_min = (*local_min).min(lz);
        *local_max = (*local_max).max(lz);
        trace_ray_fast(
            buf, ctx, lx, ly, lz, p_end,
            (ex - ctx.ox) * ctx.inv_res,
            (ey - ctx.oy) * ctx.inv_res,
            (ez - ctx.oz) * ctx.inv_res,
            stop_before_end,
        );
    };

    let threads = worker_pool::worker_threads();
    let ray_threads = if mask_len > 16_384 { threads.min(4) } else { threads };
    let n_lanes = ray_threads.min(total / 512).max(2).min(ray_threads);
    let (min_lz, max_lz) = if total >= 512 && n_lanes > 1 {
        while worker_masks.len() < n_lanes {
            worker_masks.push(vec![0u64; mask_len]);
        }
        let lanes = &mut worker_masks[..n_lanes];
        let min_lz_atom = AtomicI32::new(ctx.z0);
        let max_lz_atom = AtomicI32::new(ctx.z0);
        let next_ray = AtomicUsize::new(0);
        worker_pool::parallel_for_lanes(lanes, |_, _, lane_mask| {
            let (mut local_min, mut local_max) = (ctx.z0, ctx.z0);
            loop {
                let start = next_ray.fetch_add(64, Ordering::Relaxed);
                if start >= total {
                    break;
                }
                for idx in start..(start + 64).min(total) {
                    trace_one(lane_mask, idx, &mut local_min, &mut local_max);
                }
            }
            min_lz_atom.fetch_min(local_min, Ordering::Relaxed);
            max_lz_atom.fetch_max(local_max, Ordering::Relaxed);
        });
        let lo = min_lz_atom.load(Ordering::Relaxed);
        let hi = max_lz_atom.load(Ordering::Relaxed);
        for lz in (lo as usize)..=(hi as usize) {
            set_bit(z_dirty, wrap_add(ctx.rz, lz, ctx.sz));
        }
        if (ctx.plane & 63) == 0 {
            if let Some((pz0, pz1)) = active_bit_span(z_dirty, ctx.sz) {
                worker_pool::parallel_merge_clear_lanes(lanes, ctx.plane >> 6, pz0, pz1, z_dirty);
            }
        } else {
            let (first, rest) = lanes.split_at_mut(1);
            let primary = &mut first[0];
            for other in rest.iter_mut() {
                for_each_dirty_z_word_range(z_dirty, ctx.sz, ctx.plane, n_words, |_, wi0, wi1| {
                    for wi in wi0..wi1 {
                        primary[wi] |= other[wi];
                        other[wi] = 0;
                    }
                });
            }
        }
        return;
    } else {
        let mask = worker_masks[0].as_mut_slice();
        let (mut lo, mut hi) = (ctx.z0, ctx.z0);
        for idx in 0..total {
            trace_one(mask, idx, &mut lo, &mut hi);
        }
        (lo, hi)
    };
    for lz in (min_lz as usize)..=(max_lz as usize) {
        set_bit(z_dirty, wrap_add(ctx.rz, lz, ctx.sz));
    }
}
