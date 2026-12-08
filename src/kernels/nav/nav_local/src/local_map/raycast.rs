//! 3D Amanatides-Woo DDA raycasting, brick-skip traversal, and persistent worker pool.

use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;

use super::bitops::{any_bit_in_range, read_u64_bits, test_bit, wrap_add};
use super::InflationSpan;

#[derive(Clone, Copy, Debug)]
pub(super) struct RayTarget {
    pub(super) p: u32,
    pub(super) ex: f64,
    pub(super) ey: f64,
    pub(super) ez: f64,
    pub(super) lx: i32,
    pub(super) ly: i32,
    pub(super) lz: i32,
}

#[inline(always)]
pub(super) fn mark_ray_word(mask: &mut [u64], dirty: Option<&mut Vec<u32>>, wi: usize, bits: u64) {
    let prev = mask[wi];
    if (prev & bits) != bits {
        if prev == 0 {
            if let Some(d) = dirty {
                d.push(wi as u32);
            }
        }
        mask[wi] = prev | bits;
    }
}

#[allow(clippy::too_many_arguments)]
#[inline]
pub(super) fn trace_ray_mark(
    mask: &mut [u64],
    mut dirty: Option<&mut Vec<u32>>,
    skip_blocks: Option<&[u64]>,
    brick_dims: [usize; 3],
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
    frac_x_pos: f64,
    frac_x_neg: f64,
    frac_y_pos: f64,
    frac_y_neg: f64,
    frac_z_pos: f64,
    frac_z_neg: f64,
    x1: i32,
    y1: i32,
    z1: i32,
    p_end: usize,
    dgx: f64,
    dgy: f64,
    dgz: f64,
    stop_before_end: bool,
) {
    let mut rem_x = (x1 - x0).abs();
    let mut rem_y = (y1 - y0).abs();
    let mut rem_z = (z1 - z0).abs();
    let max_steps = rem_x + rem_y + rem_z;
    if max_steps == 0 {
        return;
    }

    let step_x = if dgx > 0.0 { 1 } else if dgx < 0.0 { -1 } else { 0 };
    let step_y = if dgy > 0.0 { 1 } else if dgy < 0.0 { -1 } else { 0 };
    let step_z = if dgz > 0.0 { 1 } else if dgz < 0.0 { -1 } else { 0 };

    let (t_delta_x, mut t_max_x) = if rem_x > 0 && step_x > 0 {
        let inv = 1.0 / dgx;
        (inv, frac_x_pos * inv)
    } else if rem_x > 0 && step_x < 0 {
        let inv = 1.0 / dgx;
        (-inv, frac_x_neg * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };
    let (t_delta_y, mut t_max_y) = if rem_y > 0 && step_y > 0 {
        let inv = 1.0 / dgy;
        (inv, frac_y_pos * inv)
    } else if rem_y > 0 && step_y < 0 {
        let inv = 1.0 / dgy;
        (-inv, frac_y_neg * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };
    let (t_delta_z, mut t_max_z) = if rem_z > 0 && step_z > 0 {
        let inv = 1.0 / dgz;
        (inv, frac_z_pos * inv)
    } else if rem_z > 0 && step_z < 0 {
        let inv = 1.0 / dgz;
        (-inv, frac_z_neg * inv)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };

    let mut px = start_px;
    let mut py = start_py;
    let mut pz = start_pz;
    let mut p = start_p;

    let no_wrap = (if step_x >= 0 {
        px + (rem_x as usize) < sx
    } else {
        px >= (rem_x as usize)
    }) && (if step_y >= 0 {
        py + (rem_y as usize) < sy
    } else {
        py >= (rem_y as usize)
    }) && (if step_z >= 0 {
        pz + (rem_z as usize) < sz
    } else {
        pz >= (rem_z as usize)
    });

    if no_wrap {
        let dp_x = step_x as isize;
        let dp_y = (step_y as isize) * (sx as isize);
        let dp_z = (step_z as isize) * (plane as isize);
        let mut cur_wi = usize::MAX;
        let mut cur_bits = 0u64;
        if let Some(sb) = skip_blocks {
            let [bx_cnt, by_cnt, bz_cnt] = brick_dims;
            let b_plane = bx_cnt * by_cnt;
            let mut last_bi = usize::MAX;
            for _ in 0..max_steps {
                if p == p_end {
                    break;
                }
                let bx = px >> 3;
                let by = py >> 3;
                let bz = pz >> 2;
                let bi = if bx < bx_cnt && by < by_cnt && bz < bz_cnt {
                    bz * b_plane + by * bx_cnt + bx
                } else {
                    usize::MAX
                };
                let mut skip_mark = false;
                if bi != last_bi {
                    last_bi = bi;
                    if bi != usize::MAX && test_bit(sb, bi) {
                        // All 256 cells in this 8x8x4 brick are saturated L_MIN free and not
                        // adjacent to any stale cell needing ghost evidence: skip mask writes
                        // and jump in closed-form f64 to the last voxel before the exit face.
                        skip_mark = true;
                        let kx = if rem_x > 0 {
                            (if step_x > 0 { 8 - (px & 7) } else { (px & 7) + 1 })
                                .min(rem_x as usize)
                        } else {
                            0
                        };
                        let ky = if rem_y > 0 {
                            (if step_y > 0 { 8 - (py & 7) } else { (py & 7) + 1 })
                                .min(rem_y as usize)
                        } else {
                            0
                        };
                        let kz = if rem_z > 0 {
                            (if step_z > 0 { 4 - (pz & 3) } else { (pz & 3) + 1 })
                                .min(rem_z as usize)
                        } else {
                            0
                        };
                        let tx_e = if kx > 0 {
                            t_max_x + ((kx - 1) as f64) * t_delta_x
                        } else {
                            f64::INFINITY
                        };
                        let ty_e = if ky > 0 {
                            t_max_y + ((ky - 1) as f64) * t_delta_y
                        } else {
                            f64::INFINITY
                        };
                        let tz_e = if kz > 0 {
                            t_max_z + ((kz - 1) as f64) * t_delta_z
                        } else {
                            f64::INFINITY
                        };
                        let t_exit = tx_e.min(ty_e).min(tz_e);
                        if t_exit.is_finite() {
                            let t_safe = t_exit - (64.0 * f64::EPSILON) * t_exit.max(1.0);
                            let nx = if kx > 1 && t_max_x < t_safe {
                                (((t_safe - t_max_x) / t_delta_x).floor() + 1.0)
                                    .min((kx - 1) as f64) as usize
                            } else {
                                0
                            };
                            let ny = if ky > 1 && t_max_y < t_safe {
                                (((t_safe - t_max_y) / t_delta_y).floor() + 1.0)
                                    .min((ky - 1) as f64) as usize
                            } else {
                                0
                            };
                            let nz = if kz > 1 && t_max_z < t_safe {
                                (((t_safe - t_max_z) / t_delta_z).floor() + 1.0)
                                    .min((kz - 1) as f64) as usize
                            } else {
                                0
                            };
                            if nx > 0 {
                                px = px.wrapping_add_signed((step_x as isize) * (nx as isize));
                                p = p.wrapping_add_signed(dp_x * (nx as isize));
                                rem_x -= nx as i32;
                                t_max_x += (nx as f64) * t_delta_x;
                            }
                            if ny > 0 {
                                py = py.wrapping_add_signed((step_y as isize) * (ny as isize));
                                p = p.wrapping_add_signed(dp_y * (ny as isize));
                                rem_y -= ny as i32;
                                t_max_y += (ny as f64) * t_delta_y;
                            }
                            if nz > 0 {
                                pz = pz.wrapping_add_signed((step_z as isize) * (nz as isize));
                                p = p.wrapping_add_signed(dp_z * (nz as isize));
                                rem_z -= nz as i32;
                                t_max_z += (nz as f64) * t_delta_z;
                            }
                        }
                    }
                } else if bi != usize::MAX && test_bit(sb, bi) {
                    skip_mark = true;
                }
                if !skip_mark {
                    let wi = p >> 6;
                    let m = 1u64 << (p & 63);
                    if wi != cur_wi {
                        if cur_wi != usize::MAX {
                            mark_ray_word(mask, dirty.as_deref_mut(), cur_wi, cur_bits);
                        }
                        cur_wi = wi;
                        cur_bits = m;
                    } else {
                        cur_bits |= m;
                    }
                }
                let c_xy = if t_max_x < t_max_y { t_max_x } else { t_max_y };
                let crossing = if c_xy < t_max_z { c_xy } else { t_max_z };
                let scale = if crossing > 1.0 { crossing } else { 1.0 };
                let thresh = crossing + (4.0 * f64::EPSILON) * scale;
                if t_max_x <= thresh {
                    px = px.wrapping_add_signed(step_x as isize);
                    p = p.wrapping_add_signed(dp_x);
                    rem_x -= 1;
                    t_max_x = if rem_x == 0 {
                        f64::INFINITY
                    } else {
                        t_max_x + t_delta_x
                    };
                }
                if t_max_y <= thresh {
                    py = py.wrapping_add_signed(step_y as isize);
                    p = p.wrapping_add_signed(dp_y);
                    rem_y -= 1;
                    t_max_y = if rem_y == 0 {
                        f64::INFINITY
                    } else {
                        t_max_y + t_delta_y
                    };
                }
                if t_max_z <= thresh {
                    pz = pz.wrapping_add_signed(step_z as isize);
                    p = p.wrapping_add_signed(dp_z);
                    rem_z -= 1;
                    t_max_z = if rem_z == 0 {
                        f64::INFINITY
                    } else {
                        t_max_z + t_delta_z
                    };
                }
            }
        } else {
            for _ in 0..max_steps {
                if p == p_end {
                    break;
                }
                let wi = p >> 6;
                let m = 1u64 << (p & 63);
                if wi != cur_wi {
                    if cur_wi != usize::MAX {
                        mark_ray_word(mask, dirty.as_deref_mut(), cur_wi, cur_bits);
                    }
                    cur_wi = wi;
                    cur_bits = m;
                } else {
                    cur_bits |= m;
                }
                let c_xy = if t_max_x < t_max_y { t_max_x } else { t_max_y };
                let crossing = if c_xy < t_max_z { c_xy } else { t_max_z };
                let scale = if crossing > 1.0 { crossing } else { 1.0 };
                let thresh = crossing + (4.0 * f64::EPSILON) * scale;
                if t_max_x <= thresh {
                    p = p.wrapping_add_signed(dp_x);
                    rem_x -= 1;
                    t_max_x = if rem_x == 0 {
                        f64::INFINITY
                    } else {
                        t_max_x + t_delta_x
                    };
                }
                if t_max_y <= thresh {
                    p = p.wrapping_add_signed(dp_y);
                    rem_y -= 1;
                    t_max_y = if rem_y == 0 {
                        f64::INFINITY
                    } else {
                        t_max_y + t_delta_y
                    };
                }
                if t_max_z <= thresh {
                    p = p.wrapping_add_signed(dp_z);
                    rem_z -= 1;
                    t_max_z = if rem_z == 0 {
                        f64::INFINITY
                    } else {
                        t_max_z + t_delta_z
                    };
                }
            }
        }
        if cur_wi != usize::MAX {
            mark_ray_word(mask, dirty.as_deref_mut(), cur_wi, cur_bits);
        }
        if !stop_before_end {
            mark_ray_word(mask, dirty, p_end >> 6, 1u64 << (p_end & 63));
        }
        return;
    }

    for _ in 0..max_steps {
        if p == p_end {
            break;
        }
        mark_ray_word(mask, dirty.as_deref_mut(), p >> 6, 1u64 << (p & 63));
        let c_xy = if t_max_x < t_max_y { t_max_x } else { t_max_y };
        let crossing = if c_xy < t_max_z { c_xy } else { t_max_z };
        let scale = if crossing > 1.0 { crossing } else { 1.0 };
        let thresh = crossing + (4.0 * f64::EPSILON) * scale;
        if t_max_x <= thresh {
            if step_x > 0 {
                if px + 1 == sx {
                    px = 0;
                    p -= sx - 1;
                } else {
                    px += 1;
                    p += 1;
                }
            } else if px == 0 {
                px = sx - 1;
                p += sx - 1;
            } else {
                px -= 1;
                p -= 1;
            }
            rem_x -= 1;
            t_max_x = if rem_x == 0 {
                f64::INFINITY
            } else {
                t_max_x + t_delta_x
            };
        }
        if t_max_y <= thresh {
            if step_y > 0 {
                if py + 1 == sy {
                    py = 0;
                    p -= plane - sx;
                } else {
                    py += 1;
                    p += sx;
                }
            } else if py == 0 {
                py = sy - 1;
                p += plane - sx;
            } else {
                py -= 1;
                p -= sx;
            }
            rem_y -= 1;
            t_max_y = if rem_y == 0 {
                f64::INFINITY
            } else {
                t_max_y + t_delta_y
            };
        }
        if t_max_z <= thresh {
            if step_z > 0 {
                if pz + 1 == sz {
                    pz = 0;
                    p -= (sz - 1) * plane;
                } else {
                    pz += 1;
                    p += plane;
                }
            } else if pz == 0 {
                pz = sz - 1;
                p += (sz - 1) * plane;
            } else {
                pz -= 1;
                p -= plane;
            }
            rem_z -= 1;
            t_max_z = if rem_z == 0 {
                f64::INFINITY
            } else {
                t_max_z + t_delta_z
            };
        }
    }
    if !stop_before_end {
        mark_ray_word(mask, dirty, p_end >> 6, 1u64 << (p_end & 63));
    }
}

/// Exact safe f64 forward DDA over a slice of ray targets with optional L1-hot 8x8x4 brick skipping.
#[allow(clippy::too_many_arguments)]
pub(super) fn trace_rays_exact(
    mask: &mut [u64],
    mut dirty: Option<&mut Vec<u32>>,
    skip_blocks: Option<&[u64]>,
    brick_dims: [usize; 3],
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
    ox: f64,
    oy: f64,
    oz: f64,
    inv_res: f64,
    frac_x_pos: f64,
    frac_x_neg: f64,
    frac_y_pos: f64,
    frac_y_neg: f64,
    frac_z_pos: f64,
    frac_z_neg: f64,
    targets: &[RayTarget],
    stop_before_end: bool,
) {
    for t in targets {
        let dgx = (t.ex - ox) * inv_res;
        let dgy = (t.ey - oy) * inv_res;
        let dgz = (t.ez - oz) * inv_res;
        trace_ray_mark(
            mask,
            dirty.as_deref_mut(),
            skip_blocks,
            brick_dims,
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
            frac_x_pos,
            frac_x_neg,
            frac_y_pos,
            frac_y_neg,
            frac_z_pos,
            frac_z_neg,
            t.lx,
            t.ly,
            t.lz,
            t.p as usize,
            dgx,
            dgy,
            dgz,
            stop_before_end,
        );
    }
}

pub(super) struct LocalRayBatch {
    targets: Vec<RayTarget>,
    skip_blocks: Vec<u64>,
    use_skip_blocks: bool,
    brick_dims: [usize; 3],
    chunk_size: usize,
    n_words: usize,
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
    ox: f64,
    oy: f64,
    oz: f64,
    inv_res: f64,
    frac_x_pos: f64,
    frac_x_neg: f64,
    frac_y_pos: f64,
    frac_y_neg: f64,
    frac_z_pos: f64,
    frac_z_neg: f64,
    stop_before_end: bool,
}

struct LocalRayWorkerOut {
    mask: Vec<u64>,
    dirty: Vec<u32>,
    inf_planes: Vec<u64>,
    inf_nonempty: Vec<bool>,
    inf_hx: Vec<u64>,
}

pub(super) struct LocalInflateBatch {
    pub(super) occupied_bits: Vec<u64>,
    pub(super) spans: Vec<InflationSpan>,
    pub(super) dirty_oz: Vec<usize>,
    pub(super) chunk_size: usize,
    pub(super) sx: usize,
    pub(super) sy: usize,
    pub(super) sz: usize,
    pub(super) plane: usize,
    pub(super) rx: usize,
    pub(super) ry: usize,
    pub(super) rz: usize,
    pub(super) row_words: usize,
    pub(super) plane_rw: usize,
    pub(super) r_max: usize,
    pub(super) last_word_mask: u64,}

enum LocalPoolJob {
    Rays(Arc<LocalRayBatch>),
    Inflate(Arc<LocalInflateBatch>),
}

impl Clone for LocalPoolJob {
    fn clone(&self) -> Self {
        match self {
            Self::Rays(b) => Self::Rays(Arc::clone(b)),
            Self::Inflate(b) => Self::Inflate(Arc::clone(b)),
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn dilate_z_slice(
    occupied_bits: &[u64],
    spans: &[InflationSpan],
    oz: usize,
    sx: usize,
    sy: usize,
    sz: usize,
    plane: usize,
    rx: usize,
    ry: usize,
    rz: usize,
    row_words: usize,
    r_max: usize,
    last_word_mask: u64,
    xy_plane: &mut [u64],
    inf_hx: &mut Vec<u64>,
) -> bool {
    let p_plane = wrap_add(rz, oz, sz) * plane;
    if !any_bit_in_range(occupied_bits, p_plane, plane) {
        return false;
    }
    xy_plane.fill(0);
    let first_x = sx - rx;
    if row_words <= 4 && r_max <= 16 {
        let mut hx_reg = [[0u64; 4]; 17];
        for ly in 0..sy {
            let py = wrap_add(ry, ly, sy);
            let p_row = p_plane + py * sx;
            let mut r0 = [0u64; 4];
            let mut any = 0u64;
            for rw in 0..row_words {
                let b = rw * 64;
                let take = (sx - b).min(64);
                let wv = if b + take <= first_x {
                    read_u64_bits(occupied_bits, p_row + rx + b, take)
                } else if b >= first_x {
                    read_u64_bits(occupied_bits, p_row + (b - first_x), take)
                } else {
                    let n1 = first_x - b;
                    let n2 = take - n1;
                    read_u64_bits(occupied_bits, p_row + rx + b, n1)
                        | (read_u64_bits(occupied_bits, p_row, n2) << n1)
                };
                r0[rw] = wv;
                any |= wv;
            }
            if any == 0 {
                continue;
            }
            hx_reg[0] = r0;
            for r in 1..=r_max {
                let prev = hx_reg[r - 1];
                let mut cur = [0u64; 4];
                cur[0] = prev[0] | (prev[0] << 1) | (prev[0] >> 1);
                if row_words > 1 {
                    cur[0] |= prev[1] << 63;
                    cur[1] = prev[1] | (prev[1] << 1) | (prev[1] >> 1) | (prev[0] >> 63);
                    if row_words > 2 {
                        cur[1] |= prev[2] << 63;
                        cur[2] = prev[2] | (prev[2] << 1) | (prev[2] >> 1) | (prev[1] >> 63);
                        if row_words > 3 {
                            cur[2] |= prev[3] << 63;
                            cur[3] = prev[3] | (prev[3] << 1) | (prev[3] >> 1) | (prev[2] >> 63);
                        }
                    }
                }
                cur[row_words - 1] &= last_word_mask;
                hx_reg[r] = cur;
            }
            for span in spans {
                let ny = ly as i32 + span.dy;
                if ny < 0 || ny >= sy as i32 {
                    continue;
                }
                let src = hx_reg[span.x_max as usize];
                let dst_off = (ny as usize) * row_words;
                for w in 0..row_words {
                    xy_plane[dst_off + w] |= src[w];
                }
            }
        }
    } else {
        let hx_len = (r_max + 1) * row_words;
        if inf_hx.len() < hx_len {
            inf_hx.resize(hx_len, 0);
        }
        let hx = &mut inf_hx[..hx_len];
        for ly in 0..sy {
            let py = wrap_add(ry, ly, sy);
            let p_row = p_plane + py * sx;
            let mut any = 0u64;
            for rw in 0..row_words {
                let b = rw * 64;
                let take = (sx - b).min(64);
                let wv = if b + take <= first_x {
                    read_u64_bits(occupied_bits, p_row + rx + b, take)
                } else if b >= first_x {
                    read_u64_bits(occupied_bits, p_row + (b - first_x), take)
                } else {
                    let n1 = first_x - b;
                    let n2 = take - n1;
                    read_u64_bits(occupied_bits, p_row + rx + b, n1)
                        | (read_u64_bits(occupied_bits, p_row, n2) << n1)
                };
                hx[rw] = wv;
                any |= wv;
            }
            if any == 0 {
                continue;
            }
            for r in 1..=r_max {
                let prev_off = (r - 1) * row_words;
                let cur_off = r * row_words;
                for w in 0..row_words {
                    let v = hx[prev_off + w];
                    let mut d = v | (v << 1) | (v >> 1);
                    if w > 0 {
                        d |= hx[prev_off + w - 1] >> 63;
                    }
                    if w + 1 < row_words {
                        d |= hx[prev_off + w + 1] << 63;
                    }
                    hx[cur_off + w] = d;
                }
                hx[cur_off + row_words - 1] &= last_word_mask;
            }
            for span in spans {
                let ny = ly as i32 + span.dy;
                if ny < 0 || ny >= sy as i32 {
                    continue;
                }
                let src_off = (span.x_max as usize) * row_words;
                let dst_off = (ny as usize) * row_words;
                for w in 0..row_words {
                    xy_plane[dst_off + w] |= hx[src_off + w];
                }
            }
        }
    }
    true
}

struct LocalRayPoolState {
    gen: u64,
    shutdown: bool,
    active_workers: usize,
    remaining: usize,
    job: Option<LocalPoolJob>,
}

struct LocalRayPoolShared {
    state: Mutex<LocalRayPoolState>,
    cv_work: Condvar,
    cv_done: Condvar,
    outputs: Vec<Mutex<LocalRayWorkerOut>>,
}

/// Persistent lazy worker pool for large-frame parallel ray tracing (`Drop`-joined,
/// zero per-frame OS thread creation, sparse dirty-word merge/clear, zero `Vec` copies).
pub(super) struct LocalRayPool {
    pub(super) num_workers: usize,
    shared: Arc<LocalRayPoolShared>,
    handles: Vec<JoinHandle<()>>,
}

impl LocalRayPool {
    pub(super) fn new(num_workers: usize) -> Self {
        let mut outputs = Vec::with_capacity(num_workers);
        for _ in 0..num_workers {
            outputs.push(Mutex::new(LocalRayWorkerOut {
                mask: Vec::new(),
                dirty: Vec::new(),
                inf_planes: Vec::new(),
                inf_nonempty: Vec::new(),
                inf_hx: Vec::new(),
            }));
        }
        let shared = Arc::new(LocalRayPoolShared {
            state: Mutex::new(LocalRayPoolState {
                gen: 0,
                shutdown: false,
                active_workers: 0,
                remaining: 0,
                job: None,
            }),
            cv_work: Condvar::new(),
            cv_done: Condvar::new(),
            outputs,
        });
        let mut handles = Vec::with_capacity(num_workers);
        for id in 0..num_workers {
            let s = Arc::clone(&shared);
            handles.push(std::thread::spawn(move || {
                let mut seen_gen = 0u64;
                loop {
                    let job = {
                        let mut st = s.state.lock().unwrap();
                        while st.gen == seen_gen && !st.shutdown {
                            st = s.cv_work.wait(st).unwrap();
                        }
                        if st.shutdown {
                            return;
                        }
                        seen_gen = st.gen;
                        if id < st.active_workers {
                            st.job.clone()
                        } else {
                            None
                        }
                    };
                    if let Some(j) = job {
                        match j {
                            LocalPoolJob::Rays(b) => {
                                let start = (id + 1) * b.chunk_size;
                                let end = (start + b.chunk_size).min(b.targets.len());
                                {
                                    let mut out = s.outputs[id].lock().unwrap();
                                    if out.mask.len() < b.n_words {
                                        out.mask.resize(b.n_words, 0);
                                    }
                                    if start < end {
                                        let out_ref = &mut *out;
                                        let sb = b.use_skip_blocks.then_some(b.skip_blocks.as_slice());
                                        trace_rays_exact(
                                            &mut out_ref.mask[..b.n_words],
                                            Some(&mut out_ref.dirty),
                                            sb,
                                            b.brick_dims,
                                            b.sx, b.sy, b.sz, b.plane, b.x0, b.y0, b.z0, b.start_px,
                                            b.start_py, b.start_pz, b.start_p, b.ox, b.oy, b.oz, b.inv_res,
                                            b.frac_x_pos, b.frac_x_neg, b.frac_y_pos, b.frac_y_neg,
                                            b.frac_z_pos, b.frac_z_neg, &b.targets[start..end],
                                            b.stop_before_end,
                                        );
                                    }
                                }
                                drop(b);
                            }
                            LocalPoolJob::Inflate(b) => {
                                let start = (id + 1) * b.chunk_size;
                                let end = (start + b.chunk_size).min(b.dirty_oz.len());
                                {
                                    let mut out = s.outputs[id].lock().unwrap();
                                    let count = end.saturating_sub(start);
                                    let need = count * b.plane_rw;
                                    if out.inf_planes.len() < need {
                                        out.inf_planes.resize(need, 0);
                                    }
                                    out.inf_nonempty.resize(count, false);
                                    if start < end {
                                        let out_ref = &mut *out;
                                        for (slot, &oz) in b.dirty_oz[start..end].iter().enumerate() {
                                            let dst = &mut out_ref.inf_planes
                                                [slot * b.plane_rw..(slot + 1) * b.plane_rw];
                                            out_ref.inf_nonempty[slot] = dilate_z_slice(
                                                &b.occupied_bits,
                                                &b.spans,
                                                oz,
                                                b.sx, b.sy, b.sz, b.plane, b.rx, b.ry, b.rz,
                                                b.row_words, b.r_max, b.last_word_mask,
                                                dst,
                                                &mut out_ref.inf_hx,
                                            );
                                        }
                                    }
                                }
                                drop(b);
                            }
                        }
                        let mut st = s.state.lock().unwrap();
                        st.remaining -= 1;
                        if st.remaining == 0 {
                            st.job = None;
                            s.cv_done.notify_one();
                        }
                    }
                }
            }));
        }
        Self {
            num_workers,
            shared,
            handles,
        }
    }

    fn run(
        &self,
        batch: LocalRayBatch,
        active_workers: usize,
        main_mask: &mut [u64],
    ) -> (Vec<RayTarget>, Vec<u64>) {
        let active = active_workers.min(self.num_workers);
        let arc = Arc::new(batch);
        {
            let mut st = self.shared.state.lock().unwrap();
            st.job = Some(LocalPoolJob::Rays(Arc::clone(&arc)));
            st.active_workers = active;
            st.remaining = active;
            st.gen = st.gen.wrapping_add(1);
            self.shared.cv_work.notify_all();
        }
        let end0 = arc.chunk_size.min(arc.targets.len());
        let sb0 = arc.use_skip_blocks.then_some(arc.skip_blocks.as_slice());
        trace_rays_exact(
            main_mask,
            None,
            sb0,
            arc.brick_dims,
            arc.sx, arc.sy, arc.sz, arc.plane, arc.x0, arc.y0, arc.z0, arc.start_px, arc.start_py,
            arc.start_pz, arc.start_p, arc.ox, arc.oy, arc.oz, arc.inv_res, arc.frac_x_pos,
            arc.frac_x_neg, arc.frac_y_pos, arc.frac_y_neg, arc.frac_z_pos, arc.frac_z_neg,
            &arc.targets[..end0], arc.stop_before_end,
        );
        {
            let mut st = self.shared.state.lock().unwrap();
            while st.remaining > 0 {
                st = self.shared.cv_done.wait(st).unwrap();
            }
        }
        for id in 0..active {
            let mut out = self.shared.outputs[id].lock().unwrap();
            let out_ref = &mut *out;
            for &wi_u32 in &out_ref.dirty {
                let wi = wi_u32 as usize;
                main_mask[wi] |= out_ref.mask[wi];
                out_ref.mask[wi] = 0;
            }
            out_ref.dirty.clear();
        }
        let owned = Arc::try_unwrap(arc)
            .ok()
            .expect("all local ray workers drop batch Arc before completion");
        (owned.targets, owned.skip_blocks)
    }

    pub(super) fn run_inflate(
        &self,
        batch: LocalInflateBatch,
        active_workers: usize,
        inf_occ_planes: &mut [u64],
        inf_occ_z_nonempty: &mut [bool],
        main_hx: &mut Vec<u64>,
    ) -> (Vec<u64>, Vec<InflationSpan>) {
        let active = active_workers.min(self.num_workers);
        let arc = Arc::new(batch);
        {
            let mut st = self.shared.state.lock().unwrap();
            st.job = Some(LocalPoolJob::Inflate(Arc::clone(&arc)));
            st.active_workers = active;
            st.remaining = active;
            st.gen = st.gen.wrapping_add(1);
            self.shared.cv_work.notify_all();
        }
        let end0 = arc.chunk_size.min(arc.dirty_oz.len());
        let plane_rw = arc.plane_rw;
        for &oz in &arc.dirty_oz[..end0] {
            let dst = &mut inf_occ_planes[oz * plane_rw..(oz + 1) * plane_rw];
            inf_occ_z_nonempty[oz] = dilate_z_slice(
                &arc.occupied_bits,
                &arc.spans,
                oz,
                arc.sx, arc.sy, arc.sz, arc.plane, arc.rx, arc.ry, arc.rz,
                arc.row_words, arc.r_max, arc.last_word_mask,
                dst,
                main_hx,
            );
        }
        {
            let mut st = self.shared.state.lock().unwrap();
            while st.remaining > 0 {
                st = self.shared.cv_done.wait(st).unwrap();
            }
        }
        for id in 0..active {
            let start = (id + 1) * arc.chunk_size;
            let end = (start + arc.chunk_size).min(arc.dirty_oz.len());
            if start >= end {
                continue;
            }
            let out = self.shared.outputs[id].lock().unwrap();
            for (slot, &oz) in arc.dirty_oz[start..end].iter().enumerate() {
                let ne = out.inf_nonempty[slot];
                inf_occ_z_nonempty[oz] = ne;
                if ne {
                    inf_occ_planes[oz * plane_rw..(oz + 1) * plane_rw]
                        .copy_from_slice(&out.inf_planes[slot * plane_rw..(slot + 1) * plane_rw]);
                }
            }
        }
        let owned = Arc::try_unwrap(arc)
            .ok()
            .expect("all local inflate workers drop batch Arc before completion");
        (owned.occupied_bits, owned.spans)
    }
}

impl Drop for LocalRayPool {
    fn drop(&mut self) {
        {
            let mut st = self.shared.state.lock().unwrap();
            st.shutdown = true;
            self.shared.cv_work.notify_all();
        }
        for h in self.handles.drain(..) {
            let _ = h.join();
        }
    }
}

/// Parallel wrapper around `trace_rays_exact` for large scans (>= 2048 rays):
/// caps workers to half the host cores (3 on S100P, 4 on Orin NX, 8 on 16-core x86_64)
/// via a persistent `Drop`-joined worker pool (zero per-frame thread creation, 100% bit-exact).
#[allow(clippy::too_many_arguments)]
pub(super) fn trace_rays_parallel(
    mask: &mut [u64],
    pool: &mut Option<LocalRayPool>,
    skip_blocks: &mut Vec<u64>,
    use_skip_blocks: bool,
    brick_dims: [usize; 3],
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
    ox: f64,
    oy: f64,
    oz: f64,
    inv_res: f64,
    frac_x_pos: f64,
    frac_x_neg: f64,
    frac_y_pos: f64,
    frac_y_neg: f64,
    frac_z_pos: f64,
    frac_z_neg: f64,
    targets: &mut Vec<RayTarget>,
    stop_before_end: bool,
) {
    let n_threads = if targets.len() >= 2048 {
        let cores = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1);
        (cores / 2).clamp(1, 8).min(targets.len() / 1024).max(1)
    } else {
        1
    };
    if n_threads <= 1 {
        let sb = use_skip_blocks.then_some(skip_blocks.as_slice());
        trace_rays_exact(
            mask, None, sb, brick_dims, sx, sy, sz, plane, x0, y0, z0, start_px, start_py,
            start_pz, start_p, ox, oy, oz, inv_res, frac_x_pos, frac_x_neg, frac_y_pos, frac_y_neg,
            frac_z_pos, frac_z_neg, targets, stop_before_end,
        );
        return;
    }

    let extra = n_threads - 1;
    let p = pool.get_or_insert_with(|| {
        let cores = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1);
        let max_extra = (cores / 2).clamp(1, 8).saturating_sub(1).max(1);
        LocalRayPool::new(max_extra)
    });
    let active_extra = extra.min(p.num_workers);
    let active_total = active_extra + 1;
    let chunk_size = targets.len().div_ceil(active_total);
    let taken = std::mem::take(targets);
    let taken_sb = if use_skip_blocks {
        std::mem::take(skip_blocks)
    } else {
        Vec::new()
    };
    let batch = LocalRayBatch {
        targets: taken,
        skip_blocks: taken_sb,
        use_skip_blocks,
        brick_dims,
        chunk_size,
        n_words: mask.len(),
        sx, sy, sz, plane, x0, y0, z0, start_px, start_py, start_pz, start_p, ox, oy, oz, inv_res,
        frac_x_pos, frac_x_neg, frac_y_pos, frac_y_neg, frac_z_pos, frac_z_neg, stop_before_end,
    };
    let (targets_back, sb_back) = p.run(batch, active_extra, mask);
    *targets = targets_back;
    if use_skip_blocks {
        *skip_blocks = sb_back;
    }
}
