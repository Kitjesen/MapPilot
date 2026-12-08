//! Amanatides-Woo 3D DDA hit-inflation and seen-free miss raycasting over `BitBlock`s.

use lingtu_map_io::common::FastHashMap;

use super::bitblock::{pack_block_key, BitBlock, BlockPool};

// ============================================================================
// Exact UFOMap Ray Caster (Overloads 1 & 2)
// ============================================================================

#[inline(always)]
fn sgn_f32(val: f32) -> i32 {
    (if 0.0_f32 < val { 1 } else { 0 }) - (if val < 0.0_f32 { 1 } else { 0 })
}

#[inline(always)]
fn min_element_index(v: [f32; 3]) -> usize {
    if v[0] <= v[1] {
        if v[0] <= v[2] {
            0
        } else {
            2
        }
    } else if v[1] <= v[2] {
        1
    } else {
        2
    }
}

#[inline(always)]
pub(super) fn get_or_insert_block<'a>(
    grids: &'a mut FastHashMap<u64, BitBlock>,
    pool: &mut BlockPool,
    bkey: u64,
) -> &'a mut BitBlock {
    grids.entry(bkey).or_insert_with(|| pool.acquire())
}

/// UFOMap `computeRay` overload 1: marks inflated hit segment `[origin, goal]`.
#[allow(clippy::too_many_arguments)]
pub(super) fn cast_hit_ray(
    hits: &mut FastHashMap<u64, BitBlock>,
    pool: &mut BlockPool,
    origin: [f32; 3],
    goal: [f32; 3],
    k: [u32; 3],
    voxel_border: [f32; 3],
    dir: [f32; 3],
    grid_size: f32,
) {
    let ddx = goal[0] - origin[0];
    let ddy = goal[1] - origin[1];
    let ddz = goal[2] - origin[2];
    let distance = (ddx * ddx + ddy * ddy + ddz * ddz).sqrt();

    let step = [sgn_f32(dir[0]), sgn_f32(dir[1]), sgn_f32(dir[2])];
    let half = grid_size * 0.5_f32;
    let inv_grid = 1.0_f32 / grid_size;
    let (mut tmx, tdx, s0) = if step[0] != 0 {
        let inv_d = 1.0_f32 / dir[0];
        let tm = (voxel_border[0] + (step[0] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = ((distance - tm) * (dir[0].abs() * inv_grid)).ceil().max(0.0_f32);
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmy, tdy, s1) = if step[1] != 0 {
        let inv_d = 1.0_f32 / dir[1];
        let tm = (voxel_border[1] + (step[1] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = ((distance - tm) * (dir[1].abs() * inv_grid)).ceil().max(0.0_f32);
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmz, tdz, s2) = if step[2] != 0 {
        let inv_d = 1.0_f32 / dir[2];
        let tm = (voxel_border[2] + (step[2] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = ((distance - tm) * (dir[2].abs() * inv_grid)).ceil().max(0.0_f32);
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let mut steps = (s0 + s1 + s2) as usize;
    let (mut kx, mut ky, mut kz) = (k[0], k[1], k[2]);
    let (sx, sy, sz) = (step[0] as u32, step[1] as u32, step[2] as u32);

    let mut cur_bkey = pack_block_key(kx >> 6, ky >> 6, kz >> 6);
    let mut blk = get_or_insert_block(hits, pool, cur_bkey);
    blk.set(kx, ky, kz);

    while steps > 0 {
        steps -= 1;
        let crossed = if tmx <= tmy && tmx <= tmz {
            let prev = kx;
            kx = prev.wrapping_add(sx);
            tmx += tdx;
            ((prev ^ kx) & !63u32) != 0
        } else if tmy <= tmz {
            let prev = ky;
            ky = prev.wrapping_add(sy);
            tmy += tdy;
            ((prev ^ ky) & !63u32) != 0
        } else {
            let prev = kz;
            kz = prev.wrapping_add(sz);
            tmz += tdz;
            ((prev ^ kz) & !63u32) != 0
        };
        if crossed {
            cur_bkey = pack_block_key(kx >> 6, ky >> 6, kz >> 6);
            blk = get_or_insert_block(hits, pool, cur_bkey);
        }
        blk.set(kx, ky, kz);
    }
}

/// UFOMap `computeRay` overload 2: marks free-space ray from `origin` toward `goal`.
#[allow(clippy::too_many_arguments)]
pub(super) fn cast_miss_ray(
    misses: &mut FastHashMap<u64, BitBlock>,
    pool: &mut BlockPool,
    hits: &FastHashMap<u64, BitBlock>,
    dir: [f32; 3],
    raw_distance: f32,
    mut k: [u32; 3],
    voxel_border: [f32; 3],
    grid_size: f32,
    max_distance: f32,
    compensate_inflate_unknown: u32,
    ray_passthrough_hits: bool,
) {
    if raw_distance <= 0.0_f32 || !raw_distance.is_finite() {
        return;
    }
    let distance = raw_distance.min(max_distance);

    let step = [sgn_f32(dir[0]), sgn_f32(dir[1]), sgn_f32(dir[2])];
    if step[0] == 0 && step[1] == 0 && step[2] == 0 {
        return;
    }

    let half = grid_size * 0.5_f32;
    let inv_grid = 1.0_f32 / grid_size;
    let (mut tmx, tdx, s0) = if step[0] != 0 {
        let inv_d = 1.0_f32 / dir[0];
        let tm = (voxel_border[0] + (step[0] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = ((distance - tm) * (dir[0].abs() * inv_grid)).ceil();
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmy, tdy, s1) = if step[1] != 0 {
        let inv_d = 1.0_f32 / dir[1];
        let tm = (voxel_border[1] + (step[1] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = ((distance - tm) * (dir[1].abs() * inv_grid)).ceil();
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let (mut tmz, tdz, s2) = if step[2] != 0 {
        let inv_d = 1.0_f32 / dir[2];
        let tm = (voxel_border[2] + (step[2] as f32) * half) * inv_d;
        let td = grid_size * inv_d.abs();
        let sc = ((distance - tm) * (dir[2].abs() * inv_grid)).ceil();
        (tm, td, sc)
    } else {
        (f32::MAX, f32::MAX, 0.0_f32)
    };
    let mut steps = (s0 + s1 + s2).max(0.0_f32) as usize;
    let (mut kx, mut ky, mut kz) = (k[0], k[1], k[2]);
    let (sx, sy, sz) = (step[0] as u32, step[1] as u32, step[2] as u32);

    let mut cur_bkey = pack_block_key(kx >> 6, ky >> 6, kz >> 6);
    let mut blk = get_or_insert_block(misses, pool, cur_bkey);
    blk.set(kx, ky, kz);

    if ray_passthrough_hits {
        while steps > 0 {
            steps -= 1;
            let crossed = if tmx <= tmy && tmx <= tmz {
                let prev = kx;
                kx = prev.wrapping_add(sx);
                tmx += tdx;
                ((prev ^ kx) & !63u32) != 0
            } else if tmy <= tmz {
                let prev = ky;
                ky = prev.wrapping_add(sy);
                tmy += tdy;
                ((prev ^ ky) & !63u32) != 0
            } else {
                let prev = kz;
                kz = prev.wrapping_add(sz);
                tmz += tdz;
                ((prev ^ kz) & !63u32) != 0
            };
            if crossed {
                cur_bkey = pack_block_key(kx >> 6, ky >> 6, kz >> 6);
                blk = get_or_insert_block(misses, pool, cur_bkey);
            }
            blk.set(kx, ky, kz);
        }
    } else {
        let mut hit_blk = hits.get(&cur_bkey);
        let (mut cur_w, mut cur_b) = BitBlock::word_and_bit(kx, ky, kz);
        'ray: while steps > 0 {
            if let Some(hb) = hit_blk {
                while steps > 0 {
                    if (hb.words[cur_w] & (1u64 << cur_b)) != 0 {
                        break 'ray;
                    }
                    steps -= 1;
                    let crossed = if tmx <= tmy && tmx <= tmz {
                        let prev = kx;
                        kx = prev.wrapping_add(sx);
                        tmx += tdx;
                        ((prev ^ kx) & !63u32) != 0
                    } else if tmy <= tmz {
                        let prev = ky;
                        ky = prev.wrapping_add(sy);
                        tmy += tdy;
                        ((prev ^ ky) & !63u32) != 0
                    } else {
                        let prev = kz;
                        kz = prev.wrapping_add(sz);
                        tmz += tdz;
                        ((prev ^ kz) & !63u32) != 0
                    };
                    let (w, b) = BitBlock::word_and_bit(kx, ky, kz);
                    cur_w = w;
                    cur_b = b;
                    if crossed {
                        cur_bkey = pack_block_key(kx >> 6, ky >> 6, kz >> 6);
                        blk = get_or_insert_block(misses, pool, cur_bkey);
                        hit_blk = hits.get(&cur_bkey);
                        blk.words[w] |= 1u64 << b;
                        continue 'ray;
                    }
                    blk.words[w] |= 1u64 << b;
                }
            } else {
                while steps > 0 {
                    steps -= 1;
                    let crossed = if tmx <= tmy && tmx <= tmz {
                        let prev = kx;
                        kx = prev.wrapping_add(sx);
                        tmx += tdx;
                        ((prev ^ kx) & !63u32) != 0
                    } else if tmy <= tmz {
                        let prev = ky;
                        ky = prev.wrapping_add(sy);
                        tmy += tdy;
                        ((prev ^ ky) & !63u32) != 0
                    } else {
                        let prev = kz;
                        kz = prev.wrapping_add(sz);
                        tmz += tdz;
                        ((prev ^ kz) & !63u32) != 0
                    };
                    let (w, b) = BitBlock::word_and_bit(kx, ky, kz);
                    cur_w = w;
                    cur_b = b;
                    if crossed {
                        cur_bkey = pack_block_key(kx >> 6, ky >> 6, kz >> 6);
                        blk = get_or_insert_block(misses, pool, cur_bkey);
                        hit_blk = hits.get(&cur_bkey);
                        blk.words[w] |= 1u64 << b;
                        continue 'ray;
                    }
                    blk.words[w] |= 1u64 << b;
                }
            }
        }
    }

    if compensate_inflate_unknown > 0 {
        k = [kx, ky, kz];
        let mut t_max = [tmx, tmy, tmz];
        let t_delta = [tdx, tdy, tdz];
        let last = k;
        let mut advance_dim = 0usize;
        while last[advance_dim].abs_diff(k[advance_dim]) != compensate_inflate_unknown {
            advance_dim = min_element_index(t_max);
            if step[advance_dim] == 0 {
                break;
            }
            let prev = k[advance_dim];
            let next = prev.wrapping_add(step[advance_dim] as u32);
            k[advance_dim] = next;
            t_max[advance_dim] += t_delta[advance_dim];
            if ((prev ^ next) & !63u32) != 0 {
                cur_bkey = pack_block_key(k[0] >> 6, k[1] >> 6, k[2] >> 6);
                blk = get_or_insert_block(misses, pool, cur_bkey);
            }
            blk.set(k[0], k[1], k[2]);
        }
    }
}
