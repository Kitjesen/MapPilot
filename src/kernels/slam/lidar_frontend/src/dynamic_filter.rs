#![forbid(unsafe_code)]

//! M-detector-style spherical visibility dynamic filter with 3D region growing.
//!
//! Maintains a ring buffer of world-aligned `1 deg x 1 deg` spherical depth maps
//! with precomputed `3x3` patch minimums. Query points are first tested against a
//! strided multi-horizon schedule (up to 2.0 s at 10 Hz) to produce high-precision
//! dynamic seeds even on slow pedestrians and long vehicles, then expanded via
//! bounded 3D voxel region growing that excludes local ground support and aborts
//! on large static structures.

use std::cell::RefCell;
use std::f32::consts::{FRAC_PI_2, PI};

use crate::deskew::{LtSlamExtrinsic, LtSlamPoint};
use crate::math::{add3, mat3_mul, mat3_vec, quat_wxyz_to_rot, row_major_to_mat3};

const HISTORY_FRAMES: usize = 20;
// Dense recent ages catch fast movers immediately; older strided ages clear
// self-occlusion on slow pedestrians and multi-meter vehicles at O(1) lookup cost.
const QUERY_AGES: [usize; 8] = [1, 2, 3, 5, 8, 12, 16, 20];

const AZ_BINS: usize = 360; // 1.0 deg azimuth resolution
const EL_BINS: usize = 90; // 1.0 deg elevation over [-26 deg, +64 deg)
const GRID_CELLS: usize = AZ_BINS * EL_BINS;
const STEP_RAD: f32 = 2.0 * PI / (AZ_BINS as f32);
const INV_STEP_RAD: f32 = 1.0 / STEP_RAD;
const EL_MIN_RAD: f32 = -26.0 * PI / 180.0;

const MIN_RANGE_M: f32 = 0.50;
const MIN_RANGE_SQ: f32 = MIN_RANGE_M * MIN_RANGE_M;
const MAX_RECORD_RANGE_M: f32 = 60.0;
const MAX_RECORD_RANGE_SQ: f32 = MAX_RECORD_RANGE_M * MAX_RECORD_RANGE_M;
const MAX_QUERY_RANGE_M: f32 = 20.0;
const MAX_QUERY_RANGE_SQ: f32 = MAX_QUERY_RANGE_M * MAX_QUERY_RANGE_M;
const MAX_HISTORY_RANGE_M: f32 = 35.0;
const MAX_HISTORY_RANGE_SQ: f32 = MAX_HISTORY_RANGE_M * MAX_HISTORY_RANGE_M;

const EMPTY_DEPTH: f32 = 1.0e30;
const VALID_DEPTH_MAX: f32 = 1.0e29;

const DEPTH_MARGIN_BASE_M: f32 = 0.35;
const DEPTH_MARGIN_REL: f32 = 0.04;
const DEPTH_MARGIN_SCALE: f32 = 1.0 + DEPTH_MARGIN_REL;
const MIN_PATCH_VALID_BINS: u8 = 2;
const MIN_WARMUP_VOTES: u8 = 2;
const MIN_DYNAMIC_VOTES: u8 = 3;
const MAX_DYNAMIC_FRACTION_PCT: usize = 45;

// Region-growing & anti-leakage constants.
const GROUND_CELL_M: f32 = 1.0;
const GROUND_GRID_DIM: usize = 44; // [-22 m, +22 m] world-aligned XY
const GROUND_GRID_CELLS: usize = GROUND_GRID_DIM * GROUND_GRID_DIM;
const GROUND_GRID_HALF_M: f32 = (GROUND_GRID_DIM as f32) * 0.5 * GROUND_CELL_M;
const GROUND_EXCLUSION_M: f32 = 0.25;
const SEED_TILE_PAD: usize = 6; // +-6 m search radius around dynamic seeds

const RG_VOXEL_M: f32 = 0.30;
const RG_INV_VOXEL: f32 = 1.0 / RG_VOXEL_M;
const RG_MAX_RANGE_SQ: f32 = 21.0 * 21.0;
const RG_MAX_SPAN_XY_M: f32 = 6.0;
const RG_MAX_SPAN_Z_M: f32 = 3.2;
const RG_MAX_VOXELS: usize = 450;
const RG_MIN_SEED_VOXELS: usize = 2;
const RG_MIN_SEED_RATIO: f32 = 0.15;

#[derive(Clone)]
struct DepthFrame {
    origin: [f64; 3],
    // Precomputed 3x3 minimum depth per bin; 0.0 marks patches with < MIN_PATCH_VALID_BINS.
    patch_min: Vec<f32>,
}

impl DepthFrame {
    fn new() -> Self {
        Self {
            origin: [0.0; 3],
            patch_min: vec![0.0; GRID_CELLS],
        }
    }
}

#[derive(Clone, Copy)]
struct RgVoxel {
    key: i64,
    head_cand: i32,
    has_seed: bool,
    min_xyz: [f32; 3],
    max_xyz: [f32; 3],
}

// Branchless single-division rational spherical projection reusing `dx^2, dy^2, dz^2`:
// `(y/x) / (1 + 0.28125*(y/x)^2) == (x*y) / (x^2 + 0.28125*y^2)`.
// Eliminates all octant branches, halves f32 divisions, and rejects out-of-range /
// out-of-elevation points before computing azimuth or `sqrt(r_sq)`.
#[inline(always)]
fn spherical_bin_range(dx: f32, dy: f32, dz: f32, max_range_sq: f32) -> Option<(usize, f32)> {
    let dx2 = dx * dx;
    let dy2 = dy * dy;
    let r_xy_sq = dx2 + dy2;
    let dz2 = dz * dz;
    let r_sq = r_xy_sq + dz2;
    if !(r_sq >= MIN_RANGE_SQ && r_sq <= max_range_sq) {
        return None;
    }
    let r_xy = r_xy_sq.sqrt();
    let swap_el = dz2 > r_xy_sq;
    let rxy_dz = r_xy * dz;
    let el_num = if swap_el { -rxy_dz } else { rxy_dz };
    let el_den = if swap_el {
        dz2 + 0.28125 * r_xy_sq
    } else {
        r_xy_sq + 0.28125 * dz2
    };
    let el_off = if swap_el {
        if dz >= 0.0 { FRAC_PI_2 } else { -FRAC_PI_2 }
    } else {
        0.0
    };
    let el_f = (el_num / el_den + el_off - EL_MIN_RAD) * INV_STEP_RAD;
    if !(el_f >= 0.0 && el_f < EL_BINS as f32) {
        return None;
    }

    // `el in [-26 deg, +64 deg)` and `r >= 0.5 m` guarantees `r_xy_sq >= 0.048 > 0.0`.
    let swap_az = dy2 > dx2;
    let xy = dx * dy;
    let az_num = if swap_az { -xy } else { xy };
    let az_den = if swap_az {
        dy2 + 0.28125 * dx2
    } else {
        dx2 + 0.28125 * dy2
    };
    let az_off = if swap_az {
        if dy >= 0.0 { FRAC_PI_2 } else { -FRAC_PI_2 }
    } else if dx < 0.0 {
        if dy >= 0.0 { PI } else { -PI }
    } else {
        0.0
    };
    let az_f = (az_num / az_den + az_off + PI) * INV_STEP_RAD;
    let az = if az_f < 0.0 {
        AZ_BINS - 1
    } else {
        let b = az_f as usize;
        if b >= AZ_BINS { 0 } else { b }
    };
    Some((el_f as usize * AZ_BINS + az, r_sq.sqrt()))
}

#[inline]
fn world_lidar_pose(
    ext: &LtSlamExtrinsic,
    q_wxyz: [f64; 4],
    p_wb: [f64; 3],
) -> Option<([[f32; 3]; 3], [f64; 3])> {
    let r_wb = quat_wxyz_to_rot(q_wxyz)?;
    let r_il = row_major_to_mat3(&ext.r_il);
    let r_wl_f64 = mat3_mul(&r_wb, &r_il);
    let origin_w = add3(p_wb, mat3_vec(&r_wb, ext.t_il));
    if !origin_w[0].is_finite() || !origin_w[1].is_finite() || !origin_w[2].is_finite() {
        return None;
    }
    let r_wl = [
        [r_wl_f64[0][0] as f32, r_wl_f64[0][1] as f32, r_wl_f64[0][2] as f32],
        [r_wl_f64[1][0] as f32, r_wl_f64[1][1] as f32, r_wl_f64[1][2] as f32],
        [r_wl_f64[2][0] as f32, r_wl_f64[2][1] as f32, r_wl_f64[2][2] as f32],
    ];
    Some((r_wl, origin_w))
}

// Separable 3x3 minimum + valid-bin count over wrapped azimuth and clamped elevation.
// Peels wrap/edge columns and uses finite sentinel `EMPTY_DEPTH` so interior loops vectorize.
fn compute_patch_min(
    raw_min: &[f32],
    row_min: &mut [f32],
    row_cnt: &mut [u8],
    out_patch: &mut [f32],
) {
    for e in 0..EL_BINS {
        let base = e * AZ_BINS;
        let raw = &raw_min[base..base + AZ_BINS];
        let rmin = &mut row_min[base..base + AZ_BINS];
        let rcnt = &mut row_cnt[base..base + AZ_BINS];

        let d_last = raw[AZ_BINS - 1];
        let d_0 = raw[0];
        let d_1 = raw[1];
        rmin[0] = d_last.min(d_0).min(d_1);
        rcnt[0] = u8::from(d_last < VALID_DEPTH_MAX)
            + u8::from(d_0 < VALID_DEPTH_MAX)
            + u8::from(d_1 < VALID_DEPTH_MAX);

        for a in 1..(AZ_BINS - 1) {
            let d0 = raw[a - 1];
            let d1 = raw[a];
            let d2 = raw[a + 1];
            rmin[a] = d0.min(d1).min(d2);
            rcnt[a] = u8::from(d0 < VALID_DEPTH_MAX)
                + u8::from(d1 < VALID_DEPTH_MAX)
                + u8::from(d2 < VALID_DEPTH_MAX);
        }

        let d_m2 = raw[AZ_BINS - 2];
        rmin[AZ_BINS - 1] = d_m2.min(d_last).min(d_0);
        rcnt[AZ_BINS - 1] = u8::from(d_m2 < VALID_DEPTH_MAX)
            + u8::from(d_last < VALID_DEPTH_MAX)
            + u8::from(d_0 < VALID_DEPTH_MAX);
    }

    // e = 0 (clamped)
    {
        let out_row = &mut out_patch[0..AZ_BINS];
        let ra = &row_min[0..AZ_BINS];
        let rb = &row_min[AZ_BINS..2 * AZ_BINS];
        let ca = &row_cnt[0..AZ_BINS];
        let cb = &row_cnt[AZ_BINS..2 * AZ_BINS];
        for a in 0..AZ_BINS {
            out_row[a] = if ca[a] + cb[a] >= MIN_PATCH_VALID_BINS {
                ra[a].min(rb[a])
            } else {
                0.0
            };
        }
    }
    // Interior elevation rows 1..EL_BINS-1
    for e in 1..(EL_BINS - 1) {
        let out_row = &mut out_patch[e * AZ_BINS..(e + 1) * AZ_BINS];
        let r0 = &row_min[(e - 1) * AZ_BINS..e * AZ_BINS];
        let r1 = &row_min[e * AZ_BINS..(e + 1) * AZ_BINS];
        let r2 = &row_min[(e + 1) * AZ_BINS..(e + 2) * AZ_BINS];
        let c0 = &row_cnt[(e - 1) * AZ_BINS..e * AZ_BINS];
        let c1 = &row_cnt[e * AZ_BINS..(e + 1) * AZ_BINS];
        let c2 = &row_cnt[(e + 1) * AZ_BINS..(e + 2) * AZ_BINS];
        for a in 0..AZ_BINS {
            out_row[a] = if c0[a] + c1[a] + c2[a] >= MIN_PATCH_VALID_BINS {
                r0[a].min(r1[a]).min(r2[a])
            } else {
                0.0
            };
        }
    }
    // e = EL_BINS - 1 (clamped)
    {
        let e = EL_BINS - 1;
        let out_row = &mut out_patch[e * AZ_BINS..(e + 1) * AZ_BINS];
        let ra = &row_min[(e - 1) * AZ_BINS..e * AZ_BINS];
        let rb = &row_min[e * AZ_BINS..(e + 1) * AZ_BINS];
        let ca = &row_cnt[(e - 1) * AZ_BINS..e * AZ_BINS];
        let cb = &row_cnt[e * AZ_BINS..(e + 1) * AZ_BINS];
        for a in 0..AZ_BINS {
            out_row[a] = if ca[a] + cb[a] >= MIN_PATCH_VALID_BINS {
                ra[a].min(rb[a])
            } else {
                0.0
            };
        }
    }
}

#[inline(always)]
fn fast_floor_f32_i32(x: f32) -> i32 {
    let i = x as i32;
    i - i32::from(x < (i as f32))
}

#[derive(Default)]
struct ClassifyScratch {
    rotated: Vec<[f32; 3]>,
    cands: Vec<(u32, [f32; 3])>,
    table: Vec<i32>,
    voxels: Vec<RgVoxel>,
    next_cand: Vec<i32>,
    seed_voxels: Vec<usize>,
    state: Vec<u8>,
    queue: Vec<usize>,
}

thread_local! {
    static CLASSIFY_SCRATCH: RefCell<ClassifyScratch> = RefCell::new(ClassifyScratch::default());
}

#[inline(always)]
fn pack_voxel_key(vx: i32, vy: i32, vz: i32) -> i64 {
    let bx = (vx + 32768).clamp(0, 65535) as i64;
    let by = (vy + 32768).clamp(0, 65535) as i64;
    let bz = (vz + 32768).clamp(0, 65535) as i64;
    (bx << 32) | (by << 16) | bz
}

#[inline(always)]
fn hash_voxel_key(k: i64, mask: usize) -> usize {
    let mut x = k as u64;
    x ^= x >> 33;
    x = x.wrapping_mul(0xff51_afd7_ed55_8ccd);
    x ^= x >> 33;
    (x as usize) & mask
}

// Expand confirmed dynamic seeds across connected non-ground 3D voxels in
// gravity-aligned coordinates while blocking bleed into floors and static walls.
fn grow_dynamic_clusters(
    scratch: &mut ClassifyScratch,
    mask: &mut [bool],
) -> usize {
    let mut raw_gz = [EMPTY_DEPTH; GROUND_GRID_CELLS];
    let mut seed_cell = [false; GROUND_GRID_CELLS];
    let mut near_seed = [false; GROUND_GRID_CELLS];

    for (i, &[vx, vy, vz]) in scratch.rotated.iter().enumerate() {
        let gx_f = vx + GROUND_GRID_HALF_M;
        let gy_f = vy + GROUND_GRID_HALF_M;
        if !(gx_f >= 0.0 && gx_f < GROUND_GRID_DIM as f32 && gy_f >= 0.0 && gy_f < GROUND_GRID_DIM as f32) {
            continue;
        }
        let gx = gx_f as usize;
        let gy = gy_f as usize;
        let gi = gy * GROUND_GRID_DIM + gx;
        if vz < raw_gz[gi] {
            raw_gz[gi] = vz;
        }
        if mask[i] && !seed_cell[gi] {
            seed_cell[gi] = true;
            let x0 = gx.saturating_sub(SEED_TILE_PAD);
            let x1 = (gx + SEED_TILE_PAD).min(GROUND_GRID_DIM - 1);
            let y0 = gy.saturating_sub(SEED_TILE_PAD);
            let y1 = (gy + SEED_TILE_PAD).min(GROUND_GRID_DIM - 1);
            for yy in y0..=y1 {
                let row = yy * GROUND_GRID_DIM;
                near_seed[row + x0..=row + x1].fill(true);
            }
        }
    }

    // Separable 3x3 minimum filter bridges the ground footprint beneath vehicles and legs.
    let mut tmp_gz = [EMPTY_DEPTH; GROUND_GRID_CELLS];
    for gy in 0..GROUND_GRID_DIM {
        let row = gy * GROUND_GRID_DIM;
        let src = &raw_gz[row..row + GROUND_GRID_DIM];
        let dst = &mut tmp_gz[row..row + GROUND_GRID_DIM];
        dst[0] = src[0].min(src[1]);
        for gx in 1..(GROUND_GRID_DIM - 1) {
            dst[gx] = src[gx - 1].min(src[gx]).min(src[gx + 1]);
        }
        dst[GROUND_GRID_DIM - 1] = src[GROUND_GRID_DIM - 2].min(src[GROUND_GRID_DIM - 1]);
    }
    let mut ground_z = [EMPTY_DEPTH; GROUND_GRID_CELLS];
    for gx in 0..GROUND_GRID_DIM {
        ground_z[gx] = tmp_gz[gx].min(tmp_gz[GROUND_GRID_DIM + gx]);
    }
    for gy in 1..(GROUND_GRID_DIM - 1) {
        let r0 = &tmp_gz[(gy - 1) * GROUND_GRID_DIM..gy * GROUND_GRID_DIM];
        let r1 = &tmp_gz[gy * GROUND_GRID_DIM..(gy + 1) * GROUND_GRID_DIM];
        let r2 = &tmp_gz[(gy + 1) * GROUND_GRID_DIM..(gy + 2) * GROUND_GRID_DIM];
        let dst = &mut ground_z[gy * GROUND_GRID_DIM..(gy + 1) * GROUND_GRID_DIM];
        for gx in 0..GROUND_GRID_DIM {
            dst[gx] = r0[gx].min(r1[gx]).min(r2[gx]);
        }
    }
    {
        let last = (GROUND_GRID_DIM - 1) * GROUND_GRID_DIM;
        let prev = (GROUND_GRID_DIM - 2) * GROUND_GRID_DIM;
        for gx in 0..GROUND_GRID_DIM {
            ground_z[last + gx] = tmp_gz[prev + gx].min(tmp_gz[last + gx]);
        }
    }

    scratch.cands.clear();
    for (i, &[vx, vy, vz]) in scratch.rotated.iter().enumerate() {
        let r_sq = vx * vx + vy * vy + vz * vz;
        if !(r_sq >= MIN_RANGE_SQ && r_sq <= RG_MAX_RANGE_SQ) {
            continue;
        }
        let gx_f = vx + GROUND_GRID_HALF_M;
        let gy_f = vy + GROUND_GRID_HALF_M;
        if !(gx_f >= 0.0 && gx_f < GROUND_GRID_DIM as f32 && gy_f >= 0.0 && gy_f < GROUND_GRID_DIM as f32) {
            continue;
        }
        let gi = (gy_f as usize) * GROUND_GRID_DIM + (gx_f as usize);
        if !near_seed[gi] {
            continue;
        }
        let gz = ground_z[gi];
        if gz < VALID_DEPTH_MAX && (vz - gz) < GROUND_EXCLUSION_M {
            continue;
        }
        scratch.cands.push((i as u32, [vx, vy, vz]));
    }
    if scratch.cands.is_empty() {
        return 0;
    }

    let n_cands = scratch.cands.len();
    let cap = (n_cands * 2).next_power_of_two().max(64);
    let cap_mask = cap - 1;
    scratch.table.clear();
    scratch.table.resize(cap, -1);
    scratch.voxels.clear();
    scratch.next_cand.clear();
    scratch.next_cand.resize(n_cands, -1);
    scratch.seed_voxels.clear();

    let table = &mut scratch.table;
    let voxels = &mut scratch.voxels;
    let next_cand = &mut scratch.next_cand;
    let seed_voxels = &mut scratch.seed_voxels;
    let cands = &scratch.cands;

    for (ci, &(pi_u32, pt)) in cands.iter().enumerate() {
        let pi = pi_u32 as usize;
        let key = pack_voxel_key(
            fast_floor_f32_i32(pt[0] * RG_INV_VOXEL),
            fast_floor_f32_i32(pt[1] * RG_INV_VOXEL),
            fast_floor_f32_i32(pt[2] * RG_INV_VOXEL),
        );
        let mut slot = hash_voxel_key(key, cap_mask);
        let v_idx = loop {
            let cur = table[slot];
            if cur < 0 {
                let id = voxels.len();
                table[slot] = id as i32;
                voxels.push(RgVoxel {
                    key,
                    head_cand: ci as i32,
                    has_seed: false,
                    min_xyz: pt,
                    max_xyz: pt,
                });
                break id;
            }
            let id = cur as usize;
            if voxels[id].key == key {
                next_cand[ci] = voxels[id].head_cand;
                voxels[id].head_cand = ci as i32;
                for d in 0..3 {
                    if pt[d] < voxels[id].min_xyz[d] {
                        voxels[id].min_xyz[d] = pt[d];
                    }
                    if pt[d] > voxels[id].max_xyz[d] {
                        voxels[id].max_xyz[d] = pt[d];
                    }
                }
                break id;
            }
            slot = (slot + 1) & cap_mask;
        };
        if mask[pi] && !voxels[v_idx].has_seed {
            voxels[v_idx].has_seed = true;
            seed_voxels.push(v_idx);
        }
    }

    // State 2 marks overflowed static structures so a second seed on the same
    // wall aborts immediately instead of carving out a truncated false cluster.
    scratch.state.clear();
    scratch.state.resize(voxels.len(), 0);
    let state = &mut scratch.state;
    let queue = &mut scratch.queue;
    let mut added = 0usize;

    for &sv in seed_voxels.iter() {
        if state[sv] != 0 {
            continue;
        }
        state[sv] = 1;
        queue.clear();
        queue.push(sv);
        let mut q_head = 0usize;
        let mut mn = [f32::INFINITY; 3];
        let mut mx = [f32::NEG_INFINITY; 3];
        let mut seed_vox_cnt = 0usize;
        let mut overflow = false;

        'bfs: while q_head < queue.len() {
            let id = queue[q_head];
            q_head += 1;
            let v = voxels[id];
            if v.has_seed {
                seed_vox_cnt += 1;
            }
            for d in 0..3 {
                mn[d] = mn[d].min(v.min_xyz[d]);
                mx[d] = mx[d].max(v.max_xyz[d]);
            }
            if queue.len() > RG_MAX_VOXELS
                || (mx[0] - mn[0]).max(mx[1] - mn[1]) > RG_MAX_SPAN_XY_M
                || (mx[2] - mn[2]) > RG_MAX_SPAN_Z_M
            {
                overflow = true;
                break 'bfs;
            }
            let vx = ((v.key >> 32) & 0xffff) as i32 - 32768;
            let vy = ((v.key >> 16) & 0xffff) as i32 - 32768;
            let vz = (v.key & 0xffff) as i32 - 32768;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        let nkey = pack_voxel_key(vx + dx, vy + dy, vz + dz);
                        let mut slot = hash_voxel_key(nkey, cap_mask);
                        let found = loop {
                            let cur = table[slot];
                            if cur < 0 {
                                break None;
                            }
                            let nid = cur as usize;
                            if voxels[nid].key == nkey {
                                break Some(nid);
                            }
                            slot = (slot + 1) & cap_mask;
                        };
                        if let Some(nid) = found {
                            let st = state[nid];
                            if st == 2 {
                                overflow = true;
                                break 'bfs;
                            }
                            if st == 0 {
                                state[nid] = 1;
                                queue.push(nid);
                            }
                        }
                    }
                }
            }
        }

        if overflow {
            for &id in queue.iter() {
                state[id] = 2;
            }
            continue;
        }
        let ratio = (seed_vox_cnt as f32) / (queue.len().max(1) as f32);
        if seed_vox_cnt >= RG_MIN_SEED_VOXELS && ratio >= RG_MIN_SEED_RATIO {
            for &id in queue.iter() {
                let mut cur = voxels[id].head_cand;
                while cur >= 0 {
                    let pi = cands[cur as usize].0 as usize;
                    if !mask[pi] {
                        mask[pi] = true;
                        added += 1;
                    }
                    cur = next_cand[cur as usize];
                }
            }
        }
    }
    added
}

/// Rolling spherical depth-map dynamic point filter for LiDAR-inertial frontends.
pub struct SphericalDynamicFilter {
    frames: Vec<DepthFrame>,
    raw_min: Vec<f32>,
    row_min: Vec<f32>,
    row_cnt: Vec<u8>,
    head: usize,
    count: usize,
}

impl Default for SphericalDynamicFilter {
    fn default() -> Self {
        Self::new()
    }
}

impl SphericalDynamicFilter {
    pub fn new() -> Self {
        Self {
            frames: (0..HISTORY_FRAMES).map(|_| DepthFrame::new()).collect(),
            raw_min: vec![EMPTY_DEPTH; GRID_CELLS],
            row_min: vec![EMPTY_DEPTH; GRID_CELLS],
            row_cnt: vec![0; GRID_CELLS],
            head: 0,
            count: 0,
        }
    }

    pub fn clear(&mut self) {
        self.head = 0;
        self.count = 0;
    }

    pub fn history_len(&self) -> usize {
        self.count
    }

    /// Record a full deskewed scan (in LiDAR frame) at its accepted world pose.
    pub fn record_lidar_scan(
        &mut self,
        lidar_pts: &[LtSlamPoint],
        ext: &LtSlamExtrinsic,
        q_wxyz: [f64; 4],
        p_wb: [f64; 3],
    ) {
        if lidar_pts.is_empty() {
            return;
        }
        let Some((r_wl, origin_w)) = world_lidar_pose(ext, q_wxyz, p_wb) else {
            return;
        };
        self.raw_min.fill(EMPTY_DEPTH);

        for p in lidar_pts {
            let vx = r_wl[0][0] * p.x + r_wl[0][1] * p.y + r_wl[0][2] * p.z;
            let vy = r_wl[1][0] * p.x + r_wl[1][1] * p.y + r_wl[1][2] * p.z;
            let vz = r_wl[2][0] * p.x + r_wl[2][1] * p.y + r_wl[2][2] * p.z;
            if let Some((idx, r)) = spherical_bin_range(vx, vy, vz, MAX_RECORD_RANGE_SQ) {
                if r < self.raw_min[idx] {
                    self.raw_min[idx] = r;
                }
            }
        }

        let slot = &mut self.frames[self.head];
        slot.origin = origin_w;
        compute_patch_min(
            &self.raw_min,
            &mut self.row_min,
            &mut self.row_cnt,
            &mut slot.patch_min,
        );

        self.head = (self.head + 1) % HISTORY_FRAMES;
        if self.count < HISTORY_FRAMES {
            self.count += 1;
        }
    }

    /// Classify downsampled LiDAR-frame points against recent spherical depth history.
    ///
    /// Populates `out_is_dynamic` with one flag per input point and returns the number
    /// of points flagged dynamic. Aborts (returning 0 and all `false`) if more than 45%
    /// of points would be dropped or fewer than `min_keep_points` static points remain,
    /// safeguarding IESKF registration against pose jumps or closing elevator doors.
    pub fn classify_lidar_points(
        &self,
        lidar_pts: &[LtSlamPoint],
        ext: &LtSlamExtrinsic,
        q_wxyz: [f64; 4],
        p_wb: [f64; 3],
        min_keep_points: usize,
        out_is_dynamic: &mut Vec<bool>,
    ) -> usize {
        out_is_dynamic.clear();
        out_is_dynamic.resize(lidar_pts.len(), false);
        if self.count < MIN_WARMUP_VOTES as usize || lidar_pts.len() <= min_keep_points {
            return 0;
        }
        let Some((r_wl, origin_now)) = world_lidar_pose(ext, q_wxyz, p_wb) else {
            return 0;
        };

        let mut active = [0usize; QUERY_AGES.len()];
        let mut rel_origins = [[0.0_f32; 3]; QUERY_AGES.len()];
        let mut n_act = 0usize;
        for &age in &QUERY_AGES {
            if age <= self.count {
                let h_idx = (self.head + HISTORY_FRAMES - age) % HISTORY_FRAMES;
                let fo = self.frames[h_idx].origin;
                active[n_act] = h_idx;
                rel_origins[n_act] = [
                    (origin_now[0] - fo[0]) as f32,
                    (origin_now[1] - fo[1]) as f32,
                    (origin_now[2] - fo[2]) as f32,
                ];
                n_act += 1;
            }
        }
        let req_votes = if n_act >= 4 {
            MIN_DYNAMIC_VOTES
        } else {
            MIN_WARMUP_VOTES
        };
        if n_act < req_votes as usize {
            return 0;
        }

        let flagged = CLASSIFY_SCRATCH.with(|cell| {
            let mut scratch_guard = cell.borrow_mut();
            let scratch = &mut *scratch_guard;
            scratch.rotated.clear();
            scratch.rotated.reserve(lidar_pts.len());

            let mut flagged = 0usize;
            for (i, p) in lidar_pts.iter().enumerate() {
                let vx = r_wl[0][0] * p.x + r_wl[0][1] * p.y + r_wl[0][2] * p.z;
                let vy = r_wl[1][0] * p.x + r_wl[1][1] * p.y + r_wl[1][2] * p.z;
                let vz = r_wl[2][0] * p.x + r_wl[2][1] * p.y + r_wl[2][2] * p.z;
                scratch.rotated.push([vx, vy, vz]);
                let r_cur_sq = vx * vx + vy * vy + vz * vz;
                if !(r_cur_sq >= MIN_RANGE_SQ && r_cur_sq <= MAX_QUERY_RANGE_SQ) {
                    continue;
                }

                let mut votes = 0u8;
                for k in 0..n_act {
                    let ro = rel_origins[k];
                    if let Some((idx, r)) = spherical_bin_range(
                        vx + ro[0],
                        vy + ro[1],
                        vz + ro[2],
                        MAX_HISTORY_RANGE_SQ,
                    ) {
                        let min_bg = self.frames[active[k]].patch_min[idx];
                        if DEPTH_MARGIN_BASE_M + DEPTH_MARGIN_SCALE * r < min_bg {
                            votes += 1;
                            if votes >= req_votes {
                                break;
                            }
                        }
                    }
                    if votes + ((n_act - 1 - k) as u8) < req_votes {
                        break;
                    }
                }
                if votes >= req_votes {
                    out_is_dynamic[i] = true;
                    flagged += 1;
                }
            }

            if flagged > 0 {
                flagged += grow_dynamic_clusters(scratch, out_is_dynamic);
            }
            flagged
        });

        let max_flagged = (lidar_pts.len() * MAX_DYNAMIC_FRACTION_PCT) / 100;
        if flagged > max_flagged || lidar_pts.len() - flagged < min_keep_points {
            out_is_dynamic.fill(false);
            return 0;
        }
        flagged
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: f32, y: f32, z: f32) -> LtSlamPoint {
        LtSlamPoint {
            x,
            y,
            z,
            ..LtSlamPoint::default()
        }
    }

    fn identity_ext() -> LtSlamExtrinsic {
        LtSlamExtrinsic {
            r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            t_il: [0.0; 3],
        }
    }

    // Walking pedestrian in front of an observed wall is filtered while static
    // wall, floor, thin pole, and pose-jump (>45%) scenes stay preserved.
    #[test]
    fn filters_pedestrian_preserves_static() {
        let ext = identity_ext();
        let q = [1.0, 0.0, 0.0, 0.0];
        let mut filt = SphericalDynamicFilter::new();

        // Static corridor: wall at x = 6.0 m, flat floor at z = -0.45 m, pole at (3.0, 1.5).
        let mut bg = Vec::new();
        for iy in -25..=25 {
            for iz in -3..=24 {
                bg.push(pt(6.0, iy as f32 * 0.12, iz as f32 * 0.12));
            }
        }
        for ix in 6..=45 {
            for iy in -20..=20 {
                bg.push(pt(ix as f32 * 0.14, iy as f32 * 0.14, -0.45));
            }
        }
        for iz in -3..=12 {
            bg.push(pt(3.0, 1.5, iz as f32 * 0.10));
        }

        for k in 0..3 {
            let p_wb = [k as f64 * 0.10, 0.0, 0.45];
            let shifted: Vec<LtSlamPoint> = bg
                .iter()
                .map(|p| pt(p.x - p_wb[0] as f32, p.y, p.z))
                .collect();
            filt.record_lidar_scan(&shifted, &ext, q, p_wb);
        }

        let p_now = [0.30, 0.0, 0.45];
        let mut cand: Vec<LtSlamPoint> = bg
            .iter()
            .step_by(3)
            .map(|p| pt(p.x - p_now[0] as f32, p.y, p.z))
            .collect();
        let static_count = cand.len();
        for dy in [-0.15_f32, 0.0, 0.15] {
            for dz in [0.0_f32, 0.25, 0.50, 0.75, 1.00] {
                cand.push(pt(2.5 - p_now[0] as f32, dy, dz));
            }
        }
        let ped_count = cand.len() - static_count;

        let mut mask = Vec::new();
        let flagged = filt.classify_lidar_points(&cand, &ext, q, p_now, 24, &mut mask);
        let static_fp = mask[..static_count].iter().filter(|&&d| d).count();
        let ped_tp = mask[static_count..].iter().filter(|&&d| d).count();

        assert_eq!(static_fp, 0, "static wall/floor/pole must have 0 false positives");
        assert_eq!(
            ped_tp, ped_count,
            "all pedestrian points in front of wall must be filtered ({ped_tp}/{ped_count})"
        );
        assert_eq!(flagged, ped_count);

        // Pose-jump guard: >45% foreground shift aborts filtering cleanly.
        let closer_wall: Vec<LtSlamPoint> = bg
            .iter()
            .filter(|p| p.x > 4.0)
            .step_by(4)
            .map(|p| pt(p.x * 0.5, p.y * 0.5, p.z * 0.5))
            .collect();
        let jumped = filt.classify_lidar_points(&closer_wall, &ext, q, p_now, 24, &mut mask);
        assert_eq!(jumped, 0, "mass foreground shift (>45%) must abort filtering");
        assert!(mask.iter().all(|&d| !d));
    }

    // Multi-point moving body whose leading half is backed by a wall (triggers seeds)
    // and trailing half faces open sky (no background): region growing captures the whole body.
    #[test]
    fn region_growing_captures_unbacked_body() {
        let ext = identity_ext();
        let q = [1.0, 0.0, 0.0, 0.0];
        let mut filt = SphericalDynamicFilter::new();

        // Background wall covers only y in [-2.5, 0.1]; y > 0.1 is open sky.
        let mut bg = Vec::new();
        for iy in -25..=1 {
            for iz in -3..=20 {
                bg.push(pt(7.0, iy as f32 * 0.10, iz as f32 * 0.12));
            }
        }
        for ix in 6..=50 {
            for iy in -25..=25 {
                bg.push(pt(ix as f32 * 0.14, iy as f32 * 0.14, -0.45));
            }
        }
        for k in 0..5 {
            let p_wb = [k as f64 * 0.05, 0.0, 0.45];
            let shifted: Vec<LtSlamPoint> = bg
                .iter()
                .map(|p| pt(p.x - p_wb[0] as f32, p.y, p.z))
                .collect();
            filt.record_lidar_scan(&shifted, &ext, q, p_wb);
        }

        let p_now = [0.25, 0.0, 0.45];
        let mut cand: Vec<LtSlamPoint> = bg
            .iter()
            .step_by(3)
            .map(|p| pt(p.x - p_now[0] as f32, p.y, p.z))
            .collect();
        let static_count = cand.len();

        // Moving body spans y in [-0.6, +1.0]: y <= 0.0 has wall seeds, y > 0.2 has open sky.
        let mut unbacked_indices = Vec::new();
        for iy in -3..=5 {
            let y = iy as f32 * 0.20;
            for iz in 0..=5 {
                let z = iz as f32 * 0.20;
                let idx = cand.len();
                cand.push(pt(3.0 - p_now[0] as f32, y, z));
                if y > 0.25 {
                    unbacked_indices.push(idx);
                }
            }
        }
        let body_count = cand.len() - static_count;

        let mut mask = Vec::new();
        let flagged = filt.classify_lidar_points(&cand, &ext, q, p_now, 24, &mut mask);
        let static_fp = mask[..static_count].iter().filter(|&&d| d).count();
        let body_tp = mask[static_count..].iter().filter(|&&d| d).count();
        let unbacked_tp = unbacked_indices.iter().filter(|&&i| mask[i]).count();

        assert_eq!(static_fp, 0, "static wall and floor must remain unflagged");
        assert_eq!(
            unbacked_tp,
            unbacked_indices.len(),
            "region growing must capture open-sky trailing half ({unbacked_tp}/{})",
            unbacked_indices.len()
        );
        assert_eq!(body_tp, body_count);
        assert_eq!(flagged, body_count);
    }

    // Pedestrian standing 0.15 m from a long static side wall and on a flat ground
    // floor must never bleed dynamic labels into the wall or ground.
    #[test]
    fn guards_wall_and_ground_leakage() {
        let ext = identity_ext();
        let q = [1.0, 0.0, 0.0, 0.0];
        let mut filt = SphericalDynamicFilter::new();

        // Static back wall (x = 7.5 m), long side wall (y = 0.50 m, x in [0.8, 7.8]),
        // and ground floor (z = -0.45 m).
        let mut bg = Vec::new();
        for iy in -25..=10 {
            for iz in -3..=20 {
                bg.push(pt(7.5, iy as f32 * 0.12, iz as f32 * 0.12));
            }
        }
        for ix in 4..=39 {
            for iz in -3..=18 {
                bg.push(pt(ix as f32 * 0.20, 0.50, iz as f32 * 0.14));
            }
        }
        for ix in 5..=50 {
            for iy in -20..=8 {
                bg.push(pt(ix as f32 * 0.15, iy as f32 * 0.15, -0.45));
            }
        }
        for _ in 0..5 {
            filt.record_lidar_scan(&bg, &ext, q, [0.0, 0.0, 0.45]);
        }

        let mut cand = bg.clone();
        let static_count = cand.len();
        // Pedestrian walks to x = 2.8, y in [0.05, 0.35] (only 0.15 m from the y = 0.50 wall)
        // with feet touching the floor at z = -0.35..1.10.
        for dy in [0.05_f32, 0.20, 0.35] {
            for iz in 0..=8 {
                cand.push(pt(2.8, dy, -0.35 + iz as f32 * 0.18));
            }
        }
        let ped_count = cand.len() - static_count;

        let mut mask = Vec::new();
        let _ = filt.classify_lidar_points(&cand, &ext, q, [0.0, 0.0, 0.45], 24, &mut mask);
        let static_fp = mask[..static_count].iter().filter(|&&d| d).count();
        let ped_tp = mask[static_count..].iter().filter(|&&d| d).count();

        assert_eq!(static_fp, 0, "pedestrian touching wall/floor must not bleed (fp={static_fp})");
        assert!(
            ped_tp >= ped_count / 2,
            "pedestrian seeds must remain filtered even when touching a static wall ({ped_tp}/{ped_count})"
        );
    }

    // 20k Mid-360 record + 1.5k downsampled classify stays <= 3.0 ms in release builds.
    #[test]
    fn bench_mid360_20k_latency() {
        let ext = identity_ext();
        let q = [1.0, 0.0, 0.0, 0.0];
        let mut filt = SphericalDynamicFilter::new();

        let mut raw = Vec::with_capacity(20_000);
        for i in 0..20_000 {
            let az = (i as f32) * 0.0174533 * 1.37;
            let el = -0.10 + ((i % 40) as f32) * 0.02;
            let r = 5.0 + ((i % 7) as f32) * 0.8;
            raw.push(pt(r * el.cos() * az.cos(), r * el.cos() * az.sin(), r * el.sin()));
        }
        let mut down: Vec<LtSlamPoint> = raw.iter().step_by(13).copied().collect();
        // Inject a moving body so region growing executes during timing.
        for dy in -2..=2 {
            for dz in 0..=5 {
                down.push(pt(2.2, dy as f32 * 0.14, dz as f32 * 0.20));
            }
        }

        for k in 0..HISTORY_FRAMES {
            filt.record_lidar_scan(&raw, &ext, q, [k as f64 * 0.05, 0.0, 0.45]);
        }

        let mut mask = Vec::new();
        let p_now = [HISTORY_FRAMES as f64 * 0.05, 0.0, 0.45];
        let iters = 30;
        let t0 = std::time::Instant::now();
        for _ in 0..iters {
            let _ = filt.classify_lidar_points(&down, &ext, q, p_now, 24, &mut mask);
        }
        let classify_ms = t0.elapsed().as_secs_f64() * 1e3 / iters as f64;

        let t1 = std::time::Instant::now();
        for _ in 0..iters {
            filt.record_lidar_scan(&raw, &ext, q, p_now);
        }
        let record_ms = t1.elapsed().as_secs_f64() * 1e3 / iters as f64;
        let total_ms = record_ms + classify_ms;
        eprintln!(
            "[slam_dynamic_filter] record_20k={record_ms:.3}ms classify_{}={classify_ms:.3}ms total={total_ms:.3}ms",
            down.len()
        );
        #[cfg(not(debug_assertions))]
        assert!(
            total_ms <= 3.0,
            "Mid-360 20k record+classify exceeded 3.0 ms budget: {total_ms:.3} ms"
        );
    }
}
