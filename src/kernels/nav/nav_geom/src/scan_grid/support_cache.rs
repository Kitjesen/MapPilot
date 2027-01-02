//! Compact 1st-order Taylor support surface cache and 4x4 obstacle summary.

use super::*;

/// Bit flags on `SupportLayerCell`.
pub const SUP_VALID: u8 = 1 << 0;
pub const SUP_RAW_CENTER: u8 = 1 << 1;
pub const SUP_MULTI_LAYER: u8 = 1 << 2;
pub const SUP_AGREE2: u8 = 1 << 6;
pub const SUP_DESPIKED: u8 = 1 << 7;

/// Compact 8-byte pre-smoothed 1st-order Taylor support patch for one vertical surface layer.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SupportLayerCell {
    /// Smoothed elevation at voxel center relative to `aabb_min[2]`, quantized in 1/256 m (Q8).
    pub z_smooth_q8: i16,
    /// Discrete support voxel Z index (`0..127`) for raw or recovered layer, or `u8::MAX` if empty.
    pub raw_iz: u8,
    /// Bit flags (`SUP_VALID`, `SUP_RAW_CENTER`, `SUP_MULTI_LAYER`, `SUP_AGREE2`, `SUP_DESPIKED`).
    pub flags: u8,
    /// First-order surface slope `dz/dx` at voxel center, quantized in 1/64 m/m (Q6).
    pub gx_q6: i16,
    /// First-order surface slope `dz/dy` at voxel center, quantized in 1/64 m/m (Q6).
    pub gy_q6: i16,
}

const _: () = assert!(std::mem::size_of::<SupportLayerCell>() == 8);

/// Per-frame O(1) multi-layer 3D support + coarse obstacle cache built once per map update.
#[derive(Clone, Debug, Default)]
pub struct SupportSurfaceCache {
    pub sx: usize,
    pub sy: usize,
    pub sz: usize,
    pub bx: usize,
    pub by: usize,
    pub aabb_min_z: f64,
    pub res: f64,
    pub primary: Vec<SupportLayerCell>,
    pub extra_layers: Vec<SupportLayerCell>,
    /// Packed `(start << 7) | (len & 0x7F)` per column when multi-layer columns exist.
    pub extra_spans: Vec<u32>,
    /// Per-column `known_free` Z-bitmasks (`u128`, 1 `popcnt` per vertical air check).
    pub kf_z_cols: Vec<u128>,
    /// 4x4-column coarse Z-OR summary of `obstacle_z_cols` for ~6 ns empty-block early-out.
    pub obs_block4_z: Vec<u128>,
    pub has_kf: bool,
    pub has_support: bool,
    pub(super) body_profile: Option<BodyProfile3d>,
    pub(super) hit_z_lo: Vec<f32>,
    pub(super) hit_z_hi: Vec<f32>,
}

struct ComplexCtx<'a, M: BitMask> {
    sx: usize,
    z_rel_q8: &'a [i16; 128],
    compat_mask: &'a [M; 128],
    dz_mask: &'a [M; 128],
    hit_v: &'a [f32],
    res_q8: f32,
}

trait BitMask:
    Copy
    + Eq
    + std::ops::BitOr<Output = Self>
    + std::ops::BitAnd<Output = Self>
    + std::ops::BitXor<Output = Self>
    + std::ops::Not<Output = Self>
{
    const ZERO: Self;
    fn from_u128(v: u128) -> Self;
    fn bit(iz: usize) -> Self;
    fn is_single_bit(self) -> bool;
    fn lowest_bit(self) -> Self;
    fn tz(self) -> usize;
    fn shl1(self) -> Self;
    fn shr1(self) -> Self;
    fn below_bit(self) -> Self;
    fn highest_bit_iz(self) -> usize;
    fn closest_bit(self, iz_c: usize, prefer_higher: bool) -> Option<usize>;
}

#[inline(always)]
fn closest_bit_u64(bits: u64, iz_c: usize, prefer_up: bool) -> Option<usize> {
    if bits == 0 {
        return None;
    }
    if (bits & (1u64 << iz_c)) != 0 {
        return Some(iz_c);
    }
    if (bits & (bits - 1)) == 0 {
        return Some(bits.trailing_zeros() as usize);
    }
    let up_mask = if iz_c < 63 { bits & (u64::MAX << (iz_c + 1)) } else { 0 };
    let dn_mask = if iz_c > 0 { bits & (u64::MAX >> (64 - iz_c)) } else { 0 };
    match (
        (up_mask != 0).then(|| up_mask.trailing_zeros() as usize),
        (dn_mask != 0).then(|| 63 - dn_mask.leading_zeros() as usize),
    ) {
        (Some(u), Some(d)) => {
            let (du, dd) = (u - iz_c, iz_c - d);
            Some(if du < dd || (du == dd && prefer_up) { u } else { d })
        }
        (Some(u), None) => Some(u),
        (None, Some(d)) => Some(d),
        (None, None) => None,
    }
}

macro_rules! impl_bitmask {
    ($t:ty, $bits:expr, $closest:ident) => {
        impl BitMask for $t {
            const ZERO: Self = 0;
            #[inline(always)] fn from_u128(v: u128) -> Self { v as $t }
            #[inline(always)] fn bit(iz: usize) -> Self { (1 as $t) << iz }
            #[inline(always)] fn is_single_bit(self) -> bool { self != 0 && (self & (self - 1)) == 0 }
            #[inline(always)] fn lowest_bit(self) -> Self { self & self.wrapping_neg() }
            #[inline(always)] fn tz(self) -> usize { self.trailing_zeros() as usize }
            #[inline(always)] fn shl1(self) -> Self { self << 1 }
            #[inline(always)] fn shr1(self) -> Self { self >> 1 }
            #[inline(always)] fn below_bit(self) -> Self { self - 1 }
            #[inline(always)] fn highest_bit_iz(self) -> usize { ($bits - 1) - self.leading_zeros() as usize }
            #[inline(always)]
            fn closest_bit(self, iz_c: usize, prefer_higher: bool) -> Option<usize> {
                $closest(self, iz_c, prefer_higher)
            }
        }
    };
}
impl_bitmask!(u64, 64, closest_bit_u64);
impl_bitmask!(u128, 128, closest_bit_to);

#[inline(always)]
fn count_nb8_bit<M: BitMask>(nbs: &[M; 9], bit: M) -> u8 {
    u8::from((nbs[0] & bit) != M::ZERO) + u8::from((nbs[1] & bit) != M::ZERO)
        + u8::from((nbs[2] & bit) != M::ZERO) + u8::from((nbs[3] & bit) != M::ZERO)
        + u8::from((nbs[5] & bit) != M::ZERO) + u8::from((nbs[6] & bit) != M::ZERO)
        + u8::from((nbs[7] & bit) != M::ZERO) + u8::from((nbs[8] & bit) != M::ZERO)
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn eval_support_window<M: BitMask, const HAS_HITS: bool>(
    cctx: &ComplexCtx<'_, M>,
    primary_cell: &mut SupportLayerCell,
    extra_layers: &mut Vec<SupportLayerCell>,
    extra_spans: &mut [u32],
    col_layers: &mut [SupportLayerCell; 128],
    col: usize,
    ix: usize,
    iy: usize,
    sy: usize,
    nbs: [M; 9],
    all_or: M,
    nb_or: M,
) {
    let c1 = nbs[4];
    if all_or == M::ZERO {
        *primary_cell = SupportLayerCell::default();
    } else if c1.is_single_bit() && all_or == c1 && (!HAS_HITS || !window_has_hit(cctx.hit_v, cctx.sx, sy, ix, iy)) {
        let iz = c1.tz();
        *primary_cell = SupportLayerCell {
            z_smooth_q8: cctx.z_rel_q8[iz],
            raw_iz: iz as u8,
            flags: SUP_VALID | SUP_RAW_CENTER,
            gx_q6: 0,
            gy_q6: 0,
        };
    } else if c1 == M::ZERO && all_or.is_single_bit() && (!HAS_HITS || !window_has_hit(cctx.hit_v, cctx.sx, sy, ix, iy)) {
        let iz_nb = all_or.tz();
        let agree = u8::from(nbs[0] != M::ZERO) + u8::from(nbs[1] != M::ZERO) + u8::from(nbs[2] != M::ZERO)
            + u8::from(nbs[3] != M::ZERO) + u8::from(nbs[5] != M::ZERO)
            + u8::from(nbs[6] != M::ZERO) + u8::from(nbs[7] != M::ZERO) + u8::from(nbs[8] != M::ZERO);
        *primary_cell = SupportLayerCell {
            z_smooth_q8: cctx.z_rel_q8[iz_nb],
            raw_iz: iz_nb as u8,
            flags: SUP_VALID | if agree >= 2 { SUP_AGREE2 } else { 0 },
            gx_q6: 0,
            gy_q6: 0,
        };
    } else {
        process_complex_cell::<M, HAS_HITS>(
            cctx, primary_cell, extra_layers, extra_spans, col_layers, col, &nbs, nb_or,
        );
    }
}

#[inline(always)]
fn window_has_hit(hit_v: &[f32], sx: usize, sy: usize, ix: usize, iy: usize) -> bool {
    (iy.saturating_sub(1)..=(iy + 1).min(sy - 1)).any(|ny| {
        let row = ny * sx;
        (ix.saturating_sub(1)..=(ix + 1).min(sx - 1)).any(|nx| hit_v[row + nx].is_finite())
    })
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn process_complex_cell<M: BitMask, const HAS_HITS: bool>(
    ctx: &ComplexCtx<'_, M>,
    primary_cell: &mut SupportLayerCell,
    extra_layers: &mut Vec<SupportLayerCell>,
    extra_spans: &mut [u32],
    col_layers: &mut [SupportLayerCell; 128],
    col: usize,
    nbs: &[M; 9],
    nb_or: M,
) {
    const W0_C: f32 = 1.0 / 0.65;
    const W0_1: f32 = 1.0 / 1.65;
    const W0_2: f32 = 1.0 / 2.65;
    const DW_1: f32 = 2.0 * W0_1 * W0_1;
    const DW_2: f32 = 2.0 * W0_2 * W0_2;
    const W0_LUT: [f32; 9] = [W0_2, W0_1, W0_2, W0_1, W0_C, W0_1, W0_2, W0_1, W0_2];
    const DWX_LUT: [f32; 9] = [-DW_2, 0.0, DW_2, -DW_1, 0.0, DW_1, -DW_2, 0.0, DW_2];
    const DWY_LUT: [f32; 9] = [-DW_2, -DW_1, -DW_2, 0.0, 0.0, 0.0, DW_2, DW_1, DW_2];

    let raw = nbs[4];
    let sx = ctx.sx;

    let taylor_patch = |ref_iz: usize, ref_bit: M, ref_is_raw: bool| -> (i16, i16, i16) {
        let cmask = ctx.compat_mask[ref_iz];
        let bit_up = ref_bit.shl1();
        let bit_dn = ref_bit.shr1();
        let ref_v = if HAS_HITS && ref_is_raw && raw == ref_bit && ctx.hit_v[col].is_finite() {
            ctx.hit_v[col]
        } else {
            ref_iz as f32 + 0.5
        };
        let (mut w_sum, mut wd_sum, mut gx_d, mut gx_w, mut gy_d, mut gy_w) = (0.0_f32, 0.0, 0.0, 0.0, 0.0, 0.0);
        for k in 0..9 {
            let m = nbs[k] & cmask;
            if m == M::ZERO {
                continue;
            }
            let (w, dwx, dwy) = (W0_LUT[k], DWX_LUT[k], DWY_LUT[k]);
            w_sum += w;
            gx_w += dwx;
            gy_w += dwy;
            if !HAS_HITS {
                if (m & ref_bit) != M::ZERO {
                    continue;
                }
                let has_up = (m & bit_up) != M::ZERO;
                let has_dn = (m & bit_dn) != M::ZERO;
                if has_up && !has_dn {
                    wd_sum += w;
                    gx_d += dwx;
                    gy_d += dwy;
                    continue;
                }
                if has_dn && !has_up {
                    wd_sum -= w;
                    gx_d -= dwx;
                    gy_d -= dwy;
                    continue;
                }
                let hz_iz = if m.is_single_bit() { m.tz() } else { m.closest_bit(ref_iz, false).unwrap() };
                let dv = (hz_iz as isize - ref_iz as isize) as f32;
                wd_sum += w * dv;
                gx_d += dwx * dv;
                gy_d += dwy * dv;
            } else {
                let hz_iz = if (m & ref_bit) != M::ZERO {
                    ref_iz
                } else if m.is_single_bit() {
                    m.tz()
                } else {
                    m.closest_bit(ref_iz, true).unwrap()
                };
                let nb_col = match k {
                    0 => col.saturating_sub(sx + 1), 1 => col.saturating_sub(sx), 2 => col.saturating_sub(sx) + 1,
                    3 => col.saturating_sub(1),      4 => col,                    5 => col + 1,
                    6 => col + sx.saturating_sub(1), 7 => col + sx,               _ => col + sx + 1,
                };
                let nb_v = if nbs[k] == M::bit(hz_iz) && ctx.hit_v[nb_col].is_finite() {
                    ctx.hit_v[nb_col]
                } else {
                    hz_iz as f32 + 0.5
                };
                let dv = nb_v - ref_v;
                if dv != 0.0 {
                    wd_sum += w * dv;
                    gx_d += dwx * dv;
                    gy_d += dwy * dv;
                }
            }
        }
        if w_sum <= 0.0 {
            return (ctx.z_rel_q8[ref_iz], 0, 0);
        }
        let inv_w = 1.0 / w_sum;
        let dz_v = wd_sum * inv_w;
        let z_q8 = fast_round_i16_f32((ref_v + dz_v) * ctx.res_q8);
        let scale_g = inv_w * 64.0;
        let gx_q6 = fast_round_i16_f32((gx_d - dz_v * gx_w) * scale_g);
        let gy_q6 = fast_round_i16_f32((gy_d - dz_v * gy_w) * scale_g);
        (z_q8, gx_q6, gy_q6)
    };

    let make_layer = |iz: usize, bit: M, is_raw: bool, despike_iz: Option<usize>, mut flags: u8| {
        let (z_q8, gx_q6, gy_q6) = if let Some(low_iz) = despike_iz {
            flags |= SUP_DESPIKED;
            taylor_patch(low_iz, M::bit(low_iz), false)
        } else if !HAS_HITS && (nb_or & ctx.compat_mask[iz] & !bit) == M::ZERO {
            (ctx.z_rel_q8[iz], 0, 0)
        } else {
            taylor_patch(iz, bit, is_raw)
        };
        SupportLayerCell { z_smooth_q8: z_q8, raw_iz: iz as u8, flags, gx_q6, gy_q6 }
    };

    let mut n_layers = 0usize;

    // A. Raw center layers (preserve EVERY vertical surface layer in column).
    let mut rem_raw = raw;
    while rem_raw != M::ZERO {
        let bit = rem_raw.lowest_bit();
        let iz = bit.tz();
        rem_raw = rem_raw ^ bit;
        let mut despike_iz = None;
        if iz > 0 {
            let lo_mask = ctx.dz_mask[iz] & bit.below_bit();
            if (nb_or & lo_mask) != M::ZERO && 1 + count_nb8_bit(nbs, bit) <= 2 {
                let mut low_vals = [u8::MAX; 9];
                let mut n_low_any = 0usize;
                for &m in nbs {
                    if (m & bit) == M::ZERO {
                        let ml = m & lo_mask;
                        if ml != M::ZERO {
                            low_vals[n_low_any] = ml.highest_bit_iz() as u8;
                            n_low_any += 1;
                        }
                    }
                }
                if n_low_any >= 5 {
                    despike_iz = low_vals[..n_low_any]
                        .iter()
                        .copied()
                        .find(|&cand| low_vals[..n_low_any].iter().filter(|&&v| v == cand).count() >= 5)
                        .map(|v| v as usize);
                }
            }
        }
        col_layers[n_layers] = make_layer(iz, bit, true, despike_iz, SUP_VALID | SUP_RAW_CENTER);
        n_layers += 1;
    }

    // B. 3x3 tire-patch recovered layers for neighbor surfaces missing in `col`.
    let raw_near = if raw != M::ZERO { raw | raw.shl1() | raw.shr1() } else { M::ZERO };
    let mut rec_bits = nb_or & !raw_near;
    while rec_bits != M::ZERO && n_layers < 128 {
        let bit = rec_bits.lowest_bit();
        let iz_nb = bit.tz();
        rec_bits = rec_bits ^ bit;
        let flags = SUP_VALID | if count_nb8_bit(nbs, bit) >= 2 { SUP_AGREE2 } else { 0 };
        col_layers[n_layers] = make_layer(iz_nb, bit, false, None, flags);
        n_layers += 1;
    }

    if n_layers == 0 {
        *primary_cell = SupportLayerCell::default();
    } else if n_layers == 1 {
        *primary_cell = col_layers[0];
    } else {
        col_layers[0].flags |= SUP_MULTI_LAYER;
        *primary_cell = col_layers[0];
        let start = extra_layers.len();
        let extra_cnt = (n_layers - 1).min(127);
        extra_layers.extend_from_slice(&col_layers[1..1 + extra_cnt]);
        extra_spans[col] = ((start as u32) << 7) | (extra_cnt as u32);
    }
}

#[allow(clippy::too_many_arguments)]
fn rebuild_layers_typed<M: BitMask, const HAS_HITS: bool>(
    primary: &mut [SupportLayerCell],
    extra_layers: &mut Vec<SupportLayerCell>,
    extra_spans: &mut [u32],
    sx: usize,
    sy: usize,
    sz: usize,
    d: BodyProfileDerived,
    support_z_cols: &[u128],
    hit_v: &[f32],
) {
    let mut z_rel_q8 = [0i16; 128];
    let mut compat_mask = [M::ZERO; 128];
    let mut dz_mask = [M::ZERO; 128];
    let compat_cells = ((d.compat_dz + 1e-9) * d.inv_res).floor() as usize;
    let max_dz_cells = ((d.max_dz_m + 1e-9) * d.inv_res).floor() as usize;
    for iz in 0..sz {
        z_rel_q8[iz] = fast_round_i16((iz as f64 + 0.5) * d.res * 256.0);
        compat_mask[iz] = M::from_u128(z_range_mask_u128(
            iz.saturating_sub(compat_cells),
            (iz + compat_cells).min(sz - 1),
        ));
        dz_mask[iz] = M::from_u128(z_range_mask_u128(
            iz.saturating_sub(max_dz_cells),
            (iz + max_dz_cells).min(sz - 1),
        ));
    }

    let empty_cell = SupportLayerCell::default();
    let mut col_layers = [empty_cell; 128];
    let cctx = ComplexCtx {
        sx,
        z_rel_q8: &z_rel_q8,
        compat_mask: &compat_mask,
        dz_mask: &dz_mask,
        hit_v,
        res_q8: (d.res * 256.0) as f32,
    };

    for iy in 0..sy {
        let row_off = iy * sx;
        let p_row = &mut primary[row_off..row_off + sx];
        if iy > 0 && iy + 1 < sy && sx >= 3 {
            let r_prev = &support_z_cols[(iy - 1) * sx..row_off];
            let r_cur = &support_z_cols[row_off..row_off + sx];
            let r_next = &support_z_cols[row_off + sx..row_off + 2 * sx];
            let (mut p0, mut p1) = (M::from_u128(r_prev[0]), M::from_u128(r_prev[1]));
            let (mut c0, mut c1) = (M::from_u128(r_cur[0]), M::from_u128(r_cur[1]));
            let (mut n0, mut n1) = (M::from_u128(r_next[0]), M::from_u128(r_next[1]));
            let (mut w0, mut w1) = (p0 | c0 | n0, p1 | c1 | n1);
            eval_support_window::<M, HAS_HITS>(
                &cctx, &mut p_row[0], extra_layers, extra_spans, &mut col_layers,
                row_off, 0, iy, sy,
                [M::ZERO, p0, p1, M::ZERO, c0, c1, M::ZERO, n0, n1],
                w0 | w1, p0 | n0 | w1,
            );
            for ix in 1..sx - 1 {
                let p2 = M::from_u128(r_prev[ix + 1]);
                let c2 = M::from_u128(r_cur[ix + 1]);
                let n2 = M::from_u128(r_next[ix + 1]);
                let w2 = p2 | c2 | n2;
                let all_or = w0 | w1 | w2;
                if all_or == M::ZERO {
                    p_row[ix] = empty_cell;
                } else if !HAS_HITS && c1.is_single_bit() && all_or == c1 {
                    let iz = c1.tz();
                    p_row[ix] = SupportLayerCell {
                        z_smooth_q8: z_rel_q8[iz],
                        raw_iz: iz as u8,
                        flags: SUP_VALID | SUP_RAW_CENTER,
                        gx_q6: 0,
                        gy_q6: 0,
                    };
                } else {
                    eval_support_window::<M, HAS_HITS>(
                        &cctx, &mut p_row[ix], extra_layers, extra_spans, &mut col_layers,
                        row_off + ix, ix, iy, sy,
                        [p0, p1, p2, c0, c1, c2, n0, n1, n2],
                        all_or, w0 | p1 | n1 | w2,
                    );
                }
                p0 = p1; p1 = p2;
                c0 = c1; c1 = c2;
                n0 = n1; n1 = n2;
                w0 = w1; w1 = w2;
            }
            let rx = sx - 1;
            eval_support_window::<M, HAS_HITS>(
                &cctx, &mut p_row[rx], extra_layers, extra_spans, &mut col_layers,
                row_off + rx, rx, iy, sy,
                [p0, p1, M::ZERO, c0, c1, M::ZERO, n0, n1, M::ZERO],
                w0 | w1, w0 | p1 | n1,
            );
        } else {
            let r_prev = (iy > 0).then(|| &support_z_cols[(iy - 1) * sx..row_off]);
            let r_cur = &support_z_cols[row_off..row_off + sx];
            let r_next = (iy + 1 < sy).then(|| &support_z_cols[row_off + sx..row_off + 2 * sx]);
            for ix in 0..sx {
                let has_l = ix > 0;
                let has_r = ix + 1 < sx;
                let nbs = [
                    if has_l { r_prev.map_or(M::ZERO, |r| M::from_u128(r[ix - 1])) } else { M::ZERO },
                    r_prev.map_or(M::ZERO, |r| M::from_u128(r[ix])),
                    if has_r { r_prev.map_or(M::ZERO, |r| M::from_u128(r[ix + 1])) } else { M::ZERO },
                    if has_l { M::from_u128(r_cur[ix - 1]) } else { M::ZERO },
                    M::from_u128(r_cur[ix]),
                    if has_r { M::from_u128(r_cur[ix + 1]) } else { M::ZERO },
                    if has_l { r_next.map_or(M::ZERO, |r| M::from_u128(r[ix - 1])) } else { M::ZERO },
                    r_next.map_or(M::ZERO, |r| M::from_u128(r[ix])),
                    if has_r { r_next.map_or(M::ZERO, |r| M::from_u128(r[ix + 1])) } else { M::ZERO },
                ];
                let nb_or = nbs[0] | nbs[1] | nbs[2] | nbs[3] | nbs[5] | nbs[6] | nbs[7] | nbs[8];
                eval_support_window::<M, HAS_HITS>(
                    &cctx, &mut p_row[ix], extra_layers, extra_spans, &mut col_layers,
                    row_off + ix, ix, iy, sy, nbs, nb_or | nbs[4], nb_or,
                );
            }
        }
    }
}

impl SupportSurfaceCache {
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.sx = 0;
        self.sy = 0;
        self.sz = 0;
        self.bx = 0;
        self.by = 0;
        self.body_profile = None;
        self.has_kf = false;
        self.has_support = false;
        self.primary.clear();
        self.extra_layers.clear();
        self.extra_spans.clear();
        self.kf_z_cols.clear();
        self.obs_block4_z.clear();
    }

    #[inline(always)]
    pub fn is_valid_for(&self, g: &ScanGrid) -> bool {
        if g.size_x <= 0 || g.size_y <= 0 || g.size_z <= 0 || g.size_z > 128 {
            return false;
        }
        let (Some(a), Some(b), Some(d)) = (
            self.body_profile.as_ref(),
            g.body_profile.as_ref(),
            g.body_derived.as_ref(),
        ) else {
            return false;
        };
        let sx = g.size_x as usize;
        let sy = g.size_y as usize;
        let sz = g.size_z as usize;
        self.sx == sx
            && self.sy == sy
            && self.sz == sz
            && self.primary.len() == sx * sy
            && self.aabb_min_z.to_bits() == g.aabb_min[2].to_bits()
            && self.res.to_bits() == d.res.to_bits()
            && ((a.support_height_m == b.support_height_m)
                & (a.upper_half_length_m == b.upper_half_length_m)
                & (a.upper_half_width_m == b.upper_half_width_m)
                & (a.upper_clearance_below_m == b.upper_clearance_below_m)
                & (a.upper_clearance_above_m == b.upper_clearance_above_m)
                & (a.lower_half_length_m == b.lower_half_length_m)
                & (a.lower_half_width_m == b.lower_half_width_m)
                & (a.wheel_ground_margin_m == b.wheel_ground_margin_m)
                & (a.wheelbase_half_m == b.wheelbase_half_m)
                & (a.track_half_m == b.track_half_m)
                & (a.max_step_height_m == b.max_step_height_m)
                & (a.max_climb_pitch_rad == b.max_climb_pitch_rad))
    }

    /// Rebuild 3D support + 4x4 obstacle summary cache directly from per-column `u128`
    /// bitmasks, folding optional sub-voxel `NavTerrain` hit-bounds refinement into the same pass.
    pub fn rebuild_into_with_kf_cols(
        &mut self,
        grid: &ScanGrid,
        support_z_cols: &[u128],
        obstacle_z_cols: &[u128],
        kf_z_cols: &[u128],
        hit_bounds: Option<&NavTerrain>,
    ) {
        self.extra_layers.clear();
        self.has_kf = false;
        self.has_support = false;
        let sx = grid.size_x.max(0) as usize;
        let sy = grid.size_y.max(0) as usize;
        let sz = grid.size_z.max(0) as usize;
        let plane = sx.saturating_mul(sy);
        let (Some(profile), Some(d)) = (grid.body_profile, grid.body_derived) else {
            self.clear();
            return;
        };
        if !grid.valid || plane == 0 || sz == 0 || sz > 128 || support_z_cols.len() < plane {
            self.clear();
            return;
        }
        let bx = sx.div_ceil(4);
        let by = sy.div_ceil(4);
        self.sx = sx;
        self.sy = sy;
        self.sz = sz;
        self.bx = bx;
        self.by = by;
        self.aabb_min_z = grid.aabb_min[2];
        self.res = d.res;
        self.body_profile = Some(profile);

        if kf_z_cols.len() >= plane {
            self.kf_z_cols.resize(plane, 0);
            self.kf_z_cols.copy_from_slice(&kf_z_cols[..plane]);
            self.has_kf = true;
        } else {
            self.kf_z_cols.clear();
        }

        // 1. Build 4x4-column coarse Z-OR obstacle summary (4 rows at a time, single store/block).
        let bplane = bx * by;
        self.obs_block4_z.resize(bplane, 0);
        if obstacle_z_cols.len() >= plane {
            for b_iy in 0..by {
                let y0 = b_iy * 4;
                let y1 = (y0 + 4).min(sy);
                let brow = &mut self.obs_block4_z[b_iy * bx..(b_iy + 1) * bx];
                brow.fill(0);
                for iy in y0..y1 {
                    let row = &obstacle_z_cols[iy * sx..(iy + 1) * sx];
                    let mut chunks = row.chunks_exact(4);
                    for (b, c) in brow.iter_mut().zip(&mut chunks) {
                        *b |= c[0] | c[1] | c[2] | c[3];
                    }
                    let rem = chunks.remainder();
                    if !rem.is_empty() {
                        let mut m = 0u128;
                        for &v in rem {
                            m |= v;
                        }
                        brow[bx - 1] |= m;
                    }
                }
            }
        } else {
            self.obs_block4_z.fill(0);
        }

        self.has_support = support_z_cols[..plane].iter().any(|&m| m != 0);
        if !self.has_support {
            self.primary.resize(plane, SupportLayerCell::default());
            self.primary.fill(SupportLayerCell::default());
            self.extra_spans.resize(plane, 0);
            self.extra_spans.fill(0);
            return;
        }

        // 2. Scatter optional sub-voxel hit bounds into per-column voxel-unit elevation `hit_v`.
        let mut any_hit = false;
        let hb_opt = hit_bounds.or_else(|| grid.hit_bounds());
        if let Some(hb) = hb_opt.filter(|h| !h.samples().is_empty()) {
            self.hit_z_lo.resize(plane, f32::INFINITY);
            self.hit_z_lo.fill(f32::INFINITY);
            self.hit_z_hi.resize(plane, f32::NEG_INFINITY);
            self.hit_z_hi.fill(f32::NEG_INFINITY);
            let (sx_i, sy_i, sz_i) = (sx as i64, sy as i64, sz as i64);
            for s in hb.samples() {
                let ix = grid.axes[0].index(s.center.x);
                let iy = grid.axes[1].index(s.center.y);
                let iz = grid.axes[2].index(s.center.z);
                if ix < 0 || ix >= sx_i || iy < 0 || iy >= sy_i || iz < 0 || iz >= sz_i {
                    continue;
                }
                let col = (iy as usize) * sx + (ix as usize);
                if support_z_cols[col] == (1u128 << (iz as usize)) {
                    let lo = (s.center.z - s.half_size.z) as f32;
                    let hi = (s.center.z + s.half_size.z) as f32;
                    if lo < self.hit_z_lo[col] {
                        self.hit_z_lo[col] = lo;
                    }
                    if hi > self.hit_z_hi[col] {
                        self.hit_z_hi[col] = hi;
                    }
                    any_hit = true;
                }
            }
            if any_hit {
                let min_z = self.aabb_min_z as f32;
                let inv_res = d.inv_res as f32;
                for col in 0..plane {
                    let lo = self.hit_z_lo[col];
                    if lo.is_finite() {
                        let iz = support_z_cols[col].trailing_zeros() as f32;
                        let z_mid = 0.5 * (lo + self.hit_z_hi[col]);
                        self.hit_z_lo[col] = ((z_mid - min_z) * inv_res).clamp(iz, iz + 1.0);
                    }
                }
            }
        }
        let hit_v: &[f32] = if any_hit { &self.hit_z_lo[..plane] } else { &[] };
        if self.primary.len() != plane {
            self.primary.resize(plane, SupportLayerCell::default());
        }
        if self.extra_spans.len() < plane {
            self.extra_spans.resize(plane, 0);
        }
        match (sz <= 64, any_hit) {
            (true, false) => rebuild_layers_typed::<u64, false>(
                &mut self.primary, &mut self.extra_layers, &mut self.extra_spans,
                sx, sy, sz, d, support_z_cols, hit_v,
            ),
            (true, true) => rebuild_layers_typed::<u64, true>(
                &mut self.primary, &mut self.extra_layers, &mut self.extra_spans,
                sx, sy, sz, d, support_z_cols, hit_v,
            ),
            (false, false) => rebuild_layers_typed::<u128, false>(
                &mut self.primary, &mut self.extra_layers, &mut self.extra_spans,
                sx, sy, sz, d, support_z_cols, hit_v,
            ),
            (false, true) => rebuild_layers_typed::<u128, true>(
                &mut self.primary, &mut self.extra_layers, &mut self.extra_spans,
                sx, sy, sz, d, support_z_cols, hit_v,
            ),
        }
    }

    #[inline(always)]
    pub(super) fn extra_slice(&self, col: usize) -> &[SupportLayerCell] {
        let span = self.extra_spans[col];
        let start = (span >> 7) as usize;
        let len = (span & 0x7F) as usize;
        &self.extra_layers[start..start + len]
    }
}
